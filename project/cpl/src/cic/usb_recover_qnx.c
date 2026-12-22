/* Recovering the CIC's USB stack when it hangs: see usb_recover_qnx.h.
 *
 * In the hang no transfer completes while io-usb's threads are all idle and the EHCI controller runs without an
 * error: io-usb waits for completions that never come.
 *
 * First the port's power, off and on (cp_ehci_port_cycle): io-usb's port thread polls the ports every 100 ms and
 * takes a connect change as an unplug and a replug. usbd_reset_device() would be no more than that and waits for
 * io-usb. Only starting io-usb resets the whole controller (devu-ehci.so's EHCI_GResetHC, called by
 * ehci_controller_init), so that comes second.
 *
 * No SIGTERM for io-usb: its handler unmaps the controllers' registers while the port thread goes on polling them.
 * That thread faults (SIGSEGV on the OHCI port status) and the process lingers for seconds. It gets SIGKILL.
 *
 * Nobody restarts io-usb when it exits (starter.cfg: MaxProcessRestarts 0, OnTerminate IGNORE_ALL). Its CIC
 * clients are vdev-medialaunch (USB sticks), devb-umass and CicHighEceUsaSecond, not HmiMain. Whether
 * vdev-medialaunch reconnects to a restarted io-usb is unknown (a USB stick may need a CIC restart to be seen).
 *
 * A killed io-usb leaves the controllers running and DMA-writing into freed memory (OHCI updates the frame number
 * every ms). Hence disabling their interrupts and bus mastering before SIGKILL and resetting them after it. */
#include "usb_recover_qnx.h"

#include "cp_log.h"

#undef TAG                               /* the host tests include several of these files */
#define TAG "usb-recover"

#ifdef __QNXNTO__

#include <devctl.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <process.h>
#include <sched.h>
#include <signal.h>
#include <spawn.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/procfs.h>
#include <sys/syspage.h>

#include <hw/pci.h>

#include "cpl_paths.h"

#define IO_USB "/sbin/io-usb"
#define GONE_WAIT_MS 20000               /* one that had faulted took up to 14 s to go after SIGKILL */
#define HC_VENDOR 0x1131u                /* Philips ISP1561/1562: two OHCI functions and an EHCI one */
#define PCI_CMD 0x04
#define PCI_BAR0 0x10
#define PCI_CMD_MEM 2u
#define PCI_CMD_MASTER 4u

static const struct hc {
    unsigned device, index;
    const char *name;
} kHc[3] = {{0x1561, 0, "OHCI 0"}, {0x1561, 1, "OHCI 1"}, {0x1562, 0, "EHCI"}};

static void sleep_ms(int ms)
{
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (long)(ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

/* io-usb's pid, 0 if it does not run, -1 if /proc cannot be read. */
static int io_usb_pid(void)
{
    DIR *d = opendir("/proc");
    struct dirent *e;
    int found = 0;
    if (!d)
        return -1;
    while (!found && (e = readdir(d)) != NULL) {
        int pid = atoi(e->d_name), fd;
        char path[40];
        union {
            procfs_debuginfo i;
            char room[1100];
        } u;
        if (pid <= 1)
            continue;
        snprintf(path, sizeof(path), "/proc/%d/as", pid);
        if ((fd = open(path, O_RDONLY)) < 0)
            continue;
        memset(&u, 0, sizeof(u));
        if (devctl(fd, DCMD_PROC_MAPDEBUG_BASE, &u, sizeof(u), NULL) == EOK) {
            const char *s;
            u.room[sizeof(u) - 1] = 0;
            s = strrchr(u.i.path, '/');
            if (!strcmp(s ? s + 1 : u.i.path, "io-usb"))
                found = pid;
        }
        close(fd);
    }
    closedir(d);
    return found;
}

/* 1 once io-usb's name and its process are gone, 0 after ms. */
static int wait_gone(int pid, int ms)
{
    int t;
    for (t = 0; t < ms; t += 50) {
        if (access(CPL_IO_USB, F_OK) != 0 &&
            ((kill(pid, 0) != 0 && errno == ESRCH) || (t % 1000 == 950 && io_usb_pid() == 0)))
            return 1;
        sleep_ms(50);
    }
    return 0;
}

/* ---------------- the controllers ---------------- */

struct hc_at {
    unsigned bus, devfunc;
    uint32_t cmd;                        /* command (low half) and status */
    uint32_t bar;
};

static int hc_find(const struct hc *h, struct hc_at *a)
{
    memset(a, 0, sizeof(*a));
    if (pci_find_device(h->device, HC_VENDOR, h->index, &a->bus, &a->devfunc) != PCI_SUCCESS)
        return -1;
    if (pci_read_config32(a->bus, a->devfunc, PCI_CMD, 1, &a->cmd) != PCI_SUCCESS ||
        pci_read_config32(a->bus, a->devfunc, PCI_BAR0, 1, &a->bar) != PCI_SUCCESS)
        return -1;
    return 0;
}

/* Writes the command half only: the status half's bits are cleared by writing 1. */
static int hc_command(const struct hc_at *a, uint32_t cmd)
{
    uint16_t v = (uint16_t)cmd;
    return pci_write_config16(a->bus, a->devfunc, PCI_CMD, 1, &v) == PCI_SUCCESS ? 0 : -1;
}

/* Map controller registers. PCI and CPU addresses are 1:1 on the CIC (CpuMemTranslation 0x0). */
static volatile uint32_t *hc_map(const struct hc_at *a)
{
    void *p;
    if (!(a->cmd & PCI_CMD_MEM) || (a->bar & 1) || !(a->bar & ~0xfu) || a->bar == 0xffffffffu)
        return NULL;
    p = mmap_device_memory(NULL, 0x100, PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, a->bar & ~0xfu);
    return p == MAP_FAILED ? NULL : (volatile uint32_t *)p;
}

static void hc_unmap(volatile uint32_t *r)
{
    munmap_device_memory((void *)r, 0x100);
}

/* EHCI registers, as words from the operational registers' start. */
#define USBCMD 0
#define USBSTS 1
#define USBINTR 2
#define FRINDEX 3
#define ASYNCLISTADDR 6
#define PORTSC 0x11
#define PORT_CONNECTED 0x1u
#define PORT_CHANGES 0x2au               /* connect, enable and over-current change: cleared by writing 1 */
#define PORT_POWER 0x1000u
#define PORT_OWNER 0x2000u               /* an OHCI controller has the port */
#define HCS_PPC 0x10u                    /* HCSPARAMS: port power can be switched */

/* Where the EHCI's operational registers start, in words (CAPLENGTH); 0 if these are not an EHCI's. */
static unsigned ehci_op(volatile uint32_t *r)
{
    unsigned op = (r[0] & 0xff) / 4;
    return op < 4 || op > 0x20 / 4 ? 0 : op;
}

static unsigned ehci_ports(volatile uint32_t *r)
{
    unsigned n = r[1] & 0xf;
    return n > 4 ? 4 : n;
}

/* The EHCI's registers, or NULL (logged). ehci_close() after it. */
static volatile uint32_t *ehci_open(int *pci, unsigned *op)
{
    struct hc_at a;
    volatile uint32_t *r = NULL;
    if ((*pci = pci_attach(0)) == -1) {
        LOGW(TAG, "EHCI: pci_attach errno %d", errno);
        return NULL;
    }
    if (hc_find(&kHc[2], &a) == 0 && (r = hc_map(&a)) != NULL && !(*op = ehci_op(r))) {
        hc_unmap(r);
        r = NULL;
    }
    if (!r) {
        LOGW(TAG, "EHCI: registers not mapped");
        pci_detach((unsigned)*pci);
    }
    return r;
}

static void ehci_close(volatile uint32_t *r, int pci)
{
    hc_unmap(r);
    pci_detach((unsigned)pci);
}

void cp_ehci_log(const char *when)
{
    struct hc_at a;
    volatile uint32_t *r;
    char ports[80] = "";
    int h = pci_attach(0);
    unsigned i, n, op, at = 0;
    if (h == -1) {
        LOGW(TAG, "EHCI %s: pci_attach errno %d", when, errno);
        return;
    }
    if (hc_find(&kHc[2], &a) != 0) {
        LOGW(TAG, "EHCI %s: not found on PCI", when);
    } else if (!(r = hc_map(&a))) {
        LOGW(TAG, "EHCI %s: PCI command/status %08x BAR0 %08x, registers not mapped", when, (unsigned)a.cmd,
             (unsigned)a.bar);
    } else {
        op = (r[0] & 0xff) / 4;          /* CAPLENGTH: where the operational registers start */
        n = r[1] & 0xf;                  /* HCSPARAMS: ports */
        if (op < 4 || op > 0x20 / 4) {
            LOGW(TAG, "EHCI %s: PCI command/status %08x, capability register %08x is not an EHCI's", when,
                 (unsigned)a.cmd, (unsigned)r[0]);
        } else {
            for (i = 0; i < n && i < 4 && at < sizeof(ports); i++)
                at += (unsigned)snprintf(ports + at, sizeof(ports) - at, " %08x", (unsigned)r[op + 0x11 + i]);
            /* USBSTS 0x1000 halted, 0x10 host system error; PCI status (upper half) 0x2000 master abort,
             * 0x1000 target abort, 0x8000 parity; PORTSC 1 connected, 4 enabled, 0x100 in reset. */
            LOGI(TAG, "EHCI %s: PCI command/status %08x, USBCMD %08x USBSTS %08x%s USBINTR %08x FRINDEX %08x, ports%s",
                 when, (unsigned)a.cmd, (unsigned)r[op], (unsigned)r[op + 1],
                 r[op + 1] & 0x1000 ? " (HALTED)" : "", (unsigned)r[op + 2], (unsigned)r[op + 3], ports);
        }
        hc_unmap(r);
    }
    pci_detach((unsigned)h);
}

/* Is [phys, phys + len) in the CIC's RAM? A read outside it could take HmiMain down. */
static int is_ram(uint32_t phys, unsigned len)
{
    const struct asinfo_entry *as = SYSPAGE_ENTRY(asinfo);
    const char *names = SYSPAGE_ENTRY(strings)->data;
    unsigned i, n = _syspage_ptr->asinfo.entry_size / sizeof(*as);
    for (i = 0; i < n; i++)
        if (!strcmp(names + as[i].name, "ram") && phys >= as[i].start && (uint64_t)phys + len - 1 <= as[i].end)
            return 1;
    return 0;
}

/* n words of io-usb's descriptors (it maps them uncached too). 0 or -1. */
static int read_ram(uint32_t phys, uint32_t *out, unsigned n)
{
    volatile uint32_t *p;
    unsigned i, off = phys & 0xfff;
    void *m;
    if ((phys & 0x1f) || off + n * 4 > 0x1000 || !is_ram(phys, n * 4))
        return -1;
    m = mmap_device_memory(NULL, 0x1000, PROT_READ | PROT_NOCACHE, 0, phys & ~0xfffu);
    if (m == MAP_FAILED)
        return -1;
    p = (volatile uint32_t *)m + off / 4;
    for (i = 0; i < n; i++)
        out[i] = p[i];
    munmap_device_memory(m, 0x1000);
    return 0;
}

void cp_ehci_log_queues(void)
{
    volatile uint32_t *r;
    unsigned op = 0, i;
    int pci, pass;
    if (access(CPL_LOGS_ON, F_OK) != 0 || !(r = ehci_open(&pci, &op)))
        return;
    for (pass = 1; pass <= 2; pass++) {
        uint32_t head = r[op + ASYNCLISTADDR] & ~0x1fu, at = head, q[7], td[3];
        LOGI(TAG, "EHCI queues, pass %d: USBSTS %08x FRINDEX %08x, async list at %08x", pass,
             (unsigned)r[op + USBSTS], (unsigned)r[op + FRINDEX], (unsigned)head);
        for (i = 0; i < 24; i++) {
            if (read_ram(at, q, 7) != 0) {
                LOGW(TAG, "  QH %08x: not readable", (unsigned)at);
                break;
            }
            /* The next transfer waiting in this queue: its token, if there is one. */
            td[2] = 0;
            if (!(q[4] & 1) && read_ram(q[4] & ~0x1fu, td, 3) != 0)
                td[2] = 0xffffffffu;
            /* Token: 0x80 active, 0x40 halted, 0x20 buffer, 0x10 babble, 0x08 transaction error; bits 16-30 bytes
             * left. Active in both passes and nothing moving: the phone does not answer. */
            LOGI(TAG, "  QH %08x: next %08x, device %u endpoint %u%s, caps %08x, qTD now %08x next %08x, token %08x, "
                      "next's token %08x", (unsigned)at, (unsigned)q[0], (unsigned)(q[1] & 0x7f),
                 (unsigned)(q[1] >> 8 & 0xf), q[1] & 0x8000 ? " (head)" : "", (unsigned)q[2], (unsigned)q[3],
                 (unsigned)q[4], (unsigned)q[6], (unsigned)td[2]);
            at = q[0] & ~0x1fu;
            if ((q[0] & 1) || at == head)
                break;
        }
        if (pass == 1)
            sleep_ms(20);
    }
    ehci_close(r, pci);
}

int cp_ehci_connected(void)
{
    volatile uint32_t *r;
    unsigned op = 0, i;
    int pci, found = 0;
    if (!(r = ehci_open(&pci, &op)))
        return -1;
    for (i = 0; i < ehci_ports(r); i++)
        if (r[op + PORTSC + i] & PORT_CONNECTED)
            found = 1;
    ehci_close(r, pci);
    return found;
}

int cp_ehci_port_cycle(void)
{
    volatile uint32_t *r;
    unsigned op = 0, i, t, cut = 0;
    int pci, rc = -1;
    if (!(r = ehci_open(&pci, &op)))
        return -1;
    if (!(r[1] & HCS_PPC)) {
        LOGW(TAG, "EHCI: this controller does not switch port power (HCSPARAMS %08x)", (unsigned)r[1]);
        ehci_close(r, pci);
        return -1;
    }
    for (i = 0; i < ehci_ports(r); i++) {
        uint32_t v = r[op + PORTSC + i];
        if ((v & PORT_CONNECTED) && !(v & PORT_OWNER)) {
            r[op + PORTSC + i] = v & ~(PORT_CHANGES | PORT_POWER);
            cut |= 1u << i;
        }
    }
    if (!cut)
        LOGW(TAG, "EHCI: nothing connected to switch off");
    else
        sleep_ms(1000);
    for (i = 0; i < ehci_ports(r); i++) {
        volatile uint32_t *port = &r[op + PORTSC + i];
        uint32_t off = *port;
        if (!(cut & 1u << i))
            continue;
        /* io-usb may write the register back as it read it: make sure the power stays on. */
        for (t = 0; t < 5; t++) {
            uint32_t v = *port;
            if (!(v & PORT_POWER))
                *port = (v & ~PORT_CHANGES) | PORT_POWER;
            sleep_ms(20);
        }
        LOGI(TAG, "EHCI port %u: %08x while off, %08x on again", i, (unsigned)off, (unsigned)*port);
        if (!(off & PORT_POWER) && (*port & PORT_POWER))
            rc = 0;
    }
    ehci_close(r, pci);
    return rc;
}

/* No more interrupts from the three: once io-usb is gone nobody would answer them. */
static void hc_quiet(void)
{
    struct hc_at a;
    int i;
    for (i = 0; i < 3; i++) {
        volatile uint32_t *r;
        unsigned op;
        if (hc_find(&kHc[i], &a) != 0 || !(r = hc_map(&a)))
            continue;
        if (kHc[i].device != 0x1562)
            r[0x14 / 4] = 0x80000000u;                             /* HcInterruptDisable: all */
        else if ((op = ehci_op(r)) != 0)
            r[op + USBINTR] = 0;
        hc_unmap(r);
    }
}

/* Off: bus mastering of all three. Then, with io-usb gone, hc_reset_all(). 0 or -1. */
static int hc_master_off(void)
{
    struct hc_at a;
    int i, rc = 0;
    for (i = 0; i < 3; i++)
        if (hc_find(&kHc[i], &a) != 0 || hc_command(&a, a.cmd & ~PCI_CMD_MASTER) != 0) {
            LOGE(TAG, "%s: bus mastering not turned off", kHc[i].name);
            rc = -1;
        }
    return rc;
}

/* A reset of each, with bus mastering off: it forgets the old lists. io-usb turns bus mastering on again when it
 * attaches them (PCI_MASTER_ENABLE is in its pci_attach_device flags, 0x1fd0040). */
static int hc_reset_all(void)
{
    struct hc_at a;
    int i, t, rc = 0;
    for (i = 0; i < 3; i++) {
        volatile uint32_t *r;
        int ok = 0, found = hc_find(&kHc[i], &a) == 0;
        /* The PCI server may have switched the registers off with io-usb's end. */
        if (found && !(a.cmd & PCI_CMD_MEM) && hc_command(&a, a.cmd | PCI_CMD_MEM) == 0)
            a.cmd |= PCI_CMD_MEM;
        if (found && (r = hc_map(&a)) != NULL) {
            int ehci = kHc[i].device == 0x1562;
            unsigned reg = ehci ? (r[0] & 0xff) / 4 : 0x08 / 4;    /* USBCMD, HcCommandStatus */
            uint32_t bit = ehci ? 2 : 1;                           /* HCRESET, HCR */
            if (ehci)
                r[reg] = r[reg] & ~1u;                             /* Run/Stop off first */
            sleep_ms(5);
            r[reg] = bit;
            for (t = 0; t < 50 && (r[reg] & bit); t++)
                sleep_ms(5);
            ok = !(r[reg] & bit);
            hc_unmap(r);
        }
        if (!ok) {
            LOGE(TAG, "%s: no reset", kHc[i].name);
            rc = -1;
        }
    }
    return rc;
}

/* ---------------- io-usb ---------------- */

int cp_iousb_stop(void)
{
    int pid = io_usb_pid(), h, rc = 0;
    if (pid < 0) {
        LOGE(TAG, "cannot look for io-usb: /proc errno %d", errno);
        return -1;
    }
    if (pid == 0)
        LOGW(TAG, "io-usb does not run");
    /* What each of its threads waits for. */
    if (pid > 0 && access(CPL_LOGS_ON, F_OK) == 0) {
        char cmd[160];
        int st, sh;
        snprintf(cmd, sizeof(cmd), "on -p 9 pidin -p %d >> " CPL_LOGDIR "/pidin_iousb.txt 2>&1", pid);
        sh = spawnl(P_NOWAIT, "/bin/ksh", "ksh", "-c", cmd, NULL);
        for (h = 0; sh > 0 && h < 40 && waitpid(sh, &st, WNOHANG) == 0; h++)
            sleep_ms(50);
    }
    if ((h = pci_attach(0)) == -1) {
        LOGE(TAG, "pci_attach errno %d: io-usb is left as it is", errno);
        return -1;
    }
    if (hc_master_off() != 0) {
        rc = -1;                         /* a controller could go on writing: leave things as they are */
    } else if (pid > 0) {
        hc_quiet();
        if (kill(pid, SIGKILL) != 0 && errno != ESRCH) {
            LOGE(TAG, "SIGKILL to io-usb (pid %d): errno %d", pid, errno);
            rc = -1;
        } else if (!wait_gone(pid, GONE_WAIT_MS)) {
            LOGE(TAG, "io-usb (pid %d) is not gone %d ms after SIGKILL", pid, GONE_WAIT_MS);
            rc = -2;
        }
    }
    if (rc == 0) {
        if (hc_reset_all() == 0)
            LOGI(TAG, "io-usb is gone, controllers reset");
        else
            rc = -2;
    }
    pci_detach((unsigned)h);
    return rc;
}

int cp_iousb_start(void)
{
    /* starter.cfg's process 36. */
    static char *const argv[] = {IO_USB,    "-dohci", "pindex=0,dis_sf,pindex=1,dis_sf",
                                 "-dehci",  "pindex=0", NULL};
    static char *const envp[] = {"PATH=/proc/boot:/bin:/usr/bin:/sbin:/usr/sbin",
                                 "LD_LIBRARY_PATH=/proc/boot:/lib:/usr/lib:/lib/dll", NULL};
    struct inheritance in;
    int fds[3], null, pid, t;
    for (t = 0; access(CPL_IO_USB, F_OK) == 0; t++) {     /* the old one's name: a second io-usb refuses to start */
        if (t == 20) {
            LOGE(TAG, CPL_IO_USB " is still there: io-usb not started");
            return -1;
        }
        sleep_ms(100);
    }
    if ((null = open("/dev/null", O_RDWR)) < 0) {
        LOGE(TAG, "/dev/null errno %d: io-usb not started", errno);
        return -1;
    }
    fds[0] = fds[1] = fds[2] = null;     /* none of HmiMain's files */
    memset(&in, 0, sizeof(in));
    in.flags = SPAWN_EXPLICIT_SCHED | SPAWN_SETSID | SPAWN_SETSIGMASK | SPAWN_SETSIGDEF | SPAWN_NOZOMBIE;
    in.policy = SCHED_RR;
    in.param.sched_priority = 10;
    sigemptyset(&in.sigmask);
    sigfillset(&in.sigdefault);
    pid = spawn(IO_USB, 3, fds, &in, argv, envp);
    if (pid == -1) {
        LOGE(TAG, "spawn " IO_USB ": errno %d", errno);
        close(null);
        return -1;
    }
    close(null);
    for (t = 0; t < 80; t++) {
        if (access(CPL_IO_USB, F_OK) == 0) {
            LOGI(TAG, "io-usb started (pid %d), up after %d ms", pid, t * 100);
            return 0;
        }
        sleep_ms(100);
    }
    LOGE(TAG, "io-usb (pid %d) did not come up in 8 s", pid);
    return -1;
}

#else /* !__QNXNTO__ */

void cp_ehci_log(const char *when)
{
    (void)when;
}

void cp_ehci_log_queues(void)
{
}

int cp_ehci_connected(void)
{
    return -1;
}

int cp_ehci_port_cycle(void)
{
    return -1;
}

int cp_iousb_stop(void)
{
    LOGE(TAG, "not the CIC: no io-usb");
    return -1;
}

int cp_iousb_start(void)
{
    return -1;
}

#endif
