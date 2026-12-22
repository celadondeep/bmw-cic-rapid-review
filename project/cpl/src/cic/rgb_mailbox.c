/* Host <-> DSP channel of the native 1280x480 RGB route: the mailbox page, the SEI
 * bootstrap NAL, Carmine's BAR2. See rgb_mailbox.h. */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifdef __QNXNTO__
#include <hw/pci.h>
#include <sys/mman.h>
#endif

#include "cp_log.h"
#include "cpl_paths.h"
#include "rgb_mailbox.h"

#undef TAG                               /* the host tests include several of these files */
#define TAG "rgb-mbx"

/* Host RAM the DSP reaches 1:1 through the SH7785's inbound window:
 * the mailbox's SH4 physical address is its bus address when it lies here. */
#define CPR_RAM_LO 0x40000000ull
#define CPR_RAM_HI 0x60000000ull
#define CARMINE_VENDOR 0x10cfu
#define CARMINE_DEVICE 0x202bu

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static volatile uint32_t *g_mb;          /* never unmapped */
static uint32_t g_phys;
static struct cpr_bar g_bar;
static struct cpr_bar g_bar3;            /* Carmine's registers (l1_layer.c sets L1M.L1C through them) */
static int g_alloc_tried, g_bar_tried, g_stream_on;
static uint32_t g_session, g_last_session;
static unsigned g_session_gen;
/* Host block's sent word of g_session (cpr_frame_sent): counting once the session's first
 * SEI record is in the ring (g_sent_on); arrival time of record n at g_arrival[n % N]. */
static uint32_t g_sent;                  /* records put; the host block's word is g_sent - g_drop */
static uint32_t g_drop, g_drop_lo;       /* of them dropped by cicaalive, and the 16 bits last seen */
static int g_sent_on;
static uint64_t g_arrival[CPR_ARRIVALS];
static int g_clock_on;                   /* the clock control is enabled for g_session */

const char *cpr_err_name(uint32_t e)
{
    switch (e) {
    case CPR_ERR_OK: return "ok";
    case CPR_ERR_HOST_BLOCK: return "bad host block";
    case CPR_ERR_FMT: return "format";
    case CPR_ERR_GEOMETRY: return "geometry/address";
    case CPR_ERR_PCI_ABORT: return "PCI abort";
    case CPR_ERR_PCI_TIMEOUT: return "PCI timeout";
    case CPR_ERR_STOPPED: return "stopped by host";
    default: return "unknown";
    }
}

static void hex8(uint8_t *out, uint32_t v)
{
    static const char d[] = "0123456789ABCDEF";
    for (int i = 0; i < 8; i++)
        out[i] = (uint8_t)d[(v >> (28 - 4 * i)) & 15];
}

size_t cpr_sei_build(uint8_t *out, size_t cap, uint32_t session, uint32_t bus)
{
    size_t n = 0;
    if (cap < CPR_SEI_LEN || !session)
        return 0;
    out[n++] = 0x06;                     /* nal_ref_idc 0, type 6 (SEI) */
    out[n++] = 0x05;                     /* payloadType 5: user_data_unregistered */
    out[n++] = 0x29;                     /* payloadSize 41 = UUID 16 + text 25 */
    memcpy(out + n, CPR_SEI_UUID, 16);
    n += 16;
    memcpy(out + n, "CPRB:01:", 8);
    n += 8;
    hex8(out + n, session);
    n += 8;
    out[n++] = ':';
    hex8(out + n, bus);
    n += 8;
    out[n++] = 0x80;                     /* rbsp_trailing_bits */
    return n;
}

#ifndef __QNXNTO__
void cpr_test_inject(volatile uint32_t *page, uint32_t phys, const struct cpr_bar *bar2)
{
    pthread_mutex_lock(&g_lock);
    g_mb = page;
    g_phys = phys;
    g_bar = *bar2;
    g_alloc_tried = g_bar_tried = 1;
    g_mb[CPR_H_MAGIC] = CPR_HOST_MAGIC;
    g_mb[CPR_H_VERSION] = CPR_VERSION;
    pthread_mutex_unlock(&g_lock);
}
#endif

/* g_lock held. */
static int mailbox_alloc(void)
{
#ifdef __QNXNTO__
    void *p;
    off64_t off = 0;
    size_t contig = 0;
    if (g_mb)
        return 0;
    if (g_alloc_tried)
        return -1;                       /* failed once: the reason is in the log already */
    g_alloc_tried = 1;
    p = mmap(0, CPR_MAILBOX_SIZE, PROT_READ | PROT_WRITE | PROT_NOCACHE,
             MAP_PHYS | MAP_ANON | MAP_SHARED, NOFD, 0);
    if (p == MAP_FAILED) {
        LOGE(TAG, "rgb.mailbox.mmap: errno %d: no RGB route in this HmiMain run", errno);
        return -1;
    }
    if (mem_offset64(p, NOFD, CPR_MAILBOX_SIZE, &off, &contig) != 0) {
        LOGE(TAG, "rgb.mailbox.mem_offset: errno %d (page kept, unused)", errno);
        return -1;
    }
    if (contig < CPR_MAILBOX_SIZE || (uint64_t)off < CPR_RAM_LO ||
        (uint64_t)off + CPR_MAILBOX_SIZE > CPR_RAM_HI) {
        LOGE(TAG, "rgb.mailbox.phys: phys 0x%llx contiguous %lu: outside 0x%llx..0x%llx or not one "
                  "page (page kept, unused)",
             (unsigned long long)off, (unsigned long)contig, CPR_RAM_LO, CPR_RAM_HI);
        return -1;
    }
    g_mb = (volatile uint32_t *)p;
    g_phys = (uint32_t)off;
    for (unsigned i = 0; i < CPR_MAILBOX_SIZE / 4; i++)
        g_mb[i] = 0;
    g_mb[CPR_H_MAGIC] = CPR_HOST_MAGIC;
    g_mb[CPR_H_VERSION] = CPR_VERSION;
    LOGI(TAG, "mailbox: 4 KiB uncached at virt %p, SH4 phys 0x%08x = bus address (1:1 window)", p,
         (unsigned)g_phys);
    return 0;
#else
    if (!g_mb && !g_alloc_tried) {
        g_alloc_tried = 1;
        LOGW(TAG, "rgb.mailbox.host: no physically contiguous page off the CIC: no RGB route");
    }
    return g_mb ? 0 : -1;
#endif
}

/* g_lock held. */
static int bar_read(void)
{
#ifdef __QNXNTO__
    struct pci_dev_info info;
    void *dev;
    int h;
    if (g_bar.valid)
        return 0;
    if (g_bar_tried)
        return -1;
    g_bar_tried = 1;
    h = pci_attach(0);
    if (h == -1) {
        LOGE(TAG, "rgb.pci.attach: pci_attach errno %d: Carmine's BAR2 unknown", errno);
        return -1;
    }
    memset(&info, 0, sizeof(info));
    info.VendorId = CARMINE_VENDOR;
    info.DeviceId = CARMINE_DEVICE;
    dev = pci_attach_device(NULL, PCI_SHARE | PCI_SEARCH_VENDEV, 0, &info);
    if (!dev) {
        LOGE(TAG, "rgb.pci.attach_device: Carmine %04x:%04x errno %d", CARMINE_VENDOR, CARMINE_DEVICE,
             errno);
        pci_detach(h);
        return -1;
    }
    LOGI(TAG, "Carmine %04x:%04x bus %u devfunc 0x%02x; CpuMemTranslation 0x%llx, "
              "CpuBmstrTranslation 0x%llx",
         info.VendorId, info.DeviceId, info.BusNumber, info.DevFunc,
         (unsigned long long)info.CpuMemTranslation, (unsigned long long)info.CpuBmstrTranslation);
    for (int i = 0; i < 6; i++)
        if (info.PciBaseAddress[i] || info.BaseAddressSize[i])
            LOGI(TAG, "Carmine BAR%d: PCI 0x%llx CPU 0x%llx size 0x%x%s", i,
                 (unsigned long long)info.PciBaseAddress[i], (unsigned long long)info.CpuBaseAddress[i],
                 (unsigned)info.BaseAddressSize[i], PCI_IS_IO(info.PciBaseAddress[i]) ? " (I/O)" : "");
    if (info.CpuBmstrTranslation)
        LOGW(TAG, "rgb.pci.bmstr_translation: bus masters see host RAM at phys + 0x%llx, but the "
                  "mailbox address sent to the DSP is its phys (contract: 1:1)",
             (unsigned long long)info.CpuBmstrTranslation);
    if (PCI_IS_IO(info.PciBaseAddress[2]) || !info.BaseAddressSize[2]) {
        LOGE(TAG, "rgb.pci.bar2: BAR2 is I/O or empty");
    } else {
        g_bar.pci = PCI_MEM_ADDR(info.PciBaseAddress[2]);
        g_bar.cpu = PCI_MEM_ADDR(info.CpuBaseAddress[2]);
        g_bar.size = info.BaseAddressSize[2];
        if (!g_bar.cpu) {
            /* pci_attach_device without PCI_INIT_BASE2 may leave the CPU address out
             * (not known for pci-sh7785): pci = cpu - CpuMemTranslation (hw/pci.h). */
            g_bar.cpu = g_bar.pci + info.CpuMemTranslation;
            LOGW(TAG, "CpuBaseAddress[2] is 0: taken as PciBaseAddress[2] + CpuMemTranslation = 0x%llx",
                 (unsigned long long)g_bar.cpu);
        }
        g_bar.valid = 1;
        LOGI(TAG, "Carmine BAR2 (VRAM): CPU 0x%llx PCI 0x%llx size 0x%llx", (unsigned long long)g_bar.cpu,
             (unsigned long long)g_bar.pci, (unsigned long long)g_bar.size);
    }
    /* BAR3: Carmine registers (on B1107-501-1121A: CPU 0xcc000000, 64 MiB). No fallback through CpuMemTranslation:
     * an empty CpuBaseAddress[3] leaves it unknown and l1_layer.c refuses the route. */
    if (!PCI_IS_IO(info.PciBaseAddress[3]) && info.BaseAddressSize[3] && info.CpuBaseAddress[3]) {
        g_bar3.pci = PCI_MEM_ADDR(info.PciBaseAddress[3]);
        g_bar3.cpu = PCI_MEM_ADDR(info.CpuBaseAddress[3]);
        g_bar3.size = info.BaseAddressSize[3];
        g_bar3.valid = 1;
    } else {
        LOGE(TAG, "rgb.pci.bar3: BAR3 (registers) is I/O, empty or has no CPU address");
    }
    if (pci_detach_device(dev) != 0)
        LOGW(TAG, "rgb.pci.detach_device: errno %d", errno);
    if (pci_detach((unsigned)h) != 0)
        LOGW(TAG, "rgb.pci.detach: errno %d", errno);
    return g_bar.valid ? 0 : -1;
#else
    return g_bar.valid ? 0 : -1;
#endif
}

int cpr_prepare(void)
{
    int rc;
    pthread_mutex_lock(&g_lock);
    rc = mailbox_alloc();
    if (rc == 0)
        rc = bar_read();
    pthread_mutex_unlock(&g_lock);
    return rc;
}

int cpr_ready(void)
{
    int r;
    pthread_mutex_lock(&g_lock);
    r = g_mb && g_bar.valid;
    pthread_mutex_unlock(&g_lock);
    return r;
}

volatile uint32_t *cpr_mailbox(void)
{
    volatile uint32_t *m;
    pthread_mutex_lock(&g_lock);
    m = g_mb;
    pthread_mutex_unlock(&g_lock);
    return m;
}

uint32_t cpr_mailbox_bus(void)
{
    uint32_t b;
    pthread_mutex_lock(&g_lock);
    b = g_phys;
    pthread_mutex_unlock(&g_lock);
    return b;
}

void cpr_set_stream_on(int on)
{
    pthread_mutex_lock(&g_lock);
    g_stream_on = on && g_mb && g_bar.valid;
    pthread_mutex_unlock(&g_lock);
}

int cpr_stream_on(void)
{
    int r;
    pthread_mutex_lock(&g_lock);
    r = g_stream_on;
    pthread_mutex_unlock(&g_lock);
    return r;
}

/* g_lock held: the DSP clock control for session s (rgb_mailbox.h). Enable 0 first, the
 * fields, enable 1 last, as for the RGB host block; the DSP clock block's magic, seq and session
 * echo are cleared first, so cicaalive never takes the last session's snapshot for this one (the DSP
 * publishes nothing for s before this stream's first SEI, which comes after this). */
static void clock_control(uint32_t s)
{
    g_mb[CPC_H_ENABLE] = 0;
    g_mb[CPC_D_MAGIC] = 0;
    g_mb[CPC_D_SEQ] = 0;
    g_mb[CPC_D_SESSION] = 0;
    g_mb[CPC_H_MAGIC] = CPC_HOST_MAGIC;
    g_mb[CPC_H_VERSION] = CPC_VERSION;
    g_mb[CPC_H_SESSION] = s;
    g_mb[CPC_H_PERIOD_MS] = CPC_PERIOD_MS;
    g_mb[CPC_H_RSV0] = 0;
    g_mb[CPC_H_RSV1] = 0;
    g_mb[CPC_H_RSV2] = 0;
    g_mb[CPC_H_ENABLE] = 1u;
    g_clock_on = 1;
}

uint32_t cpr_session_begin(void)
{
    struct timespec t;
    uint32_t s;
    pthread_mutex_lock(&g_lock);
    if (!g_stream_on || !g_mb) {
        if (g_mb && g_clock_on)
            g_mb[CPC_H_ENABLE] = 0;
        g_clock_on = 0;
        g_session = 0;
        g_sent = g_drop = g_drop_lo = 0;
        g_sent_on = 0;
        pthread_mutex_unlock(&g_lock);
        return 0;
    }
    clock_gettime(CLOCK_MONOTONIC, &t);
    s = (uint32_t)t.tv_nsec ^ ((uint32_t)t.tv_sec << 20) ^ ((uint32_t)getpid() << 8);
    while (!s || s == g_last_session)
        s = s * 1664525u + 1013904223u;
    g_session = g_last_session = s;
    g_session_gen++;
    /* The DSP starts a new session at done_seq 0. Its block still shows the last session's
     * done_seq until it writes a picture of this one, and a write it makes for a dropped
     * picture may carry the new session echo with that old done_seq; so the host clears the
     * block here (the DSP writes nothing for this session before this stream's first SEI,
     * which comes after this), and rgb_route.c's configure() reads done_seq 0 until the
     * DSP's first picture of the session. */
    g_mb[CPR_D_MAGIC] = 0;
    g_mb[CPR_D_DONE_SEQ] = 0;
    g_mb[CPR_D_SESSION] = 0;
    g_mb[CPR_D_CFG_SEQ] = 0;
    g_mb[CPR_D_DECODED] = 0;
    g_mb[CPR_D_SKIPPED] = 0;
    g_mb[CPR_D_SAME] = 0;
    g_mb[CPR_D_YCC] = 0;
    g_mb[CPR_D_VER] = 0;
    /* sent restarts with the session: 0 until this session's first SEI record is in the ring
     * (that record makes it 1). Before the session word, so a DSP that already sees the new
     * id never reads the old session's count with it. */
    g_sent = g_drop = g_drop_lo = 0;
    g_sent_on = 0;
    g_mb[CPR_H_SENT] = 0;
    g_mb[CPR_H_FLAGS] = 0;
    g_mb[CPR_H_SESSION] = s;
    clock_control(s);
    pthread_mutex_unlock(&g_lock);
    LOGI(TAG, "stream session 0x%08X (mailbox bus 0x%08X); DSP clock block control on, period %u ms",
         (unsigned)s, (unsigned)g_phys, (unsigned)CPC_PERIOD_MS);
    return s;
}

int cpr_clock_offer(uint32_t *phys, uint32_t *session)
{
    int on;
    pthread_mutex_lock(&g_lock);
    on = g_mb && g_stream_on && g_session && g_clock_on;
    if (on) {
        *phys = g_phys;
        *session = g_session;
    }
    pthread_mutex_unlock(&g_lock);
    return on;
}

void cpr_clock_disable(void)
{
    pthread_mutex_lock(&g_lock);
    if (g_mb && g_clock_on) {
        g_mb[CPC_H_ENABLE] = 0;
        LOGI(TAG, "DSP clock block control off (stream end)");
    }
    g_clock_on = 0;
    pthread_mutex_unlock(&g_lock);
}

uint32_t cpr_session(unsigned *gen)
{
    uint32_t s;
    pthread_mutex_lock(&g_lock);
    s = g_session;
    if (gen)
        *gen = g_session_gen;
    pthread_mutex_unlock(&g_lock);
    return s;
}

size_t cpr_sei_record(uint8_t *out, size_t cap, uint32_t *session, uint32_t *bus)
{
    uint32_t s, b;
    size_t n;
    pthread_mutex_lock(&g_lock);
    s = g_stream_on && g_mb ? g_session : 0;
    b = g_phys;
    pthread_mutex_unlock(&g_lock);
    if (!s || cap < 4 + CPR_SEI_LEN)
        return 0;
    n = cpr_sei_build(out + 4, cap - 4, s, b);
    out[0] = 0;
    out[1] = 0;
    out[2] = 0;
    out[3] = (uint8_t)n;
    if (session)
        *session = s;
    if (bus)
        *bus = b;
    return 4 + n;
}

/* Both the polling thread and the producer observe the same 16-bit
 * cumulative counter. Sample it under g_lock: an old sample overtaking a
 * new one would otherwise look like a wrap by almost 65536 frames. */
static int reader_drops_locked(const volatile uint32_t *counter)
{
    uint32_t word = *counter, lo = word & 0xffffu, d;
    if ((word >> 16) != (g_session & 0xffffu) || lo == g_drop_lo)
        return 0;
    d = (lo - g_drop_lo) & 0xffffu;
    g_drop_lo = lo;
    /* Never publish zero while the counter is active. */
    g_drop = g_drop + d < g_sent ? g_drop + d : g_sent - 1;
    return 1;
}

void cpr_frame_sent(uint32_t sei_session, uint64_t arrival_us, const volatile uint32_t *counter)
{
    pthread_mutex_lock(&g_lock);
    if (g_mb && g_stream_on && g_session) {
        if (!g_sent_on && sei_session == g_session) {
            g_sent_on = 1;               /* the session's first SEI record: the DSP resets here */
            g_sent = 0;
        }
        if (g_sent_on) {
            g_sent++;
            g_arrival[g_sent % CPR_ARRIVALS] = arrival_us;
            reader_drops_locked(counter);
            g_mb[CPR_H_SENT] = g_sent - g_drop;   /* one aligned word store */
        }
    }
    pthread_mutex_unlock(&g_lock);
}

uint32_t cpr_frame_tag(uint32_t sei_session)
{
    uint32_t t = 0;
    pthread_mutex_lock(&g_lock);
    if (g_mb && g_stream_on && g_session && (g_sent_on || sei_session == g_session))
        t = g_session << 16 | 1u;
    pthread_mutex_unlock(&g_lock);
    return t;
}

void cpr_reader_dropped(const volatile uint32_t *counter)
{
    pthread_mutex_lock(&g_lock);
    if (g_mb && g_stream_on && g_session && g_sent_on && reader_drops_locked(counter))
        g_mb[CPR_H_SENT] = g_sent - g_drop;
    pthread_mutex_unlock(&g_lock);
}

uint32_t cpr_sent(uint32_t *session)
{
    uint32_t n;
    pthread_mutex_lock(&g_lock);
    n = g_sent - g_drop;
    if (session)
        *session = g_session;
    pthread_mutex_unlock(&g_lock);
    return n;
}

int cpr_sent_arrival(uint32_t session, uint32_t n, uint64_t *arrival_us)
{
    int rc = -1;
    pthread_mutex_lock(&g_lock);
    if (n)
        n += g_drop;                     /* n counts without the dropped ones */
    if (session && session == g_session && g_sent_on && n && n <= g_sent && g_sent - n < CPR_ARRIVALS) {
        *arrival_us = g_arrival[n % CPR_ARRIVALS];
        rc = 0;
    }
    pthread_mutex_unlock(&g_lock);
    return rc;
}

void cpr_host_configure(const struct cpr_config *c)
{
    pthread_mutex_lock(&g_lock);
    if (g_mb) {
        /* The DSP reads the host block (+0x00..+0x3b) in one ascending burst and latches only on a cfg_seq it
         * has not seen with enable 1: enable goes 0 first and 1 last, cfg_seq after the
         * fields, so a burst that sees the new cfg_seq with enable 1 also saw the new fields. */
        g_mb[CPR_H_ENABLE] = 0;
        g_mb[CPR_H_MAGIC] = CPR_HOST_MAGIC;
        g_mb[CPR_H_VERSION] = CPR_VERSION;
        g_mb[CPR_H_FMT] = c->fmt;
        g_mb[CPR_H_WIDTH] = c->width;
        g_mb[CPR_H_HEIGHT] = c->height;
        g_mb[CPR_H_STRIDE] = c->stride;
        g_mb[CPR_H_BUF0] = c->buf_bus[0];
        g_mb[CPR_H_BUF1] = c->buf_bus[1];
        g_mb[CPR_H_BUF2] = c->buf_bus[2];
        g_mb[CPR_H_ACK_SEQ] = c->ack_seq;
        g_mb[CPR_H_SESSION] = g_session;
        g_mb[CPR_H_CFG_SEQ] = c->cfg_seq;
        g_mb[CPR_H_ENABLE] = 1;
    }
    pthread_mutex_unlock(&g_lock);
}

void cpr_host_disable(void)
{
    pthread_mutex_lock(&g_lock);
    if (g_mb)
        g_mb[CPR_H_ENABLE] = 0;
    pthread_mutex_unlock(&g_lock);
}

void cpr_bar2(struct cpr_bar *b)
{
    pthread_mutex_lock(&g_lock);
    *b = g_bar;
    pthread_mutex_unlock(&g_lock);
}

void cpr_bar3(struct cpr_bar *b)
{
    pthread_mutex_lock(&g_lock);
    *b = g_bar3;
    pthread_mutex_unlock(&g_lock);
}

int cpr_vram_bus(uint64_t paddr, uint64_t len, uint32_t *bus)
{
    struct cpr_bar b;
    uint64_t v;
    cpr_bar2(&b);
    if (!b.valid || paddr < b.cpu || len > b.size || paddr - b.cpu > b.size - len)
        return -1;
    v = paddr - b.cpu + b.pci;
    if (v + len > 0x100000000ull)
        return -1;
    *bus = (uint32_t)v;
    return 0;
}

#undef TAG
