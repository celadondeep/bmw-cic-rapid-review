/*
 * The iPhone's CDC NCM function as an lwIP network interface (cp_net.h).
 *
 * RX: one reader thread does bulk IN transfers of up to dwNtbInMaxSize, cuts
 * each NTB16 into Ethernet frames (ncm.c), in place in the platform's buffer,
 * copies each into a pool pbuf and hands them to lwIP itself, under the core
 * lock once per transfer (no tcpip mailbox, no thread switch per frame), then
 * sends one ACK for the transfer. TX: lwIP's linkoutput copies the frame into a queue; the
 * writer thread puts it in an NTB16 of its own and writes that in one bulk OUT
 * transfer, without the core lock. If the writer thread cannot start, linkoutput
 * does all of that itself, under the lock.
 *
 * Only lwIP headers here, no system socket headers: lwIP's sockets.h has its
 * own struct sockaddr.
 */
#include "cp_net.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "lwip/ethip6.h"
#include "lwip/init.h"
#include "lwip/ip6_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/priv/tcp_priv.h"
#include "lwip/sys.h"
#include "lwip/tcp.h"
#include "lwip/tcpip.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"

#include "cp_cycles.h"
#include "cp_log.h"
#include "lwip/stats.h"
#include "ncm.h"

#define TAG "net"
/* Our largest bulk IN transfer, and the NTB size we ask the phone for
 * (SET_NTB_INPUT_SIZE). 16 KB: Linux's cdc_ncm default (CDC_NCM_NTB_DEF_SIZE_RX)
 * and the largest bulk IN that works reliably on the CIC's io-usb (larger reads
 * such as 32 KB crash io-usb as soon as NCM frames arrive). */
#define RX_CAP 16384
/* One frame per NTB: headers + alignment padding + a 1514-byte frame. */
#define TX_CAP 4096
#define TX_SLOTS 128            /* frames waiting for the writer: ~150 ms at 1.2 ms a transfer */
#define TX_FRAME 1600
#define READ_TIMEOUT_MS 500
#define CONTROL_TIMEOUT_MS 1000
#define TIMING_WINDOW_MS 5000   /* one "timing net" line each way every 5 s */
/* Frames handed to lwIP under one core lock. A 16 KB NTB holds ~11 full-size frames; more small ones go in more
 * batches of the same transfer. */
#define RX_BATCH 32

/* A bulk IN read that returned data after waiting longer than this, while transfers were flowing (at least
 * ACTIVE_XFERS in the second before), gets a LOGW: the phone paused or io-usb held the transfer. */
#define LONG_READ_US 150000u
#define ACTIVE_XFERS 25
#define LONG_READ_LOGS 3        /* LOGWs per timing window; the rest are only counted */

/* src/lwip_port/sys_arch.c: condition variable signals made, and left out for want of a waiter. */
extern volatile unsigned long cp_lwip_signals, cp_lwip_signals_skipped;
/* lwIP's checksum (inet_chksum.c, LWIP_CHKSUM_ALGORITHM in lwipopts.h); LWIP_CHKSUM is cp_lwip_chksum below. */
u16_t lwip_standard_chksum(const void *dataptr, int len);

/* Kinds of frames handed to lwIP, for the per-kind cycles of the timing net rx line. */
enum { KIND_TCP, KIND_UDP, KIND_OTHER, KINDS };
/* Where a pure TCP ACK lwIP sends comes from (pure_ack), for the timing net tx line. */
enum { ACK_OTHER, ACK_INLINE, ACK_FLUSH, ACK_ORIGINS };

struct tx_slot {
    size_t len;
    uint64_t queued_us;
    uint8_t f[TX_FRAME];
};

struct cp_net {
    struct cp_usb_ncm *ncm;
    struct netif netif;
    struct ncm_params params;
    uint8_t mac[6];
    char mac_text[18];
    size_t rx_cap;
    struct pbuf *rxq[RX_BATCH];     /* reader: frames copied, not yet given to lwIP */
    unsigned nrxq;
    uint8_t tx[TX_CAP];
    uint16_t sequence;
    /* The TX queue. txm guards head, count, tx_stop, txq and what the writer adds to txt; slots
     * [head, head + count) belong to the writer, which reads them without txm (linkoutput only adds behind them). */
    struct tx_slot *slots;          /* NULL: no writer thread */
    unsigned head, count;
    unsigned long tx_queued;        /* core lock: frames ever queued (the frame log) */
    int tx_stop;
    pthread_mutex_t txm;
    pthread_cond_t txc;
    pthread_t writer;
    int writer_waiting;             /* txm: the writer is in its wait; linkoutput signals txc only then */
    struct {
        unsigned frames, full, max_count, wakes, wakes_skipped;
        unsigned long long wait_us;
        unsigned wait_max_us;
    } txq;
    /* The writer's thread CPU, read by the writer itself at most every 100 ms (wcpu_at, its clock): wcpu_us under
     * txm; wcpu0 the value at the last txq line. */
    uint64_t wcpu_us, wcpu_at, wcpu0;
    int ack_origin;                 /* core lock: ACK_INLINE / ACK_FLUSH while the reader hands frames in */
    unsigned acks[ACK_ORIGINS];     /* core lock: pure ACKs queued, by origin, since the last tx line */
    pthread_t reader;
    int reader_running;
    volatile int stop;
    unsigned long rx_frames, rx_dropped, tx_frames, tx_failed, bad_blocks;
    int xfer_tcp;                   /* reader: a TCP frame went to lwIP in the current transfer */
    /* reader: is traffic flowing (ACTIVE_XFERS transfers in the last full second), for the long-read LOGW */
    uint64_t act_start_us;
    unsigned act_xfers;
    int active;

    /* Timing windows.
     * rx: reader thread only. tx: under the core lock (link_output and the
     * tcpip thread's timer), with the writer thread under txm. Microseconds. */
    struct {
        uint64_t start_us, cpu0_us;
        unsigned xfers, full, frames, max_frames, max_bytes;
        unsigned long long bytes;
        /* cp_cycles_ns (cp_cycles.h): the copies out of the USB buffer into pbufs; lwIP's handling of the frames
         * (ethernet_input .. tcp_input, the socket hand-off, ACKs queued, the transfer's ACK flush) under the core
         * lock; the wait for that lock. Per transfer the copy's cost per byte, the lowest of the window (no
         * preemption in it) for transfers of 1 KB or more. cyc0: the cycle clock at the window's start, to check
         * it against CLOCK_MONOTONIC. */
        uint64_t copy_ns, input_ns, lock_ns, cyc0;
        unsigned long long copy_bytes, input_bytes;
        unsigned input_frames, copy_min_x10, lock_max_us, held_max_us, held_max_frames;
        unsigned tcp_chkerr0, udp_chkerr0;
        /* Each frame's lwIP input by kind (from the end of the one before: the lock-held time split up), and the
         * ACK flush at a transfer's end. */
        uint64_t kind_ns[KINDS], flush_ns;
        unsigned kind_n[KINDS], flushes, tcp_xfers;
        /* The bulk IN reads that returned data: the longest wait, and how many waited over LONG_READ_US with
         * traffic flowing. */
        unsigned read_wait_max_us, long_reads;
        unsigned long signals0, skipped0;
    } rxt;
    struct {
        uint64_t start_us, cpu0_us;
        unsigned n, max_us;
        unsigned long long sum_us, bytes;
    } txt;
};

static uint64_t now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

static uint64_t thread_cpu_us(void)
{
#ifdef CLOCK_THREAD_CPUTIME_ID
    struct timespec t;
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t) == 0)
        return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
#endif
    return 0;
}

static int thread_prio(void)
{
    struct sched_param sp;
    int policy;
    return pthread_getschedparam(pthread_self(), &policy, &sp) == 0 ? sp.sched_priority : -1;
}

/* ---------------- lwIP, once ---------------- */

static pthread_once_t lwip_once = PTHREAD_ONCE_INIT;
static int lwip_state = -1;

static void tcpip_ready(void *arg)
{
    sys_sem_signal((sys_sem_t *)arg);
}

static void lwip_start(void)
{
    sys_sem_t ready;
    if (sys_sem_new(&ready, 0) != ERR_OK) {
        LOGE(TAG, "lwIP: no semaphore");
        return;
    }
    tcpip_init(tcpip_ready, &ready);
    sys_arch_sem_wait(&ready, 0);
    sys_sem_free(&ready);
    lwip_state = 0;
    LOGI(TAG, "lwIP %s started", LWIP_VERSION_STRING);
}

int cp_net_init(void)
{
    pthread_once(&lwip_once, lwip_start);
    return lwip_state;
}

/* ---------------- frame log ---------------- */

#define FRAME_LOG_MAX 40   /* frames logged each way per link */

/* One line per frame for the first FRAME_LOG_MAX each way: whether the
 * destination is ours, ethertype, and for IPv6 the protocol with
 * the ICMPv6 type or the TCP/UDP ports and TCP flags, so initial link bring-up
 * traffic is visible in the log. */
static void frame_log(struct cp_net *n, const char *dir, unsigned long count, const uint8_t *f, size_t len)
{
    char what[64] = "";
    const char *to;
    unsigned type;
    if (count >= FRAME_LOG_MAX || len < 14)
        return;
    type = (unsigned)(f[12] << 8 | f[13]);
    to = (f[0] & 1) ? "multicast" : memcmp(f, n->mac, 6) == 0 ? "us" : "NOT us";
    if (type == 0x86dd && len >= 54) {
        const uint8_t *ip = f + 14, *l4 = f + 54;
        unsigned nh = ip[6];
        if (nh == 58 && len >= 55)
            snprintf(what, sizeof(what), "ICMPv6 type %u", l4[0]);
        else if (nh == 6 && len >= 68)
            snprintf(what, sizeof(what), "TCP %u -> %u flags 0x%02x", l4[0] << 8 | l4[1],
                     l4[2] << 8 | l4[3], l4[13]);
        else if (nh == 17 && len >= 58)
            snprintf(what, sizeof(what), "UDP %u -> %u", l4[0] << 8 | l4[1], l4[2] << 8 | l4[3]);
        else
            snprintf(what, sizeof(what), "next header %u", nh);
        LOGI(TAG, "%s #%lu: to %s, %u bytes, IPv6 %s", dir, count + 1, to, (unsigned)len, what);
    } else {
        LOGI(TAG, "%s #%lu: to %s, ethertype 0x%04x, %u bytes", dir, count + 1, to, type, (unsigned)len);
    }
}

/* ---------------- TX ---------------- */

/* A pure TCP ACK over IPv6 (no payload; flags ACK, nothing else of SYN/FIN/RST/PSH/URG). */
static int pure_ack(const uint8_t *f, size_t len)
{
    unsigned plen, hl;
    if (len < 54 + 20 || f[12] != 0x86 || f[13] != 0xdd || f[20] != 6)
        return 0;
    plen = (unsigned)(f[18] << 8 | f[19]);
    hl = (unsigned)(f[54 + 12] >> 4) * 4u;
    return plen == hl && (f[54 + 13] & 0x3f) == 0x10;
}

/* Core lock held: counts a pure ACK by where it comes from (the reader's frames, its flush, another thread). */
static void count_ack(struct cp_net *n, const uint8_t *f, size_t len)
{
    if (pure_ack(f, len))
        n->acks[n->ack_origin]++;
}

/* Core lock held for the whole transfer (no writer thread). */
static err_t link_direct(struct cp_net *n, struct pbuf *p)
{
    size_t at;
    int total = ncm_build_ntb16(&n->params, n->sequence, p->tot_len, n->tx, sizeof(n->tx), &at);
    if (total < 0) {
        n->tx_failed++;
        LOGW(TAG, "frame of %u bytes does not fit an NTB (out max %lu)", (unsigned)p->tot_len,
             (unsigned long)n->params.out_max);
        return ERR_IF;
    }
    n->sequence++;
    pbuf_copy_partial(p, n->tx + at, p->tot_len, 0);
    count_ack(n, n->tx + at, p->tot_len);
    frame_log(n, "tx", n->tx_frames + n->tx_failed, n->tx + at, p->tot_len);
    {
        /* The bulk OUT is synchronous and runs with the core lock held: no
         * received frame is processed meanwhile, so its time is logged. */
        uint64_t t0 = now_us();
        int rc = n->ncm->write(n->ncm, n->tx, (size_t)total);
        unsigned d = (unsigned)(now_us() - t0);
        n->txt.n++;
        n->txt.sum_us += d;
        n->txt.bytes += (unsigned)total;
        if (d > n->txt.max_us)
            n->txt.max_us = d;
        if (rc != 0) {
            if (!n->tx_failed++)
                LOGW(TAG, "NCM bulk out failed");
            return ERR_IF;
        }
    }
    n->tx_frames++;
    return ERR_OK;
}

/* Without txm and the core lock: one transfer of the first queued frame, in an NTB of its own. */
static int writer_send(struct cp_net *n, unsigned head)
{
    const struct tx_slot *s = &n->slots[head % TX_SLOTS];
    size_t at;
    int total = ncm_build_ntb16(&n->params, n->sequence, s->len, n->tx, sizeof(n->tx), &at);
    if (total < 0) {
        LOGW(TAG, "frame of %u bytes does not fit an NTB (out max %lu)", (unsigned)s->len,
             (unsigned long)n->params.out_max);
        return -1;
    }
    memcpy(n->tx + at, s->f, s->len);
    n->sequence++;
    return n->ncm->write(n->ncm, n->tx, (size_t)total);
}

static void *writer_main(void *arg)
{
    struct cp_net *n = arg;
    pthread_mutex_lock(&n->txm);
    for (;;) {
        unsigned head, d, w;
        struct tx_slot *s;
        uint64_t t0, t1, cpu = 0;
        int rc, first = 0, sampled = 0;
        while (!n->count && !n->tx_stop) {
            n->writer_waiting = 1;
            pthread_cond_wait(&n->txc, &n->txm);
            n->writer_waiting = 0;
        }
        if (!n->count)
            break;                  /* stopped, and everything is out */
        head = n->head;
        pthread_mutex_unlock(&n->txm);
        t0 = now_us();
        rc = writer_send(n, head);
        t1 = now_us();
        if (t1 - n->wcpu_at >= 100000u) {
            /* only the writer writes wcpu_at; wcpu_us is read by tx_timing under txm */
            cpu = thread_cpu_us();
            n->wcpu_at = t1;
            sampled = 1;
        }
        pthread_mutex_lock(&n->txm);
        if (sampled) {
            n->wcpu_us = cpu;
            sampled = 0;
        }
        d = (unsigned)(t1 - t0);
        n->txt.n++;
        n->txt.sum_us += d;
        if (d > n->txt.max_us)
            n->txt.max_us = d;
        s = &n->slots[head % TX_SLOTS];
        w = (unsigned)(t0 - s->queued_us);
        n->txq.frames++;
        n->txq.wait_us += w;
        if (w > n->txq.wait_max_us)
            n->txq.wait_max_us = w;
        n->txt.bytes += s->len;
        n->head = (head + 1) % TX_SLOTS;
        n->count--;
        if (rc != 0) {
            first = !n->tx_failed;
            n->tx_failed++;
            if (n->tx_stop)
                n->count = 0;       /* the phone is gone: each frame left would take its time-out */
        } else {
            n->tx_frames++;
        }
        if (first) {
            pthread_mutex_unlock(&n->txm);
            LOGW(TAG, "NCM bulk out failed");
            pthread_mutex_lock(&n->txm);
        }
    }
    pthread_mutex_unlock(&n->txm);
    return NULL;
}

/* Core lock held. ERR_MEM when the queue is full: TCP sends it again, a datagram is lost. */
static err_t link_queue(struct cp_net *n, struct pbuf *p)
{
    struct tx_slot *s;
    unsigned count;
    if (p->tot_len > TX_FRAME) {
        LOGW(TAG, "frame of %u bytes is too long to send", (unsigned)p->tot_len);
        return ERR_IF;
    }
    pthread_mutex_lock(&n->txm);
    count = n->count;
    if (count >= TX_SLOTS || n->tx_stop) {
        int first = !n->txq.full++;
        pthread_mutex_unlock(&n->txm);
        if (first)
            LOGW(TAG, "TX queue full (%u frames): frame dropped", count);
        return ERR_MEM;
    }
    s = &n->slots[(n->head + count) % TX_SLOTS];
    pthread_mutex_unlock(&n->txm);
    /* The slot behind the queue is ours alone: only linkoutput adds (core lock), the writer only takes. */
    pbuf_copy_partial(p, s->f, p->tot_len, 0);
    s->len = p->tot_len;
    s->queued_us = now_us();
    count_ack(n, s->f, s->len);
    frame_log(n, "tx", n->tx_queued++, s->f, s->len);
    pthread_mutex_lock(&n->txm);
    n->count++;
    if (n->count > n->txq.max_count)
        n->txq.max_count = n->count;
    /* A writer not in its wait sees count before it waits again: no signal (on QNX one is a kernel call). */
    if (n->writer_waiting) {
        pthread_cond_signal(&n->txc);
        n->txq.wakes++;
    } else {
        n->txq.wakes_skipped++;
    }
    pthread_mutex_unlock(&n->txm);
    return ERR_OK;
}

static err_t link_output(struct netif *netif, struct pbuf *p)
{
    struct cp_net *n = netif->state;
    return n->slots ? link_queue(n, p) : link_direct(n, p);
}

static err_t netif_setup(struct netif *netif)
{
    struct cp_net *n = netif->state;
    unsigned mtu = n->ncm->max_segment > 14 ? n->ncm->max_segment - 14u : 1500u;
    if (mtu > 1500 || mtu < 1280)  /* IPv6 needs 1280 */
        mtu = 1500;
    netif->name[0] = 'n';
    netif->name[1] = 'c';
    netif->hwaddr_len = 6;
    memcpy(netif->hwaddr, n->mac, 6);
    netif->mtu = (u16_t)mtu;
    netif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHERNET | NETIF_FLAG_MLD6;
    netif->output_ip6 = ethip6_output;
    netif->linkoutput = link_output;
    return ERR_OK;
}

/* ---------------- RX ---------------- */

/* Core lock held. reader_input: the NCM reader is handing a transfer's frames to lwIP (rx_deliver), so its
 * flush_acks follows. */
static int reader_input;

void cp_net_ack_hook(struct tcp_pcb *pcb)
{
    /* Only for frames from the reader: another netif's (the host tests' loopback) has no flush after it, and keeps
     * lwIP's own rule. */
    if (reader_input)
        tcp_clear_flags(pcb, TF_ACK_DELAY);             /* only marked: flush_acks sends it at the transfer's end */
}

/* Every checksum lwIP computes (LWIP_CHKSUM in lwipopts.h). Those of 512 bytes or more (received and sent data,
 * not headers) are timed for the timing net rx line; under the core lock, as all of lwIP. */
static uint64_t chk_ns;
static unsigned long long chk_bytes;

u16_t cp_lwip_chksum(const void *dataptr, int len)
{
    uint64_t t0;
    u16_t sum;
    if (len < 512)
        return lwip_standard_chksum(dataptr, len);
    t0 = cp_cycles_ns();
    sum = lwip_standard_chksum(dataptr, len);
    chk_ns += cp_cycles_diff(cp_cycles_ns(), t0);
    chk_bytes += (unsigned)len;
    return sum;
}

/* Core lock held, after one bulk IN transfer's frames: the ACK lwIP's rule left for its fast
 * timer (an odd last segment) goes now, as tcp_fasttmr would send it. */
static void flush_acks(void)
{
    struct tcp_pcb *pcb;
    for (pcb = tcp_active_pcbs; pcb; pcb = pcb->next) {
        if (pcb->flags & TF_ACK_DELAY) {
            tcp_ack_now(pcb);
            tcp_output(pcb);
            tcp_clear_flags(pcb, TF_ACK_DELAY | TF_ACK_NOW);
        }
    }
}

/* Reader: the frames copied so far to lwIP, under one core lock; at a transfer's end (last) with its ACK flush. */
static void rx_deliver(struct cp_net *n, int last, unsigned in_xfer)
{
    unsigned i, k = n->nrxq;
    uint64_t t0, t1, t2, prev;
    int flush = last && in_xfer;
    if (!k && !flush)
        return;
    t0 = cp_cycles_ns();
    LOCK_TCPIP_CORE();
    t1 = prev = cp_cycles_ns();
    n->ack_origin = ACK_INLINE;
    reader_input = 1;
    for (i = 0; i < k; i++) {
        struct pbuf *p = n->rxq[i];
        const uint8_t *f = p->payload;      /* the frame's first pool pbuf: at least 21 bytes of it, or KIND_OTHER */
        int kind = p->len > 20 && f[12] == 0x86 && f[13] == 0xdd
                       ? (f[20] == 6 ? KIND_TCP : f[20] == 17 ? KIND_UDP : KIND_OTHER) : KIND_OTHER;
        uint64_t now;
        if (kind == KIND_TCP)
            n->xfer_tcp = 1;
        n->rxt.input_bytes += p->tot_len;
        /* ethernet_input (netif_setup): takes p in every case */
        if (n->netif.input(p, &n->netif) != ERR_OK) {
            pbuf_free(p);
            n->rx_dropped++;
        } else {
            n->rx_frames++;
        }
        now = cp_cycles_ns();
        n->rxt.kind_ns[kind] += cp_cycles_diff(now, prev);
        n->rxt.kind_n[kind]++;
        prev = now;
    }
    reader_input = 0;
    if (flush) {
        n->ack_origin = ACK_FLUSH;
        flush_acks();
    }
    n->ack_origin = ACK_OTHER;
    t2 = cp_cycles_ns();
    if (flush) {
        n->rxt.flush_ns += cp_cycles_diff(t2, prev);
        n->rxt.flushes++;
    }
    UNLOCK_TCPIP_CORE();
    n->nrxq = 0;
    n->rxt.input_frames += k;
    t2 = cp_cycles_diff(t2, t1);    /* held */
    t1 = cp_cycles_diff(t1, t0);    /* waited */
    n->rxt.input_ns += t2;
    n->rxt.lock_ns += t1;
    if (t1 / 1000 > n->rxt.lock_max_us)
        n->rxt.lock_max_us = (unsigned)(t1 / 1000);
    /* The longest the reader kept the core lock (socket calls and lwIP's timers wait that long at most for it) */
    if (t2 / 1000 > n->rxt.held_max_us) {
        n->rxt.held_max_us = (unsigned)(t2 / 1000);
        n->rxt.held_max_frames = k;
    }
}

static void on_frame(void *user, const uint8_t *frame, size_t len)
{
    struct cp_net *n = user;
    struct pbuf *p;
    uint64_t t0;
    frame_log(n, "rx", n->rx_frames + n->rx_dropped + n->nrxq, frame, len);
    p = pbuf_alloc(PBUF_RAW, (u16_t)len, PBUF_POOL);
    if (!p) {
        if (!(n->rx_dropped++ % 100))
            LOGW(TAG, "out of pbufs: %lu frames dropped", n->rx_dropped);
        return;
    }
    t0 = cp_cycles_ns();
    pbuf_take(p, frame, (u16_t)len);
    n->rxt.copy_ns += cp_cycles_diff(cp_cycles_ns(), t0);
    n->rxt.copy_bytes += len;
    n->rxq[n->nrxq++] = p;
    if (n->nrxq == RX_BATCH)
        rx_deliver(n, 0, 0);
}

/* Cycles per item of ns spent on n items; 0 for none. */
static unsigned cyc_per(uint64_t ns, unsigned n)
{
    return n ? (unsigned)(ns * CP_CYCLES_MHZ / 1000u / n) : 0u;
}

static void rx_timing(struct cp_net *n, uint64_t now)
{
    uint64_t cyc = cp_cycles_ns(), cpu = thread_cpu_us();
    uint64_t cyc_ns = cp_cycles_diff(cyc, n->rxt.cyc0), mono_ns = (now - n->rxt.start_us) * 1000u;
    double secs = (double)(now - n->rxt.start_us) / 1e6;
    unsigned tcp_chk, udp_chk;
    unsigned long signals = cp_lwip_signals, skipped = cp_lwip_signals_skipped;
    uint64_t ck_ns;
    unsigned long long ck_bytes;
    LOCK_TCPIP_CORE();
    tcp_chk = lwip_stats.tcp.chkerr;
    udp_chk = lwip_stats.udp.chkerr;
    ck_ns = chk_ns;
    ck_bytes = chk_bytes;
    chk_ns = 0;
    chk_bytes = 0;
    UNLOCK_TCPIP_CORE();
    if (n->rxt.xfers) {
        char cycf[512];
        /* Only print cycle fields when the cycle clock is valid and agrees with CLOCK_MONOTONIC over this
         * window (cp_cycles.h). */
        if (!cp_cycles_valid()) {
            snprintf(cycf, sizeof(cycf), "cyc fields invalid (no cycle clock: see its setup line)");
        } else if (!cp_cycles_window_ok(cyc_ns, mono_ns)) {
            snprintf(cycf, sizeof(cycf), "cyc fields invalid (the cycle clock ran %.3f s in %.3f s)",
                     (double)cyc_ns / 1e9, (double)mono_ns / 1e9);
        } else {
            unsigned copy = cp_cycles_per_byte_x10(n->rxt.copy_ns, n->rxt.copy_bytes);
            unsigned in_b = cp_cycles_per_byte_x10(n->rxt.input_ns, n->rxt.input_bytes);
            unsigned in_f = n->rxt.input_frames
                                ? (unsigned)(n->rxt.input_ns * CP_CYCLES_MHZ / 1000u / n->rxt.input_frames) : 0;
            unsigned ck = cp_cycles_per_byte_x10(ck_ns, ck_bytes);
            snprintf(cycf, sizeof(cycf), "copy %u.%u cyc/B (min %u.%u), lwIP in %u cyc/frame = %u.%u cyc/B "
                     "(tcp %u cyc x %u, udp %u x %u, other %u x %u, ACK flush %u x %u; checksum %u.%u cyc/B), "
                     "core lock wait %llu ms (max %.1f), held max %.1f ms (%u frames)", copy / 10, copy % 10,
                     n->rxt.copy_min_x10 == ~0u ? 0 : n->rxt.copy_min_x10 / 10,
                     n->rxt.copy_min_x10 == ~0u ? 0 : n->rxt.copy_min_x10 % 10, in_f, in_b / 10, in_b % 10,
                     cyc_per(n->rxt.kind_ns[KIND_TCP], n->rxt.kind_n[KIND_TCP]), n->rxt.kind_n[KIND_TCP],
                     cyc_per(n->rxt.kind_ns[KIND_UDP], n->rxt.kind_n[KIND_UDP]), n->rxt.kind_n[KIND_UDP],
                     cyc_per(n->rxt.kind_ns[KIND_OTHER], n->rxt.kind_n[KIND_OTHER]), n->rxt.kind_n[KIND_OTHER],
                     cyc_per(n->rxt.flush_ns, n->rxt.flushes), n->rxt.flushes, ck / 10, ck % 10,
                     (unsigned long long)(n->rxt.lock_ns / 1000000u), n->rxt.lock_max_us / 1000.0,
                     n->rxt.held_max_us / 1000.0, n->rxt.held_max_frames);
        }
        LOGI(TAG, "timing net rx %.1f s: %u bulk IN transfers (%u with TCP), %llu KB, %u full (%lu bytes: "
                  "the phone had more), %u frames (max %u, %u bytes in one), bulk IN wait max %.1f ms "
                  "(%u over %u ms) | read %s: %s | condvar signals %lu (%lu without a waiter, not made) | "
                  "checksum errors tcp %u udp %u | NCM reader cpu %llu ms (%.1f%%), prio %d",
             secs, n->rxt.xfers, n->rxt.tcp_xfers, n->rxt.bytes / 1024, n->rxt.full, (unsigned long)n->rx_cap,
             n->rxt.frames, n->rxt.max_frames, n->rxt.max_bytes, n->rxt.read_wait_max_us / 1000.0,
             n->rxt.long_reads, LONG_READ_US / 1000u, n->ncm->in_mode ? n->ncm->in_mode : "in place", cycf,
             signals - n->rxt.signals0, skipped - n->rxt.skipped0,
             (u16_t)(tcp_chk - n->rxt.tcp_chkerr0), (u16_t)(udp_chk - n->rxt.udp_chkerr0),
             (unsigned long long)(cpu - n->rxt.cpu0_us) / 1000,
             secs > 0 ? (double)(cpu - n->rxt.cpu0_us) / 1e4 / secs : 0.0, thread_prio());
    }
    if ((u16_t)(tcp_chk - n->rxt.tcp_chkerr0) || (u16_t)(udp_chk - n->rxt.udp_chkerr0))
        LOGE(TAG, "%u TCP and %u UDP checksum errors in %.1f s: frames reach lwIP damaged (USB buffer read?)",
             (u16_t)(tcp_chk - n->rxt.tcp_chkerr0), (u16_t)(udp_chk - n->rxt.udp_chkerr0), secs);
    memset(&n->rxt, 0, sizeof(n->rxt));
    n->rxt.start_us = now;
    n->rxt.cyc0 = cyc;
    n->rxt.cpu0_us = cpu;
    n->rxt.copy_min_x10 = ~0u;
    n->rxt.tcp_chkerr0 = tcp_chk;
    n->rxt.udp_chkerr0 = udp_chk;
    n->rxt.signals0 = signals;
    n->rxt.skipped0 = skipped;
}

/* Reader: one received transfer, in place in the platform's buffer. */
static void rx_transfer(struct cp_net *n, const uint8_t *data, size_t got)
{
    unsigned long before = n->rx_frames + n->rx_dropped;
    uint64_t copy0 = n->rxt.copy_ns;
    unsigned long long bytes0 = n->rxt.copy_bytes;
    unsigned in_xfer;
    int frames;
    n->xfer_tcp = 0;
    frames = ncm_parse_transfer(data, got, on_frame, n);
    if (frames < 0 && !(n->bad_blocks++ % 100))
        cp_log_hex(CP_LOG_DEBUG, TAG, "not an NTB16", data, got, 16);
    in_xfer = (unsigned)(n->rx_frames + n->rx_dropped + n->nrxq - before);
    rx_deliver(n, 1, in_xfer);
    if (n->rxt.copy_bytes - bytes0 >= 1024) {
        unsigned c = cp_cycles_per_byte_x10(n->rxt.copy_ns - copy0, n->rxt.copy_bytes - bytes0);
        if (c < n->rxt.copy_min_x10)
            n->rxt.copy_min_x10 = c;
    }
    n->rxt.xfers++;
    if (n->xfer_tcp)
        n->rxt.tcp_xfers++;
    n->rxt.bytes += got;
    n->rxt.frames += in_xfer;
    if (got >= n->rx_cap)
        n->rxt.full++;
    if (in_xfer > n->rxt.max_frames)
        n->rxt.max_frames = in_xfer;
    if ((unsigned)got > n->rxt.max_bytes)
        n->rxt.max_bytes = (unsigned)got;
}

/* tcpip thread, core lock held: the TX side and lwIP's own thread. */
static void tx_timing(void *arg)
{
    struct cp_net *n = arg;
    uint64_t now = now_us(), cpu = thread_cpu_us();
    double secs = (double)(now - n->txt.start_us) / 1e6;
    if (n->slots)
        pthread_mutex_lock(&n->txm);
    if (n->txt.start_us)
        LOGI(TAG, "timing net tx %.1f s: %u bulk OUT, %llu KB, %.2f avg / %.2f max ms each (%s) | lwIP thread cpu %llu ms (%.1f%%, timers: frames are handled by the reader), prio %d, ACK 1 per USB transfer | pure ACKs %u within transfers, %u at a transfer's end, %u from other threads (window updates, timers)",
             secs, n->txt.n, n->txt.bytes / 1024, n->txt.n ? (double)n->txt.sum_us / n->txt.n / 1000.0 : 0.0,
             n->txt.max_us / 1000.0, n->slots ? "writer thread" : "core lock held",
             (unsigned long long)(cpu - n->txt.cpu0_us) / 1000,
             secs > 0 ? (double)(cpu - n->txt.cpu0_us) / 1e4 / secs : 0.0, thread_prio(),
             n->acks[ACK_INLINE], n->acks[ACK_FLUSH], n->acks[ACK_OTHER]);
    memset(n->acks, 0, sizeof(n->acks));
    if (n->slots) {
        uint64_t wcpu = n->wcpu_us - n->wcpu0;
        LOGI(TAG, "timing net txq: %u frames, waited %.2f avg / %.2f max ms, most waiting %u of %u, %u dropped "
                  "(queue full) | writer woken %u times (%u frames queued while it was busy: no signal), "
                  "writer cpu %llu ms (%.1f%%)", n->txq.frames,
             n->txq.frames ? (double)n->txq.wait_us / n->txq.frames / 1000.0 : 0.0, n->txq.wait_max_us / 1000.0,
             n->txq.max_count, TX_SLOTS, n->txq.full, n->txq.wakes, n->txq.wakes_skipped,
             (unsigned long long)(wcpu / 1000u), secs > 0 ? (double)wcpu / 1e4 / secs : 0.0);
        memset(&n->txq, 0, sizeof(n->txq));
        n->wcpu0 = n->wcpu_us;
    }
    memset(&n->txt, 0, sizeof(n->txt));
    n->txt.start_us = now;
    n->txt.cpu0_us = cpu;
    if (n->slots)
        pthread_mutex_unlock(&n->txm);
    sys_timeout(TIMING_WINDOW_MS, tx_timing, n);
}

/* Reader: a bulk IN read that returned data after waiting us (the read alone: no lwIP in it). */
static void read_waited(struct cp_net *n, unsigned us)
{
    n->act_xfers++;
    if (us > n->rxt.read_wait_max_us)
        n->rxt.read_wait_max_us = us;
    if (us > LONG_READ_US && n->active && n->rxt.long_reads++ < LONG_READ_LOGS)
        LOGW(TAG, "bulk IN read waited %u ms with transfers flowing (>= %u in the second before): the phone sent "
                  "nothing or io-usb held the transfer", us / 1000u, ACTIVE_XFERS);
}

/* ---------------- setup bench ---------------- */

#define BENCH_N 64
#define BENCH_COLD 16

static void sort_u(unsigned *v, int k)
{
    int i, j;
    for (i = 1; i < k; i++) {
        unsigned x = v[i];
        for (j = i; j > 0 && v[j - 1] > x; j--)
            v[j] = v[j - 1];
        v[j] = x;
    }
}

/* Cycles from two cp_cycles_ns readings. */
static unsigned bench_cyc(uint64_t t1, uint64_t t0)
{
    return (unsigned)(cp_cycles_diff(t1, t0) * CP_CYCLES_MHZ / 1000u);
}

/* "best/median" of k samples into out. */
static void bench_fmt(char *out, size_t len, unsigned *v, int k)
{
    sort_u(v, k);
    snprintf(out, len, "%u/%u", v[0], v[k / 2]);
}

static volatile u16_t bench_sink;

/* Once, in the reader at its start: what the per-frame operations cost on this machine, in cycles (best/median;
 * each sample includes one cp_cycles_ns reading, given first). Prices a kernel call on the car
 * (pthread_cond_signal with no waiter is SyncCondvarSignal on QNX 6.3). */
static void bench_line(char *buf, size_t len)
{
    static uint8_t data[1440];
    unsigned v[BENCH_N];
    char clk[24], sig[24], prot[24], mono[24], warm[24], cold[24];
    pthread_cond_t c;
    struct timespec ts;
    uint8_t *junk;
    uint64_t t0;
    int i;
    unsigned warm_med;
    if (!cp_cycles_valid()) {
        snprintf(buf, len, "net bench: not timed (no valid cycle clock)");
        return;
    }
    for (i = 0; i < (int)sizeof(data); i++)
        data[i] = (uint8_t)(i * 7);
    for (i = 0; i < BENCH_N; i++) {
        t0 = cp_cycles_ns();
        v[i] = bench_cyc(cp_cycles_ns(), t0);
    }
    bench_fmt(clk, sizeof(clk), v, BENCH_N);
    pthread_cond_init(&c, NULL);
    for (i = 0; i < BENCH_N; i++) {
        t0 = cp_cycles_ns();
        pthread_cond_signal(&c);
        v[i] = bench_cyc(cp_cycles_ns(), t0);
    }
    pthread_cond_destroy(&c);
    bench_fmt(sig, sizeof(sig), v, BENCH_N);
    for (i = 0; i < BENCH_N; i++) {
        sys_prot_t lev;
        t0 = cp_cycles_ns();
        lev = sys_arch_protect();
        sys_arch_unprotect(lev);
        v[i] = bench_cyc(cp_cycles_ns(), t0);
    }
    bench_fmt(prot, sizeof(prot), v, BENCH_N);
    for (i = 0; i < BENCH_N; i++) {
        t0 = cp_cycles_ns();
        clock_gettime(CLOCK_MONOTONIC, &ts);
        v[i] = bench_cyc(cp_cycles_ns(), t0);
    }
    bench_fmt(mono, sizeof(mono), v, BENCH_N);
    bench_sink = lwip_standard_chksum(data, sizeof(data));
    for (i = 0; i < BENCH_N; i++) {
        t0 = cp_cycles_ns();
        bench_sink = lwip_standard_chksum(data, sizeof(data));
        v[i] = bench_cyc(cp_cycles_ns(), t0);
    }
    bench_fmt(warm, sizeof(warm), v, BENCH_N);
    warm_med = v[BENCH_N / 2];
    /* cold: 64 KB written in between (twice the SH4's 32 KB operand cache) */
    snprintf(cold, sizeof(cold), "not measured");
    if ((junk = malloc(65536))) {
        for (i = 0; i < BENCH_COLD; i++) {
            memset(junk, i, 65536);
            t0 = cp_cycles_ns();
            bench_sink = lwip_standard_chksum(data, sizeof(data));
            v[i] = bench_cyc(cp_cycles_ns(), t0);
        }
        free(junk);
        bench_fmt(cold, sizeof(cold), v, BENCH_COLD);
    }
    snprintf(buf, len, "net bench, cycles best/median (each with one cp_cycles_ns): cp_cycles_ns %s, "
                       "pthread_cond_signal without a waiter %s, SYS_ARCH_PROTECT + UNPROTECT %s, "
                       "clock_gettime %s, checksum of 1440 bytes warm %s (%u.%u cyc/B), after 64 KB written %s",
             clk, sig, prot, mono, warm, warm_med * 10u / 1440u / 10u, warm_med * 10u / 1440u % 10u, cold);
}

static void *reader_main(void *arg)
{
    struct cp_net *n = arg;
    if (cp_log_threshold >= CP_LOG_INFO) {
        /* The cycle clock's raw values, once (it sleeps 20 ms to measure TMU1's rate; may mark the clock invalid) */
        char line[512];
        cp_cycles_setup_line(line, sizeof(line));
        LOGI(TAG, "%s", line);
        bench_line(line, sizeof(line));
        LOGI(TAG, "%s", line);
    }
    n->rxt.start_us = now_us();
    n->rxt.cyc0 = cp_cycles_ns();
    n->rxt.cpu0_us = thread_cpu_us();
    n->rxt.copy_min_x10 = ~0u;
    LOCK_TCPIP_CORE();
    n->rxt.tcp_chkerr0 = lwip_stats.tcp.chkerr;
    n->rxt.udp_chkerr0 = lwip_stats.udp.chkerr;
    UNLOCK_TCPIP_CORE();
    n->act_start_us = now_us();
    while (!n->stop) {
        const uint8_t *data = NULL;
        uint64_t r0 = now_us();
        int got = n->ncm->read(n->ncm, n->rx_cap, &data, READ_TIMEOUT_MS);
        uint64_t now = now_us();
        if (got > 0)
            read_waited(n, (unsigned)(now - r0));
        if (now - n->act_start_us >= 1000000u) {
            n->active = n->act_xfers >= ACTIVE_XFERS;
            n->act_xfers = 0;
            n->act_start_us = now;
        }
        if (now - n->rxt.start_us >= TIMING_WINDOW_MS * 1000ull)
            rx_timing(n, now);
        if (got < 0) {
            LOGW(TAG, "the iPhone's NCM link is gone");
            LOCK_TCPIP_CORE();
            netif_set_link_down(&n->netif);
            UNLOCK_TCPIP_CORE();
            break;
        }
        if (got > 0)
            rx_transfer(n, data, (size_t)got);
    }
    return NULL;
}

/* Not under the core lock. */
static void writer_stop(struct cp_net *n)
{
    if (!n->slots)
        return;
    pthread_mutex_lock(&n->txm);
    n->tx_stop = 1;
    pthread_cond_broadcast(&n->txc);
    pthread_mutex_unlock(&n->txm);
    pthread_join(n->writer, NULL);
    pthread_cond_destroy(&n->txc);
    pthread_mutex_destroy(&n->txm);
    free(n->slots);
    n->slots = NULL;
}

/* ---------------- setup ---------------- */

static int read_params(struct cp_net *n)
{
    uint8_t b[NCM_NTB_PARAMETERS_LEN];
    struct ncm_params *p = &n->params;
    int got = n->ncm->control(n->ncm, 0xa1, NCM_REQ_GET_NTB_PARAMETERS, 0, b, sizeof(b),
                              CONTROL_TIMEOUT_MS);
    if (got < 0 || ncm_params_parse(b, (size_t)got, p) != 0) {
        LOGE(TAG, "GET_NTB_PARAMETERS failed (%d bytes)", got);
        return -1;
    }
    LOGI(TAG, "NTB: formats 0x%x, in max %lu (divisor %u remainder %u align %u), out max %lu "
              "(divisor %u remainder %u align %u, %u datagrams), max segment %u",
         p->formats, (unsigned long)p->in_max, p->in_divisor, p->in_remainder, p->in_alignment,
         (unsigned long)p->out_max, p->out_divisor, p->out_remainder, p->out_alignment,
         p->out_max_datagrams, n->ncm->max_segment);
    /* Some iPhones on iOS 27 send blocks in their own format ("ncmx") until the
     * host selects one. Like the input size below, for alternate setting 0. */
    if (p->formats & 2) {
        if (n->ncm->control(n->ncm, 0x21, NCM_REQ_SET_NTB_FORMAT, NCM_NTB_FORMAT_NTB16, NULL, 0,
                            CONTROL_TIMEOUT_MS) < 0)
            LOGW(TAG, "SET_NTB_FORMAT NTB16 refused");
        else
            LOGI(TAG, "NTB format NTB16 set");
    }
    /* The function ends an NTB of exactly dwNtbInMaxSize without a short
     * packet, so the read buffer is that size. We tell it the size we use
     * (as Linux's cdc_ncm does), which also undoes a smaller one a previous
     * host set. NCM 1.0 asks for this in alternate setting 0: a platform with
     * a start() is still there; one without has selected 1 already, so a
     * refusal is only logged. */
    n->rx_cap = p->in_max && p->in_max < RX_CAP ? p->in_max : RX_CAP;
    if (n->rx_cap < 2048)
        n->rx_cap = 2048;
    {
        uint8_t size[4];
        size[0] = (uint8_t)n->rx_cap;
        size[1] = (uint8_t)(n->rx_cap >> 8);
        size[2] = (uint8_t)(n->rx_cap >> 16);
        size[3] = (uint8_t)(n->rx_cap >> 24);
        if (n->ncm->control(n->ncm, 0x21, NCM_REQ_SET_NTB_INPUT_SIZE, 0, size, 4,
                            CONTROL_TIMEOUT_MS) < 0)
            LOGW(TAG, "SET_NTB_INPUT_SIZE %lu refused", (unsigned long)n->rx_cap);
        else
            LOGI(TAG, "NTB input size %lu set (bulk IN reads of that size)", (unsigned long)n->rx_cap);
    }
    /* Then the data flow, in cdc_ncm's order: the data interface's
     * alternate setting 1, then the packet filter; without both steps in this
     * order the phone neither accepts bulk OUT nor sends frames. */
    if (n->ncm->start && n->ncm->start(n->ncm) != 0) {
        LOGE(TAG, "cannot start the NCM data interface");
        return -1;
    }
    if (n->ncm->control(n->ncm, 0x21, NCM_REQ_SET_ETHERNET_PACKET_FILTER, NCM_PACKET_FILTER_DEFAULT,
                        NULL, 0, CONTROL_TIMEOUT_MS) < 0)
        LOGW(TAG, "SET_ETHERNET_PACKET_FILTER 0x%04x refused", NCM_PACKET_FILTER_DEFAULT);
    else
        LOGI(TAG, "packet filter 0x%04x set", NCM_PACKET_FILTER_DEFAULT);
    return 0;
}

/* Our MAC: the address in the phone's NCM descriptor (iMACAddress), as it is,
 * matching Linux's cdc_ncm (usbnet_get_ethernet_addr); using a fabricated MAC
 * prevents the phone from reaching AirPlay. */
static void make_mac(struct cp_net *n)
{
    static const uint8_t zero[6];
    memcpy(n->mac, n->ncm->phone_mac, 6);
    if (memcmp(n->mac, zero, 6) == 0) {
        /* No iMACAddress (the platform logged it): a locally administered one. */
        static const uint8_t fallback[6] = {0x02, 0x43, 0x49, 0x43, 0x00, 0x01};
        memcpy(n->mac, fallback, 6);
    }
    snprintf(n->mac_text, sizeof(n->mac_text), "%02x:%02x:%02x:%02x:%02x:%02x", n->mac[0],
             n->mac[1], n->mac[2], n->mac[3], n->mac[4], n->mac[5]);
}

struct cp_net *cp_net_start(struct cp_usb_ncm *ncm, char *address, size_t size)
{
    struct cp_net *n;
    const ip6_addr_t *ll;
    char text[IP6ADDR_STRLEN_MAX];
    if (cp_net_init() != 0)
        return NULL;
    if (!(n = calloc(1, sizeof(*n))))
        return NULL;
    n->ncm = ncm;
    if (read_params(n) != 0) {
        free(n);
        return NULL;
    }
    make_mac(n);
    if ((n->slots = malloc(TX_SLOTS * sizeof(*n->slots)))) {
        pthread_mutex_init(&n->txm, NULL);
        pthread_cond_init(&n->txc, NULL);
        if (pthread_create(&n->writer, NULL, writer_main, n) != 0) {
            LOGW(TAG, "no NCM writer thread: frames go out under the core lock");
            pthread_cond_destroy(&n->txc);
            pthread_mutex_destroy(&n->txm);
            free(n->slots);
            n->slots = NULL;
        }
    }
    LOGI(TAG, "TX: %s", n->slots ? "writer thread" : "under the core lock");

    LOCK_TCPIP_CORE();
    /* The reader calls netif.input itself, with the core lock held (rx_deliver): ethernet_input, not tcpip_input. */
    if (!netif_add_noaddr(&n->netif, n, netif_setup, ethernet_input)) {
        UNLOCK_TCPIP_CORE();
        LOGE(TAG, "lwIP refused the NCM interface");
        writer_stop(n);
        free(n);
        return NULL;
    }
    /* fe80::/64 + the modified EUI-64 of our MAC; no duplicate detection:
     * the phone is the only other node on this link. */
    netif_create_ip6_linklocal_address(&n->netif, 1);
    netif_ip6_addr_set_state(&n->netif, 0, IP6_ADDR_PREFERRED);
    netif_set_default(&n->netif);
    netif_set_up(&n->netif);
    netif_set_link_up(&n->netif);
    sys_timeout(TIMING_WINDOW_MS, tx_timing, n);
    ll = netif_ip6_addr(&n->netif, 0);
    ip6addr_ntoa_r(ll, text, sizeof(text));
    UNLOCK_TCPIP_CORE();

    if (pthread_create(&n->reader, NULL, reader_main, n) != 0) {
        LOGE(TAG, "cannot start the NCM reader");
        n->reader_running = 0;
        cp_net_stop(n);
        return NULL;
    }
    n->reader_running = 1;
    snprintf(address, size, "%s", text);
    LOGI(TAG, "NCM interface up: mtu %u", n->netif.mtu);
    return n;
}

const char *cp_net_mac(const struct cp_net *n)
{
    return n->mac_text;
}

void cp_net_stop(struct cp_net *n)
{
    if (!n)
        return;
    n->stop = 1;
    if (n->reader_running)
        pthread_join(n->reader, NULL);
    /* The reader handed every frame to lwIP itself before it ended: none waits in the tcpip mailbox. */
    LOCK_TCPIP_CORE();
    sys_untimeout(tx_timing, n);
    netif_set_link_down(&n->netif);
    netif_set_down(&n->netif);
    netif_remove(&n->netif);  /* aborts the TCP connections on its address */
    UNLOCK_TCPIP_CORE();
    writer_stop(n);           /* sends what netif_remove queued (RSTs), then no one uses ncm any more */
    LOGI(TAG, "NCM interface down: %lu frames in (%lu dropped), %lu out (%lu failed)", n->rx_frames,
         n->rx_dropped, n->tx_frames, n->tx_failed);
    free(n);
}
