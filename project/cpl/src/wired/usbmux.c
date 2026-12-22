#include "usbmux.h"

#include <errno.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "cp_log.h"

#define TAG "usbmux"

enum { PROTO_VERSION = 0, PROTO_CONTROL = 1, PROTO_SETUP = 2, PROTO_TCP = 6 };
enum { TH_SYN = 0x02, TH_RST = 0x04, TH_ACK = 0x10 };

#define HDR_V1 8
#define HDR_V2 16
#define TCP_HDR 20
#define MAGIC 0xfeedfaceu
/* usbmuxd's sizes: 48 KiB per transfer out, reads in 16 KiB pieces. */
#define MUX_MTU (3 * 16384)
#define READ_SIZE 16384
#define RX_BUF (MUX_MTU + READ_SIZE)
/* The window we offer and the buffer behind it. We acknowledge only what the
 * reader has taken, so the phone never has more than this in flight. */
#define OUR_WINDOW 131072
#define MAX_PAYLOAD (MUX_MTU - HDR_V2 - TCP_HDR)
#define ACK_EVERY 16384

enum conn_state { C_CONNECTING, C_CONNECTED, C_REFUSED, C_CLOSED };

struct conn {
    struct cp_stream base;
    struct usbmux *m;
    struct conn *next;
    uint16_t sport, dport;
    enum conn_state state;
    uint32_t tx_seq;      /* next byte we send */
    uint32_t tx_ack;      /* next byte we expect: what we acknowledge */
    uint32_t tx_acked;    /* tx_ack as last sent */
    uint32_t rx_ack;      /* the phone has our bytes up to here */
    uint32_t rx_win;      /* and takes this many beyond it */
    uint8_t *ib;          /* received, not read yet */
    size_t ib_len;
    pthread_mutex_t write_lock; /* one writer at a time keeps seq in order */
};

struct usbmux {
    struct cp_usb *usb;
    pthread_t reader;
    int reader_started;
    pthread_mutex_t lock;     /* everything below and every conn's state */
    pthread_cond_t changed;
    pthread_mutex_t send_lock;
    int version;              /* 0 until the phone answers, then 1 or 2 */
    volatile int alive;
    volatile int stopping;
    uint16_t tx_seq16, rx_seq16;
    uint16_t next_sport;
    struct conn *conns;
};

/* ---------------- helpers ---------------- */

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static void deadline_after(struct timespec *ts, int ms)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    ts->tv_sec = tv.tv_sec + ms / 1000;
    ts->tv_nsec = tv.tv_usec * 1000L + (long)(ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec++;
        ts->tv_nsec -= 1000000000L;
    }
}

/* Waits on m->changed (m->lock held). Returns 0 on timeout. */
static int wait_changed(struct usbmux *m, const struct timespec *until)
{
    if (!until) {
        pthread_cond_wait(&m->changed, &m->lock);
        return 1;
    }
    return pthread_cond_timedwait(&m->changed, &m->lock, until) != ETIMEDOUT;
}

/* One packet out. hdr/hlen is the protocol header (version or TCP). */
static int send_packet(struct usbmux *m, int proto, const uint8_t *hdr, size_t hlen,
                       const uint8_t *data, size_t len)
{
    uint8_t *pkt;
    int rc;
    pthread_mutex_lock(&m->send_lock);
    size_t mh = m->version >= 2 && proto != PROTO_VERSION ? HDR_V2 : HDR_V1;
    size_t total = mh + hlen + len;
    if (total > MUX_MTU || !(pkt = malloc(total))) {
        pthread_mutex_unlock(&m->send_lock);
        return -1;
    }
    put32(pkt, (uint32_t)proto);
    put32(pkt + 4, (uint32_t)total);
    if (mh == HDR_V2) {
        if (proto == PROTO_SETUP) {
            m->tx_seq16 = 0;
            m->rx_seq16 = 0xffff;
        }
        put32(pkt + 8, MAGIC);
        put16(pkt + 12, m->tx_seq16++);
        put16(pkt + 14, m->rx_seq16);
    }
    if (hlen)
        memcpy(pkt + mh, hdr, hlen);
    if (len)
        memcpy(pkt + mh + hlen, data, len);
    rc = m->usb->write(m->usb, pkt, total);
    pthread_mutex_unlock(&m->send_lock);
    free(pkt);
    return rc;
}

static int send_tcp(struct usbmux *m, uint16_t sport, uint16_t dport, uint32_t seq, uint32_t ack,
                    uint8_t flags, const uint8_t *data, size_t len)
{
    uint8_t th[TCP_HDR];
    memset(th, 0, sizeof(th));
    put16(th, sport);
    put16(th + 2, dport);
    put32(th + 4, seq);
    put32(th + 8, ack);
    th[12] = (TCP_HDR / 4) << 4; /* data offset */
    th[13] = flags;
    put16(th + 14, OUR_WINDOW >> 8);
    LOGT(TAG, "out %u->%u seq=%u ack=%u flags=0x%02x len=%lu", sport, dport, seq, ack, flags,
         (unsigned long)len);
    return send_packet(m, PROTO_TCP, th, sizeof(th), data, len);
}

/* m->lock held. */
static void send_ack(struct conn *c)
{
    uint32_t ack = c->tx_ack;
    if (send_tcp(c->m, c->sport, c->dport, c->tx_seq, ack, TH_ACK, NULL, 0) == 0)
        c->tx_acked = ack;
}

/* ---------------- input ---------------- */

static void tcp_input(struct usbmux *m, const uint8_t *th, const uint8_t *payload, size_t len)
{
    uint16_t from = get16(th), to = get16(th + 2);
    uint32_t seq = get32(th + 4), ack = get32(th + 8);
    uint8_t flags = th[13];
    uint32_t win = (uint32_t)get16(th + 14) << 8;
    struct conn *c;
    LOGT(TAG, "in  %u->%u seq=%u ack=%u flags=0x%02x win=%u len=%lu", from, to, seq, ack, flags,
         win, (unsigned long)len);
    for (c = m->conns; c; c = c->next)
        if (c->sport == to && c->dport == from)
            break;
    if (!c || c->state == C_CLOSED || c->state == C_REFUSED) {
        if (!(flags & TH_RST))
            send_tcp(m, to, from, 0, seq, TH_RST, NULL, 0);
        return;
    }
    c->rx_ack = ack;
    c->rx_win = win;
    if (flags & TH_RST) {
        char why[128];
        size_t n = len < sizeof(why) - 1 ? len : sizeof(why) - 1;
        memcpy(why, payload, n);
        while (n && (why[n - 1] == '\n' || why[n - 1] == '\0'))
            n--;
        why[n] = '\0';
        LOGD(TAG, "port %u reset by the phone%s%s", c->dport, n ? ": " : "", why);
    }
    if (c->state == C_CONNECTING) {
        if (flags != (TH_SYN | TH_ACK)) {
            c->state = C_REFUSED;
            return;
        }
        c->tx_seq++;          /* our SYN */
        c->tx_ack = seq + 1;  /* theirs */
        send_ack(c);
        c->state = C_CONNECTED;
        return;
    }
    if (flags != TH_ACK) {   /* RST, or anything but data/ack: the connection is over */
        c->state = C_CLOSED;
        return;
    }
    if (!len)
        return;
    if (c->ib_len + len > OUR_WINDOW * 2) {
        LOGE(TAG, "port %u: the phone overran our window (%lu buffered)", c->dport,
             (unsigned long)c->ib_len);
        send_tcp(m, c->sport, c->dport, c->tx_seq, c->tx_ack, TH_RST, NULL, 0);
        c->state = C_CLOSED;
        return;
    }
    memcpy(c->ib + c->ib_len, payload, len);
    c->ib_len += len;
}

static void control_input(const uint8_t *p, size_t len)
{
    if (!len)
        return;
    int n = (int)(len - 1);
    if (p[0] == 3)
        LOGE(TAG, "phone: %.*s", n, (const char *)p + 1);
    else if (p[0] == 5)
        LOGW(TAG, "phone: %.*s", n, (const char *)p + 1);
    else
        LOGD(TAG, "phone (%u): %.*s", p[0], n, (const char *)p + 1);
}

/* One whole packet (m->lock held). */
static void packet_input(struct usbmux *m, const uint8_t *p, size_t len)
{
    uint32_t proto = get32(p);
    size_t mh = m->version >= 2 && proto != PROTO_VERSION ? HDR_V2 : HDR_V1;
    if (len < mh)
        return;
    if (mh == HDR_V2)
        m->rx_seq16 = get16(p + 14);
    const uint8_t *body = p + mh;
    size_t blen = len - mh;
    switch (proto) {
    case PROTO_VERSION:
        if (blen >= 8 && !m->version) {
            uint32_t major = get32(body), minor = get32(body + 4);
            LOGI(TAG, "phone speaks usbmux %u.%u", major, minor);
            m->version = major >= 2 ? 2 : major == 1 ? 1 : -1;
        }
        break;
    case PROTO_CONTROL:
        control_input(body, blen);
        break;
    case PROTO_TCP:
        if (blen >= TCP_HDR) {
            size_t off = (size_t)(body[12] >> 4) * 4;
            if (off < TCP_HDR || off > blen)
                off = TCP_HDR;
            tcp_input(m, body, body + off, blen - off);
        }
        break;
    default:
        LOGW(TAG, "unknown packet protocol %u (%lu bytes)", proto, (unsigned long)len);
        break;
    }
}

static void *reader(void *arg)
{
    struct usbmux *m = arg;
    uint8_t *buf = malloc(RX_BUF);
    size_t have = 0;
    /* Diagnostic ring of recent reads and last good header, logged if stream framing is lost. */
    int reads[4] = {0, 0, 0, 0}, ri = 0;
    uint32_t last_len = 0, last_proto = 0;
    unsigned long packets = 0;
    if (!buf) {
        m->alive = 0;
        return NULL;
    }
    while (!m->stopping) {
        if (have + READ_SIZE > RX_BUF) {
            LOGE(TAG, "packet larger than %d bytes from the phone", RX_BUF);
            break;
        }
        int n = m->usb->read(m->usb, buf + have, READ_SIZE, 200);
        if (n < 0) {
            if (!m->stopping)
                LOGW(TAG, "the phone is gone");
            break;
        }
        if (n == 0)
            continue;
        reads[ri++ & 3] = n;
        have += (size_t)n;
        pthread_mutex_lock(&m->lock);
        while (have >= HDR_V1) {
            uint32_t plen = get32(buf + 4);
            if (plen < HDR_V1 || plen > RX_BUF) {
                LOGE(TAG, "bad packet length %u: dropping %lu bytes", plen, (unsigned long)have);
                LOGE(TAG, "  after %lu packets, the last protocol %u length %u; last reads %d %d %d %d "
                          "(newest last)", packets, last_proto, last_len, reads[ri & 3],
                     reads[(ri + 1) & 3], reads[(ri + 2) & 3], reads[(ri + 3) & 3]);
                cp_log_hex(CP_LOG_ERROR, TAG, "  start", buf, have, 48);
                have = 0;
                break;
            }
            if (have < plen)
                break;
            last_proto = get32(buf);
            last_len = plen;
            packets++;
            packet_input(m, buf, plen);
            memmove(buf, buf + plen, have - plen);
            have -= plen;
        }
        pthread_cond_broadcast(&m->changed);
        pthread_mutex_unlock(&m->lock);
    }
    pthread_mutex_lock(&m->lock);
    m->alive = 0;
    for (struct conn *c = m->conns; c; c = c->next)
        if (c->state == C_CONNECTING || c->state == C_CONNECTED)
            c->state = c->state == C_CONNECTING ? C_REFUSED : C_CLOSED;
    pthread_cond_broadcast(&m->changed);
    pthread_mutex_unlock(&m->lock);
    free(buf);
    return NULL;
}

/* ---------------- streams ---------------- */

static int conn_read(struct cp_stream *s, uint8_t *buf, size_t len, int timeout_ms)
{
    struct conn *c = (struct conn *)s;
    struct usbmux *m = c->m;
    struct timespec until;
    if (timeout_ms > 0)
        deadline_after(&until, timeout_ms);
    pthread_mutex_lock(&m->lock);
    while (!c->ib_len && c->state == C_CONNECTED) {
        if (timeout_ms == 0 || !wait_changed(m, timeout_ms < 0 ? NULL : &until)) {
            pthread_mutex_unlock(&m->lock);
            return 0;
        }
    }
    if (!c->ib_len) {
        pthread_mutex_unlock(&m->lock);
        return -1;
    }
    size_t n = c->ib_len < len ? c->ib_len : len;
    memcpy(buf, c->ib, n);
    memmove(c->ib, c->ib + n, c->ib_len - n);
    c->ib_len -= n;
    c->tx_ack += (uint32_t)n;
    /* Acknowledging what was read opens the window again. Sent outside the
     * lock so the reader thread is never held up behind a USB write. */
    int ack_now = c->state == C_CONNECTED && (c->tx_ack - c->tx_acked >= ACK_EVERY || !c->ib_len);
    uint32_t seq = c->tx_seq, ack = c->tx_ack;
    if (ack_now)
        c->tx_acked = ack;
    pthread_mutex_unlock(&m->lock);
    if (ack_now)
        send_tcp(m, c->sport, c->dport, seq, ack, TH_ACK, NULL, 0);
    return (int)n;
}

static int conn_write(struct cp_stream *s, const uint8_t *buf, size_t len)
{
    struct conn *c = (struct conn *)s;
    struct usbmux *m = c->m;
    int rc = 0;
    pthread_mutex_lock(&c->write_lock);
    while (len && rc == 0) {
        pthread_mutex_lock(&m->lock);
        uint32_t room = 0;
        while (c->state == C_CONNECTED) {
            uint32_t in_flight = c->tx_seq - c->rx_ack;
            room = c->rx_win > in_flight ? c->rx_win - in_flight : 0;
            if (room)
                break;
            wait_changed(m, NULL);
        }
        if (c->state != C_CONNECTED) {
            pthread_mutex_unlock(&m->lock);
            rc = -1;
            break;
        }
        size_t n = len < room ? len : room;
        if (n > MAX_PAYLOAD)
            n = MAX_PAYLOAD;
        uint32_t seq = c->tx_seq, ack = c->tx_ack;
        c->tx_seq += (uint32_t)n;
        c->tx_acked = ack;
        pthread_mutex_unlock(&m->lock);
        if (send_tcp(m, c->sport, c->dport, seq, ack, TH_ACK, buf, n) != 0)
            rc = -1;
        buf += n;
        len -= n;
    }
    pthread_mutex_unlock(&c->write_lock);
    return rc;
}

static void conn_close(struct cp_stream *s)
{
    struct conn *c = (struct conn *)s;
    struct usbmux *m = c->m;
    pthread_mutex_lock(&m->lock);
    if (c->state == C_CONNECTED || c->state == C_CONNECTING) {
        if (m->alive)
            send_tcp(m, c->sport, c->dport, c->tx_seq, c->tx_ack, TH_RST, NULL, 0);
        c->state = C_CLOSED;
    }
    pthread_cond_broadcast(&m->changed);
    pthread_mutex_unlock(&m->lock);
}

int usbmux_wait_readable(struct cp_stream *s, int timeout_ms)
{
    struct conn *c = (struct conn *)s;
    struct usbmux *m = c->m;
    struct timespec until;
    int ready = 1;
    if (timeout_ms > 0)
        deadline_after(&until, timeout_ms);
    pthread_mutex_lock(&m->lock);
    while (!c->ib_len && c->state == C_CONNECTED) {
        if (timeout_ms == 0 || !wait_changed(m, timeout_ms < 0 ? NULL : &until)) {
            ready = 0;
            break;
        }
    }
    pthread_mutex_unlock(&m->lock);
    return ready;
}

struct cp_stream *usbmux_connect(struct usbmux *m, uint16_t port, int timeout_ms)
{
    struct conn *c = calloc(1, sizeof(*c));
    if (!c || !(c->ib = malloc(OUR_WINDOW * 2))) {
        free(c);
        return NULL;
    }
    c->base.read = conn_read;
    c->base.write = conn_write;
    c->base.close = conn_close;
    c->m = m;
    c->dport = port;
    c->state = C_CONNECTING;
    pthread_mutex_init(&c->write_lock, NULL);

    struct timespec until;
    deadline_after(&until, timeout_ms);
    pthread_mutex_lock(&m->lock);
    if (!m->alive) {
        pthread_mutex_unlock(&m->lock);
        free(c->ib);
        free(c);
        return NULL;
    }
    c->sport = m->next_sport++;
    if (!m->next_sport)
        m->next_sport = 1;
    c->next = m->conns;
    m->conns = c;
    if (send_tcp(m, c->sport, port, 0, 0, TH_SYN, NULL, 0) != 0)
        c->state = C_REFUSED;
    while (c->state == C_CONNECTING)
        if (!wait_changed(m, &until))
            break;
    enum conn_state st = c->state;
    if (st == C_CONNECTING)
        c->state = C_CLOSED;
    pthread_mutex_unlock(&m->lock);
    if (st != C_CONNECTED) {
        LOGW(TAG, "port %u: %s", port, st == C_CONNECTING ? "no answer" : "refused");
        return NULL;   /* stays on the list; freed by usbmux_stop */
    }
    LOGD(TAG, "connected to port %u (local %u)", port, c->sport);
    return &c->base;
}

int usbmux_alive(const struct usbmux *m) { return m->alive; }

struct usbmux *usbmux_start(struct cp_usb *usb, int timeout_ms)
{
    struct usbmux *m = calloc(1, sizeof(*m));
    if (!m)
        return NULL;
    m->usb = usb;
    m->alive = 1;
    m->next_sport = 1;
    pthread_mutex_init(&m->lock, NULL);
    pthread_mutex_init(&m->send_lock, NULL);
    pthread_cond_init(&m->changed, NULL);
    if (pthread_create(&m->reader, NULL, reader, m) != 0) {
        free(m);
        return NULL;
    }
    m->reader_started = 1;

    uint8_t vh[12];
    put32(vh, 2);
    put32(vh + 4, 0);
    put32(vh + 8, 0);
    struct timespec until;
    deadline_after(&until, timeout_ms);
    int ok = send_packet(m, PROTO_VERSION, vh, sizeof(vh), NULL, 0) == 0;
    pthread_mutex_lock(&m->lock);
    while (ok && !m->version && m->alive)
        if (!wait_changed(m, &until))
            break;
    int version = m->version;
    pthread_mutex_unlock(&m->lock);
    if (!ok || version <= 0) {
        LOGE(TAG, "%s", !ok ? "could not send the version packet"
                     : version < 0 ? "the phone speaks an unknown usbmux version"
                                   : "the phone did not answer the version packet");
        usbmux_stop(m);
        return NULL;
    }
    if (version >= 2 && send_packet(m, PROTO_SETUP, NULL, 0, (const uint8_t *)"\x07", 1) != 0) {
        LOGE(TAG, "could not send the setup packet");
        usbmux_stop(m);
        return NULL;
    }
    return m;
}

void usbmux_stop(struct usbmux *m)
{
    if (!m)
        return;
    pthread_mutex_lock(&m->lock);
    for (struct conn *c = m->conns; c; c = c->next)
        if (c->state == C_CONNECTED && m->alive)
            send_tcp(m, c->sport, c->dport, c->tx_seq, c->tx_ack, TH_RST, NULL, 0);
    m->stopping = 1;
    pthread_mutex_unlock(&m->lock);
    if (m->reader_started)
        pthread_join(m->reader, NULL);
    while (m->conns) {
        struct conn *c = m->conns;
        m->conns = c->next;
        pthread_mutex_destroy(&c->write_lock);
        free(c->ib);
        free(c);
    }
    pthread_cond_destroy(&m->changed);
    pthread_mutex_destroy(&m->lock);
    pthread_mutex_destroy(&m->send_lock);
    free(m);
}
