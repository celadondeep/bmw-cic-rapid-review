/*
 * Minimal Bluetooth RFCOMM (ETSI TS 07.10) with credit-based flow control.
 */
#include "bt_rfcomm.h"

#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cp_log.h"

#define TAG "bt-rfcomm"

#define RF_SABM 0x2fu
#define RF_UA 0x63u
#define RF_DM 0x0fu
#define RF_DISC 0x43u
#define RF_UIH 0xefu
#define RF_PF 0x10u

#define MCC_PN 0x80u
#define MCC_MSC 0xe0u
#define MCC_RPN 0x90u
#define MCC_NSC 0x10u

#define RF_MAX_MTU 660u
#define RF_INIT_CREDITS 7u /* PN has 3 bits for them: 8 would reach the phone as none */
#define RF_RX_BUF_SZ 16384u

/* Reversed CRC-8 table (polynomial 0xE0 = x^8 + x^2 + x + 1). */
static const uint8_t FCS_TAB[256] = {
    0x00, 0x91, 0xe3, 0x72, 0x07, 0x96, 0xe4, 0x75, 0x0e, 0x9f, 0xed, 0x7c, 0x09, 0x98, 0xea, 0x7b,
    0x1c, 0x8d, 0xff, 0x6e, 0x1b, 0x8a, 0xf8, 0x69, 0x12, 0x83, 0xf1, 0x60, 0x15, 0x84, 0xf6, 0x67,
    0x38, 0xa9, 0xdb, 0x4a, 0x3f, 0xae, 0xdc, 0x4d, 0x36, 0xa7, 0xd5, 0x44, 0x31, 0xa0, 0xd2, 0x43,
    0x24, 0xb5, 0xc7, 0x56, 0x23, 0xb2, 0xc0, 0x51, 0x2a, 0xbb, 0xc9, 0x58, 0x2d, 0xbc, 0xce, 0x5f,
    0x70, 0xe1, 0x93, 0x02, 0x77, 0xe6, 0x94, 0x05, 0x7e, 0xef, 0x9d, 0x0c, 0x79, 0xe8, 0x9a, 0x0b,
    0x6c, 0xfd, 0x8f, 0x1e, 0x6b, 0xfa, 0x88, 0x19, 0x62, 0xf3, 0x81, 0x10, 0x65, 0xf4, 0x86, 0x17,
    0x48, 0xd9, 0xab, 0x3a, 0x4f, 0xde, 0xac, 0x3d, 0x46, 0xd7, 0xa5, 0x34, 0x41, 0xd0, 0xa2, 0x33,
    0x54, 0xc5, 0xb7, 0x26, 0x53, 0xc2, 0xb0, 0x21, 0x5a, 0xcb, 0xb9, 0x28, 0x5d, 0xcc, 0xbe, 0x2f,
    0xe0, 0x71, 0x03, 0x92, 0xe7, 0x76, 0x04, 0x95, 0xee, 0x7f, 0x0d, 0x9c, 0xe9, 0x78, 0x0a, 0x9b,
    0xfc, 0x6d, 0x1f, 0x8e, 0xfb, 0x6a, 0x18, 0x89, 0xf2, 0x63, 0x11, 0x80, 0xf5, 0x64, 0x16, 0x87,
    0xd8, 0x49, 0x3b, 0xaa, 0xdf, 0x4e, 0x3c, 0xad, 0xd6, 0x47, 0x35, 0xa4, 0xd1, 0x40, 0x32, 0xa3,
    0xc4, 0x55, 0x27, 0xb6, 0xc3, 0x52, 0x20, 0xb1, 0xca, 0x5b, 0x29, 0xb8, 0xcd, 0x5c, 0x2e, 0xbf,
    0x90, 0x01, 0x73, 0xe2, 0x97, 0x06, 0x74, 0xe5, 0x9e, 0x0f, 0x7d, 0xec, 0x99, 0x08, 0x7a, 0xeb,
    0x8c, 0x1d, 0x6f, 0xfe, 0x8b, 0x1a, 0x68, 0xf9, 0x82, 0x13, 0x61, 0xf0, 0x85, 0x14, 0x66, 0xf7,
    0xa8, 0x39, 0x4b, 0xda, 0xaf, 0x3e, 0x4c, 0xdd, 0xa6, 0x37, 0x45, 0xd4, 0xa1, 0x30, 0x42, 0xd3,
    0xb4, 0x25, 0x57, 0xc6, 0xb3, 0x22, 0x50, 0xc1, 0xba, 0x2b, 0x59, 0xc8, 0xbd, 0x2c, 0x5e, 0xcf,
};

uint8_t bt_rfcomm_fcs(const uint8_t *data, size_t len)
{
    uint8_t fcs = 0xffu;
    for (size_t i = 0; i < len; i++)
        fcs = FCS_TAB[fcs ^ data[i]];
    return (uint8_t)(0xffu - fcs);
}

struct bt_rfcomm {
    struct cp_stream stream;
    struct bt_rfcomm_ops ops;
    int initiator;
    uint8_t data_dlci;
    uint16_t mtu;
    int credit_flow;
    int mux_up;
    int data_up;
    int msc_sent;
    int msc_rx;
    int ready_notified;

    pthread_mutex_t lock;
    pthread_cond_t rx_cond;
    pthread_cond_t tx_cond;
    int closed;
    int tx_credits;      /* credits granted by remote for our TX */
    int rx_credits_held; /* frames we can grant back to remote */

    uint8_t rx_ring[RF_RX_BUF_SZ];
    size_t rx_head, rx_tail, rx_len;
};

static int send_frame(struct bt_rfcomm *rf, uint8_t dlci, int cr, uint8_t ctrl, int has_credits,
                      uint8_t credits, const uint8_t *payload, size_t plen)
{
    uint8_t buf[RF_MAX_MTU + 16];
    size_t o = 0;
    if (plen > RF_MAX_MTU)
        return -1;
    buf[o++] = (uint8_t)((dlci << 2) | (cr ? 0x02u : 0x00u) | 0x01u);
    buf[o++] = (uint8_t)(ctrl | (has_credits ? RF_PF : 0u));
    if (plen <= 127u) {
        buf[o++] = (uint8_t)((plen << 1) | 0x01u);
    } else {
        buf[o++] = (uint8_t)((plen & 0x7fu) << 1);
        buf[o++] = (uint8_t)(plen >> 7);
    }
    if (has_credits)
        buf[o++] = credits;
    if (plen && payload) {
        memcpy(buf + o, payload, plen);
        o += plen;
    }
    /* FCS covers 2 bytes for UIH, 3 bytes for SABM/UA/DM/DISC. */
    size_t fcs_len = ((ctrl & ~RF_PF) == RF_UIH) ? 2u : 3u;
    buf[o++] = bt_rfcomm_fcs(buf, fcs_len);
    return rf->ops.tx ? rf->ops.tx(rf->ops.user, buf, o) : -1;
}

static int send_mcc(struct bt_rfcomm *rf, uint8_t type, int cr_mcc, const uint8_t *val, size_t vlen)
{
    uint8_t mcc[64];
    if (vlen + 2 > sizeof(mcc))
        return -1;
    mcc[0] = (uint8_t)(type | (cr_mcc ? 0x02u : 0x00u) | 0x01u);
    mcc[1] = (uint8_t)((vlen << 1) | 0x01u);
    if (vlen)
        memcpy(mcc + 2, val, vlen);
    /* UIH on DLCI 0: CR bit = initiator flag for outgoing commands. */
    return send_frame(rf, 0, rf->initiator, RF_UIH, 0, 0, mcc, vlen + 2);
}

static void send_pn_cmd(struct bt_rfcomm *rf, uint8_t dlci)
{
    uint8_t pn[8];
    pn[0] = dlci & 0x3fu;
    pn[1] = 0xf0u; /* I-frames (0) + credit flow control request (0xF0) */
    pn[2] = 0;     /* priority */
    pn[3] = 0;     /* T1 */
    pn[4] = (uint8_t)(rf->mtu & 0xffu);
    pn[5] = (uint8_t)(rf->mtu >> 8);
    pn[6] = 0; /* N2 */
    pn[7] = (uint8_t)RF_INIT_CREDITS;
    (void)send_mcc(rf, MCC_PN, 1, pn, sizeof(pn));
}

static void send_msc(struct bt_rfcomm *rf, uint8_t dlci, int is_cmd)
{
    uint8_t msc[2];
    msc[0] = (uint8_t)((dlci << 2) | 0x03u);
    msc[1] = 0x8du; /* EA=1, DV=1, RTR=1, RTC=1 */
    (void)send_mcc(rf, MCC_MSC, is_cmd, msc, sizeof(msc));
}

static void maybe_notify_ready(struct bt_rfcomm *rf)
{
    int notify = 0;
    pthread_mutex_lock(&rf->lock);
    if (rf->data_up && rf->msc_sent && rf->msc_rx && !rf->ready_notified && !rf->closed) {
        rf->ready_notified = 1;
        notify = 1;
    }
    pthread_mutex_unlock(&rf->lock);
    if (notify) {
        LOGI(TAG, "RFCOMM channel ready (dlci=%u mtu=%u credits=%d)", (unsigned)rf->data_dlci,
             (unsigned)rf->mtu, rf->tx_credits);
        if (rf->ops.on_ready)
            rf->ops.on_ready(rf->ops.user, &rf->stream);
    }
}

static void handle_mcc(struct bt_rfcomm *rf, const uint8_t *data, size_t len)
{
    if (len < 2)
        return;
    uint8_t type = data[0] & 0xfcu;
    int is_cmd = (data[0] & 0x02u) != 0;
    size_t vlen = data[1] >> 1;
    if (2u + vlen > len)
        return;
    const uint8_t *val = data + 2;

    if (type == MCC_PN && vlen >= 8) {
        uint8_t dlci = val[0] & 0x3fu;
        uint16_t peer_mtu = (uint16_t)(val[4] | ((uint16_t)val[5] << 8));
        if (peer_mtu >= 23 && peer_mtu < rf->mtu)
            rf->mtu = peer_mtu;
        if (is_cmd) {
            uint8_t rsp[8];
            memcpy(rsp, val, 8);
            if ((val[1] & 0xf0u) == 0xf0u) {
                rsp[1] = 0xe0u; /* credit flow granted */
                rf->credit_flow = 1;
                pthread_mutex_lock(&rf->lock);
                rf->tx_credits = val[7];
                pthread_mutex_unlock(&rf->lock);
                rsp[7] = (uint8_t)RF_INIT_CREDITS;
            } else {
                rsp[1] = 0;
                rsp[7] = 0;
            }
            rsp[4] = (uint8_t)(rf->mtu & 0xffu);
            rsp[5] = (uint8_t)(rf->mtu >> 8);
            rf->data_dlci = dlci;
            (void)send_mcc(rf, MCC_PN, 0, rsp, sizeof(rsp));
        } else {
            /* PN response to our PN command: now send SABM on data DLCI. */
            if ((val[1] & 0xf0u) == 0xe0u) {
                rf->credit_flow = 1;
                pthread_mutex_lock(&rf->lock);
                rf->tx_credits = val[7];
                pthread_mutex_unlock(&rf->lock);
            }
            (void)send_frame(rf, dlci, rf->initiator, RF_SABM | RF_PF, 0, 0, NULL, 0);
        }
    } else if (type == MCC_MSC && vlen >= 2) {
        uint8_t dlci = val[0] >> 2;
        if (is_cmd) {
            /* Echo MSC response. */
            (void)send_mcc(rf, MCC_MSC, 0, val, vlen);
            rf->msc_rx = 1;
            if (!rf->msc_sent && dlci == rf->data_dlci) {
                rf->msc_sent = 1;
                send_msc(rf, dlci, 1);
            }
            maybe_notify_ready(rf);
        } else {
            maybe_notify_ready(rf);
        }
    } else if (type == MCC_RPN && is_cmd) {
        /* Echo RPN response with defaults. */
        (void)send_mcc(rf, MCC_RPN, 0, val, vlen);
    } else if (is_cmd) {
        uint8_t nsc = data[0];
        (void)send_mcc(rf, MCC_NSC, 0, &nsc, 1);
    }
}

void bt_rfcomm_input(struct bt_rfcomm *rf, const uint8_t *data, size_t len)
{
    if (!rf || !data || len < 4)
        return;
    uint8_t addr = data[0];
    uint8_t ctrl = data[1];
    uint8_t dlci = addr >> 2;
    uint8_t ftype = ctrl & ~RF_PF;
    int pf = (ctrl & RF_PF) != 0;

    size_t hdr_len = 3;
    size_t plen;
    if (data[2] & 0x01u) {
        plen = data[2] >> 1;
    } else {
        if (len < 5)
            return;
        plen = (size_t)(data[2] >> 1) | ((size_t)data[3] << 7);
        hdr_len = 4;
    }
    size_t extra_credit = (ftype == RF_UIH && pf && dlci != 0 && rf->credit_flow) ? 1u : 0u;
    if (hdr_len + extra_credit + plen + 1u > len)
        return;

    /* Verify FCS. */
    size_t fcs_cover = (ftype == RF_UIH) ? 2u : hdr_len;
    uint8_t want_fcs = bt_rfcomm_fcs(data, fcs_cover);
    if (data[hdr_len + extra_credit + plen] != want_fcs) {
        LOGW(TAG, "RFCOMM bad FCS on dlci=%u ctrl=0x%02x", (unsigned)dlci, (unsigned)ctrl);
        return;
    }

    const uint8_t *payload = data + hdr_len + extra_credit;

    if (ftype == RF_SABM) {
        /* Responder accepts DLCI 0 or data DLCI. */
        (void)send_frame(rf, dlci, !rf->initiator, RF_UA | RF_PF, 0, 0, NULL, 0);
        if (dlci == 0) {
            rf->mux_up = 1;
        } else {
            rf->data_dlci = dlci;
            rf->data_up = 1;
            if (!rf->msc_sent) {
                rf->msc_sent = 1;
                send_msc(rf, dlci, 1);
            }
            maybe_notify_ready(rf);
        }
    } else if (ftype == RF_UA) {
        if (dlci == 0 && !rf->mux_up) {
            rf->mux_up = 1;
            if (rf->initiator && rf->data_dlci)
                send_pn_cmd(rf, rf->data_dlci);
        } else if (dlci == rf->data_dlci && !rf->data_up) {
            rf->data_up = 1;
            if (!rf->msc_sent) {
                rf->msc_sent = 1;
                send_msc(rf, dlci, 1);
            }
            maybe_notify_ready(rf);
        }
    } else if (ftype == RF_DISC) {
        (void)send_frame(rf, dlci, !rf->initiator, RF_UA | RF_PF, 0, 0, NULL, 0);
        if (dlci == 0 || dlci == rf->data_dlci) {
            bt_rfcomm_link_down(rf);
            if (rf->ops.on_closed)
                rf->ops.on_closed(rf->ops.user);
        }
    } else if (ftype == RF_DM) {
        if (dlci == 0 || dlci == rf->data_dlci) {
            bt_rfcomm_link_down(rf);
            if (rf->ops.on_closed)
                rf->ops.on_closed(rf->ops.user);
        }
    } else if (ftype == RF_UIH) {
        if (dlci == 0) {
            handle_mcc(rf, payload, plen);
            return;
        }
        if (dlci != rf->data_dlci)
            return;
        int send_credits = 0;
        pthread_mutex_lock(&rf->lock);
        if (extra_credit) {
            uint8_t c = data[hdr_len];
            if (c) {
                rf->tx_credits += c;
                pthread_cond_broadcast(&rf->tx_cond);
            }
        }
        if (plen > 0) {
            for (size_t i = 0; i < plen && rf->rx_len < RF_RX_BUF_SZ; i++) {
                rf->rx_ring[rf->rx_tail] = payload[i];
                rf->rx_tail = (rf->rx_tail + 1u) % RF_RX_BUF_SZ;
                rf->rx_len++;
            }
            pthread_cond_broadcast(&rf->rx_cond);
            if (rf->credit_flow) {
                rf->rx_credits_held++;
                if (rf->rx_credits_held >= 4 && RF_RX_BUF_SZ - rf->rx_len >= rf->mtu * 4u) {
                    send_credits = rf->rx_credits_held;
                    rf->rx_credits_held = 0;
                }
            }
        }
        pthread_mutex_unlock(&rf->lock);
        if (send_credits > 0)
            (void)send_frame(rf, rf->data_dlci, rf->initiator, RF_UIH, 1, (uint8_t)send_credits,
                             NULL, 0);
    }
}

/* ---- cp_stream implementation ---- */

static int stream_read(struct cp_stream *s, uint8_t *buf, size_t len, int timeout_ms)
{
    struct bt_rfcomm *rf = (struct bt_rfcomm *)s;
    struct timespec ts;
    int send_credits = 0;
    size_t got = 0;

    if (!len)
        return 0;
    if (timeout_ms >= 0) {
        clock_gettime(CLOCK_MONOTONIC, &ts);
        ts.tv_sec += timeout_ms / 1000;
        ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
        if (ts.tv_nsec >= 1000000000L) {
            ts.tv_sec++;
            ts.tv_nsec -= 1000000000L;
        }
    }

    pthread_mutex_lock(&rf->lock);
    while (rf->rx_len == 0 && !rf->closed) {
        if (timeout_ms == 0)
            break;
        int rc = timeout_ms < 0 ? pthread_cond_wait(&rf->rx_cond, &rf->lock)
                                : pthread_cond_timedwait(&rf->rx_cond, &rf->lock, &ts);
        if (rc != 0)
            break;
    }
    while (got < len && rf->rx_len > 0) {
        buf[got++] = rf->rx_ring[rf->rx_head];
        rf->rx_head = (rf->rx_head + 1u) % RF_RX_BUF_SZ;
        rf->rx_len--;
    }
    int is_closed = rf->closed;
    if (rf->credit_flow && rf->rx_credits_held > 0 && !rf->closed &&
        RF_RX_BUF_SZ - rf->rx_len >= rf->mtu * 2u) {
        send_credits = rf->rx_credits_held;
        rf->rx_credits_held = 0;
    }
    pthread_mutex_unlock(&rf->lock);

    if (send_credits > 0)
        (void)send_frame(rf, rf->data_dlci, rf->initiator, RF_UIH, 1, (uint8_t)send_credits, NULL,
                         0);

    if (got > 0)
        return (int)got;
    return is_closed ? -1 : 0;
}

static int stream_write(struct cp_stream *s, const uint8_t *buf, size_t len)
{
    struct bt_rfcomm *rf = (struct bt_rfcomm *)s;
    size_t off = 0;

    while (off < len) {
        size_t chunk = len - off;
        if (chunk > rf->mtu)
            chunk = rf->mtu;

        pthread_mutex_lock(&rf->lock);
        while (rf->credit_flow && rf->tx_credits <= 0 && !rf->closed) {
            struct timespec ts;
            clock_gettime(CLOCK_MONOTONIC, &ts);
            ts.tv_sec += 5;
            if (pthread_cond_timedwait(&rf->tx_cond, &rf->lock, &ts) != 0)
                break;
        }
        if (rf->closed || (rf->credit_flow && rf->tx_credits <= 0)) {
            pthread_mutex_unlock(&rf->lock);
            return -1;
        }
        if (rf->credit_flow)
            rf->tx_credits--;
        pthread_mutex_unlock(&rf->lock);

        if (send_frame(rf, rf->data_dlci, rf->initiator, RF_UIH, 0, 0, buf + off, chunk) != 0)
            return -1;
        off += chunk;
    }
    return 0;
}

static void stream_close(struct cp_stream *s)
{
    struct bt_rfcomm *rf = (struct bt_rfcomm *)s;
    int was_open;
    pthread_mutex_lock(&rf->lock);
    was_open = !rf->closed;
    rf->closed = 1;
    pthread_cond_broadcast(&rf->rx_cond);
    pthread_cond_broadcast(&rf->tx_cond);
    pthread_mutex_unlock(&rf->lock);
    if (was_open && rf->data_up)
        (void)send_frame(rf, rf->data_dlci, rf->initiator, RF_DISC | RF_PF, 0, 0, NULL, 0);
}

struct bt_rfcomm *bt_rfcomm_create(int initiator, const struct bt_rfcomm_ops *ops)
{
    struct bt_rfcomm *rf;
    pthread_condattr_t ca;
    if (!ops)
        return NULL;
    rf = calloc(1, sizeof(*rf));
    if (!rf)
        return NULL;
    rf->initiator = initiator ? 1 : 0;
    rf->ops = *ops;
    rf->mtu = RF_MAX_MTU;
    rf->stream.read = stream_read;
    rf->stream.write = stream_write;
    rf->stream.close = stream_close;
    pthread_mutex_init(&rf->lock, NULL);
    pthread_condattr_init(&ca);
    pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    pthread_cond_init(&rf->rx_cond, &ca);
    pthread_cond_init(&rf->tx_cond, &ca);
    pthread_condattr_destroy(&ca);
    return rf;
}

int bt_rfcomm_connect(struct bt_rfcomm *rf, uint8_t remote_channel)
{
    if (!rf || !rf->initiator || remote_channel < 1 || remote_channel > 30)
        return -1;
    /* Direction bit D = !initiator for outgoing client -> server channel, so
     * server channel N from initiator has D=0 -> DLCI = (N << 1) | 0!
     * Wait: per Bluetooth RFCOMM spec §5.4, D bit = 1 for the responder of
     * DLCI 0, D = 0 for the initiator of DLCI 0; server channel on responder
     * has D = 0 -> DLCI = (ch << 1) | 0! (i.e. direction = !initiator). */
    rf->data_dlci = (uint8_t)(remote_channel << 1);
    return send_frame(rf, 0, 1, RF_SABM | RF_PF, 0, 0, NULL, 0);
}

void bt_rfcomm_link_down(struct bt_rfcomm *rf)
{
    if (!rf)
        return;
    pthread_mutex_lock(&rf->lock);
    rf->closed = 1;
    pthread_cond_broadcast(&rf->rx_cond);
    pthread_cond_broadcast(&rf->tx_cond);
    pthread_mutex_unlock(&rf->lock);
}

struct cp_stream *bt_rfcomm_stream(struct bt_rfcomm *rf)
{
    return rf ? &rf->stream : NULL;
}

void bt_rfcomm_destroy(struct bt_rfcomm *rf)
{
    if (!rf)
        return;
    bt_rfcomm_link_down(rf);
    pthread_cond_destroy(&rf->rx_cond);
    pthread_cond_destroy(&rf->tx_cond);
    pthread_mutex_destroy(&rf->lock);
    free(rf);
}
