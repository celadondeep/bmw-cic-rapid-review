/*
 * Raw-Ethernet dual-stack lwIP netif for the wireless CarPlay SoftAP.
 */
#include "cp_net_eth.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "lwip/etharp.h"
#include "lwip/ethip6.h"
#include "lwip/ip4_addr.h"
#include "lwip/ip6_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/priv/tcp_priv.h"
#include "lwip/tcp.h"
#include "lwip/tcpip.h"
#include "netif/ethernet.h"

#include "cp_log.h"
#include "cp_net.h"

#define TAG "net-eth"
#define ETH_MAX_FRAME 1600
#define LOG_FRAMES 120 /* the first frames each way go to the log: the phone's way from the join to AirPlay */

#define TCP_FLOWS 8 /* AirPlay has a handful of TCP connections at once */

/* One direction of one TCP connection: the sequence number after the highest byte seen. */
struct tcp_flow {
    uint8_t key[37]; /* family, source and destination address (16 each), ports */
    int used;
    uint32_t next;
    unsigned long stamp;
};

struct tcp_track {
    struct tcp_flow f[TCP_FLOWS];
    unsigned long clock;
};

struct cp_net_eth {
    struct netif netif;
    struct cp_net_eth_cfg cfg;
    uint8_t ipv6[16];
    char ipv4_text[20];
    char ipv6_text[48];
    unsigned long rx_frames, rx_dropped, tx_frames, tx_failed;
    unsigned rx_logged, tx_logged;
    struct tcp_track rx_track, tx_track; /* the RX thread's, and lwIP's (under its core lock) */
    unsigned long rx_tcp, rx_tcp_ahead, rx_tcp_behind, tx_tcp, tx_tcp_again;
    int acks_held; /* TCP data came in since the last flush (the RX thread's) */
};

static uint32_t be32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

/* A TCP segment's connection key, sequence number and length in sequence space (data, SYN and FIN). 0 if the frame is
 * no unfragmented TCP over IPv4 or IPv6 (without extension headers). */
static int tcp_seg(const uint8_t *f, size_t len, uint8_t key[37], uint32_t *seq, uint32_t *span)
{
    const uint8_t *t;
    size_t ip_payload, doff;
    unsigned type;
    if (len < 14u + 20u)
        return 0;
    type = (unsigned)f[12] << 8 | f[13];
    memset(key, 0, 37);
    if (type == 0x0800u) {
        size_t ihl = (f[14] & 15u) * 4u, total = (size_t)f[16] << 8 | f[17];
        if (f[23] != 6u || ihl < 20u || ((f[20] & 0x3fu) | f[21]) != 0 || total < ihl || 14u + total > len)
            return 0;
        key[0] = 4;
        memcpy(key + 1, f + 26, 4);
        memcpy(key + 17, f + 30, 4);
        t = f + 14 + ihl;
        ip_payload = total - ihl;
    } else if (type == 0x86ddu && len >= 54u) {
        size_t pl = (size_t)f[18] << 8 | f[19];
        if (f[20] != 6u || 54u + pl > len)
            return 0;
        key[0] = 6;
        memcpy(key + 1, f + 22, 32);
        t = f + 54;
        ip_payload = pl;
    } else {
        return 0;
    }
    if (ip_payload < 20u)
        return 0;
    doff = (size_t)(t[12] >> 4) * 4u;
    if (doff < 20u || doff > ip_payload)
        return 0;
    memcpy(key + 33, t, 4); /* ports */
    *seq = be32(t + 4);
    *span = (uint32_t)(ip_payload - doff) + ((t[13] & 0x02u) ? 1u : 0u) + ((t[13] & 0x01u) ? 1u : 0u);
    return 1;
}

/* Where a segment starts against the connection's next sequence number: 0 in order (or the first seen), 1 ahead
 * (a gap before it), -1 behind (sent before). Segments without data are not counted (returns 2). */
static int tcp_track_seg(struct tcp_track *tr, const uint8_t *f, size_t len)
{
    uint8_t key[37];
    uint32_t seq, span;
    struct tcp_flow *fl = NULL, *lru = &tr->f[0];
    int r = 0;
    if (!tcp_seg(f, len, key, &seq, &span) || span == 0)
        return 2;
    for (int i = 0; i < TCP_FLOWS; i++) {
        if (tr->f[i].used && memcmp(tr->f[i].key, key, sizeof(key)) == 0) {
            fl = &tr->f[i];
            break;
        }
        if (!tr->f[i].used || (lru->used && tr->f[i].stamp < lru->stamp))
            lru = &tr->f[i];
    }
    if (!fl) {
        fl = lru;
        memcpy(fl->key, key, sizeof(key));
        fl->used = 1;
        fl->next = seq + span;
    } else {
        int32_t d = (int32_t)(seq - fl->next);
        if (d > 0)
            r = 1;
        else if (d < 0)
            r = -1;
        if ((int32_t)(seq + span - fl->next) > 0)
            fl->next = seq + span;
    }
    fl->stamp = ++tr->clock;
    return r;
}

#define NS_LEN 78u       /* Ethernet, IPv6 and a Neighbor Solicitation without options */
#define NS_SLLA_LEN 86u  /* with the sender's link-layer address */

/* While an iPhone still checks its new address (Duplicate Address Detection, 1 to 2 s after it joins), it already uses
 * it, and asks for ours without saying its own link-layer address, as RFC 4429 3.3 has it. lwIP's nd6_input drops such
 * a solicitation, so the phone asks again when its address is checked, and AirPlay connects that much later. The
 * Ethernet header has the address: the option is added from it, and lwIP answers. Returns 1 with the new frame in out;
 * 0 if f is anything else. The checksum is carried on, not made anew: a damaged frame stays damaged. */
static int ns_add_slla(const uint8_t *f, size_t len, uint8_t out[NS_SLLA_LEN])
{
    static const uint8_t any[16];
    uint32_t sum;
    if (len < NS_LEN || f[12] != 0x86u || f[13] != 0xddu || f[18] != 0 || f[19] != 24u || f[20] != 58u ||
        f[21] != 255u || f[54] != 135u || f[55] != 0 || f[22] == 0xffu || (f[6] & 1u) || memcmp(f + 22, any, 16) == 0)
        return 0;
    memcpy(out, f, NS_LEN);
    out[19] = 32u;
    out[78] = 1u; /* source link-layer address, 8 bytes */
    out[79] = 1u;
    memcpy(out + 80, f + 6, 6);
    /* RFC 1624: the pseudo header's length is 8 more, and the option comes in. */
    sum = (uint32_t)(uint16_t)~((unsigned)f[56] << 8 | f[57]) + 8u;
    for (size_t i = NS_LEN; i < NS_SLLA_LEN; i += 2)
        sum += (uint32_t)out[i] << 8 | out[i + 1];
    while (sum >> 16)
        sum = (sum & 0xffffu) + (sum >> 16);
    sum = ~sum & 0xffffu;
    out[56] = (uint8_t)(sum >> 8);
    out[57] = (uint8_t)sum;
    return 1;
}

static void log_frame(unsigned *count, const char *dir, const uint8_t *f, size_t len)
{
    unsigned type, proto, l4;
    char from[48], to[48];
    if (*count >= LOG_FRAMES || len < 14 || !CP_LOG_ON(CP_LOG_INFO))
        return;
    ++*count;
    type = (unsigned)f[12] << 8 | f[13];
    if (type == 0x0806 && len >= 42) {
        LOGI(TAG, "%s ARP %s %u.%u.%u.%u -> %u.%u.%u.%u", dir, f[21] == 1 ? "request" : "reply", f[28], f[29], f[30],
             f[31], f[38], f[39], f[40], f[41]);
        return;
    }
    if (type == 0x0800 && len >= 34) {
        snprintf(from, sizeof(from), "%u.%u.%u.%u", f[26], f[27], f[28], f[29]);
        snprintf(to, sizeof(to), "%u.%u.%u.%u", f[30], f[31], f[32], f[33]);
        proto = f[23];
        l4 = 14u + (f[14] & 15u) * 4u;
    } else if (type == 0x86dd && len >= 54) {
        snprintf(from, sizeof(from), "IPv6");
        snprintf(to, sizeof(to), "IPv6");
        proto = f[20];
        l4 = 54;
    } else {
        LOGI(TAG, "%s type %04x, %u bytes", dir, type, (unsigned)len);
        return;
    }
    if ((proto == 6 || proto == 17) && len >= l4 + 14)
        LOGI(TAG, "%s %s %s:%u -> %s:%u, %u bytes%s%s%s", dir, proto == 6 ? "TCP" : "UDP", from,
             (unsigned)f[l4] << 8 | f[l4 + 1], to, (unsigned)f[l4 + 2] << 8 | f[l4 + 3], (unsigned)len,
             proto == 6 && (f[l4 + 13] & 2) ? " SYN" : "", proto == 6 && (f[l4 + 13] & 1) ? " FIN" : "",
             proto == 6 && (f[l4 + 13] & 4) ? " RST" : "");
    else
        LOGI(TAG, "%s protocol %u type %u %s -> %s, %u bytes", dir, proto, len > l4 ? f[l4] : 0u, from, to,
             (unsigned)len);
}

static err_t eth_link_output(struct netif *netif, struct pbuf *p)
{
    struct cp_net_eth *e = netif->state;
    uint8_t buf[ETH_MAX_FRAME];
    if (p->tot_len > sizeof(buf)) {
        e->tx_failed++;
        return ERR_IF;
    }
    pbuf_copy_partial(p, buf, p->tot_len, 0);
    log_frame(&e->tx_logged, "to the phone:", buf, p->tot_len);
    switch (tcp_track_seg(&e->tx_track, buf, p->tot_len)) {
    case -1:
        e->tx_tcp_again++;
        /* fall through */
    case 0:
    case 1:
        e->tx_tcp++;
        break;
    default:
        break;
    }
    if (!e->cfg.tx || e->cfg.tx(e->cfg.tx_user, buf, p->tot_len) != 0) {
        e->tx_failed++;
        return ERR_IF;
    }
    e->tx_frames++;
    return ERR_OK;
}

static err_t eth_netif_init(struct netif *netif)
{
    struct cp_net_eth *e = netif->state;
    netif->name[0] = 'w';
    netif->name[1] = 'l';
    netif->hwaddr_len = 6;
    memcpy(netif->hwaddr, e->cfg.mac, 6);
    netif->mtu = e->cfg.mtu ? e->cfg.mtu : 1500;
    netif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET | NETIF_FLAG_MLD6;
    netif->output = etharp_output;
    netif->output_ip6 = ethip6_output;
    netif->linkoutput = eth_link_output;
    return ERR_OK;
}

struct cp_net_eth *cp_net_eth_start(const struct cp_net_eth_cfg *cfg)
{
    struct cp_net_eth *e;
    ip4_addr_t ip, mask, gw;
    const ip6_addr_t *ll;

    if (!cfg || cp_net_init() != 0)
        return NULL;
    e = calloc(1, sizeof(*e));
    if (!e)
        return NULL;
    e->cfg = *cfg;
    IP4_ADDR(&ip, cfg->ipv4[0], cfg->ipv4[1], cfg->ipv4[2], cfg->ipv4[3]);
    IP4_ADDR(&mask, cfg->netmask[0], cfg->netmask[1], cfg->netmask[2], cfg->netmask[3]);
    IP4_ADDR(&gw, 0, 0, 0, 0);
    snprintf(e->ipv4_text, sizeof(e->ipv4_text), "%u.%u.%u.%u", cfg->ipv4[0], cfg->ipv4[1],
             cfg->ipv4[2], cfg->ipv4[3]);

    LOCK_TCPIP_CORE();
    if (!netif_add(&e->netif, &ip, &mask, &gw, e, eth_netif_init, ethernet_input)) {
        UNLOCK_TCPIP_CORE();
        LOGE(TAG, "lwIP refused wireless Ethernet netif");
        free(e);
        return NULL;
    }
    netif_create_ip6_linklocal_address(&e->netif, 1);
    netif_ip6_addr_set_state(&e->netif, 0, IP6_ADDR_PREFERRED);
    netif_set_default(&e->netif);
    netif_set_up(&e->netif);
    netif_set_link_up(&e->netif);
    ll = netif_ip6_addr(&e->netif, 0);
    ip6addr_ntoa_r(ll, e->ipv6_text, sizeof(e->ipv6_text));
    /* Copy raw 16-byte network-order IPv6 address. */
    for (int i = 0; i < 4; i++) {
        u32_t w = lwip_ntohl(ll->addr[i]);
        e->ipv6[i * 4 + 0] = (uint8_t)(w >> 24);
        e->ipv6[i * 4 + 1] = (uint8_t)(w >> 16);
        e->ipv6[i * 4 + 2] = (uint8_t)(w >> 8);
        e->ipv6[i * 4 + 3] = (uint8_t)w;
    }
    UNLOCK_TCPIP_CORE();

    LOGI(TAG, "wireless netif up: ipv4 %s, mtu %u", e->ipv4_text, (unsigned)e->netif.mtu);
    return e;
}

void cp_net_eth_stop(struct cp_net_eth *e)
{
    if (!e)
        return;
    LOCK_TCPIP_CORE();
    netif_set_link_down(&e->netif);
    netif_set_down(&e->netif);
    netif_remove(&e->netif);
    UNLOCK_TCPIP_CORE();
    LOGI(TAG, "wireless netif down: %lu rx (%lu dropped), %lu tx (%lu failed); TCP from the phone %lu segments (%lu past "
         "a gap, %lu sent again), to it %lu (%lu sent again)", e->rx_frames, e->rx_dropped, e->tx_frames, e->tx_failed,
         e->rx_tcp, e->rx_tcp_ahead, e->rx_tcp_behind, e->tx_tcp, e->tx_tcp_again);
    free(e);
}

static void flush_tcp_acks(void)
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

void cp_net_eth_rx_batch(struct cp_net_eth *e, const uint8_t *const *frames, const size_t *lens,
                         size_t count)
{
    struct pbuf *q[32];
    size_t i, nq = 0;

    if (!e || count == 0)
        return;
    for (i = 0; i < count; i++) {
        unsigned long rx_tcp_before = e->rx_tcp;
        if (!frames[i] || lens[i] < 14 || lens[i] > ETH_MAX_FRAME)
            continue;
        log_frame(&e->rx_logged, "from the phone:", frames[i], lens[i]);
        switch (tcp_track_seg(&e->rx_track, frames[i], lens[i])) {
        case -1:
            e->rx_tcp_behind++;
            e->rx_tcp++;
            break;
        case 1:
            e->rx_tcp_ahead++;
            /* fall through */
        case 0:
            e->rx_tcp++;
            break;
        default:
            break;
        }
        if (e->rx_tcp != rx_tcp_before)
            e->acks_held = 1;
        uint8_t ns[NS_SLLA_LEN];
        const uint8_t *frame = frames[i];
        size_t len = lens[i];
        if (ns_add_slla(frame, len, ns)) {
            frame = ns;
            len = sizeof(ns);
        }
        struct pbuf *p = pbuf_alloc(PBUF_RAW, (u16_t)len, PBUF_POOL);
        if (!p) {
            e->rx_dropped++;
            continue;
        }
        pbuf_take(p, frame, (u16_t)len);
        q[nq++] = p;
        if (nq == 32) {
            LOCK_TCPIP_CORE();
            for (size_t j = 0; j < nq; j++) {
                if (e->netif.input(q[j], &e->netif) != ERR_OK) {
                    pbuf_free(q[j]);
                    e->rx_dropped++;
                } else {
                    e->rx_frames++;
                }
            }
            UNLOCK_TCPIP_CORE();
            nq = 0;
        }
    }
    if (nq > 0) {
        LOCK_TCPIP_CORE();
        for (size_t j = 0; j < nq; j++) {
            if (e->netif.input(q[j], &e->netif) != ERR_OK) {
                pbuf_free(q[j]);
                e->rx_dropped++;
            } else {
                e->rx_frames++;
            }
        }
        UNLOCK_TCPIP_CORE();
    }
}

int cp_net_eth_acks_held(const struct cp_net_eth *e)
{
    return e && e->acks_held;
}

void cp_net_eth_flush_acks(struct cp_net_eth *e)
{
    if (!e || !e->acks_held)
        return;
    e->acks_held = 0;
    LOCK_TCPIP_CORE();
    flush_tcp_acks();
    UNLOCK_TCPIP_CORE();
}

void cp_net_eth_rx(struct cp_net_eth *e, const uint8_t *frame, size_t len)
{
    cp_net_eth_rx_batch(e, &frame, &len, 1);
}

void cp_net_eth_counters(const struct cp_net_eth *e, struct cp_net_eth_counters *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof(*out));
    if (!e)
        return;
    out->rx_frames = e->rx_frames;
    out->rx_dropped = e->rx_dropped;
    out->tx_frames = e->tx_frames;
    out->tx_failed = e->tx_failed;
    out->rx_tcp = e->rx_tcp;
    out->rx_tcp_ahead = e->rx_tcp_ahead;
    out->rx_tcp_behind = e->rx_tcp_behind;
    out->tx_tcp = e->tx_tcp;
    out->tx_tcp_again = e->tx_tcp_again;
}

struct netif *cp_net_eth_netif(struct cp_net_eth *e)
{
    return e ? &e->netif : NULL;
}

void cp_net_eth_ipv6(const struct cp_net_eth *e, uint8_t out[16])
{
    if (e && out)
        memcpy(out, e->ipv6, 16);
}

const char *cp_net_eth_ipv6_text(const struct cp_net_eth *e)
{
    return e ? e->ipv6_text : "";
}

const char *cp_net_eth_ipv4_text(const struct cp_net_eth *e)
{
    return e ? e->ipv4_text : "";
}
