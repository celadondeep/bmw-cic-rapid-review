/*
 * Minimal single-client DHCPv4 server (RFC 2131) over lwIP raw UDP.
 */
#include "cp_dhcpd.h"

#include <stdlib.h>
#include <string.h>

#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/tcpip.h"
#include "lwip/udp.h"

#include "cp_log.h"

#define TAG "dhcpd"

#define DHCP_SERVER_PORT 67
#define DHCP_CLIENT_PORT 68
#define DHCP_FIXED_LEN 240 /* 236-byte BOOTP header + 4-byte magic cookie */
#define DHCP_MIN_REPLY 300

#define DHCP_OP_REQUEST 1
#define DHCP_OP_REPLY 2

#define DHCP_MSG_DISCOVER 1
#define DHCP_MSG_OFFER 2
#define DHCP_MSG_REQUEST 3
#define DHCP_MSG_DECLINE 4
#define DHCP_MSG_ACK 5
#define DHCP_MSG_NAK 6
#define DHCP_MSG_RELEASE 7
#define DHCP_MSG_INFORM 8

#define DHCP_OPT_PAD 0
#define DHCP_OPT_SUBNET_MASK 1
#define DHCP_OPT_REQUESTED_IP 50
#define DHCP_OPT_LEASE_TIME 51
#define DHCP_OPT_MSG_TYPE 53
#define DHCP_OPT_SERVER_ID 54
#define DHCP_OPT_END 255

static const uint8_t DHCP_MAGIC[4] = {99, 130, 83, 99};

void cp_dhcpd_state_init(struct cp_dhcpd_state *st, const struct cp_dhcpd_cfg *cfg)
{
    memset(st, 0, sizeof(*st));
    st->cfg = *cfg;
    if (st->cfg.lease_sec == 0)
        st->cfg.lease_sec = 86400u;
}

static uint8_t *put_opt(uint8_t *p, uint8_t *end, uint8_t code, uint8_t len, const void *val)
{
    if ((size_t)(end - p) < (size_t)len + 2u)
        return p;
    *p++ = code;
    *p++ = len;
    if (len) {
        memcpy(p, val, len);
        p += len;
    }
    return p;
}

size_t cp_dhcpd_process(struct cp_dhcpd_state *st, const uint8_t *req, size_t req_len,
                        uint8_t *out, size_t out_cap, int *broadcast)
{
    uint8_t msg_type = 0;
    uint8_t req_ip[4] = {0, 0, 0, 0};
    int has_req_ip = 0;
    uint8_t srv_id[4] = {0, 0, 0, 0};
    int has_srv_id = 0;
    uint8_t reply_type = 0;
    size_t i;

    if (broadcast)
        *broadcast = 1;
    if (!st || !req || !out || req_len < DHCP_FIXED_LEN || out_cap < DHCP_MIN_REPLY)
        return 0;
    if (req[0] != DHCP_OP_REQUEST || req[1] != 1 || req[2] != 6)
        return 0;
    if (memcmp(req + 236, DHCP_MAGIC, 4) != 0)
        return 0;

    for (i = 240; i < req_len;) {
        uint8_t code = req[i++];
        if (code == DHCP_OPT_PAD)
            continue;
        if (code == DHCP_OPT_END)
            break;
        if (i >= req_len)
            break;
        uint8_t olen = req[i++];
        if (i + olen > req_len)
            break;
        if (code == DHCP_OPT_MSG_TYPE && olen == 1) {
            msg_type = req[i];
        } else if (code == DHCP_OPT_REQUESTED_IP && olen == 4) {
            memcpy(req_ip, req + i, 4);
            has_req_ip = 1;
        } else if (code == DHCP_OPT_SERVER_ID && olen == 4) {
            memcpy(srv_id, req + i, 4);
            has_srv_id = 1;
        }
        i += olen;
    }

    if (has_srv_id && memcmp(srv_id, st->cfg.server_ip, 4) != 0)
        return 0;

    if (msg_type == DHCP_MSG_DISCOVER) {
        reply_type = DHCP_MSG_OFFER;
    } else if (msg_type == DHCP_MSG_REQUEST) {
        if (has_req_ip && memcmp(req_ip, st->cfg.client_ip, 4) != 0) {
            reply_type = DHCP_MSG_NAK;
        } else if (!has_req_ip && (req[12] | req[13] | req[14] | req[15]) != 0 &&
                   memcmp(req + 12, st->cfg.client_ip, 4) != 0) {
            reply_type = DHCP_MSG_NAK;
        } else {
            reply_type = DHCP_MSG_ACK;
            memcpy(st->leased_mac, req + 28, 6);
            st->has_lease = 1;
        }
    } else if (msg_type == DHCP_MSG_INFORM) {
        reply_type = DHCP_MSG_ACK;
    } else if (msg_type == DHCP_MSG_RELEASE || msg_type == DHCP_MSG_DECLINE) {
        if (st->has_lease && memcmp(st->leased_mac, req + 28, 6) == 0)
            st->has_lease = 0;
        return 0;
    } else {
        return 0;
    }

    memset(out, 0, DHCP_MIN_REPLY);
    out[0] = DHCP_OP_REPLY;
    out[1] = 1;
    out[2] = 6;
    out[3] = 0;
    memcpy(out + 4, req + 4, 4);   /* xid */
    memcpy(out + 10, req + 10, 2); /* flags */
    if (msg_type == DHCP_MSG_INFORM) {
        memcpy(out + 12, req + 12, 4); /* ciaddr */
    } else if (reply_type != DHCP_MSG_NAK) {
        memcpy(out + 16, st->cfg.client_ip, 4); /* yiaddr */
    }
    memcpy(out + 20, st->cfg.server_ip, 4); /* siaddr */
    memcpy(out + 28, req + 28, 16);         /* chaddr */
    memcpy(out + 236, DHCP_MAGIC, 4);

    uint8_t *p = out + 240;
    uint8_t *end = out + out_cap - 1;
    p = put_opt(p, end, DHCP_OPT_MSG_TYPE, 1, &reply_type);
    p = put_opt(p, end, DHCP_OPT_SERVER_ID, 4, st->cfg.server_ip);
    if (reply_type != DHCP_MSG_NAK) {
        p = put_opt(p, end, DHCP_OPT_SUBNET_MASK, 4, st->cfg.netmask);
        if (msg_type != DHCP_MSG_INFORM) {
            uint8_t lt[4];
            uint32_t s = st->cfg.lease_sec;
            lt[0] = (uint8_t)(s >> 24);
            lt[1] = (uint8_t)(s >> 16);
            lt[2] = (uint8_t)(s >> 8);
            lt[3] = (uint8_t)s;
            p = put_opt(p, end, DHCP_OPT_LEASE_TIME, 4, lt);
        }
    }
    *p++ = DHCP_OPT_END;

    size_t len = (size_t)(p - out);
    if (len < DHCP_MIN_REPLY)
        len = DHCP_MIN_REPLY;

    if (broadcast) {
        /* Always broadcast OFFER/NAK or when client set broadcast flag or ciaddr==0. */
        int bcast_flag = (req[10] & 0x80) != 0;
        int has_ciaddr = (req[12] | req[13] | req[14] | req[15]) != 0;
        *broadcast = (reply_type == DHCP_MSG_NAK || reply_type == DHCP_MSG_OFFER || bcast_flag ||
                      !has_ciaddr)
                         ? 1
                         : 0;
    }
    return len;
}

struct cp_dhcpd {
    struct udp_pcb *pcb;
    struct netif *netif;
    struct cp_dhcpd_state st;
};

static void dhcpd_recv(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr,
                       u16_t port)
{
    struct cp_dhcpd *d = arg;
    uint8_t req[600];
    uint8_t rep[576];
    int bcast = 1;
    size_t rlen;

    (void)addr;
    (void)port;
    if (!p)
        return;
    if (p->tot_len >= DHCP_FIXED_LEN && p->tot_len <= sizeof(req)) {
        pbuf_copy_partial(p, req, p->tot_len, 0);
        rlen = cp_dhcpd_process(&d->st, req, p->tot_len, rep, sizeof(rep), &bcast);
        if (rlen > 0) {
            struct pbuf *q = pbuf_alloc(PBUF_TRANSPORT, (u16_t)rlen, PBUF_RAM);
            if (q) {
                ip_addr_t dst;
                if (bcast) {
                    IP_ADDR4(&dst, 255, 255, 255, 255);
                } else {
                    IP_ADDR4(&dst, d->st.cfg.client_ip[0], d->st.cfg.client_ip[1],
                             d->st.cfg.client_ip[2], d->st.cfg.client_ip[3]);
                }
                pbuf_take(q, rep, (u16_t)rlen);
                udp_sendto_if(pcb, q, &dst, DHCP_CLIENT_PORT, d->netif);
                pbuf_free(q);
                LOGI(TAG, "sent DHCP %s (%u bytes, %s) -> %u.%u.%u.%u",
                     rep[242] == DHCP_MSG_OFFER ? "OFFER"
                     : rep[242] == DHCP_MSG_ACK ? "ACK"
                                                : "NAK",
                     (unsigned)rlen, bcast ? "bcast" : "unicast", d->st.cfg.client_ip[0],
                     d->st.cfg.client_ip[1], d->st.cfg.client_ip[2], d->st.cfg.client_ip[3]);
            }
        }
    }
    pbuf_free(p);
}

struct cp_dhcpd *cp_dhcpd_start(struct netif *netif, const struct cp_dhcpd_cfg *cfg)
{
    struct cp_dhcpd *d;
    if (!netif || !cfg)
        return NULL;
    d = calloc(1, sizeof(*d));
    if (!d)
        return NULL;
    d->netif = netif;
    cp_dhcpd_state_init(&d->st, cfg);

    LOCK_TCPIP_CORE();
    d->pcb = udp_new_ip_type(IPADDR_TYPE_V4);
    if (!d->pcb) {
        UNLOCK_TCPIP_CORE();
        LOGE(TAG, "no UDP PCB for DHCP server");
        free(d);
        return NULL;
    }
    ip_set_option(d->pcb, SOF_BROADCAST);
    udp_bind_netif(d->pcb, netif);
    if (udp_bind(d->pcb, IP4_ADDR_ANY, DHCP_SERVER_PORT) != ERR_OK) {
        udp_remove(d->pcb);
        UNLOCK_TCPIP_CORE();
        LOGE(TAG, "cannot bind DHCP UDP port 67");
        free(d);
        return NULL;
    }
    udp_recv(d->pcb, dhcpd_recv, d);
    UNLOCK_TCPIP_CORE();
    LOGI(TAG, "DHCP server up: %u.%u.%u.%u -> client %u.%u.%u.%u", cfg->server_ip[0],
         cfg->server_ip[1], cfg->server_ip[2], cfg->server_ip[3], cfg->client_ip[0],
         cfg->client_ip[1], cfg->client_ip[2], cfg->client_ip[3]);
    return d;
}

int cp_dhcpd_leased(const struct cp_dhcpd *d) { return d ? d->st.has_lease : 0; }

void cp_dhcpd_stop(struct cp_dhcpd *d)
{
    if (!d)
        return;
    LOCK_TCPIP_CORE();
    if (d->pcb) {
        udp_recv(d->pcb, NULL, NULL);
        udp_remove(d->pcb);
        d->pcb = NULL;
    }
    UNLOCK_TCPIP_CORE();
    free(d);
}
