/*
 * Minimal L2CAP Basic Mode layer for BR/EDR (SDP + RFCOMM).
 */
#include "bt_l2cap.h"

#include <stdlib.h>
#include <string.h>

#include "cp_log.h"

#define TAG "bt-l2cap"

#define L2CAP_MAX_CHANS 8
#define L2CAP_OUR_MTU 1000u

#define SIG_CMD_REJECT 0x01u
#define SIG_CONN_REQ 0x02u
#define SIG_CONN_RSP 0x03u
#define SIG_CONF_REQ 0x04u
#define SIG_CONF_RSP 0x05u
#define SIG_DISCONN_REQ 0x06u
#define SIG_DISCONN_RSP 0x07u
#define SIG_ECHO_REQ 0x08u
#define SIG_ECHO_RSP 0x09u
#define SIG_INFO_REQ 0x0au
#define SIG_INFO_RSP 0x0bu

struct l2cap_chan {
    int used;
    uint16_t local_cid;
    uint16_t remote_cid;
    uint16_t psm;
    int initiator;
    int local_cfg_done;
    int remote_cfg_done;
    int open_notified;
};

struct bt_l2cap {
    struct bt_l2cap_ops ops;
    struct l2cap_chan ch[L2CAP_MAX_CHANS];
    uint16_t next_cid;
    uint8_t next_id;
};

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)(v >> 8);
}

static int send_pdu(struct bt_l2cap *l2, uint16_t dcid, const uint8_t *payload, size_t plen)
{
    uint8_t buf[1040];
    if (plen + 4u > sizeof(buf) || !l2->ops.acl_tx)
        return -1;
    put_le16(buf, (uint16_t)plen);
    put_le16(buf + 2, dcid);
    if (plen)
        memcpy(buf + 4, payload, plen);
    return l2->ops.acl_tx(l2->ops.user, buf, plen + 4u);
}

static int send_sig(struct bt_l2cap *l2, uint8_t code, uint8_t id, const uint8_t *data, size_t dlen)
{
    uint8_t sig[128];
    if (dlen + 4u > sizeof(sig))
        return -1;
    sig[0] = code;
    sig[1] = id;
    put_le16(sig + 2, (uint16_t)dlen);
    if (dlen)
        memcpy(sig + 4, data, dlen);
    return send_pdu(l2, BT_L2CAP_CID_SIG, sig, dlen + 4u);
}

static uint8_t alloc_id(struct bt_l2cap *l2)
{
    if (++l2->next_id == 0)
        l2->next_id = 1;
    return l2->next_id;
}

static struct l2cap_chan *find_local(struct bt_l2cap *l2, uint16_t lcid)
{
    for (int i = 0; i < L2CAP_MAX_CHANS; i++)
        if (l2->ch[i].used && l2->ch[i].local_cid == lcid)
            return &l2->ch[i];
    return NULL;
}

static struct l2cap_chan *alloc_chan(struct bt_l2cap *l2, uint16_t psm, int initiator)
{
    for (int i = 0; i < L2CAP_MAX_CHANS; i++) {
        if (!l2->ch[i].used) {
            memset(&l2->ch[i], 0, sizeof(l2->ch[i]));
            l2->ch[i].used = 1;
            l2->ch[i].local_cid = l2->next_cid++;
            if (l2->next_cid < 0x0040u)
                l2->next_cid = 0x0040u;
            l2->ch[i].psm = psm;
            l2->ch[i].initiator = initiator;
            return &l2->ch[i];
        }
    }
    return NULL;
}

static void send_conf_req(struct bt_l2cap *l2, struct l2cap_chan *c)
{
    uint8_t req[8];
    put_le16(req + 0, c->remote_cid);
    put_le16(req + 2, 0); /* flags */
    req[4] = 0x01;        /* MTU option */
    req[5] = 0x02;
    put_le16(req + 6, L2CAP_OUR_MTU);
    (void)send_sig(l2, SIG_CONF_REQ, alloc_id(l2), req, sizeof(req));
}

static void maybe_open(struct bt_l2cap *l2, struct l2cap_chan *c)
{
    if (c->local_cfg_done && c->remote_cfg_done && !c->open_notified) {
        c->open_notified = 1;
        LOGI(TAG, "L2CAP channel open psm=0x%04x lcid=0x%04x rcid=0x%04x", (unsigned)c->psm,
             (unsigned)c->local_cid, (unsigned)c->remote_cid);
        if (l2->ops.on_open)
            l2->ops.on_open(l2->ops.user, c->local_cid, c->psm, c->initiator);
    }
}

static void handle_sig(struct bt_l2cap *l2, const uint8_t *p, size_t len)
{
    size_t off = 0;
    while (off + 4u <= len) {
        uint8_t code = p[off];
        uint8_t id = p[off + 1];
        uint16_t clen = le16(p + off + 2);
        const uint8_t *d = p + off + 4;
        if (off + 4u + clen > len)
            break;
        off += 4u + clen;

        if (code == SIG_CONN_REQ && clen >= 4) {
            uint16_t psm = le16(d);
            uint16_t scid = le16(d + 2);
            uint8_t rsp[8];
            if (psm != BT_L2CAP_PSM_SDP && psm != BT_L2CAP_PSM_RFCOMM) {
                put_le16(rsp + 0, 0);
                put_le16(rsp + 2, scid);
                put_le16(rsp + 4, 0x0002); /* PSM not supported */
                put_le16(rsp + 6, 0);
                (void)send_sig(l2, SIG_CONN_RSP, id, rsp, sizeof(rsp));
                continue;
            }
            struct l2cap_chan *c = alloc_chan(l2, psm, 0);
            if (!c) {
                put_le16(rsp + 0, 0);
                put_le16(rsp + 2, scid);
                put_le16(rsp + 4, 0x0004); /* no resources */
                put_le16(rsp + 6, 0);
                (void)send_sig(l2, SIG_CONN_RSP, id, rsp, sizeof(rsp));
                continue;
            }
            c->remote_cid = scid;
            put_le16(rsp + 0, c->local_cid);
            put_le16(rsp + 2, scid);
            put_le16(rsp + 4, 0); /* success */
            put_le16(rsp + 6, 0);
            (void)send_sig(l2, SIG_CONN_RSP, id, rsp, sizeof(rsp));
            send_conf_req(l2, c);
        } else if (code == SIG_CONN_RSP && clen >= 8) {
            uint16_t dcid = le16(d);
            uint16_t scid = le16(d + 2);
            uint16_t result = le16(d + 4);
            struct l2cap_chan *c = find_local(l2, scid);
            if (!c)
                continue;
            if (result == 0) {
                c->remote_cid = dcid;
                send_conf_req(l2, c);
            } else if (result == 1) {
                /* Pending: wait for subsequent Conn Rsp. */
                c->remote_cid = dcid;
            } else {
                uint16_t psm = c->psm;
                c->used = 0;
                if (l2->ops.on_close)
                    l2->ops.on_close(l2->ops.user, scid, psm);
            }
        } else if (code == SIG_CONF_REQ && clen >= 4) {
            uint16_t dcid = le16(d);
            uint16_t flags = le16(d + 2);
            struct l2cap_chan *c = find_local(l2, dcid);
            if (!c)
                continue;
            uint8_t rsp[6];
            put_le16(rsp + 0, c->remote_cid);
            put_le16(rsp + 2, 0);
            put_le16(rsp + 4, 0); /* Success */
            (void)send_sig(l2, SIG_CONF_RSP, id, rsp, sizeof(rsp));
            if ((flags & 1u) == 0) {
                c->remote_cfg_done = 1;
                maybe_open(l2, c);
            }
        } else if (code == SIG_CONF_RSP && clen >= 6) {
            uint16_t scid = le16(d);
            uint16_t flags = le16(d + 2);
            uint16_t result = le16(d + 4);
            struct l2cap_chan *c = find_local(l2, scid);
            if (c && result == 0 && (flags & 1u) == 0) {
                c->local_cfg_done = 1;
                maybe_open(l2, c);
            }
        } else if (code == SIG_DISCONN_REQ && clen >= 4) {
            uint16_t dcid = le16(d);
            uint16_t scid = le16(d + 2);
            uint8_t rsp[4];
            put_le16(rsp + 0, dcid);
            put_le16(rsp + 2, scid);
            (void)send_sig(l2, SIG_DISCONN_RSP, id, rsp, sizeof(rsp));
            struct l2cap_chan *c = find_local(l2, dcid);
            if (c) {
                uint16_t psm = c->psm;
                c->used = 0;
                if (l2->ops.on_close)
                    l2->ops.on_close(l2->ops.user, dcid, psm);
            }
        } else if (code == SIG_DISCONN_RSP && clen >= 4) {
            uint16_t scid = le16(d + 2);
            struct l2cap_chan *c = find_local(l2, scid);
            if (c) {
                uint16_t psm = c->psm;
                c->used = 0;
                if (l2->ops.on_close)
                    l2->ops.on_close(l2->ops.user, scid, psm);
            }
        } else if (code == SIG_ECHO_REQ) {
            (void)send_sig(l2, SIG_ECHO_RSP, id, d, clen < 64 ? clen : 64);
        } else if (code == SIG_INFO_REQ && clen >= 2) {
            uint16_t itype = le16(d);
            uint8_t rsp[12];
            put_le16(rsp + 0, itype);
            if (itype == 0x0002u) { /* Extended Features Mask */
                put_le16(rsp + 2, 0);
                rsp[4] = 0;
                rsp[5] = 0;
                rsp[6] = 0;
                rsp[7] = 0;
                (void)send_sig(l2, SIG_INFO_RSP, id, rsp, 8);
            } else if (itype == 0x0003u) { /* Fixed Channels Supported */
                put_le16(rsp + 2, 0);
                memset(rsp + 4, 0, 8);
                rsp[4] = 0x02; /* Signaling CID 0x0001 */
                (void)send_sig(l2, SIG_INFO_RSP, id, rsp, 12);
            } else {
                put_le16(rsp + 2, 0x0001); /* Not supported */
                (void)send_sig(l2, SIG_INFO_RSP, id, rsp, 4);
            }
        }
    }
}

struct bt_l2cap *bt_l2cap_create(const struct bt_l2cap_ops *ops)
{
    struct bt_l2cap *l2;
    if (!ops)
        return NULL;
    l2 = calloc(1, sizeof(*l2));
    if (!l2)
        return NULL;
    l2->ops = *ops;
    l2->next_cid = 0x0040u;
    return l2;
}

void bt_l2cap_destroy(struct bt_l2cap *l2)
{
    free(l2);
}

uint16_t bt_l2cap_connect(struct bt_l2cap *l2, uint16_t psm)
{
    struct l2cap_chan *c;
    uint8_t req[4];
    if (!l2)
        return 0;
    c = alloc_chan(l2, psm, 1);
    if (!c)
        return 0;
    put_le16(req + 0, psm);
    put_le16(req + 2, c->local_cid);
    if (send_sig(l2, SIG_CONN_REQ, alloc_id(l2), req, sizeof(req)) != 0) {
        c->used = 0;
        return 0;
    }
    return c->local_cid;
}

int bt_l2cap_send(struct bt_l2cap *l2, uint16_t local_cid, const uint8_t *data, size_t len)
{
    struct l2cap_chan *c = find_local(l2, local_cid);
    if (!c || !c->remote_cid)
        return -1;
    return send_pdu(l2, c->remote_cid, data, len);
}

void bt_l2cap_disconnect(struct bt_l2cap *l2, uint16_t local_cid)
{
    struct l2cap_chan *c = find_local(l2, local_cid);
    uint8_t req[4];
    if (!c)
        return;
    put_le16(req + 0, c->remote_cid);
    put_le16(req + 2, c->local_cid);
    (void)send_sig(l2, SIG_DISCONN_REQ, alloc_id(l2), req, sizeof(req));
}

void bt_l2cap_input(struct bt_l2cap *l2, const uint8_t *pdu, size_t len)
{
    if (!l2 || !pdu || len < 4)
        return;
    uint16_t plen = le16(pdu);
    uint16_t cid = le16(pdu + 2);
    if ((size_t)plen + 4u > len)
        return;
    if (cid == BT_L2CAP_CID_SIG) {
        handle_sig(l2, pdu + 4, plen);
        return;
    }
    struct l2cap_chan *c = find_local(l2, cid);
    if (c && l2->ops.on_data)
        l2->ops.on_data(l2->ops.user, c->local_cid, c->psm, pdu + 4, plen);
}
