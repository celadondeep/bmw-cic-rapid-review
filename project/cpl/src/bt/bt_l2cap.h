/*
 * Minimal L2CAP Basic Mode layer for BR/EDR (CID 0x0001 signaling, PSM 0x0001
 * SDP, PSM 0x0003 RFCOMM).
 */
#ifndef BT_L2CAP_H
#define BT_L2CAP_H

#include <stddef.h>
#include <stdint.h>

#define BT_L2CAP_CID_SIG 0x0001u
#define BT_L2CAP_PSM_SDP 0x0001u
#define BT_L2CAP_PSM_RFCOMM 0x0003u

struct bt_l2cap;

struct bt_l2cap_ops {
    /* Sends one complete L2CAP PDU (4-byte L2CAP header + payload) over ACL. */
    int (*acl_tx)(void *user, const uint8_t *l2cap_pdu, size_t len);
    /* Channel opened and configured (local_cid, psm, initiator). */
    void (*on_open)(void *user, uint16_t local_cid, uint16_t psm, int initiator);
    /* Data received on an open dynamic channel. */
    void (*on_data)(void *user, uint16_t local_cid, uint16_t psm, const uint8_t *data, size_t len);
    /* Channel closed. */
    void (*on_close)(void *user, uint16_t local_cid, uint16_t psm);
    void *user;
};

struct bt_l2cap *bt_l2cap_create(const struct bt_l2cap_ops *ops);
void bt_l2cap_destroy(struct bt_l2cap *l2);

/* Opens an outgoing L2CAP channel for psm (e.g. SDP or RFCOMM). Returns local_cid or 0. */
uint16_t bt_l2cap_connect(struct bt_l2cap *l2, uint16_t psm);
/* Sends payload on an open dynamic channel. Returns 0 or -1. */
int bt_l2cap_send(struct bt_l2cap *l2, uint16_t local_cid, const uint8_t *data, size_t len);
/* Closes a dynamic channel. */
void bt_l2cap_disconnect(struct bt_l2cap *l2, uint16_t local_cid);
/* Feeds one reassembled L2CAP PDU (starting with 4-byte L2CAP header) from ACL RX. */
void bt_l2cap_input(struct bt_l2cap *l2, const uint8_t *pdu, size_t len);

#endif
