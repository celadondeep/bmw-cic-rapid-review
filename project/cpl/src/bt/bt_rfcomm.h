/*
 * Minimal ETSI TS 07.10 / Bluetooth RFCOMM multiplexer with credit-based flow
 * control, exposing a single data channel as struct cp_stream for iAP2.
 *
 * Supports both initiator (accessory opens RFCOMM to iPhone's iAP2 channel)
 * and responder (iPhone opens RFCOMM to accessory's channel 19).
 */
#ifndef BT_RFCOMM_H
#define BT_RFCOMM_H

#include <stddef.h>
#include <stdint.h>

#include "cp_stream.h"

struct bt_rfcomm;

typedef int (*bt_rfcomm_l2cap_tx_fn)(void *user, const uint8_t *frame, size_t len);
typedef void (*bt_rfcomm_ready_fn)(void *user, struct cp_stream *stream);
typedef void (*bt_rfcomm_closed_fn)(void *user);

struct bt_rfcomm_ops {
    bt_rfcomm_l2cap_tx_fn tx;
    bt_rfcomm_ready_fn on_ready;
    bt_rfcomm_closed_fn on_closed;
    void *user;
};

/* Creates an RFCOMM session over an open L2CAP PSM 0x0003 channel.
 * initiator=1: accessory opened L2CAP (will connect to remote_channel).
 * initiator=0: phone opened L2CAP (will accept any incoming DLCI). */
struct bt_rfcomm *bt_rfcomm_create(int initiator, const struct bt_rfcomm_ops *ops);
void bt_rfcomm_destroy(struct bt_rfcomm *rf);

/* Initiator: opens multiplexer (DLCI 0) and then data channel (1..30). */
int bt_rfcomm_connect(struct bt_rfcomm *rf, uint8_t remote_channel);

/* Feeds one incoming L2CAP payload on PSM 0x0003 into RFCOMM. */
void bt_rfcomm_input(struct bt_rfcomm *rf, const uint8_t *data, size_t len);

/* Notifies RFCOMM that the underlying L2CAP/ACL link dropped (unblocks stream). */
void bt_rfcomm_link_down(struct bt_rfcomm *rf);

/* Returns the connected cp_stream (valid until bt_rfcomm_destroy). */
struct cp_stream *bt_rfcomm_stream(struct bt_rfcomm *rf);

/* ETSI TS 07.10 CRC-8 FCS, exposed for unit tests. */
uint8_t bt_rfcomm_fcs(const uint8_t *data, size_t len);

#endif
