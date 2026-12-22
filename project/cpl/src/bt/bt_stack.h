/*
 * Minimal Classic BR/EDR Bluetooth stack for Wireless CarPlay iAP2 bootstrap:
 *   - Optional RTL8821C patchram (bt_rtl_fw)
 *   - HCI init (local name, CoD, SSP Just Works, CarPlay EIR UUID, scan enable)
 *   - Persistent link keys (<state_dir>/bt_bonds.txt)
 *   - Incoming phone pairing/connection + outgoing auto-page to bonded phones
 *   - L2CAP Basic Mode + SDP server/client + RFCOMM -> struct cp_stream
 */
#ifndef BT_STACK_H
#define BT_STACK_H

#include <stddef.h>
#include <stdint.h>

#include "bt_hci_usb.h"
#include "cp_stream.h"

struct bt_stack;

struct bt_stack_cfg {
    const char *local_name; /* e.g. car_name(), 1..31 ASCII */
    const char *fw_dir;     /* NULL = skip RTL8821C patchram (already loaded / test) */
    const char *state_dir;  /* directory for bt_bonds.txt (NULL = in-memory only) */
    /* Called when an RFCOMM iAP2 channel is ready (outgoing or incoming).
     * `stream` stays valid until bt_stack_stop(); once its link is
     * gone, read and write return -1. */
    void (*on_rfcomm_ready)(void *user, struct cp_stream *stream, const char *peer_mac);
    /* Called if the active RFCOMM/ACL link drops unexpectedly. */
    void (*on_rfcomm_closed)(void *user, const char *peer_mac);
    void *user;
    /* Start with page and inquiry scan off: no phone can find or connect to us before bt_stack_open(). For a start
     * beside the Wi-Fi's: a connected phone looks for the access point at once. */
    int closed;
};

/* Starts the BT stack (loads firmware if fw_dir set, initializes HCI, starts
 * event + ACL reader threads). Does not take ownership of usb (caller closes
 * usb after bt_stack_stop). Returns NULL on failure. */
struct bt_stack *bt_stack_start(struct bt_hci_usb *usb, const struct bt_stack_cfg *cfg);
void bt_stack_stop(struct bt_stack *bt);
/* Lets phones find and connect to us (after a start with cfg.closed). */
void bt_stack_open(struct bt_stack *bt);

/* Local Bluetooth address ("AA:BB:CC:DD:EE:FF") and raw 6 bytes (MSB first). */
const char *bt_stack_mac(const struct bt_stack *bt);
void bt_stack_bd_addr(const struct bt_stack *bt, uint8_t out[6]);

/* Initiates an outgoing ACL + Auth + Encrypt + SDP + RFCOMM connection to the
 * most recently bonded phone (skipping any marked manually disconnected unless
 * force=1). Returns 0 if paging started, -1 if no eligible bonded phone or busy. */
int bt_stack_page_bonded(struct bt_stack *bt, int force);

/* Drops the active RFCOMM/ACL connection (e.g. after AirPlay iAP2 tunnel is up). */
void bt_stack_drop_link(struct bt_stack *bt);

/* Reconnect policy: suppress auto-paging for peer_mac until cleared or reboot. */
void bt_stack_mark_manual_disconnect(struct bt_stack *bt, const char *peer_mac);
void bt_stack_clear_manual_disconnect(struct bt_stack *bt);
int bt_stack_is_manually_disconnected(const struct bt_stack *bt, const char *peer_mac);

/* Number of stored bonded devices. */
int bt_stack_bond_count(const struct bt_stack *bt);

#endif
