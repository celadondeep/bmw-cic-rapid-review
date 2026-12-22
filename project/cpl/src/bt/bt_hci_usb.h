/*
 * Abstract USB Bluetooth HCI transport (Interface 0: EP0 Class OUT commands,
 * Interrupt IN events, Bulk IN/OUT ACL). Implemented by QNX libusbdi
 * (src/cic/usb_rtl8821cu_qnx.c), and on a Linux host by libusb-1.0 or
 * unit-test fakes.
 */
#ifndef BT_HCI_USB_H
#define BT_HCI_USB_H

#include <stddef.h>
#include <stdint.h>

struct bt_hci_usb {
    /* Sends raw HCI command (LE16 opcode + u8 plen + params; no H4 0x01 byte)
     * over EP0 Class OUT (bmRequestType=0x20, bRequest=0, wValue=0, wIndex=0).
     * Returns 0 or -1. */
    int (*send_cmd)(struct bt_hci_usb *u, const uint8_t *cmd, size_t len);
    /* Receives one HCI event packet from Interrupt IN.
     * Returns >0 byte count, 0 on timeout, -1 on fatal error / unplugged. */
    int (*recv_evt)(struct bt_hci_usb *u, uint8_t *buf, size_t cap, int timeout_ms);
    /* Sends one HCI ACL packet (4-byte ACL header + payload) over Bulk OUT.
     * Returns 0 or -1. */
    int (*send_acl)(struct bt_hci_usb *u, const uint8_t *acl, size_t len);
    /* Receives one HCI ACL packet from Bulk IN.
     * Returns >0 byte count, 0 on timeout, -1 on fatal error / unplugged. */
    int (*recv_acl)(struct bt_hci_usb *u, uint8_t *buf, size_t cap, int timeout_ms);
    /* Releases transport resources. */
    void (*close)(struct bt_hci_usb *u);
};

#endif
