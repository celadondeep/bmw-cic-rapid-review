/*
 * Abstract USB transport for the Realtek RTL8821CU WLAN interface
 * (interface class 0xFF/0xFF/0xFF).
 *
 * Implemented by QNX libusbdi (src/cic/usb_rtl8821cu_qnx.c), and on a Linux host
 * by libusb-1.0 or unit-test fakes.
 */
#ifndef RTL_USB_H
#define RTL_USB_H

#include <stddef.h>
#include <stdint.h>

#define RTL_USB_MAX_OUT_EPS 4
#define RTL_USB_MAX_BULK_SZ 16384u /* CIC devu-ehci.so single-qTD limit */

struct rtl_usb {
    /* Number of Bulk OUT endpoints exposed by the WLAN interface (2, 3, or 4). */
    int num_out_eps;

    /* EP0 vendor control register read/write (bRequest=0x05, wValue=addr,
     * wIndex=0, len=1/2/4, little-endian). Returns 0 or -1. */
    int (*reg_read)(struct rtl_usb *u, uint16_t addr, uint8_t len, uint32_t *val);
    int (*reg_write)(struct rtl_usb *u, uint16_t addr, uint8_t len, uint32_t val);

    /* Bulk OUT transfer on out_ep index (0..num_out_eps-1).
     * Implementation sends ZLP if len is a non-zero multiple of 512.
     * len MUST be <= RTL_USB_MAX_BULK_SZ. Returns 0 or -1. */
    int (*bulk_out)(struct rtl_usb *u, int ep_idx, const uint8_t *data, size_t len);

    /* Bulk IN transfer (up to cap <= RTL_USB_MAX_BULK_SZ bytes).
     * Returns >0 byte count, 0 on timeout, -1 on fatal error / unplugged. */
    int (*bulk_in)(struct rtl_usb *u, uint8_t *buf, size_t cap, int timeout_ms);

    void (*close)(struct rtl_usb *u);
};

#endif
