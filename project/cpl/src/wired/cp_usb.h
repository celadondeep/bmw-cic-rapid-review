/*
 * The seam between the wired CarPlay stack (usbmux, lockdown, carkit) and a
 * platform's USB host API: an iPhone already in its CarPlay configuration,
 * with the usbmux interface (class FF/FE/02) claimed. Opening it (finding
 * the phone, the CarPlay mode switch, choosing the configuration) is
 * cic/usb_qnx.c's job.
 */
#ifndef CP_USB_H
#define CP_USB_H

#include <stddef.h>
#include <stdint.h>

/* Apple's vendor requests on the default pipe (bmRequestType 0xC0). */
#define CP_USB_APPLE_VENDOR 0x05ac
#define CP_USB_GET_MODE 0x45     /* 4 bytes back, e.g. 3:3:3:0 normal, 6:3:3:0 CarPlay-capable */
#define CP_USB_SET_MODE 0x52     /* wIndex = mode; the phone re-enumerates */
#define CP_USB_MODE_CARPLAY 4    /* DiPlay's CARPLAY_CONFIGURATION_INDEX */

struct cp_usb {
    /* Bulk OUT on the usbmux interface: all len bytes in one transfer, then a
     * zero-length packet if len is a multiple of the endpoint's packet size.
     * Returns 0 or -1. Called from several threads; the caller serialises. */
    int (*write)(struct cp_usb *u, const uint8_t *buf, size_t len);
    /* Bulk IN: one transfer of up to cap bytes. Returns the byte count, 0 on
     * timeout, -1 when the phone is gone. One reader thread only. */
    int (*read)(struct cp_usb *u, uint8_t *buf, size_t cap, int timeout_ms);
    /* Releases the interface and the device. No thread may use it any more. */
    void (*free)(struct cp_usb *u);
    /* The phone's USB serial number (its UDID without the dash on newer
     * models), for logs; may be empty. */
    char serial[64];
};

/*
 * The phone's CDC NCM function in the same configuration, for a user-space
 * network (src/net): the platform has claimed its communication (control)
 * interface and its data interface, and selected the data interface's
 * alternate setting 1 (the one with the bulk endpoints). Used where there is
 * no kernel NCM driver (the CIC) and, on Linux, to test that same path.
 */
struct cp_usb_ncm {
    /* A class request to the communication interface (wIndex is filled in
     * by the platform), e.g. GET_NTB_PARAMETERS 0xA1/0x80, SET_NTB_INPUT_SIZE
     * 0x21/0x86. bmRequestType bit 7 gives the direction. Returns the bytes
     * transferred or -1. */
    int (*control)(struct cp_usb_ncm *n, uint8_t request_type, uint8_t request, uint16_t value,
                   uint8_t *data, uint16_t len, int timeout_ms);
    /* Bulk OUT on the data interface: one NTB in one transfer, then a
     * zero-length packet if len is a multiple of the packet size. 0 or -1.
     * One writer at a time (the caller serialises). */
    int (*write)(struct cp_usb_ncm *n, const uint8_t *buf, size_t len);
    /* Bulk IN on the data interface: one transfer (one NTB, or several back
     * to back) of up to cap bytes (rounded up to whole packets), read in
     * place: *data points at it in the platform's own buffer and stays valid
     * until the next call. Bytes, 0 on timeout, -1 when gone. One reader
     * thread only, always the same cap. The platform may start the next
     * transfer before it returns (the CIC: into a second buffer). */
    int (*read)(struct cp_usb_ncm *n, size_t cap, const uint8_t **data, int timeout_ms);
    /* Starts the data flow: selects the data interface's alternate setting
     * with the bulk endpoints. The platform leaves the data interface in
     * alternate setting 0 (the NCM function's reset state) until this, so the
     * setup class requests (SET_NTB_INPUT_SIZE: NCM 1.0 wants alternate 0)
     * come first, as Linux's cdc_ncm does them. Called once, before the first
     * read or write. 0 or -1. NULL: the data flows already. */
    int (*start)(struct cp_usb_ncm *n);
    /* Releases both interfaces. Called before the cp_usb is freed. */
    void (*free)(struct cp_usb_ncm *n);
    /* From the CDC Ethernet Networking functional descriptor: the phone's
     * MAC (iMACAddress string, parsed) and wMaxSegmentSize. */
    uint8_t phone_mac[6];
    /* How read() reads the received bytes, for the timing line (the CIC: "cached view" or "UNCACHED ..."); set by
     * the platform at the first read, NULL if it does not say. */
    const char *in_mode;
    uint16_t max_segment;
};

#endif
