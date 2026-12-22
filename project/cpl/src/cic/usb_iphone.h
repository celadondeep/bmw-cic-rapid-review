/*
 * Wired CarPlay transport: puts a USB-connected iPhone into its CarPlay
 * configuration, opens com.apple.carkit.service (the iAP2 byte stream) with
 * the wired stack in src/wired (usbmux, lockdown, pairing, TLS: no usbmuxd or
 * libimobiledevice), and brings up the phone's NCM network interface, where
 * the AirPlay receiver is reached over IPv6 link-local.
 *
 * Implemented by usb_iphone_qnx.c; the network is lwIP over the NCM pipes
 * (src/net).
 *
 * No system network headers here (sizes are IF_NAMESIZE and
 * INET6_ADDRSTRLEN), so it can sit beside lwIP's, which define the same
 * structures.
 */
#ifndef CIC_USB_IPHONE_H
#define CIC_USB_IPHONE_H

#include "cp_stream.h"

struct usb_iphone {
    struct cp_stream *carkit;          /* the carkit service; closed and freed by usb_iphone_close */
    char udid[64];
    char ifname[16];                   /* the NCM interface (lwIP's, no OS interface) */
    char address[46];                  /* our link-local address on it, without %scope */
    char mac[18];                      /* that interface's MAC, "aa:bb:cc:dd:ee:ff" */
    void *priv;
};

/* Waits up to timeout_ms for an iPhone (udid NULL: the first one on USB;
 * otherwise a different one is only warned about), switches it to CarPlay mode if needed, pairs with it through
 * lockdown (the phone asks the user to trust this accessory the first time),
 * starts the carkit service and readies the NCM interface. Pair records are
 * kept under state_dir. Returns 0, or -1 with the reason logged. */
int usb_iphone_open(const char *udid, const char *state_dir, int timeout_ms,
                    struct usb_iphone *out);

/* Releases everything. Call once nothing reads or writes the carkit stream
 * any more (after iap2_client_stop). */
void usb_iphone_close(struct usb_iphone *u);

#endif
