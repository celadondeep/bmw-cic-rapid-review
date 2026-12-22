/*
 * The carkit stream of a USB-connected iPhone, without usbmuxd or
 * libimobiledevice: usbmux over the phone's usbmux interface, lockdown
 * (pairing on first use, then a TLS session), StartService
 * com.apple.carkit.service and a connection to it, TLS when asked. What
 * DiPlay's LockdownCarKitClient does.
 *
 * Platform-free: the platform opens the phone in its CarPlay configuration
 * (struct cp_usb) and brings up the NCM network separately.
 */
#ifndef IPHONE_WIRED_H
#define IPHONE_WIRED_H

#include "cp_stream.h"
#include "cp_usb.h"

struct iphone_wired_config {
    /* Pair records go to <state_dir>/lockdown/<UDID>.plist, the accessory's
     * SystemBUID to <state_dir>/lockdown/SystemBUID. Must exist. */
    const char *state_dir;
    const char *label;        /* lockdown Label, default "carplay" */
    /* Polled while waiting for the user to unlock or trust; non-zero stops. */
    int (*cancelled)(void *user);
    void *user;
};

struct iphone_wired {
    struct cp_stream *carkit;  /* the iAP2 byte stream */
    char udid[64];
    char name[64];             /* DeviceName */
    char ios[16];              /* ProductVersion */
    void *priv;
};

/* Runs everything up to an open carkit stream. Waits up to timeout_ms, most
 * of it for the user to tap "Trust" the first time. Returns 0, or -1 with
 * the reason logged. Does not own usb. */
int iphone_wired_open(struct cp_usb *usb, const struct iphone_wired_config *config, int timeout_ms,
                      struct iphone_wired *out);
/* Closes the carkit stream, the lockdown session and usbmux. Call once
 * nothing reads or writes the stream (after iap2_client_stop). */
void iphone_wired_close(struct iphone_wired *w);

#endif
