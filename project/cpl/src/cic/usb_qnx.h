/* struct cp_usb and struct cp_usb_ncm on the CIC (QNX 6.3.2 io-usb, libusbdi).
 * Compiles to stubs off QNX, so libcicplay builds on a host. */
#ifndef CIC_USB_QNX_H
#define CIC_USB_QNX_H

#include <stdint.h>

#include "wired/cp_usb.h"

/* Waits until deadline_ms (CLOCK_MONOTONIC milliseconds) for an iPhone,
 * switches it to its CarPlay configuration (vendor request 0x52, index 4,
 * then waits for it to come back), attaches the usbmux interface and, when
 * ncm is not NULL, the CDC NCM communication + data interfaces (data
 * alternate setting 1). cancelled may be NULL. Returns NULL (logged) on
 * failure; *ncm is then NULL too. */
struct cp_usb *cp_usb_qnx_open(int64_t deadline_ms, int (*cancelled)(void), struct cp_usb_ncm **ncm);

/* Watches for an iPhone (05ac:12a8 / 12ac) being attached (any configuration). arrived is
 * called on a libusbdi thread, at most once per attach, and must return at
 * once. Returns 0, or -1 if io-usb cannot be reached. */
int cp_usb_qnx_watch_start(void (*arrived)(void *user), void *user);
void cp_usb_qnx_watch_stop(void);
/* 1 if an iPhone (the same ids) is attached now. */
int cp_usb_qnx_apple_present(void);

/* 1 if the last session ended because USB hung (no transfer completes, no removal reported) and the phone has not
 * been seen to leave since. cp_usb_qnx_open() then restarts io-usb first, once per open; it does so too when it
 * finds the link dead itself (see usb_recover_qnx.h). */
int cp_usb_qnx_dead(void);
/* Called around such a restart, on the opening thread: 0 = io-usb is gone (close other connections to it now),
 * 1 = the new one is up. */
void cp_usb_qnx_on_restart(void (*hook)(int up));

#endif
