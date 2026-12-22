/* Wired transport on the CIC (implements usb_iphone.h):
 *
 *   1. cic/usb_qnx.c: find the iPhone on io-usb, switch it to its CarPlay
 *      configuration (vendor request 0x52, index 4), attach its usbmux
 *      interface (struct cp_usb) and its CDC NCM function (struct cp_usb_ncm).
 *   2. wired/iphone_wired.c: usbmux, lockdown (pairing on first use, records
 *      under state_dir), com.apple.carkit.service, TLS: the carkit stream.
 *   3. net/cp_net: a user-space IPv6 link over the NCM pipes (QNX 6.3 for SH
 *      has neither an NCM driver nor IPv6), our link-local address and MAC.
 *
 * On a host this file builds too; usb_qnx.c's stubs
 * make the open fail there with a log line. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cp_log.h"
#include "net/cp_net.h"
#include "usb_iphone.h"
#include "usb_qnx.h"
#include "wired/iphone_wired.h"

#define TAG "usb-iphone"
#define LOCKDOWN_LABEL "bmw-cic"
#define IFNAME "ncm-user"   /* no OS interface: the lwIP one inside libcicplay */
#define PAIRING_BUDGET_MS 180000   /* lockdown, pairing (keys + "Trust"), carkit */

struct wired_link {
    struct cp_usb *usb;
    struct cp_usb_ncm *ncm;
    struct iphone_wired phone;
    struct cp_net *net;
};

/* cicplay.c: non-zero once Disconnect asked the session to stop. Lets
 * Disconnect cut short the USB wait and the wait for "Trust". */
int cicplay_stopping(void);

static int cancelled_cb(void *user)
{
    (void)user;
    return cicplay_stopping();
}

static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

int usb_iphone_open(const char *udid, const char *state_dir, int timeout_ms, struct usb_iphone *out)
{
    struct wired_link *l;
    struct iphone_wired_config wc;
    int64_t deadline, left;
    const char *mac;

    memset(out, 0, sizeof(*out));
    deadline = now_ms() + timeout_ms;
    if (!(l = calloc(1, sizeof(*l))))
        return -1;
    if (!(l->usb = cp_usb_qnx_open(deadline, cicplay_stopping, &l->ncm))) {
        free(l);
        return -1;
    }
    if (!l->ncm) {
        LOGE(TAG, "the iPhone's NCM function is not available: no network for AirPlay");
        goto fail_usb;
    }

    memset(&wc, 0, sizeof(wc));
    wc.state_dir = state_dir;
    wc.label = LOCKDOWN_LABEL;
    wc.cancelled = cancelled_cb;
    /* The phone is here: pairing gets its own budget. The first time it makes
     * two RSA-2048 keys on the SH4 and waits for the user to tap "Trust",
     * which does not fit in what is left of timeout_ms. Disconnect still
     * cancels it (cancelled_cb). */
    left = deadline - now_ms();
    if (left < PAIRING_BUDGET_MS)
        left = PAIRING_BUDGET_MS;
    if (iphone_wired_open(l->usb, &wc, (int)left, &l->phone) != 0)
        goto fail_usb;
    snprintf(out->udid, sizeof(out->udid), "%s", l->phone.udid);
    if (udid && udid[0] && strcmp(udid, out->udid) != 0)
        LOGW(TAG, "asked for another iPhone, using the first on USB");

    if (!(l->net = cp_net_start(l->ncm, out->address, sizeof(out->address)))) {
        iphone_wired_close(&l->phone);
        goto fail_usb;
    }
    mac = cp_net_mac(l->net);
    snprintf(out->mac, sizeof(out->mac), "%s", mac ? mac : "");
    snprintf(out->ifname, sizeof(out->ifname), "%s", IFNAME);
    out->carkit = l->phone.carkit;
    out->priv = l;
    LOGI(TAG, "iPhone (iOS %s): carkit open, link %s", l->phone.ios, out->ifname);
    return 0;

fail_usb:
    if (l->ncm)
        l->ncm->free(l->ncm);
    l->usb->free(l->usb);
    free(l);
    memset(out, 0, sizeof(*out));
    return -1;
}

void usb_iphone_close(struct usb_iphone *u)
{
    struct wired_link *l;
    if (!u || !u->priv)
        return;
    l = u->priv;
    iphone_wired_close(&l->phone);
    cp_net_stop(l->net);
    l->ncm->free(l->ncm);
    l->usb->free(l->usb);
    free(l);
    memset(u, 0, sizeof(*u));
}
