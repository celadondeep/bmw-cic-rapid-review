#include "iphone_wired.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include <mbedtls/ctr_drbg.h>
#include <mbedtls/entropy.h>

#include "cp_log.h"
#include "lockdown.h"
#include "tls_stream.h"
#include "usbmux.h"

#define TAG "wired"
#define CARKIT_SERVICE "com.apple.carkit.service"
/* CarPlayController writes the carkit stream in pieces of at most this. */
#define WRITE_PIECE 256
/* Connections to lockdown until it answers, the longest wait between two (0.5 s more each time), and how long after
 * the first one a new one is still made (a phone that says nothing takes 5 s a try). */
#define LOCKDOWN_TRIES 8
#define LOCKDOWN_WAIT_MS 2000
#define LOCKDOWN_FOR_MS 25000

struct wired {
    struct usbmux *mux;
    struct lockdown *ld;
    struct cp_stream *service;   /* the usbmux connection to carkit */
    struct cp_stream *tls;       /* over it, when EnableServiceSSL */
    struct cp_stream carkit;     /* what the caller gets */
};

static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void sleep_ms(int ms)
{
    struct timespec ts = {ms / 1000, (long)(ms % 1000) * 1000000};
    nanosleep(&ts, NULL);
}

/* ---------------- carkit stream ---------------- */

static struct cp_stream *inner(struct cp_stream *s)
{
    struct wired *w = (struct wired *)((char *)s - offsetof(struct wired, carkit));
    return w->tls ? w->tls : w->service;
}

static int carkit_read(struct cp_stream *s, uint8_t *buf, size_t len, int timeout_ms)
{
    struct cp_stream *in = inner(s);
    return in->read(in, buf, len, timeout_ms);
}

static int carkit_write(struct cp_stream *s, const uint8_t *buf, size_t len)
{
    struct cp_stream *in = inner(s);
    while (len) {
        size_t n = len > WRITE_PIECE ? WRITE_PIECE : len;
        if (in->write(in, buf, n) != 0)
            return -1;
        buf += n;
        len -= n;
    }
    return 0;
}

static void carkit_close(struct cp_stream *s)
{
    struct cp_stream *in = inner(s);
    in->close(in);
}

/* ---------------- state files ---------------- */

static int read_line(const char *path, char *out, size_t size)
{
    FILE *f = fopen(path, "r");
    if (!f)
        return -1;
    int ok = fgets(out, (int)size, f) != NULL;
    fclose(f);
    out[ok ? strcspn(out, "\r\n") : 0] = '\0';
    return ok && out[0] ? 0 : -1;
}

/* The accessory's SystemBUID: one UUID for every phone, kept across runs. */
static int system_buid(const char *dir, char out[37])
{
    char path[600];
    snprintf(path, sizeof(path), "%s/SystemBUID", dir);
    if (read_line(path, out, 37) == 0)
        return 0;
    mbedtls_entropy_context e;
    mbedtls_ctr_drbg_context d;
    unsigned char r[16];
    mbedtls_entropy_init(&e);
    mbedtls_ctr_drbg_init(&d);
    int rc = mbedtls_ctr_drbg_seed(&d, mbedtls_entropy_func, &e, (const unsigned char *)"buid", 4);
    if (rc == 0)
        rc = mbedtls_ctr_drbg_random(&d, r, sizeof(r));
    mbedtls_ctr_drbg_free(&d);
    mbedtls_entropy_free(&e);
    if (rc != 0) {
        LOGE(TAG, "no random numbers for the SystemBUID (-0x%04x)", (unsigned)-rc);
        return -1;
    }
    r[6] = (unsigned char)((r[6] & 0x0f) | 0x40);
    r[8] = (unsigned char)((r[8] & 0x3f) | 0x80);
    snprintf(out, 37, "%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-%02X%02X%02X%02X%02X%02X",
             r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[13],
             r[14], r[15]);
    FILE *f = fopen(path, "w");
    if (!f || fprintf(f, "%s\n", out) < 0 || fclose(f) != 0) {
        LOGE(TAG, "cannot write %s", path);
        return -1;
    }
    return 0;
}

static void copy_value(struct lockdown *ld, const char *key, char *out, size_t size)
{
    struct pl *v = lockdown_get_value(ld, NULL, key);
    snprintf(out, size, "%s", v && v->type == PL_STRING ? v->str : "");
    pl_free(v);
}

/* ---------------- lockdown ---------------- */

/* Opens lockdown and reads who the phone is. A phone that has just switched to its CarPlay configuration can accept
 * the connection and reset it a second later, before any answer (seen with an iPhone 17 Pro Max): a new connection
 * is tried then, until the phone answers, is gone, or the tries are used up. Returns 0 or -1. */
static int open_lockdown(struct wired *w, const struct iphone_wired_config *cfg, const char *label,
                         struct iphone_wired *out)
{
    int64_t until = now_ms() + LOCKDOWN_FOR_MS;
    for (int tries = 1;; tries++) {
        if ((w->ld = lockdown_open(w->mux, label, 5000))) {
            copy_value(w->ld, "UniqueDeviceID", out->udid, sizeof(out->udid));
            if (out->udid[0]) {
                if (tries > 1)
                    LOGI(TAG, "lockdown answered at try %d", tries);
                return 0;
            }
            LOGE(TAG, "lockdown did not give the phone's UniqueDeviceID");
            lockdown_close(w->ld);
            w->ld = NULL;
        }
        if (!usbmux_alive(w->mux) || (cfg->cancelled && cfg->cancelled(cfg->user)))
            return -1;
        if (tries == LOCKDOWN_TRIES || now_ms() >= until) {
            LOGE(TAG, "lockdown did not answer in %d tries", tries);
            return -1;
        }
        int wait = tries * 500 < LOCKDOWN_WAIT_MS ? tries * 500 : LOCKDOWN_WAIT_MS;
        LOGW(TAG, "lockdown try %d of %d failed: again in %d ms", tries, LOCKDOWN_TRIES, wait);
        sleep_ms(wait);
        if (cfg->cancelled && cfg->cancelled(cfg->user))
            return -1;
    }
}

/* ---------------- pairing ---------------- */

/* Pairs this accessory with the phone, waiting for the user to unlock it and
 * tap "Trust". Each attempt goes over a fresh lockdown connection. */
static int pair(struct wired *w, const struct iphone_wired_config *cfg, struct pair_record *pr,
                const char *path, int64_t deadline)
{
    int told_unlock = 0, told_trust = 0;
    for (;;) {
        const char *err = lockdown_pair(w->ld, pr);
        if (!err) {
            LOGI(TAG, "paired");
            return pair_record_save(pr, path);
        }
        if (strcmp(err, "PairingDialogResponsePending") == 0) {
            if (!told_trust++)
                LOGI(TAG, "tap \"Trust\" on the iPhone to pair with this accessory");
        } else if (strcmp(err, "PasswordProtected") == 0) {
            if (!told_unlock++)
                LOGI(TAG, "unlock the iPhone to pair with this accessory");
        } else if (strcmp(err, "UserDeniedPairing") == 0) {
            LOGE(TAG, "the iPhone's user declined to trust this accessory");
            return -1;
        } else {
            LOGE(TAG, "pairing failed: %s", err);
            return -1;
        }
        if (now_ms() >= deadline || (cfg->cancelled && cfg->cancelled(cfg->user))) {
            LOGE(TAG, "gave up waiting for the iPhone to pair");
            return -1;
        }
        sleep_ms(1000);
        lockdown_close(w->ld);
        if (!(w->ld = lockdown_open(w->mux, cfg->label ? cfg->label : "carplay", 5000)))
            return -1;
    }
}

static void free_wired(struct wired *w)
{
    if (!w)
        return;
    if (w->tls) {
        w->tls->close(w->tls);
        tls_stream_free(w->tls);
    } else if (w->service) {
        w->service->close(w->service);
    }
    lockdown_close(w->ld);
    usbmux_stop(w->mux);
    free(w);
}

int iphone_wired_open(struct cp_usb *usb, const struct iphone_wired_config *cfg, int timeout_ms,
                      struct iphone_wired *out)
{
    int64_t deadline = now_ms() + timeout_ms;
    const char *label = cfg->label ? cfg->label : "carplay";
    char dir[512], path[640], buid[37];
    struct pair_record pr = {NULL};
    struct wired *w = calloc(1, sizeof(*w));
    memset(out, 0, sizeof(*out));
    if (!w)
        return -1;

    snprintf(dir, sizeof(dir), "%s/lockdown", cfg->state_dir);
    mkdir(dir, 0700);
    if (system_buid(dir, buid) != 0)
        goto fail;
    if (!(w->mux = usbmux_start(usb, 5000)) || open_lockdown(w, cfg, label, out) != 0)
        goto fail;
    copy_value(w->ld, "DeviceName", out->name, sizeof(out->name));
    copy_value(w->ld, "ProductVersion", out->ios, sizeof(out->ios));
    LOGI(TAG, "iPhone with iOS %s", out->ios);
    snprintf(path, sizeof(path), "%s/%s.plist", dir, out->udid);

    int repaired = 0;
    for (;;) {
        if (pair_record_load(&pr, path) != 0) {
            struct pl *key = lockdown_get_value(w->ld, NULL, "DevicePublicKey");
            int ok = key && key->type == PL_DATA &&
                     pair_record_generate(&pr, key->data, key->len, buid) == 0;
            pl_free(key);
            if (!ok) {
                LOGE(TAG, "could not make a pair record for the phone");
                goto fail;
            }
            if (pair(w, cfg, &pr, path, deadline) != 0)
                goto fail;
        }
        const char *err = lockdown_start_session(w->ld, &pr);
        if (!err)
            break;
        /* CarPlayController: a record the phone rejects is cleared and
         * pairing starts over, once. */
        if ((strcmp(err, "InvalidHostID") == 0 || strcmp(err, "InvalidPairRecord") == 0) &&
            !repaired++) {
            LOGW(TAG, "the phone rejected the saved pair record (%s): pairing again", err);
            pair_record_free(&pr);
            remove(path);
            lockdown_close(w->ld);
            if (!(w->ld = lockdown_open(w->mux, label, 5000)))
                goto fail;
            continue;
        }
        LOGE(TAG, "StartSession failed: %s", err);
        goto fail;
    }

    uint16_t port;
    int ssl;
    if (lockdown_start_service(w->ld, CARKIT_SERVICE, &port, &ssl) != 0)
        goto fail;
    if (!(w->service = usbmux_connect(w->mux, port, 5000))) {
        LOGE(TAG, "cannot connect to %s on port %u", CARKIT_SERVICE, port);
        goto fail;
    }
    if (ssl) {
        const struct pl *cert = pl_get_data(pr.dict, "RootCertificate");
        const struct pl *key = pl_get_data(pr.dict, "RootPrivateKey");
        if (!(w->tls = tls_stream_start(w->service, (const char *)cert->data, cert->len,
                                        (const char *)key->data, key->len, 10000))) {
            LOGE(TAG, "TLS to %s failed", CARKIT_SERVICE);
            goto fail;
        }
    }
    LOGI(TAG, "%s open (port %u%s)", CARKIT_SERVICE, port, ssl ? ", TLS" : "");
    pair_record_free(&pr);
    w->carkit.read = carkit_read;
    w->carkit.write = carkit_write;
    w->carkit.close = carkit_close;
    out->carkit = &w->carkit;
    out->priv = w;
    return 0;
fail:
    pair_record_free(&pr);
    free_wired(w);
    return -1;
}

void iphone_wired_close(struct iphone_wired *wd)
{
    if (!wd || !wd->priv)
        return;
    free_wired(wd->priv);
    wd->priv = NULL;
    wd->carkit = NULL;
}
