#include "tls_stream.h"

#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <mbedtls/ctr_drbg.h>
#include <mbedtls/entropy.h>
#include <mbedtls/error.h>
#include <mbedtls/net_sockets.h> /* MBEDTLS_ERR_NET_* only; net_sockets.c is not built on the CIC */
#include <mbedtls/pk.h>
#include <mbedtls/ssl.h>
#include <mbedtls/x509_crt.h>

#include "cp_log.h"
#include "usbmux.h"

#define TAG "tls"

struct tls {
    struct cp_stream base;
    struct cp_stream *mux;
    pthread_mutex_t lock;
    volatile int closed;
    int blocking_ms;          /* >0 during the handshake: how long recv may wait */
    mbedtls_ssl_context ssl;
    mbedtls_ssl_config conf;
    mbedtls_x509_crt cert;
    mbedtls_pk_context key;
    mbedtls_entropy_context entropy;
    mbedtls_ctr_drbg_context drbg;
};

static void log_err(const char *what, int rc)
{
    char msg[128];
    mbedtls_strerror(rc, msg, sizeof(msg));
    LOGE(TAG, "%s: -0x%04x %s", what, (unsigned)-rc, msg);
}

static int bio_send(void *ctx, const unsigned char *buf, size_t len)
{
    struct tls *t = ctx;
    if (t->mux->write(t->mux, buf, len) != 0)
        return MBEDTLS_ERR_NET_SEND_FAILED;
    return (int)len;
}

static int bio_recv(void *ctx, unsigned char *buf, size_t len)
{
    struct tls *t = ctx;
    int n = t->mux->read(t->mux, buf, len, t->blocking_ms);
    if (n < 0)
        return MBEDTLS_ERR_NET_CONN_RESET;
    if (n == 0)
        return t->blocking_ms > 0 ? MBEDTLS_ERR_SSL_TIMEOUT : MBEDTLS_ERR_SSL_WANT_READ;
    return n;
}

static int verify_none(void *ctx, mbedtls_x509_crt *crt, int depth, uint32_t *flags)
{
    (void)ctx; (void)crt; (void)depth;
    *flags = 0;
    return 0;
}

static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int tls_read(struct cp_stream *s, uint8_t *buf, size_t len, int timeout_ms)
{
    struct tls *t = (struct tls *)s;
    int64_t until = timeout_ms < 0 ? -1 : now_ms() + timeout_ms;
    for (;;) {
        if (t->closed)
            return -1;
        pthread_mutex_lock(&t->lock);
        int rc = mbedtls_ssl_read(&t->ssl, buf, len);
        pthread_mutex_unlock(&t->lock);
        if (rc > 0)
            return rc;
        if (rc == 0 || rc == MBEDTLS_ERR_SSL_PEER_CLOSE_NOTIFY)
            return -1;
        if (rc != MBEDTLS_ERR_SSL_WANT_READ && rc != MBEDTLS_ERR_SSL_WANT_WRITE) {
            if (!t->closed)
                log_err("read", rc);
            return -1;
        }
        int left = until < 0 ? -1 : (int)(until - now_ms());
        if (until >= 0 && left <= 0)
            return 0;
        usbmux_wait_readable(t->mux, left);
    }
}

static int tls_write(struct cp_stream *s, const uint8_t *buf, size_t len)
{
    struct tls *t = (struct tls *)s;
    while (len) {
        if (t->closed)
            return -1;
        pthread_mutex_lock(&t->lock);
        int rc = mbedtls_ssl_write(&t->ssl, buf, len);
        pthread_mutex_unlock(&t->lock);
        if (rc > 0) {
            buf += rc;
            len -= (size_t)rc;
        } else if (rc != MBEDTLS_ERR_SSL_WANT_READ && rc != MBEDTLS_ERR_SSL_WANT_WRITE) {
            if (!t->closed)
                log_err("write", rc);
            return -1;
        }
    }
    return 0;
}

static void tls_close(struct cp_stream *s)
{
    struct tls *t = (struct tls *)s;
    t->closed = 1;
    t->mux->close(t->mux);   /* wakes a reader waiting in usbmux_wait_readable */
}

void tls_stream_free(struct cp_stream *s)
{
    struct tls *t = (struct tls *)s;
    if (!t)
        return;
    mbedtls_ssl_free(&t->ssl);
    mbedtls_ssl_config_free(&t->conf);
    mbedtls_x509_crt_free(&t->cert);
    mbedtls_pk_free(&t->key);
    mbedtls_ctr_drbg_free(&t->drbg);
    mbedtls_entropy_free(&t->entropy);
    pthread_mutex_destroy(&t->lock);
    free(t);
}

struct cp_stream *tls_stream_start(struct cp_stream *mux, const char *cert_pem, size_t cert_len,
                                   const char *key_pem, size_t key_len, int timeout_ms)
{
    struct tls *t = calloc(1, sizeof(*t));
    int rc;
    if (!t)
        return NULL;
    t->base.read = tls_read;
    t->base.write = tls_write;
    t->base.close = tls_close;
    t->mux = mux;
    pthread_mutex_init(&t->lock, NULL);
    mbedtls_ssl_init(&t->ssl);
    mbedtls_ssl_config_init(&t->conf);
    mbedtls_x509_crt_init(&t->cert);
    mbedtls_pk_init(&t->key);
    mbedtls_entropy_init(&t->entropy);
    mbedtls_ctr_drbg_init(&t->drbg);

    /* PEM parsers want the terminating NUL counted. */
    char *c = malloc(cert_len + 1), *k = malloc(key_len + 1);
    if (!c || !k) {
        free(c);
        free(k);
        tls_stream_free(&t->base);
        return NULL;
    }
    memcpy(c, cert_pem, cert_len);
    c[cert_len] = '\0';
    memcpy(k, key_pem, key_len);
    k[key_len] = '\0';
    if ((rc = mbedtls_ctr_drbg_seed(&t->drbg, mbedtls_entropy_func, &t->entropy,
                                    (const unsigned char *)"cp-tls", 6)) != 0) {
        log_err("random generator", rc);
        goto fail;
    }
    if ((rc = mbedtls_x509_crt_parse(&t->cert, (const unsigned char *)c, cert_len + 1)) != 0) {
        log_err("certificate", rc);
        goto fail;
    }
    if ((rc = mbedtls_pk_parse_key(&t->key, (const unsigned char *)k, key_len + 1, NULL, 0,
                                   mbedtls_ctr_drbg_random, &t->drbg)) != 0) {
        log_err("private key", rc);
        goto fail;
    }
    if ((rc = mbedtls_ssl_config_defaults(&t->conf, MBEDTLS_SSL_IS_CLIENT,
                                          MBEDTLS_SSL_TRANSPORT_STREAM,
                                          MBEDTLS_SSL_PRESET_DEFAULT)) != 0) {
        log_err("config", rc);
        goto fail;
    }
    mbedtls_ssl_conf_max_tls_version(&t->conf, MBEDTLS_SSL_VERSION_TLS1_2);
    mbedtls_ssl_conf_rng(&t->conf, mbedtls_ctr_drbg_random, &t->drbg);
    mbedtls_ssl_conf_authmode(&t->conf, MBEDTLS_SSL_VERIFY_OPTIONAL);
    mbedtls_ssl_conf_verify(&t->conf, verify_none, NULL);
    if ((rc = mbedtls_ssl_conf_own_cert(&t->conf, &t->cert, &t->key)) != 0) {
        log_err("own certificate", rc);
        goto fail;
    }
    if ((rc = mbedtls_ssl_setup(&t->ssl, &t->conf)) != 0) {
        log_err("setup", rc);
        goto fail;
    }
    mbedtls_ssl_set_bio(&t->ssl, t, bio_send, bio_recv, NULL);

    t->blocking_ms = timeout_ms > 0 ? timeout_ms : 10000;
    while ((rc = mbedtls_ssl_handshake(&t->ssl)) != 0) {
        if (rc != MBEDTLS_ERR_SSL_WANT_READ && rc != MBEDTLS_ERR_SSL_WANT_WRITE) {
            log_err("handshake", rc);
            goto fail;
        }
    }
    t->blocking_ms = 0;
    LOGD(TAG, "TLS up: %s, %s", mbedtls_ssl_get_version(&t->ssl),
         mbedtls_ssl_get_ciphersuite(&t->ssl));
    free(c);
    free(k);
    return &t->base;
fail:
    free(c);
    free(k);
    tls_stream_free(&t->base);
    return NULL;
}
