/*
 * iAP2 inside AirPlay (stream type 130), following DiPlay's IapTunnel and
 * AirPlayIapTunnelStream. The two directions use different paths:
 *
 *   phone -> accessory: a TCP connection to the data port from SETUP, carrying
 *     [u16 LE length][ciphertext][16-byte tag] frames (ChaCha20-Poly1305,
 *     nonce = frame counter, AAD = the length bytes). The plaintext is a
 *     sequence of packages: a 32-byte header with the total length (u32 BE) at
 *     offset 0 and a four-character type at offset 16, then the body. Type
 *     'comm' bodies are iAP2 bytes.
 *
 *   accessory -> phone: an "iAPSendMessage" command on the event connection.
 *
 * The cp_stream handed to the iAP2 code can outlive the session, so the object
 * is reference counted between the session and that owner.
 */
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "ap_internal.h"

#define TAG "ap-iap"

#define PACKAGE_HEADER_LEN 32
#define MAX_PACKAGE (4 * 1024 * 1024)
#define MSG_TYPE_COMM 0x636F6D6Du /* 'comm' */
#define MAX_PENDING_BYTES (1024 * 1024)
#define PEER_CONNECT_TIMEOUT_MS 15000
#define EVENT_READY_TIMEOUT_MS 10000
#define EVENT_READY_POLL_MS 25

struct ap_iap {
    struct cp_stream stream; /* must stay first: the owner holds a pointer to it */
    pthread_mutex_t lock;
    pthread_cond_t cond;
    int refs;
    struct ap_session *session; /* NULL once the session has let go */
    bool closed;
    bool peer_connected;
    bool handed_out;
    struct ap_buf pending;

    int listen_fd;
    pthread_t thread;
    atomic_bool stop;
    struct ap_cipher cipher;
};

static void deadline_after(struct timespec *ts, int ms)
{
    clock_gettime(CLOCK_REALTIME, ts);
    ts->tv_sec += ms / 1000;
    ts->tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec++;
        ts->tv_nsec -= 1000000000L;
    }
}

static void unref_locked(struct ap_iap *iap)
{
    bool last = --iap->refs == 0;
    pthread_mutex_unlock(&iap->lock);
    if (last) {
        pthread_mutex_destroy(&iap->lock);
        pthread_cond_destroy(&iap->cond);
        ap_buf_free(&iap->pending);
        free(iap);
    }
}

/* ---- cp_stream side ---- */

static int stream_read(struct cp_stream *stream, uint8_t *buf, size_t len, int timeout_ms)
{
    struct ap_iap *iap = (struct ap_iap *)stream;
    struct timespec deadline;
    int n = 0;
    if (timeout_ms >= 0)
        deadline_after(&deadline, timeout_ms);
    pthread_mutex_lock(&iap->lock);
    while (iap->pending.len == 0 && !iap->closed) {
        if (timeout_ms < 0)
            pthread_cond_wait(&iap->cond, &iap->lock);
        else if (pthread_cond_timedwait(&iap->cond, &iap->lock, &deadline) == ETIMEDOUT)
            break;
    }
    if (iap->pending.len > 0) {
        n = (int)(iap->pending.len < len ? iap->pending.len : len);
        memcpy(buf, iap->pending.data, (size_t)n);
        ap_buf_consume(&iap->pending, (size_t)n);
    } else if (iap->closed) {
        n = -1;
    }
    pthread_mutex_unlock(&iap->lock);
    return n;
}

static int stream_write(struct cp_stream *stream, const uint8_t *buf, size_t len)
{
    struct ap_iap *iap = (struct ap_iap *)stream;
    struct timespec deadline;
    int rc = -1;

    /* The phone accepts iAP2 from us only once its half of the tunnel is
     * connected, which happens shortly after the SETUP response. */
    deadline_after(&deadline, PEER_CONNECT_TIMEOUT_MS);
    pthread_mutex_lock(&iap->lock);
    while (!iap->peer_connected && !iap->closed)
        if (pthread_cond_timedwait(&iap->cond, &iap->lock, &deadline) == ETIMEDOUT)
            break;
    if (!iap->peer_connected && !iap->closed)
        LOGW(TAG, "iAP tunnel peer did not connect within %d ms", PEER_CONNECT_TIMEOUT_MS);

    for (int waited = 0; iap->peer_connected && !iap->closed && iap->session; ) {
        struct ap_pl *command = ap_pl_dict(), *params = ap_pl_dict();
        ap_pl_set(params, "data", ap_pl_data(buf, len));
        ap_pl_set(command, "type", ap_pl_str("iAPSendMessage"));
        ap_pl_set(command, "params", params);
        rc = ap_session_command(iap->session, command);
        if (rc != -2)
            break;
        /* Event connection not accepted yet: poll, without holding the lock so
         * the session can still shut the tunnel down. */
        rc = -1;
        if (waited >= EVENT_READY_TIMEOUT_MS) {
            LOGW(TAG, "event channel not ready within %d ms; iAP message dropped",
                 EVENT_READY_TIMEOUT_MS);
            break;
        }
        pthread_mutex_unlock(&iap->lock);
        struct timespec nap = {0, EVENT_READY_POLL_MS * 1000000L};
        nanosleep(&nap, NULL);
        waited += EVENT_READY_POLL_MS;
        pthread_mutex_lock(&iap->lock);
    }
    pthread_mutex_unlock(&iap->lock);
    if (rc == 0)
        LOGT(TAG, "iAP tunnel tx %zu bytes", len);
    return rc == 0 ? 0 : -1;
}

static void stream_close(struct cp_stream *stream)
{
    struct ap_iap *iap = (struct ap_iap *)stream;
    pthread_mutex_lock(&iap->lock);
    iap->closed = true;
    atomic_store(&iap->stop, true);
    pthread_cond_broadcast(&iap->cond);
    unref_locked(iap);
}

/* ---- tunnel side ---- */

static void offer(struct ap_iap *iap, const uint8_t *data, size_t len)
{
    pthread_mutex_lock(&iap->lock);
    if (!iap->handed_out) {
        LOGW(TAG, "iAP tunnel: %zu bytes from the phone dropped, no iap_tunnel callback", len);
    } else if (!iap->closed) {
        if (iap->pending.len + len > MAX_PENDING_BYTES) {
            LOGE(TAG, "iAP tunnel pending-data limit exceeded; closing");
            iap->closed = true;
        } else if (ap_buf_append(&iap->pending, data, len) != 0) {
            iap->closed = true;
        }
        pthread_cond_broadcast(&iap->cond);
    }
    pthread_mutex_unlock(&iap->lock);
}

/* Consumes whole packages from the front of plain. */
static void parse_packages(struct ap_iap *iap, struct ap_buf *plain)
{
    size_t pos = 0;
    while (plain->len - pos >= PACKAGE_HEADER_LEN) {
        const uint8_t *p = plain->data + pos;
        size_t total = ((size_t)p[0] << 24) | ((size_t)p[1] << 16) | ((size_t)p[2] << 8) | p[3];
        uint32_t type = ((uint32_t)p[16] << 24) | ((uint32_t)p[17] << 16) |
                        ((uint32_t)p[18] << 8) | p[19];
        if (total < PACKAGE_HEADER_LEN || total > MAX_PACKAGE) {
            LOGW(TAG, "iAP tunnel: implausible package length %zu; waiting for more data", total);
            cp_log_hex(CP_LOG_WARN, TAG, "package header", p, PACKAGE_HEADER_LEN,
                       PACKAGE_HEADER_LEN);
            break;
        }
        if (plain->len - pos < total)
            break;
        if (type == MSG_TYPE_COMM) {
            LOGD(TAG, "iAP tunnel package type=comm body=%zu", total - PACKAGE_HEADER_LEN);
            offer(iap, p + PACKAGE_HEADER_LEN, total - PACKAGE_HEADER_LEN);
        } else {
            LOGW(TAG, "iAP tunnel package of unhandled type '%c%c%c%c' body=%zu skipped", p[16],
                 p[17], p[18], p[19], total - PACKAGE_HEADER_LEN);
            cp_log_hex(CP_LOG_WARN, TAG, "package", p, total, 96);
        }
        pos += total;
    }
    ap_buf_consume(plain, pos);
}

/* Returns false if the tunnel must be abandoned. */
static bool serve(struct ap_iap *iap, int fd)
{
    struct ap_buf sealed = {0}, plain = {0};
    uint8_t chunk[16384];
    bool ok = true, first = true;
    while (!atomic_load(&iap->stop)) {
        int n = ap_net_recv(fd, chunk, sizeof(chunk), AP_POLL_MS);
        if (n == AP_NET_CLOSED) {
            LOGI(TAG, "iAP tunnel peer EOF");
            break;
        }
        if (n == AP_NET_TIMEOUT)
            continue;
        if (first) {
            LOGI(TAG, "iAP tunnel received data");
            first = false;
        }
        if (ap_buf_append(&sealed, chunk, (size_t)n) != 0 ||
            ap_cipher_decrypt(&iap->cipher, &sealed, &plain) != 0) {
            LOGE(TAG, "iAP tunnel frame failed to decrypt (%zu bytes buffered)", sealed.len);
            ok = false;
            break;
        }
        parse_packages(iap, &plain);
    }
    ap_buf_free(&sealed);
    ap_buf_free(&plain);
    return ok;
}

static void *tunnel_main(void *arg)
{
    struct ap_iap *iap = arg;
    /* The phone may reconnect; each connection restarts the frame counter. */
    while (!atomic_load(&iap->stop)) {
        struct ap_addr peer;
        int fd = ap_net_accept(iap->listen_fd, AP_POLL_MS, &peer);
        if (fd == AP_NET_ACCEPT_TIMEOUT)
            continue;
        if (fd < 0)
            break;
        LOGI(TAG, "iAP tunnel connected");
        iap->cipher.read_counter = 0;
        pthread_mutex_lock(&iap->lock);
        iap->peer_connected = true;
        pthread_cond_broadcast(&iap->cond);
        pthread_mutex_unlock(&iap->lock);
        bool ok = serve(iap, fd);
        ap_net_close(fd);
        if (!ok) {
            pthread_mutex_lock(&iap->lock);
            struct ap_session *s = iap->session;
            iap->closed = true;
            pthread_cond_broadcast(&iap->cond);
            if (s)
                ap_session_kill(s, "iAP tunnel failed");
            pthread_mutex_unlock(&iap->lock);
            break;
        }
    }
    return NULL;
}

struct ap_iap *ap_iap_open(struct ap_session *s, const uint8_t key[32], int *port)
{
    struct ap_iap *iap = calloc(1, sizeof(*iap));
    if (!iap)
        return NULL;
    iap->stream.read = stream_read;
    iap->stream.write = stream_write;
    iap->stream.close = stream_close;
    iap->session = s;
    iap->refs = 1;
    /* Only the read key is used: we never send on this connection. */
    ap_cipher_init(&iap->cipher, key, key);
    pthread_mutex_init(&iap->lock, NULL);
    pthread_cond_init(&iap->cond, NULL);
    iap->listen_fd = ap_net_tcp_listen(s->server->cfg.listen_address, 0, port);
    if (iap->listen_fd < 0 || pthread_create(&iap->thread, NULL, tunnel_main, iap) != 0) {
        ap_net_close(iap->listen_fd);
        pthread_mutex_destroy(&iap->lock);
        pthread_cond_destroy(&iap->cond);
        free(iap);
        return NULL;
    }
    return iap;
}

struct cp_stream *ap_iap_stream(struct ap_iap *iap)
{
    pthread_mutex_lock(&iap->lock);
    iap->refs++;
    iap->handed_out = true;
    pthread_mutex_unlock(&iap->lock);
    return &iap->stream;
}

void ap_iap_close(struct ap_iap *iap)
{
    if (!iap)
        return;
    atomic_store(&iap->stop, true);
    pthread_join(iap->thread, NULL);
    ap_net_close(iap->listen_fd);
    pthread_mutex_lock(&iap->lock);
    iap->session = NULL;
    iap->closed = true;
    pthread_cond_broadcast(&iap->cond);
    unref_locked(iap);
}
