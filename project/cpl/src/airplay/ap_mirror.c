/*
 * AirPlay screen mirroring receiver (ap_mirror.h). The handshake follows UxPlay's lib/raop_handlers.h, pairing.c,
 * raop_rtp_mirror.c and mirror_buffer.c (read, not copied); FairPlay is ap_fairplay.c.
 *
 *   GET /info                 receiver description (or, asked with a "txtAirPlay" qualifier, the TXT record)
 *   POST /pair-setup          32 bytes in, our Ed25519 public key out
 *   POST /pair-verify         X25519 + Ed25519, AES-CTR sealed signatures (ap_mirror_verify_step1/2)
 *   POST /fp-setup            FairPlay v3, two messages
 *   SETUP (ekey, eiv)         the AES key; our NTP port
 *   SETUP streams [110, 96]   the mirroring stream (TCP) and its sound (UDP, AAC-ELD; raop_rtp.c, raop_buffer.c)
 *   GET_PARAMETER volume, SET_PARAMETER, RECORD, FLUSH, OPTIONS, POST /feedback, POST /audioMode: answered
 *   TEARDOWN                  streams listed, or the whole connection
 */
#include "ap_mirror.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ap_fairplay.h"
#include "ap_internal.h"

#define TAG "ap-mirror"
#define IDENTITY_FILE "mirror-identity"
#define MAX_CONNS 4
#define HEADER_LEN 128
#define MAX_BODY (8 * 1024 * 1024)
#define READ_CHUNK 4096
#define STREAM_VIDEO 110
#define STREAM_AUDIO 96
#define PKT_VIDEO 0
#define PKT_CODEC 1

/* ---------------- AES-128-CTR ---------------- */

static void ctr_add(uint8_t counter[16], uint64_t n)
{
    for (int i = 15; i >= 0 && n; i--) {
        uint64_t sum = (uint64_t)counter[i] + (n & 0xff);
        counter[i] = (uint8_t)sum;
        n = (n >> 8) + (sum >> 8);
    }
}

static void ctr_next_block(struct ap_mirror_ctr *c)
{
    mbedtls_aes_crypt_ecb(&c->aes, MBEDTLS_AES_ENCRYPT, c->counter, c->block);
    ctr_add(c->counter, 1);
    c->used = 0;
}

void ap_mirror_ctr_init(struct ap_mirror_ctr *c, const uint8_t key[16], const uint8_t iv[16])
{
    mbedtls_aes_init(&c->aes);
    mbedtls_aes_setkey_enc(&c->aes, key, 128);
    memcpy(c->counter, iv, 16);
    c->used = 16;
}

void ap_mirror_ctr_xor(struct ap_mirror_ctr *c, uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (c->used == 16)
            ctr_next_block(c);
        buf[i] ^= c->block[c->used++];
    }
}

void ap_mirror_ctr_skip(struct ap_mirror_ctr *c, size_t len)
{
    size_t left = 16 - c->used;
    if (len <= left) {
        c->used += (unsigned)len;
        return;
    }
    len -= left;
    c->used = 16;
    ctr_add(c->counter, (uint64_t)(len / 16));
    if (len % 16) {
        ctr_next_block(c);
        c->used = (unsigned)(len % 16);
    }
}

void ap_mirror_ctr_free(struct ap_mirror_ctr *c)
{
    mbedtls_aes_free(&c->aes);
}

/* ---------------- AES-128-CBC (sound) ---------------- */

void ap_mirror_audio_decrypt(const uint8_t key[16], const uint8_t iv[16], uint8_t *payload, size_t len)
{
    size_t whole = len / 16 * 16;
    uint8_t chain[16];
    mbedtls_aes_context aes;
    if (!whole)
        return;
    memcpy(chain, iv, 16);
    mbedtls_aes_init(&aes);
    mbedtls_aes_setkey_dec(&aes, key, 128);
    mbedtls_aes_crypt_cbc(&aes, MBEDTLS_AES_DECRYPT, whole, chain, payload, payload);
    mbedtls_aes_free(&aes);
}

/* ---------------- keys ---------------- */

static void sha512_first16(uint8_t out[16], const void *a, size_t alen, const void *b, size_t blen)
{
    uint8_t hash[64];
    struct ap_part parts[2] = {{a, alen}, {b, blen}};
    ap_sha512(hash, parts, 2);
    memcpy(out, hash, 16);
}

void ap_mirror_session_key(const uint8_t fairplay_key[16], const uint8_t shared[32], uint8_t key[16])
{
    sha512_first16(key, fairplay_key, 16, shared, 32);
}

void ap_mirror_stream_keys(const uint8_t key[16], uint64_t stream_connection_id, uint8_t stream_key[16],
                           uint8_t stream_iv[16])
{
    char label[64];
    int n = snprintf(label, sizeof(label), "AirPlayStreamKey%llu", (unsigned long long)stream_connection_id);
    sha512_first16(stream_key, label, (size_t)n, key, 16);
    n = snprintf(label, sizeof(label), "AirPlayStreamIV%llu", (unsigned long long)stream_connection_id);
    sha512_first16(stream_iv, label, (size_t)n, key, 16);
}

/* ---------------- legacy pair-verify ---------------- */

static void verify_cipher(const struct ap_mirror_verify *v, struct ap_mirror_ctr *c)
{
    static const char salt_key[] = "Pair-Verify-AES-Key", salt_iv[] = "Pair-Verify-AES-IV";
    uint8_t key[16], iv[16];
    sha512_first16(key, salt_key, sizeof(salt_key) - 1, v->shared, 32);
    sha512_first16(iv, salt_iv, sizeof(salt_iv) - 1, v->shared, 32);
    ap_mirror_ctr_init(c, key, iv);
}

int ap_mirror_verify_step1(struct ap_mirror_verify *v, const uint8_t *body, size_t len, uint8_t out[96])
{
    uint8_t msg[64], sig[64];
    struct ap_mirror_ctr c;
    v->started = v->verified = 0;
    if (len != 4 + 32 + 32 || body[0] != 1)
        return -1;
    memcpy(v->peer_public, body + 4, 32);
    memcpy(v->peer_ed, body + 36, 32);
    ap_x25519_generate(v->secret, v->public_key);
    ap_x25519_shared(v->shared, v->secret, v->peer_public);
    memcpy(msg, v->public_key, 32);
    memcpy(msg + 32, v->peer_public, 32);
    ap_ed25519_sign(sig, v->seed, msg, sizeof(msg));
    verify_cipher(v, &c);
    ap_mirror_ctr_xor(&c, sig, sizeof(sig));
    ap_mirror_ctr_free(&c);
    memcpy(out, v->public_key, 32);
    memcpy(out + 32, sig, 64);
    v->started = 1;
    return 0;
}

int ap_mirror_verify_step2(struct ap_mirror_verify *v, const uint8_t *body, size_t len)
{
    uint8_t msg[64], sig[64];
    struct ap_mirror_ctr c;
    if (!v->started || len != 4 + 64 || body[0] != 0)
        return -1;
    memcpy(sig, body + 4, 64);
    verify_cipher(v, &c);
    ap_mirror_ctr_skip(&c, 64); /* the keystream went on from our own signature */
    ap_mirror_ctr_xor(&c, sig, sizeof(sig));
    ap_mirror_ctr_free(&c);
    memcpy(msg, v->peer_public, 32);
    memcpy(msg + 32, v->public_key, 32);
    if (!ap_ed25519_verify(sig, v->peer_ed, msg, sizeof(msg)))
        return -1;
    v->verified = 1;
    return 0;
}

/* ---------------- the receiver ---------------- */

struct mirror_conn;

/* The mirroring stream: one at a time for the whole receiver. */
struct mirror_stream {
    struct ap_mirror *m;
    int listen_fd, fd;
    pthread_t thread;
    atomic_bool closed;
    struct ap_mirror_ctr ctr;
    unsigned long long frames, configs, skipped;
};

/* The sound stream's two UDP sockets. Data packets of an AAC-ELD stream (ct 8) are decrypted and given to the
 * audio_packet callback once each, in order; anything else, and the control socket (sync, resends), is drained so
 * the packets do not hold lwIP's buffers. */
struct mirror_audio {
    struct ap_mirror *m;
    int data_fd, control_fd;
    pthread_t thread;
    atomic_bool closed;
    int deliver;               /* ct 8 with a key: decrypted and given on */
    uint8_t key[16], iv[16];
    int have_seq;
    uint16_t last_seq;
    unsigned long long packets, played, repeats, lost, empty, bad;
};

struct mirror_conn {
    struct ap_mirror *m;
    int id, fd;
    struct ap_addr peer;
    pthread_t thread;
    atomic_bool closed, done;
    struct ap_mirror_verify verify;
    struct ap_fairplay fairplay;
    uint8_t key[16], eiv[16];
    int have_key, have_eiv;
    struct ap_ntp *ntp;
    struct mirror_audio *audio;
    int owns_stream;      /* this connection set up the current mirroring stream */
    int session_notified; /* counted in ap_mirror.active_sessions */
};

struct ap_mirror {
    struct ap_mirror_config cfg; /* strings are owned copies */
    struct ap_mirror_callbacks cb;
    void *user;
    uint8_t seed[32], public_key[32], hw[6];
    char public_hex[65], device_id[18], hw_hex[13], pi[40], raop_name[96];
    int listen_fd, port;
    pthread_t accept_thread;
    atomic_bool stopping;
    pthread_mutex_t lock; /* conns, stream, active_sessions */
    struct mirror_conn *conns[MAX_CONNS];
    struct mirror_stream *stream;
    int active_sessions;
    int next_id;
};

static char *dup_or(const char *s, const char *fallback)
{
    const char *v = s && s[0] ? s : fallback;
    char *d = malloc(strlen(v) + 1);
    if (d)
        strcpy(d, v);
    return d;
}

/* The identity: Ed25519 seed and a device id, made once and kept in storage_dir. */
static int load_identity(struct ap_mirror *m)
{
    char path[PATH_MAX];
    uint8_t buf[38];
    int have = 0;
    snprintf(path, sizeof(path), "%s/%s", m->cfg.storage_dir ? m->cfg.storage_dir : ".", IDENTITY_FILE);
    FILE *f = fopen(path, "rb");
    if (f) {
        have = fread(buf, 1, sizeof(buf), f) == sizeof(buf);
        fclose(f);
        if (!have)
            LOGW(TAG, "[mirror.identity.bad] %s is not 38 bytes: a new identity is made (the phone sees a new "
                      "receiver)", path);
    }
    if (!have) {
        ap_random(buf, sizeof(buf));
        buf[32] = (uint8_t)((buf[32] & 0xfe) | 0x02); /* a locally administered unicast address */
        f = fopen(path, "wb");
        if (!f || fwrite(buf, 1, sizeof(buf), f) != sizeof(buf))
            LOGW(TAG, "[mirror.identity.unsaved] %s not written: the next start makes a new identity", path);
        if (f)
            fclose(f);
    }
    memcpy(m->seed, buf, 32);
    memcpy(m->hw, buf + 32, 6);
    ap_ed25519_public(m->public_key, m->seed);
    ap_hex(m->public_hex, m->public_key, 32);
    snprintf(m->device_id, sizeof(m->device_id), "%02X:%02X:%02X:%02X:%02X:%02X", m->hw[0], m->hw[1], m->hw[2],
             m->hw[3], m->hw[4], m->hw[5]);
    snprintf(m->hw_hex, sizeof(m->hw_hex), "%02X%02X%02X%02X%02X%02X", m->hw[0], m->hw[1], m->hw[2], m->hw[3],
             m->hw[4], m->hw[5]);
    snprintf(m->pi, sizeof(m->pi), "b7e6c5a0-3333-4000-8000-%02x%02x%02x%02x%02x%02x", m->hw[0], m->hw[1],
             m->hw[2], m->hw[3], m->hw[4], m->hw[5]);
    snprintf(m->raop_name, sizeof(m->raop_name), "%s@%s", m->hw_hex, m->cfg.name);
    return 0;
}

/* ---- TXT records ---- */

static int txt_put(uint8_t *out, size_t cap, size_t *len, const char *key, const char *value)
{
    char kv[256];
    int n = snprintf(kv, sizeof(kv), "%s=%s", key, value);
    if (n <= 0 || n > 255 || *len + 1 + (size_t)n > cap)
        return -1;
    out[(*len)++] = (uint8_t)n;
    memcpy(out + *len, kv, (size_t)n);
    *len += (size_t)n;
    return 0;
}

static void features_text(char out[32])
{
    snprintf(out, 32, "0x%X,0x%X", (unsigned)(AP_MIRROR_FEATURES & 0xffffffffu), (unsigned)(AP_MIRROR_FEATURES >> 32));
}

size_t ap_mirror_txt_airplay(const struct ap_mirror *m, uint8_t *out, size_t cap)
{
    char feat[32];
    size_t len = 0;
    int rc = 0;
    features_text(feat);
    rc |= txt_put(out, cap, &len, "deviceid", m->device_id);
    rc |= txt_put(out, cap, &len, "features", feat);
    rc |= txt_put(out, cap, &len, "flags", "0x4");
    rc |= txt_put(out, cap, &len, "model", AP_MIRROR_MODEL);
    rc |= txt_put(out, cap, &len, "pk", m->public_hex);
    rc |= txt_put(out, cap, &len, "pi", m->pi);
    rc |= txt_put(out, cap, &len, "srcvers", AP_MIRROR_SRCVERS);
    rc |= txt_put(out, cap, &len, "vv", "2");
    rc |= txt_put(out, cap, &len, "pw", "false");
    return rc ? 0 : len;
}

size_t ap_mirror_txt_raop(const struct ap_mirror *m, uint8_t *out, size_t cap)
{
    static const char *const fixed[][2] = {
        {"ch", "2"},       {"cn", "0,1,2,3"},  {"da", "true"}, {"et", "0,3,5"}, {"vv", "2"},
        {"am", AP_MIRROR_MODEL}, {"md", "0,1,2"}, {"rhd", "5.6.0.0"}, {"pw", "false"}, {"sf", "0x4"},
        {"sr", "44100"},   {"ss", "16"},       {"sv", "false"}, {"tp", "UDP"},   {"txtvers", "1"},
        {"vs", AP_MIRROR_SRCVERS}, {"vn", "65537"},
    };
    char feat[32];
    size_t len = 0;
    int rc = 0;
    features_text(feat);
    for (size_t i = 0; i < sizeof(fixed) / sizeof(fixed[0]); i++) {
        rc |= txt_put(out, cap, &len, fixed[i][0], fixed[i][1]);
        if (i == 4)
            rc |= txt_put(out, cap, &len, "ft", feat);
    }
    rc |= txt_put(out, cap, &len, "pk", m->public_hex);
    return rc ? 0 : len;
}

/* ---- /info ---- */

static struct ap_pl *audio_entries(int formats)
{
    struct ap_pl *arr = ap_pl_array();
    for (int type = 100; type <= 101; type++) {
        struct ap_pl *d = ap_pl_dict();
        ap_pl_set(d, "type", ap_pl_uint((uint64_t)type));
        if (formats) {
            ap_pl_set(d, "audioInputFormats", ap_pl_uint(0x3fffffc));
            ap_pl_set(d, "audioOutputFormats", ap_pl_uint(0x3fffffc));
        } else {
            ap_pl_set(d, "audioType", ap_pl_str("default"));
            ap_pl_set(d, "inputLatencyMicros", ap_pl_uint(0));
            ap_pl_set(d, "outputLatencyMicros", ap_pl_bool(false));
        }
        ap_pl_append(arr, d);
    }
    return arr;
}

static struct ap_pl *info_plist(const struct ap_mirror *m, const struct ap_rtsp_msg *req)
{
    const char *type = ap_rtsp_header(req, "content-type");
    struct ap_pl *res = ap_pl_dict();
    if (req->body_len > 0 && type && strstr(type, "application/x-apple-binary-plist")) {
        /* The first GET /info asks for a TXT record by name. */
        struct ap_pl *q = ap_bplist_decode(req->body, req->body_len);
        const struct ap_pl *qual = q ? ap_pl_get(q, "qualifier") : NULL;
        const char *name = NULL;
        if (qual && qual->type == AP_PL_ARRAY && qual->count > 0 && qual->items[0]->type == AP_PL_STRING) {
            uint8_t txt[512];
            name = (const char *)qual->items[0]->data;
            size_t n = 0;
            if (strcmp(name, "txtAirPlay") == 0)
                n = ap_mirror_txt_airplay(m, txt, sizeof(txt));
            else if (strcmp(name, "txtRAOP") == 0)
                n = ap_mirror_txt_raop(m, txt, sizeof(txt));
            if (n)
                ap_pl_set(res, name, ap_pl_data(txt, n));
        }
        LOGI(TAG, "GET /info qualifier=%s (content-type=%s)", name ? name : "-", type);
        ap_pl_free(q);
        return res;
    }
    LOGI(TAG, "GET /info full display=%dx%d@%d (body=%zu content-type=%s)", m->cfg.width_px, m->cfg.height_px,
         m->cfg.max_fps, req->body_len, type ? type : "-");
    ap_pl_set(res, "deviceID", ap_pl_str(m->device_id));
    ap_pl_set(res, "macAddress", ap_pl_str(m->device_id));
    ap_pl_set(res, "pk", ap_pl_data(m->public_key, 32));
    ap_pl_set(res, "features", ap_pl_uint(AP_MIRROR_FEATURES));
    ap_pl_set(res, "name", ap_pl_str(m->cfg.name));
    ap_pl_set(res, "pi", ap_pl_str(m->pi));
    ap_pl_set(res, "vv", ap_pl_uint(2));
    ap_pl_set(res, "statusFlags", ap_pl_uint(68));
    ap_pl_set(res, "keepAliveLowPower", ap_pl_bool(true));
    ap_pl_set(res, "sourceVersion", ap_pl_str(AP_MIRROR_SRCVERS));
    ap_pl_set(res, "keepAliveSendStatsAsBody", ap_pl_bool(true));
    ap_pl_set(res, "model", ap_pl_str(AP_MIRROR_MODEL));
    ap_pl_set(res, "initialVolume", ap_pl_real(0.0));
    ap_pl_set(res, "audioLatencies", audio_entries(0));
    ap_pl_set(res, "audioFormats", audio_entries(1));
    struct ap_pl *displays = ap_pl_array(), *d = ap_pl_dict();
    ap_pl_set(d, "uuid", ap_pl_str("e5f7a68d-7b0f-4305-984b-974f677a150b"));
    ap_pl_set(d, "widthPhysical", ap_pl_uint(0));
    ap_pl_set(d, "heightPhysical", ap_pl_uint(0));
    ap_pl_set(d, "width", ap_pl_uint((uint64_t)m->cfg.width_px));
    ap_pl_set(d, "height", ap_pl_uint((uint64_t)m->cfg.height_px));
    ap_pl_set(d, "widthPixels", ap_pl_uint((uint64_t)m->cfg.width_px));
    ap_pl_set(d, "heightPixels", ap_pl_uint((uint64_t)m->cfg.height_px));
    ap_pl_set(d, "rotation", ap_pl_bool(false));
    ap_pl_set(d, "refreshRate", ap_pl_real(1.0 / 60.0));
    ap_pl_set(d, "maxFPS", ap_pl_uint((uint64_t)m->cfg.max_fps));
    ap_pl_set(d, "overscanned", ap_pl_bool(false));
    ap_pl_set(d, "features", ap_pl_uint(14));
    ap_pl_append(displays, d);
    ap_pl_set(res, "displays", displays);
    return res;
}

/* ---- the mirroring stream ---- */

static float le_float(const uint8_t *p)
{
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float f;
    memcpy(&f, &u, 4);
    return f;
}

static int read_full(struct mirror_stream *st, uint8_t *buf, size_t len)
{
    size_t got = 0;
    while (got < len) {
        if (atomic_load(&st->closed))
            return -1;
        int n = ap_net_recv(st->fd, buf + got, len - got, AP_POLL_MS);
        if (n == AP_NET_CLOSED)
            return -1;
        if (n > 0)
            got += (size_t)n;
    }
    return 0;
}

static void *stream_main(void *arg)
{
    struct mirror_stream *st = arg;
    struct ap_mirror *m = st->m;
    struct ap_addr peer;
    uint8_t header[HEADER_LEN];
    uint8_t *body = NULL;
    size_t cap = 0;
    const char *reason = "the phone closed it";

    int fd = AP_NET_ACCEPT_TIMEOUT;
    while (!atomic_load(&st->closed) && fd == AP_NET_ACCEPT_TIMEOUT)
        fd = ap_net_accept(st->listen_fd, AP_POLL_MS, &peer);
    if (fd < 0)
        return NULL;
    st->fd = fd;
    ap_net_tcp_tune(fd);
    LOGI(TAG, "mirroring stream connected");
    if (m->cb.stream)
        m->cb.stream(m->user, 1);

    while (!atomic_load(&st->closed)) {
        if (read_full(st, header, HEADER_LEN) != 0)
            break;
        size_t len = (size_t)header[0] | ((size_t)header[1] << 8) | ((size_t)header[2] << 16) |
                     ((size_t)header[3] << 24);
        if (len > MAX_BODY) {
            reason = "[mirror.stream.oversized] a packet over 8 MB";
            break;
        }
        if (len > cap) {
            uint8_t *grown = realloc(body, len);
            if (!grown) {
                reason = "[mirror.stream.nomem] out of memory";
                break;
            }
            body = grown;
            cap = len;
        }
        if (len && read_full(st, body, len) != 0)
            break;
        if (header[4] == PKT_CODEC) {
            st->configs++;
            LOGI(TAG, "mirroring codec data %zu bytes (flags %02x %02x): source %.0fx%.0f, picture %.0fx%.0f", len,
                 header[6], header[7], le_float(header + 40), le_float(header + 44), le_float(header + 56),
                 le_float(header + 60));
            cp_log_hex(CP_LOG_DEBUG, TAG, "mirroring avcC", body, len, 96);
            if (len >= 8 && body[0] == 1 && m->cb.video_config)
                m->cb.video_config(m->user, body, len);
            else if (len < 8 || body[0] != 1)
                LOGW(TAG, "[mirror.stream.codec] codec data is not an avcC record (HEVC?): not shown");
        } else if (header[4] == PKT_VIDEO) {
            if (m->cb.video_wanted && !m->cb.video_wanted(m->user)) {
                ap_mirror_ctr_skip(&st->ctr, len);
                st->skipped++;
                continue;
            }
            ap_mirror_ctr_xor(&st->ctr, body, len);
            if (st->frames++ == 0)
                cp_log_hex(CP_LOG_INFO, TAG, "mirroring first frame head", body, len, 16);
            if (m->cb.video_frame)
                m->cb.video_frame(m->user, body, len);
        } else {
            LOGD(TAG, "mirroring packet type %u, %zu bytes, ignored", header[4], len);
        }
    }
    free(body);
    LOGI(TAG, "mirroring stream ended (%s): %llu frames (%llu not wanted), %llu codec packets",
         atomic_load(&st->closed) ? "closed by us" : reason, st->frames, st->skipped, st->configs);
    if (m->cb.stream)
        m->cb.stream(m->user, 0);
    return NULL;
}

static void stream_close(struct mirror_stream *st)
{
    if (!st)
        return;
    atomic_store(&st->closed, true);
    pthread_join(st->thread, NULL);
    ap_net_close(st->fd);
    ap_net_close(st->listen_fd);
    ap_mirror_ctr_free(&st->ctr);
    free(st);
}

/* Takes the receiver's one stream slot; an older stream (another connection's) is closed first. */
static struct mirror_stream *stream_open(struct mirror_conn *c, uint64_t id, int *port)
{
    struct ap_mirror *m = c->m;
    uint8_t key[16], iv[16];
    struct mirror_stream *old, *st = calloc(1, sizeof(*st));
    if (!st)
        return NULL;
    pthread_mutex_lock(&m->lock);
    old = m->stream;
    m->stream = NULL;
    for (int i = 0; i < MAX_CONNS; i++)
        if (m->conns[i])
            m->conns[i]->owns_stream = 0;
    pthread_mutex_unlock(&m->lock);
    if (old) {
        LOGW(TAG, "a new mirroring stream replaces the one still open");
        stream_close(old);
    }
    st->m = m;
    st->fd = -1;
    ap_mirror_stream_keys(c->key, id, key, iv);
    ap_mirror_ctr_init(&st->ctr, key, iv);
    st->listen_fd = ap_net_tcp_listen(m->cfg.listen_address, 0, port);
    if (st->listen_fd < 0 || pthread_create(&st->thread, NULL, stream_main, st) != 0) {
        ap_net_close(st->listen_fd);
        ap_mirror_ctr_free(&st->ctr);
        free(st);
        return NULL;
    }
    pthread_mutex_lock(&m->lock);
    m->stream = st;
    c->owns_stream = 1;
    pthread_mutex_unlock(&m->lock);
    return st;
}

/* Closes the receiver's stream if this connection set it up. */
static void stream_release(struct mirror_conn *c)
{
    struct ap_mirror *m = c->m;
    struct mirror_stream *st = NULL;
    pthread_mutex_lock(&m->lock);
    if (c->owns_stream) {
        st = m->stream;
        m->stream = NULL;
        c->owns_stream = 0;
    }
    pthread_mutex_unlock(&m->lock);
    stream_close(st);
}

/* ---- sound ---- */

#define RTP_HEADER 12
#define AUDIO_RESTART_GAP 64 /* a sequence jump this big is a new run, not lost units */

/* One data packet: 0x80, 0x60, seq (BE16), RTP time (BE32), 4 zero bytes, the encrypted unit. The first packets of
 * a stream carry the 4-byte "no data" marker 00 68 34 00 in the clear instead (UxPlay raop_rtp.c). */
static void audio_data(struct mirror_audio *a, uint8_t *pkt, size_t n)
{
    static const uint8_t no_data[4] = {0x00, 0x68, 0x34, 0x00};
    unsigned lost = 0;
    if (n < RTP_HEADER) {
        a->bad++;
        return;
    }
    uint16_t seq = (uint16_t)((pkt[2] << 8) | pkt[3]);
    if (a->have_seq) {
        int16_t d = (int16_t)(uint16_t)(seq - a->last_seq);
        if (d <= 0) {
            a->repeats++;          /* each packet comes three times */
            return;
        }
        if (d > 1 && d <= AUDIO_RESTART_GAP)
            lost = (unsigned)(d - 1);
    }
    a->have_seq = 1;
    a->last_seq = seq;
    a->lost += lost;
    uint8_t *payload = pkt + RTP_HEADER;
    size_t len = n - RTP_HEADER;
    if (len == 0 || (len == sizeof(no_data) && memcmp(payload, no_data, sizeof(no_data)) == 0)) {
        a->empty++;
        return;
    }
    ap_mirror_audio_decrypt(a->key, a->iv, payload, len);
    a->played++;
    a->m->cb.audio_packet(a->m->user, payload, len, lost);
}

static void *audio_main(void *arg)
{
    struct mirror_audio *a = arg;
    uint8_t buf[2048];
    struct ap_addr from;
    while (!atomic_load(&a->closed)) {
        int n = ap_net_recvfrom(a->data_fd, buf, sizeof(buf), 50, &from);
        if (n > 0) {
            a->packets++;
            if (a->deliver)
                audio_data(a, buf, (size_t)n);
        }
        while (ap_net_recvfrom(a->control_fd, buf, sizeof(buf), 0, &from) > 0)
            ;
    }
    return NULL;
}

/* key / iv NULL: drained only. */
static struct mirror_audio *audio_open(struct ap_mirror *m, const uint8_t *key, const uint8_t *iv,
                                       int *data_port, int *control_port)
{
    struct mirror_audio *a = calloc(1, sizeof(*a));
    if (!a)
        return NULL;
    a->m = m;
    if (key && iv && m->cb.audio_packet) {
        memcpy(a->key, key, 16);
        memcpy(a->iv, iv, 16);
        a->deliver = 1;
    }
    a->data_fd = ap_net_udp_open(m->cfg.listen_address, data_port);
    a->control_fd = ap_net_udp_open(m->cfg.listen_address, control_port);
    if (a->data_fd < 0 || a->control_fd < 0 || pthread_create(&a->thread, NULL, audio_main, a) != 0) {
        ap_net_close(a->data_fd);
        ap_net_close(a->control_fd);
        free(a);
        return NULL;
    }
    return a;
}

static void audio_close(struct mirror_audio *a)
{
    if (!a)
        return;
    atomic_store(&a->closed, true);
    pthread_join(a->thread, NULL);
    ap_net_close(a->data_fd);
    ap_net_close(a->control_fd);
    if (a->deliver) {
        LOGI(TAG, "mirroring sound closed: %llu packets, %llu units given on, %llu repeats, %llu lost, %llu without "
                  "data, %llu short",
             a->packets, a->played, a->repeats, a->lost, a->empty, a->bad);
        if (a->m->cb.audio_close)
            a->m->cb.audio_close(a->m->user);
    } else {
        LOGI(TAG, "mirroring sound closed: %llu packets dropped (not played)", a->packets);
    }
    free(a);
}

/* ---- RTSP ---- */

struct reply {
    int status;
    const char *content_type;
    struct ap_buf body;
    int close_after;
};

static void reply_plist(struct reply *r, struct ap_pl *pl)
{
    uint8_t *data = NULL;
    size_t len = 0;
    if (!pl || ap_bplist_encode(pl, &data, &len) != 0) {
        r->status = 500;
    } else {
        ap_buf_append(&r->body, data, len);
        r->content_type = "application/x-apple-binary-plist";
    }
    free(data);
    ap_pl_free(pl);
}

static void handle_setup(struct mirror_conn *c, const struct ap_rtsp_msg *req, struct reply *r)
{
    struct ap_mirror *m = c->m;
    struct ap_pl *pl = ap_bplist_decode(req->body, req->body_len);
    struct ap_pl *res = ap_pl_dict();
    if (!pl) {
        LOGW(TAG, "[mirror.setup.body] SETUP without a binary plist");
        r->status = 400;
        ap_pl_free(res);
        return;
    }
    const struct ap_pl *ekey = ap_pl_get(pl, "ekey"), *eiv = ap_pl_get(pl, "eiv");
    if (ekey && eiv && ekey->type == AP_PL_DATA && eiv->type == AP_PL_DATA) {
        uint8_t fp_key[16];
        uint64_t timing_port = 0;
        const char *proto = ap_pl_get_str(pl, "timingProtocol");
        if (ap_fairplay_decrypt(&c->fairplay, ekey->data, ekey->len, fp_key) != 0) {
            LOGE(TAG, "[mirror.fp.decrypt] the %zu-byte ekey could not be decrypted (no fp-setup on this "
                      "connection?)", ekey->len);
            r->status = 400;
            goto out;
        }
        if (c->verify.verified) {
            ap_mirror_session_key(fp_key, c->verify.shared, c->key);
        } else {
            LOGW(TAG, "no pair-verify on this connection: the FairPlay key is used unhashed");
            memcpy(c->key, fp_key, 16);
        }
        c->have_key = 1;
        if (eiv->len == sizeof(c->eiv)) {
            memcpy(c->eiv, eiv->data, sizeof(c->eiv));
            c->have_eiv = 1;
        } else {
            LOGW(TAG, "[mirror.setup.eiv] eiv of %zu bytes (16 expected): the sound will not be played", eiv->len);
        }
        ap_pl_get_uint(pl, "timingPort", &timing_port);
        LOGI(TAG, "SETUP session: from %s (%s), timing %s port %llu",
             ap_pl_get_str(pl, "model") ? ap_pl_get_str(pl, "model") : "?",
             ap_pl_get_str(pl, "osBuildVersion") ? ap_pl_get_str(pl, "osBuildVersion") : "?", proto ? proto : "-",
             (unsigned long long)timing_port);
        if (!c->ntp) {
            int port = 0;
            c->ntp = ap_ntp_open(m->cfg.listen_address, &port);
            if (c->ntp) {
                ap_ntp_start(c->ntp, &c->peer, (int)timing_port);
                ap_pl_set(res, "timingPort", ap_pl_uint((uint64_t)port));
            } else {
                LOGW(TAG, "[mirror.ntp.open] no NTP socket: timing port 0");
                ap_pl_set(res, "timingPort", ap_pl_uint(0));
            }
        }
        ap_pl_set(res, "eventPort", ap_pl_uint(0));
        int first = 0;
        pthread_mutex_lock(&m->lock);
        if (!c->session_notified) {
            c->session_notified = 1;
            first = (m->active_sessions++ == 0);
        }
        pthread_mutex_unlock(&m->lock);
        if (first && m->cb.session)
            m->cb.session(m->user, 1);
    }
    const struct ap_pl *streams = ap_pl_get(pl, "streams");
    if (streams && streams->type == AP_PL_ARRAY) {
        struct ap_pl *out = ap_pl_array();
        for (size_t i = 0; i < streams->count; i++) {
            const struct ap_pl *s = streams->items[i];
            uint64_t type = 0;
            ap_pl_get_uint(s, "type", &type);
            if (type == STREAM_VIDEO) {
                uint64_t id = 0;
                int port = 0;
                ap_pl_get_uint(s, "streamConnectionID", &id);
                if (!c->have_key) {
                    LOGE(TAG, "[mirror.setup.nokey] mirroring stream set up before the key");
                    r->status = 400;
                    continue;
                }
                if (!stream_open(c, id, &port)) {
                    LOGE(TAG, "[mirror.stream.open] no listening socket or thread for the mirroring stream");
                    r->status = 500;
                    continue;
                }
                LOGI(TAG, "mirroring stream %llu: data port %d", (unsigned long long)id, port);
                struct ap_pl *e = ap_pl_dict();
                ap_pl_set(e, "dataPort", ap_pl_uint((uint64_t)port));
                ap_pl_set(e, "type", ap_pl_uint(STREAM_VIDEO));
                ap_pl_append(out, e);
            } else if (type == STREAM_AUDIO) {
                int data_port = 0, control_port = 0;
                uint64_t ct = 0, spf = 0, format = 0;
                ap_pl_get_uint(s, "ct", &ct);
                ap_pl_get_uint(s, "spf", &spf);
                ap_pl_get_uint(s, "audioFormat", &format);
                /* Only AAC-ELD (ct 8), 44.1 kHz stereo: every AirPlay sound format so far is 44.1 kHz (UxPlay). */
                int play = ct == 8 && c->have_key && c->have_eiv && m->cb.audio_packet;
                audio_close(c->audio);
                c->audio = NULL;
                if (play && m->cb.audio_open)   /* before the thread: its first packet finds the output open */
                    m->cb.audio_open(m->user, (int)ct, 44100, 2, spf ? (int)spf : 480);
                c->audio = audio_open(m, play ? c->key : NULL, play ? c->eiv : NULL, &data_port, &control_port);
                if (!c->audio) {
                    LOGE(TAG, "[mirror.audio.open] no UDP sockets for the sound stream");
                    if (play && m->cb.audio_close)
                        m->cb.audio_close(m->user);
                    r->status = 500;
                    continue;
                }
                LOGI(TAG, "mirroring sound (ct %llu, spf %llu, audioFormat 0x%llx): ports %d/%d, %s",
                     (unsigned long long)ct, (unsigned long long)spf, (unsigned long long)format, data_port,
                     control_port, play ? "played (AAC-ELD 44100 Hz stereo)" : "dropped (not played)");
                struct ap_pl *e = ap_pl_dict();
                ap_pl_set(e, "dataPort", ap_pl_uint((uint64_t)data_port));
                ap_pl_set(e, "controlPort", ap_pl_uint((uint64_t)control_port));
                ap_pl_set(e, "type", ap_pl_uint(STREAM_AUDIO));
                ap_pl_append(out, e);
            } else {
                LOGW(TAG, "[mirror.setup.type] stream type %llu not offered", (unsigned long long)type);
            }
        }
        ap_pl_set(res, "streams", out);
    }
out:
    ap_pl_free(pl);
    if (r->status == 200)
        reply_plist(r, res);
    else
        ap_pl_free(res);
}

static void handle_teardown(struct mirror_conn *c, const struct ap_rtsp_msg *req, struct reply *r)
{
    struct ap_pl *pl = req->body_len ? ap_bplist_decode(req->body, req->body_len) : NULL;
    const struct ap_pl *streams = pl ? ap_pl_get(pl, "streams") : NULL;
    if (streams && streams->type == AP_PL_ARRAY) {
        for (size_t i = 0; i < streams->count; i++) {
            uint64_t type = 0;
            ap_pl_get_uint(streams->items[i], "type", &type);
            LOGI(TAG, "TEARDOWN stream type %llu", (unsigned long long)type);
            if (type == STREAM_VIDEO)
                stream_release(c);
            else if (type == STREAM_AUDIO) {
                audio_close(c->audio);
                c->audio = NULL;
            }
        }
    } else {
        LOGI(TAG, "TEARDOWN of the whole connection");
        r->close_after = 1;
    }
    ap_pl_free(pl);
}

static void handle(struct mirror_conn *c, const struct ap_rtsp_msg *req, struct reply *r)
{
    struct ap_mirror *m = c->m;
    const char *method = req->method, *path = req->path;
    r->status = 200;
    if (strcmp(method, "GET") == 0 && strcmp(path, "/info") == 0) {
        reply_plist(r, info_plist(m, req));
    } else if (strcmp(method, "POST") == 0 && strcmp(path, "/pair-setup") == 0) {
        if (req->body_len != 32) {
            r->status = 400;
            return;
        }
        ap_buf_append(&r->body, m->public_key, 32);
        r->content_type = "application/octet-stream";
    } else if (strcmp(method, "POST") == 0 && strcmp(path, "/pair-verify") == 0) {
        uint8_t out[96];
        if (req->body_len >= 1 && req->body[0] == 1) {
            if (ap_mirror_verify_step1(&c->verify, req->body, req->body_len, out) != 0) {
                LOGW(TAG, "[mirror.verify.step1] pair-verify message 1 of %zu bytes refused", req->body_len);
                r->status = 400;
                return;
            }
            ap_buf_append(&r->body, out, sizeof(out));
            r->content_type = "application/octet-stream";
        } else if (ap_mirror_verify_step2(&c->verify, req->body, req->body_len) != 0) {
            LOGW(TAG, "[mirror.verify.failed] the phone's pair-verify signature does not verify");
            r->status = 400;
            r->close_after = 1;
        } else {
            LOGI(TAG, "pair-verify done");
            r->content_type = "application/octet-stream";
        }
    } else if (strcmp(method, "POST") == 0 && strcmp(path, "/fp-setup") == 0) {
        uint8_t out[AP_FP_REPLY1_LEN];
        int rc;
        size_t n;
        if (req->body_len == AP_FP_SETUP1_LEN) {
            rc = ap_fairplay_setup(&c->fairplay, req->body, req->body_len, out);
            n = AP_FP_REPLY1_LEN;
        } else {
            rc = ap_fairplay_handshake(&c->fairplay, req->body, req->body_len, out);
            n = AP_FP_REPLY2_LEN;
        }
        if (rc != 0) {
            LOGE(TAG, "[mirror.fp.refused] fp-setup of %zu bytes (version %d) refused: only FairPlay v3 is known",
                 req->body_len, req->body_len > 4 ? req->body[4] : -1);
            r->status = 400;
            return;
        }
        LOGI(TAG, "fp-setup %s done", n == AP_FP_REPLY1_LEN ? "1" : "2");
        ap_buf_append(&r->body, out, n);
        r->content_type = "application/octet-stream";
    } else if (strcmp(method, "SETUP") == 0) {
        handle_setup(c, req, r);
    } else if (strcmp(method, "GET_PARAMETER") == 0) {
        static const char volume[] = "volume: 0.000000\r\n";
        if (req->body_len >= 6 && memcmp(req->body, "volume", 6) == 0) {
            ap_buf_append(&r->body, volume, sizeof(volume) - 1);
            r->content_type = "text/parameters";
        }
    } else if (strcmp(method, "TEARDOWN") == 0) {
        handle_teardown(c, req, r);
    } else if (strcmp(method, "SET_PARAMETER") == 0 || strcmp(method, "RECORD") == 0 ||
               strcmp(method, "FLUSH") == 0 || strcmp(method, "OPTIONS") == 0 ||
               (strcmp(method, "POST") == 0 &&
                (strcmp(path, "/feedback") == 0 || strcmp(path, "/audioMode") == 0))) {
        /* answered with an empty 200 */
    } else {
        LOGW(TAG, "[mirror.rtsp.unknown] %s %s not handled (404)", method, path);
        r->status = 404;
    }
}

static int send_reply(struct mirror_conn *c, const struct ap_rtsp_msg *req, const struct reply *r)
{
    char head[512];
    const char *cseq = ap_rtsp_header(req, "cseq");
    const char *text = r->status == 200 ? "OK" : r->status == 400 ? "Bad Request" : r->status == 404 ? "Not Found"
                                                                                                     : "Internal Server Error";
    int n = snprintf(head, sizeof(head), "%s %d %s\r\nServer: AirTunes/%s\r\n", req->protocol[0] ? req->protocol : "RTSP/1.0",
                     r->status, text, AP_MIRROR_SRCVERS);
    if (cseq)
        n += snprintf(head + n, sizeof(head) - (size_t)n, "CSeq: %s\r\n", cseq);
    if (strcmp(req->method, "RECORD") == 0)
        n += snprintf(head + n, sizeof(head) - (size_t)n, "Audio-Latency: 0\r\n");
    if (r->status == 200 && r->content_type)
        n += snprintf(head + n, sizeof(head) - (size_t)n, "Content-Type: %s\r\n", r->content_type);
    n += snprintf(head + n, sizeof(head) - (size_t)n, "Content-Length: %zu\r\n\r\n",
                  r->status == 200 ? r->body.len : (size_t)0);
    if (ap_net_send_all(c->fd, head, (size_t)n) != 0)
        return -1;
    if (r->status == 200 && r->body.len && ap_net_send_all(c->fd, r->body.data, r->body.len) != 0)
        return -1;
    return 0;
}

static void *conn_main(void *arg)
{
    struct mirror_conn *c = arg;
    struct ap_buf in = {0};
    uint8_t chunk[READ_CHUNK];
    const char *reason = "closed by us";
    LOGI(TAG, "connection %d", c->id);
    while (!atomic_load(&c->closed)) {
        int n = ap_net_recv(c->fd, chunk, sizeof(chunk), AP_POLL_MS);
        if (n == AP_NET_CLOSED) {
            reason = "the phone closed it";
            break;
        }
        if (n == AP_NET_TIMEOUT)
            continue;
        if (ap_buf_append(&in, chunk, (size_t)n) != 0) {
            reason = "[mirror.rtsp.nomem] out of memory";
            break;
        }
        struct ap_rtsp_msg req;
        size_t used;
        int stop = 0;
        while (!stop && (used = ap_rtsp_parse(in.data, in.len, &req)) > 0) {
            struct reply r;
            memset(&r, 0, sizeof(r));
            int chatty = strcmp(req.path, "/feedback") == 0;
            cp_log(chatty ? CP_LOG_DEBUG : CP_LOG_INFO, TAG, "rx %s %s body=%zu", req.method, ap_rtsp_log_path(&req),
                   req.body_len);
            handle(c, &req, &r);
            if (r.status != 200)
                LOGW(TAG, "tx %d for %s %s", r.status, req.method, ap_rtsp_log_path(&req));
            else if (!chatty)
                LOGI(TAG, "tx 200 for %s %s body=%zu", req.method, ap_rtsp_log_path(&req), r.body.len);
            if (send_reply(c, &req, &r) != 0) {
                reason = "write failed";
                stop = 1;
            }
            if (r.close_after) {
                reason = r.status == 200 ? "TEARDOWN" : "pair-verify failed";
                stop = 1;
            }
            ap_buf_free(&r.body);
            ap_buf_consume(&in, used);
        }
        if (stop)
            break;
    }
    LOGI(TAG, "connection %d ends: %s", c->id, reason);
    stream_release(c);
    audio_close(c->audio);
    c->audio = NULL;
    ap_ntp_close(c->ntp);
    c->ntp = NULL;
    int last = 0;
    pthread_mutex_lock(&c->m->lock);
    if (c->session_notified) {
        c->session_notified = 0;
        if (c->m->active_sessions > 0)
            last = (--c->m->active_sessions == 0);
    }
    pthread_mutex_unlock(&c->m->lock);
    if (last && c->m->cb.session)
        c->m->cb.session(c->m->user, 0);
    ap_buf_free(&in);
    atomic_store(&c->done, true);
    return NULL;
}

static void conn_free(struct mirror_conn *c)
{
    atomic_store(&c->closed, true);
    ap_net_shutdown(c->fd);
    pthread_join(c->thread, NULL);
    ap_net_close(c->fd);
    free(c);
}

/* Frees finished connections; returns a free slot or -1. */
static int reap(struct ap_mirror *m)
{
    int slot = -1;
    for (int i = 0; i < MAX_CONNS; i++) {
        struct mirror_conn *c = NULL;
        pthread_mutex_lock(&m->lock);
        if (m->conns[i] && atomic_load(&m->conns[i]->done)) {
            c = m->conns[i];
            m->conns[i] = NULL;
        }
        if (!m->conns[i] && slot < 0)
            slot = i;
        pthread_mutex_unlock(&m->lock);
        if (c)
            conn_free(c);
    }
    return slot;
}

static void *accept_main(void *arg)
{
    struct ap_mirror *m = arg;
    while (!atomic_load(&m->stopping)) {
        struct ap_addr peer;
        int fd = ap_net_accept(m->listen_fd, AP_POLL_MS, &peer);
        if (fd == AP_NET_ACCEPT_TIMEOUT) {
            reap(m);
            continue;
        }
        if (fd < 0)
            break;
        int slot = reap(m);
        struct mirror_conn *c = slot >= 0 ? calloc(1, sizeof(*c)) : NULL;
        if (!c) {
            LOGW(TAG, "[mirror.conn.full] connection refused: %d already open", MAX_CONNS);
            ap_net_close(fd);
            continue;
        }
        c->m = m;
        c->fd = fd;
        c->peer = peer;
        c->id = ++m->next_id;
        memcpy(c->verify.seed, m->seed, 32);
        ap_net_tcp_tune(fd);
        pthread_mutex_lock(&m->lock);
        m->conns[slot] = c;
        pthread_mutex_unlock(&m->lock);
        if (pthread_create(&c->thread, NULL, conn_main, c) != 0) {
            pthread_mutex_lock(&m->lock);
            m->conns[slot] = NULL;
            pthread_mutex_unlock(&m->lock);
            LOGE(TAG, "[mirror.conn.thread] no thread for the connection");
            ap_net_close(fd);
            free(c);
        }
    }
    return NULL;
}

struct ap_mirror *ap_mirror_start(const struct ap_mirror_config *cfg, const struct ap_mirror_callbacks *cb,
                                  void *user)
{
    struct ap_mirror *m = calloc(1, sizeof(*m));
    if (!m)
        return NULL;
    m->cfg = *cfg;
    m->cfg.name = dup_or(cfg->name, "CIC Mirror");
    m->cfg.storage_dir = dup_or(cfg->storage_dir, ".");
    m->cfg.listen_address = cfg->listen_address ? dup_or(cfg->listen_address, "") : NULL;
    if (m->cfg.width_px <= 0 || m->cfg.height_px <= 0) {
        m->cfg.width_px = 1280;
        m->cfg.height_px = 480;
    }
    if (m->cfg.max_fps <= 0)
        m->cfg.max_fps = 30;
    if (cb)
        m->cb = *cb;
    m->user = user;
    m->listen_fd = -1;
    pthread_mutex_init(&m->lock, NULL);
    if (!m->cfg.name || !m->cfg.storage_dir)
        goto fail;
    load_identity(m);
    m->listen_fd = ap_net_tcp_listen(m->cfg.listen_address, 0, &m->port);
    if (m->listen_fd < 0) {
        LOGE(TAG, "[mirror.listen] no listening socket for the mirroring receiver");
        goto fail;
    }
    if (pthread_create(&m->accept_thread, NULL, accept_main, m) != 0) {
        LOGE(TAG, "[mirror.thread] no accept thread for the mirroring receiver");
        goto fail;
    }
    LOGI(TAG, "mirroring receiver \"%s\" on port %d, display %dx%d at %d fps", m->cfg.name, m->port,
         m->cfg.width_px, m->cfg.height_px, m->cfg.max_fps);
    return m;
fail:
    ap_net_close(m->listen_fd);
    pthread_mutex_destroy(&m->lock);
    free((char *)m->cfg.name);
    free((char *)m->cfg.storage_dir);
    free((char *)m->cfg.listen_address);
    free(m);
    return NULL;
}

void ap_mirror_stop(struct ap_mirror *m)
{
    if (!m)
        return;
    atomic_store(&m->stopping, true);
    pthread_join(m->accept_thread, NULL);
    for (int i = 0; i < MAX_CONNS; i++) {
        pthread_mutex_lock(&m->lock);
        struct mirror_conn *c = m->conns[i];
        m->conns[i] = NULL;
        pthread_mutex_unlock(&m->lock);
        if (c)
            conn_free(c);
    }
    pthread_mutex_lock(&m->lock);
    struct mirror_stream *st = m->stream;
    m->stream = NULL;
    pthread_mutex_unlock(&m->lock);
    stream_close(st);
    ap_net_close(m->listen_fd);
    LOGI(TAG, "mirroring receiver stopped");
    pthread_mutex_destroy(&m->lock);
    free((char *)m->cfg.name);
    free((char *)m->cfg.storage_dir);
    free((char *)m->cfg.listen_address);
    free(m);
}

int ap_mirror_port(const struct ap_mirror *m) { return m->port; }
const char *ap_mirror_device_id(const struct ap_mirror *m) { return m->device_id; }
const char *ap_mirror_name(const struct ap_mirror *m) { return m->cfg.name; }
const char *ap_mirror_raop_name(const struct ap_mirror *m) { return m->raop_name; }
