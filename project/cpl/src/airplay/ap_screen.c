/*
 * Screen stream receiver, following DiPlay's ScreenStream and ScreenCodec. The
 * phone connects to the TCP port we return from SETUP and sends packets:
 *
 *   128-byte header: u32 LE body length, u8 opcode at offset 4,
 *                    u64 LE NTP sender timestamp at offset 8, rest opaque
 *   body:            opcode 1 = codec configuration, in the clear
 *                    opcode 0 = one frame, ChaCha20-Poly1305 sealed with the
 *                    stream key, nonce = frame counter, AAD = the header
 *
 * Other opcodes (heartbeats and the like) are skipped.
 */
#include <stdlib.h>
#include <string.h>

#include "ap_internal.h"
#include "input_latency.h"

#define TAG "ap-screen"

#define HEADER_LEN 128
#define MAX_BODY (8 * 1024 * 1024)
#define OP_VIDEO_FRAME 0
#define OP_VIDEO_CONFIG 1

/* Per-frame timing over one window, logged at INFO every AP_TIMING_WINDOW_NS.
 * All on the screen thread. */
struct screen_timing {
    uint64_t start_ns, last_hdr_ns, cpu0_us;
    unsigned frames;
    unsigned long long bytes;
    unsigned max_bytes;
    unsigned gap_max_us;           /* longest time between two frame headers */
    struct ap_stat body, decrypt, deliver, total;
    /* now (synchronised to the phone, ap_ntp) - the header's sender time */
    int64_t lat_min, lat_max;
    double lat_sum;
    unsigned lat_n;
};

struct ap_screen {
    struct ap_session *session;
    int type;
    uint8_t key[32];
    int listen_fd, fd;
    pthread_t thread;
    atomic_bool closed;
    uint64_t frame_counter;
    uint64_t frames;
    uint64_t unwanted, unwanted_run;   /* dropped undecrypted (video_wanted 0): in all, in the current run */
    struct screen_timing t;
};

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

uint64_t ap_screen_sender_ns(const uint8_t header[128])
{
    uint64_t ntp = 0;
    for (int i = 7; i >= 0; i--)
        ntp = (ntp << 8) | header[8 + i];
    return (ntp >> 32) * 1000000000ull + (((ntp & 0xFFFFFFFFull) * 1000000000ull) >> 32);
}

/* AirPlay NTP carries the 1900-to-1970 epoch offset (2208988800 s), while the
 * screen header's 32.32 LE sender timestamp omits it. Strip the epoch offset
 * when present so the logged arrival - sender latency stays near zero and never
 * overflows. */
#define AP_NTP_UNIX_OFFSET_NS (2208988800LL * 1000000000LL)
#define AP_EPOCH_TOL_NS (86400LL * 1000000000LL)

int64_t ap_screen_latency_ns(int64_t ntp_now_ns, uint64_t sender_ns)
{
    int64_t lat = ntp_now_ns - (int64_t)sender_ns;
    if (lat > AP_NTP_UNIX_OFFSET_NS - AP_EPOCH_TOL_NS &&
        lat < AP_NTP_UNIX_OFFSET_NS + AP_EPOCH_TOL_NS)
        lat -= AP_NTP_UNIX_OFFSET_NS;
    return lat;
}

void ap_screen_to_annexb(uint8_t *data, size_t len)
{
    static const uint8_t start_code[4] = {0, 0, 0, 1};
    if (len < 4 || memcmp(data, start_code, 4) == 0)
        return;
    /* Only rewrite when the lengths tile the buffer exactly; anything else is
     * passed through untouched, as ScreenCodec does. */
    size_t pos = 0;
    while (pos + 4 <= len) {
        uint32_t nal = be32(data + pos);
        if (nal == 0 || nal > len - pos - 4)
            return;
        pos += 4 + nal;
    }
    if (pos != len)
        return;
    for (pos = 0; pos + 4 <= len;) {
        uint32_t nal = be32(data + pos);
        memcpy(data + pos, start_code, 4);
        pos += 4 + nal;
    }
}

/* Reads exactly len bytes, giving up when the stream is closed or (on the main
 * screen stream when wireless screen_idle_timeout_ms > 0) when no bytes arrive
 * for screen_idle_timeout_ms. */
static bool read_full(struct ap_screen *sc, uint8_t *buf, size_t len, uint64_t *last_rx_ns,
                      const char **reason)
{
    int idle_ms = sc->type == AIRPLAY_STREAM_MAIN_SCREEN
                      ? sc->session->server->cfg.screen_idle_timeout_ms
                      : 0;
    size_t got = 0;
    while (got < len) {
        if (atomic_load(&sc->closed))
            return false;
        int n = ap_net_recv(sc->fd, buf + got, len - got, AP_POLL_MS);
        if (n == AP_NET_CLOSED)
            return false;
        if (n == AP_NET_TIMEOUT) {
            if (atomic_load(&sc->session->screen_taken)) {
                *last_rx_ns = ap_monotonic_ns();
            } else if (idle_ms > 0 &&
                       ap_monotonic_ns() - *last_rx_ns >= (uint64_t)idle_ms * 1000000ull) {
                if (reason)
                    *reason = "idle timeout";
                return false;
            }
            continue;
        }
        *last_rx_ns = ap_monotonic_ns();
        got += (size_t)n;
    }
    return true;
}

static void handle_config(struct ap_screen *sc, const uint8_t *body, size_t len)
{
    struct airplay_server *server = sc->session->server;
    /* Car test: when CarPlay's screen comes back after mirroring, the phone first sends a codec packet with no body,
     * then the avcC ~130 ms later. An empty one names no codec: not passed on (it would read as H.265). */
    if (len == 0) {
        LOGI(TAG, "video codec config type=%d with no body: no codec named, the next one is waited for", sc->type);
        return;
    }
    enum airplay_video_codec codec = AIRPLAY_VIDEO_H265;
    const uint8_t *record = body;
    size_t record_len = len;
    bool boxed = false;

    /* Usually the body carries a sample-description fragment; the decoder
     * record follows the 'avcC' or 'hvcC' tag. */
    for (size_t i = 4; i + 4 <= len && !boxed; i++) {
        if (memcmp(body + i, "avcC", 4) == 0 || memcmp(body + i, "hvcC", 4) == 0) {
            codec = body[i] == 'a' ? AIRPLAY_VIDEO_H264 : AIRPLAY_VIDEO_H265;
            record = body + i + 4;
            record_len = len - i - 4;
            boxed = true;
        }
    }
    /* Otherwise a bare record: avcC if it has an SPS (NAL type 7) where one belongs. */
    if (!boxed && len >= 9 && (body[5] & 0x1F) >= 1 &&
        (size_t)((body[6] << 8) | body[7]) + 8 <= len && (body[8] & 0x1F) == 7)
        codec = AIRPLAY_VIDEO_H264;

    LOGI(TAG, "video codec config type=%d codec=%s body=%zu record=%zu", sc->type,
         codec == AIRPLAY_VIDEO_H264 ? "H264" : "H265", len, record_len);
    cp_log_hex(CP_LOG_DEBUG, TAG, "video config record", record, record_len, 96);
    if (server->cb.video_config)
        server->cb.video_config(server->user, sc->type, codec, record, record_len);
}

static void timing_log(struct ap_screen *sc, uint64_t now)
{
    struct screen_timing *t = &sc->t;
    uint64_t cpu = ap_thread_cpu_us();
    double secs = (double)(now - t->start_ns) / 1e9;
    char lat[96] = "phone clock not synchronised";
    if (t->lat_n)
        snprintf(lat, sizeof(lat), "%.1f avg, %.1f..%.1f ms", t->lat_sum / t->lat_n / 1e6,
                 (double)t->lat_min / 1e6, (double)t->lat_max / 1e6);
    LOGI(TAG, "timing screen %.1f s: %u frames %llu KB (max %u KB), gap max %u ms | header->body "
              "%.1f/%.1f ms, decrypt %.1f/%.1f ms, to ring %.1f/%.1f ms, header->ring max %.1f ms "
              "(avg/max) | arrival - sender time %s | cpu %llu ms (%.1f%%), prio %d",
         secs, t->frames, t->bytes / 1024, t->max_bytes / 1024, t->gap_max_us / 1000,
         AP_STAT_AVG_MS(t->body), AP_STAT_MAX_MS(t->body), AP_STAT_AVG_MS(t->decrypt),
         AP_STAT_MAX_MS(t->decrypt), AP_STAT_AVG_MS(t->deliver), AP_STAT_MAX_MS(t->deliver),
         AP_STAT_MAX_MS(t->total), lat, (unsigned long long)(cpu - t->cpu0_us) / 1000,
         secs > 0 ? (double)(cpu - t->cpu0_us) / 1e4 / secs : 0.0, ap_thread_prio());
    memset(t, 0, sizeof(*t));
    t->start_ns = now;
    t->cpu0_us = cpu;
}

/* A knob-latency sample waits for a frame (input_latency.h): this one's arrival, and its sender time put on our
 * clock with ap_ntp's offset (as "arrival - sender time" in the timing line). Only while il_rx_wait. */
static void latency_frame(struct ap_screen *sc, const uint8_t *header, uint64_t body_ns)
{
    uint64_t arrival_ns = body_ns ? body_ns : ap_monotonic_ns();
    int synced = 0;
    int64_t sender_us = 0;
    if (sc->session->ntp) {
        uint64_t mono = ap_monotonic_ns();
        int64_t offset = ap_ntp_now_ns(sc->session->ntp, &synced) - (int64_t)mono;
        int64_t lat = ap_screen_latency_ns((int64_t)arrival_ns + offset, ap_screen_sender_ns(header));
        sender_us = ((int64_t)arrival_ns - lat) / 1000;
    }
    il_frame(arrival_ns / 1000u, synced, sender_us);
}

static void handle_frame(struct ap_screen *sc, const uint8_t *header, uint8_t *body, size_t len,
                         uint64_t hdr_ns, uint64_t body_ns)
{
    struct airplay_server *server = sc->session->server;
    struct screen_timing *t = &sc->t;
    uint64_t dec_ns, done_ns;
    size_t plain = len;
    if (il_rx_wait && sc->type == AIRPLAY_STREAM_MAIN_SCREEN)
        latency_frame(sc, header, body_ns);
    if (len >= AP_TAG_LEN && server->cb.video_wanted && !server->cb.video_wanted(server->user, sc->type)) {
        /* Nobody shows it: skip ChaCha20-Poly1305 decryption to save SH4 CPU;
         * the nonce is the frame counter, so subsequent frames open as before. */
        if (sc->unwanted_run++ == 0)
            LOGI(TAG, "video not wanted (no video route): frames dropped without decrypting them from frame %llu",
                 (unsigned long long)sc->frame_counter);
        sc->unwanted++;
        sc->frame_counter++;
        return;
    }
    if (sc->unwanted_run) {
        LOGI(TAG, "video wanted again: %llu frames were dropped without decrypting them (%llu in this stream)",
             (unsigned long long)sc->unwanted_run, (unsigned long long)sc->unwanted);
        sc->unwanted_run = 0;
    }
    if (len >= AP_TAG_LEN) {
        uint8_t nonce[AP_NONCE_LEN];
        ap_nonce64(nonce, sc->frame_counter);
        if (ap_chacha_open(sc->key, nonce, header, HEADER_LEN, body, len, body) != 0) {
            /* The counter is implicit, so one bad frame desynchronises all that
             * follow; DiPlay drops the stream and so do we. */
            LOGE(TAG, "video frame %llu failed to decrypt (sealed %zu bytes)",
                 (unsigned long long)sc->frame_counter, len);
            ap_session_kill(sc->session, "screen stream decrypt failed");
            atomic_store(&sc->closed, true);
            return;
        }
        sc->frame_counter++;
        plain = len - AP_TAG_LEN;
    }
    if (sc->frames++ == 0) {
        LOGI(TAG, "video first decrypted frame sealed=%zu plain=%zu", len, plain);
        cp_log_hex(CP_LOG_INFO, TAG, "video first frame head", body, plain, 16);
    }
    if (!server->cfg.video_length4)
        ap_screen_to_annexb(body, plain);
    if (!CP_LOG_ON(CP_LOG_INFO)) {
        /* logging off: the timing below only feeds the 5 s timing line */
        if (server->cb.video_frame)
            server->cb.video_frame(server->user, sc->type, body, plain, ap_screen_sender_ns(header));
        return;
    }
    dec_ns = ap_monotonic_ns();
    if (server->cb.video_frame)
        server->cb.video_frame(server->user, sc->type, body, plain, ap_screen_sender_ns(header));
    done_ns = ap_monotonic_ns();

    if (!t->start_ns) {
        t->start_ns = hdr_ns;
        t->cpu0_us = ap_thread_cpu_us();
    }
    if (t->last_hdr_ns && hdr_ns - t->last_hdr_ns > t->gap_max_us * 1000ull)
        t->gap_max_us = (unsigned)((hdr_ns - t->last_hdr_ns) / 1000u);
    t->last_hdr_ns = hdr_ns;
    t->frames++;
    t->bytes += len;
    if (len > t->max_bytes)
        t->max_bytes = (unsigned)len;
    ap_stat_add(&t->body, (body_ns - hdr_ns) / 1000u);
    ap_stat_add(&t->decrypt, (dec_ns - body_ns) / 1000u);
    ap_stat_add(&t->deliver, (done_ns - dec_ns) / 1000u);
    ap_stat_add(&t->total, (done_ns - hdr_ns) / 1000u);
    if (sc->session->ntp) {
        int synced = 0;
        int64_t now = ap_ntp_now_ns(sc->session->ntp, &synced);
        int64_t lat =
            ap_screen_latency_ns(now - (int64_t)(done_ns - body_ns), ap_screen_sender_ns(header));
        if (synced) {
            if (!t->lat_n || lat < t->lat_min)
                t->lat_min = lat;
            if (!t->lat_n || lat > t->lat_max)
                t->lat_max = lat;
            t->lat_sum += (double)lat;
            t->lat_n++;
        }
    }
    if (done_ns - t->start_ns >= AP_TIMING_WINDOW_NS)
        timing_log(sc, done_ns);
}

static void *screen_main(void *arg)
{
    struct ap_screen *sc = arg;
    struct ap_addr peer;
    /* 4-byte aligned so ap_poly1305_sh4.S takes its word-load fast path on AAD. */
    uint32_t header_words[HEADER_LEN / 4];
    uint8_t *header = (uint8_t *)header_words;
    uint8_t *body = NULL;
    size_t cap = 0;
    const char *reason = "peer EOF";

    int fd = AP_NET_ACCEPT_TIMEOUT;
    while (!atomic_load(&sc->closed) && fd == AP_NET_ACCEPT_TIMEOUT)
        fd = ap_net_accept(sc->listen_fd, AP_POLL_MS, &peer);
    if (fd < 0)
        return NULL;
    sc->fd = fd;
    ap_net_tcp_tune(fd);
    LOGI(TAG, "screen stream type=%d connected", sc->type);
    uint64_t last_rx_ns = ap_monotonic_ns();

    while (!atomic_load(&sc->closed)) {
        if (!read_full(sc, header, HEADER_LEN, &last_rx_ns, &reason))
            break;
        uint64_t hdr_ns = CP_LOG_ON(CP_LOG_INFO) ? ap_monotonic_ns() : 0;   /* timing line only */
        size_t len = (size_t)header[0] | ((size_t)header[1] << 8) | ((size_t)header[2] << 16) |
                     ((size_t)header[3] << 24);
        if (len > MAX_BODY) {
            reason = "oversized packet";
            break;
        }
        if (len > cap) {
            uint8_t *grown = realloc(body, len);
            if (!grown) {
                reason = "out of memory";
                break;
            }
            body = grown;
            cap = len;
        }
        if (!read_full(sc, body, len, &last_rx_ns, &reason))
            break;
        int opcode = header[4];
        if (opcode == OP_VIDEO_CONFIG) {
            handle_config(sc, body, len);
        } else if (opcode == OP_VIDEO_FRAME) {
            handle_frame(sc, header, body, len, hdr_ns, hdr_ns ? ap_monotonic_ns() : 0);
        } else {
            LOGD(TAG, "screen packet opcode=%d body=%zu ignored", opcode, len);
            cp_log_hex(CP_LOG_TRACE, TAG, "screen packet header", header, HEADER_LEN, HEADER_LEN);
        }
    }
    free(body);
    if (!atomic_load(&sc->closed)) {
        if (sc->type == AIRPLAY_STREAM_MAIN_SCREEN && atomic_load(&sc->session->screen_taken) &&
            strcmp(reason, "peer EOF") == 0) {
            atomic_store(&sc->session->screen_open, false);
            LOGI(TAG, "screen stream type=%d closed by peer while Main Screen is taken (frames=%llu)",
                 sc->type, (unsigned long long)sc->frames);
        } else {
            LOGW(TAG, "screen stream ended type=%d reason=%s frames=%llu", sc->type, reason,
                 (unsigned long long)sc->frames);
            /* The phone only drops the main screen stream when the session is
             * over. The session carries on without the cluster. */
            if (sc->type == AIRPLAY_STREAM_MAIN_SCREEN) {
                atomic_store(&sc->session->screen_open, false);
                ap_session_kill(sc->session, "screen stream ended");
            }
        }
    }
    return NULL;
}

struct ap_screen *ap_screen_open(struct ap_session *s, int type, const uint8_t key[32], int *port)
{
    struct ap_screen *sc = calloc(1, sizeof(*sc));
    if (!sc)
        return NULL;
    sc->session = s;
    sc->type = type;
    sc->fd = -1;
    memcpy(sc->key, key, 32);
    sc->listen_fd = ap_net_tcp_listen(s->server->cfg.listen_address, 0, port);
    if (sc->listen_fd < 0 || pthread_create(&sc->thread, NULL, screen_main, sc) != 0) {
        ap_net_close(sc->listen_fd);
        free(sc);
        return NULL;
    }
    return sc;
}

void ap_screen_close(struct ap_screen *sc)
{
    if (!sc)
        return;
    atomic_store(&sc->closed, true);
    pthread_join(sc->thread, NULL);
    ap_net_close(sc->fd);
    ap_net_close(sc->listen_fd);
    LOGI(TAG, "screen stream type=%d closed after %llu frames", sc->type,
         (unsigned long long)sc->frames);
    free(sc);
}
