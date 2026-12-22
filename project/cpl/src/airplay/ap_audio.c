/*
 * Real-time audio streams (types 100, 101, 102), following DiPlay's AudioStream,
 * the audio half of CarPlayMediaEngine, and MicrophonePacketizer.
 *
 * Each stream gets two UDP sockets. On the data socket the phone sends
 *
 *   12-byte RTP header | ChaCha20-Poly1305 ciphertext | 16-byte tag | 8-byte nonce
 *
 * sealed with the stream key, nonce = 4 zero bytes + the trailing 8, AAD = RTP
 * timestamp and SSRC (header bytes 4..11). The control socket only has to
 * exist; whatever arrives there is discarded. AAC-LC and Opus go through a reorder
 * buffer (ap_reorder.h): their decoders need the units in sequence order, and
 * over Wi-Fi they do not arrive so. AAC-LC whose SETUP audioLatencyMs is more than
 * the output's buffer (stream 102 over Wi-Fi asks 1000) then waits in the playout
 * hold (ap_reorder.h) and goes on at its RTP time: over Wi-Fi it comes in bursts.
 * The microphone uplink sends the same packet layout the other way, to the port
 * the phone named in SETUP.
 */
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ap_internal.h"
#include "ap_reorder.h"

#define TAG "ap-audio"

#define RTP_HEADER_LEN 12
#define NONCE_TAIL_LEN 8
#define MIN_PACKET (RTP_HEADER_LEN + AP_TAG_LEN + NONCE_TAIL_LEN)
#define RECEIVE_BUFFER_BYTES 524288
#define FIRST_PACKET_LOG_COUNT 3
#define PACKET_LOG_INTERVAL 1000
/* A missing AAC-LC packet is waited for this long. Less than the output's 300 ms buffer (cpl_paths.h
 * CPL_DRA300_MS), which plays on meanwhile; the NBT project saw packets come 6..76 ms late. */
#define REORDER_WAIT_MS 120
/* ... and an Opus one this long: a call should not lag (voice_qnx.c prebuffers 350 ms before a device opens, but
 * not again once it plays). Then it is filled in (voice_stream_lost). */
#define REORDER_WAIT_OPUS_MS 60
/* Lost packets of a held stream (ap_playout) are asked for again, over the control ports, with AirPlay's retransmit
 * request (as shairport-sync's rtp_request_resend): 80 d5, length 1, the first sequence number, how many. The phone
 * answers with 80 d6, 2 bytes, and the packet as it was. The hold gives the time: in the car units came 570 ms or
 * more before their release, so a missing one can be waited for longer than without it. Only once the phone has
 * answered: until then a gap is waited for REORDER_WAIT_MS, so with a phone that never does nothing changes. */
#define RESEND_WAIT_MS 400
#define RESEND_AGAIN_MS 80             /* asked for again after this long without an answer */
#define RESEND_ASKS 4                  /* at most this often for one packet */
#define RESEND_POLL_MS 10              /* the control port is looked at this often while an answer is awaited */
#define RESEND_GIVE_UP 50              /* requests without any answer so far: this phone does not do it */
#define RTCP_RESEND_REQUEST 0x55
#define RTCP_RESEND_REPLY 0x56
#define RTCP_HEADER_LEN 4
/* What the hold leaves to the output when airplay_config.buffered_lead_ms is 0 (cpl_paths.h CPL_HOLD_OUT_MS). */
#define OUTPUT_BUFFER_MS 200
/* An AAC-LC stream is held (ap_playout) when its audioLatencyMs leaves at least this much over the output's
 * buffer. Over the cable there is no AAC; LPCM is never held. */
#define HOLD_MIN_MS 100

struct ap_audio {
    struct ap_session *session;
    int type;
    char audio_type[32];
    struct airplay_audio_format fmt;
    uint8_t key[32];
    uint64_t connection_id;
    int data_fd, control_fd;
    pthread_t data_thread, control_thread;
    bool control_started;
    atomic_bool closed;
    unsigned decrypted, auth_failures;
    unsigned unwanted, unwanted_run;   /* dropped undecrypted (audio_wanted 0): in all, in the current run */
    struct ap_reorder *reorder;        /* AAC-LC and Opus, data thread */
    struct ap_playout *hold;           /* AAC-LC with a long audioLatencyMs, after reorder; data thread */
    unsigned out_ms;                   /* the output's own buffer */
    /* Asking for lost packets again; data thread (which then reads control_fd, there is no control thread). */
    bool resend, resend_off;           /* resend_off: no more requests, the phone does not answer */
    struct ap_addr resend_peer;        /* the phone's controlPort */
    unsigned long resend_requests, resend_asked, resend_replies, resend_used;
    struct ap_stat released;           /* hold: decode and FIFO time of each unit it hands on (log on) */

    /* For /feedback: where playback started, to estimate the current sample. */
    pthread_mutex_t lock;
    bool started;
    uint32_t first_sample;
    uint64_t origin_ns;

    bool mic;
    int mic_fd;
    struct ap_addr mic_peer;
    uint8_t mic_key[32];
    uint16_t mic_sequence;
    uint32_t mic_timestamp;
    uint64_t mic_nonce;
};

/* Per-packet timing of one data thread over one window, logged at INFO every
 * AP_TIMING_WINDOW_NS.
 * "jitter" is arrival time minus the RTP timestamp's media time, relative to
 * the smallest such value in the window: how far packets arrive behind the
 * best one (phone pacing, USB, lwIP, this thread's wake-up together). */
struct audio_timing {
    uint64_t start_ns, last_ns, cpu0_us;
    unsigned packets, lost, gap_max_us;
    unsigned long long bytes;
    uint16_t next_seq;
    bool have_seq, have_ref;
    uint32_t ref_sample;
    uint64_t ref_ns;
    int64_t skew_min, skew_max, skew_sum;
    struct ap_stat decrypt, deliver;
};

static void audio_timing_log(struct ap_audio *a, struct audio_timing *t, uint64_t now)
{
    uint64_t cpu = ap_thread_cpu_us();
    double secs = (double)(now - t->start_ns) / 1e9;
    LOGI(TAG, "timing audio type=%d %.1f s: %u packets %llu KB, %u lost, gap max %u ms | jitter "
              "avg %.1f max %.1f ms (arrival - RTP time, min moved %+.1f ms) | decrypt %.2f/%.2f ms, "
              "to ring %.2f/%.2f ms (avg/max) | cpu %llu ms (%.1f%%), prio %d",
         a->type, secs, t->packets, t->bytes / 1024, t->lost, t->gap_max_us / 1000,
         t->packets ? (double)(t->skew_sum / t->packets - t->skew_min) / 1e6 : 0.0,
         (double)(t->skew_max - t->skew_min) / 1e6, (double)t->skew_min / 1e6,
         AP_STAT_AVG_MS(t->decrypt), AP_STAT_MAX_MS(t->decrypt), AP_STAT_AVG_MS(t->deliver),
         AP_STAT_MAX_MS(t->deliver), (unsigned long long)(cpu - t->cpu0_us) / 1000,
         secs > 0 ? (double)(cpu - t->cpu0_us) / 1e4 / secs : 0.0, ap_thread_prio());
    if (a->hold) {
        struct ap_playout_window w;
        const struct ap_playout_stats *st = ap_playout_stats(a->hold);
        ap_playout_window(a->hold, &w);
        LOGI(TAG, "timing hold type=%d: lead %u ms, %lu units came %.1f..%.1f ms before their release time "
                  "(- late), at most %u held (%u ms), schedule moved %+.1f ms (drift) | so far %lu released, %lu "
                  "late within the output's %u ms, %lu past it, %lu runs | decode + FIFO %.2f/%.2f ms (avg/max)",
             a->type, w.lead_ms, w.units, w.units ? (double)w.wait_min_ns / 1e6 : 0.0,
             w.units ? (double)w.wait_max_ns / 1e6 : 0.0, w.held_max,
             (unsigned)((uint64_t)w.held_max * (unsigned)a->fmt.samples_per_frame * 1000u /
                        (unsigned)(a->fmt.sample_rate > 0 ? a->fmt.sample_rate : 48000)),
             (double)w.tracked_ns / 1e6, st->released, st->late, a->out_ms, st->reanchors, st->runs,
             AP_STAT_AVG_MS(a->released), AP_STAT_MAX_MS(a->released));
        memset(&a->released, 0, sizeof(a->released));
    }
    /* The reference stays: "min moved" then shows drift between the phone's
     * sample clock and ours from one window to the next. */
    t->start_ns = now;
    t->cpu0_us = cpu;
    t->packets = t->lost = t->gap_max_us = 0;
    t->bytes = 0;
    t->skew_sum = 0;
    memset(&t->decrypt, 0, sizeof(t->decrypt));
    memset(&t->deliver, 0, sizeof(t->deliver));
}

static void audio_timing_add(struct ap_audio *a, struct audio_timing *t, uint64_t rx_ns,
                             uint64_t dec_ns, uint64_t done_ns, uint32_t sample, uint16_t seq,
                             size_t bytes)
{
    int64_t skew;
    if (!t->start_ns) {
        t->start_ns = rx_ns;
        t->cpu0_us = ap_thread_cpu_us();
    }
    if (!t->have_ref || a->fmt.sample_rate <= 0) {
        t->have_ref = true;
        t->ref_sample = sample;
        t->ref_ns = rx_ns;
    }
    /* uint32 difference: right across the timestamp's wrap. */
    skew = (int64_t)(rx_ns - t->ref_ns) -
           (int64_t)((uint64_t)(uint32_t)(sample - t->ref_sample) * 1000000000ull /
                     (uint64_t)(a->fmt.sample_rate > 0 ? a->fmt.sample_rate : 48000));
    if (!t->packets || skew < t->skew_min)
        t->skew_min = skew;
    if (!t->packets || skew > t->skew_max)
        t->skew_max = skew;
    t->skew_sum += skew;
    if (t->have_seq && (uint16_t)(seq - t->next_seq) >= 0x8000u) {
        if (t->lost)
            t->lost--;                 /* out of order: counted as lost when a later one came */
    } else {
        if (t->have_seq)
            t->lost += (uint16_t)(seq - t->next_seq);
        t->next_seq = (uint16_t)(seq + 1);
        t->have_seq = true;
    }
    if (t->last_ns && rx_ns - t->last_ns > t->gap_max_us * 1000ull)
        t->gap_max_us = (unsigned)((rx_ns - t->last_ns) / 1000u);
    t->last_ns = rx_ns;
    t->packets++;
    t->bytes += bytes;
    ap_stat_add(&t->decrypt, (dec_ns - rx_ns) / 1000u);
    ap_stat_add(&t->deliver, (done_ns - dec_ns) / 1000u);
    if (done_ns - t->start_ns >= AP_TIMING_WINDOW_NS)
        audio_timing_log(a, t, done_ns);
}

/* ap_reorder's output, or every packet of a stream without one. */
static void deliver_packet(void *user, const uint8_t *data, size_t len, uint32_t sample,
                           uint16_t sequence)
{
    struct ap_audio *a = user;
    struct airplay_server *server = a->session->server;
    if (server->cb.audio_packet)
        server->cb.audio_packet(server->user, a->type, data, len, sample, sequence);
}

static void report_lost(void *user, uint16_t sequence, unsigned count)
{
    struct ap_audio *a = user;
    struct airplay_server *server = a->session->server;
    unsigned long lost = ap_reorder_stats(a->reorder)->lost;
    if (lost == count || lost % 100 < count)
        LOGW(TAG, "audio stream type=%d %u packets lost from seq %u (%lu so far)", a->type, count,
             sequence, lost);
    if (server->cb.audio_lost)
        server->cb.audio_lost(server->user, a->type, count);
}

static const struct ap_reorder_ops REORDER_OPS = {deliver_packet, report_lost};

/* The playout hold's output: as deliver_packet, timed for the hold's timing line. */
static void deliver_held(void *user, const uint8_t *data, size_t len, uint32_t sample, uint16_t sequence)
{
    struct ap_audio *a = user;
    const uint64_t t0 = CP_LOG_ON(CP_LOG_INFO) ? ap_monotonic_ns() : 0;
    deliver_packet(a, data, len, sample, sequence);
    if (t0)
        ap_stat_add(&a->released, (ap_monotonic_ns() - t0) / 1000u);
}

static const struct ap_reorder_ops HOLD_OPS = {deliver_held, report_lost};

/* ap_reorder's output when the stream is held: into the hold, in order, lost ones in their place. */
static void to_hold(void *user, const uint8_t *data, size_t len, uint32_t sample, uint16_t sequence)
{
    struct ap_audio *a = user;
    ap_playout_put(a->hold, sequence, sample, data, len, ap_monotonic_ns());
}

static void to_hold_lost(void *user, uint16_t sequence, unsigned count)
{
    struct ap_audio *a = user;
    ap_playout_lost(a->hold, sequence, count, ap_monotonic_ns());
}

static const struct ap_reorder_ops REORDER_TO_HOLD_OPS = {to_hold, to_hold_lost};

/* One RTP packet of the data port, or (timing NULL) one the phone sent again: opened and handed on. buf is word
 * aligned. False if it was dropped. */
static bool take_packet(struct ap_audio *a, uint8_t *buf, int n, struct audio_timing *timing)
{
    struct airplay_server *server = a->session->server;
    /* the per-packet timing only feeds the 5 s timing line: nothing of it with logging off */
    const int timing_on = CP_LOG_ON(CP_LOG_INFO);
    uint64_t rx_ns = timing_on ? ap_monotonic_ns() : 0;
    uint8_t nonce[AP_NONCE_LEN] = {0};
    size_t sealed = (size_t)n - RTP_HEADER_LEN - NONCE_TAIL_LEN;
    memcpy(nonce + 4, buf + n - NONCE_TAIL_LEN, NONCE_TAIL_LEN);
    uint32_t sample = ((uint32_t)buf[4] << 24) | ((uint32_t)buf[5] << 16) |
                      ((uint32_t)buf[6] << 8) | buf[7];
    uint16_t sequence = (uint16_t)((buf[2] << 8) | buf[3]);
    uint8_t *payload = buf + RTP_HEADER_LEN;
    if (server->cb.audio_wanted && !server->cb.audio_wanted(server->user, a->type)) {
        /* Nobody plays it (cicplay: media without the route): the open is skipped. Each packet
         * carries its own nonce, so the next wanted one opens as before. Leave started/timing
         * untouched so unauthenticated packets cannot fix /feedback's origin or dilute the
         * decrypt average. */
        if (a->unwanted_run++ == 0) {
            LOGI(TAG, "audio stream type=%d not wanted: packets dropped without decrypting them "
                      "from seq %u", a->type, sequence);
            if (a->reorder)
                ap_reorder_reset(a->reorder);
            if (a->hold)
                ap_playout_reset(a->hold);
        }
        a->unwanted++;
        return false;
    }
    if (a->unwanted_run) {
        LOGI(TAG, "audio stream type=%d wanted again: %u packets were dropped without decrypting "
                  "them (%u in this stream)", a->type, a->unwanted_run, a->unwanted);
        a->unwanted_run = 0;
    }
    if (ap_chacha_open(a->key, nonce, buf + 4, 8, payload, sealed, payload) != 0) {
        if (a->auth_failures++ == 0) {
            LOGW(TAG, "audio stream type=%d first decrypt failure", a->type);
            cp_log_hex(CP_LOG_WARN, TAG, "audio wire packet", buf, (size_t)n, 64);
        }
        return false;
    }
    size_t len = sealed - AP_TAG_LEN;
    a->decrypted++;
    if (a->decrypted <= FIRST_PACKET_LOG_COUNT) {
        LOGI(TAG, "audio stream type=%d packet=%u seq=%u sample=%u wireBytes=%d payloadBytes=%zu",
             a->type, a->decrypted, sequence, sample, n, len);
        cp_log_hex(CP_LOG_DEBUG, TAG, "audio payload head", payload, len, 16);
    } else if (a->decrypted % PACKET_LOG_INTERVAL == 0) {
        LOGD(TAG, "audio stream type=%d decrypted=%u authFailures=%u", a->type, a->decrypted,
             a->auth_failures);
    }
    pthread_mutex_lock(&a->lock);
    if (!a->started) {
        a->started = true;
        a->first_sample = sample;
        a->origin_ns = ap_monotonic_ns();
    }
    pthread_mutex_unlock(&a->lock);
    uint64_t dec_ns = timing_on ? ap_monotonic_ns() : 0;
    if (a->reorder)
        ap_reorder_put(a->reorder, sequence, sample, payload, len, ap_monotonic_ns());
    else
        deliver_packet(a, payload, len, sample, sequence);
    if (timing_on && timing)
        audio_timing_add(a, timing, rx_ns, dec_ns, ap_monotonic_ns(), sample, sequence, (size_t)n);
    return true;
}

/* Asks the phone for the packets that are missing. */
static void resend_ask(struct ap_audio *a)
{
    uint16_t seq;
    unsigned n;
    if (a->resend_off)
        return;
    if (a->resend_requests >= RESEND_GIVE_UP && !a->resend_replies) {
        LOGW(TAG, "[ap-audio.resend_no_answer] audio stream type=%d: %lu requests for lost packets and no answer: no more "
                  "are sent", a->type, a->resend_requests);
        a->resend_off = true;
        return;
    }
    while ((n = ap_reorder_missing(a->reorder, ap_monotonic_ns(), RESEND_AGAIN_MS, RESEND_ASKS, &seq)) > 0) {
        const uint8_t req[8] = {0x80, 0x80 | RTCP_RESEND_REQUEST, 0, 1, (uint8_t)(seq >> 8), (uint8_t)seq,
                                (uint8_t)(n >> 8), (uint8_t)n};
        a->resend_requests++;
        a->resend_asked += n;
        if (a->resend_requests <= FIRST_PACKET_LOG_COUNT)
            LOGI(TAG, "audio stream type=%d %u packets missing from seq %u: asking for them again", a->type, n, seq);
        if (ap_net_sendto(a->control_fd, req, sizeof(req), &a->resend_peer) != 0 && a->resend_requests == 1)
            LOGW(TAG, "audio stream type=%d resend request not sent", a->type);
    }
}

/* Reads what came to the control port: packets sent again go the way of the others, the rest (sync) is dropped. */
static void resend_take(struct ap_audio *a)
{
    uint8_t buf[4096] __attribute__((aligned(4)));
    int n;
    while ((n = ap_net_recvfrom(a->control_fd, buf, sizeof(buf), 0, NULL)) > 0) {
        if ((buf[1] & 0x7f) != RTCP_RESEND_REPLY || n < RTCP_HEADER_LEN + MIN_PACKET)
            continue;                  /* an answer without a packet: the phone no longer has it */
        if (a->resend_replies++ == 0) {
            ap_reorder_set_wait(a->reorder, RESEND_WAIT_MS);
            LOGI(TAG, "audio stream type=%d the phone sends lost packets again: %d bytes; a gap is waited for %d ms now",
                 a->type, n, RESEND_WAIT_MS);
            cp_log_hex(CP_LOG_DEBUG, TAG, "audio resend reply", buf, (size_t)n, 32);
        }
        /* Only one that is still missing: a second answer, or one from before a pause, is not opened. */
        if (ap_reorder_awaits(a->reorder, (uint16_t)((buf[RTCP_HEADER_LEN + 2] << 8) | buf[RTCP_HEADER_LEN + 3])) &&
            take_packet(a, buf + RTCP_HEADER_LEN, n - RTCP_HEADER_LEN, NULL))
            a->resend_used++;
    }
}

static void *data_main(void *arg)
{
    struct ap_audio *a = arg;
    struct audio_timing timing;
    /* Word aligned: the AAD (buf + 4) and the sealed payload (buf + 12) take the
     * aligned fast paths of ap_chacha_aead.c. */
    uint8_t buf[4096] __attribute__((aligned(4)));
    memset(&timing, 0, sizeof(timing));
    while (!atomic_load(&a->closed)) {
        int wait_ms = a->reorder ? ap_reorder_poll(a->reorder, ap_monotonic_ns()) : -1;
        const bool gap = wait_ms >= 0;
        if (a->hold) {
            int64_t due = ap_playout_poll(a->hold, ap_monotonic_ns());
            if (due >= 0) {
                int due_ms = (int)((due + 999999) / 1000000);
                if (due_ms < 1)
                    due_ms = 1;
                if (wait_ms < 0 || due_ms < wait_ms)
                    wait_ms = due_ms;
            }
        }
        if (a->resend) {
            if (gap)
                resend_ask(a);
            resend_take(a);
            /* behind a gap an answer may come any time */
            if (gap && !a->resend_off && wait_ms > RESEND_POLL_MS)
                wait_ms = RESEND_POLL_MS;
        }
        int n = ap_net_recvfrom(a->data_fd, buf, sizeof(buf),
                                wait_ms > 0 && wait_ms < AP_POLL_MS ? wait_ms : AP_POLL_MS, NULL);
        if (n == AP_NET_CLOSED)
            break;
        if (n == AP_NET_TIMEOUT)
            continue;
        if (n < MIN_PACKET) {
            LOGW(TAG, "audio stream type=%d short packet bytes=%d", a->type, n);
            continue;
        }
        take_packet(a, buf, n, &timing);
    }
    return NULL;
}

/* Not for a stream with resend: its data thread reads the control port. */
static void *control_main(void *arg)
{
    struct ap_audio *a = arg;
    uint8_t buf[4096];
    unsigned seen = 0;
    while (!atomic_load(&a->closed)) {
        int n = ap_net_recvfrom(a->control_fd, buf, sizeof(buf), AP_POLL_MS, NULL);
        if (n == AP_NET_CLOSED)
            break;
        /* DiPlay ignores these (retransmit and sync packets). Show the first
         * few so their shape is known if they ever need handling. */
        if (n > 0 && seen++ < 3)
            cp_log_hex(CP_LOG_DEBUG, TAG, "audio control packet (ignored)", buf, (size_t)n, 32);
    }
    return NULL;
}

static void lower(char *dst, size_t dst_len, const char *src)
{
    size_t i = 0;
    for (; src[i] && i + 1 < dst_len; i++)
        dst[i] = (char)tolower((unsigned char)src[i]);
    dst[i] = 0;
}

static const char *codec_name(enum airplay_audio_codec codec)
{
    return codec == AIRPLAY_AUDIO_AAC_LC ? "AAC_LC" : codec == AIRPLAY_AUDIO_OPUS ? "OPUS" : "LPCM";
}

static bool audio_type_allows_mic(const char *audio_type)
{
    return strcmp(audio_type, "telephony") == 0 ||
           strcmp(audio_type, "speechrecognition") == 0 ||
           strcmp(audio_type, "default") == 0 ||
           strcmp(audio_type, "compatibility") == 0;
}

/* The uplink exists for main audio types advertised with audioInputFormats
 * (telephony, speechRecognition, default, compatibility), when the phone gave
 * us a port to send to and did not set input=false. */
static void setup_mic(struct ap_audio *a, const struct ap_pl *request)
{
    struct ap_session *s = a->session;
    const struct ap_pl *inp;
    uint64_t port = 0;
    if (!s->server->cfg.microphone || a->type != AIRPLAY_STREAM_MAIN_AUDIO ||
        !audio_type_allows_mic(a->audio_type))
        return;
    inp = ap_pl_get(request, "input");
    if (inp && inp->type == AP_PL_BOOL && !inp->b)
        return;
    if (!ap_pl_get_uint(request, "dataPort", &port) || port < 1 || port > 65535)
        return;
    if (ap_session_stream_key(s, a->connection_id, "DataStream-Input-Encryption-Key",
                              a->mic_key) != 0)
        return;
    a->mic_fd = ap_net_udp_open(s->server->cfg.listen_address, NULL);
    if (a->mic_fd < 0)
        return;
    a->mic_peer = s->peer;
    ap_addr_set_port(&a->mic_peer, (int)port);
    a->mic = true;
    LOGI(TAG, "microphone uplink type=%d audioType=%s codec=%s rate=%d channels=%d peerPort=%d",
         a->type, a->audio_type, codec_name(a->fmt.codec), a->fmt.sample_rate, a->fmt.channels,
         (int)port);
}

struct ap_audio *ap_audio_open(struct ap_session *s, int type, const struct ap_pl *request,
                               struct ap_pl **reply)
{
    struct airplay_server *server = s->server;
    uint64_t connection_id = 0, bits = 0, latency = 0;
    int data_port = 0, control_port = 0;
    *reply = NULL;

    /* The key is bound to streamConnectionID; without one there is no key. */
    if (!ap_pl_get_uint(request, "streamConnectionID", &connection_id)) {
        LOGW(TAG, "audio stream type=%d has no streamConnectionID; declined", type);
        return NULL;
    }
    struct ap_audio *a = calloc(1, sizeof(*a));
    if (!a)
        return NULL;
    a->session = s;
    a->type = type;
    a->connection_id = connection_id;
    a->data_fd = a->control_fd = a->mic_fd = -1;
    const char *audio_type = ap_pl_get_str(request, "audioType");
    lower(a->audio_type, sizeof(a->audio_type), audio_type ? audio_type : "default");
    ap_pl_get_uint(request, "audioFormat", &bits);
    ap_pl_get_uint(request, "audioLatencyMs", &latency);
    ap_audio_format_from_bits(bits, &a->fmt);
    a->fmt.audio_type = a->audio_type;
    a->fmt.latency_ms = (int)latency;
    if ((a->fmt.codec == AIRPLAY_AUDIO_OPUS &&
         (!server->cfg.voice_opus || type == AIRPLAY_STREAM_MAIN_HIGH_AUDIO ||
          strcmp(a->audio_type, "media") == 0 || strcmp(a->audio_type, "compatibility") == 0)) ||
        (a->fmt.codec == AIRPLAY_AUDIO_AAC_LC &&
         (type != AIRPLAY_STREAM_MAIN_HIGH_AUDIO || !server->cfg.main_high_aac))) {
        LOGW(TAG,
             "audio stream type=%d audioType=%s codec=%s formatBits=0x%llx not offered; declined",
             type, a->audio_type, codec_name(a->fmt.codec), (unsigned long long)bits);
        free(a);
        return NULL;
    }

    if (ap_session_stream_key(s, connection_id, "DataStream-Output-Encryption-Key", a->key) != 0)
        goto fail;
    a->data_fd = ap_net_udp_open(server->cfg.listen_address, &data_port);
    a->control_fd = ap_net_udp_open(server->cfg.listen_address, &control_port);
    if (a->data_fd < 0 || a->control_fd < 0)
        goto fail;
    uint64_t peer_control = 0;
    ap_pl_get_uint(request, "controlPort", &peer_control);
    a->out_ms = server->cfg.buffered_lead_ms > 0 ? (unsigned)server->cfg.buffered_lead_ms : OUTPUT_BUFFER_MS;
    if (a->fmt.codec == AIRPLAY_AUDIO_AAC_LC && a->fmt.latency_ms >= (int)a->out_ms + HOLD_MIN_MS) {
        a->hold = ap_playout_new(&HOLD_OPS, a, type, a->fmt.sample_rate,
                                 a->fmt.samples_per_frame > 0 ? (unsigned)a->fmt.samples_per_frame : 1024u,
                                 (unsigned)a->fmt.latency_ms - a->out_ms, a->out_ms);
        if (!a->hold)
            goto fail;
        if (peer_control > 0 && peer_control <= 65535 && a->fmt.latency_ms >= (int)a->out_ms + RESEND_WAIT_MS + HOLD_MIN_MS) {
            a->resend = true;
            a->resend_peer = s->peer;
            ap_addr_set_port(&a->resend_peer, (int)peer_control);
        }
    }
    if (a->fmt.codec != AIRPLAY_AUDIO_LPCM) {
        a->reorder = ap_reorder_new(a->hold ? &REORDER_TO_HOLD_OPS : &REORDER_OPS, a,
                                    a->fmt.codec == AIRPLAY_AUDIO_OPUS ? REORDER_WAIT_OPUS_MS : REORDER_WAIT_MS);
        if (!a->reorder)
            goto fail;
    }
    ap_net_set_rcvbuf(a->data_fd, RECEIVE_BUFFER_BYTES);
    pthread_mutex_init(&a->lock, NULL);
    LOGI(TAG,
         "audio stream type=%d audioType=%s codec=%s rate=%d channels=%d formatBits=0x%llx "
         "latencyMs=%d connectionID=%llu dataPort=%d controlPort=%d",
         type, a->audio_type, codec_name(a->fmt.codec), a->fmt.sample_rate, a->fmt.channels,
         (unsigned long long)bits, a->fmt.latency_ms, (unsigned long long)connection_id, data_port,
         control_port);
    if (a->resend)
        LOGI(TAG, "audio stream type=%d lost packets are asked for again at the phone's control port %d (a gap is waited "
                  "for %d ms, %d ms once the phone has answered)",
             type, (int)peer_control, REORDER_WAIT_MS, RESEND_WAIT_MS);
    if (a->hold)
        LOGI(TAG, "audio stream type=%d playout hold: units go on at their RTP time, the first %u ms after it came "
                  "(latencyMs %d less the output's %u ms buffer), not as they come (over Wi-Fi: in bursts)",
             type, (unsigned)a->fmt.latency_ms - a->out_ms, a->fmt.latency_ms, a->out_ms);
    else if (a->fmt.codec == AIRPLAY_AUDIO_AAC_LC)
        LOGI(TAG, "audio stream type=%d no playout hold: latencyMs %d leaves less than %d ms over the output's %u ms "
                  "buffer; units go on as they come",
             type, a->fmt.latency_ms, HOLD_MIN_MS, a->out_ms);

    /* Tell the platform before any packet can arrive. */
    if (server->cb.audio_open)
        server->cb.audio_open(server->user, type, &a->fmt);
    setup_mic(a, request);
    if (a->mic && server->cb.mic_open)
        server->cb.mic_open(server->user, &a->fmt);

    if (ap_decoder_thread_create(&a->data_thread, data_main, a) != 0) {
        pthread_mutex_destroy(&a->lock);
        goto fail;
    }
    a->control_started = !a->resend && pthread_create(&a->control_thread, NULL, control_main, a) == 0;
    if (!a->resend && !a->control_started) {
        atomic_store(&a->closed, true);
        pthread_join(a->data_thread, NULL);
        pthread_mutex_destroy(&a->lock);
        goto fail;
    }

    struct ap_pl *r = ap_pl_dict();
    ap_pl_set(r, "type", ap_pl_uint((uint64_t)type));
    ap_pl_set(r, "dataPort", ap_pl_uint((uint64_t)data_port));
    ap_pl_set(r, "controlPort", ap_pl_uint((uint64_t)control_port));
    ap_pl_set(r, "streamConnectionID", ap_pl_uint(connection_id));
    *reply = r;
    return a;
fail:
    LOGE(TAG, "audio stream type=%d could not be opened", type);
    ap_reorder_free(a->reorder);
    ap_playout_free(a->hold);
    ap_net_close(a->data_fd);
    ap_net_close(a->control_fd);
    ap_net_close(a->mic_fd);
    free(a);
    return NULL;
}

int ap_audio_type(const struct ap_audio *a)
{
    return a->type;
}

struct ap_pl *ap_audio_feedback(struct ap_audio *a, uint64_t ntp_now)
{
    struct ap_pl *d = ap_pl_dict();
    ap_pl_set(d, "type", ap_pl_uint((uint64_t)a->type));
    ap_pl_set(d, "sampleRate", ap_pl_uint((uint64_t)a->fmt.sample_rate));
    pthread_mutex_lock(&a->lock);
    if (a->started) {
        /* No playback position comes back from the platform, so estimate it the
         * way DiPlay does: samples elapsed since the first packet, less the
         * latency the phone asked for. */
        uint64_t now = ap_monotonic_ns();
        double elapsed = (double)(now - a->origin_ns) / 1e9 - a->fmt.latency_ms / 1000.0;
        if (elapsed < 0)
            elapsed = 0;
        uint64_t sample = ((uint64_t)a->first_sample +
                           (uint64_t)llround(elapsed * a->fmt.sample_rate)) & 0xFFFFFFFFull;
        ap_pl_set(d, "streamConnectionID", ap_pl_uint(a->connection_id));
        ap_pl_set(d, "timestamp", ap_pl_uint(ntp_now));
        ap_pl_set(d, "timestampRawNs", ap_pl_uint(now));
        ap_pl_set(d, "sampleTime", ap_pl_uint(sample));
    }
    pthread_mutex_unlock(&a->lock);
    return d;
}

int ap_audio_mic_send(struct ap_audio *a, const uint8_t *payload, size_t len, int samples)
{
    uint8_t packet[RTP_HEADER_LEN + 2048 + AP_TAG_LEN + NONCE_TAIL_LEN];
    uint8_t nonce[AP_NONCE_LEN];
    if (!a->mic || len > 2048)
        return -1;
    memset(packet, 0, RTP_HEADER_LEN);
    packet[0] = 0x80;
    packet[1] = (uint8_t)(a->type & 0x7F);
    packet[2] = (uint8_t)(a->mic_sequence >> 8);
    packet[3] = (uint8_t)a->mic_sequence;
    packet[4] = (uint8_t)(a->mic_timestamp >> 24);
    packet[5] = (uint8_t)(a->mic_timestamp >> 16);
    packet[6] = (uint8_t)(a->mic_timestamp >> 8);
    packet[7] = (uint8_t)a->mic_timestamp;
    ap_nonce64(nonce, a->mic_nonce);
    if (ap_chacha_seal(a->mic_key, nonce, packet + 4, 8, payload, len, packet + RTP_HEADER_LEN) != 0)
        return -1;
    memcpy(packet + RTP_HEADER_LEN + len + AP_TAG_LEN, nonce + 4, NONCE_TAIL_LEN);
    a->mic_sequence++;
    a->mic_timestamp += (uint32_t)samples;
    a->mic_nonce++;
    return ap_net_sendto(a->mic_fd, packet, RTP_HEADER_LEN + len + AP_TAG_LEN + NONCE_TAIL_LEN,
                         &a->mic_peer);
}

void ap_audio_close(struct ap_audio *a)
{
    if (!a)
        return;
    struct airplay_server *server = a->session->server;
    atomic_store(&a->closed, true);
    pthread_join(a->data_thread, NULL);
    if (a->control_started)
        pthread_join(a->control_thread, NULL);
    if (a->mic && server->cb.mic_close)
        server->cb.mic_close(server->user);
    if (server->cb.audio_close)
        server->cb.audio_close(server->user, a->type);
    LOGI(TAG, "audio stream type=%d closed decrypted=%u authFailures=%u unwanted=%u", a->type,
         a->decrypted, a->auth_failures, a->unwanted);
    if (a->reorder) {
        const struct ap_reorder_stats *st = ap_reorder_stats(a->reorder);
        LOGI(TAG, "audio stream type=%d reorder: %lu put back in order, %lu lost, %lu late or twice, "
                  "%lu sequence jumps, at most %u held", a->type, st->reordered, st->lost, st->late,
             st->resyncs, st->max_held);
        if (a->resend_requests)
            LOGI(TAG, "audio stream type=%d resend: %lu requests for %lu packets, %lu came, %lu in time", a->type,
                 a->resend_requests, a->resend_asked, a->resend_replies, a->resend_used);
        ap_reorder_free(a->reorder);
    }
    if (a->hold) {
        const struct ap_playout_stats *st = ap_playout_stats(a->hold);
        LOGI(TAG, "audio stream type=%d hold: %lu released, %lu lost in their place, %lu late within the output's %u "
                  "ms, %lu past it (schedule moved), %lu runs, %lu out early (hold full), at most %u held, drift "
                  "tracking moved the schedule %+.1f ms",
             a->type, st->released, st->lost, st->late, a->out_ms, st->reanchors, st->runs, st->overflows,
             st->max_held, (double)st->tracked_ns / 1e6);
        ap_playout_free(a->hold);
    }
    ap_net_close(a->data_fd);
    ap_net_close(a->control_fd);
    ap_net_close(a->mic_fd);
    pthread_mutex_destroy(&a->lock);
    free(a);
}
