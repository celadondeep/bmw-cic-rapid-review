/*
 * Buffered main audio (stream type 103, "mainBuffered"), following DiPlay's
 * BufferedAudioStream and the buffered half of CarPlayMediaEngine and
 * AirPlaySession. Media only, AAC-LC with 1024 samples per frame.
 *
 * SETUP for type 103 carries the stream key itself ("shk", 32 bytes; nothing
 * is derived) and we answer with a TCP data port and audioBufferSize. The
 * phone connects there and sends, ahead of time, frames of
 *
 *   u16 BE length (counting these 2 bytes) | 12-byte RTP header |
 *   ChaCha20-Poly1305 ciphertext | 16-byte tag | 8-byte nonce
 *
 * nonce = 4 zero bytes + the trailing 8, AAD = RTP timestamp and SSRC (header
 * bytes 4..11), as the real-time streams (ap_audio.c). The plaintext is one
 * raw AAC access unit.
 *
 * Frames are queued in arrival order (TCP keeps them in order; DiPlay does
 * not reorder either) and released to cb.audio_packet by a feed thread while
 * the play rate is 1, keeping at most buffered_lead_ms of audio ahead of the time
 * since output started. The phone drives playback with RTSP requests on the
 * control connection (ap_buffered_control):
 *   SETRATEANCHORTIME / SETRATE {rate 0|1, rtpTime?}: 1 starts output at
 *     rtpTime (frames before it are dropped), 0 pauses at the current
 *     position; frames handed out but not yet heard are put back, so resume
 *     replays them. Both answer the anchor {rtpTime, networkTimeSecs,
 *     networkTimeFrac, rate}, the network time being now (+400 ms on start).
 *   GETANCHOR: that anchor again.
 *   FLUSHBUFFERED {flushUntilTS}: drop everything before that timestamp.
 * Each of these restarts the output: cb.audio_flush (if set) tells the
 * platform to drop what it still holds, and the next audio_packet begins a
 * new run. The phone's own networkTime in SETRATEANCHORTIME is not used for
 * release (DiPlay does not either): output starts as soon as the rate is 1.
 */
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "ap_internal.h"

#define TAG "ap-buffered"

#define LENGTH_BYTES 2
#define RTP_HEADER_LEN 12
#define NONCE_TAIL_LEN 8
#define MIN_BODY (RTP_HEADER_LEN + AP_TAG_LEN + NONCE_TAIL_LEN) /* 36 */
#define MIN_FRAME (LENGTH_BYTES + MIN_BODY)                     /* 38 */
#define SAMPLES_PER_FRAME 1024u
/* What DiPlay tells the phone in the SETUP reply. */
#define AUDIO_BUFFER_BYTES 8388608
/* What we hold. Smaller than DiPlay's 8 MiB / 120 s, as this runs inside
 * HmiMain on the CIC; past it the receive thread stops reading and TCP holds
 * the phone back (DiPlay stops reading at 120 s, before its 8 MiB, too). */
#define MAX_QUEUE_BYTES (2u * 1024 * 1024)
#define MAX_QUEUE_MS 30000u
#define DEFAULT_LEAD_MS 1000   /* DiPlay LEAD_MILLIS; airplay_config.buffered_lead_ms */
#define START_LATENCY_MS 400u  /* DiPlay START_LATENCY_MILLIS */
#define FEED_POLL_MS 20u       /* DiPlay FEED_POLL_MILLIS */
#define STATS_INTERVAL_NS 10000000000ull
#define FIRST_LOG_COUNT 3
#define NTP_UNIX_OFFSET 2208988800ull

struct frame {
    struct frame *next;
    uint16_t sequence;
    uint32_t timestamp;
    size_t len;
    uint8_t au[]; /* one raw AAC access unit */
};

struct fifo {
    struct frame *head, *tail;
    size_t count;
};

struct ap_buffered {
    struct ap_session *session;
    struct airplay_server *server;
    uint8_t key[32];
    bool have_connection_id;
    uint64_t connection_id;
    struct airplay_audio_format fmt;
    int listen_fd, fd;
    pthread_t rx_thread, feed_thread;
    bool rx_started, feed_started;
    atomic_bool closed;
    unsigned max_frames;
    int lead_ms;

    /* Everything below under lock. */
    pthread_mutex_t lock;
    struct fifo queue; /* received, not yet handed out */
    struct fifo fed;   /* handed out, not yet played (by our estimate) */
    size_t held_bytes; /* queue + fed */
    int rate;
    bool have_flush_until;
    uint32_t flush_until;
    bool have_anchor;
    uint32_t anchor_rtp;
    uint64_t anchor_ntp;
    bool feeding; /* output running since feed_start_* */
    uint32_t feed_start_ts;
    uint64_t feed_start_ns;
    uint64_t fed_samples;
    unsigned long runs;

    /* Statistics (receive thread, or under lock). */
    unsigned long received, auth_failures, empty, dropped_flush, handed;
    uint64_t window_bytes, window_start_ns;
};

/* ---- helpers ---- */

static bool before(uint32_t a, uint32_t b)
{
    return (uint32_t)(a - b) >= 0x80000000u;
}

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void sleep_ms(unsigned ms)
{
    struct timespec ts = {ms / 1000, (long)(ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);
}

static void fifo_push_back(struct fifo *f, struct frame *fr)
{
    fr->next = NULL;
    if (f->tail)
        f->tail->next = fr;
    else
        f->head = fr;
    f->tail = fr;
    f->count++;
}

static struct frame *fifo_pop_front(struct fifo *f)
{
    struct frame *fr = f->head;
    if (!fr)
        return NULL;
    f->head = fr->next;
    if (!f->head)
        f->tail = NULL;
    f->count--;
    fr->next = NULL;
    return fr;
}

static uint64_t ms_to_ntp(uint64_t ms)
{
    return (ms << 32) / 1000;
}

static uint64_t ntp_now(struct ap_buffered *b)
{
    return b->session && b->session->ntp ? ap_ntp_now(b->session->ntp) : 0;
}

int ap_buffered_open_frame(const uint8_t key[32], uint8_t *body, size_t len, uint16_t *sequence,
                           uint32_t *timestamp, const uint8_t **payload, size_t *payload_len)
{
    uint8_t nonce[AP_NONCE_LEN] = {0};
    if (len < MIN_BODY || body[0] != 0x80)
        return -1;
    size_t sealed = len - RTP_HEADER_LEN - NONCE_TAIL_LEN;
    memcpy(nonce + 4, body + len - NONCE_TAIL_LEN, NONCE_TAIL_LEN);
    if (ap_chacha_open(key, nonce, body + 4, 8, body + RTP_HEADER_LEN, sealed,
                       body + RTP_HEADER_LEN) != 0)
        return -1;
    *sequence = (uint16_t)((body[2] << 8) | body[3]);
    *timestamp = be32(body + 4);
    *payload = body + RTP_HEADER_LEN;
    *payload_len = sealed - AP_TAG_LEN;
    return 0;
}

/* ---- output state (lock held), BufferedAudioStream's *Locked methods ---- */

/* Where playback is: from the start of output, less the start latency. */
static bool position_locked(struct ap_buffered *b, uint32_t *out)
{
    if (b->feeding && b->rate > 0) {
        uint64_t elapsed_ms = (ap_monotonic_ns() - b->feed_start_ns) / 1000000u;
        uint64_t played_ms = elapsed_ms > START_LATENCY_MS ? elapsed_ms - START_LATENCY_MS : 0;
        *out = (uint32_t)(b->feed_start_ts + played_ms * (uint64_t)b->fmt.sample_rate / 1000u);
        return true;
    }
    if (b->have_anchor) {
        *out = b->anchor_rtp;
        return true;
    }
    return false;
}

/* How far output is ahead of the time since it started. */
static int64_t lead_ms_locked(struct ap_buffered *b)
{
    if (!b->feeding)
        return 0;
    int64_t fed_ms = (int64_t)(b->fed_samples * 1000u / (uint64_t)b->fmt.sample_rate);
    int64_t elapsed_ms = (int64_t)((ap_monotonic_ns() - b->feed_start_ns) / 1000000u);
    return fed_ms - elapsed_ms;
}

static void drop_before_locked(struct ap_buffered *b, uint32_t timestamp)
{
    unsigned long n = 0;
    b->have_flush_until = true;
    b->flush_until = timestamp;
    while (b->queue.head && before(b->queue.head->timestamp, timestamp)) {
        struct frame *fr = fifo_pop_front(&b->queue);
        b->held_bytes -= fr->len;
        free(fr);
        n++;
    }
    b->dropped_flush += n;
    LOGI(TAG, "buffered audio: dropped %lu queued frames before ts=%u (%zu still queued)", n,
         timestamp, b->queue.count);
}

/* Frames whose end the estimated position has passed are done with. */
static void retire_fed_locked(struct ap_buffered *b)
{
    uint32_t position;
    if (!position_locked(b, &position))
        return;
    while (b->fed.head) {
        uint32_t end = b->fed.head->timestamp + SAMPLES_PER_FRAME;
        if (end != position && !before(end, position))
            break;
        struct frame *fr = fifo_pop_front(&b->fed);
        b->held_bytes -= fr->len;
        free(fr);
    }
}

/* Frames handed out but not yet heard go back to the front of the queue. */
static void restore_fed_locked(struct ap_buffered *b)
{
    if (!b->fed.head)
        return;
    b->fed.tail->next = b->queue.head;
    b->queue.head = b->fed.head;
    if (!b->queue.tail)
        b->queue.tail = b->fed.tail;
    b->queue.count += b->fed.count;
    b->fed.head = b->fed.tail = NULL;
    b->fed.count = 0;
}

static void restart_output_locked(struct ap_buffered *b, const char *why)
{
    struct airplay_server *server = b->server;
    if (b->feeding) {
        LOGI(TAG, "buffered audio: output stopped (%s) after %llu samples", why,
             (unsigned long long)b->fed_samples);
        if (server->cb.audio_flush)
            server->cb.audio_flush(server->user, AP_STREAM_BUFFERED_AUDIO);
    }
    b->feeding = false;
    b->fed_samples = 0;
}

static struct ap_pl *anchor_locked(struct ap_buffered *b)
{
    if (!b->have_anchor)
        return NULL;
    struct ap_pl *d = ap_pl_dict();
    ap_pl_set(d, "rtpTime", ap_pl_uint(b->anchor_rtp));
    ap_pl_set(d, "networkTimeSecs", ap_pl_uint((b->anchor_ntp >> 32) - NTP_UNIX_OFFSET));
    ap_pl_set(d, "networkTimeFrac", ap_pl_uint((b->anchor_ntp & 0xFFFFFFFFull) << 32));
    ap_pl_set(d, "rate", ap_pl_uint((uint64_t)b->rate));
    return d;
}

/* BufferedAudioStream.setRate. has_rtp: the request named rtpTime. */
static struct ap_pl *set_rate(struct ap_buffered *b, bool has_rtp, uint32_t rtp, int rate)
{
    uint64_t now = ntp_now(b);
    pthread_mutex_lock(&b->lock);
    if (rate > 0) {
        if (!has_rtp && !(has_rtp = position_locked(b, &rtp)) && b->queue.head) {
            rtp = b->queue.head->timestamp;
            has_rtp = true;
        }
        restore_fed_locked(b);
        if (has_rtp)
            drop_before_locked(b, rtp);
        restart_output_locked(b, "play");
        b->have_anchor = has_rtp;
        b->anchor_rtp = rtp;
        b->anchor_ntp = now + ms_to_ntp(START_LATENCY_MS);
    } else {
        uint32_t position;
        bool have = position_locked(b, &position);
        restore_fed_locked(b);
        if (have) {
            b->have_anchor = true;
            b->anchor_rtp = position;
            drop_before_locked(b, position);
        }
        b->anchor_ntp = now;
        restart_output_locked(b, "pause");
    }
    b->rate = rate > 0 ? 1 : 0;
    LOGI(TAG, "buffered audio: rate=%d anchor %s rtpTime=%u, %zu frames queued", b->rate,
         b->have_anchor ? "at" : "unset,", b->anchor_rtp, b->queue.count);
    struct ap_pl *reply = anchor_locked(b);
    pthread_mutex_unlock(&b->lock);
    return reply;
}

static void flush(struct ap_buffered *b, uint32_t until)
{
    pthread_mutex_lock(&b->lock);
    LOGI(TAG, "buffered audio: flush until ts=%u", until);
    restore_fed_locked(b);
    drop_before_locked(b, until);
    restart_output_locked(b, "flush");
    pthread_mutex_unlock(&b->lock);
}

/* ---- threads ---- */

static bool read_full(struct ap_buffered *b, uint8_t *buf, size_t len)
{
    size_t got = 0;
    while (got < len) {
        if (atomic_load(&b->closed))
            return false;
        int n = ap_net_recv(b->fd, buf + got, len - got, AP_POLL_MS);
        if (n == AP_NET_CLOSED)
            return false;
        got += (size_t)n;
    }
    return true;
}

static void log_stats(struct ap_buffered *b, uint64_t now)
{
    uint64_t span = now - b->window_start_ns;
    pthread_mutex_lock(&b->lock);
    unsigned queued_ms = (unsigned)(b->queue.count * SAMPLES_PER_FRAME * 1000u /
                                    (unsigned)b->fmt.sample_rate);
    LOGI(TAG,
         "buffered audio: queued %u ms (%zu frames, %zu bytes held), received %llu kbit/s, "
         "rate=%d, handed %lu, flushed %lu, auth failures %lu",
         queued_ms, b->queue.count, b->held_bytes,
         (unsigned long long)(span ? b->window_bytes * 8u * 1000000u / (span / 1000u) / 1000u : 0),
         b->rate, b->handed, b->dropped_flush, b->auth_failures);
    pthread_mutex_unlock(&b->lock);
    b->window_bytes = 0;
    b->window_start_ns = now;
}

/* Queues one opened frame, waiting while the queue is full. */
static void enqueue(struct ap_buffered *b, uint16_t sequence, uint32_t timestamp,
                    const uint8_t *au, size_t len)
{
    struct frame *fr = malloc(sizeof(*fr) + len);
    if (!fr)
        return;
    fr->sequence = sequence;
    fr->timestamp = timestamp;
    fr->len = len;
    memcpy(fr->au, au, len);
    pthread_mutex_lock(&b->lock);
    while (!atomic_load(&b->closed)) {
        if (b->have_flush_until && before(timestamp, b->flush_until))
            break;
        if (b->held_bytes + len <= MAX_QUEUE_BYTES && b->queue.count + b->fed.count < b->max_frames)
            break;
        pthread_mutex_unlock(&b->lock);
        sleep_ms(FEED_POLL_MS);
        pthread_mutex_lock(&b->lock);
    }
    if (atomic_load(&b->closed) || (b->have_flush_until && before(timestamp, b->flush_until))) {
        if (!atomic_load(&b->closed))
            b->dropped_flush++;
        free(fr);
    } else {
        fifo_push_back(&b->queue, fr);
        b->held_bytes += len;
    }
    pthread_mutex_unlock(&b->lock);
}

static void *rx_main(void *arg)
{
    struct ap_buffered *b = arg;
    struct ap_addr peer;
    uint8_t *buf;
    const char *reason = "peer EOF";

    int fd = AP_NET_ACCEPT_TIMEOUT;
    while (!atomic_load(&b->closed) && fd == AP_NET_ACCEPT_TIMEOUT)
        fd = ap_net_accept(b->listen_fd, AP_POLL_MS, &peer);
    if (fd < 0)
        return NULL;
    buf = malloc(65536); /* a frame's length is 16 bits; off the thread's stack */
    if (!buf) {
        ap_net_close(fd);
        return NULL;
    }
    /* DiPlay also takes only the control session's address; the peer address
     * is opaque here (two socket layers), so any connection is taken. */
    b->fd = fd;
    ap_net_close(b->listen_fd);
    b->listen_fd = -1;
    LOGI(TAG, "buffered audio: connected");
    b->window_start_ns = ap_monotonic_ns();

    while (!atomic_load(&b->closed)) {
        if (!read_full(b, buf, LENGTH_BYTES))
            break;
        size_t total = ((size_t)buf[0] << 8) | buf[1];
        if (total < MIN_FRAME) {
            LOGW(TAG, "buffered audio: invalid frame length %zu; closed", total);
            reason = "invalid frame length";
            break;
        }
        size_t len = total - LENGTH_BYTES;
        if (!read_full(b, buf, len))
            break;
        uint16_t sequence;
        uint32_t timestamp;
        const uint8_t *au;
        size_t au_len;
        if (ap_buffered_open_frame(b->key, buf, len, &sequence, &timestamp, &au, &au_len) != 0) {
            if (b->auth_failures++ < FIRST_LOG_COUNT) {
                LOGW(TAG, "buffered audio: frame did not open (%zu bytes)", len);
                cp_log_hex(CP_LOG_WARN, TAG, "buffered frame RTP header", buf, len, RTP_HEADER_LEN);
            }
            continue;
        }
        b->received++;
        b->window_bytes += total;
        if (b->received <= FIRST_LOG_COUNT) {
            LOGI(TAG, "buffered audio: frame %lu seq=%u ts=%u wireBytes=%zu auBytes=%zu",
                 b->received, sequence, timestamp, total, au_len);
            cp_log_hex(CP_LOG_INFO, TAG, "buffered AU head", au, au_len, 8);
        }
        if (CP_LOG_ON(CP_LOG_INFO)) {            /* the stats line only: nothing with logging off */
            uint64_t now = ap_monotonic_ns();
            if (now - b->window_start_ns >= STATS_INTERVAL_NS)
                log_stats(b, now);
        }
        if (au_len == 0) {
            b->empty++;
            continue;
        }
        enqueue(b, sequence, timestamp, au, au_len);
    }
    if (!atomic_load(&b->closed))
        LOGW(TAG, "buffered audio: connection ended (%s) after %lu frames", reason, b->received);
    free(buf);
    return NULL;
}

static void *feed_main(void *arg)
{
    struct ap_buffered *b = arg;
    struct airplay_server *server = b->server;
    while (!atomic_load(&b->closed)) {
        pthread_mutex_lock(&b->lock);
        retire_fed_locked(b);
        while (b->rate != 0 && b->queue.head && lead_ms_locked(b) < b->lead_ms &&
               !atomic_load(&b->closed)) {
            struct frame *fr = fifo_pop_front(&b->queue);
            fifo_push_back(&b->fed, fr);
            if (!b->feeding) {
                b->feeding = true;
                b->feed_start_ts = fr->timestamp;
                b->feed_start_ns = ap_monotonic_ns();
                b->fed_samples = 0;
                b->runs++;
                LOGI(TAG, "buffered audio: output run %lu starts at ts=%u seq=%u, %zu queued",
                     b->runs, fr->timestamp, fr->sequence, b->queue.count);
            }
            b->fed_samples += SAMPLES_PER_FRAME;
            b->handed++;
            if (b->handed <= FIRST_LOG_COUNT || b->handed % 2000 == 0)
                LOGI(TAG, "buffered audio: AU %lu to output ts=%u seq=%u bytes=%zu lead=%lld ms",
                     b->handed, fr->timestamp, fr->sequence, fr->len,
                     (long long)lead_ms_locked(b));
            /* Under the lock, as DiPlay: a flush cannot overtake this AU. */
            if (server->cb.audio_packet)
                server->cb.audio_packet(server->user, AP_STREAM_BUFFERED_AUDIO, fr->au, fr->len,
                                        fr->timestamp, fr->sequence);
        }
        pthread_mutex_unlock(&b->lock);
        sleep_ms(FEED_POLL_MS);
    }
    return NULL;
}

/* ---- the stream ---- */

struct ap_buffered *ap_buffered_open(struct ap_session *s, const struct ap_pl *request,
                                     struct ap_pl **reply)
{
    struct airplay_server *server = s->server;
    const struct ap_pl *shk = ap_pl_get(request, "shk");
    uint64_t bits = 0, ct = 0, spf = 0, latency = 0;
    int port = 0;
    *reply = NULL;

    if (!shk || shk->type != AP_PL_DATA || shk->len != 32) {
        LOGW(TAG, "buffered audio SETUP without a 32-byte shk; declined");
        return NULL;
    }
    ap_pl_get_uint(request, "audioFormat", &bits);
    struct airplay_audio_format fmt = {0};
    ap_audio_format_from_bits(bits, &fmt);
    if (fmt.codec != AIRPLAY_AUDIO_AAC_LC) {
        LOGW(TAG, "buffered audio format 0x%llx is not AAC-LC; declined", (unsigned long long)bits);
        return NULL;
    }
    if ((ap_pl_get(request, "ct") && (!ap_pl_get_uint(request, "ct", &ct) || ct != 4)) ||
        (ap_pl_get(request, "spf") && (!ap_pl_get_uint(request, "spf", &spf) || spf != 1024))) {
        LOGW(TAG, "buffered audio requires AAC (ct 4) and 1024 samples per frame; declined");
        return NULL;
    }
    struct ap_buffered *b = calloc(1, sizeof(*b));
    if (!b)
        return NULL;
    b->session = s;
    b->server = server;
    memcpy(b->key, shk->data, 32);
    b->have_connection_id = ap_pl_get_uint(request, "streamConnectionID", &b->connection_id);
    ap_pl_get_uint(request, "audioLatencyMs", &latency);
    b->fmt = fmt;
    b->fmt.audio_type = "media"; /* CarPlayMediaEngine's StreamKey(103, "media") */
    b->fmt.latency_ms = (int)latency;
    b->max_frames = (unsigned)((uint64_t)fmt.sample_rate * MAX_QUEUE_MS / 1000u / SAMPLES_PER_FRAME);
    b->lead_ms = server->cfg.buffered_lead_ms > 0 ? server->cfg.buffered_lead_ms : DEFAULT_LEAD_MS;
    b->fd = -1;
    pthread_mutex_init(&b->lock, NULL);
    b->listen_fd = ap_net_tcp_listen(server->cfg.listen_address, 0, &port);
    if (b->listen_fd < 0) {
        LOGE(TAG, "buffered audio could not listen");
        pthread_mutex_destroy(&b->lock);
        free(b);
        return NULL;
    }
    const char *client = ap_pl_get_str(request, "clientID");
    LOGI(TAG,
         "buffered audio stream type=103 audioType=media codec=AAC_LC rate=%d channels=%d "
         "formatBits=0x%llx ct=%llu spf=%llu latencyMs=%d connectionID=%llu clientID=%s "
         "dataPort=%d (TCP) audioBufferSize=%d",
         fmt.sample_rate, fmt.channels, (unsigned long long)bits, (unsigned long long)ct,
         (unsigned long long)spf, b->fmt.latency_ms, (unsigned long long)b->connection_id,
         client ? client : "-", port, AUDIO_BUFFER_BYTES);

    /* Tell the platform before any frame can be handed out. */
    if (server->cb.audio_open)
        server->cb.audio_open(server->user, AP_STREAM_BUFFERED_AUDIO, &b->fmt);
    b->rx_started = pthread_create(&b->rx_thread, NULL, rx_main, b) == 0;
    b->feed_started = b->rx_started && ap_decoder_thread_create(&b->feed_thread, feed_main, b) == 0;
    if (!b->feed_started) {
        LOGE(TAG, "buffered audio threads did not start");
        ap_buffered_close(b);
        return NULL;
    }
    struct ap_pl *r = ap_pl_dict();
    ap_pl_set(r, "type", ap_pl_uint(AP_STREAM_BUFFERED_AUDIO));
    ap_pl_set(r, "dataPort", ap_pl_uint((uint64_t)port));
    ap_pl_set(r, "audioBufferSize", ap_pl_uint(AUDIO_BUFFER_BYTES));
    *reply = r;
    return b;
}

/* CarPlayMediaEngine.onBufferedAudioControl. */
struct ap_pl *ap_buffered_control(struct ap_buffered *b, const char *method,
                                  const struct ap_pl *body)
{
    uint64_t v = 0;
    double rate_value;
    bool has_rtp = ap_pl_get_uint(body, "rtpTime", &v);
    uint32_t rtp = (uint32_t)v;
    int rate = -1;
    if (ap_pl_number(ap_pl_get(body, "rate"), &rate_value))
        rate = rate_value == 0.0 ? 0 : rate_value == 1.0 ? 1 : -1;

    if (strcmp(method, "SETRATEANCHORTIME") == 0 || strcmp(method, "SETRATE") == 0) {
        if (rate < 0) {
            LOGW(TAG, "buffered audio: %s without rate 0 or 1 ignored", method);
            return NULL;
        }
        return set_rate(b, has_rtp, rtp, rate);
    }
    if (strcmp(method, "FLUSHBUFFERED") == 0) {
        uint64_t until;
        if (ap_pl_get_uint(body, "flushUntilTS", &until))
            flush(b, (uint32_t)until);
        else
            LOGW(TAG, "buffered audio: FLUSHBUFFERED without flushUntilTS ignored");
        return NULL;
    }
    if (strcmp(method, "GETANCHOR") == 0) {
        pthread_mutex_lock(&b->lock);
        struct ap_pl *reply = anchor_locked(b);
        pthread_mutex_unlock(&b->lock);
        return reply;
    }
    return NULL;
}

struct ap_pl *ap_buffered_feedback(struct ap_buffered *b, uint64_t ntp_now)
{
    struct ap_pl *d = ap_pl_dict();
    uint32_t position;
    ap_pl_set(d, "type", ap_pl_uint(AP_STREAM_BUFFERED_AUDIO));
    ap_pl_set(d, "sampleRate", ap_pl_uint((uint64_t)b->fmt.sample_rate));
    pthread_mutex_lock(&b->lock);
    if (position_locked(b, &position)) {
        ap_pl_set(d, "streamConnectionID", ap_pl_uint(b->have_connection_id ? b->connection_id : 0));
        ap_pl_set(d, "timestamp", ap_pl_uint(ntp_now));
        ap_pl_set(d, "timestampRawNs", ap_pl_uint(ap_monotonic_ns()));
        ap_pl_set(d, "sampleTime", ap_pl_uint(position));
    }
    pthread_mutex_unlock(&b->lock);
    return d;
}

static void free_fifo(struct fifo *f)
{
    struct frame *fr;
    while ((fr = fifo_pop_front(f)))
        free(fr);
}

void ap_buffered_close(struct ap_buffered *b)
{
    if (!b)
        return;
    struct airplay_server *server = b->server;
    atomic_store(&b->closed, true);
    if (b->rx_started)
        pthread_join(b->rx_thread, NULL);
    if (b->feed_started)
        pthread_join(b->feed_thread, NULL);
    pthread_mutex_lock(&b->lock);
    b->rate = 0;
    restart_output_locked(b, "close");
    pthread_mutex_unlock(&b->lock);
    if (server->cb.audio_close)
        server->cb.audio_close(server->user, AP_STREAM_BUFFERED_AUDIO);
    LOGI(TAG,
         "buffered audio stream closed: received %lu, handed %lu, flushed %lu, empty %lu, "
         "auth failures %lu, runs %lu",
         b->received, b->handed, b->dropped_flush, b->empty, b->auth_failures, b->runs);
    ap_net_close(b->fd);
    ap_net_close(b->listen_fd);
    free_fifo(&b->queue);
    free_fifo(&b->fed);
    pthread_mutex_destroy(&b->lock);
    free(b);
}
