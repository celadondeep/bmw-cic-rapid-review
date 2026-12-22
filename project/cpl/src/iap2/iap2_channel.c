#include "iap2_channel.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cp_log.h"
#include "iap2_filetransfer.h"
#include "iap2_messages.h"
#include "iap2_wire.h"

#define MAX_PENDING_COMMANDS 64
#define MAX_PENDING_COMMAND_BYTES 1048576
#define MAX_PENDING_FRAMES 64
#define MAX_PENDING_FRAME_BYTES 1048576
#define RECEIVE_CHUNK_BYTES 8192
#define RECEIVE_POLL_MS 100
#define HEX_DUMP_BYTES 96

struct command {
    struct command *next;
    int session_id;
    size_t len;
    uint8_t payload[];
};

struct frame_node {
    struct frame_node *next;
    struct iap2_message msg;
};

struct iap2_channel {
    struct cp_stream *stream;
    struct iap2_link_config config;
    int initiator;
    char tag[24];
    iap2_artwork_cb on_artwork;
    void *user;

    pthread_mutex_t lock;
    pthread_cond_t cond;
    pthread_mutex_t send_lock; /* keeps the chunks of one message together */
    pthread_t worker;
    int worker_joined;

    /* All below are guarded by lock. */
    int closing;
    int terminated;
    int ready;
    int stream_close_started;
    const char *failure;
    int peer_max_control_payload; /* 0 until the link is up */
    struct command *command_head, *command_tail;
    int command_count;
    size_t command_bytes;
    struct frame_node *frame_head, *frame_tail;
    int frame_count;
    size_t frame_bytes;
    int frame_overflow;

    /* Pump thread only. */
    struct iap2_deframer deframer;
    struct iap2_ft_receiver transfers;
};

int64_t iap2_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

void iap2_message_free(struct iap2_message *m)
{
    free(m->body);
    m->body = NULL;
    m->len = 0;
}

/* Waits on the condition until deadline_ms (monotonic). Returns 0 if the
 * deadline passed. Call with the lock held. */
static int wait_until(struct iap2_channel *ch, int64_t deadline_ms)
{
    if (iap2_now_ms() >= deadline_ms)
        return 0;
    struct timespec ts = {.tv_sec = (time_t)(deadline_ms / 1000),
                          .tv_nsec = (long)(deadline_ms % 1000) * 1000000};
    pthread_cond_timedwait(&ch->cond, &ch->lock, &ts);
    return 1;
}

static int64_t deadline_after(int64_t timeout_ms)
{
    int64_t now = iap2_now_ms();
    if (timeout_ms < 0 || timeout_ms > INT64_MAX / 2 - now)
        return INT64_MAX / 2;
    return now + timeout_ms;
}

static void close_stream_once(struct iap2_channel *ch)
{
    pthread_mutex_lock(&ch->lock);
    int first = !ch->stream_close_started;
    ch->stream_close_started = 1;
    pthread_mutex_unlock(&ch->lock);
    if (first)
        ch->stream->close(ch->stream);
}

static void terminal_locked(struct iap2_channel *ch, const char *failure)
{
    ch->terminated = 1;
    ch->ready = 0;
    while (ch->command_head) {
        struct command *c = ch->command_head;
        ch->command_head = c->next;
        free(c);
    }
    ch->command_tail = NULL;
    ch->command_count = 0;
    ch->command_bytes = 0;
    if (!ch->failure)
        ch->failure = failure;
    pthread_cond_broadcast(&ch->cond);
}

/* Ends the link. The first reason given wins. */
static void finish(struct iap2_channel *ch, const char *failure)
{
    pthread_mutex_lock(&ch->lock);
    int was_terminated = ch->terminated;
    if (!ch->terminated)
        terminal_locked(ch, failure);
    pthread_mutex_unlock(&ch->lock);
    if (!was_terminated) {
        if (failure)
            LOGW(ch->tag, "link ended: %s", failure);
        else
            LOGI(ch->tag, "link closed");
    }
    close_stream_once(ch);
}

static int is_closing(struct iap2_channel *ch)
{
    pthread_mutex_lock(&ch->lock);
    int closing = ch->closing || ch->terminated;
    pthread_mutex_unlock(&ch->lock);
    return closing;
}

static void link_trace(void *user, const char *line)
{
    struct iap2_channel *ch = user;
    LOGD(ch->tag, "%s", line);
}

/* High-frequency periodic messages whose per-packet DEBUG/hex dumps would
 * otherwise dominate the log. Still logged at TRACE; iap2_client logs rx INFO. */
static int is_periodic_message(uint16_t id)
{
    return id == IAP2_MSG_NOW_PLAYING_UPDATE ||
           id == IAP2_MSG_LOCATION_INFORMATION ||
           id == IAP2_MSG_POWER_UPDATE;
}

/* Messages whose body may be logged: requests, answers and flags. The rest get
 * their length only. A new message is not logged until it is listed here. */
static int is_loggable_body(uint16_t id)
{
    switch (id) {
    case IAP2_MSG_START_IDENTIFICATION:
    case IAP2_MSG_IDENTIFICATION_ACCEPTED:
    case IAP2_MSG_IDENTIFICATION_REJECTED:
    case IAP2_MSG_START_CALL_STATE_UPDATES:
    case IAP2_MSG_STOP_CALL_STATE_UPDATES:
    case IAP2_MSG_START_COMMUNICATIONS_UPDATES:
    case IAP2_MSG_STOP_COMMUNICATIONS_UPDATES:
    case IAP2_MSG_CARPLAY_AVAILABILITY:
    case IAP2_MSG_WIRELESS_CARPLAY_UPDATE:
    case IAP2_MSG_START_NOW_PLAYING_UPDATES:
    case IAP2_MSG_STOP_NOW_PLAYING_UPDATES:
    case IAP2_MSG_START_ROUTE_GUIDANCE_UPDATES:
    case IAP2_MSG_STOP_ROUTE_GUIDANCE_UPDATES:
    case IAP2_MSG_REQUEST_ACCESSORY_WIFI_CONFIGURATION:
    case IAP2_MSG_REQUEST_AUTHENTICATION_CERTIFICATE:
    case IAP2_MSG_AUTHENTICATION_FAILED:
    case IAP2_MSG_AUTHENTICATION_SUCCEEDED:
    case IAP2_MSG_START_POWER_UPDATES:
    case IAP2_MSG_STOP_POWER_UPDATES:
    case IAP2_MSG_POWER_SOURCE_UPDATE:
    case IAP2_MSG_START_LOCATION_INFORMATION:
    case IAP2_MSG_STOP_LOCATION_INFORMATION:
        return 1;
    default:
        return 0;
    }
}

/* Deframer callback: one complete control session message arrived. */
static void on_frame(void *user, uint16_t id, const uint8_t *body, size_t len)
{
    struct iap2_channel *ch = user;
    if (is_periodic_message(id)) {
        LOGT(ch->tag, "rx msg=0x%04x %s body=%zu", id, iap2_message_name(id), len);
    } else {
        LOGD(ch->tag, "rx msg=0x%04x %s body=%zu", id, iap2_message_name(id), len);
        if (is_loggable_body(id))
            cp_log_hex(CP_LOG_DEBUG, ch->tag, "rx body", body, len, HEX_DUMP_BYTES);
    }
    struct frame_node *node = calloc(1, sizeof(*node));
    uint8_t *copy = malloc(len ? len : 1);
    if (!node || !copy) {
        free(node);
        free(copy);
        return;
    }
    if (len)
        memcpy(copy, body, len);
    node->msg = (struct iap2_message){.id = id, .body = copy, .len = len};
    pthread_mutex_lock(&ch->lock);
    size_t cost = len + IAP2_CSM_HEADER_BYTES;
    if (ch->frame_count >= MAX_PENDING_FRAMES || cost > MAX_PENDING_FRAME_BYTES - ch->frame_bytes) {
        ch->frame_overflow = 1;
        pthread_mutex_unlock(&ch->lock);
        free(copy);
        free(node);
        return;
    }
    if (ch->frame_tail)
        ch->frame_tail->next = node;
    else
        ch->frame_head = node;
    ch->frame_tail = node;
    ch->frame_count++;
    ch->frame_bytes += cost;
    pthread_cond_broadcast(&ch->cond);
    pthread_mutex_unlock(&ch->lock);
}

static void drain_commands(struct iap2_channel *ch, struct iap2_link_engine *engine)
{
    while (iap2_link_writable(engine)) {
        pthread_mutex_lock(&ch->lock);
        struct command *c = ch->command_head;
        if (c) {
            ch->command_head = c->next;
            if (!ch->command_head)
                ch->command_tail = NULL;
            ch->command_count--;
            ch->command_bytes -= c->len;
            pthread_cond_broadcast(&ch->cond);
        }
        pthread_mutex_unlock(&ch->lock);
        if (!c)
            return;
        iap2_link_send(engine, c->session_id, c->payload, c->len, iap2_now_ms());
        free(c);
        if (is_closing(ch))
            return;
    }
}

static int flush(struct iap2_channel *ch, struct iap2_link_engine *engine)
{
    size_t len;
    const uint8_t *out = iap2_link_take_output(engine, &len);
    if (len == 0)
        return 0;
    cp_log_hex(CP_LOG_TRACE, ch->tag, "tx bytes", out, len, 256);
    return ch->stream->write(ch->stream, out, len);
}

static void handle_file_transfer(struct iap2_channel *ch, struct iap2_link_engine *engine,
                                 const uint8_t *bytes, size_t len)
{
    struct iap2_ft_outcome outcome;
    iap2_ft_accept(&ch->transfers, bytes, len, &outcome);
    for (int i = 0; i < outcome.reply_count; i++)
        iap2_link_send(engine, IAP2_SESSION_FILE_TRANSFER, outcome.replies[i], 2, iap2_now_ms());
    if (outcome.completed) {
        LOGD(ch->tag, "file transfer id=%d complete bytes=%zu", outcome.id, outcome.len);
        if (ch->on_artwork)
            ch->on_artwork(ch->user, outcome.id, outcome.data, outcome.len);
        free(outcome.data);
    }
}

/* Returns 0 once the link is finished. */
static int drain_events(struct iap2_channel *ch, struct iap2_link_engine *engine)
{
    struct iap2_link_event event;
    while (iap2_link_poll_event(engine, &event)) {
        switch (event.type) {
        case IAP2_EVENT_WRITABLE: {
            const struct iap2_sync_payload *peer = iap2_link_peer_sync(engine);
            pthread_mutex_lock(&ch->lock);
            int first = event.value && ch->peer_max_control_payload == 0;
            if (event.value)
                ch->peer_max_control_payload = peer->max_length - 10;
            ch->ready = event.value && !ch->terminated;
            pthread_cond_broadcast(&ch->cond);
            pthread_mutex_unlock(&ch->lock);
            if (first)
                LOGI(ch->tag,
                     "link ready: peer maxOutgoing=%d maxLength=%d retransmitMs=%d ackMs=%d "
                     "maxRetransmissions=%d maxAcks=%d sessions=%d",
                     peer->max_outgoing, peer->max_length, peer->retransmission_timeout_ms,
                     peer->ack_timeout_ms, peer->max_retransmissions, peer->max_acks,
                     peer->session_count);
            break;
        }
        case IAP2_EVENT_SESSION:
            if (event.session_id == IAP2_SESSION_CONTROL) {
                iap2_deframer_feed(&ch->deframer, event.bytes, event.len, on_frame, ch);
                pthread_mutex_lock(&ch->lock);
                int overflow = ch->frame_overflow;
                pthread_mutex_unlock(&ch->lock);
                if (overflow) {
                    free(event.bytes);
                    finish(ch, "CSM received-frame queue limit exceeded");
                    return 0;
                }
            } else if (event.session_id == IAP2_SESSION_FILE_TRANSFER) {
                handle_file_transfer(ch, engine, event.bytes, event.len);
            } else {
                /* External accessory data: DiPlay declares the session but
                 * ignores what arrives on it. */
                LOGD(ch->tag, "ignoring %zu bytes on session %d", event.len, event.session_id);
            }
            free(event.bytes);
            break;
        case IAP2_EVENT_DEAD:
            finish(ch, event.reason ? event.reason : "iAP2 link ended: stream closed or failed");
            return 0;
        default:
            break;
        }
    }
    return 1;
}

static void *pump(void *arg)
{
    struct iap2_channel *ch = arg;
    struct iap2_link_engine *engine = iap2_link_engine_new(&ch->config);
    uint8_t *chunk = malloc(RECEIVE_CHUNK_BYTES);
    if (!engine || !chunk) {
        finish(ch, "iAP2 out of memory");
        goto out;
    }
    iap2_link_set_trace(engine, link_trace, ch);
    LOGI(ch->tag, "link start: %s, window=%d zeroAck=%d controlSessionVersion=%d",
         ch->initiator ? "marker + SYN" : "marker, waiting for the peer's marker",
         ch->config.max_outgoing, ch->config.zero_ack, ch->config.control_session_version);
    iap2_link_start(engine, ch->initiator, iap2_now_ms());

    while (!is_closing(ch)) {
        drain_commands(ch, engine);
        iap2_link_advance_time(engine, iap2_now_ms());
        if (flush(ch, engine) != 0) {
            finish(ch, "iAP2 transport write failed");
            break;
        }
        if (!drain_events(ch, engine) || is_closing(ch))
            break;
        int64_t wait = RECEIVE_POLL_MS;
        int64_t next = iap2_link_next_deadline(engine);
        if (next != INT64_MAX) {
            int64_t until = next - iap2_now_ms();
            if (until < 0)
                until = 0;
            if (until < wait)
                wait = until;
        }
        if (wait < 1)
            wait = 1;
        int n = ch->stream->read(ch->stream, chunk, RECEIVE_CHUNK_BYTES, (int)wait);
        if (is_closing(ch))
            break;
        if (n < 0) {
            iap2_link_feed_eof(engine);
        } else if (n > 0) {
            cp_log_hex(CP_LOG_TRACE, ch->tag, "rx bytes", chunk, (size_t)n, 256);
            iap2_link_feed(engine, chunk, (size_t)n, iap2_now_ms());
        }
    }
    finish(ch, NULL);
out:
    free(chunk);
    iap2_link_engine_free(engine);
    return NULL;
}

struct iap2_channel *iap2_channel_open(struct cp_stream *stream,
                                       const struct iap2_link_config *config, int initiator,
                                       const char *name, iap2_artwork_cb on_artwork, void *user)
{
    struct iap2_channel *ch = calloc(1, sizeof(*ch));
    if (!ch)
        return NULL;
    ch->stream = stream;
    ch->config = *config;
    ch->initiator = initiator;
    ch->on_artwork = on_artwork;
    ch->user = user;
    snprintf(ch->tag, sizeof(ch->tag), "iap2-%s", name);
    iap2_deframer_init(&ch->deframer);
    iap2_ft_init(&ch->transfers);

    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_mutex_init(&ch->lock, NULL);
    pthread_mutex_init(&ch->send_lock, NULL);
    pthread_cond_init(&ch->cond, &attr);
    pthread_condattr_destroy(&attr);

    if (pthread_create(&ch->worker, NULL, pump, ch) != 0) {
        pthread_cond_destroy(&ch->cond);
        pthread_mutex_destroy(&ch->send_lock);
        pthread_mutex_destroy(&ch->lock);
        free(ch);
        return NULL;
    }
    return ch;
}

int iap2_channel_await_ready(struct iap2_channel *ch, int64_t timeout_ms)
{
    int64_t deadline = deadline_after(timeout_ms);
    pthread_mutex_lock(&ch->lock);
    while (!ch->ready && !ch->terminated && wait_until(ch, deadline))
        ;
    int rc = ch->terminated ? -1 : ch->ready ? 1 : 0;
    pthread_mutex_unlock(&ch->lock);
    return rc;
}

int iap2_channel_send(struct iap2_channel *ch, uint16_t message_id, const uint8_t *body, size_t len,
                      int64_t timeout_ms)
{
    size_t frame_len;
    uint8_t *frame = iap2_frame_encode(message_id, body, len, &frame_len);
    if (!frame)
        return -1;
    int64_t deadline = deadline_after(timeout_ms);
    int rc = 0;
    const char *failure = NULL;

    pthread_mutex_lock(&ch->send_lock);
    pthread_mutex_lock(&ch->lock);
    size_t chunk_size = (size_t)ch->peer_max_control_payload;
    if (ch->terminated || ch->closing || chunk_size == 0)
        rc = -1; /* not ready yet, or already over */
    for (size_t at = 0; rc == 0 && at < frame_len; at += chunk_size) {
        size_t n = frame_len - at < chunk_size ? frame_len - at : chunk_size;
        while (!ch->terminated && !ch->closing &&
               !(ch->command_count < MAX_PENDING_COMMANDS &&
                 n <= MAX_PENDING_COMMAND_BYTES - ch->command_bytes) &&
               wait_until(ch, deadline))
            ;
        if (ch->terminated || ch->closing) {
            rc = -1;
            break;
        }
        struct command *c = NULL;
        if (ch->command_count < MAX_PENDING_COMMANDS &&
            n <= MAX_PENDING_COMMAND_BYTES - ch->command_bytes)
            c = malloc(sizeof(*c) + n);
        if (!c) {
            /* A half-queued message cannot be taken back, so the link is
             * unusable from here. */
            failure = "iAP2 could not queue the complete CSM frame before its timeout";
            rc = -1;
            break;
        }
        c->next = NULL;
        c->session_id = IAP2_SESSION_CONTROL;
        c->len = n;
        memcpy(c->payload, frame + at, n);
        if (ch->command_tail)
            ch->command_tail->next = c;
        else
            ch->command_head = c;
        ch->command_tail = c;
        ch->command_count++;
        ch->command_bytes += n;
        pthread_cond_broadcast(&ch->cond);
    }
    pthread_mutex_unlock(&ch->lock);
    pthread_mutex_unlock(&ch->send_lock);

    if (failure)
        finish(ch, failure);
    if (rc == 0) {
        if (is_periodic_message(message_id)) {
            LOGT(ch->tag, "tx msg=0x%04x %s body=%zu", message_id, iap2_message_name(message_id),
                 len);
        } else {
            LOGD(ch->tag, "tx msg=0x%04x %s body=%zu", message_id, iap2_message_name(message_id),
                 len);
            if (is_loggable_body(message_id))
                cp_log_hex(CP_LOG_DEBUG, ch->tag, "tx body", body, len, HEX_DUMP_BYTES);
        }
    }
    free(frame);
    return rc;
}

int iap2_channel_recv(struct iap2_channel *ch, struct iap2_message *out, int64_t timeout_ms)
{
    int64_t deadline = deadline_after(timeout_ms);
    pthread_mutex_lock(&ch->lock);
    while (!ch->frame_head && !ch->terminated && wait_until(ch, deadline))
        ;
    /* Messages that arrived before the link ended are still delivered, so a
     * final AuthenticationFailed or similar is not lost to the EOF behind it. */
    struct frame_node *node = ch->frame_head;
    int rc = 0;
    if (node) {
        ch->frame_head = node->next;
        if (!ch->frame_head)
            ch->frame_tail = NULL;
        ch->frame_count--;
        ch->frame_bytes -= node->msg.len + IAP2_CSM_HEADER_BYTES;
        *out = node->msg;
        rc = 1;
    } else if (ch->terminated) {
        rc = -1;
    }
    pthread_mutex_unlock(&ch->lock);
    free(node);
    return rc;
}

int iap2_channel_is_closed(struct iap2_channel *ch)
{
    pthread_mutex_lock(&ch->lock);
    int closed = ch->terminated;
    pthread_mutex_unlock(&ch->lock);
    return closed;
}

const char *iap2_channel_failure(struct iap2_channel *ch)
{
    pthread_mutex_lock(&ch->lock);
    const char *failure = ch->failure;
    pthread_mutex_unlock(&ch->lock);
    return failure;
}

void iap2_channel_shutdown(struct iap2_channel *ch)
{
    pthread_mutex_lock(&ch->lock);
    if (!ch->closing) {
        ch->closing = 1;
        if (!ch->terminated)
            terminal_locked(ch, NULL);
    }
    pthread_mutex_unlock(&ch->lock);
    close_stream_once(ch);
}

void iap2_channel_close(struct iap2_channel *ch)
{
    iap2_channel_shutdown(ch);
    pthread_mutex_lock(&ch->lock);
    int join = !ch->worker_joined;
    ch->worker_joined = 1;
    pthread_mutex_unlock(&ch->lock);
    if (join)
        pthread_join(ch->worker, NULL);
}

void iap2_channel_free(struct iap2_channel *ch)
{
    if (!ch)
        return;
    iap2_channel_close(ch);
    while (ch->frame_head) {
        struct frame_node *node = ch->frame_head;
        ch->frame_head = node->next;
        free(node->msg.body);
        free(node);
    }
    iap2_deframer_free(&ch->deframer);
    iap2_ft_clear(&ch->transfers);
    pthread_cond_destroy(&ch->cond);
    pthread_mutex_destroy(&ch->send_lock);
    pthread_mutex_destroy(&ch->lock);
    free(ch);
}
