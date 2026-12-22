/*
 * The store behind cpl_meta.h: the iAP2 control threads merge 0x5001 into a
 * private copy (g_write), then publish it with one memcpy under g_publish.
 * Readers only try g_publish, so they never wait.
 *
 * The log (tag "meta") shows the decoded fields: Now Playing when its text or
 * state changes, and the first time each unknown parameter id is seen. Texts
 * (titles, artists, albums) are logged as their length only.
 */
#include "cpl_meta.h"
#include "cpl_meta_iap2.h"

#include <pthread.h>
#include <string.h>
#include <time.h>

#include "cp_log.h"
#include "iap2/iap2_messages.h"
#include "iap2/iap2_meta.h"

#define TAG "meta"
#define NOW_PLAYING_LOG_MS 1000 /* at most one Now Playing line a second */
#define NO_LINK (-1)

static pthread_mutex_t g_write = PTHREAD_MUTEX_INITIALIZER;   /* the fields below */
static pthread_mutex_t g_publish = PTHREAD_MUTEX_INITIALIZER; /* g_*_pub */

static struct cpl_now_playing g_np, g_np_pub;
static int g_inited;
static int g_data_link = NO_LINK; /* the link the data came from */

/* Logging state. */
static uint32_t g_np_logged_ms;
static int g_np_log_pending;
static unsigned g_np_count, g_refused, g_truncated;
/* Unknown parameter ids already logged: 0x5001 media, playback, top level.
 * Ids >= 64 share the last bit. */
static uint64_t g_unknown_seen[3];

uint32_t cpl_meta_now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)((uint64_t)t.tv_sec * 1000u + (uint64_t)t.tv_nsec / 1000000u);
}

uint32_t cpl_meta_position_ms(const struct cpl_now_playing *np)
{
    return iap2_now_playing_position(np, cpl_meta_now_ms());
}

static uint32_t next_seq(uint32_t seq)
{
    return seq + 1 ? seq + 1 : 1;
}

/* g_write held. */
static void empty_state(void)
{
    uint32_t np_seq = g_np.seq;
    memset(&g_np, 0, sizeof(g_np));
    g_np.seq = np_seq;
    g_np.artwork_id = 0xFF;
    g_data_link = NO_LINK;
    g_np_log_pending = 0;
    g_np_count = g_refused = g_truncated = 0;
    memset(g_unknown_seen, 0, sizeof(g_unknown_seen));
    g_inited = 1;
}

/* g_write held. */
static void publish_now_playing(void)
{
    g_np.seq = next_seq(g_np.seq);
    pthread_mutex_lock(&g_publish);
    g_np_pub = g_np;
    pthread_mutex_unlock(&g_publish);
}

int cpl_meta_get_now_playing(struct cpl_now_playing *out)
{
    int rc = 0;
    if (pthread_mutex_trylock(&g_publish) != 0)
        return -1;
    if (out->seq != g_np_pub.seq) {
        *out = g_np_pub;
        rc = 1;
    }
    pthread_mutex_unlock(&g_publish);
    return rc;
}

/* ---------------- Log ---------------- */

static void log_report(const char *what, const struct iap2_meta_report *r)
{
    g_truncated += r->truncated; /* counted for the "cleared" line, not logged each time */
    if (r->refused) {
        g_refused += r->refused;
        LOGW(TAG, "%s: %u parameter(s) refused (wrong size, or a string without its NUL), last id %u", what,
             r->refused, (unsigned)r->refused_id);
    }
    if (r->unknown) {
        unsigned id = r->unknown_id & 0xFF;
        unsigned t = (r->unknown_id >> 8) & 3; /* the group, in the high byte */
        if (t > 2)
            t = 2;
        uint64_t bit = (uint64_t)1 << (id < 63 ? id : 63);
        if (!(g_unknown_seen[t] & bit)) {
            g_unknown_seen[t] |= bit;
            LOGI(TAG, "%s: unknown parameter %u (group %u, %u bytes) skipped", what, id,
                 (unsigned)(r->unknown_id >> 8), (unsigned)r->unknown_len);
        }
    }
}

static void log_now_playing(uint32_t now)
{
    if (!CP_LOG_ON(CP_LOG_INFO))
        return;
    LOGI(TAG,
         "now playing: state=%u title=%u B artist=%u B album=%u B app=\"%s\" duration=%lums "
         "elapsed=%lums artwork=%u (%u updates)",
         (unsigned)g_np.state, cp_log_len(g_np.title), cp_log_len(g_np.artist),
         cp_log_len(g_np.album), g_np.app,
         (unsigned long)g_np.duration_ms, (unsigned long)iap2_now_playing_position(&g_np, now),
         (unsigned)g_np.artwork_id, g_np_count);
    g_np_logged_ms = now;
    g_np_log_pending = 0;
}

/* ---------------- Writer ---------------- */

void cpl_meta_on_iap2_message(void *user, enum iap2_link link, uint16_t message_id,
                              const uint8_t *body, size_t len)
{
    struct iap2_meta_report r;
    uint32_t now;
    int rc;
    (void)user;
    if (message_id != IAP2_MSG_NOW_PLAYING_UPDATE)
        return;
    memset(&r, 0, sizeof(r));
    now = cpl_meta_now_ms();

    pthread_mutex_lock(&g_write);
    if (!g_inited)
        empty_state();
    g_data_link = (int)link;
    /* Text and state changes are logged; the position alone is not. */
    uint32_t text = (1u << 1) | (1u << 4) | (1u << 6) | (1u << 12) | (1u << 26);
    g_np_count++;
    rc = iap2_now_playing_merge(&g_np, body, len, now, &r);
    if (rc < 0) {
        LOGW(TAG, "now playing: malformed update (%lu bytes) ignored", (unsigned long)len);
    } else {
        log_report("now playing", &r);
        if (rc > 0) {
            publish_now_playing();
            if ((r.changed & text) || (r.changed_playback & ~(1u << 1)))
                g_np_log_pending = 1;
            if (g_np_log_pending && now - g_np_logged_ms >= NOW_PLAYING_LOG_MS)
                log_now_playing(now);
        }
    }
    pthread_mutex_unlock(&g_write);
}

/* g_write held. */
static void reset_locked(void)
{
    int had = g_np.valid;
    if (had)
        LOGI(TAG, "cleared (%u now playing updates, %u refused, %u strings cut to fit)",
             g_np_count, g_refused, g_truncated);
    empty_state();
    if (had)
        publish_now_playing();
}

void cpl_meta_reset(void)
{
    pthread_mutex_lock(&g_write);
    reset_locked();
    pthread_mutex_unlock(&g_write);
}

void cpl_meta_link_closed(enum iap2_link link)
{
    pthread_mutex_lock(&g_write);
    if (g_data_link == NO_LINK || g_data_link == (int)link)
        reset_locked();
    pthread_mutex_unlock(&g_write);
}
