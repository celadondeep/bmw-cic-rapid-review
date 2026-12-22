/* Native 1280x480 picture route, host side (libcicplay, inside HmiMain): the L1 route, the only CarPlay video route.
 *
 * The DSP decodes the phone's H.264 and PCI-writes YCbCr 4:2:2 (UYVY family, host block fmt from l1_fmt()) into three
 * 1280x480 surfaces of our own on hardware layer L1 (gf 6), which Carmine converts to RGB (l1_layer.c). CPPlugin
 * calls these on the HMI thread (its executor tick, ~250 ms):
 *   cicplay_rgb_start()  at display start: l1_setup (libgf objects, the lmgrShowDisplayables hook, the three
 *                        surfaces, their PCI bus addresses inside Carmine BAR2), the mailbox host block, the flip
 *                        thread runs. Nothing of L1 is taken: the plugin shows its list {CPL_L1_CID_NONE} and calls
 *                        cicplay_l1_take(), or arms the flip thread to do both at the first picture
 *                        (cicplay_l1_arm), which then does not wait for the plugin's next tick. If L1 cannot be set up there is no picture: the start fails, the
 *                        capture stays (is bound back), the plugin stops the display with a text.
 *   cicplay_rgb_poll()   every tick: CPL_RGBST_* (rgb_mailbox / cpl_paths.h); l1_tick; moves the stop on: the
 *                        surfaces are freed here, once the DSP is idle.
 *   cicplay_rgb_stop()   L1 handed back at once (capture bound), enable 0; the surfaces stay until the DSP block
 *                        shows state 0 with done_seq unchanged for idle_ms (the DSP must never write into VRAM that
 *                        may belong to someone else). If the DSP never goes idle they stay (parked) and a later start
 *                        reuses them.
 * The flip thread (one per process, priority RGB_FLIP_PRIO) polls done_seq every poll_us; on a new picture: l1_flip
 * (the surface on the layer by registers, applied at a vsync), then ack_seq = done_seq. Three surfaces: the DSP
 * writes the next picture while that flip waits, into a surface that is neither on the layer nor the one being
 * flipped to (the ack window, rgb_mailbox.h CPR_VERSION 2); the flip is always to the newest done picture
 * (flip_poll). At each new done_seq it samples the backlog,
 * host sent (video_dsp.c's frame records of the session, rgb_mailbox.c) - the DSP's decoded, and at each flip the time
 * since access unit number decoded reached video_frame. Every RGB_LOG_EVERY flips one line. cicplay_rgb_poll asks
 * the phone for a key frame when the backlog stays >= backlog_high for backlog_ms, and at each configuration and
 * every first_kf_ms after it until the first picture flips (a still phone sends nothing: first_kf_ask).
 *
 * Any L1 failure while running (the DSP refusing the format, the take's unbind, gf_layer_update, a re-take after a
 * stall) is a route failure: capture bound back, FAILED, the plugin stops the display. No other route.
 * The capture hand-back on every exit path is l1_layer.c's (safety for the reversing camera). */
#include <dlfcn.h>
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "cp_log.h"
#include "cpl_paths.h"
#include "dsp_hooks.h"
#include "input_latency.h"
#include "l1_layer.h"
#include "rgb_mailbox.h"

#undef TAG                               /* the host tests include several of these files */
#define TAG "rgb"
#define RGB_W L1_W
#define RGB_H L1_H
#define RGB_LOG_EVERY 50
#define RGB_NBUF CPR_NBUF

/* Timings (the host test shortens them). */
struct rgb_timing {
    unsigned first_ms;   /* no DSP picture this long after the configuration: give up (the plugin stops the display) */
    unsigned idle_ms;    /* DSP state 0 and done_seq unchanged this long: idle (contract >= 200) */
    unsigned park_ms;    /* still busy after this long: say so once, keep the surfaces */
    unsigned poll_us;    /* flip thread's done_seq poll */
    unsigned update_fail_max;
    unsigned stall_ms;   /* shown, then no flip (or "same" report) this long while the DSP drops (or the phone sends): resync */
    unsigned stall_drops;
    unsigned backlog_high;   /* sent - decoded at the flips >= this ... */
    unsigned backlog_ms;     /* ... for longer than this: ask the phone for a key frame */
    unsigned backlog_gap_ms; /* at most one such request per this long */
    unsigned slow_flip_ms;   /* l1_flip (gf_layer_update) taking longer is counted (and the first ones logged) */
    unsigned first_kf_ms;    /* configured, no picture yet: ask the phone for a key frame again this often */
};
static struct rgb_timing g_t = {8000, 250, 3000, 1000, 5, 4000, 10, 10, 2000, 5000, 40, 1000};

enum { P_IDLE, P_RUN, P_RECONF, P_STOP, P_FAILED };

struct rgb_buf {
    unsigned sid;
    uint32_t bus;
};

static struct {
    pthread_mutex_t lock;            /* active, thread_idle, front, last_ack, fail */
    pthread_cond_t cond;
    int lock_ok;
    int phase;
    int have;                        /* L1's surfaces are made (until the DSP is idle after a stop) */
    const char *volatile take_fail;  /* the plugin's take failed: the route fails at the next poll */
    struct rgb_buf buf[RGB_NBUF];
    int front;                       /* buf[] index of the surface L1 was last given (flip thread while it runs); -1 none */
    int slot_buf[RGB_NBUF];          /* buf_bus[k] of the host block = buf[slot_buf[k]] */
    uint32_t cfg_seq, session, last_ack, stride;
    int flip_prio;                   /* the flip thread's priority (its start line; in every flips line) */
    unsigned session_gen;
    long long t_start, t_stop, q_since;
    uint32_t q_seq;
    int parked_told;
    /* flip thread */
    int thread_up, lmgr_tried;
    volatile int active, quit;
    int thread_idle;
    volatile int flipped_any;
    const char *volatile fail_code;
    volatile long long last_flip_ms; /* flip thread: last flip or "same" report (or the configuration) */
    volatile uint32_t drops_at_flip; /* the DSP's drops counter then */
    long long resync_ms;
    /* Backlog = host sent - DSP decoded, sampled by the flip thread at each new done_seq;
     * under lock (the HMI thread's poll acts on it). */
    int bl_state;                    /* -1 no sample yet, 0 the DSP reports no decoded count, 1 reported */
    int32_t bl_last;                 /* last sample */
    long long bl_high_since;         /* ms of the first sample >= backlog_high in a row; 0 = not high */
    uint32_t sent_at_flip;           /* host sent count at the last flip (or the configuration) */
    long long backlog_idr_ms;        /* HMI thread: last backlog key-frame request */
    volatile unsigned backlog_idrs;  /* backlog key-frame requests since the process started */
    long long first_kf_ms;           /* HMI thread: last key-frame request of this configuration before its first picture */
    volatile unsigned first_kfs;     /* such requests for this configuration (0 at configure) */
    /* cicplay_rgb_screen_wait (cicplay's worker): CarPlay's screen stream is being asked back after screen
     * mirroring; screen_back: it came back, the HMI thread starts the first-picture time again. */
    volatile int screen_wait, screen_back;
} R;

static long long now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long long)t.tv_sec * 1000000LL + t.tv_nsec / 1000;
}

static long long now_ms(void) { return now_us() / 1000; }

static void sleep_us(unsigned us)
{
    struct timespec t = {(time_t)(us / 1000000u), (long)(us % 1000000u) * 1000L};
    while (nanosleep(&t, &t) != 0 && errno == EINTR)
        ;
}

static int lock_init(void)
{
    if (R.lock_ok)
        return 0;
    if (pthread_mutex_init(&R.lock, NULL) != 0 || pthread_cond_init(&R.cond, NULL) != 0) {
        LOGE(TAG, "rgb.thread.lock_init: mutex/cond not created: no picture route");
        return -1;
    }
    R.thread_idle = 1;
    R.lock_ok = 1;
    return 0;
}

/* ---------------- flip thread ---------------- */
struct flip_stats {
    long long t0, last_poll;
    unsigned long flips, wrong_buf, stale, jumps, upd_fail;
    double p2f_sum, p2f_max, flip_sum, flip_max, period_sum;
    unsigned long periods;
    uint32_t dsp_drops0, last_err;
    /* backlog (sent - decoded) at each new done_seq, latency (flip - arrival of access unit
     * number decoded) at each flip: over the RGB_LOG_EVERY flips of a line */
    uint32_t sent, decoded, skipped, skipped0;
    /* "same" reports (DSP block +0x4c, CPR_D_SAME): the value acted on, a change waiting for its poll, the count
     * acted on since the last line */
    uint32_t same_seen, same_cand;
    int same_pend;
    unsigned long sames;
    double bl_sum, lat_sum, lat_max;
    int32_t bl_max;
    unsigned long bl_n, bl_neg, lat_n, lat_unknown, slow, slow_all;
    int bl_state;                    /* as R.bl_state, for the once-per-configuration lines */
    /* three buffers. older: done pictures never flipped because a newer one was done at the poll; two: polls
     * that found the DSP two pictures ahead of the ack; busy: flips at whose ack the DSP was already writing the next
     * picture (its state word 1) or had it done: it did not wait for this flip's vsync, which is what the third
     * buffer is for; ahead: of those, the ones with the next picture already done (flipped at the next poll); late: flips the hardware did not apply inside the RUF wait
     * (not acked, flipped again); torn: done_seqs acked whose surface L1 already showed,
     * flipped to at the poll before by a done_buf read ahead of its done_seq (not counted as flips) */
    unsigned long older, older0, two, two0, busy, busy0, ahead, ahead0, late, late0, torn, torn0;
    uint64_t cpu0_us;                /* the thread's CPU time at the last line */
};

/* The flip thread's own state between polls (flip_main copies it from and to R). */
struct flip_ctx {
    volatile uint32_t *mb;
    struct flip_stats s;
    uint32_t cfg, session, last_ack;
    int slot_buf[RGB_NBUF];
    int front;                       /* buf[] index L1 was last given (l1_flip), -1 none since the surfaces were made */
    int applied;                     /* that flip was applied (acked) in this run of the thread */
    unsigned fails;
    int stats;                       /* the timings only feed the per-50-flips line: none of them with logging off */
};

#ifndef __QNXNTO__
/* Host tests: called at the points of a poll where the DSP's writes can fall between the host's steps. */
enum { RGB_TP_SEQ, RGB_TP_BODY, RGB_TP_FLIPPED, RGB_TP_ACKED };
static void (*rgb_test_hook)(int point);
#define RGB_TP(p)                                                                                                      \
    do {                                                                                                               \
        if (rgb_test_hook)                                                                                             \
            rgb_test_hook(p);                                                                                          \
    } while (0)
#else
#define RGB_TP(p) ((void)0)
#endif

static uint64_t thread_cpu_us(void)
{
#ifdef CLOCK_THREAD_CPUTIME_ID
    struct timespec t;
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t) == 0)
        return (uint64_t)t.tv_sec * 1000000u + (uint64_t)(t.tv_nsec / 1000);
#endif
    return 0;
}

static void stats_log(struct flip_stats *s, volatile uint32_t *mb, long long now)
{
    unsigned n = RGB_LOG_EVERY;
    uint32_t drops = mb[CPR_D_DROPS];
    double secs = (double)(now - s->t0) / 1e6;
    uint64_t cpu = thread_cpu_us();
    char dec[256];
    if (s->bl_state == 1)
        snprintf(dec, sizeof dec,
                 "sent %u, decoded %u, skipped %u (+%u), backlog avg %.1f max %d AU (%lu samples, %lu "
                 "negative) | arrival-to-flip avg %.0f max %.0f ms (%lu flips, %lu unknown)",
                 (unsigned)s->sent, (unsigned)s->decoded, (unsigned)s->skipped, (unsigned)(s->skipped - s->skipped0),
                 s->bl_n ? s->bl_sum / s->bl_n : 0.0, (int)s->bl_max, s->bl_n, s->bl_neg,
                 s->lat_n ? s->lat_sum / s->lat_n : 0.0, s->lat_max, s->lat_n, s->lat_unknown);
    else
        snprintf(dec, sizeof dec, "sent %u, decoded/skipped not reported by the DSP", (unsigned)s->sent);
    LOGI(TAG, "flips %lu (+%u in %.1f s) | drops: DSP %u (+%u), host wrong-buffer %lu, stale %lu, "
              "seq jumps %lu, update errors %lu | poll-to-flip avg %.1f max %.1f ms | flip avg %.1f "
              "max %.1f ms, over %u ms %lu | poll period avg %.2f ms | DSP pictures %u, same %u (+%lu), UYVY conv %u us, "
              "pci %u us, last_err %u | %s | backlog key-frame asks %u | 3 buffers: %.1f fps, DSP writing the next "
              "picture at the ack %lu (+%lu), a newer picture done at the ack %lu (+%lu), DSP 2 ahead at the poll %lu "
              "(+%lu), older done pictures not flipped %lu (+%lu), flips not applied %lu (+%lu), pictures on L1 before their done_seq %lu "
              "(+%lu) | flip thread cpu %.1f ms (%.2f%%), prio %d",
         s->flips, n, secs, (unsigned)drops, (unsigned)(drops - s->dsp_drops0),
         s->wrong_buf, s->stale, s->jumps, s->upd_fail, s->p2f_sum / n, s->p2f_max, s->flip_sum / n,
         s->flip_max, g_t.slow_flip_ms, s->slow, s->periods ? s->period_sum / s->periods : 0.0,
         (unsigned)mb[CPR_D_PICTURES], (unsigned)mb[CPR_D_SAME], s->sames, (unsigned)mb[CPR_D_CONV_US],
         (unsigned)mb[CPR_D_PCI_US], (unsigned)mb[CPR_D_LAST_ERR], dec, R.backlog_idrs,
         secs > 0 ? (double)n / secs : 0.0, s->busy, s->busy - s->busy0, s->ahead, s->ahead - s->ahead0, s->two,
         s->two - s->two0, s->older, s->older - s->older0, s->late, s->late - s->late0, s->torn, s->torn - s->torn0,
         (double)(cpu - s->cpu0_us) / 1000.0, secs > 0 ? (double)(cpu - s->cpu0_us) / (secs * 1e4) : 0.0, R.flip_prio);
    s->sames = 0;
    s->t0 = now;
    s->cpu0_us = cpu;
    s->dsp_drops0 = drops;
    s->skipped0 = s->skipped;
    s->older0 = s->older;
    s->two0 = s->two;
    s->busy0 = s->busy;
    s->ahead0 = s->ahead;
    s->late0 = s->late;
    s->torn0 = s->torn;
    s->p2f_sum = s->p2f_max = s->flip_sum = s->flip_max = s->period_sum = 0;
    s->periods = 0;
    s->bl_sum = s->lat_sum = s->lat_max = 0;
    s->bl_max = 0;
    s->bl_n = s->bl_neg = s->lat_n = s->lat_unknown = s->slow = 0;
}

static void max_d(double *m, double v)
{
    if (v > *m)
        *m = v;
}

/* A new done_seq of ours: dec/skp were read right after it, sent/ssn (host) at the same time.
 * Returns 1 when the backlog is known (the DSP reports decoded), with it in *bl. */
static int backlog_sample(struct flip_stats *s, uint32_t seq, uint32_t dec, uint32_t skp, uint32_t sent,
                          int same_session, int32_t *bl)
{
    int state;
    int32_t b = 0;
    s->sent = sent;
    /* A DSP picture of this session has decoded >= 1 (the SEI's IDR); 0 = a DSP build without
     * the +0x70/+0x74 fields. */
    state = dec ? 1 : 0;
    if (state != s->bl_state) {
        if (state)
            LOGI(TAG, "DSP reports decoded %u skipped %u at done_seq %u (host sent %u): backlog stats and the "
                      "backlog key-frame request on",
                 (unsigned)dec, (unsigned)skp, (unsigned)seq, (unsigned)sent);
        else
            LOGW(TAG, "DSP block's decoded (+0x70) is 0 at done_seq %u: this DSP build does not report "
                      "decoded/skipped; backlog stats and the backlog key-frame request off",
                 (unsigned)seq);
        s->bl_state = state;
    }
    if (state && same_session) {
        s->decoded = dec;
        s->skipped = skp;
        b = (int32_t)(sent - dec);
        if (b < 0) {
            /* decoded ahead of sent: the two counts do not start at the same access unit */
            if (s->bl_neg++ < 10)
                LOGW(TAG, "rgb.dsp.backlog_negative: decoded %u > host sent %u at done_seq %u", (unsigned)dec,
                     (unsigned)sent, (unsigned)seq);
            b = 0;
        } else {
            s->bl_sum += b;
            s->bl_n++;
            if (b > s->bl_max)
                s->bl_max = b;
        }
    }
    pthread_mutex_lock(&R.lock);
    R.bl_state = state;
    if (state && same_session) {
        R.bl_last = b;
        if (b >= (int32_t)g_t.backlog_high) {
            if (!R.bl_high_since)
                R.bl_high_since = now_ms();
        } else {
            R.bl_high_since = 0;
        }
    } else {
        R.bl_high_since = 0;
    }
    pthread_mutex_unlock(&R.lock);
    *bl = b;
    return state && same_session;
}

/* The DSP's liveness and counters at a flip, or at a "same" report: the stall watch measures from here, the
 * backlog key-frame request reads R.bl_* (backlog_sample) */
static void live_mark(volatile uint32_t *mb, long long t_ms, uint32_t sent)
{
    R.last_flip_ms = t_ms;
    R.drops_at_flip = mb[CPR_D_DROPS];
    pthread_mutex_lock(&R.lock);
    R.sent_at_flip = sent;
    pthread_mutex_unlock(&R.lock);
}

/* done_seq unchanged at this poll: a "same" report? The DSP decoded a picture that the buffer it queued last
 * already shows (DSP block +0x4c counts them; it wrote its block for it, done_seq unchanged): nothing to flip,
 * but the DSP is live and its decoded count is new. Acted on once +0x4c is the same at two polls (the block's
 * body is one burst, +0x4c ahead of +0x70 decoded) and the block is this session's and configuration's, with
 * done_seq still the one acked: a backlog sample and the stall watch's mark, as at a flip. */
static void same_poll(struct flip_stats *s, volatile uint32_t *mb, uint32_t seq, uint32_t cfg, uint32_t session)
{
    uint32_t v = mb[CPR_D_SAME], dec, skp, sent, ssn;
    int32_t bl;
    if (v == s->same_seen) {
        s->same_pend = 0;
        return;
    }
    if (!s->same_pend || v != s->same_cand) {
        s->same_cand = v;
        s->same_pend = 1;
        return;
    }
    s->same_pend = 0;
    if (mb[CPR_D_MAGIC] != CPR_DSP_MAGIC || mb[CPR_D_SESSION] != session || mb[CPR_D_CFG_SEQ] != cfg ||
        mb[CPR_D_DONE_SEQ] != seq)
        return;                          /* not ours (yet): looked at again at the next poll */
    s->sames += v - s->same_seen;
    s->same_seen = v;
    dec = mb[CPR_D_DECODED];
    skp = mb[CPR_D_SKIPPED];
    sent = cpr_sent(&ssn);
    backlog_sample(s, seq, dec, skp, sent, ssn == session, &bl);
    if (R.flipped_any)
        live_mark(mb, now_ms(), sent);
}

static void thread_fail(const char *code)
{
    pthread_mutex_lock(&R.lock);
    R.fail_code = code;
    R.active = 0;
    pthread_mutex_unlock(&R.lock);
}

static void flip_begin(struct flip_ctx *c)
{
    volatile uint32_t *mb = c->mb = cpr_mailbox();
    memset(&c->s, 0, sizeof c->s);
    c->fails = 0;
    c->applied = 0;
    c->stats = CP_LOG_ON(CP_LOG_INFO);
    c->s.t0 = c->s.last_poll = now_us();
    c->s.cpu0_us = thread_cpu_us();
    c->s.dsp_drops0 = mb[CPR_D_DROPS];
    c->s.last_err = mb[CPR_D_LAST_ERR];
    c->s.same_seen = mb[CPR_D_SAME];
    c->s.bl_state = -1;
}

/* One poll (three buffers, CPR_VERSION 2). 0: go on;
 * -1: the route failed (thread_fail).
 *
 * The DSP may be up to CPR_AHEAD_MAX pictures past the ack: it writes the next picture while the flip to the last one
 * waits for its vsync. Always the newest done picture is flipped; an older done one that was never flipped is left
 * out (stats: older). The ack is one store, after l1_flip returned 0: the surface shown before is off the screen
 * then. Nothing is acked that was not flipped to and applied.
 *
 * The DSP writes the block's body (done_buf, decoded, ycc ...) before done_seq, so with the DSP ahead the body read
 * after done_seq = N can already be picture N + 1's. done_seq is read again after the body and the newer one taken;
 * if the DSP's second write has not landed yet, done_buf is N + 1's with done_seq N: that surface is complete (its
 * rows were written before its body), so it is flipped, and N is acked, which keeps the DSP off it and off the old
 * front. The next poll finds done_seq N + 1 on the surface L1 already shows: acked, counted (stats: again), not as a
 * flip. */
static int flip_poll(struct flip_ctx *c)
{
    volatile uint32_t *mb = c->mb;
    struct flip_stats *s = &c->s;
    uint32_t seq, seq2, k, err, dec, skp, ycc, ver, sent, ssn, d;
    long long seen = 0, t1 = 0, t2;
    int idx, rc, known, tries;
    int32_t bl;
    if (c->stats) {
        seen = now_us();
        s->period_sum += (double)(seen - s->last_poll) / 1000.0;
        s->periods++;
        s->last_poll = seen;
    }
    seq = mb[CPR_D_DONE_SEQ];           /* first: once it changed, the rest of the block is valid */
    err = mb[CPR_D_LAST_ERR];
    if (err != s->last_err) {
        LOGW(TAG, "DSP last_err %u (%s), was %u", (unsigned)err, cpr_err_name(err), (unsigned)s->last_err);
        s->last_err = err;
    }
    /* A DSP without the YCbCr output refuses the format with last_err 2 and echoes this session and
     * configuration. */
    if (err == CPR_ERR_FMT && mb[CPR_D_SESSION] == c->session && mb[CPR_D_CFG_SEQ] == c->cfg) {
        thread_fail("l1.dsp.fmt_refused");
        return -1;
    }
    /* A version-2 DSP that reads a host block of another version outputs nothing and says last_err 1 with the
     * session's echo. */
    if (err == CPR_ERR_HOST_BLOCK && mb[CPR_D_SESSION] == c->session) {
        LOGE(TAG, "rgb.dsp.version: the DSP refuses the host block (last_err 1; its contract version %u, this host's "
                  "%u): CPL/h264blob.bin and libcicplay.so are not of the same build. No picture, no other mode",
             (unsigned)mb[CPR_D_VER], (unsigned)CPR_VERSION);
        thread_fail("rgb.dsp.version");
        return -1;
    }
    l1_timer();
    if (seq == c->last_ack) {
        same_poll(s, mb, seq, c->cfg, c->session);
        return 0;
    }
    if (mb[CPR_D_MAGIC] != CPR_DSP_MAGIC || mb[CPR_D_SESSION] != c->session || mb[CPR_D_CFG_SEQ] != c->cfg) {
        if (s->stale++ % 200 == 0)
            LOGW(TAG, "rgb.flip.stale: done_seq %u with magic 0x%08x session 0x%08x cfg %u (ours "
                      "0x%08x cfg %u): not flipped",
                 (unsigned)seq, (unsigned)mb[CPR_D_MAGIC], (unsigned)mb[CPR_D_SESSION],
                 (unsigned)mb[CPR_D_CFG_SEQ], (unsigned)c->session, (unsigned)c->cfg);
        return 0;
    }
    /* The body, then done_seq again: a newer done_seq is taken instead (its body is in place before it). */
    for (tries = 0;; tries++) {
        RGB_TP(RGB_TP_SEQ);
        k = mb[CPR_D_DONE_BUF];
        dec = mb[CPR_D_DECODED];
        skp = mb[CPR_D_SKIPPED];
        ycc = mb[CPR_D_YCC];
        ver = mb[CPR_D_VER];
        RGB_TP(RGB_TP_BODY);
        seq2 = mb[CPR_D_DONE_SEQ];
        if (seq2 == seq)
            break;
        if (tries == CPR_AHEAD_MAX)
            return 0;                    /* done_seq keeps moving: not a DSP of this contract; the next poll says */
        seq = seq2;
    }
    d = seq - c->last_ack;
    if (d == 0)
        return 0;
    if (d > CPR_AHEAD_MAX) {
        /* Not ack + 1 or ack + 2: the DSP's count and ours disagree (e.g. it lost its state under the same session
         * id). Which surface is safe to show or to give away is not known: nothing flipped, nothing acked. The DSP
         * then drops (its ack window), and cicplay_rgb_poll's stall rule starts a new session. */
        if (s->jumps++ < 10)
            LOGW(TAG, "rgb.flip.seq_jump: done_seq %u with ack_seq %u (the contract allows ack + 1 and ack + 2): "
                      "not flipped, not acked",
                 (unsigned)seq, (unsigned)c->last_ack);
        return 0;
    }
    if (ver != CPR_VERSION) {
        LOGE(TAG, "rgb.dsp.version: done_seq %u from a DSP of contract version %u (+0x7c), this host's is %u: "
                  "CPL/h264blob.bin and libcicplay.so are not of the same build. Not flipped, not acked",
             (unsigned)seq, (unsigned)ver, (unsigned)CPR_VERSION);
        thread_fail("rgb.dsp.version");
        return -1;
    }
    if (k >= RGB_NBUF) {
        s->wrong_buf++;
        LOGE(TAG, "rgb.flip.wrong_buffer: done_seq %u says buf_bus[%u], there are %d: not flipped, not acked",
             (unsigned)seq, (unsigned)k, RGB_NBUF);
        thread_fail("rgb.flip.wrong_buffer");
        return -1;
    }
    /* decoded/skipped came with this done_seq (+0x48..+0x7b before +0x40..+0x47); the host's
     * sent at the same moment: the backlog the DSP is behind by. */
    sent = cpr_sent(&ssn);
    known = backlog_sample(s, seq, dec, skp, sent, ssn == c->session, &bl);
    t1 = now_us();
    /* The picture's surface on the layer (re-asserted while taken, else only noted), then the ack. */
    idx = c->slot_buf[k];
    rc = l1_flip(idx, ycc);
    t2 = now_us();
    if (rc == L1_FLIP_TAKE_FAILED) {
        thread_fail("l1.take.after_stall");
        return -1;
    }
    if (rc == L1_FLIP_LATE) {
        /* L1's registers name idx, but no vsync applied them in the RUF wait: the surface shown before may still be
         * scanned out, so the DSP is not told it is free. Flipped again (this picture or a newer one) at the next
         * poll. */
        c->front = idx;
        c->applied = 0;
        if (s->late++ < 10)
            LOGW(TAG, "rgb.flip.not_applied: done_seq %u (sid %u) written to L1, not applied after %.1f ms (no "
                      "vsync): not acked (ack_seq stays %u), flipped again",
                 (unsigned)seq, R.buf[idx].sid, (double)(t2 - t1) / 1000.0, (unsigned)c->last_ack);
        return 0;
    }
    if (rc != 0) {
        s->upd_fail++;
        if (++c->fails >= g_t.update_fail_max) {
            thread_fail("l1.gf.update");
            return -1;
        }
        return 0;                        /* not acked: tried again at the next poll */
    }
    c->fails = 0;
    RGB_TP(RGB_TP_FLIPPED);
    /* Before the ack is written: did the DSP go on without it? (statistics; state is 1 from before a transfer's
     * first row to its end) */
    if (mb[CPR_D_DONE_SEQ] != seq) {
        s->busy++;
        s->ahead++;
    } else if (mb[CPR_D_STATE] == 1) {
        s->busy++;
    }
    mb[CPR_H_ACK_SEQ] = seq;
    c->last_ack = seq;
    RGB_TP(RGB_TP_ACKED);
    if (c->applied && c->front == idx) {
        s->torn++;                       /* this picture's surface was flipped to before its done_seq came (above) */
        return 0;
    }
    c->front = idx;
    c->applied = 1;
    s->flips++;
    if (d > 1) {
        s->two++;
        s->older += d - 1;
    }
    if (c->stats) {
        double p2f = (double)(t2 - seen) / 1000.0, fl = (double)(t2 - t1) / 1000.0;
        uint64_t at;
        s->p2f_sum += p2f;
        s->flip_sum += fl;
        max_d(&s->p2f_max, p2f);
        max_d(&s->flip_max, fl);
        if (fl > (double)g_t.slow_flip_ms) {
            s->slow++;
            if (s->slow_all++ < 10)
                LOGI(TAG, "slow flip: l1_flip %.1f ms for done_seq %u (flip %lu)", fl, (unsigned)seq, s->flips);
        }
        /* The DSP outputs in decode order, so this picture is access unit number dec of
         * the session, or an earlier one if the decoder holds pictures back for reordering:
         * flip - arrival(dec) is a lower bound of the time from video_frame to the glass. */
        if (known && cpr_sent_arrival(c->session, dec, &at) == 0) {
            double lat = (double)(t2 - (long long)at) / 1000.0;
            s->lat_sum += lat;
            s->lat_n++;
            max_d(&s->lat_max, lat);
            il_flip((uint64_t)t2, at);     /* the knob latency's flip (input_latency.h) */
        } else if (known) {
            s->lat_unknown++;
        }
        if (!R.flipped_any)
            LOGI(TAG, "first DSP picture flipped: done_seq %u buf_bus[%u] (sid %u), flip %.1f ms, DSP "
                      "UYVY conv %u us pci %u us, decoded %u skipped %u, host sent %u, %lld ms after the "
                      "configuration, %u key-frame asks before it",
                 (unsigned)seq, (unsigned)k, R.buf[idx].sid, fl, (unsigned)mb[CPR_D_CONV_US],
                 (unsigned)mb[CPR_D_PCI_US], (unsigned)dec, (unsigned)skp, (unsigned)sent,
                 t2 / 1000 - R.t_start, R.first_kfs);
    }
    R.flipped_any = 1;
    live_mark(mb, t2 / 1000, sent);
    s->sames += mb[CPR_D_SAME] - s->same_seen;    /* the ones the flip came after: counted, nothing to wait for */
    s->same_seen = mb[CPR_D_SAME];
    s->same_pend = 0;
    if (c->stats && s->flips % RGB_LOG_EVERY == 0)
        stats_log(s, mb, t2);
    return 0;
}

/* Runs while R.active. Works on its context; R.front / R.last_ack are written back by the caller. */
static void flip_run(struct flip_ctx *c)
{
    struct flip_stats *s = &c->s;
    flip_begin(c);
    while (R.active) {
        sleep_us(g_t.poll_us);
        if (flip_poll(c) != 0)
            break;
    }
    LOGI(TAG, "flip thread paused after %lu flips (wrong-buffer %lu, update errors %lu, flips over %u ms %lu; DSP "
              "writing the next picture at the ack %lu, a newer picture done at the ack %lu, DSP 2 ahead at the poll "
              "%lu, older done pictures not flipped %lu, flips not applied %lu, pictures on L1 before their done_seq %lu); host sent %u, DSP "
              "decoded %u skipped %u, done_seq %u ack_seq %u",
         s->flips, s->wrong_buf, s->upd_fail, g_t.slow_flip_ms, s->slow_all, s->busy, s->ahead, s->two, s->older,
         s->late, s->torn, (unsigned)cpr_sent(NULL), (unsigned)c->mb[CPR_D_DECODED], (unsigned)c->mb[CPR_D_SKIPPED],
         (unsigned)c->mb[CPR_D_DONE_SEQ], (unsigned)c->last_ack);
}

/* The flip thread runs at priority 12, above the priority-11 receive/network threads so its 1 ms poll timer
 * fires promptly even under heavy SH4 load, and below cicaalive's main loop and the DRA300 writer (priority 13).
 * Each iteration sleeps at least poll_us (and during RUF waits) and performs only a few uncached reads (or four
 * register writes on a flip), so it uses negligible CPU and cannot starve HmiMain's priority-9 executor. Round
 * robin, as inherited. */
#define RGB_FLIP_PRIO 12

static void flip_prio(void)
{
    struct sched_param sp;
    int policy = -1, was;
    memset(&sp, 0, sizeof sp);
    pthread_getschedparam(pthread_self(), &policy, &sp);
    was = sp.sched_priority;
#ifdef __QNXNTO__
    if (was < RGB_FLIP_PRIO) {
        int rc;
        sp.sched_priority = RGB_FLIP_PRIO;
        rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
        pthread_getschedparam(pthread_self(), &policy, &sp);
        if (rc)
            LOGW(TAG, "rgb.flip.prio: priority %d refused (rc %d): the flip thread stays at %d (policy %d)",
                 RGB_FLIP_PRIO, rc, sp.sched_priority, policy);
        else
            LOGI(TAG, "flip thread up, priority %d -> %d (round robin, policy %d)", was, sp.sched_priority, policy);
        R.flip_prio = sp.sched_priority;
        return;
    }
#endif
    R.flip_prio = was;
    LOGI(TAG, "flip thread up, priority %d (policy %d)", was, policy);
}

static void *flip_main(void *arg)
{
    static struct flip_ctx c;            /* one flip thread per process */
    (void)arg;
    flip_prio();
    pthread_mutex_lock(&R.lock);
    for (;;) {
        int i;
        while (!R.active && !R.quit) {
            R.thread_idle = 1;
            pthread_cond_wait(&R.cond, &R.lock);
        }
        if (R.quit)
            break;
        R.thread_idle = 0;
        if (!R.lmgr_tried) {             /* this thread's own layermanager connection, once (cicplay_l1_arm) */
            R.lmgr_tried = 1;
            pthread_mutex_unlock(&R.lock);
            l1_thread_connect();
            pthread_mutex_lock(&R.lock);
        }
        c.front = R.front;
        c.last_ack = R.last_ack;
        c.cfg = R.cfg_seq;
        c.session = R.session;
        for (i = 0; i < RGB_NBUF; i++)
            c.slot_buf[i] = R.slot_buf[i];
        pthread_mutex_unlock(&R.lock);
        flip_run(&c);
        if (R.fail_code)
            l1_auto_back("route failed");    /* not left on screen until the plugin's next tick */
        pthread_mutex_lock(&R.lock);
        R.front = c.front;
        R.last_ack = c.last_ack;
    }
    R.thread_idle = 1;
    pthread_mutex_unlock(&R.lock);
    return NULL;
}

static int thread_ensure(void)
{
    pthread_t t;
    if (R.thread_up)
        return 0;
    if (pthread_create(&t, NULL, flip_main, NULL) != 0) {
        LOGE(TAG, "rgb.thread.create: errno %d", errno);
        return -1;
    }
    pthread_detach(t);                   /* lives as long as HmiMain; idles on R.cond */
    R.thread_up = 1;
    return 0;
}

static int thread_is_idle(void)
{
    int idle;
    pthread_mutex_lock(&R.lock);
    idle = R.thread_idle;
    pthread_mutex_unlock(&R.lock);
    return idle;
}

static void thread_pause(void)
{
    pthread_mutex_lock(&R.lock);
    R.active = 0;
    pthread_mutex_unlock(&R.lock);
}

/* ---------------- L1 surfaces (HMI thread) ---------------- */
static void surfaces_free(const char *why)
{
    if (!R.have)
        return;
    l1_surfaces_free();                  /* hands back first if needed */
    R.have = 0;
    memset(R.buf, 0, sizeof R.buf);
    LOGI(TAG, "L1 surfaces freed (%s)", why);
}

/* 0: L1's surfaces are R.buf[]. Else the capture is (stays) bound, the code logged once here. */
static int surfaces_setup(void)
{
    struct l1_surface s[L1_NSURF];
    const char *code = NULL;
    int i;
    if (l1_setup(s, &code) != 0) {
        l1_handback("L1 not set up");
        LOGE(TAG, "%s: L1 route not set up: no picture, the plugin stops the display (capture bound)",
             code ? code : "l1.setup");
        return -1;
    }
    for (i = 0; i < RGB_NBUF; i++) {
        R.buf[i].sid = s[i].info.sid;
        R.buf[i].bus = s[i].bus;
    }
    R.have = 1;
    for (i = 1; i < RGB_NBUF; i++)
        if (s[i].info.stride != s[0].info.stride) {
            LOGE(TAG, "l1.gf.stride: surfaces' strides %u (surface 0) and %u (surface %d) differ: no picture",
                 s[0].info.stride, s[i].info.stride, i);
            surfaces_free("stride");
            return -1;
        }
    R.stride = s[0].info.stride;
    R.front = -1;
    LOGI(TAG, "L1 route: %d UYVY surfaces on gf 6 (stride %u); the capture stays bound until the plugin takes L1",
         RGB_NBUF, R.stride);
    return 0;
}

static const char *fmt_name(uint32_t fmt)
{
    static const char *const ycc[16] = {
        "YCbCr 4:2:2 order 0 (Cb Y0 Cr Y1), stream range",  "YCbCr 4:2:2 order 1 (Y0 Cb Y1 Cr), stream range",
        "YCbCr 4:2:2 order 2 (Cr Y1 Cb Y0), stream range",  "YCbCr 4:2:2 order 3 (Y1 Cr Y0 Cb), stream range",
        "YCbCr 4:2:2 order 0, Cb/Cr swapped, stream range", "YCbCr 4:2:2 order 1, Cb/Cr swapped, stream range",
        "YCbCr 4:2:2 order 2, Cb/Cr swapped, stream range", "YCbCr 4:2:2 order 3, Cb/Cr swapped, stream range",
        "YCbCr 4:2:2 order 0 (Cb Y0 Cr Y1), BT.601 limited", "YCbCr 4:2:2 order 1 (Y0 Cb Y1 Cr), BT.601 limited",
        "YCbCr 4:2:2 order 2 (Cr Y1 Cb Y0), BT.601 limited", "YCbCr 4:2:2 order 3 (Y1 Cr Y0 Cb), BT.601 limited",
        "YCbCr 4:2:2 order 0, Cb/Cr swapped, BT.601 limited", "YCbCr 4:2:2 order 1, Cb/Cr swapped, BT.601 limited",
        "YCbCr 4:2:2 order 2, Cb/Cr swapped, BT.601 limited", "YCbCr 4:2:2 order 3, Cb/Cr swapped, BT.601 limited"};
    if ((fmt & ~(CPR_FMT_ORDER(3) | CPR_FMT_SWAPC | CPR_FMT_LIM)) != CPR_FMT_YCC422)
        return "unknown";
    return ycc[((fmt >> 8) & 3u) | ((fmt & CPR_FMT_SWAPC) ? 4u : 0u) | ((fmt & CPR_FMT_LIM) ? 8u : 0u)];
}

/* Configured, no picture of this configuration flipped yet: ask the phone for a key frame (HMI thread). The DSP
 * writes its block only for a picture it decodes while enable is 1; a phone whose screen is still sends nothing,
 * so if initial frames were decoded before enable went to 1, no picture would otherwise arrive. The IDR carries
 * this session's SEI (video_dsp.c, every IDR): the same id changes nothing on the DSP; a new cfg_seq makes rgbout
 * write its first picture whole and forced (all_dirty, have_t 0), so any one decoded picture shows. */
static void first_kf_ask(long long now)
{
    int asked;
    uint32_t ssn, sent = cpr_sent(&ssn);
    R.first_kf_ms = now;
    R.first_kfs++;
    asked = video_dsp_request_key_frame(KEY_FRAME_NEED);
    if (R.first_kfs == 1)
        LOGI(TAG, "rgb.dsp.first_key_frame: cfg_seq %u configured: key frame %s (ask 1; host sent %u, %s)",
             (unsigned)R.cfg_seq, asked ? "asked" : "NOT asked (no hook: no session)", (unsigned)sent,
             ssn == R.session ? "this session" : "another session");
    else
        LOGW(TAG, "rgb.dsp.first_key_frame: no DSP picture %lld ms after cfg_seq %u (host sent %u, DSP block "
                  "magic 0x%08x session 0x%08x decoded %u): key frame %s (ask %u, gives up at %u ms)",
             now - R.t_start, (unsigned)R.cfg_seq, (unsigned)sent, (unsigned)cpr_mailbox()[CPR_D_MAGIC],
             (unsigned)cpr_mailbox()[CPR_D_SESSION], (unsigned)cpr_mailbox()[CPR_D_DECODED],
             asked ? "asked" : "NOT asked (no hook: no session)", R.first_kfs, g_t.first_ms);
}

/* buf_bus[k] = buf[slot[k]] for a configuration made while L1 was last given buf[front] (-1: none yet): the other
 * two first, the front last. */
static void slots_for(int front, int slot[RGB_NBUF])
{
    int i, base = front < 0 ? 0 : (front + 1) % RGB_NBUF;
    for (i = 0; i < RGB_NBUF; i++)
        slot[i] = (base + i) % RGB_NBUF;
}

/* Host block for the current buffers; thread idle. The pictures after a new cfg_seq go to buf_bus[0], [1], [2], [0] ...
 * (the first two without an ack beyond this configuration's), so buf_bus[2] is the surface L1 was last given: the
 * front while L1 is taken, and what a take or re-assert would show. The DSP reaches it with its third picture, which
 * needs the ack of the first: the flip thread's, after a surface of this configuration is on the layer and applied.
 * A picture that was done but not flipped when the thread paused sits in one of the other two: overwritten. */
static void configure(void)
{
    volatile uint32_t *mb = cpr_mailbox();
    struct cpr_config c;
    unsigned gen;
    int i, slot[RGB_NBUF];
    uint32_t session = cpr_session(&gen), seq = mb[CPR_D_DONE_SEQ];
    /* The DSP's done_seq for this session: 0 after a new session id (it resets), else what its
     * block shows (it keeps counting across cfg_seq changes). */
    uint32_t ack = mb[CPR_D_MAGIC] == CPR_DSP_MAGIC && session && mb[CPR_D_SESSION] == session ? seq : 0;
    memset(&c, 0, sizeof(c));
    if (++R.cfg_seq == 0)
        R.cfg_seq = 1;
    c.cfg_seq = R.cfg_seq;
    c.fmt = l1_fmt();
    c.width = RGB_W;
    c.height = RGB_H;
    c.stride = R.stride;
    slots_for(R.front, slot);
    for (i = 0; i < RGB_NBUF; i++)
        c.buf_bus[i] = R.buf[slot[i]].bus;
    c.ack_seq = ack;
    pthread_mutex_lock(&R.lock);
    for (i = 0; i < RGB_NBUF; i++)
        R.slot_buf[i] = slot[i];
    R.last_ack = ack;
    R.session = session;
    R.session_gen = gen;
    R.flipped_any = 0;
    R.fail_code = NULL;
    R.bl_state = -1;
    R.bl_last = 0;
    R.bl_high_since = 0;
    R.sent_at_flip = cpr_sent(NULL);
    R.first_kfs = 0;
    pthread_mutex_unlock(&R.lock);
    cpr_host_configure(&c);
    R.t_start = now_ms();
    R.last_flip_ms = R.t_start;
    R.drops_at_flip = mb[CPR_D_DROPS];
    LOGI(TAG, "host block: version %u cfg_seq %u session 0x%08X fmt 0x%x (%s) %ux%u stride %u buf_bus[0] 0x%08x (sid %u) "
              "buf_bus[1] 0x%08x (sid %u) buf_bus[2] 0x%08x (sid %u%s) ack_seq %u, enable 1; mailbox bus 0x%08X",
         (unsigned)CPR_VERSION, (unsigned)c.cfg_seq, (unsigned)session, (unsigned)c.fmt, fmt_name(c.fmt),
         (unsigned)c.width, (unsigned)c.height, (unsigned)c.stride, (unsigned)c.buf_bus[0], R.buf[slot[0]].sid,
         (unsigned)c.buf_bus[1], R.buf[slot[1]].sid, (unsigned)c.buf_bus[2], R.buf[slot[2]].sid,
         R.front < 0 ? "" : ", L1's last: the front while taken", (unsigned)ack, (unsigned)cpr_mailbox_bus());
    if (!session)
        LOGW(TAG, "no stream session yet: the DSP ignores the block until video_dsp's SEI; reconfigured then");
    pthread_mutex_lock(&R.lock);
    R.active = 1;
    pthread_cond_signal(&R.cond);
    pthread_mutex_unlock(&R.lock);
    /* After enable 1: the requested IDR arrives ~100+ ms later with the block already readable. Also at P_RECONF:
     * a new session's IDR may have arrived during the quiesce. Not while CarPlay's screen is being asked back
     * (screen_wait): asked at once when it is back. */
    if (R.screen_wait)
        R.first_kf_ms = R.t_start;
    else
        first_kf_ask(R.t_start);
}

/* Enable 0 and the flip thread paused; quiesced() then says when the DSP is idle. */
static void quiesce_begin(int phase)
{
    volatile uint32_t *mb = cpr_mailbox();
    thread_pause();
    if (phase != P_RECONF)
        l1_handback(phase == P_STOP ? "route stop" : "route failed");
    cpr_host_disable();
    R.phase = phase;
    R.q_since = now_ms();
    R.q_seq = mb[CPR_D_DONE_SEQ];
    R.parked_told = 0;
}

static int quiesced(long long now)
{
    volatile uint32_t *mb = cpr_mailbox();
    uint32_t seq = mb[CPR_D_DONE_SEQ], st = mb[CPR_D_STATE];
    /* state is written at the first strip, before the block's magic exists: it counts even
     * with no magic. */
    if (seq != R.q_seq || st != 0) {
        R.q_seq = seq;
        R.q_since = now;
    }
    return thread_is_idle() && st == 0 && now - R.q_since >= (long long)g_t.idle_ms;
}

static void dsp_block_log(const char *why)
{
    volatile uint32_t *mb = cpr_mailbox();
    LOGW(TAG, "%s: DSP block magic 0x%08x done_seq %u done_buf %u pictures %u drops %u state %u last_err %u (%s) "
              "session 0x%08X cfg %u; host session 0x%08X cfg %u",
         why, (unsigned)mb[CPR_D_MAGIC], (unsigned)mb[CPR_D_DONE_SEQ], (unsigned)mb[CPR_D_DONE_BUF],
         (unsigned)mb[CPR_D_PICTURES], (unsigned)mb[CPR_D_DROPS], (unsigned)mb[CPR_D_STATE],
         (unsigned)mb[CPR_D_LAST_ERR], cpr_err_name(mb[CPR_D_LAST_ERR]), (unsigned)mb[CPR_D_SESSION],
         (unsigned)mb[CPR_D_CFG_SEQ], (unsigned)mb[CPR_H_SESSION], (unsigned)mb[CPR_H_CFG_SEQ]);
}

static void fail(const char *code)
{
    LOGE(TAG, "%s: picture route failed (capture bound back), the plugin stops the display", code);
    dsp_block_log(code);
    quiesce_begin(P_FAILED);
}

/* ---------------- exported (CPPlugin, HMI thread) ---------------- */
int cicplay_rgb_start(void)
{
    if (lock_init() != 0)
        return -1;
    if (!cpr_ready() || !cpr_stream_on()) {
        LOGW(TAG, "rgb.start.not_offered: this session did not offer the native route");
        return -1;
    }
    switch (R.phase) {
    case P_RUN:
    case P_RECONF:
        LOGW(TAG, "start: already running");
        return 0;
    case P_FAILED:
        LOGW(TAG, "rgb.start.failed_state: stop the failed route first");
        return -3;
    case P_STOP:
        /* The last stop is still waiting for the DSP: keep the surfaces, configure again
         * once the DSP is idle. WAIT (not SHOWING) until a picture of this display is flipped:
         * the front buffer holds the last display's. */
        R.phase = P_RECONF;
        R.flipped_any = 0;
        LOGI(TAG, "start during a stop: L1 surfaces reused once the DSP is idle");
        return 0;
    default:
        break;
    }
    if (thread_ensure() != 0)
        return -4;
    if (R.have)
        LOGI(TAG, "start: L1 surfaces still there from the last session (parked): reused");
    else if (surfaces_setup() != 0)
        return -5;
    if (!thread_is_idle()) {             /* cannot happen from P_IDLE; checked anyway */
        quiesce_begin(P_RECONF);
        return 0;
    }
    configure();
    R.phase = P_RUN;
    return 0;
}

int cicplay_rgb_poll(void)
{
    long long now = now_ms();
    if (!R.lock_ok)
        return CPL_RGBST_IDLE;
    l1_tick();
    if (R.take_fail && (R.phase == P_RUN || R.phase == P_RECONF)) {
        const char *code = R.take_fail;
        R.take_fail = NULL;
        fail(code);
        return CPL_RGBST_FAILED;
    }
    switch (R.phase) {
    case P_RUN: {
        unsigned gen;
        const char *code = R.fail_code;
        if (code) {
            fail(code);
            return CPL_RGBST_FAILED;
        }
        /* CarPlay's screen stream came back after screen mirroring: its first picture gets the whole first_ms
         * from now, and is asked for at once (as ask 1). */
        if (R.screen_back) {
            R.screen_back = 0;
            if (!R.flipped_any) {
                LOGI(TAG, "rgb.dsp.screen_back: CarPlay's screen is back %lld ms after cfg_seq %u: its first picture "
                          "is waited for %u ms from now",
                     now - R.t_start, (unsigned)R.cfg_seq, g_t.first_ms);
                R.t_start = now;
                R.first_kf_ms = 0;
                R.first_kfs = 0;
            }
        }
        /* While the phone is asked for CarPlay's screen stream again (screen_wait) it has no stream to send a
         * picture on: no give-up and no key frame asks until it is back, or the asking has ended without it (then
         * the give-up counts from the configuration, as always). */
        if (!R.flipped_any && !R.screen_wait && now - R.t_start > (long long)g_t.first_ms) {
            volatile uint32_t *mb = cpr_mailbox();
            if (mb[CPR_D_MAGIC] != CPR_DSP_MAGIC || mb[CPR_D_SESSION] != R.session || mb[CPR_D_CFG_SEQ] != R.cfg_seq)
                LOGE(TAG, "rgb.dsp.no_picture: the DSP never wrote its block for this configuration (magic 0x%08x, "
                          "session echo 0x%08x, cfg echo %u, ours cfg %u): it decodes nothing, or its image "
                          "(CPL/h264blob.bin) speaks another contract version than this host block's %u and takes the "
                          "block as not its own (no mixed mode)",
                     (unsigned)mb[CPR_D_MAGIC], (unsigned)mb[CPR_D_SESSION], (unsigned)mb[CPR_D_CFG_SEQ],
                     (unsigned)R.cfg_seq, (unsigned)CPR_VERSION);
            fail("rgb.dsp.no_picture");
            return CPL_RGBST_FAILED;
        }
        cpr_session(&gen);
        if (gen != R.session_gen) {
            LOGI(TAG, "new stream session: configuring again once the DSP is idle");
            quiesce_begin(P_RECONF);
            return R.flipped_any ? CPL_RGBST_SHOWING : CPL_RGBST_WAIT;
        }
        /* Still no picture: ask again every first_kf_ms (1 s). A successful key-frame request decodes and flips
         * well within 1 s, while avoiding excessive IDR traffic (~27 KB each, heavier on the SH4 and DSP than a P
         * frame; the worker sends at most one per 500 ms anyway). Up to 8 asks fit in first_ms; the
         * rgb.dsp.no_picture check above stays the end of it. */
        if (!R.flipped_any && !R.screen_wait && now - R.first_kf_ms >= (long long)g_t.first_kf_ms) {
            first_kf_ask(now);
            return CPL_RGBST_WAIT;
        }
        {
            int bl_state;
            int32_t bl_last;
            long long high_since;
            uint32_t sent_at_flip, ssn, sent = cpr_sent(&ssn), rose, dropped;
            pthread_mutex_lock(&R.lock);
            bl_state = R.bl_state;
            bl_last = R.bl_last;
            high_since = R.bl_high_since;
            sent_at_flip = R.sent_at_flip;
            pthread_mutex_unlock(&R.lock);
            rose = ssn == R.session && (int32_t)(sent - sent_at_flip) > 0 ? sent - sent_at_flip : 0;   /* sent can fall: cpr_reader_dropped */
            dropped = cpr_mailbox()[CPR_D_DROPS] - R.drops_at_flip;
            /* last_flip_ms: the last flip or "same" report (a still screen flips nothing: same_poll).
             * Pictures stopped (a) while the DSP keeps dropping: its done_seq and our ack_seq
             * disagree (e.g. the shim lost its state under the same session id); or (b) while the
             * phone keeps sending and the DSP outputs nothing (neither a flip nor a "same" report
             * for stall_ms): either it is frozen, lost access units before the decoder, or is
             * replacing waiting pictures without writing D_DROPS. A healthy backlogged DSP
             * still flips every picture, so last_flip_ms stays fresh; if flips stopped for
             * stall_ms, resync even if the last sample before the stall was >= backlog_high. */
            if (R.flipped_any && now - R.last_flip_ms > (long long)g_t.stall_ms && now - R.resync_ms > 5000 &&
                (dropped >= g_t.stall_drops || (bl_state == 1 && rose >= g_t.stall_drops))) {
                int asked;
                R.resync_ms = now;
                dsp_block_log("rgb.dsp.stalled");
                l1_pause("DSP stall");
                cpr_session_begin();
                asked = video_dsp_request_key_frame(KEY_FRAME_NEED);
                LOGW(TAG, "rgb.dsp.stalled: no picture for %lld ms while the DSP dropped %u and the host sent %u "
                          "access units (last backlog %d): new session id, key frame %s",
                     now - R.last_flip_ms, (unsigned)dropped, (unsigned)rose, (int)bl_last,
                     asked ? "asked" : "NOT asked (no hook: no session)");
                return CPL_RGBST_SHOWING;
            }
            /* The DSP is behind by >= backlog_high access units at every flip for backlog_ms (or
             * flips stopped after such a sample): a fresh IDR lets it catch up (the shim may drop
             * what precedes it). Same path as cicaalive's requests: the worker sends the phone
             * forceKeyFrame (at most every 500 ms); the phone's repeated avcC leaves the ring as
             * it is, the IDR carries this session's SEI again (no reset). A catch-up ask: screen
             * mirroring has no fresh IDR to give, so there it is not served. */
            if (high_since && now - high_since > (long long)g_t.backlog_ms &&
                now - R.backlog_idr_ms > (long long)g_t.backlog_gap_ms) {
                int asked;
                R.backlog_idr_ms = now;
                asked = video_dsp_request_key_frame(KEY_FRAME_CATCH_UP);
                R.backlog_idrs++;
                LOGW(TAG, "rgb.dsp.backlog: the DSP is %d access units behind (>= %u at every flip for %lld ms; "
                          "host sent %u, %lld ms since the last flip or same): key frame %s (%u so far)",
                     (int)bl_last, g_t.backlog_high, now - high_since, (unsigned)sent, now - R.last_flip_ms,
                     asked ? "asked" : "NOT asked (no hook: no session)", R.backlog_idrs);
            }
        }
        return R.flipped_any ? CPL_RGBST_SHOWING : CPL_RGBST_WAIT;
    }
    case P_RECONF:
        /* WAIT: a display started during a stop must not be shown before its own first
         * picture; a display already shown stays shown (the plugin acts on SHOWING once). */
        if (quiesced(now)) {
            configure();
            R.phase = P_RUN;
        }
        return CPL_RGBST_WAIT;
    case P_STOP:
        if (quiesced(now)) {
            LOGI(TAG, "stop: DSP idle (state 0, done_seq %u for %u ms) %lld ms after enable 0", (unsigned)R.q_seq,
                 g_t.idle_ms, now - R.t_stop);
            surfaces_free("DSP idle");
            R.phase = P_IDLE;
            return CPL_RGBST_IDLE;
        }
        if (!R.parked_told && now - R.t_stop > (long long)g_t.park_ms) {
            R.parked_told = 1;
            dsp_block_log("rgb.stop.dsp_busy");
            LOGE(TAG, "rgb.stop.dsp_busy: DSP not idle %u ms after enable 0: the L1 surfaces stay (parked) until it "
                      "is (L1 handed back)",
                 g_t.park_ms);
        }
        return CPL_RGBST_STOPPING;
    case P_FAILED:
        return CPL_RGBST_FAILED;
    default:
        return CPL_RGBST_IDLE;
    }
}

/* ---------------- L1 exports (CPPlugin, HMI thread; release also from destroy) ---------------- */
/* CPL_L1ST_*: OFF unless the route runs (surfaces made, not idle). */
int cicplay_l1_state(void)
{
    if (!R.lock_ok || !R.have || R.phase == P_IDLE || R.phase == P_FAILED || R.phase == P_STOP)
        return CPL_L1ST_OFF;
    return l1_state();
}

/* The plugin's list {CPL_L1_CID_NONE} is shown: unbind (once) and re-assert. 0 taken, 1 later by itself (blocked
 * or paused), -1 failed: the route fails at the next poll (capture bound back; the plugin stops the display). */
int cicplay_l1_take(void)
{
    int rc;
    if (cicplay_l1_state() == CPL_L1ST_OFF)
        return -1;
    rc = l1_take();
    if (rc < 0 && !R.take_fail)
        R.take_fail = "l1.take.unbind";
    return rc;
}

/* Right after cicplay_rgb_start: the flip thread shows {CPL_L1_CID_NONE} and takes L1 itself at the first picture fn
 * allows, and gives the screen back as soon as fn says no, also after cicplay_l1_take (l1_layer.h l1_arm). 0 armed. */
int cicplay_l1_arm(int (*fn)(int ev))
{
    if (cicplay_l1_state() == CPL_L1ST_OFF)
        return -1;
    return l1_arm(fn);
}

/* After cicplay_l1_release or before the plugin's own show: 0 the flip thread has shown nothing, 1 it has (HmiMain's list
 * is to go back), 2 it has and its list is still the one shown. */
int cicplay_l1_auto_end(void) { return R.lock_ok ? l1_auto_end() : 0; }

/* Every way out of the screen: re-asserts off, L1 off, the capture bound back. Idempotent, any time. */
void cicplay_l1_release(const char *why)
{
    l1_handback(why && why[0] ? why : "plugin");
}

/* Right after each show list of the plugin's own. */
void cicplay_l1_assert(const char *why) { l1_assert(why); }

/* dsp_hooks.h. screen_back is set before screen_wait is cleared, so a poll in between never gives up on the old
 * first-picture time. */
void cicplay_rgb_screen_wait(int waiting, int back)
{
    if (!waiting && back)
        R.screen_back = 1;
    if (R.screen_wait == !!waiting)
        return;
    R.screen_wait = !!waiting;
    if (waiting)
        LOGI(TAG, "rgb.dsp.screen_wait: CarPlay's screen is being asked back after screen mirroring: no first-picture "
                  "give-up and no key frame asks until it is");
    else
        LOGI(TAG, "rgb.dsp.screen_wait: ended (%s)",
             back ? "the screen is back" : "not given back: the first-picture give-up counts from the configuration");
}

/* HmiMain's show lists on display 0 so far: the plugin's menu_hold re-shows only after one (each list without cid 28
 * disables gf 6 in layermanager). */
unsigned long cicplay_l1_hmi_shows(void) { return l1_hmi_shows(); }

void cicplay_rgb_stop(void)
{
    if (!R.lock_ok)
        return;
    if (R.phase == P_RUN || R.phase == P_RECONF || R.phase == P_FAILED) {
        int from = R.phase;
        quiesce_begin(P_STOP);
        R.t_stop = R.q_since;
        LOGI(TAG, "stop: L1 handed back, enable 0 (from %s); surfaces freed once the DSP is idle",
             from == P_FAILED ? "failed" : from == P_RECONF ? "reconfigure" : "running");
    }
}

#undef TAG
