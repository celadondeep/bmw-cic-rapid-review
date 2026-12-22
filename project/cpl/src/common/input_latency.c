/* Input -> screen latency (input_latency.h). */
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "cp_log.h"
#include "input_latency.h"

#define TAG "input-latency"

volatile int il_rx_wait;
volatile int il_flip_wait;
static volatile unsigned g_flips;    /* il_flip calls; written by the flip thread only */

/* Count, sum and maximum (us) of one figure over the window. */
struct il_stat {
    unsigned n;
    int64_t sum, max;
};

enum { IL_FIRST, IL_STAMPED, IL_KINDS };

/* Answering frames waiting for their picture's flip, oldest first (one per sample; a burst can answer the next
 * sample before the last one's picture is on the glass). */
#define IL_FLIPQ 8u
struct il_flip_wait {
    uint64_t t0;       /* the sample's input */
    uint64_t thr;      /* the answering frame's arrival: a flip of a picture that arrived at or after it */
};
struct il_flip_queue {
    struct il_flip_wait q[IL_FLIPQ];
    unsigned head, tail;
};

struct il_window {
    uint64_t start;    /* 0: no window open */
    unsigned flips0;   /* g_flips at its start */
    unsigned inputs, samples, folded;
    struct il_stat rx[IL_KINDS], flip[IL_KINDS];
    struct il_stat c2p, p2c;   /* the stamped answer: input -> sender time, sender time -> arrival */
    unsigned rx_none[IL_KINDS], flip_none[IL_KINDS], unsynced;
};

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
    int open;
    int done[IL_KINDS];
    uint64_t t0;
} E;                                 /* the open sample */
static struct il_flip_queue F[IL_KINDS];
static struct il_window W;

uint64_t il_now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

static void stat_add(struct il_stat *s, int64_t v)
{
    if (!s->n || v > s->max)
        s->max = v;
    s->sum += v;
    s->n++;
}

static void flags(void)
{
    il_rx_wait = E.open;
    il_flip_wait = F[IL_FIRST].head != F[IL_FIRST].tail || F[IL_STAMPED].head != F[IL_STAMPED].tail;
}

static int older(uint64_t now, uint64_t then, uint64_t limit)
{
    return now > then && now - then > limit;
}

static void expire(uint64_t now)
{
    int k;
    if (E.open && older(now, E.t0, IL_EXPIRE_US)) {
        for (k = 0; k < IL_KINDS; k++)
            if (!E.done[k])
                W.rx_none[k]++;
        E.open = 0;
    }
    for (k = 0; k < IL_KINDS; k++)
        while (F[k].tail != F[k].head && older(now, F[k].q[F[k].tail % IL_FLIPQ].thr, IL_FLIP_EXPIRE_US)) {
            W.flip_none[k]++;
            F[k].tail++;
        }
}

static void window_open(uint64_t now)
{
    if (!W.start) {
        W.start = now ? now : 1;
        W.flips0 = g_flips;
    }
}

void il_input(uint64_t at_us)
{
    if (!CP_LOG_ON(CP_LOG_INFO))
        return;
    pthread_mutex_lock(&g_lock);
    expire(at_us);
    window_open(at_us);
    W.inputs++;
    if (E.open) {
        W.folded++;
    } else {
        E.open = 1;
        E.t0 = at_us;
        E.done[IL_FIRST] = E.done[IL_STAMPED] = 0;
        W.samples++;
    }
    flags();
    pthread_mutex_unlock(&g_lock);
}

static void flip_wait(int k, uint64_t t0, uint64_t thr)
{
    struct il_flip_queue *f = &F[k];
    if (f->head - f->tail == IL_FLIPQ) {
        W.flip_none[k]++;     /* full (no flips at all): the oldest is given up */
        f->tail++;
    }
    f->q[f->head % IL_FLIPQ].t0 = t0;
    f->q[f->head % IL_FLIPQ].thr = thr;
    f->head++;
}

void il_frame(uint64_t arrival_us, int synced, int64_t sender_us)
{
    if (!il_rx_wait)
        return;
    pthread_mutex_lock(&g_lock);
    expire(arrival_us);
    if (E.open && arrival_us >= E.t0) {
        if (!E.done[IL_FIRST]) {
            E.done[IL_FIRST] = 1;
            stat_add(&W.rx[IL_FIRST], (int64_t)(arrival_us - E.t0));
            flip_wait(IL_FIRST, E.t0, arrival_us);
        }
        if (!E.done[IL_STAMPED]) {
            if (!synced) {
                E.done[IL_STAMPED] = 1;
                W.unsynced++;
            } else if (sender_us >= (int64_t)E.t0) {
                E.done[IL_STAMPED] = 1;
                stat_add(&W.rx[IL_STAMPED], (int64_t)(arrival_us - E.t0));
                stat_add(&W.c2p, sender_us - (int64_t)E.t0);
                stat_add(&W.p2c, (int64_t)arrival_us - sender_us);
                flip_wait(IL_STAMPED, E.t0, arrival_us);
            }
        }
        if (E.done[IL_FIRST] && E.done[IL_STAMPED])
            E.open = 0;
    }
    flags();
    pthread_mutex_unlock(&g_lock);
}

void il_flip(uint64_t flip_us, uint64_t arrival_us)
{
    int k;
    g_flips++;
    if (!il_flip_wait)
        return;
    pthread_mutex_lock(&g_lock);
    expire(flip_us);
    for (k = 0; k < IL_KINDS; k++)
        while (F[k].tail != F[k].head && arrival_us >= F[k].q[F[k].tail % IL_FLIPQ].thr) {
            stat_add(&W.flip[k], (int64_t)(flip_us - F[k].q[F[k].tail % IL_FLIPQ].t0));
            F[k].tail++;
        }
    flags();
    pthread_mutex_unlock(&g_lock);
}

/* "avg/max ms (n)", or "- (0)". */
static const char *fmt_stat(char *b, size_t n, const struct il_stat *s)
{
    if (!s->n)
        snprintf(b, n, "- (0)");
    else
        snprintf(b, n, "%.0f/%.0f ms (%u)", (double)s->sum / s->n / 1000.0, (double)s->max / 1000.0, s->n);
    return b;
}

static const char *fmt_ms(char *b, size_t n, const struct il_stat *s)
{
    if (!s->n)
        snprintf(b, n, "-");
    else
        snprintf(b, n, "%.0f/%.0f", (double)s->sum / s->n / 1000.0, (double)s->max / 1000.0);
    return b;
}

static void fmt_flip(char *b, size_t n, const struct il_window *w, int k, unsigned flips)
{
    char s[48];
    if (!flips && !w->flip[k].n)
        snprintf(b, n, "no flips seen");
    else
        snprintf(b, n, "%s, no flip %u", fmt_stat(s, sizeof(s), &w->flip[k]), w->flip_none[k]);
}

static void window_log(const struct il_window *w, uint64_t now, unsigned flips)
{
    char first[48], stamped[48], c2p[32], p2c[32], ff[80], fs[80];
    unsigned exp_s = (unsigned)(IL_EXPIRE_US / 1000000u);
    fmt_stat(first, sizeof(first), &w->rx[IL_FIRST]);
    fmt_stat(stamped, sizeof(stamped), &w->rx[IL_STAMPED]);
    fmt_ms(c2p, sizeof(c2p), &w->c2p);
    fmt_ms(p2c, sizeof(p2c), &w->p2c);
    fmt_flip(ff, sizeof(ff), w, IL_FIRST, flips);
    fmt_flip(fs, sizeof(fs), w, IL_STAMPED, flips);
    LOGI(TAG, "timing input %.1f s: %u inputs, %u samples (%u folded) | first frame after: %s, none in %u s %u "
              "| its flip: %s | first frame stamped after: %s = input->stamp %s + stamp->arrival %s ms, none in %u s "
              "%u, unsynced %u | its flip: %s",
         (double)(now - w->start) / 1e6, w->inputs, w->samples, w->folded, first, exp_s, w->rx_none[IL_FIRST], ff,
         stamped, c2p, p2c, exp_s, w->rx_none[IL_STAMPED], w->unsynced, fs);
}

static int active(const struct il_window *w)
{
    int k;
    if (w->inputs || w->unsynced)
        return 1;
    for (k = 0; k < IL_KINDS; k++)
        if (w->rx[k].n || w->flip[k].n || w->rx_none[k] || w->flip_none[k])
            return 1;
    return 0;
}

/* Under the lock: takes the window out if it is to be logged (1), and starts the next one. */
static int window_take(uint64_t now, int force, struct il_window *out, unsigned *flips)
{
    int log;
    if (!W.start)
        return 0;
    if (!force && !older(now, W.start, IL_WINDOW_US - 1))
        return 0;
    log = active(&W);
    *out = W;
    *flips = g_flips - W.flips0;
    memset(&W, 0, sizeof(W));
    if (!force && (E.open || il_flip_wait))
        window_open(now);     /* answers still to come: they go into the next window */
    return log;
}

void il_tick(uint64_t now_us)
{
    struct il_window w;
    unsigned flips = 0;
    int log;
    pthread_mutex_lock(&g_lock);
    expire(now_us);
    flags();
    log = window_take(now_us, 0, &w, &flips);
    pthread_mutex_unlock(&g_lock);
    if (log)
        window_log(&w, now_us, flips);   /* outside the lock: frames and flips never wait on the log */
}

void il_end(uint64_t now_us)
{
    struct il_window w;
    unsigned flips = 0;
    int log;
    pthread_mutex_lock(&g_lock);
    expire(now_us);
    log = window_take(now_us, 1, &w, &flips);
    memset(&E, 0, sizeof(E));
    memset(F, 0, sizeof(F));
    flags();
    pthread_mutex_unlock(&g_lock);
    if (log)
        window_log(&w, now_us, flips);
}
