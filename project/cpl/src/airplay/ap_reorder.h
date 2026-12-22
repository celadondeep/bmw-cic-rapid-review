/* Puts a UDP audio stream's packets back in sequence order. Over Wi-Fi iOS's stream 102 can arrive
 * out of order by several packets; a decoder with state
 * (AAC-LC, Opus) must not be fed backwards. In-order packets pass straight through without a copy.
 * Behind a gap, packets are held until the missing one comes, the gap is wait_ms old, or a packet
 * arrives that no longer fits the window; then the missing ones are reported as lost.
 * One thread; the callbacks run inside put and poll. */
#ifndef AP_REORDER_H
#define AP_REORDER_H

#include <stddef.h>
#include <stdint.h>

#define AP_REORDER_SLOTS 64u           /* a power of two; 1365 ms of AAC-LC at 48 kHz */
#define AP_REORDER_MAX_PAYLOAD 4096u

struct ap_reorder;

struct ap_reorder_ops {
    /* The next packet in order. */
    void (*deliver)(void *user, const uint8_t *data, size_t len, uint32_t timestamp, uint16_t seq);
    /* count packets from seq on will not come (count < AP_REORDER_SLOTS; a longer jump is a new
     * start of the stream and is not reported). */
    void (*lost)(void *user, uint16_t seq, unsigned count);
};

struct ap_reorder_stats {
    unsigned long reordered;           /* arrived after a later packet, in time */
    unsigned long late;                /* arrived after being given up, or twice: dropped */
    unsigned long lost;
    unsigned long resyncs;             /* sequence jumps too long for the window */
    unsigned max_held;                 /* most packets behind a gap */
};

struct ap_reorder *ap_reorder_new(const struct ap_reorder_ops *ops, void *user, unsigned wait_ms);
void ap_reorder_free(struct ap_reorder *r);

void ap_reorder_put(struct ap_reorder *r, uint16_t seq, uint32_t timestamp, const uint8_t *data,
                    size_t len, uint64_t now_ns);
/* Gives up a gap that is old enough. Returns the ms until it must be called again (>= 1), or -1
 * while nothing is held. */
int ap_reorder_poll(struct ap_reorder *r, uint64_t now_ns);
/* Another wait_ms from now on, also for a gap that is there already. */
void ap_reorder_set_wait(struct ap_reorder *r, unsigned wait_ms);
/* For asking the sender again: the first run of packets that are missing before a held one, were asked
 * for fewer than max_asks times and not within the last again_ms. Marks them as asked for and returns how
 * many there are from *seq on, or 0. Call it until it returns 0. */
unsigned ap_reorder_missing(struct ap_reorder *r, uint64_t now_ns, unsigned again_ms, unsigned max_asks,
                            uint16_t *seq);
/* 1 if packet seq is missing and was asked for, else 0 (it came, was given up, or the sequence started anew). */
int ap_reorder_awaits(struct ap_reorder *r, uint16_t seq);
/* Drops what is held; the next packet starts the sequence anew. */
void ap_reorder_reset(struct ap_reorder *r);

const struct ap_reorder_stats *ap_reorder_stats(const struct ap_reorder *r);

/* The playout hold: after ap_reorder, holds a compressed stream's units (in sequence order) and
 * releases each at its RTP time: the first unit of a run lead_ms after it arrived, every later one
 * (its timestamp - the first's) / rate after that. Over Wi-Fi iOS sends stream 102 in bursts that
 * can arrive up to ~0.7 s late; it asks for latencyMs 1000 to cover that, and the output's own
 * buffer (out_ms, the DRA300 FIFO's 200 ms) is only for its own wake-ups. So the output gets the
 * units at the pace they play, whenever they came.
 *   - A unit that comes after its release time goes out at once (the output's buffer covers it and
 *     refills from it). One more than out_ms late (the output ran dry): the schedule moves that much
 *     later, so what follows comes paced again, not as one burst onto a re-priming output; the lead
 *     grows by it (at most AP_PLAYOUT_LEAD_MAX_MS).
 *   - More than lead + out_ms late (the phone paused) or more than AP_PLAYOUT_JUMP_MS too early (its
 *     timestamps jumped): a new run, lead_ms from this unit.
 *   - Clock drift: every AP_PLAYOUT_TRACK_MS the earliest unit's wait (release - arrival) is compared
 *     with the lead; the schedule moves by an eighth of the difference, at most AP_PLAYOUT_TRACK_PPM of
 *     the time, so the release follows the phone's clock, not ours.
 *   - Lost units (ap_reorder's lost) keep their place: reported when their release time comes.
 * One thread; the callbacks run inside put, lost and poll. */
#define AP_PLAYOUT_SLOTS 256u          /* a power of two; 5.5 s of AAC-LC at 48 kHz */
#define AP_PLAYOUT_LEAD_MAX_MS 4000    /* what the lead may grow to by late units */
#define AP_PLAYOUT_JUMP_MS 2000        /* a unit this far beyond the lead is a timestamp jump */
#define AP_PLAYOUT_TRACK_MS 10000      /* drift tracking: one step per this much time with units */
#define AP_PLAYOUT_TRACK_PPM 300       /* at most this fast (clocks are within ~110 ppm) */

struct ap_playout;

struct ap_playout_stats {
    unsigned long released;            /* units handed on */
    unsigned long lost;                /* lost units reported in their place */
    unsigned long late;                /* came after their release time, within the output's buffer */
    unsigned long reanchors;           /* came more than out_ms late: the schedule moved */
    unsigned long runs;                /* starts of the schedule (first unit, pause, jump) */
    unsigned long overflows;           /* released early: the hold was full */
    unsigned max_held;                 /* units */
    int64_t tracked_ns;                /* the schedule moved by drift tracking, in all (- earlier) */
};

/* What one stats window saw (ap_playout_window): waits are release - arrival, negative if late. */
struct ap_playout_window {
    unsigned long units;
    int64_t wait_min_ns, wait_max_ns;
    unsigned held_max;                 /* units */
    int64_t tracked_ns;                /* drift tracking moved the schedule by this */
    unsigned lead_ms;                  /* now */
};

/* rate: the RTP clock (Hz); spf: samples per unit (a lost unit's timestamp is the one before + spf);
 * lead_ms: the first unit's wait; out_ms: the output's own buffer; type names the stream in the log. */
struct ap_playout *ap_playout_new(const struct ap_reorder_ops *ops, void *user, int type, int rate,
                                  unsigned spf, unsigned lead_ms, unsigned out_ms);
void ap_playout_free(struct ap_playout *p);
void ap_playout_put(struct ap_playout *p, uint16_t seq, uint32_t timestamp, const uint8_t *data,
                    size_t len, uint64_t now_ns);
void ap_playout_lost(struct ap_playout *p, uint16_t seq, unsigned count, uint64_t now_ns);
/* Releases what is due. Returns the ns until the next release, or -1 while nothing is held. */
int64_t ap_playout_poll(struct ap_playout *p, uint64_t now_ns);
/* Drops what is held; the next unit starts a new run. */
void ap_playout_reset(struct ap_playout *p);
const struct ap_playout_stats *ap_playout_stats(const struct ap_playout *p);
/* The window since the last call, and starts the next. */
void ap_playout_window(struct ap_playout *p, struct ap_playout_window *w);

#endif
