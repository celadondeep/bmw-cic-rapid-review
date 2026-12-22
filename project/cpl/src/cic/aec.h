/* Echo cancelling of the car's microphone (FACBMIC) against what FABSDS plays, for CarPlay calls and Siri.
 *
 * Two parts:
 *   - the reference timeline (aec_ref.c): the playback thread puts each fragment it wrote to FABSDS at the
 *     16 kHz sample slot (CLOCK_MONOTONIC) at which the device will play its first sample; the capture thread
 *     takes, for each block it read, the samples of the slots that block was captured in (zeros where nothing
 *     played). The path from FABSDS to the speaker and back to FACBMIC is left to the canceller's filter.
 *   - the canceller (struct aec_ops): the car's own libsse.so in hands-free mode (aec_sse.c, aec_sse_fast.c), opened when the
 *     phone opens the microphone and run frame by frame on (mic, reference). */
#ifndef CIC_AEC_H
#define CIC_AEC_H

#include <stdint.h>

#define AEC_RATE 16000                     /* FABSDS and FACBMIC */

/* ---------------- reference timeline ---------------- */
/* Slot of a CLOCK_MONOTONIC time in microseconds: its sample index at AEC_RATE. */
uint64_t aec_slot(uint64_t us);
/* Playback thread: n samples that FABSDS plays from slot on. Slots more than AEC_REF_AHEAD ahead of now are
 * not kept. Thread-safe. */
void aec_ref_put(uint64_t slot, const int16_t *s, int n, uint64_t now_slot);
/* Capture thread: the n samples played from slot on, zeros where nothing was put (or it was overwritten by a
 * later round of the ring). Returns how many of them lie in 64-sample blocks something was put in (0: silence all
 * along), for the log. Thread-safe. */
int aec_ref_get(uint64_t slot, int16_t *out, int n);
/* Forgets everything put (session end). */
void aec_ref_reset(void);

#define AEC_REF_SLOTS 32768                /* 2.05 s ring */
#define AEC_REF_AHEAD (AEC_REF_SLOTS / 2)  /* at most this far ahead of now (FABSDS holds <= 384 ms) */

/* ---------------- canceller ---------------- */
struct aec;
struct aec_ops {
    const char *name;
    /* An instance at AEC_RATE, 1 mic, 1 reference; NULL if not available (logged by the backend). */
    struct aec *(*open)(void);
    /* Samples per aec_ops.process call. */
    int (*frame)(const struct aec *a);
    /* One frame: mic and ref in, out (may be mic). 0, or -1: the instance failed and is closed by the caller. */
    int (*process)(struct aec *a, const int16_t *mic, const int16_t *ref, int16_t *out);
    /* Logged with the microphone's 10 s line: what the canceller reports (ERLE, delay...); may be NULL. */
    void (*stats)(struct aec *a, char *buf, int cap);
    void (*close)(struct aec *a);
    /* What open needs once, done ahead: it takes longer than the microphone's buffer lasts. May be NULL. */
    void (*prepare)(void);
};

/* The car's libsse.so (aec_sse.c). */
extern const struct aec_ops aec_sse_ops;

#endif
