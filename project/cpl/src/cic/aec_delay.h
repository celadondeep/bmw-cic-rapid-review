/* Where the echo is: the delay from the echo canceller's reference (what FABSDS plays, as placed on its timeline) to
 * the same sound in the car's microphone. Whitened cross-correlation (GCC-PHAT) of the two at 4 kHz, 150..1900 Hz,
 * over the last 2 s, once a second, lags -600..+600 ms; until the echo is found, every 0.5 s from 1 s of sound on.
 *
 * Why: FABSDS playback buffering and the downstream audio/amplifier path put the echo hundreds of
 * milliseconds after the reference (~300..430 ms) with ~1..2 ms/s of playback/capture clock drift, while
 * the canceller's filter covers only 0..128 ms: without delay alignment the filter removes nothing of the
 * echo, whereas shifting the reference to match brings the echo inside the filter window. */
#ifndef AEC_DELAY_H
#define AEC_DELAY_H

#include <stdint.h>

struct aec_delay;

struct aec_delay *aec_delay_new(void);
void aec_delay_free(struct aec_delay *d);

/* n samples at 16 kHz of the raw mic and of the reference as placed (not shifted), captured at the same slots.
 * Returns 1 when a new estimate was made (about once a second while the reference has sound; twice until found). */
int aec_delay_push(struct aec_delay *d, const int16_t *mic, const int16_t *ref, int n);

struct aec_delay_est {
    int locked;          /* 1: delay below is trusted */
    int delay;           /* samples at 16 kHz the echo comes after the reference (negative: before) */
    float conf;          /* the last estimate's peak over the mean of the correlation's magnitude */
    int last;            /* the last estimate, trusted or not, in samples at 16 kHz */
    unsigned long estimates, rejected, quiet;
};
void aec_delay_get(const struct aec_delay *d, struct aec_delay_est *out);

#endif
