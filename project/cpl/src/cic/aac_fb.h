/* The filterbank of FAAD2's AAC-LC and AAC-ELD decoding, mid/side stereo and the PCM output, written for the SH4's FPU:
 * patches/faad2-2.11.4-sh4.patch calls these instead of FAAD2's own (mdct.c, cfft.c, filtbank.c, output.c). aac_fb.c has the control
 * code and, for every other machine, the loops in C; on the SH4 the loops are aac_fb_sh4.S. Both do the same operations
 * in the same order with one rounding for a multiply-add (fmaf / fmac), so the PCM is the same bit for bit.
 *
 * "Aligned" arrays: at 8 bytes, and AAC_FB_ROOM bytes before and after them belong to the caller too: the assembly's
 * overlapping loops read and write past both ends (aac_fb_alloc gives such blocks). */
#ifndef CIC_AAC_FB_H
#define CIC_AAC_FB_H

#include <stddef.h>
#include <stdint.h>

#define AAC_FB_ROOM 32
#define AAC_FB_LC_HISTORY 520          /* floats of a channel's history, AAC-LC */
#define AAC_FB_ELD_HISTORY 1960        /* AAC-ELD */

void *aac_fb_alloc(size_t size);       /* at a cache line (32 bytes), with room; NULL: no memory */
void aac_fb_free(void *p);             /* NULL is fine */

struct aac_fb;                         /* tables and work space, one per decoder */

/* The windows' rising halves, sine and KBD: 1024 and 128 values. */
struct aac_fb *aac_fb_open_lc(const float *const long_window[2], const float *const short_window[2]);
/* window: the 4 * 480 values of the low delay window, newest unit first. */
struct aac_fb *aac_fb_open_eld(const float *window);
void aac_fb_close(struct aac_fb *f);

/* One channel of one unit. spec: 1024 (480) coefficients, aligned. time: as many samples out, aligned. history: aligned,
 * the same for every unit of a channel, all zero at the start or after a seek. sequence: 0 only long, 1 long start,
 * 2 eight short, 3 long stop. shape: 0 sine, 1 KBD. */
void aac_fb_lc(struct aac_fb *f, int sequence, int shape, int shape_prev, const float *spec, float *time, float *history);
void aac_fb_eld(struct aac_fb *f, const float *spec, float *time, float *history);
/* A unit that was refused: its predecessor must not overlap with the next good one. */
void aac_fb_forget(float *history, int eld);

/* n (a multiple of 8) samples to S16, rounded to the nearest and limited. right NULL: mono, else interleaved. out at 4
 * bytes. */
void aac_pcm16(int16_t *out, const float *left, const float *right, int n);

/* l, r = l + r, l - r; n a multiple of 4, both at 8 bytes. */
void aac_mid_side(float *l, float *r, int n);

#endif
