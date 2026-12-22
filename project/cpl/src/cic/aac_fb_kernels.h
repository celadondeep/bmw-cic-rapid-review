/* The loops of aac_fb.c: aac_fb_sh4.S on the SH4, aac_fb.c's own C elsewhere. Complex arrays are (re, im) pairs; every
 * array is aligned and has room (aac_fb.h). No count may be 0. */
#ifndef CIC_AAC_FB_KERNELS_H
#define CIC_AAC_FB_KERNELS_H

void aac_k_pre(float *z, const float *x, const float *t, int n8);
/* FFT passes from cc to ch (l1 = 1 where it is not given); ido: points per block. The last ones have no twiddles. */
void aac_k_r2(const float *cc, float *ch, const float *w, int ido);
void aac_k_r3(const float *cc, float *ch, const float *w, int ido);
void aac_k_r4(const float *cc, float *ch, const float *w, int ido, int l1);
void aac_k_r4_last(const float *cc, float *ch, int l1);
void aac_k_r5_last(const float *cc, float *ch, int l1);
void aac_k_half(float *up, float *down, const float *z, const float *t, int n8);
/* Writes its output only, nothing round it. 2 n samples from n raw values of the older unit (p) and n of the newer (y, read from its end), window v. */
void aac_k_rotate(float *time, const float *p, const float *y, const float *v, int n);
/* aac_k_half and aac_k_rotate of a long unit in one; p takes the new history. */
void aac_k_long(float *time, float *p, const float *z, const float *t, const float *v);
/* n (a multiple of 4) sums of four products, r[0] and r[1] read upwards, r[2] and r[3] downwards. Spoils the four below
 * time[0]. */
void aac_k_eld(float *time, const float *const r[4], const float *w, int n);

#endif
