/* The echo canceller's arithmetic for the SH4's FPU: the transforms and loops that take most of libsse's time
 * (aec_sse_fast.c puts them in the place of its own) and of the echo delay tracker's (aec_delay.c). */
#ifndef CIC_AEC_FAST_H
#define CIC_AEC_FAST_H

/* A complex FFT of n = 4^p points with exp(+2 pi i j k / n), unscaled. Arrays from aac_fb_alloc (aac_fb.h). */
#define AEC_FFT_PASSES 7
struct aec_fft {
    int n, passes;
    float *w[AEC_FFT_PASSES - 1];          /* the twiddles of every pass but the last */
};
int aec_fft_open(struct aec_fft *f, int n);          /* 0, or -1: not a power of 4 from 16 to 16384, or no memory */
void aec_fft_close(struct aec_fft *f);
/* From a, with b as the other work array: returns the one of the two that holds the result. Both are overwritten. */
float *aec_fft_run(const struct aec_fft *f, float *a, float *b);

/* libsse's real transform of 512 values. One thread at a time. */
#define AEC_REAL 512
int aec_real_open(void);                             /* 0, or -1: no memory. Once, before the others; kept */
void aec_real_forward(const float *x, float *spec);  /* spec: 257 complex values */
void aec_real_inverse(const float *spec, float *x);  /* x: half the sum over the whole spectrum */

/* The loops: aec_fast_sh4.S on the SH4, aec_fast.c's own C elsewhere. Complex values are (re, im). mac and mac_conj:
 * every array at 8 bytes. */
void aec_k_mac(float *sum, const float *a, const float *b, int n);        /* sum += a b */
void aec_k_mac_conj(float *sum, const float *a, const float *b, int n);   /* sum += a conj(b) */
void aec_k_real(float *x, const float *z, const float *h, int m);
void aec_k_herm(float *z, const float *x, const float *h, int m);
/* For aec_sse_fast.c: libsse's filter, y = the sum of x[k] w[k], and its follower of a spectrum's magnitude */
void aec_k_filter(float *y, const float *const *x, const float *const *w, int blocks, int n);
void aec_k_smooth(const float *x, float *y, int n, float up, float down);
void aec_k_copy(float *dst, const float *src, int n);                      /* n pairs, bit for bit; at 4 bytes will do */
void aec_k_dot2(float *sum, const float *x, const float *y, const float *h, int n4);   /* sum[0]: x h, sum[1]: y h; 4 n4 each */

#endif
