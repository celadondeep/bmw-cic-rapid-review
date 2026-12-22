/* The SH-4 assembly of celt_sh4.S. */
/* Copyright (c) 2026 CPL-CIC_Plugin contributors. Not part of upstream libopus.

   Redistribution and use in source and binary forms, with or without
   modification, are permitted provided that the following conditions
   are met:

   - Redistributions of source code must retain the above copyright
   notice, this list of conditions and the following disclaimer.

   - Redistributions in binary form must reproduce the above copyright
   notice, this list of conditions and the following disclaimer in the
   documentation and/or other materials provided with the distribution.

   THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
   ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
   LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
   A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER
   OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
   EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
   PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
   PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
   LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
   NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
   SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#ifndef CELT_SH4_H
#define CELT_SH4_H

#include "arch.h"
#include "kiss_fft.h"

/* m butterflies, Fout[j + k*m] with the twiddles tw[j*k*twstep] (twstep in bytes) */
void celt_sh4_bfly3(kiss_fft_cpx *Fout, const kiss_twiddle_cpx *tw, int twstep, int m);
void celt_sh4_bfly4(kiss_fft_cpx *Fout, const kiss_twiddle_cpx *tw, int twstep, int m);
void celt_sh4_bfly5(kiss_fft_cpx *Fout, const kiss_twiddle_cpx *tw, int twstep, int m);
void celt_sh4_bfly4_1(kiss_fft_cpx *Fout, int n);

void celt_sh4_mdct_fold(const kiss_fft_scalar *p, const kiss_fft_scalar *q, kiss_fft_scalar *y, const opus_val16 *w1,
      const opus_val16 *w2, int n, int n2, int last);
void celt_sh4_mdct_prerot(const kiss_fft_scalar *f, kiss_fft_cpx *f2, const kiss_twiddle_scalar *t, int n4,
      const opus_int16 *bitrev, opus_val32 scale16, int scale_shift);
void celt_sh4_mdct_postrot(const kiss_fft_cpx *fp, kiss_fft_scalar *out, const kiss_twiddle_scalar *t, int n4, int stride);
void celt_sh4_imdct_prerot(const kiss_fft_scalar *in, kiss_fft_scalar *yp, const kiss_twiddle_scalar *t, int n4,
      const opus_int16 *bitrev, int stride);
void celt_sh4_imdct_postrot(kiss_fft_scalar *yp, const kiss_twiddle_scalar *t, int n4);
void celt_sh4_imdct_mirror(kiss_fft_scalar *out, const opus_val16 *window, int overlap);

int celt_sh4_transient_hp(const opus_val32 *in, opus_val16 *tmp, int len3);
opus_val32 celt_sh4_transient_fwd(opus_val16 *tmp, int len2, int shift2, int decay);
int celt_sh4_transient_bwd(opus_val16 *tmp, int len2);

void celt_sh4_pvq_init(celt_norm *X, int *iy, celt_norm *y, int *signx, int n);
void celt_sh4_pvq_project(const celt_norm *X, int *iy, celt_norm *y, int n, opus_val16 rcp, opus_val32 state[3]);
void celt_sh4_pvq_pulses(const celt_norm *X, int *iy, celt_norm *y, int n, opus_val32 state[3], int done, int rshift);
opus_val32 celt_sh4_haar1_l1(celt_norm *X, int n0, int stride);

celt_sig celt_sh4_deemphasis3(const celt_sig *x, opus_val16 *y, int nd, opus_val16 coef0, celt_sig m);
void celt_sh4_saturate(celt_sig *x, int n4, celt_sig sat);

/* dc_reject() of one channel; returns the new memory */
opus_val32 celt_sh4_dc_reject(const opus_val16 *in, opus_val16 *out, opus_val32 mem, int len, int shift);
/* X = (freq >> shift)*g, Q15; a negative shift goes left */
void celt_sh4_normalise(const celt_sig *freq, celt_norm *X, int n, int shift, opus_val16 g);
/* n rotations of the pairs (*p, *q) by c, s (not -32768); step in bytes */
void celt_sh4_rotate(celt_norm *p, celt_norm *q, opus_val16 c, opus_val16 s, int n, int step);

#endif
