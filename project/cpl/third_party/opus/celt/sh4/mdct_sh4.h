/* The MDCTs of mdct.c on celt_sh4.S. */
/* Copyright (c) 2026 CPL-CIC_Plugin contributors. Not part of upstream libopus.
   After mdct.c: Copyright (c) 2007-2008 CSIRO, Xiph.Org Foundation; written by Jean-Marc Valin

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

#ifndef MDCT_SH4_H
#define MDCT_SH4_H

#include "celt_sh4.h"

static const kiss_twiddle_scalar *sh4_mdct_trig(const mdct_lookup *l, int shift)
{
   const kiss_twiddle_scalar *trig = l->trig;
   int i, N = l->n;
   for (i=0;i<shift;i++)
   {
      N >>= 1;
      trig += N;
   }
   return trig;
}

#define OVERRIDE_clt_mdct_forward
void clt_mdct_forward_c(const mdct_lookup *l, kiss_fft_scalar *in, kiss_fft_scalar * OPUS_RESTRICT out,
      const opus_val16 *window, int overlap, int shift, int stride, int arch)
{
   const kiss_fft_state *st = l->kfft[shift];
   const kiss_twiddle_scalar *trig = sh4_mdct_trig(l, shift);
   const int N2 = l->n>>shift>>1;
   const int N4 = N2>>1;
   const int half = overlap>>1;
   const int folded = (overlap+3)>>2;
   const kiss_fft_scalar *xp1, *xp2;
   kiss_fft_scalar *yp;
   int i;
   VARDECL(kiss_fft_scalar, f);
   VARDECL(kiss_fft_cpx, f2);
   SAVE_STACK;
   (void)arch;
   ALLOC(f, N2, kiss_fft_scalar);
   ALLOC(f2, N4, kiss_fft_cpx);

   /* Window, shuffle, fold: as in mdct.c, whose xp2[-N2] and xp1[-N2] are q[0] and p[0] here */
   celt_sh4_mdct_fold(in+half, in+half-1, f, window+half, window+half-1, folded, N2, 0);
   yp = f+2*folded;
   xp1 = in+half+2*folded;
   xp2 = in+N2-1+half-2*folded;
   for (i=folded;i<N4-folded;i++)
   {
      *yp++ = *xp2;
      *yp++ = *xp1;
      xp1+=2;
      xp2-=2;
   }
   celt_sh4_mdct_fold(xp1-N2, xp2, yp, window, window+overlap-1, N4-i, N2, 1);

   celt_sh4_mdct_prerot(f, f2, trig, N4, st->bitrev, SHL32(EXTEND32(st->scale),16), st->scale_shift-1);
   opus_fft_impl(st, f2);
   celt_sh4_mdct_postrot(f2, out, trig, N4, stride);
   RESTORE_STACK;
}

#define OVERRIDE_clt_mdct_backward
void clt_mdct_backward_c(const mdct_lookup *l, kiss_fft_scalar *in, kiss_fft_scalar * OPUS_RESTRICT out,
      const opus_val16 * OPUS_RESTRICT window, int overlap, int shift, int stride, int arch)
{
   const kiss_fft_state *st = l->kfft[shift];
   const kiss_twiddle_scalar *trig = sh4_mdct_trig(l, shift);
   const int N4 = l->n>>shift>>2;
   (void)arch;
   celt_sh4_imdct_prerot(in, out+(overlap>>1), trig, N4, st->bitrev, stride);
   opus_fft_impl(st, (kiss_fft_cpx*)(out+(overlap>>1)));
   celt_sh4_imdct_postrot(out+(overlap>>1), trig, N4);
   celt_sh4_imdct_mirror(out, window, overlap);
}

#endif
