/* kiss_fft.c's butterflies on celt_sh4.S. */
/* Copyright (c) 2026 CPL-CIC_Plugin contributors. Not part of upstream libopus.
   After kiss_fft.c: Copyright (c) 2003-2004, Mark Borgerding; 2005-2008, Xiph.Org Foundation, CSIRO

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

#ifndef KISS_FFT_SH4_H
#define KISS_FFT_SH4_H

#include "celt_sh4.h"

#define OVERRIDE_kf_bfly3
static void kf_bfly3(kiss_fft_cpx *Fout, const size_t fstride, const kiss_fft_state *st, int m, int N, int mm)
{
   do {
      celt_sh4_bfly3(Fout, st->twiddles, (int)(fstride*sizeof(*st->twiddles)), m);
      Fout += mm;
   } while (--N);
}

#define OVERRIDE_kf_bfly4
static void kf_bfly4(kiss_fft_cpx *Fout, const size_t fstride, const kiss_fft_state *st, int m, int N, int mm)
{
   if (m==1)
   {
      /* mm is 4 here: the butterflies follow one another */
      celt_sh4_bfly4_1(Fout, N);
      return;
   }
   do {
      celt_sh4_bfly4(Fout, st->twiddles, (int)(fstride*sizeof(*st->twiddles)), m);
      Fout += mm;
   } while (--N);
}

#define OVERRIDE_kf_bfly5
static void kf_bfly5(kiss_fft_cpx *Fout, const size_t fstride, const kiss_fft_state *st, int m, int N, int mm)
{
   do {
      celt_sh4_bfly5(Fout, st->twiddles, (int)(fstride*sizeof(*st->twiddles)), m);
      Fout += mm;
   } while (--N);
}

#endif
