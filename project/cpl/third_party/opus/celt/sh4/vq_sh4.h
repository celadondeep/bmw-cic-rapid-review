/* vq.c's pulse search on celt_sh4.S. */
/* Copyright (c) 2026 CPL-CIC_Plugin contributors. Not part of upstream libopus.
   After vq.c: Copyright (c) 2007-2008 CSIRO, 2007-2009 Xiph.Org Foundation; written by Jean-Marc Valin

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

#ifndef VQ_SH4_H
#define VQ_SH4_H

#include "celt_sh4.h"

#define OVERRIDE_vq_exp_rotation1
static void exp_rotation1(celt_norm *X, int len, int stride, opus_val16 c, opus_val16 s)
{
   if (len-stride > 0)
      celt_sh4_rotate(X, X+stride, c, s, len-stride, 2);
   if (len-2*stride > 0)
      celt_sh4_rotate(X+len-2*stride-1, X+len-stride-1, c, s, len-2*stride, -2);
}

#define OVERRIDE_op_pvq_search_c
opus_val16 op_pvq_search_c(celt_norm *X, int *iy, int K, int N, int arch)
{
   VARDECL(celt_norm, y);
   VARDECL(int, signx);
   opus_val32 state[3];     /* xy, yy, the pulses left */
   int j;
   SAVE_STACK;
   (void)arch;
   ALLOC(y, N, celt_norm);
   ALLOC(signx, N, int);

   celt_sh4_pvq_init(X, iy, y, signx, N);
   state[0] = state[1] = 0;
   state[2] = K;
   /* Do a pre-search by projecting on the pyramid */
   if (K > (N>>1))
   {
      opus_val32 sum=0;
      j=0; do {
         sum += X[j];
      }  while (++j<N);
      /* If X is too small, just replace it with a pulse at 0 */
      if (sum <= K)
      {
         X[0] = QCONST16(1.f,14);
         j=1; do
            X[j]=0;
         while (++j<N);
         sum = QCONST16(1.f,14);
      }
      celt_sh4_pvq_project(X, iy, y, N, EXTRACT16(MULT16_32_Q16(K, celt_rcp(sum))), state);
   }
   celt_sig_assert(state[2]>=0);

   /* This should never happen, but just in case it does (e.g. on silence)
      we fill the first bin with pulses. */
   if (state[2] > N+3)
   {
      opus_val16 tmp = (opus_val16)state[2];
      state[1] = MAC16_16(state[1], tmp, tmp);
      state[1] = MAC16_16(state[1], tmp, y[0]);
      iy[0] += state[2];
      state[2] = 0;
   }
   if (state[2] > 0)
   {
      const int done = K-state[2]+1;
      celt_sh4_pvq_pulses(X, iy, y, N, state, done, 1+celt_ilog2(done));
   }

   /* Put the original sign back */
   j=0;
   do {
      iy[j] = (iy[j]^signx[j]) - signx[j];
   } while (++j<N);
   RESTORE_STACK;
   return EXTRACT16(state[1]);
}

#endif
