/* The SH-4 assembly of silk_sh4.S. */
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

#ifndef SILK_SH4_H
#define SILK_SH4_H

#include "opus_types.h"

/* silk_decode_core()'s short-term synthesis and gain. sLPC: where the first output goes, the states before it.
   A_rev: the coefficients << 16, last first; order is 10 or 16. */
void silk_sh4_lpc_synthesis(opus_int32 *sLPC_Q14, const opus_int32 *pres_Q14, opus_int16 *pxq, const opus_int32 *A_rev,
      int order, int len, opus_int32 Gain_Q10);
/* silk_LPC_analysis_filter(): n > 0 outputs, the first from in[0..d]. B_rev: last first; d is even, up to 24. */
void silk_sh4_lpc_analysis(opus_int16 *out, const opus_int16 *in, const opus_int16 *B_rev, int n, int d);

#endif
