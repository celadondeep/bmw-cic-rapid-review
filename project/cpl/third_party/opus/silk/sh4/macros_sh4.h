/* SILK's 32x16 and 32x32 products on the SH-4's dmuls.l (../celt/sh4/fixed_sh4.h). The same 32 bits as the macros of
   macros.h without OPUS_FAST_INT64, for all arguments. */
/* Copyright (c) 2026 CPL-CIC_Plugin contributors. Not part of upstream libopus.
   After macros.h: Copyright (c) 2006-2011, Skype Limited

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

#ifndef SILK_MACROS_SH4_H
#define SILK_MACROS_SH4_H

#undef silk_SMULWB
#define silk_SMULWB(a32, b32)            sh4_mulhi((opus_int32)((opus_uint32)(b32) << 16), (a32))

#undef silk_SMLAWB
#define silk_SMLAWB(a32, b32, c32)       ((a32) + silk_SMULWB((b32), (c32)))

#undef silk_SMULWT
#define silk_SMULWT(a32, b32)            sh4_mulhi((b32) & (opus_int32)0xFFFF0000, (a32))

#undef silk_SMLAWT
#define silk_SMLAWT(a32, b32, c32)       ((a32) + silk_SMULWT((b32), (c32)))

#undef silk_SMULWW
#define silk_SMULWW(a32, b32)            sh4_mulmid((a32), (b32))

#undef silk_SMLAWW
#define silk_SMLAWW(a32, b32, c32)       ((a32) + sh4_mulmid((b32), (c32)))

#endif
