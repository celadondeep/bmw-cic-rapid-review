/* Fixed-point products on the SH-4's dmuls.l (32x32 -> 64 bits in MACH:MACL), in place of the two 16-bit products and
   shifts of fixed_generic.h. Every one gives the same 32 bits as the macro it replaces, for all arguments: those
   are floor(a*b / 2^n) modulo 2^32 (MULT32_32_Q31, MULT32_32_Q16 and MAC16_32_Q15 are not, and stay as they are). */
/* Copyright (c) 2026 CPL-CIC_Plugin contributors. Not part of upstream libopus.
   After fixed_generic.h: Copyright (C) 2003-2009 Xiph.Org Foundation, Jean-Marc Valin, CSIRO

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

#ifndef FIXED_SH4_H
#define FIXED_SH4_H

/** floor(x*b / 2^32) */
static OPUS_INLINE opus_int32 sh4_mulhi(opus_int32 x, opus_int32 b)
{
   opus_int32 r;
   __asm__("dmuls.l %1,%2\n\tsts mach,%0" : "=r"(r) : "r"(x), "r"(b) : "mach", "macl");
   return r;
}

/** floor(x*b / 2^16), the low 32 bits */
static OPUS_INLINE opus_int32 sh4_mulmid(opus_int32 x, opus_int32 b)
{
   opus_int32 r, h;
   __asm__("dmuls.l %2,%3\n\tsts macl,%0\n\tsts mach,%1\n\txtrct %1,%0" : "=&r"(r), "=&r"(h) : "r"(x), "r"(b)
           : "mach", "macl");
   return r;
}

#undef MULT16_32_Q16
#define MULT16_32_Q16(a,b) sh4_mulhi((opus_int32)((opus_uint32)(a)<<16), (b))

#undef MULT16_32_Q15
#define MULT16_32_Q15(a,b) sh4_mulmid(2*(opus_int32)(opus_val16)(a), (b))

/* shad shifts left by a positive count, right by a negative one */
static OPUS_INLINE opus_int32 sh4_shad(opus_int32 x, int n)
{
   __asm__("shad %1,%0" : "=r"(x) : "r"(n), "0"(x));
   return x;
}
#undef VSHR32
#define VSHR32(a, shift) sh4_shad((a), -(shift))

#undef MAC16_32_Q16
#define MAC16_32_Q16(c,a,b) ADD32((c), MULT16_32_Q16((a),(b)))

#endif
