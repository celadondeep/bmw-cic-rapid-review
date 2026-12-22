! CELT's inner loops for the SH-4 (little endian): FFT butterflies, MDCT rotations and folding, the transient detector,
! ec_ilog. Fixed point, the same 32 bits as the C code for all arguments (celt_sh4.h has the prototypes, sh4/fixed_sh4.h
! the products). Leaf functions, position-independent (no relocations), r8-r14 saved, the FPU not touched.
! MACH and MACL are left changed, as the ABI allows; SR.S is cleared where mac.w is used and never set.
!
! floor(a*b / 2^15) for a 16-bit a: dmuls.l 2a,b and bits 47..16 of the product (xtrct). For a constant c with
! |c| < 2^14 the high word of (c << 17)*b is the same in one instruction less, and for c < -2^14 that of
! ((c + 2^15) << 17)*b, less b.
!
! Copyright (c) 2026 CPL-CIC_Plugin contributors. Not part of upstream libopus.
!
! Redistribution and use in source and binary forms, with or without
! modification, are permitted provided that the following conditions
! are met:
!
! - Redistributions of source code must retain the above copyright
! notice, this list of conditions and the following disclaimer.
!
! - Redistributions in binary form must reproduce the above copyright
! notice, this list of conditions and the following disclaimer in the
! documentation and/or other materials provided with the distribution.
!
! THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
! ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
! LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
! A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER
! OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
! EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
! PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
! PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
! LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
! NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
! SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

	.text

	.macro	FUNC name
	.align	5
	.global	\name
	.hidden	\name
	.type	\name,@function
\name:
	.endm

	.macro	ENDFUNC name
	.size	\name,.-\name
	.endm

	.macro	SAVE
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	mov.l	r12,@-r15
	mov.l	r13,@-r15
	mov.l	r14,@-r15
	.endm

	.macro	RESTORE
	mov.l	@r15+,r14
	mov.l	@r15+,r13
	mov.l	@r15+,r12
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
	.endm

! a = xr*tr - xi*ti, b = xr*ti + xi*tr, each product floored by itself. tr and ti come doubled. Ruins xr and h.
	.macro	CMUL xr, xi, tr, ti, a, b, h
	dmuls.l	\xr,\tr
	sts	macl,\a
	sts	mach,\h
	dmuls.l	\xr,\ti
	xtrct	\h,\a
	sts	macl,\b
	sts	mach,\h
	dmuls.l	\xi,\ti
	xtrct	\h,\b
	sts	macl,\xr
	sts	mach,\h
	dmuls.l	\xi,\tr
	xtrct	\h,\xr
	sub	\xr,\a
	sts	macl,\xr
	sts	mach,\h
	xtrct	\h,\xr
	add	\xr,\b
	.endm

! The butterflies' next input (r4 += r9) times the next twiddle (r10 += r11) to a, b. Ruins r0-r3, r5.
	.macro	TWID a, b
	add	r9,r4
	add	r11,r10
	mov.l	@r4,r1
	mov.w	@r10,r3
	mov.l	@(4,r4),r2
	mov.w	@(2,r10),r0
	add	r3,r3
	add	r0,r0
	CMUL	r1,r2,r3,r0,\a,\b,r5
	.endm

! The real or the imaginary half (off 0, 4) of a radix-5 butterfly's outputs, r4 = Fout0, r9 = the distance to Fout1.
! s7 = the sum of the inputs 1 and 4, s8 = of 2 and 3, s9 = 2 less 3 and s10 = 1 less 4, these two of the other half.
! Ruins them and r0, r5, r10, r14.
	.macro	OUT5 s7, s8, s9, s10, off, plus, minus
	mov.l	@(\off,r4),r10
	mov.l	5f,r0			! cos(2 pi/5)
	mov	r10,r5
	mov.l	7f,r14			! cos(4 pi/5) + 1
	add	\s7,r5
	dmuls.l	r0,\s7
	add	\s8,r5
	mov.l	r5,@(\off,r4)
	sts	mach,r5
	add	r10,r5
	dmuls.l	r14,\s7
	sub	\s8,r5
	sub	\s7,r10
	sts	mach,\s7
	dmuls.l	r0,\s8
	add	\s7,r10
	sts	mach,\s7
	dmuls.l	r14,\s8
	add	\s7,r10
	mov.l	6f,r0			! 1 - sin(2 pi/5)
	sts	mach,\s7
	add	\s7,r5
	mov.l	8f,r14			! 1 - sin(4 pi/5)
	dmuls.l	r0,\s10
	sts	mach,\s7
	dmuls.l	r14,\s9
	sub	\s10,\s7
	sub	\s9,\s7
	sts	mach,\s8
	dmuls.l	r0,\s9
	add	\s8,\s7
	sts	mach,\s8
	dmuls.l	r14,\s10
	sub	\s9,\s10
	add	\s8,\s10
	sts	mach,\s8
	sub	\s8,\s10
	mov	r5,\s8
	add	r9,r4
	\minus	\s7,\s8
	mov.l	\s8,@(\off,r4)
	mov	r10,\s8
	add	r9,r4
	\plus	\s10,\s8
	mov.l	\s8,@(\off,r4)
	\minus	\s10,r10
	add	r9,r4
	mov.l	r10,@(\off,r4)
	\plus	\s7,r5
	add	r9,r4
	mov.l	r5,@(\off,r4)
	.endm

! void celt_sh4_bfly5(kiss_fft_cpx *Fout, const kiss_twiddle_cpx *tw, int twstep, int m)
	FUNC	celt_sh4_bfly5
	SAVE
	add	#-24,r15
	mov.l	r5,@r15
	mov	r7,r9
	mov.l	r6,@(4,r15)
	shll2	r9
	mov.l	r7,@(8,r15)
	add	r9,r9
	mov.l	r4,@(12,r15)
	mov	#0,r11
1:	mov.l	@r15,r10
	TWID	r6,r7
	mov.l	r6,@(16,r15)
	mov.l	r7,@(20,r15)
	TWID	r6,r7
	TWID	r8,r12
	mov	r6,r13
	add	r8,r6			! r6, r7: 2 + 3
	sub	r8,r13			! r13, r8: 2 - 3
	mov	r7,r8
	add	r12,r7
	sub	r12,r8
	TWID	r12,r14
	mov.l	@(16,r15),r1
	mov.l	@(20,r15),r2
	mov	r1,r3
	add	r12,r3			! r3, r12: 1 + 4
	sub	r12,r1			! r1, r2: 1 - 4
	mov	r2,r12
	mov.l	@(12,r15),r4
	add	r14,r12
	sub	r14,r2
	OUT5	r3,r6,r8,r2,0,add,sub
	mov.l	@(12,r15),r4
	OUT5	r12,r7,r13,r1,4,sub,add
	mov.l	@(12,r15),r4
	mov.l	@(8,r15),r0
	add	#8,r4
	mov.l	r4,@(12,r15)
	dt	r0
	mov.l	@(4,r15),r1
	bt/s	2f
	mov.l	r0,@(8,r15)
	bra	1b
	add	r1,r11
2:	add	#24,r15
	RESTORE
	.align	2
5:	.long	10126 << 17
6:	.long	(32768 - 31164) << 17
7:	.long	(32768 - 26510) << 17
8:	.long	(32768 - 19261) << 17
	ENDFUNC	celt_sh4_bfly5

! void celt_sh4_bfly3(kiss_fft_cpx *Fout, const kiss_twiddle_cpx *tw, int twstep, int m)
	FUNC	celt_sh4_bfly3
	SAVE
	mov.l	r6,@-r15
	mov	r7,r9
	mov.l	r5,@-r15
	shll2	r9
	add	r9,r9
	mov	r9,r14
	add	r14,r14
	mov	#0,r11
1:	mov.l	@r15,r10
	TWID	r6,r8
	TWID	r12,r13
	mov	r6,r1
	add	r12,r6			! r6, r8: 1 + 2
	sub	r12,r1			! r1, r2: 1 - 2
	mov.l	3f,r5			! 1 - sin(2 pi/3)
	mov	r8,r2
	add	r13,r8
	dmuls.l	r5,r1
	sub	r13,r2
	sub	r14,r4
	sts	mach,r3
	dmuls.l	r5,r2
	sub	r1,r3			! r3, r12: their products with -sin(2 pi/3)
	mov.l	@r4,r1
	mov	r6,r0
	sts	mach,r12
	shar	r0
	sub	r2,r12
	mov	r1,r2
	add	r6,r1
	sub	r0,r2
	mov.l	r1,@r4
	mov	r2,r0
	mov.l	@(4,r4),r1
	add	r12,r0			! r0, r5: output 2
	sub	r12,r2			! r2, r13: output 1
	mov	r8,r5
	shar	r5
	mov	r1,r13
	add	r8,r1
	sub	r5,r13
	mov.l	r1,@(4,r4)
	mov	r13,r5
	add	r9,r4
	sub	r3,r5
	mov.l	r2,@r4
	add	r3,r13
	mov.l	r13,@(4,r4)
	add	r9,r4
	mov.l	r0,@r4
	mov.l	r5,@(4,r4)
	sub	r14,r4
	mov.l	@(4,r15),r0
	dt	r7
	add	#8,r4
	bf/s	1b
	add	r0,r11
	add	#8,r15
	RESTORE
	.align	2
3:	.long	(32768 - 28378) << 17
	ENDFUNC	celt_sh4_bfly3

! void celt_sh4_bfly4(kiss_fft_cpx *Fout, const kiss_twiddle_cpx *tw, int twstep, int m)
	FUNC	celt_sh4_bfly4
	SAVE
	add	#-16,r15
	mov.l	r5,@r15
	mov	r7,r9
	mov.l	r6,@(4,r15)
	shll2	r9
	mov.l	r7,@(8,r15)
	add	r9,r9
	mov.l	r4,@(12,r15)
	mov	#0,r11
1:	mov.l	@r15,r10
	TWID	r6,r8
	TWID	r12,r13
	TWID	r14,r7
	mov.l	@(12,r15),r4
	mov	r6,r2
	mov.l	@r4,r0
	add	r14,r2			! r2, r12: 1 + 3
	sub	r14,r6			! r6, r8: 1 - 3
	mov	r0,r1
	mov.l	@(4,r4),r3
	add	r12,r0			! r0, r3: 0 + 2
	sub	r12,r1			! r1, r5: 0 - 2
	mov	r3,r5
	add	r13,r3
	sub	r13,r5
	mov	r8,r12
	add	r7,r12
	sub	r7,r8
	mov	r0,r14
	add	r2,r14
	sub	r2,r0
	mov.l	r14,@r4
	mov	r3,r7
	add	r12,r7
	sub	r12,r3
	mov.l	r7,@(4,r4)
	mov	r1,r2
	add	r9,r4
	add	r8,r2
	sub	r8,r1
	mov.l	r2,@r4
	mov	r5,r13
	sub	r6,r13
	add	r6,r5
	mov.l	r13,@(4,r4)
	add	r9,r4
	mov.l	r0,@r4
	mov.l	r3,@(4,r4)
	add	r9,r4
	mov.l	r1,@r4
	mov.l	r5,@(4,r4)
	mov.l	@(12,r15),r4
	mov.l	@(8,r15),r0
	add	#8,r4
	mov.l	r4,@(12,r15)
	dt	r0
	mov.l	@(4,r15),r1
	bt/s	2f
	mov.l	r0,@(8,r15)
	bra	1b
	add	r1,r11
2:	add	#16,r15
	RESTORE
	ENDFUNC	celt_sh4_bfly4

! void celt_sh4_bfly4_1(kiss_fft_cpx *Fout, int n): n radix-4 butterflies without twiddles
	FUNC	celt_sh4_bfly4_1
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
1:	mov.l	@r4+,r0
	mov.l	@r4+,r1
	mov.l	@r4+,r2
	mov	r0,r10
	mov.l	@r4+,r3
	mov.l	@r4+,r6
	mov.l	@r4+,r7
	add	r6,r0			! r0, r1: 0 + 2
	mov.l	@r4+,r8
	sub	r6,r10			! r10, r6: 0 - 2
	mov.l	@r4+,r9
	mov	r1,r6
	add	r7,r1
	sub	r7,r6
	mov	r2,r7
	add	r8,r2			! r2, r3: 1 + 3
	sub	r8,r7			! r7, r8: 1 - 3
	mov	r3,r8
	add	r9,r3
	sub	r9,r8
	mov	r0,r9
	add	r2,r0
	sub	r2,r9
	mov	r1,r2
	add	r3,r1
	sub	r3,r2
	mov	r10,r3
	add	r8,r3
	sub	r8,r10
	mov	r6,r8
	sub	r7,r8
	add	r7,r6
	mov.l	r6,@-r4
	mov.l	r10,@-r4
	mov.l	r2,@-r4
	mov.l	r9,@-r4
	mov.l	r8,@-r4
	mov.l	r3,@-r4
	mov.l	r1,@-r4
	mov.l	r0,@-r4
	dt	r5
	bf/s	1b
	add	#32,r4
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
	ENDFUNC	celt_sh4_bfly4_1

! void celt_sh4_mdct_fold(const kiss_fft_scalar *p, const kiss_fft_scalar *q, kiss_fft_scalar *y, const opus_val16 *w1,
!                         const opus_val16 *w2, int n, int n2, int last)
! n times: s = w2*p[n2] + w1*q[n2], d = w1*p[0] - w2*q[0]; y gets s, d, or -d, s with last; p, w1 += 2, q, w2 -= 2
	.macro	FOLD last
1:	mov.w	@r7+,r3
	mov.w	@r8,r10
	mov.l	@(r0,r4),r1
	add	r3,r3
	add	r10,r10
	mov.l	@(r0,r5),r2
	dmuls.l	r1,r10
	add	#2,r7
	sts	macl,r11
	sts	mach,r13
	dmuls.l	r2,r3
	xtrct	r13,r11
	mov.l	@r4,r1
	sts	macl,r2
	sts	mach,r13
	dmuls.l	r1,r3
	xtrct	r13,r2
	add	r2,r11
	mov.l	@r5,r2
	sts	macl,r12
	sts	mach,r13
	dmuls.l	r2,r10
	xtrct	r13,r12
	add	#8,r4
	add	#-8,r5
	sts	macl,r1
	sts	mach,r13
	add	#-4,r8
	xtrct	r13,r1
	.if	\last
	sub	r12,r1
	mov.l	r11,@(4,r6)
	dt	r9
	mov.l	r1,@r6
	.else
	sub	r1,r12
	mov.l	r11,@r6
	dt	r9
	mov.l	r12,@(4,r6)
	.endif
	bf/s	1b
	add	#8,r6
	.endm
	FUNC	celt_sh4_mdct_fold
	SAVE
	mov.l	@(40,r15),r1
	mov.l	@(28,r15),r8
	tst	r1,r1
	mov.l	@(32,r15),r9
	mov.l	@(36,r15),r0
	bf/s	2f
	shll2	r0
	FOLD	0
	bra	3f
	nop
2:	FOLD	1
3:	RESTORE
	ENDFUNC	celt_sh4_mdct_fold

! void celt_sh4_mdct_prerot(const kiss_fft_scalar *f, kiss_fft_cpx *f2, const kiss_twiddle_scalar *t, int n4,
!                           const opus_int16 *bitrev, opus_val32 scale << 16, int scale_shift)
	FUNC	celt_sh4_mdct_prerot
	SAVE
	mov.l	@(36,r15),r11
	mov	#1,r10
	mov	r7,r8
	shld	r11,r10
	shlr	r10
	neg	r11,r11
	add	r8,r8
	add	r6,r8
	mov.l	@(28,r15),r9
1:	mov.l	@r4+,r1
	mov.w	@r6+,r3
	mov.l	@r4+,r2
	mov.w	@r8+,r0
	add	r3,r3
	add	r0,r0
	CMUL	r1,r2,r3,r0,r12,r13,r14
	mov.l	@(32,r15),r3
	dmuls.l	r3,r12
	mov.w	@r9+,r0
	shll2	r0
	sts	mach,r12
	dmuls.l	r3,r13
	add	r10,r12
	add	r0,r0
	shad	r11,r12
	add	r5,r0
	mov.l	r12,@r0
	sts	mach,r13
	add	r10,r13
	dt	r7
	shad	r11,r13
	bf/s	1b
	mov.l	r13,@(4,r0)
	RESTORE
	ENDFUNC	celt_sh4_mdct_prerot

! void celt_sh4_mdct_postrot(const kiss_fft_cpx *fp, kiss_fft_scalar *out, const kiss_twiddle_scalar *t, int n4, int stride)
	FUNC	celt_sh4_mdct_postrot
	SAVE
	mov	r7,r8
	mov.l	@(28,r15),r10
	add	r8,r8
	mul.l	r10,r8
	shll2	r10
	mov	r5,r9
	sts	macl,r0
	add	r6,r8
	shll2	r0
	add	r0,r9
	sub	r10,r9
	add	r10,r10
1:	mov.l	@r4+,r2
	mov.w	@r8+,r3
	mov.l	@r4+,r1
	mov.w	@r6+,r0
	add	r3,r3
	add	r0,r0
	CMUL	r1,r2,r3,r0,r12,r13,r14
	mov.l	r12,@r5
	add	r10,r5
	dt	r7
	mov.l	r13,@r9
	bf/s	1b
	sub	r10,r9
	RESTORE
	ENDFUNC	celt_sh4_mdct_postrot

! void celt_sh4_imdct_prerot(const kiss_fft_scalar *in, kiss_fft_scalar *yp, const kiss_twiddle_scalar *t, int n4,
!                            const opus_int16 *bitrev, int stride)
	FUNC	celt_sh4_imdct_prerot
	SAVE
	mov	r7,r8
	mov.l	@(32,r15),r10
	add	r8,r8
	mul.l	r10,r8
	shll2	r10
	mov	r4,r9
	sts	macl,r0
	add	r6,r8
	shll2	r0
	mov.l	@(28,r15),r11
	add	r0,r9
	sub	r10,r9
	add	r10,r10
1:	mov.l	@r4,r1
	mov.w	@r6+,r3
	mov.l	@r9,r2
	mov.w	@r8+,r0
	add	r10,r4
	add	r3,r3
	add	r0,r0
	sub	r10,r9
	CMUL	r1,r2,r3,r0,r12,r13,r14
	mov.w	@r11+,r0
	shll2	r0
	add	r0,r0
	add	r5,r0
	dt	r7
	mov.l	r12,@r0
	bf/s	1b
	mov.l	r13,@(4,r0)
	RESTORE
	ENDFUNC	celt_sh4_imdct_prerot

! void celt_sh4_imdct_postrot(kiss_fft_scalar *yp, const kiss_twiddle_scalar *t, int n4): n4 even
	FUNC	celt_sh4_imdct_postrot
	SAVE
	mov	r6,r10
	mov	r5,r8
	add	r6,r6
	add	r6,r8
	mov	r8,r7			! r5, r7: t[i], t[n4 + i]
	mov	r8,r9
	add	#-2,r8			! r8, r9: t[n4 - 1 - i], t[2*n4 - 1 - i]
	add	r6,r9
	add	#-2,r9
	shll2	r6
	add	r4,r6
	add	#-8,r6			! r4, r6: both ends of yp
	shlr	r10
	mov.l	@(4,r4),r1
	mov.l	@r4,r2
1:	mov.w	@r7+,r3
	mov.w	@r5+,r0
	add	r3,r3
	add	r0,r0
	CMUL	r1,r2,r3,r0,r11,r12,r13
	mov.l	@(4,r6),r1
	mov.w	@r9,r3
	mov.l	@r6,r2
	mov.w	@r8,r0
	mov.l	r12,@r4
	add	r3,r3
	mov.l	r11,@(4,r6)
	add	r0,r0
	add	#-2,r9
	add	#-2,r8
	CMUL	r1,r2,r3,r0,r11,r12,r13
	mov.l	@(12,r4),r1
	mov.l	@(8,r4),r2
	mov.l	r11,@(4,r4)
	add	#8,r4
	mov.l	r12,@r6
	dt	r10
	bf/s	1b
	add	#-8,r6
	RESTORE
	ENDFUNC	celt_sh4_imdct_postrot

! void celt_sh4_imdct_mirror(kiss_fft_scalar *out, const opus_val16 *window, int overlap)
	FUNC	celt_sh4_imdct_mirror
	SAVE
	mov	r6,r8
	mov	r5,r9
	add	r6,r9
	add	r6,r9
	add	#-2,r9
	shll2	r6
	add	r4,r6
	add	#-4,r6
	shlr	r8
1:	mov.l	@r4,r1
	mov.w	@r9,r3
	mov.l	@r6,r2
	mov.w	@r5+,r0
	add	r3,r3
	add	r0,r0
	add	#-2,r9
	CMUL	r1,r2,r3,r0,r11,r12,r13
	mov.l	r11,@r4
	dt	r8
	add	#4,r4
	mov.l	r12,@r6
	bf/s	1b
	add	#-4,r6
	RESTORE
	ENDFUNC	celt_sh4_imdct_mirror

! int celt_sh4_transient_hp(const opus_val32 *in, opus_val16 *tmp, int len3)
! transient_analysis()'s high-pass over 3*len3 samples. Returns the bitwise or of the outputs' absolute values without
! the first 12: celt_ilog2 of it is that of the largest.
	.macro	HP m0, m1, x, over, back
	mov.l	@r4+,\x
	shad	r11,\x
	add	\x,\m0
	add	\m0,\m1
	mov	\m0,r7
	sub	\x,\m1
	shar	r7
	sub	\x,\m1
	add	#2,\m0
	sub	r7,\x
	shar	\m0
	shar	\m0
	mov	\m0,r7
	add	r8,r7
	cmp/hi	r9,r7
	bt	\over
\back:	mov.w	\m0,@r5
	cmp/pz	\m0
	bt/s	9f
	add	#2,r5
	neg	\m0,\m0
9:	or	\m0,r0
	.endm
	.macro	HPOVER m0, over, back
\over:	cmp/pz	\m0
	bt/s	\back
	mov	r8,\m0
	bra	\back
	neg	\m0,\m0
	.endm
	FUNC	celt_sh4_transient_hp
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	mov.w	4f,r8			! 32767
	mov	r8,r9
	add	r9,r9			! 65534
	mov	#-12,r11
	add	#-4,r6
	mov	#4,r10
	mov	#0,r0
	mov	#0,r1
	mov	#0,r2
1:	HP	r1,r2,r3,.Lhp1,.Lhp1b
	HP	r2,r3,r1,.Lhp2,.Lhp2b
	HP	r3,r1,r2,.Lhp3,.Lhp3b
	dt	r10
	bf	1b
	tst	r6,r6
	bt	5f
	mov	r6,r10
	mov	#0,r0
	bra	1b
	mov	#0,r6
5:	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
	HPOVER	r1,.Lhp1,.Lhp1b
	HPOVER	r2,.Lhp2,.Lhp2b
	HPOVER	r3,.Lhp3,.Lhp3b
4:	.word	32767
	ENDFUNC	celt_sh4_transient_hp

! opus_val32 celt_sh4_transient_fwd(opus_val16 *tmp, int len2, int shift2, int decay)
! The forward pass over len2 pairs of tmp[] << shift2/2, to tmp[0..len2-1]. Returns the sum of the energies.
	FUNC	celt_sh4_transient_fwd
	mov.l	r8,@-r15
	clrs
	mov.l	r9,@-r15
	mov	r4,r8			! r4, r8: the same samples, for mac.w
	mov.l	r10,@-r15
	mov	r4,r9
	mov.l	r11,@-r15
	mov	#1,r3
	mov	r3,r10
	shld	r7,r3
	shlr	r3
	neg	r7,r7
	shll8	r10
	shll8	r10
	shlr	r10
	mov	#0,r0
	mov	#0,r2
1:	clrmac
	mac.w	@r4+,@r8+
	mac.w	@r4+,@r8+
	sts	macl,r1
	shld	r6,r1
	add	r10,r1
	shlr16	r1
	add	r1,r0
	sub	r2,r1
	add	r3,r1
	shad	r7,r1
	dt	r5
	add	r1,r2
	mov.w	r2,@r9
	bf/s	1b
	add	#2,r9
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
	ENDFUNC	celt_sh4_transient_fwd

! int celt_sh4_transient_bwd(opus_val16 *tmp, int len2): the backward pass. Returns the largest value.
	FUNC	celt_sh4_transient_bwd
	add	r5,r4
	add	r5,r4
	add	#-2,r4
	mov	#0,r2
	mov	#-3,r3
	mov	#0,r0
1:	mov.w	@r4,r1
	sub	r2,r1
	add	#4,r1
	shad	r3,r1
	add	r1,r2
	cmp/gt	r0,r2
	mov.w	r2,@r4
	bf/s	2f
	add	#-2,r4
	mov	r2,r0
2:	dt	r5
	bf	1b
	rts
	nop
	ENDFUNC	celt_sh4_transient_bwd

! void celt_sh4_pvq_init(celt_norm *X, int *iy, celt_norm *y, int *signx, int n)
! X = |X|, signx = -1 where it was negative (else 0), iy = y = 0. From the end down, for the pre-decremented stores.
	FUNC	celt_sh4_pvq_init
	mov.l	@r15,r3
	add	r3,r4
	mov	#-31,r2
	add	r3,r4
	add	r3,r6
	add	r3,r6
	mov	r3,r0
	shll2	r0
	add	r0,r5
	add	r0,r7
	add	#-2,r4
	mov.l	r8,@-r15
	mov	#0,r8
1:	mov.w	@r4,r1
	mov	r1,r0
	shad	r2,r0
	mov.l	r8,@-r5
	xor	r0,r1
	mov.l	r0,@-r7
	sub	r0,r1
	dt	r3
	mov.w	r1,@r4
	add	#-2,r4
	bf/s	1b
	mov.w	r8,@-r6
	rts
	mov.l	@r15+,r8
	ENDFUNC	celt_sh4_pvq_init

! void celt_sh4_pvq_project(const celt_norm *X, int *iy, celt_norm *y, int n, opus_val16 rcp, opus_val32 state[3])
! iy = X*rcp, y = 2*iy; state: xy += X*iy, yy += iy*iy (its low 16 bits count), pulses left -= iy
	FUNC	celt_sh4_pvq_project
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	mov.l	r12,@-r15
	mov.l	@(20,r15),r8
	mov.l	@(24,r15),r12
	mov	#-15,r3
	mov.l	@r12,r9
	mov.l	@(4,r12),r10
	mov.l	@(8,r12),r11
1:	mov.w	@r4+,r0
	muls.w	r8,r0
	sts	macl,r1
	shad	r3,r1
	muls.w	r1,r1
	mov.l	r1,@r5
	sub	r1,r11
	add	#4,r5
	sts	macl,r2
	muls.w	r1,r0
	add	r2,r10
	add	r1,r1
	mov.w	r1,@r6
	sts	macl,r2
	dt	r7
	add	r2,r9
	bf/s	1b
	add	#2,r6
	mov.l	r9,@r12
	mov.l	r10,@(4,r12)
	mov.l	r11,@(8,r12)
	mov.l	@r15+,r12
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
	ENDFUNC	celt_sh4_pvq_project

! void celt_sh4_pvq_pulses(const celt_norm *X, int *iy, celt_norm *y, int n, opus_val32 state[3], int done, int rshift)
! op_pvq_search_c()'s greedy loop: state[2] > 0 pulses, each where (xy + X)^2/(yy + y) is largest. done: the pulses
! placed, with the first of these; rshift = 1 + ilog2(done).
	FUNC	celt_sh4_pvq_pulses
	SAVE
	mov.l	@(28,r15),r1		! state
	mov.l	@(32,r15),r2		! done
	mov.l	@(36,r15),r10		! rshift
	add	#-28,r15
	mov.l	r4,@r15
	mov.l	r5,@(4,r15)
	mov.l	r6,@(8,r15)
	mov.l	r7,@(12,r15)
	mov.l	r2,@(16,r15)
	mov	#1,r0
	shld	r10,r0
	mov.l	r0,@(20,r15)		! done where rshift grows: 2^rshift
	neg	r10,r10
	mov.l	r1,@(24,r15)
	mov.l	@r1,r8			! xy
	mov.l	@(4,r1),r9		! yy
	mov	#-15,r11
1:	mov.l	@r15,r4
	mov.l	@(8,r15),r6
	add	#1,r9
	mov.l	@(12,r15),r7
	mov.w	@r4+,r13
	add	#-1,r7
	mov.w	@r6+,r12
	add	r8,r13
	shad	r10,r13
	add	r9,r12			! r12, r13: the best den, num
	muls.w	r13,r13
	mov	r4,r14			! behind the best X
	sts	macl,r13
	shad	r11,r13
2:	mov.w	@r4+,r0
	mov.w	@r6+,r1
	add	r8,r0
	shad	r10,r0
	muls.w	r0,r0
	add	r9,r1
	sts	macl,r0
	shad	r11,r0
	muls.w	r12,r0
	sts	macl,r2
	muls.w	r1,r13
	sts	macl,r3
	cmp/gt	r3,r2
	bt	4f
3:	dt	r7
	bf	2b
	mov.l	@r15,r4
	add	#-2,r14
	mov.w	@r14,r0
	sub	r4,r14			! 2*best
	mov.l	@(8,r15),r6
	add	r0,r8
	add	r14,r6
	mov.l	@(4,r15),r5
	mov.w	@r6,r0
	add	r14,r5
	add	r0,r9
	add	r14,r5
	add	#2,r0
	mov.l	@r5,r1
	mov.w	r0,@r6
	add	#1,r1
	mov.l	r1,@r5
	mov.l	@(16,r15),r0
	mov.l	@(20,r15),r1
	add	#1,r0
	cmp/eq	r1,r0
	bf/s	5f
	mov.l	r0,@(16,r15)
	add	r1,r1
	add	#-1,r10
	mov.l	r1,@(20,r15)
5:	mov.l	@(24,r15),r1
	mov.l	@(8,r1),r0
	dt	r0
	bf/s	1b
	mov.l	r0,@(8,r1)
	mov.l	r8,@r1
	mov.l	r9,@(4,r1)
	add	#28,r15
	RESTORE
4:	mov	r1,r12
	mov	r0,r13
	bra	3b
	mov	r4,r14
	ENDFUNC	celt_sh4_pvq_pulses

! opus_val32 celt_sh4_haar1_l1(celt_norm *X, int n0, int stride): haar1(), and the sum of the results' absolute values
	FUNC	celt_sh4_haar1_l1
	shlr	r5
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	mov.l	r12,@-r15
	mov.l	r13,@-r15
	mov	#0,r0
	mov.w	7f,r8			! 16384
	mov	#-15,r9
	mov.w	8f,r10			! sqrt(.5)
	mov	#-31,r11
	mov	r6,r12			! the number of rows
	add	r6,r6			! stride in bytes
	mov	r6,r13
	add	r13,r13
1:	mov.l	r4,@-r15
	mov.l	r5,@-r15
	mov	r4,r7
	add	r6,r7
2:	mov.w	@r4,r1
	mov.w	@r7,r3
	mov	r1,r2
	add	r3,r1
	mul.l	r10,r1
	sub	r3,r2
	sts	macl,r1
	mul.l	r10,r2
	add	r8,r1
	shad	r9,r1
	mov.w	r1,@r4
	exts.w	r1,r1
	sts	macl,r2
	mov	r1,r3
	add	r13,r4
	shad	r11,r3
	add	r8,r2
	xor	r3,r1
	shad	r9,r2
	sub	r3,r1
	mov.w	r2,@r7
	add	r1,r0
	exts.w	r2,r2
	add	r13,r7
	mov	r2,r3
	shad	r11,r3
	xor	r3,r2
	sub	r3,r2
	dt	r5
	bf/s	2b
	add	r2,r0
	mov.l	@r15+,r5
	mov.l	@r15+,r4
	dt	r12
	bf/s	1b
	add	#2,r4
	mov.l	@r15+,r13
	mov.l	@r15+,r12
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
7:	.word	16384
8:	.word	23170
	ENDFUNC	celt_sh4_haar1_l1

! celt_sig celt_sh4_deemphasis3(const celt_sig *x, opus_val16 *y, int nd, opus_val16 coef0, celt_sig m)
! 3*nd samples through x + m, m = coef0*(x + m); every third, rounded and saturated, to y. Returns m.
	FUNC	celt_sh4_deemphasis3
	mov.l	@r15,r0
	add	r7,r7
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov	#1,r8
	shll8	r8
	shll2	r8
	add	r8,r8			! 1 << 11
	mov	#-12,r9
1:	mov.l	@r4+,r1
	add	r0,r1
	dmuls.l	r7,r1
	add	r8,r1
	mov.l	@r4+,r3
	shad	r9,r1
	sts	macl,r0
	sts	mach,r2
	xtrct	r2,r0
	add	r0,r3
	dmuls.l	r7,r3
	exts.w	r1,r2
	cmp/eq	r1,r2
	mov.l	@r4+,r3
	bf	3f
2:	mov.w	r1,@r5
	sts	macl,r0
	sts	mach,r2
	xtrct	r2,r0
	add	r0,r3
	dmuls.l	r7,r3
	add	#2,r5
	dt	r6
	sts	macl,r0
	sts	mach,r2
	bf/s	1b
	xtrct	r2,r0
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
3:	cmp/pz	r1
	mov.w	4f,r1
	bt	2b
	bra	2b
	not	r1,r1
4:	.word	32767
	ENDFUNC	celt_sh4_deemphasis3

! void celt_sh4_saturate(celt_sig *x, int n4, celt_sig sat): 4*n4 values to -sat..sat
	.macro	SAT off, over, back
	mov.l	@(\off,r4),r1
	mov	r1,r2
	add	r6,r2
	cmp/hi	r3,r2
	bt	\over
\back:
	.endm
	.macro	SATOVER off, over, back
\over:	cmp/pz	r1
	bt/s	\back
	mov.l	r6,@(\off,r4)
	neg	r6,r1
	bra	\back
	mov.l	r1,@(\off,r4)
	.endm
	FUNC	celt_sh4_saturate
	mov	r6,r3
	add	r3,r3
1:	SAT	0,.Lsat0,.Lsat0b
	SAT	4,.Lsat1,.Lsat1b
	SAT	8,.Lsat2,.Lsat2b
	SAT	12,.Lsat3,.Lsat3b
	dt	r5
	bf/s	1b
	add	#16,r4
	rts
	nop
	SATOVER	0,.Lsat0,.Lsat0b
	SATOVER	4,.Lsat1,.Lsat1b
	SATOVER	8,.Lsat2,.Lsat2b
	SATOVER	12,.Lsat3,.Lsat3b
	ENDFUNC	celt_sh4_saturate

! opus_val32 celt_sh4_dc_reject(const opus_val16 *in, opus_val16 *out, opus_val32 mem, int len, int shift)
	FUNC	celt_sh4_dc_reject
	mov.l	@r15,r0
	SAVE
	neg	r0,r10			! -shift
	mov	#1,r9
	shld	r0,r9
	shlr	r9			! 1 << shift >> 1
	mov	#14,r8
	mov	#1,r11
	shll8	r11
	shll2	r11
	shll2	r11
	add	r11,r11			! 1 << 13
	mov	#-14,r12
	mov.w	4f,r13			! 32767
	mov	r13,r14
	add	r14,r14			! 65534
1:	mov.w	@r4+,r1
	shld	r8,r1
	sub	r6,r1
	mov	r1,r2
	add	r9,r2
	shad	r10,r2
	add	r11,r1
	shad	r12,r1
	mov	r1,r3
	add	r13,r3
	add	r2,r6
	cmp/hi	r14,r3
	bt	3f
2:	mov.w	r1,@r5
	dt	r7
	bf/s	1b
	add	#2,r5
	mov	r6,r0
	RESTORE
3:	cmp/pz	r1
	bt/s	2b
	mov	r13,r1
	bra	2b
	neg	r1,r1
4:	.word	32767
	ENDFUNC	celt_sh4_dc_reject

! void celt_sh4_normalise(const celt_sig *freq, celt_norm *X, int n, int shift, opus_val16 g)
	FUNC	celt_sh4_normalise
	mov.l	@r15,r2
	neg	r7,r7
	mov	#-15,r3
1:	mov.l	@r4+,r1
	shad	r7,r1
	muls.w	r2,r1
	dt	r6
	sts	macl,r1
	shad	r3,r1
	mov.w	r1,@r5
	bf/s	1b
	add	#2,r5
	rts
	nop
	ENDFUNC	celt_sh4_normalise

! void celt_sh4_rotate(celt_norm *p, celt_norm *q, opus_val16 c, opus_val16 s, int n, int step)
! q = c*q + s*p, p = c*p - s*q, rounded, Q15
	FUNC	celt_sh4_rotate
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	mov.l	@(16,r15),r8
	mov.l	@(20,r15),r9
	mov.w	4f,r10			! 16384
	mov	#-15,r11
1:	mov.w	@r4,r0
	mov.w	@r5,r1
	muls.w	r6,r1
	sts	macl,r2
	muls.w	r7,r0
	add	r10,r2
	sts	macl,r3
	muls.w	r6,r0
	add	r3,r2
	shad	r11,r2
	sts	macl,r3
	muls.w	r7,r1
	mov.w	r2,@r5
	add	r10,r3
	sts	macl,r2
	sub	r2,r3
	shad	r11,r3
	add	r9,r5
	mov.w	r3,@r4
	dt	r8
	bf/s	1b
	add	r9,r4
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
4:	.word	16384
	ENDFUNC	celt_sh4_rotate

! int ec_ilog(opus_uint32 v): the number of bits of v
	FUNC	ec_ilog
	mov	r4,r1
	shlr16	r1
	mova	5f,r0
	tst	r1,r1
	bt/s	3f
	mov	r1,r2
	shlr8	r2
	tst	r2,r2
	bt	2f
	mov.b	@(r0,r2),r0
	rts
	add	#24,r0
2:	mov.b	@(r0,r1),r0
	rts
	add	#16,r0
3:	mov	r4,r1
	shlr8	r1
	tst	r1,r1
	bt	4f
	mov.b	@(r0,r1),r0
	rts
	add	#8,r0
4:	rts
	mov.b	@(r0,r4),r0
	.align	2
5:	.byte	0, 1, 2, 2, 3, 3, 3, 3
	.fill	8,1,4
	.fill	16,1,5
	.fill	32,1,6
	.fill	64,1,7
	.fill	128,1,8
	ENDFUNC	ec_ilog
