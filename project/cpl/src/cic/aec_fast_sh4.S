/*
 * The loops of aec_fast.c for the SH4's FPU (SH7785, an SH-4A; little endian); what they compute is the C at the end of
 * aec_fast.c. Leaf code, position independent, no relocations. Complex values are (re, im).
 *
 * FPSCR.SZ = 1: fmov moves two registers, the lower address to the even one (addresses at 8 bytes). fmac multiplies by fr0, so
 * one factor's real part goes by fmac and its imaginary part by fmul: dr0 is then free for the next value.
 */
	.text

	.macro	FUNC name
	.align	5
	.global	\name
	.type	\name,@function
\name:
	.endm

/* void aec_k_mac(float *sum, const float *a, const float *b, int n)
 * sum += a * b for n complex values: 4 a pass, up to 3 under way at a time, then the last n % 4 one by one. */
	FUNC	aec_k_mac
	sts.l	fpscr,@-r15
	fmov.s	fr12,@-r15
	fmov.s	fr13,@-r15
	mov	#0x14,r0
	shll16	r0
	lds	r0,fpscr
	mov	r7,r3
	shlr2	r3
	tst	r3,r3
	bt.s	4f
	mov	#-24,r0
	mov	r5,r1
	add	#96,r1
	mov	r6,r2
	add	#96,r2
	fmov	@r4+,dr4
	pref	@r1
	fmov	@r5+,dr0
	add	#32,r1
	fmov	@r6+,dr2
	pref	@r2
	fmac	fr0,fr2,fr4
	add	#32,r2
	fmac	fr0,fr3,fr5
	fmul	fr1,fr2
	fmul	fr1,fr3
	fmov	@r4+,dr8
	fmov	@r5+,dr0
	fmov	@r6+,dr6
	fmac	fr0,fr6,fr8
	fmac	fr0,fr7,fr9
	fmul	fr1,fr6
	fmul	fr1,fr7
	fmov	@r4+,dr10
	fadd	fr2,fr5
	fmov	@r5+,dr0
	fsub	fr3,fr4
	fmov	@r6+,dr2
	fmac	fr0,fr2,fr10
	fmac	fr0,fr3,fr11
	fmul	fr1,fr2
	fmov	dr4,@(r0,r4)
	fmul	fr1,fr3
	fmov	@r4+,dr12
	fadd	fr6,fr9
	fmov	@r5+,dr0
	fsub	fr7,fr8
	fmov	@r6+,dr6
	fmac	fr0,fr6,fr12
	fmac	fr0,fr7,fr13
	fmul	fr1,fr6
	fmov	dr8,@(r0,r4)
	dt	r3
	bt	3f
	.align	2
2:
	fmul	fr1,fr7
	fmov	@r4+,dr4
	fadd	fr2,fr11
	fmov	@r5+,dr0
	fsub	fr3,fr10
	fmov	@r6+,dr2
	fmac	fr0,fr2,fr4
	pref	@r1
	fmac	fr0,fr3,fr5
	add	#32,r1
	fmul	fr1,fr2
	fmov	dr10,@(r0,r4)
	fmul	fr1,fr3
	fmov	@r4+,dr8
	fadd	fr6,fr13
	fmov	@r5+,dr0
	fsub	fr7,fr12
	fmov	@r6+,dr6
	fmac	fr0,fr6,fr8
	pref	@r2
	fmac	fr0,fr7,fr9
	add	#32,r2
	fmul	fr1,fr6
	fmov	dr12,@(r0,r4)
	fmul	fr1,fr7
	fmov	@r4+,dr10
	fadd	fr2,fr5
	fmov	@r5+,dr0
	fsub	fr3,fr4
	fmov	@r6+,dr2
	fmac	fr0,fr2,fr10
	dt	r3
	fmac	fr0,fr3,fr11
	fmul	fr1,fr2
	fmov	dr4,@(r0,r4)
	fmul	fr1,fr3
	fmov	@r4+,dr12
	fadd	fr6,fr9
	fmov	@r5+,dr0
	fsub	fr7,fr8
	fmov	@r6+,dr6
	fmac	fr0,fr6,fr12
	fmac	fr0,fr7,fr13
	fmul	fr1,fr6
	fmov	dr8,@(r0,r4)
	bf	2b
3:
	fmul	fr1,fr7
	fadd	fr2,fr11
	fsub	fr3,fr10
	mov	#-16,r0
	fmov	dr10,@(r0,r4)
	fadd	fr6,fr13
	fsub	fr7,fr12
	mov	#-8,r0
	fmov	dr12,@(r0,r4)
4:
	mov	#3,r0
	and	r0,r7
	tst	r7,r7
	bt.s	6f
	mov	#-8,r0
5:
	fmov	@r4+,dr4
	fmov	@r5+,dr0
	fmov	@r6+,dr2
	fmac	fr0,fr2,fr4
	fmac	fr0,fr3,fr5
	fmul	fr1,fr2
	fmul	fr1,fr3
	dt	r7
	fadd	fr2,fr5
	fsub	fr3,fr4
	bf.s	5b
	fmov	dr4,@(r0,r4)
6:
	fschg
	fmov.s	@r15+,fr13
	fmov.s	@r15+,fr12
	rts
	lds.l	@r15+,fpscr

/* void aec_k_mac_conj(float *sum, const float *a, const float *b, int n)
 * sum += a * conj(b) for n complex values: 4 a pass, up to 3 under way at a time, then the last n % 4 one by one. */
	FUNC	aec_k_mac_conj
	sts.l	fpscr,@-r15
	fmov.s	fr12,@-r15
	fmov.s	fr13,@-r15
	mov	#0x14,r0
	shll16	r0
	lds	r0,fpscr
	mov	r7,r3
	shlr2	r3
	tst	r3,r3
	bt.s	4f
	mov	#-24,r0
	mov	r5,r1
	add	#96,r1
	mov	r6,r2
	add	#96,r2
	fmov	@r4+,dr4
	pref	@r1
	fmov	@r6+,dr0
	add	#32,r1
	fmov	@r5+,dr2
	pref	@r2
	fmac	fr0,fr2,fr4
	add	#32,r2
	fmac	fr0,fr3,fr5
	fmul	fr1,fr2
	fmul	fr1,fr3
	fmov	@r4+,dr8
	fmov	@r6+,dr0
	fmov	@r5+,dr6
	fmac	fr0,fr6,fr8
	fmac	fr0,fr7,fr9
	fmul	fr1,fr6
	fmul	fr1,fr7
	fmov	@r4+,dr10
	fsub	fr2,fr5
	fmov	@r6+,dr0
	fadd	fr3,fr4
	fmov	@r5+,dr2
	fmac	fr0,fr2,fr10
	fmac	fr0,fr3,fr11
	fmul	fr1,fr2
	fmov	dr4,@(r0,r4)
	fmul	fr1,fr3
	fmov	@r4+,dr12
	fsub	fr6,fr9
	fmov	@r6+,dr0
	fadd	fr7,fr8
	fmov	@r5+,dr6
	fmac	fr0,fr6,fr12
	fmac	fr0,fr7,fr13
	fmul	fr1,fr6
	fmov	dr8,@(r0,r4)
	dt	r3
	bt	3f
	.align	2
2:
	fmul	fr1,fr7
	fmov	@r4+,dr4
	fsub	fr2,fr11
	fmov	@r6+,dr0
	fadd	fr3,fr10
	fmov	@r5+,dr2
	fmac	fr0,fr2,fr4
	pref	@r1
	fmac	fr0,fr3,fr5
	add	#32,r1
	fmul	fr1,fr2
	fmov	dr10,@(r0,r4)
	fmul	fr1,fr3
	fmov	@r4+,dr8
	fsub	fr6,fr13
	fmov	@r6+,dr0
	fadd	fr7,fr12
	fmov	@r5+,dr6
	fmac	fr0,fr6,fr8
	pref	@r2
	fmac	fr0,fr7,fr9
	add	#32,r2
	fmul	fr1,fr6
	fmov	dr12,@(r0,r4)
	fmul	fr1,fr7
	fmov	@r4+,dr10
	fsub	fr2,fr5
	fmov	@r6+,dr0
	fadd	fr3,fr4
	fmov	@r5+,dr2
	fmac	fr0,fr2,fr10
	dt	r3
	fmac	fr0,fr3,fr11
	fmul	fr1,fr2
	fmov	dr4,@(r0,r4)
	fmul	fr1,fr3
	fmov	@r4+,dr12
	fsub	fr6,fr9
	fmov	@r6+,dr0
	fadd	fr7,fr8
	fmov	@r5+,dr6
	fmac	fr0,fr6,fr12
	fmac	fr0,fr7,fr13
	fmul	fr1,fr6
	fmov	dr8,@(r0,r4)
	bf	2b
3:
	fmul	fr1,fr7
	fsub	fr2,fr11
	fadd	fr3,fr10
	mov	#-16,r0
	fmov	dr10,@(r0,r4)
	fsub	fr6,fr13
	fadd	fr7,fr12
	mov	#-8,r0
	fmov	dr12,@(r0,r4)
4:
	mov	#3,r0
	and	r0,r7
	tst	r7,r7
	bt.s	6f
	mov	#-8,r0
5:
	fmov	@r4+,dr4
	fmov	@r6+,dr0
	fmov	@r5+,dr2
	fmac	fr0,fr2,fr4
	fmac	fr0,fr3,fr5
	fmul	fr1,fr2
	fmul	fr1,fr3
	dt	r7
	fsub	fr2,fr5
	fadd	fr3,fr4
	bf.s	5b
	fmov	dr4,@(r0,r4)
6:
	fschg
	fmov.s	@r15+,fr13
	fmov.s	@r15+,fr12
	rts
	lds.l	@r15+,fpscr

/* void aec_k_real(float *x, const float *z, const float *h, int m)
 * The spectrum of 2 m real values, but for x[0], x[m / 2] and x[m], from the complex FFT z of their m pairs taken with the
 * opposite sign, z[m - k] = Z[k]. h: cos, sin of pi k / m, halved, from k = 1 on.
 *   e = (Z[k] + conj Z[m - k]) / 2, o = (Z[k] - conj Z[m - k]) / i, t = o (h.cos - i h.sin); x[k] = e + t, x[m - k] = conj(e - t) */
	FUNC	aec_k_real
	sts.l	fpscr,@-r15
	mov	#0x04,r0
	shll16	r0
	lds	r0,fpscr
	mov	r7,r0
	shll2	r0
	shll	r0
	mov	r4,r2
	add	r0,r2
	mov	r5,r1
	add	r0,r1
	add	#8,r4
	add	#8,r5
	add	#-8,r1
	mov	r7,r3
	shlr	r3
	add	#-1,r3
	mova	9f,r0
	fmov.s	@r0,fr3
	mov	#4,r0
	.align	2
1:
	fmov.s	@r5+,fr7
	fmov.s	@r1+,fr5
	fmov.s	@r5+,fr6
	fmov.s	@r1,fr4
	fmov	fr5,fr8
	fmov.s	@r6+,fr0
	fadd	fr7,fr8
	fmov	fr4,fr9
	fsub	fr5,fr7
	fmov.s	@r6+,fr1
	fsub	fr6,fr9
	add	#-12,r1
	fadd	fr4,fr6
	fmov	fr7,fr10
	fmul	fr3,fr8
	fmul	fr1,fr10
	fmul	fr3,fr9
	fmov	fr6,fr2
	fmul	fr1,fr2
	fmac	fr0,fr6,fr10
	fneg	fr2
	fmac	fr0,fr7,fr2
	fmov	fr8,fr11
	fadd	fr10,fr8
	fsub	fr10,fr11
	fmov	fr2,fr6
	fadd	fr9,fr6
	fsub	fr9,fr2
	dt	r3
	fmov.s	fr2,@-r2
	fmov.s	fr8,@r4
	fmov.s	fr6,@(r0,r4)
	fmov.s	fr11,@-r2
	bf.s	1b
	add	#8,r4
	rts
	lds.l	@r15+,fpscr
	.align	2
9:	.float	0.5

/* void aec_k_herm(float *z, const float *x, const float *h, int m)
 * The other way, halved: z[k] = (p + i q (h.cos + i h.sin) * 2) / 2 with p, q = x[k] +, - conj x[m - k], for a complex FFT that
 * gives the 2 m real values as m pairs; not z[0] and z[m / 2]. */
	FUNC	aec_k_herm
	sts.l	fpscr,@-r15
	mov	#0x04,r0
	shll16	r0
	lds	r0,fpscr
	mov	r7,r0
	shll2	r0
	shll	r0
	mov	r4,r2
	add	r0,r2
	mov	r5,r1
	add	r0,r1
	add	#8,r4
	add	#8,r5
	add	#-8,r1
	mov	r7,r3
	shlr	r3
	add	#-1,r3
	mova	9f,r0
	fmov.s	@r0,fr3
	mov	#4,r0
	.align	2
1:
	fmov.s	@r5+,fr5
	fmov.s	@r1+,fr7
	fmov.s	@r5+,fr4
	fmov.s	@r1,fr6
	fmov	fr5,fr8
	fmov.s	@r6+,fr0
	fadd	fr7,fr8
	fmov	fr4,fr9
	fsub	fr7,fr5
	fmov.s	@r6+,fr1
	fsub	fr6,fr9
	add	#-12,r1
	fadd	fr6,fr4
	fmov	fr4,fr10
	fmul	fr3,fr8
	fmul	fr1,fr10
	fmul	fr3,fr9
	fmov	fr5,fr2
	fmul	fr1,fr2
	fneg	fr10
	fmac	fr0,fr5,fr10
	fmac	fr0,fr4,fr2
	fmov	fr8,fr11
	fsub	fr2,fr8
	fadd	fr2,fr11
	fmov	fr10,fr6
	fadd	fr9,fr6
	fsub	fr9,fr10
	dt	r3
	fmov.s	fr10,@-r2
	fmov.s	fr8,@r4
	fmov.s	fr6,@(r0,r4)
	fmov.s	fr11,@-r2
	bf.s	1b
	add	#8,r4
	rts
	lds.l	@r15+,fpscr
	.align	2
9:	.float	0.5

/* void aec_k_dot2(float *sum, const float *x, const float *y, const float *h, int n4)
 * 4 n4 products of x and h into four sums, then those, to sum[0]; of y and h to sum[1]. */
	FUNC	aec_k_dot2
	mov.l	@r15,r1
	sts.l	fpscr,@-r15
	mov	#0x04,r0
	shll16	r0
	lds	r0,fpscr
	fldi0	fr4
	fldi0	fr5
	fldi0	fr6
	fldi0	fr7
	fldi0	fr8
	fldi0	fr9
	fldi0	fr10
	fldi0	fr11
	.align	2
1:
	fmov.s	@r7+,fr0
	fmov.s	@r5+,fr1
	fmov.s	@r6+,fr2
	fmac	fr0,fr1,fr4
	fmov.s	@r5+,fr3
	fmac	fr0,fr2,fr8
	fmov.s	@r7+,fr0
	fmov.s	@r6+,fr2
	fmac	fr0,fr3,fr5
	fmov.s	@r5+,fr1
	fmac	fr0,fr2,fr9
	fmov.s	@r7+,fr0
	fmov.s	@r6+,fr2
	fmac	fr0,fr1,fr6
	fmov.s	@r5+,fr3
	fmac	fr0,fr2,fr10
	fmov.s	@r7+,fr0
	fmov.s	@r6+,fr2
	dt	r1
	fmac	fr0,fr3,fr7
	bf.s	1b
	fmac	fr0,fr2,fr11
	fadd	fr5,fr4
	fadd	fr7,fr6
	fadd	fr9,fr8
	fadd	fr11,fr10
	fadd	fr6,fr4
	fadd	fr10,fr8
	fmov.s	fr4,@r4
	add	#4,r4
	fmov.s	fr8,@r4
	rts
	lds.l	@r15+,fpscr

/* void aec_k_filter(float *y, const float *const *x, const float *const *w, int blocks, int n)
 * y = sum over the blocks k of x[k] * w[k], n complex values, from 0 and in the order of k, each step as aec_k_mac's: the
 * sums stay in registers, 4 bins a pass. blocks > 0, n > 0, every array at 8 bytes. */
	FUNC	aec_k_filter
	mov.l	@r15,r0
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	sts.l	fpscr,@-r15
	fmov.s	fr12,@-r15
	fmov.s	fr13,@-r15
	mov	#0x14,r1
	shll16	r1
	lds	r1,fpscr
	mov	#0,r11
	mov	r0,r10
	shlr2	r10
	tst	r10,r10
	bt	4f
2:
	fldi0	fr4
	fldi0	fr5
	fldi0	fr6
	fldi0	fr7
	fldi0	fr8
	fldi0	fr9
	fldi0	fr10
	fldi0	fr11
	mov	r5,r1
	mov	r6,r2
	mov	r7,r3
	.align	2
3:
	mov.l	@r1+,r8
	mov.l	@r2+,r9
	add	r11,r8
	add	r11,r9
	fmov	@r8+,dr0
	fmov	@r9+,dr2
	fmac	fr0,fr2,fr4
	fmac	fr0,fr3,fr5
	fmul	fr1,fr2
	fmul	fr1,fr3
	fmov	@r8+,dr0
	fmov	@r9+,dr12
	fmac	fr0,fr12,fr6
	fmac	fr0,fr13,fr7
	fmul	fr1,fr12
	fmul	fr1,fr13
	fadd	fr2,fr5
	fsub	fr3,fr4
	fmov	@r8+,dr0
	fmov	@r9+,dr2
	fmac	fr0,fr2,fr8
	fmac	fr0,fr3,fr9
	fmul	fr1,fr2
	fmul	fr1,fr3
	fadd	fr12,fr7
	fsub	fr13,fr6
	fmov	@r8+,dr0
	fmov	@r9+,dr12
	fmac	fr0,fr12,fr10
	fmac	fr0,fr13,fr11
	fmul	fr1,fr12
	fmul	fr1,fr13
	pref	@r8
	pref	@r9
	fadd	fr2,fr9
	fsub	fr3,fr8
	fadd	fr12,fr11
	fsub	fr13,fr10
	dt	r3
	bf	3b
	fmov	dr4,@r4
	add	#8,r4
	fmov	dr6,@r4
	add	#8,r4
	fmov	dr8,@r4
	add	#8,r4
	fmov	dr10,@r4
	add	#8,r4
	dt	r10
	bf.s	2b
	add	#32,r11
4:
	and	#3,r0
	tst	r0,r0
	bt	7f
	mov	r0,r10
5:
	fldi0	fr4
	fldi0	fr5
	mov	r5,r1
	mov	r6,r2
	mov	r7,r3
6:
	mov.l	@r1+,r8
	mov.l	@r2+,r9
	add	r11,r8
	add	r11,r9
	fmov	@r8+,dr0
	fmov	@r9+,dr2
	fmac	fr0,fr2,fr4
	fmac	fr0,fr3,fr5
	fmul	fr1,fr2
	fmul	fr1,fr3
	fadd	fr2,fr5
	fsub	fr3,fr4
	dt	r3
	bf	6b
	fmov	dr4,@r4
	add	#8,r4
	dt	r10
	bf.s	5b
	add	#8,r11
7:
	fschg
	fmov.s	@r15+,fr13
	fmov.s	@r15+,fr12
	lds.l	@r15+,fpscr
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8

/* void aec_k_smooth(const float *x, float *y, int n, float up, float down)
 * y follows |x.re| + |x.im| of n complex values: d = that - y; y += up d if d > 1e-15, down d if d < -1e-15. up is in fr5 and
 * down in fr4, as gcc passes them. */
	FUNC	aec_k_smooth
	sts.l	fpscr,@-r15
	mov	#0x04,r0
	shll16	r0
	lds	r0,fpscr
	cmp/pl	r6
	bf	9f
	mova	8f,r0
	fmov.s	@r0+,fr0
	fmov.s	@r0,fr7
	.align	2
1:
	fmov.s	@r4+,fr2
	fmov.s	@r4+,fr3
	fabs	fr2
	fabs	fr3
	fmov.s	@r5,fr1
	fadd	fr3,fr2
	fsub	fr1,fr2
	fcmp/gt	fr0,fr2
	bt	2f
	fcmp/gt	fr2,fr7
	bf	3f
	bra	4f
	fmul	fr4,fr2
2:
	fmul	fr5,fr2
4:
	fadd	fr2,fr1
	fmov.s	fr1,@r5
3:
	dt	r6
	bf.s	1b
	add	#4,r5
9:
	rts
	lds.l	@r15+,fpscr
	.align	2
8:	.long	0x26901d7d, 0xa6901d7d

/* void aec_k_copy(float *dst, const float *src, int n)
 * n pairs of floats, one after the other: 4 a pass by FPSCR.SZ = 1 when both are at 8 bytes, else one float at a time. */
	FUNC	aec_k_copy
	sts.l	fpscr,@-r15
	cmp/pl	r6
	bf	9f
	mov	r4,r0
	or	r5,r0
	tst	#7,r0
	bf.s	5f
	mov	#0x04,r1
	mov	#0x14,r1
	shll16	r1
	lds	r1,fpscr
	mov	r4,r0
	sub	r5,r0
	add	#-8,r0
	mov	r6,r1
	shlr2	r1
	tst	r1,r1
	bt	2f
	.align	2
1:
	fmov	@r5+,dr0
	fmov	dr0,@(r0,r5)
	fmov	@r5+,dr2
	fmov	dr2,@(r0,r5)
	fmov	@r5+,dr4
	fmov	dr4,@(r0,r5)
	fmov	@r5+,dr6
	dt	r1
	bf.s	1b
	fmov	dr6,@(r0,r5)
2:
	mov	#3,r1
	and	r1,r6
	tst	r6,r6
	bt	9f
3:
	fmov	@r5+,dr0
	dt	r6
	bf.s	3b
	fmov	dr0,@(r0,r5)
	bra	9f
	nop
5:
	shll16	r1
	lds	r1,fpscr
	mov	r4,r0
	sub	r5,r0
	add	#-4,r0
6:
	fmov.s	@r5+,fr0
	fmov.s	fr0,@(r0,r5)
	fmov.s	@r5+,fr0
	dt	r6
	bf.s	6b
	fmov.s	fr0,@(r0,r5)
9:
	rts
	lds.l	@r15+,fpscr
