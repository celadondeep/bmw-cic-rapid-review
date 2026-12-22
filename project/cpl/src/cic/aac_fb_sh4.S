/*
 * The loops of aac_fb.c for the SH4's FPU (SH7785, an SH-4A; little endian). What they compute: the C at the end of
 * aac_fb.c, operation by operation, with fmac where it has fmaf(). Leaf code, position independent, no relocations.
 *
 * The bodies are scheduled for the SH-4A: two instructions a cycle if they are of different groups (arithmetic, load /
 * store / register move, integer), fadd 3 cycles, fmul and fmac 5. Where it says so, a pass of the loop does the first
 * part of one element and the rest of the one before: the first pass writes garbage below the output and the last one
 * reads above the input, both inside the arrays' room (AAC_FB_ROOM).
 *
 * With FPSCR.SZ = 1 ("PAIRS") fmov moves two registers, an even one and the next. In little endian with PR = 0 the lower
 * address is the even register (SH-4A manual, figure "Relationship between SZ bit and Endian"); complex values are (re, im)
 * in (even, odd). fmac multiplies by fr0, so one factor of each is brought there. Addresses must be at 8 bytes.
 */

#define ARG5 48                        /* the fifth argument, after ENTER */

	.text

	.macro	FUNC name
	.align	5
	.global	\name
	.type	\name,@function
\name:
	.endm

/* Saves r8 - r14, FPSCR and fr12 - fr15 and sets single precision (PR = 0), round to nearest, denormals as zero. */
	.macro	ENTER mode
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	mov.l	r12,@-r15
	mov.l	r13,@-r15
	mov.l	r14,@-r15
	sts.l	fpscr,@-r15
	fmov.s	fr12,@-r15
	fmov.s	fr13,@-r15
	fmov.s	fr14,@-r15
	fmov.s	fr15,@-r15
	mov	#\mode,r0
	shll16	r0
	lds	r0,fpscr
	.endm

	.macro	LEAVE mode
	.if	\mode - SINGLES
	fschg
	.endif
	fmov.s	@r15+,fr15
	fmov.s	@r15+,fr14
	fmov.s	@r15+,fr13
	fmov.s	@r15+,fr12
	lds.l	@r15+,fpscr
	mov.l	@r15+,r14
	mov.l	@r15+,r13
	mov.l	@r15+,r12
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
	.endm

	.equ	SINGLES,0x04           /* FPSCR >> 16: DN */
	.equ	PAIRS,0x14             /* DN, SZ */

/* void aac_k_pre(float *z, const float *x, const float *t, int n8)
 * x upwards r4, downwards r5, t r12, z upwards r8 and r10, downwards r9. 28 instructions, 22 cycles for 1 element, 2 elements under way at a time. */
	FUNC	aac_k_pre
	ENTER	SINGLES
	mov	r7,r1
	mov	r6,r12
	shll2	r7
	shll	r7
	mov	r4,r9
	add	r7,r9
	mov	r9,r8
	mov	r9,r10
	add	#4,r10
	mov	r5,r4
	add	r7,r4
	mov	r4,r5
	add	#-8,r5
	add	#8,r9
	add	#1,r1
	mov	#-8,r0
	.align 2
1:
	fmov	fr5,@-r9
	fmac	fr0,fr7,fr3
	fmov	fr1,@-r9
	fmov	@r4+,fr7
	fmov	@r4+,fr6
	fmov	fr2,@(r0,r8)
	fmov	@r12+,fr2
	fmov	@r12+,fr0
	fmov	@r12+,fr1
	fmov	fr3,@(r0,r10)
	add	#8,r0
	fmov	@r5+,fr4
	fmov	fr1,fr5
	fneg	fr1
	fmul	fr6,fr5
	fmov	fr2,fr3
	fmul	fr4,fr1
	fneg	fr2
	fmov	@r5+,fr8
	fmul	fr7,fr2
	add	#-16,r5
	fmac	fr0,fr4,fr5
	fmac	fr0,fr6,fr1
	fmov	@r12+,fr0
	fmul	fr8,fr3
	dt	r1
	bf.s	1b
	fmac	fr0,fr8,fr2
	LEAVE	SINGLES

/* void aac_k_r2(const float *cc, float *ch, const float *w, int ido)
 * The blocks of cc r4, r5, of ch r8, r9, w r12. 36 instructions, 22 cycles for 2 elements, 2 passes under way at a time. */
	FUNC	aac_k_r2
	ENTER	PAIRS
	mov	r7,r1
	shll2	r7
	shll	r7
	mov	r6,r12
	mov	r5,r8
	mov	r5,r9
	add	r7,r9
	mov	r4,r5
	add	r7,r5
	shlr	r1
	add	#1,r1
	mov	#-16,r0
	.align 2
1:
	fmov	@r5+,dr8
	fadd	fr2,fr10
	fmov	dr14,@(r0,r9)
	fadd	fr3,fr11
	fmov	@r4+,dr14
	fmac	fr0,fr7,fr12
	fmov	dr4,@(r0,r8)
	fmac	fr0,fr6,fr13
	fmov	@r12+,dr0
	add	#8,r0
	fmov	dr14,dr4
	fsub	fr8,fr14
	fsub	fr9,fr15
	fmov	dr10,@(r0,r8)
	fadd	fr8,fr4
	fmov	@r5+,dr2
	fmov	dr12,@(r0,r9)
	add	#8,r0
	fmov	dr14,dr6
	fmul	fr1,fr14
	fmul	fr1,fr15
	fmov	@r4+,dr12
	fadd	fr9,fr5
	fneg	fr7
	fmov	dr12,dr10
	fsub	fr2,fr12
	fmac	fr0,fr7,fr14
	fmac	fr0,fr6,fr15
	fsub	fr3,fr13
	fmov	@r12+,dr0
	fmov	dr12,dr6
	fmul	fr1,fr12
	fmul	fr1,fr13
	dt	r1
	bf.s	1b
	fneg	fr7
	LEAVE	PAIRS

/* void aac_k_r3(const float *cc, float *ch, const float *w, int ido)
 * The blocks of cc r4 - r6, of ch r8 - r10, w r12, constants r2, r3. 44 instructions, 28 cycles for 1 element, 2 elements under way at a time. */
	FUNC	aac_k_r3
	ENTER	PAIRS
	mov	r7,r1
	shll2	r7
	shll	r7
	mov	r6,r12
	mov	r5,r8
	mov	r5,r9
	add	r7,r9
	mov	r9,r10
	add	r7,r10
	mov	r4,r5
	add	r7,r5
	mov	r5,r6
	add	r7,r6
	mova	.Lradix3,r0
	mov	r0,r2
	mov	r0,r3
	add	#8,r3
	add	#1,r1
	mov	#-8,r0
	.align 2
1:
	fmov	@r5+,dr12
	fmac	fr0,fr2,fr15
	fmov	dr6,dr0
	fmov	@r6+,dr2
	fmac	fr0,fr8,fr5
	fmov	dr12,dr6
	fmac	fr0,fr9,fr4
	fmov	@r2,dr0
	fsub	fr3,fr7
	fmov	dr14,@(r0,r9)
	fmov	@r4+,dr14
	fadd	fr2,fr12
	fadd	fr3,fr13
	fmov	dr10,@(r0,r8)
	fmov	dr4,@(r0,r10)
	add	#8,r0
	fmov	dr14,dr10
	fmac	fr0,fr12,fr14
	fmac	fr0,fr13,fr15
	fmov	@r12+,dr8
	fadd	fr13,fr11
	fsub	fr2,fr6
	fmov	@r3,dr0
	fadd	fr12,fr10
	fmov	dr14,dr4
	fmac	fr0,fr6,fr15
	fmac	fr0,fr7,fr4
	fneg	fr7
	fneg	fr6
	fmac	fr0,fr7,fr14
	fmac	fr0,fr6,fr5
	fmov	dr8,dr0
	fmov	@r12+,dr6
	fmov	dr14,dr2
	fmul	fr9,fr14
	fmul	fr9,fr15
	fneg	fr3
	fmov	dr4,dr8
	fmul	fr7,fr5
	fneg	fr9
	fmul	fr7,fr4
	dt	r1
	bf.s	1b
	fmac	fr0,fr3,fr14
	LEAVE	PAIRS
	.align	3
.Lradix3:
	.float	-0.5, 0, 0.866025403784439, 0

/* void aac_k_r4(const float *cc, float *ch, const float *w, int ido, int l1)
 * The blocks of cc r4 - r7, of ch r8 - r11 (r0 the offset), w r12 (its start r14), ido r13, blocks left r2.
 * 52 instructions, 36 cycles for a point of each block, 2 under way at a time, also from one block to the next: the loop runs 1 more at the end. */
	FUNC	aac_k_r4
	ENTER	PAIRS
	mov.l	@(ARG5,r15),r2
	mov	r7,r13
	mov	r6,r14
	mov	r6,r12
	mul.l	r2,r13
	mov	r5,r8
	shll2	r7
	shll	r7
	mov	r7,r3
	add	r7,r3
	add	r7,r3
	sts	macl,r1
	shll2	r1
	shll	r1
	mov	r8,r9
	add	r1,r9
	mov	r9,r10
	add	r1,r10
	mov	r10,r11
	add	r1,r11
	mov	r4,r5
	add	r7,r5
	mov	r5,r6
	add	r7,r6
	add	r6,r7
	mov	#-8,r0
	mov	r13,r1
	.align 2
1:
	fmov	dr12,@(r0,r8)
	dt	r1
	fmov	dr6,@(r0,r10)
	fmov	@r4+,dr6
	fmul	fr1,fr15
	fmov	@r6+,dr12
	fmul	fr1,fr14
	fmov	dr10,@(r0,r11)
	fmov	dr6,dr10
	fadd	fr12,fr6
	fneg	fr5
	fmov	@r7+,dr8
	fmac	fr0,fr4,fr15
	fmov	@r5+,dr2
	fmac	fr0,fr5,fr14
	fsub	fr13,fr11
	fadd	fr13,fr7
	fmov	dr2,dr4
	fadd	fr8,fr2
	fadd	fr9,fr3
	fmov	@r12+,dr0
	fsub	fr12,fr10
	fmov	dr14,@(r0,r9)
	fmov	dr6,dr12
	fsub	fr2,fr6
	fsub	fr3,fr7
	add	#8,r0
	fsub	fr8,fr4
	fsub	fr9,fr5
	fmov	dr10,dr14
	fmov	dr6,dr8
	fmul	fr1,fr7
	fmul	fr1,fr6
	fneg	fr9
	fsub	fr5,fr14
	fadd	fr3,fr13
	fsub	fr4,fr11
	fmac	fr0,fr8,fr7
	fmac	fr0,fr9,fr6
	fadd	fr5,fr10
	fmov	@r12+,dr0
	fadd	fr2,fr12
	fadd	fr4,fr15
	fmov	dr10,dr2
	fmul	fr1,fr11
	fmul	fr1,fr10
	fneg	fr3
	fmac	fr0,fr2,fr11
	fmac	fr0,fr3,fr10
	fmov	dr14,dr4
	bf.s	1b
	fmov	@r12+,dr0
	dt	r2
	cmp/pl	r2
	bt.s	2f
	mov	r13,r1
	tst	r2,r2
	bt.s	1b
	mov	#1,r1
	bra	3f
	nop
2:
	add	r3,r4
	add	r3,r5
	add	r3,r6
	add	r3,r7
	bra	1b
	mov	r14,r12
3:
	LEAVE	PAIRS

/* void aac_k_r4_last(const float *cc, float *ch, int l1)
 * cc r4, the blocks of ch r8 - r11. 31 instructions, 17 cycles for 1 element, 2 elements under way at a time. */
	FUNC	aac_k_r4_last
	ENTER	PAIRS
	mov	r6,r1
	shll2	r6
	shll	r6
	mov	r5,r8
	mov	r5,r9
	add	r6,r9
	mov	r9,r10
	add	r6,r10
	mov	r10,r11
	add	r6,r11
	add	#1,r1
	mov	#-8,r0
	.align 2
1:
	fsub	fr4,fr6
	fmov	dr8,@(r0,r10)
	fmov	@r4+,dr8
	fadd	fr0,fr2
	fmov	@r4+,dr0
	fadd	fr7,fr12
	fmov	@r4+,dr14
	fsub	fr6,fr13
	fmov	@r4+,dr4
	fadd	fr6,fr11
	fmov	dr2,@(r0,r8)
	fsub	fr7,fr10
	fmov	dr12,@(r0,r11)
	dt	r1
	fmov	dr8,dr12
	fadd	fr15,fr9
	fsub	fr14,fr12
	fmov	dr10,@(r0,r9)
	fadd	fr14,fr8
	add	#8,r0
	fmov	dr0,dr6
	fadd	fr4,fr0
	fadd	fr5,fr1
	fsub	fr15,fr13
	fmov	dr8,dr2
	fsub	fr0,fr8
	fsub	fr1,fr9
	fsub	fr5,fr7
	fmov	dr12,dr10
	bf.s	1b
	fadd	fr1,fr3
	LEAVE	PAIRS

/* void aac_k_r5_last(const float *cc, float *ch, int l1)
 * cc r4, the blocks of ch r8 - r12, constants r5 - r7, r13. 62 instructions, 50 cycles for 1 element, 2 elements under way at a time. */
	FUNC	aac_k_r5_last
	ENTER	PAIRS
	mov	r6,r1
	shll2	r6
	shll	r6
	mov	r5,r8
	mov	r5,r9
	add	r6,r9
	mov	r9,r10
	add	r6,r10
	mov	r10,r11
	add	r6,r11
	mov	r11,r12
	add	r6,r12
	mova	.Lradix5,r0
	mov	r0,r5
	mov	r0,r6
	add	#8,r6
	mov	r0,r7
	add	#16,r7
	mov	r0,r13
	add	#24,r13
	add	#1,r1
	mov	#-8,r0
	.align 2
1:
	fmov	dr6,@(r0,r8)
	fmov	dr10,@(r0,r12)
	fadd	fr13,fr0
	fmov	dr4,@(r0,r9)
	fsub	fr12,fr1
	fmov	@r4+,dr4
	fsub	fr13,fr14
	fmov	@r4+,dr10
	fadd	fr12,fr15
	fmov	@r4+,dr12
	fmov	@r4+,dr8
	dt	r1
	fmov	dr0,@(r0,r11)
	fmov	dr14,@(r0,r10)
	add	#8,r0
	fmov	dr12,dr2
	fadd	fr8,fr12
	fmov	@r4+,dr6
	fsub	fr8,fr2
	fsub	fr9,fr3
	fmov	@r5,dr0
	fadd	fr9,fr13
	fmov	dr10,dr8
	fadd	fr6,fr10
	fadd	fr7,fr11
	fmov	dr4,dr14
	fsub	fr6,fr8
	fsub	fr7,fr9
	fmov	dr4,dr6
	fmac	fr0,fr11,fr5
	fmac	fr0,fr10,fr4
	fmac	fr0,fr12,fr14
	fmac	fr0,fr13,fr15
	fadd	fr10,fr6
	fmov	@r6,dr0
	fadd	fr11,fr7
	fmac	fr0,fr12,fr4
	fmac	fr0,fr11,fr15
	fmac	fr0,fr13,fr5
	fmac	fr0,fr10,fr14
	fadd	fr13,fr7
	fmov	@r7,dr0
	fadd	fr12,fr6
	fmov	dr8,dr12
	fmul	fr1,fr9
	fmov	dr4,dr10
	fmul	fr1,fr8
	fmac	fr0,fr3,fr9
	fneg	fr3
	fmac	fr0,fr2,fr8
	fneg	fr2
	fmov	@r13,dr0
	fmul	fr1,fr13
	fmul	fr1,fr12
	fadd	fr9,fr10
	fadd	fr8,fr5
	fmac	fr0,fr3,fr13
	fmac	fr0,fr2,fr12
	fsub	fr8,fr11
	fmov	dr14,dr0
	bf.s	1b
	fsub	fr9,fr4
	LEAVE	PAIRS
	.align	3
.Lradix5:
	.float	0.309016994374947, 0, -0.809016994374947, 0
	.float	0.587785252292473, 0.951056516295154, 0.951056516295154, 0.587785252292473

/* void aac_k_half(float *up, float *down, const float *z, const float *t, int n8)
 * z upwards r4, downwards r5, t r12, results r8 and r9. 46 instructions, 31 cycles for 2 elements, 2 passes under way at a time. */
	FUNC	aac_k_half
	ENTER	PAIRS
	mov.l	@(ARG5,r15),r1
	mov	r4,r8
	mov	r5,r9
	mov	r7,r12
	mov	r1,r4
	shll2	r4
	shll	r4
	add	r6,r4
	mov	r4,r5
	add	#-8,r5
	add	#8,r5
	add	#16,r9
	shlr	r1
	add	#1,r1
	mov	#-16,r0
	.align 2
1:
	fmov	dr6,@(r0,r8)
	fmac	fr0,fr5,fr10
	fmov	dr8,dr0
	fmov	@r12+,dr8
	fmac	fr0,fr4,fr11
	fmov	dr2,@-r9
	fmac	fr0,fr15,fr12
	fmov	@r4+,dr4
	add	#8,r0
	fmov	dr8,dr6
	add	#-8,r5
	fmov	@r5,dr14
	dt	r1
	fmov	dr10,@(r0,r8)
	fmov	@r12+,dr10
	fmov	dr12,@-r9
	add	#8,r0
	fmul	fr15,fr7
	fneg	fr15
	fmov	dr10,dr2
	fmul	fr15,fr2
	fmul	fr5,fr3
	fneg	fr5
	fmul	fr5,fr6
	fmov	dr14,dr0
	fmac	fr0,fr10,fr7
	fmov	@r12+,dr14
	add	#-8,r5
	fmac	fr0,fr9,fr2
	fmov	dr4,dr0
	fmac	fr0,fr8,fr3
	fmov	@r12+,dr4
	fmac	fr0,fr11,fr6
	fmov	@r4+,dr8
	fmov	dr14,dr10
	fmov	dr4,dr12
	fmul	fr9,fr13
	fneg	fr9
	fmul	fr9,fr10
	fmov	dr8,dr0
	fmov	@r5,dr8
	fmul	fr9,fr11
	fneg	fr9
	fmul	fr9,fr12
	bf.s	1b
	fmac	fr0,fr14,fr13
	LEAVE	PAIRS

/* void aac_k_rotate(float *time, const float *p, const float *y, const float *v, int n)
 * p r4, y downwards r5, v r6, time upwards r8, downwards r9. 46 instructions, 34 cycles for 2 elements. */
	FUNC	aac_k_rotate
	ENTER	PAIRS
	mov.l	@(ARG5,r15),r1
	mov	r4,r8
	mov	r1,r0
	shll2	r0
	mov	r4,r9
	add	r0,r9
	add	r0,r9
	mov	r5,r4
	mov	r6,r5
	add	r0,r5
	add	#-8,r5
	mov	r7,r6
	shlr	r1
	shlr	r1
	mov	#0,r0
	.align 2
1:
	fmov	@r6+,dr4
	dt	r1
	fmov	@r4+,dr8
	fmov	@r6+,dr12
	fmov	dr4,dr10
	fmov	@r5,dr2
	fmul	fr9,fr11
	add	#-8,r5
	fmov	dr12,dr6
	fmul	fr9,fr6
	fmov	@r5,dr14
	fmul	fr3,fr10
	fneg	fr3
	fmul	fr3,fr7
	fmov	dr2,dr0
	fmac	fr0,fr12,fr11
	fmov	@r6+,dr2
	fneg	fr5
	add	#-8,r5
	fmac	fr0,fr5,fr6
	fmov	dr8,dr0
	fmac	fr0,fr4,fr7
	fmov	@r6+,dr8
	fmac	fr0,fr13,fr10
	fmov	@r4+,dr4
	fmov	dr2,dr12
	fmul	fr15,fr12
	fneg	fr15
	fmul	fr5,fr13
	fmov	dr14,dr0
	fmov	dr6,@-r9
	fmov	dr8,dr6
	fmov	dr10,@(r0,r8)
	fmul	fr5,fr6
	fmul	fr15,fr7
	fneg	fr3
	add	#8,r0
	fmac	fr0,fr8,fr13
	fmac	fr0,fr3,fr6
	fmov	dr4,dr0
	fmac	fr0,fr9,fr12
	fmac	fr0,fr2,fr7
	fmov	dr12,@(r0,r8)
	add	#8,r0
	bf.s	1b
	fmov	dr6,@-r9
	LEAVE	PAIRS

/* void aac_k_long(float *time, float *p, const float *z, const float *t, const float *v)
 * z upwards r4, downwards r5, t r12, v r13, p read r6, written r7, time upwards r8, downwards r9. 82 instructions, 56 cycles for 2 elements. */
	FUNC	aac_k_long
	ENTER	PAIRS
	mov.l	@(ARG5,r15),r13
	mov	r7,r12
	mov	r4,r8
	mov.w	.Lhalf_time,r0
	mov	r4,r9
	add	r0,r9
	add	r0,r9
	mov	r6,r4
	add	r0,r4
	mov	r5,r6
	mov	r5,r7
	mov	r4,r5
	add	#-8,r5
	mov	r0,r1
	shlr2	r1
	shlr	r1
	shlr	r1
	mov	#0,r0
	.align 2
1:
	fmov	@r12+,dr2
	dt	r1
	fmov	@r12+,dr12
	fmov	@r4+,dr4
	fmov	dr2,dr10
	fmov	dr12,dr6
	fmul	fr5,fr7
	fneg	fr5
	fmul	fr5,fr10
	fmov	@r5,dr8
	add	#-8,r5
	fmov	@r13+,dr14
	fmov	dr4,dr0
	fmul	fr9,fr11
	fneg	fr9
	fmul	fr9,fr6
	fmov	@r13+,dr4
	fmac	fr0,fr13,fr10
	fmac	fr0,fr2,fr7
	fmov	dr8,dr0
	fmac	fr0,fr12,fr11
	fmov	dr4,dr8
	fmac	fr0,fr3,fr6
	fmov	dr14,dr12
	fmov	@r6+,dr2
	fmul	fr7,fr12
	fneg	fr7
	fmul	fr7,fr9
	fneg	fr15
	fmov	dr10,@(r0,r7)
	fmul	fr3,fr13
	fmov	dr2,dr0
	fmul	fr3,fr8
	fmov	@r5,dr10
	fmac	fr0,fr5,fr12
	fmov	@r12+,dr2
	fmac	fr0,fr14,fr9
	add	#-8,r5
	fmov	dr6,dr0
	fmac	fr0,fr4,fr13
	fmov	@r12+,dr6
	fmac	fr0,fr15,fr8
	fmov	dr2,dr4
	fmul	fr11,fr5
	fneg	fr11
	fmov	dr6,dr14
	fmul	fr11,fr14
	fmov	dr10,dr0
	fmov	@r4+,dr10
	fmov	dr12,@(r0,r8)
	fmov	dr8,@-r9
	fmac	fr0,fr6,fr5
	fmul	fr11,fr15
	fneg	fr11
	fmul	fr11,fr4
	fmov	@r6+,dr8
	fmac	fr0,fr3,fr14
	fmov	@r13+,dr12
	fmov	dr10,dr0
	add	#8,r0
	fmov	@r13+,dr10
	fmac	fr0,fr2,fr15
	fmac	fr0,fr7,fr4
	fmov	dr12,dr2
	fmov	dr10,dr6
	fmul	fr9,fr3
	fmul	fr9,fr6
	fmul	fr15,fr2
	fneg	fr15
	fmul	fr15,fr7
	fmov	dr14,dr0
	fmac	fr0,fr10,fr3
	fneg	fr13
	fmov	dr4,@(r0,r7)
	fmac	fr0,fr13,fr6
	fmov	dr8,dr0
	fmac	fr0,fr11,fr2
	fmac	fr0,fr12,fr7
	fmov	dr2,@(r0,r8)
	add	#8,r0
	bf.s	1b
	fmov	dr6,@-r9
	LEAVE	PAIRS
.Lhalf_time:
	.word	2048

/* void aac_k_eld(float *time, const float *const r[4], const float *w, int n)
 * r upwards r4 and r5, downwards r6 and r7, w r12, time r8. 66 instructions, 62 cycles for 4 elements, 2 passes under way at a time. */
	FUNC	aac_k_eld
	ENTER	SINGLES
	mov	r7,r1
	mov	r6,r12
	mov	r4,r8
	mov	r5,r0
	mov.l	@r0+,r4
	mov.l	@r0+,r5
	mov.l	@r0+,r6
	mov.l	@r0+,r7
	add	#4,r7
	shlr2	r1
	add	#1,r1
	mov	#-16,r0
	.align 2
1:
	fmov	@r4+,fr3
	add	#-4,r7
	fmov	fr5,@(r0,r8)
	add	#4,r0
	fmov	@r12+,fr5
	dt	r1
	fmov	@r7,fr4
	fmac	fr0,fr2,fr1
	fmov	fr7,@(r0,r8)
	add	#4,r0
	fmul	fr3,fr5
	fmov	fr8,@(r0,r8)
	fmov	@r12+,fr0
	add	#4,r0
	fmov	@r5+,fr2
	add	#-4,r7
	fmov	fr1,@(r0,r8)
	add	#4,r0
	fmov	@r7,fr3
	add	#-4,r7
	fmac	fr0,fr2,fr5
	fmov	@r6,fr1
	fmov	@r12+,fr0
	add	#-4,r6
	fmac	fr0,fr1,fr5
	fmov	@r4+,fr2
	fmov	@r12+,fr0
	fmov	@r12+,fr7
	fmul	fr2,fr7
	fmac	fr0,fr4,fr5
	fmov	@r5+,fr1
	fmov	@r12+,fr0
	fmac	fr0,fr1,fr7
	fmov	@r12+,fr0
	fmov	@r6,fr2
	add	#-4,r6
	fmov	@r6,fr6
	add	#-4,r6
	fmov	@r6,fr4
	add	#-4,r6
	fmac	fr0,fr2,fr7
	fmov	@r4+,fr1
	fmov	@r12+,fr0
	fmov	@r12+,fr8
	fmul	fr1,fr8
	fmac	fr0,fr3,fr7
	fmov	@r5+,fr1
	fmov	@r12+,fr0
	fmac	fr0,fr1,fr8
	fmov	@r12+,fr0
	fmac	fr0,fr6,fr8
	fmov	@r4+,fr2
	fmov	@r12+,fr0
	fmov	@r12+,fr1
	fmov	@r7,fr3
	add	#-4,r7
	fmul	fr2,fr1
	fmac	fr0,fr3,fr8
	fmov	@r5+,fr2
	fmov	@r12+,fr0
	fmac	fr0,fr2,fr1
	fmov	@r12+,fr0
	fmac	fr0,fr4,fr1
	fmov	@r7,fr2
	bf.s	1b
	fmov	@r12+,fr0
	LEAVE	SINGLES

/* void aac_mid_side(float *l, float *r, int n)
 * l r4, r r5; stores behind them with r0. 22 instructions, 15 cycles for 4 elements. */
	FUNC	aac_mid_side
	ENTER	PAIRS
	mov	r6,r1
	shlr2	r1
	mov	#-16,r0
	.align 2
1:
	fmov	@r4+,dr2
	dt	r1
	fmov	@r5+,dr4
	fmov	@r4+,dr6
	fmov	dr2,dr8
	fmov	@r5+,dr10
	fadd	fr4,fr8
	fadd	fr5,fr9
	fmov	dr6,dr12
	fsub	fr4,fr2
	fsub	fr5,fr3
	fadd	fr10,fr12
	fmov	dr8,@(r0,r4)
	fadd	fr11,fr13
	fsub	fr10,fr6
	fmov	dr2,@(r0,r5)
	fsub	fr11,fr7
	add	#8,r0
	fmov	dr12,@(r0,r4)
	fmov	dr6,@(r0,r5)
	bf.s	1b
	add	#-8,r0
	LEAVE	PAIRS

/* void aac_pcm16(int16_t *out, const float *left, const float *right, int n)
 * x + 1.5 * 2^23 has the rounded integer in its low bits. Less 0x4B3F8000 it is the sample + 32768, and below 65536 for
 * every sample that needs no limiting: r0 collects eight of them, and a pass with another one is done again by LIMITED.
 * r4 out, r5 left, r6 right, r7 passes, fr4 the 1.5 * 2^23, r3 0x4B3F8000, r2 0x80008000. */
	.macro	LIMITED from           /* one sample of @\from+ to @r4+ */
	fmov.s	@\from+,fr0
	fmov	fr0,fr1
	fadd	fr4,fr1
	flds	fr1,fpul
	sts	fpul,r1
	sub	r3,r1
	extu.w	r1,r8
	cmp/eq	r1,r8
	bt.s	7f
	add	r10,r1                 /* - 32768 */
	mov	r9,r1                  /* 32767 */
	fcmp/gt	fr5,fr0
	bt	7f
	fcmp/gt	fr0,fr5
	bt.s	7f
	mov	r10,r1                 /* -32768 */
	mov	#0,r1                  /* not a number */
7:	mov.w	r1,@r4
	add	#2,r4
	.endm

	FUNC	aac_pcm16
	ENTER	SINGLES
	mov.l	.Lbias,r0
	lds	r0,fpul
	fsts	fpul,fr4
	fldi0	fr5
	mov.l	.Llowest,r3
	mov.l	.Lsigns,r2
	shlr2	r7
	tst	r6,r6
	bt.s	.Lmono
	mov	#0,r0
	.align	2
1:
	fmov.s	@r5+,fr2
	fmov.s	@r6+,fr3
	fmov.s	@r5+,fr6
	fadd	fr4,fr2
	fmov.s	@r5+,fr7
	fadd	fr4,fr3
	fmov.s	@r6+,fr8
	fadd	fr4,fr6
	fmov.s	@r6+,fr9
	flds	fr2,fpul
	fadd	fr4,fr7
	fadd	fr4,fr8
	sts	fpul,r1
	fadd	fr4,fr9
	flds	fr3,fpul
	sts	fpul,r8
	sub	r3,r1
	flds	fr6,fpul
	or	r1,r0
	sts	fpul,r9
	sub	r3,r8
	flds	fr8,fpul
	or	r8,r0
	sts	fpul,r10
	sub	r3,r9
	flds	fr7,fpul
	sub	r3,r10
	fmov.s	@r5+,fr8
	or	r9,r0
	fmov.s	@r6+,fr2
	or	r10,r0
	sts	fpul,r11
	shll16	r8
	sub	r3,r11
	fadd	fr4,fr8
	or	r11,r0
	fadd	fr4,fr2
	flds	fr9,fpul
	shll16	r10
	sts	fpul,r12
	add	r1,r8
	flds	fr8,fpul
	sub	r3,r12
	sts	fpul,r13
	or	r12,r0
	flds	fr2,fpul
	sub	r3,r13
	sts	fpul,r14
	or	r13,r0
	sub	r3,r14
	shll16	r12
	or	r14,r0
	shll16	r14
	add	r13,r14
	xor	r2,r8
	add	r9,r10
	mov.l	r8,@(0,r4)
	xor	r2,r10
	mov.l	r10,@(4,r4)
	add	r11,r12
	xor	r2,r12
	mov.l	r12,@(8,r4)
	xor	r2,r14
	mov.l	r14,@(12,r4)
	shlr16	r0
	tst	r0,r0
	bf	3f
2:	add	#16,r4
	dt	r7
	bf.s	1b
	mov	#0,r0
	bra	.Lpcm_end
	nop
3:	add	#-16,r5
	add	#-16,r6
	mov.w	.Lmost,r9
	mov	r9,r10
	not	r10,r10
	mov	#4,r11
4:	LIMITED	r5
	LIMITED	r6
	dt	r11
	bf	4b
	bra	2b
	add	#-16,r4

	.align	2
.Lmono:
	shlr	r7
1:
	fmov.s	@r5+,fr2
	fmov.s	@r5+,fr3
	fmov.s	@r5+,fr6
	fadd	fr4,fr2
	fmov.s	@r5+,fr7
	fadd	fr4,fr3
	fmov.s	@r5+,fr8
	fadd	fr4,fr6
	fmov.s	@r5+,fr9
	fadd	fr4,fr7
	flds	fr2,fpul
	sts	fpul,r1
	fadd	fr4,fr8
	flds	fr3,fpul
	fadd	fr4,fr9
	sts	fpul,r8
	sub	r3,r1
	flds	fr6,fpul
	sub	r3,r8
	sts	fpul,r9
	or	r1,r0
	flds	fr7,fpul
	sub	r3,r9
	sts	fpul,r10
	or	r8,r0
	flds	fr8,fpul
	or	r9,r0
	sts	fpul,r11
	sub	r3,r10
	flds	fr9,fpul
	sub	r3,r11
	fmov.s	@r5+,fr2
	or	r10,r0
	fmov.s	@r5+,fr3
	or	r11,r0
	sts	fpul,r12
	shll16	r8
	fadd	fr4,fr2
	sub	r3,r12
	fadd	fr4,fr3
	or	r12,r0
	add	r1,r8
	xor	r2,r8
	flds	fr2,fpul
	sts	fpul,r13
	shll16	r12
	flds	fr3,fpul
	sub	r3,r13
	or	r13,r0
	sts	fpul,r14
	sub	r3,r14
	mov.l	r8,@(0,r4)
	or	r14,r0
	shll16	r10
	add	r9,r10
	xor	r2,r10
	mov.l	r10,@(4,r4)
	shll16	r14
	add	r13,r14
	xor	r2,r14
	mov.l	r14,@(12,r4)
	add	r11,r12
	xor	r2,r12
	mov.l	r12,@(8,r4)
	shlr16	r0
	tst	r0,r0
	bf	3f
2:	add	#16,r4
	dt	r7
	bf.s	1b
	mov	#0,r0
.Lpcm_end:
	LEAVE	SINGLES
3:	add	#-32,r5
	mov.w	.Lmost,r9
	mov	r9,r10
	not	r10,r10
	mov	#8,r11
4:	LIMITED	r5
	dt	r11
	bf	4b
	bra	2b
	add	#-16,r4
.Lmost:
	.word	32767
	.align	2
.Lbias:
	.float	12582912.0
.Llowest:
	.long	0x4b3f8000
.Lsigns:
	.long	0x80008000
