/*
 * The loops of aac_spectrum.c for the SH4 (SH7785, little endian). What they compute: the C at the end of aac_spectrum.c.
 * Leaf code, position independent, no relocations. The bits' struct aac_bits: 0 window, 4 valid, 8 next, 12 end.
 */
	.text

	.macro	FUNC name
	.align	5
	.global	\name
	.type	\name,@function
\name:
	.endm

/* Registers of both Huffman loops: r2 window, r3 valid bits, r8 next, r9 end, r5 book, r6 values, r7 out, r1 codewords
 * left, r10 = 16, r11 = -28, r12 the entry, r13 and r14 for the moment. */
	.macro	BITS_ENTER
	mov.l	@r15,r1
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	mov.l	r12,@-r15
	mov.l	r13,@-r15
	mov.l	r14,@-r15
	mov.l	@r4,r2
	mov.l	@(4,r4),r3
	mov.l	@(8,r4),r8
	mov.l	@(12,r4),r9
	mov	#16,r10
	bra	4f
	mov	#-28,r11
	.endm

	.macro	BITS_LEAVE
	mov.l	r2,@r4
	mov.l	r3,@(4,r4)
	mov.l	r8,@(8,r4)
	mov	r1,r0
	mov.l	@r15+,r14
	mov.l	@r15+,r13
	mov.l	@r15+,r12
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
	.endm

/* 1: the entry for the next 8 bits into r0, the body from 2: on. */
	.macro	LOOK_UP
	.align	2
1:	mov	r2,r0
	shlr16	r0
	shlr8	r0
	shll	r0
	mov.w	@(r0,r5),r0
	cmp/pz	r0
	bf	6f
2:	mov	r0,r12
	and	#31,r0
	mov	r0,r13
	.endm

/* After the body: 4: 16 more bits at a time until there are over 16 (zeros after the end); 6: longer codes; 9: the end. */
	.macro	BITS_MORE
	dt	r1
	bt.s	9f
4:	cmp/gt	r10,r3
	bt	1b
	cmp/hs	r9,r8
	bt.s	5f
	mov	#0,r0
	mov.w	@r8,r0
	swap.b	r0,r0
	extu.w	r0,r0
5:	mov	r10,r13
	sub	r3,r13
	shld	r13,r0
	or	r0,r2
	add	#2,r8
	bra	4b
	add	#16,r3

6:	mov	r0,r12
	mov	#-12,r13
	shld	r13,r0
	and	#7,r0
	tst	r0,r0
	bt.s	9f
	mov	r0,r13
	mov	r2,r14
	shll8	r14
	add	#-32,r13
	shld	r13,r14
	mov.w	7f,r0
	and	r12,r0
	add	r14,r0
	shll	r0
	mov.w	@(r0,r5),r0
	cmp/pz	r0
	bt	2b
9:
	.endm

/* int aac_k_pairs(struct aac_bits *b, const uint16_t *book, const uint32_t *values, int16_t *out, int n)
 * 27 instructions a codeword of up to 8 bits, 14 more for every 16 bits. */
	FUNC	aac_k_pairs
	BITS_ENTER
	LOOK_UP
	sub	r13,r12                /* index * 32 */
	mov	r2,r0
	add	#-2,r13
	shld	r13,r0
	shlr	r12
	shld	r11,r0
	add	#2,r13
	and	#12,r0                 /* the last two bits * 4 */
	shld	r13,r2
	add	r12,r0
	mov.l	@(r0,r6),r0
	sub	r13,r3
	mov.l	r0,@r7
	add	#4,r7
	BITS_MORE
	BITS_LEAVE
7:	.word	0x0fff

/* int aac_k_quads(struct aac_bits *b, const uint16_t *book, const uint32_t *values, int16_t *out, int n) */
	FUNC	aac_k_quads
	BITS_ENTER
	LOOK_UP
	mov	r12,r0
	shlr	r0
	and	#0xf0,r0               /* first index * 16 */
	mov	r0,r14
	mov	r2,r0
	add	#-2,r13
	shld	r13,r0
	shld	r11,r0
	and	#12,r0
	add	r14,r0
	mov.l	@(r0,r6),r14
	add	#2,r13
	shld	r13,r2
	sub	r13,r3
	mov	r12,r0
	mov.l	r14,@r7
	shlr2	r0
	shlr2	r0
	shlr	r0
	and	#0xf0,r0               /* second index * 16 */
	mov	r0,r14
	mov	#-13,r13
	shld	r13,r12                /* its sign bits */
	mov	r12,r13
	mov	r2,r0
	add	#-2,r13
	shld	r13,r0
	shld	r11,r0
	and	#12,r0
	add	r14,r0
	mov.l	@(r0,r6),r14
	shld	r12,r2
	sub	r12,r3
	mov.l	r14,@(4,r7)
	add	#8,r7
	BITS_MORE
	BITS_LEAVE
7:	.word	0x0fff

/* Single precision for the next instructions; the caller's FPSCR stays in r3. */
	.macro	SINGLES_ENTER
	sts	fpscr,r3
	mov	#4,r0                  /* DN */
	shll16	r0
	lds	r0,fpscr
	.endm

/* void aac_k_dequantise_small(float *spec, const int16_t *q, const float *table, const float *scale, int n)
 * From the end; 23 instructions for four. */
	FUNC	aac_k_dequantise_small
	mov.l	@r15,r1
	SINGLES_ENTER
	fmov.s	@r7,fr4
	mov	r1,r0
	shll	r0
	add	r0,r5
	add	r0,r4
	add	r0,r4
	shlr2	r1
	.align	2
1:	add	#-8,r5
	mov.w	@(6,r5),r0
	shll2	r0
	fmov.s	@(r0,r6),fr0
	mov.w	@(4,r5),r0
	shll2	r0
	fmul	fr4,fr0
	fmov.s	@(r0,r6),fr1
	mov.w	@(2,r5),r0
	shll2	r0
	fmul	fr4,fr1
	fmov.s	@(r0,r6),fr2
	mov.w	@r5,r0
	shll2	r0
	fmul	fr4,fr2
	fmov.s	@(r0,r6),fr3
	dt	r1
	fmov.s	fr0,@-r4
	fmul	fr4,fr3
	fmov.s	fr1,@-r4
	fmov.s	fr2,@-r4
	bf.s	1b
	fmov.s	fr3,@-r4
	rts
	lds	r3,fpscr

/* int aac_k_dequantise(float *spec, const int16_t *q, const float *magnitudes, const float *scale, int n) */
	FUNC	aac_k_dequantise
	mov.l	@r15,r1
	SINGLES_ENTER
	fmov.s	@r7,fr4
	mov	r1,r0
	shll	r0
	add	r0,r5
	add	r0,r4
	add	r0,r4
	mov.w	.Lmost,r7
	.align	2
1:	add	#-2,r5
	mov.w	@r5,r2
	cmp/pz	r2
	bt.s	2f
	mov	r2,r0
	neg	r0,r0
2:	cmp/gt	r7,r0
	bt	4f
	shll2	r0
	fmov.s	@(r0,r6),fr0
	cmp/pz	r2
	bt.s	3f
	fmul	fr4,fr0
	fneg	fr0
3:	dt	r1
	bf.s	1b
	fmov.s	fr0,@-r4
	mov	#0,r0
	rts
	lds	r3,fpscr
4:	mov	#1,r0
	rts
	lds	r3,fpscr
.Lmost:
	.word	8191
