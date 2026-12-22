/*
 * Poly1305 block function for the BMW CIC's SH7785 (SH-4 ISA, -m4 -ml, PIC).
 *
 * void ap_poly1305_blocks_sh4(struct ap_poly1305_state *st, const uint8_t *in,
 *                             size_t nblocks, uint32_t hibit);
 *
 * Contract and struct layout: ap_chacha_sh4.h (AP_POLY_OFF_*).
 *
 * Radix 2^32, five limbs h0..h4 (h4 <= 4 between blocks). Per block:
 *   h += m + hibit * 2^128          carry propagated, so h4 <= 6
 *   d0 = h0*r0 + h1*s3 + h2*s2 + h3*s1
 *   d1 = h0*r1 + h1*r0 + h2*s3 + h3*s2 + h4*s1 + (d0 >> 32)
 *   d2 = h0*r2 + h1*r1 + h2*r0 + h3*s3 + h4*s2 + (d1 >> 32)
 *   d3 = h0*r3 + h1*r2 + h2*r1 + h3*r0 + h4*s3 + (d2 >> 32)
 *   a4 = h4*r0 + (d3 >> 32)         < 0xa0000000
 *   h  = (d0..d3 low words, a4 & 3) + 5 * (a4 >> 2)   so h4 <= 4 again
 * h4*s_k (< 0x78000000) plus the carried-in high word (< 0x4c000000) fit in
 * 32 bits, so each d_k for k >= 1 starts from one 32-bit carry-in word.
 *
 * Carry flag discipline: every 64-bit accumulation adds the low word with
 * addc (T = carry out) and the high word with addc on the next step, which
 * absorbs that carry and, because no d_k overflows 64 bits, leaves T = 0.
 * The carry out of the last low-word addc of d1..d3 is absorbed by the addc
 * that forms the next carry-in. So T is 0 at the top of every block and no
 * clrt is needed inside the loop.
 *
 * Registers in the loop:
 *   r4 st      r5 in      r6 blocks left   r7 hibit
 *   r8..r12 h0..h4       r13 r0 (key limb, kept)
 *   r14 the other key limbs and s1..s3, loaded from st as needed
 *   r0/r1 the 64-bit accumulator (low/high swap roles from d_k to d_k+1)
 *   r2/r3 macl/mach of the previous product, added while the next multiplies
 * The new h0..h2 are parked in st->h[0..2] until d3 has used the old h0..h2.
 *
 * Unaligned in: each block reads the five aligned words that cover its 16
 * bytes (each holds at least one byte of the block, so no read can cross into
 * an unmapped page) and joins neighbours with shld; the shift counts live in
 * the stack frame.
 */

	.text

/* Multiply h by r and partially reduce. Entry: r8..r12 = h + m (carry
 * propagated), T = 0, r14 = s3, dmulu.l r8,r13 (h0*r0) already issued.
 * Exit: r8..r12 = new h, T = 0; r0..r3, r14 clobbered. */
	.macro	POLY_MULRED
	/* d0 = h0*r0 + h1*s3 + h2*s2 + h3*s1 into r1:r0 */
	sts	macl,r0
	sts	mach,r1
	dmulu.l	r9,r14		! h1*s3
	mov.l	@(40,r4),r14	! s2
	sts	macl,r2
	sts	mach,r3
	dmulu.l	r10,r14		! h2*s2
	mov.l	@(36,r4),r14	! s1
	addc	r2,r0
	addc	r3,r1
	sts	macl,r2
	sts	mach,r3
	dmulu.l	r11,r14		! h3*s1
	addc	r2,r0
	addc	r3,r1
	sts	macl,r2
	sts	mach,r3
	mul.l	r12,r14		! h4*s1
	mov.l	@(24,r4),r14	! r1
	addc	r2,r0
	addc	r3,r1		! r0 = new h0, r1 = d0 >> 32, T = 0
	mov.l	r0,@(0,r4)
	sts	macl,r2
	dmulu.l	r8,r14		! h0*r1
	addc	r2,r1		! carry-in = (d0 >> 32) + h4*s1, T = 0
	mov.l	@(44,r4),r14	! s3

	/* d1 = carry-in + h0*r1 + h1*r0 + h2*s3 + h3*s2; low r1, high r0 */
	sts	macl,r2
	sts	mach,r0
	dmulu.l	r9,r13		! h1*r0
	addc	r2,r1
	sts	macl,r2
	sts	mach,r3
	dmulu.l	r10,r14		! h2*s3
	mov.l	@(40,r4),r14	! s2
	addc	r3,r0
	addc	r2,r1
	sts	macl,r2
	sts	mach,r3
	dmulu.l	r11,r14		! h3*s2
	addc	r3,r0
	addc	r2,r1
	sts	macl,r2
	sts	mach,r3
	mul.l	r12,r14		! h4*s2
	mov.l	@(28,r4),r14	! r2
	addc	r3,r0
	addc	r2,r1		! r1 = new h1, T = carry into r0
	mov.l	r1,@(4,r4)
	sts	macl,r2
	dmulu.l	r8,r14		! h0*r2
	addc	r2,r0		! carry-in = (d1 >> 32) + h4*s2, T = 0
	mov.l	@(24,r4),r14	! r1

	/* d2 = carry-in + h0*r2 + h1*r1 + h2*r0 + h3*s3; low r0, high r1 */
	sts	macl,r2
	sts	mach,r1
	dmulu.l	r9,r14		! h1*r1
	mov.l	@(44,r4),r14	! s3
	addc	r2,r0
	sts	macl,r2
	sts	mach,r3
	dmulu.l	r10,r13		! h2*r0
	addc	r3,r1
	addc	r2,r0
	sts	macl,r2
	sts	mach,r3
	dmulu.l	r11,r14		! h3*s3
	addc	r3,r1
	addc	r2,r0
	sts	macl,r2
	sts	mach,r3
	mul.l	r12,r14		! h4*s3
	mov.l	@(32,r4),r14	! r3
	addc	r3,r1
	addc	r2,r0		! r0 = new h2, T = carry into r1
	mov.l	r0,@(8,r4)
	sts	macl,r2
	dmulu.l	r8,r14		! h0*r3
	addc	r2,r1		! carry-in = (d2 >> 32) + h4*s3, T = 0
	mov.l	@(28,r4),r14	! r2

	/* d3 = carry-in + h0*r3 + h1*r2 + h2*r1 + h3*r0; low r1, high r0 */
	sts	macl,r2
	sts	mach,r0
	dmulu.l	r9,r14		! h1*r2
	mov.l	@(24,r4),r14	! r1
	addc	r2,r1
	mov.l	@(0,r4),r8	! new h0 (old h0 no longer needed)
	sts	macl,r2
	sts	mach,r3
	dmulu.l	r10,r14		! h2*r1
	mov.l	@(4,r4),r9	! new h1
	addc	r3,r0
	addc	r2,r1
	sts	macl,r2
	sts	mach,r3
	dmulu.l	r11,r13		! h3*r0
	mov.l	@(8,r4),r10	! new h2
	addc	r3,r0
	addc	r2,r1
	sts	macl,r2
	sts	mach,r3
	mul.l	r12,r13		! h4*r0
	addc	r3,r0
	addc	r2,r1		! r1 = new h3, T = carry into r0
	mov	r1,r11
	sts	macl,r12
	addc	r0,r12		! a4 = h4*r0 + (d3 >> 32), T = 0

	/* h4 = a4 & 3; h += 5 * (a4 >> 2) */
	mov	r12,r2
	shlr2	r2
	mov	r2,r3
	shll2	r3		! a4 & ~3
	sub	r3,r12		! a4 & 3
	add	r3,r2		! 5 * (a4 >> 2), < 0xc8000000
	mov	#0,r0
	addc	r2,r8
	addc	r0,r9
	addc	r0,r10
	addc	r0,r11
	addc	r0,r12		! h4 <= 4, T = 0
	.endm

	.align	2
	.global	ap_poly1305_blocks_sh4
	.type	ap_poly1305_blocks_sh4,@function
ap_poly1305_blocks_sh4:
	tst	r6,r6
	bf	.Lstart
	rts
	nop
.Lstart:
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	mov.l	r12,@-r15
	mov.l	r13,@-r15
	mov.l	r14,@-r15
	add	#-8,r15		! @(0,r15) right shift count, @(4,r15) left
	mov.l	@(0,r4),r8
	mov.l	@(4,r4),r9
	mov.l	@(8,r4),r10
	mov.l	@(12,r4),r11
	mov.l	@(16,r4),r12
	mov.l	@(20,r4),r13
	mov	r5,r0
	tst	#3,r0
	bf	.Lunaligned
	mov.l	@r5+,r2		! first block word 0
	bra	.Laloop
	clrt

.Lunaligned:
	and	#3,r0
	shll2	r0
	shll	r0		! 8 * (in & 3)
	neg	r0,r1
	mov.l	r1,@(0,r15)	! shld count: right by 8 * (in & 3)
	mov	#32,r2
	sub	r0,r2
	mov.l	r2,@(4,r15)	! shld count: left by 32 - 8 * (in & 3)
	mov	#-4,r0
	and	r0,r5		! aligned word holding the first byte
	mov.l	@r5+,r0		! first aligned word
	clrt

	/* Unaligned loop. Entry: r0 = aligned word holding the first byte of the
	 * block, r5 = the next aligned word, T = 0. */
.Luloop:
	mov.l	@(0,r15),r3
	mov.l	@(4,r15),r14
	mov.l	@r5+,r1
	shld	r3,r0
	mov	r1,r2
	shld	r14,r2
	or	r2,r0		! m0
	addc	r0,r8
	mov.l	@r5+,r0
	shld	r3,r1
	mov	r0,r2
	shld	r14,r2
	or	r2,r1		! m1
	addc	r1,r9
	dmulu.l	r8,r13		! h0*r0
	mov.l	@r5+,r1
	shld	r3,r0
	mov	r1,r2
	shld	r14,r2
	or	r2,r0		! m2
	addc	r0,r10
	mov.l	@r5,r0		! fifth word, also the next block's first
	shld	r3,r1
	shld	r14,r0
	or	r0,r1		! m3
	addc	r1,r11
	addc	r7,r12		! h4 += carry + hibit, T = 0
	mov.l	@(44,r4),r14	! s3
	POLY_MULRED
	dt	r6
	bt	.Luexit
	bra	.Luloop
	mov.l	@r5+,r0		! next block's first aligned word
.Luexit:
	bra	.Lexit
	nop

	/* Aligned loop. Entry: r2 = block word 0, r5 = block + 4, T = 0. */
.Laloop:
	mov.l	@r5+,r3
	mov.l	@r5+,r0
	addc	r2,r8
	mov.l	@r5+,r1
	dmulu.l	r8,r13		! h0*r0
	addc	r3,r9
	mov.l	@(44,r4),r14	! s3
	addc	r0,r10
	addc	r1,r11
	addc	r7,r12		! h4 += carry + hibit, T = 0
	POLY_MULRED
	dt	r6
	bt	.Lexit
	bra	.Laloop
	mov.l	@r5+,r2		! next block word 0

.Lexit:
	mov.l	r8,@(0,r4)
	mov.l	r9,@(4,r4)
	mov.l	r10,@(8,r4)
	mov.l	r11,@(12,r4)
	mov.l	r12,@(16,r4)
	add	#8,r15
	mov.l	@r15+,r14
	mov.l	@r15+,r13
	mov.l	@r15+,r12
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
	.size	ap_poly1305_blocks_sh4,.-ap_poly1305_blocks_sh4
