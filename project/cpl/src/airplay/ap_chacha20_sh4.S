/*
 * ChaCha20 (RFC 8439) block function and keystream XOR for the BMW CIC's SH4
 * (SH7785, little-endian, QNX 6.3.2), hand-scheduled. ABI and contract:
 * ap_chacha_sh4.h. Assembled with ntosh-gcc-3.3.5 -m4 -ml -fPIC; leaf code,
 * PC-relative branches only, no literal pools, no relocations.
 *
 * Register map during the rounds (16 state words, 15 usable GPRs):
 *   r0        rotation temp (also the byte/halfword temp of the XOR paths)
 *   r1   (A)  working slot for a0, a1, a2 (kept in the stack frame)
 *   r2   (C)  working slot for c8..c11 (kept in the stack frame)
 *   r3        a3
 *   r4..r7    b4..b7
 *   r8..r11   d12..d15
 *   r12 = 12, r13 = -20, r14 = -24: shld counts
 *
 * Rotations: <<<16 swap.w (1 insn); <<<12 mov + shld 12 + shld -20 + or (4);
 * <<<8 mov + shll8 + shld -24 + or (4); <<<7 = <<<8 then rotr (5).
 * A quarter round is 22 instructions, 19 of them EX group; the stack slot
 * stores and loads of A and C sit between EX instructions so they can issue
 * in parallel with them.
 *
 * QR order: column QR3, QR0, QR1, QR2, then diagonal QR0, QR2, QR3, QR1.
 * With that order c10 stays in C from the column round into the diagonal
 * round and c11 stays in C from one double round into the next, and A is
 * free during both QRs that use a3 (the counter load goes there).
 */

/* Stack frame (48 bytes below the 7 saved registers). */
#define SA0	0	/* a0 */
#define SA1	4	/* a1 */
#define SA2	8	/* a2 */
#define SC8	12	/* c8 */
#define SC9	16	/* c9 */
#define SC10	20	/* c10 */
#define SC11	24	/* c11 */
#define CNT	28	/* double-round loop counter */
#define OUT	32	/* out pointer */
#define IN	36	/* in pointer */
#define ST	40	/* state pointer (xor_blocks only) */
#define NB	44	/* blocks left (xor_blocks only) */
#define FRAME	48

	.text

/*
 * One quarter round on a, b, c, d (registers). Optional stack traffic of the
 * working slots, NONE to leave out:
 *   sa: store A (r1, = a) to @(sa,r15) after the last use of a
 *   la: load r1 from @(la,r15) (next a, or the loop counter)
 *   sc: store C (r2, = c) to @(sc,r15) after the last use of c
 *   lc: load r2 from @(lc,r15) (next c)
 */
	.macro	QR a, b, c, d, sa, la, sc, lc
	add	\b,\a		/* a += b */
	xor	\a,\d		/* d ^= a */
	swap.w	\d,\d		/* d <<<= 16 */
	add	\d,\c		/* c += d */
	xor	\c,\b		/* b ^= c */
	mov	\b,r0
	shld	r12,\b
	shld	r13,r0
	or	r0,\b		/* b <<<= 12 */
	add	\b,\a		/* a += b */
	xor	\a,\d		/* d ^= a (last use of a) */
	mov	\d,r0
	shll8	\d
	.ifnc	\sa,NONE
	mov.l	r1,@(\sa,r15)
	.endif
	shld	r14,r0
	.ifnc	\la,NONE
	mov.l	@(\la,r15),r1
	.endif
	or	r0,\d		/* d <<<= 8 */
	add	\d,\c		/* c += d */
	xor	\c,\b		/* b ^= c (last use of c) */
	mov	\b,r0
	shll8	\b
	.ifnc	\sc,NONE
	mov.l	r2,@(\sc,r15)
	.endif
	shld	r14,r0
	.ifnc	\lc,NONE
	mov.l	@(\lc,r15),r2
	.endif
	or	r0,\b		/* b <<<= 8 */
	rotr	\b		/* b <<<= 7 in all */
	.endm

/*
 * One double round. In: r1 free (a0 is loaded in the first QR), r2 = c11.
 * Out: a0, a1, a2, c8, c9, c10 in their slots, r2 = c11, r1 = what cnt
 * names (the loop counter) or stale.
 */
	.macro	DR cnt
	/* column round */
	QR	r3, r7, r2, r11, NONE, SA0,  SC11, SC8	/* QR3: 3 7 11 15 */
	QR	r1, r4, r2, r8,  SA0,  SA1,  SC8,  SC9	/* QR0: 0 4 8 12 */
	QR	r1, r5, r2, r9,  SA1,  SA2,  SC9,  SC10	/* QR1: 1 5 9 13 */
	QR	r1, r6, r2, r10, SA2,  SA0,  NONE, NONE	/* QR2: 2 6 10 14 */
	/* diagonal round */
	QR	r1, r5, r2, r11, SA0,  SA2,  SC10, SC8	/* 0 5 10 15 */
	QR	r1, r7, r2, r9,  SA2,  NONE, SC8,  SC9	/* 2 7 8 13 */
	QR	r3, r4, r2, r10, NONE, SA1,  SC9,  SC11	/* 3 4 9 14 */
	QR	r1, r6, r2, r8,  SA1,  \cnt, NONE, NONE	/* 1 6 11 12 */
	.endm

/* Save r8..r14 and open the frame. */
	.macro	PROLOGUE
	mov.l	r8,@-r15
	mov.l	r9,@-r15
	mov.l	r10,@-r15
	mov.l	r11,@-r15
	mov.l	r12,@-r15
	mov.l	r13,@-r15
	mov.l	r14,@-r15
	add	#-FRAME,r15
	.endm

/* Close the frame, restore r8..r14, return. */
	.macro	EPILOGUE
	add	#FRAME,r15
	mov.l	@r15+,r14
	mov.l	@r15+,r13
	mov.l	@r15+,r12
	mov.l	@r15+,r11
	mov.l	@r15+,r10
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8	/* delay slot */
	.endm

/*
 * Load a 16-word state from \p (not r1..r11) into the round registers and the
 * stack slots. \p itself is overwritten last when it is one of them.
 */
	.macro	LOADSTATE p
	mov.l	@(0,\p),r0
	mov.l	@(4,\p),r1
	mov.l	r0,@(SA0,r15)
	mov.l	@(8,\p),r0
	mov.l	r1,@(SA1,r15)
	mov.l	@(32,\p),r1
	mov.l	r0,@(SA2,r15)
	mov.l	@(36,\p),r0
	mov.l	r1,@(SC8,r15)
	mov.l	@(40,\p),r1
	mov.l	r0,@(SC9,r15)
	mov.l	r1,@(SC10,r15)
	mov.l	@(44,\p),r2
	mov.l	@(12,\p),r3
	mov.l	@(48,\p),r8
	mov.l	@(52,\p),r9
	mov.l	@(56,\p),r10
	mov.l	@(60,\p),r11
	mov.l	@(16,\p),r4
	mov.l	@(24,\p),r6
	mov.l	@(28,\p),r7
	mov.l	@(20,\p),r5
	.endm

	.macro	CONSTS
	mov	#12,r12
	mov	#-20,r13
	mov	#-24,r14
	.endm

/* ------------------------------------------------------------------------- */
/* void ap_chacha20_block_sh4(uint32_t out[16], const uint32_t in[16])        */
/* ------------------------------------------------------------------------- */

	.align	2
	.global	ap_chacha20_block_sh4
	.type	ap_chacha20_block_sh4, @function
ap_chacha20_block_sh4:
	PROLOGUE
	mov.l	r4,@(OUT,r15)
	mov.l	r5,@(IN,r15)
	LOADSTATE r5			/* in[5] -> r5 last */
	CONSTS
	mov	#10,r0
	mov.l	r0,@(CNT,r15)
.Lbk_dr:
	DR	CNT			/* r1 = counter */
	dt	r1
	bt	.Lbk_done
	bra	.Lbk_dr
	mov.l	r1,@(CNT,r15)		/* delay slot */
.Lbk_done:
	/* out[i] = x[i] + in[i]; in[i] is read just before out[i] is written,
	 * so out == in works. */
	mov.l	@(IN,r15),r12
	mov.l	@(OUT,r15),r14
	mov.l	@(SA0,r15),r0
	mov.l	@(0,r12),r1
	mov.l	@(SA1,r15),r13
	add	r1,r0
	mov.l	@(4,r12),r1
	mov.l	r0,@(0,r14)
	add	r1,r13
	mov.l	@(SA2,r15),r0
	mov.l	@(8,r12),r1
	mov.l	r13,@(4,r14)
	add	r1,r0
	mov.l	@(12,r12),r1
	mov.l	r0,@(8,r14)
	add	r1,r3
	mov.l	@(16,r12),r1
	mov.l	r3,@(12,r14)
	add	r1,r4
	mov.l	@(20,r12),r1
	mov.l	r4,@(16,r14)
	add	r1,r5
	mov.l	@(24,r12),r1
	mov.l	r5,@(20,r14)
	add	r1,r6
	mov.l	@(28,r12),r1
	mov.l	r6,@(24,r14)
	add	r1,r7
	mov.l	@(SC8,r15),r0
	mov.l	r7,@(28,r14)
	mov.l	@(32,r12),r1
	mov.l	@(SC9,r15),r13
	add	r1,r0
	mov.l	@(36,r12),r1
	mov.l	r0,@(32,r14)
	add	r1,r13
	mov.l	@(SC10,r15),r0
	mov.l	@(40,r12),r1
	mov.l	r13,@(36,r14)
	add	r1,r0
	mov.l	@(44,r12),r1
	mov.l	r0,@(40,r14)
	add	r1,r2
	mov.l	@(48,r12),r1
	mov.l	r2,@(44,r14)
	add	r1,r8
	mov.l	@(52,r12),r1
	mov.l	r8,@(48,r14)
	add	r1,r9
	mov.l	@(56,r12),r1
	mov.l	r9,@(52,r14)
	add	r1,r10
	mov.l	@(60,r12),r1
	mov.l	r10,@(56,r14)
	add	r1,r11
	mov.l	r11,@(60,r14)
	EPILOGUE
	.size	ap_chacha20_block_sh4, .-ap_chacha20_block_sh4

/* ------------------------------------------------------------------------- */
/* void ap_chacha20_xor_blocks_sh4(uint8_t *out, const uint8_t *in,          */
/*                                 uint32_t state[16], size_t nblocks)       */
/* ------------------------------------------------------------------------- */

/*
 * The XOR step of one word, fused with the next block's setup: x += state[i],
 * out[i] = in[i] ^ x, then x (register or stack slot) = state[i] again for the
 * next block. r12 = state, r13 = in, r14 = out; r0, r1 temps.
 * Every byte of in[i] is read before the same bytes of out[i] are written,
 * and no word reads another word's bytes, so out == in works.
 */

/* 4-byte aligned in and out. */
	.macro	WREG x, off
	mov.l	@(\off,r12),r1
	mov.l	@(\off,r13),r0
	add	r1,\x
	xor	r0,\x
	mov.l	\x,@(\off,r14)
	mov	r1,\x
	.endm

	.macro	WSTK slot, off
	mov.l	@(\off,r12),r1
	mov.l	@(\slot,r15),r0
	mov.l	r1,@(\slot,r15)
	add	r1,r0
	mov.l	@(\off,r13),r1
	xor	r1,r0
	mov.l	r0,@(\off,r14)
	.endm

/* 2-byte aligned in and out: two mov.w each, k = byte offset in a 32-byte
 * window of in/out (mov.w @(disp) reaches 0..30). */
	.macro	HXOR x, k
	mov.w	@(\k,r13),r0
	xor	\x,r0
	mov.w	r0,@(\k,r14)
	shlr16	\x
	mov.w	@(\k+2,r13),r0
	xor	\x,r0
	mov.w	r0,@(\k+2,r14)
	.endm

	.macro	HREG x, off, k
	mov.l	@(\off,r12),r1
	add	r1,\x
	HXOR	\x, \k
	mov	r1,\x
	.endm

	.macro	HSTK slot, off, k
	mov.l	@(\off,r12),r0
	mov.l	@(\slot,r15),r1
	mov.l	r0,@(\slot,r15)
	add	r0,r1
	HXOR	r1, \k
	.endm

/* Any alignment: four mov.b each, k = byte offset in a 16-byte window
 * (mov.b @(disp) reaches 0..15). mov.b loads sign-extend into r0, but only
 * the low byte of r0 is stored, so no extu.b is needed. */
	.macro	BXOR x, k
	mov.b	@(\k,r13),r0
	xor	\x,r0
	mov.b	r0,@(\k,r14)
	shlr8	\x
	mov.b	@(\k+1,r13),r0
	xor	\x,r0
	mov.b	r0,@(\k+1,r14)
	shlr8	\x
	mov.b	@(\k+2,r13),r0
	xor	\x,r0
	mov.b	r0,@(\k+2,r14)
	shlr8	\x
	mov.b	@(\k+3,r13),r0
	xor	\x,r0
	mov.b	r0,@(\k+3,r14)
	.endm

	.macro	BREG x, off, k
	mov.l	@(\off,r12),r1
	add	r1,\x
	BXOR	\x, \k
	mov	r1,\x
	.endm

	.macro	BSTK slot, off, k
	mov.l	@(\off,r12),r0
	mov.l	@(\slot,r15),r1
	mov.l	r0,@(\slot,r15)
	add	r0,r1
	BXOR	r1, \k
	.endm

	.align	2
	.global	ap_chacha20_xor_blocks_sh4
	.type	ap_chacha20_xor_blocks_sh4, @function
ap_chacha20_xor_blocks_sh4:
	tst	r7,r7
	bf	.Lxb_go
	rts				/* nblocks == 0: touch nothing */
	nop
.Lxb_go:
	PROLOGUE
	mov.l	r4,@(OUT,r15)
	mov.l	r5,@(IN,r15)
	mov.l	r6,@(ST,r15)
	mov.l	r7,@(NB,r15)
	mov	r6,r12
	LOADSTATE r12
	CONSTS
.Lxb_block:
	mov	#5,r0
	mov.l	r0,@(CNT,r15)
.Lxb_dr:				/* 5 x 2 double rounds */
	DR	NONE
	DR	CNT			/* r1 = counter */
	dt	r1
	bt	.Lxb_rounds_done
	bra	.Lxb_dr
	mov.l	r1,@(CNT,r15)		/* delay slot */
.Lxb_rounds_done:
	mov.l	@(IN,r15),r13
	mov.l	@(OUT,r15),r14
	mov	r13,r0
	or	r14,r0
	tst	#3,r0
	bt/s	.Lxb_w
	mov.l	@(ST,r15),r12		/* delay slot */
	tst	#1,r0
	bt	.Lxb_h_far
	bra	.Lxb_b
	nop
.Lxb_h_far:
	bra	.Lxb_h
	nop

.Lxb_w:					/* in and out 4-byte aligned */
	WSTK	SA0, 0
	WSTK	SA1, 4
	WSTK	SA2, 8
	WREG	r3, 12
	WREG	r4, 16
	WREG	r5, 20
	WREG	r6, 24
	WREG	r7, 28
	WSTK	SC8, 32
	WSTK	SC9, 36
	WSTK	SC10, 40
	WREG	r2, 44
	mov.l	@(48,r12),r1		/* word 12, then state[12] += 1 */
	mov.l	@(48,r13),r0
	add	r1,r8
	xor	r0,r8
	mov.l	r8,@(48,r14)
	add	#1,r1
	mov.l	r1,@(48,r12)
	mov	r1,r8
	WREG	r9, 52
	WREG	r10, 56
	WREG	r11, 60
	add	#64,r13
	add	#64,r14
.Lxb_tail:				/* r13, r14 advanced by 64 */
	mov.l	r13,@(IN,r15)
	mov.l	r14,@(OUT,r15)
	mov.l	@(NB,r15),r0
	mov	#12,r12
	mov	#-20,r13
	dt	r0
	bt/s	.Lxb_end
	mov.l	r0,@(NB,r15)		/* delay slot */
	bra	.Lxb_block
	mov	#-24,r14		/* delay slot */
.Lxb_end:				/* r14 restored by the epilogue */
	EPILOGUE

.Lxb_h:					/* in and out 2-byte aligned */
	HSTK	SA0, 0, 0
	HSTK	SA1, 4, 4
	HSTK	SA2, 8, 8
	HREG	r3, 12, 12
	HREG	r4, 16, 16
	HREG	r5, 20, 20
	HREG	r6, 24, 24
	HREG	r7, 28, 28
	add	#32,r13
	add	#32,r14
	HSTK	SC8, 32, 0
	HSTK	SC9, 36, 4
	HSTK	SC10, 40, 8
	HREG	r2, 44, 12
	mov.l	@(48,r12),r1		/* word 12, then state[12] += 1 */
	add	r1,r8
	HXOR	r8, 16
	add	#1,r1
	mov.l	r1,@(48,r12)
	mov	r1,r8
	HREG	r9, 52, 20
	HREG	r10, 56, 24
	HREG	r11, 60, 28
	add	#32,r13
	bra	.Lxb_tail
	add	#32,r14			/* delay slot */

.Lxb_b:					/* any alignment */
	BSTK	SA0, 0, 0
	BSTK	SA1, 4, 4
	BSTK	SA2, 8, 8
	BREG	r3, 12, 12
	add	#16,r13
	add	#16,r14
	BREG	r4, 16, 0
	BREG	r5, 20, 4
	BREG	r6, 24, 8
	BREG	r7, 28, 12
	add	#16,r13
	add	#16,r14
	BSTK	SC8, 32, 0
	BSTK	SC9, 36, 4
	BSTK	SC10, 40, 8
	BREG	r2, 44, 12
	add	#16,r13
	add	#16,r14
	mov.l	@(48,r12),r1		/* word 12, then state[12] += 1 */
	add	r1,r8
	BXOR	r8, 0
	add	#1,r1
	mov.l	r1,@(48,r12)
	mov	r1,r8
	BREG	r9, 52, 4
	BREG	r10, 56, 8
	BREG	r11, 60, 12
	add	#16,r13
	bra	.Lxb_tail
	add	#16,r14			/* delay slot */
	.size	ap_chacha20_xor_blocks_sh4, .-ap_chacha20_xor_blocks_sh4
