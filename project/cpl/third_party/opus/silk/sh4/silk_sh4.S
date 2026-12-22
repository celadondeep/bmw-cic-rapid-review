! SILK's filters for the SH-4 (little endian), the same bits as the C code (silk_sh4.h). Leaf functions,
! position-independent, r8-r14 saved, the FPU not touched.
! MACH and MACL are left changed, as the ABI allows; SR.S is cleared where mac.w is used and never set.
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

! void silk_sh4_lpc_synthesis(opus_int32 *sLPC, const opus_int32 *pres, opus_int16 *pxq, const opus_int32 *A_rev,
!                             int order, int len, opus_int32 gain)
	.macro	TAP
	dmuls.l	r0,r1
	mov.l	@r14+,r0
	mov.l	@r3+,r1
	sts	mach,r2
	add	r2,r13
	.endm
	FUNC	silk_sh4_lpc_synthesis
	SAVE
	mov.l	@(28,r15),r8
	mov.l	@(32,r15),r9
	mov	r8,r0
	mov.l	@(36,r15),r10
	shlr	r0
	mov.l	5f,r11			! 1 << 27
	shll2	r8			! 4*order
	mov.l	6f,r12			! (1 << 28) - 1
	mov.l	r0,@-r15		! order/2
1:	mov.l	@r15,r0
	mov	r4,r3
	mov	r7,r14
	sub	r8,r3
	mov	r0,r13
	cmp/eq	#8,r0
	mov.l	@r14+,r0
	bf/s	2f
	mov.l	@r3+,r1
	TAP
	TAP
	TAP
	TAP
	TAP
	TAP
2:	TAP
	TAP
	TAP
	TAP
	TAP
	TAP
	TAP
	TAP
	TAP
	dmuls.l	r0,r1
	mov.l	@r5+,r1
	sts	mach,r2
	add	r2,r13
	mov	r13,r0
	add	r11,r0
	cmp/hi	r12,r0
	bt	7f
3:	shll2	r13
	shll2	r13
	addv	r1,r13
	bt	8f
4:	dmuls.l	r10,r13
	mov.l	r13,@r4
	mov	#-7,r2
	add	#4,r4
	sts	macl,r0
	sts	mach,r1
	xtrct	r1,r0
	shad	r2,r0
	add	#1,r0
	shar	r0
	exts.w	r0,r1
	cmp/eq	r0,r1
	bf	9f
10:	mov.w	r0,@r6
	dt	r9
	bf/s	1b
	add	#2,r6
	add	#4,r15
	RESTORE
7:	cmp/pz	r13			! to -(1 << 27)..(1 << 27) - 1
	mov	r11,r13
	bf/s	3b
	neg	r13,r13
	bra	3b
	not	r13,r13
8:	shll	r1			! both had this sign
	mov	#-1,r13
	bt/s	11f
	shlr	r13
	bra	4b
	nop
11:	bra	4b
	not	r13,r13
9:	cmp/pz	r0
	mov.w	12f,r0
	bt	10b
	bra	10b
	not	r0,r0
12:	.word	32767
	.align	2
5:	.long	1 << 27
6:	.long	(1 << 28) - 1
	ENDFUNC	silk_sh4_lpc_synthesis

! void silk_sh4_lpc_analysis(opus_int16 *out, const opus_int16 *in, const opus_int16 *B_rev, int n, int d)
	FUNC	silk_sh4_lpc_analysis
	mov.l	@r15,r0
	mov.l	r8,@-r15
	clrs
	mov.l	r9,@-r15
	mov	#24,r8
	sub	r0,r8
	add	r8,r8			! the mac.w to skip
	mov	#-11,r9
1:	mov	r5,r1
	mov	r6,r2
	braf	r8
	clrmac
	.rept	24
	mac.w	@r1+,@r2+
	.endr
	mov.w	@r1,r0
	add	#2,r5
	sts	macl,r3
	shll8	r0
	shll2	r0
	shll2	r0
	sub	r3,r0
	shad	r9,r0
	add	#1,r0
	shar	r0
	exts.w	r0,r1
	cmp/eq	r0,r1
	bf	3f
2:	mov.w	r0,@r4
	dt	r7
	bf/s	1b
	add	#2,r4
	mov.l	@r15+,r9
	rts
	mov.l	@r15+,r8
3:	cmp/pz	r0
	mov.w	4f,r0
	bt	2b
	bra	2b
	not	r0,r0
4:	.word	32767
	ENDFUNC	silk_sh4_lpc_analysis
