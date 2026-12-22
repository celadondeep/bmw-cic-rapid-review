; c64avc_intra_c64x.asm: Hand-scheduled DM642 C64x assembly for H.264 intra prediction.
;   - _c64avc_intra_pred_4x4          (public ABI, zero stack frame, all 9 modes in registers)
;   - _c64avc_intra_pred_4x4_strided  (fast 6-arg internal entry reading left from dst-1)
;   - _c64avc_intra_pred_16x16        (zero stack frame, tail-jumps to C plane helper)
;   - _c64avc_intra_pred_chroma       (zero stack frame, tail-jumps to C plane helper)
;   - _c64avc_intra_pred_8x8          (inline avg3_u4 1-2-1 ref filter + all 9 modes)
;
; Target: plain DM642 C64x (-mv6400), COFF ABI, far data/const. 0 B14, 0 SPLOOP.
; All sections ".c64avc_hot:*" link into .c64avc_intra_cold (SDRAM, 32 KB L2 cache).

        .global _c64avc_intra_pred_4x4
        .global _c64avc_intra_pred_4x4_strided
        .global _c64avc_intra_pred_16x16
        .global _c64avc_intra_pred_chroma
        .global _c64avc_intra_pred_8x8
        .global _c64avc_reconstruct_intra_mb
        .global _c64avc_intra_pred_16x16_plane
        .global _c64avc_intra_pred_chroma_plane
        .global _c64avc_iq_idct_4x4_add
        .global _c64avc_iq_idct_8x8_add
        .global _c64avc_idct_dc_4x4
        .global _c64avc_idct_dc_2x2
        .global _c64avc_iq_idct_4x4_chroma_add

; -----------------------------------------------------------------------------
; Bit-exact 4-lane AVG3(a,b,c) = (a + 2*b + c + 2) >> 2 on packed uint8x4:
;   m = AVGU4(a, c); r = AVGU4(m, b); r -= (a ^ c) & (m ^ b) & 0x01010101
; Exhaustively verified over all 16,777,216 (a,b,c) in [0..255]^3.
; Dual-side parallel: 8 pixels in 5 cycles, 0 cross-paths, 0 stalls.
; -----------------------------------------------------------------------------
AVG3_PAIR .macro a1, b1, c1, k1, r1, m1, x1, y1, a2, b2, c2, k2, r2, m2, x2, y2
          AVGU4   .M1    a1, c1, m1
||        XOR     .L1    a1, c1, x1
||        AVGU4   .M2    a2, c2, m2
||        XOR     .L2    a2, c2, x2
          AND     .L1    x1, k1, x1
||        AND     .L2    x2, k2, x2
          AVGU4   .M1    m1, b1, r1
||        XOR     .L1    m1, b1, y1
||        AVGU4   .M2    m2, b2, r2
||        XOR     .L2    m2, b2, y2
          AND     .L1    x1, y1, x1
||        AND     .L2    x2, y2, x2
          SUB     .L1    r1, x1, r1
||        SUB     .L2    r2, x2, r2
          .endm

AVG3_A    .macro a1, b1, c1, k1, r1, m1, x1, y1
          AVGU4   .M1    a1, c1, m1
||        XOR     .L1    a1, c1, x1
          AND     .L1    x1, k1, x1
          AVGU4   .M1    m1, b1, r1
||        XOR     .L1    m1, b1, y1
          AND     .L1    x1, y1, x1
          SUB     .L1    r1, x1, r1
          .endm

; =============================================================================
; void c64avc_intra_pred_4x4(uint8_t *dst [A4], uint32_t stride [B4],
;                            const uint8_t *top [A6], const uint8_t *left [B6],
;                            uint8_t top_left [A8], int mode [B8],
;                            int avail_top [A10], int avail_left [B10],
;                            int avail_tr [A12])
;
; Zero stack frame (reads A10, B10, A12 without modifying them).
; Sets A27=avail_top, B27=avail_left for DC mode.
; =============================================================================
        .sect   ".c64avc_hot:_c64avc_intra_pred_4x4"
        .clink
_c64avc_intra_pred_4x4:
          MV      .L1    A10, A0               ; t0: avail_top != 0?
||        MV      .S1    A6,  A1               ; t0: top != NULL?
||        CMPGTU  .L2    B8, 8, B1             ; t0: mode > 8?
||        MVKL    .S2    _p4_jtab, B2          ; t0: jtab lo
          MV      .L2    B10, B0               ; t1: avail_left != 0?
|| [!A1]  ZERO    .L1    A0                    ; t1: A0 = has_top = (avail_top && top)
|| [ B1]  MVK     .D2    9, B8                 ; t1: clamp invalid mode -> 9
||        MVKH    .S2    _p4_jtab, B2          ; t1: B2 = &_p4_jtab
||        MVKL    .S1    0x80808080, A3        ; t1: 0x80808080 lo
          MV      .L2    B6, B1                ; t2: left != NULL?
||        MV      .L1    A12, A2               ; t2: avail_tr != 0?
||        MVKH    .S1    0x80808080, A3        ; t2: A3 = 0x80808080
||        MV      .D1    A10, A27              ; t2: A27 = avail_top (for DC)
||        MV      .D2    B10, B27              ; t2: B27 = avail_left (for DC)
   [ A0]  LDNW    .D1T1  *A6, A5               ; t3: t03 = top[0..3] (lands t8)
|| [!A0]  ZERO    .L1    A2                    ; t3: A2 = has_tr = (has_top && avail_tr)
|| [!A0]  MV      .S1    A3, A5                ; t3: default t03 = 0x80808080
|| [!B1]  ZERO    .L2    B0                    ; t3: B0 = has_left = (avail_left && left)
   [ A2]  LDNW    .D1T1  *+A6(4), A7           ; t4: t47 = top[4..7] (lands t9)
|| [!A2]  MV      .L1    A3, A7                ; t4: default t47 = 0x80808080
||        EXTU    .S1    A8, 24, 24, A8        ; t4: mask top_left
   [ B0]  LDNW    .D2T2  *B6, B7               ; t5: l03 = left[0..3] (lands t10)
|| [!B0]  MV      .L2X   A3, B7                ; t5: default l03 = 0x80808080
||        MVKL    .S1    0x01010101, A28       ; t5: k1 lo
||        MVKL    .S2    0x01010101, B28       ; t5: k2 lo
          LDW     .D2T2  *+B2[B8], B2          ; t6: jump target (lands t11)
||        MVKH    .S1    0x01010101, A28       ; t6: A28 = 0x01010101
||        MVKH    .S2    0x01010101, B28       ; t6: B28 = 0x01010101
          MV      .L2X   A8, B29               ; t7: tl on B-side (for SHRMB src1!)
          SHRU    .S1    A5, 24, A9            ; t8: t3 = t03 >> 24 (A5 landed!)
|| [!A0]  MVK     .L1    1, A2                 ; t8: !A2 means has_top && !avail_tr
          PACK2   .L1    A9, A9, A9            ; t9: t3 | (t3<<16)
||        MV      .L2X   A5, B26               ; t9: t03 on B-side (for SHRMB src1!)
          PACKL4  .L1    A9, A9, A9            ; t10: splat4(t3); B7 (l03) landed!
||        SWAP4   .L2    B7, B5                ; t10: reverse step 1
||        SHRU    .S2    B26, 8, B30           ; t10: t03 >> 8 (byte0 = t1, on B-side!)
          B       .S2    B2                    ; t11: DISPATCH TO MODE (lands t17!)
|| [!A2]  MV      .L1    A9, A7                ; t11: if has_top && !avail_tr: t47 = splat4(t3)
||        SWAP2   .L2    B5, B5                ; t11: l30 = [l0, l1, l2, l3]
          ; Delay slots t12..t16 (5 cycles): precompute common shifted windows!
          SHL     .S1    A8, 24, A29           ; t12: tl << 24
||        SHRMB   .L2    B29, B5, B18          ; t12: s14 = [tl, l0, l1, l2] (same-side B!)
          SHRMB   .L2    B26, B18, B19         ; t13: s25 = [t0, tl, l0, l1]
||        SHLMB   .S1    A29, A5, A18          ; t13: s47 = [t2, t1, t0, tl]
||        SHRMB   .L1    A7, A5, A19           ; t13: w1 = [t4, t3, t2, t1]
          SHRMB   .L2    B30, B19, B20         ; t14: s36 = [t1, t0, tl, l0]
||        SHRU    .S1    A7, 8, A21            ; t14: t47 >> 8
          SHRMB   .L1    A21, A19, A22         ; t15: w2 = [t5, t4, t3, t2]
||        SHRU    .S1    A7, 16, A23           ; t15: t47 >> 16
          MV      .L1    A5, A16               ; t16: default out0 = t03 (for mode 0!)
||        MV      .S1    A5, A17               ; t16: default out2 = t03
||        MV      .L2X   A5, B16               ; t16: default out1 = t03
||        MV      .S2X   A5, B17               ; t16: default out3 = t03

; -----------------------------------------------------------------------------
; Fast 6-arg internal entry:
;   void c64avc_intra_pred_4x4_strided(uint8_t *dst [A4], uint32_t stride [B4],
;                                      const uint8_t *top [A6], uint32_t avail_flags [B6],
;                                      uint8_t top_left [A8], int mode [B8])
;   avail_flags: bit 0 = avail_top, bit 1 = avail_left, bit 2 = avail_tr.
;   Reads left directly from dst - 1 + {0,1,2,3}*stride! Zero stack frame, 0 callee-saved args!
; -----------------------------------------------------------------------------
_c64avc_intra_pred_4x4_strided:
          SUB     .L1    A4, 1, A3             ; t0: dst - 1
||        ADD     .L2X   A4, B4, B5            ; t0: dst + stride
||        SHL     .S2    B4, 1, B9             ; t0: 2 * stride
||        AND     .S1X   B6, 1, A27            ; t0: avail_top (bit 0) -> A27
          SUB     .L2    B5, 1, B5             ; t1: dst + stride - 1
||        ADD     .L1X   A3, B9, A9            ; t1: dst + 2*stride - 1
||        AND     .S2    B6, 2, B0             ; t1: avail_left (bit 1) -> B0
||        MV      .S1    A27, A0               ; t1: avail_top
||        MV      .D1    A6, A1                ; t1: top != NULL
          ADD     .L2    B5, B9, B9            ; t2: dst + 3*stride - 1
|| [ B0]  LDBU    .D1T1  *A3, A24              ; t2: l0 (lands t7)
|| [ B0]  LDBU    .D2T2  *B5, B24              ; t2: l1 (lands t7)
|| [!A1]  ZERO    .L1    A0                    ; t2: A0 = has_top = (avail_top && top)
||        MVKL    .S1    0x80808080, A3        ; t2: 0x80808080 lo
||        AND     .S2    B6, 4, B1             ; t2: avail_tr (bit 2)
   [ B0]  LDBU    .D1T1  *A9, A25              ; t3: l2 (lands t8)
|| [ B0]  LDBU    .D2T2  *B9, B25              ; t3: l3 (lands t8)
||        MV      .L1X   B1, A2                ; t3: A2 = avail_tr
||        CMPGTU  .L2    B8, 8, B1             ; t3: mode > 8?
||        MVKH    .S1    0x80808080, A3        ; t3: A3 = 0x80808080
||        MVKL    .S2    _p4_jtab, B2          ; t3: jtab lo
   [ A0]  LDNW    .D1T1  *A6, A5               ; t4: t03 (lands t9)
|| [!A0]  ZERO    .L1    A2                    ; t4: A2 = has_tr = (has_top && avail_tr)
|| [!A0]  MV      .S1    A3, A5                ; t4: default t03 = 0x80808080
|| [ B1]  MVK     .D2    9, B8                 ; t4: clamp invalid mode -> 9
||        MVKH    .S2    _p4_jtab, B2          ; t4: B2 = &_p4_jtab
||        MV      .L2    B0, B27               ; t4: B27 = avail_left (for DC)
   [ A2]  LDNW    .D1T1  *+A6(4), A7           ; t5: t47 (lands t10)
|| [!A2]  MV      .L1    A3, A7                ; t5: default t47 = 0x80808080
||        EXTU    .S1    A8, 24, 24, A8        ; t5: mask top_left
||        MVKL    .S2    0x01010101, B28       ; t5: k2 lo
          LDW     .D2T2  *+B2[B8], B2          ; t6: jump target (lands t11)
||        MVKL    .S1    0x01010101, A28       ; t6: k1 lo
||        MVKH    .S2    0x01010101, B28       ; t6: k2 = 0x01010101
          MVKH    .S1    0x01010101, A28       ; t7: k1 = 0x01010101 (A24, B24 landed!)
||        MV      .L2X   A8, B29               ; t7: tl on B-side
          PACK2   .L1    A25, A24, A24         ; t8: l2<<16 | l0 (A25, B25 landed!)
||        PACK2   .L2    B25, B24, B24         ; t8: l3<<16 | l1
          SHL     .S2    B24, 8, B24           ; t9: l3<<24 | l1<<8 (A5 landed!)
||        SHRU    .S1    A5, 24, A9            ; t9: t3 = t03 >> 24
|| [!A0]  MVK     .L1    1, A2                 ; t9: !A2 means has_top && !avail_tr
          OR      .L2X   B24, A24, B7          ; t10: l03 = [l3, l2, l1, l0]
||        PACK2   .L1    A9, A9, A9            ; t10: t3 | (t3<<16)
          B       .S2    B2                    ; t11: DISPATCH TO MODE (lands t17!)
|| [!B0]  MV      .L2X   A3, B7                ; t11: default l03 = 0x80808080 if !avail_left
||        PACKL4  .L1    A9, A9, A9            ; t11: splat4(t3)
          ; Delay slots t12..t16 (5 cycles): reverse l03 -> l30 + precompute angular windows!
          SWAP4   .L2    B7, B5                ; t12
|| [!A2]  MV      .L1    A9, A7                ; t12: if has_top && !avail_tr: t47 = splat4(t3)
||        SHL     .S1    A8, 24, A29           ; t12: tl << 24
||        MV      .S2X   A5, B26               ; t12: t03 on B-side
          SWAP2   .L2    B5, B5                ; t13: l30 = [l0, l1, l2, l3]
||        SHLMB   .S1    A29, A5, A18          ; t13: s47 = [t2, t1, t0, tl]
||        SHRMB   .L1    A7, A5, A19           ; t13: w1 = [t4, t3, t2, t1]
||        SHRU    .S2    B26, 8, B30           ; t13: t03 >> 8 on B-side
          SHRMB   .L2    B29, B5, B18          ; t14: s14 = [tl, l0, l1, l2]
||        SHRU    .S1    A7, 8, A21            ; t14: t47 >> 8
          SHRMB   .L2    B26, B18, B19         ; t15: s25 = [t0, tl, l0, l1]
||        SHRMB   .L1    A21, A19, A22         ; t15: w2 = [t5, t4, t3, t2]
||        SHRU    .S1    A7, 16, A23           ; t15: t47 >> 16
          SHRMB   .L2    B30, B19, B20         ; t16: s36 = [t1, t0, tl, l0]
||        MV      .L1    A5, A16               ; t16: default out0 = t03
||        MV      .S1    A5, A17               ; t16: default out2 = t03
||        MV      .S2X   A5, B16               ; t16: default out1 = t03
||        MV      .D2X   A5, B17               ; t16: default out3 = t03

; ---- Mode 0: Vertical (A16=B16=A17=B17 = t03 ALREADY SET!) ----
_p4_m0:
_p4_store:
          OR      .L1X   A4, B4, A0            ; t0: check 4-byte alignment
||        ADD     .L2X   A4, B4, B5            ; t0: r1 = dst + stride
||        SHL     .S2    B4, 1, B6             ; t0: 2 * stride
          AND     .S1    A0, 3, A0             ; t1: unaligned?
||        ADD     .L1X   A4, B6, A5            ; t1: r2 = dst + 2*stride
||        ADD     .L2    B5, B6, B7            ; t1: r3 = dst + 3*stride
   [ A0]  B       .S1    _p4_st_unalign        ; t2: rare unaligned fallback -> t8
|| [!A0]  STW     .D1T1  A16, *A4              ; t2: r0 = out0
|| [!A0]  STW     .D2T2  B16, *B5              ; t2: r1 = out1
   [!A0]  B       .S2    B3                    ; t3: RETURN! -> t9
|| [!A0]  STW     .D1T1  A17, *A5              ; t3: r2 = out2
|| [!A0]  STW     .D2T2  B17, *B7              ; t3: r3 = out3
          NOP     4                            ; t4..t7 (slots 2..5 of B _p4_st_unalign)
          NOP                                  ; t8 (slot 5 of B B3 -> returns t9!)

_p4_st_unalign:
          B       .S2    B3
          STNW    .D1T1  A16, *A4
          STNW    .D2T2  B16, *B5
          STNW    .D1T1  A17, *A5
          STNW    .D2T2  B17, *B7
          NOP

; ---- Mode 1: Horizontal (splat l0, l1, l2, l3 from B7 = [l3,l2,l1,l0]) ----
_p4_m1:
          EXTU    .S2    B7, 24, 24, B16       ; l0
||        MV      .L1X   B7, A9                ; copy l03 to A-side
          EXTU    .S2    B7, 16, 24, B17       ; l1
||        EXTU    .S1    A9, 8, 24, A17        ; l2
||        PACK2   .L2    B16, B16, B16
          SHRU    .S1    A9, 24, A19           ; l3
||        PACKL4  .L2    B16, B16, B20         ; out0 = splat4(l0) (.L2 only!)
||        PACK2   .L1    A17, A17, A17
||        PACK2   .S2    B17, B17, B17
          PACKL4  .L2    B17, B17, B16         ; out1 = splat4(l1)
||        PACKL4  .L1    A17, A17, A17         ; out2 = splat4(l2)
||        PACK2   .S1    A19, A19, A19
||        B       .S2    _p4_store
          PACKL4  .L1    A19, A19, A19         ; out3 = splat4(l3)
||        MV      .D1X   B20, A16              ; A16 = out0
          MV      .L2X   A19, B17              ; B17 = out3
          NOP     3

; ---- Mode 2: DC (A27=avail_top, B27=avail_left, A5=t03, B5=l30) ----
_p4_m2:
          DOTPU4  .M1    A5, A28, A16          ; sum_t (lands +4)
||        DOTPU4  .M2    B5, B28, B16          ; sum_l (lands +4)
||        CMPEQ   .L1    A27, 0, A1            ; A1 = !avail_top
||        CMPEQ   .L2    B27, 0, B1            ; B1 = !avail_left
          AND     .L2X   A1, B1, B2            ; B2 = 1 iff NEITHER!
          XOR     .L2    B1, B2, B1            ; B1 = !avail_left && avail_top (disjoint from A1: no WAW!)
          NOP                                  ; wait for DOTPU4 (cyc 4)
          ADD     .L1X   A16, B16, A17         ; sum_t + sum_l
||        ADD     .S1    A16, 2, A18           ; sum_t + 2
||        ADD     .L2    B16, 2, B18           ; sum_l + 2
          ADD     .L1    A17, 4, A17           ; sum_t + sum_l + 4
||        SHRU    .S1    A18, 2, A18           ; (sum_t + 2) >> 2
||        SHRU    .S2    B18, 2, B18           ; (sum_l + 2) >> 2
          SHRU    .S1    A17, 3, A17           ; (sum_t + sum_l + 4) >> 3
   [ B1]  MV      .L1    A18, A17              ; if !avail_left: use sum_t
|| [ A1]  MV      .D1X   B18, A17              ; if !avail_top: use sum_l
   [ B2]  MVK     .S1    128, A17              ; if neither: 128
          PACK2   .L1    A17, A17, A17
          B       .S2    _p4_store
          PACKL4  .L1    A17, A17, A16         ; out0
          MV      .L1    A16, A17              ; out2
||        MV      .L2X   A16, B16              ; out1
||        MV      .S2X   A16, B17              ; out3
          NOP     3

; ---- Mode 3: Diagonal Down-Left (A5=t03, A7=t47, A19=w1, A22=w2) ----
_p4_m3:
          SHLMB   .L1    A5, A7, A20           ; w3 = [t6, t5, t4, t3]
||        SHRU    .S1    A7, 24, A21           ; t7
||        MV      .L2X   A7, B19               ; w4 = t47
          SHRMB   .L1    A21, A7, A23          ; w5 = [t7, t7, t6, t5]
||        MV      .L2X   A20, B18              ; w3
          MV      .L2X   A23, B20              ; w5
          AVG3_PAIR A5, A19, A22, A28, A16, A24, A25, A26, B18, B19, B20, B28, B17, B24, B25, B26
          SHRU    .S2    B17, 8, B18           ; byte0 = d4
||        SHL     .S1    A16, 8, A18           ; byte3 = d2
          SHRMB   .L2X   B18, A16, B16         ; out1 = [d4, d3, d2, d1] (X on src2=A16!)
||        SHLMB   .L1X   A18, B17, A17         ; out2 = [d5, d4, d3, d2] (X on src2=B17!)
||        B       .S2    _p4_store
          NOP     5

; ---- Mode 4: Diagonal Down-Right (B5=l30, B18=s14, B19=s25, B20=s36, A18=s47, A5=t03) ----
_p4_m4:
          MV      .L1X   B20, A19              ; A19 = s36
          AVG3_PAIR A19, A18, A5, A28, A16, A24, A25, A26, B5, B18, B19, B28, B17, B24, B25, B26
          SHL     .S2    B17, 8, B18           ; byte3 = d2
||        SHRU    .S1    A16, 8, A18           ; byte0 = d4
          SHLMB   .L2X   B18, A16, B16         ; out1 = [d5, d4, d3, d2]
||        SHRMB   .L1X   A18, B17, A17         ; out2 = [d4, d3, d2, d1]
||        B       .S2    _p4_store
          NOP     5

; ---- Mode 5: Vertical-Right (B18=s14, B19=s25, B20=s36, A18=s47, A5=t03) ----
_p4_m5:
          MV      .L1X   B20, A19              ; A19 = s36
||        AVGU4   .M1    A18, A5, A16          ; out0 = vr = AVGU4(s47, t03)
          AVG3_PAIR A19, A18, A5, A28, A20, A24, A25, A26, B18, B19, B20, B28, B21, B24, B25, B26
          SHL     .S2    B21, 16, B22          ; byte3 = vm2
||        MV      .L2X   A20, B16              ; B16 = out1
          SHL     .S2    B21, 24, B23          ; byte3 = vm3
          SHLMB   .L2X   B22, A16, B22         ; out2 = (out0 << 8) | vm2
||        B       .S2    _p4_store
          SHLMB   .L2    B23, B16, B17         ; out3 = (out1 << 8) | vm3
          MV      .L1X   B22, A17              ; A17 = out2
          NOP     3

; ---- Mode 6: Horizontal-Down (B5=l30, B18=s14, B19=s25, B20=s36, A18=s47) ----
_p4_m6:
          MV      .L1X   B19, A19              ; A19 = s25
||        AVGU4   .M2    B5, B18, B21          ; ev = AVGU4(l30, s14)
          MV      .L1X   B20, A20              ; A20 = s36
          AVG3_PAIR A19, A20, A18, A28, A21, A24, A25, A26, B5, B18, B19, B28, B22, B24, B25, B26
          UNPKLU4 .L2    B21, B23              ; ev_lo
||        UNPKLU4 .L1X   B22, A22              ; od0_lo
||        CLR     .S1    A21, 0, 7, A16        ; od1 & ~0xFF
||        SHRU    .S2    B21, 24, B24          ; ev >> 24 = hd0
          UNPKHU4 .L2    B21, B25              ; ev_hi
||        UNPKHU4 .L1X   B22, A23              ; od0_hi
||        SHL     .S1    A22, 8, A22           ; od0_lo << 8
          SHL     .S1    A23, 8, A23           ; od0_hi << 8
||        OR      .L2X   B23, A22, B17         ; out3 = ev_lo | (od0_lo << 8)
||        B       .S2    _p4_store
          OR      .L2X   B25, A23, B16         ; out1 = ev_hi | (od0_hi << 8)
||        OR      .L1X   A16, B24, A16         ; out0
          PACKLH2 .L2    B16, B17, B26         ; out2 = PACKLH2(out1, out3)
          MV      .L1X   B26, A17              ; A17 = out2
          NOP     2

; ---- Mode 7: Vertical-Left (A5=t03, A19=w1, A22=w2, A23=t47>>16) ----
_p4_m7:
          SHRMB   .L1    A23, A22, A20         ; w3 = [t6, t5, t4, t3]
||        MV      .L2X   A19, B18              ; w1
          MV      .L2X   A22, B19              ; w2
          AVGU4   .M1    A5, A19, A16          ; out0
||        AVGU4   .M2    B18, B19, B21         ; out2
||        MV      .L2X   A20, B20              ; w3
          AVG3_PAIR A5, A19, A22, A28, A21, A24, A25, A26, B18, B19, B20, B28, B17, B24, B25, B26
          B       .S2    _p4_store
          MV      .L2X   A21, B16              ; out1
||        MV      .L1X   B21, A17              ; out2
          NOP     4

; ---- Mode 8: Horizontal-Up (B7=l03=[l3,l2,l1,l0], B5=l30=[l0,l1,l2,l3]) ----
_p4_m8:
          EXTU    .S2    B5, 24, 24, B18       ; l3 = l30 & 0xFF
          SHRMB   .L2    B18, B7, B19          ; lw1 = [l3, l3, l2, l1]
||        PACK2   .S2    B18, B18, B20         ; l3 | (l3<<16)
          SHRMB   .S2    B18, B19, B21         ; lw2 = [l3, l3, l3, l2] (.S2 so PACKL4 uses .L2!)
||        PACKL4  .L2    B20, B20, B17         ; out3 = splat4(l3)
||        MV      .L1X   B7, A18               ; lw on A
          AVGU4   .M2    B7, B19, B22          ; ev = AVGU4(lw, lw1)
||        MV      .L1X   B19, A19              ; lw1 on A
          MV      .L1X   B21, A20              ; lw2 on A
          AVG3_A  A18, A19, A20, A28, A21, A24, A25, A26 ; od = avg3(lw, lw1, lw2)
          UNPKLU4 .L2    B22, B23              ; ev_lo
||        UNPKLU4 .L1    A21, A22              ; od_lo
          UNPKHU4 .L2    B22, B24              ; ev_hi
||        UNPKHU4 .L1    A21, A23              ; od_hi
||        SHL     .S1    A22, 8, A22           ; od_lo << 8
          SHL     .S1    A23, 8, A23           ; od_hi << 8
||        OR      .L1X   A22, B23, A16         ; out0 = ev_lo | (od_lo << 8)
||        B       .S2    _p4_store
          OR      .L1X   A23, B24, A17         ; out2 = ev_hi | (od_hi << 8)
          PACKLH2 .L1    A17, A16, A24         ; out1 = PACKLH2(out2, out0)
          MV      .L2X   A24, B16              ; B16 = out1
          NOP     2

; ---- Default mode (invalid mode): 0x80808080 ----
_p4_def:
          MVKL    .S1    0x80808080, A16
          MVKH    .S1    0x80808080, A16
          B       .S2    _p4_store
          MV      .L1    A16, A17
||        MV      .L2X   A16, B16
||        MV      .S2X   A16, B17
          NOP     4

        .sect   ".const"
        .align 4
_p4_jtab:
        .word _p4_m0
        .word _p4_m1
        .word _p4_m2
        .word _p4_m3
        .word _p4_m4
        .word _p4_m5
        .word _p4_m6
        .word _p4_m7
        .word _p4_m8
        .word _p4_def

; =============================================================================
; void c64avc_intra_pred_16x16(uint8_t *dst [A4], uint32_t stride [B4],
;                              const uint8_t *top [A6], const uint8_t *left [B6],
;                              uint8_t top_left [A8], int mode [B8],
;                              int avail_top [A10], int avail_left [B10])
;
; Zero stack frame (reads A10, B10; mode 3 tail-jumps to _c64avc_intra_pred_16x16_plane).
; =============================================================================
        .sect   ".c64avc_hot:_c64avc_intra_pred_16x16"
        .clink
_c64avc_intra_pred_16x16:
          MVKL    .S1    0x80808080, A16       ; default q0_lo = 0x80808080
||        MVKL    .S2    0x80808080, B16       ; default q1_lo = 0x80808080
||        MV      .L1    A10, A0               ; avail_top
||        MV      .L2    B10, B0               ; avail_left
          MVKH    .S1    0x80808080, A16
||        MVKH    .S2    0x80808080, B16
||        MV      .L1    A6, A1                ; top != NULL
||        MV      .L2    B6, B1                ; left != NULL
          MV      .D1    A16, A17              ; q0 = A17:A16
||        MV      .D2    B16, B17              ; q1 = B17:B16
|| [!A1]  ZERO    .L1    A0                    ; A0 = has_top
|| [!B1]  ZERO    .L2    B0                    ; B0 = has_left
          CMPEQ   .L2    B8, 0, B1             ; mode == 0 (Vert)?
||        CMPEQ   .L1X   B8, 1, A1             ; mode == 1 (Horiz)?
   [ B1]  B       .S1    _p16_vert
||        CMPEQ   .L2    B8, 2, B2             ; mode == 2 (DC)?
||        CMPEQ   .L1X   B8, 3, A2             ; mode == 3 (Plane)?
   [ A1]  B       .S2    _p16_horiz
   [ B2]  B       .S1    _p16_dc
   [ A2]  B       .S2    _p16_plane
          NOP     5                            ; fallthrough = default (0x80808080) -> _p16_fill_fast!
          BNOP    .S1    _p16_fill_fast, 5

_p16_fill_unalign:
          MVK     .S2    14, B0                ; 16 - 2 = 14
_p16_fu_lp:
          BDEC    .S2    _p16_fu_lp, B0
          STNDW   .D1T1  A17:A16, *A4++(A5)
          STNDW   .D2T2  B17:B16, *B5++(B4)
          NOP     3
          BNOP    .S2    B3, 5

; ---- Mode 0: Vertical ----
_p16_vert:
   [!A0]  BNOP    .S1    _p16_fill_fast, 5
          LDNDW   .D1T1  *A6(0), A17:A16
          LDNDW   .D1T2  *A6(8), B17:B16
          B       .S1    _p16_fill_fast
          NOP     5

; ---- Mode 1: Horizontal ----
_p16_horiz:
   [!B0]  BNOP    .S1    _p16_fill_fast, 5
          OR      .L1X   A4, B4, A0
          AND     .S1    A0, 7, A0
   [ A0]  BNOP    .S1    _p16_horiz_unalign, 5
          ; 8-byte aligned: stride_dw = stride >> 3 (STDW scaled offset *ptr++[step_dw])
          ADD     .L2X   A4, 8, B5             ; B5 = dst + 8
||        SHRU    .S2    B4, 3, B9             ; stride >> 3 (on B)
||        MVK     .D2    2, B0                 ; 4 iterations (4 rows/iter): 4 - 2 = 2
          MV      .L1X   B9, A5                ; stride >> 3 (on A)
_p16_hlp:
          LDNW    .D2T2  *B6++, B18            ; 4 left bytes [v3,v2,v1,v0] (lands +5)
          NOP     4
          MV      .L1X   B18, A18              ; copy to A-side (EXTU has no X path!)
||        EXTU    .S2    B18, 24, 24, B19      ; v0
          EXTU    .S1    A18, 16, 24, A19      ; v1
||        EXTU    .S2    B18, 8, 24, B20       ; v2
||        PACK2   .L2    B19, B19, B19
          SHRU    .S1    A18, 24, A20          ; v3
||        PACKL4  .L2    B19, B19, B16         ; q0_lo (.L2 only!)
||        PACK2   .L1    A19, A19, A19
||        PACK2   .S2    B20, B20, B20
          PACKL4  .L1    A19, A19, A16         ; q1_lo
||        PACKL4  .L2    B20, B20, B22         ; q2_lo
||        PACK2   .S1    A20, A20, A20
||        MV      .D2    B16, B17              ; q0 = B17:B16
          PACKL4  .L1    A20, A20, A22         ; q3_lo
||        MV      .D1    A16, A17              ; q1 = A17:A16
||        MV      .L2    B22, B23              ; q2 = B23:B22
          STDW    .D1T2  B17:B16, *A4++[A5]    ; row 0 lo (T2)
||        MV      .L1    A22, A23              ; q3 = A23:A22
||        BDEC    .S2    _p16_hlp, B0          ; (5 delay slots!)
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 1 lo (T1, slot 1)
||        STDW    .D2T2  B17:B16, *B5++[B9]    ; row 0 hi (T2)
          STDW    .D1T2  B23:B22, *A4++[A5]    ; row 2 lo (T2, slot 2)
||        STDW    .D2T1  A17:A16, *B5++[B9]    ; row 1 hi (T1)
          STDW    .D1T1  A23:A22, *A4++[A5]    ; row 3 lo (T1, slot 3)
||        STDW    .D2T2  B23:B22, *B5++[B9]    ; row 2 hi (T2)
          STDW    .D2T1  A23:A22, *B5++[B9]    ; row 3 hi (T1, slot 4)
          NOP                                  ; slot 5
          BNOP    .S2    B3, 5

_p16_horiz_unalign:
          ADD     .L2X   A4, 8, B5
||        MV      .L1X   B4, A5
||        MVK     .S2    14, B0                ; 16 - 2 = 14
_p16_hu_lp:
          LDBU    .D2T2  *B6++, B16
          NOP     4
          PACK2   .L2    B16, B16, B16
          PACKL4  .L2    B16, B16, B16
          MV      .L2    B16, B17
||        BDEC    .S2    _p16_hu_lp, B0
          STNDW   .D1T2  B17:B16, *A4++(A5)
          STNDW   .D2T2  B17:B16, *B5++(B4)
          NOP     3
          BNOP    .S2    B3, 5

; ---- Mode 2: DC ----
_p16_dc:
          MVKL    .S1    0x01010101, A28
||        MVKL    .S2    0x01010101, B28
||        ZERO    .L1    A24                   ; st = 0
||        ZERO    .L2    B24                   ; sl = 0
          MVKH    .S1    0x01010101, A28
||        MVKH    .S2    0x01010101, B28
   [ A0]  LDNDW   .D1T1  *A6(0), A19:A18       ; top[0..7] (lands +5)
   [ A0]  LDNDW   .D1T1  *A6(8), A21:A20       ; top[8..15] (lands +6)
   [ B0]  LDNDW   .D2T2  *B6(0), B19:B18       ; left[0..7] (lands +7)
   [ B0]  LDNDW   .D2T2  *B6(8), B21:B20       ; left[8..15] (lands +8)
          NOP     2                            ; A19:A18 landed!
   [ A0]  DOTPU4  .M1    A18, A28, A22
   [ A0]  DOTPU4  .M1    A19, A28, A23
|| [ B0]  DOTPU4  .M2    B18, B28, B22
   [ A0]  DOTPU4  .M1    A20, A28, A24
|| [ B0]  DOTPU4  .M2    B19, B28, B23
   [ A0]  DOTPU4  .M1    A21, A28, A25
|| [ B0]  DOTPU4  .M2    B20, B28, B24
   [ B0]  DOTPU4  .M2    B21, B28, B25
          NOP     3                            ; all DOTPU4 landed!
   [ A0]  ADD     .L1    A22, A23, A22
|| [ B0]  ADD     .L2    B22, B23, B22
   [ A0]  ADD     .L1    A24, A25, A24
|| [ B0]  ADD     .L2    B24, B25, B24
   [ A0]  ADD     .L1    A22, A24, A24         ; st
|| [ B0]  ADD     .L2    B22, B24, B24         ; sl
          CMPEQ   .L1    A0, 0, A1             ; A1 = !has_top
||        CMPEQ   .L2    B0, 0, B1             ; B1 = !has_left
          ADD     .L1X   A24, B24, A18         ; st + sl
||        ADD     .S1    A24, 8, A19           ; st + 8
||        ADD     .L2    B24, 8, B19           ; sl + 8
          ADDK    .S1    16, A18               ; st + sl + 16
||        SHRU    .S2    B19, 4, B19           ; (sl + 8) >> 4
||        AND     .L2X   A1, B1, B2            ; neither?
          SHRU    .S1    A19, 4, A19           ; (st + 8) >> 4
||        XOR     .L2    B1, B2, B1            ; B1 = !has_left && has_top (disjoint from A1: no WAW!)
          SHRU    .S1    A18, 5, A18           ; (st + sl + 16) >> 5
   [ B1]  MV      .L1    A19, A18              ; if !has_left
|| [ A1]  MV      .D1X   B19, A18              ; if !has_top
   [ B2]  MVK     .S1    128, A18              ; if neither
          PACK2   .L1    A18, A18, A18
          PACKL4  .L1    A18, A18, A16
          B       .S1    _p16_fill_fast
          MV      .L1    A16, A17
||        MV      .L2X   A16, B16
||        MV      .S2X   A16, B17
          NOP     4

; ---- Mode 3: Plane (tail-jump to C helper in .text -> MUST use 21-bit B, not 12-bit BNOP!) ----
_p16_plane:
          CMPEQ   .L1    A0, 0, A1
||        CMPEQ   .L2    B0, 0, B1
          OR      .L1X   A1, B1, A1
   [!A1]  B       .S1    _c64avc_intra_pred_16x16_plane
          NOP     5

; ---- Fast 16-row fill: 2 iterations x 8 rows = 16 cycles! ----
_p16_fill_fast:
          OR      .L1X   A4, B4, A0
          AND     .S1    A0, 7, A0
   [ A0]  B       .S1    _p16_fill_unalign
||        ADD     .L2X   A4, 8, B5
||        MV      .L1X   B4, A5                ; byte stride (for unaligned fallback!)
||        SHRU    .S2    B4, 3, B9             ; dw stride (for aligned!)
          MVK     .S2    0, B0                 ; 2 iterations (8 rows/iter): 2 - 2 = 0!
          NOP     4                            ; wait for B _p16_fill_unalign (if A0)
          MV      .L1X   B9, A5                ; dw stride on A-side (only if !A0!)
_p16_ff_lp:
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 0
||        STDW    .D2T2  B17:B16, *B5++[B9]
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 1
||        STDW    .D2T2  B17:B16, *B5++[B9]
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 2
||        STDW    .D2T2  B17:B16, *B5++[B9]
||        BDEC    .S2    _p16_ff_lp, B0        ; (5 delay slots = rows 3..7!)
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 3
||        STDW    .D2T2  B17:B16, *B5++[B9]
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 4
||        STDW    .D2T2  B17:B16, *B5++[B9]
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 5
||        STDW    .D2T2  B17:B16, *B5++[B9]
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 6
||        STDW    .D2T2  B17:B16, *B5++[B9]
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 7
||        STDW    .D2T2  B17:B16, *B5++[B9]
          BNOP    .S2    B3, 5

; =============================================================================
; void c64avc_intra_pred_chroma(uint8_t *dst_uv [A4], uint32_t stride [B4],
;                               const uint8_t *top_uv [A6], const uint8_t *left_uv [B6],
;                               uint8_t tl_cb [A8], uint8_t tl_cr [B8],
;                               int mode [A10], int avail_top [B10], int avail_left [A12])
;
; Zero stack frame (reads A10, B10, A12; mode 3 tail-jumps to _c64avc_intra_pred_chroma_plane).
; =============================================================================
        .sect   ".c64avc_hot:_c64avc_intra_pred_chroma"
        .clink
_c64avc_intra_pred_chroma:
          MVKL    .S1    0x80808080, A16       ; q00 = A17:A16
||        MVKL    .S2    0x80808080, B16       ; q10 = B17:B16
||        MV      .L2    B10, B0               ; avail_top
||        MV      .L1    A12, A0               ; avail_left
          MVKH    .S1    0x80808080, A16
||        MVKH    .S2    0x80808080, B16
||        MV      .L1    A6, A1                ; top_uv != NULL
||        MV      .L2    B6, B1                ; left_uv != NULL
          MV      .D1    A16, A17
||        MV      .D2    B16, B17
||        MV      .S1    A16, A18              ; q01 = A19:A18
||        MV      .S2    B16, B18              ; q11 = B19:B18
|| [!A1]  ZERO    .L2    B0                    ; B0 = has_top
|| [!B1]  ZERO    .L1    A0                    ; A0 = has_left
          MV      .D1    A16, A19
||        MV      .D2    B16, B19
||        CMPEQ   .L1    A10, 0, A1            ; mode == 0 (DC)?
||        CMPEQ   .L2X   A10, 1, B1            ; mode == 1 (Horiz)?
   [ A1]  B       .S1    _pc_dc
||        CMPEQ   .L1    A10, 2, A2            ; mode == 2 (Vert)?
||        CMPEQ   .L2X   A10, 3, B2            ; mode == 3 (Plane)?
   [ B1]  B       .S2    _pc_horiz
   [ A2]  B       .S1    _pc_vert
   [ B2]  B       .S2    _pc_plane
          NOP     5                            ; default -> _pc_fill!

; ---- Shared 8-row store: rows 0..3 = A17:A16 / B17:B16, rows 4..7 = A19:A18 / B19:B18 ----
_pc_fill:
          OR      .L1X   A4, B4, A0
          AND     .S1    A0, 7, A0
   [ A0]  B       .S1    _pc_fill_unalign
||        ADD     .L2X   A4, 8, B5
||        MV      .L1X   B4, A5                ; byte stride (for unaligned)
||        SHRU    .S2    B4, 3, B9             ; dw stride (for aligned)
          NOP     5
          MV      .L1X   B9, A5                ; dw stride on A-side
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 0
||        STDW    .D2T2  B17:B16, *B5++[B9]
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 1
||        STDW    .D2T2  B17:B16, *B5++[B9]
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 2
||        STDW    .D2T2  B17:B16, *B5++[B9]
||        B       .S2    B3                    ; RETURN (5 delay slots = rows 3..7!)
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 3
||        STDW    .D2T2  B17:B16, *B5++[B9]
          STDW    .D1T1  A19:A18, *A4++[A5]    ; row 4
||        STDW    .D2T2  B19:B18, *B5++[B9]
          STDW    .D1T1  A19:A18, *A4++[A5]    ; row 5
||        STDW    .D2T2  B19:B18, *B5++[B9]
          STDW    .D1T1  A19:A18, *A4++[A5]    ; row 6
||        STDW    .D2T2  B19:B18, *B5++[B9]
          STDW    .D1T1  A19:A18, *A4++[A5]    ; row 7
||        STDW    .D2T2  B19:B18, *B5++[B9]

_pc_fill_unalign:
          MVK     .S2    2, B0                 ; 4 - 2 = 2
_pc_fu1:
          BDEC    .S2    _pc_fu1, B0
          STNDW   .D1T1  A17:A16, *A4++(A5)
          STNDW   .D2T2  B17:B16, *B5++(B4)
          NOP     3
          MVK     .S2    2, B0
_pc_fu2:
          BDEC    .S2    _pc_fu2, B0
          STNDW   .D1T1  A19:A18, *A4++(A5)
          STNDW   .D2T2  B19:B18, *B5++(B4)
          NOP     3
          BNOP    .S2    B3, 5

; ---- Mode 2: Vertical (B0 = has_top) ----
_pc_vert:
   [!B0]  BNOP    .S1    _pc_fill, 5
          LDNDW   .D1T1  *A6(0), A17:A16
          LDNDW   .D1T2  *A6(8), B17:B16
          NOP     4
          MV      .L1    A16, A18
||        MV      .S1    A17, A19
||        MV      .L2    B16, B18
||        MV      .S2    B17, B19
          BNOP    .S1    _pc_fill, 5

; ---- Mode 3: Plane (B0 = has_top, A0 = has_left; MUST use 21-bit B, not 12-bit BNOP!) ----
_pc_plane:
          CMPEQ   .L1    A0, 0, A1
||        CMPEQ   .L2    B0, 0, B1
          OR      .L1X   A1, B1, A1
   [!A1]  B       .S1    _c64avc_intra_pred_chroma_plane
          NOP     5
          BNOP    .S1    _pc_fill, 5

; ---- Mode 1: Horizontal (A0 = has_left) ----
_pc_horiz:
   [!A0]  BNOP    .S1    _pc_fill, 5
          OR      .L1X   A4, B4, A1
          AND     .S1    A1, 7, A1
   [ A1]  BNOP    .S1    _pc_horiz_unalign, 5
          SHL     .S2    B4, 2, B7             ; 4 * stride
||        ADD     .L1    A4, 8, A6             ; A6 = dst + 8 (rows 0..3 hi)
          SHRU    .S2    B4, 3, B9             ; dw stride on B
||        ADD     .L2X   A4, B7, B5            ; B5 = dst + 4*stride (rows 4..7 lo)
          LDNDW   .D2T1  *B6(0), A21:A20       ; rows 0..3 (lands +5)
||        MV      .L1X   B9, A5                ; dw stride on A
||        ADD     .L2    B5, 8, B7             ; B7 = dst + 4*stride + 8 (rows 4..7 hi)
          LDNDW   .D2T2  *B6(8), B21:B20       ; rows 4..7 (lands +6)
          NOP     4                            ; A21:A20 landed!
          PACK2   .L1    A20, A20, A16         ; row 0: lo16|lo16
||        PACKH2  .S1    A20, A20, A18         ; row 1: hi16|hi16
||        PACK2   .L2    B20, B20, B16         ; row 4 (B21:B20 landed!)
||        PACKH2  .S2    B20, B20, B18         ; row 5
          MV      .L1    A16, A17              ; row 0 pair
||        MV      .S1    A18, A19              ; row 1 pair
||        MV      .L2    B16, B17              ; row 4 pair
||        MV      .S2    B18, B19              ; row 5 pair
          PACK2   .L1    A21, A21, A22         ; row 2
||        PACKH2  .S1    A21, A21, A24         ; row 3
||        PACK2   .L2    B21, B21, B22         ; row 6
||        PACKH2  .S2    B21, B21, B24         ; row 7
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 0 lo (T1)
||        STDW    .D2T2  B17:B16, *B5++[B9]    ; row 4 lo (T2)
||        MV      .L1    A22, A23              ; row 2 pair
||        MV      .S1    A24, A25              ; row 3 pair
||        MV      .L2    B22, B23              ; row 6 pair
||        MV      .S2    B24, B25              ; row 7 pair
          STDW    .D1T1  A19:A18, *A4++[A5]    ; row 1 lo (T1)
||        STDW    .D2T2  B19:B18, *B5++[B9]    ; row 5 lo (T2)
          STDW    .D1T1  A23:A22, *A4++[A5]    ; row 2 lo (T1)
||        STDW    .D2T2  B23:B22, *B5++[B9]    ; row 6 lo (T2)
||        B       .S2    B3                    ; RETURN (5 slots = 5 remaining store cycs!)
          STDW    .D1T1  A25:A24, *A4++[A5]    ; row 3 lo (T1)
||        STDW    .D2T2  B25:B24, *B5++[B9]    ; row 7 lo (T2)
          STDW    .D1T1  A17:A16, *A6++[A5]    ; row 0 hi (T1)
||        STDW    .D2T2  B17:B16, *B7++[B9]    ; row 4 hi (T2)
          STDW    .D1T1  A19:A18, *A6++[A5]    ; row 1 hi (T1)
||        STDW    .D2T2  B19:B18, *B7++[B9]    ; row 5 hi (T2)
          STDW    .D1T1  A23:A22, *A6++[A5]    ; row 2 hi (T1)
||        STDW    .D2T2  B23:B22, *B7++[B9]    ; row 6 hi (T2)
          STDW    .D1T1  A25:A24, *A6++[A5]    ; row 3 hi (T1)
||        STDW    .D2T2  B25:B24, *B7++[B9]    ; row 7 hi (T2)

_pc_horiz_unalign:
          ADD     .L2X   A4, 8, B5
||        MV      .L1X   B4, A5
||        MVK     .S2    6, B0                 ; 8 - 2 = 6
_pc_hu_lp:
          LDBU    .D2T2  *B6++, B16
          LDBU    .D2T2  *B6++, B17
          NOP     4
          SHL     .S2    B17, 8, B17
          OR      .L2    B16, B17, B16
          PACK2   .L2    B16, B16, B16
          MV      .L2    B16, B17
||        BDEC    .S2    _pc_hu_lp, B0
          STNDW   .D1T2  B17:B16, *A4++(A5)
          STNDW   .D2T2  B17:B16, *B5++(B4)
          NOP     3
          BNOP    .S2    B3, 5

; ---- Mode 0: DC (B0 = has_top, A0 = has_left) ----
_pc_dc:
          MVKL    .S1    0x01010101, A28
||        MVKL    .S2    0x01010101, B28
||        CMPEQ   .L1    A0, 0, A1             ; A1 = !has_left
||        CMPEQ   .L2    B0, 0, B1             ; B1 = !has_top
          MVKH    .S1    0x01010101, A28
||        MVKH    .S2    0x01010101, B28
||        AND     .L2X   A1, B1, B2            ; both unavailable?
   [ B2]  BNOP    .S2    _pc_fill, 5           ; neither -> default 0x80808080!
   [ B0]  LDNDW   .D1T1  *A6(0), A21:A20       ; top[0..7] (lands +5)
   [ B0]  LDNDW   .D1T1  *A6(8), A23:A22       ; top[8..15] (lands +6)
   [ A0]  LDNDW   .D2T2  *B6(0), B21:B20       ; left[0..7] (lands +7)
   [ A0]  LDNDW   .D2T2  *B6(8), B23:B22       ; left[8..15] (lands +8)
          NOP     2                            ; A21:A20 landed!
          ; PACKL4/PACKH4 are .L only! Schedule 1 per side per cycle (4 cyc, pipelined with DOTPU4!)
   [ B0]  PACKL4  .L1    A21, A20, A24         ; top0_cb
   [ B0]  PACKH4  .L1    A21, A20, A25         ; top0_cr
|| [ B0]  DOTPU4  .M1    A24, A28, A20         ; t0c (lands +4)
|| [ A0]  PACKL4  .L2    B21, B20, B24         ; left0_cb (B21:B20 landed!)
   [ B0]  PACKL4  .L1    A23, A22, A26         ; top1_cb
|| [ B0]  DOTPU4  .M1    A25, A28, A21         ; t0r
|| [ A0]  PACKH4  .L2    B21, B20, B25         ; left0_cr
|| [ A0]  DOTPU4  .M2    B24, B28, B20         ; l0c
   [ B0]  PACKH4  .L1    A23, A22, A27         ; top1_cr
|| [ B0]  DOTPU4  .M1    A26, A28, A22         ; t1c
|| [ A0]  PACKL4  .L2    B23, B22, B26         ; left1_cb
|| [ A0]  DOTPU4  .M2    B25, B28, B21         ; l0r
   [ B0]  DOTPU4  .M1    A27, A28, A23         ; t1r
|| [ A0]  PACKH4  .L2    B23, B22, B27         ; left1_cr
|| [ A0]  DOTPU4  .M2    B26, B28, B22         ; l1c
   [ A0]  DOTPU4  .M2    B27, B28, B23         ; l1r (lands +4)
          NOP     3                            ; ALL 8 sums landed!
   [ A1]  BNOP    .S1    _pc_dc_top_only, 5
   [ B1]  BNOP    .S2    _pc_dc_left_only, 5
          ; Both available:
          ADD     .L1X   A20, B20, A24         ; t0c + l0c
||        ADD     .L2X   A21, B21, B24         ; t0r + l0r
||        ADD     .S1    A22, 2, A25           ; t1c + 2
||        ADD     .S2    B22, 2, B25           ; l1c + 2
          ADD     .L1    A24, 4, A24
||        ADD     .L2    B24, 4, B24
||        ADD     .S1    A23, 2, A26           ; t1r + 2
||        ADD     .S2    B23, 2, B26           ; l1r + 2
          SHRU    .S1    A24, 3, A24           ; dc00_c
||        SHRU    .S2    B24, 3, B24           ; dc00_r
||        ADD     .L1X   A22, B22, A27         ; t1c + l1c
||        ADD     .L2X   A23, B23, B27         ; t1r + l1r
          SHRU    .S1    A25, 2, A25           ; dc10_c
||        SHRU    .S2    B25, 2, B25           ; dc01_c
||        ADD     .L1    A27, 4, A27
||        ADD     .L2    B27, 4, B27
          SHRU    .S1    A26, 2, A26           ; dc10_r
||        SHRU    .S2    B26, 2, B26           ; dc01_r
          SHL     .S2    B24, 8, B24           ; dc00_r << 8
||        SHRU    .S1    A27, 3, A27           ; dc11_c
          SHL     .S1    A26, 8, A26           ; dc10_r << 8
||        SHRU    .S2    B27, 3, B27           ; dc11_r
||        OR      .L1X   A24, B24, A16         ; q00 half
          SHL     .S2    B26, 8, B26           ; dc01_r << 8
||        OR      .L1    A25, A26, A29         ; q10 half
||        PACK2   .S1    A16, A16, A16         ; q00_lo
          SHL     .S2    B27, 8, B27           ; dc11_r << 8
||        OR      .L2    B25, B26, B29         ; q01 half
||        PACK2   .L1    A29, A29, A29         ; q10_lo
||        MV      .S1    A16, A17              ; q00 = A17:A16
          OR      .L2X   B27, A27, B18         ; q11 half
||        PACK2   .S2    B29, B29, B29         ; q01_lo
          PACK2   .L2    B18, B18, B18         ; q11_lo
||        MV      .S2X   A29, B16              ; q10_lo
||        MV      .L1X   B29, A18              ; q01_lo
||        B       .S1    _pc_fill
          MV      .L2    B16, B17              ; q10 = B17:B16
||        MV      .S2    B18, B19              ; q11 = B19:B18
||        MV      .L1    A18, A19              ; q01 = A19:A18
          NOP     4

_pc_dc_top_only:
          ADD     .L1    A20, 2, A20
||        ADD     .S1    A21, 2, A21
||        ADD     .L2X   A22, 2, B22
          ADD     .L2X   A23, 2, B23
||        SHRU    .S1    A20, 2, A20
||        SHRU    .S2    B22, 2, B22
          SHRU    .S1    A21, 2, A21
||        SHRU    .S2    B23, 2, B23
          SHL     .S1    A21, 8, A21
||        SHL     .S2    B23, 8, B23
          OR      .L1    A20, A21, A16
||        OR      .L2    B22, B23, B16
          PACK2   .L1    A16, A16, A16
||        PACK2   .L2    B16, B16, B16
||        B       .S1    _pc_fill
          MV      .L1    A16, A17
||        MV      .S1    A16, A18
||        MV      .L2    B16, B17
||        MV      .S2    B16, B18
          MV      .L1    A16, A19
||        MV      .L2    B16, B19
          NOP     3

_pc_dc_left_only:
          ADD     .L2    B20, 2, B20
||        ADD     .S2    B21, 2, B21
||        ADD     .L1X   B22, 2, A22
          ADD     .L1X   B23, 2, A23
||        SHRU    .S2    B20, 2, B20
||        SHRU    .S1    A22, 2, A22
          SHRU    .S2    B21, 2, B21
||        SHRU    .S1    A23, 2, A23
          SHL     .S2    B21, 8, B21
||        SHL     .S1    A23, 8, A23
          OR      .L2    B20, B21, B16
||        OR      .L1    A22, A23, A18
          PACK2   .L2    B16, B16, B16
||        PACK2   .L1    A18, A18, A18
||        B       .S1    _pc_fill
          MV      .L2    B16, B17
||        MV      .S1X   B16, A16
||        MV      .L1    A18, A19
||        MV      .S2X   A18, B18
          MV      .L1    A16, A17
||        MV      .L2    B18, B19
          NOP     3

; =============================================================================
; void c64avc_intra_pred_8x8(uint8_t *dst [A4], uint32_t stride [B4],
;                            const uint8_t *top [A6], const uint8_t *left [B6],
;                            uint8_t top_left [A8], int mode [B8],
;                            int avail_top [A10], int avail_left [B10],
;                            int avail_tl [A12], int avail_tr [B12])
;
; Zero callee-saved spills (uses A0..A9, A16..A31, B0..B9, B16..B31).
; 64-byte stack buffer (SP+0..31 = ref[28], B29=SP+32 = buf/ev/od) for angular modes.
; =============================================================================
        .sect   ".c64avc_hot:_c64avc_intra_pred_8x8"
        .clink
_c64avc_intra_pred_8x8:
          MV      .L1    A10, A0               ; avail_top
||        MV      .S1    A6, A1                ; top != NULL
||        MV      .L2    B10, B0               ; avail_left
||        MV      .S2    B6, B2                ; left != NULL (B2 is valid pred reg!)
          MVKL    .S1    0x80808080, A3
||        MVKL    .S2    0x01010101, B28
|| [!A1]  ZERO    .L1    A0                    ; A0 = has_top
|| [!B2]  ZERO    .L2    B0                    ; B0 = has_left
          MVKH    .S1    0x80808080, A3
||        MVKH    .S2    0x01010101, B28
||        MV      .L2    B12, B1               ; avail_tr
          MVKL    .S1    0x01010101, A28
|| [!A0]  ZERO    .L2    B1                    ; B1 = has_tr = has_top && avail_tr
||        MV      .L1    A3, A16               ; default rt0 = 0x80808080
          MVKH    .S1    0x01010101, A28
||        MV      .L1    A3, A17               ; default rt1
||        MV      .L2X   A3, B16               ; default rl0
||        MV      .S2X   A3, B17               ; default rl1
   [ A0]  LDNDW   .D1T1  *A6(0), A17:A16       ; rt0, rt1 (lands +5)
||        MV      .L1    A3, A18               ; default rt2
||        MV      .S1    A3, A19               ; default rt3
   [ B1]  LDNDW   .D1T1  *A6(8), A19:A18       ; rt2, rt3 (lands +6)
||        EXTU    .S1    A8, 24, 24, A8        ; top_left & 0xFF
   [ B0]  LDNDW   .D2T2  *B6(0), B17:B16       ; rl0, rl1 (lands +7)
          NOP     3                            ; A17:A16 landed!
          SHRU    .S1    A17, 24, A20          ; raw_t[7]
|| [!A0]  MVK     .L2    1, B1                 ; !B1 means has_top && !avail_tr
          PACK2   .L1    A20, A20, A20
          PACKL4  .L1    A20, A20, A20         ; splat4(raw_t[7]) (B17:B16 landed!)
   [!B1]  MV      .L1    A20, A18
|| [!B1]  MV      .S1    A20, A19

          ; ---- Clause 8.3.2.2.1: Reference sample 1-2-1 filtering ----
          EXTU    .S1    A16, 24, 24, A20      ; rt0[0]
||        EXTU    .S2    B16, 24, 24, B20      ; rl0[0]
||        MV      .L1    A12, A2               ; A2 = avail_tl != 0?
||        MV      .L2    B10, B2               ; B2 = avail_left != 0?
          MV      .L1    A10, A1               ; A1 = avail_top != 0?
          SHL     .S1    A8, 1, A21            ; 2 * tl
|| [!A1]  MV      .L1    A8, A20               ; ta = avail_top ? rt0[0] : tl
|| [!B2]  MV      .L2X   A8, B20               ; lc = avail_left ? rl0[0] : tl
          ADD     .L1    A20, A21, A29         ; ta + 2*tl
||        ADD     .L2    B20, 2, B21           ; lc + 2
          ADD     .L1X   A29, B21, A29         ; ta + 2*tl + lc + 2
||        MV      .S1    A8, A22               ; t_pre = avail_tl ? tl : rt0[0]
||        MV      .S2X   A8, B22               ; l_pre = avail_tl ? tl : rl0[0]
          SHRU    .S1    A29, 2, A29           ; ftl (if avail_tl)
|| [!A2]  EXTU    .S2    B16, 24, 24, B22      ; if !avail_tl: l_pre = rl0[0]
|| [!A2]  MV      .L1    A20, A22              ; if !avail_tl: t_pre = rt0[0]
   [!A2]  MVK     .S1    128, A29              ; if !avail_tl: ftl = 128!

          ; Filter ft0 (A16) || fl0 (B16) in parallel (5 cycles)!
          SHL     .S1    A22, 24, A22
||        SHL     .S2    B22, 24, B22
          SHLMB   .L1    A22, A16, A20
||        SHRMB   .S1    A17, A16, A21
||        SHLMB   .L2    B22, B16, B20
||        SHRMB   .S2    B17, B16, B21
          AVG3_PAIR A20, A16, A21, A28, A22, A24, A25, A26, B20, B16, B21, B28, B22, B24, B25, B26
          ; Filter ft1 (A17) || fl1 (B17) in parallel (5 cycles)!
          SHLMB   .L1    A16, A17, A20
||        SHRMB   .S1    A18, A17, A21
||        SHLMB   .L2    B16, B17, B20
||        SHRU    .S2    B17, 24, B23
          SHRMB   .S2    B23, B17, B21
          AVG3_PAIR A20, A17, A21, A28, A23, A24, A25, A26, B20, B17, B21, B28, B23, B24, B25, B26
          ; Filter ft2 (A18) || ft3 (A19 on B-side) in parallel (5 cycles)!
          SHLMB   .L1    A17, A18, A20
||        SHRMB   .S1    A19, A18, A21
          SHLMB   .L1    A18, A19, A24
||        SHRU    .S1    A19, 24, A25
||        MV      .L2X   A19, B19
          SHRMB   .S1    A25, A19, A26
||        MV      .L2X   A24, B20
          MV      .L2X   A26, B21
          AVG3_PAIR A20, A18, A21, A28, A24, A25, A26, A27, B20, B19, B21, B28, B24, B25, B26, B27
          ; Finalize filtered values:
          MV      .L1    A10, A0               ; avail_top
||        MV      .L2    B10, B0               ; avail_left
||        MVKL    .S2    _p8_jtab, B2
   [ A0]  MV      .L1    A22, A16
|| [!A0]  MV      .S1    A3, A16
|| [ B0]  MV      .L2    B22, B16
|| [!B0]  MV      .S2X   A3, B16
   [ A0]  MV      .L1    A23, A17
|| [!A0]  MV      .S1    A3, A17
|| [ B0]  MV      .L2    B23, B17
|| [!B0]  MV      .S2X   A3, B17
   [ A0]  MV      .L1    A24, A18
|| [!A0]  MV      .S1    A3, A18
|| [ A0]  MV      .D1X   B24, A19
||        MVKH    .S2    _p8_jtab, B2
   [!A0]  MV      .L1    A3, A19
||        CMPGTU  .L2    B8, 8, B1             ; mode > 8?
   [ B1]  MVK     .S2    9, B8
          LDW     .D2T2  *+B2[B8], B2          ; jump target (lands +5)
          NOP     4
          BNOP    .S2    B2, 5

; ---- Mode 0: Vertical (store A17:A16 for 8 rows) ----
_p8_m0:
          OR      .L1X   A4, B4, A0
          AND     .S1    A0, 7, A0
   [ A0]  BNOP    .S1    _p8_m0_unalign, 5
          SHRU    .S2    B4, 3, B5             ; stride >> 3
          MV      .L1X   B5, A5
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 0
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 1
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 2
||        B       .S2    B3                    ; RETURN (5 slots = rows 3..7!)
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 3
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 4
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 5
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 6
          STDW    .D1T1  A17:A16, *A4++[A5]    ; row 7

_p8_m0_unalign:
          MV      .L1X   B4, A5
          STNDW   .D1T1  A17:A16, *A4++(A5)
          STNDW   .D1T1  A17:A16, *A4++(A5)
          STNDW   .D1T1  A17:A16, *A4++(A5)
||        B       .S2    B3
          STNDW   .D1T1  A17:A16, *A4++(A5)
          STNDW   .D1T1  A17:A16, *A4++(A5)
          STNDW   .D1T1  A17:A16, *A4++(A5)
          STNDW   .D1T1  A17:A16, *A4++(A5)
          STNDW   .D1T1  A17:A16, *A4++(A5)

; ---- Mode 1: Horizontal (splat each byte of fl0=B16, fl1=B17) ----
_p8_m1:
          MV      .L1X   B4, A5
||        MV      .L2    B17, B20              ; fl1 on B
          MV      .L1X   B16, A20              ; fl0 on A (separate cyc -> 1X ok!)
          EXTU    .S1    A20, 24, 24, A22      ; fl[0]
||        EXTU    .S2    B20, 24, 24, B22      ; fl[4]
          EXTU    .S1    A20, 16, 24, A24      ; fl[1]
||        EXTU    .S2    B20, 16, 24, B24      ; fl[5]
||        PACK2   .L1    A22, A22, A22
||        PACK2   .L2    B22, B22, B22
          EXTU    .S1    A20, 8, 24, A26       ; fl[2]
||        EXTU    .S2    B20, 8, 24, B26       ; fl[6]
||        PACKL4  .L1    A22, A22, A22         ; r0
||        PACKL4  .L2    B22, B22, B22         ; r4
          SHRU    .S1    A20, 24, A18          ; fl[3]
||        SHRU    .S2    B20, 24, B18          ; fl[7]
||        PACK2   .L1    A24, A24, A24
||        PACK2   .L2    B24, B24, B24
          PACKL4  .L1    A24, A24, A24         ; r1 (.L only!)
||        PACKL4  .L2    B24, B24, B24         ; r5
||        MV      .D1    A22, A23              ; r0 pair
||        MV      .D2    B22, B23              ; r4 pair
||        PACK2   .S1    A26, A26, A26
||        PACK2   .S2    B26, B26, B26
          PACKL4  .L1    A26, A26, A26         ; r2
||        PACKL4  .L2    B26, B26, B26         ; r6
||        MV      .D1    A24, A25              ; r1 pair
||        MV      .D2    B24, B25              ; r5 pair
||        PACK2   .S1    A18, A18, A18
||        PACK2   .S2    B18, B18, B18
          PACKL4  .L1    A18, A18, A18         ; r3
||        PACKL4  .L2    B18, B18, B18         ; r7
||        MV      .S1    A26, A27              ; r2 pair
||        MV      .S2    B26, B27              ; r6 pair
          MV      .L1    A18, A19              ; r3 pair
||        MV      .L2    B18, B19              ; r7 pair
          STNDW   .D1T1  A23:A22, *A4++(A5)    ; row 0
          STNDW   .D1T1  A25:A24, *A4++(A5)    ; row 1
          STNDW   .D1T1  A27:A26, *A4++(A5)    ; row 2
||        B       .S2    B3                    ; RETURN (5 slots = rows 3..7!)
          STNDW   .D1T1  A19:A18, *A4++(A5)    ; row 3
          STNDW   .D1T2  B23:B22, *A4++(A5)    ; row 4
          STNDW   .D1T2  B25:B24, *A4++(A5)    ; row 5
          STNDW   .D1T2  B27:B26, *A4++(A5)    ; row 6
          STNDW   .D1T2  B19:B18, *A4++(A5)    ; row 7

; ---- Mode 2: DC ----
_p8_m2:
          DOTPU4  .M1    A16, A28, A20
||        DOTPU4  .M2    B16, B28, B20
          DOTPU4  .M1    A17, A28, A21
||        DOTPU4  .M2    B17, B28, B21
          CMPEQ   .L1    A10, 0, A1
||        CMPEQ   .L2    B10, 0, B1
          AND     .L2X   A1, B1, B2
          XOR     .L2    B1, B2, B1            ; B1 = !has_left && has_top (disjoint from A1: no WAW!)
          NOP
          ADD     .L1    A20, A21, A20         ; st
||        ADD     .L2    B20, B21, B20         ; sl
          ADD     .L1X   A20, B20, A22         ; st + sl
||        ADD     .S1    A20, 4, A23           ; st + 4
||        ADD     .L2    B20, 4, B23           ; sl + 4
          ADD     .L1    A22, 8, A22           ; st + sl + 8
||        SHRU    .S1    A23, 3, A23           ; (st + 4) >> 3
||        SHRU    .S2    B23, 3, B23           ; (sl + 4) >> 3
          SHRU    .S1    A22, 4, A22           ; (st + sl + 8) >> 4
   [ B1]  MV      .L1    A23, A22
|| [ A1]  MV      .D1X   B23, A22
   [ B2]  MVK     .S1    128, A22
          PACK2   .L1    A22, A22, A22
          PACKL4  .L1    A22, A22, A16
          B       .S1    _p8_m0
          MV      .L1    A16, A17
          NOP     4

; ---- Default mode (invalid): 0x80808080 ----
_p8_def:
          MV      .L1    A3, A16
||        MV      .S1    A3, A17
          BNOP    .S1    _p8_m0, 5

; ---- Unified angular prologue: builds ref[0..28] at SP+4..32, B29=SP+36 (buf/ev/od) ----
; TI C64x COFF ABI: SP+0 is the unallocated free word (callee/ISR scratch), so locals start at SP+4!
; All LDNW/STNW use multiple-of-4 offsets (via base+1, base+2, base+9, etc.) -> 0 warnings!
_p8_m3:
_p8_m4:
_p8_m5:
_p8_m6:
_p8_m7:
_p8_m8:
          SUBAW   .D2    B15, 18, B15          ; alloc 72B (SP+0..3 ABI free, SP+4..35=ref, B29=SP+36=buf)
||        SWAP4   .L2    B17, B20              ; rev4(fl1) step 1
||        SHRU    .S1    A19, 24, A20          ; ft[15]
          SWAP2   .L2    B20, B20              ; ref[0..3] = [fl4,fl5,fl6,fl7]
||        SWAP4   .L1X   B16, A21              ; rev4(fl0) step 1
||        PACK2   .S1    A20, A20, A22         ; ft[15] | ft[15]<<16
||        ADDAW   .D2    B15, 9, B29           ; B29 = SP + 36 (buf base, 4-byte aligned)
          SWAP2   .L1    A21, A21              ; ref[4..7] = [fl0,fl1,fl2,fl3]
||        STW     .D2T2  B20, *+B15(4)         ; ref[0..3]
||        ADD     .S2    B15, 13, B5           ; B5 = &ref[9] = SP+13 (= ft[0], multiple-of-4 offsets!)
          PACKL4  .L1    A22, A22, A22         ; splat4(ft[15]) (.L1 only!)
||        STW     .D2T1  A21, *+B15(8)         ; ref[4..7]
          STB     .D2T1  A29, *+B15(12)        ; ref[8] = ftl
          STNW    .D2T1  A16, *+B5(0)          ; ref[9..12]  = ft[0..3]
          STNW    .D2T1  A17, *+B5(4)          ; ref[13..16] = ft[4..7]
          STNW    .D2T1  A18, *+B5(8)          ; ref[17..20] = ft[8..11]
          STNW    .D2T1  A19, *+B5(12)         ; ref[21..24] = ft[12..15]
          STNW    .D2T1  A22, *+B5(16)         ; ref[25..28] = ft[15] x4
          ; Dispatch mode 3..8:
          CMPEQ   .L2    B8, 3, B0
||        CMPEQ   .L1X   B8, 4, A0
   [ B0]  B       .S1    _p8_do_ddl
||        CMPEQ   .L2    B8, 5, B1
||        CMPEQ   .L1X   B8, 6, A1
   [ A0]  B       .S2    _p8_do_ddr
||        CMPEQ   .L2    B8, 7, B2
   [ B1]  B       .S1    _p8_do_vr
   [ A1]  B       .S2    _p8_do_hd
   [ B2]  B       .S1    _p8_do_vl
          NOP     5                            ; fallthrough = mode 8 (HU)!

; ---- Mode 8 (HU): fl[0..7] + splat4(fl[7]) -> interleave_avg23_8 -> buf[0..15], buf[14..21]=f7 ----
_p8_do_hu:
          SHRU    .S2    B17, 24, B20          ; fl[7]
          PACK2   .L2    B20, B20, B20
          PACKL4  .L2    B20, B20, B20         ; f7 = splat4(fl[7])
          STW     .D2T2  B16, *+B15(4)         ; SP+4..7 = fl[0..3]
||        ADD     .L2    B15, 5, B7            ; B7 = SP + 5
          STW     .D2T2  B17, *+B15(8)         ; SP+8..11 = fl[4..7]
||        ADD     .L2    B15, 6, B9            ; B9 = SP + 6
          STW     .D2T2  B20, *+B15(12)        ; SP+12..15 = f7
          LDNW    .D2T1  *+B15(4), A16         ; src[0..3]
          LDNW    .D2T1  *+B7(0),  A17         ; src[1..4]
          LDNW    .D2T1  *+B9(0),  A18         ; src[2..5]
          LDNW    .D2T2  *+B15(8), B16         ; src[4..7]
          LDNW    .D2T2  *+B7(4),  B17         ; src[5..8]
          LDNW    .D2T2  *+B9(4),  B18         ; src[6..9]
          NOP     4
          AVGU4   .M1    A16, A17, A20         ; ev0
||        AVGU4   .M2    B16, B17, B20         ; ev1
          AVG3_PAIR A16, A17, A18, A28, A21, A24, A25, A26, B16, B17, B18, B28, B21, B24, B25, B26
          UNPKLU4 .L1    A20, A22
||        UNPKLU4 .L2    B20, B22
          UNPKLU4 .L1    A21, A23
||        UNPKLU4 .L2    B21, B23
          UNPKHU4 .L1    A20, A24
||        UNPKHU4 .L2    B20, B24
||        SHL     .S1    A23, 8, A23
||        SHL     .S2    B23, 8, B23
          UNPKHU4 .L1    A21, A25
||        UNPKHU4 .L2    B21, B25
||        OR      .S1    A22, A23, A22         ; buf[0..3] (.S so UNPKHU4 uses .L!)
||        OR      .S2    B22, B23, B22         ; buf[8..11]
          SHL     .S1    A25, 8, A25
||        SHL     .S2    B25, 8, B25
||        STW     .D2T1  A22, *+B29(0)
          OR      .L1    A24, A25, A24         ; buf[4..7]
||        OR      .L2    B24, B25, B24         ; buf[12..15]
||        STW     .D2T2  B22, *+B29(8)
          STW     .D2T1  A24, *+B29(4)
          STW     .D2T2  B24, *+B29(12)
          LDW     .D2T2  *+B15(12), B20        ; reload f7
||        ADD     .L2    B29, 14, B5           ; buf + 14 (0 offset for STNDW!)
          NOP     4
          MV      .L2    B20, B21
          STNDW   .D2T2  B21:B20, *B5          ; buf + 14
          MV      .L1X   B29, A6               ; src_ptr = buf + 0
||        MVK     .S1    2, A7                 ; src_step = +2
          BNOP    .S1    _p8_ang_store, 5

; ---- Mode 3 (DDL): avg3_u4_n(buf=B29, src=SP+13 [ft], 4), src_ptr=buf, step=+1 ----
_p8_do_ddl:
          ADD     .L2    B15, 13, B6           ; src = ft (SP+13)
||        MV      .L1X   B29, A6               ; src_ptr = buf
||        MVK     .S1    1, A7                 ; src_step = +1
          BNOP    .S1    _p8_avg3_4_and_store, 5

; ---- Mode 4 (DDR): avg3_u4_n(buf=B29, src=SP+4 [ref], 4), src_ptr=buf+7, step=-1 ----
_p8_do_ddr:
          ADD     .L2    B15, 4, B6            ; src = ref (SP+4)
||        ADD     .L1X   B29, 7, A6            ; src_ptr = buf + 7
||        MVK     .S1    -1, A7                ; src_step = -1
_p8_avg3_4_and_store:
          ; Computes 4x AVG3(B6[0..17]) -> B29[0..15], then jumps to _p8_ang_store!
          ADD     .L2    B6, 1, B7             ; B6 + 1
||        ADD     .S2    B6, 2, B9             ; B6 + 2
          LDNW    .D2T1  *+B6(0),  A16
          LDNW    .D2T1  *+B7(0),  A17
          LDNW    .D2T1  *+B9(0),  A18
          LDNW    .D2T2  *+B6(4),  B16
          LDNW    .D2T2  *+B7(4),  B17
          LDNW    .D2T2  *+B9(4),  B18
          NOP     4
          AVG3_PAIR A16, A17, A18, A28, A20, A24, A25, A26, B16, B17, B18, B28, B20, B24, B25, B26
          STW     .D2T1  A20, *+B29(0)
          STW     .D2T2  B20, *+B29(4)
          LDNW    .D2T1  *+B6(8),  A16
          LDNW    .D2T1  *+B7(8),  A17
          LDNW    .D2T1  *+B9(8),  A18
          LDNW    .D2T2  *+B6(12), B16
          LDNW    .D2T2  *+B7(12), B17
          LDNW    .D2T2  *+B9(12), B18
          NOP     4
          AVG3_PAIR A16, A17, A18, A28, A20, A24, A25, A26, B16, B17, B18, B28, B20, B24, B25, B26
          STW     .D2T1  A20, *+B29(8)
          STW     .D2T2  B20, *+B29(12)
          BNOP    .S1    _p8_ang_store, 5

; ---- Mode 6 (HD): interleave_avg23_8(buf, ref) + avg3_u4_n(buf+16, ref+8, 2), ptr=buf+14, step=-2 ----
_p8_do_hd:
          ADD     .L2    B15, 5, B7            ; SP + 5
||        ADD     .S2    B15, 6, B9            ; SP + 6
          LDNW    .D2T1  *+B15(4), A16
          LDNW    .D2T1  *+B7(0),  A17
          LDNW    .D2T1  *+B9(0),  A18
          LDNW    .D2T2  *+B15(8), B16
          LDNW    .D2T2  *+B7(4),  B17
          LDNW    .D2T2  *+B9(4),  B18
          NOP     4
          AVGU4   .M1    A16, A17, A20         ; ev0
||        AVGU4   .M2    B16, B17, B20         ; ev1
          AVG3_PAIR A16, A17, A18, A28, A21, A24, A25, A26, B16, B17, B18, B28, B21, B24, B25, B26
          UNPKLU4 .L1    A20, A22
||        UNPKLU4 .L2    B20, B22
          UNPKLU4 .L1    A21, A23
||        UNPKLU4 .L2    B21, B23
          UNPKHU4 .L1    A20, A24
||        UNPKHU4 .L2    B20, B24
||        SHL     .S1    A23, 8, A23
||        SHL     .S2    B23, 8, B23
          UNPKHU4 .L1    A21, A25
||        UNPKHU4 .L2    B21, B25
||        OR      .S1    A22, A23, A22         ; .S so UNPKHU4 uses .L!
||        OR      .S2    B22, B23, B22
          SHL     .S1    A25, 8, A25
||        SHL     .S2    B25, 8, B25
||        STW     .D2T1  A22, *+B29(0)
          OR      .L1    A24, A25, A24
||        OR      .L2    B24, B25, B24
||        STW     .D2T2  B22, *+B29(8)
          STW     .D2T1  A24, *+B29(4)
          STW     .D2T2  B24, *+B29(12)
          ; avg3_u4_n(buf+16=B29+16, ref+8=SP+12, 2)
          LDNW    .D2T1  *+B15(12), A16
          LDNW    .D2T1  *+B7(8),   A17
          LDNW    .D2T1  *+B9(8),   A18
          LDNW    .D2T2  *+B15(16), B16
          LDNW    .D2T2  *+B7(12),  B17
          LDNW    .D2T2  *+B9(12),  B18
          NOP     4
          AVG3_PAIR A16, A17, A18, A28, A20, A24, A25, A26, B16, B17, B18, B28, B20, B24, B25, B26
          STW     .D2T1  A20, *+B29(16)
          STW     .D2T2  B20, *+B29(20)
          ADD     .L1X   B29, 14, A6           ; src_ptr = buf + 14
||        MVK     .S1    -2, A7
          ; Fall through to _p8_ang_store!

; ---- Shared 8-row store from A6 (step A7) to dst (A4, stride B4), then free 72B & return ----
_p8_ang_store:
          MV      .L1X   B4, A5                ; stride
||        MVK     .S2    6, B0                 ; 8 - 2 = 6
_p8_as_lp:
          LDNDW   .D1T1  *A6++(A7), A17:A16
          NOP     4
          BDEC    .S2    _p8_as_lp, B0
          STNDW   .D1T1  A17:A16, *A4++(A5)
          NOP     4
          ADDK    .S2    72, B15
          BNOP    .S2    B3, 5

; ---- Mode 5 (VR): ev[0..10] at B29+0, od[0..10] at B29+12, off=3, step=-1 ----
_p8_do_vr:
          ADD     .L2    B15, 5, B6            ; SP + 5 (ref+1)
||        ADD     .S2    B15, 6, B7            ; SP + 6 (ref+2)
          ADD     .L2    B15, 7, B9            ; SP + 7 (ref+3)
          LDNW    .D2T1  *+B6(0), A16          ; ref[1..4]
          LDNW    .D2T1  *+B7(0), A17          ; ref[2..5]
          LDNW    .D2T1  *+B9(0), A18          ; ref[3..6]
          LDNW    .D2T2  *+B6(4), B16          ; ref[5..8]
          LDNW    .D2T2  *+B7(4), B17          ; ref[6..9]
          LDNW    .D2T2  *+B9(4), B18          ; ref[7..10]
          NOP     4
          AVG3_PAIR A16, A17, A18, A28, A20, A24, A25, A26, B16, B17, B18, B28, B20, B24, B25, B26
          PACKH4  .L2X   B20, A20, B22         ; [?, ev2, ev1, ev0] (.L2 only!)
          PACKL4  .L2X   B20, A20, B23         ; [?, od2, od1, od0] (.L2 only!)
||        STW     .D2T2  B22, *+B29(0)         ; ev[0..2]
          STW     .D2T2  B23, *+B29(12)        ; od[0..2]
||        ADD     .L2    B29, 3, B5            ; B5 = B29 + 3 (ev+3, ev+7, od+3, od+7 all mod 4!)
          LDNW    .D2T1  *+B9(4),  A16         ; ref[7..10]
          LDNW    .D2T1  *+B15(12), A17        ; ref[8..11]
          LDNW    .D2T1  *+B6(8),  A18         ; ref[9..12]
          LDNW    .D2T2  *+B9(8),  B16         ; ref[11..14]
          LDNW    .D2T2  *+B15(16), B17        ; ref[12..15]
          LDNW    .D2T2  *+B6(12), B18         ; ref[13..16]
          NOP     4
          AVGU4   .M1    A17, A18, A22         ; ev[3..6]
||        AVGU4   .M2    B17, B18, B22         ; ev[7..10]
          AVG3_PAIR A16, A17, A18, A28, A20, A24, A25, A26, B16, B17, B18, B28, B20, B24, B25, B26
          STNW    .D2T1  A22, *+B5(0)          ; ev[3..6]  = B29+3
          STNW    .D2T2  B22, *+B5(4)          ; ev[7..10] = B29+7
          STNW    .D2T1  A20, *+B5(12)         ; od[3..6]  = B29+15
          STNW    .D2T2  B20, *+B5(16)         ; od[7..10] = B29+19
          MV      .L1X   B5, A6                ; ev + 3
||        ADD     .L2    B5, 12, B6            ; od + 3
||        MVK     .S1    -1, A7                ; step = -1
||        MVK     .S2    -1, B7
          BNOP    .S1    _p8_evod_store, 5

; ---- Mode 7 (VL): ev[0..10] at B29+0, od[0..11] at B29+12, off=0, step=+1 ----
_p8_do_vl:
          ADD     .L2    B15, 13, B6           ; ft + 0 = SP + 13
||        ADD     .S2    B15, 14, B7           ; ft + 1 = SP + 14
          ADD     .L2    B15, 15, B9           ; ft + 2 = SP + 15
          LDNW    .D2T1  *+B6(0), A16          ; ft[0..3]
          LDNW    .D2T1  *+B7(0), A17          ; ft[1..4]
          LDNW    .D2T1  *+B9(0), A18          ; ft[2..5]
          LDNW    .D2T2  *+B6(4), B16          ; ft[4..7]
          LDNW    .D2T2  *+B7(4), B17          ; ft[5..8]
          LDNW    .D2T2  *+B9(4), B18          ; ft[6..9]
          NOP     4
          AVGU4   .M1    A16, A17, A22         ; ev[0..3]
||        AVGU4   .M2    B16, B17, B22         ; ev[4..7]
          AVG3_PAIR A16, A17, A18, A28, A20, A24, A25, A26, B16, B17, B18, B28, B20, B24, B25, B26
          STW     .D2T1  A22, *+B29(0)         ; ev[0..3]
          STW     .D2T2  B22, *+B29(4)         ; ev[4..7]
          STW     .D2T1  A20, *+B29(12)        ; od[0..3]
          STW     .D2T2  B20, *+B29(16)        ; od[4..7]
          LDNW    .D2T2  *+B15(20), B16        ; ft[7..10] = SP+20 (mod 4!)
          LDNW    .D2T1  *+B6(8),   A16        ; ft[8..11] = SP+21
          LDNW    .D2T1  *+B7(8),   A17        ; ft[9..12] = SP+22
          LDNW    .D2T1  *+B9(8),   A18        ; ft[10..13] = SP+23
          NOP     4
          AVGU4   .M2X   B16, A16, B22         ; ev[7..10]
||        ADD     .L2    B29, 7, B5            ; B29 + 7 (0 offset for STNW!)
          AVG3_A  A16, A17, A18, A28, A20, A24, A25, A26
          STNW    .D2T2  B22, *B5              ; ev[7..10]
          STW     .D2T1  A20, *+B29(20)        ; od[8..11]
          MV      .L1X   B29, A6               ; ev + 0
||        ADD     .L2    B29, 12, B6           ; od + 0
||        MVK     .S1    1, A7                 ; step = +1
||        MVK     .S2    1, B7

; ---- Shared 4-pair store (VR & VL): stores 8 rows alternating ev(A6) and od(B6) ----
_p8_evod_store:
          MV      .L1X   B4, A5                ; stride
||        MVK     .S2    2, B0                 ; 4 - 2 = 2
_p8_eo_lp:
          LDNDW   .D1T1  *A6++(A7), A17:A16
          LDNDW   .D2T2  *B6++(B7), B17:B16
          NOP     4
          BDEC    .S2    _p8_eo_lp, B0
          STNDW   .D1T1  A17:A16, *A4++(A5)
          STNDW   .D1T2  B17:B16, *A4++(A5)
          NOP     3
          ADDK    .S2    72, B15
          BNOP    .S2    B3, 5

        .sect   ".const"
        .align 4
_p8_jtab:
        .word _p8_m0
        .word _p8_m1
        .word _p8_m2
        .word _p8_m3
        .word _p8_m4
        .word _p8_m5
        .word _p8_m6
        .word _p8_m7
        .word _p8_m8
        .word _p8_def

; =============================================================================
; void c64avc_reconstruct_intra_mb(c64avc_dec_t *dec [A4], c64avc_mb_t *mb [B4],
;                                  uint32_t mb_x [A6], uint32_t mb_y [B6])
;
; Tightly VLIW-scheduled C64x assembly:
;   - Eliminates _load_left_col completely (uses _c64avc_intra_pred_4x4_strided
;     for I_4x4, 2-loads/cycle burst strided loaders for I_8x8 / I_16x16 / Chroma).
;   - Zero stack reloads inside I_4x4, I_16x16, and Chroma inner loops.
; Links into .c64avc_intra_cold (SDRAM, 32 KB L2 cache).
; All struct offsets are verified by compile-time assertions in c64avc_intra.c.
; =============================================================================
        .sect   ".c64avc_hot:_c64avc_reconstruct_intra_mb"
        .clink
_c64avc_reconstruct_intra_mb:
          LDBU    .D2T2  *+B4(6), B0           ; t0: mb->mb_type (lands t5)
||        MVK     .S1    15552, A3             ; t0: offsetof(dec, scr)
          ADD     .L1    A4, A3, A3            ; t1: &dec->scr
||        MVK     .S1    14185, A9             ; t1: offsetof(dec, cur_cip)
          LDW     .D1T1  *A3, A5               ; t2: A5 = scr (lands t7)
||        ADD     .L1    A4, A9, A9            ; t2: &dec->cur_cip
||        SHL     .S1    A6, 4, A7             ; t2: mb_x16 = mb_x * 16
          LDBU    .D1T1  *A9, A16              ; t3: cur_cip (lands t8)
||        ADD     .L1    A9, 1, A9             ; t3: &dec->cur_slice_id (dec+14186)
          LDHU    .D1T1  *+A9(0), A17          ; t4: cur_slice_id (lands t9)
||        SHL     .S1    A6, 5, A23            ; t4: mb_x * 32
          LDHU    .D1T1  *+A9(4), A18          ; t5: cur_mb_w (dec+14190, lands t10)
||        CMPEQ   .L2    B0, 3, B1             ; t5: mb_type == MB_I_PCM (3)?
   [ B1]  B       .S2    B3                    ; t6: early return for I_PCM! (0 cycles if !B1)
|| [!B1]  SUBAW   .D2    B15, 24, B15          ; t6: alloc 96B (SP+0..95)
||        ADD     .L1    A23, A7, A23          ; t6: mb_x * 48
||        MVK     .S1    1284, A8              ; t6: offsetof(dec, intra_top_uv)
   [!B1]  STDW    .D2T1  A11:A10, *+B15[6]     ; t7: SP+48 (A5=scr landed!)
||        ADD     .L1    A4, A8, A8            ; t7: &dec->intra_top_uv[0]
||        MVKL    .S2    20480, B7             ; t7: offsetof(scr, row_uv)
   [!B1]  STDW    .D2T2  B11:B10, *+B15[9]     ; t8: SP+72 (A16=cur_cip landed!)
||        MVKH    .S2    20480, B7
||        ADD     .L1    A8, A7, A8            ; t8: top_uv = &dec->intra_top_uv[mb_x16]
   [!B1]  STDW    .D2T1  A13:A12, *+B15[7]     ; t9: SP+56 (A17 landed!)
||        ADD     .L2X   A5, B7, B8            ; t9: &scr->row_uv[0][0]
||        CMPEQ   .L1    A16, 0, A16           ; t9: A16 = !cip (0 or 1)
   [!B1]  STDW    .D2T2  B13:B12, *+B15[10]    ; t10: SP+80 (A18 landed!)
||        ADD     .L2X   B8, A7, B8            ; t10: mb_uv_dst
||        MVKL    .S2    56368, B16            ; t10: offsetof(scr, next_top)
||        MVK     .S1    10244, A24            ; t10: offsetof(dec, top_mb)
   [!B1]  STDW    .D2T1  A15:A14, *+B15[8]     ; t11: SP+64 (5th delay slot of [B1] B B3!)
||        MVKH    .S2    56368, B16
||        ADD     .L1    A4, A24, A24          ; t11: &dec->top_mb[0]
          ; Only non-I_PCM reaches here!
          STW     .D2T2  B3, *+B15[10]         ; SP+40 = B3
||        MV      .L1    A4, A14               ; A14 = dec
||        MV      .L2    B4, B11               ; B11 = mb
||        ADD     .S1    A4, 4, A12            ; &dec->intra_top_y[0]
          ADD     .L1    A5, A7, A11           ; A11 = mb_y_dst
||        ADD     .S1    A12, A7, A12          ; A12 = intra_top_y
||        ADD     .L2X   A5, B16, B16          ; &scr->next_top[0]
||        STW     .D2T2  B8, *+B15[5]          ; SP+20 = mb_uv_dst
          ADD     .L1    A24, A23, A24         ; A24 = &dec->top_mb[mb_x] (SP+4..19 reserved for left_buf!)
||        ADD     .L2X   B16, A23, B16         ; &scr->next_top[mb_x]
          STW     .D2T1  A12, *+B15[6]         ; SP+24 = intra_top_y
||        CMPEQ   .L1    A6, 0, A1             ; mb_x == 0
||        CMPEQ   .L2    B6, 0, B1             ; mb_y == 0
||        ADDK    .S2    -48, B16              ; B16 = &scr->next_top[mb_x - 1]
          STW     .D2T1  A8, *+B15[7]          ; SP+28 = top_uv
||        OR      .L1X   A1, B1, A1            ; A1 != 0 iff mb_x==0 || mb_y==0
||        MV      .S1    A6, A0                ; A0 = mb_x > 0
||        MV      .S2    B6, B2                ; B2 = mb_y > 0
||        MV      .L2X   A8, B5                ; B5 = top_uv
          ; Issue ALL neighbor + tl loads in parallel!
          MVK     .S1    128, A20
||        MVK     .S2    128, B21
||        ZERO    .L2    B13                   ; B13 = 0 (mb_avail_flags)
||        ADD     .L1    A6, 1, A25            ; mb_x + 1
   [!A1]  LDBU    .D1T1  *-A12(1), A20         ; tl_y (lands +5)
|| [ A0]  LDW     .D2T2  *+B16[10], B17        ; left flags (lands +5)
||        MVK     .S1    128, A21
||        CMPLTU  .L1    A25, A18, A2          ; mb_x + 1 < cur_mb_w?
   [!A1]  LDBU    .D2T2  *-B5(1), B21          ; tl_cr (lands +6)
|| [ B2]  LDW     .D1T1  *+A24[10], A19        ; top flags (lands +6)
|| [!B2]  ZERO    .L1    A2                    ; A2 = (mb_y > 0 && mb_x + 1 < cur_mb_w)
   [ A0]  LDHU    .D2T2  *+B16(44), B18        ; left slice_id (lands +5)
|| [ B2]  LDHU    .D1T1  *+A24(44), A26        ; top slice_id (lands +5)
||        ADDK    .S1    -48, A24              ; A24 = &dec->top_mb[mb_x - 1]
   [!A1]  LDBU    .D2T2  *-B5(2), B20          ; tl_cb (lands +5, T2!)
|| [!A1]  LDW     .D1T1  *+A24[10], A27        ; tl flags (lands +5)
|| [ A1]  MVK     .S2    128, B20
   [!A1]  LDHU    .D1T1  *+A24(44), A28        ; tl slice_id (lands +5)
          ADDK    .S1    96, A24               ; A24 = &dec->top_mb[mb_x + 1]
||        EXTU    .S2    B17, 30, 31, B17      ; left is_intra (B17 landed!)
   [ A2]  LDW     .D1T1  *+A24[10], A29        ; tr flags (lands +5)
||        EXTU    .S1    A19, 30, 31, A19      ; top is_intra (A19 landed!)
   [ A2]  LDHU    .D1T1  *+A24(44), A30        ; tr slice_id (lands +5)
||        CMPEQ   .L2X   B18, A17, B18         ; left sid == cur_sid (B18 landed!)
||        CMPEQ   .L1    A26, A17, A26         ; top sid == cur_sid (A26 landed!)
          OR      .L2X   B17, A16, B17         ; left: (!cip)|intra
||        OR      .L1    A19, A16, A19         ; top: (!cip)|intra
          AND     .L2    B17, B18, B17         ; ok_left
||        AND     .L1    A19, A26, A19         ; ok_top
||        SHL     .S2    B20, 8, B20           ; tl_cb << 8 (B20 landed!)
          SHL     .S2    B21, 16, B21          ; tl_cr << 16
||        SHL     .S1    A19, 1, A19           ; ok_top << 1
|| [ A0]  MV      .L2    B17, B13              ; bit 0 = mb_avail_left
          EXTU    .S1    A27, 30, 31, A27      ; tl is_intra (A27 landed!)
||        CMPEQ   .L1    A28, A17, A28         ; tl sid == cur_sid (A28 landed!)
||        OR      .L2    B20, B21, B20         ; (tl_cb<<8) | (tl_cr<<16)
|| [ B2]  OR      .S2X   B13, A19, B13         ; bit 1 = mb_avail_top
          OR      .L1    A27, A16, A27
||        OR      .S1X   A20, B20, A20         ; tl_word = tl_y | (tl_cb<<8) | (tl_cr<<16)
||        EXTU    .S2    B0, 0, 0, B0          ; (keep B0)
          AND     .L1    A27, A28, A27         ; ok_tl
||        STW     .D2T1  A20, *+B15[8]         ; SP+32 = tl_word
||        EXTU    .S1    A29, 30, 31, A29      ; tr is_intra (A29 landed!)
          SHL     .S1    A27, 2, A27           ; ok_tl << 2
||        CMPEQ   .L1    A30, A17, A30         ; tr sid == cur_sid (A30 landed!)
||        OR      .L2    B13, 0, B13           ; (nop)
          OR      .L1    A29, A16, A29         ; tr: (!cip)|intra
|| [!A1]  OR      .L2X   B13, A27, B13         ; bit 2 = mb_avail_tl
          AND     .L1    A29, A30, A29         ; ok_tr
||        CMPEQ   .L2    B0, 0, B1             ; MB_I_4x4?
          SHL     .S1    A29, 3, A29           ; ok_tr << 3
||        CMPEQ   .L1X   B0, 1, A1             ; MB_I_8x8?
||        CMPEQ   .L2    B0, 2, B2             ; MB_I_16x16?
   [ A2]  OR      .L2X   B13, A29, B13         ; bit 3 = mb_avail_tr
|| [!B1]  B       .S1    _rec_non_i4           ; fall straight through for I_4x4 (0 branch cyc!)
          ; Delay slots for [!B1] B _rec_non_i4 (also start I_4x4 loads cleanly!):
   [ B1]  MVK     .S1    15592, A3             ; offsetof(dec, scale4x4[0])
|| [ B1]  MVK     .S2    164, B5               ; offsetof(mb, cbf_y)
   [ B1]  ADD     .L1    A14, A3, A3
|| [ B1]  ADD     .L2    B11, B5, B5
   [ B1]  LDW     .D1T1  *A3, A13              ; A13 = dec->scale4x4[0] (lands +5)
|| [ B1]  LDHU    .D2T2  *B5, B6               ; B6 = mb->cbf_y (lands +5)
   [ B1]  LDBU    .D2T2  *+B11(16), B10        ; B10 = mb->qp_y (lands +6)
|| [ B1]  ZERO    .L2    B12                   ; scan = 0
          NOP                                  ; 5th slot of [!B1] B _rec_non_i4!

; =============================================================================
; Luma Path A: MB_I_4x4 (16 blocks in H.264 8x8-quadrant scan order)
; Tightly scheduled: ~17 cycles setup + 6-9 cyc post-pred per 4x4 block!
; =============================================================================
          NOP     2                            ; B6, A13 landed!
          SHL     .S2    B6, 16, B6
          OR      .L2    B13, B6, B13          ; B13 = mb_avail_flags | (cbf_y << 16)

_rec_i4_lp:
          ; t0..t14: compute blk4(A10), blk_dst(A15), mode(B8), avail_flags(B6), top_ptr(A6), tl_px(A8)!
          EXTU    .S2    B12, 30, 31, B4       ; t0: bit 1 of scan
||        AND     .L2    B12, 9, B5            ; t0: bits 3,0 of scan
||        MVKL    .S1    0x00005750, A16       ; t0: avail_tr mask (by>0)
          EXTU    .S2    B12, 29, 31, B6       ; t1: bit 2 of scan
          SHL     .S2    B4, 2, B4             ; t2: bit1 -> bit2
||        ADD     .L2    B6, B6, B6            ; t2: bit2 -> bit1
          OR      .L2    B5, B4, B5            ; t3
          OR      .L2    B5, B6, B5            ; t4: B5 = blk4 (0..15)
          MV      .L1X   B5, A10               ; t5: A10 = blk4 (survives pred_4x4_strided!)
||        AND     .S1X   B5, 3, A3             ; t5: blk4_x
||        SHRU    .S2    B5, 2, B7             ; t5: blk4_y (0..3)
||        ADD     .L2    B11, B5, B8           ; t5: mb + blk4
          LDB     .D2T2  *+B8(19), B8          ; t6: B8 = mode (lands t11)
||        SHL     .S1    A3, 2, A3             ; t6: A3 = bx (0,4,8,12)
||        SHL     .S2    B7, 12, B9            ; t6: blk4_y * 4096
||        MV      .L2    B7, B0                ; t6: B0 = (by > 0)
          SHL     .S2    B7, 10, B7            ; t7: blk4_y * 1024
          ADD     .L2    B9, B7, B9            ; t8: by * 1280
||        ADD     .L1    A11, A3, A15          ; t8: mb_y_dst + bx
||        EXTU    .S2    B13, 30, 31, B7       ; t8: mb_avail_top (bit 1)
||        MV      .S1    A3, A0                ; t8: A0 = (bx > 0)
          ADD     .S1X   A15, B9, A15          ; t9: A15 = blk_dst
||        AND     .L2    B13, 1, B4            ; t9: mb_avail_left (bit 0)
||        EXTU    .S2    B13, 28, 31, B9       ; t9: mb_avail_tr (bit 3)
||        CMPEQ   .L1    A3, 12, A1            ; t9: bx == 12?
          MV      .L2X   A16, B6               ; t10: 0x5750
|| [!B0]  MV      .L1X   B7, A5                ; t10: avail_top = mb_avail_top
|| [ B0]  MVK     .S1    1, A5                 ; t10: if by>0: avail_top = 1
|| [ A0]  MVK     .S2    1, B4                 ; t10: if bx>0: avail_left = 1
          SHRU    .S2    B6, B5, B6            ; t11: 0x5750 >> blk4 (B8=mode landed!)
||        MVK     .S1    -1280, A7             ; t11: -1280
|| [ B0]  ZERO    .L1    A1                    ; t11: only bx==12 when by==0
||        MV      .L2    B4, B1                ; t11: B1 = avail_left
   [ B0]  AND     .L2    B6, 1, B6             ; t12: tr_by_gt0
|| [!B0]  MV      .S2    B7, B6                ; t12: if by==0: mb_avail_top
|| [!B0]  ADD     .L1    A12, A3, A6           ; t12: intra_top_y + bx
|| [ B0]  ADD     .S1    A15, A7, A6           ; t12: if by>0: blk_dst - 1280
   [ A1]  MV      .L2    B9, B6                ; t13: if by==0 && bx==12: mb_avail_tr
||        MV      .L1    A5, A2                ; t13: A2 = avail_top
||        SUB     .S1    A6, 1, A9             ; t13: tl_addr = top_ptr_raw - 1!! (WORKS FOR BOTH by==0 AND by>0!!)
          SHL     .S2    B6, 2, B6             ; t14: avail_tr << 2
||        ADD     .L2    B4, B4, B4            ; t14: avail_left << 1
|| [!A2]  ZERO    .L1    A6                    ; t14: top_ptr = NULL if !avail_top
||        OR      .S1X   A0, B0, A1            ; t14: A1 = (bx > 0 || by > 0)
          OR      .L2    B6, B4, B6            ; t15
|| [ B0]  MV      .L1X   B1, A2                ; t15: if by>0: A2 = avail_left (else A2 = avail_top)
|| [!B0]  ZERO    .S1    A0                    ; t15: A0 != 0 iff by>0 && bx>0
          OR      .L2X   B6, A5, B6            ; t16: B6 = avail_flags!
|| [ A0]  MVK     .S1    1, A2                 ; t16: if by>0 && bx>0: A2 = 1
|| [!A1]  LDW     .D2T1  *+B15[8], A8          ; t16: bx==0 && by==0 -> tl_word (lands t21)
   [!A1]  ZERO    .L1    A2                    ; t17: suppress *A9 load if bx==0 && by==0
   [ A2]  LDBU    .D1T1  *A9, A8               ; t18: load tl_px (lands t23)
|| [!A2]  MVK     .S1    128, A17              ; t18: default 128
          CALL    .S1    _c64avc_intra_pred_4x4_strided ; t19 (enters t25!)
          ADDKPC  .S2    _rec_i4_pred_ret, B3, 0        ; t20 (slot 1)
||        MV      .L1    A15, A4               ; t20: blk_dst
          MVK     .S2    1280, B4              ; t21 (slot 2): stride = 1280
|| [ A2]  ZERO    .L1    A1                    ; t21: clear A1 if A2 loaded A8
          NOP                                  ; t22 (slot 3)
   [ A1]  MV      .L1    A17, A8               ; t23 (slot 4): A8=128 iff (bx|by)!=0 && !A2 (LDBU landed!)
          EXTU    .S1    A8, 24, 24, A8        ; t24 (slot 5): mask byte 0!

_rec_i4_pred_ret:
          ; 3-way dispatch: has_ac (CALL idct) / !has_ac && scan<16 (B _rec_i4_lp) / done (_rec_chroma)!
          SHRU    .S2    B13, 16, B4           ; t0: cbf_y
||        MV      .L2X   A10, B5               ; t0: blk4
||        SHL     .S1    A10, 5, A6            ; t0: blk4 * 32
          SHRU    .S2    B4, B5, B4            ; t1: cbf_y >> blk4
||        ADD     .L1X   A6, B11, A6           ; t1: mb + blk4*32
||        ADD     .L2    B12, 1, B12           ; t1: scan++
          MVK     .S1    220, A5               ; t2: 220 (on A-side!)
||        CMPLTU  .L2    B12, 16, B1           ; t2: more = (scan < 16)
||        AND     .S2    B4, 1, B0             ; t2: B0 = has_ac
   [ B0]  CALL    .S1    _c64avc_iq_idct_4x4_add ; t3: if has_ac -> enters t9!
|| [ B0]  ZERO    .L2    B1                    ; t3: suppress t4 loop branch if has_ac
||        ADD     .L1    A6, A5, A6            ; t3: mb->coeff_y[blk4]
   [ B1]  B       .S1    _rec_i4_lp            ; t4: if !has_ac && scan<16 -> loops at t10!
          ADDKPC  .S2    _rec_i4_after_idct, B3, 1 ; t5..t6 (2 cyc: t4..t6 = 3 slots for CALL!)
   [ B0]  MV      .L1    A15, A4               ; t7 (slot 4 of CALL): blk_dst
|| [ B0]  MVK     .S2    1280, B4              ; t7: stride
|| [ B0]  MV      .L2    B10, B6               ; t7: qp_y
|| [ B0]  MV      .S1    A13, A8               ; t7: scale4x4[0]
   [ B0]  ZERO    .L2    B8                    ; t8 (slot 5 of CALL): has_dc = 0
|| [ B0]  ZERO    .L1    A10                   ; t8: dc_val = 0
          NOP                                  ; t9 (ONLY if !B0! slot 5 of B _rec_i4_lp -> t10!)
          ; Falls through ONLY when !B0 && !B1 (scan==16 && !has_ac)!
          BNOP    .S1    _rec_chroma, 5

_rec_i4_after_idct:
          CMPLTU  .L2    B12, 16, B0
   [ B0]  B       .S1    _rec_i4_lp
          NOP     5
          BNOP    .S1    _rec_chroma, 5

; ---- Non-I_4x4 dispatch (A1 = MB_I_8x8, B2 = MB_I_16x16) ----
_rec_non_i4:
   [ A1]  B       .S1    _rec_i8x8
   [ B2]  B       .S2    _rec_i16x16
          NOP     5
          BNOP    .S1    _rec_chroma, 5

; =============================================================================
; Luma Path B: MB_I_8x8 (4 blocks: blk8 = 0..3 stored at SP+36)
; =============================================================================
_rec_i8x8:
          MVK     .S1    15616, A3             ; offsetof(dec, scale8x8[0])
          ADD     .L1    A14, A3, A3
          LDW     .D1T1  *A3, A13              ; A13 = dec->scale8x8[0]
          LDBU    .D2T2  *+B11(14), B4         ; mb->cbp_luma (lands +5)
          ZERO    .L2    B5                    ; blk8 = 0
          STW     .D2T2  B5, *+B15[9]          ; SP+36 = blk8 = 0
          NOP     2                            ; B4 landed!
          SHL     .S2    B4, 16, B4
          OR      .L2    B13, B4, B13          ; B13 = mb_avail_flags | (cbp_luma << 16)

_rec_i8_lp:
          LDW     .D2T2  *+B15[9], B5          ; blk8 (0..3, lands +5)
          LDW     .D2T1  *+B15[6], A16         ; intra_top_y (lands +6)
          NOP     4                            ; B5 landed!
          AND     .L2    B5, 1, B6             ; blk8 & 1
||        SHRU    .S2    B5, 1, B7             ; blk8 >> 1
          SHL     .S2    B6, 3, B8             ; bx = (blk8 & 1) * 8
||        MVK     .S1    10240, A5             ; 8 * 1280
          MV      .L1X   B7, A0                ; by > 0?
||        ADD     .L2    B6, B6, B9            ; (blk8 & 1) * 2
||        SHL     .S2    B7, 3, B16            ; (blk8 >> 1) * 8
          ADD     .L1X   A11, B8, A15          ; mb_y_dst + bx
||        ADD     .L2    B16, B9, B9           ; mode_idx = (blk8>>1)*8 + (blk8&1)*2
   [ A0]  ADD     .L1    A15, A5, A15          ; A15 = blk_dst
||        ADD     .L2    B11, B9, B9
          LDB     .D2T2  *+B9(19), B8          ; B8 = mode (lands +5)
||        EXTU    .S2    B13, 30, 31, B17      ; mb_avail_top
||        AND     .L2    B13, 1, B18           ; mb_avail_left
          EXTU    .S2    B13, 29, 31, B19      ; mb_avail_tl
|| [!A0]  MV      .L1X   B17, A10              ; avail_top
|| [ A0]  MVK     .S1    1, A10
||        MV      .L2    B18, B10              ; avail_left
          EXTU    .S2    B13, 28, 31, B20      ; mb_avail_tr
||        MV      .D2    B6, B0                ; blk8 & 1 != 0?
||        CMPEQ   .L1X   B5, 2, A1
||        CMPEQ   .L2    B5, 1, B1
   [ B0]  MVK     .S2    1, B10                ; if blk8 & 1: avail_left = 1
||        CMPEQ   .L2    B5, 3, B2
||        MV      .L1X   B19, A12              ; blk8 == 0: mb_avail_tl
   [ B1]  MV      .L1X   B17, A12              ; blk8 == 1: mb_avail_top
||        MV      .L2    B17, B12              ; blk8 == 0: mb_avail_top
   [ A1]  MV      .L1X   B18, A12              ; blk8 == 2: mb_avail_left
|| [ B1]  MV      .L2    B20, B12              ; blk8 == 1: mb_avail_tr
   [ B2]  MVK     .S1    1, A12                ; blk8 == 3: 1
|| [ A1]  MVK     .S2    1, B12                ; blk8 == 2: 1
||        MV      .L1X   B6, A17               ; blk8 & 1 on A
   [ B2]  ZERO    .L2    B12                   ; blk8 == 3: 0
||        SHL     .S1    A17, 3, A17           ; A17 = bx (0 or 8)
||        MV      .L1    A10, A2               ; avail_top != 0?
||        MVK     .S2    -1280, B21            ; (temp)
          MVK     .S1    -1280, A7
||        CMPEQ   .L2    B5, 0, B0             ; blk8 == 0?
   [!A0]  ADD     .L1    A16, A17, A6          ; intra_top_y + bx
|| [ A0]  ADD     .S1    A15, A7, A6           ; if by > 0: blk_dst - 1280
   [!A2]  ZERO    .L1    A6                    ; if !avail_top: NULL
||        MVK     .S1    -1281, A9
||        MV      .D1    A12, A2               ; avail_tl != 0?
   [!B1]  ADD     .L1    A15, A9, A9           ; blk_dst - 1281
|| [ B1]  ADD     .S1    A16, 7, A9            ; if blk8 == 1: &intra_top_y[7]
   [ B0]  LDW     .D2T1  *+B15[8], A8          ; blk8 == 0 -> byte 0 = tl_y
|| [ B0]  ZERO    .L1    A2                    ; suppress *A9 load if blk8 == 0
   [ A2]  LDBU    .D1T1  *A9, A8               ; blk8 != 0 && avail_tl -> load tl_px
||        OR      .L1X   A2, B0, A1            ; A1 != 0 iff blk8==0 || avail_tl
||        MV      .L2    B10, B2               ; avail_left != 0?
   [!B2]  BNOP    .S1    _rec_i8_no_left, 5
          ; ---- Burst 8-byte strided left column load (13 cycles total vs 88!) ----
          SUB     .L1    A15, 1, A3            ; row 0: blk_dst - 1
||        MVK     .S1    1280, A5
||        MVK     .S2    2560, B4              ; 2 * stride
          ADD     .L1    A3, A5, A17           ; row 1: blk_dst - 1 + 1280
||        MVK     .S1    2560, A5              ; 2 * stride on A
          MV      .L2X   A17, B5               ; B5 = row 1
          LDBU    .D1T1  *A3++[A5], A17        ; row 0 (lands +5)
||        LDBU    .D2T2  *B5++[B4], B17        ; row 1 (lands +5)
          LDBU    .D1T1  *A3++[A5], A18        ; row 2 (lands +6)
||        LDBU    .D2T2  *B5++[B4], B18        ; row 3 (lands +6)
          LDBU    .D1T1  *A3++[A5], A19        ; row 4 (lands +7)
||        LDBU    .D2T2  *B5++[B4], B19        ; row 5 (lands +7)
          LDBU    .D1T1  *A3++[A5], A20        ; row 6 (lands +8)
||        LDBU    .D2T2  *B5++[B4], B20        ; row 7 (lands +8)
          NOP     2                            ; A17, B17 landed!
          STB     .D2T1  A17, *+B15(4)         ; SP+4..11 (never SP+0: TI COFF ABI free word!)
||        ADD     .L2    B15, 4, B6            ; left_ptr = SP+4
          STB     .D2T2  B17, *+B15(5)
          STB     .D2T1  A18, *+B15(6)
          STB     .D2T2  B18, *+B15(7)
          STB     .D2T1  A19, *+B15(8)
          STB     .D2T2  B19, *+B15(9)
          STB     .D2T1  A20, *+B15(10)
          STB     .D2T2  B20, *+B15(11)
          BNOP    .S1    _rec_i8_call_pred, 5

_rec_i8_no_left:
          ZERO    .L2    B6                    ; left_ptr = NULL
_rec_i8_call_pred:
   [!A1]  MVK     .S1    128, A8               ; else tl_px = 128
          CALL    .S1    _c64avc_intra_pred_8x8
          ADDKPC  .S2    _rec_i8_pred_ret, B3, 2
          MV      .L1    A15, A4               ; blk_dst
||        MVK     .S2    1280, B4              ; stride
          EXTU    .S1    A8, 24, 24, A8        ; mask byte 0 (slot 5!)
_rec_i8_pred_ret:
          LDW     .D2T2  *+B15[9], B5          ; blk8 (lands +5)
          SHRU    .S2    B13, 16, B4           ; cbp_luma
          NOP     3                            ; B5 landed!
          SHRU    .S2    B4, B5, B4
          AND     .L2    B4, 1, B0             ; cbp_luma & (1 << blk8)?
   [!B0]  BNOP    .S2    _rec_i8_next, 5
          SHL     .S2    B5, 7, B7             ; blk8 * 128
||        MVK     .S1    220, A7
          ADD     .L2    B11, B7, B7           ; mb + blk8*128
||        LDBU    .D2T2  *+B11(16), B6         ; qp_y (lands +5)
          ADD     .L1X   A7, B7, A6            ; c8 = mb + 220 + blk8*128
          CALL    .S1    _c64avc_iq_idct_8x8_add
          ADDKPC  .S2    _rec_i8_next, B3, 2
          MV      .L1    A15, A4               ; blk_dst
||        MVK     .S2    1280, B4              ; stride
||        MV      .S1    A13, A8               ; scale8x8[0]
          NOP                                  ; slot 5 (B6 landed!)
_rec_i8_next:
          LDW     .D2T2  *+B15[9], B5
          NOP     4
          ADD     .L2    B5, 1, B5
          STW     .D2T2  B5, *+B15[9]
          CMPLTU  .L2    B5, 4, B0
   [ B0]  BNOP    .S1    _rec_i8_lp, 5
          BNOP    .S1    _rec_chroma, 5

; =============================================================================
; Luma Path C: MB_I_16x16
; =============================================================================
_rec_i16x16:
          AND     .L2    B13, 1, B0            ; mb_avail_left
||        EXTU    .S2    B13, 30, 31, B4       ; mb_avail_top
          MV      .L1X   B4, A10               ; A10 = mb_avail_top
||        MV      .L2    B0, B10               ; B10 = mb_avail_left
   [!B0]  BNOP    .S1    _rec_i16_no_left, 5
          ; ---- Burst 16-byte strided left column load (2x LDBU/cyc -> ~24 cyc vs 176!) ----
          SUB     .L1    A11, 1, A3            ; row 0: mb_y_dst - 1
||        MVK     .S1    1280, A5
||        MVK     .S2    2560, B4              ; 2 * stride
          ADD     .L1    A3, A5, A17           ; row 1: mb_y_dst - 1 + 1280
||        MVK     .S1    2560, A5              ; 2 * stride
||        ADD     .S2    B15, 5, B9            ; B9 = dst_odd  = SP+5
          MV      .L2X   A17, B5               ; B5 = row 1
||        ADD     .L1X   4, B15, A9            ; A9 = dst_even = SP+4 (never SP+0!)
||        MVK     .S2    0, B0                 ; 2 - 2 = 0
_rec_i16_llp:
          LDBU    .D1T1  *A3++[A5], A17        ; row 0
||        LDBU    .D2T2  *B5++[B4], B17        ; row 1
          LDBU    .D1T1  *A3++[A5], A18        ; row 2
||        LDBU    .D2T2  *B5++[B4], B18        ; row 3
          LDBU    .D1T1  *A3++[A5], A19        ; row 4
||        LDBU    .D2T2  *B5++[B4], B19        ; row 5
          LDBU    .D1T1  *A3++[A5], A20        ; row 6
||        LDBU    .D2T2  *B5++[B4], B20        ; row 7
          NOP                                  ; wait for row 0/1
          STB     .D1T1  A17, *A9++[2]         ; slot 0
||        STB     .D2T2  B17, *B9++[2]
||        BDEC    .S2    _rec_i16_llp, B0      ; (5 delay slots!)
          STB     .D1T1  A18, *A9++[2]         ; slot 1
||        STB     .D2T2  B18, *B9++[2]
          STB     .D1T1  A19, *A9++[2]         ; slot 2
||        STB     .D2T2  B19, *B9++[2]
          STB     .D1T1  A20, *A9++[2]         ; slot 3
||        STB     .D2T2  B20, *B9++[2]
          NOP     2                            ; slots 4..5
          ADD     .L2    B15, 4, B6            ; left_ptr = SP+4
          BNOP    .S1    _rec_i16_pred, 5

_rec_i16_no_left:
          ZERO    .L2    B6                    ; left_ptr = NULL
_rec_i16_pred:
          LDW     .D2T1  *+B15[8], A8          ; byte 0 = tl_y
          LDBU    .D2T2  *+B11(11), B8         ; mb->i16_pred_mode
          LDW     .D2T1  *+B15[6], A6          ; intra_top_y
          MV      .L1    A10, A0               ; avail_top
          NOP     3
          EXTU    .S1    A8, 24, 24, A8        ; mask tl_y
|| [!A0]  ZERO    .L1    A6                    ; if !mb_avail_top: NULL
          CALL    .S1    _c64avc_intra_pred_16x16
          ADDKPC  .S2    _rec_i16_pred_ret, B3, 3
          MV      .L1    A11, A4               ; mb_y_dst
||        MVK     .S2    1280, B4              ; stride
_rec_i16_pred_ret:
          MVK     .S1    15592, A3
||        MVK     .S2    170, B5               ; offsetof(mb, cbf_dc)
          ADD     .L1    A14, A3, A3
||        ADD     .L2    B11, B5, B5
          LDW     .D1T1  *A3, A13              ; scale4x4[0] (lands +5)
||        LDBU    .D2T2  *B5, B5               ; cbf_dc (lands +5)
          MVK     .S2    164, B6               ; offsetof(mb, cbf_y)
          ADD     .L2    B11, B6, B6
          LDHU    .D2T2  *B6, B7               ; cbf_y (lands +7)
          LDBU    .D2T2  *+B11(16), B10        ; qp_y (lands +8)
          NOP     2                            ; B5 landed!
          AND     .L1X   B5, 1, A12            ; A12 = has_y_dc (0 or 1)
          NOP                                  ; B7, B10 landed!
          SHL     .S2    B7, 16, B7
||        MV      .L1    A12, A0
          OR      .L2    B13, B7, B13          ; B13 = avail_flags | (cbf_y << 16)
||        ZERO    .S2    B12                   ; blk4 = 0
   [!A0]  BNOP    .S1    _rec_i16_ac_lp, 5
          MVK     .S1    172, A4               ; offsetof(mb, dc_y)
          CALL    .S1    _c64avc_idct_dc_4x4
          ADDKPC  .S2    _rec_i16_ac_lp, B3, 3
          ADD     .L1X   A4, B11, A4           ; mb->dc_y
||        MV      .L2    B10, B4               ; qp_y
||        MV      .S1    A13, A6               ; scale4x4[0]

_rec_i16_ac_lp:
          SHRU    .S2    B13, 16, B4           ; cbf_y
||        MV      .L1    A12, A0               ; has_y_dc
||        ADD     .L2    B12, B12, B5          ; blk4 * 2
||        MVK     .S1    172, A3               ; offsetof(mb, dc_y)
          SHRU    .S2    B4, B12, B4
||        ADD     .L1X   A3, B11, A3
          AND     .L2    B4, 1, B0             ; B0 = has_ac
||        ADD     .L1X   A3, B5, A3            ; &mb->dc_y[blk4]
   [ A0]  LDH     .D1T1  *A3, A10              ; dc_val (lands +5)
|| [!A0]  ZERO    .L1    A10
||        AND     .L2    B12, 3, B4            ; blk4 & 3
||        SHRU    .S2    B12, 2, B5            ; by4
          SHL     .S2    B4, 2, B4             ; bx
          SHL     .S2    B5, 12, B6            ; by4 * 4096
||        MVK     .S1    32, A5
          SHL     .S2    B5, 10, B7            ; by4 * 1024
||        MVK     .S1    220, A7
          ADD     .L2    B6, B7, B6            ; by4 * 5120
||        SHL     .S2    B12, 5, B8            ; blk4 * 32
          ; A10 (dc_val) landed!
          ADD     .L1    A10, A5, A3           ; dc_val + 32
||        ADD     .L2    B6, B4, B6            ; by4 * 5120 + bx
          SHR     .S1    A3, 6, A1             ; ((int32_t)dc_val + 32) >> 6
||        ADD     .L2    B11, B8, B8           ; mb + blk4*32
          OR      .L1X   A1, B0, A1            ; has_ac || dc_nz?
||        ADD     .L2    B12, 1, B12           ; blk4++
   [!A1]  B       .S1    _rec_i16_ac_chk       ; skip IDCT if empty!
||        ADD     .L1X   A11, B6, A4           ; dst
||        CMPLTU  .L2    B12, 16, B1           ; blk4 < 16?
   [ A1]  CALL    .S1    _c64avc_iq_idct_4x4_add ; non-empty -> IDCT!
|| [ A1]  ADD     .L1X   A7, B8, A6            ; mb->coeff_y[blk4]
          ADDKPC  .S2    _rec_i16_ac_chk, B3, 2 ; slots 1..3
|| [!B0]  ZERO    .L1    A6                    ; if !has_ac: NULL
   [ A1]  MVK     .S2    1280, B4              ; slot 4
|| [ A1]  MV      .L2    B10, B6               ; qp_y
|| [ A1]  MV      .S1    A13, A8               ; scale4x4[0]
   [ A1]  MVK     .S2    1, B8                 ; slot 5: has_dc = 1
_rec_i16_ac_chk:
          CMPLTU  .L2    B12, 16, B0
   [ B0]  B       .S1    _rec_i16_ac_lp
          NOP     5

; =============================================================================
; Chroma reconstruction (NV12) — shared by I_4x4, I_8x8, I_16x16
; =============================================================================
_rec_chroma:
          LDW     .D2T1  *+B15[5], A11         ; A11 = mb_uv_dst (lands +5)
          LDW     .D2T1  *+B15[7], A6          ; top_uv (lands +6)
          AND     .L2    B13, 1, B0            ; mb_avail_left
||        EXTU    .S2    B13, 30, 31, B10      ; B10 = mb_avail_top
          MV      .L1X   B0, A12               ; A12 = mb_avail_left
||        MV      .L2    B10, B1               ; avail_top != 0?
          NOP     2                            ; A11, A6 landed!
   [!B1]  ZERO    .L1    A6                    ; if !mb_avail_top: top_uv = NULL
   [!B0]  BNOP    .S1    _rec_ch_no_left, 5
          ; ---- Burst 8-row x 2-byte strided load (2x LDHU/cyc -> 13 cycles total vs 88!) ----
          SUB     .L1    A11, 2, A3            ; row 0: mb_uv_dst - 2 (2-byte aligned)
||        MVK     .S1    1280, A5
||        MVK     .S2    1280, B4              ; 2560 / 2 (scaled halfword step = 2 rows!)
          ADD     .L1    A3, A5, A17           ; row 1: mb_uv_dst - 2 + 1280
||        MVK     .S1    1280, A5              ; 2560 / 2 (scaled halfword step = 2 rows!)
          MV      .L2X   A17, B5               ; B5 = row 1
          LDHU    .D1T1  *A3++[A5], A17        ; row 0 (lands +5)
||        LDHU    .D2T2  *B5++[B4], B17        ; row 1 (lands +5)
          LDHU    .D1T1  *A3++[A5], A18        ; row 2 (lands +6)
||        LDHU    .D2T2  *B5++[B4], B18        ; row 3 (lands +6)
          LDHU    .D1T1  *A3++[A5], A19        ; row 4 (lands +7)
||        LDHU    .D2T2  *B5++[B4], B19        ; row 5 (lands +7)
          LDHU    .D1T1  *A3++[A5], A20        ; row 6 (lands +8)
||        LDHU    .D2T2  *B5++[B4], B20        ; row 7 (lands +8)
          ADD     .L1X   4, B15, A9            ; A9 = SP+4 (never SP+0: TI COFF ABI free word!)
||        ADD     .L2    B15, 6, B9            ; B9 = SP+6
          ADD     .L2    B15, 4, B6            ; left_uv = SP+4 (A17, B17 landed!)
          STH     .D1T1  A17, *+A9[0]          ; SP+4  (row 0)
||        STH     .D2T2  B17, *+B9[0]          ; SP+6  (row 1)
          STH     .D1T1  A18, *+A9[2]          ; SP+8  (row 2)
||        STH     .D2T2  B18, *+B9[2]          ; SP+10 (row 3)
          STH     .D1T1  A19, *+A9[4]          ; SP+12 (row 4)
||        STH     .D2T2  B19, *+B9[4]          ; SP+14 (row 5)
||        B       .S1    _rec_ch_pred          ; 5 delay slots (include last STH + tl loads!)
          STH     .D1T1  A20, *+A9[6]          ; SP+16 (row 6)
||        STH     .D2T2  B20, *+B9[6]          ; SP+18 (row 7)
          NOP     4

_rec_ch_no_left:
          ZERO    .L2    B6                    ; left_uv = NULL
_rec_ch_pred:
          LDW     .D2T1  *+B15[8], A3          ; tl_word (byte1=tl_cb, byte2=tl_cr, lands +5)
          LDBU    .D2T1  *+B11(12), A10        ; mb->chroma_pred_mode (lands +6)
          NOP     4                            ; A3 landed!
          EXTU    .S1    A3, 16, 24, A8        ; tl_cb
||        MV      .L2X   A3, B8
          EXTU    .S2    B8, 8, 24, B8         ; tl_cr
          CALL    .S1    _c64avc_intra_pred_chroma
          ADDKPC  .S2    _rec_ch_pred_ret, B3, 3
          MV      .L1    A11, A4               ; mb_uv_dst
||        MVK     .S2    1280, B4              ; stride
_rec_ch_pred_ret:
          LDBU    .D2T2  *+B11(15), B0         ; mb->cbp_chroma (lands +5)
          NOP     4
   [!B0]  BNOP    .S1    _rec_epilogue, 5      ; cbp_chroma == 0 -> DONE!
          ; Pack cbp_chroma into B13[23:16] and p (0,1) in B13[0]! (Zero stack reloads in b loop!)
          SHL     .S2    B0, 16, B13           ; B13 = (cbp_chroma << 16) | (p = 0)

_rec_ch_p_lp:
          ; p = B13 & 1; cbp_chroma = B13 >> 16
          AND     .L2    B13, 1, B7            ; B7 = p (0 or 1)
||        MVK     .S2    170, B4               ; offsetof(mb, cbf_dc)
||        MVK     .S1    15596, A3             ; offsetof(dec, scale4x4[1])
          ADD     .L2    B11, B4, B4
||        ADD     .L1    A14, A3, A3
||        SHL     .S2    B7, 2, B6             ; p * 4
          LDBU    .D2T2  *B4, B5               ; mb->cbf_dc (lands +5)
||        ADD     .L1X   A3, B6, A3            ; &dec->scale4x4[1 + p]
||        MVK     .S2    168, B8               ; offsetof(mb, cbf_cb)
          LDW     .D1T1  *A3, A13              ; A13 = sl (lands +5)
||        ADD     .L2    B11, B8, B8
||        SHL     .S2    B7, 3, B9             ; p * 8 -> wait two .L2? .S2 is free!
          ADD     .L2    B8, B7, B8            ; &mb->cbf_cb + p
||        ADD     .S2    B11, B7, B6           ; mb + p
          LDBU    .D2T1  *B8, A12              ; A12 = cbf_p (lands +5)
||        MVK     .S2    204, B4               ; offsetof(mb, dc_cb)
          LDBU    .D2T2  *+B6(17), B10         ; B10 = qp_c (lands +6)
||        ADD     .L2    B11, B4, B4
          ADD     .L2    B4, B9, B9            ; dc_p = mb + 204 + p*8 (B5 landed!)
||        MVK     .S2    2, B6
          SHL     .S2    B6, B7, B6            ; 2 << p
||        MV      .L1X   B9, A15               ; A15 = dc_p
          AND     .L2    B5, B6, B0            ; has_dc != 0?
||        ZERO    .S2    B12                   ; b = 0
          ; Pack has_dc into bit 8 of A12 (A12 = cbf_p | (has_dc ? 256 : 0))!
   [ B0]  SET     .S1    A12, 8, 8, A12
   [!B0]  BNOP    .S1    _rec_ch_b_lp, 5
          CALL    .S1    _c64avc_idct_dc_2x2
          ADDKPC  .S2    _rec_ch_b_lp, B3, 3
          MV      .L1    A15, A4               ; dc_p
||        MV      .L2    B10, B4               ; qp_c
||        MV      .S1    A13, A6               ; sl

_rec_ch_b_lp:
          ; ZERO stack loads! A12 = cbf_p | (has_dc<<8), B13 = (cbp_chroma<<16) | p
          EXTU    .S1    A12, 23, 31, A0       ; A0 = has_dc (bit 8)
||        ADD     .L2    B12, B12, B5          ; b * 2
||        SHRU    .S2    B13, 16, B4           ; cbp_chroma
          ADD     .L1X   A15, B5, A3           ; &dc_p[b]
||        CMPLT   .L2    B4, 2, B1             ; cbp_chroma < 2?
||        MV      .S2X   A12, B6               ; cbf_p
   [ A0]  LDH     .D1T1  *A3, A10              ; dc_val (lands +5)
|| [!A0]  ZERO    .L1    A10
||        SHRU    .S2    B6, B12, B6           ; cbf_p >> b
          AND     .L2    B6, 1, B0             ; (cbf_p >> b) & 1
||        AND     .S2    B12, 1, B4            ; b & 1
||        MVK     .S1    32, A5
   [ B1]  ZERO    .L2    B0                    ; B0 = has_ac
||        SHL     .S2    B4, 3, B4             ; (b & 1) * 8
          SHRU    .S2    B12, 1, B5            ; b >> 1
||        AND     .L2    B13, 1, B7            ; p
||        MVK     .S1    5120, A6
||        ADD     .L1X   A11, B4, A4           ; mb_uv_dst + (b&1)*8 (B4 already ready!)
          SHL     .S2    B7, 7, B8             ; p * 128
||        MV      .S1X   B5, A2                ; by > 0?
          ; A10 (dc_val) landed!
          ADD     .L1    A10, A5, A3           ; dc_val + 32
|| [ A2]  ADD     .S1    A4, A6, A4            ; dst = mb_uv_dst + by*1280 + bx*2
||        SHL     .S2    B12, 5, B9            ; b * 32
          SHR     .S1    A3, 6, A1             ; ((int32_t)dc_val + 32) >> 6
||        MVK     .S2    732, B6               ; offsetof(mb, coeff_cb)
          OR      .L1X   A1, B0, A1            ; has_ac || dc_nz?
||        ADD     .L2    B11, B6, B6
          ADD     .L2    B6, B8, B6            ; coeff_cb + p*128
||        ADD     .S2    B12, 1, B12           ; b++
   [!A1]  B       .S1    _rec_ch_b_chk         ; skip IDCT if empty!
||        ADD     .L2    B6, B9, B6            ; ac_p
   [ A1]  CALL    .S1    _c64avc_iq_idct_4x4_chroma_add ; non-empty!
|| [!B0]  ZERO    .L2    B6                    ; if !has_ac: NULL
          ADDKPC  .S2    _rec_ch_b_chk, B3, 1  ; slots 1..2 (2 cyc)
   [ A1]  MVK     .S2    1280, B4              ; slot 3: stride
|| [ A1]  MV      .L1X   B7, A6                ; plane = p
|| [ A1]  MV      .L2X   A13, B8               ; sl
   [ A1]  MV      .L1X   B10, A8               ; slot 4: qp_c (slot 5 of B -> !A1 jumps to _rec_ch_b_chk!)
          NOP                                  ; slot 5 of CALL (only reached if A1!)
_rec_ch_b_chk:
          CMPLTU  .L2    B12, 4, B0
   [ B0]  B       .S1    _rec_ch_b_lp
          NOP     5
          ADD     .L2    B13, 1, B13           ; p++ (bit 0 becomes 1, then 2!)
          AND     .L2    B13, 2, B0            ; p == 2?
   [!B0]  BNOP    .S1    _rec_ch_p_lp, 5

_rec_epilogue:
          LDW     .D2T2  *+B15[10], B3         ; SP+40 = B3
          LDDW    .D2T1  *+B15[6],  A11:A10    ; SP+48
          LDDW    .D2T1  *+B15[7],  A13:A12    ; SP+56
          LDDW    .D2T1  *+B15[8],  A15:A14    ; SP+64
          LDDW    .D2T2  *+B15[9],  B11:B10    ; SP+72
          LDDW    .D2T2  *+B15[10], B13:B12    ; SP+80
          ADDK    .S2    96, B15
          BNOP    .S2    B3, 5
