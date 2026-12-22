; c64avc_deblk_c64x.asm: Hand-scheduled DM642 C64x VLIW deblocking filter kernels.
; Target: plain DM642 C64x (-mv6400), COFF ABI, far data/const, 0 B14 refs, 0 SPLOOP.
; All hot kernels use caller-saved registers only (zero stack frame, zero spills).
        .ref    _c64avc_dbk_alpha
        .ref    _c64avc_dbk_beta
        .ref    _c64avc_dbk_tc0

; ============================================================================
; _dbk_chroma_h(uint8_t *p0_row, uint8_t *q0_row, uint32_t bs_packed,
;               uint32_t qp_cbcr, uint32_t ab_off)
;   A4=p0_row, B4=q0_row, A6=bs_packed, B6=qp_cbcr, A8=ab_off
;   Zero stack frame (caller-saved regs only). Handles both lt4 and bs4.
;   2-stage bank-conflict-free pipelined 4-segment kernel: II=11 (lt4), II=10 (bs4).
; ============================================================================
        .sect   ".c64avc_hot:_dbk_chroma_h"
        .global _dbk_chroma_h
_dbk_chroma_h:
          EXT     .S1    A8, 24, 24, A3                 ; c0: a_off (int8)
||        EXTU    .S2    B6, 24, 24, B7                 ; c0: qp_cb
||        MV      .L1    A4, A20                        ; c0: p0_ld = p0_row
||        MV      .D1    A4, A22                        ; c0: p0_st = p0_row
||        MV      .L2    B4, B20                        ; c0: q0_ld = q0_row
||        MV      .D2    B4, B22                        ; c0: q0_st = q0_row

          EXT     .S1    A8, 16, 24, A7                 ; c1: b_off (int8)
||        EXTU    .S2    B6, 16, 24, B8                 ; c1: qp_cr
||        ZERO    .L1    A25                            ; c1: A_zero = 0
||        ZERO    .L2    B25                            ; c1: B_zero = 0
||        MV      .D2X   A6, B29                        ; c1: B29 = bs_packed (arg A6 -> 0 XP)
||        MV      .D1    A4, A21                        ; c1: p1_ld = p0_row

          PACK2   .L1    A7, A3, A3                     ; c2: ab2 = [b_off, a_off] on A
||        PACK2   .L2    B7, B7, B7                     ; c2: qp_cb2
||        PACK2   .S2    B8, B8, B8                     ; c2: qp_cr2
||        MVKL    .S1    0x0033, A9                     ; c2: c51 lo
||        MV      .D2    B4, B21                        ; c2: q1_ld = q0_row
||        MV      .D1    A6, A16                        ; c2: A16 = bs_packed

          MVKH    .S1    0x00330000, A9                 ; c3: A9 = 0x00330033
||        MVKL    .S2    0x0033, B9                     ; c3: c51 lo on B
||        MV      .D2    B25, B1                        ; c3: B1 = 0 (store pred iter 0)

          ADD2    .L2X   B7, A3, B7                     ; c4: qp_cb + ab2 (0 XP)
||        ADD2    .L1X   A3, B8, A7                     ; c4: qp_cr + ab2 (0 XP)
||        MVKH    .S2    0x00330000, B9                 ; c4: B9 = 0x00330033
||        ADDK    .S1    -1280, A21                     ; c4: p1_ld = p0_row - 1280

          MAX2    .L1    A7, A25, A7                    ; c5: max(qp_cr+ab2, 0)
||        MAX2    .L2    B7, B25, B7                    ; c5: max(qp_cb+ab2, 0)
||        ADDK    .S2    1280, B21                      ; c5: q1_ld = q0_row + 1280
||        MVKL    .S1    0x0010, A8                     ; c5: 0x00100010 lo

          MIN2    .L1    A7, A9, A7                     ; c6: iab_cr = [ib_cr, ia_cr]
||        MIN2    .L2    B7, B9, B7                     ; c6: iab_cb = [ib_cb, ia_cb]
||        MVKH    .S1    0x00100000, A8                 ; c6: A8 = 0x00100010
||        MVKL    .S2    0x0010, B8                     ; c6: 0x00100010 lo on B
||        MVK     .D2    4, B0                          ; c6: B0 = 4 (4 segs: 4->3,2,1,0)

          CMPGT2  .S1    A8, A7, A2                     ; c7: cr_off
||        MVKH    .S2    0x00100000, B8                 ; c7: B8 = 0x00100010
||        LDW     .D1T1  *A21++, A5                     ; c7: seg0 P1 (lands c12)
||        MVK     .L1    1, A1                          ; c7: 1

          CMPGT2  .S2    B8, B7, B2                     ; c8: cb_off
||        CMPEQ   .L1    0, A2, A2                      ; c8: cr_active
||        EXTU    .S1    A7, 16, 16, A18                ; c8: ia_cr
||        MV      .L2X   A7, B19                        ; c8: B19 = iab_cr (0 XP)
||        LDW     .D1T1  *A20++, A4                     ; c8: seg0 P0 (lands c13)
||        MV      .D2    B7, B16                        ; c8: save iab_cb

          CMPEQ   .L2    0, B2, B2                      ; c9: cb_active
||        MV      .D1X   B7, A3                         ; c9: A3 = iab_cb (0 XP)
||        SHRU    .S2    B7, 16, B18                    ; c9: ib_cb
||        MAX2    .L1    A18, A1, A17                   ; c9: ia_cr_tc
||        LDW     .D2T2  *B20++, B4                     ; c9: seg0 Q0 (lands c14)

          OR      .L2X   B2, A2, B6                     ; c10: active (A2 c8->9 -> 0 XP)
||        EXTU    .S1    A3, 16, 16, A19                ; c10: ia_cb
||        SHRU    .S2    B19, 16, B19                   ; c10: ib_cr
||        ADDAH   .D1    A17, A17, A3                   ; c10: 3*ia_cr_tc
||        LDW     .D2T2  *B21++, B5                     ; c10: seg0 Q1 (lands c15)

          CMPEQ   .L2    0, B29, B2                     ; c11: bs==0?
||        MAX2    .L1    A19, A1, A1                    ; c11: ia_cb_tc
||        MVKL    .S1    _c64avc_dbk_tc0, A17           ; c11: &tc0 lo
||        MVKL    .S2    _c64avc_dbk_beta, B17          ; c11: &beta lo
||        SUB     .D1    A3, 1, A3                      ; c11: 3*ia_cr_tc - 1

          ANDN    .L2    B6, B2, B2                     ; c12: B2 = active && bs!=0
||        MVKH    .S2    _c64avc_dbk_beta, B17          ; c12: B17 = &beta
||        MVKH    .S1    _c64avc_dbk_tc0, A17           ; c12: A17 = &tc0
||        ADDAH   .D1    A1, A1, A1                     ; c12: 3*ia_cb_tc

   [!B2]  B       .S2    B3                             ; c13: early return if inactive (eff c19)
||        ADD     .D1    A17, A3, A3                    ; c13: &tc0 + 3*ia_cr - 1
||        SUB     .L1    A1, 1, A1                      ; c13: 3*ia_cb_tc - 1
||        MVKL    .S1    _c64avc_dbk_alpha, A28         ; c13: &alpha lo
|| [ B2]  LDBU    .D2T2  *+B17[B18], B8                 ; c13: b_cb (lands c18)

   [ B2]  LDNW    .D1T1  *A3, A26                       ; c14: cr_w (lands c19)
||        ADD     .L1    A17, A1, A1                    ; c14: &tc0 + 3*ia_cb - 1
||        MVKH    .S1    _c64avc_dbk_alpha, A28         ; c14: A28 = &alpha
||        MVKL    .S2    0x0002, B24                    ; c14: bs4 c2 lo on B

   [ B2]  LDBU    .D1T1  *+A28[A18], A8                 ; c15: a_cr (lands c20)
|| [ B2]  LDBU    .D2T2  *+B17[B19], B9                 ; c15: b_cr (lands c20)
||        MVKL    .S1    0x0404, A3                     ; c15: 0x04040404 lo
||        MVKH    .S2    0x00020000, B24                ; c15: B24 = 0x00020002 (bs4)

   [ B2]  LDNW    .D1T1  *A1, A27                       ; c16: cb_w (lands c21)
||        MVKH    .S1    0x04040000, A3                 ; c16: A3 = 0x04040404
||        MVKL    .S2    0x0004, B16                    ; c16: lt4 c4 lo on B

   [ B2]  LDBU    .D1T1  *+A28[A19], A9                 ; c17: a_cb (lands c22)
||        CMPEQ   .L1    A16, A3, A0                    ; c17: A0 = (bs == 0x04040404)
||        MVKL    .S1    0x0100, A3                     ; c17: 0x01010100 lo
||        MVKH    .S2    0x00040000, B16                ; c17: B16 = 0x00040004

          AND     .L1X   A0, B2, A0                     ; c18: A0 = active && is_bs4 (0 XP)
||        MVKH    .S1    0x01010000, A3                 ; c18: A3 = 0x01010100

   [A0]   B       .S2    _ch_bs4_loop                   ; c19: goto bs4 (eff c25)
|| [!A0]  ADD4    .L1    A26, A3, A26                   ; c19: cr_w + [1,1,1,0]
||        MVKL    .S1    0x0002, A24                    ; c19: bs4 c2 lo on A

          PACK2   .L2    B9, B8, B23                    ; c20: [0, b_cr, 0, b_cb]
|| [A0]   MVKH    .S1    0x00020000, A24                ; c20: A24 = 0x00020002 (bs4)
|| [!A0]  MV      .D1    A26, A17                       ; c20: save cr_w
|| [!A0]  MV      .D2    B16, B24                       ; c20: B24 = 0x00040004 (lt4)
|| [A0]   MVC     .S2    CSR, B30                       ; c20: save CSR for _ch_bs4_loop (B30 free)

   [!A0]  ADD4    .L1    A27, A3, A27                   ; c21: cb_w + [1,1,1,0]
||        PACKL4  .L2    B23, B23, B23                  ; c21: beta4 (ready c22 -> c23 0 XP!)
|| [!A0]  MVKL    .S1    0x0004, A24                    ; c21: lt4 c4 lo on A

          PACK2   .L1    A8, A9, A23                    ; c22: [0, a_cr, 0, a_cb]
|| [!A0]  MVKH    .S1    0x00040000, A24                ; c22: A24 = 0x00040004 (lt4)
|| [A0]   AND     .L2    -2, B30, B31                   ; c22: clear GIE for _ch_bs4_loop (B31 free)

          PACKL4  .L1    A23, A23, A23                  ; c23: alpha4
||        MV      .D1X   B23, A19                       ; c23: A19 = beta4 (B23 c21->22, c23 0 XP!)
|| [A0]   MVC     .S2    B31, CSR                       ; c23: GIE=0 before _ch_bs4_loop (eff c25)

   [!A0]  PACKH4  .L1    A26, A27, A28                  ; c24: hi = [cr3, cr1, cb3, cb1]

          PACKL4  .L1    A17, A27, A3                   ; c25: lo = [cr2, X, cb2, X]
||        MVC     .S2    CSR, B17                       ; c25: save CSR for _ch_lt4_loop (B17 free)

          PACKL4  .L1    A28, A28, A26                  ; c26: tc1
||        AND     .L2    -2, B17, B2                    ; c26: clear GIE (B2 overwritten at c0)

          PACKH4  .L1    A3, A3, A27                    ; c27: tc2
||        MVC     .S2    B2, CSR                        ; c27: GIE=0 before _ch_lt4_loop

          PACKH4  .L1    A28, A28, A28                  ; c28: tc3

_ch_lt4_loop:
          EXTU    .S2    B29, 24, 24, B2                ; c0: S1: b
||        SUBABS4 .L1    A5, A4, A7                     ; c0: S1: dp = |P1-P0|
||        UNPKLU4 .S1    A6, A2                         ; c0: S2: t_lo
||        UNPKHU4 .L2X   A4, B8                         ; c0: S1: hi_p0 (load -> 0 XP)
||        ZERO    .D1    A17                            ; c0: S1: tc4 = 0 if b==0
||        SUB     .D2    B0, 1, B0                      ; c0: cnt-- (4->3,2,1,0)

          SUBABS4 .L1X   A4, B4, A18                    ; c1: S1: d0 = |P0-Q0| (load -> 0 XP)
||        CMPGTU4 .S1    A19, A7, A7                    ; c1: S1: m_p = beta > dp
||        UNPKHU4 .L2X   A5, B9                         ; c1: S1: hi_p1 (load -> 0 XP)
||        SHRU    .S2    B29, 8, B29                    ; c1: S1: bs >>= 8
||        SUB2    .D1    A25, A2, A3                    ; c1: S2: nt_lo = -t_lo
||        SUB     .D2    B2, 2, B16                     ; c1: S1: B16==0 iff b==2

          SUBABS4 .L2    B5, B4, B7                     ; c2: S1: dq = |Q1-Q0|
||        CMPGTU4 .S1    A23, A18, A6                   ; c2: S1: m_0 = alpha > d0
||        UNPKLU4 .L1    A4, A8                         ; c2: S1: lo_p0
||        UNPKHU4 .S2X   A6, B26                        ; c2: S2: t_hi (reads old A6; 0 XP)
|| [B2]   MV      .D1    A26, A17                       ; c2: S1: if b!=0, tc4 = tc1
||        SUB     .D2    B2, 3, B2                      ; c2: S1: B2==0 iff b==3 (reads old B2)

          CMPGTU4 .S2    B23, B7, B7                    ; c3: S1: m_q = beta > dq
||        UNPKHU4 .L2    B4, B6                         ; c3: S1: hi_q0
||        UNPKLU4 .S1X   B4, A7                         ; c3: S1: lo_q0 (reads old A7 in AND; load -> 0 XP)
||        UNPKLU4 .L1    A5, A9                         ; c3: S1: lo_p1
||        AND     .D1    A6, A7, A6                     ; c3: S1: m_0p = m_0 & m_p
||        SUB2    .D2    B25, B26, B27                  ; c3: S2: nt_hi = -t_hi

          UNPKLU4 .S1X   B5, A18                        ; c4: S1: lo_q1 (load -> 0 XP)
||        MAX2    .L1    A30, A3, A30                   ; c4: S2: d_lo = max(v_lo, -t_lo)
||        UNPKHU4 .S2    B5, B19                        ; c4: S1: hi_q1
||        MAX2    .L2    B30, B27, B30                  ; c4: S2: d_hi = max(v_hi, -t_hi)
||        SUB2    .D2    B6, B8, B18                    ; c4: S1: hi_dqp = hi_q0 - hi_p0
|| [!B2]  MV      .D1    A28, A17                       ; c4: S1: if b==3, tc4 = tc3
||        MVD     .M2    B16, B2                        ; c4: S1: B2 = (b==2) flag (lands c8!)

   [B0]   B       .S2    _ch_lt4_loop                   ; c5: loop back if cnt!=0 (eff c11=c0)
||        MIN2    .L1    A30, A2, A30                   ; c5: S2: d_lo = min(d_lo, t_lo)
||        SUB2    .S1    A7, A8, A16                    ; c5: S1: lo_dqp = lo_q0 - lo_p0
||        MIN2    .L2    B30, B26, B30                  ; c5: S2: d_hi = min(d_hi, t_hi)
|| [B0]   LDW     .D1T1  *A21++, A5                     ; c5: S0: next P1 (lands c10)
||        ADD2    .D2    B18, B18, B18                  ; c5: S1: hi_d2

          AND     .L1X   A6, B7, A6                     ; c6: S1: m = m_0p & m_q (0 XP)
||        ADD2    .S1    A31, A30, A2                   ; c6: S2: np0_lo = lo_p0 + d_lo
||        ADD2    .L2    B31, B30, B26                  ; c6: S2: np0_hi = hi_p0 + d_hi
||        SUB2    .S2    B9, B19, B9                    ; c6: S1: hi_dpq1 = hi_p1 - hi_q1
|| [B0]   LDW     .D1T1  *A20++, A4                     ; c6: S0: next P0 (lands c0)
||        ADD2    .D2    B18, B18, B18                  ; c6: S1: hi_d4

          XPND4   .M1    A6, A6                         ; c7: S1: M = XPND4(m) (lands c9)
||        SUB2    .L1    A9, A18, A9                    ; c7: S1: lo_dpq1 = lo_p1 - lo_q1
||        ADD2    .S1    A16, A16, A16                  ; c7: S1: lo_d2
||        SUB2    .D1    A29, A30, A3                   ; c7: S2: nq0_lo = lo_q0 - d_lo
||        SUB2    .L2    B28, B30, B27                  ; c7: S2: nq0_hi = hi_q0 - d_hi
||        ADD2    .S2    B9, B24, B9                    ; c7: S1: hi_dpq1 + 4
|| [B0]   LDW     .D2T2  *B20++, B4                     ; c7: S0: next Q0 (lands c1)

          SPACKU4 .S2X   B26, A2, B19                   ; c8: S2: P0_out (0 XP)
||        MV      .S1    A8, A31                        ; c8: S1: save lo_p0
||        ADD2    .L1    A16, A16, A16                  ; c8: S1: lo_d4
||        ADD2    .D1    A9, A24, A9                    ; c8: S1: lo_dpq1 + 4
||        ADD2    .L2    B18, B9, B18                   ; c8: S1: hi_s
|| [B0]   LDW     .D2T2  *B21++, B5                     ; c8: S0: next Q1 (lands c2)

          SPACKU4 .S2X   B27, A3, B16                   ; c9: S2: Q0_out (0 XP)
||        ADD2    .L1    A16, A9, A16                   ; c9: S1: lo_s
|| [!B2]  MV      .S1    A27, A17                       ; c9: S1: if b==2, tc4 = tc2
|| [B1]   STW     .D1T2  B19, *A22++                    ; c9: S2: store P0_out
||        MV      .L2    B8, B31                        ; c9: S1: save hi_p0
||        MV      .D2    B6, B28                        ; c9: S1: save hi_q0

          AND     .L1    A17, A6, A6                    ; c10: S1: tc4_m = tc4 & M
||        SHR2    .S1    A16, 3, A30                    ; c10: S1: lo_v
||        MV      .D1    A7, A29                        ; c10: S1: save lo_q0
||        SHR2    .S2    B18, 3, B30                    ; c10: S1: hi_v
||        MVK     .L2    1, B1                          ; c10: enable stores from iter 1
|| [B1]   STW     .D2T2  B16, *B22++                    ; c10: S2: store Q0_out

; Epilog: finish seg 3 + return overlapped
          UNPKLU4 .S1    A6, A2                         ; c0: t_lo

          SUB2    .D1    A25, A2, A3                    ; c1: nt_lo = -t_lo

          UNPKHU4 .S2X   A6, B26                        ; c2: t_hi (0 XP)

          SUB2    .D2    B25, B26, B27                  ; c3: nt_hi = -t_hi

          MAX2    .L1    A30, A3, A30                   ; c4: d_lo
||        MAX2    .L2    B30, B27, B30                  ; c4: d_hi

          B       .S2    B3                             ; c5: return (eff c11)
||        MIN2    .L1    A30, A2, A30                   ; c5: d_lo
||        MIN2    .L2    B30, B26, B30                  ; c5: d_hi

          ADD2    .S1    A31, A30, A2                   ; c6: np0_lo
||        ADD2    .L2    B31, B30, B26                  ; c6: np0_hi
||        MVC     .S2    B17, CSR                       ; c6: restore CSR (in B B3 delay slot)

          SUB2    .D1    A29, A30, A3                   ; c7: nq0_lo
||        SUB2    .L2    B28, B30, B27                  ; c7: nq0_hi

          SPACKU4 .S2X   B26, A2, B19                   ; c8: P0_out (0 XP)

          SPACKU4 .S2X   B27, A3, B16                   ; c9: Q0_out (0 XP)
||        STW     .D1T2  B19, *A22++                    ; c9: store seg3 P0_out

          STW     .D2T2  B16, *B22++                    ; c10: store seg3 Q0_out

_ch_bs4_loop:
          SUBABS4 .L1    A5, A4, A7                     ; c0: S1: dp = |P1-P0|
||        UNPKLU4 .S1    A4, A8                         ; c0: S1: lo_p0
||        MV      .D1    A4, A31                        ; c0: S1: hold P0
||        SPACKU4 .S2X   B28, A28, B2                   ; c0: S2: np0 (A28 c8->9 -> 0 XP; 2X=A28)
||        SUB     .D2    B0, 1, B0                      ; c0: cnt-- (4->3,2,1,0)

          SUBABS4 .L1X   A4, B4, A18                    ; c1: S1: d0 = |P0-Q0| (load -> 0 XP)
||        CMPGTU4 .S1    A19, A7, A7                    ; c1: S1: m_p = beta > dp
||        ANDN    .D1    A26, A27, A0                   ; c1: S2: P0 & ~M
||        UNPKHU4 .L2    B4, B6                         ; c1: S1: hi_q0
||        SPACKU4 .S2X   B29, A29, B16                  ; c1: S2: nq0 (A29 c9->0, c1 0 XP; 2X=A29)
||        AND     .D2    B2, B27, B2                    ; c1: S2: np0 & M

          SUBABS4 .L2    B5, B4, B7                     ; c2: S1: dq = |Q1-Q0|
||        CMPGTU4 .S1    A23, A18, A6                   ; c2: S1: m_0 = alpha > d0
||        UNPKLU4 .L1    A5, A9                         ; c2: S1: lo_p1
||        UNPKHU4 .S2X   A4, B8                         ; c2: S1: hi_p0 (load -> 0 XP; 2X=A4)
||        AND     .D2    B16, B27, B16                  ; c2: S2: nq0 & M

          CMPGTU4 .S2    B23, B7, B7                    ; c3: S1: m_q = beta > dq
||        UNPKLU4 .S1X   B4, A1                         ; c3: S1: lo_q0 (load -> 0 XP)
||        ADD2    .L1    A9, A9, A16                    ; c3: S1: 2*lo_p1
||        UNPKHU4 .L2X   A5, B9                         ; c3: S1: hi_p1 (load -> 0 XP; 2X=A5)
||        AND     .D1    A6, A7, A6                     ; c3: S1: m_0p = m_0 & m_p
||        ANDN    .D2    B26, B27, B17                  ; c3: S2: Q0 & ~M

   [B0]   B       .S2    _ch_bs4_loop                   ; c4: loop back if cnt!=0 (eff c10=c0)
||        UNPKLU4 .S1X   B5, A18                        ; c4: S1: lo_q1 (load -> 0 XP; 1X=B5)
|| [B0]   LDW     .D1T1  *A21++, A5                     ; c4: S0: next P1 (lands c9)
||        UNPKHU4 .L2    B5, B19                        ; c4: S1: hi_q1
||        OR      .D2    B16, B17, B16                  ; c4: S2: Q0_out

          AND     .L1X   A6, B7, A6                     ; c5: S1: m = m_0p & m_q (0 XP)
||        ADD2    .S1    A8, A18, A8                    ; c5: S1: lo_p0 + lo_q1
|| [B0]   LDW     .D1T1  *A20++, A4                     ; c5: S0: next P0 (lands c0)
||        ADD2    .L2    B9, B9, B18                    ; c5: S1: 2*hi_p1
||        ADD2    .S2    B8, B19, B8                    ; c5: S1: hi_p0 + hi_q1
||        ADD2    .D2    B19, B19, B19                  ; c5: S1: 2*hi_q1

          XPND4   .M1    A6, A27                        ; c6: S1: M on A (lands c8)
||        ADD2    .L1    A16, A8, A16                   ; c6: S1: 2*lo_p1 + lo_p0 + lo_q1
||        ADD2    .S1    A18, A18, A18                  ; c6: S1: 2*lo_q1
||        ADD2    .D1    A1, A9, A1                     ; c6: S1: lo_q0 + lo_p1
||        ADD2    .L2    B18, B8, B18                   ; c6: S1: 2*hi_p1 + hi_p0 + hi_q1
||        ADD2    .S2    B6, B9, B6                     ; c6: S1: hi_q0 + hi_p1
|| [B0]   LDW     .D2T2  *B20++, B4                     ; c6: S0: next Q0 (lands c1)

          XPND4   .M2X   A6, B27                        ; c7: S1: M on B (0 XP, lands c9)
||        ADD2    .L1    A16, A24, A16                  ; c7: S1: lo_p0_sum + 2
||        OR      .S1X   A0, B2, A0                     ; c7: S2: P0_out (B2 c1->2, c7 0 XP)
||        ADD2    .D1    A18, A1, A18                   ; c7: S1: 2*lo_q1 + lo_q0 + lo_p1
||        ADD2    .L2    B18, B24, B18                  ; c7: S1: hi_p0_sum + 2
||        ADD2    .S2    B19, B6, B19                   ; c7: S1: 2*hi_q1 + hi_q0 + hi_p1
|| [B0]   LDW     .D2T2  *B21++, B5                     ; c7: S0: next Q1 (lands c2)

          SHR2    .S1    A16, 2, A28                    ; c8: S1: np0_lo -> A28
||        ADD2    .L1    A18, A24, A18                  ; c8: S1: lo_q0_sum + 2
|| [B1]   STW     .D1T1  A0, *A22++                     ; c8: S2: store P0_out
||        SHR2    .S2    B18, 2, B28                    ; c8: S1: np0_hi -> B28
||        ADD2    .L2    B19, B24, B19                  ; c8: S1: hi_q0_sum + 2
||        MV      .D2    B4, B26                        ; c8: S1: save Q0 (old B4 valid until c1)

          SHR2    .S1    A18, 2, A29                    ; c9: S1: nq0_lo -> A29
||        MV      .D1    A31, A26                       ; c9: S1: save P0
||        SHR2    .S2    B19, 2, B29                    ; c9: S1: nq0_hi -> B29
||        MVK     .L2    1, B1                          ; c9: enable stores from iter 1
|| [B1]   STW     .D2T2  B16, *B22++                    ; c9: S2: store Q0_out

; Epilog: finish seg 3 + return overlapped
          SPACKU4 .S2X   B28, A28, B2                   ; c0: np0 (0 XP)
||        ANDN    .D1    A26, A27, A0                   ; c0: P0 & ~M

          SPACKU4 .S2X   B29, A29, B16                  ; c1: nq0 (0 XP)
||        AND     .D2    B2, B27, B2                    ; c1: np0 & M

          B       .S2    B3                             ; c2: return (eff c8)
||        AND     .D2    B16, B27, B16                  ; c2: nq0 & M
||        ANDN    .L2    B26, B27, B17                  ; c2: Q0 & ~M

          OR      .L1X   A0, B2, A0                     ; c3: P0_out (0 XP)
||        OR      .D2    B16, B17, B16                  ; c3: Q0_out

          MVC     .S2    B30, CSR                       ; c4: restore CSR (in B B3 delay slot)
          NOP                                               ; c5
          STW     .D1T1  A0, *A22++                     ; c6: store seg3 P0_out

          STW     .D2T2  B16, *B22++                    ; c7: store seg3 Q0_out


; ============================================================================
; _dbk_chroma_v(uint8_t *q0_col, uint32_t bs_packed, uint32_t qp_cbcr, uint32_t ab_off)
;   A4=q0_col, B4=bs_packed, A6=qp_cbcr, B6=ab_off
;   Zero stack frame. Bank-conflict-free dual-LDW + PACK2/PACKH2 + STNW.
;   2-stage pipelined 4-segment kernel: II=12 (lt4), II=12 (bs4).
; ============================================================================
        .sect   ".c64avc_hot:_dbk_chroma_v"
        .global _dbk_chroma_v
_dbk_chroma_v:
          EXT     .S2    B6, 24, 24, B16                ; c0: a_off
||        EXTU    .S1    A6, 24, 24, A3                 ; c0: qp_cb
||        SUB     .L1    A4, 4, A20                     ; c0: p_ld = q0_col - 4
||        SUB     .D1    A4, 2, A22                     ; c0: st_ptr = q0_col - 2
||        MV      .L2X   A4, B20                        ; c0: q_ld = q0_col (arg A4 -> 0 XP)
||        MV      .D2    B4, B29                        ; c0: B29 = bs_packed

          EXT     .S2    B6, 16, 24, B8                 ; c1: b_off
||        EXTU    .S1    A6, 16, 24, A7                 ; c1: qp_cr
||        ZERO    .L1    A25                            ; c1: A_zero = 0
||        ZERO    .L2    B25                            ; c1: B_zero = 0
||        MV      .D1X   B4, A16                        ; c1: A16 = bs_packed (arg B4 -> 0 XP)
||        MVK     .D2    0, B1                          ; c1: B1 = 0 (store pred iter 0)

          PACK2   .L2    B8, B16, B16                   ; c2: ab2 = [b_off, a_off] on B
||        PACK2   .L1    A7, A7, A7                     ; c2: qp_cr2
||        PACK2   .S1    A3, A3, A3                     ; c2: qp_cb2
||        MVKL    .S2    320, B21                       ; c2: B21 = 320 (word stride)

          MVKL    .S1    320, A21                       ; c3: A21 = 320 (word stride)
||        MVKL    .S2    0x0033, B9                     ; c3: c51 lo on B

          ADD2    .L2X   B16, A3, B7                    ; c4: qp_cb + ab2 (0 XP)
||        ADD2    .L1X   A7, B16, A7                    ; c4: qp_cr + ab2 (0 XP)
||        MVKL    .S1    0x0033, A9                     ; c4: c51 lo on A
||        MVKH    .S2    0x00330000, B9                 ; c4: B9 = 0x00330033
||        LDW     .D1T1  *A20++[A21], A5                ; c4: seg0 row0 p (lands c9)
||        LDW     .D2T2  *B20++[B21], B4                ; c4: seg0 row0 q (lands c9)

          MAX2    .L1    A7, A25, A7                    ; c5: max(qp_cr+ab2, 0)
||        MAX2    .L2    B7, B25, B7                    ; c5: max(qp_cb+ab2, 0)
||        MVKH    .S1    0x00330000, A9                 ; c5: A9 = 0x00330033
||        MVKL    .S2    0x0010, B8                     ; c5: 0x00100010 lo on B
||        LDW     .D1T1  *A20++[A21], A4                ; c5: seg0 row1 p (lands c10)
||        LDW     .D2T2  *B20++[B21], B5                ; c5: seg0 row1 q (lands c10)

          MIN2    .L1    A7, A9, A7                     ; c6: iab_cr = [ib_cr, ia_cr]
||        MIN2    .L2    B7, B9, B7                     ; c6: iab_cb = [ib_cb, ia_cb]
||        MVKL    .S1    0x0010, A8                     ; c6: 0x00100010 lo on A
||        MVKH    .S2    0x00100000, B8                 ; c6: B8 = 0x00100010
||        MVK     .D2    4, B0                          ; c6: B0 = 4 (4 segs)

          MVKH    .S1    0x00100000, A8                 ; c7: A8 = 0x00100010
||        CMPGT2  .S2    B8, B7, B2                     ; c7: cb_off
||        MVK     .L1    1, A1                          ; c7: 1

          CMPGT2  .S1    A8, A7, A2                     ; c8: cr_off
||        CMPEQ   .L2    0, B2, B2                      ; c8: cb_active
||        MV      .D1X   B7, A3                         ; c8: A3 = iab_cb (0 XP)
||        MV      .D2X   A7, B19                        ; c8: B19 = iab_cr (0 XP)

          CMPEQ   .L1    0, A2, A2                      ; c9: cr_active
||        EXTU    .S1    A7, 16, 16, A18                ; c9: ia_cr
||        SHRU    .S2    B7, 16, B18                    ; c9: ib_cb

          EXTU    .S1    A3, 16, 16, A19                ; c10: ia_cb
||        MAX2    .L1    A18, A1, A3                    ; c10: ia_cr_tc
||        SHRU    .S2    B19, 16, B19                   ; c10: ib_cr
||        CMPEQ   .L2    0, B29, B6                     ; c10: bs==0?

          OR      .L2X   B2, A2, B2                     ; c11: active (0 XP)
||        MAX2    .L1    A19, A1, A1                    ; c11: ia_cb_tc
||        MVKL    .S1    _c64avc_dbk_tc0, A17           ; c11: &tc0 lo
||        MVKL    .S2    _c64avc_dbk_beta, B17          ; c11: &beta lo
||        ADDAH   .D1    A3, A3, A3                     ; c11: 3*ia_cr_tc

          ANDN    .L2    B2, B6, B2                     ; c12: B2 = active && bs!=0
||        MVKH    .S2    _c64avc_dbk_beta, B17          ; c12: B17 = &beta
||        MVKH    .S1    _c64avc_dbk_tc0, A17           ; c12: A17 = &tc0
||        SUB     .L1    A3, 1, A3                      ; c12: 3*ia_cr_tc - 1
||        ADDAH   .D1    A1, A1, A1                     ; c12: 3*ia_cb_tc

   [!B2]  B       .S2    B3                             ; c13: early return if inactive (eff c19)
||        ADD     .D1    A17, A3, A3                    ; c13: &tc0 + 3*ia_cr - 1
||        SUB     .L1    A1, 1, A1                      ; c13: 3*ia_cb_tc - 1
||        MVKL    .S1    _c64avc_dbk_alpha, A28         ; c13: &alpha lo
|| [ B2]  LDBU    .D2T2  *+B17[B18], B8                 ; c13: b_cb (lands c18)

   [ B2]  LDNW    .D1T1  *A3, A26                       ; c14: cr_w (lands c19)
||        ADD     .L1    A17, A1, A1                    ; c14: &tc0 + 3*ia_cb - 1
||        MVKH    .S1    _c64avc_dbk_alpha, A28         ; c14: A28 = &alpha
||        MVKL    .S2    0x0002, B24                    ; c14: bs4 c2 lo on B

   [ B2]  LDBU    .D1T1  *+A28[A18], A8                 ; c15: a_cr (lands c20)
|| [ B2]  LDBU    .D2T2  *+B17[B19], B9                 ; c15: b_cr (lands c20)
||        MVKL    .S1    0x0404, A3                     ; c15: 0x04040404 lo
||        MVKH    .S2    0x00020000, B24                ; c15: B24 = 0x00020002 (bs4)

   [ B2]  LDNW    .D1T1  *A1, A27                       ; c16: cb_w (lands c21)
||        MVKH    .S1    0x04040000, A3                 ; c16: A3 = 0x04040404
||        MVKL    .S2    0x0004, B16                    ; c16: lt4 c4 lo on B

   [ B2]  LDBU    .D1T1  *+A28[A19], A9                 ; c17: a_cb (lands c22)
||        CMPEQ   .L1    A16, A3, A0                    ; c17: A0 = (bs == 0x04040404)
||        MVKL    .S1    0x0100, A3                     ; c17: 0x01010100 lo
||        MVKH    .S2    0x00040000, B16                ; c17: B16 = 0x00040004

          AND     .L1X   A0, B2, A0                     ; c18: A0 = active && is_bs4 (0 XP)
||        MVKH    .S1    0x01010000, A3                 ; c18: A3 = 0x01010100

   [A0]   B       .S2    _cv_bs4_loop                   ; c19: goto bs4 (eff c25)
|| [!A0]  ADD4    .L1    A26, A3, A26                   ; c19: cr_w + [1,1,1,0]
||        MVKL    .S1    0x0002, A24                    ; c19: bs4 c2 lo on A

          PACK2   .L2    B9, B8, B23                    ; c20: [0, b_cr, 0, b_cb]
|| [A0]   MVKH    .S1    0x00020000, A24                ; c20: A24 = 0x00020002 (bs4)
|| [!A0]  MV      .D1    A26, A17                       ; c20: save cr_w
|| [!A0]  MV      .D2    B16, B24                       ; c20: B24 = 0x00040004 (lt4)
||        MVC     .S2    CSR, B22                       ; c20: save CSR for both _cv_bs4 & _cv_lt4 (B22 free)

   [!A0]  ADD4    .L1    A27, A3, A27                   ; c21: cb_w + [1,1,1,0]
||        PACKL4  .L2    B23, B23, B23                  ; c21: beta4 (ready c22 -> c23 0 XP!)
|| [!A0]  MVKL    .S1    0x0004, A24                    ; c21: lt4 c4 lo on A
||        AND     .D2    -2, B22, B16                   ; c21: clear GIE (B16 dead after c20)

          PACK2   .L1    A8, A9, A23                    ; c22: [0, a_cr, 0, a_cb]
||        PACK2   .S1    A4, A5, A18                    ; c22: seg0 P1
||        PACK2   .S2    B5, B4, B18                    ; c22: seg0 Q0
||        PACKH2  .L2    B5, B4, B5                     ; c22: seg0 Q1

          PACKL4  .L1    A23, A23, A23                  ; c23: alpha4
||        PACKH2  .S1    A4, A5, A4                     ; c23: seg0 P0
||        MV      .D1X   B23, A19                       ; c23: A19 = beta4 (0 XP)
||        MV      .D2    B18, B4                        ; c23: B4 = seg0 Q0
||        MVC     .S2    B16, CSR                       ; c23: GIE=0 before _cv_bs4 / _cv_lt4

   [!A0]  PACKH4  .L1    A26, A27, A28                  ; c24: hi = [cr3, cr1, cb3, cb1]
||        MV      .D1    A18, A5                        ; c24: A5 = seg0 P1
|| [!A0]  MVKH    .S1    0x00040000, A24                ; c24: A24 = 0x00040004 (lt4)

          PACKL4  .L1    A17, A27, A3                   ; c25: lo = [cr2, X, cb2, X]

          PACKL4  .L1    A28, A28, A26                  ; c26: tc1

          PACKH4  .L1    A3, A3, A27                    ; c27: tc2

          PACKH4  .L1    A28, A28, A28                  ; c28: tc3

_cv_lt4_loop:
          EXTU    .S2    B29, 24, 24, B2                ; c0: S1: b
||        SUBABS4 .L1    A5, A4, A7                     ; c0: S1: dp (same side -> 0 XP)
||        UNPKLU4 .S1    A6, A2                         ; c0: S2: t_lo
||        SUBABS4 .L2    B5, B4, B7                     ; c0: S1: dq (same side -> 0 XP)
||        ZERO    .D1    A17                            ; c0: S1: tc4 = 0 if b==0
||        SUB     .D2    B0, 1, B0                      ; c0: cnt-- (4->3,2,1,0)

          SUBABS4 .L1X   A4, B4, A18                    ; c1: S1: d0 (0 XP)
||        CMPGTU4 .S1    A19, A7, A7                    ; c1: S1: m_p
||        UNPKHU4 .L2X   A4, B8                         ; c1: S1: hi_p0 (0 XP)
||        CMPGTU4 .S2    B23, B7, B7                    ; c1: S1: m_q
||        SUB2    .D1    A25, A2, A3                    ; c1: S2: nt_lo
||        SUB     .D2    B2, 2, B16                     ; c1: S1: B16==0 iff b==2

          MAX2    .L1    A30, A3, A30                   ; c2: S2: d_lo
||        CMPGTU4 .S1    A23, A18, A6                   ; c2: S1: m_0
||        UNPKHU4 .L2    B4, B6                         ; c2: S1: hi_q0
||        UNPKHU4 .S2X   A6, B26                        ; c2: S2: t_hi (reads old A6; 0 XP; 2X=A6)
|| [B2]   MV      .D1    A26, A17                       ; c2: S1: if b!=0, tc4 = tc1
||        SUB     .D2    B2, 3, B2                      ; c2: S1: B2==0 iff b==3 (reads old B2)

          MIN2    .L1    A30, A2, A30                   ; c3: S2: d_lo
||        UNPKLU4 .S1    A4, A8                         ; c3: S1: lo_p0
||        AND     .D1    A6, A7, A6                     ; c3: S1: m_0p
||        UNPKHU4 .L2X   A5, B9                         ; c3: S1: hi_p1 (0 XP; 2X=A5)
||        UNPKHU4 .S2    B5, B19                        ; c3: S1: hi_q1
||        SUB2    .D2    B25, B26, B27                  ; c3: S2: nt_hi

          ADD2    .L1    A31, A30, A2                   ; c4: S2: np0_lo
||        UNPKLU4 .S1X   B4, A7                         ; c4: S1: lo_q0 (0 XP)
||        SUB2    .D1    A29, A30, A3                   ; c4: S2: nq0_lo
||        MAX2    .L2    B30, B27, B30                  ; c4: S2: d_hi
||        SHRU    .S2    B29, 8, B29                    ; c4: S1: bs >>= 8
||        SUB2    .D2    B6, B8, B18                    ; c4: S1: hi_dqp
||        MVD     .M2    B16, B2                        ; c4: S1: B2 = (b==2) flag (lands c8!)

          AND     .L1X   A6, B7, A6                     ; c5: S1: m = m_0p & m_q (0 XP)
||        SUB2    .S1    A7, A8, A16                    ; c5: S1: lo_dqp
|| [B0]   LDW     .D1T1  *A20++[A21], A5                ; c5: S0: next row0 p (lands c10)
||        MIN2    .L2    B30, B26, B30                  ; c5: S2: d_hi
||        ADD2    .S2    B18, B18, B18                  ; c5: S1: hi_d2
|| [B0]   LDW     .D2T2  *B20++[B21], B4                ; c5: S0: next row0 q (lands c10)

          XPND4   .M1    A6, A6                         ; c6: S1: M (lands c8)
||        UNPKLU4 .L1    A5, A9                         ; c6: S1: lo_p1 (old A5 valid until c10)
||        UNPKLU4 .S1X   B5, A18                        ; c6: S1: lo_q1 (old B5 valid until c11; 0 XP)
|| [B0]   LDW     .D1T1  *A20++[A21], A4                ; c6: S0: next row1 p (lands c11)
||        ADD2    .L2    B31, B30, B26                  ; c6: S2: np0_hi
|| [B0]   B       .S2    _cv_lt4_loop                   ; c6: loop back if cnt!=0 (eff c12=c0)
|| [B0]   LDW     .D2T2  *B20++[B21], B5                ; c6: S0: next row1 q (lands c11)

          ADD2    .L1    A16, A16, A16                  ; c7: S1: lo_d2
||        SUB2    .S1    A9, A18, A9                    ; c7: S1: lo_dpq1
|| [!B2]  MV      .D1    A28, A17                       ; c7: S1: if b==3, tc4 = tc3
||        SUB2    .L2    B28, B30, B27                  ; c7: S2: nq0_hi
||        SPACKU4 .S2X   B26, A2, B26                   ; c7: S2: P0_out (0 XP)
||        SUB2    .D2    B9, B19, B9                    ; c7: S1: hi_dpq1

          ADD2    .L1    A16, A16, A16                  ; c8: S1: lo_d4
||        ADD2    .S1    A9, A24, A9                    ; c8: S1: lo_dpq1 + 4
|| [!B2]  MV      .D1    A27, A17                       ; c8: S1: if b==2, tc4 = tc2
||        ADD2    .L2    B18, B18, B18                  ; c8: S1: hi_d4
||        SPACKU4 .S2X   B27, A3, B16                   ; c8: S2: Q0_out (0 XP)
||        ADD2    .D2    B9, B24, B9                    ; c8: S1: hi_dpq1 + 4

          ADD2    .L1    A16, A9, A16                   ; c9: S1: lo_s
||        AND     .S1    A17, A6, A6                    ; c9: S1: tc4_m = tc4 & M
||        MV      .D1    A8, A31                        ; c9: S1: save lo_p0
||        PACK2   .L2    B16, B26, B17                  ; c9: S2: out0 = [q0_r0, p0_r0]
||        PACKH2  .S2    B16, B26, B19                  ; c9: S2: out1 = [q0_r1, p0_r1]
||        ADD2    .D2    B18, B9, B18                   ; c9: S1: hi_s

          MV      .L1    A7, A29                        ; c10: S1: save lo_q0
||        SHR2    .S1    A16, 3, A30                    ; c10: S1: lo_v
|| [B1]   STNW    .D1T2  B17, *A22++[A21]               ; c10: S2: store row0
||        MV      .L2    B8, B31                        ; c10: S1: save hi_p0
||        SHR2    .S2    B18, 3, B30                    ; c10: S1: hi_v
||        MV      .D2    B6, B28                        ; c10: S1: save hi_q0

          PACK2   .L1    A4, A5, A5                     ; c11: S0: next P1
||        PACKH2  .S1    A4, A5, A4                     ; c11: S0: next P0
|| [B1]   STNW    .D1T2  B19, *A22++[A21]               ; c11: S2: store row1
||        PACK2   .L2    B5, B4, B4                     ; c11: S0: next Q0
||        PACKH2  .S2    B5, B4, B5                     ; c11: S0: next Q1
||        MVK     .D2    1, B1                          ; c11: enable stores from iter 1

; Epilog: finish seg 3 + return overlapped
          UNPKLU4 .S1    A6, A2                         ; c0: t_lo

          SUB2    .D1    A25, A2, A3                    ; c1: nt_lo

          MAX2    .L1    A30, A3, A30                   ; c2: d_lo
||        UNPKHU4 .S2X   A6, B26                        ; c2: t_hi (0 XP)

          MIN2    .L1    A30, A2, A30                   ; c3: d_lo
||        SUB2    .D2    B25, B26, B27                  ; c3: nt_hi

          ADD2    .L1    A31, A30, A2                   ; c4: np0_lo
||        SUB2    .D1    A29, A30, A3                   ; c4: nq0_lo
||        MAX2    .L2    B30, B27, B30                  ; c4: d_hi

          MIN2    .L2    B30, B26, B30                  ; c5: d_hi

          B       .S2    B3                             ; c6: return (eff c12)
||        ADD2    .L2    B31, B30, B26                  ; c6: np0_hi

          SUB2    .L2    B28, B30, B27                  ; c7: nq0_hi
||        SPACKU4 .S2X   B26, A2, B26                   ; c7: P0_out (0 XP)

          SPACKU4 .S2X   B27, A3, B16                   ; c8: Q0_out (0 XP)

          PACK2   .L2    B16, B26, B17                  ; c9: out0
||        PACKH2  .S2    B16, B26, B19                  ; c9: out1

          STNW    .D1T2  B17, *A22++[A21]               ; c10: store seg3 row0
||        MVC     .S2    B22, CSR                       ; c10: restore CSR (in B B3 delay slot)

          STNW    .D1T2  B19, *A22++[A21]               ; c11: store seg3 row1

_cv_bs4_loop:
          SUBABS4 .L1    A5, A4, A7                     ; c0: S1: dp (same side)
||        UNPKLU4 .S1    A4, A8                         ; c0: S1: lo_p0
||        MV      .D1    A4, A31                        ; c0: S1: hold P0
||        SUBABS4 .L2    B5, B4, B7                     ; c0: S1: dq (same side)
||        SPACKU4 .S2X   B28, A28, B2                   ; c0: S2: np0 (0 XP)
||        SUB     .D2    B0, 1, B0                      ; c0: cnt-- (4->3,2,1,0)

          SUBABS4 .L1X   A4, B4, A18                    ; c1: S1: d0 (0 XP)
||        CMPGTU4 .S1    A19, A7, A7                    ; c1: S1: m_p
||        ANDN    .D1    A26, A27, A0                   ; c1: S2: P0 & ~M
||        UNPKHU4 .L2X   A4, B8                         ; c1: S1: hi_p0 (0 XP; 2X=A4)
||        AND     .D2    B2, B27, B2                    ; c1: S2: np0 & M

          UNPKLU4 .L1    A5, A9                         ; c2: S1: lo_p1
||        CMPGTU4 .S1    A23, A18, A6                   ; c2: S1: m_0
||        UNPKHU4 .L2X   A5, B9                         ; c2: S1: hi_p1 (0 XP; 2X=A5)
||        CMPGTU4 .S2    B23, B7, B7                    ; c2: S1: m_q

          ADD2    .L1    A9, A9, A16                    ; c3: S1: 2*lo_p1
||        UNPKLU4 .S1X   B4, A1                         ; c3: S1: lo_q0 (0 XP)
||        AND     .D1    A6, A7, A6                     ; c3: S1: m_0p
||        UNPKHU4 .L2    B4, B6                         ; c3: S1: hi_q0
||        SPACKU4 .S2X   B29, A29, B16                  ; c3: S2: nq0 (0 XP; 2X=A29)
||        ANDN    .D2    B26, B27, B17                  ; c3: S2: Q0 & ~M

          AND     .L1X   A6, B7, A6                     ; c4: S1: m (0 XP; 1X=B7)
||        ADD2    .S1    A1, A9, A1                     ; c4: S1: lo_q0 + lo_p1
||        OR      .L2X   B2, A0, B2                     ; c4: S2: P0_out on B (0 XP; 2X=A0)
||        UNPKHU4 .S2    B5, B19                        ; c4: S1: hi_q1
||        AND     .D2    B16, B27, B16                  ; c4: S2: nq0 & M

          XPND4   .M1    A6, A27                        ; c5: S1: M on A (lands c7)
||        UNPKLU4 .S1X   B5, A18                        ; c5: S1: lo_q1 (old B5 valid until c11; 0 XP)
|| [B0]   LDW     .D1T1  *A20++[A21], A5                ; c5: S0: next row0 p (lands c10)
||        OR      .L2    B16, B17, B16                  ; c5: S2: Q0_out on B
||        ADD2    .S2    B9, B9, B18                    ; c5: S1: 2*hi_p1
|| [B0]   LDW     .D2T2  *B20++[B21], B4                ; c5: S0: next row0 q (lands c10)

          XPND4   .M2X   A6, B27                        ; c6: S1: M on B (0 XP, lands c8)
||        ADD2    .L1    A8, A18, A8                    ; c6: S1: lo_p0 + lo_q1
||        ADD2    .S1    A18, A18, A18                  ; c6: S1: 2*lo_q1
|| [B0]   LDW     .D1T1  *A20++[A21], A4                ; c6: S0: next row1 p (lands c11)
||        ADD2    .L2    B8, B19, B8                    ; c6: S1: hi_p0 + hi_q1
|| [B0]   B       .S2    _cv_bs4_loop                   ; c6: loop back if cnt!=0 (eff c12=c0)
|| [B0]   LDW     .D2T2  *B20++[B21], B5                ; c6: S0: next row1 q (lands c11)

          ADD2    .L1    A16, A8, A16                   ; c7: S1: 2*lo_p1 + lo_p0 + lo_q1
||        ADD2    .D1    A18, A1, A18                   ; c7: S1: 2*lo_q1 + lo_q0 + lo_p1
||        ADD2    .L2    B18, B8, B18                   ; c7: S1: 2*hi_p1 + hi_p0 + hi_q1
||        ADD2    .S2    B6, B9, B6                     ; c7: S1: hi_q0 + hi_p1
||        ADD2    .D2    B19, B19, B19                  ; c7: S1: 2*hi_q1

          ADD2    .L1    A16, A24, A16                  ; c8: S1: lo_p0_sum + 2
||        ADD2    .S1    A18, A24, A18                  ; c8: S1: lo_q0_sum + 2
||        MV      .D1    A31, A26                       ; c8: S1: save P0
||        ADD2    .L2    B19, B6, B19                   ; c8: S1: 2*hi_q1 + hi_q0 + hi_p1
||        ADD2    .S2    B18, B24, B18                  ; c8: S1: hi_p0_sum + 2
||        MV      .D2    B4, B26                        ; c8: S1: save Q0 (old B4 valid until c10)

          SHR2    .S1    A16, 2, A28                    ; c9: S1: np0_lo
||        PACK2   .L2    B16, B2, B17                   ; c9: S2: out0
||        SHR2    .S2    B18, 2, B28                    ; c9: S1: np0_hi
||        ADD2    .D2    B19, B24, B19                  ; c9: S1: hi_q0_sum + 2

          SHR2    .S1    A18, 2, A29                    ; c10: S1: nq0_lo
|| [B1]   STNW    .D1T2  B17, *A22++[A21]               ; c10: S2: store row0
||        PACKH2  .L2    B16, B2, B2                    ; c10: S2: out1
||        SHR2    .S2    B19, 2, B29                    ; c10: S1: nq0_hi

          PACK2   .L1    A4, A5, A5                     ; c11: S0: next P1
||        PACKH2  .S1    A4, A5, A4                     ; c11: S0: next P0
|| [B1]   STNW    .D1T2  B2, *A22++[A21]                ; c11: S2: store row1
||        PACK2   .L2    B5, B4, B4                     ; c11: S0: next Q0
||        PACKH2  .S2    B5, B4, B5                     ; c11: S0: next Q1
||        MVK     .D2    1, B1                          ; c11: enable stores from iter 1

; Epilog: finish seg 3 + return overlapped
          SPACKU4 .S2X   B28, A28, B2                   ; c0: np0 (0 XP)
||        ANDN    .D1    A26, A27, A0                   ; c0: P0 & ~M

          SPACKU4 .S2X   B29, A29, B16                  ; c1: nq0 (0 XP)
||        AND     .D2    B2, B27, B2                    ; c1: np0 & M

          AND     .D2    B16, B27, B16                  ; c2: nq0 & M
||        ANDN    .L2    B26, B27, B17                  ; c2: Q0 & ~M

          B       .S2    B3                             ; c3: return (eff c9)
||        OR      .L2X   B2, A0, B2                     ; c3: P0_out (0 XP)
||        OR      .D2    B16, B17, B16                  ; c3: Q0_out

          PACK2   .L2    B16, B2, B17                   ; c4: out0
||        PACKH2  .S2    B16, B2, B2                    ; c4: out1

          MVC     .S2    B22, CSR                       ; c5: restore CSR (in B B3 delay slot)
          NOP                                               ; c6
          STNW    .D1T2  B17, *A22++[A21]               ; c7: store seg3 row0

          STNW    .D1T2  B2, *A22++[A21]                ; c8: store seg3 row1


; ============================================================================
; _dbk_luma_h_lt4(p0_row=A4, q0_row=B4, bs_packed=A6, qp_avg=B6, ab_off=A8)
;   Zero stack frame, 2-stage bank-conflict-free pipelined 4-seg loop (II=18).
; ============================================================================
        .sect   ".c64avc_hot:_dbk_luma_h_lt4"
        .global _dbk_luma_h_lt4
_dbk_luma_h_lt4:
          EXT     .S1    A8, 24, 24, A3                 ; c0: a_off (int8)
||        PACK2   .L2    B6, B6, B7                     ; c0: qp2 = [qp, qp]
||        MVKL    .S2    0x0033, B9                     ; c0: c51 lo
||        MV      .L1    A4, A20                        ; c0: p0_ld
||        MV      .D1    A4, A27                        ; c0: p0_st
||        MV      .D2    B4, B20                        ; c0: q0_ld

          EXT     .S1    A8, 16, 24, A7                 ; c1: b_off (int8)
||        MVKH    .S2    0x00330000, B9                 ; c1: B9 = 0x00330033
||        ZERO    .L1    A26                            ; c1: zero_a = 0
||        ZERO    .L2    B26                            ; c1: zero_b = 0
||        MV      .D2    B4, B27                        ; c1: q0_st

          PACK2   .L1    A7, A3, A3                     ; c2: ab2 = [b_off, a_off]
||        MVK     .S1    1280, A5                       ; c2: DBK_STRIDE on A (.S1 for 16-bit)
||        MVK     .S2    1280, B5                       ; c2: DBK_STRIDE on B (.S2 for 16-bit)

          MVKL    .S1    _c64avc_dbk_alpha, A16         ; c3: &alpha lo
||        MVKL    .S2    _c64avc_dbk_beta, B16          ; c3: &beta lo
||        SUB     .D1    A4, A5, A21                    ; c3: p1_ld = p0 - 1280
||        ADD     .D2    B4, B5, B21                    ; c3: q1_ld = q0 + 1280

          ADD2    .L2X   B7, A3, B7                     ; c4: qp2 + ab2 (0 XP)
||        MVKH    .S1    _c64avc_dbk_alpha, A16         ; c4: &alpha hi
||        MVKH    .S2    _c64avc_dbk_beta, B16          ; c4: &beta hi
||        SUB     .D1    A21, A5, A22                   ; c4: p2_ld = p0 - 2560
||        ADD     .D2    B21, B5, B22                   ; c4: q2_ld = q0 + 2560
||        MV      .L1    A21, A28                       ; c4: p1_st

          MAX2    .L2    B7, B26, B7                    ; c5: max(qp+ab, 0)
||        MVKL    .S2    0x0010, B8                     ; c5: c16 lo
||        MVKL    .S1    0x0101, A24                    ; c5: ones_a lo
||        MV      .D2X   A6, B29                        ; c5: bs_b = bs_packed (arg A6 -> 0 XP)

          MIN2    .L2    B7, B9, B7                     ; c6: iab = [ib, ia]
||        MVKH    .S2    0x00100000, B8                 ; c6: B8 = 0x00100010
||        MVKH    .S1    0x01010000, A24                ; c6: A24 = 0x01010101
||        MVK     .D2    3, B0                          ; c6: B0 = 3 (4 segs)
||        MV      .L1    A21, A28                       ; c6: p1_st

          CMPGT2  .S2    B8, B7, B2                     ; c7: ia<16 || ib<16
||        CMPEQ   .L2    0, B29, B18                    ; c7: bs == 0?
||        MVKL    .S1    _c64avc_dbk_tc0, A17           ; c7: &tc0 lo
||        MV      .D2    B26, B1                        ; c7: B1 = 0 (suppress iter 0 stores)

          OR      .L2    B2, B18, B2                    ; c8: B2 = early_exit
||        SHRU    .S2    B7, 16, B5                     ; c8: ib on B
||        MV      .L1X   B7, A7                         ; c8: iab on A (0 XP)
||        MVKH    .S1    _c64avc_dbk_tc0, A17           ; c8: &tc0 hi
||        MV      .D2    B21, B28                       ; c8: q1_st

   [B2]   B       .S2    B3                             ; c9: early return if alpha==0||beta==0||bs==0 (eff c15)
||        LDBU    .D2T2  *+B16[B5], B7                  ; c9: beta (lands c14)
||        EXTU    .S1    A7, 16, 16, A5                 ; c9: ia on A

          LDBU    .D1T1  *+A16[A5], A7                  ; c10: alpha (lands c15)
||        ADD     .L1    A5, A5, A9                     ; c10: 2*ia
||        MVKL    .S1    0x0004, A25                    ; c10: c4_a lo

          ADD     .L1    A9, A5, A9                     ; c11: 3*ia
||        MVKH    .S1    0x00040000, A25                ; c11: A25 = 0x00040004

          SUB     .L1    A9, 1, A9                      ; c12: 3*ia - 1

          ADD     .D1    A17, A9, A9                    ; c13: &tc0[ia][0] - 1

   [!B2]  LDNW    .D1T2  *A9, B19                       ; c14: tc_w_b = [tc3,tc2,tc1,X] (lands c19; read >= t=3)
||        PACK2   .L2    B7, B7, B7                     ; c14: beta2 = [0,b,0,b]

          PACKL4  .L2    B7, B7, B23                    ; c15: beta4_b
||        PACK2   .L1    A7, A7, A7                     ; c15: alpha2 = [0,a,0,a]
||        MVC     .S2    CSR, B2                        ; c15: save CSR for _lh_lt4_loop (B2 free)

          PACKL4  .L1    A7, A7, A23                    ; c16: alpha4_a
||        AND     .L2    -2, B2, B16                    ; c16: clear GIE (B16 dead until c0)

          MV      .D1X   B23, A19                       ; c17: beta4_a (0 XP; loop starts c18 -> B19 lands at t=1!)
||        MVC     .S2    B16, CSR                       ; c17: GIE=0 before _lh_lt4_loop

_lh_lt4_loop:
          LDW     .D2T2  *B21++, B6                     ; c0: S0: Q1
||        EXTU    .S2    B29, 24, 24, B16               ; c0: S0: b = bs & 0xFF
||        ROTL    .M2    B29, 24, B29                   ; c0: S0: bs = rotl(bs, 24)
||        SADDU4  .S1    A6, A29, A6                    ; c0: S1: sat(P1+tc0_p)
||        SUB4    .L1    A6, A9, A9                     ; c0: S1: sat(P1-tc0_p)
||        UNPKLU4 .L2X   A18, B17                       ; c0: S1: t_lo
||        SUB2    .D1    A26, A16, A17                  ; c0: S1: -t_hi

          LDW     .D2T2  *B20++, B24                    ; c1: S0: Q0
||        CMPGTU4 .S2    B16, B26, B16                  ; c1: S0: 1 if b!=0 else 0
||        MPY     .M2    8, B16, B6                     ; c1: S0: b * 8 on .M2
||        MINU4   .L2    B6, B7, B18                    ; c1: S1: min(Q1,tc0_q)
||        MAX2    .L1    A5, A17, A5                    ; c1: S1: max(hi_v,-t_hi)

          LDW     .D1T1  *A20++, A7                     ; c2: S0: P0
||        SUB     .D2    B26, B16, B7                   ; c2: S0: -1 if b!=0 else 0
||        SADDU4  .S2    B6, B7, B16                    ; c2: S1: sat(Q1+tc0_q)
||        SUB4    .L2    B6, B18, B18                   ; c2: S1: sat(Q1-tc0_q)
||        MIN2    .L1    A5, A16, A16                   ; c2: S1: d_hi

          LDW     .D1T1  *A21++, A6                     ; c3: S0: P1
||        SHRU    .S2    B19, B6, B6                    ; c3: S0: tc_w >> (b*8)
||        SUB4    .L1    A7, A8, A3                     ; c3: S1: X_p
||        MAXU4   .L2    B9, B18, B18                   ; c3: S1: max(X_q,lo_q)
||        SUB2    .D2    B26, B17, B9                   ; c3: S1: -t_lo
||        SUB2    .S1    A3, A16, A5                    ; c3: S1: hi_q0 - d_hi

          LDW     .D2T2  *B22++, B16                    ; c4: S0: Q2
||        EXTU    .S2    B6, 24, 24, B8                 ; c4: S0: tc0 byte
||        MAXU4   .L1    A3, A9, A3                     ; c4: S1: max(X_p,lo_p)
||        MAX2    .L2    B8, B9, B9                     ; c4: S1: max(lo_v,-t_lo)
||        ADD2    .D1    A4, A16, A9                    ; c4: S1: hi_p0 + d_hi

          LDW     .D1T1  *A22++, A18                    ; c5: S0: P2
||        MPYU    .M2X   B8, A24, B25                   ; c5: S0: tc0 * 0x0101 on .M2X
||        MINU4   .L1    A3, A6, A3                     ; c5: S1: P1_out
||        UNPKHU4 .S1X   B6, A8                         ; c5: S0: hi_q1
||        UNPKLU4 .S2    B6, B9                         ; c5: S0: lo_q1
||        MIN2    .L2    B9, B17, B17                   ; c5: S1: d_lo

          SUBABS4 .L2    B6, B24, B30                   ; c6: S0: dq1 = |Q1-Q0|
||        UNPKHU4 .S1X   B24, A3                        ; c6: S0: hi_q0
||        UNPKLU4 .S2    B24, B4                        ; c6: S0: lo_q0
||        SUB2    .D2    B4, B17, B8                    ; c6: S1: lo_q0 - d_lo
|| [B1]   STW     .D1T1  A3, *A28++                     ; c6: S1: store P1

          SUBABS4 .L1X   A7, B24, A16                   ; c7: S0: d0 = |P0-Q0|
||        CMPGTU4 .S2    B23, B30, B30                  ; c7: S0: beta > |Q1-Q0|
||        AVGU4   .M1X   A7, B24, A16                   ; c7: S0: avg = (P0+Q0+1)>>1
||        UNPKHU4 .S1    A7, A4                         ; c7: S0: hi_p0
||        UNPKLU4 .L2X   A7, B5                         ; c7: S0: lo_p0
||        ADD2    .D2    B5, B17, B17                   ; c7: S1: lo_p0 + d_lo

          SUBABS4 .L1    A6, A7, A18                    ; c8: S0: dp1 = |P1-P0|
||        CMPGTU4 .S1    A23, A16, A17                  ; c8: S0: alpha > |P0-Q0|
||        AND     .D2    B30, B7, B18                   ; c8: S0: mq & (b!=0)
||        PACK2   .S2    B25, B25, B7                   ; c8: S0: tc04 on B
||        MINU4   .L2    B18, B16, B25                  ; c8: S1: Q1_out
||        SUB2    .D1    A3, A4, A29                    ; c8: S0: hi_q0 - hi_p0

          SUBABS4 .L2    B16, B24, B30                  ; c9: S0: aqd = |Q2-Q0|
||        CMPGTU4 .S1    A19, A18, A29                  ; c9: S0: beta > |P1-P0|
||        UNPKLU4 .S2X   A6, B31                        ; c9: S0: lo_p1
||        ADD2    .D1    A29, A29, A30                  ; c9: S0: 2*(hi_q0-hi_p0)
||        SUB2    .D2    B4, B5, B24                    ; c9: S0: lo_q0 - lo_p0

          SUBABS4 .L1    A18, A7, A7                    ; c10: S0: apd = |P2-P0|
||        CMPGTU4 .S2    B23, B30, B9                   ; c10: S0: aq = beta > |Q2-Q0|
||        AND     .D1    A17, A29, A17                  ; c10: S0: m0 & mp
||        AVGU4   .M1    A18, A16, A7                   ; c10: S0: (P2+avg+1)>>1
||        AVGU4   .M2X   B16, A16, B16                  ; c10: S0: (Q2+avg+1)>>1
||        UNPKHU4 .S1    A6, A29                        ; c10: S0: hi_p1
||        SUB2    .L2    B31, B9, B25                   ; c10: S0: lo_p1 - lo_q1
|| [B1]   STW     .D2T2  B25, *B28++                    ; c10: S1: store Q1

          CMPGTU4 .S1    A19, A7, A31                   ; c11: S0: ap = beta > |P2-P0|
||        AND     .D1X   A17, B18, A30                  ; c11: S0: m on A
||        XOR     .S2X   B16, A16, B24                  ; c11: S0: Q2 ^ avg
||        ADD2    .L1    A30, A30, A17                  ; c11: S0: 4*(hi_q0-hi_p0)
||        ADD2    .D2    B24, B24, B18                  ; c11: S0: 2*(lo_q0-lo_p0)

          AND     .D1    A31, A30, A18                  ; c12: S0: m & ap
||        XPND4   .M1    A30, A8                        ; c12: S0: M
||        XOR     .L1    A18, A16, A16                  ; c12: S0: P2 ^ avg
||        ADD2    .D2X   B25, A25, B17                  ; c12: S0: lo_p1-lo_q1+4
||        SPACKU4 .S1X   A9, B17, A9                    ; c12: S1: P0_out on A
|| [B0]   B       .S2    _lh_lt4_loop                   ; c12: loop back if cnt!=0

          AND     .D1X   A30, B9, A18                   ; c13: S0: m & aq
||        XPND4   .M1    A18, A16                       ; c13: S0: MP
||        AND     .S2X   B24, A24, B9                   ; c13: S0: (Q2^avg)&1
||        SUB2    .L1    A29, A8, A29                   ; c13: S0: hi_p1 - hi_q1
|| [B0]   SUB     .D2    B0, 1, B0                      ; c13: cnt--

          XPND4   .M1    A18, A17                       ; c14: S0: MQ
||        AND     .D1X   A8, B7, A18                    ; c14: S0: tc04 & M
||        AND     .S1    A16, A24, A8                   ; c14: S0: (P2^avg)&1
||        SUB4    .L2    B16, B9, B9                    ; c14: S0: X_q
||        ADD2    .L1    A29, A25, A29                  ; c14: S0: hi_p1-hi_q1+4
||        ADD2    .D2    B18, B18, B16                  ; c14: S0: 4*(lo_q0-lo_p0)

          SUB4    .L1    A18, A16, A5                   ; c15: S0: tc0_m + (MP&1)
||        ADD2    .D1    A17, A29, A18                  ; c15: S0: hi_s
||        ADD2    .D2    B16, B17, B8                   ; c15: S0: lo_s
||        SPACKU4 .S1X   A5, B8, A29                    ; c15: S1: Q0_out on A

          SUB4    .L1    A5, A17, A18                   ; c16: S0: tc4_m = tc0_m + (MP&1) + (MQ&1)
||        AND     .D1X   A16, B7, A29                   ; c16: S0: tc0_p
||        SHR2    .S1    A18, 3, A5                     ; c16: S0: hi_v
||        SHR2    .S2    B8, 3, B8                      ; c16: S0: lo_v
|| [B1]   STW     .D2T1  A29, *B27++                    ; c16: S1: store Q0

          MINU4   .L1    A6, A29, A9                    ; c17: S0: min(P1,tc0_p)
||        AND     .S2X   B7, A17, B7                    ; c17: S0: tc0_q
||        UNPKHU4 .S1    A18, A16                       ; c17: S0: t_hi
|| [B1]   STW     .D1T1  A9, *A27++                     ; c17: S1: store P0
||        MVK     .D2    1, B1                          ; c17: enable stores from iter 1

_lh_lt4_epi:
          SADDU4  .S1    A6, A29, A6                    ; c0: S1: sat(P1+tc0_p)
||        SUB4    .L1    A6, A9, A9                     ; c0: S1: sat(P1-tc0_p)
||        UNPKLU4 .L2X   A18, B17                       ; c0: S1: t_lo
||        SUB2    .D1    A26, A16, A17                  ; c0: S1: -t_hi

          MINU4   .L2    B6, B7, B18                    ; c1: S1: min(Q1,tc0_q)
||        MAX2    .L1    A5, A17, A5                    ; c1: S1: max(hi_v,-t_hi)

          SADDU4  .S2    B6, B7, B16                    ; c2: S1: sat(Q1+tc0_q)
||        SUB4    .L2    B6, B18, B18                   ; c2: S1: sat(Q1-tc0_q)
||        MIN2    .L1    A5, A16, A16                   ; c2: S1: d_hi

          SUB4    .L1    A7, A8, A3                     ; c3: S1: X_p
||        MAXU4   .L2    B9, B18, B18                   ; c3: S1: max(X_q,lo_q)
||        SUB2    .D2    B26, B17, B9                   ; c3: S1: -t_lo
||        SUB2    .S1    A3, A16, A5                    ; c3: S1: hi_q0 - d_hi

          MAXU4   .L1    A3, A9, A3                     ; c4: S1: max(X_p,lo_p)
||        MAX2    .L2    B8, B9, B9                     ; c4: S1: max(lo_v,-t_lo)
||        ADD2    .D1    A4, A16, A9                    ; c4: S1: hi_p0 + d_hi

          MINU4   .L1    A3, A6, A3                     ; c5: S1: P1_out
||        MIN2    .L2    B9, B17, B17                   ; c5: S1: d_lo

          SUB2    .D2    B4, B17, B8                    ; c6: S1: lo_q0 - d_lo
||        STW     .D1T1  A3, *A28++                     ; c6: S1: store P1

          ADD2    .D2    B5, B17, B17                   ; c7: S1: lo_p0 + d_lo

          MINU4   .L2    B18, B16, B25                  ; c8: S1: Q1_out

          NOP                                               ; c9
          STW     .D2T2  B25, *B28++                    ; c10: S1: store Q1

          NOP                                               ; c11
          SPACKU4 .S1X   A9, B17, A9                    ; c12: S1: P0_out on A
||        B       .S2    B3                             ; c12: return to caller (eff c18)

          MVC     .S2    B2, CSR                        ; c13: restore CSR (in B B3 delay slot)
          NOP                                               ; c14
          SPACKU4 .S1X   A5, B8, A29                    ; c15: S1: Q0_out on A

          STW     .D2T1  A29, *B27++                    ; c16: S1: store Q0

          STW     .D1T1  A9, *A27++                     ; c17: S1: store P0


; ============================================================================
; _dbk_luma_v_lt4(q0_col=A4, bs_packed=B4, qp_avg=A6, ab_off=B6)
;   Zero stack frame, 2-stage bank-conflict-free pipelined 4-seg loop (II=23).
; ============================================================================
        .sect   ".c64avc_hot:_dbk_luma_v_lt4"
        .global _dbk_luma_v_lt4
_dbk_luma_v_lt4:
          EXT     .S2    B6, 24, 24, B7                 ; c0: a_off (int8)
||        PACK2   .L1    A6, A6, A7                     ; c0: qp2 = [qp, qp]
||        MVKL    .S1    0x0033, A9                     ; c0: c51 lo
||        SUB     .D1    A4, 4, A20                     ; c0: p_ld = q0_col - 4
||        MV      .D2X   A4, B20                        ; c0: q_ld = q0_col (arg A4 -> 0 XP)
||        MV      .L2    B4, B29                        ; c0: bs_b = bs_packed

          EXT     .S2    B6, 16, 24, B8                 ; c1: b_off (int8)
||        MVKH    .S1    0x00330000, A9                 ; c1: A9 = 0x00330033
||        SUB     .D1    A4, 2, A22                     ; c1: st_ptr = q0_col - 2
||        ZERO    .L1    A26                            ; c1: zero_a = 0
||        ZERO    .L2    B26                            ; c1: zero_b = 0

          PACK2   .L2    B8, B7, B7                     ; c2: ab2 = [b_off, a_off] on B
||        MVKL    .S1    _c64avc_dbk_alpha, A16         ; c2: &alpha lo
||        MVKL    .S2    _c64avc_dbk_beta, B16          ; c2: &beta lo
||        MVK     .D2    3, B0                          ; c2: B0 = 3 (4 segs)

          MVKH    .S1    _c64avc_dbk_alpha, A16         ; c3: &alpha hi
||        MVKH    .S2    _c64avc_dbk_beta, B16          ; c3: &beta hi
||        MV      .D2    B26, B1                        ; c3: B1 = 0 (suppress iter 0 stores)

          ADD2    .L1X   A7, B7, A7                     ; c4: qp2 + ab2 (0 XP)
||        MVKL    .S1    0x0010, A8                     ; c4: c16 lo
||        MVKL    .S2    _c64avc_dbk_tc0, B17           ; c4: &tc0 lo

          MAX2    .L1    A7, A26, A7                    ; c5: max(qp+ab, 0)
||        MVKH    .S1    0x00100000, A8                 ; c5: A8 = 0x00100010
||        MVKH    .S2    _c64avc_dbk_tc0, B17           ; c5: &tc0 hi

          MIN2    .L1    A7, A9, A7                     ; c6: iab = [ib, ia] on A
||        CMPEQ   .L2    0, B29, B18                    ; c6: bs == 0?
||        MVKL    .S1    0x0101, A24                    ; c6: ones_a lo
||        MVK     .S2    320, B21                       ; c6: st_w_b = 320 (.S2 for 16-bit)

          CMPGT2  .S1    A8, A7, A2                     ; c7: ia<16 || ib<16

          MV      .L2X   A7, B7                         ; c8: iab on B (0 XP)
||        EXTU    .S1    A7, 16, 16, A5                 ; c8: ia on A

          OR      .L2X   B18, A2, B2                    ; c9: B2 = early_exit (0 XP)
||        LDBU    .D1T1  *+A16[A5], A7                  ; c9: alpha (lands c14)
||        SHRU    .S2    B7, 16, B5                     ; c9: ib on B
||        ADD     .L1    A5, A5, A9                     ; c9: 2*ia
||        MVK     .S1    320, A21                       ; c9: st_w_a = 320 (.S1 for 16-bit)

   [B2]   B       .S2    B3                             ; c10: early return if alpha==0||beta==0||bs==0 (eff c16)
||        LDBU    .D2T2  *+B16[B5], B7                  ; c10: beta (lands c15)
||        ADD     .L1    A9, A5, A9                     ; c10: 3*ia
||        MVKH    .S1    0x01010000, A24                ; c10: A24 = 0x01010101

          SUB     .L1    A9, 1, A9                      ; c11: 3*ia - 1
||        MVKL    .S1    0x0004, A25                    ; c11: c4_a lo

          MVKH    .S1    0x00040000, A25                ; c12: A25 = 0x00040004

          ADD     .L2X   B17, A9, B9                    ; c13: &tc0[ia][0] - 1 (0 XP)

   [!B2]  LDNW    .D2T2  *B9, B19                       ; c14: tc_w_b = [tc3,tc2,tc1,X] (lands c19; read >= t=3)
||        PACK2   .L1    A7, A7, A7                     ; c14: alpha2 = [0,a,0,a]

          PACKL4  .L1    A7, A7, A23                    ; c15: alpha4_a
||        PACK2   .L2    B7, B7, B7                     ; c15: beta2 = [0,b,0,b]
||        MVC     .S2    CSR, B27                       ; c15: save CSR for _lv_lt4_loop (B27 free)

          PACKL4  .L2    B7, B7, B23                    ; c16: beta4_b
||        AND     .D2    -2, B27, B28                   ; c16: clear GIE (B28 free)

          MVC     .S2    B28, CSR                       ; c17: GIE=0 before _lv_lt4_loop
          MV      .D1X   B23, A19                       ; c18: beta4_a (0 XP; loop starts c19 -> B19 lands at t=0!)

_lv_lt4_loop:
          LDW     .D1T1  *A20++[A21], A7                ; c0: S0: row0 p
||        LDW     .D2T2  *B20++[B21], B18               ; c0: S0: row0 q
||        EXTU    .S2    B29, 24, 24, B9                ; c0: S0: b = bs & 0xFF
||        ROTL    .M2    B29, 24, B29                   ; c0: S0: bs = rotl(bs, 24)
||        MINU4   .L1    A5, A18, A7                    ; c0: S1: min(P1,tc0_p)
||        SUB2    .S1    A17, A7, A17                   ; c0: S1: hi_p1 - hi_q1
||        UNPKLU4 .L2X   A28, B18                       ; c0: S1: t_lo

          LDW     .D1T1  *A20++[A21], A9                ; c1: S0: row1 p
||        LDW     .D2T2  *B20++[B21], B24               ; c1: S0: row1 q
||        CMPGTU4 .S2    B9, B26, B9                    ; c1: S0: 1 if b!=0 else 0
||        MPY     .M2    8, B9, B17                     ; c1: S0: b * 8 on .M2
||        SUB4    .L1    A5, A7, A7                     ; c1: S1: sat(P1-tc0_p)
||        SUB2    .S1    A26, A8, A5                    ; c1: S1: -t_hi
||        SUB2    .L2    B26, B18, B22                  ; c1: S1: -t_lo

          LDW     .D1T1  *A20++[A21], A5                ; c2: S0: row2 p
||        LDW     .D2T2  *B20++[B21], B8                ; c2: S0: row2 q
||        SUB     .S2    B26, B9, B9                    ; c2: S0: -1 if b!=0 else 0
||        ADD2    .S1    A17, A25, A17                  ; c2: S1: hi_p1-hi_q1+4
||        MAX2    .L2    B17, B22, B22                  ; c2: S1: max(lo_v,-t_lo)

          LDW     .D1T1  *A20++[A21], A8                ; c3: S0: row3 p
||        LDW     .D2T2  *B20++[B21], B25               ; c3: S0: row3 q
||        SHRU    .S2    B19, B17, B18                  ; c3: S0: tc_w >> (b*8)
||        ADD2    .S1    A6, A17, A6                    ; c3: S1: hi_s
||        MIN2    .L2    B22, B18, B17                  ; c3: S1: d_lo

          EXTU    .S2    B18, 24, 24, B22               ; c4: S0: tc0 byte
||        MAXU4   .L1    A16, A7, A6                    ; c4: S1: max(X_p,lo_p)
||        MINU4   .L2    B5, B16, B24                   ; c4: S1: min(Q1,tc0_q)
||        SHR2    .S1    A6, 3, A16                     ; c4: S1: hi_v
||        ADD2    .D2    B6, B17, B6                    ; c4: S1: lo_p0 + d_lo

          MPYU    .M2X   B22, A24, B16                  ; c5: S0: tc0 * 0x0101 on .M2X
||        MINU4   .L1    A6, A9, A6                     ; c5: S1: P1_out
||        SADDU4  .S2    B5, B16, B17                   ; c5: S1: sat(Q1+tc0_q)
||        SUB4    .L2    B5, B24, B22                   ; c5: S1: sat(Q1-tc0_q)
||        SUB2    .D2    B4, B17, B4                    ; c5: S1: lo_q0 - d_lo

          PACKH2  .S1    A9, A7, A16                    ; c6: S0: fwd P
||        PACK2   .S2    B24, B18, B5                   ; c6: S0: fwd Q
||        AND     .D2X   B8, A24, B25                   ; c6: S1: (Q2^avg)&1
||        MAX2    .L1    A16, A5, A17                   ; c6: S1: max(hi_v,-t_hi)

          PACK2   .S1    A9, A7, A7                     ; c7: S0: fwd P
||        PACKH2  .S2    B24, B18, B18                  ; c7: S0: fwd Q
||        SUB4    .L2    B7, B25, B7                    ; c7: S1: X_q
||        MIN2    .L1    A17, A8, A9                    ; c7: S1: d_hi

          PACKH2  .L1    A8, A5, A3                     ; c8: S0: fwd P
||        PACK2   .S1    A8, A5, A8                     ; c8: S0: fwd P
||        PACK2   .S2    B25, B8, B24                   ; c8: S0: fwd Q
||        MAXU4   .L2    B7, B22, B7                    ; c8: S1: max(X_q,lo_q)
||        SUB2    .D1    A3, A9, A5                     ; c8: S1: hi_q0 - d_hi

          PACKL4  .L1    A3, A16, A5                    ; c9: S0: P1
||        PACKH2  .S2    B25, B8, B4                    ; c9: S0: fwd Q
||        PACKL4  .L2    B24, B5, B22                   ; c9: S0: Q0
||        ADD2    .D1    A4, A9, A4                     ; c9: S1: hi_p0 + d_hi
||        SPACKU4 .S1X   A5, B4, A9                     ; c9: S1: Q0_out on A

          PACKH4  .L1    A3, A16, A4                    ; c10: S0: P0
||        PACKL4  .L2    B4, B18, B8                    ; c10: S0: Q2
||        UNPKLU4 .S2    B22, B4                        ; c10: S0: lo_q0
||        SPACKU4 .S1X   A4, B6, A16                    ; c10: S1: P0_out on A

          PACKH4  .L2    B24, B5, B5                    ; c11: S0: Q1
||        SUBABS4 .L1X   A4, B22, A17                   ; c11: S0: d0 = |P0-Q0|
||        UNPKHU4 .S1X   B22, A3                        ; c11: S0: hi_q0
||        UNPKLU4 .S2X   A5, B18                        ; c11: S0: lo_p1

          SUBABS4 .L1    A5, A4, A17                    ; c12: S0: dp1 = |P1-P0|
||        SUBABS4 .L2    B5, B22, B24                   ; c12: S0: dq1 = |Q1-Q0|
||        CMPGTU4 .S1    A23, A17, A27                  ; c12: S0: alpha > |P0-Q0|
||        AVGU4   .M1X   A4, B22, A17                   ; c12: S0: avg = (P0+Q0+1)>>1
||        UNPKLU4 .S2X   A4, B6                         ; c12: S0: lo_p0

          PACKH4  .L1    A8, A7, A18                    ; c13: S0: P2
||        SUBABS4 .L2    B8, B22, B24                   ; c13: S0: aqd = |Q2-Q0|
||        CMPGTU4 .S1    A19, A17, A7                   ; c13: S0: beta > |P1-P0|
||        CMPGTU4 .S2    B23, B24, B25                  ; c13: S0: beta > |Q1-Q0|
||        SUB2    .D2    B4, B6, B22                    ; c13: S0: lo_q0 - lo_p0

          SUBABS4 .L1    A18, A4, A7                    ; c14: S0: apd = |P2-P0|
||        CMPGTU4 .S2    B23, B24, B17                  ; c14: S0: aq = beta > |Q2-Q0|
||        AND     .D2    B25, B9, B7                    ; c14: S0: mq & (b!=0)
||        AND     .D1    A27, A7, A27                   ; c14: S0: m0 & mp
||        AVGU4   .M1    A18, A17, A8                   ; c14: S0: (P2+avg+1)>>1
||        MINU4   .L2    B7, B17, B9                    ; c14: S1: Q1_out
||        UNPKHU4 .S1    A4, A4                         ; c14: S0: hi_p0

          CMPGTU4 .S1    A19, A7, A28                   ; c15: S0: ap = beta > |P2-P0|
||        AVGU4   .M2X   B8, A17, B7                    ; c15: S0: (Q2+avg+1)>>1
||        XOR     .L2X   B8, A17, B8                    ; c15: S0: Q2 ^ avg
||        UNPKHU4 .L1X   B5, A7                         ; c15: S0: hi_q1
||        UNPKLU4 .S2    B5, B24                        ; c15: S0: lo_q1
||        SUB2    .D1    A3, A4, A29                    ; c15: S0: hi_q0 - hi_p0
||        ADD2    .D2    B22, B22, B22                  ; c15: S0: 2*(lo_q0-lo_p0)

          AND     .D1X   A27, B7, A29                   ; c16: S0: m on A
||        ADD2    .S1    A29, A29, A30                  ; c16: S0: 2*(hi_q0-hi_p0)
||        SUB2    .D2    B18, B24, B9                   ; c16: S0: lo_p1 - lo_q1
||        PACK2   .L1    A16, A6, A27                   ; c16: S1: rev p_lo on A
||        PACK2   .S2X   B9, A9, B24                    ; c16: S1: rev q_lo on B
||        PACKH2  .L2X   B9, A9, B18                    ; c16: S1: rev q_hi on B

          AND     .D1    A28, A29, A6                   ; c17: S0: m & ap
||        XPND4   .M1    A29, A17                       ; c17: S0: M
||        PACK2   .L2    B16, B16, B9                   ; c17: S0: tc04 on B
||        XOR     .S1    A18, A17, A16                  ; c17: S0: P2 ^ avg
||        ADD2    .D2X   B9, A25, B16                   ; c17: S0: lo_p1-lo_q1+4
||        PACKH2  .L1    A16, A6, A9                    ; c17: S1: rev p_hi on A
|| [B0]   B       .S2    _lv_lt4_loop                   ; c17: loop back if cnt!=0

          AND     .D1X   A29, B17, A18                  ; c18: S0: m & aq
||        XPND4   .M1    A6, A18                        ; c18: S0: MP
||        AND     .L1    A16, A24, A16                  ; c18: S0: (P2^avg)&1
||        ADD2    .S1    A30, A30, A6                   ; c18: S0: 4*(hi_q0-hi_p0)
||        ADD2    .S2    B22, B22, B17                  ; c18: S0: 4*(lo_q0-lo_p0)
||        PACKL4  .L2X   B24, A27, B22                  ; c18: S1: out row0
|| [B0]   SUB     .D2    B0, 1, B0                      ; c18: cnt--

          XPND4   .M1    A18, A27                       ; c19: S0: MQ
||        AND     .L1X   A17, B9, A27                   ; c19: S0: tc04 & M
||        UNPKHU4 .S1    A5, A17                        ; c19: S0: hi_p1
||        ADD2    .D2    B17, B16, B16                  ; c19: S0: lo_s
||        PACKH4  .L2X   B24, A27, B17                  ; c19: S1: out row1
|| [B1]   STNW    .D1T2  B22, *A22++[A21]               ; c19: S1: store row0

          SUB4    .L1    A27, A18, A28                  ; c20: S0: tc0_m + (MP&1)
||        AND     .S1X   A18, B9, A18                   ; c20: S0: tc0_p
||        SHR2    .S2    B16, 3, B17                    ; c20: S0: lo_v
||        PACKL4  .L2X   B18, A9, B16                   ; c20: S1: out row2
|| [B1]   STNW    .D1T2  B17, *A22++[A21]               ; c20: S1: store row1

          SUB4    .L1    A28, A27, A28                  ; c21: S0: tc4_m = tc0_m + (MP&1) + (MQ&1)
||        SADDU4  .S1    A5, A18, A9                    ; c21: S0: sat(P1+tc0_p)
||        PACKH4  .L2X   B18, A9, B16                   ; c21: S1: out row3
|| [B1]   STNW    .D1T2  B16, *A22++[A21]               ; c21: S1: store row2

          SUB4    .L1    A8, A16, A16                   ; c22: S0: X_p
||        AND     .S2X   B9, A27, B16                   ; c22: S0: tc0_q
||        UNPKHU4 .S1    A28, A8                        ; c22: S0: t_hi
|| [B1]   STNW    .D1T2  B16, *A22++[A21]               ; c22: S1: store row3
||        MVK     .D2    1, B1                          ; c22: enable stores from iter 1

_lv_lt4_epi:
          MINU4   .L1    A5, A18, A7                    ; c0: S1: min(P1,tc0_p)
||        SUB2    .S1    A17, A7, A17                   ; c0: S1: hi_p1 - hi_q1
||        UNPKLU4 .L2X   A28, B18                       ; c0: S1: t_lo

          SUB4    .L1    A5, A7, A7                     ; c1: S1: sat(P1-tc0_p)
||        SUB2    .S1    A26, A8, A5                    ; c1: S1: -t_hi
||        SUB2    .L2    B26, B18, B22                  ; c1: S1: -t_lo

          ADD2    .S1    A17, A25, A17                  ; c2: S1: hi_p1-hi_q1+4
||        MAX2    .L2    B17, B22, B22                  ; c2: S1: max(lo_v,-t_lo)

          ADD2    .S1    A6, A17, A6                    ; c3: S1: hi_s
||        MIN2    .L2    B22, B18, B17                  ; c3: S1: d_lo

          MAXU4   .L1    A16, A7, A6                    ; c4: S1: max(X_p,lo_p)
||        MINU4   .L2    B5, B16, B24                   ; c4: S1: min(Q1,tc0_q)
||        SHR2    .S1    A6, 3, A16                     ; c4: S1: hi_v
||        ADD2    .D2    B6, B17, B6                    ; c4: S1: lo_p0 + d_lo

          MINU4   .L1    A6, A9, A6                     ; c5: S1: P1_out
||        SADDU4  .S2    B5, B16, B17                   ; c5: S1: sat(Q1+tc0_q)
||        SUB4    .L2    B5, B24, B22                   ; c5: S1: sat(Q1-tc0_q)
||        SUB2    .D2    B4, B17, B4                    ; c5: S1: lo_q0 - d_lo

          AND     .D2X   B8, A24, B25                   ; c6: S1: (Q2^avg)&1
||        MAX2    .L1    A16, A5, A17                   ; c6: S1: max(hi_v,-t_hi)

          SUB4    .L2    B7, B25, B7                    ; c7: S1: X_q
||        MIN2    .L1    A17, A8, A9                    ; c7: S1: d_hi

          MAXU4   .L2    B7, B22, B7                    ; c8: S1: max(X_q,lo_q)
||        SUB2    .D1    A3, A9, A5                     ; c8: S1: hi_q0 - d_hi

          ADD2    .D1    A4, A9, A4                     ; c9: S1: hi_p0 + d_hi
||        SPACKU4 .S1X   A5, B4, A9                     ; c9: S1: Q0_out on A

          SPACKU4 .S1X   A4, B6, A16                    ; c10: S1: P0_out on A

          NOP                                               ; c11
          NOP                                               ; c12
          NOP                                               ; c13
          MINU4   .L2    B7, B17, B9                    ; c14: S1: Q1_out

          NOP                                               ; c15
          PACK2   .L1    A16, A6, A27                   ; c16: S1: rev p_lo on A
||        PACK2   .S2X   B9, A9, B24                    ; c16: S1: rev q_lo on B
||        PACKH2  .L2X   B9, A9, B18                    ; c16: S1: rev q_hi on B

          PACKH2  .L1    A16, A6, A9                    ; c17: S1: rev p_hi on A
||        B       .S2    B3                             ; c17: return to caller (eff c23)

          PACKL4  .L2X   B24, A27, B22                  ; c18: S1: out row0
||        MVC     .S2    B27, CSR                       ; c18: restore CSR (in B B3 delay slot)

          PACKH4  .L2X   B24, A27, B17                  ; c19: S1: out row1
||        STNW    .D1T2  B22, *A22++[A21]               ; c19: S1: store row0

          PACKL4  .L2X   B18, A9, B16                   ; c20: S1: out row2
||        STNW    .D1T2  B17, *A22++[A21]               ; c20: S1: store row1

          PACKH4  .L2X   B18, A9, B16                   ; c21: S1: out row3
||        STNW    .D1T2  B16, *A22++[A21]               ; c21: S1: store row2

          STNW    .D1T2  B16, *A22++[A21]               ; c22: S1: store row3


; ============================================================================
; _dbk_luma_h_bs4(p0_row=A4, q0_row=B4, qp_avg=A6, ab_off=B6)
;   Routed to .c64avc_intra_cold (0 B in L2HOT2). 2-stage loop (II=30).
; ============================================================================
        .sect   ".c64avc_hot:_dbk_luma_h_bs4"
        .global _dbk_luma_h_bs4
_dbk_luma_h_bs4:
          EXT     .S2    B6, 24, 24, B7                 ; c0: a_off (int8)
||        PACK2   .L1    A6, A6, A7                     ; c0: qp2 = [qp, qp]
||        MVKL    .S1    0x0033, A9                     ; c0: c51 lo
||        MV      .D1    A4, A20                        ; c0: p0_ld
||        MV      .D2    B4, B20                        ; c0: q0_ld

          EXT     .S2    B6, 16, 24, B8                 ; c1: b_off (int8)
||        MVKH    .S1    0x00330000, A9                 ; c1: A9 = 0x00330033
||        ZERO    .L1    A8                             ; c1: 0 on A
||        ZERO    .L2    B1                             ; c1: B1 = 0 (suppress iter 0 stores)
||        MV      .D1X   B15, A3                        ; c1: A3 = SP (0 XP)

          PACK2   .L2    B8, B7, B7                     ; c2: ab2 = [b_off, a_off]
||        MVK     .S1    1280, A5                       ; c2: DBK_STRIDE on A
||        MVK     .S2    1280, B5                       ; c2: DBK_STRIDE on B
||        MVK     .D2    3, B0                          ; c2: B0 = 3 (4 segs)

          MVKL    .S1    _c64avc_dbk_alpha, A16         ; c3: &alpha lo
||        MVKL    .S2    _c64avc_dbk_beta, B16          ; c3: &beta lo
||        SUB     .D1    A4, A5, A21                    ; c3: p1_ld = p0 - 1280
||        ADD     .D2    B4, B5, B21                    ; c3: q1_ld = q0 + 1280

          ADD2    .L1X   A7, B7, A7                     ; c4: qp2 + ab2 (0 XP)
||        MVKH    .S1    _c64avc_dbk_alpha, A16         ; c4: &alpha hi
||        MVKH    .S2    _c64avc_dbk_beta, B16          ; c4: &beta hi
||        SUB     .D1    A21, A5, A22                   ; c4: p2_ld = p0 - 2560
||        ADD     .D2    B21, B5, B22                   ; c4: q2_ld = q0 + 2560

          MAX2    .L1    A7, A8, A7                     ; c5: max(qp+ab, 0)
||        MVKL    .S1    0x0010, A17                    ; c5: c16 lo
||        MVKL    .S2    0x0002, B28                    ; c5: c2_b lo
||        SUB     .D1    A22, A5, A23                   ; c5: p3_ld = p0 - 3840
||        ADD     .D2    B22, B5, B23                   ; c5: q3_ld = q0 + 3840

          MIN2    .L1    A7, A9, A7                     ; c6: iab = [ib, ia]
||        MVKH    .S1    0x00100000, A17                ; c6: A17 = 0x00100010
||        MVKH    .S2    0x00020000, B28                ; c6: B28 = 0x00020002

          CMPGT2  .S1    A17, A7, A2                    ; c7: A2 = ia<16 || ib<16
||        MVKL    .S2    0x0004, B29                    ; c7: c4_b lo

   [A2]   B       .S2    B3                             ; c8: early return if alpha==0||beta==0 (eff c14)
||        EXTU    .S1    A7, 16, 16, A5                 ; c8: ia on A
||        MV      .L2X   A7, B7                         ; c8: iab on B (0 XP)

   [!A2]  LDBU    .D1T1  *+A16[A5], A7                  ; c9: alpha (lands c14)
||        SHRU    .S2    B7, 16, B5                     ; c9: ib on B
||        MVKL    .S1    0x0002, A30                    ; c9: c2_a lo

   [!A2]  LDBU    .D2T2  *+B16[B5], B7                  ; c10: beta (lands c15)
||        MVKH    .S1    0x00020000, A30                ; c10: A30 = 0x00020002
||        MVKH    .S2    0x00040000, B29                ; c10: B29 = 0x00040004

          MVKL    .S1    0x0004, A31                    ; c11: c4_a lo

          MVKH    .S1    0x00040000, A31                ; c12: A31 = 0x00040004

          NOP                                           ; c13: delay slot 5 of early return

          ADDK    .S2    -48, B15                       ; c14: alloc 48B stack frame
||        ADDK    .S1    -48, A3                        ; c14: A3 = new SP
||        PACK2   .L1    A7, A7, A8                     ; c14: alpha2 (alpha ready c14)

          STDW    .D1T1  A11:A10, *+A3[1]               ; c15: save A11:A10 (SP+8)
||        STDW    .D2T2  B11:B10, *+B15[4]              ; c15: save B11:B10 (SP+32)
||        PACKL4  .L1    A8, A8, A27                    ; c15: alpha4_a
||        PACK2   .L2    B7, B7, B8                     ; c15: beta2 (beta ready c15)
||        SHRU    .S1    A7, 2, A9                      ; c15: alpha >> 2

          STDW    .D1T1  A13:A12, *+A3[2]               ; c16: save A13:A12 (SP+16)
||        STDW    .D2T2  B13:B12, *+B15[5]              ; c16: save B13:B12 (SP+40)
||        PACKL4  .L2    B8, B8, B27                    ; c16: beta4_b
||        ADD     .L1    A9, 2, A9                      ; c16: (alpha>>2) + 2

          STDW    .D1T1  A15:A14, *+A3[3]               ; c17: save A15:A14 (SP+24)
||        PACK2   .L1    A9, A9, A9                     ; c17: alpha2_2
||        MVC     .S2    CSR, B2                        ; c17: save CSR for _lh_bs4_loop (B2 free)

          MV      .D1X   B27, A29                       ; c18: beta4_a (0 XP)
||        PACKL4  .L1    A9, A9, A9                     ; c18: alpha24 on A
||        AND     .L2    -2, B2, B4                     ; c18: clear GIE (B4 overwritten at c0)

          MVC     .S2    B4, CSR                        ; c19: GIE=0 before _lh_bs4_loop
          MV      .L2X   A9, B30                        ; c20: alpha24_b (0 XP)

_lh_bs4_loop:
          LDW     .D2T2  *B21++, B4                     ; c0: S0: Q1
||        SPACKU4 .S1X   A11, B12, A3                   ; c0: S1: sp0
||        AND     .D1    A3, A6, A9                     ; c0: S1: sp1 & SP
||        AND     .S2    B5, B9, B8                     ; c0: S1: sq2 & SQ
||        OR      .L2    B8, B10, B9                    ; c0: S1: Q0_out

          LDW     .D2T2  *B20++, B5                     ; c1: S0: Q0
||        SPACKU4 .S1X   A4, B7, A5                     ; c1: S1: sp2
||        OR      .L1    A9, A5, A4                     ; c1: S1: P1_out
||        AND     .D1    A3, A6, A3                     ; c1: S1: sp0 & SP
||        AND     .L2    B5, B10, B4                    ; c1: S1: sq1 & SQ
||        ANDN    .S2    B4, B5, B5                     ; c1: S1: Q1 & ~SQ

          LDW     .D1T1  *A20++, A6                     ; c2: S0: P0
||        OR      .S1    A3, A10, A3                    ; c2: S1: sp0|wp0
||        OR      .S2    B8, B6, B6                     ; c2: S1: Q2_out
|| [B1]   STW     .D2T2  B9, *-B20[2]                   ; c2: S1: store q0_out

          LDW     .D1T1  *A21++, A5                     ; c3: S0: P1
||        OR      .S1    A3, A7, A3                     ; c3: S1: P0_out
||        OR      .S2    B4, B5, B6                     ; c3: S1: Q1_out
|| [B1]   STW     .D2T2  B6, *-B22[1]                   ; c3: S1: store q2_out

          LDW     .D2T2  *B23++, B9                     ; c4: S0: Q3
||        AND     .D1    A5, A6, A5                     ; c4: S1: sp2 & SP

          LDW     .D2T2  *B22++, B6                     ; c5: S0: Q2
||        UNPKHU4 .S1X   B4, A7                         ; c5: S0: hq1
||        UNPKLU4 .S2    B4, B7                         ; c5: S0: lq1
||        OR      .L1    A5, A8, A4                     ; c5: S1: P2_out
|| [B1]   STW     .D1T1  A4, *-A21[2]                   ; c5: S1: store p1_out

          LDW     .D1T1  *A23++, A18                    ; c6: S0: P3
||        SUBABS4 .L2    B4, B5, B16                    ; c6: S0: |Q1-Q0|
||        UNPKHU4 .S1X   B5, A9                         ; c6: S0: hq0
||        UNPKLU4 .S2    B5, B8                         ; c6: S0: lq0
||        ADD2    .L1    A7, A7, A8                     ; c6: S0: 2*hq1
||        ADD2    .D2    B7, B7, B11                    ; c6: S0: 2*lq1

          LDW     .D1T1  *A22++, A8                     ; c7: S0: P2
||        SUBABS4 .L1X   A6, B5, A14                    ; c7: S0: |P0-Q0|
||        UNPKHU4 .S1    A6, A10                        ; c7: S0: hp0
||        UNPKLU4 .S2X   A6, B6                         ; c7: S0: lp0
|| [B1]   STW     .D2T2  B6, *-B21[2]                   ; c7: S1: store q1_out

          SUBABS4 .L1    A5, A6, A12                    ; c8: S0: |P1-P0|
||        CMPGTU4 .S1    A27, A14, A13                  ; c8: S0: alpha > |P0-Q0|
||        UNPKLU4 .S2X   A5, B18                        ; c8: S0: lp1
||        ADD2    .D1    A10, A9, A11                   ; c8: S0: hp0+hq0
||        ADD2    .D2    B6, B8, B10                    ; c8: S0: lp0+lq0
||        ADD2    .L2    B6, B7, B12                    ; c8: S0: lp0+lq1

          CMPGTU4 .S1    A29, A12, A16                  ; c9: S0: beta > |P1-P0|
||        UNPKHU4 .L1    A5, A15                        ; c9: S0: hp1
||        UNPKLU4 .S2    B9, B19                        ; c9: S0: lq3
||        ADD2    .D1    A11, A7, A12                   ; c9: S0: hp0+hq0+hq1
||        ADD2    .D2    B10, B7, B8                    ; c9: S0: lp0+lq0+lq1
||        ADD2    .L2    B8, B18, B17                   ; c9: S0: lq0+lp1

          SUBABS4 .L2    B6, B5, B13                    ; c10: S0: |Q2-Q0|
||        AND     .D1    A13, A16, A17                  ; c10: S0: m0 & mp
||        UNPKLU4 .S2    B6, B9                         ; c10: S0: lq2
||        UNPKHU4 .S1X   B9, A9                         ; c10: S0: hq3
||        ADD2    .L1    A9, A15, A13                   ; c10: S0: hq0+hp1
||        ADD2    .D2    B10, B18, B10                  ; c10: S0: lp0+lq0+lp1

          UNPKLU4 .S2X   A18, B19                       ; c11: S0: lp3
||        UNPKHU4 .S1X   B6, A16                        ; c11: S0: hq2
||        ADD2    .D1    A12, A12, A24                  ; c11: S0: 2*htq
||        ADD2    .L1    A8, A13, A19                   ; c11: S0: 2*hq1+hq0+hp1
||        ADD2    .L2    B9, B18, B25                   ; c11: S0: lq2+lp1
||        ADD2    .D2    B19, B9, B26                   ; c11: S0: lq3+lq2

          SUBABS4 .L1    A8, A6, A13                    ; c12: S0: |P2-P0|
||        CMPGTU4 .S2    B27, B16, B24                  ; c12: S0: beta > |Q1-Q0|
||        ADD2    .S1    A16, A15, A9                   ; c12: S0: hq2+hp1
||        ADD2    .D1    A9, A16, A25                   ; c12: S0: hq3+hq2
||        ADD2    .D2    B8, B8, B16                    ; c12: S0: 2*ltq
||        ADD2    .L2    B18, B18, B18                  ; c12: S0: 2*lp1

          UNPKHU4 .L1    A8, A9                         ; c13: S0: hp2
||        UNPKLU4 .S2X   A8, B16                        ; c13: S0: lp2
||        ADD2    .S1    A24, A9, A24                   ; c13: S0: 2*htq+hq2+hp1
||        ADD2    .D1    A25, A25, A25                  ; c13: S0: 2*(hq3+hq2)
||        ADD2    .L2    B16, B25, B25                  ; c13: S0: 2*ltq+lq2+lp1
||        ADD2    .D2    B26, B26, B26                  ; c13: S0: 2*(lq3+lq2)

          CMPGTU4 .S2X   B30, A14, B17                  ; c14: S0: alpha2 > |P0-Q0| on B
||        UNPKHU4 .S1    A18, A18                       ; c14: S0: hp3
||        ADD2    .L1    A15, A15, A14                  ; c14: S0: 2*hp1
||        ADD2    .D1    A25, A16, A25                  ; c14: S0: 2*hq3+3*hq2
||        ADD2    .D2    B19, B16, B31                  ; c14: S0: lp3+lp2
||        ADD2    .L2    B11, B17, B19                  ; c14: S0: 2*lq1+lq0+lp1

          AND     .D2X   B24, A17, B26                  ; c15: S0: m on B
||        ADD2    .L1    A10, A7, A19                   ; c15: S0: hp0+hq1
||        ADD2    .D1    A25, A12, A10                  ; c15: S0: +htq
||        ADD2    .S1    A19, A30, A17                  ; c15: S0: +2
||        ADD2    .L2    B25, B29, B11                  ; c15: S0: +4
||        ADD2    .S2    B26, B9, B24                   ; c15: S0: 2*lq3+3*lq2

          XPND4   .M2    B26, B7                        ; c16: S0: M on M2
||        ADD2    .L1    A11, A15, A11                  ; c16: S0: hp0+hq0+hp1
||        ADD2    .S1    A18, A9, A15                   ; c16: S0: hp3+hp2
||        ADD2    .D1    A24, A31, A18                  ; c16: S0: +4
||        ADD2    .D2    B16, B7, B18                   ; c16: S0: lp2+lq1
||        ADD2    .S2    B31, B31, B31                  ; c16: S0: 2*(lp3+lp2)
||        ADD2    .L2    B18, B12, B25                  ; c16: S0: 2*lp1+lp0+lq1

          AND     .D2    B26, B17, B12                  ; c17: S0: m & s on B
||        XPND4   .M1X   B26, A10                       ; c17: S0: M on M1X
||        ADD2    .L1    A14, A19, A12                  ; c17: S0: 2*hp1+hp0+hq1
||        ADD2    .D1    A12, A16, A18                  ; c17: S0: htq+hq2
||        SHR2    .S1    A18, 3, A14                    ; c17: S0: hsq0
||        ADD2    .S2    B10, B10, B19                  ; c17: S0: 2*ltp
||        ADD2    .L2    B19, B28, B17                  ; c17: S0: +2

          CMPGTU4 .S2    B27, B13, B13                  ; c18: S0: beta > |Q2-Q0|
||        ADD2    .D1    A9, A7, A7                     ; c18: S0: hp2+hq1
||        ADD2    .S1    A15, A15, A16                  ; c18: S0: 2*(hp3+hp2)
||        ADD2    .L1    A10, A31, A15                  ; c18: S0: +4
||        ADD2    .L2    B31, B16, B24                  ; c18: S0: 2*lp3+3*lp2
||        ADD2    .D2    B24, B8, B26                   ; c18: S0: +ltq

          ADD2    .D1    A11, A11, A17                  ; c19: S0: 2*htp
||        ADD2    .L1    A16, A9, A19                   ; c19: S0: 2*hp3+3*hp2
||        SHR2    .S1    A17, 2, A16                    ; c19: S0: hwq0
||        ADD2    .L2    B10, B16, B16                  ; c19: S0: ltp+lp2
||        ADD2    .D2    B19, B18, B25                  ; c19: S0: 2*ltp+lp2+lq1
||        ADD2    .S2    B25, B28, B19                  ; c19: S0: +2

          CMPGTU4 .S1    A29, A13, A13                  ; c20: S0: beta > |P2-P0|
||        ADD2    .L1    A19, A11, A18                  ; c20: S0: +htp
||        ADD2    .D1    A18, A30, A19                  ; c20: S0: +2
||        ADD2    .S2    B24, B10, B8                   ; c20: S0: +ltp
||        ADD2    .D2    B8, B9, B10                    ; c20: S0: ltq+lq2
||        ADD2    .L2    B26, B29, B18                  ; c20: S0: +4

          AND     .D1X   A13, B12, A13                  ; c21: S0: SP bits on A
||        ADD2    .L1    A12, A30, A19                  ; c21: S0: +2
||        SHR2    .S1    A19, 2, A12                    ; c21: S0: hsq1
||        ADD2    .D2    B25, B29, B9                   ; c21: S0: +4
||        ADD2    .L2    B8, B29, B8                    ; c21: S0: +4
||        SHR2    .S2    B11, 3, B11                    ; c21: S0: lsq0

          XPND4   .M1    A13, A6                        ; c22: S0: SP on M1
||        ADD2    .D1    A17, A7, A14                   ; c22: S0: 2*htp+hp2+hq1
||        SHR2    .S1    A15, 3, A13                    ; c22: S0: hsq2
||        ADD2    .D2    B10, B28, B11                  ; c22: S0: +2
||        SHR2    .S2    B17, 2, B10                    ; c22: S0: lwq0
||        PACKL4  .L2X   B11, A14, B17                  ; c22: S0: sq0 rot16
||        ANDN    .L1    A6, A10, A7                    ; c22: S0: P0 & ~M

          AND     .D2    B13, B12, B10                  ; c23: S0: SQ bits on B
||        ADD2    .D1    A11, A9, A11                   ; c23: S0: htp+hp2
||        ADD2    .S1    A18, A31, A9                   ; c23: S0: +4
||        SHR2    .S2    B19, 2, B12                    ; c23: S0: lwp0
||        ROTL    .M2    B17, 16, B13                   ; c23: S0: sq0
||        PACKL4  .L2X   B10, A16, B17                  ; c23: S0: wq0 rot16

          XPND4   .M2    B10, B5                        ; c24: S0: SQ on M2
||        ADD2    .D1    A14, A31, A15                  ; c24: S0: +4
||        SHR2    .S1    A19, 2, A14                    ; c24: S0: hwp0
||        ADD2    .D2    B16, B28, B16                  ; c24: S0: +2
||        ANDN    .L1    A8, A6, A8                     ; c24: S0: P2 & ~SP
||        ANDN    .L2    B5, B7, B10                    ; c24: S0: Q0 & ~M
|| [B0]   B       .S2    _lh_bs4_loop                   ; c24: loop back if cnt!=0

          ADD2    .D1    A11, A30, A15                  ; c25: S0: +2
||        SHR2    .S1    A15, 3, A11                    ; c25: S0: hsp0
||        SHR2    .S2    B18, 3, B17                    ; c25: S0: lsq2
||        ROTL    .M2    B17, 16, B12                   ; c25: S0: wq0
||        ANDN    .L1    A5, A6, A5                     ; c25: S0: P1 & ~SP
|| [B0]   SUB     .D2    B0, 1, B0                      ; c25: cnt--

          ANDN    .D1    A10, A6, A10                   ; c26: S0: WP = M & ~SP
||        ANDN    .D2    B7, B5, B16                    ; c26: S0: WQ = M & ~SQ
||        SHR2    .S2    B16, 2, B7                     ; c26: S0: lsp1
||        SPACKU4 .S1X   A14, B12, A13                  ; c26: S0: wp0
||        PACKL4  .L2X   B17, A13, B17                  ; c26: S0: sq2 rot16

          SHR2    .S1    A15, 2, A13                    ; c27: S0: hsp1
||        SHR2    .S2    B11, 2, B13                    ; c27: S0: lsq1
||        ROTL    .M2    B17, 16, B9                    ; c27: S0: sq2
||        AND     .D1    A13, A10, A10                  ; c27: S0: wp0 & WP
||        ANDN    .L2    B6, B5, B6                     ; c27: S0: Q2 & ~SQ
||        AND     .D2    B5, B13, B11                   ; c27: S0: sq0 & SQ

          SHR2    .S1    A9, 3, A4                      ; c28: S0: hsp2
||        SHR2    .S2    B9, 3, B12                     ; c28: S0: lsp0
||        PACKL4  .L2X   B13, A12, B13                  ; c28: S0: sq1 rot16
||        AND     .D2    B16, B12, B16                  ; c28: S0: wq0 & WQ
|| [B1]   STW     .D1T1  A4, *-A22[2]                   ; c28: S1: store p2_out

          SHR2    .S2    B8, 3, B7                      ; c29: S0: lsp2
||        SPACKU4 .S1X   A13, B7, A3                    ; c29: S0: sp1
||        ROTL    .M2    B13, 16, B10                   ; c29: S0: sq1
||        OR      .L2    B11, B16, B8                   ; c29: S0: sq0|wq0
|| [B1]   STW     .D1T1  A3, *-A20[2]                   ; c29: S1: store p0_out
||        MVK     .D2    1, B1                          ; c29: enable stores from iter 1
_lh_bs4_epi:
          SPACKU4 .S1X   A11, B12, A3                   ; c0: S1: sp0
||        AND     .D1    A3, A6, A9                     ; c0: S1: sp1 & SP
||        AND     .S2    B5, B9, B8                     ; c0: S1: sq2 & SQ
||        OR      .L2    B8, B10, B9                    ; c0: S1: Q0_out

          SPACKU4 .S1X   A4, B7, A5                     ; c1: S1: sp2
||        OR      .L1    A9, A5, A4                     ; c1: S1: P1_out
||        AND     .D1    A3, A6, A3                     ; c1: S1: sp0 & SP
||        AND     .L2    B5, B10, B4                    ; c1: S1: sq1 & SQ
||        ANDN    .S2    B4, B5, B5                     ; c1: S1: Q1 & ~SQ

          OR      .S1    A3, A10, A3                    ; c2: S1: sp0|wp0
||        OR      .S2    B8, B6, B6                     ; c2: S1: Q2_out
||        STW     .D2T2  B9, *-B20[1]                   ; c2: S1: store q0_out

          OR      .S1    A3, A7, A3                     ; c3: S1: P0_out
||        OR      .S2    B4, B5, B6                     ; c3: S1: Q1_out
||        STW     .D2T2  B6, *-B22[1]                   ; c3: S1: store q2_out

          AND     .D1    A5, A6, A5                     ; c4: S1: sp2 & SP

          OR      .L1    A5, A8, A4                     ; c5: S1: P2_out
||        STW     .D1T1  A4, *-A21[1]                   ; c5: S1: store p1_out

          NOP                                               ; c6
          STW     .D2T2  B6, *-B21[1]                   ; c7: S1: store q1_out

          NOP                                               ; c8
          NOP                                               ; c9
          NOP                                               ; c10
          NOP                                               ; c11
          NOP                                               ; c12
          NOP                                               ; c13
          NOP                                               ; c14
          NOP                                               ; c15
          NOP                                               ; c16
          NOP                                               ; c17
          NOP                                               ; c18
          NOP                                               ; c19
          NOP                                               ; c20
          NOP                                               ; c21
          NOP                                               ; c22
          NOP                                               ; c23
          NOP                                               ; c24
          NOP                                               ; c25
          NOP                                               ; c26
          NOP                                               ; c27
          STW     .D1T1  A4, *-A22[1]                   ; c28: S1: store p2_out

          STW     .D1T1  A3, *-A20[1]                   ; c29: S1: store p0_out

          MV      .L1X   B15, A3                        ; c30: A3 = SP (0 XP)

          LDDW    .D1T1  *+A3[1], A11:A10               ; c31: restore A11:A10 (lands +6)
||        LDDW    .D2T2  *+B15[4], B11:B10              ; c31: restore B11:B10 (lands +6)

          LDDW    .D1T1  *+A3[2], A13:A12               ; c32: restore A13:A12 (lands +7)
||        LDDW    .D2T2  *+B15[5], B13:B12              ; c32: restore B13:B12 (lands +7)
||        B       .S2    B3                             ; c32: return to caller (eff +8)

          LDDW    .D1T1  *+A3[3], A15:A14               ; c33: restore A15:A14 (lands +8)
||        ADDK    .S2    48, B15                        ; c33: free 48B stack frame

          MVC     .S2    B2, CSR                        ; c34: restore CSR (in B B3 delay slot)
          NOP                                               ; c35
          NOP                                               ; c36
          NOP                                           ; c37: branch delay slot


; ============================================================================
; _dbk_luma_v_bs4(q0_col=A4, qp_avg=B4, ab_off=A6)
;   Routed to .c64avc_intra_cold (0 B in L2HOT2). 2-stage loop (II=36).
; ============================================================================
        .sect   ".c64avc_hot:_dbk_luma_v_bs4"
        .global _dbk_luma_v_bs4
_dbk_luma_v_bs4:
          EXT     .S1    A6, 24, 24, A7                 ; c0: a_off (int8)
||        PACK2   .L2    B4, B4, B7                     ; c0: qp2 = [qp, qp]
||        MVKL    .S2    0x0033, B9                     ; c0: c51 lo
||        SUB     .D1    A4, 4, A20                     ; c0: p_ld = q0_col - 4
||        MV      .D2X   A4, B20                        ; c0: q_ld = q0_col (arg A4 -> 0 XP)

          EXT     .S1    A6, 16, 24, A8                 ; c1: b_off (int8)
||        MVKH    .S2    0x00330000, B9                 ; c1: B9 = 0x00330033
||        SUB     .D1    A4, 4, A21                     ; c1: p_st = q0_col - 4
||        MV      .D2X   A4, B21                        ; c1: q_st = q0_col
||        ZERO    .L2    B1                             ; c1: B1 = 0 (suppress iter 0 stores)

          PACK2   .L1    A8, A7, A7                     ; c2: ab2 = [b_off, a_off]
||        MVK     .S1    320, A22                       ; c2: st_w_a = 320
||        MVK     .S2    320, B22                       ; c2: st_w_b = 320
||        MVK     .D2    3, B0                          ; c2: B0 = 3 (4 segs)
||        MV      .D1X   B15, A3                        ; c2: A3 = SP (0 XP)

          MVKL    .S1    _c64avc_dbk_alpha, A16         ; c3: &alpha lo
||        MVKL    .S2    _c64avc_dbk_beta, B16          ; c3: &beta lo
||        ZERO    .L2    B8                             ; c3: 0 on B

          ADD2    .L2X   B7, A7, B7                     ; c4: qp2 + ab2 (0 XP)
||        MVKH    .S1    _c64avc_dbk_alpha, A16         ; c4: &alpha hi
||        MVKH    .S2    _c64avc_dbk_beta, B16          ; c4: &beta hi

          MAX2    .L2    B7, B8, B7                     ; c5: max(qp+ab, 0)
||        MVKL    .S2    0x0010, B17                    ; c5: c16 lo
||        MVKL    .S1    0x0002, A30                    ; c5: c2_a lo

          MIN2    .L2    B7, B9, B7                     ; c6: iab = [ib, ia]
||        MVKH    .S2    0x00100000, B17                ; c6: B17 = 0x00100010
||        MVKH    .S1    0x00020000, A30                ; c6: A30 = 0x00020002

          CMPGT2  .S2    B17, B7, B2                    ; c7: B2 = ia<16 || ib<16
||        MVKL    .S1    0x0004, A31                    ; c7: c4_a lo

   [B2]   B       .S2    B3                             ; c8: early return if alpha==0||beta==0 (eff c14)
||        MV      .L1X   B7, A7                         ; c8: iab on A (0 XP)
||        MVKH    .S1    0x00040000, A31                ; c8: A31 = 0x00040004

          SHRU    .S2    B7, 16, B5                     ; c9: ib on B
||        EXTU    .S1    A7, 16, 16, A5                 ; c9: ia on A

   [!B2]  LDBU    .D1T1  *+A16[A5], A7                  ; c10: alpha (lands c15)
|| [!B2]  LDBU    .D2T2  *+B16[B5], B7                  ; c10: beta (lands c15)
||        MVKL    .S2    0x0002, B28                    ; c10: c2_b lo

          MVKH    .S2    0x00020000, B28                ; c11: B28 = 0x00020002

          MVKL    .S2    0x0004, B29                    ; c12: c4_b lo

          MVKH    .S2    0x00040000, B29                ; c13: B29 = 0x00040004

          ADDK    .S2    -48, B15                       ; c14: alloc 48B stack frame
||        ADDK    .S1    -48, A3                        ; c14: A3 = new SP

          STDW    .D1T1  A11:A10, *+A3[1]               ; c15: save A11:A10
||        STDW    .D2T2  B11:B10, *+B15[4]              ; c15: save B11:B10
||        PACK2   .L1    A7, A7, A8                     ; c15: alpha2
||        PACK2   .L2    B7, B7, B8                     ; c15: beta2
||        SHRU    .S1    A7, 2, A9                      ; c15: alpha >> 2

          STDW    .D1T1  A13:A12, *+A3[2]               ; c16: save A13:A12
||        STDW    .D2T2  B13:B12, *+B15[5]              ; c16: save B13:B12
||        PACKL4  .L1    A8, A8, A27                    ; c16: alpha4_a
||        PACKL4  .L2    B8, B8, B27                    ; c16: beta4_b
||        ADD     .S1    A9, 2, A9                      ; c16: (alpha>>2) + 2

          STDW    .D1T1  A15:A14, *+A3[3]               ; c17: save A15:A14
||        PACK2   .L1    A9, A9, A9                     ; c17: alpha2_2
||        MVC     .S2    CSR, B2                        ; c17: save CSR for _lv_bs4_loop

          MV      .D1X   B27, A29                       ; c18: beta4_a (0 XP)
||        PACKL4  .L1    A9, A9, A9                     ; c18: alpha24 on A
||        AND     .L2    -2, B2, B8                     ; c18: clear GIE (B8 overwritten at c0)
||        STW     .D2T2  B2, *+B15[1]                   ; c18: spill CSR to SP+4 (free slot)

          MVC     .S2    B8, CSR                        ; c19: GIE=0 before _lv_bs4_loop
          MV      .L2X   A9, B30                        ; c20: alpha24_b (0 XP)

_lv_bs4_loop:
          LDW     .D1T1  *A20++[A22], A8                ; c0: S0: row0 p
||        LDW     .D2T2  *B20++[B22], B8                ; c0: S0: row0 q
||        SPACKU4 .S1X   A10, B11, A6                   ; c0: S1: sp1
||        OR      .L1    A5, A6, A5                     ; c0: S1: P0_out
||        AND     .S2    B9, B12, B10                   ; c0: S1: sq1 & SQ
||        AND     .L2    B9, B10, B9                    ; c0: S1: sq2 & SQ

          LDW     .D1T1  *A20++[A22], A3                ; c1: S0: row1 p
||        LDW     .D2T2  *B20++[B22], B11               ; c1: S0: row1 q
||        AND     .S1    A6, A9, A8                     ; c1: S1: sp1 & SP
||        AND     .L1    A8, A9, A6                     ; c1: S1: sp2 & SP
||        OR      .L2    B10, B7, B6                    ; c1: S1: Q1_out
||        OR      .S2    B8, B6, B7                     ; c1: S1: Q0_out

          LDW     .D1T1  *A20++[A22], A9                ; c2: S0: row2 p
||        LDW     .D2T2  *B20++[B22], B10               ; c2: S0: row2 q
||        OR      .S1    A8, A7, A8                     ; c2: S1: P1_out
||        OR      .S2    B9, B5, B8                     ; c2: S1: Q2_out
||        PACKH2  .L2    B6, B7, B5                     ; c2: S1: rev Q

          LDW     .D1T1  *A20++[A22], A7                ; c3: S0: row3 p
||        LDW     .D2T2  *B20++[B22], B5                ; c3: S0: row3 q
||        PACK2   .S1    A5, A8, A7                     ; c3: S1: rev P
||        PACK2   .S2    B6, B7, B9                     ; c3: S1: rev Q
||        PACKH2  .L2    B4, B8, B7                     ; c3: S1: rev Q

          OR      .D1    A6, A4, A5                     ; c4: S1: P2_out
||        PACKH2  .S1    A5, A8, A4                     ; c4: S1: rev P
||        PACK2   .S2    B4, B8, B4                     ; c4: S1: rev Q
||        PACKH4  .L2    B7, B5, B6                     ; c4: S1: out Q row3

          PACK2   .S1    A5, A3, A10                    ; c5: S1: rev P
||        PACKH2  .L1    A5, A3, A5                     ; c5: S1: rev P
||        PACKL4  .L2    B4, B9, B10                    ; c5: S1: out Q row0

          PACKH2  .S1    A3, A8, A6                     ; c6: S0: fwd P
||        PACK2   .S2    B11, B8, B4                    ; c6: S0: fwd Q
||        PACKL4  .L1    A7, A10, A11                   ; c6: S1: out P row0
||        PACKH4  .L2    B4, B9, B9                     ; c6: S1: out Q row1
|| [B1]   STW     .D2T2  B10, *B21++[B22]               ; c6: S1: store Q row0

          PACK2   .S1    A3, A8, A3                     ; c7: S0: fwd P
||        PACKH2  .S2    B11, B8, B9                    ; c7: S0: fwd Q
||        PACKH4  .L1    A7, A10, A8                    ; c7: S1: out P row1
||        PACKL4  .L2    B7, B5, B7                     ; c7: S1: out Q row2
|| [B1]   STW     .D1T1  A11, *A21++[A22]               ; c7: S1: store P row0
|| [B1]   STW     .D2T2  B9, *B21++[B22]                ; c7: S1: store Q row1

          PACKH2  .S1    A7, A9, A8                     ; c8: S0: fwd P
||        PACKH2  .S2    B5, B10, B11                   ; c8: S0: fwd Q
||        PACKL4  .L1    A4, A5, A10                    ; c8: S1: out P row2
|| [B1]   STW     .D1T1  A8, *A21++[A22]                ; c8: S1: store P row1
|| [B1]   STW     .D2T2  B7, *B21++[B22]                ; c8: S1: store Q row2

          PACK2   .S1    A7, A9, A13                    ; c9: S0: fwd P
||        PACKL4  .L1    A8, A6, A7                     ; c9: S0: P1
||        PACK2   .S2    B5, B10, B7                    ; c9: S0: fwd Q
||        PACKL4  .L2    B11, B9, B5                    ; c9: S0: Q2
|| [B1]   STW     .D1T1  A10, *A21++[A22]               ; c9: S1: store P row2
|| [B1]   STW     .D2T2  B6, *B21++[B22]                ; c9: S1: store Q row3

          PACKH4  .L1    A8, A6, A6                     ; c10: S0: P0
||        PACKL4  .L2    B7, B4, B6                     ; c10: S0: Q0
||        UNPKHU4 .S1    A7, A10                        ; c10: S0: hp1
||        UNPKLU4 .S2    B5, B8                         ; c10: S0: lq2

          PACKH4  .L2    B7, B4, B7                     ; c11: S0: Q1
||        SUBABS4 .L1    A7, A6, A15                    ; c11: S0: |P1-P0|
||        UNPKHU4 .S1    A6, A11                        ; c11: S0: hp0
||        UNPKLU4 .S2    B6, B10                        ; c11: S0: lq0
||        ADD2    .D1    A10, A10, A9                   ; c11: S0: 2*hp1

          PACKH4  .L2    B11, B9, B4                    ; c12: S0: Q3
||        SUBABS4 .L1X   A6, B6, A16                    ; c12: S0: |P0-Q0|
||        UNPKLU4 .S2X   A6, B11                        ; c12: S0: lp0
||        UNPKHU4 .S1X   B6, A14                        ; c12: S0: hq0

          PACKH4  .L1    A13, A3, A8                    ; c13: S0: P2
||        SUBABS4 .L2    B7, B6, B17                    ; c13: S0: |Q1-Q0|
||        UNPKHU4 .S1X   B5, A12                        ; c13: S0: hq2
||        UNPKLU4 .S2    B4, B9                         ; c13: S0: lq3
||        ADD2    .D1    A11, A14, A17                  ; c13: S0: hp0+hq0
||        ADD2    .D2    B11, B10, B18                  ; c13: S0: lp0+lq0

          PACKL4  .L1    A13, A3, A3                    ; c14: S0: P3
||        UNPKLU4 .L2X   A7, B19                        ; c14: S0: lp1
||        UNPKHU4 .S1X   B7, A13                        ; c14: S0: hq1
||        UNPKLU4 .S2    B7, B13                        ; c14: S0: lq1
||        ADD2    .D1    A14, A10, A18                  ; c14: S0: hq0+hp1
||        ADD2    .D2    B9, B8, B9                     ; c14: S0: lq3+lq2

          UNPKLU4 .S2X   A8, B9                         ; c15: S0: lp2
||        UNPKHU4 .S1X   B4, A19                        ; c15: S0: hq3
||        ADD2    .D1    A17, A13, A14                  ; c15: S0: hp0+hq0+hq1
||        ADD2    .L1    A12, A10, A23                  ; c15: S0: hq2+hp1
||        ADD2    .D2    B18, B13, B12                  ; c15: S0: lp0+lq0+lq1
||        ADD2    .L2    B9, B9, B16                    ; c15: S0: 2*(lq3+lq2)

          CMPGTU4 .S1    A27, A16, A24                  ; c16: S0: alpha > |P0-Q0|
||        UNPKLU4 .S2X   A3, B25                        ; c16: S0: lp3
||        ADD2    .L1    A14, A14, A25                  ; c16: S0: 2*htq
||        ADD2    .D1    A19, A12, A19                  ; c16: S0: hq3+hq2
||        ADD2    .L2    B12, B12, B23                  ; c16: S0: 2*ltq
||        ADD2    .D2    B13, B13, B26                  ; c16: S0: 2*lq1

          CMPGTU4 .S1    A29, A15, A15                  ; c17: S0: beta > |P1-P0|
||        CMPGTU4 .S2    B27, B17, B24                  ; c17: S0: beta > |Q1-Q0|
||        ADD2    .L1    A25, A23, A25                  ; c17: S0: 2*htq+hq2+hp1
||        ADD2    .D1    A13, A13, A23                  ; c17: S0: 2*hq1
||        ADD2    .D2    B8, B19, B31                   ; c17: S0: lq2+lp1
||        ADD2    .L2    B10, B19, B10                  ; c17: S0: lq0+lp1

          CMPGTU4 .S2X   B30, A16, B25                  ; c18: S0: alpha2 > |P0-Q0| on B
||        AND     .D1    A24, A15, A24                  ; c18: S0: m0 & mp
||        UNPKHU4 .S1    A8, A15                        ; c18: S0: hp2
||        ADD2    .L1    A25, A31, A25                  ; c18: S0: +4
||        ADD2    .L2    B9, B13, B17                   ; c18: S0: lp2+lq1
||        ADD2    .D2    B25, B9, B2                    ; c18: S0: lp3+lp2

          UNPKHU4 .S1    A3, A26                        ; c19: S0: hp3
||        ADD2    .L1    A17, A10, A16                  ; c19: S0: hp0+hq0+hp1
||        ADD2    .D1    A19, A19, A10                  ; c19: S0: 2*(hq3+hq2)
||        ADD2    .D2    B18, B19, B10                  ; c19: S0: lp0+lq0+lp1
||        ADD2    .S2    B2, B2, B18                    ; c19: S0: 2*(lp3+lp2)
||        ADD2    .L2    B26, B10, B26                  ; c19: S0: 2*lq1+lq0+lp1

          SUBABS4 .L2    B5, B6, B19                    ; c20: S0: |Q2-Q0|
||        ADD2    .L1    A11, A13, A17                  ; c20: S0: hp0+hq1
||        ADD2    .S1    A14, A12, A18                  ; c20: S0: htq+hq2
||        ADD2    .D1    A23, A18, A11                  ; c20: S0: 2*hq1+hq0+hp1
||        ADD2    .S2    B19, B19, B23                  ; c20: S0: 2*lp1
||        ADD2    .D2    B23, B31, B31                  ; c20: S0: 2*ltq+lq2+lp1

          SUBABS4 .L1    A8, A6, A19                    ; c21: S0: |P2-P0|
||        AND     .D2X   B24, A24, B13                  ; c21: S0: m on B
||        SHR2    .S1    A25, 3, A10                    ; c21: S0: hsq0
||        ADD2    .D1    A10, A12, A12                  ; c21: S0: 2*hq3+3*hq2
||        ADD2    .S2    B11, B13, B26                  ; c21: S0: lp0+lq1
||        ADD2    .L2    B26, B28, B11                  ; c21: S0: +2

          AND     .S2    B13, B25, B16                  ; c22: S0: m & s on B
||        XPND4   .M2    B13, B8                        ; c22: S0: M on M2
||        ADD2    .L1    A15, A13, A13                  ; c22: S0: hp2+hq1
||        ADD2    .D1    A26, A15, A23                  ; c22: S0: hp3+hp2
||        ADD2    .S1    A11, A30, A11                  ; c22: S0: +2
||        ADD2    .L2    B31, B29, B24                  ; c22: S0: +4
||        ADD2    .D2    B16, B8, B31                   ; c22: S0: 2*lq3+3*lq2

          XPND4   .M1X   B13, A11                       ; c23: S0: M on M1X
||        ADD2    .L1    A16, A15, A12                  ; c23: S0: htp+hp2
||        ADD2    .S1    A23, A23, A25                  ; c23: S0: 2*(hp3+hp2)
||        ADD2    .D1    A12, A14, A14                  ; c23: S0: +htq
||        ADD2    .D2    B10, B10, B26                  ; c23: S0: 2*ltp
||        ADD2    .S2    B23, B26, B23                  ; c23: S0: 2*lp1+lp0+lq1
||        ADD2    .L2    B12, B8, B25                   ; c23: S0: ltq+lq2

          CMPGTU4 .S2    B27, B19, B12                  ; c24: S0: beta > |Q2-Q0|
||        ADD2    .L1    A16, A16, A23                  ; c24: S0: 2*htp
||        ADD2    .D1    A14, A31, A24                  ; c24: S0: +4
||        SHR2    .S1    A11, 2, A14                    ; c24: S0: hwq0
||        ADD2    .L2    B18, B9, B13                   ; c24: S0: 2*lp3+3*lp2
||        ADD2    .D2    B31, B12, B18                  ; c24: S0: +ltq

          CMPGTU4 .S1    A29, A19, A15                  ; c25: S0: beta > |P2-P0|
||        ADD2    .L1    A25, A15, A19                  ; c25: S0: 2*hp3+3*hp2
||        ADD2    .D1    A18, A30, A18                  ; c25: S0: +2
||        ADD2    .L2    B10, B9, B9                    ; c25: S0: ltp+lp2
||        ADD2    .D2    B26, B17, B24                  ; c25: S0: 2*ltp+lp2+lq1
||        SHR2    .S2    B24, 3, B17                    ; c25: S0: lsq0

          AND     .S1X   A15, B16, A15                  ; c26: S0: SP bits on A
||        AND     .S2    B12, B16, B16                  ; c26: S0: SQ bits on B
||        ADD2    .L1    A19, A16, A16                  ; c26: S0: +htp
||        ADD2    .D1    A9, A17, A9                    ; c26: S0: 2*hp1+hp0+hq1
||        ADD2    .L2    B23, B28, B19                  ; c26: S0: +2
||        ADD2    .D2    B25, B28, B12                  ; c26: S0: +2

          XPND4   .M1    A15, A9                        ; c27: S0: SP on M1
||        XPND4   .M2    B16, B9                        ; c27: S0: SQ on M2
||        ADD2    .D1    A23, A13, A16                  ; c27: S0: 2*htp+hp2+hq1
||        ADD2    .L1    A16, A31, A15                  ; c27: S0: +4
||        SHR2    .S1    A24, 3, A13                    ; c27: S0: hsq2
||        ADD2    .L2    B24, B29, B11                  ; c27: S0: +4
||        ADD2    .D2    B18, B29, B18                  ; c27: S0: +4
||        SHR2    .S2    B11, 2, B16                    ; c27: S0: lwq0

          ADD2    .L1    A16, A31, A17                  ; c28: S0: +4
||        ADD2    .D1    A9, A30, A16                   ; c28: S0: +2
||        SHR2    .S1    A18, 2, A14                    ; c28: S0: hsq1
||        ADD2    .D2    B9, B28, B11                   ; c28: S0: +2
||        SHR2    .S2    B11, 3, B16                    ; c28: S0: lsp0
||        PACKL4  .L2X   B16, A14, B23                  ; c28: S0: wq0 rot16

          ADD2    .D1    A12, A30, A10                  ; c29: S0: +2
||        SHR2    .S1    A17, 3, A12                    ; c29: S0: hsp0
||        ADD2    .D2    B13, B10, B13                  ; c29: S0: +ltp
||        SHR2    .S2    B19, 2, B10                    ; c29: S0: lwp0
||        PACKL4  .L2X   B17, A10, B17                  ; c29: S0: sq0 rot16
||        ROTL    .M2    B23, 16, B13                   ; c29: S0: wq0
||        ANDN    .L1    A7, A9, A7                     ; c29: S0: P1 & ~SP

          ANDN    .D1    A11, A9, A16                   ; c30: S0: WP = M & ~SP
||        SHR2    .S1    A16, 2, A17                    ; c30: S0: hwp0
||        ADD2    .D2    B13, B29, B17                  ; c30: S0: +4
||        ROTL    .M2    B17, 16, B18                   ; c30: S0: sq0
||        ANDN    .L2    B6, B8, B6                     ; c30: S0: Q0 & ~M
||        PACKH4  .L1    A4, A5, A5                     ; c30: S1: out P row3
|| [B0]   B       .S2    _lv_bs4_loop                   ; c30: loop back if cnt!=0

          SHR2    .S1    A15, 3, A8                     ; c31: S0: hsp2
||        SHR2    .S2    B18, 3, B19                    ; c31: S0: lsq2
||        ANDN    .D1    A8, A9, A4                     ; c31: S0: P2 & ~SP
||        ANDN    .L2    B7, B9, B7                     ; c31: S0: Q1 & ~SQ
|| [B0]   SUB     .D2    B0, 1, B0                      ; c31: cnt--

          ANDN    .D2    B8, B9, B8                     ; c32: S0: WQ = M & ~SQ
||        SHR2    .S2    B12, 2, B10                    ; c32: S0: lsq1
||        SPACKU4 .S1X   A17, B10, A11                  ; c32: S0: wp0
||        PACKL4  .L2X   B19, A13, B12                  ; c32: S0: sq2 rot16
||        ANDN    .D1    A6, A11, A6                    ; c32: S0: P0 & ~M

          SHR2    .S2    B17, 3, B8                     ; c33: S0: lsp2
||        SPACKU4 .S1X   A12, B16, A12                  ; c33: S0: sp0
||        PACKL4  .L2X   B10, A14, B10                  ; c33: S0: sq1 rot16
||        ROTL    .M2    B12, 16, B10                   ; c33: S0: sq2
||        AND     .D1    A11, A16, A11                  ; c33: S0: wp0 & WP
||        AND     .D2    B8, B13, B12                   ; c33: S0: wq0 & WQ

          SHR2    .S1    A10, 2, A10                    ; c34: S0: hsp1
||        SHR2    .S2    B11, 2, B11                    ; c34: S0: lsp1
||        ROTL    .M2    B10, 16, B12                   ; c34: S0: sq1
||        AND     .D1    A12, A9, A12                   ; c34: S0: sp0 & SP
||        ANDN    .L2    B5, B9, B5                     ; c34: S0: Q2 & ~SQ
||        AND     .D2    B9, B18, B13                   ; c34: S0: sq0 & SQ

          SPACKU4 .S1X   A8, B8, A8                     ; c35: S0: sp2
||        OR      .L1    A12, A11, A5                   ; c35: S0: sp0|wp0
||        OR      .S2    B13, B12, B8                   ; c35: S0: sq0|wq0
|| [B1]   STW     .D1T1  A5, *A21++[A22]                ; c35: S1: store P row3
||        MVK     .D2    1, B1                          ; c35: enable stores from iter 1

_lv_bs4_epi:
          SPACKU4 .S1X   A10, B11, A6                   ; c0: S1: sp1
||        OR      .L1    A5, A6, A5                     ; c0: S1: P0_out
||        AND     .S2    B9, B12, B10                   ; c0: S1: sq1 & SQ
||        AND     .L2    B9, B10, B9                    ; c0: S1: sq2 & SQ

          AND     .S1    A6, A9, A8                     ; c1: S1: sp1 & SP
||        AND     .L1    A8, A9, A6                     ; c1: S1: sp2 & SP
||        OR      .L2    B10, B7, B6                    ; c1: S1: Q1_out
||        OR      .S2    B8, B6, B7                     ; c1: S1: Q0_out

          OR      .S1    A8, A7, A8                     ; c2: S1: P1_out
||        OR      .S2    B9, B5, B8                     ; c2: S1: Q2_out
||        PACKH2  .L2    B6, B7, B5                     ; c2: S1: rev Q

          PACK2   .S1    A5, A8, A7                     ; c3: S1: rev P
||        PACK2   .S2    B6, B7, B9                     ; c3: S1: rev Q
||        PACKH2  .L2    B4, B8, B7                     ; c3: S1: rev Q

          OR      .D1    A6, A4, A5                     ; c4: S1: P2_out
||        PACKH2  .S1    A5, A8, A4                     ; c4: S1: rev P
||        PACK2   .S2    B4, B8, B4                     ; c4: S1: rev Q
||        PACKH4  .L2    B7, B5, B6                     ; c4: S1: out Q row3

          PACK2   .S1    A5, A3, A10                    ; c5: S1: rev P
||        PACKH2  .L1    A5, A3, A5                     ; c5: S1: rev P
||        PACKL4  .L2    B4, B9, B10                    ; c5: S1: out Q row0

          PACKL4  .L1    A7, A10, A11                   ; c6: S1: out P row0
||        PACKH4  .L2    B4, B9, B9                     ; c6: S1: out Q row1
||        STW     .D2T2  B10, *B21++[B22]               ; c6: S1: store Q row0

          PACKH4  .L1    A7, A10, A8                    ; c7: S1: out P row1
||        PACKL4  .L2    B7, B5, B7                     ; c7: S1: out Q row2
||        STW     .D1T1  A11, *A21++[A22]               ; c7: S1: store P row0
||        STW     .D2T2  B9, *B21++[B22]                ; c7: S1: store Q row1

          PACKL4  .L1    A4, A5, A10                    ; c8: S1: out P row2
||        STW     .D1T1  A8, *A21++[A22]                ; c8: S1: store P row1
||        STW     .D2T2  B7, *B21++[B22]                ; c8: S1: store Q row2

          STW     .D1T1  A10, *A21++[A22]               ; c9: S1: store P row2
||        STW     .D2T2  B6, *B21++[B22]                ; c9: S1: store Q row3

          NOP                                               ; c10
          NOP                                               ; c11
          NOP                                               ; c12
          NOP                                               ; c13
          NOP                                               ; c14
          NOP                                               ; c15
          NOP                                               ; c16
          NOP                                               ; c17
          NOP                                               ; c18
          NOP                                               ; c19
          NOP                                               ; c20
          NOP                                               ; c21
          NOP                                               ; c22
          NOP                                               ; c23
          NOP                                               ; c24
          NOP                                               ; c25
          NOP                                               ; c26
          NOP                                               ; c27
          NOP                                               ; c28
          NOP                                               ; c29
          PACKH4  .L1    A4, A5, A5                     ; c30: S1: out P row3

          LDW     .D2T2  *+B15[1], B2                   ; c31: reload saved CSR (lands c36)
          NOP                                               ; c32
          NOP                                               ; c33
          NOP                                               ; c34
          STW     .D1T1  A5, *A21++[A22]                ; c35: S1: store P row3

          MV      .L1X   B15, A3                        ; c36: A3 = SP (0 XP)

          LDDW    .D1T1  *+A3[1], A11:A10               ; c37: restore A11:A10 (lands +6)
||        LDDW    .D2T2  *+B15[4], B11:B10              ; c37: restore B11:B10 (lands +6)

          LDDW    .D1T1  *+A3[2], A13:A12               ; c38: restore A13:A12 (lands +7)
||        LDDW    .D2T2  *+B15[5], B13:B12              ; c38: restore B13:B12 (lands +7)
||        B       .S2    B3                             ; c38: return to caller (eff +8)

          LDDW    .D1T1  *+A3[3], A15:A14               ; c39: restore A15:A14 (lands +8)
||        ADDK    .S2    48, B15                        ; c39: free 48B stack frame

          MVC     .S2    B2, CSR                        ; c40: restore CSR (in B B3 delay slot)
          NOP                                               ; c41
          NOP                                               ; c42
          NOP                                           ; c43: branch delay slot


; ============================================================================
; _dbk_inter_mb_uniform(cur=A4) -> A4 (1 if all 16 slots & MVs identical)
;   17 cycles total, zero stack frame, zero bank conflicts, zero XP stalls.
; ============================================================================
        .sect   ".c64avc_hot:_dbk_inter_mb_uniform"
        .global _dbk_inter_mb_uniform
_dbk_inter_mb_uniform:
          MV      .L2X   A4, B4                         ; c0: B4 = cur (0 XP)
||        LDDW    .D1T1  *+A4[0], A7:A6                 ; c0: mv[0..1] (lands c5)

          LDDW    .D1T1  *+A4[8], A9:A8                 ; c1: slot[0..7] (lands c6)
||        LDDW    .D2T2  *+B4[9], B9:B8                 ; c1: slot[8..15] (lands c6)

          LDDW    .D1T1  *+A4[1], A17:A16               ; c2: mv[2..3] (lands c7)
||        LDDW    .D2T2  *+B4[2], B17:B16               ; c2: mv[4..5] (lands c7)

          LDDW    .D1T1  *+A4[3], A19:A18               ; c3: mv[6..7] (lands c8)
||        LDDW    .D2T2  *+B4[4], B19:B18               ; c3: mv[8..9] (lands c8)

          LDDW    .D1T1  *+A4[5], A21:A20               ; c4: mv[10..11] (lands c9)
||        LDDW    .D2T2  *+B4[6], B21:B20               ; c4: mv[12..13] (lands c9)

          LDDW    .D2T2  *+B4[7], B23:B22               ; c5: mv[14..15] (lands c10)
||        MV      .L2X   A6, B6                         ; c5: ref_mv on B (load -> 0 XP)
||        XOR     .L1    A7, A6, A22                    ; c5: mv1 ^ ref_mv

          EXTU    .S1    A8, 24, 24, A3                 ; c6: s0 byte
||        XOR     .L1    A8, A9, A23                    ; c6: slot0 ^ slot1
||        XOR     .L2    B8, B9, B24                    ; c6: slot2 ^ slot3

          PACK2   .S1    A3, A3, A3                     ; c7: [0,s0,0,s0]
||        XOR     .L1    A16, A6, A16                   ; c7: mv2 ^ ref
||        XOR     .D1    A17, A6, A17                   ; c7: mv3 ^ ref
||        XOR     .L2    B16, B6, B16                   ; c7: mv4 ^ ref
||        XOR     .D2    B17, B6, B17                   ; c7: mv5 ^ ref
||        XOR     .S2X   B8, A8, B25                    ; c7: slot2 ^ slot0 (load A8 -> 0 XP)

          PACKL4  .L1    A3, A3, A3                     ; c8: s_rep
||        OR      .D1    A16, A17, A16                  ; c8: d23
||        OR      .S1    A22, A23, A22                  ; c8: d1s
||        XOR     .L2    B18, B6, B18                   ; c8: mv8 ^ ref
||        XOR     .D2    B19, B6, B19                   ; c8: mv9 ^ ref
||        OR      .S2    B16, B17, B16                  ; c8: d45

          XOR     .L1    A8, A3, A8                     ; c9: slot0 ^ s_rep
||        XOR     .S1    A18, A6, A18                   ; c9: mv6 ^ ref
||        XOR     .D1    A19, A6, A19                   ; c9: mv7 ^ ref
||        XOR     .L2    B20, B6, B20                   ; c9: mv12 ^ ref
||        XOR     .D2    B21, B6, B21                   ; c9: mv13 ^ ref
||        OR      .S2    B24, B25, B24                  ; c9: d_slots_b

          OR      .S2    B16, B24, B16                  ; c10: d45 | d_slots_b
||        XOR     .L1    A20, A6, A20                   ; c10: mv10 ^ ref
||        XOR     .D1    A21, A6, A21                   ; c10: mv11 ^ ref
||        OR      .S1    A22, A16, A22                  ; c10: d_a
||        XOR     .L2    B22, B6, B22                   ; c10: mv14 ^ ref
||        XOR     .D2    B23, B6, B23                   ; c10: mv15 ^ ref

          B       .S2    B3                             ; c11: return (eff c17)
||        OR      .L1    A18, A19, A18                  ; c11: d67
||        OR      .D1    A20, A21, A20                  ; c11: d1011
||        OR      .S1    A22, A8, A22                   ; c11: d_a
||        OR      .L2    B18, B19, B18                  ; c11: d89
||        OR      .D2    B20, B21, B20                  ; c11: d1213

          OR      .L1    A18, A20, A18                  ; c12: d_a2
||        OR      .L2    B22, B23, B22                  ; c12: d1415 (ready c13 -> 0 XP at c14)
||        OR      .D2    B18, B20, B18                  ; c12: d89_1213

          OR      .L1    A22, A18, A22                  ; c13: d_a_all
||        OR      .D2    B16, B18, B16                  ; c13: d_b_rest (ready c14 -> 0 XP at c15)

          OR      .L1X   A22, B22, A22                  ; c14: d_a | d1415 (0 XP)

          OR      .L1X   A22, B16, A22                  ; c15: d_all (0 XP)

          CMPEQ   .L1    0, A22, A4                     ; c16: return (d_all == 0)


; ============================================================================
; _dbk_bs_h_inter(nz_m=A4, slot_p=B4, slot_q=A6, mv_p=B6, mv_q=A8) -> A4
;   23 cycles total, branch-free, zero stack frame, zero XP stalls.
; ============================================================================
        .sect   ".c64avc_hot:_dbk_bs_h_inter"
        .global _dbk_bs_h_inter
_dbk_bs_h_inter:
          LDW     .D2T2  *+B6[0], B8                    ; c0: p0 (lands c5)
||        LDW     .D1T1  *+A8[0], A7                    ; c0: q0 (lands c5)
||        MVKL    .S1    0x0003, A16                    ; c0: c3 lo on A
||        MVKL    .S2    0x0003, B16                    ; c0: c3 lo on B
||        XPND4   .M1    A4, A18                        ; c0: xpnd4(nz_m) (lands c2)

          LDW     .D2T2  *+B6[1], B9                    ; c1: p1 (lands c6)
||        LDW     .D1T1  *+A8[1], A9                    ; c1: q1 (lands c6)
||        MVKH    .S1    0x00030000, A16                ; c1: c3_a = 0x00030003
||        MVKH    .S2    0x00030000, B16                ; c1: c3_b = 0x00030003

          LDW     .D2T2  *+B6[2], B20                   ; c2: p2 (lands c7)
||        LDW     .D1T1  *+A8[2], A20                   ; c2: q2 (lands c7)
||        MVKL    .S1    0xFFFD, A17                    ; c2: cm3 lo on A
||        MVKL    .S2    0xFFFD, B17                    ; c2: cm3 lo on B

          LDW     .D2T2  *+B6[3], B21                   ; c3: p3 (lands c8)
||        LDW     .D1T1  *+A8[3], A21                   ; c3: q3 (lands c8)
||        MVKH    .S1    0xFFFD0000, A17                ; c3: cm3_a = 0xFFFDFFFD
||        MVKH    .S2    0xFFFD0000, B17                ; c3: cm3_b = 0xFFFDFFFD

          LDW     .D2T2  *B4, B5                        ; c4: sp (lands c9)
||        LDW     .D1T1  *A6, A5                        ; c4: sq (lands c9)
||        MVKL    .S1    0x0202, A22                    ; c4: 0x02020202 lo
||        MVKL    .S2    0x0101, B22                    ; c4: 0x01010101 lo

          SUB2    .L1X   A7, B8, A7                     ; c5: d0 = q0 - p0 (load -> 0 XP)
||        MVKH    .S1    0x02020000, A22                ; c5: 0x02020202
||        MVKH    .S2    0x01010000, B22                ; c5: 0x01010101

          SUB2    .L2X   B9, A9, B9                     ; c6: d1 = p1 - q1 (load -> 0 XP)
||        CMPGT2  .S1    A7, A16, A8                    ; c6: d0 > 3
||        AND     .D1    A18, A22, A18                  ; c6: bs2 = xpnd4(nz_m) & 0x02020202

          SUB2    .L1X   A20, B20, A20                  ; c7: d2 = q2 - p2 (load -> 0 XP)
||        CMPGT2  .S1    A17, A7, A7                    ; c7: -3 > d0
||        CMPGT2  .S2    B9, B16, B7                    ; c7: d1 > 3

          SUB2    .L2X   B21, A21, B21                  ; c8: d3 = p3 - q3 (load -> 0 XP)
||        OR      .L1    A8, A7, A7                     ; c8: t0
||        CMPGT2  .S1    A20, A16, A8                   ; c8: d2 > 3
||        CMPGT2  .S2    B17, B9, B9                    ; c8: -3 > d1

          CMPEQ4  .S1X   A5, B5, A5                     ; c9: eq4(sq, sp) (load -> 0 XP)
||        OR      .L2    B7, B9, B9                     ; c9: t1
||        CMPGT2  .S2    B21, B16, B7                   ; c9: d3 > 3
||        ZERO    .D2    B19                            ; c9: zero_b

          XOR     .D1    15, A5, A5                     ; c10: slot_m = 0x0F ^ eq4
||        CMPGT2  .S1    A17, A20, A20                  ; c10: -3 > d2
||        CMPGT2  .S2    B17, B21, B21                  ; c10: -3 > d3

          OR      .L1    A8, A20, A20                   ; c11: t2
||        OR      .L2    B7, B21, B21                   ; c11: t3
||        PACK2   .S2X   B9, A7, B6                     ; c11: t10 = [0, t1, 0, t0] (0 XP)

          MV      .D2X   A5, B5                         ; c12: slot_m on B (0 XP)

          PACK2   .L2X   B21, A20, B21                  ; c13: t32 = [0, t3, 0, t2] (0 XP)

          PACKL4  .L2    B21, B6, B6                    ; c14: [t3, t2, t1, t0]
||        MV      .D2X   A4, B4                         ; c14: nz_m on B (0 XP)

          CMPGTU4 .S2    B6, B19, B6                    ; c15: mv_m

          OR      .L2    B5, B6, B6                     ; c16: slot_m | mv_m

          ANDN    .L2    B6, B4, B6                     ; c17: m1 &= ~nz_m
||        B       .S2    B3                             ; c17: return (eff c23)

          XPND4   .M2    B6, B6                         ; c18: xpnd4(m1) (lands c20)

          NOP                                               ; c19
          AND     .L2    B6, B22, B6                    ; c20: bs1 = xpnd4(m1) & 0x01010101

          NOP                                               ; c21
          OR      .L1X   A18, B6, A4                    ; c22: return bs2 | bs1 (0 XP)


; ============================================================================
; _dbk_bs_v_inter(nz_m=A4, slot_p=B4, slot_q=A6, mv_p=B6, mv_q=A8) -> A4
;   25 cycles total, branch-free, zero stack frame, zero XP stalls.
; ============================================================================
        .sect   ".c64avc_hot:_dbk_bs_v_inter"
        .global _dbk_bs_v_inter
_dbk_bs_v_inter:
          LDW     .D2T2  *+B6[0], B8                    ; c0: p0 (lands c5)
||        LDW     .D1T1  *+A8[0], A7                    ; c0: q0 (lands c5)
||        MVKL    .S1    0x0003, A16                    ; c0: c3 lo A
||        MVKL    .S2    0x0003, B16                    ; c0: c3 lo B
||        XPND4   .M1    A4, A18                        ; c0: xpnd4(nz_m) (lands c2)

          LDW     .D2T2  *+B6[4], B9                    ; c1: p1 (lands c6)
||        LDW     .D1T1  *+A8[4], A9                    ; c1: q1 (lands c6)
||        MVKH    .S1    0x00030000, A16                ; c1: c3_a
||        MVKH    .S2    0x00030000, B16                ; c1: c3_b

          LDW     .D2T2  *+B6[8], B20                   ; c2: p2 (lands c7)
||        LDW     .D1T1  *+A8[8], A20                   ; c2: q2 (lands c7)
||        MVKL    .S1    0xFFFD, A17                    ; c2: cm3 lo A
||        MVKL    .S2    0xFFFD, B17                    ; c2: cm3 lo B

          LDW     .D2T2  *+B6[12], B21                  ; c3: p3 (lands c8)
||        LDW     .D1T1  *+A8[12], A21                  ; c3: q3 (lands c8)
||        MVKH    .S1    0xFFFD0000, A17                ; c3: cm3_a
||        MVKH    .S2    0xFFFD0000, B17                ; c3: cm3_b

          LDBU    .D2T2  *+B4[0], B24                   ; c4: sp0 (lands c9)
||        LDBU    .D1T1  *+A6[0], A24                   ; c4: sq0 (lands c9)
||        MVKL    .S1    0x0202, A22                    ; c4: 0x02020202 lo
||        MVKL    .S2    0x0101, B22                    ; c4: 0x01010101 lo

          LDBU    .D2T2  *+B4[4], B25                   ; c5: sp1 (lands c10)
||        LDBU    .D1T1  *+A6[4], A25                   ; c5: sq1 (lands c10)
||        SUB2    .L1X   A7, B8, A7                     ; c5: d0 = q0 - p0 (load -> 0 XP)
||        MVKH    .S1    0x02020000, A22                ; c5: 0x02020202
||        MVKH    .S2    0x01010000, B22                ; c5: 0x01010101

          LDBU    .D2T2  *+B4[8], B26                   ; c6: sp2 (lands c11)
||        LDBU    .D1T1  *+A6[8], A26                   ; c6: sq2 (lands c11)
||        SUB2    .L2X   B9, A9, B9                     ; c6: d1 = p1 - q1 (load -> 0 XP)
||        CMPGT2  .S1    A7, A16, A8                    ; c6: d0 > 3

          LDBU    .D2T2  *+B4[12], B27                  ; c7: sp3 (lands c12)
||        LDBU    .D1T1  *+A6[12], A27                  ; c7: sq3 (lands c12)
||        SUB2    .L1X   A20, B20, A20                  ; c7: d2 = q2 - p2 (load -> 0 XP)
||        CMPGT2  .S1    A17, A7, A7                    ; c7: -3 > d0
||        CMPGT2  .S2    B9, B16, B7                    ; c7: d1 > 3

          SUB2    .L2X   B21, A21, B21                  ; c8: d3 = p3 - q3 (load -> 0 XP)
||        OR      .L1    A8, A7, A7                     ; c8: t0
||        CMPGT2  .S1    A20, A16, A8                   ; c8: d2 > 3
||        CMPGT2  .S2    B17, B9, B9                    ; c8: -3 > d1
||        AND     .D1    A18, A22, A18                  ; c8: bs2 = xpnd4(nz_m) & 0x02020202

          OR      .L2    B7, B9, B9                     ; c9: t1
||        CMPGT2  .S1    A17, A20, A20                  ; c9: -3 > d2
||        CMPGT2  .S2    B21, B16, B7                   ; c9: d3 > 3
||        ZERO    .D2    B19                            ; c9: zero_b

          OR      .L1    A8, A20, A20                   ; c10: t2
||        CMPGT2  .S2    B17, B21, B21                  ; c10: -3 > d3
||        PACK2   .S1    A25, A24, A24                  ; c10: sq10
||        PACK2   .L2    B25, B24, B24                  ; c10: sp10

          OR      .L2    B7, B21, B21                   ; c11: t3
||        PACK2   .S2X   B9, A7, B6                     ; c11: t10 = [0, t1, 0, t0] (0 XP)

          PACK2   .S1    A27, A26, A26                  ; c12: sq32
||        PACK2   .S2    B27, B26, B26                  ; c12: sp32
||        PACK2   .L2X   B21, A20, B21                  ; c12: t32 = [0, t3, 0, t2] (0 XP)

          PACKL4  .L1    A26, A24, A24                  ; c13: sq = [sq3,sq2,sq1,sq0]
||        PACKL4  .L2    B26, B24, B24                  ; c13: sp = [sp3,sp2,sp1,sp0]
||        MV      .D2X   A4, B4                         ; c13: nz_m on B (0 XP)

          PACKL4  .L2    B21, B6, B6                    ; c14: t3210 = [t3,t2,t1,t0]

          CMPGTU4 .S2    B6, B19, B6                    ; c15: mv_m
||        CMPEQ4  .S1X   A24, B24, A5                   ; c15: slot_eq (B24 wrote c13 -> 0 XP!)

          XOR     .L1    15, A5, A5                     ; c16: slot_m = 0x0F ^ slot_eq

          NOP                                               ; c17
          OR      .L2X   B6, A5, B6                     ; c18: slot_m | mv_m (0 XP)

          ANDN    .L2    B6, B4, B6                     ; c19: m1 &= ~nz_m
||        B       .S2    B3                             ; c19: return (eff c25)

          XPND4   .M2    B6, B6                         ; c20: xpnd4(m1) (lands c22)

          NOP                                               ; c21
          AND     .L2    B6, B22, B6                    ; c22: bs1 = xpnd4(m1) & 0x01010101

          NOP                                               ; c23
          OR      .L1X   A18, B6, A4                    ; c24: return bs2 | bs1 (0 XP)


; ============================================================================
; _dbk_skip_low_qp(cur=A4, top=B4, eff_thr=A6, rem=B6) -> A4 (n in 0..rem)
;   II = 2 cycles/MB fast-skip scanner for low-QP runs (handles top==NULL too).
;   Zero stack frame, zero OOB reads, zero XP stalls, ~128 B.
; ============================================================================
        .sect   ".c64avc_hot:_dbk_skip_low_qp"
        .global _dbk_skip_low_qp
_dbk_skip_low_qp:
          ADDK    .S1    83, A4                         ; c0: cur_p = &cur[0].qp_y
||        MV      .L2    B4, B0                         ; c0: top != NULL?
||        MVK     .S2    48, B7                         ; c0: top_stride = 48
||        MV      .D2    B6, B2                         ; c0: rem_chk = rem
||        MV      .L1X   B6, A0                         ; c0: rem_ld = rem (arg B6 -> 0 XP)
||        MVK     .D1    -1, A16                        ; c0: n_acc = -1

   [B0]   ADDK    .S2    42, B4                         ; c1: top_p = &top[0].qp_y
||        MVK     .S1    88, A7                         ; c1: cur_stride = 88
||        MVK     .D1    1, A1                          ; c1: alive = 1
||        MV      .L1X   B6, A17                        ; c1: orig_rem = rem (0 XP)

   [!B0]  MV      .L2X   A4, B4                         ; c2: if top==NULL: top_p = cur_p (0 XP)
|| [!B0]  MVK     .S2    88, B7                         ; c2: if top==NULL: top_stride = 88

   [A0]   LDBU    .D1T1  *A4++[A7], A8                  ; c3: prolog load k=0 cur (lands c8)
|| [A0]   LDBU    .D2T2  *B4++[B7], B8                  ; c3: prolog load k=0 top (lands c8)
|| [A0]   SUB     .S1    A0, 1, A0                      ; c3: rem_ld--
||        B       .S2    _skip_loop                     ; c3: pipeline branch 1 (lands c9)

          NOP                                           ; c4: prolog t=1

   [A0]   LDBU    .D1T1  *A4++[A7], A8                  ; c5: prolog load k=1 cur (lands c10)
|| [A0]   LDBU    .D2T2  *B4++[B7], B8                  ; c5: prolog load k=1 top (lands c10)
|| [A0]   SUB     .S1    A0, 1, A0                      ; c5: rem_ld--
||        B       .S2    _skip_loop                     ; c5: pipeline branch 2 (lands c11)

          NOP                                           ; c6: prolog t=3

   [A0]   LDBU    .D1T1  *A4++[A7], A8                  ; c7: prolog load k=2 cur (lands c12)
|| [A0]   LDBU    .D2T2  *B4++[B7], B8                  ; c7: prolog load k=2 top (lands c12)
|| [A0]   SUB     .S1    A0, 1, A0                      ; c7: rem_ld--
||        B       .S2    _skip_loop                     ; c7: pipeline branch 3 (lands c13)

          MAXU4   .L1X   A8, B8, A9                     ; c8: max(cur[0], top[0]) (load B8 -> 0 XP)

_skip_loop:
   [A0]   LDBU    .D1T1  *A4++[A7], A8                  ; c0: cur[k].qp_y
|| [A0]   LDBU    .D2T2  *B4++[B7], B8                  ; c0: top[k].qp_y
|| [A0]   SUB     .S1    A0, 1, A0                      ; c0: rem_ld--
|| [B2]   B       .S2    _skip_loop                     ; c0: loop while alive && rem_chk>0
|| [B2]   SUB     .L2    B2, 1, B2                      ; c0: rem_chk-- (sole B2 writer on c0)
||        CMPLT   .L1    A9, A6, A2                     ; c0: ok = (max_qp < eff_thr)

          MAXU4   .L1X   A8, B8, A9                     ; c1: max(cur_qp, top_qp) (load -> 0 XP)
||        AND     .S1    A1, A2, A1                     ; c1: alive &= ok
|| [A1]   ADD     .D1    A16, 1, A16                    ; c1: n_acc++ (reads old A1)
|| [!A1]  ZERO    .S2    B2                             ; c1: if !alive: stop loop (sole B2 writer on c1)

_skip_epi:
          B       .S2    B3                             ; c0: return (eff c6)
||        MIN2    .L1    A16, A17, A4                   ; c0: A4 = min(n_acc, orig_rem)

          NOP                                               ; c1
          NOP                                               ; c2
          NOP                                               ; c3
          NOP                                               ; c4
          NOP                                           ; c5: delay slot

