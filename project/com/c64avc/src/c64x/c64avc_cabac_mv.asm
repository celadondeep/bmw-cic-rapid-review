; c64avc_cabac_mv.asm: hand-scheduled C64x assembly for hot CABAC MB-layer helpers:
;   1. _c64avc_cabac_decode_terminate  (9.3.3.2.2.3, 16-cycle leaf fast path, exact bytewise refill on rare path)
;   2. _c64avc_mb_reset_c64x           (unrolled STNDW zero/pattern clear, 25-cycle leaf)
;   3. _c64avc_dec_part_mv_c64x        (MVD UEG3 + sign + bordered-grid MV prediction + fused partition fills)
;
; Offsets (verified by compile-time assertions in c64avc_cabac.c):
;   c64avc_cabac_t: range 0, low 4, bits_left 8, ptr 12, end 16, overflow 37, pad[0] 38, ctx 40
;   c64avc_mb_nb_t: mvd_abs 24, flags 40 (MBF_SKIP|MBF_INTRA = 0x03)
;   c64avc_mb_t:    sub_mb_type 7, intra4x4_mode 19, mv_l0 36, ref_l0 100, dpb_slot 116, mvd_abs 132, cbf_y 164
;   mvp_grid_t:     mv 0 (40*4 = 160 B), ref 160 (40 B)
;   aux:            [0] cab_row, [1] cab_tr
;
; Plain DM642 C64x (-mv6400), COFF ABI, 0 B14 references, 0 SPLOOP.

; =======================================================================================
;   1. int c64avc_cabac_decode_terminate(c64avc_cabac_t *c)   [A4 = c]
; =======================================================================================
        .sect   ".c64avc_hot:_c64avc_cabac_decode_terminate"
        .global _c64avc_cabac_decode_terminate
_c64avc_cabac_decode_terminate:
                LDW    .D1T2 *+A4[0], B5                    ; c1: range (lands c6)
||              MV     .L2X  A4, B4                         ; c1: c -> B4

                LDW    .D1T1 *+A4[1], A5                    ; c2: low (lands c7)
||              LDW    .D2T2 *+B4[2], B6                    ; c2: bits_left (lands c7)

                MVK    .S2   256, B7                        ; c3: 256
                NOP    2                                    ; c4..c5

                SUB    .L2   B5, 2, B5                      ; c6: range -= 2 (B5 landed)

                SHL    .S2   B5, B6, B8                     ; c7: scaled = range << bits_left
||              CMPLTU .L2   B5, B7, B1                     ; c7: range < 256

                CMPLTU .L1X  A5, B8, A0                     ; c8: zero_bin = (low < scaled)
||              SHL    .S2   B5, 1, B9                      ; c8: range << 1
||              SUB    .L2   B6, 1, B2                      ; c8: bits - 1

                AND    .L2X  B1, A0, B1                     ; c9: do_renorm = zero_bin && (range < 256)
||              CMPGT  .L1X  8, B2, A1                      ; c9: bits - 1 < 8
||              XOR    .S1   1, A0, A3                      ; c9: ret = !zero_bin

                AND    .L2X  B1, A1, B0                     ; c10: need_refill = do_renorm && (bits-1 < 8) [2X]
||        [ B1] MV     .S2   B9, B5                         ; c10: range <<= 1
||        [ B1] MV     .D2   B2, B6                         ; c10: bits--
||        [ B1] MV     .S1X  B2, A7                         ; c10: bits-- on A-side for T1 store           [1X]

          [!B0] B      .S2   B3                             ; c11: fast return (takes effect after c16)
||              STW    .D1T2 B5, *+A4[0]                    ; c11: c->range = range                      [T2]
||        [ B1] STW    .D2T1 A7, *+B4[2]                    ; c11: c->bits_left = bits                   [T1]

          [!B0] MV     .L1   A3, A4                         ; c12: return 0 or 1
||        [ B0] LDW    .D1T1 *+A4[3], A6                    ; c12: ptr (lands c17)                       [T1]
||        [ B0] LDW    .D2T2 *+B4[4], B7                    ; c12: end (lands c17)                       [T2]

                NOP    4                                    ; c13..c16 (fast path returns after c16)

; ---- rare refill path (bits_left <= 7, exact equivalent of cabac_refill()) ----
                ADDK   .S1   38, A4                         ; A4 = &c->pad[0]
||              MV     .L2X  A5, B5                         ; B5 = low
||              MV     .L1X  B6, A5                         ; A5 = bits_left
                LDBU   .D1T2 *A4, B8                        ; pad0 (lands +5)
||              MVK    .S2   255, B9
                NOP    4

T_REFILL_LOOP:
                CMPLT  .L1   15, A5, A1                     ; bits_left > 15? (done)
          [ A1] B      .S1   T_REFILL_DONE
||        [!A1] CMPLTU .L2X  A6, B7, B0                     ; ptr < end?
                NOP    5

          [ B0] LDBU   .D1T2 *A6++, B6                      ; b = *ptr++ (lands +5)
||        [!B0] MVK    .S2   0, B6                          ; b = 0
||        [!B0] CMPLTU .L2   B8, B9, B1                     ; pad0 < 255?
                NOP    4
          [!B0] ADD    .L2   B8, B1, B8                     ; pad0 += (pad0 < 255)
||              SHL    .S2   B5, 8, B5                      ; low <<= 8
||              ADD    .L1   8, A5, A5                      ; bits_left += 8
                OR     .L2   B5, B6, B5                     ; low |= b
||              B      .S1   T_REFILL_LOOP
                NOP    5

T_REFILL_DONE:
                SHL    .S2   B8, 3, B6                      ; pad0 * 8
||              STW    .D2T2 B5, *+B4[1]                    ; c->low
                CMPGT  .L2X  B6, A5, B0                     ; pad0 * 8 > bits_left?
||              STW    .D2T1 A5, *+B4[2]                    ; c->bits_left                               [T1]
||              STB    .D1T2 B8, *A4                        ; c->pad[0]                                  [T2]
                ADD    .L1   -1, A4, A4                     ; &c->overflow
||              MVK    .S2   1, B6
                B      .S2   B3
||              STW    .D2T1 A6, *+B4[3]                    ; c->ptr                                     [T1]
||        [ B0] STB    .D1T2 B6, *A4                        ; c->overflow = 1                            [T2]
                MVK    .L1   0, A4                          ; return 0
                NOP    4

; =======================================================================================
;   2. void c64avc_mb_reset_c64x(c64avc_mb_t *mb)   [A4 = mb]
;   Clears offsets 7..15 (zero), 19..34 (0x02), 36..99 (zero), 100..131 (0xff),
;   132..163 (zero), 164..171 (zero). Preserves 0..6 and 16..18.
; =======================================================================================
        .sect   ".c64avc_hot:_c64avc_mb_reset_c64x"
        .global _c64avc_mb_reset_c64x
_c64avc_mb_reset_c64x:
                MVK    .L1   0, A6                          ; zero lo
||              MVK    .S1   0, A7                          ; zero hi
||              MVK    .L2   -1, B6                         ; 0xffffffff lo
||              MVK    .S2   -1, B7                         ; 0xffffffff hi
||              ADD    .D1   A4, 8, A5                      ; mb + 8
||              MV     .D2X  A4, B5                         ; mb -> B5

                MVKL   .S1   0x02020202, A8
||              ADD    .D1   A4, 19, A3                     ; &mb->intra4x4_mode[0] (offset 19, ucst5)
||              ADDK   .S2   36, B5                         ; &mb->mv_l0[0][0] (offset 36)

                MVKH   .S1   0x02020202, A8
||              STB    .D1T1 A6, *+A4[7]                    ; sub_mb_type[0] = 0 (offset 7)

                STNDW  .D1T1 A7:A6, *A5                     ; offsets 8..15 = 0
||              MV     .L1   A8, A9                         ; A9:A8 = 0x02020202_02020202

                STNDW  .D1T1 A9:A8, *A3                     ; intra4x4_mode[0..7] = 2 (19..26)
                STNDW  .D1T1 A9:A8, *+A3[1]                 ; intra4x4_mode[8..15] = 2 (27..34)
                STNDW  .D2T1 A7:A6, *+B5[0]                 ; mv_l0 36..43
                STNDW  .D2T1 A7:A6, *+B5[1]                 ; mv_l0 44..51
                STNDW  .D2T1 A7:A6, *+B5[2]                 ; mv_l0 52..59
                STNDW  .D2T1 A7:A6, *+B5[3]                 ; mv_l0 60..67
                STNDW  .D2T1 A7:A6, *+B5[4]                 ; mv_l0 68..75
                STNDW  .D2T1 A7:A6, *+B5[5]                 ; mv_l0 76..83
                STNDW  .D2T1 A7:A6, *+B5[6]                 ; mv_l0 84..91
                STNDW  .D2T1 A7:A6, *+B5[7]                 ; mv_l0 92..99
                STNDW  .D2T2 B7:B6, *+B5[8]                 ; ref_l0 100..107 = -1
                STNDW  .D2T2 B7:B6, *+B5[9]                 ; ref_l0 108..115 = -1
                STNDW  .D2T2 B7:B6, *+B5[10]                ; dpb_slot 116..123 = -1
                STNDW  .D2T2 B7:B6, *+B5[11]                ; dpb_slot 124..131 = -1
                STNDW  .D2T1 A7:A6, *+B5[12]                ; mvd_abs 132..139 = 0
                STNDW  .D2T1 A7:A6, *+B5[13]                ; mvd_abs 140..147 = 0
||              B      .S2   B3                             ; return (takes effect after 5 more cycles)
                STNDW  .D2T1 A7:A6, *+B5[14]                ; mvd_abs 148..155 = 0
                STNDW  .D2T1 A7:A6, *+B5[15]                ; mvd_abs 156..163 = 0
                STNDW  .D2T1 A7:A6, *+B5[16]                ; cbf_y..flags 164..171 = 0
                NOP    2

; =======================================================================================
;   3. int c64avc_dec_part_mv_c64x(
;          c64avc_cabac_t *c,          [A4]
;          c64avc_mb_t *mb,            [B4]
;          mvp_grid_t *g,              [A6]
;          const c64avc_mb_nb_t *na,   [B6]
;          const c64avc_mb_nb_t *nb,   [A8]
;          uint32_t rwhr,              [B8: r0 | (w4<<8) | (h4<<16) | (ref<<24)]
;          uint32_t slot_mbt,          [A10: slot | (mb_type<<8)]
;          const void *const *aux)     [B10: {cab_row, cab_tr, ...}]
; =======================================================================================
        .sect   ".c64avc_hot:_c64avc_dec_part_mv_c64x"
        .global _c64avc_dec_part_mv_c64x
_c64avc_dec_part_mv_c64x:
; ---- Prologue: 25 cycles, no cross-path stall. Frame: A11:A10, A13:A12, A15:A14, B11:B10, B13:B12
;      saved in 48 bytes, never touching old_SP + 4. The frame is allocated (ADDK -48, B15) in cycle 1,
;      before any save below the old SP. ----
          MV      .L1X   B15,A31                    ; c1: old SP -> A31
||        ADDK    .S2    -48,B15                    ; c1: SP -= 48 (8-byte aligned)
||        MV      .L2    B4,B27                     ; c1: B27 = mb
||        MV      .S1    A6,A23                     ; c1: g temp
||        MV      .D1    A8,A0                      ; c1: A0 = nb (pred nb != 0)
||        MV      .D2    B6,B2                      ; c1: B2 = na (pred na != 0)

          MV      .D1    A4,A7                      ; c2: A7 = c temp
||        EXTU    .S2    B8,24,24,B9                ; c2: B9 = r0 (0..15)
||        MVK     .S1    0,A25                      ; c2: b = 0 default
||        MV      .L2    B27,B22                    ; c2: mb temp for +132
||        MV      .D2    B6,B24                     ; c2: na temp for +24
||        MV      .L1    A8,A6                      ; c2: nb temp for +24

          AND     .L2    3,B9,B0                    ; c3: B0 = x (also pred x > 0)
||        SHRU    .S2    B9,2,B1                    ; c3: B1 = y (also pred y > 0)
||        STDW    .D1T1  A11:A10,*-A31[3]           ; c3: [SP+24] = A11:A10 (old_SP - 24)            [T1]
||        MV      .L1    A7,A11                     ; c3: A11 = c (will add 40)
||        ADDK    .S1    24,A6                      ; c3: A6 = &nb->mvd_abs[0] (valid if A0)
||        ADD     .D2    B9,-1,B7                   ; c3: r0 - 1

          STDW    .D1T1  A13:A12,*-A31[2]           ; c4: [SP+32] = A13:A12 (old_SP - 16)
||        MV      .L2    B8,B26                     ; c4: B26 = rwhr
||        ADDK    .S1    40,A11                     ; c4: A11 = ctx = c + 40
||        ADDK    .S2    132,B22                    ; c4: B22 = &mb->mvd_abs[0][0]
||        ADD     .D2    B9,-4,B8                   ; c4: r0 - 4
|| [B1]   MVK     .L1    0,A0                       ; c4: need_nb = (!y && nb)

          MV      .S1    A7,A12                     ; c5: A12 = c
|| [B0]   LDHU    .D2T2  *+B22[B7],B23              ; c5: a = mb->mvd_abs[r0-1] if x > 0 (lands +5)  [T2]
||        ADDK    .S2    24,B24                     ; c5: B24 = &na->mvd_abs[0] (valid if B2)
||        MV      .L1X   B0,A2                      ; c5: x on A-side
||        MV      .L2    B1,B19                     ; c5: y on B-side
||        MV      .D1    A11,A20                    ; c5: ctx

          MV      .D2    B10,B25                    ; c6: aux temp
|| [!B0]  MVK     .S2    0,B23                      ; c6: a = 0 default
||        MV      .L1    A2,A3                      ; c6: x on A-side
|| [A2]   MVK     .L2    0,B2                       ; c6: need_na = (!x && na)
|| [A0]   LDBU    .D1T1  *+A6[16],A2                ; c6: nb->flags (nb+40 = A6+16, lands +5)        [T1]
||        MVK     .S1    32,A5                      ; c6: 32 on A-side

          MV      .L1    A10,A22                    ; c7: slot_mbt temp
|| [B2]   LDBU    .D2T2  *+B24[16],B7               ; c7: na->flags (na+40 = B24+16, lands +5)       [T2]
||        MVK     .S2    32,B9                      ; c7: 32 on B-side
|| [A0]   LDHU    .D1T1  *+A6[A3],A6                ; c7: nb->mvd_abs[x] (lands +5)                  [T1]
||        ADDK    .S1    40,A20                     ; c7: ctx + 40

          MVK     .S2    24,B17                     ; c8: c24
||        LDW     .D1T2  *+A12[0],B5                ; c8: rng (lands +5)                             [T2]
|| [B1]   LDHU    .D2T1  *+B22[B8],A25              ; c8: b = mb->mvd_abs[r0-4] if y > 0 (lands +5)  [T1]
||        MVK     .S1    255,A18                    ; c8: c255

          MVK     .S2    256,B20                    ; c9: c256
||        LDW     .D1T1  *+A12[3],A9                ; c9: ptr (lands +5)                             [T1]
|| [B2]   LDHU    .D2T2  *+B24[B19],B24             ; c9: na->mvd_abs[y] (lands +5)                  [T2]

          STDW    .D1T1  A15:A14,*-A31[1]           ; c10: [SP+40] = A15:A14 (old_SP - 8)
||        LDW     .D2T2  *+B25[0],B18               ; c10: rowt = aux[0] (lands +5)                   [T2]
||        MV      .L1    A23,A14                    ; c10: A14 = g
||        MV      .S1    A22,A15                    ; c10: A15 = slot_mbt

          LDW     .D2T1  *+B25[1],A24               ; c11: trt = aux[1] (lands +5)                    [T1]
||        LDBU    .D1T2  *-A11[2],B25               ; c11: pad[0] (lands +5)                          [T2]
|| [A0]   AND     .L1    3,A2,A2                    ; c11: nb->flags & 3

          LDW     .D1T2  *+A12[1],B21               ; c12: low (lands +5)
|| [B2]   AND     .L2    3,B7,B7                    ; c12: na->flags & 3
|| [A0]   CMPEQ   .L1    0,A2,A0                    ; c12: use_nb = need_nb && !(flags & 3)

          LDW     .D1T2  *+A12[2],B4                ; c13: bits (lands +5)
|| [B2]   CMPEQ   .L2    0,B7,B2                    ; c13: use_na = need_na && !(flags & 3)
|| [A0]   MV      .L1    A6,A25                     ; c13: b = nb->mvd_abs[x] (A6 landed!)

          STDW    .D2T2  B11:B10,*+B15[1]           ; c14: [SP+8]  = B11:B10
|| [B2]   MV      .L2    B24,B23                    ; c14: a = na->mvd_abs[y] (B24 landed!)

          STDW    .D2T2  B13:B12,*+B15[2]           ; c15: [SP+16] = B13:B12
||        MVK     .S2    0,B13                      ; c15: comp = 0 (X)
||        ADD     .L2X   B23,A25,B23                ; c15: amvd2 = a + b (lo byte = X, hi byte = Y)

          MV      .L1X   B18,A29                    ; c16: rowt copy (B18 landed!)
||        EXTU    .S2    B23,24,24,B7               ; c16: amvd_x

          MV      .S2X   A24,B16                    ; c17: trt copy (A24 landed!)
||        MV      .L1X   B23,A4                     ; c17: amvd2 -> A4
||        CMPLT   .L2    2,B7,B0                    ; c17: amvd_x >= 3

          ADD     .L1X   A9,B25,A9                  ; c18: bp = ptr + pad[0]
||        SHRU    .S1    A4,8,A4                    ; c18: amvd_y
||        CMPGT   .L2    B7,B9,B1                   ; c18: amvd_x > 32

          CMPLT   .L1    2,A4,A0                    ; c19: amvd_y >= 3
||        ADD     .L2    B0,B1,B0                   ; c19: inc_x (0..2)

          CMPGT   .L1    A4,A5,A1                   ; c20: amvd_y > 32

          ADD     .L1    A0,A1,A0                   ; c21: inc_y (0..2)
||        ADD     .S1X   A20,B0,A3                  ; c21: cp0_x = ctx + 40 + inc_x
||        ADD     .D1    3,A20,A20                  ; c21: ctx3_x = ctx + 43

          ADD     .L1    A11,A0,A4                  ; c22: ctx + inc_y

          ADDK    .S1    47,A4                      ; c23: cp0_y = ctx + 47 + inc_y

          NOP                                   ; c24

          MV      .L2X   A4,B12                     ; c25: save cp0_y in B12

; =======================================================================================
;   MV_COMP: decode one MVD component (A3 = cp0, A20 = ctx + base + 3, B13 = comp 0/1)
; =======================================================================================
MV_COMP:
                LDBU   .D1T1 *A3, A4                        ; c1: st0 = *cp0 (lands c6)
||              SHRU   .S2   B5, 3, B9                      ; c1: q0 = rng >> 3
||              MVK    .L2   0, B19                         ; c1: v = 0

                LDBU   .D1T2 *A20, B7                       ; c2: st3 = *ctx3 (lands c7)
||              AND    .S2   B9, B17, B9                    ; c2: q = q0 & 24

                LDNW   .D1T1 *A9, A8                        ; c3: fw (alone! lands c8)
                NOP    2                                    ; c4..c5

                LDW    .D1T2 *+A29[A4], B31                 ; c6: row0 (lands c11)                       [T2]

                LDHU   .D1T1 *+A24[A4], A16                 ; c7: tr0 (lands c12)                        [T1]
||              LDW    .D2T2 *+B18[B7], B23                 ; c7: row3 (lands c12)                       [T2]

                LDHU   .D2T1 *+B16[B7], A17                 ; c8: tr3 (lands c13)                        [T1]
||              SWAP4  .L1   A8, A8                         ; c8: swap fw

                NOP    2                                    ; c9..c10

; Bin 0 decision:
                SHRU   .S2   B31, B9, B6                    ; c11: row0 >> q (B31 landed c11!)

                AND    .L2X  B6, A18, B6                    ; c12: rl0
||              AND    .L1   1, A16, A19                    ; c12: valMPS0 (A16 landed c12!)
||              EXTU   .S1   A16, 24, 24, A4                ; c12: sm0

                SUB    .D2   B5, B6, B7                     ; c13: rm0 = rng - rl0
||              LMBD   .L2   1, B6, B24                     ; c13: lmbd0
||              SHRU   .S1   A16, 8, A5                     ; c13: sl0

                SHL    .S2   B7, B4, B8                     ; c14: sc0 = rm0 << bits
||              CMPLTU .L2   B7, B20, B9                    ; c14: shm0 = rm0 < 256
||              SUB    .D2   B24, 23, B24                   ; c14: shl0 (ucst5 on .D)

                CMPLTU .L2   B21, B8, B0                    ; c15: mps0 = low < sc0
||              SHL    .S2   B7, B9, B7                     ; c15: rng_m0 = rm0 << shm0

          [!B0] SHL    .S2   B6, B24, B5                    ; c16: rng = rl0 << shl0
||        [ B0] MV     .D2   B7, B5                         ; c16: rng = rng_m0
||              CMPEQ  .L2X  B0, A19, B1                    ; c16: bin0 = (mps0 == valMPS0)
||        [ B0] MV     .S1   A4, A6                         ; c16: new_st = sm0
||        [!B0] MV     .L1   A5, A6                         ; c16: new_st = sl0

          [!B1] B      .S1   MV_COMP_DONE                   ; c17: bin0 == 0 -> mvd=0! (takes effect after c22)
||        [!B0] SUB    .L2   B21, B8, B21                   ; c17: low -= sc0
||        [ B0] SUB    .D2   B4, B9, B4                     ; c17: bits -= shm0
||              STB    .D1T1 A6, *A3                        ; c17: *cp0 = new_st
||        [ B1] MVK    .S2   1, B19                         ; c17: v = 1
||        [ B1] ADD    .L1   1, A20, A3                     ; c17: next_cp = ctx + base + 4

          [!B0] SUB    .D2   B4, B24, B4                    ; c18: bits -= shl0
||        [ B1] SHRU   .S2   B5, 3, B9                      ; c18: (bin 1) q0 = rng >> 3
||        [ B1] LDBU   .D1T2 *A3, B22                       ; c18: st4 = *(ctx+4) (lands c23!)

                CMPGT  .L2   8, B4, B0                      ; c19: rf0 = bits < 8
||        [ B1] AND    .S2   B9, B17, B9                    ; c19: (bin 1) q = q0 & 24

          [ B0] ADDK   .S2   16, B4                         ; c20: bits += 16
||        [ B0] PACK2  .L2X  B21, A8, B21                   ; c20: low refill
||        [ B0] ADD    .L1   2, A9, A9                      ; c20: bp += 2

          [ B1] LDNW   .D1T1 *A9, A8                        ; c21: (bin 1) fw (alone! lands c26 = k0)
||        [ B1] SHRU   .S2   B23, B9, B6                    ; c21: (bin 1) row3 >> q
||        [ B1] AND    .L1   1, A17, A19                    ; c21: (bin 1) valMPS3

          [ B1] AND    .L2X  B6, A18, B6                    ; c22: (bin 1) rl3 (MV_COMP_DONE exits after c22!)
||        [ B1] EXTU   .S1   A17, 24, 24, A4                ; c22: sm3
||        [ B1] MV     .L1   A20, A6                        ; c22: cp = ctx + base + 3

; ---- Finish bin 1 head & preload ctx+4 (B22 = st4 landed c23!) ----
                SUB    .S2   B5, B6, B7                     ; c23: rm3
||              LMBD   .L2   1, B6, B24                     ; c23: lmbd3
||              SHRU   .S1   A17, 8, A5                     ; c23: sl3
||              LDW    .D2T2 *+B18[B22], B23                ; c23: row4 (lands k2!)                      [T2]

                SHL    .S2   B7, B4, B8                     ; c24: sc3
||              CMPLTU .L2   B7, B20, B9                    ; c24: shm3
||              LDHU   .D2T1 *+B16[B22], A17                ; c24: tr4 (lands k3!)                       [T1]

                CMPLTU .L2   B21, B8, B0                    ; c25: mps3
||              SHL    .S2   B7, B9, B7                     ; c25: rng_m3
||              SUB    .D2   B24, 23, B24                   ; c25: shl3
||              MVK    .S1   1, A0                          ; c25: v < 3 = 1 (v = 1)

; =======================================================================================
;   MV_PFX_A: MVD prefix bins 1..3 (v = 1, 2, 3 -> ctx+3, +4, +5), 9 cycles/bin!
;   Exits with B1==0 (bin==0 -> MV_SIGN) or B1==1 & v==4 (-> MV_PFX_B on ctx+6).
; =======================================================================================
MV_PFX_A:
          [!B0] SHL    .S2   B6, B24, B5                    ; k0: m's rng = rl << shl
||        [ B0] MV     .D2   B7, B5                         ; k0: m's rng = rng_m
||              CMPEQ  .L2X  B0, A19, B1                    ; k0: bin = (mps == valMPS)
||        [ B0] MV     .S1   A4, A2                         ; k0: new_st = sm
||        [!B0] MV     .L1   A5, A2                         ; k0: new_st = sl

          [!B0] SUB    .L2   B21, B8, B21                   ; k1: m's low -= sc
||        [ B0] SUB    .D2   B4, B9, B4                     ; k1: m's bits -= shm
||              STB    .D1T1 A2, *A6                        ; k1: *cp = new_st
||              SHRU   .S2   B5, 3, B9                      ; k1: (m+1) q0 = rng >> 3
||        [ B1] MV     .L1   A3, A6                         ; k1: next cp = old cp+1
||        [ B1] ADD    .S1   1, A3, A3                      ; k1: next cp+1 = old cp+2 (reads old A3)

          [!B0] SUB    .D2   B4, B24, B4                    ; k2: m's bits -= shl
||              AND    .S2   B9, B17, B9                    ; k2: (m+1) q = q0 & 24
||              AND    .L1X  A0, B1, A0                     ; k2: cont_a = bin && (v_old < 3)
||              LDBU   .D1T2 *A3, B22                       ; k2: *(cp+2) state (lands k7!)
||        [ B1] ADD    .L2   1, B19, B19                    ; k2: v++ (1->2->3->4)

          [ A0] B      .S1   MV_PFX_A                       ; k3: loop! takes effect after k8
||              CMPGT  .L2   8, B4, B0                      ; k3: m's rf = bits < 8
||              SHRU   .S2   B23, B9, B6                    ; k3: (m+1) row >> q (B23 landed k2/k3!)
||              SWAP4  .L1   A8, A8                         ; k3: swap m's fw (landed k0/k1!)

                AND    .L2X  B6, A18, B6                    ; k4: (m+1) rl
||        [ B0] ADDK   .S2   16, B4                         ; k4: m's bits += 16
||        [ B0] ADD    .D1   2, A9, A9                      ; k4: m's bp += 2
||              AND    .L1   1, A17, A19                    ; k4: (m+1) valMPS (A17 landed k3/k4!)
||              EXTU   .S1   A17, 24, 24, A4                ; k4: (m+1) sm

                SUB    .D2   B5, B6, B7                     ; k5: (m+1) rm = rng - rl
||              LMBD   .L2   1, B6, B24                     ; k5: (m+1) lmbd
||        [ B0] PACK2  .S2X  B21, A8, B21                   ; k5: m's low refill
||              LDNW   .D1T1 *A9, A8                        ; k5: (m+1) fw (alone! lands k10 = next k1)
||              SHRU   .S1   A17, 8, A5                     ; k5: (m+1) sl
||              CMPGT  .L1X  4, B19, A1                     ; k5: v < 4? (1 for v=2,3; 0 on exit v=4!)

                SHL    .S2   B7, B4, B8                     ; k6: (m+1) sc
||              CMPLTU .L2   B7, B20, B9                    ; k6: (m+1) shm
||              SUB    .D2   B24, 23, B24                   ; k6: (m+1) shl
||              CMPGT  .L1X  3, B19, A0                     ; k6: (m+1) v < 3? (v=2 -> 1; v=3 -> 0)

                CMPLTU .L2   B21, B8, B0                    ; k7: (m+1) mps
||              SHL    .S2   B7, B9, B7                     ; k7: (m+1) rng_m
||        [ A1] LDW    .D2T2 *+B18[B22], B23                ; k7: *(cp+2) row (skipped when v==4!)

          [ A1] LDHU   .D2T1 *+B16[B22], A17                ; k8: *(cp+2) tr  (skipped when v==4!)

; ---- MV_PFX_A exit: B1 == 0 -> MV_SIGN; B1 == 1 -> v == 4, enter MV_PFX_B on ctx+6 (A6) ----
          [!B1] B      .S1   MV_SIGN                        ; c1: bin == 0 -> sign (takes effect after c6)
||              MV     .L1   A6, A17                        ; c1: save cp (ctx+6) in A17
||              MV     .L2X  A5, B22                        ; c1: gl0 -> B22
||              MV     .D2   B6, B23                        ; c1: rl0 -> B23
||              MV     .S2   B8, B6                         ; c1: sc0 -> B6

                LDW    .D1T1 *+A29[A4], A6                  ; c2: grm0 (lands c7)                        [T1]
||              MV     .L2   B9, B8                         ; c2: shm0 -> B8
||              MV     .S2   B7, B9                         ; c2: rng_m0 -> B9
||              MV     .L1   A4, A3                         ; c2: prev_gm = gm0
||              MV     .S1   A5, A30                        ; c2: prev_gl = gl0

                LDHU   .D1T2 *+A24[A4], B25                 ; c3: gtm0 (lands c8 = k0!)                  [T2]
||              LDHU   .D2T1 *+B16[B22], A20                ; c3: gtl0 (lands c8 = k0!)                  [T1]
||              MVK    .S1   1, A2                          ; c3: v_old < 8 = 1 (v = 4)

                LDW    .D2T1 *+B18[B22], A7                 ; c4: grl0 (lands c9 = k1!)                  [T1]

                NOP    2                                    ; c5..c6: MV_SIGN branch takes effect after c6
                NOP    1                                    ; c7: gtm0/gtl0 land at c8 = MV_PFX_B k0!

; =======================================================================================
;   MV_PFX_B: MVD prefix bins 4..8 on fixed context ctx+6 (A17), 8 cycles/bin!
;   Identical proven schedule to R_0aa4 in c64avc_cabac_res.asm (limit v < 9).
; =======================================================================================
MV_PFX_B:
          [!B0] SHL    .S2   B23, B24, B5                   ; k0: rng = rl << shl
||        [ B0] MV     .D2   B9, B5                         ; k0: rng = rng_m
||              CMPEQ  .L2X  B0, A19, B1                    ; k0: bin = (mps == valMPS)
||        [ B0] MV     .S1X  B25, A16                       ; k0: tr = gtm
||        [!B0] MV     .D1   A20, A16                       ; k0: tr = gtl
||        [!B0] MV     .L1   A30, A3                        ; k0: gs = prev_gl

                SHRU   .S2   B5, 3, B9                      ; k1: (m+1) q0 = rng >> 3
||        [ B0] SUB    .D2   B4, B8, B4                     ; k1: m's bits -= shm
||              AND    .L2X  B1, A2, B2                     ; k1: continue = bin && (v_old < 8)
||              AND    .L1   A16, A18, A4                   ; k1: (m+1) gm
||              SHRU   .S1   A16, 8, A5                     ; k1: (m+1) gl
||        [ B0] MV     .D1   A6, A1                         ; k1: (m+1) row = grm

          [ B2] B      .S1   MV_PFX_B                       ; k2: loop! takes effect after k7
||              AND    .S2   B9, B17, B9                    ; k2: (m+1) q = q0 & 24
||        [!B0] SUB    .D2   B4, B24, B4                    ; k2: m's bits -= shl
||              MV     .L2X  A5, B7                         ; k2: (m+1) gl -> B7
||              LDW    .D1T1 *+A29[A4], A6                  ; k2: (m+1) grm (lands k7)
||        [!B0] MV     .L1   A7, A1                         ; k2: (m+1) row = grl

                SHRU   .S2X  A1, B9, B23                    ; k3: (m+1) row >> q
||        [!B0] SUB    .L2   B21, B6, B21                   ; k3: m's low -= sc
||              CMPGT  .L1X  8, B4, A0                      ; k3: m's rf = bits < 8
||        [ B2] MV     .S1   A4, A3                         ; k3: save (m+1) gm iff continuing
||              LDHU   .D1T2 *+A24[A4], B25                 ; k3: (m+1) gtm (lands k0)
||              LDHU   .D2T1 *+B16[B7], A20                 ; k3: (m+1) gtl (lands k0)

                AND    .L2X  B23, A18, B23                  ; k4: (m+1) rl
||        [ A0] ADDK   .S2   16, B4                         ; k4: m's bits += 16
||              LDW    .D2T1 *+B18[B7], A7                  ; k4: (m+1) grl (lands k1)
||        [ A0] ADD    .D1   2, A9, A9                      ; k4: m's bp += 2
||              SWAP4  .L1   A8, A8                         ; k4: swap m's fw
||              AND    .S1   1, A16, A19                    ; k4: (m+1) valMPS

                SUB    .D2   B5, B23, B7                    ; k5: (m+1) rm = rng - rl
||              LMBD   .L2   1, B23, B24                    ; k5: (m+1) lmbd
||        [ A0] PACK2  .S2X  B21, A8, B21                   ; k5: m's low refill
||              LDNW   .D1T1 *A9, A8                        ; k5: (m+1) fw (alone! lands k2)
||              CMPGT  .L1X  7, B19, A2                     ; k5: (m+1) v_old < 7 (stops at v_new==9!)
||              MV     .S1   A5, A30                        ; k5: save (m+1) gl

                SHL    .S2   B7, B4, B6                     ; k6: (m+1) sc = rm << bits
||              CMPLTU .L2   B7, B20, B8                    ; k6: (m+1) shm = rm < 256
||              SUB    .D2   B24, 23, B24                   ; k6: (m+1) shl = lmbd - 23

                CMPLTU .L2   B21, B6, B0                    ; k7: (m+1) mps = low < sc
||              SHL    .S2   B7, B8, B9                     ; k7: (m+1) rng_m = rm << shm
||        [ B1] ADD    .D2   1, B19, B19                    ; k7: m's v += bin

; ---- MV_PFX_B exit: store updated ctx+6 state; v < 9 -> MV_SIGN, else UEG3 suffix ----
                CMPGT  .L2   9, B19, B0                     ; v < 9?
||              STB    .D1T1 A3, *A17                       ; store updated gs to *(ctx+6)

          [ B0] B      .S2   MV_SIGN                        ; v < 9 -> sign! (takes effect after +5)
||        [!B0] MVK    .L2   3, B7                          ; UEG3: k = 3
||        [!B0] MVK    .S1   24, A4                         ; UEG3: max k = 24
                NOP    5

; =======================================================================================
;   MV_UEG3: UEG3 bypass suffix (v == 9, k = 3):
;     while (bypass() == 1) { v += 1 << k; if (++k > 24) return -3; }
;     while (k--) { v += bypass() << k; }
; =======================================================================================
MV_UEG3_UNARY:
                SUB    .L2   B4, 1, B4                      ; bits--
||              LDNW   .D1T1 *A9, A8                        ; fw (lands +5)
||              MVK    .S2   1, B8
                SHL    .S2   B5, B4, B6                     ; bs = rng << bits
||              CMPGT  .L2   8, B4, B1                      ; rf
                CMPLTU .L2   B21, B6, B0                    ; nb (bin = !nb)
||              SHL    .S2   B8, B7, B8                     ; 1 << k
                XOR    .L2   1, B0, B0                      ; bin
||        [!B0] SUB    .S2   B21, B6, B21                   ; [bin] low -= bs (reads old B0 = nb!)
                NOP    1                                    ; A8 lands next cycle
                SWAP4  .L1   A8, A8
||        [ B0] ADD    .L2   B19, B8, B19                   ; [bin] v += 1 << k
||        [ B0] ADD    .S2   1, B7, B7                      ; [bin] k++
          [ B1] PACK2  .L2X  B21, A8, B21                   ; low refill
||        [ B1] ADDK   .S2   16, B4                         ; bits += 16
||        [ B1] ADD    .L1   2, A9, A9                      ; bp += 2
||        [!B0] B      .S1   MV_UEG3_BITS                   ; !bin -> fixed bits (takes effect after +5)
                CMPLT  .L1X  A4, B7, A0                     ; k > 24? (24 < k)
                NOP    4                                    ; MV_UEG3_BITS takes effect here if !B0

          [ A0] B      .S1   MV_ERR_SAVE                    ; k > 24 -> C64AVC_ERR_BITSTREAM (-3)
          [!A0] B      .S2   MV_UEG3_UNARY
                NOP    5

MV_UEG3_BITS:
                SUB    .L2   B7, 1, B7                      ; k--
                CMPGT  .L2   0, B7, B2                      ; done? (0 > k <=> k < 0)
          [ B2] B      .S1   MV_SIGN
                NOP    5

                SUB    .L2   B4, 1, B4                      ; bits--
||              LDNW   .D1T1 *A9, A8                        ; fw (lands +5)
                SHL    .S2   B5, B4, B6                     ; bs = rng << bits
||              CMPGT  .L2   8, B4, B1                      ; rf
                CMPLTU .L2   B21, B6, B0                    ; nb
                XOR    .L2   1, B0, B8                      ; bin = !nb
||        [!B0] SUB    .S2   B21, B6, B21                   ; low -= bs
                SHL    .S2   B8, B7, B8                     ; bin << k
                SWAP4  .L1   A8, A8                         ; A8 landed!
||              ADD    .L2   B19, B8, B19                   ; v += bin << k
          [ B1] PACK2  .L2X  B21, A8, B21
||        [ B1] ADDK   .S2   16, B4
||        [ B1] ADD    .L1   2, A9, A9
||              B      .S1   MV_UEG3_BITS
                NOP    5

; =======================================================================================
;   MV_SIGN: sign bypass for nonzero MVD (v in B19); falls through into MV_COMP_DONE
; =======================================================================================
MV_SIGN:
                SUB    .L2   B4, 1, B4                      ; c1: bits--
||              LDNW   .D1T1 *A9, A8                        ; c1: fw (lands c6)
                SHL    .S2   B5, B4, B6                     ; c2: bs = rng << bits
||              CMPGT  .L2   8, B4, B1                      ; c2: rf = bits < 8
                CMPLTU .L2   B21, B6, B0                    ; c3: nb (sign = !nb)
          [!B0] SUB    .L2   B21, B6, B21                   ; c4: low -= bs
||        [!B0] NEG    .S2   B19, B19                       ; c4: v = -v
                NOP    1                                    ; c5: wait for A8
                SWAP4  .L1   A8, A8                         ; c6: swap fw
||        [ B1] ADDK   .S2   16, B4                         ; c6: bits += 16
||        [ B1] ADD    .S1   2, A9, A9                      ; c6: bp += 2
          [ B1] PACK2  .L2X  B21, A8, B21                   ; c7: low refill

; =======================================================================================
;   MV_COMP_DONE: if comp == 0 save mvdx & loop to comp 1; else save mvdy & go to pred/fill
; =======================================================================================
MV_COMP_DONE:
                MV     .L2   B13, B0                        ; B0 = comp (0 or 1)
          [!B0] B      .S1   MV_COMP                        ; comp == 0 -> decode Y!
||        [!B0] MV     .L1X  B19, A13                       ; mvdx = v
||        [ B0] MV     .S2   B19, B10                       ; mvdy = v (in B10!)
||        [!B0] MV     .L2   B12, B22                       ; cp0_y
||        [!B0] MV     .D1   A11, A20                       ; ctx

          [!B0] MV     .L1X  B22, A3                        ; A3 = cp0_y
||        [!B0] ADDK   .S1   50, A20                        ; A20 = ctx + 50 (CTX_MVD_Y + 3)
||        [!B0] MVK    .L2   1, B13                         ; comp = 1
||        [ B0] LDW    .D1T1 *+A12[4], A7                   ; CAB_SAVE: end = c->end (lands +5!)

                NOP    4                                    ; MV_COMP branch takes effect here if comp==0

; =======================================================================================
;   Phase 3: CAB_SAVE + mvp_partition + ADD2 + fused fill_ref / mvp_fill / fill_mv
;   Live: A12=c, A11=ctx, A14=g, A15=slot_mbt, A13=mvdx, B10=mvdy, B26=rwhr, B27=mb,
;         B5=rng, B21=low, B4=bits, A9=bp, A7=c->end (already landed!), A18=255
; =======================================================================================
; ---- c1..c42: CAB_SAVE + mvp_partition + ADD2 + fill setup, no cross-path stall ----
          SUB     .S1    A9,A7,A5                   ; c1: rel = bp - end
||        EXTU    .S2    B26,24,24,B6               ; c1: r0
||        MVK     .D1    0,A4                       ; c1: pad0 = 0
||        MV      .L1    A14,A16                    ; c1: g temp for +160

          CMPLT   .L1    0,A5,A0                    ; c2: rel > 0?
||        AND     .L2    3,B6,B16                   ; c2: bx = r0 & 3
||        SHRU    .S2    B6,2,B17                   ; c2: by = r0 >> 2
||        ADDK    .S1    160,A16                    ; c2: A16 = &g->ref[0]
||        MV      .D1    A14,A17                    ; c2: A17 = &g->mv[0]

          STW     .D1T2  B5,*+A12[0]                ; c3: c->range
|| [A0]   MV      .L1    A5,A4                      ; c3: pad0 = rel
||        ADD     .L2    1,B16,B18                  ; c3: bx + 1
||        SHL     .S2    B17,3,B19                  ; c3: by * 8
||        ADD     .D2    B17,1,B20                  ; c3: by + 1
||        EXTU    .S1    A15,24,24,A8               ; c3: slot (byte)

          STW     .D1T2  B21,*+A12[1]               ; c4: c->low
||        EXTU    .S2    B26,16,24,B7               ; c4: w4
||        CMPGT   .L1    A4,A18,A0                  ; c4: pad0 > 255? (A18 = 255)
||        ADD     .L2    B19,B18,B23                ; c4: ib = by*8 + bx + 1
||        MV      .D2X   A16,B12                    ; c4: B12 = &g->ref[0]
||        PACK2   .S1    A8,A8,A8                   ; c4: slot | (slot << 16)

          STW     .D1T2  B4,*+A12[2]                ; c5: c->bits_left
|| [A0]   MV      .L1    A18,A4                     ; c5: pad0 = 255
||        SHL     .S2    B20,3,B20                  ; c5: (by+1)*8
||        ADD     .D2    B19,B16,B22                ; c5: id = by*8 + bx
||        ADD     .L2    B23,B7,B25                 ; c5: ic = ib + w4

          CMPGT   .L2X   0,A5,B0                    ; c6: rel < 0?
||        STB     .D1T1  A4,*-A11[2]                ; c6: c->pad[0]
||        MV      .L1X   B16,A4                     ; c6: bx on A-side
||        ADD     .S2    B20,B16,B24                ; c6: ia = (by+1)*8 + bx
||        LDB     .D2T2  *+B12[B25],B31             ; c6: rc_init = g->ref[ic] (lands c6)        [T2]

   [B0]   MV      .L1    A9,A7                      ; c7: ptr = bp (if rel < 0, else end)
||        SHRU    .S2    B26,24,B9                  ; c7: ref (unsigned 0..15)
||        LDB     .D2T2  *+B12[B24],B16             ; c7: ra = g->ref[ia] (lands c7)             [T2]
||        MV      .S1X   B23,A6                     ; c7: ib on A-side

          EXTU    .S2    B26,8,24,B8                ; c8: h4
||        STW     .D1T1  A7,*+A12[3]                ; c8: c->ptr
||        MV      .L1X   B24,A5                     ; c8: ia on A-side
||        LDB     .D2T2  *+B12[B23],B17             ; c8: rb = g->ref[ib] (lands c8)             [T2]

          LDW     .D1T1  *+A17[A5],A21              ; c9: ma = g->mv[ia] (lands c8)              [T1]
||        LDB     .D2T2  *+B12[B22],B18             ; c9: rd = g->ref[id] (lands c9)             [T2]
||        MV      .L1X   B25,A7                     ; c9: ic on A-side

          ADD     .L1X   1,B20,A20                  ; c10: (by+1)*8 + 1
||        LDW     .D1T1  *+A17[A6],A22              ; c10: mb = g->mv[ib] (lands c9)              [T1]
||        MVK     .S1    33,A6                      ; c10: MVD_ABS_CLAMP = 33

          ADD     .L1    A20,A4,A20                 ; c11: A20 = c0 = (by+1)*8 + bx + 1
||        SHRU    .S1    A15,8,A4                   ; c11: mb_type (0..9)
||        CMPEQ   .L2    -2,B31,B0                  ; c11: rc_init == MVP_NA (-2)? (B31 landed!)

   [B0]   MV      .L1X   B22,A7                     ; c12: if rc_init == -2: ic = id
||        CMPEQ   .L2    B16,B9,B1                  ; c12: ra == ref (B16 landed!)

          LDW     .D1T1  *+A17[A7],A23              ; c13: mc = g->mv[ic] (lands c13!)            [T1]
||        CMPEQ   .L2    B17,B9,B2                  ; c13: rb == ref (B17 landed!)
||        MV      .S2    B1,B24                     ; c13: save (ra == ref)
||        CMPEQ   .L1X   8,B6,A2                    ; c13: r0 == 8
||        SHL     .S1    A8,8,A7                    ; c13: (slot << 8) | (slot << 24)

   [B0]   MV      .L2    B18,B31                    ; c14: rc = rd (B18 landed!)
||        ADD     .S2    B1,B2,B20                  ; c14: (ra==ref) + (rb==ref)
||        CMPEQ   .L1    6,A4,A0                    ; c14: is_16x8 = (mb_type == 6)
||        MV      .D2    B2,B25                     ; c14: save old (rb == ref)
||        OR      .S1    A8,A7,A8                   ; c14: A8 = sw = slot * 0x01010101
||        ADD     .D1    A16,A20,A7                 ; c14: &g->ref[c0]

          CMPEQ   .L2    B31,B9,B19                 ; c15: rc == ref
||        MAX2    .L1    A21,A22,A26                ; c15: hi = max2(ma, mb)
||        EXTU    .S2    B9,24,24,B9                ; c15: ref byte

          MIN2    .L1    A21,A22,A25                ; c16: lo = min2(ma, mb) (A21, A22 landed!)
||        ADD     .L2    B20,B19,B20                ; c16: n = (ra==ref)+(rb==ref)+(rc==ref)
||        PACK2   .S2    B9,B9,B9                   ; c16: ref  | (ref  << 16)

          CMPEQ   .L2    -2,B17,B18                 ; c17: rb == -2
||        CMPEQ   .L1    7,A4,A1                    ; c17: is_8x16 = (mb_type == 7)
||        MVK     .S2    33,B17                     ; c17: 33
||        MV      .S1X   B27,A4                     ; c17: mb

          CMPEQ   .L2    -2,B31,B22                 ; c18: rc == -2
||        MIN2    .L1    A26,A23,A26                ; c18: min2(hi, mc) (A23 landed!)
||        ADDK    .S1    100,A4                     ; c18: mb + 100

          CMPEQ   .L2    -2,B16,B23                 ; c19: ra == -2
||        AND     .S2    B18,B22,B18                ; c19: rb==-2 && rc==-2
||        MAX2    .L1    A25,A26,A25                ; c19: pmv = median(ma, mb, mc)
||        ADD     .S1X   A4,B6,A4                   ; c19: &mb->ref_l0[r0]

          CMPEQ   .L2    1,B20,B0                   ; c20: n == 1
||        XOR     .S2    1,B23,B23                  ; c20: ra != -2
||        ABS     .L1    A13,A5                     ; c20: amx = |mvdx|
||        MV      .D2    B27,B20                    ; c20: mb

   [B0]   MV      .L1    A23,A25                    ; c21: if n==1: pmv = mc
||        AND     .L2    B0,B2,B2                   ; c21: (n==1) && (rb==ref)
||        AND     .S2    B18,B23,B18                ; c21: only_a = (rb==-2 && rc==-2 && ra!=-2)
||        AND     .D2    B0,B1,B1                   ; c21: (n==1) && (ra==ref)

   [B2]   MV      .L1    A22,A25                    ; c22: if n==1 && rb==ref: pmv = mb
||        MV      .L2    B18,B0                     ; c22: B0 = only_a
||        AND     .S2X   A2,B24,B2                  ; c22: r0==8 && ra==ref (reads old A2!)

   [B1]   MV      .L1    A21,A25                    ; c23: if n==1 && ra==ref: pmv = ma
||        AND     .L2X   A0,B2,B2                   ; c23: is_16x8 && r0==8 && ra==ref             [2X]
||        SHL     .S2    B9,8,B18                   ; c23: (ref  << 8) | (ref  << 24)

   [B0]   MV      .L1    A21,A25                    ; c24: if only_a: pmv = ma
||        CMPEQ   .L2    0,B6,B0                    ; c24: r0 == 0
||        PACK2   .S2X   B10,A13,B16                ; c24: mvd_pack = (mvdy << 16) | (mvdx & 0xffff) [2X]
||        OR      .D2    B9,B18,B18                 ; c24: B18 = rw = ref * 0x01010101

          AND     .L2    B0,B25,B1                  ; c25: r0==0 && rb==ref
||        CMPEQ   .L1X   2,B6,A2                    ; c25: r0 == 2
||        ADDK    .S2    132,B20                    ; c25: mb + 132

          NOP                                   ; c26

          AND     .L1X   A0,B1,A0                   ; c27: is_16x8 && r0==0 && rb==ref             [1X]
||        AND     .L2    B0,B24,B1                  ; c27: r0==0 && ra==ref
||        AND     .S2X   A2,B19,B0                  ; c27: r0==2 && rc==ref                        [2X]
||        MV      .D2    B27,B19                    ; c27: mb

   [A0]   MV      .L1    A22,A25                    ; c28: 16x8 top -> mb
||        ADDK    .S2    36,B19                     ; c28: mb + 36

   [B2]   MV      .L1    A21,A25                    ; c29: 16x8 bot -> ma
||        AND     .S1X   A1,B1,A0                   ; c29: is_8x16 && r0==0 && ra==ref             [1X]
||        AND     .L2X   A1,B0,B2                   ; c29: is_8x16 && r0==2 && rc==ref             [2X]

   [A0]   MV      .L1    A21,A25                    ; c30: 8x16 left  -> ma
||        MV      .S1X   B8,A1                      ; c30: h4 loop counter (1, 2, or 4)

   [B2]   MV      .L1    A23,A25                    ; c31: 8x16 right -> mc

          ADD2    .L1X   A25,B16,A26                ; c32: A26 = mv_pack = pmv + mvd (both 16-bit halves!)
||        ABS     .L2    B10,B16                    ; c32: amy = |mvdy| (reads old B10, writes new B16)

          CMPGT   .L1    A5,A6,A0                   ; c33: amx > 33?
||        CMPGT   .L2    B16,B17,B0                 ; c33: amy > 33?
||        MV      .S1    A26,A27                    ; c33: A27:A26 = mv_pack:mv_pack (64-bit pair!)

          MV      .S2X   A26,B24                    ; c34: B24 = mv_pack
|| [A0]   MV      .L1    A6,A5                      ; c34: clamp amx
|| [B0]   MV      .L2    B17,B16                    ; c34: clamp amy
||        SHL     .S1    A20,2,A6                   ; c34: 4 * c0
||        ADD     .D2    B6,B6,B17                  ; c34: 2 * r0

          MV      .D2    B24,B25                    ; c35: B25:B24 = mv_pack:mv_pack
||        SHL     .S2    B16,8,B16                  ; c35: amy << 8
||        ADD     .S1    A14,A6,A6                  ; c35: &g->mv[c0]
||        CMPEQ   .L2    4,B7,B0                    ; c35: w4 == 4?
||        CMPEQ   .L1X   2,B7,A0                    ; c35: w4 == 2?

          OR      .L2X   B16,A5,B16                 ; c36: amx | (amy << 8)
||        ADD     .S2    B20,B17,B20                ; c36: &mb->mvd_abs[r0]
||        ADD     .D1    A4,16,A5                   ; c36: &mb->dpb_slot[r0] (ucst5 = 16)
|| [B0]   B       .S1    MV_FILL_W4                 ; c36: fires after +5 if w4 == 4

          PACK2   .L2    B16,B16,B22                ; c37: aw = 4 bytes {amx, amy, amx, amy}
|| [A0]   B       .S2    MV_FILL_W2                 ; c37: fires after +5 if w4 == 2

          MV      .L2    B22,B23                    ; c38: B23:B22 = aw:aw (64-bit pair!)
||        SHL     .S2    B6,2,B16                   ; c38: 4 * r0

          ADD     .L2    B19,B16,B19                ; c39: &mb->mv_l0[r0]

          NOP             3                         ; c40..c42: the fill branches take effect
                ; Fall through: w4 == 1 (1..2 rows)

; ---- w4 == 1 fill loop (h4 in A1), 7 cycles/row ----
MV_FILL_W1:
                STNW   .D2T1 A26, *B19++[4]                 ; c0: mb->mv_l0 (4 B, stride 16)
||              SUB    .L1   A1, 1, A1
                STB    .D1T1 A8, *A5++[4]                   ; c1: mb->dpb_slot (1 B, stride 4)           [T1]
||              STH    .D2T2 B22, *B20++[4]                 ; c1: mb->mvd_abs (2 B, stride 8)            [T2]
||        [ A1] B      .S1   MV_FILL_W1                     ; c1: loop (takes effect after c6)
                STB    .D1T2 B18, *A4++[4]                  ; c2: mb->ref_l0 (1 B, stride 4)
||        [!A1] B      .S2   MV_EPILOG                      ; c2: done (takes effect after c7)
                STB    .D1T2 B18, *A7++[8]                  ; c3: g->ref (1 B, stride 8)
                STW    .D1T1 A26, *A6++[8]                  ; c4: g->mv (4 B, stride 32)
                NOP    2                                    ; c5..c6: MV_FILL_W1 loops after c6
                NOP    1                                    ; c7: MV_EPILOG fires after c7 (never reached if A1!=0)

; ---- w4 == 2 fill loop (h4 in A1), 7 cycles/row (ZERO NOPs in loop!) ----
MV_FILL_W2:
                STNDW  .D2T1 A27:A26, *B19++[2]             ; c0: mb->mv_l0 (8 B, stride 16)
||              SUB    .L1   A1, 1, A1
                STNDW  .D1T1 A27:A26, *A6++[4]              ; c1: g->mv (8 B, stride 32)
||        [ A1] B      .S1   MV_FILL_W2                     ; c1: loop (takes effect after c6)
                STNW   .D2T2 B22, *B20++[2]                 ; c2: mb->mvd_abs (4 B, stride 8)
||        [!A1] B      .S2   MV_EPILOG                      ; c2: done (takes effect after c7)
                STH    .D1T2 B18, *A4++[2]                  ; c3: mb->ref_l0 (2 B, stride 4)
                STH    .D1T1 A8, *A5++[2]                   ; c4: mb->dpb_slot (2 B, stride 4)
                STB    .D1T2 B18, *+A7[0]                   ; c5: g->ref[0] (1-byte aligned!)
                STB    .D1T2 B18, *+A7[1]                   ; c6: g->ref[1]
||              ADD    .L1   8, A7, A7                      ; c6: g->ref += 8 (MV_FILL_W2 loops after c6)
                NOP    1                                    ; c7: MV_EPILOG fires after c7 (never reached if A1!=0)

; ---- w4 == 4 fill loop (h4 in A1), 8 cycles/row (ZERO NOPs, falls into MV_EPILOG!) ----
MV_FILL_W4:
                STNDW  .D2T1 A27:A26, *+B19[0]              ; c0: mb->mv_l0[0..1] (8 B)
||              SUB    .L1   A1, 1, A1
                STNDW  .D2T1 A27:A26, *+B19[1]              ; c1: mb->mv_l0[2..3] (8 B)
                STNDW  .D1T1 A27:A26, *+A6[0]               ; c2: g->mv[0..1] (8 B)
||        [ A1] B      .S1   MV_FILL_W4                     ; c2: loop (takes effect after c7)
                STNDW  .D1T1 A27:A26, *+A6[1]               ; c3: g->mv[2..3] (8 B)
                STNDW  .D2T2 B23:B22, *B20++[1]             ; c4: mb->mvd_abs (8 B, stride 8)
                STNW   .D1T2 B18, *A4++[1]                  ; c5: mb->ref_l0 (4 B, stride 4)
                STNW   .D1T1 A8, *A5++[1]                   ; c6: mb->dpb_slot (4 B, stride 4)
                STNW   .D1T2 B18, *A7++[2]                  ; c7: g->ref (4 B, stride 8)
||              ADDK   .S2   16, B19                        ; c7: mb->mv_l0 += 16
||              ADDK   .S1   32, A6                         ; c7: g->mv += 32

; ---- Epilog (return 0) ----
MV_EPILOG:
                MVK    .L1   0, A4                          ; ret = 0
MV_RET_COMMON:
                MV     .L1X  B15, A31                       ; A31 = SP
||              LDDW   .D2T2 *+B15[1], B11:B10
                LDDW   .D1T1 *+A31[3], A11:A10
||              LDDW   .D2T2 *+B15[2], B13:B12
                LDDW   .D1T1 *+A31[4], A13:A12
                LDDW   .D1T1 *+A31[5], A15:A14
||              B      .S2   B3
                ADDK   .S2   48, B15                        ; SP += 48 (in B delay slot: interrupt-safe)
                NOP    4

; ---- Error path (UEG3 k > 24): CAB_SAVE + return -3 (C64AVC_ERR_BITSTREAM) ----
MV_ERR_SAVE:
                LDW    .D1T1 *+A12[4], A7                   ; end (lands +5)
                STW    .D1T2 B5, *+A12[0]                   ; range
                STW    .D1T2 B21, *+A12[1]                  ; low
                STW    .D1T2 B4, *+A12[2]                   ; bits
                NOP    2                                    ; A7 landed
                SUB    .L1   A9, A7, A5                     ; rel
                CMPLT  .L1   0, A5, A0
||              CMPGT  .L2X  0, A5, B0
||              MVK    .S1   0, A4
          [ A0] MV     .L1   A5, A4
||        [ B0] MV     .S1   A9, A7
                CMPGT  .L1   A4, A18, A0
||              STW    .D1T1 A7, *+A12[3]                   ; ptr
          [ A0] MV     .L1   A18, A4
                STB    .D1T1 A4, *-A11[2]                   ; pad[0]
||              B      .S1   MV_RET_COMMON
                MVK    .L1   -3, A4                         ; return C64AVC_ERR_BITSTREAM (-3)
                NOP    4

; =======================================================================================
;   4. void c64avc_mvp_grid_init_c64x(
;          mvp_grid_t *g,              [A4]  (mv[40] at +0, ref[40] at +160)
;          const c64avc_mb_nb_t *na,   [B4]  (or NULL; mv_l0 at +0, ref_l0 at +16)
;          const c64avc_mb_nb_t *nb,   [A6]  (or NULL)
;          const c64avc_mb_nb_t *tl,   [B6]  (or NULL)
;          const c64avc_mb_nb_t *tr)   [A8]  (or NULL)
;   Leaf function (ZERO stack frame!). Unrolled STNDW clear + predicated border fill (~52 cyc).
; =======================================================================================
        .sect   ".c64avc_hot:_c64avc_mvp_grid_init_c64x"
        .global _c64avc_mvp_grid_init_c64x
_c64avc_mvp_grid_init_c64x:
                MVK    .L1   0, A16                         ; zero lo
||              MVK    .S1   0, A17                         ; zero hi
||              MVKL   .S2   0xfefefefe, B16                ; MVP_NA (-2) x 4
||              MV     .L2X  A4, B5                         ; g -> B5
||              MV     .D1   A4, A5                         ; g -> A5

                MVKH   .S2   0xfefefefe, B16
||              ADDK   .S1   160, A5                        ; A5 = &g->ref[0]
||              MV     .L2   B4, B0                         ; na != NULL?
||              MV     .L1   A6, A0                         ; nb != NULL?

                MV     .L2   B16, B17                       ; B17:B16 = 0xfe x 8
||              MV     .S2   B6, B1                         ; tl != NULL?
||              MV     .S1   A8, A1                         ; tr != NULL?

                ; Clear g->mv[0..39] (160 B = 20 STNDW) and g->ref[0..39] (40 B = 5 STNDW)
                STNDW  .D2T1 A17:A16, *+B5[0]
                STNDW  .D2T1 A17:A16, *+B5[1]
                STNDW  .D2T1 A17:A16, *+B5[2]
                STNDW  .D2T1 A17:A16, *+B5[3]
                STNDW  .D2T1 A17:A16, *+B5[4]
                STNDW  .D2T1 A17:A16, *+B5[5]
                STNDW  .D2T1 A17:A16, *+B5[6]
                STNDW  .D2T1 A17:A16, *+B5[7]
                STNDW  .D2T1 A17:A16, *+B5[8]
                STNDW  .D2T1 A17:A16, *+B5[9]
                STNDW  .D2T1 A17:A16, *+B5[10]
                STNDW  .D2T1 A17:A16, *+B5[11]
                STNDW  .D2T1 A17:A16, *+B5[12]
                STNDW  .D2T1 A17:A16, *+B5[13]
                STNDW  .D2T1 A17:A16, *+B5[14]
                STNDW  .D2T1 A17:A16, *+B5[15]
                STNDW  .D2T1 A17:A16, *+B5[16]
                STNDW  .D2T1 A17:A16, *+B5[17]
                STNDW  .D2T1 A17:A16, *+B5[18]
                STNDW  .D2T1 A17:A16, *+B5[19]
                STNDW  .D1T2 B17:B16, *+A5[0]               ; g->ref[0..7]   = -2
                STNDW  .D1T2 B17:B16, *+A5[1]               ; g->ref[8..15]  = -2
                STNDW  .D1T2 B17:B16, *+A5[2]               ; g->ref[16..23] = -2
                STNDW  .D1T2 B17:B16, *+A5[3]               ; g->ref[24..31] = -2
                STNDW  .D1T2 B17:B16, *+A5[4]               ; g->ref[32..39] = -2

                ; ---- tl (cell 0 = [-1,-1], idx 3), tr (cell 5 = [4,-1], idx 0), na (8,16,24,32), nb (1..4) ----
          [ B1] LDB    .D2T2 *+B6[19], B18                  ; c1: tl->ref_l0[3] (lands c6)               [T2]
||        [ A1] LDB    .D1T1 *+A8[16], A18                  ; c1: tr->ref_l0[0] (lands c6)               [T1]
||              MV     .L2X  A5, B7                         ; c1: B7 = &g->ref[0]
||              MVK    .S1   32, A7                         ; c1: index 32 (for cell 32)

          [ B1] LDNW   .D2T2 *+B6[3], B19                   ; c2: tl->mv_l0[3] (alone! lands c7)
          [ A1] LDNW   .D1T1 *+A8[0], A19                   ; c3: tr->mv_l0[0] (alone! lands c8)
          [ B0] LDNDW  .D2T2 *+B4[0], B21:B20               ; c4: na->mv_l0[0..1] (alone! lands c9)
          [ B0] LDNDW  .D2T2 *+B4[1], B23:B22               ; c5: na->mv_l0[2..3] (alone! lands c10)

          [ A0] LDNDW  .D1T1 *+A6[0], A21:A20               ; c6: nb->mv_l0[0..1] (alone! lands c11)
||              CMPGT  .L2   0, B18, B2                     ; c6: tl_r < 0 (B18 landed c6!)
||              CMPGT  .L1   0, A18, A2                     ; c6: tr_r < 0 (A18 landed c6!)

          [ A0] LDNDW  .D1T1 *+A6[1], A23:A22               ; c7: nb->mv_l0[2..3] (alone! lands c12)
||        [ B2] MVK    .S2   0, B19                         ; c7: tl_mv = 0 if tl_r < 0 (B19 landed c7!)

          [ B0] LDB    .D2T2 *+B4[16], B24                  ; c8: na->ref_l0[0] (lands c13)              [T2]
||        [ A0] LDB    .D1T1 *+A6[16], A24                  ; c8: nb->ref_l0[0] (lands c13)              [T1]
||        [ A2] MVK    .S1   0, A19                         ; c8: tr_mv = 0 if tr_r < 0 (A19 landed c8!)

          [ B0] LDB    .D2T2 *+B4[17], B25                  ; c9: na->ref_l0[1] (lands c14)              [T2]
||        [ A0] LDB    .D1T1 *+A6[17], A25                  ; c9: nb->ref_l0[1] (lands c14)              [T1]

          [ B0] LDB    .D2T2 *+B4[18], B26                  ; c10: na->ref_l0[2] (lands c15)             [T2]
||        [ A0] LDB    .D1T1 *+A6[18], A26                  ; c10: nb->ref_l0[2] (lands c15)             [T1]

          [ B0] LDB    .D2T2 *+B4[19], B27                  ; c11: na->ref_l0[3] (lands c16)             [T2]
||        [ A0] LDB    .D1T1 *+A6[19], A27                  ; c11: nb->ref_l0[3] (lands c16)             [T1]

          [ B1] STW    .D2T2 B19, *+B5[0]                   ; c12: g->mv[0]  = tl_mv                     [T2]
||        [ A1] STB    .D1T1 A18, *+A5[5]                   ; c12: g->ref[5] = tr_r                      [T1]

          [ B1] STB    .D1T2 B18, *+A5[0]                   ; c13: g->ref[0] = tl_r                      [T2]
||        [ A1] STW    .D2T1 A19, *+B5[5]                   ; c13: g->mv[5]  = tr_mv                     [T1]
||              CMPGT  .L2   0, B24, B2                     ; c13: na_r0 < 0 (B24 landed c13!)
||              CMPGT  .L1   0, A24, A2                     ; c13: nb_r0 < 0 (A24 landed c13!)

          [ B2] MVK    .S2   0, B20                         ; c14: na_mv0 = 0 if na_r0 < 0
||        [ A2] MVK    .S1   0, A20                         ; c14: nb_mv0 = 0 if nb_r0 < 0
||              CMPGT  .L2   0, B25, B2                     ; c14: na_r1 < 0 (B25 landed c14!)
||              CMPGT  .L1   0, A25, A2                     ; c14: nb_r1 < 0 (A25 landed c14!)

          [ B2] MVK    .S2   0, B21                         ; c15: na_mv1 = 0 if na_r1 < 0
||        [ A2] MVK    .S1   0, A21                         ; c15: nb_mv1 = 0 if nb_r1 < 0
||              CMPGT  .L2   0, B26, B2                     ; c15: na_r2 < 0 (B26 landed c15!)
||              CMPGT  .L1   0, A26, A2                     ; c15: nb_r2 < 0 (A26 landed c15!)
||        [ B0] STW    .D2T2 B20, *+B5[8]                   ; c15: g->mv[8]  = na_mv0                    [T2]
||        [ A0] STW    .D1T1 A20, *+A4[1]                   ; c15: g->mv[1]  = nb_mv0                    [T1]

          [ B2] MVK    .S2   0, B22                         ; c16: na_mv2 = 0 if na_r2 < 0
||        [ A2] MVK    .S1   0, A22                         ; c16: nb_mv2 = 0 if nb_r2 < 0
||              CMPGT  .L2   0, B27, B2                     ; c16: na_r3 < 0 (B27 landed c16!)
||              CMPGT  .L1   0, A27, A2                     ; c16: nb_r3 < 0 (A27 landed c16!)
||        [ B0] STW    .D2T2 B21, *+B5[16]                  ; c16: g->mv[16] = na_mv1                    [T2]
||        [ A0] STW    .D1T1 A21, *+A4[2]                   ; c16: g->mv[2]  = nb_mv1                    [T1]

          [ B2] MVK    .S2   0, B23                         ; c17: na_mv3 = 0 if na_r3 < 0
||        [ A2] MVK    .S1   0, A23                         ; c17: nb_mv3 = 0 if nb_r3 < 0
||        [ B0] STW    .D2T2 B22, *+B5[24]                  ; c17: g->mv[24] = na_mv2                    [T2]
||        [ A0] STW    .D1T1 A22, *+A4[3]                   ; c17: g->mv[3]  = nb_mv2                    [T1]

                B      .S2   B3                             ; c18: leaf return (fires after c23!)
||        [ B0] STB    .D1T2 B24, *+A5[8]                   ; c18: g->ref[8] = na_r0                     [T2]
||        [ A0] STW    .D2T1 A23, *+B5[4]                   ; c18: g->mv[4]  = nb_mv3                    [T1]

          [ B0] STW    .D1T2 B23, *+A4[A7]                  ; c19: g->mv[32] = na_mv3                    [T2]
||        [ A0] STB    .D2T1 A24, *+B7[1]                   ; c19: g->ref[1] = nb_r0                     [T1]

          [ B0] STB    .D1T2 B25, *+A5[16]                  ; c20: g->ref[16] = na_r1                    [T2]
||        [ A0] STB    .D2T1 A25, *+B7[2]                   ; c20: g->ref[2]  = nb_r1                    [T1]

          [ B0] STB    .D1T2 B26, *+A5[24]                  ; c21: g->ref[24] = na_r2                    [T2]
||        [ A0] STB    .D2T1 A26, *+B7[3]                   ; c21: g->ref[3]  = nb_r2                    [T1]

          [ B0] STB    .D1T2 B27, *+A5[A7]                  ; c22: g->ref[32] = na_r3                    [T2]
||        [ A0] STB    .D2T1 A27, *+B7[4]                   ; c22: g->ref[4]  = nb_r3                    [T1]

                NOP    1                                    ; c23: returns after c23!

                .end
