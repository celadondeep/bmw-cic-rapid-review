; c64avc_cabac_mb.asm: hand-scheduled C64x entry of the CABAC macroblock parser.
;
;   int c64avc_parse_mb_cabac(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y)
;                             [A4]               [B4]             [A6]           [B6]
;
; What c64avc_parse_mb_cabac_c() (c64avc_cabac.c) does before c64avc_parse_mb_rest(), for P slices that have a
; reference picture, in 39 cycles for every MB (plus 1 cross-path stall):
;   - neighbours: na = &dec->left_mb when mb_x > 0 and in this slice, nb = &dec->top_mb[mb_x] likewise
;   - mb_x / mb_y / mb_idx and mb_reset(): the MB's syntax fields are stored while the decision's loads are under
;     way (bytes 0..171; QP_Y,PRED and its chroma QPs go to qp_y / qp_cb / qp_cr at once)
;   - mb_skip_flag (ctxIdx 11 + inc), the engine saved back to dec->cabac
;   - mb_skip_flag = 1 with a zero motion vector (8.4.1.1: a neighbour missing, or A or B with refIdx 0 and a
;     zero MV): mb_type / flags / ref_l0 / dpb_slot stored, last_mb_qp_delta_nz = 0, return
;   - mb_skip_flag = 1 otherwise: the same stores, then c64avc_parse_pskip_mv() fills in the MV (tail call)
;   - mb_skip_flag = 0: c64avc_parse_p_c64x(dec, mb, na, nb, mb_x, mb_y) (tail call; c64avc_cabac_p.asm, which
;     hands what it does not do to c64avc_parse_mb_rest())
; I slices and a P slice without a reference go to c64avc_parse_mb_cabac_c() at cycle 18, before anything of the
; engine is touched (the MB stores made by then are repeated by it).
;
; Offsets (compile-time assertion parse_asm_layout_check in c64avc_cabac.c):
;   c64avc_dec_t:   top_mb 10244, left_mb 14084, last_mb_qp_delta_nz 14183, cur_qp_y 14184, cur_slice_id 14186,
;                   cur_mb_w 14190, cur_qp_cb 14194, cur_qp_cr 14195, cabac 14196, dpb.ref_list_l0 14936,
;                   dpb.ref_list_l0_len 14952, cur_slice_i 14995
;   c64avc_cabac_t: range 0, low 4, bits_left 8, ptr 12, end 16, overflow 37, pad[0] 38, ctx 40
;   c64avc_mb_nb_t: 48 B; mv_l0 0, ref_l0 16, flags 40 (MBF_SKIP = 1), slice_id 44
;   c64avc_mb_t:    mb_x 0, mb_y 2, mb_idx 4, mb_type 6 (MB_P_SKIP = 4), 7..15 zero, qp_y 16, qp_cb 17, qp_cr 18,
;                   intra4x4_mode 19..34 (2), mv_l0 36..99, ref_l0 100..115, dpb_slot 116..131, mvd_abs 132..163,
;                   cbf_y .. cbf_dc 164..170, flags 171
;
; The engine as in c64avc_cabac_mv.asm: bp = ptr + pad[0] is the read position (the two bytes there are fetched
; with every decision and merged when bits_left < 8). Saved back: ptr = min(bp, end), pad[0] = clamp(bp - end, 0,
; 255), which is c64avc_cabac.c's CAB_SAVE. The status is its cabac_consumed_past_end().
;
; No stack, only caller-saved registers (A0-A9, A16-A31, B0-B9, B16-B31). Every load and the multiply have a
; destination that nothing else reads or writes while they are in flight, so an interrupt (which lets them land
; early) changes nothing; GIE stays on. A non-aligned access (STNDW, LDNW) is alone on the memory ports in its
; cycle. Plain DM642 C64x (-mv6400), COFF ABI, 0 B14 references, 0 SPLOOP.

        .global _c64avc_parse_mb_cabac
        .global _c64avc_parse_mb_cabac_c
        .global _c64avc_parse_p_c64x
        .global _c64avc_parse_pskip_mv
        .global _c64avc_cab_row
        .global _c64avc_cab_tr

        .sect   ".c64avc_hot:_c64avc_parse_mb_cabac"
_c64avc_parse_mb_cabac:
; c1
                ADDK   .S1   14184, A4                      ; P1 = &dec->cur_qp_y (valid c2)
||              MV     .L1   A4, A16                        ; A16 = dec
||              ADDAH  .D1   A6, A6, A7                     ; 3 * mb_x
||              MV     .L2X  A4, B17                        ; dec (P1 on the B side from c3)
||              MVK    .S2   10244, B5                      ; offsetof(dec, top_mb)
||              STH    .D2T1 A6, *B4                        ; mb->mb_x
; c2
                LDW    .D1T1 *A4, A17                       ; cur_qp_y | cur_cip << 8 | cur_slice_id << 16 (c7)
||              SHL    .S1   A7, 4, A7                      ; 48 * mb_x
||              ADD    .L1X  A16, B5, A8                    ; dec->top_mb
||              ADDK   .S2   14184, B17                     ; P1 (valid c3)
||              ADD    .L2   4, B4, B16                     ; B16 = mb + 4
||              STH    .D2T2 B6, *+B4[1]                    ; mb->mb_y
; c3
                LDHU   .D1T1 *-A4[28], A18                  ; left_mb.slice_id (c8)
||              LDW    .D2T2 *-B17[15], B19                 ; left_mb.flags in byte 0 (c8)
||              ADD    .L1   A7, A8, A7                     ; PT = &dec->top_mb[mb_x] (valid c4)
||              MV     .L2   B17, B29                       ; (c4: P2 = dec + 14964)
; c4
                LDHU   .D1T1 *+A7[22], A19                  ; top slice_id (c9)
||              LDW    .D2T2 *+B17[3], B20                  ; cabac.range (c9)
||              ADDK   .S2   780, B29                       ; P2 (valid c5)
||              MVK    .S1   2, A9
||              MVK    .L2   0, B8                          ; B9:B8 = 0
; c5
                LDW    .D1T1 *+A7[10], A20                  ; top flags in byte 0 (c10)
||              LDBU   .D2T2 *+B29[31], B0                  ; dec->cur_slice_i (c10)
||              SHL    .S1   A9, 16, A9                     ; 2 << 16 (intra4x4_mode[0])
||              MV     .L1   A4, A30
||              MVK    .S2   24, B7
||              MVK    .L2   0, B9
; c6
                LDHU   .D1T1 *+A4[5], A23                   ; cur_qp_cb | cur_qp_cr << 8 (c11)
||              LDBU   .D2T2 *-B29[12], B1                  ; dpb.ref_list_l0_len (c11)
||              ADDK   .S1   63, A30                        ; &cabac.ctx[CTX_MB_SKIP_P]
||              CMPLT  .L1X  0, B6, A28                     ; mb_y > 0
||              MVK    .S2   4, B27                         ; MB_P_SKIP
; c7: A17 landed
                LDW    .D1T1 *A7, A26                       ; top mv_l0[0] (c12)
||              LDHU   .D2T2 *+B17[3], B18                  ; dec->cur_mb_w (c12)
||              SHRU   .S1   A17, 16, A22                   ; cur_slice_id
||              CMPLT  .L1   0, A6, A2                      ; mb_x > 0
||              SHL    .S2   B27, 16, B27                   ; MB_P_SKIP << 16
; c8: A18, B19 landed
                LDW    .D1T1 *+A7[4], A25                   ; top ref_l0[0] in byte 0 (c13)
||              LDBU   .D2T2 *-B29[28], B30                 ; dpb.ref_list_l0[0] (c13)
||              CMPEQ  .L1   A18, A22, A5                   ; left MB in this slice
||              EXTU   .S1   A17, 24, 24, A8                ; cur_qp_y
; c9: A19, B20 landed
                LDW    .D1T1 *-A4[21], A27                  ; left ref_l0[0] in byte 0 (c14)
||              LDW    .D2T2 *+B17[4], B21                  ; cabac.low (c14)
||              CMPEQ  .L1   A19, A22, A1                   ; top MB in this slice
||              AND    .S1   A5, A2, A0                     ; A0 = na available
||              SHRU   .S2   B20, 3, B31                    ; range >> 3
; c10: A20, B0 landed
                LDW    .D1T1 *-A4[25], A31                  ; left mv_l0[0] (c15)
||              LDW    .D2T2 *+B17[5], B22                  ; cabac.bits_left (c15)
||              AND    .L1   A1, A28, A1                    ; A1 = nb available
||              ANDN   .S1X  A0, B19, A5                    ; condTermFlagA = na && !(flags & MBF_SKIP)
||              AND    .S2   B31, B7, B31                   ; q = (range >> 3) & 24
; c11: A23, B1 landed
                LDW    .D1T2 *+A4[6], B24                   ; cabac.ptr (c16)
||              LDW    .D2T1 *+B17[12], A21                 ; cabac: l2_cur, overflow, pad[0], pad[1] (c16)
||              ANDN   .L1   A1, A20, A3                    ; condTermFlagB
||              ADD    .S1   A30, A5, A30                   ; &ctx[11 + condTermFlagA]
||      [!B1]   MVK    .S2   1, B0                          ; no reference picture: the C version reports it
||              ADD    .L2X  B27, A6, B27                   ; mb_x + (MB_P_SKIP << 16)
; c12: A26, B18 landed
                LDBU   .D1T2 *+A30[A3], B5                  ; ctx state (c17)
||              LDW    .D2T1 *+B17[7], A24                  ; cabac.end (c17)
||      [ B0]   B      .S1   _c64avc_parse_mb_cabac_c       ; I slice / no reference (there at c18)
||              MPYU   .M2   B6, B18, B23                   ; mb_y * cur_mb_w (c14)
||              OR     .L1   A23, A9, A9                    ; 2 << 16 | qp_cr << 8 | qp_cb
||              MVKL   .S2   _c64avc_cab_row, B19
; c13: A25, B30 landed
        [ B0]   MV     .L1   A16, A4                        ; (C version: arg 1 = dec)
||              SHL    .S1   A9, 8, A9
||              STNDW  .D2T2 B9:B8, *+B16[4]                ; mv_l0 36..43 = 0
||              MVKH   .S2   _c64avc_cab_row, B19
||              MV     .D1X  B16, A5                        ; A5 = mb + 4
; c14: A27, B21, B23 landed
                OR     .L1   A9, A8, A9                     ; qp_y | qp_cb << 8 | qp_cr << 16 | 2 << 24
||              EXTU   .S1   A25, 24, 24, A25               ; top ref_l0[0]
||              ADD    .L2   B23, B27, B23                  ; mb_idx | MB_P_SKIP << 16
||              SHL    .S2   B30, 8, B2
||              STNDW  .D2T2 B9:B8, *+B16[5]                ; 44..51
; c15: A31, B22 landed
                STW    .D1T2 B23, *A5                       ; mb_idx, mb_type = MB_P_SKIP, sub_mb_type[0] = 0
||              STW    .D2T1 A9, *+B4[4]                    ; qp_y, qp_cb, qp_cr, intra4x4_mode[0] = 2
||              OR     .L1   A25, A26, A25                  ; top: refIdx | mv
||              EXTU   .S1   A27, 24, 24, A27               ; left ref_l0[0]
||              OR     .L2   B30, B2, B2                    ; slot * 0x0101
||              MVKL   .S2   _c64avc_cab_tr, B28
; c16: B24, A21 landed
                STNDW  .D2T2 B9:B8, *+B16[6]                ; 52..59
||              CMPEQ  .L1   0, A25, A25                    ; top has refIdx 0 and a zero MV
||              EXTU   .S1   A21, 8, 24, A26                ; cabac.pad[0]
||              PACK2  .L2   B2, B2, B2                     ; slot * 0x01010101
||              MVKH   .S2   _c64avc_cab_tr, B28
; c17: B5, A24 landed
        [!B0]   LDW    .D2T1 *+B19[B5], A20                 ; cab_row[state] (c22)
||              STW    .D1T2 B8, *+A5[1]                    ; 8..11 = 0
||              OR     .L1   A27, A31, A27                  ; left: refIdx | mv
||              EXTU   .S1   A21, 16, 24, A21               ; cabac.overflow
; c18 (the C version starts here when B0)
                LDHU   .D2T1 *+B28[B5], A28                 ; cab_tr[state] (c23)
||              STW    .D1T2 B8, *+A5[2]                    ; 12..15 = 0
||              CMPEQ  .L1   0, A27, A27                    ; left has refIdx 0 and a zero MV
||              AND    .S1   A0, A1, A2                     ; both neighbours
||              ADD    .L2X  B24, A26, B24                  ; bp = ptr + pad[0]
; c19
                LDNW   .D2T1 *B24, A17                      ; the next stream bytes (c24)
||              OR     .L1   A25, A27, A25
||              MV     .D1   A4, A29
||              MVKL   .S1   0x02020202, A8
||              MVK    .S2   256, B23
||              MVK    .L2   -1, B18                        ; B19:B18 = ref_l0 of a non-skipped MB
; c20
                STNDW  .D2T2 B9:B8, *+B16[7]                ; 60..67
||              ANDN   .L1   A2, A25, A2                    ; A2 = P_Skip would need the median predictor
||              ADDK   .S1   -100, A29                      ; &dec->left_mb
||              MVKL   .S2   _c64avc_parse_pskip_mv, B26
||              MVK    .L2   -1, B19
; c21
                STNDW  .D2T2 B9:B8, *+B16[8]                ; 68..75
||      [!A0]   MVK    .L1   0, A29                         ; A29 = na
||      [!A1]   MVK    .D1   0, A7                          ; A7 = nb
||              MVKH   .S1   0x02020202, A8
||              MVKH   .S2   _c64avc_parse_pskip_mv, B26
; c22: A20 landed
                STNDW  .D2T2 B9:B8, *+B16[9]                ; 76..83
||              SHRU   .S2X  A20, B31, B27                  ; row >> q
||              MV     .L1   A8, A9                         ; A9:A8 = 0x02 bytes
||              MVK    .S1   256, A22
||              MV     .D1X  B2, A1                         ; A1 = slot * 0x01010101
; c23: A28 landed
                STNDW  .D2T2 B9:B8, *+B16[10]               ; 84..91
||              EXTU   .S2   B27, 24, 24, B5                ; rLPS
||              AND    .L1   1, A28, A31                    ; valMPS
||              EXTU   .S1   A28, 24, 24, A19               ; state after an MPS
||              MVK    .D1   -1, A26                        ; A27:A26 = dpb_slot of a non-skipped MB
; c24: A17 landed
                STNDW  .D2T2 B9:B8, *+B16[11]               ; 92..99
||              SUB    .S2   B20, B5, B7                    ; rMPS = range - rLPS
||              LMBD   .L2   1, B5, B0
||              SHRU   .S1   A28, 8, A25                    ; state after an LPS
||              MVK    .D1   -1, A27
; c25
                STNDW  .D1T2 B9:B8, *+A5[16]                ; mvd_abs 132..139 = 0
||              SHL    .S2   B7, B22, B25                   ; rMPS << bits
||              CMPLTU .L2X  B7, A22, B30                   ; MPS renormalisation shift (rMPS < 256)
||              SUB    .D2   B0, 23, B0                     ; LPS renormalisation shift
||              SWAP4  .L1   A17, A17                       ; stream bytes, big-endian in the low half
; c26
                STNDW  .D2T1 A9:A8, *+B4(20)                ; intra4x4_mode[1..8] = 2
||              CMPLTU .L2   B21, B25, B1                   ; MPS: low < rMPS << bits
||              SHL    .S2   B7, B30, B31                   ; range after an MPS
; c27
                STNDW  .D1T1 A9:A8, *+A5(24)                ; intra4x4_mode[9..15] = 2 (and the padding byte)
||      [!B1]   SHL    .S2   B5, B0, B20                    ; range after an LPS
||      [ B1]   MV     .D2   B31, B20
||              CMPEQ  .L2X  B1, A31, B2                    ; B2 = mb_skip_flag
||      [!B1]   MV     .L1   A25, A19                       ; A19 = new state
; c28
                STB    .D1T1 A19, *+A30[A3]                 ; ctx state
||              STW    .D2T2 B20, *+B17[3]                  ; cabac.range
||      [!B1]   SUB    .L2   B21, B25, B21                  ; low -= rMPS << bits
||      [ B1]   SUB    .S2   B22, B30, B22                  ; bits -= MPS shift
; c29
                STNDW  .D2T2 B9:B8, *+B16[17]               ; 140..147
||      [!B1]   SUB    .L2   B22, B0, B22                   ; bits -= LPS shift
||      [ B2]   MVK    .S2   0, B18                         ; P_Skip: ref_l0 = 0
||              MV     .L1X  B2, A0
||              MVK    .S1   0, A18
; c30
                STNDW  .D2T2 B9:B8, *+B16[18]               ; 148..155
||              CMPGT  .L2   8, B22, B0                     ; bits < 8: merge the stream bytes
||      [ B2]   MVK    .S2   0, B19
||              SHL    .S1   A0, 24, A19                    ; flags = MBF_SKIP (byte 171)
||              ANDN   .L1   A0, A2, A0                     ; A0 = P_Skip with a zero MV
; c31
                STNDW  .D1T2 B9:B8, *+A5[19]                ; 156..163
||      [ B0]   ADDK   .S2   16, B22
||      [ B0]   PACK2  .L2X  B21, A17, B21
||      [ B0]   ADD    .D2   B24, 2, B24
||      [ B2]   MV     .L1   A1, A26                        ; P_Skip: dpb_slot = ref_list_l0[0]
||      [ B2]   MV     .S1   A1, A27
; c32: low, bits and bp are final
                STNDW  .D2T1 A19:A18, *+B16[20]             ; cbf_y, nz_y, cbf_cb, cbf_cr, cbf_dc = 0, flags
||              SUB    .L2X  B24, A24, B27                  ; D = bp - end
||              SHRU   .S2   B22, 3, B30                    ; bits >> 3
||              MVK    .S1   50, A23                        ; &cabac.pad[0] - P1
; c33
                STW    .D2T2 B21, *+B17[4]                  ; cabac.low
||      [ B2]   STB    .D1T1 A18, *-A4[1]                   ; P_Skip: dec->last_mb_qp_delta_nz = 0
||              CMPLT  .L2   B27, B8, B1                    ; D < 0: still inside the buffer
||      [!A2]   MV     .S2   B3, B26                        ; no predictor needed: P_Skip returns
; c34
        [ B2]   B      .S2   B26                            ; P_Skip: return / c64avc_parse_pskip_mv (at c40)
||      [!B2]   B      .S1   _c64avc_parse_p_c64x           ; (at c40)
||              STW    .D2T2 B22, *+B17[5]                  ; cabac.bits_left
||              CMPLT  .L2   B27, B23, B0                   ; D < 256
; c35
                STNDW  .D2T2 B19:B18, *+B16[12]             ; ref_l0[0..7]
||      [!B1]   MV     .S2X  A24, B24                       ; ptr = min(bp, end)
||              MV     .L1X  B27, A5
; c36
                STNDW  .D2T2 B19:B18, *+B16[13]             ; ref_l0[8..15]
||      [ B1]   MVK    .S1   0, A5
||      [!B0]   SUB    .L1   A22, 1, A5                     ; A5 = pad[0] = clamp(D, 0, 255)
||              CMPGT  .L2   B27, B30, B30                  ; pad[0] * 8 > bits
; c37
                STW    .D2T2 B24, *+B17[6]                  ; cabac.ptr
||              STB    .D1T1 A5, *+A4[A23]                  ; cabac.pad[0]
||              OR     .L2X  B30, A21, B30                  ; ... or cabac.overflow
; c38
                STNDW  .D2T1 A27:A26, *+B16[14]             ; dpb_slot[0..7]
||              AND    .L2X  B30, A0, B0                    ; (only where this returns)
||      [ A0]   MVK    .S1   0, A4                          ; return C64AVC_OK
||      [!A0]   MV     .L1   A16, A4                        ; else arg 1 = dec
||              MV     .D1   A6, A8                         ; arg 5 = mb_x
||              MV     .S2   B6, B8                         ; arg 6 = mb_y
; c39
                STNDW  .D2T1 A27:A26, *+B16[15]             ; dpb_slot[8..15]
||      [ B0]   MVK    .S1   -3, A4                         ; return C64AVC_ERR_BITSTREAM
||              MV     .L1   A29, A6                        ; arg 3 = na
||              MV     .L2X  A7, B6                         ; arg 4 = nb
