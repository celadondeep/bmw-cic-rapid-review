; c64avc_cabac_tail.asm: the end of a non-skipped macroblock's syntax, hand-scheduled for the C64x.
;
;   int c64avc_parse_tail_c64x(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na,
;                              [A4]               [B4]             [A6]
;                              const c64avc_mb_nb_t *nb, int cur_intra, int t8)
;                              [B6]                      [A8]           [B8]
;
; Called last by c64avc_parse_mb_rest() (c64avc_cabac.c, whose C version of the same is the host build's), with
; the engine saved in dec->cabac; t8 is the PPS's transform_8x8_mode:
;   - coded_block_pattern: 4 luma bins (ctxIdx 73 + condTermFlagA + 2 condTermFlagB, 9.3.3.1.1.4) and 1 or 2
;     chroma bins (77.., 81..); not for I_16x16, whose cbp came with mb_type
;   - transform_size_8x8_flag (399 + inc) in an inter MB with cbp_luma != 0, when t8 and no sub-macroblock is
;     below 8x8
;   - mb_qp_delta's first bin (60 + (last_mb_qp_delta_nz != 0)) when the MB has residual
;   - mb->cbp_luma / cbp_chroma / qp_y / qp_cb / qp_cr, dec->last_mb_qp_delta_nz = 0, the engine saved back
; and leaves:
;   - no residual: returns the MB's status (0, or C64AVC_ERR_BITSTREAM when the data ran out)
;   - mb_qp_delta = 0 (first bin 0): tail call of dec_residual(dec, mb, na, nb, cur_intra), which returns it
;   - first bin 1: tail call of c64avc_parse_qp_rest(dec, mb, na, nb, cur_intra), which decodes the remaining
;     bins in C, sets the QPs and calls dec_residual()
;
; A decision takes its stages t5..t14 as in c64avc_cabac_mb.asm (row >> q, rLPS, rMPS, compare, renormalise,
; refill); what differs per bin is where the state comes from:
;   - luma: the four states are one register W (ctx[73..76] read as a word); a bin's state is byte inc of it,
;     the next bin's inc is one of two values known before the bin is, picked by it: 13 cycles per bin
;   - chroma bins, mb_qp_delta: the contexts depend on the neighbours only, so state, table row and transition
;     are loaded while the bins before are decoded: 10 cycles per bin
;
; Offsets (compile-time assertions parse_asm_layout_check / parse_tail_layout_check in c64avc_cabac.c):
;   c64avc_dec_t:   last_mb_qp_delta_nz 14183, cur_qp_y 14184, cur_qp_cb 14194, cur_qp_cr 14195, cabac 14196
;   c64avc_cabac_t: range 0, low 4, bits_left 8, ptr 12, end 16, overflow 37, pad[0] 38, ctx 40
;   c64avc_mb_nb_t: flags 40 (MBF_8X8_DCT 0x20), cbp 41
;   c64avc_mb_t:    mb_type 6 (I_16x16 2, P_8x8 8), sub_mb_type 7..10, i16_pred_mode 11, transform_8x8 13, cbp_luma 14, cbp_chroma 15, qp_y 16, qp_cb 17, qp_cr 18, flags 171
;
; Registers that live through the function:
;   A4 dec, B4 mb, A6 na, B6 nb, A8 cur_intra, B3: untouched (the callee's arguments)
;   A5  &ctx[60] (dec + 14296)       B17 &dec->cur_qp_y (dec + 14184)
;   A3  read position (ptr + pad[0])  B20 range   B21 low   B22 bits_left   B31 q = (range >> 3) & 24
;   A7  W: the four luma states       B18 cbp_luma | cbp_chroma << 8
;   A16 255   B23 256   B24 24        A20 c64avc_cab_row   A23 c64avc_cab_tr
;   A18 / A21 / A29: ctx - 60 of the two chroma bins and of mb_qp_delta's first
;   B28 / A30: table row and transition of mb_qp_delta's context
;   B8  t8, then 339 + inc of transform_size_8x8_flag or 0   B9 where to leave to   B16 tail_none
; Per bin: A0 state, B19 table row, A28 transition, A17 stream bytes, A1 valMPS, A19 / A25 state after an MPS /
; LPS, B27 B5 B7 B25 B30 B0 B1 B26 the arithmetic, B2 the bin.
;
; No stack, only caller-saved registers, GIE stays on: every load's destination is written by nothing else and
; read by nothing that wants its old value while the load is under way, so an interrupt (which lets loads land
; early) changes nothing. A non-aligned access (LDNW, STNW) is alone on the memory ports in its cycle. No load
; is issued in the last 4 cycles before a tail call. Plain DM642 C64x (-mv6400), 0 B14 references, 0 SPLOOP.

        .global _c64avc_parse_tail_c64x
        .global _c64avc_parse_qp_rest
        .global _dec_residual
        .global _c64avc_cab_row
        .global _c64avc_cab_tr

        .sect   ".c64avc_hot:_c64avc_parse_tail_c64x"
_c64avc_parse_tail_c64x:
; ---------------------------------------------------------------- setup, c1..c11
; c1
                MVK    .S1   0x0f00, A19                    ; left flags | cbp << 8 without a left MB
||              MV     .L1   A6, A2
||              MVK    .S2   0x0f00, B5                     ; the same for the upper MB
||              MV     .L2   B6, B2
||              LDBU   .D2T2 *+B4[6], B29                   ; mb_type (c6)
; c2
        [ A2]   LDW    .D1T1 *+A6[10], A19                  ; left: flags, cbp, qp_y, qp_c (c7)
||      [ B2]   LDW    .D2T2 *+B6[10], B5                   ; upper (c7)
||              MVK    .S1   14296, A5
||              MV     .L2X  A4, B17
||              MVK    .S2   24, B24
; c3
                ADD    .L1   A5, A4, A5                     ; &ctx[60] (valid c4)
||              ADDK   .S2   14184, B17                     ; &dec->cur_qp_y (valid c4)
||              LDBU   .D2T2 *+B4[7], B28                   ; sub_mb_type[0] (c8)
||              MVKL   .S1   _c64avc_cab_tr, A23
||              CMPEQ  .L2X  0, A8, B0                      ; an inter MB
; c4
                ADD    .L1   13, A5, A22                    ; &ctx[73]
||              LDW    .D2T1 *+B17[12], A24                 ; cabac: l2_cur, overflow, pad[0], pad[1] (c9)
||              LDW    .D1T2 *-A5[25], B20                  ; range (c9)
||              MVK    .S2   0x400, B25
||              MVKL   .S1   _c64avc_cab_row, A20
||      [ B0]   MV     .L2   B8, B0                         ; ... of a PPS with transform_8x8_mode
; c5
                LDNW   .D1T1 *A22, A7                       ; W = ctx[73..76] (c10)
||              MVK    .S2   255, B16
||              MVKH   .S1   _c64avc_cab_row, A20
; c6: B29 landed
                LDW    .D2T2 *+B17[4], B21                  ; low (c11)
||              LDW    .D1T1 *-A5[22], A3                   ; ptr (c11)
||              MVKH   .S1   _c64avc_cab_tr, A23
||              MVK    .L1   8, A22
||              MVK    .S2   256, B23
||              CMPEQ  .L2   2, B29, B1                     ; I_16x16
; c7: A19, B5 landed
                LDW    .D2T2 *+B17[5], B22                  ; bits_left (c12)
||              LDW    .D1T1 *-A5[29], A29                  ; last_mb_qp_delta_nz in byte 3 (c12)
||              SHRU   .S1   A19, 6, A0                     ; left cbp bit 1 at bit 3
||              ANDN   .L2   B25, B5, B7                    ; !(upper cbp bit 2) at bit 10
||              MV     .L1X  B16, A16                       ; 255
||      [ B1]   B      .S2   tail_i16                       ; (there at c13)
; c8: B28 landed
                LDW    .D1T2 *-A5[28], B26                  ; cur_qp_y in byte 0 (c13)
||              LDW    .D2T1 *+B4[2], A17                   ; sub_mb_type[1..3], i16_pred_mode (c13)
||              ANDN   .L1   A22, A0, A0                    ; 8 * condTermFlagA of bin 0
||              SHRU   .S2   B7, 6, B7                      ; 16 * condTermFlagB of bin 0
||              SHRU   .S1   A19, 8, A25                    ; left cbp bit 3 at bit 3
||              CMPEQ  .L2   8, B29, B2                     ; P_8x8
; c9: A24, B20 landed
                LDW    .D1T2 *-A5[26], B30                  ; cur_qp_cb, cur_qp_cr in bytes 2, 3 (c14)
||              ADD    .L1X  A0, B7, A26                    ; SH = 8 * ctxIdxInc of bin 0
||              SHRU   .S2   B20, 3, B31
||              EXTU   .S1   A24, 8, 24, A24                ; pad[0]
; c10: A7 landed
                SHRU   .S1   A7, A26, A0                    ; bin 0's state in byte 0
||              AND    .D2   B31, B24, B31                  ; q
||              ANDN   .D1   A22, A25, A25                  ; 8 * condTermFlagA of bin 2
||              EXTU   .S2   B5, 18, 30, B7                 ; upper cbp_chroma
; c11: B21, A3 landed
                AND    .L1   A16, A0, A0                    ; bin 0's state
||              SHL    .S1   A16, A26, A27                  ; mask of its byte in W
||              MVK    .L2   0, B18                         ; cbp
||              SHRU   .S2   B5, 1, B29                     ; upper cbp bit 3 at bit 10
; ---------------------------------------------------------------- luma bin 0, t0 = c12
; c12 t0: B22, A29 landed
                LDW    .D1T2 *+A20[A0], B19                 ; row (c17)
||              ANDN   .L1   A7, A27, A9                    ; WC = W without that byte
||              SHRU   .S1   A29, 24, A29                   ; last_mb_qp_delta_nz
||              EXTU   .S2   B5, 26, 31, B5                 ; upper MB has transform_size_8x8_flag
||              MV     .L2X  A25, B9
||              ANDN   .D2   B25, B29, B29
; c13 t1: B26, A17 landed
                LDHU   .D1T1 *+A23[A0], A28                 ; transition (c18)
||              CMPLTU .L1   0, A29, A29                    ; ctxIdxInc of mb_qp_delta's first bin
||              EXTU   .S1   A19, 26, 31, A27               ; left MB has transform_size_8x8_flag
||              SHRU   .S2   B29, 6, B29                    ; 16 * condTermFlagB of bin 1
; c14 t2: B30 landed
                LDBU   .D1T1 *+A5[A29], A0                  ; state of mb_qp_delta's context (c19)
||              EXTU   .S1   A19, 18, 30, A18               ; left cbp_chroma
||              MV     .L1X  B7, A21                        ; upper cbp_chroma
||              SHRU   .S2   B30, 16, B25                   ; cur_qp_cb
; c15 t3
                STB    .D2T2 B26, *+B4[16]                  ; mb->qp_y
||              SHRU   .S2   B30, 24, B30                   ; cur_qp_cr
||              ADD    .D1   A3, A24, A3                    ; read position = ptr + pad[0]
||              SHL    .S1   A17, 8, A17                    ; sub_mb_type[1..3]
||              MV     .L1X  B29, A31                       ; CN: SH of bin 1 if bin 0 is 1
||              ADD    .L2X  B5, A27, B5                    ; ctxIdxInc of transform_size_8x8_flag
; c16 t4
                STB    .D2T2 B25, *+B4[17]                  ; mb->qp_cb
||              ADDK   .S2   339, B5                        ; 399 - 60 + inc
||              ADD    .L1   8, A31, A2                     ; CNK: SH of bin 1 if bin 0 is 0
||              OR     .L2X  B28, A17, B28                  ; any sub_mb_type below 8x8
; c17 t5: B19 landed
                STB    .D2T2 B30, *+B4[18]                  ; mb->qp_cr
||              SHRU   .S2   B19, B31, B27                  ; row >> q
||      [!B2]   MVK    .L2   0, B28                         ; ... counts in P_8x8 only
; c18 t6: A28 landed
                EXTU   .S2   B27, 24, 24, B5                ; rLPS
||              AND    .L1   A16, A28, A19                  ; state after an MPS
||              AND    .D1   1, A28, A1                     ; valMPS
||              EXTU   .S1   A28, 16, 24, A25               ; state after an LPS
||      [ B0]   CMPEQ  .L2   0, B28, B0                     ; B0: transform_size_8x8_flag follows a non-zero cbp_luma
||              MV     .D2   B5, B8
; c19 t7: A0 landed
                LDNW   .D1T1 *A3, A17                       ; the next stream bytes
||              SUB    .D2   B20, B5, B7                    ; rMPS
||              LMBD   .L2   1, B5, B0
||              SHL    .S1   A19, A26, A19
||      [ A1]   MV     .L1   A31, A22                       ; EM: next SH after an MPS
||      [!B0]   MVK    .S2   0, B8                          ; B8 = ctx - 60 of transform_size_8x8_flag, or 0
; c20 t8
                SHL    .S2   B7, B22, B25                   ; rMPS << bits
||              CMPLTU .L2   B7, B23, B30                   ; MPS renormalisation shift
||              SUB    .D2   B0, 23, B0                     ; LPS renormalisation shift
||              SHL    .S1   A25, A26, A25
||              OR     .D1   A9, A19, A19                   ; W after an MPS
||      [!A1]   MV     .L1   A2, A22
; c21 t9
                CMPLTU .L2   B21, B25, B1                   ; MPS
||              SHL    .S2   B7, B30, B26                   ; range after an MPS
||              OR     .L1   A9, A25, A7                    ; W after an LPS
||              XOR    .S1   8, A22, A24                    ; EL: next SH after an LPS
||              LDW    .D1T2 *+A20[A0], B28                 ; row of mb_qp_delta's context (c26)
; c22 t10
        [!B1]   SHL    .S2   B5, B0, B20                    ; range
||      [ B1]   MV     .D2   B26, B20
||              CMPEQ  .L2X  B1, A1, B2                     ; the bin
||      [ B1]   MV     .L1   A19, A7                        ; W
||      [ B1]   MV     .S1   A22, A26                       ; SH of bin 1
||      [!B1]   MV     .D1   A24, A26
; c23 t11
        [!B1]   SUB    .L2   B21, B25, B21                  ; low
||      [ B1]   SUB    .D2   B22, B30, B22                  ; bits
||              SHRU   .S2   B20, 3, B31
||              SHRU   .S1   A7, A26, A0                    ; bin 1's state in byte 0
||              XOR    .L1X  A1, B1, A24                    ; !bin 0
||              LDHU   .D1T1 *+A23[A0], A30                 ; transition of mb_qp_delta's context (c28)
; c24 t12: A17 landed
        [!B1]   SUB    .L2   B22, B0, B22
||              SWAP4  .L1   A17, A17
||              AND    .D2   B31, B24, B31                  ; q
||              EXTU   .S1   A0, 24, 24, A0                 ; bin 1's state
; ---------------------------------------------------------------- luma bin 1, t0 = c25
; c25 t13 / t0
                CMPGT  .L2   8, B22, B0                     ; refill
||      [ B2]   ADD    .S2   1, B18, B18                    ; cbp bit 0
||              SHL    .S1   A16, A26, A27
||              LDW    .D1T2 *+A20[A0], B19                 ; row (c30)
; c26 t14 / t1: B28 landed
        [ B0]   ADDK   .S2   16, B22
||      [ B0]   PACK2  .L2X  B21, A17, B21
||      [ B0]   ADD    .S1   A3, 2, A3
||              ANDN   .L1   A7, A27, A9                    ; WC
||              LDHU   .D1T1 *+A23[A0], A28                 ; transition (c31)
; c27 t2
                SHL    .S1   A24, 4, A24                    ; 16 * condTermFlagB of bin 2
||              ADD    .L1   1, A18, A19
||              ADD    .D1   1, A21, A25
; c28 t3: A30 landed
                SHRU   .S1   A19, 1, A19                    ; left cbp_chroma != 0
||              ADD    .L1X  A24, B9, A31                   ; SH of bin 2 (it does not depend on bin 1)
||              AND    .D1   2, A21, A27                    ; 2 * (upper cbp_chroma == 2)
; c29 t4
                SHRU   .S1   A25, 1, A25                    ; upper cbp_chroma != 0
; c30 t5: B19 landed
                SHRU   .S2   B19, B31, B27
||              SHRU   .S1   A18, 1, A24                    ; left cbp_chroma == 2
||              ADDAH  .D1   A19, A25, A18                  ; ctxIdxInc of the first chroma bin
; c31 t6: A28 landed
                EXTU   .S2   B27, 24, 24, B5                ; rLPS
||              AND    .L1   A16, A28, A19                  ; state after an MPS
||              AND    .D1   1, A28, A1                     ; valMPS
||              EXTU   .S1   A28, 16, 24, A25               ; state after an LPS
; c32 t7
                LDNW   .D1T1 *A3, A17                       ; the next stream bytes
||              SUB    .D2   B20, B5, B7                    ; rMPS
||              LMBD   .L2   1, B5, B0
||              SHL    .S1   A19, A26, A19
||              MV     .L1   A31, A22                       ; EM
||              MVKL   .S2   _dec_residual, B9
; c33 t8
                SHL    .S2   B7, B22, B25                   ; rMPS << bits
||              CMPLTU .L2   B7, B23, B30                   ; MPS renormalisation shift
||              SUB    .D2   B0, 23, B0                     ; LPS renormalisation shift
||              SHL    .S1   A25, A26, A25
||              OR     .D1   A9, A19, A19
; c34 t9
                CMPLTU .L2   B21, B25, B1                   ; MPS
||              SHL    .S2   B7, B30, B26                   ; range after an MPS
||              OR     .L1   A9, A25, A7
||              ADD    .S1   A24, A27, A21                  ; ctxIdxInc of the second chroma bin
; c35 t10
        [!B1]   SHL    .S2   B5, B0, B20                    ; range
||      [ B1]   MV     .D2   B26, B20
||              CMPEQ  .L2X  B1, A1, B2                     ; the bin
||      [ B1]   MV     .L1   A19, A7
||              MV     .D1   A22, A26                       ; SH of bin 2
; c36 t11
        [!B1]   SUB    .L2   B21, B25, B21                  ; low
||      [ B1]   SUB    .D2   B22, B30, B22                  ; bits
||              SHRU   .S2   B20, 3, B31
||              SHRU   .S1   A7, A26, A0
||              XOR    .L1X  A1, B1, A24                    ; !bin 1
; c37 t12: A17 landed
        [!B1]   SUB    .L2   B22, B0, B22
||              SWAP4  .L1   A17, A17
||              AND    .D2   B31, B24, B31                  ; q
||              EXTU   .S1   A0, 24, 24, A0
; ---------------------------------------------------------------- luma bin 2, t0 = c38
; c38 t13 / t0
                CMPGT  .L2   8, B22, B0                     ; refill
||      [ B2]   ADD    .S2   2, B18, B18                    ; cbp bit 1
||              SHL    .S1   A16, A26, A27
||              LDW    .D1T2 *+A20[A0], B19                 ; row (c43)
; c39 t14 / t1
        [ B0]   ADDK   .S2   16, B22
||      [ B0]   PACK2  .L2X  B21, A17, B21
||      [ B0]   ADD    .S1   A3, 2, A3
||              ANDN   .L1   A7, A27, A9
||              LDHU   .D1T1 *+A23[A0], A28                 ; transition (c44)
; c40 t2
                SHL    .S1   A24, 4, A31                    ; CN: SH of bin 3 if bin 2 is 1
||              MVKL   .S2   tail_none, B16
; c41 t3
                ADD    .L1   8, A31, A2                     ; CNK
||              ADDK   .S1   17, A18                        ; 77 - 60 + inc
||              MVKH   .S2   tail_none, B16
; c42 t4
                ADDK   .S1   21, A21                        ; 81 - 60 + inc
; c43 t5: B19 landed
                SHRU   .S2   B19, B31, B27
; c44 t6: A28 landed
                EXTU   .S2   B27, 24, 24, B5                ; rLPS
||              AND    .L1   A16, A28, A19                  ; state after an MPS
||              AND    .D1   1, A28, A1                     ; valMPS
||              EXTU   .S1   A28, 16, 24, A25               ; state after an LPS
; c45 t7
                LDNW   .D1T1 *A3, A17                       ; the next stream bytes
||              SUB    .D2   B20, B5, B7                    ; rMPS
||              LMBD   .L2   1, B5, B0
||              SHL    .S1   A19, A26, A19
||      [ A1]   MV     .L1   A31, A22
||              MVKH   .S2   _dec_residual, B9
; c46 t8
                SHL    .S2   B7, B22, B25                   ; rMPS << bits
||              CMPLTU .L2   B7, B23, B30                   ; MPS renormalisation shift
||              SUB    .D2   B0, 23, B0                     ; LPS renormalisation shift
||              SHL    .S1   A25, A26, A25
||              OR     .D1   A9, A19, A19
||      [!A1]   MV     .L1   A2, A22
; c47 t9
                CMPLTU .L2   B21, B25, B1                   ; MPS
||              SHL    .S2   B7, B30, B26                   ; range after an MPS
||              OR     .L1   A9, A25, A7
||              XOR    .S1   8, A22, A24
; c48 t10
        [!B1]   SHL    .S2   B5, B0, B20                    ; range
||      [ B1]   MV     .D2   B26, B20
||              CMPEQ  .L2X  B1, A1, B2                     ; the bin
||      [ B1]   MV     .L1   A19, A7
||      [ B1]   MV     .S1   A22, A26                       ; SH of bin 3
||      [!B1]   MV     .D1   A24, A26
; c49 t11
        [!B1]   SUB    .L2   B21, B25, B21                  ; low
||      [ B1]   SUB    .D2   B22, B30, B22                  ; bits
||              SHRU   .S2   B20, 3, B31
||              SHRU   .S1   A7, A26, A0
; c50 t12: A17 landed
        [!B1]   SUB    .L2   B22, B0, B22
||              SWAP4  .L1   A17, A17
||              AND    .D2   B31, B24, B31                  ; q
||              EXTU   .S1   A0, 24, 24, A0
; ---------------------------------------------------------------- luma bin 3, t0 = c51
; c51 t13 / t0
                CMPGT  .L2   8, B22, B0                     ; refill
||      [ B2]   ADD    .S2   4, B18, B18                    ; cbp bit 2
||              SHL    .S1   A16, A26, A27
||              LDW    .D1T2 *+A20[A0], B19                 ; row (c56)
; c52 t14 / t1
        [ B0]   ADDK   .S2   16, B22
||      [ B0]   PACK2  .L2X  B21, A17, B21
||      [ B0]   ADD    .S1   A3, 2, A3
||              ANDN   .L1   A7, A27, A9
||              LDHU   .D1T1 *+A23[A0], A28                 ; transition (c57)
; c53 t2
                LDBU   .D1T1 *+A5[A18], A0                  ; state of the first chroma bin's context (c58)
||              MVKL   .S1   _c64avc_parse_qp_rest, A24
; c54 t3
                MVKH   .S1   _c64avc_parse_qp_rest, A24
; c55 t4
                NOP
; c56 t5: B19 landed
                SHRU   .S2   B19, B31, B27
; c57 t6: A28 landed
                EXTU   .S2   B27, 24, 24, B5                ; rLPS
||              AND    .L1   A16, A28, A19                  ; state after an MPS
||              AND    .D1   1, A28, A1                     ; valMPS
||              EXTU   .S1   A28, 16, 24, A25               ; state after an LPS
; c58 t7: A0 landed
                LDNW   .D1T1 *A3, A17                       ; the next stream bytes
||              SUB    .D2   B20, B5, B7                    ; rMPS
||              LMBD   .L2   1, B5, B0
||              SHL    .S1   A19, A26, A19
; c59 t8
                SHL    .S2   B7, B22, B25                   ; rMPS << bits
||              CMPLTU .L2   B7, B23, B30                   ; MPS renormalisation shift
||              SUB    .D2   B0, 23, B0                     ; LPS renormalisation shift
||              SHL    .S1   A25, A26, A25
||              OR     .D1   A9, A19, A19
; c60 t9
                CMPLTU .L2   B21, B25, B1                   ; MPS
||              SHL    .S2   B7, B30, B26                   ; range after an MPS
||              OR     .L1   A9, A25, A7
||              LDW    .D1T2 *+A20[A0], B19                 ; row of the first chroma bin (c65)
; c61 t10
        [!B1]   SHL    .S2   B5, B0, B20                    ; range
||      [ B1]   MV     .D2   B26, B20
||              CMPEQ  .L2X  B1, A1, B2                     ; the bin
||      [ B1]   MV     .L1   A19, A7                        ; W is final
||              ADD    .D1   13, A5, A22                    ; &ctx[73]
; c62 t11
        [!B1]   SUB    .L2   B21, B25, B21                  ; low
||      [ B1]   SUB    .D2   B22, B30, B22                  ; bits
||              SHRU   .S2   B20, 3, B31
; c63 t12: A17 landed
        [!B1]   SUB    .L2   B22, B0, B22
||              SWAP4  .L1   A17, A17
||              AND    .D2   B31, B24, B31                  ; q
||              STNW   .D1T1 A7, *A22                       ; ctx[73..76]
; c64 t13
                CMPGT  .L2   8, B22, B0                     ; refill
||      [ B2]   ADD    .S2   8, B18, B18                    ; cbp bit 3: B18 = cbp_luma
||              LDHU   .D1T1 *+A23[A0], A28                 ; transition of the first chroma bin (c69)
; c65 t14: B19 landed
        [ B0]   ADDK   .S2   16, B22
||      [ B0]   PACK2  .L2X  B21, A17, B21
||      [ B0]   ADD    .S1   A3, 2, A3
||              LDBU   .D1T1 *+A5[A21], A0                  ; state of the second chroma bin's context (c70)
; ---------------------------------------------------------------- first chroma bin, t0 = c61
; c66 t5
                SHRU   .S2   B19, B31, B27
; c67 t6
                EXTU   .S2   B27, 24, 24, B5
; c68 t7
                LDNW   .D1T1 *A3, A17                       ; the next stream bytes
||              SUB    .D2   B20, B5, B7                    ; rMPS
||              LMBD   .L2   1, B5, B0
; c69 t8: A28 landed
                SHL    .S2   B7, B22, B25                   ; rMPS << bits
||              CMPLTU .L2   B7, B23, B30                   ; MPS renormalisation shift
||              SUB    .D2   B0, 23, B0                     ; LPS renormalisation shift
||              AND    .L1   A16, A28, A19                  ; state after an MPS
||              AND    .D1   1, A28, A1                     ; valMPS
||              EXTU   .S1   A28, 16, 24, A25               ; state after an LPS
; c70 t9: A0 landed
                CMPLTU .L2   B21, B25, B1                   ; MPS
||              SHL    .S2   B7, B30, B26                   ; range after an MPS
||              LDW    .D1T2 *+A20[A0], B19                 ; row of the second chroma bin (c75)
; c71 t10
        [!B1]   SHL    .S2   B5, B0, B20                    ; range
||      [ B1]   MV     .D2   B26, B20
||              CMPEQ  .L2X  B1, A1, B2                     ; the bin
||      [!B1]   MV     .L1   A25, A19
; c72 t11
        [!B1]   SUB    .L2   B21, B25, B21                  ; low
||      [ B1]   SUB    .D2   B22, B30, B22                  ; bits
||              SHRU   .S2   B20, 3, B31
||              STB    .D1T1 A19, *+A5[A18]
||      [!B2]   B      .S1   tail_j                         ; cbp_chroma = 0 (there at c78)
; c73 t12: A17 landed
        [!B1]   SUB    .L2   B22, B0, B22
||              SWAP4  .L1   A17, A17
||              AND    .D2   B31, B24, B31                  ; q
||              MV     .S1X  B2, A2
; c74 t13
                CMPGT  .L2   8, B22, B0                     ; refill
||              LDHU   .D1T1 *+A23[A0], A28                 ; transition of the second chroma bin (c79)
||              OR     .L1X  A2, B18, A2                    ; A2: the MB has residual
; c75 t14: B19 landed
        [ B0]   ADDK   .S2   16, B22
||      [ B0]   PACK2  .L2X  B21, A17, B21
||      [ B0]   ADD    .D1   A3, 2, A3
||              MV     .S1X  B18, A0
; ---------------------------------------------------------------- second chroma bin, t0 = c71
; c76 t5
                SHRU   .S2   B19, B31, B27
||      [ A0]   MV     .L1X  B8, A0                         ; A0: ctx - 60 of transform_size_8x8_flag, or 0
; c77 t6
                EXTU   .S2   B27, 24, 24, B5
; c78 t7 (from here on not when cbp_chroma = 0)
                LDNW   .D1T1 *A3, A17                       ; the next stream bytes
||              SUB    .D2   B20, B5, B7                    ; rMPS
||              LMBD   .L2   1, B5, B0
; c79 t8: A28 landed
                SHL    .S2   B7, B22, B25                   ; rMPS << bits
||              CMPLTU .L2   B7, B23, B30                   ; MPS renormalisation shift
||              SUB    .D2   B0, 23, B0                     ; LPS renormalisation shift
||              AND    .L1   A16, A28, A19                  ; state after an MPS
||              AND    .D1   1, A28, A1                     ; valMPS
||              EXTU   .S1   A28, 16, 24, A25               ; state after an LPS
; c80 t9
                CMPLTU .L2   B21, B25, B1                   ; MPS
||              SHL    .S2   B7, B30, B26                   ; range after an MPS
; c81 t10
        [!B1]   SHL    .S2   B5, B0, B20                    ; range
||      [ B1]   MV     .D2   B26, B20
||              CMPEQ  .L2X  B1, A1, B2                     ; the bin
||      [!B1]   MV     .L1   A25, A19
; c82 t11
        [!B1]   SUB    .L2   B21, B25, B21                  ; low
||      [ B1]   SUB    .D2   B22, B30, B22                  ; bits
||              SHRU   .S2   B20, 3, B31
||              STB    .D1T1 A19, *+A5[A21]
; c83 t12: A17 landed
        [!B1]   SUB    .L2   B22, B0, B22
||              SWAP4  .L1   A17, A17
||              AND    .D2   B31, B24, B31                  ; q
||              ADD    .S2   1, B2, B29                     ; cbp_chroma = 1 + bin
; c84 t13
                CMPGT  .L2   8, B22, B0                     ; refill
||              SHL    .S2   B29, 8, B29
; c85 t14
        [ B0]   ADDK   .S2   16, B22
||      [ B0]   PACK2  .L2X  B21, A17, B21
||      [ B0]   ADD    .S1   A3, 2, A3
||              OR     .D2   B18, B29, B18
; ---------------------------------------------------------------- mb_qp_delta's first bin; leave
; Here: the engine in registers, q, B28 / A30 / A29 of mb_qp_delta's context, B18 the cbp, A2 = the MB has
; residual, A0 = ctx - 60 of transform_size_8x8_flag when it is to be read, B9 = _dec_residual, A24 =
; _c64avc_parse_qp_rest, B16 = tail_none.
tail_j:
; j0
        [ A0]   B      .S1   tail_t8                        ; (there at j6)
||      [!A2]   B      .S2   B16                            ; no residual: tail_none (there at j6)
; j1 t5
                SHRU   .S2   B28, B31, B27
; j2 t6
                EXTU   .S2   B27, 24, 24, B5                ; rLPS
||              AND    .L1   A16, A30, A19                  ; state after an MPS
||              AND    .D1   1, A30, A1                     ; valMPS
||              EXTU   .S1   A30, 16, 24, A25               ; state after an LPS
||              LDW    .D2T1 *+B17[7], A22                  ; cabac.end (j7)
; j3 t7
                LDNW   .D1T1 *A3, A17                       ; the next stream bytes
||              SUB    .D2   B20, B5, B7                    ; rMPS
||              LMBD   .L2   1, B5, B0
; j4 t8
                SHL    .S2   B7, B22, B25                   ; rMPS << bits
||              CMPLTU .L2   B7, B23, B30                   ; MPS renormalisation shift
||              SUB    .D2   B0, 23, B0                     ; LPS renormalisation shift
; j5 t9
                CMPLTU .L2   B21, B25, B1                   ; MPS
||              SHL    .S2   B7, B30, B26                   ; range after an MPS
; j6 t10
        [!B1]   SHL    .S2   B5, B0, B20                    ; range
||      [ B1]   MV     .D2   B26, B20
||              CMPEQ  .L2X  B1, A1, B2                     ; the bin
||      [!B1]   MV     .L1   A25, A19
; j7 t11
        [!B1]   SUB    .L2   B21, B25, B21                  ; low
||      [ B1]   SUB    .D2   B22, B30, B22                  ; bits
||              STB    .D1T1 A19, *+A5[A29]
; j8 t12
        [!B1]   SUB    .L2   B22, B0, B22
||              SWAP4  .L1   A17, A17
||      [ B2]   MV     .S2X  A24, B9                        ; mb_qp_delta != 0: the rest in C
; j9 t13
                CMPGT  .L2   8, B22, B0                     ; refill
||              MVK    .S2   16, B25
; j10 t14
        [ B0]   ADD    .D2   B25, B22, B22
||      [ B0]   PACK2  .L2X  B21, A17, B21
||      [ B0]   ADD    .S1   A3, 2, A3
||              B      .S2   B9                             ; (there at j16)
; the engine back to dec->cabac (CAB_SAVE of c64avc_cabac.c)
; j11
                SUB    .L1   A3, A22, A0                    ; D = position - end
||              STW    .D2T2 B20, *+B17[3]                  ; range
||              MVK    .D1   0, A25
||              MVK    .S2   50, B27                        ; &cabac.pad[0] - &dec->cur_qp_y
; j12
                SHRU   .S1   A0, 31, A1                     ; still inside the buffer
||              MAX2   .L1   A0, A25, A27
||              STW    .D2T2 B21, *+B17[4]                  ; low
; j13
        [!A1]   MV     .S1   A22, A3                        ; ptr = min(position, end)
||              MIN2   .L1   A27, A16, A27                  ; pad[0] = clamp(D, 0, 255)
||              STW    .D1T2 B22, *-A5[23]                  ; bits_left
||              STB    .D2T1 A25, *-B17[1]                  ; dec->last_mb_qp_delta_nz = 0
; j14
                STW    .D1T1 A3, *-A5[22]                   ; ptr
||              STH    .D2T2 B18, *+B4[7]                   ; mb->cbp_luma, cbp_chroma
; j15
                STB    .D2T1 A27, *+B17[B27]                ; pad[0]

; ---------------------------------------------------------------- no residual: save, return the MB's status
tail_none:
; n0 (j6); cabac.end lands at j7
                LDW    .D2T1 *+B17[12], A24                 ; cabac.overflow in byte 1 (n5)
; n1
                SUB    .L1   A3, A22, A0
||              STW    .D2T2 B20, *+B17[3]
||              MVK    .D1   0, A25
||              MVK    .S2   50, B27
; n2
                SHRU   .S1   A0, 31, A1
||              MAX2   .L1   A0, A25, A27
||              STW    .D2T2 B21, *+B17[4]
; n3
        [!A1]   MV     .S1   A22, A3
||              MIN2   .L1   A27, A16, A27
||              STW    .D1T2 B22, *-A5[23]
||              STB    .D2T1 A25, *-B17[1]
; n4
                STW    .D1T1 A3, *-A5[22]
||              STH    .D2T2 B18, *+B4[7]
; n5
                STB    .D2T1 A27, *+B17[B27]
||              B      .S2   B3                             ; (there at n11)
; n6
                SHL    .S1   A27, 3, A27
; n7
                CMPGT  .L1X  A27, B22, A1                   ; pad[0] * 8 > bits_left
||              EXTU   .S1   A24, 16, 24, A4
; n8
                OR     .L1   A4, A1, A1                     ; cabac_consumed_past_end()
; n9
                MVK    .S1   0, A4                          ; C64AVC_OK
; n10
        [ A1]   MVK    .S1   -3, A4                         ; C64AVC_ERR_BITSTREAM

; ---------------------------------------------------------------- transform_size_8x8_flag, then back to tail_j
tail_t8:
; b0 (j6)
                LDBU   .D1T1 *+A5[A0], A19                  ; state (b5)
||              MV     .L1X  B4, A18
; b1
                ADDK   .S1   171, A18                       ; &mb->flags
; b2
                LDBU   .D1T1 *A18, A21                      ; (b7)
; b3, b4
                NOP    2
; b5: A19 landed
                LDW    .D1T2 *+A20[A19], B19                ; (b10)
; b6
                LDHU   .D1T1 *+A23[A19], A28                ; (b11)
; b7: A21 landed
                SET    .S1   A21, 5, 5, A27                 ; flags | MBF_8X8_DCT
; b8, b9
                NOP    2
; b10 t5: B19 landed
                SHRU   .S2   B19, B31, B27
; b11 t6: A28 landed
                EXTU   .S2   B27, 24, 24, B5                ; rLPS
||              AND    .L1   A16, A28, A19                  ; state after an MPS
||              AND    .D1   1, A28, A1                     ; valMPS
||              EXTU   .S1   A28, 16, 24, A25               ; state after an LPS
; b12 t7
                LDNW   .D1T1 *A3, A17                       ; the next stream bytes
||              SUB    .D2   B20, B5, B7                    ; rMPS
||              LMBD   .L2   1, B5, B0
; b13 t8
                SHL    .S2   B7, B22, B25                   ; rMPS << bits
||              CMPLTU .L2   B7, B23, B30                   ; MPS renormalisation shift
||              SUB    .D2   B0, 23, B0                     ; LPS renormalisation shift
; b14 t9
                CMPLTU .L2   B21, B25, B1                   ; MPS
||              SHL    .S2   B7, B30, B26                   ; range after an MPS
||              B      .S1   tail_j                         ; (there at b20)
; b15 t10
        [!B1]   SHL    .S2   B5, B0, B20                    ; range
||      [ B1]   MV     .D2   B26, B20
||              CMPEQ  .L2X  B1, A1, B2                     ; the bin
||      [!B1]   MV     .L1   A25, A19
; b16 t11
        [!B1]   SUB    .L2   B21, B25, B21                  ; low
||      [ B1]   SUB    .D2   B22, B30, B22                  ; bits
||              SHRU   .S2   B20, 3, B31
||              STB    .D1T1 A19, *+A5[A0]
||      [ B2]   MV     .L1   A27, A21
; b17 t12: A17 landed
        [!B1]   SUB    .L2   B22, B0, B22
||              SWAP4  .L1   A17, A17
||              AND    .D2   B31, B24, B31                  ; q
||              STB    .D1T1 A21, *A18                      ; mb->flags
||              MVK    .S1   0, A0
; b18 t13
                CMPGT  .L2   8, B22, B0                     ; refill
||              STB    .D2T2 B2, *+B4[13]                   ; mb->transform_8x8
; b19 t14
        [ B0]   ADDK   .S2   16, B22
||      [ B0]   PACK2  .L2X  B21, A17, B21
||      [ B0]   ADD    .S1   A3, 2, A3

; ---------------------------------------------------------------- I_16x16: mb_qp_delta only
tail_i16:
; i0 (c13): the setup ran to c12; B26 landed, B30 lands at c14
                CMPLTU .L1   0, A29, A29                    ; ctxIdxInc of mb_qp_delta's first bin
||              LDHU   .D2T2 *+B4[7], B18                   ; cbp_luma, cbp_chroma as mb_type gave them (i5)
||              MVK    .D1   0, A0                          ; no transform_size_8x8_flag
||              MVKL   .S2   _dec_residual, B9
||              MVK    .S1   1, A2                          ; the MB has residual
; i1
                LDBU   .D1T1 *+A5[A29], A19                 ; state (i6)
||              MVKH   .S2   _dec_residual, B9
||              MVKL   .S1   _c64avc_parse_qp_rest, A24
||              ADD    .L1   A3, A24, A3                    ; read position = ptr + pad[0]
; i2
                STB    .D2T2 B26, *+B4[16]                  ; mb->qp_y
||              SHRU   .S2   B30, 16, B25                   ; cur_qp_cb
||              MVKH   .S1   _c64avc_parse_qp_rest, A24
; i3
                STB    .D2T2 B25, *+B4[17]                  ; mb->qp_cb
||              SHRU   .S2   B30, 24, B30                   ; cur_qp_cr
; i4
                STB    .D2T2 B30, *+B4[18]                  ; mb->qp_cr
; i5
                NOP
; i6: A19 landed
                LDW    .D1T2 *+A20[A19], B28                ; (i11)
||              B      .S1   tail_j                         ; (there at i12)
; i7
                LDHU   .D1T1 *+A23[A19], A30                ; (i12)
; i8 .. i11
                NOP    4
