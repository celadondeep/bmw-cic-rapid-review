; c64avc_cabac_p.asm: a P macroblock that is not skipped, from mb_type to its motion vectors, hand-scheduled for
; the C64x.
;
;   int c64avc_parse_p_c64x(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na,
;                           [A4]               [B4]             [A6]
;                           const c64avc_mb_nb_t *nb, uint32_t mb_x, uint32_t mb_y)
;                           [B6]                      [A8]           [B8]
;
; Reached by a tail call from c64avc_parse_mb_cabac() (c64avc_cabac_mb.asm) when mb_skip_flag is 0, with the
; engine saved in dec->cabac. What c64avc_parse_mb_rest() (c64avc_cabac.c) does for P_L0_16x16, P_L0_L0_16x8 and
; P_L0_L0_8x16 with one reference picture:
;   block A (43 cycles): the three bins of the P mb_type prefix (ctxIdx 14, 15, 16 + bin 1; Table 9-36), decoded
;     from registers without storing anything, and the C / D neighbours of 8.4.1.3 for the MV grid. An intra
;     mb_type (bin 0 = 1), P_8x8 (0 0 1) or num_ref_idx_l0_active != 1 goes to c64avc_parse_mb_rest() with the
;     arguments as they came: it decodes the same bins again from the same engine state.
;   block B (to cycle 58): the engine and the three contexts saved (CAB_SAVE), mb->mb_type, a 256-byte frame,
;     then c64avc_mvp_grid_init_c64x(&grid, na, nb, tl, tr)
;   dgrid: c64avc_dec_part_mv_c64x(&dec->cabac, mb, &grid, na, nb, rwhr, slot | mb_type << 8, aux) for partition 0
;   dpart: the same for partition 1 (16x8, 8x16); then the tail call c64avc_parse_tail_c64x(dec, mb, na, nb, 0, t8)
;     with t8 = pps->transform_8x8_mode, or a partition's error returned.
; The partitions are mb_part_tab's in c64avc_cabac.c: rwhr = r0 | w4 << 8 | h4 << 16 (ref_idx 0): 16x16 0x040400;
; 16x8 0x020400, 0x020408; 8x16 0x040200, 0x040202.
;
; Frame (blocks B..dpart): +8..+207 the grid (mvp_grid_t), +208 A11:A10, +216 A13:A12, +224 A15:A14,
; +232 B11:B10, +240 B13:B12, +256 the return address (the caller's *B15, free under the ABI). Across the calls:
; A10 slot | mb_type << 8, A11 dec, A12 na, A13 nb, A14 t8, A15 rwhr of partition 0, B10 aux (c64avc_res_k.aux),
; B11 mb, B12 &grid, B13 rwhr of partition 1 or 0.
;
; Interrupts: GIE stays on; no load or multiply has a destination read for its old value or written by another
; op while in flight, so an interrupt letting results land early changes nothing. Every side effect from the
; fallback branch on is predicated [!A0], and no load or multiply is issued in its delay slots, so the fallback
; reaches c64avc_parse_mb_rest() with nothing changed. No load lands in a callee except, on the tail call, the
; restores of A15:A14, B11:B10 (cycle 1 of c64avc_parse_tail_c64x) and B13:B12 (cycle 2), registers that function
; does not touch (it uses caller-saved registers only). B15 is restored in a delay slot, after the last frame load.
;
; Offsets (compile-time assertions parse_p_layout_check in c64avc_cabac.c):
;   c64avc_dec_t: top_mb 10244 (48-byte entries, slice_id 44), cur_qp_y 14184 (P1), cur_slice_id 14186,
;     cur_mb_w 14190, cabac 14196 (range 0, low 4, bits_left 8, ptr 12, end 16, overflow 37, pad[0] 38, ctx 40),
;     dpb.ref_list_l0 14936, pps (a pointer) 14988, active_pps 14993, sh.num_ref_idx_l0_active 15016
;   c64avc_pps_t: 242 bytes, transform_8x8_mode 15;  c64avc_mb_t: mb_type 6
; Plain DM642 C64x (-mv6400), COFF ABI, 0 B14 references, 0 SPLOOP.

        .global _c64avc_parse_p_c64x
        .global _c64avc_parse_mb_rest
        .global _c64avc_mvp_grid_init_c64x
        .global _c64avc_dec_part_mv_c64x
        .global _c64avc_parse_tail_c64x
        .global _c64avc_cab_row
        .global _c64avc_cab_tr
        .global _c64avc_res_k

        .sect   ".c64avc_hot:_c64avc_parse_p_c64x"
_c64avc_parse_p_c64x:
          MVK     .S2    14236,B17                  ; c1
||        MV      .L2X   A4,B16                     ; c1
||        MV      .L1    A4,A9                      ; c1
||        ADDAH   .D1    A8,A8,A7                   ; c1: 3 * mb_x
||        MVKL    .S1    _c64avc_cab_row,A20        ; c1

          ADD     .L2X   A4,B17,B17                 ; c2: &dec->cabac.ctx[0]
||        ADDK    .S2    14184,B16                  ; c2: P1 = dec + 14184
||        MV      .L1    A4,A5                      ; c2
||        MVKH    .S1    _c64avc_cab_row,A20        ; c2

          MVKL    .S1    _c64avc_cab_tr,A23         ; c3
||        LDBU    .D2T1  *+B17[14],A18              ; c3: state of ctxIdx 14 (bin 0)
||        MVK     .S2    24,B24                     ; c3
||        CMPLT   .L1X   0,B8,A16                   ; c3: mb_y > 0

          MVKH    .S1    _c64avc_cab_tr,A23         ; c4
||        LDW     .D2T2  *+B16[3],B20               ; c4: range
||        MVK     .S2    256,B23                    ; c4

          ADDK    .S1    10244,A9                   ; c5: &dec->top_mb[0]
||        LDW     .D2T1  *+B16[12],A24              ; c5: overflow, pad[0] in bytes 1, 2

          SHL     .S1    A7,4,A7                    ; c6: 48 * mb_x
||        LDBU    .D2T1  *+B17[15],A19              ; c6: 15 (bin 1)

          ADDK    .S1    14988,A5                   ; c7: P2 = dec + 14988
||        ADD     .L1    A9,A7,A9                   ; c7: PT = &dec->top_mb[mb_x]
||        LDW     .D2T2  *+B16[5],B22               ; c7: bits_left

          LDW     .D2T1  *+B16[6],A3                ; c8: ptr
||        LDW     .D1T2  *+A20[A18],B25             ; c8: row and transition of each context

          LDW     .D2T2  *+B16[4],B21               ; c9: low
||        LDHU    .D1T1  *+A23[A18],A26             ; c9
||        SHRU    .S2    B20,3,B31                  ; c9

          ADDAH   .D1    A9,24,A22                  ; c10: TR = PT + 48
||        LDBU    .D2T1  *+B17[16],A21              ; c10: 16 (bin 2 after a 0)
||        EXTU    .S1    A24,8,24,A24               ; c10: pad[0]
||        AND     .L2    B31,B24,B31                ; c10: q

          LDBU    .D2T1  *+B17[17],A25              ; c11: 17 (bin 2 after a 1)
||        LDW     .D1T2  *+A20[A19],B26             ; c11

          LDW     .D2T2  *+B16[7],B28               ; c12: end
||        LDHU    .D1T1  *+A23[A19],A27             ; c12

          SUBAH   .D1    A9,24,A7                   ; c13: TL = PT - 48
||        LDHU    .D2T1  *+B16[1],A30               ; c13: cur_slice_id
||        ADD     .L1    A3,A24,A3                  ; c13: read position = ptr + pad[0]
||        SHRU    .S2    B25,B31,B5                 ; c13: row >> q

          LDHU    .D2T1  *+B16[3],A31               ; c14: cur_mb_w
||        EXTU    .S2    B5,24,24,B5                ; c14: rLPS
||        AND     .L1    1,A26,A24                  ; c14: valMPS

          LDNW    .D1T1  *A3,A17                    ; c15: the next stream bytes
||        SUB     .L2    B20,B5,B7                  ; c15: rMPS
||        MVK     .S2    255,B25                    ; c15

          LDW     .D1T2  *+A20[A21],B19             ; c16
||        LMBD    .L2    1,B5,B0                    ; c16
||        SHL     .S2    B7,B22,B16                 ; c16: rMPS << bits

          LDW     .D1T2  *+A20[A25],B27             ; c17
||        CMPLTU  .L2    B7,B23,B17                 ; c17: MPS renormalisation shift
||        SUB     .D2    B0,23,B0                   ; c17: LPS renormalisation shift

          LDBU    .D1T1  *+A5[28],A0                ; c18: sh.num_ref_idx_l0_active
||        EXTU    .S1    A26,16,24,A5               ; c18: state after an LPS
||        CMPLTU  .L2    B21,B16,B1                 ; c18: MPS
||        SHL     .S2    B7,B17,B18                 ; c18: range after an MPS

          LDHU    .D1T1  *-A9[2],A2                 ; c19: top-left MB's slice_id
||        EXTU    .S1    A26,24,24,A9               ; c19: state after an MPS
|| [!B1]  SHL     .S2    B5,B0,B20                  ; c19: range
|| [B1]   MV      .L2    B18,B20                    ; c19
|| [!B1]  MV      .L1    A5,A18                     ; c19
|| [B1]   SUB     .D2    B22,B17,B22                ; c19: bits

          LDHU    .D1T1  *+A23[A21],A28             ; c20
|| [B1]   MV      .S1    A9,A18                     ; c20: the context's new state
|| [!B1]  SUB     .D2    B21,B16,B21                ; c20: low
||        SHRU    .S2    B20,3,B31                  ; c20
|| [!B1]  SUB     .L2    B22,B0,B22                 ; c20
||        SWAP4   .L1    A17,A17                    ; c20

          LDHU    .D1T1  *+A23[A25],A29             ; c21
||        AND     .L2    B31,B24,B31                ; c21: q
||        EXTU    .S1    A27,24,24,A9               ; c21: state after an MPS

          LDHU    .D1T1  *+A22[22],A1               ; c22: top-right MB's slice_id
||        CMPGT   .L2    8,B22,B0                   ; c22: refill
||        SHRU    .S2    B26,B31,B5                 ; c22: row >> q
||        EXTU    .S1    A27,16,24,A5               ; c22: state after an LPS

   [B0]   PACK2   .L2X   B21,A17,B21                ; c23
|| [B0]   ADD     .L1    A3,2,A3                    ; c23
||        EXTU    .S2    B5,24,24,B5                ; c23: rLPS

          CMPEQ   .L1    1,A0,A0                    ; c24: one reference (else the C version)
|| [B0]   ADDK    .S2    16,B22                     ; c24
||        LDNW    .D1T1  *A3,A17                    ; c24: the next stream bytes
||        SUB     .L2    B20,B5,B7                  ; c24: rMPS

          LMBD    .L2    1,B5,B0                    ; c25
||        SHL     .S2    B7,B22,B16                 ; c25: rMPS << bits
||        XOR     .L1    1,A0,A0                    ; c25: several references

          CMPEQ   .L1    A2,A30,A2                  ; c26: top-left in the slice
||        CMPLTU  .L2    B7,B23,B17                 ; c26: MPS renormalisation shift
||        SUB     .D2    B0,23,B0                   ; c26: LPS renormalisation shift

          AND     .S1    A2,A16,A2                  ; c27
||        CMPEQ   .L2X   B1,A24,B9                  ; c27: the bin
||        AND     .L1    1,A27,A24                  ; c27: valMPS
||        SHL     .S2    B7,B17,B18                 ; c27: range after an MPS

          CMPEQ   .L1    A1,A30,A1                  ; c28: top-right in the slice
||        ADD     .S1    1,A8,A30                   ; c28: mb_x + 1
||        CMPLTU  .L2    B21,B16,B1                 ; c28: MPS

   [!B1]  SHL     .S2    B5,B0,B20                  ; c29: range
|| [B1]   MV      .L2    B18,B20                    ; c29
|| [B1]   MV      .S1    A9,A19                     ; c29: the context's new state
|| [!B1]  MV      .D1    A5,A19                     ; c29
|| [B1]   SUB     .D2    B22,B17,B22                ; c29: bits
||        SWAP4   .L1    A17,A17                    ; c29

          AND     .L1    A1,A16,A1                  ; c30
||        CMPEQ   .L2X   B1,A24,B2                  ; c30: the bin
||        SHRU    .S2    B20,3,B31                  ; c30
|| [!B1]  SUB     .D2    B22,B0,B22                 ; c30
||        MVK     .S1    14988,A16                  ; c30

   [!B1]  SUB     .D2    B21,B16,B21                ; c31: low
||        AND     .L2    B31,B24,B31                ; c31: q
|| [B2]   MV      .S2    B27,B19                    ; c31: bin 2's context: 17 after a 1, else 16
|| [B2]   MV      .L1    A29,A28                    ; c31
||        ADD     .S1    A4,A16,A16                 ; c31

          CMPGT   .L2    8,B22,B0                   ; c32: refill
||        SHRU    .S2    B19,B31,B5                 ; c32: row >> q
||        EXTU    .S1    A28,24,24,A9               ; c32: state after an MPS
||        AND     .L1    1,A28,A24                  ; c32: valMPS
||        MV      .D2    B28,B27                    ; c32

   [B0]   PACK2   .L2X   B21,A17,B21                ; c33
|| [B0]   ADD     .L1    A3,2,A3                    ; c33
||        EXTU    .S2    B5,24,24,B5                ; c33: rLPS
||        EXTU    .S1    A28,16,24,A5               ; c33: state after an LPS

          CMPLT   .L1    A30,A31,A30                ; c34: mb_x + 1 < cur_mb_w
|| [B0]   ADDK    .S2    16,B22                     ; c34
||        LDNW    .D1T1  *A3,A17                    ; c34: the next stream bytes
||        SUB     .L2    B20,B5,B7                  ; c34: rMPS

          AND     .L1    A1,A30,A1                  ; c35
||        LMBD    .L2    1,B5,B0                    ; c35
||        SHL     .S2    B7,B22,B16                 ; c35: rMPS << bits

          NEG     .L1    A1,A1                      ; c36
||        SUB     .D2    B0,23,B0                   ; c36: LPS renormalisation shift
||        CMPLTU  .L2    B21,B16,B1                 ; c36: MPS

          AND     .L1    A22,A1,A22                 ; c37: tr or 0
||        CMPEQ   .L2X   B1,A24,B29                 ; c37: the bin
|| [B1]   MV      .D1    A9,A21                     ; c37: the context's new state
|| [!B1]  SUB     .D2    B21,B16,B21                ; c37: low
|| [!B1]  SUB     .S2    B22,B0,B22                 ; c37
||        MVK     .S1    14936,A1                   ; c37

   [!B1]  SHL     .S2    B5,B0,B20                  ; c38: range
|| [!B1]  MV      .D1    A5,A21                     ; c38
||        ANDN    .L2    B29,B2,B30                 ; c38: P_8x8
||        ADD     .L1    A4,A1,A1                   ; c38
||        MVK     .S1    242,A24                    ; c38

          SWAP4   .L1    A17,A17                    ; c39
||        OR      .L2    B30,B9,B30                 ; c39
||        ANDN    .S2    B2,B29,B9                  ; c39: P_8x16
||        MVK     .S1    14236,A9                   ; c39

          CMPLT   .L1    0,A8,A31                   ; c40: mb_x > 0
||        CMPLTU  .L2    B7,B23,B17                 ; c40: MPS renormalisation shift
||        ADD     .S2    B2,B9,B5                   ; c40: b1 + P_8x16
||        ADD     .S1    A4,A9,A9                   ; c40: the same on the A side

          AND     .S1    A2,A31,A2                  ; c41
||        SHL     .S2    B7,B17,B18                 ; c41: range after an MPS
|| [B1]   SUB     .L2    B22,B17,B22                ; c41: bits
||        OR      .L1X   A0,B30,A0                  ; c41: A0: the C version
||        AND     .D2    B2,B29,B30                 ; c41: P_16x8

          NEG     .L1    A2,A2                      ; c42
|| [B1]   MV      .D2    B18,B20                    ; c42
||        CMPGT   .L2    8,B22,B0                   ; c42: refill
|| [A0]   B       .S1    _c64avc_parse_mb_rest      ; c42
||        MVKL    .S2    0x040400,B7                ; c42
|| [!A0]  LDBU    .D1T1  *A1,A1                     ; c42: dpb.ref_list_l0[0]

          AND     .S1    A7,A2,A7                   ; c43: tl or 0
|| [B0]   PACK2   .L2X   B21,A17,B21                ; c43
|| [B0]   ADD     .L1    A3,2,A3                    ; c43
||        ADD     .D2    5,B5,B5                    ; c43: mb_type
||        MVKH    .S2    0x040400,B7                ; c43: 16x16
|| [!A0]  LDW     .D1T1  *A16,A17                   ; c43: pps

          SHL     .S2    B30,17,B18                 ; c44: P_16x8: h4 = 2
||        ADD     .L1X   A9,B2,A5                   ; c44: bin 2's context: 16 + b1
|| [!A0]  STB     .D2T2  B5,*+B4[6]                 ; c44: mb->mb_type
|| [!A0]  LDB     .D1T1  *+A16[5],A16               ; c44: active_pps
|| [!A0]  MV      .S1    A22,A8                     ; c44

          SHL     .S2    B9,9,B19                   ; c45: P_8x16: w4 = 2
||        SUB     .L2    B7,B18,B7                  ; c45
|| [!A0]  MPY     .M2    6,B30,B18                  ; c45
|| [!A0]  STB     .D1T1  A18,*+A9[14]               ; c45: the three contexts

   [!A0]  ADDK    .S2    -256,B15                   ; c46
||        SUB     .D2    B7,B19,B7                  ; c46: rwhr of partition 0
||        SUB     .L2X   A3,B28,B26                 ; c46: D = bp - end
|| [!A0]  STB     .D1T1  A19,*+A9[15]               ; c46

   [B0]   ADDK    .S2    16,B22                     ; c47
|| [!A0]  STW     .D2T2  B3,*+B15[64]               ; c47
||        ADD     .L2    2,B18,B18                  ; c47: r0 of partition 1: 8 (16x8) or 2 (8x16)
|| [!A0]  STB     .D1T1  A21,*+A5[16]               ; c47

          MV      .L1X   B15,A2                     ; c48
|| [!A0]  STDW    .D2T2  B11:B10,*+B15[29]          ; c48
||        ADD     .S2    B7,B18,B18                 ; c48
||        CMPLT   .L2    B26,B23,B0                 ; c48: D < 256

   [!A0]  STDW    .D1T1  A15:A14,*+A2[28]           ; c49
|| [!A0]  STDW    .D2T2  B13:B12,*+B15[30]          ; c49
||        NEG     .L2    B2,B19                     ; c49
|| [B0]   MV      .S2    B26,B25                    ; c49
|| [!A0]  MPY     .M1    A16,A24,A16                ; c49
|| [!A0]  MV      .L1X   B7,A15                     ; c49

   [!A0]  STDW    .D1T1  A11:A10,*+A2[26]           ; c50
||        AND     .D2    B18,B19,B18                ; c50: rwhr of partition 1, or 0
||        CMPGT   .L2    0,B26,B1                   ; c50: inside the buffer
||        MVK     .S2    14236,B16                  ; c50
|| [!A0]  MV      .L1    A4,A11                     ; c50

   [!A0]  STDW    .D1T1  A13:A12,*+A2[27]           ; c51
|| [B1]   MV      .L2X   A3,B27                     ; c51: ptr = min(bp, end)
|| [B1]   MVK     .D2    0,B25                      ; c51: pad[0] = clamp(D, 0, 255)
||        ADD     .L1    A17,A16,A17                ; c51
|| [!A0]  SHL     .S2    B5,8,B5                    ; c51
|| [!A0]  MV      .S1    A6,A12                     ; c51

          SHRU    .S2    B20,3,B31                  ; c52
||        ADD     .L2X   A4,B16,B16                 ; c52: &dec->cabac.ctx[0] (B16, B17 were the decisions' temporaries)
|| [!A0]  LDBU    .D1T1  *+A17[15],A14              ; c52: pps->transform_8x8_mode
|| [!A0]  MV      .D2    B4,B11                     ; c52
|| [!A0]  MV      .L1X   B6,A13                     ; c52
|| [!A0]  ADD     .S1    8,A2,A4                    ; c52

          AND     .L2    B31,B24,B31                ; c53: q
|| [!A0]  STW     .D2T2  B20,*-B16[10]              ; c53: range
|| [!A0]  ADD     .L1X   A1,B5,A10                  ; c53: slot | mb_type << 8
|| [!A0]  MVKL    .S2    _c64avc_res_k + 96,B10     ; c53
|| [!A0]  B       .S1    _c64avc_mvp_grid_init_c64x ; c53

   [!A0]  STW     .D2T2  B21,*-B16[9]               ; c54: low
|| [!A0]  MV      .L2    B18,B13                    ; c54
|| [!A0]  MVKL    .S2    dgrid,B3                   ; c54

   [!A0]  STW     .D2T2  B22,*-B16[8]               ; c55: bits_left
|| [!A0]  MVKH    .S2    _c64avc_res_k + 96,B10     ; c55
|| [!A0]  ADD     .L2    8,B15,B12                  ; c55: &grid

   [!A0]  STW     .D2T2  B27,*-B16[7]               ; c56: ptr
|| [!A0]  MV      .L2X   A6,B4                      ; c56
|| [!A0]  MV      .L1X   B6,A6                      ; c56
|| [!A0]  MVKH    .S2    dgrid,B3                   ; c56

   [!A0]  STB     .D2T2  B25,*-B16[2]               ; c57: pad[0]
|| [!A0]  MV      .L2X   A7,B6                      ; c57

          NOP             1                         ; c58..c58: the branch delay slots

; ---------------------------------------------------------------- partition 0
dgrid:
          B       .S1    _c64avc_dec_part_mv_c64x   ; c1
||        MV      .L1    A11,A4                     ; c1
||        MV      .L2    B11,B4                     ; c1
||        MV      .D1    A13,A8                     ; c1
||        MVKL    .S2    dpart,B3                   ; c1

          ADDK    .S1    14196,A4                   ; c2
||        MV      .L1X   B12,A6                     ; c2
||        MV      .L2X   A12,B6                     ; c2
||        MVKH    .S2    dpart,B3                   ; c2

          MV      .L2X   A15,B8                     ; c3

          NOP             3                         ; c4..c6: the branch delay slots

; ---------------------------------------------------------------- partition 1, or the end
dpart:
          MV      .S1    A4,A1                      ; c1: status
||        CMPEQ   .L1    0,A4,A2                    ; c1
||        CMPEQ   .L2X   0,A4,B1                    ; c1
||        MV      .S2    B13,B0                     ; c1: partition 1 exists
||        LDW     .D2T2  *+B15[64],B9               ; c1: the caller's return address

   [B0]   MVK     .L2    0,B1                       ; c2: B1: done
|| [!B0]  MVK     .L1    0,A2                       ; c2: A2: partition 1 follows
||        MV      .S2    B11,B4                     ; c2

   [A2]   MVKL    .S2    dpart,B3                   ; c3
|| [A2]   MV      .L1    A11,A4                     ; c3
|| [!A2]  MV      .D1    A11,A4                     ; c3
|| [!A2]  MV      .L2X   A13,B6                     ; c3
|| [!A2]  LDDW    .D2T1  *+B15[26],A11:A10          ; c3
|| [B1]   B       .S1    _c64avc_parse_tail_c64x    ; c3

          MV      .L1X   B15,A3                     ; c4
|| [A2]   MVKH    .S2    dpart,B3                   ; c4
|| [!A2]  MV      .D1    A12,A6                     ; c4
|| [!A2]  MV      .L2X   A14,B8                     ; c4
|| [!A2]  LDDW    .D2T1  *+B15[27],A13:A12          ; c4
|| [A2]   B       .S1    _c64avc_dec_part_mv_c64x   ; c4

   [A2]   ADDK    .S1    14196,A4                   ; c5
|| [A2]   MV      .L1X   B12,A6                     ; c5
|| [A2]   MV      .L2X   A12,B6                     ; c5
|| [A2]   MV      .S2    B13,B8                     ; c5
|| [!A2]  LDDW    .D2T1  *+B15[28],A15:A14          ; c5
|| [!A2]  LDDW    .D1T2  *+A3[29],B11:B10           ; c5

   [!A2]  MV      .L2    B9,B3                      ; c6
|| [A1]   MV      .L1    A1,A4                      ; c6
|| [A2]   MV      .S1    A13,A8                     ; c6
|| [A2]   MVK     .D2    0,B13                      ; c6
|| [!A2]  LDDW    .D1T2  *+A3[30],B13:B12           ; c6
|| [A1]   B       .S2    B9                         ; c6

   [!A2]  MVK     .L1    0,A8                       ; c7
|| [!A2]  ADDK    .S2    256,B15                    ; c7

          NOP             4                         ; c8..c11: the branch delay slots
        .end
