; c64avc_cabac_resw.asm: dec_residual() of c64avc_cabac.c on the DSP, hand-scheduled for the C64x: everything of
; it but the block loop, which is c64avc_res_c64x() (c64avc_cabac_res.asm).
;
;   int dec_residual(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb,
;                    [A4]               [B4]             [A6]                      [B6]
;                    int cur_intra)
;                    [A8]
;
; Reached by a tail call from c64avc_parse_tail_c64x() (c64avc_cabac_tail.asm) or a call from
; c64avc_parse_qp_rest() (C), with the engine saved in dec->cabac and mb's cbp / QPs set:
;   prologue (20 cycles): need, the blocks to decode (bit j = res_blk[j]); the neighbour borders of the two
;     coded_block_flag grids g[0], g[1] (9.3.3.1.1.9: a missing neighbour counts as coded in an intra MB, not
;     coded otherwise; I_PCM coded; P_Skip not coded); then c64avc_res_c64x(&dec->cabac, mb, need, g, tab, pos, aux)
;   epilogue (11 cycles, at dres_ret): mb->cbf_y, nz_y, cbf_cb, cbf_cr, cbf_dc from the grids, and the status:
;     the block loop's error, else C64AVC_ERR_BITSTREAM when the data ran out (cabac_consumed_past_end())
;
; Neighbour borders, from E = the neighbour's word at +36 (cbf_y_edge, cbf_uv_edge, -, cbf_dc), or -1 (I_PCM),
; 0 (P_Skip), -cur_intra (no neighbour). The bits are put in place by multiplies whose partial products never
; overlap (no carries), then masked:
;   g[0] = upper cbf_y_edge << 1 | ((E_left & 15) * 0x8888 & 0x42108) << 2   (luma flag i at 5 i + 5)
;   g[1]: Cb, Cr from E_left's bits 8..11 (* 0x28, * 0x5000, mask 0x9048) and E_upper's (bits 8, 9 doubled; 10, 11
;     as they are); the DC flags (E's bits 24..26) * 0x92 & 0x222 (left) and * 0x49 & 0x111 (upper), << 19.
; Constants: c64avc_res_k (c64avc_cabac.c, which checks its layout and every offset below at compile time).
;
; Frame: 96 bytes. +4 the caller's A10, +8 g[0], +12 g[1], +20 cabac.overflow (the block loop does not change it),
; +32..+95 pos[64], +96 (the caller's *B15, which the ABI leaves free) the return address. *B15 itself is not used
; (an interrupt's context goes there).
;
; c64avc_res_c64x() returns to dres_ret with, besides its status in A4: B27 = mb, B28 = g[0], B29 = g[1] (as it
; stored them), A6 = cabac.pad[0], B4 = cabac.bits_left (as it saved them). c64avc_cabac_res.asm keeps these.
;
; Interrupts: GIE stays on. No load or multiply has a destination that is read for its old value or written by
; anything else while it is in flight, so an interrupt (which lets results land early) changes nothing. B15 is
; restored in the return's delay slots, after the last frame load.
; No cross-path read of a register written the cycle before (SPRU732J 3.7.4). Offsets: c64avc_mb_t mb_type 6,
; transform_8x8 13, cbp_luma 14, cbp_chroma 15, cbf_y 164, nz_y 166, cbf_cb 168, cbf_cr 169, cbf_dc 170;
; c64avc_mb_nb_t +36 the edge flags, flags 40 (MBF_SKIP 1, MBF_I_PCM 8); c64avc_dec_t cabac 14196;
; c64avc_cabac_t overflow 37. Plain DM642 C64x (-mv6400), COFF ABI, 0 B14 references, 0 SPLOOP.

        .global _dec_residual
        .global _c64avc_res_c64x
        .global _c64avc_res_k

        .sect   ".c64avc_hot:_dec_residual"
_dec_residual:
          STW     .D2T2  B3,*B15--[24]              ; c1: frame of 96 bytes; the return address at its top
||        MV      .L1    A6,A1                      ; c1: a left MB
||        MV      .L2    B6,B1                      ; c1: an upper MB
||        MVK     .S1    0,A16                      ; c1: without a left MB: flags 0 and
||        MVK     .S2    0,B16                      ; c1

          NEG     .L1    A8,A17                     ; c2: its coded flags all 1 in an intra MB, 0 otherwise (9.3.3.1.1.9)
||        NEG     .L2X   A8,B17                     ; c2: the same without an upper MB
|| [A1]   LDW     .D1T1  *+A6[10],A16               ; c2: left flags
|| [B1]   LDW     .D2T2  *+B6[10],B16               ; c2
||        MVKL    .S1    _c64avc_res_k,A7           ; c2
||        MVK     .S2    73,B21                     ; c2: 0x49

   [A1]   LDW     .D1T1  *+A6[9],A17                ; c3: left cbf_y_edge, cbf_uv_edge, -, cbf_dc
|| [B1]   LDW     .D2T2  *+B6[9],B17                ; c3: upper
||        MV      .L1X   B15,A9                     ; c3: the frame
||        ADDK    .S1    14196,A4                   ; c3: &dec->cabac
||        MVK     .S2    273,B23                    ; c3: 0x111

          LDW     .D2T2  *+B4[3],B18                ; c4: mb: transform_8x8 in byte 1, cbp_luma in 2, cbp_chroma in 3
||        MVKH    .S1    _c64avc_res_k,A7           ; c4
||        ADDAW   .D1    A4,9,A5                    ; c4: &dec->cabac + 36
||        ADD     .L2    8,B15,B6                   ; c4: g
||        MVK     .S2    3072,B26                   ; c4: 0xc00

          MVKL    .S2    dres_ret,B3                ; c5
||        LDBU    .D1T1  *+A5[1],A3                 ; c5: cabac.overflow (not changed by the block loop)
||        MVK     .S1    146,A24                    ; c5: 0x92
||        LDBU    .D2T2  *+B4[13],B1                ; c5: transform_8x8

          MVKH    .S2    dres_ret,B3                ; c6
||        LDW     .D1T2  *+A7[3],B28                ; c6: 0x42108
||        ADDAW   .D2    B15,8,B8                   ; c6: pos
||        MVK     .S1    546,A27                    ; c6: 0x222
||        MV      .L2X   A7,B7                      ; c6

          LDW     .D1T1  *+A7[4],A8                 ; c7: res_blk[0]
||        AND     .L1    1,A16,A0                   ; c7: left MB is P_Skip
||        AND     .S1    8,A16,A2                   ; c7: left MB is I_PCM
||        AND     .L2    1,B16,B2                   ; c7
||        AND     .S2    8,B16,B0                   ; c7

          MVK     .S1    40,A21                     ; c8: 0x28
|| [A0]   MVK     .L1    0,A17                      ; c8
|| [B2]   MVK     .L2    0,B17                      ; c8
||        LDBU    .D2T1  *+B4[6],A16                ; c8: mb_type

          STW     .D1T1  A10,*+A9[1]                ; c9
||        MVK     .S1    20480,A22                  ; c9: 0x5000
|| [A2]   MVK     .L1    -1,A17                     ; c9
|| [B0]   MVK     .L2    -1,B17                     ; c9
||        EXTU    .S2    B18,8,24,B30               ; c9: cbp_luma

          STW     .D1T1  A3,*+A9[5]                 ; c10
||        EXTU    .S1    A17,5,29,A23               ; c10: left cbf_dc
||        AND     .L1    15,A17,A18                 ; c10: left cbf_y_edge
||        EXTU    .S2    B17,5,29,B20               ; c10: upper cbf_dc
||        AND     .L2    B17,B26,B27                ; c10: Cr, already at bits 10 and 11

          ADDAW   .D1    A7,24,A10                  ; c11: aux
||        EXTU    .S1    A17,22,30,A26              ; c11: left cbf_uv_edge: Cb
||        MPYU    .M1    A23,A24,A25                ; c11: DC flag i at 4 i + 1
||        MPYU    .M2    B20,B21,B22                ; c11: DC flag i at 4 i
||        SHRU    .S2    B18,24,B31                 ; c11: cbp_chroma

          EXTU    .S1    A17,20,30,A28              ; c12: Cr
||        MPYU    .M1    A26,A21,A29                ; c12: Cb flags at 3 and 6
||        SHL     .S2    B30,17,B18                 ; c12: with transform_size_8x8_flag: the four 8x8 blocks
||        ADD     .L2    8,B30,B30                  ; c12
||        LDW     .D2T2  *+B7[B31],B9               ; c12: the chroma blocks

          MVK     .S1    -30584,A19                 ; c13: 0x8888
||        MPYU    .M1    A28,A22,A30                ; c13: Cr flags at 12 and 15
||        AND     .L1    A25,A27,A5                 ; c13
||        EXTU    .S2    B17,22,30,B25              ; c13: upper cbf_uv_edge: Cb
||        AND     .L2    B22,B23,B24                ; c13
||        LDW     .D2T2  *+B7[B30],B5               ; c13: the luma 4x4 blocks

          MVK     .S1    -28600,A31                 ; c14: 0x9048
||        MPYU    .M1    A18,A19,A20                ; c14: luma flag i at 5 i + 3
||        EXTU    .S2    B17,28,27,B19              ; c14: upper cbf_y_edge at bits 1..4
||        ADD     .L2    B25,B25,B25                ; c14: Cb at bits 1 and 2
||        CMPEQ   .L1    2,A16,A1                   ; c14: I_16x16

          OR      .L1    A29,A30,A3                 ; c15
||        OR      .S2    B25,B27,B27                ; c15
||        OR      .L2X   B24,A5,B24                 ; c15: the DC grids' borders
||        B       .S1    _c64avc_res_c64x           ; c15

          AND     .L1    A3,A31,A3                  ; c16
||        SHL     .S2    B24,19,B24                 ; c16
|| [A1]   ADDK    .S1    620,A8                     ; c16: res_blk[1]

          OR      .L2    B24,B27,B24                ; c17
||        AND     .S2X   B28,A20,B29                ; c17

          OR      .S2X   B24,A3,B24                 ; c18: g1
||        ADDAW   .D2    B19,B29,B29                ; c18: g0
||        ADD     .L1X   A1,B9,A6                   ; c18: I_16x16's DC block, the chroma blocks
|| [B1]   MV      .L2    B18,B5                     ; c18

          STW     .D2T2  B29,*+B15[2]               ; c19

          STW     .D2T2  B24,*+B15[3]               ; c20
||        OR      .L1X   A6,B5,A6                   ; c20: need

dres_ret:
          LDW     .D2T2  *+B15[24],B3               ; c1: the return address
||        MV      .L1    A4,A1                      ; c1: the block loop's error
||        SHL     .S1    A6,3,A6                    ; c1
||        MVK     .D1    0,A4                       ; c1: C64AVC_OK
||        EXTU    .S2    B28,17,28,B17              ; c1
||        ROTL    .M1X   B28,16,A16                 ; c1: bits 16..19 at 0..3
||        ROTL    .M2    B29,11,B0                  ; c1: bit 21 (the I_16x16 DC block) at bit 0

          LDW     .D2T1  *+B15[5],A0                ; c2: cabac.overflow
||        EXTU    .S2    B28,22,28,B16              ; c2
||        ROTL    .M1X   B28,11,A17                 ; c2: bits 21..24 at 0..3
||        ROTL    .M2    B29,7,B21                  ; c2: Cb DC (bit 25) at 0

          LDW     .D2T1  *+B15[1],A10               ; c3
||        AND     .L1    15,A16,A16                 ; c3
||        SHL     .S2    B17,4,B17                  ; c3
||        ROTL    .M2    B29,28,B18                 ; c3: Cb AC flags (bits 4, 5) at 0, 1
||        ROTL    .M1X   B29,19,A18                 ; c3: Cr AC flags (bits 13, 14) at 0, 1
||        AND     .L2    1,B0,B0                    ; c3

          AND     .L1    15,A17,A17                 ; c4
||        SHL     .S1    A16,8,A16                  ; c4
||        OR      .L2    B16,B17,B16                ; c4
||        ROTL    .M2    B29,25,B19                 ; c4: and 7, 8
||        ROTL    .M1X   B29,16,A19                 ; c4: and 16, 17
||        AND     .S2    1,B21,B21                  ; c4

          CMPGT   .L1X   A6,B4,A2                   ; c5: pad[0] * 8 > bits_left
||        SHL     .S1    A17,12,A17                 ; c5
||        ROTL    .M2    B29,3,B22                  ; c5: Cr DC (bit 29) at 0
||        AND     .L2    3,B18,B18                  ; c5
||        AND     .D1    3,A18,A18                  ; c5
||        ADDAH   .D2    B0,B21,B21                 ; c5
||        ADDK    .S2    164,B27                    ; c5: &mb->cbf_y

          OR      .L1    A16,A17,A16                ; c6
||        AND     .L2    3,B19,B19                  ; c6
||        AND     .S1    3,A19,A19                  ; c6
||        B       .S2    B3                         ; c6

          OR      .L1    A2,A0,A2                   ; c7: cabac_consumed_past_end()
||        AND     .L2    1,B22,B22                  ; c7
||        ADDAW   .D2    B18,B19,B18                ; c7: cbf_cb
||        ADDAW   .D1    A18,A19,A18                ; c7: cbf_cr
||        MV      .S1X   B27,A3                     ; c7
||        ADDK    .S2    96,B15                     ; c7

          OR      .L1    A2,A1,A2                   ; c8
||        OR      .L2X   B16,A16,B16                ; c8: cbf_y
||        ADDAW   .D2    B21,B22,B21                ; c8: cbf_dc
|| [!A1]  STB     .D1T2  B18,*+A3[4]                ; c8: cbf_cb

   [A2]   MVK     .L1    -3,A4                      ; c9: C64AVC_ERR_BITSTREAM
||        MV      .L2    B16,B17                    ; c9
|| [!A1]  STH     .D2T2  B16,*B27                   ; c9
|| [!A1]  STB     .D1T1  A18,*+A3[5]                ; c9: cbf_cr

   [B0]   MVK     .L2    -1,B17                     ; c10: nz_y
|| [!A1]  STB     .D1T2  B21,*+A3[6]                ; c10: cbf_dc

   [!A1]  STH     .D2T2  B17,*+B27[1]               ; c11: nz_y

        .end
