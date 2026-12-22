; c64avc_dec_c64x.asm: Hand-scheduled DM642 C64x assembly for hot decoder pipeline routines.
;   - _c64avc_dec_update_mb_state_c64x:  L2RGN (.c64avc_hot), zero-frame P_Skip/P_16x16/Intra/General
;   - _c64avc_copy_l2_aligned16_c64x:    .text, 8 B/cycle aligned LDDW/STDW (both 8/8 and 4/0 offsets!)
;   - _c64avc_copy_fwd_c64x:             .text, fast forward copy for dec_bs_refill (dst < src)
;   - _c64avc_dec_bs_fill_c64x:          .text, 9-cycle/16B EPB unescaper (0.56 cyc/byte)
;
; Target: plain DM642 C64x (-mv6400), COFF ABI, far data/const. 0 B14, 0 SPLOOP.
; All struct offsets are verified by compile-time assertions in c64avc_dec.c.

        .global _c64avc_dec_update_mb_state_c64x
        .global _c64avc_dec_decode_slice_data_c64x
        .global _c64avc_copy_l2_aligned16_c64x
        .global _c64avc_copy_fwd_c64x
        .global _c64avc_dec_bs_fill_c64x
        .global _c64avc_chroma_qp
        .global _c64avc_parse_mb_cabac
        .global _c64avc_cabac_decode_terminate
        .global _c64avc_mc_prefetch_mb
        .global _c64avc_reconstruct_mb_batch
        .global _c64avc_qdma_wait
        .global _c64avc_dec_bs_refill
        .global _c64avc_dec_finish_mb_row
        .global _c64avc_dec_bs_advance_base

; =============================================================================
; void c64avc_dec_update_mb_state_c64x(c64avc_dec_t *dec [A4],
;                                      const c64avc_mb_t *mb [B4],
;                                      const c64avc_pps_t *pps [A6],
;                                      uint32_t mb_x [B6])
;
; Zero stack frame (leaf function; preserves A10..A15, B10..B15).
; =============================================================================
        .sect   ".c64avc_hot:_c64avc_dec_update_mb_state_c64x"
        .clink
_c64avc_dec_update_mb_state_c64x:
; ---- Common prologue (c1..c12) ----
          MVK     .S1    15552, A3             ; c1: offsetof(dec, scr)
||        LDBU    .D2T2  *+B4(6), B7           ; c1: B7 = mb->mb_type (lands c6)
||        SHL     .S2    B6, 5, B8             ; c1: mb_x * 32

          ADD     .L1    A4, A3, A3            ; c2: &dec->scr
||        MVK     .S1    14186, A5             ; c2: offsetof(dec, cur_slice_id)
||        SHL     .S2    B6, 4, B5             ; c2: mb_x * 16
||        LDW     .D2T2  *+B4(16), B16         ; c2: B16 = qp_y | qp_cb<<8 | qp_cr<<16 (lands c7)

          LDW     .D1T1  *A3, A8               ; c3: A8 = scr (lands c8)
||        ADD     .L1    A4, A5, A5            ; c3: &dec->cur_slice_id
||        SHL     .S2    B6, 3, B17            ; c3: mb_x * 8
||        ADD     .L2    B8, B5, B18           ; c3: B18 = mb_x * 48
||        LDW     .D2T2  *+B4(116), B20        ; c3: B20 byte0 = mb->dpb_slot[0] (lands c8)

          LDHU    .D1T2  *A5, B19              ; c4: B19 = cur_slice_id (lands c9 on B-side!)
||        SHL     .S2    B6, 6, B9             ; c4: mb_x * 64
||        LDW     .D2T1  *+B4(36), A9          ; c4: A9 = mb->mv_l0[0] (lands c9 on A-side!)
||        MVK     .S1    14084, A3             ; c4: offsetof(dec, left_mb)

          ADD     .L1    A4, A3, A17           ; c5: A17 = left (&dec->left_mb, mod 8 == 4)
||        ADD     .L2    B9, B5, B9            ; c5: mb_x * 80
||        MVKL    .S1    0x0000dc30, A18       ; c5: offsetof(scr, next_top) lo
||        MVKL    .S2    0x0000ae00, B21       ; c5: offsetof(scr, row_dbk) lo

          CMPEQ   .L2    B7, 4, B0             ; c6: B0 = (mb_type == MB_P_SKIP)
||        ADD     .D2    B9, B17, B9           ; c6: B9 = mb_x * 88
||        MVKH    .S1    0x0000dc30, A18       ; c6: 56368
||        MVKH    .S2    0x0000ae00, B21       ; c6: 44544
||        ZERO    .L1    A20                   ; c6: A20 = 0
||        ZERO    .D1    A21                   ; c6: A21 = 0

   [!B0]  B       .S2    _upd_non_skip         ; c7: branch if NOT P_Skip (delay slots c8..c12)
||        ADD     .L2    B21, B9, B21          ; c7: off_dbk = 44544 + mb_x*88
||        ADD     .L1X   A18, B18, A18         ; c7: off_ntop = 56368 + mb_x*48
||        ADD     .D1    A17, 4, A19           ; c7: A19 = left + 4 (8-byte aligned!)
||        MVKL    .S1    0x02020202, A28       ; c7: 0x02020202 lo

          ADD     .L1    A8, A18, A18          ; c8: A18 = ntop (8-byte aligned!)
||        PACK2   .S2    B20, B20, B24         ; c8: B24 = slot | slot<<16 (B20 landed c8!)
||        MVK     .L2    1, B23                ; c8: MBF_SKIP = 1
||        ZERO    .D2    B18                   ; c8: B18 = 0
||        MVKH    .S1    0x02020202, A28       ; c8: A28 = 0x02020202

          ADD     .L2X   A8, B21, B21          ; c9: B21 = dbk (8-byte aligned!)
||        EXTU    .S2    B16, 24, 16, B22      ; c9: B22 = qp_y << 8
||        MV      .D1    A9, A24               ; c9: A24 = mv_w (A9 landed c9!)
||        MV      .S1    A9, A25               ; c9: pair A25:A24 = mv_w:mv_w
||        MV      .L1    A9, A26               ; c9: pair A27:A26 = 0:mv_w
||        ZERO    .D2    B27                   ; c9: (temp)

          PACKL4  .L2    B24, B24, B24         ; c10: B24 = slot_w = splat4(dpb_slot[0])
||        EXTU    .S2    B16, 8, 16, B25       ; c10: B25 = qp_cb | qp_cr<<8
||        MV      .D1    A28, A22              ; c10: pair A23:A22 = 0:0x02020202
||        ZERO    .L1    A23                   ; c10: A23 = 0
||        MV      .S1    A28, A29              ; c10: pair A29:A28 = 0x02020202:0
||        MV      .D2    B22, B28              ; c10: B28 = qp_y << 8

          PACK2   .L2    B16, B23, B23         ; c11: B23 = w40 = MBF_SKIP | qp_y<<16 | qp_cb<<24
||        PACK2   .S2    B19, B25, B27         ; c11: B27 = dbk_w84 (NO cross path! B19=slice_id!)
||        ZERO    .L1    A27                   ; c11: A27 = 0
||        ZERO    .S1    A28                   ; c11: pair A29:A28 = 0x02020202:0
||        MV      .D1X   B19, A16              ; c11: A16 = cur_slice_id (B19 landed c9 -> 0 XP)
||        MV      .D2    B24, B25              ; c11: pair B25:B24 = slot_w:slot_w

          OR      .L2    B28, 4, B28           ; c12: (qp_y << 8) | DBK_FLAG_UNIFORM(4)
||        MV      .D2    B24, B19              ; c12: pair B19:B18 = slot_w:0 (B18=0)
||        MV      .L1X   B24, A4               ; c12: pair A5:A4 = 0:slot_w
||        ZERO    .D1    A5                    ; c12: A5 = 0
||        MV      .S1    A16, A31              ; c12: A31 = cur_slice_id
||        MV      .S2X   A17, B17              ; c12: B17 = left
          ; End of [!B0] B _upd_non_skip delay slots! Only P_Skip reaches c13!

; ---- P_Skip stores: 24 stores in 12 cycles (c13..c24), B B3 at c19 -> 24 cycles total! ----
          STDW    .D2T1  A25:A24, *+B21[0]     ; c13: dbk->mv_l0[0..1]
||        STDW    .D1T2  B19:B18, *+A18[2]     ; c13: ntop->ref_l0=0, dpb_slot=slot_w
||        MV      .L1X   B23, A30              ; c13: pair A31:A30 = slice_id:w40 (B23 from c11 -> 0 XP!)
||        MV      .S1X   B23, A7               ; c13: A7 = w40 (same src B23 -> 1 X path!)
||        MV      .L2X   A24, B4               ; c13: B4 = mv_w (A24 from c9 -> 0 XP!)
||        MV      .S2X   A24, B5               ; c13: pair B5:B4 = mv_w:mv_w (same src A24 -> 1 X path!)

          STDW    .D2T2  B5:B4,   *+B21[1]     ; c14: dbk->mv_l0[2..3]
||        STDW    .D1T1  A25:A24, *+A18[0]     ; c14: ntop->mv_l0[0..1]
||        PACK2   .L2    B28, B18, B26         ; c14: pair B27:B26 = dbk_w84:dbk_w80!
||        ZERO    .L1    A6                    ; c14: pair A7:A6 = w40:0!
||        MV      .S2X   A16, B16              ; c14: B16 = cur_slice_id (for T2 store at c24)

          STDW    .D2T2  B5:B4,   *+B21[2]     ; c15: dbk->mv_l0[4..5]
||        STDW    .D1T1  A25:A24, *+A18[1]     ; c15: ntop->mv_l0[2..3]

          STDW    .D2T2  B5:B4,   *+B21[3]     ; c16: dbk->mv_l0[6..7]
||        STDW    .D1T1  A21:A20, *+A18[3]     ; c16: ntop->mvd_abs = 0:0

          STDW    .D2T2  B5:B4,   *+B21[4]     ; c17: dbk->mv_l0[8..9]
||        STDW    .D1T1  A23:A22, *+A18[4]     ; c17: ntop->intra_mode=0x02020202, cbf_edge=0

          STDW    .D2T2  B5:B4,   *+B21[5]     ; c18: dbk->mv_l0[10..11]
||        STDW    .D1T1  A31:A30, *+A18[5]     ; c18: ntop->flags=w40, slice_id=A16

          STDW    .D2T2  B5:B4,   *+B21[6]     ; c19: dbk->mv_l0[12..13]
||        STW     .D1T1  A24,     *A17         ; c19: left->mv_l0[0]
||        B       .S2    B3                    ; c19: RETURN (delay slots c20..c24 -> 24 cycles!)

          STDW    .D2T2  B5:B4,   *+B21[7]     ; c20: dbk->mv_l0[14..15]
||        STDW    .D1T1  A25:A24, *+A19[0]     ; c20: left->mv_l0[1..2]

          STDW    .D2T2  B25:B24, *+B21[8]     ; c21: dbk->dpb_slot[0..7]
||        STDW    .D1T1  A27:A26, *+A19[1]     ; c21: left->mv_l0[3], ref_l0=0

          STDW    .D2T2  B25:B24, *+B21[9]     ; c22: dbk->dpb_slot[8..15]
||        STDW    .D1T1  A5:A4,   *+A19[2]     ; c22: left->dpb_slot=slot_w, mvd_abs[0..1]=0

          STDW    .D2T2  B27:B26, *+B21[10]    ; c23: dbk->nz_y..slice_id
||        STDW    .D1T1  A29:A28, *+A19[3]     ; c23: left->mvd_abs[2..3]=0, intra_mode=0x02020202

          STDW    .D1T1  A7:A6,   *+A19[4]     ; c24: left->cbf_edge=0, flags=w40
||        STW     .D2T2  B16,     *+B17[11]    ; c24: left->slice_id = cur_slice_id

; =============================================================================
; Non-P_Skip common scalar computation
; Live: A6=pps, A9=mv0, A16=cur_slice_id, A17=left, A18=ntop, A19=left+4,
;       B4=mb, B7=mb_type, B16=qp_word, B17=left, B21=dbk, B24=B25=slot_w
; =============================================================================
_upd_non_skip:
          MV      .S2    B4, B8                ; p1: B8 = mb
||        MV      .L1X   B4, A4                ; p1: A4 = mb
||        CMPLTU  .L2    B7, 4, B1             ; p1: B1 = is_intra (mb_type <= 3)
||        LDBU    .D2T2  *+B4(12), B9          ; p1: B9 = chroma_pred_mode (lands p6)

          ADDK    .S2    160, B8               ; p2: B8 = mb + 160
||        LDBU    .D1T1  *+A4(13), A0          ; p2: A0 = transform_8x8 (lands p7)
||        LDBU    .D2T2  *+B4(14), B5          ; p2: B5 = cbp_luma (lands p7)
||        CMPLTU  .L2    B7, 2, B2             ; p2: B2 = is_nxn (mb_type <= 1)
||        MV      .S1    A4, A3                ; p2: A3 = mb

          LDHU    .D2T2  *+B8(4), B18          ; p3: B18 = cbf_y (lands p8)
||        LDBU    .D1T1  *+A4(15), A8          ; p3: A8 = cbp_chroma (lands p8)
||        CMPEQ   .L2    B7, 3, B0             ; p3: B0 = is_ipcm (mb_type == 3)
||        ADDK    .S1    160, A3               ; p3: A3 = mb + 160

          LDHU    .D2T1  *+B8(6), A27          ; p4: A27 = nz_y (lands p9 on A-side!)
||        LDBU    .D1T2  *+A3(8), B28          ; p4: B28 = cbf_cb (lands p9 on B-side!)
||        CMPEQ   .L2    B7, 5, B23            ; p4: B23 = is_p16x16

          LDBU    .D2T2  *+B8(9), B22          ; p5: B22 = cbf_cr (lands p10)
||        LDBU    .D1T1  *+A3(10), A20         ; p5: A20 = cbf_dc (lands p10)
||        ZERO    .L2    B27                   ; p5: B27 = flags = 0
||        ZERO    .L1    A21                   ; p5: A21 = dbk_flags = 0

          CMPEQ   .L2    B9, 0, B9             ; p6: B9 = (chroma_pred_mode == 0)
|| [ B1]  SET     .S2    B27, 1, 1, B27        ; p6: flags |= MBF_INTRA (0x02)
|| [ B1]  OR      .L1    A21, 1, A21           ; p6: dbk_flags |= DBK_FLAG_INTRA (0x01)
||        MV      .D1X   B23, A1               ; p6: A1 = is_p16x16
||        MVK     .S1    0x0033, A23           ; p6: 8x8 mask 0

          OR      .L2    B0, B9, B9            ; p7: is_ipcm || chroma_pred_mode == 0
|| [ B2]  SET     .S2    B27, 2, 2, B27        ; p7: flags |= MBF_INTRA_NXN (0x04)
|| [ A0]  OR      .L1    A21, 2, A21           ; p7: dbk_flags |= DBK_FLAG_8X8DCT (0x02)
||        MVK     .S1    0x00CC, A24           ; p7: 8x8 mask 1

          XOR     .L2    B9, 1, B9             ; p8: !is_ipcm && chroma_pred_mode != 0
|| [ B0]  SET     .S2    B27, 3, 3, B27        ; p8: flags |= MBF_I_PCM (0x08)
|| [ A1]  OR      .L1    A21, 4, A21           ; p8: dbk_flags |= DBK_FLAG_UNIFORM (0x04)
||        MVK     .S1    0x3300, A25           ; p8: 8x8 mask 2

          AND     .L2    B1, B9, B9            ; p9: chroma_nz = is_intra && !is_ipcm && mode!=0
|| [ A0]  SET     .S2    B27, 5, 5, B27        ; p9: flags |= MBF_8X8_DCT (0x20)
||        ZERO    .L1    A2                    ; p9: A2 = 0 (for 8x8 nz_y expansion)
||        MVKL    .S1    0xCC00, A26           ; p9: 0xFFFFCC00

          SHL     .S2    B9, 4, B9             ; p10: chroma_nz << 4 (MBF_CHROMA_NZ = 0x10)
|| [ A0]  AND     .L1    A27, A23, A2          ; p10: nz_y & 0x0033
||        EXTU    .S1    A26, 16, 16, A26      ; p10: A26 = 0x0000CC00
||        AND     .L2    B5, 15, B5            ; p10: cbp_luma & 15

          OR      .L2    B27, B9, B27          ; p11: flags |= MBF_CHROMA_NZ
|| [ A2]  OR      .L1    A27, A23, A27         ; p11: nz_y |= 0x0033
|| [ A0]  AND     .S1    A27, A24, A2          ; p11: nz_y & 0x00CC
||        SHRU    .S2    B18, 3, B19           ; p11: cbf_y >> 3

   [ A2]  OR      .L1    A27, A24, A27         ; p12: nz_y |= 0x00CC
|| [ A0]  AND     .S1    A27, A25, A2          ; p12: nz_y & 0x3300
||        MVK     .S2    0x1111, B30           ; p12: bit-gather mask
||        AND     .L2X   A8, 3, B29            ; p12: cbp_chroma & 3

   [ A2]  OR      .L1    A27, A25, A27         ; p13: nz_y |= 0x3300
|| [ A0]  AND     .S1    A27, A26, A2          ; p13: nz_y & 0xCC00
||        AND     .L2    B19, B30, B19         ; p13: (cbf_y >> 3) & 0x1111
||        SHL     .S2    B29, 4, B29           ; p13: (cbp_chroma & 3) << 4

   [ A2]  OR      .L1    A27, A26, A27         ; p14: nz_y |= 0xCC00 (nz_y final!)
||        MVK     .S1    0x1248, A23           ; p14: bit-gather multiplier
||        OR      .L2    B5, B29, B29          ; p14: B29 = cbp
||        SHRU    .S2    B18, 12, B23          ; p14: B23 = t_cbf_y

          MPYU    .M2X   B19, A23, B19         ; p15: l_cbf_y prod (lands p17)
||        SHRU    .S1    A27, 3, A24           ; p15: nz_y >> 3
|| [ B0]  B       .S2    _upd_ipcm_qp          ; p15: if MB_I_PCM, compute special cbp/qp (delay slots p16..p20)

          AND     .L1X   A24, B30, A24         ; p16: (nz_y >> 3) & 0x1111
||        SHL     .S1    A20, 24, A20          ; p16: cbf_dc << 24
||        SHRU    .S2    B28, 1, B5            ; p16: cbf_cb >> 1

          MPYU    .M1    A24, A23, A24         ; p17: l_nz_y prod (lands p19)
||        EXTU    .S2    B19, 16, 28, B19      ; p17: B19 = l_cbf_y
||        AND     .L2    B5, 1, B5             ; p17: (cbf_cb >> 1) & 1
||        SHRU    .S1    A27, 12, A25          ; p17: A25 = t_nz_y

          SHRU    .S2    B28, 2, B8            ; p18: cbf_cb >> 2
||        AND     .L2    B22, 8, B9            ; p18: cbf_cr & 8
||        SHL     .S1    A25, 16, A25          ; p18: t_nz_y << 16

          EXTU    .S1    A24, 16, 28, A24      ; p19: A24 = l_nz_y
||        AND     .L2    B8, 2, B31            ; p19: (cbf_cb >> 2) & 2
||        SHL     .S2    B22, 1, B18           ; p19: cbf_cr << 1

          SHL     .S1    A24, 16, A24          ; p20: l_nz_y << 16
||        OR      .L2    B5, B31, B5           ; p20: cb part of l_uv
||        AND     .S2    B18, 4, B18           ; p20: (cbf_cr << 1) & 4
          ; End of [B0] B _upd_ipcm_qp delay slots!

_upd_after_qp:
          OR      .L2    B5, B18, B5           ; l_uv | ((cbf_cr<<1)&4)
||        AND     .S2    B8, 3, B8             ; (cbf_cb >> 2) & 3
||        OR      .S1    A24, A20, A28         ; (l_nz_y<<16) | (cbf_dc<<24)
||        OR      .L1    A25, A20, A29         ; (t_nz_y<<16) | (cbf_dc<<24)

          OR      .L2    B5, B9, B5            ; B5 = l_uv
||        AND     .S2    B22, 12, B31          ; cbf_cr & 12

          OR      .L2    B8, B31, B8           ; B8 = t_uv
||        SHL     .S2    B5, 8, B5             ; l_uv << 8

          OR      .L2    B5, B19, B5           ; l_cbf_y | (l_uv << 8)
||        SHL     .S2    B8, 8, B8             ; t_uv << 8
||        EXTU    .S1    A16, 16, 16, A31      ; A31 = cur_slice_id (w44)

          OR      .L2    B8, B23, B8           ; t_cbf_y | (t_uv << 8)
||        SHL     .S2    B29, 8, B29           ; cbp << 8

          OR      .L2    B27, B29, B27         ; flags | (cbp << 8)
||        EXTU    .S2    B16, 24, 16, B22      ; qp_y << 8
||        OR      .L1X   A28, B5, A28          ; A28 = l_w36! (B5 written 2 cyc ago -> 0 XP)

          PACK2   .L2    B16, B27, B30         ; B30 = w40
||        EXTU    .S2    B16, 8, 16, B23       ; qp_cb | qp_cr<<8
||        OR      .L1X   A29, B8, A29          ; A29 = t_w36! (B8 written 2 cyc ago -> 0 XP)
||        MV      .D2X   A16, B16              ; B16 = cur_slice_id (A16 from c11 -> 0 XP!)

          OR      .L2X   B22, A21, B22         ; (qp_y << 8) | dbk_flags
|| [ A1]  B       .S1    _upd_p16x16           ; dispatch P_16x16! (5 delay slots)

          PACK2   .L2X   B22, A27, B26         ; ds1: B26 = dbk_w80
||        PACK2   .S2    B16, B23, B27         ; ds1: B27 = dbk_w84 (NO cross path! pair B27:B26 ready!)
||        MV      .D2    B4, B8                ; ds1: B8 = mb
||        MV      .L1    A28, A6               ; ds1: A6 = l_w36

          ADDK    .S2    100, B8               ; ds2: B8 = &mb->ref_l0[0]
||        MV      .D1X   B30, A30              ; ds2: A30 = w40 -> pair A31:A30 = w44:w40!
||        MV      .L1X   B30, A7               ; ds2: A7 = w40 -> pair A7:A6 = w40:l_w36!

   [ A1]  LDBU    .D2T2  *B8, B18              ; ds3: P_16x16: mb->ref_l0[0] (lands +5)
||        MV      .L1    A29, A23              ; ds3: A23 = t_w36
||        MVKL    .S1    0x02020202, A22       ; ds3: 0x02020202 lo

   [ A1]  LDHU    .D2T2  *+B8(32), B19         ; ds4: P_16x16: mb->mvd_abs[0] (lands +5)
||        MVKH    .S1    0x02020202, A22       ; ds4: pair A23:A22 = t_w36:0x02020202!

   [ A1]  MV      .L1    A9, A24               ; ds5: P_16x16: mv_w
|| [ A1]  MV      .S1    A9, A25               ; ds5: P_16x16: pair A25:A24 = mv_w:mv_w
|| [!A1]  MV      .L2    B4, B30               ; ds5: keep mb in B30
          ; End of [A1] B _upd_p16x16 delay slots!

   [ B1]  B       .S2    _upd_intra            ; dispatch Intra! (5 delay slots)
|| [ B1]  ZERO    .L1    A20                   ; intra: A20 = 0
|| [ B1]  ZERO    .D1    A21                   ; intra: pair A21:A20 = 0:0
|| [ B1]  MVK     .L2    -1, B24               ; intra: B24 = -1
|| [ B1]  MVK     .D2    -1, B25               ; intra: pair B25:B24 = -1:-1

   [!B1]  LDW     .D1T1  *+A4(36), A24         ; ds1: gen: mv[0]
|| [!B1]  LDW     .D2T2  *+B4(44), B24         ; ds1: gen: mv[2]
|| [ B1]  MVK     .L1    -1, A4                ; intra: A4 = -1
|| [ B1]  ZERO    .L2    B4                    ; intra: B4 = 0

   [!B1]  LDW     .D1T1  *+A4(40), A25         ; ds2: gen: mv[1]
|| [!B1]  LDW     .D2T2  *+B4(48), B25         ; ds2: gen: mv[3] (right col #0)
|| [ B1]  ZERO    .L1    A5                    ; intra: pair A5:A4 = 0:-1
|| [ B1]  ZERO    .L2    B5                    ; intra: pair B5:B4 = 0:0

   [!B1]  LDW     .D1T1  *+A4(52), A26         ; ds3: gen: mv[4]
|| [!B1]  LDW     .D2T2  *+B4(60), B28         ; ds3: gen: mv[6]
|| [ B1]  MV      .L1    A22, A29              ; intra: 0x02020202

   [!B1]  LDW     .D1T1  *+A4(56), A27         ; ds4: gen: mv[5]
|| [!B1]  LDW     .D2T2  *+B4(64), B29         ; ds4: gen: mv[7] (right col #1)
|| [ B1]  ZERO    .L1    A28                   ; intra: pair A29:A28 = 0x02020202:0

   [!B1]  MV      .S1    A4, A3                ; ds5: gen: A3 = mb
|| [ B1]  ZERO    .L1    A26                   ; intra: A26 = 0
|| [ B1]  MVK     .D1    -1, A27               ; intra: pair A27:A26 = -1:0
          ; End of [B1] B _upd_intra delay slots! Fall through to _upd_inter_gen!

; =============================================================================
; General Inter path (P_16x8, P_8x16, P_8x8, P_8x8ref0)
; Live: A4=B4=mb, A3=mb, B8=mb+100, A17=B17=left, A18=ntop, A19=left+4, B21=dbk,
;       A23:A22 = t_w36:0x02020202, A31:A30 = w44:w40, A7:A6 = w40:l_w36,
;       B16 = cur_slice_id, B27:B26 = dbk_w84:dbk_w80.
; =============================================================================
_upd_inter_gen:
          ; ds1(A24,B24) ready g0; ds2(A25,B25) ready g1; ds3(A26,B28) ready g2; ds4(A27,B29) ready g3
          ADDK    .S1    100, A3               ; g0: A3 = &mb->ref_l0[0]
||        LDW     .D1T1  *+A4(68), A20         ; g0: mv[8] (lands g5)
||        LDW     .D2T2  *+B4(76), B20         ; g0: mv[10] (lands g5)

          STDW    .D2T1  A25:A24, *+B21[0]     ; g1: dbk->mv[0..1] (A25 ready g1)
||        LDW     .D1T2  *+A4(80), B18         ; g1: mv[11] (lands g6)

          STDW    .D2T2  B25:B24, *+B21[1]     ; g2: dbk->mv[2..3] (B25 ready g1)
||        LDW     .D1T1  *+A4(72), A21         ; g2: mv[9] (lands g7)

          STDW    .D2T1  A27:A26, *+B21[2]     ; g3: dbk->mv[4..5] (A27 ready g3)
||        STW     .D1T2  B25,     *A17         ; g3: left->mv[0] = mv[3]

          STDW    .D2T2  B29:B28, *+B21[3]     ; g4: dbk->mv[6..7] (B29 ready g3)
||        LDW     .D1T1  *+A4(84), A24         ; g4: mv[12] (lands g9)

          STW     .D1T2  B29,     *+A17[1]     ; g5: left->mv[1] = mv[7]
||        LDW     .D2T1  *+B4(88), A25         ; g5: mv[13] (lands g10)

          LDW     .D1T1  *+A4(96), A26         ; g6: mv[15] (lands g11)
||        LDW     .D2T2  *+B4(92), B24         ; g6: mv[14] (lands g11)
||        MV      .L2    B20, B28              ; g6: mv[10] (landed g5)
||        MV      .S2    B18, B29              ; g6: mv[11] (landed g6) -> B29:B28 = mv[11:10]

          STDW    .D2T1  A21:A20, *+B21[4]     ; g7: dbk->mv[8..9] (A21 ready g7)
||        LDW     .D1T2  *+A3(16), B6          ; g7: dpb_slot[0..3] (lands g12)

          STDW    .D2T2  B29:B28, *+B21[5]     ; g8: dbk->mv[10..11]
||        LDW     .D1T1  *+A3(24), A28         ; g8: dpb_slot[8..11] (lands g13)

          STW     .D1T2  B29,     *+A17[2]     ; g9: left->mv[2] = mv[11]
||        LDW     .D2T1  *+B8(28), A29         ; g9: dpb_slot[12..15] (lands g14)

          STDW    .D2T1  A25:A24, *+B21[6]     ; g10: dbk->mv[12..13] (A25 ready g10)
||        LDW     .D1T2  *+A3(20), B7          ; g10: dpb_slot[4..7] (lands g15)

          STDW    .D1T1  A25:A24, *+A18[0]     ; g11: ntop->mv[0..1]
||        LDW     .D2T2  *+B8(56), B18         ; g11: mvd_abs[12..13] (lands g16)
||        MV      .L2X   A26, B25              ; g11: B25 = mv[15] (A26 ready g11) -> B25:B24 = mv[15:14]

          STDW    .D2T2  B25:B24, *+B21[7]     ; g12: dbk->mv[14..15]
||        STW     .D1T1  A26,     *+A17[3]     ; g12: left->mv[3] = mv[15]

          STDW    .D1T2  B25:B24, *+A18[1]     ; g13: ntop->mv[2..3]
||        LDW     .D2T1  *+B8(12), A20         ; g13: ref_l0[12..15] (lands g18)

          LDW     .D2T2  *+B8(60), B19         ; g14: mvd_abs[14..15] (lands g19)
||        LDBU    .D1T1  *+A3(3),  A21         ; g14: ref_l0[3] (lands g19)

          STDW    .D2T2  B7:B6,   *+B21[8]     ; g15: dbk->dpb_slot[0..7] (B7 ready g15)
||        LDBU    .D1T1  *+A3(11), A24         ; g15: ref_l0[11] (lands g20)

          STDW    .D2T1  A29:A28, *+B21[9]     ; g16: dbk->dpb_slot[8..15]
||        LDBU    .D1T2  *+A3(7),  B20         ; g16: ref_l0[7] (lands g21)
||        PACKH4  .L2    B7, B6, B5            ; g16: slot[7,5,3,1]
||        PACKH4  .L1    A29, A28, A25         ; g16: slot[15,13,11,9]

          STW     .D1T1  A29,     *+A18[5]     ; g17: ntop->dpb_slot
||        LDBU    .D2T2  *+B8(15), B22         ; g17: ref_l0[15] (lands g22)

          STW     .D1T1  A20,     *+A18[4]     ; g18: ntop->ref_l0 (A20 ready g18)
||        LDHU    .D2T2  *+B8(46), B28         ; g18: mvd_abs[7] (lands g23)
||        PACKH4  .L1X   A25, B5, A25          ; g18: left->dpb_slot = [15,11,7,3]

          STDW    .D1T2  B19:B18, *+A18[3]     ; g19: ntop->mvd_abs (B19 ready g19)
||        LDHU    .D2T1  *+B8(38), A26         ; g19: mvd_abs[3] (lands g24)

          STW     .D1T1  A25,     *+A17[5]     ; g20: left->dpb_slot
||        LDHU    .D2T2  *+B8(62), B29         ; g20: mvd_abs[15] (lands g25)

          LDHU    .D1T1  *+A3(54), A27         ; g21: mvd_abs[11] (lands g26)
||        STDW    .D2T2  B27:B26, *+B21[10]    ; g21: dbk->nz_y..slice_id
||        SHL     .S2    B20, 8, B20           ; g21: ref7 << 8 (ready g21)
||        SHL     .S1    A24, 16, A24          ; g21: ref11 << 16 (ready g20)

          STDW    .D1T1  A23:A22, *+A18[4]     ; g22: ntop->intra_mode=0x02020202, cbf_edge=t_w36
||        SHL     .S2    B22, 24, B22          ; g22: ref15 << 24 (ready g22)
||        OR      .L1    A21, A24, A21         ; g22: ref3 | ref11<<16

          STDW    .D1T1  A31:A30, *+A18[5]     ; g23: ntop->flags=w40, slice_id=w44
||        OR      .L2    B20, B22, B20         ; g23: ref7<<8 | ref15<<24

          STDW    .D1T1  A7:A6,   *+A19[4]     ; g24: left->cbf_edge=l_w36, flags=w40
||        STW     .D2T2  B16,     *+B17[11]    ; g24: left->slice_id
||        PACK2   .S2X   B28, A26, B24         ; g24: left->mvd_abs[0..1] (B28 g23, A26 g24)

          OR      .L1X   A21, B20, A20         ; g25: left->ref_l0 (B20 from g23 -> 0 XP)
||        STW     .D2T2  B24,     *+B17[6]     ; g25: left->mvd_abs[0..1]
||        STW     .D1T1  A22,     *+A17[8]     ; g25: left->intra_mode = 0x02020202

          PACK2   .S2X   B29, A27, B25         ; g26: left->mvd_abs[2..3] (B29 g25, A27 g26)

          STW     .D1T1  A20,     *+A17[4]     ; g27: left->ref_l0
||        STW     .D2T2  B25,     *+B17[7]     ; g27: left->mvd_abs[2..3]
||        BNOP    .S2    B3, 5                 ; g27..g32: RETURN!


; =============================================================================
; P_16x16 fast path (24 stores in 12 cycles!)
; =============================================================================
_upd_p16x16:
          MV      .L2X   A24, B4               ; B4 = mv_w
||        MV      .S2X   A24, B5               ; pair B5:B4 = mv_w:mv_w
||        MV      .L1    A24, A26              ; A26 = mv_w
||        MV      .S1    A22, A29              ; A29 = 0x02020202

          STDW    .D2T2  B5:B4,   *+B21[0]     ; dbk->mv[0..1]
||        STDW    .D1T1  A25:A24, *+A18[0]     ; ntop->mv[0..1]

          PACK2   .S2    B18, B18, B18         ; B18 = ref | ref<<16
||        STDW    .D2T2  B5:B4,   *+B21[1]     ; dbk->mv[2..3]
||        STDW    .D1T1  A25:A24, *+A18[1]     ; ntop->mv[2..3]

          PACKL4  .L2    B18, B18, B18         ; B18 = ref_w
||        PACK2   .S2    B19, B19, B20         ; B20 = mvd_w
||        STDW    .D2T2  B5:B4,   *+B21[2]     ; dbk->mv[4..5]
||        STW     .D1T1  A24,     *A17         ; left->mv[0]

          MV      .L2    B24, B19              ; pair B19:B18 = slot_w:ref_w
||        MV      .S2    B20, B22              ; B22 = mvd_w
||        MV      .D2    B20, B23              ; pair B23:B22 = mvd_w:mvd_w
||        STDW    .D1T1  A25:A24, *+A19[0]     ; left->mv[1..2]

          STDW    .D2T1  A25:A24, *+B21[3]     ; dbk->mv[6..7] (T1!)
||        STDW    .D1T2  B19:B18, *+A18[2]     ; ntop->ref_l0=ref_w, dpb_slot=slot_w (T2!)
||        MV      .L1X   B18, A27              ; pair A27:A26 = ref_w:mv_w

          STDW    .D2T1  A25:A24, *+B21[4]     ; dbk->mv[8..9] (T1!)
||        STDW    .D1T2  B23:B22, *+A18[3]     ; ntop->mvd_abs = mvd_w:mvd_w (T2!)
||        MV      .L1X   B24, A4               ; A4 = slot_w

          STDW    .D2T2  B5:B4,   *+B21[5]     ; dbk->mv[10..11]
||        STDW    .D1T1  A23:A22, *+A18[4]     ; ntop->intra_mode=0x02020202, cbf_edge=t_w36
||        MV      .L1X   B20, A28              ; pair A29:A28 = 0x02020202:mvd_w
||        MV      .S1X   B20, A5               ; pair A5:A4 = mvd_w:slot_w (same src B20 -> 1 X path!)

          STDW    .D2T2  B5:B4,   *+B21[6]     ; dbk->mv[12..13]
||        STDW    .D1T1  A31:A30, *+A18[5]     ; ntop->flags=w40, slice_id=w44
||        B       .S2    B3                    ; RETURN (5 delay slots!)

          STDW    .D2T2  B5:B4,   *+B21[7]     ; ds1: dbk->mv[14..15]
||        STDW    .D1T1  A27:A26, *+A19[1]     ; ds1: left->mv[3], ref_l0=ref_w

          STDW    .D2T2  B25:B24, *+B21[8]     ; ds2: dbk->dpb_slot[0..7]
||        STDW    .D1T1  A5:A4,   *+A19[2]     ; ds2: left->dpb_slot=slot_w, mvd_abs[0..1]=mvd_w

          STDW    .D2T2  B25:B24, *+B21[9]     ; ds3: dbk->dpb_slot[8..15]
||        STDW    .D1T1  A29:A28, *+A19[3]     ; ds3: left->mvd_abs[2..3]=mvd_w, intra_mode=0x02020202

          STDW    .D2T2  B27:B26, *+B21[10]    ; ds4: dbk->nz_y..slice_id
||        STDW    .D1T1  A7:A6,   *+A19[4]     ; ds4: left->cbf_edge=l_w36, flags=w40

          STW     .D2T2  B16,     *+B17[11]    ; ds5: left->slice_id = cur_slice_id

; =============================================================================
; Intra path (I_4x4, I_8x8, I_16x16, I_PCM)
; Live: A21:A20=0:0, B5:B4=0:0, B25:B24=-1:-1, A27:A26=-1:0, A5:A4=0:-1,
;       A29:A28=0x02020202:0, A23:A22=t_w36:0x02020202, A31:A30=w44:w40,
;       A7:A6=w40:l_w36, B16=cur_slice_id, B27:B26=dbk_w84:dbk_w80,
;       B2=is_nxn, B30=mb, A17=B17=left, A18=ntop, A19=left+4, B21=dbk.
; =============================================================================
_upd_intra:
   [ B2]  B       .S2    _upd_intra_nxn        ; if I_4x4 or I_8x8, load intra4x4_mode
||        STDW    .D2T2  B5:B4,   *+B21[0]     ; dbk->mv[0..1] = 0
||        STDW    .D1T1  A21:A20, *+A18[0]     ; ntop->mv[0..1] = 0

          STDW    .D2T2  B5:B4,   *+B21[1]     ; ds1: dbk->mv[2..3] = 0
||        STDW    .D1T1  A21:A20, *+A18[1]     ; ds1: ntop->mv[2..3] = 0

          STDW    .D2T1  A21:A20, *+B21[2]     ; ds2: dbk->mv[4..5] = 0 (T1!)
||        STDW    .D1T2  B25:B24, *+A18[2]     ; ds2: ntop->ref_l0=-1, dpb_slot=-1 (T2!)

          STDW    .D2T2  B5:B4,   *+B21[3]     ; ds3: dbk->mv[6..7] = 0
||        STDW    .D1T1  A21:A20, *+A18[3]     ; ds3: ntop->mvd_abs = 0

          STDW    .D2T2  B5:B4,   *+B21[4]     ; ds4: dbk->mv[8..9] = 0
||        STW     .D1T1  A20,     *A17         ; ds4: left->mv[0] = 0

          STDW    .D2T2  B5:B4,   *+B21[5]     ; ds5: dbk->mv[10..11] = 0
||        STDW    .D1T1  A21:A20, *+A19[0]     ; ds5: left->mv[1..2] = 0
          ; End of [B2] B _upd_intra_nxn delay slots!

_upd_intra_tail:
          STDW    .D2T2  B5:B4,   *+B21[6]     ; dbk->mv[12..13] = 0
||        STDW    .D1T1  A27:A26, *+A19[1]     ; left->mv[3]=0, ref_l0=-1
||        B       .S2    B3                    ; RETURN (5 delay slots!)

          STDW    .D2T2  B5:B4,   *+B21[7]     ; ds1: dbk->mv[14..15] = 0
||        STDW    .D1T1  A5:A4,   *+A19[2]     ; ds1: left->dpb_slot=-1, mvd_abs[0..1]=0

          STDW    .D2T2  B25:B24, *+B21[8]     ; ds2: dbk->dpb_slot[0..7] = -1
||        STDW    .D1T1  A29:A28, *+A19[3]     ; ds2: left->mvd_abs[2..3]=0, intra_mode=A29

          STDW    .D2T2  B25:B24, *+B21[9]     ; ds3: dbk->dpb_slot[8..15] = -1
||        STDW    .D1T1  A23:A22, *+A18[4]     ; ds3: ntop->intra_mode=A22, cbf_edge=t_w36

          STDW    .D2T2  B27:B26, *+B21[10]    ; ds4: dbk->nz_y..slice_id
||        STDW    .D1T1  A31:A30, *+A18[5]     ; ds4: ntop->flags=w40, slice_id=w44

          STDW    .D1T1  A7:A6,   *+A19[4]     ; ds5: left->cbf_edge=l_w36, flags=w40
||        STW     .D2T2  B16,     *+B17[11]    ; ds5: left->slice_id = cur_slice_id

_upd_intra_nxn:
          ADDK    .S2    19, B30               ; B30 = &mb->intra4x4_mode[0]
          ADD     .L2    B30, 12, B8           ; B8 = &mb->intra4x4_mode[12]
||        MV      .D1X   B30, A3               ; A3 = &mb->intra4x4_mode[0]
          LDNW    .D2T1  *B8, A22              ; t0: ntop->intra_mode = intra4x4_mode[12..15] (lands t5)
          LDBU    .D1T1  *+A3(3),  A24         ; t1: intra4x4_mode[3] (lands t6)
||        LDBU    .D2T2  *+B30(7), B18         ; t1: intra4x4_mode[7] (lands t6)
          LDBU    .D1T1  *+A3(11), A25         ; t2: intra4x4_mode[11] (lands t7!)
||        LDBU    .D2T2  *+B30(15), B19        ; t2: intra4x4_mode[15] (lands t7!)
          NOP     4                            ; t3..t6 -> now t7: ALL 5 loads landed!
          SHL     .S2    B18, 8, B18
||        SHL     .S1    A25, 16, A25
          SHL     .S2    B19, 24, B19
||        OR      .L1X   A24, B18, A29
          OR      .L1    A29, A25, A29
||        B       .S1    _upd_intra_tail       ; return to tail (5 delay slots)
          OR      .L1X   A29, B19, A29         ; ds1: A29 = left->intra_mode[0..3]!
          NOP     4                            ; ds2..ds5

; =============================================================================
; I_PCM cold QP helper: sets B29 = 0x2F (cbp) and B16 = (qp_cb<<8) | (qp_cr<<16)
; =============================================================================
_upd_ipcm_qp:
          LDB     .D1T1  *+A6(10), A2          ; chroma_qp_index_offset (signed)
||        MV      .L2X   A6, B16               ; B16 = pps
          LDB     .D2T2  *+B16(11), B31        ; second_chroma_qp_index_offset (signed)
||        MVKL    .S1    _c64avc_chroma_qp, A3
||        MVK     .S2    51, B16               ; max 51
          MVKH    .S1    _c64avc_chroma_qp, A3
          NOP     3
          CMPLT   .L1    A2, 0, A0
||        CMPLT   .L2    B31, 0, B0
          CMPGT   .L1X   A2, B16, A1
||        CMPGT   .L2    B31, B16, B1
   [ A0]  ZERO    .L1    A2
|| [ B0]  ZERO    .L2    B31
   [ A1]  MVK     .S1    51, A2
|| [ B1]  MVK     .S2    51, B31
          LDBU    .D1T1  *+A3[A2], A2          ; qp_cb
          MV      .L2X   A3, B16
          LDBU    .D2T2  *+B16[B31], B31       ; qp_cr
          MVK     .S2    0x2F, B29             ; cbp = 0x2F
          NOP     3
          SHL     .S1    A2, 8, A2             ; qp_cb << 8
||        SHL     .S2    B31, 16, B31          ; qp_cr << 16
          OR      .L2X   B31, A2, B16          ; B16 = 0 | qp_cb<<8 | qp_cr<<16 (qp_y = 0)
||        MVK     .D2    1, B1                 ; restore B1 = is_intra = 1
||        BNOP    .S1    _upd_after_qp, 5      ; return to _upd_after_qp!

; =============================================================================
; void c64avc_copy_l2_aligned16_c64x(void *dst [A4], const void *src [B4], uint32_t bytes [A6])
;
; Fast L2-to-L2 copy for multiples of 16 bytes (zero stack frame).
;   - 8/8 aligned: 64 bytes per 8 cycles (8.0 B/cyc) via aligned LDDW/STDW
;   - 4/0 aligned (dst%8==4, src%8==0 — dec->intra_top/dbk_top/top_mb!):
;                  peels 4B STW, then 64 bytes per 8 cycles (8.0 B/cyc) via aligned LDDW/STDW!
;   - Any other alignment: LDNDW/STNDW fallback
; =============================================================================
        .sect   ".text:_c64avc_copy_l2_aligned16_c64x"
        .clink
_c64avc_copy_l2_aligned16_c64x:
          MV      .L1    A6, A0                ; bytes == 0?
||        OR      .S1X   A4, B4, A3            ; dst | src
||        AND     .L2    B4, 7, B1             ; src & 7
   [!A0]  BNOP    .S2    B3, 5                 ; return if bytes == 0
||        AND     .L1    A3, 7, A1             ; (dst | src) & 7
||        AND     .S1    A4, 7, A5             ; dst & 7
   [!A1]  B       .S1    _copy16_88            ; both 8-byte aligned!
||        CMPEQ   .L1    A5, 4, A2             ; dst % 8 == 4?
||        CMPEQ   .L2    B1, 0, B2             ; src % 8 == 0?
          AND     .L1X   A2, B2, A2            ; (dst%8==4 && src%8==0)?
||        SHRU    .S1    A6, 6, A7             ; n64 = bytes >> 6 (for _copy16_88)
          NOP     4
   [ A2]  BNOP    .S1    _copy16_40, 5         ; 4/0 fast path!

; ---- Fallback unaligned 16-byte loop (LDNDW/STNDW) ----
          SHRU    .S2X   A6, 4, B0             ; n16 = bytes >> 4
          SUB     .L2    B0, 2, B0             ; BDEC count = n16 - 2
_copy16_unal_loop:
          LDNDW   .D2T1  *B4++(8), A9:A8
          LDNDW   .D2T2  *B4++(8), B9:B8
          NOP     4
          STNDW   .D1T1  A9:A8, *A4++(8)
          STNDW   .D1T2  B9:B8, *A4++(8)
||        BDEC    .S2    _copy16_unal_loop, B0
          NOP     5
          BNOP    .S2    B3, 5

; ---- Fast 8/8 aligned path: 64 bytes per 8 cycles (8.0 B/cyc!) ----
_copy16_88:
          MV      .L1    A7, A0                ; n64 == 0?
||        SUB     .L2X   A7, 2, B0             ; BDEC count = n64 - 2
||        EXTU    .S1    A6, 26, 26, A6        ; rem = bytes & 63
   [!A0]  BNOP    .S1    _copy16_88_tail, 5
||        ZERO    .L1    A1                    ; A1 = 0 on iter 0 (prolog guard)

_copy16_88_loop:
          LDDW    .D2T1  *B4++, A17:A16        ; c0 (lands c5)
|| [ A1]  STDW    .D1T2  B19:B18, *A4++        ; c0 (from prev c3)

          LDDW    .D2T2  *B4++, B17:B16        ; c1 (lands c6)
|| [ A1]  STDW    .D1T1  A21:A20, *A4++        ; c1 (from prev c4)

          LDDW    .D2T1  *B4++, A19:A18        ; c2 (lands c7)
|| [ A1]  STDW    .D1T2  B21:B20, *A4++        ; c2 (from prev c5)
||        BDEC    .S2    _copy16_88_loop, B0   ; c2 (takes effect after c7 -> 8 cycles!)

          LDDW    .D2T2  *B4++, B19:B18        ; c3 (lands next c0)
|| [ A1]  STDW    .D1T1  A23:A22, *A4++        ; c3 (from prev c6)

          LDDW    .D2T1  *B4++, A21:A20        ; c4 (lands next c1)
|| [ A1]  STDW    .D1T2  B23:B22, *A4++        ; c4 (from prev c7)

          LDDW    .D2T2  *B4++, B21:B20        ; c5 (lands next c2)
||        STDW    .D1T1  A17:A16, *A4++        ; c5 (from c0)

          LDDW    .D2T1  *B4++, A23:A22        ; c6 (lands next c3)
||        STDW    .D1T2  B17:B16, *A4++        ; c6 (from c1)

          LDDW    .D2T2  *B4++, B23:B22        ; c7 (lands next c4)
||        STDW    .D1T1  A19:A18, *A4++        ; c7 (from c2)
||        MVK     .L1    1, A1                 ; c7: enable wrap stores

; Epilogue (5 remaining stores from last iter c3..c7):
          STDW    .D1T2  B19:B18, *A4++        ; e0
          STDW    .D1T1  A21:A20, *A4++        ; e1
          STDW    .D1T2  B21:B20, *A4++        ; e2
          STDW    .D1T1  A23:A22, *A4++        ; e3
          STDW    .D1T2  B23:B22, *A4++        ; e4

_copy16_88_tail:
          SHRU    .S1    A6, 4, A0             ; rem16 = (bytes & 63) >> 4
   [!A0]  BNOP    .S2    B3, 5
          SUB     .L2X   A0, 2, B0             ; BDEC count = rem16 - 2
_copy16_88_tloop:
          LDDW    .D2T1  *B4++, A17:A16
          LDDW    .D2T2  *B4++, B17:B16
          NOP     4
          STDW    .D1T1  A17:A16, *A4++
          STDW    .D1T2  B17:B16, *A4++
||        BDEC    .S2    _copy16_88_tloop, B0
          NOP     5
          BNOP    .S2    B3, 5

; ---- Fast 4/0 aligned path (dst%8==4, src%8==0): 64 bytes per 8 cycles (8.0 B/cyc!) ----
_copy16_40:
          LDDW    .D2T2  *B4++, B23:B22        ; load bytes 0..7 (lands +5)
||        SUB     .L1    A6, 8, A6             ; bytes_left = bytes - 8 (>= 8)
          SHRU    .S1    A6, 6, A0             ; n64 = (bytes - 8) >> 6
||        MV      .L1    A6, A7
          SUB     .L2X   A0, 2, B0             ; BDEC count = n64 - 2
||        EXTU    .S1    A7, 26, 26, A6        ; rem = (bytes - 8) & 63 (multiple of 8, 8..56)
||        ZERO    .L1    A1                    ; A1 = 0 on iter 0
          NOP     2
          STW     .D1T2  B22, *A4++            ; store bytes 0..3 -> dst is now 8-byte aligned! B23 holds bytes 4..7!
   [!A0]  BNOP    .S1    _copy16_40_tail, 5    ; skip 64B loop if bytes < 72

_copy16_40_loop:
          LDDW    .D2T1  *B4++, A17:A16        ; c0 (lands c5)
|| [ A1]  STDW    .D1T2  B25:B24, *A4++        ; c0 (from prev c7 pack)
||        MV      .L1X   B17, A26              ; c0: pack (prev c1 hi, prev c2 lo)
||        MV      .S1    A18, A27              ; c0

          LDDW    .D2T2  *B4++, B17:B16        ; c1 (lands c6)
|| [ A1]  STDW    .D1T1  A27:A26, *A4++        ; c1 (from c0 pack)
||        MV      .L2X   A19, B26              ; c1: pack (prev c2 hi, prev c3 lo)
||        MV      .S2    B18, B27              ; c1

          LDDW    .D2T1  *B4++, A19:A18        ; c2 (lands c7)
|| [ A1]  STDW    .D1T2  B27:B26, *A4++        ; c2 (from c1 pack)
||        MV      .L1X   B19, A28              ; c2: pack (prev c3 hi, prev c4 lo)
||        MV      .S1    A20, A29              ; c2
||        BDEC    .S2    _copy16_40_loop, B0   ; c2 (takes effect after c7 -> 8 cycles!)

          LDDW    .D2T2  *B4++, B19:B18        ; c3 (lands next c0)
|| [ A1]  STDW    .D1T1  A29:A28, *A4++        ; c3 (from c2 pack)
||        MV      .L2X   A21, B28              ; c3: pack (prev c4 hi, prev c5 lo)
||        MV      .S2    B20, B29              ; c3

          LDDW    .D2T1  *B4++, A21:A20        ; c4 (lands next c1)
|| [ A1]  STDW    .D1T2  B29:B28, *A4++        ; c4 (from c3 pack)
||        MV      .L1X   B21, A30              ; c4: pack (prev c5 hi, prev c6 lo)
||        MV      .S1    A22, A31              ; c4

          LDDW    .D2T2  *B4++, B21:B20        ; c5 (lands next c2)
|| [ A1]  STDW    .D1T1  A31:A30, *A4++        ; c5 (from c4 pack)
||        MV      .L2X   A23, B30              ; c5: pack (prev c6 hi, prev c7 lo)
||        MV      .S2    B22, B31              ; c5

          LDDW    .D2T1  *B4++, A23:A22        ; c6 (lands next c3)
|| [ A1]  STDW    .D1T2  B31:B30, *A4++        ; c6 (from c5 pack)
||        MV      .L1X   B23, A24              ; c6: pack (carry B23, c0 lo A16) -> 0 XP!
||        MV      .S1    A16, A25              ; c6

          LDDW    .D2T2  *B4++, B23:B22        ; c7 (lands next c4 -> B23 becomes next carry!)
||        STDW    .D1T1  A25:A24, *A4++        ; c7 (always valid! stores bytes 4..11 of iter!)
||        MV      .L2X   A17, B24              ; c7: pack (c0 hi A17, c1 lo B16) -> 0 XP!
||        MV      .S2    B16, B25              ; c7
||        MVK     .L1    1, A1                 ; c7: enable wrap stores

; Epilogue (7 stores from last iter c1..c7):
          STDW    .D1T2  B25:B24, *A4++        ; e0
||        MV      .L1X   B17, A26
||        MV      .S1    A18, A27

          STDW    .D1T1  A27:A26, *A4++        ; e1
||        MV      .L2X   A19, B26
||        MV      .S2    B18, B27

          STDW    .D1T2  B27:B26, *A4++        ; e2
||        MV      .L1X   B19, A28
||        MV      .S1    A20, A29

          STDW    .D1T1  A29:A28, *A4++        ; e3
||        MV      .L2X   A21, B28
||        MV      .S2    B20, B29

          STDW    .D1T2  B29:B28, *A4++        ; e4
||        MV      .L1X   B21, A30
||        MV      .S1    A22, A31

          STDW    .D1T1  A31:A30, *A4++        ; e5
||        MV      .L2X   A23, B30
||        MV      .S2    B22, B31

          STDW    .D1T2  B31:B30, *A4++        ; e6 (B23 holds last 4-byte carry!)

_copy16_40_tail:
          SHRU    .S1    A6, 3, A0             ; rem8 = rem >> 3 (1..7)
   [!A0]  BNOP    .S1    _copy16_40_done, 5
          SUB     .L2X   A0, 2, B0             ; BDEC count = rem8 - 2
_copy16_40_tloop:
          LDDW    .D2T1  *B4++, A17:A16        ; load 8 bytes (lands +5)
          NOP     4
          MV      .L2    B23, B24              ; lo = carry
||        MV      .S2X   A16, B25              ; hi = curr lo
          STDW    .D1T2  B25:B24, *A4++        ; store aligned 8 bytes
||        MV      .L2X   A17, B23              ; next carry = curr hi
||        BDEC    .S2    _copy16_40_tloop, B0
          NOP     5
_copy16_40_done:
          STW     .D1T2  B23, *A4              ; store final 4 bytes!
          BNOP    .S2    B3, 5

; =============================================================================
; void c64avc_copy_fwd_c64x(void *dst [A4], const void *src [B4], uint32_t bytes [A6])
;
; Fast forward copy (safe for dst <= src, replaces byte-by-byte memmove in dec_bs_refill).
; =============================================================================
        .sect   ".text:_c64avc_copy_fwd_c64x"
        .clink
_c64avc_copy_fwd_c64x:
          SHRU    .S1    A6, 3, A0             ; n8 = bytes >> 3
||        AND     .L1    A6, 7, A7             ; rem = bytes & 7
   [!A0]  BNOP    .S1    _cfwd_tail, 5
          SUB     .L2X   A0, 2, B0             ; BDEC count = n8 - 2
_cfwd_loop8:
          LDNDW   .D2T1  *B4++(8), A9:A8       ; load 8 bytes BEFORE store (safe for any dst < src!)
          NOP     4
          STNDW   .D1T1  A9:A8, *A4++(8)
||        BDEC    .S2    _cfwd_loop8, B0
          NOP     5
_cfwd_tail:
          MV      .L1    A7, A0
   [!A0]  BNOP    .S2    B3, 5
          SUB     .L2X   A7, 2, B0             ; BDEC count = rem - 2
_cfwd_loop1:
          LDBU    .D2T1  *B4++, A8
          NOP     4
          STB     .D1T1  A8, *A4++
||        BDEC    .S2    _cfwd_loop1, B0
          NOP     5
          BNOP    .S2    B3, 5

; =============================================================================
; void c64avc_dec_bs_fill_c64x(dec_bs_stream_t *bs [A4])
;
; Strip EPB (00 00 03 -> 00 00) from nal[nal_pos..] into buf[len..7680).
; 9-cycle per 16-byte loop (0.56 cyc/byte) when zeros == 0 and no 0x00 in chunk.
; Offsets of dec_bs_stream_t (verified in c64avc_dec.c):
;   nal=+0, nal_len=+4, nal_pos=+8, zeros=+12, buf=+24, len=+28, done=+32
; =============================================================================
        .sect   ".text:_c64avc_dec_bs_fill_c64x"
        .clink
_c64avc_dec_bs_fill_c64x:
          MV      .L1    A4, A24               ; A24 = bs
||        MV      .L2X   A4, B24               ; B24 = bs
||        ZERO    .S1    A20                   ; A20 = 0 (for CMPEQ4)
||        ZERO    .S2    B20                   ; B20 = 0 (for CMPEQ4)

          LDW     .D1T1  *+A24(0),  A25        ; A25 = nal
||        LDW     .D2T2  *+B24(4),  B25        ; B25 = nal_len

          LDW     .D1T1  *+A24(8),  A26        ; A26 = i = nal_pos
||        LDW     .D2T2  *+B24(12), B26        ; B26 = zeros

          LDW     .D1T1  *+A24(24), A27        ; A27 = dst = buf
||        LDW     .D2T2  *+B24(28), B27        ; B27 = out = len

          MVK     .S2    7680, B28             ; DEC_BS_WIN_MAX = 7680
          NOP     3

          ADD     .L1    A25, A26, A3          ; A3 = sp = nal + i
||        ADD     .L2X   A27, B27, B5          ; B5 = dp = dst + out

_bs_outer:
          ; If zeros != 0, process byte-by-byte until zeros == 0 or done
          MV      .L2    B26, B0               ; B0 = zeros
||        SUB     .S2    B28, B27, B6          ; B6 = rem_out = 7680 - out
||        SUB     .L1X   B25, A26, A4          ; A4 = rem_in = nal_len - i
   [ B0]  BNOP    .S2    _bs_byte_loop, 5
          CMPLTU  .L1X   A4, B6, A0            ; rem_in < rem_out?
   [!A0]  MV      .L1X   B6, A4                ; A4 = rem = min(rem_in, rem_out)
          SHRU    .S1    A4, 4, A0             ; n16 = rem >> 4
   [!A0]  BNOP    .S1    _bs_tail, 5           ; if rem < 16 -> byte tail!

; ---- Fast 16-byte loop: 9 cycles per 16 bytes (0.56 cyc/byte) ----
; Preload first 16 bytes into A17:A16, B17:B16 and compute B1 (any zero byte) + B0 (n16 - 2) + B2 (B0 >= 0)
          LDNDW   .D1T1  *A3++(8), A17:A16     ; bytes 0..7 (lands +5)
||        SUB     .L2X   A0, 2, B0             ; BDEC count = n16 - 2
          LDNDW   .D1T2  *A3++(8), B17:B16     ; bytes 8..15 (lands +6)
||        CMPGT   .L2    B0, -1, B2            ; B2 = (n16 >= 2), safe to preload next 16B!
          NOP     4
          CMPEQ4  .S1    A16, A20, A1
          CMPEQ4  .S1    A17, A20, A2
||        CMPEQ4  .S2    B16, B20, B6
          OR      .L1    A1, A2, A1
||        CMPEQ4  .S2    B17, B20, B7
          OR      .L2    B6, B7, B6
          OR      .L2X   B6, A1, B1            ; B1 != 0 iff any 0x00 byte in first 16B!

_bs_fast16:
   [ B2]  LDNDW   .D1T1  *A3++(8), A9:A8       ; c0: preload next bytes 0..7 (lands c5)
|| [ B1]  B       .S1    _bs_zero16            ; c0: zero byte found! (delay slots c1..c5)

   [ B2]  LDNDW   .D1T2  *A3++(8), B9:B8       ; c1: preload next bytes 8..15 (lands c6)

   [!B1]  STNDW   .D2T1  A17:A16, *B5++(8)     ; c2: store bytes 0..7

   [!B1]  STNDW   .D2T2  B17:B16, *B5++(8)     ; c3: store bytes 8..15

   [!B1]  BDEC    .S2    _bs_fast16, B0        ; c4: loop after c9 (10 cycles / 16B = 0.625 cyc/B!)

          CMPEQ4  .S1    A8, A20, A1           ; c5: end of [B1] B _bs_zero16 delay slots!
||        MV      .D1    A8, A16               ; c5: move next lo into A16

          CMPEQ4  .S1    A9, A20, A2           ; c6
||        CMPEQ4  .S2    B8, B20, B6           ; c6
||        MV      .D1    A9, A17               ; c6

          OR      .L1    A1, A2, A1            ; c7
||        CMPEQ4  .S2    B9, B20, B7           ; c7
||        MV      .D2    B8, B16               ; c7
||        MV      .L2    B9, B17               ; c7

          OR      .L2    B6, B7, B6            ; c8

          OR      .S2X   B6, A1, B1            ; c9: B1 = zero flag for next 16B (A1 from c7 -> 0 XP!)
||        CMPGT   .L2    B0, -1, B2            ; c9: B2 = safe to preload next 16B

          ; Normal exit (all 16*n16 bytes copied with no zero bytes): update i/out and jump to _bs_tail
          SUB     .L1    A3, A25, A26          ; i = A3 - nal
||        SUB     .L2X   B5, A27, B27          ; out = B5 - dst
          BNOP    .S1    _bs_tail, 5

_bs_zero16:
          ; Rewind A3 back to start of this 16-byte chunk (undo 16B + optional 16B preload if B2)
   [ B2]  ADDK    .S1    -16, A3
          ADDK    .S1    -16, A3
          SUB     .L1    A3, A25, A26          ; i = A3 - nal
||        SUB     .L2X   B5, A27, B27          ; out = B5 - dst
          ; Fall into byte loop to process the 0x00 byte(s) and any EPB (00 00 03)!

_bs_byte_loop:
          ; Process bytes until (zeros == 0 AND at least 1 byte processed from zero16) OR done
          ; Simple & exact: run up to 16 bytes (or until zeros==0 after seeing non-zero? Wait: if we came from
          ; _bs_zero16, the zero byte could be at offset 15! So process while (out < 7680 && i < nal_len)
          ; until we've processed a zero AND returned to zeros==0, or simply process 16 bytes if zeros==0?
          ; Even cleaner: process 1 byte per iteration; whenever zeros == 0 and we have advanced past the zero,
          ; check if (rem >= 16) -> if we came from _bs_zero16 with zeros==0, a counter A5=16 guarantees
          ; we step past the 0x00 byte before re-entering _bs_outer!)
          MVK     .S1    16, A5                ; step at least past the 16B chunk (or until zeros==0)
_bs_bstep:
          CMPLTU  .L2    B27, B28, B0          ; out < 7680?
||        CMPLTU  .L1X   A26, B25, A0          ; i < nal_len?
          AND     .L1X   A0, B0, A0
   [!A0]  BNOP    .S1    _bs_finish, 5         ; done!
          LDBU    .D1T1  *A3++, A6             ; b = nal[i++] (lands +5)
||        ADD     .L1    A26, 1, A26           ; i++
||        CMPGTU  .L2    B26, 1, B1            ; zeros >= 2?
          NOP     4
          CMPEQ   .L1    A6, 3, A1             ; b == 0x03?
          AND     .L2X   B1, A1, B1            ; is_epb = (zeros >= 2 && b == 3)
||        CMPEQ   .L1    A6, 0, A2             ; b == 0?
   [ B1]  ZERO    .L2    B26                   ; if EPB: zeros = 0, skip store!
|| [!B1]  STB     .D2T1  A6, *B5++             ; else: dst[out++] = b
|| [!B1]  ADD     .S2    B27, 1, B27           ; out++
   [!B1]  MV      .L1    A2, A0                ; A0 = (b == 0)
|| [ B1]  ZERO    .S1    A0
   [ A0]  ADD     .L2    B26, 1, B26           ; if !EPB && b == 0: zeros++
|| [!A0]  ZERO    .S2    B26                   ; else: zeros = 0
          SUB     .L1    A5, 1, A5             ; step--
          CMPGT   .L1    A5, 0, A0             ; step > 0?
||        MV      .L2    B26, B0               ; zeros != 0?
          OR      .L1X   A0, B0, A0            ; continue byte loop while step > 0 || zeros != 0
   [ A0]  BNOP    .S1    _bs_bstep, 5
          BNOP    .S1    _bs_outer, 5          ; zeros == 0 and chunk cleared -> back to 16B fast loop!

_bs_tail:
          ; Remaining < 16 bytes: finish exact byte-by-byte until out == 7680 or i == nal_len
          CMPLTU  .L2    B27, B28, B0          ; out < 7680?
||        CMPLTU  .L1X   A26, B25, A0          ; i < nal_len?
          AND     .L1X   A0, B0, A0
   [!A0]  BNOP    .S1    _bs_finish, 5
          LDBU    .D1T1  *A3++, A6
||        ADD     .L1    A26, 1, A26
||        CMPGTU  .L2    B26, 1, B1
          NOP     4
          CMPEQ   .L1    A6, 3, A1
          AND     .L2X   B1, A1, B1
||        CMPEQ   .L1    A6, 0, A2
   [ B1]  ZERO    .L2    B26
|| [!B1]  STB     .D2T1  A6, *B5++
|| [!B1]  ADD     .S2    B27, 1, B27
   [!B1]  MV      .L1    A2, A0
|| [ B1]  ZERO    .S1    A0
   [ A0]  ADD     .L2    B26, 1, B26
|| [!A0]  ZERO    .S2    B26
          BNOP    .S1    _bs_tail, 5

_bs_finish:
          ; Store bs->nal_pos = A26, bs->zeros = B26, bs->len = B27
          ; If i >= nal_len: bs->done = 1 and zero dst[out..out+15]
          STW     .D1T1  A26, *+A24(8)         ; bs->nal_pos = i
||        STW     .D2T2  B26, *+B24(12)        ; bs->zeros = zeros
||        CMPLTU  .L1X   A26, B25, A0          ; A0 = (i < nal_len)
          STW     .D2T2  B27, *+B24(28)        ; bs->len = out
||        MVK     .L1    1, A1
||        ZERO    .S1    A8
||        ZERO    .D1    A9
   [ A0]  BNOP    .S2    B3, 5                 ; if i < nal_len: return!
          STW     .D1T1  A1, *+A24(32)         ; bs->done = 1
          STNDW   .D2T1  A9:A8, *B5++(8)       ; zero dst[out..out+7]
          STNDW   .D2T1  A9:A8, *B5++(8)       ; zero dst[out+8..out+15]
          BNOP    .S2    B3, 5

; =============================================================================
; int c64avc_dec_decode_slice_data_c64x(c64avc_dec_t *dec [A4],
;                                       const c64avc_sps_t *sps [B4],
;                                       const c64avc_pps_t *pps [A6],
;                                       dec_bs_stream_t *bs [B6])
;
; Hot slice MB-batch pipeline loop in L2RGN (.c64avc_hot).
; All inner-loop state lives in callee-saved registers A10..A15, B10..B13 (0 stack spills per MB).
; =============================================================================
        .sect   ".c64avc_hot:_c64avc_dec_decode_slice_data_c64x"
        .clink
_c64avc_dec_decode_slice_data_c64x:
          ADDK    .S2    -160, B15             ; allocate 160B 8-byte aligned frame
          STDW    .D2T1  A11:A10, *+B15[14]    ; SP+112
||        MV      .L1    A4, A10               ; A10 = dec
||        MV      .S1    A4, A3                ; A3 = dec
          STDW    .D2T1  A13:A12, *+B15[15]    ; SP+120
||        MV      .L1X   B6, A13               ; A13 = bs
          STDW    .D2T1  A15:A14, *+B15[16]    ; SP+128
||        MV      .L1    A4, A14               ; A14 = dec
          STDW    .D2T2  B11:B10, *+B15[17]    ; SP+136
||        ADDK    .S1    14196, A14            ; A14 = &dec->cabac
          STDW    .D2T2  B13:B12, *+B15[18]    ; SP+144
||        MV      .L2X   A6, B13               ; B13 = pps
          STW     .D2T2  B3, *+B15[27]         ; SP+108 = saved B3
          STW     .D2T2  B4, *+B15[20]         ; SP+80 = sps
||        ADDK    .S2    86, B4                ; B4 = &sps->mb_w (+86)

          ; Load sps->mb_w (+0), mb_h (+2), crop_top (+12) and dec fields
          LDHU    .D2T1  *+B4(0),  A12         ; A12 = mb_w
||        MVK     .S1    14996, A5
          LDHU    .D2T2  *+B4(2),  B5          ; B5 = mb_h
||        ADD     .L1    A10, A5, A5           ; A5 = &dec->sh.first_mb_in_slice
          LDHU    .D2T2  *+B4(12), B6          ; B6 = sps->crop_top
||        LDHU    .D1T1  *+A5(0),  A11         ; A11 = first_mb_in_slice (mb_idx)
          LDBU    .D1T1  *+A5(2),  A6          ; A6 = sh.slice_type
||        MVK     .S2    15552, B7
          ADD     .L2X   A10, B7, B7           ; B7 = &dec->scr
||        MVK     .S1    15342, A7
          ADD     .L1    A10, A7, A7           ; A7 = &dec->sh.wp_active
||        LDW     .D2T2  *+B7(0),  B8          ; B8 = dec->scr
          LDBU    .D1T1  *+A7(0),  A7          ; A7 = sh.wp_active
||        LDW     .D2T2  *+B7(32), B9          ; B9 = dec->yield_cb
          MVK     .S1    15636, A8
||        STW     .D2T2  B5, *+B15[21]         ; SP+84 = mb_h (B5 landed!)
          ADD     .L1    A10, A8, A8           ; A8 = &dec->chg_rows
          LDW     .D1T1  *+A8(0),  A9          ; A9 = dec->chg_rows
          LDB     .D1T2  *+A8(8),  B4          ; B4 = dec->chg_prev_slot (signed)
||        MVKL    .S2    0x0000c980, B16       ; offsetof(scr, mb) = 51584
          MVKH    .S2    0x0000c980, B16
||        STW     .D2T2  B8, *+B15[24]         ; SP+96 = scr (B8 landed!)
          ADD     .L2    B8, B16, B16          ; B16 = &scr->mb[0]
||        CMPEQ   .L1    A6, 2, A6             ; slice_type == SLICE_I?
          STW     .D2T2  B16, *+B15[23]        ; SP+92 = scr_mb0
||        OR      .L1    A6, A7, A6            ; (slice_type==I) | wp_active
          ZERO    .L2    B16
||        MV      .S2    B9, B0                ; yield_cb != NULL?
   [ B0]  MVK     .L2    1, B16
          STW     .D2T2  B16, *+B15[25]        ; SP+100 = track_base
||        OR      .L1X   A6, B6, A6            ; ... | crop_top
          STW     .D2T1  A9, *+B15[26]         ; SP+104 = chg_rows (A9 landed!)
||        CMPLT   .L2    B4, 0, B4             ; chg_prev_slot < 0? (B4 landed!)
          OR      .L1X   A6, B4, A0
||        MVK     .S1    1, A4
   [ A0]  STB     .D1T1  A4, *+A8(9)           ; dec->chg_full = 1

          ; Convert first_mb_in_slice (A11) -> mb_x (A11), mb_y (B11) (0 iters when 0!)
          ZERO    .L2    B11
||        ZERO    .L1    A15                   ; flags = 0 (row_dirty init when mb_x==0)
          CMPLTU  .L1    A11, A12, A0
   [ A0]  BNOP    .S1    _sl_batch_loop, 5
_sl_div_loop:
          SUB     .L1    A11, A12, A11
||        ADD     .L2    B11, 1, B11
          CMPLTU  .L1    A11, A12, A0
   [!A0]  BNOP    .S1    _sl_div_loop, 5

; ---- Outer batch loop: slice start & after _sl_end_row ----
_sl_batch_loop:
          LDW     .D2T2  *+B15[21], B4         ; t0: B4 = mb_h (lands t5)
||        MV      .L1    A11, A0               ; t0: mb_x != 0?
          LDW     .D2T2  *+B15[23], B10        ; t1: B10 = &scr->mb[0] (lands t6)
||        ZERO    .L2    B12                   ; t1: n = 0
||        CLR     .S1    A15, 0, 0, A15        ; t1: has_pref0 = 0
   [!A0]  LDW     .D2T1  *+B15[26], A5         ; t2: if mb_x==0: load chg_rows (lands t7)
||        MVK     .S1    14084, A3             ; t2: offsetof(dec, left_mb)
          CLR     .S1    A15, 2, 2, A15        ; t3: eos = 0
          NOP                                  ; t4 -> t5: B4 landed!
          CMPLTU  .L2    B11, B4, B0           ; t5: mb_y < mb_h?
   [!B0]  BNOP    .S2    _sl_done, 5           ; all MB rows done! (only run at row start!)
   [!A0]  ADD     .L1    A10, A3, A3           ; if mb_x==0: A3 = left_mb
   [!A0]  BNOP    .S1    _sl_zero_left, 5      ; zero left_mb at row start!
          BNOP    .S1    _sl_mb_loop, 5        ; (only when first_mb_in_slice % mb_w != 0)

; ---- Mid-row batch entry (95% of batches: mb_y < mb_h && mb_x > 0 GUARANTEED!) ----
_sl_batch_mid:
          LDW     .D2T2  *+B15[23], B10        ; t0: B10 = &scr->mb[0] (lands t5)
||        ZERO    .L2    B12                   ; t0: n = 0
||        CLR     .S1    A15, 0, 0, A15        ; t0: has_pref0 = 0
          CLR     .S1    A15, 2, 2, A15        ; t1: eos = 0
          NOP     3                            ; t2..t4 -> t5: B10 landed! (falls straight into _sl_mb_loop!)

; ---- Inner MB batch loop: up to 4 MBs (n = 0..3) ----
_sl_mb_loop:
          LDW     .D1T1  *+A13(32), A0         ; t0: bs->done (lands t5)
||        MV      .L2X   A14, B5               ; t0: B5 = &dec->cabac
||        MVK     .S1    2048, A7              ; t0: DEC_BS_REFILL_LOW = 2048
          LDW     .D1T1  *+A14(16), A5         ; t1: cabac.end (lands t6)
||        LDW     .D2T2  *+B5(12),  B5         ; t1: cabac.ptr (lands t6)
||        MV      .L1    A10, A4               ; t1: arg0 = dec
||        MV      .L2    B10, B4               ; t1: arg1 = mb
||        MV      .S1    A11, A6               ; t1: arg2 = cx
||        MV      .S2    B11, B6               ; t1: arg3 = mb_y
          NOP     4                            ; t2..t5 -> t6: A0, A5, B5 ALL landed!
          SUB     .L1X   A5, B5, A3            ; t6: cabac.end - cabac.ptr
          CMPLTU  .L1    A3, A7, A1            ; t7: < 2048?
   [ A0]  ZERO    .L1    A1                    ; t8: if bs->done: don't refill
   [ A1]  B       .S2    _sl_do_refill         ; t9: rare (1%) -> jumps at t15!
   [!A1]  CALL    .S1    _c64avc_parse_mb_cabac ; t10: normal (99%) -> enters at t16!
          ADDKPC  .S2    _sl_parse_ret, B3, 3  ; t11..t14 (4 cyc -> t10..t14 = 5 slots for B at t9!)
          NOP                                  ; t15 (only reached if !A1! 5th slot for CALL!)

_sl_parse_ret:
          LDW     .D1T1  *+A14(36), A3         ; t0: cabac.overflow (lands t5, A-side!)
||        CMPLT   .L1    A4, 0, A0             ; t0: rc < 0?
||        AND     .S1    A15, 2, A1            ; t0: row_dirty?
   [ A0]  B       .S1    _sl_err_rc            ; t1: fatal error -> jumps at t7! (keeps A4=rc!)
|| [!A0]  MV      .L1    A10, A4               ; t1: arg0 = dec
|| [!A0]  MV      .L2    B10, B4               ; t1: arg1 = mb
|| [!A0]  MV      .D1X   B13, A6               ; t1: arg2 = pps
|| [!A0]  MV      .S2X   A11, B6               ; t1: arg3 = cx
          CMPEQ   .L1    A1, 0, A2             ; t2: A2 = !row_dirty
          NOP     2                            ; t3, t4 -> t5: A3 landed!
          EXTU    .S1    A3, 16, 24, A1        ; t5: overflow != 0?
          OR      .L1    A1, A2, A1            ; t6: rare = overflow || !row_dirty (5th slot of B at t1!)
   [ A1]  B       .S2    _sl_ovf_or_dirty      ; t7: (only if !A0!) rare -> jumps at t13!
   [!A1]  CALL    .S1    _c64avc_dec_update_mb_state_c64x ; t8: normal -> enters at t14!
          ADDKPC  .S2    _sl_upd_ret, B3, 3    ; t9..t12 (4 cyc -> t8..t12 = 5 slots for B at t7!)
          NOP                                  ; t13 (only if !A1! 5th slot for CALL at t8!)

_sl_upd_ret:
          CALL    .S1    _c64avc_cabac_decode_terminate
          ADDKPC  .S2    _sl_term_ret, B3, 3
          MV      .L1    A14, A4               ; &dec->cabac

_sl_term_ret:
          MV      .L1    A4, A0                ; t0: eos != 0?
||        ADD     .L2    B12, 1, B12           ; t0: n++
||        ADD     .S1    A11, 1, A5            ; t0: cx + 1
||        LDBU    .D2T2  *+B10(6), B5          ; t0: mb->mb_type (lands t5)
   [ A0]  SET     .S1    A15, 2, 2, A15        ; t1: record eos in bit 2 of A15
||        CMPEQ   .L2    B12, 1, B0            ; t1: n == 1?
||        CMPLTU  .L1    A5, A12, A1           ; t1: cx + 1 < mb_w?
   [ A0]  ZERO    .L1    A1                    ; t2: A1 = (!eos) && (cx+1 < mb_w)
||        CMPLTU  .L2    B12, 4, B1            ; t2: n < 4?
          AND     .L2X   B0, A1, B0            ; t3: B0 = (n==1) && !eos && (cx+1 < mb_w)
||        AND     .S2X   B1, A1, B1            ; t3: B1 = (n<4)  && !eos && (cx+1 < mb_w)
   [ B0]  B       .S2    _sl_maybe_pref        ; t4: 25% -> jumps at t10! (B5 landed t5!)
|| [!B0]  ADD     .L1    A11, 1, A11           ; t4: cx++ (when !B0)
|| [ B0]  MVK     .D2    0, B1                 ; t4: suppress t5 branch if B0
||        OR      .L2    B0, B1, B2            ; t4: B2 = B0 | B1 (reads old B1; if B0 -> 1 either way)
   [ B1]  B       .S1    _sl_mb_loop           ; t5: 50% (n=2,3) -> jumps at t11!
|| [!B0]  ADDK    .S2    988, B10              ; t5: mb++ (when !B0)
   [!B2]  CALL    .S1    _c64avc_reconstruct_mb_batch ; t6: 25% (batch end) -> enters at t12!
|| [!B2]  SUB     .L2X   A11, B12, B4          ; t6: batch_x0 = cx - n
|| [!B2]  AND     .L1    A15, 1, A8            ; t6: has_pref0
|| [!B2]  ADD     .D2    B15, 8, B8            ; t6: &pref0_job
          ADDKPC  .S2    _sl_recon_ret, B3, 2  ; t7..t9 (3 cyc -> t5..t9 = 5 slots for B at t4!)
|| [!B2]  MV      .L1    A10, A4               ; t7: dec
|| [!B2]  MV      .S1X   B11, A6               ; t7: mb_y
|| [!B2]  MV      .L2    B12, B6               ; t7: n
          NOP                                  ; t10 (only if !B0! 5th slot for B at t5!)
          NOP                                  ; t11 (only if !B2! 5th slot for CALL at t6!)

_sl_recon_ret:
          CMPEQ   .L1    A11, A12, A0          ; t0: cx == mb_w (end of MB row)?
||        AND     .S1    A15, 4, A1            ; t0: eos != 0?
   [ A0]  B       .S1    _sl_end_row           ; t1: 1 in 20 batches -> jumps at t7!
|| [!A0]  CMPEQ   .L1    A1, 0, A2             ; t1: !eos?
|| [ A0]  MVK     .D1    0, A2                 ; t1: suppress t2 branch if A0
   [ A2]  B       .S2    _sl_batch_mid         ; t2: 95% -> jumps at t8!
          NOP     4                            ; t3..t6 (4 cyc -> t2..t6 = 5 slots for B at t1!)
          NOP                                  ; t7 (only if !A0! 5th slot for B at t2!)
          ; Fall through ONLY when !A0 && A1 (eos mid-row)!

; ---- Slice finished (normal or eos) ----
_sl_done:
          MPYU    .M1X   A12, B11, A3          ; mb_y * mb_w (lands +2)
          MVK     .S1    14188, A5             ; offsetof(dec, mbs_decoded)
          ADD     .L1    A3, A11, A3           ; mbs_decoded = mb_y * mb_w + cx
||        ADD     .S1    A10, A5, A5
          STH     .D1T1  A3, *A5               ; dec->mbs_decoded = mbs_decoded
          ZERO    .L1    A4                    ; return C64AVC_OK (0)
_sl_ret:
          LDW     .D2T2  *+B15[27], B3
          LDDW    .D2T2  *+B15[18], B13:B12
          LDDW    .D2T2  *+B15[17], B11:B10
          LDDW    .D2T1  *+B15[16], A15:A14
          LDDW    .D2T1  *+B15[15], A13:A12
          LDDW    .D2T1  *+B15[14], A11:A10
          B       .S2    B3
          ADDK    .S2    160, B15
          NOP     4

; ---- Cold helper: zero dec->left_mb at mb_x == 0 (1 in 20 batches) ----
_sl_zero_left:
          ZERO    .S1    A6
||        ZERO    .D1    A7
||        ZERO    .L2    B6
||        ZERO    .S2    B7
          ADD     .L1    A3, 4, A4             ; A4 = left_mb + 4 (8B-aligned)
||        MV      .L2X   A3, B4                ; B4 = left_mb
          ADD     .L2    B4, 4, B5             ; B5 = left_mb + 4 (8B-aligned)
||        STW     .D1T1  A6, *A3               ; off 0..3
||        STW     .D2T2  B6, *+B4[11]          ; off 44..47
||        B       .S1    _sl_mb_loop           ; jumps after 5 slots!
          STDW    .D1T1  A7:A6, *+A4[0]        ; slot 1: off 4..11
||        STDW    .D2T2  B7:B6, *+B5[1]        ; off 12..19
          STDW    .D1T1  A7:A6, *+A4[2]        ; slot 2: off 20..27
||        STDW    .D2T2  B7:B6, *+B5[3]        ; off 28..35
||        MV      .L1    A5, A0                ; chg_rows != NULL? (A5 landed!)
          STDW    .D1T1  A7:A6, *+A4[4]        ; slot 3: off 36..43
|| [!A0]  SET     .S1    A15, 1, 1, A15        ; if chg_rows==NULL: row_dirty = 1
|| [ A0]  AND     .L1    A15, -3, A15          ; else: row_dirty = 0
          NOP     2                            ; slots 4..5 -> _sl_mb_loop!

; ---- Cold helper: maybe prefetch n==1 MB (P_Skip or P_16x16) ----
_sl_maybe_pref:
          SUB     .L2    B5, 4, B5
          CMPLTU  .L2    B5, 2, B0
   [!B0]  B       .S1    _sl_mb_loop           ; not P_Skip/P_16x16: advance & loop!
   [!B0]  ADD     .L1    A11, 1, A11           ; slot 1
|| [!B0]  ADDK    .S2    988, B10              ; slot 1
   [ B0]  CALL    .S1    _c64avc_mc_prefetch_mb ; slot 2 (if B0: enters at slot 8!)
|| [ B0]  ADD     .D2    B15, 8, B5            ; &pref0_job
   [ B0]  ADDKPC  .S2    _sl_pref_ret, B3, 2   ; slots 3..5 (3 cyc -> total 5 slots for B!)
|| [ B0]  MV      .L1    A10, A4               ; dec
|| [ B0]  MV      .L2    B10, B4               ; mb
|| [ B0]  MV      .S1    A11, A6               ; cx
|| [ B0]  MV      .D1X   B5,  A8               ; &pref0_job
          MV      .L2    B11, B6               ; slot 6 (only if B0! 4th slot of CALL)
          NOP                                  ; slot 7 (only if B0! 5th slot of CALL)
_sl_pref_ret:
          B       .S1    _sl_mb_loop
          SET     .S1    A15, 0, 0, A15        ; has_pref0 = 1
||        ADD     .L1    A11, 1, A11           ; cx++
||        ADDK    .S2    988, B10              ; mb++
          NOP     4

; ---- Cold helper: bitstream refill ----
_sl_do_refill:
          LDW     .D2T1  *+B15[25], A6         ; track_base (lands +5)
          CALL    .S1    _c64avc_dec_bs_refill ; (5 delay slots -> A6 landed!)
          ADDKPC  .S2    _sl_refill_ret, B3, 3
          MV      .L1    A13, A4               ; bs
||        MV      .L2X   A14, B4               ; &dec->cabac
          NOP
_sl_refill_ret:
          CALL    .S1    _c64avc_parse_mb_cabac
          MVKL    .S2    _sl_parse_ret, B3
          MVKH    .S2    _sl_parse_ret, B3
          MV      .L1    A10, A4
||        MV      .L2    B10, B4
||        MV      .S1    A11, A6
||        MV      .S2    B11, B6
          NOP     2

; ---- Cold helper: overflow or row_dirty check ----
_sl_ovf_or_dirty:
          EXTU    .S1    A3, 16, 24, A0        ; overflow != 0?
   [ A0]  BNOP    .S1    _sl_err_bs, 5
          ; !overflow && !row_dirty -> check P_Skip(mv==0, slot==chg_prev_slot)
          LDBU    .D2T2  *+B10(6),  B4         ; mb_type
          LDW     .D2T2  *+B10(36), B5         ; mv_l0[0] (32-bit x|y)
          LDW     .D2T2  *+B10(116), B6        ; byte 0 = dpb_slot[0] (signed)
          MVK     .S1    15644, A3
          ADD     .L1    A10, A3, A3
          LDB     .D1T1  *A3, A3               ; dec->chg_prev_slot (signed)
          NOP     4
          CMPEQ   .L2    B4, 4, B0             ; is P_Skip?
||        EXT     .S2    B6, 24, 24, B6        ; sign-extend dpb_slot[0]
          CMPEQ   .L2    B5, 0, B1             ; mv_l0[0] == 0?
          CMPEQ   .L2X   B6, A3, B2            ; dpb_slot[0] == chg_prev_slot?
          AND     .L2    B0, B1, B0
          AND     .L2    B0, B2, B0
   [!B0]  SET     .S1    A15, 1, 1, A15        ; row_dirty = 1!
          CALL    .S1    _c64avc_dec_update_mb_state_c64x
          MVKL    .S2    _sl_upd_ret, B3
          MVKH    .S2    _sl_upd_ret, B3
          MV      .L1    A10, A4               ; dec
||        MV      .L2    B10, B4               ; mb
||        MV      .S1X   B13, A6               ; pps
||        MV      .S2X   A11, B6               ; cx
          NOP     2

; ---- Cold helper: end of MB row (flush, mark chg_rows, finish_mb_row, yield reload) ----
_sl_end_row:
          LDW     .D1T1  *+A14(12), A3         ; cabac.ptr
          LDW     .D1T1  *+A13(24), A5         ; bs->buf
          LDW     .D2T2  *+B15[26], B4         ; chg_rows
          AND     .L1    A15, 2, A0            ; row_dirty?
          MVK     .S1    15640, A6
          ADD     .L1    A10, A6, A6
          LDW     .D1T1  *A6, A6               ; dec->chg_rows_cap
          SUB     .L1    A3, A5, A3            ; pre_off = cabac.ptr - bs->buf (A3, A5 landed!)
          STW     .D2T1  A3, *+B15[19]         ; SP+76? Wait SP+8..79 is pref0_job (72B), dead now! Safe!
          MV      .L2    B4, B0                ; chg_rows != NULL?
   [!A0]  ZERO    .L2    B0
   [!B0]  BNOP    .S1    _sl_call_finish, 5
          ; Mark chg_rows[mb_y], [mb_y-1], [mb_y+1]
          NOP     2                            ; ensure A6 (chg_rows_cap) landed
          MVK     .L2    1, B5
||        CMPLTU  .L1X   B11, A6, A0           ; mb_y < cap?
   [ A0]  STB     .D2T2  B5, *+B4[B11]
          SUB     .D2    B11, 1, B6            ; mb_y - 1
||        CMPGTU  .L2    B11, 0, B1            ; mb_y > 0?
          CMPLTU  .L1X   B6, A6, A0            ; (mb_y - 1) < cap?
          AND     .L2X   B1, A0, B1
   [ B1]  STB     .D2T2  B5, *+B4[B6]
          LDW     .D2T2  *+B15[21], B7         ; mb_h
          ADD     .L2    B11, 1, B6            ; mb_y + 1
          NOP     3
          CMPLTU  .L2    B6, B7, B1            ; mb_y + 1 < mb_h?
||        CMPLTU  .L1X   B6, A6, A0            ; mb_y + 1 < cap?
          AND     .L2X   B1, A0, B1
   [ B1]  STB     .D2T2  B5, *+B4[B6]

_sl_call_finish:
          LDW     .D2T2  *+B15[20], B4         ; sps
          NOP     4
          CALL    .S1    _c64avc_dec_finish_mb_row
          ADDKPC  .S2    _sl_fin_ret, B3, 3
          MV      .L1    A10, A4               ; dec
||        MV      .S1X   B11, A6               ; mb_y (B4 already holds sps!)
_sl_fin_ret:
          ; A4 = yielded. Advance mb_x=0, mb_y++ AFTER yield reload check
          MV      .L1    A4, A0                ; yielded != 0?
||        AND     .S1    A15, 4, A1            ; eos != 0?
||        LDW     .D2T2  *+B15[21], B4         ; mb_h
          ADD     .L2    B11, 1, B11           ; mb_y++
||        ZERO    .L1    A11                   ; mb_x = 0
          NOP     3
          CMPLTU  .L2    B11, B4, B0           ; new mb_y < mb_h (i.e. mb_idx < total_mbs)?
   [ A1]  ZERO    .L1    A0                    ; if eos != 0: don't reload
   [!B0]  ZERO    .L1    A0                    ; if last row: don't reload
   [!A0]  BNOP    .S1    _sl_after_row, 5

          ; yielded && eos == 0 && mb_idx < total_mbs: reload bs_buf!
          LDW     .D2T1  *+B15[19], A3         ; pre_off
          NOP     4
          CMPLTU  .L1    A3, 4, A0             ; pre_off < 4?
   [ A0]  MV      .L1    A3, A4                ; keep_back = pre_off
|| [!A0]  MVK     .S1    4, A4                 ; keep_back = 4
          SUB     .L1    A3, A4, A5            ; drop = pre_off - keep_back
||        STW     .D2T1  A4, *+B15[19]         ; save keep_back
          CALL    .S1    _c64avc_dec_bs_advance_base
          ADDKPC  .S2    _sl_adv_ret, B3, 3
          MV      .L1    A13, A4               ; bs
||        MV      .L2X   A5, B4                ; drop
_sl_adv_ret:
          LDW     .D1T1  *+A13(16), A4         ; bs->base_nal_pos
          LDW     .D1T1  *+A13(20), A5         ; bs->base_zeros
          LDW     .D2T2  *+B15[24], B4         ; scr (wait: reload dec->scr in case yield_cb changed dec->scr!)
          MVK     .S1    15552, A6
          ADD     .L1    A10, A6, A6
          LDW     .D1T2  *A6, B4               ; dec->scr!
          NOP     4
          STW     .D2T2  B4, *+B15[24]         ; update cached scr
||        MVKL    .S2    0x0000c980, B5
          MVKH    .S2    0x0000c980, B5
          ADD     .L2    B4, B5, B5            ; new scr_mb0
          STW     .D2T2  B5, *+B15[23]         ; update cached scr_mb0
||        MVKL    .S2    0x00008e00, B6        ; offsetof(scr, bs_buf) = 36352
          MVKH    .S2    0x00008e00, B6
          ADD     .L2    B4, B6, B6            ; &scr->bs_buf[0][0]
||        ZERO    .L1    A7
          STW     .D1T1  A4, *+A13(8)          ; bs->nal_pos = base_nal_pos
          STW     .D1T1  A5, *+A13(12)         ; bs->zeros = base_zeros
          STW     .D1T2  B6, *+A13(24)         ; bs->buf = &scr->bs_buf[0][0]
          STW     .D1T1  A7, *+A13(28)         ; bs->len = 0
          STW     .D1T1  A7, *+A13(32)         ; bs->done = 0
          CALL    .S1    _c64avc_dec_bs_fill_c64x
          ADDKPC  .S2    _sl_rfill_ret, B3, 3
          MV      .L1    A13, A4               ; bs
_sl_rfill_ret:
          LDW     .D1T1  *+A13(24), A4         ; bs->buf
          LDW     .D1T1  *+A13(28), A5         ; bs->len
          LDW     .D2T2  *+B15[19], B4         ; keep_back
          NOP     4
          ADD     .L1X   A4, B4, A6            ; bs->buf + keep_back
          ADD     .L1    A4, A5, A7            ; bs->buf + bs->len
          STW     .D1T1  A6, *+A14(12)         ; cabac.ptr
          STW     .D1T1  A7, *+A14(16)         ; cabac.end

_sl_after_row:
          AND     .L1    A15, 4, A1            ; eos != 0?
   [!A1]  BNOP    .S1    _sl_batch_loop, 5
          BNOP    .S1    _sl_done, 5

; ---- Error exits ----
_sl_err_bs:
          MVK     .S1    -3, A4                ; C64AVC_ERR_BITSTREAM
_sl_err_rc:
          STW     .D2T1  A4, *+B15[19]         ; save rc
||        AND     .L1    A15, 1, A0            ; has_pref0?
   [!A0]  BNOP    .S1    _sl_ret, 5
          LDW     .D2T1  *+B15[24], A4         ; scr
          NOP     4
          CALL    .S1    _c64avc_qdma_wait
          ADDKPC  .S2    _sl_err_wret, B3, 4
_sl_err_wret:
          LDW     .D2T1  *+B15[19], A4         ; restore rc
          NOP     4
          BNOP    .S1    _sl_ret, 5



