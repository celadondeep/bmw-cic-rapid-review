; c64avc_qdma_c64x.asm: Hand-scheduled DM642 C64x assembly for hot QDMA routines.
;   - _c64avc_qdma_copy_2d: 16-cycle zero-frame fast path for 2DS / 2DD (all 32/16/8-bit alignments)
;   - _c64avc_qdma_wait:    23-cycle zero-frame marker submission + completion poll
;
; Target: plain DM642 C64x (-mv6400), COFF ABI, far data/const. 0 B14, 0 SPLOOP.
; Struct offsets verified by compile-time assertions in c64avc_qdma.c:
;   offsetof(c64avc_l2scr_t, qdma_marker_src) == 56304 (14076 * 4)
;   offsetof(c64avc_l2scr_t, qdma_marker_dst) == 56336 (56304 + 32)

        .if !$isdefed("C64AVC_QDMA_CPU")

        .global _c64avc_qdma_copy_2d
        .global _c64avc_qdma_wait
        .global _c64avc_qdma_copy_1d

; =============================================================================
; void c64avc_qdma_copy_2d(void *dst [A4], uint32_t dst_stride [B4],
;                          const void *src [A6], uint32_t src_stride [B6],
;                          uint32_t row_bytes [A8], uint32_t n_rows [B8])
; =============================================================================
        .sect   ".c64avc_hot:_c64avc_qdma_copy_2d"
        .clink
_c64avc_qdma_copy_2d:
          CMPEQ   .L2X   B4, A8, B0            ; c1: B0 = (dst_stride == row_bytes)
||        CMPEQ   .L1X   B6, A8, A0            ; c1: A0 = (src_stride == row_bytes)
||        SUB     .D2    B8, 1, B9             ; c1: B9 = n_rows - 1
||        OR      .S1    A4, A6, A5            ; c1: A5 = dst | src
||        MVKL    .S2    0x02000004, B7        ; c1: QDMA_QSRC lo
||        MV      .D1    A8, A1                ; c1: A1 = row_bytes

   [ B0]  MV      .L2    B6, B5                ; c2: pitch = src_stride (2DS)
|| [!B0]  MV      .D2    B4, B5                ; c2: pitch = dst_stride (2DD)
||        OR      .S1    A5, A8, A5            ; c2: dst | src | row_bytes
||        MVKH    .S2    0x02000004, B7        ; c2: B7 = 0x02000004
||        CMPEQ   .L1    A1, 0, A2             ; c2: A2 = (row_bytes == 0)
||        MVK     .D1    1, A9                 ; c2: A9 = 0x00000001 (QDMA_OPT lo)

          XOR     .L1X   A0, B0, A1            ; c3: A1 = 2DS ^ 2DD (strictly one)
||        SHRU    .S1    A8, 16, A7            ; c3: row_bytes > 65535
||        SUB     .S2X   B5, A8, B5            ; c3: gap = pitch - row_bytes (SPRU234C 1.4.2.2 FS=1)
||        CMPEQ   .L2    B9, 0, B1             ; c3: n_rows == 1

          OR      .L1    A2, A7, A7            ; c4: row_bytes_bad
||        XOR     .S1    A1, 1, A1             ; c4: mode_bad = !(2DS ^ 2DD)
||        SHRU    .S2    B5, 15, B17           ; c4: gap < 0 || gap > 32767
||        MV      .D2X   A4, B19               ; c4: B19 = dst (for T2 store)

          OR      .L1    A1, A7, A7            ; c5: mode_bad | row_bytes_bad
||        OR      .S1X   A5, B5, A5            ; c5: dst | src | row_bytes | gap (B5 from c3 -> 0 XP)
||        OR      .L2    B1, B17, B1           ; c5: (n_rows==1) | gap_bad
||        SHRU    .S2    B9, 16, B2            ; c5: (n_rows-1) >> 16 (catches 0 and >65536)
||        ZERO    .D2    B18                   ; c5: es_opt = 0 (32-bit)

          AND     .L1    A5, 3, A0             ; c6: align = (s|d|row_bytes|gap) & 3
||        SHRU    .S1    A8, 2, A5             ; c6: elecnt = row_bytes >> 2
||        OR      .L2    B1, B2, B1            ; c6: n_rows_bad | gap_bad
||        SHL     .S2    B5, 16, B17           ; c6: QIDX = gap << 16
||        MV      .D1X   B7, A3                ; c6: A3 = 0x02000004 (B7 from c2 -> 0 XP)

          AND     .S1    A0, 1, A1             ; c7: align & 1
||        SHL     .S2    B9, 16, B16           ; c7: (n_rows - 1) << 16

          OR      .L1X   A7, B1, A2            ; c8: A2 != 0 -> slow path (B1 from c6 -> 0 XP)
|| [ A0]  MVKH    .S2    0x08000000, B18       ; c8: align != 0 -> ES16

   [ A2]  B       .S1    _qdma2d_slow          ; c9: branch to slow path (delay slots c10..c14)
|| [!A2]  MVC     .S2    CSR, B20              ; c9: save CSR

   [ A0]  SHRU    .S1    A8, 1, A5             ; c10: align != 0 -> elecnt = row_bytes >> 1
|| [ A1]  MVKH    .S2    0x10000000, B18       ; c10: align & 1 -> ES8
||        AND     .L2    -2, B20, B21          ; c10: CSR & ~GIE

   [ B0]  MVKH    .S1    0x65200000, A9        ; c11: 2DS opt hi (0x65200001)
|| [!A2]  MVC     .S2    B21, CSR              ; c11: disable GIE
|| [ A1]  MV      .L1    A8, A5                ; c11: align & 1 -> elecnt = row_bytes
||        AND     .L2    1, B20, B20           ; c11: saved GIE bit

   [!A2]  STW     .D1T1  A6, *A3               ; c12: QSRC = src
|| [!A2]  STW     .D2T2  B17, *+B7[3]          ; c12: QIDX = gap << 16
||        OR      .L1X   B16, A5, A5           ; c12: QCNT = ((n_rows-1)<<16) | elecnt
|| [!B0]  MVKH    .S1    0x61A00000, A9        ; c12: 2DD opt hi (0x61A00001)
|| [!A2]  B       .S2    B3                    ; c12: return (delay slots c13..c17)

   [!A2]  STW     .D1T1  A5, *+A3[1]           ; c13: QCNT
|| [!A2]  STW     .D2T2  B19, *+B7[2]          ; c13: QDST = dst
||        OR      .L1X   A9, B18, A9           ; c13: QSOPT = opt | es_opt

   [!A2]  STW     .D1T1  A9, *+A3[7]           ; c14: QSOPT (triggers QDMA); end of c9 branch shadow

          MVC     .S2    CSR, B21              ; c15: read CSR (only reached if !A2)
          OR      .L2    B21, B20, B21         ; c16: merge saved GIE
          MVC     .S2    B21, CSR              ; c17: restore GIE; returns to B3

; ---- Slow path: row_bytes==0, n_rows<=1, 1D contiguous, equal strides, or per-row fallback ----
; Inputs A4(dst), B4(dst_stride), A6(src), B6(src_stride), A8(row_bytes), B8(n_rows), B3 intact.
_qdma2d_slow:
          CMPEQ   .L1    A8, 0, A0             ; row_bytes == 0?
||        CMPEQ   .L2    B8, 0, B0             ; n_rows == 0?
          OR      .L1X   A0, B0, A0
||        CMPEQ   .L2    B8, 1, B1             ; n_rows == 1?
   [ A0]  BNOP    .S2    B3, 5                 ; if row_bytes==0 || n_rows==0: return
          CMPEQ   .L2X   B4, A8, B2            ; dst_stride == row_bytes
||        CMPEQ   .L1X   B6, A8, A1            ; src_stride == row_bytes
          AND     .L1X   A1, B2, A1            ; both packed
          OR      .L1X   A1, B1, A0            ; 1D case?

   [ A0]  B       .S1    _qdma2d_1d            ; ds0: 1D contiguous -> copy_1d(dst, src, row_bytes*n_rows)
||        MPYU    .M1X   A8, B8, A5            ; ds0: lo*lo (lands ds2)
||        MPYLH   .M2X   B8, A8, B5            ; ds0: hi(B8)*lo(A8) (lands ds2)

          MPYLH   .M1X   A8, B8, A7            ; ds1: hi(A8)*lo(B8) (lands ds3)
||        CMPEQ   .L2    B6, B4, B0            ; ds1: src_stride == dst_stride?
||        SUB     .S2X   B6, A8, B17           ; ds1: gap = src_stride - row_bytes (SPRU234C 1.4.2.2 FS=1)

          SHRU    .S1    A8, 16, A2            ; ds2: row_bytes > 65535?
||        SUB     .D2    B8, 1, B9             ; ds2: n_rows - 1
||        XOR     .L2    B0, 1, B0             ; ds2: !(src_stride == dst_stride)
||        SHRU    .S2    B17, 15, B1           ; ds2: gap < 0 || gap > 32767?

          ADD     .L1X   A7, B5, A7            ; ds3: cross hi*lo sum
||        SHRU    .S2    B9, 16, B2            ; ds3: (n_rows-1) > 65535?
||        OR      .L2    B0, B1, B1

          SHL     .S1    A7, 16, A7            ; ds4
||        OR      .L2    B1, B2, B1

          ADD     .L1    A5, A7, A7            ; ds5: A7 = row_bytes * n_rows (for _qdma2d_1d)
||        OR      .L2X   A2, B1, B0            ; ds5: B0 != 0 -> per-row 1D loop

   [ B0]  BNOP    .S2    _qdma2d_per_row, 5    ; if not equal-stride 2DS|2DD -> per-row loop

; Equal-stride 2DS|2DD single QDMA submit (B0 == 0):
          OR      .L1    A4, A6, A5
          OR      .L1    A5, A8, A5
          OR      .L1X   A5, B6, A5
          AND     .L1    A5, 3, A1             ; align & 3
||        SHRU    .S1    A8, 2, A2             ; elecnt = row_bytes >> 2
||        MVKL    .S2    0x65A00001, B18       ; QDMA_OPT_BASE | 2DS | 2DD
          AND     .L1    A1, 1, A7             ; align & 1
||        MVKH    .S2    0x65A00001, B18
          SHL     .S2    B9, 16, B16           ; (n_rows - 1) << 16
||        ZERO    .L2    B19
   [ A1]  SHRU    .S1    A8, 1, A2             ; align != 0 -> row_bytes >> 1
|| [ A1]  MVKH    .S2    0x08000000, B19       ; ES16
||        MV      .L1    A7, A1                ; A1 = align & 1
          MVKL    .S2    0x02000004, B7
|| [ A1]  MV      .L1    A8, A2                ; elecnt = row_bytes
   [ A1]  MVKH    .S2    0x10000000, B19       ; ES8
          MVKH    .S2    0x02000004, B7
||        OR      .L2    B18, B19, B18         ; QSOPT
          OR      .L2X   B16, A2, B16          ; QCNT
||        SHL     .S2    B17, 16, B17          ; QIDX = (src_stride - row_bytes) << 16
          MVC     .S2    CSR, B20
          AND     .L2    -2, B20, B21
          MVC     .S2    B21, CSR
          STW     .D2T1  A6, *B7               ; QSRC = src
          STW     .D2T2  B16, *+B7[1]          ; QCNT
          STW     .D2T1  A4, *+B7[2]           ; QDST = dst
          STW     .D2T2  B17, *+B7[3]          ; QIDX
          STW     .D2T2  B18, *+B7[7]          ; QSOPT
          AND     .L2    1, B20, B20
          MVC     .S2    CSR, B21
          OR      .L2    B21, B20, B21
          MVC     .S2    B21, CSR
          BNOP    .S2    B3, 5

; 1D contiguous case: call _c64avc_qdma_copy_1d(dst [A4], src [B4=A6], bytes [A6=A7])
_qdma2d_1d:
          STW     .D2T2  B3, *B15--[2]
          CALL    .S1    _c64avc_qdma_copy_1d
          ADDKPC  .S2    _qdma2d_1d_ret, B3, 3
          MV      .L2X   A6, B4
||        MV      .L1    A7, A6
_qdma2d_1d_ret:
          LDW     .D2T2  *++B15[2], B3
          NOP     4
          BNOP    .S2    B3, 5

; Per-row 1D fallback: for r = 0..n_rows-1: c64avc_qdma_copy_1d(dst, src, row_bytes)
_qdma2d_per_row:
          STW     .D2T2  B3, *B15--[8]         ; SP -= 32 (8-byte aligned; saved B3 at SP+32)
          STDW    .D2T1  A11:A10, *+B15[1]     ; SP+8
          STDW    .D2T1  A13:A12, *+B15[2]     ; SP+16
          STDW    .D2T2  B11:B10, *+B15[3]     ; SP+24
          STW     .D2T2  B12, *+B15[1]         ; SP+4 (free slot)
          MV      .L1    A4, A10               ; A10 = dp
||        MV      .L2X   A6, B10               ; B10 = sp
||        MV      .S1X   B4, A11               ; A11 = dst_stride
||        MV      .S2    B6, B11               ; B11 = src_stride
||        MV      .D1    A8, A12               ; A12 = row_bytes
||        MV      .D2    B8, B12               ; B12 = n_rows
_qdma2d_row_loop:
          CALL    .S1    _c64avc_qdma_copy_1d
          ADDKPC  .S2    _qdma2d_row_ret, B3, 3
          MV      .L1    A10, A4
||        MV      .L2    B10, B4
||        MV      .S1    A12, A6
_qdma2d_row_ret:
          ADD     .L1    A10, A11, A10
||        ADD     .L2    B10, B11, B10
||        SUB     .S2    B12, 1, B12
          MV      .L2    B12, B0
   [ B0]  BNOP    .S1    _qdma2d_row_loop, 5
          LDW     .D2T2  *+B15[1], B12
          LDDW    .D2T2  *+B15[3], B11:B10
          LDDW    .D2T1  *+B15[2], A13:A12
          LDDW    .D2T1  *+B15[1], A11:A10
          LDW     .D2T2  *++B15[8], B3
          NOP     4
          BNOP    .S2    B3, 5

; =============================================================================
; void c64avc_qdma_wait(c64avc_l2scr_t *scr [A4])
; =============================================================================
        .sect   ".c64avc_hot:_c64avc_qdma_wait"
        .clink
_c64avc_qdma_wait:
          MV      .L1    A4, A0                ; c1: A0 = scr
||        MVK     .S1    14076, A3             ; c1: offsetof(qdma_marker_src) / 4 = 56304 / 4
||        MVKL    .S2    0x02000004, B4        ; c1: QDMA_QSRC lo
||        MVK     .L2    1, B6                 ; c1: QCNT = 1
||        ZERO    .D2    B7                    ; c1: QIDX = 0

          ADDAW   .D1    A0, A3, A5            ; c2: A5 = msrc
||        MVKL    .S1    0x02000004, A3        ; c2: QDMA_QSRC lo (A-side)
||        MVKH    .S2    0x02000004, B4        ; c2: B4 = 0x02000004

   [ A0]  LDW     .D1T1  *A5, A4               ; c3: A4 = *msrc (lands c8)
|| [!A0]  B       .S2    B3                    ; c3: if (!scr) return (delay slots c4..c8)
||        MVKH    .S1    0x02000004, A3        ; c3: A3 = 0x02000004

   [ A0]  MVC     .S2    CSR, B8               ; c4: save CSR
||        MVKL    .S1    0x61200001, A7        ; c4: QDMA_OPT_BASE lo
||        ADDAD   .D1    A5, 4, A6             ; c4: A6 = mdst = msrc + 32 (4*8)

          AND     .L2    -2, B8, B9            ; c5: CSR & ~GIE
||        MVKH    .S1    0x61200001, A7        ; c5: A7 = 0x61200001
||        AND     .S2    1, B8, B8             ; c5: saved GIE bit

   [ A0]  MVC     .S2    B9, CSR               ; c6: disable GIE

   [ A0]  STW     .D1T1  A5, *A3               ; c7: QSRC = msrc
|| [ A0]  STW     .D2T2  B6, *+B4[1]           ; c7: QCNT = 1

   [ A0]  STW     .D1T1  A6, *+A3[2]           ; c8: QDST = mdst
|| [ A0]  STW     .D2T2  B7, *+B4[3]           ; c8: QIDX = 0
||        ADD     .L1    1, A4, A0             ; c8: seq = *msrc + 1 (old A0 gates STW; !scr returns here)

   [!A0]  MVK     .L1    1, A0                 ; c9: if (seq == 0) seq = 1

          STW     .D1T1  A0, *A5               ; c10: *msrc = seq

          STW     .D1T1  A7, *+A3[7]           ; c11: QSOPT = 0x61200001 (triggers QDMA)

          LDW     .D1T1  *A6, A4               ; c12: A4 = *mdst (lands c17)
||        MVC     .S2    CSR, B5               ; c12: read CSR

          OR      .L2    B5, B8, B5            ; c13: merge saved GIE
          MVC     .S2    B5, CSR               ; c14: restore GIE
          NOP     2                            ; c15..c16
          CMPEQ   .L1    A4, A0, A1            ; c17: *mdst == seq?
   [ A1]  BNOP    .S2    B3, 5                 ; c18..c23: if done, return!

_qdma_wait_poll:
          LDW     .D1T1  *A6, A4
          NOP     4
          CMPEQ   .L1    A4, A0, A1
   [!A1]  BNOP    .S1    _qdma_wait_poll, 5
          BNOP    .S2    B3, 5

        .endif
