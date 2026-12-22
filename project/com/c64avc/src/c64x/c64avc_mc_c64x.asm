; c64avc_mc_c64x.asm: Hand-scheduled C64x (DM642, -mv6400) VLIW assembly for H.264 Motion Compensation.
;
; COFF ABI, far data/const. 0 B14 references, 0 SPLOOP.
; Every hot function lives in .sect ".c64avc_hot:_<funcname>".
;
; Implemented kernels:
;   - _c64avc_mc_chroma_nv12    : 1/8-pel NV12 bilinear chroma MC (full-pel, 1D-H, 1D-V, 2D)
;   - _c64avc_mc_luma           : 6-tap quarter-pel luma MC (full-pel, 1D-H, 1D-V, diag, center-j)
;   - _c64avc_mc_count_run_c64x : consecutive identical-MV P_Skip/P_16x16 run counter
;   - _c64avc_mc_job_run_c64x   : inter MC job executor (16-wide strip dispatch + cold gray/WP)
;   - _c64avc_mc_job_submit_c64x: coordinate clamp + hardware 2D QDMA Y/UV submit (DM642)

; ============================================================================
; void c64avc_mc_chroma_nv12(const uint8_t *src, uint32_t src_stride,
;                            uint8_t *dst, uint32_t dst_stride,
;                            int w, int h, int dx, int dy)
;
; Args (TI COFF ABI):
;   A4  = src        (4B aligned; 8B aligned when dx==0 && w>=4)
;   B4  = src_stride (multiple of 4; multiple of 8 when dx==0 && w>=4)
;   A6  = dst        (min(8, 2*w) aligned)
;   B6  = dst_stride (multiple of 16)
;   A8  = w          in {2, 4, 8}  (w_bytes = 2*w in {4, 8, 16})
;   B8  = h          in {2, 4, 8}  (always even, >= 2)
;   A10 = dx         in 0..7       (callee-saved; never modified)
;   B10 = dy         in 0..7       (callee-saved; never modified)
;
; Zero stack frame, zero callee-saved registers modified.
; ============================================================================
        .sect   ".c64avc_hot:_c64avc_mc_chroma_nv12"
        .global _c64avc_mc_chroma_nv12
_c64avc_mc_chroma_nv12:
        ; cyc 0: classify full-pel vs sub-pel and prep full-pel w=8 strides/ptrs
        OR      .L2X    A10, B10, B0            ; B0 = dx | dy (0 => full-pel; X2=A10)
||      CMPEQ   .L1     A8, 8, A1               ; A1 = (w == 8) -> 16B/row
||      SHRU    .S2     B4, 3, B5               ; B5 = src_stride >> 3
||      SHRU    .S1X    B4, 3, A5               ; A5 = src_stride >> 3 (X1=B4)
||      ADD     .D1     A4, 8, A7               ; A7 = src + 8

        ; cyc 1: branch to sub-pel if B0!=0; A0 = A1|B0 (0 iff fp && w!=8)
   [B0] B       .S1     _chr_subpel             ; takes effect after cyc 6 (at cyc 7)
||      OR      .L1X    A1, B0, A0              ; A0 == 0 iff (fp && w != 8)
|| [B0] ZERO    .D1     A1                      ; A1 == 1 iff (fp && w == 8)
||      SHRU    .S2     B6, 3, B30              ; B30 = dst_stride >> 3
||      ADD     .D2X    A6, 8, B9               ; B9 = dst + 8 (X2=A6)
||      SUB     .L2     B8, 4, B1               ; B1 = h - 4 (for w==8 ii=2 loop)

        ; cyc 2: branch to fp w=4/2 if !A0 (mutually exclusive with [B0] B!)
  [!A0] B       .S2     _chr_fp_w42             ; takes effect after cyc 7 (at cyc 8)
||      SHRU    .S1X    B6, 3, A9               ; A9 = dst_stride >> 3
||      CMPEQ   .L1     A8, 4, A2               ; A2 = (w == 4)
||      CMPEQ   .L2     B8, 2, B2               ; B2 = (h == 2)
||      MV      .D2X    A7, B7                  ; B7 = src + 8 (X2=A7, wrote cyc 0 -> no XP)

        ; cyc 3 (t=0 for fp w=8): prolog 0 of fp w=8 (predicated on A1)
   [A1] LDDW    .D1T1   *A4++[A5], A17:A16      ; row 0 lo (lands cyc 8)
|| [A1] LDDW    .D2T2   *B7++[B5], B17:B16      ; row 0 hi (lands cyc 8)
|| [A1] BDEC    .S2     _chr_fp16_lp, B1        ; lands cyc 9 (t=6)
||      SUB     .L1     8, A10, A21             ; (subpel) wx0 = 8 - dx
||      SUB     .L2     8, B10, B22             ; (subpel) wy0 = 8 - dy
||      SHRU    .S1     A8, 1, A0               ; (subpel) w_strips = w >> 1

        ; cyc 4 (t=1 for fp w=8)
        CMPEQ   .L2     B8, 4, B19              ; (fp42) h == 4
||      SHRU    .S1X    B4, 2, A20              ; (fp2/subpel) src_stride >> 2
|| [A1] MVC     .S2     CSR, B31                ; (fp w=8) save CSR (B31 free in fp)

        ; cyc 5 (t=2 for fp w=8): prolog 1 of fp w=8
   [A1] LDDW    .D1T1   *A4++[A5], A17:A16      ; row 1 lo (lands cyc 10)
|| [A1] LDDW    .D2T2   *B7++[B5], B17:B16      ; row 1 hi (lands cyc 10)
|| [A1] BDEC    .S2     _chr_fp16_lp, B1        ; lands cyc 11 (t=8)
||      MV      .L2X    A6, B21                 ; (fp42) dst
||      SHRU    .S1X    B4, 1, A3               ; (subpel) src_stride >> 1

        ; cyc 6 (t=3 for fp w=8) -> _chr_subpel lands next if B0 != 0
        SHRU    .S2     B6, 2, B20              ; (fp2/subpel) dst_stride >> 2
|| [A1] AND     .L2     -2, B31, B18            ; (fp w=8) clear GIE (B18 free in fp)

        ; cyc 7 (t=4 for fp w=8) -> _chr_fp_w42 lands next if !A0
   [A1] LDDW    .D1T1   *A4++[A5], A17:A16      ; row 2 lo (lands cyc 12)
|| [A1] LDDW    .D2T2   *B7++[B5], B17:B16      ; row 2 hi (lands cyc 12)
|| [A1] BDEC    .S2     _chr_fp16_lp, B1        ; lands cyc 13 (t=10)

        ; cyc 8 (t=5 for fp w=8): store row 0
        STDW    .D1T1   A17:A16, *A6++[A9]      ; store row 0 lo
||      STDW    .D2T2   B17:B16, *B9++[B30]     ; store row 0 hi
||      MVC     .S2     B18, CSR                ; GIE=0 before _chr_fp16_lp (in BDEC delay slot)

_chr_fp16_lp:                                   ; ii=2 kernel (16B/row, h>=4)
        LDDW    .D1T1   *A4++[A5], A17:A16      ; load row k lo
||      LDDW    .D2T2   *B7++[B5], B17:B16      ; load row k hi
||      BDEC    .S2     _chr_fp16_lp, B1        ; loop control

        STDW    .D1T1   A17:A16, *A6++[A9]      ; store row k-2 lo
||      STDW    .D2T2   B17:B16, *B9++[B30]     ; store row k-2 hi

        ; Epilog: store last 2 rows and return
        RET     .S2     B3                      ; returns in 6 cycles
        STDW    .D1T1   A17:A16, *A6++[A9]      ; store row h-2 lo
||      STDW    .D2T2   B17:B16, *B9++[B30]     ; store row h-2 hi
        MVC     .S2     B31, CSR                ; restore CSR (in RET delay slot)
        STDW    .D1T1   A17:A16, *A6++[A9]      ; store row h-1 lo
||      STDW    .D2T2   B17:B16, *B9++[B30]     ; store row h-1 hi
        NOP             2

; ---- Full-pel w=4 (8B/row, h in {2,4,8}) and w=2 (4B/row, h in {2,4}) ----
_chr_fp_w42:
        ; Live: A4=src, A5=s>>3, A20=s>>2, B21=dst, B16=d>>3, B20=d>>2, A2=(w==4), B2=(h==2), B19=(h==4)
  [!A2] B       .S1     _chr_fp_w2              ; w == 2 (lands at +6)
|| [A2] LDDW    .D1T1   *A4++[A5], A17:A16      ; r0 (lands +5)
||      AND     .L2X    A2, B2, B0              ; w==4 && h==2
||      ANDN    .L1X    A2, B2, A1              ; w==4 && h>=4

   [A2] LDDW    .D1T2   *A4++[A5], B23:B22      ; r1 (lands +6)
||      AND     .L2X    A2, B19, B1             ; w==4 && h==4

   [B0] RET     .S2     B3                      ; w==4, h==2 -> returns after +7
|| [A1] LDDW    .D1T1   *A4++[A5], A19:A18      ; r2 (lands +7)

   [A1] LDDW    .D1T2   *A4++[A5], B25:B24      ; r3 (lands +8)
||      OR      .L2     B2, B19, B7             ; h <= 4

   [B1] RET     .S2     B3                      ; w==4, h==4 -> returns after +9
||      ANDN    .L1X    A2, B7, A0              ; w==4 && h==8

   [A2] STDW    .D2T1   A17:A16, *B21++[B30]    ; store r0 (T1)
|| [A0] LDDW    .D1T2   *A4++[A5], B27:B26      ; r4 (T2, lands +10)

        ; (+6: if !A2, _chr_fp_w2 takes effect right before here)
        STDW    .D2T2   B23:B22, *B21++[B30]    ; store r1 (T2)
|| [A0] LDDW    .D1T1   *A4++[A5], A21:A20      ; r5 (T1, lands +11)

   [A1] STDW    .D2T1   A19:A18, *B21++[B30]    ; store r2 (T1)
|| [A0] LDDW    .D1T2   *A4++[A5], B29:B28      ; r6 (T2, lands +12)

        ; (+8: if w==4 && h==2, RET returned right before here)
        STDW    .D2T2   B25:B24, *B21++[B30]    ; store r3 (T2)
|| [A0] LDDW    .D1T1   *A4++[A5], A23:A22      ; r7 (T1, lands +13)

   [A0] RET     .S2     B3                      ; w==4, h==8 -> returns after +14

        ; (+10: if w==4 && h==4, RET returned right before here)
        STDW    .D2T2   B27:B26, *B21++[B30]    ; store r4
        STDW    .D2T1   A21:A20, *B21++[B30]    ; store r5
        STDW    .D2T2   B29:B28, *B21++[B30]    ; store r6
        STDW    .D2T1   A23:A22, *B21++[B30]    ; store r7
        NOP

_chr_fp_w2:                                     ; 4B/row, h in {2, 4}
        LDW     .D1T1   *A4++[A20], A16         ; r0 (lands +5)
        LDW     .D1T2   *A4++[A20], B16         ; r1 (lands +6)
|| [B2] RET     .S2     B3                      ; h==2 -> returns after +6
  [!B2] LDW     .D1T1   *A4++[A20], A17         ; r2 (lands +7)
  [!B2] LDW     .D1T2   *A4++[A20], B17         ; r3 (lands +8)
||[!B2] RET     .S2     B3                      ; h==4 -> returns after +8
        NOP
        STW     .D2T1   A16, *B21++[B20]        ; store r0
        STW     .D2T2   B16, *B21++[B20]        ; store r1 (h==2 returns after here)
        STW     .D2T1   A17, *B21++[B20]        ; store r2
        STW     .D2T2   B17, *B21++[B20]        ; store r3 (h==4 returns after here)

; ============================================================================
; Sub-pel chroma dispatcher
; Live on entry (cyc 7):
;   A4=src, B4=src_stride, A6=dst, B6=dst_stride, A8=w, B8=h, A10=dx, B10=dy
;   A0=w>>1 (4B strip count), A20=s>>2, B20=d>>2, A3=s>>1, A21=8-dx, B22=8-dy
; ============================================================================
_chr_subpel:
        ; t=0
        MV      .L2     B10, B0                 ; B0 = dy
||      MV      .L1     A10, A1                 ; A1 = dx
||      MV      .S1     A20, A5                 ; A5 = s >> 2
||      MV      .S2     B20, B9                 ; B9 = d >> 2
||      MVK     .D2     2, B30                  ; B30 = 2 (MPYU timer mult)

        ; t=1
  [!B0] B       .S2     _chr_1dh                ; dy == 0 (dx != 0) -> lands after t=6
||      PACK2   .S1     A21, A21, A28           ; (1dh) [wx0, wx0]
||      PACK2   .L1     A10, A10, A27           ; (1dh) [dx, dx]
||      CMPEQ   .L2     B0, 0, B2               ; B2 = (dy == 0)
||      MPYU    .M1X    A21, B22, A18           ; (2d) wa = wx0 * wy0 (lands t=3)
||      MPYU    .M2X    B22, A10, B18           ; (2d) wb = dx * wy0 (lands t=3)

        ; t=2
        MV      .L2X    A3, B5                  ; B5 = s >> 1 (for LDHU in 1dh/2d)
||      PACKL4  .L1     A28, A28, A28           ; (1dh) w0_4
||      OR      .S1X    A1, B2, A2              ; A2 == 0 iff (dy != 0 && dx == 0)
||      MVC     .S2     CSR, B4                 ; save CSR (B4 free across entire _chr_subpel)

        ; t=3
  [!A2] B       .S1     _chr_1dv                ; dx == 0 && dy != 0 -> lands after t=8
||      PACKL4  .L1     A27, A27, A27           ; (1dh) w1_4
||      MVKL    .S2     0x00040004, B29         ; (1dh/1dv) rounding +4
||      MPYU    .M1X    A21, B10, A19           ; (2d) wc = wx0 * dy (lands t=5)
||      MPYU    .M2X    B10, A10, B19           ; (2d) wd = dx * dy (lands t=5)
||      AND     .L2     -2, B4, B6              ; clear GIE (B6 free across _chr_subpel)

        ; t=4
        MVKH    .S2     0x00040004, B29
||      MVKL    .S1     0x00040004, A29         ; (1dh) rounding +4
||      PACK2   .L1     A18, A18, A25           ; (2d) [wa, wa]
||      PACK2   .L2     B18, B18, B26           ; (2d) [wb, wb]
||      MV      .D1     A4, A16                 ; (1dh/2d) sr0 = src
||      ADD     .D2X    A4, 4, B16              ; (1dh/2d) sr4 = src + 4

        ; t=5
        MVKH    .S1     0x00040004, A29
||      PACKL4  .L1     A25, A25, A25           ; (2d) wa_4
||      PACKL4  .L2     B26, B26, B26           ; (2d) wb_4
||      ADD     .D2     B8, 4, B0               ; (1dh/2d) B0 = h + 4
||      MVC     .S2     B6, CSR                 ; GIE=0 before _chr_1dh / _chr_1dv / _chr_2d

        ; t=6 (delay slot 5 of _chr_1dh -> _chr_1dh lands next if dy == 0!)
        PACK2   .S1     A19, A19, A26           ; (2d) [wc, wc]
||      PACK2   .S2     B19, B19, B27           ; (2d) [wd, wd]
||      MV      .L2X    A6, B17                 ; (1dh/2d) dr = dst

        ; t=7 (delay slot 4 of _chr_1dv)
        PACKL4  .L1     A26, A26, A26           ; (2d) wc_4
||      PACKL4  .L2     B27, B27, B27           ; (2d) wd_4
||      MVKL    .S1     0x00200020, A29         ; (2d) rounding +32
||      MVK     .S2     6, B2                   ; (2d) B2 = 6 (prolog timer -> 0 at t=21, STW at t=23)

        ; t=8 (delay slot 5 of _chr_1dv -> _chr_1dv lands next if dx == 0!)
        MVKH    .S1     0x00200020, A29
||      MV      .D1     A25, A28                ; (2d) A28 = wa_4
||      MV      .L1X    B26, A27                ; (2d) A27 = wb_4
||      MV      .L2X    A26, B28                ; (2d) B28 = wc_4

        SUB     .L1     A0, 1, A0               ; (2d) remaining strips after first

; ============================================================================
; 2D bilinear chroma (dx != 0 && dy != 0): 4B/iter in ii=3 (0 XP stalls, 0 bank conflicts)
; Swapped hi/lo sum sides: A7=sum_hi->A19=hi_out, B7=sum_lo->B1=lo_out
; so PACKL4 .L1X A19, B1, A17 has local src1=A19 and cross src2=B1!
; ============================================================================
_chr_2d_strip:
        ; Prolog copy (t=0..2)
        LDW     .D1T1   *A16++[A5], A18         ; t=0: c[0] (lands t=5)
||      LDHU    .D2T2   *B16++[B5], B18         ; t=0: h[0] (lands t=5)
||      BDEC    .S2     _chr_2d_lp, B0          ; jumps to _chr_2d_lp at t=6
        NOP             2                       ; t=1, t=2

_chr_2d_lp:                                     ; ii=3 kernel (t=3,4,5; 6,7,8; ...)
        ; cyc 0 (t=0,3,6,9,12,15,18,21)
        LDW     .D1T1   *A16++[A5], A18         ; t=0  -> lands t=5 (c[k])
||      LDHU    .D2T2   *B16++[B5], B18         ; t=0  -> lands t=5 (h[k])
||      PACKLH2 .L2X    B18, A18, B19           ; t=6  -> lands t=7 (d[k], local B18, X2=A18 LW=5)
||      ADD2    .S1     A25, A29, A26           ; t=15 -> lands t=16 (top_hi+32)
||      ADD2    .L1X    A26, B25, A7            ; t=18 -> lands t=19 (sum_hi, X1=B25 LW=17)
||      BDEC    .S2     _chr_2d_lp, B0          ; loop control

        ; cyc 1 (t=1,4,7,10,13,16,19,22)
        MPYU4   .M1     A18, A28, A21:A20       ; t=7  -> lands t=11 (wa*c)
||      MPYU4   .M2X    B28, A18, B21:B20       ; t=7  -> lands t=11 (wc*c, local B28, X2=A18 LW=5)
||      ADD2    .S1     A20, A22, A24           ; t=13 -> lands t=14 (top_lo)
||      ADD2    .D1     A21, A23, A25           ; t=13 -> lands t=14 (top_hi)
||      ADD2    .L2     B20, B22, B24           ; t=13 -> lands t=14 (bot_lo)
||      ADD2    .D2     B21, B23, B25           ; t=13 -> lands t=14 (bot_hi)
||      PACKL4  .L1X    A19, B1, A17            ; t=22 -> lands t=23 (dst4, local A19, X1=B1 LW=20)
||      SHRU2   .S2     B7, 6, B1               ; t=19 -> lands t=20 (lo_out)

        ; cyc 2 (t=2,5,8,11,14,17,20,23)
        MPYU4   .M1X    A27, B19, A23:A22       ; t=8  -> lands t=12 (wb*d, local A27, X1=B19 LW=7)
||      MPYU4   .M2     B19, B27, B23:B22       ; t=8  -> lands t=12 (wd*d)
||      ADD2    .D1     A24, A29, A3            ; t=14 -> lands t=15 (top_lo+32)
||      ADD2    .L2X    B24, A3, B7             ; t=17 -> lands t=18 (sum_lo, X2=A3 LW=15)
||      SHRU2   .S1     A7, 6, A19              ; t=20 -> lands t=21 (hi_out)
||[!B2] STW     .D2T1   A17, *B17++[B9]         ; t=23 -> store row 0..h-1
|| [B2] SUB     .S2     B2, 1, B2               ; prolog timer (6->0 at t=21, first STW at t=23)

        ; End of strip
   [A0] B       .S1     _chr_2d_strip
||[!A0] RET     .S2     B3
|| [A0] ADD     .D1     A4, 4, A4
|| [A0] ADD     .L1     A6, 4, A6
|| [A0] ADD     .L2     B8, 4, B0

   [A0] MV      .L1     A4, A16
|| [A0] ADD     .D2X    A4, 4, B16
|| [A0] MVK     .S2     6, B2

   [A0] MV      .L2X    A6, B17
|| [A0] SUB     .S1     A0, 1, A0
||[!A0] MVC     .S2     B4, CSR                 ; restore CSR (in RET B3 delay slot)
        NOP             3

; ============================================================================
; 1D-H bilinear chroma (dy == 0, dx != 0): 4B/iter in ii=2 (0 XP stalls, 0 bank conflicts)
; Load a into B18 (D1T2) and h into A18 (D2T1) so PACKLH2 .L1X A18, B18, A19
; and MPYU4 .M1X A28, B18, A21:A20 both read the same X1=B18 as src2!
; ============================================================================
_chr_1dh:
        SUB     .L1     A0, 1, A0               ; remaining strips after first
||      MVK     .S2     0x0200, B2              ; timer: 0 at t=17

_chr_1dh_strip:
        ; Prolog copy 0 (t=0..1)
        LDW     .D1T2   *A16++[A5], B18         ; t=0: a[0] -> B18 (lands t=5)
||      LDHU    .D2T1   *B16++[B5], A18         ; t=0: h[0] -> A18 (lands t=5)
||      BDEC    .S2     _chr_1dh_lp, B0         ; lands t=6
        MPYU    .M2     B2, B30, B2             ; t=1: 0x0200 -> 0x0400 (lands t=3)

        ; Prolog copy 1 (t=2..3)
        LDW     .D1T2   *A16++[A5], B18         ; t=2: a[1] -> B18 (lands t=7)
||      LDHU    .D2T1   *B16++[B5], A18         ; t=2: h[1] -> A18 (lands t=7)
||      BDEC    .S2     _chr_1dh_lp, B0         ; lands t=8
        MPYU    .M2     B2, B30, B2             ; t=3: 0x0400 -> 0x0800 (lands t=5)

_chr_1dh_lp:                                    ; ii=2 kernel (t=4,5; 6,7; ...)
        ; Even cyc (t=0,2,4,6,8,10,12,14,16)
        LDW     .D1T2   *A16++[A5], B18         ; t=0  -> lands t=5 (a[k] -> B18)
||      LDHU    .D2T1   *B16++[B5], A18         ; t=0  -> lands t=5 (h[k] -> A18)
||      MPYU4   .M1X    A28, B18, A21:A20       ; t=6  -> lands t=10 (w0*a, local A28, X1=B18 LW=5)
||      PACKLH2 .L1X    A18, B18, A19           ; t=6  -> lands t=7 (b[k], local A18, X1=B18 LW=5)
||      SHRU2   .S1     A26, 3, A3              ; t=14 -> lands t=15 (lo_out)
||      PACKL4  .L2X    B26, A3, B27            ; t=16 -> lands t=17 (dst4, local B26, X2=A3 LW=15)
||      BDEC    .S2     _chr_1dh_lp, B0         ; loop control

        ; Odd cyc (t=1,3,5,7,9,11,13,15,17)
        MPYU4   .M1     A19, A27, A23:A22       ; t=7  -> lands t=11 (w1*b)
||      MPYU    .M2     B2, B30, B2             ; timer (0 at t=17)
||      ADD2    .L1     A20, A22, A24           ; t=11 -> lands t=12 (sum_lo)
||      ADD2    .S1     A21, A23, A25           ; t=11 -> lands t=12 (sum_hi)
||      ADD2    .D1     A24, A29, A26           ; t=13 -> lands t=14 (sum_lo+4)
||      ADD2    .L2X    B29, A25, B25           ; t=13 -> lands t=14 (sum_hi+4, X2=A25 LW=12)
||      SHRU2   .S2     B25, 3, B26             ; t=15 -> lands t=16 (hi_out)
||[!B2] STW     .D2T2   B27, *B17++[B9]         ; t=17 -> store row 0..h-1

        ; End of strip
   [A0] B       .S1     _chr_1dh_strip
||[!A0] RET     .S2     B3
|| [A0] ADD     .D1     A4, 4, A4
|| [A0] ADD     .L1     A6, 4, A6
|| [A0] ADD     .L2     B8, 4, B0

   [A0] MV      .L1     A4, A16
|| [A0] ADD     .D2X    A4, 4, B16
|| [A0] MVK     .S2     0x0200, B2

   [A0] MV      .L2X    A6, B17
|| [A0] SUB     .S1     A0, 1, A0
||[!A0] MVC     .S2     B4, CSR                 ; restore CSR (in RET B3 delay slot)
        NOP             3

; ============================================================================
; 1D-V bilinear chroma (dx == 0, dy != 0): 8B/iter in ii=4 (0 X-paths, 0 bank conflicts)
; Handles w=8 (2 strips of 8B), w=4 (1 strip of 8B), w=2 (1 strip of 4B with B-store masked).
; Live on entry: A4=src, A6=dst, A5=s>>2, B9=d>>2, A8=w, B8=h, B10=dy, B22=8-dy, B29=0x00040004
; ============================================================================
_chr_1dv:
        PACK2   .L2     B22, B22, B28           ; [wy0, wy0]
||      PACK2   .S2     B10, B10, B27           ; [dy, dy]
||      CMPEQ   .L1     A8, 2, A1               ; A1 = (w == 2)
||      MVK     .D2     1, B30                  ; B-side timer step = 1 (0 if w==2)
||      MVKL    .S1     0x00040004, A29

        PACKL4  .L2     B28, B28, B28           ; B28 = w0_4
||      CMPEQ   .L1     A8, 8, A0               ; A0 = (w == 8) -> 1 extra strip after first
||      MVKH    .S1     0x00040004, A29
||      MV      .D1     A4, A16                 ; A16 = src_lo
||      ADD     .D2     B8, 2, B0               ; B0 = h + 2 (N = h + 5 iters of ii=4)
||      MVK     .S2     5, B2                   ; B-side timer = 5 (overridden if w==2)

        PACKL4  .L2     B27, B27, B27           ; B27 = w1_4
||      MV      .L1X    B9, A9                  ; A9 = d >> 2 (X1=B9)
||      MV      .D1     A6, A17                 ; A17 = dst_lo
||      ADD     .D2X    A6, 4, B17              ; B17 = dst_hi (X2=A6)
||      MVK     .S1     5, A2                   ; A-side timer: 5->0 at t=23 -> stores at t=23
|| [A1] ZERO    .S2     B30                     ; w==2 -> B30 = 0 (mask B-side STW forever!)

        MV      .L1X    B28, A28                ; A28 = w0_4 (X1=B28, wrote 2 cyc ago -> no XP)
||      MV      .L2X    A5, B5                  ; B5 = s >> 2 (X2=A5)
|| [A1] MVK     .S2     1, B2                   ; w==2 -> B2 = 1 forever

        MV      .L1X    B27, A27                ; A27 = w1_4 (X1=B27, wrote 2 cyc ago -> no XP)
|| [A1] MV      .L2X    A4, B16                 ; w==2 -> B16 = src (X2=A4)
||[!A1] ADD     .D2X    A4, 4, B16              ; w>=4 -> B16 = src + 4 (same X2=A4!)

_chr_1dv_strip:
        ; Prolog copy (t=0..3): loads + BDEC
        LDW     .D1T1   *A16++[A5], A18         ; t=0: r[0] lo (lands t=5)
||      LDW     .D2T2   *B16++[B5], B18         ; t=0: r[0] hi (lands t=5)
        NOP                                     ; t=1
        BDEC    .S2     _chr_1dv_lp, B0         ; t=2: jumps to _chr_1dv_lp at t=8
        NOP                                     ; t=3

_chr_1dv_lp:                                    ; ii=4 kernel (8B/4 cyc, 0 X-paths!)
        ; cyc 0 (t=0,4,8,12,16,20)
        LDW     .D1T1   *A16++[A5], A18         ; t=0  -> lands t=5 (r[k] lo)
||      LDW     .D2T2   *B16++[B5], B18         ; t=0  -> lands t=5 (r[k] hi)
||      MPYU4   .M1     A18, A27, A23:A22       ; t=8  -> lands t=12 (w1*r[k] lo)
||      MPYU4   .M2     B18, B27, B23:B22       ; t=8  -> lands t=12 (w1*r[k] hi)
||      ADD2    .L1     A24, A22, A3            ; t=16 -> lands t=17 (sum01 lo)
||      ADD2    .S1     A25, A23, A7            ; t=16 -> lands t=17 (sum23 lo)
||      ADD2    .L2     B24, B22, B1            ; t=16 -> lands t=17 (sum01 hi)
||      ADD2    .S2     B25, B23, B7            ; t=16 -> lands t=17 (sum23 hi)

        ; cyc 1 (t=1,5,9,13,17,21)
        ADD2    .D1     A20, A29, A24           ; t=13 -> lands t=14 (w0*r[k]01 + 4)
||      ADD2    .D2     B20, B29, B24           ; t=13 -> lands t=14 (w0*r[k]01 + 4)
||      SHRU2   .S1     A3, 3, A19              ; t=17 -> lands t=18 (out01 lo)
||      SHRU2   .S2     B1, 3, B19              ; t=17 -> lands t=18 (out01 hi)
||      PACKL4  .L1     A31, A19, A26           ; t=21 -> lands t=22 (dst4 lo)
||      PACKL4  .L2     B31, B19, B26           ; t=21 -> lands t=22 (dst4 hi)

        ; cyc 2 (t=2,6,10,14,18,22)
        ADD2    .D1     A21, A29, A25           ; t=14 -> lands t=15 (w0*r[k]23 + 4)
||      ADD2    .D2     B21, B29, B25           ; t=14 -> lands t=15 (w0*r[k]23 + 4)
|| [A2] SUB     .L1     A2, 1, A2               ; timer (5->0 at t=23 -> STW at t=23)
|| [B2] SUB     .L2     B2, B30, B2             ; timer (stays 1 if w==2 since B30==0)
||      BDEC    .S2     _chr_1dv_lp, B0         ; loop control

        ; cyc 3 (t=3,7,11,15,19,23)
        MPYU4   .M1     A18, A28, A21:A20       ; t=7  -> lands t=11 (w0*r[k] lo)
||      MPYU4   .M2     B18, B28, B21:B20       ; t=7  -> lands t=11 (w0*r[k] hi)
||      SHRU2   .S1     A7, 3, A31              ; t=19 -> lands t=20 (out23 lo)
||      SHRU2   .S2     B7, 3, B31              ; t=19 -> lands t=20 (out23 hi)
||[!A2] STW     .D1T1   A26, *A17++[A9]         ; t=23 -> store lo 4B
||[!B2] STW     .D2T2   B26, *B17++[B9]         ; t=23 -> store hi 4B (masked if w==2)

        ; End of strip (A0 == 1 only for 2nd strip of w==8)
   [A0] B       .S1     _chr_1dv_strip
||[!A0] RET     .S2     B3
|| [A0] ADD     .D1     A4, 8, A16              ; 2nd strip: src + 8
|| [A0] ADD     .L1     A6, 8, A17              ; 2nd strip: dst + 8
|| [A0] ADD     .L2     B8, 2, B0               ; B0 = h + 2

   [A0] ADD     .D2X    A4, 12, B16             ; 2nd strip: src + 12 (X2=A4)
|| [A0] MVK     .S1     5, A2                   ; reset A2
|| [A0] MVK     .S2     5, B2                   ; reset B2

   [A0] ADD     .L2X    A6, 12, B17             ; 2nd strip: dst + 12 (X2=A6)
|| [A0] ZERO    .L1     A0                      ; only 1 extra strip
||[!A0] MVC     .S2     B4, CSR                 ; restore CSR (in RET B3 delay slot)
        NOP             3

; ============================================================================
; void c64avc_mc_luma(const uint8_t *src, uint32_t src_stride,
;                     uint8_t *dst, uint32_t dst_stride,
;                     int w, int h, int dx, int dy, int16_t *tmp)
;
; Args (TI COFF ABI):
;   A4  = src        (min(8,w) aligned when dx==dy==0; sr-2 4B aligned when dx!=0)
;   B4  = src_stride (multiple of 4; min(8,w) aligned when dx==dy==0)
;   A6  = dst        (min(8,w) aligned)
;   B6  = dst_stride (multiple of 16)
;   A8  = w          in {4, 8, 16}
;   B8  = h          in {4, 8, 16}
;   A10 = dx         in 0..3 (callee-saved; never modified)
;   B10 = dy         in 0..3 (callee-saved; never modified)
;   A12 = tmp        int16_t* (8B aligned, 768 B in L2SCR; callee-saved; never modified)
;
; Full-pel path (dx==0 && dy==0): ZERO stack frame, ZERO callee-saved regs touched.
; Sub-pel path: saves A11,A13,A14,B3,B11,B12,B13 on 32B stack frame and dispatches
; cleanly to tight hand-scheduled modulo kernels with zero external calls.
; ============================================================================
        .sect   ".c64avc_hot:_c64avc_mc_luma"
        .global _c64avc_mc_luma
_c64avc_mc_luma:
        ; cyc 0: classify full-pel vs sub-pel and prep full-pel w=16
        OR      .L2X    A10, B10, B0            ; B0 = dx | dy (0 => full-pel)
||      CMPGT   .L1     A8, 8, A1               ; A1 = (w == 16)
||      SHRU    .S2     B4, 3, B5               ; B5 = src_stride >> 3
||      SHRU    .S1X    B4, 3, A5               ; A5 = src_stride >> 3
||      ADD     .D1     A4, 8, A7               ; A7 = src + 8

        ; cyc 1: branch to sub-pel if B0!=0; A0 = A1|B0 (0 iff fp && w!=16)
   [B0] B       .S1     _lum_subpel             ; lands after cyc 6 (at cyc 7)
||      OR      .L1X    A1, B0, A0              ; A0 == 0 iff (fp && w != 16)
|| [B0] ZERO    .D1     A1                      ; A1 == 1 iff (fp && w == 16)
||      SHRU    .S2     B6, 3, B30              ; B30 = dst_stride >> 3
||      ADD     .L2X    8, A6, B9               ; B9 = dst + 8
||      SUB     .D2     B8, 4, B1               ; B1 = h - 4 (for w==16 ii=2 loop)

        ; cyc 2: branch to fp w=8/4 if !A0 (mutually exclusive with [B0] B!)
  [!A0] B       .S2     _lum_fp_w84             ; lands after cyc 7 (at cyc 8)
||      SHRU    .S1X    B6, 3, A9               ; A9 = dst_stride >> 3
||      CMPEQ   .L1     A8, 8, A2               ; A2 = (w == 8)
||      MV      .L2X    A7, B7                  ; B7 = src + 8

        ; cyc 3 (t=0 for fp w=16): prolog 0 of fp w=16 (predicated on A1)
   [A1] LDDW    .D1T1   *A4++[A5], A17:A16      ; row 0 lo (lands cyc 8)
|| [A1] LDDW    .D2T2   *B7++[B5], B17:B16      ; row 0 hi (lands cyc 8)
|| [A1] BDEC    .S2     _lum_fp16_lp, B1        ; lands cyc 9
||      SHRU    .S1X    B4, 2, A20              ; (fp4) s >> 2
||      MV      .L2X    A6, B21                 ; (fp84) dst

        ; cyc 4 (t=1 for fp w=16)
        CMPEQ   .L2     B8, 4, B19              ; (fp84) h == 4
||      SHRU    .S1X    B8, 1, A18              ; (fp84) h >> 1
|| [A1] MVC     .S2     CSR, B31                ; (fp w=16) save CSR (B31 free in fp)

        ; cyc 5 (t=2 for fp w=16): prolog 1 of fp w=16
   [A1] LDDW    .D1T1   *A4++[A5], A17:A16      ; row 1 lo (lands cyc 10)
|| [A1] LDDW    .D2T2   *B7++[B5], B17:B16      ; row 1 hi (lands cyc 10)
|| [A1] BDEC    .S2     _lum_fp16_lp, B1        ; lands cyc 11
||      ADD     .L2X    -4, A18, B2             ; (fp84) B2 = (h>>1) - 4

        ; cyc 6 (t=3 for fp w=16) -> _lum_subpel lands next if B0 != 0
        SHRU    .S2     B6, 2, B20              ; (fp4) d >> 2
|| [A1] AND     .L2     -2, B31, B18            ; (fp w=16) clear GIE (B18 free in fp)

        ; cyc 7 (t=4 for fp w=16) -> _lum_fp_w84 lands next if !A0
   [A1] LDDW    .D1T1   *A4++[A5], A17:A16      ; row 2 lo (lands cyc 12)
|| [A1] LDDW    .D2T2   *B7++[B5], B17:B16      ; row 2 hi (lands cyc 12)
|| [A1] BDEC    .S2     _lum_fp16_lp, B1        ; lands cyc 13

        ; cyc 8 (t=5 for fp w=16): store row 0
        STDW    .D1T1   A17:A16, *A6++[A9]
||      STDW    .D2T2   B17:B16, *B9++[B30]
||      MVC     .S2     B18, CSR                ; GIE=0 before _lum_fp16_lp (in BDEC delay slot)

_lum_fp16_lp:                                   ; ii=2 kernel (16B/row, h in {4,8,16})
        LDDW    .D1T1   *A4++[A5], A17:A16
||      LDDW    .D2T2   *B7++[B5], B17:B16
||      BDEC    .S2     _lum_fp16_lp, B1

        STDW    .D1T1   A17:A16, *A6++[A9]
||      STDW    .D2T2   B17:B16, *B9++[B30]

        ; Epilog: store last 2 rows and return
        RET     .S2     B3
        STDW    .D1T1   A17:A16, *A6++[A9]
||      STDW    .D2T2   B17:B16, *B9++[B30]
        MVC     .S2     B31, CSR                ; restore CSR (in RET delay slot)
        STDW    .D1T1   A17:A16, *A6++[A9]
||      STDW    .D2T2   B17:B16, *B9++[B30]
        NOP             2

; ---- Full-pel w=8 (8B/row, h in {4,8,16}) and w=4 (4B/row, h in {4,8,16}) ----
; Both run at 1 cycle/row (2 rows per 2 cycles, alternating T1/T2, 0 bank conflicts).
; On entry: A2=(w==8), B19=(h==4), B2=(h>>1)-4, A4=src, A5=s>>3, A20=s>>2,
;           B21=dst, B30=d>>3, B20=d>>2.
_lum_fp_w84:
  [!A2] B       .S1     _lum_fp_w4              ; w == 4 -> lands cyc 6
||      ANDN    .L1X    A2, B19, A1             ; A1 = (w==8 && h>=8)
||      AND     .L2X    B19, A2, B1             ; B1 = (w==8 && h==4)
||      MV      .D2     B19, B0                 ; B0 = (h == 4) for _lum_fp_w4
||      MVC     .S2     CSR, B31                ; save CSR for both w==8 and w==4 (B31 free)

   [A2] LDDW    .D1T1   *A4++[A5], A17:A16      ; t=0: r0 -> lands cyc 6
|| [A1] BDEC    .S2     _lum_fp8_lp, B2         ; lands cyc 7
||      AND     .L2     -2, B31, B18            ; clear GIE (B18 free)

   [A2] LDDW    .D1T2   *A4++[A5], B17:B16      ; t=1: r1 -> lands cyc 7
||      MVC     .S2     B18, CSR                ; GIE=0 from t=2 onward (before r2 overlaps r0!)

   [A2] LDDW    .D1T1   *A4++[A5], A17:A16      ; t=2: r2 -> lands cyc 8
|| [A1] BDEC    .S2     _lum_fp8_lp, B2         ; lands cyc 9

   [A2] LDDW    .D1T2   *A4++[A5], B17:B16      ; t=3: r3 -> lands cyc 9
|| [B1] RET     .S2     B3                      ; w==8 && h==4 -> returns after cyc 9

   [A1] LDDW    .D1T1   *A4++[A5], A17:A16      ; t=4: r4 -> lands cyc 10
|| [A1] BDEC    .S2     _lum_fp8_lp, B2         ; lands cyc 11

        ; cyc 6 (t=5): w==8 continues here (_lum_fp_w4 jumps out here if !A2)
   [A1] LDDW    .D1T2   *A4++[A5], B17:B16      ; t=5: r5 -> lands cyc 11
||      STDW    .D2T1   A17:A16, *B21++[B30]    ; store r0

        ; cyc 7..9: w==8 && h==4 tail (if h>=8, BDEC jumped to _lum_fp8_lp at cyc 7!)
        STDW    .D2T2   B17:B16, *B21++[B30]    ; store r1
||      MVC     .S2     B31, CSR                ; restore CSR (in RET delay slot)
        STDW    .D2T1   A17:A16, *B21++[B30]    ; store r2
        STDW    .D2T2   B17:B16, *B21++[B30]    ; store r3 -> RET executes here!

_lum_fp8_lp:                                    ; ii=2 kernel (1 cyc/row for w=8, h>=8)
        LDDW    .D1T1   *A4++[A5], A17:A16
||      STDW    .D2T2   B17:B16, *B21++[B30]
||      BDEC    .S2     _lum_fp8_lp, B2

        LDDW    .D1T2   *A4++[A5], B17:B16
||      STDW    .D2T1   A17:A16, *B21++[B30]

        ; Epilog for w=8, h>=8: store last 5 rows and return
        RET     .S2     B3
||      STDW    .D2T2   B17:B16, *B21++[B30]
        STDW    .D2T1   A17:A16, *B21++[B30]
        STDW    .D2T2   B17:B16, *B21++[B30]
        STDW    .D2T1   A17:A16, *B21++[B30]
        STDW    .D2T2   B17:B16, *B21++[B30]
        MVC     .S2     B31, CSR                ; restore CSR (in RET delay slot)

_lum_fp_w4:                                     ; w == 4, h in {4, 8, 16} (1 cyc/row)
        LDW     .D1T1   *A4++[A20], A16         ; t=0: r0 -> lands t=5
||[!B0] BDEC    .S2     _lum_fp4_lp, B2         ; lands t=6

        LDW     .D1T2   *A4++[A20], B16         ; t=1: r1 -> lands t=6

        LDW     .D1T1   *A4++[A20], A16         ; t=2: r2 -> lands t=7
||[!B0] BDEC    .S2     _lum_fp4_lp, B2         ; lands t=8

        LDW     .D1T2   *A4++[A20], B16         ; t=3: r3 -> lands t=8
|| [B0] RET     .S2     B3                      ; h==4 -> returns after t=8

  [!B0] LDW     .D1T1   *A4++[A20], A16         ; t=4: r4 -> lands t=9
||[!B0] BDEC    .S2     _lum_fp4_lp, B2         ; lands t=10

  [!B0] LDW     .D1T2   *A4++[A20], B16         ; t=5: r5 -> lands t=10
||      STW     .D2T1   A16, *B21++[B20]        ; store r0

        ; t=6..8: h==4 tail (if h>=8, BDEC jumped to _lum_fp4_lp at t=6!)
        STW     .D2T2   B16, *B21++[B20]        ; store r1
||      MVC     .S2     B31, CSR                ; restore CSR (in RET delay slot)
        STW     .D2T1   A16, *B21++[B20]        ; store r2
        STW     .D2T2   B16, *B21++[B20]        ; store r3 -> RET executes here!

_lum_fp4_lp:                                    ; ii=2 kernel (1 cyc/row for w=4, h>=8)
        LDW     .D1T1   *A4++[A20], A16
||      STW     .D2T2   B16, *B21++[B20]
||      BDEC    .S2     _lum_fp4_lp, B2

        LDW     .D1T2   *A4++[A20], B16
||      STW     .D2T1   A16, *B21++[B20]

        ; Epilog for w=4, h>=8: store last 5 rows and return
        RET     .S2     B3
||      STW     .D2T2   B16, *B21++[B20]
        STW     .D2T1   A16, *B21++[B20]
        STW     .D2T2   B16, *B21++[B20]
        STW     .D2T1   A16, *B21++[B20]
        STW     .D2T2   B16, *B21++[B20]
        MVC     .S2     B31, CSR                ; restore CSR (in RET delay slot)

; ============================================================================
; Sub-pel dispatcher (dx != 0 || dy != 0) — Block-batched (constants loaded ONCE per call!)
; Saves callee-saved A10..A15, B10..B13, B3 + w + src on 56B aligned stack frame:
;   *+B15[1]  (old_SP-48): A11:A10        *+B15[4]  (old_SP-24): B11:B10
;   *+B15[2]  (old_SP-40): A13:A12        *+B15[5]  (old_SP-16): B13:B12
;   *+B15[3]  (old_SP-32): A15:A14        *+B15[12] (old_SP-8):  w
;   *+B15[13] (old_SP-4):  src            *+B15[14] (old_SP):    B3
; Register assignments during sub-pel execution:
;   A10 = dx (unmodified)          B10 = dy (or sel_step inside _lum_blk_v)
;   A11 = s_cur                    B11 = d_cur
;   A12 = tmp (unmodified)         B12 = h
;   A13 = src_stride (s)           B13 = dst_stride (d)
;   A14 = strips_rem (w >> 2)      A15 = case-specific (sel_cur / tmp_cur / dst_step)
; ============================================================================
_lum_subpel:
        STW     .D2T2   B3, *B15--[14]          ; *old_SP = B3; SP = old_SP - 56
||      MV      .L1X    B15, A31                ; A31 = old_SP
||      AND     .L2X    B10, A10, B0            ; B0 = dx & dy

        STDW    .D1T1   A11:A10, *-A31[6]       ; old_SP - 48
||      STDW    .D2T2   B11:B10, *+B15[4]       ; old_SP - 24
||      AND     .L2     B0, 1, B0               ; B0 = (dx&1) && (dy&1) (diagonal)
||      MV      .L1     A10, A0                 ; A0 = dx

        STDW    .D1T1   A13:A12, *-A31[5]       ; old_SP - 40
||      STDW    .D2T2   B13:B12, *+B15[5]       ; old_SP - 16
||      MV      .S1     A4, A11                 ; A11 = src
||      MV      .S2X    A6, B11                 ; B11 = dst
||      MV      .L2     B8, B12                 ; B12 = h

        STDW    .D1T1   A15:A14, *-A31[4]       ; old_SP - 32
||      MV      .L1X    B4, A13                 ; A13 = src_stride (s)
||      MV      .L2     B6, B13                 ; B13 = dst_stride (d)
||      SHRU    .S1     A8, 2, A14              ; A14 = w >> 2 (1, 2, or 4)
||      MV      .S2     B10, B1                 ; B1 = dy (0 => 1D-H)

  [!B1] B       .S1     _lum_sub_h              ; cyc 4: dy == 0 -> 1D-H (lands cyc 10)
||      STW     .D2T1   A4, *+B15[13]           ; old_SP - 4 = src
||      CMPEQ   .L2     B10, 3, B2              ; B2 = (dy == 3)
||      CMPEQ   .L1     A10, 2, A1              ; A1 = (dx == 2)

  [!A0] B       .S2     _lum_sub_v              ; cyc 5: dx == 0 -> 1D-V (lands cyc 11)
||      STW     .D2T1   A8, *+B15[12]           ; old_SP - 8 = w
|| [B2] MV      .L1     A13, A15                ; A15 = yoff = (dy==3) ? s : 0
||[!B2] ZERO    .D1     A15

   [B0] B       .S1     _lum_sub_diag           ; cyc 6: (dx&1)&&(dy&1) -> diag (lands cyc 12)
||      ADD     .L1     A13, A13, A3            ; A3 = 2*s (for j1 / v)

        MVC     .S2     CSR, B4                 ; cyc 7: save CSR (B4 dead after cyc 3)
        AND     .L2     -2, B4, B6              ; cyc 8: clear GIE (B6 dead after cyc 3)
||      STW     .D2T2   B4, *+B15[1]            ; cyc 8: spill CSR to SP+4 (free slot)
        MVC     .S2     B6, CSR                 ; cyc 9: GIE=0 before all 4 subpel targets!
        NOP             2                       ; cyc 10..11: all 3 branches clear before _lum_sub_j

; ============================================================================
; Case 4: Center j: (2,2)=j, (2,1)=f, (2,3)=q, (1,2)=i, (3,2)=k
; Pass 1: _j1_lp (ii=4) across all strips -> tmp + s*168 (constants loaded ONCE)
; Pass 2: _j2_lp (ii=7) across all strips -> dst (j/f/q) or tmp+s*168 in-place (i/k)
; Pass 3 (i/k only): branch to _lum_blk_v (ii=5 direct V, sel = tmp + s*168)
; ============================================================================
_lum_sub_j:
        ; Pass 1 setup (constants loaded ONCE for all strips!)
        MVKL    .S1     0x01010101, A27
||      MVKL    .S2     0x05050505, B28
||      SUB     .L1     A11, A3, A11            ; A11 = src - 2*s
||      MV      .D1     A12, A15                ; A15 = tmp_cur = tmp
||      MVK     .L2     2, B4                   ; temp for A1

        MVKH    .S1     0x01010101, A27
||      MVKH    .S2     0x05050505, B28
||      MV      .L1X    B4, A1                  ; A1 = 2 (timer mult)
||      MV      .D1     A13, A9                 ; A9 = s

        MVKL    .S1     0x14141414, A28
||      MVKL    .S2     0x14141414, B27

        MVKH    .S1     0x14141414, A28
||      MVKH    .S2     0x14141414, B27

        SHRU    .S1     A13, 2, A5              ; A5 = s >> 2
||      SHRU    .S2X    A13, 2, B5              ; B5 = s >> 2

_lum_j1_strip:
        SUB     .D1     A11, 2, A16             ; A16 = sr - 2
||      ADD     .L2X    2, A11, B16             ; B16 = sr + 2
||      ADD     .L1     A11, 6, A17             ; A17 = sr + 6
||      MVK     .S1     3, A2                   ; timer: 3->0 at t=18 -> store at t=19
||      ADD     .S2     B12, 6, B0              ; B0 = h + 6

        MV      .S1     A15, A0                 ; A0 = tmp_cur
||      ADD     .L2X    4, A15, B17             ; B17 = tmp_cur + 4

        ; Prolog t=0..8 of _j1_lp (ii=4)
        LDW     .D1T1   *A16++[A5], A18         ; t=0 (c0): w0 -> t=5
||      LDW     .D2T2   *B16++[B5], B18         ; w1 -> t=5

        LDBU    .D1T1   *A17++[A9], A19         ; t=1 (c1): s6 -> t=6

        NOP                                     ; t=2 (c2)

        BDEC    .S2     _j1_lp, B0              ; t=3 (c3): lands t=9

        LDW     .D1T1   *A16++[A5], A18         ; t=4 (c0)
||      LDW     .D2T2   *B16++[B5], B18

        LDBU    .D1T1   *A17++[A9], A19         ; t=5 (c1)
||      MPYU4   .M1     A18, A27, A31:A30
||      MPYU4   .M2     B18, B28, B25:B24

        SHRMB   .L2X    B18, A18, B20           ; t=6 (c2)
||      PACKLH2 .S2X    B18, A18, B21
||      SHLMB   .L1X    A18, B18, A21
||      SHRMB   .S1X    A19, B18, A20

        MPYU4   .M1     A20, A27, A23:A22       ; t=7 (c3)
||      MPYU4   .M2     B20, B28, B23:B22
||      BDEC    .S2     _j1_lp, B0              ; lands t=13

        LDW     .D1T1   *A16++[A5], A18         ; t=8 (c0)
||      LDW     .D2T2   *B16++[B5], B18
||      MPYU4   .M1     A21, A28, A25:A24
||      MPYU4   .M2     B21, B27, B31:B30

_j1_lp:                                         ; ii=4 kernel (starts c1, first hit t=9)
        LDBU    .D1T1   *A17++[A9], A19         ; c1: s6
||      MPYU4   .M1     A18, A27, A31:A30       ; 1*w0
||      MPYU4   .M2     B18, B28, B25:B24       ; 5*w1
||      ADD2    .L1X    A24, B30, A4            ; s23l
||      ADD2    .L2X    B31, A25, B4            ; s23h
|| [A2] SUB     .S1     A2, 1, A2               ; store timer (3->0 at t=18, STW at t=19)

        SHRMB   .L2X    B18, A18, B20           ; c2: pm12
||      PACKLH2 .S2X    B18, A18, B21           ; p03
||      SHLMB   .L1X    A18, B18, A21           ; p14
||      SHRMB   .S1X    A19, B18, A20           ; w2
||      ADD2    .D1     A3, A4, A6              ; s05l + s23l
||      SUB2    .D2     B4, B19, B6             ; s23h - s14h

        MPYU4   .M1     A20, A27, A23:A22       ; c3: 1*w2
||      MPYU4   .M2     B20, B28, B23:B22       ; 5*pm12
||      SUB2    .L1X    A6, B7, A8              ; lo
||      ADD2    .L2X    B6, A7, B9              ; hi
||      BDEC    .S2     _j1_lp, B0
||[!A2] STW     .D1T1   A8, *A0++[2]            ; store lo (first at t=19)
||[!A2] STW     .D2T2   B9, *B17++[2]           ; store hi (first at t=19)

        LDW     .D1T1   *A16++[A5], A18         ; c0: w0
||      LDW     .D2T2   *B16++[B5], B18         ; w1
||      MPYU4   .M1     A21, A28, A25:A24       ; 20*p14
||      MPYU4   .M2     B21, B27, B31:B30       ; 20*p03
||      ADD2    .L1     A30, A22, A3            ; s05l
||      ADD2    .S1     A31, A23, A7            ; s05h
||      ADD2    .L2     B24, B22, B7            ; s14l
||      ADD2    .S2     B25, B23, B19           ; s14h

        ; End of j1 strip: advance A11 += 4, A15 += 168, A14--
        SUB     .L1     A14, 1, A14
||      ADD     .D1     A11, 4, A11
||      MVK     .S1     168, A3

        MV      .L1     A14, A0
||      ADD     .D1     A15, A3, A15

   [A0] B       .S1     _lum_j1_strip
        NOP             5

        ; ---- Center j Pass 2: _j2_lp (ii=7, constants loaded ONCE!) ----
        LDW     .D2T1   *+B15[12], A14          ; reload w (lands +5)
||      MVKL    .S1     0xFFFB0014, A28
||      MVKL    .S2     0xFFFB0014, B28
||      CMPEQ   .L1     A10, 2, A0              ; A0 = (dx == 2)
||      CMPEQ   .L2     B10, 2, B2              ; B2 = (dy == 2)

        MVKH    .S1     0xFFFB0014, A28
||      MVKH    .S2     0xFFFB0014, B28
||      XOR     .L2     B2, 1, B1               ; B1 = (dy != 2)
||      MV      .D1     A12, A15                ; A15 = tmp_cur = tmp

        MVKL    .S1     0x00010001, A27
||      MVKL    .S2     0x00100010, B24
||      AND     .L2X    B1, A0, B1              ; B1 = is_fq = (dx==2 && dy!=2)
||      XOR     .L1     A0, 1, A3               ; A3 = is_ik = (dx != 2)

        MVKH    .S1     0x00010001, A27
||      MVKH    .S2     0x00100010, B24
||      MV      .L2X    A3, B2                  ; B2 = is_ik

        MVKL    .S1     0x02000200, A29
||      MV      .L1X    B24, A1                 ; A1 = 0x00100010
||      SHRU    .S2     B13, 2, B9              ; B9 = d >> 2
||      MV      .L2     B2, B3                  ; B3 = is_ik (preserved across _j2_lp!)

        MVKH    .S1     0x02000200, A29
|| [B2] MVK     .S2     1, B9                   ; if is_ik: dj >> 2 = 1

        SHRU    .S1     A14, 2, A14             ; A14 = w >> 2 (A14 landed!)

_lum_j2_strip:
        MV      .D1     A15, A16                ; A16 = tmp_cur
||      ADD     .L2X    8, A15, B16             ; B16 = tmp_cur + 8
||      CMPEQ   .L1X    3, B10, A0              ; A0 = (dy == 3)
||      MV      .S2     B3, B2                  ; B2 = is_ik
||      ADD     .D2     B12, 2, B0              ; B0 = h + 2

   [A0] ADD     .D1     A15, 16, A17            ; if dy==3: tb = tmp_cur + 16
||[!A0] ADD     .L1     A15, 8, A17             ; else:     tb = tmp_cur + 8
|| [B2] MV      .L2X    A15, B17                ; if is_ik: dst_j = tmp_cur (in-place!)
||[!B2] MV      .D2     B11, B17                ; else:     dst_j = d_cur
||      MVK     .S1     4, A2                   ; store timer (4 -> 0 at t=27 -> ST at t=31)

_j2_lp:                                         ; ii=7 kernel (0 prolog needed!)
        LDDW    .D1T1   *A16++[1], A19:A18      ; c0: t0
||      LDDW    .D2T2   *B16++[1], B19:B18      ; t1
||      ADD2    .L1     A3, A29, A3             ; s05l + 512
||      ADD2    .S1     A4, A29, A4             ; s05h + 512
||      ADD     .S2X    B24, A30, B8            ; o2
||      PACK2   .L2     B25, B8, B30            ; rhi

        LDDW    .D1T1   *+A16[4], A21:A20       ; c1: t5
||      LDDW    .D2T2   *+B16[2], B21:B20       ; t4
||      ADD2    .L1X    A22, B22, A6            ; s23l
||      ADD2    .L2X    B23, A23, B6            ; s23h
||      SPACKU4 .S1     A21, A6, A5             ; bv
||      BDEC    .S2     _j2_lp, B0              ; lands at c0 next iter!

        LDDW    .D1T1   *+A16[1], A23:A22       ; c2: t2
||      LDDW    .D2T2   *+B16[1], B23:B22       ; t3
||      MPY2    .M1     A4, A27, A31:A30        ; s05_3:2
||      PACK2   .L2     B5, B6, B26             ; p2
||      PACKH2  .S2     B5, B6, B7              ; p3
||      ADD     .L1     A26, A8, A26            ; o0
||      ADD2    .S1     A25, A1, A25            ; tb_hi + 16

   [B1] LDDW    .D1T1   *A17++[1], A25:A24      ; c3: tb
||      MPY2    .M1     A3, A27, A9:A8          ; s05_1:0
||      DOTP2   .M2     B26, B28, B24           ; dotp2
||      PACK2   .L2X    B4, A6, B27             ; p0
||      PACKH2  .S2X    B4, A6, B29             ; p1
||      ADD     .L1     A7, A9, A7              ; o1
||      SHR     .S1     A26, 10, A26            ; o0 >> 10
||[!A2] STW     .D2T2   B2, *B17++[B9]          ; store out (first at t=31)

        DOTP2   .M2     B7, B28, B25            ; c4: dotp3
||      ADD2    .D1     A24, A1, A24            ; tb_lo + 16
||      SHR     .S1     A7, 10, A7              ; o1 >> 10
||      ADD     .L2X    B25, A31, B25           ; o3
||      SHR     .S2     B8, 10, B8              ; o2 >> 10

        DOTP2   .M1X    A28, B27, A26           ; c5: dotp0
||      PACK2   .L1     A7, A26, A0             ; rlo
||      SHR2    .S1     A24, 5, A6              ; tb_lo >> 5
|| [A2] SUB     .D1     A2, 1, A2               ; store timer
||      SPACKU4 .S2X    B30, A0, B2             ; jv

        DOTP2   .M1X    A28, B29, A7            ; c6: dotp1
||      ADD2    .L1     A18, A20, A3            ; s05l
||      ADD2    .D1     A19, A21, A4            ; s05h
||      ADD2    .L2     B18, B20, B4            ; s14l
||      ADD2    .D2     B19, B21, B5            ; s14h
||      SHR2    .S1     A25, 5, A21             ; tb_hi >> 5
||      SHR     .S2     B25, 10, B25            ; o3 >> 10
|| [B1] AVGU4   .M2X    B2, A5, B2              ; if is_fq: avg(jv, bv)

        ; End of j2 strip: advance A15 += 168, [!is_ik] B11 += 4, A14--
        ; (delay MV B3, B2 by 1 cyc so [B1] AVGU4 -> B2 from c6 lands cleanly before B2 is overwritten!)
        SUB     .L1     A14, 1, A14
||      MVK     .S1     168, A3

        MV      .L1     A14, A0
||      ADD     .D1     A15, A3, A15
||      MV      .L2     B3, B2                  ; B2 = is_ik (lands after c6 AVGU4 -> B2!)

   [A0] B       .S1     _lum_j2_strip
||[!B2] ADD     .D2     B11, 4, B11             ; if !is_ik: d_cur += 4
        NOP             5

        ; Done Pass 2: if !is_ik -> _lum_sub_done, else Pass 3 via _lum_blk_v!
  [!B2] B       .S2     _lum_sub_done
|| [B2] LDW     .D2T1   *+B15[13], A11          ; reload src_orig (lands +5)
||      ADD     .L1     A13, A13, A3            ; A3 = 2*s
||      CMPEQ   .L2X    3, A10, B0              ; B0 = (dx == 3) = xoff

   [B2] LDW     .D2T1   *+B15[12], A14          ; reload w (lands +6)
||      MV      .L1     A12, A15                ; A15 = sel_cur = tmp
||      MVK     .S2     168, B10                ; B10 = sel_step = 168
||      MVK     .S1     1, A9                   ; A9 = sel_s >> 2 = 1
||      ZERO    .L2     B2                      ; B2 = 0 (avg_en = 1!)
        NOP             4                       ; (!B2 branch takes effect here!)

        ; Pass 3 (i/k): A11 = src_orig + xoff - 2*s, A14 = w >> 2 -> _lum_blk_v!
        B       .S1     _lum_blk_v
||      SUB     .L1     A11, A3, A11            ; cyc 6: A11 = src_orig - 2*s (A11 landed cyc 5)

        ADD     .L1X    A11, B0, A11            ; cyc 7: A11 = sv - 2*s
||      SHRU    .S1     A14, 2, A14             ; A14 = w >> 2 (A14 landed cyc 6, local!)
        NOP             4

; ============================================================================
; Case 1: 1D Horizontal (dy == 0, dx in {1, 2, 3})
; Split dx==2 -> _lum_blk_h2 (ii=4, B3=_lum_sub_done) vs dx==1,3 -> _lum_sub_hq (ii=5)
; ============================================================================
_lum_sub_h:
   [A1] B       .S1     _lum_blk_h2             ; dx == 2 -> fast ii=4 half-pel!
|| [A1] MVK     .D1     4, A15                  ; dst_step = 4
|| [A1] SHRU    .S2     B13, 2, B9              ; B9 = d >> 2
||[!A1] CMPEQ   .L1     A10, 1, A0              ; A0 = (dx == 1)
||[!A1] CMPEQ   .L2X    3, A10, B1              ; B1 = (dx == 3)

   [A1] MVKL    .S2     _lum_sub_done, B3       ; return directly to _lum_sub_done!
||[!A1] MVKL    .S1     0x01010101, A27

   [A1] MVKH    .S2     _lum_sub_done, B3
||[!A1] MVKH    .S1     0x01010101, A27

  [!A1] MVKL    .S1     0x14141414, A28
||[!A1] MVKL    .S2     0x05050505, B28

  [!A1] MVKH    .S1     0x14141414, A28
||[!A1] MVKH    .S2     0x05050505, B28

  [!A1] MVKL    .S1     0x00100010, A29
||[!A1] MVKL    .S2     0x14141414, B27         ; [A1] B _lum_blk_h2 takes effect after here!

        ; ---- 1D-H quarter-pel (dx == 1 or 3, ii=5, constants loaded ONCE!) ----
        MVKH    .S1     0x00100010, A29
||      MVKH    .S2     0x14141414, B27
||      MV      .D1     A13, A9                 ; A9 = s
||      MVK     .L1     2, A1                   ; A1 = 2 (timer mult)

        SHRU    .S1     A13, 2, A5              ; A5 = s >> 2
||      SHRU    .S2     B13, 2, B9              ; B9 = d >> 2

        MV      .L2X    A5, B5                  ; B5 = s >> 2

_lum_hq_strip:
        SUB     .D1     A11, 2, A16             ; A16 = sr - 2
||      ADD     .L2X    2, A11, B16             ; B16 = sr + 2
||      ADD     .L1     A11, 6, A17             ; A17 = sr + 6
||      MV      .D2     B11, B17                ; B17 = d_cur
||      MVK     .S1     0x1000, A2              ; store timer (5 shifts -> ST at t=26)

        ADD     .L1X    2, B12, A6              ; A6 = h + 2

        ; Prolog t=0..9 of _lh_lp (ii=5, dx in {1,3})
        LDW     .D1T1   *A16++[A5], A18         ; t=0 (c0)
||      LDW     .D2T2   *B16++[B5], B18

        LDBU    .D1T1   *A17++[A9], A19         ; t=1 (c1)
||      MPYU    .M1     A2, A1, A2              ; shift 1

        NOP             2                       ; t=2, t=3

        BDEC    .S1     _lh_lp, A6              ; t=4 (c4): lands t=10

        LDW     .D1T1   *A16++[A5], A18         ; t=5 (c0)
||      LDW     .D2T2   *B16++[B5], B18
||      MPYU4   .M1     A18, A27, A31:A30
||      MPYU4   .M2     B18, B28, B25:B24

        LDBU    .D1T1   *A17++[A9], A19         ; t=6 (c1)
||      SHRMB   .L2X    B18, A18, B20
||      PACKLH2 .S2X    B18, A18, B21
||      SHLMB   .L1X    A18, B18, A21
||      SHRMB   .S1X    A19, B18, A20
||      MPYU    .M1     A2, A1, A2              ; shift 2

        MPYU4   .M1     A20, A27, A23:A22       ; t=7 (c2)
||      MPYU4   .M2     B20, B28, B23:B22

        MPYU4   .M1     A21, A28, A25:A24       ; t=8 (c3)

        MPYU4   .M2     B21, B27, B31:B30       ; t=9 (c4)
|| [A0] MV      .S2     B21, B20
|| [B1] MV      .L2X    A21, B20
||      BDEC    .S1     _lh_lp, A6              ; lands t=15

_lh_lp:                                         ; ii=5 kernel (dx in {1,3})
        LDW     .D1T1   *A16++[A5], A18         ; c0: w0
||      LDW     .D2T2   *B16++[B5], B18         ; w1
||      MPYU4   .M1     A18, A27, A31:A30       ; 1*w0
||      MPYU4   .M2     B18, B28, B25:B24       ; 5*w1
||      ADD2    .S1     A4, A3, A4              ; s23l + s05l + 16
||      ADD2    .L2X    B4, A7, B8              ; hi + 16

        LDBU    .D1T1   *A17++[A9], A19         ; c1: s6
||      SHRMB   .L2X    B18, A18, B20           ; pm12
||      PACKLH2 .S2X    B18, A18, B21           ; p03
||      SHLMB   .L1X    A18, B18, A21           ; p14
||      SHRMB   .S1X    A19, B18, A20           ; w2
||      MPYU    .M1     A2, A1, A2              ; store timer
||      MVD     .M2     B20, B6                 ; sel2 (4 cyc)
||[!A2] STW     .D2T2   B19, *B17++[B9]         ; store out (first at t=26)

        MPYU4   .M1     A20, A27, A23:A22       ; c2: 1*w2
||      MPYU4   .M2     B20, B28, B23:B22       ; 5*pm12
||      ADD2    .L1     A30, A22, A3            ; s05l
||      ADD2    .D1     A31, A23, A7            ; s05h
||      ADD2    .L2     B24, B22, B7            ; s14l
||      ADD2    .D2     B25, B23, B19           ; s14h
||      SUB2    .S1X    A4, B7, A8              ; lo + 16
||      SPACKU4 .S2X    B26, A26, B0            ; b

        MPYU4   .M1     A21, A28, A25:A24       ; c3: 20*p14
||      ADD2    .L2X    B31, A25, B4            ; s23h
||      ADD2    .D1     A3, A29, A3             ; s05l + 16
||      ADD2    .L1     A7, A29, A7             ; s05h + 16
||      SHR2    .S1     A8, 5, A26              ; rlo
||      SHR2    .S2     B8, 5, B26              ; rhi
||      MV      .D2     B6, B29                 ; sel3
||      AVGU4   .M2     B0, B29, B19            ; avg(b, sel)

        MPYU4   .M2     B21, B27, B31:B30       ; c4: 20*p03
||      ADD2    .L1X    A24, B30, A4            ; s23l
||      SUB2    .D2     B4, B19, B4             ; s23h - s14h
|| [A0] MV      .S2     B21, B20                ; if dx==1: sel1
|| [B1] MV      .L2X    A21, B20                ; if dx==3: sel1
||      BDEC    .S1     _lh_lp, A6

        ; End of hq strip
        SUB     .L1     A14, 1, A14
||      ADD     .D1     A11, 4, A11
||      ADD     .D2     B11, 4, B11

        MV      .L1     A14, A2                 ; reuse A2 (predicate reg! keep A0=(dx==1)!)
   [A2] B       .S1     _lum_hq_strip
  [!A2] B       .S2     _lum_sub_done
        NOP             5

; ============================================================================
; Shared Block Kernel: _lum_blk_h2 (ii=4, pure half-pel H dx==2, STW at t=21!)
; Entry: A11=sr_cur, B11=dst_cur, A14=strips, A15=dst_step (4 or 64), B9=d>>2,
;        A13=s, B12=h, B3=return target (_lum_sub_done or _lum_diag_p2)
; ============================================================================
_lum_blk_h2:
        MVKL    .S1     0x01010101, A27
||      MVKL    .S2     0x05050505, B28
||      MVK     .L1     2, A1

        MVKH    .S1     0x01010101, A27
||      MVKH    .S2     0x05050505, B28

        MVKL    .S1     0x14141414, A28
||      MVKL    .S2     0x14141414, B27

        MVKH    .S1     0x14141414, A28
||      MVKH    .S2     0x14141414, B27

        MVKL    .S1     0x00100010, A29
||      MVKL    .S2     0xFFF0FFF0, B29         ; -16 packed halfwords!

        MVKH    .S1     0x00100010, A29
||      MVKH    .S2     0xFFF0FFF0, B29
||      MV      .D1     A13, A9                 ; A9 = s

        SHRU    .S1     A13, 2, A5              ; A5 = s >> 2
||      SHRU    .S2X    A13, 2, B5              ; B5 = s >> 2

_lum_h2_strip:
        SUB     .D1     A11, 2, A16             ; A16 = sr - 2
||      ADD     .L2X    2, A11, B16             ; B16 = sr + 2
||      ADD     .L1     A11, 6, A17             ; A17 = sr + 6
||      MV      .D2     B11, B17                ; B17 = dst_cur
||      MVK     .S1     0x2000, A2              ; timer: 4x DOTP2(A2,2) -> 0 at t=18 -> ST at t=21!

        ADD     .L1X    2, B12, A0              ; A0 = h + 2 (BDEC)

        ; Prolog t=0..8 of _lh2_lp (ii=4)
        LDW     .D1T1   *A16++[A5], A18         ; t=0 (c0)
||      LDW     .D2T2   *B16++[B5], B18

        LDBU    .D1T1   *A17++[A9], A19         ; t=1 (c1)

        DOTP2   .M1     A2, A1, A2              ; t=2 (c2): 0x2000->0x4000 (lands t=6, 4-cyc .M1!)

        BDEC    .S1     _lh2_lp, A0             ; t=3 (c3): lands t=9

        LDW     .D1T1   *A16++[A5], A18         ; t=4 (c0)
||      LDW     .D2T2   *B16++[B5], B18

        LDBU    .D1T1   *A17++[A9], A19         ; t=5 (c1)
||      MPYU4   .M1     A18, A27, A31:A30
||      MPYU4   .M2     B18, B28, B25:B24

        SHRMB   .L2X    B18, A18, B20           ; t=6 (c2)
||      PACKLH2 .S2X    B18, A18, B21
||      SHLMB   .L1X    A18, B18, A21
||      SHRMB   .S1X    A19, B18, A20
||      DOTP2   .M1     A2, A1, A2              ; 0x4000->0x8000 (lands t=10)

        MPYU4   .M1     A20, A27, A23:A22       ; t=7 (c3)
||      MPYU4   .M2     B20, B28, B23:B22
||      BDEC    .S1     _lh2_lp, A0             ; lands t=13

        LDW     .D1T1   *A16++[A5], A18         ; t=8 (c0)
||      LDW     .D2T2   *B16++[B5], B18
||      MPYU4   .M1     A21, A28, A25:A24
||      MPYU4   .M2     B21, B27, B31:B30

_lh2_lp:                                        ; ii=4 kernel (starts c1, first hit t=9)
        LDBU    .D1T1   *A17++[A9], A19         ; c1: s6
||      MPYU4   .M1     A18, A27, A31:A30       ; 1*w0
||      MPYU4   .M2     B18, B28, B25:B24       ; 5*w1
||      ADD2    .L1X    A24, B30, A4            ; s23l
||      ADD2    .L2X    B31, A25, B4            ; s23h
||      SHR2    .S1     A8, 5, A26              ; rlo
||      ADD2    .S2     B19, B29, B19           ; s14h - 16
||[!A2] STW     .D2T2   B2, *B17++[B9]          ; store b (first at t=21!)

        SHRMB   .L2X    B18, A18, B20           ; c2: pm12
||      PACKLH2 .S2X    B18, A18, B21           ; p03
||      SHLMB   .L1X    A18, B18, A21           ; p14
||      SHRMB   .S1X    A19, B18, A20           ; w2
||      ADD2    .D1     A3, A4, A6              ; s05l + 16 + s23l
||      SUB2    .D2     B4, B19, B6             ; s23h - s14h + 16
||      DOTP2   .M1     A2, A1, A2              ; store timer (4-cyc .M1, lands empty c2 mod 4!)

        MPYU4   .M1     A20, A27, A23:A22       ; c3: 1*w2
||      MPYU4   .M2     B20, B28, B23:B22       ; 5*pm12
||      SUB2    .L1X    A6, B7, A8              ; lo + 16
||      ADD2    .L2X    B6, A7, B8              ; hi + 16
||      ADD2    .D1     A30, A29, A30           ; 1*w0_lo + 16
||      ADD2    .D2     B24, B22, B7            ; s14l
||      SHR2    .S2     B8, 5, B26              ; rhi
||      BDEC    .S1     _lh2_lp, A0

        LDW     .D1T1   *A16++[A5], A18         ; c0: w0
||      LDW     .D2T2   *B16++[B5], B18         ; w1
||      MPYU4   .M1     A21, A28, A25:A24       ; 20*p14
||      MPYU4   .M2     B21, B27, B31:B30       ; 20*p03
||      ADD2    .L1     A30, A22, A3            ; s05l + 16
||      ADD2    .S1     A31, A23, A7            ; s05h
||      ADD2    .L2     B25, B23, B19           ; s14h
||      SPACKU4 .S2X    B26, A26, B2            ; b

        ; End of h2 strip
        SUB     .L1     A14, 1, A14
||      ADD     .D1     A11, 4, A11
||      ADD     .L2X    B11, A15, B11           ; dst_cur += dst_step (4 or 64)

        MV      .L1     A14, A0
   [A0] B       .S1     _lum_h2_strip
||[!A0] B       .S2     B3                      ; return to _lum_sub_done or _lum_diag_p2!
        NOP             5

; ============================================================================
; Case 3: Diagonal ((dx&1) && (dy&1): e, g, p, r)
; Pass 1: _lum_blk_h2 (all strips -> tmp + s*64, d=4)
; Pass 2: _lum_blk_v  (all strips, sv=src+(dx==3)-2*s, sel=tmp+s*64, sel_s=4)
; ============================================================================
_lum_sub_diag:
        B       .S1     _lum_blk_h2
||      ADD     .L1     A11, A15, A11           ; A11 = src + yoff
||      MV      .S2     B11, B10                ; save dst_orig in B10 (dy no longer needed)
||      MV      .L2X    A12, B11                ; B11 = tmp (dst for Pass 1)
||      MVK     .D2     1, B9                   ; d >> 2 = 1 (4 bytes)

        ADDKPC  .S2     _lum_diag_p2, B3, 0
||      MVK     .S1     64, A15                 ; dst_step = 64 bytes/strip
        NOP             4

_lum_diag_p2:
        LDW     .D2T1   *+B15[13], A11          ; cyc 0: src_orig (lands cyc 5)
||      MV      .L2     B10, B11                ; B11 = dst_orig
||      ADD     .L1     A13, A13, A3            ; A3 = 2*s

        LDW     .D2T1   *+B15[12], A14          ; cyc 1: w (lands cyc 6)
||      CMPEQ   .L2X    3, A10, B0              ; B0 = (dx == 3) = xoff
||      MV      .L1     A12, A15                ; A15 = sel = tmp
||      MVK     .S2     64, B10                 ; B10 = sel_step = 64
||      MVK     .S1     1, A9                   ; A9 = sel_s >> 2 = 1

        ZERO    .L2     B2                      ; cyc 2: B2 = 0 (avg_en = 1)
        NOP             2                       ; cyc 3, 4

        B       .S1     _lum_blk_v              ; cyc 5: jump to direct V
||      SUB     .L1     A11, A3, A11            ; A11 = src_orig - 2*s

        ADD     .L1X    A11, B0, A11            ; cyc 6: A11 = sv - 2*s
||      SHRU    .S1     A14, 2, A14             ; A14 = w >> 2
        NOP             4

; ============================================================================
; Case 2: 1D Vertical (dx == 0, dy in {1, 2, 3}) -> falls straight into _lum_blk_v!
; ============================================================================
_lum_sub_v:
        ADD     .D1     A11, A15, A15           ; A15 = sel = src + yoff
||      SUB     .L1     A11, A3, A11            ; A11 = sv - 2*s
||      CMPEQ   .L2     B10, 2, B2              ; B2 = (dy == 2) = (avg_en == 0)
||      SHRU    .S1     A13, 2, A9              ; A9 = sel_s >> 2 = s >> 2
||      MVK     .S2     4, B10                  ; B10 = sel_step = 4

; ============================================================================
; Shared Block Kernel: _lum_blk_v (ii=5 direct 6-tap sliding window, STW at t=16!)
; Entry: A11=sv-2*s, B11=dst, A15=sel, A14=strips, B10=sel_step (4/64/168),
;        A9=sel_s>>2, B2=(avg_en==0), A13=s, B12=h, B13=d
; Always exits directly to _lum_sub_done!
; ============================================================================
_lum_blk_v:
        MVKL    .S1     0x05050505, A27
||      MVKL    .S2     0x05050505, B27
||      MVK     .L1     2, A1

        MVKH    .S1     0x05050505, A27
||      MVKH    .S2     0x05050505, B27

        MVKL    .S1     0x14141414, A28
||      MVKL    .S2     0x14141414, B28

        MVKH    .S1     0x14141414, A28
||      MVKH    .S2     0x14141414, B28

        MVKL    .S1     0x00100010, A29
||      MVKL    .S2     0x00100010, B29

        MVKH    .S1     0x00100010, A29
||      MVKH    .S2     0x00100010, B29

        SHRU    .S1     A13, 2, A5              ; A5 = s >> 2
||      SHRU    .S2     B13, 2, B9              ; B9 = d >> 2

_lum_v_strip:
        MV      .L1     A11, A16                ; A16 = sv - 2*s

        ; Preload r0..r4 into A18, A19, A20, B18, A21 (9 cycles total, hiding strip setup!)
        LDNW    .D1T1   *A16++[A5], A18         ; p0: r0 -> p5
        LDNW    .D1T1   *A16++[A5], A19         ; p1: r1 -> p6
        LDNW    .D1T1   *A16++[A5], A20         ; p2: r2 -> p7
        LDNW    .D1T2   *A16++[A5], B18         ; p3: r3 -> p8
        LDNW    .D1T1   *A16++[A5], A21         ; p4: r4 -> p9

        MV      .L1     A15, A17                ; p5: sel
||      MV      .L2     B11, B17                ; dst
||      MVK     .S1     0x4000, A2              ; timer: 3 shifts -> 0 at t=14 -> ST at t=16!

        MV      .L1X    B12, A0                 ; p6: BDEC = h

        NOP             2                       ; p7, p8 (A21 lands at p9 = t=0, read at t=1!)

        ; Prolog t=0..9 of _lv5_lp (ii=5)
        LDNW    .D1T1   *A16++[A5], A21         ; t=0 (c0): r5(0) -> t=5
||      MPYU4   .M1     A19, A27, A23:A22       ; 5*r1(0) -> t=4
||      UNPKLU4 .L1     A18, A3                 ; u0l(0) -> t=1
||      UNPKHU4 .L2X    A18, B7                 ; u0h(0) -> t=1

        MPYU4   .M1     A20, A28, A25:A24       ; t=1 (c1): 20*r2(0) -> t=5
||      MPYU4   .M2     B18, B28, B25:B24       ; 20*r3(0) -> t=5
||      MV      .D1     A19, A18                ; r0' <- r1
||      MV      .S2X    A21, B19                ; r4(0) -> B19 (lands t=2, A21 t=0 -> ZERO XP!)

        DOTP2   .M1     A2, A1, A2              ; t=2 (c2): 0x4000->0x8000 -> t=6 (4-cyc .M1!)
||      MV      .D1     A20, A19                ; r1' <- r2
||      MV      .L1X    B18, A20                ; r2' <- r3

        MPYU4   .M2     B19, B27, B23:B22       ; t=3 (c3): 5*r4(0) -> t=7 (avoids .M2 96b w/ AVGU4!)
||      MV      .D2     B19, B18                ; r3' <- r4 (NO LDW sel here!)

        ADD2    .D1     A3, A29, A7             ; t=4 (c4): u0l(0)+16 -> t=5
||      ADD2    .D2     B7, B29, B8             ; u0h(0)+16 -> t=5
||      BDEC    .S1     _lv5_lp, A0             ; lands t=10 (_lv5_lp!)

        LDNW    .D1T1   *A16++[A5], A21         ; t=5 (c0): r5(1) -> t=10
||      MPYU4   .M1     A19, A27, A23:A22       ; 5*r1(1) -> t=9
||      UNPKLU4 .L1     A18, A3                 ; u0l(1) -> t=6
||      UNPKHU4 .L2X    A18, B7                 ; u0h(1) -> t=6

        MPYU4   .M1     A20, A28, A25:A24       ; t=6 (c1): 20*r2(1) -> t=10
||      MPYU4   .M2     B18, B28, B25:B24       ; 20*r3(1) -> t=10
||      MV      .D1     A19, A18                ; r0' <- r1
||      UNPKLU4 .L1     A21, A4                 ; u5l(0) -> t=7
||      MV      .S2X    A21, B19                ; r4(1) <- r5(0) -> t=7
||      UNPKHU4 .L2X    A21, B4                 ; u5h(0) -> t=7

        DOTP2   .M1     A2, A1, A2              ; t=7 (c2): 0x8000->0xffff0000 -> t=11
||      MV      .D1     A20, A19                ; r1' <- r2
||      MV      .L1X    B18, A20                ; r2' <- r3
||      SUB2    .S1     A25, A23, A31           ; 20r2h-5r1h -> t=8
||      SUB2    .L2     B24, B22, B26           ; 20r3l-5r4l -> t=8
||      SUB2    .D2     B25, B23, B30           ; 20r3h-5r4h -> t=8

        MPYU4   .M2     B19, B27, B23:B22       ; t=8 (c3): 5*r4(1) -> t=12
||      ADD2    .L1     A7, A4, A8              ; s05l+16 -> t=9
||      SUB2    .S1     A24, A22, A26           ; 20r2l-5r1l -> t=9
||      ADD2    .L2     B8, B4, B16             ; s05h+16 -> t=9
||      MV      .D2     B19, B18                ; r3' <- r4
||[!B2] LDW     .D1T2   *A17++[A9], B5          ; sel[0] -> t=13!

        ADD2    .D1     A3, A29, A7             ; t=9 (c4): u0l(1)+16 -> t=10
||      ADD2    .D2     B7, B29, B8             ; u0h(1)+16 -> t=10
||      ADD2    .L1X    A26, B26, A6            ; s23l-s14l -> t=10
||      ADD2    .L2X    B30, A31, B20           ; s23h-s14h -> t=10
||      BDEC    .S1     _lv5_lp, A0             ; lands t=15

_lv5_lp:                                        ; ii=5 kernel (starts c0, first hit t=10!)
        LDNW    .D1T1   *A16++[A5], A21         ; c0: r5
||      MPYU4   .M1     A19, A27, A23:A22       ; 5*r1
||      UNPKLU4 .L1     A18, A3                 ; u0l
||      UNPKHU4 .L2X    A18, B7                 ; u0h
||      ADD2    .S1     A8, A6, A30             ; lo
||      ADD2    .D2     B16, B20, B31           ; hi
|| [B2] MV      .S2     B6, B1                  ; if dy==2: out = hv

        MPYU4   .M1     A20, A28, A25:A24       ; c1: 20*r2
||      MPYU4   .M2     B18, B28, B25:B24       ; 20*r3
||      MV      .D1     A19, A18                ; r0' <- r1
||      UNPKLU4 .L1     A21, A4                 ; u5l
||      SHR2    .S1     A30, 5, A30             ; rlo
||      MV      .S2X    A21, B19                ; r4' <- r5
||      UNPKHU4 .L2X    A21, B4                 ; u5h
||[!A2] STW     .D2T2   B1, *B17++[B9]          ; store out (first at t=16!)

        DOTP2   .M1     A2, A1, A2              ; c2: store timer (4-cyc .M1, lands empty c1!)
||      MV      .D1     A20, A19                ; r1' <- r2
||      MV      .L1X    B18, A20                ; r2' <- r3
||      SUB2    .S1     A25, A23, A31           ; 20r2h-5r1h
||      SUB2    .L2     B24, B22, B26           ; 20r3l-5r4l
||      SUB2    .D2     B25, B23, B30           ; 20r3h-5r4h
||      SHR2    .S2     B31, 5, B31             ; rhi

        MPYU4   .M2     B19, B27, B23:B22       ; c3: 5*r4 (lands c2 next iter; .M2 AVGU4 lands c1!)
||      ADD2    .L1     A7, A4, A8              ; s05l+16
||      SUB2    .S1     A24, A22, A26           ; 20r2l-5r1l
||      ADD2    .L2     B8, B4, B16             ; s05h+16
||      MV      .D2     B19, B18                ; r3' <- r4
||      SPACKU4 .S2X    B31, A30, B6            ; hv
||[!B2] LDW     .D1T2   *A17++[A9], B5          ; sel

        ADD2    .D1     A3, A29, A7             ; c4: u0l+16
||      ADD2    .D2     B7, B29, B8             ; u0h+16
||      ADD2    .L1X    A26, B26, A6            ; s23l-s14l
||      ADD2    .L2X    B30, A31, B20           ; s23h-s14h
||[!B2] AVGU4   .M2     B6, B5, B1              ; avg(hv, sel)
||      BDEC    .S1     _lv5_lp, A0

        ; End of v strip: advance A11 += 4, B11 += 4, A15 += B10, A14--
        SUB     .L1     A14, 1, A14
||      ADD     .D1     A11, 4, A11
||      ADD     .D2     B11, 4, B11

        MV      .L1     A14, A0
||      ADD     .S1X    A15, B10, A15           ; sel_cur += sel_step (4/64/168)

   [A0] B       .S1     _lum_v_strip
        NOP             5                       ; falls straight through to _lum_sub_done!

; ============================================================================
; Sub-pel Epilog: restore callee-saved regs (overlapped B3 load!) & return
; ============================================================================
_lum_sub_done:
        MV      .L1X    B15, A31                ; cyc 0: A31 = old_SP - 56
||      LDW     .D2T2   *+B15[1], B4            ; cyc 0: reload saved CSR (lands cyc 5!)

        LDW     .D2T2   *+B15[14], B3           ; cyc 1: B3 = *old_SP (lands cyc 6!)
||      LDDW    .D1T1   *+A31[1], A11:A10       ; old_SP - 48

        LDDW    .D1T1   *+A31[2], A13:A12       ; cyc 2: old_SP - 40
||      LDDW    .D2T2   *+B15[4], B11:B10       ; old_SP - 24

        LDDW    .D1T1   *+A31[3], A15:A14       ; cyc 3: old_SP - 32
||      LDDW    .D2T2   *+B15[5], B13:B12       ; old_SP - 16

        NOP             2                       ; cyc 4..5
        RET     .S2     B3                      ; cyc 6: B3 just landed!
        ADDK    .S2     56, B15                 ; cyc 7: restore SP (in RET delay slot: interrupt-safe)
        MVC     .S2     B4, CSR                 ; cyc 8: restore CSR (in RET delay slot)
        NOP             3

; ============================================================================
; uint32_t c64avc_mc_count_run_c64x(const c64avc_dec_t *dec, const c64avc_mb_t *mb0,
;                                   uint32_t max_run, uint32_t cx, uint32_t mb_y)
;
; Args: A4=dec, B4=mb0, A6=max_run (>=1), B6=cx, A8=mb_y
; Returns: A4 = run (1..max_run)
; Zero stack frame, zero callee-saved registers modified.
; Offsets verified by compile-time assertions in c64avc_mc.c:
;   dec->cur_mb_w=14190, dec->cur_mb_h=14192
;   sizeof(c64avc_mb_t)=988, mb_type=6, mv_l0=36, ref_l0=100, MB_P_SKIP=4
; ============================================================================
        .sect   ".c64avc_hot:_c64avc_mc_count_run_c64x"
        .global _c64avc_mc_count_run_c64x
_c64avc_mc_count_run_c64x:
        ; cyc 0: test max_run <= 1, load mb0->mv_l0[0], set constants
        CMPLTU  .L1     A6, 2, A0               ; A0 = (max_run <= 1)
||      LDW     .D2T2   *+B4(36), B5            ; B5 = mv0 (-> cyc 5)
||      MVK     .S1     14190, A3               ; offsetof(dec, cur_mb_w)
||      MVK     .S2     988, B16                ; sizeof(c64avc_mb_t)

        ; cyc 1: early return if max_run <= 1; compute nm = mb0 + 1, &dec->cur_mb_w
   [ A0] B      .S2     B3                      ; returns 1 after cyc 6 (7 cycles!)
|| [ A0] MVK    .L1     1, A4                   ; return 1
|| [!A0] ADD    .D1     A4, A3, A3              ; &dec->cur_mb_w
|| [!A0] ADD    .L2     B4, B16, B20            ; B20 = nm = mb0 + 1
||       SHL    .S1     A8, 4, A8               ; mb_y << 4

        ; cyc 2: load cur_mb_w, speculative nm->mb_type, prep offset 100
   [!A0] LDHU   .D1T1   *A3, A5                 ; cur_mb_w (-> cyc 7)
|| [!A0] LDBU   .D2T2   *+B20(6), B9            ; nm->mb_type (-> cyc 7)
||       MVK    .S2     100, B7                 ; offsetof(mb, ref_l0)
||       MV     .L2X    A6, B21                 ; B21 = max_run
||       MVK    .S1     1, A4                   ; run = 1 (also return val for [A0])

        ; cyc 3: load cur_mb_h, mb0->ref_l0[0]
   [!A0] LDHU   .D1T1   *+A3(2), A9             ; cur_mb_h (-> cyc 8)
|| [!A0] LDBU   .D2T2   *+B4[B7], B8            ; ref0 = mb0->ref_l0[0] (-> cyc 8)
||       SHL    .S2     B6, 4, B6               ; cx << 4

        ; cyc 4: load speculative nm->mv_l0[0]
   [!A0] LDW    .D2T2   *+B20(36), B17          ; nm->mv (-> cyc 9)

        ; cyc 5: mv0 lands; extract mvx>>2, mvy>>2; load speculative nm->ref_l0[0]
        EXT     .S2     B5, 16, 18, B19         ; mvx >> 2
||      SHR     .S1X    B5, 18, A3              ; mvy >> 2
|| [!A0] LDBU   .D2T2   *+B20[B7], B18          ; nm->ref (-> cyc 10)

        ; cyc 6: compute rx, ry (last delay slot of cyc 1 [A0] B B3)
        ADD     .L2     B6, B19, B6             ; rx = (cx<<4) + (mvx>>2)
||      ADD     .L1     A8, A3, A8              ; ry = (mb_y<<4) + (mvy>>2)

        ; cyc 7: cur_mb_w & nm->mb_type land
        SHL     .S1     A5, 4, A5               ; pic_w = cur_mb_w << 4
||      CMPLT   .L2     B6, 0, B0               ; rx < 0
||      CMPLT   .L1     A8, 0, A1               ; ry < 0
||      ADD     .D1     A8, 16, A8              ; ry + 16
||      AND     .D2     -2, B9, B9              ; nm->mb_type & ~1

        ; cyc 8: cur_mb_h & ref0 land
        SHL     .S1     A9, 4, A9               ; pic_h = cur_mb_h << 4
||      SUB     .L1X    A5, B6, A5              ; rem_x = pic_w - rx
||      OR      .S2X    B0, A1, B0              ; rx < 0 || ry < 0
||      XOR     .L2     4, B9, B9               ; 0 iff (mb_type & ~1) == MB_P_SKIP

        ; cyc 9: nm->mv lands
        CMPGT   .L1     A8, A9, A1              ; ry + 16 > pic_h
||      SHR     .S1     A5, 4, A5               ; limit_raw = rem_x >> 4
||      XOR     .L2     B17, B5, B1             ; 0 iff nm->mv == mv0

        ; cyc 10: nm->ref lands
        CMPLT   .L1     A5, 2, A2               ; rem_x < 32
||      OR      .S1X    A1, B0, A0              ; rx<0 || ry<0 || ry+16>pic_h
||      XOR     .L2     B18, B8, B2             ; 0 iff nm->ref == ref0
||      OR      .S2     B1, B9, B1              ; mv_diff | type_diff

        ; cyc 11: combine bounds fail & mb1 mismatch
        OR      .L1     A0, A2, A0              ; bounds_fail
||      OR      .L2     B1, B2, B0              ; mb1_mismatch

        ; cyc 12: final return-1 predicate & limit = min(limit_raw, max_run)
        OR      .L1X    A0, B0, A0              ; A0 != 0 -> return 1
||      CMPLTU  .L2X    B21, A5, B1             ; max_run < limit_raw (X2=A5)

        ; cyc 13: branch return 1 if A0; else run = 2, nm = mb0 + 2
   [ A0] B      .S2     B3                      ; returns 1 after cyc 18 (19 cycles!)
|| [ B1] MV     .L1     A6, A5                  ; A5 = limit = min(limit_raw, max_run)
|| [!A0] ADD    .D1     A4, 1, A4               ; run = 2
||       ADD    .D2     B20, B16, B20           ; nm = mb0 + 2

        ; cyc 14: test if run (2) < limit
        CMPLTU  .L1     A4, A5, A1              ; A1 = (2 < limit)

        ; cyc 15: guard next branch/loads so [A0] never double-branches or over-reads
   [ A0] MVK    .L1     1, A1                   ; suppress cyc 16 [!A1] B if returning 1
|| [ A0] ZERO   .D1     A2                      ; suppress loads if returning 1
|| [!A0] MV     .S1     A1, A2                  ; A2 = (!A0 && limit > 2)

        ; cyc 16: if limit == 2 return 2; else start loading mb0 + 2
   [!A1] B      .S2     B3                      ; returns 2 after cyc 21 (22 cycles!)
|| [ A2] LDBU   .D2T2   *+B20(6), B9            ; nm->mb_type (-> cyc 21)

        ; cyc 17
   [ A2] LDW    .D2T2   *+B20(36), B17          ; nm->mv (-> cyc 22)

        ; cyc 18 (last delay slot of cyc 13 [A0] B B3)
   [ A2] LDBU   .D2T2   *+B20[B7], B18          ; nm->ref (-> cyc 23)

        ; cyc 19 (only reached if !A0)
   [ A2] ADD    .D2     B20, B16, B20           ; nm++ for next iter
        ; cyc 20
        NOP
        ; cyc 21 (last delay slot of cyc 16 [!A1] B B3; B9 just landed)
        AND     .D2     -2, B9, B9

_mcr_chk:
        ; cyc 0 (B17 ready, B9 masked, B18 lands cyc 1)
        XOR     .D2     B17, B5, B1             ; nm->mv != mv0
||      XOR     .S2     4, B9, B9               ; (nm->mb_type & ~1) != MB_P_SKIP

        ; cyc 1 (B18 lands)
        XOR     .L2     B18, B8, B2             ; nm->ref != ref0
||      OR      .S2     B1, B9, B1

        ; cyc 2
        OR      .L2     B1, B2, B0              ; B0 != 0 -> mismatch

        ; cyc 3
   [ B0] B      .S2     B3                      ; mismatch: returns run after cyc 8
|| [!B0] ADD    .L1     A4, 1, A4               ; match: run++

        ; cyc 4
        CMPLTU  .L1     A4, A5, A1              ; run < limit?

        ; cyc 5
   [ B0] MVK    .L1     1, A1                   ; suppress [!A1] B if mismatch
|| [ B0] ZERO   .D1     A2                      ; suppress loop if mismatch
|| [!B0] MV     .S1     A1, A2                  ; A2 = (!B0 && run < limit)

        ; cyc 6
   [!A1] B      .S2     B3                      ; hit limit: returns run after cyc 11
|| [ A2] LDBU   .D2T2   *+B20(6), B9            ; next nm->mb_type (-> cyc 11)

        ; cyc 7
   [ A2] B      .S1     _mcr_chk                ; next iter (lands cyc 13!)
|| [ A2] LDW    .D2T2   *+B20(36), B17          ; next nm->mv (-> cyc 12)

        ; cyc 8 (last delay slot of cyc 3 [B0] B B3)
   [ A2] LDBU   .D2T2   *+B20[B7], B18          ; next nm->ref (-> cyc 13)

        ; cyc 9
   [ A2] ADD    .D2     B20, B16, B20           ; nm++

        ; cyc 10
        NOP

        ; cyc 11 (last delay slot of cyc 6 [!A1] B B3; B9 just landed)
        AND     .D2     -2, B9, B9

        ; cyc 12 (last delay slot of cyc 7 [A2] B _mcr_chk; B17 just landed)
        NOP


; ============================================================================
; void c64avc_mc_job_run_c64x(c64avc_dec_t *dec, const c64avc_mc_job_t *job)
;
; Args: A4=dec, B4=job
; Stack frame: 40 bytes (B3 at old_SP, A11:A10 at SP+8, A13:A12 at SP+16,
;              B11:B10 at SP+24, B13:B12 at SP+32; SP+0..7 interrupt-safe).
; Preserved across calls: A11=B11=job, A12=mc_tmp, A13=dec, B12=off, B13=pw.
; job->ra (0: valid, rows aligned) is the only field tested on entry: != 0 goes to _jr_slow, which
; tail-calls cold gray if the job is invalid, else realigns the fetched rows in place (see _jr_slow).
; Cold tail-calls: _c64avc_mc_job_cold_gray (if !valid), _c64avc_mc_job_cold_wp (if wp_active).
; ============================================================================
        .sect   ".c64avc_hot:_c64avc_mc_job_run_c64x"
        .global _c64avc_mc_job_run_c64x
        .global _c64avc_mc_job_cold_gray
        .global _c64avc_mc_job_cold_wp
_c64avc_mc_job_run_c64x:
        ; cyc 0: load job->ra, mirror job ptr, prep dec->scr & mc_tmp offsets
        LDW     .D2T2   *+B4(56), B0            ; B0 = job->ra (0: valid, rows aligned) (-> cyc 5)
||      MV      .L1X    B4, A5                  ; A5 = job
||      MVK     .S1     15552, A3               ; offsetof(dec, scr)
||      MVKL    .S2     0xd8f0, B5              ; offsetof(l2scr, mc_tmp)

        ; cyc 1: push 40B frame, load job->pw, compute &dec->scr
        STW     .D2T2   B3, *B15--[10]          ; SP -= 40; *old_SP = B3
||      LDW     .D1T1   *+A5(24), A8            ; A8 = pw (-> cyc 6)
||      ADD     .L1     A4, A3, A3              ; &dec->scr
||      MVKH    .S2     0xd8f0, B5

        ; cyc 2: save B11:B10, load dec->scr, stash job
        STDW    .D2T2   B11:B10, *+B15[3]       ; SP+24
||      LDW     .D1T1   *A3, A16                ; dec->scr (-> cyc 7)
||      MVK     .S2     16, B7                  ; 16 for (pw > 16) test
||      MV      .L2     B4, B16                 ; B16 = job

        ; cyc 3: save B13:B12, load ref_y_buf, stash dec, set B11=job
        STDW    .D2T2   B13:B12, *+B15[4]       ; SP+32
||      LDW     .D1T1   *+A5(8), A4             ; A4 = ref_y_buf (-> cyc 8)
||      MV      .L1     A4, A17                 ; A17 = dec (reads old A4!)
||      MV      .L2     B16, B11                ; B11 = job

        ; cyc 4: save A11:A10 (T1), load dy (T2), set A11=job
        STDW    .D2T1   A11:A10, *+B15[1]       ; SP+8
||      LDW     .D1T2   *+A5(44), B10           ; B10 = dy (-> cyc 9)
||      MV      .L1     A5, A11                 ; A11 = job (reads old A11 in STDW)

        ; cyc 5: B0 (ra) lands; save A13:A12 (T1), load buf_stride (T2), set A13=dec
   [ B0] B      .S1     _jr_slow                ; invalid or rows to realign -> _jr_slow (lands cyc 11)
||      STDW    .D2T1   A13:A12, *+B15[2]       ; SP+16
||      LDW     .D1T2   *+A11(16), B4           ; B4 = buf_stride (-> cyc 10)
||      MV      .L1     A17, A13                ; A13 = dec (reads old A13 in STDW)

        ; cyc 6: A8 (pw) lands; test pw > 16, load dst_y & ph
        CMPLT   .L2X    B7, A8, B1              ; B1 = (16 < pw) (X2=A8)
||      LDW     .D1T1   *+A11(0), A6            ; A6 = dst_y (-> cyc 11)
||      LDW     .D2T2   *+B11(28), B8           ; B8 = ph (-> cyc 11)

        ; cyc 7: A16 (scr) lands; compute mc_tmp, load dx, save B13=pw
        ADD     .L1X    A16, B5, A12            ; A12 = mc_tmp = scr + 0xd8f0
||      LDW     .D1T1   *+A11(40), A10          ; A10 = dx (-> cyc 12)
||      MV      .S2X    A8, B13                 ; B13 = pw
|| [ B0] ZERO   .L2     B1                      ; suppress _jr_wide if going to _jr_slow

        ; cyc 8: branch to wide loop if pw > 16 (_jr_slow comes back here)
_jr_c8:
   [ B1] B      .S1     _jr_wide                ; if pw > 16 (lands cyc 14)
||      MVK     .S2     1280, B6                ; dst_stride = C64AVC_MAX_WIDTH

        ; cyc 9..10 (delay slots of cyc 5 [B0] B _jr_slow)
        NOP             2

        ; cyc 11 (only reached if ra == 0 or back from _jr_slow; A6 & B8 just landed)
   [!B1] CALL   .S1     _c64avc_mc_luma         ; enters at cyc 17 (all args ready <= cyc 12!)

        ; cyc 12 (B4=buf_stride just landed)
   [!B1] ADDKPC .S2     _jr_after_luma, B3, 0
|| [ B1] MVK    .S1     16, A8                  ; (wide) w = 16

        ; cyc 13 (last delay slot of cyc 8 [B1] B _jr_wide)
   [ B1] MVK    .S2     16, B8                  ; (wide) h = 16
|| [ B1] ZERO   .L2     B12                     ; (wide) off = 0

        ; cyc 14..16 (only reached if !B1; remaining delay slots of CALL _c64avc_mc_luma)
        NOP             3

_jr_after_luma:
        ; cyc 0..3: load chroma args in parallel (2 loads/cyc) & call _c64avc_mc_chroma_nv12
        LDW     .D1T1   *+A11(12), A4           ; ref_uv_buf (-> cyc 5)
||      LDW     .D2T2   *+B11(20), B4           ; cbuf_stride (-> cyc 5)

        LDW     .D1T1   *+A11(4), A6            ; dst_uv (-> cyc 6)
||      LDW     .D2T2   *+B11(36), B8           ; cph (-> cyc 6)

        LDW     .D1T1   *+A11(32), A8           ; cpw (-> cyc 7)
||      LDW     .D2T2   *+B11(52), B10          ; cdy (-> cyc 7)

        LDW     .D1T1   *+A11(48), A10          ; cdx (-> cyc 8)
||      MVK     .S2     1280, B6                ; dst_stride = 1280
||      CALL    .S1     _c64avc_mc_chroma_nv12  ; enters at cyc 9 (all args landed <= cyc 8!)

        ADDKPC  .S2     _jr_after_chroma, B3, 4

_jr_after_chroma:
        ; Shared epilog (both pw<=16 and pw>16): check dec->sh.wp_active, restore frame,
        ; return directly if !wp_active or tail-call _c64avc_mc_job_cold_wp(dec, job)!
        MVK     .S1     15342, A3               ; cyc 0: offsetof(dec, sh.wp_active)
||      MV      .L1X    B15, A31                ; A31 = SP

        ADD     .L1     A13, A3, A3             ; cyc 1: &dec->sh.wp_active
||      LDW     .D2T2   *+B15[10], B3           ; B3 (-> cyc 6)
||      MV      .L2     B11, B4                 ; B4 = job (before B11 restore at cyc 2: interrupt-safe!)

        LDBU    .D1T1   *A3, A0                 ; cyc 2: A0 = wp_active (-> cyc 7)
||      LDDW    .D2T2   *+B15[3], B11:B10       ; B11:B10 (-> cyc 7)

        LDDW    .D1T1   *+A31[1], A11:A10       ; cyc 3: A11:A10 (-> cyc 8)
||      LDDW    .D2T2   *+B15[4], B13:B12       ; B13:B12 (-> cyc 8)

        MV      .L1     A13, A4                 ; cyc 4: A4 = dec (for cold_wp)

        LDDW    .D1T1   *+A31[2], A13:A12       ; cyc 5: A13:A12 (-> cyc 10)
        NOP                                     ; cyc 6: B3 just landed

        ; cyc 7: A0 (wp_active) just landed; restore SP in parallel with RET/tail-call!
   [!A0] RET    .S2     B3                      ; returns at cyc 13 (A13:A12 lands cyc 10!)
|| [ A0] B      .S1     _c64avc_mc_job_cold_wp  ; tail-call cold_wp(dec, job) at cyc 13!
||       ADDAW  .D2     B15, 10, B15            ; SP += 40
        NOP             5

; ---- Wide coalesced run loop (pw > 16: 32, 48, 64; zero stack spills!) ----
_jr_wide:
        ; Iter 0: A4,B4,A6,B6,A8=16,B8=16,A10,B10,A12 already set; B12=0, B13=pw
        CALL    .S1     _c64avc_mc_luma
        ADDKPC  .S2     _jr_wide_chr, B3, 4

_jr_wide_chr:
        LDW     .D1T1   *+A11(12), A4           ; cyc 0: ref_uv_buf (-> cyc 5)
||      LDW     .D2T2   *+B11(20), B4           ; cbuf_stride (-> cyc 5)

        LDW     .D1T1   *+A11(4), A6            ; cyc 1: dst_uv (-> cyc 6)
||      LDW     .D2T2   *+B11(52), B10          ; cdy (-> cyc 6)

        LDW     .D1T1   *+A11(48), A10          ; cyc 2: cdx (-> cyc 7)
||      MVK     .S1     8, A8                   ; cpw = 8
||      MVK     .S2     8, B8                   ; cph = 8

        MVK     .S2     1280, B6                ; cyc 3: dst_stride = 1280
||      CALL    .S1     _c64avc_mc_chroma_nv12  ; enters at cyc 9

        ADDKPC  .S2     _jr_wide_next, B3, 0    ; cyc 4
        ADD     .L1X    A4, B12, A4             ; cyc 5: ref_uv_buf + off (A4 just landed)
        ADD     .L1X    A6, B12, A6             ; cyc 6: dst_uv + off (A6 just landed)
        NOP             2                       ; cyc 7..8 -> enters chroma at cyc 9

_jr_wide_next:
        ADDK    .S2     16, B12                 ; cyc 0: off += 16
        CMPLT   .L2     B12, B13, B0            ; cyc 1: off < pw?

   [!B0] B      .S1     _jr_after_chroma        ; cyc 2: done -> shared epilog (lands cyc 8)

   [ B0] LDW    .D1T1   *+A11(8), A4            ; cyc 3: ref_y_buf (-> cyc 8)
|| [ B0] LDW    .D2T2   *+B11(16), B4           ; buf_stride (-> cyc 8)

   [ B0] LDW    .D1T1   *+A11(0), A6            ; cyc 4: dst_y (-> cyc 9)
|| [ B0] LDW    .D2T2   *+B11(44), B10          ; dy (-> cyc 9)

   [ B0] LDW    .D1T1   *+A11(40), A10          ; cyc 5: dx (-> cyc 10)
||       MVK    .S1     16, A8                  ; w = 16
||       MVK    .S2     16, B8                  ; h = 16

   [ B0] CALL   .S1     _c64avc_mc_luma         ; cyc 6: enters at cyc 12
||       MVK    .S2     1280, B6                ; dst_stride = 1280

   [ B0] ADDKPC .S2     _jr_wide_chr, B3, 0     ; cyc 7 (last delay slot of cyc 2 [!B0] B)
        ADD     .L1X    A4, B12, A4             ; cyc 8: ref_y_buf + off (A4 just landed)
        ADD     .L1X    A6, B12, A6             ; cyc 9: dst_y + off (A6 just landed)
        NOP             2                       ; cyc 10..11 -> enters luma at cyc 12

; ---- job->ra != 0: invalid job (bit 4), or the QDMA fetched the luma and/or chroma rows from src & ~3 ----
; ra = a_y [1:0] | a_uv [3:2] | (fetch_h - 1) [15:8] | (cfetch_h - 1) [23:16] (_c64avc_mc_job_submit_c64x).
; The rows were fetched (ES32) starting a bytes early, buf_stride / cbuf_stride wide: shift the whole block
; down by a bytes in place (rows * stride bytes, rounded up to 64: luma <= 1536 B at slot + 0, chroma <= 704 B
; at slot + 1536, both inside the 2816 B slot), so the kernels see the same aligned rows as an aligned fetch.
; Entered at cyc 11 with the frame pushed; keeps A4 A6 A8 A10-A13 B4 B6-B8 B10 B11 B13; back at _jr_c8.
_jr_slow:
        ; s0: invalid flag, ref_uv_buf, cbuf_stride, a_y
        EXTU    .S2     B0, 27, 31, B2          ; B2 = ra bit 4 (job invalid)
||      LDW     .D1T1   *+A11(12), A26          ; A26 = ref_uv_buf = slot + 1536 (-> s5)
||      LDW     .D2T2   *+B11(20), B9           ; B9 = cbuf_stride (-> s5)
||      AND     .L2     3, B0, B26              ; B26 = a_y

        ; s1: invalid -> cold gray (then a_y = a_uv = 0: no branch below is taken)
   [ B2] B      .S1     _jr_cold_gray           ; lands s7
||      EXTU    .S2     B0, 16, 24, B16         ; B16 = fetch_h - 1
||      MV      .L2     B26, B2                 ; B2 = a_y (luma copy predicate)

        ; s2: buf_stride * (fetch_h - 1), buf_stride + 60, cfetch_h - 1
        MPY     .M2     B4, B16, B28            ; B28 = buf_stride * (fetch_h - 1) (-> s4)
||      ADDAW   .D2     B4, 15, B29             ; B29 = buf_stride + 60
||      EXTU    .S2     B0, 8, 24, B12          ; B12 = cfetch_h - 1
||      MVK     .S1     -1536, A3

        EXTU    .S2     B0, 28, 30, B31         ; s3: B31 = a_uv

        ADD     .L2     B28, B29, B28           ; s4: rows * buf_stride + 60 (rows * buf_stride is a multiple of 4)

        ; s5: A26 & B9 land; luma 64 B blocks, luma dst = slot
        SHRU    .S2     B28, 6, B1              ; B1 = ceil(rows * buf_stride / 64)
||      ADD     .L1     A26, A3, A25            ; A25 = dst = slot (ref_y rows)

        ; s6: luma src, loop count, chroma rows * cbuf_stride, return address
        SUB     .L2     B1, 2, B1               ; BDEC count = blocks - 2
||      ADD     .L1X    B26, A25, A24           ; A24 = src = dst + a_y
||      MPY     .M2     B9, B12, B28            ; B28 = cbuf_stride * (cfetch_h - 1) (-> s8)
||      ADDAW   .D2     B9, 15, B29             ; B29 = cbuf_stride + 60
||      ADDKPC  .S2     _jr_slow_uv, B5, 0      ; return address of the luma copy

        ; s7: luma copy if a_y (returns to _jr_slow_uv); s8..s11 load its first block's chunks 0..3
   [ B2] B      .S1     _jr_ra_lp               ; lands s13
||      ADD     .L2X    8, A25, B25             ; B25 = dst + 8

        LDNDW   .D1T1   *A24++[2], A17:A16      ; s8: chunk 0 (src + 0)
||      ADD     .L2     B25, B26, B24           ; B24 = src + 8
||      ADD     .D2     B28, B29, B28           ; crows * cbuf_stride + 60
||      MV      .S2     B31, B2                 ; B2 = a_uv (chroma copy predicate)

        LDNDW   .D2T2   *B24++[2], B17:B16      ; s9: chunk 1 (src + 8)
||      SHRU    .S2     B28, 6, B12             ; B12 = chroma 64 B blocks (kept across the luma loop)
        LDNDW   .D1T1   *A24++[2], A19:A18      ; s10: chunk 2 (src + 16)
        LDNDW   .D2T2   *B24++[2], B19:B18      ; s11: chunk 3 (src + 24)
        NOP                                     ; s12

_jr_slow_uv:
        ; u0: chroma copy setup (dst = ref_uv_buf; returns to _jr_resume)
        ADDKPC  .S2     _jr_resume, B5, 0       ; return address of the chroma copy
||      MV      .L1     A26, A25                ; A25 = dst = ref_uv_buf
||      SUB     .L2     B12, 2, B1              ; BDEC count = blocks - 2
||      ADD     .S1X    B31, A26, A24           ; A24 = src = dst + a_uv

        ; u1: chroma copy if a_uv; u2..u5 load its first block's chunks 0..3
   [ B2] B      .S1     _jr_ra_lp               ; lands u7
||      ADD     .L2X    8, A26, B25             ; B25 = dst + 8

        LDNDW   .D1T1   *A24++[2], A17:A16      ; u2: chunk 0
||      ADD     .L2     B25, B31, B24           ; B24 = src + 8
        LDNDW   .D2T2   *B24++[2], B17:B16      ; u3: chunk 1
        LDNDW   .D1T1   *A24++[2], A19:A18      ; u4: chunk 2
        LDNDW   .D2T2   *B24++[2], B19:B18      ; u5: chunk 3
        NOP                                     ; u6

_jr_resume:
        CMPLT   .L2     B7, B13, B1             ; B1 = (16 < pw) (B7 = 16 since cyc 2)
||      B       .S1     _jr_c8                  ; back to the cyc 8 dispatch (luma / wide)
        NOP             5

; In-place copy of B1 + 2 blocks of 64 B from src (A24 = src + 32, B24 = src + 40 on entry) down to dst
; (A25 = dst, B25 = dst + 8), dst = src - a (a in 1..3, dst 8B aligned). The caller loads the first block's
; chunks 0..3 (A17:A16, B17:B16, A19:A18, B19:B18) in its branch delay slots; the last iteration loads the
; chunks 0..3 of one block more, unused (reads <= 35 B past the block end, inside the slot).
; Every chunk is loaded before the stores that overlap it (stores trail loads, dst < src).
; Each register pair is loaded once per 12 cycles and stored 5..10 cycles later, before its next load:
; single assignment, so an interrupt (in-flight loads land early) cannot change what is stored.
; LDNDW alone among the packet's memory ops; STDW pairs hit different banks (dst, dst + 8).
; Returns to B5. Clobbers A16-A25 B1 B16-B25.
_jr_ra_lp:
        LDNDW   .D1T1   *A24++[2], A21:A20      ; r0: chunk 4 (src + 32)
        LDNDW   .D2T2   *B24++[2], B21:B20      ; r1: chunk 5 (src + 40)
        LDNDW   .D1T1   *A24++[2], A23:A22      ; r2: chunk 6 (src + 48)
        LDNDW   .D2T2   *B24++[2], B23:B22      ; r3: chunk 7 (src + 56)
        STDW    .D1T1   A17:A16, *A25++[2]      ; r4: chunk 0
||      STDW    .D2T2   B17:B16, *B25++[2]      ;     chunk 1
        STDW    .D1T1   A19:A18, *A25++[2]      ; r5: chunk 2
||      STDW    .D2T2   B19:B18, *B25++[2]      ;     chunk 3
        LDNDW   .D1T1   *A24++[2], A17:A16      ; r6: next block's chunk 0
||      BDEC    .S2     _jr_ra_lp, B1           ; lands r12
        LDNDW   .D2T2   *B24++[2], B17:B16      ; r7: next block's chunk 1
        LDNDW   .D1T1   *A24++[2], A19:A18      ; r8: next block's chunk 2
        LDNDW   .D2T2   *B24++[2], B19:B18      ; r9: next block's chunk 3
        STDW    .D1T1   A21:A20, *A25++[2]      ; r10: chunk 4
||      STDW    .D2T2   B21:B20, *B25++[2]      ;      chunk 5
        STDW    .D1T1   A23:A22, *A25++[2]      ; r11: chunk 6
||      STDW    .D2T2   B23:B22, *B25++[2]      ;      chunk 7

        B       .S2     B5                      ; return
        NOP             5

; ---- Cold error concealment (!valid): restore frame and tail-call cold_gray(job) ----
_jr_cold_gray:
        MV      .L1X    B15, A31
||      MV      .S1     A11, A4                 ; A4 = job

        LDW     .D2T2   *+B15[10], B3
||      LDDW    .D1T1   *+A31[1], A11:A10

        LDDW    .D1T1   *+A31[2], A13:A12
||      LDDW    .D2T2   *+B15[3], B11:B10

        LDDW    .D2T2   *+B15[4], B13:B12

        B       .S1     _c64avc_mc_job_cold_gray
        ADDK    .S2     40, B15
        NOP             4


; ============================================================================
; void c64avc_mc_job_submit_c64x(c64avc_dec_t *dec, const c64avc_mb_t *mb,
;                                uint32_t mb_x, uint32_t mb_y,
;                                uint32_t pos, uint32_t dim, c64avc_mc_job_t *job)
;
; Args: A4=dec, B4=mb, A6=mb_x, B6=mb_y, A8=pos, B8=dim, A10=job
; Zero stack frame, zero callee-saved registers modified.
; Both 2D QDMAs use 32-bit elements (ES32): the rows are fetched from sy & ~3 / su & ~3, a = sy & 3 / su & 3
; bytes early, buf_stride = (fetch_w + a + m) & ~m (m = 7 for full-pel rows read with LDDW, else 3), and
; job->ra tells _c64avc_mc_job_run_c64x to shift them down by a (ra = 0 when both are aligned; 0x10 = invalid).
; The early start stays inside the 32 B DPB pad (x >= -22 - 3) and the row end is the same 4B-rounded end as before.
; Guarded by !$isdefed("C64AVC_QDMA_CPU") so CPU-QDMA builds keep C fallback.
; ============================================================================
        .if !$isdefed("C64AVC_QDMA_CPU")
        .sect   ".c64avc_hot:_c64avc_mc_job_submit_c64x"
        .global _c64avc_mc_job_submit_c64x
_c64avc_mc_job_submit_c64x:
        ; cyc 0: prep dec->scr & dec->dpb.ref_list_l0 offsets, mirror job ptr
        MVK     .S1     15552, A3               ; offsetof(dec, scr)
||      MVK     .S2     14936, B7               ; offsetof(dec, dpb.ref_list_l0) (+16 = l0_len)
||      MV      .D2X    A10, B16                ; B16 = job (B-side mirror)

        ; cyc 1: compute &dec->scr, &dec->dpb.ref_list_l0, unpack blk4 & pw
        ADD     .D1     A4, A3, A3              ; &dec->scr
||      ADD     .L2X    B7, A4, B7              ; &dec->dpb.ref_list_l0[0]
||      SHRU    .S1     A8, 16, A9              ; A9 = blk4
||      EXTU    .S2     B8, 24, 24, B19         ; B19 = pw

        ; cyc 2: load dec->scr & ref_list_l0_len, unpack ph, prep mb+blk4
        LDW     .D1T1   *A3, A17                ; A17 = scr (-> cyc 7)
||      LDBU    .D2T2   *+B7(16), B20           ; B20 = l0_len (-> cyc 7)
||      MVK     .S1     100, A5                 ; offsetof(mb, ref_l0)
||      EXTU    .S2     B8, 16, 24, B18         ; B18 = ph
||      ADD     .L1X    A9, B4, A7              ; mb + blk4
||      MV      .L2X    A9, B9                  ; B9 = blk4

        ; cyc 3: compute &mb->ref_l0[blk4], mb+blk4*4, unpack py & cpw
        ADD     .L1     A7, A5, A7              ; &mb->ref_l0[blk4]
||      ADDAW   .D2     B4, B9, B5              ; mb + blk4*4
||      EXTU    .S1     A8, 16, 24, A16         ; A16 = py
||      EXTU    .S2     B8, 24, 25, B21         ; B21 = cpw

        ; cyc 4: load ref_idx & mv_l0[blk4], prep cur_mb_w offset, unpack cph
        LDB     .D1T1   *A7, A19                ; A19 = ref_idx (signed, -> cyc 9)
||      LDW     .D2T2   *+B5(36), B17           ; B17 = mv (-> cyc 9)
||      MVK     .S1     14190, A3               ; offsetof(dec, cur_mb_w)
||      EXTU    .S2     B8, 16, 25, B22         ; B22 = cph

        ; cyc 5: compute &dec->cur_mb_w, store job->pw, unpack px & buf_idx
        ADD     .D1     A4, A3, A3              ; &dec->cur_mb_w
||      STW     .D2T2   B19, *+B16(24)          ; job->pw
||      EXTU    .S1     A8, 24, 24, A18         ; A18 = px
||      SHRU    .S2     B8, 16, B0              ; B0 = buf_idx

        ; cyc 6: load cur_mb_w, store job->ph, load constants 1280 & 2816
        LDHU    .D1T1   *A3, A22                ; A22 = cur_mb_w (-> cyc 11)
||      STW     .D2T2   B18, *+B16(28)          ; job->ph
||      MVK     .S1     1280, A20               ; C64AVC_MAX_WIDTH
||      MVK     .S2     2816, B24               ; C64AVC_REF_SLOT_BYTES

        ; cyc 7: scr & l0_len land; load cur_mb_h, store cpw, py*1280, shifts
        LDHU    .D1T1   *+A3(2), A24            ; A24 = cur_mb_h (-> cyc 12)
||      STW     .D2T2   B21, *+B16(32)          ; job->cpw
||      SHL     .S1     A6, 4, A6               ; mb_x << 4
||      SHL     .S2     B6, 4, B23              ; mb_y << 4
||      MPY     .M1     A16, A20, A21           ; A21 = py * 1280 (-> cyc 9)
|| [!B0] ZERO   .L2     B24                     ; buf_idx ? 2816 : 0

        ; cyc 8: store cph, x_off, B1=l0_len, py>>1, mb_y<<3
        STW     .D2T2   B22, *+B16(36)          ; job->cph
||      ADD     .L1     A6, A18, A18            ; A18 = x_off = (mb_x<<4) + px
||      MV      .L2     B20, B1                 ; B1 = (l0_len != 0)
||      SHRU    .S1     A16, 1, A23             ; A23 = py >> 1
||      SHL     .S2     B6, 3, B25              ; B25 = mb_y << 3

        ; cyc 9: ref_idx, mv, py*1280 land; validate ref_idx, (py>>1)*1280, mvx>>2
        CMPGTU  .L2X    B20, A19, B2            ; B2 = ((uint32_t)ref_idx < l0_len)
||      ADD     .L1     A21, A18, A21           ; py*1280 + x_off
||      MPY     .M1     A23, A20, A25           ; A25 = (py>>1) * 1280 (-> cyc 11)
||      MVK     .S1     20480, A26              ; offsetof(l2scr, row_uv)
||      EXT     .S2     B17, 16, 18, B26        ; B26 = mvx >> 2

        ; cyc 10: clamp ref_idx, dst_y, scr+20480, scr+(buf_idx?2816:0)
   [!B2] ZERO   .L1     A19                     ; if (ref_idx<0 || ref_idx>=l0_len) ref_idx = 0
||      ADD     .D1     A17, A21, A21           ; A21 = dst_y
||      MVK     .S2     30720, B5               ; offsetof(l2scr, ref_buf)
||      ADD     .S1     A17, A26, A26           ; scr + 20480
||      ADD     .L2X    B24, A17, B24           ; scr + (buf_idx ? 2816 : 0)

        ; cyc 11: cur_mb_w & (py>>1)*1280 land; store dst_y, addr ref_list_l0[ref_idx], ref_y_buf
        STW     .D1T1   A21, *A10               ; job->dst_y
||      ADD     .L2X    B7, A19, B7             ; &dec->dpb.ref_list_l0[ref_idx]
||      ADD     .L1     A26, A25, A25           ; scr + 20480 + (py>>1)*1280
||      SHR     .S1X    B17, 18, A3             ; A3 = mvy >> 2
||      EXT     .S2     B17, 16, 19, B27        ; B27 = mvx >> 3
||      ADD     .D2     B24, B5, B24            ; B24 = ref_y_buf

        ; cyc 12: cur_mb_h lands; check l0_len==0, load slot, compute dst_uv, pic_w, ref_x
   [!B1] B      .S2     _js_invalid             ; if l0_len == 0 -> invalid (exits after cyc 17)
|| [ B1] LDBU   .D2T2   *B7, B28                ; B28 = slot (-> cyc 17)
||      ADD     .L1     A25, A18, A25           ; A25 = dst_uv
||      SHL     .S1     A22, 4, A27             ; A27 = pic_w = cur_mb_w << 4
||      ADD     .L2X    B26, A18, B26           ; B26 = ref_x = x_off + (mvx>>2)
||      STW     .D1T1   A19, *+A10(64)          ; job->ref_idx

        ; cyc 13: store dst_uv (all 6 gray-fill fields done!), pic_h, x_off>>1, dx, cdx
        STW     .D1T1   A25, *+A10(4)           ; job->dst_uv
||      ADD     .L1X    A16, B23, A16           ; mb_y*16 + py
||      SHL     .S1     A24, 4, A28             ; A28 = pic_h = cur_mb_h << 4
||      SHRU    .S2X    A18, 1, B29             ; B29 = x_off >> 1
||      AND     .D2     3, B17, B20             ; B20 = dx
||      AND     .L2     7, B17, B9              ; B9 = cdx

        ; cyc 14: ref_y, pic_w+1, cref_x, dy, pic_cw, store dx
        ADD     .L1     A16, A3, A16            ; A16 = ref_y = mb_y*16 + py + (mvy>>2)
||      ADD     .D1     A27, 1, A27             ; A27 = pic_w + 1
||      ADD     .L2     B29, B27, B27           ; B27 = cref_x = (x_off>>1) + (mvx>>3)
||      EXTU    .S2     B17, 14, 30, B29        ; B29 = dy = (mvy>>16) & 3
||      SHL     .S1     A22, 3, A22             ; A22 = pic_cw = cur_mb_w << 3
||      STW     .D2T2   B20, *+B16(40)          ; job->dx

        ; cyc 15: pic_h+1, (mb_y<<3)+(py>>1), cdy, pic_ch, store dy
        ADD     .D1     A28, 1, A28             ; A28 = pic_h + 1
||      ADD     .L1X    A23, B25, A23           ; (mb_y<<3) + (py>>1)
||      EXTU    .S2     B17, 13, 29, B30        ; B30 = cdy = (mvy>>16) & 7
||      SHL     .S1     A24, 3, A24             ; A24 = pic_ch = cur_mb_h << 3
||      STW     .D2T2   B29, *+B16(44)          ; job->dy

        ; cyc 16: mvy>>3, -20 (B), store cdx, cm
        SHR     .S1X    B17, 19, A3             ; A3 = mvy >> 3
||      MVK     .S2     -20, B5                 ; -20 on B-side
||      STW     .D2T2   B9, *+B16(48)           ; job->cdx
||      MVK     .L2     7, B6                   ; B6 = cm = 7 (cdx == 0), 3 set at cyc 25 if cdx

        ; cyc 17: slot lands (last delay slot of cyc 12 [!B1] B _js_invalid)
        ADD     .L1     A23, A3, A23            ; A23 = cref_y
||      CMPGTU  .L2     B28, 4, B1              ; B1 = (slot >= 5)
||      MVK     .S1     14696, A7               ; offsetof(dec, dpb.pics)
||      MVK     .S2     48, B7                  ; sizeof(c64avc_dpb_pic_t)
||      STW     .D2T2   B30, *+B16(52)          ; job->cdy

        ; cyc 18 (only reached if l0_len != 0): check slot>=5, slot*48, ref_x<-20, m_y
   [ B1] B      .S2     _js_invalid             ; if slot >= 5 -> invalid (exits after cyc 23)
||      MPY     .M2     B28, B7, B28            ; slot * 48 (-> cyc 20)
||      CMPLT   .L2     B26, B5, B0             ; ref_x < -20
||      ADD     .D1     A4, A7, A7              ; &dec->dpb.pics[0]
||      MVK     .S1     -20, A5                 ; -20 on A-side
||      MVK     .D2     7, B4                   ; B4 = m_y = 7 (full-pel), 3 set at cyc 30 if dx | dy

        ; cyc 19: clamp ref_x lo, ref_y<-20, prep 1536, 5, B2=(dx!=0)
   [ B0] MV     .L2     B5, B26                 ; if (ref_x < -20) ref_x = -20
||      CMPLT   .L1     A16, A5, A0             ; ref_y < -20
||      MVK     .S1     1536, A26               ; ref_uv_buf - ref_y_buf
||      MVK     .D2     5, B7                   ; 5 for fetch_w
||      MV      .S2     B20, B2                 ; B2 = (dx != 0)

        ; cyc 20: slot*48 lands; clamp ref_y lo, ref_x > pic_w+1, &pics[slot], pad_l=2
   [ A0] MV     .L1     A5, A16                 ; if (ref_y < -20) ref_y = -20
||      CMPGT   .L2X    B26, A27, B0            ; ref_x > pic_w + 1
||      ADD     .S1X    A7, B28, A7             ; A7 = &dec->dpb.pics[slot]
||      MVK     .D2     2, B5                   ; pad_l = 2

        ; cyc 21: LDDW pic->uv:pic->y (guarded by [!B1]), clamp ref_x hi, ref_y>pic_h+1, A1=(dy!=0)
   [!B1] LDDW   .D1T1   *+A7[1], A9:A8          ; A8=pic->y, A9=pic->uv (-> cyc 26)
|| [ B0] MV     .L2X    A27, B26                ; if (ref_x > pic_w+1) ref_x = pic_w+1
||      CMPGT   .L1     A16, A28, A0            ; ref_y > pic_h + 1
||      MV      .S1X    B29, A1                 ; A1 = (dy != 0)
|| [!B2] ZERO   .D2     B5                      ; pad_l = (dx != 0) ? 2 : 0
|| [!B2] ZERO   .S2     B7                      ; (dx != 0) ? 5 : 0

        ; cyc 22: clamp ref_y hi, ref_uv_buf, cref_x<-10, ref_x-pad_l, fetch_w
   [ A0] MV     .L1     A28, A16                ; if (ref_y > pic_h+1) ref_y = pic_h+1
||      ADD     .S1X    A26, B24, A26           ; A26 = ref_uv_buf = ref_y_buf + 1536
||      CMPLT   .L2     B27, -10, B0            ; cref_x < -10
||      MVK     .D1     2, A5                   ; pad_t = 2
||      SUB     .D2     B26, B5, B26            ; ref_x - pad_l
||      ADD     .S2     B19, B7, B7             ; fetch_w = pw + (dx?5:0)

        ; cyc 23 (last delay slot of cyc 18 [B1] B _js_invalid)
   [!A1] ZERO   .L1     A5                      ; pad_t = (dy != 0) ? 2 : 0
||      MVK     .D1     5, A28                  ; 5 for fetch_h
|| [ B0] MVK    .S2     -10, B27                ; if (cref_x < -10) cref_x = -10
||      AND     .D2     3, B26, B8              ; B8 = a_y = sy & 3 (pic->y, 1344 are multiples of 4)
||      MVK     .S1     1344, A29               ; C64AVC_DPB_STRIDE_Y
||      MV      .L2     B9, B2                  ; B2 = (cdx != 0)

        ; cyc 24 (only reached if slot < 5): ref_y-pad_t, cref_x>pic_cw, fetch_w+a_y, cpw+(cdx?1:0), aligned x
        SUB     .L1     A16, A5, A16            ; ref_y - pad_t
|| [!A1] ZERO   .D1     A28                     ; (dy != 0) ? 5 : 0
||      CMPGT   .L2X    B27, A22, B0            ; cref_x > pic_cw
||      ADD     .D2     B7, B8, B7              ; fetch_w + a_y (bytes per row from sy & ~3)
|| [ B2] ADD    .S2     B21, 1, B21             ; cpw + (cdx ? 1 : 0)
||      AND     .S1X    -4, B26, A7             ; A7 = (ref_x - pad_l) & ~3

        ; cyc 25: (ref_y-pad_t)*1344, fetch_h, clamp cref_x hi, cref_y<-10, cfetch_w, store ref_uv_buf, cm
        MPY     .M1     A16, A29, A16           ; (ref_y - pad_t) * 1344 (-> cyc 27)
||      ADD     .S1X    A28, B18, A28           ; fetch_h = ph + (dy?5:0)
|| [ B0] MV     .L2X    A22, B27                ; if (cref_x > pic_cw) cref_x = pic_cw
||      CMPLT   .L1     A23, -10, A0            ; cref_y < -10
||      SHL     .S2     B21, 1, B21             ; cfetch_w = (cpw + (cdx?1:0)) << 1
||      STW     .D1T1   A26, *+A10(12)          ; job->ref_uv_buf
|| [ B2] MVK    .D2     3, B6                   ; cm = cdx ? 3 : 7 (chroma full-pel x rows 8B aligned)

        ; cyc 26: pic->y & pic->uv land; check NULL, clamp cref_y lo, fetch_h-1, cfetch_w+cm
        CMPEQ   .L1     A8, 0, A2               ; pic->y == 0
||      CMPEQ   .L2X    0, A9, B2               ; pic->uv == 0
|| [ A0] MVK    .S1     -10, A23                ; if (cref_y < -10) cref_y = -10
||      SUB     .D1     A28, 1, A28             ; fetch_h - 1
||      MV      .S2     B30, B0                 ; B0 = (cdy != 0)
||      ADD     .D2     B21, B6, B21            ; cfetch_w + cm

        ; cyc 27: (ref_y-pad_t)*1344 lands; null_pic, cfetch_h, cref_y>pic_ch, a_uv
        OR      .L2X    B2, A2, B1              ; B1 = (pic->y==0 || pic->uv==0)
|| [ B0] ADD    .D2     B22, 1, B22             ; cfetch_h = cph + (cdy ? 1 : 0)
||      CMPGT   .L1     A23, A24, A0            ; cref_y > pic_ch
||      ADD     .D1     A8, A16, A16            ; pic->y + (ref_y-pad_t)*1344
||      SHL     .S1     A28, 16, A28            ; (fetch_h - 1) << 16
||      EXTU    .S2     B27, 31, 30, B31        ; B31 = a_uv = su & 3 = (cref_x & 1) << 1

        ; cyc 28: branch if null pic; finish sy & ~3, clamp cref_y hi, cfetch_w+cm+a_uv
   [ B1] B      .S2     _js_invalid             ; if null pic -> invalid (exits after cyc 33)
|| [ A0] MV     .L1     A24, A23                ; if (cref_y > pic_ch) cref_y = pic_ch
||      ADD     .S1     A16, A7, A16            ; A16 = sy & ~3 = pic->y + ... + ((ref_x-pad_l) & ~3)
||      SUB     .L2     B22, 1, B22             ; cfetch_h - 1
||      ADD     .D2     B21, B31, B21           ; cfetch_w + cm + a_uv

        ; cyc 29: cref_y*1344, cbuf_stride, (cfetch_h-1)<<16, dx|dy, (fetch_h-1)<<8
        MPY     .M1     A23, A29, A23           ; cref_y * 1344 (-> cyc 31)
||      ANDN    .L2     B21, B6, B21            ; B21 = cbuf_stride = (cfetch_w + a_uv + cm) & ~cm
||      SHL     .S2     B22, 16, B22            ; (cfetch_h - 1) << 16
||      OR      .D2     B20, B29, B2            ; B2 = dx | dy (0 = luma full-pel)
||      SHRU    .S1     A28, 8, A6              ; A6 = (fetch_h - 1) << 8 (for job->ra)

        ; cyc 30: m_y, u_el, ra low bits (a_y | a_uv << 2), QDMA base lo (A)
   [ B2] MVK    .L2     3, B4                   ; m_y = (dx | dy) ? 3 : 7 (luma full-pel rows 8B aligned)
||      SHRU    .S2     B21, 2, B28             ; u_el = cbuf_stride >> 2 (ES32)
||      ADDAW   .D2     B8, B31, B1             ; B1 = a_y + (a_uv << 2) (0 = both aligned)
||      MVKL    .S1     0x02000004, A3          ; QDMA_QSRC lo

        ; cyc 31: cref_y*1344 lands; pic->uv+cref_y*1344, fetch_w+a_y+m_y, ra row counts, QDMA base hi
        ADD     .L1     A9, A23, A9             ; pic->uv + cref_y * 1344
||      ADD     .L2     B7, B4, B7              ; fetch_w + a_y + m_y
||      OR      .D2X    A6, B22, B30            ; B30 = (cfetch_h - 1) << 16 | (fetch_h - 1) << 8
||      MVKL    .S2     0x02000004, B18         ; QDMA_QSRC lo
||      MVKH    .S1     0x02000004, A3          ; A3 = 0x02000004

        ; cyc 32: buf_stride, u_cnt, u_gap, QDMA base hi, qopt lo
        ANDN    .L2     B7, B4, B19             ; B19 = buf_stride = (fetch_w + a_y + m_y) & ~m_y
||      OR      .D2     B22, B28, B22           ; B22 = u_cnt
||      MVKH    .S2     0x02000004, B18         ; B18 = 0x02000004
||      SUB     .L1X    A29, B21, A21           ; A21 = 1344 - cbuf_stride (B21 written cyc 29 -> 0 XP)
||      MVKL    .S1     0x65200001, A22         ; qopt lo

        ; cyc 33 (last delay slot of cyc 28 [B1] B _js_invalid): y_el, buf_stride<<1, store buf_stride
        SHRU    .S2     B19, 2, B17             ; y_el = buf_stride >> 2 (ES32)
||      ADD     .L2     B19, B19, B26           ; B26 = buf_stride << 1
||      STW     .D2T2   B19, *+B16(16)          ; job->buf_stride
||      MVKH    .S1     0x65200001, A22         ; A22 = qopt = 0x65200001 (ES32)

        ; cyc 34 (only reached if valid!): save CSR, pad_t*(buf_stride<<1), y_cnt, y_gap, u_qidx
        MVC     .S2     CSR, B20                ; save CSR
|| [!A1] ZERO   .L2     B26                     ; pad_t ? (buf_stride<<1) : 0
||      OR      .D2X    A28, B17, B17           ; B17 = y_cnt = (fetch_h-1) << 16 | y_el
||      SUB     .L1X    A29, B19, A19           ; A19 = 1344 - buf_stride (B19 written cyc 32 -> 0 XP)
||      SHL     .S1     A21, 16, A21            ; A21 = u_qidx = (1344 - cbuf_stride) << 16

        ; cyc 35: CSR & ~1, y_qidx (SPRU234C 1.4.2.2 FS=1), y_src mid, valid=1
        AND     .L2     -2, B20, B23            ; CSR & ~1
||      MVK     .S2     1, B25                  ; valid = 1
||      ADD     .D2     B24, B26, B26           ; ref_y_buf + (pad_t ? buf_stride<<1 : 0)
||      SHL     .S1     A19, 16, A19            ; A19 = y_qidx = (1344 - buf_stride) << 16

        ; cyc 36: disable GIE, saved GIE bit, y_src final
        MVC     .S2     B23, CSR                ; disable GIE
||      AND     .D2     1, B20, B20             ; saved GIE
||      ADD     .L2     B26, B5, B26            ; B26 = y_src = ref_y_buf + ... + pad_l

        ; cyc 37: Y QSRC || QDST; su: (cref_x & ~1); ra
        STW     .D1T1   A16, *A3                ; Y QSRC = sy & ~3
||      STW     .D2T2   B24, *+B18[2]           ; Y QDST = ref_y_buf
||      AND     .L2     -2, B27, B27            ; cref_x & ~1
||      OR      .S2     B1, B30, B0             ; B0 = ra = a_y | a_uv << 2 | rows

        ; cyc 38: Y QCNT || QIDX; su: (cref_x & ~1) << 1 = (cref_x << 1) & ~3; ra = 0 if aligned
        STW     .D2T2   B17, *+B18[1]           ; Y QCNT = y_cnt
||      STW     .D1T1   A19, *+A3[3]            ; Y QIDX = (1344 - buf_stride) << 16
||      ADD     .L2     B27, B27, B27           ; (cref_x << 1) & ~3
|| [!B1] ZERO   .S2     B0                      ; ra = 0: no realign in mc_job_run

        ; cyc 39: Y QSOPT (triggers Y!) || job->valid = 1; su & ~3
        STW     .D1T1   A22, *+A3[7]            ; Y QSOPT (ES32)
||      STW     .D2T2   B25, *+B16(68)          ; job->valid = 1
||      ADD     .L2X    B27, A9, B27            ; B27 = su & ~3 (A9 written cyc 31 -> 0 XP)

        ; cyc 40: UV QSRC || QIDX
        STW     .D2T2   B27, *B18               ; UV QSRC = su & ~3
||      STW     .D1T1   A21, *+A3[3]            ; UV QIDX = (1344 - cbuf_stride) << 16

        ; cyc 41: UV QCNT || QDST || RET B3 (5 delay slots -> returns at cyc 47!)
        STW     .D2T2   B22, *+B18[1]           ; UV QCNT = u_cnt
||      STW     .D1T1   A26, *+A3[2]            ; UV QDST = ref_uv_buf
||      RET     .S2     B3

        ; cyc 42..46: delay slots of RET B3 (trigger UV QDMA, store job fields & restore GIE)
        STW     .D1T1   A22, *+A3[7]            ; cyc 42: UV QSOPT (triggers UV!)
||      STW     .D2T2   B26, *+B16(8)           ; job->ref_y_buf = y_src
        MVC     .S2     CSR, B23                ; cyc 43
||      STW     .D2T2   B0, *+B16(56)           ; job->ra
        OR      .L2     B23, B20, B23           ; cyc 44
||      STW     .D2T2   B21, *+B16(20)          ; job->cbuf_stride
        MVC     .S2     B23, CSR                ; cyc 45: restore GIE
        NOP                                     ; cyc 46 -> returns!

_js_invalid:
        RET     .S2     B3
||      ZERO    .L1     A3
||      MVK     .S1     0x10, A5                ; job->ra bit 4: invalid (mc_job_run -> cold gray)
        STW     .D1T1   A3, *+A10(68)           ; job->valid = 0
        STW     .D1T1   A5, *+A10(56)           ; job->ra = 0x10
        NOP             3
        .endif                                  ; !$isdefed("C64AVC_QDMA_CPU")
