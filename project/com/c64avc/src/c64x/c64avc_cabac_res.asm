; c64avc_cabac_res.asm: the block loop of dec_residual() in c64avc_cabac.c (H.264 7.3.5.3 residual( 0, 15 ) for
; 4:2:0 with CABAC: coded_block_flag, significance map, levels) in C64x assembly.
;
;   int c64avc_res_c64x(c64avc_cabac_t *c, c64avc_mb_t *mb, uint32_t need, uint32_t *g,
;                       const res_blk_t *tab, uint8_t *pos, const void *const *aux)
;
; Uses the DbitsLeft CABAC engine scheme with hand-scheduled hot loops:
;   - coded_block_flag run R_CBF: 14 cycles per block, 13 cycles from R_0134 to R_C4;
;   - R_C4, coded 4x4 block from coded_block_flag = 1 into the significance map: 21 cycles to the kernel;
;   - 4x4 significance map (R_SK and its two exits): 9 cycles per decision;
;   - 8x8 significance map (R_SK8): 12 cycles per decision;
;   - level loop R_08a8: 14 cycles per coefficient, with scan kept in A28;
;   - gt1 prefix loop R_0aa4: 8 cycles per bin.
; A cross-path read (.xX) of a register written the cycle before stalls one extra cycle (SPRU732J 3.7.4).
; R_SK, R_0aa4 and R_08a8 avoid single-cycle cross-path stalls (shm compare on .L2, LDNW straight into B with
; .D1T2, SWAP4/PACK2 on .L2, predicate in a B register).
;
; The C version (-DC64AVC_RES_C, and non-C64x builds) is the bit-exact reference.
;
; Its only caller, dec_residual() in c64avc_cabac_resw.asm, reads more than the status (A4) at the return:
; B27 = mb, B28 = g[0], B29 = g[1] (as stored through gp), A6 = cabac.pad[0], B4 = cabac.bits_left (as saved).
; Both exits (R_0da8, R_0dc4 / R_0de4) leave them so; a change here has to keep that.
;
; Bitstream bytes are fetched with unaligned word loads at the read position, so past c->end the look-ahead
; may read past the buffer end (a valid slice terminates before consuming those bits).
; Offsets: c64avc_cabac_t range 0, low 4, bits_left 8, ptr 12, end 16, pad[0] 38, ctx 40; res_blk_t (20 bytes)
; cbf 0, sig 2, last 4, abs 6, off 8, word 10, sa 11, sb 12, n1 13, gt1max 14, nzero 15, scan 16; aux = cab_row,
; cab_tr, sig_inc_8x8, last_inc_8x8. Both layouts are checked at compile time in c64avc_cabac.c.
; B14 (the blob's data page pointer) is never used; no SPLOOP (the DM642 is a C64x).
        .sect   ".c64avc_hot:_c64avc_res_c64x"
        .global _c64avc_res_c64x
_c64avc_res_c64x:
          MV      .L1X   B15,A31                            ; MV SP,A31                          |116|
||        STW     .D2T1  A11,*B15--[14]                     ; STW A11,*SP--(56)                  |116|
||        MV      .S1    A4,A11                             ; MV cab',ctx                        |116|
||        MV      .D1    A6,A0                              ; MV need$2,need$1                   |116|
||        MVK     .S2    0x0100,B20                         ; MVK 0x100,c256                     |141|
||        MV      .L2    B4,B27                             ; MV mb',mb                          |116|

          ADDK    .S1    40,A11                             ; ADDK 0x28,ctx                      |137|
||        STDW    .D2T2  B13:B12,*+B15[5]                   ; STDW B13:B12,*+SP(40)              |116|
||        MV      .L2    B6,B12                             ; MV gp',gp                          |116|
||        STDW    .D1T1  A13:A12,*-A31[5]                   ; STDW A13:A12,*-A31(40)             |116|
||        MV      .L1    A4,A12                             ; MV cab',cab                        |116|
||        MVK     .S2    0x0018,B17                         ; MVK 0x18,c24                       |140|

          NEG     .L1    A0,A3                              ; NEG need$1,t$3                     |152|
||        ADDK    .S1    620,A8                             ; ADDK 0x26c,tabe$1                  |143|
||        MV      .L2X   A10,B3                             ; MV aux',aux                        |116|
||        LDBU    .D1T1  *-A11[2],A4                        ; LDBU *-ctx(2),t2                   |138|
||        STW     .D2T2  B3,*+B15[12]                       ; STW B3,*+SP(48)                    |116|

          SUB     .L2X   A6,0x1,B6                          ; ADD 0xffffffff,need$2,t$1          |153|
||        LDW     .D1T1  *+A12[3],A5                        ; LDW *+cab(12),bp$1                 |135|
||        AND     .L1    A0,A3,A3                           ; AND need$1,t$3,t$3                 |152|
||        LDW     .D2T2  *+B12[1],B29                       ; LDW *+gp(4),g1                     |147|

          LMBD    .L1    1,A3,A3                            ; LMBD 0x1,t$3,t$3                   |152|
||        LDW     .D2T1  *+B3[1],A24                        ; LDW *+aux(4),trt                   |145|
||        MV      .L2X   A8,B30                             ; MV tabe$1,tabe                     |132|
||        LDW     .D1T2  *+A12[0],B5                        ; LDW *cab,rng                       |132|

          ADDAW   .D1    A3,A3,A7                           ; ADDAW t$3,t$3,t$2                  |152|
||        LDW     .D2T2  *+B12[0],B28                       ; LDW *gp,g0                         |146|
|| [!A0]  B       .S1    R_0dc4                             ; [!need$1] B $C$L35                 |148|
||        MV      .L2X   A6,B26                             ; MV need$2,need                     |116|

          LDW     .D2T1  *+B3[0],A29                        ; LDW *aux,rowt                      |144|
||        SUBAW   .D1    A8,A7,A13                          ; SUBAW tabe$1,t$2,d                 |152|

          LDW     .D1T2  *+A12[1],B21                       ; LDW *+cab(4),low                   |133|

          STDW    .D2T2  B11:B10,*+B15[4]                   ; STDW B11:B10,*+SP(32)              |116|
||        ADD     .L1    A5,A4,A9                           ; ADD bp$1,t2,bp                     |139|
||        STDW    .D1T1  A15:A14,*-A31[4]                   ; STDW A15:A14,*-A31(32)             |116|

          STW     .D1T1  A10,*-A31[1]                       ; STW A10,*-A31(4)                   |116|
||        MV      .L1X   B8,A31                             ; MV pos',pos                        |116|

          LDW     .D1T2  *+A12[2],B4                        ; LDW *+cab(8),bits                  |134|

          LDHU    .D1T1  *+A13[0],A2                        ; LDHU *d,cbf                        |155|
||        MV      .L1X   B26,A3                             ; MV need,need$3                     ||

          AND     .L1X   A3,B6,A3                           ; AND need$3,t$1,need$3              |154|
||        LDBU    .D1T1  *+A13[10],A1                       ; LDBU *+d(10),word                  |156|

          SET     .S1    A3,30,30,A4                        ; SET need$3,0x1e,0x1e,t2            |165|
||        MV      .L1X   B28,A8                             ; MV g0,g                            |161|
||        SUB     .D1    A3,0x1,A16                         ; ADD 0xffffffff,need$3,t$4          |167|

          NEG     .L1    A4,A5                              ; NEG t2,t$6                         |166|
||        LDBU    .D1T1  *+A13[12],A6                       ; LDBU *+d(12),sb                    |158|
||        MV      .S1X   B30,A30                            ; MV tabe,tabe$2                     |161|
||        MV      .L2X   A3,B26                             ; MV need$3,need                     |154|

          AND     .L1    A4,A5,A4                           ; AND t2,t$6,t$5                     |166|
||        LDBU    .D1T1  *+A13[11],A5                       ; LDBU *+d(11),sa                    |157|

   [!A2]  B       .S1    R_0344                             ; [!cbf] B $C$L4                     |160|
||        LMBD    .L1    1,A4,A4                            ; LMBD 0x1,t$5,t$5                   |166|

          ADDAW   .D1    A4,A4,A7                           ; ADDAW t$5,t$5,t$2                  |166|
|| [A1]   MV      .L1X   B29,A8                             ; [ word] MV g1,g                    |161|
||        AND     .S1    A3,A16,A4                          ; AND need$3,t$4,nneed               |168|

          SUBAW   .D1    A30,A7,A7                          ; SUBAW tabe$2,t$2,dn                |166|
||        ADD     .L1    A11,A2,A3                          ; ADD ctx,cbf,cp$1                   |161|

   [A2]   SHRU    .S1    A8,A6,A6                           ; [ cbf] SHRU g,sb,tb$1              |161|

          ADD     .L2X   1,A5,B22                           ; ADD 0x1,sa,kk                      |159|

   [A2]   SHRU    .S1    A8,A5,A5                           ; [ cbf] SHRU g,sa,ta$1              |161|

          AND     .L2X   1,A6,B6                            ; AND 0x1,tb$1,tb                    |161|

          AND     .L2X   1,A5,B7                            ; AND 0x1,ta$1,ta                    |161|

          ADDAH   .D2    B7,B6,B6                           ; ADDAH ta,tb,inc                    |161|

          ADD     .L2X   B6,A3,B6                           ; ADD cp$1,inc,cp                    |161|
||        LDNW    .D1T1  *+A9[0],A28                        ; LDNW *bp,fw$9                      |200|

          LDBU    .D2T1  *+B6[0],A3                         ; LDBU *cp,st'                       |162|

          LDBU    .D1T1  *+A7[12],A16                       ; LDBU *+dn(12),nsb                  |172|

          LDBU    .D1T1  *+A7[10],A0                        ; LDBU *+dn(10),nword                |170|

          LDHU    .D1T1  *+A7[0],A6                         ; LDHU *dn,ncbf                      |169|

          LDBU    .D1T2  *+A7[11],B18                       ; LDBU *+dn(11),nsa                  |171|

          LDHU    .D1T2  *+A24[A3],B16                      ; LDHU *+trt[st'],tr                 |164|

          SET     .S1    A4,30,30,A3                        ; SET nneed,0x1e,0x1e,t2$1           |186|
||        LDW     .D1T2  *+A29[A3],B7                       ; LDW *+rowt[st'],row                |163|
||        MV      .L1X   B28,A5                             ; MV g0,g'                           |182|
||        SHRU    .S2    B5,0x3,B31                         ; SHRU rng,0x3,q$6                   |200|
||        SUB     .L2X   A4,0x1,B9                          ; ADD 0xffffffff,nneed,t$7           |188|

          NOP     3                    ; row / tr / nsa above land by R_0134 + 1 (the loop reads them at c1)

R_0134:
; ---- cbfr: a run of coded_block_flag decisions, one block per 14-cycle iteration ----
; In: A13 d, A1 word, B22 kk, B26 need (the blocks after this one), B7 / B16 row / tr and B6 cp of this block's
;   context; A7 dn, A0 nword, A6 ncbf, B18 nsa (-nsa in the loop), A16 nsb of the next block, A4 nneed (the blocks after it), A3 =
;   SET(nneed, 30, 30), B9 = nneed - 1; A5 = g0 (the next block's grid is chosen here), B31 = rng >> 3, A28 the
;   raw word at bp; A22 = 255 in the loop. Each iteration decodes this block's flag while it finds the next block's context (ncp, its
;   state, forwarded from this decision when it is the same context) and loads the descriptor after that (dnn).
;   bin = 1: [B1] B R_C4 at c7 (c8..c12, run on the way there, finish the engine and change A1 / A13 / B22 /
;   B26 only under [!B1]). bin = 0 and a next 4x4 block: [!B0] B R_CBF at c9. Otherwise it falls out at c15.
   [A0]   MV      .L1X   B29,A5               ; the next block's grid
||        AND     .L2    B31,B17,B8           ; q
||        MVK     .S1    255,A22
||        NEG     .S2    B18,B18              ; -nsa
R_CBF:
          ADD     .D1    A11,A6,A18                 ; c1: ctx + ncbf
||        SHRU    .S1    A5,A16,A30                 ; c1: g >> nsb
||        ROTL    .M2X   A5,B18,B13                 ; c1: g rotated right by nsa (B18 = -nsa)
||        NEG     .L1    A3,A27                     ; c1
||        SHRU    .S2    B7,B8,B23                  ; c1

          AND     .S1    1,A30,A30                  ; c2
||        CMPEQ   .L1X   0,B26,A15                  ; c2: need == 0
||        CMPEQ   .L2X   0,A6,B31                   ; c2: ncbf == 0
||        AND     .D1    A3,A27,A27                 ; c2
||        EXTU    .S2    B23,24,24,B23              ; c2: rl
||        AND     .D2    1,B16,B10                  ; c2: valMPS

          ADDAH   .D1    A18,A30,A18                ; c3
||        AND     .S2    1,B13,B13                  ; c3
||        LMBD    .L1    1,A27,A27                  ; c3
||        SUB     .D2    B5,B23,B19                 ; c3: rm
||        LMBD    .L2    1,B23,B24                  ; c3
||        AND     .S1X   A22,B16,A23                ; c3: MPS next state (A22 = 255)

          ADD     .L1X   A18,B13,A21                ; c4: ncp
||        MPY     .M2X   5,A27,B13                  ; c4
||        SHL     .S2    B19,B4,B25                 ; c4: sc
||        CMPLTU  .L2    B19,B20,B11                ; c4: shm
||        SUB     .D2    B24,23,B24                 ; c4: shl

          LDBU    .D1T1  *A21,A8                    ; c5: nst
||        OR      .D2X   B31,A15,B31                ; c5
||        CMPLTU  .L2    B21,B25,B2                 ; c5: mps
||        SWAP4   .L1    A28,A26                    ; c5
||        SHRU    .S1X   B16,8,A25                  ; c5: LPS next state

          CMPEQ   .L1X   A21,B6,A2                  ; c6: eq: same context as block k
||        SUBAW   .D2    B30,B13,B13                ; c6: dnn
||        CMPEQ   .L2    B2,B10,B1                  ; c6: bin
|| [B2]   SHL     .S2    B19,B11,B5                 ; c6: rng (MPS)
|| [B2]   MV      .S1    A23,A19                    ; c6
|| [!B2]  MV      .D1    A25,A19                    ; c6

   [B1]   B       .S1    R_C4                       ; c7
||        OR      .L2    B1,B31,B0                  ; c7: bin or exit
|| [!B2]  SHL     .S2    B23,B24,B5                 ; c7: rng (LPS)
|| [A2]   LDW     .D1T2  *+A29[A19],B7              ; c7
|| [!B1]  MV      .L1    A0,A1                      ; c7
||        LDBU    .D2T1  *+B13[10],A0               ; c7: nnword

   [B2]   SUB     .S2    B4,B11,B4                  ; c8
|| [!B2]  SUB     .L2    B4,B24,B4                  ; c8
|| [A2]   LDHU    .D1T2  *+A24[A19],B16             ; c8
|| [!B1]  MV      .S1    A7,A13                     ; c8
||        AND     .L1X   A4,B9,A17                  ; c8: nnneed
||        LDHU    .D2T1  *B13,A6                    ; c8: nncbf

   [!B2]  SUB     .S2    B21,B25,B21                ; c9
|| [!B0]  B       .S1    R_CBF                      ; c9
||        CMPGT   .L2    8,B4,B0                    ; c9: rf
||        LDBU    .D2T2  *+B13[11],B11              ; c9: nnsa
||        MV      .L1X   B28,A5                     ; c9

   [B0]   PACK2   .L2X   B21,A26,B21                ; c10
|| [B0]   ADDK    .S2    16,B4                      ; c10
|| [B0]   ADD     .S1    2,A9,A9                    ; c10
|| [!A2]  LDW     .D1T2  *+A29[A8],B7               ; c10
||        LDBU    .D2T1  *+B13[12],A16              ; c10: nnsb
||        MV      .L1X   B13,A7                     ; c10

          SHRU    .S2    B5,3,B31                   ; c11
||        STB     .D2T1  A19,*B6                    ; c11
|| [!A2]  LDHU    .D1T2  *+A24[A8],B16              ; c11
|| [!B1]  MV      .L2X   A4,B26                     ; c11
||        SET     .S1    A17,30,30,A3               ; c11
||        MV      .L1    A17,A4                     ; c11

          AND     .L2    B31,B17,B8                 ; c12: q for block k+1
||        ADD     .S2X   -1,A17,B9                  ; c12
|| [A0]   MV      .L1X   B29,A5                     ; c12

          LDNW    .D1T1  *A9,A28                    ; c13
||        SUB     .L2    1,B18,B22                  ; c13: kk = nsa + 1
||        MV      .S2X   A21,B6                     ; c13

          NEG     .L2    B11,B18                    ; c14
; ---- out of the run with bin = 0: no next block (A15 = need == 0) or it is 8x8 (A13, B22, B26 are its) ----
          MV      .L1    A15,A1
   [A1]   B       .S1    R_0dc4
  [!A1]   B       .S1    R_0344
          NOP     5

R_0344:
          LDHU    .D1T1  *+A13[2],A17                       ; LDHU *+d(4),lasto                  |257|

          LDW     .D1T1  *+A13[4],A27                       ; LDW *+d(16),scan                   |263|
||        MVK     .S2    0x0063,B6                          ; MVK 0x63,t$1                       |238|

          LDHU    .D1T1  *+A13[1],A6                        ; LDHU *+d(2),sigo                   |256|
||        SHL     .S2    B6,B22,B6                          ; SHL t$1,kk,t$1                     |239|
||        MV      .L1X   B28,A3                             ; MV g0,g0'                          ||

          LDBU    .D1T1  *+A13[15],A16                      ; LDBU *+d(15),nz                    |262|
||        MV      .L1X   B30,A26                            ; MV tabe,tabe$4                     |276|

          OR      .L1X   A3,B6,A3                           ; OR g0',t$1,g0'                     |240|
||        MVK     .S1    0x0000,A14                         ; ZERO gt1                           |274|
||        LDBU    .D1T2  *+A13[14],B13                      ; LDBU *+d(14),gt1max                |261|

          LDHU    .D1T1  *+A13[4],A18                       ; LDHU *+d(8),off                    |259|
||        SUB     .L1X   B26,0x1,A4                         ; ADD 0xffffffff,need,t$5            |250|
||        MVK     .S1    0x0000,A28                         ; ZERO i                             |275|

          MV      .L1X   B26,A3                             ; MV need,need$3                     ||
||        MV      .L2X   A3,B28                             ; MV g0',g0                          |240|
||        ADD     .S1    A11,A17,A15                        ; ADD ctx,lasto,lastp                |270|
||        MVK     .S2    0x0000,B16                         ; ZERO lt4                           |301|
||        MVK     .D1    0,A30                              ; ZERO nsig                          |273|

R_0390:
          LDHU    .D1T2  *+A13[3],B7                        ; LDHU *+d(6),abso                   |258|
||        ADD     .L1    A11,A6,A19                         ; ADD ctx,sigo,sigp                  |268|

R_0398:
          MV      .L1    A2,A1                              ; MV cbf,A1                          ||

   [!A1]  MVK     .L2    1,B0                               ; [!A1] MVK 0x1,B0                   ||

R_03a0:
          AND     .L1    A3,A4,A3                           ; AND need$3,t$5,pnneed              |251|
||        SET     .S1    A3,30,30,A4                        ; SET need$3,0x1e,0x1e,t2            |248|
||        LDBU    .D1T2  *+A13[13],B19                      ; LDBU *+d(13),n1                    |260|
||        MV      .L2X   A19,B6                             ; MV sigp,cp                         |300|

          SET     .S1    A3,30,30,A5                        ; SET pnneed,0x1e,0x1e,t2$2          |252|
||        NEG     .L1    A4,A7                              ; NEG t2,t$2                         |249|
||        STW     .D2T1  A3,*+B15[3]                        ; STW pnneed,*+SP(12)                |259|
||        ADD     .D1X   A18,B27,A10                        ; ADD mb,off,dst                     |267|

          AND     .L1    A4,A7,A7                           ; AND t2,t$2,t$2                     |249|
||        NEG     .S1    A5,A4                              ; NEG t2$2,t$5                       |253|
||        SUB     .L2X   A3,0x1,B8                          ; ADD 0xffffffff,pnneed,t            |254|
||        ADD     .D1    A19,0x2,A18                        ; ADD 2,sigp,sigp2                   |269|
||        STW     .D2T1  A27,*+B15[1]                       ; STW scan,*+SP(4)                   |263|

          AND     .S1    A5,A4,A5                           ; AND t2$2,t$5,t$6                   |253|
||        LMBD    .L1    1,A7,A4                            ; LMBD 0x1,t$2,t$5                   |249|
||        AND     .L2X   B8,A3,B10                          ; AND pnneed,t,qneed                 |255|
||        MVK     .D2    4,B8                               ; MVK 0x4,t                          |341|
||         B       .S2    R_05f8                             ; [!cbf] B $C$L11                    |277| (only 8x8 blocks get here; 4x4 go to R_C4)
||        ADD     .D1    A15,0x1,A22                        ; ADD 0x1,lastp,lastp1               |299|

          ADDAW   .D1    A4,A4,A8                           ; ADDAW t$5,t$5,t$8                  |249|
||        LMBD    .L1    1,A5,A4                            ; LMBD 0x1,t$6,t$5                   |253|
||        MVK     .S1    0x0000,A5                          ; ZERO zh                            |265|
||        ADD     .L2X   B7,A11,B11                         ; ADD ctx,abso,absp                  |272|

          ADDAW   .D1    A4,A4,A7                           ; ADDAW t$5,t$5,t$2                  |253|
||        CMPLTU  .L1    0x4,A16,A0                         ; CMPLTU 0x4,nz,t$9                  |278|
||        MVK     .S1    0x0000,A4                          ; ZERO zl                            |264|
||        ADD     .L2X   1,A19,B7                           ; ADD 0x1,sigp,sigp1                 |269|

          SUBAW   .D1    A26,A7,A3                          ; SUBAW tabe$4,t$2,qd                |253|
|| [!A1]  ADD     .L1X   1,B8,A6                            ; [!A1] ADD 0x1,t,t$13               |344|
|| [!A1]  MV      .S1    A10,A7                             ; [!A1] MV dst,dst'                  ||

   [!A1]  CMPLT   .L1    15,A6,A0                           ; [!A1] CMPLT 0xf,t$13,more''        |345|
||        STW     .D2T1  A3,*+B15[2]                        ; STW qd,*+SP(8)                     |253|
|| [!A1]  MV      .S1X   B8,A3                              ; [!A1] MV t,t$3                     ||
||        SUBAW   .D1    A26,A8,A13                         ; SUBAW tabe$4,t$8,pd                |249|

          STNDW   .D1T1  A5:A4,*+A10[0]                     ; STNDW zh:zl,*dst                   |276|

; ---- 4x4 significance map (hand-scheduled: 9 cycles per decision) ----
; One decision per iteration: significant_coeff_flag[i], or last_significant_coeff_flag[i] after a significant
; one. The words (cab_row in B, cab_tr in A) of the two candidates for the next decision are kept: sig[i + 1] in
; B23/A20, last[i] in B24/A21. After a decision that advances i they are reloaded (predicated loads) from
; sig[i + 2] and last[i + 1]; after a significant coefficient they stay. The decision's outcome is one code
; y = mps ^ valMPS ^ 3 * lt4 (lt4: this decision is a last flag):
;   0 significant (decode last[i] next), 1 not significant, 2 not last, 3 last (the map ends at i).
; i advances when y != 0; the map stops when y > 2 * (i < n1 - 1), i.e. at y = 3, or once i reaches n1.
; Kernel = the tail (t7..t15) of decision m and the head (t0..t6) of decision m + 1; the head only writes
; temporaries, so falling out after decision m leaves the engine as decision m left it.
; Registers: B5 rng, B21 low, B4 bits, A9 bp, B6 q / sc, B8 rl, B9 rm, B16 shl, B31 rs, A17 ts, B0 mps, B1 rf,
;   A1 y, A2 stop, A0 endl (y == 3), A28 i, A30 nsig, A3 cp (the context's state byte), A6 vx code, A7 c,
;   B2 shm, B22 rm << shm (both on the B side with rm, so no cross-path stall, SPRU732J 3.7.4), A23 l1, B7 s2,
;   A27 fw, A25 n1 - 1, A26 256, B20 256, B25 / B18 copies of rowt / trt.
R_C4:
; ---- coded 4x4 block, from cbfr's coded_block_flag = 1 straight into the significance map ----
; What coded1 + coded (R_02e0, R_03a0) did for a 4x4 block (cbfr only runs over blocks with a cbf context, so
; this block is never 8x8), with the first decision's context loads started as soon as sigp is known.
; In: A13 d, A1 word, B22 kk, B26 need (the blocks after this one), B28 / B29 g0 / g1, B30 tabe, B27 mb, A11 ctx.
; Out: g0 / g1 with this block's flag, A13 pd, B10 qneed, SP[1] scan, SP[2] qd, SP[3] pnneed, A10 dst (cleared),
;   A15 lastp, A18 sigp2, A19 sigp, A22 lastp1, B11 absp, B13 gt1max, B19 n1, A14 gt1 = 0, and the kernel's
;   registers for decision 0 (its head t0..t6 is the last 7 cycles here).
          LDHU    .D1T1  *+A13[1],A6          ; sigo
||        MV      .S2X   A13,B9               ; d
||        SUB     .L2    B26,1,B10
||        MVK     .D2    1,B6
||        MVK     .S1    0,A14                ; gt1
||        MVK     .L1    0,A28                ; i

          LDHU    .D1T2  *+A13[2],B16         ; lasto
||        LDHU    .D2T1  *+B9[4],A8           ; off
||        SHL     .S2    B6,B22,B6            ; this block's grid bit
||        AND     .L2    B26,B10,B10          ; pnneed
||        MV      .L1X   B26,A7
||        MVK     .S1    0,A30                ; nsig

          LDW     .D2T1  *+B9[4],A27          ; scan
||        LDHU    .D1T2  *+A13[3],B11         ; abso
|| [ A1]  OR      .L2    B29,B6,B29
|| [!A1]  OR      .S2    B28,B6,B28
||        SET     .S1    A7,30,30,A7          ; pd = DESC(need | 1 << 30)

          LDBU    .D1T2  *+A13[13],B19        ; n1
||        LDBU    .D2T1  *+B9[15],A16         ; nz
||        NEG     .L1    A7,A3
||        SUB     .L2    B10,1,B8
||        SET     .S2    B10,30,30,B6         ; qd = DESC(pnneed | 1 << 30)
||        MVK     .S1    0,A4                 ; zl

          LDBU    .D1T2  *+A13[14],B13        ; gt1max
||        AND     .L1    A7,A3,A7
||        NEG     .S2    B6,B2
||        MVK     .S1    0,A5                 ; zh

          ADD     .D1    A11,A6,A19           ; sigp
||        LMBD    .L1    1,A7,A7
||        MVK     .S1    256,A26
||        STW     .D2T2  B10,*+B15[3]         ; pnneed
||        AND     .L2    B6,B2,B2
||        MV      .S2X   A29,B25

          LDBU    .D1T1  *A19,A3              ; state of sig[0]
||        ADD     .L1X   A11,B16,A15          ; lastp
||        ADD     .L2X   1,A19,B7             ; sigp1
||        AND     .D2    B10,B8,B10           ; qneed
||        MPY     .M1    5,A7,A7

          LDBU    .D1T1  *A15,A23             ; state of last[0]
||        LDBU    .D2T2  *B7,B7               ; state of sig[1]
||        ADD     .S1X   A8,B27,A10           ; dst
||        LMBD    .L2    1,B2,B2

          STNDW   .D1T1  A5:A4,*A10
||        SHL     .S1    A7,2,A7
||        CMPLTU  .L1    4,A16,A0             ; more than 4 coefficients
||        ADD     .L2X   B11,A11,B11          ; absp
||        MPY     .M2    5,B2,B2

   [A0]   STNDW   .D1T1  A5:A4,*+A10[1]
||        SUB     .L2X   B30,A7,B8            ; pd
||        ADD     .L1X   -1,B19,A25           ; n1 - 1
||        ADD     .S1    2,A19,A18            ; sigp2

   [A0]   STNDW   .D1T1  A5:A4,*+A10[2]
||        MV      .L1X   B8,A13               ; pd
||        MV      .S2X   A24,B18
||        ADD     .S1    1,A15,A22            ; lastp1

          LDW     .D1T2  *+A29[A3],B31        ; rs
||        SHL     .S2    B2,2,B2

          LDHU    .D1T1  *+A24[A3],A17        ; ts
||        LDW     .D2T2  *+B25[B7],B23        ; rn
||        SUB     .L2    B30,B2,B2            ; qd

          LDW     .D1T2  *+A29[A23],B24       ; lr
||        LDHU    .D2T1  *+B18[B7],A20        ; tn

          LDHU    .D1T1  *+A24[A23],A21       ; lt
||        STW     .D2T2  B2,*+B15[2]          ; qd
||        SHRU    .S2    B5,3,B6              ; t0
||        CMPLT   .L1    A28,A25,A7

          AND     .L2    B6,B17,B6            ; t1
||        LDBU    .D1T2  *+A18[A28],B7        ; s2
||        STW     .D2T1  A27,*+B15[1]         ; scan
||        ADD     .S1    A7,A7,A7
||        ADD     .L1    A19,A28,A3           ; cp = sig[0]

          SHRU    .S2    B31,B6,B8            ; t2
||        LDBU    .D1T1  *+A22[A28],A23       ; l1

          EXTU    .S2    B8,24,24,B8          ; t3: rLPS
||        AND     .S1    1,A17,A6             ; valMPS
|| [A0]   STNDW   .D1T1  A5:A4,*+A10[3]

          SUB     .D2    B5,B8,B9             ; t4: rm
||        LMBD    .L2    1,B8,B16

          SUB     .D2    B16,23,B16           ; t5: shl
||        SHL     .S2    B9,B4,B6             ; sc
||        CMPGTU  .L2    B20,B9,B2            ; shm (B20 = 256; on the B side: no cross-path read of B9 just written)
||        LDNW    .D1T1  *A9,A27              ; fw

          CMPLTU  .L2    B21,B6,B0            ; t6: mps
||        SHL     .S2    B9,B2,B22            ; rm << shm

R_SK:
   [!B0]  SHL     .S2    B8,B16,B5            ; k0 = t7: rng
|| [ B0]  MV      .D2    B22,B5
|| [!B0]  SUB     .L2    B21,B6,B21           ; low
|| [ B0]  XOR     .L1    1,A6,A1              ; y = vx ^ mps, by predicate: B0 was written last cycle, and a
|| [!B0]  MV      .D1    A6,A1                ;   predicate read is not a cross-path read (SPRU732J 3.7.4)
|| [!B0]  SHRU    .S1    A17,8,A17            ; new state

   [!B0]  SUB     .D2    B4,B16,B4            ; k1 = t8: bits
|| [ B0]  SUB     .L2    B4,B2,B4
|| [ A1]  MV      .S2    B23,B31              ; next rs = sig[i + 1]
||        STB     .D1T1  A17,*A3
||        CMPGTU  .L1    A1,A7,A2             ; stop
|| [ A1]  ADD     .S1    1,A28,A28            ; i advances

          CMPGT   .L2    8,B4,B1              ; k2 = t9: rf
||        SHRU    .S2    B5,3,B6              ;   (m + 1) t0
|| [ A1]  LDHU    .D2T1  *+B18[B7],A20        ; tn = sig[i + 2]
|| [!A1]  MV      .L1    A21,A17              ; next ts = last[i]
|| [ A1]  MV      .S1    A20,A17              ; next ts = sig[i + 1]
|| [ A1]  LDW     .D1T2  *+A29[A23],B24       ; lr = last[i + 1]

          AND     .L2    B6,B17,B6            ; k3:  (m + 1) t1
|| [ B1]  ADDK    .S2    16,B4
|| [!A1]  MV      .D2    B24,B31              ; next rs = last[i]
||        SWAP4   .L1    A27,A27
|| [!A2]  B       .S1    R_SK
||        LDBU    .D1T2  *+A18[A28],B7        ;   (m + 1) s2

          SHRU    .S2    B31,B6,B8            ; k4:  (m + 1) t2
|| [ A1]  LDW     .D2T2  *+B25[B7],B23        ; rn = sig[i + 2]
||        CMPLT   .L1    A28,A25,A7           ;   (m + 1) c
||        AND     .S1    1,A17,A6             ;   (m + 1) valMPS
||        LDBU    .D1T1  *+A22[A28],A23       ;   (m + 1) l1

          EXTU    .S2    B8,24,24,B8          ; k5:  (m + 1) t3
|| [ B1]  PACK2   .L2X   B21,A27,B21          ; (at k5, 2 cycles after SWAP4: no cross-path stall)
||        CMPEQ   .L1    3,A1,A0              ; endl
|| [ B1]  ADD     .S1    2,A9,A9
|| [ A1]  LDHU    .D1T1  *+A24[A23],A21       ; lt = last[i + 1]

          SUB     .D2    B5,B8,B9             ; k6:  (m + 1) t4
||        LMBD    .L2    1,B8,B16
|| [!A1]  XOR     .L1    3,A6,A6              ;   (m + 1) is a last flag
|| [!A1]  ADD     .S1    1,A30,A30
|| [!A1]  STB     .D1T1  A28,*+A31[A30]       ; pos[nsig] = i

          SUB     .D2    B16,23,B16           ; k7:  (m + 1) t5
||        SHL     .S2    B9,B4,B6
||        CMPGTU  .L2    B20,B9,B2            ;   (m + 1) shm
|| [!A1]  ADD     .S1    A15,A28,A3           ;   (m + 1) cp = last[i]
||        LDNW    .D1T1  *A9,A27

          CMPLTU  .L2    B21,B6,B0            ; k8:  (m + 1) t6
||        SHL     .S2    B9,B2,B22            ;   (m + 1) rm << shm
||        ADD     .L1    A7,A7,A7
|| [ A1]  ADD     .D1    A19,A28,A3           ;   (m + 1) cp = sig[i]

   [ A0]  B       .S1    R_0870               ; the map ends at i: levels
|| [ A0]  LDBU    .D1T1  *+A13[10],A2         ; pword
|| [ A0]  MV      .L1X   B28,A3

   [!A0]  B       .S2    R_0854               ; coefficient n1 is significant
|| [ A0]  LDBU    .D1T2  *+A13[11],B6         ; psa
|| [ A0]  LDBU    .D2T1  *+B11[1],A5          ; s'

   [ A0]  LDBU    .D1T1  *+A13[12],A4         ; psb

   [ A0]  LDHU    .D1T1  *+A13[0],A6          ; pcbf

   [!A0]  STB     .D1T2  B19,*+A31[A30]       ; pos[nsig] = n1

   [ A2]  MV      .L1X   B29,A3

          ADD     .S1    1,A30,A30            ; (only reached on the way to R_0854)

R_05f8:
; ---- 8x8 significance map (24-cycle clear+prologue + 12-cycle unified sig8/last8 kernel R_SK8) ----
; sig_inc_8x8[0..2] = {0, 1, 2}, last_inc_8x8[0..1] = {0, 1}: no table loads needed for i = 0, 1, 2.
                LDBU   .D1T1 *+A19[0], A6                   ; p1: s0 = sigp[0] (lands p6)              [T1]
||              LDW    .D2T2 *+B3[2], B22                   ; p1: sinc = aux[2] (lands p6)             [T2]
||              MV     .L2X  A29, B25                       ; p1: rowt copy                            [2X]
||              MVK    .S2   0, B1                          ; p1: fwd = 0 (since eq_cp = 0)
||              MVK    .S1   62, A25                        ; p1: n1 - 1 = 62
||              MVK    .L1   0, A0                          ; p1: eq_cp = 0 (sigp+1 != sigp)

                LDBU   .D1T2 *+A19[1], B7                   ; p2: s1 = sigp[1] (lands p7)              [T2]
||              LDW    .D2T1 *+B3[3], A22                   ; p2: linc = aux[3] (lands p7)             [T1]
||              MV     .L1   A19, A3                        ; p2: cp = sigp
||              MV     .S2X  A24, B18                       ; p2: trt copy                             [2X]
||              MVK    .S1   2, A7                          ; p2: 2 * (0 < 62)

                LDBU   .D1T1 *+A15[0], A23                  ; p3: l0 = lastp[0] (lands p8)             [T1]
||              SHRU   .S2   B5, 3, B6                      ; p3: q0 = rng >> 3
||              MV     .L2X  A19, B2                        ; p3: cp copy for k1 STB                   [2X]
||              ADD    .L1   2, A19, A26                    ; p3: cp_sig_p2 = sigp + 2

                STNDW  .D1T1 A5:A4, *+A10[1]                ; p4: clear[1]
||              AND    .S2   B6, B17, B6                    ; p4: q = q0 & 24

                STNDW  .D1T1 A5:A4, *+A10[2]                ; p5: clear[2]

                STNDW  .D1T1 A5:A4, *+A10[3]                ; p6: clear[3]
||              ADD    .L1X  1, B22, A20                    ; p6: A20 = sinc + 1 (B22 landed p6)

                LDW    .D1T2 *+A29[A6], B31                 ; p7: rs0 = row[s0] (lands p12)            [T2]
||              LDHU   .D2T1 *+B18[B7], A18                 ; p7: tn_sig = tr[s1] (lands p12)          [T1]

                LDHU   .D1T1 *+A24[A6], A17                 ; p8: ts0 = tr[s0] (lands p13)             [T1]
||              LDW    .D2T2 *+B25[B7], B23                 ; p8: rn_sig = row[s1] (lands p13)         [T2]

                LDW    .D1T2 *+A29[A23], B24                ; p9: lr_last = row[l0] (lands p14)        [T2]

                LDHU   .D1T1 *+A24[A23], A21                ; p10: lt_last = tr[l0] (lands p15)        [T1]

                LDNW   .D1T1 *A9, A27                       ; p11: fw (alone! lands p16)

                STNDW  .D1T1 A5:A4, *+A10[4]                ; p12: clear[4]
||              SHRU   .S2   B31, B6, B8                    ; p12: row0 >> q (B31 landed p12!)

                STNDW  .D1T1 A5:A4, *+A10[5]                ; p13: clear[5]
||              EXTU   .S2   B8, 24, 24, B8                 ; p13: rl0
||              AND    .L1   1, A17, A6                     ; p13: valMPS0 (A17 landed p13!)
||              EXTU   .S1   A17, 24, 24, A16               ; p13: sm0

                STNDW  .D1T1 A5:A4, *+A10[6]                ; p14: clear[6]
||              SUB    .S2   B5, B8, B9                     ; p14: rm0 = rng - rl0
||              LMBD   .L2   1, B8, B16                     ; p14: lmbd0
||              SHRU   .S1   A17, 8, A17                    ; p14: sl0 (k0 keeps it as new_st unless MPS)

                STNDW  .D1T1 A5:A4, *+A10[7]                ; p15: clear[7]
||              SHL    .S2   B9, B4, B6                     ; p15: sc0 = rm0 << bits
||              CMPLTU .L2   B9, B20, B7                    ; p15: shm0 = rm0 < 256
||              SUB    .D2   B16, 23, B16                   ; p15: shl0

                STNDW  .D1T1 A5:A4, *+A10[8]                ; p16: clear[8]
||              CMPLTU .L2   B21, B6, B0                    ; p16: mps0 = low < sc0
||              SHL    .S2   B9, B7, B9                     ; p16: rng_m0 = rm0 << shm0

                STNDW  .D1T1 A5:A4, *+A10[9]                ; p17: clear[9]
                STNDW  .D1T1 A5:A4, *+A10[10]               ; p18: clear[10]
||              MVC    .S2   CSR, B19                       ; p18: save CSR (B19=n1=63 restored on exit)
                STNDW  .D1T1 A5:A4, *+A10[11]               ; p19: clear[11]
||              AND    .L2   -2, B19, B22                   ; p19: clear GIE for R_SK8 (B22 dead until k2)
                STNDW  .D1T1 A5:A4, *+A10[12]               ; p20: clear[12]
||              MVC    .S2   B22, CSR                       ; p20: disable interrupts for R_SK8 (max 756 cyc)
                STNDW  .D1T1 A5:A4, *+A10[13]               ; p21: clear[13]
                STNDW  .D1T1 A5:A4, *+A10[14]               ; p22: clear[14]

                STNDW  .D1T1 A5:A4, *+A10[15]               ; p23: clear[15] (last read of A5:A4 = 0:0!)
||              ADD    .L1   1, A15, A23                    ; p23: cp_last_p1 = lastp + 1

                ADD    .L1   1, A19, A4                     ; p24: cp_sig_next = sigp + 1
||              MV     .S1   A15, A5                        ; p24: cp_last_cur = lastp

R_SK8:
; ---- 12-cycle unified 8x8 significance + last kernel (full forwarding for sig[i+1], sig[i+2], last[i+1]) ----
          [!B0] SHL    .S2   B8, B16, B5                    ; k0: m's rng = rl << shl
||        [ B0] MV     .D2   B9, B5                         ; k0: m's rng = rng_m
||        [ A0] XOR    .L2X  B0, A6, B1                     ; k0: fwd = eq_cp && (y != 0)              [2X]
||        [ B0] XOR    .L1   1, A6, A1                      ; k0: y = vx_code ^ mps, by predicate (no
||        [!B0] MV     .S1   A6, A1                         ;   cross-path read of B0 written at k11)
||        [ B0] MV     .D1   A16, A17                       ; k0: new_st = sm (else sl, set at k11)

          [!B0] SUB    .L2   B21, B6, B21                   ; k1: m's low -= sc
||        [ B0] SUB    .S2   B4, B7, B4                     ; k1: m's bits -= shm
||              STB    .D2T1 A17, *B2                       ; k1: store m's updated state (*cp)        [T1]
||        [ B1] LDW    .D1T2 *+A29[A17], B31                ; k1: fwd next rs (lands k6!)              [T2]
||        [ A1] ADD    .S1   1, A28, A28                    ; k1: i++ iff y != 0
||        [ A1] MVK    .L1   0, A0                          ; k1: ref_sig = eq_cp && (y == 0)

          [!B0] SUB    .D2   B4, B16, B4                    ; k2: m's bits -= shl
||              SHRU   .S2   B5, 3, B6                      ; k2: (m+1) q0 = rng >> 3
||              MV     .L2X  A23, B22                       ; k2: cp_last_p1 -> B22                    [2X]
||              LDBU   .D1T2 *A26, B7                       ; k2: st_sig_p2 (after k1 STB! lands k7)   [T2]
||              ADD    .L1   1, A28, A8                     ; k2: new_i + 1
||              MV     .S1   A17, A6                        ; k2: save new_st in A6

                CMPGT  .L2   8, B4, B0                      ; k3: m's rf = bits < 8
||              AND    .S2   B6, B17, B6                    ; k3: (m+1) q = q0 & 24
||        [!B1] MV     .D2   B23, B31                       ; k3: next rs = sig[i+1] (if !fwd)
||        [ B1] LDHU   .D1T1 *+A24[A6], A17                 ; k3: fwd next ts (lands k8!)              [T1]
||        [!B1] MV     .S1   A18, A17                       ; k3: next ts = sig[i+1] (if !fwd)
||              SWAP4  .L1   A27, A27                       ; k3: swap m's fw

          [ B0] ADDK   .S2   16, B4                         ; k4: m's bits += 16
||              LDBU   .D2T2 *B22, B22                      ; k4: st_last_p1 (lands k9!)               [T2]
||        [ A1] LDBU   .D1T1 *+A20[A8], A26                 ; k4: sinc[new_i + 2] (lands k9!)          [T1]
||        [ B0] ADD    .S1   2, A9, A9                      ; k4: m's bp += 2
||              CMPGTU .L1   A1, A7, A2                     ; k4: stop = y > 2*(i < 62)

          [!A1] MV     .D2   B24, B31                       ; k5: next rs = last[i] (if y == 0)
||        [!A1] MV     .S1   A21, A17                       ; k5: next ts = last[i] (if y == 0)
||        [ A1] MV     .L1   A4, A3                         ; k5: next cp = cp_sig_next (if y != 0)
||        [ A1] LDBU   .D1T1 *+A22[A8], A23                 ; k5: linc[new_i + 1] (lands k10!)         [T1]
||              MVK    .S2   0, B1                          ; k5: clear fwd for next k0!
||        [ B0] PACK2  .L2X  B21, A27, B21                  ; k5: m's low refill (2 cycles after SWAP4) [2X]

          [!A2] B      .S1   R_SK8                          ; k6: loop! takes effect after k11
||              LDNW   .D1T1 *A9, A27                       ; k6: (m+1) fw (alone! lands k11)
||              SHRU   .S2   B31, B6, B8                    ; k6: (m+1) row >> q
||              CMPLT  .L1   A28, A25, A7                   ; k6: (m+1) i < 62

                EXTU   .S2   B8, 24, 24, B8                 ; k7: (m+1) rl
||        [ A1] LDW    .D2T2 *+B25[B7], B23                 ; k7: sig[new_i+1] row (lands k0)          [T2]
||        [ A0] LDHU   .D1T1 *+A24[A6], A18                 ; k7: ref_sig tr (lands k0)                [T1]
||        [!A1] MV     .S1   A5, A3                         ; k7: next cp = cp_last_cur (if y == 0)
||        [ A1] MV     .L1   A26, A4                        ; k7: cp_sig_next = old cp_sig_p2!

                SUB    .S2   B5, B8, B9                     ; k8: (m+1) rm = rng - rl
||              LMBD   .L2   1, B8, B16                     ; k8: (m+1) lmbd
||        [ A1] LDHU   .D2T1 *+B18[B7], A18                 ; k8: sig[new_i+1] tr (lands k1)           [T1]
||        [ A0] LDW    .D1T2 *+A29[A6], B23                 ; k8: ref_sig row (lands k1)               [T2]
||        [ A1] MV     .S1   A23, A5                        ; k8: cp_last_cur = old cp_last_p1!
||              ADD    .L1   A7, A7, A7                     ; k8: (m+1) 2*(i < 62)

                SHL    .S2   B9, B4, B6                     ; k9: (m+1) sc = rm << bits
||              CMPLTU .L2   B9, B20, B7                    ; k9: (m+1) shm = rm < 256
||              SUB    .D2   B16, 23, B16                   ; k9: (m+1) shl = lmbd - 23
||        [ A1] ADD    .L1   A19, A26, A26                  ; k9: cp_sig_p2 = sigp + sinc[new_i + 2]
||              AND    .S1   1, A17, A6                     ; k9: (m+1) valMPS (A17 landed k8!)
||        [!A1] STB    .D1T1 A28, *+A31[A30]                ; k9: pos[nsig] = i (if y == 0)

                MV     .L2X  A3, B2                         ; k10: cp copy for k1 STB                  [2X]
||        [ A1] LDW    .D2T2 *+B25[B22], B24                ; k10: last[new_i] row (lands k3)          [T2]
||              CMPEQ  .L1   A4, A3, A0                     ; k10: eq_cp = (cp_sig_next == cp)
||              EXTU   .S1   A17, 24, 24, A16               ; k10: (m+1) sm
||        [ A1] ADD    .D1   A15, A23, A23                  ; k10: cp_last_p1 = lastp + linc[new_i + 1]

                CMPLTU .L2   B21, B6, B0                    ; k11: (m+1) mps = low < sc
||              SHL    .S2   B9, B7, B9                     ; k11: (m+1) rng_m = rm << shm
||        [ A1] LDHU   .D2T1 *+B18[B22], A21                ; k11: last[new_i] tr (lands k4)           [T1]
||              SHRU   .S1   A17, 8, A17                    ; k11: (m+1) sl = new_st unless MPS
||        [!A1] XOR    .L1   3, A6, A6                      ; k11: (m+1) vx_code = valMPS ^ 3 (last!)
||        [!A1] ADD    .D1   1, A30, A30                    ; k11: nsig++ (if y == 0, after k9 STB!)

; ---- R_SK8 exit (falls through with A1 == y: y == 3 -> levels R_0870, else pos[nsig++] = n1 -> R_0854) ----
                CMPEQ  .L1   3, A1, A0                      ; endl = (y == 3)
||              MV     .S1X  B28, A3                        ; g0 (for R_0870)
||              MVC    .S2   B19, CSR                       ; restore CSR (interrupts back on!)

          [ A0] B      .S1   R_0870                         ; last == 1 -> levels
||        [ A0] LDBU   .D1T1 *+A13[10], A2                  ; pword

          [!A0] B      .S2   R_0854                         ; coeff n1 is significant
||        [ A0] LDBU   .D1T2 *+A13[11], B6                  ; psa
||        [ A0] LDBU   .D2T1 *+B11[1], A5                   ; s'

          [ A0] LDBU   .D1T1 *+A13[12], A4                  ; psb
||        [!A0] MVK    .S2   63, B19                        ; restore n1 = 63 for 8x8 block
          [ A0] LDHU   .D1T1 *+A13[0], A6                   ; pcbf
          [!A0] STB    .D1T2 B19, *+A31[A30]                ; pos[nsig] = n1
          [ A2] MV     .L1X  B29, A3
                ADD    .S1   1, A30, A30                    ; nsig++ (only reached on way to R_0854)

R_0854:
          LDBU    .D1T1  *+A13[10],A0                       ; LDBU *+pd(10),pword                |405|

          LDBU    .D2T1  *+B11[1],A5                        ; LDBU *+absp(1),s'                  |410|
||        LDBU    .D1T2  *+A13[11],B6                       ; LDBU *+pd(11),psa                  |406|

          LDBU    .D1T1  *+A13[12],A4                       ; LDBU *+pd(12),psb                  |407|

          LDHU    .D1T1  *+A13[0],A6                        ; LDHU *pd,pcbf                      |404|

          MV      .L1X   B28,A3                             ; MV g0,g''                          |408|

   [A0]   MV      .L1X   B29,A3                             ; [ pword] MV g1,g''                 |408|

R_0870:
          LDHU    .D1T1  *+A24[A5],A25                      ; LDHU *+trt[s'],tt                  |412|
||        SUB     .L1    A30,0x1,A21                        ; ADD 0xffffffff,nsig,k              |414|

          SHRU    .S2X   A3,B6,B6                           ; SHRU g'',psa,ta$5                  |408|
||        SHRU    .S1    A3,A4,A28                          ; SHRU g'',psb,tb$5                  |408|
||        LDW     .D1T2  *+A29[A5],B31                      ; LDW *+rowt[s'],r                   |411|

          AND     .L1    1,A28,A3                           ; AND 0x1,tb$5,tb$2                  |408|
||        ADD     .S1    A11,A6,A27                         ; ADD ctx,pcbf,pcp'                  |408|
||        LDBU    .D1T1  *+A31[A21],A20                     ; LDBU *+pos[k],pp'                  |417|

          AND     .L1X   1,B6,A4                            ; AND 0x1,ta$5,ta$4                  |408|
||        MVK     .L2    1,B6                               ; MVK 0x1,idx$1                      |413|
||        LDW     .D2T1  *+B15[1],A28                       ; scan (kept in A28 through the level loop and the gt path)

          ADDAH   .D1    A4,A3,A4                           ; ADDAH ta$4,tb$2,inc''              |408|

          ADD     .L1    A27,A4,A23                         ; ADD pcp',inc'',pcp                 |408|
||        MV      .S1X   B6,A27                             ; MV idx$1,idx                       |409|

          LDBU    .D1T1  *+A23[0],A26                       ; LDBU *pcp,pst                      |409|

R_08a8:
; ---- level loop (hand-scheduled: 14 cycles per coefficient, branch at cycle 8) ----
; In: B5 rng, B21 low, B4 bits, A9 bp, B31/A25 r/tt (cab_row / cab_tr words of this coefficient's first-bin
;     context), A27 idx (its ctxIdxInc), A21 k, A20 pos[k] (may land as late as cycle 3), A28 scan (loaded in
;     levels; nothing on the gt path writes A28), B11 absp, A29 rowt, A24 trt, A31 pos, A10 dst, B17 c24,
;     B20 c256.
; Each iteration: the first bin of coeff_abs_level_minus1 and, whatever the bin, a level 1's sign bypass with
; bits -= !bin: when the bin is 1, bits is unchanged and low < rng << bits subtracts nothing, so the engine is
; left as after the decision. The coefficient is stored as +1, then -1 if the sign bit is 1; when the bin is 1
; that store is overwritten by the gt path.
; The next first-bin context is ia = idx + u, u = (idx - 1) <u 3 (1, 2, 3 advance; 0 and 4 stay, and then
; its new state is forwarded); its words are read from t = u ? state of context ia : new state s.
; The loop goes on while bin == 0 and k >= 0: cnd = (mps == vbk), vbk = vx | (k < 0) << 1, vx = !valMPS.
; Out (falls into the gt1p / lvdone packet): A0 bin, A7/A5 rb/tb_ (context 0's words, for idx != 0), B31/A25
;     the words of t (= the forwarded context 0 when idx == 0), A22 pp, A21 k - 1, A27 idx (advanced only when
;     bin == 0), engine state.
; Predicates: B0 mps, B1 u then nb, B2 rf, A0 bin, A1 = 0 when cnd (vbk ^ mps, made with a [B0] XOR: a predicate
; read is not a cross-path read, so B0 written the cycle before costs no stall, SPRU732J 3.7.4). One A-side memory
; access per cycle (T1 path).
          SHRU    .S2    B5,3,B6              ; q = rng >> 3
||        LDNW    .D1T2  *A9,B25              ; fw (a non-aligned load: alone in its packet)
||        EXTU    .S1    A25,24,24,A4         ; sm = MPS successor state
||        SUB     .L1    A21,1,A21            ; k - 1
||        SUB     .L2X   A27,1,B9             ; idx - 1

          AND     .S2    B6,B17,B6            ; q = (rng >> 6 & 3) * 8
||        SHRU    .S1    A25,8,A16            ; sl = LPS successor state
||        LDBU    .D2T1  *B11,A7              ; sb_ = context 0's state
||        CMPGTU  .L2    3,B9,B1              ; u
||        CMPGT   .L1    0,A21,A1             ; no next coefficient

          SHRU    .S2    B31,B6,B8            ; row >> q
||        ADD     .L2X   B1,A27,B9            ; ia
||        AND     .L1    1,A25,A30            ; valMPS
||        SHL     .S1    A1,1,A1

          EXTU    .S2    B8,24,24,B8          ; rl = rLPS
||        LDBU    .D2T1  *+B11[B9],A8         ; sa_ = state of context ia
||        XOR     .L1    1,A30,A30            ; vx
||        MVK     .S1    1,A19

          SUB     .S2    B5,B8,B23            ; rm = rng - rl
||        LMBD    .L2    1,B8,B24
||        OR      .L1    A30,A1,A1            ; vbk
||        MV      .D2X   A27,B16              ; idx (A27 is old: no cross-path stall)
||        MVK     .S1    -1,A18

          SHL     .S2    B23,B4,B18           ; sc = rm << bits
||        CMPLTU  .L2    B23,B20,B19          ; shm = rm < 256
||        SUB     .D2    B24,23,B24           ; shl
||        LDBU    .D1T1  *+A28[A20],A22       ; pp = scan[pos[k]]

          CMPLTU  .L2    B21,B18,B0           ; mps = low < sc
||        SHL     .S2    B23,B19,B23          ; rng after an MPS
||        LDHU    .D1T1  *+A24[A7],A5         ; tb_
||        MV      .D2X   A30,B7               ; vx (2 cycles after the XOR: no cross-path stall)

   [ B0]  XOR     .L1    1,A1,A1              ; A1 = vbk ^ mps: 0 = cnd (bin == 0 and k >= 0)
||        SHL     .S2    B8,B24,B8            ; rng after an LPS
||        CMPEQ   .L2    B0,B7,B7             ; x = !bin
|| [ B0]  SUB     .D2    B4,B19,B4
|| [!B0]  MV      .S1    A16,A4               ; s = new state
||        LDW     .D1T1  *+A29[A7],A7         ; rb

   [!A1]  B       .S1    R_08a8
||        XOR     .L1X   A30,B0,A0            ; bin
|| [!B0]  SUB     .L2    B4,B24,B4
||        STB     .D2T1  A4,*+B11[B16]        ; context idx's new state
|| [ B0]  MV      .S2    B23,B5
|| [!B1]  MV      .D1    A4,A8                ; t (A8 = state of ia when u)

   [!B0]  SUB     .L2    B21,B18,B21          ; low -= sc after an LPS
|| [!B0]  MV      .S2    B8,B5
||        SUB     .D2    B4,B7,B4             ; the bypass bit (none when bin == 1)
||        LDHU    .D1T1  *+A24[A8],A25        ; tt = cab_tr[t]

          SHL     .S2    B5,B4,B6             ; bs = rng << bits
||        CMPGT   .L2    8,B4,B2              ; rf
||        LDW     .D1T2  *+A29[A8],B31        ; r = cab_row[t]
|| [!A0]  MV      .S1X   B9,A27               ; idx = ia

          CMPLTU  .L2    B21,B6,B1            ; nb (sign = !nb)
|| [ B2]  ADDK    .S2    16,B4
|| [ B2]  ADD     .L1    2,A9,A9
||        LDBU    .D1T1  *+A31[A21],A20       ; pos[k - 1] for the next iteration

          SWAP4   .L2    B25,B25
|| [!B1]  SUB     .D2    B21,B6,B21
||        STH     .D1T1  A19,*+A10[A22]       ; +1

   [ B2]  PACK2   .L2    B21,B25,B21
|| [!B1]  STH     .D1T1  A18,*+A10[A22]       ; -1

R_LVX:
; ---- gt1 prefix loop (hand-scheduled: 19-cycle prologue, 8 cycles/bin R_GT, inline 7-cycle sign) ----
; Keeps engine (B5 rng, B21 low, B4 bits, A9 bp) and tables (A29 rowt, A24 trt, B17 c24, B20 c256) in place.
; First 6 cycles (delay slots of [!A0] B R_0cec) avoid modifying anything live at R_0cec.
          [!A0] B      .S2   R_0cec                         ; c1: !bin -> lvdone (takes effect after c6)
||              MIN2   .L1X  A14, B13, A4                   ; c1: min(gt1, gt1max)                     [1X]
||              MV     .S1   A27, A2                        ; c1: old idx
||              MVK    .D2   2, B19                         ; c1: a = 2

                ADD    .L1X  A4, B11, A3                    ; c2: cg = absp + min(gt1, gt1max)         [1X]
||        [ A2] MV     .S1   A5, A25                        ; c2: tt = tb_ (ctx 0) if idx != 0
||        [ A2] MV     .L2X  A7, B31                        ; c2: r  = rb  (ctx 0) if idx != 0         [2X]
||              SHRU   .S2   B5, 3, B9                      ; c2: q0 = rng >> 3

          [ A0] LDBU   .D1T1 *+A3[5], A4                    ; c3: gs = cg[5] (lands c8; guard vs R_0cec MV->A4 WAW!)
||              MV     .L2X  A29, B18                       ; c3: rowt copy                            [2X]
||              AND    .S2   B9, B17, B9                    ; c3: q = q0 & 24

          [ A0] LDNW   .D1T2 *A9, B22                       ; c4: fw into B22 (lands c9; guard vs R_0cec branch)
||              MV     .L2X  A24, B16                       ; c4: trt copy                             [2X]

                NOP    2                                    ; c5..c6: R_0cec branch takes effect after c6

                MV     .L1   A3, A17                        ; c7: save cg in A17
||              MVK    .S1   255, A18                       ; c7: mask 255
||              MVK    .D1   0, A27                         ; c7: idx = 0

                LDHU   .D1T1 *+A24[A4], A16                 ; c8: tr0 = trt[gs] (lands c13)

                LDW    .D1T1 *+A29[A4], A1                  ; c9: row0 = rowt[gs] (lands c14)

                NOP    3                                    ; c10..c12

                AND    .L1   A16, A18, A4                   ; c13: gm0
||              SHRU   .S1   A16, 8, A5                     ; c13: gl0

                LDW    .D1T1 *+A29[A4], A6                  ; c14: grm0 (lands c19)                    [T1]
||              SHRU   .S2X  A16, 8, B7                     ; c14: gl0 -> B7 (A16 2 cycles old: no stall) [2X]
||              AND    .S1   1, A16, A19                    ; c14: valMPS0

                LDHU   .D1T2 *+A24[A4], B25                 ; c15: gtm0 (lands c20 = k0)               [T2]
||              LDHU   .D2T1 *+B16[B7], A20                 ; c15: gtl0 (lands c20 = k0)               [T1]
||              SHRU   .S2X  A1, B9, B23                    ; c15: row0 >> q                           [2X]
||              MV     .S1   A4, A3                         ; c15: prev_gm = gm0
||              MV     .L1   A5, A30                        ; c15: prev_gl = gl0

                LDW    .D2T1 *+B18[B7], A7                  ; c16: grl0 (lands c21 = k1)               [T1]
||              AND    .L2X  B23, A18, B23                  ; c16: rl0                                 [2X]

                SUB    .D2   B5, B23, B7                    ; c17: rm0 = rng - rl0
||              LMBD   .L2   1, B23, B24                    ; c17: lmbd0

                SHL    .S2   B7, B4, B6                     ; c18: sc0 = rm0 << bits
||              CMPLTU .L2   B7, B20, B8                    ; c18: shm0 = rm0 < 256
||              SUB    .D2   B24, 23, B24                   ; c18: shl0 = lmbd0 - 23

                CMPLTU .L2   B21, B6, B0                    ; c19: mps0 = low < sc0
||              SHL    .S2   B7, B8, B9                     ; c19: rng_m0 = rm0 << shm0
||              MVK    .S1   1, A2                          ; c19: a_old < 14 = 1

R_0aa4:
          [!B0] SHL    .S2   B23, B24, B5                   ; k0: rng = rl << shl
||        [ B0] MV     .D2   B9, B5                         ; k0: rng = rng_m
||              CMPEQ  .L2X  B0, A19, B1                    ; k0: bin = (mps == valMPS)                [2X]
||        [ B0] MV     .S1X  B25, A16                       ; k0: tr = gtm                             [1X]
||        [!B0] MV     .D1   A20, A16                       ; k0: tr = gtl
||        [!B0] MV     .L1   A30, A3                        ; k0: gs = prev_gl (A3 already = prev_gm)

                SHRU   .S2   B5, 3, B9                      ; k1: (m+1) q0 = rng >> 3
||        [ B0] SUB    .D2   B4, B8, B4                     ; k1: m's bits -= shm
||              AND    .L2X  B1, A2, B2                     ; k1: continue = bin && (a_old < 14)       [2X]
||              AND    .L1   A16, A18, A4                   ; k1: (m+1) gm
||              SHRU   .S1   A16, 8, A5                     ; k1: (m+1) gl
||        [ B0] MV     .D1   A6, A1                         ; k1: (m+1) row = grm

          [ B2] B      .S1   R_0aa4                         ; k2: loop! takes effect after k7
||              AND    .L2   B9, B17, B9                    ; k2: (m+1) q = q0 & 24
||        [!B0] SUB    .D2   B4, B24, B4                    ; k2: m's bits -= shl
||              SHRU   .S2X  A16, 8, B7                     ; k2: (m+1) gl -> B7 (A16 2 cycles old)    [2X]
||              LDW    .D1T1 *+A29[A4], A6                  ; k2: (m+1) grm (lands k7)                 [T1]
||        [!B0] MV     .L1   A7, A1                         ; k2: (m+1) row = grl

                SHRU   .S2X  A1, B9, B23                    ; k3: (m+1) row >> q                       [2X]
||        [!B0] SUB    .L2   B21, B6, B21                   ; k3: m's low -= sc
||              CMPGT  .L1X  8, B4, A0                      ; k3: m's rf = bits < 8                    [1X]
||        [ B2] MV     .S1   A4, A3                         ; k3: save (m+1) gm iff continuing!
||              LDHU   .D1T2 *+A24[A4], B25                 ; k3: (m+1) gtm (lands k0)                 [T2]
||              LDHU   .D2T1 *+B16[B7], A20                 ; k3: (m+1) gtl (lands k0)                 [T1]

                AND    .D2X  B23, A18, B23                  ; k4: (m+1) rl                             [2X]
||        [ A0] ADDK   .S2   16, B4                         ; k4: m's bits += 16
||              LDW    .D1T1 *+A29[A5], A7                  ; k4: (m+1) grl (lands k1)                 [T1]
||        [ A0] ADD    .L1   2, A9, A9                      ; k4: m's bp += 2
||              SWAP4  .L2   B22, B22                       ; k4: swap m's fw (on the B side with it)
||              AND    .S1   1, A16, A19                    ; k4: (m+1) valMPS

                SUB    .D2   B5, B23, B7                    ; k5: (m+1) rm = rng - rl
||              LMBD   .L2   1, B23, B24                    ; k5: (m+1) lmbd
||        [ A0] PACK2  .S2   B21, B22, B21                  ; k5: m's low refill (no cross path)
||              LDNW   .D1T2 *A9, B22                       ; k5: (m+1) fw (alone! lands k2), straight into B
||              CMPGT  .L1X  13, B19, A2                    ; k5: (m+1) a_old < 13                     [1X]
||              MV     .S1   A5, A30                        ; k5: save (m+1) gl

                SHL    .S2   B7, B4, B6                     ; k6: (m+1) sc = rm << bits
||              CMPLTU .L2   B7, B20, B8                    ; k6: (m+1) shm = rm < 256
||              SUB    .D2   B24, 23, B24                   ; k6: (m+1) shl = lmbd - 23

                CMPLTU .L2   B21, B6, B0                    ; k7: (m+1) mps = low < sc
||              SHL    .S2   B7, B8, B9                     ; k7: (m+1) rng_m = rm << shm
||        [ B1] ADD    .D2   1, B19, B19                    ; k7: m's a += bin

; ---- gtloop exit: store gs, gt1++, branch to R_0c9c_mid (97% common case) or fall into R_0bac escape ----
                CMPGT  .L2   15, B19, B0                    ; c1: a < 15?
||              STB    .D1T1 A3, *+A17[5]                   ; c1: store updated gs
||              ADD    .L1   1, A14, A14                    ; c1: gt1++
||              SUB    .D2   B4, 1, B4                      ; c1: bits-- (for both sign and escape)

          [ B0] B      .S1   R_0c9c_mid                     ; c2: a < 15 -> fast sign (takes effect after c7)
||              LDNW   .D1T2 *A9, B18                       ; c2: fw into B (lands c7; used by both sign and escape)
||        [ B0] SHL    .S2   B5, B4, B6                     ; c2: sign bs = rng << bits
||        [ B0] MV     .L1X  B19, A5                        ; c2: sign va = a (<= 14, no clamp)
||        [ B0] CMPGT  .L2X  0, A21, B1                     ; c2: sign k < 0?

          [ B0] CMPLTU .L2   B21, B6, B2                    ; c3: sign nb
||        [ B0] CMPGT  .L1X  8, B4, A1                      ; c3: sign rf = bits < 8
||        [!B0] MVK    .S1   0, A0                          ; c3: escape jj = 0
||        [!B0] MVK    .D1   1, A3                          ; c3: escape vv = 1

          [ B0] XOR    .S2   1, B2, B2                      ; c4: sign = !nb

                NOP    3                                    ; c5..c7: R_0c9c_mid branch takes effect after c7

R_0bac:
          SHL     .S2    B5,B4,B6                           ; SHL rng,bits,bs                    |511|
||        CMPGT   .L2    8,B4,B0                            ; CMPGT 0x8,bits,rf                  |511|

          CMPLTU  .L2    B21,B6,B1                          ; CMPLTU low,bs,nb'                  |511|
|| [B0]   ADDK    .S2    16,B4                              ; [ rf] ADDK 0x10,bits               |511|
|| [B0]   ADD     .L1    2,A9,A9                            ; [ rf] ADD 0x2,bp,bp                |511|

          XOR     .L2    1,B1,B2                            ; XOR 0x1,nb',bin$2                  |511|
|| [!B1]  SUB     .S2    B21,B6,B21                         ; [!nb'] SUB low,bs,low              |511|

   [!B2]  MVK     .L1    0,A1                               ; [!bin$2] ZERO err                  |515|
|| [!B2]  B       .S1    R_0c00                             ; [!bin$2] B $C$L27                  |512|

          SWAP4   .L2    B18,B18                            ; SWAP4 fw$3,fw$3 (fw in B18)        |511|

   [B2]   ADD     .L1    1,A0,A0                            ; [ bin$2] ADD 0x1,jj,jj             |513|

   [B0]   PACK2   .L2    B21,B18,B21                        ; [ rf] PACK2 low,fw$3,low           |511|
|| [B2]   MVK     .S1    0x0016,A4                          ; [ bin$2] MVK 0x16,t$5              |514|

   [B2]   CMPLT   .L1    A4,A0,A1                           ; [ bin$2] CMPLT t$5,jj,err          |515|

   [A1]   B       .S1    R_0da8                             ; [ err] B $C$L34                    |516|

   [!A1]  B       .S1    R_0bac                             ; [!err] B $C$L26                    |517|
|| [A1]   MVK     .L1    -3,A4                              ; [ err] MVK 0xfffffffd,ret          |568|

   [A1]   BNOP    .S1    R_0de4,3                           ; [ err] BNOP $C$L36,3               |569|

          SUB     .L2    B4,0x1,B4                          ; ADD 0xffffffff,bits,bits           |511|
||        LDNW    .D1T2  *+A9[0],B18                        ; LDNW *bp,fw$3                      |511|

R_0c00:
   [!A0]  B       .S1    R_0c80                             ; [!jj] B $C$L31                     |519|
|| [A0]   MV      .L2X   A3,B6                              ; [ jj] MV vv,vv'                    ||
|| [A0]   MV      .L1    A9,A5                              ; [ jj] MV bp,bp$1                   ||
||        MV      .D1    A0,A1                              ; MV jj,A1                           ||
|| [A0]   MV      .S2    B5,B9                              ; [ jj] MV rng,rng$1                 ||
|| [A0]   SUB     .D2    B4,0x1,B7                          ; [ jj] ADD 0xffffffff,bits,bits$1   |521|

   [A0]   ADD     .L2X   B6,A3,B4                           ; [ jj] ADD vv,vv',vv''              |522|

   [A0]   LDNW    .D1T1  *+A5[0],A3                         ; [ jj] LDNW *bp$1,fw                |521|

   [A1]   SHL     .S2    B9,B7,B5                           ; [ A1] SHL rng$1,bits$1,bs'         |521|

   [A1]   MV      .L2    B21,B8                             ; [ A1] MV low,low$1                 ||

   [A0]   SUB     .L1    A0,0x1,A0                          ; [ jj] SUB jj,1,jj                  ||

R_0c2c:
          CMPLTU  .L2    B8,B5,B0                           ; CMPLTU low$1,bs',nb                |521|
|| [A0]   B       .S1    R_0c2c                             ; [ jj] B $C$L29                     |525|

          XOR     .L2    1,B0,B5                            ; XOR 0x1,nb,bin$3                   |521|
|| [!B0]  SUB     .S2    B8,B5,B8                           ; [!nb] SUB low$1,bs',low$1          |521|

          CMPGT   .L2    8,B7,B0                            ; CMPGT 0x8,bits$1,rf                |521|
||        ADD     .S2    B4,B5,B6                           ; ADD vv'',bin$3,vv'                 |523|

   [B0]   ADD     .S1    2,A5,A5                            ; [ rf] ADD 0x2,bp$1,bp$1            |521|
|| [B0]   ADDK    .S2    16,B7                              ; [ rf] ADDK 0x10,bits$1             |521|
||        SWAP4   .L1    A3,A4                              ; SWAP4 fw,fw$3                      |521|
||        ADD     .L2    B6,B6,B4                           ; ADD vv',vv',vv''                   |522|

          SUB     .L2    B7,0x1,B7                          ; ADD 0xffffffff,bits$1,bits$1       |521|
||        LDNW    .D1T1  *+A5[0],A3                         ; LDNW *bp$1,fw                      |521|

   [B0]   PACK2   .L2X   B8,A4,B8                           ; [ rf] PACK2 low$1,fw$3,low$1       |521|
|| [A0]   SUB     .L1    A0,0x1,A0                          ; [ jj] ADD 0xffffffff,jj,jj         |524|
||        SHL     .S2    B9,B7,B5                           ; SHL rng$1,bits$1,bs'               |521|

          ADD     .L2    1,B7,B4                            ; ADD 1,bits$1,bits                  ||

          MV      .L1    A5,A9                              ; MV bp$1,bp                         ||

          MV      .L2    B9,B5                              ; MV rng$1,rng                       ||

          MV      .L2    B8,B21                             ; MV low$1,low                       ||
||        MV      .L1X   B6,A3                              ; MV vv',vv                          ||

R_0c80:
          MVK     .L1    1,A4                               ; MVK 0x1,t$5                        |528|
||        ADDK    .S1    14,A3                              ; ADDK 0xe,vv                        |527|

          SHL     .S1    A4,0xf,A4                          ; SHL t$5,0xf,t$5                    |529|

          CMPGT   .L1    A3,A4,A0                           ; CMPGT vv,t$5,t2$4                  |530|

   [A0]   MV      .L1    A4,A3                              ; [ t2$4] MV t$5,vv                  |531|

          NOP                                               ; NOP 1                              ||

          MV      .L2X   A3,B19                             ; MV vv,a                            |532|

R_0c9c:
; ---- sign bypass (escape path enters here; common a < 15 path enters R_0c9c_mid directly) ----
                SUB    .L2   B4, 1, B4                      ; s1: bits--
||              LDNW   .D1T2 *A9, B18                       ; s1: fw into B (lands m2)
||              MVK    .S1   0x7fff, A3                     ; s1: clamp max

                SHL    .S2   B5, B4, B6                     ; s2: bs = rng << bits
||              MV     .L1X  B19, A5                        ; s2: va = a
||              CMPGT  .L2X  B19, A3, B0                    ; s2: a > 0x7fff

                CMPLTU .L2   B21, B6, B2                    ; s3: nb
||        [ B0] MV     .S1   A3, A5                         ; s3: clamp va
||              CMPGT  .L1X  8, B4, A1                      ; s3: rf = bits < 8

                CMPGT  .L2X  0, A21, B1                     ; s4: k < 0?
||              XOR    .S2   1, B2, B2                      ; s4: sign = !nb

R_0c9c_mid:
          [!B1] B      .S2   R_08a8                         ; m1: k >= 0 -> next level (takes effect after m6)
||        [!B1] LDBU   .D1T1 *+A31[A21], A20                ; m1: pos[k] (lands m6)
||        [ B2] NEG    .L1X  B19, A5                        ; m1: negate unclamped a if sign == 1 (-32768 exact!)
||        [ B2] SUB    .L2   B21, B6, B21                   ; m1: low -= bs if sign == 1

                SWAP4  .L2   B18, B18                       ; m2: swap fw (landed by m2!)
||              STH    .D1T1 A5, *+A10[A22]                 ; m2: dst[pp] = va
||        [ A1] ADDK   .S2   16, B4                         ; m2: bits += 16
||        [ A1] ADD    .S1   2, A9, A9                      ; m2: bp += 2

          [ A1] PACK2  .L2   B21, B18, B21                  ; m3: low refill (fw on the B side: no cross-path stall)

                NOP    3                                    ; m4..m6: R_08a8 branch takes effect after m6

R_0cec:
; ---- lvdone: finish coded block and launch next block (13 cycles to R_0134) ----
                MV     .L2   B26, B0                        ; c1: need == 0?
||              LDW    .D2T1 *+B15[2], A7                   ; c1: qd (lands c6)                        [T1]
||              LDW    .D1T2 *+A29[A26], B7                 ; c1: row = rowt[pst] (lands c6)           [T2]
||              MV     .S2X  A13, B1                        ; c1: pd -> B1                             [2X]
||              MV     .L1X  B10, A4                        ; c1: nneed = qneed                        [1X]

          [!B0] B      .S1   R_0dc4                         ; c2: done! (takes effect after c7)
||              LDW    .D2T2 *+B15[3], B26                  ; c2: pnneed -> need (lands c7)            [T2]
||              LDHU   .D1T1 *+A13[0], A2                   ; c2: cbf = pd->cbf (lands c7)             [T1]
||              SHRU   .S2   B5, 3, B31                     ; c2: rng >> 3
||              SUB    .L2   B10, 1, B9                     ; c2: nneed - 1 (B10 = qneed = nneed: no cross path)

                LDBU   .D1T1 *+A13[10], A1                  ; c3: word (lands c8)                      [T1]
||              LDBU   .D2T2 *+B1[11], B22                  ; c3: kk' (lands c8)                       [T2]
||              SET    .S1   A4, 30, 30, A3                 ; c3: SET(nneed, 30, 30)
||              MV     .S2X  A23, B6                        ; c3: cp = pcp                             [2X]
||              MV     .L1X  B28, A5                        ; c3: g0 -> A5                             [1X]

                LDHU   .D1T2 *+A24[A26], B16                ; c4: tr = trt[pst] (lands c9)             [T2]

                LDNW   .D1T1 *A9, A28                       ; c5: fw (alone! lands c10)

                MV     .L2X  A7, B1                         ; c6: qd -> B1 (A7 landed!)                [2X]
||              LDHU   .D1T1 *+A7[0], A6                    ; c6: ncbf (lands c11)                     [T1]

                LDBU   .D1T1 *+A7[10], A0                   ; c7: nword (lands c12)                    [T1]
||              LDBU   .D2T2 *+B1[11], B18                  ; c7: nsa (lands c12)                      [T2]
; (A2 = cbf landed at c7; [!B0] B R_0dc4 took effect after c7!)

          [ A2] B      .S2   R_0134                         ; c8: 4x4 next -> cbfr (takes effect after c13!)
||              LDBU   .D1T1 *+A7[12], A16                  ; c8: nsb (lands c13 = R_0134!)            [T1]
||              ADD    .L2   1, B22, B22                    ; c8: kk = kk' + 1

          [!A2] LDHU   .D1T1 *+A13[1], A6                   ; c9: [!cbf] sigo
||        [!A2] MVK    .S2   0x0063, B6                     ; c9: [!cbf] 0x63
||        [!A2] MV     .L1X  B28, A3                        ; c9: [!cbf] g0'
||        [!A2] MV     .S1   A2, A1                         ; c9: [!cbf] A1 = 0
||        [!A2] MVK    .L2   0, B16                         ; c9: [!cbf] lt4 = 0

          [!A2] LDHU   .D1T1 *+A13[2], A17                  ; c10: [!cbf] lasto
||        [!A2] B      .S1   R_03a0                         ; c10: [!cbf] 8x8 -> R_03a0 (takes effect after c15)
||        [!A2] SHL    .S2   B6, B22, B6                    ; c10: [!cbf] 0x63 << kk
||        [!A2] MVK    .L2   1, B0                          ; c10: [!cbf] B0 = 1
||        [!A2] MVK    .L1   0, A14                         ; c10: [!cbf] gt1 = 0

          [!A2] LDHU   .D1T1 *+A13[4], A18                  ; c11: [!cbf] off
||        [!A2] SUB    .L1X  B26, 1, A4                     ; c11: [!cbf] need - 1
||        [!A2] MVK    .S1   0, A28                         ; c11: [!cbf] i = 0

          [!A2] OR     .L1X  A3, B6, A3                     ; c12: [!cbf] g0' |= 0x63 << kk
||        [!A2] LDW    .D1T1 *+A13[4], A27                  ; c12: [!cbf] scan
||        [!A2] MVK    .S1   0, A30                         ; c12: [!cbf] nsig = 0

          [!A2] LDHU   .D1T2 *+A13[3], B7                   ; c13: [!cbf] abso (R_0134 branch takes effect after c13!)
||        [!A2] MV     .L1X  B30, A26                       ; c13: [!cbf] tabe

          [!A2] MV     .L2X  A3, B28                        ; c14: [!cbf] g0 = g0'
||        [!A2] LDBU   .D1T2 *+A13[14], B13                 ; c14: [!cbf] gt1max
||        [!A2] ADD    .L1   A11, A6, A19                   ; c14: [!cbf] sigp = ctx + sigo
||        [!A2] MV     .S1X  B26, A3                        ; c14: [!cbf] need

          [!A2] ADD    .L1   A11, A17, A15                  ; c15: [!cbf] lastp = ctx + lasto
||        [!A2] LDBU   .D1T1 *+A13[15], A16                 ; c15: [!cbf] nz (R_03a0 branch takes effect after c15!)

R_0da8:
          LDW     .D1T1  *+A12[4],A7                        ; LDW *+cab(16),end                  |578|
||        LDW     .D2T2  *+B15[12],B3                       ; LDW *+SP(48),B3                    |594|
||        MV      .L1X   B28,A3                             ; MV g0,g0'                          |576|
||        MVK     .S1    0x0000,A6                          ; ZERO p'                            |584|

          STW     .D2T1  A3,*+B12[0]                        ; STW g0',*gp                        |591|
||        MV      .L1X   B29,A3                             ; MV g1,g1'                          |575|
||        STW     .D1T2  B4,*+A12[2]                        ; STW bits,*+cab(8)                  |577|

R_0dc4:
          MV      .L1X   B28,A3                             ; MV g0,g0'                          |576|

          LDW     .D1T1  *+A12[4],A7                        ; LDW *+cab(16),end                  |578|

          MVK     .L1    0,A4                               ; ZERO ret                           |572|

          LDW     .D2T2  *+B15[12],B3                       ; LDW *+SP(48),B3                    |594|

          STW     .D1T2  B4,*+A12[2]                        ; STW bits,*+cab(8)                  |577|
||        MVK     .L1    0,A6                               ; ZERO p'                            |584|
||        STW     .D2T1  A3,*+B12[0]                        ; STW g0',*gp                        |591|
||        MV      .S1X   B29,A3                             ; MV g1,g1'                          |575|

R_0de4:
          STW     .D2T1  A3,*+B12[1]                        ; STW g1',*+gp(4)                    |592|
||        MVK     .S1    0x00ff,A3                          ; MVK 0xff,t2$1                      |587|
||        MV      .L1X   B15,A31                            ; MV SP,A31                          |594|
||        STW     .D1T2  B21,*+A12[1]                       ; STW low,*+cab(4)                   |576|

          LDW     .D1T1  *+A31[13],A10                      ; LDW *+A31(52),A10                  |594|
||        LDDW    .D2T2  *+B15[4],B11:B10                   ; LDDW *+SP(32),B11:B10              |594|

          LDDW    .D1T1  *+A31[3],A15:A14                   ; LDDW *+A31(24),A15:A14             |594|
||        LDDW    .D2T2  *+B15[5],B13:B12                   ; LDDW *+SP(40),B13:B12              |594|

          SUB     .L1    A9,A7,A5                           ; SUB bp,end,t2$2                    |579|
||        STW     .D1T2  B5,*+A12[0]                        ; STW rng,*cab                       |575|

          CMPLT   .L1    0,A5,A0                            ; CMPLT 0x0,t2$2,t$9                 |585|

   [A0]   MV      .L1    A5,A6                              ; [ t$9] MV t2$2,p'                  |586|
||        CMPGT   .L2X   0,A5,B0                            ; CMPGT 0x0,t2$2,t$10                |580|

          CMPGT   .L1    A6,A3,A0                           ; CMPGT p',t2$1,t$9                  |588|
|| [B0]   MV      .S1    A9,A7                              ; [ t$10] MV bp,p''                  |582|

   [A0]   MV      .L1    A3,A6                              ; [ t$9] MV t2$1,p'                  |589|
||        STW     .D1T1  A7,*+A12[3]                        ; STW p'',*+cab(12)                  |583|

          STB     .D1T1  A6,*-A11[2]                        ; STB p',*-ctx(2)                    |590|

          B       .S2    B3                                 ; RET B3                             |594|
||        LDDW    .D1T1  *+A31[2],A13:A12                   ; LDDW *+A31(16),A13:A12             |594|

          LDW     .D2T1  *++B15[14],A11                     ; LDW *++SP(56),A11                  |594|

          NOP             4                                 ; NOP 4                              ||

          NOP             

        .end
