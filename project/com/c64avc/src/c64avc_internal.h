/*
 * c64avc_internal.h: shared internal structures, L2 State / L2 Scratch layouts, QDMA abstraction,
 * and cross-module prototypes. All modules compile cleanly under C89+GCC (TI CGT 7.4.24) and host gcc.
 */
#ifndef C64AVC_INTERNAL_H
#define C64AVC_INTERNAL_H

#include "c64avc.h"
#include "c64avc_tables.h"

#ifdef _TMS320C6X
#define C64_RESTRICT restrict
#define C64_ALIGN(n) __attribute__((aligned(n)))
#define C64_INLINE   static inline
/* Hot functions placed in L2RGN (0x1ce00..0x28da0) via linker script section */
#define C64_HOT      __attribute__((section(".c64avc_hot")))
#else
#define C64_RESTRICT
#define C64_ALIGN(n) __attribute__((aligned(n)))
#define C64_INLINE   static inline
#define C64_HOT
#endif

/* NAL unit types */
#define NAL_SLICE       1
#define NAL_IDR         5
#define NAL_SEI         6
#define NAL_SPS         7
#define NAL_PPS         8
#define NAL_AUD         9

/* Slice types (mod 5) */
#define SLICE_P         0
#define SLICE_B         1
#define SLICE_I         2

/* Maximum SPS/PPS IDs stored (compact for L2STATE; CarPlay uses id 0) */
#define C64AVC_MAX_SPS  4
#define C64AVC_MAX_PPS  8
#define C64AVC_MAX_MMCO 16
#define C64AVC_MAX_RPLM 16

/* ---------------- Parsed SPS / PPS / Slice Header ---------------- */

typedef struct c64avc_sps {
    uint8_t  valid;
    uint8_t  profile_idc;
    uint8_t  level_idc;
    uint8_t  chroma_format_idc;
    uint8_t  log2_max_frame_num;        /* 4..16 */
    uint8_t  poc_type;                  /* 0..2 */
    uint8_t  log2_max_poc_lsb;          /* 4..16 */
    uint8_t  delta_pic_order_always_zero;
    int32_t  offset_for_non_ref_pic;
    int32_t  offset_for_top_to_bottom;
    uint8_t  num_ref_frames_in_poc_cycle;
    int32_t  offset_for_ref_frame[16];
    uint8_t  max_num_ref_frames;
    uint8_t  gaps_in_frame_num_allowed;
    uint16_t mb_w;
    uint16_t mb_h;
    uint8_t  frame_mbs_only;
    uint8_t  direct_8x8_inference;
    uint8_t  frame_cropping;
    uint16_t crop_left, crop_right, crop_top, crop_bottom;
    uint8_t  seq_scaling_matrix_present;
    uint8_t  scaling_list_4x4[6][16];
    uint8_t  scaling_list_8x8[2][64];
    /* VUI */
    uint8_t  vui_present;
    uint8_t  video_format;
    uint8_t  full_range;
    uint8_t  matrix_coeffs;
} c64avc_sps_t;

typedef struct c64avc_pps {
    uint8_t  valid;
    uint8_t  sps_id;
    uint8_t  cabac;                     /* entropy_coding_mode_flag */
    uint8_t  pic_order_present;
    uint8_t  num_slice_groups_minus1;
    uint8_t  num_ref_idx_l0_default;    /* 1..32 */
    uint8_t  num_ref_idx_l1_default;    /* 1..32 */
    uint8_t  weighted_pred_flag;
    uint8_t  weighted_bipred_idc;
    int8_t   pic_init_qp;               /* 0..51 */
    int8_t   chroma_qp_index_offset;    /* -12..12 */
    int8_t   second_chroma_qp_index_offset;
    uint8_t  deblocking_filter_control_present;
    uint8_t  constrained_intra_pred;
    uint8_t  redundant_pic_cnt_present;
    uint8_t  transform_8x8_mode;
    uint8_t  pic_scaling_matrix_present;
    uint8_t  scaling_list_4x4[6][16];
    uint8_t  scaling_list_8x8[2][64];
    uint8_t  flat_scaling;              /* 1 if all scaling lists are flat 16 */
} c64avc_pps_t;

typedef struct c64avc_rplm {
    uint8_t  idc;                       /* 0, 1, 2 */
    uint32_t val;                       /* abs_diff_pic_num_minus1 or long_term_pic_num */
} c64avc_rplm_t;

typedef struct c64avc_mmco {
    uint8_t  op;                        /* 1..6 */
    uint32_t arg1;
    uint32_t arg2;
} c64avc_mmco_t;

typedef struct c64avc_slice_hdr {
    uint16_t first_mb_in_slice;
    uint8_t  slice_type;                /* SLICE_P or SLICE_I */
    uint8_t  pps_id;
    uint8_t  nal_ref_idc;
    uint8_t  is_idr;
    uint16_t frame_num;
    uint16_t idr_pic_id;
    uint16_t pic_order_cnt_lsb;
    int32_t  delta_pic_order_cnt[2];
    uint8_t  num_ref_idx_l0_active;     /* 1..16 */
    /* RPLM L0 */
    uint8_t  rplm_count;
    c64avc_rplm_t rplm[C64AVC_MAX_RPLM];
    /* Weighted prediction (P-slice, cold path) */
    uint8_t  luma_log2_weight_denom;
    uint8_t  chroma_log2_weight_denom;
    int16_t  luma_weight[16];
    int16_t  luma_offset[16];
    int16_t  chroma_weight[16][2];
    int16_t  chroma_offset[16][2];
    uint8_t  wp_active;
    /* Decoded reference picture marking */
    uint8_t  no_output_of_prior_pics;
    uint8_t  long_term_reference;
    uint8_t  adaptive_ref_pic_marking;
    uint8_t  mmco_count;
    c64avc_mmco_t mmco[C64AVC_MAX_MMCO];
    /* CABAC & QP & Deblock */
    uint8_t  cabac_init_idc;            /* 0..2 */
    int8_t   slice_qp_y;                /* 0..51 */
    uint8_t  disable_deblocking_idc;    /* 0, 1, 2 */
    int8_t   alpha_c0_offset;           /* -12..12 (already *2) */
    int8_t   beta_offset;               /* -12..12 (already *2) */
    /* Byte offset in RBSP where CABAC bitstream starts (after cabac_alignment_one_bit) */
    uint32_t cabac_byte_offset;
} c64avc_slice_hdr_t;

/* ---------------- DPB (Decoded Picture Buffer) ---------------- */

typedef struct c64avc_dpb_pic {
    uint8_t *base_y;            /* padded base in SDRAM */
    uint8_t *base_uv;           /* padded base in SDRAM */
    uint8_t *y;                 /* (0,0) pixel pointer = base_y + PAD_Y*STRIDE_Y + PAD_Y */
    uint8_t *uv;                /* (0,0) NV12 pointer = base_uv + PAD_UV*STRIDE_UV + PAD_Y */
    uint8_t  in_use;            /* 0=free, 1=short-term ref, 2=long-term ref, 3=non-ref/current */
    uint16_t frame_num;
    int32_t  frame_num_wrap;
    int32_t  pic_num;
    int32_t  long_term_frame_idx;
    int32_t  long_term_pic_num;
    int32_t  poc;
    uint32_t ts;
    uint32_t decode_order;
} c64avc_dpb_pic_t;

typedef struct c64avc_dpb {
    c64avc_dpb_pic_t pics[C64AVC_MAX_DPB];
    uint8_t  ref_list_l0[16];           /* indices into pics[] (0..C64AVC_MAX_DPB-1) */
    uint8_t  ref_list_l0_len;
    int32_t  max_long_term_frame_idx;   /* -1 if none */
    int32_t  prev_poc_msb;
    int32_t  prev_poc_lsb;
    int32_t  prev_frame_num;
    int32_t  prev_frame_num_offset;
    uint32_t decode_cnt;
    uint8_t  cur_slot;
    uint8_t  alloc_mb_h;                /* max MB rows backed by SDRAM DPB slots (uses existing tail padding) */
} c64avc_dpb_t;

/* ---------------- Compact Neighbor Metadata (48 B per MB, fits in L2STATE) ---------------- */

#define MBF_SKIP         0x01u
#define MBF_INTRA        0x02u
#define MBF_INTRA_NXN    0x04u  /* I_4x4 or I_8x8 (for CABAC mb_type ctx) */
#define MBF_I_PCM        0x08u
#define MBF_CHROMA_NZ    0x10u  /* intra_chroma_pred_mode != 0 */
#define MBF_8X8_DCT      0x20u  /* transform_size_8x8_flag */

/*
 * Stores edge-visible state of one MB:
 *   - In top_mb[mb_x]: bottom 4x4 row (4x4 indices 12, 13, 14, 15).
 *   - In left_mb:      right 4x4 column (4x4 indices 3, 7, 11, 15).
 *   - In tl_mb:        saved copy of top_mb[mb_x-1] (only index [3] = bottom-right 4x4 matters).
 * Size: 48 bytes exact.
 */
typedef struct c64avc_mb_nb {
    int16_t  mv_l0[4][2];       /* 16 B: MV (x, y) in quarter-pel */
    int8_t   ref_l0[4];         /*  4 B: ref_idx_l0 (-1 if intra or unavailable) */
    int8_t   dpb_slot[4];       /*  4 B: DPB slot index (-1 if intra; for deblock bS ref compare) */
    uint8_t  mvd_abs[4][2];     /*  8 B: min(|mvd_x/y|, 33) for CABAC MVD ctx */
    int8_t   intra_mode[4];     /*  4 B: 0..8 (2=DC for I_16x16/I_PCM/inter) */
    uint8_t  cbf_y_edge;        /*  1 B: 4 bits (bottom row or right col of 4x4 luma CBF) */
    uint8_t  cbf_uv_edge;       /*  1 B: bits 0..1 Cb edge, bits 2..3 Cr edge */
    uint8_t  nz_y_edge;         /*  1 B: 4 bits (non-zero coeff flag for deblock bS=2) */
    uint8_t  cbf_dc;            /*  1 B: bit 0=Y DC, bit 1=Cb DC, bit 2=Cr DC */
    uint8_t  flags;             /*  1 B: MBF_* */
    uint8_t  cbp;               /*  1 B: bits 0..3 luma CBP, bits 4..5 chroma CBP (0..2) */
    uint8_t  qp_y;              /*  1 B: luma QP (0..51) */
    uint8_t  qp_c;              /*  1 B: chroma QP (Cb) */
    uint16_t slice_id;          /*  2 B: slice index (for multi-slice availability) */
    uint8_t  pad[2];            /*  2 B -> total 48 bytes */
} c64avc_mb_nb_t;

/* ---------------- CABAC Engine (9-bit normalized range for C64x .asm) ---------------- */

typedef struct c64avc_cabac {
    uint32_t range;             /* [256..510] */
    uint32_t low;               /* left-justified: top 9 bits = codIOffset (or bit-buffer) */
    int32_t  bits_left;         /* bits remaining in low's refill buffer */
    const uint8_t *ptr;         /* current byte pointer in RBSP (or L2SCR ping-pong buffer) */
    const uint8_t *end;         /* end of current contiguous buffer */
    /* Ping-pong bitstream refill state (for L2SCR DMA refill on DSP; NULL on flat buffer) */
    const uint8_t *sdram_ptr;
    const uint8_t *sdram_end;
    uint8_t       *l2_buf[2];
    uint8_t        l2_cur;
    uint8_t        overflow;    /* 1 if bitstream ran past end */
    uint8_t        pad[2];
    uint8_t        ctx[460];    /* bit 0 = MPS, bits 1..6 = pStateIdx (0..63) */
} c64avc_cabac_t;

/* ---------------- Per-MB Decoded Syntax (in L2SCR, reused every MB) ---------------- */

/* MB types (internal unified enum) */
#define MB_I_4x4        0
#define MB_I_8x8        1
#define MB_I_16x16      2
#define MB_I_PCM        3
#define MB_P_SKIP       4
#define MB_P_16x16      5
#define MB_P_16x8       6
#define MB_P_8x16       7
#define MB_P_8x8        8
#define MB_P_8x8ref0    9

/* Sub-MB types for P_8x8 */
#define SUB_P_8x8       0
#define SUB_P_8x4       1
#define SUB_P_4x8       2
#define SUB_P_4x4       3

typedef struct c64avc_mb {
    uint16_t mb_x, mb_y;
    uint16_t mb_idx;
    uint8_t  mb_type;           /* MB_* */
    uint8_t  sub_mb_type[4];    /* SUB_P_* when P_8x8 */
    uint8_t  i16_pred_mode;     /* 0..3 */
    uint8_t  chroma_pred_mode;  /* 0..3 */
    uint8_t  transform_8x8;     /* 0 or 1 */
    uint8_t  cbp_luma;          /* 0..15 */
    uint8_t  cbp_chroma;        /* 0..2 */
    uint8_t  qp_y;
    uint8_t  qp_cb;
    uint8_t  qp_cr;
    int8_t   intra4x4_mode[16]; /* raster 4x4 order (0..15) */
    int16_t  mv_l0[16][2];      /* raster 4x4 order (0..15) */
    int8_t   ref_l0[16];        /* raster 4x4 order, -1 if intra */
    int8_t   dpb_slot[16];      /* raster 4x4 order, -1 if intra */
    uint8_t  mvd_abs[16][2];    /* raster 4x4 order, clamped to 33 */
    uint16_t cbf_y;             /* 16 bits, raster 4x4 */
    uint16_t nz_y;              /* 16 bits, raster 4x4 (includes I_16x16 DC for deblock bS) */
    uint8_t  cbf_cb;            /* 4 bits, raster 2x2 */
    uint8_t  cbf_cr;            /* 4 bits, raster 2x2 */
    uint8_t  cbf_dc;            /* bit 0=Y DC, 1=Cb DC, 2=Cr DC */
    uint8_t  flags;             /* MBF_* */
    /* Transform coefficients (raster 4x4 block order for 4x4; 4x64 for 8x8; 16 for I_16x16 DC) */
    int16_t  dc_y[16];
    int16_t  dc_cb[4];
    int16_t  dc_cr[4];
    int16_t  coeff_y[16][16];   /* also viewed as [4][64] for 8x8 */
    int16_t  coeff_cb[4][16];
    int16_t  coeff_cr[4][16];
} c64avc_mb_t;

/* Per-MB deblocking info kept for the active MB row (80 MBs in L2SCR) */
typedef struct c64avc_row_dbk_mb {
    int16_t  mv_l0[16][2];      /* 64 B */
    int8_t   dpb_slot[16];      /* 16 B */
    uint16_t nz_y;              /*  2 B */
    uint8_t  is_intra;          /*  1 B */
    uint8_t  qp_y;              /*  1 B */
    uint8_t  qp_cb;             /*  1 B */
    uint8_t  qp_cr;             /*  1 B */
    uint16_t slice_id;          /*  2 B */
} c64avc_row_dbk_mb_t;          /* 88 B * 80 = 7,040 B in L2SCR! */

/* ---------------- L2 Scratch Layout (0x00500..0x0fd00, <= 62,464 B) ---------------- */

#define C64AVC_REF_SLOT_BYTES   2816u   /* max used: MC 1,536 B luma + 704 B chroma (at +1536) per slot;
                                           row padding 1,920 B (ref_buf[0]) / 2,752 B (ref_buf[1]) */
#define C64AVC_BS_SLOT_BYTES    4096u
#define C64AVC_MB_BATCH         4u

typedef struct c64avc_l2scr {
    /* Entire reconstructed 1280x16 MB row in L2 SRAM (30,720 B, 128-byte aligned) */
    uint8_t  row_y[16][C64AVC_MAX_WIDTH];            /* 20,480 B */
    uint8_t  row_uv[8][C64AVC_MAX_WIDTH];            /* 10,240 B (NV12 interleaved CbCr) */
    /* Ping-pong QDMA MC reference prefetch buffers (5,632 B) */
    uint8_t  ref_buf[2][C64AVC_REF_SLOT_BYTES];      /*  5,632 B */
    /* Ping-pong CABAC bitstream buffers (8,192 B) */
    uint8_t  bs_buf[2][C64AVC_BS_SLOT_BYTES];        /*  8,192 B */
    /* Deblock per-MB metadata for the 80 MBs of the active row (7,040 B) */
    c64avc_row_dbk_mb_t row_dbk[C64AVC_MAX_MB_W];    /*  7,040 B */
    /* Batched MB syntax & coefficients (4 * 988 = 3,952 B) */
    c64avc_mb_t mb[C64AVC_MB_BATCH];                 /*  3,952 B */
    /* Scratch temp for MC 6-tap horizontal intermediate (21x16 int16 = 672 B) + QDMA marker */
    int16_t  mc_tmp[24 * 16];                        /*    768 B */
    uint32_t qdma_marker_src[8];                     /*     32 B */
    uint32_t qdma_marker_dst[8];                     /*     32 B */
    /* Staging buffer for current MB row's bottom-edge neighbor metadata (3,840 B in L2SCR) */
    c64avc_mb_nb_t next_top[C64AVC_MAX_MB_W];        /*  3,840 B */
} c64avc_l2scr_t;                                    /* Total 60,208 B <= 62,464 B */

/* ---------------- L2 State Layout (0x0fe00..0x13bff, <= 15,872 B) ---------------- */

struct c64avc_dec {
    uint32_t magic;                                  /* 0x43363441 'C64A' */
    /* Persistent boundary pixels in L2STATE (10,240 B) */
    uint8_t  intra_top_y[C64AVC_MAX_WIDTH];          /*  1,280 B: un-deblocked bottom Y row of row y-1 */
    uint8_t  intra_top_uv[C64AVC_MAX_WIDTH];         /*  1,280 B: un-deblocked bottom UV row of row y-1 */
    uint8_t  dbk_top_y[4][C64AVC_MAX_WIDTH];         /*  5,120 B: vertically-deblocked bottom 4 Y rows of row y-1 */
    uint8_t  dbk_top_uv[2][C64AVC_MAX_WIDTH];        /*  2,560 B: vertically-deblocked bottom 2 UV rows of row y-1 */
    /* Top-row MB neighbor metadata (3,840 B) */
    c64avc_mb_nb_t top_mb[C64AVC_MAX_MB_W];          /*  3,840 B */
    c64avc_mb_nb_t left_mb;                          /*     48 B */
    c64avc_mb_nb_t tl_mb;                            /*     48 B */
    uint8_t  tl_y_px;                                /* un-deblocked top-left Y pixel for intra */
    uint8_t  tl_cb_px, tl_cr_px;                     /* un-deblocked top-left Cb/Cr for intra */
    uint8_t  last_mb_qp_delta_nz;                    /* CABAC mb_qp_delta ctx */
    int8_t   cur_qp_y;
    uint8_t  cur_cip;                                /* cached active pps->constrained_intra_pred */
    uint16_t cur_slice_id;
    uint16_t mbs_decoded;
    uint16_t cur_mb_w;                               /* cached active sps->mb_w (avoids SDRAM reads in hot loops) */
    uint16_t cur_mb_h;                               /* cached active sps->mb_h */
    uint8_t  cur_qp_cb, cur_qp_cr;                   /* chroma QPs of cur_qp_y (c64avc_cabac.c set_cur_qp) */
    /* CABAC state (~500 B) */
    c64avc_cabac_t cabac;
    /* DPB state */
    c64avc_dpb_t dpb;
    /* Cold SPS/PPS arrays live in SDRAM (carved right after DPB frames) to keep L2STATE <= 15,872 B */
    c64avc_sps_t *sps;
    c64avc_pps_t *pps;
    int8_t       active_sps;
    int8_t       active_pps;
    uint8_t      pic_active;
    uint8_t      cur_slice_i;                        /* 1 in an I slice (c64avc_cabac_slice_start) */
    c64avc_slice_hdr_t sh;
    /* Memory pointers & callbacks */
    c64avc_l2scr_t *scr;
    uint32_t        scr_bytes;
    uint8_t        *sdram;
    uint32_t        sdram_bytes;
    uint8_t        *rbsp_buf;                        /* in SDRAM after DPB frames (~264 KB) */
    uint32_t        rbsp_cap;
    c64avc_row_cb   row_cb;
    void           *row_cb_user;
    c64avc_yield_cb yield_cb;
    void           *yield_cb_user;
    /* Active scaling lists (pointed to current PPS or flat) */
    const uint8_t  *scale4x4[6];
    const uint8_t  *scale8x8[2];
    uint8_t         flat_scaling;
    uint8_t         pad1[3];
    /* Stats & changed-MB-row tracking */
    uint32_t        frames_decoded;
    uint32_t        errors;
    uint8_t        *chg_rows;
    uint32_t        chg_rows_cap;
    int8_t          chg_prev_slot;
    uint8_t         chg_full;
    uint8_t         cur_mb_y_done;
    uint8_t         pad2;
    uint32_t        pic_serial;      /* c64avc_pic_serial(): counts started pictures, never 0 once one started */
};

/* ---------------- Bitstream / Header Parser (c64avc_bitstream.c) ---------------- */

/* Remove emulation prevention bytes 00 00 03 -> 00 00 from nal[1..nal_len). Returns RBSP length. */
uint32_t c64avc_nal_to_rbsp(const uint8_t *nal, uint32_t nal_len, uint8_t *rbsp, uint32_t rbsp_cap);
int      c64avc_parse_sps(c64avc_dec_t *dec, const uint8_t *rbsp, uint32_t rbsp_len);
int      c64avc_parse_pps(c64avc_dec_t *dec, const uint8_t *rbsp, uint32_t rbsp_len);
int      c64avc_parse_slice_header(c64avc_dec_t *dec, const uint8_t *rbsp, uint32_t rbsp_len,
                                   uint8_t nal_type, uint8_t nal_ref_idc, c64avc_slice_hdr_t *sh);

/* ---------------- DPB Manager (c64avc_dpb.c) ---------------- */

void c64avc_dpb_init(c64avc_dec_t *dec);
void c64avc_dpb_reset(c64avc_dec_t *dec);
int  c64avc_dpb_start_pic(c64avc_dec_t *dec, const c64avc_slice_hdr_t *sh, uint32_t ts);
void c64avc_dpb_build_ref_list(c64avc_dec_t *dec, const c64avc_slice_hdr_t *sh);
void c64avc_dpb_finish_pic(c64avc_dec_t *dec, const c64avc_slice_hdr_t *sh);
void c64avc_dpb_pad_rows(c64avc_dpb_pic_t *pic, uint32_t width, uint32_t height,
                         uint32_t y_start, uint32_t n_rows);

/* ---------------- CABAC & MB Syntax (c64avc_cabac.c / .asm) ---------------- */

void c64avc_cabac_init(c64avc_cabac_t *c, const uint8_t *buf, uint32_t len,
                       int slice_type, int slice_qp, int cabac_init_idc);
C64_HOT int  c64avc_cabac_decode_decision(c64avc_cabac_t *c, uint8_t *ctx);
C64_HOT int  c64avc_cabac_decode_bypass(c64avc_cabac_t *c);
C64_HOT int  c64avc_cabac_decode_terminate(c64avc_cabac_t *c);
/* Decode one macroblock's syntax & coefficients into mb. Returns 0 on success, <0 on error. */
C64_HOT int  c64avc_parse_mb_cabac(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y);
void c64avc_cabac_slice_start(c64avc_dec_t *dec, const c64avc_pps_t *pps);
C64_HOT int  c64avc_parse_mb_cabac_c(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y);
C64_HOT int  c64avc_parse_mb_rest(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na,
                                  const c64avc_mb_nb_t *nb, uint32_t mb_x, uint32_t mb_y);
C64_HOT int  c64avc_parse_pskip_mv(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na,
                                   const c64avc_mb_nb_t *nb, uint32_t mb_x);
int c64avc_parse_tail_c64x(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na,
                           const c64avc_mb_nb_t *nb, int cur_intra, int t8);
int c64avc_parse_qp_rest(c64avc_dec_t *dec, c64avc_mb_t *mb, const c64avc_mb_nb_t *na, const c64avc_mb_nb_t *nb,
                         int cur_intra);
extern const uint32_t c64avc_cab_row[128];
extern const uint16_t c64avc_cab_tr[128];

/* ---------------- Intra Prediction (c64avc_intra.c / .sa) ---------------- */

C64_HOT void c64avc_intra_pred_4x4(uint8_t *dst, uint32_t stride,
                                   const uint8_t *top, const uint8_t *left, uint8_t top_left,
                                   int mode, int avail_top, int avail_left, int avail_tr);
C64_HOT void c64avc_intra_pred_8x8(uint8_t *dst, uint32_t stride,
                                   const uint8_t *top, const uint8_t *left, uint8_t top_left,
                                   int mode, int avail_top, int avail_left, int avail_tl, int avail_tr);
C64_HOT void c64avc_intra_pred_16x16(uint8_t *dst, uint32_t stride,
                                     const uint8_t *top, const uint8_t *left, uint8_t top_left,
                                     int mode, int avail_top, int avail_left);
C64_HOT void c64avc_intra_pred_chroma(uint8_t *dst_uv, uint32_t stride,
                                      const uint8_t *top_uv, const uint8_t *left_uv,
                                      uint8_t tl_cb, uint8_t tl_cr,
                                      int mode, int avail_top, int avail_left);
C64_HOT void c64avc_reconstruct_intra_mb(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y);

/* ---------------- Inter MC (c64avc_mc.c / .sa); MV prediction is in c64avc_cabac.c ---------------- */

C64_HOT void c64avc_mc_luma(const uint8_t *src, uint32_t src_stride,
                            uint8_t *dst, uint32_t dst_stride,
                            int w, int h, int dx, int dy, int16_t *tmp);
C64_HOT void c64avc_mc_chroma_nv12(const uint8_t *src, uint32_t src_stride,
                                   uint8_t *dst, uint32_t dst_stride,
                                   int w, int h, int dx, int dy);
typedef struct c64avc_mc_job {
    uint8_t *dst_y;
    uint8_t *dst_uv;
    uint8_t *ref_y_buf;
    uint8_t *ref_uv_buf;
    uint32_t buf_stride;
    uint32_t cbuf_stride;
    int pw, ph, cpw, cph;
    int dx, dy, cdx, cdy;
    /* In-place realign for mc_job_run (0: rows aligned; 0x10: invalid): a_y [1:0] | a_uv [3:2] |
     * (fetch_h - 1) [15:8] | (cfetch_h - 1) [23:16], set by every mc_job_submit */
    uint32_t ra;
    uint32_t ra_rsvd;
    int ref_idx;
    int valid;
} c64avc_mc_job_t;

C64_HOT void c64avc_reconstruct_inter_mb(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y);
C64_HOT void c64avc_mc_prefetch_mb(c64avc_dec_t *dec, const c64avc_mb_t *mb, uint32_t mb_x, uint32_t mb_y,
                                   c64avc_mc_job_t *job_out);
C64_HOT void c64avc_reconstruct_mb_batch(c64avc_dec_t *dec, uint32_t mb_x0, uint32_t mb_y, uint32_t n,
                                         int has_pref0, const c64avc_mc_job_t *job0);

/* ---------------- Inverse Quant & Transforms (c64avc_itrans.c / .sa) ---------------- */

C64_HOT void c64avc_idct_dc_4x4(int16_t dc[16], int qp, const uint8_t *scale_list);
C64_HOT void c64avc_idct_dc_2x2(int16_t dc[4], int qp, const uint8_t *scale_list);
C64_HOT void c64avc_iq_idct_4x4_add(uint8_t *dst, uint32_t stride,
                                    const int16_t coeff[16], int qp,
                                    const uint8_t *scale_list, int has_dc, int16_t dc_val);
C64_HOT void c64avc_iq_idct_4x4_chroma_add(uint8_t *dst_uv, uint32_t stride, int plane,
                                           const int16_t coeff[16], int qp,
                                           const uint8_t *scale_list, int16_t dc_val);
C64_HOT void c64avc_iq_idct_8x8_add(uint8_t *dst, uint32_t stride,
                                    const int16_t coeff[64], int qp,
                                    const uint8_t *scale_list);
C64_HOT void c64avc_itrans_add_inter_mb(c64avc_dec_t *dec, c64avc_mb_t *mb, uint32_t mb_x);

/* ---------------- In-L2 Deblocking Filter (c64avc_deblk.c / .sa) ---------------- */

C64_HOT void c64avc_deblock_mb_row(c64avc_dec_t *dec, uint32_t mb_y);

/* ---------------- QDMA Abstraction (c64avc_qdma.c) ---------------- */

void c64avc_qdma_init(c64avc_l2scr_t *scr);
C64_HOT void c64avc_qdma_copy_2d(void *dst, uint32_t dst_stride,
                                 const void *src, uint32_t src_stride,
                                 uint32_t row_bytes, uint32_t n_rows);
C64_HOT void c64avc_qdma_copy_1d(void *dst, const void *src, uint32_t bytes);
/* Replicate one contiguous L2 row (row_bytes == dst_stride, 4-byte aligned) n_rows times into SDRAM. */
void         c64avc_qdma_rep_row(void *dst, uint32_t dst_stride,
                                 const void *src_row, uint32_t row_bytes, uint32_t n_rows);
C64_HOT void c64avc_qdma_wait(c64avc_l2scr_t *scr);

#endif /* C64AVC_INTERNAL_H */
