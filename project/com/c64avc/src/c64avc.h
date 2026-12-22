/*
 * c64avc: DM642-native H.264 High Profile decoder (progressive 8-bit 4:2:0, CABAC, I+P).
 * Public API: C89-compatible for TI CGT 7.4.24 (-mv6400 --gcc), zero OS/malloc dependencies.
 */
#ifndef C64AVC_H
#define C64AVC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Error codes (0 = OK) */
#define C64AVC_OK               0
#define C64AVC_ERR_PARAM        (-1)
#define C64AVC_ERR_MEM          (-2)
#define C64AVC_ERR_BITSTREAM    (-3)
#define C64AVC_ERR_UNSUPPORTED  (-4)
#define C64AVC_ERR_NO_SPS       (-5)
#define C64AVC_ERR_NO_PPS       (-6)
#define C64AVC_ERR_NO_REF       (-7)
#define C64AVC_ERR_CORRUPT      (-8)

/* Frame types (matches XDM IVIDEO_FrameType / avcd) */
#define C64AVC_PIC_I            0
#define C64AVC_PIC_P            1
#define C64AVC_PIC_B            2
#define C64AVC_PIC_IDR          3

/* Limits sized for up to 1280x1088 with 4 refs (5 DPB buffers) */
#define C64AVC_MAX_WIDTH        1280u
#define C64AVC_MAX_HEIGHT       1088u
#define C64AVC_MAX_MB_W         (C64AVC_MAX_WIDTH / 16u)   /* 80 */
#define C64AVC_MAX_MB_H         (C64AVC_MAX_HEIGHT / 16u)  /* 68 */
#define C64AVC_MAX_REFS         4u
#define C64AVC_MAX_DPB          (C64AVC_MAX_REFS + 1u)     /* 5 */
#define C64AVC_PAD_Y            32u
#define C64AVC_PAD_UV           16u
#define C64AVC_DPB_STRIDE_Y     (C64AVC_MAX_WIDTH + 2u * C64AVC_PAD_Y)  /* 1344 (multiple of 64) */
#define C64AVC_DPB_STRIDE_UV    C64AVC_DPB_STRIDE_Y                      /* 1344 NV12 bytes */

/* Fixed memory footprints (caller supplies SDRAM + L2 State + L2 Scratch) */
#define C64AVC_L2STATE_MIN      15872u   /* 0x3e00: 0x0fe00..0x13bff in vdd L2 State (leaves 0x13c00..0x169ff for L2HOT2) */
#define C64AVC_L2SCR_MIN        62464u   /* fits inside vdd L2 Scratch 63,488 B (0x00500..0x0fd00) */
#define C64AVC_SDRAM_MIN        (6u * 1024u * 1024u) /* 5 DPB frames (~5.48 MB) + RBSP scratch */

typedef struct c64avc_sps_info {
    int      valid;
    uint32_t profile_idc;
    uint32_t level_idc;
    uint32_t num_ref_frames;
    uint32_t width_mbs;
    uint32_t height_mbs;
    uint32_t disp_width;
    uint32_t disp_height;
    uint32_t crop_left, crop_right, crop_top, crop_bottom;
    int      vui_present;
    uint32_t video_format;
    uint32_t full_range;
    uint32_t matrix_coeffs;
} c64avc_sps_info_t;

typedef struct c64avc_frame {
    int      valid;
    int      pic_type;          /* C64AVC_PIC_* */
    uint32_t ts;                /* caller timestamp/inputID */
    uint32_t width, height;     /* cropped display dimensions */
    uint8_t *y;                 /* points to top-left cropped pixel in DPB SDRAM */
    uint8_t *uv;                /* points to top-left cropped NV12 CbCr pair in DPB SDRAM */
    uint32_t y_stride;          /* bytes per luma row */
    uint32_t uv_stride;         /* bytes per NV12 chroma row */
    int      dpb_slot;          /* internal DPB index */
    uint32_t serial;            /* c64avc_pic_serial() of this picture */
} c64avc_frame_t;

/*
 * Optional callback invoked after each MB row is deblocked, while finalized rows still sit in L2 SRAM!
 *   y_start: first finalized picture row index (0..height-1)
 *   n_rows:  number of finalized picture rows (even: 12 on row 0, 16 on rows 1..H-2, 20 or 4 on last)
 *   y_top/uv_top:   first n_top rows (in L2STATE.dbk_top, stride y_strd/uv_strd) — 0 on row 0
 *   y_cur/uv_cur:   next n_cur rows (in L2SCR.row_y/uv, stride y_strd/uv_strd)
 *   n_top + n_cur == n_rows.
 */
typedef void (*c64avc_row_cb)(void *user, uint32_t y_start, uint32_t width,
                              const uint8_t *y_top, const uint8_t *uv_top, uint32_t n_top,
                              const uint8_t *y_cur, const uint8_t *uv_cur, uint32_t n_cur,
                              uint32_t stride);

/* Optional callback invoked between MB rows when L2 Scratch is completely empty (audio pool yield). */
typedef void (*c64avc_yield_cb)(void *user, uint32_t mb_y);

typedef struct c64avc_cfg {
    void           *l2_state;        /* >= C64AVC_L2STATE_MIN, 128-byte aligned */
    uint32_t        l2_state_bytes;
    void           *l2_scratch;      /* >= C64AVC_L2SCR_MIN, 128-byte aligned (valid during decode call) */
    uint32_t        l2_scratch_bytes;
    void           *sdram;           /* >= C64AVC_SDRAM_MIN, 128-byte aligned */
    uint32_t        sdram_bytes;
    c64avc_row_cb   row_cb;          /* optional: direct-from-L2 output hook */
    void           *row_cb_user;
    c64avc_yield_cb yield_cb;        /* optional: safe audio-yield hook between MB rows */
    void           *yield_cb_user;
} c64avc_cfg_t;

typedef struct c64avc_dec c64avc_dec_t;

/* Initialize decoder in caller-provided L2 State + SDRAM memory. Returns handle (= l2_state) or NULL. */
c64avc_dec_t *c64avc_init(const c64avc_cfg_t *cfg);

/* Update L2 Scratch pointer before a decode call (if vdd relocates or re-activates scratch). */
void c64avc_set_scratch(c64avc_dec_t *dec, void *l2_scratch, uint32_t l2_scratch_bytes);

/* Update row/yield callbacks after init. */
void c64avc_set_callbacks(c64avc_dec_t *dec, c64avc_row_cb row_cb, void *row_cb_user,
                          c64avc_yield_cb yield_cb, void *yield_cb_user);

/* L2 scratch a row_cb may use while it runs (the decoder has nothing in it between deblocking a row and the
 * callback's return): which = C64AVC_ROW_SCRATCH_MAIN (at least 11,760 B) or C64AVC_ROW_SCRATCH_REF (5,632 B).
 * Returns the 8-byte aligned area and its size in *bytes, NULL for another `which` or without scratch. Valid
 * only inside row_cb: the contents are not kept, and every transfer the callback starts into or out of the area
 * must be complete when it returns. */
#define C64AVC_ROW_SCRATCH_MAIN 0u
#define C64AVC_ROW_SCRATCH_REF  1u
uint8_t *c64avc_row_scratch(c64avc_dec_t *dec, uint32_t which, uint32_t *bytes);

/* The number of the picture being decoded, or of the last one started: the decoder counts every picture it
 * starts (a slice with first_mb_in_slice 0 that got a DPB slot), skipping 0; 0 means none started yet. Inside
 * row_cb it names the picture the rows belong to; c64avc_frame_t.serial is the same number for a picture that
 * completed. A picture that fails part-way is dropped (no frame, no concealment): its number is never output.
 * Not reset by c64avc_reset(). */
uint32_t c64avc_pic_serial(const c64avc_dec_t *dec);

/* Changed-MB-row map for dirty-row output (e.g. rgbout): marks rows[mb_y] = 1 for rows that may differ
 * from prev_slot. Call c64avc_take_chg_full() after a picture completes to check if the whole frame is dirty. */
void c64avc_set_chg_rows(c64avc_dec_t *dec, uint8_t *rows, uint32_t rows_cap, int prev_slot);
int  c64avc_take_chg_full(c64avc_dec_t *dec, int *out_cur_slot);

/* Query in-progress picture planes & completed MB rows from inside yield_cb (for early output). */
int  c64avc_get_early(const c64avc_dec_t *dec, uint8_t **y, uint8_t **uv,
                      uint32_t *y_stride, uint32_t *uv_stride,
                      uint32_t *width, uint32_t *height, uint32_t *mb_rows_done);

/* Reset DPB and slice state (preserves parsed SPS/PPS if keep_params != 0). */
void c64avc_reset(c64avc_dec_t *dec, int keep_params);

/*
 * Decode one NAL unit (WITHOUT start code and WITHOUT 4-byte length prefix: nal[0] is the NAL header byte,
 * emulation-prevention bytes 0x03 still present).
 * If a picture completes in this NAL, fills *out (out->valid = 1).
 * Returns C64AVC_OK (0) or negative C64AVC_ERR_*.
 */
int c64avc_decode_nal(c64avc_dec_t *dec, const uint8_t *nal, uint32_t nal_len,
                      uint32_t ts, c64avc_frame_t *out);

/*
 * Convenience: decode one Annex-B buffer containing one or more NALs (with 00 00 01 / 00 00 00 01 start codes).
 * Stops after decoding the NALs in the buffer; if a picture completed, out->valid = 1.
 */
int c64avc_decode_annexb(c64avc_dec_t *dec, const uint8_t *buf, uint32_t len,
                         uint32_t ts, c64avc_frame_t *out);

/* Query most recent parsed SPS. */
void c64avc_get_sps(const c64avc_dec_t *dec, c64avc_sps_info_t *info);

/* Version string. */
const char *c64avc_version(void);

#ifdef __cplusplus
}
#endif

#endif /* C64AVC_H */
