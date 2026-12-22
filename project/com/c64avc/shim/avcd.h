/*
 * avcd: the decoder interface the shim (shim.c) drives, implemented by avcd_c64avc.c over the c64avc
 * decoder (../src).
 *
 * Fixed choices:
 *  - output I420 copied into caller planes, or, with planes = NULL, left in the decoder's own picture
 *    buffer for avcd_copy_out();
 *  - decode-order output (no display delay, fewest buffers) unless display_order is set at create;
 *  - input: Annex-B bytes (start codes required).
 */
#ifndef AVCD_H
#define AVCD_H

#include <stdint.h>

typedef struct avcd_out {
    uint32_t error_code;        /* decoder error code (bits 8..16 = status flags, low byte = codec error) */
    uint32_t bytes_consumed;
    uint32_t frame_decoded;     /* nonzero when a frame was decoded */
    uint32_t output_present;    /* a picture was written to the output planes */
    uint32_t pic_type;          /* picture coding type (0=I, 1=P, 2=B, 3=IDR) */
    uint32_t pic_wd, pic_ht;    /* stream size once the SPS is known */
    uint32_t disp_buf_id;
    uint32_t ts;                /* timestamp / input ID of the output picture */
    /* output picture (valid when output_present): */
    uint8_t *y, *u, *v;
    uint32_t y_wd, y_ht, y_strd;
    uint32_t uv_wd, uv_ht, uv_strd;
    /* deferred output (planes == NULL): the picture in the decoder's buffer, cropped, chroma interleaved UV.
     * Valid until the next avcd_decode/avcd_reset/avcd_delete. */
    uint8_t *src_y, *src_uv;
    uint32_t src_y_strd, src_uv_strd;
} avcd_out_t;

/* Fields parsed from the most recent SPS (avcd_sps_info). */
typedef struct avcd_sps {
    int      valid;
    uint32_t profile_idc, level_idc, num_ref_frames;
    uint32_t width_mbs, height_mbs;
    int      reorder_known;         /* VUI bitstream_restriction present */
    uint32_t num_reorder_frames;
    /* VUI video signal type (defaults when absent: format 5, full range 0, matrix 2) */
    int      vui_present;
    uint32_t video_format, full_range, matrix_coeffs;
} avcd_sps_t;

typedef void *(*avcd_alloc_fn)(void *ctx, int32_t alignment, int32_t size);
typedef void  (*avcd_free_fn)(void *ctx, void *buf);

typedef struct avcd {
    void *obj;                  /* opaque decoder context from avcd_create */
    int   display_order;
    int   flushing;
    int32_t chg_prev_buf;       /* picture buffer id of the previous decoded picture, -1 none */
} avcd_t;

/* Changed MB rows: rows[mb_y] = 1 for every MB row that may differ from the
 * previous decoded picture. avcd_chg_arm before each decode call (rows: the caller's map, cleared by the
 * caller after it took a picture; n: its size); avcd_chg_take after a call that decoded a picture: *full
 * = 1 when the map cannot be used for it (MBs seen != MBs in the picture, no previous picture, a slice
 * type / MBAFF / field / weighted prediction the hook cannot judge, cropping at the top or left), then
 * the next picture is judged against this one. avcd_chg_forget after a reset (no previous picture). */
void avcd_chg_arm(avcd_t *d, uint8_t *rows, uint32_t n);
void avcd_chg_take(avcd_t *d, int *full);
void avcd_chg_forget(avcd_t *d);

/* Row hook: the decoder calls it once per MB row when set; the shim installs its yield handler here. */
extern void (*ih264d_bmw_row_hook)(void);

/* 0 on success, else a nonzero decoder error code. */
uint32_t avcd_create(avcd_t *d, avcd_alloc_fn fa, avcd_free_fn ff, void *mem_ctx, int display_order);
uint32_t avcd_delete(avcd_t *d);

/*
 * Decode from buf[0..len). Writes the output picture (if any) into the three planes (sizes in bytes).
 * Returns 0 on success, else 1; out->error_code has the detail.
 */
uint32_t avcd_decode(avcd_t *d, const uint8_t *buf, uint32_t len, uint32_t ts,
                     uint8_t *planes[3], const uint32_t plane_size[3], avcd_out_t *out);

/*
 * Copy a deferred output picture (out from avcd_decode with planes == NULL) into I420 planes with the
 * given pitches (chroma pitch for both Cb and Cr), at most max_w x max_h luma pixels from the top left.
 * Converts NV12 (420SP) to planar I420 (420P) as in a non-deferred decode.
 */
void avcd_copy_out(const avcd_out_t *out, uint8_t *y, uint8_t *cb, uint8_t *cr, uint32_t y_pitch,
                   uint32_t c_pitch, uint32_t max_w, uint32_t max_h);

/* The most recently parsed SPS, and whether the decoder's picture buffers are initialized. */
void avcd_sps_info(avcd_t *d, avcd_sps_t *sps);
int  avcd_initialized(avcd_t *d);
/* the decoder object of the instance (NULL before create) */
void *avcd_codec(avcd_t *d);

/* Switch output order (display order vs decode order). Any change takes effect only before picture
 * buffers are initialized (avcd_initialized 0) or after avcd_reset. */
uint32_t avcd_set_display_order(avcd_t *d, int display_order);

/* Enter flush mode; then call avcd_decode (buf may be 0) until out->output_present == 0. */
uint32_t avcd_flush(avcd_t *d);
uint32_t avcd_reset(avcd_t *d);

/* Copy the decoder version string into buf (NUL-terminated if it fits). */
uint32_t avcd_version(avcd_t *d, char *buf, uint32_t len);

#endif
