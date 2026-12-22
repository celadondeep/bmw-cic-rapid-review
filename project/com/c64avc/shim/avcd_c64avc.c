/*
 * avcd_c64avc.c: the avcd.h interface over our DM642-native c64avc H.264 High Profile decoder (../src),
 * as shim.c / rgbout.c / host_shim_test.c use it.
 *
 * C89 + <stdint.h> (cl6x -mv6400 --gcc and host gcc). Zero libc beyond memcpy/memset.
 */
#include <string.h>

#include "avcd.h"
#include "avcd_c64avc.h"
#include "avc_pool.h"
#include "c64avc.h"
#ifdef _TMS320C6X
#include <c6x.h>
#include "shim_image.h"
typedef void (*c64_cache_fn)(void *addr, uint32_t bytes, int wait);
#define C64_CACHE_INV_L2(a, n)    (((c64_cache_fn)IMG_CACHE_INV_L2)((a), (n), 1))
#define C64_CACHE_WBINV_L1D(a, n) (((c64_cache_fn)IMG_CACHE_WBINV_L1D)((a), (n), 1))
#define C64_CACHE_PIECE           0x20000u
#endif

/* 11.5 MiB SDRAM arena: holds 5 padded 1280x1088 DPB frames (~11.07 MiB) + headers + ~430 KB RBSP */
#define C64AVC_AVCD_SDRAM_BYTES (11u * 1024u * 1024u + 512u * 1024u)

void (*ih264d_bmw_row_hook)(void);

typedef struct avcd_c64_ctx {
    c64avc_dec_t  *dec;
    avcd_alloc_fn  fa;
    avcd_free_fn   ff;
    void          *mem_ctx;
    void          *l2_state;
    void          *l2_scr_owned;
    void          *sdram;
    int            have_sps;
    uint8_t       *chg_rows;
    uint32_t       chg_rows_cap;
    avcd_c64avc_row_fn row_fn;    /* avcd_c64avc.h */
    void          *row_user;
    uint32_t       out_serial;    /* the picture the last decode call returned */
    int            lazy_inv;      /* the returned picture's cache lines are dropped on demand (avcd_c64avc_src_cpu) */
    uint8_t       *cold_y, *cold_uv;      /* the picture that still needs it (cold_y 0: none) */
    uint32_t       cold_y_bytes, cold_uv_bytes;
} avcd_c64_ctx_t;

#ifdef _TMS320C6X
/* Invalidate L2+L1D lines over a QDMA-written SDRAM range before CPU reads (rgbout / avcd_copy_out).
 * Align start down to 128 B (L2 line size) and round length up to a 128 B multiple (SPRU610C §7.3). */
static void cache_inv_range(void *addr, uint32_t bytes)
{
    uintptr_t a = (uintptr_t)addr;
    uint32_t lead = (uint32_t)(a & 127u);
    uint8_t *p = (uint8_t *)(a - lead);
    bytes = (bytes + lead + 127u) & ~127u;
    while (bytes > 0u) {
        uint32_t chunk = bytes > C64_CACHE_PIECE ? C64_CACHE_PIECE : bytes;
        C64_CACHE_INV_L2(p, chunk);
        C64_CACHE_WBINV_L1D(p, chunk);
        p += chunk;
        bytes -= chunk;
    }
}
#endif

static void yield_trampoline(void *user, uint32_t mb_y)
{
    (void)user;
    (void)mb_y;
    if (ih264d_bmw_row_hook != NULL) {
        ih264d_bmw_row_hook();
    }
}

static void row_trampoline(void *user, uint32_t y_start, uint32_t width, const uint8_t *y_top, const uint8_t *uv_top,
                           uint32_t n_top, const uint8_t *y_cur, const uint8_t *uv_cur, uint32_t n_cur,
                           uint32_t stride)
{
    avcd_c64_ctx_t *ctx = (avcd_c64_ctx_t *)user;
    uint32_t serial;
    if (ctx->row_fn != NULL) {
        /* the rows are coded rows and columns from 0, but the picture rgbout gets starts at the crop: a picture cropped
         * at the top or left is handed over with serial 0, which no row picture begins with (rgbout_rows: the caller
         * converts it whole). c64avc_get_early refuses exactly that case (and right / bottom crops only cut rows and
         * columns at the end, which rgbout leaves out). */
        serial = c64avc_get_early(ctx->dec, NULL, NULL, NULL, NULL, NULL, NULL, NULL) ? c64avc_pic_serial(ctx->dec) : 0u;
        ctx->row_fn(ctx->row_user, serial, y_start, width, y_top, uv_top, n_top, y_cur, uv_cur, n_cur, stride);
    }
}

void avcd_c64avc_set_row_fn(avcd_t *d, avcd_c64avc_row_fn fn, void *user)
{
    avcd_c64_ctx_t *ctx;
    if (!d || !d->obj) {
        return;
    }
    ctx = (avcd_c64_ctx_t *)d->obj;
    if (ctx->row_fn == fn && ctx->row_user == user) {
        return;
    }
    ctx->row_fn = fn;
    ctx->row_user = user;
    c64avc_set_callbacks(ctx->dec, fn ? row_trampoline : NULL, ctx, yield_trampoline, ctx);
}

uint8_t *avcd_c64avc_row_scratch(avcd_t *d, uint32_t which, uint32_t *bytes)
{
    if (!d || !d->obj) {
        return NULL;
    }
    return c64avc_row_scratch(((avcd_c64_ctx_t *)d->obj)->dec, which, bytes);
}

uint32_t avcd_c64avc_out_serial(avcd_t *d)
{
    return d && d->obj ? ((avcd_c64_ctx_t *)d->obj)->out_serial : 0u;
}

void avcd_c64avc_set_lazy_inv(avcd_t *d, int lazy)
{
    if (d && d->obj) {
        if (!lazy) {
            avcd_c64avc_src_cpu(d);
        }
        ((avcd_c64_ctx_t *)d->obj)->lazy_inv = lazy;
    }
}

void avcd_c64avc_src_cpu(avcd_t *d)
{
    avcd_c64_ctx_t *ctx;
    if (!d || !d->obj) {
        return;
    }
    ctx = (avcd_c64_ctx_t *)d->obj;
    if (ctx->cold_y != NULL) {
#ifdef _TMS320C6X
        cache_inv_range(ctx->cold_y, ctx->cold_y_bytes);
        cache_inv_range(ctx->cold_uv, ctx->cold_uv_bytes);
#endif
        ctx->cold_y = NULL;
    }
}

void avcd_c64avc_set_scratch(avcd_t *d, void *l2_scratch, uint32_t l2_scratch_bytes)
{
    avcd_c64_ctx_t *ctx;
    if (!d || !d->obj) {
        return;
    }
    ctx = (avcd_c64_ctx_t *)d->obj;
    c64avc_set_scratch(ctx->dec, l2_scratch, l2_scratch_bytes);
}

uint32_t avcd_create(avcd_t *d, avcd_alloc_fn fa, avcd_free_fn ff, void *mem_ctx, int display_order)
{
    avcd_c64_ctx_t *ctx;
    c64avc_cfg_t cfg;
    void *l2_state;
    void *sdram;
    c64avc_dec_t *dec;

    d->obj = 0;
    d->display_order = display_order;
    d->flushing = 0;
    d->chg_prev_buf = -1;

    if (!fa) {
        return 0x80000001u;
    }

    ctx = (avcd_c64_ctx_t *)fa(mem_ctx, 16, (int32_t)sizeof(avcd_c64_ctx_t));
    if (!ctx) {
        return 0x80000002u;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->fa = fa;
    ctx->ff = ff;
    ctx->mem_ctx = mem_ctx;

    /* Allocate persistent state in vdd's L2 State pool (0xfe00) via AVC_POOL_HINT_INTERNAL */
    l2_state = fa(mem_ctx, 128 | AVC_POOL_HINT_INTERNAL, (int32_t)C64AVC_L2STATE_MIN);
    if (!l2_state) {
        if (ff) ff(mem_ctx, ctx);
        return 0x80000003u;
    }
    sdram = fa(mem_ctx, 128, (int32_t)C64AVC_AVCD_SDRAM_BYTES);
    if (!sdram) {
        if (ff) {
            ff(mem_ctx, l2_state);
            ff(mem_ctx, ctx);
        }
        return 0x80000004u;
    }
#ifdef _TMS320C6X
    /* Drop any dirty L2/L1D lines left in the SDRAM arena before QDMA writes DPB planes */
    cache_inv_range(sdram, C64AVC_AVCD_SDRAM_BYTES);
#endif

    memset(&cfg, 0, sizeof(cfg));
    cfg.l2_state = l2_state;
    cfg.l2_state_bytes = C64AVC_L2STATE_MIN;
    cfg.l2_scratch = 0;
    cfg.l2_scratch_bytes = 0;
    cfg.sdram = sdram;
    cfg.sdram_bytes = C64AVC_AVCD_SDRAM_BYTES;
    cfg.yield_cb = yield_trampoline;
    cfg.yield_cb_user = ctx;

    dec = c64avc_init(&cfg);
    if (!dec) {
        if (ff) {
            ff(mem_ctx, sdram);
            ff(mem_ctx, l2_state);
            ff(mem_ctx, ctx);
        }
        return 0x80000005u;
    }

    ctx->dec = dec;
    ctx->l2_state = l2_state;
    ctx->sdram = sdram;
    d->obj = ctx;
    return 0;
}

uint32_t avcd_delete(avcd_t *d)
{
    avcd_c64_ctx_t *ctx;
    if (!d || !d->obj) {
        return 0;
    }
    ctx = (avcd_c64_ctx_t *)d->obj;
    if (ctx->ff) {
        if (ctx->l2_scr_owned) ctx->ff(ctx->mem_ctx, ctx->l2_scr_owned);
        if (ctx->sdram) ctx->ff(ctx->mem_ctx, ctx->sdram);
        if (ctx->l2_state) ctx->ff(ctx->mem_ctx, ctx->l2_state);
        ctx->ff(ctx->mem_ctx, ctx);
    }
    d->obj = 0;
    return 0;
}

uint32_t avcd_decode(avcd_t *d, const uint8_t *buf, uint32_t len, uint32_t ts,
                     uint8_t *planes[3], const uint32_t plane_size[3], avcd_out_t *out)
{
    avcd_c64_ctx_t *ctx;
    c64avc_frame_t frame;
    c64avc_sps_info_t sps;
    int rc;

    memset(out, 0, sizeof(*out));
    if (!d || !d->obj) {
        out->error_code = 0x80000001u;
        return 1;
    }
    ctx = (avcd_c64_ctx_t *)d->obj;

    /* Flush mode (decode-order decoder has 0 buffered display frames) */
    if (d->flushing && (!buf || len == 0u)) {
        return 0;
    }
    if (!buf || len == 0u) {
        return 0;
    }

    ctx->out_serial = 0u;       /* (only a call that returns a picture names one) */
    memset(&frame, 0, sizeof(frame));
    rc = c64avc_decode_annexb(ctx->dec, buf, len, ts, &frame);

    out->bytes_consumed = len;
    c64avc_get_sps(ctx->dec, &sps);
    if (sps.valid) {
        ctx->have_sps = 1;
        out->pic_wd = sps.disp_width;
        out->pic_ht = sps.disp_height;
    }

    if (frame.valid) {
        /* QDMA wrote DPB SDRAM directly: invalidate L2+L1D before any CPU reader (rgbout / avcd_copy_out): now,
         * or with lazy_inv when one asks (a picture never read through the cache: the one before it is dropped
         * here unread, which is right: its lines were not loaded) */
        ctx->out_serial = frame.serial;
        ctx->cold_y = frame.y;
        ctx->cold_uv = frame.uv;
        ctx->cold_y_bytes = frame.height * frame.y_stride;
        ctx->cold_uv_bytes = (frame.height >> 1) * frame.uv_stride;
        if (!ctx->lazy_inv || (planes != NULL && plane_size != NULL)) {
            avcd_c64avc_src_cpu(d);
        }
        out->frame_decoded = 1u;
        out->output_present = 1u;
        out->pic_type = (uint32_t)frame.pic_type;
        out->pic_wd = frame.width;
        out->pic_ht = frame.height;
        out->y_wd = frame.width;
        out->y_ht = frame.height;
        out->uv_wd = frame.width >> 1;
        out->uv_ht = frame.height >> 1;
        out->disp_buf_id = (uint32_t)frame.dpb_slot;
        out->ts = frame.ts;
        out->src_y = frame.y;
        out->src_uv = frame.uv;
        out->src_y_strd = frame.y_stride;
        out->src_uv_strd = frame.uv_stride;

        if (planes != NULL && plane_size != NULL) {
            uint32_t y_strd = frame.width;
            uint32_t uv_strd = frame.width >> 1;
            out->y = planes[0];
            out->u = planes[1];
            out->v = planes[2];
            out->y_strd = y_strd;
            out->uv_strd = uv_strd;
            if (planes[0] && planes[1] && planes[2] &&
                plane_size[0] >= y_strd * frame.height &&
                plane_size[1] >= uv_strd * (frame.height >> 1) &&
                plane_size[2] >= uv_strd * (frame.height >> 1)) {
                avcd_copy_out(out, planes[0], planes[1], planes[2], y_strd, uv_strd, frame.width, frame.height);
            }
        }
    }

    if (rc < 0) {
        out->error_code = (uint32_t)(-rc);
        if (rc == C64AVC_ERR_UNSUPPORTED) {
            out->error_code |= 0x200u; /* unsupported feature bit */
        }
        return 1;
    }
    return 0;
}

uint32_t avcd_flush(avcd_t *d)
{
    if (!d || !d->obj) {
        return 0;
    }
    d->flushing = 1;
    return 0;
}

uint32_t avcd_reset(avcd_t *d)
{
    avcd_c64_ctx_t *ctx;
    if (!d || !d->obj) {
        return 0;
    }
    ctx = (avcd_c64_ctx_t *)d->obj;
    c64avc_reset(ctx->dec, 0);
    ctx->have_sps = 0;
    d->flushing = 0;
    d->chg_prev_buf = -1;
    return 0;
}

uint32_t avcd_version(avcd_t *d, char *buf, uint32_t len)
{
    const char *v = c64avc_version();
    uint32_t n;
    (void)d;
    if (!buf || len == 0u) {
        return 0;
    }
    n = (uint32_t)strlen(v);
    if (n >= len) {
        n = len - 1u;
    }
    memcpy(buf, v, n);
    buf[n] = '\0';
    return 0;
}

void avcd_copy_out(const avcd_out_t *out, uint8_t *y, uint8_t *cb, uint8_t *cr, uint32_t y_pitch,
                   uint32_t c_pitch, uint32_t max_w, uint32_t max_h)
{
    uint32_t w = out->y_wd < max_w ? out->y_wd : max_w;
    uint32_t h = out->y_ht < max_h ? out->y_ht : max_h;
    uint32_t r, x, cw, ch;

    w &= ~1u;
    h &= ~1u;
    if (!out->src_y || !out->src_uv || w == 0u || h == 0u) {
        return;
    }
    for (r = 0u; r < h; r++) {
        memcpy(y + r * y_pitch, out->src_y + r * out->src_y_strd, w);
    }
    cw = w >> 1;
    ch = h >> 1;
    for (r = 0u; r < ch; r++) {
        const uint8_t *s = out->src_uv + r * out->src_uv_strd;
        uint8_t *du = cb + r * c_pitch;
        uint8_t *dv = cr + r * c_pitch;
#ifdef _TMS320C6X
        for (x = 0u; x + 4u <= cw; x += 4u) {
            long long uv = _mem8_const(s + x * 2u);
            unsigned lo = _loll(uv);
            unsigned hi = _hill(uv);
            _mem4(du + x) = _packl4(hi, lo);
            _mem4(dv + x) = _packh4(hi, lo);
        }
        for (; x < cw; x++) {
            du[x] = s[x * 2u];
            dv[x] = s[x * 2u + 1u];
        }
#else
        for (x = 0u; x < cw; x++) {
            du[x] = s[x * 2u];
            dv[x] = s[x * 2u + 1u];
        }
#endif
    }
}

void avcd_sps_info(avcd_t *d, avcd_sps_t *sps)
{
    avcd_c64_ctx_t *ctx;
    c64avc_sps_info_t q;

    memset(sps, 0, sizeof(*sps));
    if (!d || !d->obj) {
        return;
    }
    ctx = (avcd_c64_ctx_t *)d->obj;
    c64avc_get_sps(ctx->dec, &q);
    if (!q.valid) {
        return;
    }
    sps->valid = 1;
    sps->profile_idc = q.profile_idc;
    sps->level_idc = q.level_idc;
    sps->num_ref_frames = q.num_ref_frames;
    sps->width_mbs = q.width_mbs;
    sps->height_mbs = q.height_mbs;
    sps->reorder_known = 0;
    sps->num_reorder_frames = 0;
    sps->vui_present = q.vui_present;
    sps->video_format = q.video_format;
    sps->full_range = q.full_range;
    sps->matrix_coeffs = q.matrix_coeffs;
}

void *avcd_codec(avcd_t *d)
{
    return d && d->obj ? ((avcd_c64_ctx_t *)d->obj)->dec : 0;
}

int avcd_initialized(avcd_t *d)
{
    return d && d->obj && ((avcd_c64_ctx_t *)d->obj)->have_sps;
}

uint32_t avcd_set_display_order(avcd_t *d, int display_order)
{
    /* c64avc is strictly decode-order (I+P progressive, 0 B-frames) */
    d->display_order = display_order ? 0 : 0;
    return 0;
}

void avcd_chg_arm(avcd_t *d, uint8_t *rows, uint32_t n)
{
    avcd_c64_ctx_t *ctx;
    if (!d || !d->obj) {
        return;
    }
    ctx = (avcd_c64_ctx_t *)d->obj;
    ctx->chg_rows = rows;
    ctx->chg_rows_cap = n;
    c64avc_set_chg_rows(ctx->dec, rows, n, (int)d->chg_prev_buf);
}

void avcd_chg_take(avcd_t *d, int *full)
{
    avcd_c64_ctx_t *ctx;
    int cur_slot = -1;
    if (!d || !d->obj) {
        *full = 1;
        return;
    }
    ctx = (avcd_c64_ctx_t *)d->obj;
    *full = c64avc_take_chg_full(ctx->dec, &cur_slot);
    d->chg_prev_buf = (int32_t)cur_slot;
}

void avcd_chg_forget(avcd_t *d)
{
    if (d) {
        d->chg_prev_buf = -1;
    }
}

