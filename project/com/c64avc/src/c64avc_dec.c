/*
 * c64avc_dec.c: Top-level H.264 decoder API, MB-row pipeline, L2 flush, and Annex-B wrapper.
 * Strict C89 + <stdint.h> for TI CGT 7.4.24 (-mv6400 --gcc) and host gcc.
 */
#include <stddef.h>
#include <string.h>
#ifdef _TMS320C6X
#include <c6x.h>
#endif
#include "c64avc_internal.h"

#define C64AVC_MAGIC     0x43363441u /* 'C64A' */
#define DBK_FLAG_INTRA   0x01u
#define DBK_FLAG_8X8DCT  0x02u
#define DBK_FLAG_UNIFORM 0x04u

/* Compile-time layout assertions to guarantee DM642 L2 SRAM budgets */
typedef char c64avc_chk_l2state[(sizeof(c64avc_dec_t) <= C64AVC_L2STATE_MIN) ? 1 : -1];
typedef char c64avc_chk_l2scr[(sizeof(c64avc_l2scr_t) <= C64AVC_L2SCR_MIN) ? 1 : -1];
typedef char c64avc_chk_mbnb[(sizeof(c64avc_mb_nb_t) == 48u &&
                              offsetof(c64avc_mb_nb_t, ref_l0) == 16u &&
                              offsetof(c64avc_mb_nb_t, dpb_slot) == 20u &&
                              offsetof(c64avc_mb_nb_t, mvd_abs) == 24u &&
                              offsetof(c64avc_mb_nb_t, intra_mode) == 32u &&
                              offsetof(c64avc_mb_nb_t, cbf_y_edge) == 36u &&
                              offsetof(c64avc_mb_nb_t, flags) == 40u &&
                              offsetof(c64avc_mb_nb_t, slice_id) == 44u) ? 1 : -1];

/* Compile-time layout assertions for c64avc_dec_c64x.asm (32-bit C64x ABI) */
#ifdef _TMS320C6X
typedef char c64avc_chk_dec_asm[(offsetof(c64avc_dec_t, left_mb) == 14084u &&
                                 offsetof(c64avc_dec_t, cur_slice_id) == 14186u &&
                                 offsetof(c64avc_dec_t, mbs_decoded) == 14188u &&
                                 offsetof(c64avc_dec_t, cabac) == 14196u &&
                                 offsetof(c64avc_dec_t, sh) == 14996u &&
                                 offsetof(c64avc_dec_t, scr) == 15552u &&
                                 offsetof(c64avc_dec_t, yield_cb) == 15584u &&
                                 offsetof(c64avc_dec_t, chg_rows) == 15636u &&
                                 offsetof(c64avc_dec_t, chg_rows_cap) == 15640u &&
                                 offsetof(c64avc_dec_t, chg_prev_slot) == 15644u &&
                                 offsetof(c64avc_dec_t, chg_full) == 15645u &&
                                 offsetof(c64avc_cabac_t, ptr) == 12u &&
                                 offsetof(c64avc_cabac_t, end) == 16u &&
                                 offsetof(c64avc_cabac_t, overflow) == 37u &&
                                 offsetof(c64avc_slice_hdr_t, first_mb_in_slice) == 0u &&
                                 offsetof(c64avc_slice_hdr_t, slice_type) == 2u &&
                                 offsetof(c64avc_slice_hdr_t, wp_active) == 346u &&
                                 offsetof(c64avc_sps_t, mb_w) == 86u &&
                                 offsetof(c64avc_sps_t, mb_h) == 88u &&
                                 offsetof(c64avc_sps_t, crop_top) == 98u &&
                                 offsetof(c64avc_l2scr_t, bs_buf) == 36352u &&
                                 offsetof(c64avc_l2scr_t, row_dbk) == 44544u &&
                                 offsetof(c64avc_l2scr_t, mb) == 51584u &&
                                 offsetof(c64avc_l2scr_t, next_top) == 56368u &&
                                 sizeof(c64avc_mb_t) == 988u &&
                                 sizeof(c64avc_mc_job_t) == 72u &&
                                 sizeof(c64avc_row_dbk_mb_t) == 88u &&
                                 offsetof(c64avc_row_dbk_mb_t, dpb_slot) == 64u &&
                                 offsetof(c64avc_row_dbk_mb_t, nz_y) == 80u &&
                                 offsetof(c64avc_row_dbk_mb_t, is_intra) == 82u &&
                                 offsetof(c64avc_row_dbk_mb_t, qp_y) == 83u &&
                                 offsetof(c64avc_row_dbk_mb_t, qp_cb) == 84u &&
                                 offsetof(c64avc_row_dbk_mb_t, qp_cr) == 85u &&
                                 offsetof(c64avc_row_dbk_mb_t, slice_id) == 86u) ? 1 : -1];
typedef char c64avc_chk_mb_asm[(offsetof(c64avc_mb_t, mb_type) == 6u &&
                                offsetof(c64avc_mb_t, chroma_pred_mode) == 12u &&
                                offsetof(c64avc_mb_t, transform_8x8) == 13u &&
                                offsetof(c64avc_mb_t, cbp_luma) == 14u &&
                                offsetof(c64avc_mb_t, cbp_chroma) == 15u &&
                                offsetof(c64avc_mb_t, qp_y) == 16u &&
                                offsetof(c64avc_mb_t, qp_cb) == 17u &&
                                offsetof(c64avc_mb_t, qp_cr) == 18u &&
                                offsetof(c64avc_mb_t, intra4x4_mode) == 19u &&
                                offsetof(c64avc_mb_t, mv_l0) == 36u &&
                                offsetof(c64avc_mb_t, ref_l0) == 100u &&
                                offsetof(c64avc_mb_t, dpb_slot) == 116u &&
                                offsetof(c64avc_mb_t, mvd_abs) == 132u &&
                                offsetof(c64avc_mb_t, cbf_y) == 164u &&
                                offsetof(c64avc_mb_t, nz_y) == 166u &&
                                offsetof(c64avc_mb_t, cbf_cb) == 168u &&
                                offsetof(c64avc_mb_t, cbf_cr) == 169u &&
                                offsetof(c64avc_mb_t, cbf_dc) == 170u &&
                                offsetof(c64avc_pps_t, chroma_qp_index_offset) == 10u &&
                                offsetof(c64avc_pps_t, second_chroma_qp_index_offset) == 11u) ? 1 : -1];
#endif

#ifdef _TMS320C6X
extern C64_HOT void c64avc_dec_update_mb_state_c64x(c64avc_dec_t *dec, const c64avc_mb_t *mb,
                                                    const c64avc_pps_t *pps, uint32_t mb_x);
extern void c64avc_copy_l2_aligned16_c64x(void *dst, const void *src, uint32_t bytes);
extern void c64avc_copy_fwd_c64x(void *dst, const void *src, uint32_t bytes);
#endif

/* Fast L2-to-L2 8-byte copy (bytes must be multiple of 16) */
C64_INLINE void dec_copy_l2_aligned16(void *C64_RESTRICT dst, const void *C64_RESTRICT src, uint32_t bytes)
{
#ifdef _TMS320C6X
    c64avc_copy_l2_aligned16_c64x(dst, src, bytes);
#else
    memcpy(dst, src, bytes);
#endif
}

/* Fill 32 bytes with a replicated 32-bit word */
C64_INLINE void dec_fill32_w(uint8_t *C64_RESTRICT dst, uint32_t w)
{
#ifdef _TMS320C6X
    long long d = _itoll(w, w);
    _mem8(dst)      = d;
    _mem8(dst + 8)  = d;
    _mem8(dst + 16) = d;
    _mem8(dst + 24) = d;
#else
    uint32_t k;
    for (k = 0u; k < 32u; k += 4u) {
        memcpy(dst + k, &w, 4u);
    }
#endif
}

C64_INLINE int dec_clip3(int x, int lo, int hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

const char *c64avc_version(void)
{
    return "c64avc-0.1.0";
}

c64avc_dec_t *c64avc_init(const c64avc_cfg_t *cfg)
{
    c64avc_dec_t *dec;

    if (cfg == NULL || cfg->l2_state == NULL || cfg->sdram == NULL) {
        return NULL;
    }
    if (cfg->l2_state_bytes < (uint32_t)sizeof(c64avc_dec_t)) {
        return NULL;
    }
    if (cfg->sdram_bytes < C64AVC_SDRAM_MIN) {
        return NULL;
    }
    if (cfg->l2_scratch != NULL && cfg->l2_scratch_bytes < (uint32_t)sizeof(c64avc_l2scr_t)) {
        return NULL;
    }

    dec = (c64avc_dec_t *)cfg->l2_state;
    memset(dec, 0, sizeof(*dec));

    dec->magic = C64AVC_MAGIC;
    dec->scr = (c64avc_l2scr_t *)cfg->l2_scratch;
    dec->scr_bytes = cfg->l2_scratch_bytes;
    dec->sdram = (uint8_t *)cfg->sdram;
    dec->sdram_bytes = cfg->sdram_bytes;
    dec->row_cb = cfg->row_cb;
    dec->row_cb_user = cfg->row_cb_user;
    dec->yield_cb = cfg->yield_cb;
    dec->yield_cb_user = cfg->yield_cb_user;
    dec->active_sps = -1;
    dec->active_pps = -1;
    dec->flat_scaling = 1u;
    dec->chg_prev_slot = -1;
    dec->chg_full = 1u;

    c64avc_dpb_init(dec);

    if (dec->sps == NULL || dec->pps == NULL || dec->rbsp_buf == NULL || dec->rbsp_cap == 0u) {
        dec->magic = 0u;
        return NULL;
    }

    if (dec->scr != NULL) {
        c64avc_qdma_init(dec->scr);
    }

    return dec;
}

void c64avc_set_scratch(c64avc_dec_t *dec, void *l2_scratch, uint32_t l2_scratch_bytes)
{
    if (dec == NULL || dec->magic != C64AVC_MAGIC) {
        return;
    }
    dec->scr = (c64avc_l2scr_t *)l2_scratch;
    dec->scr_bytes = l2_scratch_bytes;
    if (dec->scr != NULL && l2_scratch_bytes >= (uint32_t)sizeof(c64avc_l2scr_t)) {
        c64avc_qdma_init(dec->scr);
    }
}

void c64avc_set_callbacks(c64avc_dec_t *dec, c64avc_row_cb row_cb, void *row_cb_user,
                          c64avc_yield_cb yield_cb, void *yield_cb_user)
{
    if (dec == NULL || dec->magic != C64AVC_MAGIC) {
        return;
    }
    dec->row_cb = row_cb;
    dec->row_cb_user = row_cb_user;
    dec->yield_cb = yield_cb;
    dec->yield_cb_user = yield_cb_user;
}

/* What a row_cb may overwrite (c64avc.h). MAIN is row_dbk + mb + mc_tmp: the row's deblock metadata is used up
 * by c64avc_deblock_mb_row(), the MB batch is flushed at the end of a row and every MB is reset when it is
 * parsed, mc_tmp lives within one MC call. REF is ref_buf: no fetch is outstanding at the end of a row, and the
 * pad strips are built in it after the callback. Anything that makes one of these live across the callback has
 * to move the area and tell the users of c64avc_row_scratch() (the shim's row conversion). */
#define ROW_SCRATCH_MAIN_BYTES (offsetof(c64avc_l2scr_t, qdma_marker_src) - offsetof(c64avc_l2scr_t, row_dbk))
typedef char c64avc_chk_row_scratch[(ROW_SCRATCH_MAIN_BYTES >= 11760u &&
                                     (offsetof(c64avc_l2scr_t, row_dbk) & 7u) == 0u &&
                                     (offsetof(c64avc_l2scr_t, ref_buf) & 7u) == 0u &&
                                     sizeof(((c64avc_l2scr_t *)0)->ref_buf) == 5632u) ? 1 : -1];

uint32_t c64avc_pic_serial(const c64avc_dec_t *dec)
{
    return (dec != NULL && dec->magic == C64AVC_MAGIC) ? dec->pic_serial : 0u;
}

uint8_t *c64avc_row_scratch(c64avc_dec_t *dec, uint32_t which, uint32_t *bytes)
{
    c64avc_l2scr_t *scr;
    if (dec == NULL || dec->magic != C64AVC_MAGIC || dec->scr == NULL || bytes == NULL) {
        return NULL;
    }
    scr = dec->scr;
    if (which == C64AVC_ROW_SCRATCH_MAIN) {
        *bytes = (uint32_t)ROW_SCRATCH_MAIN_BYTES;
        return (uint8_t *)scr->row_dbk;
    }
    if (which == C64AVC_ROW_SCRATCH_REF) {
        *bytes = (uint32_t)sizeof(scr->ref_buf);
        return scr->ref_buf[0];
    }
    return NULL;
}

void c64avc_set_chg_rows(c64avc_dec_t *dec, uint8_t *rows, uint32_t rows_cap, int prev_slot)
{
    if (dec == NULL || dec->magic != C64AVC_MAGIC) {
        return;
    }
    dec->chg_rows = rows;
    dec->chg_rows_cap = rows_cap;
    dec->chg_prev_slot = (int8_t)prev_slot;
}

int c64avc_take_chg_full(c64avc_dec_t *dec, int *out_cur_slot)
{
    int full = 1;
    if (dec == NULL || dec->magic != C64AVC_MAGIC) {
        if (out_cur_slot != NULL) *out_cur_slot = -1;
        return 1;
    }
    full = (dec->chg_full != 0u || dec->chg_prev_slot < 0) ? 1 : 0;
    if (out_cur_slot != NULL) {
        *out_cur_slot = (int)dec->dpb.cur_slot;
    }
    dec->chg_full = 0u;
    return full;
}

int c64avc_get_early(const c64avc_dec_t *dec, uint8_t **y, uint8_t **uv,
                     uint32_t *y_stride, uint32_t *uv_stride,
                     uint32_t *width, uint32_t *height, uint32_t *mb_rows_done)
{
    const c64avc_sps_t *sps;
    const c64avc_dpb_pic_t *pic;

    if (dec == NULL || dec->magic != C64AVC_MAGIC || !dec->pic_active || dec->active_sps < 0) {
        return 0;
    }
    sps = &dec->sps[dec->active_sps];
    if (!sps->valid || sps->crop_top != 0u || sps->crop_left != 0u) {
        return 0;
    }
    pic = &dec->dpb.pics[dec->dpb.cur_slot];
    if (pic->y == NULL || pic->uv == NULL) {
        return 0;
    }
    if (y) *y = pic->y;
    if (uv) *uv = pic->uv;
    if (y_stride) *y_stride = C64AVC_DPB_STRIDE_Y;
    if (uv_stride) *uv_stride = C64AVC_DPB_STRIDE_UV;
    if (width) *width = (uint32_t)sps->mb_w * 16u - (uint32_t)sps->crop_left - (uint32_t)sps->crop_right;
    if (height) *height = (uint32_t)sps->mb_h * 16u - (uint32_t)sps->crop_top - (uint32_t)sps->crop_bottom;
    if (mb_rows_done) *mb_rows_done = (uint32_t)dec->cur_mb_y_done;
    return 1;
}

void c64avc_reset(c64avc_dec_t *dec, int keep_params)
{
    if (dec == NULL || dec->magic != C64AVC_MAGIC) {
        return;
    }

    c64avc_dpb_reset(dec);
    dec->pic_active = 0u;
    dec->mbs_decoded = 0u;
    dec->cur_mb_y_done = 0u;
    dec->cur_slice_id = 0u;
    dec->last_mb_qp_delta_nz = 0u;
    dec->cur_qp_y = 0;
    dec->chg_prev_slot = -1;
    dec->chg_full = 1u;
    memset(&dec->sh, 0, sizeof(dec->sh));
    memset(dec->top_mb, 0, sizeof(dec->top_mb));
    memset(&dec->left_mb, 0, sizeof(dec->left_mb));
    memset(&dec->tl_mb, 0, sizeof(dec->tl_mb));
    if (dec->scr != NULL) {
        memset(dec->scr->next_top, 0, sizeof(dec->scr->next_top));
    }

    if (!keep_params) {
        if (dec->sps != NULL) {
            memset(dec->sps, 0, C64AVC_MAX_SPS * sizeof(c64avc_sps_t));
        }
        if (dec->pps != NULL) {
            memset(dec->pps, 0, C64AVC_MAX_PPS * sizeof(c64avc_pps_t));
        }
        dec->active_sps = -1;
        dec->active_pps = -1;
        dec->cur_mb_w = 0u;
        dec->cur_mb_h = 0u;
        dec->cur_cip = 0u;
        dec->flat_scaling = 1u;
    }
}

void c64avc_get_sps(const c64avc_dec_t *dec, c64avc_sps_info_t *info)
{
    const c64avc_sps_t *sps = NULL;
    uint32_t full_w, full_h;
    uint32_t cl, cr, ct, cb;
    int i;

    if (info == NULL) {
        return;
    }
    memset(info, 0, sizeof(*info));

    if (dec == NULL || dec->magic != C64AVC_MAGIC) {
        return;
    }

    if (dec->active_sps >= 0 && dec->active_sps < C64AVC_MAX_SPS &&
        dec->sps[dec->active_sps].valid) {
        sps = &dec->sps[dec->active_sps];
    } else {
        for (i = 0; i < C64AVC_MAX_SPS; i++) {
            if (dec->sps[i].valid) {
                sps = &dec->sps[i];
                break;
            }
        }
    }

    if (sps == NULL) {
        return;
    }

    full_w = (uint32_t)sps->mb_w * 16u;
    full_h = (uint32_t)sps->mb_h * 16u;
    cl = sps->frame_cropping ? (uint32_t)sps->crop_left   : 0u;
    cr = sps->frame_cropping ? (uint32_t)sps->crop_right  : 0u;
    ct = sps->frame_cropping ? (uint32_t)sps->crop_top    : 0u;
    cb = sps->frame_cropping ? (uint32_t)sps->crop_bottom : 0u;
    if (cl + cr >= full_w) { cl = 0u; cr = 0u; }
    if (ct + cb >= full_h) { ct = 0u; cb = 0u; }

    info->valid = 1;
    info->profile_idc = (uint32_t)sps->profile_idc;
    info->level_idc = (uint32_t)sps->level_idc;
    info->num_ref_frames = (uint32_t)sps->max_num_ref_frames;
    info->width_mbs = (uint32_t)sps->mb_w;
    info->height_mbs = (uint32_t)sps->mb_h;
    info->crop_left = cl;
    info->crop_right = cr;
    info->crop_top = ct;
    info->crop_bottom = cb;
    info->disp_width = full_w - cl - cr;
    info->disp_height = full_h - ct - cb;
    info->vui_present = (int)sps->vui_present;
    info->video_format = (uint32_t)sps->video_format;
    info->full_range = (uint32_t)sps->full_range;
    info->matrix_coeffs = (uint32_t)sps->matrix_coeffs;
}

/* Record neighbor edge state (left_mb, scr->next_top[mb_x]) and row_dbk[mb_x] after MB decode */
#ifdef _TMS320C6X
#define dec_update_mb_state c64avc_dec_update_mb_state_c64x
#else
static C64_HOT void dec_update_mb_state(c64avc_dec_t *dec, const c64avc_mb_t *mb,
                                        const c64avc_pps_t *pps, uint32_t mb_x)
{
    c64avc_mb_nb_t *left = &dec->left_mb;
    c64avc_mb_nb_t *ntop = &dec->scr->next_top[mb_x];
    c64avc_row_dbk_mb_t *dbk = &dec->scr->row_dbk[mb_x];
    uint8_t mb_type = mb->mb_type;
    int is_intra;
    int is_nxn;
    uint16_t nz_y;
    uint8_t flags;
    uint8_t cbp;
    uint8_t qp_y, qp_cb, qp_cr;
    uint8_t l_cbf_y, l_nz_y, t_cbf_y, t_nz_y;

#ifdef _TMS320C6X
    /* Ultra-fast path for P_Skip (single replicated MV/slot, zero coeffs/mvd/cbp) */
    if (mb_type == MB_P_SKIP) {
        uint32_t mv_w = _mem4_const(&mb->mv_l0[0]);
        long long mv_ll = _itoll(mv_w, mv_w);
        uint32_t slot_w = (uint32_t)(uint8_t)mb->dpb_slot[0] * 0x01010101u;
        long long rs_ll = _itoll(slot_w, 0u);
        long long slot_ll = _itoll(slot_w, slot_w);
        long long z0 = 0;
        uint32_t w40 = (uint32_t)MBF_SKIP | ((uint32_t)mb->qp_y << 16) | ((uint32_t)mb->qp_cb << 24);
        uint32_t w44 = (uint32_t)dec->cur_slice_id;

        _mem8(&left->mv_l0[0]) = mv_ll; _mem8(&left->mv_l0[2]) = mv_ll;
        _mem8(&left->ref_l0[0]) = rs_ll;
        _mem8(&left->mvd_abs[0]) = z0;
        _mem4(&left->intra_mode[0]) = 0x02020202u;
        _mem4(&left->cbf_y_edge) = 0u;
        _mem4(&left->flags) = w40;
        _mem4(&left->slice_id) = w44;

        _mem8(&ntop->mv_l0[0]) = mv_ll; _mem8(&ntop->mv_l0[2]) = mv_ll;
        _mem8(&ntop->ref_l0[0]) = rs_ll;
        _mem8(&ntop->mvd_abs[0]) = z0;
        _mem4(&ntop->intra_mode[0]) = 0x02020202u;
        _mem4(&ntop->cbf_y_edge) = 0u;
        _mem4(&ntop->flags) = w40;
        _mem4(&ntop->slice_id) = w44;

        _mem8(&dbk->mv_l0[0])  = mv_ll; _mem8(&dbk->mv_l0[2])  = mv_ll;
        _mem8(&dbk->mv_l0[4])  = mv_ll; _mem8(&dbk->mv_l0[6])  = mv_ll;
        _mem8(&dbk->mv_l0[8])  = mv_ll; _mem8(&dbk->mv_l0[10]) = mv_ll;
        _mem8(&dbk->mv_l0[12]) = mv_ll; _mem8(&dbk->mv_l0[14]) = mv_ll;
        _mem8(&dbk->dpb_slot[0]) = slot_ll;
        _mem8(&dbk->dpb_slot[8]) = slot_ll;
        dbk->nz_y = 0u;
        dbk->is_intra = DBK_FLAG_UNIFORM;
        dbk->qp_y = mb->qp_y;
        dbk->qp_cb = mb->qp_cb;
        dbk->qp_cr = mb->qp_cr;
        dbk->slice_id = dec->cur_slice_id;
        return;
    }
#endif

    is_intra = (mb_type <= MB_I_PCM) ? 1 : 0;
    is_nxn = (mb_type == MB_I_4x4 || mb_type == MB_I_8x8) ? 1 : 0;
    nz_y = mb->nz_y;
    flags = 0u;

    /* For 8x8 transform, any non-zero coeff in an 8x8 block marks all four 4x4 sub-blocks for bS=2 */
    if (mb->transform_8x8) {
        if (nz_y & 0x0033u) nz_y |= 0x0033u;
        if (nz_y & 0x00CCu) nz_y |= 0x00CCu;
        if (nz_y & 0x3300u) nz_y |= 0x3300u;
        if (nz_y & 0xCC00u) nz_y |= 0xCC00u;
    }

    if (mb_type == MB_P_SKIP) flags |= MBF_SKIP;
    if (is_intra) flags |= MBF_INTRA;
    if (is_nxn) flags |= MBF_INTRA_NXN;
    if (mb_type == MB_I_PCM) flags |= MBF_I_PCM;
    if (is_intra && mb_type != MB_I_PCM && mb->chroma_pred_mode != 0u) flags |= MBF_CHROMA_NZ;
    if (mb->transform_8x8) flags |= MBF_8X8_DCT;

    if (mb_type == MB_I_PCM) {
        cbp = 0x2Fu;
        qp_y = 0u;
        qp_cb = c64avc_chroma_qp[dec_clip3((int)pps->chroma_qp_index_offset, 0, 51)];
        qp_cr = c64avc_chroma_qp[dec_clip3((int)pps->second_chroma_qp_index_offset, 0, 51)];
    } else {
        cbp = (uint8_t)((mb->cbp_luma & 0x0Fu) | ((mb->cbp_chroma & 0x03u) << 4));
        qp_y = mb->qp_y;
        qp_cb = mb->qp_cb;
        qp_cr = mb->qp_cr;
    }

    /* Pack right-edge bits (3, 7, 11, 15) and bottom-edge bits (12, 13, 14, 15) */
    l_cbf_y = (uint8_t)(((((uint32_t)mb->cbf_y >> 3) & 0x1111u) * 0x1248u) >> 12) & 0x0Fu;
    l_nz_y  = (uint8_t)(((((uint32_t)nz_y      >> 3) & 0x1111u) * 0x1248u) >> 12) & 0x0Fu;
    t_cbf_y = (uint8_t)((mb->cbf_y >> 12) & 0x0Fu);
    t_nz_y  = (uint8_t)((nz_y      >> 12) & 0x0Fu);

#ifdef _TMS320C6X
    if (mb_type == MB_P_16x16) {
        uint32_t mv_w = _mem4_const(&mb->mv_l0[0]);
        long long mv_ll = _itoll(mv_w, mv_w);
        uint32_t ref_w = (uint32_t)(uint8_t)mb->ref_l0[0] * 0x01010101u;
        uint32_t slot_w = (uint32_t)(uint8_t)mb->dpb_slot[0] * 0x01010101u;
        long long rs_ll = _itoll(slot_w, ref_w);
        long long slot_ll = _itoll(slot_w, slot_w);
        uint32_t mvd_h = (uint32_t)mb->mvd_abs[0][0] | ((uint32_t)mb->mvd_abs[0][1] << 8);
        uint32_t mvd_w = mvd_h | (mvd_h << 16);
        long long mvd_ll = _itoll(mvd_w, mvd_w);

        _mem8(&left->mv_l0[0]) = mv_ll; _mem8(&left->mv_l0[2]) = mv_ll;
        _mem8(&left->ref_l0[0]) = rs_ll;
        _mem8(&left->mvd_abs[0]) = mvd_ll;
        _mem4(&left->intra_mode[0]) = 0x02020202u;

        _mem8(&ntop->mv_l0[0]) = mv_ll; _mem8(&ntop->mv_l0[2]) = mv_ll;
        _mem8(&ntop->ref_l0[0]) = rs_ll;
        _mem8(&ntop->mvd_abs[0]) = mvd_ll;
        _mem4(&ntop->intra_mode[0]) = 0x02020202u;

        _mem8(&dbk->mv_l0[0])  = mv_ll; _mem8(&dbk->mv_l0[2])  = mv_ll;
        _mem8(&dbk->mv_l0[4])  = mv_ll; _mem8(&dbk->mv_l0[6])  = mv_ll;
        _mem8(&dbk->mv_l0[8])  = mv_ll; _mem8(&dbk->mv_l0[10]) = mv_ll;
        _mem8(&dbk->mv_l0[12]) = mv_ll; _mem8(&dbk->mv_l0[14]) = mv_ll;
        _mem8(&dbk->dpb_slot[0]) = slot_ll;
        _mem8(&dbk->dpb_slot[8]) = slot_ll;
    } else if (is_intra) {
        long long z0 = 0;
        long long fm1 = _itoll(0xffffffffu, 0xffffffffu);
        _mem8(&left->mv_l0[0]) = z0;
        _mem8(&left->mv_l0[2]) = z0;
        _mem8(&left->ref_l0[0]) = fm1; /* ref_l0[4] + dpb_slot[4] */
        _mem8(&left->mvd_abs[0]) = z0;

        _mem8(&ntop->mv_l0[0]) = z0;
        _mem8(&ntop->mv_l0[2]) = z0;
        _mem8(&ntop->ref_l0[0]) = fm1;
        _mem8(&ntop->mvd_abs[0]) = z0;

        _mem8(&dbk->mv_l0[0])  = z0; _mem8(&dbk->mv_l0[2])  = z0;
        _mem8(&dbk->mv_l0[4])  = z0; _mem8(&dbk->mv_l0[6])  = z0;
        _mem8(&dbk->mv_l0[8])  = z0; _mem8(&dbk->mv_l0[10]) = z0;
        _mem8(&dbk->mv_l0[12]) = z0; _mem8(&dbk->mv_l0[14]) = z0;
        _mem8(&dbk->dpb_slot[0]) = fm1;
        _mem8(&dbk->dpb_slot[8]) = fm1;
        if (is_nxn) {
            left->intra_mode[0] = mb->intra4x4_mode[3];
            left->intra_mode[1] = mb->intra4x4_mode[7];
            left->intra_mode[2] = mb->intra4x4_mode[11];
            left->intra_mode[3] = mb->intra4x4_mode[15];
            _mem4(&ntop->intra_mode[0]) = _mem4_const(&mb->intra4x4_mode[12]);
        } else {
            _mem4(&left->intra_mode[0]) = 0x02020202u;
            _mem4(&ntop->intra_mode[0]) = 0x02020202u;
        }
    } else {
        /* Left MB right column (4x4 indices 3, 7, 11, 15) */
        _mem4(&left->mv_l0[0]) = _mem4_const(&mb->mv_l0[3]);
        _mem4(&left->mv_l0[1]) = _mem4_const(&mb->mv_l0[7]);
        _mem4(&left->mv_l0[2]) = _mem4_const(&mb->mv_l0[11]);
        _mem4(&left->mv_l0[3]) = _mem4_const(&mb->mv_l0[15]);
        left->ref_l0[0] = mb->ref_l0[3];   left->ref_l0[1] = mb->ref_l0[7];
        left->ref_l0[2] = mb->ref_l0[11];  left->ref_l0[3] = mb->ref_l0[15];
        left->dpb_slot[0] = mb->dpb_slot[3];  left->dpb_slot[1] = mb->dpb_slot[7];
        left->dpb_slot[2] = mb->dpb_slot[11]; left->dpb_slot[3] = mb->dpb_slot[15];
        left->mvd_abs[0][0] = mb->mvd_abs[3][0];  left->mvd_abs[0][1] = mb->mvd_abs[3][1];
        left->mvd_abs[1][0] = mb->mvd_abs[7][0];  left->mvd_abs[1][1] = mb->mvd_abs[7][1];
        left->mvd_abs[2][0] = mb->mvd_abs[11][0]; left->mvd_abs[2][1] = mb->mvd_abs[11][1];
        left->mvd_abs[3][0] = mb->mvd_abs[15][0]; left->mvd_abs[3][1] = mb->mvd_abs[15][1];

        /* Bottom row (indices 12..15 are contiguous!) */
        _mem8(&ntop->mv_l0[0])   = _mem8_const(&mb->mv_l0[12]);
        _mem8(&ntop->mv_l0[2])   = _mem8_const(&mb->mv_l0[14]);
        _mem4(&ntop->ref_l0[0])  = _mem4_const(&mb->ref_l0[12]);
        _mem4(&ntop->dpb_slot[0])= _mem4_const(&mb->dpb_slot[12]);
        _mem8(&ntop->mvd_abs[0]) = _mem8_const(&mb->mvd_abs[12]);

        /* Row deblock metadata (64 B mv_l0 + 16 B dpb_slot) */
        _mem8(&dbk->mv_l0[0])  = _mem8_const(&mb->mv_l0[0]);
        _mem8(&dbk->mv_l0[2])  = _mem8_const(&mb->mv_l0[2]);
        _mem8(&dbk->mv_l0[4])  = _mem8_const(&mb->mv_l0[4]);
        _mem8(&dbk->mv_l0[6])  = _mem8_const(&mb->mv_l0[6]);
        _mem8(&dbk->mv_l0[8])  = _mem8_const(&mb->mv_l0[8]);
        _mem8(&dbk->mv_l0[10]) = _mem8_const(&mb->mv_l0[10]);
        _mem8(&dbk->mv_l0[12]) = _mem8_const(&mb->mv_l0[12]);
        _mem8(&dbk->mv_l0[14]) = _mem8_const(&mb->mv_l0[14]);
        _mem8(&dbk->dpb_slot[0]) = _mem8_const(&mb->dpb_slot[0]);
        _mem8(&dbk->dpb_slot[8]) = _mem8_const(&mb->dpb_slot[8]);
        _mem4(&left->intra_mode[0]) = 0x02020202u;
        _mem4(&ntop->intra_mode[0]) = 0x02020202u;
    }
    {
        uint32_t l_uv = (((uint32_t)(mb->cbf_cb >> 1) & 1u) << 0) |
                        (((uint32_t)(mb->cbf_cb >> 3) & 1u) << 1) |
                        (((uint32_t)(mb->cbf_cr >> 1) & 1u) << 2) |
                        (((uint32_t)(mb->cbf_cr >> 3) & 1u) << 3);
        uint32_t t_uv = (((uint32_t)(mb->cbf_cb >> 2) & 1u) << 0) |
                        (((uint32_t)(mb->cbf_cb >> 3) & 1u) << 1) |
                        (((uint32_t)(mb->cbf_cr >> 2) & 1u) << 2) |
                        (((uint32_t)(mb->cbf_cr >> 3) & 1u) << 3);
        uint32_t w40 = (uint32_t)flags | ((uint32_t)cbp << 8) | ((uint32_t)qp_y << 16) | ((uint32_t)qp_cb << 24);
        uint32_t w44 = (uint32_t)dec->cur_slice_id;
        _mem4(&left->cbf_y_edge) = (uint32_t)l_cbf_y | (l_uv << 8) | ((uint32_t)l_nz_y << 16) | ((uint32_t)mb->cbf_dc << 24);
        _mem4(&left->flags) = w40;
        _mem4(&left->slice_id) = w44;
        _mem4(&ntop->cbf_y_edge) = (uint32_t)t_cbf_y | (t_uv << 8) | ((uint32_t)t_nz_y << 16) | ((uint32_t)mb->cbf_dc << 24);
        _mem4(&ntop->flags) = w40;
        _mem4(&ntop->slice_id) = w44;
    }
#else
    {
        static const uint8_t right_idx[4] = { 3u, 7u, 11u, 15u };
        int i;
        for (i = 0; i < 4; i++) {
            uint8_t ri = right_idx[i];
            uint8_t bi = (uint8_t)(12 + i);
            if (is_intra) {
                left->mv_l0[i][0] = 0; left->mv_l0[i][1] = 0;
                left->ref_l0[i] = -1; left->dpb_slot[i] = -1;
                left->mvd_abs[i][0] = 0u; left->mvd_abs[i][1] = 0u;
                ntop->mv_l0[i][0] = 0; ntop->mv_l0[i][1] = 0;
                ntop->ref_l0[i] = -1; ntop->dpb_slot[i] = -1;
                ntop->mvd_abs[i][0] = 0u; ntop->mvd_abs[i][1] = 0u;
            } else {
                left->mv_l0[i][0] = mb->mv_l0[ri][0]; left->mv_l0[i][1] = mb->mv_l0[ri][1];
                left->ref_l0[i] = mb->ref_l0[ri]; left->dpb_slot[i] = mb->dpb_slot[ri];
                left->mvd_abs[i][0] = mb->mvd_abs[ri][0]; left->mvd_abs[i][1] = mb->mvd_abs[ri][1];
                ntop->mv_l0[i][0] = mb->mv_l0[bi][0]; ntop->mv_l0[i][1] = mb->mv_l0[bi][1];
                ntop->ref_l0[i] = mb->ref_l0[bi]; ntop->dpb_slot[i] = mb->dpb_slot[bi];
                ntop->mvd_abs[i][0] = mb->mvd_abs[bi][0]; ntop->mvd_abs[i][1] = mb->mvd_abs[bi][1];
            }
            left->intra_mode[i] = is_nxn ? mb->intra4x4_mode[ri] : (int8_t)2;
            ntop->intra_mode[i] = is_nxn ? mb->intra4x4_mode[bi] : (int8_t)2;
        }
        if (is_intra) {
            memset(dbk->mv_l0, 0, sizeof(dbk->mv_l0));
            memset(dbk->dpb_slot, -1, sizeof(dbk->dpb_slot));
        } else {
            memcpy(dbk->mv_l0, mb->mv_l0, sizeof(dbk->mv_l0));
            memcpy(dbk->dpb_slot, mb->dpb_slot, sizeof(dbk->dpb_slot));
        }
    }

    left->cbf_y_edge = l_cbf_y;
    left->cbf_uv_edge = (uint8_t)(
        (((mb->cbf_cb >> 1) & 1u) << 0) |
        (((mb->cbf_cb >> 3) & 1u) << 1) |
        (((mb->cbf_cr >> 1) & 1u) << 2) |
        (((mb->cbf_cr >> 3) & 1u) << 3));
    left->nz_y_edge = l_nz_y;
    left->cbf_dc = mb->cbf_dc;
    left->flags = flags;
    left->cbp = cbp;
    left->qp_y = qp_y;
    left->qp_c = qp_cb;
    left->slice_id = dec->cur_slice_id;
    left->pad[0] = 0u;
    left->pad[1] = 0u;

    ntop->cbf_y_edge = t_cbf_y;
    ntop->cbf_uv_edge = (uint8_t)(
        (((mb->cbf_cb >> 2) & 1u) << 0) |
        (((mb->cbf_cb >> 3) & 1u) << 1) |
        (((mb->cbf_cr >> 2) & 1u) << 2) |
        (((mb->cbf_cr >> 3) & 1u) << 3));
    ntop->nz_y_edge = t_nz_y;
    ntop->cbf_dc = mb->cbf_dc;
    ntop->flags = flags;
    ntop->cbp = cbp;
    ntop->qp_y = qp_y;
    ntop->qp_c = qp_cb;
    ntop->slice_id = dec->cur_slice_id;
    ntop->pad[0] = 0u;
    ntop->pad[1] = 0u;
#endif

    dbk->nz_y = nz_y;
    dbk->is_intra = (uint8_t)((is_intra ? DBK_FLAG_INTRA : 0u) |
                              (mb->transform_8x8 ? DBK_FLAG_8X8DCT : 0u) |
                              ((mb_type == MB_P_SKIP || mb_type == MB_P_16x16) ? DBK_FLAG_UNIFORM : 0u));
    dbk->qp_y = qp_y;
    dbk->qp_cb = qp_cb;
    dbk->qp_cr = qp_cr;
    dbk->slice_id = dec->cur_slice_id;
}
#endif /* !_TMS320C6X */

/* Build a full 1344-byte padded Y or UV row in L2 SRAM (ref_buf[1]) for single-QDMA top/bottom pad */
static void dec_build_pad_row_y(uint8_t *dst, const uint8_t *src, uint32_t width_px)
{
    uint32_t lw = (uint32_t)src[0] * 0x01010101u;
    uint32_t rw = (uint32_t)src[width_px - 1u] * 0x01010101u;
    uint32_t rbytes = C64AVC_DPB_STRIDE_Y - C64AVC_PAD_Y - width_px;
    uint32_t k;

    dec_fill32_w(dst, lw);
    dec_copy_l2_aligned16(dst + C64AVC_PAD_Y, src, width_px);
    for (k = 0u; k < rbytes; k += 32u) {
        dec_fill32_w(dst + C64AVC_PAD_Y + width_px + k, rw);
    }
}

static void dec_build_pad_row_uv(uint8_t *dst, const uint8_t *src, uint32_t width_px)
{
    uint32_t lw = ((uint32_t)src[0] | ((uint32_t)src[1] << 8)) * 0x00010001u;
    uint32_t rw = ((uint32_t)src[width_px - 2u] | ((uint32_t)src[width_px - 1u] << 8)) * 0x00010001u;
    uint32_t rbytes = C64AVC_DPB_STRIDE_UV - C64AVC_PAD_Y - width_px;
    uint32_t k;

    dec_fill32_w(dst, lw);
    dec_copy_l2_aligned16(dst + C64AVC_PAD_Y, src, width_px);
    for (k = 0u; k < rbytes; k += 32u) {
        dec_fill32_w(dst + C64AVC_PAD_Y + width_px + k, rw);
    }
}

/* Streaming NAL -> L2SCR.bs_buf EPB unescaper (eliminates SDRAM rbsp_buf writes & CABAC L2 misses) */
#define DEC_BS_WIN_MAX      7680u   /* leaves 512 B tail slack inside bs_buf[2][4096] for LDNW / -mh */
#define DEC_BS_REFILL_LOW   2048u   /* refill before any MB when < 2 KB remains (max MB << 2 KB) */
#define DEC_BS_SENTINEL_OFF 4092u   /* last 4 bytes of bs_buf[1] */
#define DEC_BS_SENTINEL_VAL 0xC64AB501u

typedef struct dec_bs_stream {
    const uint8_t *nal;
    uint32_t       nal_len;
    uint32_t       nal_pos;
    uint32_t       zeros;
    uint32_t       base_nal_pos;
    uint32_t       base_zeros;
    uint8_t       *buf;
    uint32_t       len;
    uint32_t       done;
} dec_bs_stream_t;

#ifdef _TMS320C6X
typedef char c64avc_chk_bs_asm[(offsetof(dec_bs_stream_t, nal) == 0u &&
                                offsetof(dec_bs_stream_t, nal_len) == 4u &&
                                offsetof(dec_bs_stream_t, nal_pos) == 8u &&
                                offsetof(dec_bs_stream_t, zeros) == 12u &&
                                offsetof(dec_bs_stream_t, buf) == 24u &&
                                offsetof(dec_bs_stream_t, len) == 28u &&
                                offsetof(dec_bs_stream_t, done) == 32u) ? 1 : -1];
#endif

/* Strip EPB (00 00 03 -> 00 00) from nal[nal_pos..] into buf[len..DEC_BS_WIN_MAX). Cold (.text). */
#ifdef _TMS320C6X
extern void c64avc_dec_bs_fill_c64x(dec_bs_stream_t *bs);
#define dec_bs_fill c64avc_dec_bs_fill_c64x
#else
static void dec_bs_fill(dec_bs_stream_t *bs)
{
    const uint8_t *nal = bs->nal;
    uint32_t nal_len = bs->nal_len;
    uint32_t i = bs->nal_pos;
    uint32_t zeros = bs->zeros;
    uint8_t *dst = bs->buf;
    uint32_t out = bs->len;

    while (out + 4u <= DEC_BS_WIN_MAX && i + 4u <= nal_len) {
        uint32_t w;
#ifdef _TMS320C6X
        w = _mem4_const(nal + i);
        if (zeros == 0u && _cmpeq4((int)w, 0) == 0) {
            _mem4(dst + out) = w;
            i += 4u;
            out += 4u;
            continue;
        }
#else
        memcpy(&w, nal + i, 4u);
        if (zeros == 0u && (((w - 0x01010101u) & ~w & 0x80808080u) == 0u)) {
            memcpy(dst + out, &w, 4u);
            i += 4u;
            out += 4u;
            continue;
        }
#endif
        {
            uint32_t step = 4u;
            while (step-- > 0u && out < DEC_BS_WIN_MAX && i < nal_len) {
                uint8_t b = nal[i++];
                if (zeros >= 2u && b == 0x03u) {
                    zeros = 0u;
                    continue;
                }
                dst[out++] = b;
                zeros = (b == 0u) ? (zeros + 1u) : 0u;
            }
        }
    }
    while (out < DEC_BS_WIN_MAX && i < nal_len) {
        uint8_t b = nal[i++];
        if (zeros >= 2u && b == 0x03u) {
            zeros = 0u;
            continue;
        }
        dst[out++] = b;
        zeros = (b == 0u) ? (zeros + 1u) : 0u;
    }

    bs->nal_pos = i;
    bs->zeros = zeros;
    bs->len = out;
    if (i >= nal_len) {
        bs->done = 1u;
        memset(dst + out, 0, 16u);
    }
}
#endif /* !_TMS320C6X */

/* Advance (base_nal_pos, base_zeros) by exact rbsp_skip emitted RBSP bytes (for yield_cb recovery). */
#ifdef _TMS320C6X
#pragma FUNC_CANNOT_INLINE(c64avc_dec_bs_advance_base)
void c64avc_dec_bs_advance_base(dec_bs_stream_t *bs, uint32_t rbsp_skip)
#else
static void dec_bs_advance_base(dec_bs_stream_t *bs, uint32_t rbsp_skip)
#endif
{
    const uint8_t *nal = bs->nal;
    uint32_t nal_len = bs->nal_len;
    uint32_t i = bs->base_nal_pos;
    uint32_t zeros = bs->base_zeros;

    while (rbsp_skip >= 4u && i + 4u <= nal_len) {
        uint32_t w;
#ifdef _TMS320C6X
        w = _mem4_const(nal + i);
        if (zeros == 0u && _cmpeq4((int)w, 0) == 0) {
            i += 4u;
            rbsp_skip -= 4u;
            continue;
        }
#else
        memcpy(&w, nal + i, 4u);
        if (zeros == 0u && (((w - 0x01010101u) & ~w & 0x80808080u) == 0u)) {
            i += 4u;
            rbsp_skip -= 4u;
            continue;
        }
#endif
        {
            uint32_t step = 4u;
            while (step-- > 0u && rbsp_skip > 0u && i < nal_len) {
                uint8_t b = nal[i++];
                if (zeros >= 2u && b == 0x03u) {
                    zeros = 0u;
                    continue;
                }
                rbsp_skip--;
                zeros = (b == 0u) ? (zeros + 1u) : 0u;
            }
        }
    }
    while (rbsp_skip > 0u && i < nal_len) {
        uint8_t b = nal[i++];
        if (zeros >= 2u && b == 0x03u) {
            zeros = 0u;
            continue;
        }
        rbsp_skip--;
        zeros = (b == 0u) ? (zeros + 1u) : 0u;
    }

    bs->base_nal_pos = i;
    bs->base_zeros = zeros;
}

/* Slide remaining bytes to bs->buf[0] (preserving 4 B back-context for I_PCM) and refill from nal. */
#ifdef _TMS320C6X
#pragma FUNC_CANNOT_INLINE(c64avc_dec_bs_refill)
void c64avc_dec_bs_refill(dec_bs_stream_t *bs, c64avc_cabac_t *c, int track_base)
#else
static void dec_bs_refill(dec_bs_stream_t *bs, c64avc_cabac_t *c, int track_base)
#endif
{
    uint32_t cur_off = (uint32_t)(c->ptr - bs->buf);
    uint32_t keep_back = (cur_off >= 4u) ? 4u : cur_off;
    uint32_t drop = cur_off - keep_back;
    uint32_t keep_len = bs->len - drop;

    if (drop > 0u) {
        if (track_base) {
#ifdef _TMS320C6X
            c64avc_dec_bs_advance_base(bs, drop);
#else
            dec_bs_advance_base(bs, drop);
#endif
        }
#ifdef _TMS320C6X
        c64avc_copy_fwd_c64x(bs->buf, bs->buf + drop, keep_len);
#else
        memmove(bs->buf, bs->buf + drop, keep_len);
#endif
        bs->len = keep_len;
    }
    dec_bs_fill(bs);
    c->ptr = bs->buf + keep_back;
    c->end = bs->buf + bs->len;
}

/* End-of-MB-row pipeline (30 calls/frame, cold in SDRAM): save intra_top, deblock, row_cb, QDMA flush + L2 pad, yield.
 * Returns 1 if yield_cb may have clobbered L2SCR (caller must reload bs_buf). */
#ifdef _TMS320C6X
#pragma FUNC_CANNOT_INLINE(c64avc_dec_finish_mb_row)
int c64avc_dec_finish_mb_row(c64avc_dec_t *dec, const c64avc_sps_t *sps, uint32_t mb_y)
#else
static int dec_finish_mb_row(c64avc_dec_t *dec, const c64avc_sps_t *sps, uint32_t mb_y)
#endif
{
    c64avc_l2scr_t *scr = dec->scr;
    c64avc_dpb_pic_t *pic = &dec->dpb.pics[dec->dpb.cur_slot];
    uint32_t mb_w = (uint32_t)sps->mb_w;
    uint32_t mb_h = (uint32_t)sps->mb_h;
    uint32_t width_px = mb_w * 16u;
    uint32_t height_px = mb_h * 16u;
    uint32_t n_top = (mb_y > 0u) ? 4u : 0u;
    uint32_t y_cur_start = mb_y * 16u;
    uint32_t y_start = y_cur_start - n_top;
    uint32_t n_cur = (mb_y + 1u == mb_h) ? 16u : 12u;
    uint32_t n_tot = n_top + n_cur;       /* up to 20 Y rows on last MB row (4 + 16) */
    uint32_t n_tot_uv = n_tot >> 1;       /* up to 10 UV rows on last MB row (2 + 8) */
    uint8_t *left_y   = scr->ref_buf[0];           /* 20 * 32 = 640 B (0..639)     */
    uint8_t *right_y  = scr->ref_buf[0] + 640u;    /* 20 * 32 = 640 B (640..1279)  */
    uint8_t *left_uv  = scr->ref_buf[0] + 1280u;   /* 10 * 32 = 320 B (1280..1599) */
    uint8_t *right_uv = scr->ref_buf[0] + 1600u;   /* 10 * 32 = 320 B (1600..1919) */
    uint32_t r;

    /* 1. Save un-deblocked bottom row for row (mb_y + 1) intra prediction (L2 -> L2) */
    dec_copy_l2_aligned16(dec->intra_top_y, scr->row_y[15], width_px);
    dec_copy_l2_aligned16(dec->intra_top_uv, scr->row_uv[7], width_px);

    /* 2. Deblock MB row mb_y in-place in L2 SRAM (reads row mb_y - 1 metadata from dec->top_mb) */
    c64avc_deblock_mb_row(dec, mb_y);

    /* 3. Optional direct-from-L2 finalized-row callback */
    if (dec->row_cb != NULL) {
        dec->row_cb(dec->row_cb_user, y_start, width_px,
                    n_top ? dec->dbk_top_y[0] : NULL,
                    n_top ? dec->dbk_top_uv[0] : NULL,
                    n_top,
                    scr->row_y[0], scr->row_uv[0], n_cur,
                    C64AVC_MAX_WIDTH);
    }

    /* 4. Start dbk_top QDMA flush first so pad-strip build & top_mb copy overlap EDMA */
    if (n_top > 0u) {
        c64avc_qdma_copy_2d(pic->y + y_start * C64AVC_DPB_STRIDE_Y, C64AVC_DPB_STRIDE_Y,
                            dec->dbk_top_y[0], C64AVC_MAX_WIDTH, width_px, n_top);
        c64avc_qdma_copy_2d(pic->uv + (y_start >> 1) * C64AVC_DPB_STRIDE_UV, C64AVC_DPB_STRIDE_UV,
                            dec->dbk_top_uv[0], C64AVC_MAX_WIDTH, width_px, n_top >> 1);
    }

    /* 5. Prepare left/right 32-byte pad strips in L2SCR ref_buf[0] & advance top_mb while dbk_top flushes */
    for (r = 0u; r < n_tot; r++) {
        const uint8_t *srow = (r < n_top) ? dec->dbk_top_y[r] : scr->row_y[r - n_top];
        dec_fill32_w(left_y  + r * 32u, (uint32_t)srow[0] * 0x01010101u);
        dec_fill32_w(right_y + r * 32u, (uint32_t)srow[width_px - 1u] * 0x01010101u);
    }
    for (r = 0u; r < n_tot_uv; r++) {
        const uint8_t *srow = (r < (n_top >> 1)) ? dec->dbk_top_uv[r] : scr->row_uv[r - (n_top >> 1)];
        uint32_t lw = ((uint32_t)srow[0] | ((uint32_t)srow[1] << 8)) * 0x00010001u;
        uint32_t rw = ((uint32_t)srow[width_px - 2u] | ((uint32_t)srow[width_px - 1u] << 8)) * 0x00010001u;
        dec_fill32_w(left_uv  + r * 32u, lw);
        dec_fill32_w(right_uv + r * 32u, rw);
    }
    dec_copy_l2_aligned16(dec->top_mb, scr->next_top, mb_w * (uint32_t)sizeof(c64avc_mb_nb_t));

    /* Ensure dbk_top QDMA finished before overwriting dbk_top_y/uv below */
    if (n_top > 0u) {
        c64avc_qdma_wait(scr);
    }

    /* 6. Submit row_y/uv (2 QDMAs <= L2ALLOC3) and overlap L2->L2 dbk_top preservation */
    c64avc_qdma_copy_2d(pic->y + y_cur_start * C64AVC_DPB_STRIDE_Y, C64AVC_DPB_STRIDE_Y,
                        scr->row_y[0], C64AVC_MAX_WIDTH, width_px, n_cur);
    c64avc_qdma_copy_2d(pic->uv + (y_cur_start >> 1) * C64AVC_DPB_STRIDE_UV, C64AVC_DPB_STRIDE_UV,
                        scr->row_uv[0], C64AVC_MAX_WIDTH, width_px, n_cur >> 1);

    /* 7. Preserve bottom 4 Y / 2 UV rows in L2STATE (7,680 B) while EDMA flushes row_y/uv */
    if (mb_y + 1u < mb_h) {
        for (r = 0u; r < 4u; r++) {
            dec_copy_l2_aligned16(dec->dbk_top_y[r], scr->row_y[12u + r], width_px);
        }
        for (r = 0u; r < 2u; r++) {
            dec_copy_l2_aligned16(dec->dbk_top_uv[r], scr->row_uv[6u + r], width_px);
        }
    }
    c64avc_qdma_wait(scr);

    /* Flush left/right 32-byte pad strips in pairs (<= 2 QDMAs in flight for L2ALLOC3=2) */
    c64avc_qdma_copy_2d(pic->y + y_start * C64AVC_DPB_STRIDE_Y - C64AVC_PAD_Y, C64AVC_DPB_STRIDE_Y,
                        left_y, 32u, 32u, n_tot);
    c64avc_qdma_copy_2d(pic->y + y_start * C64AVC_DPB_STRIDE_Y + width_px, C64AVC_DPB_STRIDE_Y,
                        right_y, 32u, 32u, n_tot);
    c64avc_qdma_wait(scr);
    c64avc_qdma_copy_2d(pic->uv + (y_start >> 1) * C64AVC_DPB_STRIDE_UV - C64AVC_PAD_Y, C64AVC_DPB_STRIDE_UV,
                        left_uv, 32u, 32u, n_tot_uv);
    c64avc_qdma_copy_2d(pic->uv + (y_start >> 1) * C64AVC_DPB_STRIDE_UV + width_px, C64AVC_DPB_STRIDE_UV,
                        right_uv, 32u, 32u, n_tot_uv);

    if (mb_y == 0u) {
        uint8_t *py  = scr->ref_buf[1];
        uint8_t *puv = scr->ref_buf[1] + 1408u;
        dec_build_pad_row_y(py, scr->row_y[0], width_px);
        dec_build_pad_row_uv(puv, scr->row_uv[0], width_px);
        c64avc_qdma_wait(scr);
        c64avc_qdma_rep_row(pic->y - C64AVC_PAD_Y * C64AVC_DPB_STRIDE_Y - C64AVC_PAD_Y,
                            C64AVC_DPB_STRIDE_Y, py, C64AVC_DPB_STRIDE_Y, C64AVC_PAD_Y);
        c64avc_qdma_rep_row(pic->uv - C64AVC_PAD_UV * C64AVC_DPB_STRIDE_UV - C64AVC_PAD_Y,
                            C64AVC_DPB_STRIDE_UV, puv, C64AVC_DPB_STRIDE_UV, C64AVC_PAD_UV);
    }
    if (mb_y + 1u == mb_h) {
        uint8_t *py  = scr->ref_buf[1];
        uint8_t *puv = scr->ref_buf[1] + 1408u;
        c64avc_qdma_wait(scr);
        dec_build_pad_row_y(py, scr->row_y[15], width_px);
        dec_build_pad_row_uv(puv, scr->row_uv[7], width_px);
        c64avc_qdma_rep_row(pic->y + height_px * C64AVC_DPB_STRIDE_Y - C64AVC_PAD_Y,
                            C64AVC_DPB_STRIDE_Y, py, C64AVC_DPB_STRIDE_Y, C64AVC_PAD_Y);
        c64avc_qdma_rep_row(pic->uv + (height_px >> 1) * C64AVC_DPB_STRIDE_UV - C64AVC_PAD_Y,
                            C64AVC_DPB_STRIDE_UV, puv, C64AVC_DPB_STRIDE_UV, C64AVC_PAD_UV);
    }

    /* Wait for final pad batch before audio yield (L2SCR now holds zero live state) */
    c64avc_qdma_wait(scr);

    /* 8. Audio pool yield point (L2SCR now holds zero live state; detect clobber for bs_buf reload) */
    dec->cur_mb_y_done = (uint8_t)(mb_y + 1u);
    if (dec->yield_cb != NULL) {
        uint32_t marker = scr->qdma_marker_src[0];
        uint32_t sent = DEC_BS_SENTINEL_VAL;
        if (marker == 0u) {
            marker = 1u;
            scr->qdma_marker_src[0] = 1u;
        }
        memcpy(scr->bs_buf[1] + DEC_BS_SENTINEL_OFF, &sent, 4u);
        dec->yield_cb(dec->yield_cb_user, mb_y);
        if (dec->scr != scr || dec->scr->qdma_marker_src[0] != marker) {
            return 1;
        }
        memcpy(&sent, dec->scr->bs_buf[1] + DEC_BS_SENTINEL_OFF, 4u);
        if (sent != DEC_BS_SENTINEL_VAL) {
            return 1;
        }
    }
    return 0;
}

/* Decode all MBs in one slice (hot loop) */
#ifdef _TMS320C6X
extern C64_HOT int c64avc_dec_decode_slice_data_c64x(c64avc_dec_t *dec,
                                                     const c64avc_sps_t *sps,
                                                     const c64avc_pps_t *pps,
                                                     dec_bs_stream_t *bs);
#define dec_decode_slice_data c64avc_dec_decode_slice_data_c64x
#else
static C64_HOT int dec_decode_slice_data(c64avc_dec_t *dec,
                                         const c64avc_sps_t *sps,
                                         const c64avc_pps_t *pps,
                                         dec_bs_stream_t *bs)
{
    uint32_t mb_w = (uint32_t)sps->mb_w;
    uint32_t mb_h = (uint32_t)sps->mb_h;
    uint32_t total_mbs = mb_w * mb_h;
    uint32_t mb_idx = (uint32_t)dec->sh.first_mb_in_slice;
    uint32_t mb_x = (mb_idx == 0u) ? 0u : (mb_idx % mb_w);
    uint32_t mb_y = (mb_idx == 0u) ? 0u : (mb_idx / mb_w);
    int track_base = (dec->yield_cb != NULL);
    int row_dirty = 0;

    if (dec->sh.slice_type == SLICE_I || dec->sh.wp_active || sps->crop_top != 0u ||
        dec->chg_prev_slot < 0) {
        dec->chg_full = 1u;
    }

    while (mb_idx < total_mbs) {
        uint32_t batch_x0 = mb_x;
        uint32_t n = 0u;
        int has_pref0 = 0;
        c64avc_mc_job_t pref0_job;
        int eos = 0;

        if (mb_x == 0u) {
#ifdef _TMS320C6X
            uint8_t *lp = (uint8_t *)&dec->left_mb;
            _mem8(lp)      = 0;
            _mem8(lp + 8)  = 0;
            _mem8(lp + 16) = 0;
            _mem8(lp + 24) = 0;
            _mem8(lp + 32) = 0;
            _mem8(lp + 40) = 0;
#else
            memset(&dec->left_mb, 0, sizeof(dec->left_mb));
#endif
            row_dirty = 0;
        }

        /* Phase 1: CABAC-parse up to C64AVC_MB_BATCH MBs consecutively (keeps CABAC hot in 16 KB L1P) */
        while (n < C64AVC_MB_BATCH) {
            c64avc_mb_t *mb = &dec->scr->mb[n];
            uint32_t cx = batch_x0 + n;
            int rc;

            if (!bs->done && (uint32_t)(dec->cabac.end - dec->cabac.ptr) < DEC_BS_REFILL_LOW) {
                dec_bs_refill(bs, &dec->cabac, track_base);
            }

            rc = c64avc_parse_mb_cabac(dec, mb, cx, mb_y);
            if (rc < 0) {
                if (has_pref0) {
                    c64avc_qdma_wait(dec->scr);
                }
                return rc;
            }
            if (dec->cabac.overflow) {
                if (has_pref0) {
                    c64avc_qdma_wait(dec->scr);
                }
                return C64AVC_ERR_BITSTREAM;
            }

            if (mb->mb_type <= MB_I_PCM) {
                row_dirty = 1;
            } else if (!row_dirty && dec->chg_rows != NULL) {
                if (mb->mb_type != MB_P_SKIP ||
                    mb->mv_l0[0][0] != 0 || mb->mv_l0[0][1] != 0 ||
                    mb->dpb_slot[0] != dec->chg_prev_slot) {
                    row_dirty = 1;
                }
            }

            dec_update_mb_state(dec, mb, pps, cx);
            dec->mbs_decoded++;
            mb_idx++;
            n++;

            eos = c64avc_cabac_decode_terminate(&dec->cabac);

            /* Pre-submit MB 0's QDMA right away so it overlaps MBs 1..3 CABAC parsing! */
            if (n == 1u && eos == 0 && cx + 1u < mb_w &&
                (mb->mb_type == MB_P_SKIP || mb->mb_type == MB_P_16x16)) {
                c64avc_mc_prefetch_mb(dec, mb, cx, mb_y, &pref0_job);
                has_pref0 = 1;
            }

            if (eos != 0 || cx + 1u == mb_w) {
                break;
            }
        }

        /* Phase 2: Reconstruct all n MBs consecutively (L1P hot + inter-MB QDMA ping-pong + coalescing) */
        c64avc_reconstruct_mb_batch(dec, batch_x0, mb_y, n, has_pref0, &pref0_job);

        if (batch_x0 + n == mb_w) {
            int yielded;
            uint32_t pre_off = (uint32_t)(dec->cabac.ptr - bs->buf);
            if (row_dirty && dec->chg_rows != NULL) {
                if (mb_y < dec->chg_rows_cap) dec->chg_rows[mb_y] = 1u;
                if (mb_y > 0u && (mb_y - 1u) < dec->chg_rows_cap) dec->chg_rows[mb_y - 1u] = 1u;
                if (mb_y + 1u < mb_h && (mb_y + 1u) < dec->chg_rows_cap) dec->chg_rows[mb_y + 1u] = 1u;
            }
            yielded = dec_finish_mb_row(dec, sps, mb_y);
            if (yielded && eos == 0 && mb_idx < total_mbs) {
                uint32_t keep_back = (pre_off >= 4u) ? 4u : pre_off;
                uint32_t drop = pre_off - keep_back;
                dec_bs_advance_base(bs, drop);
                bs->nal_pos = bs->base_nal_pos;
                bs->zeros = bs->base_zeros;
                bs->buf = &dec->scr->bs_buf[0][0];
                bs->len = 0u;
                bs->done = 0u;
                dec_bs_fill(bs);
                dec->cabac.ptr = bs->buf + keep_back;
                dec->cabac.end = bs->buf + bs->len;
            }
            mb_x = 0u;
            mb_y++;
        } else {
            mb_x = batch_x0 + n;
        }

        if (eos != 0) {
            break;
        }
    }

    return C64AVC_OK;
}
#endif /* !_TMS320C6X */

int c64avc_decode_nal(c64avc_dec_t *dec, const uint8_t *nal, uint32_t nal_len,
                      uint32_t ts, c64avc_frame_t *out)
{
    uint8_t nal_ref_idc;
    uint8_t nal_type;
    uint32_t rbsp_len;
    int rc;

    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (dec == NULL || dec->magic != C64AVC_MAGIC || nal == NULL || nal_len == 0u) {
        return C64AVC_ERR_PARAM;
    }

    if ((nal[0] & 0x80u) != 0u) {
        dec->errors++;
        return C64AVC_ERR_BITSTREAM;
    }
    nal_ref_idc = (uint8_t)((nal[0] >> 5) & 0x03u);
    nal_type = (uint8_t)(nal[0] & 0x1Fu);

    /* Ignore non-VCL metadata NAL units */
    if (nal_type == NAL_SEI || nal_type == NAL_AUD || nal_type == 10u ||
        nal_type == 11u || nal_type == 12u || nal_type > 12u) {
        return C64AVC_OK;
    }

    if (nal_type == NAL_SPS || nal_type == NAL_PPS) {
        if (dec->rbsp_buf == NULL || nal_len > dec->rbsp_cap) {
            dec->errors++;
            return C64AVC_ERR_MEM;
        }
        rbsp_len = c64avc_nal_to_rbsp(nal, nal_len, dec->rbsp_buf, dec->rbsp_cap);
        if (nal_type == NAL_SPS) {
            int i;
            rc = c64avc_parse_sps(dec, dec->rbsp_buf, rbsp_len);
            if (rc < 0) {
                dec->errors++;
                return rc;
            }
            if (dec->active_sps < 0) {
                for (i = 0; i < C64AVC_MAX_SPS; i++) {
                    if (dec->sps[i].valid) {
                        dec->active_sps = (int8_t)i;
                        break;
                    }
                }
            }
            return C64AVC_OK;
        }
        rc = c64avc_parse_pps(dec, dec->rbsp_buf, rbsp_len);
        if (rc < 0) {
            dec->errors++;
            return rc;
        }
        return C64AVC_OK;
    }

    if (nal_type == NAL_IDR || nal_type == NAL_SLICE) {
        c64avc_slice_hdr_t sh;
        dec_bs_stream_t bs;
        const c64avc_pps_t *pps;
        const c64avc_sps_t *sps;
        uint32_t total_mbs;
        int i;

        if (dec->scr == NULL || dec->scr_bytes < (uint32_t)sizeof(c64avc_l2scr_t)) {
            dec->errors++;
            return C64AVC_ERR_MEM;
        }

        /* Stream first <= 7,680 RBSP bytes directly from nal[] into zero-wait L2SCR.bs_buf */
        bs.nal = nal;
        bs.nal_len = nal_len;
        bs.nal_pos = 1u;
        bs.zeros = 0u;
        bs.base_nal_pos = 1u;
        bs.base_zeros = 0u;
        bs.buf = &dec->scr->bs_buf[0][0];
        bs.len = 0u;
        bs.done = 0u;
        dec_bs_fill(&bs);

        memset(&sh, 0, sizeof(sh));
        rc = c64avc_parse_slice_header(dec, bs.buf, bs.len, nal_type, nal_ref_idc, &sh);
        if (rc < 0) {
            dec->errors++;
            return rc;
        }

        if (sh.pps_id >= C64AVC_MAX_PPS || !dec->pps[sh.pps_id].valid) {
            dec->errors++;
            return C64AVC_ERR_NO_PPS;
        }
        pps = &dec->pps[sh.pps_id];
        if (pps->sps_id >= C64AVC_MAX_SPS || !dec->sps[pps->sps_id].valid) {
            dec->errors++;
            return C64AVC_ERR_NO_SPS;
        }
        sps = &dec->sps[pps->sps_id];

        if (!pps->cabac || (sh.slice_type != SLICE_I && sh.slice_type != SLICE_P)) {
            dec->errors++;
            return C64AVC_ERR_UNSUPPORTED;
        }
        if (sps->mb_w == 0u || sps->mb_h == 0u ||
            sps->mb_w > C64AVC_MAX_MB_W || sps->mb_h > C64AVC_MAX_MB_H) {
            dec->errors++;
            return C64AVC_ERR_UNSUPPORTED;
        }
        if (sps->mb_h > dec->dpb.alloc_mb_h) {
            dec->errors++;
            return C64AVC_ERR_MEM;
        }

        dec->active_pps = (int8_t)sh.pps_id;
        dec->active_sps = (int8_t)pps->sps_id;
        dec->cur_mb_w = sps->mb_w;
        dec->cur_mb_h = sps->mb_h;
        dec->cur_cip = pps->constrained_intra_pred;
        dec->flat_scaling = pps->flat_scaling;
        for (i = 0; i < 6; i++) {
            dec->scale4x4[i] = pps->flat_scaling ? c64avc_flat_scale_4x4 : pps->scaling_list_4x4[i];
        }
        for (i = 0; i < 2; i++) {
            dec->scale8x8[i] = pps->flat_scaling ? c64avc_flat_scale_8x8 : pps->scaling_list_8x8[i];
        }

        dec->sh = sh;
        total_mbs = (uint32_t)sps->mb_w * (uint32_t)sps->mb_h;

        if (sh.first_mb_in_slice == 0u) {
            rc = c64avc_dpb_start_pic(dec, &dec->sh, ts);
            if (rc < 0) {
                dec->pic_active = 0u;
                dec->mbs_decoded = 0u;
                dec->errors++;
                return rc;
            }
            dec->pic_active = 1u;
            dec->mbs_decoded = 0u;
            dec->cur_mb_y_done = 0u;
            if (++dec->pic_serial == 0u) {
                dec->pic_serial = 1u;
            }
            dec->cur_slice_id = 1u;
            dec->chg_full = 0u;
            memset(dec->top_mb, 0, sizeof(dec->top_mb));
            memset(dec->scr->next_top, 0, sizeof(dec->scr->next_top));
        } else {
            if (!dec->pic_active || (uint32_t)sh.first_mb_in_slice != (uint32_t)dec->mbs_decoded ||
                (uint32_t)sh.first_mb_in_slice >= total_mbs) {
                dec->pic_active = 0u;
                dec->mbs_decoded = 0u;
                dec->errors++;
                return C64AVC_ERR_CORRUPT;
            }
            dec->cur_slice_id++;
            if (dec->cur_slice_id == 0u) {
                dec->cur_slice_id = 1u;
            }
        }

        if (dec->sh.slice_type == SLICE_P) {
            c64avc_dpb_build_ref_list(dec, &dec->sh);
            if (dec->dpb.ref_list_l0_len == 0u) {
                dec->pic_active = 0u;
                dec->mbs_decoded = 0u;
                dec->errors++;
                return C64AVC_ERR_NO_REF;
            }
        }

        if (dec->sh.cabac_byte_offset >= bs.len) {
            dec->pic_active = 0u;
            dec->mbs_decoded = 0u;
            dec->errors++;
            return C64AVC_ERR_BITSTREAM;
        }

        c64avc_cabac_init(&dec->cabac,
                          bs.buf + dec->sh.cabac_byte_offset,
                          bs.len - dec->sh.cabac_byte_offset,
                          (int)dec->sh.slice_type,
                          (int)dec->sh.slice_qp_y,
                          (int)dec->sh.cabac_init_idc);
        c64avc_cabac_slice_start(dec, pps);

        rc = dec_decode_slice_data(dec, sps, pps, &bs);
        if (rc < 0) {
            dec->pic_active = 0u;
            dec->mbs_decoded = 0u;
            dec->errors++;
            return rc;
        }

        if ((uint32_t)dec->mbs_decoded == total_mbs) {
            c64avc_dpb_pic_t *pic = &dec->dpb.pics[dec->dpb.cur_slot];
            c64avc_dpb_finish_pic(dec, &dec->sh);
            dec->pic_active = 0u;
            dec->frames_decoded++;

            if (out != NULL) {
                uint32_t full_w = (uint32_t)sps->mb_w * 16u;
                uint32_t full_h = (uint32_t)sps->mb_h * 16u;
                uint32_t cl = sps->frame_cropping ? (uint32_t)sps->crop_left   : 0u;
                uint32_t cr = sps->frame_cropping ? (uint32_t)sps->crop_right  : 0u;
                uint32_t ct = sps->frame_cropping ? (uint32_t)sps->crop_top    : 0u;
                uint32_t cb = sps->frame_cropping ? (uint32_t)sps->crop_bottom : 0u;
                if (cl + cr >= full_w) { cl = 0u; cr = 0u; }
                if (ct + cb >= full_h) { ct = 0u; cb = 0u; }

                out->valid = 1;
                out->pic_type = dec->sh.is_idr ? C64AVC_PIC_IDR
                              : (dec->sh.slice_type == SLICE_I ? C64AVC_PIC_I : C64AVC_PIC_P);
                out->ts = pic->ts;
                out->width = full_w - cl - cr;
                out->height = full_h - ct - cb;
                out->y = pic->y + ct * C64AVC_DPB_STRIDE_Y + cl;
                out->uv = pic->uv + (ct >> 1) * C64AVC_DPB_STRIDE_UV + cl;
                out->y_stride = C64AVC_DPB_STRIDE_Y;
                out->uv_stride = C64AVC_DPB_STRIDE_UV;
                out->dpb_slot = (int)dec->dpb.cur_slot;
                out->serial = dec->pic_serial;
            }
        }
        return C64AVC_OK;
    }

    return C64AVC_OK;
}

/* Locate next Annex-B 3-byte start code 00 00 01 at or after pos. Returns len if not found. */
static uint32_t find_start_code(const uint8_t *buf, uint32_t len, uint32_t pos)
{
    uint32_t i = pos;
    while (i + 2u < len) {
        if (buf[i] == 0u && buf[i + 1u] == 0u && buf[i + 2u] == 1u) {
            return i;
        }
        i++;
    }
    return len;
}

int c64avc_decode_annexb(c64avc_dec_t *dec, const uint8_t *buf, uint32_t len,
                         uint32_t ts, c64avc_frame_t *out)
{
    uint32_t pos;
    int last_err = C64AVC_OK;
    c64avc_frame_t tmp;

    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (dec == NULL || dec->magic != C64AVC_MAGIC || buf == NULL || len == 0u) {
        return C64AVC_ERR_PARAM;
    }

    pos = find_start_code(buf, len, 0u);
    while (pos < len) {
        uint32_t nal_start = pos + 3u;
        uint32_t next_sc = find_start_code(buf, len, nal_start);
        uint32_t nal_end = next_sc;

        /* Strip leading zero bytes belonging to the next 4-byte start code (00 00 00 01) */
        if (next_sc < len) {
            while (nal_end > nal_start && buf[nal_end - 1u] == 0u) {
                nal_end--;
            }
        }

        if (nal_end > nal_start) {
            int rc = c64avc_decode_nal(dec, buf + nal_start, nal_end - nal_start, ts, &tmp);
            if (rc < 0) {
                last_err = rc;
            }
            if (tmp.valid && out != NULL) {
                *out = tmp;
            }
        }

        pos = next_sc;
    }

    return last_err;
}
