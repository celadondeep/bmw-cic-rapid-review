/*
 * c64avc_dpb.c: Decoded Picture Buffer manager, POC (types 0/1/2), RefPicList0 + RPLM (0/1/2),
 * reference marking (sliding window + MMCO 1..6), and DPB edge padding.
 * Strict C89 + <stdint.h> for TI CGT 7.4.24 (-mv6400 --gcc) and host gcc. Cold path (SDRAM).
 */
#include <string.h>

#include "c64avc_internal.h"

#define DPB_ALIGN_128(x) (((x) + 127u) & ~127u)
#define DPB_RBSP_MIN     (256u * 1024u)

static uint32_t dpb_y_plane_bytes(uint32_t alloc_h)
{
    return DPB_ALIGN_128(C64AVC_DPB_STRIDE_Y * (alloc_h + 2u * C64AVC_PAD_Y));
}

static uint32_t dpb_uv_plane_bytes(uint32_t alloc_h)
{
    return DPB_ALIGN_128(C64AVC_DPB_STRIDE_UV * (alloc_h / 2u + 2u * C64AVC_PAD_UV));
}

void c64avc_dpb_init(c64avc_dec_t *dec)
{
    c64avc_dpb_t *dpb;
    uintptr_t     base;
    uintptr_t     aligned;
    uint32_t      off;
    uint32_t      avail;
    uint32_t      alloc_h;
    uint32_t      y_bytes;
    uint32_t      uv_bytes;
    uint32_t      frame_bytes;
    uint32_t      sps_bytes;
    uint32_t      pps_bytes;
    uint32_t      hdr_bytes;
    uint32_t      i;

    if (!dec || !dec->sdram)
        return;

    dpb = &dec->dpb;
    memset(dpb, 0, sizeof(*dpb));

    sps_bytes = DPB_ALIGN_128((uint32_t)(C64AVC_MAX_SPS * sizeof(c64avc_sps_t)));
    pps_bytes = DPB_ALIGN_128((uint32_t)(C64AVC_MAX_PPS * sizeof(c64avc_pps_t)));
    hdr_bytes = sps_bytes + pps_bytes;

    base    = (uintptr_t)dec->sdram;
    aligned = (base + (uintptr_t)127u) & ~(uintptr_t)127u;
    off     = (uint32_t)(aligned - base);
    if (off >= dec->sdram_bytes) {
        dec->sps = NULL;
        dec->pps = NULL;
        dec->rbsp_buf = NULL;
        dec->rbsp_cap = 0u;
        return;
    }
    avail = dec->sdram_bytes - off;

    /*
     * Carve C64AVC_MAX_DPB (5) padded frames + cold SPS/PPS tables + RBSP buffer.
     * Use full C64AVC_MAX_HEIGHT (720) whenever SDRAM fits 5 frames + headers + 256 KB RBSP;
     * otherwise size frame height down (multiple of 16) so 6 MiB SDRAM_MIN never overflows.
     */
    alloc_h = C64AVC_MAX_HEIGHT;
    for (;;) {
        y_bytes     = dpb_y_plane_bytes(alloc_h);
        uv_bytes    = dpb_uv_plane_bytes(alloc_h);
        frame_bytes = y_bytes + uv_bytes;
        if (C64AVC_MAX_DPB * frame_bytes + hdr_bytes + DPB_RBSP_MIN <= avail)
            break;
        if (alloc_h <= 16u) {
            /* Extremely small SDRAM: fit frames + headers without RBSP reservation if possible */
            if (C64AVC_MAX_DPB * frame_bytes + hdr_bytes <= avail)
                break;
            dec->sps = NULL;
            dec->pps = NULL;
            dec->rbsp_buf = NULL;
            dec->rbsp_cap = 0u;
            dpb->alloc_mb_h = 0u;
            c64avc_dpb_reset(dec);
            return;
        }
        alloc_h -= 16u;
    }
    dpb->alloc_mb_h = (uint8_t)(alloc_h / 16u);

    for (i = 0u; i < C64AVC_MAX_DPB; i++) {
        c64avc_dpb_pic_t *p = &dpb->pics[i];
        p->base_y  = dec->sdram + off;
        off += y_bytes;
        p->base_uv = dec->sdram + off;
        off += uv_bytes;
        p->y  = p->base_y  + C64AVC_PAD_Y  * C64AVC_DPB_STRIDE_Y  + C64AVC_PAD_Y;
        p->uv = p->base_uv + C64AVC_PAD_UV * C64AVC_DPB_STRIDE_UV + C64AVC_PAD_Y;
    }

    dec->sps = (c64avc_sps_t *)(dec->sdram + off);
    memset(dec->sps, 0, sps_bytes);
    off += sps_bytes;

    dec->pps = (c64avc_pps_t *)(dec->sdram + off);
    memset(dec->pps, 0, pps_bytes);
    off += pps_bytes;

    dec->rbsp_buf = dec->sdram + off;
    dec->rbsp_cap = (off < dec->sdram_bytes) ? (dec->sdram_bytes - off) : 0u;

    c64avc_dpb_reset(dec);
}

void c64avc_dpb_reset(c64avc_dec_t *dec)
{
    c64avc_dpb_t *dpb;
    uint32_t      i;

    if (!dec)
        return;

    dpb = &dec->dpb;
    for (i = 0u; i < C64AVC_MAX_DPB; i++) {
        c64avc_dpb_pic_t *p = &dpb->pics[i];
        p->in_use              = 0u;
        p->frame_num           = 0u;
        p->frame_num_wrap      = 0;
        p->pic_num             = 0;
        p->long_term_frame_idx = -1;
        p->long_term_pic_num   = -1;
        p->poc                 = 0;
        p->ts                  = 0u;
        p->decode_order        = 0u;
    }
    memset(dpb->ref_list_l0, 0, sizeof(dpb->ref_list_l0));
    dpb->ref_list_l0_len         = 0u;
    dpb->max_long_term_frame_idx = -1;
    dpb->prev_poc_msb            = 0;
    dpb->prev_poc_lsb            = 0;
    dpb->prev_frame_num          = 0;
    dpb->prev_frame_num_offset   = 0;
    dpb->decode_cnt              = 0u;
    dpb->cur_slot                = 0u;
}

/* Refresh FrameNumWrap / PicNum (ST) and LongTermPicNum (LT) for all ref slots except cur_slot. */
static void dpb_update_pic_nums(c64avc_dpb_t *dpb, const c64avc_sps_t *sps, int32_t curr_pic_num)
{
    int32_t  max_frame_num = 1 << sps->log2_max_frame_num;
    uint32_t i;

    for (i = 0u; i < C64AVC_MAX_DPB; i++) {
        c64avc_dpb_pic_t *p = &dpb->pics[i];
        if (i == (uint32_t)dpb->cur_slot)
            continue;
        if (p->in_use == 1u) {
            if ((int32_t)p->frame_num > curr_pic_num)
                p->frame_num_wrap = (int32_t)p->frame_num - max_frame_num;
            else
                p->frame_num_wrap = (int32_t)p->frame_num;
            p->pic_num = p->frame_num_wrap;
        } else if (p->in_use == 2u) {
            p->long_term_pic_num = p->long_term_frame_idx;
        }
    }
}

/* Compute Picture Order Count (Clause 8.2.1) for progressive frames and update POC tracking state. */
static int32_t dpb_compute_poc(c64avc_dpb_t *dpb, const c64avc_sps_t *sps,
                               const c64avc_slice_hdr_t *sh)
{
    int32_t poc = 0;

    if (sps->poc_type == 0u) {
        int32_t max_poc_lsb = 1 << sps->log2_max_poc_lsb;
        int32_t prev_msb    = sh->is_idr ? 0 : dpb->prev_poc_msb;
        int32_t prev_lsb    = sh->is_idr ? 0 : dpb->prev_poc_lsb;
        int32_t poc_lsb     = (int32_t)sh->pic_order_cnt_lsb;
        int32_t poc_msb;
        int32_t top_poc, bot_poc;

        if ((poc_lsb < prev_lsb) && ((prev_lsb - poc_lsb) >= (max_poc_lsb >> 1)))
            poc_msb = prev_msb + max_poc_lsb;
        else if ((poc_lsb > prev_lsb) && ((poc_lsb - prev_lsb) > (max_poc_lsb >> 1)))
            poc_msb = prev_msb - max_poc_lsb;
        else
            poc_msb = prev_msb;

        top_poc = poc_msb + poc_lsb;
        bot_poc = top_poc + sh->delta_pic_order_cnt[0];
        poc = (top_poc < bot_poc) ? top_poc : bot_poc;

        if (sh->nal_ref_idc != 0u) {
            dpb->prev_poc_msb = poc_msb;
            dpb->prev_poc_lsb = poc_lsb;
        }
        dpb->prev_frame_num = (int32_t)sh->frame_num;
    } else if (sps->poc_type == 1u) {
        int32_t  max_frame_num = 1 << sps->log2_max_frame_num;
        int32_t  frame_num_offset;
        int32_t  abs_frame_num;
        int32_t  expected_poc = 0;
        int32_t  top_poc, bot_poc;
        uint32_t i;

        if (sh->is_idr)
            frame_num_offset = 0;
        else if (dpb->prev_frame_num > (int32_t)sh->frame_num)
            frame_num_offset = dpb->prev_frame_num_offset + max_frame_num;
        else
            frame_num_offset = dpb->prev_frame_num_offset;

        if (sps->num_ref_frames_in_poc_cycle != 0u)
            abs_frame_num = frame_num_offset + (int32_t)sh->frame_num;
        else
            abs_frame_num = 0;

        if (sh->nal_ref_idc == 0u && abs_frame_num > 0)
            abs_frame_num--;

        if (abs_frame_num > 0) {
            int32_t cycle_len = (int32_t)sps->num_ref_frames_in_poc_cycle;
            int32_t cycle_cnt = (abs_frame_num - 1) / cycle_len;
            int32_t in_cycle  = (abs_frame_num - 1) % cycle_len;
            int32_t delta_per_cycle = 0;

            for (i = 0u; i < (uint32_t)sps->num_ref_frames_in_poc_cycle; i++)
                delta_per_cycle += sps->offset_for_ref_frame[i];

            expected_poc = cycle_cnt * delta_per_cycle;
            for (i = 0u; i <= (uint32_t)in_cycle; i++)
                expected_poc += sps->offset_for_ref_frame[i];
        }

        if (sh->nal_ref_idc == 0u)
            expected_poc += sps->offset_for_non_ref_pic;

        top_poc = expected_poc + sh->delta_pic_order_cnt[0];
        bot_poc = top_poc + sps->offset_for_top_to_bottom + sh->delta_pic_order_cnt[1];
        poc = (top_poc < bot_poc) ? top_poc : bot_poc;

        dpb->prev_frame_num        = (int32_t)sh->frame_num;
        dpb->prev_frame_num_offset = frame_num_offset;
    } else {
        /* POC type 2 (Clause 8.2.1.3) */
        int32_t max_frame_num = 1 << sps->log2_max_frame_num;
        int32_t frame_num_offset;

        if (sh->is_idr) {
            frame_num_offset = 0;
            poc = 0;
        } else {
            if (dpb->prev_frame_num > (int32_t)sh->frame_num)
                frame_num_offset = dpb->prev_frame_num_offset + max_frame_num;
            else
                frame_num_offset = dpb->prev_frame_num_offset;
            if (sh->nal_ref_idc == 0u)
                poc = 2 * (frame_num_offset + (int32_t)sh->frame_num) - 1;
            else
                poc = 2 * (frame_num_offset + (int32_t)sh->frame_num);
        }

        dpb->prev_frame_num        = (int32_t)sh->frame_num;
        dpb->prev_frame_num_offset = frame_num_offset;
    }

    return poc;
}

int c64avc_dpb_start_pic(c64avc_dec_t *dec, const c64avc_slice_hdr_t *sh, uint32_t ts)
{
    c64avc_dpb_t       *dpb;
    const c64avc_pps_t *pps;
    const c64avc_sps_t *sps;
    c64avc_dpb_pic_t   *cur;
    uint32_t            need_y_bytes;
    uint32_t            slot_y_bytes;
    int                 slot = -1;
    uint32_t            i;
    uint32_t            best_ord;
    int32_t             poc;

    if (!dec || !sh)
        return C64AVC_ERR_PARAM;

    if (sh->pps_id >= C64AVC_MAX_PPS || !dec->pps[sh->pps_id].valid)
        return C64AVC_ERR_NO_PPS;
    pps = &dec->pps[sh->pps_id];
    if (pps->sps_id >= C64AVC_MAX_SPS || !dec->sps[pps->sps_id].valid)
        return C64AVC_ERR_NO_SPS;
    sps = &dec->sps[pps->sps_id];

    dpb = &dec->dpb;
    if (!dpb->pics[0].base_y || !dpb->pics[0].base_uv)
        return C64AVC_ERR_MEM;

    need_y_bytes = C64AVC_DPB_STRIDE_Y * ((uint32_t)sps->mb_h * 16u + 2u * C64AVC_PAD_Y);
    slot_y_bytes = (uint32_t)(dpb->pics[0].base_uv - dpb->pics[0].base_y);
    if (need_y_bytes > slot_y_bytes)
        return C64AVC_ERR_MEM;

    poc = dpb_compute_poc(dpb, sps, sh);

    /* 1. Prefer a completely free slot */
    for (i = 0u; i < C64AVC_MAX_DPB; i++) {
        if (dpb->pics[i].in_use == 0u) {
            slot = (int)i;
            break;
        }
    }

    /* 2. Else evict oldest non-reference slot (in_use == 3) */
    if (slot < 0) {
        best_ord = 0xffffffffu;
        for (i = 0u; i < C64AVC_MAX_DPB; i++) {
            if (dpb->pics[i].in_use == 3u && dpb->pics[i].decode_order <= best_ord) {
                best_ord = dpb->pics[i].decode_order;
                slot = (int)i;
            }
        }
    }

    /* 3. Else evict oldest short-term reference slot (in_use == 1) */
    if (slot < 0) {
        best_ord = 0xffffffffu;
        for (i = 0u; i < C64AVC_MAX_DPB; i++) {
            if (dpb->pics[i].in_use == 1u && dpb->pics[i].decode_order <= best_ord) {
                best_ord = dpb->pics[i].decode_order;
                slot = (int)i;
            }
        }
    }

    /* 4. Defensive fallback: evict oldest slot overall */
    if (slot < 0) {
        best_ord = 0xffffffffu;
        slot = 0;
        for (i = 0u; i < C64AVC_MAX_DPB; i++) {
            if (dpb->pics[i].decode_order <= best_ord) {
                best_ord = dpb->pics[i].decode_order;
                slot = (int)i;
            }
        }
    }

    dpb->cur_slot = (uint8_t)slot;
    cur = &dpb->pics[slot];
    cur->in_use              = 3u; /* current / non-ref until finish_pic */
    cur->frame_num           = sh->frame_num;
    cur->frame_num_wrap      = (int32_t)sh->frame_num;
    cur->pic_num             = (int32_t)sh->frame_num;
    cur->long_term_frame_idx = -1;
    cur->long_term_pic_num   = -1;
    cur->poc                 = poc;
    cur->ts                  = ts;
    cur->decode_order        = ++dpb->decode_cnt;

    return C64AVC_OK;
}

void c64avc_dpb_build_ref_list(c64avc_dec_t *dec, const c64avc_slice_hdr_t *sh)
{
    c64avc_dpb_t       *dpb;
    const c64avc_pps_t *pps;
    const c64avc_sps_t *sps;
    uint8_t             st[C64AVC_MAX_DPB];
    uint8_t             lt[C64AVC_MAX_DPB];
    uint32_t            st_cnt = 0u;
    uint32_t            lt_cnt = 0u;
    uint8_t             list[17];
    uint32_t            num_active;
    uint32_t            i, j, k;
    int32_t             max_pic_num;
    int32_t             curr_pic_num;
    int32_t             pic_num_pred;
    uint32_t            ref_idx_l0;
    uint32_t            out_len;

    if (!dec || !sh)
        return;

    dpb = &dec->dpb;
    dpb->ref_list_l0_len = 0u;

    if (sh->slice_type == SLICE_I)
        return;

    if (sh->pps_id >= C64AVC_MAX_PPS || !dec->pps[sh->pps_id].valid)
        return;
    pps = &dec->pps[sh->pps_id];
    if (pps->sps_id >= C64AVC_MAX_SPS || !dec->sps[pps->sps_id].valid)
        return;
    sps = &dec->sps[pps->sps_id];

    max_pic_num  = 1 << sps->log2_max_frame_num;
    curr_pic_num = (int32_t)sh->frame_num;

    /* Clause 8.2.4.1: update PicNum (ST) and LongTermPicNum (LT) */
    dpb_update_pic_nums(dpb, sps, curr_pic_num);

    /* Collect short-term and long-term reference pictures */
    for (i = 0u; i < C64AVC_MAX_DPB; i++) {
        if (i == (uint32_t)dpb->cur_slot)
            continue;
        if (dpb->pics[i].in_use == 1u)
            st[st_cnt++] = (uint8_t)i;
        else if (dpb->pics[i].in_use == 2u)
            lt[lt_cnt++] = (uint8_t)i;
    }

    /* Clause 8.2.4.2.1: sort short-term descending by PicNum */
    for (i = 1u; i < st_cnt; i++) {
        uint8_t key = st[i];
        int32_t key_pn = dpb->pics[key].pic_num;
        j = i;
        while (j > 0u && dpb->pics[st[j - 1u]].pic_num < key_pn) {
            st[j] = st[j - 1u];
            j--;
        }
        st[j] = key;
    }

    /* Sort long-term ascending by LongTermPicNum */
    for (i = 1u; i < lt_cnt; i++) {
        uint8_t key = lt[i];
        int32_t key_lt = dpb->pics[key].long_term_pic_num;
        j = i;
        while (j > 0u && dpb->pics[lt[j - 1u]].long_term_pic_num > key_lt) {
            lt[j] = lt[j - 1u];
            j--;
        }
        lt[j] = key;
    }

    /* Build initial RefPicList0 (0xff = empty sentinel) */
    memset(list, 0xff, sizeof(list));
    out_len = 0u;
    for (i = 0u; i < st_cnt && out_len < 16u; i++)
        list[out_len++] = st[i];
    for (i = 0u; i < lt_cnt && out_len < 16u; i++)
        list[out_len++] = lt[i];

    num_active = (uint32_t)sh->num_ref_idx_l0_active;
    if (num_active > 16u)
        num_active = 16u;

    /* Clause 8.2.4.3.1: apply ref_pic_list_modification (idc 0, 1, 2) */
    pic_num_pred = curr_pic_num;
    ref_idx_l0   = 0u;
    for (k = 0u; k < (uint32_t)sh->rplm_count; k++) {
        uint8_t  idc = sh->rplm[k].idc;
        uint32_t val = sh->rplm[k].val;
        int      found = -1;

        if (idc == 0u || idc == 1u) {
            int32_t abs_diff = (int32_t)(val + 1u);
            int32_t pn_no_wrap;
            int32_t pn_curr;

            if (idc == 0u) {
                pn_no_wrap = pic_num_pred - abs_diff;
                if (pn_no_wrap < 0)
                    pn_no_wrap += max_pic_num;
            } else {
                pn_no_wrap = pic_num_pred + abs_diff;
                if (pn_no_wrap >= max_pic_num)
                    pn_no_wrap -= max_pic_num;
            }
            pic_num_pred = pn_no_wrap;

            if (pn_no_wrap > curr_pic_num)
                pn_curr = pn_no_wrap - max_pic_num;
            else
                pn_curr = pn_no_wrap;

            for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                if (i != (uint32_t)dpb->cur_slot &&
                    dpb->pics[i].in_use == 1u &&
                    dpb->pics[i].pic_num == pn_curr) {
                    found = (int)i;
                    break;
                }
            }
        } else if (idc == 2u) {
            int32_t lt_pn = (int32_t)val;
            for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                if (i != (uint32_t)dpb->cur_slot &&
                    dpb->pics[i].in_use == 2u &&
                    dpb->pics[i].long_term_pic_num == lt_pn) {
                    found = (int)i;
                    break;
                }
            }
        }

        if (found >= 0 && ref_idx_l0 < num_active) {
            uint32_t c, n;
            /* Shift list[ref_idx_l0 .. num_active - 1] right by 1 */
            for (c = num_active; c > ref_idx_l0; c--)
                list[c] = list[c - 1u];
            list[ref_idx_l0] = (uint8_t)found;
            ref_idx_l0++;

            /* Remove later duplicate of the inserted picture */
            n = ref_idx_l0;
            for (c = ref_idx_l0; c <= num_active; c++) {
                if (list[c] != (uint8_t)found)
                    list[n++] = list[c];
            }
            while (n <= num_active)
                list[n++] = 0xffu;
        }
    }

    /* Copy active entries into dpb->ref_list_l0; guard unused slots against OOB */
    out_len = 0u;
    for (i = 0u; i < num_active; i++) {
        if (list[i] < C64AVC_MAX_DPB) {
            dpb->ref_list_l0[out_len++] = list[i];
        } else if (out_len > 0u) {
            /* Missing ref in damaged stream: fall back to first valid ref */
            dpb->ref_list_l0[i] = dpb->ref_list_l0[0];
        }
    }
    dpb->ref_list_l0_len = (uint8_t)out_len;

    /* Fill remaining slots safely */
    for (i = out_len; i < 16u; i++)
        dpb->ref_list_l0[i] = (out_len > 0u) ? dpb->ref_list_l0[0] : 0u;
}

void c64avc_dpb_finish_pic(c64avc_dec_t *dec, const c64avc_slice_hdr_t *sh)
{
    c64avc_dpb_t       *dpb;
    const c64avc_pps_t *pps;
    const c64avc_sps_t *sps;
    c64avc_dpb_pic_t   *cur;
    uint32_t            i, k;
    int                 cur_marked_lt = 0;
    int                 had_mmco5     = 0;

    if (!dec || !sh)
        return;

    dpb = &dec->dpb;
    cur = &dpb->pics[dpb->cur_slot];

    /* Non-reference picture stays in_use == 3 */
    if (sh->nal_ref_idc == 0u)
        return;

    /* IDR picture marking (Clause 8.2.5.1) */
    if (sh->is_idr) {
        for (i = 0u; i < C64AVC_MAX_DPB; i++) {
            if (i == (uint32_t)dpb->cur_slot)
                continue;
            dpb->pics[i].in_use              = 0u;
            dpb->pics[i].long_term_frame_idx = -1;
            dpb->pics[i].long_term_pic_num   = -1;
        }
        if (sh->long_term_reference) {
            cur->in_use                  = 2u;
            cur->long_term_frame_idx     = 0;
            cur->long_term_pic_num       = 0;
            dpb->max_long_term_frame_idx = 0;
        } else {
            cur->in_use                  = 1u;
            cur->long_term_frame_idx     = -1;
            cur->long_term_pic_num       = -1;
            dpb->max_long_term_frame_idx = -1;
        }
        return;
    }

    if (sh->pps_id >= C64AVC_MAX_PPS || !dec->pps[sh->pps_id].valid)
        return;
    pps = &dec->pps[sh->pps_id];
    if (pps->sps_id >= C64AVC_MAX_SPS || !dec->sps[pps->sps_id].valid)
        return;
    sps = &dec->sps[pps->sps_id];

    /* Ensure PicNum / FrameNumWrap / LongTermPicNum are current (e.g. non-IDR I-slices) */
    dpb_update_pic_nums(dpb, sps, (int32_t)sh->frame_num);

    if (!sh->adaptive_ref_pic_marking) {
        /* Sliding window reference picture marking (Clause 8.2.5.3) */
        uint32_t num_st = 0u;
        uint32_t num_lt = 0u;
        uint32_t max_refs = (sps->max_num_ref_frames > 0u) ? (uint32_t)sps->max_num_ref_frames : 1u;
        if (max_refs > C64AVC_MAX_REFS)
            max_refs = C64AVC_MAX_REFS;

        for (i = 0u; i < C64AVC_MAX_DPB; i++) {
            if (i == (uint32_t)dpb->cur_slot)
                continue;
            if (dpb->pics[i].in_use == 1u)
                num_st++;
            else if (dpb->pics[i].in_use == 2u)
                num_lt++;
        }

        while (num_st + num_lt >= max_refs && num_st > 0u) {
            int     oldest = -1;
            int32_t min_fnw = 0x7fffffff;
            for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                if (i != (uint32_t)dpb->cur_slot &&
                    dpb->pics[i].in_use == 1u &&
                    dpb->pics[i].frame_num_wrap < min_fnw) {
                    min_fnw = dpb->pics[i].frame_num_wrap;
                    oldest = (int)i;
                }
            }
            if (oldest < 0)
                break;
            dpb->pics[oldest].in_use              = 0u;
            dpb->pics[oldest].long_term_frame_idx = -1;
            num_st--;
        }
    } else {
        /* Adaptive memory control decoded reference picture marking (Clause 8.2.5.4) */
        int32_t curr_pic_num = (int32_t)sh->frame_num;

        for (k = 0u; k < (uint32_t)sh->mmco_count; k++) {
            uint8_t  op   = sh->mmco[k].op;
            uint32_t arg1 = sh->mmco[k].arg1;
            uint32_t arg2 = sh->mmco[k].arg2;

            if (op == 1u) {
                /* Mark a short-term reference picture as unused for reference */
                int32_t pic_num_x = curr_pic_num - (int32_t)(arg1 + 1u);
                for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                    if (i != (uint32_t)dpb->cur_slot &&
                        dpb->pics[i].in_use == 1u &&
                        dpb->pics[i].pic_num == pic_num_x) {
                        dpb->pics[i].in_use = 0u;
                        break;
                    }
                }
            } else if (op == 2u) {
                /* Mark a long-term reference picture as unused for reference */
                int32_t lt_pn = (int32_t)arg1;
                for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                    if (i != (uint32_t)dpb->cur_slot &&
                        dpb->pics[i].in_use == 2u &&
                        dpb->pics[i].long_term_pic_num == lt_pn) {
                        dpb->pics[i].in_use              = 0u;
                        dpb->pics[i].long_term_frame_idx = -1;
                        dpb->pics[i].long_term_pic_num   = -1;
                        break;
                    }
                }
            } else if (op == 3u) {
                /* Assign a long-term frame index to a short-term reference picture */
                int32_t pic_num_x = curr_pic_num - (int32_t)(arg1 + 1u);
                int32_t lt_idx    = (int32_t)arg2;
                for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                    if (i != (uint32_t)dpb->cur_slot &&
                        dpb->pics[i].in_use == 2u &&
                        dpb->pics[i].long_term_frame_idx == lt_idx) {
                        dpb->pics[i].in_use              = 0u;
                        dpb->pics[i].long_term_frame_idx = -1;
                        dpb->pics[i].long_term_pic_num   = -1;
                    }
                }
                for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                    if (i != (uint32_t)dpb->cur_slot &&
                        dpb->pics[i].in_use == 1u &&
                        dpb->pics[i].pic_num == pic_num_x) {
                        dpb->pics[i].in_use              = 2u;
                        dpb->pics[i].long_term_frame_idx = lt_idx;
                        dpb->pics[i].long_term_pic_num   = lt_idx;
                        break;
                    }
                }
            } else if (op == 4u) {
                /* Specify max_long_term_frame_idx and unmark higher LT refs */
                dpb->max_long_term_frame_idx = (int32_t)arg1 - 1;
                for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                    if (i != (uint32_t)dpb->cur_slot &&
                        dpb->pics[i].in_use == 2u &&
                        dpb->pics[i].long_term_frame_idx > dpb->max_long_term_frame_idx) {
                        dpb->pics[i].in_use              = 0u;
                        dpb->pics[i].long_term_frame_idx = -1;
                        dpb->pics[i].long_term_pic_num   = -1;
                    }
                }
            } else if (op == 5u) {
                /* Mark all reference pictures as unused for reference */
                for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                    if (i == (uint32_t)dpb->cur_slot)
                        continue;
                    if (dpb->pics[i].in_use == 1u || dpb->pics[i].in_use == 2u) {
                        dpb->pics[i].in_use              = 0u;
                        dpb->pics[i].long_term_frame_idx = -1;
                        dpb->pics[i].long_term_pic_num   = -1;
                    }
                }
                dpb->max_long_term_frame_idx = -1;
                had_mmco5 = 1;
            } else if (op == 6u) {
                /* Mark current picture as used for long-term reference */
                int32_t lt_idx = (int32_t)arg1;
                for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                    if (i != (uint32_t)dpb->cur_slot &&
                        dpb->pics[i].in_use == 2u &&
                        dpb->pics[i].long_term_frame_idx == lt_idx) {
                        dpb->pics[i].in_use              = 0u;
                        dpb->pics[i].long_term_frame_idx = -1;
                        dpb->pics[i].long_term_pic_num   = -1;
                    }
                }
                cur->in_use              = 2u;
                cur->long_term_frame_idx = lt_idx;
                cur->long_term_pic_num   = lt_idx;
                cur_marked_lt = 1;
            }
        }
    }

    if (!cur_marked_lt) {
        cur->in_use              = 1u;
        cur->long_term_frame_idx = -1;
        cur->long_term_pic_num   = -1;
    }

    if (had_mmco5) {
        cur->frame_num             = 0u;
        cur->frame_num_wrap        = 0;
        cur->pic_num               = 0;
        cur->poc                   = 0;
        dpb->prev_frame_num        = 0;
        dpb->prev_frame_num_offset = 0;
        dpb->prev_poc_msb          = 0;
        dpb->prev_poc_lsb          = 0;
    }

    /* Guarantee at least one slot remains available for the next picture */
    {
        uint32_t total_refs = 0u;
        for (i = 0u; i < C64AVC_MAX_DPB; i++) {
            if (dpb->pics[i].in_use == 1u || dpb->pics[i].in_use == 2u)
                total_refs++;
        }
        while (total_refs > C64AVC_MAX_REFS) {
            int     oldest = -1;
            int32_t min_fnw = 0x7fffffff;
            for (i = 0u; i < C64AVC_MAX_DPB; i++) {
                if (i != (uint32_t)dpb->cur_slot &&
                    dpb->pics[i].in_use == 1u &&
                    dpb->pics[i].frame_num_wrap < min_fnw) {
                    min_fnw = dpb->pics[i].frame_num_wrap;
                    oldest = (int)i;
                }
            }
            if (oldest < 0)
                break;
            dpb->pics[oldest].in_use = 0u;
            total_refs--;
        }
    }
}

void c64avc_dpb_pad_rows(c64avc_dpb_pic_t *pic, uint32_t width, uint32_t height,
                         uint32_t y_start, uint32_t n_rows)
{
    uint32_t y_end;
    uint32_t uv_h;
    uint32_t uv_start;
    uint32_t uv_end;
    uint32_t r;
    uint32_t full_row_bytes;

    if (!pic || !pic->y || !pic->uv || width < 2u || height < 2u || n_rows == 0u || y_start >= height)
        return;

    y_end = y_start + n_rows;
    if (y_end > height)
        y_end = height;

    /* Left & right luma padding (32 px each side) */
    for (r = y_start; r < y_end; r++) {
        uint8_t *row = pic->y + r * C64AVC_DPB_STRIDE_Y;
        memset(row - C64AVC_PAD_Y, row[0], C64AVC_PAD_Y);
        memset(row + width, row[width - 1u], C64AVC_PAD_Y);
    }

    /* Left & right NV12 chroma padding (16 CbCr pairs = 32 bytes each side) */
    uv_h     = height >> 1;
    uv_start = y_start >> 1;
    uv_end   = (y_end + 1u) >> 1;
    if (uv_end > uv_h)
        uv_end = uv_h;

    for (r = uv_start; r < uv_end; r++) {
        uint8_t *row   = pic->uv + r * C64AVC_DPB_STRIDE_UV;
        uint8_t *left  = row - C64AVC_PAD_Y;
        uint8_t *right = row + width;
        uint8_t  l_cb  = row[0];
        uint8_t  l_cr  = row[1];
        uint8_t  r_cb  = row[width - 2u];
        uint8_t  r_cr  = row[width - 1u];
        uint32_t k;

        for (k = 0u; k < C64AVC_PAD_UV; k++) {
            left[k * 2u]       = l_cb;
            left[k * 2u + 1u]  = l_cr;
            right[k * 2u]      = r_cb;
            right[k * 2u + 1u] = r_cr;
        }
    }

    full_row_bytes = width + 2u * C64AVC_PAD_Y;

    /* Top padding: 32 Y rows and 16 UV rows */
    if (y_start == 0u) {
        const uint8_t *src_y  = pic->y  - C64AVC_PAD_Y;
        const uint8_t *src_uv = pic->uv - C64AVC_PAD_Y;
        for (r = 1u; r <= C64AVC_PAD_Y; r++)
            memcpy(pic->y - r * C64AVC_DPB_STRIDE_Y - C64AVC_PAD_Y, src_y, full_row_bytes);
        for (r = 1u; r <= C64AVC_PAD_UV; r++)
            memcpy(pic->uv - r * C64AVC_DPB_STRIDE_UV - C64AVC_PAD_Y, src_uv, full_row_bytes);
    }

    /* Bottom padding: 32 Y rows and 16 UV rows */
    if (y_end >= height) {
        const uint8_t *src_y  = pic->y  + (height - 1u) * C64AVC_DPB_STRIDE_Y  - C64AVC_PAD_Y;
        const uint8_t *src_uv = pic->uv + (uv_h - 1u)   * C64AVC_DPB_STRIDE_UV - C64AVC_PAD_Y;
        for (r = 0u; r < C64AVC_PAD_Y; r++)
            memcpy(pic->y + (height + r) * C64AVC_DPB_STRIDE_Y - C64AVC_PAD_Y,
                   src_y, full_row_bytes);
        for (r = 0u; r < C64AVC_PAD_UV; r++)
            memcpy(pic->uv + (uv_h + r) * C64AVC_DPB_STRIDE_UV - C64AVC_PAD_Y,
                   src_uv, full_row_bytes);
    }
}
