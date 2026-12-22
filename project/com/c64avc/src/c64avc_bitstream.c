/*
 * c64avc_bitstream.c: NAL RBSP unescape, Exp-Golomb, SPS/VUI, PPS, and Slice Header parser.
 * Strict C89 + <stdint.h> for TI CGT 7.4.24 (-mv6400 --gcc) and host gcc. Cold path (SDRAM).
 */
#include <string.h>

#ifdef _TMS320C6X
#include <c6x.h>
#endif

#include "c64avc_internal.h"

/* ---------------- Bitstream Reader ---------------- */

typedef struct c64_bs {
    const uint8_t *buf;
    uint32_t       len_bytes;
    uint32_t       bit_pos;
    uint32_t       total_bits;
    int            err;
} c64_bs_t;

static void bs_init(c64_bs_t *bs, const uint8_t *buf, uint32_t len_bytes)
{
    bs->buf = buf;
    bs->len_bytes = len_bytes;
    bs->bit_pos = 0u;
    if (len_bytes > 0x1fffffffu) {
        bs->total_bits = 0u;
        bs->err = 1;
    } else {
        bs->total_bits = len_bytes << 3;
        bs->err = 0;
    }
}

static uint32_t bs_read1(c64_bs_t *bs)
{
    uint32_t b;
    if (bs->bit_pos >= bs->total_bits) {
        bs->err = 1;
        return 0u;
    }
    b = (uint32_t)((bs->buf[bs->bit_pos >> 3] >> (7u - (bs->bit_pos & 7u))) & 1u);
    bs->bit_pos++;
    return b;
}

static uint32_t bs_read_u(c64_bs_t *bs, uint32_t n)
{
    uint32_t v = 0u;
    uint32_t i;
    if (n == 0u)
        return 0u;
    if (n > 32u || bs->bit_pos + n > bs->total_bits) {
        bs->err = 1;
        bs->bit_pos = bs->total_bits;
        return 0u;
    }
    for (i = 0u; i < n; i++)
        v = (v << 1) | bs_read1(bs);
    return v;
}

static void bs_skip(c64_bs_t *bs, uint32_t n)
{
    if (bs->bit_pos + n > bs->total_bits || n > bs->total_bits) {
        bs->err = 1;
        bs->bit_pos = bs->total_bits;
        return;
    }
    bs->bit_pos += n;
}

static uint32_t bs_read_ue(c64_bs_t *bs)
{
    uint32_t zeros = 0u;
    uint32_t suffix;
    while (1) {
        if (bs->bit_pos >= bs->total_bits) {
            bs->err = 1;
            return 0u;
        }
        if (bs_read1(bs) != 0u)
            break;
        zeros++;
        if (zeros > 31u) {
            bs->err = 1;
            return 0u;
        }
    }
    if (zeros == 0u)
        return 0u;
    if (zeros == 31u) {
        suffix = bs_read_u(bs, 31u);
        if (bs->err)
            return 0u;
        return 0x7fffffffu + suffix;
    }
    suffix = bs_read_u(bs, zeros);
    if (bs->err)
        return 0u;
    return ((1u << zeros) - 1u) + suffix;
}

static int32_t bs_read_se(c64_bs_t *bs)
{
    uint32_t k = bs_read_ue(bs);
    if (bs->err || k == 0u)
        return 0;
    if (k & 1u)
        return (int32_t)(((k - 1u) >> 1) + 1u);
    return -(int32_t)(k >> 1);
}

/* H.264 Clause 7.2: more_rbsp_data() */
static int bs_more_rbsp_data(const c64_bs_t *bs)
{
    uint32_t end_byte;
    uint8_t  last;
    uint32_t tz;
    uint32_t rbsp_end_bit;

    if (bs->err || bs->len_bytes == 0u || bs->bit_pos >= bs->total_bits)
        return 0;

    end_byte = bs->len_bytes;
    while (end_byte > 0u && bs->buf[end_byte - 1u] == 0u)
        end_byte--;
    if (end_byte == 0u)
        return 0;
    end_byte--;

    last = bs->buf[end_byte];
    tz = 0u;
    while (((last >> tz) & 1u) == 0u)
        tz++;

    rbsp_end_bit = (end_byte << 3) + (7u - tz);
    return bs->bit_pos < rbsp_end_bit;
}

/* ---------------- NAL -> RBSP ---------------- */

uint32_t c64avc_nal_to_rbsp(const uint8_t *nal, uint32_t nal_len, uint8_t *rbsp, uint32_t rbsp_cap)
{
    uint32_t i = 1u;
    uint32_t out = 0u;
    uint32_t zeros = 0u;

    if (!nal || !rbsp || nal_len <= 1u || rbsp_cap == 0u)
        return 0u;

    /* Fast path: when rbsp_cap can hold the worst-case (unstripped) payload, scan 4 bytes/iter */
    if (rbsp_cap >= nal_len - 1u) {
        while (i + 4u <= nal_len) {
            uint32_t w;
#ifdef _TMS320C6X
            w = _mem4_const(nal + i);
            if (zeros == 0u && _cmpeq4((int)w, 0) == 0) {
                _mem4(rbsp + out) = w;
                i += 4u;
                out += 4u;
                continue;
            }
#else
            memcpy(&w, nal + i, 4u);
            if (zeros == 0u && (((w - 0x01010101u) & ~w & 0x80808080u) == 0u)) {
                memcpy(rbsp + out, &w, 4u);
                i += 4u;
                out += 4u;
                continue;
            }
#endif
            /* Byte-step until next non-zero or end of this 4-byte window */
            {
                uint32_t end = i + 4u;
                for (; i < end; i++) {
                    uint8_t b = nal[i];
                    if (zeros >= 2u && b == 0x03u) {
                        zeros = 0u;
                        continue;
                    }
                    rbsp[out++] = b;
                    zeros = (b == 0u) ? (zeros + 1u) : 0u;
                }
            }
        }
        for (; i < nal_len; i++) {
            uint8_t b = nal[i];
            if (zeros >= 2u && b == 0x03u) {
                zeros = 0u;
                continue;
            }
            rbsp[out++] = b;
            zeros = (b == 0u) ? (zeros + 1u) : 0u;
        }
        return out;
    }

    for (; i < nal_len; i++) {
        uint8_t b = nal[i];
        if (zeros >= 2u && b == 0x03u) {
            zeros = 0u;
            continue;
        }
        if (out >= rbsp_cap)
            return 0u;
        rbsp[out++] = b;
        if (b == 0u)
            zeros++;
        else
            zeros = 0u;
    }
    return out;
}

/* ---------------- Scaling Lists (Clause 7.3.2.1.1 / Table 7-2) ---------------- */

/*
 * Scaling lists are stored in raster order for direct elementwise indexing in inverse quant.
 * Copy a default scaling table into raster order, handling either Table 7-3/7-4 zigzag order
 * (where symmetric default tables have tbl[1] == tbl[2]) or pre-unzigzagged raster order.
 */
static void copy_default_scaling(uint8_t *dst, const uint8_t *def_tbl, uint32_t size,
                                 const uint8_t *zigzag)
{
    uint32_t j;
    if (def_tbl[1] == def_tbl[2]) {
        for (j = 0u; j < size; j++)
            dst[zigzag[j]] = def_tbl[j];
    } else {
        memcpy(dst, def_tbl, size);
    }
}

static void parse_scaling_list(c64_bs_t *bs, uint8_t *dst, uint32_t size,
                               const uint8_t *zigzag, int *use_default)
{
    int32_t  last_scale = 8;
    int32_t  next_scale = 8;
    uint32_t j;

    *use_default = 0;
    for (j = 0u; j < size; j++) {
        if (next_scale != 0) {
            int32_t delta_scale = bs_read_se(bs);
            if (bs->err)
                return;
            next_scale = (last_scale + delta_scale + 256) & 255;
            if (j == 0u && next_scale == 0) {
                *use_default = 1;
                return;
            }
        }
        last_scale = (next_scale == 0) ? last_scale : next_scale;
        dst[zigzag[j]] = (uint8_t)last_scale;
    }
}

/* Parse 6 4x4 + n8x8 (0 or 2) 8x8 scaling lists with Table 7-2 Fallback Rule A or B. */
static void parse_scaling_matrices(c64_bs_t *bs,
                                   uint8_t dst4[6][16], uint8_t dst8[2][64],
                                   const uint8_t sps4[6][16], const uint8_t sps8[2][64],
                                   int use_rule_b, int parse_8x8)
{
    int i;

    for (i = 0; i < 6; i++) {
        uint32_t present = bs_read1(bs);
        if (bs->err)
            return;
        if (present) {
            int use_def = 0;
            parse_scaling_list(bs, dst4[i], 16u, c64avc_zigzag_4x4, &use_def);
            if (bs->err)
                return;
            if (use_def) {
                copy_default_scaling(dst4[i],
                                     (i < 3) ? c64avc_default_scale_4x4_intra
                                             : c64avc_default_scale_4x4_inter,
                                     16u, c64avc_zigzag_4x4);
            }
        } else {
            if (i == 0) {
                if (use_rule_b)
                    memcpy(dst4[0], sps4[0], 16u);
                else
                    copy_default_scaling(dst4[0], c64avc_default_scale_4x4_intra,
                                         16u, c64avc_zigzag_4x4);
            } else if (i == 3) {
                if (use_rule_b)
                    memcpy(dst4[3], sps4[3], 16u);
                else
                    copy_default_scaling(dst4[3], c64avc_default_scale_4x4_inter,
                                         16u, c64avc_zigzag_4x4);
            } else {
                memcpy(dst4[i], dst4[i - 1], 16u);
            }
        }
    }

    if (parse_8x8) {
        for (i = 0; i < 2; i++) {
            uint32_t present = bs_read1(bs);
            if (bs->err)
                return;
            if (present) {
                int use_def = 0;
                parse_scaling_list(bs, dst8[i], 64u, c64avc_zigzag_8x8, &use_def);
                if (bs->err)
                    return;
                if (use_def) {
                    copy_default_scaling(dst8[i],
                                         (i == 0) ? c64avc_default_scale_8x8_intra
                                                  : c64avc_default_scale_8x8_inter,
                                         64u, c64avc_zigzag_8x8);
                }
            } else {
                if (use_rule_b) {
                    memcpy(dst8[i], sps8[i], 64u);
                } else {
                    copy_default_scaling(dst8[i],
                                         (i == 0) ? c64avc_default_scale_8x8_intra
                                                  : c64avc_default_scale_8x8_inter,
                                         64u, c64avc_zigzag_8x8);
                }
            }
        }
    }
}

/* ---------------- HRD & VUI Parser (Annex E) ---------------- */

static int skip_hrd_parameters(c64_bs_t *bs)
{
    uint32_t cpb_cnt_minus1;
    uint32_t i;

    cpb_cnt_minus1 = bs_read_ue(bs);
    if (bs->err || cpb_cnt_minus1 > 31u)
        return C64AVC_ERR_BITSTREAM;

    bs_skip(bs, 8u); /* bit_rate_scale(4), cpb_size_scale(4) */
    for (i = 0u; i <= cpb_cnt_minus1; i++) {
        (void)bs_read_ue(bs); /* bit_rate_value_minus1 */
        (void)bs_read_ue(bs); /* cpb_size_value_minus1 */
        (void)bs_read1(bs);   /* cbr_flag */
        if (bs->err)
            return C64AVC_ERR_BITSTREAM;
    }
    bs_skip(bs, 20u); /* 4 x 5-bit delay/offset length fields */
    return bs->err ? C64AVC_ERR_BITSTREAM : C64AVC_OK;
}

static int parse_vui(c64_bs_t *bs, c64avc_sps_t *sps)
{
    uint32_t nal_hrd = 0u;
    uint32_t vcl_hrd = 0u;

    sps->vui_present = 1u;

    if (bs_read1(bs)) { /* aspect_ratio_info_present_flag */
        uint32_t ar_idc = bs_read_u(bs, 8u);
        if (ar_idc == 255u)
            bs_skip(bs, 32u); /* sar_width(16), sar_height(16) */
    }
    if (bs_read1(bs)) /* overscan_info_present_flag */
        bs_skip(bs, 1u);

    if (bs_read1(bs)) { /* video_signal_type_present_flag */
        sps->video_format = (uint8_t)bs_read_u(bs, 3u);
        sps->full_range   = (uint8_t)bs_read1(bs);
        if (bs_read1(bs)) { /* colour_description_present_flag */
            bs_skip(bs, 16u); /* colour_primaries(8), transfer_characteristics(8) */
            sps->matrix_coeffs = (uint8_t)bs_read_u(bs, 8u);
        }
    }
    if (bs_read1(bs)) { /* chroma_loc_info_present_flag */
        (void)bs_read_ue(bs);
        (void)bs_read_ue(bs);
    }
    if (bs_read1(bs)) { /* timing_info_present_flag */
        bs_skip(bs, 32u); /* num_units_in_tick */
        bs_skip(bs, 32u); /* time_scale */
        bs_skip(bs, 1u);  /* fixed_frame_rate_flag */
    }
    if (bs->err)
        return C64AVC_ERR_BITSTREAM;

    nal_hrd = bs_read1(bs);
    if (nal_hrd) {
        int rc = skip_hrd_parameters(bs);
        if (rc != C64AVC_OK)
            return rc;
    }
    vcl_hrd = bs_read1(bs);
    if (vcl_hrd) {
        int rc = skip_hrd_parameters(bs);
        if (rc != C64AVC_OK)
            return rc;
    }
    if (nal_hrd || vcl_hrd)
        bs_skip(bs, 1u); /* low_delay_hrd_flag */

    bs_skip(bs, 1u); /* pic_struct_present_flag */

    if (bs_read1(bs)) { /* bitstream_restriction_flag */
        bs_skip(bs, 1u);      /* motion_vectors_over_pic_boundaries_flag */
        (void)bs_read_ue(bs); /* max_bytes_per_pic_denom */
        (void)bs_read_ue(bs); /* max_bits_per_mb_denom */
        (void)bs_read_ue(bs); /* log2_max_mv_length_horizontal */
        (void)bs_read_ue(bs); /* log2_max_mv_length_vertical */
        (void)bs_read_ue(bs); /* max_num_reorder_frames */
        (void)bs_read_ue(bs); /* max_dec_frame_buffering */
    }
    return bs->err ? C64AVC_ERR_BITSTREAM : C64AVC_OK;
}

/* ---------------- SPS Parser (Clause 7.3.2.1.1) ---------------- */

int c64avc_parse_sps(c64avc_dec_t *dec, const uint8_t *rbsp, uint32_t rbsp_len)
{
    c64_bs_t     bs;
    c64avc_sps_t tmp;
    uint32_t     profile_idc;
    uint32_t     level_idc;
    uint32_t     sps_id;
    uint32_t     v;
    uint32_t     mb_w, mb_h;

    if (!dec || !rbsp || rbsp_len == 0u)
        return C64AVC_ERR_PARAM;

    bs_init(&bs, rbsp, rbsp_len);
    memset(&tmp, 0, sizeof(tmp));
    memset(tmp.scaling_list_4x4, 16, sizeof(tmp.scaling_list_4x4));
    memset(tmp.scaling_list_8x8, 16, sizeof(tmp.scaling_list_8x8));
    tmp.chroma_format_idc = 1u;
    tmp.video_format      = 5u; /* Unspecified */
    tmp.full_range        = 0u; /* Limited */
    tmp.matrix_coeffs     = 2u; /* Unspecified */

    profile_idc = bs_read_u(&bs, 8u);
    bs_skip(&bs, 8u); /* constraint_set flags + reserved_zero_2bits */
    level_idc = bs_read_u(&bs, 8u);
    sps_id = bs_read_ue(&bs);
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;

    if (sps_id > 31u)
        return C64AVC_ERR_BITSTREAM;
    if (sps_id >= C64AVC_MAX_SPS)
        return C64AVC_ERR_UNSUPPORTED;

    tmp.profile_idc = (uint8_t)profile_idc;
    tmp.level_idc   = (uint8_t)level_idc;

    if (profile_idc == 100u || profile_idc == 110u ||
        profile_idc == 122u || profile_idc == 244u) {
        uint32_t chroma_fmt = bs_read_ue(&bs);
        uint32_t bd_luma, bd_chroma, qpprime_bypass;

        if (chroma_fmt == 3u)
            bs_skip(&bs, 1u); /* separate_colour_plane_flag */
        bd_luma        = bs_read_ue(&bs);
        bd_chroma      = bs_read_ue(&bs);
        qpprime_bypass = bs_read1(&bs);
        if (bs.err)
            return C64AVC_ERR_BITSTREAM;

        if (chroma_fmt != 1u || bd_luma != 0u || bd_chroma != 0u || qpprime_bypass != 0u)
            return C64AVC_ERR_UNSUPPORTED;

        tmp.chroma_format_idc = (uint8_t)chroma_fmt;
        tmp.seq_scaling_matrix_present = (uint8_t)bs_read1(&bs);
        if (bs.err)
            return C64AVC_ERR_BITSTREAM;

        if (tmp.seq_scaling_matrix_present) {
            parse_scaling_matrices(&bs, tmp.scaling_list_4x4, tmp.scaling_list_8x8,
                                   tmp.scaling_list_4x4, tmp.scaling_list_8x8,
                                   0, 1);
            if (bs.err)
                return C64AVC_ERR_BITSTREAM;
        }
    } else if (profile_idc != 66u && profile_idc != 77u && profile_idc != 88u) {
        return C64AVC_ERR_UNSUPPORTED;
    }

    v = bs_read_ue(&bs); /* log2_max_frame_num_minus4 */
    if (bs.err || v > 12u)
        return C64AVC_ERR_BITSTREAM;
    tmp.log2_max_frame_num = (uint8_t)(v + 4u);

    v = bs_read_ue(&bs); /* pic_order_cnt_type */
    if (bs.err || v > 2u)
        return C64AVC_ERR_BITSTREAM;
    tmp.poc_type = (uint8_t)v;

    if (tmp.poc_type == 0u) {
        v = bs_read_ue(&bs); /* log2_max_pic_order_cnt_lsb_minus4 */
        if (bs.err || v > 12u)
            return C64AVC_ERR_BITSTREAM;
        tmp.log2_max_poc_lsb = (uint8_t)(v + 4u);
    } else if (tmp.poc_type == 1u) {
        uint32_t i, n;
        tmp.delta_pic_order_always_zero = (uint8_t)bs_read1(&bs);
        tmp.offset_for_non_ref_pic      = bs_read_se(&bs);
        tmp.offset_for_top_to_bottom    = bs_read_se(&bs);
        n = bs_read_ue(&bs);
        if (bs.err || n > 255u)
            return C64AVC_ERR_BITSTREAM;
        if (n > 16u)
            return C64AVC_ERR_UNSUPPORTED;
        tmp.num_ref_frames_in_poc_cycle = (uint8_t)n;
        for (i = 0u; i < n; i++)
            tmp.offset_for_ref_frame[i] = bs_read_se(&bs);
    }

    v = bs_read_ue(&bs); /* max_num_ref_frames */
    if (bs.err || v > 16u)
        return C64AVC_ERR_BITSTREAM;
    tmp.max_num_ref_frames = (uint8_t)v;

    tmp.gaps_in_frame_num_allowed = (uint8_t)bs_read1(&bs);

    mb_w = bs_read_ue(&bs) + 1u;
    mb_h = bs_read_ue(&bs) + 1u;
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;
    if (mb_w == 0u || mb_h == 0u || mb_w > C64AVC_MAX_MB_W || mb_h > C64AVC_MAX_MB_H)
        return C64AVC_ERR_UNSUPPORTED;
    tmp.mb_w = (uint16_t)mb_w;
    tmp.mb_h = (uint16_t)mb_h;

    tmp.frame_mbs_only = (uint8_t)bs_read1(&bs);
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;
    if (tmp.frame_mbs_only != 1u)
        return C64AVC_ERR_UNSUPPORTED;

    tmp.direct_8x8_inference = (uint8_t)bs_read1(&bs);

    tmp.frame_cropping = (uint8_t)bs_read1(&bs);
    if (tmp.frame_cropping) {
        /* 4:2:0 progressive: CropUnitX = 2, CropUnitY = 2; store crop in luma pixels */
        uint32_t cl = bs_read_ue(&bs);
        uint32_t cr = bs_read_ue(&bs);
        uint32_t ct = bs_read_ue(&bs);
        uint32_t cb = bs_read_ue(&bs);
        uint32_t pic_w = mb_w * 16u;
        uint32_t pic_h = mb_h * 16u;
        if (bs.err)
            return C64AVC_ERR_BITSTREAM;
        if (cl > pic_w / 2u || cr > pic_w / 2u || ct > pic_h / 2u || cb > pic_h / 2u)
            return C64AVC_ERR_BITSTREAM;
        cl *= 2u;
        cr *= 2u;
        ct *= 2u;
        cb *= 2u;
        if (cl + cr >= pic_w || ct + cb >= pic_h)
            return C64AVC_ERR_BITSTREAM;
        tmp.crop_left   = (uint16_t)cl;
        tmp.crop_right  = (uint16_t)cr;
        tmp.crop_top    = (uint16_t)ct;
        tmp.crop_bottom = (uint16_t)cb;
    }

    if (bs_read1(&bs)) { /* vui_parameters_present_flag */
        int rc = parse_vui(&bs, &tmp);
        if (rc != C64AVC_OK)
            return rc;
    }
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;

    tmp.valid = 1u;
    dec->sps[sps_id] = tmp;
    dec->active_sps  = (int8_t)sps_id;
    return C64AVC_OK;
}

/* ---------------- PPS Parser (Clause 7.3.2.2) ---------------- */

int c64avc_parse_pps(c64avc_dec_t *dec, const uint8_t *rbsp, uint32_t rbsp_len)
{
    c64_bs_t            bs;
    c64avc_pps_t        tmp;
    const c64avc_sps_t *sps;
    uint32_t            pps_id, sps_id, v;
    int32_t             sv;
    uint32_t            i, j;
    uint8_t             flat;

    if (!dec || !rbsp || rbsp_len == 0u)
        return C64AVC_ERR_PARAM;

    bs_init(&bs, rbsp, rbsp_len);
    memset(&tmp, 0, sizeof(tmp));

    pps_id = bs_read_ue(&bs);
    sps_id = bs_read_ue(&bs);
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;
    if (pps_id > 255u || sps_id > 31u)
        return C64AVC_ERR_BITSTREAM;
    if (pps_id >= C64AVC_MAX_PPS || sps_id >= C64AVC_MAX_SPS)
        return C64AVC_ERR_UNSUPPORTED;

    sps = &dec->sps[sps_id];
    if (!sps->valid)
        return C64AVC_ERR_NO_SPS;
    tmp.sps_id = (uint8_t)sps_id;

    tmp.cabac = (uint8_t)bs_read1(&bs);
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;
    if (!tmp.cabac)
        return C64AVC_ERR_UNSUPPORTED;

    tmp.pic_order_present = (uint8_t)bs_read1(&bs);

    v = bs_read_ue(&bs); /* num_slice_groups_minus1 */
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;
    if (v != 0u)
        return C64AVC_ERR_UNSUPPORTED;
    tmp.num_slice_groups_minus1 = 0u;

    v = bs_read_ue(&bs); /* num_ref_idx_l0_default_active_minus1 */
    if (bs.err || v > 31u)
        return C64AVC_ERR_BITSTREAM;
    tmp.num_ref_idx_l0_default = (uint8_t)(v + 1u);

    v = bs_read_ue(&bs); /* num_ref_idx_l1_default_active_minus1 */
    if (bs.err || v > 31u)
        return C64AVC_ERR_BITSTREAM;
    tmp.num_ref_idx_l1_default = (uint8_t)(v + 1u);

    tmp.weighted_pred_flag  = (uint8_t)bs_read1(&bs);
    tmp.weighted_bipred_idc = (uint8_t)bs_read_u(&bs, 2u);

    sv = bs_read_se(&bs); /* pic_init_qp_minus26 */
    if (bs.err || sv < -26 || sv > 25)
        return C64AVC_ERR_BITSTREAM;
    tmp.pic_init_qp = (int8_t)(sv + 26);

    sv = bs_read_se(&bs); /* pic_init_qs_minus26 */
    if (bs.err || sv < -26 || sv > 25)
        return C64AVC_ERR_BITSTREAM;

    sv = bs_read_se(&bs); /* chroma_qp_index_offset */
    if (bs.err || sv < -12 || sv > 12)
        return C64AVC_ERR_BITSTREAM;
    tmp.chroma_qp_index_offset        = (int8_t)sv;
    tmp.second_chroma_qp_index_offset = (int8_t)sv;

    tmp.deblocking_filter_control_present = (uint8_t)bs_read1(&bs);
    tmp.constrained_intra_pred            = (uint8_t)bs_read1(&bs);
    tmp.redundant_pic_cnt_present         = (uint8_t)bs_read1(&bs);
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;

    /* Inherit SPS scaling lists by default */
    memcpy(tmp.scaling_list_4x4, sps->scaling_list_4x4, sizeof(tmp.scaling_list_4x4));
    memcpy(tmp.scaling_list_8x8, sps->scaling_list_8x8, sizeof(tmp.scaling_list_8x8));

    /* High profile PPS extension */
    if (bs_more_rbsp_data(&bs)) {
        tmp.transform_8x8_mode         = (uint8_t)bs_read1(&bs);
        tmp.pic_scaling_matrix_present = (uint8_t)bs_read1(&bs);
        if (bs.err)
            return C64AVC_ERR_BITSTREAM;

        if (tmp.pic_scaling_matrix_present) {
            parse_scaling_matrices(&bs, tmp.scaling_list_4x4, tmp.scaling_list_8x8,
                                   sps->scaling_list_4x4, sps->scaling_list_8x8,
                                   sps->seq_scaling_matrix_present != 0u,
                                   tmp.transform_8x8_mode != 0u);
            if (bs.err)
                return C64AVC_ERR_BITSTREAM;
        }

        sv = bs_read_se(&bs); /* second_chroma_qp_index_offset */
        if (bs.err || sv < -12 || sv > 12)
            return C64AVC_ERR_BITSTREAM;
        tmp.second_chroma_qp_index_offset = (int8_t)sv;
    }

    flat = 1u;
    for (i = 0u; i < 6u && flat; i++) {
        for (j = 0u; j < 16u; j++) {
            if (tmp.scaling_list_4x4[i][j] != 16u) {
                flat = 0u;
                break;
            }
        }
    }
    for (i = 0u; i < 2u && flat; i++) {
        for (j = 0u; j < 64u; j++) {
            if (tmp.scaling_list_8x8[i][j] != 16u) {
                flat = 0u;
                break;
            }
        }
    }
    tmp.flat_scaling = flat;

    tmp.valid = 1u;
    dec->pps[pps_id] = tmp;
    return C64AVC_OK;
}

/* ---------------- Slice Header Parser (Clause 7.3.3) ---------------- */

int c64avc_parse_slice_header(c64avc_dec_t *dec, const uint8_t *rbsp, uint32_t rbsp_len,
                              uint8_t nal_type, uint8_t nal_ref_idc, c64avc_slice_hdr_t *sh)
{
    c64_bs_t            bs;
    const c64avc_pps_t *pps;
    const c64avc_sps_t *sps;
    uint32_t            first_mb, raw_type, slice_type, pps_id, v;
    int32_t             sv;
    uint32_t            i;

    if (!dec || !rbsp || !sh || rbsp_len == 0u)
        return C64AVC_ERR_PARAM;

    memset(sh, 0, sizeof(*sh));
    bs_init(&bs, rbsp, rbsp_len);

    sh->nal_ref_idc = nal_ref_idc;
    sh->is_idr      = (nal_type == NAL_IDR) ? 1u : 0u;

    first_mb = bs_read_ue(&bs);
    raw_type = bs_read_ue(&bs);
    pps_id   = bs_read_ue(&bs);
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;

    if (raw_type > 9u)
        return C64AVC_ERR_BITSTREAM;
    slice_type = raw_type % 5u;
    if (slice_type != SLICE_P && slice_type != SLICE_I)
        return C64AVC_ERR_UNSUPPORTED;
    if (sh->is_idr && slice_type != SLICE_I)
        return C64AVC_ERR_BITSTREAM;
    sh->slice_type = (uint8_t)slice_type;

    if (pps_id > 255u)
        return C64AVC_ERR_BITSTREAM;
    if (pps_id >= C64AVC_MAX_PPS || !dec->pps[pps_id].valid)
        return C64AVC_ERR_NO_PPS;
    pps = &dec->pps[pps_id];

    if (pps->sps_id >= C64AVC_MAX_SPS || !dec->sps[pps->sps_id].valid)
        return C64AVC_ERR_NO_SPS;
    sps = &dec->sps[pps->sps_id];

    if (first_mb >= (uint32_t)sps->mb_w * (uint32_t)sps->mb_h)
        return C64AVC_ERR_BITSTREAM;
    sh->first_mb_in_slice = (uint16_t)first_mb;
    sh->pps_id            = (uint8_t)pps_id;

    sh->frame_num = (uint16_t)bs_read_u(&bs, sps->log2_max_frame_num);

    if (sh->is_idr) {
        v = bs_read_ue(&bs);
        if (bs.err || v > 65535u)
            return C64AVC_ERR_BITSTREAM;
        sh->idr_pic_id = (uint16_t)v;
    }

    if (sps->poc_type == 0u) {
        sh->pic_order_cnt_lsb = (uint16_t)bs_read_u(&bs, sps->log2_max_poc_lsb);
        if (pps->pic_order_present)
            sh->delta_pic_order_cnt[0] = bs_read_se(&bs);
    } else if (sps->poc_type == 1u && !sps->delta_pic_order_always_zero) {
        sh->delta_pic_order_cnt[0] = bs_read_se(&bs);
        if (pps->pic_order_present)
            sh->delta_pic_order_cnt[1] = bs_read_se(&bs);
    }

    if (pps->redundant_pic_cnt_present) {
        v = bs_read_ue(&bs);
        if (bs.err || v > 127u)
            return C64AVC_ERR_BITSTREAM;
        if (v != 0u)
            return C64AVC_ERR_UNSUPPORTED;
    }

    if (sh->slice_type == SLICE_P) {
        sh->num_ref_idx_l0_active = pps->num_ref_idx_l0_default;
        if (bs_read1(&bs)) { /* num_ref_idx_active_override_flag */
            v = bs_read_ue(&bs) + 1u;
            if (bs.err || v > 16u)
                return C64AVC_ERR_BITSTREAM;
            sh->num_ref_idx_l0_active = (uint8_t)v;
        }
        if (sh->num_ref_idx_l0_active == 0u || sh->num_ref_idx_l0_active > 16u)
            return C64AVC_ERR_BITSTREAM;

        /* ref_pic_list_modification (Clause 7.3.3.1) */
        if (bs_read1(&bs)) { /* ref_pic_list_modification_flag_l0 */
            while (1) {
                uint32_t idc = bs_read_ue(&bs);
                uint32_t val;
                if (bs.err)
                    return C64AVC_ERR_BITSTREAM;
                if (idc == 3u)
                    break;
                if (idc > 2u)
                    return C64AVC_ERR_BITSTREAM;
                val = bs_read_ue(&bs);
                if (bs.err)
                    return C64AVC_ERR_BITSTREAM;
                if (sh->rplm_count >= C64AVC_MAX_RPLM)
                    return C64AVC_ERR_UNSUPPORTED;
                sh->rplm[sh->rplm_count].idc = (uint8_t)idc;
                sh->rplm[sh->rplm_count].val = val;
                sh->rplm_count++;
            }
        }

        /* pred_weight_table (Clause 7.3.3.2) */
        if (pps->weighted_pred_flag) {
            uint32_t luma_denom, chroma_denom;
            int16_t  def_lw, def_cw;

            sh->wp_active = 1u;
            luma_denom   = bs_read_ue(&bs);
            chroma_denom = bs_read_ue(&bs);
            if (bs.err || luma_denom > 7u || chroma_denom > 7u)
                return C64AVC_ERR_BITSTREAM;
            sh->luma_log2_weight_denom   = (uint8_t)luma_denom;
            sh->chroma_log2_weight_denom = (uint8_t)chroma_denom;
            def_lw = (int16_t)(1 << luma_denom);
            def_cw = (int16_t)(1 << chroma_denom);

            for (i = 0u; i < (uint32_t)sh->num_ref_idx_l0_active; i++) {
                if (bs_read1(&bs)) { /* luma_weight_l0_flag */
                    int32_t w = bs_read_se(&bs);
                    int32_t o = bs_read_se(&bs);
                    if (bs.err || w < -128 || w > 127 || o < -128 || o > 127)
                        return C64AVC_ERR_BITSTREAM;
                    sh->luma_weight[i] = (int16_t)w;
                    sh->luma_offset[i] = (int16_t)o;
                } else {
                    sh->luma_weight[i] = def_lw;
                    sh->luma_offset[i] = 0;
                }
                if (bs_read1(&bs)) { /* chroma_weight_l0_flag */
                    uint32_t j;
                    for (j = 0u; j < 2u; j++) {
                        int32_t w = bs_read_se(&bs);
                        int32_t o = bs_read_se(&bs);
                        if (bs.err || w < -128 || w > 127 || o < -128 || o > 127)
                            return C64AVC_ERR_BITSTREAM;
                        sh->chroma_weight[i][j] = (int16_t)w;
                        sh->chroma_offset[i][j] = (int16_t)o;
                    }
                } else {
                    sh->chroma_weight[i][0] = def_cw;
                    sh->chroma_offset[i][0] = 0;
                    sh->chroma_weight[i][1] = def_cw;
                    sh->chroma_offset[i][1] = 0;
                }
            }
        }
    }

    /* dec_ref_pic_marking (Clause 7.3.3.3) */
    if (nal_ref_idc != 0u) {
        if (sh->is_idr) {
            sh->no_output_of_prior_pics = (uint8_t)bs_read1(&bs);
            sh->long_term_reference     = (uint8_t)bs_read1(&bs);
        } else {
            sh->adaptive_ref_pic_marking = (uint8_t)bs_read1(&bs);
            if (sh->adaptive_ref_pic_marking) {
                while (1) {
                    uint32_t op   = bs_read_ue(&bs);
                    uint32_t arg1 = 0u;
                    uint32_t arg2 = 0u;
                    if (bs.err)
                        return C64AVC_ERR_BITSTREAM;
                    if (op == 0u)
                        break;
                    if (op > 6u)
                        return C64AVC_ERR_BITSTREAM;
                    if (op == 1u || op == 3u)
                        arg1 = bs_read_ue(&bs);
                    if (op == 2u)
                        arg1 = bs_read_ue(&bs);
                    if (op == 3u)
                        arg2 = bs_read_ue(&bs);
                    if (op == 4u)
                        arg1 = bs_read_ue(&bs);
                    if (op == 6u)
                        arg1 = bs_read_ue(&bs);
                    if (bs.err)
                        return C64AVC_ERR_BITSTREAM;
                    if (sh->mmco_count >= C64AVC_MAX_MMCO)
                        return C64AVC_ERR_UNSUPPORTED;
                    sh->mmco[sh->mmco_count].op   = (uint8_t)op;
                    sh->mmco[sh->mmco_count].arg1 = arg1;
                    sh->mmco[sh->mmco_count].arg2 = arg2;
                    sh->mmco_count++;
                }
            }
        }
    }

    if (pps->cabac && sh->slice_type != SLICE_I) {
        v = bs_read_ue(&bs);
        if (bs.err || v > 2u)
            return C64AVC_ERR_BITSTREAM;
        sh->cabac_init_idc = (uint8_t)v;
    }

    sv = bs_read_se(&bs); /* slice_qp_delta */
    if (bs.err)
        return C64AVC_ERR_BITSTREAM;
    sv += (int32_t)pps->pic_init_qp;
    if (sv < 0 || sv > 51)
        return C64AVC_ERR_BITSTREAM;
    sh->slice_qp_y = (int8_t)sv;

    if (pps->deblocking_filter_control_present) {
        v = bs_read_ue(&bs); /* disable_deblocking_filter_idc */
        if (bs.err || v > 2u)
            return C64AVC_ERR_BITSTREAM;
        sh->disable_deblocking_idc = (uint8_t)v;
        if (v != 1u) {
            int32_t a = bs_read_se(&bs);
            int32_t b = bs_read_se(&bs);
            if (bs.err || a < -6 || a > 6 || b < -6 || b > 6)
                return C64AVC_ERR_BITSTREAM;
            sh->alpha_c0_offset = (int8_t)(a * 2);
            sh->beta_offset     = (int8_t)(b * 2);
        }
    }

    if (bs.err)
        return C64AVC_ERR_BITSTREAM;

    /* Byte-align (cabac_alignment_one_bit in slice_data, Clause 7.3.4) */
    while ((bs.bit_pos & 7u) != 0u) {
        (void)bs_read1(&bs);
        if (bs.err)
            return C64AVC_ERR_BITSTREAM;
    }
    sh->cabac_byte_offset = bs.bit_pos >> 3;
    if (sh->cabac_byte_offset > rbsp_len)
        return C64AVC_ERR_BITSTREAM;

    /* Activate PPS/SPS and scaling list pointers */
    dec->active_pps   = (int8_t)pps_id;
    dec->active_sps   = (int8_t)pps->sps_id;
    dec->flat_scaling = pps->flat_scaling;
    for (i = 0u; i < 6u; i++)
        dec->scale4x4[i] = pps->flat_scaling ? c64avc_flat_scale_4x4 : pps->scaling_list_4x4[i];
    for (i = 0u; i < 2u; i++)
        dec->scale8x8[i] = pps->flat_scaling ? c64avc_flat_scale_8x8 : pps->scaling_list_8x8[i];

    return C64AVC_OK;
}
