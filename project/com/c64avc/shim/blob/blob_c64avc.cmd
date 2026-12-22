/* Link the c64avc + shim + rgbout blob at a fixed SDRAM address (DSP 2356132: 0x819f30e0 / DSP 2363004: 0x819f70e0).
 * Identical header/IPCHOOK/L2RGN contract to blob.cmd, plus L2HOT2 inside memTab[MT_INT] (L2STATE):
 *   - .c64avc_hot  (<= 0xb800 B = 47,104 B) loads in R2LOAD  (0x81af4800) and runs in L2RGN
 *     (0x0001ce00..0x000285ff, leaving 0x28600..0x28d9f untouched as safety margin before audio).
 *   - .c64avc_hot2 (<= 0x2e00 B = 11,776 B) loads in R2LOAD2 (0x81af1a00) and runs in L2HOT2
 *     (0x00013c00..0x000169ff, persistent top of car-proven SHIM_INT_BYTES=27,648 B L2STATE;
 *      0x0000fe00..0x00013bff = 15,872 B holds c64avc_dec_t; untouched by audio, 0 yield restore).
 *   - Zero .l2text at 0x500: vdd's entire L2 Scratch pool (0x500..0xfcff, 63,488 B) is 100% L2 data
 *     SRAM for c64avc_l2scr_t + rgbout IO (256 B), empty between MB rows (0 yield restore).
 *   - .ipchook sits at 0x81b00000 within B reach (+-4 MiB) of IPC call sites.
 */
-c
-e _blob_header
#ifndef BLOB_ORG
#define BLOB_ORG 0x819f30e0
#define BLOB_LEN 0x0010cf20
#endif
#define HOT_LOAD_LEN   0x0000b800
#define HOT2_LOAD_LEN  0x00001f00
#define L2C_LOAD_LEN   0x00000f00
MEMORY
{
    BLOB:    origin = BLOB_ORG,    length = BLOB_LEN - HOT_LOAD_LEN - HOT2_LOAD_LEN - L2C_LOAD_LEN
    R2LOAD2: origin = 0x81af1a00,  length = HOT2_LOAD_LEN
    R2LOADC: origin = 0x81af3900,  length = L2C_LOAD_LEN
    R2LOAD:  origin = 0x81af4800,  length = HOT_LOAD_LEN
    IPCHOOK: origin = 0x81b00000,  length = 0x00000400
    L2HOT2:  origin = 0x00013c00,  length = HOT2_LOAD_LEN
    L2CONST: origin = 0x00015b00,  length = L2C_LOAD_LEN
    L2RGN:   origin = 0x0001ce00,  length = HOT_LOAD_LEN
}
SECTIONS
{
    GROUP BLOB_ORG :
    {
        .blobhdr
        .text
        .c64avc_intra_cold
        {
            c64avc_deblk*.obj(.c64avc_hot:_dbk_luma_v_bs4)
            c64avc_deblk*.obj(.c64avc_hot:_dbk_luma_h_bs4)
        }
        .const
        .switch
        .cinit
        .bss  : START(_blob_bss_start)
        .far  : END(_blob_bss_end)
    }
    /* Code-only persistent L2HOT2 (0x13c00..0x15aff) */
    .c64avc_hot2 : load > R2LOAD2, run = L2HOT2,
                   LOAD_START(_c64hot2_load), RUN_START(_c64hot2_run), SIZE(_c64hot2_size)
    {
        c64avc_deblk*.obj(.c64avc_hot:*)
    }
    /* Data-only persistent L2CONST (0x15b00..0x169ff): separate DATA section so dis6x never disassembles tables */
    .c64avc_l2const : load > R2LOADC, run = L2CONST,
                      LOAD_START(_c64l2c_load), RUN_START(_c64l2c_run), SIZE(_c64l2c_size)
    {
        c64avc_cabac*.obj(.const*)
        c64avc_tables.obj(.const:_c64avc_dequant_8x8)
        c64avc_tables.obj(.const:_c64avc_dequant_4x4)
        c64avc_tables.obj(.const:_c64avc_dbk_tc0)
        c64avc_tables.obj(.const:.string:_c64avc_dbk_alpha)
        c64avc_tables.obj(.const:.string:_c64avc_dbk_beta)
        c64avc_tables.obj(.const:.string:_c64avc_chroma_qp)
        c64avc_tables.obj(.const:.string:_c64avc_zigzag_4x4)
        c64avc_tables.obj(.const:.string:_c64avc_zigzag_8x8)
        c64avc_tables.obj(.const:.string:_c64avc_flat_scale_4x4)
        c64avc_tables.obj(.const:.string:_c64avc_flat_scale_8x8)
        c64avc_itrans.obj(.const:.string:_qp_per_rem)
    }
    .c64avc_hot : load > R2LOAD, run = L2RGN,
                  LOAD_START(_c64hot_load), RUN_START(_c64hot_run), SIZE(_c64hot_size)
    {
        /* Function order for the fewest L1P conflict misses (16 KB direct-mapped L1P, 512 x 32 B sets),
         * derived from execution trace layout optimization.
         * One line per function: cl6x then puts most far-call trampolines right after their caller, those of
         * _c64avc_parse_mb_cabac and _c64avc_dec_decode_slice_data_c64x at the end of the section. Same bytes,
         * same footprint; re-optimize when a function's size changes. */
        c64avc_cabac_mb.obj(.c64avc_hot:_c64avc_parse_mb_cabac)
        c64avc_cabac_tail.obj(.c64avc_hot:_c64avc_parse_tail_c64x)
        c64avc_itrans_c64x.obj(.c64avc_hot:_c64avc_iq_idct_8x8_add)
        c64avc_mc_c64x.obj(.c64avc_hot:_c64avc_mc_job_submit_c64x)
        c64avc_cabac_resw.obj(.c64avc_hot:_dec_residual)
        c64avc_cabac_mv.obj(.c64avc_hot:_c64avc_dec_part_mv_c64x)
        c64avc_dec_c64x.obj(.c64avc_hot:_c64avc_dec_update_mb_state_c64x)
        c64avc_qdma_c64x.obj(.c64avc_hot:_c64avc_qdma_copy_2d)
        c64avc_intra_c64x.obj(.c64avc_hot:_c64avc_intra_pred_4x4)
        c64avc_cabac.obj(.c64avc_hot:_ref_idx_inc)
        c64avc_cabac.obj(.c64avc_hot:_mvp_grid_init)
        c64avc_qdma_c64x.obj(.c64avc_hot:_c64avc_qdma_wait)
        c64avc_cabac_mv.obj(.c64avc_hot:_c64avc_cabac_decode_terminate)
        c64avc_cabac_res.obj(.c64avc_hot:_c64avc_res_c64x)
        c64avc_cabac_mv.obj(.c64avc_hot:_c64avc_mvp_grid_init_c64x)
        c64avc_itrans_c64x.obj(.c64avc_hot:_c64avc_idct_dc_2x2)
        c64avc_intra_c64x.obj(.c64avc_hot:_c64avc_intra_pred_8x8)
        c64avc_cabac.obj(.c64avc_hot:_dec_ref_idx)
        c64avc_cabac.obj(.c64avc_hot:_dec_part_mv)
        c64avc_qdma.obj(.c64avc_hot:_c64avc_qdma_copy_1d)
        c64avc_dec_c64x.obj(.c64avc_hot:_c64avc_dec_decode_slice_data_c64x)
        c64avc_intra_c64x.obj(.c64avc_hot:_c64avc_reconstruct_intra_mb)
        c64avc_itrans.obj(.c64avc_hot:_c64avc_idct_dc_4x4)
        c64avc_mc_c64x.obj(.c64avc_hot:_c64avc_mc_chroma_nv12)
        c64avc_itrans_c64x.obj(.c64avc_hot:_c64avc_itrans_add_inter_mb)
        c64avc_cabac.obj(.c64avc_hot:_c64avc_parse_mb_cabac_c)
        c64avc_mc.obj(.c64avc_hot:_c64avc_reconstruct_inter_mb)
        c64avc_mc_c64x.obj(.c64avc_hot:_c64avc_mc_job_run_c64x)
        c64avc_cabac_mv.obj(.c64avc_hot:_c64avc_mb_reset_c64x)
        c64avc_mc_c64x.obj(.c64avc_hot:_c64avc_mc_count_run_c64x)
        c64avc_mc_c64x.obj(.c64avc_hot:_c64avc_mc_luma)
        c64avc_intra_c64x.obj(.c64avc_hot:_c64avc_intra_pred_chroma)
        c64avc_mc.obj(.c64avc_hot:_c64avc_mc_prefetch_mb)
        c64avc_mc.obj(.c64avc_hot:_c64avc_reconstruct_mb_batch)
        c64avc_cabac.obj(.c64avc_hot:_c64avc_parse_mb_rest)
        c64avc_cabac_p.obj(.c64avc_hot:_c64avc_parse_p_c64x)
        c64avc_itrans_c64x.obj(.c64avc_hot:_c64avc_iq_idct_4x4_chroma_add)
        c64avc_cabac.obj(.c64avc_hot:_c64avc_parse_pskip_mv)
        c64avc_intra_c64x.obj(.c64avc_hot:_c64avc_intra_pred_16x16)
        c64avc_itrans_c64x.obj(.c64avc_hot:_c64avc_iq_idct_4x4_add)
    }
    .ipchook : > IPCHOOK, END(_ipchook_end)
}
_blob_end = _ipchook_end;
