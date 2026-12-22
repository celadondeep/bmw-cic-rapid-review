/*
 * c64avc_tables.h: H.264 spec constant tables (CABAC, scans, quant, deblock, chroma QP).
 */
#ifndef C64AVC_TABLES_H
#define C64AVC_TABLES_H

#include <stdint.h>

/* CABAC rangeTabLPS[64][4] (Table 9-44) */
extern const uint8_t c64avc_cabac_lps_range[64][4];
/* CABAC transIdxLPS[64] and transIdxMPS[64] (Table 9-45) */
extern const uint8_t c64avc_cabac_trans_lps[64];
extern const uint8_t c64avc_cabac_trans_mps[64];
/* CABAC context init (m, n) pairs: I-slice [460][2], P-slice [3][460][2] (Tables 9-12..9-33) */
extern const int8_t  c64avc_cabac_init_i[460][2];
extern const int8_t  c64avc_cabac_init_p[3][460][2];

/* Zig-zag scans: 4x4 (16 entries), 8x8 (64 entries) */
extern const uint8_t c64avc_zigzag_4x4[16];
extern const uint8_t c64avc_zigzag_8x8[64];

/* Default scaling lists (Table 7-3 / 7-4) */
extern const uint8_t c64avc_default_scale_4x4_intra[16];
extern const uint8_t c64avc_default_scale_4x4_inter[16];
extern const uint8_t c64avc_default_scale_8x8_intra[64];
extern const uint8_t c64avc_default_scale_8x8_inter[64];
extern const uint8_t c64avc_flat_scale_4x4[16];
extern const uint8_t c64avc_flat_scale_8x8[64];

/* Dequant levelScale matrices: 4x4 [6][16], 8x8 [6][64] */
extern const uint8_t c64avc_dequant_4x4[6][16];
extern const uint8_t c64avc_dequant_8x8[6][64];

/* Chroma QP mapping (Table 8-15, index 0..51) */
extern const uint8_t c64avc_chroma_qp[52];

/* Deblocking filter tables (Table 8-16): index 0..51 */
extern const uint8_t c64avc_dbk_alpha[52];
extern const uint8_t c64avc_dbk_beta[52];
extern const uint8_t c64avc_dbk_tc0[52][3]; /* bS 1, 2, 3 -> index 0, 1, 2 */

/* Raster 4x4 block index (0..15) <-> H.264 scan order (0..15, 8x8 quadrant order) */
extern const uint8_t c64avc_scan4x4_to_raster[16];
extern const uint8_t c64avc_raster_to_scan4x4[16];

#endif /* C64AVC_TABLES_H */
