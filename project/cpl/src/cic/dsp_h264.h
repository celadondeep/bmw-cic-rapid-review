/* H.264 helpers for the DSP video path (video_dsp.c): CarPlay's Annex B
 * access units -> the 4-byte-length-prefixed frames cicaalive reads, the
 * phone's avcC -> the one-SPS/one-PPS avcC libcicaa writes, and an SPS
 * reader to check the stream against the DM642's limits. Pure functions, no
 * I/O. */
#ifndef CIC_DSP_H264_H
#define CIC_DSP_H264_H

#include <stddef.h>
#include <stdint.h>

struct dsp_au {
    size_t out_len;            /* bytes of kept length4 NALs (written to out, or inspected) */
    int vcl, idr;              /* a slice / an IDR slice (NAL type 5) is in the AU */
    /* Borrowed length4 output: view[0..out_len-tail_len), then tail[0..tail_len).
     * Both are NULL for empty output or when a copy is required. */
    const uint8_t *view, *tail;
    size_t tail_len;
    unsigned nals, dropped;    /* NAL units kept / dropped (reserved types 0, 24..31) */
    uint32_t max_nal;          /* largest kept NAL payload length (bytes, excluding 4-byte prefix) */
    const uint8_t *sps, *pps;  /* first in-band SPS / PPS (not copied to out), or NULL */
    size_t sps_len, pps_len;
};

/* Converts one access unit. in is Annex B (3- or 4-byte start codes; trailing
 * zero bytes of each NAL are dropped, as libcicaa does) or, if it does not
 * start with a start code, 4-byte length prefixes that tile it exactly
 * (ap_screen_to_annexb passes such a buffer through untouched when it cannot
 * rewrite it). SPS (7) and PPS (8) are left out of out and reported, as
 * libcicaa's av_push does. out needs room for len + 4 * (number of NALs); len
 * + len / 3 + 8 is always enough. Returns 0, or -1 if in is neither form or
 * out is too small. */
int dsp_au_to_length4(const uint8_t *in, size_t len, uint8_t *out, size_t cap, struct dsp_au *au);

/* Inspects one 4-byte big-endian length-prefixed access unit in O(nals) without
 * copying or scanning payload bytes. Checks exact tiling and forbidden_zero_bit,
 * classifies VCL/IDR/SPS/PPS/reserved NALs. Return up to two spans in the
 * input, including their length prefixes. Borrow only until the ring copy.
 * Returns 0 if valid length4, or -1 if malformed or does not tile. */
int dsp_au_inspect_length4(const uint8_t *in, size_t len, struct dsp_au *au);

/* Slow path for length4 AUs where dsp_au_inspect_length4 reported a NULL view
 * (in-band SPS/PPS or reserved NAL types 0/24..31): copies only kept NALs into
 * out (cap >= au->out_len) with their 4-byte BE length prefixes. Returns 0 or -1. */
int dsp_au_filter_length4(const uint8_t *in, size_t len, uint8_t *out, size_t cap, struct dsp_au *au);

/* Reads an AVCDecoderConfigurationRecord: the first SPS and PPS, and how many
 * of each it lists. 0 or -1 if malformed or either set is missing. */
int dsp_avcc_parse(const uint8_t *rec, size_t len, const uint8_t **sps, size_t *sps_len,
                   const uint8_t **pps, size_t *pps_len, unsigned *n_sps, unsigned *n_pps);

/* Builds the avcC libcicaa writes from one SPS and one PPS: version 1,
 * profile/compat/level from the SPS, 0xff (4-byte lengths), 0xe1, SPS, 1,
 * PPS. Returns its length (11 + sps_len + pps_len), or 0 if it does not fit. */
size_t dsp_avcc_build(const uint8_t *sps, size_t sps_len, const uint8_t *pps, size_t pps_len,
                      uint8_t *out, size_t cap);

struct dsp_sps {
    unsigned profile_idc, constraint_flags, level_idc;
    unsigned chroma_format_idc, bit_depth_luma, bit_depth_chroma;
    unsigned poc_type, max_num_ref_frames, frame_mbs_only;
    unsigned width_mbs, height_mbs;   /* frame size in macroblocks */
    unsigned width, height;           /* after cropping */
};

/* Parses an SPS NAL unit (with its 1-byte NAL header) up to the frame
 * cropping fields. 0 or -1 if it is not an SPS or ends early. */
int dsp_sps_parse(const uint8_t *nal, size_t len, struct dsp_sps *sps);

/* Reads entropy_coding_mode_flag from a PPS NAL unit: 1 CABAC, 0 CAVLC, -1
 * malformed. */
int dsp_pps_cabac(const uint8_t *nal, size_t len);

#endif
