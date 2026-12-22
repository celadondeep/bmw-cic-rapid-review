/*
 * CDC NCM 1.0 framing, host side: the NTB parameters the function reports
 * and NTB16 transfer blocks (NTH16 header "NCMH", NDP16 datagram pointer
 * tables "NCM0"/"NCM1"). Pure codec, no USB; cp_net.c moves the blocks.
 *
 *   NTH16 (12):  dwSignature "NCMH", wHeaderLength 12, wSequence,
 *                wBlockLength, wNdpIndex
 *   NDP16 (>=16): dwSignature "NCM0" (no CRC) / "NCM1" (CRC-32 after each
 *                datagram), wLength, wNextNdpIndex, then (wDatagramIndex,
 *                wDatagramLength) pairs ending with (0, 0)
 * All little-endian. Every datagram is one Ethernet frame (no FCS).
 */
#ifndef CP_NET_NCM_H
#define CP_NET_NCM_H

#include <stddef.h>
#include <stdint.h>

/* Class requests to the communication interface. */
#define NCM_REQ_GET_NTB_PARAMETERS 0x80  /* bmRequestType 0xA1, 28 bytes back */
#define NCM_REQ_SET_NTB_FORMAT 0x84      /* bmRequestType 0x21, no data, wValue the format */
#define NCM_NTB_FORMAT_NTB16 0
#define NCM_REQ_SET_NTB_INPUT_SIZE 0x86  /* bmRequestType 0x21, 4 bytes (dwNtbInMaxSize) */
/* CDC ECM SET_ETHERNET_PACKET_FILTER, bmRequestType 0x21, no data, wValue the
 * packet types; Linux's cdc_ncm sends directed | broadcast | all multicast. */
#define NCM_REQ_SET_ETHERNET_PACKET_FILTER 0x43
#define NCM_PACKET_FILTER_DEFAULT 0x000e
#define NCM_NTB_PARAMETERS_LEN 28

#define NCM_NTH16_LEN 12
#define NCM_NTB_FRAMES_MAX 32      /* datagrams ncm_build_ntb16_multi puts in one block */
#define NCM_NDP16_MIN_LEN 16

/* GET_NTB_PARAMETERS, as the function sends it. */
struct ncm_params {
    uint16_t formats;          /* bmNtbFormatsSupported: bit 0 NTB16, bit 1 NTB32 */
    uint32_t in_max;           /* dwNtbInMaxSize: largest NTB the function sends us */
    uint16_t in_divisor, in_remainder, in_alignment;
    uint32_t out_max;          /* dwNtbOutMaxSize: largest NTB we may send */
    uint16_t out_divisor;      /* datagram offset % out_divisor == out_remainder */
    uint16_t out_remainder;
    uint16_t out_alignment;    /* NDP offset is a multiple of this */
    uint16_t out_max_datagrams;/* 0: no limit */
};

/* Parses the 28-byte answer. Returns 0, or -1 if it is short or does not
 * offer NTB16. Zero divisors/alignments are read as 1/4. */
int ncm_params_parse(const uint8_t *buf, size_t len, struct ncm_params *out);

/* Called once per datagram (an Ethernet frame) found in a block. */
typedef void (*ncm_datagram_fn)(void *user, const uint8_t *frame, size_t len);

/* Walks one bulk IN transfer: one NTB16, or several back to back (a
 * function may fill a transfer exactly without a short packet), each with
 * its chain of NDP16 tables. Every index and length is checked against the
 * block. Returns the number of datagrams handed to fn, or -1 if the first
 * block is not an NTB16 (nothing is handed over then). */
int ncm_parse_transfer(const uint8_t *buf, size_t len, ncm_datagram_fn fn, void *user);

/* Lays out an NTB16 carrying one datagram of len bytes, following the
 * function's out_alignment/out_divisor/out_remainder: writes NTH16 + NDP16
 * into out and returns the block length; the caller copies the frame to
 * out + *frame_offset. -1 if it does not fit cap or p->out_max. */
int ncm_build_ntb16(const struct ncm_params *p, uint16_t sequence, size_t len, uint8_t *out,
                    size_t cap, size_t *frame_offset);

/* As ncm_build_ntb16 for k frames (1..NCM_NTB_FRAMES_MAX, and p->out_max_datagrams if that is not 0) in one
 * block, copied from frames[] (k = 1: the same bytes ncm_build_ntb16 and a copy give). Returns the block's
 * length, or -1 if it does not fit cap or p->out_max. */
/* How many of the k frames (lens[0..k-1], in order) fit one NTB16 built by ncm_build_ntb16_multi with cap: the
 * largest n whose block fits cap, p->out_max and p->out_max_datagrams; 0 if not even the first. Copies nothing. */
int ncm_ntb16_fit(const struct ncm_params *p, const size_t *lens, int k, size_t cap);
int ncm_build_ntb16_multi(const struct ncm_params *p, uint16_t sequence, const uint8_t *const *frames,
                          const size_t *lens, int k, uint8_t *out, size_t cap);

#endif
