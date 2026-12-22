/*
 * shim: the c64avc H.264 decoder (through avcd.h) behind BMW's vdd -> CAL XDAIS/IVIDDEC function table
 * (cal_viddec_fxns, 0x81983400) and its IDMA2 table (0x81983434).
 *
 * Every entry point decides whether the call is for one of our H.264 instances:
 *   - algAlloc / algInit: by the create params' stream type at +0xf0 (2 = H.264);
 *   - calls with a handle: by our own registry of handles (memTab[0].base of our instances);
 *   - algNumAlloc / dmaGetChannelCnt / getVersion (no handle): by the most recent algAlloc.
 * Everything that is not ours goes to the original CAL functions, unchanged.
 *
 * The vdd side:
 *   decode call     process(h, inBufs = {[NAL], 1, [len]}, NULL, inArgs {0x10, len, inputID, ext}, outArgs)
 *                   one NAL per call: header byte + payload, no start code, no length prefix;
 *   get-picture     process(h, NULL, outBufs = {[Y, C1, C2], 3, sizes}, inArgs, outArgs);
 *   outArgs (44 B)  +4 extendedError, +8 bytesConsumed, +0xc decodedFrameType (-1 none), +0x10 outputID,
 *                   +0x14 flags (0x100 picture written, 0x200 end of stream);
 *   control         0x402/0x403 at create, 1 SETPARAMS, 3, 5 = flush before the final get-pictures.
 *
 * Feeding (the decoder takes one whole picture per decode call; vdd gives one NAL per call):
 *   immediate   (start): every VCL NAL with first_mb_in_slice == 0 is decoded at once, no added latency;
 *   accumulate  (after the first VCL NAL with first_mb_in_slice != 0): slices are collected and decoded
 *               at the next picture start, non-VCL NAL or flush.
 * Output: the decoder in decode-order (frame-out) mode, or display-order when the SPS says it reorders (and
 * the memory allows); the picture stays in the decoder's own buffer and the get-picture call
 * converts it straight into vdd's frame, then writes the cache back.
 *
 * C89 + stdint (cl6x -mv6400 --gcc and gcc). No libc beyond memcpy/memset.
 */
#include <string.h>

#include "shim.h"
#include "shim_image.h"
#include "avc_pool.h"
#include "avcd.h"
#include "hscale.h"
#include "yuvpack.h"
#include "rgbout.h"
#include "pcim.h"
#include "avcd_c64avc.h"

/* ------------------------------------------------------------------------------------------------ */
/* Sizes                                                                                            */

/* Decoder SDRAM arena (all dynamic allocations, through avc_pool), carved out of vdd's 12,800 KB vdecHeap.
 * A stream that requires more memory than the arena holds fails cleanly with AVC_ERR_MEM_ALLOC rather than
 * overrunning. */
#define SHIM_ARENA_PEAK_1280x480_REF4 10543488u
#ifndef SHIM_ARENA_BYTES
#define SHIM_ARENA_BYTES   (11u * 1024u * 1024u + 768u * 1024u)
#endif
/* Input: one access unit (several NALs) with start codes. vdd rejects NALs >= 0x40000. */
#define SHIM_IN_BYTES      (0x40000u + 4096u)
#define SHIM_PS_BYTES      1024u
/* stored SPS/PPS for a decoder restart */
/* At the switch to collecting slices: 1 = the picture whose first slice was decoded alone is decoded again whole,
 * including P pictures. c64avc outputs a picture only when all its MBs are decoded (no concealment), so without
 * re-decoding the complete picture, subsequent pictures up to the next IDR would predict from the wrong reference. */
#ifndef SHIM_SWITCH_REDECODE_P
#define SHIM_SWITCH_REDECODE_P 1
#endif

/* Internal memory (memTab 3): vdd's L2 "State" pool (IALG_DARAM0 + IALG_PERSIST: bump-allocated from
 * 0xfe00, 0x7400 bytes, per create, zero-filled; vddAllocAlgMem 0x81f17aec). Holds c64avc's persistent state
 * (through avc_pool's `in` pool) plus persistent L2 hot code and constant tables; stays well under 0x7400 so
 * vdd's create succeeds. 0 = no internal memTab (3 memTabs, everything in SDRAM). */
#ifndef SHIM_INT_BYTES
#define SHIM_INT_BYTES     27648u
#endif
/* L2 code (memTab 4): the hottest per-MB functions run from vdd's L2 "Scratch" pool (IALG_DARAM0 +
 * IALG_SCRATCH: bump-allocated from 0x500, 0xf800 bytes, per create). The linker places them to run at
 * 0x500 (blob/blob_c64avc.cmd) and loads them inside the blob; before each decode call the
 * shim checks the copy in L2 (checksum) and copies it again if anything else used the pool since
 * (l2_ensure). The PC build exercises the same memTab and checks with a stand-in image. */
#if SHIM_INT_BYTES
#define MT_INT             3
#define SHIM_NUM_MEMTABS   5
#else
#define SHIM_NUM_MEMTABS   4
#endif
#define MT_L2              (SHIM_NUM_MEMTABS - 1)
#define L2_RUN_ADDR        0x500u           /* vdd's Scratch pool start = blob.cmd's L2SCR origin */
/* c64avc: memTab 4 (0x500..0xfcff) is 100% L2 data SRAM (c64avc_l2scr_t, 62464 B) + RGBOUT_IO_BYTES (256 B);
 * hot code (.c64avc_hot <= 0xb800 B) runs from L2RGN (0x1ce00..0x285ff), untouched by audio;
 * persistent top of memTab 3 (0x13c00..0x169ff, 0x2e00 B = 11,776 B inside SHIM_INT_BYTES = 27,648 B)
 * holds .c64avc_hot2 (deblk + hot const tables), while 0xfe00..0x13bff (0x3e00 B = 15,872 B) holds c64avc_dec_t. */
#define L2_CODE_SPAN        62464u
#define C64HOT_RUN_ADDR     0x1ce00u
#define C64STATE_RUN_ADDR   0x0fe00u
#define C64STATE_DATA_BYTES 0x03e00u
#define C64HOT2_RUN_ADDR    0x13c00u
#define C64HOT2_MAX_BYTES   0x01f00u
#define C64L2C_RUN_ADDR     0x15b00u
#define C64L2C_MAX_BYTES    0x00f00u
#ifdef _TMS320C6X
extern far const uint8_t c64hot_load[];
extern far uint8_t c64hot_run[];
extern far const uint8_t c64hot_size[];
extern far const uint8_t c64hot2_load[];
extern far uint8_t c64hot2_run[];
extern far const uint8_t c64hot2_size[];
extern far const uint8_t c64l2c_load[];
extern far uint8_t c64l2c_run[];
extern far const uint8_t c64l2c_size[];
#define L2_LOAD            c64hot_load
#define L2_BYTES           ((uint32_t)(uintptr_t)c64hot_size)
#define L2_RUN_PTR(s)      ((uint8_t *)c64hot_run)
#define L2_HOT2_LOAD       c64hot2_load
#define L2_HOT2_BYTES      ((uint32_t)(uintptr_t)c64hot2_size)
#define L2_HOT2_RUN_PTR(s) ((uint8_t *)c64hot2_run)
#define L2_CONST_LOAD      c64l2c_load
#define L2_CONST_BYTES     ((uint32_t)(uintptr_t)c64l2c_size)
#define L2_CONST_RUN_PTR(s) ((uint8_t *)c64l2c_run)
#else
#define L2_BYTES           4096u
static uint8_t host_l2_image[L2_BYTES];
static uint8_t host_c64hot_run[L2_BYTES];
#define L2_LOAD            host_l2_image
#define L2_RUN_PTR(s)      host_c64hot_run
#define L2_HOST_BAD(s)     (memcmp(host_c64hot_run, L2_LOAD, L2_BYTES) != 0)
#endif
/* The L2 code's checksum also per block of 1 KB (l2_scan): which blocks another user of the pool overwrote is
 * counted and logged. */
/* RGB output (native 1280 route, rgbout.c): pictures go into a layermanager displayable in Carmine VRAM by PCI
 * master writes when the host's SEI + mailbox ask for it; without them nothing changes. Needs memTab 4: its
 * RGBOUT_IO_BYTES after the L2 code take the mailbox reads during get-picture (the code stays intact); the
 * pixels go through the SDRAM staging frame (rgbout.h). */
#ifndef SHIM_RGBOUT
#define SHIM_RGBOUT        1
#endif
#define SHIM_MAGIC         0x41564331u      /* 'AVC1' */
#define SHIM_MAX_INST      4

#define SHIM_LOG_LEVEL     10               /* cicaalive's SetDbgLvl: lines at <= 10 are printed */
/* Wide mode: a picture wider than this is scaled horizontally into vdd's frame pitch
 * (1280 -> 720) instead of being cut to it; up to this width the left `pitch` columns are copied as before */
#define SHIM_SCALE_MIN_W   800u
#ifndef SHIM_LOG_EVERY
#define SHIM_LOG_EVERY     300u             /* a status line every N pictures handed to vdd */
#endif

/* outArgs words */
#define OA_EXTERR   1
#define OA_CONSUMED 2
#define OA_FTYPE    3
#define OA_OUTID    4
#define OA_FLAGS    5
#define OA_FLAG_PICTURE 0x100u
#define OA_FLAG_EOS     0x200u

/* Decoder error numbers the shim acts on */
#define AVC_ERR_RES_CHANGED     0x2au
#define AVC_ERR_MEM_ALLOC       0x2bu
#define AVC_ERRBIT_FATAL        (1u << 14)

#define SHIM_VERSION_STR "c64avc v0.1.0 High (bmw-cic dsp-h264 shim 2)"

typedef struct pend_pic {
    int         valid;
    avcd_out_t  o;                      /* deferred output: o.src_* in the decoder's buffer, o.ts = inputID */
    int32_t     ftype;
} pend_pic_t;

typedef struct shim_inst {
    IALG_Fxns  *fxns;           /* word 0: XDAIS instance header (vdd stores the table address) */
    uint32_t    magic;
    avcd_t      dec;
    avc_pool_t  pool;
    avc_pool_t  pool_in;        /* memTab 3 (internal), the `in` pool of `pool` */
    int         dec_created;
    uint8_t    *in_buf;         /* picture being collected / NAL being decoded, with start codes */
    uint32_t    in_len;
    uint32_t    in_vcl;         /* VCL NALs in in_buf */
    uint32_t    in_first_type;  /* NAL type of the first VCL NAL in in_buf */
    int         accumulate;     /* feeding mode, see the top of the file */
    int         flushing;       /* decoder is in flush mode (control 5) */
    int         flush_req;      /* control 5 seen, done at the next process call (apply_flush) */
    int         warned_b;
    int         no_display_mem; /* display order did not fit in the arena: stay in decode order */
    int         drop_rest;      /* dropping the remaining slices of the picture at a non-IDR switch */
    pend_pic_t  pend;           /* picture waiting for the next get-picture call */
    /* the current vdd call */
    uint32_t    call_id;        /* inArgs inputID */
    uint32_t    call_err;       /* OR of decoder error codes */
    int32_t     call_ftype;     /* -1 or the XDM frame type of a picture decoded in this call */
    uint32_t    diag_len, diag_used, diag_err; /* last picture NAL: bytes in, consumed, decoder error */
    int         call_eos;
    uint32_t    last_id;        /* inputID of the most recent decode call */
    /* stored SPS/PPS (with start codes), replayed after a decoder reset */
    uint8_t     ps[SHIM_PS_BYTES];
    uint32_t    ps_len;
    int         ps_after_vcl, ps_overflow;
    /* logging */
    uint32_t    n_err_logged, n_drop_logged, n_ctl_logged;
    uint32_t    sps_logged;     /* a digest of the last SPS logged (it is repeated at every IDR) */
    uint32_t    out_pitch, out_rows;
    /* Wide mode: pictures wider than SHIM_SCALE_MIN_W are scaled horizontally to the frame pitch */
    uint32_t    hs_w, hs_wout;  /* sizes the tables were made for (0: none) */
    int         hs_ok;          /* hscale_init accepted them */
    hscale_t    hs_y, hs_c;     /* Y: w -> pitch, CbCr: w/2 -> pitch/2 */
    uint32_t    t_sum, t_n, t_max, c_sum;
    uint32_t    t_idr_sum, t_idr_n;     /* the IDR pictures among them */
    IDMA2_ChannelRec *dma_recs;
    uint32_t    l2_sum;         /* checksum of the L2 code image (memTab 4 / L2RGN) */
#ifdef _TMS320C6X
    uint32_t    l2_hot2_sum;    /* checksum of persistent L2HOT2 (0x13c00..0x15aff in memTab 3) */
    uint32_t    l2_const_sum;   /* checksum of persistent L2CONST (0x15b00..0x169ff in memTab 3) */
#endif
    const yuvpack_stream_t *rgb_m;  /* the stream's colour (range, BT.709 or not) for the output, from the SPS's VUI */
    uint32_t pend_serial;           /* c64avc: the decoder's serial of the picture in pend (rows converted during the decode) */
    IALG_MemRec mem[SHIM_NUM_MEMTABS];  /* as given to algInit, returned by algFree */
} shim_inst_t;

shim_stats_t shim_stats;
static shim_inst_t *g_inst[SHIM_MAX_INST];
static int g_last_alloc_h264;   /* the most recent algAlloc was for H.264 (calls without a handle) */
static int g_inited;            /* .bss: zero in the loaded image (hex6x --fill=0) and after blob_init */

/* ------------------------------------------------------------------------------------------------ */
/* Original tables                                                                                  */

static const uint32_t orig_cal_words[13] = {
    ORIG_CAL_IMPLID, ORIG_CAL_ACTIVATE, ORIG_CAL_ALLOC, ORIG_CAL_ALGCONTROL, ORIG_CAL_DEACTIVATE,
    ORIG_CAL_FREE, ORIG_CAL_INIT, ORIG_CAL_MOVED, ORIG_CAL_NUMALLOC, ORIG_CAL_PROCESS, ORIG_CAL_CONTROL,
    ORIG_CAL_EXT2C, ORIG_CAL_EXT30
};
static const uint32_t orig_idma2_words[5] = {
    ORIG_IDMA2_IMPLID, ORIG_IDMA2_CHANGE, ORIG_IDMA2_GETCNT, ORIG_IDMA2_GETCHANS, ORIG_IDMA2_INIT
};
const IALG_Fxns  *shim_orig_fxns  = (const IALG_Fxns *)orig_cal_words;
const IDMA2_Fxns *shim_orig_idma2 = (const IDMA2_Fxns *)orig_idma2_words;
/* the words themselves, for the blob header (the patch tool checks them against the image) */
const uint32_t *const shim_orig_cal_words_p = orig_cal_words;
const uint32_t *const shim_orig_idma2_words_p = orig_idma2_words;

/* ------------------------------------------------------------------------------------------------ */
/* Image services: log, cache write-back, time                                                      */

#ifdef _TMS320C6X
typedef int (*dbg_printf_fn)(int level, const char *fmt, ...);
typedef void (*cache_wb_fn)(void *addr, uint32_t bytes, int wait);
typedef uint32_t (*htime_fn)(void);
#define LOG(args)        (((dbg_printf_fn)IMG_DBG_PRINTF) args)
#define CACHE_WB(a, n)   (((cache_wb_fn)IMG_CACHE_WB_RANGE)((a), (n), 1))
#define CACHE_WBINV_L1D(a, n) (((cache_wb_fn)IMG_CACHE_WBINV_L1D)((a), (n), 1))
#define CACHE_INV_L1P(a, n)   (((cache_wb_fn)IMG_CACHE_INV_L1P)((a), (n), 1))
#define HTIME()          (((htime_fn)IMG_HTIME)())
typedef int (*sem_pend_fn)(void *sem, uint32_t timeout);
typedef void (*sem_post_fn)(void *sem);
#define SEM_PEND(s, t)   (((sem_pend_fn)IMG_SEM_PEND)((s), (t)))
#define SEM_POST(s)      (((sem_post_fn)IMG_SEM_POST)(s))
void blob_init(void);
#else
static int host_printf_none(int level, const char *fmt, ...) { (void)level; (void)fmt; return 0; }
static void host_wb_none(void *addr, uint32_t bytes, int wait) { (void)addr; (void)bytes; (void)wait; }
static uint32_t host_htime_none(void) { return 0; }
int (*shim_host_printf)(int level, const char *fmt, ...) = host_printf_none;
void (*shim_host_cache_wb)(void *addr, uint32_t bytes, int wait) = host_wb_none;
uint32_t (*shim_host_htime)(void) = host_htime_none;
void (*shim_host_on_pool)(int take);
uint32_t shim_host_pool_yield_ticks = 0xffffffffu;
void (*shim_host_l1)(int l1p, const void *a, uint32_t n);
void (*shim_host_on_l2_copy)(uint8_t *dst, uint32_t ofs, uint32_t n);
int (*shim_host_l2_fetch_ok)(const uint8_t *img, uint32_t n);
const uint8_t *shim_host_l2_image;
uint32_t shim_host_l2_bytes;
int shim_host_l2_part;
int (*shim_host_waiter)(void);
void (*shim_host_on_run)(void *codec, int start);
void (*shim_host_on_row)(uint32_t y_start, uint32_t n_rows);
#define LOG(args)        (shim_host_printf args)
#define CACHE_WB(a, n)   (shim_host_cache_wb((a), (n), 1))
#define CACHE_WBINV_L1D(a, n) do { if (shim_host_l1) shim_host_l1(0, (a), (n)); } while (0)
#define CACHE_INV_L1P(a, n)   do { if (shim_host_l1) shim_host_l1(1, (a), (n)); } while (0)
#define HTIME()          (shim_host_htime())
#endif
#define L SHIM_LOG_LEVEL

/* The image's cache_wb_range (0x81fa63a0) writes (bytes + 3) >> 2 straight into L2WWC, whose word count is
 * 16 bits on the C64x: one call covers at most 65535 words (~256 KB), truncating larger planes (e.g. a 345600 B
 * Y plane would wrap to 20864 words and leave the lower rows stale in SDRAM). Write back in 128 KB pieces. */
#define CACHE_WB_PIECE 0x20000u
static void cache_wb_all(uint8_t *a, uint32_t n)
{
    while (n) {
        uint32_t k = n > CACHE_WB_PIECE ? CACHE_WB_PIECE : n;
        CACHE_WB(a, k);
        a += k;
        n -= k;
    }
}

/* htime counts -> microseconds (62.5 counts per us, inferred) */
static uint32_t ht_us(uint32_t t) { return t / 125u * 2u + (t % 125u) * 2u / 125u; }

void shim_ensure_init(void)
{
    if (!g_inited) {
#ifdef _TMS320C6X
        blob_init();            /* zeroes .bss/.far (g_inited too) and copies .cinit */
#endif
        g_inited = 1;
    }
}

/* ------------------------------------------------------------------------------------------------ */
/* Instance registry                                                                                */

static shim_inst_t *ours(IALG_Handle h)
{
    int i;
    if (h == 0)
        return 0;
    for (i = 0; i < SHIM_MAX_INST; i++)
        if (g_inst[i] == (shim_inst_t *)h && g_inst[i]->magic == SHIM_MAGIC)
            return g_inst[i];
    return 0;
}

static int reg_add(shim_inst_t *s)
{
    int i;
    for (i = 0; i < SHIM_MAX_INST; i++)
        if (g_inst[i] == 0) { g_inst[i] = s; return 0; }
    return -1;
}

static void reg_del(shim_inst_t *s)
{
    int i;
    for (i = 0; i < SHIM_MAX_INST; i++)
        if (g_inst[i] == s) g_inst[i] = 0;
}

static int params_are_h264(const void *params)
{
    const uint8_t *p = (const uint8_t *)params;
    if (p == 0)
        return 0;
    if (*(const uint32_t *)p < PARAMS_MIN_SIZE)     /* params->size */
        return 0;
    return *(const uint32_t *)(p + PARAMS_OFS_STREAM_TYPE) == STREAM_TYPE_H264;
}

/* ------------------------------------------------------------------------------------------------ */
/* NAL parsing (only what the feeder needs)                                                         */

typedef struct bits {
    const uint8_t *p;
    uint32_t len, pos, zeros;   /* byte position, consecutive zero bytes (emulation prevention) */
    uint32_t cur, left;         /* current byte, bits left in it */
} bits_t;

static int bits_next_byte(bits_t *b)
{
    while (b->pos < b->len) {
        uint8_t c = b->p[b->pos++];
        if (b->zeros >= 2 && c == 3) { b->zeros = 0; continue; }   /* emulation prevention byte */
        b->zeros = c == 0 ? b->zeros + 1 : 0;
        b->cur = c;
        b->left = 8;
        return 0;
    }
    return -1;
}

static int bits_get1(bits_t *b)
{
    if (b->left == 0 && bits_next_byte(b) != 0)
        return -1;
    b->left--;
    return (int)((b->cur >> b->left) & 1u);
}

/* ue(v); returns 0xffffffff on a truncated or oversized code */
static uint32_t bits_ue(bits_t *b)
{
    uint32_t lz = 0, v = 0, i;
    int bit;
    while ((bit = bits_get1(b)) == 0)
        if (++lz > 24)
            return 0xffffffffu;
    if (bit < 0)
        return 0xffffffffu;
    for (i = 0; i < lz; i++) {
        bit = bits_get1(b);
        if (bit < 0)
            return 0xffffffffu;
        v = (v << 1) | (uint32_t)bit;
    }
    return (1u << lz) - 1u + v;
}

/* first_mb_in_slice and slice_type of a slice NAL (header byte at nal[0]) */
static void slice_head(const uint8_t *nal, uint32_t len, uint32_t *first_mb, uint32_t *slice_type)
{
    bits_t b;
    memset(&b, 0, sizeof(b));
    b.p = nal + 1;
    b.len = len - 1;
    *first_mb = bits_ue(&b);
    *slice_type = bits_ue(&b);
}

/* ------------------------------------------------------------------------------------------------ */
/* Decoding                                                                                         */

static uint32_t xdm_ext_error(uint32_t avc_err)
{
    /* Decoder status bits 8 (applied concealment) .. 14 (fatal) -> XDM bits 9 .. 15 (the names vdd prints).
     * The low byte (Ittiam's error number in vdd's print) stays 0: codec-specific low bytes differ. */
    return ((avc_err >> 8) & 0x7fu) << 9;
}

static int32_t xdm_frame_type(uint32_t iv_type)
{
    /* Decoder picture types 0..3 match XDM IVIDEO_I/P/B/IDR_FRAME 0..3 */
    return iv_type <= 3u ? (int32_t)iv_type : 1;
}

static void buf_append(uint8_t *dst, uint32_t *dlen, const uint8_t *nal, uint32_t len)
{
    dst[(*dlen)++] = 0; dst[(*dlen)++] = 0; dst[(*dlen)++] = 0; dst[(*dlen)++] = 1;
    memcpy(dst + *dlen, nal, len);
    *dlen += len;
}

static void log_error(shim_inst_t *s, uint32_t err, uint32_t where)
{
    shim_stats.n_decode_errors++;
    shim_stats.last_error = err;
    if (s->n_err_logged < 16 || (shim_stats.n_decode_errors & 255u) == 0) {
        s->n_err_logged++;
        LOG((L, "avc: err libavc=0x%x xdm=0x%x nal %d (errors %d)", err, xdm_ext_error(err), where,
             shim_stats.n_decode_errors));
    }
}

static void drop_pending(shim_inst_t *s, const char *why)
{
    if (!s->pend.valid)
        return;
    s->pend.valid = 0;
    shim_stats.n_dropped++;
    if (s->n_drop_logged < 8 || (shim_stats.n_dropped & 255u) == 0) {
        s->n_drop_logged++;
        LOG((L, "avc: picture id 0x%x dropped (%s), dropped %d", s->pend.o.ts, why, shim_stats.n_dropped));
    }
}

static void take_output(shim_inst_t *s, const avcd_out_t *o)
{
    if (s->pend.valid)
        drop_pending(s, "newer picture");
    s->pend.valid = 1;
    s->pend.o = *o;
    s->pend_serial = avcd_c64avc_out_serial(&s->dec);   /* 0: not the picture of the decode call just made */
    s->pend.ftype = xdm_frame_type(o->pic_type);
}

static void decode_raw(shim_inst_t *s, const uint8_t *buf, uint32_t len, int is_pic, int depth);

/* Sums of the words and running sums, two lanes. In blocks of 256 words: a fixed trip count keeps the inner
 * loop software-pipelined and under the interrupt threshold (-mi2000); with one loop over all ~15.6 K
 * words cl6x made it interruptible at ii 6 (~190 us per call). */
static uint32_t l2_sum(const uint8_t *p, uint32_t bytes)
{
    const uint32_t *w = (const uint32_t *)p;
    uint32_t a0 = 0x9e3779b9u, a1 = 0, b0 = 0, b1 = 0, i, j, n = bytes / 4u;
    for (i = 0; i + 256u <= n; i += 256u) {
        const uint32_t *q = w + i;
#ifdef _TMS320C6X
#pragma MUST_ITERATE(128, 128, 128)
#endif
        for (j = 0; j < 256u; j += 2u) {
            a0 += q[j];
            a1 += q[j + 1u];
            b0 += a0;
            b1 += a1;
        }
    }
    for (; i < n; i++) {
        a0 += w[i];
        b0 += a0;
    }
    return (a0 + 3u * a1) ^ ((b0 << 7) | (b0 >> 25)) ^ ((b1 << 13) | (b1 >> 19));
}

/* The L2 code must be in place before the decoder runs: vdd's Scratch pool is only ours during the
 * call, another codec may have used it since. A checksum of the 60 KB (about 25 us, estimated) decides;
 * a copy (from SDRAM) is followed by an L1D write-back (the copy's stores may sit in L1D lines the
 * checksum loaded) and an L1P invalidate of the range. -1: still wrong after the copy, do not decode. */
static int l2_ensure(shim_inst_t *s)
{
    uint8_t *run = L2_RUN_PTR(s);
    shim_stats.n_l2_check++;
    if (l2_sum(run, L2_BYTES) != s->l2_sum) {
        memcpy(run, L2_LOAD, L2_BYTES);
        CACHE_WBINV_L1D(run, L2_BYTES);
        CACHE_INV_L1P(run, L2_BYTES);
        shim_stats.n_l2_copy++;
        if (shim_stats.n_l2_copy <= 2u || (shim_stats.n_l2_copy & 255u) == 0)
            LOG((L, "avc: L2 code copied to 0x%x (%d B), copy %d", (uint32_t)(uintptr_t)run, L2_BYTES,
                 shim_stats.n_l2_copy));
        if (l2_sum(run, L2_BYTES) != s->l2_sum) {
            shim_stats.n_l2_fail++;
            if (shim_stats.n_l2_fail <= 4u)
                LOG((L, "avc: L2 code at 0x%x wrong after copy: decode refused", (uint32_t)(uintptr_t)run));
            return -1;
        }
    }
#ifdef _TMS320C6X
    if (L2_HOT2_BYTES > 0u) {
        uint8_t *run2 = L2_HOT2_RUN_PTR(s);
        if (l2_sum(run2, L2_HOT2_BYTES) != s->l2_hot2_sum) {
            memcpy(run2, L2_HOT2_LOAD, L2_HOT2_BYTES);
            CACHE_WBINV_L1D(run2, L2_HOT2_BYTES);
            CACHE_INV_L1P(run2, L2_HOT2_BYTES);
            shim_stats.n_l2_copy++;
            LOG((L, "avc: L2HOT2 restored to 0x%x (%d B)", (uint32_t)(uintptr_t)run2, L2_HOT2_BYTES));
            if (l2_sum(run2, L2_HOT2_BYTES) != s->l2_hot2_sum) {
                shim_stats.n_l2_fail++;
                if (shim_stats.n_l2_fail <= 4u)
                    LOG((L, "avc: L2HOT2 at 0x%x wrong after copy: decode refused", (uint32_t)(uintptr_t)run2));
                return -1;
            }
        }
    }
    if (L2_CONST_BYTES > 0u) {
        uint8_t *runc = L2_CONST_RUN_PTR(s);
        if (l2_sum(runc, L2_CONST_BYTES) != s->l2_const_sum) {
            memcpy(runc, L2_CONST_LOAD, L2_CONST_BYTES);
            CACHE_WBINV_L1D(runc, L2_CONST_BYTES);
            shim_stats.n_l2_copy++;
            LOG((L, "avc: L2CONST restored to 0x%x (%d B)", (uint32_t)(uintptr_t)runc, L2_CONST_BYTES));
            if (l2_sum(runc, L2_CONST_BYTES) != s->l2_const_sum) {
                shim_stats.n_l2_fail++;
                if (shim_stats.n_l2_fail <= 4u)
                    LOG((L, "avc: L2CONST at 0x%x wrong after copy: decode refused", (uint32_t)(uintptr_t)runc));
                return -1;
            }
        }
    }
#endif
    return 0;
}

/* the checksum of the load image */
static void l2_image_sums(shim_inst_t *s)
{
    s->l2_sum = l2_sum(L2_LOAD, L2_BYTES);
}

/* ------------------------------------------------------------------------------------------------ */
/* vdd's L2 Scratch pool, handed on inside long calls                                               */
/*
 * vdd holds its Scratch-pool semaphore (the handle word at 0x8191c848: SEM_pend in vdd_alg_activate, SEM_post in
 * vdd_alg_deactivate) around every process call, covering the entire decode of a picture. The audio decoding task
 * (static TSK priority 12, above tskVideoDecode's 4) pends on the same semaphore on its frame path (0x81f3b018:
 * ctx+0xe44 == 0 -> 0x81f1c468 = SEM_pend forever), so a long decode stalls audio decoding and can cause audio
 * underflows while data remains in the ES ring.
 * Inside a decode call, once per MB row (via the decoder's row hook) after SHIM_POOL_YIELD_MS of holding the
 * semaphore, and around rgbout's waits, the shim posts the semaphore and pends on it again so a waiting higher-
 * priority audio task can run, use the pool, and post it back. Because the Scratch pool contents may be overwritten
 * during the yield, the row hook runs l2_ensure and re-initializes the decoder's scratch state before returning,
 * and rgbout re-reads its L2 io area. Persistent decoder state lives in memTab 3 (vdd's State pool), not in the
 * Scratch pool.
 */
#ifndef SHIM_POOL_YIELD
#define SHIM_POOL_YIELD     1               /* needs the decoder's row hook (ih264d_bmw_row_hook) */
#endif
#ifndef SHIM_POOL_YIELD_MS
#define SHIM_POOL_YIELD_MS  12u
#endif
#define SHIM_HT_PER_MS      62500u          /* htime counts per ms (inferred, shim_image.h) */
/* VDD_POOL_SEM_PTR, vdd's Scratch-pool semaphore handle: shim_image.h */

static struct {
    shim_inst_t *s;             /* our instance in a process call (vdd holds the pool for it), else 0 */
    void *sem;
    int released;
    uint32_t t_held;            /* htime the pool was (re)taken */
    uint32_t t_rel, yield_ticks;    /* htime it was handed on; total time handed on (decode times leave it out) */
    uint32_t w_hold_max, w_yield, w_copy;   /* the SHIM_LOG_EVERY window */
    uint32_t n_rows;            /* row hook calls */
} PY;

/* htime since t0, 0 if the clock reads earlier than t0 (htime can step back by up to one tick, pcim.c) */
static uint32_t ht_since(uint32_t t0)
{
    uint32_t d = HTIME() - t0;
    return d >= 0x80000000u ? 0u : d;
}

static void pool_hold_note(void)
{
    uint32_t h = ht_since(PY.t_held);
    if (h > PY.w_hold_max)
        PY.w_hold_max = h;
    if (h > shim_stats.pool_hold_max)
        shim_stats.pool_hold_max = h;
}

/* 0: hand the pool on; 1: take it back (nothing if it was not handed on). Only inside our process calls. */
static void shim_pool(int take)
{
    if (!PY.s)
        return;
    if (!take) {
        if (PY.released)
            return;
        pool_hold_note();
        PY.released = 1;
        PY.t_rel = HTIME();
#ifdef _TMS320C6X
        SEM_POST(PY.sem);
#else
        if (shim_host_on_pool)
            shim_host_on_pool(0);
#endif
        return;
    }
    if (!PY.released)
        return;
#ifdef _TMS320C6X
    SEM_PEND(PY.sem, 0xffffffffu);      /* SYS_FOREVER, as vdd_alg_activate */
#else
    if (shim_host_on_pool)
        shim_host_on_pool(1);
#endif
    PY.released = 0;
    PY.yield_ticks += ht_since(PY.t_rel);
    PY.t_held = HTIME();
    shim_stats.n_pool_yield++;
    PY.w_yield++;
}

static int l2_ensure(shim_inst_t *s);

#if SHIM_POOL_YIELD

/* ensure L2 code is intact before returning to the decoder */
static void row_ensure(shim_inst_t *s)
{
    l2_ensure(s);
}

/* decoder row hook (called once per MB row) */
static void row_hook(void)
{
    shim_inst_t *s = PY.s;
    uint32_t c0;
    const uint32_t ms = SHIM_POOL_YIELD_MS;
#ifdef _TMS320C6X
    const uint32_t th = ms * SHIM_HT_PER_MS;
#else
    const uint32_t th = shim_host_pool_yield_ticks == 0xffffffffu ? ms * SHIM_HT_PER_MS
                                                                  : shim_host_pool_yield_ticks;
#endif
    PY.n_rows++;
    shim_stats.n_row_hook++;
    if (!s || PY.released || ht_since(PY.t_held) < th) {
        return;
    }
    c0 = shim_stats.n_l2_copy;
    shim_pool(0);
    shim_pool(1);
    row_ensure(s);
    /* Re-initialize QDMA completion markers in L2SCR after audio may have overwritten 0x500 */
    avcd_c64avc_set_scratch(&s->dec, s->mem[MT_L2].base, L2_CODE_SPAN);
#ifndef _TMS320C6X
    if (L2_HOST_BAD(s))
        shim_stats.n_l2_bad_run++;
#endif
    if (shim_stats.n_l2_copy != c0) {
        shim_stats.n_pool_copy++;
        PY.w_copy++;
    }
}
#endif

/* process entry / exit for our instance (vdd's activate .. deactivate hold the pool around it) */
static void pool_enter(shim_inst_t *s)
{
#ifdef _TMS320C6X
    PY.sem = *(void *volatile *)VDD_POOL_SEM_PTR;
    PY.s = PY.sem ? s : 0;
#else
    PY.s = s;
#endif
    PY.released = 0;
    PY.t_held = HTIME();
#if SHIM_POOL_YIELD
    /* avcd.h's row hook pointer (blob_init zeroes .bss, so set on every call) */
    ih264d_bmw_row_hook = row_hook;
#endif
}

static void pool_leave(void)
{
    if (!PY.s)
        return;
    shim_pool(1);               /* never back to vdd without it */
    pool_hold_note();
    PY.s = 0;
}


/* Decode time by the picture's NAL size, since the last log lines: pictures, time, longest, per size class (bytes) */
static const uint32_t dk_lim[3] = { 3000u, 8000u, 30000u };
static struct { uint32_t n, sum, max; } DK[4];
static void dk_note(uint32_t bytes, uint32_t t)
{
    uint32_t k = 0;
    while (k < 3u && bytes >= dk_lim[k])
        k++;
    DK[k].n++;
    DK[k].sum += t;
    if (t > DK[k].max)
        DK[k].max = t;
}
static void dk_log(void)
{
    uint32_t k, a[4];
    for (k = 0; k < 4u; k++)
        a[k] = DK[k].n ? ht_us(DK[k].sum / DK[k].n) / 100u : 0u;
    LOG((L, "avc: dk %d %d %d | %d %d %d | %d %d %d | %d %d %d", DK[0].n, a[0], ht_us(DK[0].max) / 1000u, DK[1].n, a[1],
         ht_us(DK[1].max) / 1000u, DK[2].n, a[2], ht_us(DK[2].max) / 1000u, DK[3].n, a[3], ht_us(DK[3].max) / 1000u));
    memset(DK, 0, sizeof(DK));
}

#if SHIM_RGBOUT
/* c64avc's row callback: the macroblock row just deblocked, still in L2, to rgbout (converted there and then;
 * rgbout.h rgbout_rows). The strips use the decoder's own L2 that is dead at this point, nothing of the L2 code. */
static void row_fn(void *user, uint32_t serial, uint32_t y_start, uint32_t width, const uint8_t *y_top,
                   const uint8_t *uv_top, uint32_t n_top, const uint8_t *y_cur, const uint8_t *uv_cur, uint32_t n_cur,
                   uint32_t stride)
{
    shim_inst_t *s = (shim_inst_t *)user;
    rgbout_rows_t a;
    a.serial = serial;
    a.y_start = y_start;
    a.width = width;
    a.n_top = n_top;
    a.n_cur = n_cur;
    a.stride = stride;
    a.y_top = y_top;
    a.uv_top = uv_top;
    a.y_cur = y_cur;
    a.uv_cur = uv_cur;
    a.io = (uint8_t *)s->mem[MT_L2].base + L2_CODE_SPAN;
    a.io_bytes = RGBOUT_IO_BYTES;
    a.main_bytes = a.ref_bytes = 0;
    a.scr_main = avcd_c64avc_row_scratch(&s->dec, 0, &a.main_bytes);
    a.scr_ref = avcd_c64avc_row_scratch(&s->dec, 1, &a.ref_bytes);
#ifndef _TMS320C6X
    if (shim_host_on_row)
        shim_host_on_row(y_start, n_top + n_cur);
#endif
    rgbout_rows(&a);
}

/* rgbout reads the decoder's picture through the cache after all (get-picture): its lines are dropped first */
static shim_inst_t *src_s;
static void src_cpu(void)
{
    if (src_s)
        avcd_c64avc_src_cpu(&src_s->dec);
}
#endif

/* Every decoder call goes through here (ensuring L2 code is intact first) and notifies rgbout of each decoded
 * picture so backlog tracking stays in sync. */
static void dec_call(shim_inst_t *s, const uint8_t *buf, uint32_t len, uint32_t ts, avcd_out_t *o)
{
    if (l2_ensure(s) != 0) {
        memset(o, 0, sizeof(*o));
        o->error_code = AVC_ERRBIT_FATAL;
        return;
    }
#ifndef _TMS320C6X
    if (L2_HOST_BAD(s))
        shim_stats.n_l2_bad_run++;
#endif
    avcd_c64avc_set_scratch(&s->dec, s->mem[MT_L2].base, L2_CODE_SPAN);
#if SHIM_RGBOUT
    /* (at every call: a restart makes a new decoder) the rows go to rgbout as they are decoded; a picture is read
     * through the cache only when rgbout or the pool output asks (src_cpu) */
    avcd_c64avc_set_row_fn(&s->dec, row_fn, s);
    avcd_c64avc_set_lazy_inv(&s->dec, 1);
    rgbout_row_begin(s->rgb_m && !s->dec.display_order && !s->flushing, s->rgb_m);
    {
        uint32_t r0 = rgbout_row_ticks();
#endif
    avcd_decode(&s->dec, buf, len, ts, 0, 0, o);
#if SHIM_RGBOUT
        PY.yield_ticks += rgbout_row_ticks() - r0;      /* the decode times leave it out (it is in rgbout's conv) */
    }
    rgbout_row_end(o, avcd_c64avc_out_serial(&s->dec), o->frame_decoded && o->output_present && o->error_code == 0);
    /* a picture that waits for the bus: started here too if the transfer before has ended */
    rgbout_pump((uint8_t *)s->mem[MT_L2].base + L2_CODE_SPAN, RGBOUT_IO_BYTES);
#endif
#if SHIM_RGBOUT
    if (o->frame_decoded) {
        rgbout_decoded();
    }
#endif
}

/* reset the decoder in the given output order and replay the stored SPS/PPS */
static int restart(shim_inst_t *s, int display_order, const char *why)
{
    uint32_t e;
    shim_stats.n_restart++;
    drop_pending(s, "decoder restart");
    s->dec.display_order = display_order;
    e = avcd_reset(&s->dec);
    LOG((L, "avc: restart (%s), %s order, replay %d B, reset 0x%x", why, display_order ? "display" : "decode",
         s->ps_overflow ? 0 : s->ps_len, e));
    if (e)
        return -1;
    if (!s->ps_overflow && s->ps_len)
        decode_raw(s, s->ps, s->ps_len, 0, 1);
    return 0;
}

/* One or more decode calls over buf (start codes included). depth: restart nesting guard. */
static void decode_raw(shim_inst_t *s, const uint8_t *buf, uint32_t len, int is_pic, int depth)
{
    uint32_t done = 0, t0, t1, y0, tk = 0;
    avcd_out_t o;

    if (is_pic)
        drop_pending(s, "not fetched");   /* its buffer may be reused by this decode */
    while (done < len) {
        t0 = HTIME();
        y0 = PY.yield_ticks;
        dec_call(s, buf + done, len - done, s->call_id, &o);
        t1 = ht_since(t0);
        t1 = t1 > PY.yield_ticks - y0 ? t1 - (PY.yield_ticks - y0) : 0u;   /* our own time only */
        tk += t1;
        shim_stats.n_decode_calls++;
        if (is_pic) { s->diag_len = len - done; s->diag_used = o.bytes_consumed; s->diag_err = o.error_code; }
        if ((o.error_code & 0xffu) == AVC_ERR_RES_CHANGED && depth == 0) {
            /* new SPS with another size / VUI: reset the decoder and replay the same data */
            if (restart(s, s->dec.display_order, "stream changed") == 0) {
                decode_raw(s, buf + done, len - done, is_pic, depth + 1);
                return;
            }
        }
        if ((o.error_code & 0xffu) == AVC_ERR_MEM_ALLOC && depth == 0 && s->dec.display_order) {
            /* display-order delay does not fit in the arena: fall back to decode order */
            s->no_display_mem = 1;
            if (restart(s, 0, "no memory for display order") == 0) {
                decode_raw(s, buf + done, len - done, is_pic, depth + 1);
                return;
            }
        }
        if (o.error_code) {
            s->call_err |= o.error_code;
            log_error(s, o.error_code, buf[done + 4 < len ? done + 4 : done] & 0x1fu);
        }
        if (o.frame_decoded) {
            s->call_ftype = xdm_frame_type(o.pic_type);
            shim_stats.n_pics_decoded++;
            s->t_sum += t1;
            s->t_n++;
            if (is_pic)
                dk_note(len, tk);
            tk = 0;
            if (t1 > s->t_max) s->t_max = t1;
            if (s->call_ftype == 3) {
                s->t_idr_sum += t1;
                s->t_idr_n++;
            }
            if (t1 > shim_stats.dec_time_max) shim_stats.dec_time_max = t1;
            if (shim_stats.n_pics_decoded == 1) {
                LOG((L, "avc: first picture %dx%d type %d, %d us, err 0x%x, arena peak %d", o.pic_wd,
                     o.pic_ht, s->call_ftype, ht_us(t1), o.error_code, s->pool.peak));
                LOG((L, "avc: internal 0x%x: %d of %d hinted allocations, %d of %d B", (uint32_t)(uintptr_t)s->pool_in.base,
                     s->pool.n_hint_in, s->pool.n_hint, s->pool_in.peak, s->pool_in.size));
            }
        }
        if (o.output_present)
            take_output(s, &o);
        if (o.bytes_consumed == 0)
            break;
        done += o.bytes_consumed;
    }
}

static void flush_au(shim_inst_t *s)
{
    if (s->in_vcl)
        decode_raw(s, s->in_buf, s->in_len, 1, 0);
    s->in_len = 0;
    s->in_vcl = 0;
}

static void store_ps(shim_inst_t *s, const uint8_t *nal, uint32_t len)
{
    if (s->ps_after_vcl) {      /* a new run of parameter sets replaces the stored one */
        s->ps_len = 0;
        s->ps_overflow = 0;
        s->ps_after_vcl = 0;
    }
    if (s->ps_len + len + 4 > SHIM_PS_BYTES) {
        s->ps_overflow = 1;
        return;
    }
    buf_append(s->ps, &s->ps_len, nal, len);
}

/* after the decoder parses an SPS: log it and pick the output order */
static void after_sps(shim_inst_t *s)
{
    avcd_sps_t q;
    int want;

    avcd_sps_info(&s->dec, &q);
    if (!q.valid)
        return;
    {   /* colour for the output: the VUI's matrix and range; without a video signal type (defaults
         * format 5, range 0, matrix 2), default to BT.601 full range (smpte170m / pc) */
        int known, dflt = !q.vui_present || (q.video_format == 5u && !q.full_range && q.matrix_coeffs == 2u);
        const yuvpack_stream_t *m = yuvpack_stream(dflt ? 1 : (int)q.full_range, dflt ? 6u : q.matrix_coeffs, &known);
        if (m != s->rgb_m)
            LOG((L, "avc: colour %s (VUI %s format %d range %d matrix %d%s)", m->name, q.vui_present ? "yes" : "no",
                 q.video_format, q.full_range, q.matrix_coeffs, known ? "" : ": unknown, BT.601 used"));
        s->rgb_m = m;
#if SHIM_RGBOUT
        rgbout_vui(q.vui_present ? q.matrix_coeffs : 2u);   /* the YCbCr output's ycc word (rgbout.h) */
#endif
    }
    /* Enable display-order output only when the SPS explicitly requests reordering, avoiding unnecessary
     * DPB buffering latency on decode-order streams. */
    want = q.reorder_known && q.num_reorder_frames > 0 && q.profile_idc != 66 && !s->no_display_mem;
    if (s->sps_logged != (q.profile_idc ^ q.level_idc << 8 ^ q.num_ref_frames << 16 ^ q.width_mbs << 20 ^
                          q.height_mbs << 8 ^ q.num_reorder_frames << 26 ^ (uint32_t)want << 31 ^ 1u))
    LOG((L, "avc: SPS profile %d level %d refs %d %dx%d MBs reorder %d%s -> %s order", q.profile_idc,
         q.level_idc, q.num_ref_frames, q.width_mbs, q.height_mbs, q.num_reorder_frames,
         q.reorder_known ? "" : " (not given)", want ? "display" : "decode"));
    s->sps_logged = q.profile_idc ^ q.level_idc << 8 ^ q.num_ref_frames << 16 ^ q.width_mbs << 20 ^
                    q.height_mbs << 8 ^ q.num_reorder_frames << 26 ^ (uint32_t)want << 31 ^ 1u;
    if (want == s->dec.display_order)
        return;
    if (!avcd_initialized(&s->dec))
        avcd_set_display_order(&s->dec, want);
    else
        restart(s, want, "output order");
}

/* one NAL from vdd (header byte first, no start code) */
static void shim_feed(shim_inst_t *s, const uint8_t *nal, uint32_t len)
{
    uint32_t type = nal[0] & 0x1fu, first_mb, slice_type;

    shim_stats.n_nals++;
    if (shim_stats.n_nals == 1)
        LOG((L, "avc: first NAL type %d len %d id 0x%x", type, len, s->call_id));
#if SHIM_RGBOUT
    if (type == 6 && len >= 19u && nal[1] == 0x05u && memcmp(nal + 3, RGBOUT_UUID, 16) == 0) {
        /* the host's mailbox SEI, never passed to the decoder. A picture still being collected belongs to the record
         * before it: decode it first, so rgbout's `decoded` (reset by a new session's SEI) starts at the IDR
         * this SEI comes with, as the host's `sent` does (contract: the SEI-carrying IDR is 1) */
        s->drop_rest = 0;
        if (s->accumulate)
            flush_au(s);
        rgbout_sei(nal, len);
        return;
    }
#endif

    if (type == 1 || type == 5) {
        shim_stats.n_vcl++;
        s->ps_after_vcl = 1;
        slice_head(nal, len, &first_mb, &slice_type);
        if (slice_type != 0xffffffffu && slice_type % 5u == 1u && !s->dec.display_order && !s->warned_b) {
            s->warned_b = 1;
            LOG((L, "avc: B slices but no reorder in the SPS: decode-order output"));
        }
        if (!s->accumulate) {
            if (first_mb == 0) {
                s->in_len = 0;
                buf_append(s->in_buf, &s->in_len, nal, len);
                s->in_vcl = 1;
                s->in_first_type = type;
                decode_raw(s, s->in_buf, s->in_len, 1, 0);
                return;
            }
            /* a picture with several slices: from now on collect whole pictures. The picture this
             * slice belongs to was already fed its first slice alone (incomplete, so not output);
             * in_buf still holds that first slice, so the whole picture is decoded again when complete
             * (SHIM_SWITCH_REDECODE_P for a P picture). */
            s->accumulate = 1;
            shim_stats.accumulate = 1;
            LOG((L, "avc: slice at MB %d (type %d): several slices per picture, collecting pictures from now",
                 first_mb, type));
            if (s->in_vcl && (s->in_first_type == 5 || SHIM_SWITCH_REDECODE_P)) {
                buf_append(s->in_buf, &s->in_len, nal, len);
                s->in_vcl++;
            } else {
                /* Without SHIM_SWITCH_REDECODE_P: drop the remaining slices of a non-IDR picture and
                 * begin collecting with the next picture. */
                s->drop_rest = 1;
                s->in_len = 0;
                s->in_vcl = 0;
            }
            return;
        }
        if (s->drop_rest) {
            if (first_mb != 0)
                return;
            s->drop_rest = 0;
        }
        if (first_mb == 0 && s->in_vcl)
            flush_au(s);
        if (s->in_len + len + 4 > SHIM_IN_BYTES)        /* cannot happen with one picture of < 256 KB */
            flush_au(s);
        if (!s->in_vcl)
            s->in_first_type = type;
        buf_append(s->in_buf, &s->in_len, nal, len);
        s->in_vcl++;
        return;
    }

    /* not a slice: the picture being collected is complete */
    s->drop_rest = 0;
    if (s->accumulate)
        flush_au(s);
    if (type == 7 || type == 8)
        store_ps(s, nal, len);
    if (type == 11)
        s->call_eos = 1;
    s->in_len = 0;
    s->in_vcl = 0;
    buf_append(s->in_buf, &s->in_len, nal, len);
    decode_raw(s, s->in_buf, s->in_len, 0, 0);
    s->in_len = 0;
    if (type == 7)
        after_sps(s);
}

/* leave flush mode (input is ignored while flushing): drain and drop any remaining pictures */
static void leave_flush(shim_inst_t *s)
{
    avcd_out_t o;
    int i;
    for (i = 0; i < 40 && s->flushing; i++) {
        dec_call(s, s->in_buf, 0, 0, &o);
        if (o.output_present) {
            take_output(s, &o);
            drop_pending(s, "decoding resumed after flush");
        } else {
            s->flushing = 0;
        }
    }
    s->flushing = 0;
}

/* ------------------------------------------------------------------------------------------------ */
/* process: decode call and get-picture call                                                        */

/* control 5 (flush), done inside a process call: decode any collected slices, then flush the decoder */
static void apply_flush(shim_inst_t *s)
{
    if (!s->flush_req)
        return;
    s->flush_req = 0;
    /* in immediate mode in_buf only keeps the last (already decoded) first slice */
    if (s->accumulate && s->in_vcl) {
        s->call_id = s->last_id;   /* vdd still has the record of the picture being collected */
        s->call_err = 0;
        s->call_ftype = -1;
        flush_au(s);
    }
    avcd_flush(&s->dec);
    s->flushing = 1;
}

static int32_t h264_decode_call(shim_inst_t *s, XDM_BufDesc *in, uint32_t *ia, uint32_t *oa)
{
    const uint8_t *nal;
    uint32_t len;

    apply_flush(s);
    if (in->numBufs < 1 || in->bufs == 0 || in->bufs[0] == 0 || ia == 0) {
        shim_stats.n_bad_input++;
        oa[OA_EXTERR] = 1u << 14;      /* XDM unsupported param */
        return IALG_EFAIL;
    }
    nal = in->bufs[0];
    len = ia[1];                       /* inArgs.numBytes */
    if (len == 0 || len >= 0x40000u) {
        shim_stats.n_bad_input++;
        oa[OA_EXTERR] = 1u << 14;
        return IALG_EFAIL;
    }
    s->call_id = ia[2];                /* inArgs.inputID: vdd's picture record */
    s->last_id = s->call_id;
    s->call_err = 0;
    s->call_ftype = -1;
    s->call_eos = 0;
    if (s->flushing)
        leave_flush(s);
    shim_feed(s, nal, len);
    oa[OA_EXTERR] = xdm_ext_error(s->call_err);
    oa[OA_CONSUMED] = len;
    oa[OA_FTYPE] = (uint32_t)s->call_ftype;
    oa[OA_FLAGS] = s->call_eos ? OA_FLAG_EOS : 0;
    /* errors are reported in extendedError only: vdd skips the get-picture call after a negative
     * return, while the decoder continues after recoverable errors */
    return IALG_EOK;
}

static int32_t h264_get_picture(shim_inst_t *s, XDM_BufDesc *out, uint32_t *oa)
{
    uint32_t w, h, H, pitch, cpitch, rows, sz0, sz1, sz2, t0, y0;
    int scale;
    uint8_t *y, *cb, *cr;
    avcd_out_t o;

    shim_stats.n_getpic++;
    apply_flush(s);
    if (out->numBufs < 3 || out->bufs == 0 || out->bufs[0] == 0 || out->bufs[1] == 0 || out->bufs[2] == 0)
        return IALG_EFAIL;
    if (!s->pend.valid && s->flushing) {
        dec_call(s, s->in_buf, 0, 0, &o);
        if (o.output_present) {
            take_output(s, &o);
        } else {
            s->flushing = 0;
            LOG((L, "avc: flush done, %d pictures out", shim_stats.n_frames_out));
        }
    }
    if (!s->pend.valid) {
        shim_stats.n_getpic_empty++;
        return IALG_EOK;
    }
    t0 = HTIME();
    y0 = PY.yield_ticks;
    y = out->bufs[0]; cb = out->bufs[1]; cr = out->bufs[2];
    w = s->pend.o.y_wd;
    h = s->pend.o.y_ht;
    /* vdd's frame (tvoAllocVidBuffers): Y w*H, then C1, C2 w*H/4 each, H = 480 or 576; pitch = w.
     * The pitch is taken from the Y size so a pool of another width still gets its own layout. */
    H = h <= 480u ? 480u : (h <= 576u ? 576u : h);
    sz0 = out->bufSizes ? (uint32_t)out->bufSizes[0] : w * H;
    sz1 = out->bufSizes ? (uint32_t)out->bufSizes[1] : w * H / 4u;
    sz2 = out->bufSizes ? (uint32_t)out->bufSizes[2] : w * H / 4u;
    pitch = (sz0 % H == 0) ? sz0 / H : w;
    if (pitch == 0)
        pitch = w;
    cpitch = pitch / 2u;
    rows = h;
    if (pitch * rows > sz0) rows = sz0 / pitch;
    if (cpitch && cpitch * (rows / 2u) > sz1) rows = sz1 / cpitch * 2u;
    if (cpitch && cpitch * (rows / 2u) > sz2) rows = sz2 / cpitch * 2u;
    scale = w > SHIM_SCALE_MIN_W && w > pitch && s->pend.o.src_y && s->pend.o.src_uv;
    if (scale && (s->hs_w != w || s->hs_wout != pitch)) {
        s->hs_w = w;
        s->hs_wout = pitch;
        s->hs_ok = hscale_init(&s->hs_y, (int32_t)(w & ~1u), (int32_t)(pitch & ~1u)) == 0 &&
                   hscale_init(&s->hs_c, (int32_t)(w / 2u), (int32_t)(pitch / 2u)) == 0;
        s->out_pitch = 0;           /* log the geometry again */
    }
    if (scale && !s->hs_ok)
        scale = 0;                  /* ratio outside (1, 2]: cut as before (logged below) */
    if (pitch != s->out_pitch || rows != s->out_rows) {
        s->out_pitch = pitch;
        s->out_rows = rows;
        LOG((L, "avc: output %dx%d %s frame pitch %d/%d rows %d, sizes %d/%d/%d", w, h, scale ? "scaled to" : "into",
             pitch, cpitch, rows, sz0, sz1, sz2));
    }
#if SHIM_RGBOUT
    if (!s->rgb_m) {
        int known;
        s->rgb_m = yuvpack_stream(1, 6u, &known);
    }
    /* the L2 code area as the conversion's strips (no L2 code runs in get-picture; the next decode call's
     * l2_ensure copies the code back), the io area after it */
    src_s = s;
    rgbout_set_src_fn(src_cpu);
    rgbout_row_fetch(s->pend_serial);
    if (rgbout_picture(&s->pend.o, (uint8_t *)s->mem[MT_L2].base + L2_CODE_SPAN, RGBOUT_IO_BYTES,
                       (uint8_t *)s->mem[MT_L2].base, L2_CODE_SPAN, s->rgb_m)) {
        /* written into the displayable (or dropped there): vdd's frame keeps its old content */
        rows = 0;
    } else
#endif
    {
        avcd_c64avc_src_cpu(&s->dec);  /* the pool output reads the picture through the cache */
        if (scale)
            hscale_picture(s->pend.o.src_y, s->pend.o.src_uv, s->pend.o.src_y_strd, s->pend.o.src_uv_strd, y, cb, cr,
                           pitch, cpitch, rows & ~1u, &s->hs_y, &s->hs_c);
        else
            avcd_copy_out(&s->pend.o, y, cb, cr, pitch, cpitch, pitch, rows);
    }
    if (rows) {
        cache_wb_all(y, pitch * rows);
        cache_wb_all(cb, cpitch * (rows / 2u));
        cache_wb_all(cr, cpitch * (rows / 2u));
    }
    t0 = ht_since(t0);
    s->c_sum += t0 > PY.yield_ticks - y0 ? t0 - (PY.yield_ticks - y0) : 0u;   /* without the time handed on */
    oa[OA_EXTERR] = 0;
    oa[OA_FTYPE] = (uint32_t)s->pend.ftype;
    oa[OA_OUTID] = s->pend.o.ts;       /* the inputID of the decode call that completed the picture */
    oa[OA_FLAGS] = OA_FLAG_PICTURE;
    s->pend.valid = 0;
    shim_stats.n_frames_out++;
    if (shim_stats.n_frames_out % SHIM_LOG_EVERY == 0 || shim_stats.n_frames_out == 1) {
        /* keep each line under ~95 characters: the debug channel truncates longer lines */
        LOG((L, "avc: out %d dec %d nal %d err %d drop %d | dec %d max %d copy %d us l2 %d", shim_stats.n_frames_out,
             shim_stats.n_pics_decoded, shim_stats.n_nals, shim_stats.n_decode_errors, shim_stats.n_dropped,
             s->t_n ? ht_us(s->t_sum / s->t_n) : 0, ht_us(s->t_max), ht_us(s->c_sum / (s->t_n ? s->t_n : 1)),
             shim_stats.n_l2_copy));
        if (s->t_idr_n)
            LOG((L, "avc: IDR %d avg %d us", s->t_idr_n, ht_us(s->t_idr_sum / s->t_idr_n)));
        /* vdd's Scratch pool hand-overs inside our calls: window (yields, L2 code copies after a row-hook yield,
         * longest hold) and session totals */
        LOG((L, "avc: pool yield %d copy %d hold max %d us | all %d max %d us rows %d", PY.w_yield, PY.w_copy,
             ht_us(PY.w_hold_max), shim_stats.n_pool_yield, ht_us(shim_stats.pool_hold_max), PY.n_rows));
        PY.w_yield = PY.w_copy = PY.w_hold_max = 0;
        dk_log();                   /* n, average in 0.1 ms, longest in ms: < 3, 3-8, 8-30, >= 30 KB */
        s->t_sum = s->t_n = s->t_max = s->c_sum = 0;
        s->t_idr_sum = s->t_idr_n = 0;
    }
    return IALG_EOK;
}

/* ------------------------------------------------------------------------------------------------ */
/* IALG                                                                                             */

static void shim_algActivate(IALG_Handle h)
{
    shim_ensure_init();
    if (ours(h))
        return;                 /* all our memory is persistent: nothing to restore */
    shim_orig_fxns->algActivate(h);
}

static void shim_algDeactivate(IALG_Handle h)
{
    shim_ensure_init();
    if (ours(h))
        return;
    shim_orig_fxns->algDeactivate(h);
}

static int32_t shim_algNumAlloc(void)
{
    int32_t n;
    shim_ensure_init();
    /* No params here: ask the CAL (200 in the stock DSP image) and never return fewer than we fill. */
    n = shim_orig_fxns->algNumAlloc();
    return n > SHIM_NUM_MEMTABS ? n : SHIM_NUM_MEMTABS;
}

static void fill_memtabs(IALG_MemRec *m)
{
    m[0].size = sizeof(shim_inst_t); m[0].alignment = 8;
    m[1].size = SHIM_ARENA_BYTES;    m[1].alignment = 128;
    m[2].size = SHIM_IN_BYTES;       m[2].alignment = 8;
#if SHIM_INT_BYTES
    m[MT_INT].size = SHIM_INT_BYTES; m[MT_INT].alignment = 128;
#endif
    m[MT_L2].size = L2_CODE_SPAN; m[MT_L2].alignment = 128;
#if SHIM_RGBOUT
    m[MT_L2].size += RGBOUT_IO_BYTES;       /* the mailbox reads, after the code (which they leave intact) */
#endif
}

static int32_t shim_algAlloc(const void *params, IALG_Fxns **parent, IALG_MemRec *memTab)
{
    const uint32_t *p = (const uint32_t *)params;
    int i;
    shim_ensure_init();
    if (!params_are_h264(params)) {
        g_last_alloc_h264 = 0;
        shim_stats.n_alloc_fwd++;
        return shim_orig_fxns->algAlloc(params, parent, memTab);
    }
    g_last_alloc_h264 = 1;
    shim_stats.n_alloc_h264++;
    fill_memtabs(memTab);
    for (i = 0; i < SHIM_NUM_MEMTABS; i++) {
        /* 0-2 SDRAM, persistent; memTab 3 (if any) internal persistent: vdd's L2 "State" pool; memTab 4
         * (if any) internal scratch: vdd's L2 "Scratch" pool, the L2 code */
        memTab[i].space = i >= 3 ? IALG_DARAM0 : IALG_EXTERNAL;
        memTab[i].attrs = IALG_PERSIST;
        if (i == MT_L2)
            memTab[i].attrs = IALG_SCRATCH;
        memTab[i].base = 0;
    }
    /* short: the debug channel cuts long lines */
    LOG((L, "avc: alloc params %d max %dx%d fps %d chroma %d: %d memTabs %d B + L2 %d + %d B", p[0], p[2], p[1],
         p[3], p[6], SHIM_NUM_MEMTABS, memTab[0].size + memTab[1].size + memTab[2].size,
         SHIM_NUM_MEMTABS > 3 ? memTab[3].size : 0, SHIM_NUM_MEMTABS > 4 ? memTab[4].size : 0));
    return SHIM_NUM_MEMTABS;
}

static int32_t shim_algInit(IALG_Handle h, const IALG_MemRec *memTab, IALG_Handle parent, const void *params)
{
    shim_inst_t *s;
    IALG_MemRec want[SHIM_NUM_MEMTABS];
    uint32_t e;
    int i;

    shim_ensure_init();
    /* CreateDecoder passes the create params here too (B6 = sp+0x14 at 0x81f187b4) */
    if (!params_are_h264(params)) {
        int32_t r;
        r = shim_orig_fxns->algInit(h, memTab, parent, params);
        return r;
    }

    fill_memtabs(want);
    for (i = 0; i < SHIM_NUM_MEMTABS; i++) {
        if (memTab[i].base == 0 || memTab[i].size < want[i].size ||
            ((uint32_t)(uintptr_t)memTab[i].base & (uint32_t)(want[i].alignment - 1)) != 0) {
            shim_stats.n_init_fail++;
            LOG((L, "avc: init: memTab %d base 0x%x size %d refused", i, (uint32_t)(uintptr_t)memTab[i].base,
                 memTab[i].size));
            return IALG_EFAIL;
        }
    }
#ifdef _TMS320C6X
    if ((uint32_t)(uintptr_t)memTab[MT_L2].base != L2_RUN_ADDR ||
        (uint32_t)(uintptr_t)c64hot_run != C64HOT_RUN_ADDR ||
        (uint32_t)(uintptr_t)memTab[MT_INT].base != C64STATE_RUN_ADDR ||
        memTab[MT_INT].size < C64STATE_DATA_BYTES + C64HOT2_MAX_BYTES + C64L2C_MAX_BYTES ||
        (uint32_t)(uintptr_t)c64hot2_run != C64HOT2_RUN_ADDR ||
        L2_HOT2_BYTES > C64HOT2_MAX_BYTES ||
        (uint32_t)(uintptr_t)c64l2c_run != C64L2C_RUN_ADDR ||
        L2_CONST_BYTES > C64L2C_MAX_BYTES) {
        shim_stats.n_init_fail++;
        LOG((L, "avc: init: L2 layout scr 0x%x int 0x%x(%d) hot2 0x%x(%d) l2c 0x%x(%d) refused",
             (uint32_t)(uintptr_t)memTab[MT_L2].base, (uint32_t)(uintptr_t)memTab[MT_INT].base,
             memTab[MT_INT].size, (uint32_t)(uintptr_t)c64hot2_run, L2_HOT2_BYTES,
             (uint32_t)(uintptr_t)c64l2c_run, L2_CONST_BYTES));
        return IALG_EFAIL;
    }
#endif
    s = (shim_inst_t *)memTab[0].base;
    if ((IALG_Handle)s != h) {
        shim_stats.n_init_fail++;
        LOG((L, "avc: init: handle 0x%x is not memTab[0]", (uint32_t)(uintptr_t)h));
        return IALG_EFAIL;
    }
    memset(s, 0, sizeof(*s));
    s->fxns = (IALG_Fxns *)SHIM_CAL_TABLE_ADDR;
    s->magic = SHIM_MAGIC;
    for (i = 0; i < SHIM_NUM_MEMTABS; i++)
        s->mem[i] = memTab[i];
    s->in_buf = (uint8_t *)memTab[2].base;
#ifndef _TMS320C6X
    for (i = 0; i < (int)L2_BYTES; i++)         /* the PC's stand-in code image */
        host_l2_image[i] = (uint8_t)(i * 2654435761u >> 13);
    shim_host_l2_image = L2_LOAD;
    shim_host_l2_bytes = L2_BYTES;
#endif
    /* the first decode call copies the code: the Scratch pool is ours only during process (XDAIS), and
     * avcd_create runs no L2 code */
    l2_image_sums(s);

    avc_pool_init(&s->pool, memTab[1].base, memTab[1].size);
#if SHIM_INT_BYTES
    /* Bottom 0x3e00 (15,872 B) holds c64avc_dec_t; top 0x2e00 (11,776 B at 0x13c00) holds persistent L2HOT2 */
    avc_pool_init(&s->pool_in, memTab[MT_INT].base, C64STATE_DATA_BYTES);
#ifdef _TMS320C6X
    if (L2_HOT2_BYTES > 0u) {
        uint8_t *run2 = L2_HOT2_RUN_PTR(s);
        s->l2_hot2_sum = l2_sum(L2_HOT2_LOAD, L2_HOT2_BYTES);
        memcpy(run2, L2_HOT2_LOAD, L2_HOT2_BYTES);
        CACHE_WBINV_L1D(run2, L2_HOT2_BYTES);
        CACHE_INV_L1P(run2, L2_HOT2_BYTES);
        if (l2_sum(run2, L2_HOT2_BYTES) != s->l2_hot2_sum) {
            shim_stats.n_init_fail++;
            LOG((L, "avc: init: L2HOT2 verify failed at 0x%x (%d B)", (uint32_t)(uintptr_t)run2, L2_HOT2_BYTES));
            s->magic = 0;
            return IALG_EFAIL;
        }
        LOG((L, "avc: L2HOT2 loaded at 0x%x (%d B)", (uint32_t)(uintptr_t)run2, L2_HOT2_BYTES));
    }
    if (L2_CONST_BYTES > 0u) {
        uint8_t *runc = L2_CONST_RUN_PTR(s);
        s->l2_const_sum = l2_sum(L2_CONST_LOAD, L2_CONST_BYTES);
        memcpy(runc, L2_CONST_LOAD, L2_CONST_BYTES);
        CACHE_WBINV_L1D(runc, L2_CONST_BYTES);
        if (l2_sum(runc, L2_CONST_BYTES) != s->l2_const_sum) {
            shim_stats.n_init_fail++;
            LOG((L, "avc: init: L2CONST verify failed at 0x%x (%d B)", (uint32_t)(uintptr_t)runc, L2_CONST_BYTES));
            s->magic = 0;
            return IALG_EFAIL;
        }
        LOG((L, "avc: L2CONST loaded at 0x%x (%d B)", (uint32_t)(uintptr_t)runc, L2_CONST_BYTES));
    }
#endif
    s->pool.in = &s->pool_in;
#endif
    e = avcd_create(&s->dec, avc_pool_alloc, avc_pool_free, &s->pool, 0);
    if (e != 0) {
        shim_stats.n_init_fail++;
        LOG((L, "avc: init: libavc create failed 0x%x", e));
        s->magic = 0;
        return IALG_EFAIL;
    }
    avc_pool_mark(&s->pool);
    s->dec_created = 1;
    if (reg_add(s) != 0) {
        avcd_delete(&s->dec);
        s->magic = 0;
        shim_stats.n_init_fail++;
        LOG((L, "avc: init: too many instances"));
        return IALG_EFAIL;
    }
    shim_stats.n_init_h264++;
#if SHIM_RGBOUT
    rgbout_set_pool_fn(shim_pool);
#endif
    LOG((L, "avc: init h 0x%x arena 0x%x %d B (create used %d) in 0x%x", (uint32_t)(uintptr_t)h,
         (uint32_t)(uintptr_t)memTab[1].base, memTab[1].size, s->pool.used, (uint32_t)(uintptr_t)memTab[2].base));
    return IALG_EOK;
}

static int32_t shim_algFree(IALG_Handle h, IALG_MemRec *memTab)
{
    shim_inst_t *s;
    int i;

    shim_ensure_init();
    s = ours(h);
    if (!s) {
        int32_t r;
        r = shim_orig_fxns->algFree(h, memTab);
        return r;
    }
    shim_stats.n_free++;
    LOG((L, "avc: free: out %d dec %d nal %d err %d drop %d, arena peak %d", shim_stats.n_frames_out,
         shim_stats.n_pics_decoded, shim_stats.n_nals, shim_stats.n_decode_errors, shim_stats.n_dropped,
         s->pool.peak));
#if SHIM_RGBOUT
    rgbout_stop();              /* a transfer from the staging frame still running: stopped, state 0 */
#endif
    if (s->dec_created)
        avcd_delete(&s->dec);
    s->dec_created = 0;
    for (i = 0; i < SHIM_NUM_MEMTABS; i++)
        memTab[i] = s->mem[i];
    reg_del(s);
    s->magic = 0;
    return SHIM_NUM_MEMTABS;
}

static int32_t shim_algControl(IALG_Handle h, int32_t cmd, void *status)
{
    shim_ensure_init();
    if (ours(h))
        return IALG_EOK;        /* the CAL's own algControl returns 0 too */
    return shim_orig_fxns->algControl(h, cmd, status);
}

static void shim_algMoved(IALG_Handle h, const IALG_MemRec *memTab, IALG_Handle parent, const void *params)
{
    shim_ensure_init();
    if (ours(h))
        return;                 /* not called by vdd */
    shim_orig_fxns->algMoved(h, memTab, parent, params);
}

/* ------------------------------------------------------------------------------------------------ */
/* IVIDDEC                                                                                          */

static int32_t shim_process(IALG_Handle h, XDM_BufDesc *inBufs, XDM_BufDesc *outBufs, void *inArgs,
                            void *outArgs)
{
    shim_inst_t *s;
    uint32_t *oa = (uint32_t *)outArgs;

    shim_ensure_init();
    s = ours(h);
    if (!s) {
        return shim_orig_fxns->process(h, inBufs, outBufs, inArgs, outArgs);
    }
    shim_stats.n_process++;
    if (oa == 0)
        return IALG_EFAIL;
    oa[OA_EXTERR] = 0;
    oa[OA_CONSUMED] = 0;
    oa[OA_FTYPE] = (uint32_t)-1;
    oa[OA_OUTID] = 0;
    oa[OA_FLAGS] = 0;
    if (inBufs || outBufs) {
        int32_t r;
        pool_enter(s);
        r = inBufs ? h264_decode_call(s, inBufs, (uint32_t *)inArgs, oa) : h264_get_picture(s, outBufs, oa);
        pool_leave();
        return r;
    }
    shim_stats.n_bad_input++;
    return IALG_EFAIL;
}

/*
 * vdd's commands (params A6, status always NULL): 0x402 DMA helpers and 0x403
 * cache callback at create, 1 SETPARAMS (frame skip / normal), 3 at vdecStop, 5 before each final
 * get-picture call when draining. All are accepted; 5 is the flush.
 */
static int32_t h264_control(shim_inst_t *s, int32_t cmd, void *dynParams, void *status)
{
    (void)dynParams; (void)status;
    shim_stats.n_control++;
    shim_stats.last_control_cmd = (uint32_t)cmd;
    if (cmd == 5) {
        if (!s->flushing && !s->flush_req) {
            shim_stats.n_flush++;
            LOG((L, "avc: flush (control 5), collected %d slices, held %d", s->accumulate ? s->in_vcl : 0,
                 s->pend.valid));
        }
        /* Done at the next process call (apply_flush): vddGetPicture calls control 5 before its
         * algActivate (0x81f1b490 vs 0x81f1b514), i.e. without vdd's Scratch-pool semaphore, so decoding
         * here would run the L2 code (and copy it) while the audio decoder may own the pool. */
        s->flush_req = 1;
        return IALG_EOK;
    }
    if (cmd != 1 && cmd != 3 && cmd != 0x402 && cmd != 0x403 && s->n_ctl_logged < 8) {
        s->n_ctl_logged++;
        LOG((L, "avc: control %d accepted, ignored", cmd));
    }
    return IALG_EOK;
}

static int32_t shim_control(IALG_Handle h, int32_t cmd, void *dynParams, void *status)
{
    shim_inst_t *s;
    shim_ensure_init();
    s = ours(h);
    if (!s) {
        return shim_orig_fxns->control(h, cmd, dynParams, status);
    }
    return h264_control(s, cmd, dynParams, status);
}

/*
 * The two Ittiam extras. +0x2c: initIDMA calls it as (h, &info) and then configures info+4 EDMA
 * entries: ours writes 0 there (and at info+0). +0x30: getVersion(NULL, buf, len) in CreateDecoder,
 * printed as "Decoder Library Version"; no handle, so decided by the last algAlloc. Forwarded with 6
 * word arguments (A4..B8) otherwise.
 */
static int32_t shim_ext2c(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e, uint32_t f)
{
    shim_ensure_init();
    if (ours((IALG_Handle)(uintptr_t)a)) {
        uint32_t *info = (uint32_t *)(uintptr_t)b;
        if (info) {
            info[0] = 0;
            info[1] = 0;
        }
        return 0;
    }
    return shim_orig_fxns->ext2c(a, b, c, d, e, f);
}

static int32_t shim_ext30(uint32_t a, uint32_t b, uint32_t c, uint32_t d, uint32_t e, uint32_t f)
{
    shim_ensure_init();
    if (ours((IALG_Handle)(uintptr_t)a) || (a == 0 && g_last_alloc_h264)) {
        char *buf = (char *)(uintptr_t)b;
        uint32_t n = sizeof(SHIM_VERSION_STR);
        if (buf && c > 0) {
            if (n > c) n = c;
            memcpy(buf, SHIM_VERSION_STR, n);
            buf[n - 1] = 0;
        }
        return 0;
    }
    return shim_orig_fxns->ext30(a, b, c, d, e, f);
}

/* ------------------------------------------------------------------------------------------------ */
/* IDMA2: one channel, unused (vdd's initIDMA hangs on 0 channels)                                  */

static void shim_dmaChangeChannels(IALG_Handle h, IDMA2_ChannelRec *recs)
{
    shim_inst_t *s;
    shim_ensure_init();
    s = ours(h);
    if (s) {
        s->dma_recs = recs;
        return;
    }
    shim_orig_idma2->dmaChangeChannels(h, recs);
}

static uint32_t shim_dmaGetChannelCnt(void)
{
    shim_ensure_init();
    if (g_last_alloc_h264)
        return 1;
    return shim_orig_idma2->dmaGetChannelCnt();
}

static uint32_t shim_dmaGetChannels(IALG_Handle h, IDMA2_ChannelRec *recs)
{
    shim_ensure_init();
    if (ours(h)) {
        if (recs) {
            recs[0].handle = 0;
            recs[0].queueId = 0;
        }
        return 1;
    }
    return shim_orig_idma2->dmaGetChannels(h, recs);
}

static int32_t shim_dmaInit(IALG_Handle h, IDMA2_ChannelRec *recs)
{
    shim_inst_t *s;
    shim_ensure_init();
    s = ours(h);
    if (s) {
        s->dma_recs = recs;
        return IALG_EOK;
    }
    return shim_orig_idma2->dmaInit(h, recs);
}

/* ------------------------------------------------------------------------------------------------ */
/* Tables (the image patch copies these function words)                                             */

const IALG_Fxns shim_fxns = {
    0,                          /* +0x00 implementationId: not copied (vdd writes the stream type there) */
    shim_algActivate,           /* +0x04 */
    shim_algAlloc,              /* +0x08 */
    shim_algControl,            /* +0x0c */
    shim_algDeactivate,         /* +0x10 */
    shim_algFree,               /* +0x14 */
    shim_algInit,               /* +0x18 */
    shim_algMoved,              /* +0x1c */
    shim_algNumAlloc,           /* +0x20 */
    shim_process,               /* +0x24 */
    shim_control,               /* +0x28 */
    shim_ext2c,                 /* +0x2c */
    shim_ext30                  /* +0x30 */
};

const IDMA2_Fxns shim_idma2_fxns = {
    0,
    shim_dmaChangeChannels,
    shim_dmaGetChannelCnt,
    shim_dmaGetChannels,
    shim_dmaInit
};
