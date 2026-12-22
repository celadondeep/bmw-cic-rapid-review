/* Host <-> DSP channel of the native 1280x480 RGB route (libcicplay, inside HmiMain).
 *
 * Shared contract with the DSP shim (com/c64avc/shim/):
 *
 *  - Mailbox: one 4 KiB page, uncached, physically contiguous, allocated once per process
 *    and never freed (a DSP session may still write into it). Little-endian u32 words.
 *    Host block at +0x000 (written here, master-read by the DSP before each picture),
 *    DSP block at +0x040 (master-written by the DSP, polled by the flip thread).
 *  - Bootstrap: an SEI user_data_unregistered NAL (cpr_sei_build) that video_dsp.c puts in
 *    the /cpl_live frame record of every IDR: session id + the mailbox's bus address.
 *  - PCI: Carmine's BAR2 (10cf:202b) CPU and PCI bases, read once with pci_attach_device,
 *    to turn the displayable's VRAM paddr into the bus address the DSP writes to.
 *
 * Every function is thread-safe (one lock); the mailbox words themselves are accessed
 * through cpr_mailbox() as volatile u32. */
#ifndef CIC_RGB_MAILBOX_H
#define CIC_RGB_MAILBOX_H

#include <stddef.h>
#include <stdint.h>

#define CPR_MAILBOX_SIZE 4096u
#define CPR_HOST_MAGIC   0x48525043u     /* bytes "CPRH" */
#define CPR_DSP_MAGIC    0x44525043u     /* bytes "CPRD" */
/* Protocol version 2: three buffers (buf_bus[2] at +0x38), the DSP's version at +0x7c, and the ack window below.
 * A version-1 DSP ignores a version-2 host block and writes nothing (the route fails with rgb.dsp.no_picture). A
 * version-2 DSP answers a mismatched host block with last_err 1 and outputs nothing; this host fails the route
 * (rgb.dsp.version) on that and on a +0x7c that is not 2. No mixed mode. */
#define CPR_VERSION      2u
#define CPR_NBUF         3
/* Ack window rule: ack_seq = A means the flip to a picture >= A is applied (or L1 is not on screen), so every
 * picture before A is off the screen for good. The DSP writes its pictures to buf_bus[0], [1], [2], [0] ... (from
 * [0] at each configuration; done_buf says which) and may start one only while done_seq - ack_seq is 0 or 1: the
 * buffers of the last two done pictures (the front, and one a flip may be pending on) are then never overwritten.
 * So done_seq - ack_seq is 0, 1 or 2 at the host. */
#define CPR_AHEAD_MAX    2u
/* Output format (L1 route; ARGB8888 is not supported): YCbCr 4:2:2, 2 bytes per pixel,
 * 0x10 | order << 8 | swapc << 10 | lim << 12. order sets the bytes of a 2-pixel group in increasing addresses:
 * 0 = Cb Y0 Cr Y1 (UYVY), 1 = Y0 Cb Y1 Cr, 2 = Cr Y1 Cb Y0, 3 = Y1 Cr Y0 Cb; swapc exchanges Cb and Cr first;
 * lim forces BT.601 limited range out regardless of the stream (otherwise stream range, BT.709 re-matrixed to
 * BT.601). An incompatible DSP refuses it with last_err 2 (the route fails, no other format). */
#define CPR_FMT_YCC422   0x10u
#define CPR_FMT_ORDER(o) (((uint32_t)(o) & 3u) << 8)
#define CPR_FMT_SWAPC    0x400u
#define CPR_FMT_LIM      0x1000u
/* DSP block +0x78 (CPR_D_YCC), the YCbCr parameters of the picture of done_seq: */
#define CPR_YCC_VALID    0x80000000u
#define CPR_YCC_FULL     0x1u            /* output samples full range (else limited) */
#define CPR_YCC_MC(w)    (((w) >> 8) & 0xffu)   /* the stream's matrix_coefficients (2 when absent) */
#define CPR_YCC_SFULL    0x10000u        /* the stream's video_full_range_flag */
#define CPR_YCC_REMAT    0x20000u        /* re-matrixed BT.709 -> BT.601 */
#define CPR_YCC_COMPR    0x40000u        /* range compressed full -> limited (lim) */
/* bits 19..30: the picture's width as written into the surface (its cropped width, at most the host block's width,
 * even); 0 from a DSP build that does not report it. L1's window follows it (l1_flip). */
#define CPR_YCC_W_SHIFT  19
#define CPR_YCC_W_MASK   (0xfffu << CPR_YCC_W_SHIFT)
#define CPR_YCC_W(w)     (((w) & CPR_YCC_W_MASK) >> CPR_YCC_W_SHIFT)

/* Word indices (byte offset / 4). Host block, read by the DSP as +0x00..+0x3b. */
enum {
    CPR_H_MAGIC = 0, CPR_H_VERSION, CPR_H_CFG_SEQ, CPR_H_ENABLE, CPR_H_FMT, CPR_H_WIDTH,
    CPR_H_HEIGHT, CPR_H_STRIDE, CPR_H_BUF0, CPR_H_BUF1, CPR_H_ACK_SEQ, CPR_H_SESSION,
    /* +0x30: access units put into /cpl_live since the current session's first SEI
     * (that IDR record is 1); 0 from the session's start until then. One aligned store
     * per frame record (cpr_frame_sent); the DSP reads the block twice until both reads
     * agree, and skips the output while sent - decoded >= 2. */
    CPR_H_SENT,
    /* +0x34: DSP flags, always 0 (the DSP does not read them). */
    CPR_H_FLAGS,
    /* +0x38: buf_bus[2]. At a configuration it is the buffer on the layer (the front,
     * if any): the DSP reaches it third, which needs an ack beyond the configuration's. */
    CPR_H_BUF2,
    /* DSP block at +0x40. The DSP writes +0x48..+0x7f first, then +0x40..+0x47 (magic,
     * done_seq) as a second transfer: read done_seq first; once it changed, the rest is valid.
     * +0x70 decoded / +0x74 skipped: pictures decoded this session, and of those the ones
     * decoded without output (conversion + PCI skipped while behind).
     * +0x4c same: pictures of this session the DSP decoded that the buffer queued last already
     * shows to the byte, so none was sent and done_seq stays. The DSP writes its block for
     * each (+0x4c and +0x70 decoded in the same burst, done_seq unchanged); a change of it
     * with done_seq unchanged counts as a live DSP for the stall watch (rgb_route.c).
     * Cleared by the host at a new session. */
    CPR_D_MAGIC = 16, CPR_D_DONE_SEQ, CPR_D_DONE_BUF, CPR_D_SAME, CPR_D_PICTURES, CPR_D_DROPS,
    CPR_D_STATE, CPR_D_LAST_ERR, CPR_D_CONV_US, CPR_D_PCI_US, CPR_D_SESSION, CPR_D_CFG_SEQ,
    CPR_D_DECODED, CPR_D_SKIPPED,
    /* +0x78: YCbCr parameters and width of done_seq's picture (CPR_YCC_*). Written with the body;
     * cleared by the host at a new session. */
    CPR_D_YCC,
    /* +0x7c: the DSP's contract version, written with the body in every block write.
     * Checked at every done_seq taken; cleared by the host at a new session. */
    CPR_D_VER
};

/* DSP clock block. Host clock control at +0x080, written here and master-read
 * (32 bytes) by the DSP on its first pass and every 16th: magic, version, session (= the SEI's),
 * enable, period_ms (10..100; 0 -> 20), +0x094..+0x09f reserved 0. The DSP publishes the clock
 * block at +0x0a0 only while magic, version and session match and enable is 1. cicaalive reads it
 * via the /cpl_live ring header (video_dsp.c): pad[0] CPC_OFFER_MAGIC, pad[1] the mailbox's
 * physical address, pad[2] the session. */
#define CPC_HOST_MAGIC   0x48435043u     /* bytes "CPCH" */
#define CPC_DSP_MAGIC    0x44435043u     /* bytes "CPCD" */
#define CPC_OFFER_MAGIC  0x4b435043u     /* bytes "CPCK" (ring header pad[0]) */
#define CPC_VERSION      1u
#define CPC_PERIOD_MS    20u
enum {
    CPC_H_MAGIC = 0x80 / 4, CPC_H_VERSION, CPC_H_SESSION, CPC_H_ENABLE, CPC_H_PERIOD_MS,
    CPC_H_RSV0, CPC_H_RSV1, CPC_H_RSV2,
    /* DSP clock block +0xa0: seq odd while the DSP writes (seq 2k+1, body +0xa8..+0xdf, then
     * magic + seq 2k+2). The host clears magic, seq and the session echo at a new session. */
    CPC_D_MAGIC = 0xa0 / 4, CPC_D_SEQ, CPC_D_TICK, CPC_D_BASE_PTS, CPC_D_BASE_TICK, CPC_D_REF,
    CPC_D_MODE, CPC_D_SPEED, CPC_D_APTS, CPC_D_AUD_ERR, CPC_D_AES_FILL, CPC_D_DISP_PTS,
    CPC_D_TVO_READY, CPC_D_REBASES, CPC_D_SESSION, CPC_D_LOCK_WAIT_US
};
/* The clock control of the current session: 1 with *phys (the mailbox's physical address) and
 * *session when it is enabled (route on, mailbox, session, not disabled at the stream's end), else 0. */
int cpr_clock_offer(uint32_t *phys, uint32_t *session);
/* Stream end (video_close): clock control enable 0, so the DSP stops publishing. */
void cpr_clock_disable(void);

/* DSP block last_err values. */
enum { CPR_ERR_OK = 0, CPR_ERR_HOST_BLOCK = 1, CPR_ERR_FMT = 2, CPR_ERR_GEOMETRY = 3,
       CPR_ERR_PCI_ABORT = 4, CPR_ERR_PCI_TIMEOUT = 5, CPR_ERR_STOPPED = 9 };
const char *cpr_err_name(uint32_t e);

/* The SEI NAL: 06 05 29 | UUID "bmw-cic-rgb-mbx1" | "CPRB:01:SSSSSSSS:AAAAAAAA" | 80
 * (S = session id, A = mailbox bus address, 8 uppercase hex digits each). 45 bytes, no 0x00
 * byte, so no emulation prevention. */
#define CPR_SEI_UUID "bmw-cic-rgb-mbx1"
#define CPR_SEI_LEN  45u
/* Writes the NAL (without a length prefix) into out; returns CPR_SEI_LEN, or 0 if cap is
 * too small or session is 0. */
size_t cpr_sei_build(uint8_t *out, size_t cap, uint32_t session, uint32_t bus);

/* Worker (cicplay.c), once per Connect that wants the RGB route: allocates the mailbox the
 * first time (never freed) and reads Carmine's BAR2 the first time. 0 when both are usable,
 * else -1 with the reason logged (the Connect is then refused, cicplay.c). */
int cpr_prepare(void);
/* 1 once cpr_prepare() succeeded in this process. */
int cpr_ready(void);
/* The mailbox words, or NULL before cpr_prepare() succeeded. */
volatile uint32_t *cpr_mailbox(void);
uint32_t cpr_mailbox_bus(void);

/* Worker: whether this Connect offered the RGB route (video_dsp.c sends the SEI only then). */
void cpr_set_stream_on(int on);
int cpr_stream_on(void);

/* video_open (a new /cpl_live stream): a new session id (never 0, never the last one),
 * written to the host block's session word. Returns it, or 0 when the route is off. */
uint32_t cpr_session_begin(void);
/* The current session id (0 = none) and a counter that changes with every new session. */
uint32_t cpr_session(unsigned *gen);

/* The SEI for the current session as a 4-byte-length-prefixed NAL (the frame record's
 * form): writes 4 + CPR_SEI_LEN bytes and returns that, or 0 when nothing is to be sent
 * (route off, no session, no mailbox). */
size_t cpr_sei_record(uint8_t *out, size_t cap, uint32_t *session, uint32_t *bus);

/* video_dsp.c (screen thread), after a frame record is in the ring (never for one it
 * dropped): counts it into the host block's sent word. sei_session: the session id of the
 * SEI the record carries (0: none). The count starts at the first record carrying the
 * current session's SEI (sent is 1 then); records before it, and a record whose SEI is of
 * a session that has ended meanwhile, do not count. arrival_us: CLOCK_MONOTONIC when the
 * access unit reached video_frame, kept for the last CPR_ARRIVALS records (latency). */
#define CPR_ARRIVALS 512u
void cpr_frame_sent(uint32_t sei_session, uint64_t arrival_us, const volatile uint32_t *counter);
/* The record's tag, asked before it is put: session (low 16 bits) << 16 | 1 when cpr_frame_sent will
 * count it, else 0. cicaalive drops waiting records to catch up and reports those that counted in the
 * ring header's pad[3] as session << 16 | dropped (mod 2^16). cpr_reader_dropped(&pad[3]) takes them off the sent count: they never reach the decoder, and with sent - decoded >= 2 for
 * good the DSP would skip every output. A word of another session is ignored. */
uint32_t cpr_frame_tag(uint32_t sei_session);
/* Both functions borrow &pad[3] only for the duration of the call. */
void cpr_reader_dropped(const volatile uint32_t *counter);
/* The sent count, less what cicaalive dropped, of the current session (0 before its first SEI record); *session = the
 * current session id (0 = none). */
uint32_t cpr_sent(uint32_t *session);
/* Arrival time of access unit n (1 = the session's first SEI record) of session: 0, or -1
 * when session is not the current one, n is 0 or not sent yet, or n is older than the last
 * CPR_ARRIVALS records. */
int cpr_sent_arrival(uint32_t session, uint32_t n, uint64_t *arrival_us);

/* The host block, written under the module's lock in the order the DSP's torn reads need:
 * enable 0 first, the fields, cfg_seq, then enable 1 last. cpr_host_disable() writes
 * enable 0 only. */
struct cpr_config {
    uint32_t cfg_seq, fmt, width, height, stride, buf_bus[CPR_NBUF], ack_seq;
};
void cpr_host_configure(const struct cpr_config *c);
void cpr_host_disable(void);

/* Carmine BAR2 as read by cpr_prepare (0 if not read). */
struct cpr_bar {
    uint64_t cpu, pci, size;
    int valid;
};
void cpr_bar2(struct cpr_bar *b);
/* Carmine BAR3 (registers) as read by cpr_prepare (valid 0 if not read or unusable). */
void cpr_bar3(struct cpr_bar *b);
/* PCI bus address of [paddr, paddr + len) in BAR2: 0 and the address in *bus, or -1 if any
 * byte of it lies outside BAR2 or the address does not fit 32 bits. */
int cpr_vram_bus(uint64_t paddr, uint64_t len, uint32_t *bus);

#ifndef __QNXNTO__
/* Host tests only: use page (CPR_MAILBOX_SIZE bytes, zeroed) as the mailbox with the given
 * physical address, and this BAR2, instead of mmap / pci_attach. */
void cpr_test_inject(volatile uint32_t *page, uint32_t phys, const struct cpr_bar *bar2);
#endif

#endif
