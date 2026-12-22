/* CarPlay screen -> the CIC's DM642 DSP (implements video.h).
 *
 * Writes the /cpl_live ring that CarPlay's cicaalive (the Android Auto
 * plugin's DSP writer with our changes, src/dsp/cicaalive) reads, in libcicaa's format
 * (dsp_ring.h), so cicaalive drives the DSP unchanged:
 *   - the phone's avcC -> the one-SPS/one-PPS avcC libcicaa builds, in the
 *     ring header (cfg, cfg_len, cfg_gen++), with the SPS's size in
 *     width/height; the same avcC again leaves the ring as it is;
 *   - each Annex B access unit -> one frame record of 4-byte-length-prefixed
 *     NAL units without SPS/PPS, PTS = CLOCK_MONOTONIC at arrival, idr flag;
 *   - nothing is written while no reader is attached (reader_pid), and after
 *     any drop nothing until the next IDR, as libcicaa;
 *   - want_idr (set by cicaalive when it attaches or resyncs: 1, or is behind:
 *     2) -> the key frame request hook (dsp_hooks.h) with its reason
 *     (KEY_FRAME_NEED, KEY_FRAME_CATCH_UP), from a poller thread every 50 ms, because
 *     the phone may send no frame at all while its screen is still. A drop
 *     with a reader attached asks for a key frame too (at most once a second);
 *     libcicaa does not, it waits for the reader's request. */
#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include "cp_log.h"
#include "cpl_paths.h"
#include "dsp_h264.h"
#include "dsp_hooks.h"
#include "dsp_ring.h"
#include "l1_layer.h"
#include "video.h"
#include "rgb_mailbox.h"

#define TAG "video-dsp"

#ifndef VIDEO_DSP_RING_NAME          /* the host test maps its own */
#define VIDEO_DSP_RING_NAME DSP_VRING_NAME
#endif

/* cicaalive's want_idr is shared memory with no wake-up, so it is polled
 * every 50 ms (~25 ms average latency, for one load per poll). */
#define POLL_MS 50
#define TIMING_WINDOW_US 5000000u    /* one timing line every 5 s */
#define ALIVE_CHECK_US 500000u
#define SELF_IDR_US 1000000u
/* DM642 vddAssembleDecodeUnit_H264 rejects any single NAL unit above 256 KiB
 * (0x40000). cicaalive's on-demand 1 MiB ES ring padding handles pictures up
 * to ~1 MiB cleanly, so track proximity to vdd's 256 KiB single-NAL ceiling. */
#define DSP_VDD_NAL_WARN 0x38000u   /* 229,376 B (87.5% of vdd's 256 KiB ceiling) */
#define DSP_VDD_NAL_MAX  0x40000u   /* 262,144 B (hard vdd single-NAL ceiling) */
/* DM642 limits with dspload's coded-width gate raised to 1280 (0x81f199c4) and
 * the c64avc decoder (arena sized for 2400 MBs = 1280x480). Pictures wider
 * than 800 are squeezed by the shim into vdd's 720-wide frame; up to 800 the
 * left 720 columns are shown. */
#define DSP_MAX_WIDTH 1280u
#define DSP_MAX_MBS 2400u
#define DSP_VISIBLE_WIDTH 720u
#define DSP_SQUEEZE_WIDTH 800u
#define PARAM_MAX 256u
/* Room kept in front of each converted access unit for the RGB route's bootstrap SEI
 * (rgb_mailbox.h): a 4-byte length + the 45-byte NAL, put before the slice of every IDR. */
#define SEI_ROOM (4u + CPR_SEI_LEN)

struct video {
    dsp_vring_hdr *ring;
    pthread_t poller;
    int poller_running;
    volatile int quit;

    pthread_mutex_t lock;          /* configured, self_idr between the two threads */
    int configured;                /* an avcC is in the ring for this session */
    int self_idr;                  /* screen thread asks the poller for a key frame */
    volatile int reader_alive;

    /* Screen stream thread only. */
    int need_idr;
    uint8_t sps[PARAM_MAX], pps[PARAM_MAX];
    size_t nsps, npps;
    uint8_t *buf;
    size_t cap;
    unsigned long frames, written, dropped, malformed, nal_warn, nal_over;
    unsigned long long bytes;
    uint32_t max_frame, max_nal;
    uint32_t logged_drop;
    unsigned long same_cfg;        /* avcC the phone sent again unchanged: ring left as it was */
    unsigned long sei_sent;        /* RGB route bootstrap SEIs put in the ring (one per IDR) */

    /* Timing of video_frame over one window (screen thread): microseconds. */
    struct {
        uint64_t start_us;
        unsigned frames, written, dropped;
        unsigned trimmed, split, copied;
        unsigned long long conv_sum, put_sum;
        unsigned conv_max, put_max;
        uint32_t backlog_max;      /* bytes in the ring not yet read by cicaalive, before a put */
    } t;
    volatile unsigned long idr_asks;   /* poller: cicaalive's want_idr served */
};

/* ---------------- DSP clock block offer ----------------
 * The ring header's pad[0..2]: pad[1] is the mailbox's physical address, pad[2] is the
 * stream session whose clock control is on, then pad[0] CPC_OFFER_MAGIC; pad[0] 0 = no offer.
 * cicaalive maps the page read-only and reads the DSP clock block at +0xa0 (rgb_mailbox.h). Written at
 * video_open and before every IDR record (its SEI carries the session the DSP then publishes for, also
 * after rgb_route.c started a new session), withdrawn at video_close. */
static void clock_offer(dsp_vring_hdr *r)
{
    volatile uint32_t *pad = (volatile uint32_t *)r->pad;
    uint32_t phys = 0, session = 0;
    if (cpr_clock_offer(&phys, &session)) {
        if (pad[0] == CPC_OFFER_MAGIC && pad[1] == phys && pad[2] == session)
            return;
        pad[1] = phys;
        pad[2] = session;
        pad[0] = CPC_OFFER_MAGIC;
        LOGI(TAG, "DSP clock block offered to cicaalive: mailbox phys 0x%08X, session 0x%08X", (unsigned)phys,
             (unsigned)session);
    } else if (pad[0]) {
        pad[0] = 0;
        LOGI(TAG, "DSP clock block offer withdrawn (no RGB route or no session)");
    }
}

/* ---------------- key frame hook (dsp_hooks.h) ---------------- */
static pthread_mutex_t g_hook_lock = PTHREAD_MUTEX_INITIALIZER;
static void (*g_hook)(void *user, enum key_frame_reason reason);
static void *g_hook_user;

void video_dsp_set_key_frame_request(void (*request)(void *user, enum key_frame_reason reason), void *user)
{
    pthread_mutex_lock(&g_hook_lock);
    g_hook = request;
    g_hook_user = request ? user : NULL;
    pthread_mutex_unlock(&g_hook_lock);
}

/* 1 if the hook was there. Called with the lock held, so once
 * video_dsp_set_key_frame_request(NULL, ...) returns no call is running. */
static int request_key_frame(enum key_frame_reason reason)
{
    int done = 0;
    pthread_mutex_lock(&g_hook_lock);
    if (g_hook) {
        g_hook(g_hook_user, reason);
        done = 1;
    }
    pthread_mutex_unlock(&g_hook_lock);
    return done;
}

int video_dsp_request_key_frame(enum key_frame_reason reason) { return request_key_frame(reason); }

/* ---------------- poller thread ---------------- */
static int pid_alive(uint32_t pid)
{
    if (!pid)
        return 0;
    return kill((pid_t)pid, 0) == 0 || errno == EPERM;
}

static void *poller_main(void *arg)
{
    struct video *v = arg;
    uint64_t last_alive = 0, last_self = 0;
    uint32_t last_pid = 0;
    while (!v->quit) {
        struct timespec t = {0, POLL_MS * 1000000L};
        uint64_t now = dsp_now_us();
        int configured, self;
        uint32_t ask;
        /* cicaalive sets reader_pid before want_idr when it attaches: look at
         * the pid at once then, or the IDR asked for below can arrive while
         * reader_alive is still 0 and be dropped (up to ALIVE_CHECK_US). */
        if (now - last_alive >= ALIVE_CHECK_US || (v->ring->want_idr && !v->reader_alive)) {
            uint32_t pid = v->ring->reader_pid;
            int alive = pid_alive(pid);
            last_alive = now;
            if (alive != v->reader_alive || (alive && pid != last_pid))
                LOGI(TAG, alive ? "reader attached (cicaalive pid %u)"
                                : "no reader (reader_pid %u): frames are dropped",
                     (unsigned)pid);
            v->reader_alive = alive;
            last_pid = pid;
        }
        cpr_reader_dropped(&v->ring->pad[3]);   /* cicaalive caught up: sent follows at once */
        pthread_mutex_lock(&v->lock);
        configured = v->configured;
        self = v->self_idr;
        pthread_mutex_unlock(&v->lock);
        /* Served only once a screen stream is configured: before that the
         * phone's first frame is an IDR anyway, and the request stays set.
         * want_idr 2 is cicaalive catching up (dsp_hooks.h); while frames
         * were dropped here too, the references are lost whatever it says. */
        ask = v->ring->want_idr;
        if (configured && ask) {
            enum key_frame_reason why = ask == KEY_FRAME_CATCH_UP && !self ? KEY_FRAME_CATCH_UP : KEY_FRAME_NEED;
            if (request_key_frame(why)) {
                /* a new ask written since the read (e.g. 1 over 2) is served at the next poll */
                if (v->ring->want_idr == ask)
                    v->ring->want_idr = 0;
                v->idr_asks++;
                pthread_mutex_lock(&v->lock);
                v->self_idr = 0;
                pthread_mutex_unlock(&v->lock);
                last_self = now;
                if (why == KEY_FRAME_CATCH_UP)
                    LOGD(TAG, "key frame requested (cicaalive is behind)");
                else
                    LOGI(TAG, "key frame requested (cicaalive asked)");
            }
        } else if (configured && self && now - last_self >= SELF_IDR_US) {
            if (request_key_frame(KEY_FRAME_NEED)) {
                last_self = now;
                LOGD(TAG, "key frame requested (frames dropped, waiting for an IDR)");
            }
            pthread_mutex_lock(&v->lock);
            v->self_idr = 0;
            pthread_mutex_unlock(&v->lock);
        }
        nanosleep(&t, NULL);
    }
    return NULL;
}

/* ---------------- video.h ---------------- */
struct video *video_open(struct display *display, const char *dump_path)
{
    struct video *v = calloc(1, sizeof(*v));
    (void)display;
    /* A new stream: the last one's picture width (l1_set_width) is not this one's. L1's window is the full screen
     * until this stream's SPS gives its width, so a stream whose SPS is never parsed is not shown in a window cut
     * for an earlier, narrower picture. */
    l1_set_width(0);
    if (!v)
        return NULL;
    pthread_mutex_init(&v->lock, NULL);
    (void)dump_path;
    v->ring = dsp_vring_map(VIDEO_DSP_RING_NAME);
    if (!v->ring) {
        LOGE(TAG, "%s could not be mapped (errno %d): the picture is dropped", VIDEO_DSP_RING_NAME,
             errno);
        return v;
    }
    /* As libcicaa's av_native_start: no config until the phone sends one. */
    v->ring->width = CPL_WIDTH;
    v->ring->height = CPL_HEIGHT;
    v->ring->cfg_len = 0;
    v->need_idr = 1;
    v->reader_alive = pid_alive(v->ring->reader_pid);
    /* RGB route (only when this Connect offered it): a new session id for the DSP, sent in
     * the SEI before every IDR of this stream. */
    if (cpr_stream_on() && !cpr_session_begin())
        LOGE(TAG, "rgb.sei.no_session: RGB route on but no session id: no SEI, no picture");
    clock_offer(v->ring);
    if (pthread_create(&v->poller, NULL, poller_main, v) == 0)
        v->poller_running = 1;
    else
        LOGE(TAG, "poller thread not started: key frame requests from cicaalive are not served");
    LOGI(TAG, "ring %s ready (reader pid %u)", VIDEO_DSP_RING_NAME, (unsigned)v->ring->reader_pid);
    return v;
}

static void check_limits(const struct dsp_sps *s, int cabac)
{
    unsigned mbs = s->width_mbs * s->height_mbs;
    LOGI(TAG, "SPS: profile %u (constraints 0x%02x) level %u.%u, %ux%u (%ux%u MB = %u), "
              "chroma %u, %u/%u bit, refs %u, poc type %u, %s, %s",
         s->profile_idc, s->constraint_flags, s->level_idc / 10, s->level_idc % 10, s->width,
         s->height, s->width_mbs, s->height_mbs, mbs, s->chroma_format_idc, s->bit_depth_luma,
         s->bit_depth_chroma, s->max_num_ref_frames, s->poc_type,
         s->frame_mbs_only ? "progressive" : "INTERLACED",
         cabac < 0 ? "entropy ?" : cabac ? "CABAC" : "CAVLC");
    if (s->width_mbs * 16 > DSP_MAX_WIDTH)
        LOGW(TAG, "coded width %u > %u: vdd refuses it even with dspload's patch",
             s->width_mbs * 16, DSP_MAX_WIDTH);
    if (mbs > DSP_MAX_MBS)
        LOGW(TAG, "%u macroblocks > %u: more than the DSP decoder's arena is sized for", mbs,
             DSP_MAX_MBS);
    if (cpr_stream_on() && (s->width != 1280 || s->height != 480))
        LOGW(TAG, "RGB route offered 1280x480 but the phone sends %ux%u: the DSP writes it at 0,0 of "
                  "the 1280x480 displayable; the rest of the buffer is not cleared (L1's window is cut to the "
                  "picture's width and centred, from the flip of the first picture of that width)",
             s->width, s->height);
    if (s->width > DSP_SQUEEZE_WIDTH)
        LOGI(TAG, "width %u > %u: %s", s->width, DSP_SQUEEZE_WIDTH,
             cpr_stream_on() ? "RGB route: the DSP writes ARGB8888 into the displayable (squeezed into "
                               "720 columns only for vdd's own pool, which nothing shows)"
                             : "the DSP squeezes each picture into 720 columns (Wide mode)");
    else if (s->width > DSP_VISIBLE_WIDTH)
        LOGI(TAG, "columns past %u are not shown by the DSP's output", DSP_VISIBLE_WIDTH);
    if (s->profile_idc != 66 && s->profile_idc != 77)
        LOGW(TAG, "profile %u: not known whether the DM642 decodes it (Android Auto's stream "
                  "is the only one tried)", s->profile_idc);
    if (s->chroma_format_idc != 1 || s->bit_depth_luma != 8 || !s->frame_mbs_only)
        LOGW(TAG, "not 8-bit 4:2:0 progressive: the DM642 is not expected to decode it");
}

/* Stores sps/pps (raw NAL units) as the ring's avcC. Screen thread. */
static int store_params(struct video *v, const uint8_t *sps, size_t nsps, const uint8_t *pps,
                        size_t npps)
{
    uint8_t avcc[DSP_VRING_CFGMAX];
    struct dsp_sps s;
    size_t n;
    if (nsps > PARAM_MAX || npps > PARAM_MAX) {
        LOGE(TAG, "SPS %lu / PPS %lu bytes: too long", (unsigned long)nsps, (unsigned long)npps);
        return -1;
    }
    n = dsp_avcc_build(sps, nsps, pps, npps, avcc, sizeof(avcc));
    if (!n) {
        LOGE(TAG, "avcC of SPS %lu + PPS %lu bytes does not fit the ring's %u", (unsigned long)nsps,
             (unsigned long)npps, DSP_VRING_CFGMAX);
        return -1;
    }
    if (sps != v->sps)
        memcpy(v->sps, sps, nsps);
    if (pps != v->pps)
        memcpy(v->pps, pps, npps);
    v->nsps = nsps;
    v->npps = npps;
    /* The phone repeats its codec configuration unchanged before every
     * requested IDR (SPS PPS SPS PPS IDR after forceKeyFrame). Incrementing
     * cfg_gen would make cicaalive re-send the DSP stream header and skip
     * frames until an IDR, so leave the ring as it is when avcC is identical.
     * The first configuration of a ring session always goes in (video_open
     * sets cfg_len 0). */
    if (v->ring->cfg_len == n && memcmp(v->ring->cfg, avcc, n) == 0) {
        if (v->same_cfg++ % 50 == 0)
            LOGD(TAG, "avcC unchanged (%lu so far): ring keeps gen %u", v->same_cfg,
                 (unsigned)v->ring->cfg_gen);
        return 0;
    }
    if (dsp_sps_parse(sps, nsps, &s) == 0) {
        check_limits(&s, dsp_pps_cabac(pps, npps));
        v->ring->width = s.width;
        v->ring->height = s.height;
        l1_set_width(s.width);           /* narrower than 1280 (screen mirroring): L1's window cut and centred */
    } else {
        LOGW(TAG, "SPS not parsed: size left at %ux%u, L1's window the full screen", (unsigned)v->ring->width,
             (unsigned)v->ring->height);
        l1_set_width(0);                 /* width not known: the whole surface, not a window cut for another width */
    }
    dsp_vring_set_config(v->ring, avcc, (uint32_t)n);
    v->need_idr = 1;
    LOGI(TAG, "avcC %lu bytes -> ring (gen %u, %ux%u)", (unsigned long)n,
         (unsigned)v->ring->cfg_gen, (unsigned)v->ring->width, (unsigned)v->ring->height);
    return 0;
}

int video_configure(struct video *v, enum video_codec codec, const uint8_t *config, size_t len)
{
    const uint8_t *sps, *pps;
    size_t nsps, npps;
    unsigned cs = 0, cp = 0;
    if (!v || codec != VIDEO_H264)
        return -1;
    if (!v->ring)
        return 0;                    /* dropping everything; the session may go on */
    if (!config || !len) {
        LOGI(TAG, "no codec configuration: waiting for in-band SPS/PPS");
        return 0;
    }
    if (dsp_avcc_parse(config, len, &sps, &nsps, &pps, &npps, &cs, &cp)) {
        LOGE(TAG, "codec configuration (%lu bytes) is not a usable avcC", (unsigned long)len);
        return -1;
    }
    if (cs != 1 || cp != 1)
        LOGW(TAG, "avcC lists %u SPS and %u PPS: only the first of each goes to the DSP", cs, cp);
    if (store_params(v, sps, nsps, pps, npps))
        return -1;
    pthread_mutex_lock(&v->lock);
    v->configured = 1;
    pthread_mutex_unlock(&v->lock);
    return 0;
}

static void ask_key_frame(struct video *v)
{
    pthread_mutex_lock(&v->lock);
    v->self_idr = 1;
    pthread_mutex_unlock(&v->lock);
}

/* A conversion failure may be the last input before a static screen.
 * Queue recovery now, using the existing rate-limited poller. No ring
 * submission was attempted, so leave the ring's own counters alone. */
static void video_input_dropped(struct video *v)
{
    v->dropped++;
    v->t.dropped++;
    v->need_idr = 1;
    if (v->reader_alive)
        ask_key_frame(v);
}

static unsigned us_since(uint64_t *mark)
{
    uint64_t now = dsp_now_us(), d = now - *mark;
    *mark = now;
    return (unsigned)d;
}

static void timing_log(struct video *v, uint64_t now)
{
    unsigned n = v->t.frames ? v->t.frames : 1;
    LOGI(TAG, "timing ring %.1f s: %u frames, %u to the ring, %u dropped | AU->ring format "
              "%.2f/%.2f ms, ring put %.2f/%.2f ms (avg/max) | ring backlog max "
              "%u KB | cicaalive's IDR requests so far %lu, phone's repeated avcC %lu"
              " | written trimmed %u split %u copied %u",
         (double)(now - v->t.start_us) / 1e6, v->t.frames, v->t.written, v->t.dropped,
         (double)v->t.conv_sum / n / 1000.0, v->t.conv_max / 1000.0,
         (double)v->t.put_sum / n / 1000.0, v->t.put_max / 1000.0,
         (unsigned)(v->t.backlog_max / 1024), v->idr_asks, v->same_cfg,
         v->t.trimmed, v->t.split, v->t.copied);
    memset(&v->t, 0, sizeof(v->t));
    v->t.start_us = now;
}

/* Bytes written to the ring that cicaalive has not read yet. */
static uint32_t ring_backlog(const dsp_vring_hdr *r)
{
    uint32_t w = r->wpos, rd = r->rpos;
    return w >= rd ? w - rd : r->size - rd + w;
}

static void timing_tick(struct video *v, uint64_t start_us)
{
    if (!v->t.start_us)
        v->t.start_us = start_us;
    if (start_us - v->t.start_us >= TIMING_WINDOW_US)
        timing_log(v, start_us);
}

static int ensure_buf(struct video *v, size_t need)
{
    if (need <= v->cap)
        return 0;
    uint8_t *grown = realloc(v->buf, need);
    if (!grown)
        return -1;
    v->buf = grown;
    v->cap = need;
    return 0;
}

static void video_frame_submit(struct video *v, const uint8_t *data, size_t len, int length4)
{
    struct dsp_au au;
    const uint8_t *src = NULL;
    size_t src_len = 0, rec_len, sei_len;
    uint8_t sei[SEI_ROOM];
    uint32_t sei_session = 0, sei_bus = 0;
    uint64_t start = 0, mark = 0, put_us;
    unsigned d;
    /* The timing below only feeds the 5 s timing line: none of it with logging off. */
    const int timing = CP_LOG_ON(CP_LOG_INFO);
    if (!v)
        return;
    v->frames++;
    v->bytes += len;
    if (!v->ring)
        return;
    if (timing) {
        start = mark = dsp_now_us();
        timing_tick(v, start);
    }
    v->t.frames++;
    if (length4 && dsp_au_inspect_length4(data, len, &au) == 0) {
        if (au.view) {
            /* The ring consumes both spans synchronously. src_len is
             * the combined payload length used for statistics and PTS. */
            src = au.view;
            src_len = au.out_len;
        } else if (au.out_len > 0) {
            if (ensure_buf(v, au.out_len) != 0) {
                video_input_dropped(v);
                return;
            }
            if (dsp_au_filter_length4(data, len, v->buf, v->cap, &au) != 0) {
                if (v->malformed++ % 100 == 0)
                    LOGW(TAG, "access unit of %lu bytes failed length4 filter (%lu so far): dropped",
                         (unsigned long)len, v->malformed);
                video_input_dropped(v);
                return;
            }
            src = v->buf;
            src_len = au.out_len;
        }
    } else {
        if (ensure_buf(v, len + len / 3 + 8) != 0) {
            video_input_dropped(v);
            return;
        }
        if (dsp_au_to_length4(data, len, v->buf, v->cap, &au)) {
            if (v->malformed++ % 100 == 0)
                LOGW(TAG, "access unit of %lu bytes is neither Annex B nor length-prefixed "
                          "(%lu so far): dropped", (unsigned long)len, v->malformed);
            video_input_dropped(v);
            return;
        }
        src = v->buf;
        src_len = au.out_len;
    }
    if (timing) {
        d = us_since(&mark);
        v->t.conv_sum += d;
        if (d > v->t.conv_max)
            v->t.conv_max = d;
    }
    /* In-band parameter sets (CarPlay is not expected to send any): a change
     * becomes the ring's new avcC, as in libcicaa. */
    if ((au.sps && (au.sps_len != v->nsps || memcmp(au.sps, v->sps, au.sps_len))) ||
        (au.pps && (au.pps_len != v->npps || memcmp(au.pps, v->pps, au.pps_len)))) {
        const uint8_t *sps = au.sps ? au.sps : v->sps, *pps = au.pps ? au.pps : v->pps;
        size_t nsps = au.sps ? au.sps_len : v->nsps, npps = au.pps ? au.pps_len : v->npps;
        if (nsps && npps) {
            LOGI(TAG, "in-band SPS/PPS changed");
            if (store_params(v, sps, nsps, pps, npps) == 0) {
                pthread_mutex_lock(&v->lock);
                v->configured = 1;
                pthread_mutex_unlock(&v->lock);
            }
        } else if (au.sps && au.sps_len <= PARAM_MAX) {
            memcpy(v->sps, au.sps, au.sps_len);  /* PPS still to come */
            v->nsps = au.sps_len;
        } else if (au.pps && au.pps_len <= PARAM_MAX) {
            memcpy(v->pps, au.pps, au.pps_len);
            v->npps = au.pps_len;
        }
    }
    if (!au.vcl)
        return;                      /* SEI/AUD only: nothing to decode */
    pthread_mutex_lock(&v->lock);
    if (!v->configured) {
        pthread_mutex_unlock(&v->lock);
        v->dropped++;
        v->t.dropped++;
        return;
    }
    pthread_mutex_unlock(&v->lock);
    v->ring->frames_in++;
    if (src_len > v->max_frame)
        v->max_frame = (uint32_t)src_len;
    if (au.max_nal > v->max_nal)
        v->max_nal = au.max_nal;
    if (au.max_nal >= DSP_VDD_NAL_MAX) {
        if (v->nal_over++ % 20 == 0)
            LOGE(TAG, "[video.vdd.nal_limit] single NAL of %u bytes (>= %u, %lu so far): "
                      "exceeds DM642 vdd's 256 KiB single-NAL ceiling",
                 (unsigned)au.max_nal, DSP_VDD_NAL_MAX, v->nal_over);
    } else if (au.max_nal >= DSP_VDD_NAL_WARN) {
        if (v->nal_warn++ % 50 == 0)
            LOGW(TAG, "[video.vdd.nal_near] single NAL of %u bytes (>= %u, %lu so far): "
                      "approaching DM642 vdd's 256 KiB single-NAL ceiling (%u)",
                 (unsigned)au.max_nal, DSP_VDD_NAL_WARN, v->nal_warn, DSP_VDD_NAL_MAX);
    }
    if (v->need_idr && !au.idr) {
        v->ring->frames_drop++;
        v->dropped++;
        v->t.dropped++;
        if (v->reader_alive)
            ask_key_frame(v);
        return;
    }
    if (timing) {
        uint32_t backlog = ring_backlog(v->ring);
        if (backlog > v->t.backlog_max)
            v->t.backlog_max = backlog;
    }
    /* The RGB route's bootstrap: one SEI NAL before the IDR slice (stream start and every IDR
     * after), built on the stack and scatter-written right before src in the ring record so
     * src never needs unaligned SEI headroom ahead of it. */
    sei_len = 0;
    if (au.idr) {
        sei_len = cpr_sei_record(sei, sizeof(sei), &sei_session, &sei_bus);
        clock_offer(v->ring);           /* before the record whose SEI starts the DSP's publishing */
    }
    rec_len = sei_len + src_len;
    put_us = mark = dsp_now_us();       /* the record's PTS */
    if (!v->reader_alive ||
        dsp_vring_put_spans(v->ring, sei_len ? sei : NULL, (uint32_t)sei_len,
                            src, (uint32_t)(src_len - au.tail_len), au.tail, (uint32_t)au.tail_len,
                            au.idr, mark, cpr_frame_tag(sei_len ? sei_session : 0))) {
        v->ring->frames_drop++;
        v->dropped++;
        v->t.dropped++;
        v->need_idr = 1;
        if (v->reader_alive) {
            ask_key_frame(v);
            if (v->ring->frames_drop - v->logged_drop >= 30) {
                v->logged_drop = v->ring->frames_drop;
                LOGW(TAG, "ring drops=%u (reader slow)", (unsigned)v->ring->frames_drop);
            }
        }
        return;
    }
    if (timing) {
        d = us_since(&mark);
        if (au.tail_len)
            v->t.split++;
        else if (!au.view)
            v->t.copied++;
        else if (src_len != len)
            v->t.trimmed++;
        v->t.put_sum += d;
        if (d > v->t.put_max)
            v->t.put_max = d;
    }
    /* RGB route: the host block's sent count (only records in the ring; the drops above do
     * not count), with this access unit's arrival for the flip thread's latency estimate (a
     * log line only: with logging off the put time stands in). */
    cpr_frame_sent(sei_len ? sei_session : 0, timing ? start : put_us, &v->ring->pad[3]);
    if (v->need_idr) {
        /* Clear any stale key-frame request queued while waiting for this IDR
         * so the poller does not trigger an unnecessary second IDR. */
        pthread_mutex_lock(&v->lock);
        v->self_idr = 0;
        pthread_mutex_unlock(&v->lock);
    }
    v->need_idr = 0;
    if (sei_len) {
        v->sei_sent++;
        LOGI(TAG, "SEI #%lu before IDR (frame %lu): session 0x%08X mailbox bus 0x%08X, record %lu bytes",
             v->sei_sent, v->frames, (unsigned)sei_session, (unsigned)sei_bus, (unsigned long)rec_len);
    }
    v->written++;
    v->t.written++;
    if (v->written % 900 == 1)
        LOGD(TAG, "%lu frames in, %lu to the ring, %lu dropped, largest %u bytes (max NAL %u)", v->frames,
             v->written, v->dropped, (unsigned)v->max_frame, (unsigned)v->max_nal);
}

void video_frame(struct video *v, const uint8_t *data, size_t len)
{
    video_frame_submit(v, data, len, 0);
}

void video_frame_length4(struct video *v, const uint8_t *data, size_t len)
{
    video_frame_submit(v, data, len, 1);
}

void video_close(struct video *v)
{
    if (!v)
        return;
    v->quit = 1;
    if (v->poller_running)
        pthread_join(v->poller, NULL);
    if (v->ring) {
        /* As libcicaa's av_native_stop: the reader sends no stale header. */
        v->ring->cfg_len = 0;
        v->ring->cfg_gen++;
        cpr_clock_disable();            /* the DSP stops publishing; the offer goes */
        clock_offer(v->ring);
    }
    LOGI(TAG, "closed: %lu frames (%llu bytes) in, %lu to the ring, %lu dropped, %lu malformed, "
              "largest %u (max NAL %u; >=%u: %lu, >=%u: %lu), RGB bootstrap SEIs %lu, RGB sent (last session) %u",
         v->frames, v->bytes, v->written, v->dropped, v->malformed,
         (unsigned)v->max_frame, (unsigned)v->max_nal, DSP_VDD_NAL_WARN, v->nal_warn,
         DSP_VDD_NAL_MAX, v->nal_over, v->sei_sent, (unsigned)cpr_sent(NULL));
    pthread_mutex_destroy(&v->lock);
    free(v->buf);
    free(v);
}
