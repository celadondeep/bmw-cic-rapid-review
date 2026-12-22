
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int count, errors;
#define CHECK(test) do { ++count; if (!(test)) { printf("FAIL %s\n",#test); ++errors; } } while(0)

#include "dsp_h264.h"
typedef struct { uint32_t wpos,rpos,size,frames_in,frames_drop,pad[4]; } dsp_vring_hdr;


#define pthread_mutex_lock(x) ((void)0)
#define pthread_mutex_unlock(x) ((void)0)
#define CPR_SEI_LEN 45
static int timing_on;
#define CP_LOG_ON(x) timing_on
#define LOGI(...) ((void)0)
#define LOGW(...) ((void)0)
#define LOGE(...) ((void)0)
#define LOGD(...) ((void)0)
#define dsp_now_us() 1000
#define store_params(...) 0
#define cpr_sei_record(...) 0
#define clock_offer(...) ((void)0)
#define cpr_frame_sent(...) ((void)0)
#define cpr_reader_dropped(...) ((void)0)
static int ring_full, oom, filtering_error;
static const uint8_t *submitted;
static size_t submitted_len;
static const uint8_t *last_tail;
static size_t last_tail_len;
#define dsp_vring_put_spans(r,pre,npre,src,n,tail,nt,...) \
    (submitted=(src), submitted_len=(n), last_tail=(tail), last_tail_len=(nt), ring_full)
#define realloc(p,n) (oom ? NULL : realloc((p),(n)))
#define dsp_au_filter_length4(...) (filtering_error ? -1 : dsp_au_filter_length4(__VA_ARGS__))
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

int main(void) {
    dsp_vring_hdr ring = {0};
    struct video obj = {0}, *p = &obj;
    const uint8_t bad[] = {2,3,4};
    const uint8_t pframe[] = {0,0,0,2,0x41,0x88};
    const uint8_t idr[] = {0,0,0,2,0x65,0x88};
    /* Two gaps force the fallback even when two spans are supported. */
    const uint8_t filtered[] = {0,0,0,2,6,0x21,0,0,0,2,0x67,0x33,0,0,0,2,6,0x21,
                                0,0,0,1,24,0,0,0,2,0x65,0x88};
    const uint8_t sei[] = {0,0,0,2,6,0x21};
    p->configured=p->reader_alive=1; p->ring=&ring;
    #define FRAME(a) video_frame_submit(p,a,sizeof(a),1)
    FRAME(pframe);
    CHECK(p->written==1 && !p->need_idr && !p->self_idr);
    FRAME(bad);
    CHECK(p->malformed==1 && p->need_idr && p->written==1);
    CHECK(p->self_idr==1);
    CHECK(p->dropped==1 && p->t.dropped==1 && !ring.frames_drop);
    FRAME(pframe);
    CHECK(p->written==1 && p->self_idr && p->need_idr && ring.frames_drop==1);
    FRAME(idr);
    CHECK(p->written==2 && !p->self_idr && !p->need_idr);
    FRAME(sei);
    CHECK(!p->self_idr && p->written==2);
    p->reader_alive=0; FRAME(bad);
    CHECK(!p->self_idr && p->need_idr);
    p->reader_alive=1; FRAME(idr);
    free(p->buf); p->buf=NULL; p->cap=0;
    oom=1; FRAME(filtered);
    CHECK(p->need_idr && p->self_idr && p->written==3);
    FRAME(idr); video_frame_submit(p,idr,sizeof idr,0);
    CHECK(p->need_idr && p->self_idr && p->written==4);
    oom=0; FRAME(idr); filtering_error=1;
    unsigned long before=p->dropped; FRAME(filtered);
    CHECK(p->need_idr && p->self_idr && p->dropped==before+1 && p->malformed==3);
    filtering_error=0; FRAME(idr); ring_full=1; FRAME(pframe);
    CHECK(p->written==6 && p->self_idr && p->need_idr && ring.frames_drop==2);
    ring_full=0; FRAME(idr);
    CHECK(!p->need_idr && !p->self_idr && p->written==7);
    /* Edge trimming must bypass allocation. Keep the ring's normal failure path. */
    free(p->buf); p->buf=NULL; p->cap=0; oom=1;
    const uint8_t edges[] = {0,0,0,2,0x67,0x33,0,0,0,2,0x65,0x88,0,0,0,1,24};
    timing_on=1;
    FRAME(edges);
    CHECK(p->written==8 && !p->buf && submitted==edges+6 && submitted_len==sizeof idr);
    CHECK(p->nsps==2 && !memcmp(p->sps,edges+4,2));
    ring_full=1; FRAME(edges);
    CHECK(p->written==8 && p->need_idr && p->self_idr && ring.frames_drop==3);
    const uint8_t split[] = {0,0,0,2,6,0x21,0,0,0,2,0x67,0x33,0,0,0,2,0x65,0x88};
    ring_full=0; FRAME(split);
    CHECK(p->written==9 && !p->buf && !p->need_idr);
    CHECK(submitted==split && submitted_len==sizeof sei && last_tail==split+12 && last_tail_len==sizeof idr);
    oom=0; FRAME(filtered);
    CHECK(p->written==10 && submitted==p->buf && !last_tail && !last_tail_len);
    CHECK(submitted_len==2*sizeof sei+sizeof idr && !memcmp(submitted,sei,sizeof sei) &&
          !memcmp(submitted+sizeof sei,sei,sizeof sei) && !memcmp(submitted+2*sizeof sei,idr,sizeof idr));
    CHECK(p->t.trimmed==1 && p->t.split==1 && p->t.copied==1);
    FRAME(idr);
    CHECK(p->written==11 && p->t.trimmed==1 && p->t.split==1 && p->t.copied==1);
    timing_tick(p, p->t.start_us + TIMING_WINDOW_US);
    CHECK(!p->t.trimmed && !p->t.split && !p->t.copied);
    free(p->buf);
    printf("Video: %d/%d passed\n",count-errors,count); return errors!=0;
}
