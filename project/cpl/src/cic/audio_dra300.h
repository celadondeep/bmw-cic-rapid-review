/* CarPlay media to the DRA300's decoder 3 (audio_dra300.c): CarPlay's only sound path.
 *
 * audio_dsp.c keeps the stream rules (which stream owns the output, LPCM conversion to 48 kHz
 * stereo) and hands the owner's frames to a dra_out. A dra_out is a jitter buffer and one writer thread on dra300_pcm (decoder 3,
 * WAVE 48 kHz / 16 bit / 2 ch; its codec guard is the only way to the DSP):
 *   - the phone's packets go into a FIFO (any thread, never blocks);
 *   - the writer cuts the FIFO into 504-frame pseudo packs (32 + 2016 bytes each) and sends pull_packs of
 *     them per 32 KB pull buffer (CPL_DRA300_PACKS), paced by the DSP's buffer returns and
 *     never faster than the CIC's clock + 312 ppm (four buffers of credit), so a DSP that
 *     would take data as fast as it comes cannot run away;
 *   - drift: the FIFO level (smoothed at the phone's packets) is held at the target by resampling the
 *     media to the DSP's clock, at most 2000 ppm; a backlog after a gap or a closed session is cut
 *     back at once;
 *   - underrun: silence is written, the decoder keeps running, and
 *     the media restarts when the FIFO holds the target again;
 *   - prompts are not mixed here: they play on FABNavi under connection 0x58 and the CIC mixes them
 *     over this decoder's music (voice_qnx.c);
 *   - AAC-LC stereo at 44.1 / 48 kHz: dra_out_push_aac takes the phone's access units and decoder 3 decodes them (dra300_aac.h has the queue and the drift). The session is closed and opened again for
 *     the other codec when the media changes between units and frames. It fails as the PCM does: the session is closed
 *     and opened again with the same growing delay;
 *   - idle: nothing for idle_stop_ms -> decoder closed with mmipc_writer's end of stream; opened
 *     again by the next packet; a failed open is retried with a growing delay. */
#ifndef CIC_AUDIO_DRA300_H
#define CIC_AUDIO_DRA300_H

#include <stddef.h>
#include <stdint.h>

#include "dra300_pcm.h"

#define DRA_RATE 48000
#define DRA_PACK_FRAMES 504          /* (0x800 - 32) / 4: one pack fills one push buffer */
#define DRA_PULL_PACKS_MAX 16        /* 16 packs of 2048 bytes fill a 32 KB pull buffer */

struct dra_out_cfg {
    int target_ms;                   /* FIFO level the writer holds (CPL_DRA300_MS) */
    int pull_packs;                  /* packs per DSP pull buffer, 1..DRA_PULL_PACKS_MAX (CPL_DRA300_PACKS); 7 is what
                                      * mmipc_writer sends (73.5 ms a buffer), 16 fills it (168 ms): the DSP then holds
                                      * up to 336 ms, which plays on while the SH4 stands still (a flash reclaim) */
    int over_ms;                     /* above target + over_ms the oldest is dropped to the target */
    int idle_stop_ms;                /* no media this long: decoder closed */
    int reply_ms;                    /* dra300_pcm's command reply wait */
};
void dra_out_cfg_default(struct dra_out_cfg *c);

/* What audio_dsp reports to CPPlugin (cicplay_audio_state; values in cpl_paths.h). */
int dra_out_state(void);

/* The decoder backend: dra300_pcm, or the host test's fake. */
struct dra_backend {
    const char *name;
    void *(*open)(const struct dra_out_cfg *cfg);                 /* NULL: failed (logged) */
    long (*write)(void *h, const int16_t *pcm, size_t frames, int timeout_ms);
    int (*flush)(void *h);
    int (*query)(void *h, int wait_ms, struct dra300_pcm_stats *st);
    void (*close)(void *h, int play_out_ms);
    void *(*open_aac)(const struct dra_out_cfg *cfg, int rate);   /* for access units; NULL: failed (logged) */
    int (*write_unit)(void *h, const uint8_t *au, size_t len, int timeout_ms, int pad,
                      uint32_t *pad_bytes);   /* dra300_pcm_write_unit */
};

struct dra_out;
/* Starts the writer thread; it opens decoder 3 at once. NULL: no memory or no thread (logged). */
struct dra_out *dra_out_start(const struct dra_out_cfg *cfg);
/* Plays out what is queued (at most ~300 ms), ends the decoder session, joins the thread. */
void dra_out_stop(struct dra_out *d);

/* Media of the current owner, 48 kHz. Never block; a full FIFO drops its oldest frames. */
void dra_out_push_be(struct dra_out *d, const uint8_t *be, size_t frames, int channels);
void dra_out_push_lr(struct dra_out *d, const int16_t *l, const int16_t *r, size_t frames);
/* 1: AAC-LC stereo at this rate goes to the DSP's decoder (44100 and 48000 Hz). */
int dra_out_takes_aac(const struct dra_out *d, int rate);
/* One AAC-LC access unit of the current owner (2 channels, no ADTS), when dra_out_takes_aac says so; au NULL: one that
 * was lost. One the DSP may not get goes out as silence. Never blocks. */
void dra_out_push_aac(struct dra_out *d, int rate, const uint8_t *au, size_t len);
/* A new owner, or the owner flushed: what is queued is dropped, the media primes again. */
void dra_out_restart(struct dra_out *d, const char *why);

/* Session start (CPPlugin, before auxsrc and cicaalive): opens decoder 3 and closes it again, nothing
 * played. 0 = it opened and started (WAVE 48 kHz), < 0 = it did not (the reason is logged; the state is
 * FAILED until an open works). */
int dra_out_probe(const struct dra_out_cfg *cfg);

#endif
