/*
 * CarPlay's Now Playing, as the phone last sent it over iAP2 (0x5001
 * NowPlayingUpdate), for the HMI side of libcicplay.
 *
 * Writer: the iAP2 control threads (cpl_meta_on_iap2_message). Readers: any
 * thread, typically HmiMain's HMI thread. A reader never blocks: it copies a
 * snapshot under a lock it only tries to take, and the writer holds that lock
 * for one memcpy.
 *
 * Reading:
 *
 *     static struct cpl_now_playing np;  zeroed once, then reused
 *     if (cpl_meta_get_now_playing(&np) == 1)
 *         ... something changed: redraw from `np` ...
 *
 * Numbers are the phone's own values (enums below are iAP2's). Strings are
 * UTF-8, NUL-terminated, "" when not sent. A string longer than its field is
 * cut to fit, at a character boundary. One the phone sent malformed (not
 * NUL-terminated, or a NUL inside) is refused: the field becomes "" (and the
 * refusal is logged).
 */
#ifndef CPL_META_H
#define CPL_META_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CPL_META_TEXT 128      /* title, artist, album */
#define CPL_META_NAME 64       /* the playing app's name */

/* ---------------- Now Playing (0x5001) ---------------- */

/* PlaybackAttributes 0, PlaybackStatus. */
enum cpl_play_state {
    CPL_PLAY_STOPPED = 0,
    CPL_PLAY_PLAYING = 1,
    CPL_PLAY_PAUSED = 2,
    CPL_PLAY_SEEK_FORWARD = 3,
    CPL_PLAY_SEEK_BACKWARD = 4,
};

struct cpl_now_playing {
    uint32_t seq;             /* changes on every update; 0 only before the first */
    uint8_t valid;            /* 1 once the phone sent Now Playing on the current link, 0 after a disconnect */
    uint8_t state;            /* enum cpl_play_state */
    uint8_t artwork_id;       /* MediaItemAttributes 26: file transfer id of the artwork, 0xFF none */
    uint8_t reserved;
    char title[CPL_META_TEXT];   /* MediaItemAttributes 1 */
    char artist[CPL_META_TEXT];  /* MediaItemAttributes 12 */
    char album[CPL_META_TEXT];   /* MediaItemAttributes 6 */
    char app[CPL_META_NAME];     /* PlaybackAttributes 7: the playing app's display name */
    uint32_t duration_ms;        /* MediaItemAttributes 4; 0 unknown (a stream) */
    /* PlaybackAttributes 1: the phone sends the position when it changes it
     * (seek, pause, new track), not continuously; it was elapsed_ms at
     * elapsed_stamp_ms (cpl_meta_now_ms clock). cpl_meta_position_ms runs it on. */
    uint32_t elapsed_ms;
    uint32_t elapsed_stamp_ms;
};

/* ---------------- Reader API (any thread, never blocks) ---------------- */

/* Copies the current state into *out if out->seq differs from it. `out` must
 * be zeroed before its first use and then passed back unchanged.
 * Returns 1 copied (something changed), 0 out is already current, -1 the
 * writer holds the snapshot right now (out unchanged; try again next tick). */
int cpl_meta_get_now_playing(struct cpl_now_playing *out);

/* Milliseconds on the clock of elapsed_stamp_ms (CLOCK_MONOTONIC, wraps). */
uint32_t cpl_meta_now_ms(void);

/* The track position now: elapsed_ms, plus the time since elapsed_stamp_ms
 * while playing, capped at duration_ms when that is known. */
uint32_t cpl_meta_position_ms(const struct cpl_now_playing *np);

/* The writer side (the iAP2 hook) is in cpl_meta_iap2.h. */

#ifdef __cplusplus
}
#endif

#endif
