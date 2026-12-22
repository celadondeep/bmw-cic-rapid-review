/* Between the CIC's media backends (video_dsp.c, audio_dsp.c) and the
 * session (cicplay.c). */
#ifndef CIC_DSP_HOOKS_H
#define CIC_DSP_HOOKS_H

#include <stdint.h>

/* Why a key frame is asked for. The values are those of the ring's want_idr (dsp_ring.h).
 *   KEY_FRAME_NEED: the decoder has no references (the DSP session started, frames were dropped, no picture came,
 *     the route opened): nothing decodes until an IDR.
 *   KEY_FRAME_CATCH_UP: the decoder has its references but is behind; an IDR lets it drop what waits before it.
 *     Only worth it when the sender makes a fresh IDR: giving old frames again (screen mirroring) only adds to the
 *     backlog. */
enum key_frame_reason { KEY_FRAME_NEED = 1, KEY_FRAME_CATCH_UP = 2 };

/* video_dsp.c calls request(user, reason) when the DSP writer (cicaalive) asks for a key frame (it attached, lost
 * sync, or is behind). cicplay.c sets it to its worker's key frame request (forceKeyFrame to the phone, or the kept
 * mirroring frames again). request runs on a backend thread and must return at once. NULL clears it. */
void video_dsp_set_key_frame_request(void (*request)(void *user, enum key_frame_reason reason), void *user);
/* Any thread: the same request, from libcicplay itself (rgb_route.c: the first picture, a stall, a backlog). 1 if a
 * hook was set. */
int video_dsp_request_key_frame(enum key_frame_reason reason);

/* rgb_route.c, from cicplay.c's worker. waiting 1: CarPlay's screen stream is being asked back after screen mirroring
 * (airplay_screen_back), so the picture route neither gives up for "no picture" (rgb.dsp.no_picture) nor asks for key
 * frames (the phone has no screen stream to send one on). waiting 0 with back 1: the stream came back: a
 * configuration still without a picture waits its whole first-picture time again from the next poll. waiting 0 with
 * back 0: the asking ended without it: the give-up counts from the configuration, as before. */
void cicplay_rgb_screen_wait(int waiting, int back);

/* audio_dsp.c: if s owns the output, what is queued for it is dropped (buffered audio was paused, flushed or moved):
 * the DRA300's FIFO restarts and primes again. The stream keeps the output. NULL is ignored. */
struct audio_stream;
void audio_dsp_flush(struct audio_stream *s);
/* count packets of s were lost on the way (ap_reorder.h): AAC-LC is concealed for that long, so the FIFO's level holds;
 * LPCM is left alone. NULL is ignored. */
void audio_dsp_lost(struct audio_stream *s, unsigned count);

#endif
