/* Takes the CarPlay screen stream to the CIC's DSP (video_dsp.c). */
#ifndef CIC_VIDEO_H
#define CIC_VIDEO_H

#include <stddef.h>
#include <stdint.h>

struct display;

enum video_codec { VIDEO_H264, VIDEO_HEVC };

struct video;

/* display and dump_path are not used here: NULL. */
struct video *video_open(struct display *display, const char *dump_path);
/* (Re)starts the decoder. config is the codec configuration record (avcC /
 * hvcC contents) carrying the parameter sets, or NULL/0 if they come in-band. */
int video_configure(struct video *v, enum video_codec codec, const uint8_t *config, size_t len);
/* Decodes one Annex B access unit and shows the resulting picture, if any. */
void video_frame(struct video *v, const uint8_t *data, size_t len);
/* Decodes one 4-byte big-endian length-prefixed access unit without an Annex B
 * round-trip (falls back to Annex B parsing if the buffer does not tile). */
void video_frame_length4(struct video *v, const uint8_t *data, size_t len);
void video_close(struct video *v);

#endif
