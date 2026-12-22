/*
 * AirPlay screen mirroring receiver: what an iPhone's Control Center "Screen Mirroring" connects to, as UxPlay
 * (github.com/FDH2/UxPlay) receives it. Separate from the CarPlay receiver (airplay.h): its own port, identity and
 * Bonjour records, AirPlay's legacy pairing (Ed25519 / X25519, no PIN) and FairPlay v3 (ap_fairplay.h) instead of
 * CarPlay's HomeKit pairing and MFi authentication, and RTSP in the clear.
 *
 * The mirroring stream has the CarPlay screen stream's framing (ap_screen.c): 128-byte header (u32 LE body length,
 * type at byte 4), then the body. Type 1 is the codec configuration, an avcC record in the clear (sent first and
 * again whenever the picture size changes, e.g. the phone is rotated); type 0 a frame, AES-128-CTR encrypted with one
 * keystream over the whole stream, NAL units with 4-byte lengths. Sound (stream type 96) is RTP over UDP, AAC-ELD
 * 44.1 kHz stereo with 480 samples a unit, AES-128-CBC per packet (ap_mirror_audio_decrypt); it goes to the
 * audio_* callbacks.
 */
#ifndef AP_MIRROR_H
#define AP_MIRROR_H

#include <stddef.h>
#include <stdint.h>

#include "mbedtls/aes.h"

/* What the receiver says it is (UxPlay's values: an Apple TV 3 with legacy pairing, features bit 27). */
#define AP_MIRROR_FEATURES 0x5A7FFEE6ull
#define AP_MIRROR_MODEL "AppleTV3,2"
#define AP_MIRROR_SRCVERS "220.68"

struct ap_mirror;

struct ap_mirror_config {
    const char *name;           /* shown in the phone's Screen Mirroring list */
    const char *storage_dir;    /* keeps the receiver's identity (file "mirror-identity") */
    const char *listen_address; /* NULL: the dual-stack wildcard */
    int width_px, height_px;    /* the display offered: the phone fits its screen into it */
    int max_fps;
};

struct ap_mirror_callbacks {
    /* A mirroring session completed SETUP #1 (on 1, before GET /info and RECORD) or ended (on 0).
     * Runs on the connection's thread; 1 on the first active session, 0 when the last ends. Optional. */
    void (*session)(void *user, int on);
    /* A mirroring stream connected (on 1) or ended (on 0). On the stream's thread; never two streams at once. */
    void (*stream)(void *user, int on);
    /* The stream's avcC, at its start and at every size change. */
    void (*video_config)(void *user, const uint8_t *avcc, size_t len);
    /* One decrypted frame, NAL units with their 4-byte lengths. */
    void (*video_frame)(void *user, const uint8_t *data, size_t len);
    /* 0: nobody shows the picture now; the frame is not decrypted (the keystream is skipped over it). NULL: wanted. */
    int (*video_wanted)(void *user);
    /* The sound stream (type 96) was set up: ct is SETUP's compression type (8: AAC-ELD), at sample_rate Hz,
     * channels, spf samples a unit. Only ct 8 is delivered; for any other the packets are drained. Optional. */
    void (*audio_open)(void *user, int ct, int sample_rate, int channels, int spf);
    /* One decrypted access unit, in sequence order, each once (iOS sends every packet three times); lost: units
     * that went missing just before it. On the sound stream's thread. */
    void (*audio_packet)(void *user, const uint8_t *au, size_t len, unsigned lost);
    /* The sound stream ended (TEARDOWN, a new SETUP, or the connection's end). */
    void (*audio_close)(void *user);
};

struct ap_mirror *ap_mirror_start(const struct ap_mirror_config *cfg, const struct ap_mirror_callbacks *cb,
                                  void *user);
void ap_mirror_stop(struct ap_mirror *m);

int ap_mirror_port(const struct ap_mirror *m);
/* "AA:BB:CC:DD:EE:FF" */
const char *ap_mirror_device_id(const struct ap_mirror *m);
/* The service instance names: the name for _airplay._tcp, "AABBCCDDEEFF@name" for _raop._tcp. */
const char *ap_mirror_name(const struct ap_mirror *m);
const char *ap_mirror_raop_name(const struct ap_mirror *m);
/* The TXT records' data (length-prefixed "key=value" strings) for _airplay._tcp and _raop._tcp. Return the length,
 * 0 if it does not fit cap. */
size_t ap_mirror_txt_airplay(const struct ap_mirror *m, uint8_t *out, size_t cap);
size_t ap_mirror_txt_raop(const struct ap_mirror *m, uint8_t *out, size_t cap);

/* ---- exposed for tests ---- */

/* AES-128-CTR with a 128-bit big-endian counter, kept across calls, that can skip bytes without decrypting them. */
struct ap_mirror_ctr {
    mbedtls_aes_context aes;
    uint8_t counter[16], block[16];
    unsigned used; /* bytes of block already used (16: none left) */
};
void ap_mirror_ctr_init(struct ap_mirror_ctr *c, const uint8_t key[16], const uint8_t iv[16]);
void ap_mirror_ctr_xor(struct ap_mirror_ctr *c, uint8_t *buf, size_t len);
void ap_mirror_ctr_skip(struct ap_mirror_ctr *c, size_t len);
void ap_mirror_ctr_free(struct ap_mirror_ctr *c);

/* SETUP's key: the FairPlay-decrypted key hashed with the pair-verify shared secret (first 16 bytes of
 * SHA-512(key ‖ shared)). */
void ap_mirror_session_key(const uint8_t fairplay_key[16], const uint8_t shared[32], uint8_t key[16]);
/* A stream's key and IV: the first 16 bytes of SHA-512("AirPlayStreamKey<id>" ‖ key) and of
 * SHA-512("AirPlayStreamIV<id>" ‖ key). */
void ap_mirror_stream_keys(const uint8_t key[16], uint64_t stream_connection_id, uint8_t stream_key[16],
                           uint8_t stream_iv[16]);

/* A sound packet's payload (after the 12-byte RTP header), in place: AES-128-CBC with SETUP's key and its eiv, the IV
 * starting anew at every packet; a last part shorter than 16 bytes is in the clear (UxPlay raop_buffer.c). */
void ap_mirror_audio_decrypt(const uint8_t key[16], const uint8_t iv[16], uint8_t *payload, size_t len);

/* Legacy pair-verify, receiver side. */
struct ap_mirror_verify {
    uint8_t seed[32];                   /* the receiver's Ed25519 seed */
    uint8_t secret[32], public_key[32]; /* our X25519 pair for this verify */
    uint8_t peer_public[32], peer_ed[32];
    uint8_t shared[32];
    int started, verified;
};
/* Step 1: body = 01 00 00 00, the phone's X25519 key, its Ed25519 key (68 bytes). Writes our X25519 key and the
 * encrypted signature (96 bytes). Returns 0 or -1. */
int ap_mirror_verify_step1(struct ap_mirror_verify *v, const uint8_t *body, size_t len, uint8_t out[96]);
/* Step 2: body = 00 00 00 00, the phone's encrypted signature (68 bytes). Returns 0 when it verifies, else -1. */
int ap_mirror_verify_step2(struct ap_mirror_verify *v, const uint8_t *body, size_t len);

#endif
