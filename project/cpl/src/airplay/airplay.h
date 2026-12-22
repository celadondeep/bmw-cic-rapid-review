/*
 * AirPlay receiver for CarPlay: the half of the accessory that the iPhone
 * connects to over TCP once iAP2 has told it where we are. Ported from DiPlay's
 * airplay package (AirPlaySession, CarPlayMediaEngine and friends).
 *
 * The receiver owns its sockets and threads. The platform supplies decoding,
 * display, audio output and input devices through the callbacks and calls
 * below.
 *
 * Threading: every callback runs on one of the receiver's own threads, never on
 * the caller's. A callback must not call airplay_stop(). Input functions may be
 * called from any thread, including from inside a callback.
 */
#ifndef AIRPLAY_H
#define AIRPLAY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cp_mfi.h"
#include "cp_stream.h"

struct airplay_server;

/* Stream type numbers as they appear in SETUP. */
#define AIRPLAY_STREAM_MAIN_AUDIO 100      /* telephony, Siri, media, default */
#define AIRPLAY_STREAM_ALT_AUDIO 101       /* prompts and alerts, mixed over main */
#define AIRPLAY_STREAM_MAIN_HIGH_AUDIO 102 /* entertainment audio */
/* Buffered main audio: media as AAC-LC sent ahead of time over TCP, offered
 * only with airplay_config.main_buffered. */
#define AIRPLAY_STREAM_MAIN_BUFFERED_AUDIO 103
#define AIRPLAY_STREAM_MAIN_SCREEN 110
#define AIRPLAY_STREAM_ALT_SCREEN 111 /* instrument cluster */

#define AIRPLAY_MAX_VIEW_AREAS 8
#define AIRPLAY_MAX_OEM_ICONS 8

/* A rectangle of the main display, in pixels from its top-left corner. */
struct airplay_view_area {
    int x, y, width, height;
};

/* One PNG icon for the CarPlay home screen OEM exit tile (GET /info oemIcons). */
struct airplay_oem_icon {
    int width_px, height_px;
    bool prerendered; /* true = full-bleed RGB, false = white-on-transparent mask */
    const uint8_t *data;
    size_t len;
};

struct airplay_config {
    /* Shown by the phone and usable as the Bonjour instance name. Default "CarPlay". */
    const char *name;
    /* "AA:BB:CC:DD:EE:FF". Goes into /info as deviceID and must equal what iAP2
     * start-session and Bonjour carry. NULL derives one from the public key the
     * way DiPlay does; read it back with airplay_device_id(). */
    const char *device_id;
    /* The accessory's Bluetooth address, same format, sent as bluetoothIDs.
     * NULL uses device_id. */
    const char *bluetooth_address;
    const char *model;        /* default "CarPlay" */
    const char *manufacturer; /* default "CarPlay" */
    /* AirPlay source version. Default "950.7.1", the value DiPlay claims. */
    const char *source_version;
    /* Directory for the long-term Ed25519 identity and the list of paired
     * phones. NULL keeps both in memory, so the phone re-pairs on every start. */
    const char *storage_dir;

    /* Main display. Pixels are required. Physical size defaults to 300 mm wide
     * with the height following the pixel aspect ratio. max_fps defaults to 30
     * and is snapped to 30..60 in steps of 5. */
    int width_px, height_px;
    int width_mm, height_mm;
    int max_fps;
    /* View areas of the main display: the rectangles the phone may be told to
     * lay its UI out in while the stream keeps the display's size (DiPlay uses
     * them for split screen). The session starts in initial_view_area; switch
     * with airplay_view_area(). A count of 0 offers one area, the whole display. */
    struct airplay_view_area view_areas[AIRPLAY_MAX_VIEW_AREAS];
    int view_area_count;
    int initial_view_area;
    /* Instrument cluster display, offered as the alternate screen when both
     * pixel sizes are set. The phone draws Maps on it; it takes no input and
     * runs at 30 fps. Physical width defaults to 292 mm, DiPlay's value, with
     * the height following the pixel aspect ratio. */
    int cluster_width_px, cluster_height_px;
    int cluster_width_mm, cluster_height_mm;
    /* What the phone draws on the cluster, as a Maps URL. NULL is the map,
     * "maps:/car/instrumentcluster/map"; the other two DiPlay knows are
     * ".../instructioncard" (the next-turn card) and "maps:/car/instrumentcluster"
     * (the card with its instruments). */
    const char *cluster_url;
    bool right_hand_drive;
    /* Advertise HEVC. The stream is then H.265 if the phone chooses it. */
    bool hevc;
    /* Deliver H.264 screen frames with their wire 4-byte big-endian NAL length
     * prefixes intact instead of rewriting them in place to Annex B. Default
     * false (Annex B). */
    bool video_length4;
    /* A knob-only head unit: the knob is the primary input device and the main display is declared with knob
     * support only (no touch feature, no touchscreen HID device). Apple's spec: the display features decide the UI
     * iOS presents. Without it: touchscreen primary, knob and high-fidelity touch. */
    bool knob_primary;
    /* Offer microphone input formats and accept airplay_mic_send(). */
    bool microphone;
    /* 44100 or 48000 (default): the rate offered for entertainment audio. */
    int entertainment_sample_rate;
    /* Offer AAC-LC on MainHighAudio (stream 102) in addition to LPCM: what the
     * phone uses for media over Wi-Fi. Off by default: over the cable LPCM is
     * lossless and needs no decoder. */
    bool main_high_aac;
    /* Offer Opus in addition to LPCM for the low-latency audio: streams 100
     * (but "media") and 101, and the microphone. What the phone uses for Siri,
     * calls and prompts over Wi-Fi; over the cable LPCM is used (Apple's spec,
     * Table 23-28). 16 kHz where a microphone may come with the stream, 48 kHz
     * for alerts and prompts. Off by default. */
    bool voice_opus;
    /* Offer buffered main audio (stream 103, AAC-LC at the entertainment rate,
     * "mainBufferedInfo" in /info, "mainBuffered" in enabledFeatures when the
     * phone proposes it), as DiPlay's mainBufferedAudio option. Its access
     * units come through audio_open/audio_packet/audio_close with stream type
     * 103, released at playback pace; audio_flush says when to drop what the
     * output still holds. Off by default (AAC-LC only). */
    bool main_buffered;
    /* How far ahead of playback stream 103's units are released, in ms: the
     * output's own buffer target (it drops what comes sooner). 0: 1000, as
     * DiPlay. Also the output's buffer the real-time AAC-LC playout hold counts
     * on (audio_packet): it holds audioLatencyMs less this (0 here: 200). */
    int buffered_lead_ms;
    /* outputLatencyMicros declared in /info's audioLatencies for media (stream
     * 100 "media" and stream 102): how long the output takes from a packet's
     * arrival to the sound. 0 (the default) is what DiPlay and Apple's receiver
     * SDK stub declare. Every other entry stays 0. */
    int media_output_latency_us;

    /* OEM exit icon(s) for the CarPlay home screen. When oem_icon_count > 0,
     * /info advertises oemIconVisible=true, oemIconLabel (default "Car"), and
     * oemIcons. All PNG buffers are copied by airplay_start(). */
    const char *oem_icon_label;
    struct airplay_oem_icon oem_icons[AIRPLAY_MAX_OEM_ICONS];
    int oem_icon_count;

    /* For protocol research: comma-separated session feature names to add to
     * enabledFeatures in the SETUP reply, beyond those this receiver
     * implements (e.g. "uiContext,vehicleStateProtocol"). NULL adds none. */
    const char *probe_features;

    /* Address to bind, as numeric text. NULL binds every interface (dual
     * stack), like DiPlay. Every stream socket uses the same address. */
    const char *listen_address;
    /* Control port. 0 means 7000, falling back to 7001..7010 and then any free
     * port, as DiPlay does; a positive port is used as given; a negative one
     * picks any free port. Read the result with airplay_port(). */
    int port;
    /* Wireless out-of-range / idle timeout on the main screen stream (type 110)
     * in milliseconds. 0 (default, wired) disables idle timeout. Over Wi-Fi,
     * iOS sends ~1 s opcode-2 heartbeats even on a static screen, so e.g.
     * 10000 ms cleanly tears down when the phone leaves Wi-Fi range. A +5000 ms
     * secondary fallback also guards the RTSP control channel while active. */
    int screen_idle_timeout_ms;

    /* /auth-setup proves the MFi identity with it; without it that request
     * fails and a real phone goes no further. Not owned. */
    struct cp_mfi *mfi;
};

enum airplay_video_codec { AIRPLAY_VIDEO_H264, AIRPLAY_VIDEO_H265 };
enum airplay_audio_codec { AIRPLAY_AUDIO_AAC_LC, AIRPLAY_AUDIO_OPUS, AIRPLAY_AUDIO_LPCM };

struct airplay_audio_format {
    enum airplay_audio_codec codec;
    int sample_rate;
    int channels;
    /* Samples per packet: 1024 for AAC-LC, 20 ms worth for Opus, 0 (derive from
     * the packet length) for LPCM. Not negotiated on the wire. */
    int samples_per_frame;
    /* What the audio is for, lower case: "default", "media", "telephony",
     * "speechrecognition", "alert", "compatibility". */
    const char *audio_type;
    /* audioLatencyMs from SETUP, 0 if absent. */
    int latency_ms;
    /* The raw audioFormat bit the phone selected. */
    uint64_t format_bits;
};

enum airplay_state {
    AIRPLAY_STATE_LISTENING,    /* no phone connected */
    AIRPLAY_STATE_CONNECTED,    /* control TCP connection accepted */
    AIRPLAY_STATE_VERIFIED,     /* pair-verify done, control channel encrypted */
    AIRPLAY_STATE_SETUP,        /* session SETUP answered, event port offered */
    AIRPLAY_STATE_ACTIVE,       /* RECORD received: streams are running */
    AIRPLAY_STATE_DISCONNECTED, /* that connection ended; LISTENING follows */
};

struct airplay_callbacks {
    /*
     * The video callbacks run on the thread of the screen stream they belong
     * to: stream_type is AIRPLAY_STREAM_MAIN_SCREEN or AIRPLAY_STREAM_ALT_SCREEN,
     * and the two streams call concurrently, each needing its own decoder.
     *
     * Screen stream thread. Codec configuration, sent before the first frame
     * and again whenever the phone changes resolution. For H.264 the record is
     * an AVCDecoderConfigurationRecord (the contents of an 'avcC' box: version,
     * profile, compat, level, NAL length size, SPS list, PPS list); for H.265
     * an HEVCDecoderConfigurationRecord ('hvcC' contents). It is not Annex B.
     */
    void (*video_config)(void *user, int stream_type, enum airplay_video_codec codec,
                         const uint8_t *record, size_t len);
    /*
     * Screen stream thread. One access unit: in Annex B form (each NAL unit
     * preceded by 00 00 00 01, rewritten in place from the phone's 4-byte
     * length prefixes as DiPlay does), or with the wire 4-byte big-endian NAL
     * length prefixes left intact when airplay_config.video_length4 is true.
     * timestamp_ns is the sender's clock from the packet header (NTP 32.32
     * converted to nanoseconds); it is the phone's time base, not ours.
     * SPS/PPS are not repeated in-band, so a decoder needs video_config first.
     */
    void (*video_frame)(void *user, int stream_type, const uint8_t *data, size_t len,
                        uint64_t timestamp_ns);
    /* Screen stream thread, before each frame is decrypted. 0: the frame is
     * dropped without decrypting it (its nonce is used up all the same, so the
     * frames after it still open). NULL: every frame is wanted. */
    int (*video_wanted)(void *user, int stream_type);

    /* Control thread, while answering SETUP. One call per audio stream. The
     * format (including audio_type) is valid only during the call. */
    void (*audio_open)(void *user, int stream_type, const struct airplay_audio_format *fmt);
    /*
     * That stream's receive thread. One decrypted RTP payload, still encoded:
     * AAC-LC is one raw access unit (no ADTS header), Opus is one Opus packet,
     * LPCM is interleaved signed 16-bit BIG-endian samples. rtp_timestamp counts
     * samples at the stream's sample rate and wraps at 2^32. sequence is the
     * 16-bit RTP sequence number. LPCM comes as it arrives over UDP: packets
     * may be lost or out of order. AAC-LC and Opus come in sequence order, the missing
     * units reported to audio_lost. AAC-LC whose SETUP audioLatencyMs is at least
     * 100 ms over the output's buffer (buffered_lead_ms; stream 102 over Wi-Fi
     * asks 1000) comes at its RTP time, not as it arrives: the first unit
     * audioLatencyMs - buffered_lead_ms after it came, each later one its RTP
     * time after that, its losses in their place (ap_reorder.h, the playout hold).
     */
    void (*audio_packet)(void *user, int stream_type, const uint8_t *data, size_t len,
                         uint32_t rtp_timestamp, uint16_t sequence);
    /* Same thread: count packets in a row (< 32) did not come and will not be
     * delivered any more; the next audio_packet is the one after them. AAC-LC
     * (stream 102) and Opus only. Optional. */
    void (*audio_lost)(void *user, int stream_type, unsigned count);
    /* That stream's receive thread (UDP streams 100..102, not buffered 103),
     * before each packet is decrypted. 0: the packet is dropped without
     * decrypting it (every packet carries its own nonce, so the ones after it
     * still open). NULL: every packet is wanted. */
    int (*audio_wanted)(void *user, int stream_type);
    /* Control thread (TEARDOWN) or the session's last gasp. */
    void (*audio_close)(void *user, int stream_type);
    /*
     * Buffered audio (stream 103) only, on the control thread (the phone
     * paused, flushed or restarted playback) or while closing. Drop whatever
     * the output still holds of this stream; the next audio_packet starts a
     * new run. Optional. For stream 103, audio_packet runs on its feed thread,
     * one access unit at a time at playback pace (buffered_lead_ms ahead), with the
     * RTP timestamp and sequence from the phone's frame.
     */
    void (*audio_flush)(void *user, int stream_type);

    /* Control thread. The phone opened a microphone uplink alongside main audio
     * (telephony or Siri): capture and feed airplay_mic_send() in this format
     * until mic_close. */
    void (*mic_open)(void *user, const struct airplay_audio_format *fmt);
    void (*mic_close)(void *user);

    /*
     * Control thread, right after the SETUP response carrying the data stream
     * went out. iAP2 continues over this stream. The stream belongs to the
     * callee from here on: call its close() exactly once when done, even after
     * the session has ended (reads then return -1). read/write follow
     * cp_stream.h; write() blocks for up to 25 s while the phone finishes
     * connecting.
     */
    void (*iap_tunnel)(void *user, struct cp_stream *stream);

    /* Control or listener thread. */
    void (*session_state)(void *user, enum airplay_state state);

    /*
     * Control thread. A command the phone sent on the control channel, e.g.
     * "requestUI" (show the car's own UI; params has "url") or
     * "disableBluetooth" (the wireless hand-off point: drop the Bluetooth link
     * once iAP2 runs in the tunnel). params is a text rendering of the params
     * dictionary, for logging and simple matching.
     */
    void (*command)(void *user, const char *type, const char *params);

    /*
     * Control thread. Optional. Phone call mode from an incoming modesChanged
     * command (appStateID == 2): true while a call is ringing or active, false
     * when idle.
     */
    void (*phone_call)(void *user, bool active);

    /*
     * Control thread. Optional. The phone sent RTSP TEARDOWN for all streams
     * (user-initiated or clean phone-side disconnect, as opposed to a lost-link
     * timeout).
     */
    void (*teardown_all)(void *user);
};

enum airplay_button {
    /* Knob device: held state, sent on every change. */
    AIRPLAY_BUTTON_SELECT,
    AIRPLAY_BUTTON_HOME,
    AIRPLAY_BUTTON_BACK,
    /* Consumer-control device: a press is sent on down and a release on up. */
    AIRPLAY_BUTTON_PLAY,
    AIRPLAY_BUTTON_PAUSE,
    AIRPLAY_BUTTON_PLAY_PAUSE,
    AIRPLAY_BUTTON_NEXT,
    AIRPLAY_BUTTON_PREVIOUS,
    /* Telephony device. */
    AIRPLAY_BUTTON_CALL_ACCEPT, /* hook switch */
    AIRPLAY_BUTTON_CALL_END,    /* drop */
    AIRPLAY_BUTTON_MUTE,
    /* Sent as requestSiri commands (button down / button up), not HID. */
    AIRPLAY_BUTTON_SIRI,
};

/* Generates or loads the identity, binds the control port and starts
 * listening. Strings in config are copied. Returns NULL on failure. */
struct airplay_server *airplay_start(const struct airplay_config *config,
                                     const struct airplay_callbacks *callbacks, void *user);
/* Closes every session and socket and joins every thread. Streams handed out
 * through iap_tunnel stay valid (and fail) until their owner closes them. */
void airplay_stop(struct airplay_server *server);

/* What iAP2 start-session and Bonjour need. All remain valid until stop. */
int airplay_port(const struct airplay_server *server);
/* The long-term Ed25519 public key as 64 lower-case hex characters. */
const char *airplay_public_key_hex(const struct airplay_server *server);
const char *airplay_device_id(const struct airplay_server *server);
const char *airplay_source_version(const struct airplay_server *server);
/* The pairing identifier (a UUID string): Bonjour TXT "pi". */
const char *airplay_pairing_id(const struct airplay_server *server);
/* The /info feature mask: Bonjour TXT "features" is "0x<low32>,0x<high32>". */
uint64_t airplay_features(const struct airplay_server *server);

/*
 * Input. Each returns 0 if a report was sent and -1 if no phone is connected
 * with its event channel up (the input is dropped).
 *
 * Touch: finger is 0 or 1, coordinates are display pixels. Call on every move
 * while down, and once with down=false on release.
 */
int airplay_touch(struct airplay_server *server, int finger, int x, int y, bool down);
int airplay_button(struct airplay_server *server, enum airplay_button button, bool down);
/* One wheel step: detents, -127..127. Sent as a report followed by one with the
 * wheel at rest. Both carry the held buttons and the held tilt. */
int airplay_knob(struct airplay_server *server, int wheel);
/* Held tilt, each axis -127..127 (full deflection), 0, 0 = let go. Sent on every
 * change and carried by every knob report until the next call; the same tilt
 * again sends nothing (returns 0), letting go always sends its report. The tilt
 * belongs to the session it was sent to and ends with it. */
int airplay_tilt(struct airplay_server *server, int x, int y);

/* Asks the phone for an IDR frame, e.g. after the decoder lost sync. */
int airplay_force_key_frame(struct airplay_server *server);
/* Asks the phone to bring a CarPlay UI/app to the foreground on the main
 * display (e.g. "maps:" from a vehicle NAV hardkey; NULL for default UI). */
int airplay_request_ui(struct airplay_server *server, const char *url);
/* Changes what the phone draws on the cluster display while the session runs,
 * e.g. from a steering-wheel button. url is one of the Maps URLs described at
 * cluster_url. */
int airplay_cluster_show(struct airplay_server *server, const char *url);
/* Moves the phone's UI on the main display to view_areas[index]. Returns -1
 * for an index that was not offered. */
int airplay_view_area(struct airplay_server *server, int index);
/* Remembered and sent as soon as the event channel is up. */
int airplay_set_night_mode(struct airplay_server *server, bool night);
/* Takes (take=true) or untakes (take=false) CarPlay's main screen via a
 * changeModes command without closing the session. Untake alone: the phone
 * takes the screen back the next time it asks for it (airplay_screen_back asks). */
int airplay_take_screen(struct airplay_server *server, bool take, const char *reason);
/* 1 if the current CarPlay session has an open main screen stream, else 0. */
int airplay_screen_active(struct airplay_server *server);

/*
 * Gives Main Screen back after screen mirroring until the phone sets CarPlay's
 * main screen stream (110) up again, in a thread of its own (returns at once):
 * a wait of 2.5 s (the phone ignores it sooner), then Take, Untake and
 * requestUI and a wait for that SETUP; once more if none came. Nothing is done when the main screen stream is already open. Logged as
 * "screen back: ...". Returns 0 if started, 1 if not needed, -1 on error.
 */
int airplay_screen_back(struct airplay_server *server);
/* Stops a running airplay_screen_back (e.g. a new mirroring session takes the
 * screen) and waits for its thread. */
void airplay_screen_back_cancel(struct airplay_server *server);
/* 1 from airplay_screen_back starting its thread until that thread ends (the
 * screen stream set up again, every attempt made, or stopped), else 0. */
int airplay_screen_back_running(struct airplay_server *server);

/*
 * Microphone uplink, valid between mic_open and mic_close. payload is one
 * packet in the mic_open format (LPCM: interleaved signed 16-bit BIG-endian;
 * Opus: one packet) and samples is the number of sample frames it covers.
 */
int airplay_mic_send(struct airplay_server *server, const uint8_t *payload, size_t len,
                     int samples);

#endif
