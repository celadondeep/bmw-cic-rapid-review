/*
 * The GET /info property list and the HID devices it declares, following
 * DiPlay's AirPlayInfoPlist, AirPlayHid and AudioStreamCodec. Key order and
 * values match the Java; video-in-car is not offered. OEM icons are offered
 * when airplay_config.oem_icon_count > 0. Buffered main audio (stream 103) is
 * offered with airplay_config.main_buffered, and the cluster display when the
 * configuration gives it a size.
 */
#include <string.h>

#include "ap_internal.h"

#define CARPLAY_FEATURES 418060152546ull /* 0x615653AEE2 */

#define DISPLAY_FEATURE_KNOBS 2
#define DISPLAY_FEATURE_HIGH_FIDELITY_TOUCH 8
#define PRIMARY_INPUT_TOUCH 1
#define PRIMARY_INPUT_KNOB 3

uint64_t ap_info_features(const struct airplay_config *cfg)
{
    (void)cfg; /* DiPlay's only variant is for disabled audio output, not ported */
    return CARPLAY_FEATURES;
}

/* ---- HID report descriptors, byte for byte from AirPlayHid ---- */

static const uint8_t KNOB_DESCRIPTOR[] = {
    0x05, 0x01, 0x09, 0x08, 0xA1, 0x01,       /* Generic Desktop, Multi-axis Controller */
    0x05, 0x09, 0x09, 0x01, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02, /* select */
    0x05, 0x0C, 0x0A, 0x23, 0x02, 0x0A, 0x24, 0x02, 0x95, 0x02, 0x81, 0x02, /* AC Home, AC Back */
    0x95, 0x05, 0x81, 0x01,                   /* 5 bits padding */
    0x05, 0x01, 0x09, 0x01, 0xA1, 0x00,       /* Pointer, physical */
    0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x02, 0x81, 0x02, /* X, Y */
    0xC0,
    0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06, /* wheel, relative */
    0xC0,
};

const uint8_t *ap_knob_descriptor(size_t *len)
{
    *len = sizeof(KNOB_DESCRIPTOR);
    return KNOB_DESCRIPTOR;
}

static const uint8_t MEDIA_DESCRIPTOR[] = {
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x15, 0x00, 0x25, 0x06, 0x05, 0x0C,
    0x0A, 0x00, 0x00, /* 0: none */
    0x0A, 0xB0, 0x00, /* 1: play */
    0x0A, 0xB1, 0x00, /* 2: pause */
    0x0A, 0xCD, 0x00, /* 3: play/pause */
    0x0A, 0xB5, 0x00, /* 4: next track */
    0x0A, 0xB6, 0x00, /* 5: previous track */
    0x0A, 0x9E, 0x02, /* 6 */
    0x75, 0x08, 0x95, 0x01, 0x81, 0x00, 0xC0,
};

static const uint8_t TELEPHONY_DESCRIPTOR[] = {
    0x05, 0x0B, 0x09, 0x07, 0xA1, 0x01, 0x15, 0x00, 0x25, 0x11, 0x05, 0x0B,
    0x09, 0x00, /* 0: none */
    0x09, 0x20, /* 1: hook switch (answer) */
    0x09, 0x21, /* 2: flash */
    0x09, 0x26, /* 3: drop (end call) */
    0x09, 0x2F, /* 4: phone mute */
    0x09, 0xB0, 0x09, 0xB1, 0x09, 0xB2, 0x09, 0xB3, 0x09, 0xB4, 0x09, 0xB5, /* 5..: keypad 0-5 */
    0x09, 0xB6, 0x09, 0xB7, 0x09, 0xB8, 0x09, 0xB9, 0x09, 0xBA, 0x09, 0xBB, /* 6-9, *, # */
    0x05, 0x07, 0x09, 0x2A, /* 17: keyboard delete */
    0x75, 0x08, 0x95, 0x01, 0x81, 0x00, 0xC0,
};

/* One finger: contact id (8 bits), tip switch (1 bit + 7 padding), X, Y (16 bits). */
static size_t finger_collection(uint8_t *out, int x_max, int y_max)
{
    const uint8_t finger[] = {
        0x05, 0x0D, 0x09, 0x22, 0xA1, 0x02,
        0x09, 0x38, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02,
        0x15, 0x00, 0x25, 0x01, 0x09, 0x33, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
        0x95, 0x07, 0x81, 0x03,
        0x05, 0x01, 0x26, (uint8_t)x_max, (uint8_t)(x_max >> 8), 0x09, 0x30,
        0x75, 0x10, 0x95, 0x01, 0x81, 0x02,
        0x26, (uint8_t)y_max, (uint8_t)(y_max >> 8), 0x09, 0x31, 0x81, 0x02,
        0xC0,
    };
    memcpy(out, finger, sizeof(finger));
    return sizeof(finger);
}

static size_t touch_descriptor(uint8_t *out, int x_max, int y_max)
{
    const uint8_t head[] = {0x05, 0x0D, 0x09, 0x04, 0xA1, 0x01};
    size_t n = sizeof(head);
    memcpy(out, head, n);
    n += finger_collection(out + n, x_max, y_max);
    n += finger_collection(out + n, x_max, y_max);
    out[n++] = 0xC0;
    return n;
}

void ap_hid_touch_report(uint8_t report[12], const struct airplay_server *server)
{
    memset(report, 0, 12);
    for (int i = 0; i < 2; i++) {
        uint8_t *slot = report + i * 6;
        int x = server->touch[i].x < 0 ? 0 : server->touch[i].x;
        int y = server->touch[i].y < 0 ? 0 : server->touch[i].y;
        slot[0] = (uint8_t)i;
        slot[1] = server->touch[i].down ? 1 : 0;
        slot[2] = (uint8_t)x;
        slot[3] = (uint8_t)(x >> 8);
        slot[4] = (uint8_t)y;
        slot[5] = (uint8_t)(y >> 8);
    }
}

static struct ap_pl *hid_device(int uid, const char *name, const uint8_t *descriptor, size_t len)
{
    char uuid[16];
    struct ap_pl *d = ap_pl_dict();
    snprintf(uuid, sizeof(uuid), "%x", uid);
    ap_pl_set(d, "hidProductID", ap_pl_uint(1));
    ap_pl_set(d, "hidVendorID", ap_pl_uint(2));
    ap_pl_set(d, "hidCountryCode", ap_pl_uint(0));
    ap_pl_set(d, "uuid", ap_pl_str(uuid));
    ap_pl_set(d, "name", ap_pl_str(name));
    ap_pl_set(d, "displayUUID", ap_pl_str(AP_MAIN_UUID));
    ap_pl_set(d, "hidDescriptor", ap_pl_data(descriptor, len));
    return d;
}

/* ---- modes, audio ---- */

/* Initial ownership: the accessory holds screen and main audio but lets the
 * phone take them at any time ("take", nice-to-have priority, anytime
 * constraints). This is what lets the phone start drawing; DiPlay never sends a
 * changeModes command afterwards. */
static struct ap_pl *resource(int id)
{
    struct ap_pl *d = ap_pl_dict();
    ap_pl_set(d, "resourceID", ap_pl_uint((uint64_t)id));
    ap_pl_set(d, "transferType", ap_pl_uint(1));
    ap_pl_set(d, "transferPriority", ap_pl_uint(100));
    ap_pl_set(d, "takeConstraint", ap_pl_uint(100));
    ap_pl_set(d, "borrowConstraint", ap_pl_uint(100));
    ap_pl_set(d, "unborrowConstraint", ap_pl_uint(100));
    return d;
}

static struct ap_pl *app_state(int id, const char *key, struct ap_pl *value)
{
    struct ap_pl *d = ap_pl_dict();
    ap_pl_set(d, "appStateID", ap_pl_uint((uint64_t)id));
    ap_pl_set(d, key, value);
    return d;
}

static struct ap_pl *modes(void)
{
    struct ap_pl *d = ap_pl_dict(), *resources = ap_pl_array(), *states = ap_pl_array();
    ap_pl_append(resources, resource(1)); /* screen */
    ap_pl_append(resources, resource(2)); /* main audio */
    ap_pl_append(states, app_state(2, "state", ap_pl_bool(false))); /* phone call */
    /* -1 = no speech mode. DiPlay's encoder writes negative integers as reals,
     * so this goes out as the double -1.0; kept identical on purpose. */
    ap_pl_append(states, app_state(1, "speechMode", ap_pl_int(-1)));
    ap_pl_append(states, app_state(3, "state", ap_pl_bool(false))); /* turn-by-turn */
    ap_pl_set(d, "resources", resources);
    ap_pl_set(d, "appStates", states);
    return d;
}

static struct ap_pl *latency(int type, const char *audio_type, uint64_t output_us)
{
    struct ap_pl *d = ap_pl_dict();
    ap_pl_set(d, "type", ap_pl_uint((uint64_t)type));
    ap_pl_set(d, "inputLatencyMicros", ap_pl_uint(0));
    ap_pl_set(d, "outputLatencyMicros", ap_pl_uint(output_us));
    if (audio_type)
        ap_pl_set(d, "audioType", ap_pl_str(audio_type));
    return d;
}

/* Rows and order as DiPlay. media_us (airplay_config.media_output_latency_us)
 * goes only into the rows of the media streams; the voice rows keep 0. */
static struct ap_pl *audio_latencies(int media_us)
{
    static const struct {
        int type;
        const char *audio_type;
        bool media;
    } rows[] = {{100, NULL, false},        {100, "default", false},
                {100, "media", true},      {100, "telephony", false},
                {100, "speechRecognition", false}, {100, "alert", false},
                {101, NULL, false},        {101, "default", false},
                {102, "default", true}};
    uint64_t media = media_us > 0 ? (uint64_t)media_us : 0;
    struct ap_pl *list = ap_pl_array();
    for (size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); i++)
        ap_pl_append(list, latency(rows[i].type, rows[i].audio_type, rows[i].media ? media : 0));
    return list;
}

static struct ap_pl *audio_format(int type, const char *audio_type, uint64_t output, uint64_t input)
{
    struct ap_pl *d = ap_pl_dict();
    ap_pl_set(d, "type", ap_pl_uint((uint64_t)type));
    ap_pl_set(d, "audioType", ap_pl_str(audio_type));
    ap_pl_set(d, "audioOutputFormats", ap_pl_uint(output));
    if (input)
        ap_pl_set(d, "audioInputFormats", ap_pl_uint(input));
    return d;
}

/*
 * Format bits (one bit per format, decoded by ap_audio_format_from_bits):
 * 16-bit PCM 0x4 / 0x8 8 kHz mono / stereo, 0x10 / 0x20 16 kHz, 0x40 / 0x80
 * 24 kHz, 0x100 / 0x200 32 kHz, 0x400 / 0x800 44.1 kHz, 0x4000 / 0x8000 48 kHz;
 * 0x400000 / 0x800000 are AAC-LC 44.1 / 48 kHz stereo and
 * 0x10000000 / 0x20000000 / 0x40000000 are Opus 16 / 24 / 48 kHz mono. The
 * masks are DiPlay's, with its Opus bits only when voice_opus is set (wireless
 * CarPlay). LPCM and Opus go in one entry and the phone takes the one for its
 * transport (Apple's spec at Table 23-28: "must be combined in a single entry"). Opus
 * is offered at 16 kHz where a microphone may come with it, the rate of the CIC's
 * microphone and voice output, and at 48 kHz for alerts and prompts. Apple's own
 * sample (AppleCarPlay_AppStub.c) also offers 24 kHz there, which the phone then
 * takes for Siri; offered 16 kHz alone, it takes 16 kHz. The voice streams keep
 * DiPlay's PCM choice (mono 8/16/24/32 kHz plus mono at the entertainment
 * rate) rather than only 16 kHz, so the offer stays a subset of one already
 * seen to work; voice_qnx.c resamples any of them to the CIC's 16 kHz.
 * Each SETUP picks one bit, used for the stream and its microphone alike.
 * Stream 101 (navigation prompts) is offered LPCM from 16 kHz up only: offered
 * 8..48 kHz, a wired phone took 8 kHz stereo for every prompt, and speech cut
 * to 4 kHz of bandwidth sounds thin on the CIC's 16 kHz navigation output.
 */
static struct ap_pl *audio_formats(int entertainment_rate, bool microphone, bool main_buffered,
                                   bool main_high_aac, bool voice_opus)
{
    bool hi = entertainment_rate == 48000;
    uint64_t pcm_stereo_mono = hi ? 49152 : 3072;  /* 48k or 44.1k, mono + stereo */
    uint64_t pcm_all = pcm_stereo_mono | 1020;     /* plus 8..32 kHz */
    uint64_t pcm_prompt = pcm_all & ~(uint64_t)0xc; /* without 8 kHz */
    uint64_t pcm_mono = hi ? 16384 : 1024;
    uint64_t mic_pcm = pcm_mono | 340;             /* mono 8/16/24/32 kHz and the above */
    uint64_t aac = hi ? 8388608 : 4194304;
    uint64_t in_compat = microphone ? mic_pcm : 0;
    uint64_t opus_voice = voice_opus ? 0x10000000 : 0;  /* 16 kHz mono */
    uint64_t opus_alert = voice_opus ? 0x40000000 : 0;  /* 48 kHz mono */
    uint64_t in_voice = microphone ? mic_pcm | opus_voice : 0;

    struct ap_pl *list = ap_pl_array();
    ap_pl_append(list, audio_format(100, "compatibility", pcm_all, in_compat));
    ap_pl_append(list, audio_format(101, "compatibility", pcm_prompt, 0));
    ap_pl_append(list, audio_format(100, "default", pcm_all | opus_voice, in_voice));
    ap_pl_append(list, audio_format(100, "alert", pcm_all | opus_alert, 0));
    /* Media stays LPCM here: offering only AAC-LC for type 100 media causes iOS
     * to stop offering the head unit as an audio output at all. */
    ap_pl_append(list, audio_format(100, "media", pcm_all, 0));
    ap_pl_append(list, audio_format(100, "telephony", mic_pcm | opus_voice, in_voice));
    ap_pl_append(list, audio_format(100, "speechRecognition", mic_pcm | opus_voice, in_voice));
    ap_pl_append(list, audio_format(101, "default", pcm_prompt | opus_alert, 0));
    /* MainHigh (102) media: LPCM stereo at the entertainment rate, plus AAC-LC
     * only when main_high_aac is set (over Wi-Fi, where the phone wants it). */
    ap_pl_append(list,
                 audio_format(102, "media", (hi ? 32768 : 2048) | (main_high_aac ? aac : 0), 0));
    /* DiPlay's mainBuffered entry, last: media as AAC-LC over TCP (ap_buffered.c). */
    if (main_buffered)
        ap_pl_append(list, audio_format(103, "media", aac, 0));
    return list;
}

void ap_audio_format_from_bits(uint64_t bits, struct airplay_audio_format *fmt)
{
    static const struct {
        uint64_t bit;
        int rate, channels;
    } pcm[] = {{4, 8000, 1},     {8, 8000, 2},     {16, 16000, 1},    {32, 16000, 2},
               {64, 24000, 1},   {128, 24000, 2},  {256, 32000, 1},   {512, 32000, 2},
               {1024, 44100, 1}, {2048, 44100, 2}, {16384, 48000, 1}, {32768, 48000, 2}};
    fmt->format_bits = bits;
    if (bits & 1879048192ull) {
        /* Mono, 20 ms packets. The stream's RTP timestamps count at the format's own rate, not at 48 kHz as in
         * RFC 7587: Apple's receiver adds framesPerPacket = rate * 20 / 1000 a packet (ASBD_FillOpus,
         * _AirPlayReceiver_SendAudio), and DiPlay's code counts the same way. */
        fmt->codec = AIRPLAY_AUDIO_OPUS;
        fmt->sample_rate = (bits & 0x40000000) ? 48000 : (bits & 0x20000000) ? 24000 : 16000;
        fmt->channels = 1;
        fmt->samples_per_frame = fmt->sample_rate / 50;
        return;
    }
    if (bits & 12582912ull) {
        fmt->codec = AIRPLAY_AUDIO_AAC_LC;
        fmt->sample_rate = (bits & 8388608ull) ? 48000 : 44100;
        fmt->channels = 2;
        fmt->samples_per_frame = 1024;
        return;
    }
    fmt->codec = AIRPLAY_AUDIO_LPCM;
    fmt->sample_rate = 44100;
    fmt->channels = 2;
    fmt->samples_per_frame = 0;
    for (size_t i = 0; i < sizeof(pcm) / sizeof(pcm[0]); i++) {
        if (pcm[i].bit == bits) {
            fmt->sample_rate = pcm[i].rate;
            fmt->channels = pcm[i].channels;
        }
    }
}

/* ---- display ---- */

static int clamp(int v, int lo, int hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static struct ap_pl *area(const struct airplay_view_area *a, bool draw_outside)
{
    struct ap_pl *d = ap_pl_dict();
    ap_pl_set(d, "widthPixels", ap_pl_uint((uint64_t)a->width));
    ap_pl_set(d, "heightPixels", ap_pl_uint((uint64_t)a->height));
    ap_pl_set(d, "originXPixels", ap_pl_uint((uint64_t)a->x));
    ap_pl_set(d, "originYPixels", ap_pl_uint((uint64_t)a->y));
    ap_pl_set(d, "drawUIOutsideSafeArea", ap_pl_bool(draw_outside));
    return d;
}

struct display_desc {
    const char *uuid;
    int type;
    int w, h;
    int width_mm, height_mm; /* height 0 follows the pixel aspect ratio */
    int fps;
    uint64_t features, primary_input;
    const char *initial_url; /* what the phone draws there, or NULL */
    const struct airplay_view_area *areas; /* NULL/0: one, the whole display */
    int area_count, initial_area;
};

static struct ap_pl *display(const struct display_desc *dd)
{
    int w = dd->w, h = dd->h;
    int width_mm = clamp(dd->width_mm, 1, 2000);
    int height_mm = dd->height_mm > 0 ? dd->height_mm : (int)(((double)width_mm * h) / w + 0.5);
    /* AirPlayDisplaySettings.sanitizeFps: 30..60 in steps of 5 (DiPlay's UI
     * range). Values below 30 are kept in steps of 5 (5..25) so maxFPS can be
     * capped to what the CIC's DSP decoder sustains; iOS honours maxFPS values
     * below 30. */
    int fps = dd->fps > 0 && dd->fps < 30 ? (clamp(dd->fps, 5, 25) / 5) * 5
                                          : ((clamp(dd->fps, 30, 60) - 30 + 2) / 5) * 5 + 30;

    struct ap_pl *d = ap_pl_dict();
    ap_pl_set(d, "uuid", ap_pl_str(dd->uuid));
    ap_pl_set(d, "type", ap_pl_uint((uint64_t)dd->type));
    ap_pl_set(d, "maxFPS", ap_pl_uint((uint64_t)fps));
    ap_pl_set(d, "widthPixels", ap_pl_uint((uint64_t)w));
    ap_pl_set(d, "heightPixels", ap_pl_uint((uint64_t)h));
    ap_pl_set(d, "widthPhysical", ap_pl_uint((uint64_t)width_mm));
    ap_pl_set(d, "heightPhysical", ap_pl_uint((uint64_t)clamp(height_mm, 1, 2000)));
    ap_pl_set(d, "features", ap_pl_uint(dd->features));
    ap_pl_set(d, "primaryInputDevice", ap_pl_uint(dd->primary_input));
    /* Each view area has an equal safe area, in display coordinates like the
     * area itself (AirPlayInfoPlist.areaDict with no safe-area insets). */
    const struct airplay_view_area whole = {0, 0, w, h};
    int count = dd->area_count > 0 ? dd->area_count : 1;
    struct ap_pl *areas = ap_pl_array();
    for (int i = 0; i < count; i++) {
        const struct airplay_view_area *a = dd->area_count > 0 ? &dd->areas[i] : &whole;
        struct ap_pl *view = area(a, false);
        /* false: iOS draws black behind the rounded corners of its UI; true showed its wallpaper there. */
        ap_pl_set(view, "safeArea", area(a, false));
        ap_pl_append(areas, view);
    }
    ap_pl_set(d, "viewAreas", areas);
    ap_pl_set(d, "initialViewArea", ap_pl_uint((uint64_t)clamp(dd->initial_area, 0, count - 1)));
    if (count > 1)
        ap_pl_set(d, "viewAreaTransitionControl", ap_pl_bool(true));
    if (dd->initial_url)
        ap_pl_set(d, "initialURL", ap_pl_str(dd->initial_url));
    return d;
}

static struct ap_pl *main_display(const struct airplay_config *cfg)
{
    struct display_desc dd = {
        .uuid = AP_MAIN_UUID,
        .type = AIRPLAY_STREAM_MAIN_SCREEN,
        .w = cfg->width_px,
        .h = cfg->height_px,
        .width_mm = cfg->width_mm > 0 ? cfg->width_mm : 300,
        .height_mm = cfg->height_mm,
        .fps = cfg->max_fps > 0 ? cfg->max_fps : 30,
        .features = cfg->knob_primary ? DISPLAY_FEATURE_KNOBS
                                      : DISPLAY_FEATURE_KNOBS | DISPLAY_FEATURE_HIGH_FIDELITY_TOUCH,
        .primary_input = cfg->knob_primary ? PRIMARY_INPUT_KNOB : PRIMARY_INPUT_TOUCH,
        .areas = cfg->view_areas,
        .area_count = cfg->view_area_count,
        .initial_area = cfg->initial_view_area,
    };
    return display(&dd);
}

/* CarPlayClusterDisplay.config, without the BYD-specific scaling and safe-area
 * insets: no input, 30 fps, and the Maps cluster view as its content. */
static struct ap_pl *cluster_display(const struct airplay_config *cfg)
{
    struct display_desc dd = {
        .uuid = AP_ALT_UUID,
        .type = AIRPLAY_STREAM_ALT_SCREEN,
        .w = cfg->cluster_width_px,
        .h = cfg->cluster_height_px,
        .width_mm = cfg->cluster_width_mm > 0 ? cfg->cluster_width_mm : 292,
        .height_mm = cfg->cluster_height_mm,
        .fps = 30,
        .initial_url = cfg->cluster_url,
    };
    return display(&dd);
}

struct ap_pl *ap_info_build(const struct airplay_server *server)
{
    const struct airplay_config *cfg = &server->cfg;
    uint8_t touch[128];
    size_t touch_len = touch_descriptor(touch, cfg->width_px, cfg->height_px);

    struct ap_pl *info = ap_pl_dict();
    ap_pl_set(info, "sourceVersion", ap_pl_str(cfg->source_version));
    ap_pl_set(info, "features", ap_pl_uint(ap_info_features(cfg)));
    ap_pl_set(info, "statusFlags", ap_pl_uint(4));
    ap_pl_set(info, "model", ap_pl_str(cfg->model));
    ap_pl_set(info, "manufacturer", ap_pl_str(cfg->manufacturer));
    ap_pl_set(info, "deviceID", ap_pl_str(server->device_id));
    struct ap_pl *bt = ap_pl_array();
    ap_pl_append(bt, ap_pl_str(server->bt_address));
    ap_pl_set(info, "bluetoothIDs", bt);
    ap_pl_set(info, "name", ap_pl_str(cfg->name));
    ap_pl_set(info, "rightHandDrive", ap_pl_bool(cfg->right_hand_drive));
    ap_pl_set(info, "keepAliveLowPower", ap_pl_bool(false));
    ap_pl_set(info, "keepAliveSendStatsAsBody", ap_pl_bool(false));
    ap_pl_set(info, "modes", modes());
    ap_pl_set(info, "audioLatencies", audio_latencies(cfg->media_output_latency_us));
    ap_pl_set(info, "audioFormats",
              audio_formats(cfg->entertainment_sample_rate, cfg->microphone, cfg->main_buffered,
                            cfg->main_high_aac, cfg->voice_opus));
    struct ap_pl *extended = ap_pl_array();
    ap_pl_append(extended, ap_pl_str("vocoderInfo"));
    ap_pl_append(extended, ap_pl_str("enhancedRequestCarUI"));
    ap_pl_set(info, "extendedFeatures", extended);
    struct ap_pl *displays = ap_pl_array();
    ap_pl_append(displays, main_display(cfg));
    if (cfg->cluster_width_px > 0 && cfg->cluster_height_px > 0)
        ap_pl_append(displays, cluster_display(cfg));
    ap_pl_set(info, "displays", displays);
    struct ap_pl *hid = ap_pl_array();
    if (!cfg->knob_primary)
        ap_pl_append(hid, hid_device(AP_HID_TOUCH, "xcertplay Touchscreen", touch, touch_len));
    size_t knob_len;
    const uint8_t *knob = ap_knob_descriptor(&knob_len);
    ap_pl_append(hid, hid_device(AP_HID_KNOB, "xcertplay Knob", knob, knob_len));
    ap_pl_append(hid, hid_device(AP_HID_MEDIA, "xcertplay Media", MEDIA_DESCRIPTOR,
                                 sizeof(MEDIA_DESCRIPTOR)));
    ap_pl_append(hid, hid_device(AP_HID_TELEPHONY, "xcertplay Telephony", TELEPHONY_DESCRIPTOR,
                                 sizeof(TELEPHONY_DESCRIPTOR)));
    ap_pl_set(info, "hidDevices", hid);
    if (cfg->hevc)
        ap_pl_set(info, "hevcInfo", ap_pl_dict());
    if (cfg->main_buffered)
        ap_pl_set(info, "mainBufferedInfo", ap_pl_dict());
    if (cfg->oem_icon_count > 0) {
        struct ap_pl *icons = ap_pl_array();
        for (int i = 0; i < cfg->oem_icon_count && i < AIRPLAY_MAX_OEM_ICONS; i++) {
            const struct airplay_oem_icon *ic = &cfg->oem_icons[i];
            if (!ic->data || ic->len == 0 || ic->width_px <= 0 || ic->height_px <= 0)
                continue;
            struct ap_pl *d = ap_pl_dict();
            ap_pl_set(d, "widthPixels", ap_pl_uint((uint64_t)ic->width_px));
            ap_pl_set(d, "heightPixels", ap_pl_uint((uint64_t)ic->height_px));
            ap_pl_set(d, "prerendered", ap_pl_bool(ic->prerendered));
            ap_pl_set(d, "imageData", ap_pl_data(ic->data, ic->len));
            ap_pl_append(icons, d);
        }
        if (icons->count > 0) {
            ap_pl_set(info, "oemIcons", icons);
            ap_pl_set(info, "oemIconLabel",
                      ap_pl_str(cfg->oem_icon_label && *cfg->oem_icon_label ? cfg->oem_icon_label
                                                                            : "Car"));
            ap_pl_set(info, "oemIconVisible", ap_pl_bool(true));
        } else {
            ap_pl_free(icons);
        }
    }
    return info;
}
