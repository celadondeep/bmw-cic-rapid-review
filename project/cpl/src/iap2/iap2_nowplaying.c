/* 0x5001 NowPlayingUpdate: see iap2_meta.h. The ids are the ones
 * iap2_build_subscription asks for in 0x5000. */
#include "iap2_meta.h"

#include <string.h>

#include "iap2_wire.h"

/* MediaItemAttributes (group 0). */
enum {
    MEDIA_TITLE = 1,
    MEDIA_DURATION_MS = 4,
    MEDIA_ALBUM = 6,
    MEDIA_ARTIST = 12,
    MEDIA_ARTWORK_ID = 26,
    MEDIA_LAST_KNOWN = 27, /* 0..27 are defined; the others are not subscribed */
};
/* PlaybackAttributes (group 1). */
enum {
    PLAYBACK_STATUS = 0,
    PLAYBACK_ELAPSED_MS = 1,
    PLAYBACK_APP_NAME = 7,
    PLAYBACK_LAST_KNOWN = 17,
};

static uint32_t rd32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

int iap2_meta_set_string(char *dst, size_t size, const uint8_t *data, size_t len, int *changed)
{
    int rc = 0;
    size_t text = len ? len - 1 : 0; /* bytes before the NUL */
    if (len == 0) {
        data = (const uint8_t *)"";
    } else if (data[len - 1] != 0 || memchr(data, 0, len - 1)) {
        data = (const uint8_t *)"";
        text = 0;
        rc = -1;
    } else if (len > size) {
        /* Valid but longer than the field: keep what fits, without cutting
         * a UTF-8 sequence (data[text] is the first byte left out; while it
         * continues a sequence, that sequence's start goes too). */
        text = size - 1;
        while (text > 0 && (data[text] & 0xC0) == 0x80)
            text--;
        rc = 1;
    }
    if (strncmp(dst, (const char *)data, text) != 0 || dst[text] != '\0') {
        memcpy(dst, data, text);
        dst[text] = '\0';
        *changed = 1;
    }
    return rc;
}

/* `rc`: what a setter returned, -1 refused, 1 a string cut to fit. */
static void note(struct iap2_meta_report *r, uint16_t id, int rc)
{
    if (rc < 0) {
        r->refused++;
        r->refused_id = id;
    } else if (rc > 0) {
        r->truncated++;
    }
}

static void unknown(struct iap2_meta_report *r, uint16_t id, size_t len)
{
    r->unknown++;
    r->unknown_id = id;
    r->unknown_len = (uint16_t)(len > 0xFFFF ? 0xFFFF : len);
}

uint32_t iap2_now_playing_position(const struct cpl_now_playing *np, uint32_t now_ms)
{
    uint32_t pos = np->elapsed_ms;
    if (np->state == CPL_PLAY_PLAYING)
        pos += now_ms - np->elapsed_stamp_ms;
    if (np->duration_ms && pos > np->duration_ms)
        pos = np->duration_ms;
    return pos;
}

static int valid_groups(const uint8_t *body, size_t len)
{
    size_t off = 0;
    struct iap2_param p;
    int rc;
    if (iap2_params_validate(body, len) != 0)
        return 0;
    while ((rc = iap2_param_next(body, len, &off, &p)) == 1)
        if ((p.id == 0 || p.id == 1) && iap2_params_validate(p.data, p.len) != 0)
            return 0;
    return rc == 0;
}

static void merge_media(struct cpl_now_playing *np, const struct iap2_param *group,
                        struct iap2_meta_report *r)
{
    size_t off = 0;
    struct iap2_param p;
    while (iap2_param_next(group->data, group->len, &off, &p) == 1) {
        int changed = 0, bad = 0;
        switch (p.id) {
        case MEDIA_TITLE:
            bad = iap2_meta_set_string(np->title, sizeof(np->title), p.data, p.len, &changed);
            break;
        case MEDIA_ALBUM:
            bad = iap2_meta_set_string(np->album, sizeof(np->album), p.data, p.len, &changed);
            break;
        case MEDIA_ARTIST:
            bad = iap2_meta_set_string(np->artist, sizeof(np->artist), p.data, p.len, &changed);
            break;
        case MEDIA_DURATION_MS:
            if (p.len != 4) {
                bad = -1;
            } else if (np->duration_ms != rd32(p.data)) {
                np->duration_ms = rd32(p.data);
                changed = 1;
            }
            break;
        case MEDIA_ARTWORK_ID:
            if (p.len != 1) {
                bad = -1;
            } else if (np->artwork_id != p.data[0]) {
                np->artwork_id = p.data[0];
                changed = 1;
            }
            break;
        default:
            if (p.id > MEDIA_LAST_KNOWN)
                unknown(r, p.id, p.len);
            break;
        }
        note(r, p.id, bad);
        if (changed && p.id < 32)
            r->changed |= 1u << p.id;
    }
}

static void merge_playback(struct cpl_now_playing *np, const struct iap2_param *group,
                           uint32_t now_ms, struct iap2_meta_report *r)
{
    size_t off = 0;
    struct iap2_param p;
    int elapsed_sent = 0;
    while (iap2_param_next(group->data, group->len, &off, &p) == 1)
        if (p.id == PLAYBACK_ELAPSED_MS && p.len == 4)
            elapsed_sent = 1;

    off = 0;
    while (iap2_param_next(group->data, group->len, &off, &p) == 1) {
        int changed = 0, bad = 0;
        switch (p.id) {
        case PLAYBACK_STATUS:
            if (p.len != 1 || p.data[0] > CPL_PLAY_SEEK_BACKWARD) {
                bad = -1;
            } else if (np->state != p.data[0]) {
                /* Without a new position, carry the running one over so a
                 * pause stops the clock where it was. */
                if (!elapsed_sent) {
                    np->elapsed_ms = iap2_now_playing_position(np, now_ms);
                    np->elapsed_stamp_ms = now_ms;
                }
                np->state = p.data[0];
                changed = 1;
            }
            break;
        case PLAYBACK_ELAPSED_MS:
            if (p.len != 4) {
                bad = -1;
            } else {
                np->elapsed_ms = rd32(p.data);
                np->elapsed_stamp_ms = now_ms;
                changed = 1;
            }
            break;
        case PLAYBACK_APP_NAME:
            bad = iap2_meta_set_string(np->app, sizeof(np->app), p.data, p.len, &changed);
            break;
        default:
            if (p.id > PLAYBACK_LAST_KNOWN)
                unknown(r, (uint16_t)(0x100 | p.id), p.len);
            break;
        }
        note(r, (uint16_t)(0x100 | p.id), bad);
        if (changed && p.id < 32)
            r->changed_playback |= 1u << p.id;
    }
}

int iap2_now_playing_merge(struct cpl_now_playing *np, const uint8_t *body, size_t len,
                           uint32_t now_ms, struct iap2_meta_report *r)
{
    size_t off = 0;
    struct iap2_param p;
    int was_valid = np->valid;
    if (!valid_groups(body, len))
        return -1;
    np->valid = 1;
    while (iap2_param_next(body, len, &off, &p) == 1) {
        if (p.id == 0)
            merge_media(np, &p, r);
        else if (p.id == 1)
            merge_playback(np, &p, now_ms, r);
        else
            unknown(r, (uint16_t)(0x200 | p.id), p.len);
    }
    return (!was_valid || r->changed || r->changed_playback) ? 1 : 0;
}
