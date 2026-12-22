/*
 * Parser for the metadata the phone sends after StartNowPlayingUpdates:
 * 0x5001 NowPlayingUpdate (iap2_nowplaying.c). It merges a message into the
 * struct of cic/cpl_meta.h and does no I/O, no logging and no locking;
 * cpl_meta.c does that.
 *
 * Every message only carries what changed, so the parser merges into the
 * state it is given. A message whose parameter list (or a group in it) is
 * malformed changes nothing. Inside a well-formed one, a parameter of the
 * wrong size or a string that is not NUL-terminated (or has a NUL inside) is
 * refused: a string field becomes "", a number keeps its value. A valid
 * string longer than its field is cut to fit at a UTF-8 character boundary.
 * Parameters the parser does not know are skipped.
 */
#ifndef IAP2_META_H
#define IAP2_META_H

#include <stddef.h>
#include <stdint.h>

#include "cic/cpl_meta.h"

/* What one call did, for the log. */
struct iap2_meta_report {
    /* Bit n: MediaItemAttributes parameter n changed a field. */
    uint32_t changed;
    /* Bit n: PlaybackAttributes parameter n changed a field (now playing). */
    uint32_t changed_playback;
    unsigned refused;        /* parameters refused (wrong size, string without its NUL or with one inside) */
    unsigned truncated;      /* strings longer than their field, cut to fit */
    uint16_t refused_id;     /* the last one, (group << 8) | id */
    unsigned unknown;        /* parameters skipped as unknown */
    uint16_t unknown_id;     /* the last one, encoded as refused_id */
    uint16_t unknown_len;    /* its payload length */
};

/* 0x5001 into *np. `now_ms` stamps a new elapsed time. Returns 1 if a field
 * changed, 0 if not, -1 if the body is malformed (np unchanged). Sets
 * np->valid. */
int iap2_now_playing_merge(struct cpl_now_playing *np, const uint8_t *body, size_t len,
                           uint32_t now_ms, struct iap2_meta_report *report);

/* The current position of a track: see cpl_meta_position_ms. */
uint32_t iap2_now_playing_position(const struct cpl_now_playing *np, uint32_t now_ms);

/* Copies a string parameter into dst[size]; sets *changed if dst changed.
 * Returns 0; 1 if it was longer than the field and cut at a UTF-8 character
 * boundary; -1 if refused (no NUL at the end, or a NUL inside): dst is then
 * "". A zero-length parameter is "". */
int iap2_meta_set_string(char *dst, size_t size, const uint8_t *data, size_t len, int *changed);

#endif
