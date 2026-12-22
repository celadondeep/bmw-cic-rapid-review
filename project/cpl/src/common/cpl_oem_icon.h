/* CarPlay OEM exit icon loader: reads square PNG icons (and optional label.txt)
 * from a directory (CPL_ICONS_DIR on the CIC) so AirPlay GET /info can advertise
 * oemIcons, oemIconLabel, and oemIconVisible.
 *
 * Each PNG's IHDR chunk gives its pixel dimensions and alpha channel:
 *   - PNG with alpha (color type 4/6, or tRNS chunk) -> prerendered = false (mask icon)
 *   - Opaque PNG (no alpha)                          -> prerendered = true  (full-bleed)
 * Invalid, non-square, oversized, or duplicate-size PNGs are skipped with a warning log. */
#ifndef CPL_OEM_ICON_H
#define CPL_OEM_ICON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cpl_name.h"

#define CPL_OEM_ICON_MAX       8
#define CPL_OEM_ICON_MAX_BYTES (128u * 1024u)
#define CPL_OEM_ICON_MIN_PX    32
#define CPL_OEM_ICON_MAX_PX    512
#define CPL_OEM_LABEL_DEFAULT  "BMW"

struct cpl_oem_icon {
    int width_px;
    int height_px;
    bool prerendered;
    uint8_t *data;
    size_t len;
};

struct cpl_oem_icon_set {
    struct cpl_oem_icon icons[CPL_OEM_ICON_MAX];
    int count;
    char label[CPL_NAME_MAX];
};

/* Parses PNG header and checks CarPlay OEM icon rules (square, CPL_OEM_ICON_MIN_PX..MAX_PX,
 * valid PNG color type/bit depth, detects alpha channel or tRNS chunk). Returns 0 on success
 * and sets *width, *height, *prerendered; returns -1 on error and writes a reason to *err. */
int cpl_oem_icon_parse_png(const uint8_t *data, size_t len, int *width, int *height,
                           bool *prerendered, const char **err);

/* Scans dir for *.png (case-insensitive, skipping hidden .* files) and optional label.txt.
 * Loaded icons are sorted by width_px ascending. Returns the number of valid icons loaded
 * (>= 0), or -1 if dir could not be opened for a reason other than ENOENT. Always initializes
 * out; caller must release with cpl_oem_icon_free(). */
int cpl_oem_icon_load_dir(const char *dir, const char *default_label,
                          struct cpl_oem_icon_set *out);

void cpl_oem_icon_free(struct cpl_oem_icon_set *set);

#endif
