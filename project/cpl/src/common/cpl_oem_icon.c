#include "cpl_oem_icon.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "cp_log.h"

#define TAG "oem_icon"

static uint32_t rd_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static bool has_png_ext(const char *name)
{
    size_t n = strlen(name);
    if (n < 5 || name[0] == '.')
        return false;
    return name[n - 4] == '.' &&
           tolower((unsigned char)name[n - 3]) == 'p' &&
           tolower((unsigned char)name[n - 2]) == 'n' &&
           tolower((unsigned char)name[n - 1]) == 'g';
}

int cpl_oem_icon_parse_png(const uint8_t *data, size_t len, int *width, int *height,
                           bool *prerendered, const char **err)
{
    static const uint8_t sig[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
    if (err)
        *err = NULL;
    if (!data || len < 33) {
        if (err)
            *err = "file shorter than PNG header";
        return -1;
    }
    if (len > CPL_OEM_ICON_MAX_BYTES) {
        if (err)
            *err = "file exceeds max OEM icon size";
        return -1;
    }
    if (memcmp(data, sig, 8) != 0) {
        if (err)
            *err = "bad PNG signature";
        return -1;
    }
    if (rd_be32(data + 8) != 13 || memcmp(data + 12, "IHDR", 4) != 0) {
        if (err)
            *err = "missing or malformed IHDR chunk";
        return -1;
    }

    uint32_t w = rd_be32(data + 16);
    uint32_t h = rd_be32(data + 20);
    uint8_t bit_depth = data[24];
    uint8_t color_type = data[25];

    if (w < CPL_OEM_ICON_MIN_PX || w > CPL_OEM_ICON_MAX_PX ||
        h < CPL_OEM_ICON_MIN_PX || h > CPL_OEM_ICON_MAX_PX) {
        if (err)
            *err = "dimensions out of range (want 32..512 px)";
        return -1;
    }
    if (w != h) {
        if (err)
            *err = "icon is not square";
        return -1;
    }
    if (bit_depth != 1 && bit_depth != 2 && bit_depth != 4 && bit_depth != 8 && bit_depth != 16) {
        if (err)
            *err = "invalid PNG bit depth";
        return -1;
    }
    if (color_type != 0 && color_type != 2 && color_type != 3 &&
        color_type != 4 && color_type != 6) {
        if (err)
            *err = "invalid PNG color type";
        return -1;
    }

    bool has_alpha = (color_type == 4 || color_type == 6);
    bool saw_iend = false;

    /* Walk PNG chunks to verify framing and detect tRNS (transparency on palette/RGB/gray). */
    size_t pos = 8;
    while (pos + 12 <= len) {
        uint32_t clen = rd_be32(data + pos);
        const uint8_t *ctype = data + pos + 4;
        if (clen > len - pos - 12) {
            if (err)
                *err = "truncated PNG chunk";
            return -1;
        }
        if (memcmp(ctype, "tRNS", 4) == 0 && clen > 0)
            has_alpha = true;
        if (memcmp(ctype, "IEND", 4) == 0) {
            saw_iend = true;
            break;
        }
        pos += 12u + (size_t)clen;
    }
    if (!saw_iend) {
        if (err)
            *err = "missing IEND chunk";
        return -1;
    }

    if (width)
        *width = (int)w;
    if (height)
        *height = (int)h;
    if (prerendered)
        *prerendered = !has_alpha;
    return 0;
}

static uint8_t *read_file_bounded(const char *path, size_t max_bytes, size_t *out_len,
                                  const char **err)
{
    struct stat st;
    if (stat(path, &st) != 0) {
        if (err)
            *err = "stat failed";
        return NULL;
    }
    if (!S_ISREG(st.st_mode)) {
        if (err)
            *err = "not a regular file";
        return NULL;
    }
    if (st.st_size <= 0 || (uint64_t)st.st_size > (uint64_t)max_bytes) {
        if (err)
            *err = st.st_size <= 0 ? "empty file" : "file exceeds max OEM icon size";
        return NULL;
    }

    size_t want = (size_t)st.st_size;
    FILE *f = fopen(path, "rb");
    if (!f) {
        if (err)
            *err = "fopen failed";
        return NULL;
    }
    uint8_t *buf = malloc(want);
    if (!buf) {
        fclose(f);
        if (err)
            *err = "out of memory";
        return NULL;
    }
    size_t got = fread(buf, 1, want, f);
    int extra = fgetc(f);
    fclose(f);
    if (got != want || extra != EOF) {
        free(buf);
        if (err)
            *err = "file size changed or short read";
        return NULL;
    }
    *out_len = got;
    return buf;
}

static void sort_icons_by_width(struct cpl_oem_icon_set *set)
{
    for (int i = 1; i < set->count; i++) {
        struct cpl_oem_icon key = set->icons[i];
        int j = i - 1;
        while (j >= 0 && set->icons[j].width_px > key.width_px) {
            set->icons[j + 1] = set->icons[j];
            j--;
        }
        set->icons[j + 1] = key;
    }
}

static int cmp_str_ptr(const void *a, const void *b)
{
    const char *sa = *(const char *const *)a;
    const char *sb = *(const char *const *)b;
    return strcmp(sa, sb);
}

int cpl_oem_icon_load_dir(const char *dir, const char *default_label,
                          struct cpl_oem_icon_set *out)
{
    if (!out)
        return -1;
    memset(out, 0, sizeof(*out));
    const char *fallback = (default_label && *default_label) ? default_label : CPL_OEM_LABEL_DEFAULT;

    if (!dir || !*dir) {
        strncpy(out->label, fallback, sizeof(out->label) - 1);
        return 0;
    }

    char label_path[512];
    int ln = snprintf(label_path, sizeof(label_path), "%s/label.txt", dir);
    if (ln > 0 && (size_t)ln < sizeof(label_path))
        cpl_name_read(label_path, fallback, out->label, sizeof(out->label));
    else
        strncpy(out->label, fallback, sizeof(out->label) - 1);

    DIR *d = opendir(dir);
    if (!d) {
        if (errno == ENOENT) {
            LOGI(TAG, "no icon directory %s: OEM exit icon not offered", dir);
            return 0;
        }
        LOGW(TAG, "[cpl.oem_icon.opendir] opendir(%s) failed: %s", dir, strerror(errno));
        return -1;
    }

    /* Collect and sort filenames so duplicate-dimension selection is deterministic. */
    char **names = NULL;
    size_t nnames = 0, cap = 0;
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (!has_png_ext(de->d_name))
            continue;
        if (nnames == cap) {
            size_t ncap = cap ? cap * 2 : 16;
            char **grown = realloc(names, ncap * sizeof(*names));
            if (!grown) {
                LOGW(TAG, "[cpl.oem_icon.oom] out of memory listing %s", dir);
                break;
            }
            names = grown;
            cap = ncap;
        }
        char *copy = strdup(de->d_name);
        if (!copy)
            break;
        names[nnames++] = copy;
    }
    closedir(d);

    if (nnames > 1)
        qsort(names, nnames, sizeof(*names), cmp_str_ptr);

    for (size_t i = 0; i < nnames; i++) {
        char path[512];
        int pn = snprintf(path, sizeof(path), "%s/%s", dir, names[i]);
        if (pn <= 0 || (size_t)pn >= sizeof(path)) {
            LOGW(TAG, "[cpl.oem_icon.path] skipping %s: path too long", names[i]);
            continue;
        }
        const char *err = NULL;
        size_t len = 0;
        uint8_t *buf = read_file_bounded(path, CPL_OEM_ICON_MAX_BYTES, &len, &err);
        if (!buf) {
            LOGW(TAG, "[cpl.oem_icon.read] skipping %s: %s", path, err ? err : "read failed");
            continue;
        }
        int w = 0, h = 0;
        bool prerendered = true;
        if (cpl_oem_icon_parse_png(buf, len, &w, &h, &prerendered, &err) != 0) {
            LOGW(TAG, "[cpl.oem_icon.bad_png] skipping %s: %s", path, err ? err : "invalid PNG");
            free(buf);
            continue;
        }
        bool dup = false;
        for (int j = 0; j < out->count; j++) {
            if (out->icons[j].width_px == w && out->icons[j].height_px == h) {
                dup = true;
                break;
            }
        }
        if (dup) {
            LOGW(TAG, "[cpl.oem_icon.dup] skipping %s: duplicate %dx%d icon", path, w, h);
            free(buf);
            continue;
        }
        if (out->count >= CPL_OEM_ICON_MAX) {
            LOGW(TAG, "[cpl.oem_icon.limit] skipping %s: already loaded %d icons", path,
                 CPL_OEM_ICON_MAX);
            free(buf);
            continue;
        }
        out->icons[out->count].width_px = w;
        out->icons[out->count].height_px = h;
        out->icons[out->count].prerendered = prerendered;
        out->icons[out->count].data = buf;
        out->icons[out->count].len = len;
        out->count++;
        LOGI(TAG, "loaded %s (%dx%d, %zu bytes, %s)", names[i], w, h, len,
             prerendered ? "full-bleed" : "mask");
    }

    for (size_t i = 0; i < nnames; i++)
        free(names[i]);
    free(names);

    sort_icons_by_width(out);
    if (out->count == 0)
        LOGI(TAG, "no valid PNG icons in %s: OEM exit icon not offered", dir);
    else
        LOGI(TAG, "offering %d OEM exit icon(s) with label \"%s\"", out->count, out->label);
    return out->count;
}

void cpl_oem_icon_free(struct cpl_oem_icon_set *set)
{
    if (!set)
        return;
    for (int i = 0; i < set->count && i < CPL_OEM_ICON_MAX; i++)
        free(set->icons[i].data);
    memset(set, 0, sizeof(*set));
}
