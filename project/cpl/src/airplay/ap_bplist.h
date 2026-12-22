/*
 * Binary property list ("bplist00") values and codec, mirroring DiPlay's
 * BplistCodec: every RTSP body except pairing TLVs and /auth-setup is one.
 */
#ifndef AP_BPLIST_H
#define AP_BPLIST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum ap_pl_type {
    AP_PL_NULL,
    AP_PL_BOOL,
    AP_PL_INT,    /* u holds the raw 64 bits; DiPlay treats wire integers as unsigned */
    AP_PL_REAL,
    AP_PL_DATE,   /* real = seconds since 2001-01-01, as on the wire */
    AP_PL_DATA,
    AP_PL_STRING, /* UTF-8, NUL terminated */
    AP_PL_ARRAY,
    AP_PL_DICT,
};

struct ap_pl {
    enum ap_pl_type type;
    bool b;
    uint64_t u;
    double real;
    uint8_t *data; /* AP_PL_DATA bytes or AP_PL_STRING text */
    size_t len;
    struct ap_pl **items; /* array elements or dict values, in insertion order */
    char **keys;          /* dict keys, parallel to items */
    size_t count, cap;
};

/* Constructors return NULL only when out of memory. Containers own what is put
 * in them; a NULL child (failed allocation) is tolerated and skipped. */
struct ap_pl *ap_pl_bool(bool v);
struct ap_pl *ap_pl_uint(uint64_t v);
/* Negative values become a real, exactly as DiPlay's encoder writes them. */
struct ap_pl *ap_pl_int(int64_t v);
struct ap_pl *ap_pl_real(double v);
struct ap_pl *ap_pl_str(const char *utf8);
struct ap_pl *ap_pl_data(const uint8_t *data, size_t len);
struct ap_pl *ap_pl_array(void);
struct ap_pl *ap_pl_dict(void);
void ap_pl_append(struct ap_pl *array, struct ap_pl *item);
/* Replaces an existing key in place, like LinkedHashMap.put. */
void ap_pl_set(struct ap_pl *dict, const char *key, struct ap_pl *value);
void ap_pl_free(struct ap_pl *pl);

/* Lookups tolerate NULL and wrong types by returning NULL / false / fallback. */
const struct ap_pl *ap_pl_get(const struct ap_pl *dict, const char *key);
const char *ap_pl_get_str(const struct ap_pl *dict, const char *key);
bool ap_pl_get_uint(const struct ap_pl *dict, const char *key, uint64_t *out);
/* Any number (integer or real) as a double. */
bool ap_pl_number(const struct ap_pl *pl, double *out);

/* Encodes into a malloc'd buffer. Returns 0, or -1 on failure. */
int ap_bplist_encode(const struct ap_pl *root, uint8_t **out, size_t *out_len);
/* Returns NULL if the buffer is not a well-formed bplist00. */
struct ap_pl *ap_bplist_decode(const uint8_t *buf, size_t len);

/* Renders a value as compact JSON-like text for logs: names, MAC addresses and
 * UUIDs as "-" and data as its length. Returns a malloc'd string, never NULL unless out of memory. */
char *ap_pl_dump(const struct ap_pl *pl);

#endif
