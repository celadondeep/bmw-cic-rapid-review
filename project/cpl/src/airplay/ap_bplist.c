#include "ap_bplist.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define MAX_DEPTH 32

static struct ap_pl *node(enum ap_pl_type type)
{
    struct ap_pl *pl = calloc(1, sizeof(*pl));
    if (pl)
        pl->type = type;
    return pl;
}

struct ap_pl *ap_pl_bool(bool v)
{
    struct ap_pl *pl = node(AP_PL_BOOL);
    if (pl)
        pl->b = v;
    return pl;
}

struct ap_pl *ap_pl_uint(uint64_t v)
{
    struct ap_pl *pl = node(AP_PL_INT);
    if (pl)
        pl->u = v;
    return pl;
}

struct ap_pl *ap_pl_int(int64_t v)
{
    return v < 0 ? ap_pl_real((double)v) : ap_pl_uint((uint64_t)v);
}

struct ap_pl *ap_pl_real(double v)
{
    struct ap_pl *pl = node(AP_PL_REAL);
    if (pl)
        pl->real = v;
    return pl;
}

static struct ap_pl *bytes_node(enum ap_pl_type type, const uint8_t *data, size_t len)
{
    struct ap_pl *pl = node(type);
    if (!pl)
        return NULL;
    pl->data = malloc(len + 1);
    if (!pl->data) {
        free(pl);
        return NULL;
    }
    if (len)
        memcpy(pl->data, data, len);
    pl->data[len] = 0;
    pl->len = len;
    return pl;
}

struct ap_pl *ap_pl_str(const char *utf8)
{
    if (!utf8)
        utf8 = "";
    return bytes_node(AP_PL_STRING, (const uint8_t *)utf8, strlen(utf8));
}

struct ap_pl *ap_pl_data(const uint8_t *data, size_t len)
{
    return bytes_node(AP_PL_DATA, data, len);
}

struct ap_pl *ap_pl_array(void)
{
    return node(AP_PL_ARRAY);
}

struct ap_pl *ap_pl_dict(void)
{
    return node(AP_PL_DICT);
}

static int grow(struct ap_pl *c)
{
    if (c->count < c->cap)
        return 0;
    size_t cap = c->cap ? c->cap * 2 : 8;
    struct ap_pl **items = realloc(c->items, cap * sizeof(*items));
    if (!items)
        return -1;
    c->items = items;
    if (c->type == AP_PL_DICT) {
        char **keys = realloc(c->keys, cap * sizeof(*keys));
        if (!keys)
            return -1;
        c->keys = keys;
    }
    c->cap = cap;
    return 0;
}

void ap_pl_append(struct ap_pl *array, struct ap_pl *item)
{
    if (!array || array->type != AP_PL_ARRAY || !item || grow(array) != 0) {
        ap_pl_free(item);
        return;
    }
    array->items[array->count++] = item;
}

void ap_pl_set(struct ap_pl *dict, const char *key, struct ap_pl *value)
{
    if (!dict || dict->type != AP_PL_DICT || !value || !key) {
        ap_pl_free(value);
        return;
    }
    for (size_t i = 0; i < dict->count; i++) {
        if (strcmp(dict->keys[i], key) == 0) {
            ap_pl_free(dict->items[i]);
            dict->items[i] = value;
            return;
        }
    }
    char *copy = strdup(key);
    if (!copy || grow(dict) != 0) {
        free(copy);
        ap_pl_free(value);
        return;
    }
    dict->keys[dict->count] = copy;
    dict->items[dict->count++] = value;
}

void ap_pl_free(struct ap_pl *pl)
{
    if (!pl)
        return;
    for (size_t i = 0; i < pl->count; i++) {
        ap_pl_free(pl->items[i]);
        if (pl->keys)
            free(pl->keys[i]);
    }
    free(pl->items);
    free(pl->keys);
    free(pl->data);
    free(pl);
}

const struct ap_pl *ap_pl_get(const struct ap_pl *dict, const char *key)
{
    if (!dict || dict->type != AP_PL_DICT)
        return NULL;
    for (size_t i = 0; i < dict->count; i++)
        if (strcmp(dict->keys[i], key) == 0)
            return dict->items[i];
    return NULL;
}

const char *ap_pl_get_str(const struct ap_pl *dict, const char *key)
{
    const struct ap_pl *v = ap_pl_get(dict, key);
    return v && v->type == AP_PL_STRING ? (const char *)v->data : NULL;
}

bool ap_pl_get_uint(const struct ap_pl *dict, const char *key, uint64_t *out)
{
    const struct ap_pl *v = ap_pl_get(dict, key);
    if (!v)
        return false;
    if (v->type == AP_PL_INT) {
        *out = v->u;
        return true;
    }
    /* Java's Number.longValue() also accepts reals. */
    if (v->type == AP_PL_REAL) {
        *out = (uint64_t)(int64_t)v->real;
        return true;
    }
    return false;
}

bool ap_pl_number(const struct ap_pl *pl, double *out)
{
    if (pl && pl->type == AP_PL_INT) {
        *out = (double)(int64_t)pl->u;
        return true;
    }
    if (pl && pl->type == AP_PL_REAL) {
        *out = pl->real;
        return true;
    }
    return false;
}

/* ---- growable output buffer ---- */

struct out {
    uint8_t *buf;
    size_t len, cap;
    bool failed;
};

static void out_put(struct out *o, const void *data, size_t len)
{
    if (o->failed)
        return;
    if (o->len + len > o->cap) {
        size_t cap = o->cap ? o->cap : 256;
        while (cap < o->len + len)
            cap *= 2;
        uint8_t *buf = realloc(o->buf, cap);
        if (!buf) {
            o->failed = true;
            return;
        }
        o->buf = buf;
        o->cap = cap;
    }
    if (len)
        memcpy(o->buf + o->len, data, len);
    o->len += len;
}

static void out_be(struct out *o, uint64_t value, int size)
{
    uint8_t tmp[8];
    for (int i = size - 1; i >= 0; i--) {
        tmp[i] = (uint8_t)value;
        value >>= 8;
    }
    out_put(o, tmp, (size_t)size);
}

/* ---- encoder ---- */

/*
 * Object numbering follows BplistCodec.encode$add: a container takes the next
 * index, then (for a dictionary) all of its keys, then all of its values, each
 * recursively. Nothing is deduplicated. The phone does not care about the
 * order, but matching it keeps our output byte-comparable with DiPlay's.
 */
struct enc_obj {
    const struct ap_pl *pl; /* NULL for a dictionary key */
    const char *key;
    size_t *refs;
    size_t nrefs;
};

struct enc {
    struct enc_obj *objs;
    size_t count, cap;
    bool failed;
};

static size_t enc_reserve(struct enc *e)
{
    if (e->count == e->cap) {
        size_t cap = e->cap ? e->cap * 2 : 64;
        struct enc_obj *objs = realloc(e->objs, cap * sizeof(*objs));
        if (!objs) {
            e->failed = true;
            return 0;
        }
        e->objs = objs;
        e->cap = cap;
    }
    memset(&e->objs[e->count], 0, sizeof(e->objs[0]));
    return e->count++;
}

static size_t enc_add(struct enc *e, const struct ap_pl *pl, int depth)
{
    size_t index = enc_reserve(e);
    if (e->failed || depth > MAX_DEPTH) {
        e->failed = true;
        return 0;
    }
    e->objs[index].pl = pl;
    if (pl->type != AP_PL_ARRAY && pl->type != AP_PL_DICT)
        return index;

    size_t nrefs = pl->type == AP_PL_DICT ? pl->count * 2 : pl->count;
    size_t *refs = calloc(nrefs ? nrefs : 1, sizeof(*refs));
    if (!refs) {
        e->failed = true;
        return 0;
    }
    size_t n = 0;
    if (pl->type == AP_PL_DICT) {
        for (size_t i = 0; i < pl->count && !e->failed; i++) {
            size_t k = enc_reserve(e);
            if (!e->failed)
                e->objs[k].key = pl->keys[i];
            refs[n++] = k;
        }
    }
    for (size_t i = 0; i < pl->count && !e->failed; i++)
        refs[n++] = enc_add(e, pl->items[i], depth + 1);
    /* objs may have been reallocated by the recursion. */
    e->objs[index].refs = refs;
    e->objs[index].nrefs = nrefs;
    return index;
}

static void put_marker(struct out *o, int type, size_t count)
{
    if (count < 15) {
        uint8_t m = (uint8_t)((type << 4) | (int)count);
        out_put(o, &m, 1);
        return;
    }
    int size = count > 65535 ? 4 : count > 255 ? 2 : 1;
    uint8_t head[2] = {(uint8_t)((type << 4) | 15), (uint8_t)(0x10 | (size == 2 ? 1 : size == 4 ? 2 : 0))};
    out_put(o, head, 2);
    out_be(o, count, size);
}

static bool is_ascii(const char *s)
{
    for (; *s; s++)
        if ((unsigned char)*s > 127)
            return false;
    return true;
}

/* Decodes one UTF-8 sequence; malformed input yields U+FFFD and consumes a byte. */
static uint32_t utf8_next(const unsigned char **p)
{
    const unsigned char *s = *p;
    uint32_t c = s[0];
    int extra = c < 0x80 ? 0 : (c & 0xE0) == 0xC0 ? 1 : (c & 0xF0) == 0xE0 ? 2 : (c & 0xF8) == 0xF0 ? 3 : -1;
    if (extra < 0) {
        *p = s + 1;
        return 0xFFFD;
    }
    if (extra > 0)
        c &= 0x3F >> extra;
    for (int i = 1; i <= extra; i++) {
        if ((s[i] & 0xC0) != 0x80) {
            *p = s + 1;
            return 0xFFFD;
        }
        c = (c << 6) | (s[i] & 0x3F);
    }
    *p = s + extra + 1;
    return c;
}

static void put_string(struct out *o, const char *s)
{
    if (is_ascii(s)) {
        size_t len = strlen(s);
        put_marker(o, 5, len);
        out_put(o, s, len);
        return;
    }
    /* Type 6 counts UTF-16 code units, so convert first. */
    struct out units = {0};
    size_t count = 0;
    const unsigned char *p = (const unsigned char *)s;
    while (*p) {
        uint32_t c = utf8_next(&p);
        if (c >= 0x10000) {
            c -= 0x10000;
            out_be(&units, 0xD800 + (c >> 10), 2);
            out_be(&units, 0xDC00 + (c & 0x3FF), 2);
            count += 2;
        } else {
            out_be(&units, c, 2);
            count++;
        }
    }
    if (units.failed)
        o->failed = true;
    put_marker(o, 6, count);
    out_put(o, units.buf, units.len);
    free(units.buf);
}

static void put_real(struct out *o, double v)
{
    uint64_t bits;
    memcpy(&bits, &v, sizeof(bits));
    uint8_t m = 0x23;
    out_put(o, &m, 1);
    out_be(o, bits, 8);
}

static void put_object(struct out *o, const struct enc_obj *obj, int ref_size)
{
    if (!obj->pl) {
        put_string(o, obj->key);
        return;
    }
    const struct ap_pl *pl = obj->pl;
    switch (pl->type) {
    case AP_PL_NULL: {
        uint8_t m = 0x00;
        out_put(o, &m, 1);
        break;
    }
    case AP_PL_BOOL: {
        uint8_t m = pl->b ? 0x09 : 0x08;
        out_put(o, &m, 1);
        break;
    }
    case AP_PL_INT: {
        int size = pl->u > 0xFFFFFFFFull ? 8 : pl->u > 65535 ? 4 : pl->u > 255 ? 2 : 1;
        uint8_t m = (uint8_t)(0x10 | (size == 2 ? 1 : size == 4 ? 2 : size == 8 ? 3 : 0));
        out_put(o, &m, 1);
        out_be(o, pl->u, size);
        break;
    }
    case AP_PL_REAL:
        put_real(o, pl->real);
        break;
    case AP_PL_DATE: {
        uint64_t bits;
        memcpy(&bits, &pl->real, sizeof(bits));
        uint8_t m = 0x33;
        out_put(o, &m, 1);
        out_be(o, bits, 8);
        break;
    }
    case AP_PL_DATA:
        put_marker(o, 4, pl->len);
        out_put(o, pl->data, pl->len);
        break;
    case AP_PL_STRING:
        put_string(o, (const char *)pl->data);
        break;
    case AP_PL_ARRAY:
    case AP_PL_DICT:
        put_marker(o, pl->type == AP_PL_ARRAY ? 10 : 13, pl->count);
        for (size_t i = 0; i < obj->nrefs; i++)
            out_be(o, obj->refs[i], ref_size);
        break;
    }
}

int ap_bplist_encode(const struct ap_pl *root, uint8_t **out_buf, size_t *out_len)
{
    struct enc e = {0};
    struct out o = {0};
    size_t *offsets = NULL;
    int rc = -1;

    if (!root)
        return -1;
    size_t top = enc_add(&e, root, 0);
    if (e.failed)
        goto done;
    offsets = calloc(e.count, sizeof(*offsets));
    if (!offsets)
        goto done;

    int ref_size = e.count > 65535 ? 4 : e.count > 255 ? 2 : 1;
    out_put(&o, "bplist00", 8);
    for (size_t i = 0; i < e.count; i++) {
        offsets[i] = o.len;
        put_object(&o, &e.objs[i], ref_size);
    }
    size_t table = o.len;
    int offset_size = table > 65535 ? 4 : table > 255 ? 2 : 1;
    for (size_t i = 0; i < e.count; i++)
        out_be(&o, offsets[i], offset_size);

    uint8_t trailer[32] = {0};
    trailer[6] = (uint8_t)offset_size;
    trailer[7] = (uint8_t)ref_size;
    out_put(&o, trailer, 8);
    out_be(&o, e.count, 8);
    out_be(&o, top, 8);
    out_be(&o, table, 8);
    if (o.failed)
        goto done;
    *out_buf = o.buf;
    *out_len = o.len;
    o.buf = NULL;
    rc = 0;
done:
    for (size_t i = 0; i < e.count; i++)
        free(e.objs[i].refs);
    free(e.objs);
    free(offsets);
    free(o.buf);
    return rc;
}

/* ---- decoder ---- */

struct dec {
    const uint8_t *buf;
    size_t len;         /* object area: everything before the trailer */
    size_t table;       /* offset table position */
    size_t num_objects;
    int offset_size, ref_size;
};

static bool dec_be(const struct dec *d, size_t pos, size_t size, uint64_t *out)
{
    if (size == 0 || pos > d->len || size > d->len - pos)
        return false;
    uint64_t v = 0;
    /* Wider than 64 bits (16-byte integers) keeps the low 64, as Java does. */
    for (size_t i = 0; i < size; i++)
        v = (v << 8) | d->buf[pos + i];
    *out = v;
    return true;
}

/* Reads a count that may be extended by a following integer object. */
static bool dec_count(const struct dec *d, size_t *pos, int low, size_t *count)
{
    if (low != 15) {
        *count = (size_t)low;
        return true;
    }
    if (*pos >= d->len)
        return false;
    size_t size = (size_t)1 << (d->buf[*pos] & 0x0F);
    uint64_t v;
    if (size > 8 || !dec_be(d, *pos + 1, size, &v))
        return false;
    *pos += 1 + size;
    *count = (size_t)v;
    return true;
}

static struct ap_pl *dec_utf16(const uint8_t *src, size_t units)
{
    /* A BMP unit is at most 3 UTF-8 bytes; a surrogate pair is 4 for 2 units. */
    uint8_t *tmp = malloc(units * 3 + 1);
    if (!tmp)
        return NULL;
    size_t n = 0;
    for (size_t i = 0; i < units; i++) {
        uint32_t c = ((uint32_t)src[i * 2] << 8) | src[i * 2 + 1];
        if (c >= 0xD800 && c < 0xDC00 && i + 1 < units) {
            uint32_t lo = ((uint32_t)src[i * 2 + 2] << 8) | src[i * 2 + 3];
            if (lo >= 0xDC00 && lo < 0xE000) {
                c = 0x10000 + ((c - 0xD800) << 10) + (lo - 0xDC00);
                i++;
            }
        }
        if (c < 0x80) {
            tmp[n++] = (uint8_t)c;
        } else if (c < 0x800) {
            tmp[n++] = (uint8_t)(0xC0 | (c >> 6));
            tmp[n++] = (uint8_t)(0x80 | (c & 0x3F));
        } else if (c < 0x10000) {
            tmp[n++] = (uint8_t)(0xE0 | (c >> 12));
            tmp[n++] = (uint8_t)(0x80 | ((c >> 6) & 0x3F));
            tmp[n++] = (uint8_t)(0x80 | (c & 0x3F));
        } else {
            tmp[n++] = (uint8_t)(0xF0 | (c >> 18));
            tmp[n++] = (uint8_t)(0x80 | ((c >> 12) & 0x3F));
            tmp[n++] = (uint8_t)(0x80 | ((c >> 6) & 0x3F));
            tmp[n++] = (uint8_t)(0x80 | (c & 0x3F));
        }
    }
    struct ap_pl *pl = bytes_node(AP_PL_STRING, tmp, n);
    free(tmp);
    return pl;
}

static struct ap_pl *dec_object(const struct dec *d, uint64_t index, int depth);

static struct ap_pl *dec_ref(const struct dec *d, size_t pos, int depth)
{
    uint64_t index;
    if (!dec_be(d, pos, (size_t)d->ref_size, &index))
        return NULL;
    return dec_object(d, index, depth);
}

/* Dictionary keys are whatever String.valueOf() makes of the key object. */
static char *key_text(const struct ap_pl *key)
{
    char tmp[32];
    if (key->type == AP_PL_STRING)
        return strdup((const char *)key->data);
    if (key->type == AP_PL_INT)
        snprintf(tmp, sizeof(tmp), "%llu", (unsigned long long)key->u);
    else
        snprintf(tmp, sizeof(tmp), "<key type %d>", (int)key->type);
    return strdup(tmp);
}

static struct ap_pl *dec_object(const struct dec *d, uint64_t index, int depth)
{
    uint64_t off;
    if (depth > MAX_DEPTH || index >= d->num_objects ||
        !dec_be(d, d->table + (size_t)index * (size_t)d->offset_size, (size_t)d->offset_size, &off) ||
        off >= d->len)
        return NULL;
    size_t pos = (size_t)off;
    int type = d->buf[pos] >> 4, low = d->buf[pos] & 0x0F;
    size_t count;
    uint64_t v;
    pos++;

    switch (type) {
    case 0:
        if (low == 0)
            return node(AP_PL_NULL);
        if (low == 8 || low == 9)
            return ap_pl_bool(low == 9);
        return NULL;
    case 1:
        if (low > 4 || !dec_be(d, pos, (size_t)1 << low, &v))
            return NULL;
        return ap_pl_uint(v);
    case 2:
    case 3: {
        size_t size = type == 3 ? 8 : (size_t)1 << low;
        if ((size != 4 && size != 8) || !dec_be(d, pos, size, &v))
            return NULL;
        double real;
        if (size == 4) {
            uint32_t bits = (uint32_t)v;
            float f;
            memcpy(&f, &bits, sizeof(f));
            real = f;
        } else {
            memcpy(&real, &v, sizeof(real));
        }
        struct ap_pl *pl = ap_pl_real(real);
        if (pl && type == 3)
            pl->type = AP_PL_DATE;
        return pl;
    }
    case 4:
    case 5:
        if (!dec_count(d, &pos, low, &count) || pos > d->len || count > d->len - pos)
            return NULL;
        return bytes_node(type == 4 ? AP_PL_DATA : AP_PL_STRING, d->buf + pos, count);
    case 6:
        if (!dec_count(d, &pos, low, &count) || pos > d->len || count > (d->len - pos) / 2)
            return NULL;
        return dec_utf16(d->buf + pos, count);
    case 8: /* UID: DiPlay reads it as a plain integer */
        if (!dec_be(d, pos, (size_t)low + 1, &v))
            return NULL;
        return ap_pl_uint(v);
    case 10:
    case 12: {
        if (!dec_count(d, &pos, low, &count) || count > d->len)
            return NULL;
        struct ap_pl *array = ap_pl_array();
        for (size_t i = 0; array && i < count; i++) {
            struct ap_pl *item = dec_ref(d, pos + i * (size_t)d->ref_size, depth + 1);
            if (!item) {
                ap_pl_free(array);
                return NULL;
            }
            ap_pl_append(array, item);
        }
        return array;
    }
    case 13: {
        if (!dec_count(d, &pos, low, &count) || count > d->len)
            return NULL;
        struct ap_pl *dict = ap_pl_dict();
        for (size_t i = 0; dict && i < count; i++) {
            struct ap_pl *key = dec_ref(d, pos + i * (size_t)d->ref_size, depth + 1);
            struct ap_pl *value = dec_ref(d, pos + (count + i) * (size_t)d->ref_size, depth + 1);
            char *text = key ? key_text(key) : NULL;
            ap_pl_free(key);
            if (!text || !value) {
                free(text);
                ap_pl_free(value);
                ap_pl_free(dict);
                return NULL;
            }
            ap_pl_set(dict, text, value);
            free(text);
        }
        return dict;
    }
    default:
        return NULL;
    }
}

struct ap_pl *ap_bplist_decode(const uint8_t *buf, size_t len)
{
    if (!buf || len < 40 || memcmp(buf, "bplist00", 8) != 0)
        return NULL;
    struct dec d = {.buf = buf, .len = len};
    const uint8_t *trailer = buf + len - 32;
    uint64_t num, top, table;
    d.offset_size = trailer[6];
    d.ref_size = trailer[7];
    dec_be(&d, len - 24, 8, &num);
    dec_be(&d, len - 16, 8, &top);
    dec_be(&d, len - 8, 8, &table);
    d.len = len - 32;
    if (d.offset_size < 1 || d.offset_size > 8 || d.ref_size < 1 || d.ref_size > 8 ||
        table > d.len || num > (d.len - table) / (size_t)d.offset_size)
        return NULL;
    d.table = (size_t)table;
    d.num_objects = (size_t)num;
    return dec_object(&d, top, 0);
}

/* ---- text dump ---- */

/* "name", "deviceName"... */
static bool is_name_key(const char *key)
{
    size_t n = strlen(key);
    return n >= 4 && strcasecmp(key + n - 4, "name") == 0 && strcmp(key, "osName") != 0;
}

/* Whether s[0..n) is a MAC address (n 17) or a UUID (n 36). */
static bool is_identifier_at(const uint8_t *s, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        bool mark = n == 17 ? i % 3 == 2 : i == 8 || i == 13 || i == 18 || i == 23;
        if (mark ? s[i] != (n == 17 ? ':' : '-') : !isxdigit(s[i]))
            return false;
    }
    return true;
}

static bool is_identifier(const struct ap_pl *pl)
{
    return (pl->len == 17 || pl->len == 36) && is_identifier_at(pl->data, pl->len);
}

/* A string with a MAC address or a UUID in it (channelID "<MAC>-RCS-33"): each one as "-". */
static void put_masked(struct out *o, const uint8_t *s, size_t n)
{
    size_t from = 0;
    for (size_t i = 0; i < n; i++) {
        size_t k = i + 36 <= n && is_identifier_at(s + i, 36) ? 36 : i + 17 <= n && is_identifier_at(s + i, 17) ? 17 : 0;
        if (!k)
            continue;
        out_put(o, s + from, i - from);
        out_put(o, "-", 1);
        from = i + k;
        i = from - 1;
    }
    out_put(o, s + from, n - from);
}

static void dump(struct out *o, const struct ap_pl *pl, int depth)
{
    char tmp[40];
    if (!pl) {
        out_put(o, "null", 4);
        return;
    }
    switch (pl->type) {
    case AP_PL_NULL:
        out_put(o, "null", 4);
        break;
    case AP_PL_BOOL:
        out_put(o, pl->b ? "true" : "false", pl->b ? 4 : 5);
        break;
    case AP_PL_INT:
        out_put(o, tmp, (size_t)snprintf(tmp, sizeof(tmp), "%llu", (unsigned long long)pl->u));
        break;
    case AP_PL_REAL:
        out_put(o, tmp, (size_t)snprintf(tmp, sizeof(tmp), "%g", pl->real));
        break;
    case AP_PL_DATE:
        out_put(o, tmp, (size_t)snprintf(tmp, sizeof(tmp), "date(%g)", pl->real));
        break;
    case AP_PL_STRING:
        if (is_identifier(pl)) {
            out_put(o, "-", 1);
            break;
        }
        out_put(o, "\"", 1);
        put_masked(o, pl->data, pl->len);
        out_put(o, "\"", 1);
        break;
    case AP_PL_DATA:
        out_put(o, tmp, (size_t)snprintf(tmp, sizeof(tmp), "<%zu bytes>", pl->len));
        break;
    case AP_PL_ARRAY:
    case AP_PL_DICT:
        out_put(o, pl->type == AP_PL_ARRAY ? "[" : "{", 1);
        for (size_t i = 0; i < pl->count; i++) {
            if (i)
                out_put(o, ", ", 2);
            if (pl->type == AP_PL_DICT) {
                out_put(o, pl->keys[i], strlen(pl->keys[i]));
                out_put(o, "=", 1);
                if (is_name_key(pl->keys[i])) {
                    out_put(o, "-", 1);
                    continue;
                }
            }
            dump(o, pl->items[i], depth + 1);
        }
        out_put(o, pl->type == AP_PL_ARRAY ? "]" : "}", 1);
        break;
    }
}

char *ap_pl_dump(const struct ap_pl *pl)
{
    struct out o = {0};
    dump(&o, pl, 0);
    out_put(&o, "", 1);
    if (o.failed) {
        free(o.buf);
        return NULL;
    }
    return (char *)o.buf;
}
