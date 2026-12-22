#include "plist_xml.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- tree ---------------- */

static struct pl *node(enum pl_type t)
{
    struct pl *n = calloc(1, sizeof(*n));
    if (n)
        n->type = t;
    return n;
}

struct pl *pl_dict(void) { return node(PL_DICT); }
struct pl *pl_array(void) { return node(PL_ARRAY); }

static char *dup_n(const char *s, size_t n)
{
    char *d = malloc(n + 1);
    if (d) {
        memcpy(d, s, n);
        d[n] = '\0';
    }
    return d;
}

struct pl *pl_string(const char *s)
{
    struct pl *n = node(PL_STRING);
    if (n && !(n->str = dup_n(s, strlen(s)))) {
        free(n);
        return NULL;
    }
    return n;
}

struct pl *pl_data(const void *p, size_t len)
{
    struct pl *n = node(PL_DATA);
    if (!n)
        return NULL;
    n->data = malloc(len ? len : 1);
    if (!n->data) {
        free(n);
        return NULL;
    }
    if (len)
        memcpy(n->data, p, len);
    n->len = len;
    return n;
}

struct pl *pl_int(int64_t v)
{
    struct pl *n = node(PL_INT);
    if (n)
        n->i = v;
    return n;
}

struct pl *pl_bool(int v)
{
    struct pl *n = node(PL_BOOL);
    if (n)
        n->i = v != 0;
    return n;
}

void pl_free(struct pl *n)
{
    while (n) {
        struct pl *next = n->next;
        pl_free(n->child);
        free(n->key);
        free(n->str);
        free(n->data);
        free(n);
        n = next;
    }
}

void pl_remove(struct pl *dict, const char *key)
{
    if (!dict || dict->type != PL_DICT)
        return;
    struct pl **p = &dict->child;
    while (*p) {
        if ((*p)->key && strcmp((*p)->key, key) == 0) {
            struct pl *gone = *p;
            *p = gone->next;
            gone->next = NULL;
            pl_free(gone);
            return;
        }
        p = &(*p)->next;
    }
}

int pl_set(struct pl *c, const char *key, struct pl *value)
{
    if (!value)
        return -1;
    if (!c || (c->type == PL_DICT) != (key != NULL) || (c->type != PL_DICT && c->type != PL_ARRAY)) {
        pl_free(value);
        return -1;
    }
    if (key) {
        pl_remove(c, key);
        free(value->key);
        if (!(value->key = dup_n(key, strlen(key)))) {
            pl_free(value);
            return -1;
        }
    }
    struct pl **p = &c->child;
    while (*p)
        p = &(*p)->next;
    *p = value;
    return 0;
}

struct pl *pl_copy(const struct pl *n)
{
    if (!n)
        return NULL;
    struct pl *c = node(n->type);
    if (!c)
        return NULL;
    c->i = n->i;
    if ((n->key && !(c->key = dup_n(n->key, strlen(n->key)))) ||
        (n->str && !(c->str = dup_n(n->str, strlen(n->str))))) {
        pl_free(c);
        return NULL;
    }
    if (n->data) {
        if (!(c->data = malloc(n->len ? n->len : 1))) {
            pl_free(c);
            return NULL;
        }
        memcpy(c->data, n->data, n->len);
        c->len = n->len;
    }
    struct pl **tail = &c->child;
    for (const struct pl *m = n->child; m; m = m->next) {
        if (!(*tail = pl_copy(m))) {
            pl_free(c);
            return NULL;
        }
        tail = &(*tail)->next;
    }
    return c;
}

struct pl *pl_get(const struct pl *dict, const char *key)
{
    if (!dict || dict->type != PL_DICT)
        return NULL;
    for (struct pl *m = dict->child; m; m = m->next)
        if (m->key && strcmp(m->key, key) == 0)
            return m;
    return NULL;
}

const char *pl_get_string(const struct pl *dict, const char *key)
{
    struct pl *m = pl_get(dict, key);
    return m && m->type == PL_STRING ? m->str : NULL;
}

const struct pl *pl_get_data(const struct pl *dict, const char *key)
{
    struct pl *m = pl_get(dict, key);
    return m && m->type == PL_DATA ? m : NULL;
}

int pl_get_bool(const struct pl *dict, const char *key)
{
    struct pl *m = pl_get(dict, key);
    return m && m->type == PL_BOOL && m->i;
}

int pl_get_int(const struct pl *dict, const char *key, int64_t *out)
{
    struct pl *m = pl_get(dict, key);
    if (!m || m->type != PL_INT)
        return -1;
    *out = m->i;
    return 0;
}

/* ---------------- writer ---------------- */

struct buf {
    char *p;
    size_t len, cap;
    int failed;
};

static void put(struct buf *b, const char *s, size_t n)
{
    if (b->failed)
        return;
    if (b->len + n + 1 > b->cap) {
        size_t cap = b->cap ? b->cap : 1024;
        while (b->len + n + 1 > cap)
            cap *= 2;
        char *p = realloc(b->p, cap);
        if (!p) {
            b->failed = 1;
            return;
        }
        b->p = p;
        b->cap = cap;
    }
    memcpy(b->p + b->len, s, n);
    b->len += n;
    b->p[b->len] = '\0';
}

static void puts_(struct buf *b, const char *s) { put(b, s, strlen(s)); }

static void put_escaped(struct buf *b, const char *s)
{
    for (; *s; s++) {
        switch (*s) {
        case '&': puts_(b, "&amp;"); break;
        case '<': puts_(b, "&lt;"); break;
        case '>': puts_(b, "&gt;"); break;
        default: put(b, s, 1); break;
        }
    }
}

static void indent(struct buf *b, int depth)
{
    for (int i = 0; i < depth; i++)
        put(b, "\t", 1);
}

static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

static void put_base64(struct buf *b, const uint8_t *d, size_t n, int depth)
{
    size_t col = 0;
    for (size_t i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)d[i] << 16 | (i + 1 < n ? (uint32_t)d[i + 1] << 8 : 0) |
                     (i + 2 < n ? d[i + 2] : 0);
        char q[4] = {B64[v >> 18 & 63], B64[v >> 12 & 63], i + 1 < n ? B64[v >> 6 & 63] : '=',
                     i + 2 < n ? B64[v & 63] : '='};
        if (col == 0)
            indent(b, depth);
        put(b, q, 4);
        col += 4;
        if (col >= 68) {
            put(b, "\n", 1);
            col = 0;
        }
    }
    if (col)
        put(b, "\n", 1);
}

static void write_node(struct buf *b, const struct pl *n, int depth)
{
    char num[32];
    indent(b, depth);
    switch (n->type) {
    case PL_DICT:
    case PL_ARRAY: {
        const char *tag = n->type == PL_DICT ? "dict" : "array";
        if (!n->child) {
            puts_(b, "<");
            puts_(b, tag);
            puts_(b, "/>\n");
            break;
        }
        puts_(b, "<");
        puts_(b, tag);
        puts_(b, ">\n");
        for (const struct pl *m = n->child; m; m = m->next) {
            if (n->type == PL_DICT) {
                indent(b, depth + 1);
                puts_(b, "<key>");
                put_escaped(b, m->key ? m->key : "");
                puts_(b, "</key>\n");
            }
            write_node(b, m, depth + 1);
        }
        indent(b, depth);
        puts_(b, "</");
        puts_(b, tag);
        puts_(b, ">\n");
        break;
    }
    case PL_STRING:
        puts_(b, "<string>");
        put_escaped(b, n->str);
        puts_(b, "</string>\n");
        break;
    case PL_DATA:
        puts_(b, "<data>\n");
        put_base64(b, n->data, n->len, depth);
        indent(b, depth);
        puts_(b, "</data>\n");
        break;
    case PL_INT:
        snprintf(num, sizeof(num), "%lld", (long long)n->i);
        puts_(b, "<integer>");
        puts_(b, num);
        puts_(b, "</integer>\n");
        break;
    case PL_BOOL:
        puts_(b, n->i ? "<true/>\n" : "<false/>\n");
        break;
    case PL_REAL:
        puts_(b, "<real>");
        put_escaped(b, n->str);
        puts_(b, "</real>\n");
        break;
    case PL_DATE:
        puts_(b, "<date>");
        put_escaped(b, n->str);
        puts_(b, "</date>\n");
        break;
    }
}

char *pl_to_xml(const struct pl *root, size_t *len)
{
    struct buf b = {0};
    puts_(&b, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
              "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" "
              "\"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
              "<plist version=\"1.0\">\n");
    write_node(&b, root, 0);
    puts_(&b, "</plist>\n");
    if (b.failed) {
        free(b.p);
        return NULL;
    }
    if (len)
        *len = b.len;
    return b.p;
}

/* ---------------- parser ---------------- */

struct parser {
    const char *p, *end;
};

static void skip_space(struct parser *ps)
{
    while (ps->p < ps->end && (*ps->p == ' ' || *ps->p == '\t' || *ps->p == '\r' || *ps->p == '\n'))
        ps->p++;
}

static int starts(struct parser *ps, const char *s)
{
    size_t n = strlen(s);
    return (size_t)(ps->end - ps->p) >= n && memcmp(ps->p, s, n) == 0;
}

static int skip_past(struct parser *ps, const char *s)
{
    size_t n = strlen(s);
    while ((size_t)(ps->end - ps->p) >= n) {
        if (memcmp(ps->p, s, n) == 0) {
            ps->p += n;
            return 0;
        }
        ps->p++;
    }
    return -1;
}

/* Skips declarations, DOCTYPE and comments before the next element. */
static void skip_misc(struct parser *ps)
{
    for (;;) {
        skip_space(ps);
        if (starts(ps, "<?")) {
            if (skip_past(ps, "?>") != 0)
                return;
        } else if (starts(ps, "<!--")) {
            if (skip_past(ps, "-->") != 0)
                return;
        } else if (starts(ps, "<!")) {
            if (skip_past(ps, ">") != 0)
                return;
        } else {
            return;
        }
    }
}

/* Reads "<name...>" or "<name/>". Returns 1 for an empty element, 0 for an
 * open one, -1 on error. name gets the element name. */
static int open_tag(struct parser *ps, char *name, size_t size)
{
    skip_misc(ps);
    if (ps->p >= ps->end || *ps->p != '<' || (ps->p + 1 < ps->end && ps->p[1] == '/'))
        return -1;
    ps->p++;
    size_t n = 0;
    while (ps->p < ps->end && *ps->p != '>' && *ps->p != '/' && *ps->p != ' ') {
        if (n + 1 < size)
            name[n++] = *ps->p;
        ps->p++;
    }
    name[n] = '\0';
    const char *gt = memchr(ps->p, '>', (size_t)(ps->end - ps->p));
    if (!gt)
        return -1;
    int empty = gt > ps->p && gt[-1] == '/';
    ps->p = gt + 1;
    return empty;
}

static int close_tag(struct parser *ps, const char *name)
{
    skip_space(ps);
    size_t n = strlen(name);
    if ((size_t)(ps->end - ps->p) < n + 3 || ps->p[0] != '<' || ps->p[1] != '/' ||
        memcmp(ps->p + 2, name, n) != 0 || ps->p[2 + n] != '>')
        return -1;
    ps->p += n + 3;
    return 0;
}

/* Text up to the next '<', entities decoded. */
static char *text(struct parser *ps)
{
    const char *start = ps->p;
    const char *lt = memchr(start, '<', (size_t)(ps->end - start));
    if (!lt)
        return NULL;
    char *out = malloc((size_t)(lt - start) + 1);
    if (!out)
        return NULL;
    size_t n = 0;
    for (const char *s = start; s < lt;) {
        if (*s == '&') {
            static const struct { const char *e; char c; } ents[] = {
                {"&amp;", '&'}, {"&lt;", '<'}, {"&gt;", '>'}, {"&quot;", '"'}, {"&apos;", '\''}};
            size_t i;
            for (i = 0; i < sizeof(ents) / sizeof(ents[0]); i++) {
                size_t l = strlen(ents[i].e);
                if ((size_t)(lt - s) >= l && memcmp(s, ents[i].e, l) == 0) {
                    out[n++] = ents[i].c;
                    s += l;
                    break;
                }
            }
            if (i < sizeof(ents) / sizeof(ents[0]))
                continue;
        }
        out[n++] = *s++;
    }
    out[n] = '\0';
    ps->p = lt;
    return out;
}

static int b64_value(char c)
{
    const char *p = c ? strchr(B64, c) : NULL;
    return p ? (int)(p - B64) : -1;
}

static int base64_decode(const char *s, uint8_t **out, size_t *len)
{
    size_t n = strlen(s), o = 0;
    uint8_t *d = malloc(n / 4 * 3 + 3);
    if (!d)
        return -1;
    uint32_t acc = 0;
    int bits = 0;
    for (; *s; s++) {
        if (*s == '=')
            break;
        int v = b64_value(*s);
        if (v < 0)
            continue; /* whitespace */
        acc = acc << 6 | (uint32_t)v;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            d[o++] = (uint8_t)(acc >> bits);
        }
    }
    *out = d;
    *len = o;
    return 0;
}

static struct pl *parse_value(struct parser *ps, int depth);

static struct pl *parse_container(struct parser *ps, enum pl_type t, int depth)
{
    struct pl *c = node(t);
    const char *tag = t == PL_DICT ? "dict" : "array";
    if (!c)
        return NULL;
    for (;;) {
        skip_misc(ps);
        if (starts(ps, "</"))
            break;
        char *key = NULL;
        if (t == PL_DICT) {
            char name[16];
            int e = open_tag(ps, name, sizeof(name));
            if (e < 0 || strcmp(name, "key") != 0)
                goto fail;
            key = e ? dup_n("", 0) : text(ps);
            if (!key || (!e && close_tag(ps, "key") != 0)) {
                free(key);
                goto fail;
            }
        }
        struct pl *v = parse_value(ps, depth + 1);
        if (!v) {
            free(key);
            goto fail;
        }
        int rc = pl_set(c, key, v);
        free(key);
        if (rc != 0)
            goto fail;
    }
    if (close_tag(ps, tag) != 0)
        goto fail;
    return c;
fail:
    pl_free(c);
    return NULL;
}

static struct pl *parse_value(struct parser *ps, int depth)
{
    char name[16];
    if (depth > 32)
        return NULL;
    int empty = open_tag(ps, name, sizeof(name));
    if (empty < 0)
        return NULL;
    if (strcmp(name, "true") == 0 || strcmp(name, "false") == 0) {
        if (!empty && close_tag(ps, name) != 0)
            return NULL;
        return pl_bool(name[0] == 't');
    }
    if (strcmp(name, "dict") == 0 || strcmp(name, "array") == 0) {
        enum pl_type t = name[0] == 'd' ? PL_DICT : PL_ARRAY;
        return empty ? node(t) : parse_container(ps, t, depth);
    }
    char *body = empty ? dup_n("", 0) : text(ps);
    if (!body || (!empty && close_tag(ps, name) != 0)) {
        free(body);
        return NULL;
    }
    struct pl *v = NULL;
    if (strcmp(name, "string") == 0) {
        if ((v = node(PL_STRING)))
            v->str = body, body = NULL;
    } else if (strcmp(name, "integer") == 0) {
        if ((v = node(PL_INT)))
            v->i = strtoll(body, NULL, 10);
    } else if (strcmp(name, "data") == 0) {
        if ((v = node(PL_DATA)) && base64_decode(body, &v->data, &v->len) != 0) {
            free(v);
            v = NULL;
        }
    } else if (strcmp(name, "real") == 0 || strcmp(name, "date") == 0) {
        if ((v = node(name[0] == 'r' ? PL_REAL : PL_DATE)))
            v->str = body, body = NULL;
    }
    free(body);
    return v;
}

struct pl *pl_from_xml(const char *s, size_t len)
{
    struct parser ps = {s, s + len};
    char name[16];
    if (open_tag(&ps, name, sizeof(name)) != 0 || strcmp(name, "plist") != 0)
        return NULL;
    struct pl *root = parse_value(&ps, 0);
    if (root && close_tag(&ps, "plist") != 0) {
        pl_free(root);
        return NULL;
    }
    return root;
}
