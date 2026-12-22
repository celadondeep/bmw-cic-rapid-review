/*
 * XML property lists, as lockdown speaks them: a small tree, a writer and a
 * parser. Covers dict, array, string, data, integer, real (kept as text),
 * true/false and date (kept as text). Not a general XML parser: comments,
 * the XML declaration and DOCTYPE are skipped, CDATA is not supported.
 */
#ifndef PLIST_XML_H
#define PLIST_XML_H

#include <stddef.h>
#include <stdint.h>

enum pl_type { PL_DICT, PL_ARRAY, PL_STRING, PL_DATA, PL_INT, PL_BOOL, PL_REAL, PL_DATE };

struct pl {
    enum pl_type type;
    char *key;            /* set on members of a dict */
    char *str;            /* PL_STRING, PL_REAL, PL_DATE: NUL-terminated text */
    uint8_t *data;        /* PL_DATA */
    size_t len;           /* PL_DATA length */
    int64_t i;            /* PL_INT; PL_BOOL: 0 or 1 */
    struct pl *child;     /* PL_DICT, PL_ARRAY: first member */
    struct pl *next;      /* next member of the parent */
};

/* Constructors. Return NULL only when out of memory. */
struct pl *pl_dict(void);
struct pl *pl_array(void);
struct pl *pl_string(const char *s);
struct pl *pl_data(const void *p, size_t n);
struct pl *pl_int(int64_t v);
struct pl *pl_bool(int v);
/* Adds value under key (dict) or at the end (array, key NULL). Takes
 * ownership of value; frees it and returns -1 on failure. A key already in
 * the dict is replaced. */
int pl_set(struct pl *container, const char *key, struct pl *value);
/* Removes and frees the member with that key, if any. */
void pl_remove(struct pl *dict, const char *key);
void pl_free(struct pl *node);
struct pl *pl_copy(const struct pl *node);

/* Lookups. Return NULL when the key is missing or has another type. */
struct pl *pl_get(const struct pl *dict, const char *key);
const char *pl_get_string(const struct pl *dict, const char *key);
const struct pl *pl_get_data(const struct pl *dict, const char *key);
/* Returns 1 for <true/>, 0 for <false/> or a missing key. */
int pl_get_bool(const struct pl *dict, const char *key);
/* Returns 0 and sets *out, or -1. */
int pl_get_int(const struct pl *dict, const char *key, int64_t *out);

/* Writes a complete document. Returns malloc'd text (NUL-terminated, *len
 * without the NUL) or NULL. */
char *pl_to_xml(const struct pl *root, size_t *len);
/* Parses a complete document. Returns the root or NULL if it is malformed. */
struct pl *pl_from_xml(const char *text, size_t len);

#endif
