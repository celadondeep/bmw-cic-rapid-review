#include "cp_mem.h"

#include <string.h>

const void *cp_memfind(const void *hay, size_t hay_len, const void *needle, size_t needle_len)
{
    const unsigned char *h = hay, *n = needle;
    size_t i;
    if (needle_len == 0)
        return h;
    for (i = 0; i + needle_len <= hay_len; i++)
        if (h[i] == n[0] && memcmp(h + i, n, needle_len) == 0)
            return h + i;
    return NULL;
}
