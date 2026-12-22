/* Byte-string search: QNX 6.3.2's libc has no memmem. */
#ifndef CP_MEM_H
#define CP_MEM_H

#include <stddef.h>

/* The first place in hay[0..hay_len) where needle[0..needle_len) starts, NULL
 * if there is none. An empty needle is found at hay. */
const void *cp_memfind(const void *hay, size_t hay_len, const void *needle, size_t needle_len);

#endif
