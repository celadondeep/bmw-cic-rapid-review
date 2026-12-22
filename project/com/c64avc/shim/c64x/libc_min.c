/*
 * The few libc functions the decoder and the shim call that rts_helpers.lib does not have
 * (it has memcpy). Nothing here touches the image's heap, I/O or start-up code.
 *   memset, memmove: decoder buffers; strlen: the version string
 */
#include <stddef.h>
#include <stdint.h>
#include <c6x.h>

void *memset(void *dst, int c, size_t n)
{
    uint8_t *restrict d = (uint8_t *)dst;
    uint32_t w = (uint8_t)c * 0x01010101u, k, m;
    long long ll = _itoll(w, w);

    /* the 32-byte case first (libavc called it ~16 times per macroblock with 32 or 16 bytes) */
    if (n == 32) {
        _mem8(d) = ll; _mem8(d + 8) = ll; _mem8(d + 16) = ll; _mem8(d + 24) = ll;
        return dst;
    }
    /* unaligned doublewords, 256 (2 KB) at most per pipelined loop: the loop holds interrupts off, and the PCI HWI and
     * the audio task run through here (256 cycles and up to 17 L2 line fills); then the tail */
    while (n >= 8) {
        m = n >> 3;
        if (m > 256)
            m = 256;
        n -= m << 3;
#pragma MUST_ITERATE(1, 256, 1)
        for (k = 0; k < m; k++, d += 8)
            _mem8(d) = ll;
    }
    if (n & 4) { _mem4(d) = w; d += 4; }
    if (n & 2) { d[0] = (uint8_t)c; d[1] = (uint8_t)c; d += 2; }
    if (n & 1)
        *d = (uint8_t)c;
    return dst;
}

void *memmove(void *dst, const void *src, size_t n)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;

    if (d == s || n == 0)
        return dst;
    if (d < s || d >= s + n) {
        while (n--) *d++ = *s++;
    } else {
        d += n; s += n;
        while (n--) *--d = *--s;
    }
    return dst;
}

size_t strlen(const char *s)
{
    size_t n = 0;
    while (s[n]) n++;
    return n;
}
