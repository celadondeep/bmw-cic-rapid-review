#include "aac_spectrum.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "aac_spectrum_kernels.h"

/* A codebook is a table of 256 entries for the next 8 bits, and behind it those for the longer codes:
 *   below 0x8000   the codeword: bits 0-4 its length and that of the sign bits behind it, above them what it stands for
 *   0x8000         leave it to FAAD2
 *   above          bits 12-14: so many more bits are the index into the table that starts at entry bits 0-11
 * Pairs stand for an index into `pair`, quadruples for two into `quad` (bits 5-8, 9-12; the length then has the signs of
 * the first two values only, bits 13-14 have the number of the others'). For each index there are four longs, two values
 * each, one for each state of the last two bits read: with two values that are not zero both are signs, with one the last,
 * and where a bit is not a sign the longs are the same. The codebooks with signed values have such longs only. */

enum { FIRST = 256, SECOND = 4096, ELSEWHERE = 0x8000, SMALL = 16 };

struct aac_spectrum {
    uint16_t *book[12];
    uint32_t pair[256 + 81][4];        /* x * 16 + y, then 256 + (x + 4) * 9 + y + 4 for signed ones */
    uint32_t quad[9 + 9][4];           /* x * 3 + y, then 9 + (x + 1) * 3 + y + 1 */
    float small[2 * SMALL + 1];        /* from -SMALL on */
    float scale[256];                  /* by scale factor */
    uint16_t factor_code[256];
    const float *magnitudes;
};

static uint32_t two(int x, int y) { return (uint32_t)(uint16_t)x | (uint32_t)(uint16_t)y << 16; }

static void variants(uint32_t v[4], int x, int y, int is_signed)
{
    int bits;
    for (bits = 0; bits < 4; bits++) {
        const int both = x && y, last = bits & 1, before = bits >> 1;
        if (is_signed)
            v[bits] = two(x, y);
        else
            v[bits] = two((both ? before : last) ? -x : x, last ? -y : y);
    }
}

/* The entry for the codeword at the top of window, *length its length. */
static unsigned entry(int (*code)(int, uint32_t, int16_t *), int book, uint32_t window, int *length)
{
    int16_t v[4];
    const int len = code(book, window, v), is_signed = book <= 2 || book == 5 || book == 6;
    int total = len, first, second;
    *length = len;
    if (book >= 5) {
        if (is_signed)
            first = 256 + (v[0] + 4) * 9 + v[1] + 4;
        else {
            if (v[0] > 15 || v[1] > 15)
                return ELSEWHERE;
            first = v[0] * 16 + v[1];
            total += (v[0] != 0) + (v[1] != 0);
        }
        return total > 17 ? ELSEWHERE : (unsigned)(first << 5 | total);
    }
    if (is_signed)
        return (unsigned)(((v[2] + 1) * 3 + v[3] + 1) << 9 | ((v[0] + 1) * 3 + v[1] + 1) << 5 | total);
    total += (v[0] != 0) + (v[1] != 0);
    second = (v[2] != 0) + (v[3] != 0);
    if (total + second > 17)
        return ELSEWHERE;
    return (unsigned)(second << 13 | (v[2] * 3 + v[3]) << 9 | (v[0] * 3 + v[1]) << 5 | total);
}

/* t: room for FIRST + SECOND entries. From codeword to codeword: the next one starts where the bits of the last end. */
static uint16_t *book_open(int (*code)(int, uint32_t, int16_t *), int book, uint16_t *t)
{
    uint16_t *fit;
    unsigned char more[FIRST] = {0};   /* bits of the longest codeword with this start, above 8; 7 at most */
    uint32_t w;
    int used = FIRST, pass, length;
    for (pass = 0; pass < 2; pass++) {
        w = 0;
        do {
            const unsigned p = w >> 24, e = entry(code, book, w, &length);
            if (pass == 0 && length - 8 > more[p])
                more[p] = (unsigned char)(length > 15 ? 7 : length - 8);
            if (pass == 1 && length <= 8) {
                int i;
                for (i = 0; i < 1 << (8 - length); i++)
                    t[p + i] = (uint16_t)e;
            }
            if (pass == 1 && length > 8) {
                const int m = more[p], at = (int)(w << 8 >> (32 - m));
                int i;
                if (at == 0) {         /* the first with this start */
                    if (used + (1 << m) > SECOND)
                        return NULL;
                    t[p] = (uint16_t)(0x8000 | m << 12 | used);
                    used += 1 << m;
                }
                for (i = 0; i < (length >= 8 + m ? 1 : 1 << (8 + m - length)); i++)
                    t[(t[p] & 0xfff) + at + i] = (uint16_t)(length > 8 + m ? ELSEWHERE : e);
            }
            w += (uint32_t)1 << (32 - length);
        } while (w);
    }
    fit = malloc((size_t)used * sizeof(*t));
    if (fit)
        memcpy(fit, t, (size_t)used * sizeof(*t));
    return fit;
}

struct aac_spectrum *aac_spectrum_open(int (*code)(int book, uint32_t window, int16_t value[4]), const float *magnitudes)
{
    static const float quarter[4] = {1.0f, 1.1892071150027210667174999705605f, 1.4142135623730950488016887242097f,
                                     1.6817928305074290860622509524664f};
    struct aac_spectrum *s = calloc(1, sizeof(*s));
    uint16_t *const t = malloc((FIRST + SECOND) * sizeof(*t));
    int i, x, y, ok = s && t;
    for (i = 1; ok && i <= 11; i++)
        ok = (s->book[i] = book_open(code, i, t)) != NULL;
    free(t);
    if (!ok) {
        aac_spectrum_close(s);
        return NULL;
    }
    for (x = 0; x < 16; x++)
        for (y = 0; y < 16; y++)
            variants(s->pair[x * 16 + y], x, y, 0);
    for (x = -4; x <= 4; x++)
        for (y = -4; y <= 4; y++)
            variants(s->pair[256 + (x + 4) * 9 + y + 4], x, y, 1);
    for (x = 0; x < 3; x++)
        for (y = 0; y < 3; y++) {
            variants(s->quad[x * 3 + y], x, y, 0);
            variants(s->quad[9 + x * 3 + y], x - 1, y - 1, 1);
        }
    for (i = 0; i <= SMALL; i++) {
        s->small[SMALL + i] = magnitudes[i];
        s->small[SMALL - i] = -magnitudes[i];
    }
    s->small[SMALL] = magnitudes[0];
    for (i = 0; i < 256; i++)
        s->scale[i] = (float)ldexp(1.0, (i >> 2) - 25) * quarter[i & 3];
    for (i = 0; i < 256;) {
        int16_t v[4];
        const int length = code(12, (uint32_t)i << 24, v), n = length > 8 ? 1 : 1 << (8 - length);
        for (x = 0; x < n; x++)
            s->factor_code[i++] = (uint16_t)(length > 8 ? 0 : length << 8 | v[0]);
    }
    s->magnitudes = magnitudes;
    return s;
}

void aac_spectrum_close(struct aac_spectrum *s)
{
    int i;
    if (!s)
        return;
    for (i = 1; i <= 11; i++)
        free(s->book[i]);
    free(s);
}

void aac_bits_at(struct aac_bits *b, const void *buffer, size_t size, uint32_t at)
{
    int i;
    b->start = buffer;
    b->end = b->start + size;
    b->next = b->start + (at >> 4) * 2;
    b->window = 0;
    for (i = 16; i >= 0; i -= 16, b->next += 2)
        if (b->next < b->end)
            b->window |= ((uint32_t)b->next[0] << 8 | b->next[1]) << i;
    b->window <<= at & 15;
    b->valid = 32 - (int)(at & 15);
}

uint32_t aac_bits_position(const struct aac_bits *b) { return (uint32_t)(b->next - b->start) * 8 - (uint32_t)b->valid; }

int aac_spectrum_codes(const struct aac_spectrum *s, struct aac_bits *b, int book, int16_t *out, int n)
{
    if (n <= 0)                        /* a damaged unit can have sections of no length; the loops want one at least */
        return 0;
    if (book >= 5)
        return 2 * aac_k_pairs(b, s->book[book], s->pair[0], out, n / 2);
    return 4 * aac_k_quads(b, s->book[book], s->quad[book <= 2 ? 9 : 0], out, n / 4);
}

int aac_dequantise(const struct aac_spectrum *s, float *spec, const int16_t *q, int factor, int n, int large)
{
    const float *const scale = &s->scale[factor];
    if (large)
        return aac_k_dequantise(spec, q, s->magnitudes, scale, n);
    aac_k_dequantise_small(spec, q, s->small + SMALL, scale, n);
    return 0;
}

const uint16_t *aac_spectrum_factor_codes(const struct aac_spectrum *s) { return s->factor_code; }

#ifndef __SH4__
/* The loops of aac_spectrum_sh4.S. */

static void fill(struct aac_bits *b)
{
    while (b->valid <= 16) {
        const uint32_t v = b->next < b->end ? (uint32_t)b->next[0] << 8 | b->next[1] : 0;
        b->window |= v << (16 - b->valid);
        b->valid += 16;
        b->next += 2;
    }
}

static unsigned look_up(const struct aac_bits *b, const uint16_t *book)
{
    unsigned e = book[b->window >> 24];
    if (e > ELSEWHERE)
        e = book[(e & 0xfff) + (b->window << 8 >> (32 - (e >> 12 & 7)))];
    return e;
}

/* The four longs' index from the two bits that end after n more. */
static unsigned last_two(const struct aac_bits *b, int n) { return (n < 2 ? b->window >> (2 - n) : b->window << (n - 2)) >> 30; }

static void skip(struct aac_bits *b, int n)
{
    b->window <<= n;
    b->valid -= n;
}

int aac_k_pairs(struct aac_bits *b, const uint16_t *book, const uint32_t *values, int16_t *out, int n)
{
    for (; n; n--, out += 2) {
        unsigned e;
        uint32_t v;
        fill(b);
        e = look_up(b, book);
        if (e == ELSEWHERE)
            break;
        v = values[(e >> 5) * 4 + last_two(b, (int)(e & 31))];
        memcpy(out, &v, 4);
        skip(b, (int)(e & 31));
    }
    return n;
}

int aac_k_quads(struct aac_bits *b, const uint16_t *book, const uint32_t *values, int16_t *out, int n)
{
    for (; n; n--, out += 4) {
        unsigned e;
        uint32_t v[2];
        fill(b);
        e = look_up(b, book);
        if (e == ELSEWHERE)
            break;
        v[0] = values[(e >> 5 & 15) * 4 + last_two(b, (int)(e & 31))];
        skip(b, (int)(e & 31));
        v[1] = values[(e >> 9 & 15) * 4 + last_two(b, (int)(e >> 13))];
        skip(b, (int)(e >> 13));
        memcpy(out, v, 8);
    }
    return n;
}

void aac_k_dequantise_small(float *spec, const int16_t *q, const float *table, const float *scale, int n)
{
    while (n--)
        spec[n] = table[q[n]] * *scale;
}

int aac_k_dequantise(float *spec, const int16_t *q, const float *magnitudes, const float *scale, int n)
{
    while (n--) {
        const int v = q[n] < 0 ? -q[n] : q[n];
        if (v > 8191)
            return 1;
        spec[n] = q[n] < 0 ? -(magnitudes[v] * *scale) : magnitudes[v] * *scale;
    }
    return 0;
}
#endif
