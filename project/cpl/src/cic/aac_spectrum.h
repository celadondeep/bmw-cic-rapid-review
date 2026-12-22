/* Huffman decoding of the spectrum and its dequantisation for FAAD2 (patches/faad2-2.11.4-sh4.patch),
 * written for the SH4: aac_spectrum.c has the control code and, for every other machine, the loops in C; on the SH4 they
 * are aac_spectrum_sh4.S. The results are FAAD2's own, bit for bit. */
#ifndef CIC_AAC_SPECTRUM_H
#define CIC_AAC_SPECTRUM_H

#include <stddef.h>
#include <stdint.h>

struct aac_spectrum;                   /* the tables, one per decoder */

/* code: the codeword of codebook 1 .. 11 at the top of `window` (no sign bits, no escape): its length, and its 4 or 2
 * values; as codebook 12 the scale factors', one value from 0 to 120. magnitudes: the 8192 values of q^(4/3). NULL: no memory. */
struct aac_spectrum *aac_spectrum_open(int (*code)(int book, uint32_t window, int16_t value[4]), const float *magnitudes);
void aac_spectrum_close(struct aac_spectrum *s);

/* The bits of a unit from bit `at` on. buffer: at 2 bytes, and one more byte of zero after an odd size. Past its end there
 * are zeros without end. */
struct aac_bits {
    uint32_t window;                   /* the next bits, from the top */
    int32_t valid;                     /* so many of them */
    const uint8_t *next, *end, *start;
};
void aac_bits_at(struct aac_bits *b, const void *buffer, size_t size, uint32_t at);
uint32_t aac_bits_position(const struct aac_bits *b);

/* n coefficients coded with codebook 1 .. 11 (n a multiple of 4, out at 4 bytes). Returns how many are left: not 0 if the
 * next codeword is one for FAAD2 (an escape, or very long). */
int aac_spectrum_codes(const struct aac_spectrum *s, struct aac_bits *b, int book, int16_t *out, int n);

/* spec[i] = sign(q) |q|^(4/3) 2^(factor / 4 - 25), factor 0 .. 255, n a multiple of 4. large: not all |q| are at most 16. Returns 0, or 1 if one is
 * above 8191 (spec is then not all written). */
int aac_dequantise(const struct aac_spectrum *s, float *spec, const int16_t *q, int factor, int n, int large);

/* Scale factor codes by the next 8 bits: length << 8 | value, 0 for a longer one. */
const uint16_t *aac_spectrum_factor_codes(const struct aac_spectrum *s);

#endif
