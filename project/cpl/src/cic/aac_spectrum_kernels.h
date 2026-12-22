/* The loops of aac_spectrum.c: aac_spectrum_sh4.S on the SH4, aac_spectrum.c's own C elsewhere. */
#ifndef CIC_AAC_SPECTRUM_KERNELS_H
#define CIC_AAC_SPECTRUM_KERNELS_H

#include "aac_spectrum.h"

/* n codewords, at least one; return how many are left. */
int aac_k_pairs(struct aac_bits *b, const uint16_t *book, const uint32_t *values, int16_t *out, int n);
int aac_k_quads(struct aac_bits *b, const uint16_t *book, const uint32_t *values, int16_t *out, int n);
/* n a multiple of 4, not 0. table: its element 0 is for q = 0 and it goes to both sides. */
void aac_k_dequantise_small(float *spec, const int16_t *q, const float *table, const float *scale, int n);
int aac_k_dequantise(float *spec, const int16_t *q, const float *magnitudes, const float *scale, int n);

#endif
