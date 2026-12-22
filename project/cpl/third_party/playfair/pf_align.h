/* Local change for the CIC (SH4): playfair reads and writes these byte buffers through uint32_t pointers. The SH4
 * faults on a misaligned 32-bit access, and gcc does not promise 4-byte alignment for a char array, so every buffer
 * accessed that way is aligned. Callers pass 4-byte aligned message and key buffers (ap_fairplay.c). */
#ifndef PF_ALIGN_H
#define PF_ALIGN_H
#define PF_ALIGNED __attribute__((aligned(4)))
#endif
