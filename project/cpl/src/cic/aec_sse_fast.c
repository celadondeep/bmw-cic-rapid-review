/* aec_sse_fast.h. Four of the library's functions are entered at a jump through a word each, which lie behind its data:
 * the second segment's size in memory is raised by them, so the loader maps them as zeros. */
#include "aec_sse_fast.h"

#include <string.h>

#include "aec_fast.h"

#define FILE_SIZE 278528
#define FILE_SUM 0x1c18addau               /* SSE (float) 2.7.2.10001, all but PADDR */
#define PADDR0 0x40                        /* p_paddr of the two loaded segments: differs from one CIC version to another */
#define PADDR1 0x60
#define DATA_VADDR 0x42d14
#define DATA_MEMSZ_AT 0x68
#define DATA_SIZE 0x45c
#define SLOTS (DATA_VADDR + DATA_SIZE)
#define STUB 16

enum { FORWARD, INVERSE, MAC, MAC_CONJ, FILTER, SMOOTH, COPY, COUNT };
static const uint32_t entry[COUNT] = {0x36410, 0x364a4, 0x35ef4, 0x35ffc, 0x10da4, 0x10e24, 0x35d60};

static uint32_t get32(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

/* mova 1f,r0; mov.l 1f,r1; mov.l @(r0,r1),r0; jmp @r0; nop; nop; 1: .long slot - 1b */
static void stub(uint8_t *p, int i)
{
    static const uint8_t code[STUB - 4] = {0x02, 0xc7, 0x02, 0xd1, 0x1e, 0x00, 0x2b, 0x40, 0x09, 0x00, 0x09, 0x00};
    memcpy(p, code, sizeof(code));
    put32(p + sizeof(code), SLOTS + 4 * (uint32_t)i - (entry[i] + (uint32_t)sizeof(code)));
}

int aec_sse_fast_patch(uint8_t *file, size_t size)
{
    uint32_t sum = 2166136261u;
    size_t i;
    if (size != FILE_SIZE)
        return -1;
    for (i = 0; i < size; i++)
        sum = (sum ^ ((i & ~(size_t)3) == PADDR0 || (i & ~(size_t)3) == PADDR1 ? 0 : file[i])) * 16777619u;
    if (sum != FILE_SUM)
        return -1;
    put32(file + PADDR0, 0);                /* as in a file the linker wrote: the virtual addresses */
    put32(file + PADDR1, DATA_VADDR);
    put32(file + DATA_MEMSZ_AT, DATA_SIZE + 4 * COUNT);
    for (i = 0; i < COUNT; i++)
        stub(file + entry[i], (int)i);      /* the first segment lies in the file as in memory */
    return 0;
}

static int g_failed;

int aec_sse_fast_failed(void)
{
    return g_failed;
}

/* The library's signatures; ctx holds its own work array, n is the transform's size. */
static void forward(void *ctx, unsigned n, const float *x, float *spec)
{
    (void)ctx;
    if (n == AEC_REAL) {
        aec_real_forward(x, spec);
    } else {
        g_failed = 1;
        memset(spec, 0, sizeof(float) * (n + 2));
    }
}

static void inverse(void *ctx, unsigned n, const float *spec, float *x)
{
    (void)ctx;
    if (n == AEC_REAL) {
        aec_real_inverse(spec, x);
    } else {
        g_failed = 1;
        memset(x, 0, sizeof(float) * n);
    }
}

static int at8(const float *a, const float *b, const float *c)
{
    return (((uintptr_t)a | (uintptr_t)b | (uintptr_t)c) & 7) == 0;
}

static void mac(float *sum, const float *a, const float *b, int n)
{
    if (at8(sum, a, b)) {
        if (n > 0)
            aec_k_mac(sum, a, b, n);
        return;
    }
    for (; n > 0; n--, sum += 2, a += 2, b += 2) {
        sum[0] += a[0] * b[0] - a[1] * b[1];
        sum[1] += a[0] * b[1] + a[1] * b[0];
    }
}

static void mac_conj(float *sum, const float *a, const float *b, int n)
{
    if (at8(sum, a, b)) {
        if (n > 0)
            aec_k_mac_conj(sum, a, b, n);
        return;
    }
    for (; n > 0; n--, sum += 2, a += 2, b += 2) {
        sum[0] += a[0] * b[0] + a[1] * b[1];
        sum[1] += a[1] * b[0] - a[0] * b[1];
    }
}

/* The filter's output: y = the sum over the blocks k of x[at - k] w[k], at - k taken mod blocks; the library zeroes y and calls
 * mac once a block. Its arrays as mac's: then the sums stay in registers. */
#define MAX_BLOCKS 64
static void filter(float *const *x, float *const *w, float *y, int at, int n, int blocks)
{
    const float *xs[MAX_BLOCKS], *ws[MAX_BLOCKS];
    int k, i = at, ok = n > 0 && blocks > 0 && blocks <= MAX_BLOCKS;
    for (k = 0; ok && k < blocks; k++, i = i ? i - 1 : blocks - 1) {
        xs[k] = x[i];
        ws[k] = w[k];
        ok = at8(xs[k], ws[k], y);
    }
    if (ok) {
        aec_k_filter(y, xs, ws, blocks, n);
        return;
    }
    for (k = 0; k < n; k++)
        y[2 * k] = y[2 * k + 1] = 0;
    for (k = 0; k < blocks; k++, at = at ? at - 1 : blocks - 1)
        mac(y, x[at], w[k], n);
}

int aec_sse_fast_bind(uint8_t *base)
{
    uint8_t want[STUB];
    int i;
    for (i = 0; i < COUNT; i++) {
        stub(want, i);
        if (memcmp(base + entry[i], want, STUB) != 0)
            return -1;
    }
    if (get32(base + DATA_MEMSZ_AT) != DATA_SIZE + 4 * COUNT || aec_real_open() != 0)
        return -1;
    ((void **)(void *)(base + SLOTS))[FORWARD] = (void *)forward;
    ((void **)(void *)(base + SLOTS))[INVERSE] = (void *)inverse;
    ((void **)(void *)(base + SLOTS))[MAC] = (void *)mac;
    ((void **)(void *)(base + SLOTS))[MAC_CONJ] = (void *)mac_conj;
    ((void **)(void *)(base + SLOTS))[FILTER] = (void *)filter;
    ((void **)(void *)(base + SLOTS))[SMOOTH] = (void *)aec_k_smooth;
    ((void **)(void *)(base + SLOTS))[COPY] = (void *)aec_k_copy;
    return 0;
}
