/*
 * c6x_host.h: plain-C models of the TI C64x intrinsics our kernels use, so the same kernel source
 * (hscale.c, yuvpack.c) can also be compiled and tested bit-exact on a host PC.
 * On the DSP (cl6x, _TMS320C6X defined) this includes TI's <c6x.h> and nothing else.
 *
 * Semantics from the C64x instruction descriptions (SPRU732): bytes/halfwords are lanes of a 32-bit
 * word, lane 0 = least significant; long long = register pair, hi word = odd register.
 * Only what the kernels use is modelled; add a model before using another intrinsic.
 * The kernels use cl6x pragmas (MUST_ITERATE) directly; gcc ignores them.
 */
#ifndef C6X_HOST_H
#define C6X_HOST_H

#ifdef _TMS320C6X
#include <c6x.h>
#else

#include <stdint.h>
#include <string.h>

typedef uint64_t __attribute__((may_alias, aligned(1))) c6x_u64_u;
typedef uint64_t __attribute__((may_alias, aligned(8))) c6x_u64_a;
typedef uint32_t __attribute__((may_alias, aligned(1))) c6x_u32_u;
typedef uint32_t __attribute__((may_alias, aligned(4))) c6x_u32_a;
typedef uint16_t __attribute__((may_alias, aligned(2))) c6x_u16_a;

/* loads/stores as lvalues, like the TI built-ins (the aligned ones check alignment here) */
#define _mem8(p)        (*(c6x_u64_u *)(p))
#define _mem8_const(p)  (*(const c6x_u64_u *)(p))
#define _amem8(p)       (*(c6x_u64_a *)c6x_chk((const void *)(p), 8))
#define _amem8_const(p) (*(const c6x_u64_a *)c6x_chk((const void *)(p), 8))
#define _mem4(p)        (*(c6x_u32_u *)(p))
#define _mem4_const(p)  (*(const c6x_u32_u *)(p))
#define _amem4(p)       (*(c6x_u32_a *)c6x_chk((const void *)(p), 4))
#define _amem4_const(p) (*(const c6x_u32_a *)c6x_chk((const void *)(p), 4))
#define _amem2(p)       (*(c6x_u16_a *)c6x_chk((const void *)(p), 2))
#define _amem2_const(p) (*(const c6x_u16_a *)c6x_chk((const void *)(p), 2))

#include <stdlib.h>
static inline const void *c6x_chk(const void *p, unsigned a)
{
    if ((uintptr_t)p & (a - 1))
        abort();        /* an aligned access on a misaligned address: wrong on the DSP */
    return p;
}

static inline unsigned _hill(long long x) { return (unsigned)((uint64_t)x >> 32); }
static inline unsigned _loll(long long x) { return (unsigned)(uint64_t)x; }
static inline long long _itoll(unsigned hi, unsigned lo) { return (long long)(((uint64_t)hi << 32) | lo); }

static inline unsigned c6x_b(unsigned x, int i) { return (x >> (8 * i)) & 0xffu; }
static inline int c6x_h(unsigned x, int i) { return (int16_t)(x >> (16 * i)); }
static inline unsigned c6x_hu(unsigned x, int i) { return (x >> (16 * i)) & 0xffffu; }

static inline unsigned _avgu4(unsigned a, unsigned b)
{
    unsigned r = 0; int i;
    for (i = 0; i < 4; i++) r |= ((c6x_b(a, i) + c6x_b(b, i) + 1) >> 1) << (8 * i);
    return r;
}
static inline int _add4(int a, int b)
{
    unsigned r = 0; int i;
    for (i = 0; i < 4; i++) r |= ((c6x_b(a, i) + c6x_b(b, i)) & 0xffu) << (8 * i);
    return (int)r;
}
static inline int _sub4(int a, int b)
{
    unsigned r = 0; int i;
    for (i = 0; i < 4; i++) r |= ((c6x_b(a, i) - c6x_b(b, i)) & 0xffu) << (8 * i);
    return (int)r;
}
static inline unsigned _saddu4(unsigned a, unsigned b)
{
    unsigned r = 0, s; int i;
    for (i = 0; i < 4; i++) { s = c6x_b(a, i) + c6x_b(b, i); if (s > 255) s = 255; r |= s << (8 * i); }
    return r;
}
static inline int _subabs4(int a, int b)
{
    unsigned r = 0; int i, d;
    for (i = 0; i < 4; i++) { d = (int)c6x_b(a, i) - (int)c6x_b(b, i); r |= (unsigned)(d < 0 ? -d : d) << (8 * i); }
    return (int)r;
}
static inline unsigned _cmpeq2(int a, int b)
{
    return (unsigned)((c6x_h(a, 0) == c6x_h(b, 0)) | ((c6x_h(a, 1) == c6x_h(b, 1)) << 1));
}
static inline unsigned _cmpgtu4(unsigned a, unsigned b)
{
    unsigned r = 0; int i;
    for (i = 0; i < 4; i++) r |= (c6x_b(a, i) > c6x_b(b, i) ? 1u : 0u) << i;
    return r;
}
static inline unsigned _xpnd4(unsigned m)
{
    unsigned r = 0; int i;
    for (i = 0; i < 4; i++) if (m & (1u << i)) r |= 0xffu << (8 * i);
    return r;
}
static inline unsigned _maxu4(unsigned a, unsigned b)
{
    unsigned r = 0; int i;
    for (i = 0; i < 4; i++) r |= (c6x_b(a, i) > c6x_b(b, i) ? c6x_b(a, i) : c6x_b(b, i)) << (8 * i);
    return r;
}
static inline unsigned _minu4(unsigned a, unsigned b)
{
    unsigned r = 0; int i;
    for (i = 0; i < 4; i++) r |= (c6x_b(a, i) < c6x_b(b, i) ? c6x_b(a, i) : c6x_b(b, i)) << (8 * i);
    return r;
}
/* bytes -> halfwords */
static inline unsigned _unpklu4(unsigned a) { return c6x_b(a, 0) | (c6x_b(a, 1) << 16); }
static inline unsigned _unpkhu4(unsigned a) { return c6x_b(a, 2) | (c6x_b(a, 3) << 16); }
/* packs */
static inline unsigned _packl4(unsigned a, unsigned b)
{   /* a.b2 a.b0 b.b2 b.b0 (msb..lsb) */
    return c6x_b(b, 0) | (c6x_b(b, 2) << 8) | (c6x_b(a, 0) << 16) | (c6x_b(a, 2) << 24);
}
static inline unsigned _packh4(unsigned a, unsigned b)
{
    return c6x_b(b, 1) | (c6x_b(b, 3) << 8) | (c6x_b(a, 1) << 16) | (c6x_b(a, 3) << 24);
}
static inline unsigned _pack2(unsigned a, unsigned b) { return (b & 0xffffu) | (a << 16); }
static inline unsigned _packh2(unsigned a, unsigned b) { return (b >> 16) | (a & 0xffff0000u); }
static inline unsigned _packlh2(unsigned a, unsigned b) { return (b >> 16) | (a << 16); }
static inline unsigned _packhl2(unsigned a, unsigned b) { return (b & 0xffffu) | (a & 0xffff0000u); }
static inline unsigned c6x_satu8(int v) { return v < 0 ? 0u : (v > 255 ? 255u : (unsigned)v); }
static inline int c6x_sat16(int v) { return v < -32768 ? -32768 : (v > 32767 ? 32767 : v); }
/* signed halfwords of a (high) and b (low) -> 4 unsigned saturated bytes: a.h1 a.h0 b.h1 b.h0 */
static inline unsigned _spacku4(int a, int b)
{
    return c6x_satu8(c6x_h(b, 0)) | (c6x_satu8(c6x_h(b, 1)) << 8) | (c6x_satu8(c6x_h(a, 0)) << 16) |
           (c6x_satu8(c6x_h(a, 1)) << 24);
}
/* two signed words -> two saturated signed halfwords: hi = a, lo = b */
static inline int _spack2(int a, int b)
{
    return (int)(((unsigned)c6x_sat16(a) << 16) | ((unsigned)c6x_sat16(b) & 0xffffu));
}
/* halfword arithmetic */
static inline int _add2(int a, int b)
{
    return (int)((((unsigned)a + (unsigned)b) & 0xffffu) | (((unsigned)a & 0xffff0000u) + ((unsigned)b & 0xffff0000u)));
}
static inline int _sub2(int a, int b)
{
    return (int)((((unsigned)a - (unsigned)b) & 0xffffu) | (((unsigned)a & 0xffff0000u) - ((unsigned)b & 0xffff0000u)));
}
static inline int _sadd2(int a, int b)
{
    return (int)(((unsigned)c6x_sat16(c6x_h(a, 1) + c6x_h(b, 1)) << 16) |
                 ((unsigned)c6x_sat16(c6x_h(a, 0) + c6x_h(b, 0)) & 0xffffu));
}
static inline int _shr2(int a, unsigned s)
{
    s &= 31u; if (s > 16) s = 16;
    return (int)(((unsigned)((c6x_h(a, 1) >> (s > 15 ? 15 : s)) & 0xffff) << 16) |
                 ((unsigned)(c6x_h(a, 0) >> (s > 15 ? 15 : s)) & 0xffffu));
}
static inline unsigned _shru2(unsigned a, unsigned s)
{
    s &= 31u;
    if (s > 15) return 0;
    return ((c6x_hu(a, 1) >> s) << 16) | (c6x_hu(a, 0) >> s);
}
static inline int _max2(int a, int b)
{
    int h1 = c6x_h(a, 1) > c6x_h(b, 1) ? c6x_h(a, 1) : c6x_h(b, 1);
    int h0 = c6x_h(a, 0) > c6x_h(b, 0) ? c6x_h(a, 0) : c6x_h(b, 0);
    return (int)(((unsigned)h1 << 16) | ((unsigned)h0 & 0xffffu));
}
static inline int _min2(int a, int b)
{
    int h1 = c6x_h(a, 1) < c6x_h(b, 1) ? c6x_h(a, 1) : c6x_h(b, 1);
    int h0 = c6x_h(a, 0) < c6x_h(b, 0) ? c6x_h(a, 0) : c6x_h(b, 0);
    return (int)(((unsigned)h1 << 16) | ((unsigned)h0 & 0xffffu));
}
static inline int _dotp2(int a, int b) { return c6x_h(a, 0) * c6x_h(b, 0) + c6x_h(a, 1) * c6x_h(b, 1); }
static inline int _dotpn2(int a, int b) { return c6x_h(a, 1) * c6x_h(b, 1) - c6x_h(a, 0) * c6x_h(b, 0); }
/* 4 signed bytes of a times 4 unsigned bytes of b, summed */
static inline int _dotpsu4(int a, unsigned b)
{
    int r = 0, i;
    for (i = 0; i < 4; i++) r += (int)(int8_t)c6x_b((unsigned)a, i) * (int)c6x_b(b, i);
    return r;
}
static inline unsigned _dotpu4(unsigned a, unsigned b)
{
    unsigned r = 0; int i;
    for (i = 0; i < 4; i++) r += c6x_b(a, i) * c6x_b(b, i);
    return r;
}
/* 4 unsigned byte products as 4 halfwords: lo word = products of bytes 0,1; hi word = bytes 2,3 */
static inline long long _mpyu4ll(unsigned a, unsigned b)
{
    unsigned lo = (c6x_b(a, 0) * c6x_b(b, 0)) | ((c6x_b(a, 1) * c6x_b(b, 1)) << 16);
    unsigned hi = (c6x_b(a, 2) * c6x_b(b, 2)) | ((c6x_b(a, 3) * c6x_b(b, 3)) << 16);
    return _itoll(hi, lo);
}
/* signed halfword products as two words: lo = a.h0*b.h0, hi = a.h1*b.h1 */
static inline long long _mpy2ll(int a, int b)
{
    return _itoll((unsigned)(c6x_h(a, 1) * c6x_h(b, 1)), (unsigned)(c6x_h(a, 0) * c6x_h(b, 0)));
}
/* 16x16 multiplies of the low halfwords: MPY (signed x signed), MPYSU (signed x unsigned) */
static inline int _mpy(int a, int b) { return c6x_h((unsigned)a, 0) * c6x_h((unsigned)b, 0); }
static inline int _mpysu(int a, unsigned b) { return c6x_h((unsigned)a, 0) * (int)c6x_hu(b, 0); }
static inline unsigned _shlmb(unsigned a, unsigned b) { return (b << 8) | (a >> 24); }
static inline unsigned _shrmb(unsigned a, unsigned b) { return (b >> 8) | (a << 24); }
static inline unsigned _swap4(unsigned a)
{
    return ((a & 0x00ff00ffu) << 8) | ((a & 0xff00ff00u) >> 8);
}
static inline unsigned _rotl(unsigned a, unsigned s) { s &= 31u; return s ? (a << s) | (a >> (32 - s)) : a; }
static inline unsigned _lmbd(unsigned bit, unsigned x)
{
    unsigned n = 0; int i;
    for (i = 31; i >= 0; i--) { if (((x >> i) & 1u) == (bit & 1u)) break; n++; }
    return n;
}
static inline unsigned _bitr(unsigned x)
{
    unsigned r = 0; int i;
    for (i = 0; i < 32; i++) r |= ((x >> i) & 1u) << (31 - i);
    return r;
}
static inline int _abs(int x) { return x < 0 ? (x == INT32_MIN ? INT32_MAX : -x) : x; }
static inline unsigned _extu(unsigned x, unsigned l, unsigned r) { return (x << l) >> r; }
static inline int _ext(int x, unsigned l, unsigned r) { return (int)((unsigned)x << l) >> r; }
static inline unsigned _deal(unsigned x)
{   /* even bits to the low half, odd bits to the high half */
    unsigned r = 0; int i;
    for (i = 0; i < 16; i++) { r |= ((x >> (2 * i)) & 1u) << i; r |= ((x >> (2 * i + 1)) & 1u) << (16 + i); }
    return r;
}
#endif /* _TMS320C6X */
#endif /* C6X_HOST_H */
