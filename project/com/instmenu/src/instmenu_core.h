/* instmenu_core.h: the parts of the install menu that need no QNX, no screen and no
 * HmiMain: finding the iDrive controller in HmiMain's memory through two callbacks
 * (read, write), reading the knob, muting HmiMain's own handling of it, the menu's
 * state and the progress lines. instmenu.c gives the callbacks /proc/<pid>/as.
 *
 * Where the knob is (these names are in every HmiMain's .dynsym). HmiMain has two kinds of
 * controller object, each with a gate (int, the simple power mode: it acts on the knob only
 * while that is 3, 4 or 5) and a pointer to the proxy that holds the values last received:
 *
 *   CMainMenuCCSController, the car's iDrive controller (ZBE, through the gateway). Gate and
 *     proxy offsets and the members' offsets in the proxy differ between builds: they are read
 *     from the code of onCCSRotaryEncoder and onCCSPushButton (both must agree).
 *     gate-8, gate-4: int, the sender and receiver it takes messages of.
 *     CPxyCentralControlSystem::CccsRotaryEncoder member:
 *       +0x7c int sender, +0x80 int receiver, +0x84 byte handle (0xff: none), +0x86 uint16
 *       position, +0x8c int group (0x1e = the knob)
 *     Until the first turn after HmiMain's start nothing is received (handle 0xff). The position
 *     the knob then counts from is the one HmiMain set it to: the object's pointer 0x14 after the
 *     proxy's leads to it (uint16 start, uint16 number of positions, 0 = no limit).
 *     CPxyCentralControlSystem::CccsPushButton member:
 *       +0x7c, +0x80, +0x84 as above, +0x88 int state (0 up, 1 down, 2 held, 3 as before),
 *       +0x8c int tilt, +0x90 int group (0x1e = the knob's push), +0x94 int button mask
 *   CMainMenuECController, a controller on MOST ("ErgoCommander"; up to three objects).
 *     On cars whose knob is the other kind its values never change.
 *     The gate's offset is read from the first "mov.l @(disp,Rm),Rn" of onErgoCommanderPush
 *     and onErgoCommanderSlope (both must agree); the proxy pointer follows it.
 *     CPxyControlElementsEC +0x748  CErgoCmd1Push member:      +0x7c int, 1 = pressed
 *                           +0x7c8  CErgoCmd1CursorAbs member: +0x7e int16, absolute position
 *
 * Each member is a function proxy: its vtable pointer (symbol + 8) is its first word.
 * The proxies keep updating those values whatever the gate holds, so with the gate set to a
 * value outside 3..5 HmiMain ignores the knob and we still read it.
 */
#ifndef INSTMENU_CORE_H
#define INSTMENU_CORE_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef unsigned int im_u32;

typedef struct {
    void *ctx;
    int (*rd)(void *ctx, im_u32 addr, void *buf, im_u32 n); /* bytes read, < 0 error */
    int (*wr)(void *ctx, im_u32 addr, const void *buf, im_u32 n);
} im_io;

/* Result codes, also the log's and the screen's words. */
enum {
    IM_OK = 0,
    IM_ERR_READ = -1,      /* a read of HmiMain's memory failed */
    IM_ERR_ELF = -2,       /* no ELF header or dynamic section at HmiMain's base */
    IM_ERR_SYMBOL = -3,    /* a needed symbol is not in HmiMain's .dynsym */
    IM_ERR_GATE = -4,      /* the gate offset could not be read from HmiMain's code */
    IM_ERR_NOT_FOUND = -5, /* no controller object in HmiMain's writable memory */
    IM_ERR_WRITE = -6,     /* the gate could not be written or did not read back */
    IM_ERR_STATE = -7      /* the gate no longer holds what we expect */
};

#define IM_EC_PUSH_MEMBER 0x748u
#define IM_EC_CURSOR_MEMBER 0x7c8u
#define IM_EC_PUSH_VALUE 0x7cu
#define IM_EC_CURSOR_VALUE 0x7eu
#define IM_CCS_VALUES 0x7cu /* a CCS member's values start here */
#define IM_CCS_KNOB 0x1eu   /* the group that is the knob itself */
#define IM_CCS_RANGE 0x14u  /* from the proxy's pointer to the range's, where the turn member is at ... */
#define IM_CCS_RANGE_TURN 0x754u /* ... this offset (the builds where that was read) */
#define IM_SENTINEL 0x494d0001u /* "IM" + 1: not a power mode, so HmiMain ignores the knob */
#define IM_MAX_CTRL 8

static int im_rd32(const im_io *io, im_u32 a, im_u32 *v) {
    unsigned char b[4];
    if (io->rd(io->ctx, a, b, 4) != 4) return IM_ERR_READ;
    *v = b[0] | (b[1] << 8) | (b[2] << 16) | ((im_u32)b[3] << 24);
    return IM_OK;
}

static int im_wr32(const im_io *io, im_u32 a, im_u32 v) {
    unsigned char b[4];
    b[0] = v; b[1] = v >> 8; b[2] = v >> 16; b[3] = v >> 24;
    return io->wr(io->ctx, a, b, 4) == 4 ? IM_OK : IM_ERR_WRITE;
}

static im_u32 im_le32(const unsigned char *b) {
    return b[0] | (b[1] << 8) | (b[2] << 16) | ((im_u32)b[3] << 24);
}

/* ---- HmiMain's .dynsym, read from its memory ---- */

typedef struct {
    im_u32 hash, symtab, strtab, strsz; /* addresses in HmiMain */
    im_u32 nbucket, nchain;
} im_dynsym;

static im_u32 im_elf_hash(const char *s) {
    im_u32 h = 0, g;
    while (*s) {
        h = (h << 4) + (unsigned char)*s++;
        g = h & 0xf0000000u;
        if (g) h ^= g >> 24;
        h &= ~g;
    }
    return h;
}

/* base: where the executable's ELF header is mapped. */
static int im_dynsym_open(const im_io *io, im_u32 base, im_dynsym *d) {
    unsigned char eh[52], ph[32], dy[8];
    im_u32 phoff, i, dyn = 0, dynsz = 0, lo = 0xffffffffu, bias;
    unsigned phnum, phentsize;
    memset(d, 0, sizeof *d);
    if (io->rd(io->ctx, base, eh, sizeof eh) != (int)sizeof eh) return IM_ERR_READ;
    if (memcmp(eh, "\177ELF", 4) || eh[4] != 1 || eh[5] != 1) return IM_ERR_ELF; /* 32-bit LE */
    phoff = im_le32(eh + 28);
    phentsize = eh[42] | (eh[43] << 8);
    phnum = eh[44] | (eh[45] << 8);
    if (phentsize != 32 || !phnum || phnum > 64) return IM_ERR_ELF;
    for (i = 0; i < phnum; i++) { /* the lowest PT_LOAD is the header's own: its bias */
        if (io->rd(io->ctx, base + phoff + 32 * i, ph, 32) != 32) return IM_ERR_READ;
        if (im_le32(ph) == 1 && (im_le32(ph + 8) & ~0xfffu) < lo) lo = im_le32(ph + 8) & ~0xfffu;
    }
    if (lo == 0xffffffffu) return IM_ERR_ELF;
    bias = base - lo;
    for (i = 0; i < phnum; i++) {
        if (io->rd(io->ctx, base + phoff + 32 * i, ph, 32) != 32) return IM_ERR_READ;
        if (im_le32(ph) == 2) { dyn = im_le32(ph + 8) + bias; dynsz = im_le32(ph + 16); }
    }
    if (!dyn || !dynsz) return IM_ERR_ELF;
    for (i = 0; i + 8 <= dynsz; i += 8) {
        int tag;
        im_u32 val;
        if (io->rd(io->ctx, dyn + i, dy, 8) != 8) return IM_ERR_READ;
        tag = (int)im_le32(dy);
        val = im_le32(dy + 4);
        if (tag == 0) break;
        if (tag == 4 && !d->hash) d->hash = val + bias;
        else if (tag == 5 && !d->strtab) d->strtab = val + bias;
        else if (tag == 6 && !d->symtab) d->symtab = val + bias;
        else if (tag == 10 && !d->strsz) d->strsz = val;
    }
    if (!d->hash || !d->strtab || !d->symtab || !d->strsz) return IM_ERR_ELF;
    if (im_rd32(io, d->hash, &d->nbucket) || im_rd32(io, d->hash + 4, &d->nchain)) return IM_ERR_READ;
    if (!d->nbucket || d->nbucket > 0x100000u || d->nchain > 0x100000u) return IM_ERR_ELF;
    return IM_OK;
}

/* A defined symbol's address. The name is compared byte for byte, its terminating 0 too. */
static int im_dynsym_find(const im_io *io, const im_dynsym *d, const char *name, im_u32 *addr) {
    im_u32 len = (im_u32)strlen(name), i, steps = 0;
    unsigned char sym[16];
    char buf[128];
    if (len + 1 > sizeof buf) return IM_ERR_SYMBOL;
    if (im_rd32(io, d->hash + 8 + 4 * (im_elf_hash(name) % d->nbucket), &i)) return IM_ERR_READ;
    while (i) {
        if (i >= d->nchain || ++steps > d->nchain) return IM_ERR_ELF; /* a broken chain, not a miss */
        if (io->rd(io->ctx, d->symtab + 16 * i, sym, 16) != 16) return IM_ERR_READ;
        if (im_le32(sym) + len < d->strsz &&
            io->rd(io->ctx, d->strtab + im_le32(sym), buf, len + 1) == (int)(len + 1) &&
            !memcmp(buf, name, len + 1)) {
            if (!(sym[14] | sym[15]) || !im_le32(sym + 4)) return IM_ERR_SYMBOL; /* undefined */
            *addr = im_le32(sym + 4);
            return IM_OK;
        }
        if (im_rd32(io, d->hash + 8 + 4 * d->nbucket + 4 * i, &i)) return IM_ERR_READ;
    }
    return IM_ERR_SYMBOL;
}

/* ---- the gate offset, from the code of HmiMain's handlers ---- */

/* The displacement of the first "mov.l @(disp,Rm),Rn" (0101 nnnn mmmm dddd) in the
 * first 0x60 bytes of the function at fn: the handler's first field read is the gate. */
static int im_first_movl_disp(const im_io *io, im_u32 fn, im_u32 *disp) {
    unsigned char code[0x60];
    unsigned k;
    if (io->rd(io->ctx, fn & ~1u, code, sizeof code) != (int)sizeof code) return IM_ERR_READ;
    for (k = 0; k + 1 < sizeof code; k += 2) {
        unsigned w = code[k] | (code[k + 1] << 8);
        if ((w >> 12) == 5) {
            *disp = (w & 0xf) * 4;
            return IM_OK;
        }
    }
    return IM_ERR_GATE;
}

/* Where a CCS handler finds the proxy pointer and its member, and the gate: the first
 *   mov.l @(proxy,Rm),r4 ; mov.w @(member,PC),Rn     (member 0x700..0x8ff)
 * and the first
 *   add #0x7c,r1 ; mov.l @(gate-0x7c,r1),r1 ; add #-3,r1. */
static int im_ccs_handler(const im_io *io, im_u32 fn, im_u32 *proxy, im_u32 *member, im_u32 *gate) {
    unsigned char code[0x800];
    unsigned k;
    *proxy = *member = *gate = 0;
    if (io->rd(io->ctx, fn & ~1u, code, sizeof code) != (int)sizeof code) return IM_ERR_READ;
#define IM_W(i) ((unsigned)(code[i] | (code[(i) + 1] << 8)))
    for (k = 2; k < 0x200 && !*member; k += 2) {
        unsigned w = IM_W(k), before = IM_W(k - 2), v;
        if ((w >> 12) != 9 || (before & 0xff00) != 0x5400) continue;
        v = IM_W(k + 4 + (w & 0xff) * 2);
        if (v < 0x700 || v >= 0x900) continue;
        *member = v;
        *proxy = (before & 0xf) * 4;
    }
    for (k = 0; k + 6 <= sizeof code && !*gate; k += 2)
        if (IM_W(k) == 0x717c && (IM_W(k + 2) & 0xfff0) == 0x5110 && IM_W(k + 4) == 0x71fd)
            *gate = 0x7c + (IM_W(k + 2) & 0xf) * 4;
#undef IM_W
    return *proxy && *member && *gate ? IM_OK : IM_ERR_GATE;
}

/* ---- what the scan looks for ---- */

enum { IM_KIND_CCS = 0, IM_KIND_EC, IM_KINDS };

typedef struct {
    im_u32 vt_ctrl, vt_turn, vt_push; /* vtable pointers as objects hold them (symbol + 8) */
    im_u32 gate, proxy;               /* offsets in the controller object */
    im_u32 m_turn, m_push;            /* the members' offsets in the proxy */
} im_kind;

typedef struct { im_kind k[IM_KINDS]; } im_layout;

#define IM_SYM_CCS_CTRL "_ZTV22CMainMenuCCSController"
#define IM_SYM_CCS_TURN "_ZTVN24CPxyCentralControlSystem17CccsRotaryEncoderE"
#define IM_SYM_CCS_PUSH "_ZTVN24CPxyCentralControlSystem14CccsPushButtonE"
#define IM_SYM_CCS_ON_TURN "_ZN22CMainMenuCCSController18onCCSRotaryEncoderEP17CSvcFunctionProxy"
#define IM_SYM_CCS_ON_PUSH "_ZN22CMainMenuCCSController15onCCSPushButtonEP17CSvcFunctionProxy"
#define IM_SYM_CTRL "_ZTV21CMainMenuECController"
#define IM_SYM_PUSH "_ZTVN21CPxyControlElementsEC13CErgoCmd1PushE"
#define IM_SYM_CURSOR "_ZTVN21CPxyControlElementsEC18CErgoCmd1CursorAbsE"
#define IM_SYM_ON_PUSH "_ZN21CMainMenuECController19onErgoCommanderPushEP17CSvcFunctionProxy"
#define IM_SYM_ON_SLOPE "_ZN21CMainMenuECController20onErgoCommanderSlopeEP17CSvcFunctionProxy"

static int im_vtables(const im_io *io, const im_dynsym *d, const char *ctrl, const char *turn, const char *push,
                      im_kind *k, const char **which) {
    im_u32 a;
    int rc;
    *which = ctrl;
    if ((rc = im_dynsym_find(io, d, ctrl, &a)) != IM_OK) return rc;
    k->vt_ctrl = a + 8;
    *which = turn;
    if ((rc = im_dynsym_find(io, d, turn, &a)) != IM_OK) return rc;
    k->vt_turn = a + 8;
    *which = push;
    if ((rc = im_dynsym_find(io, d, push, &a)) != IM_OK) return rc;
    k->vt_push = a + 8;
    return IM_OK;
}

/* *which names the symbol that failed (for the log). */
static int im_layout_read(const im_io *io, im_u32 base, im_layout *l, const char **which) {
    im_dynsym d;
    im_kind *k;
    im_u32 a, g1, g2, p2;
    int rc;
    memset(l, 0, sizeof *l);
    *which = "ELF";
    if ((rc = im_dynsym_open(io, base, &d)) != IM_OK) return rc;

    k = &l->k[IM_KIND_CCS];
    if ((rc = im_vtables(io, &d, IM_SYM_CCS_CTRL, IM_SYM_CCS_TURN, IM_SYM_CCS_PUSH, k, which)) != IM_OK) return rc;
    *which = IM_SYM_CCS_ON_TURN;
    if ((rc = im_dynsym_find(io, &d, IM_SYM_CCS_ON_TURN, &a)) != IM_OK) return rc;
    if ((rc = im_ccs_handler(io, a, &k->proxy, &k->m_turn, &g1)) != IM_OK) return rc;
    *which = IM_SYM_CCS_ON_PUSH;
    if ((rc = im_dynsym_find(io, &d, IM_SYM_CCS_ON_PUSH, &a)) != IM_OK) return rc;
    if ((rc = im_ccs_handler(io, a, &p2, &k->m_push, &g2)) != IM_OK) return rc;
    *which = "CCS gate";
    if (g1 != g2 || p2 != k->proxy || k->m_turn == k->m_push) return IM_ERR_GATE;
    k->gate = g1;

    k = &l->k[IM_KIND_EC];
    if ((rc = im_vtables(io, &d, IM_SYM_CTRL, IM_SYM_CURSOR, IM_SYM_PUSH, k, which)) != IM_OK) return rc;
    *which = IM_SYM_ON_PUSH;
    if ((rc = im_dynsym_find(io, &d, IM_SYM_ON_PUSH, &a)) != IM_OK) return rc;
    if ((rc = im_first_movl_disp(io, a, &g1)) != IM_OK) return rc;
    *which = IM_SYM_ON_SLOPE;
    if ((rc = im_dynsym_find(io, &d, IM_SYM_ON_SLOPE, &a)) != IM_OK) return rc;
    if ((rc = im_first_movl_disp(io, a, &g2)) != IM_OK) return rc;
    *which = "gate";
    if (g1 != g2 || g1 < 8 || g1 > 0x3c) return IM_ERR_GATE;
    k->gate = g1;
    k->proxy = g1 + 4;
    k->m_turn = IM_EC_CURSOR_MEMBER;
    k->m_push = IM_EC_PUSH_MEMBER;
    *which = "";
    return IM_OK;
}

/* One controller found. */
#define IM_RAW_TURN 6
#define IM_RAW_PUSH 7
typedef struct {
    int kind;     /* IM_KIND_... */
    im_u32 obj;   /* the object */
    im_u32 proxy; /* its proxy */
    im_u32 gate;  /* the gate's address */
    im_u32 gate0; /* the gate's value when found */
    im_u32 saved; /* the value to put back (valid while muted) */
    int muted;
    im_u32 from, to; /* CCS: the sender and receiver it listens to */
    short pos;       /* the last position and push HmiMain would take */
    int push;
    int received;    /* CCS: pos is from a message (else the knob's start, or 0 if that is not known) */
    im_u32 raw[IM_RAW_TURN + IM_RAW_PUSH]; /* CCS: the members' values as they are, for the log */
} im_ctrl;

/* Is there a controller of kind kind at obj? (obj's first word already matched its vt_ctrl) */
static int im_check_ctrl(const im_io *io, const im_layout *l, int kind, im_u32 obj, im_ctrl *c) {
    const im_kind *k = &l->k[kind];
    im_u32 p, v;
    if (im_rd32(io, obj + k->proxy, &p) || !p || (p & 3)) return 0;
    if (im_rd32(io, p + k->m_turn, &v) || v != k->vt_turn) return 0;
    if (im_rd32(io, p + k->m_push, &v) || v != k->vt_push) return 0;
    if (im_rd32(io, obj + k->gate, &v)) return 0;
    memset(c, 0, sizeof *c);
    if (kind == IM_KIND_CCS && (im_rd32(io, obj + k->gate - 8, &c->from) || im_rd32(io, obj + k->gate - 4, &c->to))) return 0;
    c->kind = kind;
    c->obj = obj;
    c->proxy = p;
    c->gate = obj + k->gate;
    c->gate0 = v;
    return 1;
}

/* Searches the words of one memory range for the controllers' vtable pointers, through buf
 * (chunk bytes, a multiple of 4). Adds what it finds to found[*n] (at most IM_MAX_CTRL;
 * *more counts any beyond). Returns IM_ERR_READ when a chunk cannot be read: the range is
 * then left there (the caller logs it), never taken as searched. */
static int im_scan_range(const im_io *io, const im_layout *l, im_u32 addr, im_u32 size, unsigned char *buf,
                         im_u32 chunk, im_ctrl *found, int *n, int *more, im_u32 *bytes) {
    im_u32 off = 0;
    while (off < size) {
        im_u32 len = size - off < chunk ? size - off : chunk, k;
        if (io->rd(io->ctx, addr + off, buf, len) != (int)len) return IM_ERR_READ;
        *bytes += len;
        for (k = 0; k + 4 <= len; k += 4) {
            im_ctrl c;
            im_u32 w = im_le32(buf + k);
            int kind = w == l->k[IM_KIND_CCS].vt_ctrl ? IM_KIND_CCS : w == l->k[IM_KIND_EC].vt_ctrl ? IM_KIND_EC : -1;
            if (kind < 0 || !im_check_ctrl(io, l, kind, addr + off + k, &c)) continue;
            if (*n < IM_MAX_CTRL) found[(*n)++] = c;
            else (*more)++;
        }
        off += len;
    }
    return IM_OK;
}

/* ---- reading and muting the knob ---- */

/* CCS: the position and number of positions HmiMain last set the knob to. */
static int im_ccs_range(const im_io *io, const im_layout *l, const im_ctrl *c, unsigned *start, unsigned *positions) {
    const im_kind *k = &l->k[c->kind];
    im_u32 p, v;
    if (c->kind != IM_KIND_CCS || k->m_turn != IM_CCS_RANGE_TURN) return IM_ERR_NOT_FOUND;
    if (im_rd32(io, c->obj + k->proxy + IM_CCS_RANGE, &p) || !p || (p & 3) || im_rd32(io, p, &v)) return IM_ERR_READ;
    *start = v & 0xffff;
    *positions = v >> 16;
    return IM_OK;
}

/* Reads the values and updates c->pos and c->push as HmiMain would: a CCS message that is not
 * the knob's, or not from the controller this object listens to, leaves them as they were.
 * Before the first message the position is the knob's start, so that its first turn counts. */
static int im_read_knob(const im_io *io, const im_layout *l, im_ctrl *c) {
    const im_kind *k = &l->k[c->kind];
    unsigned char b[4 * IM_RAW_PUSH];
    im_u32 *t = c->raw, *p = c->raw + IM_RAW_TURN;
    int i;
    if (c->kind == IM_KIND_EC) {
        if (io->rd(io->ctx, c->proxy + k->m_turn + IM_EC_CURSOR_VALUE, b, 2) != 2) return IM_ERR_READ;
        c->pos = (short)(b[0] | (b[1] << 8));
        if (io->rd(io->ctx, c->proxy + k->m_push + IM_EC_PUSH_VALUE, b, 4) != 4) return IM_ERR_READ;
        c->push = (int)im_le32(b);
        return IM_OK;
    }
    /* each member in one read */
    if (io->rd(io->ctx, c->proxy + k->m_turn + IM_CCS_VALUES, b, 4 * IM_RAW_TURN) != 4 * IM_RAW_TURN) return IM_ERR_READ;
    for (i = 0; i < IM_RAW_TURN; i++) t[i] = im_le32(b + 4 * i);
    if (t[0] == c->from && t[1] == c->to && (t[2] & 0xff) != 0xff && t[4] == IM_CCS_KNOB) {
        c->pos = (short)(t[2] >> 16);
        c->received = 1;
    } else if (!c->received) {
        unsigned start, positions;
        if (im_ccs_range(io, l, c, &start, &positions) == IM_OK) c->pos = (short)start;
    }
    if (io->rd(io->ctx, c->proxy + k->m_push + IM_CCS_VALUES, b, 4 * IM_RAW_PUSH) != 4 * IM_RAW_PUSH) return IM_ERR_READ;
    for (i = 0; i < IM_RAW_PUSH; i++) p[i] = im_le32(b + 4 * i);
    if (p[0] == c->from && p[1] == c->to && (p[2] & 0xff) != 0xff && p[3] != 3)
        c->push = p[5] == IM_CCS_KNOB && p[6] == 1 && (p[3] == 1 || p[3] == 2);
    return IM_OK;
}

static int im_is_active_mode(im_u32 v) { return v == 3 || v == 4 || v == 5; }

/* Sets the gate to IM_SENTINEL if it holds an active mode (3..5); else HmiMain already
 * ignores the knob and nothing is written (IM_OK, muted stays 0). */
static int im_mute(const im_io *io, im_ctrl *c) {
    im_u32 v, orig;
    if (im_rd32(io, c->gate, &orig)) return IM_ERR_READ;
    if (orig == IM_SENTINEL) return c->muted ? IM_OK : IM_ERR_STATE; /* left by an earlier run */
    if (!im_is_active_mode(orig)) return IM_OK;
    if (im_wr32(io, c->gate, IM_SENTINEL)) return IM_ERR_WRITE;
    if (im_rd32(io, c->gate, &v) || v != IM_SENTINEL) return IM_ERR_WRITE;
    c->saved = orig;
    c->muted = 1;
    return IM_OK;
}

/* Called now and then while muted: if HmiMain wrote a new power mode over the sentinel,
 * take it as the value to put back and mute again. Returns 1 when that happened. */
static int im_keep_muted(const im_io *io, im_ctrl *c, int *rc) {
    im_u32 v;
    *rc = IM_OK;
    if (!c->muted) return 0;
    if (im_rd32(io, c->gate, &v)) { *rc = IM_ERR_READ; return 0; }
    if (v == IM_SENTINEL) return 0;
    if (!im_is_active_mode(v) && v == c->saved) return 0; /* seen before */
    c->saved = v;
    if (!im_is_active_mode(v)) return 1; /* HmiMain ignores the knob in this mode anyway */
    if (im_wr32(io, c->gate, IM_SENTINEL)) *rc = IM_ERR_WRITE;
    return 1;
}

/* Puts the saved value back, only if the gate still holds our sentinel. */
static int im_unmute(const im_io *io, im_ctrl *c) {
    im_u32 v;
    if (!c->muted) return IM_OK;
    if (im_rd32(io, c->gate, &v)) return IM_ERR_READ;
    if (v != IM_SENTINEL) { c->muted = 0; return IM_OK; } /* HmiMain set a mode of its own */
    if (im_wr32(io, c->gate, c->saved)) return IM_ERR_WRITE;
    if (im_rd32(io, c->gate, &v) || v != c->saved) return IM_ERR_WRITE;
    c->muted = 0;
    return IM_OK;
}

/* ---- the menu ---- */

#define IM_MAX_ITEMS 8
#define IM_RESYNC_STEPS 50 /* a bigger jump is the controller restarting its count, not a turn */

typedef struct {
    int n, sel;
    struct { int have, last_push; short last_pos; } from[IM_MAX_CTRL]; /* each controller counts on its own */
} im_menu;

enum { IM_MENU_NONE = 0, IM_MENU_MOVED = 1, IM_MENU_CHOSEN = 2 };

static void im_menu_init(im_menu *m, int n) {
    memset(m, 0, sizeof *m);
    m->n = n;
}

/* One sample of controller c's knob. Its first sample only sets where it starts; a press counts
 * when the push value turns to 1 from anything else, so a button already held when the
 * menu opens does not choose. HmiMain's own rule for a resync is kept: from 0, a jump
 * of more than one step is not a turn. */
static int im_menu_feed(im_menu *m, int c, short pos, int push) {
    int r = IM_MENU_NONE, delta;
    if (!m->from[c].have) {
        m->from[c].have = 1;
        m->from[c].last_pos = pos;
        m->from[c].last_push = push;
        return IM_MENU_NONE;
    }
    delta = (short)(pos - m->from[c].last_pos);
    if (delta && !(m->from[c].last_pos == 0 && (delta > 1 || delta < -1)) && delta <= IM_RESYNC_STEPS &&
        delta >= -IM_RESYNC_STEPS) {
        int s = m->sel + delta;
        if (s < 0) s = 0;
        if (s > m->n - 1) s = m->n - 1;
        if (s != m->sel) { m->sel = s; r = IM_MENU_MOVED; }
    }
    m->from[c].last_pos = pos;
    if (push == 1 && m->from[c].last_push != 1) r = IM_MENU_CHOSEN;
    m->from[c].last_push = push;
    return r;
}

/* ---- the knob's changes, kept from the thread that reads it to the menu ----
 * The menu can be held up for seconds; a press lasts a fraction of one. No locking here. */
#define IM_EVENTS 256

typedef struct {
    int c; /* which controller */
    short pos;
    int push;
    im_u32 raw[IM_RAW_TURN + IM_RAW_PUSH];
} im_event;

typedef struct {
    im_event e[IM_EVENTS], last[IM_MAX_CTRL]; /* last: each controller as last read */
    int n;                                    /* controllers */
    unsigned head, count, lost;               /* lost: no room, since the last restart */
} im_events;

static void im_event_of(im_event *e, int i, const im_ctrl *c) {
    memset(e, 0, sizeof *e);
    e->c = i;
    e->pos = c->pos;
    e->push = c->push;
    memcpy(e->raw, c->raw, sizeof e->raw);
}

static void im_events_put(im_events *q, const im_event *e) {
    if (q->count == IM_EVENTS) { q->lost++; return; }
    q->e[(q->head + q->count++) % IM_EVENTS] = *e;
}

/* Forgets what was not taken yet (returns how many) and starts again from each controller as it
 * is now: what the menu's first sample of it is to be. */
static int im_events_restart(im_events *q) {
    int i, dropped = (int)(q->count + q->lost);
    q->head = q->count = q->lost = 0;
    for (i = 0; i < q->n; i++) im_events_put(q, &q->last[i]);
    return dropped;
}

static void im_events_init(im_events *q, const im_ctrl *c, int n) {
    int i;
    memset(q, 0, sizeof *q);
    q->n = n;
    for (i = 0; i < n; i++) im_event_of(&q->last[i], i, &c[i]);
    im_events_restart(q);
}

/* One reading of controller i: kept when anything changed. */
static void im_events_read(im_events *q, int i, const im_ctrl *c) {
    im_event e;
    im_event_of(&e, i, c);
    if (e.pos == q->last[i].pos && e.push == q->last[i].push && !memcmp(e.raw, q->last[i].raw, sizeof e.raw)) return;
    q->last[i] = e;
    im_events_put(q, &e);
}

static int im_events_next(im_events *q, im_event *e) {
    if (!q->count) return 0;
    *e = q->e[q->head];
    q->head = (q->head + 1) % IM_EVENTS;
    q->count--;
    return 1;
}

/* Writes one line into a file the launcher reads, in place and in one write: the CIC's /tmp is
 * shared memory, where rename() fails. The launcher takes the file once it is not empty. */
static int im_write_line(const char *path, const char *line) {
    FILE *f = fopen(path, "w");
    int ok;
    if (!f) return -1;
    ok = fprintf(f, "%s\n", line) > 0;
    if (fclose(f) != 0) ok = 0;
    return ok ? 0 : -1;
}

/* ---- progress lines ----
 *   "<pct> <text>"                 bar at pct, text below
 *   "ERR <text>"                   failed (red)
 *   "EXIT"                         quit now
 *   "SEG <lo> <hi> <file> <title>" the progress of a plugin's own installer: <file> holds
 *                                  lines as above; its pct goes from lo to hi, its text
 *                                  below <title>. No file yet: lo, and the title alone. */
enum { IM_PROG_NONE = 0, IM_PROG_PCT, IM_PROG_ERR, IM_PROG_EXIT };

typedef struct {
    int kind, pct;
    char title[48], text[64];
} im_prog;

static void im_copy(char *d, const char *s, unsigned n) {
    unsigned k = 0;
    while (s[k] && s[k] != '\r' && s[k] != '\n' && k + 1 < n) { d[k] = s[k]; k++; }
    d[k] = 0;
}

static int im_clamp_pct(int p) { return p < 0 ? 0 : p > 100 ? 100 : p; }

/* A plain line (not SEG). */
static void im_parse_plain(const char *line, im_prog *p) {
    const char *sp = strchr(line, ' ');
    const char *t = sp ? sp + 1 : "";
    p->text[0] = 0;
    if (!strncmp(line, "EXIT", 4)) { p->kind = IM_PROG_EXIT; return; }
    if (!strncmp(line, "ERR", 3)) { p->kind = IM_PROG_ERR; im_copy(p->text, t, sizeof p->text); return; }
    if (line[0] < '0' || line[0] > '9') { p->kind = IM_PROG_NONE; return; }
    p->kind = IM_PROG_PCT;
    p->pct = im_clamp_pct(atoi(line));
    im_copy(p->text, t, sizeof p->text);
}

/* readline(ctx, path, buf, n): the first line of a file, 0 if there is none. */
typedef int (*im_readline_fn)(void *ctx, const char *path, char *buf, int n);

static void im_parse_progress(const char *line, im_readline_fn readline, void *ctx, im_prog *p) {
    int lo, hi, used = 0;
    char path[96], sub[128];
    p->title[0] = 0;
    if (strncmp(line, "SEG ", 4)) { im_parse_plain(line, p); return; }
    path[0] = 0;
    if (sscanf(line + 4, "%d %d %95s %n", &lo, &hi, path, &used) < 3 || !used) {
        p->kind = IM_PROG_NONE;
        return;
    }
    lo = im_clamp_pct(lo);
    hi = im_clamp_pct(hi);
    im_copy(p->title, line + 4 + used, sizeof p->title);
    if (!readline(ctx, path, sub, sizeof sub)) {
        p->kind = IM_PROG_PCT;
        p->pct = lo;
        p->text[0] = 0;
        return;
    }
    im_parse_plain(sub, p);
    if (p->kind == IM_PROG_PCT) p->pct = lo + (hi - lo) * p->pct / 100;
    else if (p->kind == IM_PROG_EXIT || p->kind == IM_PROG_NONE) { /* the plugin's own screen words */
        p->kind = IM_PROG_PCT;
        p->pct = lo;
        p->text[0] = 0;
    }
}

#endif
