#ifndef PTT_SCAN_H
#define PTT_SCAN_H
/* Finds, in the code of HmiMain's voice-key handler (CPxyControlElementsMFL::CPTTButton1, vtable entry 8), the
 * three functions CPPlugin's ptt_hook() calls in its place, so no per-build address table is needed.
 * The handler, for a status message (byte msg+8 == 12), calls in this order:
 *   valid(this, 0); decode(msg, this+124, 3); [tst r0,r0: returns 0 if decode did]
 *   valid(this, 1); notify(this+80, this); notify(this+112, this)
 * ptt_scan() walks the SH4 code in a straight line (no branches followed), keeps what each register holds when it
 * is one of: the handler's this or msg (plus an offset), a small constant, a PC-relative literal, or the byte at
 * msg+k; anything else is "unknown". Each call (bsr, bsrf, jsr) is recorded with its target and r4..r6 after the
 * delay slot, r0..r7 are unknown after it (SH ABI). The five calls above must follow one another exactly, with
 * the msg+8 == 12 compare before them, three different targets, and exactly one such run in the handler.
 * Anything else: no result, and CPPlugin installs no hook (BMW voice control unchanged).
 * Plain C, for the plugin (gcc 3.3.5 C++, SH4) and a host test. */

enum { PTT_UNK = 0, PTT_THIS, PTT_MSG, PTT_IMM, PTT_LIT, PTT_MSGBYTE };
typedef struct { int kind; long v; } PttVal;
typedef struct { unsigned long target; PttVal a[3]; int status_seen; unsigned next_op; } PttCall;
typedef struct { unsigned long valid, decode, notify; } PttFns;

enum {
    PTT_SCAN_OK = 0,
    PTT_SCAN_NO_STATUS = 1,   /* no "cmp/eq #12" on the byte msg+8 */
    PTT_SCAN_NO_CALLS = 2,    /* no run of the five calls */
    PTT_SCAN_TWICE = 3        /* more than one run: not taken */
};
#define PTT_SCAN_INSNS 192
#define PTT_SCAN_CALLS 64
/* Bytes the plugin lets ptt_scan read from the handler: the instructions and their literal pool (mov.l
 * @(disp,PC) reaches 1020 bytes past pc + 4). */
#define PTT_SCAN_BYTES (PTT_SCAN_INSNS * 2 + 1028)

static unsigned ptt_rd16(const unsigned char* p) { return (unsigned)p[0] | ((unsigned)p[1] << 8); }
static unsigned long ptt_rd32(const unsigned char* p) {
    return (unsigned long)p[0] | ((unsigned long)p[1] << 8) | ((unsigned long)p[2] << 16) | ((unsigned long)p[3] << 24);
}
static int ptt_is(PttVal v, int kind, long x) { return v.kind == kind && v.v == x; }

/* One instruction that is not a call, on the register state r. pc is its address. */
static void ptt_step(PttVal* r, unsigned op, unsigned long pc, const unsigned char* code, unsigned long len,
                     unsigned long vaddr, int* status_seen) {
    unsigned n = (op >> 8) & 15, m = (op >> 4) & 15;
    PttVal u = {PTT_UNK, 0};
    if ((op & 0xf00f) == 0x6003) { r[n] = r[m]; return; }                                   /* mov Rm,Rn */
    if ((op & 0xf000) == 0xe000) { r[n].kind = PTT_IMM; r[n].v = (signed char)(op & 0xff); return; } /* mov #i,Rn */
    if ((op & 0xf000) == 0x7000) {                                                         /* add #i,Rn */
        if (r[n].kind == PTT_THIS || r[n].kind == PTT_MSG || r[n].kind == PTT_IMM) r[n].v += (signed char)(op & 0xff);
        else r[n] = u;
        return;
    }
    if ((op & 0xf000) == 0xd000) {                                                         /* mov.l @(d,PC),Rn */
        unsigned long a = (pc & ~3UL) + 4 + (op & 0xff) * 4;
        if (a >= vaddr && a - vaddr + 4 <= len) { r[n].kind = PTT_LIT; r[n].v = (long)ptt_rd32(code + (a - vaddr)); }
        else r[n] = u;
        return;
    }
    if ((op & 0xf00f) == 0x6000) {                                                         /* mov.b @Rm,Rn */
        if (r[m].kind == PTT_MSG) { r[n].kind = PTT_MSGBYTE; r[n].v = r[m].v; } else r[n] = u;
        return;
    }
    if ((op & 0xf00f) == 0x600c) { if (r[m].kind == PTT_MSGBYTE) r[n] = r[m]; else r[n] = u; return; } /* extu.b */
    if ((op & 0xff00) == 0x8800) {                                                         /* cmp/eq #i,r0 */
        if (ptt_is(r[0], PTT_MSGBYTE, 8) && (op & 0xff) == 12) *status_seen = 1;
        return;
    }
    /* Instructions that write no general register: nop, rts, bra, braf, jmp, bt/bf(.s), tst, cmp, stores. */
    if (op == 0x0009 || op == 0x000b || (op & 0xf000) == 0xa000 || (op & 0xf0ff) == 0x0023 ||
        (op & 0xf0ff) == 0x402b || (op & 0xff00) == 0x8900 || (op & 0xff00) == 0x8b00 || (op & 0xff00) == 0x8d00 ||
        (op & 0xff00) == 0x8f00 || (op & 0xf00f) == 0x2008 || (op & 0xf00f) == 0x3000 || (op & 0xf00f) == 0x3002 ||
        (op & 0xf00f) == 0x3003 || (op & 0xf00f) == 0x3006 || (op & 0xf00f) == 0x3007 || (op & 0xf00c) == 0x2000 ||
        (op & 0xf0ff) == 0x4011 || (op & 0xf0ff) == 0x4015)
        return;
    r[n] = u;   /* anything else: Rn and r0 may have changed */
    r[0] = u;
}

/* Register state at the target of a forward conditional branch (bt, bf, bt/s, bf/s; after the delay slot for the
 * /s forms). Where the code before the target ends in bra, braf or jmp (the target is reached only by that branch),
 * the straight-line walk takes r0..r7 from it that it has lost (unknown): B1003-500-0947B's handler calls its error
 * function on the path before the msg+8 compare, and r5 (msg) is known again only through the branch around that
 * call. r8..r15 and registers the walk still knows are never taken from it. */
#define PTT_SCAN_SNAPS 16
typedef struct { unsigned long pc; PttVal r[16]; } PttSnap;

/* code: the handler's bytes as mapped at vaddr, len of them readable. 0 and *out set when found.
 * dec_n: decode's third argument, decode(msg, this+124, dec_n); PTT_DEC_2ARG for a two-argument decode(msg, this+124)
 * (r6 left unknown: CRotarySteps' byte decoder), which keeps the two kinds of handler apart. */
enum { PTT_DEC_2ARG = -1 };
static int ptt_scan_dec(const unsigned char* code, unsigned long len, unsigned long vaddr, PttFns* out, int dec_n) {
    PttVal r[16];
    PttCall calls[PTT_SCAN_CALLS];
    PttSnap snaps[PTT_SCAN_SNAPS];
    unsigned nc = 0, ns = 0, i, k;
    int status_seen = 0, found = 0, any_status = 0;
    int dead = 0;                     /* 2: an unconditional jump, 1: its delay slot done, the next pc is not fallen into */
    unsigned long snap_after = 0;     /* a bt/s or bf/s: take the state for this target once its delay slot is done */
    for (k = 0; k < 16; ++k) { r[k].kind = PTT_UNK; r[k].v = 0; }
    r[4].kind = PTT_THIS;
    r[5].kind = PTT_MSG;
    for (i = 0; i < PTT_SCAN_INSNS && 2 * i + 2 <= len; ++i) {
        unsigned long pc = vaddr + 2 * i;
        unsigned op = ptt_rd16(code + 2 * i);
        unsigned n = (op >> 8) & 15;
        unsigned long target = 0;
        int call = 0, have_target = 0;
        if (dead == 1) {   /* only r0..r7 (what a call leaves unknown), only where the walk lost them: never r8..r15 */
            for (k = 0; k < ns; ++k)
                if (snaps[k].pc == pc) {
                    unsigned q;
                    for (q = 0; q < 8; ++q) if (r[q].kind == PTT_UNK) r[q] = snaps[k].r[q];
                    break;
                }
            dead = 0;
        } else if (dead == 2) dead = 1;
        if ((op & 0xf900) == 0x8900 && (op & 0x80) == 0) {                                 /* bt, bf, bt/s, bf/s forward */
            unsigned long t = pc + 4 + (op & 0xff) * 2;
            if ((op & 0x0400) == 0) {                                                      /* no delay slot: now */
                if (ns < PTT_SCAN_SNAPS) { snaps[ns].pc = t; for (k = 0; k < 16; ++k) snaps[ns].r[k] = r[k]; ++ns; }
            } else snap_after = t;
        }
        if ((op & 0xf000) == 0xa000 || (op & 0xf0ff) == 0x0023 || (op & 0xf0ff) == 0x402b) dead = 2;   /* bra, braf, jmp */
        if ((op & 0xf0ff) == 0x0003) {                                                     /* bsrf Rn */
            call = 1;
            if (r[n].kind == PTT_LIT) { target = (pc + 4 + (unsigned long)r[n].v) & 0xffffffffUL; have_target = 1; }
        } else if ((op & 0xf0ff) == 0x400b) {                                              /* jsr @Rn */
            call = 1;
            if (r[n].kind == PTT_LIT) { target = (unsigned long)r[n].v & 0xffffffffUL; have_target = 1; }
        } else if ((op & 0xf000) == 0xb000) {                                              /* bsr */
            long d = (long)(op & 0xfff);
            if (d & 0x800) d -= 0x1000;
            call = 1; target = (pc + 4 + d * 2) & 0xffffffffUL; have_target = 1;
        }
        if (call || op == 0x000b) {                                                        /* the delay slot first */
            if (2 * i + 4 <= len) ptt_step(r, ptt_rd16(code + 2 * i + 2), pc + 2, code, len, vaddr, &status_seen);
        }
        if (call) {
            if (nc < PTT_SCAN_CALLS) {
                PttCall* c = &calls[nc++];
                c->target = have_target ? target : 0;
                c->a[0] = r[4]; c->a[1] = r[5]; c->a[2] = r[6];
                c->status_seen = status_seen;
                c->next_op = 2 * i + 6 <= len ? ptt_rd16(code + 2 * i + 4) : 0;
            }
            for (k = 0; k < 8; ++k) { r[k].kind = PTT_UNK; r[k].v = 0; }
            ++i;
            continue;
        }
        if (op == 0x000b) break;                                                           /* rts: the end */
        {
            unsigned long take = (op & 0xfd00) == 0x8d00 ? 0 : snap_after;   /* the /s branch itself: its slot comes next */
            ptt_step(r, op, pc, code, len, vaddr, &status_seen);
            if (take) {
                if (ns < PTT_SCAN_SNAPS) { snaps[ns].pc = take; for (k = 0; k < 16; ++k) snaps[ns].r[k] = r[k]; ++ns; }
                snap_after = 0;
            }
        }
    }
    for (i = 0; i + 5 <= nc; ++i) {
        const PttCall* c = &calls[i];
        if (!c[0].target || !c[1].target || !c[3].target) continue;
        if (!(ptt_is(c[0].a[0], PTT_THIS, 0) && ptt_is(c[0].a[1], PTT_IMM, 0))) continue;
        if (!(ptt_is(c[1].a[0], PTT_MSG, 0) && ptt_is(c[1].a[1], PTT_THIS, 124))) continue;
        if (dec_n == PTT_DEC_2ARG ? c[1].a[2].kind != PTT_UNK : !ptt_is(c[1].a[2], PTT_IMM, dec_n)) continue;
        if (c[1].next_op != 0x2008) continue;                                              /* tst r0,r0 */
        if (!(c[2].target == c[0].target && ptt_is(c[2].a[0], PTT_THIS, 0) && ptt_is(c[2].a[1], PTT_IMM, 1))) continue;
        if (!(ptt_is(c[3].a[0], PTT_THIS, 80) && ptt_is(c[3].a[1], PTT_THIS, 0))) continue;
        if (!(c[4].target == c[3].target && ptt_is(c[4].a[0], PTT_THIS, 112) && ptt_is(c[4].a[1], PTT_THIS, 0))) continue;
        if (c[0].target == c[1].target || c[0].target == c[3].target || c[1].target == c[3].target) continue;
        if (!c[0].status_seen) { any_status = 1; continue; }
        ++found;
        out->valid = c[0].target;
        out->decode = c[1].target;
        out->notify = c[3].target;
    }
    if (found == 1) return PTT_SCAN_OK;
    if (found > 1) return PTT_SCAN_TWICE;
    return any_status ? PTT_SCAN_NO_STATUS : PTT_SCAN_NO_CALLS;
}
/* The voice and telephone keys (and CRotaryPress): decode(msg, this+124, 3). */
static int ptt_scan(const unsigned char* code, unsigned long len, unsigned long vaddr, PttFns* out) {
    return ptt_scan_dec(code, len, vaddr, out, 3);
}
#endif
