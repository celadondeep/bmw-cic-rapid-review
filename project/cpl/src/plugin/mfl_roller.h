/* Steering wheel with a scroll wheel (F-series): turn = next / previous, push = play / pause by default (buttons.txt).
 *
 * HmiMain's proxies CPxyControlElementsMFL::CRotarySteps and ::CRotaryPress (MOST FBlock 0x15 instance 02, functions
 * C30 and C31). Same shape as the skip keys' proxies: handler in vtable entry 8, its getter 0x50 bytes before it, the
 * decoded value at this + 124. Read in HmiMain B1107-501-1123B:
 *   CRotarySteps  one byte: 0x7f = no step, above it steps up, below it steps down, 0xff = no value (at start)
 *                 (CICControlElementsMFLController::onRotaryStepsStatus: byte - 127)
 *   CRotaryPress  one word: 1 pushed, 0 let go
 *
 * Pure logic and code checks, no HmiMain calls. */
#ifndef CPL_MFL_ROLLER_H
#define CPL_MFL_ROLLER_H

enum {
    ROLLER_QUIET_MS = 350,    /* steps closer together than this are one turn of the wheel: one track */
    ROLLER_OWNER_MS = 1000,   /* a message reaches several proxy instances: only one is listened to */
    ROLLER_PUSH_MS = 700      /* a longer push is a hold */
};
enum { ROLLER_NONE = 0, ROLLER_DOWN = 1, ROLLER_UP = 2, ROLLER_SHORT_PUSH = 3, ROLLER_LONG_PUSH = 4 };

struct RollerOwner { const void* self; unsigned long ms; };
struct Roller {
    RollerOwner turn, push;
    int dir; unsigned long step_ms;
    int step;                 /* the last message's direction, flick or not: 1 up, -1 down, 0 none (or another instance's) */
    int down; unsigned long down_ms;
};

static int roller_owner(RollerOwner* o, const void* self, unsigned long now) {
    if (o->self != self && o->self && now - o->ms < (unsigned long)ROLLER_OWNER_MS) return 0;
    o->self = self; o->ms = now;
    return 1;
}
/* Steps in a CRotarySteps byte: above 0 up, below 0 down. */
static int roller_steps(unsigned raw) { return raw == 0xff ? 0 : (int)(raw & 0xff) - 127; }

/* ROLLER_DOWN / ROLLER_UP once for each flick; r->step has every message's direction. */
static int roller_turn(Roller* r, const void* self, unsigned raw, unsigned long now) {
    r->step = 0;
    if (!roller_owner(&r->turn, self, now)) return ROLLER_NONE;
    int n = roller_steps(raw);
    if (!n) return ROLLER_NONE;
    int dir = n > 0 ? 1 : -1;
    int same = r->dir == dir && now - r->step_ms < (unsigned long)ROLLER_QUIET_MS;
    r->dir = dir; r->step_ms = now; r->step = dir;
    if (same) return ROLLER_NONE;
    return dir > 0 ? ROLLER_UP : ROLLER_DOWN;
}
static int roller_push(Roller* r, const void* self, int v, unsigned long now) {
    if (!roller_owner(&r->push, self, now)) return ROLLER_NONE;
    if (v == 1) {
        if (!r->down) { r->down = 1; r->down_ms = now; }
        return ROLLER_NONE;
    }
    if (v != 0 || !r->down) return ROLLER_NONE;
    r->down = 0;
    return now - r->down_ms < (unsigned long)ROLLER_PUSH_MS ? ROLLER_SHORT_PUSH : ROLLER_LONG_PUSH;
}

enum { ROLLER_GETTER_BYTES = 0x50 };
/* The handler and its getter are the code described above. h: the handler, readable from h - 0x50 to h + 0x20. */
static int roller_code_ok(const unsigned short* h, int push) {
    static const unsigned short kHead[6] = {0x2f86, 0x2f96, 0x2fc6, 0x2fe6, 0x4f22, 0xc700};
    static const unsigned short kByte[3] = {0x717c, 0x6110, 0x2910};   /* add #124,r1; mov.b @r1,r1; mov.b r1,@r9 */
    static const unsigned short kWord[3] = {0x7140, 0x511f, 0x2912};   /* add #64,r1; mov.l @(60,r1),r1; mov.l r1,@r9 */
    const unsigned short* g = h - ROLLER_GETTER_BYTES / 2;
    for (int i = 0; i < 6; ++i) {
        unsigned short m = i == 5 ? 0xff00 : 0xffff;
        if ((h[i] & m) != kHead[i] || (g[i] & m) != kHead[i]) return 0;
    }
    if (h[12] != 0x6110 || h[14] != 0x880c) return 0;                  /* mov.b @r1,r1 (msg + 8); cmp/eq #12,r0 */
    const unsigned short* want = push ? kWord : kByte;
    for (int i = 0; i < 3; ++i) if (g[23 + i] != want[i]) return 0;
    return 1;
}
#endif
