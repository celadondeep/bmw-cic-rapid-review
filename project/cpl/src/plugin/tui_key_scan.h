#ifndef TUI_KEY_SCAN_H
#define TUI_KEY_SCAN_H
/* Runtime discovery and verification for CPPlugin's TerminalUI hardkey hook (MENU -> CarPlay Home,
 * OPTION -> CIC Main Menu, NAV -> CarPlay Maps), with no per-build address tables:
 *
 *   1. tui_key_check_handler(): verifies that _ZTV23CTerminalUIInputHandler word 5 (+0x14) has the
 *      code shape of CTerminalUIInputHandler::handleKeyCode(this, keyCode, bPressed, bLong, steps):
 *      loads component *(this + 0x28), calls its vtable +0x20, and range-checks keys 9..14
 *      (add #-9; mov #5; cmp/hi).
 *   2. tui_key_scan_appmgr(): scans exported CHmiMainMenuL6::controllerEvent(const CHmiEvent*) for
 *      the CHmiApplicationManager::getInstance() call whose return value is immediately used to
 *      call vtable +0x18 (getActiveApp()). All matching sites in the prologue must resolve to the
 *      same target. CPPlugin then calls getInstance() and verifies *mgr == _ZTV22CHmiApplicationManager + 8
 *      before ever calling vtable +0x14 (setActiveApp(0xf)).
 *
 * Plain freestanding C for gcc 3.3.5 C++ (SH4) and host tests.
 * Uses no integer division/modulo (avoids SH4 libgcc sfunc imports). */

enum {
    TUI_SCAN_OK           = 0,
    TUI_SCAN_SHORT        = 1,  /* buffer too small */
    TUI_SCAN_NO_COMP      = 2,  /* handleKeyCode: missing *(this+0x28) / vtable+0x20 check */
    TUI_SCAN_NO_RANGE     = 3,  /* handleKeyCode: missing keys 9..14 range check */
    TUI_SCAN_NO_APPMGR    = 4,  /* controllerEvent: no getInstance()->vt[+0x18]() pattern found */
    TUI_SCAN_AMBIG_APPMGR = 5   /* controllerEvent: multiple different targets matched */
};

#define TUI_HANDLER_SCAN_INSNS 64
#define TUI_HANDLER_SCAN_BYTES (TUI_HANDLER_SCAN_INSNS * 2)

#define TUI_APPMGR_SCAN_INSNS  128
/* Instructions plus SH4 mov.l @(disp,PC) literal pool reach (up to 1020 bytes past pc + 4). */
#define TUI_APPMGR_SCAN_BYTES  (TUI_APPMGR_SCAN_INSNS * 2 + 1028)

static unsigned tui_rd16(const unsigned char* p) {
    return (unsigned)p[0] | ((unsigned)p[1] << 8);
}

static unsigned long tui_rd32(const unsigned char* p) {
    return (unsigned long)p[0] | ((unsigned long)p[1] << 8) |
           ((unsigned long)p[2] << 16) | ((unsigned long)p[3] << 24);
}

/* Verifies that code[0..len) looks like CTerminalUIInputHandler::handleKeyCode. */
static int tui_key_check_handler(const unsigned char* code, unsigned long len) {
    unsigned i;
    int saw_comp = 0, saw_vt20 = 0, saw_sub9 = 0, saw_mov5 = 0;
    unsigned comp_reg = 16, sub9_reg = 16, mov5_reg = 16;
    if (!code || len < 32) return TUI_SCAN_SHORT;
    for (i = 0; i < TUI_HANDLER_SCAN_INSNS && 2 * i + 2 <= len; ++i) {
        unsigned op = tui_rd16(code + 2 * i);
        unsigned n = (op >> 8) & 15, m = (op >> 4) & 15;
        /* mov.l @(0x28, Rm), Rn -> 0x5nma where disp = 0xa (0x28 / 4) */
        if (!saw_comp && (op & 0xf00f) == 0x500a) {
            saw_comp = 1;
            comp_reg = n;
            continue;
        }
        /* mov.l @(0x20, Rm), Rn -> 0x5nm8 (disp = 8 -> 0x20) followed shortly by jsr @Rn */
        if (saw_comp && !saw_vt20 && (op & 0xf00f) == 0x5008) {
            unsigned j;
            for (j = i + 1; j <= i + 3 && j < TUI_HANDLER_SCAN_INSNS && 2 * j + 2 <= len; ++j) {
                unsigned op2 = tui_rd16(code + 2 * j);
                if (op2 == (0x400bu | (n << 8))) {
                    saw_vt20 = 1;
                    break;
                }
            }
            (void)comp_reg;
            continue;
        }
        if (saw_vt20) {
            /* add #-9, Rn -> 0x7nf7 */
            if ((op & 0xf0ff) == 0x70f7) {
                saw_sub9 = 1;
                sub9_reg = n;
            } else if ((op & 0xf0ff) == 0xe005) {
                /* mov #5, Rn -> 0xe n 05 */
                saw_mov5 = 1;
                mov5_reg = n;
            } else if (saw_sub9 && saw_mov5 && (op & 0xf00f) == 0x3006 &&
                       n == sub9_reg && m == mov5_reg) {
                /* cmp/hi Rm, Rn -> 0x3nm6: unsigned(key - 9) > 5 (keys 9..14) */
                return TUI_SCAN_OK;
            }
        }
    }
    if (!saw_comp || !saw_vt20) return TUI_SCAN_NO_COMP;
    return TUI_SCAN_NO_RANGE;
}

/* Checks whether the instructions right after a call (starting at idx = first instruction after
 * the call's delay slot) immediately dereference r0 as a C++ object and call its vtable +0x18:
 *   [mov r0, rObj]
 *   mov.l @r0, rVt   (or @rObj, rVt)
 *   mov.l @(0x18, rVt), rFn
 *   jsr @rFn
 *   [mov rObj, r4]   (in delay slot or right before jsr)
 */
static int tui_is_vcall_18_on_r0(const unsigned char* code, unsigned long len, unsigned start_idx) {
    unsigned k;
    unsigned obj_mask = 1u << 0; /* registers holding the returned object pointer (starts with r0) */
    unsigned vt_mask = 0;        /* registers holding *obj (vptr) */
    unsigned fn_mask = 0;        /* registers holding *(vptr + 0x18) */
    int saw_jsr = 0;
    for (k = 0; k < 8 && start_idx + k < TUI_APPMGR_SCAN_INSNS && 2 * (start_idx + k) + 2 <= len; ++k) {
        unsigned op = tui_rd16(code + 2 * (start_idx + k));
        unsigned n = (op >> 8) & 15, m = (op >> 4) & 15;
        if (saw_jsr) {
            /* Delay slot of jsr @rFn: must pass obj in r4 (either already in r4 or mov rObj, r4). */
            if ((op & 0xf00f) == 0x6003 && n == 4 && (obj_mask & (1u << m))) return 1;
            if (obj_mask & (1u << 4)) return 1;
            return 0;
        }
        if ((op & 0xf00f) == 0x6003) { /* mov Rm, Rn */
            if (obj_mask & (1u << m)) obj_mask |= (1u << n); else obj_mask &= ~(1u << n);
            if (vt_mask & (1u << m)) vt_mask |= (1u << n); else vt_mask &= ~(1u << n);
            if (fn_mask & (1u << m)) fn_mask |= (1u << n); else fn_mask &= ~(1u << n);
            continue;
        }
        if ((op & 0xf00f) == 0x6002) { /* mov.l @Rm, Rn */
            int is_vt = (obj_mask & (1u << m)) != 0;
            obj_mask &= ~(1u << n);
            fn_mask &= ~(1u << n);
            if (is_vt) vt_mask |= (1u << n); else vt_mask &= ~(1u << n);
            continue;
        }
        if ((op & 0xf00f) == 0x5006) { /* mov.l @(0x18, Rm), Rn (disp = 6 -> 0x18) */
            int is_fn = (vt_mask & (1u << m)) != 0;
            obj_mask &= ~(1u << n);
            vt_mask &= ~(1u << n);
            if (is_fn) fn_mask |= (1u << n); else fn_mask &= ~(1u << n);
            continue;
        }
        if ((op & 0xf0ff) == 0x400b) { /* jsr @Rn */
            if (fn_mask & (1u << n)) {
                saw_jsr = 1;
                continue;
            }
            return 0;
        }
        if (op == 0x0009) continue; /* nop */
        return 0;
    }
    return 0;
}

/* Scans CHmiMainMenuL6::controllerEvent at vaddr for CHmiApplicationManager::getInstance(). */
static int tui_key_scan_appmgr(const unsigned char* code, unsigned long len, unsigned long vaddr,
                               unsigned long* out_get_inst) {
    unsigned long lit[16];
    unsigned char lit_ok[16];
    unsigned i, k;
    unsigned long found = 0;
    int matches = 0;
    if (out_get_inst) *out_get_inst = 0;
    if (!code || len < 32) return TUI_SCAN_SHORT;
    for (k = 0; k < 16; ++k) { lit[k] = 0; lit_ok[k] = 0; }

    for (i = 0; i < TUI_APPMGR_SCAN_INSNS && 2 * i + 2 <= len; ++i) {
        unsigned long pc = vaddr + 2UL * i;
        unsigned op = tui_rd16(code + 2 * i);
        unsigned n = (op >> 8) & 15;
        unsigned long target = 0;
        int is_call = 0, have_target = 0;

        if ((op & 0xf0ff) == 0x0003) { /* bsrf Rn */
            is_call = 1;
            if (lit_ok[n]) { target = (pc + 4UL + lit[n]) & 0xffffffffUL; have_target = 1; }
        } else if ((op & 0xf0ff) == 0x400b) { /* jsr @Rn */
            is_call = 1;
            if (lit_ok[n]) { target = lit[n] & 0xffffffffUL; have_target = 1; }
        } else if ((op & 0xf000) == 0xb000) { /* bsr disp12 */
            long d = (long)(op & 0xfff);
            if (d & 0x800) d -= 0x1000;
            is_call = 1;
            target = (pc + 4UL + (unsigned long)(d * 2L)) & 0xffffffffUL;
            have_target = 1;
        }

        if (is_call) {
            /* Delay slot is at i + 1; check instructions starting at i + 2. */
            if (have_target && target >= 0x08000000UL && target < 0x0a000000UL && (target & 1UL) == 0 &&
                tui_is_vcall_18_on_r0(code, len, i + 2)) {
                if (matches == 0) found = target;
                else if (found != target) return TUI_SCAN_AMBIG_APPMGR;
                ++matches;
            }
            for (k = 0; k < 8; ++k) lit_ok[k] = 0; /* SH ABI caller-saved */
            ++i; /* skip delay slot */
            continue;
        }
        if (op == 0x000b) break; /* rts */
        if ((op & 0xf000) == 0xd000) { /* mov.l @(disp,PC), Rn */
            unsigned long a = (pc & ~3UL) + 4UL + (unsigned long)(op & 0xff) * 4UL;
            if (a >= vaddr && a - vaddr + 4UL <= len) {
                lit[n] = tui_rd32(code + (a - vaddr));
                lit_ok[n] = 1;
            } else {
                lit_ok[n] = 0;
            }
        } else if ((op & 0xf00f) == 0x6003) { /* mov Rm, Rn */
            unsigned m = (op >> 4) & 15;
            lit[n] = lit[m];
            lit_ok[n] = lit_ok[m];
        } else if (op == 0x0009 || (op & 0xf000) == 0xa000 || (op & 0xff00) == 0x8900 ||
                   (op & 0xff00) == 0x8b00 || (op & 0xff00) == 0x8d00 || (op & 0xff00) == 0x8f00 ||
                   (op & 0xf00f) == 0x2008 || (op & 0xf00f) == 0x3000 || (op & 0xf00c) == 0x2000) {
            /* nop / branches / comparisons / stores: no register written */
        } else {
            lit_ok[n] = 0;
            lit_ok[0] = 0;
        }
    }
    if (matches == 0) return TUI_SCAN_NO_APPMGR;
    if (out_get_inst) *out_get_inst = found;
    return TUI_SCAN_OK;
}

#endif
