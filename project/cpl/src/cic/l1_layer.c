/* Hardware layer L1 (gf 6) for the native 1280x480 picture (libcicplay, inside HmiMain). l1_layer.h says what
 * it is for.
 *
 *  - Own libgf objects, made once per process: a device (gf_dev_attach, not rgb_route.c's), display 0, gf layer 6
 *    attached PASSIVE (flag 1: an active attach is refused, layermanager owns all 8), the capture unit 0 (local only).
 *  - L1_NSURF (3) 1280x480 UYVY layer surfaces (format 0x1002110, stride 2560), all from zone 2, else all from
 *    zone 1 (zone 0 holds the capture buffer and has room for one); freed once the DSP is idle after a stop.
 *  - Take (plugin, its list {CPL_L1_CID_NONE} shown): unbind the capture once (a fake layer {display 0, index -1}:
 *    gf_vcap_bind_to_layer(NULL) faults), then re-assert. Re-assert = surface, viewports 0,0,1279,479, colour,
 *    blending off, enable, gf_layer_update: after each flip, each show list (ours and HmiMain's, through the hook)
 *    and every g_l1t.timer_ms, because each show disables gf 6 and a root geometry change puts L1 back in capture mode.
 *  - Hand-back (every way out; idempotent): re-asserts off, L1 disabled, the capture bound back
 *    (gf_vcap_bind_to_layer(real gf 6) + gf_vcap_update), retried while it fails.
 *  - HmiMain's lmgrShowDisplayables import (its GOT slot, by name, through the link map): a list with cid 28 hands
 *    back BEFORE the original call and blocks L1 until HmiMain has shown lists without 28 for g_l1t.unblock_ms; any
 *    other list on display 0 is followed by a re-assert while taken. No slot found: no L1.
 *  - The first picture (l1_arm): the flip thread shows the list {CPL_L1_CID_NONE} and takes L1 itself, over its own
 *    layermanager connection, so that it does not wait for the plugin's next job in HmiMain's executor. Until that job
 *    comes, a list of HmiMain's over ours is answered with ours in the hook, and after a give-back ours comes up again
 *    from the flip thread once the plugin's checks allow it (l1_layer.h, l1_arm).
 *  - Process exit (atexit) and fatal signals (chained to the handler that was there) hand back too.
 *  - L1M / L1DA / L1EM: devg-carmine's carmine_layer_set_surface (0x22f60) never sets L1M.L1C (8 bpp) and
 *    unconditionally ORs 3 into L1's L1EM shadow (piVar13[6]), permanently latching L1EM.CAOFS = 2 (+2 bytes/line,
 *    swapping Cb/Cr and shifting luma 1 px left) on every later carmine_layer_program(L1), breaking reversing camera
 *    colours for the rest of the boot. So gf_layer_set_surfaces is never called on L1: Carmine display 0's register
 *    page (BAR3 + 0x100000) is mapped at set-up, checked by HDP, and after each gf_layer_update(NO_WAIT_VSYNC) we
 *    write L1DA, L1DA2, L1M_OURS and DCM2 = 3 directly via BAR3 before vsync latches.
 *  - Register flips: after the take, a picture is flipped by L1DA, L1DA2, L1M_OURS and RUF alone, the VRAM offsets
 *    computed at surface_check() and verified once applied; the timer only checks the registers; the driver is called
 *    again only when L1 is no longer ours (disabled, capture mode) or for HmiMain's and our own lists. */
#include <dlfcn.h>
#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifdef __QNXNTO__
#include <sys/mman.h>
#endif

#include "cp_log.h"
#include "cpl_paths.h"
#include "l1_layer.h"
#include "rgb_mailbox.h"

#undef TAG
#define TAG "l1"
#define L1_GF_LIB "/usr/lib/libgf.so.1"
#define L1_LMGR_LIB "/usr/lib/libproject_qnxapp_collect_srvlayermanager_client.so"
#define L1_CID_VIDEO 28
#define L1_CID_MENU 256               /* HmiMain's own surface */
#define L1_SHOW_NAME "lmgrShowDisplayables"

struct l1_timing g_l1t = {100, 1000, 60000, 1000, 20, 300};
struct l1_api g_l1api;

/* ---------------- ELF, for the hook ---------------- */
/* The first fields of QNX's struct link_map (sys/link.h) and glibc's are these four. */
struct l1_link {
    uintptr_t l_addr;
    char *l_name;
    void *l_ld;
    struct l1_link *l_next;
};
struct l1_rdebug {
    int r_version;
    struct l1_link *r_map;
};
#if UINTPTR_MAX > 0xffffffffu
typedef struct { int64_t tag; uint64_t val; } l1_dyn;
typedef struct { uint32_t name; unsigned char info, other; uint16_t shndx; uint64_t value, size; } l1_elfsym;
typedef struct { uint64_t off, info; int64_t addend; } l1_rela;
typedef struct { uint64_t off, info; } l1_rel;
#define L1_R_SYM(i) ((uint32_t)((i) >> 32))
#define L1_R_TYPE(i) ((uint32_t)((i) & 0xffffffffu))
#else
typedef struct { int32_t tag; uint32_t val; } l1_dyn;
typedef struct { uint32_t name, value, size; unsigned char info, other; uint16_t shndx; } l1_elfsym;
typedef struct { uint32_t off, info; int32_t addend; } l1_rela;
typedef struct { uint32_t off, info; } l1_rel;
#define L1_R_SYM(i) ((uint32_t)((i) >> 8))
#define L1_R_TYPE(i) ((uint32_t)((i) & 0xffu))
#endif
#if defined(__sh__)
#define L1_R_JMP_SLOT 164u              /* R_SH_JMP_SLOT (HmiMain's import on B1009-500-1019C and B1107-501-1121A) */
#define L1_R_GLOB_DAT 163u
#else                                   /* x86 / x86-64: the host tests */
#define L1_R_JMP_SLOT 7u
#define L1_R_GLOB_DAT 6u
#endif
enum { L1_DT_NULL = 0, L1_DT_PLTRELSZ = 2, L1_DT_STRTAB = 5, L1_DT_SYMTAB = 6, L1_DT_RELA = 7, L1_DT_RELASZ = 8,
       L1_DT_RELAENT = 9, L1_DT_REL = 17, L1_DT_RELSZ = 18, L1_DT_RELENT = 19, L1_DT_PLTREL = 20, L1_DT_JMPREL = 23 };

/* ---------------- state ---------------- */
enum { A_TAKE, A_FLIP, A_HMI, A_OWN, A_TIMER, A_N };
/* l1_arm: not armed, waiting for a picture, our list shown, given back, taken over by the plugin (its list, menu alpha 0) */
enum { AUTO_OFF, AUTO_ARMED, AUTO_SHOWN, AUTO_BACK, AUTO_HELD };
static const char *const k_assert_name[A_N] = {"take", "flip", "HmiMain show", "own show", "timer"};

static pthread_mutex_t g_l1m = PTHREAD_MUTEX_INITIALIZER;   /* every libgf call and the fields of L1S */
static struct {
    int api_ok, api_tried;
    gf_handle dev, disp, layer, vcap;
    int objs;                        /* dev, display, layer, vcap made */
    const char *objs_fail;
    struct l1_surface s[L1_NSURF];
    int nsurf, zone;
    /* hook */
    int hook;                        /* 1 installed, -1 failed for good, 0 not tried */
    lmgr_show_fn real_show;
    unsigned hook_slots;
    /* route */
    int mode_on;                     /* surfaces made for the route (until l1_surfaces_free) */
    int want;                        /* the plugin holds the screen with L1 */
    int asserting;                   /* taken: re-asserts on */
    int unbound;                     /* our unbind is in effect */
    int blocked, paused;
    int nopic;                       /* surfaces made, no DSP picture in them yet: a take waits for the first */
    int last_list_28;                /* HmiMain's latest list on display 0 had cid 28 */
    int disable_pending;             /* the hand-back's gf_layer_update failed: tried again in l1_tick */
    long long last28_ms, last_no28_ms, last_assert_ms, retry_ms;
    int front;
    uint32_t ycc;
    int full_warned;                 /* l1.colour.full_out logged in this route */
    int handlers;                    /* atexit + signals installed */
    volatile uint32_t *regs;         /* Carmine display 0's register page (L1M / L1DA / L1EM), for the process */
    int l1c_logged, l1em_logged;
    unsigned long l1c_fixes, l1c_joined, stats_l1c;
    unsigned long hmi_shows;             /* HmiMain's lists on display 0 through the hook (cicplay_l1_hmi_shows) */
    /* the first picture without the plugin (l1_arm) */
    volatile int autost;                 /* AUTO_* */
    l1_auto_fn auto_fn;
    int lmgr_conn;                       /* the flip thread's layermanager connection: 1 there, 0 none */
    unsigned long auto_shows;            /* hmi_shows when our list went up: the same: ours is still shown */
    long long auto_ms;                   /* auto_fn last asked then */
    /* Our list up again without the plugin's job (AUTO_BACK: the flip thread's own show given back by it or by a cid 28
     * list): allowed until l1_take, l1_handback or l1_auto_end. auto_fn has said yes since again_yes_ms (0: not); it has
     * to for again_hold ms (doubled by a quick give-back, AUTO_AGAIN_*). auto_up_ms: when ours last went up. */
    volatile int again;
    long long again_yes_ms, auto_up_ms;
    unsigned again_hold;
    unsigned long agains, answers, answer_fails;   /* shown again from AUTO_BACK; HmiMain's lists answered with ours */
    int menu_off;                        /* HmiMain's menu surface has alpha 0 for the plugin's list (l1_take .. l1_handback) */
    uint32_t ycc_saved[6];               /* L1YCR0..L1YCB1 applied before our take (the camera's matrix) */
    int ycc_have, ycc_logged;
    long long post_ms;                   /* l1_tick logs L1's applied state then (after a hand-back, a cid 28 list) */
    const char *post_why;
    int post_logged;
    /* register flips: L1's VRAM address per surface, verified at take */
    int regflip, regflip_logged, ruf_logged;
    int learn_left, learn_logged, applied_logged;   /* addresses computed, checked after a driver update */
    uint32_t da[L1_NSURF];
    /* L1's window: the width of the picture in the front surface, centred. l1_flip sets it with the surface it
     * flips to, so l1c_locked and regs_put_locked write both in the same register update (one vsync). 0 / 0 is the
     * full screen (0 / 479 << 16 | 1280, the driver's own values for our 1279x479 viewports). */
    uint32_t win_wp, win_ws;
    /* The stream's width from its SPS (l1_set_width, screen thread, one aligned store, no lock): used for the
     * window only when the DSP does not report its pictures' width (CPR_YCC_W 0: a DSP build without it). */
    volatile unsigned sps_w;
    int ruf_late;                    /* the last RUF wait ended without the hardware applying the registers */
    unsigned long rflips, rflip_gf, reg_fixes, ruf_timeouts, stats_rflips, late_flips;
    double ruf_max_ms;
    /* counters */
    unsigned long asserts[A_N], upd_errs, handbacks, blocks, bind_fails, takes;
    double upd_max_ms;
    long long stats_t0;
    unsigned long stats_asserts[A_N];
} L1S;

static long long l1_now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long long)t.tv_sec * 1000LL + t.tv_nsec / 1000000L;
}

static double l1_now_msf(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec * 1000.0 + (double)t.tv_nsec / 1e6;
}

/* ---------------- libraries ---------------- */
static void *l1_sym(void *lib, const char *name, int *missing)
{
    void *p = dlsym(lib, name);
    if (!p) {
        LOGE(TAG, "l1.load.symbol: %s not found", name);
        (*missing)++;
    }
    return p;
}

static int l1_load(void)
{
    void *gf, *lm;
    int missing = 0;
    if (L1S.api_ok)
        return 0;
    if (L1S.api_tried)
        return -1;
    L1S.api_tried = 1;
    if (g_l1api.dev_attach && g_l1api.vcap_update && g_l1api.show) {   /* the host test filled it */
        L1S.api_ok = 1;
        return 0;
    }
    gf = dlopen(L1_GF_LIB, RTLD_NOW);
    lm = dlopen(L1_LMGR_LIB, RTLD_NOW);
    if (!gf || !lm) {
        LOGE(TAG, "l1.load.dlopen: %s %s, %s %s", L1_GF_LIB, gf ? "ok" : "missing", L1_LMGR_LIB, lm ? "ok" : "missing");
        return -1;
    }
#define SYM(dst, lib, name) (dst = (__typeof__(dst))l1_sym(lib, name, &missing))
    SYM(g_l1api.dev_attach, gf, "gf_dev_attach");
    SYM(g_l1api.display_attach, gf, "gf_display_attach");
    SYM(g_l1api.layer_attach, gf, "gf_layer_attach");
    /* gf_layer_set_surfaces is deliberately never resolved or called on L1 (poisons devg-carmine's L1EM shadow). */
    SYM(g_l1api.src_vp, gf, "gf_layer_set_src_viewport");
    SYM(g_l1api.dst_vp, gf, "gf_layer_set_dst_viewport");
    SYM(g_l1api.enable, gf, "gf_layer_enable");
    SYM(g_l1api.disable, gf, "gf_layer_disable");
    SYM(g_l1api.brightness, gf, "gf_layer_set_brightness");
    SYM(g_l1api.contrast, gf, "gf_layer_set_contrast");
    SYM(g_l1api.saturation, gf, "gf_layer_set_saturation");
    SYM(g_l1api.hue, gf, "gf_layer_set_hue");
    SYM(g_l1api.blending, gf, "gf_layer_set_blending");
    SYM(g_l1api.update, gf, "gf_layer_update");
    SYM(g_l1api.create, gf, "gf_surface_create_layer");
    SYM(g_l1api.info, gf, "gf_surface_get_info");
    SYM(g_l1api.free, gf, "gf_surface_free");
    SYM(g_l1api.zone, gf, "gf_dev_select_zone");
    SYM(g_l1api.meminfo, gf, "gf_dev_get_meminfo");
    SYM(g_l1api.vcap_attach, gf, "gf_vcap_attach");
    SYM(g_l1api.vcap_bind, gf, "gf_vcap_bind_to_layer");
    SYM(g_l1api.vcap_update, gf, "gf_vcap_update");
    SYM(g_l1api.show, lm, L1_SHOW_NAME);
#undef SYM
    if (missing)
        return -1;
    g_l1api.connect = (lmgr_connect_fn)dlsym(lm, "lmgrComponentConnect");
    g_l1api.opacity = (lmgr_opacity_fn)dlsym(lm, "lmgrSetOpacity");
    L1S.api_ok = 1;
    return 0;
}

/* ---------------- gf steps (g_l1m held) ---------------- */
/* gf_alpha_t with blending off: all zero, byte 16 (the global alpha) 0xff, as layermanager's
 * CLayer::setAlphaBlending sends for an opaque layer. */
static const unsigned char k_alpha_off[40] = {[16] = 0xff};

static int ycc_full(uint32_t ycc) { return (ycc & CPR_YCC_VALID) && (ycc & CPR_YCC_FULL); }

/* L1's matrix: always the hardware's reset BT.601 limited-range matrix (contrast 0, saturation 0, brightness -8
 * give b = -16), matching the DSP's BT.601 limited output (l1_fmt sets lim so full-range streams are compressed
 * and BT.709 is re-matrixed). A picture the DSP reports as full range is logged once as a fault (l1_flip) and
 * still shown with this matrix. */
/* The reset BT.601 limited matrix as L1YCR0, L1YCR1, L1YCG0, L1YCG1, L1YCB0, L1YCB1 (+0x1E0..+0x1F4) read back
 * after colour_locked on B1107-501-1121A. */
static const uint32_t k_ycc_reset[6] = {0x0000012bu, 0x01f00198u, 0x079c012bu, 0x01f0072fu, 0x0204012bu, 0x01f00000u};
#define L1R_YC0 (0x1e0u / 4)

static int ycc_is(volatile uint32_t *r, const uint32_t *m)
{
    int i;
    for (i = 0; i < 6; i++)
        if (r[L1R_YC0 + i] != m[i])
            return 0;
    return 1;
}

static void colour_locked(void)
{
    g_l1api.contrast(L1S.layer, 0);
    g_l1api.saturation(L1S.layer, 0);
    g_l1api.brightness(L1S.layer, -8);
    g_l1api.hue(L1S.layer, 0);
}

/* ---------------- L1M.L1C (g_l1m held) ---------------- */
#ifndef __QNXNTO__
static volatile uint32_t *g_test_regs;
void (*l1_test_ruf_hook)(void);
#endif

/* Once per process, from objs_make: display 0's register page, checked to be it before anything is written. */
static int regs_map_locked(const char **code)
{
    volatile uint32_t *r;
    unsigned hdp;
#ifdef __QNXNTO__
    struct cpr_bar b;
    void *p;
    cpr_bar3(&b);
    if (!b.valid || b.size < L1_REG_DISP0 + L1_REG_SPAN) {
        LOGE(TAG, "l1.regs.bar3: Carmine's BAR3 unknown or too small (size 0x%llx): L1M.L1C cannot be set, the picture "
                  "would be 8 bits per pixel (twice as wide, wrong colours): no L1",
             (unsigned long long)b.size);
        *code = "l1.regs.bar3";
        return -1;
    }
    p = mmap_device_memory(NULL, L1_REG_SPAN, PROT_READ | PROT_WRITE | PROT_NOCACHE, 0, b.cpu + L1_REG_DISP0);
    if (p == MAP_FAILED) {
        LOGE(TAG, "l1.regs.map: mmap_device_memory(0x%llx) errno %d: no L1", (unsigned long long)(b.cpu + L1_REG_DISP0),
             errno);
        *code = "l1.regs.map";
        return -1;
    }
    r = p;
#else
    r = g_test_regs;
    if (!r) {
        LOGE(TAG, "l1.regs.map: no register page (host test without l1_test_regs): no L1");
        *code = "l1.regs.map";
        return -1;
    }
#endif
    hdp = r[L1R_HDP] & 0xfffu;
    if (hdp != L1_W - 1u) {
        LOGE(TAG, "l1.regs.check: HDP %u at display 0 + 0x08, not %u: not Carmine display 0's registers, nothing "
                  "written: no L1",
             hdp, L1_W - 1u);
#ifdef __QNXNTO__
        munmap_device_memory((void *)r, L1_REG_SPAN);
#endif
        *code = "l1.regs.check";
        return -1;
    }
    L1S.regs = r;
    LOGI(TAG, "Carmine display 0 registers mapped: HDP %u, DCM2 0x%x (RUM %u), L1M 0x%08x, L1EM 0x%08x", hdp,
         (unsigned)(r[L1R_DCM2] & 0xffffu), (unsigned)(r[L1R_DCM2] & 1u), (unsigned)r[L1R_L1M],
         (unsigned)r[L1R_L1EM]);
    if ((r[L1R_L1EM] & L1EM_CAOFS_MASK) != 0)
        LOGW(TAG, "l1.regs.l1em: L1EM 0x%08x already has non-zero CAOFS 0x%x at set-up", (unsigned)r[L1R_L1EM],
             (unsigned)(r[L1R_L1EM] & L1EM_CAOFS_MASK));
    return 0;
}

/* Carmine's display registers read back what the hardware applied at the last vsync, not pending writes
 * (on B1107-501-1121A, reading L1M right after a write or gf_layer_update still returns the previous applied
 * value such as 0 or the camera's 0xe0170000 / 0xf0170000). Therefore L1M is built from scratch, never
 * read-modified-written. */
#define L1M_OURS (L1M_C | L1M_YC | ((L1_STRIDE / 64u) << 16))

static void ruf_wait_locked(void);
static int l1_ours_locked(void);
static int regs_put_locked(int why);

/* L1WS: height - 1 in bits 31-16, width in bits 15-0; L1WP: y in bits 31-16, x in bits 15-0 (even). A width of 0 or
 * over L1_W is the full screen. */
#define L1_WS_FULL (((uint32_t)(L1_H - 1) << 16) | (uint32_t)L1_W)
static void window_calc(unsigned w, uint32_t *wp, uint32_t *ws)
{
    if (w == 0 || w > L1_W)
        w = L1_W;
    *ws = ((uint32_t)(L1_H - 1) << 16) | (uint32_t)w;
    *wp = (uint32_t)((L1_W - w) / 2) & ~1u;
}

/* The window as l1c_locked and regs_put_locked write it: the front surface's picture's (l1_flip), the full screen
 * before the first picture. */
static void window_get_locked(uint32_t *wp, uint32_t *ws)
{
    if (!L1S.win_ws) {
        *wp = 0;
        *ws = L1_WS_FULL;
        return;
    }
    *wp = L1S.win_wp;
    *ws = L1S.win_ws;
}

/* After each of our gf_layer_update(NO_WAIT_VSYNC) calls: because gf_layer_set_surfaces is never called on L1,
 * carmine_layer_program(L1) wrote L1M = 0, L1DA = 0, L1DA2 = 0, L1EM = 0 and DCM2 = 3 (while programming geometry,
 * blending, colour matrix and DCM1.L1E). Write our VRAM offset (L1DA / L1DA2), L1M_OURS and DCM2 = 3 immediately via
 * BAR3 so the hardware latches ours at the same vsync while RUF is still pending ("joined"), avoiding a 1-frame flash.
 * Also check loudly that L1EM.CAOFS (bits 12:0) stayed 0. */
static void l1c_locked(int why)
{
    volatile uint32_t *r = L1S.regs;
    uint32_t m, d, em, da_before, da, wp, ws;
    if (!r)
        return;
    da = L1S.da[L1S.front];
    window_get_locked(&wp, &ws);
    m = r[L1R_L1M];                      /* applied (for the log only) */
    da_before = r[L1R_L1DA];
    d = r[L1R_DCM2];
    em = r[L1R_L1EM];
    r[L1R_L1DA] = da;
    r[L1R_L1DA2] = da;
    r[L1R_L1M] = L1M_OURS;
    /* The driver programmed the window from our 1279x479 viewports: cut it to the front picture's width */
    r[L1R_L1WP] = wp;
    r[L1R_L1WS] = ws;
    r[L1R_DCM2] = 3u;                    /* RUM | RUF, as devg-carmine writes it */
    L1S.l1c_fixes++;
    if (d & 2u)
        L1S.l1c_joined++;
    if ((em & L1EM_CAOFS_MASK) != 0 && L1S.l1em_logged++ < 5) {
        LOGE(TAG, "l1.regs.l1em: L1EM 0x%08x has non-zero CAOFS 0x%x after %s (expected 0: Cb/Cr swapped, 1 px shift)",
             (unsigned)em, (unsigned)(em & L1EM_CAOFS_MASK), k_assert_name[why]);
    }
    if (!L1S.l1c_logged) {
        L1S.l1c_logged = 1;
        LOGI(TAG, "L1M.L1C set (%s): L1M 0x%08x L1DA 0x%08x written (applied before: L1M 0x%08x L1DA 0x%08x), DCM2 was "
                  "0x%x (RUF %s), L1EM 0x%08x (VMAG %u, CAOFS 0x%x), L1WP 0x%08x, L1WS 0x%08x",
             k_assert_name[why], (unsigned)L1M_OURS, (unsigned)da, (unsigned)m, (unsigned)da_before,
             (unsigned)(d & 0xffffu),
             (d & 2u) ? "pending: joined the driver's vsync" : "clear: one frame without our L1M/L1DA",
             (unsigned)em, (unsigned)((em >> 24) & 3u), (unsigned)(em & L1EM_CAOFS_MASK), (unsigned)r[L1R_L1WP],
             (unsigned)r[L1R_L1WS]);
    }
}

static int assert_locked(int why)
{
    double t0, ms;
    int rc;
    if (!L1S.s[L1S.front].h)
        return -1;
    /* Never call gf_layer_set_surfaces on L1: carmine_layer_set_surface (0x22f60) permanently sets piVar13[6] |= 3
     * (L1EM.CAOFS = 2), breaking reversing camera colours for the rest of the boot. Let the driver set viewports,
     * colour matrix, blending and L1E with NO_WAIT_VSYNC (flags = 1), then l1c_locked programs L1DA/L1DA2/L1M_OURS
     * via BAR3 before vsync latches. */
    g_l1api.src_vp(L1S.layer, 0, 0, L1_W - 1, L1_H - 1);
    g_l1api.dst_vp(L1S.layer, 0, 0, L1_W - 1, L1_H - 1);
    colour_locked();
    g_l1api.blending(L1S.layer, k_alpha_off);
    g_l1api.enable(L1S.layer);
    t0 = l1_now_msf();
    rc = g_l1api.update(L1S.layer, L1_GF_UPDATE_NO_WAIT_VSYNC);
    if (rc == 0) {
        l1c_locked(why);
        if (why == A_FLIP)               /* guarantee the new front is latched before the DSP writes the old one */
            ruf_wait_locked();
    }
    ms = l1_now_msf() - t0;
    L1S.last_assert_ms = l1_now_ms();
    L1S.asserts[why]++;
    if (ms > L1S.upd_max_ms)
        L1S.upd_max_ms = ms;
    if (rc != 0 && L1S.upd_errs++ < 10)
        LOGE(TAG, "l1.gf.update: gf_layer_update rc %d (re-assert, %s)", rc, k_assert_name[why]);
    return rc;
}

/* ---------------- register flips (g_l1m held) ----------------
 * After the take, pictures are flipped by L1's BAR3 registers alone (L1DA, L1DA2, L1M_OURS, DCM2 = 3): the driver is
 * called only when L1 is no longer ours (disabled, capture mode) or for a show list. */

/* After assert_locked() + l1c_locked() (the take's, or a fallback's). L1S.da[] were computed in surface_check()
 * as paddr - BAR2's CPU base (VRAM offset). Wait for RUF so l1c_locked()'s values are applied at vsync, then verify
 * L1 is ours, L1DA/L1DA2 match L1S.da[front], and L1EM.CAOFS stayed 0. */
static void regflip_learn_locked(void)
{
    volatile uint32_t *r = L1S.regs;
    struct cpr_bar b;
    int f = L1S.front;
    uint32_t a, a2, em;
    L1S.regflip = 0;
    if (!r)
        return;
    cpr_bar2(&b);
    ruf_wait_locked();                   /* l1c_locked()'s values applied: the reads below are what hardware latched */
    a = r[L1R_L1DA];
    a2 = r[L1R_L1DA2];
    em = r[L1R_L1EM];
    if ((em & L1EM_CAOFS_MASK) != 0) {
        if (L1S.learn_logged++ < 3)
            LOGE(TAG, "l1.regs.l1em: after BAR3 update (applied, DCM2 0x%x): L1EM 0x%08x has non-zero CAOFS 0x%x "
                      "(L1M 0x%08x DCM1 0x%08x L1DA 0x%08x): register flips off (%d more tries)",
                 (unsigned)(r[L1R_DCM2] & 0xffffu), (unsigned)em, (unsigned)(em & L1EM_CAOFS_MASK),
                 (unsigned)r[L1R_L1M], (unsigned)r[L1R_DCM1], (unsigned)a, L1S.learn_left);
        return;
    }
    if (!l1_ours_locked() || a != L1S.da[f] || a2 != a) {
        if (L1S.learn_logged++ < 3)
            LOGE(TAG, "l1.regs.l1da: after BAR3 update (applied, DCM2 0x%x): L1M 0x%08x DCM1 0x%08x L1DA 0x%08x "
                      "+0x38 0x%08x L1EM 0x%08x, expected L1DA 0x%08x (surface %d paddr 0x%llx - VRAM 0x%llx): flips "
                      "stay assert_locked (%d more tries)",
                 (unsigned)(r[L1R_DCM2] & 0xffffu), (unsigned)r[L1R_L1M], (unsigned)r[L1R_DCM1], (unsigned)a,
                 (unsigned)a2, (unsigned)em, (unsigned)L1S.da[f], f, (unsigned long long)L1S.s[f].paddr,
                 (unsigned long long)b.cpu, L1S.learn_left);
        return;
    }
    L1S.regflip = 1;
    regs_put_locked(A_TIMER);            /* verify L1M == L1M_OURS (no-op when l1c_locked applied cleanly) */
    if (!L1S.regflip_logged) {
        L1S.regflip_logged = 1;
        LOGI(TAG, "register flips on: L1DA surface 0 0x%08x (paddr 0x%llx), surface 1 0x%08x (paddr 0x%llx), surface 2 0x%08x "
                  "(paddr 0x%llx), VRAM 0x%llx; "
                  "applied L1M 0x%08x DCM1 0x%08x L1EM 0x%08x; YC->RGB L1YCR0/1 0x%08x 0x%08x, L1YCG0/1 0x%08x 0x%08x, "
                  "L1YCB0/1 0x%08x 0x%08x (BT.601 limited: 0x0000012b 0x01f00198, 0x079c012b 0x01f0072f, 0x0204012b "
                  "0x01f00000)",
             (unsigned)L1S.da[0], (unsigned long long)L1S.s[0].paddr, (unsigned)L1S.da[1],
             (unsigned long long)L1S.s[1].paddr, (unsigned)L1S.da[2], (unsigned long long)L1S.s[2].paddr,
             (unsigned long long)b.cpu, (unsigned)r[L1R_L1M],
             (unsigned)r[L1R_DCM1], (unsigned)r[L1R_L1EM], (unsigned)r[0x1e0 / 4], (unsigned)r[0x1e4 / 4],
             (unsigned)r[0x1e8 / 4], (unsigned)r[0x1ec / 4], (unsigned)r[0x1f0 / 4], (unsigned)r[0x1f4 / 4]);
    }
}

/* L1 still shows our surface in YC normal mode and is enabled: only then may registers alone carry it. */
static int l1_ours_locked(void)
{
    volatile uint32_t *r = L1S.regs;
    return r && (r[L1R_DCM1] & L1_DCM1_L1E) && (r[L1R_L1M] & (L1M_YC | L1M_CS)) == L1M_YC;
}

/* Waits for the hardware to apply the registers (RUF back to 0, manual DCM2): the old front is off the screen when this
 * returns, so the DSP may write it. */
static void ruf_wait_locked(void)
{
    volatile uint32_t *r = L1S.regs;
    double t0 = l1_now_msf(), ms;
    while ((r[L1R_DCM2] & 2u) && l1_now_msf() - t0 < 100.0) {
#ifdef __QNXNTO__
        struct timespec ts = {0, 1000000L};
        nanosleep(&ts, NULL);
#else
        if (l1_test_ruf_hook)
            l1_test_ruf_hook();
        else
            usleep(200);
#endif
    }
    ms = l1_now_msf() - t0;
    if (ms > L1S.ruf_max_ms)
        L1S.ruf_max_ms = ms;
    L1S.ruf_late = (r[L1R_DCM2] & 2u) != 0;
    if (L1S.ruf_late) {
        L1S.ruf_timeouts++;
        if (L1S.ruf_logged++ < 5)
            LOGE(TAG, "l1.regs.ruf: DCM2 RUF still set %.0f ms after a register flip (DCM2 0x%x): no vsync seen",
                 ms, (unsigned)(r[L1R_DCM2] & 0xffffu));
    }
}

/* Puts our front surface, L1C and RUF in the registers; why: A_FLIP (always written) or A_TIMER (written only if the
 * applied values differ). 0 nothing needed, 1 written. The first write is read back once applied, to the log. */
static int regs_put_locked(int why)
{
    volatile uint32_t *r = L1S.regs;
    uint32_t da = L1S.da[L1S.front], wp, ws;
    int put = why == A_FLIP;
    window_get_locked(&wp, &ws);
    if ((r[L1R_L1EM] & L1EM_CAOFS_MASK) != 0 && L1S.l1em_logged++ < 5)
        LOGE(TAG, "l1.regs.l1em: L1EM 0x%08x has non-zero CAOFS 0x%x during %s", (unsigned)r[L1R_L1EM],
             (unsigned)(r[L1R_L1EM] & L1EM_CAOFS_MASK), k_assert_name[why]);
    if (r[L1R_L1M] != L1M_OURS || r[L1R_L1DA] != da || r[L1R_L1DA2] != da || r[L1R_L1WP] != wp ||
        r[L1R_L1WS] != ws) {
        if (why != A_FLIP)
            L1S.reg_fixes++;
        put = 1;
    }
    if (!put)
        return 0;
    r[L1R_L1DA] = da;
    r[L1R_L1DA2] = da;
    r[L1R_L1M] = L1M_OURS;
    r[L1R_L1WP] = wp;
    r[L1R_L1WS] = ws;
    r[L1R_DCM2] = 3u;
    ruf_wait_locked();
    if (!L1S.applied_logged) {
        L1S.applied_logged = 1;
        LOGI(TAG, "register flip applied (%s): L1M 0x%08x (wrote 0x%08x), L1DA 0x%08x +0x38 0x%08x (wrote 0x%08x), "
                  "DCM2 0x%x",
             k_assert_name[why], (unsigned)r[L1R_L1M], (unsigned)L1M_OURS, (unsigned)r[L1R_L1DA],
             (unsigned)r[L1R_L1DA2], (unsigned)da, (unsigned)(r[L1R_DCM2] & 0xffffu));
    }
    return 1;
}

/* A flip or a timer tick while taken: by registers when L1 is still ours, else (or before the take learnt the
 * addresses) a full re-assert through the driver. */
static int keep_locked(int why)
{
    if (L1S.regflip && l1_ours_locked()) {
        regs_put_locked(why);
        if (why == A_FLIP)
            L1S.rflips++;
        L1S.last_assert_ms = l1_now_ms();
        return 0;
    }
    if (L1S.regflip) {
        int rc;
        L1S.rflip_gf++;                  /* L1 taken from us (disabled, capture mode): the driver puts it back */
        rc = assert_locked(why);
        if (rc == 0) {
            if (why != A_FLIP)           /* A_FLIP already waited for RUF inside assert_locked */
                ruf_wait_locked();
            regs_put_locked(A_TIMER);    /* verify applied L1M/L1DA; repair if a vsync raced */
        }
        return rc;
    }
    {
        int rc = assert_locked(why);     /* addresses not confirmed yet: through the driver, then tried again */
        if (rc == 0 && L1S.learn_left > 0) {
            L1S.learn_left--;
            regflip_learn_locked();
        }
        return rc;
    }
}

static int unbind_locked(void)
{
    /* gf_vcap_bind_to_layer reads the display index at word 12 of *layer[0] and the layer index at layer[1]
     * (libgf 0x16d00); index -1 makes devg-carmine's bind clear the bound flag and put L1 in normal mode. */
    static unsigned fake_disp[13];
    static void *fake_layer[2];
    int rc;
    fake_disp[12] = 0;
    fake_layer[0] = fake_disp;
    fake_layer[1] = (void *)(intptr_t)-1;
    g_l1api.vcap_bind(L1S.vcap, (gf_handle)fake_layer);
    rc = g_l1api.vcap_update(L1S.vcap, 0);
    LOGI(TAG, "capture unbind (display 0, layer -1): gf_vcap_update rc %d (0 ok, 22 refused)", rc);
    if (rc == 0)
        L1S.unbound = 1;
    return rc;
}

static int bind_back_locked(void)
{
    int rc;
    g_l1api.vcap_bind(L1S.vcap, L1S.layer);
    rc = g_l1api.vcap_update(L1S.vcap, 0);
    if (rc == 0)
        L1S.unbound = 0;
    else
        L1S.bind_fails++;
    return rc;
}

/* At the hand-back: the matrix saved at the take goes back into L1YCR0..L1YCB1 (registers, with RUF), unless someone
 * else wrote one while we had L1 (the applied matrix is then not ours: kept). The driver's own adjustment fields stay
 * ours (contrast 0, saturation 0, brightness -8, hue 0) until the root next sends one. */
static void ycc_restore_locked(const char *why)
{
    volatile uint32_t *r = L1S.regs;
    int i;
    if (!r || !L1S.ycc_have)
        return;
    L1S.ycc_have = 0;
    if (ycc_is(r, L1S.ycc_saved))
        return;                          /* the same (the reset matrix also before the take): nothing to do */
    if (!ycc_is(r, k_ycc_reset)) {
        LOGI(TAG, "L1 matrix at the hand-back (%s) is neither ours nor the one before the take (another writer): kept, "
                  "L1YCR0 0x%08x", why, (unsigned)r[L1R_YC0]);
        return;
    }
    for (i = 0; i < 6; i++)
        r[L1R_YC0 + i] = L1S.ycc_saved[i];
    r[L1R_DCM2] = 3u;
    ruf_wait_locked();
    LOGI(TAG, "L1 matrix put back (%s): L1YCR0/1 0x%08x 0x%08x, L1YCG0/1 0x%08x 0x%08x, L1YCB0/1 0x%08x 0x%08x %s", why,
         (unsigned)r[L1R_YC0], (unsigned)r[L1R_YC0 + 1], (unsigned)r[L1R_YC0 + 2], (unsigned)r[L1R_YC0 + 3],
         (unsigned)r[L1R_YC0 + 4], (unsigned)r[L1R_YC0 + 5],
         ycc_is(r, L1S.ycc_saved) ? "(applied)" : "(NOT applied yet)");
}

/* Every way out. Idempotent: nothing (and no line) when L1 is neither asserted nor unbound. */
static void handback_locked(const char *why)
{
    int was = L1S.asserting, unbound = L1S.unbound, rc1 = 0, rc2 = 0, tries = 0;
    if (!was && !unbound && !L1S.disable_pending)
        return;
    L1S.asserting = 0;
    L1S.regflip = 0;                     /* learnt again at the next take */
    g_l1api.disable(L1S.layer);
    /* Do not call colour_locked here: writing the reset matrix through the driver at hand-back would overwrite
     * the root's colour adjustments and shift reversing camera colours on B1107-501-1121A. */
    rc1 = g_l1api.update(L1S.layer, 0);
    L1S.disable_pending = rc1 != 0;
    if (unbound) {
        do {
            rc2 = bind_back_locked();
        } while (rc2 != 0 && ++tries < 3);
    }
    if (L1S.regs && L1S.win_ws && (L1S.win_wp != 0 || L1S.win_ws != L1_WS_FULL)) {
        /* we cut the window (a picture narrower than L1_W): the capture (camera, DVD, AUX) gets the full screen back */
        L1S.regs[L1R_L1WP] = 0;
        L1S.regs[L1R_L1WS] = L1_WS_FULL;
        L1S.regs[L1R_DCM2] = 3u;
        ruf_wait_locked();
    }
    L1S.handbacks++;
    L1S.retry_ms = l1_now_ms();
    ycc_restore_locked(why);
    if (L1S.post_logged < 10) {
        L1S.post_ms = l1_now_ms() + 1500;
        L1S.post_why = "1.5 s after a hand-back";
    }
    if (rc2 != 0)
        LOGE(TAG, "l1.capture.bind_back: capture NOT bound back (%s): gf_vcap_update rc %d after %d tries; tried "
                  "again every %u ms",
             why, rc2, tries, g_l1t.retry_ms);
    else
        LOGI(TAG, "capture bound back (%s): L1 disabled (update rc %d), %s; hand-back %lu; since the process start "
                  "(a route shorter than a minute has no per-minute line): re-asserts flip %lu, HmiMain show %lu, own "
                  "show %lu, timer %lu, take %lu; L1C set %lu; register flips %lu, %lu times L1 not ours, %lu register "
                  "fixes, %lu RUF timeouts",
             why, rc1, unbound ? "bind rc 0" : "it was not unbound", L1S.handbacks, L1S.asserts[A_FLIP],
             L1S.asserts[A_HMI], L1S.asserts[A_OWN], L1S.asserts[A_TIMER], L1S.asserts[A_TAKE], L1S.l1c_fixes,
             L1S.rflips, L1S.rflip_gf, L1S.reg_fixes, L1S.ruf_timeouts);
}

static int take_locked(const char *why)
{
    int rc;
    if (!L1S.unbound) {
        rc = unbind_locked();
        if (rc != 0) {
            LOGE(TAG, "l1.capture.unbind: gf_vcap_update rc %d (%s): L1 not taken", rc, why);
            return -1;
        }
    }
    if (L1S.regs) {                      /* the matrix the camera (the root's adjustments) left: put back at the hand-back */
        volatile uint32_t *r = L1S.regs;
        int i;
        for (i = 0; i < 6; i++)
            L1S.ycc_saved[i] = r[L1R_YC0 + i];
        L1S.ycc_have = 1;
        if (L1S.ycc_logged++ < 5)
            LOGI(TAG, "L1 matrix before take %lu: L1YCR0/1 0x%08x 0x%08x, L1YCG0/1 0x%08x 0x%08x, L1YCB0/1 0x%08x 0x%08x "
                      "(%s); L1M 0x%08x L1EM 0x%08x",
                 L1S.takes + 1, (unsigned)L1S.ycc_saved[0], (unsigned)L1S.ycc_saved[1], (unsigned)L1S.ycc_saved[2],
                 (unsigned)L1S.ycc_saved[3], (unsigned)L1S.ycc_saved[4], (unsigned)L1S.ycc_saved[5],
                 ycc_is(r, k_ycc_reset) ? "the reset matrix" : "NOT the reset matrix: put back at the hand-back",
                 (unsigned)r[L1R_L1M], (unsigned)r[L1R_L1EM]);
    }
    L1S.asserting = 1;
    L1S.takes++;
    L1S.learn_left = 20;                 /* fallback driver updates after which the addresses are checked again */
    rc = assert_locked(A_TAKE);
    if (rc == 0)
        regflip_learn_locked();
    LOGI(TAG, "L1 taken (%s): capture unbound, front surface sid %u, update rc %d, colour %s range (ycc 0x%08x); "
              "take %lu",
         why, L1S.s[L1S.front].info.sid, rc, ycc_full(L1S.ycc) ? "full" : "limited", (unsigned)L1S.ycc, L1S.takes);
    return 0;
}

/* ---------------- exit paths of the process ---------------- */
static const int k_sigs[] = {SIGTERM, SIGABRT, SIGSEGV, SIGBUS, SIGILL, SIGFPE};
#define L1_NSIG (int)(sizeof k_sigs / sizeof k_sigs[0])
static struct sigaction g_old_sa[L1_NSIG];

/* In a signal handler: no log line, no blocking (a thread of ours inside libgf holds g_l1m). */
static void emergency_handback(void)
{
    if (pthread_mutex_trylock(&g_l1m) != 0)
        return;
    if (L1S.asserting || L1S.unbound) {
        L1S.asserting = 0;
        g_l1api.disable(L1S.layer);
        g_l1api.update(L1S.layer, 0);
        if (L1S.unbound)
            bind_back_locked();
    }
    pthread_mutex_unlock(&g_l1m);
}

static void l1_signal(int sig, siginfo_t *si, void *uc)
{
    int i, fatal = sig != SIGTERM;
    for (i = 0; i < L1_NSIG; i++)
        if (k_sigs[i] == sig)
            break;
    if (i == L1_NSIG)
        return;
    if (g_old_sa[i].sa_flags & SA_SIGINFO) {
        if (fatal)
            emergency_handback();
        if (g_old_sa[i].sa_sigaction)
            g_old_sa[i].sa_sigaction(sig, si, uc);
        return;
    }
    if (g_old_sa[i].sa_handler == SIG_IGN)
        return;
    if (g_old_sa[i].sa_handler != SIG_DFL) {
        if (fatal)
            emergency_handback();
        g_old_sa[i].sa_handler(sig);
        return;
    }
    emergency_handback();                /* the default ends the process */
    sigaction(sig, &g_old_sa[i], NULL);
    raise(sig);
}

static void l1_atexit(void) { l1_handback("process exit"); }

static void handlers_install(void)
{
    int i, n = 0;
    if (L1S.handlers)
        return;
    L1S.handlers = 1;
    if (atexit(l1_atexit) != 0)
        LOGW(TAG, "l1.exit.atexit: not registered (an exit() of HmiMain would leave the capture unbound)");
    for (i = 0; i < L1_NSIG; i++) {
        struct sigaction sa, old;
        memset(&sa, 0, sizeof sa);
        sa.sa_sigaction = l1_signal;
        sa.sa_flags = SA_SIGINFO;
        sigemptyset(&sa.sa_mask);
        if (sigaction(k_sigs[i], &sa, &old) != 0)
            continue;
        n++;
        if ((old.sa_flags & SA_SIGINFO) && old.sa_sigaction == l1_signal)
            continue;                    /* ours already: never chain to ourselves */
        g_old_sa[i] = old;
    }
    LOGI(TAG, "exit paths: atexit and %d of %d signal handlers (TERM ABRT SEGV BUS ILL FPE, chained) hand back", n,
         L1_NSIG);
}

/* ---------------- the hook ---------------- */
static void auto_answer_locked(void);
static void auto_gone_locked(void);

/* HmiMain's list, with the menu in front (on top) if only the plugin's alpha 0 keeps it out, and its opacity back. */
static int show_with_menu(int *cids, int n, int display)
{
    int list[33], i, rc;
    if (n < 0 || n > 32)
        return L1S.real_show(cids, n, display);
    list[0] = L1_CID_MENU;
    for (i = 0; i < n; i++)
        list[i + 1] = cids[i];
    rc = L1S.real_show(list, n + 1, display);
    g_l1api.opacity(L1_CID_MENU, 255, display);
    return rc;
}

static int l1_show_hook(int *cids, int n, int display)
{
    int i, has28 = 0, has_menu = 0, add, rc;
    for (i = 0; cids && i < n && i < 64; i++) {
        if (cids[i] == L1_CID_VIDEO)
            has28 = 1;
        if (cids[i] == L1_CID_MENU)
            has_menu = 1;
    }
    if (has28) {
        pthread_mutex_lock(&g_l1m);
        L1S.last28_ms = l1_now_ms();
        if (display == 0)
            L1S.last_list_28 = 1;
        if (L1S.mode_on && !L1S.blocked) {
            L1S.blocked = 1;
            L1S.want = 0;
            L1S.blocks++;
            LOGW(TAG, "HmiMain shows cid 28 (camera / video) on display %d: L1 blocked (%lu)", display, L1S.blocks);
        }
        if (display == 0)
            L1S.hmi_shows++;
        handback_locked("HmiMain shows cid 28");
        add = display == 0 && L1S.menu_off && !has_menu && g_l1api.opacity;
        if (L1S.autost == AUTO_HELD)
            L1S.autost = AUTO_BACK;      /* told to the plugin also if the camera is gone again before its next job */
        else if (L1S.autost == AUTO_SHOWN)
            auto_gone_locked();          /* the flip thread's own show: ours again after the view (auto_again_locked) */
        if (display == 0 && L1S.post_logged < 10) {
            L1S.post_ms = l1_now_ms() + 1500;
            L1S.post_why = "1.5 s after HmiMain's cid 28 list (camera / video)";
        }
        pthread_mutex_unlock(&g_l1m);
        return add ? show_with_menu(cids, n, display) : L1S.real_show(cids, n, display);
    }
    pthread_mutex_lock(&g_l1m);
    add = display == 0 && cids && L1S.autost == AUTO_BACK && L1S.menu_off && !has_menu && g_l1api.opacity;
    pthread_mutex_unlock(&g_l1m);
    rc = add ? show_with_menu(cids, n, display) : L1S.real_show(cids, n, display);
    if (display == 0) {
        pthread_mutex_lock(&g_l1m);
        L1S.last_no28_ms = l1_now_ms();
        L1S.last_list_28 = 0;
        L1S.hmi_shows++;
        if (L1S.autost == AUTO_SHOWN && L1S.asserting && !L1S.blocked)
            auto_answer_locked();        /* the flip thread's own show: no job of the plugin's puts ours back soon */
        if (L1S.asserting)
            assert_locked(A_HMI);
        pthread_mutex_unlock(&g_l1m);
    }
    return rc;
}

static struct l1_link *g_test_links;

/* Resolve a module's address (a d_ptr value or relocation r_offset) to a pointer. QNX sets l_addr to the
 * module's load base even for ET_EXEC executables (HmiMain is linked and loaded at 0x08040000 with absolute
 * d_ptr / r_offset values, so adding l_addr again would fault), whereas glibc sets l_addr to the relocation
 * delta (0 for non-PIE executables). Either way, an address at or above l_addr is absolute and one below it
 * is an offset from the base: shared libraries are linked at 0 and loaded high, while an executable's
 * addresses lie at or above its load base. */
static uintptr_t maddr(const struct l1_link *m, uint64_t v)
{
    return v < (uint64_t)m->l_addr ? m->l_addr + (uintptr_t)v : (uintptr_t)v;
}

/* Patches the module's slots of L1_SHOW_NAME that hold real. Returns the number patched. */
static unsigned hook_module(const struct l1_link *m, lmgr_show_fn real)
{
    const l1_dyn *d;
    const char *strtab = NULL;
    const l1_elfsym *symtab = NULL;
    uintptr_t tabs[2] = {0, 0};
    uint64_t sizes[2] = {0, 0};
    int kinds[2] = {L1_DT_RELA, L1_DT_RELA};
    uint64_t relaent = sizeof(l1_rela), relent = sizeof(l1_rel);
    unsigned patched = 0;
    int t;
    if (!m->l_ld)
        return 0;
    for (d = (const l1_dyn *)m->l_ld; d->tag != L1_DT_NULL; d++) {
        switch (d->tag) {
        case L1_DT_STRTAB: strtab = (const char *)maddr(m, d->val); break;
        case L1_DT_SYMTAB: symtab = (const l1_elfsym *)maddr(m, d->val); break;
        case L1_DT_JMPREL: tabs[0] = maddr(m, d->val); break;
        case L1_DT_PLTRELSZ: sizes[0] = d->val; break;
        case L1_DT_PLTREL: kinds[0] = (int)d->val; break;
        case L1_DT_RELA: tabs[1] = maddr(m, d->val); break;
        case L1_DT_RELASZ: sizes[1] = d->val; break;
        case L1_DT_RELAENT: relaent = d->val; break;
        case L1_DT_RELENT: relent = d->val; break;
        default: break;
        }
    }
    if (!strtab || !symtab)
        return 0;
    for (t = 0; t < 2; t++) {
        uint64_t off, ent;
        if (!tabs[t] || !sizes[t])
            continue;
        ent = kinds[t] == L1_DT_REL ? relent : relaent;
        if (!ent)
            continue;
        for (off = 0; off + ent <= sizes[t]; off += ent) {
            const l1_rel *r = (const l1_rel *)(tabs[t] + (uintptr_t)off);   /* off, info: the same in REL and RELA */
            uint32_t type = L1_R_TYPE(r->info), si = L1_R_SYM(r->info);
            void **slot;
            if ((type != L1_R_JMP_SLOT && type != L1_R_GLOB_DAT) || !si)
                continue;
            if (strcmp(strtab + symtab[si].name, L1_SHOW_NAME) != 0)
                continue;
            slot = (void **)maddr(m, r->off);
            if (*slot != (void *)real) {
                LOGE(TAG, "l1.hook.slot: %s slot %p in %s holds %p, not the client's %p: not patched", L1_SHOW_NAME,
                     (void *)slot, m->l_name && m->l_name[0] ? m->l_name : "(main)", *slot, (void *)real);
                continue;
            }
            *slot = (void *)l1_show_hook;     /* one aligned word: a caller reads the old or the new address */
            patched++;
            LOGI(TAG, "hook: %s slot %p (%s) in %s now %p", L1_SHOW_NAME, (void *)slot,
                 type == L1_R_JMP_SLOT ? "JMP_SLOT" : "GLOB_DAT", m->l_name && m->l_name[0] ? m->l_name : "(main)",
                 (void *)l1_show_hook);
        }
    }
    return patched;
}

static int hook_install(void)
{
    struct l1_link *map = g_test_links, *m;
    unsigned n = 0, mods = 0;
    if (L1S.hook)
        return L1S.hook > 0 ? 0 : -1;
    L1S.hook = -1;
    L1S.real_show = g_l1api.show;
    if (!map) {
        void *self = dlopen(NULL, RTLD_NOW);
        struct l1_rdebug *rd = self ? (struct l1_rdebug *)dlsym(self, "_r_debug") : NULL;
        map = rd ? rd->r_map : NULL;
        if (!map) {
            LOGE(TAG, "l1.hook.no_link_map: _r_debug %p: HmiMain's %s import not found", (void *)rd, L1_SHOW_NAME);
            return -1;
        }
    }
    for (m = map; m && mods < 512; m = m->l_next, mods++) {
        if (m->l_name && strstr(m->l_name, "srvlayermanager_client"))
            continue;                    /* the definition itself */
        n += hook_module(m, L1S.real_show);
    }
    if (!n) {
        LOGE(TAG, "l1.hook.not_found: no %s slot holding the client's %p in %u modules: no L1 (the capture could not "
                  "be bound back before HmiMain shows it)",
             L1_SHOW_NAME, (void *)L1S.real_show, mods);
        return -1;
    }
    L1S.hook = 1;
    L1S.hook_slots = n;
    LOGI(TAG, "hook: %u slot(s) of %s wrapped (%u modules)", n, L1_SHOW_NAME, mods);
    return 0;
}

/* ---------------- set-up ---------------- */
static void meminfo_log(const char *when)
{
    unsigned w[16];
    int rc;
    memset(w, 0, sizeof w);
    rc = g_l1api.meminfo(L1S.dev, w);
    LOGI(TAG, "gf_dev_get_meminfo %s: rc %d words %u %u %u %u", when, rc, w[0], w[1], w[2], w[3]);
}

static int objs_make(const char **code)
{
    unsigned char info[256];
    int rc;
    if (L1S.objs)
        return 0;
    if (L1S.objs_fail) {
        *code = L1S.objs_fail;
        return -1;
    }
    memset(info, 0, sizeof info);
    rc = g_l1api.dev_attach(&L1S.dev, NULL, info);
    LOGI(TAG, "gf_dev_attach (L1's own): rc %d dev %p", rc, L1S.dev);
    if (rc != 0 || !L1S.dev) {
        L1S.objs_fail = *code = "l1.gf.dev_attach";
        return -1;
    }
    memset(info, 0, sizeof info);
    rc = g_l1api.display_attach(&L1S.disp, L1S.dev, 0, info);
    LOGI(TAG, "gf_display_attach(0): rc %d", rc);
    if (rc != 0 || !L1S.disp) {
        L1S.objs_fail = *code = "l1.gf.display_attach";
        return -1;
    }
    rc = g_l1api.layer_attach(&L1S.layer, L1S.disp, L1_GF_LAYER, 1u /* passive */);
    LOGI(TAG, "gf_layer_attach(gf %d, passive): rc %d", L1_GF_LAYER, rc);
    if (rc != 0 || !L1S.layer) {
        L1S.objs_fail = *code = "l1.gf.layer_attach";
        return -1;
    }
    rc = g_l1api.vcap_attach(&L1S.vcap, L1S.dev, 0, 0);
    LOGI(TAG, "gf_vcap_attach(unit 0): rc %d", rc);
    if (rc != 0 || !L1S.vcap) {
        L1S.objs_fail = *code = "l1.gf.vcap_attach";
        return -1;
    }
    if (!L1S.regs && regs_map_locked(code) != 0) {
        L1S.objs_fail = *code;
        return -1;
    }
    L1S.objs = 1;
    return 0;
}

static void surfaces_free_locked(void)
{
    int i;
    for (i = 0; i < L1_NSURF; i++)
        if (L1S.s[i].h)
            g_l1api.free(L1S.s[i].h);
    memset(L1S.s, 0, sizeof L1S.s);
    memset(L1S.da, 0, sizeof L1S.da);
    L1S.nsurf = 0;
}

static int surface_check(struct l1_surface *s, int i)
{
    struct cpr_bar b;
    uint64_t len, off;
    g_l1api.info(s->h, &s->info);
    s->paddr = (uint64_t)s->info.paddr_hi << 32 | s->info.paddr_lo;
    LOGI(TAG, "surface %d: sid %u %ux%u format 0x%x stride %u flags 0x%x vaddr %p paddr 0x%llx (zone %d)", i,
         s->info.sid, s->info.w, s->info.h, s->info.format, s->info.stride, s->info.flags, (void *)s->info.vaddr,
         (unsigned long long)s->paddr, L1S.zone);
    if (s->info.w != L1_W || s->info.h != L1_H || s->info.stride < L1_W * 2u || s->info.stride > 65536u ||
        (s->info.stride & 3u) || !s->paddr) {
        LOGE(TAG, "l1.gf.surface_info: surface %d is not 1280x480 with 2 bytes per pixel and a paddr", i);
        return -1;
    }
    if (s->info.stride != L1_STRIDE)
        LOGW(TAG, "surface %d stride %u, carmine_alloc_surface gives %u", i, s->info.stride, L1_STRIDE);
    len = (uint64_t)s->info.stride * L1_H;
    if (cpr_vram_bus(s->paddr, len, &s->bus) != 0) {
        LOGE(TAG, "l1.pci.outside_bar2: surface %d paddr 0x%llx + 0x%llx not inside BAR2", i,
             (unsigned long long)s->paddr, (unsigned long long)len);
        return -1;
    }
    cpr_bar2(&b);
    if (!b.valid || s->paddr < b.cpu || len > b.size || s->paddr - b.cpu > b.size - len ||
        (off = s->paddr - b.cpu) + len > 0x100000000ull) {
        LOGE(TAG, "l1.regs.vram: surface %d paddr 0x%llx + 0x%llx not inside 32-bit BAR2 offset (CPU 0x%llx size 0x%llx)",
             i, (unsigned long long)s->paddr, (unsigned long long)len, (unsigned long long)b.cpu,
             (unsigned long long)b.size);
        return -1;
    }
    L1S.da[i] = (uint32_t)off;
    LOGI(TAG, "surface %d: bus 0x%08x .. 0x%08llx (L1DA 0x%08x)", i, (unsigned)s->bus,
         (unsigned long long)s->bus + len - 1, (unsigned)L1S.da[i]);
    return 0;
}

static int surfaces_make(const char **code)
{
    static const int zones[2] = {2, 1};
    int z, i, rc;
    meminfo_log("before the surfaces");
    for (z = 0; z < 2; z++) {
        L1S.zone = zones[z];
        rc = g_l1api.zone(L1S.dev, L1S.zone);
        if (rc != 0) {
            LOGW(TAG, "gf_dev_select_zone(%d): rc %d", L1S.zone, rc);
            continue;
        }
        for (i = 0; i < L1_NSURF; i++) {
            gf_handle layer = L1S.layer;
            /* Pass flags 0, not bit 0 (2D-accessible): requesting 2D access makes libgf query 2D funcs for UYVY
             * via devg-carmine -> libffb, which has none for UYVY and fails with rc 7 (on both B1009-500-1019C
             * and B1107-501-1121A). Nothing draws on these surfaces with GF: the DSP writes them over PCI. */
            rc = g_l1api.create(&L1S.s[i].h, &layer, 1, 0, L1_W, L1_H, L1_GF_FORMAT, NULL, 0u);
            LOGI(TAG, "gf_surface_create_layer(gf 6, 1280x480, 0x%x) %d in zone %d: rc %d", L1_GF_FORMAT, i, L1S.zone, rc);
            if (rc != 0 || !L1S.s[i].h) {
                L1S.s[i].h = 0;
                break;
            }
            L1S.nsurf = i + 1;
        }
        meminfo_log(L1S.nsurf == L1_NSURF ? "after the 3 surfaces" : "after a failed surface");
        if (L1S.nsurf == L1_NSURF)
            break;
        surfaces_free_locked();
    }
    g_l1api.zone(L1S.dev, 0);
    if (L1S.nsurf != L1_NSURF) {
        *code = "l1.gf.surface_create";
        return -1;
    }
    for (i = 0; i < L1_NSURF; i++)
        if (surface_check(&L1S.s[i], i) != 0) {
            surfaces_free_locked();
            *code = "l1.gf.surface_check";
            return -1;
        }
    return 0;
}

int l1_setup(struct l1_surface s[L1_NSURF], const char **code)
{
    int rc = -1, i;
    *code = NULL;
    pthread_mutex_lock(&g_l1m);
    if (L1S.mode_on) {                     /* cannot happen: rgb_route.c frees first */
        *code = "l1.setup.busy";
        goto out;
    }
    if (l1_load() != 0) {
        *code = "l1.load";
        goto out;
    }
    if (hook_install() != 0) {
        *code = "l1.hook";
        goto out;
    }
    if (objs_make(code) != 0)
        goto out;
    if (surfaces_make(code) != 0)
        goto out;
    for (i = 0; i < L1_NSURF; i++)
        s[i] = L1S.s[i];
    L1S.mode_on = 1;
    L1S.want = L1S.asserting = L1S.paused = 0;
    L1S.autost = AUTO_OFF;
    L1S.again = 0;
    L1S.nopic = 1;
    L1S.front = 0;
    L1S.ycc = 0;
    L1S.win_wp = L1S.win_ws = 0;         /* no picture in the new surfaces yet: the full screen until one is flipped */
    L1S.full_warned = 0;
    /* HmiMain's latest list on display 0 had cid 28: blocked from the start */
    L1S.blocked = L1S.last_list_28;
    L1S.stats_t0 = l1_now_ms();
    /* snapshot process-lifetime counters so the first per-minute stats line reflects only this route */
    memcpy(L1S.stats_asserts, L1S.asserts, sizeof L1S.stats_asserts);
    L1S.stats_l1c = L1S.l1c_fixes;
    L1S.stats_rflips = L1S.rflips;
    handlers_install();
    rc = 0;
out:
    pthread_mutex_unlock(&g_l1m);
    return rc;
}

void l1_surfaces_free(void)
{
    pthread_mutex_lock(&g_l1m);
    if (L1S.mode_on || L1S.nsurf) {
        handback_locked("surfaces freed");
        surfaces_free_locked();
        LOGI(TAG, "the L1 surfaces freed");
    }
    L1S.mode_on = L1S.want = L1S.paused = L1S.blocked = 0;
    L1S.again = 0;
    if (L1S.autost == AUTO_ARMED)
        L1S.autost = AUTO_OFF;
    pthread_mutex_unlock(&g_l1m);
}

uint32_t l1_fmt(void)
{
    return CPR_FMT_YCC422 | CPR_FMT_ORDER(L1_ORDER) | CPR_FMT_LIM;
}

/* ---------------- run time ---------------- */
int l1_take(void)
{
    int rc = 0;
    pthread_mutex_lock(&g_l1m);
    if (!L1S.mode_on) {
        rc = -1;
    } else {
        L1S.want = 1;
        L1S.menu_off = 1;
        L1S.again = 0;
        /* the plugin's from here on; its checks are asked on */
        L1S.autost = L1S.auto_fn && L1S.lmgr_conn && g_l1api.opacity ? AUTO_HELD : AUTO_OFF;
        if (L1S.blocked || L1S.paused || L1S.nopic)
            rc = 1;                      /* taken at the next picture (l1_flip) or by the plugin after the unblock */
        else if (!L1S.asserting)
            rc = take_locked("plugin's list shown");
        else
            assert_locked(A_OWN);
    }
    if (rc < 0) {
        L1S.want = 0;
        L1S.autost = AUTO_OFF;
    }
    pthread_mutex_unlock(&g_l1m);
    return rc;
}

void l1_handback(const char *why)
{
    pthread_mutex_lock(&g_l1m);
    L1S.want = 0;
    L1S.paused = 0;
    L1S.menu_off = 0;                    /* the plugin puts HmiMain's alpha back next */
    L1S.again = 0;                       /* the screen is the plugin's to show again */
    if (L1S.autost == AUTO_ARMED || L1S.autost == AUTO_HELD)
        L1S.autost = AUTO_OFF;           /* shown or given back already: until the plugin has seen it (l1_auto_end) */
    handback_locked(why);
    pthread_mutex_unlock(&g_l1m);
}

/* ---------------- the first picture, and the way back, without the plugin's job (l1_arm) ---------------- */
void l1_thread_connect(void)
{
    const char *asn = getenv("LMGR_ASN");
    int rc;
    if (!g_l1api.connect || (asn && asn[0] == '1')) {
        /* the Asian units' client attaches gf layers of its own at each connect: not from here */
        LOGW(TAG, "l1.auto.no_connection: %s: the first picture waits for the plugin's job",
             g_l1api.connect ? "Asian layermanager client" : "no lmgrComponentConnect");
        return;
    }
    rc = g_l1api.connect();
    L1S.lmgr_conn = rc == 0;
    if (rc == 0)
        LOGI(TAG, "flip thread connected to layermanager");
    else
        LOGW(TAG, "l1.auto.connect: lmgrComponentConnect rc %d on the flip thread: the first picture waits for the "
                  "plugin's job", rc);
}

int l1_arm(l1_auto_fn fn)
{
    int rc = -1;
    pthread_mutex_lock(&g_l1m);
    if (L1S.mode_on && fn && !L1S.asserting) {
        L1S.auto_fn = fn;
        L1S.autost = AUTO_ARMED;
        L1S.again = 0;
        L1S.again_yes_ms = L1S.auto_up_ms = 0;
        L1S.again_hold = g_l1t.again_ms;
        rc = 0;
    }
    pthread_mutex_unlock(&g_l1m);
    return rc;
}

int l1_auto_end(void)
{
    int st;
    pthread_mutex_lock(&g_l1m);
    st = L1S.autost == AUTO_SHOWN ? (L1S.hmi_shows == L1S.auto_shows ? 2 : 1) : L1S.autost == AUTO_BACK ? 1 : 0;
    L1S.autost = AUTO_OFF;
    L1S.again = 0;
    pthread_mutex_unlock(&g_l1m);
    return st;
}

static void unblock_locked(long long now);

#define AUTO_AGAIN_QUICK_MS 2000   /* ours given back this soon after it went up: the next wait for a yes doubles */
#define AUTO_AGAIN_MAX_MS 3000     /* the longest such wait */

/* Ours given back from the flip thread's own show (AUTO_BACK): it may come up again (auto_again_locked) once the
 * plugin's checks have said yes for again_hold ms. A show that lasted less than AUTO_AGAIN_QUICK_MS doubles the wait:
 * checks that keep changing their mind do not show and hide the picture every few polls. */
static void again_arm_locked(void)
{
    long long now = l1_now_ms();
    unsigned base = g_l1t.again_ms, max = base > AUTO_AGAIN_MAX_MS ? base : AUTO_AGAIN_MAX_MS;
    if (L1S.auto_up_ms && now - L1S.auto_up_ms < AUTO_AGAIN_QUICK_MS)
        L1S.again_hold = L1S.again_hold < base ? base : L1S.again_hold > max / 2 ? max : L1S.again_hold * 2;
    else
        L1S.again_hold = base;
    L1S.again = 1;
    L1S.again_yes_ms = 0;
}

/* The screen goes back (flip thread): the capture first, then a list with the menu and the camera's layer, unless our own
 * first show was up and HmiMain has shown a list over it. Under the plugin's show the menu has alpha 0, which is in no
 * list of HmiMain's and transparent in ours: its opacity back too. The plugin's next job has HmiMain apply its real one.
 * again: from the flip thread's own show (not the plugin's), ours may come up again without the job
 * (auto_again_locked). */
static void auto_back_locked(const char *why, int again)
{
    static int cids[2] = {L1_CID_MENU, L1_CID_VIDEO};
    int held = L1S.autost == AUTO_HELD, rc = 0, rc2 = 0, list = held || L1S.hmi_shows == L1S.auto_shows;
    L1S.want = 0;
    L1S.autost = AUTO_BACK;
    handback_locked(why);
    if (list)
        rc = L1S.real_show(cids, 2, 0);
    if (held)
        rc2 = g_l1api.opacity(L1_CID_MENU, 255, 0);
    /* Ours may come up again without the job, also after the plugin's take: its next job, which would show the picture
     * again or hand the screen back (l1_handback ends this), can wait seconds in HmiMain's executor while the CIC starts
     * (19 s seen, the user back on CarPlay's page for 5.5 s of it with no picture). With the executor free the job
     * comes well within again_ms. */
    if (again)
        again_arm_locked();
    else
        L1S.again = 0;
    LOGI(TAG, "screen given back without the plugin's job (%s): %s rc %d, menu opacity rc %d%s", why,
         list ? "list {256, 28}" : "HmiMain's own list is up", rc, rc2,
         L1S.again ? "; ours again once the plugin's checks say yes" : "");
}

/* The hook, a cid 28 list over the flip thread's own show (handed back already, blocked): given back, ours again once
 * the view is over (auto_again_locked). */
static void auto_gone_locked(void)
{
    L1S.want = 0;
    L1S.autost = AUTO_BACK;
    again_arm_locked();
}

/* Our list {CPL_L1_CID_NONE} over the flip thread's own connection, then L1: the plugin's show step. 0 up; 1 the list
 * refused (nothing changed); -1 the take failed (given back, not tried again by the flip thread). */
static int auto_up_locked(const char *why)
{
    static int cid = CPL_L1_CID_NONE;
    int rc = L1S.real_show(&cid, 1, 0);
    if (rc != 0) {
        LOGW(TAG, "l1.auto.show: list {%d} from the flip thread (%s): rc %d: the plugin's job shows the picture", cid,
             why, rc);
        return 1;
    }
    L1S.auto_shows = L1S.hmi_shows;
    L1S.auto_ms = L1S.auto_up_ms = l1_now_ms();
    L1S.autost = AUTO_SHOWN;
    L1S.want = 1;
    if (take_locked(why) != 0) {
        auto_back_locked("take failed", 0);
        return -1;
    }
    return 0;
}

/* A picture is in the front surface and L1 is not taken: the plugin's show step, here. 0, or L1_FLIP_TAKE_FAILED. */
static int auto_show_locked(void)
{
    int rc;
    if (!L1S.lmgr_conn || L1S.blocked || L1S.paused || L1S.nopic || L1S.asserting || !L1S.auto_fn(CPL_L1AUTO_MAY))
        return 0;                        /* asked again at the next flip, or the plugin's job shows it */
    rc = auto_up_locked("first picture, without the plugin's job");
    if (rc > 0) {
        L1S.autost = AUTO_OFF;
        return 0;
    }
    if (rc < 0)
        return L1_FLIP_TAKE_FAILED;
    L1S.auto_fn(CPL_L1AUTO_SHOWN);
    return 0;
}

/* The hook, on HmiMain's thread right after its own list (without cid 28) went over the flip thread's show: the
 * plugin's job would put ours back (show list, menu hold), but it can wait seconds in HmiMain's executor. Ours again at
 * once if the checks still say yes, else the screen back (no list: HmiMain's is up). */
static void auto_answer_locked(void)
{
    static int cid = CPL_L1_CID_NONE;
    int rc;
    L1S.auto_ms = l1_now_ms();
    if (!L1S.auto_fn(CPL_L1AUTO_MAY)) {
        auto_back_locked("HmiMain showed a list over ours and the plugin's checks say no", 1);
        return;
    }
    rc = L1S.real_show(&cid, 1, 0);
    if (rc != 0) {
        if (L1S.answer_fails++ < 5)
            LOGW(TAG, "l1.auto.answer: list {%d} after HmiMain's own: rc %d: HmiMain's list stays over the picture "
                      "until the plugin's job", cid, rc);
        return;
    }
    L1S.auto_shows = L1S.hmi_shows;
    L1S.answers++;
    if (L1S.answers <= 10 || L1S.answers % 100 == 0)
        LOGI(TAG, "HmiMain showed a list over ours (no job of the plugin's yet): list {%d} again (%lu)", cid,
             L1S.answers);
}

/* Given back from the flip thread's own show (AUTO_BACK, again): ours up again, as at the first picture, once the
 * plugin's checks have said yes for again_hold ms without a no in between. Never while blocked (cid 28) or paused. The
 * unblock is checked here too: l1_tick's poll on the HMI thread can wait as long as the plugin's job. */
static void auto_again_locked(long long now)
{
    long long yes_ms;
    L1S.auto_ms = now;
    unblock_locked(now);
    if (!L1S.mode_on || !L1S.lmgr_conn || L1S.blocked || L1S.paused || L1S.nopic || L1S.asserting ||
        !L1S.auto_fn(CPL_L1AUTO_MAY)) {
        L1S.again_yes_ms = 0;
        return;
    }
    if (!L1S.again_yes_ms) {
        L1S.again_yes_ms = now ? now : 1;
        return;
    }
    yes_ms = now - L1S.again_yes_ms;
    if (yes_ms < (long long)L1S.again_hold)
        return;
    L1S.again_yes_ms = 0;
    L1S.again = 0;                       /* up, or the list refused / the take failed: then the plugin's job shows it */
    if (auto_up_locked("picture again, without the plugin's job") == 0) {
        L1S.agains++;
        LOGI(TAG, "our list shown again without the plugin's job: its checks said yes for %lld ms (%lu)", yes_ms,
             L1S.agains);
    }
}

static void auto_watch(long long now)
{
    pthread_mutex_lock(&g_l1m);
    if (L1S.autost == AUTO_SHOWN || (L1S.autost == AUTO_HELD && !L1S.blocked)) {
        L1S.auto_ms = now;
        if (!L1S.auto_fn(CPL_L1AUTO_MAY))
            auto_back_locked("the plugin's checks say no: camera, video or page", 1);
    } else if (L1S.autost == AUTO_BACK && L1S.again) {
        auto_again_locked(now);
    }
    pthread_mutex_unlock(&g_l1m);
}

void l1_auto_back(const char *why)
{
    pthread_mutex_lock(&g_l1m);
    if (L1S.autost == AUTO_SHOWN || (L1S.autost == AUTO_HELD && !L1S.blocked))
        auto_back_locked(why, 0);        /* the route ends */
    L1S.again = 0;
    pthread_mutex_unlock(&g_l1m);
}

unsigned long l1_hmi_shows(void)
{
    unsigned long n;
    pthread_mutex_lock(&g_l1m);
    n = L1S.hmi_shows;
    pthread_mutex_unlock(&g_l1m);
    return n;
}

void l1_assert(const char *why)
{
    (void)why;
    pthread_mutex_lock(&g_l1m);
    if (L1S.asserting)
        assert_locked(A_OWN);
    pthread_mutex_unlock(&g_l1m);
}

void l1_set_width(unsigned w)
{
    if (L1S.sps_w == w)
        return;
    L1S.sps_w = w;                       /* no lock, no register: the flip thread reads it at its next flip */
    LOGI(TAG, "stream SPS %u px wide: L1's window follows each picture's width as the DSP reports it (this width "
              "only if the DSP does not report one)", w);
}

/* The window of the picture l1_flip is about to put on L1: its width as the DSP reports it with the picture
 * (CPR_YCC_W), else the stream's SPS width. Logged when it changes. */
static void window_for_picture_locked(uint32_t ycc)
{
    unsigned w = (ycc & CPR_YCC_VALID) ? CPR_YCC_W(ycc) : 0u, from_dsp = w != 0;
    uint32_t wp, ws;
    int was_cut = L1S.win_ws && (L1S.win_wp || L1S.win_ws != L1_WS_FULL);
    if (!w)
        w = L1S.sps_w;
    window_calc(w, &wp, &ws);
    if (wp == L1S.win_wp && ws == L1S.win_ws)
        return;
    L1S.win_wp = wp;
    L1S.win_ws = ws;
    if (!was_cut && wp == 0 && ws == L1_WS_FULL)
        return;                          /* the full screen, as without a window: nothing to log */
    if (from_dsp)
        LOGI(TAG, "L1 window x %u, width %u (L1WP 0x%08x, L1WS 0x%08x) with this picture's flip: the picture is %u px "
                  "wide (DSP)", (unsigned)(wp & 0xffffu), (unsigned)(ws & 0xffffu), (unsigned)wp, (unsigned)ws, w);
    else
        LOGI(TAG, "L1 window x %u, width %u (L1WP 0x%08x, L1WS 0x%08x) with this picture's flip: stream SPS %u px "
                  "wide (0: none yet); the DSP does not report its pictures' width, so pictures decoded before that "
                  "SPS may show in this window", (unsigned)(wp & 0xffffu), (unsigned)(ws & 0xffffu), (unsigned)wp,
             (unsigned)ws, w);
}

int l1_flip(int idx, uint32_t ycc)
{
    int rc = 0;
    if (idx < 0 || idx >= L1_NSURF)
        return 22;                       /* not a surface of ours: nothing touched (rgb_route.c never passes one) */
    pthread_mutex_lock(&g_l1m);
    L1S.front = idx;
    /* the window goes with the surface: both are written below in one register update, applied at one vsync */
    window_for_picture_locked(ycc);
    if ((ycc & CPR_YCC_VALID) && (ycc & ~CPR_YCC_W_MASK) != (L1S.ycc & ~CPR_YCC_W_MASK)) {
        LOGI(TAG, "colour: ycc 0x%08x: %s range out, stream matrix %u %s range%s%s -> L1 matrix BT.601 limited (reset)",
             (unsigned)ycc, (ycc & CPR_YCC_FULL) ? "full" : "limited", (unsigned)CPR_YCC_MC(ycc),
             (ycc & CPR_YCC_SFULL) ? "full" : "limited", (ycc & CPR_YCC_REMAT) ? ", re-matrixed 709->601" : "",
             (ycc & CPR_YCC_COMPR) ? ", compressed to limited" : "");
        if (ycc_full(ycc) && !L1S.full_warned) {
            L1S.full_warned = 1;
            LOGE(TAG, "l1.colour.full_out: the DSP says full range out although lim is always asked for (fmt 0x%08x): "
                      "a DSP image without the lim bit? Shown with the limited matrix (shadows and highlights clipped)",
                 (unsigned)l1_fmt());
        }
        L1S.ycc = ycc;
    }
    if (L1S.paused || L1S.nopic) {
        const char *why = L1S.nopic ? "first picture" : "picture after a stall";
        L1S.paused = L1S.nopic = 0;
        if (L1S.want && !L1S.blocked && !L1S.asserting && take_locked(why) != 0)
            rc = L1_FLIP_TAKE_FAILED;
    } else if (L1S.asserting) {
        L1S.ruf_late = 0;
        rc = keep_locked(A_FLIP);
        /* No vsync applied the registers inside the RUF wait: the surface shown before may still be scanned out.
         * The caller must not let the DSP write it (no ack) and flips again at its next poll. */
        if (rc == 0 && L1S.ruf_late) {
            L1S.late_flips++;
            rc = L1_FLIP_LATE;
        }
    }
    if (rc == 0 && L1S.autost == AUTO_ARMED)
        rc = auto_show_locked();
    pthread_mutex_unlock(&g_l1m);
    return rc;
}

void l1_timer(void)
{
    long long now = l1_now_ms();
    if ((L1S.autost == AUTO_SHOWN || L1S.autost == AUTO_HELD || (L1S.autost == AUTO_BACK && L1S.again)) &&
        now - L1S.auto_ms >= (long long)g_l1t.auto_ms)
        auto_watch(now);
    if (!L1S.asserting || now - L1S.last_assert_ms < (long long)g_l1t.timer_ms)
        return;
    pthread_mutex_lock(&g_l1m);
    if (L1S.asserting && now - L1S.last_assert_ms >= (long long)g_l1t.timer_ms)
        keep_locked(A_TIMER);
    pthread_mutex_unlock(&g_l1m);
}

void l1_pause(const char *why)
{
    pthread_mutex_lock(&g_l1m);
    if (L1S.asserting || L1S.unbound) {
        handback_locked(why);
        L1S.paused = 1;
    }
    pthread_mutex_unlock(&g_l1m);
}

static void unblock_locked(long long now)
{
    if (L1S.blocked && !L1S.last_list_28 && now - L1S.last28_ms >= (long long)g_l1t.unblock_ms) {
        L1S.blocked = 0;
        LOGI(TAG, "HmiMain's lists have no cid 28 for %lld ms: L1 may be taken again", now - L1S.last28_ms);
    }
}

void l1_tick(void)
{
    long long now = l1_now_ms();
    pthread_mutex_lock(&g_l1m);
    if (L1S.post_ms && now >= L1S.post_ms && L1S.regs) {
        volatile uint32_t *r = L1S.regs;
        L1S.post_ms = 0;
        L1S.post_logged++;
        LOGI(TAG, "L1 applied, %s: DCM1 0x%08x (L1E %u) L1M 0x%08x L1EM 0x%08x; L1YCR0/1 0x%08x 0x%08x, L1YCG0/1 0x%08x "
                  "0x%08x, L1YCB0/1 0x%08x 0x%08x (%s)",
             L1S.post_why, (unsigned)r[L1R_DCM1], (unsigned)((r[L1R_DCM1] & L1_DCM1_L1E) != 0), (unsigned)r[L1R_L1M],
             (unsigned)r[L1R_L1EM], (unsigned)r[L1R_YC0], (unsigned)r[L1R_YC0 + 1], (unsigned)r[L1R_YC0 + 2],
             (unsigned)r[L1R_YC0 + 3], (unsigned)r[L1R_YC0 + 4], (unsigned)r[L1R_YC0 + 5],
             ycc_is(r, k_ycc_reset) ? "the reset matrix" : "not the reset matrix");
    }
    if (L1S.unbound && !L1S.asserting && now - L1S.retry_ms >= (long long)g_l1t.retry_ms) {
        int rc = bind_back_locked();
        L1S.retry_ms = now;
        if (rc == 0)
            LOGI(TAG, "capture bound back (retry)");
        else if (L1S.bind_fails < 20)
            LOGE(TAG, "l1.capture.bind_back: retry rc %d (%lu failures)", rc, L1S.bind_fails);
    }
    if (L1S.disable_pending && !L1S.asserting) {
        int rc;
        g_l1api.disable(L1S.layer);
        rc = g_l1api.update(L1S.layer, 0);
        L1S.disable_pending = rc != 0;
        if (!rc)
            LOGI(TAG, "L1 disabled (retry after a failed update at the hand-back)");
    }
    unblock_locked(now);
    if (L1S.mode_on && now - L1S.stats_t0 >= (long long)g_l1t.stats_ms) {
        unsigned long d[A_N], sum = 0;
        double mins = (double)(now - L1S.stats_t0) / 60000.0;
        int i;
        for (i = 0; i < A_N; i++) {
            d[i] = L1S.asserts[i] - L1S.stats_asserts[i];
            sum += d[i];
            L1S.stats_asserts[i] = L1S.asserts[i];
        }
        LOGI(TAG, "re-asserts %.0f per minute (%lu in %.1f s: flip %lu, HmiMain show %lu, own show %lu, timer %lu, take "
                  "%lu); update errors %lu, slowest update %.1f ms; %s; hand-backs %lu, cid 28 blocks %lu; L1C set %lu "
                  "after driver updates (%lu in all: %lu joined the driver's vsync); register flips %lu (%s; "
                  "%lu times L1 not ours -> driver, %lu register fixes by the timer, RUF wait max %.1f ms, %lu timeouts, %lu "
                  "flips not applied in the wait: not acked, flipped again)",
             mins > 0 ? (double)sum / mins : 0.0, sum, (double)(now - L1S.stats_t0) / 1000.0, d[A_FLIP], d[A_HMI],
             d[A_OWN], d[A_TIMER], d[A_TAKE], L1S.upd_errs, L1S.upd_max_ms,
             L1S.asserting ? "taken" : L1S.unbound ? "capture UNBOUND (bind back failing)" : "capture bound", L1S.handbacks,
             L1S.blocks, L1S.l1c_fixes - L1S.stats_l1c, L1S.l1c_fixes, L1S.l1c_joined,
             L1S.rflips - L1S.stats_rflips, L1S.regflip ? "on" : "off", L1S.rflip_gf, L1S.reg_fixes, L1S.ruf_max_ms,
             L1S.ruf_timeouts, L1S.late_flips);
        L1S.stats_l1c = L1S.l1c_fixes;
        L1S.stats_rflips = L1S.rflips;
        L1S.ruf_max_ms = 0;
        L1S.stats_t0 = now;
        L1S.upd_max_ms = 0;
    }
    pthread_mutex_unlock(&g_l1m);
}

int l1_state(void)
{
    int st;
    pthread_mutex_lock(&g_l1m);
    unblock_locked(l1_now_ms());
    st = !L1S.mode_on ? L1ST_OFF : L1S.blocked ? L1ST_BLOCKED : L1S.autost == AUTO_BACK ? L1ST_GIVEN : L1S.paused ? L1ST_PAUSED : L1S.asserting ? L1ST_TAKEN : L1ST_READY;
    pthread_mutex_unlock(&g_l1m);
    return st;
}

uint32_t l1_ycc(void) { return L1S.ycc; }

#ifndef __QNXNTO__
void l1_test_links(struct l1_link *map) { g_test_links = map; }
void l1_test_regs(volatile uint32_t *page)
{
    pthread_mutex_lock(&g_l1m);
    g_test_regs = page;
    L1S.regs = NULL;                     /* mapped again (and checked) at the next set-up */
    L1S.l1c_logged = L1S.l1em_logged = 0;
    L1S.l1c_fixes = L1S.l1c_joined = L1S.stats_l1c = 0;
    L1S.regflip = L1S.regflip_logged = L1S.ruf_logged = 0;
    L1S.learn_left = L1S.learn_logged = L1S.applied_logged = 0;
    L1S.rflips = L1S.rflip_gf = L1S.reg_fixes = L1S.ruf_timeouts = L1S.stats_rflips = L1S.late_flips = 0;
    L1S.ruf_late = 0;
    L1S.ycc_have = L1S.ycc_logged = L1S.post_logged = 0;
    L1S.post_ms = 0;
    pthread_mutex_unlock(&g_l1m);
}
void l1_test_reset(void)
{
    pthread_mutex_lock(&g_l1m);
    L1S.hook = 0;
    L1S.api_tried = L1S.api_ok = 0;
    L1S.objs = 0;
    L1S.objs_fail = NULL;
    L1S.mode_on = L1S.want = L1S.asserting = L1S.unbound = L1S.blocked = L1S.paused = 0;
    L1S.autost = AUTO_OFF;
    L1S.again = 0;
    L1S.last28_ms = L1S.last_no28_ms = 0;
    L1S.last_list_28 = L1S.disable_pending = 0;
    memset(L1S.s, 0, sizeof L1S.s);
    L1S.nsurf = 0;
    L1S.ycc = 0;
    L1S.win_wp = L1S.win_ws = 0;
    L1S.sps_w = 0;
    L1S.full_warned = 0;
    pthread_mutex_unlock(&g_l1m);
}
#endif

#undef TAG
