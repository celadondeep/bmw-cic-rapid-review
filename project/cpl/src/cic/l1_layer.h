/* Hardware layer L1 (gf 6) for the native 1280x480 picture, libcicplay inside HmiMain (l1_layer.c).
 *
 * The L1 route: the DSP writes YCbCr 4:2:2 into three 1280x480 surfaces of our own on L1 (L1_NSURF), which
 * Carmine converts to RGB in hardware. Three surfaces allow the DSP to write the next picture while a flip to
 * the previous one waits for vsync: one surface is on screen, one holds the newest finished picture, and one is
 * being written. This is the only CarPlay video route: a failure stops the display (rgb_route.c), the capture bound back.
 *
 * Safety: L1 is the capture's layer (reversing camera, DVD, TV, AUX video, Android Auto). Taking it means
 * unbinding the capture, and nobody but us binds it again. So every way out runs l1_handback(), which is
 * idempotent: re-asserts off, L1 disabled with its colour adjustments neutral, the capture bound back.
 * HmiMain's lmgrShowDisplayables import is wrapped: a list with cid 28 hands back before the original runs.
 *
 * Threads: rgb_route.c's flip thread (flips, timer), the HMI thread (take, release, polls, own shows), and
 * whichever HmiMain thread calls lmgrShowDisplayables (the hook). Every libgf call here is under one mutex. */
#ifndef CIC_L1_LAYER_H
#define CIC_L1_LAYER_H

#include <stdint.h>

#include "lmgr_gf_api.h"

#define L1_W 1280
#define L1_H 480
#define L1_GF_LAYER 6               /* gf 6 = hardware L1, the only YCbCr layer */
#define L1_GF_FORMAT 0x1002110u     /* UYVY (libgf _gf_get_disp_format 0xca60 -> display format 0x1040000c) */
#define L1_STRIDE 2560u             /* carmine_alloc_surface: (1280 * 2 + 63) & ~63 */
#define L1_NSURF 3                  /* triple-buffered surfaces (1,228,800 B each in VRAM) */

/* Carmine display 0's registers: BAR3 + 0x100000 (devg-carmine carmine_init maps BAR3 and clears L1M at +0x100030).
 * We never call gf_layer_set_surfaces on L1: carmine_layer_set_surface (0x22f60) both omits L1M.L1C (8 bpp) and
 * unconditionally sets piVar13[6] |= 3 (L1EM.CAOFS = 2, +2 bytes/line = Cb/Cr swap + 1 px shift), permanently poisoning
 * L1 for the reversing camera on every later carmine_layer_program(L1). Instead, l1_layer.c programs L1DA, L1DA2 and
 * L1M_OURS directly via BAR3 after gf_layer_update(NO_WAIT_VSYNC). Word indexes in the page. */
#define L1_REG_DISP0 0x100000u
#define L1_REG_SPAN 0x1000u
#define L1R_HDP (0x08u / 4)         /* bits 11-0: display width - 1 (1279 here) */
#define L1R_L1M (0x30u / 4)
#define L1R_L1DA (0x34u / 4)          /* L1's origin address (VRAM offset: paddr - BAR2 CPU base) */
#define L1R_L1DA2 (0x38u / 4)         /* L1's start address (= L1DA with source viewport 0,0) */
#define L1R_DCM1 (0x100u / 4)         /* layer enables; devg-carmine's bit for gf layer n is 1 << (23 - n): L1E bit 17 */
#define L1_DCM1_L1E (1u << 17)
#define L1R_DCM2 (0x104u / 4)       /* bit 0 RUM (registers apply at a vsync), bit 1 RUF (apply at the next one) */
#define L1R_L1EM (0x120u / 4)       /* bits 25-24 VMAG; bits 12-0 CAOFS (capture offset, must stay 0) */
#define L1EM_CAOFS_MASK 0x1fffu
#define L1R_L1WP (0x124u / 4)
#define L1R_L1WS (0x128u / 4)
#define L1M_C 0x80000000u           /* direct colour, 16 bits per pixel (0: indirect, 8 bits per pixel) */
#define L1M_YC 0x40000000u
#define L1M_CS 0x20000000u          /* capture mode (the camera): never touched */
/* libgf iod_layer_update (B1107 0x1efe0, B1009 0x1efa0): bit 0 clears wait_vsync so carmine_layer_update_end (0x23c20,
 * vsyncworkaround = 0) returns immediately after programming L1 and writing DCM2 = 3, letting l1c_locked overwrite
 * L1DA / L1DA2 / L1M_OURS before the next vsync latches 0. */
#define L1_GF_UPDATE_NO_WAIT_VSYNC 1u

/* Timings (the host test shortens them). */
struct l1_timing {
    unsigned timer_ms;       /* taken and no re-assert this long: one from the flip thread (a root set_props puts L1 in capture mode) */
    unsigned unblock_ms;     /* a list with cid 28: blocked until HmiMain showed lists without it for this long */
    unsigned stats_ms;       /* the re-assert line */
    unsigned retry_ms;       /* a bind back that failed is tried again this often (l1_tick) */
    unsigned auto_ms;        /* the plugin's checks (l1_arm) asked again this often while our picture has the screen */
    unsigned again_ms;       /* given back by the flip thread: the checks say yes this long before our list goes up again */
};
extern struct l1_timing g_l1t;

/* The car's calls (dlsym'd by l1_load; the host test fills it with fakes).
 * gf_layer_set_surfaces is intentionally omitted: calling it on L1 permanently poisons devg-carmine's L1EM shadow. */
struct l1_api {
    gf_dev_attach_fn dev_attach;
    gf_display_attach_fn display_attach;
    gf_layer_attach_fn layer_attach;
    gf_layer_viewport_fn src_vp, dst_vp;
    gf_layer_fn enable, disable;
    gf_layer_int_fn brightness, contrast, saturation, hue;
    gf_layer_set_blending_fn blending;
    gf_layer_update_fn update;
    gf_surface_create_layer_fn create;
    gf_surface_get_info_fn info;
    gf_surface_free_fn free;
    gf_dev_select_zone_fn zone;
    gf_dev_get_meminfo_fn meminfo;
    gf_vcap_attach_fn vcap_attach;
    gf_vcap_bind_to_layer_fn vcap_bind;
    gf_vcap_update_fn vcap_update;
    lmgr_show_fn show;               /* the layermanager client's lmgrShowDisplayables (dlsym) */
    lmgr_connect_fn connect;         /* its lmgrComponentConnect; optional: without it l1_arm arms nothing */
    lmgr_opacity_fn opacity;         /* its lmgrSetOpacity; optional: without it the screen is not given back after l1_take */
};
extern struct l1_api g_l1api;

struct l1_surface {
    gf_handle h;
    lp_surface_info info;
    uint64_t paddr;
    uint32_t bus;
};

/* States for cicplay_l1_state() (cpl_paths.h has the same numbers for CPPlugin). */
enum { L1ST_OFF = 0, L1ST_READY = 1, L1ST_TAKEN = 2, L1ST_BLOCKED = 3, L1ST_PAUSED = 4, L1ST_GIVEN = 5 };

/* HMI thread, at a route start with nothing set up. 0: libgf objects, the hook and all L1_NSURF surfaces are
 * there (in s[]); else -1 and *code says why (a stable error code, logged). Nothing of L1
 * is taken. The libgf objects and the hook stay for the process; the surfaces until l1_surfaces_free. */
int l1_setup(struct l1_surface s[L1_NSURF], const char **code);
/* HMI thread, once the DSP is idle after a stop (hands back first if needed). */
void l1_surfaces_free(void);
/* The host block's fmt word for this route (0x10 | order << 8 | swapc << 10 | lim << 12): order L1_ORDER, no
 * swap, lim always set (BT.601 limited output), so fmt 0x1010. Order 0 (bytes Cb Y0 Cr Y1, Carmine manual §7.3.4)
 * gives true colours on both CarPlay and the reversing camera because gf_layer_set_surfaces is never called and
 * L1EM.CAOFS stays 0 (a non-zero CAOFS of 2 shifts lines by +2 bytes, swapping Cb/Cr and shifting luma 1 pixel
 * left). */
#define L1_ORDER 0u
uint32_t l1_fmt(void);

/* Plugin (HMI thread): it shows its own list and wants L1 on screen. 0 taken (or 1: blocked or paused,
 * taken later by itself), -1 the unbind failed (the route fails). */
int l1_take(void);
/* Plugin or route: the screen goes back; also every exit path. Idempotent. */
void l1_handback(const char *why);
/* The first picture without the plugin: its next job on the HMI thread, which would show the list {CPL_L1_CID_NONE} and
 * take L1, can wait seconds for HmiMain's executor while the CIC starts. l1_arm (HMI thread, right after the route's
 * start): the flip thread then does both itself at the first picture it flips, the list over a layermanager connection
 * of its own (l1_thread_connect). Nothing is shown before there is a picture.
 *  - fn(CPL_L1AUTO_MAY), at each flip until then: 1 when the plugin's own checks (camera guard, video layer 26, picture
 *    hidden) allow it. Never while L1 is blocked (cid 28). The list goes out under this file's mutex, so a cid 28 list of
 *    HmiMain's either is seen first (blocked) or comes after ours (and replaces it).
 *  - fn(CPL_L1AUTO_SHOWN), once it is shown.
 *  - Until the plugin's job takes over, fn(CPL_L1AUTO_MAY) is asked every auto_ms: 0 gives the screen back (capture
 *    bound, then the list {256, 28} unless HmiMain has shown one of its own since).
 *  - Until then, a list of HmiMain's on display 0 without cid 28 is answered at once, in the hook on HmiMain's thread:
 *    fn(CPL_L1AUTO_MAY) 1 shows ours over it again, 0 gives the screen back (no list: HmiMain's is up).
 *  - Until then too, once the flip thread has given the screen back (fn said 0, or a cid 28 list came), fn(CPL_L1AUTO_MAY)
 *    is asked on every auto_ms while L1 is not blocked; when it has said 1 for again_ms without a 0 in between, our list
 *    and L1 come back as at the first picture. A show given back again within 2 s doubles that wait (up to 3 s).
 *  - From l1_take on (the plugin's own show: HmiMain's menu surface has alpha 0 then) the question goes on every auto_ms,
 *    so that a camera or parking view never waits for the plugin's next job. 0 binds the capture back, shows {256, 28}
 *    and gives the menu surface its opacity back (HmiMain's SetAlpha had sent alpha 0 on to layermanager). The state is
 *    L1ST_GIVEN until the plugin has put HmiMain's own alpha and list back (l1_handback, then l1_auto_end). Until then,
 *    and at a camera's list, HmiMain's lists get the menu (256) that its alpha 0 keeps out of them. Until then too, ours
 *    comes back as above once fn(CPL_L1AUTO_MAY) has said 1 for again_ms (the user back while the job still waits).
 *  - l1_handback or a stop disarm it.
 * fn runs with the mutex held: it must not call into this file. If the list or the connection fails, the plugin's job
 * shows the picture as without l1_arm. 0 armed. */
typedef int (*l1_auto_fn)(int ev);
int l1_arm(l1_auto_fn fn);
/* Plugin, at its own show and at every way out (after the hand-back): 0 the flip thread has put no list up since the
 * arm; 1 it has, and HmiMain's own has to go back (or ours up again); 2 it has and ours is still the one shown. Ends it:
 * nothing is shown again by the flip thread after it, nor after l1_handback, nor after l1_take until the flip thread has
 * given the screen back itself. */
int l1_auto_end(void);
/* Flip thread: the route ended with our picture still up: the HMI's list back at once. */
void l1_auto_back(const char *why);
/* Flip thread, once: its layermanager connection. */
void l1_thread_connect(void);
/* Plugin, right after a show list of its own on display 0. */
void l1_assert(const char *why);
/* Screen thread, when the phone's SPS gives a new picture width. The DSP writes a picture narrower than L1_W at
 * column 0 of the 1280x480 surfaces and never clears the columns to its right, so L1's window (L1WP / L1WS) is cut to
 * the picture's width and centred; the screen beside it stays black. 0 or L1_W (CarPlay) is the full screen, exactly
 * as before. The window is not written here: l1_flip writes it with each picture's surface, in the same register
 * update, from the width the DSP reports with that picture (CPR_YCC_W). This width stands in only when the DSP does
 * not report one. Takes no lock and never waits. */
void l1_set_width(unsigned w);
/* HmiMain's show lists on display 0 so far (through the hook; the plugin's own, by dlsym, are not counted). The
 * plugin re-shows its list only when this count changes, since blindly re-showing blanks L1 each time. */
unsigned long l1_hmi_shows(void);
/* Flip thread: picture in surface idx (0..L1_NSURF-1) is the new front (re-assert with it while taken), its ycc
 * word (with CPR_YCC_W, the picture's width: L1's window, written in the same update as the surface). 0: done, and
 * the surface that was on screen before is off it (applied at a vsync, or L1 is not on screen): the DSP may be told
 * so (ack). L1_FLIP_LATE: written, but the hardware did not apply it (no vsync in the RUF wait):
 * the old front may still be scanned out, so no ack; called again at the next poll. L1_FLIP_TAKE_FAILED: the take
 * after a stall failed. Else gf_layer_update's rc (positive; 22 for an idx that is no surface). */
#define L1_FLIP_TAKE_FAILED (-2)
#define L1_FLIP_LATE (-3)
int l1_flip(int idx, uint32_t ycc);
/* Flip thread, each poll: the timer re-assert. */
void l1_timer(void);
/* Route: a DSP stall (no picture while the phone sends): hand back until the next picture. */
void l1_pause(const char *why);
/* HMI thread, every poll: a bind back that failed is tried again, the per-minute line, the unblock. */
void l1_tick(void);
/* L1ST_* for the plugin (without the route's mode). */
int l1_state(void);
/* Bit 31 valid, bit 0 full range: the ycc word last applied (0 none). */
uint32_t l1_ycc(void);

#ifndef __QNXNTO__
/* Host tests: the hook installed into this link map (struct l1_link list) instead of _r_debug's. */
struct l1_link;
void l1_test_links(struct l1_link *map);
void l1_test_reset(void);
/* Host tests: called in each turn of the RUF wait instead of sleeping (a test that plays the vsync itself). */
extern void (*l1_test_ruf_hook)(void);
/* Host tests: display 0's register page (L1_REG_SPAN bytes) instead of BAR3 + L1_REG_DISP0; NULL: none (set-up refused). */
void l1_test_regs(volatile uint32_t *page);
#endif

#endif
