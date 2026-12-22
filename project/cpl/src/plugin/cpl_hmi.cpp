/* cpl_hmi.cpp: HMI runtime for BMW CIC CarPlay, linked into libcicplay.so (HDD).
 *
 * Moved out of CPPlugin.so (NOR flash) so CPPlugin.so stays a small shim (~12-16 KB)
 * on tight /mnt/EFS_RO partitions. Contains everything that runs once libcicplay.so
 * is loaded: HmiMain build profiles, IBA display/audio/voice/L1 state machine,
 * key/PTT/Tel/TUI/GPS hooks and SH4 scanners, HSCT connection table resolver,
 * camera/PDC guard, and the auto-open / USB-hang reconnect loop.
 *
 * No bmw:: C++ types, no new/delete, no exceptions/RTTI: libcicplay.so keeps its
 * pure C runtime dependencies (libusbdi, libm, libc only). */
#include "cpl_messages.h"
#include "cpl_i18n.h"
#include "cpl_meta_hmi.h"
#ifndef CPL_HMI_HOST_TEST
#include "cpl_paths.h"
#include "cpl_hmi_api.h"
#ifdef __QNX__
extern "C" {
int open(const char*, int, ...);
int write(int, const void*, unsigned int);
int close(int);
int read(int, void*, unsigned int);
int fsync(int);
int unlink(const char*);
int mkdir(const char*, int);
int access(const char*, int);
struct timespec { long tv_sec; long tv_nsec; };
int clock_gettime(int, struct timespec*);
int nanosleep(const struct timespec*, struct timespec*);
unsigned int sleep(unsigned int);
int pthread_create(int*, const void*, void* (*)(void*), void*);
int pthread_detach(int);
int pthread_join(int, void**);
int pthread_self(void);
int pthread_mutex_init(void*, const void*);
int pthread_mutex_lock(void*);
int pthread_mutex_unlock(void*);
void* dlopen(const char*, int);
void* dlsym(void*, const char*);
int spawnl(int, const char*, const char*, ...);
int waitpid(int, int*, int);
int kill(int, int);
int shm_open(const char*, int, ...);
void* mmap(void*, unsigned int, int, int, int, long);
int munmap(void*, unsigned int);
int* __get_errno_ptr(void);
}
#define errno (*__get_errno_ptr())
#define ESRCH 3
#define ECHILD 10
#define EINTR 4
#define P_NOWAIT 1
#define WNOHANG 0x0040
#define O_WRONLY 0x0001
#define O_APPEND 0x0008
#define O_CREAT  0x0100
#define O_TRUNC  0x0200
#else
#include <errno.h>
#include <fcntl.h>
#include <dlfcn.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#ifndef P_NOWAIT
#define P_NOWAIT 1
#endif
static int spawnl(int, const char*, const char*, ...) { return -1; }
static int host_mtx_init(void* m, const void* a) { return pthread_mutex_init((pthread_mutex_t*)m, (const pthread_mutexattr_t*)a); }
static int host_mtx_lock(void* m) { return pthread_mutex_lock((pthread_mutex_t*)m); }
static int host_mtx_unlock(void* m) { return pthread_mutex_unlock((pthread_mutex_t*)m); }
static int host_pth_create(int* t, const void* a, void* (*fn)(void*), void* arg) {
    pthread_t pt = 0; int rc = pthread_create(&pt, (const pthread_attr_t*)a, fn, arg);
    if (t) *t = (int)(unsigned long)pt;
    return rc;
}
static int host_pth_detach(int t) { return pthread_detach((pthread_t)(unsigned long)t); }
static int host_pth_join(int t, void** r) { return pthread_join((pthread_t)(unsigned long)t, r); }
static int host_pth_self(void) { return (int)(unsigned long)pthread_self(); }
#define pthread_mutex_init host_mtx_init
#define pthread_mutex_lock host_mtx_lock
#define pthread_mutex_unlock host_mtx_unlock
#define pthread_create host_pth_create
#define pthread_detach host_pth_detach
#define pthread_join host_pth_join
#define pthread_self host_pth_self
#endif

#if defined(__QNX__) || defined(__SH__) || defined(__i386__)
typedef char hmi_pointer_must_be_32_bits[sizeof(void*) == 4 ? 1 : -1];
#endif

extern "C" {
int cicplay_start(void);
int cicplay_busy(void);
int cicplay_video_ready(void);
const char* cicplay_status(void);
const char* cicplay_result(void);
int cicplay_input(int, int, int);
int cicplay_location(const struct cpl_location*);
int cicplay_video_route(int);
int cicplay_watch_start(void);
void cicplay_watch_stop(void);
int cicplay_arrivals(void);
int cicplay_apple_present(void);
int cicplay_wired_present(void);
int cicplay_usb_hung(void);
int cicplay_voice_wanted(void);
void cicplay_voice_connection(int);
int cicplay_prompt_wanted(void);
void cicplay_prompt_connection(int);
int cicplay_dra300_probe(void);
int cicplay_audio_state(void);
int cicplay_rgb_offered(void);
int cicplay_rgb_start(void);
int cicplay_rgb_poll(void);
void cicplay_rgb_stop(void);
int cicplay_l1_state(void);
int cicplay_l1_take(void);
void cicplay_l1_release(const char*);
void cicplay_l1_assert(const char*);
unsigned long cicplay_l1_hmi_shows(void);
int cicplay_l1_arm(int (*)(int));
int cicplay_l1_auto_end(void);
int cicplay_take_request_ui(void);
int cicplay_call_state(void);
}

namespace {
enum {
    MODEL_STATUS = 382,
    MODEL_SCREEN = 386,
    EVENT_OPEN_CP = 402, EVENT_MAIN = 406
};
#endif /* !CPL_HMI_HOST_TEST */
/* enum airplay_button values (src/airplay/airplay.h), passed through cicplay_input. */
enum { AP_BUTTON_SELECT = 0, AP_BUTTON_HOME = 1, AP_BUTTON_BACK = 2,
       AP_BUTTON_PLAY = 3, AP_BUTTON_PAUSE = 4, AP_BUTTON_PLAY_PAUSE = 5,
       AP_BUTTON_NEXT = 6, AP_BUTTON_PREVIOUS = 7,
       AP_BUTTON_CALL_ACCEPT = 8, AP_BUTTON_CALL_END = 9,
       AP_BUTTON_MUTE = 10,
       AP_BUTTON_SIRI = 11 /* sent as requestSiri (down / up) */ };

/* ---------------- small helpers (no printf in the plugin) ---------------- */
static unsigned int put_int(char* buf, unsigned int pos, int v) {
    char tmp[12]; unsigned int n = 0;
    unsigned int u = v < 0 ? (unsigned int)(-v) : (unsigned int)v;
    if (v < 0) buf[pos++] = '-';
    do { tmp[n++] = (char)('0' + u % 10); u /= 10; } while (u);
    while (n) buf[pos++] = tmp[--n];
    return pos;
}
static unsigned int put_str(char* buf, unsigned int pos, const char* s) {
    while (*s) buf[pos++] = *s++;
    return pos;
}
static unsigned int put_hex(char* b, unsigned int n, unsigned long v) {
    static const char d[] = "0123456789abcdef";
    for (int s = 28; s >= 0; s -= 4) b[n++] = d[(v >> s) & 15];
    return n;
}
static unsigned int str_eq(const char* a, const char* b) {
    while (*a && *a == *b) { ++a; ++b; }
    return *a == *b;
}
static void copy_str(char* to, const char* from, unsigned cap) {
    unsigned i = 0; for (; from && from[i] && i + 1 < cap; ++i) to[i] = from[i]; to[i] = 0;
}
static long mono_ms() {
    struct timespec t; clock_gettime(2 /* CLOCK_MONOTONIC */, &t);
    return t.tv_sec * 1000L + t.tv_nsec / 1000000L;
}
static int file_exists(const char* p) { return access(p, 0) == 0; }
#include "cpl_auto_mark.h"
static int touch(const char* p, int sync) {
    int f = open(p, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (f < 0) return 0;
    if (sync) { if (write(f, "1\n", 2) != 2) { close(f); return 0; } fsync(f); }
    close(f); return 1;
}
static const char* snap(const char* src, char* buf, unsigned int cap) {
    unsigned int i = 0;
    if (src) for (; i + 1 < cap && src[i]; ++i) buf[i] = src[i];
    buf[i] = 0; return buf;
}

/* ---------------- logging: only while logs.on exists ---------------- */
static volatile int g_logs = 0;
static int clog(const char* s) {
    if (!g_logs) return 1;
    int f = open(CPL_LOGDIR "/plugin.log", O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (f < 0) return 1;
    /* monotonic ms first so display steps can be lined up with cicaalive's log,
       which counts from its spawn (logged here as "cicaalive pid") */
    char t[24]; unsigned k = put_int(t, 0, (int)mono_ms()); t[k++] = ' ';
    if (write(f, t, k) < 0) { close(f); return 1; }
    unsigned n = 0; while (s[n]) ++n;
    if (write(f, s, n) >= 0) { (void)!write(f, "\n", 1); }
    close(f);
    return 1;
}
static void clog_val(const char* tag, int value) {
    if (!g_logs) return;
    char b[112]; unsigned n = put_str(b, 0, tag); n = put_str(b, n, "="); n = put_int(b, n, value); b[n] = 0; clog(b);
}

/* ---------------- host shim bridge (CPPlugin.so) ---------------- */
static cpl_hmi_host g_host;
static void* g_app = 0;
static int g_hmi_tid = -1;

/* ---------------- page language (cpl_i18n.h) ---------------- */
/* CPPlugin.so tells us the CIC's mmi.language number (cicplay_hmi_lang). Everything inside keeps working with the
 * English texts; tr_append() swaps them for the page only. The status line is made of parts joined by " | ", each
 * looked up on its own. */
static volatile int g_lang = CPL_LANG_EN;
static unsigned long g_ui_mtx[16];
static volatile int g_ui_mtx_ready = 0;
/* The newest status line in English, whoever sent it (this library or CPPlugin.so through cicplay_hmi_status), so a
 * language change re-sends the line that is on the page and never an older one. Under g_ui_mtx. */
static char g_ui_status[480];
static unsigned int put_cap(char* buf, unsigned int pos, unsigned int cap, const char* s) {
    while (*s && pos + 1 < cap) buf[pos++] = *s++;
    return pos;
}
static const cpl_tr* tr_lookup(const char* en) { return cpl_tr_row(kCplTr, sizeof kCplTr / sizeof kCplTr[0], en); }
/* en in the page language, appended to buf. */
static unsigned int tr_append(char* buf, unsigned int pos, unsigned int cap, const char* en) {
    int lang = g_lang;
    const cpl_tr* r = lang != CPL_LANG_EN ? tr_lookup(en) : 0;
    return r ? cpl_tr_put(buf, pos, cap, r, lang) : put_cap(buf, pos, cap, en);
}
/* One status part. No row of its own: a row "prefix%s" whose prefix starts the part is used, with the rest of the
 * part (itself looked up) put where the %s is. */
static unsigned int tr_status_part(char* buf, unsigned int pos, unsigned int cap, const char* part) {
    if (tr_lookup(part)) return tr_append(buf, pos, cap, part);
    for (const cpl_tr* r = kCplTr; r < kCplTr + sizeof kCplTr / sizeof kCplTr[0]; ++r) {
        unsigned k = 0;
        while (r->en[k] && r->en[k] != '%' && r->en[k] == part[k]) ++k;
        if (r->en[k] != '%' || r->en[k + 1] != 's' || r->en[k + 2]) continue;
        char tmpl[192];
        unsigned m = cpl_tr_put(tmpl, 0, sizeof tmpl, r, g_lang), i = 0;
        tmpl[m] = 0;
        for (; tmpl[i] && !(tmpl[i] == '%' && tmpl[i + 1] == 's'); ++i)
            if (pos + 1 < cap) buf[pos++] = tmpl[i];
        pos = tr_append(buf, pos, cap, part + k);
        return tmpl[i] ? put_cap(buf, pos, cap, tmpl + i + 2) : pos;
    }
    return put_cap(buf, pos, cap, part);
}
static void status_remember(const char* v) {
    if (g_ui_mtx_ready) { pthread_mutex_lock(g_ui_mtx); copy_str(g_ui_status, v, sizeof g_ui_status); pthread_mutex_unlock(g_ui_mtx); }
}
/* remember 0: a re-send of the remembered line, which must not replace a newer one sent meanwhile. */
static void ui_send(void* a, unsigned m, const char* v, int remember) {
    if (!a || !g_host.ui) return;
    if (!v) v = "";
    if (m == MODEL_STATUS && remember) status_remember(v);
    if (m != MODEL_STATUS || g_lang == CPL_LANG_EN) { g_host.ui(a, m, v); return; }
    char line[sizeof g_ui_status], part[200], out[640];
    copy_str(line, v, sizeof line);
    unsigned n = 0;
    for (const char* p = line; ; ) {
        const char* sep = p;
        while (*sep && !(sep[0] == ' ' && sep[1] == '|' && sep[2] == ' ')) ++sep;
        unsigned len = (unsigned)(sep - p) < sizeof part ? (unsigned)(sep - p) : sizeof part - 1;
        for (unsigned i = 0; i < len; ++i) part[i] = p[i];
        part[len] = 0;
        n = tr_status_part(out, n, sizeof out, part);
        if (!*sep) break;
        n = put_cap(out, n, sizeof out, " | ");
        p = sep + 3;
    }
    out[n] = 0;
    g_host.ui(a, m, out);
}
static void ui(void* a, unsigned m, const char* v) { ui_send(a, m, v, 1); }
static inline void host_trigger(void* a, unsigned e) { if (a && g_host.trigger_event) g_host.trigger_event(a, e); }
static inline void location_activate(void* a) { if (a && g_host.location_activate) g_host.location_activate(a); }
static int spawn(void* (*fn)(void*)) {
    int tid = 0;
    int rc = pthread_create(&tid, 0, fn, 0);
    if (rc == 0) pthread_detach(tid);
    return rc;
}
static void status_line(void* app);
/* ---------------- libcicplay ---------------- */
typedef int (*fn_int)(void);
typedef void (*fn_void)(void);
typedef int (*fn_int1)(int);
typedef const char* (*fn_str)(void);
typedef int (*fn_input)(int, int, int);
typedef int (*fn_location)(const struct cpl_location*);
static fn_int g_cp_start = 0, g_cp_busy = 0, g_cp_video = 0;
static fn_str g_cp_status = 0, g_cp_result = 0;
static fn_input g_cp_input = 0;
static fn_location g_cp_location = 0;
static fn_int1 g_cp_route = 0;
/* USB watch for auto-open; optional (auto-open is off without them). */
static fn_int g_cp_watch_start = 0, g_cp_arrivals = 0, g_cp_present = 0;
static fn_int g_cp_usb_hung = 0;         /* optional: no reconnect after a USB hang without it */
static fn_int g_cp_wired = 0;            /* optional: without it auto-open always waits CPL_AUTO_SETTLE_MS */
static fn_void g_cp_watch_stop = 0;
/* Voice (Siri, calls); optional: without both, no audio connection 0x31 and no
 * steering-wheel voice key (see the voice section). */
typedef void (*fn_void1)(int);
static fn_int g_cp_voice_wanted = 0;
static fn_void1 g_cp_voice_conn = 0;
/* Prompts (stream 101 on FABNavi); optional: without both, no audio connection 0x58 and the prompts are not heard. */
static fn_int g_cp_prompt_wanted = 0;
static fn_void1 g_cp_prompt_conn = 0;
/* CarPlay's sound, the DRA300's decoder 3 (required: without both the library is refused as incompatible; there is
 * no other media sound path). Prompts play separately on FABNavi under 0x58 (prompt_tick). */
static fn_int g_cp_dra_probe = 0, g_cp_audio_state = 0;
/* Native 1280x480 route on L1 (libcicplay rgb_route.c, l1_layer.c): without all eight no display start
 * (rgb_missing()). See the native route section below. */
typedef void (*fn_vstr)(const char*);
static fn_int g_cp_rgb_offered = 0, g_cp_rgb_start = 0, g_cp_rgb_poll = 0;
static fn_void g_cp_rgb_stop = 0;
static fn_int g_cp_l1_state = 0, g_cp_l1_take = 0;
static fn_vstr g_cp_l1_release = 0, g_cp_l1_assert = 0;
typedef unsigned long (*fn_ulong)();
static fn_ulong g_cp_l1_hmi_shows = 0;   /* optional: HmiMain's show lists so far; menu_hold re-shows only after one */
typedef int (*fn_arm)(int (*)(int));
static fn_arm g_cp_l1_arm = 0;           /* optional, with the next: the first picture without our next job (l1_auto) */
static fn_int g_cp_l1_auto_end = 0;
static fn_int g_cp_take_request_ui = 0;  /* optional: phone -> car requestUI (OEM exit icon) */
static fn_int g_cp_call_state = 0;       /* optional: CPL_CALL_* for steering-wheel telephone button */
#ifdef CPL_HMI_HOST_TEST
static unsigned long g_lib_mtx[16];
static int g_lib_ready = 0;
#endif
static volatile int g_cp_polling = 0;
static volatile int g_live_disp = 0;      /* CarPlay video on screen */
static volatile int g_live_user = 0;      /* user wants CarPlay on screen */
static volatile int g_focus_left = 0;     /* picture left by a focus loss (MENU, PDC...) */
static long g_live_disp_ms = 0;
static volatile int g_session_shown = 0;  /* a DSP picture was on screen in this session */
static volatile int g_bye = 0;            /* Disconnect pressed since the last Connect */
/* Background audio (MENU keeps the sound). See "background audio" below. */
static int g_cam = 0;                         /* camera guard: a camera / PDC view has the screen, nothing of ours is shown */
static volatile int g_disp_hidden = 0;    /* HMI thread: picture hidden, route, 0x80 and cicaalive kept */
static volatile int g_disp_closed = 0;    /* HMI thread -> poll thread: the player ended (any reason) */
/* The user left CarPlay for another audio source: the stock RADIO key on the CarPlay page, or another source picked
 * while the picture was hidden. For CPL_SRC_AWAY_MS after it, page 410 shown again or a focus gain is HmiMain's own
 * doing, not the user coming back: HmiMain was seen showing page 410 again 0.5 s after the radio took 0x80, and taken
 * as a return that left a black page and started CarPlay again, which took the audio back from the radio. A key on the
 * page, the CarPlay entry or Connect still bring CarPlay back. */
enum { CPL_SRC_AWAY_MS = 8000 };
static volatile long g_src_away_ms = 0;   /* mono_ms() of it, 0 none */
static volatile int g_src_app_pre = -1;   /* HmiMain's active application at the RADIO press, -1 not known */
static volatile int g_src_app = -1;       /* the one RADIO switched to (read after the stock handler), -1 not known */
static volatile int g_src_back_sent = 0;  /* page 410 came back in this window: the application was set again once */
static int src_away() {
    long t = g_src_away_ms;
    return t != 0 && (unsigned long)(mono_ms() - t) < (unsigned long)CPL_SRC_AWAY_MS;
}
static void src_away_mark(const char* why) {
    long now = mono_ms();
    g_src_away_ms = now ? now : 1; g_src_back_sent = 0;
    g_live_user = 0; g_focus_left = 1;
    clog(why);
}
static void src_away_clear() { g_src_away_ms = 0; g_src_app_pre = -1; g_src_app = -1; g_src_back_sent = 0; }
static void src_page_back();   /* page 410 shown again while away: the application RADIO picked set again (HMI job) */


#ifdef CPL_HMI_HOST_TEST
/* app = 0: no status text (auto-open thread before the page was ever shown). */
static int load_lib(void* app) {
    if (g_lib_ready) pthread_mutex_lock(g_lib_mtx);
    int ok = g_cp_start != 0;
    if (!ok) {
        if (!file_exists(CPL_LIB)) { clog("install: " CPL_LIB " missing"); ui(app, MODEL_STATUS, CPL_MSG_LIB_MISSING); }
        else {
            void* h = dlopen(CPL_LIB, 2 /* RTLD_NOW */);
            if (!h) { clog("install: dlopen " CPL_LIB " failed"); ui(app, MODEL_STATUS, CPL_MSG_LIB_LOAD_FAILED); }
            else {
                fn_int start = (fn_int)dlsym(h, "cicplay_start");
                g_cp_busy = (fn_int)dlsym(h, "cicplay_busy");
                g_cp_video = (fn_int)dlsym(h, "cicplay_video_ready");
                g_cp_status = (fn_str)dlsym(h, "cicplay_status");
                g_cp_result = (fn_str)dlsym(h, "cicplay_result");
                g_cp_input = (fn_input)dlsym(h, "cicplay_input");
                g_cp_location = (fn_location)dlsym(h, "cicplay_location");
                g_cp_route = (fn_int1)dlsym(h, "cicplay_video_route");
                g_cp_watch_start = (fn_int)dlsym(h, "cicplay_watch_start");
                g_cp_watch_stop = (fn_void)dlsym(h, "cicplay_watch_stop");
                g_cp_arrivals = (fn_int)dlsym(h, "cicplay_arrivals");
                g_cp_present = (fn_int)dlsym(h, "cicplay_apple_present");
                g_cp_usb_hung = (fn_int)dlsym(h, "cicplay_usb_hung");
                g_cp_wired = (fn_int)dlsym(h, "cicplay_wired_present");
                if (!(g_cp_watch_start && g_cp_watch_stop && g_cp_arrivals && g_cp_present))
                    g_cp_watch_start = 0;
                g_cp_voice_wanted = (fn_int)dlsym(h, "cicplay_voice_wanted");
                g_cp_voice_conn = (fn_void1)dlsym(h, "cicplay_voice_connection");
                if (!(g_cp_voice_wanted && g_cp_voice_conn)) {
                    g_cp_voice_wanted = 0; g_cp_voice_conn = 0;
                    clog("voice: libcicplay has no cicplay_voice_wanted/cicplay_voice_connection -> no 0x31, no voice key");
                } else clog("voice: libcicplay voice exports found");
                g_cp_prompt_wanted = (fn_int)dlsym(h, "cicplay_prompt_wanted");
                g_cp_prompt_conn = (fn_void1)dlsym(h, "cicplay_prompt_connection");
                if (!(g_cp_prompt_wanted && g_cp_prompt_conn)) {
                    g_cp_prompt_wanted = 0; g_cp_prompt_conn = 0;
                    clog("prompts: libcicplay has no cicplay_prompt_wanted/cicplay_prompt_connection -> no 0x58, prompts not heard");
                }
                g_cp_dra_probe = (fn_int)dlsym(h, "cicplay_dra300_probe");
                g_cp_audio_state = (fn_int)dlsym(h, "cicplay_audio_state");
                int dra_ok = g_cp_dra_probe && g_cp_audio_state;
                if (!dra_ok) {
                    g_cp_dra_probe = 0; g_cp_audio_state = 0;
                    clog("[cpl.lib.no_dra300] libcicplay has no cicplay_dra300_probe/audio_state: "
                         "incompatible (CarPlay's sound is the DRA300's only)");
                }
                g_cp_rgb_offered = (fn_int)dlsym(h, "cicplay_rgb_offered");
                g_cp_rgb_start = (fn_int)dlsym(h, "cicplay_rgb_start");
                g_cp_rgb_poll = (fn_int)dlsym(h, "cicplay_rgb_poll");
                g_cp_rgb_stop = (fn_void)dlsym(h, "cicplay_rgb_stop");
                g_cp_l1_state = (fn_int)dlsym(h, "cicplay_l1_state");
                g_cp_l1_take = (fn_int)dlsym(h, "cicplay_l1_take");
                g_cp_l1_release = (fn_vstr)dlsym(h, "cicplay_l1_release");
                g_cp_l1_assert = (fn_vstr)dlsym(h, "cicplay_l1_assert");
                g_cp_l1_hmi_shows = (fn_ulong)dlsym(h, "cicplay_l1_hmi_shows");
                g_cp_l1_arm = (fn_arm)dlsym(h, "cicplay_l1_arm");
                g_cp_l1_auto_end = (fn_int)dlsym(h, "cicplay_l1_auto_end");
                if (!(g_cp_l1_arm && g_cp_l1_auto_end)) { g_cp_l1_arm = 0; g_cp_l1_auto_end = 0; }
                g_cp_take_request_ui = (fn_int)dlsym(h, "cicplay_take_request_ui");
                g_cp_call_state = (fn_int)dlsym(h, "cicplay_call_state");
                if (!g_cp_call_state)
                    clog("[cpl.lib.no_call_state] libcicplay has no cicplay_call_state -> steering-wheel tel opens Phone only");
                clog_val("L1: menu hold only after HmiMain's lists (cicplay_l1_hmi_shows; 0: every 500 ms)",
                         g_cp_l1_hmi_shows != 0);
                if (!(g_cp_rgb_offered && g_cp_rgb_start && g_cp_rgb_poll && g_cp_rgb_stop && g_cp_l1_state && g_cp_l1_take &&
                      g_cp_l1_release && g_cp_l1_assert)) {
                    g_cp_rgb_offered = 0; g_cp_rgb_start = 0; g_cp_rgb_poll = 0; g_cp_rgb_stop = 0;
                    g_cp_l1_state = 0; g_cp_l1_take = 0; g_cp_l1_release = 0; g_cp_l1_assert = 0;
                    clog("L1: libcicplay has no cicplay_rgb_* / cicplay_l1_* exports -> no picture");
                } else clog("L1: libcicplay native route exports found");
                if (start && g_cp_busy && g_cp_video && g_cp_status && g_cp_result && g_cp_input && g_cp_route && dra_ok) {
                    g_cp_start = start; ok = 1;
                } else { clog("install: libcicplay lacks an export this plugin needs (other version)"); ui(app, MODEL_STATUS, CPL_MSG_LIB_INCOMPATIBLE); }
            }
        }
    }
    if (g_lib_ready) pthread_mutex_unlock(g_lib_mtx);
    return ok;
}

#else
static void hmi_bind_cicplay() {
    g_cp_start = &cicplay_start;
    g_cp_busy = &cicplay_busy;
    g_cp_video = &cicplay_video_ready;
    g_cp_status = &cicplay_status;
    g_cp_result = &cicplay_result;
    g_cp_input = &cicplay_input;
    g_cp_location = &cicplay_location;
    g_cp_route = &cicplay_video_route;
    g_cp_watch_start = &cicplay_watch_start;
    g_cp_watch_stop = &cicplay_watch_stop;
    g_cp_arrivals = &cicplay_arrivals;
    g_cp_present = &cicplay_apple_present;
    g_cp_usb_hung = &cicplay_usb_hung;
    g_cp_wired = &cicplay_wired_present;
    g_cp_voice_wanted = &cicplay_voice_wanted;
    g_cp_voice_conn = &cicplay_voice_connection;
    g_cp_prompt_wanted = &cicplay_prompt_wanted;
    g_cp_prompt_conn = &cicplay_prompt_connection;
    g_cp_dra_probe = &cicplay_dra300_probe;
    g_cp_audio_state = &cicplay_audio_state;
    g_cp_rgb_offered = &cicplay_rgb_offered;
    g_cp_rgb_start = &cicplay_rgb_start;
    g_cp_rgb_poll = &cicplay_rgb_poll;
    g_cp_rgb_stop = &cicplay_rgb_stop;
    g_cp_l1_state = &cicplay_l1_state;
    g_cp_l1_take = &cicplay_l1_take;
    g_cp_l1_release = &cicplay_l1_release;
    g_cp_l1_assert = &cicplay_l1_assert;
    g_cp_l1_hmi_shows = &cicplay_l1_hmi_shows;
    g_cp_l1_arm = &cicplay_l1_arm;
    g_cp_l1_auto_end = &cicplay_l1_auto_end;
    g_cp_take_request_ui = &cicplay_take_request_ui;
    g_cp_call_state = &cicplay_call_state;
    clog("voice: libcicplay voice exports found");
    clog_val("L1: menu hold only after HmiMain's lists (cicplay_l1_hmi_shows; 0: every 500 ms)", 1);
    clog("L1: libcicplay native route exports found");
}
static int load_lib(void*) { return g_cp_start != 0; }
#endif
/* ---------------- iDrive -> CarPlay knob ---------------- */
/* The direction key (9..12) whose tilt the phone was told to hold, 0 = none. The phone holds it until the release,
 * so whatever can swallow the key-up releases it: tilt_release(). Nothing limits how long it is held. HMI thread. */
static int g_tilt_key = 0;
static void tilt_release(const char* why) {
    if (!g_tilt_key) return;
    g_tilt_key = 0;
    int rc = g_cp_input ? g_cp_input(CICPLAY_IN_TILT, 0, 0) : -1;
    if (!g_logs) return;
    char b[80]; unsigned n = put_str(b, 0, "tilt released ("); n = put_str(b, n, why); n = put_str(b, n, "), rc"); b[n] = 0; clog_val(b, rc);
}
static void tui_keys_release(const char* why);
/* Down tilts (another direction replaces the held one), repeats of the held key send nothing, its up releases. */
static void tilt_key(int key, int down) {
    static const int tx[4] = {0, 0, -1, 1}, ty[4] = {-1, 1, 0, 0};
    if (!down) { if (key == g_tilt_key) tilt_release("key up"); return; }
    if (key == g_tilt_key) return;
    int rc = g_cp_input(CICPLAY_IN_TILT, tx[key - 9], ty[key - 9]);
    if (rc == 0) g_tilt_key = key;
    else clog_val("tilt not taken, rc", rc);
}
/* TerminalUI (car-verified in AAPlugin): field11 low16 = key, high16 = detents;
 * field12 != 0 = down. CIC keys: 8 push, 9 north, 10 south, 11 west, 12 east,
 * 13/14 rotary, 2 back. CarPlay takes them as its knob device. A direction is a held tilt (full
 * deflection from its down to its up); without field 12 it is not a down. buttons.txt can give each another action. */
static int page_key(unsigned key, int steps, int down);      /* buttons.txt, beside the steering-wheel buttons */
static void cp_forward_key(const unsigned* v, unsigned valid) {
    unsigned key = (valid & (1u << 11)) ? v[11] & 0xffff : 0;
    int dir = key >= 9 && key <= 12;
    if (g_cam) { tilt_release("camera view"); tui_keys_release("camera view"); return; }   /* nothing of ours is on screen */
    if (!g_live_disp || !g_cp_input || !(valid & (1u << 11))) {
        if (dir) clog_val("KEY not sent, display off", (int)key);
        const char* why = (valid & (1u << 11)) ? "display off" : "key not decoded";
        tilt_release(why);
        tui_keys_release(why);
        return;
    }
    unsigned steps = v[11] >> 16; if (!steps) steps = 1;
    unsigned f12 = (valid & (1u << 12)) ? v[12] : !dir;
    int down = f12 != 0;
    if (g_logs) {
        char b[80]; unsigned n = put_str(b, 0, "KEY "); n = put_int(b, n, (int)key);
        n = put_str(b, n, " steps="); n = put_int(b, n, (int)steps); n = put_str(b, n, " down="); n = put_int(b, n, down); b[n] = 0; clog(b);
    }
    if (page_key(key, (int)steps, down)) return;
    if (key == 13) g_cp_input(CICPLAY_IN_KNOB, (int)steps, 0);
    else if (key == 14) g_cp_input(CICPLAY_IN_KNOB, -(int)steps, 0);
    else if (key == 8) g_cp_input(CICPLAY_IN_BUTTON, AP_BUTTON_SELECT, down);
    else if (key == 2) g_cp_input(CICPLAY_IN_BUTTON, AP_BUTTON_BACK, down);
    else if (dir) tilt_key((int)key, down);
}

static int cam_page_event(int shown, int is_vis);
static void focus_event(int gained, int has_val) {
    if (g_logs && has_val) clog_val("focus event, gained", gained);
    if (cam_page_event(gained, 0)) return;
    tilt_release("focus event");   /* the key-up may go to another page */
    tui_keys_release("focus event");
    /* Parameter 4 (bool): 1 gained, 0 lost. Only the Map path uses it outside a view (not B1009). B1107's HmiMain
       withholds focus events around camera views and repeats "gained" afterwards: gained while shown is not a loss,
       lost while hidden is not a return. Without it: any event while shown is a loss. */
    if (has_val && (g_live_disp ? gained != 0 : gained == 0)) return;
    /* MENU / leaving our page while CarPlay is shown -> back to the car UI (session keeps running). */
    if (g_live_disp) {
        if ((unsigned long)(mono_ms() - g_live_disp_ms) > 2000UL) { g_live_user = 0; g_focus_left = 1; clog("focus lost -> leave CarPlay display"); }
        return;
    }
    /* Focus came back to the CarPlay page (end of PDC, BACK from the menu...): resume. */
    if (g_focus_left && g_cp_polling) {
        if (src_away()) { clog("focus back right after another audio source took over -> not a return, CarPlay stays off"); src_page_back(); return; }
        g_focus_left = 0; g_live_user = 1; clog("focus back -> resume CarPlay display");
    }
}
static void key_event(int focus, const unsigned* values, unsigned valid) {
    if (!focus) {
        /* First key on the (empty) CarPlay page after a focus loss: bring the picture
           back instead of sending the key to the phone (as AAPlugin). */
        if (g_focus_left && !g_live_user && g_cp_polling) {
            tilt_release("key resumes the display");
            tui_keys_release("key resumes the display");
            src_away_clear();
            g_live_user = 1; g_focus_left = 0; clog("key -> resume CarPlay display"); return;
        }
        cp_forward_key(values, valid);
        return;
    }
    int has_val = (valid & (1u << 4)) != 0;
    focus_event(has_val ? (values[4] != 0) : -1, has_val);
}
/* Visibility of page 410 (component 410, event 11, parameter 23 = bool visible).
 * Emitted by CAbstractContainer::onContainerVisible on both B1009 (1-byte Parcel) and B1107 (Map Variant 19),
 * and NOT withheld on B1107 while videoBuildUp is blocked (unlike event 1 focus). */
static void visible_event(int vis) {
    if (g_logs) clog_val("page 410 visible (-1 not known)", vis);
    if (vis < 0) return;
    if (!vis) { tilt_release("page hidden"); tui_keys_release("page hidden"); }
    if (cam_page_event(vis, 1)) return;
    if (g_live_disp) {
        if (!vis && (unsigned long)(mono_ms() - g_live_disp_ms) > 2000UL) { g_live_user = 0; g_focus_left = 1; clog("page 410 hidden -> leave CarPlay display"); }
        return;
    }
    if (vis && g_focus_left && g_cp_polling) {
        if (src_away()) { clog("page 410 visible right after another audio source took over -> not a return, CarPlay stays off"); src_page_back(); return; }
        g_focus_left = 0; g_live_user = 1; clog("page 410 visible -> resume CarPlay display");
    }
}
/* ======================= native HMI services ======================= */
/* AAPlugin's, with its checks, without its video route: CarPlay's differences are the
 * busy check against a cicaalive that is not ours (foreign_live()) and telling libcicplay when the
 * display is ours (route_set()). */
#include "cpl_state.h"
#include "iba_firmware.h"
#include "iba_marshal.h"
#include "iba_profiles.h"
#include "ptt_scan.h"
#include "ptt_stock.h"
#include "mfl_roller.h"
#include "tui_key_scan.h"
#include "cpl_buttons.h"
#include "hsct_resolve.h"
/* HmiMain build profile (iba_profiles.h). 0 until iba_profile_select() found one;
 * until then iba_a() returns the E9x address unchanged. */
static const IbaProfile* g_iba_profile = 0;
static int g_iba_profile_done = 0;
static unsigned long iba_xlat(const IbaProfile* p, unsigned long a) {
    for (unsigned i = 0; p && i < p->nxlat; ++i) if (p->xlat[i].from == a) return p->xlat[i].to;
    return a;
}
static unsigned long iba_a(unsigned long a) { return iba_xlat(g_iba_profile, a); }
static int iba_sig_ok(const IbaProfile* p, unsigned long a, const unsigned char* bytes) {
    for (unsigned i = 0; i < p->nfix; ++i) if (p->fix[i].from == a) { bytes = p->fix[i].bytes; break; }
    const unsigned char* code = (const unsigned char*)iba_xlat(p, a);
    for (unsigned j = 0; j < 32; ++j) if (code[j] != bytes[j]) return 0;
    return 1;
}
/* First profile whose anchors and marshal fingerprints all match the running HmiMain. */
static const IbaProfile* iba_profile_select() {
    if (g_iba_profile_done) return g_iba_profile;
    g_iba_profile_done = 1;
    for (unsigned p = 0; p < IBA_N(kIbaProfiles); ++p) {
        const IbaProfile* pr = &kIbaProfiles[p];
        int bad = 0;
        for (unsigned i = 0; !bad && i < IBA_N(kIbaAnchors); ++i) bad = !iba_sig_ok(pr, kIbaAnchors[i].address, kIbaAnchors[i].bytes);
        for (unsigned i = 0; !bad && i < IBA_N(kIbaMarshalSigs); ++i) bad = !iba_sig_ok(pr, kIbaMarshalSigs[i].address, kIbaMarshalSigs[i].bytes);
        if (!bad) { g_iba_profile = pr; return pr; }
    }
    return 0;
}
static int auto_busy_control();
static void auto_tick(void*);
static int auto_is_shutdown();
static void auto_fail_control(const char*);
static const char* volatile g_iba_msg = "";
static void iba_ui(void*, const char* s) { g_iba_msg = s; clog(s); }
static CplState g_iba;
static unsigned long g_iba_target[5];   /* CDelegateTarget: vptr + 16-byte list */
static int g_iba_target_live = 0, g_iba_checked = 0;
static int g_iba_tid = -1;
static int g_iba_sig_bad = 0;
static void *g_iba_cm = 0;
static void* g_iba_mgr = 0;
static unsigned g_iba_sequence = 0;
static int g_iba_layer = 0;               /* display up: show step done, hide step not yet */
static int g_iba_suspended = 0;
static const char* const kIbaNames[] = {"check", "request audio 0x80", "show picture", "hide picture",
 "release audio", "waiting for ACK", "display running", "finished", "failed"};
static void* iba_off(void* p, unsigned n) { return (char*)p + n; }
/* The connection master's members (and its listener properties) sit pxy_delta bytes off the offsets written here, and
 * COSQNXGFLayerMgr's SetAlpha / GetAlpha / commit lm_slot_delta slots off 14 / 15 / 18: both 0 but for
 * B1003-500-0947B (-8 and -1, iba_profiles.h). */
static void* iba_cm(unsigned n) { return iba_off(g_iba_cm, n + (g_iba_profile ? g_iba_profile->pxy_delta : 0)); }
static unsigned lm_slot(unsigned s) { return s + (g_iba_profile ? g_iba_profile->lm_slot_delta : 0); }
static int iba_before(const char* tag) {
    if (g_logs) { char b[112]; unsigned n = put_str(b, 0, "BEFORE "); n = put_str(b, n, tag); b[n] = 0; clog(b); }
    if (pthread_self() != g_iba_tid) { g_iba.failed = 1; return 0; }
    return 1;
}
static int iba_event(CplOp op, unsigned h, int ok) {
    if (pthread_self() != g_iba_tid) { g_iba_suspended = 1; return 0; }
    int accepted = g_iba.ack(op, h, ok);
    if (accepted) { clog_val(kIbaNames[op], ok); }
    return accepted;
}
/* The audio connection listeners (cm+0x754/0x6f4 request, cm+0x7ec/0x78c release)
 * report every request made through this proxy, by handle: the voice code's own
 * requests (0x31, and 0x80 again after voice) and the prompts' (0x58) are taken by voice_result() and
 * prompt_result() first. */
static int voice_result(int release, unsigned h, int ok);
static int prompt_result(int release, unsigned h, int ok);
static void voice_media_released();
static int voice_media_displaced();
static void clog_media(const char*, int);
static void iba_audio_ack(void*, unsigned short h) {
    if (!voice_result(0, h, 1) && !prompt_result(0, h, 1) && iba_event(CPL_OP_AUDIO, h, 1)) clog_media("answer, granted", 1);
}
static void iba_audio_err(void*, unsigned short h, unsigned char) {
    if (voice_result(0, h, 0) || prompt_result(0, h, 0)) return;
    if (!iba_event(CPL_OP_AUDIO, h, 0)) return;
    clog_media("answer, granted", 0);
    g_iba_msg = CPL_MSG_SOURCE_REFUSED;
}
static int ent_taken();   /* 0x80 is our source and another one has taken its place */
static void iba_release_ack(void*, unsigned short h) {
    if (voice_result(1, h, 1) || prompt_result(1, h, 1)) return;
    if (iba_event(CPL_OP_RELEASE, h, 1)) { clog_media("release answer, ok", 1); voice_media_released(); }
}
/* Releasing 0x80 while 0x31 or another source displaced it (or after the request that should have brought it back
 * was refused) may be refused: 0x80 is not ours then, so that is taken as released rather than leaving the player
 * blocked with "resources held". */
static void iba_release_err(void*, unsigned short h, unsigned char) {
    if (voice_result(1, h, 0) || prompt_result(1, h, 0)) return;
    if ((voice_media_displaced() || ent_taken()) && pthread_self() == g_iba_tid) {
        if (iba_event(CPL_OP_RELEASE, h, 1)) { clog("release of the media audio refused while displaced: taken as released"); voice_media_released(); }
        return;
    }
    if (iba_event(CPL_OP_RELEASE, h, 0)) clog_media("release answer, ok", 0);   /* sent again by media_unanswered */
}
static int iba_signatures() {
    const IbaProfile* pr = iba_profile_select();
    if (!pr) {   /* report the first anchor that differs from the E9x build */
        for (unsigned i = 0; i < IBA_N(kIbaAnchors); ++i)
            if (!iba_sig_ok(&kIbaProfiles[0], kIbaAnchors[i].address, kIbaAnchors[i].bytes)) {
                g_iba_sig_bad = (int)kIbaAnchors[i].address; clog_val("SIGNATURE_MISMATCH", g_iba_sig_bad); break;
            }
        return 0;
    }
    if (g_logs) { char b[112]; unsigned n = put_str(b, 0, "HmiMain profile "); n = put_str(b, n, pr->name); b[n] = 0; clog(b); }
    return 1;
}
static int iba_list(void* proxy, unsigned offset, void* cb, int property = 0) {
    typedef int (*AddListener)(void*, void*, void*, unsigned);
    if (!iba_before("register listener")) return 0;
    return ((AddListener)(property ? iba_a(0x082c2268UL) : iba_a(0x082c2148UL)))(iba_off(proxy, offset + (g_iba_profile ? g_iba_profile->pxy_delta : 0)), g_iba_target, cb, 0);
}
/* The connection master's HighSyncConnectionTableExt (cm+0x890): every audio connection
 * that is built, as 8-byte entries {u16 connection id, u16 pad, u32 state}; the entry
 * count is the byte at +116, the array pointer the word at +132. Resolved at run time via
 * dlsym (_ZTVN20CPxyConnectionMaster27CHighSyncConnectionTableExtE + 8) rather than per-build
 * address tables, and verified against the object at cm+0x890 before use. */
static unsigned long hsct_vptr_want(void* self = 0) {
    if (!g_iba_profile) return 0;
    if (!self) self = dlopen(0, 2);
    return self ? hsct_vptr_from_vtable(dlsym(self, HSCT_VTABLE_SYM)) : 0;
}
static int g_hsct_on = 0;
static char g_hsct_last[200];
static void hsct_log(const char* why) {
    if (!g_logs || !g_hsct_on || !g_iba_cm) return;
    void* prop = iba_cm(0x890);
    typedef int (*Valid)(void*);
    char b[200]; unsigned n = put_str(b, 0, "HSCT ");
    if (!((Valid)iba_a(0x08d1ae64UL))(prop)) n = put_str(b, n, "(not valid)");
    else {
        unsigned count = *((unsigned char*)prop + 116);
        const unsigned char* arr = *(const unsigned char* const*)((char*)prop + 132);
        n = put_str(b, n, "n="); n = put_int(b, n, (int)count);
        for (unsigned i = 0; arr && i < count && i < 16 && n < 170; ++i) {
            unsigned id = *(const unsigned short*)(arr + 8 * i);
            unsigned st = *(const unsigned*)(arr + 8 * i + 4);
            n = put_str(b, n, " 0x");
            static const char hx[] = "0123456789abcdef";
            for (int s = 8; s >= 0; s -= 4) b[n++] = hx[(id >> s) & 15];
            n = put_str(b, n, "/"); n = put_int(b, n, (int)st);
        }
    }
    b[n] = 0;
    if (str_eq(b, g_hsct_last)) return;
    copy_str(g_hsct_last, b, sizeof g_hsct_last);
    n = put_str(b, n, " ("); n = put_str(b, n, why); n = put_str(b, n, ")"); b[n] = 0;
    clog(b);
}
static void ent_renew_seen();
static void hsct_changed(void*, void*) { hsct_log("changed"); ent_renew_seen(); }
/* ---- CarPlay's sound: entertainment source 0x80 on the DRA300's decoder 3 ----
 * Connection 0x80: AUX IN of the head unit (FBlock 24.01, HmiMain source 17, entertainment). Its default input is the
 * analog AUX1; the helper auxsrc changes Second's name for it to DEC2, the DRA300's decoder 3, which libcicplay feeds
 * (aux_ensure, poll thread). Without that nothing is requested. cicaalive sends the DM642 video only. Only enabled
 * where the connection table and entData/irtData resolve at run time, because they report when another source is
 * picked. When decoder 3 fails the page says so and the picture goes on without sound. */
enum { CONN_ENT = 0x80 };
static int g_ent_seen = 0;                       /* 0x80 was listed in this display */
static int g_ent_stray = 0;                      /* a request was given up: 0x80 may still get connected */
static long g_ent_gone_ms = 0; static int g_ent_other = 0;
static volatile int g_aux = 0;                   /* AuxIn's input: 0 not set yet, 2 DEC2, -1 auxsrc failed (this session) */
/* Decoder 3 (poll thread): the probe at the session start, then cicplay_audio_state each second. Not working -> a note on
 * the status line and one log line with a stable code (aux_ensure); working again -> the note goes. */
static volatile int g_dra_fail = 0;              /* 0 works or not known yet, 1 the probe failed, 2 failed in a display */
static const char* volatile g_dra_note = "";     /* status line */
static const char* media_name() { return "0x80"; }
static void clog_media(const char* what, int v) {
    char b[112]; unsigned n = put_str(b, 0, "media audio "); n = put_str(b, n, media_name()); n = put_str(b, n, ": ");
    n = put_str(b, n, what); b[n] = 0; clog_val(b, v);
}
static unsigned long g_hsct_vptr = 0;            /* 0: table/vptr not resolved or not verified */
/* Entertainment connections on the speakers: resolved at run time from HmiMain's exported
 * CAudioSourceSinkData::entData minus irtData (with 0x12 mute excluded), bounded by each
 * symbol's ELF dynsym st_size via _r_debug (hsct_resolve.h). */
static unsigned short g_ent_conns[HSCT_MAX_ENT_CONNS];
static unsigned g_ent_conns_n = 0;
static int g_hsct_err = 0;                       /* last logged resolution failure, avoids repeat spam */
/* Discs: their player holds the DSP (writer_dm642) as long as its graph lives. */
static const unsigned short kDiscConns[] = {0x24, 0x27, 0x28, 0x86, 0xb4, 0xb7};
static int ent_conns_load(void* self) {
    if (g_ent_conns_n > 0) return HSCT_OK;
    if (!self) return HSCT_ERR_ARG;
    const char* ent_sym = HSCT_ENT_DATA_SYM;
    const unsigned char* ent = (const unsigned char*)dlsym(self, HSCT_ENT_DATA_SYM);
    const unsigned char* irt = (const unsigned char*)dlsym(self, HSCT_IRT_DATA_SYM);
    const struct HsctRDebug* rdbg = (const struct HsctRDebug*)dlsym(self, "_r_debug");
    int no_irt = 0;   /* B1003-500-0947B: neither table, one CAudioSourceSinkData::data with entData's rows, no IRT rows */
    if (!ent && !irt) { ent = (const unsigned char*)dlsym(self, HSCT_DATA_SYM); no_irt = ent != 0; if (no_irt) ent_sym = HSCT_DATA_SYM; }
    if (!ent || (!irt && !no_irt) || !rdbg) {
        if (g_hsct_err != 101) {
            g_hsct_err = 101;
            char b[160]; unsigned n = put_str(b, 0, "[cpl.hsct.no_ent_syms] missing entData=");
            n = put_hex(b, n, (unsigned long)ent); n = put_str(b, n, " irtData=");
            n = put_hex(b, n, (unsigned long)irt); n = put_str(b, n, " _r_debug=");
            n = put_hex(b, n, (unsigned long)rdbg); b[n] = 0; clog(b);
        }
        return HSCT_ERR_NO_SYM;
    }
    unsigned long ent_sz = 0, irt_sz = 0;
    int rc_e = hsct_elf_sym_size(rdbg, ent_sym, (unsigned long)ent, &ent_sz);
    int rc_i = rc_e == HSCT_OK && !no_irt ? hsct_elf_sym_size(rdbg, HSCT_IRT_DATA_SYM, (unsigned long)irt, &irt_sz) : HSCT_OK;
    int rc = rc_e != HSCT_OK ? rc_e : rc_i != HSCT_OK ? rc_i :
             hsct_parse_ent_conns(ent, ent_sz, irt, irt_sz, g_ent_conns, HSCT_MAX_ENT_CONNS, &g_ent_conns_n);
    if (rc != HSCT_OK) {
        g_ent_conns_n = 0;
        if (g_hsct_err != 200 + rc) {
            g_hsct_err = 200 + rc;
            char b[180]; unsigned n = put_str(b, 0, "[cpl.hsct.bad_ent_table] parse failed err=");
            n = put_int(b, n, rc); n = put_str(b, n, " ent_sz=0x"); n = put_hex(b, n, ent_sz);
            n = put_str(b, n, " irt_sz=0x"); n = put_hex(b, n, irt_sz); b[n] = 0; clog(b);
        }
        return rc;
    }
    if (g_logs) {
        char b[160]; unsigned n = put_str(b, 0, "HSCT: entConns=");
        n = put_int(b, n, (int)g_ent_conns_n); n = put_str(b, n, " (ent=");
        n = put_int(b, n, (int)(ent_sz >> 4)); n = put_str(b, n, " irt=");
        n = put_int(b, n, (int)(irt_sz >> 4)); n = put_str(b, n, ")"); b[n] = 0; clog(b);
    }
    return HSCT_OK;
}
/* Is one of the ids (but not skip) in the connection table: 1, 0, or -1 if the table cannot be read. */
static int hsct_has(const unsigned short* ids, unsigned cnt, unsigned skip, unsigned* state = 0) {
    typedef int (*Valid)(void*);
    if (!g_iba_cm || !g_hsct_vptr) return -1;
    void* prop = iba_cm(0x890);
    if (*(unsigned long*)prop != g_hsct_vptr || !((Valid)iba_a(0x08d1ae64UL))(prop)) return -1;
    unsigned count = *((unsigned char*)prop + 116);
    const unsigned char* arr = *(const unsigned char* const*)((char*)prop + 132);
    if (!arr) return count ? -1 : 0;
    for (unsigned i = 0; i < count; ++i) {
        unsigned id = *(const unsigned short*)(arr + 8 * i);
        for (unsigned k = 0; id != skip && k < cnt; ++k) if (ids[k] == id) { if (state) *state = *(const unsigned*)(arr + 8 * i + 4); return 1; }
    }
    return 0;
}
static int ent_listed() { static const unsigned short kMine[] = {CONN_ENT}; return hsct_has(kMine, 1, 0); }
static int ent_other_listed() {
    if (!g_ent_conns_n) return -1;
    return hsct_has(g_ent_conns, g_ent_conns_n, CONN_ENT);
}
static int ent_taken() { return g_ent_seen && ent_listed() == 0; }
static void hsct_subscribe(int need) {
    if ((g_hsct_on && g_hsct_vptr && g_ent_conns_n) || !g_iba_cm) return;
    if (!need && !g_logs) return;
    void* self = dlopen(0, 2);
    unsigned long want = hsct_vptr_want(self);
    if (!want) {
        if (g_hsct_err != 100) {
            g_hsct_err = 100;
            clog("[cpl.hsct.no_vtable] HSCT vtable symbol not found");
        }
        return;
    }
    unsigned long got = *(unsigned long*)iba_cm(0x890);
    if (got != want) {
        if (g_hsct_err != 102) {
            g_hsct_err = 102;
            char b[160]; unsigned n = put_str(b, 0, "[cpl.hsct.bad_vptr] HSCT: unexpected object at cm+0x890 got=");
            n = put_hex(b, n, got); n = put_str(b, n, " want="); n = put_hex(b, n, want); b[n] = 0; clog(b);
        }
        return;
    }
    if (ent_conns_load(self) != HSCT_OK) return;
    g_hsct_err = 0;
    g_hsct_vptr = want;
    if (!g_hsct_on) {
        g_hsct_on = iba_list(g_iba_cm, 0x890, (void*)&hsct_changed, 1);
        if (g_logs) {
            char b[112]; unsigned n = put_str(b, 0, "HSCT: watching the connection table vptr=0x");
            n = put_hex(b, n, want); n = put_str(b, n, " ok="); n = put_int(b, n, g_hsct_on); b[n] = 0; clog(b);
        }
        hsct_log("start");
    }
}
static int iba_check(void* app) {
    if (g_iba_checked) return g_iba.ready;
    if (g_iba_tid == -1) g_iba_tid = pthread_self();
    g_iba_checked = 1;
    if (!iba_before("firmware check")) { iba_ui(app, CPL_MSG_WRONG_HMI_THREAD); return 0; }
    if (!iba_signatures()) { iba_ui(app, CPL_MSG_HMIMAIN_DIFFERENT); return 0; }
    typedef void* (*Factory)(unsigned);
    typedef void (*Ctor)(void*);
    ((Ctor)iba_a(0x08201c58UL))(g_iba_target); g_iba_target_live = 1;
    g_iba_cm = ((Factory)iba_a(0x08b9d1b0UL))(0);
    if (!g_iba_cm) { iba_ui(app, CPL_MSG_AUDIO_SERVICE_MISSING); return 0; }
    if (*(unsigned long*)iba_cm(0x6c8) != iba_a(0x0920cbbcUL)) { iba_ui(app, CPL_MSG_SERVICE_LAYOUT); return 0; }
#define IBA_LIST(p, o, f) if (!iba_list(p, o, (void*)&f)) { iba_ui(app, CPL_MSG_LISTENER_FAILED); return 0; }
    IBA_LIST(g_iba_cm, 0x754, iba_audio_ack)
    IBA_LIST(g_iba_cm, 0x6f4, iba_audio_err)
    IBA_LIST(g_iba_cm, 0x7ec, iba_release_ack)
    IBA_LIST(g_iba_cm, 0x78c, iba_release_err)
#undef IBA_LIST
    hsct_subscribe(1);   /* 0x80's display reads the table, logs or not */
    g_iba.checked(); clog("CHECK_OK"); return 1;
}
static unsigned iba_handle() {
    typedef unsigned short (*Role)();
    unsigned h = ((((Role)iba_a(0x08d6ebbcUL))() & 0xffffU) << 4) | 0xf000U;
    return (h + (g_iba_sequence++ & 15U)) & 0xffffU;
}
static int g_dsp_pid = 0;
static int g_dsp_attempted = 0;
/* Another cicaalive attached to a video ring: CarPlay's own ring (an earlier HmiMain's cicaalive) or Android Auto's
 * (/cicaa_live, only looked at: opened read-only, never created): its pid, else 0. The ring header (aa_ring.h): magic,
 * size, wpos, rpos, reader_pid (set by cicaalive while attached, 0 when it leaves). A pid left behind by a killed
 * cicaalive is not alive any more (kill(pid, 0) -> ESRCH). */
static int ring_reader(const char* name) {
    int fd = shm_open(name, 0 /* O_RDONLY */, 0);
    if (fd < 0) return 0;
    void* m = mmap(0, 4096, 0x100 /* QNX PROT_READ */, 1 /* MAP_SHARED */, fd, 0);
    close(fd);
    if (m == (void*)-1) return 0;
    const volatile unsigned* h = (const volatile unsigned*)m;
    int pid = h[0] == CPL_LIVE_MAGIC ? (int)h[4] : 0;
    munmap(m, 4096);
    if (pid <= 0 || pid == g_dsp_pid) return 0;
    if (kill(pid, 0) == 0 || errno != ESRCH) return pid;
    return 0;
}
static int foreign_live() {
    int pid = ring_reader(CPL_LIVE_RING);
    return pid ? pid : ring_reader(CPL_AA_LIVE_RING);
}
/* cicaalive feeds the DM642 from its own process (never decoded in HmiMain). */
static int live_spawn() {
    int other = foreign_live();
    if (other) { clog_val("cicaalive already running (not ours), pid", other); return 0; }
    unlink(CPL_LIVE_STOP);
    if (!iba_before("spawn cicaalive")) return 0;
    /* Display lead: a picture is due CPL_VLEAD_MS after its ring arrival (cpl_paths.h). */
    int lead = CPL_VLEAD_MS;
    char vlead[20]; { unsigned n = put_str(vlead, 0, "vlead="); n = put_int(vlead, n, lead); vlead[n] = 0; }
    /* DSP debug level CPL_DBGLVL (10): the clock comes from the mailbox page's clock block, and cicaalive raises the
     * level to >= 80 if the block drops out. With logs enabled, level 10 stays the baseline with 2 s bursts at level
     * 80 every 60 s (dbgburst=60/2) to sample VBUF, ref lines, and DSP CPU without flooding cicaalive.log. */
    int dbg = CPL_DBGLVL;
    char dbg_arg[20]; { unsigned n = put_str(dbg_arg, 0, "dbglvl="); n = put_int(dbg_arg, n, dbg); dbg_arg[n] = 0; }
    const char* burst_arg = g_logs ? "dbgburst=60/2" : "dbgburst=0";
    /* DSP video flow control (cpl_paths.h): a picture counts as done once the DSP decoded it (the RGB block's decoded
     * count) or once shown, whichever comes first. At most CPL_VFLOW_KB KB and CPL_VPICS pictures are with the DSP and
     * not yet done; cicaalive's main loop and libdspipc's threads run at priority CPL_RTPRIO. */
    int vflow = CPL_VFLOW_KB;
    int vpics = CPL_VPICS;
    int rtprio = CPL_RTPRIO;
    char vflow_arg[20]; { unsigned n = put_str(vflow_arg, 0, "vflow="); n = put_int(vflow_arg, n, vflow); vflow_arg[n] = 0; }
    char vpics_arg[20]; { unsigned n = put_str(vpics_arg, 0, "vpics="); n = put_int(vpics_arg, n, vpics); vpics_arg[n] = 0; }
    char rtprio_arg[20]; { unsigned n = put_str(rtprio_arg, 0, "rtprio="); n = put_int(rtprio_arg, n, rtprio); rtprio_arg[n] = 0; }
    clog_val("cicaalive vflow KB (video sent to the DSP, not yet decoded, 0 off)", vflow);
    clog_val("cicaalive vpics (pictures sent to the DSP, not yet decoded, 0 off)", vpics);
    clog_val("cicaalive rtprio (main loop and libdspipc threads, 0 off)", rtprio);
    clog_val("cicaalive video lead ms", lead);
    /* cicaalive is video-only (audio goes through the DRA300): it holds DSP debug level 100 until the clock start is
     * known, reads the clock from the DSP clock block while libcicplay offers it, and never performs a fresh start or
     * backlog resync (which can stall the DM642).
     * dbglvl=N sets the level after the clock phase (CPL_DBGLVL); kept while the clock block drives, else at
     * least 80 (avSync's "Vid Early"/"Vid Late" lines carry ref=). */
    clog_val("cicaalive dbglvl (DSP level after the clock phase)", dbg);
    clog_val("cicaalive level-80 bursts, 2 s in every 60 s (logs on)", g_logs);
    /* Do not pass vlate: stamping pictures late causes avSync to answer "Vid Late" with "Skip N frames" and freeze
     * display output after the initial PTS-0 pictures. */
    g_dsp_pid = spawnl(P_NOWAIT, CPL_LIVE, CPL_LIVE, "live", g_logs ? CPL_LOGDIR "/cicaalive.log" : "", vlead,
                       dbg_arg, vflow_arg, vpics_arg, rtprio_arg, burst_arg, (char*)0);
    clog_val("cicaalive pid", g_dsp_pid);
    if (g_dsp_pid <= 0) { g_dsp_pid = 0; return 0; }
    return 1;
}
/* Show step: cicaalive spawned, and the show step goes on in the same tick (1) while it runs. Under the CIC's start-up
 * load one executor job can wait seconds, so the spawn does not cost a job of its own; cicaalive attaches to the ring
 * and asks for its key frame by itself, whether L1 is configured before or after that. */
static int live_prepare(void* app) {
    if (!g_dsp_attempted) {
        g_dsp_attempted = 1;
        if (!live_spawn()) { g_iba.failed = 1; iba_ui(app, CPL_MSG_LIVE_START_FAILED); return 0; }
    }
    if (!g_dsp_pid) return 0;
    int status = 0; int r = waitpid(g_dsp_pid, &status, WNOHANG);
    int error = r < 0 ? errno : 0;
    if (r == 0) return 1;
    if (r < 0 && error != ECHILD) { if (error != EINTR) g_iba.failed = 1; return 0; }
    g_dsp_pid = 0; g_iba.failed = 1; iba_ui(app, CPL_MSG_LIVE_ENDED); return 0;
}
static int live_reap() {
    if (!g_dsp_pid) return 1;
    touch(CPL_LIVE_STOP, 0);
    int st = 0; int r = waitpid(g_dsp_pid, &st, WNOHANG);
    int error = r < 0 ? errno : 0;
    if (r < 0 && error != ECHILD) return 0;
    if (r == g_dsp_pid || r < 0) { g_dsp_pid = 0; clog_val("cicaalive exit status", st); return 1; }
    return 0;
}
/* While CarPlay is shown the layermanager's list is {CPL_L1_CID_NONE} (nothing of the HMI on display 0; our
 * picture is on L1 below) and the logical layer of the HMI menu (cid 256) has alpha 0. */
typedef int (*LmgrShow)(int*, int, int);
static LmgrShow g_lmgr_show = 0;
static int g_menu_hidden = 0, g_menu_idx = -1, g_menu_reasserts = 0;
/* Native route state of the current display (see the native route section below). */
static int g_rgb_active = 0;     /* cicplay_rgb_start succeeded; not stopped */
static int g_rgb_shown = 0;      /* {CPL_L1_CID_NONE} is the show list (menu hidden, re-asserted), L1 taken or asked */
static int g_rgb_seen = 0;       /* this display had a DSP picture (SHOWING) */
static int g_rgb_pending = 0;    /* a stop waits for the DSP before the unregister: keep ticking */
static long g_rgb_pending_ms = 0, g_rgb_begin_ms = 0;
static int g_rgb_last = -9;      /* last cicplay_rgb_poll() result (logged on change) */
static int g_l1_last = -9;       /* last cicplay_l1_state() (logged on change) */
static void l1_release(const char* why);
static unsigned char g_menu_saved = 255;
static long g_menu_last = 0;
static unsigned long g_menu_hmi_seen = 0;   /* cicplay_l1_hmi_shows() at our last show */
static int text_ptr(unsigned long v) { return v >= 0x08000000UL && v < 0x09000000UL; }
static LmgrShow lmgr_show_fn() {
    if (g_lmgr_show) return g_lmgr_show;
    void* h = dlopen("libproject_qnxapp_collect_srvlayermanager_client.so", 2);
    if (!h) h = dlopen("/usr/lib/libproject_qnxapp_collect_srvlayermanager_client.so", 2);
    if (h) g_lmgr_show = (LmgrShow)dlsym(h, "lmgrShowDisplayables");
    return g_lmgr_show;
}
static int menu_find_layer() {
    if (!g_iba_mgr) return -1;
    for (int i = 0; i < 28; i++) {
        unsigned char* e = (unsigned char*)g_iba_mgr + 16 * i;
        void* obj = *(void**)(e + 12); int cid = -1;
        if (obj) {
            unsigned long* vt = *(unsigned long**)obj;
            if (text_ptr((unsigned long)vt) || ((unsigned long)vt >= 0x09000000UL && (unsigned long)vt < 0x0a000000UL))
                if (text_ptr(vt[17])) { typedef int (*Cid)(void*); cid = ((Cid)vt[17])(obj); }
        }
        if (cid == 256) return i;
    }
    return -1;
}
/* ---------------- camera guard (B1107, B1009) ----------------
 * HmiMain's camera views and PDC would stay under our list {CPL_L1_CID_NONE}, and on B1107 leaving reverse lands on
 * page 20 (Connect) instead of page 410 unless CarPlay tracks the view and reopens page 410 afterwards.
 * Always on for builds in kCamBuilds. While the active application is 11..13 (parking /
 * PDC / rear / top view, side view, night vision), L1 is blocked by cid 28, or the layer 26 counter is not 0, the screen
 * is HmiMain's: L1 is handed back (capture bound back), menu alpha returns, and HmiMain re-applies its OWN list (never
 * {256} alone, which drops cid 28). The view's own focus/visibility events are not MENU (cam_page_event); whether the
 * user switched away during the view is told by the active application after it, and if still in CarPlay's application
 * page 410 is reopened (EVENT_OPEN_CP) and L1 is taken back. Failed checks degrade gracefully (note on the page).
 * need_tuiv: on B1009 page 410 asks for TUI video itself unless tuiv_hook is installed, so counter26 counts only
 * with the hook; on B1107 page 410 never asks for it (verified statically). A build without a row in kCamBuilds
 * has no guard. */
struct CamBuild { const char* profile; unsigned long appmgr, app_vptr, commit, commit_sig0, commit_sig1, draw_begin, draw_end; int need_tuiv; };
static CamBuild kCamBuilds[] = {
    {"B1107-501-1121A (E60 LCI)", 0x092dff88UL, 0x091e01b4UL, 0x08aec5ecUL, 0x4f222fe6UL, 0x88015041UL, 0x08aee7a0UL, 0x08aeb724UL, 0},
    {"B1009-500-1019C (US E9x, Build 91)", 0x08ffc438UL, 0x08f1a65cUL, 0x08a0724cUL, 0x4f222fe6UL, 0x88015041UL, 0x08a09400UL, 0x08a06384UL, 1},
    {"9283417A (E9x)", 0x092e1100UL, 0x091e1320UL, 0x08aed47cUL, 0x4f222fe6UL, 0x88015041UL, 0x08aef630UL, 0x08aec5b4UL, 0},
    {"B1107-501-1123S (F30 Rev 76617)", 0x092e1918UL, 0x091e1afcUL, 0x08aed884UL, 0x4f222fe6UL, 0x88015041UL, 0x08aefa38UL, 0x08aec9bcUL, 0},
    {"B1203-490-1135A (9278067A, China)", 0x092f2634UL, 0x091f1e0cUL, 0x08af81e0UL, 0x4f222fe6UL, 0x88015041UL, 0x08afa394UL, 0x08af7318UL, 0},
    {"B1203-490-1143A (E89 China)", 0x092f3f84UL, 0x091f3750UL, 0x08af8ca4UL, 0x4f222fe6UL, 0x88015041UL, 0x08afae58UL, 0x08af7ddcUL, 0},
    {"B1107-501-1123C (F-series Japan)", 0x092e0668UL, 0x091e0894UL, 0x08aeccd0UL, 0x4f222fe6UL, 0x88015041UL, 0x08aeee84UL, 0x08aebe08UL, 0},
    {"B1203-490-1215A (F-series China)", 0x092f5b34UL, 0x091f4ffcUL, 0x08af931cUL, 0x4f222fe6UL, 0x88015041UL, 0x08afb4d0UL, 0x08af8454UL, 0},
    {"L5 B1107-501-1121A (Rolls-Royce)", 0x092ddbc8UL, 0x091ddee0UL, 0x08ae61f4UL, 0x4f222fe6UL, 0x88015041UL, 0x08ae83a8UL, 0x08ae532cUL, 0},
    {"L5 B1203-490-1207A (Rolls-Royce China)", 0x092f28e4UL, 0x091f2164UL, 0x08af2d48UL, 0x4f222fe6UL, 0x88015041UL, 0x08af4efcUL, 0x08af1e80UL, 0},
    {"B1103-500-1048A (E9x LCI, C16A)", 0x0929c044UL, 0x091a1790UL, 0x08ac8d24UL, 0x4f222fe6UL, 0x88015041UL, 0x08acaed8UL, 0x08ac7e5cUL, 0},
    {"B1009-500-1023BJ (Build 106)", 0x08ffc020UL, 0x08f1a244UL, 0x08a06e84UL, 0x4f222fe6UL, 0x88015041UL, 0x08a09038UL, 0x08a05fbcUL, 1},
    {"B1009-500-1023C (Build 107)", 0x08ffb2b0UL, 0x08f19574UL, 0x08a06304UL, 0x4f222fe6UL, 0x88015041UL, 0x08a084b8UL, 0x08a0543cUL, 1},
    {"B1103-500-1049A (Build 44)", 0x0929c104UL, 0x091a1850UL, 0x08ac8df0UL, 0x4f222fe6UL, 0x88015041UL, 0x08acafa4UL, 0x08ac7f28UL, 0},
    {"B1009-500-1023AJ (Build 100)", 0x08ffc040UL, 0x08f1a264UL, 0x08a06e88UL, 0x4f222fe6UL, 0x88015041UL, 0x08a0903cUL, 0x08a05fc0UL, 1},
    {"B1009-500-1023B (Build 103)", 0x08ffb2b0UL, 0x08f19574UL, 0x08a06308UL, 0x4f222fe6UL, 0x88015041UL, 0x08a084bcUL, 0x08a05440UL, 1},
    {"B1107-501-1123B (F10 1107)", 0x092defa8UL, 0x091df1d4UL, 0x08aec610UL, 0x4f222fe6UL, 0x88015041UL, 0x08aee7c4UL, 0x08aeb748UL, 0},
    {"B1107-501-1123I (Build 23)", 0x092e0850UL, 0x091e0a78UL, 0x08aecebcUL, 0x4f222fe6UL, 0x88015041UL, 0x08aef070UL, 0x08aebff4UL, 0},
    {"B1107-501-1123Q (Build 41)", 0x092e18f8UL, 0x091e1adcUL, 0x08aed884UL, 0x4f222fe6UL, 0x88015041UL, 0x08aefa38UL, 0x08aec9bcUL, 0},
    /* B1003-500-0947B: commit is COSQNXGFLayerMgr slot 17 there (lm_slot); no TUI service to hook: its TUI page
     * (CAbstractTerminalUI) builds source 9 itself when shown, so counter26 counts only with a hook, as on B1009 */
    {"B1003-500-0947B (Build 51)", 0x08dc6f08UL, 0x08d005bcUL, 0x088a87e8UL, 0x4f222fe6UL, 0x88015041UL, 0x088ad380UL, 0x088a7920UL, 1},
};
static const CamBuild* g_cam_b = 0;   /* checked: the guard works */
/* g_cam: above, with the display's state */
static int g_cam_off = 0;             /* ticks since the last view */
static int g_cam_last = -1;           /* last logged state */
static int g_cam_open = 0;            /* the open of page 410 waits for the view's end (cam_event) */
static int g_cam_app = -1;            /* the application before the view, -1 not known */
static int g_cam_left = 0;            /* the user left CarPlay during the view (cam_leave) */
static const char* volatile g_cam_note = "";   /* status line */
static int tuiv_installed();
static int auto_request(int);
/* HMI thread, once g_iba_mgr and the draw object are known: verify the addresses; always returns 1 (degrades cleanly). */
static int cam_arm() {
    const CamBuild* b = 0;
    for (unsigned i = 0; i < IBA_N(kCamBuilds); ++i)
        if (g_iba_profile && str_eq(kCamBuilds[i].profile, g_iba_profile->name)) b = &kCamBuilds[i];
    if (!b || g_cam_b) return 1;
    typedef void* (*Draw)(); void* draw = ((Draw)iba_a(0x08ae34e4UL))();
    void* self = dlopen(0, 2);
    unsigned long* appvt = self ? (unsigned long*)dlsym(self, "_ZTV22CHmiApplicationManager") : 0;
    unsigned long* mvt = g_iba_mgr ? *(unsigned long**)g_iba_mgr : 0;
    unsigned long* dvt = draw ? *(unsigned long**)draw : 0;
    int ok = appvt && (unsigned long)appvt + 8 == b->app_vptr && *(unsigned long*)b->appmgr == b->app_vptr &&
             mvt && mvt[lm_slot(18)] == b->commit && *(const unsigned long*)b->commit == b->commit_sig0 &&
             *(const unsigned long*)(b->commit + 4) == b->commit_sig1 &&
             dvt && dvt[11] == b->draw_begin && dvt[9] == b->draw_end;
    clog_val("camera guard armed", ok ? 1 : 0);
    if (ok) g_cam_b = b;
    g_cam_note = "";
    if (!ok) { g_cam_note = CPL_MSG_NOTE_NO_CAMERA_GUARD; clog("camera guard: checks failed, CarPlay runs without it"); }
    return 1;
}
/* The active application (word at +60 of the static application manager), -1 if it is not what was checked. */
static int cam_app() {
    if (!g_cam_b || *(unsigned long*)g_cam_b->appmgr != g_cam_b->app_vptr) return -1;
    return (int)((volatile unsigned long*)g_cam_b->appmgr)[15];
}
/* cam_view() from HmiMain's memory alone, for any thread (l1_auto: libcicplay's flip thread). */
static int cam_view_mem() {
    if (!g_cam_b) return 0;
    int app = cam_app();
    if (app < 0) return 0;
    if (app >= 11 && app <= 13) return 1;
    return (!g_cam_b->need_tuiv || tuiv_installed()) && *(volatile unsigned long*)iba_a(0x091fda28UL) != 0;
}
/* libcicplay's flip thread saw a view while our picture had the screen (l1_auto): which application, for the log. */
static volatile int g_cam_seen = 0;
static volatile int g_cam_seen_app = -1;
/* 1: a camera / PDC view has (or may have) the screen. Unknown appmgr counts as 0 (degrades cleanly). */
static int cam_view() {
    if (!g_cam_b) return 0;
    if (g_cp_l1_state && g_cp_l1_state() == CPL_L1ST_BLOCKED) return 1;
    return cam_view_mem();
}
/* HmiMain re-applies its own list: the menu layer's alpha back, dirty flag (mgr + 4), commit. No list of ours. */
static void cam_give_back() {
    typedef void* (*Draw)(); void* draw = ((Draw)iba_a(0x08ae34e4UL))();
    if (!g_iba_mgr || !draw) return;
    unsigned long* vt = *(unsigned long**)g_iba_mgr; unsigned long* dvt = *(unsigned long**)draw;
    typedef int (*Begin)(void*); typedef void (*End)(void*); typedef void (*Commit)(void*);
    typedef int (*GetAlpha)(void*, unsigned, unsigned char*); typedef void (*SetAlpha)(void*, unsigned, unsigned);
    int d = ((Begin)dvt[11])(draw);
    int i = menu_find_layer(); if (i < 0) i = g_menu_idx;
    if (i >= 0) {
        unsigned char a = 0;
        if (((GetAlpha)vt[lm_slot(15)])(g_iba_mgr, (unsigned)i, &a) && a == 0)
            ((SetAlpha)vt[lm_slot(14)])(g_iba_mgr, (unsigned)i, g_menu_saved ? g_menu_saved : 255);
    }
    unsigned long* dirty = (unsigned long*)g_iba_mgr + 1;
    if (*dirty != 1) *dirty = 1;
    ((Commit)vt[lm_slot(18)])(g_iba_mgr);
    if (d == 1) ((End)dvt[9])(draw);
    if (*dirty == 1) {   /* not applied: at least menu and camera */
        LmgrShow f = lmgr_show_fn(); int cids[2] = {256, 28}; int rc = f ? f(cids, 2, 0) : -1;
        clog_val("camera guard: HmiMain did not re-apply, list {256, 28} rc", rc);
    }
    g_menu_idx = -1; g_menu_saved = 255;
}
/* keep: the user went to another page while a view was up. As a focus loss: the poll thread hides or stops the display,
 * and until it has, rgb_show does not bring the picture back. */
static void cam_leave(const char* why) { g_cam_left = 1; g_live_user = 0; g_focus_left = 1; clog(why); }
/* HMI thread, every tick before rgb_tick / menu_hold: 1 a view has the screen. */
static int cam_tick() {
    if (!g_cam_b || !g_iba_mgr) return 0;
    if (!g_iba_layer) { g_cam = 0; return 0; }   /* no display: nothing to guard */
    int v = cam_view();
    if (v != g_cam_last) { g_cam_last = v; clog_val("camera guard: view on screen", v); clog_val("  active application", cam_app());
        clog_val("  layer 26 counter", (int)*(unsigned long*)iba_a(0x091fda28UL)); }
    if (g_cam_seen) {
        clog_val("camera guard: libcicplay saw the view first, application then", g_cam_seen_app);
        g_cam_seen = 0;
    }
    /* The view came and went between two jobs: libcicplay gave the screen back, so it is taken up again as after any view. */
    if (!v && g_rgb_shown && g_live_user && g_cp_l1_state && g_cp_l1_state() == CPL_L1ST_GIVEN) {
        clog("camera guard: the view is over already"); v = 1;
    }
    if (v) {
        g_cam_off = 0;
        if (!g_cam) { g_cam = 1; tilt_release("camera view"); tui_keys_release("camera view"); }
        /* also when our list came up in a moment the view was not known yet */
        l1_release("L1: camera guard, view on screen -> capture bound back");
        if (g_menu_hidden) {
            g_menu_hidden = 0; g_rgb_shown = 0;
            cam_give_back(); g_menu_reasserts = 0; g_menu_last = 0;
            clog("camera guard: picture off the screen, HmiMain's own list re-applied");
        }
        return 1;
    }
    if (!g_cam) { g_cam_app = cam_app(); return 0; }
    int app = cam_app();
    if (g_live_disp && g_live_user && g_cam_app >= 0 && app >= 0 && app != g_cam_app)
        cam_leave("camera guard: another application after the view -> leave CarPlay display");
    if (++g_cam_off >= 2) {
        g_cam = 0; clog("camera guard: view gone, the picture may show again");
        /* page 410 in front again whatever the view left there (e.g. B1107 returning to page 20 Connect), so keys and L1 restore */
        if (g_live_disp && g_live_user) { g_cam_open = 1; g_live_disp_ms = mono_ms(); }
        if (g_cam_open && g_live_disp && g_live_user && g_app) host_trigger(g_app, EVENT_OPEN_CP);
        g_cam_open = 0;
    }
    return g_cam;
}
/* Focus (is_vis=0, shown=gained) or visibility (is_vis=1, shown=visible) of page 410 (1 on, 0 off, -1 unknown). These
 * events come on a thread of the plugin dispatcher's, not on the HMI thread (seen on B1009-500-1019C).
 * Returns 1 if handled by the camera/view guard (while a view is up or during its 2-tick cooldown).
 *  - display up: the view takes focus/visibility and gives it back, neither is MENU. libcicplay's flip thread hands the
 *    screen back (l1_auto); should the event be on the HMI thread, cam_tick() does it here.
 *  - display hidden or off: off/unknown is no return; on resumes (picture still waits for the view's end). */
static int cam_page_event(int shown, int is_vis) {
    if (!g_cam_b) return 0;
    int view = cam_view();
    if (!view && !g_cam) return 0;
    if (view) {
        if (g_live_disp && !g_cam) clog_val(is_vis ? "camera guard: page event under a view, application" : "camera guard: focus event under a view, application", cam_app());
        if (!auto_busy_control()) auto_request(0);   /* the guard needs the worker's ticks */
        if (g_iba_mgr && pthread_self() == g_iba_tid) cam_tick();   /* immediate hand-back on HMI thread */
    }
    if (!g_live_disp) return shown < 0 ? view : !shown;
    tilt_release(is_vis ? "page hidden" : "focus event");
    tui_keys_release(is_vis ? "page hidden" : "focus event");
    if (shown > 0 && g_cam_left && !g_live_user) {
        g_cam_left = 0; g_live_user = 1; g_focus_left = 0;
        clog(is_vis ? "page 410 visible after the view -> resume CarPlay display"
                    : "focus back after the view -> resume CarPlay display");
    } else if (!shown && !view && g_live_user) {
        int app = cam_app();
        if (!is_vis || (app >= 0 && g_cam_app >= 0 && app != g_cam_app))
            cam_leave(is_vis ? "page 410 hidden after the view -> leave CarPlay display"
                             : "focus lost after the view -> leave CarPlay display");
    }
    return 1;
}
/* Our pages (410 and the main page) open over whatever is up, so not over a view: the open of 410 waits for its end
 * (cam_tick), the main page is left out (the view's own end shows what was under it). */
static void cam_event(void* app, unsigned e) {
    if (g_cam_b && (g_cam || cam_view())) {
        g_cam_open = e == EVENT_OPEN_CP;
        clog_val("camera guard: page event held back", (int)e); return;
    }
    g_cam_open = 0; host_trigger(app, e);
}
/* Menu alpha 0 and the show list {CPL_L1_CID_NONE}, each followed by cicplay_l1_assert (a list without cid 28 disables
 * gf 6). menu_hold re-applies it at most every 500 ms only after HmiMain issues its own list (applyLayerSetup replaces
 * ours); unconditionally re-sending every 500 ms blanks L1 until the re-assert and causes a periodic black flash on
 * B1107-501-1121A. Falls back to periodic 500 ms re-assert if cicplay_l1_hmi_shows is absent.
 * Returns lmgrShowDisplayables' result (0 ok). */
static int menu_hide() {
    if (!g_menu_hidden) {
        g_menu_hidden = 1; g_menu_idx = -1;
        if (g_iba_mgr) {
            int i = menu_find_layer();
            unsigned long* vt = *(unsigned long**)g_iba_mgr;
            if (i >= 0 && vt[lm_slot(14)] == iba_a(0x08af0210UL) && vt[lm_slot(15)] == iba_a(0x08af0278UL)) {
                typedef int (*GetAlpha)(void*, unsigned, unsigned char*);
                typedef void (*SetAlpha)(void*, unsigned, unsigned);
                unsigned char a = 255; if (((GetAlpha)vt[lm_slot(15)])(g_iba_mgr, (unsigned)i, &a)) g_menu_saved = a;
                ((SetAlpha)vt[lm_slot(14)])(g_iba_mgr, (unsigned)i, 0); g_menu_idx = i;
                if (g_cam_b && !g_cam_b->need_tuiv) {   /* committed now on B1107, or HmiMain's next update would replace our list */
                    typedef void* (*Draw)(); void* draw = ((Draw)iba_a(0x08ae34e4UL))();
                    typedef int (*Begin)(void*); typedef void (*End)(void*); typedef void (*Commit)(void*);
                    unsigned long* dvt = draw ? *(unsigned long**)draw : 0;
                    int d = dvt ? ((Begin)dvt[11])(draw) : 0;
                    ((Commit)vt[lm_slot(18)])(g_iba_mgr);
                    if (d == 1) ((End)dvt[9])(draw);
                }
            }
        }
    }
    LmgrShow f = lmgr_show_fn();
    if (g_cp_l1_hmi_shows) g_menu_hmi_seen = g_cp_l1_hmi_shows();
    /* libcicplay has shown this list already and HmiMain none since: not again, each list blanks L1 for a moment */
    if (g_cp_l1_auto_end && g_cp_l1_auto_end() == 2) { clog("show list {29}: libcicplay's is up"); g_menu_last = mono_ms(); return 0; }
    int cids[1] = {CPL_L1_CID_NONE}, rc = f ? f(cids, 1, 0) : -1;
    if (f) clog_val("show list {29} (nothing of display 0 but L1): rc", rc); else clog("show list: lmgrShowDisplayables not found");
    if (f && rc == 0) g_cp_l1_assert("own show");
    g_menu_last = mono_ms();
    return rc;
}
static void menu_hold(long now) {
    if (!g_menu_hidden || !g_lmgr_show || now - g_menu_last < 500) return;
    if (g_cp_l1_hmi_shows) {
        unsigned long n = g_cp_l1_hmi_shows();
        if (n == g_menu_hmi_seen) return;      /* no list of HmiMain's since ours: ours is still the one shown */
        g_menu_hmi_seen = n;
    }
    g_menu_last = now; int cids[1] = {CPL_L1_CID_NONE}; g_lmgr_show(cids, 1, 0); g_menu_reasserts++;
    g_cp_l1_assert("menu hold");
}
/* Every way the screen goes back to the HMI passes here first: L1 off and the capture bound back (idempotent). */
static void l1_release(const char* why) {
    if (!g_cp_l1_release) return;
    if (g_rgb_shown) clog(why);
    g_cp_l1_release(why);
    /* libcicplay had shown the first picture and no job of ours ran since: its list is taken back by the caller as our
       own would be. After the release, which disarms it: it cannot come up any more. */
    if (g_cp_l1_auto_end && g_cp_l1_auto_end() && !g_menu_hidden) {
        g_menu_hidden = 1; g_menu_idx = -1;
        clog("L1: the list libcicplay had put up is taken back");
    }
}
static void menu_restore() {
    l1_release("L1: screen back to the HMI -> capture bound back first");
    if (!g_menu_hidden) return;
    g_menu_hidden = 0;
    if (g_cam_b && (!g_cam_b->need_tuiv || cam_view())) {   /* a show list {256} would drop a camera's layer */
        cam_give_back();
        clog_val("HmiMain's own list re-applied, re-asserts", g_menu_reasserts);
        g_menu_reasserts = 0; g_menu_last = 0;
        return;
    }
    if (g_menu_idx >= 0 && g_iba_mgr) {
        unsigned long* vt = *(unsigned long**)g_iba_mgr;
        typedef void (*SetAlpha)(void*, unsigned, unsigned);
        ((SetAlpha)vt[lm_slot(14)])(g_iba_mgr, (unsigned)g_menu_idx, g_menu_saved); g_menu_idx = -1;
    }
    LmgrShow f = lmgr_show_fn();
    if (f) { int cids[1] = {256}; f(cids, 1, 0); }
    clog_val("show list {0x100} after the L1 picture, re-asserts", g_menu_reasserts);
    g_menu_reasserts = 0; g_menu_last = 0;
}
/* The CIC's system log (dev-videoctrl: "vcap disabled", "standard changed", ...) into the
 * log folder, which the stick collects. One unreaped ksh per call (at stop only). */
static void slog_dump(const char* tag) {
    if (!g_logs) return;
    struct timespec t; clock_gettime(0 /* CLOCK_REALTIME */, &t);
    clog_val("realtime s (sloginfo clock)", (int)t.tv_sec);
    char cmd[160]; unsigned n = put_str(cmd, 0, "sloginfo > " CPL_LOGDIR "/slog_");
    n = put_str(cmd, n, tag); n = put_str(cmd, n, ".txt 2>&1"); cmd[n] = 0;
    clog_val("sloginfo pid", spawnl(P_NOWAIT, "/bin/ksh", "ksh", "-c", cmd, (char*)0));
}
/* ======================= native 1280x480 route (L1) ======================= */
/* The only way to the screen.
 * libcicplay offers the phone 1280x480 when its mailbox is ready (cicplay_rgb_offered). At the show step (0x80 granted,
 * cicaalive spawned) cicplay_rgb_start() makes two UYVY surfaces on hardware layer L1 (gf 6) on this (HMI) thread and
 * gives the DSP their bus addresses through the mailbox; libcicplay's flip thread puts each DSP picture on L1. Here,
 * every tick (HMI thread):
 *  - first DSP picture (SHOWING): menu alpha 0, the show list {CPL_L1_CID_NONE} (re-asserted every 500 ms by
 *    menu_hold, each followed by cicplay_l1_assert), then cicplay_l1_take: the capture unbound, L1 ours. Until then
 *    nothing of ours is on screen and the capture is bound as always;
 *    The first picture does not wait for that tick, which can be seconds late while the CIC starts: cicplay_l1_arm at the
 *    show step, and libcicplay shows the list and takes L1 itself when it flips the first picture, if l1_auto allows it.
 *    The tick then does the rest (menu alpha, page guard);
 *  - while our picture is on screen libcicplay asks l1_auto every 20 ms and gives the screen back itself when a camera or
 *    parking view is there or the user left: a tick can be seconds late, and L1 covers everything of HmiMain's;
 *  - HmiMain shows cid 28 (camera, DVD/TV/AUX video: libcicplay's hook hands back before its list and BLOCKs) or the
 *    video layer 26 counter is on: our list released, the picture back once that is over (l1_lost, rgb_show);
 *  - every way the screen goes back to the HMI (menu_restore, cam_tick, destroy) hands L1 back first;
 *  - not offered, start failed (no L1), FAILED (no DSP picture within 8 s, an L1 error; the capture bound back by
 *    libcicplay), no picture within CPP_RGB_WAIT_MS, show list refused: the display stops with a status text and a
 *    log line. Nothing else is tried; the next start is the user's (Connect);
 *  - display stop: cicplay_rgb_stop() (L1 handed back, enable 0) and the HMI list back at once (rgb_hide), the
 *    surfaces freed later in cicplay_rgb_poll, after cicaalive ended and 0x80 is released, once the DSP is idle (kept
 *    ticking for it). */
#define CPP_RGB_WAIT_MS 20000   /* never shown this long after the start: libcicplay's 8 s do not run while it waits for the DSP of the last display */
static int rgb_lib() { return g_cp_rgb_offered && g_cp_rgb_start && g_cp_rgb_poll && g_cp_rgb_stop && g_cp_l1_state; }
static void rgb_stop_lib(const char* why) {
    clog(why);
    g_cp_rgb_stop();
    g_rgb_active = 0;
    g_rgb_pending = 1; g_rgb_pending_ms = mono_ms();
}
/* Why no display can start now; 0 if it can. */
static const char* rgb_missing() {
    if (!rgb_lib()) return CPL_MSG_PIC_LIB_OLD;
    if (g_cp_rgb_offered()) return 0;
    return CPL_MSG_PIC_NO_ROUTE;
}
/* The user has left the display (focus or page lost, MENU, RADIO): the poll thread hides or stops it. */
static int user_left() { return g_live_disp && !g_live_user; }
/* Why the display's session is over, 0 while it is on: Disconnect pressed (g_bye, set on the HMI thread, where our jobs
 * run too), the session's poll thread gone, or libcicplay's session ended (cicplay_busy, cleared by its worker). Flags
 * only: any thread. A job of ours can run many seconds after it was queued (HmiMain's executor held one 16 s in the CIC's
 * start-up load, past a Disconnect); it then starts, shows and takes nothing for that session (auto_tick, rgb_show). */
static const char* session_over() {
    if (g_bye) return "Disconnect pressed";
    if (!g_cp_polling || !g_cp_busy || !g_cp_busy()) return "the session ended";
    return 0;
}
/* The one line for a job that found its session over: why, what it did instead, and the command it carried (-1: none
 * given). */
static void clog_over(const char* why, const char* did, int command) {
    if (!g_logs) return;
    char b[200]; unsigned n = put_str(b, 0, "[cpl.display.after_session_end] display job after the session's end (");
    n = put_str(b, n, why); n = put_str(b, n, ") -> "); n = put_str(b, n, did);
    if (command >= 0) { n = put_str(b, n, "; its command (0 none, 1 start, 5 hide, 6 show)="); n = put_int(b, n, command); }
    b[n] = 0; clog(b);
}
/* HMI thread: a show (rgb_show, disp_show) found the session over: nothing was shown, and auto_tick stops the display at
 * the end of this tick. */
static int g_over_stop = 0;
/* 1 if the session is over: the show is not done, the display stops (logged once). */
static int show_refused_over() {
    const char* over = session_over();
    if (!over) return 0;
    if (!g_over_stop) clog_over(over, "picture not shown, L1 not taken, stop display", -1);
    g_over_stop = 1;
    return 1;
}
/* libcicplay's flip thread (cicplay_l1_arm), its L1 mutex held: no call into libcicplay, no log, only memory read. May
 * our picture be on screen now: what rgb_tick and rgb_show check, without L1's own state (libcicplay's). Asked at the
 * first picture and from then on every 20 ms: a no gives the screen back at once, however late our next job comes.
 * After Disconnect (g_bye, until the next Connect) always no: libcicplay shows its own picture again when this says yes,
 * so a session the user ended would otherwise stay on screen until a stalled job of ours runs. */
static int l1_auto(int ev) {
    if (ev == CPL_L1AUTO_SHOWN) { g_session_shown = 1; return 1; }
    if (g_bye) return 0;
    if (g_cam_b && cam_view_mem()) {
        if (!g_cam_seen) { g_cam_seen_app = cam_app(); g_cam_seen = 1; }
        return 0;
    }
    if (!g_iba_layer || g_disp_hidden || *(volatile unsigned long*)iba_a(0x091fda28UL) != 0) return 0;
    return !(user_left() || (g_cam_b && (g_cam || (g_cam_left && !g_live_user))));
}
static int rgb_show() {
    if (show_refused_over()) return 1;
    if (user_left() || (g_cam_b && (g_cam || cam_view() || (g_cam_left && !g_live_user)))) return 1;   /* shown later: rgb_tick tries every tick */
    int l1 = g_cp_l1_state();
    /* not while HmiMain shows the camera / video (cid 28) or the video layer 26 is on, nor without a running route:
       later, by rgb_tick */
    if (l1 == CPL_L1ST_OFF || l1 == CPL_L1ST_BLOCKED || *(unsigned long*)iba_a(0x091fda28UL) != 0) return 1;
    if (menu_hide() != 0) return 0;
    g_rgb_shown = 1; g_session_shown = 1;
    int rc = g_cp_l1_take();
    clog_val("L1: take (0 taken: capture unbound, picture on L1; 1 later by libcicplay; -1 failed -> display stops)", rc);
    return 1;   /* a failed take: libcicplay's route FAILED at its next poll (capture bound), rgb_tick stops the display */
}
/* L1 taken from us by HmiMain (cid 28: camera, video) or the video layer 26 on: our list goes, the menu alpha back,
 * no list of ours (HmiMain's own is on screen); the picture comes back by rgb_show once that is over. */
static void l1_lost(const char* why) {
    l1_release(why);
    g_rgb_shown = 0;
    if (!g_menu_hidden) return;
    g_menu_hidden = 0;
    if (g_cam_b) cam_give_back();
    else if (g_menu_idx >= 0 && g_iba_mgr) {
        unsigned long* vt = *(unsigned long**)g_iba_mgr;
        typedef void (*SetAlpha)(void*, unsigned, unsigned);
        ((SetAlpha)vt[lm_slot(14)])(g_iba_mgr, (unsigned)g_menu_idx, g_menu_saved); g_menu_idx = -1;
    }
    clog_val("L1: our list released, HmiMain's on screen; re-asserts", g_menu_reasserts);
    g_menu_reasserts = 0; g_menu_last = 0;
}
/* HMI list and menu alpha back (the route itself goes on). */
static void rgb_hide() { menu_restore(); g_rgb_shown = 0; }
/* Show step (HMI thread). 0 ok, else why not (status text). */
static const char* rgb_begin() {
    g_rgb_shown = 0; g_rgb_seen = 0; g_rgb_last = -9; g_rgb_begin_ms = mono_ms();
    g_cam_app = -1; g_cam_left = 0;
    const char* why = rgb_missing();
    if (why) return why;
    if (!lmgr_show_fn()) return CPL_MSG_PIC_NO_LAYERMGR;
    int rc = g_cp_rgb_start();
    clog_val("RGB: cicplay_rgb_start rc (0 ok; cicplay.log has the steps)", rc);
    if (rc != 0) return CPL_MSG_PIC_SETUP_FAILED;
    g_rgb_active = 1; g_rgb_pending = 0;   /* shown at the first DSP picture */
    if (g_cp_l1_arm) clog_val("L1: libcicplay shows the first picture itself (0 armed, -1 our next job does)", g_cp_l1_arm(&l1_auto));
    return 0;
}
/* 0, or why the display has to stop (status text). */
static const char* rgb_tick() {
    if (!rgb_lib() || (!g_rgb_active && !g_rgb_pending)) return 0;
    int st = g_cp_rgb_poll();
    if (st != g_rgb_last) { clog_val("RGB: state (-1 failed, 0 idle, 1 wait, 2 showing, 3 stopping)", st); g_rgb_last = st; }
    if (g_rgb_active) {
        if (st == CPL_RGBST_FAILED)
            return g_rgb_seen ? CPL_MSG_PIC_LOST : CPL_MSG_PIC_NONE;
        int l1 = g_cp_l1_state();
        if (l1 != g_l1_last) { clog_val("L1: state (0 off, 1 ready, 2 taken, 3 blocked by cid 28, 4 paused: DSP stall, 5 given back by libcicplay)", l1); g_l1_last = l1; }
        if (g_rgb_shown) {
            if (l1 == CPL_L1ST_BLOCKED) l1_lost("L1: HmiMain shows cid 28 (camera / video) -> capture bound back (libcicplay)");
            else if (*(unsigned long*)iba_a(0x091fda28UL) != 0) l1_lost("L1: video layer 26 on -> capture bound back");
            else if (l1 == CPL_L1ST_GIVEN) l1_lost("L1: libcicplay gave the screen back (the user left, or video) -> HmiMain's own list");
        }
        if (st == CPL_RGBST_SHOWING) {
            g_rgb_seen = 1;
            if (!g_rgb_shown && !g_disp_hidden && g_iba_layer && !rgb_show()) return CPL_MSG_PIC_LAYER_REFUSED;
        } else if (!g_rgb_seen && (unsigned long)(mono_ms() - g_rgb_begin_ms) > (unsigned long)CPP_RGB_WAIT_MS)
            return CPL_MSG_PIC_TIMEOUT;
        return 0;
    }
    if (st == CPL_RGBST_FAILED) { g_cp_rgb_stop(); return 0; }   /* failed after our stop: stop it too */
    if (st == CPL_RGBST_IDLE) { g_rgb_pending = 0; clog("RGB: L1 surfaces freed (DSP idle)"); return 0; }
    if ((unsigned long)(mono_ms() - g_rgb_pending_ms) > 10000UL) {
        g_rgb_pending = 0;
        clog("RGB: DSP still busy 10 s after the stop: L1 surfaces kept (the next start reuses them)");
    }
    return 0;
}
/* Display stop (or the player ended): L1 handed back and enable 0 now, the surfaces freed when the DSP is idle. */
static void rgb_end(const char* why) { if (g_rgb_active) rgb_stop_lib(why); }

/* One step of the native flow (HMI thread only). */
static void iba_do(void* app, int stopping) {
    if (pthread_self() != g_iba_tid) { iba_ui(app, CPL_MSG_ACTION_THREAD); return; }
    if (!g_iba.ready) { if (!stopping) iba_check(app); return; }
    if (g_iba_suspended) { iba_ui(app, CPL_MSG_CALLBACK_THREAD); return; }
    g_iba.expire(mono_ms());
    if (stopping) g_iba.stopping = 1;
    CplOp op = g_iba.next();
    /* Stop order: RGB route stopped and HMI list back (hide step), cicaalive reaped, 0x80
       released; the unregister follows in rgb_tick. */
    if (g_iba.stopping && op != CPL_OP_HIDE && !live_reap()) return;
    if (op >= CPL_OP_WAIT) return;
    if (op == CPL_OP_AUDIO) {
        if (!file_exists(CPL_LIVE)) { clog("install: " CPL_LIVE " missing"); iba_ui(app, CPL_MSG_LIVE_MISSING); return; }
        int other = foreign_live();   /* ours runs already when 0x80 comes after the picture */
        if (other && other != g_dsp_pid) { g_iba.failed = 1; iba_ui(app, CPL_MSG_LIVE_OTHER); return; }
    }
    if (op == CPL_OP_SHOW) {
        /* LayerToolkit's count of clients that have layer 26 (the CIC's video layer) on; we never enable it. */
        if (*(unsigned long*)iba_a(0x091fda28UL) != 0) { g_iba.failed = 1; iba_ui(app, CPL_MSG_LAYER_BUSY); return; }
        if (!live_prepare(app)) return;
        if (!iba_before("show picture")) return;
        typedef void* (*Draw)(); void* draw = ((Draw)iba_a(0x08ae34e4UL))();
        if (!draw) { g_iba.failed = 1; return; }
        unsigned long* vt = *(unsigned long**)draw;
        if (vt[20] != iba_a(kIbaLayerManagerGetter)) { g_iba.failed = 1; return; }
        typedef void* (*Manager)(void*); g_iba_mgr = ((Manager)vt[20])(draw);
        if (!g_iba_mgr) { g_iba.failed = 1; return; }
        vt = *(unsigned long**)g_iba_mgr;
        if (vt[lm_slot(14)] != iba_a(0x08af0210UL) || vt[lm_slot(15)] != iba_a(0x08af0278UL)) { g_iba.failed = 1; return; }
        cam_arm();   /* always returns 1 (degrades with status note if checks fail); a start under a view waits for its end */
        g_iba.issue(op, 0, mono_ms());
        g_iba_layer = 1;
        /* Our L1 surfaces, shown at their first DSP picture; a failure ends the display. */
        const char* why = rgb_begin();
        g_iba.ack(op, 0, why == 0);
        if (why) iba_ui(app, why);
        return;
    }
    if (op == CPL_OP_HIDE) {
        if (!iba_before("hide picture")) return;
        slog_dump("stop");
        rgb_end("RGB: display stop -> enable 0, unregister once the DSP is idle");
        if (!g_disp_hidden) rgb_hide();   /* hidden: disp_hide() already gave the screen back */
        g_iba_layer = 0; g_disp_hidden = 0;
        g_iba.issue(op, 0, mono_ms());
        g_iba.ack(op, 0, 1);
        return;
    }
    if (!iba_before(kIbaNames[op])) return;
    unsigned h = iba_handle();
    if (!g_iba.issue(op, h, mono_ms())) return;
    int rc = 0;
    typedef int (*Connection)(void*, unsigned short, unsigned short);
    if (op == CPL_OP_RELEASE && ent_taken()) {   /* another source has it already: nothing to remove */
        clog("release audio: 0x80 is not in the connection table any more, nothing sent");
        g_iba.ack(op, h, 1); voice_media_released();
        return;
    }
    if (op == CPL_OP_AUDIO) rc = ((Connection)iba_a(0x08b9d308UL))(iba_cm(0x6c8), (unsigned short)h, CONN_ENT);
    else if (op == CPL_OP_RELEASE) rc = ((Connection)iba_a(0x08b9d460UL))(iba_cm(0x760), (unsigned short)h, CONN_ENT);
    clog_media(op == CPL_OP_AUDIO ? "requested, rc" : "release requested, rc", rc);
    clog_val(kIbaNames[op], rc);
    /* A release that was not even sent stays unanswered: media_unanswered sends it again. */
    if (!rc && !(op == CPL_OP_RELEASE && g_iba.stopping)) g_iba.ack(op, h, 0);
}
static void iba_restart() {
    if (g_dsp_pid || g_iba_layer || g_iba_suspended) return;
    if (!g_iba.restart()) return;
    g_dsp_attempted = 0;
    g_iba_msg = "";   /* the last display's reason is not this one's */
}

/* HmiMain services are per thread: every native step is queued to the HMI ProcUnit
 * of the thread that ran plugin create, through the factory executor (as IBA does). */
static void* g_iba_pu = 0;
static int g_iba_marshal_ok = 0;
static volatile int g_iba_pending = 0;
static unsigned long g_iba_queue_mtx[16];
static int g_iba_queue_ready = 0;
static unsigned long g_iba_epoch = 0;
static unsigned long g_iba_run[16];
static void iba_run_noop(void*) {}
static unsigned long g_iba_run_vt[12];
static const unsigned long kExecVptr = 0x0922d2b8UL, kExecLoop = 0x08d5fce4UL;
typedef void* (*IbaCurrentPU)();
/* Where the executor sits in the ProcUnit: try 0x3c8 first, else scan
 * PU_SCAN_FROM..PU_SCAN_TO for the executor vtable with the executor loop in
 * slot 5 (handles builds such as B1009-500-1019C where the offset differs),
 * logging each outcome. */
static unsigned g_iba_pu_exec = 0x3c8;
static const unsigned PU_SCAN_FROM = 0x100, PU_SCAN_TO = 0x800;
static int iba_is_exec(void* pu, unsigned off) {
    unsigned long* ex = *(unsigned long**)iba_off(pu, off);
    return (unsigned long)ex == iba_a(kExecVptr) && ex[5] == iba_a(kExecLoop);
}
/* No profile for this HmiMain build: no display is possible, so Connect is refused with CPL_MSG_UNSUPPORTED_VERSION. */
static int g_iba_no_profile = 0;
static void iba_capture_pu() {
    if (g_iba_marshal_ok) return;
    g_iba_no_profile = !iba_profile_select();
    if (g_iba_no_profile) { clog("IBA: no HmiMain profile matched: display steps off"); return; }
    unsigned long cur_fn = iba_a(0x08d5c528UL);
    void* pu = 0;
    if (g_host.hmi_pu && g_host.hmi_pu_fn == cur_fn) pu = g_host.hmi_pu;
    else if (pthread_self() == g_hmi_tid) pu = ((IbaCurrentPU)cur_fn)();
    if (!pu) { clog("IBA: no HMI ProcUnit on the loading thread: display steps off"); return; }
    unsigned off = 0x3c8;
    if (!iba_is_exec(pu, off)) {
        clog_val("IBA: no executor at ProcUnit+0x3c8, word there", (int)*(unsigned long*)iba_off(pu, 0x3c8));
        for (off = PU_SCAN_FROM; off < PU_SCAN_TO && !iba_is_exec(pu, off); off += 4) {}
        if (off >= PU_SCAN_TO) { clog("IBA: executor vtable not found in the ProcUnit: display steps off"); return; }
    }
    clog_val("IBA: executor at ProcUnit offset", (int)off);
    g_iba_pu_exec = off;
    g_iba_pu = pu; g_iba_marshal_ok = 1;
}
/* How long each of our jobs waited in HmiMain's executor queue (queued -> run) and how long our tick then ran (HMI
 * thread), separating a starved executor from a slow tick. Logs one summary line per minute while jobs run, and
 * immediately on a wait >= 5 s or run >= 1 s. */
static long g_iba_queued_ms = 0;   /* under g_iba_queue_mtx */
static int g_in_auto_tick = 0;     /* HMI thread: auto_tick is running (ptt_hook must not tick inside it) */
static struct { long since; unsigned jobs, over2s; long wait_sum, wait_max, run_max; } g_ex;
static void exec_line(const char* head, long a, const char* mid, long b, const char* tail) {
    if (!g_logs) return;
    char t[160]; unsigned n = put_str(t, 0, head); n = put_int(t, n, (int)a); n = put_str(t, n, mid); n = put_int(t, n, (int)b);
    n = put_str(t, n, tail); t[n] = 0; clog(t);
}
/* a / b without libgcc: a division by a variable is __sdivsi3_i4 / __udivsi3_i4, sfuncs that bind to HmiMain's PLT
 * stub on B1107-501-1121A (r0/r1 clobbered); build.py refuses the import. */
static unsigned long udiv(unsigned long a, unsigned long b) {
    unsigned long q = 0, r = 0;
    if (!b) return 0;
    for (int i = 31; i >= 0; --i) {
        r = (r << 1) | ((a >> i) & 1);
        if (r >= b) { r -= b; q |= 1UL << i; }
    }
    return q;
}
static void exec_timing(long queued, long start, long end) {
    long wait = queued && start > queued ? start - queued : 0, run = end - start;
    if (!g_ex.since) g_ex.since = start;
    ++g_ex.jobs; g_ex.wait_sum += wait;
    if (wait > g_ex.wait_max) g_ex.wait_max = wait;
    if (run > g_ex.run_max) g_ex.run_max = run;
    if (wait >= 2000) ++g_ex.over2s;
    if (wait >= 5000 || run >= 1000) exec_line("HMI executor: our job waited ", wait, " ms in the queue, our tick ran ", run, " ms");
    long span = end - g_ex.since;
    if (span < 60000) return;
    if (g_logs) {
        char t[200]; unsigned n = put_str(t, 0, "HMI executor ");
        n = put_int(t, n, (int)(span / 1000)); n = put_str(t, n, " s: "); n = put_int(t, n, (int)g_ex.jobs);
        n = put_str(t, n, " jobs, wait avg "); n = put_int(t, n, (int)udiv((unsigned long)g_ex.wait_sum, g_ex.jobs));
        n = put_str(t, n, " max "); n = put_int(t, n, (int)g_ex.wait_max);
        n = put_str(t, n, " ms, waits of 2 s or more "); n = put_int(t, n, (int)g_ex.over2s);
        n = put_str(t, n, "; our tick max "); n = put_int(t, n, (int)g_ex.run_max); n = put_str(t, n, " ms");
        t[n] = 0; clog(t);
    }
    g_ex.since = end; g_ex.jobs = g_ex.over2s = 0; g_ex.wait_sum = g_ex.wait_max = g_ex.run_max = 0;
}
static void iba_cb(void* epoch, int, void* runnable) {
    long start = mono_ms();
    pthread_mutex_lock(g_iba_queue_mtx);
    long queued = g_iba_queued_ms;
    if ((unsigned long)epoch != g_iba_epoch || auto_is_shutdown()) { g_iba_pending = 0; pthread_mutex_unlock(g_iba_queue_mtx); return; }
    pthread_mutex_unlock(g_iba_queue_mtx);
    int pu_ok = pthread_self() == g_hmi_tid && runnable == (void*)g_iba_run && ((IbaCurrentPU)iba_a(0x08d5c528UL))() == g_iba_pu;
    if (!pu_ok) { g_iba_msg = CPL_MSG_HMI_THREAD; auto_fail_control(CPL_MSG_CIC_THREAD); }
    else { g_iba_tid = pthread_self(); g_in_auto_tick = 1; auto_tick(g_app); g_in_auto_tick = 0; exec_timing(queued, start, mono_ms()); }
    pthread_mutex_lock(g_iba_queue_mtx); g_iba_pending = 0; pthread_mutex_unlock(g_iba_queue_mtx);
}
static int iba_queue() {
    static int told_marshal = 0, told_ready = 0, told_pending = 0;
    if (!g_iba_marshal_ok) { if (!told_marshal++) clog("IBA: queue refused: HMI executor not captured (see IBA: lines at load)"); return 0; }
    if (!g_iba_queue_ready) { if (!told_ready++) clog("IBA: queue refused: queue mutex not ready"); return 0; }
    pthread_mutex_lock(g_iba_queue_mtx);
    if (g_iba_pending) {
        pthread_mutex_unlock(g_iba_queue_mtx);
        if (!told_pending++) clog("IBA: queue refused: the last job has not run on the HMI thread yet");
        return 0;
    }
    for (unsigned i = 0; i < 16; ++i) g_iba_run[i] = 0;
    for (unsigned i = 0; i < 12; ++i) g_iba_run_vt[i] = (unsigned long)&iba_run_noop;
    g_iba_run[0] = (unsigned long)g_iba_run_vt;
    g_iba_pending = 1; g_iba_queued_ms = mono_ms();
    typedef int (*Add)(void*, void*, void*, int, void*);
    int id = ((Add)iba_a(0x08d5f9a4UL))(iba_off(g_iba_pu, g_iba_pu_exec), (void*)g_iba_epoch, (void*)&iba_cb, 0, (void*)g_iba_run);
    if (id == -1) g_iba_pending = 0;
    pthread_mutex_unlock(g_iba_queue_mtx);
    if (id == -1) clog("IBA: the HMI executor refused the job (add returned -1)");
    return id != -1;
}

/* libcicplay writes the ring that cicaalive reads, and decoder 3, only while the route is ours:
 * from the audio 0x80 request (after the busy checks) until the player stops. The
 * lock file says the same to anything else that looks (AAPlugin does not). */
static int g_route_on = 0;
static void route_set(int on) {
    if (on == g_route_on) return;
    g_route_on = on;
    if (on) touch(CPL_ROUTE_LOCK, 0); else unlink(CPL_ROUTE_LOCK);
    if (g_cp_route) g_cp_route(on);
    clog_val("route ours", on);
}

/* ---------------- automatic flow (start -> playing -> stop) ---------------- */
#include "auto_player.h"
static unsigned long g_auto_mtx[16];
static int g_auto_ready = 0, g_auto_shutdown = 1, g_auto_worker = 0, g_auto_joinable = 0, g_auto_tid = 0;
static int g_auto_command = 0, g_auto_need_tick = 0, g_auto_abort = 0;
/* The player's phase as of the last tick (under g_auto_mtx): the worker does not give up while it was playing. */
static int g_auto_phase_seen = 0;
/* Work for the HMI thread besides the player (posted by hmi_post()). */
enum { JOB_CONNECT_AUTO = 1, JOB_VOICE = 2 /* only a tick: voice_tick() runs in every one */,
       JOB_CIC_HOME = 4 /* MFL button mapped to cic_home: switch to CIC Main Menu on HMI thread */,
       JOB_PREP = 8 /* the display start's steps that need nothing of the phone, during its handshake (display_prep) */,
       JOB_SRC_APP = 16 /* after the stock RADIO key: read which application HmiMain switched to (src_app_job) */,
       JOB_SRC_BACK = 32 /* page 410 shown again right after it: that application set again (src_back_job) */ };
static int g_hmi_jobs = 0;
static char g_auto_text[160];
static AutoPlayer g_auto_player;
static int auto_is_shutdown() {
    if (!g_auto_ready) return 1;
    pthread_mutex_lock(g_auto_mtx); int v = g_auto_shutdown; pthread_mutex_unlock(g_auto_mtx); return v;
}
static int auto_busy_control() {
    if (!g_auto_ready) return 0;
    pthread_mutex_lock(g_auto_mtx); int v = g_auto_worker; pthread_mutex_unlock(g_auto_mtx); return v;
}
static void auto_publish(const char* s) {
    pthread_mutex_lock(g_auto_mtx);
    int changed = !str_eq(g_auto_text, s);
    copy_str(g_auto_text, s, sizeof g_auto_text);
    pthread_mutex_unlock(g_auto_mtx);
    if (changed) clog(s);
}
static void auto_fail_control(const char* s) {
    pthread_mutex_lock(g_auto_mtx); g_auto_abort = 1; g_auto_need_tick = 0; g_auto_command = 0; g_hmi_jobs = 0; g_auto_phase_seen = AUTO_IDLE; pthread_mutex_unlock(g_auto_mtx);
    auto_publish(s);
}
static int auto_pending() {
    pthread_mutex_lock(g_iba_queue_mtx); int p = g_iba_pending; pthread_mutex_unlock(g_iba_queue_mtx); return p;
}

/* ======================= voice: audio connection 0x31 ======================= */
/* HALLAZGOS.md section 7 (AA contributors, E9x LCI C16A, car-tested with their own
 * module): the call that requests the media connection (0x08b9d308 on cm+0x6c8, release
 * 0x08b9d460 on cm+0x760) with id 0x31 connects the car's microphone to FACBMIC and
 * makes FABSDS audible. It displaces the media (music mutes; with their C4, requested
 * right after it at the picture start it made C4 fail, and C4 did not come back by
 * itself after the release). 0x80 is an entertainment source: it stays listed under
 * 0x31 and comes back by itself (voice_tick asks again only when it is gone). libcicplay does the audio (cicplay_voice_wanted: the phone has the
 * mic open or voice audio is playing; cicplay_voice_connection: 0x31 granted / gone).
 * Here, HMI thread only (auto_tick through the executor):
 *  - 0x31 is requested when libcicplay wants voice, or for CPL_VOICE_PTT_MS from a
 *    voice-key press sent as Siri (before the phone opens the mic), and the player is idle (picture
 *    hidden or never shown: calls and Siri go on in the background) or playing,
 *    never while it is starting or stopping, never while a media request is in
 *    flight; kept CPL_VOICE_HOLD_MS after the last "wanted"; refused -> retried
 *    CPL_VOICE_TRIES times, CPL_VOICE_RETRY_MS apart, per voice episode.
 *  - released when not wanted any more or when the session ended. A display start while
 *    it is held leaves 0x31 intact so active voice audio is not cut off: the picture comes
 *    at once and 0x80 is requested after 0x31 is released (audio_later). Prompts never need
 *    0x31: they play on FABNavi under 0x58 (prompt_tick).
 *  - after the release, if the picture is playing, 0x80 was ours when 0x31 came and
 *    is gone from the connection table with no other source listed, 0x80 is requested
 *    again (CPL_MEDIA_TRIES times).
 *  - the display stopping (MENU, PDC...) during voice keeps 0x31: the stop releases
 *    0x80 as usual, a refusal of that release is taken as released (iba_release_err).
 * An answer by handle that never comes is taken as granted / released after
 * CPL_VOICE_ACK_MS (the call itself returned success). */
enum { V_IDLE = 0, V_REQ, V_ON, V_REL, V_MEDIA };
enum { CONN_VOICE = 0x31 };
static struct {
    int st; unsigned handle; long since;   /* request in flight (V_REQ, V_REL, V_MEDIA) */
    long last_want; int tries; long retry_at;
    int media_displaced, media_tries; long media_retry_at;
    int begin_wait, logged_want;
} g_v;                                     /* .bss: zero = V_IDLE */
static volatile long g_v_ptt_at = 0;       /* mono_ms of the last voice-key press sent as Siri down; 0 none. Written by ptt_hook only */
static const char* volatile g_voice_note = "";
static int voice_lib() { return g_cp_voice_wanted && g_cp_voice_conn; }
static int voice_session() { return g_cp_polling && g_cp_busy && g_cp_busy(); }
static int voice_in_flight() { return g_v.st == V_REQ || g_v.st == V_REL || g_v.st == V_MEDIA; }
/* 0x80 is ours per the player's state (requested, granted, not released). */
static int media_held() { return g_iba.ready && g_iba.result[CPL_OP_AUDIO] == 1 && !g_iba.sent[CPL_OP_RELEASE]; }
static int voice_media_displaced() { return g_v.media_displaced; }
/* The player's own 0x80 release went through: nothing of it is left to bring back. */
static void voice_media_released() { g_v.media_displaced = 0; g_v.media_tries = 0; g_voice_note = ""; }
static void voice_granted() {
    g_v.st = V_ON; g_v.tries = 0; g_v.media_tries = 0; g_v.media_retry_at = 0; g_voice_note = "";
    if (media_held()) g_v.media_displaced = 1;
    g_cp_voice_conn(1);
    clog_val("voice: 0x31 granted, media 0x80 displaced", g_v.media_displaced);
}
static void voice_refused(long now) {
    g_v.st = V_IDLE; ++g_v.tries; g_v.retry_at = now + CPL_VOICE_RETRY_MS;
    clog_val("voice: 0x31 refused, attempt", g_v.tries);
    if (g_v.tries >= CPL_VOICE_TRIES) { g_voice_note = CPL_MSG_NOTE_MIC_REFUSED; clog("voice: 0x31 given up for this voice episode"); }
}
static void voice_media_failed(long now) {
    g_v.st = V_IDLE; ++g_v.media_tries; g_v.media_retry_at = now + CPL_MEDIA_RETRY_MS;
    clog_val("voice: media 0x80 not back, attempt", g_v.media_tries);
    if (g_v.media_tries >= CPL_MEDIA_TRIES) g_voice_note = CPL_MSG_NOTE_SOUND_LOST;
}
/* Sends one request through the audio connection proxy; 1 if the call accepted it. */
static int voice_issue(int st, int conn, long now) {
    const char* tag = st == V_REL ? "release audio 0x31" : conn == CONN_VOICE ? "request audio 0x31" : "request audio 0x80 again";
    if (!iba_before(tag)) return 0;
    unsigned h = iba_handle();
    typedef int (*Connection)(void*, unsigned short, unsigned short);
    int rc = st == V_REL ? ((Connection)iba_a(0x08b9d460UL))(iba_cm(0x760), (unsigned short)h, (unsigned short)conn)
                         : ((Connection)iba_a(0x08b9d308UL))(iba_cm(0x6c8), (unsigned short)h, (unsigned short)conn);
    clog_val(tag, rc);
    if (!rc) return 0;
    g_v.st = st; g_v.handle = h; g_v.since = now;
    return 1;
}
/* From the audio connection listeners (see iba_audio_ack): 1 if the answer was ours. */
static int voice_result(int release, unsigned h, int ok) {
    if (!voice_in_flight() || h != g_v.handle || release != (g_v.st == V_REL)) return 0;
    if (pthread_self() != g_iba_tid) { g_iba_suspended = 1; return 1; }
    long now = mono_ms();
    if (g_v.st == V_REQ) { if (ok) voice_granted(); else voice_refused(now); }
    else if (g_v.st == V_REL) { g_v.st = V_IDLE; clog_val("voice: 0x31 released, ok", ok); }
    else if (ok) {
        g_v.st = V_IDLE; g_v.media_displaced = 0; g_voice_note = ""; clog_media("back after voice", 1);
        g_ent_seen = 0; g_ent_gone_ms = 0; g_ent_other = 0;   /* listed again by the next table update */
    }
    else voice_media_failed(now);
    return 1;
}
static int prompt_in_flight();
/* A display start waits for an answer on its way; 0x31 itself does not hold it (audio_later), nor does 0x58. */
static int voice_blocks_begin() { return voice_in_flight() || prompt_in_flight(); }
/* HMI thread. A voice-key press sent to the phone as Siri: request 0x31 immediately from the press for
 * CPL_VOICE_PTT_MS rather than waiting for the phone to open the mic, overlapping the CIC's 0x31 grant latency with
 * Siri activation so FACBMIC is live before the user speaks. */
static int voice_ptt_wanted(long now) {
    long at = g_v_ptt_at;
    return at && (unsigned long)(now - at) < (unsigned long)CPL_VOICE_PTT_MS;
}
/* The executor worker has to keep ticking for the voice code. */
static int voice_needs_tick() {
    if (!voice_lib()) return 0;
    if (g_v.st != V_IDLE || g_v.begin_wait) return 1;
    if (voice_session() && (g_cp_voice_wanted() || voice_ptt_wanted(mono_ms()))) return 1;
    return g_v.media_displaced && g_auto_player.phase == AUTO_PLAYING && g_v.media_tries < CPL_MEDIA_TRIES;
}
static void voice_tick(void* app, long now) {
    if (!voice_lib()) return;
    int session = voice_session();
    int phone = session && g_cp_voice_wanted();
    int wanted = phone || (session && voice_ptt_wanted(now));
    if (wanted) g_v.last_want = now;
    int say = phone ? 1 : wanted ? 2 : 0;
    if (say != g_v.logged_want) { g_v.logged_want = say; clog_val("voice wanted (1 phone, 2 voice key only)", say); }
    if (voice_in_flight()) {
        if ((unsigned long)(now - g_v.since) <= (unsigned long)CPL_VOICE_ACK_MS) return;
        if (g_v.st == V_REQ) { clog("voice: no answer to 0x31, taken as granted"); voice_granted(); }
        else if (g_v.st == V_REL) { clog("voice: no answer to the 0x31 release, taken as released"); g_v.st = V_IDLE; }
        else { clog("voice: no answer to audio 0x80 again"); voice_media_failed(now); }
        return;
    }
    /* Voice before the picture was ever shown: the check registers the listeners. */
    if (wanted && !g_iba_checked) iba_check(app);
    /* One request at a time through the proxy: the player's, the prompts' (0x58) and ours. */
    if (!g_iba.ready || g_iba_suspended || g_iba.pending() || prompt_in_flight()) return;
    int phase = g_auto_player.phase;
    if (g_v.st == V_ON) {
        int hold = session && (unsigned long)(now - g_v.last_want) < (unsigned long)CPL_VOICE_HOLD_MS;
        if (hold) return;
        clog(!session ? "voice: session ended -> release 0x31" : "voice: done -> release 0x31");
        g_cp_voice_conn(0);
        if (!voice_issue(V_REL, CONN_VOICE, now)) { clog("voice: 0x31 release not sent"); g_v.st = V_IDLE; }
        return;
    }
    if (g_iba.audio_later && session && !wanted && !g_iba.stopping) { g_iba.audio_later = 0; clog("voice: 0x31 is free -> audio 0x80 for the running display"); }
    if (!wanted) { g_v.tries = 0; g_v.retry_at = 0; if (g_v.media_tries < CPL_MEDIA_TRIES) g_voice_note = ""; }
    if (wanted && !g_v.begin_wait && (phase == AUTO_IDLE || phase == AUTO_PLAYING) &&
        g_v.tries < CPL_VOICE_TRIES && (long)(now - g_v.retry_at) >= 0) {
        if (!voice_issue(V_REQ, CONN_VOICE, now)) voice_refused(now);
        return;
    }
    if (!wanted && g_v.media_displaced && phase == AUTO_PLAYING && !g_iba.stopping && media_held() &&
        g_v.media_tries < CPL_MEDIA_TRIES && (long)(now - g_v.media_retry_at) >= 0) {
        /* An entertainment source stays listed under 0x31 (as 0xbe did) and comes back by itself; one that is gone
           while another is listed was replaced by the driver: not taken back (bg_tick ends the display). */
        int in = ent_listed();
        if (in == 1) { g_v.media_displaced = 0; clog("voice: 0x80 still listed after 0x31, not asked for again"); return; }
        if (in < 0) return;   /* not readable now: next tick */
        if (ent_other_listed() == 1) { g_v.media_displaced = 0; clog("voice: another source was picked meanwhile"); return; }
        clog_media("asked for again after voice, attempt", g_v.media_tries + 1);
        if (!voice_issue(V_MEDIA, CONN_ENT, now)) voice_media_failed(now);
    }
}
/* ======================= prompts: audio connection 0x58 ======================= */
/* CarPlay's prompts (stream 101: turn-by-turn, alerts) play on FABNavi, BMW's navigation voice output, under connection
 * 0x58. Second's connection table (0x09884724): 0x58 = eSRC_NAV_AUTO, source 52.00.1, sink 22.01.4, interrupt. Root plays
 * it on DSP sink 4 (NAV1), apart from the music on sink 2 and speech (0x31, SDSO) on sink 5, with the cross action
 * NAVI_AUTO over AUX_IN = 1 (both stay active): the DSP sums them, and calcEntVolume turns the music down to the NAV
 * volume minus its delta while it plays. Second's gate (canConnIDBeBuiltUp) counts a source without a device plugin as
 * ready, as for 0x31. Hardware mixing on FABNavi keeps the music queue in the DSP deep so transient SH4 stalls do not
 * cause audio gaps.
 * HMI thread only (auto_tick), as voice_tick:
 *  - 0x58 is requested while libcicplay has a prompt queued or playing (cicplay_prompt_wanted), in any phase of the
 *    player, never while another request (the player's, 0x31's) is in flight; kept CPL_PROMPT_HOLD_MS after the last
 *    "wanted"; refused -> retried CPL_PROMPT_TRIES times, CPL_PROMPT_RETRY_MS apart, per prompt.
 *  - released when not wanted any more or when the session ended.
 *  - 0x80 stays ours under it (cross action 1, read): nothing is asked for again after it.
 * An answer by handle that never comes is taken as granted / released after CPL_VOICE_ACK_MS. */
enum { P_IDLE = 0, P_REQ, P_ON, P_REL };
enum { CONN_PROMPT = 0x58 };
static struct {
    int st; unsigned handle; long since;   /* request in flight (P_REQ, P_REL) */
    long last_want; int tries; long retry_at; int logged_want;
} g_p;                                     /* .bss: zero = P_IDLE */
static int prompt_lib() { return g_cp_prompt_wanted && g_cp_prompt_conn; }
static int prompt_in_flight() { return g_p.st == P_REQ || g_p.st == P_REL; }
static int prompt_issue(int st, long now) {
    const char* tag = st == P_REL ? "release audio 0x58" : "request audio 0x58";
    if (!iba_before(tag)) return 0;
    unsigned h = iba_handle();
    typedef int (*Connection)(void*, unsigned short, unsigned short);
    int rc = st == P_REL ? ((Connection)iba_a(0x08b9d460UL))(iba_cm(0x760), (unsigned short)h, CONN_PROMPT)
                         : ((Connection)iba_a(0x08b9d308UL))(iba_cm(0x6c8), (unsigned short)h, CONN_PROMPT);
    clog_val(tag, rc);
    if (!rc) return 0;
    g_p.st = st; g_p.handle = h; g_p.since = now;
    return 1;
}
static void prompt_granted() {
    g_p.st = P_ON; g_p.tries = 0;
    g_cp_prompt_conn(1);
    clog("prompts: 0x58 granted (FABNavi, the CIC mixes it over the music)");
}
static void prompt_refused(long now) {
    g_p.st = P_IDLE; ++g_p.tries; g_p.retry_at = now + CPL_PROMPT_RETRY_MS;
    clog_val("prompts: 0x58 refused, attempt", g_p.tries);
    if (g_p.tries >= CPL_PROMPT_TRIES) clog("prompts: 0x58 given up for this prompt (it expires unheard)");
}
/* From the audio connection listeners (see iba_audio_ack): 1 if the answer was ours. */
static int prompt_result(int release, unsigned h, int ok) {
    if (!prompt_in_flight() || h != g_p.handle || release != (g_p.st == P_REL)) return 0;
    if (pthread_self() != g_iba_tid) { g_iba_suspended = 1; return 1; }
    if (g_p.st == P_REQ) { if (ok) prompt_granted(); else prompt_refused(mono_ms()); }
    else { g_p.st = P_IDLE; clog_val("prompts: 0x58 released, ok", ok); }
    return 1;
}
/* The executor worker has to keep ticking for the prompts. */
static int prompt_needs_tick() {
    if (!prompt_lib()) return 0;
    if (g_p.st != P_IDLE) return 1;
    return voice_session() && g_cp_prompt_wanted();
}
static void prompt_tick(void* app, long now) {
    if (!prompt_lib()) return;
    int session = voice_session();
    int wanted = session && g_cp_prompt_wanted();
    if (wanted) g_p.last_want = now;
    if (wanted != g_p.logged_want) { g_p.logged_want = wanted; clog_val("prompt wanted", wanted); }
    if (prompt_in_flight()) {
        if ((unsigned long)(now - g_p.since) <= (unsigned long)CPL_VOICE_ACK_MS) return;
        if (g_p.st == P_REQ) { clog("prompts: no answer to 0x58, taken as granted"); prompt_granted(); }
        else { clog("prompts: no answer to the 0x58 release, taken as released"); g_p.st = P_IDLE; }
        return;
    }
    /* A prompt before the picture was ever shown: the check registers the listeners. */
    if (wanted && !g_iba_checked) iba_check(app);
    if (!g_iba.ready || g_iba_suspended || g_iba.pending() || voice_in_flight()) return;
    if (g_p.st == P_ON) {
        if (session && (unsigned long)(now - g_p.last_want) < (unsigned long)CPL_PROMPT_HOLD_MS) return;
        clog(!session ? "prompts: session ended -> release 0x58" : "prompts: done -> release 0x58");
        g_cp_prompt_conn(0);
        if (!prompt_issue(P_REL, now)) { clog("prompts: 0x58 release not sent"); g_p.st = P_IDLE; }
        return;
    }
    if (!wanted) { g_p.tries = 0; g_p.retry_at = 0; return; }
    if (g_p.tries < CPL_PROMPT_TRIES && (long)(now - g_p.retry_at) >= 0 && !prompt_issue(P_REQ, now)) prompt_refused(now);
}
/* ======================= background audio ======================= */
/* MENU (any focus loss) hides only the picture (HMI list and menu layer back) while 0x80 is ours and listed: the RGB
 * route, 0x80 and cicaalive stay, and the sound goes on, until another audio source is picked (0x80 gone from the
 * connection table: bg_tick ends the display) or the session ends. Without that (0x80 not listed yet or gone) MENU stops
 * the display. */
static int bg_audio_ok() { return media_held() && g_ent_seen && !ent_taken(); }
/* HMI thread, player playing: picture off, everything else kept. */
static int disp_hide() {
    if (!g_iba_layer || !g_iba_mgr || g_disp_hidden) return 0;
    if (!iba_before("hide picture, audio kept")) return 0;
    rgb_hide();
    g_disp_hidden = 1; g_cam_left = 0;
    g_live_disp = 0;
    tilt_release("picture hidden");
    tui_keys_release("picture hidden");
    clog("display hidden: route, 0x80 and cicaalive kept (background audio)");
    return 1;
}
/* HMI thread: picture back (as the show step, without asking for anything new). */
static int disp_show(void* app, long now) {
    if (!g_disp_hidden) return 1;
    if (show_refused_over()) return 1;   /* stays hidden: nothing more to show */
    if (!iba_before("show picture again")) return 0;
    /* Shown again before the take: from the take on, libcicplay's flip thread asks l1_auto every 20 ms, and "hidden"
       there gives the screen back at once (the camera guard then took it up again a second later). */
    g_disp_hidden = 0;
    g_live_disp = 1; g_live_disp_ms = now;
    /* The RGB route went on (the flip thread kept flipping while hidden): its list again at
       once, or at its first picture (rgb_tick, which also ends the display if it fails). */
    if (g_rgb_active && g_rgb_last == CPL_RGBST_SHOWING) rgb_show();
    src_away_clear();
    clog("display ON again (from background audio)");
    cam_event(app, EVENT_OPEN_CP);
    return 1;
}
struct NativeBackend {
    void* app;
    explicit NativeBackend(void* a) : app(a) {}
    CplState& state() { return g_iba; }
    bool held() { return g_dsp_pid || g_iba_layer || g_iba.owns_resources() || g_iba.pending(); }
    bool busy() { return held() || g_iba_suspended; }
    bool unlimited() { return true; }
    bool preflight(int) {
        if (!file_exists(CPL_LIVE)) { clog("install: " CPL_LIVE " missing"); message(CPL_MSG_LIVE_MISSING); return false; }
        if (foreign_live()) { message(CPL_MSG_LIVE_OTHER); return false; }
        const char* why = rgb_missing();
        if (why) { message(why); return false; }
        if (g_ent_stray && ent_listed() == 1) {   /* connected after all: a Build would change nothing, its input would stay */
            typedef int (*Connection)(void*, unsigned short, unsigned short);
            unsigned h = iba_handle();
            if (iba_before("release a late 0x80")) clog_val("late 0x80 released, rc", ((Connection)iba_a(0x08b9d460UL))(iba_cm(0x760), (unsigned short)h, CONN_ENT));
            message(CPL_MSG_SOURCE_LATE); return false;
        }
        g_ent_stray = 0;
        g_ent_seen = 0; g_ent_gone_ms = 0; g_ent_other = 0;
        /* CarPlay's sound is 0x80 on the DRA300's decoder 3, the only path. A failed decoder 3 does not stop the start
           (the page says so, the picture goes on: aux_ensure); a failed auxsrc does (AuxIn would play the analog socket). */
        if (!iba_check(app)) { message(last_message()); return false; }
        hsct_subscribe(1);
        int disc = g_ent_conns_n ? hsct_has(kDiscConns, sizeof kDiscConns / sizeof kDiscConns[0], 0) : -1;
        if (disc < 0) { message(CPL_MSG_SOURCE_NOT_POSSIBLE); return false; }
        if (disc) { message(CPL_MSG_DISC_PLAYING); return false; }
        /* Listed although ent_clear() released it: a Build would change nothing (already in the table), its input would stay. */
        if (ent_listed() == 1) { message(CPL_MSG_SOURCE_IN_USE); return false; }
        if (g_aux <= 0) {
            message(g_aux ? CPL_MSG_INPUT_FAILED : CPL_MSG_INPUT_NOT_READY);
            return false;
        }
        hsct_log("display start, entertainment source");
        clog("audio: DRA300 decoder 3 over 0x80 (AuxIn DEC2), prompts on FABNavi under 0x58");
        return true;
    }
    void select(int) {}
    void prepare() { iba_check(app); }
    bool restart() { iba_restart(); return g_iba.untouched() != 0; }
    /* One audio connection request at a time: a voice request in flight holds the player's next step. */
    void step(int stopping, long) { if (!voice_in_flight() && !prompt_in_flight()) iba_do(app, stopping); }
    const char* last_message() { return g_iba_msg[0] ? g_iba_msg : CPL_MSG_OPERATION_FAILED; }
    void message(const char* s) {
        /* CarPlay video on screen -> open our TerminalUI page (iDrive keys come to us).
           HMI thread: message() is only called from auto_tick(). */
        if (str_eq(s, CPL_MSG_PLAYER_STARTED)) {
            g_live_disp = 1; g_live_disp_ms = mono_ms();
            src_away_clear();
            clog("display ON");
            cam_event(app, EVENT_OPEN_CP);
        } else if (g_live_disp && (str_eq(s, CPL_MSG_PLAYER_STOPPED) || str_eq(s, CPL_MSG_PLAYER_ERROR) || str_eq(s, CPL_MSG_PLAYER_STOPPING))) {
            g_live_disp = 0; clog("display OFF");
            tilt_release("display off");
            tui_keys_release("display off");
            if (g_live_user) cam_event(app, EVENT_MAIN);
        }
        auto_publish(s);
    }
    int helper_status() {
        if (!g_dsp_pid) return 2;
        int st = 0; int r = waitpid(g_dsp_pid, &st, WNOHANG); int error = r < 0 ? errno : 0;
        if (r == 0) return 0;
        if (r < 0 && error != ECHILD) return 0;
        g_dsp_pid = 0; clog_val("cicaalive exit", st);
        return r < 0 || st != 0 ? 2 : 1;
    }
};
/* HMI thread, every executor tick while the player runs (background audio). */
static int g_show_pending = 0;   /* show asked (command 1 / 6) */
/* The state machine keeps an unanswered or refused request indefinitely, and while it holds audio Connect is refused.
 * Every wait is bounded and resolved here on the HMI thread,
 * before the player's tick, so before its 10 s expiry and before it sees a refused release as the end of the close.
 *  - request, 8 s: listed -> taken as granted; else taken back (Remove, its answer is nobody's) and counted as refused;
 *  - release, refused or 5 s without an answer: not listed any more -> released; else sent again, REL_TRIES times;
 *    then dropped. A connection that is still up after that does no harm to the next start: 0x80 is released first or
 *    the start is refused with a text (ent_clear, preflight). */
enum { REL_TRIES = 2, REL_WAIT_MS = 5000 };
static int g_rel_tries = 0;
static int media_listed() { return ent_listed(); }
static void media_unanswered(long now) {
    if (!g_iba.ready || pthread_self() != g_iba_tid) return;
    typedef int (*Connection)(void*, unsigned short, unsigned short);
    if (g_iba.sent[CPL_OP_AUDIO] && !g_iba.result[CPL_OP_AUDIO] && (unsigned long)(now - g_iba.issued_at[CPL_OP_AUDIO]) > 8000UL) {
        int in = media_listed();
        clog_media("no answer in 8 s, listed (1 taken as granted, else as refused)", in);
        if (in == 1) { iba_event(CPL_OP_AUDIO, g_iba.handles[CPL_OP_AUDIO], 1); return; }
        unsigned h = iba_handle(); g_ent_stray = 1;
        if (iba_before("take back the media audio"))
            clog_media("taken back, rc", ((Connection)iba_a(0x08b9d460UL))(iba_cm(0x760), (unsigned short)h, CONN_ENT));
        if (iba_event(CPL_OP_AUDIO, g_iba.handles[CPL_OP_AUDIO], 0))
            g_iba_msg = CPL_MSG_SOURCE_NO_ANSWER;
    }
    if (!g_iba.sent[CPL_OP_RELEASE]) { g_rel_tries = 0; return; }
    if (g_iba.result[CPL_OP_RELEASE] == 1) return;
    int refused = g_iba.result[CPL_OP_RELEASE] == -1;
    int late = (unsigned long)(now - g_iba.issued_at[CPL_OP_RELEASE]) > (unsigned long)REL_WAIT_MS;
    if (!refused && !late && !g_rel_tries) return;
    if (media_listed() == 0) {
        clog_media(refused ? "release refused, not listed any more: released" : "release not answered, not listed any more: released", 1);
        g_iba.release_drop(); voice_media_released(); return;
    }
    if (g_auto_player.phase != AUTO_STOPPING || (!refused && !late) || voice_in_flight() || prompt_in_flight()) return;
    if (g_rel_tries < REL_TRIES) {
        ++g_rel_tries;
        clog_media(refused ? "release refused, sent again, attempt" : "release not answered, sent again, attempt", g_rel_tries);
        unsigned h = iba_handle();
        if (!iba_before("release audio again")) return;
        g_iba.release_again(h, now);
        clog_media("release requested, rc", ((Connection)iba_a(0x08b9d460UL))(iba_cm(0x760), (unsigned short)h, CONN_ENT));
        return;
    }
    clog_media("release given up (the CIC does not confirm it); listed", media_listed());
    g_iba.release_drop(); voice_media_released();
}
/* Something of the last display is still held. Why Connect is refused then: the log line and the status text. */
static int close_left() { return g_dsp_pid || g_iba_layer || g_iba.owns_resources() || g_iba.pending() || g_auto_player.active(); }
static const char* close_left_text() {
    if (g_dsp_pid && g_iba.stopping && !g_iba_layer) return CPL_MSG_CLOSING_LIVE;
    if (g_iba.sent[CPL_OP_RELEASE]) return CPL_MSG_CLOSING_AUDIO;
    return CPL_MSG_CLOSING;
}
static int auto_request(int);
/* HMI thread, Connect or Disconnect with no session running: the close goes on, or is tried again if it had ended without
 * success (phase blocked), its worker had gone, or its stop request was lost. 1 if something was left to close. */
static int close_retry(void* app) {
    if (!close_left()) return 0;
    clog_val("close left over: player phase (0 idle, 1 starting, 2 playing, 3 stopping, 4 blocked)", g_auto_player.phase);
    clog_val("close left over: cicaalive pid", g_dsp_pid);
    clog_val("close left over: picture", g_iba_layer);
    clog_val("close left over: audio request sent/answer", g_iba.sent[CPL_OP_AUDIO] * 10 + g_iba.result[CPL_OP_AUDIO]);
    clog_val("close left over: audio release sent/answer", g_iba.sent[CPL_OP_RELEASE] * 10 + g_iba.result[CPL_OP_RELEASE]);
    clog_val("close left over: voice connection state", g_v.st);
    clog_val("close left over: callback off the HMI thread", g_iba_suspended);
    hsct_log("close left over");
    /* An answer that came on another thread was not taken; media_unanswered ends the wait for it. */
    g_iba_suspended = 0;
    if (g_auto_player.phase == AUTO_BLOCKED) g_rel_tries = 0;
    clog_val("close left over: tried again, worker", auto_request(4));
    ui(app, MODEL_STATUS, close_left_text());
    return 1;
}
/* Entertainment source (0x80), hidden or shown: another source picked -> 1. Another one listed instead for two ticks,
 * or ours gone for 3 s; not while 0x31 is in use or our source still has to come back after it. */
static int ent_lost(long now) {
    int in = ent_listed();
    if (in == 1) { if (!g_ent_seen) clog("0x80 listed in the connection table"); g_ent_seen = 1; }
    if (in != 0 || !g_ent_seen || g_v.st != V_IDLE || (g_v.media_displaced && g_v.media_tries < CPL_MEDIA_TRIES)) {
        g_ent_gone_ms = 0; g_ent_other = 0; return 0;
    }
    if (!g_ent_gone_ms) { g_ent_gone_ms = now; clog("0x80 is not in the connection table any more"); }
    if (ent_other_listed() == 1) ++g_ent_other; else g_ent_other = 0;
    return g_ent_other >= 2 || (unsigned long)(now - g_ent_gone_ms) > 3000UL;
}
/* A CIC that is about to sleep and woken again within seconds calls its shutdown off. 0x80 then stays in the connection
 * table (0x080/1 with mute 0x12 listed, a little later 0x080/0), but the head unit has dropped AUX as its source: the
 * picture comes back, the sound does not, and Connect only shows the running display again. Seen here, 0x80 is released
 * once the table has been quiet for CPL_RENEW_MS (the CIC's entertainment side is up again) and the picture is up; its
 * request goes through voice_tick's "0x80 again" step, with its retries. */
enum { CPL_RENEW_MS = 6000, CPL_RENEW_REL_MS = 5000 };
enum { R_IDLE = 0, R_SEEN, R_REL };
static struct { int st; long at; } g_renew;      /* .bss: zero = R_IDLE */
static int mute_listed() { static const unsigned short kMute[] = {HSCT_CONN_MUTE}; return hsct_has(kMute, 1, 0); }
static int ent_state(unsigned* state) { static const unsigned short kMine[] = {CONN_ENT}; return hsct_has(kMine, 1, 0, state); }
/* HMI thread, from the table's listener: the two states last too short for the tick. */
static void ent_renew_seen() {
    unsigned state = 0;
    if (g_auto_player.phase != AUTO_PLAYING || g_renew.st == R_REL) return;
    if (g_renew.st == R_IDLE && ent_state(&state) == 1 && state && mute_listed() == 1) {
        g_renew.st = R_SEEN; clog("the CIC was about to sleep: 0x80 will be renewed");
    }
    if (g_renew.st == R_SEEN) g_renew.at = mono_ms();
}
static int ent_renew_ready() {
    unsigned state = 1;
    return g_iba.ready && !g_iba.stopping && !g_iba_suspended && !g_iba.pending() && media_held() && g_v.st == V_IDLE &&
           !g_v.media_displaced && !g_v.begin_wait && !prompt_in_flight() && ent_state(&state) == 1 && !state &&
           mute_listed() == 0;
}
/* HMI thread, before voice_tick. */
static void ent_renew_tick(long now) {
    if (g_auto_player.phase != AUTO_PLAYING) { g_renew.st = R_IDLE; return; }
    unsigned long ms = (unsigned long)(now - g_renew.at);
    if (g_renew.st == R_SEEN && !g_disp_hidden && ms > (unsigned long)CPL_RENEW_MS && ent_renew_ready()) {
        typedef int (*Connection)(void*, unsigned short, unsigned short);
        g_renew.st = R_IDLE;
        if (!iba_before("release 0x80 to renew it")) return;
        unsigned h = iba_handle();
        int rc = ((Connection)iba_a(0x08b9d460UL))(iba_cm(0x760), (unsigned short)h, CONN_ENT);
        clog_val("0x80 released to renew it, rc", rc);
        if (rc) { g_renew.st = R_REL; g_renew.at = now; }
    } else if (g_renew.st == R_REL) {
        if (ent_listed() == 0) {
            g_renew.st = R_IDLE;
            g_v.media_displaced = 1; g_v.media_tries = 0; g_v.media_retry_at = now;   /* voice_tick asks for it */
        } else if (ms > (unsigned long)CPL_RENEW_REL_MS) { g_renew.st = R_IDLE; clog("0x80 still listed after its release: left as it is"); }
    }
}
static void bg_tick(void* app, NativeBackend& b, long now) {
    if (g_auto_player.phase == AUTO_STARTING && ent_listed() == 1) g_ent_seen = 1;
    if (g_auto_player.phase != AUTO_PLAYING) { g_show_pending = 0; return; }
    if (ent_lost(now)) {
        clog("another audio source picked in the CIC -> close CarPlay's display and audio");
        /* Picked while CarPlay was off screen: the user went to it, HmiMain's page 410 showing again is no return. */
        if (g_disp_hidden || !g_live_user) src_away_mark("the user stays with the other source (page 410 or focus back in the next seconds is not a return)");
        g_show_pending = 0; g_auto_player.stop(b, now); return;
    }
    if (!g_disp_hidden) g_show_pending = 0;
    else if (g_show_pending && disp_show(app, now)) g_show_pending = 0;
}
/* HMI thread: a 0x80 in the connection table that is not ours released (its answer is nobody's). 0 if not sent. */
static int ent_release_foreign(const char* why) {
    typedef int (*Connection)(void*, unsigned short, unsigned short);
    unsigned h = iba_handle();
    hsct_log(why);
    if (!iba_before("release a 0x80 that is not ours")) return 0;
    clog_val("0x80 already up: released first, rc", ((Connection)iba_a(0x08b9d460UL))(iba_cm(0x760), (unsigned short)h, CONN_ENT));
    return 1;
}
/* HMI thread, before a display start over 0x80: the CIC brings its last source back at boot, so 0x80 can be up already, built
 * before its input was set. Released first; 1 = the start waits, at most 5 s. Not while another cicaalive (Android Auto)
 * runs: the 0x80 may be its own, and the start is refused then anyway (preflight). */
static long g_ent_clear_ms = 0;
static int ent_clear(void* app, long now) {
    if (g_aux <= 0 || g_auto_player.active() || foreign_live() || !iba_check(app)) { g_ent_clear_ms = 0; return 0; }
    hsct_subscribe(1);
    if (ent_listed() != 1) { g_ent_clear_ms = 0; return 0; }
    if (!g_ent_clear_ms) {
        if (!ent_release_foreign("0x80 listed before the start")) return 0;
        g_ent_clear_ms = now ? now : 1; return 1;
    }
    if ((unsigned long)(now - g_ent_clear_ms) <= 5000UL) return 1;
    clog("0x80 still listed 5 s after its release"); g_ent_clear_ms = 0;
    return 0;
}
/* HMI thread, while the phone's handshake runs (JOB_PREP: the poll thread posts it once per session when auxsrc has set
 * 0x80's input and the phone's video is not ready yet). The display start's steps that need nothing of the phone are done
 * here, so that the start after the phone's first video does not wait for them: HmiMain's firmware check, the audio
 * listeners and the connection table (iba_check, kept for the plugin's life), and a 0x80 that the CIC brought back at
 * boot released (ent_clear finds it gone at the start). The display start runs all of it again; done here, it finds
 * nothing left to do.
 * Kept for the start, because the user sees or hears them: 0x80 is not asked for (it would take the car's audio from the
 * radio before CarPlay can play, and a failed handshake would leave the car without its source), no cicaalive (it takes
 * the DSP that the CIC's own disc video uses), no L1 surfaces and no page.
 * Nothing is held: a handshake that fails, a Disconnect or an unplug leaves nothing to undo (a released 0x80 of the
 * CIC's stays released, as after any display start). Skipped after Disconnect, while the user is away from CarPlay, a
 * display runs or closes, a voice request is on its way (the start waits for it too), or another cicaalive (Android
 * Auto) runs. */
static void display_prep(void* app) {
    if (!g_cp_polling || g_bye || !g_live_user || g_auto_player.active() || close_left() || g_aux <= 0 || voice_blocks_begin()) {
        clog("display prep: skipped (no session, Disconnect pressed, user away, a display running or closing, auxsrc not done, or a voice request)");
        return;
    }
    if (foreign_live()) { clog("display prep: skipped (another cicaalive runs)"); return; }
    int ok = iba_check(app);
    hsct_subscribe(1);
    int listed = ok ? ent_listed() : -1;
    if (listed == 1) ent_release_foreign("0x80 listed at the display prep");
    clog_val("display prep: firmware check and listeners ok", ok);
    clog_val("display prep: 0x80 listed (1 released now, 0 not, -1 table not readable)", listed);
}
/* HMI thread: a display start. While 0x31 is ours the picture comes first and 0x80 after the release (voice_tick). */
static void display_begin(NativeBackend& b, long now) {
    if (!g_auto_player.begin(b, 0, now)) return;
    if (g_v.st != V_ON) return;
    g_iba.audio_later = 1; clog("display start while 0x31 is in use: picture first, audio 0x80 after it");
}
static int do_connect(void* app, int automatic);
static void close_shown(void* app);
static void src_app_job();
static void src_back_job();
static int tui_go_cic_home(const char* why = "option -> CIC Home");
/* HMI thread: phone sent requestUI (user selected the CarPlay OEM exit icon).
 * Hide the picture right away (keeping background audio if 0x80 is ours, else stopping)
 * and jump to CIC Home (or CarPlay page 20 if appmgr is unavailable). */
static void handle_phone_request_ui(void* app, NativeBackend& b, long now) {
    if (!g_cp_take_request_ui || !g_cp_take_request_ui()) return;
    if (g_cam || !g_live_disp || !g_live_user) {
        clog("phone requestUI ignored (CarPlay not on screen)");
        return;
    }
    int phase = g_auto_player.phase;
    g_show_pending = 0;
    if (phase == AUTO_PLAYING && bg_audio_ok() && (g_disp_hidden || disp_hide())) {}
    else if (phase == AUTO_STARTING || phase == AUTO_PLAYING) {
        clog(bg_audio_ok() ? "phone requestUI: picture could not be hidden -> stop display"
                           : "phone requestUI: no audio source of our own -> stop display");
        g_v.begin_wait = 0; g_auto_player.stop(b, now);
    }
    if (!tui_go_cic_home("requestUI -> CIC Home")) {
        tilt_release("requestUI -> main page");
        tui_keys_release("requestUI -> main page");
        g_live_user = 0; g_focus_left = 1;
        clog("phone requestUI -> CarPlay main page (CIC Home unavailable)");
        cam_event(app, EVENT_MAIN);
    }
}
static void auto_tick(void* app) {
    pthread_mutex_lock(g_auto_mtx);
    int command = g_auto_command; g_auto_command = 0; int abort = g_auto_abort;
    int jobs = g_hmi_jobs; g_hmi_jobs = 0;
    pthread_mutex_unlock(g_auto_mtx);
    if (jobs & JOB_CONNECT_AUTO) do_connect(app, 1);
    if ((jobs & JOB_CIC_HOME) && g_live_disp && !g_cam) tui_go_cic_home("mfl -> CIC Home");
    if (jobs & JOB_SRC_APP) src_app_job();
    if (jobs & JOB_SRC_BACK) src_back_job();
    NativeBackend b(app); long now = mono_ms();
    /* The worker gave up waiting for this job, but it runs now: perform a normal close (hide, reap, release) with a
       worker again so cicaalive and audio are not left held. */
    if (abort) {
        tilt_release("executor abort");
        tui_keys_release("executor abort");
        if (close_left() && auto_request(4)) {
            clog("executor job ran after the give-up -> close");
            g_v.begin_wait = 0; g_auto_player.fail(b, CPL_MSG_CIC_SLOW, now);
        } else if (close_left()) { g_auto_player.phase = AUTO_BLOCKED; auto_publish(CPL_MSG_CIC_NOT_RESPONDING_RETRY); }
    }
    else {
        /* A display start waits for the answer to a voice request on its way and
           until a close still running has finished; one while starting or playing is
           a duplicate. */
        int phase = g_auto_player.phase;
        /* The session is over (Disconnect pressed, or it ended) when this job runs, maybe seconds after the poll thread
           asked: its start (1), show (6) or hide (5) is not done, nor a start that waits; a display still starting or
           playing stops now, the stop (4) the poll thread asks for once it sees the end. A tick without any of them goes
           on as before; should it come to show the picture, the show stops the display instead (show_refused_over). */
        const char* over = command == 4 ? 0 : session_over();
        if (over && (command || g_v.begin_wait)) {
            int running = phase == AUTO_STARTING || phase == AUTO_PLAYING;
            clog_over(over, running ? "stop display, nothing shown" : "nothing started or shown", command);
            g_v.begin_wait = 0; g_show_pending = 0;
            command = running ? 4 : 0;
        }
        /* A display start in the same tick does the same steps itself. */
        if ((jobs & JOB_PREP) && command != 1 && !over) display_prep(app);
        /* 5 = user left (hide, else stop), 6 = user back (show): background audio */
        if ((command == 1 || command == 6) && g_disp_hidden) g_show_pending = 1;
        if (command == 6 || (command == 1 && (phase == AUTO_STARTING || phase == AUTO_PLAYING))) {}
        else if (command == 5) {
            g_show_pending = 0;
            if (phase == AUTO_PLAYING && bg_audio_ok() && (g_disp_hidden || disp_hide())) {}
            else if (phase == AUTO_STARTING || phase == AUTO_PLAYING) {
                clog(bg_audio_ok() ? "leave: picture could not be hidden -> stop display" : "leave: no audio source of our own -> stop display");
                g_v.begin_wait = 0; g_auto_player.stop(b, now);
            } else g_disp_closed = 1;   /* nothing running: the poll thread goes idle */
        }
        else if (command == 1 && (voice_blocks_begin() || phase == AUTO_STOPPING)) {
            if (!g_v.begin_wait) clog(voice_blocks_begin() ? "display start waits for the CIC's answer to a voice request" : "display start waits for the close");
            g_v.begin_wait = 1;
        } else if (command == 1) { g_v.begin_wait = ent_clear(app, now); if (!g_v.begin_wait) display_begin(b, now); }
        else if (command == 4) { g_v.begin_wait = 0; g_auto_player.stop(b, now); }
        else if (g_v.begin_wait && !voice_blocks_begin() && phase != AUTO_STOPPING) {
            g_v.begin_wait = g_cp_polling && g_live_user && ent_clear(app, now);
            if (!g_v.begin_wait && g_cp_polling && g_live_user) display_begin(b, now);
        }
        if (command != 4) handle_phone_request_ui(app, b, now);
        media_unanswered(now);
        g_auto_player.tick(b, now);
        ent_renew_tick(now);
        voice_tick(app, now);
        prompt_tick(app, now);
        bg_tick(app, b, now);
    }
    {   /* player ended: tell the poll thread */
        static int s_prev = AUTO_IDLE;
        int ph = g_auto_player.phase;
        if ((s_prev == AUTO_STARTING || s_prev == AUTO_PLAYING || s_prev == AUTO_STOPPING) && !g_auto_player.active()) {
            g_disp_closed = 1; g_disp_hidden = 0; g_show_pending = 0;
            if (!g_cp_polling) close_shown(app);   /* the session's thread, which shows the status, has ended */
        }
        s_prev = ph;
    }
    route_set((g_auto_player.phase == AUTO_STARTING || g_auto_player.phase == AUTO_PLAYING) &&
              (g_iba.sent[CPL_OP_AUDIO] || g_iba.audio_later || g_iba.sent[CPL_OP_SHOW]) && !g_iba.stopping && !g_iba.failed);
    /* The player ended without the hide step (executor failure, close timed out): the RGB
       route stops too and the HMI gets its screen back. */
    if (g_rgb_active && !g_auto_player.active()) { rgb_end("RGB: player ended -> enable 0"); rgb_hide(); }
    /* During a close the route is not polled: the unregister (a poll) comes last, after
       cicaalive ended and 0x80 is released. */
    cam_tick();   /* once per tick, before anything of ours is shown; also while closing */
    if (g_auto_player.phase == AUTO_STOPPING) g_rgb_pending_ms = mono_ms();
    else {
        const char* why = rgb_tick();
        if (why) { clog("RGB: display stopped, no picture:"); clog(why); g_auto_player.fail(b, why, mono_ms()); }
    }
    /* A show of this tick found the session over (rgb_show, disp_show): nothing shown, the display stops. */
    if (g_over_stop) {
        g_over_stop = 0;
        if (g_auto_player.phase == AUTO_STARTING || g_auto_player.phase == AUTO_PLAYING) { g_v.begin_wait = 0; g_auto_player.stop(b, mono_ms()); }
    }
    if (!g_cam) menu_hold(mono_ms());
    int voice = !abort && (voice_needs_tick() || prompt_needs_tick());
    pthread_mutex_lock(g_auto_mtx);
    g_auto_need_tick = !g_auto_abort && (g_auto_player.active() || voice || g_v.begin_wait || g_rgb_pending);
    g_auto_phase_seen = g_auto_player.phase;
    pthread_mutex_unlock(g_auto_mtx);
}
/* A job of ours not run for 15 s: give up (status text, the late job closes: auto_tick), except while the player was
 * playing at the last tick. While playing, nothing waits on the tick: the route, cicaalive and the audio run without
 * the HMI thread, and a late tick under heavy SH4 load is harmless (the player has no request in flight while playing;
 * a voice request's own timeouts are the same either way). A Disconnect, MENU or session stop in the meantime waits in
 * g_auto_command for that job like any other.
 * Nor while the automatic Connect waits and its session, started ahead, is alive (ao_waits(): the phone connects meanwhile;
 * the auto-open thread has the limit).
 * Nor while the job waited on is only the display preparation (JOB_PREP, player idle, no command): nobody waits on it,
 * and it lands in the CIC's start-up load, where jobs have waited over 20 s. A command that comes meanwhile (the display
 * start) gets its own 15 s from its arrival. */
static int ao_waits();
static void* auto_worker(void*) {
    struct timespec pause = {0, 250000000}; long waiting = 0; int queue_failed = 0, told_late = 0, prep_wait = 0;
    for (;;) {
        pthread_mutex_lock(g_auto_mtx); int shutdown = g_auto_shutdown, need = g_auto_need_tick || g_auto_command || g_hmi_jobs; pthread_mutex_unlock(g_auto_mtx);
        int finish = shutdown;
        if (!shutdown && !need && !auto_pending()) finish = 1;
        if (!finish && auto_pending()) {
            pthread_mutex_lock(g_auto_mtx);
            int idle = !g_auto_command && g_auto_phase_seen == AUTO_IDLE && !g_auto_abort;
            int prep_only = idle && g_hmi_jobs == JOB_PREP, connect = idle && (g_hmi_jobs & JOB_CONNECT_AUTO) != 0;
            pthread_mutex_unlock(g_auto_mtx);
            if (connect && ao_waits()) prep_only = 1; else connect = 0;
            if (!waiting || (prep_wait && !prep_only)) { waiting = mono_ms(); told_late = 0; }
            prep_wait = prep_only;
            if ((unsigned long)(mono_ms() - waiting) > 15000UL && prep_only) {
                if (!told_late) { told_late = 1; clog(connect ? "HMI executor: the automatic Connect has waited 15 s; its session is alive, so no give-up: it waits on"
                                                              : "HMI executor: the display prep's job has waited 15 s; nothing waits on it, so no give-up: it waits on"); }
            } else if ((unsigned long)(mono_ms() - waiting) > 15000UL) {
                pthread_mutex_lock(g_auto_mtx);
                int playing = g_auto_phase_seen == AUTO_PLAYING && !g_auto_abort;
                if (!playing) { g_auto_abort = 1; g_auto_need_tick = 0; g_auto_command = 0; g_hmi_jobs = 0; }
                pthread_mutex_unlock(g_auto_mtx);
                if (!playing) { auto_publish(CPL_MSG_CIC_NOT_RESPONDING); finish = 1; }
                else if (!told_late) { told_late = 1; clog("HMI executor: our job has waited 15 s; CarPlay is playing, so no give-up: it waits on"); }
            }
        } else if (!finish) {
            waiting = 0; told_late = 0; prep_wait = 0;
            if (!iba_queue()) { if (++queue_failed >= 4) { auto_publish(CPL_MSG_CIC_NO_COMMUNICATION); finish = 1; } }
            else queue_failed = 0;
        }
        if (finish) {
            pthread_mutex_lock(g_auto_mtx);
            if (!g_auto_shutdown && (g_auto_command || g_hmi_jobs)) { g_auto_abort = 0; g_auto_need_tick = 1; waiting = 0; queue_failed = 0; }
            else { g_auto_worker = 0; g_hmi_jobs = 0; pthread_mutex_unlock(g_auto_mtx); return 0; }
            pthread_mutex_unlock(g_auto_mtx);
        } else {
            /* A display start goes on in the next job: queued soon after the last one, not up to 250 ms later. */
            pthread_mutex_lock(g_auto_mtx); int starting = g_auto_phase_seen == AUTO_STARTING; pthread_mutex_unlock(g_auto_mtx);
            pause.tv_nsec = starting ? 50000000 : 250000000;
            nanosleep(&pause, 0);
        }
    }
}
/* command 1 = start display, 4 = stop display, 5 = user left (hide the picture and keep
 * the audio, else stop), 6 = user back (show the hidden picture), 0 = only run posted
 * HMI jobs. Returns 1 if the worker runs (already, or started now). */
static int auto_request(int command) {
    if (!g_auto_ready || auto_is_shutdown()) return 0;
    int previous = 0;
    pthread_mutex_lock(g_auto_mtx);
    if (g_auto_worker) {
        if (command == 4) { g_auto_command = 4; g_auto_abort = 0; }
        /* The worker also runs for voice with the picture hidden: a display start must
           not be lost then (a pending stop is not overridden; the latest of 1/5/6 wins). */
        else if ((command == 1 || command == 5 || command == 6) && g_auto_command != 4) g_auto_command = command;
        pthread_mutex_unlock(g_auto_mtx);
        return 1;
    }
    if (g_auto_joinable) { previous = g_auto_tid; g_auto_joinable = 0; }
    g_auto_worker = 1; g_auto_command = command; g_auto_need_tick = 1; g_auto_abort = 0;
    pthread_mutex_unlock(g_auto_mtx);
    if (previous) pthread_join(previous, 0);
    pthread_mutex_lock(g_auto_mtx);
    int rc = pthread_create(&g_auto_tid, 0, &auto_worker, 0);
    if (rc) { g_auto_worker = 0; g_auto_need_tick = 0; g_auto_command = 0; g_hmi_jobs = 0; }
    else g_auto_joinable = 1;
    pthread_mutex_unlock(g_auto_mtx);
    return rc == 0;
}
/* Runs a job on the HMI ProcUnit thread (through the executor). 0 if it cannot.
 * A job can still be lost after a 1 if the executor stops answering (the worker
 * then gives up after 15 s and clears it): the caller has its own timeout. */
static int hmi_post(int job) {
    if (!g_auto_ready || !g_iba_marshal_ok || auto_is_shutdown()) return 0;
    pthread_mutex_lock(g_auto_mtx); g_hmi_jobs |= job; pthread_mutex_unlock(g_auto_mtx);
    return auto_request(0);
}
static void auto_runtime_init() {
    if (!g_auto_ready) g_auto_ready = pthread_mutex_init(g_auto_mtx, 0) == 0;
    if (!g_iba_queue_ready) g_iba_queue_ready = pthread_mutex_init(g_iba_queue_mtx, 0) == 0;
    if (!g_auto_ready || !g_iba_queue_ready) return;
    pthread_mutex_lock(g_iba_queue_mtx); ++g_iba_epoch; if (!g_iba_epoch) ++g_iba_epoch; pthread_mutex_unlock(g_iba_queue_mtx);
    pthread_mutex_lock(g_auto_mtx); g_auto_shutdown = 0; g_auto_worker = 0; g_auto_command = 0; g_auto_need_tick = 0; g_auto_abort = 0; g_hmi_jobs = 0; g_auto_phase_seen = AUTO_IDLE; g_auto_text[0] = 0; pthread_mutex_unlock(g_auto_mtx);
    g_auto_player.reset();
}
static void auto_runtime_shutdown() {
    if (!g_auto_ready) return;
    pthread_mutex_lock(g_auto_mtx); g_auto_shutdown = 1; int tid = g_auto_joinable ? g_auto_tid : 0; g_auto_joinable = 0; pthread_mutex_unlock(g_auto_mtx);
    if (tid && tid != pthread_self()) pthread_join(tid, 0);
}

/* ======================= CarPlay session ======================= */
/* Auto-open state (see the auto-open section below). */
enum { AO_WAIT, AO_ON, AO_OFF, AO_CRASH, AO_NOHMI, AO_NOLIB, AO_PAUSED };
static volatile int g_ao_state = AO_WAIT;
static volatile int g_ao_running = 0;     /* an automatic start is in progress (marker on the HDD) */
static volatile int g_ao_fails = 0;       /* automatic starts in a row without a picture */
static volatile long g_ao_last_end = 0;   /* mono_ms() of the last session end */
static volatile long g_ao_trigger_ms = 0; /* mono_ms() of the last automatic start */
static volatile int g_ao_marked = 0;      /* this automatic start's marker is still on the HDD */
static volatile int g_ao_ahead = 0;       /* ao_trigger started libcicplay's session itself, do_connect has not taken it over (under g_auto_mtx) */
static volatile int g_prep_stop = 0;      /* the steps run ahead of Connect (prep_thread): the next one is left out */
static volatile int g_ao_need_unplug = 0; /* a session ran: wait until the phone is seen unplugged */
/* USB hung in a session that had shown its picture: ao_thread connects again once, whatever Auto-open says (libcicplay
 * restarts io-usb in that Connect). Connect or Disconnect ends the wish. */
static volatile int g_usb_again = 0;
static volatile int g_usb_agains = 0;     /* such reconnects since the CIC started */
static volatile long g_usb_again_ms = 0;
/* How the last automatic start ended, for the owner's manual sync pause (mme_pass): MME_AO_* */
enum { MME_AO_NONE, MME_AO_SHOWN, MME_AO_NO_PICTURE, MME_AO_NOT_MADE };
static volatile int g_mme_ao_end = MME_AO_NONE;
/* HmiMain outlived the automatic start: its marker goes, though the session runs on. What counts is the time since the
 * first picture, on screen or not: a page of the CIC's own may cover CarPlay at once (say, while the CIC starts), and
 * a marker kept for the rest of the drive would read as a crash at the next CIC start. Without a picture (the phone does
 * not answer) CPL_AUTO_ALIVE_MS after the start. Each pass of cp_poll_thread; pic_ms: its first pass with a picture. */
#define CPL_AUTO_ALIVE_MS 60000
static void ao_alive(long* pic_ms) {
    long now = mono_ms();
    if (g_session_shown && !*pic_ms) *pic_ms = now ? now : 1;
    if (!g_ao_running || !g_ao_marked) return;
    if (*pic_ms ? (unsigned long)(now - *pic_ms) <= (unsigned long)CPL_AUTO_OK_MS
                : (unsigned long)(now - g_ao_trigger_ms) <= (unsigned long)CPL_AUTO_ALIVE_MS) return;
    g_ao_marked = 0;
    unlink(CPL_AUTO_MARK); unlink(CPL_AUTO_RETRY);
    clog(*pic_ms ? "auto-open: marker removed, the picture came" : "auto-open: marker removed, no picture yet");
}
/* The session ao_trigger started: whoever gets the 1 has it, do_connect to go on with it or ao_cancel to end it. */
static int ao_ahead_claim() {
    pthread_mutex_lock(g_auto_mtx); int v = g_ao_ahead; g_ao_ahead = 0; pthread_mutex_unlock(g_auto_mtx);
    return v;
}
/* The automatic Connect waits for the HMI thread and the session started ahead of it runs: worth waiting for. libcicplay's
 * g_cp_busy only reads a flag. */
static int ao_waits() { return g_ao_running && !g_cp_polling && g_ao_ahead && !g_bye && g_cp_busy && g_cp_busy(); }
/* The automatic start did not happen (refused before a session began): not a failure. A session started ahead of it is
 * ended; the phone it let go comes back as a new one, so as after any session the next start waits for an unplug. */
static void ao_cancel(const char* why) {
    if (!g_ao_running) return;
    unlink(CPL_AUTO_MARK);
    if (ao_ahead_claim()) {
        if (g_cp_input) g_cp_input(CICPLAY_IN_BYEBYE, 0, 0);
        g_prep_stop = 1;
        g_ao_last_end = mono_ms(); g_ao_need_unplug = 1;
        clog("auto-open: the session started ahead of Connect is ended");
    }
    g_ao_running = 0;
    g_mme_ao_end = MME_AO_NOT_MADE;
    clog(why);
}
static void ao_done(int shown) {
    if (!g_ao_running) return;
    unlink(CPL_AUTO_MARK); unlink(CPL_AUTO_RETRY); g_ao_running = 0;   /* not cut short: the count starts anew */
    g_mme_ao_end = shown ? MME_AO_SHOWN : MME_AO_NO_PICTURE;
    g_ao_fails = shown ? 0 : g_ao_fails + 1;
    clog_val(shown ? "auto start ok" : "auto start without picture, in a row", g_ao_fails);
}

/* Patched DSP image linked once per boot (RAM link; a CIC reboot restores stock).
 * CarPlay's own dspload and image in /mnt/hbdebug/cpl: "linked" only checks, "on" links and reboots
 * the DSP, so "on" is never run while a cicaalive that is not ours drives the DSP. */
static int g_dsp_stale = 0;        /* the link is there but the DSP's reboot failed: it runs BMW's image, whatever "linked" says */
static int g_dspload_pid = 0;      /* a dspload that had not ended in 20 s: waited for, never a second one beside it */
/* dspload on / off, up to 20 s: its wait status, -1 not started or not ended. */
static int dspload_wait() {
    int st = -1;
    for (int i = 0; i < 80; ++i) {
        int r = waitpid(g_dspload_pid, &st, WNOHANG);
        if (r == g_dspload_pid || r < 0) { g_dspload_pid = 0; return r < 0 ? -1 : st; }
        struct timespec t = {0, 250000000}; nanosleep(&t, 0);
    }
    return -1;
}
static int dspload_run(const char* mode) {
    int pid = spawnl(P_NOWAIT, CPL_DSPLOAD, CPL_DSPLOAD, mode, CPL_DSP_IMG, (char*)0);
    if (pid <= 0) { clog("DSP patch: spawn failed"); return -1; }
    g_dspload_pid = pid;
    return dspload_wait();
}
static int dsp_patch_ensure() {
    if (!file_exists(CPL_DSPLOAD)) { clog("dspload missing (run the installer)"); return 0; }
    if (g_dspload_pid) {
        clog("DSP patch: the dspload started before is waited for");
        int st = dspload_wait();
        if (g_dspload_pid) { clog("DSP patch: it still runs, none is started beside it"); return 0; }
        g_dsp_stale = st != 0;
    }
    int pid = spawnl(P_NOWAIT, CPL_DSPLOAD, CPL_DSPLOAD, "linked", CPL_DSP_IMG, (char*)0);
    int st = -1;
    if (pid > 0) { for (int i = 0; i < 40 && waitpid(pid, &st, WNOHANG) != pid; ++i) { struct timespec t = {0, 50000000}; nanosleep(&t, 0); } }
    if (pid > 0 && st == 0 && !g_dsp_stale) { clog("DSP patch already linked"); return 1; }
    if (!file_exists(CPL_DSP_IMG)) { clog("DSP image missing (run the installer)"); return 0; }
    int other = foreign_live();
    if (other) { clog_val("DSP patch not linked: a cicaalive that is not ours runs, pid", other); return 0; }
    if (g_dsp_stale) {   /* "on" does nothing while the link is there: taken away first, so that it links and reboots again */
        st = dspload_run("off"); clog_val("DSP patch: linked but the DSP was not rebooted, link taken away; status", st);
        if (g_dspload_pid) return 0;
    }
    st = dspload_run("on");
    /* dspload links, then reboots the DSP: 2 and 3 are the reboot's failures */
    g_dsp_stale = st == (2 << 8) || st == (3 << 8);
    clog_val("DSP patch status", st);
    return st == 0;
}
/* At the end of a session, only when Android Auto is installed too (CPL_AA_DSP_IMG): our link over the DSP image is
 * removed ("release", no DSP reboot). AAPlugin's dspload "on" links only over the stock image: with ours in the way
 * it fails and Android Auto's picture would need a CIC reboot. The DSP keeps running our image until its next
 * reboot; the next CarPlay session links it again and reboots the DSP (dsp_patch_ensure), as the first one of a boot
 * does. A link to another image is left alone (dspload checks that it is ours). */
static void dsp_release() {
    if (!file_exists(CPL_AA_DSP_IMG) || !file_exists(CPL_DSPLOAD)) return;
    int pid = spawnl(P_NOWAIT, CPL_DSPLOAD, CPL_DSPLOAD, "release", CPL_DSP_IMG, (char*)0);
    int st = -1;
    if (pid > 0) { for (int i = 0; i < 40 && waitpid(pid, &st, WNOHANG) != pid; ++i) { struct timespec t = {0, 50000000}; nanosleep(&t, 0); } }
    clog_val("Android Auto installed: DSP link given back, status", st);
}
/* Once per session: AuxIn's input is named DEC2 (decoder 3) by the helper auxsrc in its own process, and the DRA300's
 * decoder 3 is probed (libcicplay opens it once and closes it again). Not undone at the end of a session: nothing else is
 * thought to use 0x80, and each change is one more write into a running BMW process. A CIC restart undoes it (or
 * "auxsrc aux1" by hand). There is no other media sound path: a failed probe or a decoder 3 that fails later puts a
 * note on the page and logs a stable code while the picture goes on; a failed auxsrc refuses the display start
 * (preflight), since AuxIn would play the analog socket.
 * auxsrc is started at Connect (aux_start, the poll thread's first step; an automatic start's already by ao_trigger) and
 * not waited for: it runs alongside the
 * phone's handshake while the poll thread checks each second (aux_poll), and only the display start (which requests
 * 0x80) waits for its result. One at a time across sessions: a session that ends before it finishes leaves it to the
 * next. Its priority is its own (9r, auxsrc.c). */
static int g_aux_pid = 0;                        /* auxsrc dec2 running; 0 none */
static long g_aux_ms = 0;                        /* mono_ms() when it was started */
static int g_aux_late = 0;                       /* it ran over 60 s: said once, this session failed */
static int g_aux_ahead = 0;                      /* started by ao_trigger, ahead of the session: a failure is tried again once */
static void aux_start();
static void aux_failed(const char* why) {
    g_aux = -1;
    clog(why);
    clog("[cpl.audio.auxsrc_failed] auxsrc dec2 failed (auxsrc.log): no display start in this session");
}
static void aux_poll() {
    if (!g_aux_pid) return;
    int st = -1;
    long ms = mono_ms() - g_aux_ms;
    int r = waitpid(g_aux_pid, &st, WNOHANG);
    if (r == g_aux_pid) {
        g_aux_pid = 0;
        clog_val("auxsrc dec2: status", st);
        clog_val("auxsrc dec2: ms since its start", (int)ms);
        if (st != 0 && g_aux_ahead) {   /* it looked seconds earlier than a session does: AuxIn's name may not have been there yet */
            g_aux_ahead = 0; clog("auxsrc dec2: the one started ahead of Connect failed, run again"); aux_start(); return;
        }
        g_aux_ahead = 0;
        if (st == 0) g_aux = 2; else aux_failed("auxsrc dec2: exit code in auxsrc.log's result line");
    } else if (r < 0) {
        g_aux_pid = 0; aux_failed("auxsrc dec2: waitpid failed");
    } else if (ms > 60000 && !g_aux_late) {
        g_aux_late = 1; aux_failed("auxsrc: did not end in 60 s (still waited for, never started twice)");
    }
}
static void aux_start() {
    clog("0x80: AuxIn's input AUX1 -> DEC2 (the DRA300's decoder 3): auxsrc starts, the display start waits for it");
    if (g_aux_pid) {
        clog_val("auxsrc dec2: the one started before still runs, pid", g_aux_pid);
        if (g_aux_late) aux_failed("auxsrc: the one started before did not end in 60 s");
        return;
    }
    if (!file_exists(CPL_AUXSRC)) { aux_failed("auxsrc: not on the CIC"); return; }
    int pid = spawnl(P_NOWAIT, CPL_AUXSRC, CPL_AUXSRC, "dec2", (char*)0);
    if (pid <= 0) { aux_failed("auxsrc: spawn failed"); return; }
    g_aux_pid = pid; g_aux_ms = mono_ms(); g_aux_late = 0;
}
static int g_dra_probed = 0;                     /* this session's probe was run */
static void dra_probe() {
    g_dra_probed = 1;
    int rc = g_cp_dra_probe ? g_cp_dra_probe() : -1;
    clog_val("DRA300: decoder 3 probe (0 = opened and started)", rc);
    if (rc == 0) return;
    g_dra_fail = 1; g_dra_note = CPL_MSG_NOTE_DECODER_NO_START;
    clog("[cpl.audio.dra300_probe_failed] decoder 3 did not open or start (cicplay.log has why): no CarPlay sound, no "
         "other path; the picture goes on, libcicplay tries decoder 3 again with the media");
}
/* Each second: what libcicplay says of decoder 3. Failed -> the note and one log line; working again -> the note goes. */
static void dra_watch() {
    if (!g_cp_audio_state) return;
    int st = g_cp_audio_state();
    if (st == CPL_AUDIO_DRA300_FAILED && !g_dra_fail) {
        g_dra_fail = 2; g_dra_note = CPL_MSG_NOTE_DECODER_FAILED;
        clog("[cpl.audio.dra300_failed] decoder 3 failed 3 times in a row (cicplay.log has why): no CarPlay sound, no other "
             "path; the picture goes on, libcicplay tries again with the next media (at most every 30 s)");
    } else if (st == CPL_AUDIO_DRA300 && g_dra_fail) {
        g_dra_fail = 0; g_dra_note = "";
        clog("[cpl.audio.dra300_back] decoder 3 works again: CarPlay sound back");
    }
}
/* ---- the DSP link and the decoder 3 probe ahead of the automatic Connect ----
 * They need nothing of HmiMain and took 3 to 8 s after Connect, which itself can come long after the phone. So the session
 * started ahead (ao_ahead) has them on a thread of their own. One at a time: the session's poll thread waits for a run that
 * is still going (prep_take) and takes over what worked; what failed, or was left out, it does once more itself, as it did
 * without this. A cancelled start (ao_cancel, Disconnect) lets the step that runs end (dspload is never killed half-way) and
 * leaves out the next; its results are not used. */
enum { PREP_NONE, PREP_RUN, PREP_DONE };
enum { PREP_DSP = 1, PREP_DRA = 2 };
static volatile int g_prep = PREP_NONE;
static volatile int g_prep_own = 0;              /* do_connect took over the session it was run for */
static volatile int g_prep_ok = 0;               /* PREP_DSP | PREP_DRA: what worked */
static void* prep_thread(void*) {
    int ok = 0;
    if (dsp_patch_ensure()) ok |= PREP_DSP;
    if (!g_prep_stop && !g_bye) {
        int rc = g_cp_dra_probe ? g_cp_dra_probe() : -1;
        clog_val("DRA300: decoder 3 probe ahead of Connect (0 = opened and started)", rc);
        if (rc == 0) ok |= PREP_DRA;
    }
    g_prep_ok = ok; g_prep = PREP_DONE;
    return 0;
}
static void prep_start() {
    g_prep_stop = 0;
    if (g_prep == PREP_RUN) return;              /* a cancelled start's: it serves this one */
    g_prep_ok = 0; g_prep = PREP_RUN;
    if (spawn(&prep_thread) != 0) { g_prep = PREP_NONE; clog("DSP link ahead of Connect: no thread, done at Connect"); }
}
/* Poll thread, before it does either step: PREP_DSP | PREP_DRA already done for this session. */
static int prep_take() {
    if (g_prep == PREP_RUN) {
        clog("DSP link and decoder probe: the run ahead of Connect is waited for");
        while (g_prep == PREP_RUN) { struct timespec t = {0, 100000000}; nanosleep(&t, 0); }
    }
    int ok = g_prep == PREP_DONE && g_prep_own ? g_prep_ok : 0;
    if (g_prep == PREP_DONE && g_prep_own && ok != (PREP_DSP | PREP_DRA)) clog_val("run ahead of Connect not complete (1 DSP link, 2 decoder 3), the rest is done now", ok);
    g_prep = PREP_NONE; g_prep_own = 0;
    return ok;
}
static void aux_ensure() {
    if (!g_dra_probed) dra_probe();
    aux_poll();
    dra_watch();
}
/* The notes are appended while there is room for 64 more characters: a longer note would overrun the line. */
typedef char cpl_notes_fit_in_64[(sizeof(CPL_MSG_NOTE_NO_CAMERA_GUARD) <= 64 && sizeof(CPL_MSG_NOTE_MIC_REFUSED) <= 64 &&
                                  sizeof(CPL_MSG_NOTE_SOUND_LOST) <= 64 && sizeof(CPL_MSG_NOTE_DECODER_NO_START) <= 64 &&
                                  sizeof(CPL_MSG_NOTE_DECODER_FAILED) <= 64) ? 1 : -1];
static void status_show(void* app, const char* cp) {
    char line[480], v[160];   /* cp (< 160) + " | " + v (< 160) + " | " + two notes (< 64 each) */
    pthread_mutex_lock(g_auto_mtx); copy_str(v, g_auto_text, sizeof v); pthread_mutex_unlock(g_auto_mtx);
    unsigned n = put_str(line, 0, cp ? cp : "");
    if (v[0] && !str_eq(v, CPL_MSG_PLAYER_STARTED)) { n = put_str(line, n, " | "); n = put_str(line, n, v); }
    const char* note = g_voice_note;
    if (note[0] && n + 3 + 64 < sizeof line) { n = put_str(line, n, " | "); n = put_str(line, n, note); }
    note = g_cam_note;
    if (note[0] && n + 3 + 64 < sizeof line) { n = put_str(line, n, " | "); n = put_str(line, n, note); }
    note = g_dra_note;
    if (note[0] && n + 3 + 64 < sizeof line) { n = put_str(line, n, " | "); n = put_str(line, n, note); }
    line[n] = 0;
    ui(app, MODEL_STATUS, line);
}
/* HMI thread: the close ended (or gave up) after the session did. */
static void close_shown(void* app) {
    char cp[160]; if (app && g_cp_result) status_show(app, snap(g_cp_result(), cp, sizeof cp));
}
static void keys_install();
static void keys_restore();
/* The poll thread's second. While the display start waits only for the phone's video or for auxsrc, it ends as soon as both
 * are there. */
static void poll_wait(int starting) {
    if (!starting) { sleep(1); return; }
    for (int i = 0; i < 10; ++i) {
        struct timespec t = {0, 100000000}; nanosleep(&t, 0);
        if (!g_cp_busy()) return;
        if (!g_cp_video()) continue;
        aux_poll();
        if (g_aux) return;
    }
}
static void* cp_poll_thread(void*) {
    void* app = g_app;
    char st[96];
    int live_req = 0, dsp_ok = 0, hidden_req = 0, aux_wait_said = 0, prep_posted = 0;
    long pic_ms = 0;
    clog("=== CarPlay session ===");
    g_aux = 0;
    aux_start();                                 /* first: it runs while the DSP link, the probe and the phone do */
    int ahead = prep_take();
    dsp_ok = (ahead & PREP_DSP) || dsp_patch_ensure();
    if (!dsp_ok) ui(app, MODEL_STATUS, CPL_MSG_DSP_LINK_FAILED);
    g_disp_closed = 0;
    g_dra_probed = (ahead & PREP_DRA) != 0; g_dra_fail = 0; g_dra_note = "";
    aux_ensure();
    while (app && g_app) {
        /* Once a session, while the phone's handshake still runs and auxsrc has set 0x80's input: the display start's
           steps that need nothing of the phone go ahead on the HMI thread (display_prep). */
        if (g_live_user && !live_req && !prep_posted && g_aux > 0 && !g_cp_video()) {
            prep_posted = 1;
            if (!hmi_post(JOB_PREP)) clog("display prep: not posted (HMI executor not usable): the display start does it all");
        }
        poll_wait(g_live_user && !live_req && !(g_cp_video() && g_aux));
        aux_ensure();
        status_show(app, snap(g_cp_status(), st, sizeof st));
        int want = g_live_user;
        /* The player ended by itself while the user was away (another source picked,
           the sink taken, an error): nothing is requested any more. */
        if (g_disp_closed) {
            g_disp_closed = 0;
            if (live_req && (!want || hidden_req)) { live_req = 0; hidden_req = 0; clog("display closed while away -> idle"); }
        }
        /* The display start requests 0x80, whose input auxsrc sets: the one step that waits for its result. */
        if (want && !live_req && g_cp_video() && !g_aux) {
            if (!aux_wait_said) { aux_wait_said = 1; clog("CarPlay video ready: the display start waits for auxsrc"); }
        } else if (want && !live_req && g_cp_video()) {
            if (!dsp_ok) dsp_ok = dsp_patch_ensure();
            live_req = 1; hidden_req = 0; clog("CarPlay video -> start display");
            auto_request(1);
        } else if (want && live_req && hidden_req) {
            hidden_req = 0; clog("user back -> show the hidden picture"); auto_request(6);
        } else if (!want && live_req && !hidden_req) {
            /* Background audio: hide the picture and keep the sound if the CIC gave us an
               audio source (auto_tick decides again on the HMI thread and stops if not). */
            /* Left for another source (RADIO): its audio goes too, so the whole display stops. */
            if (src_away()) { live_req = 0; clog("user left CarPlay for another audio source -> stop display"); auto_request(4); }
            else if (bg_audio_ok()) { hidden_req = 1; clog("user left CarPlay -> hide picture, keep audio"); auto_request(5); }
            else { live_req = 0; clog("user left CarPlay -> stop display"); auto_request(4); }
        }
        ao_alive(&pic_ms);
        if (g_ao_running && g_live_disp && g_session_shown && (unsigned long)(mono_ms() - g_live_disp_ms) > (unsigned long)CPL_AUTO_OK_MS) ao_done(1);
        /* Voice with the picture hidden: the executor worker is idle then, wake it
           (it keeps ticking while voice_needs_tick()). */
        if (((voice_lib() && g_cp_voice_wanted()) || (prompt_lib() && g_cp_prompt_wanted())) && !auto_busy_control()) hmi_post(JOB_VOICE);
        if (!g_cp_busy()) break;
    }
    /* also with no request of ours open: Connect asks for the display too (do_connect) */
    if (live_req || close_left()) { clog("CarPlay ended -> stop display"); auto_request(4); }
    /* 0x31 still held (voice with the picture hidden): the worker releases it once it
       sees the session gone; wake it in case it is idle. */
    if ((g_v.st != V_IDLE || g_p.st != P_IDLE) && !auto_busy_control()) hmi_post(JOB_VOICE);
    keys_restore();
    dsp_release();
    ao_done(g_session_shown);
    char rs[160]; snap(g_cp_result(), rs, sizeof rs);
    status_show(app, rs[0] ? rs : snap(g_cp_status(), st, sizeof st));
    g_ao_last_end = mono_ms();
    g_ao_need_unplug = 1;
    if (g_cp_usb_hung && g_cp_usb_hung()) {
        clog_val("USB hung in this session; reconnects so far", g_usb_agains);
        if (g_session_shown && !g_bye && g_usb_agains < CPL_USB_AGAIN_MAX) { g_usb_again_ms = g_ao_last_end; g_usb_again = 1; }
    }
    g_cp_polling = 0;
    return 0;
}
/* Connect, on the HMI thread: from the button, or from auto-open through the
 * executor. Returns 1 if a session was started. */
static int do_connect(void* app, int automatic) {
    if (!app) return 0;
    if (!g_iba_marshal_ok && pthread_self() == g_hmi_tid) iba_capture_pu();
    if (g_iba_no_profile) {
        ui(app, MODEL_STATUS, CPL_MSG_UNSUPPORTED_VERSION);
        clog("Connect refused: no HmiMain profile for this CIC build");
        if (automatic) ao_cancel("auto-open: no HmiMain profile");
        return 0;
    }
    if (automatic && !g_ao_running) return 0;   /* given up meanwhile (ao_cancel) */
    if (automatic && g_bye) { ao_cancel("auto-open: Disconnect pressed before Connect ran"); return 0; }
    location_activate(app);
    if (g_cp_polling) {             /* running in the background -> bring it back */
        if (automatic) { ao_cancel("auto-open: session already running"); return 0; }
        src_away_clear();
        g_live_user = 1; g_focus_left = 0;
        /* A display whose close had ended without success: only the close can be tried again. */
        if (g_auto_player.phase == AUTO_BLOCKED && close_retry(app)) return 0;
        /* As AAPlugin: also ask for the display here, in case the poll thread's request
           was dropped while the previous close was still running. */
        if (!g_live_disp && g_aux && g_cp_video && g_cp_video()) auto_request(1);   /* not before auxsrc's result */
        return 0;
    }
    if (close_retry(app)) {
        if (automatic) ao_cancel("auto-open: previous video still closing");
        return 0;
    }
    /* Connect pressed while the automatic one waits for this thread: it goes on with the session ao_trigger started, unless
       Disconnect or its own end came first. */
    int ahead = g_ao_ahead && !g_bye && g_cp_busy && g_cp_busy();
    if (auto_busy_control() && !automatic && !ahead) {
        /* (an automatic Connect runs inside the worker's own tick, so the worker is busy then) */
        ui(app, MODEL_STATUS, CPL_MSG_CLOSING_WAIT);
        return 0;
    }
    ahead = ao_ahead_claim() && ahead;
    g_usb_again = 0; g_bye = 0;
    if (!load_lib(app)) { if (automatic) ao_cancel("auto-open: libcicplay not loaded"); return 0; }
    if (g_logs) mkdir(CPL_LOGDIR, 0755);
    clog_val("connect: native route exports found", rgb_lib());
    int rc = ahead ? 0 : g_cp_start();
    if (ahead) clog("connect: takes over the session started ahead of Connect");
    if (rc != 0) {
        ui(app, MODEL_STATUS, rc == 1 ? CPL_MSG_ALREADY_RUNNING : CPL_MSG_START_ERROR);
        if (automatic) ao_cancel("auto-open: cicplay_start refused");
        return 0;
    }
    keys_install();
    g_tilt_key = 0;   /* a new receiver: nothing is held there */
    tui_keys_release("new connect");
    src_away_clear();
    g_live_user = 1; g_focus_left = 0; g_session_shown = 0;
    g_prep_own = ahead;
    g_cp_polling = 1;
    if (spawn(&cp_poll_thread) != 0) {
        g_cp_polling = 0; ui(app, MODEL_STATUS, CPL_MSG_THREAD_ERROR);
        if (ahead && g_cp_input) g_cp_input(CICPLAY_IN_BYEBYE, 0, 0);
        if (automatic) ao_cancel("auto-open: no poll thread");
        return 0;
    }
    ui(app, MODEL_STATUS, automatic ? CPL_MSG_CONNECT_AUTO : CPL_MSG_CONNECT_USB);
    clog(automatic ? "auto-open: Connect" : "Connect pressed");
    return 1;
}
/* The settings line, short because the page cuts it off: "Auto:on Log:on" = auto-open, logging. Every setting is always shown
 * (drive.txt, set from the stick, is intentionally omitted). Refreshed when the page opens, on Connect and after every button press. */
static void status_line(void* app) {
    /* AO_*: starting, on, off, crash during an auto start, HmiMain not supported, no USB watch, paused (starts failed) */
    static const unsigned char kAuto[7] = {CPL_W_WAIT, CPL_W_ON, CPL_W_OFF, CPL_W_CRASH, CPL_W_NO_HMI, CPL_W_NO_USB, CPL_W_PAUSE};
    int s = g_ao_state;
    /* in another language the words are longer than CPL_SETTINGS_LINE_MAX allows for: the buffer has room to spare */
    int l = g_lang;
    char b[CPL_SETTINGS_LINE_MAX + 64]; unsigned n = cpl_word_put(b, 0, sizeof b, CPL_W_SET_AUTO, l);
    n = cpl_word_put(b, n, sizeof b, kAuto[s >= 0 && s < 7 ? s : 0], l);
    n = cpl_word_put(b, n, sizeof b, CPL_W_SET_LOG, l); n = cpl_word_put(b, n, sizeof b, g_logs ? CPL_W_ON : CPL_W_OFF, l);
    b[n] = 0;
    ui(app, MODEL_SCREEN, b);
}
static volatile int g_ao_off = 0;          /* autostart.off exists (read at arm, kept by the button) */
static volatile int g_ao_crash = 0;        /* autostart.run was found at arm */
static volatile int g_ao_lib_failed = 0;   /* libcicplay itself is unavailable */
static volatile int g_ao_usb_tries = 0;    /* failed USB watches in a row while io-usb is up */

/* Passive CPxyNavigation::CGPS_RawData & CPos_Position caches (updated in
 * gps_hook / pos_hook, read in onLocation). CPos_Position carries the CIC's
 * dead-reckoned (gyro + wheel-speed) position, heading (0..255 CCW from North),
 * and speed (0.01 m/s); CGPS_RawData carries raw satellite fix, HDOP, altitude,
 * and GPS UTC. */
static unsigned long g_gps_mtx[16];
static volatile int g_gps_mtx_ready = 0;
struct GpsRaw {
    int valid;
    long at_ms;
    unsigned int fix;
    unsigned char hdop;
    short spd;
    unsigned char hdg;
    short alt10;
    unsigned short yr;
    unsigned char mo, dy, hr, mn, sc;
};
struct PosRaw {
    int valid;
    int captured;        /* rel..spd hold a valid capture (kept when valid drops) */
    int hold_logged;     /* the current dropout's "holding" line has been logged */
    long at_ms;          /* time of the last valid capture */
    unsigned short rel;
    int lon, lat;
    unsigned char hdg;   /* 0..255 CCW from North (0=N, 64=W, 128=S, 192=E) */
    short spd;           /* 0.01 m/s (cm/s); negative when reversing */
};
static GpsRaw g_gps_raw;
static PosRaw g_pos_raw;
static unsigned int g_gps_last_fix = ~0u;
static int g_pos_logged = 0;
/* Minimum raw satellite speed (1.5 m/s = 5.4 km/h) before raw GPS course is
 * trusted when CPos_Position is unavailable. */
static const short kGpsRawMinCourseSpd = 150;
/* HmiMain marks CPos_Position invalid for up to ~2 s every few minutes while
 * parked (m_bValid == 0, then valid again with the same heading). Over such a
 * dropout the last capture's heading is kept, for this long after it, when the
 * car was stopped (|speed| < kGpsRawMinCourseSpd) and the raw fix gives no
 * course: without it the phone gets an empty course for the dropout. */
static const long kPosHoldMs = 10000;
/* Last location forwarded to libcicplay (under g_gps_mtx): deduplicates
 * back-to-back CLocationProvider bursts (< 250 ms) and lets gps_hook() supply
 * a 1 Hz fix if onLocation() stalls or goes quiet while stopped (>= 1300 ms). */
struct LocSent {
    int valid;
    long at_ms;
    long onloc_ms;
    struct cpl_location loc;
};
static LocSent g_loc_sent;
/* CPos_Position +0x88 is 0..255 CCW from North -> NMEA true course CW 0..35999 cdeg. */
static int pos_hdg_to_cdeg(unsigned char hdg_ccw) {
    unsigned int cw = (256u - (unsigned int)hdg_ccw) & 0xffu;
    int cdeg = (int)((cw * 36000u + 128u) >> 8);
    return cdeg >= 36000 ? 0 : cdeg;
}
/* CGPS_RawData +0x8c is 0..255 CW from North -> NMEA true course CW 0..35999 cdeg. */
static int raw_hdg_to_cdeg(unsigned char hdg_cw) {
    int cdeg = (int)(((unsigned int)hdg_cw * 36000u + 128u) >> 8);
    return cdeg >= 36000 ? 0 : cdeg;
}
/* Under g_gps_mtx: whether CPos_Position is invalid right now but its last
 * capture may stand in (see kPosHoldMs). */
static int pos_held(long now) {
    short s = g_pos_raw.spd;
    return !g_pos_raw.valid && g_pos_raw.captured &&
           (unsigned long)(now - g_pos_raw.at_ms) <= (unsigned long)kPosHoldMs &&
           s > -kGpsRawMinCourseSpd && s < kGpsRawMinCourseSpd;
}
/* Under g_gps_mtx: pos_held(now); *log set on a dropout's first use. */
static int pos_hold_take(long now, int* log) {
    int h = pos_held(now);
    if (h && !g_pos_raw.hold_logged) { g_pos_raw.hold_logged = 1; *log = 1; }
    return h;
}
static void log_pos_hold(unsigned char hdg, long age_ms) {
    if (!g_logs) return;
    char t[112]; unsigned n = put_str(t, 0, "[cpl.gps.pos_hold] GPS pos invalid: holding hdg_ccw=");
    n = put_int(t, n, (int)hdg);
    n = put_str(t, n, " from "); n = put_int(t, n, (int)age_ms);
    n = put_str(t, n, " ms ago"); t[n] = 0; clog(t);
}
/* pos_ok: CPos_Position valid; pos_hold: invalid but pos_held(), pos_spd and
 * pos_hdg from its last capture. */
static void gps_fill_loc(struct cpl_location* loc, int lat, int lon,
                         int pos_ok, int pos_hold, short pos_spd, unsigned char pos_hdg,
                         int raw_ok, unsigned int fix, unsigned char hdop, short raw_spd, unsigned char raw_hdg,
                         short alt10, unsigned short yr, unsigned char mo, unsigned char dy,
                         unsigned char hr, unsigned char mn, unsigned char sc) {
    loc->lat = lat; loc->lon = lon; loc->flags = 0;
    loc->alt_m = 0; loc->speed_cm_s = 0; loc->course_cdeg = 0; loc->hdop_x10 = 0;
    loc->year = 0; loc->month = 0; loc->day = 0; loc->hour = 0; loc->minute = 0; loc->second = 0;
    int raw_fix = raw_ok && (fix == 3 || fix == 4);
    if (pos_ok) {
        loc->speed_cm_s = pos_spd > 0 ? (int)pos_spd : 0;
        loc->flags |= CPL_LOC_HAS_SPEED;
        loc->course_cdeg = pos_hdg_to_cdeg(pos_hdg);
        loc->flags |= CPL_LOC_HAS_COURSE;
    } else if (raw_fix && raw_spd >= kGpsRawMinCourseSpd) {
        /* moving: the raw course is good */
        loc->speed_cm_s = raw_spd; loc->flags |= CPL_LOC_HAS_SPEED;
        loc->course_cdeg = raw_hdg_to_cdeg(raw_hdg);
        loc->flags |= CPL_LOC_HAS_COURSE;
    } else if (pos_hold) {
        /* stopped through a CPos_Position dropout: its last heading, not none */
        loc->speed_cm_s = pos_spd > 0 ? (int)pos_spd : 0;
        loc->flags |= CPL_LOC_HAS_SPEED;
        loc->course_cdeg = pos_hdg_to_cdeg(pos_hdg);
        loc->flags |= CPL_LOC_HAS_COURSE;
    } else if (raw_fix && raw_spd >= 0) {
        /* slow on raw GPS alone: its course wanders, so none */
        loc->speed_cm_s = raw_spd; loc->flags |= CPL_LOC_HAS_SPEED;
    }
    if (!raw_fix) return;
    if (hdop >= 1) { loc->hdop_x10 = hdop; loc->flags |= CPL_LOC_HAS_HDOP; }
    if (yr >= 2000 && yr <= 2099 && mo >= 1 && mo <= 12 && dy >= 1 && dy <= 31 &&
        hr <= 23 && mn <= 59 && sc <= 59) {
        loc->year = yr; loc->month = mo; loc->day = dy;
        loc->hour = hr; loc->minute = mn; loc->second = sc;
        loc->flags |= CPL_LOC_HAS_UTC;
    }
    if (fix == 4) { loc->alt_m = (int)alt10 * 10; loc->flags |= CPL_LOC_HAS_ALT; }
}
static int loc_same(const struct cpl_location* a, const struct cpl_location* b) {
    return a->lat == b->lat && a->lon == b->lon && a->flags == b->flags &&
           a->alt_m == b->alt_m && a->speed_cm_s == b->speed_cm_s &&
           a->course_cdeg == b->course_cdeg && a->hdop_x10 == b->hdop_x10 &&
           a->year == b->year && a->month == b->month && a->day == b->day &&
           a->hour == b->hour && a->minute == b->minute && a->second == b->second;
}
static int parse_int(const char** p, int* v) {
    const char* s = *p; int neg = 0, any = 0; unsigned u = 0;
    if (*s == '-') { neg = 1; ++s; }
    while (*s >= '0' && *s <= '9') { u = u * 10 + (unsigned)(*s++ - '0'); any = 1; }
    *v = neg ? -(int)u : (int)u; *p = s; return any;
}

static void hmi_on_location(const char* text) {
    const char* p = text; int lat, lon;
    if (!text || !parse_int(&p, &lat) || *p++ != ',' || !parse_int(&p, &lon)) return;
    if (!lat && !lon) return;           /* no position yet (right after a CIC start) */
    if (g_cp_busy && g_cp_busy()) {
        if (g_cp_location) {
            struct cpl_location loc;
            int valid = 0, pos_ok = 0, pos_hold = 0, log_hold = 0; long at_ms = 0, hold_age = 0, now = mono_ms();
            unsigned int fix = 0; unsigned char hdop = 0, hdg = 0, pos_hdg = 0;
            short spd = 0, alt10 = 0, pos_spd = 0;
            unsigned short yr = 0; unsigned char mo = 0, dy = 0, hr = 0, mn = 0, sc = 0;
            if (g_gps_mtx_ready) pthread_mutex_lock(g_gps_mtx);
            valid = g_gps_raw.valid;
            if (valid) {
                at_ms = g_gps_raw.at_ms; fix = g_gps_raw.fix; hdop = g_gps_raw.hdop;
                spd = g_gps_raw.spd; hdg = g_gps_raw.hdg; alt10 = g_gps_raw.alt10;
                yr = g_gps_raw.yr; mo = g_gps_raw.mo; dy = g_gps_raw.dy;
                hr = g_gps_raw.hr; mn = g_gps_raw.mn; sc = g_gps_raw.sc;
            }
            pos_ok = g_pos_raw.valid;
            pos_hold = !pos_ok && pos_hold_take(now, &log_hold);
            if (pos_ok || pos_hold) { pos_spd = g_pos_raw.spd; pos_hdg = g_pos_raw.hdg; }
            hold_age = now - g_pos_raw.at_ms;
            int raw_ok = valid && (unsigned long)(now - at_ms) <= 5000UL;
            gps_fill_loc(&loc, lat, lon,
                         pos_ok, pos_hold, pos_spd, pos_hdg,
                         raw_ok, fix, hdop, spd, hdg, alt10, yr, mo, dy, hr, mn, sc);
            g_loc_sent.onloc_ms = now;
            int dup = g_loc_sent.valid && (unsigned long)(now - g_loc_sent.at_ms) < 250UL &&
                      loc_same(&g_loc_sent.loc, &loc);
            if (!dup) {
                g_loc_sent.valid = 1;
                g_loc_sent.at_ms = now;
                g_loc_sent.loc = loc;
            }
            if (g_gps_mtx_ready) pthread_mutex_unlock(g_gps_mtx);
            if (log_hold) log_pos_hold(pos_hdg, hold_age);
            if (!dup) g_cp_location(&loc);
        } else if (g_cp_input) {
            g_cp_input(CICPLAY_IN_LOCATION, lat, lon);
        }
    }
}
/* ======================= steering-wheel / panel skip keys -> phone ======================= */
/* AAPlugin's hook (see its notes): HmiMain exports the key proxy classes by name and
 * the plugin replaces entry 8 (the message handler) of their vtables, in HmiMain's
 * writable data (no code is patched):
 *   CPxyControlElementsMFL::CSearchSwitch1   steering-wheel search keys
 *   CPxyCECenterStack::CPushButtonSkip       |<< >>| under the CD/DVD slot
 * While CarPlay's audio (0x80) is the source the keys are CarPlay's alone: the hook decodes the message itself as
 * HmiMain's handler does, without its listeners (key_quiet below), reads the key state with the class getter
 * (1 / 2 = pressed, 0 = released, every state arrives twice; steering wheel: 1 = next, 2 = previous, panel: 1 =
 * previous, 2 = next) and sends it to the phone as airplay_button NEXT / PREVIOUS, down then up on release;
 * duplicates are dropped. On any other source HmiMain's handler runs and the phone gets nothing.
 * Safety: only with a known HmiMain profile, only if the vtable entry still holds
 * HmiMain's own handler and the first 12 bytes of the getter match; installed at a
 * Connect (never at create) and given back when the session ends and in destroy.
 * AAPlugin hooks the same entries (once per boot, at its first Connect, only if the
 * entry holds HmiMain's handler) and keeps them until it is unloaded; its hook calls
 * HmiMain's handler itself, then sends the key to the phone only while its own session
 * runs. So a session that finds another plugin's hook in the entry goes in front of it
 * (key_next): what CarPlay does not take goes to that hook, which gives it to HmiMain;
 * what CarPlay takes is decoded with HmiMain's own functions (key_quiet_*). At the end
 * of the session the entry gets back what was in it (AAPlugin's hook, or HmiMain's
 * handler, which AAPlugin then finds at its first Connect). AAPlugin does not get the
 * keys in a boot where its first Connect falls inside a CarPlay session.
 * AAPlugin's own restore (keys_restore, called from aap_destroy) writes HmiMain's handler back unconditionally,
 * without checking that the entry still holds its hook. So if ours is in front of AAPlugin's when AAPlugin is
 * unloaded, our hook is overwritten with HmiMain's handler, never with a pointer into an unloaded plugin; our
 * restore then finds the entry no longer ours and leaves it. This design relies on that. */
typedef int (*MsgHandler)(void*, void*);
typedef void (*KeyGetter)(void*, int*);
static const unsigned long kKeyGetterSig[3] = {0x2f962f86UL, 0x2fe62fc6UL, 0xc70e4f22UL};
struct KeyHook {
    const char* vtable; unsigned long orig, getter; MsgHandler hook;
    unsigned long* slot; const char* tag;
};
static int key_hook_mfl(void*, void*);
static int key_hook_panel(void*, void*);
static KeyHook g_kh[2] = {
    {"_ZTVN22CPxyControlElementsMFL14CSearchSwitch1E", 0x08ba0bb0UL, 0x08ba0b60UL, &key_hook_mfl, 0, "KEY mfl"},
    {"_ZTVN17CPxyCECenterStack15CPushButtonSkipE", 0x08b935dcUL, 0x08b9358cUL, &key_hook_panel, 0, "KEY panel"},
};
static int g_keys_xlat = 0, g_key_held = 0;
/* The entry's value when our hook went in, if it was another plugin's hook (else 0: HmiMain's handler, g_kh.orig).
 * Kept after the session: if that hook went in front of ours, it may still call ours. */
static unsigned long g_kh_next[2] = {0, 0};
static int g_kh_in_next[2] = {0, 0};   /* HMI thread: inside g_kh_next (a hook that calls ours back gets HmiMain's) */
static int key_next(int which, void* self, void* msg) {
    unsigned long f = g_kh_next[which];
    if (!f || g_kh_in_next[which]) return ((MsgHandler)g_kh[which].orig)(self, msg);
    g_kh_in_next[which] = 1;
    int rc = ((MsgHandler)f)(self, msg);
    g_kh_in_next[which] = 0;
    return rc;
}
/* ---- a key proxy's message without HmiMain's listeners ----
 * HmiMain's handler for a status message (byte msg+8 == 12) is valid(this, 0); decode(msg, this+124[, n]); valid(this,
 * 1); notify(this+80, this); notify(this+112, this) (ptt_scan.h finds the three functions). The listeners behind the
 * two notify calls are what reacts in the car (the cluster's list and its "AUX active" message, BMW's own players,
 * BMW voice control). While CarPlay takes a key the hook calls valid / decode / valid itself and no notify, as
 * mfl_btn_hook does for the voice and telephone keys. A press stays with whoever took it until its release, for each
 * proxy instance (one message reaches several): a key BMW saw go down is BMW's until it comes up, and ours likewise. */
struct QuietInst { const void* self; unsigned char bmw_down, own_down; };
struct KeyQuiet { unsigned long valid, decode; int dec_n; QuietInst inst[4]; };
static QuietInst* key_quiet_inst(KeyQuiet* q, const void* self) {
    for (int i = 0; i < 4; ++i) if (q->inst[i].self == self) return &q->inst[i];
    for (int i = 0; i < 4; ++i) if (!q->inst[i].self) { q->inst[i].self = self; return &q->inst[i]; }
    return 0;                                              /* more instances than expected: HmiMain's */
}
/* This status message is ours to decode, given whether CarPlay would take the key now. */
static int key_quiet_take(KeyQuiet* q, QuietInst* in, int take_now) {
    if (!q->valid || !q->decode || !in || in->bmw_down) return 0;
    return in->own_down || take_now;
}
/* What HmiMain's handler does but the notify calls: 1, or 0 when decode refuses the message (as the handler). */
static int key_quiet_decode(const KeyQuiet* q, void* self, void* msg) {
    typedef void (*Valid)(void*, int);
    typedef int (*Decode3)(void*, void*, int);
    typedef int (*Decode2)(void*, void*);
    ((Valid)q->valid)(self, 0);
    int ok = q->dec_n == PTT_DEC_2ARG ? ((Decode2)q->decode)(msg, (char*)self + 124)
                                      : ((Decode3)q->decode)(msg, (char*)self + 124, q->dec_n);
    if (!ok) return 0;
    ((Valid)q->valid)(self, 1);
    return 1;
}
static void key_quiet_note(QuietInst* in, int ours, int down) {
    if (!in) return;
    in->own_down = (unsigned char)(ours && down);
    in->bmw_down = (unsigned char)(!ours && down);
}
static void key_quiet_reset(KeyQuiet* q) {
    for (int i = 0; i < 4; ++i) { q->inst[i].self = 0; q->inst[i].bmw_down = 0; q->inst[i].own_down = 0; }
}
/* The functions of the handler at h (dec_n as in ptt_scan_dec); none found: valid = 0 and HmiMain's handler runs. */
static void key_quiet_find(KeyQuiet* q, unsigned long h, int dec_n, const char* tag) {
    PttFns f = {0, 0, 0};
    int why = h ? ptt_scan_dec((const unsigned char*)h, PTT_SCAN_BYTES, h, &f, dec_n) : PTT_SCAN_NO_CALLS;
    q->valid = 0; q->decode = 0; q->dec_n = dec_n; key_quiet_reset(q);
    if (why == PTT_SCAN_OK) { q->valid = f.valid; q->decode = f.decode; }
    char t[160]; unsigned n = put_str(t, 0, tag);
    n = put_str(t, n, why == PTT_SCAN_OK ? ": CarPlay's while it is the source, valid " : ": HmiMain's handler always runs, scan");
    if (why == PTT_SCAN_OK) { n = put_hex(t, n, f.valid); n = put_str(t, n, " decode "); n = put_hex(t, n, f.decode); }
    else { n = put_str(t, n, " "); n = put_int(t, n, why); }
    t[n] = 0; clog(t);
}
static KeyQuiet g_kq[2];
/* CarPlay's audio is the source: 0x80 ours and not gone from the connection table. */
static int cp_is_source() {
    return g_cp_input && g_cp_busy && g_cp_busy() && media_held() && !g_ent_gone_ms;
}
static void key_forward(int v) {
    if (!g_cp_input) return;
    int button = v == 1 ? AP_BUTTON_NEXT : v == 2 ? AP_BUTTON_PREVIOUS : -1;
    if (button < 0) {                                      /* released */
        if (v == 0 && g_key_held) { g_cp_input(CICPLAY_IN_BUTTON, g_key_held - 1, 0); g_key_held = 0; }
        return;
    }
    if (button + 1 == g_key_held) return;                  /* repeated state */
    if (g_key_held) g_cp_input(CICPLAY_IN_BUTTON, g_key_held - 1, 0);
    g_cp_input(CICPLAY_IN_BUTTON, button, 1);
    g_key_held = button + 1;
}
/* ---------------- configurable button mappings (CPLSET/buttons.txt) ---------------- */
static CplButtonConfig g_btn_cfg;
static int g_btn_cfg_init = 0;
static const CplButtonConfig* btn_cfg() {
    if (!g_btn_cfg_init) { cpl_buttons_defaults(&g_btn_cfg); g_btn_cfg_init = 1; }
    return &g_btn_cfg;
}
static void btn_cfg_on_err(void*, unsigned line_no, int err, const char* key, const char* val) {
    char b[160]; unsigned n = put_str(b, 0, "[cpl.buttons.bad_line] line ");
    n = put_int(b, n, (int)line_no); n = put_str(b, n, " err="); n = put_int(b, n, err);
    n = put_str(b, n, " "); n = put_str(b, n, key ? key : "");
    if (val && val[0]) { n = put_str(b, n, "="); n = put_str(b, n, val); }
    b[n] = 0; clog(b);
}
static void buttons_load() {
    cpl_buttons_defaults(&g_btn_cfg);
    g_btn_cfg_init = 1;
    int fd = open(CPL_BUTTONS_TXT, 0 /* O_RDONLY */, 0);
    if (fd < 0) {
        if (g_logs) clog("buttons: defaults (no " CPL_BUTTONS_TXT ")");
        return;
    }
    static char buf[8192];
    unsigned total = 0;
    while (total + 1 < sizeof buf) {
        int r = read(fd, buf + total, (unsigned)(sizeof buf - 1 - total));
        if (r <= 0) break;
        total += (unsigned)r;
    }
    close(fd);
    buf[total] = 0;
    CplButtonParseStats st;
    cpl_buttons_parse(buf, total, &g_btn_cfg, &st, &btn_cfg_on_err, 0);
    if (g_logs) {
        static char b[1024]; unsigned n = put_str(b, 0, "buttons: loaded " CPL_BUTTONS_TXT " (applied=");
        n = put_int(b, n, (int)st.applied); n = put_str(b, n, " err="); n = put_int(b, n, (int)st.errors);
        n = put_str(b, n, ")"); b[n] = 0; clog(b);
        n = put_str(b, 0, "buttons:");
        for (int i = 0; i < CPL_BTN_COUNT && n + 40 < sizeof b; ++i) {
            if (g_btn_cfg.action[i] == CPL_ACT_PAIR) continue;             /* as its pair, logged above */
            n = put_str(b, n, " "); n = put_str(b, n, cpl_button_name(i));
            n = put_str(b, n, "="); n = put_str(b, n, cpl_action_name(g_btn_cfg.action[i]));
        }
        b[n] = 0; clog(b);
    }
    if (g_btn_cfg.action[CPL_BTN_MENU] != CPL_ACT_STOCK && !cpl_button_has_cic_home(&g_btn_cfg)) {
        clog("[cpl.buttons.no_cic_home] menu remapped with no button set to cic_home (use OEM exit icon or BACK to leave)");
    }
}
static int btn_action_hid(int act) {
    switch (act) {
    case CPL_ACT_SELECT: return AP_BUTTON_SELECT;
    case CPL_ACT_HOME: return AP_BUTTON_HOME;
    case CPL_ACT_BACK: return AP_BUTTON_BACK;
    case CPL_ACT_SIRI: return AP_BUTTON_SIRI;
    case CPL_ACT_PLAY_PAUSE: return AP_BUTTON_PLAY_PAUSE;
    case CPL_ACT_PLAY: return AP_BUTTON_PLAY;
    case CPL_ACT_PAUSE: return AP_BUTTON_PAUSE;
    case CPL_ACT_NEXT: return AP_BUTTON_NEXT;
    case CPL_ACT_PREV: return AP_BUTTON_PREVIOUS;
    case CPL_ACT_CALL_ACCEPT: return AP_BUTTON_CALL_ACCEPT;
    case CPL_ACT_CALL_END: return AP_BUTTON_CALL_END;
    case CPL_ACT_MUTE: return AP_BUTTON_MUTE;
    default: return -1;
    }
}
static int btn_action_ui(int act) {
    switch (act) {
    case CPL_ACT_MAPS: return CPL_UI_MAPS;
    case CPL_ACT_NOW_PLAYING: return CPL_UI_NOW_PLAYING;
    case CPL_ACT_PHONE: return CPL_UI_PHONE;
    case CPL_ACT_MUSIC: return CPL_UI_MUSIC;
    default: return -1;
    }
}
static void voice_ptt_kick() {
    /* 0x31 from the press on (voice_ptt_wanted); the executor worker may be idle (picture hidden): wake it.
       On the HMI thread (where the executor's jobs run) issue the 0x31 request immediately from the key handler
       rather than waiting in the executor queue, which can be delayed by seconds under heavy SH4 load and cause
       the CIC to grant 0x31 after Siri has already closed the mic. Skip if inside auto_tick (avoid nested dispatch)
       or off the HMI thread (iba_before). */
    long now = mono_ms(); g_v_ptt_at = now ? now : 1;
    static int told_thread = 0;
    int here = g_iba_tid != -1 && pthread_self() == g_iba_tid && !g_in_auto_tick;
    if (!told_thread) {
        told_thread = 1;
        clog_val(here ? "voice key: on the HMI thread, 0x31 is asked from the key handler; thread"
                      : "voice key: not on the HMI thread (or before its first job), 0x31 goes through the executor; thread",
                 (int)pthread_self());
    }
    if (here) voice_tick(g_app, now);
    if (!hmi_post(JOB_VOICE)) clog("voice: Siri key, executor not woken (0x31 waits for the phone's mic)");
}
static void clog_btn_action(const char* src, const char* act_name, const char* edge, int rc) {
    if (!g_logs) return;
    char b[128]; unsigned n = 0;
    if (rc != 0) n = put_str(b, n, "[cpl.buttons.drop] ");
    n = put_str(b, n, "KEY "); n = put_str(b, n, src); n = put_str(b, n, " -> ");
    n = put_str(b, n, act_name);
    if (edge && edge[0]) { n = put_str(b, n, " "); n = put_str(b, n, edge); }
    if (rc != 0) { n = put_str(b, n, " not taken, rc="); n = put_int(b, n, rc); }
    b[n] = 0; clog(b);
}

static int dir_ready(int pair, int source);                /* below, beside the steering-wheel buttons */
static void key_send(int which, int v);
static int key_hook(int which, void* self, void* msg) {
    KeyQuiet* q = &g_kq[which];
    int pair = which == 0 ? CPL_BTN_MFL_SKIP : CPL_BTN_PANEL_SKIP;
    int on = cpl_button_pair_on(btn_cfg(), pair);
    QuietInst* in = on && *((const unsigned char*)msg + 8) == 12 ? key_quiet_inst(q, self) : 0;
    int ours = key_quiet_take(q, in, dir_ready(pair, cp_is_source()));
    int rc = ours ? key_quiet_decode(q, self, msg) : key_next(which, self, msg);
    if (!on || (ours && !rc)) return rc;
    int v = -1;
    ((KeyGetter)g_kh[which].getter)(self, &v);
    key_quiet_note(in, ours, v == 1 || v == 2);
    if (g_logs) {
        char t[64]; unsigned n = put_str(t, 0, g_kh[which].tag); n = put_str(t, n, ours ? " (CarPlay's)" : " (BMW's)");
        t[n] = 0; clog_val(t, v);
    }
    if (which == 1 && (v == 1 || v == 2)) v = 3 - v;      /* panel: 1 = previous, 2 = next */
    if (ours || v == 0) key_send(which, v);                /* a press we sent is let go however it ends */
    return rc;
}
static int key_hook_mfl(void* self, void* msg) { return key_hook(0, self, msg); }
static int key_hook_panel(void* self, void* msg) { return key_hook(1, self, msg); }

/* ---- steering wheel with a scroll wheel: mfl_wheel (turn, default skip), mfl_wheel_press (push, default play_pause) ---- */
/* mfl_roller.h: the proxies, their values and the checks. F-series wheels have it in place of the search keys. While 0x80
 * (AUX IN) is the source the cluster says "AUX active. Steer. wheel switch controls inactive!", as with any AUX source,
 * but the head unit still gets its messages. Down is next, as in a track list.
 * Turn (mfl_wheel=skip, mfl_wheel_inverted=1 turns it the other way round, or mfl_wheel_up / mfl_wheel_down): a tap of that direction's action once a flick, or one knob
 * step for every message with a step (knob). Push (mfl_wheel_press, held 700 ms or longer: mfl_wheel_hold): a tap of
 * its action on the release. A media action (play_pause, play, pause, next, prev) needs 0x80 ours and listed, no Siri
 * or call sound on and no skip key held; any other is gated as on the other steering-wheel buttons (btn_act_ready).
 * While the gates of both directions (of push and hold) are open the wheel is CarPlay's alone: the message is decoded
 * without HmiMain's listeners (key_quiet_*), so the cluster does not react. Otherwise HmiMain's handler
 * runs and the phone gets nothing. stock: that half is not hooked. No addresses per build: the handler is the vtable's
 * entry 8 (dlsym), and it and its getter must be the code mfl_roller.h describes, or there is no hook; if ptt_scan
 * does not find its functions, HmiMain's handler always runs first (and the phone still gets the wheel). */
static const char* const kRollerVtable[2] = {"_ZTVN22CPxyControlElementsMFL12CRotaryStepsE",
                                             "_ZTVN22CPxyControlElementsMFL12CRotaryPressE"};
static unsigned long* g_rol_slot[2] = {0, 0};
static unsigned long g_rol_orig[2] = {0, 0};       /* kept after restore: a call may still be on its way */
static Roller g_rol;                               /* .bss */
static KeyQuiet g_rol_q[2];
static int g_rol_logged = 0;
static int roller_source_ok() {
    return g_cp_input && g_cp_busy && g_cp_busy() && media_held() && g_ent_seen && !g_ent_gone_ms && g_v.st == V_IDLE &&
           !g_key_held;
}
static int act_ready(int act, int source);                 /* below, beside the other steering-wheel buttons */
static void roller_send(int push, int act);
static int roller_push_act(int held) { return (int)btn_cfg()->action[held ? CPL_BTN_MFL_WHEEL_HOLD : CPL_BTN_MFL_WHEEL_PRESS]; }
static int roller_on(int push) {
    return push ? roller_push_act(0) != CPL_ACT_STOCK || roller_push_act(1) != CPL_ACT_STOCK
                : cpl_button_pair_on(btn_cfg(), CPL_BTN_MFL_WHEEL);
}
static int roller_hook(int push, void* self, void* msg) {
    int op = *((const unsigned char*)msg + 8);             /* before the handler: 12 is a status message */
    int src = roller_source_ok();
    int ok = push ? act_ready(roller_push_act(0), src) && act_ready(roller_push_act(1), src)
                  : dir_ready(CPL_BTN_MFL_WHEEL, src);
    QuietInst* in = op == 12 ? key_quiet_inst(&g_rol_q[push], self) : 0;
    int ours = key_quiet_take(&g_rol_q[push], in, ok);
    int rc = ours ? key_quiet_decode(&g_rol_q[push], self, msg) : ((MsgHandler)g_rol_orig[push])(self, msg);
    if (op != 12 || rc != 1) return rc;
    const char* val = (const char*)self + 124;
    int raw = push ? *(const int*)val : (int)*(const unsigned char*)val;
    if (push) key_quiet_note(in, ours, raw == 1);
    if (g_rol_q[push].valid) ok = ours && ok;              /* sent only what BMW did not get, and only while still open */
    unsigned long now = (unsigned long)mono_ms();
    int act = push ? roller_push(&g_rol, self, raw, now) : roller_turn(&g_rol, self, (unsigned)raw, now);
    int send = CPL_ACT_STOCK;
    if (push) { if (act) send = roller_push_act(act == ROLLER_LONG_PUSH); }
    else if (g_rol.step) {
        send = cpl_button_dir_action(btn_cfg(), CPL_BTN_MFL_WHEEL, g_rol.step > 0);
        if (!act && send != CPL_ACT_KNOB_RIGHT && send != CPL_ACT_KNOB_LEFT) send = CPL_ACT_STOCK;   /* this flick is sent */
    }
    if (g_logs && g_rol_logged < 400) {
        char t[128]; unsigned n = put_str(t, 0, push ? "KEY roller push=" : "KEY roller turn="); n = put_int(t, n, raw);
        n = put_str(t, n, " proxy="); n = put_hex(t, n, (unsigned long)self);
        n = put_str(t, n, act == ROLLER_DOWN ? " down" : act == ROLLER_UP ? " up"
                        : act == ROLLER_SHORT_PUSH ? " short push" : act == ROLLER_LONG_PUSH ? " long push" : " -");
        if (send != CPL_ACT_STOCK) { n = put_str(t, n, " "); n = put_str(t, n, cpl_action_name(send)); }
        n = put_str(t, n, ours ? " (CarPlay's)" : ok ? " (BMW's too)" : " (BMW's)"); t[n] = 0; clog(t);
        ++g_rol_logged;
    }
    if (ok && send != CPL_ACT_STOCK) roller_send(push, send);
    return rc;
}
static int roller_hook_turn(void* self, void* msg) { return roller_hook(0, self, msg); }
static int roller_hook_push(void* self, void* msg) { return roller_hook(1, self, msg); }
static void roller_install(void* self) {
    for (int k = 0; k < 2; ++k) {
        if (g_rol_slot[k]) continue;
        if (!roller_on(k)) {
            clog(k ? "roller push hook disabled by config (stock)" : "roller turn hook disabled by config (stock)");
            continue;
        }
        unsigned long* vt = self ? (unsigned long*)dlsym(self, kRollerVtable[k]) : 0;
        unsigned long* slot = vt ? vt + 8 : 0;             /* vtable symbol + 32 bytes */
        unsigned long h = slot ? *slot : 0;
        int ok = h >= 0x08040000UL + ROLLER_GETTER_BYTES && h < 0x0a000000UL && !(h & 1) &&
                 roller_code_ok((const unsigned short*)h, k);
        if (ok) {
            key_quiet_find(&g_rol_q[k], h, k ? 3 : PTT_DEC_2ARG, k ? "roller push" : "roller turn");
            g_rol_orig[k] = h; g_rol_slot[k] = slot;
            *slot = (unsigned long)(k ? &roller_hook_push : &roller_hook_turn);   /* one aligned store */
        }
        clog_val(k ? "roller push hook" : "roller turn hook", ok ? 1 : (int)h);
    }
    g_rol_logged = 0;
}
static void roller_restore() {
    for (int k = 0; k < 2; ++k) {
        if (!g_rol_slot[k]) continue;
        if (*g_rol_slot[k] == (unsigned long)(k ? &roller_hook_push : &roller_hook_turn)) *g_rol_slot[k] = g_rol_orig[k];
        g_rol_slot[k] = 0;
        key_quiet_reset(&g_rol_q[k]);
    }
    g_rol.down = 0;
}

/* ---- steering-wheel single-button hooks (CPTTButton1 + CTelephoneButton) ----
 * Both proxies share the same SH4 handler layout (ptt_scan.h, no build table):
 *   valid(this,0) -> decode(msg, this+124, 3) -> valid(this,1) -> notify(this+80, this) -> notify(this+112, this)
 * Defaults:
 *   - mfl_voice (CPTTButton1): siri (while CarPlay is shown or voice 0x31 is active; BMW voice otherwise)
 *   - mfl_tel (CTelephoneButton): call (answer/end active CarPlay call even when hidden/camera,
 *     open CarPlay Phone when idle while CarPlay is shown; BMW phone otherwise)
 * Any single-button action from CPLSET/buttons.txt can be assigned to either button (or stock to disable). */
/* handler: what the hook calls for a message CarPlay does not take: HmiMain's handler (stock), or another plugin's hook
 * that was in the entry (AAPlugin hooks the voice key at its first Connect and keeps it; its hook calls HmiMain's
 * handler while its own session does not run). f: HmiMain's functions, found in stock (ptt_scan). */
struct PttFnsAt { unsigned long handler, stock; PttFns f; };
struct MflBtnState {
    PttFnsAt fns;
    const PttFnsAt* volatile b;
    unsigned long* slot;
    int in_next;         /* HMI thread: inside handler (a hook that calls ours back gets stock) */
    int swallowed;       /* press consumed by CarPlay (also consume release) */
    int held_btn_p1;     /* AP_BUTTON_* + 1 sent down, 0 = none */
    int cic_home_armed;  /* fire CIC Home on release */
    int cic_down;        /* last value the original handler decoded (stock CIC) */
};
static const char kPttVtable[] = CPL_PTT_VTABLE_SYM;
static const char kTelVtable[] = "_ZTVN22CPxyControlElementsMFL16CTelephoneButtonE";
static MflBtnState g_ptt;
static MflBtnState g_tel;
static int tel_call_state() { return g_cp_call_state ? g_cp_call_state() : CPL_CALL_IDLE; }
static int tui_code_ptr(unsigned long a) {
#ifdef __SH__
    if (a & 1UL) return 0;
#endif
    return a >= 0x08000000UL && a < 0x0a000000UL;
}
static int g_tk_appmgr_ready();
/* Whether CarPlay takes a steering-wheel button set to act now. */
static int btn_act_ready(int act) {
    if (act == CPL_ACT_STOCK) return 0;
    if (act == CPL_ACT_CIC_HOME) return g_tk_appmgr_ready() && g_live_disp && !g_cam;
    if (!g_cp_input) return 0;
    if (act == CPL_ACT_SIRI) return voice_lib() && voice_session() && (g_live_disp || g_v.st != V_IDLE);
    if (!g_cp_busy || !g_cp_busy()) return 0;
    if (act == CPL_ACT_CALL) return tel_call_state() != CPL_CALL_IDLE || (g_live_disp && !g_cam);
    if (act == CPL_ACT_CALL_ONLY) return tel_call_state() != CPL_CALL_IDLE;
    if (act == CPL_ACT_CALL_ACCEPT || act == CPL_ACT_CALL_END || act == CPL_ACT_MUTE)
        return tel_call_state() != CPL_CALL_IDLE || (g_live_disp && !g_cam);
    if (act == CPL_ACT_PLAY_PAUSE || act == CPL_ACT_PLAY || act == CPL_ACT_PAUSE ||
        act == CPL_ACT_NEXT || act == CPL_ACT_PREV)
        return 1;
    return g_live_disp && !g_cam;
}
static int mfl_btn_take(const MflBtnState* st, int btn_id) {
    int act = (int)btn_cfg()->action[btn_id];
    if (act == CPL_ACT_STOCK || st->cic_down) return 0;
    if (st->swallowed) return 1;
    return btn_act_ready(act);
}
static void mfl_btn_release_held(MflBtnState* st, const char* tag, const char* why) {
    int held = st->held_btn_p1;
    st->swallowed = 0;
    st->held_btn_p1 = 0;
    st->cic_home_armed = 0;
    if (!held) return;
    int btn = held - 1;
    int rc = g_cp_input ? g_cp_input(CICPLAY_IN_BUTTON, btn, 0) : -1;
    if (g_logs) {
        char b[128]; unsigned n = put_str(b, 0, "KEY "); n = put_str(b, n, tag);
        n = put_str(b, n, " -> btn "); n = put_int(b, n, btn); n = put_str(b, n, " up (");
        n = put_str(b, n, why); n = put_str(b, n, "), rc"); b[n] = 0; clog_val(b, rc);
    }
}
static void btn_press_act(MflBtnState* st, int act, const char* tag) {
    st->swallowed = 1;
    if (act == CPL_ACT_KNOB_RIGHT || act == CPL_ACT_KNOB_LEFT) {          /* one step a press */
        int rc = g_cp_input(CICPLAY_IN_KNOB, act == CPL_ACT_KNOB_RIGHT ? 1 : -1, 0);
        clog_btn_action(tag, cpl_action_name(act), "", rc);
        return;
    }
    if (act == CPL_ACT_CIC_HOME) {
        st->cic_home_armed = 1;
        clog_btn_action(tag, "cic_home", "down (on release)", 0);
        return;
    }
    if (act == CPL_ACT_CALL || act == CPL_ACT_CALL_ONLY) {
        int cs = tel_call_state();
        if (cs == CPL_CALL_ACTIVE) {
            int rc = g_cp_input(CICPLAY_IN_BUTTON, AP_BUTTON_CALL_END, 1);
            if (rc == 0) st->held_btn_p1 = AP_BUTTON_CALL_END + 1;
            clog_btn_action(tag, "call_end", "down", rc);
        } else if (cs == CPL_CALL_RINGING) {
            int rc = g_cp_input(CICPLAY_IN_BUTTON, AP_BUTTON_CALL_ACCEPT, 1);
            if (rc == 0) st->held_btn_p1 = AP_BUTTON_CALL_ACCEPT + 1;
            clog_btn_action(tag, "call_accept", "down", rc);
        } else if (act == CPL_ACT_CALL) {
            int rc = g_cp_input(CICPLAY_IN_REQUEST_UI, CPL_UI_PHONE, 0);
            clog_btn_action(tag, "phone", "", rc);
        }
        return;
    }
    int ui_id = btn_action_ui(act);
    if (ui_id >= 0) {
        int rc = g_cp_input(CICPLAY_IN_REQUEST_UI, ui_id, 0);
        clog_btn_action(tag, cpl_action_name(act), "", rc);
        return;
    }
    int hid = btn_action_hid(act);
    if (hid >= 0) {
        int rc = g_cp_input(CICPLAY_IN_BUTTON, hid, 1);
        if (rc == 0) {
            st->held_btn_p1 = hid + 1;
            if (hid == AP_BUTTON_SIRI) voice_ptt_kick();
        }
        clog_btn_action(tag, cpl_action_name(act), "down", rc);
    }
}
static void mfl_btn_up(MflBtnState* st, const char* tag) {
    int do_cic_home = st->cic_home_armed;
    mfl_btn_release_held(st, tag, "key up");
    if (do_cic_home) {
        int here = g_iba_tid != -1 && pthread_self() == g_iba_tid && !g_in_auto_tick;
        if (here) tui_go_cic_home("mfl -> CIC Home");
        else if (!hmi_post(JOB_CIC_HOME)) clog("[cpl.buttons.drop] mfl cic_home: executor not woken");
    }
}
static int mfl_btn_hook(MflBtnState* st, int btn_id, const char* tag, const char* cic_tag, void* self, void* msg) {
    const PttFnsAt* b = st->b;
    int status = *((const unsigned char*)msg + 8) == 12;
    if (!status || !mfl_btn_take(st, btn_id)) {
        int rc;
        if (st->in_next || b->handler == b->stock) rc = ((MsgHandler)b->stock)(self, msg);
        else { st->in_next = 1; rc = ((MsgHandler)b->handler)(self, msg); st->in_next = 0; }
        if (status) {
            int v = *((const unsigned char*)self + 124);
            if (v != st->cic_down) { st->cic_down = v; clog_val(cic_tag, v); }
        }
        return rc;
    }
    typedef void (*Valid)(void*, int);
    typedef int (*Decode)(void*, void*, int);
    ((Valid)b->f.valid)(self, 0);
    if (!((Decode)b->f.decode)(msg, (char*)self + 124, 3)) return 0;   /* as the original */
    ((Valid)b->f.valid)(self, 1);
    int v = *((const unsigned char*)self + 124);
    if (v == 1 && !st->swallowed) {
        btn_press_act(st, (int)btn_cfg()->action[btn_id], tag);
    } else if (v == 0 && st->swallowed) {
        mfl_btn_up(st, tag);
    } else if (v != 0 && v != 1) {
        clog_val(tag, v);
    }
    return 1;
}
static int ptt_hook(void* self, void* msg) {
    return mfl_btn_hook(&g_ptt, CPL_BTN_MFL_VOICE, "ptt", "KEY ptt (BMW voice control)", self, msg);
}
static int tel_hook(void* self, void* msg) {
    return mfl_btn_hook(&g_tel, CPL_BTN_MFL_TEL, "tel_mfl", "KEY tel_mfl (BMW phone)", self, msg);
}
/* stock_path: where HmiMain's handler is remembered (0: not remembered). Another plugin's hook in the entry (AAPlugin's
 * voice-key hook, kept from its first Connect until it is unloaded) cannot be scanned; with the handler remembered from
 * an earlier session or by CPPlugin.so at boot (ptt_stock.h), ours goes in front of that hook (fns.handler) and decodes with
 * HmiMain's functions found in the remembered handler. Without it: no hook, as before. */
static void mfl_btn_install(MflBtnState* st, int btn_id, const char* vtable_sym, MsgHandler hook_fn,
                            void* self, const char* name, const char* no_vt_code, const char* bad_h_code,
                            const char* stock_path) {
    if (st->slot) return;
    int act = (int)btn_cfg()->action[btn_id];
    char t[192]; unsigned n;
    if (act == CPL_ACT_STOCK) {
        n = put_str(t, 0, name); n = put_str(t, n, " hook disabled by config (stock)"); t[n] = 0; clog(t);
        return;
    }
    if (act == CPL_ACT_SIRI && !voice_lib()) {
        n = put_str(t, 0, name); n = put_str(t, n, ": libcicplay without voice -> no hook"); t[n] = 0; clog(t);
        return;
    }
    unsigned long* vt = self ? (unsigned long*)dlsym(self, vtable_sym) : 0;
    unsigned long* slot = vt ? vt + 8 : 0;                 /* vtable symbol + 32 bytes */
    unsigned long h = slot ? *slot : 0;
    if (h && h == (unsigned long)hook_fn && st->b) {       /* ours, given back by a hook that went in front of it */
        st->slot = slot;
        n = put_str(t, 0, name); n = put_str(t, n, " hook still in the entry"); t[n] = 0; clog(t);
        return;
    }
    PttFns f = {0, 0, 0};
    unsigned long stock = h, next = 0, c = 0;
    int other_hook = 0;                                    /* the entry holds another plugin's hook (not HmiMain code) */
    int why = tui_code_ptr(h) ? ptt_scan((const unsigned char*)h, PTT_SCAN_BYTES, h, &f) : -1;
    if (why == PTT_SCAN_OK) {
        if (stock_path) stock_save(stock_path, vt, h);
    } else if (stock_path && vt && h && !(h & 1UL)) {
        other_hook = !tui_code_ptr(h);
        c = stock_load(stock_path, vt);
        if (c && c != h && tui_code_ptr(c) && ptt_scan((const unsigned char*)c, PTT_SCAN_BYTES, c, &f) == PTT_SCAN_OK) {
            stock = c; next = h; why = PTT_SCAN_OK;
        }
    }
    if (why < 0 && other_hook && !c) {                     /* HmiMain's handler not remembered yet */
        n = put_str(t, 0, name);
        n = put_str(t, n, ": stock handler not known yet (another plugin hooked first) - key left to it this boot: entry ");
        n = put_hex(t, n, h); t[n] = 0; clog(t);
        return;
    }
    if (why < 0) {
        n = put_str(t, 0, no_vt_code); n = put_str(t, n, " "); n = put_str(t, n, name);
        n = put_str(t, n, " hook disabled: vtable "); n = put_hex(t, n, (unsigned long)vt);
        n = put_str(t, n, " entry "); n = put_hex(t, n, h); t[n] = 0; clog(t);
        return;
    }
    if (why != PTT_SCAN_OK) {
        n = put_str(t, 0, bad_h_code); n = put_str(t, n, " "); n = put_str(t, n, name);
        n = put_str(t, n, " hook disabled: handler "); n = put_hex(t, n, h);
        n = put_str(t, n, " why "); n = put_int(t, n, why); t[n] = 0; clog(t);
        if (g_logs) {
            const unsigned long* c = (const unsigned long*)h;
            n = put_str(t, 0, name); n = put_str(t, n, " handler:");
            for (unsigned i = 0; i < 16; ++i) { t[n++] = ' '; n = put_hex(t, n, c[i]); }
            t[n] = 0; clog(t);
        }
        return;
    }
    /* field by field: avoid 12-byte struct copy sfunc (__movstrSI12_i4) on SH4 */
    st->fns.handler = next ? next : stock; st->fns.stock = stock;
    st->fns.f.valid = f.valid; st->fns.f.decode = f.decode; st->fns.f.notify = f.notify;
    st->in_next = 0;
    st->b = &st->fns; st->slot = slot; *slot = (unsigned long)hook_fn;   /* one aligned store */
    n = put_str(t, 0, name); n = put_str(t, n, " hook installed (-> "); n = put_str(t, n, cpl_action_name(act));
    n = put_str(t, n, "): handler "); n = put_hex(t, n, stock);
    n = put_str(t, n, " valid "); n = put_hex(t, n, f.valid); n = put_str(t, n, " decode "); n = put_hex(t, n, f.decode);
    n = put_str(t, n, " notify "); n = put_hex(t, n, f.notify); t[n] = 0; clog(t);
    if (next) {
        n = put_str(t, 0, name); n = put_str(t, n, ": in front of another plugin's hook "); n = put_hex(t, n, next);
        n = put_str(t, n, " (HmiMain's handler remembered)"); t[n] = 0; clog(t);
    }
}
static void mfl_btn_restore(MflBtnState* st, MsgHandler hook_fn, const char* tag) {
    if (st->slot) {
        if (*st->slot == (unsigned long)hook_fn) *st->slot = st->b->handler;
        st->slot = 0;
    }
    if (st->swallowed || st->held_btn_p1) mfl_btn_release_held(st, tag, "session end");
    st->cic_down = 0;
}
static void ptt_install(void* self) {
    mfl_btn_install(&g_ptt, CPL_BTN_MFL_VOICE, kPttVtable, &ptt_hook, self, "ptt",
                    "[cpl.ptt.no_vtable]", "[cpl.ptt.bad_handler]", CPL_PTT_STOCK);
}
static void ptt_restore() { mfl_btn_restore(&g_ptt, &ptt_hook, "ptt"); }
static void tel_install(void* self) {
    mfl_btn_install(&g_tel, CPL_BTN_MFL_TEL, kTelVtable, &tel_hook, self, "tel",
                    "[cpl.tel.no_vtable]", "[cpl.tel.bad_handler]", 0);
}
static void tel_restore() { mfl_btn_restore(&g_tel, &tel_hook, "tel_mfl"); }
/* ---- inputs with two directions, the scroll wheel's push, and the keys of CarPlay's page: any action ---- */
static int act_is_media(int act) {
    return act == CPL_ACT_PLAY_PAUSE || act == CPL_ACT_PLAY || act == CPL_ACT_PAUSE || act == CPL_ACT_NEXT || act == CPL_ACT_PREV;
}
/* CarPlay could act on it now; source: CarPlay's audio is the one playing, which the media actions need.
 * stock has nothing to wait for. */
static int act_ready(int act, int source) {
    if (act == CPL_ACT_STOCK) return 1;
    return act_is_media(act) ? source : btn_act_ready(act);
}
/* Both directions: the message has to be taken from BMW before its direction is known. */
static int dir_ready(int pair, int source) {
    return act_ready(cpl_button_dir_action(btn_cfg(), pair, 0), source) &&
           act_ready(cpl_button_dir_action(btn_cfg(), pair, 1), source);
}
static MflBtnState g_rol_btn, g_key_btn[2], g_page_btn[CPL_BTN_TILT_RIGHT - CPL_BTN_KNOB_PRESS + 1], g_knob_btn;
/* The scroll wheel (roller_hook): down and up at once. */
static void roller_send(int push, int act) {
    const char* tag = push ? "roller push" : "roller turn";
    btn_press_act(&g_rol_btn, act, tag);
    mfl_btn_up(&g_rol_btn, tag);
}
/* A skip key's state: 1 = next pressed, 2 = previous pressed, 0 = released (every state arrives twice). */
static void key_send(int which, int v) {
    MflBtnState* st = &g_key_btn[which];
    const char* tag = which ? "skip panel" : "skip mfl";
    if (v == 0) {
        if (g_key_held) key_forward(0);
        if (st->swallowed) mfl_btn_up(st, tag);
        return;
    }
    if (v != 1 && v != 2) return;
    int act = cpl_button_dir_action(btn_cfg(), which ? CPL_BTN_PANEL_SKIP : CPL_BTN_MFL_SKIP, v == 2);
    if (act == CPL_ACT_NEXT || act == CPL_ACT_PREV) { key_forward(act == CPL_ACT_NEXT ? 1 : 2); return; }
    if (act == CPL_ACT_STOCK || st->swallowed || !act_ready(act, cp_is_source())) return;
    btn_press_act(st, act, tag);
}
/* Knob, its push, BACK and the tilts, which HmiMain gives CarPlay's page while it is shown: 1 = done here, 0 = the
 * default (cp_forward_key). stock: nothing is sent, the car has no use for them on this page. */
static int page_key(unsigned key, int steps, int down) {
    if (key == 13 || key == 14) {
        int act = cpl_button_dir_action(btn_cfg(), CPL_BTN_KNOB, key == 14);
        if (act == CPL_ACT_KNOB_RIGHT || act == CPL_ACT_KNOB_LEFT) {
            g_cp_input(CICPLAY_IN_KNOB, act == CPL_ACT_KNOB_RIGHT ? steps : -steps, 0);
        } else if (act != CPL_ACT_STOCK && btn_act_ready(act)) {
            btn_press_act(&g_knob_btn, act, "knob");
            mfl_btn_up(&g_knob_btn, "knob");
        }
        return 1;
    }
    int btn = cpl_button_from_page_key(key);
    if (btn < 0) return 0;
    int act = (int)btn_cfg()->action[btn];
    if (act == CPL_ACT_PAN || (btn == CPL_BTN_KNOB_PRESS && act == CPL_ACT_SELECT) ||
        (btn == CPL_BTN_BACK && act == CPL_ACT_BACK)) return 0;
    if (act == CPL_ACT_CIC_HOME && !g_tk_appmgr_ready()) return 0;        /* it could not leave: keep the default */
    MflBtnState* st = &g_page_btn[btn - CPL_BTN_KNOB_PRESS];
    const char* tag = cpl_button_name(btn);
    if (!down) { if (st->swallowed) mfl_btn_up(st, tag); return 1; }
    if (act != CPL_ACT_STOCK && !st->swallowed && btn_act_ready(act)) btn_press_act(st, act, tag);
    return 1;
}
static void page_keys_release(const char* why) {
    for (int i = 0; i <= CPL_BTN_TILT_RIGHT - CPL_BTN_KNOB_PRESS; ++i) {
        MflBtnState* st = &g_page_btn[i];
        if (st->swallowed || st->held_btn_p1) mfl_btn_release_held(st, cpl_button_name(CPL_BTN_KNOB_PRESS + i), why);
    }
}

/* ---- TerminalUI hardkeys (MENU, OPTION, MEDIA, RADIO, TEL, NAV) ----
 * Runtime-resolved with no per-build address tables (tui_key_scan.h):
 *   - _ZTV23CTerminalUIInputHandler word 5 (+0x14): CTerminalUIInputHandler::handleKeyCode(
 *       this, keyCode, bPressed, bLong, int* steps), verified by tui_key_check_handler().
 *   - _ZN14CHmiMainMenuL615controllerEventEPK9CHmiEvent: scanned by tui_key_scan_appmgr() for
 *       CHmiApplicationManager::getInstance(); runtime-verified against
 *       _ZTV22CHmiApplicationManager + 8 and valid vtable +0x14 (setActiveApp(15)).
 *
 * Safety:
 *   - CHmiApplicationManager is always resolved (also used by the OEM exit icon).
 *   - If all 6 TUI hardkeys are configured to stock, _ZTV23CTerminalUIInputHandler is not hooked.
 *   - If CHmiApplicationManager resolution fails: MENU and any cic_home binding stay stock CIC so
 *     the user is never stranded without a CIC Home button; all other hardkeys still run.
 *   - Only active while CarPlay is shown on screen (g_live_disp && !g_cam). Outside CarPlay
 *     every key passes straight to HmiMain's original handler.
 *   - Installed at Connect (keys_install), restored at session end and destroy (keys_restore). */
static const char kTuiKeyVtable[] = "_ZTV23CTerminalUIInputHandler";
static const char kMainMenuCtrlEv[] = "_ZN14CHmiMainMenuL615controllerEventEPK9CHmiEvent";
static const char kAppMgrVtable[] = "_ZTV22CHmiApplicationManager";
enum {
    CIC_KEY_MENU   = 1,
    CIC_KEY_OPTION = 3,
    CIC_KEY_MEDIA  = 4,   /* CD / MEDIA hardkey */
    CIC_KEY_RADIO  = 5,   /* RADIO hardkey */
    CIC_KEY_TEL    = 6,   /* TEL hardkey */
    CIC_KEY_NAV    = 7,   /* NAV hardkey */
    CIC_APP_MAINMENU = 15
};
typedef int (*TuiKeyFn)(void*, unsigned, int, int, int*);
struct TuiKeyState {
    unsigned long orig;
    unsigned long* slot;
    unsigned long get_appmgr;
    unsigned long appmgr_vptr;
    int appmgr_ok;
};
struct TuiKeySlot {
    int swallowed;       /* press consumed by CarPlay (also consume release) */
    int held_btn_p1;     /* AP_BUTTON_* + 1 sent down, 0 = none */
    int cic_home_armed;  /* fire tui_go_cic_home() on release */
};
static TuiKeyState g_tk;
static TuiKeySlot g_tui_slots[CPL_BTN_TUI_COUNT];
static int g_tk_appmgr_ready() { return g_tk.appmgr_ok; }
static void tui_keys_release(const char* why) {
    page_keys_release(why);
    for (int i = 0; i < CPL_BTN_TUI_COUNT; ++i) {
        int held = g_tui_slots[i].held_btn_p1;
        g_tui_slots[i].swallowed = 0;
        g_tui_slots[i].held_btn_p1 = 0;
        g_tui_slots[i].cic_home_armed = 0;
        if (!held) continue;
        int btn = held - 1;
        int rc = g_cp_input ? g_cp_input(CICPLAY_IN_BUTTON, btn, 0) : -1;
        if (g_logs) {
            char b[112]; unsigned n = put_str(b, 0, "KEY "); n = put_str(b, n, cpl_button_name(i));
            n = put_str(b, n, " released ("); n = put_str(b, n, why); n = put_str(b, n, "), rc");
            b[n] = 0; clog_val(b, rc);
        }
    }
}
static int tui_go_cic_home(const char* why) {
    if (!g_tk.appmgr_ok || !g_tk.get_appmgr || !g_tk.appmgr_vptr) return 0;
    typedef void* (*GetAppMgr)();
    typedef void (*SetActiveApp)(void*, int);
    void* mgr = ((GetAppMgr)g_tk.get_appmgr)();
    if (!mgr || *(unsigned long*)mgr != g_tk.appmgr_vptr) {
        clog("[cpl.tui_key.appmgr_vptr] CIC Home aborted: appmgr vptr mismatch");
        return 0;
    }
    unsigned long fn = ((const unsigned long*)g_tk.appmgr_vptr)[5];
    if (!tui_code_ptr(fn)) {
        clog("[cpl.tui_key.appmgr_fn] CIC Home aborted: bad setActiveApp slot");
        return 0;
    }
    tilt_release(why);
    tui_keys_release(why);
    g_live_user = 0; g_focus_left = 1;
    if (g_logs) {
        char b[96]; unsigned n = put_str(b, 0, why); n = put_str(b, n, " (setActiveApp 15)"); b[n] = 0;
        clog(b);
    }
    ((SetActiveApp)fn)(mgr, CIC_APP_MAINMENU);
    return 1;
}
/* CHmiApplicationManager, checked as for tui_go_cic_home: the vtable word (5 setActiveApp, 6 getActiveApp) or 0. */
static unsigned long tui_appmgr_fn(void** mgr_out, unsigned word) {
    *mgr_out = 0;
    if (!g_tk.appmgr_ok || !g_tk.get_appmgr || !g_tk.appmgr_vptr) return 0;
    typedef void* (*GetAppMgr)();
    void* mgr = ((GetAppMgr)g_tk.get_appmgr)();
    if (!mgr || *(unsigned long*)mgr != g_tk.appmgr_vptr) return 0;
    unsigned long fn = ((const unsigned long*)g_tk.appmgr_vptr)[word];
    if (!tui_code_ptr(fn)) return 0;
    *mgr_out = mgr;
    return fn;
}
/* HmiMain's active application (CHmiApplicationManager vtable +0x18, as CHmiMainMenuL6::controllerEvent reads it), -1 not known. */
static int tui_active_app() {
    void* mgr; unsigned long fn = tui_appmgr_fn(&mgr, 6);
    typedef int (*GetActiveApp)(void*);
    return fn ? ((GetActiveApp)fn)(mgr) : -1;
}
/* The stock RADIO key on the CarPlay page (HMI thread, before the stock handler runs). Stock RADIO is
 * setActiveApp(5) (the radio; 15 in a state not looked into) and the radio takes the audio, so CarPlay is left here,
 * before the source changes: the whole display stops (no background audio), and HmiMain showing page 410 again in
 * the next seconds is not taken as a return. Which application HmiMain switched to is read after the stock handler
 * (JOB_SRC_APP), so that application can be set again if page 410 comes back (src_page_back). */
static void radio_leave() {
    tilt_release("RADIO");
    tui_keys_release("RADIO");
    g_src_app_pre = tui_active_app(); g_src_app = -1;
    src_away_mark("KEY radio -> stock radio: leave CarPlay, its display stops (the radio takes the audio)");
    if (!hmi_post(JOB_SRC_APP)) clog("RADIO: the radio's application not read (HMI executor not usable)");
}
/* HMI job after RADIO: the application the stock handler switched to. */
static void src_app_job() {
    int cur = tui_active_app();
    if (g_src_app < 0 && cur >= 0 && cur != g_src_app_pre) g_src_app = cur;
    if (g_logs) {
        char b[112]; unsigned n = put_str(b, 0, "RADIO: active application before ");
        n = put_int(b, n, g_src_app_pre); n = put_str(b, n, ", after "); n = put_int(b, n, cur);
        n = put_str(b, n, ", kept "); n = put_int(b, n, g_src_app); b[n] = 0; clog(b);
    }
}
static void src_page_back() {
    if (g_src_back_sent || g_src_app < 0) return;
    g_src_back_sent = 1;
    if (!hmi_post(JOB_SRC_BACK)) clog("page 410 back: the radio's application not set again (HMI executor not usable)");
}
/* HMI job: page 410 came back while away after RADIO. HmiMain's application is set again to the one RADIO went to,
 * once per window, only if HmiMain has left it (an unchanged one would be set to itself). */
static void src_back_job() {
    int cur = tui_active_app();
    int want = g_src_app;
    if (g_logs) {
        char b[112]; unsigned n = put_str(b, 0, "page 410 back after RADIO: active application ");
        n = put_int(b, n, cur); n = put_str(b, n, ", RADIO's "); n = put_int(b, n, want); b[n] = 0; clog(b);
    }
    if (g_live_user || !src_away() || want < 0 || cur == want) return;
    void* mgr; unsigned long fn = tui_appmgr_fn(&mgr, 5);
    if (!fn) { clog("[cpl.tui_key.appmgr_fn] RADIO's application not set again: no CHmiApplicationManager"); return; }
    clog_val("page 410 back after RADIO -> RADIO's application again (setActiveApp)", want);
    typedef void (*SetActiveApp)(void*, int);
    ((SetActiveApp)fn)(mgr, want);
}
static int tui_key_hook(void* self, unsigned key, int pressed, int is_long, int* steps) {
    unsigned k = key & 0xffffu;
    int btn = cpl_button_from_tui_key(k);
    if (btn < 0) return ((TuiKeyFn)g_tk.orig)(self, key, pressed, is_long, steps);
    TuiKeySlot& sl = g_tui_slots[btn];
    const char* bname = cpl_button_name(btn);
    if (!pressed) {
        if (!sl.swallowed) return ((TuiKeyFn)g_tk.orig)(self, key, pressed, is_long, steps);
        int held = sl.held_btn_p1;
        int do_cic_home = sl.cic_home_armed;
        sl.swallowed = 0; sl.held_btn_p1 = 0; sl.cic_home_armed = 0;
        if (held) {
            int ap_btn = held - 1;
            int rc = g_cp_input ? g_cp_input(CICPLAY_IN_BUTTON, ap_btn, 0) : -1;
            clog_btn_action(bname, cpl_action_name(btn_cfg()->action[btn]), "up", rc);
        }
        if (do_cic_home) {
            char why[48]; unsigned n = put_str(why, 0, bname); n = put_str(why, n, " -> CIC Home"); why[n] = 0;
            tui_go_cic_home(why);
        }
        return 1;
    }
    if (sl.swallowed) return 1;                            /* ignore long-press repeats while held */
    int act = cpl_button_effective_tui(btn_cfg(), btn, g_tk.appmgr_ok);
    /* Stock RADIO while CarPlay is shown: leave first, then the stock handler (radio screen and source) as before. */
    if (act == CPL_ACT_STOCK && btn == CPL_BTN_RADIO && !is_long && g_live_disp && !g_cam && g_live_user && g_cp_polling)
        radio_leave();
    if (act == CPL_ACT_STOCK) return ((TuiKeyFn)g_tk.orig)(self, key, pressed, is_long, steps);
    if (!(g_live_disp && !g_cam)) return ((TuiKeyFn)g_tk.orig)(self, key, pressed, is_long, steps);
    if (act == CPL_ACT_CIC_HOME) {
        sl.swallowed = 1;
        sl.cic_home_armed = 1;
        clog_btn_action(bname, "cic_home", "down (on release)", 0);
        return 1;
    }
    if (!g_cp_input) return ((TuiKeyFn)g_tk.orig)(self, key, pressed, is_long, steps);
    if (act == CPL_ACT_SIRI && !voice_lib()) return ((TuiKeyFn)g_tk.orig)(self, key, pressed, is_long, steps);
    if (act == CPL_ACT_CALL || act == CPL_ACT_CALL_ONLY) {
        int cs = tel_call_state();
        if (cs == CPL_CALL_ACTIVE) {
            sl.swallowed = 1;
            int rc = g_cp_input(CICPLAY_IN_BUTTON, AP_BUTTON_CALL_END, 1);
            if (rc == 0) sl.held_btn_p1 = AP_BUTTON_CALL_END + 1;
            clog_btn_action(bname, "call_end", "down", rc);
            return 1;
        }
        if (cs == CPL_CALL_RINGING) {
            sl.swallowed = 1;
            int rc = g_cp_input(CICPLAY_IN_BUTTON, AP_BUTTON_CALL_ACCEPT, 1);
            if (rc == 0) sl.held_btn_p1 = AP_BUTTON_CALL_ACCEPT + 1;
            clog_btn_action(bname, "call_accept", "down", rc);
            return 1;
        }
        if (act == CPL_ACT_CALL_ONLY) return ((TuiKeyFn)g_tk.orig)(self, key, pressed, is_long, steps);
        sl.swallowed = 1;
        int rc = g_cp_input(CICPLAY_IN_REQUEST_UI, CPL_UI_PHONE, 0);
        clog_btn_action(bname, "phone", "", rc);
        return 1;
    }
    if (act == CPL_ACT_KNOB_RIGHT || act == CPL_ACT_KNOB_LEFT) {          /* one step a press */
        sl.swallowed = 1;
        int rc = g_cp_input(CICPLAY_IN_KNOB, act == CPL_ACT_KNOB_RIGHT ? 1 : -1, 0);
        clog_btn_action(bname, cpl_action_name(act), "", rc);
        return 1;
    }
    int ui_id = btn_action_ui(act);
    if (ui_id >= 0) {
        sl.swallowed = 1;
        int rc = g_cp_input(CICPLAY_IN_REQUEST_UI, ui_id, 0);
        clog_btn_action(bname, cpl_action_name(act), "", rc);
        return 1;
    }
    int hid = btn_action_hid(act);
    if (hid >= 0) {
        sl.swallowed = 1;
        int rc = g_cp_input(CICPLAY_IN_BUTTON, hid, 1);
        if (rc == 0) {
            sl.held_btn_p1 = hid + 1;
            if (hid == AP_BUTTON_SIRI) voice_ptt_kick();
        }
        clog_btn_action(bname, cpl_action_name(act), "down", rc);
        return 1;
    }
    return ((TuiKeyFn)g_tk.orig)(self, key, pressed, is_long, steps);
}
static void tui_key_install(void* self) {
    char t[192]; unsigned n;
    /* Always resolve CHmiApplicationManager::getInstance() (used by cic_home buttons and OEM exit icon). */
    unsigned long get_inst = 0, appmgr_vptr = 0;
    int appmgr_ok = 0;
    void* ctrl_ev = self ? dlsym(self, kMainMenuCtrlEv) : 0;
    unsigned long* appvt = self ? (unsigned long*)dlsym(self, kAppMgrVtable) : 0;
    unsigned long ce = (unsigned long)ctrl_ev;
    if (tui_code_ptr(ce) && appvt && !((unsigned long)appvt & 3UL)) {
        int arc = tui_key_scan_appmgr((const unsigned char*)ce, TUI_APPMGR_SCAN_BYTES, ce, &get_inst);
        if (arc == TUI_SCAN_OK && tui_code_ptr(get_inst)) {
            typedef void* (*GetAppMgr)();
            void* mgr = ((GetAppMgr)get_inst)();
            appmgr_vptr = (unsigned long)(appvt + 2);
            unsigned long set_fn = mgr && *(unsigned long*)mgr == appmgr_vptr ? appvt[7] : 0;
            if (tui_code_ptr(set_fn)) appmgr_ok = 1;
            else {
                n = put_str(t, 0, "[cpl.tui_key.no_appmgr] CIC Home disabled: mgr=");
                n = put_hex(t, n, (unsigned long)mgr); n = put_str(t, n, " vptr=");
                n = put_hex(t, n, mgr ? *(unsigned long*)mgr : 0); n = put_str(t, n, " want=");
                n = put_hex(t, n, appmgr_vptr); n = put_str(t, n, " set="); n = put_hex(t, n, set_fn);
                t[n] = 0; clog(t);
            }
        } else {
            n = put_str(t, 0, "[cpl.tui_key.no_appmgr] CIC Home disabled: scan rc=");
            n = put_int(t, n, arc); n = put_str(t, n, " ce="); n = put_hex(t, n, ce); t[n] = 0; clog(t);
        }
    } else {
        n = put_str(t, 0, "[cpl.tui_key.no_appmgr] CIC Home disabled: ce=");
        n = put_hex(t, n, ce); n = put_str(t, n, " appvt="); n = put_hex(t, n, (unsigned long)appvt);
        t[n] = 0; clog(t);
    }
    g_tk.get_appmgr = get_inst; g_tk.appmgr_vptr = appmgr_vptr; g_tk.appmgr_ok = appmgr_ok;

    if (g_tk.slot) return;
    if (!cpl_button_any_tui(btn_cfg())) {
        clog("tui key hook disabled by config (all TUI hardkeys stock)");
        return;
    }
    unsigned long* vt = self ? (unsigned long*)dlsym(self, kTuiKeyVtable) : 0;
    unsigned long* slot = vt ? vt + 5 : 0;                 /* _ZTV23CTerminalUIInputHandler + 0x14 */
    unsigned long h = slot ? *slot : 0;
    if (!tui_code_ptr(h)) {
        n = put_str(t, 0, "[cpl.tui_key.no_vtable] tui key hook disabled: vt="); n = put_hex(t, n, (unsigned long)vt);
        n = put_str(t, n, " slot="); n = put_hex(t, n, h); t[n] = 0; clog(t);
        return;
    }
    int hrc = tui_key_check_handler((const unsigned char*)h, TUI_HANDLER_SCAN_BYTES);
    if (hrc != TUI_SCAN_OK) {
        n = put_str(t, 0, "[cpl.tui_key.bad_handler] tui key hook disabled: handler="); n = put_hex(t, n, h);
        n = put_str(t, n, " rc="); n = put_int(t, n, hrc); t[n] = 0; clog(t);
        return;
    }
    /* field by field: avoid 20-byte struct copy sfunc (__movstr) on SH4 */
    g_tk.orig = h;
    g_tk.slot = slot; *slot = (unsigned long)&tui_key_hook;   /* one aligned store */
    n = put_str(t, 0, "tui key hook installed: orig="); n = put_hex(t, n, h);
    n = put_str(t, n, " appmgr_ok="); n = put_int(t, n, appmgr_ok);
    n = put_str(t, n, " appmgr_get="); n = put_hex(t, n, get_inst); t[n] = 0; clog(t);
}
static void tui_key_restore() {
    if (g_tk.slot) {
        if (*g_tk.slot == (unsigned long)&tui_key_hook) *g_tk.slot = g_tk.orig;
        g_tk.slot = 0;
    }
    tui_keys_release("session end");
}
/* TUI video guard (B1009): showing page 410 makes CTerminalUIState::onTUIContainerVisible
 * (0x08ced57c) call CTerminalUIService::requestVideoChannel (0x08917ac8), which asks
 * CHmiVideoService::requestVideoConnection (0x08900b38) for source 9; that tears down the
 * active 8->1 route (removeActiveVideoConnection 0x08900e08: StopVideo + RemoveVideoConnection)
 * and causes the root's 2 s capture-disable timer to log "VP1: vcap disabled" and freeze video.
 * While our route is held the request is dropped; otherwise it goes to the real function (not
 * the thunk, which adds the caller's r12 = our GOT). Vtable word _ZTV18CTerminalUIService + 0x68. */
struct TuiVideoBuild { const char* profile; unsigned long vtable, word, thunk, thunk_lit, fn, fn_sig; };
static const TuiVideoBuild kTuiVideoBuilds[] = {
    {"B1009-500-1019C (US E9x, Build 91)", 0x08f1caacUL, 26, 0x08917ab8UL, 0xff9968e0UL, 0x08917ac8UL, 0x2f962f86UL},
    {"B1107-501-1121A (E60 LCI)", 0x091e2908UL, 34, 0x089dc118UL, 0xff77ccdcUL, 0x089dc128UL, 0x2f962f86UL},
    {"9283417A (E9x)", 0x091e3a74UL, 34, 0x089dceb8UL, 0xff77c910UL, 0x089dcec8UL, 0x2f962f86UL},
    {"B1107-501-1123S (F30 Rev 76617)", 0x091e4250UL, 34, 0x089dd2c0UL, 0xff77c53cUL, 0x089dd2d0UL, 0x2f962f86UL},
    {"B1203-490-1135A (9278067A, China)", 0x091f4560UL, 34, 0x089e73c0UL, 0xff775bb0UL, 0x089e73d0UL, 0x2f962f86UL},
    {"B1203-490-1143A (E89 China)", 0x091f5ea4UL, 34, 0x089e7d94UL, 0xff774c40UL, 0x089e7da4UL, 0x2f962f86UL},
    {"B1107-501-1123C (F-series Japan)", 0x091e2fe8UL, 34, 0x089dc7fcUL, 0xff77cce0UL, 0x089dc80cUL, 0x2f962f86UL},
    {"B1203-490-1215A (F-series China)", 0x091f7750UL, 34, 0x089e82a8UL, 0xff7735d8UL, 0x089e82b8UL, 0x2f962f86UL},
    {"L5 B1107-501-1121A (Rolls-Royce)", 0x091e0634UL, 34, 0x089db9d8UL, 0xff77e8e0UL, 0x089db9e8UL, 0x2f962f86UL},
    {"L5 B1203-490-1207A (Rolls-Royce China)", 0x091f48b8UL, 34, 0x089e7af0UL, 0xff775ff8UL, 0x089e7b00UL, 0x2f962f86UL},
    {"B1103-500-1048A (E9x LCI, C16A)", 0x091a3ea4UL, 34, 0x089c78d0UL, 0xff7ab860UL, 0x089c78e0UL, 0x2f962f86UL},
    {"B1009-500-1023BJ (Build 106)", 0x08f1c694UL, 26, 0x08917b14UL, 0xff996d5cUL, 0x08917b24UL, 0x2f962f86UL},
    {"B1009-500-1023C (Build 107)", 0x08f1b9c4UL, 26, 0x08917904UL, 0xff99789cUL, 0x08917914UL, 0x2f962f86UL},
    {"B1103-500-1049A (Build 44)", 0x091a3f64UL, 34, 0x089c799cUL, 0xff7ab86cUL, 0x089c79acUL, 0x2f962f86UL},
    {"B1009-500-1023AJ (Build 100)", 0x08f1c6b4UL, 26, 0x08917b14UL, 0xff996d3cUL, 0x08917b24UL, 0x2f962f86UL},
    {"B1009-500-1023B (Build 103)", 0x08f1b9c4UL, 26, 0x08917904UL, 0xff99789cUL, 0x08917914UL, 0x2f962f86UL},
    {"B1107-501-1123B (F10 1107)", 0x091e1928UL, 34, 0x089dc13cUL, 0xff77dce0UL, 0x089dc14cUL, 0x2f962f86UL},
    {"B1107-501-1123I (Build 23)", 0x091e31ccUL, 34, 0x089dc9e8UL, 0xff77cce8UL, 0x089dc9f8UL, 0x2f962f86UL},
    {"B1107-501-1123Q (Build 41)", 0x091e4230UL, 34, 0x089dd2c0UL, 0xff77c55cUL, 0x089dd2d0UL, 0x2f962f86UL},
};
static const TuiVideoBuild* g_tuiv_b = 0;
static unsigned long* g_tuiv_slot = 0;
/* Without the 8 -> 1 connection: from 0x80 granted (or the picture shown before it) until the close has hidden the picture. */
static int tuiv_hold() {
    return (g_iba.result[CPL_OP_AUDIO] == 1 || g_iba.sent[CPL_OP_SHOW]) && !(g_iba.stopping && (!g_iba.sent[CPL_OP_SHOW] || g_iba.sent[CPL_OP_HIDE]));
}
typedef void (*TuiRequestFn)(void*, void*);
static void tuiv_hook(void* view, void* user) {
    if (tuiv_hold()) {
        if (g_logs) {
            char t[128]; unsigned n = put_str(t, 0, "TUI video: request from user ");
            n = put_hex(t, n, (unsigned long)user); n = put_str(t, n, " (state+32 = ");
            n = put_int(t, n, (int)*(const unsigned long*)((const char*)user - 0xa0 + 32));
            n = put_str(t, n, ") dropped: CarPlay holds sink 1"); t[n] = 0; clog(t);
        }
        return;
    }
    clog("TUI video: request passed on (no CarPlay route)");
    ((TuiRequestFn)g_tuiv_b->fn)((char*)view - 20, user);
}
static void tuiv_install(void* self) {
    if (g_tuiv_slot) return;
    const TuiVideoBuild* b = 0;
    for (unsigned i = 0; i < sizeof kTuiVideoBuilds / sizeof kTuiVideoBuilds[0]; ++i)
        if (g_iba_profile && str_eq(kTuiVideoBuilds[i].profile, g_iba_profile->name)) b = &kTuiVideoBuilds[i];
    if (!b) { clog("TUI video guard: no addresses for this HmiMain"); return; }
    unsigned long* vt = self ? (unsigned long*)dlsym(self, "_ZTV18CTerminalUIService") : 0;
    unsigned long* slot = vt ? vt + b->word : 0;
    int ok = (unsigned long)vt == b->vtable && *slot == b->thunk &&
             *(const unsigned long*)(b->thunk + 12) == b->thunk_lit && *(const unsigned long*)b->fn == b->fn_sig;
    if (ok) { g_tuiv_b = b; g_tuiv_slot = slot; *slot = (unsigned long)&tuiv_hook; }   /* one aligned store */
    clog_val("TUI video guard installed", ok ? 1 : slot ? (int)*slot : 0);
}
static int tuiv_installed() { return g_tuiv_slot != 0; }
static void tuiv_restore() {
    if (g_tuiv_slot && *g_tuiv_slot == (unsigned long)&tuiv_hook) *g_tuiv_slot = g_tuiv_b->thunk;
    g_tuiv_slot = 0;
}
/* Passive GPS hooks:
 *  - CPxyNavigation::CGPS_RawData vtable slot 8 (+0x20): raw satellite fix, HDOP,
 *    speed, course, altitude (10 m units), and GPS UTC time.
 *  - CPxyNavigation::CPos_Position vtable slot 8 (+0x20): CIC dead-reckoned
 *    (gyro + wheel-speed) position, heading (0..255 CCW from North), and speed
 *    (0.01 m/s). Embedded in CPxyNavigation at +0xe8c (0xc9c before CGPS_RawData
 *    at +0x1b28 on both B1009 and B1107).
 * Both always call HmiMain's original handler first (CIC navigation unchanged). */
struct GpsRawBuild {
    const char* profile;
    unsigned long vtable, handler, sig0, sig1;
    unsigned long pos_vtable, pos_handler, pos_sig0, pos_sig1;
};
static GpsRawBuild kGpsRawBuilds[] = {
    /* HmiMain B1009-500-1019C Build 91 (US E9x): CGPS_RawData 0x08b2604c, CPos_Position 0x08b23720 */
    {"B1009-500-1019C (US E9x, Build 91)",
     0x08f50584UL, 0x08b2604cUL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x08f50b5cUL, 0x08b23720UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1107-501-1121A Build 11 (C1A): CGPS_RawData 0x08c13bec, CPos_Position 0x08c112c0 */
    {"B1107-501-1121A (E60 LCI)",
     0x09218414UL, 0x08c13becUL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x092189ecUL, 0x08c112c0UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain 9283417A (B1107-501-1123L Build 32, E9x): CGPS_RawData 0x08c14a7c, CPos_Position 0x08c12150 */
    {"9283417A (E9x)",
     0x09219580UL, 0x08c14a7cUL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x09219b58UL, 0x08c12150UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1107-501-1123S Build 46 (F30/F10 Rev 76617): CGPS_RawData 0x08c14e84, CPos_Position 0x08c12558 */
    {"B1107-501-1123S (F30 Rev 76617)",
     0x09219d5cUL, 0x08c14e84UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x0921a334UL, 0x08c12558UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain 9278067A (B1203-490-1135A Build 68, China): handlers equal 9283417A's but for literals */
    {"B1203-490-1135A (9278067A, China)",
     0x0922a2c8UL, 0x08c1f7e0UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x0922a8a0UL, 0x08c1ceb4UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain 9283426A (B1203-490-1143A Build 72, E89 China): handlers equal 9283417A's but for literals */
    {"B1203-490-1143A (E89 China)",
     0x0922bc0cUL, 0x08c202a4UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x0922c1e4UL, 0x08c1d978UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain SWFL 00000451 008_023_002 (B1107-501-1123C Build 15, F-series Japan): handlers equal 9283417A's but for literals */
    {"B1107-501-1123C (F-series Japan)",
     0x09218af4UL, 0x08c142d0UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x092190ccUL, 0x08c119a4UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain SWFL 00000496 (B1203-490-1215A Build 105, F-series China): handlers equal 9283417A's but for literals */
    {"B1203-490-1215A (F-series China)",
     0x0922d4b8UL, 0x08c2091cUL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x0922da90UL, 0x08c1dff0UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain SWFL 0000072c (CIC_L5 B1107-501-1121A Build 12, Rolls-Royce): handlers equal 9283417A's but for literals */
    {"L5 B1107-501-1121A (Rolls-Royce)",
     0x09215a4cUL, 0x08c0d7f4UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x09216024UL, 0x08c0aec8UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain SWFL 00000813 (CIC_L5 B1203-490-1207A Build 77, Rolls-Royce China): handlers equal 9283417A's but for literals */
    {"L5 B1203-490-1207A (Rolls-Royce China)",
     0x09229f2cUL, 0x08c1a348UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x0922a504UL, 0x08c17a1cUL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1103-500-1048A Build 43 (C16A, SP-Daten v41 9257170A): handlers equal 9283417A's but for literals */
    {"B1103-500-1048A (E9x LCI, C16A)",
     0x091d8c34UL, 0x08bee518UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x091d920cUL, 0x08bebbecUL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1009-500-1023BJ Build 106 (v41 9248097A): handlers equal B1009-1019C's but for literals */
    {"B1009-500-1023BJ (Build 106)",
     0x08f50164UL, 0x08b25c84UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x08f5073cUL, 0x08b23358UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1009-500-1023C Build 107 (v41 9248099A): handlers equal B1009-1019C's but for literals */
    {"B1009-500-1023C (Build 107)",
     0x08f4f414UL, 0x08b24f9cUL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x08f4f9ecUL, 0x08b22670UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1103-500-1049A Build 44 (v41 9257175A): handlers equal B1103-1048A's but for literals */
    {"B1103-500-1049A (Build 44)",
     0x091d8cf4UL, 0x08bee5e4UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x091d92ccUL, 0x08bebcb8UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1009-500-1023AJ Build 100 (v39 9244662A / 9246336A): handlers equal 1023BJ's but for literals */
    {"B1009-500-1023AJ (Build 100)",
     0x08f50184UL, 0x08b25c88UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x08f5075cUL, 0x08b2335cUL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1009-500-1023B Build 103 (v39 9244660A): handlers equal 1023C's but for literals */
    {"B1009-500-1023B (Build 103)",
     0x08f4f414UL, 0x08b24fa0UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x08f4f9ecUL, 0x08b22674UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain SWFL 008_017_002 (B1107-501-1123B Build 14, F10/F11) */
    {"B1107-501-1123B (F10 1107)",
     0x09217434UL, 0x08c13c10UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x09217a0cUL, 0x08c112e4UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1107-501-1123I Build 23 (M11381A): handlers equal 9283417A's byte for byte */
    {"B1107-501-1123I (Build 23)",
     0x09218cd8UL, 0x08c144bcUL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x092192b0UL, 0x08c11b90UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1107-501-1123Q Build 41 (M12051A): handlers equal 1123S's byte for byte */
    {"B1107-501-1123Q (Build 41)",
     0x09219d3cUL, 0x08c14e84UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x0921a314UL, 0x08c12558UL, 0x2f962f86UL, 0x2fe62fc6UL},
    /* HmiMain B1003-500-0947B Build 51: other code, the same fields at the same offsets (+0x7c..+0x96 / +0x7c..+0x8a) */
    {"B1003-500-0947B (Build 51)",
     0x08d2d2c4UL, 0x0898ddf8UL, 0x2f962f86UL, 0x2fe62fc6UL,
     0x08d2d89cUL, 0x0898b670UL, 0x2f962f86UL, 0x2fe62fc6UL},
};
static const char kGpsRawVtable[] = "_ZTVN14CPxyNavigation12CGPS_RawDataE";
static const char kPosVtable[] = "_ZTVN14CPxyNavigation13CPos_PositionE";
static const unsigned long kPosBeforeRawBytes = 0x1b28UL - 0x0e8cUL;   /* 0xc9c on B1009 & B1107 */
static const GpsRawBuild* volatile g_gps_b = 0;   /* set once checked; kept after restore */
static unsigned long* g_gps_slot = 0;
static unsigned long* g_pos_slot = 0;
static void log_pos_first(const char* src, unsigned short rel, unsigned char hdg, short spd) {
    if (!g_logs) return;
    char t[128]; unsigned n = put_str(t, 0, "GPS pos (");
    n = put_str(t, n, src);
    n = put_str(t, n, "): rel="); n = put_hex(t, n, (unsigned long)rel);
    n = put_str(t, n, " hdg_ccw="); n = put_int(t, n, (int)hdg);
    n = put_str(t, n, " cdeg="); n = put_int(t, n, pos_hdg_to_cdeg(hdg));
    n = put_str(t, n, " spd="); n = put_int(t, n, (int)spd);
    t[n] = 0; clog(t);
}
static int pos_hook(void* self, void* msg) {
    const GpsRawBuild* b = g_gps_b;
    int rc = ((MsgHandler)b->pos_handler)(self, msg);
    if (self && msg) {
        const unsigned char* p = (const unsigned char*)self;
        unsigned char mtype = *((const unsigned char*)msg + 8);
        if (rc == 1 && mtype == 0x0c) {
            unsigned short rel = *(const unsigned short*)(p + 0x7c);
            int lon = *(const int*)(p + 0x80);
            int lat = *(const int*)(p + 0x84);
            unsigned char hdg = p[0x88];
            short spd = *(const short*)(p + 0x8a);
            long now = mono_ms();
            int log_first = 0;
            if (g_gps_mtx_ready) pthread_mutex_lock(g_gps_mtx);
            if (lat || lon) {
                g_pos_raw.rel = rel;
                g_pos_raw.lon = lon;
                g_pos_raw.lat = lat;
                g_pos_raw.hdg = hdg;
                g_pos_raw.spd = spd;
                g_pos_raw.at_ms = now;
                g_pos_raw.valid = 1;
                g_pos_raw.captured = 1;
                g_pos_raw.hold_logged = 0;
                if (!g_pos_logged) { g_pos_logged = 1; log_first = 1; }
            } else {
                g_pos_raw.valid = 0;
            }
            if (g_gps_mtx_ready) pthread_mutex_unlock(g_gps_mtx);
            if (log_first) log_pos_first("hook", rel, hdg, spd);
        } else if (mtype == 0x0f || (mtype == 0x0c && rc == 0)) {
            if (*(const int*)(p + 0x64) == 0) {
                if (g_gps_mtx_ready) pthread_mutex_lock(g_gps_mtx);
                g_pos_raw.valid = 0;
                if (g_gps_mtx_ready) pthread_mutex_unlock(g_gps_mtx);
            }
        }
    }
    return rc;
}
static int gps_hook(void* self, void* msg) {
    const GpsRawBuild* b = g_gps_b;
    int rc = ((MsgHandler)b->handler)(self, msg);
    if (rc == 1 && self && msg && *((const unsigned char*)msg + 8) == 0x0c) {
        const unsigned char* p = (const unsigned char*)self;
        int raw_lon = *(const int*)(p + 0x7c);
        int raw_lat = *(const int*)(p + 0x80);
        unsigned int fix = *(const unsigned int*)(p + 0x84);
        unsigned char hdop = p[0x88];
        short spd = *(const short*)(p + 0x8a);
        unsigned char hdg = p[0x8c];
        short alt10 = *(const short*)(p + 0x8e);
        unsigned short yr = *(const unsigned short*)(p + 0x90);
        unsigned char mo = p[0x92], dy = p[0x93], hr = p[0x94], mn = p[0x95], sc = p[0x96];
        /* If CPos_Position hasn't fired since Connect (e.g. car parked since boot),
         * snapshot the sibling CPos_Position subobject inside CPxyNavigation once its
         * vtable pointer and CSvcFunctionProxy::m_bValid (+0x64) check out. */
        int sib_ok = 0, sib_invalid = 0;
        unsigned short sib_rel = 0; int sib_lon = 0, sib_lat = 0;
        unsigned char sib_hdg = 0; short sib_spd = 0;
        if (b->pos_vtable && *(const unsigned long*)p == b->vtable + 2 * sizeof(unsigned long)) {
            const unsigned char* pos = p - kPosBeforeRawBytes;
            if (*(const unsigned long*)pos == b->pos_vtable + 2 * sizeof(unsigned long)) {
                if (*(const int*)(pos + 0x64) != 0) {
                    sib_rel = *(const unsigned short*)(pos + 0x7c);
                    sib_lon = *(const int*)(pos + 0x80);
                    sib_lat = *(const int*)(pos + 0x84);
                    sib_hdg = pos[0x88];
                    sib_spd = *(const short*)(pos + 0x8a);
                    if (sib_lat || sib_lon) sib_ok = 1;
                    else sib_invalid = 1;
                } else {
                    sib_invalid = 1;
                }
            }
        }
        long now = mono_ms();
        int send_backstop = 0, log_sib = 0, log_hold = 0;
        unsigned char hold_hdg = 0; long hold_age = 0;
        struct cpl_location bsloc;
        if (g_gps_mtx_ready) pthread_mutex_lock(g_gps_mtx);
        if (sib_ok) {
            g_pos_raw.rel = sib_rel;
            g_pos_raw.lon = sib_lon;
            g_pos_raw.lat = sib_lat;
            g_pos_raw.hdg = sib_hdg;
            g_pos_raw.spd = sib_spd;
            g_pos_raw.at_ms = now;
            g_pos_raw.valid = 1;
            g_pos_raw.captured = 1;
            g_pos_raw.hold_logged = 0;
            if (!g_pos_logged) { g_pos_logged = 1; log_sib = 1; }
        } else if (sib_invalid) {
            g_pos_raw.valid = 0;
        }
        g_gps_raw.fix = fix;
        g_gps_raw.hdop = hdop;
        g_gps_raw.spd = spd;
        g_gps_raw.hdg = hdg;
        g_gps_raw.alt10 = alt10;
        g_gps_raw.yr = yr;
        g_gps_raw.mo = mo;
        g_gps_raw.dy = dy;
        g_gps_raw.hr = hr;
        g_gps_raw.mn = mn;
        g_gps_raw.sc = sc;
        g_gps_raw.at_ms = now;
        g_gps_raw.valid = 1;
        int log_fix = (fix != g_gps_last_fix);
        if (log_fix) g_gps_last_fix = fix;
        if ((fix == 3 || fix == 4) && g_loc_sent.valid &&
            (unsigned long)(now - g_loc_sent.onloc_ms) >= 1300UL &&
            (unsigned long)(now - g_loc_sent.at_ms) >= 900UL) {
            int b_lat = 0, b_lon = 0;
            if (g_pos_raw.valid && (g_pos_raw.lat || g_pos_raw.lon)) {
                b_lat = g_pos_raw.lat; b_lon = g_pos_raw.lon;
            } else if (spd >= kGpsRawMinCourseSpd && (raw_lat || raw_lon)) {
                b_lat = raw_lat; b_lon = raw_lon;
            } else if (g_loc_sent.loc.lat || g_loc_sent.loc.lon) {
                b_lat = g_loc_sent.loc.lat; b_lon = g_loc_sent.loc.lon;
            }
            if (b_lat || b_lon) {
                int b_hold = !g_pos_raw.valid && pos_hold_take(now, &log_hold);
                hold_hdg = g_pos_raw.hdg; hold_age = now - g_pos_raw.at_ms;
                gps_fill_loc(&bsloc, b_lat, b_lon,
                             g_pos_raw.valid, b_hold, g_pos_raw.spd, g_pos_raw.hdg,
                             1, fix, hdop, spd, hdg, alt10, yr, mo, dy, hr, mn, sc);
                g_loc_sent.at_ms = now;
                g_loc_sent.loc = bsloc;
                send_backstop = 1;
            }
        }
        if (g_gps_mtx_ready) pthread_mutex_unlock(g_gps_mtx);
        if (log_sib) log_pos_first("sib", sib_rel, sib_hdg, sib_spd);
        if (log_hold) log_pos_hold(hold_hdg, hold_age);
        if (send_backstop) {
            fn_int busy = g_cp_busy; fn_location send = g_cp_location;
            if (busy && busy() && send) send(&bsloc);
        }
        if (log_fix && g_logs) {
            char t[96]; unsigned n = put_str(t, 0, "GPS raw fix="); n = put_int(t, n, (int)fix);
            n = put_str(t, n, " hdop="); n = put_int(t, n, (int)hdop);
            n = put_str(t, n, " alt10="); n = put_int(t, n, (int)alt10);
            t[n] = 0; clog(t);
        }
    }
    return rc;
}
static void gps_install(void* self) {
    if (g_gps_slot && g_pos_slot) return;
    const GpsRawBuild* b = 0;
    for (unsigned i = 0; i < sizeof kGpsRawBuilds / sizeof kGpsRawBuilds[0]; ++i)
        if (g_iba_profile && str_eq(kGpsRawBuilds[i].profile, g_iba_profile->name)) b = &kGpsRawBuilds[i];
    if (!b) { clog("gps raw hook: no addresses for this HmiMain"); return; }
    if (!g_gps_mtx_ready) g_gps_mtx_ready = (pthread_mutex_init(g_gps_mtx, 0) == 0);
    if (!g_gps_slot) {
        unsigned long* vt = self ? (unsigned long*)dlsym(self, kGpsRawVtable) : 0;
        unsigned long* slot = vt ? vt + 8 : 0;
        int vt_ok = vt && (unsigned long)vt == b->vtable;
        int slot_ok = vt_ok && slot && *slot == b->handler;
        const unsigned long* code = slot_ok ? (const unsigned long*)b->handler : 0;
        int sig_ok = code && code[0] == b->sig0 && code[1] == b->sig1;
        if (sig_ok) {
            g_gps_b = b; g_gps_slot = slot; *slot = (unsigned long)&gps_hook;   /* one aligned store */
            clog("gps raw hook installed (CPxyNavigation::CGPS_RawData)");
        } else if (g_logs) {
            char t[160]; unsigned n = put_str(t, 0, "gps raw hook: check failed: vt=");
            n = put_hex(t, n, (unsigned long)vt);
            n = put_str(t, n, " slot="); n = put_hex(t, n, slot ? *slot : 0);
            n = put_str(t, n, " w0="); n = put_hex(t, n, code ? code[0] : 0);
            n = put_str(t, n, " w1="); n = put_hex(t, n, code ? code[1] : 0);
            t[n] = 0; clog(t);
        }
    }
    if (!g_pos_slot && b->pos_vtable && b->pos_handler) {
        unsigned long* pvt = self ? (unsigned long*)dlsym(self, kPosVtable) : 0;
        unsigned long* pslot = pvt ? pvt + 8 : 0;
        int pvt_ok = pvt && (unsigned long)pvt == b->pos_vtable;
        int pslot_ok = pvt_ok && pslot && *pslot == b->pos_handler;
        const unsigned long* pcode = pslot_ok ? (const unsigned long*)b->pos_handler : 0;
        int psig_ok = pcode && pcode[0] == b->pos_sig0 && pcode[1] == b->pos_sig1;
        if (psig_ok) {
            g_gps_b = b; g_pos_slot = pslot; *pslot = (unsigned long)&pos_hook; /* one aligned store */
            clog("gps pos hook installed (CPxyNavigation::CPos_Position)");
        } else if (g_logs) {
            char t[160]; unsigned n = put_str(t, 0, "gps pos hook: check failed: vt=");
            n = put_hex(t, n, (unsigned long)pvt);
            n = put_str(t, n, " slot="); n = put_hex(t, n, pslot ? *pslot : 0);
            n = put_str(t, n, " w0="); n = put_hex(t, n, pcode ? pcode[0] : 0);
            n = put_str(t, n, " w1="); n = put_hex(t, n, pcode ? pcode[1] : 0);
            t[n] = 0; clog(t);
        }
    }
}
static void gps_restore() {
    if (g_pos_slot) {
        if (*g_pos_slot == (unsigned long)&pos_hook) *g_pos_slot = g_gps_b->pos_handler;
        g_pos_slot = 0;
    }
    if (g_gps_slot) {
        if (*g_gps_slot == (unsigned long)&gps_hook) *g_gps_slot = g_gps_b->handler;
        g_gps_slot = 0;
    }
    if (g_gps_mtx_ready) pthread_mutex_lock(g_gps_mtx);
    g_gps_raw.valid = 0;
    g_pos_raw.valid = 0;
    g_pos_raw.captured = 0;
    g_pos_raw.hold_logged = 0;
    g_pos_logged = 0;
    g_gps_last_fix = ~0u;
    g_loc_sent.valid = 0;
    g_loc_sent.at_ms = 0;
    g_loc_sent.onloc_ms = 0;
    if (g_gps_mtx_ready) pthread_mutex_unlock(g_gps_mtx);
}
static void keys_install() {
    buttons_load();
    void* self = dlopen(0, 2);
    tui_key_install(self);                                 /* needs no HmiMain profile; resolves appmgr first */
    ptt_install(self);                                     /* needs no HmiMain profile */
    tel_install(self);                                     /* needs no HmiMain profile */
    if (!iba_profile_select()) { clog("keys: HmiMain not supported, no skip-key hook"); return; }
    if (!g_keys_xlat) {                                    /* this HmiMain build, once */
        for (int k = 0; k < 2; ++k) { g_kh[k].orig = iba_a(g_kh[k].orig); g_kh[k].getter = iba_a(g_kh[k].getter); }
        g_keys_xlat = 1;
    }
    for (int k = 0; k < 2; ++k) {
        KeyHook& h = g_kh[k];
        if (h.slot) continue;
        if (!cpl_button_pair_on(btn_cfg(), k == 0 ? CPL_BTN_MFL_SKIP : CPL_BTN_PANEL_SKIP)) {
            clog(k ? "keys panel hook disabled by config (stock)" : "keys mfl hook disabled by config (stock)");
            continue;
        }
        unsigned long* vt = self ? (unsigned long*)dlsym(self, h.vtable) : 0;
        unsigned long* slot = vt ? vt + 8 : 0;             /* vtable symbol + 32 bytes */
        const unsigned long* g = (const unsigned long*)h.getter;
        unsigned long cur = slot ? *slot : 0;
        /* HmiMain's handler, ours (left in place by a hook that went in front of ours and then gave the entry back:
           g_kh_next stays), or another plugin's hook (an aligned code address outside HmiMain's text, i.e. in a shared
           library; HmiMain calls it anyway). Any other value: no hook. */
        int mine = cur == (unsigned long)h.hook;
        int other = cur && !mine && cur != h.orig && !(cur & 1UL) && !tui_code_ptr(cur);   /* not HmiMain code */
        int ok = slot && (cur == h.orig || mine || other) &&
                 g[0] == kKeyGetterSig[0] && g[1] == kKeyGetterSig[1] && g[2] == kKeyGetterSig[2];
        if (ok) {
            key_quiet_find(&g_kq[k], h.orig, 3, k ? "keys panel" : "keys mfl");   /* before the hook can run */
            if (!mine) g_kh_next[k] = other ? cur : 0;
            g_kh_in_next[k] = 0;
            h.slot = slot;
            if (!mine) *slot = (unsigned long)h.hook;   /* one aligned store */
        }
        clog_val(k ? "keys panel hook" : "keys mfl hook", ok ? 1 : slot ? (int)cur : 0);
        if (ok && g_kh_next[k]) clog_val(k ? "keys panel: in front of another plugin's hook" : "keys mfl: in front of another plugin's hook", (int)g_kh_next[k]);
    }
    roller_install(self);
    tuiv_install(self);
    gps_install(self);
}
/* Only gives an entry back if it still holds our hook: what was there before (another plugin's hook, or HmiMain's). */
static void keys_restore() {
    for (int k = 0; k < 2; ++k) {
        KeyHook& h = g_kh[k];
        if (!h.slot) continue;
        if (*h.slot == (unsigned long)h.hook) *h.slot = g_kh_next[k] ? g_kh_next[k] : h.orig;
        h.slot = 0;
        key_quiet_reset(&g_kq[k]);
    }
    if (g_key_held && g_cp_input) { g_cp_input(CICPLAY_IN_BUTTON, g_key_held - 1, 0); }
    g_key_held = 0;
    for (int k = 0; k < 2; ++k)
        if (g_key_btn[k].swallowed || g_key_btn[k].held_btn_p1) mfl_btn_release_held(&g_key_btn[k], "skip key", "session end");
    roller_restore();
    ptt_restore();
    tel_restore();
    tui_key_restore();
    tuiv_restore();
    gps_restore();
}

/* ======================= auto-open ======================= */
/* A thread started at create (CPPlugin.cpp ao_thread) asks the starter for io-usb, waits CPL_AUTO_EARLY_DELAY_S when
 * that request was sent (else CPL_AUTO_DELAY_S), loads libcicplay, then:
 *  - stays off unless the HmiMain profile and the HMI executor checks passed
 *    (iba_profile_select(), iba_capture_pu()): Connect must run on the HMI thread;
 *  - stays off if autostart.off exists (Auto-open button), or if CPPlugin left
 *    autostart.run there (a crash during an automatic start: sh_auto_crash());
 *  - waits for io-usb (CPL_IO_USB): at CIC boot io-usb comes up after this thread starts
 *    (~24 s with the early request; ~40 s if the starter could not be asked). If it goes away,
 *    the watch on it is dropped, and armed anew when it is back;
 *  - loads libcicplay and starts its USB watch (cicplay_watch_start, libusbdi
 *    insertion callback in usb_qnx.c: 05ac:12a8 / 12ac). Not while a session runs. An iPhone
 *    the watch already lists when it arms is looked at at once; otherwise the first look is
 *    CPL_AUTO_SETTLE_MS after io-usb came up. An Apple phone attached (or already there
 *    when it arms) and no session running, no other cicaalive running, at
 *    least CPL_AUTO_COOLDOWN_MS after the last session: write autostart.run
 *    (fsync), start libcicplay's session and auxsrc (ao_ahead()), post Connect to the HMI thread, which goes on with
 *    that session. The page opens when the picture runs
 *    (message("Player started.")); autostart.run goes CPL_AUTO_OK_MS after the first picture,
 *    CPL_AUTO_ALIVE_MS after the start without one (ao_alive()), or when the session has ended (ao_done()).
 *  - CPL_AUTO_MAX_FAILS automatic starts in a row without a picture pause it until
 *    the Auto-open button is pressed (a phone that fails every time would otherwise
 *    be retried at each re-enumeration). */
/* The automatic start's parts that need nothing of the HMI thread, ahead of its Connect there: that job can wait many
 * seconds for HmiMain's executor while the CIC starts, and the phone's side (the dongle's firmware, Bluetooth, Wi-Fi,
 * pairing) takes longer than everything else. cicplay_start only starts libcicplay's worker thread; do_connect then goes on
 * with the session (keys, poll thread, display), or ao_cancel ends it. Not while a display of the last session is still
 * closing: do_connect refuses then. auxsrc, the DSP link and the decoder probe (prep_start): the session's poll thread takes
 * their results. */
static void ao_ahead() {
    g_bye = 0;                           /* a Disconnect from here on is meant for this start */
    if (!g_cp_start || close_left()) return;
    aux_start(); g_aux_ahead = g_aux_pid != 0;
    if (g_logs) mkdir(CPL_LOGDIR, 0755);
    int rc = g_cp_start();
    if (rc != 0) { clog_val("auto-open: session not started ahead of Connect, rc", rc); return; }
    pthread_mutex_lock(g_auto_mtx); g_ao_ahead = 1; pthread_mutex_unlock(g_auto_mtx);
    clog("auto-open: session started ahead of Connect");
    prep_start();
}
static void ao_trigger() {
    if (g_cp_polling || auto_busy_control()) return;
    int other = foreign_live();
    if (other) { clog_val("auto-open: a cicaalive that is not ours runs, not starting; pid", other); return; }
    if (!auto_mark_write()) { clog("auto-open: cannot write the marker, not starting"); return; }
    g_ao_running = 1; g_ao_marked = 1; g_ao_trigger_ms = mono_ms();
    ao_ahead();
    if (!hmi_post(JOB_CONNECT_AUTO)) ao_cancel("auto-open: HMI executor refused");
}
/* A phone waiting for an automatic start: dropped if it is our own session's re-enumeration,
   kept while the cooldown after the last session runs, else started (if still there). */
static void ao_take(int* pending) {
    if (!*pending) return;
    if (g_cp_polling || g_ao_running || g_ao_need_unplug) *pending = 0;   /* our own session's re-enumeration */
    else if ((unsigned long)(mono_ms() - g_ao_last_end) >= (unsigned long)CPL_AUTO_COOLDOWN_MS || !g_ao_last_end) {
        *pending = 0;
        if (g_cp_present()) ao_trigger();
    }
}
static int ao_eval() {
    if (!iba_profile_select() || !g_iba_marshal_ok) return AO_NOHMI;
    if (g_ao_crash) return AO_CRASH;
    if (g_ao_off) return AO_OFF;
    if (g_ao_fails >= CPL_AUTO_MAX_FAILS) return AO_PAUSED;
    return AO_ON;
}

/* ---- the owner's manual sync, paused while CarPlay starts ---- */
/* In the first minutes after a CIC start, the media engine (MME) syncs the owner's manual store (CPL_MME_IBA_PATH) at
 * the priority of HmiMain's executor thread while the SH4 is near fully busy, and each HMI job of the display start can
 * wait seconds for that thread. While Auto-open is on and a CarPlay start is near (the armed watch lists an iPhone, an
 * automatic start runs, or a session has no picture yet), the auto-open thread pauses that sync: once per CIC start,
 * only within CPL_MME_WINDOW_MS of the thread's start, and only while the store is syncing. It resumes it on the first
 * of: the picture on for CPL_AUTO_OK_MS; an automatic start that ended without picture or was not made; the end of a
 * session; Auto-open off or disarmed; no CarPlay start CPL_MME_NO_START_MS after the pause; CPL_MME_MAX_MS after the
 * pause; the plugin's end. MME keeps nothing per client (closing the connection does not resume), so every way out
 * resumes explicitly; a CIC restart clears a pause.
 * libmme and libqdb are loaded at run time (HmiMain does not link libmme). MME's calls time out after
 * CPL_MME_API_TIMEOUT_MS. The store is the one row of MME's mediastores table whose mountpath is CPL_MME_IBA_PATH (with
 * or without a trailing slash); with none or several, nothing is paused. Nothing is shown on screen. */
#ifndef ETIMEDOUT
#define ETIMEDOUT 260
#endif
typedef void* (*mme_connect_t)(const char*, unsigned);
typedef int (*mme_hdl_t)(void*);
typedef int (*mme_timeout_t)(void*, unsigned);
typedef int (*mme_status_t)(void*, unsigned long long, void*);
typedef int (*mme_suspend_t)(void*, unsigned long long, int);
typedef int (*mme_resume_t)(void*, unsigned long long);
typedef void* (*qdb_connect_t)(const char*, int);
typedef void* (*qdb_query_t)(void*, int, const char*, ...);
typedef int (*qdb_int_t)(void*);
typedef void* (*qdb_cell_t)(void*, int, int);
enum { MF_CONNECT, MF_DISCONNECT, MF_TIMEOUT, MF_STATUS, MF_SUSPEND, MF_RESUME,
       QF_CONNECT, QF_QUERY, QF_ROWS, QF_CELL, QF_FREE, QF_DISCONNECT, MF_N };
static void* g_mme_fn[MF_N];
enum { MME_IDLE, MME_LOOKUP, MME_READY, MME_PAUSED, MME_DONE };
static volatile int g_mme = MME_IDLE;
static volatile int g_mme_quit = 0;            /* the plugin ends: no pause any more */
static unsigned long long g_mme_msid = 0;
static void* g_mme_h = 0;                      /* MME connection, under g_mme_mtx */
static long g_mme_t0 = 0, g_mme_paused_ms = 0;
static int g_mme_started = 0;                  /* a CarPlay start was seen since the pause */
static int g_mme_resume_fails = 0;
static int g_mme_said = 0;                     /* MME_SAID_*: repeated failures logged once */
enum { MME_SAID_QDB = 1, MME_SAID_QUERY = 2, MME_SAID_ROWS = 4, MME_SAID_STATUS = 8, MME_SAID_CTRL = 16 };
static unsigned long g_mme_mtx[16];
static volatile int g_mme_mtx_ready = 0;
static void mme_fail(const char* what, int rc, int err) {
    char b[160]; unsigned n = put_str(b, 0, "MME: "); n = put_str(b, n, what);
    n = put_str(b, n, " failed, rc="); n = put_int(b, n, rc); n = put_str(b, n, " errno="); n = put_int(b, n, err); b[n] = 0;
    clog(b);
}
/* libmme and libqdb with every function used. 0: something missing (said), nothing is paused in this CIC start. */
static int mme_load() {
    static const char* const kName[MF_N] = {
        "mme_connect", "mme_disconnect", "mme_set_api_timeout", "mme_sync_get_msid_status", "mme_sync_suspend",
        "mme_sync_resume", "qdb_connect", "qdb_query", "qdb_rows", "qdb_cell", "qdb_freeresult", "qdb_disconnect"};
    void* m = dlopen(CPL_MME_LIB, 2 /* RTLD_NOW */);
    if (!m) { clog("MME: " CPL_MME_LIB " not loaded: the owner's manual sync is not paused"); return 0; }
    void* q = dlopen(CPL_QDB_LIB, 2 /* RTLD_NOW */);
    if (!q) { clog("MME: " CPL_QDB_LIB " not loaded: the owner's manual sync is not paused"); return 0; }
    for (int i = 0; i < MF_N; ++i) {
        g_mme_fn[i] = dlsym(i < QF_CONNECT ? m : q, kName[i]);
        if (g_mme_fn[i]) continue;
        char b[112]; unsigned n = put_str(b, 0, "MME: no "); n = put_str(b, n, kName[i]);
        n = put_str(b, n, ": the owner's manual sync is not paused"); b[n] = 0; clog(b);
        return 0;
    }
    return 1;
}
/* MME's id of the owner's manual store, from its database. 1: found (logged with the mountpath). */
static int mme_lookup() {
    static const char kPath[] = CPL_MME_IBA_PATH;
    void* db = ((qdb_connect_t)g_mme_fn[QF_CONNECT])(CPL_MME_QDB, 0);
    if (!db) {
        int e = errno;
        if (!(g_mme_said & MME_SAID_QDB)) { g_mme_said |= MME_SAID_QDB; mme_fail("qdb_connect " CPL_MME_QDB, -1, e); }
        return 0;
    }
    /* qdb_query formats its text as printf does: "%%" is LIKE's "%". msid as text: no assumption on how qdb hands out
       an INTEGER cell. */
    void* r = ((qdb_query_t)g_mme_fn[QF_QUERY])(db, 0, "SELECT msid||'', mountpath FROM mediastores WHERE mountpath LIKE '"
                                                CPL_MME_IBA_PATH "%%' AND available=1");
    int e = errno;
    int rows = r ? ((qdb_int_t)g_mme_fn[QF_ROWS])(r) : -1;
    int matching = 0; unsigned long long id = 0; char seen[96]; seen[0] = 0;
    for (int i = 0; i < rows && i < 16; ++i) {
        const char* s = (const char*)((qdb_cell_t)g_mme_fn[QF_CELL])(r, i, 0);
        const char* mp = (const char*)((qdb_cell_t)g_mme_fn[QF_CELL])(r, i, 1);
        if (!s || !mp) continue;
        if (!seen[0]) copy_str(seen, mp, sizeof seen);
        unsigned k = 0; while (kPath[k] && mp[k] == kPath[k]) ++k;
        if (kPath[k] || !(mp[k] == 0 || (mp[k] == '/' && mp[k + 1] == 0))) continue;   /* another store below the same path */
        unsigned long long v = 0; unsigned d = 0;
        for (; d < 19 && s[d] >= '0' && s[d] <= '9'; ++d) v = v * 10 + (unsigned)(s[d] - '0');
        if (!d || s[d] || !v) continue;   /* msid 0 means every store to MME */
        ++matching; id = v; copy_str(seen, mp, sizeof seen);
    }
    if (r) ((qdb_int_t)g_mme_fn[QF_FREE])(r);
    ((qdb_int_t)g_mme_fn[QF_DISCONNECT])(db);
    char b[240]; unsigned n;   /* the longest line: ~90 + the mountpath (< 96) */
    if (matching == 1) {
        g_mme_msid = id;
        n = put_str(b, 0, "MME: owner's manual store msid="); n = put_int(b, n, (int)id);
        n = put_str(b, n, " mountpath="); n = put_str(b, n, seen); b[n] = 0; clog(b);
        return 1;
    }
    if (rows < 0) {
        if (!(g_mme_said & MME_SAID_QUERY)) { g_mme_said |= MME_SAID_QUERY; mme_fail("mediastores query", -1, e); }
    } else if (!(g_mme_said & MME_SAID_ROWS)) {
        g_mme_said |= MME_SAID_ROWS;
        n = put_str(b, 0, "MME: no single owner's manual store (yet), tried each second: rows="); n = put_int(b, n, rows);
        n = put_str(b, n, " matching="); n = put_int(b, n, matching);
        n = put_str(b, n, " mountpath="); n = put_str(b, n, seen); b[n] = 0; clog(b);
    }
    return 0;
}
static void mme_close_locked() {
    if (g_mme_h) ((mme_hdl_t)g_mme_fn[MF_DISCONNECT])(g_mme_h);
    g_mme_h = 0;
}
/* Under g_mme_mtx, paused. 1: done with it (resumed, or given up after CPL_MME_RESUME_TRIES failures). */
static int mme_resume_locked(const char* why) {
    int rc = ((mme_resume_t)g_mme_fn[MF_RESUME])(g_mme_h, g_mme_msid);
    if (rc != 0) {
        mme_fail("sync_resume", rc, errno);
        if (++g_mme_resume_fails < CPL_MME_RESUME_TRIES) return 0;
        clog_val("MME: sync_resume failed every time, the owner's manual sync stays paused until the CIC restarts; tries",
                 g_mme_resume_fails);
    } else {
        char b[160]; unsigned n = put_str(b, 0, "MME: sync resumed ("); n = put_str(b, n, why); n = put_str(b, n, ")"); b[n] = 0;
        clog(b);
    }
    mme_close_locked();
    g_mme = MME_DONE;
    return 1;
}
/* Paused: the reason to resume now, or 0. */
static const char* mme_why(int armed, long now) {
    if (!armed) return "Auto-open off or disarmed";
    if (g_live_disp && g_session_shown && (unsigned long)(now - g_live_disp_ms) > (unsigned long)CPL_AUTO_OK_MS) return "picture on";
    int end = g_mme_ao_end;
    if (end == MME_AO_SHOWN) return "picture on";
    if (end == MME_AO_NO_PICTURE) return "automatic start without picture";
    if (end == MME_AO_NOT_MADE && !g_cp_polling) return "automatic start not made";
    if (g_ao_last_end && g_ao_last_end - g_mme_paused_ms >= 0) return "session ended";
    if (g_cp_polling || g_ao_running) g_mme_started = 1;
    unsigned long since = (unsigned long)(now - g_mme_paused_ms);
    if (!g_mme_started && since >= (unsigned long)CPL_MME_NO_START_MS) return "no CarPlay start";
    if (since >= (unsigned long)CPL_MME_MAX_MS) return "time cap";
    return 0;
}
/* Each pass of the auto-open thread. on: Auto-open is on (ao_eval); watching: the USB watch is armed. */
static void mme_pass(int on, int watching) {
    if (g_mme == MME_DONE || g_mme_quit || !g_mme_mtx_ready) return;
    long now = mono_ms();
    if (g_mme == MME_PAUSED) {
        const char* why = mme_why(on && watching, now);
        if (!why) return;
        pthread_mutex_lock(g_mme_mtx);
        if (g_mme == MME_PAUSED) mme_resume_locked(why);
        pthread_mutex_unlock(g_mme_mtx);
        return;
    }
    if (!on) return;                                   /* Auto-open off or paused: MME is not touched */
    if ((unsigned long)(now - g_mme_t0) > (unsigned long)CPL_MME_WINDOW_MS) {
        if (g_mme_said & MME_SAID_CTRL && !g_mme_h && g_mme == MME_READY) clog("MME: no " CPL_MME_CTRL " in the start window: the owner's manual sync is not paused");
        else if (g_mme == MME_LOOKUP) clog("MME: owner's manual store not found in the start window: its sync is not paused");
        else if (g_mme == MME_READY) clog("MME: start window over, the owner's manual sync was not paused (not syncing while a CarPlay start was near)");
        pthread_mutex_lock(g_mme_mtx); mme_close_locked(); g_mme = MME_DONE; pthread_mutex_unlock(g_mme_mtx);
        return;
    }
    if (g_mme == MME_IDLE && !watching) { g_mme_t0 = now; return; }   /* nothing of MME before io-usb is there: a slow answer would hold up the arming */
    if (g_mme == MME_IDLE) { if (!mme_load()) { g_mme = MME_DONE; return; } g_mme = MME_LOOKUP; }
    if (g_mme == MME_LOOKUP) { if (!mme_lookup()) return; g_mme = MME_READY; }
    /* a CarPlay start is near: a session without its picture yet, an automatic start, or an iPhone the watch lists
       that is not the one a session already ran with */
    int near = g_cp_polling ? !g_session_shown
                            : g_ao_running || (!g_ao_need_unplug && g_cp_present && g_cp_present());
    if (!watching || !near) return;
    if (!g_mme_h) {
        void* h = ((mme_connect_t)g_mme_fn[MF_CONNECT])(CPL_MME_CTRL, 0);
        if (!h) {   /* not there yet: MME makes it after its database answers. Tried again in each pass of the window. */
            int e = errno;
            if (!(g_mme_said & MME_SAID_CTRL)) { g_mme_said |= MME_SAID_CTRL; mme_fail("mme_connect " CPL_MME_CTRL " (tried each second)", -1, e); }
            return;
        }
        clog("MME: connected to " CPL_MME_CTRL);
        int rc = ((mme_timeout_t)g_mme_fn[MF_TIMEOUT])(h, CPL_MME_API_TIMEOUT_MS);
        if (rc != 0) { mme_fail("mme_set_api_timeout", rc, errno); ((mme_hdl_t)g_mme_fn[MF_DISCONNECT])(h); g_mme = MME_DONE; return; }
        pthread_mutex_lock(g_mme_mtx);
        if (g_mme_quit) ((mme_hdl_t)g_mme_fn[MF_DISCONNECT])(h);
        else g_mme_h = h;
        pthread_mutex_unlock(g_mme_mtx);
    }
    pthread_mutex_lock(g_mme_mtx);
    if (g_mme_h && !g_mme_quit && g_mme == MME_READY) {
        /* mme_sync_status_t: u64 msid, u16 completed @8, current @10, pending @12 (24 bytes); zeros: not syncing */
        unsigned short st[16];
        for (int i = 0; i < 16; ++i) st[i] = 0;
        int rc = ((mme_status_t)g_mme_fn[MF_STATUS])(g_mme_h, g_mme_msid, st);
        int e = errno;
        if (rc != 0) {
            if (!(g_mme_said & MME_SAID_STATUS)) { g_mme_said |= MME_SAID_STATUS; mme_fail("sync_get_msid_status", rc, e); }
        } else if (st[5]) {
            rc = ((mme_suspend_t)g_mme_fn[MF_SUSPEND])(g_mme_h, g_mme_msid, 0);
            e = errno;
            /* A timeout leaves it unknown whether MME took it: taken as paused, so that it is resumed. */
            if (rc == 0 || e == ETIMEDOUT || e == EINTR) {
                g_mme = MME_PAUSED; g_mme_paused_ms = mono_ms(); g_mme_ao_end = MME_AO_NONE; g_mme_resume_fails = 0;
                g_mme_started = g_cp_polling || g_ao_running;
                if (rc != 0) mme_fail("sync_suspend (taken as suspended)", rc, e);
                char b[160]; unsigned n = put_str(b, 0, "MME: sync suspended (completed "); n = put_int(b, n, st[4]);
                n = put_str(b, n, ", current "); n = put_int(b, n, st[5]); n = put_str(b, n, ", pending "); n = put_int(b, n, st[6]);
                n = put_str(b, n, ")"); b[n] = 0; clog(b);
            } else {
                mme_fail("sync_suspend", rc, e);
                mme_close_locked(); g_mme = MME_DONE;
            }
        }
    }
    pthread_mutex_unlock(g_mme_mtx);
}
/* The plugin ends (hmi_destroy, or the auto-open thread's end): a pause is resumed now, nothing is paused after. */
static void mme_stop(const char* why) {
    if (!g_mme_mtx_ready) return;
    pthread_mutex_lock(g_mme_mtx);
    g_mme_quit = 1;
    while (g_mme == MME_PAUSED && !mme_resume_locked(why)) {}
    mme_close_locked(); g_mme = MME_DONE;
    pthread_mutex_unlock(g_mme_mtx);
}

/* The auto-open thread's second, cut short as soon as io-usb is there (waiting for it: usb_ms 0) or the settle is over. */
static int ao_settled(long armed, long usb_ms) {
    long now = mono_ms();
    /* After a session the phone comes back as a new device, seconds later: then the whole settle from the arming on. */
    if (g_ao_last_end || g_ao_need_unplug) usb_ms = armed;
    return (unsigned long)(now - usb_ms) >= (unsigned long)CPL_AUTO_SETTLE_MS && (unsigned long)(now - armed) >= (unsigned long)CPL_AUTO_ARMED_MS;
}
static void ao_wait(int for_usb, int for_settle, long armed, long usb_ms) {
    if (!for_usb && !for_settle) { sleep(1); return; }
    for (int i = 0; i < 5; ++i) {
        struct timespec t = {0, 200000000}; nanosleep(&t, 0);
        if (for_usb ? file_exists(CPL_IO_USB) : ao_settled(armed, usb_ms)) return;
    }
}
static void hmi_ao_loop(volatile int* quit_flag) {
    if (!quit_flag || *quit_flag || !g_app) return;
    g_ao_off = file_exists(CPL_AUTO_OFF);
    g_ao_crash = file_exists(CPL_AUTO_MARK);
    if (g_ao_crash) clog("auto-open: autostart.run is there (CPPlugin took it for a crash) -> off");
    /* early: the watch listed an iPhone when it armed, so it is looked at before the settle; io-usb's
       own reports of that phone, if they come during the settle, are then not a new plug-in. */
    int watching = 0, pending = 0, last = 0, waiting = 0, early = 0;
    long armed = 0, tried = 0, usb_ms = 0;   /* usb_ms: io-usb first seen (again), 0 not there */
    int first = 1, said_wait = 0;
    if (!g_mme_mtx_ready) g_mme_mtx_ready = pthread_mutex_init(g_mme_mtx, 0) == 0;
    g_mme_t0 = mono_ms();
    while (!(*quit_flag) && g_app) {
        int st = ao_eval();
        int on = st == AO_ON;
        int usb = file_exists(CPL_IO_USB);
        if (!usb) { g_ao_usb_tries = 0; usb_ms = 0; }      /* io-usb's next start counts anew */
        else if (!usb_ms) {
            usb_ms = mono_ms(); if (!usb_ms) usb_ms = 1;
            if (!first) clog("[cpl.iousb.up] io-usb up");   /* there at the loop's start: CPPlugin has said it */
        }
        first = 0;
        /* A failed library load stays latched. Watch failures belong to
           one io-usb lifetime and are reset above only when it goes away. */
        if (st == AO_ON && !watching && !g_ao_lib_failed && g_ao_usb_tries < CPL_AUTO_USB_TRIES &&
            !g_cp_polling && usb &&
            (!g_ao_usb_tries || (unsigned long)(mono_ms() - tried) >= (unsigned long)CPL_AUTO_USB_RETRY_MS)) {
            if (!load_lib(0) || !g_cp_watch_start) { g_ao_lib_failed = 1; clog("auto-open: libcicplay not usable"); }
            else if (g_cp_watch_start() != 0) {
                tried = mono_ms();
                clog_val("auto-open: io-usb is up but no USB watch, attempt", ++g_ao_usb_tries);
            } else {
                watching = 1; g_ao_usb_tries = 0; armed = mono_ms();
                last = g_cp_arrivals(); pending = g_cp_present(); clog_val("auto-open armed, iPhone present", pending);
                /* Only a cabled iPhone is started early: with just the wireless dongle listed, the cabled phone's
                   report may still come during the settle, and a Connect before it would go wireless. */
                early = pending && g_cp_wired && g_cp_wired();
            }
        } else if (watching && st != AO_ON) { g_cp_watch_stop(); watching = 0; pending = early = 0; clog("auto-open disarmed"); }
        /* io-usb gone: the connection to it is dead (a Connect would reuse it). Not under a session. */
        else if (watching && !usb && !g_cp_polling && !g_ao_ahead) { g_cp_watch_stop(); watching = 0; pending = early = 0; clog("auto-open: io-usb gone, disarmed"); }
        if (st == AO_ON && !watching && !usb) { if (!waiting) { waiting = 1; clog("auto-open: waiting for io-usb"); } }
        else waiting = 0;
        if (st == AO_ON && (g_ao_lib_failed || g_ao_usb_tries >= CPL_AUTO_USB_TRIES)) st = AO_NOLIB;
        else if (st == AO_ON && !watching) st = AO_WAIT;
        if (st != g_ao_state) { g_ao_state = st; status_line(g_app); }
        /* Connect posted but not run: while the CIC starts the job can wait longer than the phone takes to connect, so its
           session is kept while it lives. Given up when there is none, or HmiMain's executor never answers. The marker
           goes as in a session without a picture (ao_alive). */
        if (g_ao_running && !g_cp_polling) {
            unsigned long since = (unsigned long)(mono_ms() - g_ao_trigger_ms);
            if (g_ao_marked && since > (unsigned long)CPL_AUTO_ALIVE_MS) {
                g_ao_marked = 0; unlink(CPL_AUTO_MARK); unlink(CPL_AUTO_RETRY); clog("auto-open: marker removed, Connect still waits");
            }
            if (since > (unsigned long)(ao_waits() ? CPL_AUTO_JOB_MAX_MS : CPL_AUTO_JOB_MS)) ao_cancel("auto-open: Connect did not run on the HMI thread");
            else if (since > (unsigned long)CPL_AUTO_JOB_MS && !said_wait) { said_wait = 1; clog("auto-open: Connect still waits for the HMI thread; the phone's session goes on"); }
        } else said_wait = 0;
        int settled = watching && ao_settled(armed, usb_ms);
        /* The phone was there when the watch armed: start it now, not after the settle. */
        if (watching && !settled && early) ao_take(&pending);
        if (settled) {
            int n = g_cp_arrivals();
            /* Arrivals counted during the settle after an early look are io-usb reporting the phone it
               already listed (or our session's re-enumeration): that phone has had its one look. */
            if (n != last && early) { last = n; clog("auto-open: iPhone reported again after arming, taken as seen"); }
            else if (n != last) { last = n; pending = 1; clog("auto-open: iPhone attached"); }
            early = 0;
            /* After a session (also after Disconnect) only a new plug-in counts: the phone
               re-enumerates when a session switches it to CarPlay mode or lets it go. */
            if (g_ao_need_unplug && !g_cp_polling && !g_cp_present()) { g_ao_need_unplug = 0; clog("auto-open: iPhone unplugged"); }
            ao_take(&pending);
        }
        /* After a USB hang. Tried each second while the old picture is still closing, then given up. */
        if (g_usb_again && !g_cp_polling && !g_ao_running) {
            unsigned long since = (unsigned long)(mono_ms() - g_usb_again_ms);
            if (since > (unsigned long)CPL_USB_AGAIN_GIVE_UP_MS) { g_usb_again = 0; clog("USB hang: not reconnected, press Connect"); }
            else if (since >= (unsigned long)CPL_AUTO_COOLDOWN_MS) {
                ao_trigger();
                if (g_ao_running) { g_usb_again = 0; ++g_usb_agains; clog("USB hang: connecting again"); }
            }
        }
        /* after this pass's Connect: the database lookup must not delay it */
        mme_pass(on, watching);
        ao_wait(st == AO_WAIT && on && !watching && !usb_ms, watching && !ao_settled(armed, usb_ms), armed, usb_ms);
    }
    mme_stop("plugin quit");
    if (watching && g_cp_watch_stop) g_cp_watch_stop();
}

static void hmi_on_connect(void* app) {
    status_line(app);
    do_connect(app, 0);
}
static void hmi_on_disconnect(void* app) {
    g_bye = 1; g_usb_again = 0;
    if (g_cp_busy && g_cp_busy() && g_cp_input) { g_cp_input(CICPLAY_IN_BYEBYE, 0, 0); clog("Disconnect pressed"); }
    else if (!g_cp_polling) close_retry(app);
}
static void hmi_on_auto(void* app) {
    int s = g_ao_state;
    int is_off = s == AO_WAIT ? file_exists(CPL_AUTO_OFF) || file_exists(CPL_AUTO_MARK)
                              : s == AO_OFF || s == AO_CRASH || s == AO_PAUSED;
    if (is_off) {
        if (!g_ao_running) unlink(CPL_AUTO_MARK);
        unlink(CPL_AUTO_RETRY); unlink(CPL_AUTO_OFF);
        g_ao_off = 0; g_ao_crash = 0; g_ao_fails = 0; g_ao_usb_tries = 0; g_ao_lib_failed = 0;
        clog("Auto-open on");
    } else {
        touch(CPL_AUTO_OFF, 1); g_ao_off = 1;
        clog("Auto-open off");
    }
    status_line(app);
}
static void hmi_on_logs(void* app, int on) {
    g_logs = on;
    status_line(app);
}
static void hmi_on_page_open(void* app) {
    status_line(app);
}
static void hmi_on_keys(const unsigned* values, unsigned valid) {
    key_event(0, values, valid);
}
static void hmi_on_focus(int gained, int has_val) {
    focus_event(gained, has_val);
}
static void hmi_on_visible(int vis) {
    visible_event(vis);
}
static void hmi_destroy() {
    g_prep_stop = 1;
    mme_stop("plugin quit");   /* first: a paused owner's manual sync is not left paused */
    keys_restore();
    tilt_release("plugin destroyed");
    tui_keys_release("plugin destroyed");
    auto_runtime_shutdown();
    /* As with 0x80, no connection request is sent from destroy (its answer would come
       to a listener target that is destroyed below). */
    if (g_v.st != V_IDLE) {
        clog_val("destroy: audio 0x31 not released, state", g_v.st);
        if (g_cp_voice_conn) g_cp_voice_conn(0);
        g_v.st = V_IDLE;
    }
    if (g_p.st != P_IDLE) {
        clog_val("destroy: audio 0x58 not released, state", g_p.st);
        if (g_cp_prompt_conn) g_cp_prompt_conn(0);
        g_p.st = P_IDLE;
    }
    route_set(0);
    /* L1 first: the capture bound back before anything else (libcicplay's atexit and signal handlers cover HmiMain's own
       end); idempotent. */
    if (g_cp_l1_release) { clog("destroy: L1 released, capture bound back"); g_cp_l1_release("plugin destroyed"); }
    /* DSP told to stop writing; the surfaces are not freed (it may still be mid-picture), they go with HmiMain. */
    if (g_cp_rgb_stop && (g_rgb_active || g_rgb_pending)) { clog("destroy: native route enable 0"); g_cp_rgb_stop(); }
    if (g_iba_target_live && pthread_self() == g_iba_tid) {
        typedef void (*Dtor)(void*); ((Dtor)iba_a(0x08d6ed6cUL))(g_iba_target); g_iba_target_live = 0;
    }
    cpl_meta_hmi_stop();   /* the entertainment page's and status bar's texts put back */
    g_app = 0;
}

static const cpl_hmi_ops kHmiOps = {
    CPL_HMI_API_VERSION,
    &hmi_on_connect,
    &hmi_on_disconnect,
    &hmi_on_auto,
    &hmi_on_logs,
    &hmi_on_page_open,
    &hmi_on_keys,
    &hmi_on_focus,
    &hmi_on_visible,
    &hmi_on_location,
    &hmi_ao_loop,
    &hmi_destroy
};
#ifndef CPL_HMI_HOST_TEST
} /* anonymous namespace */
#endif

/* CarPlay's track on the entertainment page, "CarPlay" in the status bar (cpl_meta_hmi.cpp; its own host test, meta_hmi_test). */
#include "cpl_meta_hmi.cpp"
#ifndef CPL_HMI_HOST_TEST
static void meta_sleep_ms(unsigned ms) {
    struct timespec t; t.tv_sec = ms / 1000; t.tv_nsec = (long)(ms % 1000) * 1000000L; nanosleep(&t, 0);
}
static int meta_audio_ours() { return g_route_on; }
static void meta_hmi_bind() {
    CplMetaHmiHost h;
    h.profile = g_iba_profile ? g_iba_profile->name : 0;
    h.xlat = &iba_a;
    h.hmi_pu = g_iba_marshal_ok ? g_iba_pu : 0;
    h.hmi_exec_off = g_iba_pu_exec;
    h.log = &clog;
    h.spawn = &spawn;
    h.sleep_ms = &meta_sleep_ms;
    h.now_playing = &cpl_meta_get_now_playing;
    h.audio_ours = &meta_audio_ours;
    cpl_meta_hmi_start(&h);
}
#endif

extern "C" const cpl_hmi_ops* cicplay_hmi_bind(const cpl_hmi_host* host) {
    if (!host || host->version != CPL_HMI_API_VERSION) return 0;
    g_host = *host;
    g_app = host->app;
    g_hmi_tid = host->hmi_tid;
    g_logs = host->logs_on;
    if (!g_gps_mtx_ready) g_gps_mtx_ready = (pthread_mutex_init(g_gps_mtx, 0) == 0);
    if (!g_ui_mtx_ready) g_ui_mtx_ready = (pthread_mutex_init(g_ui_mtx, 0) == 0);
    auto_runtime_init();
#ifndef CPL_HMI_HOST_TEST
    hmi_bind_cicplay();
    iba_capture_pu();
    meta_hmi_bind();
#else
    if (!g_iba_marshal_ok) iba_capture_pu();
#endif
    return &kHmiOps;
}

/* Optional exports, found by CPPlugin.so with dlsym (with an older CPPlugin.so they are just not called). */

/* The CIC's mmi.language number. On a change the settings line and the newest status line go out again. */
extern "C" void cicplay_hmi_lang(int cic_lang) {
    int lang = cpl_lang_from_cic(cic_lang);
    if (lang == g_lang) return;
    g_lang = lang;
    clog_val("texts: page language (0 en, 1 de, 2 fr, 3 it, 4 es, 5 nl, 6 pt, 7 pl)", lang);
    void* app = g_app;
    if (!app || !g_ui_mtx_ready) return;
    status_line(app);
    char last[sizeof g_ui_status];
    pthread_mutex_lock(g_ui_mtx); copy_str(last, g_ui_status, sizeof last); pthread_mutex_unlock(g_ui_mtx);
    if (last[0]) ui_send(app, MODEL_STATUS, last, 0);
}

/* A status text of CPPlugin.so's own (English): shown translated, and remembered as the newest status line. With
 * app 0 it is only remembered (what the page showed before this library was loaded). */
extern "C" void cicplay_hmi_status(void* app, const char* en) {
    if (app) ui(app, MODEL_STATUS, en);
    else status_remember(en);
}
