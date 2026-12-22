/* aapsplash: installer progress screen for the CIC, independent of the HMI.
 *
 * Asks the CIC's layer manager (usr/bin/layermanager, client library
 * libproject_qnxapp_collect_srvlayermanager_client.so) for a displayable of its own,
 * as the HMI (cid 256) and the AA/DVD video (cid 28) get theirs:
 *   lmgrComponentConnect -> lmgrRegisterDisplayable(cid, w, h, 0) -> lmgrGetVfb
 *   -> draw into that surface with libgf (by sid) -> lmgrUpdateVfb
 *   -> lmgrShowDisplayables({cid}); on exit lmgrShowDisplayables({256}) gives the
 *   screen back to the HMI (as the plugin does after AA) and the cid is unregistered.
 * Car 2026-12-01: drawing into the HMI's own surface flickered (the HMI repaints it)
 * and gf_layer_attach fails on layers 3-7 (GF_ERR_IODISPLAY: the manager owns them).
 * Client calls from the disassembly of the car library: 0 = OK; GetVfb fills
 * {uid, sid, alpha sid}; cids 0x200/0x201/0x210/0x211 are reserved.
 *
 * Usage: aapsplash [cid]   (default 300)
 * Progress comes from /tmp/aap_progress, one line: "<pct> <text>"
 *   pct 0..100 -> bar; "ERR <text>" -> red error; "EXIT" -> quit now.
 * After 100 or ERR it stays HOLD_S seconds, then quits; hard limit MAX_S.
 * Log (once): /tmp/aap_splash.log (the installer copies it to the stick).
 *
 * No QNX gf headers in the 6.3 SH SDK: the few declarations below follow
 * gf/gf.h (packed structs, <_pack1.h>), only pointers/ints are passed. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <time.h>

typedef unsigned gf_sid_t;
typedef unsigned gf_color_t;
typedef struct _gf_dev *gf_dev_t;
typedef struct _gf_display *gf_display_t;
typedef struct _gf_surface *gf_surface_t;
typedef struct _gf_context *gf_context_t;

#pragma pack(1)
typedef struct { unsigned ndisplays, flags; const char *description; unsigned vendor_id, device_id;
                 int index; long reserved[3]; } gf_dev_info_t;
typedef struct { unsigned nlayers, main_layer_index; unsigned short xres, yres; unsigned format;
                 int refresh; long reserved[6]; } gf_display_info_t;
typedef struct { gf_sid_t sid; int w, h; unsigned format, stride; unsigned char *vaddr;
                 unsigned long long paddr; int ncolors; void *colors; unsigned flags;
                 long reserved[6]; } gf_surface_info_t;
#pragma pack()

#define GF_ERR_OK 0
#define GF_DEVICE_INDEX(n) ((const char *)(n))
extern int gf_dev_attach(gf_dev_t *, const char *, gf_dev_info_t *);
extern int gf_display_attach(gf_display_t *, gf_dev_t, unsigned, gf_display_info_t *);
extern int gf_surface_attach_by_sid(gf_surface_t *, gf_dev_t, gf_sid_t);
extern void gf_surface_free(gf_surface_t);
extern gf_surface_info_t *gf_surface_get_info(gf_surface_t, gf_surface_info_t *);
extern int gf_context_create(gf_context_t *);
extern int gf_context_set_surface(gf_context_t, gf_surface_t);
extern gf_color_t gf_context_set_fgcolor(gf_context_t, gf_color_t);
extern int gf_draw_begin(gf_context_t);
extern void gf_draw_end(gf_context_t);
extern int gf_draw_rect(gf_context_t, int, int, int, int);
extern int gf_draw_flush(gf_context_t);

extern int lmgrComponentConnect(void);
extern int lmgrComponentDisconnect(void);
extern int lmgrRegisterDisplayable(int cid, int w, int h, int flags);
extern int lmgrUnregisterDisplayable(int cid);
extern int lmgrGetVfb(int cid, int out[3]);
extern int lmgrUpdateVfb(int cid);
extern int lmgrShowDisplayables(int *cids, int n, int display);

#define PROGRESS "/tmp/aap_progress"
#define LOGF "/fs/usb0/AASPLASH.TXT"
#define PAYDIR "/fs/usb0/AAP"
#define HOLD_S 8
#define MAX_S 240
#define PERIOD_US 200000

#define C_BG 0x101418
#define C_FG 0xffffff
#define C_DIM 0x8a96a3
#define C_BAR 0x2f8f4e
#define C_BARBG 0x2a3038
#define C_ERR 0xd23c3c

/* 5x7 font, bit 4 = left column. Unknown characters draw as space. */
static const char kChars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.,:-%/()_>!";
static const unsigned char kGlyph[][7] = {
    {14,17,17,31,17,17,17},{30,17,17,30,17,17,30},{14,17,16,16,16,17,14},{30,17,17,17,17,17,30},
    {31,16,16,30,16,16,31},{31,16,16,30,16,16,16},{14,17,16,23,17,17,15},{17,17,17,31,17,17,17},
    {14,4,4,4,4,4,14},{7,2,2,2,2,18,12},{17,18,20,24,20,18,17},{16,16,16,16,16,16,31},
    {17,27,21,21,17,17,17},{17,17,25,21,19,17,17},{14,17,17,17,17,17,14},{30,17,17,30,16,16,16},
    {14,17,17,17,21,18,13},{30,17,17,30,20,18,17},{15,16,16,14,1,1,30},{31,4,4,4,4,4,4},
    {17,17,17,17,17,17,14},{17,17,17,17,17,10,4},{17,17,17,21,21,21,10},{17,17,10,4,10,17,17},
    {17,17,10,4,4,4,4},{31,1,2,4,8,16,31},
    {14,17,19,21,25,17,14},{4,12,4,4,4,4,14},{14,17,1,2,4,8,31},{31,2,4,2,1,17,14},
    {2,6,10,18,31,2,2},{31,16,30,1,1,17,14},{6,8,16,30,17,17,14},{31,1,2,4,8,8,8},
    {14,17,17,14,17,17,14},{14,17,17,15,1,2,12},
    {0,0,0,0,0,12,12},{0,0,0,0,12,4,8},{0,12,12,0,12,12,0},{0,0,0,31,0,0,0},
    {24,25,2,4,8,19,3},{1,1,2,4,8,16,16},{2,4,8,8,8,4,2},{8,4,2,2,2,4,8},
    {0,0,0,0,0,0,31},{8,4,2,1,2,4,8},{4,4,4,4,4,0,4}};

static gf_context_t g_ctx;

/* All buffers of our displayable (double/triple buffered by the layer manager). */
#define MAXB 4
static gf_surface_t g_sf[MAXB];
static gf_context_t g_cx[MAXB];
static int g_sid[MAXB], g_w[MAXB], g_h[MAXB], g_n;

static void collect(gf_dev_t dev, const int vfb[3], int w, int h, FILE *log) {
    for (int k = 0; k < 3 && g_n < MAXB; k++) {
        int sid = vfb[k], dup = 0;
        if (sid < 0) continue;
        for (int i = 0; i < g_n; i++) if (g_sid[i] == sid) dup = 1;
        if (dup) continue;
        gf_surface_t sf = 0;
        int rc = gf_surface_attach_by_sid(&sf, dev, (gf_sid_t)sid);
        if (rc != GF_ERR_OK) { if (log) fprintf(log, "attach sid %d (word %d) -> %d\n", sid, k, rc); continue; }
        gf_surface_info_t si; memset(&si, 0, sizeof si);
        gf_surface_get_info(sf, &si);
        if (log) fprintf(log, "attach sid %d (word %d): %dx%d fmt=%x stride=%u\n", sid, k, si.w, si.h, si.format, si.stride);
        /* skip something that is clearly not a full-screen buffer */
        if (si.w < w / 2 || si.h < h / 2) { gf_surface_free(sf); continue; }
        gf_context_t cx;
        if (gf_context_create(&cx) != GF_ERR_OK) { gf_surface_free(sf); continue; }
        if (gf_context_set_surface(cx, sf) != GF_ERR_OK) { gf_surface_free(sf); continue; }
        g_sf[g_n] = sf; g_cx[g_n] = cx; g_sid[g_n] = sid; g_w[g_n] = si.w; g_h[g_n] = si.h; g_n++;
        if (log) { fprintf(log, "  buffer %d = sid %d\n", g_n - 1, sid); fflush(log); }
    }
}

static void rect(int x, int y, int w, int h, gf_color_t c) {
    if (w <= 0 || h <= 0) return;
    gf_context_set_fgcolor(g_ctx, c);
    gf_draw_rect(g_ctx, x, y, x + w - 1, y + h - 1);
}

static int text_w(const char *s, int sc) { return (int)strlen(s) * 6 * sc - sc; }

static void text(int x, int y, const char *s, int sc, gf_color_t c) {
    gf_context_set_fgcolor(g_ctx, c);
    for (; *s; ++s, x += 6 * sc) {
        int ch = *s >= 'a' && *s <= 'z' ? *s - 32 : *s;
        const char *p = ch == ' ' ? 0 : strchr(kChars, ch);
        if (!p) continue;
        const unsigned char *g = kGlyph[p - kChars];
        for (int r = 0; r < 7; ++r)
            for (int col = 0; col < 5; ++col)
                if (g[r] & (16 >> col))
                    gf_draw_rect(g_ctx, x + col * sc, y + r * sc, x + col * sc + sc - 1, y + r * sc + sc - 1);
    }
}

static void paint(int w, int h, int pct, int err, const char *msg) {
    rect(0, 0, w, h, C_BG);
    const char *t1 = "ANDROID AUTO";
    text((w - text_w(t1, 6)) / 2, h / 5, t1, 6, C_FG);
    const char *t2 = err ? "INSTALL FAILED" : pct >= 100 ? "INSTALLED" : "INSTALLING...";
    text((w - text_w(t2, 3)) / 2, h / 5 + 62, t2, 3, err ? C_ERR : C_DIM);
    int bx = w / 8, bw = w - 2 * bx, by = h / 2 + 20, bh = 28;
    rect(bx, by, bw, bh, C_BARBG);
    rect(bx, by, err ? bw : bw * pct / 100, bh, err ? C_ERR : C_BAR);
    char m[48];
    strncpy(m, msg, sizeof m - 1); m[sizeof m - 1] = 0;
    while (text_w(m, 3) > w - 20 && strlen(m) > 1) m[strlen(m) - 1] = 0;
    text((w - text_w(m, 3)) / 2, by + bh + 24, m, 3, C_FG);
}

static void paint_all(int w, int h, int pct, int err, const char *msg) {
    for (int i = 0; i < g_n; i++) {
        g_ctx = g_cx[i];
        if (gf_draw_begin(g_ctx) != GF_ERR_OK) continue;
        paint(w, h, pct, err, msg);
        gf_draw_flush(g_ctx);
        gf_draw_end(g_ctx);
    }
}

/* "<pct> <text>" | "ERR <text>" | "EXIT". Returns -1 to exit. */
static int read_progress(int *pct, int *err, char *msg, int n) {
    FILE *f = fopen(PROGRESS, "r");
    if (!f) return 0;
    char line[96] = "";
    if (!fgets(line, sizeof line, f)) line[0] = 0;
    fclose(f);
    line[strcspn(line, "\r\n")] = 0;
    if (!strncmp(line, "EXIT", 4)) return -1;
    char *sp = strchr(line, ' ');
    const char *t = sp ? sp + 1 : "";
    if (!strncmp(line, "ERR", 3)) { *err = 1; }
    else { *err = 0; *pct = atoi(line); if (*pct < 0) *pct = 0; if (*pct > 100) *pct = 100; }
    strncpy(msg, t, n - 1); msg[n - 1] = 0;
    return 0;
}

#define HMI_CID 256

int main(int argc, char **argv) {
    int cid = argc >= 2 ? atoi(argv[1]) : 300;
    FILE *log = fopen(LOGF, "w");
#define L(...) do { if (log) { fprintf(log, __VA_ARGS__); fflush(log); } } while (0)
    gf_dev_t dev; gf_display_t disp;
    gf_dev_info_t di; gf_display_info_t dpi;     memset(&di, 0, sizeof di); memset(&dpi, 0, sizeof dpi);
    int rc, vfb[3] = {-1, -1, -1};
    if ((rc = gf_dev_attach(&dev, GF_DEVICE_INDEX(0), &di)) != GF_ERR_OK) { L("dev_attach %d\n", rc); return 1; }
    if ((rc = gf_display_attach(&disp, dev, 0, &dpi)) != GF_ERR_OK) { L("display_attach %d\n", rc); return 1; }
    int w = dpi.xres, h = dpi.yres;
    L("display %dx%d nlayers=%u main=%u fmt=%x\n", w, h, dpi.nlayers, dpi.main_layer_index, dpi.format);
    if ((rc = lmgrComponentConnect()) != 0) { L("lmgrComponentConnect %d\n", rc); return 1; }
    if ((rc = lmgrRegisterDisplayable(cid, w, h, 0)) != 0) { L("lmgrRegisterDisplayable(%d) %d\n", cid, rc); lmgrComponentDisconnect(); return 1; }
    rc = lmgrGetVfb(cid, vfb);
    L("cid %d registered, GetVfb %d uid=%d sid=%d alpha=%d\n", cid, rc, vfb[0], vfb[1], vfb[2]);
    /* Car v4: the first frame draws fine, every update shows striped garbage: the
       displayable is double buffered and UpdateVfb flips to a buffer we never painted.
       So keep every surface GetVfb names (asked again after each update), and paint
       all of them before each UpdateVfb. */
    if (rc != 0) { L("GetVfb failed\n"); lmgrUnregisterDisplayable(cid); lmgrComponentDisconnect(); return 1; }
    collect(dev, vfb, w, h, log);
    if (!g_n) { L("no usable surface\n"); lmgrUnregisterDisplayable(cid); lmgrComponentDisconnect(); return 1; }
    w = g_w[0]; h = g_h[0];

    int pct = -1, err = 0, shown = 0; char msg[64] = "PLEASE WAIT", last_msg[64] = "";
    int last_pct = -2, last_err = -1;
    time_t start = time(0), done = 0;
    for (;;) {
        int p = pct < 0 ? 0 : pct;
        if (read_progress(&p, &err, msg, sizeof msg) < 0) break;
        if (access(PAYDIR, F_OK) != 0) { L("stick removed\n"); break; }   /* never leave the screen covered */
        pct = p;
        time_t now = time(0);
        if ((err || pct >= 100) && !done) done = now;
        if (!(err || pct >= 100)) done = 0;
        if ((done && now - done >= HOLD_S) || now - start >= MAX_S) break;
        if (pct != last_pct || err != last_err || strcmp(msg, last_msg)) {   /* draw only on change */
            paint_all(w, h, pct, err, msg);
            rc = lmgrUpdateVfb(cid);
            /* the flip may hand out a buffer not seen yet: attach and paint it too */
            int nb = g_n;
            if (lmgrGetVfb(cid, vfb) == 0) collect(dev, vfb, w, h, log);
            if (g_n != nb) { paint_all(w, h, pct, err, msg); rc = lmgrUpdateVfb(cid); }
            if (!shown) {
                int cids[1] = {cid};
                int rs = lmgrShowDisplayables(cids, 1, 0);
                L("UpdateVfb %d, ShowDisplayables(%d) %d\n", rc, cid, rs);
                shown = 1;
            }
            last_pct = pct; last_err = err; strcpy(last_msg, msg);
        }
        usleep(PERIOD_US);
    }
    if (shown) { int hmi[1] = {HMI_CID}; rc = lmgrShowDisplayables(hmi, 1, 0); L("ShowDisplayables(%d) %d\n", HMI_CID, rc); }
    for (int i = 0; i < g_n; i++) gf_surface_free(g_sf[i]);   /* contexts go with the process */
    rc = lmgrUnregisterDisplayable(cid);
    L("Unregister %d\n", rc);
    lmgrComponentDisconnect();
    if (log) fclose(log);
    return 0;
}
