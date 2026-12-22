/* cpl_meta_hmi.cpp: CarPlay's now-playing track on the entertainment details page, and "CarPlay" in the multimedia
 * status bar (cpl_meta_hmi.h). Part of libcicplay: cpl_hmi.cpp includes it.
 *
 * How HmiMain does it itself (the same in every build of kMetaBuilds, offsets apart):
 *
 * Status bar. CMultimediaStatusbar::updateAuxInFront (source 17) sets its text through the status bar object
 * (a global, returned by sb_get) with sb_set(sb, text, &icon [, temporary]). The text shown is at sb+200 and its icon
 * at sb+0xc4. The newer builds (4 arguments) keep a base text beside it: a temporary text replaces only what is shown,
 * and an empty temporary text shows the base again. B1009-500-1019C's setter has no such mode (3 arguments): the
 * text found there is kept here and written back. Beside an icon HmiMain gives the text 110 pixels, too few for
 * "CarPlay", which it then cuts; without one 165. So it is written without an icon (handle 0, ResourceHandleInvalid), as
 * HmiMain does for a station's name.
 *
 * Entertainment details (the split screen's page, CMainMenuEntertainmentSplitscreenController). Six lines, each an icon
 * and a text, both CHmiLabels (found by id and dynamic_cast to it), in two arrays {data, count}. Vtable slot +0x34
 * (refresh) writes them for the page's current source, after slot +0x38 (layout) placed or hid the lines; a change of
 * the split screen calls the layout alone. For source 17 BMW shows line 0 with its AUX text and hides the rest. For an
 * iPod (sources 43, 44) it shows artist, album and title on lines 0, 1 and 2, each with its icon: the same is done here,
 * after BMW's own refresh or layout ran, through replaced vtable slots. The page is remembered for the next track, and
 * forgotten in its destructor entries, so a destroyed page is never touched: the two slots of its vtable, and the two of
 * the vtable of its second base (the object at +0x14), which are thunks to the same two functions. Every other source, and a page of
 * another ProcUnit, is BMW's alone.
 *
 * THmiString<unsigned short> is one pointer to UTF-16 data, after a 12-byte header {refs, length, capacity}. Its
 * assignment shares the source's buffer when refs >= 0 and copies it when refs < 0. Every string handed to HmiMain
 * here is built with refs = -1 in our own static buffer: HmiMain copies it and never keeps or frees ours. */
#include "cpl_meta_hmi.h"
#include "cpl_meta.h"

/* A namespace of its own: cpl_hmi.cpp includes this file after its anonymous namespace, whose names (kExecVptr...)
 * would otherwise meet these. */
namespace cpl_meta_hmi_impl {

/* ---------------- per build ---------------- */
struct MetaBuild {
    const char* version;            /* the HmiMain profile's name: this, alone or before a space */
    unsigned long vt_label, vt_content;  /* CHmiLabel, CHmiContentData vptrs (vtable + 8) */
    unsigned long sb_get, sb_set;   /* status bar object getter, text setter */
    unsigned char sb_args;          /* 4: (sb, text, &icon, temporary); 3: (sb, text, &icon) */
    unsigned long cur_source;       /* (connection master, sink) -> the sink's current EAudioSource */
    /* The entertainment details page: its vptr (0: not supported in this build), the functions in its slots +0x34, +0x38,
     * +0 and +4, the function that places one line, the offset of its icon array (the text array is 0x10 and the source
     * 0x24 after it). */
    unsigned long vt_page, page_refresh, page_layout, page_dtor, page_dtor_del, page_place;
    unsigned short page_icons;
    /* First 16 bytes of sb_get, sb_set and cur_source as read; 0: the arrays below (by sb_args for sb_set). */
    const unsigned char *sig_sb_get, *sig_sb_set, *sig_cur_source;
    const unsigned char* sig_page;  /* 5 x 16 bytes, in the order of kPageSigs, then the two thunks' first 16; 0: the real ones */
};

/* Read in each build's HmiMain (static reading, nothing ran). Addresses as loaded (text 0x08040000). The first three
 * were read in a disassembler; the others were ported from them (1123S or 1019C) by matching each function the row
 * rests on byte for byte, the offsets included. The key is the start of the HmiMain profile's name (iba_profiles.h). */
const MetaBuild kMetaBuilds[] = {
    /* B1107-501-1123S Build 46 */
    {"B1107-501-1123S", 0x091bbfb8UL, 0x091bb928UL,
     0x089b61f4UL, 0x089b6bf4UL, 4, 0x0899e8fcUL,
     0x0917e874UL, 0x0898b818UL, 0x08991a68UL, 0x08247244UL, 0x0824728cUL, 0x08992650UL, 0x440, 0, 0, 0, 0},
    /* B1107-501-1121A Build 11 */
    {"B1107-501-1121A", 0x091ba670UL, 0x091b9fe0UL,
     0x089b5058UL, 0x089b5a58UL, 4, 0x0899d760UL,
     0x0917cf30UL, 0x0898a67cUL, 0x089908ccUL, 0x08247084UL, 0x082470ccUL, 0x089914b4UL, 0x440, 0, 0, 0, 0},
    /* B1009-500-1019C Build 91 */
    {"B1009-500-1019C", 0x08ef82b4UL, 0x08ef7c2cUL,
     0x088f2a90UL, 0x088f33c8UL, 3, 0x088debd8UL,
     0x08ebb5c4UL, 0x088cce38UL, 0x088d2a30UL, 0x08202f60UL, 0x08202fa8UL, 0x088d3504UL, 0x1a0, 0, 0, 0, 0},
    /* B1107-501-1123Q Build 41, ported by hmi_meta.py */
    {"B1107-501-1123Q", 0x091bbf98UL, 0x091bb908UL,
     0x089b61f4UL, 0x089b6bf4UL, 4, 0x0899e8fcUL,
     0x0917e854UL, 0x0898b818UL, 0x08991a68UL, 0x08247244UL, 0x0824728cUL, 0x08992650UL, 0x440, 0, 0, 0, 0},
    /* B1107-501-1123C Build 15, ported by hmi_meta.py */
    {"B1107-501-1123C", 0x091bad50UL, 0x091ba6c0UL,
     0x089b573cUL, 0x089b613cUL, 4, 0x0899de44UL,
     0x0917d610UL, 0x0898ad60UL, 0x08990fb0UL, 0x08247084UL, 0x082470ccUL, 0x08991b98UL, 0x440, 0, 0, 0, 0},
    /* B1107-501-1123I Build 23, ported by hmi_meta.py */
    {"B1107-501-1123I", 0x091baf34UL, 0x091ba8a4UL,
     0x089b5928UL, 0x089b6328UL, 4, 0x0899e030UL,
     0x0917d7f4UL, 0x0898af4cUL, 0x0899119cUL, 0x082470e4UL, 0x0824712cUL, 0x08991d84UL, 0x440, 0, 0, 0, 0},
    /* B1107-501-1123L Build 32 (profile "9283417A"), ported by hmi_meta.py */
    {"9283417A", 0x091bb7dcUL, 0x091bb14cUL,
     0x089b5df8UL, 0x089b67f8UL, 4, 0x0899e500UL,
     0x0917e09cUL, 0x0898b41cUL, 0x0899166cUL, 0x082471a4UL, 0x082471ecUL, 0x08992254UL, 0x440, 0, 0, 0, 0},
    /* B1203-490-1215A Build 105, ported by hmi_meta.py */
    {"B1203-490-1215A", 0x091ce738UL, 0x091ce0a8UL,
     0x089c117cUL, 0x089c1b7cUL, 4, 0x089a9878UL,
     0x09190eacUL, 0x0899678cUL, 0x0899c9dcUL, 0x082496fcUL, 0x08249744UL, 0x0899d5c4UL, 0x440, 0, 0, 0, 0},
    /* B1203-490-1135A Build 68, ported by hmi_meta.py */
    {"B1203-490-1135A", 0x091cbdb8UL, 0x091cb728UL,
     0x089c02a0UL, 0x089c0ca0UL, 4, 0x089a899cUL,
     0x0918e530UL, 0x089958b0UL, 0x0899bb00UL, 0x0824957cUL, 0x082495c4UL, 0x0899c6e8UL, 0x440, 0, 0, 0, 0},
    /* B1203-490-1143A Build 72, ported by hmi_meta.py */
    {"B1203-490-1143A", 0x091cd1a4UL, 0x091ccb14UL,
     0x089c0c74UL, 0x089c1674UL, 4, 0x089a9370UL,
     0x0918f91cUL, 0x08996284UL, 0x0899c4d4UL, 0x0824963cUL, 0x08249684UL, 0x0899d0bcUL, 0x440, 0, 0, 0, 0},
    /* CIC_L5 B1107-501-1121A Build 12, ported by hmi_meta.py */
    {"L5 B1107-501-1121A", 0x091b839cUL, 0x091b7d0cUL,
     0x089b4918UL, 0x089b5318UL, 4, 0x0899d020UL,
     0x0917ac5cUL, 0x08989f3cUL, 0x0899018cUL, 0x08246944UL, 0x0824698cUL, 0x08990d74UL, 0x440, 0, 0, 0, 0},
    /* CIC_L5 B1203-490-1207A Build 77, ported by hmi_meta.py */
    {"L5 B1203-490-1207A", 0x091cb978UL, 0x091cb2e8UL,
     0x089c09c4UL, 0x089c13c4UL, 4, 0x089a90c0UL,
     0x0918e0ecUL, 0x08995fd4UL, 0x0899c224UL, 0x08248fbcUL, 0x08249004UL, 0x0899ce0cUL, 0x440, 0, 0, 0, 0},
    /* B1009-500-1023B Build 103, ported by hmi_meta.py */
    {"B1009-500-1023B", 0x08ef71ccUL, 0x08ef6b44UL,
     0x088f28dcUL, 0x088f3214UL, 3, 0x088dea24UL,
     0x08eba4dcUL, 0x088ccc84UL, 0x088d287cUL, 0x08202d90UL, 0x08202dd8UL, 0x088d3350UL, 0x1a0, 0, 0, 0, 0},
    /* B1009-500-1023AJ Build 100, ported by hmi_meta.py */
    {"B1009-500-1023AJ", 0x08ef7ebcUL, 0x08ef7834UL,
     0x088f2aecUL, 0x088f3424UL, 3, 0x088dec34UL,
     0x08ebb1ccUL, 0x088cce94UL, 0x088d2a8cUL, 0x08202f9cUL, 0x08202fe4UL, 0x088d3560UL, 0x1a0, 0, 0, 0, 0},
    /* B1009-500-1023BJ Build 106, ported by hmi_meta.py */
    {"B1009-500-1023BJ", 0x08ef7e9cUL, 0x08ef7814UL,
     0x088f2aecUL, 0x088f3424UL, 3, 0x088dec34UL,
     0x08ebb1acUL, 0x088cce94UL, 0x088d2a8cUL, 0x08202f9cUL, 0x08202fe4UL, 0x088d3560UL, 0x1a0, 0, 0, 0, 0},
    /* B1009-500-1023C Build 107, ported by hmi_meta.py */
    {"B1009-500-1023C", 0x08ef71ccUL, 0x08ef6b44UL,
     0x088f28dcUL, 0x088f3214UL, 3, 0x088dea24UL,
     0x08eba4dcUL, 0x088ccc84UL, 0x088d287cUL, 0x08202d90UL, 0x08202dd8UL, 0x088d3350UL, 0x1a0, 0, 0, 0, 0},
};
/* First bytes of the functions called, the same in every row (sb_set: by its argument count). */
const unsigned char kSigSbGet[16] = {0xc6,0x2f,0xe6,0x2f,0x22,0x4f,0x06,0xc7,0x05,0xdc,0x0c,0x3c,0xf3,0x6e,0x05,0xd0};
const unsigned char kSigCurSource[16] = {0xc6,0x2f,0xe6,0x2f,0x22,0x4f,0x13,0xc7,0x12,0xdc,0x0c,0x3c,0xf8,0x7f,0x48,0x24};
const unsigned char kSigSbSet4[16] = {0x86,0x2f,0x96,0x2f,0xa6,0x2f,0xb6,0x2f,0xc6,0x2f,0xd6,0x2f,0xe6,0x2f,0xcb,0xff};
const unsigned char kSigSbSet3[16] = {0x86,0x2f,0x96,0x2f,0xc6,0x2f,0xe6,0x2f,0x22,0x4f,0x0d,0xc7,0x0c,0xdc,0x0c,0x3c};
/* The page's functions: where 16 bytes are compared, the same in every row. page_place's are the ones that take its five
 * arguments. */
struct PageSig { unsigned off; unsigned char b[16]; };
const PageSig kPageSigs[5] = {
    {0x10, {0x22,0x4f,0x18,0xc7,0x17,0xdc,0x0c,0x3c,0x28,0x91,0x18,0x3f,0xf3,0x6e,0x43,0x6d}},   /* page_refresh */
    {0x0c, {0x22,0x4f,0x0e,0xc7,0x0d,0xdc,0x0c,0x3c,0xe8,0x7f,0xf3,0x6e,0x43,0x6a,0x14,0x91}},   /* page_layout */
    {0x00, {0xc6,0x2f,0xe6,0x2f,0x22,0x4f,0x09,0xc7,0x08,0xdc,0x0c,0x3c,0x08,0xd0,0xce,0x01}},   /* page_dtor */
    {0x00, {0x86,0x2f,0xc6,0x2f,0xe6,0x2f,0x22,0x4f,0x0b,0xc7,0x0b,0xdc,0x0c,0x3c,0xf3,0x6e}},   /* page_dtor_del */
    {0x18, {0xe4,0x7f,0xf3,0x6e,0x43,0x6a,0x53,0x6b,0x63,0x6d,0x74,0x1e,0x40,0xe0,0xed,0x01}},   /* page_place */
};

/* The table in use (the host tests point it at fake builds). */
const MetaBuild* g_meta_builds = kMetaBuilds;
unsigned g_meta_nbuilds = sizeof kMetaBuilds / sizeof kMetaBuilds[0];

const int kSourceAux = 17;          /* AS_Aux_IN_Stereo_HU: connection 0x80 */
/* Base-build addresses (iba_profiles.h translates them): current ProcUnit, executor add, executor vtable and loop,
 * connection master factory. */
const unsigned long kCurPu = 0x08d5c528UL, kExecAdd = 0x08d5f9a4UL, kExecVptr = 0x0922d2b8UL,
                    kExecLoop = 0x08d5fce4UL, kCmFactory = 0x08b9d1b0UL;
const unsigned kPuScanFrom = 0x100, kPuScanTo = 0x700;   /* inside the smallest ProcUnit (0x720 bytes) */
/* Label and content-data vtable slots (byte offsets). */
const unsigned kLabelSetVisible = 0x5c, kLabelContent = 0xe0, kContentSetId = 0x8, kContentSetString = 0xc;
/* Status bar object: shown text and icon. */
const unsigned kSbText = 200, kSbIcon = 0xc4;
/* The status bar's text while CarPlay's sound is ours and current. */
const char* const kSbCarPlay = "CarPlay";
const unsigned long kSbNoIcon = 0;
/* Entertainment details page: vtable slots, and BMW's iPod lines: place(page, line, y, text rows, x), y over 1000 hides
 * the line; the icons; HmiMain's empty text. */
const unsigned kPageRefresh = 0x34, kPageLayout = 0x38, kPageDtor = 0, kPageDtorDel = 4;
/* The second base's vtable, right after: its offset-to-top word (minus the base's place in the object) and destructors. */
const unsigned kPageBaseTop = 0x58, kPageBaseDtor = 0x60, kPageBaseDtorDel = 0x64, kPageBase = 0x14;
const unsigned kPageLabels = 0x10, kPageSource = 0x24;   /* from page_icons */
const unsigned kComponentPeer = 0xc0;                   /* a component's window, which page_place moves */
enum { PAGE_LINES = 3, PAGE_COUNT = 6, PAGES_KEPT = 4 };
const unsigned kPageHide = 0x16a8, kPageRows = 2;
const unsigned kPageY[PAGE_LINES] = {0, 0x74, 0xe8};
const unsigned long kPageIcon[PAGE_LINES] = {0x1000deeaUL, 0x1000dee3UL, 0x1000dc5bUL};   /* artist, album, title */
const unsigned long kIdEmpty = 0x20000001UL;

/* ---------------- THmiString<unsigned short> we own ---------------- */
enum { STR_UNITS = 128 };
struct HmiStr {
    int refs, len, cap;             /* refs -1: HmiMain copies it */
    unsigned short d[STR_UNITS + 1];
    unsigned short* p;              /* the THmiString object: a pointer to d */
};
void str_set(HmiStr* s, const unsigned short* u, unsigned n) {
    if (n > STR_UNITS) n = STR_UNITS;
    for (unsigned i = 0; i < n; ++i) s->d[i] = u[i];
    s->d[n] = 0; s->refs = -1; s->len = (int)n; s->cap = (int)n; s->p = s->d;
}
/* A copy of one of HmiMain's THmiStrings (its object: a pointer to the data, the length 8 bytes before it). */
void str_copy_from(HmiStr* s, const void* hmi_str) {
    const unsigned short* d = *(const unsigned short* const*)hmi_str;
    int n = d ? *(const int*)((const char*)d - 8) : 0;
    str_set(s, d, n < 0 ? 0 : (unsigned)n);
}
int str_same(const void* hmi_str, const HmiStr* s) {
    const unsigned short* d = *(const unsigned short* const*)hmi_str;
    if (!d) return s->len == 0;
    if (*(const int*)((const char*)d - 8) != s->len) return 0;
    for (int i = 0; i < s->len; ++i) if (d[i] != s->d[i]) return 0;
    return 1;
}

/* ---------------- state ---------------- */
CplMetaHmiHost g_mh;
const MetaBuild* g_mb = 0;
volatile int g_mh_on = 0, g_mh_stop = 0;

/* What should be shown: filled by the poll thread, read by the jobs (a job's buffer is not touched while it is queued). */
struct Want { int active; unsigned short text[PAGE_LINES][STR_UNITS]; unsigned n[PAGE_LINES]; };
struct Job {
    volatile int pending;
    Want want;
    unsigned long run[16], run_vt[12];   /* the runnable HmiMain's executor is given (all slots do nothing) */
};
Job g_job_sb, g_job_page;
int g_sb_on = 0;                    /* the status bar may be written */

/* Applied state (owned by the thread of each display). */
struct SbState { int written; int saved; HmiStr saved_text; unsigned long saved_icon; HmiStr text; };
SbState g_sb;
HmiStr g_empty;
/* The entertainment details pages of the HMI ProcUnit, alive (a destructor hook forgets them), and the lines they should
 * show (or last showed: still the texts to find there when they are put back). */
struct PageRec { void* page; int written; unsigned long saved_icon[PAGE_LINES], saved_label[PAGE_LINES]; };
struct PageState { int on; int active; int in_bmw; int told_seen, told_again, told_peer; HmiStr line[PAGE_LINES]; PageRec rec[PAGES_KEPT]; };
PageState g_page;

/* ---------------- small helpers ---------------- */
unsigned m_put_str(char* b, unsigned n, const char* s) { while (*s) b[n++] = *s++; return n; }
unsigned m_put_hex(char* b, unsigned n, unsigned long v) {
    static const char d[] = "0123456789abcdef";
    b[n++] = '0'; b[n++] = 'x';
    for (int s = 28; s >= 0; s -= 4) b[n++] = d[(v >> s) & 15];
    return n;
}
unsigned m_put_int(char* b, unsigned n, int v) {
    char t[12]; unsigned k = 0; unsigned u = v < 0 ? (unsigned)-v : (unsigned)v;
    if (v < 0) b[n++] = '-';
    do { t[k++] = (char)('0' + u % 10); u /= 10; } while (u);
    while (k) b[n++] = t[--k];
    return n;
}
/* UTF-16 -> ASCII for the log ('?' for the rest). */
unsigned m_put_u16(char* b, unsigned n, const unsigned short* u, unsigned len, unsigned max) {
    for (unsigned i = 0; i < len && i < max; ++i) b[n++] = (char)(u[i] >= 0x20 && u[i] < 0x7f ? u[i] : '?');
    return n;
}
void mlog(const char* s) { if (g_mh.log) g_mh.log(s); }
void mlog2(const char* a, const char* b) { char t[200]; unsigned n = m_put_str(t, 0, a); n = m_put_str(t, n, b); t[n] = 0; mlog(t); }
void mlog_hex(const char* a, unsigned long v) { char t[160]; unsigned n = m_put_str(t, 0, a); n = m_put_hex(t, n, v); t[n] = 0; mlog(t); }
/* " (12 characters)": a text's length, in place of the text. */
unsigned m_put_len(char* b, unsigned n, const HmiStr* s) {
    n = m_put_str(b, n, " ("); n = m_put_int(b, n, (int)s->len); return m_put_str(b, n, " characters)");
}
void mlog_len(const char* a, const HmiStr* s) { char t[200]; unsigned n = m_put_str(t, 0, a); n = m_put_len(t, n, s); t[n] = 0; mlog(t); }
/* Only for a text of ours ("CarPlay"). */
void mlog_line(const char* a, const HmiStr* s) {
    char t[200]; unsigned n = m_put_str(t, 0, a); t[n++] = '"'; n = m_put_u16(t, n, s->d, (unsigned)s->len, 96); t[n++] = '"'; t[n] = 0; mlog(t);
}
/* s is p, or p followed by a space ("B1009-500-1023B" is not "B1009-500-1023BJ (Build 106)"). */
int is_version(const char* s, const char* p) { while (*p) if (*s++ != *p++) return 0; return *s == 0 || *s == ' '; }
int bytes_are(unsigned long a, const unsigned char* sig) {
    const unsigned char* c = (const unsigned char*)a;
    for (unsigned i = 0; i < 16; ++i) if (c[i] != sig[i]) return 0;
    return 1;
}
unsigned long word(const void* p, unsigned off) { return *(const unsigned long*)((const char*)p + off); }
void* ptr(const void* p, unsigned off) { return (void*)word(p, off); }
/* p is non-null and its vptr is vt. */
int is_a(const void* p, unsigned long vt) { return p && word(p, 0) == vt; }
typedef void* (*Fn0)();
typedef void* (*Fn1)(void*);
typedef void (*FnSetStr)(void*, const void*, int);
typedef void (*FnSetId)(void*, const unsigned long*, int);
void* vcall0(void* o, unsigned slot) { return ((Fn1)word((void*)word(o, 0), slot))(o); }

/* ---------------- executor ---------------- */
void run_noop(void*) {}
int exec_is(void* pu, unsigned off) {
    void* ex = ptr(pu, off);
    return (unsigned long)ex == g_mh.xlat(kExecVptr) && word(ex, 5 * 4) == g_mh.xlat(kExecLoop);
}
typedef void (*JobFn)(void*, int, void*);
/* Queues fn on the ProcUnit's executor with the job as its context; 0 if it was refused. */
int job_queue(Job* j, void* pu, unsigned exec_off, JobFn fn) {
    for (unsigned i = 0; i < 12; ++i) j->run_vt[i] = (unsigned long)&run_noop;
    for (unsigned i = 0; i < 16; ++i) j->run[i] = 0;
    j->run[0] = (unsigned long)j->run_vt;
    j->pending = 1;
    typedef int (*Add)(void*, void*, void*, int, void*);
    int id = ((Add)g_mh.xlat(kExecAdd))((char*)pu + exec_off, (void*)j, (void*)fn, 0, (void*)j->run);
    if (id == -1) j->pending = 0;
    return id != -1;
}
int on_pu(void* pu) { return ((Fn0)g_mh.xlat(kCurPu))() == pu; }

/* ---------------- status bar (HMI thread) ---------------- */
void* g_cm = 0;
int sb_source() {
    if (!g_cm) g_cm = ((Fn1)g_mh.xlat(kCmFactory))(0);
    typedef int (*Cur)(void*, int);
    return g_cm ? ((Cur)g_mb->cur_source)(g_cm, 0) : -1;
}
void sb_write(void* sb, const HmiStr* s, unsigned long icon) {
    if (g_mb->sb_args == 4) {
        typedef void (*Set4)(void*, const void*, const unsigned long*, int);
        ((Set4)g_mb->sb_set)(sb, &s->p, &icon, 1);   /* temporary: BMW's base text stays */
    } else {
        typedef void (*Set3)(void*, const void*, const unsigned long*);
        ((Set3)g_mb->sb_set)(sb, &s->p, &icon);
    }
}
int sb_text_ours(void* sb) { return str_same((char*)sb + kSbText, &g_sb.text); }
/* Text and icon: with our text but an icon again, HmiMain would cut it. */
int sb_ours(void* sb) { return sb_text_ours(sb) && word(sb, kSbIcon) == kSbNoIcon; }
/* Keeps what HmiMain has there, to put it back; never our own text, nor the missing icon that goes with it. */
void sb_save(void* sb) {
    unsigned long icon = word(sb, kSbIcon);
    if (sb_text_ours(sb)) { if (icon != kSbNoIcon) g_sb.saved_icon = icon; return; }
    if (g_sb.saved && icon == g_sb.saved_icon && str_same((char*)sb + kSbText, &g_sb.saved_text)) return;
    str_copy_from(&g_sb.saved_text, (char*)sb + kSbText);
    g_sb.saved_icon = icon; g_sb.saved = 1;
    char t[200]; unsigned n = m_put_str(t, 0, "meta: status bar before:");
    n = m_put_len(t, n, &g_sb.saved_text);
    n = m_put_str(t, n, " icon "); n = m_put_hex(t, n, g_sb.saved_icon); t[n] = 0; mlog(t);
}
void sb_job(void* ctx, int, void*) {
    Job* j = (Job*)ctx;
    if (g_mh_on && on_pu(g_mh.hmi_pu)) {
        void* sb = ((Fn0)g_mb->sb_get)();
        int src = sb_source();
        if (!sb) mlog("meta: status bar: no status bar object yet");
        else if (j->want.active && src == kSourceAux) {
            str_set(&g_sb.text, j->want.text[0], j->want.n[0]);   /* always kSbCarPlay */
            if (!sb_ours(sb)) {
                sb_save(sb);
                sb_write(sb, &g_sb.text, kSbNoIcon);
                mlog_line("meta: status bar, no icon, ", &g_sb.text);
            }
            g_sb.written = 1;
        } else if (g_sb.written) {
            /* Another source wrote its own text when it became current: nothing to put back then. */
            if (src == kSourceAux) {
                if (!sb_text_ours(sb)) mlog("meta: status bar: HmiMain wrote its own text already");
                else if (g_mb->sb_args == 4) { sb_write(sb, &g_empty, g_sb.saved_icon); mlog("meta: status bar put back"); }   /* HmiMain's base text and icon */
                else if (g_sb.saved) { sb_write(sb, &g_sb.saved_text, g_sb.saved_icon); mlog("meta: status bar put back"); }
                else mlog("meta: status bar: HmiMain's own text was never seen, not put back");
            } else mlog("meta: status bar: another source is current, its own text stays");
            g_sb.written = 0;
        }
    }
    j->pending = 0;
}

/* ---------------- entertainment details page (HMI thread) ---------------- */
typedef void (*FnPage)(void*);
typedef void (*FnPlace)(void*, unsigned, unsigned, unsigned, unsigned);
/* BMW's functions, kept here (not read from the row) for a call that is still inside when the plugin stops. */
FnPage g_po_refresh, g_po_layout, g_po_dtor, g_po_dtor_del;
/* Only to put them back, never called from here: BMW's thunks find their target through the caller's r12, HmiMain's GOT,
 * which is not what r12 holds in this library. The hooks call the destructor behind them instead. */
FnPage g_po_base_dtor, g_po_base_dtor_del;
void page_refresh_hook(void* self);
void page_layout_hook(void* self);
void page_dtor_hook(void* self);
void page_dtor_del_hook(void* self);
void page_base_dtor_hook(void* base);
void page_base_dtor_del_hook(void* base);
unsigned long* page_slot(unsigned off) { return (unsigned long*)(g_mb->vt_page + off); }
void page_slot_back(unsigned off, FnPage ours, FnPage bmw) {
    if (*page_slot(off) == (unsigned long)ours) *page_slot(off) = (unsigned long)bmw;   /* one aligned store */
}
void page_unhook() {
    page_slot_back(kPageRefresh, &page_refresh_hook, g_po_refresh);
    page_slot_back(kPageLayout, &page_layout_hook, g_po_layout);
    page_slot_back(kPageDtor, &page_dtor_hook, g_po_dtor);
    page_slot_back(kPageDtorDel, &page_dtor_del_hook, g_po_dtor_del);
    page_slot_back(kPageBaseDtor, &page_base_dtor_hook, g_po_base_dtor);
    page_slot_back(kPageBaseDtorDel, &page_base_dtor_del_hook, g_po_base_dtor_del);
    g_page.on = 0;
}
void page_fail(const char* what, unsigned long v) {
    mlog_hex(what, v);
    page_unhook();
    for (unsigned i = 0; i < PAGES_KEPT; ++i) g_page.rec[i].page = 0;
    mlog("meta: entertainment page: off, BMW's functions are back in its vtable");
}
/* A CHmiLabel, or a class of it that shows and fills itself the same way (BMW casts these components to CHmiLabel). */
int is_label(const void* c) {
    if (!c) return 0;
    const void* vt = (const void*)word(c, 0); const void* l = (const void*)g_mb->vt_label;
    return vt == l || (word(vt, kLabelSetVisible) == word(l, kLabelSetVisible) && word(vt, kLabelContent) == word(l, kLabelContent));
}
struct PageLines { void* icon[PAGE_LINES]; void* label[PAGE_LINES]; void* icon_c[PAGE_LINES]; void* label_c[PAGE_LINES]; };
/* The first three lines of a page of the right class, each step checked. 0: not now (it is not built yet), or not what was read (page off). */
int page_lines(void* page, PageLines* l) {
    unsigned off = g_mb->page_icons;
    unsigned ni = (unsigned)word(page, off + 4), nl = (unsigned)word(page, off + kPageLabels + 4);
    if (ni == 0 || nl == 0) return 0;
    if (ni != PAGE_COUNT || nl != PAGE_COUNT) { page_fail("meta: entertainment page: not 6 icons and 6 texts but ", ni << 16 | (nl & 0xffff)); return 0; }
    void* icons = ptr(page, off); void* labels = ptr(page, off + kPageLabels);
    if (!icons || !labels) { page_fail("meta: entertainment page: a line array is missing, icons ", (unsigned long)icons); return 0; }
    for (unsigned i = 0; i < PAGE_LINES; ++i) {
        l->icon[i] = ptr(icons, i * 4); l->label[i] = ptr(labels, i * 4);
        if (!is_label(l->icon[i])) { page_fail("meta: entertainment page: an icon is no CHmiLabel, vptr ", l->icon[i] ? word(l->icon[i], 0) : 0); return 0; }
        if (!is_label(l->label[i])) { page_fail("meta: entertainment page: a text is no CHmiLabel, vptr ", l->label[i] ? word(l->label[i], 0) : 0); return 0; }
        l->icon_c[i] = vcall0(l->icon[i], kLabelContent); l->label_c[i] = vcall0(l->label[i], kLabelContent);
        if (!is_a(l->icon_c[i], g_mb->vt_content) || !is_a(l->label_c[i], g_mb->vt_content)) {
            page_fail("meta: entertainment page: a line's content is no CHmiContentData, icon's vptr ", l->icon_c[i] ? word(l->icon_c[i], 0) : 0); return 0;
        }
    }
    return 1;
}
int page_source(const void* page) { return (int)word(page, g_mb->page_icons + kPageSource); }
void content_set_id(void* c, unsigned long id) { ((FnSetId)word((void*)word(c, 0), kContentSetId))(c, &id, 1); }
/* The id a content shows, to put back; HmiMain's empty text for a string (of the source before). */
unsigned long content_id(const void* c) {
    unsigned long type = word(c, 4);
    return type == 2 || type == 3 ? word(c, 0xc) : kIdEmpty;
}
void page_write(PageRec* r, PageLines* l, int log_lines) {
    for (unsigned i = 0; i < PAGE_LINES; ++i)   /* place moves the components' windows: all there, as for BMW's iPod page */
        if (!vcall0(l->icon[i], kComponentPeer) || !vcall0(l->label[i], kComponentPeer)) {
            if (!g_page.told_peer++) mlog("meta: entertainment page: a line has no window yet, nothing written");
            return;
        }
    if (!r->written) {
        for (unsigned i = 0; i < PAGE_LINES; ++i) { r->saved_icon[i] = content_id(l->icon_c[i]); r->saved_label[i] = content_id(l->label_c[i]); }
        char t[120]; unsigned n = m_put_str(t, 0, "meta: entertainment page before: icon "); n = m_put_hex(t, n, r->saved_icon[0]);
        n = m_put_str(t, n, ", text "); n = m_put_hex(t, n, r->saved_label[0]); t[n] = 0; mlog(t);
        log_lines = 1;
    }
    FnPlace place = (FnPlace)g_mb->page_place;
    for (unsigned i = 0; i < PAGE_LINES; ++i) {
        if (g_page.line[i].len > 0) {
            content_set_id(l->icon_c[i], kPageIcon[i]);
            ((FnSetStr)word((void*)word(l->label_c[i], 0), kContentSetString))(l->label_c[i], &g_page.line[i].p, 1);
            place(r->page, i, kPageY[i], kPageRows, 0);
        } else place(r->page, i, kPageHide, kPageRows, 0);
    }
    r->written = 1;
    if (log_lines) {
        mlog_len("meta: entertainment page artist", &g_page.line[0]);
        mlog_len("meta: entertainment page album", &g_page.line[1]);
        mlog_len("meta: entertainment page title", &g_page.line[2]);
    } else if (g_page.told_again < 5) { ++g_page.told_again; mlog("meta: entertainment page: BMW drew it again, lines written again"); }
}
int page_line_ours(const PageLines* l, unsigned i) {
    return g_page.line[i].len > 0 && word(l->label_c[i], 4) == 1 && ptr(l->label_c[i], 0xc) && str_same(ptr(l->label_c[i], 0xc), &g_page.line[i]);
}
/* BMW's content again: its own refresh (bmw_ran: it has just run) and, since that does nothing while a connection is
 * being built, its layout; then what is left of our texts (BMW does not write the lines it hides). */
void page_put_back(PageRec* r, PageLines* l, int bmw_ran) {
    g_page.in_bmw = 1;
    if (!bmw_ran) g_po_refresh(r->page);
    g_po_layout(r->page);
    for (unsigned i = 0; i < PAGE_LINES; ++i) if (page_line_ours(l, i)) {
        content_set_id(l->icon_c[i], r->saved_icon[i]); content_set_id(l->label_c[i], r->saved_label[i]);
    }
    g_page.in_bmw = 0;
    r->written = 0;
    char t[120]; unsigned n = m_put_str(t, 0, "meta: entertainment page put back, source "); n = m_put_int(t, n, page_source(r->page)); t[n] = 0; mlog(t);
}
void page_sync(PageRec* r, int bmw_ran, int log_lines) {
    if (!is_a(r->page, g_mb->vt_page)) { page_fail("meta: entertainment page: not the class read, vptr ", word(r->page, 0)); return; }
    int show = g_page.active && page_source(r->page) == kSourceAux;
    if (!show && !r->written) return;
    PageLines l;
    if (!page_lines(r->page, &l)) return;
    if (show) page_write(r, &l, log_lines);
    else page_put_back(r, &l, bmw_ran);
}
/* BMW's refresh or layout of this page has just run. */
void page_seen(void* page) {
    PageRec* r = 0;
    for (unsigned i = 0; i < PAGES_KEPT; ++i) if (g_page.rec[i].page == page) r = &g_page.rec[i];
    for (unsigned i = 0; i < PAGES_KEPT && !r; ++i) if (!g_page.rec[i].page) {
        r = &g_page.rec[i]; r->page = page; r->written = 0;
        if (g_page.told_seen < 10) {
            ++g_page.told_seen;
            char t[160]; unsigned n = m_put_str(t, 0, "meta: entertainment page seen "); n = m_put_hex(t, n, (unsigned long)page);
            n = m_put_str(t, n, ", source "); n = m_put_int(t, n, page_source(page)); t[n] = 0; mlog(t);
        }
    }
    if (r) page_sync(r, 1, 0);
}
int page_mine() { return g_page.on && on_pu(g_mh.hmi_pu); }
void page_refresh_hook(void* self) {
    if (!page_mine()) { g_po_refresh(self); return; }
    int was = g_page.in_bmw; g_page.in_bmw = 1;   /* it calls the layout slot first: one write, at the end */
    g_po_refresh(self);
    g_page.in_bmw = was;
    if (!was && g_page.on) page_seen(self);
}
void page_layout_hook(void* self) {
    g_po_layout(self);
    if (page_mine() && !g_page.in_bmw) page_seen(self);
}
void page_forget(void* self) {
    if (!page_mine()) return;
    for (unsigned i = 0; i < PAGES_KEPT; ++i) if (g_page.rec[i].page == self) {
        g_page.rec[i].page = 0; g_page.rec[i].written = 0;
        if (g_page.told_seen < 10) mlog_hex("meta: entertainment page destroyed ", (unsigned long)self);
    }
}
void page_dtor_hook(void* self) { page_forget(self); g_po_dtor(self); }
void page_dtor_del_hook(void* self) { page_forget(self); g_po_dtor_del(self); }
/* Destroyed through its second base: what BMW's thunk does (base to page, then the destructor), checked in page_hook. */
void page_base_dtor_hook(void* base) { page_dtor_hook((char*)base - kPageBase); }
void page_base_dtor_del_hook(void* base) { page_dtor_del_hook((char*)base - kPageBase); }
/* Where a thunk goes: add #-0x14,r4; mov.l pool,r3; add r12,r3; jmp @r3, with r12 = HmiMain's GOT, which the destructor's
 * own first instructions (kPageSigs[2]) load: mova pool,r0; mov.l pool,r12; add r0,r12. 0: it is not that code. */
unsigned long thunk_target(unsigned long thunk, unsigned long dtor) {
    static const unsigned char code[12] = {0xec,0x74,0x02,0xd3,0xcc,0x33,0x2b,0x43,0x09,0x00,0x09,0x00};
    if ((thunk & 3) || (dtor & 3)) return 0;
    for (unsigned i = 0; i < sizeof code; ++i) if (((const unsigned char*)thunk)[i] != code[i]) return 0;
    unsigned long pool = dtor + 0x2c;
    return (pool + word((const void*)pool, 0) + word((const void*)thunk, 12)) & 0xffffffffUL;
}
/* The entry of the second base's vtable is a thunk to dtor. */
int thunk_ok(unsigned long entry, unsigned long dtor, unsigned which) {
    if (g_mb->sig_page) return bytes_are(entry, g_mb->sig_page + 16 * (5 + which));
    return thunk_target(entry, g_mb->page_dtor) == dtor;
}
void page_job(void* ctx, int, void*) {
    Job* j = (Job*)ctx;
    if (g_mh_on && page_mine()) {
        g_page.active = j->want.active > 0;
        if (g_page.active)   /* else the last texts stay: page_put_back looks for them */
            for (unsigned i = 0; i < PAGE_LINES; ++i) str_set(&g_page.line[i], j->want.text[i], j->want.n[i]);
        for (unsigned i = 0; i < PAGES_KEPT && g_page.on; ++i) if (g_page.rec[i].page) page_sync(&g_page.rec[i], 0, 1);
    }
    j->pending = 0;
}
/* The slots are replaced only if the row has the page, its functions are the ones read and the slots hold them. */
void page_hook() {
    g_page.on = g_page.active = g_page.in_bmw = g_page.told_seen = g_page.told_again = g_page.told_peer = 0;
    for (unsigned i = 0; i < PAGES_KEPT; ++i) { g_page.rec[i].page = 0; g_page.rec[i].written = 0; }
    for (unsigned i = 0; i < PAGE_LINES; ++i) str_set(&g_page.line[i], 0, 0);
    if (!g_mb->vt_page) { mlog2("meta: entertainment page: not supported in this build: off; build ", g_mb->version); return; }
    if (!g_mh.hmi_pu) { mlog("meta: entertainment page: no HMI ProcUnit: off"); return; }
    const unsigned long fn[5] = {g_mb->page_refresh, g_mb->page_layout, g_mb->page_dtor, g_mb->page_dtor_del, g_mb->page_place};
    for (unsigned i = 0; i < 5; ++i)
        if (!bytes_are(fn[i] + kPageSigs[i].off, g_mb->sig_page ? g_mb->sig_page + 16 * i : kPageSigs[i].b)) {
            mlog_hex("meta: entertainment page: a function differs from the table: off; at ", fn[i]); return;
        }
    static const unsigned slot[4] = {kPageRefresh, kPageLayout, kPageDtor, kPageDtorDel};
    for (unsigned i = 0; i < 4; ++i)
        if (*page_slot(slot[i]) != fn[i]) { mlog_hex("meta: entertainment page: its vtable holds another function: off; ", *page_slot(slot[i])); return; }
    if (*page_slot(kPageBaseTop) != 0UL - kPageBase) { mlog_hex("meta: entertainment page: its second base is not at 0x14: off; ", *page_slot(kPageBaseTop)); return; }
    if (!thunk_ok(*page_slot(kPageBaseDtor), fn[2], 0) || !thunk_ok(*page_slot(kPageBaseDtorDel), fn[3], 1)) {
        mlog_hex("meta: entertainment page: its second base's destructors are not thunks to the page's: off; ", *page_slot(kPageBaseDtor)); return;
    }
    g_po_base_dtor = (FnPage)*page_slot(kPageBaseDtor); g_po_base_dtor_del = (FnPage)*page_slot(kPageBaseDtorDel);
    g_po_refresh = (FnPage)fn[0]; g_po_layout = (FnPage)fn[1]; g_po_dtor = (FnPage)fn[2]; g_po_dtor_del = (FnPage)fn[3];
    *page_slot(kPageDtor) = (unsigned long)&page_dtor_hook;   /* one aligned store each, the destructors first */
    *page_slot(kPageDtorDel) = (unsigned long)&page_dtor_del_hook;
    *page_slot(kPageBaseDtor) = (unsigned long)&page_base_dtor_hook;
    *page_slot(kPageBaseDtorDel) = (unsigned long)&page_base_dtor_del_hook;
    *page_slot(kPageLayout) = (unsigned long)&page_layout_hook;
    *page_slot(kPageRefresh) = (unsigned long)&page_refresh_hook;
    g_page.on = 1;
    mlog_hex("meta: entertainment page: hook installed, vtable ", g_mb->vt_page);
}
/* The plugin is destroyed (HMI thread): BMW's content and functions back. */
void page_stop() {
    if (!g_page.on) return;
    g_page.active = 0;
    if (on_pu(g_mh.hmi_pu))
        for (unsigned i = 0; i < PAGES_KEPT && g_page.on; ++i) if (g_page.rec[i].page) page_sync(&g_page.rec[i], 0, 0);
    if (!g_page.on) return;
    page_unhook();
    for (unsigned i = 0; i < PAGES_KEPT; ++i) g_page.rec[i].page = 0;
    mlog("meta: entertainment page: hook removed");
}

/* ---------------- poll thread ---------------- */
int want_same(const Want* a, const Want* b) {
    if (a->active != b->active) return 0;
    for (unsigned l = 0; l < PAGE_LINES; ++l) {
        if (a->n[l] != b->n[l]) return 0;
        for (unsigned i = 0; i < a->n[l]; ++i) if (a->text[l][i] != b->text[l][i]) return 0;
    }
    return 1;
}
/* One text (the others 0) or the page's three. */
void want_fill(Want* w, int active, const char* a, const char* b, const char* c) {
    const char* s[PAGE_LINES]; s[0] = a; s[1] = b; s[2] = c;
    w->active = active;
    for (unsigned l = 0; l < PAGE_LINES; ++l) w->n[l] = active && s[l] ? cpl_meta_utf16(s[l], w->text[l], STR_UNITS) : 0;
}
/* Queues the job when what it should show changed, or with refresh while active (the status bar may have been
 * rewritten). */
void offer(Job* j, void* pu, unsigned exec_off, JobFn fn, const Want* w, int refresh, int* told) {
    if (!pu || j->pending) return;
    if (want_same(&j->want, w) && !(w->active && refresh)) return;
    j->want = *w;
    if (job_queue(j, pu, exec_off, fn)) return;
    j->want.active = -1;   /* not done: offered again next round */
    if (!(*told)++) mlog("meta: an executor refused the job (add returned -1)");
}
volatile int g_poll_running = 0;
void* meta_poll(void*) {
    static struct cpl_now_playing np;
    static Want w;
    int tick = 0, told_sb = 0, told_page = 0, last = -1;
    g_poll_running = 1;
    /* The first round queues the jobs whatever the track (want.active -1 matches nothing). */
    g_job_sb.want.active = g_job_page.want.active = -1;
    while (!g_mh_stop) {
        g_mh.now_playing(&np);
        int ours = g_mh.audio_ours && g_mh.audio_ours() ? 1 : 0;
        int track = np.valid && (np.title[0] || np.artist[0] || np.album[0]) ? 1 : 0;
        if ((ours << 1 | track) != last) {
            char t[120]; unsigned n = m_put_str(t, 0, "meta: track shown "); n = m_put_int(t, n, ours && track);
            n = m_put_str(t, n, " (sound ours "); n = m_put_int(t, n, ours); n = m_put_str(t, n, ", phone sent a track ");
            n = m_put_int(t, n, track); t[n++] = ')'; t[n] = 0; mlog(t);
            last = ours << 1 | track;
        }
        int refresh = (++tick % 4) == 0;
        /* Asked again each round until it is there: the source becomes ours a moment after the sound. */
        want_fill(&w, ours, kSbCarPlay, 0, 0);
        offer(&g_job_sb, g_sb_on ? g_mh.hmi_pu : 0, g_mh.hmi_exec_off, &sb_job, &w, refresh || !g_sb.written, &told_sb);
        /* Only when it changes: BMW drawing the page again comes through the hooks. */
        want_fill(&w, ours && track, np.artist, np.album, np.title);
        offer(&g_job_page, g_page.on ? g_mh.hmi_pu : 0, g_mh.hmi_exec_off, &page_job, &w, 0, &told_page);
        g_mh.sleep_ms(500);
    }
    g_poll_running = 0;
    return 0;
}

/* ---------------- start / stop ---------------- */
void meta_start(const CplMetaHmiHost* host) {
    if (!host || (g_mh_on && !g_mh_stop)) return;
    /* Started again after a stop (plugin created again): the last poll thread ends within one round. */
    for (int i = 0; i < 4 && g_poll_running && host->sleep_ms; ++i) host->sleep_ms(500);
    if (g_poll_running) { if (host->log) host->log("meta: the last poll thread is still running: not started again"); return; }
    g_mh_on = 0; g_mb = 0;
    g_mh = *host;
    str_set(&g_empty, 0, 0);
    if (!g_mh.profile) { mlog("meta: no HmiMain profile: track not shown in the status bar or entertainment page"); return; }
    for (unsigned i = 0; i < g_meta_nbuilds; ++i)
        if (is_version(g_mh.profile, g_meta_builds[i].version)) g_mb = &g_meta_builds[i];
    if (!g_mb) { mlog2("meta: this CIC version is not supported (no addresses): track not shown; profile ", g_mh.profile); return; }
    if (!g_mh.xlat || !g_mh.spawn || !g_mh.sleep_ms || !g_mh.now_playing) { mlog("meta: host incomplete: off"); return; }
    int sb_ok = bytes_are(g_mb->sb_get, g_mb->sig_sb_get ? g_mb->sig_sb_get : kSigSbGet) &&
                bytes_are(g_mb->cur_source, g_mb->sig_cur_source ? g_mb->sig_cur_source : kSigCurSource) &&
                bytes_are(g_mb->sb_set, g_mb->sig_sb_set ? g_mb->sig_sb_set : g_mb->sb_args == 4 ? kSigSbSet4 : kSigSbSet3);
    if (!sb_ok) { mlog2("meta: status bar functions differ from the table: status bar off; build ", g_mb->version); }
    if (g_mh.hmi_pu && !exec_is(g_mh.hmi_pu, g_mh.hmi_exec_off)) { mlog("meta: HMI executor not where the plugin found it: status bar and entertainment page off"); g_mh.hmi_pu = 0; }
    g_sb_on = sb_ok && g_mh.hmi_pu;
    page_hook();
    if (!g_sb_on && !g_page.on) { mlog("meta: neither the status bar nor the entertainment page can be reached: off"); return; }
    mlog2("meta: on for ", g_mb->version);
    g_mh_stop = 0; g_mh_on = 1;
    if (g_mh.spawn(&meta_poll) != 0) { mlog("meta: poll thread not started: off"); g_mh_on = 0; page_stop(); }
}
void meta_stop() {
    if (!g_mh_on) return;
    g_mh_stop = 1;
    /* The entertainment page and the status bar are the HMI thread's: put back here at once. */
    page_stop();
    if (g_sb_on && g_sb.written && !g_job_sb.pending) { want_fill(&g_job_sb.want, 0, 0, 0, 0); g_job_sb.pending = 1; sb_job(&g_job_sb, 0, 0); }
    mlog("meta: stopped");
}

}  /* namespace cpl_meta_hmi_impl */

/* ---------------- text ---------------- */
unsigned cpl_meta_utf16(const char* s, unsigned short* out, unsigned cap) {
    unsigned n = 0;
    const unsigned char* p = (const unsigned char*)(s ? s : "");
    while (*p && n + 1 < cap) {
        unsigned c = *p, need = 0, cp = 0;
        if (c < 0x80) { cp = c; need = 0; }
        else if ((c & 0xe0) == 0xc0) { cp = c & 0x1f; need = 1; }
        else if ((c & 0xf0) == 0xe0) { cp = c & 0x0f; need = 2; }
        else if ((c & 0xf8) == 0xf0) { cp = c & 0x07; need = 3; }
        else { out[n++] = '?'; ++p; continue; }
        ++p;
        unsigned k = 0;
        for (; k < need && (*p & 0xc0) == 0x80; ++k, ++p) cp = (cp << 6) | (*p & 0x3f);
        if (k < need || cp > 0xffff || (cp >= 0xd800 && cp <= 0xdfff)) cp = '?';
        out[n++] = (unsigned short)cp;
    }
    out[n] = 0;
    return n;
}

/* ---------------- start / stop ---------------- */
void cpl_meta_hmi_start(const CplMetaHmiHost* host) { cpl_meta_hmi_impl::meta_start(host); }
void cpl_meta_hmi_stop(void) { cpl_meta_hmi_impl::meta_stop(); }
