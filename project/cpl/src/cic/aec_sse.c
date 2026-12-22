/* The echo canceller backend on the CIC's own libsse.so (aec.h), loaded with dlopen like libasound: hands-free mode,
 * 16 kHz, 1 mic, 1 reference (what FABSDS plays), no receive path, no BSD tuning file (the CIC ships only voice
 * recognition ones; the library's defaults are used). The API and the init sequence follow libsaipservice's
 * hands-free setup. The library known to aec_sse_fast.c is loaded as a changed copy that takes less of the SH4. */
#include "aec.h"

#include <stdio.h>
#include <stdlib.h>

#include "cp_log.h"
#include "cpl_paths.h"

#define TAG "aec"

#ifdef __QNX__

#include <dlfcn.h>
#include <pthread.h>
#include <string.h>

#include "aec_fast.h"
#include "aec_sse_fast.h"

#define SSE_FRAME 128                       /* 8 ms at 16 kHz: the library's hands-free default */

/* sseResult, allocated by sseInitialize. */
typedef struct {
    uint32_t send_out_cnt;
    uint32_t recv_out_cnt;
    int16_t **send_out;                     /* send_out[0]: the processed mic, sse_FrameShiftOut samples */
    int16_t **recv_out;
    void *frame_info;
} sse_result;

/* sseSetData / sseGetData ids (table 0x4e2c0); the size passed must be exact: u16 2, s16 2, enums 4. */
enum {
    SSE_MicInCnt = 0x03, SSE_RefInCnt = 0x05, SSE_OpMode = 0x08, SSE_NRSwitch = 0x09, SSE_AECSwitch = 0x0a,
    SSE_RAESwitch = 0x0c, SSE_FrameShift = 0x1e, SSE_SampleRate = 0x1f, SSE_RECVInputMask = 0x30,
    SSE_FrameShiftOut = 0x37, SSE_SampleRateOut = 0x38, SSE_AECFiltLen = 0x3d, SSE_PersistSize = 0x3f,
    SSE_RefSampleRateIn = 0x46, SSE_AECEchoAlign = 0x1800
};
enum { SSE_ON = 2 };
enum { SSE_MODE_HANDSFREE = 1 };
enum { SSE_INPUT_NONE = 1 };

static struct {
    pthread_mutex_t lock;
    int tried, ok, fast;
    void *h;
    int (*create)(void **h, char err[200]);
    int (*initialize)(const void *bsd, void *h, sse_result **res, char err[200]);
    int (*process)(void *h, sse_result *res, int16_t **mic, int16_t **recv, int16_t **ref);
    int (*deinit)(void **h, sse_result **res);
    int (*set)(void *h, uint32_t id, int channel, uint32_t size, const void *val);
    /* Unlike sseSetData, size is in/out by pointer: *size is the buffer capacity on entry and the value's byte
     * length on return (0x10e when the buffer is too small); passing a scalar size instead of a pointer faults. */
    int (*get)(void *h, uint32_t id, int channel, uint32_t *size, void *out);
    int (*errmsg)(void *h, char buf[200]);
    void (*version)(int *api, const char **x, const char **ver, const char **prefix);
} S = {.lock = PTHREAD_MUTEX_INITIALIZER};

#define SSYM(field, name)                                                  \
    do {                                                                   \
        S.field = (__typeof__(S.field))dlsym(S.h, name);                   \
        if (!S.field) {                                                    \
            LOGE(TAG, "libsse has no %s: no echo cancelling", name);       \
            goto fail;                                                     \
        }                                                                  \
    } while (0)

/* The whole file, or NULL. */
static uint8_t *file_read(const char *path, size_t *size)
{
    FILE *f = fopen(path, "rb");
    uint8_t *p = NULL;
    long n;
    if (!f)
        return NULL;
    if (fseek(f, 0, SEEK_END) == 0 && (n = ftell(f)) > 0 && fseek(f, 0, SEEK_SET) == 0 && (p = malloc((size_t)n)) != NULL) {
        *size = (size_t)n;
        if (fread(p, 1, (size_t)n, f) != (size_t)n) {
            free(p);
            p = NULL;
        }
    }
    fclose(f);
    return p;
}

/* 1 when CPL_AEC_LIB holds these bytes, written now if it did not. */
static int copy_kept(const uint8_t *p, size_t size)
{
    size_t n = 0;
    uint8_t *old = file_read(CPL_AEC_LIB, &n);
    int same = old && n == size && memcmp(old, p, size) == 0, ok;
    FILE *f;
    free(old);
    if (same)
        return 1;
    f = fopen(CPL_AEC_LIB ".new", "wb");
    if (!f)
        return 0;
    ok = fwrite(p, 1, size, f) == size;
    ok = fclose(f) == 0 && ok;
    if (ok && rename(CPL_AEC_LIB ".new", CPL_AEC_LIB) == 0)
        return 1;
    remove(CPL_AEC_LIB ".new");
    return 0;
}

/* The changed copy of the library, or NULL (logged). */
static void *load_fast(void)
{
    static const char *const paths[] = {"/usr/lib/libsse.so", "/proc/boot/libsse.so"};
    const char *why = "its file was not found";
    uint8_t *p = NULL, *process;
    void *h = NULL;
    size_t i, size = 0;
    for (i = 0; i < sizeof(paths) / sizeof(paths[0]) && !p; i++)
        p = file_read(paths[i], &size);
    if (p) {
        if (aec_sse_fast_patch(p, size) != 0)
            why = "another version than the one known";
        else if (!copy_kept(p, size))
            why = "the changed copy could not be written";
        else if (!(h = dlopen(CPL_AEC_LIB, RTLD_NOW | RTLD_LOCAL)))
            why = dlerror();
        free(p);
    }
    if (h) {
        process = (uint8_t *)dlsym(h, "sseProcess");
        if (process && aec_sse_fast_bind(process - AEC_SSE_PROCESS) == 0)
            return h;
        dlclose(h);
        why = "the copy loaded is not the changed one, or no memory";
    }
    LOGW(TAG, "libsse as it is, about 1.7 times the instructions: %s", why ? why : "?");
    return NULL;
}

/* Loaded once and kept (its dependencies, ICU among them, are not unloaded mid-process). */
static int sse_load(void)
{
    static const char *const paths[] = {"libsse.so", "/usr/lib/libsse.so", "/proc/boot/libsse.so"};
    const char *api_x = NULL, *ver = NULL, *prefix = NULL;
    size_t i;
    int ok, api = 0;
    pthread_mutex_lock(&S.lock);
    if (S.tried) {
        ok = S.ok;
        pthread_mutex_unlock(&S.lock);
        return ok ? 0 : -1;
    }
    S.tried = 1;
    S.h = load_fast();
    S.fast = S.h != NULL;
    for (i = 0; i < sizeof(paths) / sizeof(paths[0]) && !S.h; i++)
        S.h = dlopen(paths[i], RTLD_NOW | RTLD_LOCAL);
    if (!S.h) {
        LOGE(TAG, "libsse.so did not load (%s): no echo cancelling", dlerror());
        goto fail;
    }
    SSYM(create, "sseCreate");
    SSYM(initialize, "sseInitialize");
    SSYM(process, "sseProcess");
    SSYM(deinit, "sseDeInit");
    SSYM(set, "sseSetData");
    SSYM(get, "sseGetData");
    SSYM(errmsg, "sseGetErrorMessage");
    SSYM(version, "sseGetVersion");
    S.version(&api, &api_x, &ver, &prefix);
    LOGI(TAG, "libsse loaded as %s: %s %s (API %d)", S.fast ? CPL_AEC_LIB : paths[i - 1], prefix ? prefix : "?", ver ? ver : "?", api);
    S.ok = 1;
    pthread_mutex_unlock(&S.lock);
    return 0;
fail:
    S.ok = 0;
    pthread_mutex_unlock(&S.lock);
    return -1;
}

struct aec {
    void *h;
    sse_result *res;
    int frame, filt;
    int16_t mic[SSE_FRAME], ref[SSE_FRAME];   /* the library's input arrays are not const */
};

static void sse_err(struct aec *a, const char *what, int rc, const char *buf)
{
    char m[200];
    m[0] = 0;
    if (buf && buf[0])
        snprintf(m, sizeof(m), "%s", buf);
    else if (a->h)
        S.errmsg(a->h, m);
    m[sizeof(m) - 1] = 0;
    LOGE(TAG, "libsse %s failed: 0x%x %s", what, (unsigned)rc, m);
}

static int set_u16(struct aec *a, uint32_t id, uint16_t v, const char *name)
{
    int rc = S.set(a->h, id, -1, 2, &v);
    if (rc)
        sse_err(a, name, rc, NULL);
    return rc;
}

static int set_u32(struct aec *a, uint32_t id, uint32_t v, const char *name)
{
    int rc = S.set(a->h, id, -1, 4, &v);
    if (rc)
        sse_err(a, name, rc, NULL);
    return rc;
}

/* 0, or -1 (logged) when the library refuses or the value is not `size` bytes. */
static int get_val(struct aec *a, uint32_t id, void *out, uint32_t size, const char *name)
{
    uint32_t got = size;
    int rc = S.get(a->h, id, -1, &got, out);
    if (rc) {
        sse_err(a, name, rc, NULL);
        return -1;
    }
    if (got != size) {
        LOGE(TAG, "libsse %s is %lu bytes, not %lu", name, (unsigned long)got, (unsigned long)size);
        return -1;
    }
    return 0;
}

static int get_u16(struct aec *a, uint32_t id, const char *name)
{
    uint16_t v = 0;
    return get_val(a, id, &v, sizeof(v), name) ? -1 : (int)v;
}

static void sse_close(struct aec *a)
{
    if (!a)
        return;
    if (a->h)
        S.deinit(&a->h, &a->res);
    free(a);
}

/* filt: sse_AECFiltLen in frames, 0 = the library's default. */
static struct aec *sse_open_with(int filt)
{
    struct aec *a;
    char err[200];
    int rc, out, rate_out, refs;
    uint32_t persist = 0;
    a = calloc(1, sizeof(*a));
    if (!a)
        return NULL;
    err[0] = 0;
    rc = S.create(&a->h, err);
    if (rc) {
        sse_err(a, "sseCreate", rc, err);
        a->h = NULL;
        goto fail;
    }
    /* libsaipservice's saip_InitSSE_setHandsfreeMode, with a reference and no receive input, minus the BSD. */
    if (set_u32(a, SSE_OpMode, SSE_MODE_HANDSFREE, "sse_OpMode") || set_u16(a, SSE_MicInCnt, 1, "sse_MicInCnt") ||
        set_u16(a, SSE_SampleRate, AEC_RATE, "sse_SampleRate") ||
        set_u16(a, SSE_FrameShift, SSE_FRAME, "sse_FrameShift") ||
        set_u16(a, SSE_RefSampleRateIn, AEC_RATE, "sse_RefSampleRateIn") ||
        set_u32(a, SSE_RECVInputMask, SSE_INPUT_NONE, "sse_RECVInputMask") ||
        set_u32(a, SSE_AECSwitch, SSE_ON, "sse_AECSwitch") || set_u32(a, SSE_RAESwitch, SSE_ON, "sse_RAESwitch") ||
        set_u32(a, SSE_NRSwitch, SSE_ON, "sse_NRSwitch") ||
        (filt && set_u16(a, SSE_AECFiltLen, (uint16_t)filt, "sse_AECFiltLen")))
        goto fail;
    err[0] = 0;
    rc = S.initialize(NULL, a->h, &a->res, err);
    if (rc) {
        sse_err(a, "sseInitialize", rc, err);
        goto fail;
    }
    out = get_u16(a, SSE_FrameShiftOut, "sse_FrameShiftOut");
    rate_out = get_u16(a, SSE_SampleRateOut, "sse_SampleRateOut");
    refs = get_u16(a, SSE_RefInCnt, "sse_RefInCnt");
    (void)get_val(a, SSE_PersistSize, &persist, sizeof(persist), "sse_PersistSize");
    a->filt = get_u16(a, SSE_AECFiltLen, "sse_AECFiltLen");
    LOGI(TAG, "libsse hands-free: frame out %d, rate out %d, %d reference, %d mic out, AEC filter length %d, "
              "%lu bytes of state",
         out, rate_out, refs, a->res ? (int)a->res->send_out_cnt : -1,
         a->filt, (unsigned long)persist);
    if (!a->res || a->res->send_out_cnt < 1 || !a->res->send_out || !a->res->send_out[0] || out != SSE_FRAME ||
        rate_out != AEC_RATE || refs != 1) {
        LOGE(TAG, "libsse hands-free: not the 1 mic / 1 reference / %d samples at %d Hz asked for: not used", SSE_FRAME,
             AEC_RATE);
        goto fail;
    }
    a->frame = SSE_FRAME;
    return a;
fail:
    sse_close(a);
    return NULL;
}

static struct aec *sse_open(void)
{
    struct aec *a;
    if (sse_load() != 0)
        return NULL;
    a = sse_open_with(CPL_AEC_FILT);
    if (!a) {
        LOGW(TAG, "libsse hands-free with filter length %d failed: again with the library's own", CPL_AEC_FILT);
        a = sse_open_with(0);
    }
    return a;
}

static int sse_frame(const struct aec *a) { return a->frame; }

static void sse_prepare(void) { (void)sse_load(); }

static int sse_process(struct aec *a, const int16_t *mic, const int16_t *ref, int16_t *out)
{
    int16_t *m[1], *r[1];
    int rc;
    memcpy(a->mic, mic, sizeof(a->mic));
    memcpy(a->ref, ref, sizeof(a->ref));
    m[0] = a->mic;
    r[0] = a->ref;
    rc = S.process(a->h, a->res, m, NULL, r);
    if (rc) {
        sse_err(a, "sseProcess", rc, NULL);
        return -1;
    }
    if (S.fast && aec_sse_fast_failed()) {
        LOGE(TAG, "libsse asked for a transform of another size than %d", AEC_REAL);
        return -1;
    }
    memcpy(out, a->res->send_out[0], sizeof(int16_t) * SSE_FRAME);
    return 0;
}

static void sse_stats(struct aec *a, char *buf, int cap)
{
    int16_t align = 0;
    uint32_t size = sizeof(align);
    if (S.get(a->h, SSE_AECEchoAlign, -1, &size, &align) == 0 && size == sizeof(align))
        snprintf(buf, (size_t)cap, "echo alignment %d", (int)align);
    else
        snprintf(buf, (size_t)cap, "echo alignment not readable");
}

const struct aec_ops aec_sse_ops = {"libsse", sse_open, sse_frame, sse_process, sse_stats, sse_close, sse_prepare};

#else /* !__QNX__: libsse.so is SH4 code on the car */

static struct aec *sse_open(void)
{
    static int said;
    if (!said++)
        LOGW(TAG, "libsse exists only on the CIC (host build)");
    return NULL;
}
static int sse_frame(const struct aec *a) { (void)a; return 0; }
static int sse_process(struct aec *a, const int16_t *mic, const int16_t *ref, int16_t *out)
{
    (void)a; (void)mic; (void)ref; (void)out;
    return -1;
}
static void sse_close(struct aec *a) { (void)a; }

const struct aec_ops aec_sse_ops = {"libsse", sse_open, sse_frame, sse_process, NULL, sse_close, NULL};

#endif
