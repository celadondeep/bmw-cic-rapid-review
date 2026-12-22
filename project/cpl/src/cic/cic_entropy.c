/* Entropy for mbed TLS on the CIC (MBEDTLS_ENTROPY_HARDWARE_ALT, set in
 * src/cic/mbedtls_user_config.h). The CIC has no /dev/random or /dev/urandom
 * (both fail to open on QNX 6.3.2; see also aa/'s cic_entropy.h).
 *
 * Source, in order:
 *   1. /dev/urandom when it exists (used as is).
 *   2. Timer jitter: ClockCycles() read around nanosleep()/sched_yield(), each
 *      sample with CLOCK_MONOTONIC's nanoseconds, hashed with SHA-256 over a
 *      chaining state. The state starts from the RAM seed file CPL_SEED, the
 *      time, the pid and the stack address, and is carried from call to call
 *      in the process; after each call a value derived from it (never the
 *      output) is written back to CPL_SEED, so a restart of HmiMain within the
 *      same boot does not start from the same state.
 *
 * On SH4, ClockCycles() (sh/neutrino.h) reads the TMU1 count of the current
 * tick into the upper 32 bits and leaves the lower 32 bits zero; the sample is
 * folded to 32 bits so either half works.
 *
 * Health check: each 32-byte block needs at least MIN_DISTINCT different
 * values among the low bytes of its SAMPLES timer deltas. A counter that does
 * not move (or moves in fixed steps) fails it, and the poll then returns
 * MBEDTLS_ERR_ENTROPY_SOURCE_FAILED: key generation stops rather than run on
 * weak input. This is a sanity check, not an entropy estimate. */
#ifdef __QNX__
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/neutrino.h>
#include <time.h>
#include <unistd.h>

#include "cp_log.h"
#include "cpl_paths.h"
#include "mbedtls/entropy.h"
#include "mbedtls/sha256.h"

#define TAG "entropy"
#define SAMPLES 128        /* timer samples per 32-byte block */
#define MIN_DISTINCT 24    /* of 256 possible low-byte values */
#define MAX_PER_CALL 64    /* bytes per poll; mbed TLS polls again if it wants more */

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static unsigned char g_state[32];
static int g_have_state;
static uint32_t g_calls;
static int g_said_source;      /* 1 urandom, 2 jitter: logged once each */
static int g_said_seed;

static uint32_t cycles(void)
{
    uint64_t c = ClockCycles();
    return (uint32_t)(c ^ (c >> 32));
}

static void hash_tagged(const char *tag, const unsigned char in[32], unsigned char out[32])
{
    mbedtls_sha256_context h;
    mbedtls_sha256_init(&h);
    mbedtls_sha256_starts(&h, 0);
    mbedtls_sha256_update(&h, (const unsigned char *)tag, strlen(tag));
    mbedtls_sha256_update(&h, in, 32);
    mbedtls_sha256_finish(&h, out);
    mbedtls_sha256_free(&h);
}

static int read_urandom(unsigned char *out, size_t len)
{
    size_t got = 0;
    int fd = open("/dev/urandom", O_RDONLY);
    if (fd < 0)
        return -1;
    while (got < len) {
        ssize_t r = read(fd, out + got, len - got);
        if (r <= 0)
            break;
        got += (size_t)r;
    }
    close(fd);
    return got == len ? 0 : -1;
}

/* The chaining state's first value: the RAM seed and what differs per start. */
static void init_state(void)
{
    mbedtls_sha256_context h;
    unsigned char seed[32];
    struct timespec rt, mt;
    pid_t pid = getpid();
    pthread_t tid = pthread_self();
    uint32_t c = cycles();
    ssize_t n = 0;
    int fd = open(CPL_SEED, O_RDONLY);
    memset(seed, 0, sizeof(seed));
    if (fd >= 0) {
        n = read(fd, seed, sizeof(seed));
        close(fd);
    }
    clock_gettime(CLOCK_REALTIME, &rt);
    clock_gettime(CLOCK_MONOTONIC, &mt);
    mbedtls_sha256_init(&h);
    mbedtls_sha256_starts(&h, 0);
    mbedtls_sha256_update(&h, (const unsigned char *)"cpl-init", 8);
    mbedtls_sha256_update(&h, seed, sizeof(seed));
    mbedtls_sha256_update(&h, (const unsigned char *)&rt, sizeof(rt));
    mbedtls_sha256_update(&h, (const unsigned char *)&mt, sizeof(mt));
    mbedtls_sha256_update(&h, (const unsigned char *)&pid, sizeof(pid));
    mbedtls_sha256_update(&h, (const unsigned char *)&tid, sizeof(tid));
    mbedtls_sha256_update(&h, (const unsigned char *)&c, sizeof(c));
    {
        const void *stack = &h;
        mbedtls_sha256_update(&h, (const unsigned char *)&stack, sizeof(stack));
    }
    mbedtls_sha256_finish(&h, g_state);
    mbedtls_sha256_free(&h);
    memset(seed, 0, sizeof(seed));
    g_have_state = 1;
    LOGI(TAG, "jitter source: %s " CPL_SEED, n == 32 ? "chained from" : "no seed yet in");
}

/* One block: SAMPLES timer readings hashed over the state into pool. 0, or
 * -1 when the timer did not vary enough. */
static int jitter_block(unsigned char pool[32])
{
    mbedtls_sha256_context h;
    unsigned char seen[32];
    uint32_t prev = cycles(), now, d;
    int i, distinct = 0;
    memset(seen, 0, sizeof(seen));
    mbedtls_sha256_init(&h);
    mbedtls_sha256_starts(&h, 0);
    mbedtls_sha256_update(&h, (const unsigned char *)"cpl-pool", 8);
    mbedtls_sha256_update(&h, g_state, sizeof(g_state));
    g_calls++;
    mbedtls_sha256_update(&h, (const unsigned char *)&g_calls, sizeof(g_calls));
    for (i = 0; i < SAMPLES; i++) {
        struct timespec ts;
        unsigned b;
        if (i & 1) {
            sched_yield();
        } else {
            ts.tv_sec = 0;
            ts.tv_nsec = 1000L * (1 + (i & 6));
            nanosleep(&ts, NULL);
        }
        now = cycles();
        d = now - prev;
        prev = now;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        mbedtls_sha256_update(&h, (const unsigned char *)&now, sizeof(now));
        mbedtls_sha256_update(&h, (const unsigned char *)&ts.tv_nsec, sizeof(ts.tv_nsec));
        b = (d ^ (d >> 8) ^ (d >> 16)) & 0xff;
        if (!(seen[b >> 3] & (1u << (b & 7)))) {
            seen[b >> 3] |= (unsigned char)(1u << (b & 7));
            distinct++;
        }
    }
    mbedtls_sha256_finish(&h, pool);
    mbedtls_sha256_free(&h);
    if (distinct < MIN_DISTINCT) {
        LOGE(TAG, "timer jitter too low (%d distinct of %d samples): no entropy", distinct, SAMPLES);
        return -1;
    }
    return 0;
}

static void save_seed(void)
{
    unsigned char seed[32];
    int fd, ok = 0;
    hash_tagged("cpl-seed", g_state, seed);
    fd = open(CPL_SEED, O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd >= 0) {
        ok = write(fd, seed, sizeof(seed)) == (ssize_t)sizeof(seed);
        close(fd);
    }
    memset(seed, 0, sizeof(seed));
    if (!ok && !g_said_seed++)
        LOGW(TAG, "cannot write " CPL_SEED ": chaining within this process only");
}

int mbedtls_hardware_poll(void *data, unsigned char *output, size_t len, size_t *olen)
{
    size_t want = len < MAX_PER_CALL ? len : MAX_PER_CALL, done = 0;
    int rc = 0;
    (void)data;
    *olen = 0;
    if (len == 0)
        return 0;
    pthread_mutex_lock(&g_lock);
    if (read_urandom(output, len) == 0) {
        if (g_said_source != 1) {
            g_said_source = 1;
            LOGI(TAG, "using /dev/urandom");
        }
        *olen = len;
        pthread_mutex_unlock(&g_lock);
        return 0;
    }
    if (g_said_source != 2) {
        g_said_source = 2;
        LOGI(TAG, "no /dev/urandom: using timer jitter");
    }
    if (!g_have_state)
        init_state();
    while (done < want) {
        unsigned char pool[32], block[32];
        size_t n = want - done < 32 ? want - done : 32;
        if (jitter_block(pool) != 0) {
            rc = MBEDTLS_ERR_ENTROPY_SOURCE_FAILED;
            break;
        }
        hash_tagged("cpl-out", pool, block);
        hash_tagged("cpl-chain", pool, g_state);
        memcpy(output + done, block, n);
        done += n;
        memset(pool, 0, sizeof(pool));
        memset(block, 0, sizeof(block));
    }
    if (rc == 0) {
        save_seed();
        *olen = done;
    } else {
        memset(output, 0, len);
    }
    pthread_mutex_unlock(&g_lock);
    return rc;
}
#endif
