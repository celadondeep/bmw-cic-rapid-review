/*
 * Timing channel, following DiPlay's NtpClock: 32-byte RTCP-style timing
 * packets over UDP. We answer the phone's requests (type 210 -> 211) and, once
 * SETUP has told us its timing port, send our own every second and slew a local
 * clock towards the phone's. The synchronised time stamps /feedback replies.
 */
#include <errno.h>
#include <math.h>
#ifdef __QNXNTO__
#include <sched.h>
#endif
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "ap_internal.h"

#define TAG "ap-ntp"

#define PACKET_BYTES 32
#define PT_REQUEST 210
#define PT_RESPONSE 211
#define DELAY_WINDOW 8
#define PICK_COUNT 2
#define REQUEST_INTERVAL_MS 1000
#define SLEW_GAIN 0.125
#define STEP_THRESHOLD_SEC 0.128
#define NTP_UNIX_OFFSET 2208988800ull
#define TWO32 4294967296.0

struct ap_ntp {
    int fd;
    atomic_bool running;
    pthread_t rx_thread, tx_thread;
    bool tx_started;
    struct ap_addr peer;

    pthread_mutex_t lock;
    int64_t offset_ns; /* added to the monotonic clock to get NTP-epoch nanoseconds */
    uint64_t pending_t1;
    bool have_pending, synced;
    double delays[DELAY_WINDOW];
    int delay_index, pick_count;
    double pick_rtt, pick_offset;
};

uint64_t ap_monotonic_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

uint64_t ap_thread_cpu_us(void)
{
#ifdef CLOCK_THREAD_CPUTIME_ID
    struct timespec ts;
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0)
        return (uint64_t)ts.tv_sec * 1000000ull + (uint64_t)ts.tv_nsec / 1000u;
#endif
    return 0;
}

int ap_thread_prio(void)
{
    struct sched_param sp;
    int policy;
    if (pthread_getschedparam(pthread_self(), &policy, &sp) != 0)
        return -1;
    return sp.sched_priority;
}

#define DECODER_STACK_BYTES (256 * 1024)
/* Above HmiMain's priority-12 UI threads (matching the DRA300 audio writer) and below Root (14). */
#define DECODER_PRIO 13

#ifdef __QNXNTO__
struct decoder_start {
    void *(*main)(void *);
    void *arg;
};

static void *decoder_thread_main(void *p)
{
    struct decoder_start start = *(struct decoder_start *)p;
    free(p);
    struct sched_param sp;
    int policy = -1, was, rc;
    memset(&sp, 0, sizeof(sp));
    pthread_getschedparam(pthread_self(), &policy, &sp);
    was = sp.sched_priority;
    if (was < DECODER_PRIO) {
        sp.sched_priority = DECODER_PRIO;
        rc = pthread_setschedparam(pthread_self(), SCHED_RR, &sp);
        pthread_getschedparam(pthread_self(), &policy, &sp);
        if (rc)
            LOGW(TAG, "audio decoder priority %d refused (rc %d): stays at %d (policy %d)",
                 DECODER_PRIO, rc, sp.sched_priority, policy);
        else
            LOGI(TAG, "audio decoder priority %d -> %d (policy %d)", was, sp.sched_priority, policy);
    }
    return start.main(start.arg);
}
#endif

int ap_decoder_thread_create(pthread_t *thread, void *(*main)(void *), void *arg)
{
    pthread_attr_t attr;
    int rc = pthread_attr_init(&attr);
    if (rc != 0)
        return rc;
    rc = pthread_attr_setstacksize(&attr, DECODER_STACK_BYTES);
    if (rc == 0) {
#ifdef __QNXNTO__
        struct decoder_start *st = malloc(sizeof(*st));
        if (!st) {
            rc = ENOMEM;
        } else {
            st->main = main;
            st->arg = arg;
            rc = pthread_create(thread, &attr, decoder_thread_main, st);
            if (rc != 0)
                free(st);
        }
#else
        rc = pthread_create(thread, &attr, main, arg);
#endif
    }
    pthread_attr_destroy(&attr);
    return rc;
}

static uint64_t ntp_from_ns(int64_t ns)
{
    uint64_t sec = (uint64_t)(ns / 1000000000);
    uint64_t frac = ((uint64_t)(ns % 1000000000) << 32) / 1000000000ull;
    return (sec << 32) | frac;
}

uint64_t ap_ntp_now(struct ap_ntp *ntp)
{
    pthread_mutex_lock(&ntp->lock);
    int64_t ns = (int64_t)ap_monotonic_ns() + ntp->offset_ns;
    pthread_mutex_unlock(&ntp->lock);
    return ntp_from_ns(ns);
}

int64_t ap_ntp_now_ns(struct ap_ntp *ntp, int *synced)
{
    pthread_mutex_lock(&ntp->lock);
    int64_t ns = (int64_t)ap_monotonic_ns() + ntp->offset_ns;
    *synced = ntp->synced;
    pthread_mutex_unlock(&ntp->lock);
    return ns;
}

static void put_ntp(uint8_t *out, uint64_t t)
{
    for (int i = 7; i >= 0; i--) {
        out[i] = (uint8_t)t;
        t >>= 8;
    }
}

static uint64_t get_ntp(const uint8_t *in)
{
    uint64_t t = 0;
    for (int i = 0; i < 8; i++)
        t = (t << 8) | in[i];
    return t;
}

static void packet_head(uint8_t packet[PACKET_BYTES], int type)
{
    memset(packet, 0, PACKET_BYTES);
    packet[0] = 0x80;
    packet[1] = (uint8_t)type;
    packet[3] = 7; /* length in 32-bit words minus one */
}

/* Caller holds the lock. */
static void apply_offset(struct ap_ntp *ntp, double offset_sec)
{
    /* The first measurement and any large error step the clock; small errors
     * are slewed so audio timestamps do not jump. */
    bool step = !ntp->synced || fabs(offset_sec) > STEP_THRESHOLD_SEC;
    if (!step)
        offset_sec *= SLEW_GAIN;
    ntp->offset_ns += (int64_t)llround(offset_sec * 1e9);
    if (step) {
        for (int i = 0; i < DELAY_WINDOW; i++)
            ntp->delays[i] = INFINITY;
        ntp->delay_index = 0;
        ntp->have_pending = false;
        if (!ntp->synced)
            LOGI(TAG, "clock synchronised to the phone (first offset %.3f s)", offset_sec);
        ntp->synced = true;
    }
}

static void handle_response(struct ap_ntp *ntp, const uint8_t *packet)
{
    uint64_t t4 = ap_ntp_now(ntp);
    uint64_t t1 = get_ntp(packet + 8), t2 = get_ntp(packet + 16), t3 = get_ntp(packet + 24);

    pthread_mutex_lock(&ntp->lock);
    if (!ntp->have_pending || ntp->pending_t1 != t1) {
        pthread_mutex_unlock(&ntp->lock);
        return;
    }
    ntp->have_pending = false;
    double offset = ((double)(int64_t)(t2 - t1) + (double)(int64_t)(t3 - t4)) * 0.5 / TWO32;
    double rtt = ((double)(int64_t)(t4 - t1) - (double)(int64_t)(t3 - t2)) / TWO32;
    if (rtt >= 0.0) {
        /* Of every PICK_COUNT exchanges keep the one with the shortest round
         * trip, then only trust it if it beats the recent window. */
        if (rtt < ntp->pick_rtt) {
            ntp->pick_rtt = rtt;
            ntp->pick_offset = offset;
        } else {
            rtt = ntp->pick_rtt;
        }
        if (--ntp->pick_count <= 0) {
            double best_offset = ntp->pick_offset;
            bool best = true;
            ntp->pick_count = PICK_COUNT;
            ntp->pick_rtt = INFINITY;
            for (int i = 0; i < DELAY_WINDOW; i++)
                if (rtt > ntp->delays[i])
                    best = false;
            ntp->delays[ntp->delay_index] = rtt;
            ntp->delay_index = (ntp->delay_index + 1) % DELAY_WINDOW;
            if (best)
                apply_offset(ntp, best_offset);
        }
    }
    pthread_mutex_unlock(&ntp->lock);
}

static void *rx_main(void *arg)
{
    struct ap_ntp *ntp = arg;
    uint8_t buf[2048];
    while (atomic_load(&ntp->running)) {
        struct ap_addr from;
        int n = ap_net_recvfrom(ntp->fd, buf, sizeof(buf), AP_POLL_MS, &from);
        if (n == AP_NET_CLOSED)
            break;
        if (n < PACKET_BYTES)
            continue;
        if (buf[1] == PT_REQUEST) {
            uint8_t reply[PACKET_BYTES];
            packet_head(reply, PT_RESPONSE);
            memcpy(reply + 8, buf + 24, 8); /* originate = the request's transmit time */
            put_ntp(reply + 16, ap_ntp_now(ntp));
            put_ntp(reply + 24, ap_ntp_now(ntp));
            ap_net_sendto(ntp->fd, reply, sizeof(reply), &from);
        } else if (buf[1] == PT_RESPONSE) {
            handle_response(ntp, buf);
        }
    }
    return NULL;
}

static void *tx_main(void *arg)
{
    struct ap_ntp *ntp = arg;
    while (atomic_load(&ntp->running)) {
        uint8_t packet[PACKET_BYTES];
        uint64_t t1 = ap_ntp_now(ntp);
        packet_head(packet, PT_REQUEST);
        put_ntp(packet + 24, t1);
        pthread_mutex_lock(&ntp->lock);
        ntp->pending_t1 = t1;
        ntp->have_pending = true;
        pthread_mutex_unlock(&ntp->lock);
        ap_net_sendto(ntp->fd, packet, sizeof(packet), &ntp->peer);
        for (int waited = 0; waited < REQUEST_INTERVAL_MS && atomic_load(&ntp->running);
             waited += 100) {
            struct timespec ts = {0, 100 * 1000000};
            nanosleep(&ts, NULL);
        }
    }
    return NULL;
}

struct ap_ntp *ap_ntp_open(const char *bind_address, int *port)
{
    struct ap_ntp *ntp = calloc(1, sizeof(*ntp));
    if (!ntp)
        return NULL;
    ntp->fd = ap_net_udp_open(bind_address, port);
    if (ntp->fd < 0) {
        free(ntp);
        return NULL;
    }
    pthread_mutex_init(&ntp->lock, NULL);
    /* Start from the wall clock so timestamps are plausible before the first
     * exchange completes. */
    struct timespec wall;
    clock_gettime(CLOCK_REALTIME, &wall);
    ntp->offset_ns = (int64_t)(((uint64_t)wall.tv_sec + NTP_UNIX_OFFSET) * 1000000000ull +
                               (uint64_t)wall.tv_nsec) -
                     (int64_t)ap_monotonic_ns();
    for (int i = 0; i < DELAY_WINDOW; i++)
        ntp->delays[i] = INFINITY;
    ntp->pick_count = PICK_COUNT;
    ntp->pick_rtt = INFINITY;
    atomic_store(&ntp->running, true);
    if (pthread_create(&ntp->rx_thread, NULL, rx_main, ntp) != 0) {
        ap_net_close(ntp->fd);
        pthread_mutex_destroy(&ntp->lock);
        free(ntp);
        return NULL;
    }
    return ntp;
}

void ap_ntp_start(struct ap_ntp *ntp, const struct ap_addr *peer, int peer_port)
{
    if (ntp->tx_started || peer_port <= 0)
        return;
    ntp->peer = *peer;
    ap_addr_set_port(&ntp->peer, peer_port);
    ntp->tx_started = pthread_create(&ntp->tx_thread, NULL, tx_main, ntp) == 0;
}

void ap_ntp_close(struct ap_ntp *ntp)
{
    if (!ntp)
        return;
    atomic_store(&ntp->running, false);
    pthread_join(ntp->rx_thread, NULL);
    if (ntp->tx_started)
        pthread_join(ntp->tx_thread, NULL);
    ap_net_close(ntp->fd);
    pthread_mutex_destroy(&ntp->lock);
    free(ntp);
}
