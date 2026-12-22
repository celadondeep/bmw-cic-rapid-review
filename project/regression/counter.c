
#include <stdio.h>
#include <stdint.h>
#define assert(p) do { if(!(p)){puts(#p);exit(1);} } while(0)
#include <stdlib.h>
#include <string.h>
#define CPR_H_SENT 0
static uint32_t mem[1], *g_mb=mem,g_sent,g_drop,g_drop_lo,g_session=3;
static uint64_t g_arrival[512];
static int g_lock,g_stream_on=1,g_sent_on,locks,interleave;
static void take(int *lock);
static void release(int *lock){assert(*lock==1);*lock=0;}
#define pthread_mutex_lock take
#define pthread_mutex_unlock release
#define CPR_ARRIVALS 512u
void cpr_frame_sent(uint32_t sei_session, uint64_t arrival_us, const volatile uint32_t *counter);
/* The record's tag, asked before it is put: session (low 16 bits) << 16 | 1 when cpr_frame_sent will
 * count it, else 0. cicaalive drops waiting records to catch up and reports those that counted in the
 * ring header's pad[3] as session << 16 | dropped (mod 2^16). cpr_reader_dropped(&pad[3]) takes them off the sent count: they never reach the decoder, and with sent - decoded >= 2 for
 * good the DSP would skip every output. A word of another session is ignored. */
uint32_t cpr_frame_tag(uint32_t sei_session);
/* Both functions borrow &pad[3] only for the duration of the call. */
void cpr_reader_dropped(const volatile uint32_t *counter);
static int reader_drops_locked(const volatile uint32_t *counter)
{
    uint32_t word = *counter, lo = word & 0xffffu, d;
    if ((word >> 16) != (g_session & 0xffffu) || lo == g_drop_lo)
        return 0;
    d = (lo - g_drop_lo) & 0xffffu;
    g_drop_lo = lo;
    /* Never publish zero while the counter is active. */
    g_drop = g_drop + d < g_sent ? g_drop + d : g_sent - 1;
    return 1;
}

void cpr_frame_sent(uint32_t sei_session, uint64_t arrival_us, const volatile uint32_t *counter)
{
    pthread_mutex_lock(&g_lock);
    if (g_mb && g_stream_on && g_session) {
        if (!g_sent_on && sei_session == g_session) {
            g_sent_on = 1;               /* the session's first SEI record: the DSP resets here */
            g_sent = 0;
        }
        if (g_sent_on) {
            g_sent++;
            g_arrival[g_sent % CPR_ARRIVALS] = arrival_us;
            reader_drops_locked(counter);
            g_mb[CPR_H_SENT] = g_sent - g_drop;   /* one aligned word store */
        }
    }
    pthread_mutex_unlock(&g_lock);
}

uint32_t cpr_frame_tag(uint32_t sei_session)
{
    uint32_t t = 0;
    pthread_mutex_lock(&g_lock);
    if (g_mb && g_stream_on && g_session && (g_sent_on || sei_session == g_session))
        t = g_session << 16 | 1u;
    pthread_mutex_unlock(&g_lock);
    return t;
}

void cpr_reader_dropped(const volatile uint32_t *counter)
{
    pthread_mutex_lock(&g_lock);
    if (g_mb && g_stream_on && g_session && g_sent_on && reader_drops_locked(counter))
        g_mb[CPR_H_SENT] = g_sent - g_drop;
    pthread_mutex_unlock(&g_lock);
}


struct ring {uint32_t pad[8];} ring;
struct video {struct ring *ring;} stream={&ring};
static void poll(void){
    struct video *v=&stream;
        cpr_reader_dropped(&v->ring->pad[3]);
}
static void submit(uint32_t sei_session){
    int sei_len=sei_session!=0, timing=0;
    uint64_t start=0,put_us=42;
    struct video *v=&stream;
    cpr_frame_sent(sei_len ? sei_session : 0, timing ? start : put_us, &v->ring->pad[3]);

}
static void take(int *lock){
    if(interleave){
        interleave=0;
        ring.pad[3]=(3u<<16)|2;
        poll();
    }
    assert(!*lock);*lock=1;locks++;
}
int main(void){
    ring.pad[3]=3u<<16;
    submit(0);assert(!g_sent_on && mem[0]==0);
    submit(2);assert(!g_sent_on);
    submit(3);assert(g_sent_on && mem[0]==1);
    for(int i=1;i<100;i++) submit(0);
    assert(mem[0]==100 && g_arrival[100]==42);
    ring.pad[3]=(2u<<16)|20;poll();assert(mem[0]==100);
    ring.pad[3]=(3u<<16)|1;poll();assert(mem[0]==99);
    poll();assert(mem[0]==99);
    interleave=1;poll();
    unsigned after_race=mem[0];
    printf("After competing sample, 100 sent, 2 dropped: %u (expected 98)\n",after_race);
    g_drop=g_drop_lo=2;
    locks=0;ring.pad[3]=(3u<<16)|3;
    submit(0);
    int cost=locks;
    assert(mem[0]==98 && g_sent==101 && g_drop==3);
    printf("Lock acquisitions for submit + drop accounting: %d\n",cost);
    g_sent=66000;g_drop=g_drop_lo=65535;ring.pad[3]=3u<<16;
    poll();assert(g_drop==65536 && mem[0]==464);
    poll();assert(mem[0]==464);
    g_stream_on=0;submit(3);assert(mem[0]==464 && !g_lock);
    puts("Session, repeated counter, 16-bit wrap, inactive stream: PASS");
    return after_race!=98 || cost!=1;
}
