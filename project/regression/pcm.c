
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#define FIFO_FRAMES 65536u
struct dra_out {
    int16_t *fifo;
    uint32_t f_w;
    uint64_t pushed,pushed_p,last_media_us;
    int wakes;
};
#define pthread_mutex_lock(x) ((void)0)
#define pthread_mutex_unlock(x) ((void)0)
#define g_dra_now() 100
#define media_codec(...) ((void)0)
#define fifo_room(...) ((void)0)
#define fifo_trim(...) ((void)0)
#define wake(d) (++(d)->wakes)
__attribute__((noinline)) void before(struct dra_out *d, const uint8_t *be, size_t frames, int channels)
{
    size_t i;
    if (!d || !be || !frames || (channels != 1 && channels != 2))
        return;
    pthread_mutex_lock(&d->lock);
    if (frames > FIFO_FRAMES)
        frames = FIFO_FRAMES;           /* (the caller's packets are far smaller) */
    media_codec(d, 0, 0);
    fifo_room(d, (uint32_t)frames);
    for (i = 0; i < frames; i++) {
        const uint8_t *l = be + (size_t)channels * 2 * i, *r = channels == 2 ? l + 2 : l;
        int16_t *o = d->fifo + 2 * ((d->f_w + (uint32_t)i) & (FIFO_FRAMES - 1));
        o[0] = (int16_t)(uint16_t)(l[0] << 8 | l[1]);
        o[1] = (int16_t)(uint16_t)(r[0] << 8 | r[1]);
    }
    d->f_w += (uint32_t)frames;
    d->pushed += frames;
    d->pushed_p += frames;
    d->last_media_us = g_dra_now();
    fifo_trim(d, (uint32_t)frames, d->last_media_us);
    wake(d);
    pthread_mutex_unlock(&d->lock);
}

__attribute__((noinline)) void after(struct dra_out *d, const uint8_t *be, size_t frames, int channels)
{
    size_t i;
    if (!d || !be || !frames || (channels != 1 && channels != 2))
        return;
    pthread_mutex_lock(&d->lock);
    if (frames > FIFO_FRAMES)
        frames = FIFO_FRAMES;           /* (the caller's packets are far smaller) */
    media_codec(d, 0, 0);
    fifo_room(d, (uint32_t)frames);
    /* At most two contiguous spans. Keep wrap handling and channel selection
     * out of the sample loop. Input bytes may be unaligned on SH-4. */
    size_t pos = d->f_w & (FIFO_FRAMES - 1), left = frames;
    while (left) {
        size_t span = FIFO_FRAMES - pos;
        int16_t *dst = d->fifo + 2 * pos;
        if (span > left)
            span = left;
        if (channels == 2) {
            for (i = 0; i < 2 * span; i++, be += 2)
                dst[i] = (int16_t)(uint16_t)(be[0] << 8 | be[1]);
        } else {
            for (i = 0; i < span; i++, be += 2)
                dst[2 * i] = dst[2 * i + 1] = (int16_t)(uint16_t)(be[0] << 8 | be[1]);
        }
        left -= span;
        pos = 0;
    }
    d->f_w += (uint32_t)frames;
    d->pushed += frames;
    d->pushed_p += frames;
    d->last_media_us = g_dra_now();
    fifo_trim(d, (uint32_t)frames, d->last_media_us);
    wake(d);
    pthread_mutex_unlock(&d->lock);
}


static uint8_t bytes[4*FIFO_FRAMES+4];
static int16_t a[2*FIFO_FRAMES],b[2*FIFO_FRAMES];
static struct dra_out x={a}, y={b};
static volatile int observable;
static void check(unsigned at,unsigned n,int ch,unsigned offset) {
    x.f_w=y.f_w=at;
    memset(a,0x55,sizeof a); memset(b,0x55,sizeof b);
    before(&x,bytes+offset,n,ch);
    after(&y,bytes+offset,n,ch);
    if(memcmp(a,b,sizeof a)||x.f_w!=y.f_w||x.pushed!=y.pushed||x.pushed_p!=y.pushed_p||
          x.wakes!=y.wakes||x.last_media_us!=y.last_media_us){
        printf("MISMATCH start=%u frames=%u channels=%d offset=%u\n",at,n,ch,offset);exit(1);}
}
typedef void (*push)(struct dra_out*,const uint8_t*,size_t,int);
int main(void){
    unsigned n[]={0,1,2,3,7,16,31,96,240,352,480,504,1024,65535,65536,65537};
    unsigned at[]={0,1,65033,65535,0xfffffffeu};
    unsigned sizes[]={96,240,352,480,504,1024};
    unsigned seed=1,tests=0;
    for(unsigned i=0;i<sizeof bytes;i++) {seed=1664525u*seed+1013904223u; bytes[i]=(uint8_t)(seed>>24);}
    for(int ch=0;ch<=3;ch++)
        for(int i=0;i<sizeof(n)/sizeof(n[0]);i++)
            for(int j=0;j<sizeof(at)/sizeof(at[0]);j++)
                for(int off=0;off<4;off++){check(at[j],n[i],ch,off); tests++;}
    printf("FIFO comparison passed: %u cases\n",tests);
    return 0;
}
