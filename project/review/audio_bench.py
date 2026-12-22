"""Compare the original and modified dra_out_push_be on a Windows PC (MSVC).
Run from the root of a reviewed bmw-cic-mmi tree with patch 03 applied.
"""
from pathlib import Path
import tempfile, subprocess as sp
path="cpl/src/cic/audio_dra300.c"
original=sp.check_output(["git","show","HEAD:"+path]).decode()
new=Path(path).read_text(encoding="utf-8")
def body(s, name):
    start=s.index("void dra_out_push_be(")
    end=s.index("void dra_out_push_lr(",start)
    return "__declspec(noinline) "+s[start:end].replace("dra_out_push_be",name)
if body(original,"x")==body(new,"x"):
    raise SystemExit("Apply 03-audio.patch in a clean checkout before comparing.")
c=r'''
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <windows.h>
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
''' + body(original,'before') + body(new,'after') + r'''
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
static double run(push fn,int ch,unsigned n){
    LARGE_INTEGER t0,t1,f;
    int loops=6000000/n;
    QueryPerformanceFrequency(&f); x.f_w=65001;
    QueryPerformanceCounter(&t0);
    for(int i=0;i<loops;++i) fn(&x,bytes+(i&3),n,ch);
    QueryPerformanceCounter(&t1);
    observable+=a[(x.f_w-1)&65535];
    return 1e9*(double)(t1.QuadPart-t0.QuadPart)/f.QuadPart/loops;
}
static int cmp(const void *p,const void *q){
    double a=*(const double*)p,b=*(const double*)q; return (a>b)-(a<b);
}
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
    printf("MSVC /O2, x64, mocked I/O and locks. Median of 11 runs, alternating order.\n");
    printf("channels frames   old_ns/packet new_ns/packet  time_saved\n");
    for(int ch=2;ch>0;ch--){
        for(int i=0;i<sizeof(sizes)/sizeof(sizes[0]);i++){
            double t[11],v[11]; unsigned k=sizes[i];
            run(before,ch,k);run(after,ch,k);
            for(int j=0;j<11;j++){
                if(j%2){t[j]=run(before,ch,k);v[j]=run(after,ch,k);}
                else {v[j]=run(after,ch,k);t[j]=run(before,ch,k);}
            }
            qsort(t,11,sizeof(double),cmp);qsort(v,11,sizeof(double),cmp);
            printf("%d %10u %14.1f %13.1f %10.1f%%\n",ch,k,t[5],v[5],100*(1-v[5]/t[5]));
        }
    }
    return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
    Path(d,"bench.c").write_text(c,encoding="utf-8")
    sp.run(["cl","/nologo","/O2","/std:c11","/utf-8","bench.c"],cwd=d,check=True)
    sp.run([str(Path(d,"bench.exe"))],cwd=d,check=True)

