"""Host test for the frame/drop accounting in the CarPlay video path.
Run at the repository root in an MSVC developer shell or with cc.
The test lock deterministically runs the competing reader before lock acquisition.
"""
import os, shutil, subprocess as sp, tempfile
from pathlib import Path
src=Path('cpl/src/cic')
m=(src/'rgb_mailbox.c').read_text(encoding="utf-8")
v=(src/'video_dsp.c').read_text(encoding="utf-8")
h=(src/'rgb_mailbox.h').read_text(encoding="utf-8")
def section(s,a,b):
    start=s.index(a)
    return s[start:s.index(b,start)]
a='static int reader_drops_locked(' if 'static int reader_drops_locked(' in m else 'void cpr_frame_sent('
poll=section(v,'        cpr_reader_dropped(', ';')+';'
send=section(v,'    cpr_frame_sent(', '    if (v->need_idr)')
code=r'''
#include <stdio.h>
#include <stdint.h>
#include <assert.h>
#include <string.h>
#define CPR_H_SENT 0
static uint32_t mem[1], *g_mb=mem,g_sent,g_drop,g_drop_lo,g_session=3;
static uint64_t g_arrival[512];
static int g_lock,g_stream_on=1,g_sent_on,locks,interleave;
static void take(int *lock);
static void release(int *lock){assert(*lock==1);*lock=0;}
#define pthread_mutex_lock take
#define pthread_mutex_unlock release
''' + section(h,'#define CPR_ARRIVALS','/* The sent count, less') + section(m,a,'uint32_t cpr_sent(') + r'''
struct ring {uint32_t pad[8];} ring;
struct video {struct ring *ring;} stream={&ring};
static void poll(void){
    struct video *v=&stream;
''' + poll + r'''
}
static void submit(uint32_t sei_session){
    int sei_len=sei_session!=0, timing=0;
    uint64_t start=0,put_us=42;
    struct video *v=&stream;
''' + send + r'''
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
'''
with tempfile.TemporaryDirectory() as d:
    p=Path(d)/'counter.c'
    exe=p.with_suffix('.exe' if os.name=='nt' else '.out')
    p.write_text(code,encoding="utf-8")
    if shutil.which("cl"):
        args=['cl','/nologo','/utf-8','/std:c11','/Fe:'+str(exe)]
    else:
        args=['cc','-o',str(exe)]
    sp.run(args+[str(p)],cwd=d,check=True)
    raise SystemExit(sp.run([str(exe)],cwd=d).returncode)

