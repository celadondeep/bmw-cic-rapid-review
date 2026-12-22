"""Run in the upstream repository from an MSVC developer shell or a PC with cc and c++.
Compiles just the video submission and USB watch branches with hardware replaced by test doubles.
Uses a temporary directory, never opens a device. Only run with reviewed sources.
"""
import os, shutil, subprocess as sp, tempfile
from pathlib import Path
src = Path("cpl/src").resolve()
cic = src / "cic"
def extract(s, a, b):
    i = s.index(a)
    return s[i:s.index(b, i)]
v = (cic/"video_dsp.c").read_text(encoding="utf-8")
u = (src/"plugin/cpl_hmi.cpp").read_text(encoding="utf-8")
check = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int count, errors;
#define CHECK(test) do { ++count; if (!(test)) { printf("FAIL %s\n",#test); ++errors; } } while(0)
'''
video = check + r'''
#include "dsp_h264.h"
typedef struct { uint32_t wpos,rpos,size,frames_in,frames_drop,pad[4]; } dsp_vring_hdr;
typedef int pthread_t;
typedef int pthread_mutex_t;
#define pthread_mutex_lock(x) ((void)0)
#define pthread_mutex_unlock(x) ((void)0)
#define CPR_SEI_LEN 45
#define CP_LOG_ON(x) 0
#define LOGI(...) ((void)0)
#define LOGW(...) ((void)0)
#define LOGE(...) ((void)0)
#define LOGD(...) ((void)0)
#define dsp_now_us() 1000
#define store_params(...) 0
#define cpr_sei_record(...) 0
#define clock_offer(...) ((void)0)
#define cpr_frame_sent(...) ((void)0)
#define cpr_reader_dropped(...) ((void)0)
static int ring_full, oom, filtering_error;
#define dsp_vring_put_spans(...) ring_full
#define realloc(p,n) (oom ? NULL : realloc((p),(n)))
#define dsp_au_filter_length4(...) (filtering_error ? -1 : dsp_au_filter_length4(__VA_ARGS__))
''' + extract(v,'#define TIMING_WINDOW_US','/* ---------------- DSP clock') + extract(v,'static void ask_key_frame(', 'void video_frame(') + r'''
int main(void) {
    dsp_vring_hdr ring = {0};
    struct video obj = {0}, *p = &obj;
    const uint8_t bad[] = {2,3,4};
    const uint8_t pframe[] = {0,0,0,2,0x41,0x88};
    const uint8_t idr[] = {0,0,0,2,0x65,0x88};
    /* Two gaps force the fallback even when two spans are supported. */
    const uint8_t filtered[] = {0,0,0,2,6,0x21,0,0,0,2,0x67,0x33,0,0,0,2,6,0x21,
                                0,0,0,1,24,0,0,0,2,0x65,0x88};
    const uint8_t sei[] = {0,0,0,2,6,0x21};
    p->configured=p->reader_alive=1; p->ring=&ring;
    #define FRAME(a) video_frame_submit(p,a,sizeof(a),1)
    FRAME(pframe);
    CHECK(p->written==1 && !p->need_idr && !p->self_idr);
    FRAME(bad);
    CHECK(p->malformed==1 && p->need_idr && p->written==1);
    CHECK(p->self_idr==1);
    CHECK(p->dropped==1 && p->t.dropped==1 && !ring.frames_drop);
    FRAME(pframe);
    CHECK(p->written==1 && p->self_idr && p->need_idr && ring.frames_drop==1);
    FRAME(idr);
    CHECK(p->written==2 && !p->self_idr && !p->need_idr);
    FRAME(sei);
    CHECK(!p->self_idr && p->written==2);
    p->reader_alive=0; FRAME(bad);
    CHECK(!p->self_idr && p->need_idr);
    p->reader_alive=1; FRAME(idr);
    free(p->buf); p->buf=NULL; p->cap=0;
    oom=1; FRAME(filtered);
    CHECK(p->need_idr && p->self_idr && p->written==3);
    FRAME(idr); video_frame_submit(p,idr,sizeof idr,0);
    CHECK(p->need_idr && p->self_idr && p->written==4);
    oom=0; FRAME(idr); filtering_error=1;
    unsigned long before=p->dropped; FRAME(filtered);
    CHECK(p->need_idr && p->self_idr && p->dropped==before+1 && p->malformed==3);
    filtering_error=0; FRAME(idr); ring_full=1; FRAME(pframe);
    CHECK(p->written==6 && p->self_idr && p->need_idr && ring.frames_drop==2);
    ring_full=0; FRAME(idr);
    CHECK(!p->need_idr && !p->self_idr && p->written==7);
    free(p->buf);
    printf("Video: %d/%d passed\n",count-errors,count); return errors!=0;
}
'''
usb = check + r'''
#include "cpl_paths.h"
enum {AO_ON,AO_NOLIB,AO_WAIT,AO_OFF,AO_CRASH,AO_PAUSED};
static int g_ao_lib_failed, g_ao_usb_tries, g_cp_polling, g_ao_ahead;
static int watching,pending,early,last,first=1,waiting,attempts,usb_ok,lib_ok=1;
static long usb_ms,tried,armed,clock_ms;
static int load_lib(int) {return lib_ok;}
static int start_watch() {++attempts; return usb_ok?0:-1;}
static int (*g_cp_watch_start)()=start_watch;
static long mono_ms() {return clock_ms;}
static void clog(const char*) {}
static void clog_val(const char*,int) {}
static int g_cp_present(){return 0;}
static int g_cp_arrivals(){return 0;}
static int wired(){return 0;}
static int (*g_cp_wired)()=wired;
static void g_cp_watch_stop(){}
static int probe(long ms, int usb, int st=AO_ON) {
    clock_ms=ms;
''' + extract(u,'        if (!usb) { g_ao_usb_tries', '        if (st != g_ao_state)') + r'''
    return st;
}
int main() {
    CHECK(probe(1,1)==AO_WAIT && attempts==1);
    CHECK(probe(10000,1)==AO_WAIT && attempts==1);
    CHECK(probe(10001,1)==AO_WAIT && attempts==2);
    CHECK(probe(20001,1)==AO_NOLIB && attempts==3);
    CHECK(probe(40000,1)==AO_NOLIB && attempts==3);
    probe(41000,0); usb_ok=1;
    CHECK(probe(42000,1,AO_OFF)==AO_OFF && attempts==3);
    CHECK(probe(43000,1,AO_CRASH)==AO_CRASH && attempts==3);
    CHECK(probe(44000,1,AO_PAUSED)==AO_PAUSED && attempts==3);
    g_cp_polling=1; probe(45000,1); CHECK(attempts==3);
    g_cp_polling=0;
    CHECK(probe(46000,1)==AO_ON && attempts==4 && watching);
    int armedAttempts=attempts;
    probe(47000,1); CHECK(attempts==armedAttempts);
    probe(48000,0); CHECK(!watching);
    g_ao_lib_failed=0; lib_ok=0;
    CHECK(probe(49000,1)==AO_NOLIB && g_ao_lib_failed);
    probe(50000,0); lib_ok=1;
    CHECK(probe(51000,1)==AO_NOLIB && g_ao_lib_failed && !watching);
    printf("USB: %d/%d passed\n",count-errors,count); return errors!=0;
}
'''
with tempfile.TemporaryDirectory() as tmp:
    passed=True
    for name,code in [('video.c',video),('usb.cpp',usb)]:
        path=Path(tmp)/name
        path.write_text(code, encoding='utf8')
        exe=path.with_suffix('.exe' if os.name=='nt' else '.out')
        inputs=[str(path)]+([str(cic/'dsp_h264.c')] if name=='video.c' else [])
        if shutil.which('cl'):
            args=['cl','/nologo','/utf-8','/std:c11' if name=='video.c' else '/std:c++14','/I'+str(cic),'/Fe:'+str(exe)]
        else:
            args=['cc' if name=='video.c' else 'c++','-I'+str(cic),'-o',str(exe)]
        sp.run(args+inputs,cwd=tmp,check=True)
        passed &= sp.run([str(exe)],cwd=tmp).returncode==0
    raise SystemExit(0 if passed else 1)

