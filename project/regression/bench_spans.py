"""Run with Python in a Windows x64 MSVC developer shell, inside this Git checkout."""
from pathlib import Path
import statistics
import subprocess as sp
import tempfile

base = "dd348d001d443341541c11cf8aa79c5cef5f8119"
root = Path(__file__).resolve().parents[2]
src = Path("project/cpl/src/cic")
bench = r"""
#include <stdio.h>
#include <string.h>
#include <windows.h>
#include "dsp_h264.h"

static unsigned char in[17000], tmp[17000], dst[17000];
static volatile unsigned char sink;

static unsigned nal(unsigned pos, unsigned type, unsigned n)
{
    in[pos] = in[pos + 1] = 0;
    in[pos + 2] = (unsigned char)(n >> 8);
    in[pos + 3] = (unsigned char)n;
    memset(in + pos + 4, type, n);
    return pos + 4 + n;
}

static double run(int mode)
{
    LARGE_INTEGER a,b,f;
    unsigned len=0, i, reps=150000;
    if (mode==2) len=nal(len,6,9);
    if (mode) { len=nal(len,7,18); len=nal(len,8,7); }
    len=nal(len,5,16384);
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&a);
    for(i=0;i<reps;++i) {
        struct dsp_au au;
        const unsigned char *view;
        if(dsp_au_inspect_length4(in,len,&au)) return -1;
#ifdef BASELINE
        view=au.passthrough ? in : NULL;
#else
        view=au.view;
#endif
        if(!view) {
            if(dsp_au_filter_length4(in,len,tmp,sizeof(tmp),&au)) return -1;
            view=tmp;
        }
        /* Include the final copy that both implementations make into the ring. */
#ifdef SPLIT
        memcpy(dst,view,au.out_len-au.tail_len);
        if(au.tail_len) memcpy(dst+au.out_len-au.tail_len,au.tail,au.tail_len);
#else
        memcpy(dst,view,au.out_len);
#endif
        sink=dst[i & 16383u];
    }
    QueryPerformanceCounter(&b);
    return (double)(b.QuadPart-a.QuadPart)*1e9/f.QuadPart/reps;
}

int main(void) {
    for(int m=0;m<3;m++) printf("%.2f\n",run(m));
    return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    work = Path(d)
    versions = {"main": base, "rapid1": "31f476972740962b2e32190a09038c5f84c6719a", "rapid": None}
    for name, revision in versions.items():
        path = work / name
        path.mkdir()
        (path/"bench.c").write_text(bench)
        for fname in ("dsp_h264.c","dsp_h264.h"):
            f = src / fname
            buf = (sp.check_output(["git","show",revision+":"+f.as_posix()],cwd=root)
                   if revision else (root/f).read_bytes())
            (path/fname).write_bytes(buf)
        opts = {"main": ["/DBASELINE"], "rapid1": [], "rapid": ["/DSPLIT"]}[name]
        sp.run(["cl","/nologo","/O2","/std:c11",*opts,"bench.c","dsp_h264.c"],cwd=path,
               check=True,stdout=sp.DEVNULL)
    runs = {name: [] for name in versions}
    order = list(versions)
    for i in range(15):
        order = order[1:] + order[:1]
        for name in order:
            row = list(map(float,sp.check_output([work/name/"bench.exe"]).split()))
            assert len(row)==3 and min(row)>0
            runs[name].append(row)
    print("MSVC /O2 x64, median of 15 runs, synthetic 16 KiB IDR payload.")
    print("Includes final memory copy. No hardware I/O or decoding.")
    print("layout                 main ns   rapid1 ns   rapid ns")
    for j,case in enumerate(("IDR", "SPS+PPS+IDR", "SEI+SPS+PPS+IDR")):
        print(f"{case:20}", *(f"{statistics.median(r[j] for r in rows):10.2f}" for rows in runs.values()))
