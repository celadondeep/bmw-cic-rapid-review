#!/bin/sh
set -eu
export TARGET=sh-unknown-nto-qnx6.3.0 SYSROOT=/opt/qnx6-sh4/sysroot
python3 /toolsrc/tools/check_abi.py > /output/abi.log 2>&1
echo "abi $?"
OUT=/tmp/qnx-test sh /toolsrc/test/run.sh > /output/tooltest.log 2>&1
echo "tooltest $?"
tail -c 380 /output/tooltest.log
tail -c 380 /output/abi.log

set -eu
inc=-Icpl/src/cic
# Keep the mock driver in sync with the production structures and frame path.
python3 - <<'PY'
from pathlib import Path
source = Path('cpl/src/cic/video_dsp.c').read_text()
test = Path('regression/video.c').read_text()
for start, stop in [('#define TIMING_WINDOW_US', '/* ---------------- DSP clock'),
                    ('static void ask_key_frame(', 'void video_frame(')]:
    first = source.index(start)
    if source[first:source.index(stop, first)].strip() not in test:
        raise SystemExit('Stale video test at ' + start)
PY

{
 for opt in Os O2; do
    for src in dsp_h264 dsp_ring video_dsp; do
        qnx6-sh4-gcc -std=gnu99 -$opt -fPIC -D_QNX_SOURCE $inc -Icpl/src/common -Icpl/src \
            -c cpl/src/cic/$src.c -o /tmp/$src-$opt.o
    done
    qnx6-sh4-size /tmp/*-$opt.o
    qnx6-sh4-gcc -std=gnu99 -$opt $inc regression/video.c /tmp/dsp_h264-$opt.o -o /tmp/video-$opt
    qnx6-sh4-gcc -std=gnu99 -$opt $inc regression/spans.c /tmp/dsp_h264-$opt.o -o /tmp/spans-$opt
    qnx6-sh4-gcc -std=gnu99 -$opt $inc regression/ring.c /tmp/dsp_ring-$opt.o -o /tmp/ring-$opt
 done
 qnx6-sh4-g++ -std=gnu++98 -fno-exceptions -fno-rtti -Os $inc -c regression/usb.cpp -o /tmp/usb.o
 qnx6-sh4-gcc /tmp/usb.o -o /tmp/usb
 qnx6-sh4-gcc -std=gnu99 -Os $inc regression/counter.c -o /tmp/counter
 qnx6-sh4-gcc -std=gnu99 -Os $inc regression/pcm.c -o /tmp/pcm
 glibc=/usr/sh4-linux-gnu/lib
 for t in video-Os spans-Os ring-Os video-O2 spans-O2 ring-O2 usb counter pcm; do
 echo TEST $t
 qemu-sh4 -cpu sh7751r "$glibc/ld-linux.so.2" --library-path "/tmp/qnx-test/shim:$glibc" /tmp/$t
 done
 echo OK
} >/output/regression.log 2>&1
cat /output/regression.log

