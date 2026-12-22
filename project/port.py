"""Build the patched CIC sources with ubis/qnx6-sh4-toolchain. Run in the source directory."""
import sys,os,subprocess as sp,concurrent.futures as cf,hashlib,zipfile,struct,shutil
from pathlib import Path
import build_f11 as kit
b = kit.b
prefix = Path('/opt/qnx6-sh4')
class OpenTool:
    def __init__(self):
        self.target=prefix/'sysroot'
        self.host=prefix
        self.bin=prefix/'bin'
        self.env=os.environ.copy()
    def run(self,tool,args):
        name=tool.replace('ntosh-','qnx6-sh4-').replace('-3.3.5','')
        a=list(map(str,args))
        if any(s.endswith('/x509_crt.c') for s in a):
            # Match the original toolchain's portable IPv4 / IPv6 parser.
            a.append('-DMBEDTLS_TEST_SW_INET_PTON')
        if 'src/cic/usb_recover_qnx.c' in a:
            a+=['-include',str(kit.root/'compat.h')]
        if name=='qnx6-sh4-g++':
            a+=['-std=gnu++98','-fno-threadsafe-statics','-fno-use-cxa-atexit']
        if name=='qnx6-sh4-ld' and 'CPPlugin.so' in a:
            name='qnx6-sh4-gcc'
            a=['-shared','-Wl,-soname,CPPlugin.so','-Wl,-z,defs']+a[a.index('-o'):-2]
        if name=='qnx6-sh4-gcc' and '-shared' in a:
            a=[s for s in a if s!='-lc']
        cmd=[str(self.bin/name)]+a
        p=sp.run(cmd,cwd=b.ROOT,stdout=sp.PIPE,stderr=sp.STDOUT,text=True,errors='replace')
        if p.stdout:
            with open('/output/build.log','a') as log:log.write(p.stdout)
        if p.returncode:
            raise RuntimeError(f'{tool}: {a[-3:]}\n{p.stdout[:2500]}')
        return p.stdout

def many(t,srcs,obj,flags,deps=()):
    obj.mkdir(parents=True,exist_ok=True)
    def one(f):
        o=obj/(f.parent.name+'_'+f.stem+'.o')
        t.run('ntosh-gcc-3.3.5',flags+['-c',b.rel(f),'-o',o])
        return o
    print(obj.name,len(srcs),flush=True)
    with cf.ThreadPoolExecutor(4) as pool:
        futures=[pool.submit(one,f) for f in srcs]
        cf.wait(futures)
        bad=[str(f.exception()) for f in futures if f.exception()]
        if bad:
            raise SystemExit('\n'.join(bad[:4]))
        return [f.result() for f in futures]

def make():
    # Reproducible archives and VM tar files may have Unix-epoch mtimes.
    for p in (kit.root/'cpl/stick',kit.root/'cpl/LICENSE',kit.root/'NOTICE',kit.root/'cpl/src/dsp',b.REALTEK_FW):
        for f in (p.rglob('*') if p.is_dir() else [p]):
            if f.is_file() and f.stat().st_mtime < 315619200:
                os.utime(f,(1704067200,1704067200))
    kit.inputs()
    def replace_one(f,old,new):
        path=b.SRC/f
        s=path.read_text()
        if new in s: return
        require_once = s.count(old)==1
        kit.require(require_once,'Unexpected source: '+f)
        path.write_text(s.replace(old,new))
    replace_one('plugin/cpl_hmi.cpp','struct timespec { long tv_sec; long tv_nsec; };',
                '#include <stdint.h>\ntypedef char cic_time_size[sizeof(struct timespec)==8 ? 1 : -1];')
    replace_one('cic/usb_recover_qnx.c','u.room[sizeof(u) - 1]', 'u.room[sizeof(u.room) - 1]')
    replace_one('auxsrc/auxsrc.c','u.room[sizeof u - 1]', 'u.room[sizeof u.room - 1]')
    b.Tool=OpenTool
    b.libgcc_sfuncs=lambda t,d:[]  # PIC libgcc is selected by the target GCC specs before libc
    b.compile_all=many
    b.h264_blob=kit.decoder
    target=Path('/output/build')
    target.mkdir(parents=True,exist_ok=True)
    sys.argv=['build.py','--out',str(target)]
    require=kit.require
    require(b.main() in (None,0),'build failed')
    archive=target/f'cic_cpl-{b.version()}.zip'
    with zipfile.ZipFile(archive) as z:
        require(z.testzip() is None,'zip failure')
        for n in ('libcicplay.so','CPPlugin.so','auxsrc','cicaalive','dspload'):
            elf=z.read('CPL/'+n)
            require(elf[:6]==b'\x7fELF\x01\x01' and struct.unpack_from('<H',elf,18)[0]==42,n)
            p=target/'usb/CPL'/n
            with open('/output/'+n+'.txt','wb') as log:
                sp.run(['qnx6-sh4-readelf','-W','-hldsr',p],stdout=log,check=True)
        for n,h in kit.hashes.items():
            require(hashlib.sha256(z.read('CPL/'+n)).hexdigest()==h,n)
        require(not any(s.startswith('MFI/') for s in z.namelist()),'MFi in ZIP')
    pay=target/'usb/CPL'
    tools=prefix/'tools'
    sp.run([sys.executable,str(tools/'elfcheck.py'),'--stubs',str(target/'build/stubs'),
            *[str(pay/n) for n in ('CPPlugin.so','libcicplay.so','auxsrc','cicaalive','dspload')]],check=True)
    print("SH-4 build checked")
if __name__=='__main__':make()

