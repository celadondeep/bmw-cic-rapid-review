"""Assemble the menu edition using the pinned upstream release. Python 3.10+."""
import hashlib, struct, sys, zipfile, copy
from pathlib import Path
official_hash = '6199277b1ae6190f34f132b78c424fb382edde3bd5d58c75f1a4b37ddf956a34'
files = {'CPL/'+x for x in ('CPPlugin.so','libcicplay.so','auxsrc','cicaalive','dspload')}
def check(ok, msg):
    if not ok:
        raise ValueError(msg)
def merge(official, local, target, fps=25):
    check(fps in (25, 30), 'expected a 25 or 30 fps profile')
    setting = 'CPLSET/maxfps.txt'
    expected = files | ({setting} if fps == 30 else set())
    check(hashlib.sha256(Path(official).read_bytes()).hexdigest()==official_hash, 'wrong menu release')
    with zipfile.ZipFile(official) as base, zipfile.ZipFile(local) as build:
        for z in (base,build):
            check(z.testzip() is None and len(z.namelist())==len(set(z.namelist())), 'zip integrity')
            check(files.issubset(z.namelist()),'missing payload')
            check(not any('mfi/' in n.lower() or n.lower().endswith(('.pk8','.p7b')) for n in z.namelist()), 'unexpected identity')
        for n in base.namelist():
            if n.startswith('CPL/') and n not in files or n=='VERSION' or n.startswith('CPLSET/'):
                check(base.read(n)==build.read(n), 'unexpected input change '+n)
        check(base.read('CPLSET/maxfps.txt').strip()==b'25' and 'CPLSET/autostart.off' not in base.namelist(), 'defaults')
        with zipfile.ZipFile(target,'x') as out:
            for info in base.infolist():
                n=info.filename
                buf=(build if n in files else base).read(n)
                if n == setting and fps == 30:
                    buf=buf.replace(b'25', b'30')
                if n in files:
                    check(buf[:6]==b'\x7fELF\x01\x01' and struct.unpack_from('<H',buf,18)[0]==42
                          and struct.unpack_from('<I',buf,36)[0]==9, 'wrong architecture '+n)
                out.writestr(copy.copy(info),buf)
        with zipfile.ZipFile(target) as out:
            check(out.testzip() is None and out.namelist()==base.namelist(),'output integrity')
            check({n for n in out.namelist() if out.read(n)!=base.read(n)}==expected,'unexpected delta')
            check(out.read(setting).strip()==str(fps).encode(), 'wrong frame cap')
            for n in sorted(files):
                check(out.read(n)==build.read(n),n)
                print(n, len(out.read(n)), hashlib.sha256(out.read(n)).hexdigest())
            print(len(out.namelist())-len(expected),'unchanged upstream files')
if __name__=='__main__':
    if len(sys.argv) not in (4,5):
        sys.exit('Usage: python3 menu.py upstream.zip local.zip new-menu.zip [25|30]')
    merge(*sys.argv[1:4],fps=int(sys.argv[4]) if len(sys.argv)==5 else 25)
