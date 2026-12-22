#!/usr/bin/env python3
"""Build AAPlugin for the BMW CIC HIGH (QNX 6.3.2, SH4 little-endian) and stage the USB stick.

Requirements (not included, get them yourself):
  * QNX Momentics 6.3 SH4 toolchain (ntosh-gcc-3.3.5, ntosh-g++-3.3.5, ntosh-as, ntosh-ld, ntosh-strip)
    QNX_HOST   default C:/QNX630/host/win32/x86
    QNX_TARGET default C:/QNX630/target/qnx6   (needs shle/lib/libc.so.2, usr/include)
  * mbed TLS 3.6.7 source tree (Apache-2.0), MBEDTLS_DIR default third_party/mbedtls (git submodule, tag v3.6.7)
  * Python 3.8+

Usage:  python tools/build.py [--out out]
Result: out/usb/  -> copy its content to the root of a FAT32 USB stick:
            copie_scr.sh   (encoded installer)
            AAP/           (payload)
        Add your own Android Auto head-unit certificate as AAHU.CRT + AAHU.KEY (PEM) to the stick root.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'src'
sys.path.insert(0, str(ROOT / 'tools'))
from encdec_sh import transform  # noqa: E402


def version():
    for line in (SRC / 'common/aap_paths.h').read_text().splitlines():
        if line.startswith('#define AAP_VERSION'):
            return line.split('"')[1]
    raise SystemExit('AAP_VERSION not found')


class Tool:
    def __init__(self):
        self.host = Path(os.environ.get('QNX_HOST', 'C:/QNX630/host/win32/x86'))
        self.target = Path(os.environ.get('QNX_TARGET', 'C:/QNX630/target/qnx6'))
        self.bin = self.host / 'usr/bin'
        if not (self.bin / exe('ntosh-gcc-3.3.5')).exists():
            raise SystemExit(f'QNX SH toolchain not found in {self.bin} (set QNX_HOST)')
        self.env = os.environ.copy()
        self.env.update(QNX_HOST=str(self.host), QNX_TARGET=str(self.target))
        self.env['PATH'] = str(self.bin) + os.pathsep + self.env['PATH']
        self.warn = {'own': 0, 'mbedtls': 0}

    def _diag(self, stderr, quiet):
        """Report diagnostics of a successful run (they used to be dropped)."""
        lines = [l for l in stderr.splitlines()
                 if '__movstrSI12_i4' not in l]   # note about QNX's own libc.so.2, not our code
        n = sum('warning' in l for l in lines)
        self.warn['mbedtls' if quiet else 'own'] += n
        if lines and not quiet:
            print('\n'.join(lines))

    def run(self, tool, args, quiet=False):
        cmd = [str(self.bin / exe(tool))] + [str(a) for a in args]
        for _ in range(10):  # the old cygwin toolchain fails transiently on fork
            r = subprocess.run(cmd, env=self.env, capture_output=True, text=True)
            if r.returncode == 0:
                self._diag(r.stderr, quiet)
                return r.stdout + r.stderr
            if not any(k in r.stderr for k in ('fork', 'heap allocated', 'died')):
                break
            time.sleep(0.3)
        raise SystemExit(f'FAILED: {" ".join(cmd)}\n{r.stdout}{r.stderr}')


def exe(name):
    return name + '.exe' if os.name == 'nt' else name


def stub_lib(t, out, soname, names):
    """Link-only shared object exporting `names` (real library is on the car)."""
    asm = out / (soname + '.s')
    asm.write_text('.text\n.align 2\n' + ''.join(
        f'.global {n}\n.type {n},@function\n{n}:\n .long 0\n' for n in sorted(names)))
    t.run('ntosh-as', ['-little', '-o', out / (soname + '.o'), asm])
    t.run('ntosh-ld', ['-EL', '-shared', '-soname', soname, '-o', out / soname, out / (soname + '.o')])
    return out / soname


def apply_patch(text, patch):
    """Minimal unified-diff applier (context must match exactly once)."""
    hunks, cur = [], None
    for line in patch.splitlines():
        if line.startswith('@@'):
            cur = ([], []); hunks.append(cur)
        elif cur is not None and line[:1] in (' ', '-', '+', ''):
            tag, body = (line[:1] or ' '), line[1:]
            if tag in ' -': cur[0].append(body)
            if tag in ' +': cur[1].append(body)
    for old, new in hunks:
        o, n = '\n'.join(old) + '\n', '\n'.join(new) + '\n'
        if text.count(o) != 1:
            raise SystemExit('mbed TLS patch does not apply: wrong mbed TLS version? (need v3.6.7)')
        text = text.replace(o, n)
    return text


def patched_sources(b, mbedtls):
    """Our patches are applied to copies in out/build; the submodule is never modified."""
    out = {}
    for pf in sorted((ROOT / 'patches').glob('mbedtls-*.patch')):
        patch = pf.read_text()
        rel = patch.splitlines()[0].split()[1][2:]          # '--- a/library/x509.c'
        src = (mbedtls / rel).read_bytes().decode('latin-1').replace('\r\n', '\n')
        dst = b / 'patched' / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes(apply_patch(src, patch).encode('latin-1'))
        out[Path(rel).name] = dst
    return out


def build_libcicaa(t, b, mbedtls):
    obj = b / 'obj'
    obj.mkdir(parents=True, exist_ok=True)
    inc = ['-I' + str(SRC / 'libcicaa'), '-I' + str(SRC / 'common'),
           '-I' + str(mbedtls / 'include'), '-I' + str(mbedtls / 'library')]
    flags = ['-m4', '-ml', '-std=c99', '-D_QNX_SOURCE', '-fPIC', '-Os', '-Wall',
             '-DMBEDTLS_CONFIG_FILE=<cicaa_config.h>'] + inc
    patched = patched_sources(b, mbedtls)
    srcs = [patched.get(f.name, f) for f in sorted((mbedtls / 'library').glob('*.c'))
            if f.name not in ('net_sockets.c', 'timing.c')]
    srcs += [SRC / 'libcicaa' / (n + '.c') for n in ('aa_core', 'aa_usb_qnx', 'cicaa', 'aa_video', 'aa_video_native')]
    objs = []
    cfg = (SRC / 'libcicaa/cicaa_config.h').stat().st_mtime   # mbed TLS objects depend on it
    for f in srcs:
        o = obj / (f.stem + '.o')
        own = f.parent.name == 'libcicaa'
        if not o.exists() or o.stat().st_mtime < max(f.stat().st_mtime, cfg) or f in patched.values() or own:
            t.run('ntosh-gcc-3.3.5', flags + ['-c', f, '-o', o], quiet=not own)
        objs.append(o)
    lib = b / 'libcicaa.so'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', '-shared', '-Wl,-z,defs', '-Wl,-soname,libcicaa.so', '-o', lib] + objs + ['-lusbdi', '-lasound', '-lc'])
    t.run('ntosh-strip', ['--strip-unneeded', lib])
    return lib


def build_cicaalive(t, b):
    stubs = b / 'stubs'
    stubs.mkdir(exist_ok=True)
    names = json.loads((ROOT / 'tools/libdspipc_symbols.json').read_text())
    dspipc = stub_lib(t, stubs, 'libdspipc.so', names)
    o = b / 'cicaalive.o'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', '-std=gnu99', '-D_QNX_SOURCE', '-Os', '-Wall',
                              '-I' + str(SRC / 'libcicaa'), '-I' + str(SRC / 'common'),
                              '-c', SRC / 'cicaalive/cicaalive.c', '-o', o])
    out = b / 'cicaalive'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', o, dspipc, '-o', out])
    t.run('ntosh-strip', [out])
    return out


def build_dspload(t, b):
    o = b / 'dspload.o'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', '-std=c99', '-D_QNX_SOURCE', '-Os', '-Wall',
                              '-I' + str(SRC / 'common'), '-c', SRC / 'dspload/dspload.c', '-o', o])
    out = b / 'dspload'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', o, '-o', out])
    t.run('ntosh-strip', [out])
    return out


def build_aapsplash(t, b):
    """Installer progress screen; links against the car's libgf.so.1 (stub here)."""
    stubs = b / 'stubs'
    stubs.mkdir(exist_ok=True)
    gf = stub_lib(t, stubs, 'libgf.so.1', {
        'gf_dev_attach', 'gf_display_attach', 'gf_surface_attach_by_sid', 'gf_surface_get_info',
        'gf_surface_free', 'gf_context_create', 'gf_context_set_surface', 'gf_context_set_fgcolor',
        'gf_draw_begin', 'gf_draw_end', 'gf_draw_rect', 'gf_draw_flush'})
    lmgr = stub_lib(t, stubs, 'libproject_qnxapp_collect_srvlayermanager_client.so', {
        'lmgrComponentConnect', 'lmgrComponentDisconnect', 'lmgrRegisterDisplayable',
        'lmgrUnregisterDisplayable', 'lmgrGetVfb', 'lmgrUpdateVfb', 'lmgrShowDisplayables'})
    o = b / 'aapsplash.o'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', '-std=gnu99', '-D_QNX_SOURCE', '-Os', '-Wall',
                              '-c', SRC / 'aapsplash/aapsplash.c', '-o', o])
    out = b / 'aapsplash'
    t.run('ntosh-gcc-3.3.5', ['-m4', '-ml', o, lmgr, gf, '-o', out])
    t.run('ntosh-strip', [out])
    return out


def check_utf8(path):
    """UI texts are UTF-8 bytes in string literals: refuse a BOM or another encoding."""
    data = path.read_bytes()
    if data.startswith(b'\xef\xbb\xbf'):
        raise SystemExit(f'{path}: has a UTF-8 BOM; save it as UTF-8 without BOM')
    try:
        data.decode('utf-8')
    except UnicodeDecodeError as e:
        raise SystemExit(f'{path}: not valid UTF-8 ({e}); save it as UTF-8 without BOM')


def build_plugin(t, b):
    check_utf8(SRC / 'plugin/aap_i18n.h')
    stubs = b / 'stubs'
    stubs.mkdir(exist_ok=True)
    o = b / 'AAPlugin.o'
    t.run('ntosh-g++-3.3.5', ['-m4', '-ml', '-fPIC', '-Os', '-Wall', '-fno-exceptions', '-fno-rtti', '-fcheck-new',
                              '-I' + str(SRC / 'plugin'), '-I' + str(SRC / 'common'),
                              '-c', SRC / 'plugin/AAPlugin.cpp', '-o', o])
    libs = []
    for p in json.loads((ROOT / 'tools/link_providers.json').read_text()):
        if p['soname'] == 'libc.so.2':
            continue
        libs.append(stub_lib(t, stubs, p['soname'], set(p['symbols'])))
    libs += [t.target / 'shle/lib/libc.so.2',
             t.host / 'usr/lib/gcc-lib/sh-unknown-nto-qnx6.3.0/3.3.5/pic/libgcc.a']
    out = b / 'AAPlugin.so'
    t.run('ntosh-ld', ['-EL', '-shared', '-soname', 'AAPlugin.so', '-z', 'defs', '-o', out, o] + libs)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=str(ROOT / 'out'))
    args = ap.parse_args()
    out = Path(args.out)
    b = out / 'build'
    b.mkdir(parents=True, exist_ok=True)
    mbedtls = Path(os.environ.get('MBEDTLS_DIR', ROOT / 'third_party/mbedtls'))
    if not (mbedtls / 'library/ssl_tls.c').exists():
        raise SystemExit(f'mbed TLS 3.6.7 not found at {mbedtls} (set MBEDTLS_DIR)')
    t = Tool()
    ver = version()
    print('AAPlugin', ver)
    files = {
        'libcicaa.so': build_libcicaa(t, b, mbedtls),
        'cicaalive': build_cicaalive(t, b),
        'dspload': build_dspload(t, b),
        'aapsplash': build_aapsplash(t, b),
        'AAPlugin.so': build_plugin(t, b),
    }
    print(f"Warnings: {t.warn['own']} in our code, {t.warn['mbedtls']} in mbed TLS (not shown)")
    usb = out / 'usb'
    if usb.exists():
        shutil.rmtree(usb)
    pay = usb / 'AAP'
    pay.mkdir(parents=True)
    for name, path in files.items():
        shutil.copyfile(path, pay / name)
        print(f'  {name:14s} {path.stat().st_size:8d} bytes')
    for name in ('AAPlugin.xml', 'AAPlugin.manifest'):
        shutil.copyfile(SRC / 'plugin' / name, pay / name)
    script = (ROOT / 'installer/copie_scr.plain.sh').read_text().replace('@VERSION@', ver)
    script = script.replace('\r\n', '\n').encode()
    (usb / 'copie_scr.sh').write_bytes(transform(script))
    # Optional: certs/*.crt + certs/*.key (private, git-ignored) go to the stick root as AAHU.CRT/AAHU.KEY.
    crt = sorted((ROOT / 'certs').glob('*.[cC][rR][tT]'))
    key = sorted((ROOT / 'certs').glob('*.[kK][eE][yY]'))
    have_certs = bool(crt and key)
    if have_certs:
        shutil.copyfile(crt[0], usb / 'AAHU.CRT')
        shutil.copyfile(key[0], usb / 'AAHU.KEY')
        print(f'  certs: {crt[0].name} + {key[0].name} -> AAHU.CRT/AAHU.KEY')
    print(f'USB stick content ready in {usb}')
    # Release zip: extract to the root of the stick. Includes the license texts
    # (libcicaa.so contains mbed TLS, Apache-2.0).
    rel = out / f'AAPlugin-{ver}-usb.zip'
    with zipfile.ZipFile(rel, 'w', zipfile.ZIP_DEFLATED) as z:
        for f in sorted(usb.rglob('*')):
            if f.is_file():
                z.write(f, f.relative_to(usb).as_posix())
        z.write(ROOT / 'LICENSE.md', 'AAPLUGIN-LICENSE.md')
        z.write(ROOT / 'NOTICE.md', 'AAPLUGIN-NOTICE.md')
        z.write(mbedtls / 'LICENSE', 'MBEDTLS-LICENSE.txt')
        z.writestr('AAPLUGIN-INSTALL.txt',
                   f'AAPlugin {ver} - Android Auto for BMW CIC HIGH (CIC C1A, HmiMain 9283417A)\r\n'
                   'Extract everything to the root of a FAT32 USB stick, add your AA head-unit\r\n'
                   'certificate as AAHU.CRT + AAHU.KEY (PEM), plug it in and restart the CIC.\r\n'
                   'Details: https://github.com/josemalm32/bmw-cic-androidauto\r\n')
    print(f'Release zip: {rel}')
    if have_certs:
        print('Certificate included in the zip (private: do not publish this zip).')
    else:
        print('Add AAHU.CRT and AAHU.KEY (your AA head-unit certificate, PEM) to the stick root.')


if __name__ == '__main__':
    main()
