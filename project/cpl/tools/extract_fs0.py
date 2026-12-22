#!/usr/bin/env python3
"""Get HmiMain and the DSP image (dvd_dm642.bin) out of a CIC flash dump.

One file, needs only Python 3.6 or later (Windows, macOS, Linux). The dump is a raw copy of the CIC's /dev/fs0
(made with the install stick's Extract FS0, or cp /dev/fs0 /fs/usb0/fs0.img). Nothing has to be known about the build:
  HmiMain        is in a QNX boot image ("imagefs"), not compressed; found by its path in the image's directory.
  dvd_dm642.bin  is in the flash filesystem (QNX FFS3) mounted at /mnt/EFS_RO. The first unit of each FFS3 partition
                 holds its mount point and its number of units, so the partition is found by its label, the file by its
                 directory entry, and its data by following the extent headers.
Only /mnt/EFS_RO is read of the filesystems: the partitions with the owner's data (navigation addresses, VIN) are not.

A dump holds private data of the car's owner: share the two extracted files, not the dump.

Usage:  python3 extract_fs0.py fs0.img [outdir]      (outdir: default the dump's folder)
Each file is tried on its own: one failing does not stop the other. Exit 0 only if both were written.
"""
import hashlib
import re
import struct
import sys
from pathlib import Path

UNIT = 0x40000                              # flash erase unit
UNIT_MAGIC = bytes.fromhex('10004cff')
BOOT_MAGIC = b'QSSL_F3S'                    # at +0x2c of a partition's first unit; u16 unit count at +0x36
LABEL = 0x48                                # the mount point, in the root entry
NONE = 0xffff


class ExtractError(Exception):
    pass


def find_in_imagefs(d, base, path):
    """A file's bytes from the QNX image filesystem at base, or None."""
    p = base + struct.unpack_from('<I', d, base + 16)[0]
    while p + 32 <= len(d):
        size, _, _, mode = struct.unpack_from('<HHII', d, p)
        if size < 24 or p + size > len(d):  # 0 ends the directory; less than an entry's header: not a directory
            return None
        if mode & 0o170000 == 0o100000 and size > 32:
            off, length = struct.unpack_from('<II', d, p + 24)
            if d[p + 32:p + size].split(b'\0')[0] == path:
                if base + off + length > len(d):
                    raise ExtractError('it runs past the end of the dump (cut short?)')
                return d[base + off:base + off + length]
        p += size
    return None


def extract_hmimain(d, out):
    for m in re.finditer(b'imagefs', d):
        if m.start() + 20 > len(d):
            break
        data = find_in_imagefs(d, m.start(), b'usr/Hmi/bin/HmiMain')
        if data and data[:4] == b'\x7fELF':
            out.write_bytes(data)
            print('extracted %s (%d bytes, image at 0x%x)' % (out, len(data), m.start()))
            return
    raise ExtractError('usr/Hmi/bin/HmiMain is in no boot image of this dump')


def find_partition(d, mount):
    """(start, end) of the FFS3 partition with this mount point."""
    seen = []
    for p in range(0, len(d) - UNIT + 1, UNIT):
        if d[p:p + 4] != UNIT_MAGIC or d[p + 0x2c:p + 0x34] != BOOT_MAGIC:
            continue
        label = d[p + LABEL:p + LABEL + 64].split(b'\0')[0]
        if label == mount:
            units, = struct.unpack_from('<H', d, p + 0x36)
            end = p + units * UNIT
            if not units or end > len(d):
                raise ExtractError('%s at 0x%x has %d units, past the end of the dump (cut short?)'
                                   % (mount.decode(), p, units))
            return p, end
        seen.append(label.decode('latin1'))
    raise ExtractError('no %s partition in this dump (found: %s)' % (mount.decode(), ', '.join(seen) or 'none'))


def read_chain(d, units, unit, index):
    """A file's bytes, from its first extent. Extent headers are 32 bytes each, from the end of the unit down."""
    out, seen = [], set()
    while (unit, index) != (NONE, NONE):
        if (unit, index) in seen:
            raise ExtractError('extent %d/%d comes twice' % (unit, index))
        if unit not in units:
            raise ExtractError('extent %d/%d is in a unit that is not there' % (unit, index))
        seen.add((unit, index))
        base = units[unit]
        head = base + UNIT - 32 * (index + 1)
        if head < base:
            raise ExtractError('extent %d/%d is outside its unit' % (unit, index))
        off, size, next_unit, next_index = struct.unpack_from('<HHHH', d, head + 20)
        if off * 4 + size > UNIT:
            raise ExtractError('extent %d/%d runs past its unit' % (unit, index))
        out.append(d[base + off * 4:base + off * 4 + size])
        unit, index = next_unit, next_index
    return b''.join(out)


def read_ffs3(d, start, end, name):
    units = {}
    for p in range(start, end, UNIT):
        if d[p:p + 4] != UNIT_MAGIC:
            raise ExtractError('no unit header at 0x%x' % p)
        logical, = struct.unpack_from('<H', d, p + 0x12)
        if logical == NONE:                 # the spare unit
            continue
        if logical in units:
            raise ExtractError('logical unit %d is there twice (0x%x, 0x%x)' % (logical, units[logical], p))
        units[logical] = p
    files, errors = set(), []
    # A directory entry: ..., u8 name length with its NUL, u16 first extent's unit, u16 its index, the name.
    for m in re.finditer(re.escape(name) + b'\0', d[start:end]):
        o = start + m.start()
        length, unit, index = struct.unpack_from('<BHH', d, o - 5)
        if length != len(name) + 1 and length != len(name):
            continue
        try:
            data = read_chain(d, units, unit, index)
        except ExtractError as e:
            errors.append('entry at 0x%x: %s' % (o, e))
            continue
        if data:
            files.add(data)
    if len(files) == 1:
        return files.pop()
    if files:
        raise ExtractError('%d different files named %s' % (len(files), name.decode()))
    raise ExtractError('%s not found%s' % (name.decode(), ''.join('; ' + e for e in errors)))


def extract_dsp(d, out):
    start, end = find_partition(d, b'/mnt/EFS_RO')
    data = read_ffs3(d, start, end, b'dvd_dm642.bin')
    out.write_bytes(data)
    print('extracted %s (%d bytes, /mnt/EFS_RO at 0x%x-0x%x)' % (out, len(data), start, end))


def main(argv):
    if len(argv) not in (2, 3) or argv[1].startswith('-'):
        raise SystemExit(__doc__)
    fs0 = Path(argv[1])
    outdir = Path(argv[2]) if len(argv) == 3 else fs0.parent
    d = fs0.read_bytes()
    outdir.mkdir(parents=True, exist_ok=True)
    failed = False
    for name, get in (('HmiMain', extract_hmimain), ('dvd_dm642.bin', extract_dsp)):
        out = outdir / name
        if out.exists():
            print('%s: %s is already there, not overwritten' % (name, out), file=sys.stderr)
            failed = True
            continue
        try:
            get(d, out)
        except (ExtractError, struct.error) as e:
            print('%s: FAILED: %s' % (name, e), file=sys.stderr)
            failed = True
            continue
        data = out.read_bytes()
        print('  sha256 %s' % hashlib.sha256(data).hexdigest())
        if name == 'HmiMain':
            for s in sorted(set(re.findall(rb'CIC_L[0-9]_[\x20-\x7e]{4,80}', data)))[:3]:
                print('  %s' % s.decode())
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
