#!/usr/bin/env python3
"""Standalone SH4 little-endian ELF machine-code interpreter and verification
harness for the BMW CIC ChaCha20 & Poly1305 hand-written assembly kernels.

Directly loads and executes real QNX-assembled ELF32 SH little-endian `.o`
object files (`ap_chacha20_sh4.o`, `ap_poly1305_sh4.o`) with strict:
  - PIC / zero-relocation enforcement (fails loudly on .rela.text / .rel.text)
  - Exact Renesas SH-4 (SH7785) 16-bit instruction decoding & semantics
  - Strict alignment trapping (mov.l / mov.w), delay-slot legality checking,
    mul.l -> sts mach poison detection, and memory protection
  - Strict SH4 QNX ABI verification (r8..r14, r15, PR, stack guard zones)
  - Bit-for-bit verification against independent Python RFC 8439 ChaCha20,
    Poly1305, and ChaCha20-Poly1305 AEAD reference implementations
  - Dynamic instruction counting (instructions/64B metrics)

Zero third-party dependencies (pure Python 3 standard library).

Usage:
    python3 verify_sh4_chacha.py [--chacha PATH.o] [--poly PATH.o] [--self-test]
"""

from __future__ import annotations

import argparse
import os
import random
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

M32 = 0xFFFFFFFF
M64 = 0xFFFFFFFFFFFFFFFF
POLY1305_P = (1 << 130) - 5

DEFAULT_CHACHA_OBJ = "/tmp/ap_chacha20_sh4.o"
DEFAULT_POLY_OBJ = "/tmp/ap_poly1305_sh4.o"

# ELF32 constants
ELF_MAGIC = b"\x7fELF"
ELFCLASS32 = 1
ELFDATA2LSB = 1
EV_CURRENT = 1
ET_REL = 1
EM_SH = 42

SHT_PROGBITS = 1
SHT_SYMTAB = 2
SHT_STRTAB = 3
SHT_RELA = 4
SHT_NOBITS = 8
SHT_REL = 9

SHF_WRITE = 0x1
SHF_ALLOC = 0x2
SHF_EXECINSTR = 0x4

SHN_UNDEF = 0
SHN_LORESERVE = 0xFF00

STB_LOCAL = 0
STB_GLOBAL = 1
STB_WEAK = 2

# Simulated address space layout (widely separated regions with unmapped gaps)
CODE_BASE = 0x00100000
STACK_BASE = 0x08000000
STACK_SIZE = 0x00010000          # 64 KiB total stack region
STACK_INIT_SP = STACK_BASE + 0x0000F000  # 4 KiB guard above initial SP
STACK_BOTTOM_GUARD = 0x00001000  # 4 KiB guard at bottom of stack
DATA_BASE = 0x10000000
RETURN_SENTINEL = 0xFFFFFFFC

# Callee-saved register sentinels (r8..r14)
CALLEE_SAVED_SENTINELS = {
    8: 0xCAFE0008,
    9: 0xCAFE0009,
    10: 0xCAFE000A,
    11: 0xCAFE000B,
    12: 0xCAFE000C,
    13: 0xCAFE000D,
    14: 0xCAFE000E,
}


# ---------------------------------------------------------------------------
# Explicit Exception Hierarchy
# ---------------------------------------------------------------------------

class SH4Error(Exception):
    """Base error for SH4 ELF loader / emulator / verifier."""


class SH4ElfError(SH4Error):
    """Invalid ELF32 SH LE object file, relocation error, or missing symbol."""


class SH4UnknownOpcodeError(SH4Error):
    """Encountered an unknown or unsupported 16-bit SH4 opcode."""


class SH4AlignmentError(SH4Error):
    """Unaligned mov.l / mov.w or instruction fetch."""


class SH4MemoryFault(SH4Error):
    """Unmapped memory access, write to read-only section, or NX fetch."""


class SH4IllegalDelaySlotError(SH4Error):
    """Illegal instruction (branch/return/PC-relative load) in a delay slot."""


class SH4MachPoisonError(SH4Error):
    """Read of MACH after mul.l without an intervening 64-bit multiply/load."""


class SH4AbiError(SH4Error):
    """SH4 ABI violation (callee-saved reg, SP, or stack guard corruption)."""


class SH4StepLimitError(SH4Error):
    """Dynamic instruction count exceeded watchdog limit."""


# ---------------------------------------------------------------------------
# Bit / Signed Integer Helpers
# ---------------------------------------------------------------------------

def s8(v: int) -> int:
    v &= 0xFF
    return v - 0x100 if v & 0x80 else v


def s12(v: int) -> int:
    v &= 0xFFF
    return v - 0x1000 if v & 0x800 else v


def s16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def s32(v: int) -> int:
    v &= M32
    return v - 0x100000000 if v & 0x80000000 else v


def rol32(v: int, n: int) -> int:
    return ((v << n) | (v >> (32 - n))) & M32


def align_up(v: int, a: int) -> int:
    if a <= 1:
        return v
    return (v + a - 1) & ~(a - 1)


# ---------------------------------------------------------------------------
# ELF32 SH Little-Endian Loader
# ---------------------------------------------------------------------------

@dataclass
class ElfSection:
    index: int
    name: str
    sh_type: int
    sh_flags: int
    sh_offset: int
    sh_size: int
    sh_link: int
    sh_info: int
    sh_addralign: int
    sh_entsize: int
    vaddr: int = 0
    data: bytes = b""


@dataclass
class ElfSymbol:
    name: str
    addr: int
    size: int
    bind: int
    stype: int
    shndx: int
    sec_name: str


@dataclass
class LoadedElf:
    path: str
    sections: List[ElfSection]
    loaded_sections: List[ElfSection]
    symbols: Dict[str, ElfSymbol]
    addr_to_sym: List[Tuple[int, str]]

    def resolve(self, name: str) -> int:
        sym = self.symbols.get(name)
        if sym is None:
            avail = sorted(k for k, s in self.symbols.items() if s.bind != STB_LOCAL)
            raise SH4ElfError(
                f"{self.path}: symbol '{name}' not found "
                f"(available global symbols: {avail})"
            )
        return sym.addr

    def format_pc(self, pc: int) -> str:
        best_name = None
        best_off = None
        for addr, name in self.addr_to_sym:
            if addr <= pc:
                off = pc - addr
                if best_off is None or off < best_off:
                    best_off = off
                    best_name = name
        if best_name is not None:
            return f"0x{pc:08x} ({best_name}+0x{best_off:x})"
        return f"0x{pc:08x}"


def _read_cstr(blob: bytes, offset: int) -> str:
    if offset < 0 or offset >= len(blob):
        raise SH4ElfError(f"String table offset {offset} out of bounds (len={len(blob)})")
    end = blob.find(b"\x00", offset)
    if end == -1:
        end = len(blob)
    return blob[offset:end].decode("ascii", errors="replace")


def load_elf32_sh_le(
    raw: bytes,
    path: str = "<memory>",
    base_addr: int = CODE_BASE,
    reject_relocs: bool = True,
) -> LoadedElf:
    """Parse and load an ELF32 SH little-endian relocatable (.o) file."""
    if len(raw) < 52:
        raise SH4ElfError(f"{path}: file too small for ELF32 header ({len(raw)} bytes)")

    (
        e_ident,
        e_type,
        e_machine,
        e_version,
        _e_entry,
        _e_phoff,
        e_shoff,
        _e_flags,
        _e_ehsize,
        _e_phentsize,
        _e_phnum,
        e_shentsize,
        e_shnum,
        e_shstrndx,
    ) = struct.unpack_from("<16sHHIIIIIHHHHHH", raw, 0)

    if e_ident[:4] != ELF_MAGIC:
        raise SH4ElfError(f"{path}: bad ELF magic {e_ident[:4]!r}")
    if e_ident[4] != ELFCLASS32:
        raise SH4ElfError(f"{path}: expected ELFCLASS32 (1), got {e_ident[4]}")
    if e_ident[5] != ELFDATA2LSB:
        raise SH4ElfError(f"{path}: expected ELFDATA2LSB (1), got {e_ident[5]}")
    if e_ident[6] != EV_CURRENT or e_version != EV_CURRENT:
        raise SH4ElfError(f"{path}: unsupported ELF version ({e_ident[6]}, {e_version})")
    if e_type != ET_REL:
        raise SH4ElfError(f"{path}: expected ET_REL (1), got {e_type}")
    if e_machine != EM_SH:
        raise SH4ElfError(f"{path}: expected EM_SH (42), got {e_machine}")
    if e_shentsize != 40 or e_shnum == 0:
        raise SH4ElfError(
            f"{path}: invalid section header table (shentsize={e_shentsize}, shnum={e_shnum})"
        )
    if e_shoff + e_shnum * e_shentsize > len(raw):
        raise SH4ElfError(f"{path}: section header table truncated")
    if e_shstrndx >= e_shnum:
        raise SH4ElfError(f"{path}: invalid e_shstrndx={e_shstrndx} (shnum={e_shnum})")

    raw_secs = []
    for i in range(e_shnum):
        hdr = struct.unpack_from("<IIIIIIIIII", raw, e_shoff + i * e_shentsize)
        raw_secs.append(hdr)

    shstr_off = raw_secs[e_shstrndx][4]
    shstr_sz = raw_secs[e_shstrndx][5]
    if shstr_off + shstr_sz > len(raw):
        raise SH4ElfError(f"{path}: .shstrtab truncated")
    shstrtab = raw[shstr_off : shstr_off + shstr_sz]

    sections: List[ElfSection] = []
    for i, hdr in enumerate(raw_secs):
        (
            sh_name,
            sh_type,
            sh_flags,
            _sh_addr,
            sh_offset,
            sh_size,
            sh_link,
            sh_info,
            sh_addralign,
            sh_entsize,
        ) = hdr
        name = _read_cstr(shstrtab, sh_name)
        if sh_type != SHT_NOBITS and sh_size > 0:
            if sh_offset + sh_size > len(raw):
                raise SH4ElfError(
                    f"{path}: section '{name}' extends past EOF "
                    f"(off={sh_offset}, size={sh_size}, file={len(raw)})"
                )
            sec_data = raw[sh_offset : sh_offset + sh_size]
        elif sh_type == SHT_NOBITS:
            sec_data = bytes(sh_size)
        else:
            sec_data = b""
        sections.append(
            ElfSection(
                index=i,
                name=name,
                sh_type=sh_type,
                sh_flags=sh_flags,
                sh_offset=sh_offset,
                sh_size=sh_size,
                sh_link=sh_link,
                sh_info=sh_info,
                sh_addralign=sh_addralign,
                sh_entsize=sh_entsize,
                data=sec_data,
            )
        )

    # Parse symbol table first so relocation diagnostics can name symbols
    symtab_sec: Optional[ElfSection] = None
    for sec in sections:
        if sec.sh_type == SHT_SYMTAB:
            symtab_sec = sec
            break

    raw_sym_names: List[str] = []
    strtab_bytes = b""
    if symtab_sec is not None:
        if symtab_sec.sh_link >= len(sections):
            raise SH4ElfError(f"{path}: .symtab sh_link={symtab_sec.sh_link} out of range")
        strtab_bytes = sections[symtab_sec.sh_link].data
        entsize = symtab_sec.sh_entsize or 16
        if entsize != 16:
            raise SH4ElfError(f"{path}: unexpected symtab entsize={entsize}")
        for off in range(0, symtab_sec.sh_size, 16):
            st_name = struct.unpack_from("<I", symtab_sec.data, off)[0]
            raw_sym_names.append(_read_cstr(strtab_bytes, st_name))

    # Assign virtual addresses to SHF_ALLOC sections (.text, .rodata, .data, .bss)
    cur_addr = base_addr
    loaded_sections: List[ElfSection] = []
    loaded_indices = set()
    for sec in sections:
        if sec.sh_flags & SHF_ALLOC and sec.sh_size > 0:
            al = max(sec.sh_addralign, 16)
            cur_addr = align_up(cur_addr, al)
            sec.vaddr = cur_addr
            cur_addr += sec.sh_size
            # Leave at least 16 bytes unmapped guard gap between loaded sections
            cur_addr = align_up(cur_addr + 16, 16)
            loaded_sections.append(sec)
            loaded_indices.add(sec.index)

    if not any(s.name == ".text" or (s.sh_flags & SHF_EXECINSTR) for s in loaded_sections):
        raise SH4ElfError(f"{path}: no executable .text section found")

    # Strict PIC / zero-relocation check on .text / .rodata / any SHF_ALLOC section
    if reject_relocs:
        for sec in sections:
            if sec.sh_type not in (SHT_RELA, SHT_REL):
                continue
            target_is_text_or_alloc = (
                sec.name in (".rela.text", ".rel.text")
                or sec.name.startswith(".rela.text.")
                or sec.name.startswith(".rel.text.")
                or sec.sh_info in loaded_indices
            )
            if not target_is_text_or_alloc:
                continue
            entsize = sec.sh_entsize or (12 if sec.sh_type == SHT_RELA else 8)
            count = sec.sh_size // entsize if entsize else 0
            if count > 0:
                details = []
                for idx in range(count):
                    off = idx * entsize
                    if sec.sh_type == SHT_RELA:
                        r_offset, r_info, r_addend = struct.unpack_from("<IIi", sec.data, off)
                    else:
                        r_offset, r_info = struct.unpack_from("<II", sec.data, off)
                        r_addend = 0
                    r_sym = r_info >> 8
                    r_type = r_info & 0xFF
                    sname = raw_sym_names[r_sym] if r_sym < len(raw_sym_names) else f"sym#{r_sym}"
                    details.append(
                        f"  [{idx}] offset=0x{r_offset:x} type={r_type} sym='{sname}' addend={r_addend}"
                    )
                target_name = (
                    sections[sec.sh_info].name if sec.sh_info < len(sections) else f"sec#{sec.sh_info}"
                )
                raise SH4ElfError(
                    f"{path}: relocation section '{sec.name}' targeting '{target_name}' has "
                    f"{count} relocation(s) — SH4 crypto kernels must be 100% PIC with 0 relocations!\n"
                    + "\n".join(details)
                )

    # Resolve symbols
    symbols: Dict[str, ElfSymbol] = {}
    addr_to_sym: List[Tuple[int, str]] = []
    if symtab_sec is not None:
        for off in range(0, symtab_sec.sh_size, 16):
            st_name, st_value, st_size, st_info, _st_other, st_shndx = struct.unpack_from(
                "<IIIBBH", symtab_sec.data, off
            )
            if st_shndx == SHN_UNDEF or st_shndx >= SHN_LORESERVE:
                continue
            if st_shndx not in loaded_indices:
                continue
            name = _read_cstr(strtab_bytes, st_name)
            if not name:
                continue
            bind = st_info >> 4
            stype = st_info & 0xF
            target_sec = sections[st_shndx]
            vaddr = target_sec.vaddr + st_value
            sym = ElfSymbol(
                name=name,
                addr=vaddr,
                size=st_size,
                bind=bind,
                stype=stype,
                shndx=st_shndx,
                sec_name=target_sec.name,
            )
            existing = symbols.get(name)
            if existing is None or (existing.bind == STB_LOCAL and bind != STB_LOCAL):
                symbols[name] = sym
            if target_sec.sh_flags & SHF_EXECINSTR:
                addr_to_sym.append((vaddr, name))

    addr_to_sym.sort()
    return LoadedElf(
        path=path,
        sections=sections,
        loaded_sections=loaded_sections,
        symbols=symbols,
        addr_to_sym=addr_to_sym,
    )


def load_elf_file(path: str | Path, base_addr: int = CODE_BASE) -> LoadedElf:
    p = Path(path)
    if not p.is_file():
        raise SH4ElfError(f"Object file not found: {p}")
    return load_elf32_sh_le(p.read_bytes(), path=str(p), base_addr=base_addr, reject_relocs=True)


# ---------------------------------------------------------------------------
# Flat Segmented Memory Model with Protection & Alignment Checks
# ---------------------------------------------------------------------------

@dataclass
class MemRegion:
    base: int
    end: int
    data: bytearray
    writable: bool
    executable: bool
    name: str


class SH4Memory:
    """Segmented flat 32-bit little-endian memory with strict bounds,
    permissions (R/W/X), and natural alignment checks."""

    def __init__(self) -> None:
        self.regions: List[MemRegion] = []
        self._exec_regions: List[MemRegion] = []
        self._last_rw: Optional[MemRegion] = None
        self._last_exec: Optional[MemRegion] = None
        self._next_data_addr: int = DATA_BASE

    def map_region(
        self,
        base: int,
        data: bytes | bytearray,
        *,
        writable: bool,
        executable: bool,
        name: str,
    ) -> MemRegion:
        size = len(data)
        end = base + size
        for r in self.regions:
            if not (end <= r.base or base >= r.end):
                raise SH4MemoryFault(
                    f"Region '{name}' [0x{base:08x}, 0x{end:08x}) overlaps "
                    f"'{r.name}' [0x{r.base:08x}, 0x{r.end:08x})"
                )
        reg = MemRegion(
            base=base,
            end=end,
            data=bytearray(data),
            writable=writable,
            executable=executable,
            name=name,
        )
        self.regions.append(reg)
        if executable:
            self._exec_regions.append(reg)
        return reg

    def alloc_data(
        self,
        size: int,
        *,
        align: int = 16,
        fill: int = 0xCC,
        writable: bool = True,
        name: str = "buf",
    ) -> MemRegion:
        base = align_up(self._next_data_addr, align)
        reg = self.map_region(
            base,
            bytearray([fill]) * size,
            writable=writable,
            executable=False,
            name=name,
        )
        # Leave 4 KiB unmapped guard gap after every allocation
        self._next_data_addr = align_up(reg.end + 0x1000, 0x1000)
        return reg

    def reset_data_arena(self) -> None:
        """Drop all dynamic data allocations (DATA_BASE+) while keeping code/stack."""
        self.regions = [r for r in self.regions if r.base < DATA_BASE]
        self._last_rw = None
        self._next_data_addr = DATA_BASE

    def _find_rw(self, addr: int, size: int, pc: int) -> MemRegion:
        r = self._last_rw
        if r is not None and r.base <= addr and addr + size <= r.end:
            return r
        for r in self.regions:
            if r.base <= addr and addr + size <= r.end:
                self._last_rw = r
                return r
        raise SH4MemoryFault(
            f"Unmapped memory access at 0x{addr:08x} (size={size}) from PC=0x{pc:08x}"
        )

    def fetch16(self, pc: int) -> int:
        if pc & 1:
            raise SH4AlignmentError(f"Unaligned instruction fetch at PC=0x{pc:08x}")
        r = self._last_exec
        if r is not None and r.base <= pc and pc + 2 <= r.end:
            off = pc - r.base
            return r.data[off] | (r.data[off + 1] << 8)
        for r in self._exec_regions:
            if r.base <= pc and pc + 2 <= r.end:
                self._last_exec = r
                off = pc - r.base
                return r.data[off] | (r.data[off + 1] << 8)
        raise SH4MemoryFault(f"Instruction fetch from non-executable/unmapped PC=0x{pc:08x}")

    def read8(self, addr: int, pc: int) -> int:
        addr &= M32
        r = self._find_rw(addr, 1, pc)
        return r.data[addr - r.base]

    def read16(self, addr: int, pc: int) -> int:
        addr &= M32
        if addr & 1:
            raise SH4AlignmentError(
                f"Unaligned mov.w load at 0x{addr:08x} from PC=0x{pc:08x}"
            )
        r = self._find_rw(addr, 2, pc)
        off = addr - r.base
        return r.data[off] | (r.data[off + 1] << 8)

    def read32(self, addr: int, pc: int) -> int:
        addr &= M32
        if addr & 3:
            raise SH4AlignmentError(
                f"Unaligned mov.l load at 0x{addr:08x} from PC=0x{pc:08x}"
            )
        r = self._find_rw(addr, 4, pc)
        off = addr - r.base
        d = r.data
        return d[off] | (d[off + 1] << 8) | (d[off + 2] << 16) | (d[off + 3] << 24)

    def write8(self, addr: int, val: int, pc: int) -> None:
        addr &= M32
        r = self._find_rw(addr, 1, pc)
        if not r.writable:
            raise SH4MemoryFault(
                f"Write8 to read-only region '{r.name}' at 0x{addr:08x} from PC=0x{pc:08x}"
            )
        r.data[addr - r.base] = val & 0xFF

    def write16(self, addr: int, val: int, pc: int) -> None:
        addr &= M32
        if addr & 1:
            raise SH4AlignmentError(
                f"Unaligned mov.w store at 0x{addr:08x} from PC=0x{pc:08x}"
            )
        r = self._find_rw(addr, 2, pc)
        if not r.writable:
            raise SH4MemoryFault(
                f"Write16 to read-only region '{r.name}' at 0x{addr:08x} from PC=0x{pc:08x}"
            )
        off = addr - r.base
        r.data[off] = val & 0xFF
        r.data[off + 1] = (val >> 8) & 0xFF

    def write32(self, addr: int, val: int, pc: int) -> None:
        addr &= M32
        if addr & 3:
            raise SH4AlignmentError(
                f"Unaligned mov.l store at 0x{addr:08x} from PC=0x{pc:08x}"
            )
        r = self._find_rw(addr, 4, pc)
        if not r.writable:
            raise SH4MemoryFault(
                f"Write32 to read-only region '{r.name}' at 0x{addr:08x} from PC=0x{pc:08x}"
            )
        off = addr - r.base
        d = r.data
        d[off] = val & 0xFF
        d[off + 1] = (val >> 8) & 0xFF
        d[off + 2] = (val >> 16) & 0xFF
        d[off + 3] = (val >> 24) & 0xFF

    def read_bytes(self, addr: int, length: int) -> bytes:
        if length == 0:
            return b""
        r = self._find_rw(addr, length, 0)
        off = addr - r.base
        return bytes(r.data[off : off + length])

    def write_bytes(self, addr: int, data: bytes) -> None:
        if not data:
            return
        r = self._find_rw(addr, len(data), 0)
        off = addr - r.base
        r.data[off : off + len(data)] = data


# ---------------------------------------------------------------------------
# SH-4 Delay-Slot Legality Checker
# ---------------------------------------------------------------------------

def illegal_delay_slot_reason(op: int) -> Optional[str]:
    """Return a reason string if `op` is illegal in an SH-4 branch delay slot."""
    top = op >> 12
    if top == 0x9:
        return "mov.w @(disp,PC), Rn is illegal in a delay slot"
    if top == 0xD:
        return "mov.l @(disp,PC), Rn is illegal in a delay slot"
    if top == 0xA:
        return "bra is illegal in a delay slot"
    if top == 0xB:
        return "bsr is illegal in a delay slot"
    if top == 0x8:
        sub = (op >> 8) & 0xF
        if sub in (0x9, 0xB, 0xD, 0xF):
            names = {0x9: "bt", 0xB: "bf", 0xD: "bt/s", 0xF: "bf/s"}
            return f"{names[sub]} is illegal in a delay slot"
    if top == 0xC:
        sub = (op >> 8) & 0xF
        if sub == 0x7:
            return "mova @(disp,PC), R0 is illegal in a delay slot"
        if sub == 0x3:
            return "trapa is illegal in a delay slot"
    if top == 0x0:
        if op == 0x000B:
            return "rts is illegal in a delay slot"
        if op == 0x002B:
            return "rte is illegal in a delay slot"
        if op == 0x001B:
            return "sleep is illegal in a delay slot"
        low8 = op & 0xFF
        if low8 == 0x03:
            return "bsrf is illegal in a delay slot"
        if low8 == 0x23:
            return "braf is illegal in a delay slot"
    if top == 0x4:
        low8 = op & 0xFF
        if low8 == 0x0B:
            return "jsr is illegal in a delay slot"
        if low8 == 0x2B:
            return "jmp is illegal in a delay slot"
    return None


# ---------------------------------------------------------------------------
# SH-4 CPU Core Interpreter
# ---------------------------------------------------------------------------

@dataclass
class CallResult:
    r0: int
    instructions: int
    max_stack_used: int


class SH4CPU:
    """Exact Renesas SH-4 (SH7785) 16-bit integer/branch/multiply/shift CPU."""

    def __init__(self, elf: Optional[LoadedElf] = None) -> None:
        self.mem = SH4Memory()
        self.elf = elf
        self.regs: List[int] = [0] * 16
        self.pc: int = 0
        self.pr: int = 0
        self.mach: int = 0
        self.macl: int = 0
        self.gbr: int = 0
        self.t: int = 0
        self.q: int = 0
        self.m: int = 0
        self.s: int = 0
        self.mach_poison_pc: Optional[int] = None
        self.insn_count: int = 0
        self.min_sp: int = STACK_INIT_SP

        # Map stack region
        self.stack_region = self.mem.map_region(
            STACK_BASE,
            bytearray(STACK_SIZE),
            writable=True,
            executable=False,
            name="stack",
        )

        # Map ELF sections if provided
        if elf is not None:
            for sec in elf.loaded_sections:
                self.mem.map_region(
                    sec.vaddr,
                    sec.data,
                    writable=bool(sec.sh_flags & SHF_WRITE),
                    executable=bool(sec.sh_flags & SHF_EXECINSTR),
                    name=sec.name,
                )

    def _fmt_pc(self, pc: int) -> str:
        if self.elf is not None:
            return self.elf.format_pc(pc)
        return f"0x{pc:08x}"

    def _check_mach_read(self, pc: int) -> None:
        if self.mach_poison_pc is not None:
            raise SH4MachPoisonError(
                f"sts mach executed at {self._fmt_pc(pc)} after mul.l at "
                f"{self._fmt_pc(self.mach_poison_pc)} (mul.l only writes MACL; "
                f"use dmulu.l/dmuls.l if MACH is needed)"
            )

    def _exec_one(self, op: int, pc: int, in_delay_slot: bool) -> Optional[Tuple[int, bool]]:
        """Execute one 16-bit SH-4 instruction at `pc`.

        Returns:
          - None: sequential fall-through to pc + 2
          - (target_pc, False): immediate branch (bt/bf taken)
          - (target_pc, True): delayed branch (execute delay slot at pc + 2, then jump to target_pc)
        """
        regs = self.regs
        mem = self.mem
        top = op >> 12

        # Hot paths first: 0x3 (add/sub/cmp/dmul), 0x2 (mov/and/xor/or/tst/xtrct),
        # 0x6 (mov/swap/ext/neg/not), 0x4 (shifts/rotates/dt/sts.l/lds.l/jmp/jsr),
        # 0x5 / 0x1 (mov.l disp), 0x7 (add #imm), 0xE (mov #imm).
        if top == 0x3:
            n = (op >> 8) & 0xF
            m = (op >> 4) & 0xF
            sub = op & 0xF
            if sub == 0xC:  # add Rm, Rn
                regs[n] = (regs[n] + regs[m]) & M32
            elif sub == 0xE:  # addc Rm, Rn
                res = regs[n] + regs[m] + self.t
                regs[n] = res & M32
                self.t = 1 if res > M32 else 0
            elif sub == 0x8:  # sub Rm, Rn
                regs[n] = (regs[n] - regs[m]) & M32
            elif sub == 0xA:  # subc Rm, Rn
                diff = regs[n] - regs[m] - self.t
                regs[n] = diff & M32
                self.t = 1 if diff < 0 else 0
            elif sub == 0x5:  # dmulu.l Rm, Rn
                prod = regs[n] * regs[m]
                self.mach = (prod >> 32) & M32
                self.macl = prod & M32
                self.mach_poison_pc = None
            elif sub == 0xD:  # dmuls.l Rm, Rn
                prod = (s32(regs[n]) * s32(regs[m])) & M64
                self.mach = (prod >> 32) & M32
                self.macl = prod & M32
                self.mach_poison_pc = None
            elif sub == 0x0:  # cmp/eq Rm, Rn
                self.t = 1 if regs[n] == regs[m] else 0
            elif sub == 0x2:  # cmp/hs Rm, Rn (unsigned >=)
                self.t = 1 if regs[n] >= regs[m] else 0
            elif sub == 0x3:  # cmp/ge Rm, Rn (signed >=)
                self.t = 1 if s32(regs[n]) >= s32(regs[m]) else 0
            elif sub == 0x6:  # cmp/hi Rm, Rn (unsigned >)
                self.t = 1 if regs[n] > regs[m] else 0
            elif sub == 0x7:  # cmp/gt Rm, Rn (signed >)
                self.t = 1 if s32(regs[n]) > s32(regs[m]) else 0
            elif sub == 0xF:  # addv Rm, Rn
                s = s32(regs[n]) + s32(regs[m])
                self.t = 1 if (s < -0x80000000 or s > 0x7FFFFFFF) else 0
                regs[n] = (regs[n] + regs[m]) & M32
            elif sub == 0xB:  # subv Rm, Rn
                d = s32(regs[n]) - s32(regs[m])
                self.t = 1 if (d < -0x80000000 or d > 0x7FFFFFFF) else 0
                regs[n] = (regs[n] - regs[m]) & M32
            elif sub == 0x4:  # div1 Rm, Rn
                old_q = self.q
                rn = regs[n]
                rm = regs[m]
                self.q = (rn >> 31) & 1
                rn = ((rn << 1) | self.t) & M32
                tmp0 = rn
                if old_q == self.m:
                    rn = (rn - rm) & M32
                    tmp1 = 1 if rn > tmp0 else 0
                    if self.m == 0:
                        self.q = self.q ^ tmp1
                    else:
                        self.q = self.q ^ (1 - tmp1)
                else:
                    rn = (rn + rm) & M32
                    tmp1 = 1 if rn < tmp0 else 0
                    if self.m == 0:
                        self.q = self.q ^ (1 - tmp1)
                    else:
                        self.q = self.q ^ tmp1
                regs[n] = rn
                self.t = 1 - (self.q ^ self.m)
            else:
                raise SH4UnknownOpcodeError(
                    f"Unknown SH4 opcode 0x{op:04x} at {self._fmt_pc(pc)}"
                )
            return None

        if top == 0x2:
            n = (op >> 8) & 0xF
            m = (op >> 4) & 0xF
            sub = op & 0xF
            if sub == 0xA:  # xor Rm, Rn
                regs[n] ^= regs[m]
            elif sub == 0x9:  # and Rm, Rn
                regs[n] &= regs[m]
            elif sub == 0xB:  # or Rm, Rn
                regs[n] |= regs[m]
            elif sub == 0x2:  # mov.l Rm, @Rn
                mem.write32(regs[n], regs[m], pc)
            elif sub == 0x0:  # mov.b Rm, @Rn
                mem.write8(regs[n], regs[m], pc)
            elif sub == 0x1:  # mov.w Rm, @Rn
                mem.write16(regs[n], regs[m], pc)
            elif sub == 0x6:  # mov.l Rm, @-Rn
                addr = (regs[n] - 4) & M32
                regs[n] = addr
                mem.write32(addr, regs[m], pc)
                if n == 15 and addr < self.min_sp:
                    self.min_sp = addr
            elif sub == 0x4:  # mov.b Rm, @-Rn
                addr = (regs[n] - 1) & M32
                regs[n] = addr
                mem.write8(addr, regs[m], pc)
                if n == 15 and addr < self.min_sp:
                    self.min_sp = addr
            elif sub == 0x5:  # mov.w Rm, @-Rn
                addr = (regs[n] - 2) & M32
                regs[n] = addr
                mem.write16(addr, regs[m], pc)
                if n == 15 and addr < self.min_sp:
                    self.min_sp = addr
            elif sub == 0x8:  # tst Rm, Rn
                self.t = 1 if (regs[n] & regs[m]) == 0 else 0
            elif sub == 0xD:  # xtrct Rm, Rn
                regs[n] = ((regs[m] & 0xFFFF) << 16) | ((regs[n] >> 16) & 0xFFFF)
            elif sub == 0xC:  # cmp/str Rm, Rn
                tmp = regs[n] ^ regs[m]
                self.t = (
                    1
                    if (
                        (tmp & 0xFF) == 0
                        or (tmp & 0xFF00) == 0
                        or (tmp & 0xFF0000) == 0
                        or (tmp & 0xFF000000) == 0
                    )
                    else 0
                )
            elif sub == 0xE:  # mulu.w Rm, Rn
                self.macl = ((regs[n] & 0xFFFF) * (regs[m] & 0xFFFF)) & M32
            elif sub == 0xF:  # muls.w Rm, Rn
                self.macl = (s16(regs[n] & 0xFFFF) * s16(regs[m] & 0xFFFF)) & M32
            elif sub == 0x7:  # div0s Rm, Rn
                self.q = (regs[n] >> 31) & 1
                self.m = (regs[m] >> 31) & 1
                self.t = self.q ^ self.m
            else:
                raise SH4UnknownOpcodeError(
                    f"Unknown SH4 opcode 0x{op:04x} at {self._fmt_pc(pc)}"
                )
            return None

        if top == 0x6:
            n = (op >> 8) & 0xF
            m = (op >> 4) & 0xF
            sub = op & 0xF
            if sub == 0x3:  # mov Rm, Rn
                regs[n] = regs[m]
            elif sub == 0x2:  # mov.l @Rm, Rn
                regs[n] = mem.read32(regs[m], pc)
            elif sub == 0x6:  # mov.l @Rm+, Rn
                val = mem.read32(regs[m], pc)
                regs[m] = (regs[m] + 4) & M32
                regs[n] = val
            elif sub == 0x0:  # mov.b @Rm, Rn (sign-extend!)
                regs[n] = s8(mem.read8(regs[m], pc)) & M32
            elif sub == 0x4:  # mov.b @Rm+, Rn (sign-extend!)
                val = s8(mem.read8(regs[m], pc)) & M32
                regs[m] = (regs[m] + 1) & M32
                regs[n] = val
            elif sub == 0x1:  # mov.w @Rm, Rn (sign-extend!)
                regs[n] = s16(mem.read16(regs[m], pc)) & M32
            elif sub == 0x5:  # mov.w @Rm+, Rn (sign-extend!)
                val = s16(mem.read16(regs[m], pc)) & M32
                regs[m] = (regs[m] + 2) & M32
                regs[n] = val
            elif sub == 0x9:  # swap.w Rm, Rn
                v = regs[m]
                regs[n] = ((v & 0xFFFF) << 16) | ((v >> 16) & 0xFFFF)
            elif sub == 0x8:  # swap.b Rm, Rn
                v = regs[m]
                regs[n] = (v & 0xFFFF0000) | ((v & 0xFF) << 8) | ((v >> 8) & 0xFF)
            elif sub == 0xC:  # extu.b Rm, Rn
                regs[n] = regs[m] & 0xFF
            elif sub == 0xD:  # extu.w Rm, Rn
                regs[n] = regs[m] & 0xFFFF
            elif sub == 0xE:  # exts.b Rm, Rn
                regs[n] = s8(regs[m] & 0xFF) & M32
            elif sub == 0xF:  # exts.w Rm, Rn
                regs[n] = s16(regs[m] & 0xFFFF) & M32
            elif sub == 0x7:  # not Rm, Rn
                regs[n] = (~regs[m]) & M32
            elif sub == 0xB:  # neg Rm, Rn
                regs[n] = (-regs[m]) & M32
            elif sub == 0xA:  # negc Rm, Rn
                diff = -regs[m] - self.t
                regs[n] = diff & M32
                self.t = 1 if diff < 0 else 0
            return None

        if top == 0x4:
            n = (op >> 8) & 0xF
            low4 = op & 0xF
            if low4 == 0xD:  # shld Rm, Rn
                m = (op >> 4) & 0xF
                sh = regs[m]
                if (sh & 0x80000000) == 0:
                    regs[n] = (regs[n] << (sh & 31)) & M32
                elif (sh & 31) == 0:
                    regs[n] = 0
                else:
                    regs[n] = regs[n] >> (32 - (sh & 31))
                return None
            if low4 == 0xC:  # shad Rm, Rn
                m = (op >> 4) & 0xF
                sh = regs[m]
                if (sh & 0x80000000) == 0:
                    regs[n] = (regs[n] << (sh & 31)) & M32
                elif (sh & 31) == 0:
                    regs[n] = M32 if (regs[n] & 0x80000000) else 0
                else:
                    regs[n] = (s32(regs[n]) >> (32 - (sh & 31))) & M32
                return None

            low8 = op & 0xFF
            if low8 == 0x05:  # rotr Rn
                v = regs[n]
                self.t = v & 1
                regs[n] = (v >> 1) | (self.t << 31)
            elif low8 == 0x04:  # rotl Rn
                v = regs[n]
                self.t = (v >> 31) & 1
                regs[n] = ((v << 1) & M32) | self.t
            elif low8 == 0x24:  # rotcl Rn
                v = regs[n]
                new_t = (v >> 31) & 1
                regs[n] = ((v << 1) & M32) | self.t
                self.t = new_t
            elif low8 == 0x25:  # rotcr Rn
                v = regs[n]
                new_t = v & 1
                regs[n] = (v >> 1) | (self.t << 31)
                self.t = new_t
            elif low8 == 0x10:  # dt Rn
                v = (regs[n] - 1) & M32
                regs[n] = v
                self.t = 1 if v == 0 else 0
            elif low8 == 0x00 or low8 == 0x20:  # shll / shal Rn
                v = regs[n]
                self.t = (v >> 31) & 1
                regs[n] = (v << 1) & M32
            elif low8 == 0x01:  # shlr Rn
                v = regs[n]
                self.t = v & 1
                regs[n] = v >> 1
            elif low8 == 0x21:  # shar Rn
                v = regs[n]
                self.t = v & 1
                regs[n] = (v >> 1) | (v & 0x80000000)
            elif low8 == 0x08:  # shll2 Rn
                regs[n] = (regs[n] << 2) & M32
            elif low8 == 0x09:  # shlr2 Rn
                regs[n] = regs[n] >> 2
            elif low8 == 0x18:  # shll8 Rn
                regs[n] = (regs[n] << 8) & M32
            elif low8 == 0x19:  # shlr8 Rn
                regs[n] = regs[n] >> 8
            elif low8 == 0x28:  # shll16 Rn
                regs[n] = (regs[n] << 16) & M32
            elif low8 == 0x29:  # shlr16 Rn
                regs[n] = regs[n] >> 16
            elif low8 == 0x11:  # cmp/pz Rn
                self.t = 1 if s32(regs[n]) >= 0 else 0
            elif low8 == 0x15:  # cmp/pl Rn
                self.t = 1 if s32(regs[n]) > 0 else 0
            elif low8 == 0x02:  # sts.l MACH, @-Rn
                self._check_mach_read(pc)
                addr = (regs[n] - 4) & M32
                regs[n] = addr
                mem.write32(addr, self.mach, pc)
                if n == 15 and addr < self.min_sp:
                    self.min_sp = addr
            elif low8 == 0x12:  # sts.l MACL, @-Rn
                addr = (regs[n] - 4) & M32
                regs[n] = addr
                mem.write32(addr, self.macl, pc)
                if n == 15 and addr < self.min_sp:
                    self.min_sp = addr
            elif low8 == 0x22:  # sts.l PR, @-Rn
                addr = (regs[n] - 4) & M32
                regs[n] = addr
                mem.write32(addr, self.pr, pc)
                if n == 15 and addr < self.min_sp:
                    self.min_sp = addr
            elif low8 == 0x06:  # lds.l @Rm+, MACH
                self.mach = mem.read32(regs[n], pc)
                regs[n] = (regs[n] + 4) & M32
                self.mach_poison_pc = None
            elif low8 == 0x16:  # lds.l @Rm+, MACL
                self.macl = mem.read32(regs[n], pc)
                regs[n] = (regs[n] + 4) & M32
            elif low8 == 0x26:  # lds.l @Rm+, PR
                self.pr = mem.read32(regs[n], pc)
                regs[n] = (regs[n] + 4) & M32
            elif low8 == 0x0A:  # lds Rm, MACH
                self.mach = regs[n]
                self.mach_poison_pc = None
            elif low8 == 0x1A:  # lds Rm, MACL
                self.macl = regs[n]
            elif low8 == 0x2A:  # lds Rm, PR
                self.pr = regs[n]
            elif low8 == 0x2B:  # jmp @Rm
                return (regs[n], True)
            elif low8 == 0x0B:  # jsr @Rm
                target = regs[n]
                self.pr = (pc + 4) & M32
                return (target, True)
            elif low8 == 0x1B:  # tas.b @Rn
                val = mem.read8(regs[n], pc)
                self.t = 1 if val == 0 else 0
                mem.write8(regs[n], val | 0x80, pc)
            else:
                raise SH4UnknownOpcodeError(
                    f"Unknown SH4 opcode 0x{op:04x} at {self._fmt_pc(pc)}"
                )
            return None

        if top == 0x5:  # mov.l @(disp*4, Rm), Rn
            n = (op >> 8) & 0xF
            m = (op >> 4) & 0xF
            d4 = op & 0xF
            regs[n] = mem.read32((regs[m] + (d4 << 2)) & M32, pc)
            return None

        if top == 0x1:  # mov.l Rm, @(disp*4, Rn)
            n = (op >> 8) & 0xF
            m = (op >> 4) & 0xF
            d4 = op & 0xF
            mem.write32((regs[n] + (d4 << 2)) & M32, regs[m], pc)
            return None

        if top == 0x7:  # add #imm, Rn
            n = (op >> 8) & 0xF
            regs[n] = (regs[n] + s8(op & 0xFF)) & M32
            if n == 15 and regs[15] < self.min_sp:
                self.min_sp = regs[15]
            return None

        if top == 0xE:  # mov #imm, Rn
            n = (op >> 8) & 0xF
            regs[n] = s8(op & 0xFF) & M32
            return None

        if top == 0x0:
            low4 = op & 0xF
            if low4 == 0xA:
                n = (op >> 8) & 0xF
                m = (op >> 4) & 0xF
                if m == 0x0:  # sts MACH, Rn
                    self._check_mach_read(pc)
                    regs[n] = self.mach
                elif m == 0x1:  # sts MACL, Rn
                    regs[n] = self.macl
                elif m == 0x2:  # sts PR, Rn
                    regs[n] = self.pr
                else:
                    raise SH4UnknownOpcodeError(
                        f"Unknown SH4 opcode 0x{op:04x} at {self._fmt_pc(pc)}"
                    )
                return None
            if op == 0x0009:  # nop
                return None
            if op == 0x000B:  # rts
                return (self.pr, True)
            if op == 0x0008:  # clrt
                self.t = 0
                return None
            if op == 0x0018:  # sett
                self.t = 1
                return None
            if op == 0x0028:  # clrmac
                self.mach = 0
                self.macl = 0
                self.mach_poison_pc = None
                return None
            if op == 0x0019:  # div0u
                self.m = 0
                self.q = 0
                self.t = 0
                return None
            if op == 0x0048:  # clrs
                self.s = 0
                return None
            if op == 0x0058:  # sets
                self.s = 1
                return None

            n = (op >> 8) & 0xF
            m = (op >> 4) & 0xF
            if low4 == 0x7:  # mul.l Rm, Rn
                self.macl = (regs[n] * regs[m]) & M32
                self.mach = 0xDEAD0000 | (pc & 0xFFFF)
                self.mach_poison_pc = pc
                return None
            if low4 == 0x9 and m == 0x2:  # movt Rn
                regs[n] = self.t
                return None
            if low4 == 0x4:  # mov.b Rm, @(R0, Rn)
                mem.write8((regs[0] + regs[n]) & M32, regs[m], pc)
                return None
            if low4 == 0x5:  # mov.w Rm, @(R0, Rn)
                mem.write16((regs[0] + regs[n]) & M32, regs[m], pc)
                return None
            if low4 == 0x6:  # mov.l Rm, @(R0, Rn)
                mem.write32((regs[0] + regs[n]) & M32, regs[m], pc)
                return None
            if low4 == 0xC:  # mov.b @(R0, Rm), Rn
                regs[n] = s8(mem.read8((regs[0] + regs[m]) & M32, pc)) & M32
                return None
            if low4 == 0xD:  # mov.w @(R0, Rm), Rn
                regs[n] = s16(mem.read16((regs[0] + regs[m]) & M32, pc)) & M32
                return None
            if low4 == 0xE:  # mov.l @(R0, Rm), Rn
                regs[n] = mem.read32((regs[0] + regs[m]) & M32, pc)
                return None
            if low4 == 0x3:
                if m == 0x0:  # bsrf Rm
                    target = (pc + 4 + regs[n]) & M32
                    self.pr = (pc + 4) & M32
                    return (target, True)
                if m == 0x2:  # braf Rm
                    return ((pc + 4 + regs[n]) & M32, True)
                if m == 0x8:  # pref @Rn (cache prefetch hint, architectural no-op)
                    return None
                if m == 0xC:  # movca.l R0, @Rn (cache-allocate aligned store)
                    mem.write32(regs[n], regs[0], pc)
                    return None
            if low4 == 0x2 and m == 0x1:  # stc GBR, Rn
                regs[n] = self.gbr
                return None
            raise SH4UnknownOpcodeError(
                f"Unknown SH4 opcode 0x{op:04x} at {self._fmt_pc(pc)}"
            )

        if top == 0x8:
            sub = (op >> 8) & 0xF
            if sub == 0xD:  # bt/s disp
                # Always validate delay-slot legality even when not taken
                slot_op = mem.fetch16((pc + 2) & M32)
                reason = illegal_delay_slot_reason(slot_op)
                if reason is not None:
                    raise SH4IllegalDelaySlotError(
                        f"Illegal delay slot after bt/s at {self._fmt_pc(pc)}: "
                        f"slot PC={self._fmt_pc((pc + 2) & M32)} op=0x{slot_op:04x}: {reason}"
                    )
                if self.t:
                    return ((pc + 4 + s8(op & 0xFF) * 2) & M32, True)
                return None
            if sub == 0xF:  # bf/s disp
                slot_op = mem.fetch16((pc + 2) & M32)
                reason = illegal_delay_slot_reason(slot_op)
                if reason is not None:
                    raise SH4IllegalDelaySlotError(
                        f"Illegal delay slot after bf/s at {self._fmt_pc(pc)}: "
                        f"slot PC={self._fmt_pc((pc + 2) & M32)} op=0x{slot_op:04x}: {reason}"
                    )
                if not self.t:
                    return ((pc + 4 + s8(op & 0xFF) * 2) & M32, True)
                return None
            if sub == 0x9:  # bt disp (non-delayed)
                if self.t:
                    return ((pc + 4 + s8(op & 0xFF) * 2) & M32, False)
                return None
            if sub == 0xB:  # bf disp (non-delayed)
                if not self.t:
                    return ((pc + 4 + s8(op & 0xFF) * 2) & M32, False)
                return None
            if sub == 0x8:  # cmp/eq #imm, R0 (sign-extended imm)
                self.t = 1 if regs[0] == (s8(op & 0xFF) & M32) else 0
                return None
            if sub == 0x0:  # mov.b R0, @(disp, Rn)
                n = (op >> 4) & 0xF
                d4 = op & 0xF
                mem.write8((regs[n] + d4) & M32, regs[0], pc)
                return None
            if sub == 0x1:  # mov.w R0, @(disp*2, Rn)
                n = (op >> 4) & 0xF
                d4 = op & 0xF
                mem.write16((regs[n] + (d4 << 1)) & M32, regs[0], pc)
                return None
            if sub == 0x4:  # mov.b @(disp, Rm), R0 (sign-extend!)
                m = (op >> 4) & 0xF
                d4 = op & 0xF
                regs[0] = s8(mem.read8((regs[m] + d4) & M32, pc)) & M32
                return None
            if sub == 0x5:  # mov.w @(disp*2, Rm), R0 (sign-extend!)
                m = (op >> 4) & 0xF
                d4 = op & 0xF
                regs[0] = s16(mem.read16((regs[m] + (d4 << 1)) & M32, pc)) & M32
                return None
            raise SH4UnknownOpcodeError(
                f"Unknown SH4 opcode 0x{op:04x} at {self._fmt_pc(pc)}"
            )

        if top == 0xD:  # mov.l @(disp*4, PC), Rn
            if in_delay_slot:
                raise SH4IllegalDelaySlotError(
                    f"mov.l @(disp,PC) in delay slot at {self._fmt_pc(pc)} (op=0x{op:04x})"
                )
            n = (op >> 8) & 0xF
            d8 = op & 0xFF
            addr = ((pc & ~3) + 4 + (d8 << 2)) & M32
            regs[n] = mem.read32(addr, pc)
            return None

        if top == 0x9:  # mov.w @(disp*2, PC), Rn (sign-extend!)
            if in_delay_slot:
                raise SH4IllegalDelaySlotError(
                    f"mov.w @(disp,PC) in delay slot at {self._fmt_pc(pc)} (op=0x{op:04x})"
                )
            n = (op >> 8) & 0xF
            d8 = op & 0xFF
            addr = (pc + 4 + (d8 << 1)) & M32
            regs[n] = s16(mem.read16(addr, pc)) & M32
            return None

        if top == 0xA:  # bra disp (delayed)
            return ((pc + 4 + s12(op & 0xFFF) * 2) & M32, True)

        if top == 0xB:  # bsr disp (delayed)
            self.pr = (pc + 4) & M32
            return ((pc + 4 + s12(op & 0xFFF) * 2) & M32, True)

        if top == 0xC:
            sub = (op >> 8) & 0xF
            d8 = op & 0xFF
            if sub == 0x7:  # mova @(disp*4, PC), R0
                if in_delay_slot:
                    raise SH4IllegalDelaySlotError(
                        f"mova @(disp,PC) in delay slot at {self._fmt_pc(pc)} (op=0x{op:04x})"
                    )
                regs[0] = ((pc & ~3) + 4 + (d8 << 2)) & M32
                return None
            if sub == 0x8:  # tst #imm, R0 (zero-extended)
                self.t = 1 if (regs[0] & d8) == 0 else 0
                return None
            if sub == 0x9:  # and #imm, R0 (zero-extended)
                regs[0] &= d8
                return None
            if sub == 0xA:  # xor #imm, R0 (zero-extended)
                regs[0] ^= d8
                return None
            if sub == 0xB:  # or #imm, R0 (zero-extended)
                regs[0] |= d8
                return None
            if sub == 0x0:  # mov.b R0, @(disp, GBR)
                mem.write8((self.gbr + d8) & M32, regs[0], pc)
                return None
            if sub == 0x1:  # mov.w R0, @(disp*2, GBR)
                mem.write16((self.gbr + (d8 << 1)) & M32, regs[0], pc)
                return None
            if sub == 0x2:  # mov.l R0, @(disp*4, GBR)
                mem.write32((self.gbr + (d8 << 2)) & M32, regs[0], pc)
                return None
            if sub == 0x4:  # mov.b @(disp, GBR), R0
                regs[0] = s8(mem.read8((self.gbr + d8) & M32, pc)) & M32
                return None
            if sub == 0x5:  # mov.w @(disp*2, GBR), R0
                regs[0] = s16(mem.read16((self.gbr + (d8 << 1)) & M32, pc)) & M32
                return None
            if sub == 0x6:  # mov.l @(disp*4, GBR), R0
                regs[0] = mem.read32((self.gbr + (d8 << 2)) & M32, pc)
                return None
            raise SH4UnknownOpcodeError(
                f"Unknown SH4 opcode 0x{op:04x} at {self._fmt_pc(pc)}"
            )

        raise SH4UnknownOpcodeError(
            f"Unknown SH4 opcode 0x{op:04x} at {self._fmt_pc(pc)}"
        )

    def call(
        self,
        entry_pc: int,
        args: Sequence[int] = (),
        *,
        init_t: int = 0,
        max_steps: int = 5_000_000,
    ) -> CallResult:
        """Invoke an SH4 function using the QNX 32-bit LE ABI with strict checks."""
        if len(args) > 4:
            raise ValueError("SH4 leaf harness supports up to 4 register args (r4..r7)")

        # Initialize registers with poison / sentinel values
        for i in range(4):
            self.regs[i] = 0xC0000000 | i
        for i in range(4):
            self.regs[4 + i] = (args[i] & M32) if i < len(args) else (0xC0000004 | i)
        for reg_idx, sentinel in CALLEE_SAVED_SENTINELS.items():
            self.regs[reg_idx] = sentinel
        self.regs[15] = STACK_INIT_SP
        self.pr = RETURN_SENTINEL
        self.mach = 0xBADC0DE1
        self.macl = 0xBADC0DE2
        self.gbr = 0
        self.t = 1 if init_t else 0
        self.q = 0
        self.m = 0
        self.s = 0
        self.mach_poison_pc = None
        self.min_sp = STACK_INIT_SP
        self.insn_count = 0

        # Prepare stack memory: deterministic guards at bottom and above SP,
        # non-zero poison in the usable stack area below SP.
        sdata = self.stack_region.data
        sp_off = STACK_INIT_SP - STACK_BASE
        sdata[0:STACK_BOTTOM_GUARD] = b"\xA5" * STACK_BOTTOM_GUARD
        sdata[STACK_BOTTOM_GUARD:sp_off] = b"\x5A" * (sp_off - STACK_BOTTOM_GUARD)
        sdata[sp_off:STACK_SIZE] = b"\xA5" * (STACK_SIZE - sp_off)

        pc = entry_pc & M32
        mem = self.mem
        exec_one = self._exec_one
        steps = 0

        while pc != RETURN_SENTINEL:
            if steps >= max_steps:
                raise SH4StepLimitError(
                    f"Exceeded {max_steps} instructions at {self._fmt_pc(pc)} (infinite loop?)"
                )
            op = mem.fetch16(pc)
            steps += 1
            branch = exec_one(op, pc, False)
            if branch is None:
                pc = (pc + 2) & M32
            else:
                target, delayed = branch
                if not delayed:
                    pc = target
                else:
                    slot_pc = (pc + 2) & M32
                    slot_op = mem.fetch16(slot_pc)
                    reason = illegal_delay_slot_reason(slot_op)
                    if reason is not None:
                        raise SH4IllegalDelaySlotError(
                            f"Illegal delay slot after branch at {self._fmt_pc(pc)} "
                            f"(op=0x{op:04x}): slot {self._fmt_pc(slot_pc)} "
                            f"op=0x{slot_op:04x}: {reason}"
                        )
                    steps += 1
                    slot_branch = exec_one(slot_op, slot_pc, True)
                    if slot_branch is not None:
                        raise SH4IllegalDelaySlotError(
                            f"Branch executed inside delay slot at {self._fmt_pc(slot_pc)}"
                        )
                    pc = target

        self.insn_count = steps

        # Strict ABI post-call verification
        for reg_idx, sentinel in CALLEE_SAVED_SENTINELS.items():
            if self.regs[reg_idx] != sentinel:
                raise SH4AbiError(
                    f"Callee-saved register r{reg_idx} clobbered by {self._fmt_pc(entry_pc)}: "
                    f"expected 0x{sentinel:08x}, got 0x{self.regs[reg_idx]:08x}"
                )
        if self.regs[15] != STACK_INIT_SP:
            raise SH4AbiError(
                f"Stack pointer r15 not restored by {self._fmt_pc(entry_pc)}: "
                f"expected 0x{STACK_INIT_SP:08x}, got 0x{self.regs[15]:08x}"
            )
        if any(b != 0xA5 for b in sdata[sp_off:STACK_SIZE]):
            raise SH4AbiError(
                f"Stack guard ABOVE entry SP (caller frame) corrupted by {self._fmt_pc(entry_pc)}!"
            )
        if any(b != 0xA5 for b in sdata[0:STACK_BOTTOM_GUARD]):
            raise SH4AbiError(
                f"Stack overflow guard at bottom of stack corrupted by {self._fmt_pc(entry_pc)}!"
            )

        return CallResult(
            r0=self.regs[0],
            instructions=steps,
            max_stack_used=STACK_INIT_SP - self.min_sp,
        )


# ---------------------------------------------------------------------------
# Independent Pure-Python RFC 8439 Reference Implementations
# ---------------------------------------------------------------------------

CHACHA_CONSTANTS = (0x61707865, 0x3320646E, 0x79622D32, 0x6B206574)


def ref_chacha20_block(state: Sequence[int]) -> List[int]:
    """RFC 8439 Section 2.3 ChaCha20 block function: 16 u32 in -> 16 u32 out."""
    assert len(state) == 16
    x = [w & M32 for w in state]
    for _ in range(10):
        for a, b, c, d in (
            (0, 4, 8, 12),
            (1, 5, 9, 13),
            (2, 6, 10, 14),
            (3, 7, 11, 15),
            (0, 5, 10, 15),
            (1, 6, 11, 12),
            (2, 7, 8, 13),
            (3, 4, 9, 14),
        ):
            x[a] = (x[a] + x[b]) & M32
            x[d] = rol32(x[d] ^ x[a], 16)
            x[c] = (x[c] + x[d]) & M32
            x[b] = rol32(x[b] ^ x[c], 12)
            x[a] = (x[a] + x[b]) & M32
            x[d] = rol32(x[d] ^ x[a], 8)
            x[c] = (x[c] + x[d]) & M32
            x[b] = rol32(x[b] ^ x[c], 7)
    return [(x[i] + (state[i] & M32)) & M32 for i in range(16)]


def ref_chacha20_state(key: bytes, counter: int, nonce: bytes) -> List[int]:
    assert len(key) == 32 and len(nonce) == 12
    k = list(struct.unpack("<8I", key))
    n = list(struct.unpack("<3I", nonce))
    return list(CHACHA_CONSTANTS) + k + [counter & M32] + n


def ref_chacha20_xor(key: bytes, counter: int, nonce: bytes, data: bytes) -> bytes:
    """RFC 8439 Section 2.4 IETF ChaCha20 XOR (arbitrary byte length)."""
    state = ref_chacha20_state(key, counter, nonce)
    out = bytearray(len(data))
    off = 0
    while off < len(data):
        ks = struct.pack("<16I", *ref_chacha20_block(state))
        state[12] = (state[12] + 1) & M32
        chunk = min(64, len(data) - off)
        for i in range(chunk):
            out[off + i] = data[off + i] ^ ks[i]
        off += chunk
    return bytes(out)


def ref_chacha20_xor_blocks(data: bytes, state: List[int], nblocks: int) -> Tuple[bytes, List[int]]:
    """Matches ap_chacha20_xor_blocks_sh4 exact semantics."""
    assert len(data) == nblocks * 64
    st = [w & M32 for w in state]
    out = bytearray(len(data))
    for b in range(nblocks):
        ks = struct.pack("<16I", *ref_chacha20_block(st))
        st[12] = (st[12] + 1) & M32
        base = b * 64
        for i in range(64):
            out[base + i] = data[base + i] ^ ks[i]
    return bytes(out), st


def ref_poly1305_init_r(key_r16: bytes) -> Tuple[List[int], List[int], int]:
    """Clamp 16-byte r and compute s[0..2] matching struct ap_poly1305_state."""
    assert len(key_r16) == 16
    r0, r1, r2, r3 = struct.unpack("<4I", key_r16)
    r0 &= 0x0FFFFFFF
    r1 &= 0x0FFFFFFC
    r2 &= 0x0FFFFFFC
    r3 &= 0x0FFFFFFC
    r = [r0, r1, r2, r3]
    s = [r1 + (r1 >> 2), r2 + (r2 >> 2), r3 + (r3 >> 2)]
    r_int = r0 | (r1 << 32) | (r2 << 64) | (r3 << 96)
    return r, s, r_int


def poly_limbs_to_int(h: Sequence[int]) -> int:
    assert len(h) == 5
    return h[0] + (h[1] << 32) + (h[2] << 64) + (h[3] << 96) + (h[4] << 128)


def ref_poly1305_blocks(h_int: int, r_int: int, data: bytes, nblocks: int, hibit: int) -> int:
    """Exact mod (2^130 - 5) Poly1305 block accumulation."""
    assert len(data) == nblocks * 16
    acc = h_int % POLY1305_P
    hi = hibit << 128
    for b in range(nblocks):
        blk = int.from_bytes(data[b * 16 : (b + 1) * 16], "little") | hi
        acc = ((acc + blk) * r_int) % POLY1305_P
    return acc


def ref_poly1305_mac(key32: bytes, msg: bytes) -> bytes:
    """RFC 8439 Section 2.5 Poly1305 one-shot MAC."""
    assert len(key32) == 32
    _, _, r_int = ref_poly1305_init_r(key32[:16])
    s_pad = int.from_bytes(key32[16:32], "little")
    acc = 0
    off = 0
    while off < len(msg):
        chunk = msg[off : off + 16]
        n = int.from_bytes(chunk + b"\x01", "little")
        acc = ((acc + n) * r_int) % POLY1305_P
        off += 16
    return ((acc + s_pad) & ((1 << 128) - 1)).to_bytes(16, "little")


def ref_aead_seal(key: bytes, nonce: bytes, aad: bytes, plaintext: bytes) -> Tuple[bytes, bytes]:
    """RFC 8439 Section 2.8 IETF ChaCha20-Poly1305 AEAD seal."""
    otk = struct.pack("<16I", *ref_chacha20_block(ref_chacha20_state(key, 0, nonce)))[:32]
    ct = ref_chacha20_xor(key, 1, nonce, plaintext)
    mac_data = (
        aad
        + bytes((-len(aad)) % 16)
        + ct
        + bytes((-len(ct)) % 16)
        + struct.pack("<QQ", len(aad), len(ct))
    )
    tag = ref_poly1305_mac(otk, mac_data)
    return ct, tag


# Official RFC 8439 Test Vectors
RFC_232_KEY = bytes(range(32))
RFC_232_COUNTER = 1
RFC_232_NONCE = bytes.fromhex("000000090000004a00000000")
RFC_232_OUT = [
    0xE4E7F110, 0x15593BD1, 0x1FDD0F50, 0xC47120A3,
    0xC7F4D1C7, 0x0368C033, 0x9AAA2204, 0x4E6CD4C3,
    0x466482D2, 0x09AA9F07, 0x05D7C214, 0xA2028BD9,
    0xD19C12B5, 0xB94E16DE, 0xE883D0CB, 0x4E3C50A2,
]

RFC_242_KEY = bytes(range(32))
RFC_242_COUNTER = 1
RFC_242_NONCE = bytes.fromhex("000000000000004a00000000")
RFC_242_PT = (
    b"Ladies and Gentlemen of the class of '99: "
    b"If I could offer you only one tip for the future, sunscreen would be it."
)
RFC_242_CT = bytes.fromhex(
    "6e2e359a2568f98041ba0728dd0d6981"
    "e97e7aec1d4360c20a27afccfd9fae0b"
    "f91b65c5524733ab8f593dabcd62b357"
    "1639d624e65152ab8f530c359f0861d8"
    "07ca0dbf500d6a6156a38e088a22b65e"
    "52bc514d16ccf806818ce91ab7793736"
    "5af90bbf74a35be6b40b8eedf2785e42"
    "874d"
)

RFC_252_KEY = bytes.fromhex(
    "85d6be7857556d337f4452fe42d506a8"
    "0103808afb0db2fd4abff6af4149f51b"
)
RFC_252_MSG = b"Cryptographic Forum Research Group"
RFC_252_TAG = bytes.fromhex("a8061dc1305136c6c22b8baf0c0127a9")

RFC_282_KEY = bytes.fromhex(
    "808182838485868788898a8b8c8d8e8f"
    "909192939495969798999a9b9c9d9e9f"
)
RFC_282_NONCE = bytes.fromhex("070000004041424344454647")
RFC_282_AAD = bytes.fromhex("50515253c0c1c2c3c4c5c6c7")
RFC_282_PT = RFC_242_PT
RFC_282_CT = bytes.fromhex(
    "d31a8d34648e60db7b86afbc53ef7ec2"
    "a4aded51296e08fea9e2b5a736ee62d6"
    "3dbea45e8ca9671282fafb69da92728b"
    "1a71de0a9e060b2905d6a5b67ecd3b36"
    "92ddbd7f2d778b8c9803aee328091b58"
    "fab324e4fad675945585808b4831d7bc"
    "3ff4def08e4b7a9de576d26586cec64b"
    "6116"
)
RFC_282_TAG = bytes.fromhex("1ae10b594f09e26a7e902ecbd0600691")


# ---------------------------------------------------------------------------
# Guarded Buffer Helpers
# ---------------------------------------------------------------------------

GUARD_LEN = 64
GUARD_PRE = bytes((0xD0 + (i & 0x1F)) for i in range(GUARD_LEN))
GUARD_POST = bytes((0xB0 + (i & 0x1F)) for i in range(GUARD_LEN))


@dataclass
class GuardedBuf:
    region: MemRegion
    ptr: int
    size: int

    def read(self, mem: SH4Memory) -> bytes:
        return mem.read_bytes(self.ptr, self.size)

    def check_guards(self, mem: SH4Memory, label: str) -> None:
        pre = mem.read_bytes(self.ptr - GUARD_LEN, GUARD_LEN)
        post = mem.read_bytes(self.ptr + self.size, GUARD_LEN)
        if pre != GUARD_PRE:
            raise AssertionError(
                f"{label}: pre-buffer guard corrupted! got={pre.hex()}"
            )
        if post != GUARD_POST:
            raise AssertionError(
                f"{label}: post-buffer guard corrupted! got={post.hex()}"
            )


def alloc_guarded(
    mem: SH4Memory,
    payload: bytes,
    *,
    align_mod4: int = 0,
    writable: bool = True,
    name: str = "buf",
) -> GuardedBuf:
    """Allocate a buffer at an address with (ptr % 4) == align_mod4,
    surrounded by 64-byte sentinel guards before and after."""
    assert 0 <= align_mod4 <= 3
    total = GUARD_LEN + 4 + len(payload) + GUARD_LEN
    reg = mem.alloc_data(total, align=16, fill=0xEE, writable=True, name=name)
    ptr = reg.base + GUARD_LEN + align_mod4
    mem.write_bytes(ptr - GUARD_LEN, GUARD_PRE)
    mem.write_bytes(ptr, payload)
    mem.write_bytes(ptr + len(payload), GUARD_POST)
    reg.writable = writable
    return GuardedBuf(region=reg, ptr=ptr, size=len(payload))


# ---------------------------------------------------------------------------
# ChaCha20 Kernel Verification Suite
# ---------------------------------------------------------------------------

def verify_chacha20(chacha_path: str) -> Dict[str, object]:
    print(f"=== Verifying ChaCha20 SH4 ELF: {chacha_path} ===")
    elf = load_elf_file(chacha_path)
    fn_block = elf.resolve("ap_chacha20_block_sh4")
    fn_xor = elf.resolve("ap_chacha20_xor_blocks_sh4")
    print(f"  Loaded 0-reloc PIC ELF32 SH LE:")
    print(f"    ap_chacha20_block_sh4      = 0x{fn_block:08x}")
    print(f"    ap_chacha20_xor_blocks_sh4 = 0x{fn_xor:08x}")

    cpu = SH4CPU(elf)
    rng = random.Random(0xC4AC4A20)

    # ---- 1. ap_chacha20_block_sh4 ----
    block_insns: List[int] = []
    block_stack_max = 0

    def run_block(state_words: List[int], in_place: bool, init_t: int, label: str) -> CallResult:
        nonlocal block_stack_max
        cpu.mem.reset_data_arena()
        in_bytes = struct.pack("<16I", *state_words)
        expected = ref_chacha20_block(state_words)
        if in_place:
            buf = alloc_guarded(cpu.mem, in_bytes, align_mod4=0, writable=True, name="blk_inout")
            res = cpu.call(fn_block, (buf.ptr, buf.ptr), init_t=init_t)
            got = list(struct.unpack("<16I", buf.read(cpu.mem)))
            buf.check_guards(cpu.mem, label)
        else:
            in_buf = alloc_guarded(cpu.mem, in_bytes, align_mod4=0, writable=False, name="blk_in")
            out_buf = alloc_guarded(cpu.mem, b"\x99" * 64, align_mod4=0, writable=True, name="blk_out")
            res = cpu.call(fn_block, (out_buf.ptr, in_buf.ptr), init_t=init_t)
            got = list(struct.unpack("<16I", out_buf.read(cpu.mem)))
            in_buf.check_guards(cpu.mem, label + " [in]")
            out_buf.check_guards(cpu.mem, label + " [out]")
            if in_buf.read(cpu.mem) != in_bytes:
                raise AssertionError(f"{label}: input state was mutated!")
        if got != expected:
            raise AssertionError(
                f"{label}: mismatch!\n"
                f"  expected: {[f'0x{w:08x}' for w in expected]}\n"
                f"  got:      {[f'0x{w:08x}' for w in got]}"
            )
        block_insns.append(res.instructions)
        block_stack_max = max(block_stack_max, res.max_stack_used)
        return res

    rfc_st = ref_chacha20_state(RFC_232_KEY, RFC_232_COUNTER, RFC_232_NONCE)
    assert ref_chacha20_block(rfc_st) == RFC_232_OUT
    run_block(rfc_st, in_place=False, init_t=0, label="RFC 8439 2.3.2 disjoint (T=0)")
    run_block(rfc_st, in_place=False, init_t=1, label="RFC 8439 2.3.2 disjoint (T=1)")
    run_block(rfc_st, in_place=True, init_t=0, label="RFC 8439 2.3.2 in-place (T=0)")
    run_block(rfc_st, in_place=True, init_t=1, label="RFC 8439 2.3.2 in-place (T=1)")

    for i in range(50):
        st = [rng.getrandbits(32) for _ in range(16)]
        run_block(st, in_place=(i % 2 == 1), init_t=(i & 1), label=f"random_block[{i}]")

    print(
        f"  [PASS] ap_chacha20_block_sh4: RFC 8439 2.3.2 (disjoint+inplace) + 50 random states "
        f"| {min(block_insns)}..{max(block_insns)} insns/block, max stack={block_stack_max}B"
    )

    # ---- 2. ap_chacha20_xor_blocks_sh4 ----
    xor_stack_max = 0

    def run_xor(
        state_words: List[int],
        pt: bytes,
        nblocks: int,
        out_align: int,
        in_align: int,
        in_place: bool,
        init_t: int,
        label: str,
    ) -> Tuple[bytes, CallResult]:
        nonlocal xor_stack_max
        cpu.mem.reset_data_arena()
        assert len(pt) == nblocks * 64
        st_bytes = struct.pack("<16I", *state_words)
        exp_ct, exp_st = ref_chacha20_xor_blocks(pt, state_words, nblocks)

        st_buf = alloc_guarded(cpu.mem, st_bytes, align_mod4=0, writable=True, name="xor_state")
        if in_place:
            assert out_align == in_align
            io_buf = alloc_guarded(cpu.mem, pt, align_mod4=out_align, writable=True, name="xor_inout")
            res = cpu.call(fn_xor, (io_buf.ptr, io_buf.ptr, st_buf.ptr, nblocks), init_t=init_t)
            got_ct = io_buf.read(cpu.mem)
            io_buf.check_guards(cpu.mem, label + " [inout]")
        else:
            in_buf = alloc_guarded(cpu.mem, pt, align_mod4=in_align, writable=False, name="xor_in")
            init_out = bytes((0x77 + i) & 0xFF for i in range(len(pt)))
            out_buf = alloc_guarded(cpu.mem, init_out, align_mod4=out_align, writable=True, name="xor_out")
            res = cpu.call(fn_xor, (out_buf.ptr, in_buf.ptr, st_buf.ptr, nblocks), init_t=init_t)
            got_ct = out_buf.read(cpu.mem)
            in_buf.check_guards(cpu.mem, label + " [in]")
            out_buf.check_guards(cpu.mem, label + " [out]")
            if in_buf.read(cpu.mem) != pt:
                raise AssertionError(f"{label}: input buffer mutated!")

        st_buf.check_guards(cpu.mem, label + " [state]")
        got_st = list(struct.unpack("<16I", st_buf.read(cpu.mem)))
        if got_st != exp_st:
            raise AssertionError(
                f"{label}: state mismatch!\n"
                f"  expected: {[f'0x{w:08x}' for w in exp_st]}\n"
                f"  got:      {[f'0x{w:08x}' for w in got_st]}"
            )
        if got_ct != exp_ct:
            for idx, (a, b) in enumerate(zip(got_ct, exp_ct)):
                if a != b:
                    raise AssertionError(
                        f"{label}: ciphertext mismatch at byte {idx} "
                        f"(expected 0x{b:02x}, got 0x{a:02x})"
                    )
            raise AssertionError(f"{label}: ciphertext length mismatch")
        xor_stack_max = max(xor_stack_max, res.max_stack_used)
        return got_ct, res

    # RFC 8439 Section 2.4.2 (first 114 bytes inside 2 full blocks = 128 bytes)
    rfc242_st = ref_chacha20_state(RFC_242_KEY, RFC_242_COUNTER, RFC_242_NONCE)
    rfc242_padded = RFC_242_PT + b"\x00" * (128 - len(RFC_242_PT))
    got_ct_242, _ = run_xor(
        rfc242_st, rfc242_padded, 2, 0, 0, False, 0, "RFC 8439 2.4.2 (2 blocks)"
    )
    if got_ct_242[: len(RFC_242_PT)] != RFC_242_CT:
        raise AssertionError("RFC 8439 2.4.2 ciphertext prefix mismatch against official constant!")

    # nblocks == 0: verify state, in, out untouched (even with read-only out/state)
    cpu.mem.reset_data_arena()
    zero_st = [rng.getrandbits(32) for _ in range(16)]
    st_ro = alloc_guarded(cpu.mem, struct.pack("<16I", *zero_st), writable=False, name="z_st")
    in_ro = alloc_guarded(cpu.mem, b"\x11" * 64, align_mod4=1, writable=False, name="z_in")
    out_ro = alloc_guarded(cpu.mem, b"\x22" * 64, align_mod4=3, writable=False, name="z_out")
    cpu.call(fn_xor, (out_ro.ptr, in_ro.ptr, st_ro.ptr, 0), init_t=1)
    st_ro.check_guards(cpu.mem, "nblocks=0 [state]")
    in_ro.check_guards(cpu.mem, "nblocks=0 [in]")
    out_ro.check_guards(cpu.mem, "nblocks=0 [out]")

    # nblocks in {0, 1, 2, 3, 22, 64}
    perf_aligned_64 = None
    perf_unaligned_64 = None
    perf_aligned_22 = None
    for nb in (0, 1, 2, 3, 22, 64):
        st = [rng.getrandbits(32) for _ in range(16)]
        pt = rng.randbytes(nb * 64)
        _, res = run_xor(st, pt, nb, 0, 0, False, nb & 1, f"nblocks={nb} aligned disjoint")
        if nb == 22:
            perf_aligned_22 = res.instructions / 22.0
        if nb == 64:
            perf_aligned_64 = res.instructions / 64.0
        run_xor(st, pt, nb, 0, 0, True, (nb + 1) & 1, f"nblocks={nb} aligned in-place")

    # Every (out_align, in_align) in {0,1,2,3} x {0,1,2,3}
    for oa in range(4):
        for ia in range(4):
            st = [rng.getrandbits(32) for _ in range(16)]
            pt = rng.randbytes(2 * 64)
            run_xor(st, pt, 2, oa, ia, False, (oa ^ ia) & 1, f"align({oa},{ia}) nb=2 disjoint")
        # Also in-place for each alignment
        st = [rng.getrandbits(32) for _ in range(16)]
        pt = rng.randbytes(3 * 64)
        run_xor(st, pt, 3, oa, oa, True, oa & 1, f"align({oa},{oa}) nb=3 in-place")

    # Unaligned perf measurement at nblocks=64
    st_u = [rng.getrandbits(32) for _ in range(16)]
    _, res_u = run_xor(st_u, rng.randbytes(64 * 64), 64, 1, 3, False, 0, "nblocks=64 unaligned(1,3)")
    perf_unaligned_64 = res_u.instructions / 64.0

    # Counter wraparound: state[12] = 0xFFFFFFFF -> 0 -> 1 -> 2
    for start_ctr in (0xFFFFFFFF, 0xFFFFFFFE):
        st = [rng.getrandbits(32) for _ in range(16)]
        st[12] = start_ctr
        pt = rng.randbytes(3 * 64)
        run_xor(st, pt, 3, 0, 0, False, 1, f"counter wrap start=0x{start_ctr:08x} disjoint")
        run_xor(st, pt, 3, 2, 2, True, 0, f"counter wrap start=0x{start_ctr:08x} in-place")

    print(
        f"  [PASS] ap_chacha20_xor_blocks_sh4: RFC 8439 2.4.2, nblocks={{0,1,2,3,22,64}}, "
        f"all 16 (out,in) alignments, in-place, counter wrap, guards | max stack={xor_stack_max}B"
    )
    print(
        f"         Perf: {perf_aligned_64:.1f} insns/64B (aligned, nb=64), "
        f"{perf_aligned_22:.1f} insns/64B (aligned, nb=22), "
        f"{perf_unaligned_64:.1f} insns/64B (unaligned 1/3, nb=64)"
    )

    return {
        "elf": elf,
        "cpu": cpu,
        "fn_block": fn_block,
        "fn_xor": fn_xor,
        "block_insns_avg": sum(block_insns) / len(block_insns),
        "xor_insns_per_64b_aligned": perf_aligned_64,
        "xor_insns_per_64b_unaligned": perf_unaligned_64,
    }


# ---------------------------------------------------------------------------
# Poly1305 Kernel Verification Suite
# ---------------------------------------------------------------------------

def pack_poly_state(h: Sequence[int], r: Sequence[int], s: Sequence[int]) -> bytes:
    assert len(h) == 5 and len(r) == 4 and len(s) == 3
    return struct.pack("<5I4I3I", *h, *r, *s)


def unpack_poly_state(raw: bytes) -> Tuple[List[int], List[int], List[int]]:
    assert len(raw) == 48
    vals = struct.unpack("<12I", raw)
    return list(vals[0:5]), list(vals[5:9]), list(vals[9:12])


def verify_poly1305(poly_path: str) -> Dict[str, object]:
    print(f"=== Verifying Poly1305 SH4 ELF: {poly_path} ===")
    elf = load_elf_file(poly_path)
    fn_poly = elf.resolve("ap_poly1305_blocks_sh4")
    print(f"  Loaded 0-reloc PIC ELF32 SH LE:")
    print(f"    ap_poly1305_blocks_sh4     = 0x{fn_poly:08x}")

    cpu = SH4CPU(elf)
    rng = random.Random(0x50171305)
    poly_stack_max = 0

    def run_poly(
        h_in: List[int],
        r: List[int],
        s: List[int],
        data: bytes,
        nblocks: int,
        hibit: int,
        in_align: int,
        init_t: int,
        label: str,
    ) -> Tuple[List[int], CallResult]:
        nonlocal poly_stack_max
        assert len(data) == nblocks * 16
        assert h_in[4] <= 4 and hibit in (0, 1)
        cpu.mem.reset_data_arena()

        r_int = r[0] | (r[1] << 32) | (r[2] << 64) | (r[3] << 96)
        exp_mod = ref_poly1305_blocks(poly_limbs_to_int(h_in), r_int, data, nblocks, hibit)

        st_buf = alloc_guarded(
            cpu.mem, pack_poly_state(h_in, r, s), align_mod4=0, writable=True, name="poly_st"
        )
        in_buf = alloc_guarded(
            cpu.mem, data, align_mod4=in_align, writable=False, name="poly_in"
        )

        res = cpu.call(fn_poly, (st_buf.ptr, in_buf.ptr, nblocks, hibit), init_t=init_t)
        st_buf.check_guards(cpu.mem, label + " [st]")
        in_buf.check_guards(cpu.mem, label + " [in]")
        if in_buf.read(cpu.mem) != data:
            raise AssertionError(f"{label}: input buffer mutated!")

        h_out, r_out, s_out = unpack_poly_state(st_buf.read(cpu.mem))
        if r_out != list(r):
            raise AssertionError(f"{label}: st->r mutated! expected={r}, got={r_out}")
        if s_out != list(s):
            raise AssertionError(f"{label}: st->s mutated! expected={s}, got={s_out}")
        if h_out[4] > 4:
            raise AssertionError(
                f"{label}: postcondition violated! st->h[4] = {h_out[4]} (> 4), h={h_out}"
            )
        got_mod = poly_limbs_to_int(h_out) % POLY1305_P
        if got_mod != exp_mod:
            raise AssertionError(
                f"{label}: Poly1305 mod (2^130-5) mismatch!\n"
                f"  expected: 0x{exp_mod:033x}\n"
                f"  got:      0x{got_mod:033x} (raw h={[hex(x) for x in h_out]})"
            )
        if nblocks == 0 and h_out != list(h_in):
            raise AssertionError(f"{label}: nblocks=0 modified st->h! {h_in} -> {h_out}")
        poly_stack_max = max(poly_stack_max, res.max_stack_used)
        return h_out, res

    # ---- 1. RFC 8439 Section 2.5.2 ----
    r252, s252, _ = ref_poly1305_init_r(RFC_252_KEY[:16])
    s_pad_252 = int.from_bytes(RFC_252_KEY[16:32], "little")
    h, _ = run_poly([0, 0, 0, 0, 0], r252, s252, RFC_252_MSG[:32], 2, 1, 0, 1, "RFC 8439 2.5.2 full")
    final_blk = RFC_252_MSG[32:] + b"\x01" + b"\x00" * (16 - len(RFC_252_MSG[32:]) - 1)
    h, _ = run_poly(h, r252, s252, final_blk, 1, 0, 0, 1, "RFC 8439 2.5.2 final")
    got_tag = (((poly_limbs_to_int(h) % POLY1305_P) + s_pad_252) & ((1 << 128) - 1)).to_bytes(16, "little")
    if got_tag != RFC_252_TAG:
        raise AssertionError(
            f"RFC 8439 2.5.2 tag mismatch! expected={RFC_252_TAG.hex()}, got={got_tag.hex()}"
        )

    # ---- 2. nblocks == 0 with read-only state & input ----
    cpu.mem.reset_data_arena()
    r_z, s_z, _ = ref_poly1305_init_r(rng.randbytes(16))
    st_ro = alloc_guarded(
        cpu.mem, pack_poly_state([1, 2, 3, 4, 4], r_z, s_z), writable=False, name="pz_st"
    )
    in_ro = alloc_guarded(cpu.mem, b"\x33" * 16, align_mod4=3, writable=False, name="pz_in")
    cpu.call(fn_poly, (st_ro.ptr, in_ro.ptr, 0, 1), init_t=1)
    st_ro.check_guards(cpu.mem, "poly nblocks=0 [st]")
    in_ro.check_guards(cpu.mem, "poly nblocks=0 [in]")

    # ---- 3. nblocks in {0, 1, 2, 4, 10, 88} & hibit in {0, 1} ----
    perf_aligned_88 = None
    perf_unaligned_88 = None
    for nb in (0, 1, 2, 4, 10, 88):
        r, s, _ = ref_poly1305_init_r(rng.randbytes(16))
        h0 = [rng.getrandbits(32) for _ in range(4)] + [rng.randint(0, 4)]
        data = rng.randbytes(nb * 16)
        _, res = run_poly(h0, r, s, data, nb, 1, 0, nb & 1, f"poly nb={nb} hibit=1 aligned")
        if nb == 88:
            perf_aligned_88 = (res.instructions / 88.0) * 4.0  # insns per 64B (4x16B)
        if nb <= 10:
            run_poly(h0, r, s, data, nb, 0, 0, (nb + 1) & 1, f"poly nb={nb} hibit=0 aligned")

    # ---- 4. Every in_align in {0, 1, 2, 3} ----
    for ia in range(4):
        r, s, _ = ref_poly1305_init_r(rng.randbytes(16))
        h0 = [rng.getrandbits(32) for _ in range(4)] + [rng.randint(0, 4)]
        run_poly(h0, r, s, rng.randbytes(4 * 16), 4, 1, ia, ia & 1, f"poly in_align={ia} hibit=1")
        run_poly(h0, r, s, rng.randbytes(2 * 16), 2, 0, ia, (ia + 1) & 1, f"poly in_align={ia} hibit=0")

    # Unaligned perf at nb=88
    r_u, s_u, _ = ref_poly1305_init_r(rng.randbytes(16))
    _, res_u = run_poly(
        [0, 0, 0, 0, 0], r_u, s_u, rng.randbytes(88 * 16), 88, 1, 1, 0, "poly nb=88 unaligned(1)"
    )
    perf_unaligned_88 = (res_u.instructions / 88.0) * 4.0

    # ---- 5. Carry / overflow torture vectors ----
    r_max = [0x0FFFFFFF, 0x0FFFFFFC, 0x0FFFFFFC, 0x0FFFFFFC]
    s_max = [r_max[1] + (r_max[1] >> 2), r_max[2] + (r_max[2] >> 2), r_max[3] + (r_max[3] >> 2)]
    h_max = [0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 4]
    for nb in (1, 2, 20):
        run_poly(
            h_max, r_max, s_max, b"\xFF" * (16 * nb), nb, 1, 0, 1,
            f"torture max_h max_r max_in hibit=1 nb={nb}",
        )
        run_poly(
            h_max, r_max, s_max, b"\xFF" * (16 * nb), nb, 1, 3, 0,
            f"torture max_h max_r max_in unaligned hibit=1 nb={nb}",
        )
    for nb in (1, 2):
        run_poly(
            h_max, r_max, s_max, b"\xFF" * (16 * nb), nb, 0, 0, 1,
            f"torture max_h max_r max_in hibit=0 nb={nb}",
        )

    # Boundary values around 2^130 - 5 and carry chains
    boundary_hs = [
        [0xFFFFFFFB, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 3],  # == 2^130 - 5 == 0 mod P
        [0xFFFFFFFC, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 3],  # == 2^130 - 4 == 1 mod P
        [0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 3],  # == 2^130 - 1 == 4 mod P
        [0x00000000, 0x00000000, 0x00000000, 0x00000000, 4],  # == 2^130 == 5 mod P
        [0xFFFFFFFF, 0x00000000, 0xFFFFFFFF, 0x00000000, 4],
    ]
    for idx, hb in enumerate(boundary_hs):
        run_poly(hb, r_max, s_max, b"\xFF" * 32, 2, 1, idx & 3, 1, f"boundary_h[{idx}]")
        run_poly(hb, r_max, s_max, b"\x00" * 16, 1, 0, 0, 0, f"boundary_h_zero_in[{idx}]")

    # 30 additional random vectors
    for i in range(30):
        r, s, _ = ref_poly1305_init_r(rng.randbytes(16))
        h0 = [rng.getrandbits(32) for _ in range(4)] + [rng.randint(0, 4)]
        nb = rng.randint(1, 6)
        run_poly(h0, r, s, rng.randbytes(nb * 16), nb, i & 1, i & 3, (i >> 1) & 1, f"random_poly[{i}]")

    print(
        f"  [PASS] ap_poly1305_blocks_sh4: RFC 8439 2.5.2, nblocks={{0,1,2,4,10,88}}, hibit={{0,1}}, "
        f"all 4 alignments, carry/overflow torture, 30 random | max stack={poly_stack_max}B"
    )
    print(
        f"         Perf: {perf_aligned_88 / 4.0:.1f} insns/16B ({perf_aligned_88:.1f} insns/64B aligned, nb=88), "
        f"{perf_unaligned_88 / 4.0:.1f} insns/16B ({perf_unaligned_88:.1f} insns/64B unaligned, nb=88)"
    )

    return {
        "elf": elf,
        "cpu": cpu,
        "fn_poly": fn_poly,
        "poly_insns_per_64b_aligned": perf_aligned_88,
        "poly_insns_per_64b_unaligned": perf_unaligned_88,
    }


# ---------------------------------------------------------------------------
# End-to-End AEAD Verification (Combined SH4 Kernels)
# ---------------------------------------------------------------------------

def sh4_aead_seal(
    chacha_info: Dict[str, object],
    poly_info: Dict[str, object],
    key: bytes,
    nonce: bytes,
    aad: bytes,
    plaintext: bytes,
    *,
    buf_align: int = 0,
) -> Tuple[bytes, bytes, int, int]:
    """Execute full RFC 8439 AEAD seal using the REAL SH4 ChaCha20 & Poly1305 .o kernels.
    Returns (ciphertext, tag, chacha_insns, poly_insns)."""
    c_cpu: SH4CPU = chacha_info["cpu"]  # type: ignore[assignment]
    p_cpu: SH4CPU = poly_info["cpu"]    # type: ignore[assignment]
    fn_block: int = chacha_info["fn_block"]  # type: ignore[assignment]
    fn_xor: int = chacha_info["fn_xor"]      # type: ignore[assignment]
    fn_poly: int = poly_info["fn_poly"]      # type: ignore[assignment]

    chacha_insns = 0
    poly_insns = 0

    # 1. Poly1305 one-time key via ap_chacha20_block_sh4 (counter = 0)
    c_cpu.mem.reset_data_arena()
    st0 = ref_chacha20_state(key, 0, nonce)
    st0_buf = alloc_guarded(c_cpu.mem, struct.pack("<16I", *st0), writable=False, name="aead_st0")
    otk_buf = alloc_guarded(c_cpu.mem, b"\x00" * 64, writable=True, name="aead_otk")
    res = c_cpu.call(fn_block, (otk_buf.ptr, st0_buf.ptr))
    chacha_insns += res.instructions
    otk = otk_buf.read(c_cpu.mem)[:32]

    # 2. Encrypt plaintext (counter = 1): full 64B blocks via xor_blocks, tail via block
    nfull = len(plaintext) // 64
    rem = len(plaintext) % 64
    st1 = ref_chacha20_state(key, 1, nonce)
    ct = bytearray(len(plaintext))

    if nfull > 0:
        c_cpu.mem.reset_data_arena()
        st_buf = alloc_guarded(c_cpu.mem, struct.pack("<16I", *st1), writable=True, name="aead_st1")
        in_buf = alloc_guarded(
            c_cpu.mem, plaintext[: nfull * 64], align_mod4=buf_align, writable=False, name="aead_pt"
        )
        out_buf = alloc_guarded(
            c_cpu.mem, b"\x00" * (nfull * 64), align_mod4=buf_align, writable=True, name="aead_ct"
        )
        res = c_cpu.call(fn_xor, (out_buf.ptr, in_buf.ptr, st_buf.ptr, nfull))
        chacha_insns += res.instructions
        out_buf.check_guards(c_cpu.mem, "aead xor [out]")
        st_buf.check_guards(c_cpu.mem, "aead xor [st]")
        ct[: nfull * 64] = out_buf.read(c_cpu.mem)
        st1 = list(struct.unpack("<16I", st_buf.read(c_cpu.mem)))

    if rem > 0:
        c_cpu.mem.reset_data_arena()
        st_buf = alloc_guarded(c_cpu.mem, struct.pack("<16I", *st1), writable=False, name="aead_st_rem")
        ks_buf = alloc_guarded(c_cpu.mem, b"\x00" * 64, writable=True, name="aead_ks_rem")
        res = c_cpu.call(fn_block, (ks_buf.ptr, st_buf.ptr))
        chacha_insns += res.instructions
        ks = ks_buf.read(c_cpu.mem)
        base = nfull * 64
        for i in range(rem):
            ct[base + i] = plaintext[base + i] ^ ks[i]

    ct_bytes = bytes(ct)

    # 3. Poly1305 over padded AAD || padded CT || len64(AAD) || len64(CT)
    r, s, _ = ref_poly1305_init_r(otk[:16])
    s_pad = int.from_bytes(otk[16:32], "little")
    mac_input = (
        aad
        + bytes((-len(aad)) % 16)
        + ct_bytes
        + bytes((-len(ct_bytes)) % 16)
        + struct.pack("<QQ", len(aad), len(ct_bytes))
    )
    assert len(mac_input) % 16 == 0
    mac_blocks = len(mac_input) // 16

    p_cpu.mem.reset_data_arena()
    pst_buf = alloc_guarded(
        p_cpu.mem, pack_poly_state([0, 0, 0, 0, 0], r, s), writable=True, name="aead_pst"
    )
    min_buf = alloc_guarded(
        p_cpu.mem, mac_input, align_mod4=buf_align, writable=False, name="aead_mac_in"
    )
    res = p_cpu.call(fn_poly, (pst_buf.ptr, min_buf.ptr, mac_blocks, 1))
    poly_insns += res.instructions
    pst_buf.check_guards(p_cpu.mem, "aead poly [st]")
    min_buf.check_guards(p_cpu.mem, "aead poly [in]")
    h_out, r_out, s_out = unpack_poly_state(pst_buf.read(p_cpu.mem))
    if h_out[4] > 4 or r_out != r or s_out != s:
        raise AssertionError("AEAD Poly1305 postcondition failed!")

    tag = (((poly_limbs_to_int(h_out) % POLY1305_P) + s_pad) & ((1 << 128) - 1)).to_bytes(16, "little")
    return ct_bytes, tag, chacha_insns, poly_insns


def verify_aead(chacha_info: Dict[str, object], poly_info: Dict[str, object]) -> None:
    print("=== Verifying End-to-End RFC 8439 AEAD (ChaCha20 + Poly1305 SH4 ELFs) ===")
    rng = random.Random(0xAEAD8439)

    cases = [
        ("RFC 8439 2.8.2 (114B, 12B AAD)", RFC_282_KEY, RFC_282_NONCE, RFC_282_AAD, RFC_282_PT, 0),
        ("Audio frame (1416B, 8B AAD, aligned)", rng.randbytes(32), rng.randbytes(12), rng.randbytes(8), rng.randbytes(1416), 0),
        ("Audio frame (1416B, 8B AAD, align=2)", rng.randbytes(32), rng.randbytes(12), rng.randbytes(8), rng.randbytes(1416), 2),
        ("Video frame (4096B, 128B AAD, aligned)", rng.randbytes(32), rng.randbytes(12), rng.randbytes(128), rng.randbytes(4096), 0),
        ("Video frame (4096B, 128B AAD, align=1)", rng.randbytes(32), rng.randbytes(12), rng.randbytes(128), rng.randbytes(4096), 1),
    ]

    for name, key, nonce, aad, pt, align in cases:
        exp_ct, exp_tag = ref_aead_seal(key, nonce, aad, pt)
        if name.startswith("RFC 8439 2.8.2"):
            assert exp_ct == RFC_282_CT and exp_tag == RFC_282_TAG
        got_ct, got_tag, c_insns, p_insns = sh4_aead_seal(
            chacha_info, poly_info, key, nonce, aad, pt, buf_align=align
        )
        if got_ct != exp_ct:
            raise AssertionError(f"AEAD '{name}': ciphertext mismatch!")
        if got_tag != exp_tag:
            raise AssertionError(
                f"AEAD '{name}': tag mismatch! expected={exp_tag.hex()}, got={got_tag.hex()}"
            )
        tot = c_insns + p_insns
        scale = len(pt) / 64.0
        print(
            f"  [PASS] {name:40s} | ChaCha={c_insns/scale:6.1f}  Poly={p_insns/scale:5.1f}  "
            f"Combined={tot/scale:6.1f} insns/64B (total={tot})"
        )

    c_al = chacha_info["xor_insns_per_64b_aligned"]
    p_al = poly_info["poly_insns_per_64b_aligned"]
    c_un = chacha_info["xor_insns_per_64b_unaligned"]
    p_un = poly_info["poly_insns_per_64b_unaligned"]
    print("  --- Kernel Steady-State Summary (SH4 dynamic instructions / 64B) ---")
    print(f"    Aligned   : ChaCha20 = {c_al:6.1f}  |  Poly1305 = {p_al:5.1f}  |  Sum = {c_al + p_al:6.1f} insns/64B")
    print(f"    Unaligned : ChaCha20 = {c_un:6.1f}  |  Poly1305 = {p_un:5.1f}  |  Sum = {c_un + p_un:6.1f} insns/64B")


# ---------------------------------------------------------------------------
# Synthetic ELF32 SH LE Builder & Emulator Self-Test Suite (--self-test)
# ---------------------------------------------------------------------------

def _build_synthetic_elf32_sh_le(
    text_bytes: bytes,
    symbols: Dict[str, int],
    *,
    rodata_bytes: bytes = b"",
    rela_text_entries: Sequence[Tuple[int, int, int]] = (),
    e_machine: int = EM_SH,
) -> bytes:
    """Build a minimal valid ELF32 SH little-endian relocatable `.o` image in memory."""
    shstr_names = [b"", b".text", b".rodata", b".symtab", b".strtab", b".shstrtab", b".rela.text"]
    shstr_offsets: Dict[bytes, int] = {}
    shstrtab = bytearray()
    for nm in shstr_names:
        shstr_offsets[nm] = len(shstrtab)
        shstrtab += nm + b"\x00"

    strtab = bytearray(b"\x00")
    sym_entries = bytearray(16)  # STN_UNDEF
    for sname, soff in symbols.items():
        name_off = len(strtab)
        strtab += sname.encode("ascii") + b"\x00"
        sym_entries += struct.pack(
            "<IIIBBH",
            name_off,
            soff,
            0,
            (STB_GLOBAL << 4) | 2,  # STT_FUNC
            0,
            1,  # section index 1 = .text
        )

    rela_bytes = bytearray()
    for r_off, r_info, r_addend in rela_text_entries:
        rela_bytes += struct.pack("<IIi", r_off, r_info, r_addend)

    # Layout file offsets right after 52-byte ELF header
    off = 52
    off_text = align_up(off, 4)
    off = off_text + len(text_bytes)
    off_rodata = align_up(off, 4)
    off = off_rodata + len(rodata_bytes)
    off_symtab = align_up(off, 4)
    off = off_symtab + len(sym_entries)
    off_strtab = off
    off = off_strtab + len(strtab)
    off_shstrtab = off
    off = off_shstrtab + len(shstrtab)
    off_rela = align_up(off, 4)
    off = off_rela + len(rela_bytes)
    off_shdr = align_up(off, 4)

    has_rela = len(rela_text_entries) > 0
    shnum = 7 if has_rela else 6

    ehdr = struct.pack(
        "<16sHHIIIIIHHHHHH",
        ELF_MAGIC + bytes([ELFCLASS32, ELFDATA2LSB, EV_CURRENT]) + bytes(9),
        ET_REL,
        e_machine,
        EV_CURRENT,
        0,
        0,
        off_shdr,
        0,
        52,
        0,
        0,
        40,
        shnum,
        5,  # .shstrtab index
    )

    shdrs = [
        # 0: SHT_NULL
        (0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
        # 1: .text
        (shstr_offsets[b".text"], SHT_PROGBITS, SHF_ALLOC | SHF_EXECINSTR, 0, off_text, len(text_bytes), 0, 0, 4, 0),
        # 2: .rodata
        (shstr_offsets[b".rodata"], SHT_PROGBITS, SHF_ALLOC, 0, off_rodata, len(rodata_bytes), 0, 0, 4, 0),
        # 3: .symtab (link=4 .strtab)
        (shstr_offsets[b".symtab"], SHT_SYMTAB, 0, 0, off_symtab, len(sym_entries), 4, 1, 4, 16),
        # 4: .strtab
        (shstr_offsets[b".strtab"], SHT_STRTAB, 0, 0, off_strtab, len(strtab), 0, 0, 1, 0),
        # 5: .shstrtab
        (shstr_offsets[b".shstrtab"], SHT_STRTAB, 0, 0, off_shstrtab, len(shstrtab), 0, 0, 1, 0),
    ]
    if has_rela:
        # 6: .rela.text (link=3 .symtab, info=1 .text)
        shdrs.append(
            (shstr_offsets[b".rela.text"], SHT_RELA, 0, 0, off_rela, len(rela_bytes), 3, 1, 4, 12)
        )

    buf = bytearray(off_shdr + len(shdrs) * 40)
    buf[0:52] = ehdr
    buf[off_text : off_text + len(text_bytes)] = text_bytes
    buf[off_rodata : off_rodata + len(rodata_bytes)] = rodata_bytes
    buf[off_symtab : off_symtab + len(sym_entries)] = sym_entries
    buf[off_strtab : off_strtab + len(strtab)] = strtab
    buf[off_shstrtab : off_shstrtab + len(shstrtab)] = shstrtab
    if has_rela:
        buf[off_rela : off_rela + len(rela_bytes)] = rela_bytes
    for i, hdr in enumerate(shdrs):
        struct.pack_into("<IIIIIIIIII", buf, off_shdr + i * 40, *hdr)
    return bytes(buf)


def _run_snippet(
    words: Sequence[int],
    args: Sequence[int] = (),
    *,
    init_t: int = 0,
    extra_bytes: bytes = b"",
    expect_exc: Optional[type] = None,
) -> Tuple[Optional[CallResult], SH4CPU]:
    """Run a synthetic SH-4 16-bit instruction sequence loaded via the ELF loader."""
    code = struct.pack(f"<{len(words)}H", *words) + extra_bytes
    elf = load_elf32_sh_le(_build_synthetic_elf32_sh_le(code, {"test_fn": 0}), path="<self-test>")
    cpu = SH4CPU(elf)
    entry = elf.resolve("test_fn")
    if expect_exc is not None:
        try:
            cpu.call(entry, args, init_t=init_t)
        except expect_exc:
            return None, cpu
        raise AssertionError(f"Expected {expect_exc.__name__}, but snippet succeeded!")
    return cpu.call(entry, args, init_t=init_t), cpu


def run_self_test() -> None:
    print("=== Running Emulator & Reference Self-Test Suite ===")

    # 1. RFC 8439 Python reference self-checks
    assert ref_chacha20_block(ref_chacha20_state(RFC_232_KEY, RFC_232_COUNTER, RFC_232_NONCE)) == RFC_232_OUT
    assert ref_chacha20_xor(RFC_242_KEY, RFC_242_COUNTER, RFC_242_NONCE, RFC_242_PT) == RFC_242_CT
    assert ref_poly1305_mac(RFC_252_KEY, RFC_252_MSG) == RFC_252_TAG
    ct282, tag282 = ref_aead_seal(RFC_282_KEY, RFC_282_NONCE, RFC_282_AAD, RFC_282_PT)
    assert ct282 == RFC_282_CT and tag282 == RFC_282_TAG
    print("  [PASS] RFC 8439 Python references (2.3.2, 2.4.2, 2.5.2, 2.8.2)")

    # 2. ELF32 SH LE loader validation & relocation rejection
    good_code = struct.pack("<2H", 0x000B, 0xE02A)  # rts; mov #42, r0
    elf = load_elf32_sh_le(_build_synthetic_elf32_sh_le(good_code, {"f": 0}))
    assert elf.resolve("f") == CODE_BASE

    # Must fail loudly on .rela.text relocation!
    bad_reloc_elf = _build_synthetic_elf32_sh_le(good_code, {"f": 0}, rela_text_entries=[(0, (1 << 8) | 1, 0)])
    try:
        load_elf32_sh_le(bad_reloc_elf, path="<reloc-test>")
    except SH4ElfError as e:
        assert "0 relocations" in str(e)
    else:
        raise AssertionError("ELF loader failed to reject .rela.text relocation!")

    # Must fail loudly on wrong machine architecture
    try:
        load_elf32_sh_le(_build_synthetic_elf32_sh_le(good_code, {"f": 0}, e_machine=3))
    except SH4ElfError:
        pass
    else:
        raise AssertionError("ELF loader failed to reject non-EM_SH ELF!")
    print("  [PASS] ELF32 SH LE loader (load, symbol resolve, 0-reloc enforcement, arch check)")

    # 3. Sign extension of mov.b / mov.w loads & PC-relative mov.w / mov.l / mova
    # Layout (in 16-bit words):
    #   PC+0: 0x9003  mov.w @(3*2, PC), r0   -> addr = 0+4+6 = 10 -> 0x8001 -> 0xFFFF8001
    #   PC+2: 0xD102  mov.l @(2*4, PC), r1   -> addr = (2&~3)+4+8 = 12 -> 0x12345678
    #   PC+4: 0x301C  add r1, r0             -> 0xFFFF8001 + 0x12345678 = 0x1233D679
    #   PC+6: 0x000B  rts
    #   PC+8: 0x0009  nop
    #   PC+10: 0x8001 (word literal)
    #   PC+12: 0x12345678 (long literal, LE: 0x5678, 0x1234)
    res, _ = _run_snippet([0x9003, 0xD102, 0x301C, 0x000B, 0x0009, 0x8001, 0x5678, 0x1234])
    assert res is not None and res.r0 == 0x1233D679

    # Also verify mov.l @(disp,PC) from 4-byte-aligned PC AND mova from 2-mod-4 PC!
    #   PC+0: 0xD101  mov.l @(1*4, PC), r1 -> addr = (0&~3)+4+4 = 8 -> 0xAABBCCDD
    #   PC+2: 0xC701  mova  @(1*4, PC), r0 -> r0 = (2&~3)+4+4 = 8 (CODE_BASE + 8)
    #   PC+4: 0x000B  rts
    #   PC+6: 0x201A  xor r1, r0 (delay slot)
    #   PC+8: 0xAABBCCDD
    res, _ = _run_snippet([0xD101, 0xC701, 0x000B, 0x201A, 0xCCDD, 0xAABB])
    assert res is not None and res.r0 == ((CODE_BASE + 8) ^ 0xAABBCCDD), (
        f"mov.l/mova test mismatch: got 0x{res.r0:08x}"
    )

    # Verify mov.b/mov.w sign extension across @Rm, @Rm+, @(R0,Rm), @(disp,Rm)->R0,
    # plus @Rm+ with n==m (must NOT post-increment destination), indexed stores, pref, movca.l.
    #   0x6040: mov.b @r4, r0; rts; nop
    elf_sb = load_elf32_sh_le(_build_synthetic_elf32_sh_le(struct.pack("<3H", 0x6040, 0x000B, 0x0009), {"f": 0}))
    cpu_sb = SH4CPU(elf_sb)
    b_buf = alloc_guarded(cpu_sb.mem, b"\x80\x7F\xFE\xFF", align_mod4=0, writable=False)
    assert cpu_sb.call(elf_sb.resolve("f"), (b_buf.ptr,)).r0 == 0xFFFFFF80
    assert cpu_sb.call(elf_sb.resolve("f"), (b_buf.ptr + 1,)).r0 == 0x0000007F

    # mov.w @(1*2, r4), r0 (0x8541) -> 0xFFFFFFFE; mov r0, r1; mov.b @(0, r4), r0 -> 0xFFFFFF80; rts; add r1, r0
    elf_d = load_elf32_sh_le(
        _build_synthetic_elf32_sh_le(struct.pack("<5H", 0x8541, 0x6103, 0x8440, 0x000B, 0x301C), {"f": 0})
    )
    cpu_d = SH4CPU(elf_d)
    d_buf = alloc_guarded(cpu_d.mem, b"\x80\x7F\xFE\xFF", align_mod4=0, writable=False)
    assert cpu_d.call(elf_d.resolve("f"), (d_buf.ptr,)).r0 == ((0xFFFFFFFE + 0xFFFFFF80) & M32)

    # mov.l @r4+, r4 (0x6446) when n==m: loads value at @r4 WITHOUT incrementing r4 afterward
    elf_nm = load_elf32_sh_le(
        _build_synthetic_elf32_sh_le(struct.pack("<3H", 0x6446, 0x000B, 0x6043), {"f": 0})
    )
    cpu_nm = SH4CPU(elf_nm)
    nm_buf = alloc_guarded(cpu_nm.mem, struct.pack("<I", 0x13579BDF), align_mod4=0, writable=False)
    assert cpu_nm.call(elf_nm.resolve("f"), (nm_buf.ptr,)).r0 == 0x13579BDF

    # Indexed store/load @(r0, Rn), pref @r4 (0x0483), movca.l r0, @r4 (0x04C3)
    #   r4 = buf ptr, r5 = val
    #   0x0483: pref @r4
    #   0x6053: mov r5, r0
    #   0x04C3: movca.l r0, @r4      -> buf[0..3] = val
    #   0xE004: mov #4, r0
    #   0x0456: mov.l r5, @(r0, r4)  -> buf[4..7] = val
    #   0x014E: mov.l @(r0, r4), r1  -> r1 = val
    #   0x5040: mov.l @(0, r4), r0   -> r0 = val
    #   0x000B: rts
    #   0x301C: add r1, r0           -> 2 * val
    elf_ix = load_elf32_sh_le(
        _build_synthetic_elf32_sh_le(
            struct.pack("<9H", 0x0483, 0x6053, 0x04C3, 0xE004, 0x0456, 0x014E, 0x5040, 0x000B, 0x301C),
            {"f": 0},
        )
    )
    cpu_ix = SH4CPU(elf_ix)
    ix_buf = alloc_guarded(cpu_ix.mem, b"\x00" * 16, align_mod4=0, writable=True)
    assert cpu_ix.call(elf_ix.resolve("f"), (ix_buf.ptr, 0x11223344)).r0 == 0x22446688

    # Writing to read-only .text must raise SH4MemoryFault!
    #   0x2452: mov.l r5, @r4; rts; nop -> called with r4 = CODE_BASE
    _run_snippet([0x2452, 0x000B, 0x0009], (CODE_BASE, 0xDEADBEEF), expect_exc=SH4MemoryFault)
    print("  [PASS] Sign-extending mov.b/mov.w, PC-rel mov.w/mov.l/mova, indexed/pref/movca, RO protect")

    # 4. Alignment traps on unaligned mov.l / mov.w
    # mov.l @r4, r0 (0x6042) with r4 = DATA_BASE + 1 -> SH4AlignmentError
    elf_al = load_elf32_sh_le(_build_synthetic_elf32_sh_le(struct.pack("<3H", 0x6042, 0x000B, 0x0009), {"f": 0}))
    cpu_al = SH4CPU(elf_al)
    al_buf = alloc_guarded(cpu_al.mem, b"\x00" * 16, align_mod4=0, writable=True)
    for bad_off in (1, 2, 3):
        try:
            cpu_al.call(elf_al.resolve("f"), (al_buf.ptr + bad_off,))
        except SH4AlignmentError:
            pass
        else:
            raise AssertionError(f"Unaligned mov.l at +{bad_off} did not trap!")
    # mov.w @r4, r0 (0x6041) with odd addr -> SH4AlignmentError
    elf_aw = load_elf32_sh_le(_build_synthetic_elf32_sh_le(struct.pack("<3H", 0x6041, 0x000B, 0x0009), {"f": 0}))
    cpu_aw = SH4CPU(elf_aw)
    aw_buf = alloc_guarded(cpu_aw.mem, b"\x00" * 16, align_mod4=0, writable=True)
    try:
        cpu_aw.call(elf_aw.resolve("f"), (aw_buf.ptr + 1,))
    except SH4AlignmentError:
        pass
    else:
        raise AssertionError("Unaligned mov.w at +1 did not trap!")
    print("  [PASS] Strict alignment traps (mov.l and mov.w)")

    # 5. shld / shad / rotr / rotl / rotcr / rotcl / swap.w / swap.b / xtrct
    # shld r5, r4; rts; mov r4, r0  -> 0x445D, 0x000B, 0x6043
    for val, sh, exp in (
        (0x12345678, 0, 0x12345678),
        (0x12345678, 12, 0x45678000),
        (0xF2345678, (-12) & M32, 0x000F2345),
        (0xF2345678, (-31) & M32, 0x00000001),
        (0xF2345678, (-32) & M32, 0x00000000),
        (0x80000000, (-1) & M32, 0x40000000),
    ):
        res, _ = _run_snippet([0x445D, 0x000B, 0x6043], (val, sh))
        assert res is not None and res.r0 == exp, f"shld({val:#x}, {sh:#x})={res.r0:#x} != {exp:#x}"

    # shad r5, r4; rts; mov r4, r0 -> 0x445C, 0x000B, 0x6043
    for val, sh, exp in (
        (0xF2345678, (-12) & M32, 0xFFFF2345),
        (0x72345678, (-12) & M32, 0x00072345),
        (0x80000000, (-32) & M32, 0xFFFFFFFF),
        (0x7FFFFFFF, (-32) & M32, 0x00000000),
        (0x00000001, 31, 0x80000000),
    ):
        res, _ = _run_snippet([0x445C, 0x000B, 0x6043], (val, sh))
        assert res is not None and res.r0 == exp

    # rotr r4 (0x4405), rotl r4 (0x4404), swap.w r4, r0 (0x6049), swap.b r4, r0 (0x6048), xtrct r5, r4 (0x245D)
    res, _ = _run_snippet([0x4405, 0x000B, 0x6043], (0x00000003,))
    assert res is not None and res.r0 == 0x80000001
    res, _ = _run_snippet([0x4404, 0x000B, 0x6043], (0x80000001,))
    assert res is not None and res.r0 == 0x00000003
    res, _ = _run_snippet([0x6049, 0x000B, 0x0009], (0x12345678,))
    assert res is not None and res.r0 == 0x56781234
    res, _ = _run_snippet([0x6048, 0x000B, 0x0009], (0x12345678,))
    assert res is not None and res.r0 == 0x12347856
    res, _ = _run_snippet([0x245D, 0x000B, 0x6043], (0x11223344, 0xAABBCCDD))
    assert res is not None and res.r0 == 0xCCDD1122
    print("  [PASS] Shifts, rotates, swap.b/w, and xtrct")

    # 6. addc, subc, negc, dmulu.l, dmuls.l, mul.l MACH poison, and/tst/xor/or #imm
    # addc with carry out: r4=0xFFFFFFFF, r5=1, init_t=0 -> r4=0, T=1 -> movt r0 -> r0=1
    res, _ = _run_snippet([0x345E, 0x0029, 0x000B, 0x0009], (0xFFFFFFFF, 1), init_t=0)
    assert res is not None and res.r0 == 1
    # addc with carry in: r4=0xFFFFFFFF, r5=0, init_t=1 -> r4=0, T=1
    res, _ = _run_snippet([0x345E, 0x0029, 0x000B, 0x0009], (0xFFFFFFFF, 0), init_t=1)
    assert res is not None and res.r0 == 1
    # subc borrow: r4=0, r5=0, init_t=1 -> r4=0xFFFFFFFF, T=1
    res, _ = _run_snippet([0x345A, 0x0029, 0x000B, 0x0009], (0, 0), init_t=1)
    assert res is not None and res.r0 == 1
    # dmulu.l r5, r4 (0x3455); sts mach, r0 (0x000A); sts macl, r1 (0x011A); xor r1, r0 (0x201A)
    res, _ = _run_snippet([0x3455, 0x000A, 0x011A, 0x201A, 0x000B, 0x0009], (0xFFFFFFFF, 0xFFFFFFFF))
    assert res is not None and res.r0 == (0xFFFFFFFE ^ 0x00000001)
    # mul.l r5, r4 (0x0457); sts mach, r0 (0x000A) -> MUST raise SH4MachPoisonError!
    _run_snippet([0x0457, 0x000A, 0x000B, 0x0009], (3, 7), expect_exc=SH4MachPoisonError)
    # mul.l r5, r4 (0x0457); sts macl, r0 (0x001A) -> succeeds cleanly with 21!
    res, _ = _run_snippet([0x0457, 0x001A, 0x000B, 0x0009], (3, 7))
    assert res is not None and res.r0 == 21
    # and #0xFF, r0 (0xC9FF) must zero-extend immediate (clearing upper 24 bits)
    res, _ = _run_snippet([0x6043, 0xC9FF, 0x000B, 0x0009], (0x123456AB,))
    assert res is not None and res.r0 == 0x000000AB
    print("  [PASS] addc/subc, dmulu.l, mul.l MACH poison trap, zero-extended #imm ops")

    # 7. Loops with dt + bf/s, delay-slot T semantics, and delay-slot illegal instruction traps
    # Sum 1..N using dt r4 (0x4410) and bf/s -4 (disp = -2 -> 0x8FFE) with add r4, r0 (0x304C) in slot!
    # Wait: let's trace carefully:
    #   PC+0: 0xE000  mov #0, r0
    #   PC+2: 0x304C  loop: add r4, r0
    #   PC+4: 0x4410  dt r4
    #   PC+6: 0x8FFC  bf/s loop   (target = 6 + 4 + (-4)*2 = 2!)
    #   PC+8: 0x0009  nop (delay slot)
    #   PC+10: 0x000B rts
    #   PC+12: 0x0009 nop
    res, _ = _run_snippet([0xE000, 0x304C, 0x4410, 0x8FFC, 0x0009, 0x000B, 0x0009], (10,))
    assert res is not None and res.r0 == 55

    # Verify bt/s evaluates T BEFORE delay slot modifies T:
    #   PC+0: 0x0018  sett
    #   PC+2: 0x8D01  bt/s +2 -> target = 2 + 4 + 2 = 8
    #   PC+4: 0x0008  clrt (delay slot clears T, but branch MUST still be taken!)
    #   PC+6: 0xE0FF  mov #-1, r0 (skipped!)
    #   PC+8: 0x000B  rts
    #   PC+10: 0x0029 movt r0 (r0 = 0 because delay slot cleared T)
    res, _ = _run_snippet([0x0018, 0x8D01, 0x0008, 0xE0FF, 0x000B, 0x0029])
    assert res is not None and res.r0 == 0

    # Verify bsr / jsr (with target register clobbered in delay slot) + sts.l/lds.l PR:
    #   PC+0:  0x4F22  sts.l pr, @-r15
    #   PC+2:  0xC703  mova @(3*4, PC), r0 -> (2&~3)+4+12 = 16 (subroutine at PC+16)
    #   PC+4:  0x400B  jsr @r0
    #   PC+6:  0xE005  mov #5, r0          (delay slot modifies r0 AFTER jsr latched target!)
    #   PC+8:  0x4F26  lds.l @r15+, pr
    #   PC+10: 0x000B  rts
    #   PC+12: 0x0009  nop
    #   PC+14: 0x0009  nop (padding to PC+16)
    #   PC+16: 0x000B  sub: rts
    #   PC+18: 0x700A  add #10, r0         -> returns 5 + 10 = 15
    res, _ = _run_snippet([0x4F22, 0xC703, 0x400B, 0xE005, 0x4F26, 0x000B, 0x0009, 0x0009, 0x000B, 0x700A])
    assert res is not None and res.r0 == 15, f"jsr delay-slot latch test failed: got {res.r0}"

    # Verify dmuls.l (-3 * 7 = -21 -> MACH=0xFFFFFFFF, MACL=0xFFFFFFEB) and cmp/gt vs cmp/hi:
    res, _ = _run_snippet([0x345D, 0x000A, 0x011A, 0x201A, 0x000B, 0x0009], ((-3) & M32, 7))
    assert res is not None and res.r0 == (0xFFFFFFFF ^ ((-21) & M32))
    # cmp/hi r5, r4 (0x3456): 0xFFFFFFFF > 1 unsigned -> T=1; cmp/gt r5, r4 (0x3457): -1 > 1 signed -> T=0
    res, _ = _run_snippet([0x3456, 0x0029, 0x000B, 0x0009], (0xFFFFFFFF, 1))
    assert res is not None and res.r0 == 1
    res, _ = _run_snippet([0x3457, 0x0029, 0x000B, 0x0009], (0xFFFFFFFF, 1))
    assert res is not None and res.r0 == 0
    # cmp/eq #-1, r0 (0x88FF): sign-extends -1 -> matches 0xFFFFFFFF
    res, _ = _run_snippet([0x6043, 0x88FF, 0x0029, 0x000B, 0x0009], (0xFFFFFFFF,))
    assert res is not None and res.r0 == 1

    # Illegal delay slots MUST fail loudly (even on not-taken bt/s!):
    # rts; mov.l @(0,PC), r0 -> SH4IllegalDelaySlotError
    _run_snippet([0x000B, 0xD000, 0x0000, 0x0000], expect_exc=SH4IllegalDelaySlotError)
    # rts; mov.w @(0,PC), r0 -> SH4IllegalDelaySlotError
    _run_snippet([0x000B, 0x9000, 0x0000], expect_exc=SH4IllegalDelaySlotError)
    # rts; mova @(0,PC), r0 -> SH4IllegalDelaySlotError
    _run_snippet([0x000B, 0xC700, 0x0000], expect_exc=SH4IllegalDelaySlotError)
    # bra +2; rts -> SH4IllegalDelaySlotError
    _run_snippet([0xA001, 0x000B, 0x0009, 0x0009], expect_exc=SH4IllegalDelaySlotError)
    # clrt; bt/s +2; mov.l @(0,PC), r0 -> SH4IllegalDelaySlotError even though NOT taken!
    _run_snippet([0x0008, 0x8D01, 0xD000, 0x000B, 0x0009], expect_exc=SH4IllegalDelaySlotError)
    print("  [PASS] Delayed branches (dt+bf/s, T evaluation order) & illegal delay-slot traps")

    # 8. Strict ABI & unknown opcode traps
    # Clobbering r8 without saving/restoring: mov #1, r8 (0xE801); rts; nop -> SH4AbiError
    _run_snippet([0xE801, 0x000B, 0x0009], expect_exc=SH4AbiError)
    # Properly saving/restoring r8 on stack:
    #   0x2F86: mov.l r8, @-r15
    #   0xE87F: mov #127, r8
    #   0x6083: mov r8, r0
    #   0x000B: rts
    #   0x68F6: mov.l @r15+, r8  (classic SH4 epilogue pop in rts delay slot!)
    res, _ = _run_snippet([0x2F86, 0xE87F, 0x6083, 0x000B, 0x68F6])
    assert res is not None and res.r0 == 127 and res.max_stack_used == 4
    # Unrestored r15: add #-4, r15 (0x7FFC); rts; nop -> SH4AbiError
    _run_snippet([0x7FFC, 0x000B, 0x0009], expect_exc=SH4AbiError)
    # Writing above entry SP: mov.l r4, @(0, r15) (0x1F40); rts; nop -> SH4AbiError
    _run_snippet([0x1F40, 0x000B, 0x0009], (0x12345678,), expect_exc=SH4AbiError)
    # Unknown opcode 0xFFFF -> SH4UnknownOpcodeError
    _run_snippet([0xFFFF, 0x000B, 0x0009], expect_exc=SH4UnknownOpcodeError)
    print("  [PASS] ABI checks (r8..r14, r15, caller stack guard, rts delay-slot pop) & unknown opcode trap")
    print("=== Self-Test Suite PASSED ===\n")


# ---------------------------------------------------------------------------
# CLI Entry Point
# ---------------------------------------------------------------------------

def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Verify QNX-assembled SH4 little-endian ChaCha20 & Poly1305 ELF .o kernels."
    )
    parser.add_argument(
        "--chacha",
        default=None,
        help=f"Path to ap_chacha20_sh4.o (default when no flags given: {DEFAULT_CHACHA_OBJ})",
    )
    parser.add_argument(
        "--poly",
        default=None,
        help=f"Path to ap_poly1305_sh4.o (default when no flags given: {DEFAULT_POLY_OBJ})",
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run emulator, ELF loader, and RFC 8439 reference self-test suite",
    )
    args = parser.parse_args(argv)

    if args.self_test:
        run_self_test()
        if args.chacha is None and args.poly is None:
            return 0

    chacha_path = args.chacha
    poly_path = args.poly
    if chacha_path is None and poly_path is None:
        chacha_path = DEFAULT_CHACHA_OBJ
        poly_path = DEFAULT_POLY_OBJ

    chacha_info: Optional[Dict[str, object]] = None
    poly_info: Optional[Dict[str, object]] = None

    if chacha_path is not None:
        chacha_info = verify_chacha20(chacha_path)

    if poly_path is not None:
        poly_info = verify_poly1305(poly_path)

    if chacha_info is not None and poly_info is not None:
        verify_aead(chacha_info, poly_info)

    print("ALL VERIFICATION CHECKS PASSED.")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (SH4Error, AssertionError) as exc:
        print(f"\n[FAIL] {type(exc).__name__}: {exc}", file=sys.stderr)
        sys.exit(1)
