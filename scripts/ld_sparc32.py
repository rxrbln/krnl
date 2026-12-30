#!/usr/bin/env python3
"""Minimal ELF32 big-endian SPARC (EM_SPARC) static & dynamic/PIC linker for krnl."""
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only

import os
import struct
import sys

EM_SPARC = 2
ET_EXEC = 2
ET_DYN = 3
PT_LOAD = 1
PT_DYNAMIC = 2
PT_INTERP = 3
PT_TLS = 7
SHT_PROGBITS = 1
SHT_SYMTAB = 2
SHT_RELA = 4
SHT_NOBITS = 8
SHF_WRITE = 1
SHF_ALLOC = 2
SHF_EXECINSTR = 4
SHF_TLS = 0x400
STB_LOCAL = 0
STB_GLOBAL = 1
STB_WEAK = 2
STT_TLS = 6
SHN_UNDEF = 0
SHN_ABS = 0xFFF1
SHN_COMMON = 0xFFF2

# SPARC32 relocations
R_SPARC_NONE = 0
R_SPARC_32 = 3
R_SPARC_WDISP30 = 7
R_SPARC_WDISP22 = 8
R_SPARC_HI22 = 9
R_SPARC_22 = 10
R_SPARC_13 = 11
R_SPARC_LO10 = 12
R_SPARC_GOT10 = 13
R_SPARC_GOT13 = 14
R_SPARC_GOT22 = 15
R_SPARC_PC10 = 16
R_SPARC_PC22 = 17
R_SPARC_WPLT30 = 18
R_SPARC_COPY = 19
R_SPARC_GLOB_DAT = 20
R_SPARC_RELATIVE = 22
R_SPARC_UA32 = 23
R_SPARC_TLS_IE_HI22 = 67
R_SPARC_TLS_IE_LO10 = 68
R_SPARC_TLS_IE_LD = 69
R_SPARC_TLS_IE_ADD = 71
R_SPARC_TLS_LE_HIX22 = 72
R_SPARC_TLS_LE_LOX10 = 73
R_SPARC_TLS_TPOFF32 = 78

# Dynamic tags
DT_NULL = 0
DT_NEEDED = 1
DT_HASH = 4
DT_STRTAB = 5
DT_SYMTAB = 6
DT_RELA = 7
DT_RELASZ = 8
DT_RELAENT = 9
DT_STRSZ = 10
DT_SYMENT = 11
DT_INIT = 12
DT_FINI = 13
DT_SONAME = 14
DT_INIT_ARRAY = 25
DT_FINI_ARRAY = 26
DT_INIT_ARRAYSZ = 27
DT_FINI_ARRAYSZ = 28

# A call of another object's function goes through a stub of this size, which takes the address from the function's GOT slot
PLT_STUB = 28

def align_up(v, a):
    if a <= 1:
        return v
    return (v + a - 1) & ~(a - 1)

def get_cstr(buf, off):
    end = buf.find(b"\x00", off)
    return buf[off:end].decode("latin1") if end != -1 else buf[off:].decode("latin1")

def elf_hash(name_bytes):
    h = 0
    for b in name_bytes:
        h = ((h << 4) + b) & 0xFFFFFFFF
        g = h & 0xF0000000
        if g:
            h ^= g >> 24
        h &= ~g & 0xFFFFFFFF
    return h

class Section:
    __slots__ = ("obj_id", "idx", "name", "sh_type", "flags", "align", "size", "data", "relas", "vaddr", "alive")
    def __init__(self, obj_id, idx, name, sh_type, flags, align, size, data):
        self.obj_id = obj_id
        self.idx = idx
        self.name = name
        self.sh_type = sh_type
        self.flags = flags
        self.align = max(align, 1)
        self.size = size
        self.data = bytearray(data) if sh_type != SHT_NOBITS else None
        self.relas = []
        self.vaddr = 0
        self.alive = False

class ObjFile:
    def __init__(self, obj_id, name, blob):
        self.obj_id = obj_id
        self.name = name
        if blob[:4] != b"\x7fELF" or blob[4] != 1 or blob[5] != 2:
            raise ValueError(f"{name}: not big-endian ELF32")
        e_machine, = struct.unpack_from(">H", blob, 18)
        if e_machine != EM_SPARC:
            raise ValueError(f"{name}: expected EM_SPARC (2), got {e_machine}")
        e_shoff, = struct.unpack_from(">I", blob, 32)
        e_shentsize, e_shnum, e_shstrndx = struct.unpack_from(">HHH", blob, 46)
        sh_hdrs = []
        for i in range(e_shnum):
            off = e_shoff + i * e_shentsize
            sh_hdrs.append(struct.unpack_from(">IIIIIIIIII", blob, off))
        shstr_off = sh_hdrs[e_shstrndx][4]
        shstr_sz = sh_hdrs[e_shstrndx][5]
        shstr = blob[shstr_off:shstr_off + shstr_sz]

        self.sections = []
        self.syms = []
        symtab_hdr = None
        for i, h in enumerate(sh_hdrs):
            sh_name, sh_type, sh_flags, sh_addr, sh_off, sh_size, sh_link, sh_info, sh_align, sh_entsz = h
            sname = get_cstr(shstr, sh_name)
            data = blob[sh_off:sh_off + sh_size] if sh_type != SHT_NOBITS else b""
            sec = Section(obj_id, i, sname, sh_type, sh_flags, sh_align, sh_size, data)
            self.sections.append(sec)
            if sh_type == SHT_SYMTAB:
                symtab_hdr = (sh_off, sh_size, sh_link)

        if symtab_hdr:
            s_off, s_sz, str_idx = symtab_hdr
            str_off, str_sz = sh_hdrs[str_idx][4], sh_hdrs[str_idx][5]
            strtab = blob[str_off:str_off + str_sz]
            for off in range(s_off, s_off + s_sz, 16):
                st_name, st_val, st_size, st_info, st_other, st_shndx = struct.unpack_from(">IIIBBH", blob, off)
                self.syms.append((get_cstr(strtab, st_name), st_val, st_size, st_info >> 4, st_info & 0xF, st_shndx))

        for i, h in enumerate(sh_hdrs):
            sh_name, sh_type, sh_flags, sh_addr, sh_off, sh_size, sh_link, sh_info, sh_align, sh_entsz = h
            if sh_type == SHT_RELA and sh_info < len(self.sections):
                target = self.sections[sh_info]
                for off in range(sh_off, sh_off + sh_size, 12):
                    r_off, r_info, r_addend = struct.unpack_from(">IIi", blob, off)
                    target.relas.append((r_off, r_info >> 8, r_info & 0xFF, r_addend))

def parse_archive(path):
    with open(path, "rb") as f:
        blob = f.read()
    if blob[:8] != b"!<arch>\n":
        raise ValueError(f"{path}: not an archive")
    pos = 8
    longnames = b""
    members = []
    while pos + 60 <= len(blob):
        hdr = blob[pos:pos + 60]
        pos += 60
        mname = hdr[:16].decode("latin1").strip()
        msize = int(hdr[48:58].decode("latin1").strip())
        mdata = blob[pos:pos + msize]
        pos += msize + (msize & 1)
        if mname in ("/", "/SYM64/"):
            continue
        if mname == "//":
            longnames = mdata
            continue
        if mname.startswith("/") and mname[1:].isdigit():
            off = int(mname[1:])
            end = longnames.find(b"/\n", off)
            if end == -1:
                end = longnames.find(b"\n", off)
            mname = longnames[off:end].decode("latin1")
        elif mname.endswith("/"):
            mname = mname[:-1]
        if mdata[:4] == b"\x7fELF":
            members.append((f"{path}({mname})", mdata))
    return members

def main():
    args = sys.argv[1:]
    script = ""
    out_path = ""
    inputs = []
    gc_sections = False
    is_shared = False
    is_pie = False
    soname = ""
    interp = ""
    i = 0
    while i < len(args):
        a = args[i]
        if a == "-T":
            script = args[i + 1]; i += 2
        elif a == "-o":
            out_path = args[i + 1]; i += 2
        elif a == "-shared":
            is_shared = True; i += 1
        elif a == "-pie":
            is_pie = True; i += 1
        elif a.startswith("--soname="):
            soname = a.split("=", 1)[1]; i += 1
        elif a in ("--soname", "-soname"):
            soname = args[i + 1]; i += 2
        elif a.startswith("--dynamic-linker="):
            interp = a.split("=", 1)[1]; i += 1
        elif a in ("--dynamic-linker", "-dynamic-linker"):
            interp = args[i + 1]; i += 2
        elif a in ("-z", "-e", "-m"):
            i += 2
        elif a == "--gc-sections":
            gc_sections = True; i += 1
        elif a.startswith("-"):
            i += 1
        else:
            inputs.append(a); i += 1

    is_dyn = is_shared or is_pie
    is_kernel = (not is_dyn) and ("sun4m" in script or "linker.ld" in script)

    objs = []
    archives = []
    needed_libs = []
    for p in inputs:
        if p.endswith(".a"):
            archives.append(parse_archive(p))
        elif p.endswith(".so") or ".so." in os.path.basename(p):
            base = os.path.basename(p)
            if base not in needed_libs:
                needed_libs.append(base)
        else:
            with open(p, "rb") as f:
                objs.append(ObjFile(len(objs), p, f.read()))

    # Pull in archive members needed to satisfy undefined global symbols.
    defined = {}
    def register_obj(o):
        for sname, sval, ssz, bind, stype, shndx in o.syms:
            if bind in (STB_GLOBAL, STB_WEAK) and shndx != SHN_UNDEF and sname:
                if sname not in defined or bind == STB_GLOBAL:
                    defined[sname] = (o, sval, ssz, bind, stype, shndx)

    for o in objs:
        register_obj(o)

    arch_used = [set() for _ in archives]
    arch_index = []
    for ai, members in enumerate(archives):
        idx_map = {}
        parsed = []
        for mi, (mname, mdata) in enumerate(members):
            mo = ObjFile(-1, mname, mdata)
            parsed.append(mo)
            for sname, sval, ssz, bind, stype, shndx in mo.syms:
                if bind in (STB_GLOBAL, STB_WEAK) and shndx != SHN_UNDEF and sname:
                    if sname not in idx_map:
                        idx_map[sname] = mi
        arch_index.append((parsed, idx_map))

    linker_syms = {
        "_kernel_start", "_bss_start", "_bss_end", "_stack_bottom", "_stack_top",
        "_trap_stack_bottom", "_trap_stack_top", "_kernel_end",
        "__init_array_start", "__init_array_end", "__fini_array_start", "__fini_array_end",
        "__tdata_start", "__tdata_end", "__tbss_end", "__user_image_end",
        "_GLOBAL_OFFSET_TABLE_",
    }

    changed = True
    while changed:
        changed = False
        undefs = set()
        for o in objs:
            for sname, sval, ssz, bind, stype, shndx in o.syms:
                if shndx == SHN_UNDEF and bind != STB_LOCAL and sname and sname not in defined and sname not in linker_syms:
                    undefs.add(sname)
        # the entry symbol, as ld's ENTRY(): crt1's _start from libc.a
        if not is_shared and "_start" not in defined:
            undefs.add("_start")
        for ai, (parsed, idx_map) in enumerate(arch_index):
            for u in list(undefs):
                if u in defined:
                    continue
                mi = idx_map.get(u)
                if mi is not None and mi not in arch_used[ai]:
                    arch_used[ai].add(mi)
                    mo = parsed[mi]
                    mo.obj_id = len(objs)
                    for s in mo.sections:
                        s.obj_id = mo.obj_id
                    objs.append(mo)
                    register_obj(mo)
                    changed = True

    # Handle SHN_COMMON symbols by creating synthetic BSS sections.
    for o in objs:
        for si, (sname, sval, ssz, bind, stype, shndx) in enumerate(o.syms):
            if shndx == SHN_COMMON and sname:
                if sname in defined and defined[sname][5] != SHN_COMMON:
                    continue
                sec = Section(o.obj_id, len(o.sections), f".bss.common.{sname}", SHT_NOBITS, SHF_ALLOC | SHF_WRITE, max(sval, 4), ssz, b"")
                o.sections.append(sec)
                o.syms[si] = (sname, 0, ssz, bind, stype, sec.idx)
                defined[sname] = (o, 0, ssz, bind, stype, sec.idx)

    # GC sections if requested (never GC exported globals in -shared).
    if gc_sections and not is_shared:
        roots = []
        for o in objs:
            for s in o.sections:
                if s.name in (".text.boot", ".text.traptable", ".text.user_entry") or \
                   s.name.startswith(".init_array") or s.name.startswith(".fini_array") or \
                   s.name.startswith(".ctors") or s.name.startswith(".dtors"):
                    roots.append(s)
        if "_start" in defined:
            o, _, _, _, _, shndx = defined["_start"]
            if shndx < len(o.sections):
                roots.append(o.sections[shndx])
        work = list(roots)
        for s in work:
            s.alive = True
        while work:
            cur = work.pop()
            co = objs[cur.obj_id]
            for _, sym_idx, _, _ in cur.relas:
                sname, sval, ssz, bind, stype, shndx = co.syms[sym_idx]
                if bind != STB_LOCAL and sname in defined:
                    to, _, _, _, _, tsh = defined[sname]
                    if tsh < len(to.sections) and not to.sections[tsh].alive:
                        to.sections[tsh].alive = True
                        work.append(to.sections[tsh])
                elif shndx != SHN_UNDEF and shndx < len(co.sections):
                    ts = co.sections[shndx]
                    if not ts.alive:
                        ts.alive = True
                        work.append(ts)
    else:
        for o in objs:
            for s in o.sections:
                if s.flags & SHF_ALLOC:
                    s.alive = True

    # Collect live ALLOC sections into output buckets.
    buckets = {
        "boot": [], "traptable": [], "text": [],
        "rodata": [], "init_array": [], "fini_array": [],
        "data": [], "tdata": [], "tbss": [], "bss": [],
    }
    for o in objs:
        for s in o.sections:
            if not s.alive or not (s.flags & SHF_ALLOC):
                continue
            n = s.name
            if n in (".text.boot", ".text.user_entry"):
                buckets["boot"].append(s)
            elif n == ".text.traptable":
                buckets["traptable"].append(s)
            elif n.startswith(".init_array") or n.startswith(".ctors"):
                buckets["init_array"].append(s)
            elif n.startswith(".fini_array") or n.startswith(".dtors"):
                buckets["fini_array"].append(s)
            elif (s.flags & SHF_TLS) and s.sh_type != SHT_NOBITS:
                buckets["tdata"].append(s)
            elif (s.flags & SHF_TLS) and s.sh_type == SHT_NOBITS:
                buckets["tbss"].append(s)
            elif s.sh_type == SHT_NOBITS:
                buckets["bss"].append(s)
            elif s.flags & SHF_EXECINSTR:
                buckets["text"].append(s)
            elif s.flags & SHF_WRITE:
                buckets["data"].append(s)
            else:
                buckets["rodata"].append(s)

    buckets["init_array"].sort(key=lambda s: s.name)
    buckets["fini_array"].sort(key=lambda s: s.name)

    # Pre-scan dynamic relocations to size .dynsym, .dynstr, .hash, .got, .plt, .rela.dyn.
    dynsyms = []        # list of (name, bind, stype, defined_tuple_or_None)
    dynsym_map = {}     # name -> index (>= 1)
    got_slots = {}      # key -> slot_index (4 bytes each)
    got_order = []      # list of (kind, key, info)
    plt_slots = {}      # name -> stub_index (PLT_STUB bytes each)
    plt_order = []      # list of name
    data_relas_n = 0

    if is_dyn:
        def ensure_dynsym(sname, bind=STB_GLOBAL, stype=0):
            if sname in dynsym_map:
                return dynsym_map[sname]
            idx = len(dynsyms) + 1
            dynsym_map[sname] = idx
            d = defined.get(sname)
            if d is not None:
                dynsyms.append((sname, d[3], d[4], d))
            else:
                dynsyms.append((sname, bind, stype, None))
            return idx

        # Export all defined global/weak symbols from live sections.
        for sname, d in defined.items():
            o, sval, ssz, bind, stype, shndx = d
            if shndx == SHN_ABS or (shndx < len(o.sections) and o.sections[shndx].alive):
                ensure_dynsym(sname, bind, stype)

        for o in objs:
            for s in o.sections:
                if not s.alive or s.data is None or not s.relas:
                    continue
                for r_off, sym_idx, r_type, r_addend in s.relas:
                    if r_type == R_SPARC_NONE:
                        continue
                    sname, sval, ssz, bind, stype, shndx = o.syms[sym_idx]
                    is_ext = (bind != STB_LOCAL and sname not in defined and sname not in linker_syms)
                    if is_ext:
                        ensure_dynsym(sname, bind, stype)

                    if r_type in (R_SPARC_GOT10, R_SPARC_GOT13, R_SPARC_GOT22):
                        if bind != STB_LOCAL and sname:
                            key = ("glob", sname)
                            if key not in got_slots:
                                got_slots[key] = len(got_order)
                                if sname not in linker_syms:
                                    ensure_dynsym(sname, bind, stype)
                                got_order.append(("glob", sname, None))
                        else:
                            key = ("loc", o.obj_id, shndx, sval + r_addend)
                            if key not in got_slots:
                                got_slots[key] = len(got_order)
                                got_order.append(("loc", key, (o, shndx, sval + r_addend)))
                    elif r_type in (R_SPARC_TLS_IE_HI22, R_SPARC_TLS_IE_LO10):
                        if bind != STB_LOCAL and sname:
                            key = ("tls_glob", sname)
                            if key not in got_slots:
                                got_slots[key] = len(got_order)
                                ensure_dynsym(sname, bind, STT_TLS)
                                got_order.append(("tls_glob", sname, None))
                        else:
                            key = ("tls_loc", o.obj_id, shndx, sval + r_addend)
                            if key not in got_slots:
                                got_slots[key] = len(got_order)
                                got_order.append(("tls_loc", key, (o, shndx, sval + r_addend)))
                    elif r_type == R_SPARC_WPLT30:
                        if is_ext:
                            if sname not in plt_slots:
                                plt_slots[sname] = len(plt_order)
                                plt_order.append(sname)
                            if ("glob", sname) not in got_slots:
                                got_slots[("glob", sname)] = len(got_order)
                                got_order.append(("glob", sname, None))
                    elif r_type in (R_SPARC_32, R_SPARC_UA32):
                        if s.flags & SHF_ALLOC:
                            data_relas_n += 1

        # Build .dynstr and .hash now (sizes are fixed before layout).
        dynstr = bytearray(b"\x00")
        dynstr_map = {"": 0}
        def add_dynstr(text):
            if text in dynstr_map:
                return dynstr_map[text]
            off = len(dynstr)
            dynstr.extend(text.encode("latin1") + b"\x00")
            dynstr_map[text] = off
            return off

        needed_offs = [add_dynstr(lib) for lib in needed_libs]
        soname_off = add_dynstr(soname) if soname else 0
        dynsym_name_offs = [add_dynstr(sn) for sn, _, _, _ in dynsyms]

        nchain = len(dynsyms) + 1
        nbucket = max(1, nchain // 2)
        hash_buckets = [0] * nbucket
        hash_chains = [0] * nchain
        for idx, (sn, _, _, _) in enumerate(dynsyms, start=1):
            b = elf_hash(sn.encode("latin1")) % nbucket
            hash_chains[idx] = hash_buckets[b]
            hash_buckets[b] = idx
        hash_data = bytearray(struct.pack(">II", nbucket, nchain))
        for v in hash_buckets:
            hash_data.extend(struct.pack(">I", v))
        for v in hash_chains:
            hash_data.extend(struct.pack(">I", v))

        interp_data = (interp.encode("latin1") + b"\x00") if interp else b""
        dynsym_size = (len(dynsyms) + 1) * 16
        rela_dyn_count = len(got_order) + data_relas_n
        rela_dyn_size = rela_dyn_count * 12
        got_size = max(4, len(got_order) * 4)
        plt_size = len(plt_order) * PLT_STUB
        dyn_entries_max = len(needed_offs) + 20
        dynamic_size = dyn_entries_max * 8

    # Layout virtual addresses.
    sym_vals = {}
    base_va = 0x00004000 if is_kernel else (0x00000000 if is_dyn else 0x10000000)
    cur = base_va
    if is_kernel:
        sym_vals["_kernel_start"] = cur

    def place(sec_list, min_align=1):
        nonlocal cur
        cur = align_up(cur, min_align)
        start = cur
        for s in sec_list:
            cur = align_up(cur, s.align)
            s.vaddr = cur
            cur += s.size
        return start, cur

    if is_dyn:
        # Place ELF header + phdrs at vaddr 0 in the first R segment, then metadata, then text, then RW.
        # Reserve 4096 bytes for ELF header + program headers at vaddr 0.
        ro_start = 0
        cur = 4096
        interp_va = cur
        cur += len(interp_data)
        cur = align_up(cur, 4)
        hash_va = cur
        cur += len(hash_data)
        cur = align_up(cur, 4)
        dynsym_va = cur
        cur += dynsym_size
        dynstr_va = cur
        cur += len(dynstr)
        cur = align_up(cur, 4)
        rela_dyn_va = cur
        cur += rela_dyn_size
        place(buckets["rodata"], 4)
        ro_end = cur

        cur = align_up(cur, 4096)
        text_start = cur
        place(buckets["boot"], 4)
        place(buckets["text"], 4)
        plt_va = align_up(cur, 4)
        cur = plt_va + plt_size
        text_end = cur

        cur = align_up(cur, 4096)
        rw_start = cur
        dynamic_va = cur
        cur += dynamic_size
        cur = align_up(cur, 4)
        got_va = cur
        sym_vals["_GLOBAL_OFFSET_TABLE_"] = got_va
        cur += got_size
        sym_vals["__init_array_start"], sym_vals["__init_array_end"] = place(buckets["init_array"], 4)
        sym_vals["__fini_array_start"], sym_vals["__fini_array_end"] = place(buckets["fini_array"], 4)
        place(buckets["data"], 4)
        sym_vals["__tdata_start"], sym_vals["__tdata_end"] = place(buckets["tdata"], 64)
        _, sym_vals["__tbss_end"] = place(buckets["tbss"], 1)
        rw_file_end = sym_vals["__tdata_end"]

        cur = align_up(cur, 4096)
        sym_vals["_bss_start"], sym_vals["_bss_end"] = place(buckets["bss"], 4)
        sym_vals["__user_image_end"] = cur
        rw_mem_end = cur
    else:
        text_start = cur
        place(buckets["boot"], 4)
        if is_kernel and buckets["traptable"]:
            place(buckets["traptable"], 4096)
        place(buckets["text"], 4)
        text_end = cur

        cur = align_up(cur, 4096)
        ro_start = cur
        place(buckets["rodata"], 4)
        sym_vals["__init_array_start"], sym_vals["__init_array_end"] = place(buckets["init_array"], 4)
        sym_vals["__fini_array_start"], sym_vals["__fini_array_end"] = place(buckets["fini_array"], 4)
        ro_end = cur

        cur = align_up(cur, 4096)
        rw_start = cur
        place(buckets["data"], 4)
        sym_vals["__tdata_start"], sym_vals["__tdata_end"] = place(buckets["tdata"], 64)
        _, sym_vals["__tbss_end"] = place(buckets["tbss"], 1)
        rw_file_end = sym_vals["__tdata_end"]

        cur = align_up(cur, 4096)
        sym_vals["_bss_start"], sym_vals["_bss_end"] = place(buckets["bss"], 4)
        if is_kernel:
            cur = align_up(cur, 16)
            sym_vals["_bss_end"] = cur
            sym_vals["_stack_bottom"] = cur
            cur += 32768
            sym_vals["_stack_top"] = cur
            sym_vals["_trap_stack_bottom"] = cur
            cur += 32768
            sym_vals["_trap_stack_top"] = cur
            cur = align_up(cur, 4096)
            sym_vals["_kernel_end"] = cur
        else:
            sym_vals["__user_image_end"] = cur
        rw_mem_end = cur

    # Compute final symbol values.
    global_addr = dict(sym_vals)
    for sname, (o, sval, ssz, bind, stype, shndx) in defined.items():
        if shndx == SHN_ABS:
            global_addr[sname] = sval
        elif shndx < len(o.sections):
            global_addr[sname] = o.sections[shndx].vaddr + sval

    tls_total = align_up(sym_vals["__tbss_end"] - sym_vals["__tdata_start"], 64)
    tdata_start = sym_vals["__tdata_start"]

    # Build dynamic relocations and GOT/PLT contents when is_dyn.
    rela_dyn = bytearray()
    got_data = bytearray(got_size) if is_dyn else None
    plt_data = bytearray(plt_size) if is_dyn else None

    if is_dyn:
        for slot_i, (kind, key, info) in enumerate(got_order):
            slot_va = got_va + slot_i * 4
            if kind == "glob":
                sname = key
                if sname in linker_syms:
                    val = sym_vals[sname]
                    rela_dyn.extend(struct.pack(">IIi", slot_va, R_SPARC_RELATIVE, val))
                else:
                    dsym = dynsym_map[sname]
                    rela_dyn.extend(struct.pack(">IIi", slot_va, (dsym << 8) | R_SPARC_GLOB_DAT, 0))
            elif kind == "loc":
                o, shndx, off_val = info
                target = (o.sections[shndx].vaddr + off_val) if shndx < len(o.sections) else off_val
                rela_dyn.extend(struct.pack(">IIi", slot_va, R_SPARC_RELATIVE, target))
            elif kind == "tls_glob":
                sname = key
                dsym = dynsym_map[sname]
                rela_dyn.extend(struct.pack(">IIi", slot_va, (dsym << 8) | R_SPARC_TLS_TPOFF32, 0))
            elif kind == "tls_loc":
                o, shndx, off_val = info
                target = (o.sections[shndx].vaddr + off_val) - tdata_start
                rela_dyn.extend(struct.pack(">IIi", slot_va, R_SPARC_TLS_TPOFF32, target))

        for stub_i, sname in enumerate(plt_order):
            off = stub_i * PLT_STUB
            to_got = got_va + got_slots[("glob", sname)] * 4 - (plt_va + off + 4)
            struct.pack_into(">7I", plt_data, off,
                             0x8210000F,                      # mov %o7, %g1
                             0x40000002,                      # call .+8
                             0x05000000 | to_got >> 10,       # sethi %hi(to_got), %g2
                             0x8410A000 | (to_got & 0x3FF),   # or %g2, %lo(to_got), %g2
                             0xC403C002,                      # ld [%o7 + %g2], %g2
                             0x81C0A000,                      # jmp %g2
                             0x9E100001)                      # mov %g1, %o7

    # Apply relocations.
    for o in objs:
        for s in o.sections:
            if not s.alive or s.data is None or not s.relas:
                continue
            for r_off, sym_idx, r_type, r_addend in s.relas:
                if r_type == R_SPARC_NONE:
                    continue
                sname, sval, ssz, bind, stype, shndx = o.syms[sym_idx]
                is_ext = (bind != STB_LOCAL and sname not in global_addr)
                if bind != STB_LOCAL and sname in global_addr:
                    S = global_addr[sname]
                elif shndx == SHN_UNDEF:
                    if bind == STB_WEAK or is_dyn:
                        S = 0
                    else:
                        raise RuntimeError(f"undefined symbol '{sname}' referenced by {o.name}:{s.name}")
                elif shndx == SHN_ABS:
                    S = sval
                else:
                    S = o.sections[shndx].vaddr + sval
                P = s.vaddr + r_off
                A = r_addend

                if r_type in (R_SPARC_32, R_SPARC_UA32):
                    if is_dyn:
                        if is_ext:
                            dsym = dynsym_map[sname]
                            rela_dyn.extend(struct.pack(">IIi", P, (dsym << 8) | r_type, A))
                        else:
                            rela_dyn.extend(struct.pack(">IIi", P, R_SPARC_RELATIVE, (S + A) & 0xFFFFFFFF))
                        struct.pack_into(">I", s.data, r_off, 0)
                    else:
                        struct.pack_into(">I", s.data, r_off, (S + A) & 0xFFFFFFFF)
                elif r_type == R_SPARC_WDISP30:
                    w, = struct.unpack_from(">I", s.data, r_off)
                    disp = ((S + A - P) >> 2) & 0x3FFFFFFF
                    struct.pack_into(">I", s.data, r_off, (w & 0xC0000000) | disp)
                elif r_type == R_SPARC_WPLT30:
                    target = (plt_va + plt_slots[sname] * PLT_STUB) if (is_dyn and is_ext) else (S + A)
                    w, = struct.unpack_from(">I", s.data, r_off)
                    disp = ((target - P) >> 2) & 0x3FFFFFFF
                    struct.pack_into(">I", s.data, r_off, (w & 0xC0000000) | disp)
                elif r_type == R_SPARC_WDISP22:
                    w, = struct.unpack_from(">I", s.data, r_off)
                    disp = ((S + A - P) >> 2) & 0x003FFFFF
                    struct.pack_into(">I", s.data, r_off, (w & 0xFFC00000) | disp)
                elif r_type == R_SPARC_HI22:
                    w, = struct.unpack_from(">I", s.data, r_off)
                    struct.pack_into(">I", s.data, r_off, (w & 0xFFC00000) | (((S + A) >> 10) & 0x003FFFFF))
                elif r_type == R_SPARC_22:
                    w, = struct.unpack_from(">I", s.data, r_off)
                    struct.pack_into(">I", s.data, r_off, (w & 0xFFC00000) | ((S + A) & 0x003FFFFF))
                elif r_type == R_SPARC_13:
                    w, = struct.unpack_from(">I", s.data, r_off)
                    struct.pack_into(">I", s.data, r_off, (w & 0xFFFFE000) | ((S + A) & 0x00001FFF))
                elif r_type == R_SPARC_LO10:
                    w, = struct.unpack_from(">I", s.data, r_off)
                    struct.pack_into(">I", s.data, r_off, (w & 0xFFFFFC00) | ((S + A) & 0x000003FF))
                elif r_type in (R_SPARC_GOT10, R_SPARC_GOT13, R_SPARC_GOT22):
                    key = ("glob", sname) if (bind != STB_LOCAL and sname) else ("loc", o.obj_id, shndx, sval + r_addend)
                    G = got_slots[key] * 4
                    w, = struct.unpack_from(">I", s.data, r_off)
                    if r_type == R_SPARC_GOT10:
                        struct.pack_into(">I", s.data, r_off, (w & 0xFFFFFC00) | (G & 0x000003FF))
                    elif r_type == R_SPARC_GOT13:
                        struct.pack_into(">I", s.data, r_off, (w & 0xFFFFE000) | (G & 0x00001FFF))
                    else:
                        struct.pack_into(">I", s.data, r_off, (w & 0xFFC00000) | ((G >> 10) & 0x003FFFFF))
                elif r_type == R_SPARC_PC10:
                    w, = struct.unpack_from(">I", s.data, r_off)
                    struct.pack_into(">I", s.data, r_off, (w & 0xFFFFFC00) | ((S + A - P) & 0x000003FF))
                elif r_type == R_SPARC_PC22:
                    w, = struct.unpack_from(">I", s.data, r_off)
                    struct.pack_into(">I", s.data, r_off, (w & 0xFFC00000) | (((S + A - P) >> 10) & 0x003FFFFF))
                elif r_type in (R_SPARC_TLS_IE_HI22, R_SPARC_TLS_IE_LO10):
                    key = ("tls_glob", sname) if (bind != STB_LOCAL and sname) else ("tls_loc", o.obj_id, shndx, sval + r_addend)
                    G = got_slots[key] * 4
                    w, = struct.unpack_from(">I", s.data, r_off)
                    if r_type == R_SPARC_TLS_IE_HI22:
                        struct.pack_into(">I", s.data, r_off, (w & 0xFFC00000) | ((G >> 10) & 0x003FFFFF))
                    else:
                        struct.pack_into(">I", s.data, r_off, (w & 0xFFFFFC00) | (G & 0x000003FF))
                elif r_type in (R_SPARC_TLS_IE_LD, R_SPARC_TLS_IE_ADD):
                    pass
                elif r_type == R_SPARC_TLS_LE_HIX22:
                    tpoff = (S + A - tdata_start) - tls_total
                    w, = struct.unpack_from(">I", s.data, r_off)
                    struct.pack_into(">I", s.data, r_off, (w & 0xFFC00000) | (((~tpoff) >> 10) & 0x003FFFFF))
                elif r_type == R_SPARC_TLS_LE_LOX10:
                    tpoff = (S + A - tdata_start) - tls_total
                    w, = struct.unpack_from(">I", s.data, r_off)
                    struct.pack_into(">I", s.data, r_off, (w & 0xFFFFE000) | ((tpoff & 0x3FF) | 0x1C00))
                else:
                    raise RuntimeError(f"unsupported SPARC32 reloc type {r_type} in {o.name}:{s.name}")

    entry = global_addr.get("_start", base_va) if not is_shared else 0

    # Emit ELF32 big-endian output.
    if is_kernel:
        hdr_size = 4096
        file_sz = rw_file_end - base_va
        mem_sz = rw_mem_end - base_va
        img = bytearray(hdr_size + file_sz)
        for bname in ("boot", "traptable", "text", "rodata", "init_array", "fini_array", "data", "tdata"):
            for s in buckets[bname]:
                if s.data:
                    foff = hdr_size + (s.vaddr - base_va)
                    img[foff:foff + len(s.data)] = s.data
        ehdr = struct.pack(">4sBBBBB7sHHIIIIIHHHHHH",
                           b"\x7fELF", 1, 2, 1, 0, 0, b"\x00" * 7,
                           ET_EXEC, EM_SPARC, 1, entry, 52, 0, 0, 52, 32, 1, 0, 0, 0)
        paddr = (base_va + 0xF0000000) & 0xFFFFFFFF
        phdr = struct.pack(">IIIIIIII", PT_LOAD, hdr_size, base_va, paddr, file_sz, mem_sz, 7, 4096)
        img[0:52] = ehdr
        img[52:84] = phdr
    elif is_dyn:
        # Assemble .dynsym and .dynamic
        dynsym_data = bytearray(16)  # index 0 = STN_UNDEF
        for (sn, bind, stype, d), name_off in zip(dynsyms, dynsym_name_offs):
            if d is None:
                st_val, st_size, st_shndx = 0, 0, SHN_UNDEF
            else:
                o, sval, ssz, _, _, shndx = d
                st_size = ssz
                if stype == STT_TLS:
                    st_val = (o.sections[shndx].vaddr + sval) - tdata_start
                    st_shndx = 1
                elif shndx == SHN_ABS:
                    st_val, st_shndx = sval, SHN_ABS
                else:
                    st_val, st_shndx = o.sections[shndx].vaddr + sval, 1
            dynsym_data.extend(struct.pack(">IIIBBH", name_off, st_val & 0xFFFFFFFF, st_size, (bind << 4) | (stype & 0xF), 0, st_shndx))

        dyn_entries = []
        for noff in needed_offs:
            dyn_entries.append((DT_NEEDED, noff))
        if soname:
            dyn_entries.append((DT_SONAME, soname_off))
        dyn_entries.append((DT_HASH, hash_va))
        dyn_entries.append((DT_STRTAB, dynstr_va))
        dyn_entries.append((DT_SYMTAB, dynsym_va))
        dyn_entries.append((DT_STRSZ, len(dynstr)))
        dyn_entries.append((DT_SYMENT, 16))
        if len(rela_dyn) > 0:
            dyn_entries.append((DT_RELA, rela_dyn_va))
            dyn_entries.append((DT_RELASZ, len(rela_dyn)))
            dyn_entries.append((DT_RELAENT, 12))
        init_sz = sym_vals["__init_array_end"] - sym_vals["__init_array_start"]
        if init_sz > 0:
            dyn_entries.append((DT_INIT_ARRAY, sym_vals["__init_array_start"]))
            dyn_entries.append((DT_INIT_ARRAYSZ, init_sz))
        fini_sz = sym_vals["__fini_array_end"] - sym_vals["__fini_array_start"]
        if fini_sz > 0:
            dyn_entries.append((DT_FINI_ARRAY, sym_vals["__fini_array_start"]))
            dyn_entries.append((DT_FINI_ARRAYSZ, fini_sz))
        for tag, sname in ((DT_INIT, "_init"), (DT_FINI, "_fini")):
            if sname in defined:
                dyn_entries.append((tag, global_addr[sname]))
        dyn_entries.append((DT_NULL, 0))
        dynamic_data = bytearray()
        for tag, val in dyn_entries:
            dynamic_data.extend(struct.pack(">II", tag, val & 0xFFFFFFFF))

        # Segment 0 (R): vaddr 0..ro_end (file offset 0..ro_end)
        # Segment 1 (RX): text_start..text_end
        # Segment 2 (RW): rw_start..rw_mem_end
        ro_buf = bytearray(ro_end)
        ro_buf[interp_va:interp_va + len(interp_data)] = interp_data
        ro_buf[hash_va:hash_va + len(hash_data)] = hash_data
        ro_buf[dynsym_va:dynsym_va + len(dynsym_data)] = dynsym_data
        ro_buf[dynstr_va:dynstr_va + len(dynstr)] = dynstr
        ro_buf[rela_dyn_va:rela_dyn_va + len(rela_dyn)] = rela_dyn
        for s in buckets["rodata"]:
            if s.data:
                ro_buf[s.vaddr:s.vaddr + len(s.data)] = s.data

        text_fsz = text_end - text_start
        text_buf = bytearray(text_fsz)
        for bn in ("boot", "text"):
            for s in buckets[bn]:
                if s.data:
                    rel = s.vaddr - text_start
                    text_buf[rel:rel + len(s.data)] = s.data
        text_buf[plt_va - text_start:] = plt_data

        rw_fsz = rw_file_end - rw_start
        rw_msz = rw_mem_end - rw_start
        rw_buf = bytearray(rw_fsz)
        rw_buf[dynamic_va - rw_start:dynamic_va - rw_start + len(dynamic_data)] = dynamic_data
        rw_buf[got_va - rw_start:got_va - rw_start + len(got_data)] = got_data
        for bn in ("init_array", "fini_array", "data", "tdata"):
            for s in buckets[bn]:
                if s.data:
                    rel = s.vaddr - rw_start
                    rw_buf[rel:rel + len(s.data)] = s.data

        text_foff = align_up(len(ro_buf), 4096)
        rw_foff = align_up(text_foff + len(text_buf), 4096)
        img = bytearray(rw_foff + len(rw_buf))
        img[0:len(ro_buf)] = ro_buf
        img[text_foff:text_foff + len(text_buf)] = text_buf
        img[rw_foff:rw_foff + len(rw_buf)] = rw_buf

        phdrs = []
        phdrs.append(struct.pack(">IIIIIIII", PT_LOAD, 0, 0, 0, len(ro_buf), len(ro_buf), 4, 4096))
        if text_fsz > 0:
            phdrs.append(struct.pack(">IIIIIIII", PT_LOAD, text_foff, text_start, text_start, text_fsz, text_fsz, 5, 4096))
        phdrs.append(struct.pack(">IIIIIIII", PT_LOAD, rw_foff, rw_start, rw_start, rw_fsz, rw_msz, 6, 4096))
        if interp_data:
            phdrs.append(struct.pack(">IIIIIIII", PT_INTERP, interp_va, interp_va, interp_va, len(interp_data), len(interp_data), 4, 1))
        dyn_foff = rw_foff + (dynamic_va - rw_start)
        phdrs.append(struct.pack(">IIIIIIII", PT_DYNAMIC, dyn_foff, dynamic_va, dynamic_va, len(dynamic_data), len(dynamic_data), 6, 4))
        tls_memsz = sym_vals["__tbss_end"] - sym_vals["__tdata_start"]
        if tls_memsz > 0:
            tls_filesz = sym_vals["__tdata_end"] - sym_vals["__tdata_start"]
            tls_foff = rw_foff + (sym_vals["__tdata_start"] - rw_start)
            phdrs.append(struct.pack(">IIIIIIII", PT_TLS, tls_foff, sym_vals["__tdata_start"], sym_vals["__tdata_start"], tls_filesz, tls_memsz, 4, 64))

        ehdr = struct.pack(">4sBBBBB7sHHIIIIIHHHHHH",
                           b"\x7fELF", 1, 2, 1, 0, 0, b"\x00" * 7,
                           ET_DYN, EM_SPARC, 1, entry, 52, 0, 0, 52, 32, len(phdrs), 0, 0, 0)
        img[0:52] = ehdr
        po = 52
        for ph in phdrs:
            img[po:po + 32] = ph
            po += 32
    else:
        segs = [
            (text_start, text_end - text_start, text_end - text_start, 5, ("boot", "text")),
            (ro_start, ro_end - ro_start, ro_end - ro_start, 4, ("rodata", "init_array", "fini_array")),
            (rw_start, rw_file_end - rw_start, rw_mem_end - rw_start, 6, ("data", "tdata")),
        ]
        segs = [sg for sg in segs if sg[2] > 0]
        ph_off = 52
        foff = 4096
        phdrs = bytearray()
        body = bytearray()
        for va, fsz, msz, fl, bnames in segs:
            seg_off = foff + (va & 0xFFF)
            if seg_off > foff:
                body.extend(b"\x00" * (seg_off - foff))
                foff = seg_off
            seg_data = bytearray(fsz)
            for bn in bnames:
                for s in buckets[bn]:
                    if s.data:
                        rel = s.vaddr - va
                        seg_data[rel:rel + len(s.data)] = s.data
            body.extend(seg_data)
            phdrs.extend(struct.pack(">IIIIIIII", PT_LOAD, foff, va, va, fsz, msz, fl, 4096))
            foff += fsz
            pad = align_up(foff, 4096) - foff
            if pad:
                body.extend(b"\x00" * pad)
                foff += pad
        img = bytearray(4096) + body
        ehdr = struct.pack(">4sBBBBB7sHHIIIIIHHHHHH",
                           b"\x7fELF", 1, 2, 1, 0, 0, b"\x00" * 7,
                           ET_EXEC, EM_SPARC, 1, entry, ph_off, 0, 0, 52, 32, len(segs), 0, 0, 0)
        img[0:52] = ehdr
        img[52:52 + len(phdrs)] = phdrs

    with open(out_path, "wb") as f:
        f.write(img)

if __name__ == "__main__":
    main()
