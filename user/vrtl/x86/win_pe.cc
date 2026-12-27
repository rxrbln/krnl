// vrtl: Win32 PE32 executable & DLL loader, base relocations, exports, IAT imports, path translation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"

#include "libc/dirent.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

uint16_t get16(const uint8_t* p) { uint16_t v = 0; memcpy(&v, p, 2); return v; }
uint32_t get32(const uint8_t* p) { uint32_t v = 0; memcpy(&v, p, 4); return v; }

// Case-insensitive single directory lookup
std::string find_in_dir_ci(const std::string& dir, const std::string& name) {
    const std::string direct = dir.empty() ? name : (dir + "/" + name);
    struct stat st{};
    if (::stat(direct.c_str(), &st) == 0) return direct;
    DIR* d = ::opendir(dir.empty() ? "." : dir.c_str());
    if (!d) return {};
    const std::string want = Win::to_lower(name);
    std::string found;
    while (dirent* e = ::readdir(d)) {
        if (Win::to_lower(e->d_name) == want) {
            found = dir.empty() ? std::string(e->d_name) : (dir + "/" + e->d_name);
            break;
        }
    }
    ::closedir(d);
    return found;
}

} // namespace

void Win::add_drive(char letter, const char* host_path, bool is_cdrom) {
    if (!host_path || !*host_path) return;
    if (letter >= 'a' && letter <= 'z') letter = static_cast<char>(letter - 'a' + 'A');
    if (letter < 'A' || letter > 'Z') return;
    _drives[letter - 'A'] = {host_path, is_cdrom};
}

std::string Win::translate_path(const std::string& win_path) const {
    if (win_path.empty()) return {};
    std::string p = win_path;
    for (char& c : p) if (c == '\\') c = '/';
    // Strip optional Windows drive prefix ("C:/..." or "D:/...")
    bool absolute = false;
    char drive = 0;
    if (p.size() >= 2 && ((p[0] >= 'A' && p[0] <= 'Z') || (p[0] >= 'a' && p[0] <= 'z')) && p[1] == ':') {
        drive = (p[0] >= 'a' && p[0] <= 'z') ? static_cast<char>(p[0] - 'a' + 'A') : p[0];
        p = p.substr(2);
        if (!p.empty() && p[0] == '/') {
            absolute = true;
            while (!p.empty() && p[0] == '/') p.erase(p.begin());
        }
    } else if (!p.empty() && p[0] == '/') {
        // Already a krnl/POSIX absolute path
        struct stat st{};
        if (::stat(p.c_str(), &st) == 0) return p;
        absolute = true;
        while (!p.empty() && p[0] == '/') p.erase(p.begin());
    }

    // Walk components case-insensitively starting from mapped drive root, exe_dir, or cwd
    std::string base = absolute ? _exe_dir : _cwd;
    if (drive >= 'A' && drive <= 'Z' && !_drives[drive - 'A'].host_dir.empty()) {
        base = _drives[drive - 'A'].host_dir;
    }
    size_t pos = 0;
    std::string cur = base;
    while (pos < p.size()) {
        const size_t next = p.find('/', pos);
        const std::string seg = next == std::string::npos ? p.substr(pos) : p.substr(pos, next - pos);
        pos = next == std::string::npos ? p.size() : next + 1u;
        if (seg.empty() || seg == ".") continue;
        if (seg == "..") {
            const size_t sl = cur.find_last_of('/');
            cur = sl == std::string::npos ? "." : (sl == 0 ? "/" : cur.substr(0, sl));
            continue;
        }
        const std::string hit = find_in_dir_ci(cur, seg);
        if (!hit.empty()) {
            cur = hit;
        } else {
            cur = cur.empty() ? seg : (cur + "/" + seg);
        }
    }
    return cur;
}

Win::Module* Win::find_module_by_name(const std::string& name_lower) {
    for (Module& m : _modules) {
        if (m.name == name_lower) return &m;
    }
    // Also match without ".dll" suffix
    const std::string with_dll = name_lower.find('.') == std::string::npos ? (name_lower + ".dll") : name_lower;
    for (Module& m : _modules) {
        if (m.name == with_dll) return &m;
    }
    return nullptr;
}

Win::Module* Win::find_module_by_handle(uint32_t hmod) {
    if (hmod == 0) hmod = _main_hmodule;
    for (Module& m : _modules) {
        if (m.base == hmod) return &m;
    }
    return nullptr;
}

uint32_t Win::get_proc_address(uint32_t hmod, const std::string& name, uint16_t ordinal) {
    Module* m = find_module_by_handle(hmod);
    if (!m) return 0;
    if (m->builtin) {
        return resolve_api(m->name, name, ordinal, false);
    }
    if (!name.empty()) {
        const auto it = m->exports_by_name.find(name);
        if (it != m->exports_by_name.end()) return it->second;
    }
    if (ordinal != 0) {
        const auto it = m->exports_by_ord.find(ordinal);
        if (it != m->exports_by_ord.end()) return it->second;
    }
    return 0;
}

uint32_t Win::load_pe_module(const std::string& host_path, const std::string& mod_name, bool is_exe,
                             std::vector<uint32_t>* init_dlls) {
    const std::string lname = to_lower(mod_name);
    if (Module* existing = find_module_by_name(lname)) {
        ++existing->ref_count;
        return existing->base;
    }

    const int fd = ::open(host_path.c_str(), O_RDONLY);
    if (fd < 0) return 0;
    struct stat st{};
    if (::fstat(fd, &st) != 0 || st.st_size < 0x80) {
        ::close(fd);
        return 0;
    }
    const uint64_t file_size = static_cast<uint64_t>(st.st_size);
    auto read_at = [&](uint64_t off, uint8_t* dst, size_t len) -> bool {
        if (off + len > file_size) return false;
        if (::lseek(fd, static_cast<off_t>(off), SEEK_SET) < 0) return false;
        size_t got = 0;
        while (got < len) {
            const ssize_t n = ::read(fd, dst + got, len - got);
            if (n <= 0) return false;
            got += static_cast<size_t>(n);
        }
        return true;
    };

    uint8_t dos[64]{};
    if (!read_at(0, dos, sizeof(dos)) || dos[0] != 'M' || dos[1] != 'Z') {
        ::close(fd);
        return 0;
    }
    const uint32_t pe_off = get32(dos + 0x3C);
    uint8_t pe_sig_coff[24]{};
    if (!read_at(pe_off, pe_sig_coff, sizeof(pe_sig_coff)) || memcmp(pe_sig_coff, "PE\0\0", 4) != 0) {
        ::close(fd);
        return 0;
    }

    const uint8_t* coff = pe_sig_coff + 4u;
    const uint16_t machine = get16(coff + 0);
    const uint16_t num_sec = get16(coff + 2);
    const uint16_t opt_sz  = get16(coff + 16);
    if (machine != 0x014Cu || opt_sz < 96u || num_sec > 96u) {
        ::close(fd);
        return 0;
    }
    std::vector<uint8_t> opt_and_secs(size_t{opt_sz} + size_t{num_sec} * 40u);
    if (!read_at(static_cast<uint64_t>(pe_off) + 24u, opt_and_secs.data(), opt_and_secs.size())) {
        ::close(fd);
        return 0;
    }

    const uint8_t* opt = opt_and_secs.data();
    if (get16(opt + 0) != 0x010Bu) { ::close(fd); return 0; } // PE32 only
    const uint32_t entry_rva    = get32(opt + 16);
    const uint32_t pref_base    = get32(opt + 28);
    const uint32_t img_size     = (get32(opt + 56) + 4095u) & ~4095u;
    const uint32_t hdr_size     = get32(opt + 60);
    const uint32_t num_rvas     = get32(opt + 92);
    if (img_size == 0 || img_size > _arena_size / 2u) { ::close(fd); return 0; }

    // Choose load address: prefer ImageBase if it fits safely in the arena, else allocate in DLL region
    uint32_t load_base = 0;
    if (is_exe && pref_base >= kExeDefaultVa && static_cast<uint64_t>(pref_base) + img_size <= kDllRegionVa) {
        load_base = vm_alloc(pref_base, img_size, 65536u);
    } else if (!is_exe && pref_base >= kDllRegionVa && static_cast<uint64_t>(pref_base) + img_size <= kHeapRegionVa) {
        load_base = vm_alloc(pref_base, img_size, 65536u);
    }
    if (!load_base) {
        const uint32_t aligned = (_next_dll_va + 65535u) & ~65535u;
        if (static_cast<uint64_t>(aligned) + img_size <= kHeapRegionVa) {
            load_base = vm_alloc(aligned, img_size, 65536u);
            if (load_base) _next_dll_va = load_base + img_size;
        }
    }
    if (!load_base) load_base = vm_alloc(0, img_size, 65536u);
    if (!load_base) { ::close(fd); return 0; }

    // Stream PE headers + sections directly from fd (supports huge appended overlays like 600MB MPQ installers)
    const uint32_t copy_hdr = (static_cast<uint64_t>(hdr_size) < file_size)
                                  ? (hdr_size < img_size ? hdr_size : img_size)
                                  : (file_size < img_size ? static_cast<uint32_t>(file_size) : img_size);
    if (copy_hdr && !read_at(0, _base + load_base, copy_hdr)) {
        ::close(fd);
        return 0;
    }

    const uint8_t* secs = opt + opt_sz;
    for (uint16_t i = 0; i < num_sec; ++i) {
        const uint8_t* sh = secs + size_t{i} * 40u;
        const uint32_t vaddr = get32(sh + 12);
        const uint32_t rsize = get32(sh + 16);
        const uint32_t roff  = get32(sh + 20);
        if (rsize == 0 || static_cast<uint64_t>(roff) >= file_size || vaddr >= img_size) continue;
        uint32_t n = rsize;
        if (static_cast<uint64_t>(roff) + n > file_size) n = static_cast<uint32_t>(file_size - roff);
        if (vaddr + n > img_size) n = img_size - vaddr;
        if (!read_at(roff, _base + load_base + vaddr, n)) {
            ::close(fd);
            return 0;
        }
    }
    ::close(fd);

    auto dir_entry = [&](uint32_t idx, uint32_t& rva, uint32_t& sz) -> bool {
        if (idx >= num_rvas || 96u + (idx + 1u) * 8u > opt_sz) return false;
        rva = get32(opt + 96u + idx * 8u);
        sz  = get32(opt + 96u + idx * 8u + 4u);
        return rva != 0 && sz != 0 && rva < img_size;
    };

    // 1. Apply .reloc base relocations if relocated away from preferred ImageBase
    const int32_t delta = static_cast<int32_t>(load_base - pref_base);
    if (delta != 0) {
        uint32_t rel_rva = 0, rel_sz = 0;
        if (dir_entry(5u /* BASERELOC */, rel_rva, rel_sz)) {
            uint32_t off = 0;
            while (off + 8u <= rel_sz && rel_rva + off + 8u <= img_size) {
                const uint32_t page_rva = rd32(load_base + rel_rva + off);
                const uint32_t blk_sz   = rd32(load_base + rel_rva + off + 4u);
                if (blk_sz < 8u || off + blk_sz > rel_sz) break;
                const uint32_t count = (blk_sz - 8u) / 2u;
                for (uint32_t k = 0; k < count; ++k) {
                    const uint16_t ent = rd16(load_base + rel_rva + off + 8u + k * 2u);
                    const uint16_t ty  = ent >> 12;
                    const uint16_t ro  = ent & 0x0FFFu;
                    if (ty == 3u /* HIGHLOW */ && page_rva + ro + 4u <= img_size) {
                        const uint32_t target_va = load_base + page_rva + ro;
                        wr32(target_va, rd32(target_va) + static_cast<uint32_t>(delta));
                    }
                }
                off += blk_sz;
            }
        }
    }

    // Register module BEFORE resolving imports (prevents cycles between mutually importing DLLs)
    const size_t mod_idx = _modules.size();
    {
        Module m;
        m.name = lname;
        m.host_path = host_path;
        m.base = load_base;
        m.image_size = img_size;
        m.entry_va = entry_rva ? (load_base + entry_rva) : 0;
        uint32_t rrva = 0, rsz = 0;
        if (dir_entry(2u /* RESOURCE */, rrva, rsz)) {
            m.rsrc_rva = rrva;
            m.rsrc_size = rsz;
        }
        m.ref_count = 1;
        m.builtin = false;
        m.dll_main_done = is_exe;
        _modules.push_back(std::move(m));
    }

    // 2. Parse Export Directory (for DLLs like Storm.dll / smackw32.dll)
    {
        uint32_t exp_rva = 0, exp_sz = 0;
        if (dir_entry(0u /* EXPORT */, exp_rva, exp_sz) && exp_rva + 40u <= img_size) {
            const uint32_t ord_base  = rd32(load_base + exp_rva + 16u);
            const uint32_t num_funcs = rd32(load_base + exp_rva + 20u);
            const uint32_t num_names = rd32(load_base + exp_rva + 24u);
            const uint32_t funcs_rva = rd32(load_base + exp_rva + 28u);
            const uint32_t names_rva = rd32(load_base + exp_rva + 32u);
            const uint32_t ords_rva  = rd32(load_base + exp_rva + 36u);
            Module& m = _modules[mod_idx];
            for (uint32_t i = 0; i < num_funcs && funcs_rva + i * 4u + 4u <= img_size; ++i) {
                const uint32_t fn_rva = rd32(load_base + funcs_rva + i * 4u);
                if (!fn_rva) continue;
                if (fn_rva >= exp_rva && fn_rva < exp_rva + exp_sz) continue; // forwarder resolved lazily
                m.exports_by_ord[static_cast<uint16_t>(ord_base + i)] = load_base + fn_rva;
            }
            for (uint32_t i = 0; i < num_names && names_rva + i * 4u + 4u <= img_size && ords_rva + i * 2u + 2u <= img_size; ++i) {
                const uint32_t nrva = rd32(load_base + names_rva + i * 4u);
                const uint16_t oidx = rd16(load_base + ords_rva + i * 2u);
                if (!nrva || nrva >= img_size || oidx >= num_funcs) continue;
                const uint32_t fn_rva = rd32(load_base + funcs_rva + uint32_t{oidx} * 4u);
                if (!fn_rva) continue;
                const std::string ename = read_cstr(load_base + nrva, 256u);
                if (!ename.empty()) m.exports_by_name[ename] = load_base + fn_rva;
            }
        }
    }

    // 3. Resolve Import Directory (IAT)
    {
        uint32_t imp_rva = 0, imp_sz = 0;
        if (dir_entry(1u /* IMPORT */, imp_rva, imp_sz)) {
            for (uint32_t off = 0; off + 20u <= imp_sz && imp_rva + off + 20u <= img_size; off += 20u) {
                const uint32_t orig_first = rd32(load_base + imp_rva + off + 0u);
                const uint32_t name_rva   = rd32(load_base + imp_rva + off + 12u);
                const uint32_t first_thk  = rd32(load_base + imp_rva + off + 16u);
                if (!name_rva && !first_thk) break;
                if (!name_rva || !first_thk) continue;

                const std::string dll_name = to_lower(read_cstr(load_base + name_rva, 256u));
                uint32_t dep_hmod = 0;
                if (Module* dm = find_module_by_name(dll_name)) {
                    dep_hmod = dm->base;
                } else {
                    // Attempt to load real guest DLL from EXE directory or CWD (e.g. Storm.dll, smackw32.dll)
                    std::string found = find_in_dir_ci(_exe_dir, dll_name);
                    if (found.empty()) found = find_in_dir_ci(_cwd, dll_name);
                    if (!found.empty()) {
                        dep_hmod = load_pe_module(found, dll_name, false, init_dlls);
                    }
                }
                Module* dep_mod = dep_hmod ? find_module_by_handle(dep_hmod) : nullptr;
                const uint32_t lookup_rva = orig_first ? orig_first : first_thk;
                for (uint32_t slot = 0; lookup_rva + slot * 4u + 4u <= img_size && first_thk + slot * 4u + 4u <= img_size; ++slot) {
                    const uint32_t ent = rd32(load_base + lookup_rva + slot * 4u);
                    if (ent == 0) break;
                    uint32_t resolved = 0;
                    if (ent & 0x80000000u) {
                        const uint16_t ord = static_cast<uint16_t>(ent & 0xFFFFu);
                        if (dep_mod && !dep_mod->builtin) resolved = get_proc_address(dep_mod->base, "", ord);
                        if (!resolved) resolved = resolve_api(dll_name, "", ord, true);
                    } else {
                        const uint16_t hint = rd16(load_base + ent);
                        const std::string fname = read_cstr(load_base + ent + 2u, 256u);
                        if (dep_mod && !dep_mod->builtin) resolved = get_proc_address(dep_mod->base, fname, 0);
                        if (!resolved) resolved = resolve_api(dll_name, fname, hint, true);
                    }
                    wr32(load_base + first_thk + slot * 4u, resolved);
                }
            }
        }
    }

    if (!is_exe && init_dlls) init_dlls->push_back(load_base);
    return load_base;
}

} // namespace vrtl
