// vrtl: the interpreter's memory accesses: segments, paging and devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "interp.h"

#include "abi/endian.h"
#include "hw/x86_regs.h"
#include "libc/string.h"
#include "machine.h"

namespace vrtl {

using namespace hw;

constexpr uint64_t kPageBytes = 4096, kPagePresent = 1, kPageWrite = 2, kPageUser = 4, kPageAccessed = 0x20, kPageDirty = 0x40, kPageLarge = 0x80, kPageGlobal = 0x100, kPageNx = 1ull << 63, kPaeAddress = 0x000FFFFFFFFFF000;
constexpr uint64_t kEflagsAc = 1ull << 18;
constexpr uint32_t kTfWrite = 1, kTfGlobal = 2, kTfExec = 4, kTfNoCache = 8, kTfShiftPos = 8;

static constexpr bool is_canonical(uint64_t va) { return static_cast<int64_t>(va << 16) >> 16 == static_cast<int64_t>(va); }
static uint32_t privilege(const abi::x86::VmRegs& g) { return g.ss.attrib >> 5 & 3u; }

bool Interpreter::translate(uint64_t va, bool write, uint64_t& gpa, uint32_t* flags, bool exec) {
    Vm& vm = _machine.vm();
    if (!(_g.cr0 & kCr0Pg)) {
        gpa = va;
        if (flags) *flags = kTfWrite | kTfExec | (12u << kTfShiftPos);
        return true;
    }
    const bool long_mode = (_g.efer & kEferLma) != 0;
    if (long_mode) {
        if (!is_canonical(va)) return false;
    } else {
        va &= 0xFFFFFFFFu;
    }
    const bool pae = long_mode || ((_g.cr4 & kCr4Pae) != 0), user = !_supervisor && privilege(_g) == 3;
    const bool nxe = pae && ((_g.efer & kEferNxe) != 0);
    const bool smep = (_g.cr4 & kCr4Smep) != 0, smap = (_g.cr4 & kCr4Smap) != 0;
    const uint32_t bits = pae ? 9 : 10, bytes = pae ? 8 : 4;
    const uint64_t phys_bits = vm.software() ? 40u : 52u;
    const uint64_t rsvd_phys = ((1ull << 52) - 1u) & ~((1ull << phys_bits) - 1u);
    uint64_t table = _g.cr3 & (long_mode ? kPaeAddress : pae ? 0xFFFFFFE0u : 0xFFFFF000u);
    auto pf = [&](bool present, bool rsvd = false) {
        _pf_fault = true;
        _pf_va = va;
        _pf_err = (present ? 1u : 0u) | (write ? 2u : 0u) | (user ? 4u : 0u) | (rsvd ? 8u : 0u) | (exec && (nxe || smep) ? 16u : 0u);
        return false;
    };
    const uint64_t ram_low = vm.ram_base() == 0 && !vm.has_shown() ? vm.ram_low_size() : 0u;
    uint8_t* const ram = ram_low ? vm.ram_at(0, ram_low) : nullptr;
    bool can_write = true, all_user = true, is_nx = false;
    uint8_t* ptes[4]{};
    uint32_t depth = 0;
    for (uint32_t shift = long_mode ? 39 : pae ? 30 : 22;; shift -= bits) {
        const bool pointer = shift == 30 && !long_mode; // 32-bit PAE PDPTE: 4 entries, no R/W/U/A/D/PS/NX
        const uint64_t index = pointer ? ((va >> 30) & 3u) : ((va >> shift) & ((1u << bits) - 1u));
        const uint64_t at = table + index * bytes;
        uint8_t* const pte = (ram && bytes <= ram_low && at <= ram_low - bytes) ? ram + at : vm.at(at, bytes);
        if (!pte) return pf(false);
        uint64_t e = pae ? abi::rd_le64(pte) : abi::rd_le32(pte);
        if (!(e & kPagePresent)) return pf(false);
        const bool may_be_large = shift == 21 || (shift == 22 && (_g.cr4 & kCr4Pse)) || (shift == 30 && long_mode);
        const bool leaf = shift == 12 || (may_be_large && (e & kPageLarge));
        // Architectural reserved-bit checks (raise #PF with P=1, RSVD=1).
        if (pointer) {
            if (e & (0xFFF00000000001E6ull | rsvd_phys)) return pf(true, true);
        } else if (pae) {
            uint64_t rsvd = rsvd_phys | (nxe ? 0ull : kPageNx);
            if (shift == 39) rsvd |= kPageLarge; // PS reserved in PML4E
            else if (leaf && shift == 21) rsvd |= 0x001FE000ull; // bits 20:13 reserved in 2 MiB PDE
            else if (leaf && shift == 30) rsvd |= 0x3FFFE000ull; // bits 29:13 reserved in 1 GiB PDPTE
            if (e & rsvd) return pf(true, true);
        } else if (leaf && shift == 22) {
            if (e & (1ull << 21)) return pf(true, true); // bit 21 reserved in 4 MiB PSE-36 PDE
        }
        if (!pointer) {
            if (!(e & kPageUser)) all_user = false;
            if (!(e & kPageWrite)) can_write = false;
            if (pae && (e & kPageNx)) is_nx = true;
            ptes[depth++] = pte;
        }
        if (leaf) {
            if (user && !all_user) return pf(true);
            if (write && !can_write && (user || (_g.cr0 & kCr0Wp))) return pf(true);
            if (exec && nxe && is_nx) return pf(true);
            if (!user && exec && smep && all_user) return pf(true);
            if (!user && !exec && smap && all_user && (_supervisor || !(_g.rflags & kEflagsAc))) return pf(true);
            // Commit A/D bits only after every level and permission check succeeded.
            for (uint32_t i = 0; i < depth; ++i) {
                const uint8_t add = static_cast<uint8_t>(kPageAccessed | (i + 1u == depth && write ? kPageDirty : 0u));
                if ((*ptes[i] & add) != add) {
                    if (_machine.cpus() == 1) *ptes[i] |= add;
                    else __atomic_or_fetch(ptes[i], add, __ATOMIC_SEQ_CST);
                }
            }
            const uint64_t within = (1ull << shift) - 1u;
            gpa = (e & kPaeAddress & ~within) | (va & within);
            if (shift == 22) gpa |= (e >> 13 & 0xFFu) << 32; // PSE-36
            if (flags) {
                const bool dirty_now = write || ((e & kPageDirty) != 0);
                const bool writable = write || ((can_write || (!user && !(_g.cr0 & kCr0Wp))) && dirty_now);
                const bool global = ((_g.cr4 & kCr4Pge) != 0) && ((e & kPageGlobal) != 0);
                const bool can_exec = !(nxe && is_nx) && !(!user && smep && all_user);
                const bool no_cache = !user && smap && all_user;
                *flags = (writable ? kTfWrite : 0u) | (global ? kTfGlobal : 0u) | (can_exec ? kTfExec : 0u) |
                         (no_cache ? kTfNoCache : 0u) | (shift << kTfShiftPos);
            }
            return true;
        }
        table = e & (pae ? kPaeAddress : 0xFFFFF000u);
    }
}

void Interpreter::note_large(uint64_t va, uint64_t mask) {
    if (_large_overflow) return;
    const uint64_t base = va & ~mask;
    for (uint32_t i = 0; i < _large_count; ++i)
        if (_large[i].base == base && _large[i].mask == mask) return;
    if (_large_count < kMaxLarge) _large[_large_count++] = {base, mask};
    else _large_overflow = true;
}

uint8_t* Interpreter::user_ptr(uint64_t va, uint32_t bytes) const {
    uint8_t* const base = _machine.firmware()->user_host_base();
    const uint64_t limit = _machine.firmware()->user_arena_size();
    const uint64_t eff = _mode == 8 ? va : static_cast<uint32_t>(va);
    if (!base || eff > limit || bytes > limit - eff) return nullptr;
    return base + static_cast<uintptr_t>(eff);
}

const Interpreter::Page* Interpreter::page(uint64_t va, bool write, bool exec) {
    if (_linux_user) {
        const uint64_t eff = (_mode == 8 ? va : static_cast<uint32_t>(va)) & ~(kPageBytes - 1u);
        uint8_t* const p = user_ptr(eff, kPageBytes);
        if (!p) {
            _ok = false;
            return nullptr;
        }
        Page& slot = _user_pages[_user_page_idx];
        _user_page_idx ^= 1u;
        slot = Page{eff, eff, p, _global_gen, true, true, true, false, nullptr};
        return &slot;
    }
    if (!(_g.efer & kEferLma)) va &= 0xFFFFFFFFu;
    const uint64_t exact_va = va;
    va &= ~(kPageBytes - 1u);
    const uint32_t ring = _supervisor ? 0u : _cpl;
    const bool use64 = _mode == 8 && sizeof(uintptr_t) == 8;
    const uint32_t idx = use64 ? JitState::line64_index(va) : JitState::line_index(static_cast<uint32_t>(va));
    const bool low32_va = (va >> 32) == 0;
    Page& p = _pages[ring][idx];
    if ((p.global ? p.gen == _global_gen : p.gen == _tlb_gen) && p.va == va && (p.write || p.ro_shown || !write) && (p.exec || !exec)) {
        if (p.host) {
            if (!use64 && low32_va) {
                const uint32_t tag = static_cast<uint32_t>(va);
                const uint32_t want_store = _jit.store_tag(tag, p.gpa, p.write);
                JitState::Line& l = _state.tlb[ring][idx];
                if (write ? l.store != want_store : l.load != tag) {
                    if (l.load == JitState::kNoPage) {
                        _state.note_dirty(ring, idx);
                        if (!p.global) _state.note_non_global(ring, idx);
                    }
                    l.load = tag;
                    l.store = want_store;
                    l.host = reinterpret_cast<uintptr_t>(p.host) - tag;
                }
            } else if (use64) {
                if constexpr (sizeof(uintptr_t) == 8) {
                    const uint32_t idx64 = JitState::line64_index(va);
                    JitState::Line64& l = _state.tlb64[ring][idx64];
                    if (write ? l.store != va : l.load != va) {
                        if (l.load == JitState::kNoPage64) _state.note_dirty(ring, idx64);
                        if (!p.global) _state.note_non_global(ring, idx64);
                        l.load = va;
                        l.store = p.write && !_jit.code_page(p.gpa) ? va : JitState::kNoPage64;
                        l.host = reinterpret_cast<uintptr_t>(p.host) - static_cast<uintptr_t>(va);
                        l.global = p.global ? 1u : 0u;
                    }
                }
            }
        }
        return &p;
    }
    uint64_t gpa = 0;
    uint32_t tflags = 0;
    if (!translate(exact_va, write, gpa, &tflags, exec)) {
        _ok = false;
        return nullptr;
    }
    gpa &= ~(kPageBytes - 1u);
    bool is_write = (tflags & kTfWrite) != 0;
    bool ro_shown = false;
    const bool is_global = (tflags & kTfGlobal) != 0, is_exec = (tflags & kTfExec) != 0;
    const uint32_t shift = (tflags >> kTfShiftPos) & 0x3Fu;
    uint8_t* const host = _cpu.device(gpa) ? nullptr : _machine.vm().at(gpa, kPageBytes);
    if (host && is_write && _machine.vm().has_shown() && _machine.vm().is_readonly_shown(gpa, kPageBytes)) {
        is_write = false;
        ro_shown = true;
    }
    if (tflags & kTfNoCache) {
        Page& slot = _user_pages[_user_page_idx];
        _user_page_idx ^= 1u;
        slot = Page{va, gpa, host, _tlb_gen, is_write, false, is_exec, ro_shown, _machine.planes(gpa)};
        return &slot;
    }
    if (shift > 12u) note_large(va, (1ull << shift) - 1u);
    p = Page{va, gpa, host, is_global ? _global_gen : _tlb_gen, is_write, is_global, is_exec, ro_shown, _machine.planes(gpa)};
    if (p.host) {
        if (!use64 && low32_va) {
            const uint32_t tag = static_cast<uint32_t>(va);
            JitState::Line& l = _state.tlb[ring][idx];
            if (l.load == JitState::kNoPage) _state.note_dirty(ring, idx);
            if (!is_global) _state.note_non_global(ring, idx);
            l.load = tag;
            l.store = _jit.store_tag(tag, gpa, is_write);
            l.host = reinterpret_cast<uintptr_t>(p.host) - tag;
        } else if (use64) {
            if constexpr (sizeof(uintptr_t) == 8) {
                const uint32_t idx64 = JitState::line64_index(va);
                JitState::Line64& l = _state.tlb64[ring][idx64];
                if (l.load == JitState::kNoPage64) _state.note_dirty(ring, idx64);
                if (!is_global) _state.note_non_global(ring, idx64);
                l.load = va;
                l.store = is_write && !_jit.code_page(gpa) ? va : JitState::kNoPage64;
                l.host = reinterpret_cast<uintptr_t>(p.host) - static_cast<uintptr_t>(va);
                l.global = is_global ? 1u : 0u;
            }
        }
    }
    return &p;
}

const Interpreter::Page* Interpreter::planes(uint64_t va, uint32_t bytes, bool write) {
    const Page* const p = _ok && va % kPageBytes + bytes <= kPageBytes ? page(va, write) : nullptr;
    if (!p || !p->planes) return nullptr;
    _device = _vga_device = true;
    return p;
}

uint64_t Interpreter::linear(Seg seg, uint64_t offset, uint32_t bytes, bool write) {
    if (_mode == 8) {
        const uint64_t va = __builtin_expect(seg < kFs, 1) ? offset : (seg == kFs ? _g.fs.base : _g.gs.base) + offset;
        if (!_linux_user) {
            const uint64_t span = bytes ? bytes - 1u : 0u;
            const uint64_t last = va + span;
            if (__builtin_expect(last < va || !is_canonical(va) || !is_canonical(last), 0)) {
                const bool was_ok = _ok;
                _ok = false;
                if (was_ok) raise_fault(seg == kSs ? 12u : kVecGp, true, 0);
            }
        }
        return va;
    }
    if (_mode == 4 && offset <= 0xFFFFFFFFull - (bytes - 1u)) {
        if (!_supervisor && (_shape.flat >> seg & 1u) && (!write || seg != kCs)) return offset;
        if (_supervisor && seg == kSs && _g.ss.base == 0 && _g.ss.limit == 0xFFFFFFFFu && (_g.ss.attrib & 0x82u) == 0x82u && !(_g.ss.attrib & 0xCu)) return offset;
    }
    const abi::x86::VmSeg& s = *(const abi::x86::VmSeg*[]){&_g.es, &_g.cs, &_g.ss, &_g.ds, &_g.fs, &_g.gs}[seg];
    if (_linux_user) return (s.base + offset) & 0xFFFFFFFFu;
    constexpr uint16_t kPresent = 0x80, kCode = 8, kDown = 4, kAccess = 2; // writable data, readable code
    const bool real = !(_g.cr0 & kCr0Pe) || (_g.rflags & kEflagsVm), code = s.attrib & kCode;
    const bool was_ok = _ok;
    if (!real && (!(s.attrib & kPresent) || (write ? code || !(s.attrib & kAccess) : code && !(s.attrib & kAccess)))) _ok = false;
    const uint64_t last = offset + bytes - 1u;
    if (!real && !code && (s.attrib & kDown)) _ok = _ok && offset > s.limit && last <= (s.attrib & kSegDefault32 ? 0xFFFFFFFFu : 0xFFFFu);
    else _ok = _ok && last <= s.limit;
    if (was_ok && !_ok && !(_g.rflags & kEflagsVm)) {
        // Real-mode handlers can establish unreal-mode limits and retry. No error word is pushed.
        raise_fault(seg == kSs ? 12u : kVecGp, !real, 0);
    }
    return (s.base + offset) & 0xFFFFFFFFu;
}

uint64_t Interpreter::load(uint64_t va, uint32_t bytes) {
    if (!_ok) return 0;
    if (_linux_user) {
        const uint8_t* const p = user_ptr(va, bytes);
        if (!p) {
            _access_fault = true;
            _access_write = false;
            _access_address = static_cast<uint32_t>(va);
            _ok = false;
            return 0;
        }
        uint64_t v = 0;
        memcpy(&v, p, bytes);
        return abi::le64_to_cpu(v);
    }
    if (!(_g.cr0 & kCr0Pg) && _state.direct_ram) {
        const uint64_t end = va + bytes;
        if (end >= va && ((_state.direct_end && end <= static_cast<uint64_t>(_state.direct_end) + 3u) ||
                          (_state.high_end && va >= 0x100000u && end <= static_cast<uint64_t>(_state.high_end) + 3u))) {
            uint64_t v = 0;
            memcpy(&v, _state.direct_ram + va, bytes);
            return abi::le64_to_cpu(v);
        }
    }
    if ((va & (kPageBytes - 1u)) + bytes <= kPageBytes) {
        if (_mode != 8 && (va >> 32) == 0) {
            const uint32_t va32 = static_cast<uint32_t>(va);
            const uint32_t tag = va32 & ~static_cast<uint32_t>(kPageBytes - 1u);
            const JitState::Line& l = _state.tlb[_supervisor ? 0u : _cpl][JitState::line_index(va32)];
            if (l.load == tag) {
                uint64_t v = 0;
                memcpy(&v, reinterpret_cast<const uint8_t*>(l.host + va32), bytes);
                return abi::le64_to_cpu(v);
            }
        } else if (_mode == 8 && sizeof(uintptr_t) == 8) {
            if constexpr (sizeof(uintptr_t) == 8) {
                const uint64_t tag = va & ~(kPageBytes - 1u);
                const JitState::Line64& l = _state.tlb64[_supervisor ? 0u : _cpl][JitState::line64_index(va)];
                if (l.load == tag) {
                    uint64_t v = 0;
                    memcpy(&v, reinterpret_cast<const uint8_t*>(l.host + static_cast<uintptr_t>(va)), bytes);
                    return abi::le64_to_cpu(v);
                }
            }
        }
    }
    const bool wide_va = _mode == 8 || (_supervisor && (_g.efer & kEferLma) != 0);
    uint64_t v = 0;
    for (uint32_t done = 0; done < bytes && _ok;) {
        const uint64_t cur = wide_va ? (va + done) : ((va + done) & 0xFFFFFFFFu);
        const Page* p = page(cur, false);
        if (!p) return 0;
        const uint64_t at = cur % kPageBytes;
        const uint32_t n = kPageBytes - at < bytes - done ? static_cast<uint32_t>(kPageBytes - at) : bytes - done;
        if (p->host) {
            uint64_t part = 0;
            memcpy(&part, p->host + at, n);
            v |= abi::le64_to_cpu(part) << done * 8u;
        } else if (p->planes) {
            _device = _vga_device = true;
            for (uint32_t i = 0; i < n; ++i) v |= uint64_t{p->planes->load(static_cast<uint32_t>(p->gpa + at - Vga::kWindow) + i)} << (done + i) * 8u;
        } else {
            _device = true;
            v |= (_cpu.device_load(p->gpa + at, n) & ~0ull >> (64u - n * 8u)) << done * 8u;
        }
        done += n;
    }
    return v;
}

void Interpreter::store(uint64_t va, uint32_t bytes, uint64_t v) {
    if (!_ok) return;
    const uint64_t image = abi::cpu_to_le64(v); // as in memory
    if (_linux_user) {
        uint8_t* const p = user_ptr(va, bytes);
        if (!p) {
            _access_fault = true;
            _access_write = true;
            _access_address = static_cast<uint32_t>(va);
            _ok = false;
            return;
        }
        const uint64_t eff = _mode == 8 ? va : static_cast<uint32_t>(va);
        if (_jit.code_page(eff) || (bytes > 1 && _jit.code_page(eff + bytes - 1u))) {
            if (memcmp(p, &image, bytes) != 0) {
                const bool hits = _jit.has_code_bytes(eff, bytes);
                if (hits && _state.region && Jit::overlaps(*_state.region, p, bytes)) _region_changed = true;
                memcpy(p, &image, bytes);
                if (hits) _jit.invalidate_range(eff, bytes);
                return;
            }
        }
        memcpy(p, &image, bytes);
        return;
    }
    if (!(_g.cr0 & kCr0Pg) && _state.direct_ram) {
        const uint64_t end = va + bytes;
        if (end >= va && ((_state.direct_end && end <= static_cast<uint64_t>(_state.direct_end) + 3u) ||
                          (_state.high_end && va >= 0x100000u && end <= static_cast<uint64_t>(_state.high_end) + 3u))) {
            uint8_t* const dst = _state.direct_ram + va;
            const bool spans_page = bytes > 1 && (va >> JitState::kPageShift) != ((end - 1u) >> JitState::kPageShift);
            if (!_jit.code_page(va) && (!spans_page || !_jit.code_page(end - 1u))) {
                memcpy(dst, &image, bytes);
                return;
            }
        }
    }
    const bool single = (va & (kPageBytes - 1u)) + bytes <= kPageBytes;
    if (single) {
        if (_mode != 8 && (va >> 32) == 0) {
            const uint32_t va32 = static_cast<uint32_t>(va);
            const uint32_t tag = va32 & ~static_cast<uint32_t>(kPageBytes - 1u);
            const JitState::Line& l = _state.tlb[_supervisor ? 0u : _cpl][JitState::line_index(va32)];
            if (l.store == tag) {
                memcpy(reinterpret_cast<uint8_t*>(l.host + va32), &image, bytes);
                return;
            }
        } else if (_mode == 8 && sizeof(uintptr_t) == 8) {
            if constexpr (sizeof(uintptr_t) == 8) {
                const uint64_t tag = va & ~(kPageBytes - 1u);
                const JitState::Line64& l = _state.tlb64[_supervisor ? 0u : _cpl][JitState::line64_index(va)];
                if (l.store == tag) {
                    memcpy(reinterpret_cast<uint8_t*>(l.host + static_cast<uintptr_t>(va)), &image, bytes);
                    return;
                }
            }
        }
    }
    const bool wide_va = _mode == 8 || (_supervisor && (_g.efer & kEferLma) != 0);
    const uint64_t last_va = wide_va ? (va + bytes - 1u) : ((va + bytes - 1u) & 0xFFFFFFFFu);
    const Page* const first_ptr = page(va, true);
    if (!first_ptr) return;
    const Page first = *first_ptr;
    const Page* const second = single ? nullptr : page(last_va, true);
    if (!single && !second) return; // all of it or nothing
    for (uint32_t done = 0; done < bytes;) {
        const uint64_t cur = wide_va ? (va + done) : ((va + done) & 0xFFFFFFFFu);
        const Page* const p = done ? second : &first;
        const uint64_t at = cur % kPageBytes;
        const uint32_t n = kPageBytes - at < bytes - done ? static_cast<uint32_t>(kPageBytes - at) : bytes - done;
        if (p->host) {
            if (!p->write) {
                done += n;
                continue;
            }
            const uint8_t* const src = reinterpret_cast<const uint8_t*>(&image) + done;
            if (!_jit.code_page(p->gpa)) {
                memcpy(p->host + at, src, n);
            } else if (memcmp(p->host + at, src, n) != 0) {
                const bool hits = _jit.has_code_bytes(p->gpa + at, n);
                if (hits && _state.region && Jit::overlaps(*_state.region, p->host + at, n)) _region_changed = true;
                memcpy(p->host + at, src, n);
                if (hits && !_jit.refresh_fields(p->gpa + at, n, p->host)) _jit.invalidate_range(p->gpa + at, n);
            }
        } else if (p->planes) {
            _device = _vga_device = true;
            for (uint32_t i = 0; i < n; ++i) p->planes->store(static_cast<uint32_t>(p->gpa + at - Vga::kWindow) + i, static_cast<uint8_t>(v >> (done + i) * 8u));
        } else {
            _device = true;
            _cpu.device_store(p->gpa + at, n, v >> done * 8u);
        }
        done += n;
    }
}

void Interpreter::update_cpl() {
    _cpl = ((_g.cr0 & kCr0Pe) && privilege(_g) == 3) ? 1u : 0u;
    _state.select_tlb(_cpl != 0);
}

void Interpreter::flush_tlb(bool keep_global) {
    const bool mode64 = (_mode == 8) && (sizeof(uintptr_t) == 8);
    if (_pages[0].empty() || !_state.tlb_ready || _state.tlb_is64 != mode64 || ++_tlb_gen == 0 || (!keep_global && ++_global_gen == 0)) {
        _tlb_gen = 1, _global_gen = 1;
        _pages[0].assign(kPages, Page{});
        _pages[1].assign(kPages, Page{});
        keep_global = false;
    }
    if (!keep_global) _large_count = 0, _large_overflow = false;
    if (keep_global) {
        if (mode64) {
            _state.flush_non_global();
        } else {
            for (uint32_t r = 0; r < 2; ++r) {
                const uint32_t n = _state.ng_count[r];
                _state.ng_count[r] = 0;
                if (n <= 512u) {
                    for (uint32_t k = 0; k < n; ++k) {
                        const uint32_t slot = _state.ng_slots[r][k];
                        const Page& p = _pages[r][slot];
                        if (!p.global || p.gen != _global_gen) {
                            JitState::Line& l = _state.tlb[r][slot];
                            l.load = l.store = JitState::kNoPage;
                        }
                    }
                } else {
                    for (uint32_t slot = 0; slot < JitState::kLines; ++slot) {
                        JitState::Line& l = _state.tlb[r][slot];
                        if (l.load != JitState::kNoPage) {
                            const Page& p = _pages[r][slot];
                            if (!p.global || p.gen != _global_gen) l.load = l.store = JitState::kNoPage;
                        }
                    }
                }
            }
        }
    } else {
        _state.flush(mode64);
    }
    _tlb_map_gen = _machine.vm().map_generation();
}

void Interpreter::invlpg(uint64_t va) {
    va = (_mode == 8 ? va : (va & 0xFFFFFFFFu)) & ~(kPageBytes - 1u);
    int32_t large_idx = -1;
    if (!_large_overflow) {
        for (uint32_t i = 0; i < _large_count; ++i) {
            if ((va & ~_large[i].mask) == _large[i].base) {
                large_idx = static_cast<int32_t>(i);
                break;
            }
        }
    }
    if (_large_overflow || (large_idx >= 0 && _large[large_idx].mask > ((1ull << 21) - 1u))) {
        flush_tlb(false);
        _jit.invalidate_verified();
    } else if (large_idx >= 0) {
        const uint64_t base = _large[large_idx].base;
        _large[large_idx] = _large[--_large_count];
        for (uint32_t k = 0; k < 512u; ++k) {
            const uint64_t pva = base + (uint64_t{k} << JitState::kPageShift);
            if (!_pages[0].empty()) {
                const uint32_t start = static_cast<uint32_t>(base >> JitState::kPageShift);
                if (_state.tlb_is64) {
                    const uint32_t idx64 = (start + k) & (JitState::kLines64 - 1u);
                    if (_pages[0][idx64].va == pva) _pages[0][idx64] = Page{};
                    if (_pages[1][idx64].va == pva) _pages[1][idx64] = Page{};
                    if (_state.tlb64[0][idx64].load == pva) _state.tlb64[0][idx64] = JitState::Line64{};
                    if (_state.tlb64[1][idx64].load == pva) _state.tlb64[1][idx64] = JitState::Line64{};
                } else {
                    const uint32_t idx = (start + k) & (JitState::kLines - 1u);
                    if (_pages[0][idx].va == pva) _pages[0][idx] = Page{};
                    if (_pages[1][idx].va == pva) _pages[1][idx] = Page{};
                    const uint32_t tag = static_cast<uint32_t>(pva);
                    if (_state.tlb[0][idx].load == tag) _state.tlb[0][idx] = JitState::Line{};
                    if (_state.tlb[1][idx].load == tag) _state.tlb[1][idx] = JitState::Line{};
                }
            }
            _jit.invalidate_code_va(pva);
        }
        return;
    } else if (!_pages[0].empty()) {
        if (_state.tlb_is64) {
            const uint32_t idx64 = JitState::line64_index(va);
            if (_pages[0][idx64].va == va) _pages[0][idx64] = Page{};
            if (_pages[1][idx64].va == va) _pages[1][idx64] = Page{};
            _state.tlb64[0][idx64] = JitState::Line64{};
            _state.tlb64[1][idx64] = JitState::Line64{};
        } else {
            const uint32_t idx = JitState::line_index(static_cast<uint32_t>(va));
            if (_pages[0][idx].va == va) _pages[0][idx] = Page{};
            if (_pages[1][idx].va == va) _pages[1][idx] = Page{};
            _state.tlb[0][idx] = JitState::Line{};
            _state.tlb[1][idx] = JitState::Line{};
        }
    }
    // Invalidate unconditionally on code-page INVLPG so U/S, NX, and multi-CR3 permission changes take effect.
    _jit.invalidate_code_va(va);
}

void Interpreter::flush(bool unpaged_pe_switch) {
    flush_tlb();
    _jit.invalidate_code(unpaged_pe_switch && _machine.vm().software());
    _region_changed = true;
}

void Interpreter::fill(uint64_t va) {
    const uint64_t tag64 = va & ~(kPageBytes - 1u);
    const bool use64 = _mode == 8 && sizeof(uintptr_t) == 8;
    const uint32_t idx = use64 ? JitState::line64_index(tag64) : JitState::line_index(static_cast<uint32_t>(tag64));
    const Page& p = _pages[_cpl][idx];
    if (!(p.global ? p.gen == _global_gen : p.gen == _tlb_gen) || p.va != tag64 || !p.host) return;
    if (use64) {
        if constexpr (sizeof(uintptr_t) == 8) {
            JitState::Line64& l = _state.lines64[idx];
            if (l.load == JitState::kNoPage64) _state.note_dirty(_cpl, idx);
            if (!p.global) _state.note_non_global(_cpl, idx);
            l.load = tag64;
            l.store = p.write && !_jit.code_page(p.gpa) ? tag64 : JitState::kNoPage64;
            l.host = reinterpret_cast<uintptr_t>(p.host) - static_cast<uintptr_t>(tag64);
            l.global = p.global ? 1u : 0u;
        }
        return;
    }
    const uint32_t tag = static_cast<uint32_t>(tag64);
    JitState::Line& l = _state.lines[idx];
    if (l.load == JitState::kNoPage) _state.note_dirty(_cpl, idx);
    if (!p.global) _state.note_non_global(_cpl, idx);
    l.load = tag;
    l.store = _jit.store_tag(tag, p.gpa, p.write);
    l.host = reinterpret_cast<uintptr_t>(p.host) - tag;
}

size_t Interpreter::code(uint64_t va, const uint8_t*& p, uint8_t (&joined)[kMaxInsn]) {
    if (_linux_user) {
        const uint64_t limit = _machine.firmware()->user_arena_size();
        const uint64_t eff = _mode == 8 ? va : static_cast<uint32_t>(va);
        if (eff >= limit) return 0;
        const size_t avail = static_cast<size_t>(limit - eff < kMaxInsn ? limit - eff : kMaxInsn);
        p = user_ptr(eff, static_cast<uint32_t>(avail));
        return p ? avail : 0;
    }
    const uint64_t at = va % kPageBytes;
    const Page* first = page(va, false, true);
    const bool ok = first && first->host;
    _ok = true;
    if (!ok) return 0;
    p = first->host + at;
    const size_t n = kPageBytes - at;
    if (n >= kMaxInsn) return n;
    memcpy(joined, p, n);
    p = joined;
    const bool prev_pf = _pf_fault;
    const uint64_t next_va = _mode == 8 ? (va + n) : ((va + n) & 0xFFFFFFFFu);
    if (_mode == 8 && (next_va < va || !is_canonical(next_va))) return n;
    const Page* next = page(next_va, false, true);
    _ok = true; // it may be short enough
    if (!next || !next->host) {
        _pf_fault = prev_pf;
        return n;
    }
    memcpy(joined + n, next->host, kMaxInsn - n);
    return kMaxInsn;
}

// The instruction at RIP. A kept one counts only while its bytes are still the same, as programs change their code.
Interpreter::Cached* Interpreter::fetch() {
    const uint64_t va = _mode == 8 ? _g.rip : (_g.cs.base + _g.rip) & 0xFFFFFFFFu;
    const bool linux_user = _linux_user;
    if (_mode == 8) {
        if (!linux_user && !is_canonical(va)) {
            raise_fault(kVecGp, true, 0);
            return nullptr;
        }
    } else if (_g.rip > _g.cs.limit) {
        if ((_g.cr0 & kCr0Pe) && !(_g.rflags & kEflagsVm)) raise_fault(kVecGp, true, 0);
        return nullptr;
    }
    const uint8_t* code = nullptr;
    uint8_t joined[kMaxInsn];
    size_t n = 0;
    const uint64_t at = va & (kPageBytes - 1u);
    if (linux_user) {
        const uint64_t limit = _machine.firmware()->user_arena_size();
        const uint64_t eff = _mode == 8 ? va : static_cast<uint32_t>(va);
        if (eff >= limit) return nullptr;
        n = static_cast<size_t>(limit - eff < kMaxInsn ? limit - eff : kMaxInsn);
        code = user_ptr(eff, static_cast<uint32_t>(n));
        if (!code) return nullptr;
    } else if (!(_g.cr0 & kCr0Pg) && _state.direct_ram && at <= kPageBytes - kMaxInsn &&
               ((_state.direct_end && va + kMaxInsn <= static_cast<uint64_t>(_state.direct_end) + 3u) ||
                (_state.high_end && va >= 0x100000u && va + kMaxInsn <= static_cast<uint64_t>(_state.high_end) + 3u))) {
        code = _state.direct_ram + va;
        n = kPageBytes - at;
    } else if (!_supervisor && at <= kPageBytes - kMaxInsn) {
        const uint64_t tag = va & ~(kPageBytes - 1u);
        const uint32_t idx = (_mode == 8 && sizeof(uintptr_t) == 8) ? JitState::line64_index(tag) : JitState::line_index(static_cast<uint32_t>(tag));
        const Page& p = _pages[_cpl][idx];
        if ((p.global ? p.gen == _global_gen : p.gen == _tlb_gen) && p.va == tag && p.exec && p.host) {
            code = p.host + at;
            n = kPageBytes - at;
        }
    }
    if (!n) {
        n = this->code(va, code, joined);
        if (!n) return nullptr;
    }
    Cached& c = _insns[va % kInsns];
    bool same = c.va == va && c.mode == _mode && c.insn.len <= n;
    if (same) {
        if (c.insn.len <= 8 && n >= 8) {
            const uint64_t a = abi::rd_le64(c.bytes), b = abi::rd_le64(code);
            const uint64_t mask = c.insn.len == 8 ? ~0ull : (1ull << (c.insn.len * 8u)) - 1u;
            same = ((a ^ b) & mask) == 0;
        } else {
            same = memcmp(c.bytes, code, c.insn.len) == 0;
        }
    }
    if (!same) {
        Insn in{};
        const bool known = decode(code, n, _mode, in), patched = known && c.va == va && c.mode == _mode && in.same_form(c.insn);
        if (!patched) {
            c.hits = 0, c.checked_gen = 0, c.cr3 = 0, c.region = nullptr;
            if (!known) {
                if (n < kMaxInsn) {
                    const uint64_t next_va = _mode == 8 ? (va + n) : ((va + n) & 0xFFFFFFFFu);
                    if (_mode == 8 && !linux_user && (next_va < va || !is_canonical(next_va))) raise_fault(kVecGp, true, 0);
                    else page(next_va, false, true), _ok = true;
                }
                return c.va = ~0ull, nullptr;
            }
        } else {
            _jit.patched(va);
        }
        if (!known) return nullptr;
        c.va = va, c.mode = _mode, c.insn = in;
        memcpy(c.bytes, code, in.len);
    }
    if (_mode != 8 && _g.rip + c.insn.len - 1u > _g.cs.limit) {
        if ((_g.cr0 & kCr0Pe) && !(_g.rflags & kEflagsVm)) raise_fault(kVecGp, true, 0);
        return nullptr;
    }
    return &c;
}

} // namespace vrtl
