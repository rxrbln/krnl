// vrtl: the interpreter's memory accesses: segments, paging and devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "interp.h"

#include "hw/x86_regs.h"
#include "libc/string.h"
#include "machine.h"

namespace vrtl {

using namespace hw;

constexpr uint64_t kPageBytes = 4096, kPagePresent = 1, kPageWrite = 2, kPageUser = 4, kPageAccessed = 0x20, kPageDirty = 0x40, kPageLarge = 0x80, kPageGlobal = 0x100, kPaeAddress = 0x000FFFFFFFFFF000;
constexpr uint32_t kTfWrite = 1, kTfGlobal = 2;

static uint32_t privilege(const abi::x86::VmRegs& g) { return g.ss.attrib >> 5 & 3u; }

bool Interpreter::translate(uint64_t va, bool write, uint64_t& gpa, uint32_t* flags) {
    Vm& vm = _machine.vm();
    if (!(_g.cr0 & kCr0Pg)) {
        gpa = va;
        if (flags) *flags = kTfWrite;
        return true;
    }
    const bool pae = _g.cr4 & kCr4Pae, long_mode = _g.efer & kEferLma, user = !_supervisor && privilege(_g) == 3;
    const uint32_t bits = pae ? 9 : 10, bytes = pae ? 8 : 4;
    uint64_t table = _g.cr3 & (long_mode ? kPaeAddress : pae ? 0xFFFFFFE0u : 0xFFFFF000u);
    auto pf = [&](bool present) {
        _pf_fault = true;
        _pf_va = va;
        _pf_err = (present ? 1u : 0u) | (write ? 2u : 0u) | (user ? 4u : 0u);
        return false;
    };
    uint8_t* const ram = vm.ram_base() == 0 ? vm.ram_at(0, vm.ram_size()) : nullptr;
    const uint64_t ram_size = vm.ram_size();
    bool can_write = true;
    for (uint32_t shift = long_mode ? 39 : pae ? 30 : 22;; shift -= bits) {
        const uint64_t at = table + (va >> shift & ((1u << bits) - 1u)) * bytes;
        uint8_t* const pte = (ram && at >= 0x100000u && at + bytes <= ram_size) ? ram + at : vm.at(at, bytes);
        if (!pte) return pf(false);
        uint64_t e = 0;
        if (pae) memcpy(&e, pte, 8);
        else {
            uint32_t e32 = 0;
            memcpy(&e32, pte, 4);
            e = e32;
        }
        const bool pointer = shift == 30 && !long_mode; // these have no rights
        if (!(e & kPagePresent)) return pf(false);
        if (!pointer && user && !(e & kPageUser)) return pf(true);
        if (!pointer && !(e & kPageWrite)) can_write = false;
        if (write && !pointer && !(e & kPageWrite) && (user || (_g.cr0 & kCr0Wp))) return pf(true);
        const bool may_be_large = shift == 21 || (shift == 22 && (_g.cr4 & kCr4Pse)) || (shift == 30 && long_mode), leaf = shift == 12 || (may_be_large && (e & kPageLarge));
        const uint64_t used = e | (pointer ? 0 : kPageAccessed) | (leaf && write ? kPageDirty : 0);
        if (used != e) {
            if (_machine.cpus() == 1) *pte |= static_cast<uint8_t>(used);
            else __atomic_or_fetch(pte, static_cast<uint8_t>(used), __ATOMIC_SEQ_CST);
        }
        if (leaf) {
            const uint64_t within = (1ull << shift) - 1u;
            gpa = (e & kPaeAddress & ~within) | (va & within);
            if (shift == 22) gpa |= (e >> 13 & 0xFFu) << 32; // PSE-36
            if (flags) {
                const bool writable = write || ((can_write || (!user && !(_g.cr0 & kCr0Wp))) && (used & kPageDirty));
                const bool global = ((_g.cr4 & kCr4Pge) != 0) && ((e & kPageGlobal) != 0);
                *flags = (writable ? kTfWrite : 0u) | (global ? kTfGlobal : 0u);
            }
            return true;
        }
        table = e & (pae ? kPaeAddress : 0xFFFFF000u);
    }
}

uint8_t* Interpreter::user_ptr(uint64_t va, uint32_t bytes) const {
    uint8_t* const base = _machine.firmware()->user_host_base();
    const uint64_t limit = _machine.firmware()->user_arena_size();
    const uint64_t eff = _mode == 8 ? va : static_cast<uint32_t>(va);
    if (!base || eff > limit || bytes > limit - eff) return nullptr;
    return base + static_cast<uintptr_t>(eff);
}

const Interpreter::Page* Interpreter::page(uint64_t va, bool write) {
    if (_machine.firmware() && _machine.firmware()->linux_user()) {
        const uint64_t eff = (_mode == 8 ? va : static_cast<uint32_t>(va)) & ~(kPageBytes - 1u);
        uint8_t* const p = user_ptr(eff, kPageBytes);
        if (!p) {
            _ok = false;
            return nullptr;
        }
        _user_page = Page{eff, eff, p, _global_gen, true, true, nullptr};
        return &_user_page;
    }
    const uint64_t exact_va = va;
    va &= ~(kPageBytes - 1u);
    const uint32_t ring = _supervisor ? 0u : _cpl;
    const uint32_t idx = JitState::line_index(static_cast<uint32_t>(va));
    Page& p = _pages[ring][idx];
    if ((p.global ? p.gen == _global_gen : p.gen == _tlb_gen) && p.va == va && (p.write || !write)) {
        if (p.host) {
            if (_mode != 8) {
                const uint32_t tag = static_cast<uint32_t>(va);
                JitState::Line& l = _state.tlb[ring][idx];
                if (write ? l.store != tag : l.load != tag) {
                    if (l.load == JitState::kNoPage) _state.note_dirty(ring, idx);
                    if (!p.global) _state.note_non_global(ring, idx);
                    l.load = tag;
                    l.store = p.write && !_jit.code_page(p.gpa) ? tag : JitState::kNoPage;
                    l.host = reinterpret_cast<uintptr_t>(p.host) - tag;
                }
            } else if constexpr (sizeof(uintptr_t) == 8) {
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
        return &p;
    }
    uint64_t gpa = 0;
    uint32_t tflags = 0;
    if (!translate(exact_va, write, gpa, &tflags)) {
        _ok = false;
        return nullptr;
    }
    gpa &= ~(kPageBytes - 1u);
    const bool is_write = (tflags & kTfWrite) != 0, is_global = (tflags & kTfGlobal) != 0;
    p = Page{va, gpa, _cpu.device(gpa) ? nullptr : _machine.vm().at(gpa, kPageBytes), is_global ? _global_gen : _tlb_gen, is_write, is_global, _machine.planes(gpa)};
    if (p.host) {
        if (_mode != 8) {
            const uint32_t tag = static_cast<uint32_t>(va);
            JitState::Line& l = _state.tlb[ring][idx];
            if (l.load == JitState::kNoPage) _state.note_dirty(ring, idx);
            if (!is_global) _state.note_non_global(ring, idx);
            l.load = tag;
            l.store = is_write && !_jit.code_page(gpa) ? tag : JitState::kNoPage;
            l.host = reinterpret_cast<uintptr_t>(p.host) - tag;
        } else if constexpr (sizeof(uintptr_t) == 8) {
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
    return &p;
}

const Interpreter::Page* Interpreter::planes(uint64_t va, uint32_t bytes, bool write) {
    const Page* const p = _ok && va % kPageBytes + bytes <= kPageBytes ? page(va, write) : nullptr;
    if (!p || !p->planes) return nullptr;
    _device = true;
    return p;
}

uint64_t Interpreter::linear(Seg seg, uint64_t offset, uint32_t bytes, bool write) {
    if (_mode == 4 && offset <= 0xFFFFFFFFull - (bytes - 1u)) {
        if (!_supervisor && (_shape.flat >> seg & 1u)) return offset;
        if (_supervisor && seg == kSs && _g.ss.base == 0 && _g.ss.limit == 0xFFFFFFFFu && (_g.ss.attrib & 0x82u) == 0x82u && !(_g.ss.attrib & 0xCu)) return offset;
    }
    const abi::x86::VmSeg& s = *(const abi::x86::VmSeg*[]){&_g.es, &_g.cs, &_g.ss, &_g.ds, &_g.fs, &_g.gs}[seg];
    if (_mode == 8) return seg == kFs || seg == kGs ? s.base + offset : offset;
    if (_machine.firmware() && _machine.firmware()->linux_user()) return (s.base + offset) & 0xFFFFFFFFu;
    constexpr uint16_t kPresent = 0x80, kCode = 8, kDown = 4, kAccess = 2; // writable data, readable code
    const bool real = !(_g.cr0 & kCr0Pe) || (_g.rflags & kEflagsVm), code = s.attrib & kCode;
    const bool was_ok = _ok;
    if (!real && (!(s.attrib & kPresent) || (write ? code || !(s.attrib & kAccess) : code && !(s.attrib & kAccess)))) _ok = false;
    const uint64_t last = offset + bytes - 1u;
    if (!real && !code && (s.attrib & kDown)) _ok = _ok && offset > s.limit && last <= (s.attrib & kSegDefault32 ? 0xFFFFFFFFu : 0xFFFFu);
    else _ok = _ok && last <= s.limit;
    if (was_ok && !_ok && !real) raise_fault(seg == kSs ? 12u : kVecGp, true, 0);
    return (s.base + offset) & 0xFFFFFFFFu;
}

uint64_t Interpreter::load(uint64_t va, uint32_t bytes) {
    if (!_ok) return 0;
    if (_machine.firmware() && _machine.firmware()->linux_user()) {
        const uint8_t* const p = user_ptr(va, bytes);
        if (!p) {
            _ok = false;
            return 0;
        }
        uint64_t v = 0;
        memcpy(&v, p, bytes);
        return v;
    }
    if ((va & (kPageBytes - 1u)) + bytes <= kPageBytes) {
        if (_mode != 8) {
            const uint32_t va32 = static_cast<uint32_t>(va);
            const uint32_t tag = va32 & ~static_cast<uint32_t>(kPageBytes - 1u);
            const JitState::Line& l = _state.tlb[_supervisor ? 0u : _cpl][JitState::line_index(va32)];
            if (l.load == tag) {
                uint64_t v = 0;
                memcpy(&v, reinterpret_cast<const uint8_t*>(l.host + va32), bytes);
                return v;
            }
        } else if constexpr (sizeof(uintptr_t) == 8) {
            const uint64_t tag = va & ~(kPageBytes - 1u);
            const JitState::Line64& l = _state.tlb64[_supervisor ? 0u : _cpl][JitState::line64_index(va)];
            if (l.load == tag) {
                uint64_t v = 0;
                memcpy(&v, reinterpret_cast<const uint8_t*>(l.host + static_cast<uintptr_t>(va)), bytes);
                return v;
            }
        }
    }
    uint64_t v = 0;
    for (uint32_t done = 0; done < bytes && _ok;) {
        const uint64_t cur = _mode == 8 ? (va + done) : ((va + done) & 0xFFFFFFFFu);
        const Page* p = page(cur, false);
        if (!p) return 0;
        const uint64_t at = cur % kPageBytes;
        const uint32_t n = kPageBytes - at < bytes - done ? static_cast<uint32_t>(kPageBytes - at) : bytes - done;
        if (p->host) memcpy(reinterpret_cast<uint8_t*>(&v) + done, p->host + at, n);
        else if (p->planes) {
            _device = true;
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
    if (_machine.firmware() && _machine.firmware()->linux_user()) {
        uint8_t* const p = user_ptr(va, bytes);
        if (!p) {
            _ok = false;
            return;
        }
        const uint64_t eff = _mode == 8 ? va : static_cast<uint32_t>(va);
        if (_jit.code_page(eff) || (bytes > 1 && _jit.code_page(eff + bytes - 1u))) {
            if (memcmp(p, &v, bytes) != 0) {
                const bool hits = _jit.has_code_bytes(eff, bytes);
                if (hits && _state.region && Jit::overlaps(*_state.region, p, bytes)) _region_changed = true;
                memcpy(p, &v, bytes);
                if (hits) _jit.invalidate_range(eff, bytes);
                return;
            }
        }
        memcpy(p, &v, bytes);
        return;
    }
    const bool single = (va & (kPageBytes - 1u)) + bytes <= kPageBytes;
    if (single) {
        if (_mode != 8) {
            const uint32_t va32 = static_cast<uint32_t>(va);
            const uint32_t tag = va32 & ~static_cast<uint32_t>(kPageBytes - 1u);
            const JitState::Line& l = _state.tlb[_supervisor ? 0u : _cpl][JitState::line_index(va32)];
            if (l.store == tag) {
                memcpy(reinterpret_cast<uint8_t*>(l.host + va32), &v, bytes);
                return;
            }
        } else if constexpr (sizeof(uintptr_t) == 8) {
            const uint64_t tag = va & ~(kPageBytes - 1u);
            const JitState::Line64& l = _state.tlb64[_supervisor ? 0u : _cpl][JitState::line64_index(va)];
            if (l.store == tag) {
                memcpy(reinterpret_cast<uint8_t*>(l.host + static_cast<uintptr_t>(va)), &v, bytes);
                return;
            }
        }
    }
    const uint64_t last_va = _mode == 8 ? (va + bytes - 1u) : ((va + bytes - 1u) & 0xFFFFFFFFu);
    const Page* first = page(va, true);
    if (!first || (!single && !page(last_va, true))) return; // all of it or nothing
    for (uint32_t done = 0; done < bytes;) {
        const uint64_t cur = _mode == 8 ? (va + done) : ((va + done) & 0xFFFFFFFFu);
        const Page* p = done ? page(cur, true) : first;
        const uint64_t at = cur % kPageBytes;
        const uint32_t n = kPageBytes - at < bytes - done ? static_cast<uint32_t>(kPageBytes - at) : bytes - done;
        if (p->host) {
            const uint8_t* const src = reinterpret_cast<const uint8_t*>(&v) + done;
            if (memcmp(p->host + at, src, n) != 0) {
                const bool hits = _jit.has_code_bytes(p->gpa + at, n);
                if (hits && _state.region && Jit::overlaps(*_state.region, p->host + at, n)) _region_changed = true;
                memcpy(p->host + at, src, n);
                if (hits) _jit.invalidate_page(p->gpa + at);
            }
        } else if (p->planes) {
            _device = true;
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
    const bool mode64 = (_g.efer & kEferLma) != 0 || _mode == 8;
    if (_pages[0].empty() || !_state.tlb_ready || _state.tlb_is64 != mode64 || ++_tlb_gen == 0 || (!keep_global && ++_global_gen == 0)) {
        _tlb_gen = 1, _global_gen = 1;
        _pages[0].assign(kPages, Page{});
        _pages[1].assign(kPages, Page{});
        keep_global = false;
    }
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

void Interpreter::flush() {
    flush_tlb();
    _jit.invalidate_code();
    _region_changed = true;
}

void Interpreter::fill(uint64_t va) {
    const uint64_t tag64 = va & ~(kPageBytes - 1u);
    const uint32_t idx = JitState::line_index(static_cast<uint32_t>(tag64));
    const Page& p = _pages[_cpl][idx];
    if (!(p.global ? p.gen == _global_gen : p.gen == _tlb_gen) || p.va != tag64 || !p.host) return;
    if (_mode == 8) {
        if constexpr (sizeof(uintptr_t) == 8) {
            const uint32_t idx64 = JitState::line64_index(tag64);
            JitState::Line64& l = _state.lines64[idx64];
            if (l.load == JitState::kNoPage64) _state.note_dirty(_cpl, idx64);
            if (!p.global) _state.note_non_global(_cpl, idx64);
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
    l.store = p.write && !_jit.code_page(p.gpa) ? tag : JitState::kNoPage;
    l.host = reinterpret_cast<uintptr_t>(p.host) - tag;
}

size_t Interpreter::code(uint64_t va, const uint8_t*& p, uint8_t (&joined)[kMaxInsn]) {
    if (_machine.firmware() && _machine.firmware()->linux_user()) {
        const uint64_t limit = _machine.firmware()->user_arena_size();
        const uint64_t eff = _mode == 8 ? va : static_cast<uint32_t>(va);
        if (eff >= limit) return 0;
        const size_t avail = static_cast<size_t>(limit - eff < kMaxInsn ? limit - eff : kMaxInsn);
        p = user_ptr(eff, static_cast<uint32_t>(avail));
        return p ? avail : 0;
    }
    const uint64_t at = va % kPageBytes;
    const Page* first = page(va, false);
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
    const Page* next = page(next_va, false);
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
    if (_mode != 8 && _g.rip > _g.cs.limit) return nullptr;
    const uint8_t* code = nullptr;
    uint8_t joined[kMaxInsn];
    size_t n = 0;
    const uint64_t at = va & (kPageBytes - 1u);
    if (_machine.firmware() && _machine.firmware()->linux_user()) {
        const uint64_t limit = _machine.firmware()->user_arena_size();
        const uint64_t eff = _mode == 8 ? va : static_cast<uint32_t>(va);
        if (eff >= limit) return nullptr;
        n = static_cast<size_t>(limit - eff < kMaxInsn ? limit - eff : kMaxInsn);
        code = user_ptr(eff, static_cast<uint32_t>(n));
        if (!code) return nullptr;
    } else if (!_supervisor && at <= kPageBytes - kMaxInsn) {
        if (_mode != 8) {
            const uint32_t va32 = static_cast<uint32_t>(va);
            const JitState::Line& l = _state.lines[JitState::line_index(va32)];
            if (l.load == (va32 & ~static_cast<uint32_t>(kPageBytes - 1u))) {
                code = reinterpret_cast<const uint8_t*>(l.host + va32);
                n = kPageBytes - at;
            }
        } else if constexpr (sizeof(uintptr_t) == 8) {
            const JitState::Line64& l = _state.lines64[JitState::line64_index(va)];
            if (l.load == (va & ~(kPageBytes - 1u))) {
                code = reinterpret_cast<const uint8_t*>(l.host + static_cast<uintptr_t>(va));
                n = kPageBytes - at;
            }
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
            uint64_t a = 0, b = 0;
            memcpy(&a, c.bytes, 8);
            memcpy(&b, code, 8);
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
                if (n < kMaxInsn) page(_mode == 8 ? (va + n) : ((va + n) & 0xFFFFFFFFu), false), _ok = true;
                return c.va = ~0ull, nullptr;
            }
        } else {
            _jit.patched(va);
        }
        if (!known) return nullptr;
        c.va = va, c.mode = _mode, c.insn = in;
        memcpy(c.bytes, code, in.len);
    }
    return _mode == 8 || _g.rip + c.insn.len - 1u <= _g.cs.limit ? &c : nullptr;
}

} // namespace vrtl
