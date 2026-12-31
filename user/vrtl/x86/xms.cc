// vrtl: extended memory for DOS programs by the eXtended Memory Specification 3.0
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "xms.h"

#include "dos.h"
#include "libc/string.h"
#include "machine.h"

namespace vrtl {

constexpr size_t kMostHandles = 0xFFFF;

static void set16(uint64_t& r, uint64_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); }
static void set32(uint64_t& r, uint64_t v) { r = (r & ~0xFFFFFFFFull) | (v & 0xFFFFFFFFu); }
static uint64_t most16(uint64_t v) { return v < 0xFFFFu ? v : 0xFFFFu; }

void Xms::install() {
    // A short jump over three bytes that a program may patch, then the call of vrtl and a far return
    const uint8_t entry[kEntryBytes] = {0xEB, 0x03, 0x90, 0x90, 0x90, 0xE6, kFirmwarePort, 0xCB};
    _vm.put(linear(kRom, kEntry), entry);
    _umbs = {{0xE000u, 0x1000u, false}}; // 64 KiB UMB block above EMS (0xD000) and below ROM (0xF000)
    _installed = true;
}

bool Xms::multiplex(abi::x86::VmRegs& g) {
    const uint16_t ax = static_cast<uint16_t>(g.rax);
    if (!_installed || (ax != 0x4300 && ax != 0x4310)) return false;
    if (ax == 0x4300) g.rax = (g.rax & ~0xFFull) | 0x80u;
    else g.es = {kRom, hw::kSegData16, 0xFFFF, uint64_t{kRom} << 4}, set16(g.rbx, kEntry);
    return true;
}

void Xms::call(abi::x86::VmRegs& g) {
    const uint8_t fn = static_cast<uint8_t>(g.rax >> 8);
    bool status = true; // AX tells whether it went well
    const uint8_t error = carry_out(g, status);
    if (status) set16(g.rax, error == kOk);
    if (error != kOk || (!status && fn != 0x00u)) g.rbx = (g.rbx & ~0xFFull) | error;
}

uint32_t Xms::free_handles() const {
    size_t used = 0;
    for (const Handle& h : _handles) used += h.used;
    const size_t avail = kMostHandles > 1u ? kMostHandles - 1u : 0u;
    return used < avail ? static_cast<uint32_t>(avail - used) : 0u;
}

uint8_t Xms::carry_out(abi::x86::VmRegs& g, bool& status) {
    const uint8_t function = static_cast<uint8_t>(g.rax >> 8);
    Handle* const h = handle(g.rdx);
    const uint64_t largest = _memory.largest() >> 10, total = _memory.free_bytes() >> 10;
    switch (function) {
    case 0x00: return status = false, set16(g.rax, 0x0300), set16(g.rbx, 0x0001), set16(g.rdx, 1), kOk;
    case 0x01:
        if (_hma_used) return kHmaInUse;
        return _hma_used = true, kOk;
    case 0x02:
        if (!_hma_used) return kHmaNotAllocated;
        return _hma_used = false, kOk;
    case 0x03:
    case 0x04:
    case 0x05:
    case 0x06: return kOk;
    case 0x07: return status = false, set16(g.rax, 1), kOk;
    case 0x08: return status = false, set16(g.rax, most16(largest)), set16(g.rdx, most16(total)), total ? kOk : kNoMemory;
    case 0x09: return allocate(g.rdx & 0xFFFFu, g.rdx);
    case 0x89: return allocate(g.rdx & 0xFFFFFFFFu, g.rdx);
    case 0x0A:
        if (!h) return kBadHandle;
        if (h->locks) return kLocked;
        if (h->base) _memory.free(h->base);
        return *h = {}, kOk;
    case 0x0B: return move(_vm.get<Move>(linear(g.ds.selector, g.rsi)));
    case 0x0C:
        if (!h) return kBadHandle;
        if (!h->base) return kLockFails;
        if (h->locks == 0xFF) return kLockOverflow;
        return ++h->locks, set16(g.rdx, h->base >> 16), set16(g.rbx, h->base), kOk;
    case 0x0D:
        if (!h) return kBadHandle;
        if (!h->locks) return kNotLocked;
        return --h->locks, kOk;
    case 0x0E:
    case 0x8E: {
        if (!h) return kBadHandle;
        const uint32_t left = free_handles();
        if (function == 0x0E) return set16(g.rbx, static_cast<uint32_t>(h->locks) << 8 | (left < 0xFFu ? left : 0xFFu)), set16(g.rdx, most16(h->kib)), kOk;
        return set16(g.rbx, (g.rbx & 0xFFu) | static_cast<uint32_t>(h->locks) << 8), set16(g.rcx, left), set32(g.rdx, h->kib), kOk;
    }
    case 0x0F: return h ? resize(*h, g.rbx & 0xFFFFu) : kBadHandle;
    case 0x8F: return h ? resize(*h, g.rbx & 0xFFFFFFFFu) : kBadHandle;
    case 0x10: return umb_alloc(static_cast<uint16_t>(g.rdx), g.rbx, g.rdx);
    case 0x11: return umb_free(static_cast<uint16_t>(g.rdx));
    case 0x12: return umb_resize(static_cast<uint16_t>(g.rdx), static_cast<uint16_t>(g.rbx), g.rdx);
    case 0x88: {
        const uint64_t end_addr = _memory.end() > 0 ? _memory.end() - 1u : 0u;
        return status = false, set32(g.rax, largest), set32(g.rdx, total), set32(g.rcx, end_addr > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(end_addr)), total ? kOk : kNoMemory;
    }
    default: return kNotImplemented;
    }
}

uint8_t Xms::allocate(uint64_t kib, uint64_t& dx) {
    set16(dx, 0);
    size_t n = 1;
    while (n < _handles.size() && _handles[n].used) ++n;
    if (n == kMostHandles) return kNoHandles;
    const uint32_t base = kib ? _memory.allocate(kib << 10, HighMemory::kXms) : 0;
    if (kib && !base) return kNoMemory;
    if (n == _handles.size()) _handles.emplace_back();
    _handles[n] = {true, 0, base, static_cast<uint32_t>(kib)};
    return set16(dx, n), kOk;
}

uint8_t Xms::resize(Handle& h, uint64_t kib) {
    if (h.locks) return kLocked;
    uint32_t base = 0;
    if (kib) base = h.base ? _memory.resize(h.base, kib << 10) : _memory.allocate(kib << 10, HighMemory::kXms);
    else if (h.base) _memory.free(h.base);
    if (kib && !base) return kNoMemory;
    h.base = base, h.kib = static_cast<uint32_t>(kib);
    return kOk;
}

void Xms::umb_merge() {
    for (size_t i = 0; i + 1u < _umbs.size();) {
        if (!_umbs[i].used && !_umbs[i + 1u].used && static_cast<uint32_t>(_umbs[i].seg) + _umbs[i].size == _umbs[i + 1u].seg) {
            _umbs[i].size = static_cast<uint16_t>(_umbs[i].size + _umbs[i + 1u].size);
            _umbs.erase(_umbs.begin() + static_cast<ptrdiff_t>(i + 1u));
        } else {
            ++i;
        }
    }
}

uint8_t Xms::umb_alloc(uint16_t want, uint64_t& bx, uint64_t& dx) {
    umb_merge();
    uint16_t largest = 0;
    for (size_t i = 0; i < _umbs.size(); ++i) {
        if (_umbs[i].used) continue;
        if (_umbs[i].size > largest) largest = _umbs[i].size;
        if (want && _umbs[i].size >= want) {
            const uint16_t seg = _umbs[i].seg;
            if (_umbs[i].size > want) {
                const Umb rest{static_cast<uint16_t>(seg + want), static_cast<uint16_t>(_umbs[i].size - want), false};
                _umbs[i].size = want;
                _umbs.insert(_umbs.begin() + static_cast<ptrdiff_t>(i + 1u), rest);
            }
            _umbs[i].used = true;
            return set16(bx, seg), set16(dx, want), kOk;
        }
    }
    set16(dx, largest);
    return largest ? kSmallerUmb : kNoUmbs;
}

uint8_t Xms::umb_free(uint16_t seg) {
    for (Umb& u : _umbs) {
        if (u.used && u.seg == seg) {
            u.used = false;
            umb_merge();
            return kOk;
        }
    }
    return kBadUmb;
}

uint8_t Xms::umb_resize(uint16_t seg, uint16_t want, uint64_t& dx) {
    if (want == 0) return umb_free(seg);
    umb_merge();
    for (size_t i = 0; i < _umbs.size(); ++i) {
        if (!_umbs[i].used || _umbs[i].seg != seg) continue;
        if (want <= _umbs[i].size) {
            if (want < _umbs[i].size) {
                const Umb rest{static_cast<uint16_t>(seg + want), static_cast<uint16_t>(_umbs[i].size - want), false};
                _umbs[i].size = want;
                _umbs.insert(_umbs.begin() + static_cast<ptrdiff_t>(i + 1u), rest);
                umb_merge();
            }
            return kOk;
        }
        const uint16_t avail = static_cast<uint16_t>(_umbs[i].size + (i + 1u < _umbs.size() && !_umbs[i + 1u].used ? _umbs[i + 1u].size : 0u));
        if (want <= avail) {
            const uint16_t extra = static_cast<uint16_t>(want - _umbs[i].size);
            _umbs[i].size = want;
            if (_umbs[i + 1u].size == extra) _umbs.erase(_umbs.begin() + static_cast<ptrdiff_t>(i + 1u));
            else _umbs[i + 1u].seg = static_cast<uint16_t>(_umbs[i + 1u].seg + extra), _umbs[i + 1u].size = static_cast<uint16_t>(_umbs[i + 1u].size - extra);
            return kOk;
        }
        return set16(dx, avail), kSmallerUmb;
    }
    return kBadUmb;
}

// Memory of a block, or with the handle 0 at a segment and offset
uint8_t* Xms::place(uint16_t n, uint32_t offset, uint32_t bytes, uint8_t bad_handle, uint8_t& error, uint64_t* gpa_out) {
    if (!n) {
        const uint64_t gpa = (offset >> 16 << 4) + (offset & 0xFFFFu);
        uint8_t* const p = _vm.at(gpa, bytes);
        if (!p) error = bad_handle + 1u; // the offset
        else if (gpa_out) *gpa_out = gpa;
        return p;
    }
    const Handle* const h = handle(n);
    if (!h) return error = bad_handle, nullptr;
    const uint64_t size = uint64_t{h->kib} << 10;
    if (offset > size) return error = bad_handle + 1u, nullptr;
    if (bytes > size - offset) return error = kBadLength, nullptr;
    const uint64_t gpa = uint64_t{h->base} + offset;
    if (gpa_out) *gpa_out = gpa;
    return bytes ? _vm.at(gpa, bytes) : _vm.at(0, 0);
}

uint8_t Xms::move(const Move& m) {
    if (m.bytes & 1u) return kBadLength;
    uint8_t error = kOk;
    uint64_t src_gpa = 0, dst_gpa = 0;
    const uint8_t* const from = place(m.source, m.source_offset, m.bytes, kBadSourceHandle, error, &src_gpa);
    uint8_t* const to = from ? place(m.dest, m.dest_offset, m.bytes, kBadDestHandle, error, &dst_gpa) : nullptr;
    if (to) {
        if (m.bytes && _machine && (_machine->vga_planes_overlap(src_gpa, m.bytes) || _machine->vga_planes_overlap(dst_gpa, m.bytes))) {
            std::vector<uint8_t> scratch(m.bytes);
            if (!_machine->copy_from_guest(src_gpa, scratch.data(), m.bytes) ||
                !_machine->copy_to_guest(dst_gpa, scratch.data(), m.bytes)) return kBadDestOffset;
        } else {
            memmove(to, from, m.bytes);
        }
        if (m.bytes) _dirty_gpa = dst_gpa, _dirty_bytes = m.bytes;
    }
    return error;
}

} // namespace vrtl
