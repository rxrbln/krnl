// vrtl: extended memory for DOS programs by the eXtended Memory Specification 3.0
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "xms.h"

#include "dos.h"
#include "libc/string.h"

namespace vrtl {

constexpr size_t kMostHandles = 0xFFFF;

static void set16(uint64_t& r, uint64_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); }
static void set32(uint64_t& r, uint64_t v) { r = (r & ~0xFFFFFFFFull) | (v & 0xFFFFFFFFu); }
static uint64_t most16(uint64_t v) { return v < 0xFFFFu ? v : 0xFFFFu; }

void Xms::install() {
    // A short jump over three bytes that a program may patch, then the call of vrtl and a far return
    const uint8_t entry[kEntryBytes] = {0xEB, 0x03, 0x90, 0x90, 0x90, 0xE6, kFirmwarePort, 0xCB};
    _vm.put(linear(kRom, kEntry), entry);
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
    bool status = true; // AX tells whether it went well
    const uint8_t error = carry_out(g, status);
    if (status) set16(g.rax, error == kOk);
    if (error != kOk || !status) g.rbx = (g.rbx & ~0xFFull) | error;
}

uint32_t Xms::free_handles() const {
    size_t used = 0;
    for (const Handle& h : _handles) used += h.used;
    return static_cast<uint32_t>(kMostHandles - used);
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
    case 0x10: return set16(g.rdx, 0), kNoUmbs;
    case 0x11:
    case 0x12: return kBadUmb;
    case 0x88: return status = false, set32(g.rax, largest), set32(g.rdx, total), set32(g.rcx, _memory.end() - 1u), total ? kOk : kNoMemory;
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
    if (gpa_out) *gpa_out = h->base + offset;
    return bytes ? _vm.at(h->base + offset, bytes) : _vm.at(0, 0);
}

uint8_t Xms::move(const Move& m) {
    if (m.bytes & 1u) return kBadLength;
    uint8_t error = kOk;
    uint64_t dst_gpa = 0;
    const uint8_t* const from = place(m.source, m.source_offset, m.bytes, kBadSourceHandle, error);
    uint8_t* const to = from ? place(m.dest, m.dest_offset, m.bytes, kBadDestHandle, error, &dst_gpa) : nullptr;
    if (to) {
        memmove(to, from, m.bytes);
        if (m.bytes) _dirty_gpa = dst_gpa, _dirty_bytes = m.bytes;
    }
    return error;
}

} // namespace vrtl
