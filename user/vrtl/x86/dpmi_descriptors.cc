// vrtl: DPMI: the client's descriptors
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dpmi.h"

#include "libc/string.h"

namespace vrtl {

using namespace hw;

constexpr uint16_t kRing3 = 0x60, kGranular = 1u << 11;
enum : uint16_t { kNoDescriptor = 0x8011, kBadValue = 0x8021, kBadSelector = 0x8022 };

uint64_t* Dpmi::descriptor(uint32_t selector) {
    const uint32_t i = (selector & 0xFFFFu) >> 3;
    return (selector & 7u) == 7u && i < _used.size() && _used[i] ? &_table[i] : nullptr;
}

bool Dpmi::protected_selector(uint32_t selector) const {
    const uint32_t i = (selector & 0xFFFFu) >> 3;
    if (i == (kHostSelector >> 3)) return true;
    if (i < _used.size() && _used[i] >= 2) return true;
    if (_locked && i == (_locked >> 3)) return true;
    for (const Callback& c : _callbacks)
        if (c.stack && i == (c.stack >> 3)) return true;
    return false;
}

bool Dpmi::update(uint32_t selector) {
    const uint32_t i = (selector & 0xFFFFu) >> 3;
    return _vm.set_ldt(i, 1, &_table[i]);
}

uint64_t Dpmi::make(uint32_t base, uint32_t limit, uint16_t attributes) {
    attributes = static_cast<uint16_t>((attributes & ~kGranular) | kRing3);
    if (limit > 0xFFFFFu) limit >>= 12, attributes |= kGranular;
    return (limit & 0xFFFFu) | static_cast<uint64_t>(base & 0xFFFFFFu) << 16 | static_cast<uint64_t>(attributes & 0xFFu) << 40 | static_cast<uint64_t>(limit >> 16) << 48 |
           static_cast<uint64_t>(attributes >> 8) << 52 | static_cast<uint64_t>(base >> 24) << 56;
}

void Dpmi::set_base(uint64_t& d, uint32_t base) { d = (d & 0x00FFFF000000FFFFull) | static_cast<uint64_t>(base & 0xFFFFFFu) << 16 | static_cast<uint64_t>(base >> 24) << 56; }

bool Dpmi::set_limit(uint64_t& d, uint32_t limit) {
    if (limit > 0xFFFFFu && (limit & 0xFFFu) != 0xFFFu) return false;
    d = make(base(d), limit, attributes(d));
    return true;
}

// Entries that follow each other, as data of 0 bytes; 0 if there are none
uint16_t Dpmi::allocate_selectors(uint32_t n) {
    uint32_t first = kFirstSelector, free = 0;
    for (; free < n && first + free < kSelectors;) {
        if (first + free < _used.size() && _used[first + free]) first += free + 1u, free = 0;
        else ++free;
    }
    if (n == 0 || free < n) return 0;
    if (first + n > _used.size()) _used.resize(first + n), _table.resize(first + n);
    for (uint32_t i = first; i < first + n; ++i) _used[i] = 1, _table[i] = make(0, 0, kSegData16 | (_wide ? kSegDefault32 : 0));
    if (!_vm.set_ldt(first, n, &_table[first])) {
        for (uint32_t i = first; i < first + n; ++i) _used[i] = 0, _table[i] = 0;
        return 0;
    }
    return static_cast<uint16_t>(first << 3 | 7u);
}

uint16_t Dpmi::selector_for(uint32_t base, uint32_t limit, uint16_t attributes) {
    uint32_t slot = kFirstSelector;
    for (; slot < kSelectors && slot < _used.size() && _used[slot]; ++slot) {}
    if (slot >= kSelectors) return 0;
    if (slot >= _used.size()) _used.resize(slot + 1u), _table.resize(slot + 1u);
    _used[slot] = 1;
    _table[slot] = make(base, limit, attributes);
    if (!_vm.set_ldt(slot, 1, &_table[slot])) {
        _used[slot] = 0, _table[slot] = 0;
        return 0;
    }
    return static_cast<uint16_t>(slot << 3 | 7u);
}

uint32_t Dpmi::address(uint16_t selector, uint64_t offset) {
    if ((selector & 0xFFFCu) == 0x0040u) return 0x400u + static_cast<uint32_t>(offset);
    const uint64_t* d = descriptor(selector);
    return d ? base(*d) + static_cast<uint32_t>(offset) : ~0u;
}

bool Dpmi::wide(uint16_t selector) {
    const uint64_t* d = descriptor(selector);
    return d && (attributes(*d) & kSegDefault32);
}

uint16_t Dpmi::segment_to_descriptor(uint16_t seg) {
    for (uint32_t i = kFirstSelector; i < _table.size(); ++i)
        if (_used[i] == 2 && base(_table[i]) == static_cast<uint32_t>(seg) << 4) return static_cast<uint16_t>(i << 3 | 7u);
    const uint16_t s = selector_for(static_cast<uint32_t>(seg) << 4, 0xFFFF, kSegData16);
    if (s) _used[s >> 3] = 2; // never freed or changed
    return s;
}

// Functions 00xxh
uint16_t Dpmi::descriptors(abi::x86::VmRegs& g) {
    const uint32_t bx = g.rbx & 0xFFFFu, cx = g.rcx & 0xFFFFu, dx = g.rdx & 0xFFFFu, function = g.rax & 0xFFu;
    auto low = [](uint64_t& r, uint32_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); };
    if (function == 0x00) {
        const uint16_t s = allocate_selectors(cx);
        if (!s) return kNoDescriptor;
        low(g.rax, s);
        return 0;
    }
    if (function == 0x02) {
        const uint16_t s = segment_to_descriptor(static_cast<uint16_t>(bx));
        if (!s) return kNoDescriptor;
        low(g.rax, s);
        return 0;
    }
    if (function == 0x03) return low(g.rax, 8), uint16_t{0};
    if (function == 0x0D) {
        const uint32_t i = bx >> 3;
        if ((bx & 7u) != 7u || i <= kHostSelector >> 3 || (i < _used.size() && _used[i])) return kNoDescriptor;
        if (i >= _used.size()) _used.resize(i + 1u), _table.resize(i + 1u);
        _used[i] = 1, _table[i] = make(0, 0, kSegData16);
        if (!update(bx)) {
            _used[i] = 0, _table[i] = 0;
            return kBadValue;
        }
        return 0;
    }
    uint64_t* d = descriptor(bx);
    if (!d || bx >> 3 == kHostSelector >> 3) return kBadSelector;
    if (function != 0x06 && function != 0x0B && protected_selector(bx)) return kBadSelector;
    const uint32_t buffer = address(g.es.selector, reach(g.rdi));
    const uint64_t old = *d;
    switch (function) {
    case 0x01:
        if ((g.cs.selector ^ bx) < 4u || (g.ss.selector ^ bx) < 4u) return kBadSelector;
        *d = 0, _used[bx >> 3] = 0;
        if (!update(bx)) {
            *d = old, _used[bx >> 3] = 1;
            return kBadValue;
        }
        for (abi::x86::VmSeg* s : {&g.ds, &g.es, &g.fs, &g.gs})
            if ((s->selector ^ bx) < 4u) *s = {};
        return 0;
    case 0x06: return low(g.rcx, base(*d) >> 16), low(g.rdx, base(*d)), uint16_t{0};
    case 0x07: set_base(*d, cx << 16 | dx); break;
    case 0x08:
        if (!set_limit(*d, cx << 16 | dx)) return kBadValue;
        break;
    case 0x09: {
        const uint16_t a = static_cast<uint16_t>((cx & 0xFFu) | (cx >> 4 & 0xF00u));
        if ((a & (kRing3 | 0x10u)) != (kRing3 | 0x10u)) return kBadValue;
        if ((a & 0x08u) && (a & kSegLong)) return kBadValue;
        *d = (*d & ~(0xF0FFull << 40)) | static_cast<uint64_t>(a & 0xFFu) << 40 | static_cast<uint64_t>(a >> 8) << 52;
        break;
    }
    case 0x0A: { // the same memory as data
        const uint64_t alias = (*d & ~(0xFFull << 40)) | static_cast<uint64_t>((kSegData16 & 0xFFu) | kRing3) << 40;
        const uint16_t s = allocate_selectors(1);
        if (!s) return kNoDescriptor;
        *descriptor(s) = alias;
        if (!update(s)) {
            *descriptor(s) = 0, _used[s >> 3] = 0;
            return kNoDescriptor;
        }
        return low(g.rax, s), uint16_t{0};
    }
    case 0x0B: return _vm.put(buffer, *d) ? 0 : kBadValue;
    case 0x0C: {
        if (!_vm.at(buffer, sizeof(uint64_t))) return kBadValue;
        const uint64_t v = _vm.get<uint64_t>(buffer);
        const uint16_t a = attributes(v);
        if ((a & (kRing3 | 0x10u)) != (kRing3 | 0x10u)) return kBadValue;
        if ((a & 0x08u) && (a & kSegLong)) return kBadValue;
        *d = v;
        break;
    }
    default: return 0x8001;
    }
    if (!update(bx)) {
        *d = old;
        return kBadValue;
    }
    return 0;
}

} // namespace vrtl
