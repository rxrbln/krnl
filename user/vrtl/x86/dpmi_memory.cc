// vrtl: DPMI: memory above the first megabyte (DPMI 0.9 + 1.0 linear & physical mappings)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"
#include "dpmi.h"
#include "machine.h"

#include "libc/string.h"

namespace vrtl {

constexpr uint32_t kDpmiPage = 4096;
constexpr size_t kMaxPhysMaps = 1024;
enum : uint16_t { kUnsupported = 0x8001, kNoMemoryLeft = 0x8013, kBadValue = 0x8021, kBadSelector = 0x8022, kBadHandle = 0x8023, kBadAddress = 0x8024, kBadLinear = 0x8025 };

void Dpmi::sync_dpmi1_state() {
    if (_dpmi1_owner == _locked_base) return;
    _dpmi1_owner = _locked_base;
    _linear_blocks.clear();
    _phys_maps.clear();
    for (Address& a : _pm_ext_exceptions) a = {};
    for (Address& a : _rm_ext_exceptions) a = {};
}

Dpmi::LinearBlock* Dpmi::find_linear(uint32_t handle) {
    for (LinearBlock& b : _linear_blocks)
        if (b.base == handle) return &b;
    return nullptr;
}

// Functions 05xxh and 08xxh
uint16_t Dpmi::memory(abi::x86::VmRegs& g) {
    auto pair = [](uint64_t high, uint64_t low) { return static_cast<uint32_t>(high << 16) | static_cast<uint32_t>(low & 0xFFFFu); };
    auto set_pair = [](uint64_t& high, uint64_t& low, uint32_t v) { high = (high & ~0xFFFFull) | v >> 16, low = (low & ~0xFFFFull) | (v & 0xFFFFu); };
    switch (g.rax & 0xFFFFu) {
    case 0x0500: {
        const uint32_t largest = _memory.largest(), pages = largest / kDpmiPage, all = static_cast<uint32_t>(_vm.ram_size() / kDpmiPage);
        uint32_t info[12];
        for (uint32_t& i : info) i = ~0u;
        info[0] = largest, info[1] = info[2] = pages, info[3] = info[4] = info[6] = all, info[5] = info[7] = pages, info[8] = 0;
        return _vm.put(address(g.es.selector, reach(g.rdi)), info) ? 0 : kBadValue;
    }
    case 0x0501: {
        const uint32_t req = pair(g.rbx, g.rcx);
        if (!req || req > 0xFFFFF000u) return !req ? kBadValue : kNoMemoryLeft;
        const uint32_t at = _memory.allocate(req, client_owner());
        if (!at) return kNoMemoryLeft;
        const uint32_t pages = (req + kDpmiPage - 1u) / kDpmiPage;
        _linear_blocks.push_back({at, pages * kDpmiPage, std::vector<uint16_t>(pages, 0x0009u)});
        set_pair(g.rbx, g.rcx, at), set_pair(g.rsi, g.rdi, at);
        return 0;
    }
    case 0x0502: {
        const uint32_t at = pair(g.rsi, g.rdi);
        if (at == _locked_base || !_memory.owns(at, client_owner()) || !find_linear(at) || !_memory.free(at)) return kBadHandle;
        for (size_t i = 0; i < _linear_blocks.size(); ++i) {
            if (_linear_blocks[i].base == at) {
                _linear_blocks[i] = std::move(_linear_blocks.back());
                _linear_blocks.pop_back();
                break;
            }
        }
        return 0;
    }
    case 0x0503: {
        const uint32_t at = pair(g.rsi, g.rdi);
        LinearBlock* const existing = (at == _locked_base || !_memory.owns(at, client_owner())) ? nullptr : find_linear(at);
        if (!existing) return kBadHandle;
        const uint32_t req = pair(g.rbx, g.rcx);
        if (!req || req > 0xFFFFF000u) return !req ? kBadValue : kNoMemoryLeft;
        const uint32_t old_size = existing->size;
        const uint32_t to = _memory.resize(at, req);
        if (!to) return kNoMemoryLeft;
        const uint32_t pages = (req + kDpmiPage - 1u) / kDpmiPage;
        const uint32_t aligned = pages * kDpmiPage;
        if (_vm.software() && _machine && to != at) {
            const uint32_t kept = old_size < aligned ? old_size : aligned;
            _machine->cpu(0).interpreter().jit().invalidate_range(to, kept);
            _machine->cpu(0).interpreter().jit().invalidate_range(at, old_size);
        }
        existing->base = to, existing->size = aligned;
        existing->attrs.resize(pages, 0x0009u);
        set_pair(g.rbx, g.rcx, to), set_pair(g.rsi, g.rdi, to);
        return 0;
    }
    case 0x0504: { // DPMI 1.0 Allocate Linear Memory Block
        const uint32_t req_addr = static_cast<uint32_t>(g.rbx);
        const uint32_t size = static_cast<uint32_t>(g.rcx);
        const uint32_t flags = static_cast<uint32_t>(g.rdx);
        if (!size || (req_addr & (kDpmiPage - 1u)) != 0 || (flags & ~1u) != 0) return kBadValue;
        if (size > 0xFFFFF000u) return kNoMemoryLeft;
        const uint32_t pages = (size + kDpmiPage - 1u) / kDpmiPage;
        const uint32_t aligned = pages * kDpmiPage;
        const uint32_t at = req_addr ? _memory.allocate_at(req_addr, aligned, client_owner()) : _memory.allocate(aligned, client_owner());
        if (!at) return req_addr ? kBadLinear : kNoMemoryLeft;
        _vm.zero(at, aligned);
        if (_vm.software() && _machine) _machine->cpu(0).interpreter().jit().invalidate_range(at, aligned);
        const uint16_t init_attr = (flags & 1u) ? 0x0009u : 0x0008u; // committed/uncommitted R/W
        _linear_blocks.push_back({at, aligned, std::vector<uint16_t>(pages, init_attr)});
        g.rbx = at, g.rsi = at;
        return 0;
    }
    case 0x0505: { // DPMI 1.0 Resize Linear Memory Block
        const uint32_t handle = static_cast<uint32_t>(g.rsi);
        const uint32_t new_size = static_cast<uint32_t>(g.rcx);
        const uint32_t flags = static_cast<uint32_t>(g.rdx);
        if (!new_size || (flags & ~3u) != 0) return kBadValue;
        if (new_size > 0xFFFFF000u) return kNoMemoryLeft;
        if (handle == _locked_base || !_memory.owns(handle, client_owner())) return kBadHandle;
        LinearBlock* const existing = find_linear(handle);
        if (!existing) return kBadHandle;
        const uint32_t old_base = existing->base, old_size = existing->size;
        const uint32_t new_pages = (new_size + kDpmiPage - 1u) / kDpmiPage;
        const uint32_t aligned = new_pages * kDpmiPage;
        const uint32_t to = _memory.resize(handle, aligned);
        if (!to) return kNoMemoryLeft;
        if (aligned > old_size) _vm.zero(to + old_size, aligned - old_size);
        if (_vm.software() && _machine) {
            if (to != old_base) {
                _machine->cpu(0).interpreter().jit().invalidate_range(to, aligned);
                _machine->cpu(0).interpreter().jit().invalidate_range(old_base, old_size);
            } else if (aligned > old_size) {
                _machine->cpu(0).interpreter().jit().invalidate_range(to + old_size, aligned - old_size);
            }
        }
        existing->base = to, existing->size = aligned;
        existing->attrs.resize(new_pages, (flags & 1u) ? 0x0009u : 0x0008u);
        if ((flags & 2u) && to != old_base) {
            const uint32_t raw_count = static_cast<uint32_t>(g.rdi);
            const uint32_t count = raw_count <= 8192u ? raw_count : 8192u;
            const uint32_t list_addr = address(g.es.selector, reach(g.rbx));
            if (_vm.at(list_addr, uint64_t{count} * 2u)) {
                for (uint32_t i = 0; i < count; ++i) {
                    const uint16_t sel = _vm.get<uint16_t>(list_addr + i * 2u);
                    uint64_t* const d = descriptor(sel);
                    if (!d || protected_selector(sel)) continue;
                    const uint32_t b = base(*d);
                    if (b >= old_base && b < old_base + old_size) {
                        set_base(*d, to + (b - old_base));
                        update(sel);
                    }
                }
            }
        }
        g.rbx = to, g.rsi = to;
        return 0;
    }
    case 0x0506: // DPMI 1.0 Get Page Attributes
    case 0x0507: { // DPMI 1.0 Set Page Attributes
        const bool is_set = (g.rax & 0xFFFFu) == 0x0507u;
        const uint32_t handle = static_cast<uint32_t>(g.rsi);
        const uint32_t offset = static_cast<uint32_t>(g.rbx);
        const uint32_t count = static_cast<uint32_t>(g.rcx);
        LinearBlock* const b = find_linear(handle);
        if (!b) return kBadHandle;
        const uint32_t first = offset / kDpmiPage;
        if (first > b->attrs.size() || count > b->attrs.size() - first) return kBadLinear;
        const uint32_t buf = address(g.es.selector, reach(g.rdx));
        if (count && !_vm.at(buf, uint64_t{count} * 2u)) return kBadAddress;
        if (!is_set) {
            for (uint32_t i = 0; i < count; ++i) _vm.put(buf + i * 2u, b->attrs[first + i]);
            return 0;
        }
        for (uint32_t i = 0; i < count; ++i) {
            const uint16_t req = _vm.get<uint16_t>(buf + i * 2u);
            const uint16_t type = req & 0x0007u;
            if (type != 0 && type != 1 && type != 3) {
                g.rcx = i;
                return kBadValue;
            }
            uint16_t cur = b->attrs[first + i];
            if (type != 3) cur = static_cast<uint16_t>((cur & ~0x0007u) | type);
            cur = static_cast<uint16_t>((cur & ~0x0008u) | (req & 0x0008u));
            if (req & 0x0010u) cur = static_cast<uint16_t>((cur & ~0x0070u) | (req & 0x0070u));
            b->attrs[first + i] = cur;
        }
        return 0;
    }
    case 0x0800: { // Physical Address Mapping (e.g. VBE LFB)
        const uint32_t phys = pair(g.rbx, g.rcx);
        const uint32_t size = pair(g.rsi, g.rdi);
        if (!size || phys < 0x100000u || uint64_t{phys} + size > 0x100000000ull) return kBadValue;
        if (_phys_maps.size() >= kMaxPhysMaps) return kNoMemoryLeft;
        _phys_maps.push_back({phys, size});
        set_pair(g.rbx, g.rcx, phys); // linear addresses are identity-mapped to physical ones
        return 0;
    }
    case 0x0801: { // DPMI 1.0 Free Physical Address Mapping
        const uint32_t lin = pair(g.rbx, g.rcx);
        for (size_t i = 0; i < _phys_maps.size(); ++i) {
            if (_phys_maps[i].base == lin) {
                _phys_maps[i] = _phys_maps.back();
                _phys_maps.pop_back();
                return 0;
            }
        }
        return kBadLinear;
    }
    default: return kUnsupported;
    }
}

// Functions 01xxh
uint16_t Dpmi::dos_memory(abi::x86::VmRegs& g) {
    auto low = [](uint64_t& r, uint32_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); };
    const uint32_t paragraphs = g.rbx & 0xFFFFu, bytes = paragraphs * 16u;
    uint16_t largest = 0;
    if ((g.rax & 0xFFu) == 0) {
        const uint16_t segment = _dos.allocate(paragraphs, _dos.psp(), largest);
        if (!segment) return low(g.rbx, largest), uint16_t{8};
        const uint32_t n = bytes ? ((bytes + 0xFFFFu) >> 16) : 1u;
        const uint16_t s = allocate_selectors(n);
        if (!s) return _dos.release(segment), uint16_t{0x8011};
        for (uint32_t i = 0; i < n; ++i) { // one for each 64 KiB, and the first for all
            const uint32_t left = bytes > (i << 16) ? bytes - (i << 16) : 0u;
            const uint32_t limit = left ? (i && left > 0x10000u ? 0x10000u : left) - 1u : 0u;
            _table[(s >> 3) + i] = make((static_cast<uint32_t>(segment) << 4) + (i << 16), limit, hw::kSegData16);
            update(s + i * 8u);
        }
        low(g.rax, segment), low(g.rdx, s);
        return 0;
    }
    const uint64_t* d = descriptor(static_cast<uint32_t>(g.rdx));
    if (!d || protected_selector(static_cast<uint32_t>(g.rdx))) return 9;
    const uint32_t raw_base = base(*d);
    if (raw_base >= 0x100000u || (raw_base & 0xFu) != 0u) return 9;
    const uint16_t segment = static_cast<uint16_t>(raw_base >> 4);
    const auto mcb_selectors = [&]() -> uint32_t {
        if (segment > 0u) {
            const Mcb m = _vm.get<Mcb>(linear(static_cast<uint16_t>(segment - 1u), 0));
            if (m.type == 'M' || m.type == 'Z') {
                const uint32_t mbytes = uint32_t{m.size} * 16u;
                return mbytes ? ((mbytes + 0xFFFFu) >> 16) : 1u;
            }
        }
        return 1u;
    };
    if ((g.rax & 0xFFu) == 1) {
        const uint32_t first_idx = static_cast<uint32_t>(g.rdx & 0xFFFFu) >> 3;
        const uint32_t max_sel = mcb_selectors();
        uint32_t count = 0;
        for (uint32_t i = first_idx, at = raw_base;
             count < max_sel && i < _table.size() && _used[i] == 1 && !protected_selector((i << 3) | 7u) && base(_table[i]) == at; ++i, at += 0x10000u, ++count) {
            const uint16_t sel = static_cast<uint16_t>((i << 3) | 7u);
            if ((g.cs.selector ^ sel) < 4u || (g.ss.selector ^ sel) < 4u) return 0x8022;
        }
        if (const uint16_t error = _dos.release(segment)) return error;
        for (uint32_t k = 0; k < count; ++k) {
            const uint32_t i = first_idx + k;
            const uint16_t sel = static_cast<uint16_t>((i << 3) | 7u);
            _table[i] = 0, _used[i] = 0;
            update(i << 3);
            for (abi::x86::VmSeg* s : {&g.ds, &g.es, &g.fs, &g.gs})
                if ((s->selector ^ sel) < 4u) *s = {};
        }
        return 0;
    }
    if ((g.rax & 0xFFu) == 2) {
        const uint32_t first = static_cast<uint32_t>(g.rdx & 0xFFFFu) >> 3;
        const uint32_t max_sel = mcb_selectors();
        uint32_t old_n = 0;
        for (uint32_t i = first, at = base(*d);
             old_n < max_sel && i < _table.size() && _used[i] == 1 && !protected_selector((i << 3) | 7u) && base(_table[i]) == at; ++i, at += 0x10000u)
            ++old_n;
        const uint32_t need_n = bytes ? ((bytes + 0xFFFFu) >> 16) : 1u;
        if (need_n > old_n) return low(g.rbx, old_n >= 16u ? 0xFFFFu : old_n * 0x1000u), uint16_t{8}; // needs more selectors behind this one
        for (uint32_t i = first + need_n; i < first + old_n; ++i) {
            const uint16_t sel = static_cast<uint16_t>((i << 3) | 7u);
            if ((g.cs.selector ^ sel) < 4u || (g.ss.selector ^ sel) < 4u) return kBadSelector;
        }
        if (const uint16_t error = _dos.resize(segment, paragraphs, largest)) return low(g.rbx, largest), error;
        for (uint32_t i = 0; i < need_n; ++i) {
            const uint32_t left = bytes > (i << 16) ? bytes - (i << 16) : 0u;
            const uint32_t limit = left ? (i && left > 0x10000u ? 0x10000u : left) - 1u : 0u;
            set_limit(_table[first + i], limit);
            update((first + i) << 3);
        }
        for (uint32_t i = first + need_n; i < first + old_n; ++i) {
            const uint16_t sel = static_cast<uint16_t>((i << 3) | 7u);
            _table[i] = 0, _used[i] = 0;
            update(i << 3);
            for (abi::x86::VmSeg* s : {&g.ds, &g.es, &g.fs, &g.gs})
                if ((s->selector ^ sel) < 4u) *s = {};
        }
        return 0;
    }
    return kUnsupported;
}

} // namespace vrtl
