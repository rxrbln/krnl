// vrtl: DOS: the chain of memory blocks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

namespace vrtl {

void Dos::merge_free() {
    uint16_t at = kFirstBlock;
    for (uint32_t steps = 0; steps < 0x10000u; ++steps) {
        Mcb m = _vm.get<Mcb>(linear(at, 0));
        if (m.type == 'Z') return;
        const uint32_t next32 = uint32_t{at} + m.size + 1u;
        if (next32 > kMemoryTop || next32 <= at) return;
        const uint16_t next = static_cast<uint16_t>(next32);
        const Mcb n = _vm.get<Mcb>(linear(next, 0));
        if (m.type != 'M' || (n.type != 'M' && n.type != 'Z')) return; // a program wrote over them
        if (m.owner || n.owner) {
            at = next;
            continue;
        }
        const uint32_t combined = uint32_t{m.size} + n.size + 1u;
        if (combined > 0xFFFFu || uint32_t{at} + combined + 1u > kMemoryTop) return;
        m.type = n.type, m.size = static_cast<uint16_t>(combined);
        _vm.put(linear(at, 0), m);
    }
}

// Returns the segment, or 0 and the size of the largest free block.
uint16_t Dos::allocate(uint32_t paragraphs, uint16_t owner, uint16_t& largest) {
    merge_free();
    uint16_t best = 0;
    largest = 0;
    uint16_t at = kFirstBlock;
    for (uint32_t steps = 0; steps < 0x10000u; ++steps) {
        const Mcb m = _vm.get<Mcb>(linear(at, 0));
        if (m.type != 'M' && m.type != 'Z') return 0;
        if (!m.owner) {
            if (m.size > largest) largest = m.size;
            const uint16_t kept = best ? uint16_t{_vm.get<Mcb>(linear(best, 0)).size} : uint16_t{0};
            const uint8_t fit = _strategy & 3u; // first, best, last
            if (m.size >= paragraphs && (!best || (fit == 1 && m.size < kept) || fit == 2)) best = at;
        }
        if (m.type == 'Z') break;
        const uint32_t next32 = uint32_t{at} + m.size + 1u;
        if (next32 > kMemoryTop || next32 <= at) break;
        at = static_cast<uint16_t>(next32);
    }
    if (!best) return 0;
    Mcb m = _vm.get<Mcb>(linear(best, 0));
    if (m.size > paragraphs) {
        const uint16_t rest = static_cast<uint16_t>(m.size - paragraphs - 1u);
        if ((_strategy & 3u) == 2) { // from the end
            _vm.put(linear(best, 0), Mcb{'M', 0, rest, {}, {}});
            best = static_cast<uint16_t>(best + rest + 1u);
        } else {
            _vm.put(linear(static_cast<uint16_t>(best + paragraphs + 1u), 0), Mcb{m.type, 0, rest, {}, {}});
            m.type = 'M';
        }
        m.size = static_cast<uint16_t>(paragraphs);
    }
    const uint16_t segment = static_cast<uint16_t>(best + 1u);
    m.owner = owner ? owner : segment;
    _vm.put(linear(best, 0), m);
    return segment;
}

uint16_t Dos::release(uint16_t segment) {
    if (segment <= kFirstBlock || segment >= kMemoryTop) return kBadBlock;
    Mcb m = _vm.get<Mcb>(linear(static_cast<uint16_t>(segment - 1u), 0));
    if (m.type != 'M' && m.type != 'Z') return kBadBlock;
    m.owner = 0;
    _vm.put(linear(static_cast<uint16_t>(segment - 1u), 0), m);
    return kOk;
}

uint16_t Dos::resize(uint16_t segment, uint32_t paragraphs, uint16_t& largest) {
    if (segment <= kFirstBlock || segment >= kMemoryTop) return kBadBlock;
    const uint16_t at = static_cast<uint16_t>(segment - 1u);
    merge_free();
    Mcb m = _vm.get<Mcb>(linear(at, 0));
    if (m.type != 'M' && m.type != 'Z') return kBadBlock;
    if (m.type == 'M') {
        const uint32_t next32 = uint32_t{segment} + m.size;
        if (next32 < kMemoryTop && next32 > at) {
            const Mcb n = _vm.get<Mcb>(linear(static_cast<uint16_t>(next32), 0));
            const uint32_t combined = uint32_t{m.size} + n.size + 1u;
            if ((n.type == 'M' || n.type == 'Z') && !n.owner && paragraphs > m.size && combined <= 0xFFFFu && uint32_t{at} + combined + 1u <= kMemoryTop)
                m.type = n.type, m.size = static_cast<uint16_t>(combined);
        }
    }
    largest = m.size;
    if (paragraphs > m.size) return kNoMemory;
    if (paragraphs < m.size) {
        _vm.put(linear(static_cast<uint16_t>(segment + paragraphs), 0), Mcb{m.type, 0, static_cast<uint16_t>(m.size - paragraphs - 1u), {}, {}});
        m.type = 'M', m.size = static_cast<uint16_t>(paragraphs);
    }
    _vm.put(linear(at, 0), m);
    return kOk;
}

} // namespace vrtl
