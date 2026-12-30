// Shared MMIO and x86/PCI Port I/O helpers for userspace device drivers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "abi/ring.h"
#include "common/ring_client.h"

#include <stddef.h>
#include <stdint.h>

namespace usr {

// Bounds-optional volatile MMIO register accessor over a mapped BAR or SoC region.
struct Mmio {
    volatile uint8_t* base = nullptr;
    size_t            size = 0;

    constexpr Mmio() = default;
    constexpr Mmio(uintptr_t va, size_t bytes = 0)
        : base(reinterpret_cast<volatile uint8_t*>(va)), size(bytes) {}
    constexpr Mmio(volatile void* p, size_t bytes = 0)
        : base(static_cast<volatile uint8_t*>(p)), size(bytes) {}

    explicit operator bool() const { return base != nullptr; }

    uint8_t rd8(size_t off) const {
        return *reinterpret_cast<volatile uint8_t*>(base + off);
    }
    uint16_t rd16(size_t off) const {
        return *reinterpret_cast<volatile uint16_t*>(base + off);
    }
    uint32_t rd32(size_t off) const {
        return *reinterpret_cast<volatile uint32_t*>(base + off);
    }
    uint64_t rd64(size_t off) const {
        const uint32_t lo = rd32(off);
        const uint32_t hi = rd32(off + 4u);
        return static_cast<uint64_t>(lo) | (static_cast<uint64_t>(hi) << 32);
    }
    void wr8(size_t off, uint8_t v) const {
        *reinterpret_cast<volatile uint8_t*>(base + off) = v;
    }
    void wr16(size_t off, uint16_t v) const {
        *reinterpret_cast<volatile uint16_t*>(base + off) = v;
    }
    void wr32(size_t off, uint32_t v) const {
        *reinterpret_cast<volatile uint32_t*>(base + off) = v;
    }
    void wr64(size_t off, uint64_t v) const {
        wr32(off, static_cast<uint32_t>(v));
        wr32(off + 4u, static_cast<uint32_t>(v >> 32));
    }
    void barrier() const { __sync_synchronize(); }
};

// Syscall-backed I/O port accessor (works across x86, x86_64, and PCI PIO bridges).
struct PortIo {
    abi::IoRing* ring = nullptr;
    uint32_t     base = 0;

    constexpr PortIo() = default;
    constexpr PortIo(abi::IoRing& r, uint32_t io_base) : ring(&r), base(io_base) {}

    uint8_t in8(uint32_t off) const {
        const int32_t v = ring_call(*ring, make_sqe(abi::OpCode::kPortIo, base + off, 0, 1u, 0, 70));
        return static_cast<uint8_t>(v & 0xFF);
    }
    uint16_t in16(uint32_t off) const {
        const int32_t v = ring_call(*ring, make_sqe(abi::OpCode::kPortIo, base + off, 0, 2u, 0, 70));
        return static_cast<uint16_t>(v & 0xFFFF);
    }
    uint32_t in32(uint32_t off) const {
        return static_cast<uint32_t>(ring_call(*ring, make_sqe(abi::OpCode::kPortIo, base + off, 0, 4u, 0, 70)));
    }
    void out8(uint32_t off, uint8_t v) const {
        (void)ring_call(*ring, make_sqe(abi::OpCode::kPortIo, base + off, v, 1u, 1u, 71));
    }
    void out16(uint32_t off, uint16_t v) const {
        (void)ring_call(*ring, make_sqe(abi::OpCode::kPortIo, base + off, v, 2u, 1u, 71));
    }
    void out32(uint32_t off, uint32_t v) const {
        (void)ring_call(*ring, make_sqe(abi::OpCode::kPortIo, base + off, v, 4u, 1u, 71));
    }
};

} // namespace usr
