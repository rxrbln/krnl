// ARM Generic Interrupt Controller driver: GICv2 (up to 8 CPUs) and GICv3 (affinity routing)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hal::arm {

// Per-CPU interrupt controller state, filled on the CPU itself.
struct GicCpu {
    uint64_t  affinity; // MPIDR affinity fields
    uintptr_t redist;   // GICv3 redistributor frame
    uint8_t   v2_mask;  // GICv2 CPU interface bit
};

class Gic {
public:
    static constexpr uint32_t kMaxV2Cpus = 8;
    static constexpr uint32_t kSpurious = 1020; // first special INTID
    static constexpr size_t kMaxRedistRegions = 8;

    void set_v2(uintptr_t dist, uintptr_t cpu_if) {
        v3_ = false;
        dist_ = dist;
        cpu_if_ = cpu_if;
    }
    void set_v3(uintptr_t dist) {
        v3_ = true;
        dist_ = dist;
        redist_count_ = 0;
    }
    bool add_redist_region(uintptr_t base, uint64_t size) {
        if (redist_count_ == kMaxRedistRegions) return false;
        redist_[redist_count_++] = {base, size};
        return true;
    }
    bool v3() const { return v3_; }
    uint32_t lines() const { return lines_; } // interrupts the distributor has

    void init_distributor(const GicCpu& boot) {
        const uint32_t words = (r32(dist_ + kDTyper) & 0x1Fu) + 1u;
        lines_ = words * 32u < kSpurious ? words * 32u : kSpurious;
        if (!v3_) {
            w32(dist_ + kDCtlr, 1);
            return;
        }
#ifdef __aarch64__
        w32(dist_ + kDCtlr, 0);
        wait_rwp();
        for (uint32_t i = 1; i < words; ++i) {
            w32(dist_ + kDIcenabler + i * 4u, ~0u);
            w32(dist_ + kDIgroupr + i * 4u, ~0u); // non-secure group 1
        }
        wait_rwp();
        w32(dist_ + kDCtlr, 0x13u); // affinity routing, group 1
        wait_rwp();
        for (uint32_t irq = 32; irq < words * 32u && irq < kSpurious; ++irq) w64(dist_ + kDIrouter + irq * 8u, boot.affinity);
#else
        (void)boot;
#endif
    }

    // Enables the CPU interface of the calling CPU and its private interrupts in ppi_sgi_mask.
    bool init_cpu(GicCpu& c, uint32_t ppi_sgi_mask) {
#ifdef __aarch64__
        uint64_t mpidr;
        asm volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
        c.affinity = mpidr & 0xFF00FFFFFFULL;
#else
        uint32_t mpidr = 0;
        asm volatile("mrc p15, 0, %0, c0, c0, 5" : "=r"(mpidr));
        c.affinity = mpidr & 0x00FFFFFFu;
#endif
        if (!v3_) {
            c.v2_mask = static_cast<uint8_t>(r32(dist_ + kDItargetsr) & 0xFFu);
            if (c.v2_mask == 0) c.v2_mask = 1; // uniprocessor GIC: target registers read as zero
            w32(dist_ + kDIsenabler, ppi_sgi_mask);
            w32(cpu_if_ + kCPmr, 0xFF);
            w32(cpu_if_ + kCCtlr, 1);
            return true;
        }
#ifdef __aarch64__
        c.redist = find_redist(c.affinity);
        if (c.redist == 0) return false;
        w32(c.redist + kRWaker, r32(c.redist + kRWaker) & ~2u);
        while ((r32(c.redist + kRWaker) & 4u) != 0) asm volatile("yield");
        const uintptr_t sgi = c.redist + kSgiFrame;
        w32(sgi + kDIgroupr, ~0u);
        for (uint32_t i = 0; i < 32; i += 4) w32(sgi + kDIpriorityr + i, 0x80808080u);
        w32(sgi + kDIsenabler, ppi_sgi_mask);
        uint64_t sre;
        asm volatile("mrs %0, s3_0_c12_c12_5" : "=r"(sre)); // ICC_SRE_EL1
        asm volatile("msr s3_0_c12_c12_5, %0; isb" : : "r"(sre | 1u));
        asm volatile("msr s3_0_c4_c6_0, %0" : : "r"(uint64_t{0xFF}));  // ICC_PMR_EL1
        asm volatile("msr s3_0_c12_c12_3, xzr");                       // ICC_BPR1_EL1
        asm volatile("msr s3_0_c12_c12_4, xzr");                       // ICC_CTLR_EL1: EOI also deactivates
        asm volatile("msr s3_0_c12_c12_7, %0; isb" : : "r"(uint64_t{1})); // ICC_IGRPEN1_EL1
        return true;
#else
        return false;
#endif
    }

    // Routes a shared interrupt to the boot CPU and enables it.
    void enable(uint32_t irq, const GicCpu& target) const {
        if (irq >= 32) {
            if (!v3_) w8(dist_ + kDItargetsr + irq, target.v2_mask);
            w8(dist_ + kDIpriorityr + irq, 0x80);
        }
        w32(bank(irq, target) + kDIsenabler + (irq / 32) * 4u, 1u << (irq % 32));
    }
    // A shared interrupt that comes as a pulse; only while it is off
    void set_edge(uint32_t irq) const {
        const uintptr_t reg = dist_ + 0xC00u + irq / 16u * 4u; // GICD_ICFGR
        w32(reg, r32(reg) | 2u << irq % 16u * 2u);
    }
    void mask(uint32_t irq, const GicCpu& self) const {
        w32(bank(irq, self) + kDIcenabler + (irq / 32) * 4u, 1u << (irq % 32));
    }

    uint32_t ack() const {
#ifdef __aarch64__
        if (v3_) {
            uint64_t iar;
            asm volatile("mrs %0, s3_0_c12_c12_0; dsb sy" : "=r"(iar)); // ICC_IAR1_EL1
            return static_cast<uint32_t>(iar);
        }
#endif
        return r32(cpu_if_ + kCIar);
    }
    uint32_t irq_id(uint32_t iar) const { return v3_ ? iar & 0xFFFFFFu : iar & 0x3FFu; }
    void eoi(uint32_t iar) const {
#ifdef __aarch64__
        if (v3_) {
            asm volatile("msr s3_0_c12_c12_1, %0; isb" : : "r"(static_cast<uint64_t>(iar))); // ICC_EOIR1_EL1
            return;
        }
#endif
        w32(cpu_if_ + kCEoir, iar);
    }

    void send_sgi(const GicCpu& target, uint32_t sgi) const {
#ifdef __aarch64__
        asm volatile("dsb ishst" ::: "memory");
        if (v3_) {
            const uint64_t a = target.affinity, aff0 = a & 0xFFu;
            const uint64_t v = (((a >> 32) & 0xFFu) << 48) | ((aff0 >> 4) << 44) | (((a >> 16) & 0xFFu) << 32) |
                               (static_cast<uint64_t>(sgi) << 24) | (((a >> 8) & 0xFFu) << 16) | (1ULL << (aff0 & 0xFu));
            asm volatile("msr s3_0_c12_c11_5, %0; isb" : : "r"(v)); // ICC_SGI1R_EL1
            return;
        }
#else
        uint32_t zero = 0;
        asm volatile("mcr p15, 0, %0, c7, c10, 4" : : "r"(zero) : "memory");
#endif
        w32(dist_ + kDSgir, (static_cast<uint32_t>(target.v2_mask) << 16) | sgi);
    }

private:
    enum : uintptr_t {
        kDCtlr = 0x000, kDTyper = 0x004, kDIgroupr = 0x080, kDIsenabler = 0x100, kDIcenabler = 0x180,
        kDIpriorityr = 0x400, kDItargetsr = 0x800, kDSgir = 0xF00, kDIrouter = 0x6000,
        kCCtlr = 0x000, kCPmr = 0x004, kCIar = 0x00C, kCEoir = 0x010,
        kRTyper = 0x008, kRWaker = 0x014, kSgiFrame = 0x10000,
    };
    uint32_t lines_ = 0;
    struct Region {
        uintptr_t base;
        uint64_t size;
    };

    static uint32_t r32(uintptr_t a) { return *reinterpret_cast<volatile uint32_t*>(a); }
    static void w32(uintptr_t a, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(a) = v; }
    static void w8(uintptr_t a, uint8_t v) { *reinterpret_cast<volatile uint8_t*>(a) = v; }
#ifdef __aarch64__
    static void w64(uintptr_t a, uint64_t v) { *reinterpret_cast<volatile uint64_t*>(a) = v; }
    void wait_rwp() const { while ((r32(dist_ + kDCtlr) & (1u << 31)) != 0) asm volatile("yield"); }
#endif

    // Private interrupts are banked: in the distributor on GICv2, in the redistributor on GICv3.
    uintptr_t bank(uint32_t irq, const GicCpu& c) const { return v3_ && irq < 32 ? c.redist + kSgiFrame : dist_; }

#ifdef __aarch64__
    uintptr_t find_redist(uint64_t affinity) const {
        const uint32_t want = static_cast<uint32_t>(affinity & 0xFFFFFFu) | static_cast<uint32_t>((affinity >> 32) << 24);
        for (size_t i = 0; i < redist_count_; ++i) {
            for (uint64_t off = 0; off < redist_[i].size;) {
                const uintptr_t frame = redist_[i].base + static_cast<uintptr_t>(off);
                const uint64_t typer = *reinterpret_cast<volatile uint64_t*>(frame + kRTyper);
                if (static_cast<uint32_t>(typer >> 32) == want) return frame;
                if ((typer & (1u << 4)) != 0) break;              // last frame of the region
                off += (typer & (1u << 1)) != 0 ? 0x40000u : 0x20000u; // two more frames with virtual LPIs
            }
        }
        return 0;
    }
#endif

    bool v3_ = false;
    uintptr_t dist_ = 0, cpu_if_ = 0;
    Region redist_[kMaxRedistRegions]{};
    size_t redist_count_ = 0;
};

} // namespace hal::arm
