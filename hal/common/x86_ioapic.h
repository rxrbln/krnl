// I/O APICs: interrupt lines with the trigger mode, polarity and vector of each
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "acpi.h"
#include "x86_msi.h"
#include "../../kern/spinlock.h"

namespace hal::x86 {

// Interrupt numbers below 16 are ISA interrupts, which the MADT may move to other lines, higher ones are the line.
// All go to the boot CPU: the ISA interrupts by fixed vectors, the others by one that they get when first opened.
class IoApic {
public:
    // Masks all lines except that of the timer, interrupt 0. map(address) returns the registers of an I/O APIC or
    // null, alloc(bytes) zeroed memory.
    template <typename Map, typename Alloc>
    bool init(const AcpiInfo& acpi, uint32_t apic_id, MsiVectors& vectors, Map map, Alloc alloc) {
        if (apic_id > 0xFFu) return false; // a destination has 8 bits
        acpi_ = &acpi;
        vectors_ = &vectors;
        auto each = [&](auto use) {
            acpi_each_ioapic(acpi, [&](uint32_t pa, uint32_t first) {
                volatile uint32_t* regs = map(pa);
                if (!regs || first > 0xFFFFu) return;
                regs[0] = kVersion;
                if (const uint32_t v = regs[4]; v != ~0u) use(Chip{regs, nullptr, first, ((v >> 16) & 0xFFu) + 1u});
            });
        };
        uint32_t chips = 0, lines = 0, end = 0;
        each([&](const Chip& c) {
            ++chips;
            lines += c.lines;
            if (end < c.first + c.lines) end = c.first + c.lines;
        });
        void* mem = chips ? alloc(chips * sizeof(Chip) + lines * sizeof(uint32_t)) : nullptr;
        if (!mem) return false;
        chips_ = static_cast<Chip*>(mem);
        auto* low = reinterpret_cast<uint32_t*>(chips_ + chips);
        each([&](Chip c) {
            c.low = low;
            low += c.lines;
            for (uint32_t i = 0; i < c.lines; ++i) {
                c.low[i] = kMasked | ioapic_line_mode(acpi, 16);
                write(c, kTable + i * 2u, c.low[i]);
                write(c, kTable + i * 2u + 1u, apic_id << 24);
            }
            chips_[count_++] = c;
        });
        for (uint32_t irq = 16; irq--;) // a moved ISA interrupt has priority on its line
            (void)set(irq, ~0u, (irq ? kMasked | ioapic_line_mode(acpi, irq) : 0u) | (kIsaFirstVector + irq));
        if (g_msi_first_irq < end) g_msi_first_irq = end;
        return true;
    }

    bool active() const { return count_ != 0; }
    uint32_t count() const { return count_; }
    uint32_t lines() const {
        uint32_t n = 0;
        for (uint32_t i = 0; i < count_; ++i) n += chips_[i].lines;
        return n;
    }

    // Kernel lock held, as for the vectors of MSI
    bool open(uint32_t irq) {
        uint32_t i = 0, vector = 0;
        const Chip* c = find(irq, i);
        if (!c) return false;
        if (!(c->low[i] & 0xFFu)) {
            vector = vectors_->take(kMsiFirstVector);
            if (!vector) return false;
            irq_at_[vector - kMsiFirstVector] = irq;
        }
        return set(irq, kMasked, vector);
    }
    void mask(uint32_t irq) { (void)set(irq, 0, kMasked); }

    // The interrupt number behind a vector of the boot CPU, 0 for those of MSI.
    uint32_t irq_at(uint64_t vector) const { return is_msi_vector(vector) ? irq_at_[vector - kMsiFirstVector] : 0; }

    // The interrupt number of a line, 0 when it is out of reach or the timer's.
    uint32_t irq_of(uint32_t line) const {
        uint32_t i = 0;
        if (line == line_of(0)) return 0;
        for (uint32_t irq = 1; irq < 16; ++irq) if (line_of(irq) == line) return find(irq, i) ? irq : 0;
        return line >= 16 && find(line, i) ? line : 0;
    }

    // Leaves lines alone that the MADT describes.
    void set_mode(uint32_t irq, bool level, bool low) {
        if (irq < 16 && acpi_->iso_flags[irq]) return;
        (void)set(irq, kLevel | kLow, (level ? kLevel : 0u) | (low ? kLow : 0u));
    }

    // Rewrites every cached redirection entry after hardware reset (e.g. ACPI S3 resume).
    void restore(uint32_t apic_id) {
        kern::SpinLockGuard guard(lock_);
        for (uint32_t ci = 0; ci < count_; ++ci) {
            const Chip& c = chips_[ci];
            for (uint32_t i = 0; i < c.lines; ++i) {
                write(c, kTable + i * 2u + 1u, apic_id << 24);
                write(c, kTable + i * 2u, c.low[i]);
            }
        }
    }

private:
    static constexpr uint32_t kVersion = 1, kTable = 0x10, kLow = 1u << 13, kLevel = 1u << 15, kMasked = 1u << 16;

    struct Chip {
        volatile uint32_t* regs;
        uint32_t* low; // low half of the redirection entries
        uint32_t first, lines;
    };

    uint32_t line_of(uint32_t irq) const { return irq < 16 ? acpi_->iso_gsi[irq] : irq; }

    const Chip* find(uint32_t irq, uint32_t& index) const {
        const uint32_t line = line_of(irq);
        for (uint32_t i = 0; i < count_; ++i) {
            index = line - chips_[i].first;
            if (index < chips_[i].lines) return &chips_[i];
        }
        return nullptr;
    }

    static void write(const Chip& c, uint32_t reg, uint32_t v) {
        c.regs[0] = reg;
        c.regs[4] = v;
    }

    bool set(uint32_t irq, uint32_t clear, uint32_t bits) {
        uint32_t i = 0;
        const Chip* c = find(irq, i);
        if (!c) return false;
        kern::SpinLockGuard guard(lock_); // a register takes two accesses, and interrupts arrive outside the kernel lock
        c->low[i] = (c->low[i] & ~clear) | bits;
        write(*c, kTable + i * 2u, c->low[i]);
        return true;
    }

    Chip* chips_ = nullptr;
    uint32_t count_ = 0;
    const AcpiInfo* acpi_ = nullptr;
    MsiVectors* vectors_ = nullptr;
    uint32_t irq_at_[kMsiPerCpu]{};
    kern::SpinLock lock_;
};

} // namespace hal::x86
