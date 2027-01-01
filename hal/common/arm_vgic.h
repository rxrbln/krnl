// The interrupt controller of AArch64 guests: distributor and redistributors of a GICv2 or GICv3 in software, their
// CPU interface by the list registers of the host's GIC (IHI 0048B chapter 5, IHI 0069 "Virtual interrupt handling")
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../../kern/spinlock.h"
#include "abi/vm.h"
#include "hw/arm_gic.h"

namespace hal::arm {

// The registers of a virtual CPU interface. On a GICv3 they are those of EL2 and the stub switches them (count is
// not 0, KRNL_EL2_GIC_*); on a GICv2 the kernel copies them from and to GICH_*.
struct VgicRegs {
    uint64_t count = 0, active_regs = 0; // list registers, and ICH_AP0R<n>_EL2 as well as ICH_AP1R<n>_EL2
    uint64_t hcr = 0, vmcr = 0;
    uint64_t active0[hw::gic::kMaxActivePriorityRegs]{}, active1[hw::gic::kMaxActivePriorityRegs]{};
    uint64_t lr[hw::gic::kMaxListRegs]{};
};

// What the host's GIC has for guests
struct VgicHost {
    uint32_t version = 0;                // of the host's GIC and so of a guest's; 0: no controller for guests
    uint32_t list_regs = 0, active_regs = 0;
    uint8_t priority_mask = 0;           // the bits of a priority that the virtual CPU interface has
    uintptr_t control = 0;               // GICv2: GICH_* of the calling CPU
    uint64_t cpu_interface = 0;          // GICv2: the physical address of GICV_*
    void (*kick)(uint32_t cpu) = nullptr; // an interrupt for that CPU of the host, which ends the run of a guest
};

struct VgicIrq {
    enum : uint16_t {
        kEnabled = 1u << 0, kLevel = 1u << 1, kLatched = 1u << 2, kActive = 1u << 3, kEdge = 1u << 4, kGroup1 = 1u << 5,
        // While a list register of a vCPU in the guest has it: what a write of another CPU asks for, and that its latch is there
        kUnpend = 1u << 6, kUnact = 1u << 7, kSetActive = 1u << 8, kLatchLoaded = 1u << 9,
    };
    uint32_t route = 0; // GICv3: Aff2, Aff1 and Aff0 of GICD_IROUTER
    uint16_t owner = 0; // the vCPU + 1 that has it in a list register or active
    uint16_t flags = 0;
    uint8_t priority = 0;
    uint8_t targets = 0; // GICv2: GICD_ITARGETSR; of an SGI the CPU whose SGI is active
    uint8_t sources = 0; // GICv2, an SGI: the CPUs that sent it
    bool pending() const { return (flags & kLatched) || sources || (flags & (kLevel | kEdge)) == kLevel; }
};

struct VgicCpu {
    VgicIrq irq[hw::gic::kPrivate]{};
    VgicCpu* next = nullptr;
    VgicRegs* regs = nullptr;
    uint32_t index = 0, busy = 0; // busy: a bit for each private interrupt that is not idle
    uint32_t in_guest = 0;        // the CPU of the host + 1 from before its list registers are filled until they are read
    uint32_t loaded_count = 0;
    bool waiting = false, wake = false; // its thread is held in WFI; it is to go on
    struct {
        uint16_t id;
        uint8_t source;
    } loaded[hw::gic::kMaxListRegs]{};
};

struct Vgic {
    using Irq = VgicIrq;
    using Cpu = VgicCpu;
    static constexpr uint32_t kWord = 32, kBitRegs = 0x80, kWholeWord = ~0u;
    static constexpr uint32_t kIdBits = 10, kAffinityStep = 16; // Aff0 of a vCPU is below 16, as abi::vm_gic_affinity() has it
    static constexpr uint32_t kFastCpus = 64;

    kern::SpinLock lock;
    const VgicHost* host = nullptr;
    Cpu *cpus = nullptr, *last = nullptr; // in the order of their numbers
    Cpu* cpu_table[kFastCpus]{};
    uint32_t count = 0;
    uint32_t lines = 0; // 0: the VM has no controller
    uint32_t control = 0;
    uint32_t wakes = 0; // some vCPU has `wake`
    uint64_t distributor = 0, interfaces = 0; // GICv2: the CPU interface, GICv3: the redistributors
    Irq* shared = nullptr;
    uint32_t* shared_busy = nullptr;

    bool v3() const { return host->version == 3; }
    static size_t bytes(uint32_t lines) { return (lines - hw::gic::kPrivate) * sizeof(Irq) + lines / kWord * sizeof(uint32_t); }

    void add(Cpu& c, VgicRegs& regs) {
        kern::SpinLockGuard guard(lock);
        c.index = count++, c.regs = &regs;
        if (c.index < kFastCpus) cpu_table[c.index] = &c;
        if (lines && v3()) regs.vmcr = hw::gic::kIchVmcrFiqEn;
        for (uint32_t id = 0; id < hw::gic::kSgis; ++id) c.irq[id].flags = Irq::kEdge;
        (last ? last->next : cpus) = &c;
        last = &c;
    }

    // memory: bytes(lines) of zeros
    void create(void* memory, uint64_t distributor_at, uint64_t interfaces_at, uint32_t n) {
        kern::SpinLockGuard guard(lock);
        shared = static_cast<Irq*>(memory);
        shared_busy = reinterpret_cast<uint32_t*>(shared + (n - hw::gic::kPrivate));
        distributor = distributor_at, interfaces = interfaces_at, lines = n;
        if (v3()) // ICH_VMCR_EL2.VFIQEn is RES1 where the guest has no memory-mapped CPU interface
            for (Cpu* c = cpus; c; c = c->next) c->regs->vmcr = hw::gic::kIchVmcrFiqEn;
    }

    uint64_t redistributor_bytes() const { return static_cast<uint64_t>(count) * hw::gic::kREnd; }
    bool handles(uint64_t gpa) const {
        return lines && (gpa - distributor < (v3() ? hw::gic::kDEndV3 : hw::gic::kDEnd) || (v3() && gpa - interfaces < redistributor_bytes()));
    }

    Cpu* cpu(uint32_t index) const {
        if (__builtin_expect(index < kFastCpus, 1)) return cpu_table[index];
        for (Cpu* c = cpus; c; c = c->next)
            if (c->index == index) return c;
        return nullptr;
    }

    Irq* irq(Cpu& bank, uint32_t id) const { return id < hw::gic::kPrivate ? &bank.irq[id] : id < lines ? &shared[id - hw::gic::kPrivate] : nullptr; }

    static uint32_t route_cpu(uint32_t route) {
        const uint32_t low = route & 0xFF, mid = route >> 8 & 0xFF;
        return low < kAffinityStep && !(route >> 16) ? mid * kAffinityStep + low : ~0u;
    }

    Cpu* target(Cpu& bank, uint32_t id, const Irq& q) const {
        if (id < hw::gic::kPrivate) return &bank;
        if (v3()) return cpu(route_cpu(q.route));
        return q.targets ? cpu(static_cast<uint32_t>(__builtin_ctz(q.targets))) : nullptr;
    }

    bool forwarded(const Irq& q) const {
        return (q.flags & Irq::kEnabled) && (control & (q.flags & Irq::kGroup1 ? hw::gic::kDCtlrEnableGrp1 : hw::gic::kDCtlrEnable));
    }

    // Whether c may take it now, as far as the distributor decides
    bool offered(Cpu& c, Cpu& bank, uint32_t id, const Irq& q) const {
        return forwarded(q) && (!q.owner || q.owner == c.index + 1u) && target(bank, id, q) == &c;
    }

    void touch(Cpu& bank, uint32_t id, const Irq& q) const {
        const bool busy = (q.flags & (Irq::kLevel | Irq::kLatched | Irq::kActive)) || q.sources || q.owner;
        uint32_t& word = id < hw::gic::kPrivate ? bank.busy : shared_busy[id / kWord - 1];
        word = (word & ~(1u << id % kWord)) | static_cast<uint32_t>(busy) << id % kWord;
    }

    // t has something to look at: it leaves the guest, or its thread goes on. self does so by itself.
    void poke(Cpu& t, const Cpu* self) {
        if (&t == self) return;
        if (const uint32_t at = __atomic_load_n(&t.in_guest, __ATOMIC_SEQ_CST)) {
            host->kick(at - 1);
        } else if (t.waiting) {
            t.waiting = false, t.wake = true;
            __atomic_store_n(&wakes, 1u, __ATOMIC_SEQ_CST);
        }
    }

    // In a list register of another vCPU that is in the guest: the registers there have its state
    bool away(const Irq& q, const Cpu* self) const {
        if (!q.owner || (self && q.owner == self->index + 1u)) return false;
        const Cpu* const o = cpu(q.owner - 1u);
        return o && __atomic_load_n(&o->in_guest, __ATOMIC_SEQ_CST);
    }

    void changed(Cpu& bank, uint32_t id, const Irq& q, const Cpu* self) {
        touch(bank, id, q);
        if (Cpu* const o = q.owner ? cpu(q.owner - 1u) : nullptr; o && o != self)
            if (const uint32_t at = __atomic_load_n(&o->in_guest, __ATOMIC_SEQ_CST)) host->kick(at - 1);
        if (!q.pending() || !forwarded(q)) return;
        if (Cpu* const t = target(bank, id, q)) poke(*t, self);
    }

    // An edge is kept until it is acknowledged, a level counts as long as it is there (IHI 0048B, 1.4.2).
    void set_level(Cpu& bank, uint32_t id, bool on, const Cpu* self) {
        Irq& q = *irq(bank, id);
        if (static_cast<bool>(q.flags & Irq::kLevel) == on) return;
        q.flags ^= Irq::kLevel;
        if (on && (q.flags & Irq::kEdge)) q.flags |= Irq::kLatched;
        changed(bank, id, q, self);
    }

    void send_sgi(const Cpu& from, Cpu& to, uint32_t id) {
        Irq& q = to.irq[id];
        if (v3()) q.flags |= Irq::kLatched;
        else q.sources |= static_cast<uint8_t>(1u << from.index);
        changed(to, id, q, &from);
    }

    template <class F> void each_busy(Cpu& c, F f) {
        for (uint32_t left = c.busy; left; left &= left - 1u) {
            const uint32_t id = static_cast<uint32_t>(__builtin_ctz(left));
            f(c, id, c.irq[id]);
        }
        for (uint32_t w = 0; w < lines / kWord - 1; ++w)
            for (uint32_t left = shared_busy[w]; left; left &= left - 1u) {
                const uint32_t id = (w + 1) * kWord + static_cast<uint32_t>(__builtin_ctz(left));
                f(c, id, shared[id - hw::gic::kPrivate]);
            }
    }

    bool sgi_with_source(uint32_t id) const { return !v3() && id < hw::gic::kSgis; }

    // Fills the list registers of c: what is active there, then what is pending for it, by priority. What does not
    // fit comes when an interrupt of them ends, which the maintenance interrupt tells (IHI 0048B, 5.2.2).
    void load(Cpu& c) {
        using namespace hw::gic;
        struct Entry {
            Irq* q;
            uint16_t id;
            uint8_t source, state;
            uint32_t rank() const { return (state & kLrActive ? 0u : 1u + kIdlePriority) + q->priority; }
        } top[kMaxListRegs];
        const uint32_t room = __atomic_load_n(&host->list_regs, __ATOMIC_RELAXED);
        uint32_t n = 0;
        bool more = false;
        const auto offer = [&](const Entry& e) {
            uint32_t at = n;
            while (at && top[at - 1].rank() > e.rank()) --at;
            more = more || n == room;
            if (at == room) return;
            if (n < room) ++n;
            for (uint32_t i = n - 1; i > at; --i) top[i] = top[i - 1];
            top[at] = e;
        };
        each_busy(c, [&](Cpu& bank, uint32_t id, Irq& q) {
            const bool mine = q.owner == c.index + 1u && (q.flags & Irq::kActive), can = offered(c, bank, id, q);
            const uint16_t at = static_cast<uint16_t>(id);
            if (sgi_with_source(id)) {
                uint32_t sources = can ? q.sources : 0;
                if (mine) {
                    const uint32_t again = sources & 1u << q.targets;
                    offer({&q, at, q.targets, static_cast<uint8_t>(kLrActive | (again ? kLrPending : 0))});
                    sources &= ~again;
                }
                for (; sources; sources &= sources - 1u) offer({&q, at, static_cast<uint8_t>(__builtin_ctz(sources)), kLrPending});
                return;
            }
            // A level that is active is looked at again when it ends, not before
            const bool again = can && q.pending() && !(mine && !(q.flags & Irq::kEdge));
            if (mine || again) offer({&q, at, 0, static_cast<uint8_t>((mine ? kLrActive : 0) | (again ? kLrPending : 0))});
        });

        VgicRegs& r = *c.regs;
        for (uint32_t i = 0; i < n; ++i) {
            const Entry& e = top[i];
            Irq& q = *e.q;
            if ((e.state & kLrPending) && sgi_with_source(e.id)) q.sources &= static_cast<uint8_t>(~(1u << e.source));
            else if ((e.state & kLrPending) && (q.flags & Irq::kLatched)) q.flags = (q.flags & ~Irq::kLatched) | Irq::kLatchLoaded;
            q.owner = static_cast<uint16_t>(c.index + 1u);
            c.loaded[i].id = e.id, c.loaded[i].source = e.source;
            const bool eoi = more || !(q.flags & Irq::kEdge), group1 = q.flags & Irq::kGroup1;
            if (v3())
                r.lr[i] = e.id | (eoi ? kIchLrEoi : 0) | static_cast<uint64_t>(q.priority) << kIchLrPriorityShift | (group1 ? kIchLrGrp1 : 0) |
                          static_cast<uint64_t>(e.state) << kIchLrStateShift;
            else
                r.lr[i] = e.id | static_cast<uint32_t>(e.source) << kHLrSourceShift | (eoi ? kHLrEoi : 0) |
                          static_cast<uint32_t>(q.priority >> kHLrPriorityUnused) << kHLrPriorityShift | (group1 ? kHLrGrp1 : 0) |
                          static_cast<uint32_t>(e.state) << kHLrStateShift;
        }
        for (uint32_t i = n; i < c.loaded_count; ++i) r.lr[i] = 0;
        c.loaded_count = n;
        r.hcr = kHcrEn;
    }

    // Takes back what the list registers of c have become
    void unload(Cpu& c) {
        using namespace hw::gic;
        const VgicRegs& r = *c.regs;
        for (uint32_t i = 0; i < c.loaded_count; ++i)
            if (Irq& q = *irq(c, c.loaded[i].id); !(q.flags & Irq::kSetActive)) q.flags &= ~Irq::kActive;
        for (uint32_t i = 0; i < c.loaded_count; ++i) {
            const uint32_t id = c.loaded[i].id, source = c.loaded[i].source;
            const uint32_t state = static_cast<uint32_t>(v3() ? r.lr[i] >> kIchLrStateShift : r.lr[i] >> kHLrStateShift) & (kLrPending | kLrActive);
            Irq& q = *irq(c, id);
            if ((state & kLrPending) && !(q.flags & Irq::kUnpend)) {
                if (sgi_with_source(id)) q.sources |= static_cast<uint8_t>(1u << source);
                else if (q.flags & (Irq::kEdge | Irq::kLatchLoaded)) q.flags |= Irq::kLatched;
            }
            if ((state & kLrActive) && !(q.flags & Irq::kUnact)) {
                q.flags |= Irq::kActive;
                if (sgi_with_source(id)) q.targets = static_cast<uint8_t>(source);
            }
        }
        for (uint32_t i = 0; i < c.loaded_count; ++i) {
            Irq& q = *irq(c, c.loaded[i].id);
            q.flags &= ~(Irq::kUnpend | Irq::kUnact | Irq::kSetActive | Irq::kLatchLoaded);
            q.owner = q.flags & Irq::kActive ? static_cast<uint16_t>(c.index + 1u) : 0;
            touch(c, c.loaded[i].id, q);
        }
    }

    // An interrupt that the CPU interface of c would signal: WFI does not wait (the running priority is not looked at)
    bool signals(Cpu& c) {
        using namespace hw::gic;
        const uint64_t vmcr = c.regs->vmcr;
        const uint32_t mask = static_cast<uint32_t>(v3() ? vmcr >> kIchVmcrPmrShift & 0xFF : vmcr >> kHVmcrPmrShift << kHLrPriorityUnused & 0xFF);
        bool found = false;
        each_busy(c, [&](Cpu& bank, uint32_t id, Irq& q) {
            found = found || (offered(c, bank, id, q) && q.pending() && !(q.flags & Irq::kActive) && q.priority < mask &&
                              (vmcr & (q.flags & Irq::kGroup1 ? kHVmcrEnableGrp1 : kHVmcrEnableGrp0)));
        });
        return found;
    }

    // The number + 1 of a vCPU whose thread is to go on, 0 once there is none
    uint32_t next_wake() {
        if (!__atomic_load_n(&wakes, __ATOMIC_SEQ_CST)) return 0;
        kern::SpinLockGuard guard(lock);
        for (Cpu* c = cpus; c; c = c->next)
            if (c->wake) return c->wake = false, c->index + 1u;
        __atomic_store_n(&wakes, 0u, __ATOMIC_SEQ_CST);
        return 0;
    }

    // --- The registers ---

    static uint32_t bit_of(uint32_t kind, const Irq& q) {
        switch (kind) {
        case 0: return (q.flags & Irq::kGroup1) != 0;
        case 1: case 2: return (q.flags & Irq::kEnabled) != 0;
        case 3: case 4: return q.pending() || (q.flags & Irq::kLatchLoaded);
        default: return (q.flags & Irq::kActive) != 0;
        }
    }

    // The registers with a bit, two bits or a byte for each interrupt from `from` to below `to`; those below
    // kPrivate are the ones of bank. reg is the address of the register in a distributor.
    uint32_t array_read(Cpu& bank, uint32_t reg, uint32_t from, uint32_t to) const {
        using namespace hw::gic;
        uint32_t v = 0;
        const auto get = [&](uint32_t id) -> const Irq* { return id >= from && id < to ? irq(bank, id) : nullptr; };
        if (reg >= kDIgroupr && reg < kDIpriorityr) {
            const uint32_t kind = (reg - kDIgroupr) / kBitRegs, first = reg % kBitRegs * 8;
            for (uint32_t i = 0; i < kWord; ++i)
                if (const Irq* q = get(first + i)) v |= bit_of(kind, *q) << i;
        } else if (reg >= kDIpriorityr && reg < kDIcfgr && (reg < kDItargetsr || !v3())) {
            const bool priority = reg < kDItargetsr;
            const uint32_t first = reg - (priority ? kDIpriorityr : kDItargetsr);
            for (uint32_t i = 0; i < sizeof(v); ++i)
                if (const Irq* q = get(first + i)) v |= (priority ? q->priority : first + i < kPrivate ? 1u << bank.index : q->targets) << i * 8;
        } else if (reg >= kDIcfgr && reg < kDIgrpmodr) {
            const uint32_t first = (reg - kDIcfgr) * 4;
            for (uint32_t i = 0; i < kWord / 2; ++i)
                if (const Irq* q = get(first + i); q && (q->flags & Irq::kEdge)) v |= kDIcfgrEdge << i * 2;
        }
        return v;
    }

    // written: the bits of v that the access has
    void array_write(Cpu& bank, uint32_t reg, uint32_t v, uint32_t written, uint32_t from, uint32_t to, const Cpu* self) {
        using namespace hw::gic;
        const auto get = [&](uint32_t id) -> Irq* { return id >= from && id < to ? irq(bank, id) : nullptr; };
        if (reg >= kDIgroupr && reg < kDIpriorityr) {
            const uint32_t kind = (reg - kDIgroupr) / kBitRegs, first = reg % kBitRegs * 8;
            for (uint32_t left = kind ? v & written : written; left; left &= left - 1u) {
                const uint32_t i = static_cast<uint32_t>(__builtin_ctz(left)), id = first + i;
                Irq* const q = get(id);
                if (!q) continue;
                const bool there = away(*q, self), sgi = sgi_with_source(id); // those of the SGIs of a GICv2 are GICD_SPENDSGIR
                switch (kind) {
                case 0: q->flags = static_cast<uint16_t>((q->flags & ~Irq::kGroup1) | (v >> i & 1u ? Irq::kGroup1 : 0)); break;
                case 1: q->flags |= Irq::kEnabled; break;
                case 2: q->flags &= ~Irq::kEnabled; break;
                case 3:
                    if (!sgi) q->flags = (q->flags & ~Irq::kUnpend) | Irq::kLatched;
                    break;
                case 4:
                    if (!sgi) q->flags = static_cast<uint16_t>((q->flags & ~Irq::kLatched) | (there ? Irq::kUnpend : 0));
                    break;
                case 5:
                    q->flags = static_cast<uint16_t>((q->flags & ~Irq::kUnact) | Irq::kActive | (there ? Irq::kSetActive : 0));
                    if (!q->owner) q->owner = static_cast<uint16_t>((id < kPrivate ? bank.index : self ? self->index : 0) + 1u);
                    break;
                default:
                    if (there) q->flags |= Irq::kUnact;
                    else q->flags &= ~Irq::kActive, q->owner = 0;
                    break;
                }
                changed(bank, id, *q, self);
            }
        } else if (reg >= kDIpriorityr && reg < kDIcfgr && (reg < kDItargetsr || !v3())) {
            const bool priority = reg < kDItargetsr;
            const uint32_t first = reg - (priority ? kDIpriorityr : kDItargetsr), all = count < kWord ? (1u << count) - 1u : kWholeWord;
            for (uint32_t i = 0; i < sizeof(v); ++i) {
                Irq* const q = written >> i * 8 & 0xFF ? get(first + i) : nullptr;
                if (!q) continue;
                const uint8_t byte = static_cast<uint8_t>(v >> i * 8);
                if (priority) q->priority = byte & host->priority_mask;
                else if (first + i >= kPrivate) q->targets = static_cast<uint8_t>(byte & all);
                changed(bank, first + i, *q, self);
            }
        } else if (reg >= kDIcfgr && reg < kDIgrpmodr) { // SGIs stay edges and the private interrupts levels, as the timers are
            const uint32_t first = (reg - kDIcfgr) * 4;
            for (uint32_t i = 0; i < kWord / 2; ++i) {
                Irq* const q = first + i >= kPrivate && (written >> i * 2 & kDIcfgrEdge) ? get(first + i) : nullptr;
                if (q) q->flags = static_cast<uint16_t>((q->flags & ~Irq::kEdge) | (v >> i * 2 & kDIcfgrEdge ? Irq::kEdge : 0));
            }
        }
    }

    uint32_t distributor_read(Cpu& c, uint32_t reg) const {
        using namespace hw::gic;
        if (reg == kDCtlr) return control | (v3() ? kDCtlrAre | kDCtlrDs : 0);
        if (reg == kDTyper) return (lines / kWord - 1u) | (v3() ? (kIdBits - 1u) << kDTyperIdBitsShift | kDTyperNo1N : (count - 1u) << kDTyperCpusShift);
        if (v3()) {
            if (reg == kDPidr2V3) return kDPidr2Version3;
            // The upper half of GICD_IROUTER is Aff3, which no vCPU has
            if (reg >= kDIrouter + kPrivate * 8 && reg < kDIrouter + lines * 8) return reg & 4 ? 0 : shared[(reg - kDIrouter) / 8 - kPrivate].route;
            return array_read(c, reg, kPrivate, lines);
        }
        if (reg == kDPidr2) return kDPidr2Version2;
        if (reg >= kDCpendsgir && reg < kDSpendsgir + kSgis) {
            uint32_t v = 0;
            for (uint32_t i = 0; i < sizeof(v); ++i) v |= static_cast<uint32_t>(c.irq[(reg & 0xC) + i].sources) << i * 8;
            return v;
        }
        return array_read(c, reg, 0, lines);
    }

    void distributor_write(Cpu& c, uint32_t reg, uint32_t v, uint32_t written) {
        using namespace hw::gic;
        if (reg == kDCtlr) {
            if (!(written & (kDCtlrEnable | kDCtlrEnableGrp1))) return;
            control = v & (kDCtlrEnable | kDCtlrEnableGrp1);
            for (Cpu* t = cpus; t; t = t->next) poke(*t, &c);
        } else if (v3()) {
            if (reg >= kDIrouter + kPrivate * 8 && reg < kDIrouter + lines * 8) {
                const uint32_t id = (reg - kDIrouter) / 8;
                Irq& q = shared[id - kPrivate];
                if (reg & 4) return;
                q.route = ((q.route & ~written) | (v & written)) & kDIrouterAffinity;
                changed(c, id, q, &c);
            } else {
                array_write(c, reg, v, written, kPrivate, lines, &c);
            }
        } else if (reg == kDSgir) {
            const uint32_t filter = v >> kDSgirFilterShift & kDSgirFilter;
            const uint32_t to = filter == kDSgirToList ? v >> kDSgirTargetsShift & kDSgirTargets : filter == kDSgirToOthers ? ~(1u << c.index) : filter == kDSgirToSelf ? 1u << c.index : 0;
            for (Cpu* t = cpus; t; t = t->next)
                if (to >> t->index & 1u) send_sgi(c, *t, v & kDSgirId);
        } else if (reg >= kDCpendsgir && reg < kDSpendsgir + kSgis) {
            for (uint32_t i = 0; i < sizeof(v); ++i) {
                const uint8_t byte = static_cast<uint8_t>(v >> i * 8 & written >> i * 8);
                Irq& q = c.irq[(reg & 0xC) + i];
                q.sources = reg < kDSpendsgir ? q.sources & ~byte : q.sources | (byte & ((1u << count) - 1u));
                changed(c, (reg & 0xC) + i, q, &c);
            }
        } else {
            array_write(c, reg, v, written, 0, lines, &c);
        }
    }

    // at: from the first redistributor on, two frames for each vCPU
    uint32_t redistributor_read(uint32_t at) const {
        using namespace hw::gic;
        const uint32_t index = at / kREnd, reg = at % kREnd;
        Cpu* const bank = cpu(index);
        if (reg >= kRSgiFrame) return array_read(*bank, reg - kRSgiFrame, 0, kPrivate);
        if (reg == kRTyper) return index << kRTyperNumberShift | (index + 1 == count ? kRTyperLast : 0);
        if (reg == kRTyper + 4) return static_cast<uint32_t>(abi::vm_gic_affinity(index));
        return reg == kDPidr2V3 ? kDPidr2Version3 : 0;
    }

    void redistributor_write(Cpu& c, uint32_t at, uint32_t v, uint32_t written) {
        if (at % hw::gic::kREnd >= hw::gic::kRSgiFrame) array_write(*cpu(at / hw::gic::kREnd), at % hw::gic::kREnd - hw::gic::kRSgiFrame, v, written, 0, hw::gic::kPrivate, &c);
    }

    // A load or store of c at gpa, which handles() has. Registers are words; those with a byte for each interrupt are
    // also read and written by the byte (IHI 0048B, 4.1.4), and those of 64 bits by the half.
    uint64_t access(Cpu& c, uint64_t gpa, bool write, uint32_t bytes, uint64_t v) {
        kern::SpinLockGuard guard(lock);
        const bool redistributor = gpa - distributor >= (v3() ? hw::gic::kDEndV3 : hw::gic::kDEnd);
        const uint32_t at = static_cast<uint32_t>(gpa - (redistributor ? interfaces : distributor));
        uint64_t loaded = 0;
        for (uint32_t done = 0; done < bytes; done += sizeof(uint32_t)) {
            const uint32_t reg = (at + done) & ~3u, shift = ((at + done) & 3u) * 8, part = bytes >= sizeof(uint32_t) ? kWholeWord : (1u << bytes * 8) - 1u;
            const uint32_t word = static_cast<uint32_t>(v >> done * 8);
            if (write && redistributor) redistributor_write(c, reg, (word & part) << shift, part << shift);
            else if (write) distributor_write(c, reg, (word & part) << shift, part << shift);
            else loaded |= static_cast<uint64_t>((redistributor ? redistributor_read(reg) : distributor_read(c, reg)) >> shift & part) << done * 8;
        }
        return loaded;
    }

    // ICC_SGI1R_EL1 and ICC_SGI0R_EL1 of c: the SGIs of that group go to the vCPUs of the list, or to all others
    void send_sgis(Cpu& c, uint64_t v, bool group1) {
        using namespace hw::gic;
        kern::SpinLockGuard guard(lock);
        const uint32_t id = v >> kSgirIdShift & kDSgirId;
        const uint32_t high = static_cast<uint32_t>((v >> kSgirAff1Shift & 0xFF) | (v >> kSgirAff2Shift & 0xFF) << 8 | (v >> kSgirAff3Shift & 0xFF) << 16);
        const uint32_t first = static_cast<uint32_t>(v >> kSgirRsShift & 0xF) * kSgirTargetsPerRange;
        for (Cpu* t = cpus; t; t = t->next) {
            const uint64_t affinity = abi::vm_gic_affinity(t->index);
            const uint32_t low = affinity & 0xFF;
            const bool listed = affinity >> 8 == high && low - first < kSgirTargetsPerRange && (v >> (low - first) & 1u);
            if ((v & kSgirIrm ? t != &c : listed) && static_cast<bool>(t->irq[id].flags & Irq::kGroup1) == group1) send_sgi(c, *t, id);
        }
    }
};

} // namespace hal::arm
