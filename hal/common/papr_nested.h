// PAPR nested virtualization: guests of a pseries partition, whose state the hypervisor above keeps (H_GUEST_*)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hw/papr_nested.h"
#include "papr_hcall.h"
#include "ppc_radix_guest.h"

namespace hal::papr {

// A guest state buffer that is filled; full tells that an element found no room
struct Gsb {
    uint8_t* data;
    PhysAddr pa;
    size_t size, used = hw::papr::kGsbHeader;
    uint32_t count = 0;
    bool full = false;

    Gsb(uintptr_t ptr, PhysAddr at, size_t bytes) : data(reinterpret_cast<uint8_t*>(ptr)), pa(at), size(bytes) { abi::wr_be32(data, 0); }

    // The value of a new element, zeroed; nullptr without room
    uint8_t* add(uint16_t id, size_t bytes) {
        if (size - used < hw::papr::kGsbElementHeader + bytes) return full = true, nullptr;
        uint8_t* const e = data + used;
        abi::wr_be16(e, id);
        abi::wr_be16(e + 2, static_cast<uint16_t>(bytes));
        __builtin_memset(e + hw::papr::kGsbElementHeader, 0, bytes);
        used += hw::papr::kGsbElementHeader + bytes;
        abi::wr_be32(data, ++count);
        return e + hw::papr::kGsbElementHeader;
    }
    void put64(uint16_t id, uint64_t a, uint64_t b = 0, uint64_t c = 0, size_t values = 1) {
        uint8_t* const p = add(id, values * sizeof(uint64_t));
        const uint64_t v[] = {a, b, c};
        for (size_t i = 0; p && i < values; ++i) abi::wr_be64(p + i * sizeof(uint64_t), v[i]);
    }
};

// The registers of abi::VmRegs that are elements of the vCPU
struct Field {
    uint16_t id, count, bytes, offset;
};
#define KRNL_GSB_FIELD(id, count, bytes, member) {id, count, bytes, __builtin_offsetof(abi::VmRegs, member)}
constexpr Field kFields[] = {
    KRNL_GSB_FIELD(hw::papr::kGsbGpr0, 32, 8, gpr),    KRNL_GSB_FIELD(hw::papr::kGsbNia, 1, 8, nia),
    KRNL_GSB_FIELD(hw::papr::kGsbMsr, 1, 8, msr),      KRNL_GSB_FIELD(hw::papr::kGsbLr, 1, 8, lr),
    KRNL_GSB_FIELD(hw::papr::kGsbCtr, 1, 8, ctr),      KRNL_GSB_FIELD(hw::papr::kGsbXer, 1, 8, xer),
    KRNL_GSB_FIELD(hw::papr::kGsbCr, 1, 4, cr),        KRNL_GSB_FIELD(hw::papr::kGsbSrr0, 1, 8, srr0),
    KRNL_GSB_FIELD(hw::papr::kGsbSrr1, 1, 8, srr1),    KRNL_GSB_FIELD(hw::papr::kGsbSprg0, 4, 8, sprg),
    KRNL_GSB_FIELD(hw::papr::kGsbDar, 1, 8, dar),      KRNL_GSB_FIELD(hw::papr::kGsbDsisr, 1, 4, dsisr),
    KRNL_GSB_FIELD(hw::papr::kGsbPidr, 1, 4, pidr),    KRNL_GSB_FIELD(hw::papr::kGsbAmr, 1, 8, amr),
    KRNL_GSB_FIELD(hw::papr::kGsbIamr, 1, 8, iamr),    KRNL_GSB_FIELD(hw::papr::kGsbUamor, 1, 8, uamor),
    KRNL_GSB_FIELD(hw::papr::kGsbFscr, 1, 8, fscr),    KRNL_GSB_FIELD(hw::papr::kGsbDscr, 1, 8, dscr),
    KRNL_GSB_FIELD(hw::papr::kGsbTar, 1, 8, tar),      KRNL_GSB_FIELD(hw::papr::kGsbVrsave, 1, 4, vrsave),
    KRNL_GSB_FIELD(hw::papr::kGsbLpcr, 1, 8, lpcr),    KRNL_GSB_FIELD(hw::papr::kGsbDecExpiry, 1, 8, dec_expiry),
    KRNL_GSB_FIELD(hw::papr::kGsbFpscr, 1, 8, fpscr),  KRNL_GSB_FIELD(hw::papr::kGsbVscr, 1, 4, vscr),
    KRNL_GSB_FIELD(hw::papr::kGsbVsr0, 64, 16, vsr),
};
#undef KRNL_GSB_FIELD

// Bytes of the buffer that holds all of kFields, which is more than a run or an exit needs
constexpr size_t state_bytes() {
    size_t n = hw::papr::kGsbHeader;
    for (const Field& f : kFields) n += f.count * (hw::papr::kGsbElementHeader + f.bytes);
    return n;
}
constexpr size_t pages_for(uint64_t bytes) {
    size_t pages = 1;
    while (pages * hal::ppc::RadixGuest::kPage < bytes) pages *= 2;
    return pages;
}

struct Nested : hal::ppc::RadixGuest {
    using Access = hal::ppc::Access;

    struct Guest : RadixGuest::Guest {
        uint64_t id = 0;
        uint32_t vcpu_ids = 0; // the hypervisor wants them in sequence and keeps each until the guest goes
    };

    struct Vcpu : hal::Vcpu {
        Vm* vm = nullptr;
        Vcpu* next = nullptr;
        uint32_t id = 0;
        PhysAddr in = 0, out = 0; // the buffers of H_GUEST_RUN_VCPU; in is the one of the other calls too
        size_t out_pages = 0;
        uint64_t lpcr = 0, lpcr_sent = 0, irq = 0;
        uint64_t dec_expiry = 0; // with dec_negated: what the next run sets
        uint64_t nia = 0, msr = 0; // of the last exit, if known
        uint64_t access_data = 0;
        bool known = false, ioevent_advance = false;
        Access access; // the load or store that exited last
    };

    static constexpr size_t kInPages = pages_for(state_bytes());
    static_assert(kInPages * kPage <= hw::papr::kRunBufferMax);

    bool available = false;
    uint64_t modes = 0; // the processor modes both sides have: kGuestCap*
    uint64_t millisecond = 0; // of the timebase
    // QEMU 11 keeps the timebase minus DEC as the expiry of DEC at an exit, and so enters again with DEC negated
    bool dec_probed = false, dec_negated = false;

    static uint64_t timebase() {
        uint64_t tb;
        asm volatile("mftb %0" : "=r"(tb));
        return tb;
    }

    // Once, at boot: the hypervisor above has the interface and takes our capabilities
    void probe() {
        using namespace hw::papr;
        if (hcall(kHGuestGetCapabilities, 0, 0, 0, 0, &modes) != kHSuccess) return;
        modes &= kGuestCapPower9 | kGuestCapPower10 | kGuestCapPower11;
        const int64_t rc = modes ? hcall(kHGuestSetCapabilities, 0, modes) : -1;
        available = rc == kHSuccess || rc == kHState;
    }

    static Guest& guest(Vm& vm) { return static_cast<Guest&>(vm); }
    Gsb buffer(PhysAddr pa, size_t pages) const { return Gsb(phys_ptr(pa), pa, pages * kPage); }

    static int64_t state(uint64_t op, uint64_t flags, const Guest& vm, uint32_t vcpu, const Gsb& b) {
        return b.full ? -1 : hcall(op, flags, vm.id, vcpu, b.pa, nullptr, nullptr, b.used);
    }

    Vm* create_vm() const {
        using namespace hw::papr;
        Guest* vm = available ? Stage2::create_vm<Guest>(kRootPages) : nullptr;
        const PhysAddr page = vm ? alloc_pages(1) : 0;
        if (!page) {
            if (vm) Stage2::destroy_vm<Vcpu>(*vm, kRootPages);
            return nullptr;
        }
        // Busy answers come with the token to go on with
        uint64_t id = kGuestCreateFirst;
        int64_t rc = kHBusy;
        while (rc == kHBusy || (rc >= kHLongBusyFirst && rc <= kHLongBusyLast)) rc = hcall(kHGuestCreate, 0, id, 0, 0, &id);
        const bool created = rc == kHSuccess;
        if (created) {
            vm->id = id;
            Gsb b = buffer(page, 1);
            b.put64(kGsbPartitionTable, vm->root, hw::ppc::kRadixBits, kRootPages * kPage, 3);
            rc = state(kHGuestSetState, kGuestStateGuestWide, *vm, 0, b);
        }
        free_pages(page, 1);
        if (rc == kHSuccess) return vm;
        if (created) hcall(kHGuestDelete, 0, id);
        Stage2::destroy_vm<Vcpu>(*vm, kRootPages);
        return nullptr;
    }

    void release(Vcpu& v) const {
        if (v.in) free_pages(v.in, kInPages);
        if (v.out) free_pages(v.out, v.out_pages);
    }

    void destroy_vm(Vm& base) const {
        hcall(hw::papr::kHGuestDelete, 0, guest(base).id);
        for (Vcpu* v = static_cast<Vcpu*>(base.vcpus); v; v = v->next) release(*v);
        Stage2::destroy_vm<Vcpu>(base, kRootPages);
    }

    // The expiry of DEC as the hypervisor has it. With dec_negated it tells DEC at the exit, which is later by now by
    // an unknown time: a DEC of 32 bits that this takes past its largest value has that value.
    bool read_dec(Vcpu& v) const {
        using namespace hw::papr;
        Gsb b = buffer(v.in, kInPages);
        b.add(kGsbDecExpiry, sizeof(uint64_t));
        if (state(kHGuestGetState, 0, guest(*v.vm), v.id, b) != kHSuccess) return false;
        v.dec_expiry = abi::rd_be64(b.data + kGsbHeader + kGsbElementHeader);
        if (dec_negated) {
            const uint64_t now = timebase(), dec = now - v.dec_expiry;
            const uint32_t low = static_cast<uint32_t>(dec);
            v.dec_expiry = now + (v.lpcr & hw::ppc::kLpcrLd ? dec : low - (hw::ppc::kDecMax + 1u) < millisecond ? hw::ppc::kDecMax
                                                                    : static_cast<uint64_t>(static_cast<int32_t>(low)));
        }
        return true;
    }

    // A run of a guest of its own that HDEC ends at once shows what becomes of the expiry of DEC
    void probe_dec() {
        dec_probed = true;
        Vm* const vm = create_vm();
        Vcpu* const v = vm ? create_vcpu(*vm) : nullptr;
        if (v) {
            const uint64_t now = timebase();
            Gsb b = buffer(v->in, kInPages);
            b.put64(hw::papr::kGsbHdecExpiry, now);
            if (hcall(hw::papr::kHGuestRunVcpu, 0, guest(*vm).id, v->id) == hw::papr::kHSuccess && read_dec(*v))
                dec_negated = static_cast<int64_t>(v->dec_expiry - now) < 0;
        }
        if (vm) destroy_vm(*vm);
    }

    // With DEC at its largest value, and the facilities that the registers of abi::VmRegs belong to
    Vcpu* create_vcpu(Vm& base) {
        using namespace hw::papr;
        using namespace hw::ppc;
        if (!dec_probed) probe_dec();
        Guest& vm = guest(base);
        const uint64_t now = timebase();
        Vcpu* v = vm.vcpu_ids < kGuestMaxVcpus ? Stage2::create_vcpu<Vcpu>(vm) : nullptr;
        if (!v) return nullptr;
        v->in = alloc_pages(kInPages);
        bool ok = v->in && hcall(kHGuestCreateVcpu, 0, vm.id, vm.vcpu_ids) == kHSuccess;
        if (ok) {
            // The size the hypervisor wants for the output is the guest's, but QEMU 11 answers for a vCPU only
            v->id = vm.vcpu_ids++;
            Gsb b = buffer(v->in, kInPages);
            b.add(kGsbRunOutMinSize, sizeof(uint64_t));
            const uint64_t bytes = state(kHGuestGetState, kGuestStateGuestWide, vm, v->id, b) == kHSuccess ? abi::rd_be64(b.data + kGsbHeader + kGsbElementHeader) : ~0ull;
            v->out_pages = pages_for(bytes <= kRunBufferMax ? bytes : 0);
            ok = bytes <= kRunBufferMax && (v->out = alloc_pages(v->out_pages)) != 0;
        }
        if (ok) {
            Gsb b = buffer(v->in, kInPages);
            b.put64(kGsbRunInput, v->in, kInPages * kPage, 0, 2);
            b.put64(kGsbRunOutput, v->out, v->out_pages * kPage, 0, 2);
            b.put64(kGsbHfscr, kHfscrFp | kHfscrVecVsx | kHfscrDscr | kHfscrTar | kHfscrScv |
                                   (modes & (kGuestCapPower10 | kGuestCapPower11) ? kHfscrPrefix : 0));
            b.put64(kGsbDecExpiry, now + kDecMax);
            ok = state(kHGuestSetState, 0, vm, v->id, b) == kHSuccess;
        }
        v->dec_expiry = now + kDecMax;
        if (!ok) {
            vm.vcpus = v->next;
            release(*v);
            destroy(v);
            return nullptr;
        }
        return v;
    }

    bool map(Vm& vm, uint64_t gpa, PhysAddr hpa, size_t pages, bool writable, bool zap_on_oom) const {
        return Stage2::map(vm, kMaxGpa, gpa, hpa, pages, writable, zap_on_oom);
    }

    // All of kFields: to the vCPU from in, or from it to out
    bool transfer(Vcpu& v, const abi::VmRegs* in, abi::VmRegs* out) const {
        Gsb b = buffer(v.in, kInPages);
        for (const Field& f : kFields) {
            for (size_t i = 0; i < f.count; ++i) {
                uint8_t* const p = b.add(static_cast<uint16_t>(f.id + i), f.bytes);
                if (!in || !p) continue;
                const uint64_t* const value = reinterpret_cast<const uint64_t*>(reinterpret_cast<const uint8_t*>(in) + f.offset) + i * (f.bytes / 8 ? f.bytes / 8 : 1);
                if (f.bytes == sizeof(uint32_t)) abi::wr_be32(p, static_cast<uint32_t>(*value));
                for (size_t k = 0; k < f.bytes / 8; ++k) abi::wr_be64(p + k * 8, value[k]);
            }
        }
        if (b.full) return false;
        if (in) abi::wr_be64(b.data + lpcr_at(), v.lpcr);
        if (state(in ? hw::papr::kHGuestSetState : hw::papr::kHGuestGetState, 0, guest(*v.vm), v.id, b) != hw::papr::kHSuccess) return false;
        const uint8_t* p = b.data + hw::papr::kGsbHeader;
        for (const Field& f : kFields) {
            for (size_t i = 0; out && i < f.count; ++i) {
                uint64_t* const value = reinterpret_cast<uint64_t*>(reinterpret_cast<uint8_t*>(out) + f.offset) + i * (f.bytes / 8 ? f.bytes / 8 : 1);
                p += hw::papr::kGsbElementHeader;
                if (f.bytes == sizeof(uint32_t)) *value = abi::rd_be32(p);
                for (size_t k = 0; k < f.bytes / 8; ++k) value[k] = abi::rd_be64(p + k * 8);
                p += f.bytes;
            }
        }
        return true;
    }

    // Where the value of LPCR is in the buffer of transfer()
    static constexpr size_t lpcr_at() {
        size_t n = hw::papr::kGsbHeader;
        for (const Field& f : kFields) {
            if (f.id == hw::papr::kGsbLpcr) break;
            n += f.count * (hw::papr::kGsbElementHeader + f.bytes);
        }
        return n + hw::papr::kGsbElementHeader;
    }

    bool get_regs(Vcpu& v, abi::VmRegs* out) const {
        if (!transfer(v, nullptr, out)) return false;
        const Guest& vm = guest(*v.vm);
        const uint64_t now = timebase();
        if (dec_negated) out->dec_expiry = v.dec_expiry;
        out->tb_offset = vm.tb_offset, out->process_table = vm.process_table;
        out->irq = v.irq | (static_cast<int64_t>(out->dec_expiry - now) <= 0 ? abi::kVmIrqDec : 0);
        return true;
    }

    bool set_regs(Vcpu& v, const abi::VmRegs& in) const {
        using namespace hw::papr;
        Guest& vm = guest(*v.vm);
        v.lpcr = v.lpcr_sent = in.lpcr & abi::kVmLpcrGuest;
        v.irq = in.irq & abi::kVmIrqExt;
        v.dec_expiry = in.dec_expiry;
        v.known = false;
        v.access = Access{};
        if (!transfer(v, &in, nullptr)) return false;
        Gsb b = buffer(v.in, kInPages);
        b.put64(kGsbTbOffset, in.tb_offset);
        if (in.process_table)
            b.put64(kGsbProcessTable, in.process_table & hw::ppc::kProcessTableBase, 1ull << (12 + (in.process_table & hw::ppc::kProcessTableSize)), 0, 2);
        if (state(kHGuestSetState, kGuestStateGuestWide, vm, 0, b) != kHSuccess) return false;
        vm.tb_offset = in.tb_offset;
        if (in.process_table) vm.process_table = in.process_table;
        return true;
    }

    // What an exit or H_GUEST_GET_STATE told
    struct Seen {
        uint64_t gpr[32]{}, nia = 0, msr = 0, pidr = 0, hdar = 0, hdsisr = 0, asdr = 0, heir = 0, hfscr = 0;
        bool position = false;
    };
    static void parse(const uint8_t* data, size_t size, Seen& s) {
        using namespace hw::papr;
        size_t at = kGsbHeader;
        for (uint32_t left = abi::rd_be32(data); left && size - at >= kGsbElementHeader; --left) {
            const uint16_t id = abi::rd_be16(data + at), bytes = abi::rd_be16(data + at + 2);
            at += kGsbElementHeader;
            if (size - at < bytes) break;
            const uint64_t value = bytes == sizeof(uint64_t) ? abi::rd_be64(data + at) : bytes == sizeof(uint32_t) ? abi::rd_be32(data + at) : 0;
            at += bytes;
            if (id >= kGsbGpr0 && id < kGsbGpr0 + 32) s.gpr[id - kGsbGpr0] = value;
            else if (id == kGsbNia) s.nia = value, s.position = true;
            else if (id == kGsbMsr) s.msr = value;
            else if (id == kGsbPidr) s.pidr = value;
            else if (id == kGsbHdar) s.hdar = value;
            else if (id == kGsbHdsisr) s.hdsisr = value;
            else if (id == kGsbAsdr) s.asdr = value;
            else if (id == kGsbHeir) s.heir = value;
            else if (id == kGsbHfscr) s.hfscr = value;
        }
    }

    // Until the timebase is `until` at most. An external interrupt that the guest has masked asks for the exit by
    // LPCR[MER]; a hypervisor that ignores that is left after a millisecond to look again.
    bool run(Vcpu& v, uint64_t now, uint64_t until, abi::VmRun* run) const {
        using namespace hw::papr;
        using namespace hw::ppc;
        Guest& vm = guest(*v.vm);
        Seen seen;
        bool set_dec = dec_negated;
        if (run->flags & abi::kVmRunIrqs) v.irq = ((v.irq & ~run->irq_clear) | run->irq_set) & abi::kVmIrqExt;
        if ((v.irq & abi::kVmIrqExt) && !v.known) {
            Gsb b = buffer(v.in, kInPages);
            b.add(kGsbNia, sizeof(uint64_t)), b.add(kGsbMsr, sizeof(uint64_t));
            if (state(kHGuestGetState, 0, vm, v.id, b) != kHSuccess) return false;
            parse(b.data, b.used, seen);
            v.nia = seen.nia, v.msr = seen.msr, v.known = true;
        }

        Gsb in = buffer(v.in, kInPages);
        uint64_t nia = v.nia, lpcr = v.lpcr;
        bool jump = false;
        if (run->flags & abi::kVmRunGprs)
            for (size_t i = 0; i < sizeof(run->r) / sizeof(run->r[0]); ++i) in.put64(static_cast<uint16_t>(kGsbGpr0 + 3 + i), run->r[i]);
        if ((v.ioevent_advance || (run->flags & abi::kVmRunMmio)) && v.access.size) {
            if (!v.access.write && !v.ioevent_advance) in.put64(kGsbGpr0 + v.access.reg, v.access.loaded(run->load));
            if (v.access.update) in.put64(kGsbGpr0 + v.access.base, v.access.address);
            nia += sizeof(uint32_t), jump = true;
        }
        v.access = Access{};
        v.ioevent_advance = false;
        if (run->flags & abi::kVmRunNia) nia = run->nia, jump = true;
        if (run->flags & abi::kVmRunIrqs) {
            if (run->irq_clear & abi::kVmIrqDec) v.dec_expiry = now + kDecMax, set_dec = true;
            if (run->irq_set & abi::kVmIrqDec) v.dec_expiry = now - 1, set_dec = true;
        }
        if (set_dec) in.put64(kGsbDecExpiry, v.dec_expiry);
        if ((v.irq & abi::kVmIrqExt) && (v.msr & kMsrEe)) {
            const Interrupt i = interrupt(kVecExternal, nia, v.msr, v.lpcr);
            in.put64(kGsbSrr0, i.srr0), in.put64(kGsbSrr1, i.srr1), in.put64(kGsbMsr, i.msr);
            nia = i.nia, jump = true;
        } else if (v.irq & abi::kVmIrqExt) {
            lpcr |= kLpcrMer;
            if (until - now > millisecond) until = now + millisecond;
        }
        if (jump) in.put64(kGsbNia, nia);
        if (lpcr != v.lpcr_sent) in.put64(kGsbLpcr, lpcr);
        in.put64(kGsbHdecExpiry, until);

        abi::VmExit& e = run->exit;
        e = abi::VmExit{};
        v.known = false;
        if (in.full || hcall(kHGuestRunVcpu, 0, vm.id, v.id, 0, &e.trap) != kHSuccess) return false;
        v.lpcr_sent = lpcr;

        seen = Seen{};
        parse(reinterpret_cast<const uint8_t*>(phys_ptr(v.out)), v.out_pages * kPage, seen);
        v.nia = e.nia = seen.nia, v.msr = e.msr = seen.msr, v.known = seen.position;
        e.hdar = seen.hdar, e.hdsisr = seen.hdsisr, e.asdr = seen.asdr, e.heir = seen.heir, e.hfscr = seen.hfscr;
        if (dec_negated && !read_dec(v)) return false;
        if (e.trap == kVecSyscall)
            for (size_t i = 0; i < sizeof(run->r) / sizeof(run->r[0]); ++i) run->r[i] = seen.gpr[3 + i];
        exit_reason(vm, e, v.access, [&](const uint64_t*& gpr, uint64_t& pidr) {
            Gsb b = buffer(v.in, kInPages);
            for (uint16_t i = 0; i < sizeof(seen.gpr) / sizeof(seen.gpr[0]); ++i) b.add(kGsbGpr0 + i, sizeof(uint64_t));
            b.add(kGsbPidr, sizeof(uint32_t));
            if (state(kHGuestGetState, 0, vm, v.id, b) != kHSuccess) return false;
            parse(b.data, b.used, seen);
            gpr = seen.gpr, pidr = seen.pidr;
            return true;
        });
        v.access_data = e.mmio_data;
        return true;
    }

    static bool mmio_write_info(Vcpu& v, uint64_t* value, uint8_t* size, bool advance) {
        if (!v.access.size || !v.access.write) return false;
        if (value) *value = v.access_data;
        if (size) *size = v.access.size;
        if (advance) v.ioevent_advance = true;
        return true;
    }
};

} // namespace hal::papr
