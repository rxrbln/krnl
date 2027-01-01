// PowerPC radix guests: partition-scoped tables, the guest's own translation, its loads and stores, and its exits
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "abi/vm.h"
#include "hal/hal.h"
#include "hw/ppc_radix.h"
#include "stage2.h"

namespace hal::ppc {

// An entry of the partition-scoped tree (Power ISA 3.0 Book III, "Radix Tree Translation"), as memory has it
struct RadixPte {
    static constexpr unsigned kLevels = 4;
    static uint64_t value(uint64_t e) { return abi::be64_to_cpu(e); }
    static bool valid(uint64_t e) { return value(e) & hw::ppc::kRadixValid; }
    static bool is_leaf(uint64_t e) { return valid(e) && (value(e) & hw::ppc::kRadixLeaf); }
    static PhysAddr phys(uint64_t e) { return value(e) & hw::ppc::kRadixRpn; }
    static uint64_t table(PhysAddr pa) { return abi::cpu_to_be64(hw::ppc::kRadixValid | pa | hw::ppc::kRadixLevelBits); }
    // Referenced and changed are set, so that no access needs the hypervisor to set them
    static uint64_t leaf(PhysAddr pa, bool writable, bool) {
        using namespace hw::ppc;
        return abi::cpu_to_be64(kRadixValid | kRadixLeaf | pa | kRadixReferenced | kRadixRead | kRadixExecute |
                                (writable ? kRadixChanged | kRadixReadWrite : 0));
    }
    static uint64_t part(uint64_t e, size_t n) { return abi::cpu_to_be64(value(e) + n * 4096); }
};

// A load or store of a general register by its instruction (Power ISA Book I, "Fixed-Point Load and Store Instructions")
struct Access {
    uint8_t size = 0, reg = 0, base = 0, index = 0;
    bool write = false, sign = false, reverse = false, update = false, indexed = false;
    int16_t displacement = 0;
    uint64_t address = 0;

    uint64_t swapped(uint64_t v) const {
        return !reverse ? v : size == 2 ? abi::bswap16(static_cast<uint16_t>(v)) : size == 4 ? abi::bswap32(static_cast<uint32_t>(v)) : abi::bswap64(v);
    }
    uint64_t stored(uint64_t reg_value) const { return swapped(reg_value << (64 - size * 8u) >> (64 - size * 8u)); }
    uint64_t loaded(uint64_t read) const {
        const unsigned unused = 64 - size * 8u;
        const uint64_t v = swapped(read << unused >> unused);
        return sign ? static_cast<uint64_t>(static_cast<int64_t>(v << unused) >> unused) : v;
    }
    uint64_t effective(const uint64_t* gpr, uint64_t msr) const {
        const uint64_t ea = (base ? gpr[base] : 0) + (indexed ? gpr[index] : static_cast<uint64_t>(static_cast<int64_t>(displacement)));
        return msr & hw::ppc::kMsrSf ? ea : static_cast<uint32_t>(ea);
    }

    static bool decode(uint32_t insn, Access& a) {
        const uint32_t primary = insn >> 26;
        a = Access{};
        a.reg = (insn >> 21) & 31, a.base = (insn >> 16) & 31;
        a.displacement = static_cast<int16_t>(insn);
        auto set = [&](uint8_t sz, bool wr, bool sg, bool rev, bool upd) {
            a.size = sz, a.write = wr, a.sign = sg, a.reverse = rev, a.update = upd;
            return !a.update || (a.base && (a.write || a.base != a.reg));
        };
        if (primary == 31) {
            a.indexed = true, a.index = (insn >> 11) & 31;
            switch ((insn >> 1) & 0x3FF) {
            case 21:  return set(8, false, false, false, false); // ldx
            case 23:  return set(4, false, false, false, false); // lwzx
            case 53:  return set(8, false, false, false, true);  // ldux
            case 55:  return set(4, false, false, false, true);  // lwzux
            case 87:  return set(1, false, false, false, false); // lbzx
            case 119: return set(1, false, false, false, true);  // lbzux
            case 149: return set(8, true,  false, false, false); // stdx
            case 151: return set(4, true,  false, false, false); // stwx
            case 181: return set(8, true,  false, false, true);  // stdux
            case 183: return set(4, true,  false, false, true);  // stwux
            case 215: return set(1, true,  false, false, false); // stbx
            case 247: return set(1, true,  false, false, true);  // stbux
            case 279: return set(2, false, false, false, false); // lhzx
            case 311: return set(2, false, false, false, true);  // lhzux
            case 341: return set(4, false, true,  false, false); // lwax
            case 343: return set(2, false, true,  false, false); // lhax
            case 373: return set(4, false, true,  false, true);  // lwaux
            case 375: return set(2, false, true,  false, true);  // lhaux
            case 407: return set(2, true,  false, false, false); // sthx
            case 439: return set(2, true,  false, false, true);  // sthux
            case 532: return set(8, false, false, true,  false); // ldbrx
            case 534: return set(4, false, false, true,  false); // lwbrx
            case 660: return set(8, true,  false, true,  false); // stdbrx
            case 662: return set(4, true,  false, true,  false); // stwbrx
            case 790: return set(2, false, false, true,  false); // lhbrx
            case 918: return set(2, true,  false, true,  false); // sthbrx
            default:  return false;
            }
        }
        if (primary == 58 || primary == 62) { // ld, ldu, lwa; std, stdu
            const uint32_t kind = insn & 3;
            a.displacement &= ~3;
            if (primary == 62) return kind < 2 ? set(8, true, false, false, kind == 1) : false;
            return kind < 2 ? set(8, false, false, false, kind == 1) : kind == 2 ? set(4, false, true, false, false) : false;
        }
        const bool upd = (primary & 1) != 0;
        switch (primary & ~1u) {
        case 32: return set(4, false, false, false, upd); // lwz, lwzu
        case 34: return set(1, false, false, false, upd); // lbz, lbzu
        case 36: return set(4, true,  false, false, upd); // stw, stwu
        case 38: return set(1, true,  false, false, upd); // stb, stbu
        case 40: return set(2, false, false, false, upd); // lhz, lhzu
        case 42: return set(2, false, true,  false, upd); // lha, lhau
        case 44: return set(2, true,  false, false, upd); // sth, sthu
        default: return false;
        }
    }
};

struct RadixGuest : hal::Stage2<RadixPte> {
    static constexpr size_t kRootPages = (sizeof(uint64_t) << hw::ppc::kRadixRootBits) / kPage;
    static constexpr uint64_t kMaxGpa = 1ull << hw::ppc::kRadixBits;

    struct Guest : Vm {
        uint64_t process_table = 0, tb_offset = 0;
    };

    // The registers an interrupt of the guest's supervisor sets (Book III, "Interrupt Processing")
    struct Interrupt {
        uint64_t srr0, srr1, msr, nia;
    };
    static Interrupt interrupt(uint64_t vector, uint64_t nia, uint64_t msr, uint64_t lpcr) {
        using namespace hw::ppc;
        Interrupt i{nia, msr & ~kSrr1Status, (msr & kMsrMe) | kMsrSf | (lpcr & kLpcrIle ? kMsrLe : 0), vector};
        const uint64_t ail = (lpcr & kLpcrAil) >> kLpcrAilShift;
        if (ail >= 2 && (msr & kMsrIr) && (msr & kMsrDr)) i.msr |= kMsrIr | kMsrDr, i.nia += ail == 2 ? kAilOffset2 : kAilOffset3;
        return i;
    }

    // Big-endian memory of the guest at a real address, within one page
    bool read64(Guest& vm, uint64_t address, uint64_t* out) const {
        if (address >= kMaxGpa || (address & (kPage - 1)) > kPage - sizeof(*out)) return false;
        const PhysAddr pa = find(vm, address);
        if (pa) *out = abi::rd_be64(reinterpret_cast<const uint8_t*>(phys_ptr(pa)));
        return pa != 0;
    }

    // The real address of an effective one by the process table and the tree of the process ("Radix Tree Translation",
    // "Fully-Qualified Address"); false where the guest has no translation for it
    bool real_address(Guest& vm, uint64_t msr, uint64_t pidr, uint64_t ea, uint64_t* out) const {
        using namespace hw::ppc;
        if (!(msr & kMsrIr)) return *out = ea & kRealAddress, true;
        const unsigned quadrant = static_cast<unsigned>(ea >> 62);
        const uint64_t pid = quadrant == 0 ? static_cast<uint32_t>(pidr) : 0;
        const uint64_t table_bytes = 1ull << (12 + (vm.process_table & kProcessTableSize));
        uint64_t e = 0;
        if ((quadrant != 0 && quadrant != 3) || !vm.process_table || pid >= table_bytes / kProcessEntryBytes) return false;
        if (!read64(vm, (vm.process_table & kProcessTableBase) + pid * kProcessEntryBytes, &e)) return false;
        unsigned bits = radix_tree_bits(e);
        if (bits >= 62 || (ea << 2 >> 2) >> bits) return false;
        while (true) {
            const unsigned level = static_cast<unsigned>(e & kRadixNextSize);
            if (level < kRadixMinLevelBits || level + 12 > bits) return false;
            bits -= level;
            if (!read64(vm, (e & kRadixNextBase) + ((ea >> bits) & ((1ull << level) - 1)) * sizeof(e), &e) || !(e & kRadixValid)) return false;
            if (e & kRadixLeaf) return *out = (e & kRadixRpn & ~((1ull << bits) - 1)) | (ea & ((1ull << bits) - 1)), true;
        }
    }

    // The instruction at nia, read as the guest executes it
    bool fetch(Guest& vm, uint64_t msr, uint64_t pidr, uint64_t nia, uint32_t* insn) const {
        uint64_t real = 0;
        if ((nia & 3) || !real_address(vm, msr, pidr, nia, &real) || real >= kMaxGpa) return false;
        const PhysAddr pa = find(vm, real);
        if (!pa) return false;
        const uint8_t* const p = reinterpret_cast<const uint8_t*>(phys_ptr(pa));
        *insn = msr & hw::ppc::kMsrLe ? abi::rd_le32(p) : abi::rd_be32(p);
        return true;
    }

    // The reason of a hypervisor interrupt e.trap, with nia, msr, hdar, hdsisr and asdr of e. registers(gpr, pidr)
    // gets the guest's for a data storage interrupt; access keeps the load or store for its completion.
    template <class F> void exit_reason(Guest& vm, abi::VmExit& e, Access& access, F&& registers) const {
        using namespace hw::ppc;
        access = Access{};
        e.reason = abi::kVmExitVendor;
        if (e.trap == kVecSyscall) {
            e.reason = abi::kVmExitVmmcall;
            e.insn_len = sizeof(uint32_t);
        } else if (e.trap == 0 || e.trap == kVecHdec || e.trap == kVecExternal || e.trap == kVecHvirt) {
            e.reason = abi::kVmExitIntr;
        } else if (e.trap == kVecHisi) {
            e.reason = abi::kVmExitMmio;
            e.mmio_gpa = (e.asdr & kRadixRpn) | (e.nia & (kPage - 1));
        } else if (e.trap == kVecHdsi && (e.hdsisr & (kDsisrNoPte | kDsisrProtection))) {
            const bool in_table = (e.hdsisr & kDsisrProcessTable) != 0;
            e.reason = abi::kVmExitMmio;
            e.mmio_write = (e.hdsisr & kDsisrStore) != 0;
            e.mmio_gpa = (e.asdr & kRadixRpn) | (in_table ? 0 : e.hdar & (kPage - 1));
            const uint64_t* gpr = nullptr;
            uint64_t pidr = 0;
            uint32_t insn = 0;
            Access a;
            if (in_table || !registers(gpr, pidr) || !fetch(vm, e.msr, pidr, e.nia, &insn) || !Access::decode(insn, a)) return;
            a.address = a.effective(gpr, e.msr);
            if (a.write != (e.mmio_write != 0) || a.address != e.hdar) return; // not this access, or a later part of it
            access = a;
            e.mmio_size = a.size, e.insn_len = sizeof(insn);
            if (a.write) e.mmio_data = a.stored(gpr[a.reg]);
        }
    }
};

} // namespace hal::ppc
