// Real mode in VM86 mode with IOPL 0: what the CPU leaves to the monitor, for the VM86 and the VT-x backend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/vm.h"
#include "hw/x86_regs.h"

namespace hal::x86 {

// IOPL/NT/AC/ID have no privileged effect in real mode, but programs detect 386/486/CPUID by toggling them.
constexpr uint32_t kVm86Kept = static_cast<uint32_t>(hw::kEflagsIopl | hw::kEflagsNt | hw::kEflagsAc | hw::kEflagsId), kVm86Flags = 0x00000DD5u; // the latter are the guest's in the CPU

// Memory: bool read(uint32_t gpa, uint8_t&), bool write(uint32_t gpa, uint8_t),
// const uint8_t* map_read(uint32_t gpa) const, uint8_t* map_write(uint32_t gpa) const
template <class Memory> struct Vm86Monitor {
    const Memory& memory;
    uint32_t      ip, cs, ss, sp, flags; // flags: kVm86Flags
    uint32_t      kept;                  // kVm86Kept
    bool          vif;                   // the guest's IF
    bool          sti_shadow;            // 1-instruction interrupt shadow after emulated STI
    uint32_t      eax, edx;
    mutable uint32_t fault_gpa = 0;
    mutable bool     fault_write = false;

    static uint32_t load_le(const uint8_t* p, uint32_t bytes) {
        uint32_t v = 0;
        for (uint32_t i = 0; i < bytes; ++i) v |= static_cast<uint32_t>(p[i]) << (i * 8u);
        return v;
    }
    static void store_le(uint8_t* p, uint32_t v, uint32_t bytes) {
        for (uint32_t i = 0; i < bytes; ++i) p[i] = static_cast<uint8_t>(v >> (i * 8u));
    }

    bool read(uint32_t segment, uint32_t offset, uint32_t bytes, uint32_t& v) const {
        const uint32_t off = offset & 0xFFFFu;
        const uint32_t gpa0 = (segment << 4) + off;
        if (bytes > 1u && off + bytes <= 0x10000u && (gpa0 & 0xFFFu) + bytes <= 4096u) {
            const uint8_t* p = memory.map_read(gpa0);
            if (!p) {
                fault_gpa = gpa0;
                fault_write = false;
                return false;
            }
            v = load_le(p, bytes);
            return true;
        }
        v = 0;
        for (uint32_t i = 0; i < bytes; ++i) {
            uint8_t b = 0;
            const uint32_t gpa = (segment << 4) + ((offset + i) & 0xFFFFu);
            if (!memory.read(gpa, b)) {
                fault_gpa = gpa;
                fault_write = false;
                return false;
            }
            v |= static_cast<uint32_t>(b) << i * 8u;
        }
        return true;
    }
    bool push(uint32_t v, uint32_t bytes) {
        const uint32_t to = (sp - bytes) & 0xFFFFu;
        const uint32_t gpa0 = (ss << 4) + to;
        if (bytes > 1u && to + bytes <= 0x10000u && (gpa0 & 0xFFFu) + bytes <= 4096u) {
            uint8_t* p = memory.map_write(gpa0);
            if (!p) {
                fault_gpa = gpa0;
                fault_write = true;
                return false;
            }
            store_le(p, v, bytes);
            sp = to;
            return true;
        }
        for (uint32_t i = 0; i < bytes; ++i) {
            const uint32_t gpa = (ss << 4) + ((to + i) & 0xFFFFu);
            if (!memory.write(gpa, static_cast<uint8_t>(v >> i * 8u))) {
                fault_gpa = gpa;
                fault_write = true;
                return false;
            }
        }
        sp = to;
        return true;
    }
    bool pop(uint32_t& v, uint32_t bytes) {
        if (!read(ss, sp, bytes, v)) return false;
        sp = (sp + bytes) & 0xFFFFu;
        return true;
    }
    uint32_t image() const { return (flags & kVm86Flags) | kept | (vif ? static_cast<uint32_t>(hw::kEflagsIf) : 0u) | static_cast<uint32_t>(hw::kEflagsFixed); }

    // Enters the guest's handler of a vector.
    bool interrupt(uint32_t vector) {
        uint32_t handler = 0;
        if (!read(0, vector * 4u, 4, handler)) return false;
        const uint32_t img = image();
        const uint32_t to = (sp - 6u) & 0xFFFFu;
        const uint32_t gpa0 = (ss << 4) + to;
        if (to + 6u <= 0x10000u && (gpa0 & 0xFFFu) + 6u <= 4096u) {
            uint8_t* p = memory.map_write(gpa0);
            if (!p) {
                fault_gpa = gpa0;
                fault_write = true;
                return false;
            }
            store_le(p + 0u, ip, 2u);
            store_le(p + 2u, cs, 2u);
            store_le(p + 4u, img, 2u);
            sp = to;
        } else {
            const uint32_t before = sp;
            if (!push(img, 2) || !push(cs, 2) || !push(ip, 2)) {
                sp = before;
                return false;
            }
        }
        ip = handler & 0xFFFFu;
        cs = handler >> 16;
        vif = false;
        sti_shadow = false;
        flags &= ~static_cast<uint32_t>(hw::kEflagsTf);
        return true;
    }

    // Carries out the instruction that raised #GP; false with the exit if that needs the caller.
    bool emulate(abi::VmExit* out, bool trap_dpmi_ints = true) {
        const uint32_t start = ip;
        const bool step = flags & hw::kEflagsTf; // the CPU does not trap after an instruction that is carried out here
        uint32_t op = 0, len = 0, imm = 0;
        auto fail = [&](uint32_t reason) {
            out->reason = reason;
            if (reason == abi::kVmExitMmio) {
                out->mmio_gpa = fault_gpa;
                out->io_is_in = fault_write ? 0u : 1u;
            } else {
                out->vendor_info1 = op, out->vendor_info2 = (cs << 4) + start;
            }
            return false;
        };
        uint32_t code_page = ~0u;
        const uint8_t* code_base = nullptr;
        auto fetch_code = [&](uint32_t off, uint32_t& out_byte) -> bool {
            const uint32_t gpa = (cs << 4) + (off & 0xFFFFu);
            const uint32_t page = gpa & ~0xFFFu;
            if (page != code_page) {
                const uint8_t* p = memory.map_read(gpa);
                if (!p) {
                    fault_gpa = gpa;
                    fault_write = false;
                    return false;
                }
                code_page = page;
                code_base = p - (gpa & 0xFFFu);
            }
            out_byte = code_base[gpa & 0xFFFu];
            return true;
        };
        bool wide = false;
        while (len < 15u) {
            if (!fetch_code(start + len, op)) return fail(abi::kVmExitMmio);
            ++len;
            if (op == 0x66u) {
                wide = true;
                continue;
            }
            if (op == 0x67u || (op & 0xE7u) == 0x26u || op == 0x64u || op == 0x65u) continue;
            break;
        }
        if (len >= 15u && (op == 0x66u || op == 0x67u || (op & 0xE7u) == 0x26u || op == 0x64u || op == 0x65u))
            return fail(abi::kVmExitVendor);
        // PUSHF, POPF and IRET take words, or with an operand size prefix doublewords whose upper half is 0 or ignored.
        const uint32_t slot = wide ? 4u : 2u;
        uint32_t popped = 0;
        const bool io = (op >= 0xE4u && op <= 0xE7u) || (op >= 0xECu && op <= 0xEFu);
        if (io) {
            uint32_t port = edx & 0xFFFFu;
            if (op < 0xE8u) {
                if (!fetch_code(start + len, port)) return fail(abi::kVmExitMmio);
                ++len;
            }
            out->reason = abi::kVmExitIo;
            out->io_is_in = op & 2u ? 0u : 1u;
            out->io_size = static_cast<uint8_t>(op & 1u ? slot : 1u);
            out->io_port = port;
            out->io_data = out->io_size == 4u ? eax : eax & ((1u << out->io_size * 8u) - 1u);
            sti_shadow = false;
        } else switch (op) {
        case 0xFA: // CLI
        case 0xFB: // STI
            vif = op == 0xFBu;
            sti_shadow = op == 0xFBu;
            break;
        case 0x9C: // PUSHF
            if (!push(image(), slot)) return fail(abi::kVmExitMmio);
            sti_shadow = false;
            break;
        case 0xCF: { // IRET
            uint32_t new_ip = 0, new_cs = 0;
            const uint32_t frame_bytes = slot * 3u;
            const uint32_t gpa0 = (ss << 4) + (sp & 0xFFFFu);
            if ((sp & 0xFFFFu) + frame_bytes <= 0x10000u && (gpa0 & 0xFFFu) + frame_bytes <= 4096u) {
                const uint8_t* p = memory.map_read(gpa0);
                if (!p) {
                    fault_gpa = gpa0;
                    fault_write = false;
                    return fail(abi::kVmExitMmio);
                }
                new_ip = load_le(p, slot);
                new_cs = load_le(p + slot, slot);
                popped = load_le(p + slot * 2u, slot);
                sp = (sp + frame_bytes) & 0xFFFFu;
            } else {
                const uint32_t before = sp;
                if (!pop(new_ip, slot) || !pop(new_cs, slot) || !pop(popped, slot)) {
                    sp = before;
                    return fail(abi::kVmExitMmio);
                }
            }
            set_flags(popped, wide);
            sti_shadow = false;
            ip = new_ip & 0xFFFFu;
            cs = new_cs & 0xFFFFu;
            return !step || interrupt(hw::kVecDb) || fail(abi::kVmExitMmio);
        }
        case 0x9D: // POPF
            if (!pop(popped, slot)) return fail(abi::kVmExitMmio);
            set_flags(popped, wide);
            sti_shadow = false;
            break;
        case 0xF4: // HLT
            sti_shadow = false;
            out->reason = abi::kVmExitHlt;
            break;
        case 0xCD: // INT n
            if (!fetch_code(start + len, imm)) return fail(abi::kVmExitMmio);
            ++len;
            // Timer (1Ch), Ctrl-C (23h) and critical error (24h) may be hooked by DPMI; reflect all others in-kernel.
            if (!trap_dpmi_ints || (imm != 0x1Cu && imm != 0x23u && imm != 0x24u)) {
                ip = (start + len) & 0xFFFFu;
                if (interrupt(imm)) return true;
                ip = start;
                return fail(abi::kVmExitMmio);
            }
            sti_shadow = false;
            out->reason = abi::kVmExitInt;
            out->mmio_gpa = imm;
            break;
        default: {
            int sio = 0;
            for (uint32_t i = 0, b = 0; i < 15u; ++i) {
                if (!fetch_code(start + i, b)) {
                    sio = -1;
                    break;
                }
                if (b >= 0x6Cu && b <= 0x6Fu) {
                    sio = 1;
                    break;
                }
                if (b != 0xF2u && b != 0xF3u && (b & 0xE7u) != 0x26u && (b < 0x64u || b > 0x67u)) break;
            }
            if (sio < 0) return fail(abi::kVmExitMmio);
            if (sio == 0) return fail(abi::kVmExitVendor);
            sti_shadow = false;
            out->reason = abi::kVmExitIo;
            return false;
        }
        }
        ip = (start + len) & 0xFFFFu;
        if (out->reason == abi::kVmExitNone) {
            if (step && !interrupt(hw::kVecDb)) return fail(abi::kVmExitMmio);
            return true;
        }
        out->insn_len = static_cast<uint8_t>(len);
        return false;
    }

private:
    void set_flags(uint32_t v, bool wide) {
        flags = v & kVm86Flags;
        kept = wide ? (v & kVm86Kept) : ((kept & ~0xFFFFu) | (v & kVm86Kept & 0xFFFFu));
        vif = (v & hw::kEflagsIf) != 0;
    }
};

} // namespace hal::x86
