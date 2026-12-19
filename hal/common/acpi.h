// Freestanding ACPI table parser (RSDP/RSDT/XSDT/MADT/FADT/MCFG/HPET) and minimal AML interpreter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/hal.h"

namespace hal {

struct AcpiPrtEntry {
    uint8_t  dev;      // PCI device number (address >> 16)
    uint8_t  pin;      // INTx pin (0=INTA..3=INTD)
    uint8_t  direct;   // 1 = source is 0 (direct GSI), 0 = link device
    uint8_t  pad;
    uint32_t gsi;      // Global System Interrupt (when direct == 1)
};

struct AcpiInfo {
    bool     valid = false;
    uint8_t  revision = 0;
    uint64_t rsdp = 0;
    uint64_t lapic_base = 0;
    uint64_t ioapic_base = 0;
    uint32_t ioapic_gsi_base = 0;
    uint64_t ecam_base = 0;
    uint32_t ecam_end_bus = 0;
    bool     pci_segments = false; // MCFG lists others than segment 0
    uint32_t ecam_start_bus = 0;
    uint64_t hpet_base = 0;
    uint16_t hpet_min_tick = 0;
    const uint8_t* madt = nullptr;    // read again by acpi_list_cpus and acpi_each_ioapic
    uint32_t madt_len = 0;
    const uint8_t* dmar = nullptr;    // VT-d units
    uint32_t dmar_len = 0;
    const uint8_t* ivrs = nullptr;    // AMD-Vi IOMMU (IVRS)
    uint32_t ivrs_len = 0;
    uint32_t cpu_count = 0;           // enabled CPU entries; a CPU listed in two formats counts twice
    bool     x2apic_opt_out = false;  // DMAR: the firmware asks to keep xAPIC mode
    uint32_t iso_gsi[16]{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    uint16_t iso_flags[16]{};

    // FADT power, PM timer & reset
    uint16_t pm1a_cnt = 0;
    uint16_t pm1b_cnt = 0;
    uint16_t pm_tmr_port = 0;
    bool     pm_tmr_32bit = false;
    uint8_t  reset_space = 0xFFu; // 0 = System Memory, 1 = System I/O
    uint8_t  reset_value = 0;
    uint64_t reset_addr = 0;
    bool     reset_supported = false;

    // AML interpreter results (DSDT)
    bool     s5_valid = false;
    uint8_t  s5_typa = 0;
    uint8_t  s5_typb = 0;
    uint32_t aml_nodes = 0;
    static constexpr size_t kMaxPrt = 32;
    uint32_t prt_count = 0;
    AcpiPrtEntry prt[kMaxPrt]{};
};

namespace acpi_detail {

inline uint16_t rd16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}
inline uint32_t rd32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}
inline uint64_t rd64(const uint8_t* p) {
    return static_cast<uint64_t>(rd32(p)) | (static_cast<uint64_t>(rd32(p + 4)) << 32);
}

inline bool checksum_ok(const uint8_t* p, size_t len) {
    uint8_t sum = 0;
    for (size_t i = 0; i < len; ++i) sum = static_cast<uint8_t>(sum + p[i]);
    return sum == 0;
}

inline bool sig_eq(const uint8_t* p, const char s[4]) {
    return p[0] == static_cast<uint8_t>(s[0]) && p[1] == static_cast<uint8_t>(s[1]) &&
           p[2] == static_cast<uint8_t>(s[2]) && p[3] == static_cast<uint8_t>(s[3]);
}

// --- Clean Minimal AML Bytecode Parser / Evaluator (ACPI Spec 20.2) ---

inline bool decode_pkg_len(const uint8_t* buf, size_t end, size_t& pos, size_t& pkg_end) {
    if (pos >= end) return false;
    const size_t start = pos;
    const uint8_t lead = buf[pos++];
    const uint8_t extra = static_cast<uint8_t>(lead >> 6);
    if (extra == 0u) {
        const size_t len = static_cast<size_t>(lead & 0x3Fu);
        if (len < 1u || start + len > end) return false;
        pkg_end = start + len;
        return true;
    }
    if (pos + extra > end) return false;
    size_t len = static_cast<size_t>(lead & 0x0Fu);
    for (uint8_t i = 0; i < extra; ++i) {
        len |= static_cast<size_t>(buf[pos++]) << (4u + static_cast<unsigned>(i) * 8u);
    }
    if (len < static_cast<size_t>(1u + extra) || start + len > end) return false;
    pkg_end = start + len;
    return true;
}

inline bool is_lead_name_char(uint8_t c) {
    return (c >= 'A' && c <= 'Z') || c == '_';
}

// Decodes an AML NameString and records its final 4-char NameSeg in seg_out[4].
inline bool decode_name(const uint8_t* buf, size_t end, size_t& pos, char seg_out[4]) {
    seg_out[0] = seg_out[1] = seg_out[2] = seg_out[3] = 0;
    if (pos >= end) return false;
    if (buf[pos] == '\\') {
        ++pos;
    } else {
        while (pos < end && buf[pos] == '^') ++pos;
    }
    if (pos >= end) return false;
    uint32_t segs = 1u;
    if (buf[pos] == 0x00u) {
        ++pos;
        return true; // NullName
    } else if (buf[pos] == 0x2Eu) {
        ++pos;
        segs = 2u; // DualNamePrefix
    } else if (buf[pos] == 0x2Fu) {
        ++pos;
        if (pos >= end) return false;
        segs = buf[pos++]; // MultiNamePrefix
    } else if (!is_lead_name_char(buf[pos])) {
        return false;
    }
    if (segs == 0u || pos + segs * 4u > end) return false;
    for (uint32_t s = 0; s < segs; ++s) {
        for (int k = 0; k < 4; ++k) seg_out[k] = static_cast<char>(buf[pos++]);
    }
    return true;
}

inline bool seg_is(const char seg[4], const char lit[4]) {
    return seg[0] == lit[0] && seg[1] == lit[1] && seg[2] == lit[2] && seg[3] == lit[3];
}

// Evaluates a constant AML integer DataObject (Zero/One/Ones/Byte/Word/DWord/QWord).
inline bool eval_aml_int(const uint8_t* buf, size_t end, size_t& pos, uint64_t& val) {
    if (pos >= end) return false;
    const uint8_t op = buf[pos++];
    switch (op) {
        case 0x00u: val = 0ULL; return true;
        case 0x01u: val = 1ULL; return true;
        case 0xFFu: val = ~0ULL; return true;
        case 0x0Au:
            if (pos + 1u > end) return false;
            val = buf[pos++];
            return true;
        case 0x0Bu:
            if (pos + 2u > end) return false;
            val = rd16(buf + pos);
            pos += 2u;
            return true;
        case 0x0Cu:
            if (pos + 4u > end) return false;
            val = rd32(buf + pos);
            pos += 4u;
            return true;
        case 0x0Eu:
            if (pos + 8u > end) return false;
            val = rd64(buf + pos);
            pos += 8u;
            return true;
        default:
            return false;
    }
}

// Skips any AML DataObject (integer, string, buffer, package, or NameString reference).
inline bool skip_aml_data(const uint8_t* buf, size_t end, size_t& pos, int depth) {
    if (pos >= end || depth > 8) return false;
    uint64_t dummy = 0;
    size_t save = pos;
    if (eval_aml_int(buf, end, pos, dummy)) return true;
    pos = save;
    const uint8_t op = buf[pos];
    if (op == 0x0Du) { // StringPrefix
        ++pos;
        while (pos < end && buf[pos] != 0u) ++pos;
        if (pos < end) ++pos;
        return true;
    }
    if (op == 0x11u || op == 0x12u || op == 0x13u) { // BufferOp / PackageOp / VarPackageOp
        ++pos;
        size_t pend = 0;
        if (!decode_pkg_len(buf, end, pos, pend)) return false;
        pos = pend;
        return true;
    }
    char seg[4]{};
    if (decode_name(buf, end, pos, seg)) return true;
    return false;
}

inline void parse_s5_package(const uint8_t* buf, size_t pos, size_t pend, AcpiInfo& out) {
    if (pos >= pend) return;
    const uint8_t count = buf[pos++];
    if (count < 1u) return;
    uint64_t typa = 0, typb = 0;
    if (!eval_aml_int(buf, pend, pos, typa)) return;
    if (count >= 2u && pos < pend) {
        (void)eval_aml_int(buf, pend, pos, typb);
    }
    out.s5_typa = static_cast<uint8_t>(typa & 0x07u);
    out.s5_typb = static_cast<uint8_t>(typb & 0x07u);
    out.s5_valid = true;
}

inline void parse_prt_package(const uint8_t* buf, size_t pos, size_t pend, AcpiInfo& out) {
    if (pos >= pend) return;
    const uint8_t num_entries = buf[pos++];
    for (uint8_t i = 0; i < num_entries && pos < pend && out.prt_count < AcpiInfo::kMaxPrt; ++i) {
        if (buf[pos] != 0x12u) break; // Each _PRT entry is a sub-Package
        ++pos;
        size_t sub_end = 0;
        if (!decode_pkg_len(buf, pend, pos, sub_end)) break;
        size_t sp = pos;
        pos = sub_end;
        if (sp >= sub_end) continue;
        const uint8_t sub_cnt = buf[sp++];
        if (sub_cnt < 4u) continue;
        uint64_t addr = 0, pin = 0, src_int = 0, gsi = 0;
        if (!eval_aml_int(buf, sub_end, sp, addr)) continue;
        if (!eval_aml_int(buf, sub_end, sp, pin)) continue;
        size_t src_save = sp;
        bool is_direct = false;
        if (eval_aml_int(buf, sub_end, sp, src_int) && src_int == 0ULL) {
            is_direct = true;
        } else {
            sp = src_save;
            if (!skip_aml_data(buf, sub_end, sp, 1)) continue;
        }
        if (!eval_aml_int(buf, sub_end, sp, gsi)) continue;
        AcpiPrtEntry& e = out.prt[out.prt_count++];
        e.dev = static_cast<uint8_t>((addr >> 16) & 0x1Fu);
        e.pin = static_cast<uint8_t>(pin & 0x03u);
        e.direct = is_direct ? 1u : 0u;
        e.pad = 0u;
        e.gsi = static_cast<uint32_t>(gsi);
    }
}

inline void walk_aml(const uint8_t* buf, size_t pos, size_t end, int depth, AcpiInfo& out) {
    if (depth > 16 || pos >= end) return;
    while (pos < end) {
        const uint8_t op = buf[pos];
        if (op == 0x08u) { // NameOp: 0x08 NameString DataRefObject
            ++pos;
            char seg[4]{};
            if (!decode_name(buf, end, pos, seg)) continue;
            ++out.aml_nodes;
            if (pos < end && buf[pos] == 0x12u) { // PackageOp
                size_t p = pos + 1u;
                size_t pend = 0;
                if (decode_pkg_len(buf, end, p, pend)) {
                    if (!out.s5_valid && seg_is(seg, "_S5_")) {
                        parse_s5_package(buf, p, pend, out);
                    } else if (out.prt_count == 0u && seg_is(seg, "_PRT")) {
                        parse_prt_package(buf, p, pend, out);
                    }
                    pos = pend;
                    continue;
                }
            }
            if (!skip_aml_data(buf, end, pos, depth + 1)) ++pos;
        } else if (op == 0x10u) { // ScopeOp: 0x10 PkgLength NameString TermList
            ++pos;
            size_t pend = 0;
            if (!decode_pkg_len(buf, end, pos, pend)) continue;
            char seg[4]{};
            if (decode_name(buf, pend, pos, seg)) {
                ++out.aml_nodes;
                walk_aml(buf, pos, pend, depth + 1, out);
            }
            pos = pend;
        } else if (op == 0x14u) { // MethodOp: 0x14 PkgLength NameString MethodFlags TermList
            ++pos;
            size_t pend = 0;
            if (!decode_pkg_len(buf, end, pos, pend)) continue;
            char seg[4]{};
            if (decode_name(buf, pend, pos, seg)) ++out.aml_nodes;
            pos = pend;
        } else if (op == 0x5Bu && pos + 1u < end) { // ExtOpPrefix
            const uint8_t eop = buf[pos + 1u];
            pos += 2u;
            if (eop == 0x82u) { // DeviceOp: 0x5B 0x82 PkgLength NameString ObjectList
                size_t pend = 0;
                if (!decode_pkg_len(buf, end, pos, pend)) continue;
                char seg[4]{};
                if (decode_name(buf, pend, pos, seg)) {
                    ++out.aml_nodes;
                    walk_aml(buf, pos, pend, depth + 1, out);
                }
                pos = pend;
            } else if (eop == 0x83u || eop == 0x84u || eop == 0x85u) {
                // ProcessorOp / PowerResOp / ThermalZoneOp: PkgLength ...
                size_t pend = 0;
                if (!decode_pkg_len(buf, end, pos, pend)) continue;
                char seg[4]{};
                if (decode_name(buf, pend, pos, seg)) {
                    ++out.aml_nodes;
                    if (eop == 0x83u && pos + 6u <= pend) pos += 6u; // ProcID(1)+PblkAddr(4)+PblkLen(1)
                    else if (eop == 0x84u && pos + 3u <= pend) pos += 3u; // SystemLevel(1)+ResOrder(2)
                    walk_aml(buf, pos, pend, depth + 1, out);
                }
                pos = pend;
            } else if (eop == 0x81u || eop == 0x86u || eop == 0x87u) {
                // FieldOp / IndexFieldOp / BankFieldOp
                size_t pend = 0;
                if (!decode_pkg_len(buf, end, pos, pend)) continue;
                pos = pend;
            } else if (eop == 0x80u) {
                // OpRegionOp: NameString RegionSpace RegionOffset RegionLen
                char seg[4]{};
                if (decode_name(buf, end, pos, seg)) {
                    ++out.aml_nodes;
                    if (pos < end) ++pos; // RegionSpace
                    (void)skip_aml_data(buf, end, pos, depth + 1);
                    (void)skip_aml_data(buf, end, pos, depth + 1);
                }
            } else if (eop == 0x01u) { // MutexOp: NameString SyncFlags
                char seg[4]{};
                if (decode_name(buf, end, pos, seg) && pos < end) ++pos;
            } else if (eop == 0x02u) { // EventOp: NameString
                char seg[4]{};
                (void)decode_name(buf, end, pos, seg);
            }
        } else {
            ++pos;
        }
    }
}

inline void parse_dsdt(uint64_t dsdt_pa, uint64_t max_phys, AcpiInfo& out) {
    if (dsdt_pa == 0 || dsdt_pa + 36ULL > max_phys) return;
    const auto* hdr = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(dsdt_pa));
    if (!sig_eq(hdr, "DSDT")) return;
    const uint32_t len = rd32(hdr + 4);
    if (len < 36u || len > 512u * 1024u || dsdt_pa + len > max_phys) return;
    if (!checksum_ok(hdr, len)) return;
    walk_aml(hdr, 36u, len, 0, out);
}

// Enabled CPU described by a MADT entry: type 0 (8-bit APIC id) or type 9 (32-bit x2APIC id).
inline bool madt_cpu(const uint8_t* e, uint8_t rlen, uint32_t& apic_id) {
    if (e[0] == 0u && rlen >= 8u) {
        apic_id = e[3];
        return (rd32(e + 4u) & 1u) != 0u && apic_id != 0xFFu;
    }
    if (e[0] == 9u && rlen >= 16u) {
        apic_id = rd32(e + 4u);
        return (rd32(e + 8u) & 1u) != 0u && apic_id != 0xFFFFFFFFu;
    }
    return false;
}

inline void parse_madt(const uint8_t* tbl, uint32_t len, AcpiInfo& out) {
    if (len < 44u) return;
    out.madt = tbl;
    out.madt_len = len;
    out.lapic_base = rd32(tbl + 36);
    uint32_t off = 44u;
    while (off + 2u <= len) {
        const uint8_t type = tbl[off];
        const uint8_t rlen = tbl[off + 1u];
        if (rlen < 2u || off + rlen > len) break;
        uint32_t apic_id = 0;
        if (madt_cpu(tbl + off, rlen, apic_id)) {
            ++out.cpu_count;
        } else if (type == 1u && rlen >= 12u) {
            if (out.ioapic_base == 0) {
                out.ioapic_base = rd32(tbl + off + 4u);
                out.ioapic_gsi_base = rd32(tbl + off + 8u);
            }
        } else if (type == 2u && rlen >= 10u) {
            const uint8_t src_irq = tbl[off + 3u];
            if (src_irq < 16u) {
                out.iso_gsi[src_irq] = rd32(tbl + off + 4u);
                out.iso_flags[src_irq] = rd16(tbl + off + 8u);
            }
        } else if (type == 5u && rlen >= 12u) {
            out.lapic_base = rd64(tbl + off + 4u);
        }
        off += rlen;
    }
}

inline void parse_fadt(const uint8_t* tbl, uint32_t len, uint64_t max_phys, AcpiInfo& out) {
    if (len >= 68u) {
        const uint32_t pm1a = rd32(tbl + 64u);
        if (pm1a != 0 && pm1a < 0x10000u) out.pm1a_cnt = static_cast<uint16_t>(pm1a);
    }
    if (len >= 72u) {
        const uint32_t pm1b = rd32(tbl + 68u);
        if (pm1b != 0 && pm1b < 0x10000u) out.pm1b_cnt = static_cast<uint16_t>(pm1b);
    }
    if (len >= 92u) {
        const uint32_t pmt = rd32(tbl + 76u);
        const uint8_t  pml = tbl[91u];
        if (pmt != 0 && pmt < 0x10000u && pml == 4u) {
            out.pm_tmr_port = static_cast<uint16_t>(pmt);
        }
    }
    if (len >= 220u && out.pm_tmr_port == 0) {
        // X_PM_TMR_BLK GenericAddressStructure at offset 208: [0]=space_id (1=System I/O), [4..11]=address
        if (tbl[208u] == 1u) {
            const uint64_t xpmt = rd64(tbl + 212u);
            if (xpmt != 0 && xpmt < 0x10000ULL) out.pm_tmr_port = static_cast<uint16_t>(xpmt);
        }
    }
    if (len >= 116u) {
        const uint32_t flags = rd32(tbl + 112u);
        out.pm_tmr_32bit = (flags & (1u << 8)) != 0u; // FADT TMR_VAL_EXT
    }
    if (len >= 129u) {
        const uint32_t flags = rd32(tbl + 112u);
        if ((flags & (1u << 10)) != 0u) { // FADT RESET_REG_SUP
            out.reset_space = tbl[116u];
            out.reset_addr  = rd64(tbl + 120u);
            out.reset_value = tbl[128u];
            if (out.reset_addr != 0) out.reset_supported = true;
        }
    }
    uint64_t dsdt_pa = 0;
    if (len >= 148u) {
        const uint64_t x_dsdt = rd64(tbl + 140u);
        if (x_dsdt != 0 && x_dsdt < max_phys) dsdt_pa = x_dsdt;
    }
    if (dsdt_pa == 0 && len >= 44u) {
        dsdt_pa = rd32(tbl + 40u);
    }
    if (dsdt_pa != 0) parse_dsdt(dsdt_pa, max_phys, out);
}

inline void parse_mcfg(const uint8_t* tbl, uint32_t len, AcpiInfo& out) {
    if (len >= 60u) {
        out.ecam_base = rd64(tbl + 44u); // Base of bus 0, regardless of the start bus
        out.ecam_start_bus = tbl[54u];
        out.ecam_end_bus = tbl[55u];
        for (uint32_t off = 44u; off + 16u <= len; off += 16u) out.pci_segments |= rd16(tbl + off + 8u) != 0;
    }
}

inline void parse_hpet(const uint8_t* tbl, uint32_t len, AcpiInfo& out) {
    if (len >= 56u) {
        // GenericAddressStructure starts at offset 40: [0]=space_id, [4..11]=address
        if (tbl[40u] == 0u) {
            out.hpet_base = rd64(tbl + 44u);
            out.hpet_min_tick = rd16(tbl + 53u);
        }
    }
}

inline bool scan_rsdp_range(uintptr_t start, uintptr_t end, uint64_t& rsdp_out) {
    for (uintptr_t a = start; a + 20u <= end; a += 16u) {
        const auto* p = reinterpret_cast<const uint8_t*>(a);
        if (p[0] == 'R' && p[1] == 'S' && p[2] == 'D' && p[3] == ' ' &&
            p[4] == 'P' && p[5] == 'T' && p[6] == 'R' && p[7] == ' ') {
            if (!checksum_ok(p, 20u)) continue;
            const uint8_t rev = p[15u];
            if (rev >= 2u && (a + 36u > end || !checksum_ok(p, 36u))) continue;
            rsdp_out = static_cast<uint64_t>(a);
            return true;
        }
    }
    return false;
}

} // namespace acpi_detail

// Calls each(address, first line) for the I/O APICs; without access to the MADT for the first one only.
template <typename Each>
void acpi_each_ioapic(const AcpiInfo& info, Each each) {
    if (!info.madt && info.ioapic_base) each(static_cast<uint32_t>(info.ioapic_base), info.ioapic_gsi_base);
    for (uint32_t off = 44u; info.madt && off + 2u <= info.madt_len;) {
        const uint8_t* e = info.madt + off;
        if (e[1] < 2u || off + e[1] > info.madt_len) break;
        off += e[1];
        if (e[0] == 1u && e[1] >= 12u) each(acpi_detail::rd32(e + 4u), acpi_detail::rd32(e + 8u));
    }
}

// Writes the APIC ids of the enabled CPUs: boot_id first, then the others once each in firmware order.
// ids needs room for cpu_count + 1 entries. CPUs above max_id cannot be addressed and are counted in skipped.
inline uint32_t acpi_list_cpus(const AcpiInfo& info, uint32_t boot_id, uint32_t max_id, uint32_t* ids, uint32_t& skipped) {
    uint32_t n = 0;
    skipped = 0;
    ids[n++] = boot_id;
    for (uint32_t off = 44u; info.madt && off + 2u <= info.madt_len;) {
        const uint8_t* e = info.madt + off;
        const uint8_t rlen = e[1];
        if (rlen < 2u || off + rlen > info.madt_len) break;
        off += rlen;
        uint32_t id = 0;
        if (!acpi_detail::madt_cpu(e, rlen, id)) continue;
        if (id > max_id) {
            ++skipped;
            continue;
        }
        uint32_t i = 0;
        while (i < n && ids[i] != id) ++i;
        if (i == n) ids[n++] = id;
    }
    return n;
}

// Scans PC BIOS EBDA + 0xE0000..0xFFFFF for the ACPI RSDP.
inline uint64_t acpi_find_rsdp_bios() {
    uint64_t rsdp = 0;
    const uint16_t ebda_seg = *reinterpret_cast<const volatile uint16_t*>(0x040Eu);
    const uintptr_t ebda = static_cast<uintptr_t>(ebda_seg) << 4;
    if (ebda >= 0x80000u && ebda < 0xA0000u) {
        if (acpi_detail::scan_rsdp_range(ebda, ebda + 1024u, rsdp)) return rsdp;
    }
    if (acpi_detail::scan_rsdp_range(0xE0000u, 0x100000u, rsdp)) return rsdp;
    return 0;
}

// Calls f(address, length) for the RSDP and every table it leads to. Those beyond max_phys are not read.
template <typename F>
void acpi_each_table(uint64_t rsdp_pa, uint64_t max_phys, F&& f) {
    const auto at = [](uint64_t pa) { return reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(pa)); };
    const auto table = [&](uint64_t pa) -> uint32_t {
        if (pa == 0) return 0;
        const bool near = pa < max_phys && max_phys - pa >= 36u;
        const uint32_t len = near ? acpi_detail::rd32(at(pa) + 4u) : 36u;
        f(pa, len > 36u ? len : 36u);
        return near && len <= max_phys - pa ? len : 0;
    };
    if (rsdp_pa == 0 || rsdp_pa >= max_phys || max_phys - rsdp_pa < 36u) return;
    const uint8_t* rsdp = at(rsdp_pa);
    f(rsdp_pa, 36u);
    for (uint32_t wide = 0; wide < (rsdp[15u] >= 2u ? 2u : 1u); ++wide) { // RSDT, XSDT
        const uint64_t root = wide ? acpi_detail::rd64(rsdp + 24u) : acpi_detail::rd32(rsdp + 16u);
        const uint32_t len = table(root), step = wide ? 8u : 4u;
        for (uint32_t off = 36u; off + step <= len && len <= 65536u; off += step) {
            const uint64_t pa = wide ? acpi_detail::rd64(at(root) + off) : acpi_detail::rd32(at(root) + off);
            const uint32_t size = table(pa);
            if (size < 44u || !acpi_detail::sig_eq(at(pa), "FACP")) continue;
            (void)table(acpi_detail::rd32(at(pa) + 36u)), (void)table(acpi_detail::rd32(at(pa) + 40u)); // FACS, DSDT
            if (size >= 148u) (void)table(acpi_detail::rd64(at(pa) + 132u)), (void)table(acpi_detail::rd64(at(pa) + 140u));
        }
    }
}

// Controllers that write memory on their own and that firmware may hide from PCI (ACPI mode): DMA engines of serial buses, SD hosts.
inline constexpr char kAcpiDmaIds[][9] = {"INTL9C60", "80862286", "808622C0", "80864BB4", "80864BB5", "80864BB6",
    "80860F14", "80860F16", "80865ACA", "80865ACC", "80865AD0", "INT33BB", "INT33C6", "INT3436", "INT344D", "PNP0D40", "AMDI0040", "AMDI0041"};

// The first of these ids in a DSDT or SSDT, as a string or an EISA number, or nullptr. Whether the device is on takes AML to tell.
inline const char* acpi_dma_id(const uint8_t* aml, uint32_t len) {
    const auto digit = [](char c) { return static_cast<uint32_t>(c <= '9' ? c - '0' : c - 'A' + 10); };
    const auto same = [](const uint8_t* p, const auto* want, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) if (p[i] != static_cast<uint8_t>(want[i])) return false;
        return true;
    };
    for (const char (&id)[9] : kAcpiDmaIds) {
        const uint32_t n = id[7] ? 8u : 7u;
        const uint32_t vendor = (id[0] & 31u) << 10 | (id[1] & 31u) << 5 | (id[2] & 31u);
        const uint8_t eisa[4] = {static_cast<uint8_t>(vendor >> 8), static_cast<uint8_t>(vendor),
                                 static_cast<uint8_t>(digit(id[3]) << 4 | digit(id[4])), static_cast<uint8_t>(digit(id[5]) << 4 | digit(id[6]))};
        for (uint32_t at = 36; at + 5u <= len; ++at) {
            if (aml[at] == 0x0Du && at + n + 2u <= len && same(aml + at + 1, id, n + 1u)) return id;
            if (aml[at] == 0x0Cu && n == 7u && same(aml + at + 1, eisa, 4)) return id;
        }
    }
    return nullptr;
}

// Parses ACPI RSDP -> XSDT/RSDT -> MADT/FADT/MCFG/HPET + DSDT AML into `out`.
inline bool acpi_parse_tables(uint64_t rsdp_pa, uint64_t max_phys, AcpiInfo& out) {
    out = AcpiInfo{};
    if (rsdp_pa == 0 || rsdp_pa + 20ULL > max_phys) return false;
    const auto* rsdp = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(rsdp_pa));
    if (!(rsdp[0] == 'R' && rsdp[1] == 'S' && rsdp[2] == 'D' && rsdp[3] == ' ' &&
          rsdp[4] == 'P' && rsdp[5] == 'T' && rsdp[6] == 'R' && rsdp[7] == ' ')) {
        return false;
    }
    if (!acpi_detail::checksum_ok(rsdp, 20u)) return false;

    const uint8_t rev = rsdp[15u];
    out.revision = rev, out.rsdp = rsdp_pa;
    uint64_t sdt_pa = acpi_detail::rd32(rsdp + 16u);
    bool use_xsdt = false;
    if (rev >= 2u && rsdp_pa + 36ULL <= max_phys && acpi_detail::checksum_ok(rsdp, 36u)) {
        const uint64_t xsdt = acpi_detail::rd64(rsdp + 24u);
        if (xsdt != 0 && xsdt + 36ULL <= max_phys) {
            sdt_pa = xsdt;
            use_xsdt = true;
        }
    }
    if (sdt_pa == 0 || sdt_pa + 36ULL > max_phys) return false;
    const auto* sdt = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(sdt_pa));
    const uint32_t sdt_len = acpi_detail::rd32(sdt + 4u);
    if (sdt_len < 36u || sdt_len > 65536u || sdt_pa + sdt_len > max_phys) return false;
    if (!acpi_detail::checksum_ok(sdt, sdt_len)) return false;

    const uint32_t esz = use_xsdt ? 8u : 4u;
    const uint32_t cnt = (sdt_len - 36u) / esz;
    for (uint32_t i = 0; i < cnt; ++i) {
        const uint64_t tpa = use_xsdt ? acpi_detail::rd64(sdt + 36u + i * 8u)
                                      : static_cast<uint64_t>(acpi_detail::rd32(sdt + 36u + i * 4u));
        if (tpa == 0 || tpa + 36ULL > max_phys) continue;
        const auto* tbl = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(tpa));
        const uint32_t tlen = acpi_detail::rd32(tbl + 4u);
        if (tlen < 36u || tlen > 65536u || tpa + tlen > max_phys) continue;
        if (!acpi_detail::checksum_ok(tbl, tlen)) continue;
        if (acpi_detail::sig_eq(tbl, "APIC")) {
            acpi_detail::parse_madt(tbl, tlen, out);
        } else if (acpi_detail::sig_eq(tbl, "FACP")) {
            acpi_detail::parse_fadt(tbl, tlen, max_phys, out);
        } else if (acpi_detail::sig_eq(tbl, "MCFG")) {
            acpi_detail::parse_mcfg(tbl, tlen, out);
        } else if (acpi_detail::sig_eq(tbl, "DMAR")) {
            out.x2apic_opt_out = tlen >= 48u && (tbl[37u] & 2u) != 0u;
            out.dmar = tbl;
            out.dmar_len = tlen;
        } else if (acpi_detail::sig_eq(tbl, "IVRS")) {
            out.ivrs = tbl;
            out.ivrs_len = tlen;
        } else if (acpi_detail::sig_eq(tbl, "HPET")) {
            acpi_detail::parse_hpet(tbl, tlen, out);
        }
    }
    out.valid = (out.lapic_base != 0 || out.ecam_base != 0 || out.pm1a_cnt != 0 || out.hpet_base != 0);
    return out.valid;
}

// Trigger and polarity bits of an I/O APIC entry. Without an override, lines 9 to 11 belong to PCI and the SCI.
inline uint32_t ioapic_line_mode(const AcpiInfo& info, uint32_t irq) {
    constexpr uint32_t kLow = 1u << 13, kLevel = 1u << 15;
    if (irq >= 16u) return kLow | kLevel;
    const uint16_t f = info.iso_flags[irq];
    if (!(f & 0x0Fu)) return irq >= 9u && irq <= 11u ? kLow | kLevel : 0u;
    return ((f & 0x03u) == 0x03u ? kLow : 0u) | ((f & 0x0Cu) == 0x0Cu ? kLevel : 0u);
}

// Looks up a direct PCI GSI in the AML-parsed DSDT _PRT table.
// `int_pin` is the PCI config 0x3D Interrupt Pin (1=INTA..4=INTD).
inline bool acpi_lookup_pci_gsi(const AcpiInfo& info, uint8_t slot, uint8_t int_pin, uint32_t* out_gsi) {
    if (int_pin < 1u || int_pin > 4u || info.prt_count == 0u) return false;
    const uint8_t pin = static_cast<uint8_t>(int_pin - 1u);
    for (uint32_t i = 0; i < info.prt_count && i < AcpiInfo::kMaxPrt; ++i) {
        const AcpiPrtEntry& e = info.prt[i];
        if (e.dev == slot && e.pin == pin && e.direct != 0u) {
            if (out_gsi) *out_gsi = e.gsi;
            return true;
        }
    }
    return false;
}

// ACPI HPET (High Precision Event Timer) high-resolution monotonic main counter state.
struct HpetState {
    uintptr_t base = 0;
    uint64_t  freq_hz = 0;
    uint32_t  period_fs = 0;
    bool      is_64bit = false;
    bool      active = false;
    mutable uint32_t halves = 0; // half periods of a 32-bit counter; bit 0 mirrors the counter's bit 31
};

// Initializes and enables the HPET main counter at `base_pa` (caller ensures MMIO is mapped uncacheable).
inline bool hpet_init(uint64_t base_pa, HpetState& out) {
    out = HpetState{};
    if (base_pa == 0ULL) return false;
    const auto base = static_cast<uintptr_t>(base_pa);
    auto* regs = reinterpret_cast<volatile uint32_t*>(base);
    const uint32_t cap_lo = regs[0x00u / 4u];
    const uint32_t period_fs = regs[0x04u / 4u];
    if (cap_lo == 0xFFFFFFFFu || period_fs == 0u || period_fs > 0x05F5E100u) {
        return false;
    }
    const uint64_t freq_hz = 1000000000000000ULL / period_fs;
    if (freq_hz < 1000000ULL) return false;

    // Enable main counter (ENABLE_CNF bit 0) while keeping LEG_RT_CNF (bit 1) clear so PIT IRQ0 stays intact.
    const uint32_t cfg = regs[0x10u / 4u];
    regs[0x10u / 4u] = (cfg & ~2u) | 1u;

    out.base      = base;
    out.freq_hz   = freq_hz;
    out.period_fs = period_fs;
    out.is_64bit  = (cap_lo & (1u << 13)) != 0u;
    out.halves    = regs[0xF0u / 4u] >> 31;
    out.active    = true;
    return true;
}

// Reads the monotonic HPET main counter (handles 64-bit atomic/hi-lo-hi reads and 32-bit wrap).
inline uint64_t hpet_read_counter(const HpetState& hpet) {
    if (!hpet.active || hpet.base == 0u) return 0ULL;
    if (hpet.is_64bit) {
        if constexpr (sizeof(uintptr_t) == 8) {
            return *reinterpret_cast<const volatile uint64_t*>(hpet.base + 0xF0u);
        } else {
            const auto* regs = reinterpret_cast<const volatile uint32_t*>(hpet.base);
            uint32_t hi1 = 0, lo = 0, hi2 = 0;
            do {
                hi1 = regs[0xF4u / 4u];
                lo  = regs[0xF0u / 4u];
                hi2 = regs[0xF4u / 4u];
            } while (hi1 != hi2);
            return (static_cast<uint64_t>(hi1) << 32) | lo;
        }
    }
    const auto* regs = reinterpret_cast<const volatile uint32_t*>(hpet.base);
    // Loaded before the counter, so it is never ahead of it. Some CPU must read in every half period (150 s).
    uint32_t halves = __atomic_load_n(&hpet.halves, __ATOMIC_ACQUIRE);
    const uint32_t lo = regs[0xF0u / 4u];
    if ((halves & 1u) != lo >> 31) {
        uint32_t seen = halves++;
        __atomic_compare_exchange_n(&hpet.halves, &seen, halves, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
    }
    return (static_cast<uint64_t>(halves >> 1) << 32) | lo;
}

// Converts an HPET tick delta into a clamped 16-bit PIT channel 0 countdown (1..65535 ticks at 1193182 Hz).
inline uint32_t hpet_delta_to_pit(uint64_t delta_hpet, const HpetState& hpet) {
    constexpr uint64_t kPitHz = 1'193'182ULL;
    if (delta_hpet == 0ULL || hpet.freq_hz == 0ULL) return 1u;
    // Any delta >= 1 second exceeds the maximum 16-bit PIT period (~54.9 ms).
    if (delta_hpet >= hpet.freq_hz) return 65535u;
    uint64_t pit = 0ULL;
    if (hpet.freq_hz <= 0xFFFFFFFFULL) {
        pit = (delta_hpet * kPitHz) / hpet.freq_hz;
    } else {
        // Fallback for hypothetical >4.29 GHz HPET: scale down by 1000.
        const uint64_t khz = hpet.freq_hz / 1000u;
        pit = ((delta_hpet / 1000u) * kPitHz) / (khz ? khz : 1u);
    }
    if (pit < 1ULL) pit = 1ULL;
    if (pit > 65535ULL) pit = 65535ULL;
    return static_cast<uint32_t>(pit);
}

// ACPI Power Management Timer (3.579545 MHz, 24-bit or 32-bit I/O port counter).
struct PmTimerState {
    static constexpr uint64_t kFreqHz = 3'579'545ULL;
    uint16_t port = 0;
    bool     is_32bit = false;
    bool     active = false;
    mutable uint32_t halves = 0; // bit 0 tracks counter MSB for lock-free 64-bit wrap extension
};

inline uint32_t pm_timer_raw(uint16_t port, bool is_32bit) {
#if defined(__i386__) || defined(__x86_64__)
    uint32_t v = 0;
    asm volatile("inl %1, %0" : "=a"(v) : "Nd"(port));
    return is_32bit ? v : (v & 0x00FFFFFFu);
#else
    (void)port; (void)is_32bit;
    return 0u;
#endif
}

inline bool pm_timer_init(uint16_t port, bool is_32bit, PmTimerState& out) {
    out = {};
    if (port == 0u) return false;
    const uint32_t t0 = pm_timer_raw(port, is_32bit);
    const uint32_t mask = is_32bit ? 0xFFFFFFFFu : 0x00FFFFFFu;
    if (t0 == mask) {
        // Verify the port actually ticks (all-1s usually means floating/absent I/O port).
        bool moved = false;
        for (int i = 0; i < 64; ++i) {
            if (pm_timer_raw(port, is_32bit) != t0) { moved = true; break; }
        }
        if (!moved) return false;
    }
    const uint32_t t1 = pm_timer_raw(port, is_32bit);
    out.port = port;
    out.is_32bit = is_32bit;
    out.halves = t1 >> (is_32bit ? 31u : 23u);
    out.active = true;
    return true;
}

inline uint64_t pm_timer_read_counter(const PmTimerState& pm) {
    if (!pm.active || pm.port == 0u) return 0ULL;
    const uint32_t shift = pm.is_32bit ? 31u : 23u;
    uint32_t halves = __atomic_load_n(&pm.halves, __ATOMIC_ACQUIRE);
    const uint32_t raw = pm_timer_raw(pm.port, pm.is_32bit);
    if ((halves & 1u) != (raw >> shift)) {
        uint32_t seen = halves++;
        __atomic_compare_exchange_n(&pm.halves, &seen, halves, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
    }
    return (static_cast<uint64_t>(halves >> 1) << (shift + 1u)) | raw;
}

inline uint32_t pm_timer_delta_to_pit(uint64_t delta_pm) {
    if (delta_pm == 0ULL) return 1u;
    // ACPI PM timer (3.579545 MHz) is exactly 3x the PIT base frequency (1.193182 MHz).
    const uint64_t pit = delta_pm / 3u;
    if (pit < 1ULL) return 1u;
    if (pit > 65535ULL) return 65535u;
    return static_cast<uint32_t>(pit);
}

} // namespace hal
