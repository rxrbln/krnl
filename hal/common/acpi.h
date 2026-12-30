// Freestanding ACPI table parser (RSDP/RSDT/XSDT/MADT/FADT/MCFG/HPET) and minimal AML interpreter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/hal.h"
#include "hw/i8254.h"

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

    // FADT power, PM timer, S3 FACS & reset
    uint64_t facs_pa = 0;
    uint16_t pm1a_evt = 0;
    uint16_t pm1b_evt = 0;
    uint8_t  pm1_evt_len = 0;
    uint16_t pm1a_cnt = 0;
    uint16_t pm1b_cnt = 0;
    uint16_t pm_tmr_port = 0;
    bool     pm_tmr_32bit = false;
    uint8_t  reset_space = 0xFFu; // 0 = System Memory, 1 = System I/O
    uint8_t  reset_value = 0;
    uint64_t reset_addr = 0;
    bool     reset_supported = false;

    // AML interpreter results (DSDT)
    bool     s3_valid = false;
    uint8_t  s3_typa = 0;
    uint8_t  s3_typb = 0;
    bool     s4_valid = false;
    uint8_t  s4_typa = 0;
    uint8_t  s4_typb = 0;
    bool     s5_valid = false;
    uint8_t  s5_typa = 0;
    uint8_t  s5_typb = 0;
    uint32_t aml_nodes = 0;
    static constexpr size_t kMaxPrt = 32;
    uint32_t prt_count = 0;
    AcpiPrtEntry prt[kMaxPrt]{};

    // ARM64 (SBSA/SBBR) ACPI fields: FADT ARM_BOOT_ARCH, MADT GIC, GTDT, SPCR
    uint16_t arm_boot_arch = 0;       // bit 0 = PSCI_COMPLIANT, bit 1 = PSCI_USE_HVC
    uint8_t  gic_version = 0;         // 2, 3, or 4 from MADT GICD
    uint64_t gicd_base = 0;
    uint64_t gicc_base = 0;
    uint64_t gicv_base = 0, gich_base = 0; // of a GICv2 with the virtualization extensions
    uint32_t gic_maintenance = 0;          // its interrupt, 0: none
    static constexpr size_t kMaxGicr = 4;
    uint32_t gicr_count = 0;
    uint64_t gicr_base[kMaxGicr]{};
    uint32_t gicr_size[kMaxGicr]{};
    uint64_t gic_its_base = 0;
    uint32_t gtdt_el1_irq = 0;        // Non-secure EL1 physical timer GSIV (typically 30)
    uint32_t gtdt_virt_irq = 0;       // Virtual timer GSIV (typically 27)
    static constexpr size_t kMaxArchCpus = 64;
    uint32_t arch_cpu_count = 0;
    uint64_t arch_cpu_ids[kMaxArchCpus]{}; // ARM64 MPIDRs or RISC-V Hart IDs

    // RISC-V 64 ACPI 6.6 fields: MADT RINTC/PLIC/APLIC, RHCT
    uint64_t plic_base = 0;
    uint32_t plic_size = 0;
    uint32_t plic_sources = 0;
    uint64_t aplic_base = 0;
    uint32_t aplic_size = 0;
    uint32_t aplic_sources = 0;
    uint64_t rhct_timebase_hz = 0;

    // SPCR (Serial Port Console Redirection — shared across x86, ARM64, RISC-V)
    bool     spcr_valid = false;
    uint8_t  spcr_iface = 0;          // 0=16550, 3=PL011, 5=SBSA, 0x12=16550-GAS
    uint8_t  spcr_space = 0;          // GAS address space (0=MMIO, 1=IO)
    uint8_t  spcr_access_size = 0;    // GAS access size (1=8b, 2=16b, 3=32b)
    uint64_t spcr_base = 0;
    uint32_t spcr_irq = 0;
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

inline void parse_sleep_package(const uint8_t* buf, size_t pos, size_t pend,
                                uint8_t& out_typa, uint8_t& out_typb, bool& out_valid) {
    if (pos >= pend) return;
    const uint8_t count = buf[pos++];
    if (count < 1u) return;
    uint64_t typa = 0, typb = 0;
    if (!eval_aml_int(buf, pend, pos, typa)) return;
    if (count >= 2u && pos < pend) {
        (void)eval_aml_int(buf, pend, pos, typb);
    }
    out_typa = static_cast<uint8_t>(typa & 0x07u);
    out_typb = static_cast<uint8_t>(typb & 0x07u);
    out_valid = true;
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
                        parse_sleep_package(buf, p, pend, out.s5_typa, out.s5_typb, out.s5_valid);
                    } else if (!out.s4_valid && seg_is(seg, "_S4_")) {
                        parse_sleep_package(buf, p, pend, out.s4_typa, out.s4_typb, out.s4_valid);
                    } else if (!out.s3_valid && seg_is(seg, "_S3_")) {
                        parse_sleep_package(buf, p, pend, out.s3_typa, out.s3_typb, out.s3_valid);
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

inline void parse_dsdt(uint64_t dsdt_pa, uint64_t max_phys, AcpiInfo& out, uintptr_t direct_base = 0) {
    if (dsdt_pa == 0 || dsdt_pa >= max_phys || max_phys - dsdt_pa < 36ULL) return;
    const auto* hdr = reinterpret_cast<const uint8_t*>(direct_base + static_cast<uintptr_t>(dsdt_pa));
    if (!sig_eq(hdr, "DSDT")) return;
    const uint32_t len = rd32(hdr + 4);
    if (len < 36u || len > 512u * 1024u || len > max_phys - dsdt_pa) return;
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
        } else if (type == 6u && rlen >= 16u) {
            // IA-64 I/O SAPIC
            if (out.ioapic_base == 0) {
                out.ioapic_gsi_base = rd32(tbl + off + 4u);
                out.ioapic_base = rd64(tbl + off + 8u);
            }
        } else if (type == 7u && rlen >= 16u) {
            // IA-64 Local SAPIC
            const uint32_t flags = rd32(tbl + off + 8u);
            if ((flags & 1u) != 0u) {
                ++out.cpu_count;
                const uint64_t sapic_id = (static_cast<uint64_t>(tbl[off + 3u]) << 8) | tbl[off + 4u];
                if (out.arch_cpu_count < AcpiInfo::kMaxArchCpus) {
                    out.arch_cpu_ids[out.arch_cpu_count++] = sapic_id;
                }
            }
        } else if (type == 0x0Bu && rlen >= 76u) {
            // ARM64 GICC (GIC CPU Interface)
            const uint32_t flags = rd32(tbl + off + 12u);
            if ((flags & 1u) != 0u) {
                ++out.cpu_count;
                const uint64_t mpidr = rd64(tbl + off + 68u);
                if (out.arch_cpu_count < AcpiInfo::kMaxArchCpus) {
                    out.arch_cpu_ids[out.arch_cpu_count++] = mpidr;
                }
                const uint64_t gicc = rd64(tbl + off + 32u);
                if (gicc != 0 && out.gicc_base == 0) out.gicc_base = gicc;
                if (out.gic_maintenance == 0) out.gicv_base = rd64(tbl + off + 40u), out.gich_base = rd64(tbl + off + 48u), out.gic_maintenance = rd32(tbl + off + 56u);
                const uint64_t gicr = rd64(tbl + off + 60u);
                if (gicr != 0 && out.gicr_count == 0) {
                    out.gicr_base[0] = gicr;
                    out.gicr_size[0] = 0x20000u;
                    out.gicr_count = 1u;
                }
            }
        } else if (type == 0x0Cu && rlen >= 24u) {
            // ARM64 GICD (GIC Distributor)
            out.gicd_base = rd64(tbl + off + 8u);
            out.gic_version = tbl[off + 20u];
        } else if (type == 0x0Eu && rlen >= 16u) {
            // ARM64 GICR (GIC Redistributor Discovery Range)
            const uint64_t rbase = rd64(tbl + off + 4u);
            const uint32_t rlen_bytes = rd32(tbl + off + 12u);
            if (rbase != 0 && rlen_bytes != 0 && out.gicr_count < AcpiInfo::kMaxGicr) {
                out.gicr_base[out.gicr_count] = rbase;
                out.gicr_size[out.gicr_count] = rlen_bytes;
                ++out.gicr_count;
            }
        } else if (type == 0x0Fu && rlen >= 20u) {
            // ARM64 GIC ITS
            if (out.gic_its_base == 0) out.gic_its_base = rd64(tbl + off + 8u);
        } else if (type == 0x18u && rlen >= 36u) {
            // RISC-V RINTC (ACPI 6.6)
            const uint32_t flags = rd32(tbl + off + 4u);
            if ((flags & 1u) != 0u) {
                ++out.cpu_count;
                const uint64_t hart = rd64(tbl + off + 8u);
                if (out.arch_cpu_count < AcpiInfo::kMaxArchCpus) {
                    out.arch_cpu_ids[out.arch_cpu_count++] = hart;
                }
            }
        } else if (type == 0x1Au && rlen >= 36u) {
            // RISC-V APLIC (ACPI 6.6)
            if (out.aplic_base == 0) {
                out.aplic_sources = rd16(tbl + off + 12u);
                out.aplic_base = rd64(tbl + off + 24u);
                out.aplic_size = rd32(tbl + off + 32u);
            }
        } else if (type == 0x1Bu && rlen >= 36u) {
            // RISC-V PLIC (ACPI 6.6)
            if (out.plic_base == 0) {
                out.plic_sources = rd16(tbl + off + 12u);
                out.plic_base = rd64(tbl + off + 16u);
                out.plic_size = rd32(tbl + off + 24u);
            }
        }
        off += rlen;
    }
}

inline void parse_fadt(const uint8_t* tbl, uint32_t len, uint64_t max_phys, AcpiInfo& out, uintptr_t direct_base = 0) {
    if (len >= 40u) {
        const uint32_t facs32 = rd32(tbl + 36u);
        if (facs32 != 0 && facs32 < max_phys) out.facs_pa = facs32;
    }
    if (out.facs_pa == 0 && len >= 140u) {
        const uint64_t x_facs = rd64(tbl + 132u);
        if (x_facs != 0 && x_facs < max_phys) out.facs_pa = x_facs;
    }
    if (len >= 60u) {
        const uint32_t evt = rd32(tbl + 56u);
        if (evt != 0 && evt < 0x10000u) out.pm1a_evt = static_cast<uint16_t>(evt);
    }
    if (len >= 64u) {
        const uint32_t evtb = rd32(tbl + 60u);
        if (evtb != 0 && evtb < 0x10000u) out.pm1b_evt = static_cast<uint16_t>(evtb);
    }
    if (len >= 89u) {
        out.pm1_evt_len = tbl[88u];
    }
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
    if (len >= 131u) {
        out.arm_boot_arch = rd16(tbl + 129u);
    }
    uint64_t dsdt_pa = 0;
    if (len >= 148u) {
        const uint64_t x_dsdt = rd64(tbl + 140u);
        if (x_dsdt != 0 && x_dsdt < max_phys) dsdt_pa = x_dsdt;
    }
    if (dsdt_pa == 0 && len >= 44u) {
        dsdt_pa = rd32(tbl + 40u);
    }
    if (dsdt_pa != 0) parse_dsdt(dsdt_pa, max_phys, out, direct_base);
}

inline void parse_spcr(const uint8_t* tbl, uint32_t len, AcpiInfo& out) {
    if (len < 64u) return;
    out.spcr_iface = tbl[36u];
    out.spcr_space = tbl[40u];
    out.spcr_access_size = tbl[43u];
    out.spcr_base = rd64(tbl + 44u);
    out.spcr_irq = rd32(tbl + 54u);
    out.spcr_valid = (out.spcr_base != 0);
}

inline void parse_gtdt(const uint8_t* tbl, uint32_t len, AcpiInfo& out) {
    if (len < 72u) return;
    out.gtdt_el1_irq = rd32(tbl + 56u);
    out.gtdt_virt_irq = rd32(tbl + 64u);
}

inline void parse_rhct(const uint8_t* tbl, uint32_t len, AcpiInfo& out) {
    if (len < 48u) return;
    out.rhct_timebase_hz = rd64(tbl + 40u);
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
        if (memcmp(p, "RSD PTR ", 8) == 0) {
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

// Finds the ACPI 2.0 RSDP physical address from a UEFI EFI_SYSTEM_TABLE (64-bit).
inline uint64_t acpi_find_rsdp_efi(uint64_t systab_pa, uintptr_t direct_base = 0) {
    if (!systab_pa) return 0;
    const auto* st = reinterpret_cast<const uint8_t*>(direct_base + static_cast<uintptr_t>(systab_pa));
    // EFI_SYSTEM_TABLE_SIGNATURE = "IBI SYST" (0x5453595320494249)
    if (acpi_detail::rd64(st) != 0x5453595320494249ULL) return 0;
    const uint64_t num_entries = acpi_detail::rd64(st + 104u);
    const uint64_t cfg_pa = acpi_detail::rd64(st + 112u);
    if (!cfg_pa || num_entries == 0 || num_entries > 256u) return 0;
    const auto* entries = reinterpret_cast<const uint8_t*>(direct_base + static_cast<uintptr_t>(cfg_pa));
    // EFI_ACPI_20_TABLE_GUID = {8868e871-e4f1-11d3-bc22-0080c73c8881}
    constexpr uint64_t kGuid20Lo = 0x11d3e4f18868e871ULL;
    constexpr uint64_t kGuid20Hi = 0x81883cc7800022bcULL;
    // ACPI_TABLE_GUID (1.0) = {eb9d2d30-2d88-11d3-9a16-0090273fc14d}
    constexpr uint64_t kGuid10Lo = 0x11d32d88eb9d2d30ULL;
    constexpr uint64_t kGuid10Hi = 0x4dc13f279000169aULL;
    uint64_t rsdp10 = 0;
    for (uint64_t i = 0; i < num_entries; ++i) {
        const uint8_t* e = entries + i * 24u;
        const uint64_t lo = acpi_detail::rd64(e);
        const uint64_t hi = acpi_detail::rd64(e + 8u);
        const uint64_t tbl = acpi_detail::rd64(e + 16u);
        if (lo == kGuid20Lo && hi == kGuid20Hi && tbl) return tbl;
        if (lo == kGuid10Lo && hi == kGuid10Hi && tbl) rsdp10 = tbl;
    }
    return rsdp10;
}

// Parses ACPI RSDP -> XSDT/RSDT -> MADT/FADT/MCFG/HPET/SPCR/GTDT/RHCT + DSDT AML into `out`.
inline bool acpi_parse_tables(uint64_t rsdp_pa, uint64_t max_phys, AcpiInfo& out, uintptr_t direct_base = 0) {
    out = AcpiInfo{};
    if (rsdp_pa == 0 || rsdp_pa >= max_phys || max_phys - rsdp_pa < 20ULL) return false;
    const auto* rsdp = reinterpret_cast<const uint8_t*>(direct_base + static_cast<uintptr_t>(rsdp_pa));
    if (memcmp(rsdp, "RSD PTR ", 8) != 0) {
        return false;
    }
    if (!acpi_detail::checksum_ok(rsdp, 20u)) return false;

    const uint8_t rev = rsdp[15u];
    out.revision = rev, out.rsdp = rsdp_pa;
    uint64_t sdt_pa = acpi_detail::rd32(rsdp + 16u);
    bool use_xsdt = false;
    if (rev >= 2u && max_phys - rsdp_pa >= 36ULL && acpi_detail::checksum_ok(rsdp, 36u)) {
        const uint64_t xsdt = acpi_detail::rd64(rsdp + 24u);
        if (xsdt != 0 && xsdt < max_phys && max_phys - xsdt >= 36ULL) {
            sdt_pa = xsdt;
            use_xsdt = true;
        }
    }
    if (sdt_pa == 0 || sdt_pa >= max_phys || max_phys - sdt_pa < 36ULL) return false;
    const auto* sdt = reinterpret_cast<const uint8_t*>(direct_base + static_cast<uintptr_t>(sdt_pa));
    const uint32_t sdt_len = acpi_detail::rd32(sdt + 4u);
    if (sdt_len < 36u || sdt_len > 65536u || sdt_len > max_phys - sdt_pa) return false;
    if (!acpi_detail::checksum_ok(sdt, sdt_len)) return false;

    const uint32_t esz = use_xsdt ? 8u : 4u;
    const uint32_t cnt = (sdt_len - 36u) / esz;
    for (uint32_t i = 0; i < cnt; ++i) {
        const uint64_t tpa = use_xsdt ? acpi_detail::rd64(sdt + 36u + i * 8u)
                                      : static_cast<uint64_t>(acpi_detail::rd32(sdt + 36u + i * 4u));
        if (tpa == 0 || tpa >= max_phys || max_phys - tpa < 36ULL) continue;
        const auto* tbl = reinterpret_cast<const uint8_t*>(direct_base + static_cast<uintptr_t>(tpa));
        const uint32_t tlen = acpi_detail::rd32(tbl + 4u);
        if (tlen < 36u || tlen > 65536u || tlen > max_phys - tpa) continue;
        if (!acpi_detail::checksum_ok(tbl, tlen)) continue;
        if (acpi_detail::sig_eq(tbl, "APIC")) {
            acpi_detail::parse_madt(tbl, tlen, out);
        } else if (acpi_detail::sig_eq(tbl, "FACP")) {
            acpi_detail::parse_fadt(tbl, tlen, max_phys, out, direct_base);
        } else if (acpi_detail::sig_eq(tbl, "MCFG")) {
            acpi_detail::parse_mcfg(tbl, tlen, out);
        } else if (acpi_detail::sig_eq(tbl, "SPCR")) {
            acpi_detail::parse_spcr(tbl, tlen, out);
        } else if (acpi_detail::sig_eq(tbl, "GTDT")) {
            acpi_detail::parse_gtdt(tbl, tlen, out);
        } else if (acpi_detail::sig_eq(tbl, "RHCT")) {
            acpi_detail::parse_rhct(tbl, tlen, out);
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
    out.valid = (out.lapic_base != 0 || out.ecam_base != 0 || out.pm1a_cnt != 0 || out.hpet_base != 0 ||
                 out.gicd_base != 0 || out.plic_base != 0 || out.aplic_base != 0 || out.spcr_valid ||
                 out.rhct_timebase_hz != 0);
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

// Re-enables the HPET main counter after hardware reset (e.g. ACPI S3 resume).
inline void hpet_resume(HpetState& hpet) {
    if (!hpet.active || hpet.base == 0u) return;
    auto* regs = reinterpret_cast<volatile uint32_t*>(hpet.base);
    const uint32_t cfg = regs[0x10u / 4u];
    regs[0x10u / 4u] = (cfg & ~2u) | 1u;
    hpet.halves = regs[0xF0u / 4u] >> 31;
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
    if (delta_hpet == 0ULL || hpet.freq_hz == 0ULL) return 1u;
    // Any delta >= 1 second exceeds the maximum 16-bit PIT period (~54.9 ms).
    if (delta_hpet >= hpet.freq_hz) return 65535u;
    uint64_t pit = 0ULL;
    if (hpet.freq_hz <= 0xFFFFFFFFULL) {
        pit = (delta_hpet * hw::kPitBaseHz) / hpet.freq_hz;
    } else {
        // Fallback for hypothetical >4.29 GHz HPET: scale down by 1000.
        const uint64_t khz = hpet.freq_hz / 1000u;
        pit = ((delta_hpet / 1000u) * hw::kPitBaseHz) / (khz ? khz : 1u);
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
