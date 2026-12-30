// AMD-Vi (IOMMU) ACPI IVRS parser, command/event rings, and 4-level I/O page tables
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/hal.h"

namespace hal::x86 {

// Walk ACPI IVRS table and invoke f(mmio_base, dev_id, pci_seg) for each IVHD unit.
template <class F>
inline void ivrs_units(const uint8_t* ivrs, uint32_t len, F&& f) {
    // IVRS header is 48 bytes (36-byte ACPI SDT + 4-byte IVinfo + 8-byte reserved).
    for (uint32_t off = 48u; ivrs && off + 4u <= len;) {
        const uint8_t* e = ivrs + off;
        const uint8_t type = e[0];
        const uint16_t elen = static_cast<uint16_t>(e[2]) | (static_cast<uint16_t>(e[3]) << 8);
        if (elen < 4u || off + elen > len) break;
        // IVHD types: 0x10 (legacy), 0x11 (EFR), 0x40 (EFR + ACPI HID)
        if ((type == 0x10u || type == 0x11u || type == 0x40u) && elen >= 24u) {
            const uint16_t dev_id = static_cast<uint16_t>(e[4]) | (static_cast<uint16_t>(e[5]) << 8);
            uint64_t base = 0;
            for (int i = 0; i < 8; ++i) base |= static_cast<uint64_t>(e[8 + i]) << (i * 8);
            const uint16_t seg = static_cast<uint16_t>(e[16]) | (static_cast<uint16_t>(e[17]) << 8);
            if (base != 0u) f(base, dev_id, seg);
        }
        off += elen;
    }
}

// Walk ACPI IVRS IVMD (unity-mapped memory) entries: f(start_pa, length, flags, dev_id).
template <class F>
inline void ivrs_ivmds(const uint8_t* ivrs, uint32_t len, F&& f) {
    for (uint32_t off = 48u; ivrs && off + 4u <= len;) {
        const uint8_t* e = ivrs + off;
        const uint8_t type = e[0];
        const uint8_t flags = e[1];
        const uint16_t elen = static_cast<uint16_t>(e[2]) | (static_cast<uint16_t>(e[3]) << 8);
        if (elen < 4u || off + elen > len) break;
        if ((type == 0x20u || type == 0x21u || type == 0x22u) && elen >= 32u) {
            const uint16_t dev_id = static_cast<uint16_t>(e[4]) | (static_cast<uint16_t>(e[5]) << 8);
            uint64_t start = 0, mlen = 0;
            for (int i = 0; i < 8; ++i) start |= static_cast<uint64_t>(e[16 + i]) << (i * 8);
            for (int i = 0; i < 8; ++i) mlen |= static_cast<uint64_t>(e[24 + i]) << (i * 8);
            if (mlen != 0u) f(start, mlen, flags, dev_id);
        }
        off += elen;
    }
}

struct AmdIommu {
    static constexpr size_t   kMaxUnits      = 4u;
    static constexpr size_t   kMaxDomains    = 16u;
    static constexpr size_t   kMaxDomainBdfs = 32u;
    static constexpr size_t   kDevTabBdfs    = 4096u; // buses 0..15 (4096 * 32B = 128 KiB)
    static constexpr size_t   kDevTabBytes   = kDevTabBdfs * 32u;
    static constexpr uint32_t kCmdRingBytes  = 4096u; // 256 * 16B commands (size code 8)
    static constexpr uint32_t kEvtRingBytes  = 4096u; // 256 * 16B events (size code 8)

    // MMIO register offsets (AMD I/O Virtualization Technology Specification)
    static constexpr uintptr_t kRegDevTabBase  = 0x0000u;
    static constexpr uintptr_t kRegCmdBufBase  = 0x0008u;
    static constexpr uintptr_t kRegEvtLogBase  = 0x0010u;
    static constexpr uintptr_t kRegControl     = 0x0018u;
    static constexpr uintptr_t kRegCmdHead     = 0x2000u;
    static constexpr uintptr_t kRegCmdTail     = 0x2008u;
    static constexpr uintptr_t kRegEvtHead     = 0x2010u;
    static constexpr uintptr_t kRegEvtTail     = 0x2018u;
    static constexpr uintptr_t kRegStatus      = 0x2020u;

    // Control register bits
    static constexpr uint64_t kCtlIommuEn      = 1ULL << 0;
    static constexpr uint64_t kCtlEvtLogEn     = 1ULL << 2;
    static constexpr uint64_t kCtlCmdBufEn     = 1ULL << 12;

    // Command opcodes (bits [31:28] of dword 1)
    static constexpr uint32_t kCmdCompWait     = 0x1u;
    static constexpr uint32_t kCmdInvalDevTab  = 0x2u;
    static constexpr uint32_t kCmdInvalPages   = 0x3u;
    static constexpr uint32_t kCmdInvalAll     = 0x8u;

    // AMD-Vi PTE bits (4-level host page table)
    static constexpr uint64_t kPtePresent      = 1ULL << 0;
    static constexpr uint64_t kPteIr           = 1ULL << 61; // I/O Read
    static constexpr uint64_t kPteIw           = 1ULL << 62; // I/O Write
    static constexpr uint64_t kPteAddrMask     = 0x000FFFFFFFFFF000ULL;

    struct Unit {
        uint64_t mmio = 0;
        uint16_t dev_id = 0;
        uint16_t seg = 0;
        bool     active = false;
        uint32_t cmd_tail = 0;
        uint32_t evt_head = 0;
        uint8_t* cmd_buf = nullptr;
        uint8_t* evt_log = nullptr;
        volatile uint64_t* comp_word = nullptr;
    };

    struct Domain {
        bool     used = false;
        uint16_t id = 0;
        uint64_t root_pa = 0;
        uint32_t mapped_pages = 0;
        uint32_t bdf_count = 0;
        uint16_t bdfs[kMaxDomainBdfs]{};
    };

    Unit     units[kMaxUnits]{};
    size_t   unit_count = 0;
    Domain   domains[kMaxDomains]{};
    uint32_t ivmd_count = 0;
    static constexpr uint32_t kIoPageFault = 2;
    IommuFaultLog fault_log{};
    uint32_t faults = 0;
    uint16_t last_fault_bdf = 0;
    uint64_t last_fault_addr = 0;
    bool     ready = false;

    uint8_t* devtab = nullptr;
    uintptr_t phys_base = 0;

    PhysAddr (*alloc_page)() = nullptr;
    void (*free_page)(PhysAddr) = nullptr;

    template <class T> T* at(uint64_t pa) const { return reinterpret_cast<T*>(phys_base + static_cast<uintptr_t>(pa)); }

    static inline uint64_t rd64(uint64_t base, uintptr_t off) {
        return *reinterpret_cast<const volatile uint64_t*>(static_cast<uintptr_t>(base + off));
    }
    static inline void wr64(uint64_t base, uintptr_t off, uint64_t v) {
        *reinterpret_cast<volatile uint64_t*>(static_cast<uintptr_t>(base + off)) = v;
    }

    // Write a 256-bit Device Table Entry for bdf.
    void write_dte(uint16_t bdf, uint64_t q0, uint64_t q1, uint64_t q2 = 0, uint64_t q3 = 0) {
        if (!devtab || bdf >= kDevTabBdfs) return;
        auto* dte = reinterpret_cast<volatile uint64_t*>(devtab + static_cast<size_t>(bdf) * 32u);
        dte[1] = q1;
        dte[2] = q2;
        dte[3] = q3;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        dte[0] = q0;
    }

    // Mode 0 passes DMA addresses through. TV must be set for IR and IW to grant access.
    void set_dte_passthrough(uint16_t bdf) {
        const uint64_t q0 = (1ULL << 0) | (1ULL << 1) | (1ULL << 61) | (1ULL << 62);
        write_dte(bdf, q0, 0, 0, 0);
    }

    // Blocking DTE: V=1 (bit 0), TV=1 (bit 1), Mode=0 (bits 11:9), IR=0 (bit 61), IW=0 (bit 62).
    void set_dte_blocked(uint16_t bdf) {
        const uint64_t q0 = (1ULL << 0) | (1ULL << 1);
        write_dte(bdf, q0, 0, 0, 0);
    }

    // Translating DTE: V=1, TV=1, Mode=4 (4-level), HostPageTableRoot, IR=1, IW=1, DomainID.
    void set_dte_domain(uint16_t bdf, uint16_t dom_id, uint64_t root_pa) {
        const uint64_t q0 = (1ULL << 0) | (1ULL << 1) | (4ULL << 9) |
                            (root_pa & kPteAddrMask) | (1ULL << 61) | (1ULL << 62);
        const uint64_t q1 = static_cast<uint64_t>(dom_id);
        write_dte(bdf, q0, q1, 0, 0);
    }

    bool push_cmd(Unit& u, uint32_t w0, uint32_t w1, uint32_t w2, uint32_t w3) {
        if (!u.active || !u.cmd_buf) return false;
        const uint32_t next_tail = (u.cmd_tail + 16u) & (kCmdRingBytes - 1u);
        for (uint32_t spin = 0; spin < 200000u; ++spin) {
            const uint32_t head = static_cast<uint32_t>(rd64(u.mmio, kRegCmdHead) & (kCmdRingBytes - 1u));
            if (head != next_tail) break;
            if (spin + 1u == 200000u) return false;
            asm volatile("pause");
        }
        auto* slot = reinterpret_cast<volatile uint32_t*>(u.cmd_buf + u.cmd_tail);
        slot[0] = w0;
        slot[1] = w1;
        slot[2] = w2;
        slot[3] = w3;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        u.cmd_tail = next_tail;
        wr64(u.mmio, kRegCmdTail, u.cmd_tail);
        return true;
    }

    bool completion_wait(Unit& u) {
        if (!u.active || !u.comp_word) return false;
        *u.comp_word = 0;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        const uint64_t pa = reinterpret_cast<uintptr_t>(u.comp_word);
        // COMPLETION_WAIT: S=1 (bit 0, store), address in w0[31:3] + w1[19:0], data in w2..w3.
        const uint32_t w0 = static_cast<uint32_t>(pa & ~7ULL) | 1u;
        const uint32_t w1 = (kCmdCompWait << 28) | static_cast<uint32_t>((pa >> 32) & 0xFFFFFu);
        if (!push_cmd(u, w0, w1, 1u, 0u)) return false;
        for (uint32_t spin = 0; spin < 200000u; ++spin) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (*u.comp_word != 0) return true;
            asm volatile("pause");
        }
        return false;
    }

    void inval_all() {
        for (size_t i = 0; i < unit_count; ++i) {
            if (!units[i].active) continue;
            if (push_cmd(units[i], 0, kCmdInvalAll << 28, 0, 0)) (void)completion_wait(units[i]);
        }
    }

    void inval_devtab(uint16_t bdf) {
        for (size_t i = 0; i < unit_count; ++i) {
            if (!units[i].active) continue;
            if (push_cmd(units[i], bdf, kCmdInvalDevTab << 28, 0, 0)) (void)completion_wait(units[i]);
        }
    }

    void inval_pages(uint16_t dom_id, uint64_t iova, bool all = false) {
        const uint32_t w1 = (kCmdInvalPages << 28) | static_cast<uint32_t>(dom_id);
        const uint64_t addr = all ? 0x7FFFFFFFFFFFF000ULL : (iova & ~0xFFFULL);
        const uint32_t w2 = static_cast<uint32_t>(addr) | (all ? 3u : 0u); // S=1 | PDE=1 for full-domain flush
        const uint32_t w3 = static_cast<uint32_t>(addr >> 32);
        for (size_t i = 0; i < unit_count; ++i) {
            if (!units[i].active) continue;
            if (push_cmd(units[i], 0, w1, w2, w3)) (void)completion_wait(units[i]);
        }
    }

    // cmd_mem: kMaxUnits * kCmdRingBytes, evt_mem: kMaxUnits * kEvtRingBytes, comp_mem: kMaxUnits qwords
    void init(const uint8_t* ivrs, uint32_t ivrs_len, uint64_t max_identity,
              uint8_t* devtab_mem, uint8_t* cmd_mem, uint8_t* evt_mem, volatile uint64_t* comp_mem,
              PhysAddr (*alloc_fn)(), void (*free_fn)(PhysAddr), uintptr_t phys_map = 0) {
        devtab = devtab_mem;
        phys_base = phys_map;
        alloc_page = alloc_fn;
        free_page = free_fn;
        unit_count = 0;
        ivmd_count = 0;
        ready = false;
        if (!ivrs || ivrs_len < 48u || !devtab || !cmd_mem || !evt_mem || !comp_mem) return;

        ivrs_units(ivrs, ivrs_len, [&](uint64_t base, uint16_t dev_id, uint16_t seg) {
            // Multiple IVHD formats can describe the same register block.
            // Give each physical IOMMU a single pair of command and event rings.
            for (size_t i = 0; i < unit_count; ++i)
                if (units[i].mmio == base) return;
            if (unit_count < kMaxUnits && base + 0x4000u <= max_identity) {
                const size_t idx = unit_count++;
                units[idx] = Unit{base, dev_id, seg, false, 0, 0,
                                  cmd_mem + idx * kCmdRingBytes,
                                  evt_mem + idx * kEvtRingBytes,
                                  comp_mem + idx};
            }
        });
        ivrs_ivmds(ivrs, ivrs_len, [&](uint64_t, uint64_t, uint8_t, uint16_t) { ++ivmd_count; });
        if (unit_count == 0) return;

        // Default all DTEs to passthrough so firmware/boot/legacy devices continue uninterrupted.
        for (uint16_t bdf = 0; bdf < kDevTabBdfs; ++bdf) set_dte_passthrough(bdf);
        memset(cmd_mem, 0, unit_count * kCmdRingBytes);
        memset(evt_mem, 0, unit_count * kEvtRingBytes);

        const uint64_t devtab_pa = reinterpret_cast<uintptr_t>(devtab);
        // Size encoding: DeviceTable size = (bytes / 4096) - 1 in bits [8:0]
        const uint64_t devtab_reg = (devtab_pa & kPteAddrMask) | ((kDevTabBytes / 4096u) - 1u);

        for (size_t i = 0; i < unit_count; ++i) {
            Unit& u = units[i];
            const uint64_t cmd_pa = reinterpret_cast<uintptr_t>(u.cmd_buf);
            const uint64_t evt_pa = reinterpret_cast<uintptr_t>(u.evt_log);
            // Command/Event ring size: log2(entries) in bits [59:56]; 256 entries -> 8
            const uint64_t cmd_reg = (cmd_pa & kPteAddrMask) | (8ULL << 56);
            const uint64_t evt_reg = (evt_pa & kPteAddrMask) | (8ULL << 56);
            // Disable cleanly before reprogramming base registers.
            wr64(u.mmio, kRegControl, 0);
            wr64(u.mmio, kRegDevTabBase, devtab_reg);
            wr64(u.mmio, kRegCmdBufBase, cmd_reg);
            wr64(u.mmio, kRegEvtLogBase, evt_reg);
            wr64(u.mmio, kRegCmdHead, 0);
            wr64(u.mmio, kRegCmdTail, 0);
            wr64(u.mmio, kRegEvtHead, 0);
            wr64(u.mmio, kRegEvtTail, 0);
            wr64(u.mmio, kRegStatus, 0);
            wr64(u.mmio, kRegControl, kCtlIommuEn | kCtlCmdBufEn | kCtlEvtLogEn);
            u.active = true;
            u.cmd_tail = 0;
            u.evt_head = 0;
            if (!push_cmd(u, 0, kCmdInvalAll << 28, 0, 0) || !completion_wait(u)) {
                // Roll back cleanly if hardware/emulator doesn't acknowledge command ring.
                wr64(u.mmio, kRegControl, 0);
                u.active = false;
            }
        }
        for (size_t i = 0; i < unit_count; ++i)
            if (units[i].active) ready = true;
    }

    // Re-program AMD-Vi hardware registers and re-enable translation after ACPI S3/S4 resume.
    void resume() {
        if (!ready || !devtab || unit_count == 0) return;
        const uint64_t devtab_pa = reinterpret_cast<uintptr_t>(devtab);
        const uint64_t devtab_reg = (devtab_pa & kPteAddrMask) | ((kDevTabBytes / 4096u) - 1u);
        for (size_t i = 0; i < unit_count; ++i) {
            Unit& u = units[i];
            if (!u.active || !u.cmd_buf || !u.evt_log) continue;
            memset(u.cmd_buf, 0, kCmdRingBytes);
            memset(u.evt_log, 0, kEvtRingBytes);
            const uint64_t cmd_reg = (reinterpret_cast<uintptr_t>(u.cmd_buf) & kPteAddrMask) | (8ULL << 56);
            const uint64_t evt_reg = (reinterpret_cast<uintptr_t>(u.evt_log) & kPteAddrMask) | (8ULL << 56);
            wr64(u.mmio, kRegControl, 0);
            wr64(u.mmio, kRegDevTabBase, devtab_reg);
            wr64(u.mmio, kRegCmdBufBase, cmd_reg);
            wr64(u.mmio, kRegEvtLogBase, evt_reg);
            wr64(u.mmio, kRegCmdHead, 0);
            wr64(u.mmio, kRegCmdTail, 0);
            wr64(u.mmio, kRegEvtHead, 0);
            wr64(u.mmio, kRegEvtTail, 0);
            wr64(u.mmio, kRegStatus, 0);
            wr64(u.mmio, kRegControl, kCtlIommuEn | kCtlCmdBufEn | kCtlEvtLogEn);
            u.cmd_tail = 0;
            u.evt_head = 0;
            if (!push_cmd(u, 0, kCmdInvalAll << 28, 0, 0) || !completion_wait(u)) {
                wr64(u.mmio, kRegControl, 0);
                u.active = false;
            }
        }
        bool any_active = false;
        for (size_t i = 0; i < unit_count; ++i) {
            if (units[i].active) any_active = true;
        }
        ready = any_active;
    }

    int32_t create_domain() {
        if (!ready || !alloc_page) return -1;
        for (size_t i = 0; i < kMaxDomains; ++i) {
            if (domains[i].used) continue;
            const PhysAddr root = alloc_page();
            if (!root) return -1;
            memset(at<void>(root), 0, 4096u);
            domains[i] = Domain{};
            domains[i].used = true;
            domains[i].id = static_cast<uint16_t>(i + 1u);
            domains[i].root_pa = static_cast<uint64_t>(root);
            return static_cast<int32_t>(i + 1u);
        }
        return -1;
    }

    bool is_device_attached(uint16_t bdf) const {
        for (size_t i = 0; i < kMaxDomains; ++i) {
            if (!domains[i].used) continue;
            for (uint32_t j = 0; j < domains[i].bdf_count; ++j)
                if (domains[i].bdfs[j] == bdf) return true;
        }
        return false;
    }

    void free_table_rec(uint64_t pa, int level) {
        if (!pa || !free_page) return;
        if (level > 1) {
            const auto* entries = at<const uint64_t>(pa);
            for (size_t i = 0; i < 512u; ++i) {
                if (entries[i] & kPtePresent) free_table_rec(entries[i] & kPteAddrMask, level - 1);
            }
        }
        free_page(static_cast<PhysAddr>(pa));
    }

    void destroy_domain(int32_t dom_id) {
        if (dom_id < 1 || static_cast<size_t>(dom_id) > kMaxDomains) return;
        Domain& d = domains[static_cast<size_t>(dom_id - 1)];
        if (!d.used) return;
        for (uint32_t i = 0; i < d.bdf_count; ++i) {
            set_dte_blocked(d.bdfs[i]);
            inval_devtab(d.bdfs[i]);
        }
        inval_pages(d.id, 0, true);
        free_table_rec(d.root_pa, 4);
        d = Domain{};
    }

    bool map_page(int32_t dom_id, uint64_t iova, uint64_t pa, bool read, bool write) {
        if (!ready || !alloc_page || dom_id < 1 || static_cast<size_t>(dom_id) > kMaxDomains) return false;
        if ((iova & 0xFFFULL) != 0 || (pa & 0xFFFULL) != 0 || (iova >> 48) != 0) return false;
        Domain& d = domains[static_cast<size_t>(dom_id - 1)];
        if (!d.used || !d.root_pa) return false;

        uint64_t tbl = d.root_pa;
        for (int level = 4; level > 1; --level) {
            const uint32_t idx = static_cast<uint32_t>((iova >> (12 + (level - 1) * 9)) & 511u);
            auto* entries = at<uint64_t>(tbl);
            if ((entries[idx] & kPtePresent) == 0) {
                const PhysAddr next = alloc_page();
                if (!next) return false;
                memset(at<void>(next), 0, 4096u);
                // NextLevel in bits [11:9] = level - 1, PR=1, IR=1, IW=1
                entries[idx] = (static_cast<uint64_t>(next) & kPteAddrMask) |
                               (static_cast<uint64_t>(level - 1) << 9) | kPtePresent | kPteIr | kPteIw;
            }
            tbl = entries[idx] & kPteAddrMask;
        }
        const uint32_t idx = static_cast<uint32_t>((iova >> 12) & 511u);
        auto* leaf = at<uint64_t>(tbl);
        const bool was_present = (leaf[idx] & kPtePresent) != 0;
        leaf[idx] = (pa & kPteAddrMask) | kPtePresent | (read ? kPteIr : 0ULL) | (write ? kPteIw : 0ULL);
        __atomic_thread_fence(__ATOMIC_RELEASE);
        if (was_present) inval_pages(d.id, iova, false);
        else ++d.mapped_pages;
        return true;
    }

    bool map_range(int32_t dom_id, uint64_t iova, uint64_t pa, size_t pages, bool read, bool write) {
        if (!ready || !alloc_page || dom_id < 1 || static_cast<size_t>(dom_id) > kMaxDomains) return false;
        Domain& d = domains[static_cast<size_t>(dom_id - 1)];
        if (!d.used || !d.root_pa) return false;
        if (pages == 0) return true;
        if ((iova & 0xFFFULL) != 0 || (pa & 0xFFFULL) != 0) return false;
        constexpr uint64_t kMaxIova48 = 1ULL << 48;
        if (iova >= kMaxIova48 || pages > (kMaxIova48 - iova) / 4096u || pages > (~uint64_t{0} - pa) / 4096u) return false;

        const uint64_t leaf_bits = kPtePresent | (read ? kPteIr : 0ULL) | (write ? kPteIw : 0ULL);
        bool overwritten = false;
        for (size_t p = 0; p < pages;) {
            const uint64_t cur_iova = iova + static_cast<uint64_t>(p) * 4096u;
            uint64_t tbl = d.root_pa;
            for (int level = 4; level > 1; --level) {
                const uint32_t idx = static_cast<uint32_t>((cur_iova >> (12 + (level - 1) * 9)) & 511u);
                auto* entries = at<uint64_t>(tbl);
                if ((entries[idx] & kPtePresent) == 0) {
                    const PhysAddr next = alloc_page();
                    if (!next) {
                        __atomic_thread_fence(__ATOMIC_RELEASE);
                        if (overwritten) inval_pages(d.id, 0, true);
                        return false;
                    }
                    memset(at<void>(next), 0, 4096u);
                    entries[idx] = (static_cast<uint64_t>(next) & kPteAddrMask) |
                                   (static_cast<uint64_t>(level - 1) << 9) | kPtePresent | kPteIr | kPteIw;
                }
                tbl = entries[idx] & kPteAddrMask;
            }
            auto* leaf = at<uint64_t>(tbl);
            uint32_t idx = static_cast<uint32_t>((cur_iova >> 12) & 511u);
            for (; idx < 512u && p < pages; ++idx, ++p) {
                const uint64_t cur_pa = pa + static_cast<uint64_t>(p) * 4096u;
                const bool was_present = (leaf[idx] & kPtePresent) != 0;
                leaf[idx] = (cur_pa & kPteAddrMask) | leaf_bits;
                if (was_present) overwritten = true;
                else ++d.mapped_pages;
            }
        }
        __atomic_thread_fence(__ATOMIC_RELEASE);
        if (overwritten) inval_pages(d.id, 0, true);
        return true;
    }

    bool unmap_page(int32_t dom_id, uint64_t iova) {
        if (!ready || dom_id < 1 || static_cast<size_t>(dom_id) > kMaxDomains) return false;
        if ((iova & 0xFFFULL) != 0 || (iova >> 48) != 0) return false;
        Domain& d = domains[static_cast<size_t>(dom_id - 1)];
        if (!d.used || !d.root_pa) return false;

        uint64_t tbl = d.root_pa;
        for (int level = 4; level > 1; --level) {
            const uint32_t idx = static_cast<uint32_t>((iova >> (12 + (level - 1) * 9)) & 511u);
            const auto* entries = at<const uint64_t>(tbl);
            if ((entries[idx] & kPtePresent) == 0) return false;
            tbl = entries[idx] & kPteAddrMask;
        }
        const uint32_t idx = static_cast<uint32_t>((iova >> 12) & 511u);
        auto* leaf = at<uint64_t>(tbl);
        if ((leaf[idx] & kPtePresent) == 0) return false;
        leaf[idx] = 0;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        if (d.mapped_pages > 0) --d.mapped_pages;
        inval_pages(d.id, iova, false);
        return true;
    }

    bool unmap_range(int32_t dom_id, uint64_t iova, size_t pages) {
        if (!ready || dom_id < 1 || static_cast<size_t>(dom_id) > kMaxDomains) return false;
        Domain& d = domains[static_cast<size_t>(dom_id - 1)];
        if (!d.used || !d.root_pa) return false;
        if (pages == 0) return true;
        if ((iova & 0xFFFULL) != 0) return false;
        constexpr uint64_t kMaxIova48 = 1ULL << 48;
        if (iova >= kMaxIova48 || pages > (kMaxIova48 - iova) / 4096u) return false;

        bool any = false;
        for (size_t p = 0; p < pages; ++p) {
            const uint64_t addr = iova + static_cast<uint64_t>(p) * 4096u;
            uint64_t tbl = d.root_pa;
            bool ok = true;
            for (int level = 4; level > 1; --level) {
                const uint32_t idx = static_cast<uint32_t>((addr >> (12 + (level - 1) * 9)) & 511u);
                const auto* entries = at<const uint64_t>(tbl);
                if ((entries[idx] & kPtePresent) == 0) {
                    ok = false;
                    break;
                }
                tbl = entries[idx] & kPteAddrMask;
            }
            if (!ok) continue;
            const uint32_t idx = static_cast<uint32_t>((addr >> 12) & 511u);
            auto* leaf = at<uint64_t>(tbl);
            if ((leaf[idx] & kPtePresent) == 0) continue;
            leaf[idx] = 0;
            if (d.mapped_pages > 0) --d.mapped_pages;
            any = true;
        }
        if (any) {
            __atomic_thread_fence(__ATOMIC_RELEASE);
            inval_pages(d.id, 0, true);
        }
        return true;
    }

    bool attach_device(int32_t dom_id, uint16_t bdf) {
        if (!ready || bdf >= kDevTabBdfs || dom_id < 1 || static_cast<size_t>(dom_id) > kMaxDomains) return false;
        if (is_device_attached(bdf)) return false;
        Domain& d = domains[static_cast<size_t>(dom_id - 1)];
        if (!d.used || d.bdf_count >= kMaxDomainBdfs) return false;
        d.bdfs[d.bdf_count++] = bdf;
        set_dte_domain(bdf, d.id, d.root_pa);
        inval_devtab(bdf);
        inval_pages(d.id, 0, true);
        return true;
    }

    void detach_device(uint16_t bdf) {
        if (!ready || bdf >= kDevTabBdfs) return;
        uint16_t dom_id = 0;
        for (size_t i = 0; i < kMaxDomains && dom_id == 0; ++i) {
            Domain& d = domains[i];
            if (!d.used) continue;
            for (uint32_t j = 0; j < d.bdf_count; ++j) {
                if (d.bdfs[j] != bdf) continue;
                d.bdfs[j] = d.bdfs[--d.bdf_count];
                dom_id = d.id;
                break;
            }
        }
        // A normal driver exit also calls detach in non-strict mode. No domain
        // owned this device, so preserve its current permissions across rebind.
        if (!dom_id) return;
        set_dte_blocked(bdf);
        inval_devtab(bdf);
        inval_pages(dom_id, 0, true);
    }

    // Keep the first eight requesters, even during a fault storm. Count
    // faults beyond the table without evicting an earlier device.
    void record_fault(uint16_t segment, uint16_t bdf, uint32_t info, uint64_t address) {
        if (faults != UINT32_MAX) ++faults;
        last_fault_bdf = bdf;
        last_fault_addr = address;
        for (auto& source : fault_log.sources) {
            if (source.count && (source.segment != segment || source.bdf != bdf)) continue;
            source.segment = segment;
            source.bdf = bdf;
            if (source.count != UINT32_MAX) ++source.count;
            source.info = info;
            source.address = address;
            return;
        }
        if (fault_log.untracked != UINT32_MAX) ++fault_log.untracked;
    }

    void poll_events() {
        if (!ready) return;
        for (size_t i = 0; i < unit_count; ++i) {
            Unit& u = units[i];
            if (!u.active || !u.evt_log) continue;
            const uint32_t tail = static_cast<uint32_t>(rd64(u.mmio, kRegEvtTail) & (kEvtRingBytes - 16u));
            while (u.evt_head != tail) {
                const auto* ev = reinterpret_cast<const volatile uint32_t*>(u.evt_log + u.evt_head);
                const uint32_t info = ev[1];
                if ((info >> 28) == kIoPageFault) {
                    const uint64_t address = ev[2] | (static_cast<uint64_t>(ev[3]) << 32);
                    record_fault(u.seg, static_cast<uint16_t>(ev[0]), info, address);
                }
                u.evt_head = (u.evt_head + 16u) & (kEvtRingBytes - 1u);
            }
            wr64(u.mmio, kRegEvtHead, u.evt_head);
        }
    }
};

} // namespace hal::x86
