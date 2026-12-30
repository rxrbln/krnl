// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Shared VirtIO ring descriptors and transport (MMIO v2, PCI legacy IO/MMIO, PCI modern 1.0).
#pragma once

#include <stdint.h>

#include "abi/endian.h"
#include "abi/pci.h"
#include "common/hwio.h"
#include "common/pci_client.h"
#include "hw/virtio.h"

namespace usr {

constexpr uint32_t kVirtioMagicVal      = 0x74726976u;

// MMIO v2 register offsets
constexpr uintptr_t kVirtioMmioMagic         = 0x000;
constexpr uintptr_t kVirtioMmioVersion       = 0x004;
constexpr uintptr_t kVirtioMmioDeviceId      = 0x008;
constexpr uintptr_t kVirtioMmioDevFeat       = 0x010;
constexpr uintptr_t kVirtioMmioDevFeatSel    = 0x014;
constexpr uintptr_t kVirtioMmioDrvFeat       = 0x020;
constexpr uintptr_t kVirtioMmioDrvFeatSel    = 0x024;
constexpr uintptr_t kVirtioMmioQueueSel      = 0x030;
constexpr uintptr_t kVirtioMmioQueueNumMax   = 0x034;
constexpr uintptr_t kVirtioMmioQueueNum      = 0x038;
constexpr uintptr_t kVirtioMmioQueueReady    = 0x044;
constexpr uintptr_t kVirtioMmioQueueNotify   = 0x050;
constexpr uintptr_t kVirtioMmioIsr           = 0x060;
constexpr uintptr_t kVirtioMmioIsrAck        = 0x064;
constexpr uintptr_t kVirtioMmioStatus        = 0x070;
constexpr uintptr_t kVirtioMmioQueueDescLow  = 0x080;
constexpr uintptr_t kVirtioMmioQueueDescHigh = 0x084;
constexpr uintptr_t kVirtioMmioQueueDrvLow   = 0x090;
constexpr uintptr_t kVirtioMmioQueueDrvHigh  = 0x094;
constexpr uintptr_t kVirtioMmioQueueDevLow   = 0x0A0;
constexpr uintptr_t kVirtioMmioQueueDevHigh  = 0x0A4;
constexpr uintptr_t kVirtioMmioConfig        = 0x100;

using hw::kVirtioStatusAck, hw::kVirtioStatusDriver, hw::kVirtioStatusDriverOk, hw::kVirtioStatusFeaturesOk;
using hw::kVringDescFNext, hw::kVringDescFWrite;
using hw::VirtqDesc, hw::VirtqUsedElem;

enum class VirtioBus : uint8_t { kMmioV2, kPciLegacyIo, kPciLegacyMmio, kPciModern };

// Unified VirtIO transport register accessor supporting MMIO v2, PCI legacy (I/O & MMIO), and PCI modern (1.0).
struct VirtioTransport {
    VirtioBus bus = VirtioBus::kMmioV2;
    uintptr_t base = 0;         // MMIO base, legacy BAR0 VA, or modern common_cfg VA
    uintptr_t notify_base = 0;  // modern notify BAR VA + notify_off
    uint32_t  notify_mult = 0;  // modern notify_off_multiplier
    uintptr_t isr_va = 0;       // modern ISR VA
    uintptr_t dev_va = 0;       // modern device config VA
    uint16_t  io_port = 0;      // legacy I/O BAR0 port

    bool init_mmio_v2(uintptr_t mmio_va, uint32_t expected_dev_id) {
        if (!mmio_va) return false;
        if (mmio_r32(mmio_va + kVirtioMmioMagic) != kVirtioMagicVal ||
            mmio_r32(mmio_va + kVirtioMmioVersion) != 2u ||
            mmio_r32(mmio_va + kVirtioMmioDeviceId) != expected_dev_id) return false;
        bus = VirtioBus::kMmioV2;
        base = mmio_va;
        return true;
    }

    void init_pci_legacy_mmio(uintptr_t mmio_va) {
        bus = VirtioBus::kPciLegacyMmio;
        base = mmio_va;
    }

    void init_pci_legacy_io(uint16_t port) {
        bus = VirtioBus::kPciLegacyIo;
        io_port = port;
    }

    bool init_pci_modern(const abi::PciDevInfo& pinfo, uintptr_t bar_va) {
        if (!pinfo.virtio.valid || !bar_va) return false;
        bus = VirtioBus::kPciModern;
        base = bar_va + pinfo.virtio.common_off;
        notify_base = bar_va + pinfo.virtio.notify_off;
        notify_mult = pinfo.virtio.notify_mult;
        isr_va = bar_va + pinfo.virtio.isr_off;
        dev_va = bar_va + pinfo.virtio.dev_off;
        return true;
    }

    bool is_modern_or_mmio() const { return bus == VirtioBus::kMmioV2 || bus == VirtioBus::kPciModern; }

    // Byte order of the queues and the drivers' headers: little endian, with legacy devices the CPU's own.
    template <typename T> T ord(T v) const {
        if (!is_modern_or_mmio()) return v;
        if constexpr (sizeof(T) == 8) return abi::cpu_to_le64(v);
        else if constexpr (sizeof(T) == 4) return abi::cpu_to_le32(v);
        else return abi::cpu_to_le16(v);
    }
    void describe(volatile VirtqDesc& d, uint64_t addr, uint32_t len, uint16_t flags = 0, uint16_t next = 0) const {
        d.addr  = ord(addr);
        d.len   = ord(len);
        d.flags = ord(flags);
        d.next  = ord(next);
    }

    uint8_t status() const {
        switch (bus) {
        case VirtioBus::kMmioV2:        return static_cast<uint8_t>(mmio_r32(base + kVirtioMmioStatus));
        case VirtioBus::kPciModern:     return mmio_r8(base + hw::kVirtioCommonStatus);
        case VirtioBus::kPciLegacyMmio: return mmio_r8(base + hw::kVirtioLegacyStatus);
        case VirtioBus::kPciLegacyIo:
#if defined(__i386__) || defined(__x86_64__)
            return inb(static_cast<uint16_t>(io_port + hw::kVirtioLegacyStatus));
#else
            return 0;
#endif
        }
        return 0;
    }

    void set_status(uint8_t s) const {
        switch (bus) {
        case VirtioBus::kMmioV2:        mmio_w32(base + kVirtioMmioStatus, s); break;
        case VirtioBus::kPciModern:     mmio_w8(base + hw::kVirtioCommonStatus, s); break;
        case VirtioBus::kPciLegacyMmio: mmio_w8(base + hw::kVirtioLegacyStatus, s); break;
        case VirtioBus::kPciLegacyIo:
#if defined(__i386__) || defined(__x86_64__)
            outb(static_cast<uint16_t>(io_port + hw::kVirtioLegacyStatus), s);
#endif
            break;
        }
        io_mb();
    }

    void reset() const { set_status(0); }

    uint32_t dev_features(uint32_t sel = 0) const {
        switch (bus) {
        case VirtioBus::kMmioV2:
            mmio_w32(base + kVirtioMmioDevFeatSel, sel);
            return mmio_r32(base + kVirtioMmioDevFeat);
        case VirtioBus::kPciModern:
            mmio_le_w32(base + hw::kVirtioCommonDevFeatureSel, sel);
            return mmio_le_r32(base + hw::kVirtioCommonDevFeature);
        case VirtioBus::kPciLegacyMmio:
            return sel == 0 ? mmio_le_r32(base + hw::kVirtioLegacyDevFeatures) : 0u;
        case VirtioBus::kPciLegacyIo:
#if defined(__i386__) || defined(__x86_64__)
            return sel == 0 ? inl(static_cast<uint16_t>(io_port + hw::kVirtioLegacyDevFeatures)) : 0u;
#else
            return 0;
#endif
        }
        return 0;
    }

    void set_drv_features(uint32_t sel, uint32_t val) const {
        switch (bus) {
        case VirtioBus::kMmioV2:
            mmio_w32(base + kVirtioMmioDrvFeatSel, sel);
            mmio_w32(base + kVirtioMmioDrvFeat, val);
            break;
        case VirtioBus::kPciModern:
            mmio_le_w32(base + hw::kVirtioCommonDrvFeatureSel, sel);
            mmio_le_w32(base + hw::kVirtioCommonDrvFeature, val);
            break;
        case VirtioBus::kPciLegacyMmio:
            if (sel == 0) mmio_le_w32(base + hw::kVirtioLegacyDrvFeatures, val);
            break;
        case VirtioBus::kPciLegacyIo:
#if defined(__i386__) || defined(__x86_64__)
            if (sel == 0) outl(static_cast<uint16_t>(io_port + hw::kVirtioLegacyDrvFeatures), val);
#endif
            break;
        }
    }

    // Negotiates low-32 feature bits (plus VIRTIO_F_VERSION_1 on modern/MMIO v2 when set_version1=true).
    bool negotiate(uint32_t drv_feat0, bool set_version1 = true) const {
        set_status(kVirtioStatusAck | kVirtioStatusDriver);
        set_drv_features(0, drv_feat0);
        if (is_modern_or_mmio()) {
            if (set_version1) set_drv_features(1, 1u);
            set_status(kVirtioStatusAck | kVirtioStatusDriver | kVirtioStatusFeaturesOk);
            return (status() & kVirtioStatusFeaturesOk) != 0;
        }
        return true;
    }

    void driver_ok() const {
        set_status(is_modern_or_mmio()
                       ? (kVirtioStatusAck | kVirtioStatusDriver | kVirtioStatusFeaturesOk | kVirtioStatusDriverOk)
                       : (kVirtioStatusAck | kVirtioStatusDriver | kVirtioStatusDriverOk));
    }

    uint16_t queue_max(uint16_t q) const {
        switch (bus) {
        case VirtioBus::kMmioV2:
            mmio_w32(base + kVirtioMmioQueueSel, q);
            return static_cast<uint16_t>(mmio_r32(base + kVirtioMmioQueueNumMax));
        case VirtioBus::kPciModern:
            mmio_le_w16(base + hw::kVirtioCommonQueueSel, q);
            return mmio_le_r16(base + hw::kVirtioCommonQueueSize);
        case VirtioBus::kPciLegacyMmio:
            mmio_le_w16(base + hw::kVirtioLegacyQueueSel, q);
            return mmio_le_r16(base + hw::kVirtioLegacyQueueSize);
        case VirtioBus::kPciLegacyIo:
#if defined(__i386__) || defined(__x86_64__)
            outw(static_cast<uint16_t>(io_port + hw::kVirtioLegacyQueueSel), q);
            return inw(static_cast<uint16_t>(io_port + hw::kVirtioLegacyQueueSize));
#else
            return 0;
#endif
        }
        return 0;
    }

    // Programs split virtqueue addresses and enables the queue (returns modern notify VA if kPciModern).
    uintptr_t setup_queue(uint16_t q, uint16_t qsz, uint64_t desc_pa, uint64_t avail_pa, uint64_t used_pa) const {
        switch (bus) {
        case VirtioBus::kMmioV2:
            mmio_w32(base + kVirtioMmioQueueSel, q);
            mmio_w32(base + kVirtioMmioQueueNum, qsz);
            mmio_w32(base + kVirtioMmioQueueDescLow,  static_cast<uint32_t>(desc_pa));
            mmio_w32(base + kVirtioMmioQueueDescHigh, static_cast<uint32_t>(desc_pa >> 32));
            mmio_w32(base + kVirtioMmioQueueDrvLow,   static_cast<uint32_t>(avail_pa));
            mmio_w32(base + kVirtioMmioQueueDrvHigh,  static_cast<uint32_t>(avail_pa >> 32));
            mmio_w32(base + kVirtioMmioQueueDevLow,   static_cast<uint32_t>(used_pa));
            mmio_w32(base + kVirtioMmioQueueDevHigh,  static_cast<uint32_t>(used_pa >> 32));
            mmio_w32(base + kVirtioMmioQueueReady, 1u);
            return 0;
        case VirtioBus::kPciModern: {
            mmio_le_w16(base + hw::kVirtioCommonQueueSel, q);
            mmio_le_w16(base + hw::kVirtioCommonQueueSize, qsz);
            const uint16_t noff = mmio_le_r16(base + hw::kVirtioCommonQueueNotify);
            mmio_le_w32(base + hw::kVirtioCommonQueueDesc, static_cast<uint32_t>(desc_pa));
            mmio_le_w32(base + hw::kVirtioCommonQueueDesc + 4u, static_cast<uint32_t>(desc_pa >> 32));
            mmio_le_w32(base + hw::kVirtioCommonQueueAvail, static_cast<uint32_t>(avail_pa));
            mmio_le_w32(base + hw::kVirtioCommonQueueAvail + 4u, static_cast<uint32_t>(avail_pa >> 32));
            mmio_le_w32(base + hw::kVirtioCommonQueueUsed, static_cast<uint32_t>(used_pa));
            mmio_le_w32(base + hw::kVirtioCommonQueueUsed + 4u, static_cast<uint32_t>(used_pa >> 32));
            mmio_le_w16(base + hw::kVirtioCommonQueueEnable, 1u);
            return notify_base + static_cast<uintptr_t>(noff) * notify_mult;
        }
        case VirtioBus::kPciLegacyMmio:
            mmio_le_w16(base + hw::kVirtioLegacyQueueSel, q);
            mmio_le_w32(base + hw::kVirtioLegacyQueuePfn, static_cast<uint32_t>(desc_pa >> 12));
            return 0;
        case VirtioBus::kPciLegacyIo:
#if defined(__i386__) || defined(__x86_64__)
            outw(static_cast<uint16_t>(io_port + hw::kVirtioLegacyQueueSel), q);
            outl(static_cast<uint16_t>(io_port + hw::kVirtioLegacyQueuePfn), static_cast<uint32_t>(desc_pa >> 12));
#endif
            return 0;
        }
        return 0;
    }

    void notify(uint16_t q, uintptr_t modern_notify_va = 0) const {
        switch (bus) {
        case VirtioBus::kMmioV2:        mmio_w32(base + kVirtioMmioQueueNotify, q); break;
        case VirtioBus::kPciModern:     mmio_le_w16(modern_notify_va, q); break;
        case VirtioBus::kPciLegacyMmio: mmio_le_w16(base + hw::kVirtioLegacyNotify, q); break;
        case VirtioBus::kPciLegacyIo:
#if defined(__i386__) || defined(__x86_64__)
            outw(static_cast<uint16_t>(io_port + hw::kVirtioLegacyNotify), q);
#endif
            break;
        }
    }

    void ack_isr() const {
        switch (bus) {
        case VirtioBus::kMmioV2: {
            const uint32_t isr = mmio_r32(base + kVirtioMmioIsr);
            if (isr != 0) mmio_w32(base + kVirtioMmioIsrAck, isr);
            break;
        }
        case VirtioBus::kPciModern:     (void)mmio_r8(isr_va); break;
        case VirtioBus::kPciLegacyMmio: (void)mmio_r8(base + hw::kVirtioLegacyIsr); break;
        case VirtioBus::kPciLegacyIo:
#if defined(__i386__) || defined(__x86_64__)
            (void)inb(static_cast<uint16_t>(io_port + hw::kVirtioLegacyIsr));
#endif
            break;
        }
    }

    uint8_t cfg_r8(uint32_t off) const {
        switch (bus) {
        case VirtioBus::kMmioV2:        return mmio_r8(base + kVirtioMmioConfig + off);
        case VirtioBus::kPciLegacyMmio: return mmio_r8(base + hw::kVirtioLegacyConfig + off);
        case VirtioBus::kPciLegacyIo:
#if defined(__i386__) || defined(__x86_64__)
            return inb(static_cast<uint16_t>(io_port + hw::kVirtioLegacyConfig + off));
#else
            return 0;
#endif
        case VirtioBus::kPciModern:     return mmio_r8(dev_va + off);
        }
        return 0;
    }

    // A field of the configuration: a legacy device has it in the CPU's byte order, the others in little endian.
    template <typename T> T cfg(uint32_t off) const {
        const bool big = abi::is_big_endian() && !is_modern_or_mmio();
        uint64_t v = 0;
        for (uint32_t i = 0; i < sizeof(T); ++i) v |= static_cast<uint64_t>(cfg_r8(off + i)) << 8u * (big ? sizeof(T) - 1u - i : i);
        return static_cast<T>(v);
    }
};

} // namespace usr
