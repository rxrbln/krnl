// Block device discovery and multi-disk probe dispatcher
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pci_client.h"
#include "common/read_all.h"
#include "drivers/blk_drv.h"
#include "scsi/scsi.h"

namespace blk {
namespace {

using PciProbe = BlkDev* (*)(abi::IoRing&, const abi::PciDevInfo&);

struct PciBlkDriverEntry {
    uint16_t vendor;
    uint16_t device;
    PciProbe probe;
};

constexpr PciBlkDriverEntry kPciBlkDrivers[] = {
    {abi::kPciVendVirtio, abi::kPciDevVirtioBlkLegacy, probe_virtio_blk_pci},
    {abi::kPciVendVirtio, abi::kPciDevVirtioBlkModern, probe_virtio_blk_pci},
    {abi::kPciVendVirtio, 0x1004u,                     scsi::probe_virtio_scsi_pci},
    {abi::kPciVendVirtio, 0x1048u,                     scsi::probe_virtio_scsi_pci},
    {0x1B36u,             0x0010u,                     probe_nvme_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelIch9Ahci,   probe_ahci_pci},
};

// Drivers by class and subclass, in their order; each looks at the device itself.
struct ClassDriver {
    const char* cls;
    PciProbe probe;
};

constexpr ClassDriver kControllers[] = {
    {"cls=01:06", probe_ahci_pci},
    {"cls=01:08", probe_nvme_pci},
    {"cls=01:00", scsi::probe_esp_pci},
    {"cls=01:00", scsi::probe_lsi53c8xx_pci},
    {"cls=01:00", scsi::probe_aic7xxx_pci},
};
constexpr ClassDriver kFireWire[] = {{"cls=0c:00", sbp2::probe_sbp2_pci}};
constexpr ClassDriver kIde[] = {{"cls=01:01", probe_pata_pci}};

uint16_t parse_hex_n(const char* s, int digs) {
    uint16_t v = 0;
    for (int i = 0; i < digs; ++i) {
        const char c = s[i];
        uint16_t d = 0;
        if (c >= '0' && c <= '9') d = static_cast<uint16_t>(c - '0');
        else if (c >= 'a' && c <= 'f') d = static_cast<uint16_t>(10 + c - 'a');
        else if (c >= 'A' && c <= 'F') d = static_cast<uint16_t>(10 + c - 'A');
        v = static_cast<uint16_t>((v << 4) | d);
    }
    return v;
}

struct Finder {
    abi::IoRing& ring;
    usr::Vec<BlkDev*>* out;
    size_t max;
    uint32_t pid;

    bool full() const {
        size_t n = 0;
        for (const BlkDev* d : *out) n += d->usb_id == 0;
        return n >= max;
    }
    bool in_use(uint32_t bdf) const {
        for (const BlkDev* d : *out) if (d->pci_bdf == bdf) return true;
        return false;
    }
    // Takes a disk if its controller can be bound to this server.
    bool add(BlkDev* d, uint32_t bdf) {
        if (!d) return false;
        d->pci_bdf = bdf;
        char row[8];
        if (bdf != kNoPci) usr::pci_format_bdf(row, bdf);
        const bool ours = bdf == kNoPci || usr::pci_bind(ring, row, "blk-srv", pid) >= 0 || !d->release;
        if (ours && out->push(d)) return true;
        if (d->release) d->release(d, ring);
        return false;
    }
    bool probe(uint32_t bdf, PciProbe driver) {
        abi::PciDevInfo info{};
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info), sizeof(info), 3, 109);
        q.aux[0] = bdf;
        if (usr::ring_call(ring, q) != 0 || !info.present || (info.owner_pid && info.owner_pid != pid)) return false;
        return add(driver(ring, info), bdf);
    }
    // Tries the drivers on every controller in the text of /dev/pci that is free.
    template <size_t N>
    void probe_rows(const char* p, const ClassDriver (&drivers)[N], bool by_id) {
        while (*p && !full()) {
            const char* ln = p;
            while (*p && *p != '\n') ++p;
            const auto len = static_cast<size_t>(p - ln);
            if (*p == '\n') ++p;
            if (len < 27 || ln[2] != ':' || ln[5] != '.' || ln[12] != ':') continue;
            const uint32_t bdf = abi::pci_encode_bdf(static_cast<uint8_t>(parse_hex_n(ln, 2)), static_cast<uint8_t>(parse_hex_n(ln + 3, 2)),
                                                     static_cast<uint8_t>(ln[6] - '0'));
            if (in_use(bdf)) continue;
            const uint16_t vendor = parse_hex_n(ln + 8, 4), device = parse_hex_n(ln + 13, 4);
            const PciBlkDriverEntry* exact = nullptr;
            for (const PciBlkDriverEntry& e : kPciBlkDrivers) if (e.vendor == vendor && e.device == device) exact = &e;
            if (exact) {
                if (by_id) (void)probe(bdf, exact->probe);
                continue;
            }
            for (const ClassDriver& d : drivers) if (__builtin_memcmp(ln + 18, d.cls, 9) == 0 && probe(bdf, d.probe)) break;
        }
    }
};

} // namespace

void probe_blk_all(abi::IoRing& ring, usr::Vec<BlkDev*>* out, size_t max, uint32_t pid, bool scan) {
    Finder f{ring, out, max, pid};
    if (!scan) {
        for (uint32_t i = 0; i < 32 && !f.full(); ++i) {
            abi::PlatformDevInfo dev{};
            abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&dev),
                                      sizeof(dev), abi::kDevMapPlatform, 100);
            q.aux[0] = i;
            const int32_t rc = usr::ring_call(ring, q);
            if (rc == abi::kErrNoEnt) break;
            if (rc == 0 && dev.kind == abi::kPlatformSunxiMmc) (void)f.add(probe_sunxi_mmc(ring, dev, i), kNoPci);
        }
        // 0. Prefer a standalone isolated raw-block driver server (/dev/rawblk0) if present.
        (void)f.add(probe_blk_ipc(ring), kNoPci);

        // 1. The device of the BootInfo (riscv64/aarch64 virtio-mmio, ppc PCI-MMIO), which the PCI bus may list as well
        abi::BlkDevInfo info{};
        if (!f.full() &&
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info), sizeof(info), 1, 100)) == 0 &&
            info.present != 0) {
            const abi::PciDevInfo pci = usr::pci_info_of(info);
            const uint32_t bdf = info.pci_bdf ? info.pci_bdf - 1u : kNoPci;
            if (info.io_port != 0) (void)f.add(probe_virtio_blk_pci(ring, pci), bdf);
            else if (info.mmio_va != 0) (void)f.add(probe_virtio_blk_mmio(ring, static_cast<uintptr_t>(info.mmio_va), pci), bdf);
        }
    }

    usr::Vec<char> pci;
    const bool has_pci = usr::read_all(ring, "/dev/pci", pci);
    if (has_pci) f.probe_rows(pci.data(), kControllers, true);
    constexpr uint32_t kServiceMs = 10000;
    if ((scan || (has_pci && !f.full())) && usb_disks_attach(ring, scan ? 0u : kServiceMs)) usb_disks_find(out, true);
    if (has_pci && !scan) f.probe_rows(pci.data(), kFireWire, false); // its host controller driver starts once only
    if (has_pci) f.probe_rows(pci.data(), kIde, false);
}

} // namespace blk
