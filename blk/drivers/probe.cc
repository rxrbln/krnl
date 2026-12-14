// Block device discovery and multi-disk probe dispatcher
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pci_client.h"
#include "drivers/blk_drv.h"
#include "scsi/scsi.h"

namespace blk {
namespace {

struct PciBlkDriverEntry {
    uint16_t vendor;
    uint16_t device;
    BlkDev* (*probe)(abi::IoRing&, const abi::PciDevInfo&);
};

constexpr PciBlkDriverEntry kPciBlkDrivers[] = {
    {abi::kPciVendVirtio, abi::kPciDevVirtioBlkLegacy, probe_virtio_blk_pci},
    {abi::kPciVendVirtio, abi::kPciDevVirtioBlkModern, probe_virtio_blk_pci},
    {abi::kPciVendVirtio, 0x1004u,                     scsi::probe_virtio_scsi_pci},
    {abi::kPciVendVirtio, 0x1048u,                     scsi::probe_virtio_scsi_pci},
    {0x1B36u,             0x0010u,                     probe_nvme_pci},
};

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

} // namespace

size_t probe_blk_all(abi::IoRing& ring, BlkDev** out_devs, size_t max_devs, uint32_t pid) {
    if (!out_devs || max_devs == 0) return 0;
    size_t count = 0;
    auto push = [&](BlkDev* d) -> bool {
        if (!d) return false;
        for (size_t i = 0; i < count; ++i) {
            if (out_devs[i] == d) return false;
        }
        out_devs[count++] = d;
        return count >= max_devs;
    };

    // 0. Prefer a standalone isolated raw-block driver server (/dev/rawblk0) if present.
    if (push(probe_blk_ipc(ring))) return count;

    // 1. Check platform-mapped MMIO/BootInfo block device (riscv64/aarch64 virtio-mmio, ppc PCI-MMIO).
    abi::BlkDevInfo info{};
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                           reinterpret_cast<uintptr_t>(&info),
                                           sizeof(info), 1, 100)) == 0 &&
        info.present != 0) {
        if (info.io_port != 0) {
            abi::PciDevInfo pinfo{};
            pinfo.present = 1;
            pinfo.bar[0].addr = info.io_port;
            pinfo.bar[0].flags = abi::kPciBarIo;
            pinfo.irq = info.irq;
            if (push(probe_virtio_blk_pci(ring, pinfo))) return count;
        } else if (info.mmio_va != 0) {
            if (push(probe_virtio_blk_mmio(ring, static_cast<uintptr_t>(info.mmio_va), info.irq))) return count;
        }
    }

    // 2. Zero-BootInfo PCI discovery via /dev/pci against the registered block driver table.
    const int32_t pfd = usr::p9_open(ring, "/dev/pci", abi::kOpenRead);
    if (pfd < 0) return count;
    char pbuf[2048]{};
    const int32_t pn = usr::p9_read(ring, pfd, pbuf, sizeof(pbuf) - 1);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(pfd), 0, 0, 0, 108));
    if (pn <= 0) return count;
    pbuf[pn] = '\0';

    auto match_cls = [](const char* ln, size_t ll, const char* tag) -> bool {
        for (size_t k = 17; k + 9 <= ll; ++k) {
            bool ok = true;
            for (size_t j = 0; j < 9; ++j) {
                if (ln[k + j] != tag[j]) { ok = false; break; }
            }
            if (ok) return true;
        }
        return false;
    };

    auto map_bdf = [&](const char* ln, abi::PciDevInfo* out) -> bool {
        const uint8_t bus  = static_cast<uint8_t>(parse_hex_n(ln, 2));
        const uint8_t slot = static_cast<uint8_t>(parse_hex_n(ln + 3, 2));
        const uint8_t func = static_cast<uint8_t>(ln[6] - '0');
        *out = abi::PciDevInfo{};
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                   reinterpret_cast<uintptr_t>(out),
                                   sizeof(*out), 3, 109);
        q.aux[0] = abi::pci_encode_bdf(bus, slot, func);
        return usr::ring_call(ring, q) == 0 && out->present != 0;
    };

    // The AHCI backend has one command engine and DMA area per process.
    // Never reset it by probing another controller after a successful attach.
    bool have_ahci = false;
    // Pass 1: VirtIO-blk, NVMe (cls=01:08), AHCI SATA (cls=01:06), SCSI HBA (cls=01:00).
    const char* p = pbuf;
    while (*p != '\0' && count < max_devs) {
        const char* ln = p;
        while (*p != '\0' && *p != '\n') ++p;
        const size_t ll = static_cast<size_t>(p - ln);
        if (*p == '\n') ++p;
        if (ll < 17 || ln[2] != ':' || ln[5] != '.' || ln[12] != ':') continue;
        const uint16_t vend = parse_hex_n(ln + 8, 4);
        const uint16_t did  = parse_hex_n(ln + 13, 4);
        if ((vend == abi::kPciVendIntel && did == abi::kPciDevIntelIch9Ahci) ||
            match_cls(ln, ll, "cls=01:06")) {
            if (have_ahci) continue;
            abi::PciDevInfo pinfo{};
            if (!map_bdf(ln, &pinfo) || (pinfo.owner_pid && pinfo.owner_pid != pid)) continue;
            if (BlkDev* d = probe_ahci_pci(ring, pinfo)) {
                have_ahci = true;
                if (pid && usr::pci_bind(ring, ln, "blk-srv", pid) < 0) continue;
                if (push(d)) return count;
            }
            continue;
        }
        bool matched_tbl = false;
        for (const auto& drv : kPciBlkDrivers) {
            if (drv.vendor == vend && drv.device == did) {
                abi::PciDevInfo pinfo{};
                if (map_bdf(ln, &pinfo)) {
                    if (push(drv.probe(ring, pinfo))) return count;
                }
                matched_tbl = true;
                break;
            }
        }
        if (matched_tbl) continue;
        if (match_cls(ln, ll, "cls=01:08")) {
            abi::PciDevInfo pinfo{};
            if (map_bdf(ln, &pinfo)) {
                if (push(probe_nvme_pci(ring, pinfo))) return count;
            }
        } else if (match_cls(ln, ll, "cls=01:00")) {
            abi::PciDevInfo pinfo{};
            if (map_bdf(ln, &pinfo)) {
                if (push(scsi::probe_esp_pci(ring, pinfo))) return count;
                if (push(scsi::probe_lsi53c8xx_pci(ring, pinfo))) return count;
                if (push(scsi::probe_aic7xxx_pci(ring, pinfo))) return count;
            }
        }
    }

    // Pass 2: USB Mass Storage (BOT / SCSI-over-USB on xHCI cls=0c:03:30)
    p = pbuf;
    while (*p != '\0' && count < max_devs) {
        const char* ln = p;
        while (*p != '\0' && *p != '\n') ++p;
        const size_t ll = static_cast<size_t>(p - ln);
        if (*p == '\n') ++p;
        if (ll < 26 || ln[2] != ':' || ln[5] != '.' || ln[12] != ':') continue;
        if (match_cls(ln, ll, "cls=0c:03")) {
            abi::PciDevInfo pinfo{};
            if (map_bdf(ln, &pinfo)) {
                if (push(probe_usb_msc_pci(ring, pinfo))) return count;
            }
        } else if (match_cls(ln, ll, "cls=0c:00")) {
            abi::PciDevInfo pinfo{};
            if (map_bdf(ln, &pinfo)) {
                if (push(sbp2::probe_sbp2_pci(ring, pinfo))) return count;
            }
        }
    }

    // Pass 3: PATA / IDE controllers (cls=01:01, e.g. PIIX3/PIIX4, NVIDIA nForce3 PATA/SATA-IDE).
    p = pbuf;
    while (*p != '\0' && count < max_devs) {
        const char* ln = p;
        while (*p != '\0' && *p != '\n') ++p;
        const size_t ll = static_cast<size_t>(p - ln);
        if (*p == '\n') ++p;
        if (ll < 26 || ln[2] != ':' || ln[5] != '.' || ln[12] != ':') continue;
        if (match_cls(ln, ll, "cls=01:01")) {
            abi::PciDevInfo pinfo{};
            if (map_bdf(ln, &pinfo)) {
                if (push(probe_pata_pci(ring, pinfo))) return count;
            }
        }
    }
    return count;
}

BlkDev* probe_blk(abi::IoRing& ring) {
    BlkDev* d = nullptr;
    return (probe_blk_all(ring, &d, 1) > 0) ? d : nullptr;
}

} // namespace blk
