// VirtIO-SCSI PCI host bus adapter driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "common/virtio.h"
#include "scsi/scsi.h"
#include "usr/usr.h"

// Native VirtIO-SCSI 1.0 Modern PCI HBA Driver (1af4:1048 / 1af4:1004).
// Uses requestq (virtqueue 2) over VirtIO 1.0 modern PCI transport.

namespace blk::scsi {
namespace {

using usr::kVringDescFNext;
using usr::kVringDescFWrite;
using VringDesc = usr::VirtqDesc;
using VringUsedElem = usr::VirtqUsedElem;
constexpr uint16_t kVscsiQsz        = 32u;
constexpr size_t   kVscsiMaxSg      = 16u;

struct [[gnu::packed]] VringAvail {
    uint16_t flags;
    uint16_t idx;
    uint16_t ring[kVscsiQsz];
};

struct [[gnu::packed]] VringUsed {
    uint16_t      flags;
    uint16_t      idx;
    VringUsedElem ring[kVscsiQsz];
};

struct [[gnu::packed]] VirtioScsiCmdReq {
    uint8_t  lun[8];
    uint64_t id;
    uint8_t  task_attr;
    uint8_t  prio;
    uint8_t  crn;
    uint8_t  cdb[32];
};
static_assert(sizeof(VirtioScsiCmdReq) == 51);

struct [[gnu::packed]] VirtioScsiCmdResp {
    uint32_t sense_len;
    uint32_t resid;
    uint16_t status_qualifier;
    uint8_t  status;
    uint8_t  response;
    uint8_t  sense[96];
};
static_assert(sizeof(VirtioScsiCmdResp) == 108);

struct VirtioScsiDma {
    VringDesc         desc[kVscsiQsz]; // 0x0000..0x01FF
    VringAvail        avail;           // 0x0200..0x0243
    uint8_t           pad1[3516];      // align used to 4096
    VringUsed         used;            // 0x1000..0x1103
    uint8_t           pad2[3836];      // align req/resp to 8192
    VirtioScsiCmdReq  req;             // 0x2000..0x2032
    uint8_t           pad3[13];
    VirtioScsiCmdResp resp;            // 0x2040..0x20AB
    uint8_t           pad4[3924];      // align data to 12288
    uint8_t           data[4096];      // 0x3000..0x3FFF
};
static_assert(sizeof(VirtioScsiDma) == 16384);
static_assert(offsetof(VirtioScsiDma, avail) == 0x0200u);
static_assert(offsetof(VirtioScsiDma, used) == 0x1000u);
static_assert(offsetof(VirtioScsiDma, req) == 0x2000u);
static_assert(offsetof(VirtioScsiDma, resp) == 0x2040u);
static_assert(offsetof(VirtioScsiDma, data) == 0x3000u);

struct VirtioScsiHba {
    ScsiHba              base;
    usr::VirtioTransport io;
    uint32_t             bdf = 0;
    uintptr_t            notify = 0;
    DmaMem               mem;
    VirtioScsiDma*       dma = nullptr;
    uint64_t             dma_pa = 0;
    uint16_t             qsz = kVscsiQsz;
    bool                 running = false;
    uint64_t             tag = 1;
    IrqLine              irq;
};

// Resets the device, which ends all requests and their DMA.
bool vscsi_stop(VirtioScsiHba* d, abi::IoRing& ring) {
    d->running = false;
    d->io.reset();
    return wait_done(ring, nullptr, 1000u, [&] { return d->io.status() == 0; });
}

void vscsi_release(ScsiHba* hba, abi::IoRing& ring) {
    auto* d = reinterpret_cast<VirtioScsiHba*>(hba);
    if (vscsi_stop(d, ring)) d->mem.free(ring);
    usr::destroy(d);
}

// Sets up the request queue (2) from scratch.
bool vscsi_start(VirtioScsiHba* d, abi::IoRing& ring) {
    if (!vscsi_stop(d, ring)) return false;
    usr::pci_dma_on(ring, d->bdf);
    auto* raw = reinterpret_cast<volatile uint8_t*>(d->dma);
    for (size_t i = 0; i < offsetof(VirtioScsiDma, req); ++i) raw[i] = 0u;

    if (!d->io.negotiate(0u, true)) return false;
    const uint16_t max_q = d->io.queue_max(2u);
    if (max_q < 4u) return false;
    d->qsz = (max_q < kVscsiQsz) ? max_q : kVscsiQsz;
    d->notify = d->io.setup_queue(2u, d->qsz, d->dma_pa + offsetof(VirtioScsiDma, desc),
                                  d->dma_pa + offsetof(VirtioScsiDma, avail),
                                  d->dma_pa + offsetof(VirtioScsiDma, used));
    d->io.driver_ok();
    d->running = true;
    return true;
}

// One request is in flight at a time; it is done once the used index has caught up with the available one.
bool vscsi_wait_completion(VirtioScsiHba* d, abi::IoRing& ring) {
    const uint16_t want = abi::le16_to_cpu(d->dma->avail.idx);
    auto* used_idx = reinterpret_cast<volatile uint16_t*>(&d->dma->used.idx);
    if (wait_done(ring, &d->irq, kIoTimeoutMs, [&] { blk_mb(); return abi::le16_to_cpu(*used_idx) == want; },
                  [&] { if (d->irq.id != 0u) d->io.ack_isr(); })) return true;
    usr::KlogLine(ring).s("virtio-scsi: no answer from the disk, resetting the adapter");
    if (!vscsi_start(d, ring)) usr::KlogLine(ring).s("virtio-scsi: the adapter does not come back");
    return false;
}

bool vscsi_exec_cdb_sg(ScsiHba* hba, abi::IoRing& ring, uint8_t target, uint8_t lun,
                       const uint8_t* cdb, uint8_t cdb_len, ScsiDir dir,
                       const SgSeg* segs, size_t seg_count, uint8_t* out_status) {
    auto* d = reinterpret_cast<VirtioScsiHba*>(hba);
    if (!d->running || !cdb || cdb_len == 0u || cdb_len > 32u) return false;
    if (dir != ScsiDir::kNone && seg_count > 0u) {
        if (!segs || seg_count > kVscsiMaxSg || (seg_count + 2u) > d->qsz) return false;
        for (size_t i = 0; i < seg_count; ++i) {
            if (segs[i].phys_addr == 0u || segs[i].byte_len == 0u) return false;
        }
    }

    auto& req  = d->dma->req;
    auto& resp = d->dma->resp;
    req = VirtioScsiCmdReq{};
    req.lun[0] = 1u;
    req.lun[1] = target;
    req.lun[2] = 0u;
    req.lun[3] = lun;
    req.id     = abi::cpu_to_le64(d->tag++);
    for (uint8_t i = 0; i < cdb_len; ++i) req.cdb[i] = cdb[i];

    resp = VirtioScsiCmdResp{};
    resp.status   = 0xFFu;
    resp.response = 0xFFu;

    const uint64_t req_pa  = d->dma_pa + offsetof(VirtioScsiDma, req);
    const uint64_t resp_pa = d->dma_pa + offsetof(VirtioScsiDma, resp);

    auto set_desc = [&](uint16_t idx, uint64_t pa, uint32_t len, uint16_t flags, uint16_t next) {
        d->dma->desc[idx].addr  = abi::cpu_to_le64(pa);
        d->dma->desc[idx].len   = abi::cpu_to_le32(len);
        d->dma->desc[idx].flags = abi::cpu_to_le16(flags);
        d->dma->desc[idx].next  = abi::cpu_to_le16(next);
    };

    if (dir == ScsiDir::kNone || seg_count == 0u) {
        set_desc(0u, req_pa,  sizeof(VirtioScsiCmdReq),  kVringDescFNext,  1u);
        set_desc(1u, resp_pa, sizeof(VirtioScsiCmdResp), kVringDescFWrite, 0u);
    } else if (dir == ScsiDir::kIn) {
        // Device-readable (req) first, then device-writable (resp, data_in[0..seg_count-1])
        set_desc(0u, req_pa,  sizeof(VirtioScsiCmdReq),  kVringDescFNext,                    1u);
        set_desc(1u, resp_pa, sizeof(VirtioScsiCmdResp), kVringDescFWrite | kVringDescFNext, 2u);
        for (size_t i = 0; i < seg_count; ++i) {
            const uint16_t idx = static_cast<uint16_t>(2u + i);
            const bool last = (i + 1u == seg_count);
            const uint16_t fl = last ? kVringDescFWrite : static_cast<uint16_t>(kVringDescFWrite | kVringDescFNext);
            set_desc(idx, segs[i].phys_addr, segs[i].byte_len, fl, last ? 0u : static_cast<uint16_t>(idx + 1u));
        }
    } else {
        // Device-readable (req, data_out[0..seg_count-1]) first, then device-writable (resp)
        set_desc(0u, req_pa, sizeof(VirtioScsiCmdReq), kVringDescFNext, 1u);
        for (size_t i = 0; i < seg_count; ++i) {
            const uint16_t idx = static_cast<uint16_t>(1u + i);
            set_desc(idx, segs[i].phys_addr, segs[i].byte_len, kVringDescFNext, static_cast<uint16_t>(idx + 1u));
        }
        set_desc(static_cast<uint16_t>(1u + seg_count), resp_pa, sizeof(VirtioScsiCmdResp), kVringDescFWrite, 0u);
    }

    const uint16_t aidx = abi::le16_to_cpu(d->dma->avail.idx);
    d->dma->avail.ring[aidx % d->qsz] = 0u;
    blk_mb();
    d->dma->avail.idx = abi::cpu_to_le16(static_cast<uint16_t>(aidx + 1u));
    blk_mb();
    d->io.notify(2u, d->notify); // Notify requestq (queue 2)

    if (!vscsi_wait_completion(d, ring)) return false;
    blk_mb();

    const uint8_t vresp = *reinterpret_cast<volatile uint8_t*>(&resp.response);
    const uint8_t scsi_st = *reinterpret_cast<volatile uint8_t*>(&resp.status);
    const uint32_t resid = abi::le32_to_cpu(resp.resid);
    if (out_status) *out_status = scsi_st;
    if (vresp == 0u && scsi_st == kScsiStatusCheckCondition) hba->take_sense(resp.sense, abi::le32_to_cpu(resp.sense_len));
    if (vresp != 0u) return false; // Target absent / transport error
    if (scsi_st != kScsiStatusGood) return false;
    // Block READ/WRITE commands (0x08, 0x0A, 0x28, 0x2A, 0x88, 0x8A) must not silently return partial data.
    const uint8_t op = cdb[0];
    const bool rw_cmd = (op == 0x08u || op == 0x0Au || op == 0x28u || op == 0x2Au || op == 0x88u || op == 0x8Au);
    if (rw_cmd && resid != 0u) return false;
    return true;
}

bool vscsi_exec_cdb(ScsiHba* hba, abi::IoRing& ring, uint8_t target, uint8_t lun,
                    const uint8_t* cdb, uint8_t cdb_len, ScsiDir dir,
                    void* buf, uint32_t buf_len, uint8_t* out_status) {
    auto* d = reinterpret_cast<VirtioScsiHba*>(hba);
    if (!cdb || cdb_len == 0u || cdb_len > 32u || buf_len > sizeof(d->dma->data)) return false;

    if (dir == ScsiDir::kOut && buf && buf_len > 0u) {
        const auto* src = static_cast<const uint8_t*>(buf);
        for (uint32_t i = 0; i < buf_len; ++i) d->dma->data[i] = src[i];
    }

    bool ok = false;
    if (dir == ScsiDir::kNone || !buf || buf_len == 0u) {
        ok = vscsi_exec_cdb_sg(hba, ring, target, lun, cdb, cdb_len, ScsiDir::kNone, nullptr, 0u, out_status);
    } else {
        const SgSeg seg{d->dma_pa + offsetof(VirtioScsiDma, data), buf_len};
        ok = vscsi_exec_cdb_sg(hba, ring, target, lun, cdb, cdb_len, dir, &seg, 1u, out_status);
    }
    if (!ok) return false;

    if (dir == ScsiDir::kIn && buf && buf_len > 0u) {
        auto* dst = static_cast<uint8_t*>(buf);
        const auto* src = reinterpret_cast<const volatile uint8_t*>(d->dma->data);
        for (uint32_t i = 0; i < buf_len; ++i) dst[i] = src[i];
    }
    return true;
}

} // namespace

BlkDev* probe_virtio_scsi_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (!pinfo.virtio.valid || abi::pci_bar_va(pinfo, pinfo.virtio.bar_idx) == 0) return nullptr;
    if (pinfo.vendor != abi::kPciVendVirtio || (pinfo.device != 0x1048u && pinfo.device != 0x1004u)) {
        return nullptr;
    }

    usr::init_heap(&ring);
    auto* hba = usr::make<VirtioScsiHba>();
    if (!hba) return nullptr;
    VirtioScsiHba& d = *hba;
    if (!d.io.init_pci_modern(pinfo, abi::pci_bar_va(pinfo, pinfo.virtio.bar_idx))) {
        usr::destroy(hba);
        return nullptr;
    }

    const bool mem = d.mem.alloc(ring, sizeof(VirtioScsiDma));
    d.dma    = reinterpret_cast<VirtioScsiDma*>(d.mem.va);
    d.dma_pa = d.mem.pa;
    d.bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    if (!mem || !vscsi_start(&d, ring)) {
        vscsi_release(&d.base, ring);
        return nullptr;
    }
    d.irq.claim(ring, pinfo.irq);

    d.base.name          = "virtio-scsi";
    d.base.max_targets   = 8u;
    d.base.host_id       = 7u;
    d.base.max_dma_bytes = (d.qsz >= 18u) ? 65536u
                                          : ((d.qsz > 2u) ? static_cast<uint32_t>(d.qsz - 2u) * 4096u : 4096u);
    d.base.exec_cdb      = vscsi_exec_cdb;
    d.base.exec_cdb_sg   = vscsi_exec_cdb_sg;
    d.base.release       = vscsi_release;
    return attach_scsi_adapter(&d.base, ring);
}

} // namespace blk::scsi
