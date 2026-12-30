// PCIe NVMe block storage driver with MSI/MSI-X and DMA queues
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "common/read_all.h"
#include "drivers/blk_drv.h"
#include "usr/usr.h"

namespace blk {
namespace {

struct NvmeSqe {
    uint32_t cdw0;
    uint32_t nsid;
    uint32_t rsvd2;
    uint32_t rsvd3;
    uint64_t mptr;
    uint64_t prp1;
    uint64_t prp2;
    uint32_t cdw10;
    uint32_t cdw11;
    uint32_t cdw12;
    uint32_t cdw13;
    uint32_t cdw14;
    uint32_t cdw15;
};
static_assert(sizeof(NvmeSqe) == 64, "NVMe SQE must be 64 bytes");

struct NvmeCqe {
    uint32_t dw0;
    uint32_t dw1;
    uint16_t sq_head;
    uint16_t sq_id;
    uint16_t cid;
    uint16_t status;
};
static_assert(sizeof(NvmeCqe) == 16, "NVMe CQE must be 16 bytes");

constexpr uint32_t kQDepth = 16;
constexpr uint32_t kMaxBatch = kQDepth - 1u;
static_assert(kMaxBatch < kQDepth, "One batch must cross at most one CQ wrap for phase-based IRQ polling");
constexpr uint32_t kMaxDmaBytes = 262144u; // 256 KiB per NVMe command
constexpr uint32_t kPrpEntriesPerSlot = 64u;
constexpr uint32_t kPrpSlotStride = kPrpEntriesPerSlot * sizeof(uint64_t); // 512 B (never crosses a 4 KiB page)
constexpr uint32_t kPrpBytes = kQDepth * kPrpSlotStride;
static_assert(kPrpBytes == 8192u, "Per-slot PRP lists fit cleanly in two 4 KiB pages");

constexpr uintptr_t kRegCap = 0x00, kRegIntms = 0x0C, kRegIntmc = 0x10, kRegCc = 0x14, kRegCsts = 0x1C, kRegAqa = 0x24, kRegAsq = 0x28, kRegAcq = 0x30;
constexpr uint32_t kCcEnable = 1u, kCstsReady = 1u, kCstsFatal = 2u;
constexpr uint32_t kCcShutdown = 1u << 14, kCstsShutdown = 3u << 2, kCstsShutdownDone = 2u << 2;

// Submission and completion queue of the same number; every command in flight is known by its identifier.
struct NvmeQueue {
    uintptr_t sq_va = 0, cq_va = 0;
    uint64_t  sq_pa = 0, cq_pa = 0;
    uint16_t  tail = 0, head = 0, phase = 1;
    uint16_t  pending = 0;         // commands without their completion
    uint16_t  next_cid = 0;
    bool      failed = false;      // one of the commands since the last wait ended with an error
    uint32_t  cids[kQDepth] = {};  // by submission slot: kCidUsed | identifier while in flight
};
constexpr uint32_t kCidUsed = 0x10000u;

struct NvmeDev {
    BlkDev base;
    uintptr_t mmio = 0;
    uint32_t  bdf = 0;
    uint32_t  dstrd_bytes = 4;
    uint32_t  ready_ms = 500; // the controller's own limit for becoming ready or stopping
    uint32_t  lba_shift = 9;  // log2(sector_size): 9 = 512 B, 12 = 4096 B
    uint32_t  io_timeouts = 0;
    bool      running = false;
    bool      msix = false;
    bool      poll_only = false;
    NvmeQueue admin, io;
    DmaMem    mem;
    uintptr_t data_va = 0, prp_va = 0;
    uint64_t  data_pa = 0, prp_pa = 0;
};

inline uint32_t nv_r32(uintptr_t mmio, uintptr_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(mmio + off));
}

inline void nv_w32(uintptr_t mmio, uintptr_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(mmio + off) = abi::cpu_to_le32(v);
}

inline uint64_t nv_r64(uintptr_t mmio, uintptr_t off) {
    const uint64_t lo = nv_r32(mmio, off);
    const uint64_t hi = nv_r32(mmio, off + 4);
    return lo | (hi << 32);
}

inline void nv_w64(uintptr_t mmio, uintptr_t off, uint64_t v) {
    nv_w32(mmio, off, static_cast<uint32_t>(v & 0xFFFFFFFFu));
    nv_w32(mmio, off + 4, static_cast<uint32_t>(v >> 32));
}

// Writes a command into the next slot and returns the slot; the caller keeps at most kMaxBatch in flight.
uint16_t nvme_post(NvmeQueue& q, NvmeSqe cmd) {
    const uint16_t slot = q.tail;
    const uint16_t cid = q.next_cid++;
    cmd.cdw0 |= static_cast<uint32_t>(cid) << 16;
    q.cids[slot] = kCidUsed | cid;
    ++q.pending;
    q.tail = static_cast<uint16_t>((q.tail + 1u) % kQDepth);

    auto* dst = reinterpret_cast<volatile NvmeSqe*>(q.sq_va) + slot;
    dst->cdw0  = abi::cpu_to_le32(cmd.cdw0);
    dst->nsid  = abi::cpu_to_le32(cmd.nsid);
    dst->rsvd2 = 0;
    dst->rsvd3 = 0;
    dst->mptr  = 0;
    dst->prp1  = abi::cpu_to_le64(cmd.prp1);
    dst->prp2  = abi::cpu_to_le64(cmd.prp2);
    dst->cdw10 = abi::cpu_to_le32(cmd.cdw10);
    dst->cdw11 = abi::cpu_to_le32(cmd.cdw11);
    dst->cdw12 = abi::cpu_to_le32(cmd.cdw12);
    dst->cdw13 = 0;
    dst->cdw14 = 0;
    dst->cdw15 = 0;
    return slot;
}

inline uintptr_t nvme_doorbell(const NvmeDev* d, const NvmeQueue& q, bool completion) {
    return 0x1000u + (2u * (&q == &d->io) + completion) * d->dstrd_bytes;
}

// Takes the new completions; one that fits no command in flight is dropped. Returns whether all commands have ended.
bool nvme_reap(NvmeDev* d, abi::IoRing& ring, NvmeQueue& q) {
    bool moved = false;
    for (;;) {
        auto* cqe = reinterpret_cast<volatile NvmeCqe*>(q.cq_va) + q.head;
        const uint16_t st = abi::le16_to_cpu(cqe->status);
        if ((st & 1u) != q.phase) break;
        blk_mb(); // the rest of the entry is valid once the phase is
        const uint16_t cid = abi::le16_to_cpu(cqe->cid);
        uint32_t slot = 0;
        while (slot < kQDepth && q.cids[slot] != (kCidUsed | cid)) ++slot;
        if (slot < kQDepth) {
            q.cids[slot] = 0;
            --q.pending;
            if (((st >> 1) & 0x7FFu) != 0) q.failed = true;
        } else {
            usr::KlogLine(ring).s("nvme: dropped the completion of unknown command ").u(cid);
        }
        q.head = static_cast<uint16_t>((q.head + 1u) % kQDepth);
        if (q.head == 0) q.phase ^= 1u;
        moved = true;
    }
    if (moved) nv_w32(d->mmio, nvme_doorbell(d, q, true), q.head);
    if (q.pending != 0 && nv_r32(d->mmio, kRegCsts) == ~0u) {
        // PCIe surprise hot-removal: abort all pending commands immediately.
        q.failed = true;
        q.pending = 0;
        for (uint32_t s = 0; s < kQDepth; ++s) q.cids[s] = 0;
        return true;
    }
    return q.pending == 0;
}

// Submits what was posted and waits for all of it; false after an error or the time limit (then q.pending is not 0).
bool nvme_execute(NvmeDev* d, abi::IoRing& ring, NvmeQueue& q, uint32_t ms) {
    q.failed = false;
    blk_mb();
    nv_w32(d->mmio, nvme_doorbell(d, q, false), q.tail);
    return wait_done(ring, &q == &d->io && !d->poll_only ? &d->base.irq : nullptr, ms, [&] { return nvme_reap(d, ring, q); }) && !q.failed;
}

bool nvme_wait_ready(NvmeDev* d, abi::IoRing& ring, bool ready) {
    uint32_t csts = 0;
    wait_done(ring, nullptr, d->ready_ms, [&] {
        csts = nv_r32(d->mmio, kRegCsts);
        return csts == ~0u || ((csts & kCstsReady) != 0) == ready || (ready && (csts & kCstsFatal) != 0);
    });
    return csts != ~0u && ((csts & kCstsReady) != 0) == ready;
}

void nvme_clear_queue(NvmeQueue& q) {
    for (size_t i = 0; i < 4096u; i += 4u) {
        *reinterpret_cast<volatile uint32_t*>(q.sq_va + i) = 0;
        *reinterpret_cast<volatile uint32_t*>(q.cq_va + i) = 0;
    }
    q.tail = q.head = q.pending = 0;
    q.phase = 1;
    for (uint32_t& c : q.cids) c = 0;
}

// Resets the controller, which ends all commands and their DMA.
bool nvme_stop(NvmeDev* d, abi::IoRing& ring) {
    d->running = false;
    const uint32_t cc = nv_r32(d->mmio, kRegCc);
    if (cc == ~0u) return false;
    if ((cc & kCcEnable) != 0) {
        (void)nvme_wait_ready(d, ring, true); // it must not be disabled while it starts
        nv_w32(d->mmio, kRegCc, cc & ~(kCcEnable | kCcShutdown));
    }
    return nvme_wait_ready(d, ring, false);
}

void nvme_release(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    if (d->running) { // normal shutdown, before the power may go
        const uint32_t cc = nv_r32(d->mmio, kRegCc);
        if (cc != ~0u) {
            nv_w32(d->mmio, kRegCc, cc | kCcShutdown);
            (void)wait_done(ring, nullptr, 5000u, [&] {
                const uint32_t csts = nv_r32(d->mmio, kRegCsts);
                return csts == ~0u || (csts & kCstsShutdown) == kCstsShutdownDone;
            });
        }
    }
    if (nvme_stop(d, ring)) d->mem.free(ring);
    usr::destroy(d);
}

// Sets the controller up with empty queues.
bool nvme_start(NvmeDev* d, abi::IoRing& ring) {
    if (!nvme_stop(d, ring)) return false;
    usr::pci_dma_on(ring, d->bdf);

    nvme_clear_queue(d->admin);
    nvme_clear_queue(d->io);
    blk_mb();
    nv_w32(d->mmio, kRegAqa, ((kQDepth - 1u) << 16) | (kQDepth - 1u));
    nv_w64(d->mmio, kRegAsq, d->admin.sq_pa);
    nv_w64(d->mmio, kRegAcq, d->admin.cq_pa);
    nv_w32(d->mmio, kRegCc, (4u << 20) | (6u << 16) | kCcEnable); // entries of 16 and 64 bytes
    if (!nvme_wait_ready(d, ring, true)) return false;

    // Request 1 I/O SQ + 1 I/O CQ (0-based counts) before creating queues;
    // many NVMe controllers require Set Features FID 0x07 prior to I/O queue creation.
    NvmeSqe feat{};
    feat.cdw0  = 0x09u; // Set Features
    feat.cdw10 = 0x07u; // Number of Queues
    feat.cdw11 = 0u;
    (void)nvme_post(d->admin, feat);
    (void)nvme_execute(d, ring, d->admin, kIoTimeoutMs);

    NvmeSqe cq{};
    cq.cdw0  = 0x05u; // create contiguous completion queue 1
    cq.prp1  = d->io.cq_pa;
    cq.cdw10 = ((kQDepth - 1u) << 16) | 1u;
    cq.cdw11 = d->poll_only ? 1u : 3u;
    (void)nvme_post(d->admin, cq);
    if (!nvme_execute(d, ring, d->admin, kIoTimeoutMs)) return false;
    NvmeSqe sq{};
    sq.cdw0  = 0x01u; // create submission queue 1 for completion queue 1
    sq.prp1  = d->io.sq_pa;
    sq.cdw10 = ((kQDepth - 1u) << 16) | 1u;
    sq.cdw11 = (1u << 16) | 1u;
    (void)nvme_post(d->admin, sq);
    if (!nvme_execute(d, ring, d->admin, kIoTimeoutMs)) return false;

    // MSI-X uses its vector table for masking (INTMS/INTMC are undefined in MSI-X mode).
    // In poll-only mode mask all legacy/MSI vectors so the Admin CQ never asserts unclaimed INTx.
    if (d->poll_only) nv_w32(d->mmio, kRegIntms, ~0u);
    else if (!d->msix) nv_w32(d->mmio, kRegIntmc, 1u);
    d->running = true;
    return true;
}

// Runs the posted reads and writes. After the time limit only a reset makes sure that the device leaves the buffers alone.
bool nvme_execute_io(NvmeDev* d, abi::IoRing& ring) {
    const uint16_t phase = d->io.phase;
    const bool ok = nvme_execute(d, ring, d->io, kIoTimeoutMs);
    // Fast completions bypass IrqWait. Because kMaxBatch < kQDepth (2 * kMaxBatch = 30 < kIrqMsiStorm = 32),
    // a phase flip marks one queue wrap; consume any pending IRQ once the batch has drained.
    if (!d->io.pending && d->base.irq.id && d->io.phase != phase)
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqPoll, d->base.irq.id, 0, 0, 0, 0));
    if (ok) {
        d->io_timeouts = 0;
        return true;
    }
    if (d->io.pending == 0) return false;
    // An all-ones status means the registers are inaccessible. Do not
    // try to reset the controller or reuse its outstanding DMA buffers.
    if (nv_r32(d->mmio, kRegCsts) == ~0u) {
        d->running = false;
        usr::KlogLine(ring).s("nvme: controller ").x(d->bdf).s(" inaccessible after I/O timeout, taking it offline");
        return false;
    }
    ++d->io_timeouts;
    if (d->io_timeouts >= 2u) {
        usr::KlogLine(ring).s("nvme: repeated timeouts, taking controller offline");
        (void)nvme_stop(d, ring);
        return false;
    }
    usr::KlogLine(ring).s("nvme: no answer to ").u(d->io.pending).s(" commands, resetting the controller");
    if (!nvme_start(d, ring)) usr::KlogLine(ring).s("nvme: the controller does not come back, the disk is off");
    return false;
}

// Posts one read or write over the pages at pa[]; all but the first are page aligned.
void nvme_post_io(NvmeDev* d, bool is_write, uint64_t sector, const uint64_t* pa, size_t pages, uint32_t bytes) {
    NvmeSqe sqe{};
    sqe.cdw0 = is_write ? 0x01u : 0x02u;
    sqe.nsid = 1u;
    sqe.prp1 = pa[0];
    if (pages == 2u) {
        sqe.prp2 = pa[1];
    } else if (pages > 2u) {
        const uint32_t list = d->io.tail * kPrpSlotStride;
        auto* prp = reinterpret_cast<volatile uint64_t*>(d->prp_va + list);
        for (size_t p = 1; p < pages; ++p) prp[p - 1u] = abi::cpu_to_le64(pa[p]);
        sqe.prp2 = d->prp_pa + list;
    }
    sqe.cdw10 = static_cast<uint32_t>(sector);
    sqe.cdw11 = static_cast<uint32_t>(sector >> 32);
    sqe.cdw12 = (bytes >> d->lba_shift) - 1u;
    (void)nvme_post(d->io, sqe);
}

bool nvme_sync(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    if (!d->running) return false;
    NvmeSqe flush{};
    flush.nsid = 1u;
    (void)nvme_post(d->io, flush);
    return nvme_execute_io(d, ring);
}

void nvme_suspend(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    if (!d->running) return;
    (void)nvme_sync(self, ring);
    const uint32_t cc = nv_r32(d->mmio, kRegCc);
    if (cc != ~0u) {
        nv_w32(d->mmio, kRegCc, cc | kCcShutdown);
        (void)wait_done(ring, nullptr, 3000u, [&] {
            const uint32_t csts = nv_r32(d->mmio, kRegCsts);
            return csts == ~0u || (csts & kCstsShutdown) == kCstsShutdownDone;
        });
    }
    (void)nvme_stop(d, ring);
}

bool nvme_resume(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    return nvme_start(d, ring);
}

bool nvme_discard(BlkDev* self, abi::IoRing& ring, uint64_t sector, uint64_t count) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    if (!d->running) return false;
    while (count > 0u) {
        const uint32_t chunk = (count > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : static_cast<uint32_t>(count);
        auto* range = reinterpret_cast<volatile uint32_t*>(d->data_va);
        range[0] = 0u; // Context Attributes
        range[1] = abi::cpu_to_le32(chunk);
        range[2] = abi::cpu_to_le32(static_cast<uint32_t>(sector & 0xFFFFFFFFu));
        range[3] = abi::cpu_to_le32(static_cast<uint32_t>(sector >> 32));
        blk_mb();
        NvmeSqe dsm{};
        dsm.cdw0  = 0x09u; // NVM Dataset Management
        dsm.nsid  = 1u;
        dsm.prp1  = d->data_pa;
        dsm.cdw10 = 0u;    // NR = 1 range (0-based)
        dsm.cdw11 = 0x04u; // AD = Attribute Deallocate
        (void)nvme_post(d->io, dsm);
        if (!nvme_execute_io(d, ring)) return false;
        sector += chunk;
        count -= chunk;
    }
    return true;
}

constexpr size_t kMaxPages = kPrpEntriesPerSlot + 1u;

// Adds the pages of a segment; 0 when it does not fit a page list.
size_t nvme_add_pages(uint64_t* pa, size_t n, uint64_t addr, uint32_t len) {
    for (uint64_t at = addr; at < addr + len; at = (at & ~0xFFFULL) + 4096u) {
        if (n == kMaxPages || (n && (at & 0xFFFu) != 0)) return 0;
        pa[n++] = at;
    }
    return n;
}

bool nvme_io_direct_sg(BlkDev* self, abi::IoRing& ring, bool is_write, uint64_t sector,
                       const SgSeg* segs, size_t seg_count) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    if (!d->running || !segs || seg_count == 0) return false;
    uint64_t pa[kMaxPages];
    size_t pages = 0;
    uint32_t total = 0;
    for (size_t i = 0; i < seg_count; ++i) {
        if (segs[i].phys_addr == 0 || segs[i].byte_len == 0 || segs[i].byte_len > kMaxDmaBytes - total) return false;
        if (i + 1u < seg_count && ((segs[i].phys_addr + segs[i].byte_len) & 0xFFFu) != 0) return false;
        pages = nvme_add_pages(pa, pages, segs[i].phys_addr, segs[i].byte_len);
        if (!pages) return false;
        total += segs[i].byte_len;
    }
    if (total == 0 || (total & (d->base.sector_size - 1u)) != 0) return false;
    nvme_post_io(d, is_write, sector, pa, pages, total);
    return nvme_execute_io(d, ring);
}

bool nvme_io_direct_sg_batch(BlkDev* self, abi::IoRing& ring, const SgBatchReq* reqs, size_t count) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    if (!d->running || !reqs || count == 0) return false;
    const uint32_t ss_mask = d->base.sector_size - 1u;
    uint64_t pa[kMaxPages];
    // Pre-validate the entire batch before posting any SQE so an invalid late entry cannot leave
    // earlier SQEs unsubmitted in the submission ring.
    for (size_t k = 0; k < count; ++k) {
        const SgBatchReq& r = reqs[k];
        if (!r.segs || r.seg_count == 0) return false;
        size_t pages = 0;
        uint32_t total = 0;
        for (size_t i = 0; i < r.seg_count; ++i) {
            if (r.segs[i].phys_addr == 0 || r.segs[i].byte_len == 0 || r.segs[i].byte_len > kMaxDmaBytes - total) return false;
            if (i + 1u < r.seg_count && ((r.segs[i].phys_addr + r.segs[i].byte_len) & 0xFFFu) != 0) return false;
            pages = nvme_add_pages(pa, pages, r.segs[i].phys_addr, r.segs[i].byte_len);
            if (!pages) return false;
            total += r.segs[i].byte_len;
        }
        if (total == 0 || (total & ss_mask) != 0) return false;
    }
    for (size_t at = 0; at < count;) {
        if (!d->running) return false;
        for (uint32_t posted = 0; posted < kMaxBatch && at < count; ++posted, ++at) {
            const SgBatchReq& r = reqs[at];
            size_t pages = 0;
            uint32_t total = 0;
            for (size_t i = 0; i < r.seg_count; ++i) {
                pages = nvme_add_pages(pa, pages, r.segs[i].phys_addr, r.segs[i].byte_len);
                total += r.segs[i].byte_len;
            }
            nvme_post_io(d, r.is_write, r.sector, pa, pages, total);
        }
        if (!nvme_execute_io(d, ring)) return false;
    }
    return true;
}

bool nvme_io_direct_batch(BlkDev* self, abi::IoRing& ring, const DirectReq* reqs, size_t count) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    const uint32_t ss_mask = d->base.sector_size - 1u;
    uint64_t pa[kMaxPages];
    for (size_t i = 0; i < count; ++i) {
        const DirectReq& r = reqs[i];
        if (r.phys_buf == 0 || r.byte_len == 0 || r.byte_len > kMaxDmaBytes || (r.byte_len & ss_mask) != 0) return false;
        if (!nvme_add_pages(pa, 0, r.phys_buf, r.byte_len)) return false;
    }
    for (size_t at = 0; at < count;) {
        if (!d->running) return false;
        for (uint32_t n = 0; n < kMaxBatch && at < count; ++n, ++at) {
            const DirectReq& r = reqs[at];
            nvme_post_io(d, r.is_write, r.sector, pa, nvme_add_pages(pa, 0, r.phys_buf, r.byte_len), r.byte_len);
        }
        if (!nvme_execute_io(d, ring)) return false;
    }
    return true;
}

bool nvme_io_one(NvmeDev* d, abi::IoRing& ring, bool is_write, uint64_t sector, uint64_t phys_buf, uint32_t byte_len) {
    DirectReq req{};
    req.is_write = is_write;
    req.sector   = sector;
    req.phys_buf = phys_buf;
    req.byte_len = byte_len;
    req.req_id   = 0;
    return nvme_io_direct_batch(&d->base, ring, &req, 1u);
}

bool nvme_read_sector(BlkDev* self, abi::IoRing& ring, uint64_t sector, char* out_buf, size_t len) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    if (len == 0) return true;
    size_t done = 0;
    while (done < len) {
        const size_t chunk = (len - done > 4096u) ? 4096u : (len - done);
        if (!nvme_io_one(d, ring, false, sector + (done >> d->lba_shift), d->data_pa, static_cast<uint32_t>(chunk))) {
            return false;
        }
        const auto* src = reinterpret_cast<const volatile uint8_t*>(d->data_va);
        for (size_t i = 0; i < chunk; ++i) out_buf[done + i] = static_cast<char>(src[i]);
        done += chunk;
    }
    return true;
}

bool nvme_write_sector(BlkDev* self, abi::IoRing& ring, uint64_t sector, const char* in_buf, size_t len) {
    auto* d = reinterpret_cast<NvmeDev*>(self);
    if (len == 0) return true;
    size_t done = 0;
    while (done < len) {
        const size_t chunk = (len - done > 4096u) ? 4096u : (len - done);
        auto* dst = reinterpret_cast<volatile uint8_t*>(d->data_va);
        for (size_t i = 0; i < chunk; ++i) dst[i] = static_cast<uint8_t>(in_buf[done + i]);
        if (!nvme_io_one(d, ring, true, sector + (done >> d->lba_shift), d->data_pa, static_cast<uint32_t>(chunk))) {
            return false;
        }
        done += chunk;
    }
    return true;
}

bool cmdline_has_token(abi::IoRing& ring, const char* tok) {
    usr::Vec<char> line;
    if (!usr::read_all(ring, "/proc/cmdline", line)) return false;
    size_t tlen = 0;
    while (tok[tlen]) ++tlen;
    const char* s = line.data();
    for (size_t i = 0; s[i]; ++i) {
        if (i != 0 && s[i - 1] != ' ' && s[i - 1] != '\t') continue;
        size_t j = 0;
        while (j < tlen && s[i + j] == tok[j]) ++j;
        if (j == tlen && (!s[i + j] || s[i + j] == ' ' || s[i + j] == '\t' || s[i + j] == '\n')) return true;
    }
    return false;
}

} // namespace

BlkDev* probe_nvme_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (!pinfo.present || abi::pci_bar_va(pinfo, 0) == 0) return nullptr; // BAR0 = controller registers
    if (cmdline_has_token(ring, "nonvme")) return nullptr;
    const uint64_t cap = nv_r64(abi::pci_bar_va(pinfo, 0), kRegCap);
    if (cap == ~0ULL) return nullptr;
    usr::init_heap(&ring);
    auto* dev = usr::make<NvmeDev>();
    if (!dev) return nullptr;
    NvmeDev& d = *dev;
    d.mmio = abi::pci_bar_va(pinfo, 0);
    d.msix = pinfo.msix_enabled;
    // If MSI-X could not be routed, keep H10 I/O working without completion interrupts.
    d.poll_only = !d.msix && pinfo.vendor == abi::kPciVendIntel && pinfo.device == abi::kPciDevIntelOptaneH10;
    d.bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    d.dstrd_bytes = 4u << (static_cast<uint32_t>(cap >> 32) & 0xFu);
    const uint32_t to = static_cast<uint32_t>(cap >> 24) & 0xFFu; // CAP.TO, in units of 500 ms
    d.ready_ms = (to ? to : 1u) * 500u;

    uintptr_t* const vas[] = {&d.admin.sq_va, &d.admin.cq_va, &d.io.sq_va, &d.io.cq_va, &d.data_va, &d.prp_va};
    uint64_t* const pas[] = {&d.admin.sq_pa, &d.admin.cq_pa, &d.io.sq_pa, &d.io.cq_pa, &d.data_pa, &d.prp_pa};
    constexpr uint32_t kPages = sizeof(vas) / sizeof(vas[0]);
    const bool mem = d.mem.alloc(ring, (kPages - 1u) * 4096u + kPrpBytes);
    for (uint32_t i = 0; i < kPages; ++i) *vas[i] = d.mem.va + i * 4096u, *pas[i] = d.mem.pa + i * 4096u;
    if (!mem || !nvme_start(&d, ring)) {
        nvme_release(&d.base, ring);
        return nullptr;
    }

    // Query Identify Namespace (CNS=0, NSID=1) to discover native LBA size (512 B or 4096 B).
    NvmeSqe id{};
    id.cdw0  = 0x06u; // Admin Identify
    id.nsid  = 1u;
    id.prp1  = d.data_pa;
    id.cdw10 = 0x00u; // CNS = Identify Namespace
    (void)nvme_post(d.admin, id);
    if (nvme_execute(&d, ring, d.admin, kIoTimeoutMs)) {
        const auto* ns = reinterpret_cast<const volatile uint8_t*>(d.data_va);
        const uint8_t flbas = ns[26] & 0x0Fu;
        const uint32_t lbaf = abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(d.data_va + 128u + flbas * 4u));
        const uint32_t lbads = (lbaf >> 16) & 0xFFu;
        if (lbads == 9u || lbads == 11u || lbads == 12u) {
            d.lba_shift = lbads;
            d.base.sector_size = 1u << lbads;
            d.base.sectors = abi::le64_to_cpu(*reinterpret_cast<const volatile uint64_t*>(d.data_va)); // NSZE
        }
    }

    // Query Identify Controller (CNS=1) for ONCS bit 2 (Dataset Management / Deallocate).
    bool has_dsm = false;
    {
        NvmeSqe idc{};
        idc.cdw0  = 0x06u; // Admin Identify
        idc.nsid  = 0u;
        idc.prp1  = d.data_pa;
        idc.cdw10 = 0x01u; // CNS = Identify Controller
        (void)nvme_post(d.admin, idc);
        if (nvme_execute(&d, ring, d.admin, kIoTimeoutMs)) {
            const uint16_t oncs = abi::le16_to_cpu(*reinterpret_cast<const volatile uint16_t*>(d.data_va + 520u));
            has_dsm = (oncs & 0x0004u) != 0u;
        }
    }

    d.base.name = "nvme-pci";
    d.base.max_dma_bytes = kMaxDmaBytes;
    d.base.max_copy_bytes = 4096u;
    if (!d.poll_only) d.base.irq.claim(ring, pinfo.irq);
    d.base.read_sector = nvme_read_sector;
    d.base.write_sector = nvme_write_sector;
    d.base.io_direct_batch = nvme_io_direct_batch;
    d.base.io_direct_sg = nvme_io_direct_sg;
    d.base.io_direct_sg_batch = nvme_io_direct_sg_batch;
    d.base.sync = nvme_sync;
    if (has_dsm) d.base.discard = nvme_discard;
    d.base.release = nvme_release;
    d.base.suspend = nvme_suspend;
    d.base.resume = nvme_resume;
    return &d.base;
}

} // namespace blk
