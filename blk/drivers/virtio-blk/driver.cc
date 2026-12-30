// VirtIO-Blk PCI block storage driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/virtio.h"
#include "drivers/blk_drv.h"

namespace blk {
namespace {

using usr::VirtqDesc;
using usr::kVringDescFNext;
using usr::kVringDescFWrite;

using hw::kVirtioBlkFDiscard, hw::kVirtioBlkFFlush, hw::kVirtioBlkFReadOnly, hw::kVirtioBlkFSegMax;
using hw::kVirtioBlkTDiscard, hw::kVirtioBlkTFlush, hw::VirtioBlkRange, hw::VirtioBlkReqHdr;

struct VirtioBlkDev {
    BlkDev base;
    usr::VirtioTransport io;
    bool ready = false;
    bool has_discard = false;
    bool has_flush = false;
    bool read_only = false;
    bool has_seg_max = false;
    uint32_t max_discard_sectors = 0xFFFFFFFFu;
    uintptr_t modern_notify = 0;
    DmaMem mem;
    uintptr_t dma_va = 0;
    uint64_t dma_pa = 0;
    uint16_t qsz = 8;
    uint32_t avail_off = 0x200;
    uint32_t used_off = 0x400;
    uint32_t buf_off = 0x800;
    uint16_t avail_idx = 0;

    void ack_isr() { io.ack_isr(); }
    void notify_queue0() {
        const auto* used_flags = reinterpret_cast<const volatile uint16_t*>(dma_va + used_off);
        if ((*used_flags & hw::kVringUsedNoNotify) == 0u) io.notify(0, modern_notify);
    }

    // All that is in flight belongs to one call, so it is done once the used index has caught up with the available one.
    bool wait_completion(abi::IoRing& ring, volatile uint16_t* used_idx_ptr) {
        const bool done = wait_done(ring, &base.irq, kIoTimeoutMs, [&] { blk_mb(); return *used_idx_ptr == avail_idx; },
                                    [&] { if (base.irq.id != 0) ack_isr(); });
        if (done) return true;
        // A late completion must never be mistaken for the next request: reset the
        // device, which drops the request, and set the queue up again from scratch.
        ready = false;
        (void)stop(ring);
        for (uint32_t i = avail_off; i < buf_off; ++i) reinterpret_cast<volatile uint8_t*>(dma_va)[i] = 0;
        avail_idx = 0;
        ready = program();
        return false;
    }

    bool alloc(abi::IoRing& ring, uint32_t bytes, uint64_t limit = 0) {
        if (!mem.alloc(ring, bytes, limit)) return false;
        dma_va = mem.va;
        dma_pa = mem.pa;
        return true;
    }

    // Resets the device and waits until it has let go of the queue.
    bool stop(abi::IoRing& ring) {
        io.reset();
        return wait_done(ring, nullptr, 1000u, [&] { return io.status() == 0; });
    }

    // Resets the device and programs queue 0 over the already allocated DMA area.
    bool program() {
        io.reset();
        const uint32_t offered = io.dev_features(0);
        has_discard = (offered & kVirtioBlkFDiscard) != 0u;
        has_flush   = (offered & kVirtioBlkFFlush) != 0u;
        read_only   = (offered & kVirtioBlkFReadOnly) != 0u;
        has_seg_max = (offered & kVirtioBlkFSegMax) != 0u;
        const uint32_t want = (has_discard && !read_only ? kVirtioBlkFDiscard : 0u) |
                              (has_flush ? kVirtioBlkFFlush : 0u) |
                              (read_only ? kVirtioBlkFReadOnly : 0u) |
                              (has_seg_max ? kVirtioBlkFSegMax : 0u);
        if (!io.negotiate(want, io.is_modern_or_mmio())) return false;
        if (io.is_modern_or_mmio()) {
            const uint16_t qmax = io.queue_max(0);
            if (qmax >= 128u) qsz = 128;
            else if (qmax >= 64u) qsz = 64;
            else if (qmax >= 32u) qsz = 32;
            else if (qmax >= 16u) qsz = 16;
            else if (qmax >= 8u) qsz = 8;
            else return false;
        }
        modern_notify = io.setup_queue(0, qsz, dma_pa, dma_pa + avail_off, dma_pa + used_off);
        io.driver_ok();
        return true;
    }
};

bool vblk_io_direct_sg(BlkDev* self, abi::IoRing& ring, bool is_write, uint64_t sector,
                       const SgSeg* segs, size_t seg_count) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    if (!d->ready || !segs || seg_count == 0 || (is_write && d->read_only)) return false;
    if (seg_count + 2u > static_cast<size_t>(d->qsz)) return false;

    uint32_t total = 0;
    for (size_t i = 0; i < seg_count; ++i) {
        if (segs[i].phys_addr == 0 || segs[i].byte_len == 0) return false;
        if (segs[i].byte_len > d->base.max_dma_bytes - total) return false;
        total += segs[i].byte_len;
    }
    if (total == 0 || (total & 511u) != 0) return false;

    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->dma_va + 0x000);
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 2);
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 4);
    auto* used_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->used_off + 2);

    auto* hdr  = reinterpret_cast<volatile VirtioBlkReqHdr*>(d->dma_va + d->buf_off);
    auto* stat = reinterpret_cast<volatile uint8_t*>(d->dma_va + d->buf_off + 0x300u);

    hdr->type     = is_write ? 1u : 0u;
    hdr->reserved = 0;
    hdr->sector   = sector;
    *stat         = 0xFF;

    desc[0].addr  = d->dma_pa + d->buf_off;
    desc[0].len   = sizeof(VirtioBlkReqHdr);
    desc[0].flags = kVringDescFNext;
    desc[0].next  = 1;

    const uint16_t seg_flags = is_write ? kVringDescFNext : (kVringDescFNext | kVringDescFWrite);
    for (size_t i = 0; i < seg_count; ++i) {
        const uint16_t idx = static_cast<uint16_t>(i + 1u);
        desc[idx].addr  = segs[i].phys_addr;
        desc[idx].len   = segs[i].byte_len;
        desc[idx].flags = seg_flags;
        desc[idx].next  = static_cast<uint16_t>(idx + 1u);
    }

    const uint16_t stat_idx = static_cast<uint16_t>(seg_count + 1u);
    desc[stat_idx].addr  = d->dma_pa + d->buf_off + 0x300u;
    desc[stat_idx].len   = 1;
    desc[stat_idx].flags = kVringDescFWrite;
    desc[stat_idx].next  = 0;

    avail_ring[d->avail_idx % d->qsz] = 0;
    blk_mb();
    *avail_idx_ptr = ++d->avail_idx;
    blk_mb();
    d->notify_queue0();

    if (!d->wait_completion(ring, used_idx_ptr)) return false;
    blk_mb();
    return *stat == 0;
}

bool vblk_io_direct_sg_batch(BlkDev* self, abi::IoRing& ring, const SgBatchReq* reqs, size_t count) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    if (!d->ready || !reqs || count == 0) return false;

    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->dma_va + 0x000);
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 2);
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 4);
    auto* used_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->used_off + 2);

    for (size_t at = 0; at < count;) {
        if (!d->ready) return false;
        uint16_t next_desc = 0;
        uint16_t aidx = d->avail_idx;
        size_t posted = 0;
        for (; posted < 16u && at < count; ++posted, ++at) {
            const SgBatchReq& q = reqs[at];
            if (!q.segs || q.seg_count == 0 || (q.is_write && d->read_only)) return false;
            const size_t need_desc = q.seg_count + 2u;
            if (need_desc > static_cast<size_t>(d->qsz)) return false;
            if (static_cast<size_t>(next_desc) + need_desc > static_cast<size_t>(d->qsz)) break;

            uint32_t total = 0;
            for (size_t i = 0; i < q.seg_count; ++i) {
                if (q.segs[i].phys_addr == 0 || q.segs[i].byte_len == 0) return false;
                if (q.segs[i].byte_len > d->base.max_dma_bytes - total) return false;
                total += q.segs[i].byte_len;
            }
            if (total == 0 || (total & 511u) != 0) return false;

            const uint16_t d0 = next_desc;
            const uint32_t h_off = d->buf_off + static_cast<uint32_t>(posted) * 0x20u;
            const uint32_t s_off = d->buf_off + 0x300u + static_cast<uint32_t>(posted);
            auto* hdr  = reinterpret_cast<volatile VirtioBlkReqHdr*>(d->dma_va + h_off);
            auto* stat = reinterpret_cast<volatile uint8_t*>(d->dma_va + s_off);
            hdr->type     = q.is_write ? 1u : 0u;
            hdr->reserved = 0;
            hdr->sector   = q.sector;
            *stat         = 0xFF;

            desc[d0].addr  = d->dma_pa + h_off;
            desc[d0].len   = sizeof(VirtioBlkReqHdr);
            desc[d0].flags = kVringDescFNext;
            desc[d0].next  = static_cast<uint16_t>(d0 + 1u);

            const uint16_t seg_flags = q.is_write ? kVringDescFNext : (kVringDescFNext | kVringDescFWrite);
            for (size_t i = 0; i < q.seg_count; ++i) {
                const uint16_t idx = static_cast<uint16_t>(d0 + 1u + i);
                desc[idx].addr  = q.segs[i].phys_addr;
                desc[idx].len   = q.segs[i].byte_len;
                desc[idx].flags = seg_flags;
                desc[idx].next  = static_cast<uint16_t>(idx + 1u);
            }

            const uint16_t stat_idx = static_cast<uint16_t>(d0 + 1u + q.seg_count);
            desc[stat_idx].addr  = d->dma_pa + s_off;
            desc[stat_idx].len   = 1;
            desc[stat_idx].flags = kVringDescFWrite;
            desc[stat_idx].next  = 0;

            avail_ring[aidx % d->qsz] = d0;
            ++aidx;
            next_desc = static_cast<uint16_t>(stat_idx + 1u);
        }
        if (posted == 0) return false;
        d->avail_idx = aidx;
        blk_mb();
        *avail_idx_ptr = d->avail_idx;
        blk_mb();
        d->notify_queue0();

        if (!d->wait_completion(ring, used_idx_ptr)) return false;
        blk_mb();
        for (size_t i = 0; i < posted; ++i) {
            const uint32_t s_off = d->buf_off + 0x300u + static_cast<uint32_t>(i);
            if (*reinterpret_cast<volatile uint8_t*>(d->dma_va + s_off) != 0) return false;
        }
    }
    return true;
}

bool vblk_io_direct_batch(BlkDev* self, abi::IoRing& ring, const DirectReq* reqs, size_t count) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    if (!d->ready || count == 0) return false;
    const size_t max_batch = (d->qsz / 3u > 8u) ? 8u : static_cast<size_t>(d->qsz / 3u);
    if (max_batch == 0) return false;
    for (size_t i = 0; i < count; ++i) {
        if ((reqs[i].is_write && d->read_only) || reqs[i].phys_buf == 0 || reqs[i].byte_len == 0 || (reqs[i].byte_len & 511u) != 0) return false;
    }

    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->dma_va + 0x000);
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 2);
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 4);
    auto* used_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->used_off + 2);

    for (size_t at = 0; at < count;) {
        if (!d->ready) return false;
        const size_t n = (count - at < max_batch) ? (count - at) : max_batch;
        for (size_t i = 0; i < n; ++i) {
            const DirectReq& q = reqs[at + i];
            const uint16_t d0 = static_cast<uint16_t>(i * 3u);
            const uint32_t h_off = d->buf_off + static_cast<uint32_t>(i) * 0x20u;
            const uint32_t s_off = d->buf_off + 0x300u + static_cast<uint32_t>(i);
            auto* hdr  = reinterpret_cast<volatile VirtioBlkReqHdr*>(d->dma_va + h_off);
            auto* stat = reinterpret_cast<volatile uint8_t*>(d->dma_va + s_off);
            hdr->type     = abi::cpu_to_le32(q.is_write ? 1u : 0u);
            hdr->reserved = 0;
            hdr->sector   = abi::cpu_to_le64(q.sector);
            *stat         = 0xFF;

            desc[d0 + 0].addr  = abi::cpu_to_le64(d->dma_pa + h_off);
            desc[d0 + 0].len   = abi::cpu_to_le32(sizeof(VirtioBlkReqHdr));
            desc[d0 + 0].flags = abi::cpu_to_le16(kVringDescFNext);
            desc[d0 + 0].next  = abi::cpu_to_le16(static_cast<uint16_t>(d0 + 1u));

            desc[d0 + 1].addr  = abi::cpu_to_le64(q.phys_buf);
            desc[d0 + 1].len   = abi::cpu_to_le32(q.byte_len);
            desc[d0 + 1].flags = abi::cpu_to_le16(q.is_write ? kVringDescFNext : (kVringDescFNext | kVringDescFWrite));
            desc[d0 + 1].next  = abi::cpu_to_le16(static_cast<uint16_t>(d0 + 2u));

            desc[d0 + 2].addr  = abi::cpu_to_le64(d->dma_pa + s_off);
            desc[d0 + 2].len   = abi::cpu_to_le32(1);
            desc[d0 + 2].flags = abi::cpu_to_le16(kVringDescFWrite);
            desc[d0 + 2].next  = 0;

            avail_ring[d->avail_idx % d->qsz] = abi::cpu_to_le16(d0);
            ++d->avail_idx;
        }
        blk_mb();
        *avail_idx_ptr = abi::cpu_to_le16(d->avail_idx);
        blk_mb();
        d->notify_queue0();

        if (!d->wait_completion(ring, used_idx_ptr)) return false;
        blk_mb();
        for (size_t i = 0; i < n; ++i) {
            const uint32_t s_off = d->buf_off + 0x300u + static_cast<uint32_t>(i);
            if (*reinterpret_cast<volatile uint8_t*>(d->dma_va + s_off) != 0) return false;
        }
        at += n;
    }
    return true;
}

bool vblk_read_sector(BlkDev* self, abi::IoRing& ring, uint64_t sector, char* out_buf, size_t len) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    if (!d->ready) return false;
    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->dma_va + 0x000);
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 2);
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 4);
    auto* used_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->used_off + 2);

    auto* hdr  = reinterpret_cast<volatile VirtioBlkReqHdr*>(d->dma_va + d->buf_off + 0x000);
    auto* data = reinterpret_cast<const volatile char*>(d->dma_va + d->buf_off + 0x100);
    auto* stat = reinterpret_cast<volatile uint8_t*>(d->dma_va + d->buf_off + 0x300);

    hdr->type = 0;
    hdr->reserved = 0;
    hdr->sector = sector;
    *stat = 0xFF;

    desc[0].addr  = d->dma_pa + d->buf_off + 0x000;
    desc[0].len   = sizeof(VirtioBlkReqHdr);
    desc[0].flags = kVringDescFNext;
    desc[0].next  = 1;

    desc[1].addr  = d->dma_pa + d->buf_off + 0x100;
    desc[1].len   = 512;
    desc[1].flags = kVringDescFNext | kVringDescFWrite;
    desc[1].next  = 2;

    desc[2].addr  = d->dma_pa + d->buf_off + 0x300;
    desc[2].len   = 1;
    desc[2].flags = kVringDescFWrite;
    desc[2].next  = 0;

    avail_ring[d->avail_idx % d->qsz] = 0;
    blk_mb();
    *avail_idx_ptr = ++d->avail_idx;
    blk_mb();
    d->notify_queue0();

    if (!d->wait_completion(ring, used_idx_ptr)) return false;
    blk_mb();
    if (*stat != 0) return false;

    const size_t copy_len = len > 512 ? 512 : len;
    for (size_t i = 0; i < copy_len; ++i) out_buf[i] = data[i];
    return true;
}

bool vblk_write_sector(BlkDev* self, abi::IoRing& ring, uint64_t sector, const char* in_buf, size_t len) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    if (!d->ready) return false;
    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->dma_va + 0x000);
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 2);
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 4);
    auto* used_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->used_off + 2);

    auto* hdr  = reinterpret_cast<volatile VirtioBlkReqHdr*>(d->dma_va + d->buf_off);
    auto* data = reinterpret_cast<volatile char*>(d->dma_va + d->buf_off + 0x100);
    auto* stat = reinterpret_cast<volatile uint8_t*>(d->dma_va + d->buf_off + 0x300);

    hdr->type     = 1;
    hdr->reserved = 0;
    hdr->sector   = sector;
    *stat         = 0xFF;

    const size_t copy_len = len > 512 ? 512 : len;
    for (size_t i = 0; i < copy_len; ++i) data[i] = in_buf[i];
    for (size_t i = copy_len; i < 512; ++i) data[i] = 0;

    desc[0].addr  = d->dma_pa + d->buf_off;
    desc[0].len   = sizeof(VirtioBlkReqHdr);
    desc[0].flags = kVringDescFNext;
    desc[0].next  = 1;

    desc[1].addr  = d->dma_pa + d->buf_off + 0x100;
    desc[1].len   = 512;
    desc[1].flags = kVringDescFNext;
    desc[1].next  = 2;

    desc[2].addr  = d->dma_pa + d->buf_off + 0x300;
    desc[2].len   = 1;
    desc[2].flags = kVringDescFWrite;
    desc[2].next  = 0;

    avail_ring[d->avail_idx % d->qsz] = 0;
    blk_mb();
    *avail_idx_ptr = ++d->avail_idx;
    blk_mb();
    d->notify_queue0();

    if (!d->wait_completion(ring, used_idx_ptr)) return false;
    blk_mb();
    return *stat == 0;
}

bool vblk_sync(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    if (!d->ready) return false;
    if (!d->has_flush) return true;
    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->dma_va + 0x000);
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 2);
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 4);
    auto* used_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->used_off + 2);
    auto* hdr  = reinterpret_cast<volatile VirtioBlkReqHdr*>(d->dma_va + d->buf_off);
    auto* stat = reinterpret_cast<volatile uint8_t*>(d->dma_va + d->buf_off + 0x300);

    hdr->type     = kVirtioBlkTFlush;
    hdr->reserved = 0;
    hdr->sector   = 0;
    *stat         = 0xFF;

    desc[0].addr  = d->dma_pa + d->buf_off;
    desc[0].len   = sizeof(VirtioBlkReqHdr);
    desc[0].flags = kVringDescFNext;
    desc[0].next  = 1;

    desc[1].addr  = d->dma_pa + d->buf_off + 0x300;
    desc[1].len   = 1;
    desc[1].flags = kVringDescFWrite;
    desc[1].next  = 0;

    avail_ring[d->avail_idx % d->qsz] = 0;
    blk_mb();
    *avail_idx_ptr = ++d->avail_idx;
    blk_mb();
    d->notify_queue0();

    if (!d->wait_completion(ring, used_idx_ptr)) return false;
    blk_mb();
    return *stat == 0;
}

bool vblk_discard(BlkDev* self, abi::IoRing& ring, uint64_t sector, uint64_t count) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    if (!d->ready || !d->has_discard || d->read_only) return false;
    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->dma_va + 0x000);
    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 2);
    auto* avail_ring = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->avail_off + 4);
    auto* used_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->dma_va + d->used_off + 2);
    auto* hdr  = reinterpret_cast<volatile VirtioBlkReqHdr*>(d->dma_va + d->buf_off);
    auto* seg  = reinterpret_cast<volatile VirtioBlkRange*>(d->dma_va + d->buf_off + 0x100);
    auto* stat = reinterpret_cast<volatile uint8_t*>(d->dma_va + d->buf_off + 0x300);

    const uint32_t max_chunk = d->max_discard_sectors ? d->max_discard_sectors : 0xFFFFFFFFu;
    while (count > 0u) {
        const uint32_t chunk = (count > max_chunk) ? max_chunk : static_cast<uint32_t>(count);
        hdr->type = kVirtioBlkTDiscard;
        hdr->reserved = 0;
        hdr->sector = 0;
        seg->sector = abi::cpu_to_le64(sector);
        seg->sectors     = abi::cpu_to_le32(chunk);
        seg->flags = 0;
        *stat = 0xFF;

        desc[0].addr  = d->dma_pa + d->buf_off;
        desc[0].len   = sizeof(VirtioBlkReqHdr);
        desc[0].flags = kVringDescFNext;
        desc[0].next  = 1;

        desc[1].addr  = d->dma_pa + d->buf_off + 0x100;
        desc[1].len   = sizeof(VirtioBlkRange);
        desc[1].flags = kVringDescFNext;
        desc[1].next  = 2;

        desc[2].addr  = d->dma_pa + d->buf_off + 0x300;
        desc[2].len   = 1;
        desc[2].flags = kVringDescFWrite;
        desc[2].next  = 0;

        avail_ring[d->avail_idx % d->qsz] = 0;
        blk_mb();
        *avail_idx_ptr = ++d->avail_idx;
        blk_mb();
        d->notify_queue0();
        if (!d->wait_completion(ring, used_idx_ptr)) return false;
        blk_mb();
        if (*stat != 0) return false;
        sector += chunk;
        count -= chunk;
    }
    return true;
}

void vblk_suspend(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    d->ready = false;
    (void)d->stop(ring);
}

bool vblk_resume(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    if (d->base.pci_bdf != kNoPci) usr::pci_dma_on(ring, d->base.pci_bdf);
    for (uint32_t i = d->avail_off; i < d->buf_off; ++i) {
        reinterpret_cast<volatile uint8_t*>(d->dma_va)[i] = 0;
    }
    d->avail_idx = 0;
    d->ready = d->program();
    return d->ready;
}

void vblk_release(BlkDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<VirtioBlkDev*>(self);
    if (d->mem.bytes && d->stop(ring)) d->mem.free(ring);
    usr::destroy(d);
}

void bind_ops(VirtioBlkDev& d, abi::IoRing& ring, uint32_t irq) {
    auto cfg_r32 = [&](uint32_t off) -> uint32_t {
        uint32_t v = 0;
        for (uint32_t i = 0; i < 4u; ++i) v |= static_cast<uint32_t>(d.io.cfg_r8(off + i)) << (i * 8u);
        return v;
    };
    d.base.name = "virtio-blk";
    d.base.sectors = 0; // the capacity begins the configuration
    for (uint32_t i = 0; i < sizeof(d.base.sectors); ++i) d.base.sectors |= static_cast<uint64_t>(d.io.cfg_r8(i)) << i * 8u;
    uint32_t max_dma = (d.qsz >= 66u) ? 262144u : (d.qsz >= 18u ? 65536u : 4096u);
    if (d.has_seg_max) {
        const uint32_t seg_max = cfg_r32(12u); // VirtioBlkConfig::seg_max
        if (seg_max > 0u && seg_max < max_dma / 4096u) max_dma = seg_max * 4096u;
    }
    if (d.has_discard) {
        const uint32_t mds = cfg_r32(36u); // VirtioBlkConfig::max_discard_sectors
        if (mds > 0u) d.max_discard_sectors = mds;
    }
    d.base.max_dma_bytes = max_dma;
    d.base.read_sector = vblk_read_sector;
    d.base.write_sector = d.read_only ? nullptr : vblk_write_sector;
    d.base.io_direct_batch = vblk_io_direct_batch;
    d.base.io_direct_sg = vblk_io_direct_sg;
    d.base.io_direct_sg_batch = vblk_io_direct_sg_batch;
    if (d.has_flush) d.base.sync = vblk_sync;
    if (d.has_discard && !d.read_only) d.base.discard = vblk_discard;
    d.base.suspend = vblk_suspend;
    d.base.resume = vblk_resume;
    d.base.release = vblk_release;
    d.base.irq.claim(ring, irq);
}

bool init_modern_or_mmio(VirtioBlkDev& d, abi::IoRing& ring, const abi::PciDevInfo* pinfo) {
    if (pinfo) {
        d.io.reset();
        usr::pci_dma_on(ring, *pinfo);
    }
    // 2 contiguous pages (8 KiB): desc 0x000..0x7FF (up to 128), avail 0x800..0x9FF,
    // used 0xA00..0xEFF, req headers/status/bounce 0x1000..0x1FFF.
    d.avail_off = 0x800;
    d.used_off = 0xA00;
    d.buf_off = 0x1000;
    if (!d.alloc(ring, 8192)) return false;
    d.ready = d.program();
    return d.ready;
}

bool init_legacy(VirtioBlkDev& d, abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    d.io.reset();
    usr::pci_dma_on(ring, pinfo);
    d.io.negotiate(0, false);
    d.qsz = d.io.queue_max(0);
    if (d.qsz < 4 || d.qsz > 1024) return false;
    d.avail_off = 16u * d.qsz;
    d.used_off = (d.avail_off + 6u + 2u * d.qsz + 4095u) & ~4095u;
    d.buf_off = (d.used_off + 6u + 8u * d.qsz + 4095u) & ~4095u;
    if (!d.alloc(ring, d.buf_off + 4096u, 1ULL << 44)) return false;
    d.ready = d.program();
    return d.ready;
}

BlkDev* finish(VirtioBlkDev* d, abi::IoRing& ring, uint32_t irq, bool ok) {
    if (ok) {
        bind_ops(*d, ring, irq);
        return &d->base;
    }
    vblk_release(&d->base, ring);
    return nullptr;
}

} // namespace

BlkDev* probe_virtio_blk_mmio(abi::IoRing& ring, uintptr_t mmio_va, const abi::PciDevInfo& pinfo) {
    if (mmio_va == 0) return nullptr;
    usr::init_heap(&ring);
    auto* d = usr::make<VirtioBlkDev>();
    if (!d) return nullptr;
    bool ok = false;
    if (usr::mmio_r32(mmio_va + usr::kVirtioMmioMagic) == usr::kVirtioMagicVal) {
        ok = d->io.init_mmio_v2(mmio_va, 2u) && init_modern_or_mmio(*d, ring, nullptr);
    } else {
        d->base.pci_bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
        d->io.init_pci_legacy_mmio(mmio_va);
        ok = init_legacy(*d, ring, pinfo);
    }
    return finish(d, ring, pinfo.irq, ok);
}

BlkDev* probe_virtio_blk_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    const uintptr_t cap_va = pinfo.virtio.valid ? abi::pci_bar_va(pinfo, pinfo.virtio.bar_idx) : 0u;
    const uintptr_t mmio_va = abi::pci_bar_va(pinfo, 0);
    const uint16_t port = abi::pci_bar_port(pinfo, 0);
    if (!cap_va && !mmio_va && !port) return nullptr;
    usr::init_heap(&ring);
    auto* d = usr::make<VirtioBlkDev>();
    if (!d) return nullptr;
    d->base.pci_bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    bool ok = false;
    if (cap_va) {
        ok = d->io.init_pci_modern(pinfo, cap_va) && init_modern_or_mmio(*d, ring, &pinfo);
    } else if (mmio_va) {
        d->io.init_pci_legacy_mmio(mmio_va);
        ok = init_legacy(*d, ring, pinfo);
    } else {
#if defined(__i386__) || defined(__x86_64__)
        d->io.init_pci_legacy_io(port);
        ok = init_legacy(*d, ring, pinfo);
#endif
    }
    return finish(d, ring, pinfo.irq, ok);
}

} // namespace blk
