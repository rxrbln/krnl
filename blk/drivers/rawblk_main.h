// Shared entry template for standalone isolated block driver servers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/pci_client.h"
#include "common/shm_map.h"
#include "drivers/blk_drv.h"

namespace blk {

// Shared standalone isolated block driver server harness.
// Spawned dynamically by devmgr with ONLY kCapServer (no global kCapBlk);
// hardware MMIO/PIO, DMA, and IRQ are authorized solely via per-device PCI ownership.
using PciBlkProbeFn = BlkDev* (*)(abi::IoRing&, const abi::PciDevInfo&);

namespace detail {

constexpr uint32_t kRawPageBytes  = 4096u;
constexpr size_t   kRawMaxPages   = 64u;   // up to 256 KiB per scatter/gather request
constexpr uint32_t kRawMaxBytes   = kRawPageBytes * static_cast<uint32_t>(kRawMaxPages);
constexpr size_t   kRawMaxBatch   = abi::kRingCapacity - 1u; // 15 replies + 1 recv fit in one IoRing

struct RawShmPins {
    uint64_t pa[kRawMaxPages]{};
    uint32_t npages = 0;
};

inline RawShmPins* raw_resolve_pins(abi::IoRing& ring, usr::ShmVaMap& shm_cache,
                                    usr::IdMap<RawShmPins>& shm_pins,
                                    uint32_t shm_id, uint32_t need_pages) {
    if (need_pages == 0 || need_pages > kRawMaxPages) return nullptr;
    if (!shm_cache.find(shm_id)) shm_pins.erase(shm_id);
    if (!shm_cache.map(ring, shm_id, 0)) return nullptr;
    RawShmPins* pins = shm_pins.insert(ring, shm_id, RawShmPins{});
    if (!pins) return nullptr;
    while (pins->npages < need_pages) {
        const uint32_t p = pins->npages;
        uint64_t pa = 0;
        abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, shm_id, 0, kRawPageBytes, 1u, 21);
        sqe.offset = static_cast<uint64_t>(p) * kRawPageBytes;
        sqe.aux[0] = reinterpret_cast<uintptr_t>(&pa);
        if (usr::ring_call(ring, sqe) != 0 || pa == 0) return nullptr;
        pins->pa[p] = pa;
        pins->npages = p + 1u;
    }
    return pins;
}

inline size_t raw_build_sg(const BlkDev* dev, const RawShmPins* pins, uint32_t shm_off, uint32_t len,
                           SgSeg* segs, size_t max_segs) {
    size_t n = 0;
    for (uint32_t off = shm_off, left = len, take; left; off += take, left -= take) {
        const uint32_t in_page = off % kRawPageBytes;
        take = (kRawPageBytes - in_page < left) ? (kRawPageBytes - in_page) : left;
        const uint64_t pa = pins->pa[off / kRawPageBytes] + in_page;
        if (dev->dma32 && pa + take > kDma32) return 0;
        if (n && segs[n - 1u].phys_addr + segs[n - 1u].byte_len == pa) {
            segs[n - 1u].byte_len += take;
        } else {
            if (n >= max_segs) return 0;
            segs[n++] = SgSeg{pa, take};
        }
    }
    return n;
}

inline int32_t raw_handle_one(BlkDev* dev, abi::IoRing& ring, usr::ShmVaMap& shm_cache,
                              usr::IdMap<RawShmPins>& shm_pins, const abi::IpcMsg& msg) {
    const uint32_t ss = dev->sector_size ? dev->sector_size : 512u;
    const uint32_t ss_mask = ss - 1u;
    const bool is_read = (msg.op == static_cast<uint32_t>(abi::OpCode::kRead));
    const bool is_write = (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite));
    if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) return abi::kErrOk;
    if (is_read && msg.len == 0) {
        return (!dev->sync || dev->sync(dev, ring)) ? abi::kErrOk : static_cast<int32_t>(abi::kErrIo);
    }
    if ((!is_read && !is_write) || msg.shm_id == 0 || msg.len == 0 || msg.len > kRawMaxBytes ||
        (msg.file_offset & ss_mask) != 0 || (msg.len & ss_mask) != 0) {
        return abi::kErrInval;
    }
    if (is_write && !dev->write_sector) return abi::kErrPerm;

    if (!shm_cache.find(msg.shm_id)) shm_pins.erase(msg.shm_id);
    char* base = shm_cache.map(ring, msg.shm_id, 0);
    if (!base) return abi::kErrInval;
    const uint64_t shm_size = shm_cache.entry(msg.shm_id)->size;
    if (msg.shm_offset > shm_size || msg.len > shm_size - msg.shm_offset) return abi::kErrInval;

    const uint64_t lba = msg.file_offset / ss;
    const uint64_t nsec = msg.len / ss;
    if (lba >= dev->sectors || nsec > dev->sectors - lba) return abi::kErrInval;
    bool done = false;

    if ((dev->io_direct_sg || dev->io_direct_batch) &&
        msg.shm_offset <= kRawMaxBytes && msg.len <= kRawMaxBytes - msg.shm_offset &&
        (msg.shm_offset & ss_mask) == 0) {
        const uint32_t need_pages = (msg.shm_offset + msg.len + kRawPageBytes - 1u) / kRawPageBytes;
        const RawShmPins* pins = raw_resolve_pins(ring, shm_cache, shm_pins, msg.shm_id, need_pages);
        if (pins) {
            SgSeg segs[kRawMaxPages]{};
            const size_t n = raw_build_sg(dev, pins, msg.shm_offset, msg.len, segs, kRawMaxPages);
            if (n > 0) {
                blk_mb();
                if (dev->io_direct_sg) {
                    done = dev->io_direct_sg(dev, ring, is_write, lba, segs, n);
                } else if (n == 1u && dev->io_direct_batch) {
                    DirectReq req{is_write, lba, segs[0].phys_addr, segs[0].byte_len, msg.req_id};
                    done = dev->io_direct_batch(dev, ring, &req, 1u);
                }
                if (!done) {
                    if (auto* ent = shm_cache.entry(msg.shm_id)) ent->owner = msg.client_id;
                }
                blk_mb();
            }
        }
    }

    if (!done) {
        char* target = base + msg.shm_offset;
        const uint32_t cap = dev->max_copy_bytes >= ss ? (dev->max_copy_bytes & ~ss_mask) : ss;
        blk_mb();
        done = true;
        for (uint32_t off = 0; off < msg.len;) {
            uint32_t chunk = msg.len - off;
            if (chunk > cap) chunk = cap;
            const bool ok = is_write
                ? dev->write_sector(dev, ring, lba + off / ss, target + off, chunk)
                : dev->read_sector(dev, ring, lba + off / ss, target + off, chunk);
            if (!ok) {
                done = false;
                break;
            }
            off += chunk;
        }
        blk_mb();
    }
    return done ? static_cast<int32_t>(msg.len) : static_cast<int32_t>(abi::kErrIo);
}

} // namespace detail

[[noreturn]] inline void run_rawblk_driver(PciBlkProbeFn probe_fn) {
    abi::IoRing ring;
    usr::ring_init(ring);

    uint32_t bdf = 0;
    if (!usr::pci_parse_arg(ring, bdf)) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    abi::PciDevInfo pinfo{};
    if (!usr::pci_map_retry(ring, bdf, pinfo)) {
        usr::queue_exit(ring, 2);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    BlkDev* dev = probe_fn(ring, pinfo);
    if (!dev) {
        usr::queue_exit(ring, 3);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    static constexpr char kPath[] = "/dev/rawblk0";
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kPath),
                                                          sizeof(kPath) - 1, abi::kServeBlock, 14));
    if (ep < 0) {
        usr::queue_exit(ring, 4);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    usr::ShmVaMap shm_cache{};
    usr::IdMap<detail::RawShmPins> shm_pins{};
    const uint32_t ss = dev->sector_size ? dev->sector_size : 512u;
    const uint32_t ss_mask = ss - 1u;

    abi::IpcMsg msgs[detail::kRawMaxBatch]{};
    uint32_t reply_ids[detail::kRawMaxBatch]{};
    uint32_t reply_stats[detail::kRawMaxBatch]{};
    size_t nreplies = 0;

    for (;;) {
        for (size_t i = 0; i < nreplies; ++i) {
            usr::ring_push(ring, usr::make_sqe(abi::OpCode::kIpcReply, reply_ids[i], 0, 0, reply_stats[i], 240));
        }
        nreplies = 0;
        usr::ring_push(ring, usr::make_sqe(abi::OpCode::kIpcRecv, static_cast<uint32_t>(ep),
                                           reinterpret_cast<uintptr_t>(&msgs[0]), sizeof(abi::IpcMsg), 0, 241));
        abi::sys_ring_enter(&ring, 0);

        int32_t r0 = abi::kErrAgain;
        uint32_t r0_flags = 0;
        abi::Cqe cqe;
        while (usr::ring_pop_cqe(ring, cqe)) {
            if (cqe.user_data == 241u) {
                r0 = cqe.result;
                r0_flags = cqe.flags;
            }
        }
        if (r0 <= 0) continue;

        size_t nmsgs = 1u;
        bool more = dev->io_direct_batch && (r0_flags & abi::kCqeFlagMore) != 0;
        while (more && nmsgs < detail::kRawMaxBatch) {
            usr::ring_push(ring, usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
                                               reinterpret_cast<uintptr_t>(&msgs[nmsgs]),
                                               sizeof(abi::IpcMsg), abi::kIpcRecvNoWait, 242));
            abi::sys_ring_enter(&ring, 0);
            int32_t pr = abi::kErrAgain;
            uint32_t pflags = 0;
            while (usr::ring_pop_cqe(ring, cqe)) {
                if (cqe.user_data == 242u) {
                    pr = cqe.result;
                    pflags = cqe.flags;
                }
            }
            if (pr <= 0) break;
            ++nmsgs;
            more = (pflags & abi::kCqeFlagMore) != 0;
        }

        // Try to submit consecutive single-segment non-conflicting direct DMA requests in one batch.
        size_t idx = 0;
        while (idx < nmsgs) {
            DirectReq breqs[detail::kRawMaxBatch]{};
            uint32_t saved_shm_ids[detail::kRawMaxBatch]{};
            uint32_t saved_owners[detail::kRawMaxBatch]{};
            size_t bcount = 0;
            if (dev->io_direct_batch && nmsgs - idx >= 2u) {
                for (size_t j = idx; j < nmsgs; ++j) {
                    const abi::IpcMsg& m = msgs[j];
                    const bool is_read = (m.op == static_cast<uint32_t>(abi::OpCode::kRead));
                    const bool is_write = (m.op == static_cast<uint32_t>(abi::OpCode::kWrite));
                    if ((!is_read && !is_write) || m.shm_id == 0 || m.len == 0 ||
                        m.len > detail::kRawMaxBytes || m.len > dev->max_dma_bytes ||
                        (m.file_offset & ss_mask) != 0 || (m.len & ss_mask) != 0 ||
                        (m.shm_offset & ss_mask) != 0 || (is_write && !dev->write_sector)) {
                        break;
                    }
                    const uint64_t lba = m.file_offset / ss;
                    const uint64_t nsec = m.len / ss;
                    if (lba >= dev->sectors || nsec > dev->sectors - lba) break;
                    if (m.shm_offset > detail::kRawMaxBytes || m.len > detail::kRawMaxBytes - m.shm_offset) break;
                    if (!shm_cache.find(m.shm_id)) shm_pins.erase(m.shm_id);
                    if (!shm_cache.map(ring, m.shm_id, 0)) break;
                    auto* ent = shm_cache.entry(m.shm_id);
                    if (!ent) break;
                    const uint64_t shm_size = ent->size;
                    if (m.shm_offset > shm_size || m.len > shm_size - m.shm_offset) break;
                    const uint32_t need_pages = (m.shm_offset + m.len + detail::kRawPageBytes - 1u) / detail::kRawPageBytes;
                    const detail::RawShmPins* pins = detail::raw_resolve_pins(ring, shm_cache, shm_pins, m.shm_id, need_pages);
                    if (!pins) break;
                    SgSeg segs[detail::kRawMaxPages]{};
                    if (detail::raw_build_sg(dev, pins, m.shm_offset, m.len, segs, detail::kRawMaxPages) != 1u) break;

                    bool conflict = false;
                    for (size_t k = 0; k < bcount; ++k) {
                        if (!is_write && !breqs[k].is_write) continue;
                        const uint64_t klba = breqs[k].sector;
                        const uint64_t knsec = breqs[k].byte_len / ss;
                        // Overflow-safe interval overlap check (both lba+nsec and klba+knsec <= dev->sectors).
                        if (lba - klba < knsec || klba - lba < nsec) {
                            conflict = true;
                            break;
                        }
                    }
                    if (conflict) break;
                    // Pin entry owner so subsequent shm_cache.map() calls in this batch cannot evict active DMA pages.
                    saved_shm_ids[bcount] = m.shm_id;
                    saved_owners[bcount] = ent->owner;
                    if (ent->owner == 0u) ent->owner = 0xFFFFFFFFu;
                    breqs[bcount++] = DirectReq{is_write, lba, segs[0].phys_addr, segs[0].byte_len, m.req_id};
                }
            }

            if (bcount >= 2u) {
                blk_mb();
                const bool ok = dev->io_direct_batch(dev, ring, breqs, bcount);
                blk_mb();
                for (size_t k = bcount; k-- > 0;) {
                    if (auto* ent = shm_cache.entry(saved_shm_ids[k])) ent->owner = saved_owners[k];
                }
                for (size_t k = 0; k < bcount; ++k) {
                    const abi::IpcMsg& m = msgs[idx + k];
                    const int32_t rc = ok ? static_cast<int32_t>(m.len) : static_cast<int32_t>(abi::kErrIo);
                    if (!ok) {
                        if (auto* ent = shm_cache.entry(m.shm_id)) ent->owner = m.client_id;
                    }
                    reply_ids[nreplies] = m.req_id;
                    reply_stats[nreplies] = static_cast<uint32_t>(rc);
                    ++nreplies;
                }
                idx += bcount;
                continue;
            }
            for (size_t k = bcount; k-- > 0;) {
                if (auto* ent = shm_cache.entry(saved_shm_ids[k])) ent->owner = saved_owners[k];
            }

            const abi::IpcMsg& m = msgs[idx];
            const int32_t rc = detail::raw_handle_one(dev, ring, shm_cache, shm_pins, m);
            reply_ids[nreplies] = m.req_id;
            reply_stats[nreplies] = static_cast<uint32_t>(rc);
            ++nreplies;
            ++idx;
        }
    }
}

} // namespace blk
