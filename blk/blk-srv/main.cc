// Block device server exposing raw disks and MBR/GPT/APM partitions under /dev/blk*
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pci_client.h"
#include "abi/endian.h"
#include "common/lru_cache.h"
#include "common/ring_client.h"
#include "drivers/blk_drv.h"
#include "usr/usr.h"

namespace {

inline void mb() { blk::blk_mb(); }

constexpr size_t kMaxShmPages = 16; // pinned pages per client SHM: one 64 KiB scatter/gather request

struct ShmPins {
    uint64_t pa[kMaxShmPages];
    uint32_t npages;
};

usr::ShmVaMap g_shm;
usr::IdMap<ShmPins> g_shm_pins;

inline void fast_copy(void* dst, const void* src, size_t n) {
    auto* d = reinterpret_cast<uint8_t*>(dst);
    const auto* s = reinterpret_cast<const uint8_t*>(src);
    if (((reinterpret_cast<uintptr_t>(d) | reinterpret_cast<uintptr_t>(s)) & 7u) == 0) {
        auto* d64 = reinterpret_cast<uint64_t*>(d);
        const auto* s64 = reinterpret_cast<const uint64_t*>(s);
        size_t w = n >> 3;
        while (w >= 4) {
            d64[0] = s64[0];
            d64[1] = s64[1];
            d64[2] = s64[2];
            d64[3] = s64[3];
            d64 += 4;
            s64 += 4;
            w -= 4;
        }
        while (w > 0) {
            *d64++ = *s64++;
            --w;
        }
        d = reinterpret_cast<uint8_t*>(d64);
        s = reinterpret_cast<const uint8_t*>(s64);
        n &= 7u;
    }
    while (n > 0) {
        *d++ = *s++;
        --n;
    }
}

// The pins end with the mapping.
char* map_client_shm(abi::IoRing& ring, uint32_t shm_id) {
    if (!g_shm.find(shm_id)) g_shm_pins.erase(shm_id);
    return g_shm.map(ring, shm_id, 0);
}

ShmPins* resolve_client_shm_pages(abi::IoRing& ring, uint32_t shm_id, uint32_t need_pages) {
    if (need_pages == 0 || need_pages > kMaxShmPages || !map_client_shm(ring, shm_id)) return nullptr;
    ShmPins* pins = g_shm_pins.insert(ring, shm_id, ShmPins{});
    if (!pins) return nullptr;
    while (pins->npages < need_pages) {
        const uint32_t p = pins->npages;
        uint64_t pa = 0;
        abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, shm_id, 0, 4096u, 1u, 201);
        sqe.offset = static_cast<uint64_t>(p) * 4096u;
        sqe.aux[0] = reinterpret_cast<uintptr_t>(&pa);
        if (usr::ring_call(ring, sqe) != 0 || pa == 0) return nullptr;
        pins->pa[p] = pa;
        pins->npages = p + 1u;
    }
    return pins;
}

// Open sector ranges per disk: exclusive holders (mounted filesystems, mkfs) exclude each other on overlapping
// disks and partitions, like Linux O_EXCL claims; plain opens (readers, dd) never conflict.
class OpenTable {
public:
    struct Open {
        uint32_t fid;
        uint32_t disk;
        uint64_t lo, hi; // sectors [lo, hi)
        bool excl;
    };

    // fid (> 0) on success, kErrBusy on conflict
    int32_t claim(uint32_t disk, uint64_t lo, uint64_t hi, bool excl) {
        for (size_t i = 0; i < n_; ++i) {
            const Open& o = v_[i];
            if (excl && o.excl && o.disk == disk && o.lo < hi && lo < o.hi) return abi::kErrBusy;
        }
        if (n_ == cap_ && !grow()) return abi::kErrNoMem;
        do next_ = (next_ + 1) & 0x7fffffffu; while (!next_ || find(next_) < n_);
        v_[n_++] = Open{next_, disk, lo, hi, excl};
        return static_cast<int32_t>(next_);
    }

    bool in_use(uint32_t disk) const {
        for (size_t i = 0; i < n_; ++i) if (v_[i].disk == disk) return true;
        return false;
    }

    void release(uint32_t fid) {
        const size_t i = find(fid);
        if (i < n_) v_[i] = v_[--n_];
    }

private:
    size_t find(uint32_t fid) const {
        size_t i = 0;
        while (i < n_ && v_[i].fid != fid) ++i;
        return i;
    }
    bool grow() {
        const size_t cap = cap_ ? cap_ * 2 : 16;
        auto* nv = static_cast<Open*>(usr::malloc(cap * sizeof(Open)));
        if (!nv) return false;
        for (size_t i = 0; i < n_; ++i) nv[i] = v_[i];
        usr::free(v_);
        v_ = nv, cap_ = cap;
        return true;
    }

    Open* v_ = nullptr;
    size_t n_ = 0, cap_ = 0;
    uint32_t next_ = 0;
};

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t task_id) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    blk::BlkDev* devs[2]{};
    const size_t dev_cnt = blk::probe_blk_all(ring, devs, 2, static_cast<uint32_t>(task_id));
    blk::BlkDev* dev = devs[0];
    blk::BlkDev* dev1 = (dev_cnt > 1) ? devs[1] : nullptr;
    uint8_t* ramdisk = nullptr;
    constexpr uint32_t kRamdiskBaseSec = 64;
    constexpr uint32_t kRamdiskSectors = 448; // 224 KiB demand-zero fallback RAM disk for non-VirtIO targets
    if (!dev) {
        // The end of the SHM slot array lies outside a 4 MiB user window.
        uint64_t rd_va = 0;
        abi::Sqe map = usr::make_sqe(abi::OpCode::kMap, 0, 0, kRamdiskSectors * 512u,
                                      abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 107);
        map.aux[0] = reinterpret_cast<uintptr_t>(&rd_va);
        if (usr::ring_call(ring, map) == 0) {
            ramdisk = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(rd_va));
        }
    }

    static constexpr char kDevPath[] = "/dev/blk0";
    const int32_t ep_disk = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                               reinterpret_cast<uintptr_t>(kDevPath),
                                                               sizeof(kDevPath) - 1, abi::kServeOpenNotify, 102));

    int32_t ep_disk1 = -1;
    if (dev1) {
        static constexpr char kDev1Path[] = "/dev/blk1";
        ep_disk1 = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                      reinterpret_cast<uintptr_t>(kDev1Path),
                                                      sizeof(kDev1Path) - 1, abi::kServeOpenNotify, 102));
    }

    static constexpr char kAlias[] = "/disk0";
    abi::Sqe bind_sqe = usr::make_sqe(abi::OpCode::kBind, 0,
                                      reinterpret_cast<uintptr_t>(kAlias),
                                      sizeof(kAlias) - 1, 0, 103);
    bind_sqe.aux[0] = reinterpret_cast<uintptr_t>(kDevPath);
    bind_sqe.aux[1] = sizeof(kDevPath) - 1;
    usr::ring_call(ring, bind_sqe);

    // Parse Apple Partition Map (APM), GPT, or MBR (+ EBR extended) partition table
    // and expose /dev/blk0p1..p16 plus /dev/blk0.parts.
    constexpr size_t kMaxParts = 16;
    struct DiskPart {
        bool     valid;
        uint8_t  type;
        uint32_t start_lba;
        uint32_t sectors;
        int32_t  ep;
        char     label[24];
    };
    static constexpr const char* kPartPaths[kMaxParts] = {
        "/dev/blk0p1",  "/dev/blk0p2",  "/dev/blk0p3",  "/dev/blk0p4",
        "/dev/blk0p5",  "/dev/blk0p6",  "/dev/blk0p7",  "/dev/blk0p8",
        "/dev/blk0p9",  "/dev/blk0p10", "/dev/blk0p11", "/dev/blk0p12",
        "/dev/blk0p13", "/dev/blk0p14", "/dev/blk0p15", "/dev/blk0p16",
    };
    DiskPart parts[kMaxParts]{};
    const char* part_scheme = "none";
    auto register_part = [&](size_t idx, uint8_t ptype, uint32_t start, uint32_t count, const char* lbl) {
        if (idx >= kMaxParts || count == 0) return;
        parts[idx].valid = true;
        parts[idx].type = ptype;
        parts[idx].start_lba = start;
        parts[idx].sectors = count;
        size_t j = 0;
        if (lbl) {
            while (lbl[j] != '\0' && j + 1 < sizeof(parts[idx].label)) {
                parts[idx].label[j] = lbl[j];
                ++j;
            }
        }
        parts[idx].label[j] = '\0';
        parts[idx].ep = usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kServe, 0,
            reinterpret_cast<uintptr_t>(kPartPaths[idx]),
            usr::cstr_len(kPartPaths[idx]), abi::kServeOpenNotify, 103));
    };
    if (dev) {
        char sec0[512]{};
        if (dev->read_sector(dev, ring, 0, sec0, 512)) {
            bool parsed = false;
            // 1. Apple Partition Map (APM): "ER" Driver Descriptor Map at block 0 or "PM" at block 1.
            uint32_t apm_blk_sz = 512u;
            bool try_apm = false;
            if (sec0[0] == 'E' && sec0[1] == 'R') {
                const uint16_t bsz = abi::rd_be16(reinterpret_cast<const uint8_t*>(sec0 + 2));
                if (bsz == 512u || bsz == 2048u) {
                    apm_blk_sz = bsz;
                    try_apm = true;
                }
            }
            char sec1[512]{};
            const uint32_t sec_per_blk = apm_blk_sz / 512u;
            if (!try_apm && dev->read_sector(dev, ring, 1, sec1, 512) && sec1[0] == 'P' && sec1[1] == 'M') {
                try_apm = true;
            }
            if (try_apm && dev->read_sector(dev, ring, sec_per_blk, sec1, 512) &&
                sec1[0] == 'P' && sec1[1] == 'M') {
                const uint32_t map_cnt = abi::rd_be32(reinterpret_cast<const uint8_t*>(sec1 + 4));
                if (map_cnt > 0 && map_cnt <= 256u) {
                    parsed = true;
                    part_scheme = "APM";
                    size_t pidx = 0;
                    for (uint32_t m = 0; m < map_cnt && pidx < kMaxParts; ++m) {
                        char psec[512]{};
                        if (!dev->read_sector(dev, ring, (1u + m) * sec_per_blk, psec, 512)) break;
                        if (psec[0] != 'P' || psec[1] != 'M') break;
                        const uint32_t pstart = abi::rd_be32(reinterpret_cast<const uint8_t*>(psec + 8)) * sec_per_blk;
                        const uint32_t pcount = abi::rd_be32(reinterpret_cast<const uint8_t*>(psec + 12)) * sec_per_blk;
                        char ptype_str[24]{};
                        for (size_t k = 0; k < 23 && psec[48 + k] != '\0'; ++k) ptype_str[k] = psec[48 + k];
                        // Skip Apple_Free gaps; expose partition map & all real Apple/Unix partitions.
                        if (ptype_str[0] == 'A' && ptype_str[6] == 'F' && ptype_str[7] == 'r' &&
                            ptype_str[8] == 'e' && ptype_str[9] == 'e') {
                            continue;
                        }
                        uint8_t code = 0xAFu; // Apple HFS/APM default
                        if (ptype_str[0] == 'A' && ptype_str[6] == 'U' && ptype_str[7] == 'N') code = 0x83u;
                        register_part(pidx++, code, pstart, pcount, ptype_str);
                    }
                }
            }
            // 2. GPT (GUID Partition Table): protective MBR (0xEE) or "EFI PART" at LBA 1.
            if (!parsed && static_cast<uint8_t>(sec0[510]) == 0x55u && static_cast<uint8_t>(sec0[511]) == 0xAAu) {
                bool has_ee = false;
                for (size_t i = 0; i < 4; ++i) {
                    if (static_cast<uint8_t>(sec0[446 + i * 16 + 4]) == 0xEEu) has_ee = true;
                }
                if (has_ee) {
                    char gpt_hdr[512]{};
                    if (dev->read_sector(dev, ring, 1, gpt_hdr, 512) &&
                        gpt_hdr[0] == 'E' && gpt_hdr[1] == 'F' && gpt_hdr[2] == 'I' && gpt_hdr[3] == ' ' &&
                        gpt_hdr[4] == 'P' && gpt_hdr[5] == 'A' && gpt_hdr[6] == 'R' && gpt_hdr[7] == 'T') {
                        const uint64_t ent_lba = abi::rd_le64(reinterpret_cast<const uint8_t*>(gpt_hdr + 72));
                        const uint32_t ent_cnt = abi::rd_le32(reinterpret_cast<const uint8_t*>(gpt_hdr + 80));
                        const uint32_t ent_sz  = abi::rd_le32(reinterpret_cast<const uint8_t*>(gpt_hdr + 84));
                        if (ent_sz >= 128u && ent_sz <= 512u && (512u % ent_sz) == 0 && ent_cnt > 0) {
                            parsed = true;
                            part_scheme = "GPT";
                            const uint32_t per_sec = 512u / ent_sz;
                            const uint32_t max_ent = (ent_cnt < 128u) ? ent_cnt : 128u;
                            size_t pidx = 0;
                            char gpt_ent[512]{};
                            uint32_t loaded_sec = 0xFFFFFFFFu;
                            for (uint32_t i = 0; i < max_ent && pidx < kMaxParts; ++i) {
                                const uint32_t s_idx = i / per_sec;
                                if (s_idx != loaded_sec) {
                                    if (!dev->read_sector(dev, ring, ent_lba + s_idx, gpt_ent, 512)) break;
                                    loaded_sec = s_idx;
                                }
                                const uint8_t* e = reinterpret_cast<const uint8_t*>(gpt_ent + (i % per_sec) * ent_sz);
                                bool nonempty = false;
                                for (size_t g = 0; g < 16; ++g) if (e[g] != 0) { nonempty = true; break; }
                                if (!nonempty) continue;
                                const uint64_t first = abi::rd_le64(e + 32);
                                const uint64_t last  = abi::rd_le64(e + 40);
                                if (first > 0 && last >= first) {
                                    const uint32_t g0 = abi::rd_le32(e);
                                    const char* glbl = (g0 == 0xC12A7328u) ? "EFI_System"
                                                     : (g0 == 0x0FC63DAFu) ? "Linux_FS"
                                                     : (g0 == 0xEBD0A0A2u) ? "Basic_Data"
                                                     : (g0 == 0x48465300u) ? "Apple_HFS+"
                                                                           : "GPT_Part";
                                    const uint8_t pcode = (g0 == 0xC12A7328u) ? 0xEFu
                                                        : (g0 == 0xEBD0A0A2u) ? 0x0Cu
                                                        : (g0 == 0x48465300u) ? 0xAFu : 0x83u;
                                    register_part(pidx++, pcode, static_cast<uint32_t>(first),
                                                  static_cast<uint32_t>(last - first + 1u), glbl);
                                }
                            }
                        }
                    }
                }
            }
            // 3. Standard MBR (+ EBR extended/logical partitions 0x05/0x0F).
            if (!parsed && static_cast<uint8_t>(sec0[510]) == 0x55u && static_cast<uint8_t>(sec0[511]) == 0xAAu) {
                part_scheme = "MBR";
                uint32_t ext_base = 0;
                for (size_t i = 0; i < 4; ++i) {
                    const uint8_t* e = reinterpret_cast<const uint8_t*>(sec0 + 446 + i * 16);
                    const uint8_t ptype = e[4];
                    const uint32_t start = abi::rd_le32(e + 8);
                    const uint32_t count = abi::rd_le32(e + 12);
                    if (ptype == 0 || count == 0) continue;
                    if (ptype == 0x05u || ptype == 0x0Fu) {
                        ext_base = start;
                        continue;
                    }
                    const char* mlbl = (ptype == 0x83u) ? "Linux"
                                     : (ptype == 0x0Bu || ptype == 0x0Cu) ? "FAT32"
                                     : (ptype == 0xEFu) ? "EFI" : "MBR";
                    register_part(i, ptype, start, count, mlbl);
                }
                if (ext_base != 0) {
                    uint32_t ebr_lba = ext_base;
                    size_t log_idx = 4;
                    for (int chain = 0; chain < 12 && log_idx < kMaxParts; ++chain) {
                        char ebr[512]{};
                        if (!dev->read_sector(dev, ring, ebr_lba, ebr, 512) ||
                            static_cast<uint8_t>(ebr[510]) != 0x55u ||
                            static_cast<uint8_t>(ebr[511]) != 0xAAu) break;
                        const uint8_t* e0 = reinterpret_cast<const uint8_t*>(ebr + 446);
                        if (e0[4] != 0 && abi::rd_le32(e0 + 12) > 0) {
                            register_part(log_idx++, e0[4], ebr_lba + abi::rd_le32(e0 + 8),
                                          abi::rd_le32(e0 + 12), "Logical");
                        }
                        const uint8_t* e1 = reinterpret_cast<const uint8_t*>(ebr + 446 + 16);
                        const uint32_t next_off = abi::rd_le32(e1 + 8);
                        if (e1[4] == 0 || next_off == 0) break;
                        ebr_lba = ext_base + next_off;
                    }
                }
            }
        }
    }
    static constexpr char kPartsInfoPath[] = "/dev/blk0.parts";
    const int32_t ep_parts = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kPartsInfoPath),
        sizeof(kPartsInfoPath) - 1, 0, 104));
    static constexpr char kBlkCtlPath[] = "/dev/blk0.ctl";
    const int32_t ep_ctl = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kBlkCtlPath),
        sizeof(kBlkCtlPath) - 1, 0, 107));

    uint32_t cache_dma_multi = 0;

    // Allocate up to 64 KiB contiguous DMA bounce buffer for single-doorbell multi-sector DMA
    uintptr_t cache_dma_va =
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
        0x0000001000180000ULL;
#else
        0x10180000U;
#endif
    uint64_t cache_dma_pa = 0;
    uint32_t cache_dma_bytes = 0;
    if (dev && dev->io_direct_batch) {
        const uint32_t want_bytes = (dev->max_dma_bytes >= 65536u) ? 65536u : 4096u;
        abi::Sqe dsqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, cache_dma_va, want_bytes, 0, 108);
        dsqe.aux[0] = reinterpret_cast<uintptr_t>(&cache_dma_pa);
        if (usr::ring_call(ring, dsqe) == 0 && cache_dma_pa != 0) {
            cache_dma_bytes = want_bytes;
        } else if (want_bytes > 4096u) {
            cache_dma_pa = 0;
            dsqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, cache_dma_va, 4096u, 0, 108);
            dsqe.aux[0] = reinterpret_cast<uintptr_t>(&cache_dma_pa);
            if (usr::ring_call(ring, dsqe) == 0 && cache_dma_pa != 0) {
                cache_dma_bytes = 4096u;
            } else {
                cache_dma_pa = 0;
            }
        } else {
            cache_dma_pa = 0;
        }
    }

    // Fixed-VA DMA comes first so the kernel places the cache's kMap region around it.
    usr::BlockLruCache blk_cache;
    // Dynamically scaled kMap-backed O(1) hash+LRU 4 KiB page/block cache (~2% of usable RAM).
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
    constexpr size_t kBlkCacheMinBytes = 256u * 1024u;
    constexpr size_t kBlkCacheMaxBytes = 16u * 1024u * 1024u;
#elif defined(__mips__) || defined(__sparc__) || (defined(__powerpc__) && !defined(__powerpc64__))
    // 4 MiB user window: leave room for client SHM mappings.
    constexpr size_t kBlkCacheMinBytes = 128u * 1024u;
    constexpr size_t kBlkCacheMaxBytes = 1024u * 1024u;
#else
    constexpr size_t kBlkCacheMinBytes = 128u * 1024u;
    constexpr size_t kBlkCacheMaxBytes = 4u * 1024u * 1024u;
#endif
    blk_cache.init_scaled(ring, 4096u, 5u, kBlkCacheMinBytes, kBlkCacheMaxBytes, 8u);

    auto hw_write_raw = [&](uint64_t sec, const void* src, uint32_t bytes) -> bool {
        mb();
        const uint32_t nsec = (bytes + 511u) / 512u;
        const auto* s = reinterpret_cast<const uint8_t*>(src);
        if (dev && dev->io_direct_batch && cache_dma_pa != 0 && cache_dma_bytes >= 512u &&
            (bytes & 511u) == 0 && bytes > 0) {
            uint32_t max_chunk = cache_dma_bytes;
            if (dev->max_dma_bytes >= 512u && dev->max_dma_bytes < max_chunk) {
                max_chunk = dev->max_dma_bytes & ~511u;
            }
            auto* b = reinterpret_cast<uint8_t*>(cache_dma_va);
            uint32_t off = 0;
            while (off < bytes) {
                const uint32_t rem = bytes - off;
                const uint32_t chunk = (rem > max_chunk) ? max_chunk : rem;
                fast_copy(b, s + off, chunk);
                blk::DirectReq req{true, sec + (off / 512u), cache_dma_pa, chunk, 0};
                mb();
                const bool ok = dev->io_direct_batch(dev, ring, &req, 1);
                mb();
                if (!ok) return false;
                if (chunk > 512u) ++cache_dma_multi;
                off += chunk;
            }
            return true;
        } else if (dev) {
            for (uint32_t i = 0; i < nsec; ++i) {
                const uint32_t chunk = (bytes - i * 512u > 512u) ? 512u : (bytes - i * 512u);
                if (!dev->write_sector(dev, ring, sec + i, reinterpret_cast<const char*>(s + i * 512u), chunk)) {
                    return false;
                }
            }
            return true;
        } else if (ramdisk && sec >= kRamdiskBaseSec &&
                   sec - kRamdiskBaseSec <= kRamdiskSectors &&
                   nsec <= kRamdiskSectors - (sec - kRamdiskBaseSec)) {
            uint8_t* slot = ramdisk + static_cast<size_t>(sec - kRamdiskBaseSec) * 512u;
            for (size_t i = 0; i < bytes; ++i) slot[i] = s[i];
            return true;
        }
        return ramdisk != nullptr;
    };
    auto hw_read_raw = [&](uint64_t sec, void* dst, uint32_t bytes) -> bool {
        const uint32_t nsec = (bytes + 511u) / 512u;
        auto* d = reinterpret_cast<uint8_t*>(dst);
        bool ok = true;
        if (dev && dev->io_direct_batch && cache_dma_pa != 0 && cache_dma_bytes >= 512u &&
            (bytes & 511u) == 0 && bytes > 0) {
            uint32_t max_chunk = cache_dma_bytes;
            if (dev->max_dma_bytes >= 512u && dev->max_dma_bytes < max_chunk) {
                max_chunk = dev->max_dma_bytes & ~511u;
            }
            const auto* b = reinterpret_cast<const uint8_t*>(cache_dma_va);
            uint32_t off = 0;
            while (off < bytes) {
                const uint32_t rem = bytes - off;
                const uint32_t chunk = (rem > max_chunk) ? max_chunk : rem;
                blk::DirectReq req{false, sec + (off / 512u), cache_dma_pa, chunk, 0};
                mb();
                if (dev->io_direct_batch(dev, ring, &req, 1)) {
                    mb();
                    fast_copy(d + off, b, chunk);
                    if (chunk > 512u) ++cache_dma_multi;
                } else {
                    mb();
                    for (uint32_t i = off; i < bytes; ++i) d[i] = 0;
                    ok = false;
                    break;
                }
                off += chunk;
            }
        } else if (dev) {
            for (uint32_t i = 0; i < nsec; ++i) {
                const uint32_t chunk = (bytes - i * 512u > 512u) ? 512u : (bytes - i * 512u);
                if (!dev->read_sector(dev, ring, sec + i, reinterpret_cast<char*>(d + i * 512u), chunk)) {
                    for (uint32_t b = 0; b < chunk; ++b) d[i * 512u + b] = 0;
                    ok = false;
                }
            }
        } else if (ramdisk && sec >= kRamdiskBaseSec &&
                   sec - kRamdiskBaseSec <= kRamdiskSectors &&
                   nsec <= kRamdiskSectors - (sec - kRamdiskBaseSec)) {
            const uint8_t* slot = ramdisk + static_cast<size_t>(sec - kRamdiskBaseSec) * 512u;
            for (size_t i = 0; i < bytes; ++i) d[i] = slot[i];
        } else {
            for (size_t i = 0; i < bytes; ++i) d[i] = 0;
            if (!ramdisk) ok = false;
        }
        mb();
        return ok;
    };
    auto cache_writeback_page = [&](uint64_t page_idx, uint8_t* data) {
        hw_write_raw(page_idx << 3, data, 4096u);
    };
    auto cache_flush_all = [&]() {
        blk_cache.flush_all(cache_writeback_page);
    };
    auto cache_flush_range = [&](uint64_t first_sec, uint32_t nsecs) {
        if (!blk_cache.ready() || nsecs == 0 || blk_cache.stats().dirty_slots == 0) return;
        const uint64_t p0 = first_sec >> 3;
        const uint64_t p1 = (first_sec + nsecs - 1u) >> 3;
        for (uint64_t p = p0; p <= p1; ++p) {
            blk_cache.flush_key(p, cache_writeback_page);
        }
    };
    auto cache_invalidate_range = [&](uint64_t first_sec, uint32_t nsecs) {
        if (!blk_cache.ready() || nsecs == 0) return;
        cache_flush_range(first_sec, nsecs);
        const uint64_t p0 = first_sec >> 3;
        const uint64_t p1 = (first_sec + nsecs - 1u) >> 3;
        for (uint64_t p = p0; p <= p1; ++p) {
            blk_cache.invalidate(p);
        }
    };

    OpenTable opens;
    // Disk index and sector range of a disk or partition endpoint
    auto ep_range = [&](int32_t ep, uint32_t& disk, uint64_t& lo, uint64_t& hi) {
        disk = 0, lo = 0, hi = ~uint64_t{0};
        if (ep == ep_disk) return true;
        if (dev1 && ep_disk1 >= 0 && ep == ep_disk1) return disk = 1, true;
        for (size_t i = 0; i < kMaxParts; ++i)
            if (parts[i].valid && ep == parts[i].ep) return lo = parts[i].start_lba, hi = lo + parts[i].sectors, true;
        return false;
    };
    // Hands the unused second disk's controller back, for example to an isolated driver
    auto detach_disk1 = [&]() {
        if (!dev1 || !dev1->release || !dev1->pci_bdf || opens.in_use(1)) return false;
        char row[8];
        usr::pci_format_bdf(row, dev1->pci_bdf);
        dev1->release(dev1, ring);
        dev1 = nullptr;
        return usr::pci_unbind(ring, row) >= 0;
    };

    abi::IpcMsg msg;
    bool has_reply = false;
    bool has_pending_msg = false;
    uint32_t reply_req_id = 0;
    uint32_t reply_status = 0;
    for (;;) {
        int32_t r = 1;
        if (has_pending_msg) {
            has_pending_msg = false;
        } else {
            r = usr::ipc_reply_and_recv(ring, abi::kIpcRecvAny, &msg,
                                        has_reply, reply_req_id, reply_status);
            has_reply = false;
        }
        if (r > 0) {
            const int32_t cur_ep = static_cast<int32_t>(msg.reserved);
            int32_t reply_code = abi::kErrOk;
            uint32_t odisk;
            uint64_t olo, ohi;
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose) && msg.fid) opens.release(msg.fid);
            if (msg.op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
                reply_code = ep_range(cur_ep, odisk, olo, ohi)
                                 ? opens.claim(odisk, olo, ohi, (msg.file_offset & abi::kOpenExclusive) != 0)
                                 : abi::kErrInval;
            } else if (cur_ep == ep_ctl) {
                if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead) && msg.shm_id != 0 && msg.len > 0) {
                    char* dst = map_client_shm(ring, msg.shm_id);
                    if (dst && msg.shm_offset <= 262144u && msg.len <= 262144u - msg.shm_offset) {
                        char ctxt[256]{};
                        const usr::CacheStats& cst = blk_cache.stats();
                        size_t pos = 0;
                        pos = usr::append_str(ctxt, pos, "drv=");
                        pos = usr::append_str(ctxt, pos, (dev && dev->name) ? dev->name : "ramdisk");
                        pos = usr::append_str(ctxt, pos, " hits=");
                        pos = usr::append_uint(ctxt, pos, cst.hits);
                        pos = usr::append_str(ctxt, pos, " misses=");
                        pos = usr::append_uint(ctxt, pos, cst.misses);
                        pos = usr::append_str(ctxt, pos, " dirty=");
                        pos = usr::append_uint(ctxt, pos, cst.dirty_slots);
                        pos = usr::append_str(ctxt, pos, " dirty_flushes=");
                        pos = usr::append_uint(ctxt, pos, cst.dirty_writes);
                        pos = usr::append_str(ctxt, pos, " evictions=");
                        pos = usr::append_uint(ctxt, pos, cst.evictions);
                        pos = usr::append_str(ctxt, pos, " dma_multi=");
                        pos = usr::append_uint(ctxt, pos, cache_dma_multi);
                        pos = usr::append_str(ctxt, pos, " slots=");
                        pos = usr::append_uint(ctxt, pos, cst.slots);
                        pos = usr::append_str(ctxt, pos, " bytes=");
                        pos = usr::append_uint(ctxt, pos, cst.capacity_bytes);
                        if (dev1) {
                            pos = usr::append_str(ctxt, pos, " blk1=");
                            pos = usr::append_str(ctxt, pos, dev1->name ? dev1->name : "disk");
                        }
                        ctxt[pos++] = '\n';
                        // Honour the read offset, so readers reach EOF.
                        const size_t off = msg.file_offset < pos ? static_cast<size_t>(msg.file_offset) : pos;
                        const size_t n = (pos - off < msg.len) ? pos - off : msg.len;
                        for (size_t k = 0; k < n; ++k) dst[msg.shm_offset + k] = ctxt[off + k];
                        if (n < msg.len) dst[msg.shm_offset + n] = '\0';
                        reply_code = static_cast<int32_t>(n);
                    } else {
                        reply_code = abi::kErrInval;
                    }
                } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
                    static constexpr char kDetach[] = "detach blk1";
                    size_t m = 0;
                    while (!msg.shm_id && m < sizeof(kDetach) - 1 && m < msg.len && msg.data[m] == kDetach[m]) ++m;
                    reply_code = static_cast<int32_t>(msg.len);
                    if (m < sizeof(kDetach) - 1) cache_flush_all();
                    else if (!detach_disk1()) reply_code = abi::kErrBusy;
                } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
                    reply_code = abi::kErrOk;
                } else {
                    reply_code = abi::kErrInval;
                }
            } else if (cur_ep == ep_parts) {
                if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead) && msg.shm_id != 0 && msg.len > 0) {
                    char* dst = map_client_shm(ring, msg.shm_id);
                    if (dst && msg.shm_offset <= 262144u && msg.len <= 262144u - msg.shm_offset) {
                        static char ptxt[1024];
                        size_t pos = 0;
                        pos = usr::append_str(ptxt, pos, "scheme=");
                        pos = usr::append_str(ptxt, pos, part_scheme);
                        ptxt[pos++] = '\n';
                        for (size_t i = 0; i < kMaxParts; ++i) {
                            if (!parts[i].valid) continue;
                            if (pos + 80 >= sizeof(ptxt)) break;
                            pos = usr::append_str(ptxt, pos, kPartPaths[i]);
                            pos = usr::append_str(ptxt, pos, " lba=");
                            pos = usr::append_uint(ptxt, pos, parts[i].start_lba);
                            pos = usr::append_str(ptxt, pos, " sectors=");
                            pos = usr::append_uint(ptxt, pos, parts[i].sectors);
                            pos = usr::append_str(ptxt, pos, " type=");
                            pos = usr::append_str(ptxt, pos, parts[i].label[0] ? parts[i].label : "part");
                            ptxt[pos++] = '\n';
                        }
                        const size_t off = msg.file_offset;
                        size_t n = 0;
                        if (off < pos) {
                            n = pos - off;
                            if (n > msg.len) n = msg.len;
                            for (size_t k = 0; k < n; ++k) dst[msg.shm_offset + k] = ptxt[off + k];
                        }
                        if (n < msg.len) dst[msg.shm_offset + n] = '\0';
                        reply_code = static_cast<int32_t>(n);
                    } else {
                        reply_code = abi::kErrInval;
                    }
                } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
                    reply_code = abi::kErrOk;
                } else {
                    reply_code = abi::kErrInval;
                }
            } else if (ep_disk1 >= 0 && cur_ep == ep_disk1 && dev1) {
                const bool is_r = (msg.op == static_cast<uint32_t>(abi::OpCode::kRead));
                const bool is_w = (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite));
                if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
                    reply_code = abi::kErrOk;
                } else if ((is_r || is_w) && msg.shm_id != 0 && msg.len > 0 && msg.len <= 65536u &&
                    msg.shm_offset <= 262144u && msg.len <= 262144u - msg.shm_offset &&
                    (msg.file_offset & 511u) == 0) {
                    char* dst = map_client_shm(ring, msg.shm_id);
                    if (dst) {
                        const uint64_t lba_start = msg.file_offset >> 9;
                        const uint32_t nsecs = (msg.len + 511u) / 512u;
                        char* ptr = dst + msg.shm_offset;
                        bool io_ok = true;
                        for (uint32_t s = 0; s < nsecs; ++s) {
                            const uint32_t ch = (msg.len - s * 512u > 512u) ? 512u : (msg.len - s * 512u);
                            const bool step_ok = is_w
                                ? dev1->write_sector(dev1, ring, lba_start + s, ptr + s * 512u, ch)
                                : dev1->read_sector(dev1, ring, lba_start + s, ptr + s * 512u, ch);
                            if (!step_ok) { io_ok = false; break; }
                        }
                        reply_code = io_ok ? static_cast<int32_t>(msg.len) : abi::kErrInval;
                    } else {
                        reply_code = abi::kErrInval;
                    }
                } else {
                    reply_code = abi::kErrInval;
                }
            } else {
                uint64_t lba_base = 0;
                uint64_t lba_limit = 0xFFFFFFFFFFFFFFFFULL;
                bool valid_ep = (cur_ep == ep_disk);
                for (size_t i = 0; i < kMaxParts; ++i) {
                    if (parts[i].valid && cur_ep == parts[i].ep) {
                        lba_base = parts[i].start_lba;
                        lba_limit = parts[i].sectors;
                        valid_ep = true;
                        break;
                    }
                }
                const bool is_read = (msg.op == static_cast<uint32_t>(abi::OpCode::kRead));
                const bool is_write = (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite));
                if (valid_ep && msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
                    reply_code = abi::kErrOk;
                } else if (valid_ep && is_read && msg.len == 0) {
                    if (blk_cache.stats().dirty_slots > 0) cache_flush_all();
                    reply_code = 0;
                } else if (valid_ep && (is_read || is_write) && msg.shm_id != 0 && msg.len > 0) {
                    const uint64_t part_bytes = (lba_limit == 0xFFFFFFFFFFFFFFFFULL)
                        ? 0xFFFFFFFFFFFFFFFFULL
                        : (lba_limit << 9);
                    if (msg.len > 65536u || msg.shm_offset > 262144u || msg.len > 262144u - msg.shm_offset) {
                        reply_code = abi::kErrInval;
                    } else if (msg.file_offset >= part_bytes) {
                        reply_code = 0; // Clean EOF at/beyond partition or disk end
                    } else if ((msg.file_offset & 511u) != 0) {
                        // Unaligned byte-offset read support; unaligned writes are rejected.
                        if (is_write) {
                            reply_code = abi::kErrInval;
                        } else {
                            uint32_t req_len = msg.len;
                            if (part_bytes != 0xFFFFFFFFFFFFFFFFULL && req_len > part_bytes - msg.file_offset) {
                                req_len = static_cast<uint32_t>(part_bytes - msg.file_offset);
                            }
                            const uint64_t first_sec = lba_base + (msg.file_offset >> 9);
                            const uint64_t end_byte = msg.file_offset + req_len;
                            const uint32_t span_secs = static_cast<uint32_t>(((end_byte + 511u) >> 9) - (msg.file_offset >> 9));
                            cache_flush_range(first_sec, span_secs);
                            char* dst = map_client_shm(ring, msg.shm_id);
                            if (dst) {
                                uint8_t sec_buf[512];
                                uint32_t done = 0;
                                bool io_ok = true;
                                while (done < req_len) {
                                    const uint64_t cur_byte = msg.file_offset + done;
                                    const uint64_t phys_sec = lba_base + (cur_byte >> 9);
                                    const uint32_t sec_off = static_cast<uint32_t>(cur_byte & 511u);
                                    uint32_t take = 512u - sec_off;
                                    if (take > req_len - done) take = req_len - done;
                                    if (!hw_read_raw(phys_sec, sec_buf, 512u)) {
                                        io_ok = false;
                                        break;
                                    }
                                    fast_copy(dst + msg.shm_offset + done, sec_buf + sec_off, take);
                                    done += take;
                                }
                                reply_code = io_ok ? static_cast<int32_t>(done) : abi::kErrInval;
                            } else {
                                reply_code = abi::kErrInval;
                            }
                        }
                    } else {
                        const uint64_t lba_off = msg.file_offset >> 9;
                        uint32_t req_len = msg.len;
                        if (part_bytes != 0xFFFFFFFFFFFFFFFFULL && req_len > part_bytes - msg.file_offset) {
                            req_len = static_cast<uint32_t>(part_bytes - msg.file_offset);
                        }
                        const uint32_t nsecs = (req_len + 511u) / 512u;
                        if (lba_off > 0xFFFFFFFFFFFFFFFFULL - lba_base ||
                            nsecs > 0xFFFFFFFFFFFFFFFFULL - (lba_base + lba_off)) {
                            reply_code = abi::kErrInval;
                        } else {
                            const uint64_t phys_sec = lba_base + lba_off;
                            bool done_cached = false;
                            // O(1) hash+LRU 4 KiB page cache for <= 4 KiB sector-aligned I/O.
                            if ((req_len & 511u) == 0 && req_len <= 4096u && blk_cache.ready()) {
                                char* dst = map_client_shm(ring, msg.shm_id);
                                if (dst) {
                                    uint8_t* target = reinterpret_cast<uint8_t*>(dst + msg.shm_offset);
                                    uint32_t done_secs = 0;
                                    while (done_secs < nsecs) {
                                        const uint64_t cur_sec = phys_sec + done_secs;
                                        const uint64_t page_idx = cur_sec >> 3;
                                        const uint32_t sec_in_page = static_cast<uint32_t>(cur_sec & 7u);
                                        uint32_t take_secs = 8u - sec_in_page;
                                        if (take_secs > nsecs - done_secs) take_secs = nsecs - done_secs;
                                        const uint32_t take_bytes = take_secs * 512u;
                                        uint32_t slot = blk_cache.lookup(page_idx);
                                        if (is_write) {
                                            if (slot == usr::kCacheNil) {
                                                slot = blk_cache.insert_or_acquire(page_idx, cache_writeback_page);
                                                if (take_secs < 8u &&
                                                    !hw_read_raw(page_idx << 3, blk_cache.slot_data(slot), 4096u)) {
                                                    blk_cache.invalidate(page_idx);
                                                    if (!hw_write_raw(cur_sec, target + done_secs * 512u, take_bytes)) {
                                                        reply_code = abi::kErrInval;
                                                        break;
                                                    }
                                                    done_secs += take_secs;
                                                    continue;
                                                }
                                            }
                                            fast_copy(blk_cache.slot_data(slot) + sec_in_page * 512u,
                                                      target + done_secs * 512u, take_bytes);
                                            blk_cache.mark_dirty(slot);
                                        } else {
                                            if (slot == usr::kCacheNil) {
                                                slot = blk_cache.insert_or_acquire(page_idx, cache_writeback_page);
                                                if (!hw_read_raw(page_idx << 3, blk_cache.slot_data(slot), 4096u)) {
                                                    blk_cache.invalidate(page_idx);
                                                    if (!hw_read_raw(cur_sec, target + done_secs * 512u, take_bytes)) {
                                                        reply_code = abi::kErrInval;
                                                        break;
                                                    }
                                                    done_secs += take_secs;
                                                    continue;
                                                }
                                            }
                                            fast_copy(target + done_secs * 512u,
                                                      blk_cache.slot_data(slot) + sec_in_page * 512u, take_bytes);
                                        }
                                        done_secs += take_secs;
                                    }
                                    if (is_write) {
                                        const uint32_t dirty_limit = (blk_cache.slot_count() * 3u) / 4u;
                                        if (dirty_limit > 0 && blk_cache.stats().dirty_slots >= dirty_limit) {
                                            cache_flush_all();
                                        }
                                    } else {
                                        mb();
                                    }
                                    done_cached = true;
                                }
                            }
                            if (!done_cached) {
                                if (is_write) {
                                    // Flush boundary dirty pages and invalidate any cached pages overlapping a direct write.
                                    cache_invalidate_range(phys_sec, nsecs);
                                } else {
                                    cache_flush_range(phys_sec, nsecs);
                                }
                                bool sg_attempted = false;
                                if (dev && dev->io_direct_sg && (req_len & 511u) == 0 &&
                                    (msg.shm_offset & 511u) == 0 && req_len <= 65536u &&
                                    msg.shm_offset + req_len <= kMaxShmPages * 4096u) {
                                    const uint32_t end_page = (msg.shm_offset + req_len + 4095u) / 4096u;
                                    if (const ShmPins* pins = resolve_client_shm_pages(ring, msg.shm_id, end_page)) {
                                        blk::SgSeg segs[kMaxShmPages]{};
                                        size_t seg_count = 0;
                                        uint32_t cur_off = msg.shm_offset;
                                        uint32_t rem = req_len;
                                        while (rem > 0 && seg_count < kMaxShmPages) {
                                            const uint32_t p = cur_off / 4096u;
                                            const uint32_t poff = cur_off % 4096u;
                                            uint32_t take = 4096u - poff;
                                            if (take > rem) take = rem;
                                            const uint64_t pa = pins->pa[p] + poff;
                                            if (seg_count > 0 &&
                                                segs[seg_count - 1].phys_addr + segs[seg_count - 1].byte_len == pa) {
                                                segs[seg_count - 1].byte_len += take;
                                            } else {
                                                segs[seg_count].phys_addr = pa;
                                                segs[seg_count].byte_len = take;
                                                ++seg_count;
                                            }
                                            cur_off += take;
                                            rem -= take;
                                        }
                                        if (rem == 0 && seg_count > 0) {
                                            sg_attempted = true;
                                            mb();
                                            const bool io_ok = dev->io_direct_sg(dev, ring, is_write, phys_sec, segs, seg_count);
                                            mb();
                                            if (io_ok) {
                                                if (req_len > 512u) ++cache_dma_multi;
                                            } else {
                                                reply_code = abi::kErrInval;
                                                g_shm.entry(msg.shm_id)->owner = msg.client_id; // the disk may still write there
                                            }
                                        }
                                    }
                                }
                                if (!sg_attempted) {
                                    char* dst = map_client_shm(ring, msg.shm_id);
                                    if (dst) {
                                        char* target = dst + msg.shm_offset;
                                        const bool io_ok = is_write
                                            ? hw_write_raw(phys_sec, target, req_len)
                                            : hw_read_raw(phys_sec, target, req_len);
                                        if (!io_ok) reply_code = abi::kErrInval;
                                    } else {
                                        reply_code = abi::kErrInval;
                                    }
                                }
                            }
                            if (reply_code == abi::kErrOk) {
                                reply_code = static_cast<int32_t>(req_len);
                            }
                        }
                    }
                } else {
                    reply_code = abi::kErrInval;
                }
            }
            has_reply = true;
            reply_req_id = msg.req_id;
            reply_status = static_cast<uint32_t>(reply_code);
        } else if (r == abi::kErrAgain) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 199));
        }
    }
}
