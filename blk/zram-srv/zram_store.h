// Compact size-classed compressed RAM page store for zram-srv (reuses usr:: LZ4, LZO1X, and Zstd)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "common/compress.h"
#include "common/decompress.h"
#include "common/mem.h"
#include "common/vec.h"

namespace zram {

constexpr uint32_t kPageSize   = 4096u;
constexpr uint32_t kSectorSize = 512u;

enum class Algo : uint8_t {
    kLz4  = 0,
    kLzo  = 1,
    kZstd = 2,
};

inline const char* algo_name(Algo a) {
    switch (a) {
    case Algo::kLz4:  return "lz4";
    case Algo::kLzo:  return "lzo";
    case Algo::kZstd: return "zstd";
    default:          return "lz4";
    }
}

inline bool parse_algo(const char* s, size_t n, Algo* out) {
    if (n == 3u && __builtin_memcmp(s, "lz4", 3) == 0) { *out = Algo::kLz4; return true; }
    if (n == 3u && __builtin_memcmp(s, "lzo", 3) == 0) { *out = Algo::kLzo; return true; }
    if (n == 4u && __builtin_memcmp(s, "zstd", 4) == 0) { *out = Algo::kZstd; return true; }
    return false;
}

// Size-classed slab allocator for compressed pages (128 B .. 3328 B in 128 B steps).
// Uses 4 KiB chunks for classes <= 1280 B and 8 KiB chunks for larger classes to minimize internal fragmentation.
// Empty chunks are returned immediately via usr::free() so discarded swap slots give RAM back to the kernel.
class SlabPool {
public:
    static constexpr uint32_t kStep       = 128u;
    static constexpr uint32_t kNumClasses = 26u; // 128, 256, ..., 3328 B
    static constexpr uint32_t kMaxObj     = kNumClasses * kStep; // 3328 B

    struct Handle {
        void*    chunk = nullptr;
        uint16_t slot = 0;
        uint8_t  cls = 0;
    };

    SlabPool() = default;
    ~SlabPool() { reset(); }
    SlabPool(const SlabPool&) = delete;
    SlabPool& operator=(const SlabPool&) = delete;

    uint64_t mem_used() const { return mem_used_; }

    static uint8_t class_for(uint32_t len) {
        if (len == 0u) return 0u;
        const uint32_t c = (len - 1u) / kStep;
        return static_cast<uint8_t>(c < kNumClasses ? c : kNumClasses - 1u);
    }

    static uint32_t obj_size(uint8_t cls) {
        return (static_cast<uint32_t>(cls) + 1u) * kStep;
    }

    static uint32_t chunk_bytes(uint8_t cls) {
        return obj_size(cls) <= 1280u ? 4096u : 8192u;
    }

    uint8_t* alloc(uint32_t len, Handle* out) {
        const uint8_t cls = class_for(len);
        const uint32_t osz = obj_size(cls);
        Chunk* c = partial_[cls];
        if (!c) {
            c = alloc_chunk(cls, osz);
            if (!c) return nullptr;
        }
        const uint16_t slot = c->free_head;
        uint8_t* ptr = c->data() + static_cast<size_t>(slot) * osz;
        uint16_t next = kEnd;
        __builtin_memcpy(&next, ptr, sizeof(next));
        c->free_head = next;
        ++c->used;
        if (c->free_head == kEnd) unlink_partial(cls, c);
        out->chunk = c;
        out->slot = slot;
        out->cls = cls;
        return ptr;
    }

    void free(const Handle& h) {
        if (!h.chunk) return;
        auto* c = static_cast<Chunk*>(h.chunk);
        const uint8_t cls = h.cls;
        const uint32_t osz = obj_size(cls);
        const bool was_full = (c->free_head == kEnd);
        uint8_t* ptr = c->data() + static_cast<size_t>(h.slot) * osz;
        __builtin_memcpy(ptr, &c->free_head, sizeof(c->free_head));
        c->free_head = h.slot;
        --c->used;
        if (c->used == 0u) {
            if (!was_full) unlink_partial(cls, c);
            unlink_all(cls, c);
            mem_used_ -= c->bytes;
            usr::free(c);
        } else if (was_full) {
            link_partial(cls, c);
        }
    }

    static uint8_t* ptr_of(const Handle& h) {
        auto* c = static_cast<Chunk*>(h.chunk);
        return c->data() + static_cast<size_t>(h.slot) * obj_size(h.cls);
    }

    void reset() {
        for (uint32_t cls = 0; cls < kNumClasses; ++cls) {
            Chunk* c = all_[cls];
            while (c) {
                Chunk* next = c->all_next;
                usr::free(c);
                c = next;
            }
            all_[cls] = nullptr;
            partial_[cls] = nullptr;
        }
        mem_used_ = 0;
    }

private:
    static constexpr uint16_t kEnd = 0xFFFFu;

    struct Chunk {
        Chunk*   all_prev = nullptr;
        Chunk*   all_next = nullptr;
        Chunk*   part_prev = nullptr;
        Chunk*   part_next = nullptr;
        uint32_t bytes = 0;
        uint16_t used = 0;
        uint16_t free_head = kEnd;
        uint8_t* data() { return reinterpret_cast<uint8_t*>(this) + hdr_bytes(); }
        static constexpr size_t hdr_bytes() { return (sizeof(Chunk) + 15u) & ~size_t{15u}; }
    };

    Chunk* alloc_chunk(uint8_t cls, uint32_t osz) {
        const uint32_t bytes = chunk_bytes(cls);
        const uint32_t cap = (bytes - static_cast<uint32_t>(Chunk::hdr_bytes())) / osz;
        if (cap == 0u || cap >= kEnd) return nullptr;
        auto* raw = static_cast<uint8_t*>(usr::malloc(bytes));
        if (!raw) return nullptr;
        auto* c = new (raw) Chunk{};
        c->bytes = bytes;
        c->used = 0u;
        c->free_head = 0u;
        uint8_t* base = c->data();
        for (uint32_t i = 0; i < cap; ++i) {
            const uint16_t next = (i + 1u < cap) ? static_cast<uint16_t>(i + 1u) : kEnd;
            __builtin_memcpy(base + static_cast<size_t>(i) * osz, &next, sizeof(next));
        }
        c->all_next = all_[cls];
        if (all_[cls]) all_[cls]->all_prev = c;
        all_[cls] = c;
        link_partial(cls, c);
        mem_used_ += bytes;
        return c;
    }

    void link_partial(uint8_t cls, Chunk* c) {
        c->part_prev = nullptr;
        c->part_next = partial_[cls];
        if (partial_[cls]) partial_[cls]->part_prev = c;
        partial_[cls] = c;
    }

    void unlink_partial(uint8_t cls, Chunk* c) {
        if (c->part_prev) c->part_prev->part_next = c->part_next;
        else partial_[cls] = c->part_next;
        if (c->part_next) c->part_next->part_prev = c->part_prev;
        c->part_prev = c->part_next = nullptr;
    }

    void unlink_all(uint8_t cls, Chunk* c) {
        if (c->all_prev) c->all_prev->all_next = c->all_next;
        else all_[cls] = c->all_next;
        if (c->all_next) c->all_next->all_prev = c->all_prev;
        c->all_prev = c->all_next = nullptr;
    }

    Chunk*   all_[kNumClasses]{};
    Chunk*   partial_[kNumClasses]{};
    uint64_t mem_used_ = 0;
};

struct ZramStats {
    uint64_t disk_bytes = 0;
    uint64_t mem_limit = 0;
    uint64_t compr_bytes = 0;
    uint64_t mem_used = 0;
    uint64_t same_pages = 0;
    uint64_t comp_pages = 0;
    uint64_t raw_pages = 0;
    uint64_t reads = 0;
    uint64_t writes = 0;
    uint64_t discards = 0;
};

// Compressed RAM block store backed by SlabPool + shared usr:: LZ4 / LZO1X / Zstd codecs.
class ZramStore {
public:
    ZramStore() = default;
    ~ZramStore() { destroy(); }
    ZramStore(const ZramStore&) = delete;
    ZramStore& operator=(const ZramStore&) = delete;

    bool init(uint64_t disk_bytes, Algo algo = Algo::kLz4, uint64_t mem_limit = 0) {
        destroy();
        if (disk_bytes < kPageSize * 2u) return false;
        const uint64_t pages = disk_bytes / kPageSize;
        if (pages == 0u || pages > (uint64_t{1} << 22)) return false; // up to 16 GiB virtual zram
        if (!slots_.resize(static_cast<size_t>(pages))) return false;
        for (size_t i = 0; i < slots_.size(); ++i) slots_[i] = Slot{};
        disk_bytes_ = pages * kPageSize;
        algo_ = algo;
        mem_limit_ = mem_limit;
        return true;
    }

    void reset() {
        for (size_t i = 0; i < slots_.size(); ++i) free_slot(slots_[i]);
        slab_.reset();
        compr_bytes_ = raw_mem_ = same_pages_ = comp_pages_ = raw_pages_ = 0;
        reads_ = writes_ = discards_ = 0;
    }

    void destroy() {
        reset();
        slots_.clear();
        disk_bytes_ = 0;
        mem_limit_ = 0;
    }

    bool     ready() const { return !slots_.empty(); }
    uint64_t disk_bytes() const { return disk_bytes_; }
    Algo     algo() const { return algo_; }
    bool     set_algo(Algo a) {
        if (same_pages_ || comp_pages_ || raw_pages_) return false;
        algo_ = a;
        return true;
    }
    void set_mem_limit(uint64_t bytes) { mem_limit_ = bytes; }
    uint64_t mem_used() const {
        return slab_.mem_used() + raw_mem_ + static_cast<uint64_t>(slots_.size()) * sizeof(Slot);
    }
    uint64_t data_mem_used() const { return slab_.mem_used() + raw_mem_; }

    ZramStats stats() const {
        return ZramStats{
            disk_bytes_, mem_limit_, compr_bytes_, data_mem_used(),
            same_pages_, comp_pages_, raw_pages_, reads_, writes_, discards_
        };
    }

    // Reads arbitrary byte ranges; unwritten/discarded pages return zeros.
    bool read(uint64_t offset, uint8_t* dst, size_t len) {
        if (!ready() || offset > disk_bytes_ || len > disk_bytes_ - offset) return false;
        ++reads_;
        while (len > 0u) {
            const size_t pfn = static_cast<size_t>(offset / kPageSize);
            const size_t in_pg = static_cast<size_t>(offset % kPageSize);
            const size_t take = (kPageSize - in_pg < len) ? (kPageSize - in_pg) : len;
            if (in_pg == 0u && take == kPageSize) {
                if (!read_page(pfn, dst)) return false;
            } else {
                uint8_t tmp[kPageSize];
                if (!read_page(pfn, tmp)) return false;
                __builtin_memcpy(dst, tmp + in_pg, take);
            }
            offset += take;
            dst += take;
            len -= take;
        }
        return true;
    }

    // Writes arbitrary byte ranges; full 4 KiB pages bypass RMW scratch copy.
    bool write(uint64_t offset, const uint8_t* src, size_t len) {
        if (!ready() || offset > disk_bytes_ || len > disk_bytes_ - offset) return false;
        ++writes_;
        while (len > 0u) {
            const size_t pfn = static_cast<size_t>(offset / kPageSize);
            const size_t in_pg = static_cast<size_t>(offset % kPageSize);
            const size_t take = (kPageSize - in_pg < len) ? (kPageSize - in_pg) : len;
            if (in_pg == 0u && take == kPageSize) {
                if (!write_page(pfn, src)) return false;
            } else {
                uint8_t tmp[kPageSize];
                if (!read_page(pfn, tmp)) return false;
                __builtin_memcpy(tmp + in_pg, src, take);
                if (!write_page(pfn, tmp)) return false;
            }
            offset += take;
            src += take;
            len -= take;
        }
        return true;
    }

    // Discards byte range: full pages are freed immediately back to SlabPool / usr::free.
    bool discard(uint64_t offset, uint64_t len) {
        if (!ready() || offset > disk_bytes_) return false;
        if (len > disk_bytes_ - offset) len = disk_bytes_ - offset;
        ++discards_;
        while (len > 0u) {
            const size_t pfn = static_cast<size_t>(offset / kPageSize);
            const size_t in_pg = static_cast<size_t>(offset % kPageSize);
            const size_t take = (kPageSize - in_pg < len) ? (kPageSize - in_pg) : static_cast<size_t>(len);
            if (in_pg == 0u && take == kPageSize) {
                free_slot(slots_[pfn]);
            } else if (slots_[pfn].kind != Kind::kEmpty) {
                uint8_t tmp[kPageSize];
                if (!read_page(pfn, tmp)) return false;
                __builtin_memset(tmp + in_pg, 0, take);
                if (!write_page(pfn, tmp)) return false;
            }
            offset += take;
            len -= take;
        }
        return true;
    }

private:
    enum class Kind : uint8_t {
        kEmpty      = 0,
        kSameFill   = 1,
        kCompressed = 2,
        kRaw        = 3,
    };

    struct Slot {
        Kind    kind = Kind::kEmpty;
        uint8_t cls = 0;       // SlabPool class (kCompressed)
        uint16_t slot = 0;     // SlabPool slot index (kCompressed)
        uint16_t len = 0;      // compressed length (kCompressed)
        uint16_t pad = 0;
        union {
            uint64_t fill;     // uniform 64-bit value (kSameFill)
            void*    ptr;      // SlabPool chunk (kCompressed) or raw 4 KiB page (kRaw)
        } u{0};
    };
    static_assert(sizeof(Slot) == 16);

    static bool is_same_filled(const uint8_t* page, uint64_t* out_val) {
        uint64_t first = 0;
        __builtin_memcpy(&first, page, sizeof(first));
        for (size_t off = sizeof(first); off < kPageSize; off += sizeof(first)) {
            uint64_t v = 0;
            __builtin_memcpy(&v, page + off, sizeof(v));
            if (v != first) return false;
        }
        *out_val = first;
        return true;
    }

    static void fill_qword(uint8_t* dst, uint64_t val) {
        if (val == 0u) {
            __builtin_memset(dst, 0, kPageSize);
            return;
        }
        for (size_t off = 0; off < kPageSize; off += sizeof(val)) {
            __builtin_memcpy(dst + off, &val, sizeof(val));
        }
    }

    void free_slot(Slot& s) {
        if (s.kind == Kind::kSameFill) {
            --same_pages_;
        } else if (s.kind == Kind::kCompressed) {
            slab_.free(SlabPool::Handle{s.u.ptr, s.slot, s.cls});
            compr_bytes_ -= s.len;
            --comp_pages_;
        } else if (s.kind == Kind::kRaw) {
            usr::free(s.u.ptr);
            compr_bytes_ -= kPageSize;
            raw_mem_ -= kPageSize;
            --raw_pages_;
        }
        s = Slot{};
    }

    bool read_page(size_t pfn, uint8_t* dst) const {
        const Slot& s = slots_[pfn];
        if (s.kind == Kind::kEmpty) {
            __builtin_memset(dst, 0, kPageSize);
            return true;
        }
        if (s.kind == Kind::kSameFill) {
            fill_qword(dst, s.u.fill);
            return true;
        }
        if (s.kind == Kind::kRaw) {
            __builtin_memcpy(dst, s.u.ptr, kPageSize);
            return true;
        }
        const uint8_t* cdata = SlabPool::ptr_of(SlabPool::Handle{s.u.ptr, s.slot, s.cls});
        size_t out_len = 0;
        bool ok = false;
        if (algo_ == Algo::kLz4) ok = usr::decompress_lz4(cdata, s.len, dst, kPageSize, &out_len);
        else if (algo_ == Algo::kLzo) ok = usr::decompress_lzo1x(cdata, s.len, dst, kPageSize, &out_len);
        else ok = usr::decompress_zstd(cdata, s.len, dst, kPageSize, &out_len, true);
        return ok && out_len == kPageSize;
    }

    size_t compress_page(const uint8_t* src, uint8_t* dst, size_t cap) {
        if (algo_ == Algo::kLz4) return lz4_.compress(src, kPageSize, dst, cap);
        if (algo_ == Algo::kLzo) return lzo_.compress(src, kPageSize, dst, cap);
        return zstd_.compress(src, kPageSize, dst, cap);
    }

    bool write_page(size_t pfn, const uint8_t* src) {
        Slot& cur = slots_[pfn];

        // 1. Fast zero / uniform qword pattern check -> 0 bytes allocated!
        uint64_t fill_val = 0;
        if (is_same_filled(src, &fill_val)) {
            free_slot(cur);
            if (fill_val != 0u) {
                cur.kind = Kind::kSameFill;
                cur.u.fill = fill_val;
                ++same_pages_;
            }
            return true;
        }

        // 2. Try compressing into shared scratch buffer up to SlabPool::kMaxObj (3328 B).
        uint8_t cbuf[SlabPool::kMaxObj];
        const size_t clen = compress_page(src, cbuf, sizeof(cbuf));
        if (clen > 0u && clen <= SlabPool::kMaxObj) {
            const uint8_t want_cls = SlabPool::class_for(static_cast<uint32_t>(clen));
            // In-place overwrite if already compressed in the exact same size class (zero alloc/free!).
            if (cur.kind == Kind::kCompressed && cur.cls == want_cls) {
                uint8_t* dst = SlabPool::ptr_of(SlabPool::Handle{cur.u.ptr, cur.slot, cur.cls});
                __builtin_memcpy(dst, cbuf, clen);
                compr_bytes_ = compr_bytes_ - cur.len + clen;
                cur.len = static_cast<uint16_t>(clen);
                return true;
            }
            // Enforce optional mem_limit before growing the pool (free old slot first only if we can replace or under cap).
            const uint64_t old_bytes = (cur.kind == Kind::kRaw) ? kPageSize : 0u;
            if (mem_limit_ && data_mem_used() - old_bytes + SlabPool::obj_size(want_cls) > mem_limit_) {
                return false;
            }
            SlabPool::Handle h{};
            uint8_t* dst = slab_.alloc(static_cast<uint32_t>(clen), &h);
            if (!dst) return false;
            __builtin_memcpy(dst, cbuf, clen);
            free_slot(cur);
            cur.kind = Kind::kCompressed;
            cur.cls = h.cls;
            cur.slot = h.slot;
            cur.len = static_cast<uint16_t>(clen);
            cur.u.ptr = h.chunk;
            compr_bytes_ += clen;
            ++comp_pages_;
            return true;
        }

        // 3. Incompressible page -> store raw 4 KiB directly (in-place reuse if already raw).
        if (cur.kind == Kind::kRaw) {
            __builtin_memcpy(cur.u.ptr, src, kPageSize);
            return true;
        }
        if (mem_limit_ && data_mem_used() + kPageSize > mem_limit_) return false;
        void* raw = usr::malloc(kPageSize);
        if (!raw) return false;
        __builtin_memcpy(raw, src, kPageSize);
        free_slot(cur);
        cur.kind = Kind::kRaw;
        cur.u.ptr = raw;
        compr_bytes_ += kPageSize;
        raw_mem_ += kPageSize;
        ++raw_pages_;
        return true;
    }

    usr::Vec<Slot>       slots_{};
    SlabPool             slab_{};
    usr::Lz4Compressor   lz4_{};
    usr::Lzo1xCompressor lzo_{};
    usr::ZstdCompressor  zstd_{};
    uint64_t             disk_bytes_ = 0;
    uint64_t             mem_limit_ = 0;
    uint64_t             compr_bytes_ = 0;
    uint64_t             raw_mem_ = 0;
    uint64_t             same_pages_ = 0;
    uint64_t             comp_pages_ = 0;
    uint64_t             raw_pages_ = 0;
    uint64_t             reads_ = 0;
    uint64_t             writes_ = 0;
    uint64_t             discards_ = 0;
    Algo                 algo_ = Algo::kLz4;
};

} // namespace zram
