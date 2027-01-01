// ext2/ext3/ext4 file system server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/blk_link.h"
#include "common/klog.h"
#include "common/lru_cache.h"
#include "common/fs_space.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/path_walk.h"
#include "common/pm_hook.h"
#include "common/read_all.h"
#include "common/record_lock.h"
#include "common/ring_client.h"
#include "common/stat_reply.h"
#include "abi/endian.h"
#include "fs/ext2.h"
#include "htree.h"
#include "journal.h"

namespace {

using abi::rd_le16;
using abi::rd_le32;
using abi::wr_le16;
using abi::wr_le32;

// Fallback in-memory ext2 disk for non-VirtIO targets (ppc/mips64) when LBA 2048 has no ext2 superblock.
constexpr uint32_t kMemDiskBlocks = 4096; // 4 MiB built-in fallback (mapped lazily only if needed)
uint8_t* g_mem_disk = nullptr;
uint8_t* g_tftp_disk = nullptr;
size_t g_tftp_disk_bytes = 0; // the size of the downloaded image

size_t mem_disk_bytes() { return g_tftp_disk ? g_tftp_disk_bytes : kMemDiskBlocks * 1024u; }
bool g_use_mem_disk = false;
char g_ctl_resp[128] = "ok\n";

constexpr uint32_t kBlockBounceOff  = 0u;    // Dedicated 4 KiB block I/O bounce page
constexpr uint32_t kSectorBounceOff = 4096u; // Dedicated 4 KiB sector I/O bounce page
constexpr uint32_t kExt2ShmBytes    = 8192u;
// Multi-block device reads and batched flushes land in a second SHM object.
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
constexpr uint32_t kExt2RunBytes    = 262144u;
#else
constexpr uint32_t kExt2RunBytes    = 65536u;
#endif
constexpr uint32_t kExt2ClientWindow = usr::kClientShmWindow;

// The volume, which gets the next blk-srv when one ends
usr::BlkLink g_blk;

struct RtcTime {
    int64_t  sec;
    uint32_t nsec;
};

RtcTime read_rtc_time(abi::IoRing& ring) {
    abi::ClockTime ct{};
    abi::Sqe q = usr::make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&ct), sizeof(ct),
                               abi::kClockRealtime, 206);
    if (usr::ring_call(ring, q) == 0 && ct.sec > 0) {
        return {static_cast<int64_t>(ct.sec), static_cast<uint32_t>(ct.nsec < 1000000000ULL ? ct.nsec : 0u)};
    }
    return {1767225600LL, 0u};
}

uint32_t read_rtc_epoch(abi::IoRing& ring) {
    return static_cast<uint32_t>(read_rtc_time(ring).sec);
}

bool blk_read_sector(abi::IoRing& ring, int32_t blk_fd, uint32_t shm_id, char* shm_buf,
                     uint32_t part_sector, uint8_t out[512]) {
    if (g_use_mem_disk) {
        const size_t max_sec = mem_disk_bytes() / 512u;
        if (part_sector >= max_sec) return false;
        const uint8_t* base = g_tftp_disk ? g_tftp_disk : g_mem_disk;
        if (!base) return false;
        const uint8_t* src = base + static_cast<size_t>(part_sector) * 512;
        for (size_t i = 0; i < 512; ++i) out[i] = src[i];
        return true;
    }
    if (blk_fd < 0) return false;
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd), 0, 512, 0, 300);
    rd.flags = abi::kSqeFlagShm;
    rd.aux[0] = shm_id;
    rd.offset = kSectorBounceOff;
    rd.aux[1] = static_cast<uint64_t>(part_sector) << 9;
    (void)ring;
    if (g_blk.io(rd, nullptr) != 512) return false;
    for (size_t i = 0; i < 512; ++i) out[i] = static_cast<uint8_t>(shm_buf[kSectorBounceOff + i]);
    return true;
}

struct Ext2Fs {
    abi::IoRing* ring;
    struct BlockRun { uint64_t blk; uint32_t n; };
    // Blocks a shrink unlinked; freed only once the inode no longer references them.
    usr::Vec<BlockRun> released_blocks;
    bool release_failed = false;
    int32_t blk_fd;
    bool is_root;
    uint32_t shm_id;
    char* shm_buf;
    uint32_t run_shm_id;
    uint8_t* run_buf;

    uint32_t block_size;
    uint32_t sec_per_blk;
    uint64_t blocks_count;
    uint32_t inodes_count;
    uint64_t free_blocks_count;
    uint32_t free_inodes_count;
    uint32_t first_data_block;
    uint32_t blocks_per_group;
    uint32_t inodes_per_group;
    uint16_t inode_size;
    uint16_t desc_size;
    uint32_t num_groups;
    uint32_t feature_compat;
    uint32_t feature_incompat;
    uint32_t feature_ro_compat;
    uint32_t csum_seed;
    uint32_t hash_seed[4];
    uint32_t first_meta_bg;
    uint16_t want_extra_isize;
    uint8_t  def_hash_version;
    bool     is_ext4;
    bool     has_metadata_csum;
    bool     has_gdt_csum;
    const char* read_only; // why nothing may be written, or nullptr
    bool     orphans_released;

    // Group 0 cached counters (kept in sync with gd_raw for statfs/compat).
    uint64_t bg_block_bitmap;
    uint64_t bg_inode_bitmap;
    uint64_t bg_inode_table;
    uint32_t bg_free_blocks;
    uint32_t bg_free_inodes;

    uint8_t  sb_raw[1024];
    uint8_t* gd_raw;
    uint32_t gd_blocks;
    size_t   gd_map_bytes;
    bool     sb_gd_dirty;
    usr::Vec<uint64_t> gd_dirty_bits;
    usr::Vec<uint32_t> inode_alloc_hint;
    bool     trim_disabled;
    uint64_t trim_start;
    uint32_t trim_count;
    uint32_t alloc_hint_group;
    uint32_t alloc_hint_bit;
    uint32_t dir_alloc_rr;
    uint8_t  ext_scratch_[2][4096];

    struct InodeRaw {
        uint8_t raw[128];
    };
    usr::BlockLruCache blk_cache;
    usr::LruCache<uint32_t, InodeRaw> inode_cache;
    ext2::DentryCache dcache;
    ext2::Journal<Ext2Fs> journal;
    // Superblocks, group descriptors, bitmaps, inode tables and the journal, sorted: no file has these blocks.
    struct Zone {
        uint64_t start, end;
    };
    usr::Vec<Zone> zones;

    void mark_gd_dirty(uint32_t g) {
        sb_gd_dirty = true;
        const size_t w = g >> 6;
        if (w < gd_dirty_bits.size()) gd_dirty_bits[w] |= (uint64_t{1} << (g & 63u));
    }
    bool is_gd_dirty(uint32_t g) const {
        const size_t w = g >> 6;
        return w < gd_dirty_bits.size() && (gd_dirty_bits[w] & (uint64_t{1} << (g & 63u))) != 0u;
    }
    void clear_gd_dirty() {
        for (size_t i = 0; i < gd_dirty_bits.size(); ++i) gd_dirty_bits[i] = 0;
    }

    uint64_t gd_block_bitmap(uint32_t g) const {
        const uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        uint64_t v = rd_le32(gd + ext2::kGdBlockBitmap);
        if (desc_size >= ext2::kDescSize64) v |= static_cast<uint64_t>(rd_le32(gd + ext2::kGdBlockBitmapHi)) << 32;
        return v;
    }
    uint64_t gd_inode_bitmap(uint32_t g) const {
        const uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        uint64_t v = rd_le32(gd + ext2::kGdInodeBitmap);
        if (desc_size >= ext2::kDescSize64) v |= static_cast<uint64_t>(rd_le32(gd + ext2::kGdInodeBitmapHi)) << 32;
        return v;
    }
    uint64_t gd_inode_table(uint32_t g) const {
        const uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        uint64_t v = rd_le32(gd + ext2::kGdInodeTable);
        if (desc_size >= ext2::kDescSize64) v |= static_cast<uint64_t>(rd_le32(gd + ext2::kGdInodeTableHi)) << 32;
        return v;
    }
    uint32_t gd_free_blocks(uint32_t g) const {
        const uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        uint32_t v = rd_le16(gd + ext2::kGdFreeBlocksCount);
        if (desc_size >= ext2::kDescSize64) v |= static_cast<uint32_t>(rd_le16(gd + ext2::kGdFreeBlocksCountHi)) << 16;
        return v;
    }
    uint32_t gd_free_inodes(uint32_t g) const {
        const uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        uint32_t v = rd_le16(gd + ext2::kGdFreeInodesCount);
        if (desc_size >= ext2::kDescSize64) v |= static_cast<uint32_t>(rd_le16(gd + ext2::kGdFreeInodesCountHi)) << 16;
        return v;
    }
    uint32_t gd_used_dirs(uint32_t g) const {
        const uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        uint32_t v = rd_le16(gd + ext2::kGdUsedDirsCount);
        if (desc_size >= ext2::kDescSize64) v |= static_cast<uint32_t>(rd_le16(gd + ext2::kGdUsedDirsCountHi)) << 16;
        return v;
    }
    void set_gd_free_blocks(uint32_t g, uint32_t v) {
        uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        wr_le16(gd + ext2::kGdFreeBlocksCount, static_cast<uint16_t>(v & 0xFFFFu));
        if (desc_size >= ext2::kDescSize64) wr_le16(gd + ext2::kGdFreeBlocksCountHi, static_cast<uint16_t>((v >> 16) & 0xFFFFu));
        if (g == 0) bg_free_blocks = v;
        mark_gd_dirty(g);
    }
    void set_gd_free_inodes(uint32_t g, uint32_t v) {
        uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        wr_le16(gd + ext2::kGdFreeInodesCount, static_cast<uint16_t>(v & 0xFFFFu));
        if (desc_size >= ext2::kDescSize64) wr_le16(gd + ext2::kGdFreeInodesCountHi, static_cast<uint16_t>((v >> 16) & 0xFFFFu));
        if (g == 0) bg_free_inodes = v;
        mark_gd_dirty(g);
    }
    void set_gd_used_dirs(uint32_t g, uint32_t v) {
        uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        wr_le16(gd + ext2::kGdUsedDirsCount, static_cast<uint16_t>(v & 0xFFFFu));
        if (desc_size >= ext2::kDescSize64) wr_le16(gd + ext2::kGdUsedDirsCountHi, static_cast<uint16_t>((v >> 16) & 0xFFFFu));
        mark_gd_dirty(g);
    }
    uint64_t gd_disk_block(uint32_t b) const {
        if ((feature_incompat & ext2::kIncompatMetaBg) && b >= first_meta_bg) {
            const uint32_t desc_per_blk = block_size / desc_size;
            const uint64_t g = static_cast<uint64_t>(b) * desc_per_blk;
            return static_cast<uint64_t>(first_data_block) + g * blocks_per_group + (has_super(static_cast<uint32_t>(g)) ? 1u : 0u);
        }
        return (block_size == 1024u ? 2u : 1u) + b;
    }

    uint64_t disk_offset(uint64_t blk) const { return blk * block_size; }
    uint32_t run_blocks() const { return kExt2RunBytes / block_size; }
    // Whether the current content of a block is in its place on the disk, for transfers past the cache
    bool only_on_disk(uint64_t blk) { return blk_cache.peek(blk) == usr::kCacheNil && !journal.moved(blk); }

    bool blk_io_direct(bool is_write, uint64_t blk, uint8_t* buf) {
        const int done = journal.io(is_write, blk, buf);
        return done ? done > 0 : blk_io_home(is_write, blk, buf);
    }

    bool blk_io_home(bool is_write, uint64_t blk, uint8_t* buf) {
        if (g_use_mem_disk) {
            const size_t max_blk = mem_disk_bytes() / block_size;
            if (blk >= max_blk) return false;
            uint8_t* base = g_tftp_disk ? g_tftp_disk : g_mem_disk;
            if (!base) return false;
            uint8_t* mem = base + static_cast<size_t>(blk) * block_size;
            if (is_write) __builtin_memcpy(mem, buf, block_size);
            else __builtin_memcpy(buf, mem, block_size);
            return true;
        }
        uint8_t* bounce = reinterpret_cast<uint8_t*>(shm_buf) + kBlockBounceOff;
        if (is_write) {
            if (read_only) return false;
            __builtin_memcpy(bounce, buf, block_size);
        }
        abi::Sqe sq = usr::make_sqe(is_write ? abi::OpCode::kWrite : abi::OpCode::kRead,
                                    static_cast<uint32_t>(blk_fd), 0, block_size, 0, is_write ? 301 : 300);
        sq.flags = abi::kSqeFlagShm | (is_write ? abi::kSqeFlagWaitReply : 0u);
        sq.aux[0] = shm_id;
        sq.offset = kBlockBounceOff;
        sq.aux[1] = disk_offset(blk);
        const int32_t r = g_blk.io(sq, is_write ? bounce : nullptr);
        if (r != static_cast<int32_t>(block_size)) return false;
        if (!is_write) {
            __builtin_memcpy(buf, bounce, block_size);
        }
        return true;
    }

    uint8_t* cache_get(uint64_t blk, uint32_t* slot_out = nullptr) {
        if (!blk_cache.ready()) return nullptr;
        uint32_t s = blk_cache.lookup(blk);
        if (s != usr::kCacheNil) {
            if (slot_out) *slot_out = s;
            return blk_cache.slot_data(s);
        }
        s = blk_cache.insert_or_acquire(blk, [&](uint64_t old_blk, uint8_t* old_data) {
            return blk_io_direct(true, old_blk, old_data);
        });
        if (s == usr::kCacheNil) return nullptr;
        uint8_t* data = blk_cache.slot_data(s);
        if (!blk_io_direct(false, blk, data)) {
            blk_cache.invalidate(blk);
            return nullptr;
        }
        if (slot_out) *slot_out = s;
        return data;
    }

    // Reads n disk-contiguous blocks with one device request into run_buf.
    bool blk_read_run(uint64_t blk, uint32_t n) {
        const uint32_t bytes = n * block_size;
        if (!run_buf || bytes > kExt2RunBytes) return false;
        if (g_use_mem_disk) {
            const size_t max_blk = mem_disk_bytes() / block_size;
            const uint8_t* base = g_tftp_disk ? g_tftp_disk : g_mem_disk;
            if (!base || blk >= max_blk || n > max_blk - blk) return false;
            __builtin_memcpy(run_buf, base + static_cast<size_t>(blk) * block_size, bytes);
            return true;
        }
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd), 0, bytes, 0, 303);
        sq.flags = abi::kSqeFlagShm;
        sq.aux[0] = run_shm_id;
        sq.offset = 0;
        sq.aux[1] = disk_offset(blk);
        return g_blk.io(sq, nullptr) == static_cast<int32_t>(bytes);
    }

    // Requests in run_buf, to or from the disk
    bool transfer(bool is_write, const usr::BlkBatchReq* reqs, size_t n) {
        if (!run_buf || (is_write && read_only)) return false;
        if (!g_use_mem_disk) return g_blk.batch(run_shm_id, run_buf, reqs, n);
        uint8_t* base = g_tftp_disk ? g_tftp_disk : g_mem_disk;
        for (size_t i = 0; i < n; ++i) {
            const usr::BlkBatchReq& r = reqs[i];
            if (r.file_offset > mem_disk_bytes() || r.len > mem_disk_bytes() - r.file_offset) return false;
            uint8_t* mem = base + r.file_offset;
            if (is_write) __builtin_memcpy(mem, run_buf + r.shm_offset, r.len);
            else __builtin_memcpy(run_buf + r.shm_offset, mem, r.len);
        }
        return true;
    }

    // What the disk has accepted survives a power cut from here on.
    bool flush_device() {
        if (g_use_mem_disk) return true;
        abi::Sqe sync = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd), 0, 0, 0, 302);
        sync.flags = abi::kSqeFlagShm;
        sync.aux[0] = shm_id;
        sync.aux[1] = abi::kBlkSyncDrive;
        return g_blk.flush(sync) >= 0;
    }

    // Cached block lbn of a file; on a miss, batches following uncached blocks up to end_lbn
    // (coalescing contiguous runs and submitting up to 15 discontiguous extents in one sys_ring_enter).
    const uint8_t* cache_get_file(const uint8_t ino_raw[128], uint32_t lbn, uint64_t phys, uint32_t end_lbn) {
        if (!blk_cache.ready() || !only_on_disk(phys)) return cache_get(phys);
        if (!run_buf || g_use_mem_disk) {
            const uint32_t max_run = kExt2RunBytes / block_size;
            uint64_t ext_phys = 0;
            uint32_t ext_len = 0;
            uint32_t n = 1;
            if (get_inode_extent(ino_raw, lbn, ext_phys, ext_len) && ext_phys == phys && ext_len > 1u) {
                uint32_t lim = end_lbn - lbn + 1u;
                if (lim > max_run) lim = max_run;
                if (lim > ext_len) lim = ext_len;
                while (n < lim && only_on_disk(phys + n)) ++n;
            }
            if (n > 1 && blk_read_run(phys, n)) {
                for (uint32_t i = 0; i < n; ++i) {
                    const uint32_t s = blk_cache.insert_or_acquire(phys + i, [&](uint64_t old_blk, uint8_t* old_data) {
                        return blk_io_direct(true, old_blk, old_data);
                    });
                    if (s == usr::kCacheNil) break;
                    __builtin_memcpy(blk_cache.slot_data(s), run_buf + static_cast<size_t>(i) * block_size, block_size);
                }
            }
            return cache_get(phys);
        }

        constexpr size_t kMaxExtents = abi::kRingCapacity - 1u;
        struct ExtentRun {
            uint64_t phys_start;
            uint32_t count;
            uint32_t shm_off;
        };
        ExtentRun runs[kMaxExtents]{};
        usr::BlkBatchReq breqs[kMaxExtents]{};
        size_t nruns = 0;
        uint32_t total_blocks = 0;
        const uint32_t max_blocks = kExt2RunBytes / block_size;

        uint32_t cur_lbn = lbn;
        while (nruns < kMaxExtents && total_blocks < max_blocks && cur_lbn <= end_lbn) {
            uint64_t cur_phys = 0;
            uint32_t ext_len = 0;
            if (!get_inode_extent(ino_raw, cur_lbn, cur_phys, ext_len) || cur_phys == 0 || !only_on_disk(cur_phys)) {
                break;
            }
            uint32_t lim = max_blocks - total_blocks;
            if (end_lbn - cur_lbn + 1u < lim) lim = end_lbn - cur_lbn + 1u;
            if (ext_len < lim) lim = ext_len;
            uint32_t run_n = 1u;
            while (run_n < lim && only_on_disk(cur_phys + run_n)) ++run_n;
            const uint32_t shm_off = total_blocks * block_size;
            const uint32_t bytes = run_n * block_size;
            runs[nruns] = ExtentRun{cur_phys, run_n, shm_off};
            breqs[nruns] = usr::BlkBatchReq{false, shm_off, disk_offset(cur_phys), bytes};
            ++nruns;
            total_blocks += run_n;
            cur_lbn += run_n;
        }

        if (total_blocks > 1u && g_blk.batch(run_shm_id, run_buf, breqs, nruns)) {
            for (size_t r = 0; r < nruns; ++r) {
                for (uint32_t i = 0; i < runs[r].count; ++i) {
                    const uint32_t s = blk_cache.insert_or_acquire(runs[r].phys_start + i, [&](uint64_t old_blk, uint8_t* old_data) {
                        return blk_io_direct(true, old_blk, old_data);
                    });
                    if (s == usr::kCacheNil) break;
                    __builtin_memcpy(blk_cache.slot_data(s),
                                     run_buf + runs[r].shm_off + static_cast<size_t>(i) * block_size,
                                     block_size);
                }
            }
        }
        return cache_get(phys);
    }

    // Only the content of files is not metadata.
    uint8_t* cache_acquire_for_write(uint64_t blk, bool load_existing, bool file_data = false) {
        if (!blk_cache.ready()) return nullptr;
        bool existed = false;
        const uint32_t s = blk_cache.insert_or_acquire(blk, [&](uint64_t old_blk, uint8_t* old_data) {
            return blk_io_direct(true, old_blk, old_data);
        }, &existed);
        if (s == usr::kCacheNil) return nullptr;
        uint8_t* data = blk_cache.slot_data(s);
        if (!existed && load_existing) {
            if (!blk_io_direct(false, blk, data)) {
                blk_cache.invalidate(blk);
                return nullptr;
            }
        }
        blk_cache.mark_dirty(s);
        if (!file_data) journal.join(blk);
        return data;
    }

    bool read_block(uint64_t blk, uint8_t* out) {
        const uint8_t* p = cache_get(blk);
        if (!p) return false;
        __builtin_memcpy(out, p, block_size);
        return true;
    }

    bool write_block(uint64_t blk, const uint8_t* in, bool file_data = false) {
        uint8_t* dst = cache_acquire_for_write(blk, false, file_data);
        if (!dst) return false;
        if (in != dst) __builtin_memcpy(dst, in, block_size);
        return true;
    }

    uint32_t inode_csum_seed(uint32_t ino, const uint8_t raw[128]) const {
        const uint32_t ino_le = abi::cpu_to_le32(ino);
        uint32_t c = usr::crc32c(csum_seed, &ino_le, 4);
        return usr::crc32c(c, raw + ext2::kInoGeneration, 4);
    }

    void stamp_gd_csum(uint32_t g) {
        if (g >= num_groups) return;
        uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        const uint32_t g_le = abi::cpu_to_le32(g);
        if (has_metadata_csum) {
            uint32_t c = usr::crc32c(csum_seed, &g_le, 4);
            c = usr::crc32c(c, gd, ext2::kGdChecksum);
            const uint16_t z = 0;
            c = usr::crc32c(c, &z, 2);
            if (desc_size > ext2::kGdChecksum + 2u) {
                c = usr::crc32c(c, gd + ext2::kGdChecksum + 2u, desc_size - ext2::kGdChecksum - 2u);
            }
            wr_le16(gd + ext2::kGdChecksum, static_cast<uint16_t>(c & 0xFFFFu));
        } else if (has_gdt_csum) {
            uint16_t c = ext2::crc16(0xFFFFu, sb_raw + ext2::kSbUuid, ext2::kUuidLen);
            c = ext2::crc16(c, &g_le, 4);
            c = ext2::crc16(c, gd, ext2::kGdChecksum);
            if (desc_size > ext2::kDescSize) {
                c = ext2::crc16(c, gd + ext2::kDescSize, desc_size - ext2::kDescSize);
            }
            wr_le16(gd + ext2::kGdChecksum, c);
        }
    }

    void update_bitmap_csum(uint32_t g, bool is_inode, const uint8_t* bm) {
        if (!has_metadata_csum || g >= num_groups) return;
        const uint32_t sz = (is_inode ? inodes_per_group : blocks_per_group) / 8u;
        const uint32_t c = usr::crc32c(csum_seed, bm, sz);
        uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        wr_le16(gd + (is_inode ? ext2::kGdInodeBitmapCsumLo : ext2::kGdBlockBitmapCsumLo), static_cast<uint16_t>(c & 0xFFFFu));
        if (desc_size >= ext2::kDescSize64) {
            wr_le16(gd + (is_inode ? ext2::kGdInodeBitmapCsumHi : ext2::kGdBlockBitmapCsumHi), static_cast<uint16_t>((c >> 16) & 0xFFFFu));
        }
        mark_gd_dirty(g);
    }

    void stamp_dir_block(uint32_t dir_ino, const uint8_t dir_raw[128], uint8_t* dbuf) const {
        if (!has_metadata_csum || block_size < 12u) return;
        const uint32_t toff = block_size - 12u;
        wr_le32(dbuf + toff + 0u, 0u);
        wr_le16(dbuf + toff + 4u, 12u);
        dbuf[toff + 6u] = 0u;
        dbuf[toff + 7u] = ext2::kFtDirCsum;
        const uint32_t c = usr::crc32c(inode_csum_seed(dir_ino, dir_raw), dbuf, toff);
        wr_le32(dbuf + toff + 8u, c);
    }

    void stamp_dx_block(uint32_t dir_ino, const uint8_t dir_raw[128], uint8_t* dbuf, bool is_root) const {
        if (!has_metadata_csum || block_size < ext2::kDxRootEntriesOff + ext2::kDxTailSize) return;
        const uint32_t ent_off = is_root ? ext2::kDxRootEntriesOff : ext2::kDxNodeEntriesOff;
        const uint16_t count = rd_le16(dbuf + ent_off + 2u);
        const uint32_t tail_off = block_size - ext2::kDxTailSize;
        const uint32_t csum_len = ent_off + static_cast<uint32_t>(count) * ext2::kDxEntrySize;
        if (csum_len > tail_off) return;
        wr_le32(dbuf + tail_off, 0u);
        wr_le32(dbuf + tail_off + 4u, 0u);
        uint32_t c = inode_csum_seed(dir_ino, dir_raw);
        c = usr::crc32c(c, dbuf, csum_len);
        static constexpr uint8_t kZeroTail[ext2::kDxTailSize]{};
        c = usr::crc32c(c, kZeroTail, sizeof(kZeroTail));
        wr_le32(dbuf + tail_off + 4u, c);
    }

    void stamp_extent_block(uint32_t ino, const uint8_t ino_raw[128], uint8_t* ebuf) const {
        if (!has_metadata_csum || block_size < 4u) return;
        const uint32_t c = usr::crc32c(inode_csum_seed(ino, ino_raw), ebuf, block_size - 4u);
        wr_le32(ebuf + block_size - 4u, c);
    }

    void stamp_xattr_block(uint64_t blk, uint8_t* xbuf) const {
        if (!has_metadata_csum || block_size < ext2::kXattrHdrSize) return;
        const uint32_t blk_le[2] = {abi::cpu_to_le32(static_cast<uint32_t>(blk)),
                                    abi::cpu_to_le32(static_cast<uint32_t>(blk >> 32))};
        const uint32_t z = 0;
        uint32_t c = usr::crc32c(csum_seed, blk_le, sizeof(blk_le));
        c = usr::crc32c(c, xbuf, ext2::kXattrHdrChecksum);
        c = usr::crc32c(c, &z, 4);
        c = usr::crc32c(c, xbuf + ext2::kXattrHdrChecksum + 4u, block_size - ext2::kXattrHdrChecksum - 4u);
        wr_le32(xbuf + ext2::kXattrHdrChecksum, c);
    }

    uint64_t super_block() const { return block_size == 1024u ? 1u : 0u; }
    uint32_t super_in_block() const { return ext2::kSuperOffset % block_size; }
    void stamp_super(uint8_t* sb) const {
        if (has_metadata_csum) wr_le32(sb + ext2::kSbChecksum, usr::crc32c(~0u, sb, ext2::kSbChecksum));
    }

    // With a journal, the counters become part of the transaction when it is committed.
    bool flush_super_and_gd(bool commit = false) {
        if (read_only) return false;
        if (commit && !sb_gd_dirty) return true;
        if (journal.active() && !commit) return sb_gd_dirty = true;
        wr_le32(sb_raw + ext2::kSbFreeBlocksCount, static_cast<uint32_t>(free_blocks_count));
        if (feature_incompat & ext2::kIncompat64Bit) {
            wr_le32(sb_raw + ext2::kSbFreeBlocksCountHi, static_cast<uint32_t>(free_blocks_count >> 32));
        }
        wr_le32(sb_raw + ext2::kSbFreeInodesCount, free_inodes_count);
        wr_le32(sb_raw + ext2::kSbWtime, now());
        stamp_super(sb_raw);
        const uint32_t desc_per_blk = block_size / desc_size;
        if (block_size == 1024u) {
            if (!write_block(1u, sb_raw)) return false;
        } else {
            uint8_t* block = cache_acquire_for_write(super_block(), true);
            if (!block) return false;
            __builtin_memcpy(block + super_in_block(), sb_raw, sizeof(sb_raw));
        }
        sb_gd_dirty = false;
        const bool have_dirty_bits = !gd_dirty_bits.empty();
        for (uint32_t b = 0; b < gd_blocks; ++b) {
            const uint32_t g0 = b * desc_per_blk;
            const uint32_t g1 = (g0 + desc_per_blk < num_groups) ? (g0 + desc_per_blk) : num_groups;
            bool blk_dirty = !have_dirty_bits;
            if (have_dirty_bits) {
                for (uint32_t g = g0; g < g1; ++g) {
                    if (is_gd_dirty(g)) {
                        stamp_gd_csum(g);
                        blk_dirty = true;
                    }
                }
            } else if (has_metadata_csum || has_gdt_csum) {
                for (uint32_t g = g0; g < g1; ++g) stamp_gd_csum(g);
            }
            if (!blk_dirty) continue;
            const uint8_t* cur = gd_raw + static_cast<size_t>(b) * block_size;
            const uint64_t dst_blk = gd_disk_block(b);
            if (commit && !have_dirty_bits) {
                const uint8_t* before = cache_get(dst_blk);
                if (before && __builtin_memcmp(before, cur, block_size) == 0) continue;
            }
            if (!write_block(dst_blk, cur)) return false;
        }
        clear_gd_dirty();
        return true;
    }

    // While the flag is set, the volume needs its journal.
    bool set_recover(bool on) {
        feature_incompat = on ? feature_incompat | ext2::kIncompatRecover : feature_incompat & ~ext2::kIncompatRecover;
        wr_le32(sb_raw + ext2::kSbFeatureIncompat, feature_incompat);
        stamp_super(sb_raw);
        uint8_t* block = cache_get(super_block());
        if (!block) return false;
        __builtin_memcpy(block + super_in_block(), sb_raw, sizeof(sb_raw));
        return blk_io_home(true, super_block(), block);
    }
    void keep_recover(uint8_t* block) const {
        uint8_t* sb = block + super_in_block();
        wr_le32(sb + ext2::kSbFeatureIncompat, rd_le32(sb + ext2::kSbFeatureIncompat) | ext2::kIncompatRecover);
        stamp_super(sb);
    }
    uint32_t now() { return read_rtc_epoch(*ring); }

    bool read_inode(uint32_t ino, uint8_t out[128]) {
        if (ino == 0 || ino > inodes_count || inodes_per_group == 0) return false;
        if (inode_cache.ready()) {
            if (const InodeRaw* cached = inode_cache.lookup(ino)) {
                __builtin_memcpy(out, cached->raw, 128);
                return true;
            }
        }
        const uint32_t g = (ino - 1u) / inodes_per_group;
        if (g >= num_groups) return false;
        const uint32_t idx = (ino - 1u) % inodes_per_group;
        const uint32_t byte_off = idx * inode_size;
        const uint64_t blk = gd_inode_table(g) + (byte_off / block_size);
        const uint32_t off = byte_off % block_size;
        const uint8_t* p = cache_get(blk);
        if (!p) return false;
        __builtin_memcpy(out, p + off, 128);
        if (inode_cache.ready()) {
            if (InodeRaw* ic = inode_cache.insert_or_acquire(ino)) {
                __builtin_memcpy(ic->raw, out, 128);
            }
        }
        return true;
    }

    static constexpr uint8_t kTimeAtime  = 1u << 0;
    static constexpr uint8_t kTimeMtime  = 1u << 1;
    static constexpr uint8_t kTimeCtime  = 1u << 2;
    static constexpr uint8_t kTimeCrtime = 1u << 3;

    bool write_inode_ex(uint32_t ino, const uint8_t in[128], uint8_t time_mask = 0, const RtcTime* ts = nullptr) {
        if (ino == 0 || ino > inodes_count || inodes_per_group == 0) return false;
        const uint32_t g = (ino - 1u) / inodes_per_group;
        if (g >= num_groups) return false;
        const uint32_t idx = (ino - 1u) % inodes_per_group;
        const uint32_t byte_off = idx * inode_size;
        const uint64_t blk = gd_inode_table(g) + (byte_off / block_size);
        const uint32_t off = byte_off % block_size;
        uint32_t slot = 0;
        uint8_t* p = cache_get(blk, &slot);
        if (!p) return false;
        uint8_t* full = p + off;
        __builtin_memcpy(full, in, 128);
        if (time_mask != 0 && ts != nullptr && inode_size > ext2::kGoodOldInodeSize) {
            const uint16_t extra = rd_le16(full + ext2::kInoExtraIsize);
            const uint32_t extra_end = ext2::kGoodOldInodeSize + extra;
            const uint32_t enc = ext2::encode_extra_time(ts->sec, ts->nsec);
            if ((time_mask & kTimeCtime) && extra_end >= ext2::kInoCtimeExtra + 4u && inode_size >= ext2::kInoCtimeExtra + 4u)
                wr_le32(full + ext2::kInoCtimeExtra, enc);
            if ((time_mask & kTimeMtime) && extra_end >= ext2::kInoMtimeExtra + 4u && inode_size >= ext2::kInoMtimeExtra + 4u)
                wr_le32(full + ext2::kInoMtimeExtra, enc);
            if ((time_mask & kTimeAtime) && extra_end >= ext2::kInoAtimeExtra + 4u && inode_size >= ext2::kInoAtimeExtra + 4u)
                wr_le32(full + ext2::kInoAtimeExtra, enc);
            if ((time_mask & kTimeCrtime) && extra_end >= ext2::kInoCrtimeExtra + 4u && inode_size >= ext2::kInoCrtimeExtra + 4u) {
                wr_le32(full + ext2::kInoCrtime, static_cast<uint32_t>(ts->sec));
                wr_le32(full + ext2::kInoCrtimeExtra, enc);
            }
        }
        if (has_metadata_csum) {
            const uint16_t extra = (inode_size > ext2::kGoodOldInodeSize) ? rd_le16(full + ext2::kInoExtraIsize) : 0u;
            const bool has_hi = (inode_size > ext2::kGoodOldInodeSize && (uint32_t{ext2::kGoodOldInodeSize} + extra) >= (ext2::kInoChecksumHi + 2u));
            const uint16_t z = 0;
            uint32_t c = inode_csum_seed(ino, full);
            c = usr::crc32c(c, full, ext2::kInoChecksumLo);
            c = usr::crc32c(c, &z, 2);
            c = usr::crc32c(c, full + ext2::kInoChecksumLo + 2u, ext2::kGoodOldInodeSize - ext2::kInoChecksumLo - 2u);
            if (inode_size > ext2::kGoodOldInodeSize) {
                if (has_hi) {
                    c = usr::crc32c(c, full + ext2::kGoodOldInodeSize, ext2::kInoChecksumHi - ext2::kGoodOldInodeSize);
                    c = usr::crc32c(c, &z, 2);
                    c = usr::crc32c(c, full + ext2::kInoChecksumHi + 2u, inode_size - ext2::kInoChecksumHi - 2u);
                } else {
                    c = usr::crc32c(c, full + ext2::kGoodOldInodeSize, inode_size - ext2::kGoodOldInodeSize);
                }
            }
            wr_le16(full + ext2::kInoChecksumLo, static_cast<uint16_t>(c & 0xFFFFu));
            if (has_hi) wr_le16(full + ext2::kInoChecksumHi, static_cast<uint16_t>((c >> 16) & 0xFFFFu));
        }
        blk_cache.mark_dirty(slot);
        journal.join(blk);
        if (inode_cache.ready()) {
            if (InodeRaw* ic = inode_cache.insert_or_acquire(ino)) {
                __builtin_memcpy(ic->raw, full, 128);
            }
        }
        return true;
    }

    bool write_inode(uint32_t ino, const uint8_t in[128]) {
        return write_inode_ex(ino, in, 0, nullptr);
    }

    // Group with a backup of the superblock and the group descriptors
    bool has_super(uint32_t g) const {
        if (g != 0 && (feature_compat & ext2::kCompatSparseSuper2))
            return g == rd_le32(sb_raw + ext2::kSbBackupBgs) || g == rd_le32(sb_raw + ext2::kSbBackupBgs + 4u);
        if (g <= 1u || !(feature_ro_compat & ext2::kRoCompatSparseSuper)) return true;
        for (uint32_t base = 3; base <= 7u; base += 2u) {
            uint64_t p = base;
            while (p < g) p *= base;
            if (p == g) return true;
        }
        return false;
    }

    // How many blocks at the start of a group hold them. With meta_bg, groups have the descriptors of their neighbours.
    uint32_t super_blocks(uint32_t g) const {
        const uint32_t super = has_super(g) ? 1u : 0u, per = block_size / desc_size;
        const bool meta = (feature_incompat & ext2::kIncompatMetaBg) != 0;
        if (meta && g / per >= first_meta_bg) return super + (g % per < 2u || g % per == per - 1u ? 1u : 0u);
        const uint32_t gdt = meta && first_meta_bg < gd_blocks ? first_meta_bg : gd_blocks;
        return super ? 1u + gdt + rd_le16(sb_raw + ext2::kSbReservedGdtBlocks) : 0u;
    }
    uint32_t inode_table_blocks() const {
        return static_cast<uint32_t>((static_cast<uint64_t>(inodes_per_group) * inode_size + block_size - 1u) / block_size);
    }

    bool find_zones() {
        zones.clear();
        size_t tail[5]{}; // the last zone of each kind, which neighbouring groups continue with flex_bg
        const auto add = [&](size_t kind, uint64_t start, uint64_t n) {
            if (n == 0) return true;
            for (const size_t t : tail) {
                if (t >= zones.size() || zones[t].end != start) continue;
                zones[t].end += n;
                tail[kind] = t;
                return true;
            }
            tail[kind] = zones.size();
            return zones.push(Zone{start, start + n});
        };
        for (uint32_t g = 0; g < num_groups; ++g) {
            if (!add(0, static_cast<uint64_t>(first_data_block) + static_cast<uint64_t>(g) * blocks_per_group, super_blocks(g)) ||
                !add(1, gd_block_bitmap(g), 1) || !add(2, gd_inode_bitmap(g), 1) ||
                !add(3, gd_inode_table(g), inode_table_blocks())) return false;
        }
        for (const auto& r : journal.runs())
            if (!add(4, r.blk, r.n)) return false;
        usr::sort(zones, [](const Zone& a, const Zone& b) { return a.start < b.start; });
        size_t n = 0;
        for (const Zone z : zones) {
            if (n == 0 || z.start > zones[n - 1u].end) zones[n++] = z;
            else if (z.end > zones[n - 1u].end) zones[n - 1u].end = z.end;
        }
        return zones.resize(n);
    }

    // How many of n blocks from blk on may belong to a file
    uint32_t file_blocks(uint64_t blk, uint32_t n) const {
        if (blk < first_data_block || blk >= blocks_count) return 0;
        size_t lo = 0, hi = zones.size();
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2u;
            if (zones[mid].end <= blk) lo = mid + 1u;
            else hi = mid;
        }
        const uint64_t end = lo < zones.size() ? zones[lo].start : blocks_count;
        return end <= blk ? 0u : end - blk < n ? static_cast<uint32_t>(end - blk) : n;
    }
    // The blocks of a file's mapping lie where those of its data may.
    uint8_t* map_get(uint64_t blk) { return file_blocks(blk, 1) ? cache_get(blk) : nullptr; }
    bool map_read(uint64_t blk, uint8_t* out) { return file_blocks(blk, 1) && read_block(blk, out); }
    uint8_t* map_write(uint64_t blk) { return file_blocks(blk, 1) ? cache_acquire_for_write(blk, true) : nullptr; }

    // mke2fs does not write the bitmaps of groups that it marks so; returns the bitmap, dirty and valid.
    uint8_t* bitmap_for_write(uint32_t g, bool is_inode) {
        const uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        const bool fresh = (rd_le16(gd + ext2::kGdFlags) & (is_inode ? ext2::kBgInodeUninit : ext2::kBgBlockUninit)) != 0;
        uint8_t* bm = cache_acquire_for_write(is_inode ? gd_inode_bitmap(g) : gd_block_bitmap(g), !fresh);
        if (!bm || !fresh) return bm;
        const auto use = [&](uint32_t from, uint32_t n) {
            for (uint32_t i = from; i < from + n && i < block_size * 8u; ++i) bm[i >> 3] |= static_cast<uint8_t>(1u << (i & 7u));
        };
        __builtin_memset(bm, 0, block_size);
        uint32_t count = inodes_per_group;
        if (!is_inode) {
            const uint64_t start = static_cast<uint64_t>(first_data_block) + static_cast<uint64_t>(g) * blocks_per_group;
            const uint64_t rem = blocks_count > start ? blocks_count - start : 0u;
            count = rem < blocks_per_group ? static_cast<uint32_t>(rem) : blocks_per_group;
            use(0, super_blocks(g));
            const auto own = [&](uint64_t blk, uint32_t n) { if (blk >= start && blk - start < count) use(static_cast<uint32_t>(blk - start), n); };
            own(gd_block_bitmap(g), 1);
            own(gd_inode_bitmap(g), 1);
            own(gd_inode_table(g), inode_table_blocks());
        }
        use(count, block_size * 8u - count);
        return bm;
    }

    // 64-bit word scan for first 0 bit in [lo, hi) of bitmap bm. Returns hi if none.
    static uint32_t find_zero_bit(const uint8_t* bm, uint32_t lo, uint32_t hi) {
        uint32_t i = lo;
        while (i < hi && (i & 63u) != 0) {
            if ((bm[i >> 3] & (1u << (i & 7u))) == 0) return i;
            ++i;
        }
        while (i + 64u <= hi) {
            const uint64_t inv = ~abi::rd_le64(bm + (i >> 3)); // the bits' order on the disk
            if (inv != 0) return i + static_cast<uint32_t>(__builtin_ctzll(inv));
            i += 64u;
        }
        while (i < hi) {
            if ((bm[i >> 3] & (1u << (i & 7u))) == 0) return i;
            ++i;
        }
        return hi;
    }

    // Allocates 1..want contiguous free blocks in a single group bitmap (in-place in blk_cache).
    // If goal != 0, starts searching near goal to maximize extent contiguity.
    uint32_t alloc_block_run(uint32_t want, uint64_t& out_first, bool zero_in_cache, uint64_t goal = 0) {
        if (want == 0 || num_groups == 0) return 0;
        if (trim_count) flush_trim();
        uint32_t start_g = (alloc_hint_group < num_groups) ? alloc_hint_group : 0u;
        uint32_t start_bit = alloc_hint_bit;
        if (goal >= first_data_block && goal < blocks_count) {
            const uint64_t rel = goal - first_data_block;
            const uint64_t gg = rel / blocks_per_group;
            if (gg < num_groups) {
                start_g = static_cast<uint32_t>(gg);
                start_bit = static_cast<uint32_t>(rel % blocks_per_group);
            }
        }
        for (uint32_t step = 0; step < num_groups; ++step) {
            const uint32_t g = (start_g + step) % num_groups;
            const uint32_t gf = gd_free_blocks(g);
            if (gf == 0) continue;
            uint8_t* bm = bitmap_for_write(g, false);
            if (!bm) continue;
            const uint64_t grp_start = static_cast<uint64_t>(first_data_block) + static_cast<uint64_t>(g) * blocks_per_group;
            const uint64_t grp_rem = (grp_start < blocks_count) ? (blocks_count - grp_start) : 0u;
            const uint32_t limit = (grp_rem < blocks_per_group) ? static_cast<uint32_t>(grp_rem) : blocks_per_group;
            const uint32_t max_bits = block_size * 8u;
            const uint32_t lim = (limit < max_bits) ? limit : max_bits;
            const uint32_t start_i = (step == 0 && start_bit < lim) ? start_bit : 0u;

            uint32_t found = lim;
            for (uint32_t pass = 0; pass < 2u && found == lim; ++pass) {
                uint32_t lo = (pass == 0) ? start_i : 0u;
                const uint32_t hi = (pass == 0) ? lim : start_i;
                while (lo < hi) {
                    const uint32_t z = find_zero_bit(bm, lo, hi);
                    if (z >= hi) break;
                    if (file_blocks(grp_start + z, 1u) != 0) {
                        found = z;
                        break;
                    }
                    lo = z + 1u;
                }
            }
            if (found >= lim) continue;

            uint32_t cap = want;
            if (cap > gf) cap = gf;
            const uint32_t safe = file_blocks(grp_start + found, cap);
            if (safe == 0) continue;
            if (cap > safe) cap = safe;
            uint32_t got = 0;
            while (got < cap && found + got < lim) {
                const uint32_t bit = found + got;
                if ((bm[bit >> 3] & (1u << (bit & 7u))) != 0) break;
                bm[bit >> 3] |= static_cast<uint8_t>(1u << (bit & 7u));
                ++got;
            }
            if (got == 0) continue;
            update_bitmap_csum(g, false, bm);
            free_blocks_count = (free_blocks_count > got) ? (free_blocks_count - got) : 0u;
            set_gd_free_blocks(g, gf - got);
            uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
            wr_le16(gd + ext2::kGdFlags, static_cast<uint16_t>(rd_le16(gd + ext2::kGdFlags) & ~ext2::kBgBlockUninit));
            mark_gd_dirty(g);
            alloc_hint_group = g;
            alloc_hint_bit = (found + got < lim) ? (found + got) : 0u;
            out_first = grp_start + found;
            if (zero_in_cache) {
                for (uint32_t k = 0; k < got; ++k) {
                    uint8_t* dst = cache_acquire_for_write(out_first + k, false);
                    if (dst) __builtin_memset(dst, 0, block_size);
                }
            }
            return got;
        }
        return 0;
    }

    uint64_t alloc_block(uint64_t goal = 0) {
        uint64_t blk = 0;
        return alloc_block_run(1u, blk, true, goal) ? blk : 0u;
    }

    void flush_trim() {
        if (!trim_count) return;
        const uint64_t s = trim_start;
        const uint32_t n = trim_count;
        trim_start = 0;
        trim_count = 0;
        if (trim_disabled || g_use_mem_disk || blk_fd < 0) return;
        const abi::BlkDiscardRange r{s * block_size, static_cast<uint64_t>(n) * block_size};
        abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(blk_fd),
                                   reinterpret_cast<uintptr_t>(&r), sizeof(r), 0, 303);
        q.flags = abi::kSqeFlagWaitReply;
        q.aux[1] = abi::kBlkDiscard;
        if (g_blk.io(q, nullptr) == abi::kErrNotImpl) trim_disabled = true;
    }

    void note_trim(uint64_t blk, uint32_t n) {
        if (trim_disabled || g_use_mem_disk || n == 0) return;
        if (trim_count > 0u && blk == trim_start + trim_count) {
            trim_count += n;
            return;
        }
        flush_trim();
        trim_start = blk;
        trim_count = n;
    }

    // Marks blocks as used in the bitmaps (used by fast-commit replay). Returns false on I/O error.
    bool mark_used(uint64_t blk, uint32_t n) {
        while (n > 0) {
            if (blk < first_data_block || blk >= blocks_count) return false;
            const uint64_t rel = blk - first_data_block;
            const uint64_t gg = rel / blocks_per_group;
            const uint32_t from = static_cast<uint32_t>(rel % blocks_per_group);
            const uint32_t count = blocks_per_group - from < n ? blocks_per_group - from : n;
            if (gg >= num_groups) return false;
            const uint32_t g = static_cast<uint32_t>(gg);
            uint8_t* bm = from + count <= block_size * 8u ? bitmap_for_write(g, false) : nullptr;
            if (!bm) return false;
            uint32_t newly_set = 0;
            for (uint32_t i = from; i < from + count; ++i) {
                const uint8_t bit = static_cast<uint8_t>(1u << (i & 7u));
                if (!(bm[i >> 3] & bit)) bm[i >> 3] |= bit, ++newly_set;
            }
            if (newly_set) {
                update_bitmap_csum(g, false, bm);
                free_blocks_count = free_blocks_count > newly_set ? free_blocks_count - newly_set : 0u;
                const uint32_t gf = gd_free_blocks(g);
                set_gd_free_blocks(g, gf > newly_set ? gf - newly_set : 0u);
                uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
                wr_le16(gd + ext2::kGdFlags, static_cast<uint16_t>(rd_le16(gd + ext2::kGdFlags) & ~ext2::kBgBlockUninit));
                mark_gd_dirty(g);
            }
            blk += count;
            n -= count;
        }
        return true;
    }

    // Clears the blocks in the bitmaps; false if some were free already.
    bool clear_used(uint64_t blk, uint32_t n) {
        bool ok = true;
        while (n > 0) {
            const uint64_t rel = blk - first_data_block, gg = rel / blocks_per_group;
            const uint32_t from = static_cast<uint32_t>(rel % blocks_per_group);
            const uint32_t count = blocks_per_group - from < n ? blocks_per_group - from : n;
            const uint32_t g = static_cast<uint32_t>(gg);
            uint8_t* bm = gg < num_groups && from + count <= block_size * 8u ? bitmap_for_write(g, false) : nullptr;
            if (!bm) return false;
            uint32_t cleared = 0;
            for (uint32_t i = from; i < from + count; ++i) {
                const uint8_t bit = static_cast<uint8_t>(1u << (i & 7u));
                if (bm[i >> 3] & bit) bm[i >> 3] &= static_cast<uint8_t>(~bit), ++cleared;
            }
            update_bitmap_csum(g, false, bm);
            free_blocks_count += cleared;
            set_gd_free_blocks(g, gd_free_blocks(g) + cleared);
            ok = ok && cleared == count;
            blk += count;
            n -= count;
        }
        return ok;
    }

    void free_blocks(uint64_t blk, uint32_t n) {
        if (blk == 0 || blocks_per_group == 0 || file_blocks(blk, n) != n) return;
        if (journal.active()) return journal.release(blk, n);
        const bool used = clear_used(blk, n);
        for (uint32_t i = 0; i < n; ++i) blk_cache.invalidate(blk + i);
        if (used) note_trim(blk, n);
    }
    void free_block(uint64_t blk) { free_blocks(blk, 1); }

    // ext2-srv writes the 128-byte base inode only: zero the extra fields of a reused large inode
    void clear_inode_extra(uint32_t ino) {
        if (inode_size <= ext2::kGoodOldInodeSize) return;
        const uint32_t byte_off = ((ino - 1u) % inodes_per_group) * inode_size;
        const uint64_t blk = gd_inode_table((ino - 1u) / inodes_per_group) + byte_off / block_size;
        uint32_t slot = 0;
        uint8_t* p = cache_get(blk, &slot);
        if (!p) return;
        __builtin_memset(p + (byte_off % block_size) + ext2::kGoodOldInodeSize, 0, inode_size - ext2::kGoodOldInodeSize);
        if (has_metadata_csum || want_extra_isize != 0u) {
            uint16_t extra = want_extra_isize ? want_extra_isize : 32u;
            if (extra > inode_size - ext2::kGoodOldInodeSize) extra = static_cast<uint16_t>(inode_size - ext2::kGoodOldInodeSize);
            wr_le16(p + (byte_off % block_size) + ext2::kInoExtraIsize, extra);
        }
        blk_cache.mark_dirty(slot);
        journal.join(blk);
    }

    // Locality-aware inode allocation (parent group for files; spread directories across groups).
    uint32_t alloc_inode(bool is_dir = false, uint32_t parent_ino = 0) {
        if (num_groups == 0) return 0;
        uint32_t start_g = 0;
        if (is_dir && num_groups > 1u) {
            // Spread directories across groups with above-average free space.
            const uint64_t avg_free = free_blocks_count / num_groups;
            const uint32_t rr = dir_alloc_rr++ % num_groups;
            start_g = rr;
            for (uint32_t step = 0; step < num_groups; ++step) {
                const uint32_t g = (rr + step) % num_groups;
                if (gd_free_inodes(g) > 0 && gd_free_blocks(g) >= avg_free) {
                    start_g = g;
                    break;
                }
            }
        } else if (parent_ino > 0 && inodes_per_group > 0) {
            const uint32_t pg = (parent_ino - 1u) / inodes_per_group;
            if (pg < num_groups) start_g = pg;
        }
        const uint32_t max_bits = block_size * 8u;
        const uint32_t lim = inodes_per_group < max_bits ? inodes_per_group : max_bits;
        for (uint32_t step = 0; step < num_groups; ++step) {
            const uint32_t g = (start_g + step) % num_groups;
            const uint32_t gf = gd_free_inodes(g);
            if (gf == 0) continue;
            uint8_t* bm = bitmap_for_write(g, true);
            if (!bm) continue;
            const uint32_t min_i = (g == 0) ? 10u : 0u;
            uint32_t hint = (g < inode_alloc_hint.size() && inode_alloc_hint[g] >= min_i && inode_alloc_hint[g] < lim)
                ? inode_alloc_hint[g] : min_i;
            uint32_t i = find_zero_bit(bm, hint, lim);
            if (i == lim && hint > min_i) i = find_zero_bit(bm, min_i, hint);
            if (i >= lim) continue;

            bm[i >> 3] |= static_cast<uint8_t>(1u << (i & 7u));
            update_bitmap_csum(g, true, bm);
            if (free_inodes_count > 0) --free_inodes_count;
            set_gd_free_inodes(g, gf - 1u);
            if (is_dir) set_gd_used_dirs(g, gd_used_dirs(g) + 1u);
            uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
            wr_le16(gd + ext2::kGdFlags, static_cast<uint16_t>(rd_le16(gd + ext2::kGdFlags) & ~ext2::kBgInodeUninit));
            const uint32_t cur_unused = rd_le16(gd + ext2::kGdItableUnusedLo) |
                ((desc_size >= ext2::kDescSize64) ? (static_cast<uint32_t>(rd_le16(gd + ext2::kGdItableUnusedHi)) << 16) : 0u);
            const uint32_t max_unused = (i + 1u < inodes_per_group) ? (inodes_per_group - (i + 1u)) : 0u;
            if (cur_unused > max_unused) {
                wr_le16(gd + ext2::kGdItableUnusedLo, static_cast<uint16_t>(max_unused & 0xFFFFu));
                if (desc_size >= ext2::kDescSize64) {
                    wr_le16(gd + ext2::kGdItableUnusedHi, static_cast<uint16_t>((max_unused >> 16) & 0xFFFFu));
                }
            }
            mark_gd_dirty(g);
            if (g < inode_alloc_hint.size()) inode_alloc_hint[g] = (i + 1u < lim) ? (i + 1u) : min_i;
            const uint32_t ino = g * inodes_per_group + i + 1u;
            clear_inode_extra(ino);
            return ino;
        }
        return 0;
    }

    void free_inode(uint32_t ino, bool is_dir = false) {
        if (ino <= 10 || ino > inodes_count || inodes_per_group == 0) return;
        const uint32_t g = (ino - 1u) / inodes_per_group;
        const uint32_t i = (ino - 1u) % inodes_per_group;
        if (g >= num_groups || (i / 8) >= block_size) return;
        static constexpr uint8_t kNone[128]{};
        settle_released(write_inode(ino, kNone));
        uint8_t* bm = cache_acquire_for_write(gd_inode_bitmap(g), true);
        if (!bm) return;
        if ((bm[i >> 3] & (1u << (i & 7u))) != 0) {
            bm[i >> 3] &= static_cast<uint8_t>(~(1u << (i & 7u)));
            update_bitmap_csum(g, true, bm);
            ++free_inodes_count;
            set_gd_free_inodes(g, gd_free_inodes(g) + 1u);
            if (is_dir && gd_used_dirs(g) > 0) set_gd_used_dirs(g, gd_used_dirs(g) - 1u);
            if (g < inode_alloc_hint.size() && i < inode_alloc_hint[g]) inode_alloc_hint[g] = i;
            inode_cache.invalidate(ino);
        }
    }


    static uint64_t ext4_extent_start(const uint8_t* ex) {
        return static_cast<uint64_t>(rd_le32(ex + ext2::kExtStartLo)) |
               (static_cast<uint64_t>(rd_le16(ex + ext2::kExtStartHi)) << 32);
    }
    static uint64_t ext4_idx_leaf(const uint8_t* ix) {
        return static_cast<uint64_t>(rd_le32(ix + ext2::kExtIdxLeafLo)) |
               (static_cast<uint64_t>(rd_le16(ix + ext2::kExtIdxLeafHi)) << 32);
    }
    static void ext4_set_extent_start(uint8_t* ex, uint64_t phys) {
        wr_le32(ex + ext2::kExtStartLo, static_cast<uint32_t>(phys));
        wr_le16(ex + ext2::kExtStartHi, static_cast<uint16_t>((phys >> 32) & 0xFFFFu));
    }
    static void ext4_set_idx_leaf(uint8_t* ix, uint64_t phys) {
        wr_le32(ix + ext2::kExtIdxLeafLo, static_cast<uint32_t>(phys));
        wr_le16(ix + ext2::kExtIdxLeafHi, static_cast<uint16_t>((phys >> 32) & 0xFFFFu));
    }

    static void ext4_init_inode_extents(uint8_t raw[128]) {
        wr_le32(raw + ext2::kInoFlags, rd_le32(raw + ext2::kInoFlags) | ext2::kExtentsFl);
        wr_le16(raw + ext2::kInoBlock, ext2::kExtMagic);
        wr_le16(raw + ext2::kInoBlock + ext2::kExtHdrEntries, 0u);
        wr_le16(raw + ext2::kInoBlock + ext2::kExtHdrMax, 4u); // inline in inode
        wr_le16(raw + ext2::kInoBlock + ext2::kExtHdrDepth, 0u);
        wr_le32(raw + ext2::kInoBlock + ext2::kExtHdrGeneration, 0u);
    }

    // Binary search extent tree: returns contiguous physical run starting at lbn (phys == 0 for hole/unwritten, run_len >= 1).
    bool ext4_get_extent_node(const uint8_t* node, uint32_t lbn, int guard, uint64_t& phys, uint32_t& run_len) {
        if (guard > 6 || rd_le16(node + ext2::kExtHdrMagic) != ext2::kExtMagic) return false;
        const uint16_t entries = rd_le16(node + ext2::kExtHdrEntries);
        const uint16_t depth   = rd_le16(node + ext2::kExtHdrDepth);
        const uint32_t capacity = guard ? (block_size - ext2::kExtHdrSize) / ext2::kExtEntrySize : 4u;
        if (entries > capacity) return false;
        if (entries == 0) {
            phys = 0;
            run_len = 0xFFFFFFFFu - lbn;
            return true;
        }
        // Binary search for last entry with block <= lbn.
        uint32_t lo = 0, hi = entries;
        while (lo < hi) {
            const uint32_t mid = lo + (hi - lo) / 2u;
            const uint32_t eb = rd_le32(node + ext2::kExtHdrSize + mid * ext2::kExtEntrySize + ext2::kExtBlock);
            if (eb <= lbn) lo = mid + 1u;
            else hi = mid;
        }
        if (depth == 0) {
            if (lo > 0) {
                const uint8_t* ex = node + ext2::kExtHdrSize + (lo - 1u) * ext2::kExtEntrySize;
                const uint32_t ee_block = rd_le32(ex + ext2::kExtBlock);
                const uint16_t raw_len  = rd_le16(ex + ext2::kExtLen);
                const bool unwritten    = (raw_len > ext2::kExtInitMaxLen);
                const uint32_t ee_len   = unwritten ? static_cast<uint32_t>(raw_len - ext2::kExtInitMaxLen) : raw_len;
                const uint64_t start    = ext4_extent_start(ex);
                if (lbn - ee_block < ee_len) {
                    run_len = ee_len - (lbn - ee_block);
                    if (unwritten) { phys = 0; return true; }
                    phys = start + (lbn - ee_block);
                    if (start == 0 || phys < start || phys >= blocks_count) return false;
                    if (run_len > blocks_count - phys) run_len = static_cast<uint32_t>(blocks_count - phys);
                    return true;
                }
            }
            // Hole between entries[lo - 1] and entries[lo].
            phys = 0;
            if (lo < entries) {
                const uint32_t next_blk = rd_le32(node + ext2::kExtHdrSize + lo * ext2::kExtEntrySize + ext2::kExtBlock);
                run_len = next_blk > lbn ? (next_blk - lbn) : 1u;
            } else {
                run_len = 1u;
            }
            return true;
        }
        if (lo == 0) {
            const uint32_t next_blk = rd_le32(node + ext2::kExtHdrSize + ext2::kExtBlock);
            phys = 0;
            run_len = next_blk > lbn ? (next_blk - lbn) : 1u;
            return true;
        }
        const uint64_t child_blk = ext4_idx_leaf(node + ext2::kExtHdrSize + (lo - 1u) * ext2::kExtEntrySize);
        if (!child_blk) return false;
        const uint8_t* child = map_get(child_blk);
        return child && ext4_get_extent_node(child, lbn, guard + 1, phys, run_len);
    }

    // Extent or index entry i of a node
    static uint8_t* ext4_entry(uint8_t* node, uint32_t i) { return node + ext2::kExtHdrSize + i * ext2::kExtEntrySize; }
    static void ext4_insert_entry(uint8_t* node, uint32_t i, uint32_t lbn) {
        const uint16_t entries = rd_le16(node + ext2::kExtHdrEntries);
        uint8_t* e = ext4_entry(node, i);
        __builtin_memmove(e + ext2::kExtEntrySize, e, (entries - i) * ext2::kExtEntrySize);
        __builtin_memset(e, 0, ext2::kExtEntrySize);
        wr_le32(e + ext2::kExtBlock, lbn);
        wr_le16(node + ext2::kExtHdrEntries, static_cast<uint16_t>(entries + 1u));
    }
    static void ext4_insert_extent(uint8_t* node, uint32_t i, uint32_t lbn, uint64_t phys, uint32_t n, bool unwritten) {
        ext4_insert_entry(node, i, lbn);
        wr_le16(ext4_entry(node, i) + ext2::kExtLen, static_cast<uint16_t>(unwritten ? n + ext2::kExtInitMaxLen : n));
        ext4_set_extent_start(ext4_entry(node, i), phys);
    }
    // The last entry that starts at lbn or before; entries: there is none
    static uint32_t ext4_find_entry(uint8_t* node, uint32_t lbn) {
        const uint32_t entries = rd_le16(node + ext2::kExtHdrEntries);
        uint32_t lo = 0, hi = entries;
        while (lo < hi) {
            const uint32_t mid = lo + (hi - lo) / 2u;
            if (rd_le32(ext4_entry(node, mid) + ext2::kExtBlock) <= lbn) lo = mid + 1u;
            else hi = mid;
        }
        return lo ? lo - 1u : entries;
    }
    bool ext4_valid_node(const uint8_t* node, uint32_t depth, bool in_inode) const {
        const uint32_t space = in_inode ? 4u : (block_size - ext2::kExtHdrSize) / ext2::kExtEntrySize;
        return rd_le16(node + ext2::kExtHdrMagic) == ext2::kExtMagic && rd_le16(node + ext2::kExtHdrDepth) == depth &&
               rd_le16(node + ext2::kExtHdrMax) <= space && rd_le16(node + ext2::kExtHdrEntries) <= rd_le16(node + ext2::kExtHdrMax);
    }
    // Whether a node lacks the room to map lbn to phys; for an index node, to split its child.
    static bool ext4_is_full(uint8_t* node, uint32_t lbn, uint64_t phys) {
        const uint32_t entries = rd_le16(node + ext2::kExtHdrEntries), i = ext4_find_entry(node, lbn);
        uint32_t more = 1;
        if (rd_le16(node + ext2::kExtHdrDepth) == 0 && i < entries) {
            const uint8_t* e = ext4_entry(node, i);
            const uint32_t off = lbn - rd_le32(e + ext2::kExtBlock), len = rd_le16(e + ext2::kExtLen);
            if (len > ext2::kExtInitMaxLen) more = off < len - ext2::kExtInitMaxLen ? 2u : 1u; // the rest stays unwritten
            else if (off == len && len < ext2::kExtInitMaxLen && ext4_extent_start(e) + len == phys) more = 0;
        }
        return entries + more > rd_le16(node + ext2::kExtHdrMax);
    }

    // Moves the entries of a node from `from` on to a new block; returns it, or 0.
    uint64_t ext4_move_entries(uint32_t ino, uint8_t ino_raw[128], uint8_t* node, uint32_t from) {
        const uint64_t blk = alloc_block();
        if (blk == 0) return 0;
        uint8_t* dst = cache_acquire_for_write(blk, false);
        if (!dst) return free_block(blk), 0u;
        __builtin_memset(dst, 0, block_size);
        const uint32_t n = rd_le16(node + ext2::kExtHdrEntries) - from;
        const uint32_t tail = has_metadata_csum ? 4u : 0u;
        __builtin_memcpy(dst, node, ext2::kExtHdrSize);
        wr_le16(dst + ext2::kExtHdrEntries, static_cast<uint16_t>(n));
        wr_le16(dst + ext2::kExtHdrMax, static_cast<uint16_t>((block_size - ext2::kExtHdrSize - tail) / ext2::kExtEntrySize));
        __builtin_memcpy(ext4_entry(dst, 0), ext4_entry(node, from), n * ext2::kExtEntrySize);
        stamp_extent_block(ino, ino_raw, dst);
        wr_le16(node + ext2::kExtHdrEntries, static_cast<uint16_t>(from));
        add_inode_blocks(ino_raw, 1);
        return blk;
    }

    // Maps up to n blocks from lbn on, which have no written extent, to those from phys on. Returns how many, 0: failed.
    uint32_t ext4_set_blocks(uint32_t ino, uint8_t ino_raw[128], uint32_t lbn, uint64_t phys, uint32_t n, bool mark_unwritten = false) {
        uint8_t* const root = ino_raw + ext2::kInoBlock;
        uint32_t depth = rd_le16(root + ext2::kExtHdrDepth);
        if (depth > 5u || !ext4_valid_node(root, depth, true)) return 0;
        uint32_t full = 0; // how many nodes have to be split, from the leaf up
        uint8_t* node = root;
        for (uint32_t d = depth;; --d) {
            full = ext4_is_full(node, lbn, phys) ? full + 1u : 0u;
            if (d == 0) break;
            const uint32_t i = ext4_find_entry(node, lbn), entries = rd_le16(node + ext2::kExtHdrEntries);
            const uint64_t blk = entries ? ext4_idx_leaf(ext4_entry(node, i < entries ? i : 0u)) : 0u;
            node = blk ? map_get(blk) : nullptr;
            if (!node || !ext4_valid_node(node, d - 1u, false)) return 0;
        }
        if (full > depth) {
            const uint32_t first = rd_le32(ext4_entry(root, 0) + ext2::kExtBlock);
            const uint64_t blk = depth < 5u ? ext4_move_entries(ino, ino_raw, root, 0) : 0u;
            if (blk == 0) return 0;
            wr_le16(root + ext2::kExtHdrDepth, static_cast<uint16_t>(++depth));
            ext4_insert_entry(root, 0, first);
            ext4_set_idx_leaf(ext4_entry(root, 0), blk);
        }
        // From the root down using reusable ext_scratch_[2] (no per-call heap allocs).
        uint8_t* nbuf = ext_scratch_[0];
        uint8_t* cbuf = ext_scratch_[1];
        node = root;
        uint64_t node_blk = 0;
        const auto store = [&] {
            if (node == root) return true;
            stamp_extent_block(ino, ino_raw, node);
            return write_block(node_blk, node);
        };
        for (; depth > 0; --depth) {
            if (rd_le16(node + ext2::kExtHdrEntries) == 0) return 0;
            uint32_t i = ext4_find_entry(node, lbn);
            bool changed = false;
            if (i == rd_le16(node + ext2::kExtHdrEntries)) {
                wr_le32(ext4_entry(node, i = 0) + ext2::kExtBlock, lbn);
                changed = true;
            }
            uint64_t child_blk = ext4_idx_leaf(ext4_entry(node, i));
            uint8_t* child = cbuf;
            if (child_blk == 0 || !map_read(child_blk, child) || !ext4_valid_node(child, depth - 1u, false)) return 0;
            if (depth <= full && ext4_is_full(child, lbn, phys)) {
                const uint32_t entries = rd_le16(child + ext2::kExtHdrEntries);
                const bool append = lbn > rd_le32(ext4_entry(child, entries - 1u) + ext2::kExtBlock);
                const uint32_t from = append ? entries - 1u : entries / 2u;
                const uint32_t first = rd_le32(ext4_entry(child, from) + ext2::kExtBlock);
                const uint64_t blk = ext4_move_entries(ino, ino_raw, child, from);
                if (blk == 0) return 0;
                stamp_extent_block(ino, ino_raw, child);
                if (!write_block(child_blk, child)) return 0;
                ext4_insert_entry(node, i + 1u, first);
                ext4_set_idx_leaf(ext4_entry(node, i + 1u), blk);
                changed = true;
                if (lbn >= first && !map_read(child_blk = blk, child)) return 0;
            }
            if (changed && !store()) return 0;
            uint8_t* tmp = nbuf; nbuf = cbuf; cbuf = tmp;
            node = nbuf;
            node_blk = child_blk;
        }
        const uint32_t entries = rd_le16(node + ext2::kExtHdrEntries);
        uint32_t at = ext4_find_entry(node, lbn);
        at = at == entries ? 0u : at + 1u;
        if (n > ext2::kExtInitMaxLen) n = ext2::kExtInitMaxLen;
        if (at < entries) {
            const uint32_t next = rd_le32(ext4_entry(node, at) + ext2::kExtBlock);
            if (n > next - lbn) n = next - lbn;
        }
        BlockRun replaced{0, 0};
        if (at > 0) {
            uint8_t* e = ext4_entry(node, at - 1u);
            const uint32_t off = lbn - rd_le32(e + ext2::kExtBlock), raw_len = rd_le16(e + ext2::kExtLen);
            const bool unwritten = raw_len > ext2::kExtInitMaxLen;
            const uint32_t len = unwritten ? raw_len - ext2::kExtInitMaxLen : raw_len;
            const uint64_t start = ext4_extent_start(e);
            if (off < len) {
                if (!unwritten) return 0;
                if (n > len - off) n = len - off;
                if (off + n < len) ext4_insert_extent(node, at, lbn + n, start + off + n, len - off - n, true);
                e = ext4_entry(node, at - 1u);
                if (off) {
                    wr_le16(e + ext2::kExtLen, static_cast<uint16_t>(off + ext2::kExtInitMaxLen));
                } else {
                    const uint32_t left = rd_le16(node + ext2::kExtHdrEntries) - at;
                    __builtin_memmove(e, e + ext2::kExtEntrySize, left * ext2::kExtEntrySize);
                    wr_le16(node + ext2::kExtHdrEntries, static_cast<uint16_t>(rd_le16(node + ext2::kExtHdrEntries) - 1u));
                    --at;
                }
                replaced = {start + off, n};
            }
        }
        uint8_t* prev = at > 0 ? ext4_entry(node, at - 1u) : nullptr;
        const uint32_t prev_raw = prev ? rd_le16(prev + ext2::kExtLen) : 0u;
        const bool prev_unwritten = prev_raw > ext2::kExtInitMaxLen;
        const uint32_t prev_len = prev_unwritten ? prev_raw - ext2::kExtInitMaxLen : prev_raw;
        if (prev && prev_unwritten == mark_unwritten && prev_len + n <= ext2::kExtInitMaxLen &&
            rd_le32(prev + ext2::kExtBlock) + prev_len == lbn &&
            ext4_extent_start(prev) + prev_len == phys) {
            wr_le16(prev + ext2::kExtLen, static_cast<uint16_t>(mark_unwritten ? prev_len + n + ext2::kExtInitMaxLen : prev_len + n));
        } else {
            ext4_insert_extent(node, at, lbn, phys, n, mark_unwritten);
        }
        if (!store()) return 0;
        if (replaced.n) {
            free_blocks(replaced.blk, replaced.n);
            add_inode_blocks(ino_raw, -static_cast<int64_t>(replaced.n));
        }
        return n;
    }

    // Unlinks what the tree below a node has from file block `keep` on. The caller writes the node.
    bool ext4_trim_node(uint32_t ino, const uint8_t ino_raw[128], uint8_t* node, uint32_t depth, uint32_t keep, uint64_t& released) {
        if (depth > 5u || !ext4_valid_node(node, depth, node == ino_raw + ext2::kInoBlock)) return false;
        uint32_t entries = rd_le16(node + ext2::kExtHdrEntries);
        static uint8_t child_bufs[5][4096];
        uint8_t* child_buf = depth ? child_bufs[depth - 1u] : nullptr;
        for (; entries > 0; --entries) {
            uint8_t* e = ext4_entry(node, entries - 1u);
            const uint32_t first = rd_le32(e + ext2::kExtBlock);
            if (depth) {
                const uint64_t blk = ext4_idx_leaf(e);
                if (blk == 0 || !map_read(blk, child_buf) ||
                    !ext4_trim_node(ino, ino_raw, child_buf, depth - 1u, keep, released)) return false;
                if (rd_le16(child_buf + ext2::kExtHdrEntries)) {
                    stamp_extent_block(ino, ino_raw, child_buf);
                    if (!write_block(blk, child_buf)) return false;
                    break;
                }
                release(blk, 1, released);
            } else {
                const uint32_t raw_len = rd_le16(e + ext2::kExtLen), mark = raw_len > ext2::kExtInitMaxLen ? ext2::kExtInitMaxLen : 0u;
                const uint32_t len = raw_len - mark, kept = keep > first ? keep - first : 0u;
                if (kept >= len) break;
                release(ext4_extent_start(e) + kept, len - kept, released);
                if (kept) {
                    wr_le16(e + ext2::kExtLen, static_cast<uint16_t>(kept + mark));
                    break;
                }
            }
        }
        wr_le16(node + ext2::kExtHdrEntries, static_cast<uint16_t>(entries));
        return true;
    }

    // Returns contiguous physical run starting at lbn (phys == 0 means hole; run_len >= 1).
    // A damaged mapping of metadata fails like an unreadable one.
    bool get_inode_extent(const uint8_t ino_raw[128], uint32_t lbn, uint64_t& phys, uint32_t& run_len) {
        if (!map_inode_extent(ino_raw, lbn, phys, run_len)) return false;
        if (phys != 0) run_len = file_blocks(phys, run_len);
        return run_len != 0;
    }
    bool map_inode_extent(const uint8_t ino_raw[128], uint32_t lbn, uint64_t& phys, uint32_t& run_len) {
        const uint8_t* blocks = ino_raw + ext2::kInoBlock;
        phys = 0;
        run_len = 1u;
        if (rd_le32(ino_raw + ext2::kInoFlags) & ext2::kExtentsFl) {
            return ext4_get_extent_node(blocks, lbn, 0, phys, run_len);
        }
        if (lbn < ext2::kIndBlock) {
            phys = rd_le32(blocks + lbn * 4);
            if (phys != 0) {
                while (lbn + run_len < ext2::kIndBlock && rd_le32(blocks + (lbn + run_len) * 4) == phys + run_len) ++run_len;
            } else {
                while (lbn + run_len < ext2::kIndBlock && rd_le32(blocks + (lbn + run_len) * 4) == 0) ++run_len;
            }
            return true;
        }
        const uint32_t ppb = block_size / 4;
        uint32_t rel = lbn - ext2::kIndBlock;
        uint32_t root = ext2::kIndBlock;
        uint32_t span = 1;
        while (rel >= span * ppb) {
            if (root == ext2::kTIndBlock) return false;
            rel -= span * ppb;
            span *= ppb;
            ++root;
        }
        uint64_t p = rd_le32(blocks + root * 4);
        const uint8_t* leaf_table = nullptr;
        uint32_t leaf_idx = 0;
        while (p && span) {
            const uint8_t* table = map_get(p);
            if (!table) return false;
            const uint32_t idx = rel / span;
            p = rd_le32(table + idx * 4);
            if (span == 1) {
                leaf_table = table;
                leaf_idx = idx;
            }
            rel %= span;
            span /= ppb;
        }
        phys = p;
        if (leaf_table) {
            if (phys != 0) {
                while (leaf_idx + run_len < ppb && rd_le32(leaf_table + (leaf_idx + run_len) * 4) == phys + run_len) ++run_len;
            } else {
                while (leaf_idx + run_len < ppb && rd_le32(leaf_table + (leaf_idx + run_len) * 4) == 0) ++run_len;
            }
        }
        return true;
    }

    // Success with phys == 0 means a hole. A failed metadata read must never look like one.
    bool get_inode_block(const uint8_t ino_raw[128], uint32_t lbn, uint64_t& phys) {
        uint32_t run = 0;
        return get_inode_extent(ino_raw, lbn, phys, run);
    }
    bool get_inode_block(const uint8_t ino_raw[128], uint32_t lbn, uint32_t& phys) {
        uint64_t p64 = 0;
        if (!get_inode_block(ino_raw, lbn, p64)) return false;
        if (p64 > UINT32_MAX) return false;
        phys = static_cast<uint32_t>(p64);
        return true;
    }

    // Reads an ext4 inline_data file/symlink (60 bytes in i_block + optional system.data inline xattr).
    int32_t read_inline_data(uint32_t ino, const uint8_t ino_raw[128], uint64_t offset, char* dst, size_t len) {
        const uint64_t fsize = size_of(ino_raw);
        if (offset >= fsize) return 0;
        size_t to_read = static_cast<size_t>(fsize - offset < len ? fsize - offset : len);
        uint8_t full_buf[256];
        size_t have = ext2::kFastSymlinkMax;
        __builtin_memcpy(full_buf, ino_raw + ext2::kInoBlock, ext2::kFastSymlinkMax);
        if (fsize > ext2::kFastSymlinkMax && ino != 0 && inode_size > ext2::kGoodOldInodeSize && inodes_per_group != 0) {
            const uint32_t g = (ino - 1u) / inodes_per_group;
            const uint32_t idx = (ino - 1u) % inodes_per_group;
            const uint32_t byte_off = idx * inode_size;
            const uint8_t* blk = g < num_groups ? cache_get(gd_inode_table(g) + byte_off / block_size) : nullptr;
            if (blk) {
                const uint8_t* full = blk + (byte_off % block_size);
                const uint16_t extra = rd_le16(full + ext2::kInoExtraIsize);
                const uint32_t xoff = ext2::kGoodOldInodeSize + extra;
                if (xoff + 4u <= inode_size && rd_le32(full + xoff) == ext2::kXattrMagic) {
                    const uint8_t* val_base = full + xoff + 4u;
                    const uint32_t val_lim = inode_size - (xoff + 4u);
                    uint32_t at = xoff + 4u;
                    while (at + ext2::kXattrEntName <= inode_size) {
                        const uint8_t* e = full + at;
                        if (rd_le32(e) == 0) break;
                        const uint8_t nlen = e[ext2::kXattrEntNameLen];
                        const uint8_t nidx = e[ext2::kXattrEntNameIdx];
                        const uint16_t voff = rd_le16(e + ext2::kXattrEntValOffs);
                        const uint32_t vsz = rd_le32(e + ext2::kXattrEntValSize);
                        const uint32_t esz = (ext2::kXattrEntName + nlen + 3u) & ~3u;
                        if (at + esz > inode_size) break;
                        if (nidx == ext2::kXattrIdxSystem && nlen == 4u &&
                            __builtin_memcmp(e + ext2::kXattrEntName, "data", 4) == 0 &&
                            voff <= val_lim && vsz <= val_lim - voff) {
                            const size_t copy_n = vsz < sizeof(full_buf) - have ? vsz : sizeof(full_buf) - have;
                            __builtin_memcpy(full_buf + have, val_base + voff, copy_n);
                            have += copy_n;
                            break;
                        }
                        at += esz;
                    }
                }
            }
        }
        if (offset >= have) return 0;
        if (offset + to_read > have) to_read = static_cast<size_t>(have - offset);
        __builtin_memcpy(dst, full_buf + offset, to_read);
        if (to_read < len) dst[to_read] = '\0';
        return static_cast<int32_t>(to_read);
    }

    int32_t read_file(const uint8_t ino_raw[128], uint64_t offset, char* dst, size_t len, uint64_t& next_off,
                      uint32_t client_shm_id = 0, uint32_t client_shm_off = 0, uint32_t ino = 0) {
        if (rd_le32(ino_raw + ext2::kInoFlags) & ext2::kInlineDataFl) {
            const int32_t n = read_inline_data(ino, ino_raw, offset, dst, len);
            if (n > 0) next_off = offset + static_cast<uint64_t>(n);
            return n;
        }
        const uint64_t fsize = size_of(ino_raw);
        if (offset >= fsize) return 0;
        const uint64_t max_bytes = static_cast<uint64_t>(0xFFFFFFFFu) * block_size;
        if (offset >= max_bytes) return 0;
        uint64_t avail = fsize - offset;
        size_t to_read = avail < len ? static_cast<size_t>(avail) : len;
        // Sequential reads also prefetch up to one run past the request.
        uint32_t end_lbn = to_read ? static_cast<uint32_t>((offset + to_read - 1u) / block_size) : 0u;
        if (offset == next_off && fsize > 0) {
            const uint64_t last64 = (fsize - 1u) / block_size;
            const uint32_t last_lbn = last64 > 0xFFFFFFFFu ? 0xFFFFFFFFu : static_cast<uint32_t>(last64);
            const uint32_t ra = kExt2RunBytes / block_size;
            const uint32_t ahead = (end_lbn <= last_lbn - (ra < last_lbn ? ra : last_lbn)) ? (end_lbn + ra) : last_lbn;
            end_lbn = ahead < last_lbn ? ahead : last_lbn;
        }
        const bool can_bulk = !g_use_mem_disk && run_buf && blk_cache.ready();
        const uint32_t max_bulk_blocks = kExt2RunBytes / block_size;
        constexpr uint32_t kBlkMaxDirectShm = 256u * 4096u; // matches blk-srv kMaxShmPages * kPageBytes
        constexpr size_t kMaxExtents = abi::kRingCapacity - 1u;

        size_t copied = 0;
        while (copied < to_read) {
            const uint64_t cur = offset + copied;
            const uint32_t lbn = static_cast<uint32_t>(cur / block_size);
            const uint32_t boff = static_cast<uint32_t>(cur % block_size);
            const size_t rem = to_read - copied;

            // Zero-copy direct DMA into caller's SHM pages (>= 1 whole uncached block) or
            // bounce-buffered bulk direct read (>= 2 whole uncached blocks) bypassing blk_cache churn.
            const uint32_t c_off = client_shm_off + static_cast<uint32_t>(copied);
            const bool can_zc = !g_use_mem_disk && blk_cache.ready() && client_shm_id != 0 &&
                                (c_off & 511u) == 0 && c_off < kBlkMaxDirectShm &&
                                (kBlkMaxDirectShm - c_off) >= block_size;
            const uint32_t min_bulk = can_zc ? 1u : 2u;
            if ((can_zc || can_bulk) && boff == 0 && rem >= block_size * min_bulk) {
                uint64_t p0 = 0;
                uint32_t ext_len = 0;
                if (!get_inode_extent(ino_raw, lbn, p0, ext_len)) return abi::kErrIo;
                if (p0 != 0 && only_on_disk(p0)) {
                    const uint32_t avail_whole = static_cast<uint32_t>(rem / block_size);
                    uint32_t cap_blocks = avail_whole < max_bulk_blocks ? avail_whole : max_bulk_blocks;
                    if (can_zc) {
                        const uint32_t shm_blocks = (kBlkMaxDirectShm - c_off) / block_size;
                        if (cap_blocks > shm_blocks) cap_blocks = shm_blocks;
                    }
                    usr::BlkBatchReq breqs[kMaxExtents]{};
                    size_t nruns = 0;
                    uint32_t total_blks = 0;
                    uint32_t scan_lbn = lbn;
                    uint64_t scan_phys = p0;
                    uint32_t scan_ext = ext_len;
                    const uint32_t base_off = can_zc ? c_off : 0u;
                    while (nruns < kMaxExtents && total_blks < cap_blocks) {
                        uint32_t lim = cap_blocks - total_blks;
                        if (scan_ext < lim) lim = scan_ext;
                        uint32_t run = 1u;
                        while (run < lim && only_on_disk(scan_phys + run)) ++run;
                        const uint32_t shm_off = base_off + total_blks * block_size;
                        breqs[nruns++] = usr::BlkBatchReq{
                            false, shm_off, disk_offset(scan_phys), run * block_size};
                        total_blks += run;
                        scan_lbn += run;
                        if (total_blks >= cap_blocks) break;
                        if (!get_inode_extent(ino_raw, scan_lbn, scan_phys, scan_ext) || scan_phys == 0 || !only_on_disk(scan_phys)) {
                            break;
                        }
                    }
                    if (total_blks >= min_bulk) {
                        const size_t bytes = static_cast<size_t>(total_blks) * block_size;
                        if (can_zc) {
                            if (g_blk.batch(client_shm_id, reinterpret_cast<const uint8_t*>(dst - client_shm_off), breqs, nruns)) {
                                copied += bytes;
                                continue;
                            }
                            for (size_t k = 0; k < nruns; ++k) breqs[k].shm_offset -= base_off;
                        }
                        if (total_blks >= 2u && run_buf) {
                            if (!g_blk.batch(run_shm_id, run_buf, breqs, nruns)) return abi::kErrIo;
                            __builtin_memcpy(dst + copied, run_buf, bytes);
                            copied += bytes;
                            continue;
                        }
                    }
                }
            }

            size_t chunk = block_size - boff;
            if (chunk > rem) chunk = rem;
            uint64_t phys = 0;
            uint32_t ext_len = 0;
            if (!get_inode_extent(ino_raw, lbn, phys, ext_len)) return abi::kErrIo;
            if (phys) {
                const uint8_t* block = cache_get_file(ino_raw, lbn, phys, end_lbn);
                if (!block) return abi::kErrIo;
                __builtin_memcpy(dst + copied, block + boff, chunk);
                copied += chunk;
            } else {
                // Fast zero-fill across multi-block holes in one memset!
                uint64_t hole_bytes = static_cast<uint64_t>(ext_len) * block_size - boff;
                size_t z = hole_bytes < rem ? static_cast<size_t>(hole_bytes) : rem;
                __builtin_memset(dst + copied, 0, z);
                copied += z;
            }
        }
        if (copied < len) dst[copied] = '\0';
        next_off = offset + copied;
        return static_cast<int32_t>(copied);
    }

    int32_t read_file(const uint8_t ino_raw[128], uint64_t offset, char* dst, size_t len, uint32_t& next_off,
                      uint32_t client_shm_id = 0, uint32_t client_shm_off = 0, uint32_t ino = 0) {
        uint64_t n64 = next_off;
        const int32_t r = read_file(ino_raw, offset, dst, len, n64, client_shm_id, client_shm_off, ino);
        next_off = static_cast<uint32_t>(n64);
        return r;
    }

    static bool has_extents(const uint8_t ino_raw[128]) {
        return (rd_le32(ino_raw + ext2::kInoFlags) & ext2::kExtentsFl) != 0 && rd_le16(ino_raw + ext2::kInoBlock) == ext2::kExtMagic;
    }

    // Maps some of n blocks, which are contiguous on the disk; returns how many, 0: failed.
    uint32_t set_inode_blocks(uint32_t ino, uint8_t ino_raw[128], uint32_t lbn, uint64_t blk, uint32_t n) {
        if (has_extents(ino_raw)) return ext4_set_blocks(ino, ino_raw, lbn, blk, n);
        return set_inode_block(ino, ino_raw, lbn, blk) ? 1u : 0u;
    }

    bool set_inode_block(uint32_t ino, uint8_t ino_raw[128], uint32_t lbn, uint64_t blk) {
        if (has_extents(ino_raw)) return ext4_set_blocks(ino, ino_raw, lbn, blk, 1) != 0;
        if (blk > UINT32_MAX) return false;
        const uint32_t blk32 = static_cast<uint32_t>(blk);
        if (lbn < 12) {
            wr_le32(ino_raw + ext2::kInoBlock + lbn * 4, blk32);
            return true;
        }
        const uint32_t ppb = block_size / 4;
        if (lbn < 12 + ppb) {
            uint32_t ind = rd_le32(ino_raw + ext2::kInoBlock + ext2::kIndBlock * 4);
            if (ind == 0) {
                const uint64_t nb = alloc_block();
                if (nb == 0 || nb > UINT32_MAX) { if (nb) free_block(nb); return false; }
                ind = static_cast<uint32_t>(nb);
                wr_le32(ino_raw + ext2::kInoBlock + ext2::kIndBlock * 4, ind);
                add_inode_blocks(ino_raw, 1);
            }
            uint8_t* ibuf = map_write(ind);
            if (!ibuf) return false;
            wr_le32(ibuf + (lbn - 12) * 4, blk32);
            return true;
        }
        const uint32_t rel = lbn - 12 - ppb;
        const uint32_t dind_cap = ppb * ppb;
        if (rel < dind_cap) {
            const uint32_t l1_idx = rel / ppb;
            const uint32_t l2_idx = rel % ppb;
            uint32_t dind = rd_le32(ino_raw + ext2::kInoBlock + ext2::kDIndBlock * 4);
            if (dind == 0) {
                const uint64_t nb = alloc_block();
                if (nb == 0 || nb > UINT32_MAX) { if (nb) free_block(nb); return false; }
                dind = static_cast<uint32_t>(nb);
                wr_le32(ino_raw + ext2::kInoBlock + ext2::kDIndBlock * 4, dind);
                add_inode_blocks(ino_raw, 1);
            }
            const uint8_t* d1ro = map_get(dind);
            if (!d1ro) return false;
            uint32_t l2_blk = rd_le32(d1ro + l1_idx * 4);
            if (l2_blk == 0) {
                const uint64_t nb = alloc_block();
                if (nb == 0 || nb > UINT32_MAX) { if (nb) free_block(nb); return false; }
                l2_blk = static_cast<uint32_t>(nb);
                uint8_t* d1buf = cache_acquire_for_write(dind, true);
                if (!d1buf) { free_block(nb); return false; }
                wr_le32(d1buf + l1_idx * 4, l2_blk);
                add_inode_blocks(ino_raw, 1);
            }
            uint8_t* d2buf = map_write(l2_blk);
            if (!d2buf) return false;
            wr_le32(d2buf + l2_idx * 4, blk32);
            return true;
        }
        const uint32_t rel3 = rel - dind_cap;
        const uint32_t t1_idx = rel3 / dind_cap;
        const uint32_t t2_idx = (rel3 / ppb) % ppb;
        const uint32_t t3_idx = rel3 % ppb;
        if (t1_idx >= ppb) return false;
        uint32_t tind = rd_le32(ino_raw + ext2::kInoBlock + ext2::kTIndBlock * 4);
        if (tind == 0) {
            const uint64_t nb = alloc_block();
            if (nb == 0 || nb > UINT32_MAX) { if (nb) free_block(nb); return false; }
            tind = static_cast<uint32_t>(nb);
            wr_le32(ino_raw + ext2::kInoBlock + ext2::kTIndBlock * 4, tind);
            add_inode_blocks(ino_raw, 1);
        }
        const uint8_t* t1ro = map_get(tind);
        if (!t1ro) return false;
        uint32_t t2_blk = rd_le32(t1ro + t1_idx * 4);
        if (t2_blk == 0) {
            const uint64_t nb = alloc_block();
            if (nb == 0 || nb > UINT32_MAX) { if (nb) free_block(nb); return false; }
            t2_blk = static_cast<uint32_t>(nb);
            uint8_t* t1buf = cache_acquire_for_write(tind, true);
            if (!t1buf) { free_block(nb); return false; }
            wr_le32(t1buf + t1_idx * 4, t2_blk);
            add_inode_blocks(ino_raw, 1);
        }
        const uint8_t* t2ro = map_get(t2_blk);
        if (!t2ro) return false;
        uint32_t t3_blk = rd_le32(t2ro + t2_idx * 4);
        if (t3_blk == 0) {
            const uint64_t nb = alloc_block();
            if (nb == 0 || nb > UINT32_MAX) { if (nb) free_block(nb); return false; }
            t3_blk = static_cast<uint32_t>(nb);
            uint8_t* t2buf = cache_acquire_for_write(t2_blk, true);
            if (!t2buf) { free_block(nb); return false; }
            wr_le32(t2buf + t2_idx * 4, t3_blk);
            add_inode_blocks(ino_raw, 1);
        }
        uint8_t* t3buf = map_write(t3_blk);
        if (!t3buf) return false;
        wr_le32(t3buf + t3_idx * 4, blk32);
        return true;
    }

    // Freed after the referencing tables and inode are written, so an I/O error cannot cross-link it.
    void release(uint64_t blk, uint32_t n, uint64_t& released) {
        released += n;
        if (!released_blocks.empty() && released_blocks.back().blk + released_blocks.back().n == blk) released_blocks.back().n += n;
        else if (!released_blocks.push(BlockRun{blk, n})) release_failed = true;
    }

    // Drop the suffix of an ext2 block tree, including empty indirect blocks.
    // Each recursion level owns a separate buffer on the single-threaded server.
    bool trim_tree(uint8_t* entry, unsigned depth, uint32_t keep, uint64_t& released) {
        const uint32_t blk = rd_le32(entry);
        if (blk == 0) return true;
        if (depth != 0) {
            static uint8_t buffers[3][4096];
            uint8_t* table = buffers[depth - 1];
            if (!map_read(blk, table)) return false;
            const uint32_t count = block_size / 4;
            const uint32_t span = depth == 1 ? 1 : (depth == 2 ? count : count * count);
            bool any = false;
            for (uint32_t i = 0; i < count; ++i) {
                uint8_t* child = table + i * 4;
                if (keep < span && !trim_tree(child, depth - 1, keep, released)) return false;
                if (rd_le32(child)) any = true;
                keep = keep > span ? keep - span : 0;
            }
            if (any) return write_block(blk, table);
        }
        release(blk, 1, released);
        wr_le32(entry, 0);
        return true;
    }

    // Frees the blocks of the last shrink once its inode is on disk; otherwise they stay allocated (leaked).
    void settle_released(bool inode_written) {
        if (inode_written && !release_failed)
            for (const BlockRun& r : released_blocks) free_blocks(r.blk, r.n);
        released_blocks.clear();
        release_failed = false;
    }

    static uint64_t size_of(const uint8_t raw[128]) {
        const bool file = (rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) == ext2::kSIfreg;
        return rd_le32(raw + ext2::kInoSize) | (file ? static_cast<uint64_t>(rd_le32(raw + ext2::kInoSizeHigh)) << 32 : 0u);
    }

    void set_size(uint8_t raw[128], uint64_t size) {
        wr_le32(raw + ext2::kInoSize, static_cast<uint32_t>(size));
        if ((rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) == ext2::kSIfreg) {
            wr_le32(raw + ext2::kInoSizeHigh, static_cast<uint32_t>(size >> 32));
            if (size > 0x7FFFFFFFULL && !(feature_ro_compat & ext2::kRoCompatLargeFile)) {
                feature_ro_compat |= ext2::kRoCompatLargeFile;
                wr_le32(sb_raw + ext2::kSbFeatureRoCompat, feature_ro_compat);
                sb_gd_dirty = true;
            }
        }
    }

    uint64_t inode_sectors(const uint8_t raw[128]) const {
        uint64_t b = rd_le32(raw + ext2::kInoBlocks);
        if (feature_ro_compat & ext2::kRoCompatHugeFile) {
            b |= static_cast<uint64_t>(rd_le16(raw + ext2::kInoBlocksHi)) << 32;
            if (rd_le32(raw + ext2::kInoFlags) & ext2::kHugeFileFl) b *= sec_per_blk;
        }
        return b;
    }

    void add_inode_blocks(uint8_t raw[128], int64_t delta_fs_blocks) const {
        const bool huge = (feature_ro_compat & ext2::kRoCompatHugeFile) != 0;
        const bool fs_units = huge && (rd_le32(raw + ext2::kInoFlags) & ext2::kHugeFileFl) != 0;
        const int64_t delta = fs_units ? delta_fs_blocks : (delta_fs_blocks * static_cast<int64_t>(sec_per_blk));
        uint64_t cur = rd_le32(raw + ext2::kInoBlocks);
        if (huge) cur |= static_cast<uint64_t>(rd_le16(raw + ext2::kInoBlocksHi)) << 32;
        uint64_t next = (delta < 0 && cur <= static_cast<uint64_t>(-delta)) ? 0u : static_cast<uint64_t>(static_cast<int64_t>(cur) + delta);
        wr_le32(raw + ext2::kInoBlocks, static_cast<uint32_t>(next));
        if (huge) wr_le16(raw + ext2::kInoBlocksHi, static_cast<uint16_t>((next >> 32) & 0xFFFFu));
    }

    // ino is only needed for a size other than 0.
    bool resize_inode(uint8_t raw[128], uint64_t size, uint32_t ino = 0) {
        settle_released(false);
        const uint64_t old_size = size_of(raw);
        if (size <= old_size) {
            const uint64_t keep64 = (size + block_size - 1) / block_size;
            if (keep64 > UINT32_MAX) return false;
            uint32_t keep = static_cast<uint32_t>(keep64);
            uint64_t released = 0;
            uint32_t span = 1;
            if (has_extents(raw)) {
                uint8_t* const root = raw + ext2::kInoBlock;
                if (!ext4_trim_node(ino, raw, root, rd_le16(root + ext2::kExtHdrDepth), keep, released)) return false;
                if (rd_le16(root + ext2::kExtHdrEntries) == 0) ext4_init_inode_extents(raw);
            } else for (unsigned i = 0; i < 15; ++i) {
                const unsigned depth = i < 12 ? 0 : i - 11;
                if (depth) span *= block_size / 4;
                if (keep < span && !trim_tree(raw + ext2::kInoBlock + 4 * i, depth, keep, released))
                    return false;
                keep = keep > span ? keep - span : 0;
            }
            add_inode_blocks(raw, -static_cast<int64_t>(released));
        }
        // Holes already read as zero. Clear the retained partial block as well.
        const uint64_t end = size < old_size ? size : old_size;
        if (end % block_size) {
            uint64_t phys = 0;
            if (!get_inode_block(raw, static_cast<uint32_t>(end / block_size), phys)) return false;
            if (phys) {
                uint8_t* tail = cache_acquire_for_write(phys, true, true);
                if (!tail) return false;
                __builtin_memset(tail + (end % block_size), 0, block_size - static_cast<uint32_t>(end % block_size));
            }
        }
        set_size(raw, size);
        return true;
    }

    void free_inode_blocks(uint8_t raw[128]) {
        resize_inode(raw, 0);
    }

    // Releases an external extended-attribute block (i_file_acl) if present on the inode.
    void release_inode_xattr(uint8_t raw[128]) {
        uint64_t acl_blk = rd_le32(raw + ext2::kInoFileAcl);
        if (feature_incompat & ext2::kIncompat64Bit) {
            acl_blk |= static_cast<uint64_t>(rd_le16(raw + ext2::kInoFileAclHi)) << 32;
        }
        if (acl_blk == 0 || acl_blk < first_data_block || acl_blk >= blocks_count) return;
        wr_le32(raw + ext2::kInoFileAcl, 0);
        wr_le16(raw + ext2::kInoFileAclHi, 0);
        uint8_t* xbuf = cache_acquire_for_write(acl_blk, true);
        if (!xbuf || rd_le32(xbuf + ext2::kXattrHdrMagic) != ext2::kXattrMagic) return;
        const uint32_t refs = rd_le32(xbuf + ext2::kXattrHdrRefcount);
        if (refs <= 1u) {
            uint64_t dummy = 0;
            release(acl_blk, 1, dummy);
        } else {
            wr_le32(xbuf + ext2::kXattrHdrRefcount, refs - 1u);
            stamp_xattr_block(acl_blk, xbuf);
        }
    }

    // Gives back an inode without links, with its blocks and any external xattr block.
    void release_inode(uint32_t ino, uint8_t raw[128]) {
        const uint16_t type = rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt;
        if (type == ext2::kSIfdir) dcache.invalidate_dir(ino);
        if (!(rd_le32(raw + ext2::kInoFlags) & ext2::kInlineDataFl) &&
            (type != ext2::kSIflnk || rd_le32(raw + ext2::kInoSize) > ext2::kFastSymlinkMax)) {
            free_inode_blocks(raw);
        }
        release_inode_xattr(raw);
        free_inode(ino, type == ext2::kSIfdir);
    }

    // Files that are open but have no name are in the list that starts in the super block and goes on in i_dtime.
    // The next mount releases them if their last close never came.
    bool orphan_add(uint32_t ino, uint8_t raw[128]) {
        wr_le16(raw + ext2::kInoLinksCount, 0);
        wr_le32(raw + ext2::kInoDtime, rd_le32(sb_raw + ext2::kSbLastOrphan));
        if (!write_inode(ino, raw)) return false;
        wr_le32(sb_raw + ext2::kSbLastOrphan, ino);
        return flush_super_and_gd();
    }

    void orphan_release(uint32_t ino) {
        uint8_t raw[128], before[128];
        if (!read_inode(ino, raw)) return;
        const uint32_t next = rd_le32(raw + ext2::kInoDtime);
        uint32_t at = rd_le32(sb_raw + ext2::kSbLastOrphan);
        if (at == ino) {
            wr_le32(sb_raw + ext2::kSbLastOrphan, next);
        } else {
            for (uint32_t n = 0; at != 0 && n < inodes_count; ++n) {
                if (!read_inode(at, before)) return;
                const uint32_t follows = rd_le32(before + ext2::kInoDtime);
                if (follows == ino) break;
                at = follows;
            }
            if (at == 0) return;
            wr_le32(before + ext2::kInoDtime, next);
            if (!write_inode(at, before)) return;
        }
        release_inode(ino, raw);
        flush_super_and_gd();
    }

    // Gives back an orphan without links. One with links stays a file: a truncation did not reach its end.
    void settle_orphan(uint32_t ino, uint8_t raw[128]) {
        if (rd_le16(raw + ext2::kInoLinksCount) == 0) return release_inode(ino, raw);
        const bool file = (rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) == ext2::kSIfreg;
        settle_released((!file || resize_inode(raw, size_of(raw), ino)) && write_inode(ino, raw));
    }

    void release_orphans() {
        uint8_t raw[128];
        while (const uint32_t ino = rd_le32(sb_raw + ext2::kSbLastOrphan)) {
            const bool ok = ino > 10 && read_inode(ino, raw) && rd_le16(raw + ext2::kInoMode) != 0;
            if (ok && rd_le16(raw + ext2::kInoLinksCount) == 0) {
                orphan_release(ino);
            } else {
                wr_le32(sb_raw + ext2::kSbLastOrphan, ok ? rd_le32(raw + ext2::kInoDtime) : 0);
                wr_le32(raw + ext2::kInoDtime, 0);
                if (ok) settle_orphan(ino, raw);
                flush_super_and_gd();
            }
            journal.end_op();
        }
        if ((feature_ro_compat & ext2::kRoCompatOrphanPresent) && !release_orphan_file()) read_only = "its orphan file is damaged";
    }

    // Linux keeps open files without a name, and those it truncates, in blocks of inode numbers of a file.
    bool release_orphan_file() {
        const uint32_t file = rd_le32(sb_raw + ext2::kSbOrphanFileInum), last = block_size - ext2::kOrphanTail;
        uint8_t file_raw[128], raw[128];
        if (!read_inode(file, file_raw)) return false;
        const uint32_t blocks = rd_le32(file_raw + ext2::kInoSize) / block_size;
        for (uint32_t lbn = 0; lbn < blocks; ++lbn) {
            uint64_t phys = 0;
            if (!get_inode_block(file_raw, lbn, phys) || phys == 0) return false;
            const uint8_t* ro = cache_get(phys);
            if (!ro) return false;
            const uint32_t where[2] = {abi::cpu_to_le32(static_cast<uint32_t>(phys)),
                                       abi::cpu_to_le32(static_cast<uint32_t>(phys >> 32))};
            const auto csum = [&](const uint8_t* blk) {
                return usr::crc32c(usr::crc32c(inode_csum_seed(file, file_raw), where, sizeof(where)), blk, last);
            };
            if (rd_le32(ro + last) != ext2::kOrphanMagic) return false;
            if (has_metadata_csum && rd_le32(ro + last + 4u) != csum(ro)) return false;
            bool any = false;
            for (uint32_t at = 0; at < last; at += 4u) {
                if (rd_le32(ro + at) != 0) { any = true; break; }
            }
            if (!any) continue;
            uint8_t block[4096];
            __builtin_memcpy(block, ro, block_size);
            for (uint32_t at = 0; at < last; at += 4u) {
                const uint32_t ino = rd_le32(block + at);
                if (ino == 0) continue;
                if (ino > 10 && read_inode(ino, raw) && rd_le16(raw + ext2::kInoMode) != 0) settle_orphan(ino, raw);
                wr_le32(block + at, 0);
                journal.end_op();
            }
            if (has_metadata_csum) wr_le32(block + last + 4u, csum(block));
            if (!write_block(phys, block)) return false;
        }
        feature_ro_compat &= ~ext2::kRoCompatOrphanPresent;
        wr_le32(sb_raw + ext2::kSbFeatureRoCompat, feature_ro_compat);
        return flush_super_and_gd();
    }

    // Whether a request may change the volume. The first one replays the journal and clears the orphans, as a mount alone writes nothing.
    bool begin_write() {
        if (read_only || !journal.start()) return false;
        if (!orphans_released) orphans_released = true, release_orphans();
        return !read_only;
    }

    // Why a volume may only be read, by the rules for feature flags and the state; nullptr: it may be written.
    static const char* why_read_only(const uint8_t* sb) {
        const bool rev1 = rd_le32(sb + ext2::kSbRevLevel) >= ext2::kDynamicRev;
        const uint32_t ro = rev1 ? rd_le32(sb + ext2::kSbFeatureRoCompat) : 0u, state = rd_le16(sb + ext2::kSbState);
        const uint32_t incompat = rev1 ? rd_le32(sb + ext2::kSbFeatureIncompat) : 0u;
        constexpr uint32_t kKept = ext2::kRoCompatSparseSuper | ext2::kRoCompatLargeFile | ext2::kRoCompatHugeFile | ext2::kRoCompatGdtCsum |
                                   ext2::kRoCompatDirNlink | ext2::kRoCompatExtraIsize | ext2::kRoCompatMetadataCsum | ext2::kRoCompatOrphanPresent;
        if (incompat & ext2::kIncompatInlineData) return "it uses inline_data, which is read-only";
        if (ro & ~kKept) return "it has features that writes would break, such as checksums";
        if (!(state & ext2::kStateValid) || (state & ext2::kStateError)) return "it was not unmounted cleanly";
        return nullptr;
    }

    static bool readable(const uint8_t* sb) {
        constexpr uint32_t kKnown = ext2::kIncompatFiletype | ext2::kIncompatRecover | ext2::kIncompatMetaBg | ext2::kIncompatExtents |
                                    ext2::kIncompat64Bit | ext2::kIncompatFlexBg | ext2::kIncompatCsumSeed | ext2::kIncompatInlineData;
        if (rd_le16(sb + ext2::kSbMagic) != ext2::kMagic) return false;
        if (rd_le32(sb + ext2::kSbRevLevel) < ext2::kDynamicRev) return true;
        const uint32_t incompat = rd_le32(sb + ext2::kSbFeatureIncompat);
        return !(incompat & ~kKnown);
    }

    // An inode as a path walk sees it
    struct Node {
        uint32_t ino = 0;
        uint8_t raw[128]{};
        uint16_t type() const { return rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt; }
    };
    const char* at = "/"; // mount point

    Node root() {
        Node n;
        if (read_inode(ext2::kRootIno, n.raw)) n.ino = ext2::kRootIno;
        return n;
    }
    const char* mount_point() const { return at; }
    static bool same(const Node& a, const Node& b) { return a.ino == b.ino; }
    static bool is_dir(const Node& n) { return n.type() == ext2::kSIfdir; }
    static bool is_link(const Node& n) { return n.type() == ext2::kSIflnk; }

    static usr::Owner owner(const uint8_t raw[128]) {
        return {rd_le16(raw + ext2::kInoUid) | static_cast<uint32_t>(rd_le16(raw + ext2::kInoUidHigh)) << 16,
                rd_le16(raw + ext2::kInoGid) | static_cast<uint32_t>(rd_le16(raw + ext2::kInoGidHigh)) << 16,
                static_cast<uint16_t>(rd_le16(raw + ext2::kInoMode) & 07777u)};
    }
    static usr::Owner owner(const Node& n) { return owner(n.raw); }

    // Keeps the type.
    static void set_owner(uint8_t raw[128], const usr::Owner& f) {
        wr_le16(raw + ext2::kInoMode, static_cast<uint16_t>((rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) | f.mode));
        wr_le16(raw + ext2::kInoUid, static_cast<uint16_t>(f.uid));
        wr_le16(raw + ext2::kInoUidHigh, static_cast<uint16_t>(f.uid >> 16));
        wr_le16(raw + ext2::kInoGid, static_cast<uint16_t>(f.gid));
        wr_le16(raw + ext2::kInoGidHigh, static_cast<uint16_t>(f.gid >> 16));
    }

    int32_t lookup(const Node& dir, const char* name, size_t len, Node& out) {
        bool complete = true;
        out.ino = dir_lookup(dir.ino, name, len, &complete);
        if (out.ino != 0) return read_inode(out.ino, out.raw) ? abi::kErrOk : abi::kErrIo;
        return complete ? abi::kErrNoEnt : abi::kErrIo; // only a complete search authorizes a new entry
    }

    bool read_link(const Node& n, usr::Vec<char>& out) {
        return out.resize(rd_le32(n.raw + ext2::kInoSize)) && !out.empty() &&
               read_link(n.raw, out.data(), static_cast<uint32_t>(out.size()), n.ino) == static_cast<int32_t>(out.size());
    }

    // --- ext4 HTree (EXT4_INDEX_FL) directory index helpers ---

    struct DxFrame {
        uint32_t lbn;
        uint64_t phys;
        uint32_t entries_off;
        uint16_t idx;
        uint16_t count;
        uint16_t limit;
    };

    uint32_t dir_leaf_limit() const { return has_metadata_csum ? (block_size - 12u) : block_size; }

    // Probes HTree from dx_root down to the first leaf block that may contain `major_hash`.
    // Returns false if the HTree is invalid or uses an unsupported hash version (caller falls back to linear scan).
    bool dx_probe(const uint8_t dir_raw[128], const char* name, size_t nlen, uint8_t& hash_ver,
                  uint32_t& major_hash, DxFrame frames[3], uint32_t& depth_out, uint32_t& leaf_lbn_out) {
        uint64_t root_phys = 0;
        if (!get_inode_block(dir_raw, 0, root_phys) || root_phys == 0) return false;
        const uint8_t* blk = cache_get(root_phys);
        if (!blk) return false;
        const uint32_t info_off = ext2::kDxRootInfoOff;
        if (blk[info_off + 5u] != ext2::kDxRootInfoLen) return false;
        hash_ver = blk[info_off + 4u];
        if (!ext2::dx_hash_supported(hash_ver)) return false;
        const uint8_t levels = blk[info_off + 6u];
        if (levels > 2u) return false;
        major_hash = ext2::dx_hash(hash_ver, hash_seed, name, nlen).major;

        uint32_t cur_lbn = 0;
        uint64_t cur_phys = root_phys;
        const uint32_t tail = has_metadata_csum ? ext2::kDxTailSize : 0u;
        for (uint32_t lv = 0; lv <= levels; ++lv) {
            const uint32_t ent_off = (lv == 0) ? ext2::kDxRootEntriesOff : ext2::kDxNodeEntriesOff;
            const uint32_t max_entries = (block_size - ent_off - tail) / ext2::kDxEntrySize;
            const uint16_t limit = rd_le16(blk + ent_off);
            const uint16_t count = rd_le16(blk + ent_off + 2u);
            if (count == 0 || count > limit || limit > max_entries) return false;

            // Binary search entries[1..count-1]: last entry with hash <= major_hash.
            uint32_t lo = 1u, hi = count;
            while (lo < hi) {
                const uint32_t mid = lo + (hi - lo) / 2u;
                const uint32_t eh = rd_le32(blk + ent_off + mid * ext2::kDxEntrySize);
                if (eh > major_hash) hi = mid;
                else lo = mid + 1u;
            }
            const uint16_t at = static_cast<uint16_t>(lo - 1u);
            const uint32_t next_lbn = rd_le32(blk + ent_off + at * ext2::kDxEntrySize + 4u) & 0x00FFFFFFu;
            frames[lv] = DxFrame{cur_lbn, cur_phys, ent_off, at, count, limit};
            if (lv == levels) {
                depth_out = levels;
                leaf_lbn_out = next_lbn;
                return true;
            }
            cur_lbn = next_lbn;
            if (!get_inode_block(dir_raw, cur_lbn, cur_phys) || cur_phys == 0) return false;
            blk = cache_get(cur_phys);
            if (!blk) return false;
        }
        return false;
    }

    // Advances HTree cursor to the next leaf block if hash collisions continue across leaf boundaries.
    // Returns 1 if another leaf should be checked, 0 if done, -1 on I/O error.
    int dx_next_leaf(const uint8_t dir_raw[128], uint32_t major_hash, DxFrame frames[3], uint32_t depth, uint32_t& leaf_lbn_out) {
        int lv = static_cast<int>(depth);
        while (lv >= 0 && frames[lv].idx + 1u >= frames[lv].count) --lv;
        if (lv < 0) return 0;
        const uint8_t* blk = cache_get(frames[lv].phys);
        if (!blk) return -1;
        const uint16_t next_idx = static_cast<uint16_t>(frames[lv].idx + 1u);
        const uint32_t next_hash = rd_le32(blk + frames[lv].entries_off + next_idx * ext2::kDxEntrySize);
        if ((next_hash & 1u) == 0u && (next_hash & ~1u) > major_hash) return 0;
        if ((next_hash & ~1u) > major_hash) return 0;
        frames[lv].idx = next_idx;
        uint32_t child_lbn = rd_le32(blk + frames[lv].entries_off + next_idx * ext2::kDxEntrySize + 4u) & 0x00FFFFFFu;
        for (uint32_t d = static_cast<uint32_t>(lv) + 1u; d <= depth; ++d) {
            uint64_t cphys = 0;
            if (!get_inode_block(dir_raw, child_lbn, cphys) || cphys == 0) return -1;
            const uint8_t* cblk = cache_get(cphys);
            if (!cblk) return -1;
            const uint16_t max_entries = static_cast<uint16_t>((block_size - ext2::kDxNodeEntriesOff) / ext2::kDxEntrySize);
            const uint16_t limit = rd_le16(cblk + ext2::kDxNodeEntriesOff);
            const uint16_t count = rd_le16(cblk + ext2::kDxNodeEntriesOff + 2u);
            if (count == 0 || count > limit || limit > max_entries) return -1;
            frames[d] = DxFrame{child_lbn, cphys, ext2::kDxNodeEntriesOff, 0u, count, limit};
            child_lbn = rd_le32(cblk + ext2::kDxNodeEntriesOff + 4u) & 0x00FFFFFFu;
        }
        leaf_lbn_out = child_lbn;
        return 1;
    }

    // Scans a single directory block in-place (zero copy) for name; returns inode or 0.
    uint32_t scan_dir_block(const uint8_t* blk, const char* name, size_t nlen, bool* block_valid = nullptr) const {
        uint32_t off = 0;
        while (off + ext2::kDeName <= block_size) {
            const uint32_t e_ino = rd_le32(blk + off);
            const uint16_t rec_len = rd_le16(blk + off + ext2::kDeRecLen);
            const uint8_t e_nlen = blk[off + ext2::kDeNameLen];
            if (rec_len < 8u + e_nlen || off + rec_len > block_size) break;
            if (e_ino != 0 && e_nlen == nlen && __builtin_memcmp(blk + off + ext2::kDeName, name, nlen) == 0) {
                return e_ino;
            }
            off += rec_len;
        }
        if (block_valid && off != block_size) *block_valid = false;
        return 0;
    }

    uint32_t dir_lookup(uint32_t dir_ino, const char* name, size_t nlen, bool* complete = nullptr) {
        uint32_t cached = 0;
        const auto hit = dcache.lookup(dir_ino, name, nlen, cached);
        if (hit == ext2::DentryCache::Hit::kFound) return cached;
        if (hit == ext2::DentryCache::Hit::kNoEnt) return 0;

        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw)) {
            if (complete) *complete = false;
            return 0;
        }
        if ((rd_le16(ino_raw + ext2::kInoMode) & ext2::kSIfmt) != ext2::kSIfdir) return 0;

        const bool is_dot = (nlen == 1 && name[0] == '.') || (nlen == 2 && name[0] == '.' && name[1] == '.');
        if (!is_dot && (rd_le32(ino_raw + ext2::kInoFlags) & ext2::kIndexFl) != 0) {
            uint8_t hash_ver = 0;
            uint32_t major = 0, depth = 0, leaf_lbn = 0;
            DxFrame frames[3]{};
            if (dx_probe(ino_raw, name, nlen, hash_ver, major, frames, depth, leaf_lbn)) {
                bool ok = true;
                for (uint32_t guard = 0; guard < 1024u; ++guard) {
                    uint64_t leaf_phys = 0;
                    if (!get_inode_block(ino_raw, leaf_lbn, leaf_phys) || leaf_phys == 0) { ok = false; break; }
                    const uint8_t* blk = cache_get(leaf_phys);
                    if (!blk) { ok = false; break; }
                    const uint32_t found = scan_dir_block(blk, name, nlen, &ok);
                    if (found != 0) {
                        dcache.put(dir_ino, name, nlen, found);
                        return found;
                    }
                    const int more = dx_next_leaf(ino_raw, major, frames, depth, leaf_lbn);
                    if (more < 0) { ok = false; break; }
                    if (more == 0) break;
                }
                if (ok) {
                    dcache.put(dir_ino, name, nlen, 0);
                    return 0;
                }
                if (complete) *complete = false;
                return 0;
            }
        }

        const uint32_t dsize = rd_le32(ino_raw + ext2::kInoSize);
        const uint32_t nblks = (dsize + block_size - 1) / block_size;
        bool ok = true;
        for (uint32_t b = 0; b < nblks; ++b) {
            uint64_t phys = 0;
            if (!get_inode_block(ino_raw, b, phys) || phys == 0) {
                ok = false;
                continue;
            }
            const uint8_t* blk = cache_get(phys);
            if (!blk) {
                ok = false;
                continue;
            }
            const uint32_t found = scan_dir_block(blk, name, nlen, &ok);
            if (found != 0) {
                dcache.put(dir_ino, name, nlen, found);
                return found;
            }
        }
        if (!ok) {
            if (complete) *complete = false;
        } else {
            dcache.put(dir_ino, name, nlen, 0);
        }
        return 0;
    }

    // Before a fallback change: makes a directory with an index a plain one.
    bool dir_drop_index(uint32_t dir_ino, uint8_t dir_raw[128]) {
        const uint32_t flags = rd_le32(dir_raw + ext2::kInoFlags);
        if (!(flags & ext2::kIndexFl)) return true;
        const uint32_t nblks = has_metadata_csum ? rd_le32(dir_raw + ext2::kInoSize) / block_size : 0u;
        for (uint32_t b = 0; b < nblks; ++b) {
            uint64_t phys = 0;
            if (!get_inode_block(dir_raw, b, phys)) return false;
            const uint8_t* block = phys ? cache_get(phys) : nullptr;
            if (!block) return false;
            uint32_t off = 0, rec_len = 0;
            for (; off < block_size; off += rec_len) {
                rec_len = rd_le16(block + off + ext2::kDeRecLen);
                if (rec_len < 8u || rec_len > block_size - off) return false;
                if (off + rec_len == block_size) break;
            }
            const uint32_t used = rd_le32(block + off) ? ext2::dirent_rec_len(block[off + ext2::kDeNameLen]) : 8u;
            if (rec_len < used + 12u) continue;
            uint8_t* changed = cache_acquire_for_write(phys, true);
            if (!changed) return false;
            wr_le16(changed + off + ext2::kDeRecLen, static_cast<uint16_t>(rec_len - 12u));
            stamp_dir_block(dir_ino, dir_raw, changed);
        }
        wr_le32(dir_raw + ext2::kInoFlags, flags & ~ext2::kIndexFl);
        return write_inode(dir_ino, dir_raw);
    }

    // Tries to insert a directory entry into an existing block in-place (zero copy).
    bool dir_block_try_insert(uint32_t dir_ino, const uint8_t dir_raw[128], uint64_t phys,
                              uint32_t child_ino, const char* name, size_t nlen, uint8_t ftype) {
        const uint8_t* ro = cache_get(phys);
        if (!ro) return false;
        const uint32_t need = ext2::dirent_rec_len(static_cast<uint32_t>(nlen));
        const uint32_t dir_lim = dir_leaf_limit();
        uint32_t off = 0;
        while (off + ext2::kDeName <= dir_lim) {
            const uint32_t e_ino = rd_le32(ro + off);
            const uint16_t rec_len = rd_le16(ro + off + ext2::kDeRecLen);
            const uint8_t e_nlen = ro[off + ext2::kDeNameLen];
            if (rec_len < 8 || off + rec_len > block_size) break;
            if (e_ino == 0 && rec_len == 12u && e_nlen == 0 && ro[off + ext2::kDeFileType] == ext2::kFtDirCsum) break;
            const uint32_t actual = (e_ino == 0) ? 0u : ext2::dirent_rec_len(e_nlen);
            if (e_ino == 0 && rec_len >= need) {
                uint8_t* dbuf = cache_acquire_for_write(phys, true);
                if (!dbuf) return false;
                wr_le32(dbuf + off, child_ino);
                dbuf[off + ext2::kDeNameLen] = static_cast<uint8_t>(nlen);
                dbuf[off + ext2::kDeFileType] = ftype;
                __builtin_memcpy(dbuf + off + ext2::kDeName, name, nlen);
                stamp_dir_block(dir_ino, dir_raw, dbuf);
                return true;
            }
            if (e_ino != 0 && rec_len >= actual + need) {
                uint8_t* dbuf = cache_acquire_for_write(phys, true);
                if (!dbuf) return false;
                const uint16_t rem = static_cast<uint16_t>(rec_len - actual);
                wr_le16(dbuf + off + ext2::kDeRecLen, static_cast<uint16_t>(actual));
                const uint32_t noff = off + actual;
                wr_le32(dbuf + noff, child_ino);
                wr_le16(dbuf + noff + ext2::kDeRecLen, rem);
                dbuf[noff + ext2::kDeNameLen] = static_cast<uint8_t>(nlen);
                dbuf[noff + ext2::kDeFileType] = ftype;
                __builtin_memcpy(dbuf + noff + ext2::kDeName, name, nlen);
                stamp_dir_block(dir_ino, dir_raw, dbuf);
                return true;
            }
            off += rec_len;
        }
        return false;
    }

    // Inserts {hash, block} into an HTree index block (dx_root or dx_node) at position `at` (1..count).
    bool dx_insert_index_entry(uint32_t dir_ino, const uint8_t dir_raw[128], const DxFrame& f,
                               uint16_t at, uint32_t hash, uint32_t new_lbn, bool is_root) {
        if (f.count >= f.limit || at == 0 || at > f.count) return false;
        uint8_t* blk = cache_acquire_for_write(f.phys, true);
        if (!blk) return false;
        const uint32_t ent_off = f.entries_off;
        uint8_t* dst = blk + ent_off + static_cast<uint32_t>(at) * ext2::kDxEntrySize;
        if (at < f.count) {
            __builtin_memmove(dst + ext2::kDxEntrySize, dst, static_cast<size_t>(f.count - at) * ext2::kDxEntrySize);
        }
        wr_le32(dst, hash);
        wr_le32(dst + 4u, new_lbn);
        wr_le16(blk + ent_off + 2u, static_cast<uint16_t>(f.count + 1u));
        stamp_dx_block(dir_ino, dir_raw, blk, is_root);
        return true;
    }

    // Converts a full 1-block plain directory into an HTree-indexed directory (block 0 = dx_root, block 1 = leaf).
    bool dx_convert_to_htree(uint32_t dir_ino, uint8_t dir_raw[128]) {
        if (!(feature_compat & ext2::kCompatDirIndex)) return false;
        const uint32_t dsize = rd_le32(dir_raw + ext2::kInoSize);
        if (dsize != block_size) return false;
        uint64_t b0_phys = 0;
        if (!get_inode_block(dir_raw, 0, b0_phys) || b0_phys == 0) return false;
        const uint8_t* ro = cache_get(b0_phys);
        if (!ro) return false;
        // Verify '.' and '..' are at offsets 0 and 12.
        if (rd_le32(ro) != dir_ino || rd_le16(ro + 4u) != 12u || ro[6u] != 1u || ro[8u] != '.') return false;
        const uint32_t dotdot_ino = rd_le32(ro + 12u);
        const uint16_t dotdot_rec = rd_le16(ro + 16u);
        if (dotdot_ino == 0 || dotdot_rec < 12u || ro[18u] != 2u || ro[20u] != '.' || ro[21u] != '.') return false;

        uint8_t old_b0[4096];
        __builtin_memcpy(old_b0, ro, block_size);

        const uint64_t leaf_phys = alloc_block(b0_phys + 1u);
        if (leaf_phys == 0) return false;
        if (!set_inode_block(dir_ino, dir_raw, 1u, leaf_phys)) { free_block(leaf_phys); return false; }

        // Pack all entries after '..' into block 1.
        uint8_t* leaf = cache_acquire_for_write(leaf_phys, false);
        if (!leaf) return false;
        __builtin_memset(leaf, 0, block_size);
        const uint32_t dir_lim = dir_leaf_limit();
        uint32_t src_off = 12u + dotdot_rec;
        uint32_t dst_off = 0, last_off = 0;
        while (src_off + ext2::kDeName <= dir_lim) {
            const uint32_t eino = rd_le32(old_b0 + src_off);
            const uint16_t rlen = rd_le16(old_b0 + src_off + ext2::kDeRecLen);
            const uint8_t nlen = old_b0[src_off + ext2::kDeNameLen];
            if (rlen < 8u || src_off + rlen > block_size) break;
            if (eino == 0 && rlen == 12u && nlen == 0 && old_b0[src_off + ext2::kDeFileType] == ext2::kFtDirCsum) break;
            if (eino != 0 && nlen > 0) {
                const uint32_t actual = ext2::dirent_rec_len(nlen);
                if (dst_off + actual > dir_lim) break;
                last_off = dst_off;
                wr_le32(leaf + dst_off, eino);
                wr_le16(leaf + dst_off + ext2::kDeRecLen, static_cast<uint16_t>(actual));
                leaf[dst_off + ext2::kDeNameLen] = nlen;
                leaf[dst_off + ext2::kDeFileType] = old_b0[src_off + ext2::kDeFileType];
                __builtin_memcpy(leaf + dst_off + ext2::kDeName, old_b0 + src_off + ext2::kDeName, nlen);
                dst_off += actual;
            }
            src_off += rlen;
        }
        if (dst_off == 0) {
            wr_le32(leaf, 0u);
            wr_le16(leaf + ext2::kDeRecLen, static_cast<uint16_t>(dir_lim));
        } else {
            wr_le16(leaf + last_off + ext2::kDeRecLen, static_cast<uint16_t>(dir_lim - last_off));
        }
        stamp_dir_block(dir_ino, dir_raw, leaf);

        // Turn block 0 into dx_root pointing to leaf block 1.
        uint8_t* root = cache_acquire_for_write(b0_phys, false);
        if (!root) return false;
        __builtin_memset(root, 0, block_size);
        wr_le32(root + 0u, dir_ino);
        wr_le16(root + 4u, 12u);
        root[6u] = 1u; root[7u] = ext2::kFtDir; root[8u] = '.';
        wr_le32(root + 12u, dotdot_ino);
        wr_le16(root + 16u, static_cast<uint16_t>(block_size - 12u));
        root[18u] = 2u; root[19u] = ext2::kFtDir; root[20u] = '.'; root[21u] = '.';
        const uint8_t hv = ext2::dx_hash_supported(def_hash_version) ? def_hash_version : ext2::kDxHashHalfMd4;
        root[ext2::kDxRootInfoOff + 4u] = hv;
        root[ext2::kDxRootInfoOff + 5u] = ext2::kDxRootInfoLen;
        root[ext2::kDxRootInfoOff + 6u] = 0u; // indirect_levels = 0
        const uint32_t tail = has_metadata_csum ? ext2::kDxTailSize : 0u;
        const uint16_t limit = static_cast<uint16_t>((block_size - ext2::kDxRootEntriesOff - tail) / ext2::kDxEntrySize);
        wr_le16(root + ext2::kDxRootEntriesOff, limit);
        wr_le16(root + ext2::kDxRootEntriesOff + 2u, 1u); // count = 1
        wr_le32(root + ext2::kDxRootEntriesOff + 4u, 1u); // block 1
        stamp_dx_block(dir_ino, dir_raw, root, true);

        wr_le32(dir_raw + ext2::kInoFlags, rd_le32(dir_raw + ext2::kInoFlags) | ext2::kIndexFl);
        wr_le32(dir_raw + ext2::kInoSize, block_size * 2u);
        add_inode_blocks(dir_raw, 1);
        return write_inode(dir_ino, dir_raw);
    }

    // Splits a full HTree leaf (growing or splitting internal dx_nodes as needed) and inserts the new entry.
    // Returns 1 = inserted, 0 = tree full (caller should drop index), -1 = error.
    int dx_split_and_insert(uint32_t dir_ino, uint8_t dir_raw[128], uint8_t hash_ver,
                            uint32_t child_ino, const char* name, size_t nlen, uint8_t ftype,
                            DxFrame frames[3], uint32_t depth, uint32_t leaf_lbn) {
        const uint32_t tail = has_metadata_csum ? ext2::kDxTailSize : 0u;
        uint32_t dsize = rd_le32(dir_raw + ext2::kInoSize);
        uint32_t nblks = (dsize + block_size - 1u) / block_size;

        // Ensure parent index frame frames[depth] has room for +1 entry.
        if (frames[depth].count >= frames[depth].limit) {
            if (depth == 0) {
                // Grow tree depth 0 -> 1: move dx_root entries to a new dx_node block.
                const uint64_t node_phys = alloc_block(frames[0].phys + 1u);
                if (node_phys == 0) return -1;
                const uint32_t node_lbn = nblks;
                if (!set_inode_block(dir_ino, dir_raw, node_lbn, node_phys)) { free_block(node_phys); return -1; }
                const uint8_t* root_ro = cache_get(frames[0].phys);
                if (!root_ro) return -1;
                uint8_t root_copy[4096];
                __builtin_memcpy(root_copy, root_ro, block_size);

                uint8_t* nblk = cache_acquire_for_write(node_phys, false);
                if (!nblk) return -1;
                __builtin_memset(nblk, 0, block_size);
                wr_le16(nblk + ext2::kDeRecLen, static_cast<uint16_t>(block_size));
                const uint16_t nlimit = static_cast<uint16_t>((block_size - ext2::kDxNodeEntriesOff - tail) / ext2::kDxEntrySize);
                const uint16_t cnt = frames[0].count;
                __builtin_memcpy(nblk + ext2::kDxNodeEntriesOff, root_copy + ext2::kDxRootEntriesOff,
                                 static_cast<size_t>(cnt) * ext2::kDxEntrySize);
                wr_le16(nblk + ext2::kDxNodeEntriesOff, nlimit);
                wr_le16(nblk + ext2::kDxNodeEntriesOff + 2u, cnt);
                stamp_dx_block(dir_ino, dir_raw, nblk, false);

                uint8_t* rblk = cache_acquire_for_write(frames[0].phys, true);
                if (!rblk) return -1;
                rblk[ext2::kDxRootInfoOff + 6u] = 1u; // indirect_levels = 1
                wr_le16(rblk + ext2::kDxRootEntriesOff + 2u, 1u);
                wr_le32(rblk + ext2::kDxRootEntriesOff + 4u, node_lbn);
                stamp_dx_block(dir_ino, dir_raw, rblk, true);

                dsize += block_size;
                ++nblks;
                wr_le32(dir_raw + ext2::kInoSize, dsize);
                add_inode_blocks(dir_raw, 1);
                if (!write_inode(dir_ino, dir_raw)) return -1;

                uint32_t major = 0;
                if (!dx_probe(dir_raw, name, nlen, hash_ver, major, frames, depth, leaf_lbn)) return -1;
            } else {
                // Split full dx_node at frames[depth] into two dx_nodes if its parent has room.
                const uint32_t parent_lv = depth - 1u;
                if (frames[parent_lv].count >= frames[parent_lv].limit) {
                    if (depth >= 2u) return 0; // max HTree depth full -> fallback
                    // Grow depth 1 -> 2 when dx_root is also full.
                    const uint64_t node_phys = alloc_block(frames[0].phys + 1u);
                    if (node_phys == 0) return -1;
                    const uint32_t node_lbn = nblks;
                    if (!set_inode_block(dir_ino, dir_raw, node_lbn, node_phys)) { free_block(node_phys); return -1; }
                    const uint8_t* root_ro = cache_get(frames[0].phys);
                    if (!root_ro) return -1;
                    uint8_t root_copy[4096];
                    __builtin_memcpy(root_copy, root_ro, block_size);

                    uint8_t* nblk = cache_acquire_for_write(node_phys, false);
                    if (!nblk) return -1;
                    __builtin_memset(nblk, 0, block_size);
                    wr_le16(nblk + ext2::kDeRecLen, static_cast<uint16_t>(block_size));
                    const uint16_t nlimit = static_cast<uint16_t>((block_size - ext2::kDxNodeEntriesOff - tail) / ext2::kDxEntrySize);
                    const uint16_t cnt = frames[0].count;
                    __builtin_memcpy(nblk + ext2::kDxNodeEntriesOff, root_copy + ext2::kDxRootEntriesOff,
                                     static_cast<size_t>(cnt) * ext2::kDxEntrySize);
                    wr_le16(nblk + ext2::kDxNodeEntriesOff, nlimit);
                    wr_le16(nblk + ext2::kDxNodeEntriesOff + 2u, cnt);
                    stamp_dx_block(dir_ino, dir_raw, nblk, false);

                    uint8_t* rblk = cache_acquire_for_write(frames[0].phys, true);
                    if (!rblk) return -1;
                    rblk[ext2::kDxRootInfoOff + 6u] = 2u; // indirect_levels = 2
                    wr_le16(rblk + ext2::kDxRootEntriesOff + 2u, 1u);
                    wr_le32(rblk + ext2::kDxRootEntriesOff + 4u, node_lbn);
                    stamp_dx_block(dir_ino, dir_raw, rblk, true);

                    dsize += block_size;
                    ++nblks;
                    wr_le32(dir_raw + ext2::kInoSize, dsize);
                    add_inode_blocks(dir_raw, 1);
                    if (!write_inode(dir_ino, dir_raw)) return -1;
                    uint32_t major = 0;
                    if (!dx_probe(dir_raw, name, nlen, hash_ver, major, frames, depth, leaf_lbn)) return -1;
                }
                const uint32_t plv = depth - 1u;
                if (frames[plv].count >= frames[plv].limit) return 0;
                const uint64_t sib_phys = alloc_block(frames[depth].phys + 1u);
                if (sib_phys == 0) return -1;
                const uint32_t sib_lbn = nblks;
                if (!set_inode_block(dir_ino, dir_raw, sib_lbn, sib_phys)) { free_block(sib_phys); return -1; }
                const uint8_t* cur_ro = cache_get(frames[depth].phys);
                if (!cur_ro) return -1;
                uint8_t cur_copy[4096];
                __builtin_memcpy(cur_copy, cur_ro, block_size);

                const uint16_t cnt = frames[depth].count;
                const uint16_t mid = static_cast<uint16_t>(cnt / 2u);
                const uint32_t eoff = frames[depth].entries_off;
                const uint32_t split_hash = rd_le32(cur_copy + eoff + mid * ext2::kDxEntrySize);
                const uint16_t nlimit = static_cast<uint16_t>((block_size - ext2::kDxNodeEntriesOff - tail) / ext2::kDxEntrySize);

                uint8_t* sblk = cache_acquire_for_write(sib_phys, false);
                if (!sblk) return -1;
                __builtin_memset(sblk, 0, block_size);
                wr_le16(sblk + ext2::kDeRecLen, static_cast<uint16_t>(block_size));
                const uint16_t right_cnt = static_cast<uint16_t>(cnt - mid);
                __builtin_memcpy(sblk + ext2::kDxNodeEntriesOff, cur_copy + eoff + mid * ext2::kDxEntrySize,
                                 static_cast<size_t>(right_cnt) * ext2::kDxEntrySize);
                wr_le16(sblk + ext2::kDxNodeEntriesOff, nlimit);
                wr_le16(sblk + ext2::kDxNodeEntriesOff + 2u, right_cnt);
                stamp_dx_block(dir_ino, dir_raw, sblk, false);

                uint8_t* lblk = cache_acquire_for_write(frames[depth].phys, true);
                if (!lblk) return -1;
                wr_le16(lblk + eoff + 2u, mid);
                stamp_dx_block(dir_ino, dir_raw, lblk, false);

                if (!dx_insert_index_entry(dir_ino, dir_raw, frames[plv], static_cast<uint16_t>(frames[plv].idx + 1u),
                                           split_hash, sib_lbn, plv == 0)) return -1;

                dsize += block_size;
                ++nblks;
                wr_le32(dir_raw + ext2::kInoSize, dsize);
                add_inode_blocks(dir_raw, 1);
                if (!write_inode(dir_ino, dir_raw)) return -1;
                uint32_t major = 0;
                if (!dx_probe(dir_raw, name, nlen, hash_ver, major, frames, depth, leaf_lbn)) return -1;
            }
        }

        // Split the full leaf block: sort all existing entries + the new entry by HTree hash.
        uint64_t leaf_phys = 0;
        if (!get_inode_block(dir_raw, leaf_lbn, leaf_phys) || leaf_phys == 0) return -1;
        const uint8_t* leaf_ro = cache_get(leaf_phys);
        if (!leaf_ro) return -1;
        uint8_t leaf_copy[4096];
        __builtin_memcpy(leaf_copy, leaf_ro, block_size);

        struct SplitItem {
            uint32_t hash;
            uint32_t minor;
            uint32_t ino;
            uint16_t off;  // 0xFFFF = new entry
            uint8_t  nlen;
            uint8_t  ftype;
        };
        usr::Vec<SplitItem> items;
        const uint32_t dir_lim = dir_leaf_limit();
        uint32_t off = 0, total_bytes = 0;
        while (off + ext2::kDeName <= dir_lim) {
            const uint32_t eino = rd_le32(leaf_copy + off);
            const uint16_t rlen = rd_le16(leaf_copy + off + ext2::kDeRecLen);
            const uint8_t enlen = leaf_copy[off + ext2::kDeNameLen];
            if (rlen < 8u || off + rlen > block_size) break;
            if (eino == 0 && rlen == 12u && enlen == 0 && leaf_copy[off + ext2::kDeFileType] == ext2::kFtDirCsum) break;
            if (eino != 0 && enlen > 0) {
                const auto dh = ext2::dx_hash(hash_ver, hash_seed, reinterpret_cast<const char*>(leaf_copy + off + ext2::kDeName), enlen);
                if (!items.push(SplitItem{dh.major, dh.minor, eino, static_cast<uint16_t>(off), enlen, leaf_copy[off + ext2::kDeFileType]})) return -1;
                total_bytes += ext2::dirent_rec_len(enlen);
            }
            off += rlen;
        }
        const auto new_dh = ext2::dx_hash(hash_ver, hash_seed, name, nlen);
        if (!items.push(SplitItem{new_dh.major, new_dh.minor, child_ino, 0xFFFFu, static_cast<uint8_t>(nlen), ftype})) return -1;
        total_bytes += ext2::dirent_rec_len(static_cast<uint32_t>(nlen));
        if (items.size() < 2u) return 0;

        usr::sort(items, [](const SplitItem& a, const SplitItem& b) {
            return a.hash != b.hash ? a.hash < b.hash : a.minor < b.minor;
        });

        // Pick split point near half the packed byte size so both halves fit comfortably <= dir_lim.
        size_t mid = 0;
        uint32_t acc = 0;
        while (mid + 1u < items.size()) {
            const uint32_t rec = ext2::dirent_rec_len(items[mid].nlen);
            if (acc > 0 && acc + rec > total_bytes / 2u && total_bytes - acc <= dir_lim) break;
            if (acc + rec > dir_lim) break;
            acc += rec;
            ++mid;
        }
        if (mid == 0 || mid >= items.size() || total_bytes - acc > dir_lim) return 0;

        const uint64_t new_leaf_phys = alloc_block(leaf_phys + 1u);
        if (new_leaf_phys == 0) return -1;
        const uint32_t new_leaf_lbn = nblks;
        if (!set_inode_block(dir_ino, dir_raw, new_leaf_lbn, new_leaf_phys)) { free_block(new_leaf_phys); return -1; }

        auto pack_leaf = [&](uint64_t phys, size_t lo, size_t hi) -> bool {
            uint8_t* dst = cache_acquire_for_write(phys, false);
            if (!dst) return false;
            __builtin_memset(dst, 0, block_size);
            uint32_t pos = 0, last_pos = 0;
            for (size_t i = lo; i < hi; ++i) {
                const SplitItem& it = items[i];
                const uint32_t rec = ext2::dirent_rec_len(it.nlen);
                last_pos = pos;
                wr_le32(dst + pos, it.ino);
                wr_le16(dst + pos + ext2::kDeRecLen, static_cast<uint16_t>(rec));
                dst[pos + ext2::kDeNameLen] = it.nlen;
                dst[pos + ext2::kDeFileType] = it.ftype;
                const char* nm = (it.off == 0xFFFFu) ? name : reinterpret_cast<const char*>(leaf_copy + it.off + ext2::kDeName);
                __builtin_memcpy(dst + pos + ext2::kDeName, nm, it.nlen);
                pos += rec;
            }
            wr_le16(dst + last_pos + ext2::kDeRecLen, static_cast<uint16_t>(dir_lim - last_pos));
            stamp_dir_block(dir_ino, dir_raw, dst);
            return true;
        };

        if (!pack_leaf(leaf_phys, 0, mid) || !pack_leaf(new_leaf_phys, mid, items.size())) return -1;

        uint32_t split_hash = items[mid].hash;
        if (items[mid - 1u].hash == split_hash) split_hash |= 1u; // continued hash across leaf boundary
        if (!dx_insert_index_entry(dir_ino, dir_raw, frames[depth], static_cast<uint16_t>(frames[depth].idx + 1u),
                                   split_hash, new_leaf_lbn, depth == 0)) return -1;

        const RtcTime ts = read_rtc_time(*ring);
        wr_le32(dir_raw + ext2::kInoSize, dsize + block_size);
        add_inode_blocks(dir_raw, 1);
        wr_le32(dir_raw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
        wr_le32(dir_raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
        return write_inode_ex(dir_ino, dir_raw, kTimeMtime | kTimeCtime, &ts) ? 1 : -1;
    }

    bool dir_add_entry(uint32_t dir_ino, uint32_t child_ino, const char* name, size_t nlen, uint8_t ftype) {
        if (nlen == 0 || nlen > abi::kNameMax) return false;
        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw)) return false;

        // Fast HTree path when directory is already indexed.
        if ((rd_le32(ino_raw + ext2::kInoFlags) & ext2::kIndexFl) != 0) {
            uint8_t hash_ver = 0;
            uint32_t major = 0, depth = 0, leaf_lbn = 0;
            DxFrame frames[3]{};
            if (dx_probe(ino_raw, name, nlen, hash_ver, major, frames, depth, leaf_lbn)) {
                uint64_t leaf_phys = 0;
                if (get_inode_block(ino_raw, leaf_lbn, leaf_phys) && leaf_phys != 0) {
                    if (dir_block_try_insert(dir_ino, ino_raw, leaf_phys, child_ino, name, nlen, ftype)) {
                        const RtcTime ts = read_rtc_time(*ring);
                        wr_le32(ino_raw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
                        wr_le32(ino_raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
                        (void)write_inode_ex(dir_ino, ino_raw, kTimeMtime | kTimeCtime, &ts);
                        dcache.put(dir_ino, name, nlen, child_ino);
                        return true;
                    }
                    const int split = dx_split_and_insert(dir_ino, ino_raw, hash_ver, child_ino, name, nlen, ftype, frames, depth, leaf_lbn);
                    if (split > 0) {
                        dcache.put(dir_ino, name, nlen, child_ino);
                        return true;
                    }
                    if (split < 0) return false;
                }
            }
            if (!dir_drop_index(dir_ino, ino_raw)) return false;
        }

        const uint32_t dsize = rd_le32(ino_raw + ext2::kInoSize);
        const uint32_t nblks = (dsize + block_size - 1) / block_size;
        for (uint32_t b = 0; b < nblks; ++b) {
            uint64_t phys = 0;
            if (!get_inode_block(ino_raw, b, phys)) return false;
            if (!phys) continue;
            if (dir_block_try_insert(dir_ino, ino_raw, phys, child_ino, name, nlen, ftype)) {
                const RtcTime ts = read_rtc_time(*ring);
                wr_le32(ino_raw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
                wr_le32(ino_raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
                (void)write_inode_ex(dir_ino, ino_raw, kTimeMtime | kTimeCtime, &ts);
                dcache.put(dir_ino, name, nlen, child_ino);
                return true;
            }
        }
        // Auto-convert 1-block plain directory to HTree when dir_index is enabled!
        if (nblks == 1u && (feature_compat & ext2::kCompatDirIndex) != 0 && dx_convert_to_htree(dir_ino, ino_raw)) {
            return dir_add_entry(dir_ino, child_ino, name, nlen, ftype);
        }
        // Allocate a new directory block if existing blocks are full.
        uint64_t goal = 0;
        if (nblks > 0) (void)get_inode_block(ino_raw, nblks - 1u, goal);
        const uint64_t nb = alloc_block(goal ? goal + 1u : 0u);
        if (nb == 0) return false;
        if (!set_inode_block(dir_ino, ino_raw, nblks, nb)) { free_block(nb); return false; }
        uint8_t* dbuf = cache_acquire_for_write(nb, false);
        if (!dbuf) return false;
        __builtin_memset(dbuf, 0, block_size);
        wr_le32(dbuf + ext2::kDeInode, child_ino);
        wr_le16(dbuf + ext2::kDeRecLen, static_cast<uint16_t>(dir_leaf_limit()));
        dbuf[ext2::kDeNameLen] = static_cast<uint8_t>(nlen);
        dbuf[ext2::kDeFileType] = ftype;
        __builtin_memcpy(dbuf + ext2::kDeName, name, nlen);
        stamp_dir_block(dir_ino, ino_raw, dbuf);
        const RtcTime ts = read_rtc_time(*ring);
        wr_le32(ino_raw + ext2::kInoSize, dsize + block_size);
        add_inode_blocks(ino_raw, 1);
        wr_le32(ino_raw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
        wr_le32(ino_raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
        if (!write_inode_ex(dir_ino, ino_raw, kTimeMtime | kTimeCtime, &ts)) return false;
        dcache.put(dir_ino, name, nlen, child_ino);
        return true;
    }

    bool dir_is_empty(uint32_t dir_ino) {
        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw)) return false;
        const uint32_t dsize = rd_le32(ino_raw + ext2::kInoSize);
        const uint32_t nblks = (dsize + block_size - 1) / block_size;
        for (uint32_t b = 0; b < nblks; ++b) {
            uint64_t phys = 0;
            if (!get_inode_block(ino_raw, b, phys)) return false;
            if (!phys) continue;
            const uint8_t* dbuf = cache_get(phys);
            if (!dbuf) return false;
            uint32_t off = 0;
            while (off + ext2::kDeName <= block_size) {
                const uint32_t eino = rd_le32(dbuf + off);
                const uint16_t rlen = rd_le16(dbuf + off + ext2::kDeRecLen);
                const uint8_t nlen = dbuf[off + ext2::kDeNameLen];
                if (rlen < 8 || off + rlen > block_size) break;
                if (eino != 0) {
                    const bool is_dot = (nlen == 1 && dbuf[off + ext2::kDeName] == '.');
                    const bool is_dotdot = (nlen == 2 && dbuf[off + ext2::kDeName] == '.' && dbuf[off + ext2::kDeName + 1] == '.');
                    if (!is_dot && !is_dotdot) return false;
                }
                off += rlen;
            }
        }
        return true;
    }

    bool list_dir(const uint8_t* ino_raw, usr::DirText& out) {
        const uint32_t dsize = rd_le32(ino_raw + ext2::kInoSize);
        for (uint32_t b = 0; b < (dsize + block_size - 1) / block_size; ++b) {
            uint64_t phys = 0;
            if (!get_inode_block(ino_raw, b, phys)) return false;
            if (!phys) continue;
            const uint8_t* dbuf = cache_get(phys);
            if (!dbuf) return false;
            for (uint32_t off = 0; off + ext2::kDeName <= block_size;) {
                const uint8_t* const e = dbuf + off;
                const uint16_t rec_len = rd_le16(e + ext2::kDeRecLen);
                const uint8_t nlen = e[ext2::kDeNameLen];
                if (rec_len < 8 || off + rec_len > block_size || ext2::kDeName + nlen > rec_len) return false;
                const char* const name = reinterpret_cast<const char*>(e + ext2::kDeName);
                const bool dots = (nlen == 1 && name[0] == '.') || (nlen == 2 && name[0] == '.' && name[1] == '.');
                if (rd_le32(e) != 0 && nlen > 0 && !dots) out.add(name, nlen, e[ext2::kDeFileType] == ext2::kFtDir);
                off += rec_len;
            }
        }
        return true;
    }

    void adjust_parent_links(uint32_t parent_ino, int delta) {
        uint8_t raw[128];
        if (!read_inode(parent_ino, raw)) return;
        const uint16_t links = rd_le16(raw + ext2::kInoLinksCount);
        const bool dir_nlink = (feature_ro_compat & ext2::kRoCompatDirNlink) != 0;
        if (delta > 0) {
            if (links == 1u && dir_nlink) return; // already overflowed (>= 65000 subdirs)
            if (links >= 65000u) {
                if (!dir_nlink) return;
                wr_le16(raw + ext2::kInoLinksCount, 1u);
            } else {
                wr_le16(raw + ext2::kInoLinksCount, static_cast<uint16_t>(links + delta));
            }
        } else if (delta < 0) {
            if (links <= 1u) return; // 1 means overflowed or root minimum
            wr_le16(raw + ext2::kInoLinksCount, static_cast<uint16_t>(links + delta));
        }
        write_inode(parent_ino, raw);
    }

    void dir_set_dotdot(uint32_t dir_ino, uint32_t new_parent) {
        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw)) return;
        uint64_t phys = 0;
        if (!get_inode_block(ino_raw, 0, phys) || !phys) return;
        uint8_t* dbuf = cache_acquire_for_write(phys, true);
        if (!dbuf) return;
        const bool indexed = (rd_le32(ino_raw + ext2::kInoFlags) & ext2::kIndexFl) != 0;
        uint32_t off = 0;
        while (off + ext2::kDeName <= block_size) {
            const uint16_t rlen = rd_le16(dbuf + off + ext2::kDeRecLen);
            const uint8_t nlen = dbuf[off + ext2::kDeNameLen];
            if (rlen < 8 || off + rlen > block_size) break;
            if (nlen == 2 && dbuf[off + ext2::kDeName] == '.' && dbuf[off + ext2::kDeName + 1] == '.') {
                wr_le32(dbuf + off, new_parent);
                if (indexed) stamp_dx_block(dir_ino, ino_raw, dbuf, true);
                else stamp_dir_block(dir_ino, ino_raw, dbuf);
                dcache.put(dir_ino, "..", 2, new_parent);
                return;
            }
            off += rlen;
        }
    }

    bool dir_block_remove_entry(uint32_t dir_ino, const uint8_t dir_raw[128], uint64_t phys,
                                const char* name, size_t nlen, uint32_t* removed_ino) {
        const uint8_t* ro = cache_get(phys);
        if (!ro) return false;
        uint32_t off = 0;
        uint32_t prev_off = 0xFFFFFFFFu;
        while (off + ext2::kDeName <= block_size) {
            const uint32_t e_ino = rd_le32(ro + off);
            const uint16_t rec_len = rd_le16(ro + off + ext2::kDeRecLen);
            const uint8_t e_nlen = ro[off + ext2::kDeNameLen];
            if (rec_len < 8 || off + rec_len > block_size) break;
            if (e_ino != 0 && e_nlen == nlen && __builtin_memcmp(ro + off + ext2::kDeName, name, nlen) == 0) {
                *removed_ino = e_ino;
                uint8_t* dbuf = cache_acquire_for_write(phys, true);
                if (!dbuf) return false;
                if (prev_off != 0xFFFFFFFFu) {
                    const uint16_t prev_len = rd_le16(dbuf + prev_off + ext2::kDeRecLen);
                    wr_le16(dbuf + prev_off + ext2::kDeRecLen, static_cast<uint16_t>(prev_len + rec_len));
                } else {
                    wr_le32(dbuf + off, 0);
                }
                stamp_dir_block(dir_ino, dir_raw, dbuf);
                return true;
            }
            prev_off = off;
            off += rec_len;
        }
        return false;
    }

    bool dir_remove_entry(uint32_t dir_ino, const char* name, size_t nlen, uint32_t* removed_ino) {
        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw)) return false;

        // HTree-preserving O(log N) removal (removing from a leaf never invalidates the HTree!).
        if ((rd_le32(ino_raw + ext2::kInoFlags) & ext2::kIndexFl) != 0) {
            uint8_t hash_ver = 0;
            uint32_t major = 0, depth = 0, leaf_lbn = 0;
            DxFrame frames[3]{};
            if (dx_probe(ino_raw, name, nlen, hash_ver, major, frames, depth, leaf_lbn)) {
                for (uint32_t guard = 0; guard < 1024u; ++guard) {
                    uint64_t leaf_phys = 0;
                    if (!get_inode_block(ino_raw, leaf_lbn, leaf_phys) || leaf_phys == 0) break;
                    if (dir_block_remove_entry(dir_ino, ino_raw, leaf_phys, name, nlen, removed_ino)) {
                        const RtcTime ts = read_rtc_time(*ring);
                        wr_le32(ino_raw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
                        wr_le32(ino_raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
                        (void)write_inode_ex(dir_ino, ino_raw, kTimeMtime | kTimeCtime, &ts);
                        dcache.put(dir_ino, name, nlen, 0);
                        return true;
                    }
                    if (dx_next_leaf(ino_raw, major, frames, depth, leaf_lbn) <= 0) break;
                }
                return false;
            }
            if (!dir_drop_index(dir_ino, ino_raw)) return false;
        }

        const uint32_t dsize = rd_le32(ino_raw + ext2::kInoSize);
        const uint32_t nblks = (dsize + block_size - 1) / block_size;
        for (uint32_t b = 0; b < nblks; ++b) {
            uint64_t phys = 0;
            if (!get_inode_block(ino_raw, b, phys)) return false;
            if (!phys) continue;
            if (dir_block_remove_entry(dir_ino, ino_raw, phys, name, nlen, removed_ino)) {
                const RtcTime ts = read_rtc_time(*ring);
                wr_le32(ino_raw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
                wr_le32(ino_raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
                (void)write_inode_ex(dir_ino, ino_raw, kTimeMtime | kTimeCtime, &ts);
                dcache.put(dir_ino, name, nlen, 0);
                return true;
            }
        }
        return false;
    }

    int32_t read_link(const uint8_t raw[128], char* out, uint32_t cap, uint32_t ino = 0) {
        if ((rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) != ext2::kSIflnk) return abi::kErrInval;
        if (rd_le32(raw + ext2::kInoFlags) & ext2::kInlineDataFl) {
            return read_inline_data(ino, raw, 0, out, cap);
        }
        const uint32_t size = rd_le32(raw + ext2::kInoSize);
        const uint32_t count = size < cap ? size : cap;
        if (size <= ext2::kFastSymlinkMax && rd_le32(raw + ext2::kInoBlocks) == 0) {
            __builtin_memcpy(out, raw + ext2::kInoBlock, count);
            return static_cast<int32_t>(count);
        }
        uint32_t copied = 0;
        while (copied < count) {
            uint64_t phys = 0;
            if (!get_inode_block(raw, copied / block_size, phys)) return abi::kErrIo;
            if (!phys) return abi::kErrInval;
            const uint8_t* block = cache_get(phys);
            if (!block) return abi::kErrIo;
            const uint32_t remain = count - copied;
            const uint32_t chunk = remain < block_size ? remain : block_size;
            __builtin_memcpy(out + copied, block, chunk);
            copied += chunk;
        }
        return static_cast<int32_t>(copied);
    }

    int32_t write_file(uint32_t ino, uint8_t ino_raw[128], uint64_t offset, const char* src, size_t wlen,
                       uint32_t client_shm_id = 0, uint32_t client_shm_off = 0) {
        int32_t reply_status = abi::kErrOk;
        const uint64_t max_bytes = static_cast<uint64_t>(0xFFFFFFFFu) * block_size;
        if (offset > max_bytes || wlen > max_bytes - offset) return abi::kErrTooBig;
        const bool can_bulk = !g_use_mem_disk && run_buf && !read_only;
        const uint32_t max_bulk_blocks = kExt2RunBytes / block_size;
        constexpr uint32_t kBlkMaxDirectShm = 256u * 4096u;
        constexpr size_t kMaxExtents = abi::kRingCapacity - 1u;

        // Track last physical block written so subsequent allocations stay contiguous on disk.
        uint64_t alloc_goal = 0;
        if (offset >= block_size) {
            uint64_t prev_p = 0;
            if (get_inode_block(ino_raw, static_cast<uint32_t>(offset / block_size) - 1u, prev_p) && prev_p != 0) {
                alloc_goal = prev_p + 1u;
            }
        }

        size_t written = 0;
        while (written < wlen) {
            const uint64_t cur = offset + written;
            const uint32_t lbn = static_cast<uint32_t>(cur / block_size);
            const uint32_t boff = static_cast<uint32_t>(cur % block_size);
            const size_t rem = wlen - written;

            // Zero-copy direct DMA write from caller's SHM pages (>= 1 whole block) or bounce-buffered bulk write (>= 2 whole blocks).
            const uint32_t c_off = client_shm_off + static_cast<uint32_t>(written);
            const bool can_zc = !g_use_mem_disk && !read_only && client_shm_id != 0 &&
                                (c_off & 511u) == 0 && c_off < kBlkMaxDirectShm &&
                                (kBlkMaxDirectShm - c_off) >= block_size;
            const uint32_t min_bulk = can_zc ? 1u : 2u;
            if ((can_zc || can_bulk) && boff == 0 && rem >= block_size * min_bulk) {
                const uint32_t avail_whole = static_cast<uint32_t>(rem / block_size);
                uint32_t cap_blocks = avail_whole < max_bulk_blocks ? avail_whole : max_bulk_blocks;
                if (can_zc) {
                    const uint32_t shm_blocks = (kBlkMaxDirectShm - c_off) / block_size;
                    if (cap_blocks > shm_blocks) cap_blocks = shm_blocks;
                }
                usr::BlkBatchReq breqs[kMaxExtents]{};
                struct NewRun { uint32_t lbn; uint64_t phys; uint32_t n; };
                NewRun new_runs[kMaxExtents]{};
                size_t n_new_runs = 0;
                size_t nruns = 0;
                uint32_t total_blks = 0;
                bool io_err = false;
                bool nomem_err = false;
                const uint32_t base_off = can_zc ? c_off : 0u;

                while (nruns < kMaxExtents && total_blks < cap_blocks) {
                    const uint32_t run_lbn = lbn + total_blks;
                    uint64_t p0 = 0;
                    uint32_t ext_len = 0;
                    if (!get_inode_extent(ino_raw, run_lbn, p0, ext_len)) {
                        io_err = true;
                        break;
                    }
                    uint64_t run_phys = 0;
                    uint32_t run_n = 0;
                    if (p0 == 0) {
                        uint32_t want = cap_blocks - total_blks;
                        if (ext_len > 1u && ext_len < want) want = ext_len;
                        else if (ext_len == 1u) {
                            uint32_t probe = 1u;
                            uint64_t np = 0;
                            uint32_t nl = 0;
                            while (probe < want && get_inode_extent(ino_raw, run_lbn + probe, np, nl) && np == 0) {
                                probe += nl;
                            }
                            if (probe < want) want = probe;
                        }
                        run_n = alloc_block_run(want, run_phys, false, alloc_goal);
                        if (run_n == 0) {
                            nomem_err = true;
                            break;
                        }
                        new_runs[n_new_runs++] = NewRun{run_lbn, run_phys, run_n};
                        alloc_goal = run_phys + run_n;
                    } else {
                        run_phys = p0;
                        run_n = cap_blocks - total_blks;
                        if (ext_len < run_n) run_n = ext_len;
                        alloc_goal = run_phys + run_n;
                    }
                    for (uint32_t k = 0; k < run_n; ++k) (void)blk_cache.invalidate(run_phys + k);
                    const uint32_t rel_off = total_blks * block_size;
                    const uint32_t bytes = run_n * block_size;
                    if (!can_zc) __builtin_memcpy(run_buf + rel_off, src + written + rel_off, bytes);
                    breqs[nruns++] = usr::BlkBatchReq{
                        true, base_off + rel_off, disk_offset(run_phys), bytes};
                    total_blks += run_n;
                }
                if (nruns > 0) {
                    bool ok = false;
                    if (can_zc) {
                        ok = g_blk.batch(client_shm_id, reinterpret_cast<const uint8_t*>(src - client_shm_off), breqs, nruns);
                        if (!ok && run_buf) {
                            for (size_t k = 0; k < nruns; ++k) {
                                const uint32_t rel = breqs[k].shm_offset - base_off;
                                __builtin_memcpy(run_buf + rel, src + written + rel, breqs[k].len);
                                breqs[k].shm_offset = rel;
                            }
                            ok = g_blk.batch(run_shm_id, run_buf, breqs, nruns);
                        }
                    } else {
                        ok = g_blk.batch(run_shm_id, run_buf, breqs, nruns);
                    }
                    if (!ok) {
                        for (size_t k = 0; k < n_new_runs; ++k) free_blocks(new_runs[k].phys, new_runs[k].n);
                        reply_status = abi::kErrIo;
                        break;
                    }
                    uint32_t mapped_end_lbn = lbn + total_blks;
                    for (size_t k = 0; k < n_new_runs; ++k) {
                        uint32_t assigned = 0;
                        while (assigned < new_runs[k].n) {
                            const uint32_t n = set_inode_blocks(ino, ino_raw, new_runs[k].lbn + assigned,
                                                                new_runs[k].phys + assigned, new_runs[k].n - assigned);
                            if (n == 0) {
                                nomem_err = true;
                                break;
                            }
                            assigned += n;
                        }
                        if (assigned > 0) add_inode_blocks(ino_raw, static_cast<int64_t>(assigned));
                        if (assigned < new_runs[k].n) {
                            free_blocks(new_runs[k].phys + assigned, new_runs[k].n - assigned);
                            mapped_end_lbn = new_runs[k].lbn + assigned;
                            for (size_t m = k + 1u; m < n_new_runs; ++m) free_blocks(new_runs[m].phys, new_runs[m].n);
                            break;
                        }
                    }
                    written += static_cast<size_t>(mapped_end_lbn - lbn) * block_size;
                    if (io_err) { reply_status = abi::kErrIo; break; }
                    if (nomem_err) { reply_status = abi::kErrNoMem; break; }
                    continue;
                }
                if (io_err) { reply_status = abi::kErrIo; break; }
                if (nomem_err) { reply_status = abi::kErrNoMem; break; }
            }

            size_t chunk = block_size - boff;
            if (chunk > rem) chunk = rem;
            uint64_t phys = 0;
            if (!get_inode_block(ino_raw, lbn, phys)) {
                reply_status = abi::kErrIo;
                break;
            }
            bool is_new = false;
            if (phys == 0) {
                uint64_t nb = 0;
                if (!alloc_block_run(1u, nb, false, alloc_goal) || !set_inode_block(ino, ino_raw, lbn, nb)) {
                    if (nb) free_block(nb);
                    reply_status = abi::kErrNoMem;
                    break;
                }
                phys = nb;
                alloc_goal = nb + 1u;
                add_inode_blocks(ino_raw, 1);
                is_new = true;
            } else {
                alloc_goal = phys + 1u;
            }
            uint8_t* cblk = cache_acquire_for_write(phys, !is_new && (boff != 0 || chunk < block_size), true);
            if (!cblk) {
                reply_status = abi::kErrInval;
                break;
            }
            if (is_new && (boff != 0 || chunk < block_size)) {
                __builtin_memset(cblk, 0, block_size);
            }
            __builtin_memcpy(cblk + boff, src + written, chunk);
            written += chunk;
        }
        const uint64_t end_off = offset + written;
        if (end_off > size_of(ino_raw)) set_size(ino_raw, end_off);
        const RtcTime ts = read_rtc_time(*ring);
        wr_le32(ino_raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
        wr_le32(ino_raw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
        if (!write_inode_ex(ino, ino_raw, kTimeMtime | kTimeCtime, &ts)) return abi::kErrIo;
        return written ? static_cast<int32_t>(written) : reply_status;
    }

    // Replays one validated ext4 JBD2 fast-commit TLV onto the filesystem.
    bool replay_fc_tlv(uint16_t tag, const uint8_t* val, uint32_t len) {
        if (tag == jbd2::kFcInode) {
            if (len < 4u + 128u) return false;
            const uint32_t ino = rd_le32(val);
            if (ino == 0 || ino > inodes_count) return false;
            const uint32_t g = (ino - 1u) / inodes_per_group;
            if (g >= num_groups) return false;
            const uint32_t idx = (ino - 1u) % inodes_per_group;
            const uint32_t byte_off = idx * inode_size;
            const uint64_t blk = gd_inode_table(g) + (byte_off / block_size);
            const uint32_t off = byte_off % block_size;
            uint32_t slot = 0;
            uint8_t* p = cache_get(blk, &slot);
            if (!p) return false;
            const uint32_t copy_n = (len - 4u) < inode_size ? (len - 4u) : inode_size;
            __builtin_memcpy(p + off, val + 4u, copy_n);
            blk_cache.mark_dirty(slot);
            inode_cache.invalidate(ino);
            // Re-stamp inode checksum if needed.
            uint8_t raw[128];
            __builtin_memcpy(raw, p + off, 128);
            // Ensure the inode bitmap marks this inode allocated if links > 0.
            if (rd_le16(raw + ext2::kInoLinksCount) > 0) {
                if (uint8_t* ibm = bitmap_for_write(g, true)) {
                    const uint8_t bit = static_cast<uint8_t>(1u << (idx & 7u));
                    if (!(ibm[idx >> 3] & bit)) {
                        ibm[idx >> 3] |= bit;
                        update_bitmap_csum(g, true, ibm);
                        if (free_inodes_count > 0) --free_inodes_count;
                        const uint32_t gf = gd_free_inodes(g);
                        if (gf > 0) set_gd_free_inodes(g, gf - 1u);
                        if ((rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) == ext2::kSIfdir) {
                            set_gd_used_dirs(g, gd_used_dirs(g) + 1u);
                        }
                        uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
                        wr_le16(gd + ext2::kGdFlags, static_cast<uint16_t>(rd_le16(gd + ext2::kGdFlags) & ~ext2::kBgInodeUninit));
                        const uint32_t cur_unused = rd_le16(gd + ext2::kGdItableUnusedLo) |
                            ((desc_size >= ext2::kDescSize64) ? (static_cast<uint32_t>(rd_le16(gd + ext2::kGdItableUnusedHi)) << 16) : 0u);
                        const uint32_t max_unused = (idx + 1u < inodes_per_group) ? (inodes_per_group - (idx + 1u)) : 0u;
                        if (cur_unused > max_unused) {
                            wr_le16(gd + ext2::kGdItableUnusedLo, static_cast<uint16_t>(max_unused & 0xFFFFu));
                            if (desc_size >= ext2::kDescSize64) {
                                wr_le16(gd + ext2::kGdItableUnusedHi, static_cast<uint16_t>((max_unused >> 16) & 0xFFFFu));
                            }
                        }
                        mark_gd_dirty(g);
                    }
                }
            }
            return write_inode(ino, raw);
        }
        if (tag == jbd2::kFcAddRange) {
            if (len < 4u + ext2::kExtEntrySize) return false;
            const uint32_t ino = rd_le32(val);
            const uint8_t* ex = val + 4u;
            const uint32_t lblk = rd_le32(ex + ext2::kExtBlock);
            const uint16_t raw_len = rd_le16(ex + ext2::kExtLen);
            const bool unwritten = raw_len > ext2::kExtInitMaxLen;
            const uint32_t n = unwritten ? static_cast<uint32_t>(raw_len - ext2::kExtInitMaxLen) : raw_len;
            const uint64_t pblk = ext4_extent_start(ex);
            if (n == 0 || pblk == 0 || pblk + n > blocks_count) return false;
            uint8_t raw[128];
            if (!read_inode(ino, raw) || !has_extents(raw)) return false;
            if (!mark_used(pblk, n)) return false;
            if (ext4_set_blocks(ino, raw, lblk, pblk, n, unwritten) != n) return false;
            return write_inode(ino, raw);
        }
        if (tag == jbd2::kFcDelRange) {
            if (len < 12u) return false;
            const uint32_t ino = rd_le32(val);
            const uint32_t lblk = rd_le32(val + 4u);
            const uint32_t n = rd_le32(val + 8u);
            if (n == 0) return true;
            uint8_t raw[128];
            if (!read_inode(ino, raw)) return false;
            // Fast-commit DEL_RANGE on truncation clears blocks >= lblk.
            if (!resize_inode(raw, static_cast<uint64_t>(lblk) * block_size, ino)) return false;
            settle_released(write_inode(ino, raw));
            return true;
        }
        if (tag == jbd2::kFcCreat || tag == jbd2::kFcLink || tag == jbd2::kFcUnlink) {
            if (len < 9u) return false;
            const uint32_t parent_ino = rd_le32(val);
            const uint32_t child_ino = rd_le32(val + 4u);
            const char* name = reinterpret_cast<const char*>(val + 8u);
            uint32_t nlen = len - 8u;
            while (nlen > 0 && name[nlen - 1u] == '\0') --nlen;
            if (nlen == 0 || nlen > abi::kNameMax) return false;
            if (tag == jbd2::kFcUnlink) {
                uint32_t rem = 0;
                (void)dir_remove_entry(parent_ino, name, nlen, &rem);
                return true;
            }
            if (dir_lookup(parent_ino, name, nlen) == child_ino) return true;
            uint8_t craw[128];
            uint8_t ftype = ext2::kFtRegFile;
            if (read_inode(child_ino, craw)) {
                const uint16_t mode = rd_le16(craw + ext2::kInoMode) & ext2::kSIfmt;
                ftype = mode == ext2::kSIfdir ? ext2::kFtDir : mode == ext2::kSIflnk ? ext2::kFtSymlink
                      : mode == ext2::kSIfifo ? ext2::kFtFifo : ext2::kFtRegFile;
            }
            return dir_add_entry(parent_ino, child_ino, name, nlen, ftype);
        }
        return true;
    }

    struct Page {
        uint32_t ino;
        uint64_t offset;
        uint32_t id;
        char* data;
        bool writable;
    };
    usr::Vec<Page> pages;
    uint32_t page_size = 0;

    // Keep one frame per (inode, page offset), including overlapping maps.
    size_t first_page(uint32_t ino, uint64_t offset) const {
        size_t lo = 0, hi = pages.size();
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2;
            const Page& p = pages[mid];
            if (p.ino < ino || (p.ino == ino && p.offset < offset)) lo = mid + 1;
            else hi = mid;
        }
        return lo;
    }

    bool mapped_for_writing(uint32_t ino) const {
        for (size_t i = first_page(ino, 0); i < pages.size() && pages[i].ino == ino; ++i)
            if (pages[i].writable) return true;
        return false;
    }

    int32_t map_file(uint32_t ino, const abi::IpcMsg& msg, usr::Vec<uint32_t>& ids) {
        uint8_t raw[128];
        if (!read_inode(ino, raw)) return abi::kErrIo;
        const bool write = msg.file_offset & 1;
        const uint32_t start = static_cast<uint32_t>(msg.file_offset) & ~1u;
        page_size = static_cast<uint32_t>(msg.file_offset >> 32);
        if ((rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) != ext2::kSIfreg ||
            !page_size || !msg.len || msg.len % page_size || start % page_size ||
            start + static_cast<uint64_t>(msg.len) - page_size >= size_of(raw)) return abi::kErrInval;
        // Strip SUID/SGID on writable mmap by non-root callers, matching write()/ftruncate().
        if (write && msg.client_uid != 0u) {
            const uint16_t mode = rd_le16(raw + ext2::kInoMode);
            const uint16_t stripped = usr::strip_suid_sgid(mode, msg.client_uid);
            if (stripped != mode) {
                wr_le16(raw + ext2::kInoMode, stripped);
                if (!write_inode_ex(ino, raw)) return abi::kErrIo;
            }
        }
        if (!ids.reserve(msg.len / page_size)) return abi::kErrNoMem;
        uint64_t next = start;
        for (uint32_t j = 0; j < msg.len; j += page_size) {
            const uint64_t at = static_cast<uint64_t>(start) + j;
            const size_t i = first_page(ino, at);
            if (i == pages.size() || pages[i].ino != ino || pages[i].offset != at) {
                if (!pages.reserve(pages.size() + 1)) return abi::kErrNoMem;
                const int32_t id = usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, page_size,
                                                                      abi::kShmPrivate, 0));
                if (id <= 0) return abi::kErrNoMem;
                char* data = reinterpret_cast<char*>(usr::shm_map(*ring, id, page_size));
                if (!data || read_file(raw, at, data, page_size, next, 0, 0, ino) < 0) {
                    usr::shm_unmap(*ring, id);
                    return data ? abi::kErrIo : abi::kErrNoMem;
                }
                pages.push({});
                for (size_t k = pages.size() - 1; k > i; --k) pages[k] = pages[k - 1];
                pages[i] = {ino, at, static_cast<uint32_t>(id), data, false};
            }
            pages[i].writable |= write;
            ids.push(pages[i].id);
        }
        return 0;
    }

    // Ordinary I/O sees mapped stores immediately. Only copy the intersection
    // on writes so unrelated stores to the same page are preserved.
    void mapped_io(uint32_t ino, uint64_t off, size_t len, char* dst, const char* src) {
        if (pages.empty() || !len) return;
        for (size_t i = first_page(ino, off & ~static_cast<uint64_t>(page_size - 1u)); i < pages.size(); ++i) {
            auto& p = pages[i];
            if (p.ino != ino || p.offset >= off + len) break;
            const uint32_t from = p.offset < off ? static_cast<uint32_t>(off - p.offset) : 0u;
            const uint32_t pos = static_cast<uint32_t>(p.offset + from - off);
            const size_t n = len - pos < page_size - from ? len - pos : page_size - from;
            if (dst) __builtin_memcpy(dst + pos, p.data + from, n);
            else if (src) __builtin_memcpy(p.data + from, src + pos, n);
            else __builtin_memset(p.data + from, 0, n);
        }
    }

    // The last unlink and close may precede munmap. Clients retain their
    // frames but the server must not write them back to a reused inode.
    void forget_pages(uint32_t ino) {
        size_t kept = 0;
        for (const auto& p : pages) {
            if (p.ino == ino) usr::shm_unmap(*ring, p.id);
            else pages[kept++] = p;
        }
        pages.resize(kept);
    }

    bool flush_pages(bool idle_only, uint32_t ino = 0) {
        bool ok = true;
        size_t kept = 0;
        for (const auto& p : pages) {
            // An fsync on one file must not copy a concurrently changing
            // shared mapping from another inode into the block cache.
            if (ino && p.ino != ino) {
                pages[kept++] = p;
                continue;
            }
            const bool idle = usr::shm_unmap(*ring, p.id, abi::kShmPageBusy) == 0;
            bool release = idle;
            if (p.writable && (idle || !idle_only)) {
                uint8_t raw[128];
                if (!read_inode(p.ino, raw)) ok = release = false;
                else {
                    const uint64_t size = size_of(raw);
                    const uint32_t n = p.offset >= size ? 0u : (size - p.offset < page_size ? static_cast<uint32_t>(size - p.offset) : page_size);
                    if (n && write_file(p.ino, raw, p.offset, p.data, n) != static_cast<int32_t>(n))
                        ok = release = false;
                }
                journal.end_op();
            }
            if (release) usr::shm_unmap(*ring, p.id);
            else pages[kept++] = p;
        }
        pages.resize(kept);
        return ok;
    }

    // With a journal, blocks of the running transaction stay in the cache, for data_only all metadata.
    bool flush_dirty_blocks_batched(bool data_only = false) {
        if (!blk_cache.ready() || blk_cache.stats().dirty_slots == 0) return true;
        if (read_only) return false;
        if (g_use_mem_disk || !run_buf) {
            return blk_cache.flush_all([&](uint64_t blk, uint8_t* data) {
                return blk_io_direct(true, blk, data);
            });
        }

        struct DirtyBlk {
            uint64_t blk;
            uint32_t slot;
        };
        usr::Vec<DirtyBlk> dirty;
        const uint32_t slots = blk_cache.slot_count();
        for (uint32_t i = 0; i < slots; ++i) {
            if (!blk_cache.is_valid(i) || !blk_cache.is_dirty(i)) continue;
            const uint64_t k = blk_cache.slot_key(i);
            if (!journal.may_write(k, data_only)) continue;
            if (!dirty.push(DirtyBlk{k, i})) {
                return blk_cache.flush_all([&](uint64_t blk, uint8_t* data) {
                    return blk_io_direct(true, blk, data);
                });
            }
        }
        if (dirty.empty()) return true;

        // Ascending, so contiguous blocks coalesce into larger writes.
        usr::sort(dirty, [](const DirtyBlk& a, const DirtyBlk& b) { return a.blk < b.blk; });

        constexpr size_t kMaxChunk = abi::kRingCapacity - 1u;
        const uint32_t max_blocks = kExt2RunBytes / block_size;
        size_t pos = 0;
        while (pos < dirty.size()) {
            usr::BlkBatchReq breqs[kMaxChunk]{};
            size_t nreqs = 0;
            uint32_t used_blocks = 0;
            const size_t batch_start = pos;

            while (pos < dirty.size() && nreqs < kMaxChunk && used_blocks < max_blocks) {
                const uint64_t start_blk = dirty[pos].blk;
                uint32_t run = 1u;
                while (pos + run < dirty.size() && used_blocks + run < max_blocks &&
                       dirty[pos + run].blk == start_blk + run) {
                    ++run;
                }
                const uint32_t shm_off = used_blocks * block_size;
                for (uint32_t k = 0; k < run; ++k) {
                    __builtin_memcpy(run_buf + shm_off + static_cast<size_t>(k) * block_size,
                                     blk_cache.slot_data(dirty[pos + k].slot), block_size);
                }
                breqs[nreqs++] = usr::BlkBatchReq{
                    true, shm_off, disk_offset(start_blk), run * block_size};
                used_blocks += run;
                pos += run;
            }
            if (!g_blk.batch(run_shm_id, run_buf, breqs, nreqs)) return false;
            for (size_t k = batch_start; k < pos; ++k) {
                blk_cache.mark_flushed(dirty[k].slot);
                journal.wrote_home(dirty[k].blk);
            }
        }
        return true;
    }

    bool fsync_all(uint32_t ino = 0) {
        if (!flush_pages(false, ino)) return false;
        if (journal.active()) return journal.commit();
        flush_trim();
        bool ok = !sb_gd_dirty || flush_super_and_gd();
        if (!flush_dirty_blocks_batched()) ok = false;
        return flush_device() && ok;
    }

    // Leaves nothing to do for the next mount.
    bool unmount() { return fsync_all() && journal.close(); }

    void format_mem_fallback() {
        bool fresh = false;
        if (!g_mem_disk) {
            uint64_t mva = 0;
            abi::Sqe msq = usr::make_sqe(abi::OpCode::kMap, 0, 0, kMemDiskBlocks * 1024u,
                                         abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 314);
            msq.aux[0] = reinterpret_cast<uintptr_t>(&mva);
            if (usr::ring_call(*ring, msq) != 0 || mva == 0) return;
            g_mem_disk = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(mva));
            fresh = true;
        }
        g_use_mem_disk = true;
        // kMapLazy already zero-fills pages on demand; avoid faulting all 4 MiB on fresh boot.
        const size_t zero_bytes = fresh ? 12u * 1024u : kMemDiskBlocks * 1024u;
        for (size_t i = 0; i < zero_bytes; ++i) g_mem_disk[i] = 0;
        // Build a valid 4 MiB (4096 blocks of 1 KiB) ext2 rev 1 filesystem in g_mem_disk:
        // Block 1: superblock, Block 2: group desc, Block 3: block bitmap, Block 4: inode bitmap,
        // Blocks 5..8: inode table (32 inodes x 128B), Block 9: root dir, Block 10: /etc dir, Block 11: /etc/hello.txt
        uint8_t* sb = g_mem_disk + 1024;
        wr_le32(sb + ext2::kSbInodesCount, 32);              // s_inodes_count
        wr_le32(sb + ext2::kSbBlocksCount, kMemDiskBlocks);  // s_blocks_count
        wr_le32(sb + ext2::kSbFreeBlocksCount, kMemDiskBlocks - 12); // s_free_blocks_count
        wr_le32(sb + ext2::kSbFreeInodesCount, 32 - 12);        // s_free_inodes_count
        wr_le32(sb + ext2::kSbFirstDataBlock, 1);              // s_first_data_block
        wr_le32(sb + ext2::kSbLogBlockSize, 0);              // s_log_block_size (1024B)
        wr_le32(sb + ext2::kSbBlocksPerGroup, kMemDiskBlocks); // s_blocks_per_group
        wr_le32(sb + ext2::kSbInodesPerGroup, 32);             // s_inodes_per_group
        wr_le16(sb + ext2::kSbMagic, ext2::kMagic);     // s_magic
        wr_le32(sb + ext2::kSbRevLevel, 1);              // s_rev_level
        wr_le32(sb + ext2::kSbFirstIno, 11);             // s_first_ino
        wr_le16(sb + ext2::kSbInodeSize, 128);            // s_inode_size

        uint8_t* gd = g_mem_disk + 2 * 1024;
        wr_le32(gd + ext2::kGdBlockBitmap, 3);               // bg_block_bitmap
        wr_le32(gd + ext2::kGdInodeBitmap, 4);               // bg_inode_bitmap
        wr_le32(gd + ext2::kGdInodeTable, 5);               // bg_inode_table
        wr_le16(gd + ext2::kGdFreeBlocksCount, static_cast<uint16_t>(kMemDiskBlocks - 12));
        wr_le16(gd + ext2::kGdFreeInodesCount, 32 - 12);
        wr_le16(gd + ext2::kGdUsedDirsCount, 2);              // bg_used_dirs_count (root + /etc)

        // Mark blocks 1..11 used in block bitmap (bits 0..10).
        uint8_t* bbm = g_mem_disk + 3 * 1024;
        bbm[0] = 0xFF; bbm[1] = 0x07;
        // Mark inodes 1..12 used in inode bitmap (bits 0..11).
        uint8_t* ibm = g_mem_disk + 4 * 1024;
        ibm[0] = 0xFF; ibm[1] = 0x0F;

        auto ino_ptr = [&](uint32_t ino) -> uint8_t* { return g_mem_disk + 5 * 1024 + (ino - 1) * 128; };
        // Inode 2: / (root dir, block 9)
        uint8_t* r = ino_ptr(2);
        wr_le16(r + ext2::kInoMode, ext2::kSIfdir | 0755); wr_le32(r + ext2::kInoSize, 1024); wr_le16(r + ext2::kInoLinksCount, 3); wr_le32(r + ext2::kInoBlocks, 2); wr_le32(r + ext2::kInoBlock, 9);
        uint8_t* rdir = g_mem_disk + 9 * 1024;
        uint32_t roff = ext2::write_dirent(rdir, 0, ext2::kRootIno, ext2::dirent_rec_len(1), ext2::kFtDir, ".");
        roff = ext2::write_dirent(rdir, roff, ext2::kRootIno, ext2::dirent_rec_len(2), ext2::kFtDir, "..");
        ext2::write_dirent(rdir, roff, 11, 1024u - roff, ext2::kFtDir, "etc");

        // Inode 11: /etc (dir, block 10)
        uint8_t* e = ino_ptr(11);
        wr_le16(e + ext2::kInoMode, ext2::kSIfdir | 0755); wr_le32(e + ext2::kInoSize, 1024); wr_le16(e + ext2::kInoLinksCount, 2); wr_le32(e + ext2::kInoBlocks, 2); wr_le32(e + ext2::kInoBlock, 10);
        uint8_t* edir = g_mem_disk + 10 * 1024;
        uint32_t eoff = ext2::write_dirent(edir, 0, 11, ext2::dirent_rec_len(1), ext2::kFtDir, ".");
        eoff = ext2::write_dirent(edir, eoff, ext2::kRootIno, ext2::dirent_rec_len(2), ext2::kFtDir, "..");
        ext2::write_dirent(edir, eoff, 12, 1024u - eoff, ext2::kFtRegFile, "hello.txt");

        // Inode 12: /etc/hello.txt (file, block 11)
        static constexpr char kHello[] = "hello from real Linux ext2!";
        uint8_t* f = ino_ptr(12);
        wr_le16(f + ext2::kInoMode, ext2::kSIfreg | 0644); wr_le32(f + ext2::kInoSize, sizeof(kHello) - 1); wr_le16(f + ext2::kInoLinksCount, 1); wr_le32(f + ext2::kInoBlocks, 2); wr_le32(f + ext2::kInoBlock, 11);
        uint8_t* fdat = g_mem_disk + 11 * 1024;
        for (size_t i = 0; i < sizeof(kHello) - 1; ++i) fdat[i] = static_cast<uint8_t>(kHello[i]);
    }

    bool try_tftp_ramdisk() {
        int32_t tfd = abi::kErrNoEnt;
        for (int tries = 0; tries < 200 && tfd < 0; ++tries) {
            tfd = usr::p9_open(*ring, "/dev/net/tftp", abi::kOpenRead | abi::kOpenWrite);
            if (tfd < 0) {
                usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 309));
            }
        }
        if (tfd < 0) return false;
        static constexpr char kImgName[] = "ext2-net.img";
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(tfd),
                                    reinterpret_cast<uintptr_t>(kImgName), sizeof(kImgName) - 1, 0, 310);
        int32_t wres = abi::kErrAgain;
        while (wres == abi::kErrAgain) wres = usr::ring_call(*ring, wr);
        if (wres <= 0) {
            usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(tfd), 0, 0, 0, 311));
            return false;
        }
        // First synchronous read blocks until net-srv finishes TFTP RRQ download.
        abi::Sqe rd0 = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(tfd), 0, 1024u, 0, 313);
        rd0.flags = abi::kSqeFlagShm;
        rd0.aux[0] = shm_id;
        rd0.offset = 0;
        rd0.aux[1] = 0;
        int32_t rn0 = abi::kErrAgain;
        while (rn0 == abi::kErrAgain) rn0 = usr::ring_call(*ring, rd0);
        if (rn0 <= 0) {
            usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(tfd), 0, 0, 0, 311));
            return false;
        }
        // The super block gives the size of the image.
        uint8_t head[2048];
        auto read_at = [&](size_t off, uint32_t len) {
            abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(tfd), 0, len, 0, 313);
            rd.flags = abi::kSqeFlagShm;
            rd.aux[0] = shm_id;
            rd.offset = 0;
            rd.aux[1] = off;
            int32_t rn = abi::kErrAgain;
            while (rn == abi::kErrAgain) rn = usr::ring_call(*ring, rd);
            return rn;
        };
        size_t off = 0;
        for (int32_t rn = rn0; rn > 0;) {
            for (int32_t i = 0; i < rn && off < sizeof(head); ++i) head[off++] = static_cast<uint8_t>(shm_buf[i]);
            if (off == sizeof(head)) break;
            rn = read_at(off, static_cast<uint32_t>(sizeof(head) - off < 1024u ? sizeof(head) - off : 1024u));
        }
        const uint8_t* sb = head + ext2::kSuperOffset;
        const uint32_t log_bs = off == sizeof(head) ? rd_le32(sb + ext2::kSbLogBlockSize) : 3u;
        const size_t bytes = log_bs <= 2u && rd_le16(sb + ext2::kSbMagic) == ext2::kMagic
                                 ? static_cast<size_t>(rd_le32(sb + ext2::kSbBlocksCount)) << (10u + log_bs) : 0;
        uint64_t va = 0;
        abi::Sqe msq = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(bytes),
                                     abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 312);
        msq.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (bytes < sizeof(head) || bytes > 0xFFFFF000u || usr::ring_call(*ring, msq) != 0 || va == 0) {
            usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(tfd), 0, 0, 0, 311));
            return false;
        }
        auto* ram = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
        for (size_t i = 0; i < sizeof(head); ++i) ram[i] = head[i];
        while (off < bytes) {
            const int32_t rn = read_at(off, static_cast<uint32_t>(bytes - off < 1024u ? bytes - off : 1024u));
            if (rn <= 0) break;
            for (int32_t i = 0; i < rn; ++i) ram[off + static_cast<size_t>(i)] = static_cast<uint8_t>(shm_buf[i]);
            off += static_cast<size_t>(rn);
        }
        usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(tfd), 0, 0, 0, 311));
        g_tftp_disk_bytes = bytes;
        g_tftp_disk = ram;
        g_use_mem_disk = true;
        return true;
    }

    // Without a volume, /ext2 is in memory.
    bool mount(bool rw, bool tftp) {
        bool ok = blk_fd >= 0 && blk_read_sector(*ring, blk_fd, shm_id, shm_buf, ext2::kSuperOffset / 512u, sb_raw) &&
                  blk_read_sector(*ring, blk_fd, shm_id, shm_buf, ext2::kSuperOffset / 512u + 1u, sb_raw + 512) &&
                  readable(sb_raw);
        read_only = nullptr;
        orphans_released = false;
        if (!ok && rd_le16(sb_raw + ext2::kSbMagic) == ext2::kMagic) usr::KlogLine(*ring).s("[ext2] not mounted: unknown features");
        if (!ok) {
            if (blk_fd >= 0 && !is_root) return false;
            if (!tftp || !try_tftp_ramdisk()) {
                format_mem_fallback();
            }
            blk_read_sector(*ring, blk_fd, shm_id, shm_buf, ext2::kSuperOffset / 512u, sb_raw);
            blk_read_sector(*ring, blk_fd, shm_id, shm_buf, ext2::kSuperOffset / 512u + 1u, sb_raw + 512);
        }
        if (!parse_super()) return false;
        if (!ok) return load_groups() && find_zones();
        if (!load_groups()) return false;
        const char* const damaged = journal.load(*this, rw);
        if (journal.replayed()) {
            blk_cache.invalidate_all();
            inode_cache.invalidate_all();
            dcache.clear();
            const uint8_t* block = cache_get(super_block());
            if (!block || !readable(block + super_in_block())) return false;
            __builtin_memcpy(sb_raw, block + super_in_block(), sizeof(sb_raw));
            if (!parse_super() || !load_groups()) return false;
        }
        if (!find_zones()) return false;
        const char* const why = why_read_only(sb_raw);
        read_only = !rw ? "not mounted with rw" : damaged ? damaged : why;
        if (read_only && rw) usr::KlogLine(*ring).s("[ext2] mounted read only: ").s(read_only);
        else if (damaged) usr::KlogLine(*ring).s("[ext2] ").s(damaged);
        return true;
    }

    // This and load_groups() run again after a replay.
    bool parse_super() {
        const uint32_t old_block_size = block_size;
        const uint32_t rev = rd_le32(sb_raw + ext2::kSbRevLevel);
        feature_compat    = (rev >= ext2::kDynamicRev) ? rd_le32(sb_raw + ext2::kSbFeatureCompat) : 0u;
        feature_incompat  = (rev >= ext2::kDynamicRev) ? rd_le32(sb_raw + ext2::kSbFeatureIncompat) : 0u;
        feature_ro_compat = (rev >= ext2::kDynamicRev) ? rd_le32(sb_raw + ext2::kSbFeatureRoCompat) : 0u;
        const bool is64   = (feature_incompat & ext2::kIncompat64Bit) != 0u;

        inodes_count      = rd_le32(sb_raw + ext2::kSbInodesCount);
        blocks_count      = static_cast<uint64_t>(rd_le32(sb_raw + ext2::kSbBlocksCount)) |
                            (is64 ? (static_cast<uint64_t>(rd_le32(sb_raw + ext2::kSbBlocksCountHi)) << 32) : 0u);
        free_blocks_count = static_cast<uint64_t>(rd_le32(sb_raw + ext2::kSbFreeBlocksCount)) |
                            (is64 ? (static_cast<uint64_t>(rd_le32(sb_raw + ext2::kSbFreeBlocksCountHi)) << 32) : 0u);
        free_inodes_count = rd_le32(sb_raw + ext2::kSbFreeInodesCount);
        first_data_block  = rd_le32(sb_raw + ext2::kSbFirstDataBlock);
        const uint32_t log_bs = rd_le32(sb_raw + ext2::kSbLogBlockSize);
        if (log_bs > 2u) return false; // support 1 KiB, 2 KiB, 4 KiB blocks
        block_size        = 1024u << log_bs;
        sec_per_blk       = block_size / 512u;
        if (blk_cache.ready() && old_block_size != block_size) return false;
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
        constexpr size_t kExt2CacheMinBytes = 256u * 1024u;
        constexpr size_t kExt2CacheMaxBytes = 16u * 1024u * 1024u;
        constexpr uint32_t kInodeMinEntries = 512u;
        constexpr uint32_t kInodeMaxEntries = 4096u;
#else
        constexpr size_t kExt2CacheMinBytes = 128u * 1024u;
        constexpr size_t kExt2CacheMaxBytes = 2u * 1024u * 1024u;
        constexpr uint32_t kInodeMinEntries = 256u;
        constexpr uint32_t kInodeMaxEntries = 1024u;
#endif
        if (!blk_cache.ready() && !blk_cache.init_scaled(*ring, block_size, 4u, kExt2CacheMinBytes, kExt2CacheMaxBytes, 8u)) {
            return false;
        }
        if (!inode_cache.ready()) inode_cache.init_scaled(*ring, 1u, kInodeMinEntries, kInodeMaxEntries, 32u);
        blocks_per_group  = rd_le32(sb_raw + ext2::kSbBlocksPerGroup);
        inodes_per_group  = rd_le32(sb_raw + ext2::kSbInodesPerGroup);
        if (blocks_per_group == 0 || inodes_per_group == 0) return false;
        if (blocks_per_group > block_size * 8u || inodes_per_group > block_size * 8u) return false;
        if (blocks_count <= first_data_block) return false;
        inode_size        = (rev >= ext2::kDynamicRev) ? rd_le16(sb_raw + ext2::kSbInodeSize) : ext2::kGoodOldInodeSize;
        if (inode_size < ext2::kGoodOldInodeSize || inode_size > block_size || (inode_size & (inode_size - 1u)) != 0u) return false;
        want_extra_isize  = (rev >= ext2::kDynamicRev) ? rd_le16(sb_raw + ext2::kSbWantExtraIsize) : 0u;
        def_hash_version  = (rev >= ext2::kDynamicRev) ? sb_raw[ext2::kSbDefHashVersion] : ext2::kDxHashHalfMd4;
        first_meta_bg     = (rev >= ext2::kDynamicRev) ? rd_le32(sb_raw + ext2::kSbFirstMetaBg) : 0u;
        for (int i = 0; i < 4; ++i) hash_seed[i] = rd_le32(sb_raw + ext2::kSbHashSeed + static_cast<uint32_t>(i) * 4u);
        is_ext4           = (feature_incompat & ext2::kIncompatExtents) != 0;
        has_metadata_csum = (feature_ro_compat & ext2::kRoCompatMetadataCsum) != 0u;
        has_gdt_csum      = !has_metadata_csum && ((feature_ro_compat & ext2::kRoCompatGdtCsum) != 0u);
        csum_seed         = !has_metadata_csum ? 0u
                            : (feature_incompat & ext2::kIncompatCsumSeed) ? rd_le32(sb_raw + ext2::kSbChecksumSeed)
                            : usr::crc32c(~0u, sb_raw + ext2::kSbUuid, ext2::kUuidLen);
        desc_size         = is64 ? rd_le16(sb_raw + ext2::kSbDescSize) : ext2::kDescSize;
        if (desc_size < ext2::kDescSize) desc_size = ext2::kDescSize;
        if (desc_size > ext2::kDescSize64) desc_size = ext2::kDescSize64;
        const uint64_t data_blks = (blocks_count > first_data_block) ? (blocks_count - first_data_block) : 1u;
        const uint64_t ng64 = (data_blks + blocks_per_group - 1u) / blocks_per_group;
        if (ng64 == 0 || ng64 > 1048576u) return false;
        num_groups = static_cast<uint32_t>(ng64);
        const uint32_t desc_per_blk = block_size / desc_size;
        gd_blocks = (num_groups + desc_per_blk - 1u) / desc_per_blk;
        return true;
    }

    bool load_groups() {
        if (gd_raw) usr::cache_kmap_free(*ring, gd_raw, gd_map_bytes);
        gd_raw = reinterpret_cast<uint8_t*>(
            usr::cache_kmap_alloc(*ring, static_cast<size_t>(gd_blocks) * block_size, &gd_map_bytes));
        if (!gd_raw) return false;
        sb_gd_dirty = false;
        const size_t dirty_words = (static_cast<size_t>(num_groups) + 63u) >> 6;
        if (gd_dirty_bits.resize(dirty_words)) clear_gd_dirty();
        if (inode_alloc_hint.resize(num_groups)) {
            for (uint32_t g = 0; g < num_groups; ++g) inode_alloc_hint[g] = (g == 0) ? 10u : 0u;
        }
        dcache.clear();

        for (uint32_t b = 0; b < gd_blocks; ++b) {
            if (!read_block(gd_disk_block(b), gd_raw + static_cast<size_t>(b) * block_size)) return false;
        }
        const uint32_t itbl_blocks = inode_table_blocks();
        for (uint32_t g = 0; g < num_groups; ++g) {
            const uint64_t bb = gd_block_bitmap(g), ib = gd_inode_bitmap(g), it = gd_inode_table(g);
            if (bb < first_data_block || bb >= blocks_count ||
                ib < first_data_block || ib >= blocks_count ||
                it < first_data_block || it >= blocks_count || itbl_blocks > blocks_count - it) {
                return false;
            }
        }
        bg_block_bitmap = gd_block_bitmap(0);
        bg_inode_bitmap = gd_inode_bitmap(0);
        bg_inode_table  = gd_inode_table(0);
        bg_free_blocks  = gd_free_blocks(0);
        bg_free_inodes  = gd_free_inodes(0);
        return true;
    }
};

struct OpenFid {
    bool used;
    bool readable;
    bool writable;
    uint32_t ino;
    uint64_t next_off; // end of the last read, to detect sequential reads
    bool deleted;      // has no name any more
    bool exec;         // kOpenExec
};

constexpr uint32_t kCtlFid = 0x7FFFFFFFu; // above all open files
constexpr uint32_t kStatFsFid = 0x7FFFFFFEu;
usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;

using Walked = usr::Walked<Ext2Fs::Node>;

int32_t walk(Ext2Fs& fs, const usr::Client& who, const usr::IpcPathView& path, bool follow_last, Walked& at) {
    return path.ok() ? usr::walk(fs, who, path.data(), path.len(), follow_last, at) : static_cast<int32_t>(abi::kErrInval);
}

uint8_t dir_type(uint16_t type) {
    return type == ext2::kSIfdir ? ext2::kFtDir : type == ext2::kSIflnk ? ext2::kFtSymlink
         : type == ext2::kSIfifo ? ext2::kFtFifo : ext2::kFtRegFile;
}

// Adds a file, FIFO or symbolic link where walk() found nothing.
int32_t make_node(Ext2Fs& fs, abi::IoRing& ring, const usr::Client& who, Walked& at, uint16_t mode,
                  const char* target = nullptr, uint32_t target_len = 0) {
    if (!fs.begin_write()) return abi::kErrPerm;
    if (target_len >= fs.block_size) return abi::kErrInval;
    const uint32_t ino = fs.alloc_inode(false, at.dir.ino);
    if (ino == 0) return abi::kErrNoMem;
    uint8_t* const raw = at.node.raw;
    __builtin_memset(raw, 0, sizeof(at.node.raw));
    const RtcTime ts = read_rtc_time(ring);
    const uint32_t now = static_cast<uint32_t>(ts.sec);
    wr_le16(raw + ext2::kInoMode, mode & ext2::kSIfmt);
    Ext2Fs::set_owner(raw, who.creates(Ext2Fs::owner(at.dir), mode & 07777u, false));
    wr_le32(raw + ext2::kInoAtime, now);
    wr_le32(raw + ext2::kInoCtime, now);
    wr_le32(raw + ext2::kInoMtime, now);
    wr_le16(raw + ext2::kInoLinksCount, 1u);
    bool ok = true;
    uint64_t phys = 0;
    if (!target) {
        if (fs.is_ext4 && (mode & ext2::kSIfmt) == ext2::kSIfreg) Ext2Fs::ext4_init_inode_extents(raw);
    } else {
        wr_le32(raw + ext2::kInoSize, target_len);
        if (target_len <= ext2::kFastSymlinkMax) {
            __builtin_memcpy(raw + ext2::kInoBlock, target, target_len);
        } else {
            phys = fs.alloc_block();
            uint8_t* dst = phys != 0 ? fs.cache_acquire_for_write(phys, false) : nullptr;
            if (dst) {
                __builtin_memset(dst, 0, fs.block_size);
                __builtin_memcpy(dst, target, target_len);
            }
            ok = dst != nullptr;
            fs.add_inode_blocks(raw, 1);
            if (fs.is_ext4) {
                Ext2Fs::ext4_init_inode_extents(raw);
                ok = ok && fs.set_inode_block(ino, raw, 0, phys);
            } else {
                wr_le32(raw + ext2::kInoBlock, static_cast<uint32_t>(phys));
            }
        }
    }
    const uint8_t tmask = Ext2Fs::kTimeAtime | Ext2Fs::kTimeMtime | Ext2Fs::kTimeCtime | Ext2Fs::kTimeCrtime;
    if (ok && fs.write_inode_ex(ino, raw, tmask, &ts) &&
        fs.dir_add_entry(at.dir.ino, ino, at.name, at.len, dir_type(mode & ext2::kSIfmt))) {
        at.node.ino = ino;
        return abi::kErrOk;
    }
    if (phys != 0) fs.free_block(phys);
    fs.free_inode(ino);
    return abi::kErrNoMem;
}

int32_t open_file(Ext2Fs& fs, abi::IoRing& ring, const abi::IpcMsg& msg, uint32_t& fifo, uint32_t& regular) {
    const usr::IpcPathView pv(ring, msg);
    if (!pv.ok()) return abi::kErrInval;
    const auto flags = static_cast<uint32_t>(msg.file_offset);
    const bool ctl = msg.fid == 0 && usr::str_eq(pv.data(), pv.len(), ".ctl");
    if (msg.fid == 0 && usr::is_fs_space(pv)) return usr::open_fs_space(msg.file_offset);
    if (ctl || (msg.fid == 0 && usr::str_eq(pv.data(), pv.len(), ".statfs")))
        return abi::must_create(flags) ? abi::kErrExists : static_cast<int32_t>(ctl ? kCtlFid : kStatFsFid);
    const usr::Client who(ring, msg);
    Walked at;
    int32_t found = abi::kErrInval;
    if (msg.fid != 0) {
        if (!g_fids.open(msg.fid)) return abi::kErrBadFd;
        Ext2Fs::Node start;
        start.ino = g_fids[msg.fid - 1].ino;
        if (!fs.read_inode(start.ino, start.raw)) return abi::kErrIo;
        found = usr::walk_from(fs, who, start, pv.data(), pv.len(), abi::follow_open(flags), at);
    } else {
        found = walk(fs, who, pv, abi::follow_open(flags), at);
    }
    int32_t status = usr::may_open(fs, who, found, at, flags);
    if (status == abi::kErrOk && found < 0 && rd_le16(at.dir.raw + ext2::kInoLinksCount) == 0) status = abi::kErrNoEnt; // removed, but open
    if (status == abi::kErrOk && found < 0)
        status = make_node(fs, ring, who, at, ext2::kSIfreg | abi::creation_mode(flags, 0644u));
    if (status < 0) return status;
    if (at.node.type() == ext2::kSIfifo && (msg.reserved & abi::kIpcFlagLink)) return abi::kErrNoBatch;
    if (found == abi::kErrOk && (g_fids.text_busy(flags, [&](const auto& f) { return f.ino == at.node.ino; }) ||
                                 ((flags & abi::kOpenExec) != 0 && fs.mapped_for_writing(at.node.ino)))) return abi::kErrTextBusy;
    if (found == abi::kErrOk && at.node.type() != ext2::kSIfifo && (flags & (abi::kOpenWrite | abi::kOpenTrunc)) != 0) {
        if (!fs.begin_write()) return abi::kErrPerm;
        // O_TRUNC on existing regular file: free data blocks and reset size to 0.
        if ((flags & abi::kOpenTrunc) != 0 && at.node.type() == ext2::kSIfreg) {
            const uint64_t old = Ext2Fs::size_of(at.node.raw);
            if (!fs.pages.empty() && old > 0) {
                const uint64_t zlen = (old + fs.page_size - 1u) & ~(static_cast<uint64_t>(fs.page_size) - 1u);
                fs.mapped_io(at.node.ino, 0, static_cast<size_t>(zlen), nullptr, nullptr);
            }
            fs.free_inode_blocks(at.node.raw);
            if (msg.client_uid != 0u) {
                uint16_t mode = rd_le16(at.node.raw + ext2::kInoMode);
                usr::strip_suid_sgid(mode);
                wr_le16(at.node.raw + ext2::kInoMode, mode);
            }
            const RtcTime ts = read_rtc_time(ring);
            wr_le32(at.node.raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
            wr_le32(at.node.raw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
            fs.settle_released(fs.write_inode_ex(at.node.ino, at.node.raw, Ext2Fs::kTimeMtime | Ext2Fs::kTimeCtime, &ts));
        }
    }
    const int32_t slot = g_fids.free_slot();
    if (slot < 0) return abi::kErrNoMem;
    g_fids[slot].used = true;
    g_fids[slot].readable = (flags & abi::kOpenRead) != 0;
    g_fids[slot].writable = (flags & abi::kOpenWrite) != 0;
    g_fids[slot].exec = (flags & abi::kOpenExec) != 0;
    g_fids[slot].ino = at.node.ino;
    if (at.node.type() == ext2::kSIfifo) fifo = at.node.ino;
    if (at.node.type() == ext2::kSIfreg) regular = at.node.ino;
    g_fids[slot].next_off = 0;
    g_fids[slot].deleted = false;
    return slot + 1; // 1-based fid
}

int32_t file_control(Ext2Fs& fs, usr::RecordLocks& locks, abi::IoRing& ring, const abi::IpcMsg& msg) {
    using Op = abi::FileControl;
    const auto op = static_cast<Op>(static_cast<uint32_t>(msg.file_offset));
    const uint32_t id = static_cast<uint32_t>(msg.file_offset >> 32);
    char* page = usr::map_client_shm<kExt2ClientWindow>(ring, id, 0, 4096);
    if (!page) return abi::kErrInval;
    const usr::Client who(ring, msg);
    uint32_t ino;
    if (msg.fid) {
        if (op == Op::kMkfifo) return abi::kErrInval;
        if (msg.fid == kCtlFid || msg.fid == kStatFsFid || msg.fid == usr::kFsSpaceFid) return abi::kErrNotImpl;
        if (!g_fids.open(msg.fid)) return abi::kErrBadFd;
        ino = g_fids[msg.fid - 1].ino;
    } else {
        if (op == Op::kSync || op == Op::kGetLock || op == Op::kSetLock) return abi::kErrInval;
        const usr::IpcPathView path(ring, msg);
        Walked at;
        if (op == Op::kMkfifo) {
            const int32_t rc = usr::may_create(fs, who, walk(fs, who, path, false, at), at);
            if (rc < 0) return rc;
            abi::FileAttributes a;
            __builtin_memcpy(&a, page, sizeof(a));
            return make_node(fs, ring, who, at, ext2::kSIfifo | (a.mode & 0777u));
        }
        if (op == Op::kSymlink) {
            size_t len = 0;
            while (len < 4096 && page[len]) ++len;
            const int32_t status = usr::may_create(fs, who, walk(fs, who, path, false, at), at);
            return status < 0 ? status : len == 0 || len == 4096 ? abi::kErrInval
                : make_node(fs, ring, who, at, ext2::kSIflnk | 0777u, page, static_cast<uint32_t>(len));
        }
        const int32_t status = walk(fs, who, path, op != Op::kLstat && op != Op::kReadlink, at);
        if (status < 0) return status;
        ino = at.node.ino;
    }
    if (op == Op::kSync) return fs.fsync_all(ino) ? 0 : abi::kErrIo;
    if (op == Op::kGetLock || op == Op::kSetLock) {
        const auto& file = g_fids[msg.fid - 1];
        return usr::file_lock(locks, ino, msg.client_id, op, page, file.readable, file.writable);
    }
    uint8_t raw[128];
    if (!fs.read_inode(ino, raw)) return abi::kErrIo;
    const uint16_t mode = rd_le16(raw + ext2::kInoMode);
    usr::Owner f = Ext2Fs::owner(raw);
    if (op == Op::kReadlink) return fs.read_link(raw, page, 4096, ino);
    if (op == Op::kStat || op == Op::kLstat) {
        const uint64_t sz = Ext2Fs::size_of(raw);
        const uint64_t secs = fs.inode_sectors(raw);
        const abi::FileAttributes a{ino, mode, sz > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(sz),
            secs > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(secs),
            fs.block_size, rd_le16(raw + ext2::kInoLinksCount), f.uid, f.gid,
            rd_le32(raw + ext2::kInoAtime), rd_le32(raw + ext2::kInoMtime), rd_le32(raw + ext2::kInoCtime)};
        __builtin_memcpy(page, &a, sizeof(a));
        return 0;
    }
    abi::FileAttributes a;
    __builtin_memcpy(&a, page, sizeof(a));
    const int32_t status = who.change(f, op, a);
    if (status < 0) return status;
    Ext2Fs::set_owner(raw, f);
    uint8_t tmask = Ext2Fs::kTimeCtime;
    if (op == Op::kSetTimes) {
        wr_le32(raw + ext2::kInoAtime, a.atime);
        wr_le32(raw + ext2::kInoMtime, a.mtime);
    }
    if (!fs.begin_write()) return abi::kErrPerm;
    const RtcTime ts = read_rtc_time(ring);
    wr_le32(raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
    return fs.write_inode_ex(ino, raw, tmask, &ts) ? 0 : abi::kErrIo;
}

bool is_open(uint32_t ino, bool deleted) {
    bool found = false;
    for (size_t i = 0; i < g_fids.size(); ++i) {
        if (!g_fids[i].used || g_fids[i].ino != ino) continue;
        g_fids[i].deleted = g_fids[i].deleted || deleted;
        found = true;
    }
    return found;
}

// After the last link is gone: those who have the file open keep it.
void drop_inode(Ext2Fs& fs, uint32_t ino, uint8_t raw[128]) {
    if (is_open(ino, true)) (void)fs.orphan_add(ino, raw);
    else {
        fs.forget_pages(ino);
        fs.release_inode(ino, raw);
    }
}

void close_file(Ext2Fs& fs, uint32_t fid) {
    if (!g_fids.open(fid)) return;
    const OpenFid f = g_fids[fid - 1u];
    g_fids.close(fid);
    if (f.deleted && !is_open(f.ino, false)) {
        fs.forget_pages(f.ino);
        fs.orphan_release(f.ino);
    }
}

int32_t make_hard_link(Ext2Fs& fs, abi::IoRing& ring, const usr::Client& who, const Walked& at, const Walked& to) {
    if (Ext2Fs::is_dir(at.node)) return abi::kErrPerm;
    if (!who.may_link(Ext2Fs::owner(at.node), at.node.type() == ext2::kSIfreg)) return abi::kErrPerm;
    uint8_t raw[128];
    __builtin_memcpy(raw, at.node.raw, sizeof(raw));
    const uint16_t links = rd_le16(raw + ext2::kInoLinksCount);
    if (links >= ext2::kLinkMax) return abi::kErrPerm;
    if (!fs.dir_add_entry(to.dir.ino, at.node.ino, to.name, to.len, dir_type(at.node.type())))
        return abi::kErrNoMem;
    wr_le16(raw + ext2::kInoLinksCount, static_cast<uint16_t>(links + 1u));
    wr_le32(raw + ext2::kInoCtime, read_rtc_epoch(ring));
    return fs.write_inode(at.node.ino, raw) ? abi::kErrOk : abi::kErrIo;
}

// "symlink <link> <target>", "chmod <octal> <file>" and "touch <file>" from .ctl
int32_t ctl_change(Ext2Fs& fs, abi::IoRing& ring, const usr::Client& who, const char* cmd, size_t clen) {
    const char* const end = cmd + clen;
    const char* p = cmd;
    auto word = [&](const char*& w) {
        while (p < end && *p == ' ') ++p;
        w = p;
        while (p < end && *p != ' ') ++p;
        return static_cast<size_t>(p - w);
    };
    const char *verb, *first;
    const size_t verb_len = word(verb), first_len = word(first);
    while (p < end && *p == ' ') ++p;
    const size_t rest = static_cast<size_t>(end - p);
    Walked at;
    if (first_len == 0) return abi::kErrInval;
    if (usr::str_eq(verb, verb_len, "symlink")) {
        if (rest == 0) return abi::kErrInval;
        const int32_t status = usr::may_create(fs, who, usr::walk_inside(fs, who, first, first_len, false, at), at);
        return status < 0 ? status : make_node(fs, ring, who, at, ext2::kSIflnk | 0777u, p, static_cast<uint32_t>(rest));
    }
    abi::FileAttributes a{};
    auto op = abi::FileControl::kSetTimes;
    if (usr::str_eq(verb, verb_len, "chmod")) {
        for (size_t i = 0; i < first_len; ++i) {
            if (first[i] < '0' || first[i] > '7') return abi::kErrInval;
            a.mode = (a.mode << 3 | static_cast<uint32_t>(first[i] - '0')) & 07777u;
        }
        if (rest == 0) return abi::kErrInval;
        op = abi::FileControl::kChmod;
    } else if (!usr::str_eq(verb, verb_len, "touch")) {
        return abi::kErrInval;
    }
    const bool touch = op == abi::FileControl::kSetTimes;
    const int32_t found = usr::walk_inside(fs, who, touch ? first : p, touch ? static_cast<size_t>(end - first) : rest, true, at);
    if (touch && found == abi::kErrNoEnt) {
        const int32_t status = usr::may_create(fs, who, found, at);
        return status < 0 ? status : make_node(fs, ring, who, at, ext2::kSIfreg | 0644u);
    }
    if (found < 0) return found;
    usr::Owner f = Ext2Fs::owner(at.node);
    const int32_t status = who.change(f, op, a);
    if (status < 0) return status;
    const uint32_t now = read_rtc_epoch(ring);
    Ext2Fs::set_owner(at.node.raw, f);
    wr_le32(at.node.raw + ext2::kInoCtime, now);
    if (touch) {
        wr_le32(at.node.raw + ext2::kInoAtime, now);
        wr_le32(at.node.raw + ext2::kInoMtime, now);
    }
    return fs.write_inode(at.node.ino, at.node.raw) ? abi::kErrOk : abi::kErrIo;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t task_id) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kExt2ShmBytes, 0, 100));
    char* shm_buf = shm_id > 0 ? reinterpret_cast<char*>(usr::shm_map(ring, static_cast<uint32_t>(shm_id), kExt2ShmBytes)) : nullptr;
    const int32_t run_shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kExt2RunBytes, 0, 104));
    const uintptr_t run_va = run_shm_id > 0 ? usr::shm_map(ring, static_cast<uint32_t>(run_shm_id), kExt2RunBytes) : 0;
    const bool run_ok = run_va != 0;

    static constexpr char kRoot[] = "/ext2";
    const usr::MountArgs args(ring);
    const char* const at = args.at ? args.at : kRoot;
    const bool tftp = args.dev && usr::volume::same(args.dev, "tftp", 5, false);
    char blk_path[usr::kDevicePath]{};
    const int32_t blk_fd = tftp ? -1 : args.open(ring, &blk_path);
    if (args.dev && blk_fd < 0 && !args.root) usr::exit(ring, 1);
    if (blk_fd >= 0 && !g_blk.init(ring, blk_path, args.open_flags(), blk_fd)) usr::exit(ring, 1);

    static Ext2Fs fs{};
    fs.ring = &ring;
    fs.blk_fd = blk_fd;
    fs.is_root = args.root;
    fs.at = at;
    fs.shm_id = static_cast<uint32_t>(shm_id);
    fs.shm_buf = shm_buf;
    fs.run_shm_id = run_ok ? static_cast<uint32_t>(run_shm_id) : 0u;
    fs.run_buf = run_ok ? reinterpret_cast<uint8_t*>(run_va) : nullptr;
    if (!fs.mount(args.rw, tftp) && !args.root && args.dev) usr::exit(ring, 1);

    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
        static_cast<uint32_t>(usr::cstr_len(at)), abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
        abi::kServeFileControl | abi::kServeMap | abi::kServeFsSpace | abi::kServeExec | abi::kServeOpenAt | (fs.read_only ? abi::kServeReadOnly : 0u), 102);
    usr::set_serve_fstype(serve, "ext2");
    if (usr::ring_call(ring, serve) < 0) usr::exit(ring, 1);

    bool clean = false, stale = false;
    const auto check_super = [&](int32_t fd) -> int32_t {
        if (g_use_mem_disk || fd < 0) return abi::kErrNotImpl;
        // BlkLink::io may reconnect
        // and replay writes, which a validation read must never do.
        auto rd = usr::make_sqe(abi::OpCode::kRead, fd, 0, 512, 0, 300);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = fs.shm_id;
        rd.offset = kSectorBounceOff;
        rd.aux[1] = ext2::kSuperOffset;
        const auto n = usr::call_service(ring, rd);
        stale = n == abi::kErrReset || n == abi::kErrInval;
        if (n != 512) return abi::kErrIo;
        const auto* sb = reinterpret_cast<const uint8_t*>(fs.shm_buf + kSectorBounceOff);
        const bool is64 = (fs.feature_incompat & ext2::kIncompat64Bit) != 0u;
        const uint64_t sb_blocks = static_cast<uint64_t>(rd_le32(sb + ext2::kSbBlocksCount)) |
                                   (is64 ? (static_cast<uint64_t>(rd_le32(sb + ext2::kSbBlocksCountHi)) << 32) : 0u);
        if (rd_le16(sb + ext2::kSbMagic) != ext2::kMagic ||
            sb_blocks != fs.blocks_count ||
            rd_le32(sb + ext2::kSbInodesCount) != fs.inodes_count ||
            rd_le32(sb + ext2::kSbLogBlockSize) != rd_le32(fs.sb_raw + ext2::kSbLogBlockSize) ||
            __builtin_memcmp(sb + ext2::kSbUuid, fs.sb_raw + ext2::kSbUuid, ext2::kUuidLen))
            return abi::kErrReset;
        return abi::kErrOk;
    };
    usr::PmHook pm;
    if (blk_fd >= 0) {
        char pm_name[24]{};
        size_t pn = usr::append_str(pm_name, 0, "05-ext2-");
        pn = usr::append_uint(pm_name, pn, static_cast<uint64_t>(task_id));
        pm_name[pn] = '\0';
        (void)pm.init(ring, pm_name);
    }

    usr::RecordLocks locks;
    usr::Vec<uint32_t> map_ids;
    abi::IpcMsg msg;
    abi::Sqe pending_reply{};
    bool has_reply = false;
    for (bool ending = false;;) {
        fs.journal.end_op();
        auto recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 103);
        fs.journal.ends_wait(recv);
        int32_t r = has_reply ? usr::ipc_reply_and_recv(ring, recv, &pending_reply) : usr::ring_call(ring, recv);
        has_reply = false;
        if (r == abi::kErrAgain) r = usr::ring_call(ring, recv);
        if (r <= 0) continue;
        if (pm.handle_checked(
                ring, msg,
                [&]() -> int32_t {
                    clean = fs.read_only || fs.fsync_all();
                    return abi::kErrOk;
                },
                [] { return abi::kErrOk; },
                [&] { return check_super(fs.blk_fd); },
                [&]() -> int32_t {
                    if (!stale) {
                        usr::sleep_ms(ring, 50);
                        return abi::kErrOk;
                    }
                    // Only resolve partition metadata. Never probe other disks for superblocks.
                    char path[usr::kDevicePath]{};
                    if (!clean || !args.dev || !usr::volume::same(args.dev, "PARTUUID=", 9, false) ||
                        !usr::find_volume(ring, args.dev, path) ||
                        !usr::volume::same(path, blk_path, usr::cstr_len(blk_path) + 1, false))
                        return abi::kErrReset;
                    return g_blk.reconnect_clean([&](int32_t fd) { return check_super(fd) == abi::kErrOk; })
                        ? abi::kErrOk : abi::kErrIo;
                })) {
            continue;
        }

        int32_t reply_status = abi::kErrOk;
        uint32_t fifo = 0, regular = 0;
        usr::StatReply stat;
        const uint32_t op = msg.op;
        const bool is_linked = (msg.reserved & abi::kIpcFlagLink) != 0;
        const bool use_last_fid = (msg.reserved & abi::kIpcFlagLastFid) != 0;
        usr::ClientChain* ch = (is_linked || use_last_fid) ? g_chains.get(msg.client_id) : nullptr;
        if (use_last_fid) {
            msg.fid = ch ? ch->fid : 0u;
        }

        const bool is_path_shm = (msg.reserved & abi::kIpcFlagPathShm) != 0;
        char* client_page = is_path_shm
            ? nullptr
            : usr::map_client_shm<kExt2ClientWindow>(ring, msg.shm_id, msg.shm_offset, msg.len);
        if (ch && ch->err < 0) {
            if (op == static_cast<uint32_t>(abi::OpCode::kClose) && use_last_fid &&
                g_fids.open(ch->fid)) {
                close_file(fs, ch->fid);
                ch->fid = 0;
            }
            reply_status = ch->err;
        } else if (!is_path_shm && msg.shm_id && !client_page) {
            reply_status = abi::kErrInval;
        } else if ((op == static_cast<uint32_t>(abi::OpCode::kMkdir) || op == static_cast<uint32_t>(abi::OpCode::kUnlink) ||
                    op == static_cast<uint32_t>(abi::OpCode::kRename) || op == static_cast<uint32_t>(abi::OpCode::kLink)) && !fs.begin_write()) {
            reply_status = abi::kErrPerm;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMap)) {
            map_ids.clear();
            if (!g_fids.open(msg.fid)) reply_status = abi::kErrBadFd;
            else {
                const auto& file = g_fids[msg.fid - 1];
                if (!file.readable || ((msg.file_offset & 1) && (!file.writable || !fs.begin_write()))) reply_status = abi::kErrPerm;
                else reply_status = fs.map_file(file.ino, msg, map_ids);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kAdvise)) {
            reply_status = fs.fsync_all() ? 0 : abi::kErrIo;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kUnmap)) {
            fs.flush_pages(true);
            continue;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            reply_status = open_file(fs, ring, msg, fifo, regular);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const uint32_t fid = msg.fid;
            if (msg.shm_id == 0 || !client_page) {
                reply_status = abi::kErrInval;
            } else if (fid == usr::kFsSpaceFid) {
                const char* source = g_use_mem_disk ? (g_tftp_disk ? "tftp" : "ramdisk") : args.dev;
                reply_status = usr::read_fs_space(msg, client_page,
                    {.blocks = fs.blocks_count, .free_blocks = fs.free_blocks_count,
                     .available_blocks = fs.free_blocks_count, .inodes = fs.inodes_count,
                     .free_inodes = fs.free_inodes_count, .block_size = fs.block_size, .type = ext2::kMagic}, source);
            } else if (fid == kStatFsFid) {
                char sbuf[96];
                const uint64_t used_b = (fs.blocks_count >= fs.free_blocks_count) ? (fs.blocks_count - fs.free_blocks_count) : 0u;
                const uint32_t used_i = (fs.inodes_count >= fs.free_inodes_count) ? (fs.inodes_count - fs.free_inodes_count) : 0u;
                const size_t sp = usr::fmt_buf(sbuf, "blocks=%llu/%llu inodes=%u/%u blksize=%u\n",
                                               static_cast<unsigned long long>(used_b), static_cast<unsigned long long>(fs.blocks_count),
                                               used_i, fs.inodes_count, fs.block_size);
                reply_status = static_cast<int32_t>(usr::read_slice(sbuf, sp, msg.file_offset, client_page + msg.shm_offset, msg.len));
            } else if (fid == kCtlFid) {
                reply_status = static_cast<int32_t>(usr::read_slice(g_ctl_resp, usr::cstr_len(g_ctl_resp), msg.file_offset,
                                                                    client_page + msg.shm_offset, msg.len));
            } else if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                uint8_t ino_raw[128];
                if (!fs.read_inode(g_fids[fid - 1].ino, ino_raw)) {
                    reply_status = abi::kErrIo;
                } else {
                    const uint16_t mode = rd_le16(ino_raw + ext2::kInoMode);
                    char* dst = client_page;
                    if ((mode & ext2::kSIfmt) == ext2::kSIfdir) {
                        reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                            return fs.list_dir(ino_raw, out) ? abi::kErrOk : abi::kErrIo;
                        });
                    } else {
                        reply_status = fs.read_file(ino_raw, msg.file_offset, dst + msg.shm_offset, msg.len,
                                                    g_fids[fid - 1].next_off, msg.shm_id, msg.shm_offset, g_fids[fid - 1].ino);
                        if (reply_status > 0) fs.mapped_io(g_fids[fid - 1].ino, msg.file_offset, reply_status,
                                                           dst + msg.shm_offset, nullptr);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFtruncate)) {
            const uint32_t fid = msg.fid;
            uint8_t raw[128];
            if (!g_fids.open(fid) || !g_fids[fid - 1].writable) {
                reply_status = abi::kErrBadFd;
            } else if (!fs.begin_write()) {
                reply_status = abi::kErrPerm;
            } else {
                const uint32_t ino = g_fids[fid - 1].ino;
                if (!fs.read_inode(ino, raw) || (rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) != ext2::kSIfreg) {
                    reply_status = abi::kErrInval;
                } else {
                    const uint64_t old = Ext2Fs::size_of(raw);
                    if (!fs.resize_inode(raw, msg.file_offset, ino)) {
                        fs.settle_released(false);
                        reply_status = abi::kErrNotImpl;
                        goto send_reply;
                    }
                    if (!fs.pages.empty()) {
                        if (old > msg.file_offset) {
                            const uint64_t end = (old + fs.page_size - 1u) & ~(static_cast<uint64_t>(fs.page_size) - 1u);
                            fs.mapped_io(ino, msg.file_offset, static_cast<size_t>(end - msg.file_offset), nullptr, nullptr);
                        } else if (msg.file_offset > old) {
                            fs.mapped_io(ino, old, static_cast<size_t>(msg.file_offset - old), nullptr, nullptr);
                        }
                    }
                    if (msg.client_uid != 0u) {
                        uint16_t mode = rd_le16(raw + ext2::kInoMode);
                        usr::strip_suid_sgid(mode);
                        wr_le16(raw + ext2::kInoMode, mode);
                    }
                    const RtcTime ts = read_rtc_time(ring);
                    wr_le32(raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
                    wr_le32(raw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
                    const bool written = fs.write_inode_ex(ino, raw, Ext2Fs::kTimeMtime | Ext2Fs::kTimeCtime, &ts);
                    fs.settle_released(written);
                    if (!written) reply_status = abi::kErrReset;
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            const uint32_t fid = msg.fid;
            if (fid == kCtlFid) {
                const char* src = client_page ? client_page + msg.shm_offset : msg.data;
                const size_t avail_len = client_page ? msg.len : sizeof(msg.data);
                char cmd[128]{};
                size_t clen = (msg.len < avail_len) ? msg.len : avail_len;
                if (clen > sizeof(cmd) - 1) clen = sizeof(cmd) - 1;
                for (size_t i = 0; i < clen; ++i) cmd[i] = src[i];
                while (clen > 0 && (cmd[clen - 1] == '\n' || cmd[clen - 1] == '\r')) --clen;
                cmd[clen] = '\0';
                bool ok_ctl = false;
                bool custom_resp = false;
                bool perm_denied = false;
                bool io_error = false;
                bool busy = false;
                const usr::Client who(ring, msg);
                if (usr::starts_with(cmd, clen, "sync")) {
                    if (!abi::client_root(msg)) perm_denied = true;
                    else ok_ctl = fs.fsync_all(), io_error = !ok_ctl;
                } else if (usr::str_eq(cmd, clen, "unmount")) {
                    // Only init can give up the root volume during an orderly reboot, which programs from it do not hinder.
                    bool in_use = !fs.pages.empty() || (args.root && msg.client_id != 0) || !args.dev;
                    for (size_t i = 0; i < g_fids.size(); ++i) in_use |= g_fids[i].used && !(args.root && g_fids[i].exec);
                    if (!abi::client_root(msg)) perm_denied = true;
                    else if (in_use) busy = true;
                    else ending = ok_ctl = fs.unmount(), io_error = !ok_ctl;
                } else if (usr::starts_with(cmd, clen, "readlink ")) {
                    Walked at;
                    if (usr::walk_inside(fs, who, cmd + 9, clen - 9, false, at) == abi::kErrOk &&
                        rd_le32(at.node.raw + ext2::kInoSize) < sizeof(g_ctl_resp)) {
                        const int32_t n = fs.read_link(at.node.raw, g_ctl_resp, sizeof(g_ctl_resp) - 1);
                        if (n > 0) {
                            g_ctl_resp[n] = '\0';
                            ok_ctl = custom_resp = true;
                        }
                    }
                } else if (usr::starts_with(cmd, clen, "stat ")) {
                    const char* p = cmd + 5;
                    while (*p == ' ') ++p;
                    Walked at;
                    if (*p != '\0' && usr::walk_inside(fs, who, p, usr::cstr_len(p), true, at) == abi::kErrOk) {
                        const uint8_t* const raw = at.node.raw;
                        const uint16_t mode = rd_le16(raw + ext2::kInoMode) & 0x0FFFu;
                        (void)usr::fmt_buf(g_ctl_resp, "mode=0%u%u%u%u ino=%u nlink=%u size=%u mtime=%u\n",
                                           (mode >> 9) & 7u, (mode >> 6) & 7u, (mode >> 3) & 7u, mode & 7u, at.node.ino,
                                           static_cast<unsigned>(rd_le16(raw + ext2::kInoLinksCount)),
                                           rd_le32(raw + ext2::kInoSize), rd_le32(raw + ext2::kInoMtime));
                        ok_ctl = custom_resp = true;
                    }
                } else if (!fs.begin_write()) { // the others below change something
                    perm_denied = true;
                } else {
                    const int32_t status = ctl_change(fs, ring, who, cmd, clen);
                    ok_ctl = status == abi::kErrOk;
                    perm_denied = status == abi::kErrPerm;
                }
                if (!custom_resp) {
                    g_ctl_resp[0] = ok_ctl ? 'o' : 'e';
                    g_ctl_resp[1] = ok_ctl ? 'k' : 'r';
                    g_ctl_resp[2] = ok_ctl ? '\n' : 'r';
                    g_ctl_resp[3] = ok_ctl ? '\0' : '\n';
                    g_ctl_resp[4] = '\0';
                }
                reply_status = perm_denied ? abi::kErrPerm
                             : busy        ? abi::kErrBusy
                             : io_error    ? abi::kErrIo
                             : ok_ctl      ? static_cast<int32_t>(msg.len)
                                           : abi::kErrInval;
            } else if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else if (!g_fids[fid - 1].writable || !fs.begin_write()) {
                reply_status = abi::kErrPerm;
            } else {
                const uint32_t ino = g_fids[fid - 1].ino;
                uint8_t ino_raw[128];
                if (!fs.read_inode(ino, ino_raw)) {
                    reply_status = abi::kErrNoEnt;
                } else if ((rd_le16(ino_raw + ext2::kInoMode) & ext2::kSIfmt) != ext2::kSIfreg) {
                    reply_status = abi::kErrInval;
                } else {
                    const char* src = client_page ? client_page + msg.shm_offset : msg.data;
                    size_t wlen = msg.len;
                    if (!client_page && wlen > sizeof(msg.data)) {
                        wlen = sizeof(msg.data);
                    }
                    const uint64_t old_size = Ext2Fs::size_of(ino_raw);
                    const uint64_t foff = (msg.reserved & abi::kIpcFlagAppend) ? old_size : msg.file_offset;
                    reply_status = fs.write_file(ino, ino_raw, foff, src, wlen,
                                                 client_page ? msg.shm_id : 0u, client_page ? msg.shm_offset : 0u);
                    if (reply_status > 0 && msg.client_uid != 0u) {
                        const uint16_t orig = rd_le16(ino_raw + ext2::kInoMode);
                        uint16_t mode = orig;
                        usr::strip_suid_sgid(mode);
                        if (mode != orig) {
                            wr_le16(ino_raw + ext2::kInoMode, mode);
                            const RtcTime ts = read_rtc_time(ring);
                            wr_le32(ino_raw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
                            (void)fs.write_inode_ex(ino, ino_raw, Ext2Fs::kTimeCtime, &ts);
                        }
                    }
                    if (reply_status > 0 && !fs.pages.empty()) {
                        if (foff > old_size) fs.mapped_io(ino, old_size, static_cast<size_t>(foff - old_size), nullptr, nullptr);
                        fs.mapped_io(ino, foff, reply_status, nullptr, src);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFileControl)) {
            reply_status = file_control(fs, locks, ring, msg);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose) || op == static_cast<uint32_t>(abi::OpCode::kDropLocks)) {
            const uint32_t fid = msg.fid;
            if (g_fids.open(fid)) usr::drop_locks(locks, g_fids[fid - 1].ino, msg.client_id);
            if (op == static_cast<uint32_t>(abi::OpCode::kClose)) close_file(fs, fid);
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir)) {
            const usr::IpcPathView pv(ring, msg);
            const usr::Client who(ring, msg);
            Walked at;
            reply_status = usr::may_create(fs, who, walk(fs, who, pv, false, at), at);
            if (reply_status == abi::kErrOk) {
                const uint32_t parent_ino = at.dir.ino;
                const uint32_t nino = fs.alloc_inode(true, parent_ino);
                const uint64_t blk = (nino != 0) ? fs.alloc_block() : 0;
                if (nino == 0 || blk == 0) {
                    if (blk != 0) fs.free_block(blk);
                    if (nino != 0) fs.free_inode(nino, true);
                    reply_status = abi::kErrNoMem;
                } else {
                    uint8_t raw[128]{};
                    const RtcTime ts = read_rtc_time(ring);
                    const uint32_t now = static_cast<uint32_t>(ts.sec);
                    wr_le16(raw + ext2::kInoMode, ext2::kSIfdir);
                    Ext2Fs::set_owner(raw, who.creates(Ext2Fs::owner(at.dir), abi::creation_mode(msg.file_offset, 0755u), true));
                    wr_le32(raw + ext2::kInoSize, fs.block_size);
                    wr_le32(raw + ext2::kInoAtime, now);
                    wr_le32(raw + ext2::kInoCtime, now);
                    wr_le32(raw + ext2::kInoMtime, now);
                    wr_le16(raw + ext2::kInoLinksCount, 2u);     // i_links_count = 2 (. and parent)
                    fs.add_inode_blocks(raw, 1);
                    if (fs.is_ext4) {
                        Ext2Fs::ext4_init_inode_extents(raw);
                        fs.set_inode_block(nino, raw, 0, blk);
                    } else {
                        wr_le32(raw + ext2::kInoBlock, static_cast<uint32_t>(blk));
                    }
                    uint8_t* dbuf = fs.cache_acquire_for_write(blk, false);
                    if (dbuf) {
                        __builtin_memset(dbuf, 0, fs.block_size);
                        wr_le32(dbuf + 0, nino); wr_le16(dbuf + 4, 12); dbuf[6] = 1; dbuf[7] = 2; dbuf[8] = '.';
                        wr_le32(dbuf + 12, parent_ino);
                        const uint32_t dir_lim = fs.dir_leaf_limit();
                        wr_le16(dbuf + 16, static_cast<uint16_t>(dir_lim - 12u));
                        dbuf[18] = 2; dbuf[19] = 2; dbuf[20] = '.'; dbuf[21] = '.';
                        fs.stamp_dir_block(nino, raw, dbuf);
                    }
                    const uint8_t tmask = Ext2Fs::kTimeAtime | Ext2Fs::kTimeMtime | Ext2Fs::kTimeCtime | Ext2Fs::kTimeCrtime;
                    if (!dbuf || !fs.write_inode_ex(nino, raw, tmask, &ts) ||
                        !fs.dir_add_entry(parent_ino, nino, at.name, at.len, ext2::kFtDir)) {
                        fs.free_block(blk);
                        fs.free_inode(nino, true);
                        reply_status = abi::kErrNoMem;
                    } else {
                        fs.adjust_parent_links(parent_ino, 1);
                    }
                    fs.flush_super_and_gd();
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kUnlink)) {
            const usr::IpcPathView pv(ring, msg);
            const usr::Client who(ring, msg);
            Walked at;
            uint32_t rem_ino = 0;
            reply_status = usr::may_remove(fs, who, walk(fs, who, pv, false, at), at, msg.file_offset);
            if (reply_status == abi::kErrOk) {
                const uint32_t parent_ino = at.dir.ino;
                if (Ext2Fs::is_dir(at.node) && !fs.dir_is_empty(at.node.ino)) {
                    reply_status = abi::kErrNotEmpty;
                } else if (!fs.dir_remove_entry(parent_ino, at.name, at.len, &rem_ino)) {
                    reply_status = abi::kErrNoEnt;
                } else {
                uint8_t raw[128];
                if (fs.read_inode(rem_ino, raw)) {
                    const uint16_t rmode = rd_le16(raw + ext2::kInoMode);
                    const uint16_t rnlink = rd_le16(raw + ext2::kInoLinksCount);
                    const bool is_dir = ((rmode & ext2::kSIfmt) == ext2::kSIfdir);
                    if (!is_dir && rnlink > 1u) {
                        wr_le16(raw + ext2::kInoLinksCount, static_cast<uint16_t>(rnlink - 1u));
                        wr_le32(raw + ext2::kInoCtime, read_rtc_epoch(ring));
                        fs.write_inode(rem_ino, raw);
                    } else {
                        drop_inode(fs, rem_ino, raw);
                        if (is_dir) {
                            fs.adjust_parent_links(parent_ino, -1);
                            fs.flush_super_and_gd();
                        }
                    }
                }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kLink)) {
            const usr::IpcRenamePaths paths(ring, msg);
            reply_status = abi::kErrInval;
            if (paths.ok()) {
                const usr::Client who(ring, msg);
                Walked from, to;
                int32_t to_found = 0;
                reply_status = usr::walk_rename(fs, who, paths.src(), paths.slen(), paths.dst(), paths.dlen(), from, to, to_found);
                if (reply_status == abi::kErrOk) reply_status = usr::may_create(fs, who, to_found, to);
                if (reply_status == abi::kErrOk) reply_status = make_hard_link(fs, ring, who, from, to);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRename)) {
            usr::IpcRenamePaths rp(ring, msg);
            if (!rp.ok()) {
                reply_status = abi::kErrInval;
                goto send_reply;
            }
            const usr::Client who(ring, msg);
            Walked from, to;
            int32_t to_found = 0;
            const int32_t found = usr::walk_rename(fs, who, rp.src(), rp.slen(), rp.dst(), rp.dlen(), from, to, to_found);
            reply_status = usr::may_rename(fs, who, found, from, to_found, to);
            if (reply_status == abi::kErrOk) {
                const uint32_t ino = from.node.ino, sp = from.dir.ino, dp = to.dir.ino;
                {
                    const uint16_t type = from.node.type();
                    const uint8_t ftype = dir_type(type);
                    if (ftype == 2u && sp != dp) {
                        // A directory must not move below itself: walk the destination's ancestors to the root.
                        uint32_t up = dp;
                        for (uint32_t depth = 0; up != 2u && depth < 4096u; ++depth) {
                            if (up == ino) break;
                            up = fs.dir_lookup(up, "..", 2);
                            if (up == 0) break;
                        }
                        if (up != 2u || dp == ino) {
                            reply_status = abi::kErrInval;
                            goto send_reply;
                        }
                    }
                    const uint32_t old_dst = to_found == abi::kErrOk ? to.node.ino : 0u;
                    if (old_dst == ino) goto send_reply;
                    bool odir = false;
                    uint8_t old_ftype = 0;
                    uint32_t rem_ino = 0;
                    if (old_dst != 0) {
                        const uint16_t otype = to.node.type();
                        odir = otype == ext2::kSIfdir;
                        old_ftype = dir_type(otype);
                        if (odir != (ftype == 2u) || (odir && !fs.dir_is_empty(old_dst))) {
                            reply_status = odir != (ftype == 2u) ? abi::kErrInval : abi::kErrNotEmpty;
                            goto send_reply;
                        }
                        if (!fs.dir_remove_entry(dp, to.name, to.len, &rem_ino)) {
                            reply_status = abi::kErrNoEnt;
                            goto send_reply;
                        }
                    }
                    uint32_t moved_ino = 0;
                    if (!fs.dir_add_entry(dp, ino, to.name, to.len, ftype)) {
                        if (old_dst != 0) (void)fs.dir_add_entry(dp, rem_ino, to.name, to.len, old_ftype);
                        reply_status = abi::kErrNoMem;
                    } else if (!fs.dir_remove_entry(sp, from.name, from.len, &moved_ino)) {
                        (void)fs.dir_remove_entry(dp, to.name, to.len, &moved_ino);
                        if (old_dst != 0) (void)fs.dir_add_entry(dp, rem_ino, to.name, to.len, old_ftype);
                        reply_status = abi::kErrInval;
                    } else {
                        if (old_dst != 0) {
                            uint8_t* const oraw = to.node.raw;
                            const uint16_t onlink = rd_le16(oraw + ext2::kInoLinksCount);
                            if (!odir && onlink > 1u) {
                                wr_le16(oraw + ext2::kInoLinksCount, static_cast<uint16_t>(onlink - 1u));
                                fs.write_inode(rem_ino, oraw);
                            } else {
                                drop_inode(fs, rem_ino, oraw);
                                // Removing a directory drops its ".." link even for a same-parent rename.
                                if (odir) fs.adjust_parent_links(dp, -1);
                            }
                        }
                        if (ftype == 2u && sp != dp) {
                            // Cross-directory move of a subdirectory: update ".." and parent link counts.
                            fs.dir_set_dotdot(ino, dp);
                            fs.adjust_parent_links(sp, -1);
                            fs.adjust_parent_links(dp, 1);
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat) && msg.fid == kCtlFid) {
            reply_status = 4 << 28;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            const usr::IpcPathView pv(ring, msg);
            Walked at;
            uint8_t* const raw = at.node.raw;
            if (msg.fid == 0) reply_status = walk(fs, usr::Client(ring, msg), pv, !(msg.file_offset & abi::kStatNoFollow), at);
            else if (!g_fids.open(msg.fid) || !fs.read_inode(g_fids[msg.fid - 1].ino, raw)) reply_status = abi::kErrNoEnt;
            if (reply_status < 0) {
                // no such file, or not for this client
            } else {
                const uint16_t mode = rd_le16(raw + ext2::kInoMode);
                const uint16_t type = mode & ext2::kSIfmt;
                const uint32_t kind = type == ext2::kSIfdir ? 2u : type == ext2::kSIflnk ? 3u : type == ext2::kSIfifo ? 5u : 1u;
                reply_status = stat.status(kind, Ext2Fs::size_of(raw));
            }
        } else {
            reply_status = abi::kErrNotImpl;
        }

    send_reply:
        if (fs.trim_count) fs.flush_trim();
        if (ch && ch->err == 0 && is_linked) {
            if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
                if (reply_status >= 0) ch->fid = static_cast<uint32_t>(reply_status);
                else ch->err = reply_status;
            } else if (reply_status < 0) {
                ch->err = reply_status;
            }
        }
        if (ch && !is_linked) {
            ch->fid = 0;
            ch->err = 0;
        }

        auto reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(reply_status), 104);
        if (op == static_cast<uint32_t>(abi::OpCode::kMap) && reply_status == 0) {
            reply.addr = reinterpret_cast<uintptr_t>(map_ids.data());
            reply.len = static_cast<uint32_t>(map_ids.size());
        }
        if (fifo || regular) {
            reply.aux[0] = fifo ? abi::kReplyFifo : abi::kReplyRegular;
            reply.aux[1] = fifo ? fifo : regular;
        }
        stat.put(reply);
        usr::reply_link(reply);
        if (ending || op == static_cast<uint32_t>(abi::OpCode::kMap)) {
            usr::ring_call(ring, reply);
            if (op == static_cast<uint32_t>(abi::OpCode::kMap) && reply_status < 0) fs.flush_pages(true);
            if (ending) usr::exit(ring, 0);
        } else {
            pending_reply = reply;
            has_reply = true;
        }
    }
}
