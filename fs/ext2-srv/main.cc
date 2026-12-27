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
#include "abi/endian.h"
#include "fs/ext2.h"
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

uint32_t read_rtc_epoch(abi::IoRing& ring) {
    static uint32_t s_cached_epoch = 0;
    if (s_cached_epoch != 0) return s_cached_epoch;
    const int32_t fd = usr::p9_open(ring, "/dev/rtc", abi::kOpenRead);
    if (fd < 0) {
        s_cached_epoch = 1767225600u;
        return s_cached_epoch;
    }
    char buf[64]{};
    const int32_t n = usr::p9_read(ring, fd, buf, sizeof(buf) - 1);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 206));
    if (n <= 0) {
        s_cached_epoch = 1767225600u;
        return s_cached_epoch;
    }
    buf[n] = '\0';
    size_t i = (n >= 6 && usr::starts_with(buf, static_cast<size_t>(n), "epoch=")) ? 6u : 0u;
    uint32_t v = 0;
    for (; buf[i] >= '0' && buf[i] <= '9'; ++i) {
        v = v * 10u + static_cast<uint32_t>(buf[i] - '0');
    }
    s_cached_epoch = (v > 0) ? v : 1767225600u;
    return s_cached_epoch;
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

bool blk_write_sector(abi::IoRing& ring, int32_t blk_fd, uint32_t shm_id, char* shm_buf,
                      uint32_t part_sector, const uint8_t in[512]) {
    if (g_use_mem_disk) {
        const size_t max_sec = mem_disk_bytes() / 512u;
        if (part_sector >= max_sec) return false;
        uint8_t* base = g_tftp_disk ? g_tftp_disk : g_mem_disk;
        if (!base) return false;
        uint8_t* dst = base + static_cast<size_t>(part_sector) * 512;
        for (size_t i = 0; i < 512; ++i) dst[i] = in[i];
        return true;
    }
    constexpr uint32_t kWriteOff = kSectorBounceOff + 512u;
    for (size_t i = 0; i < 512; ++i) shm_buf[kWriteOff + i] = static_cast<char>(in[i]);
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(blk_fd), 0, 512, 0, 301);
    wr.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply; // the answer tells of errors, and that the buffer is free
    wr.aux[0] = shm_id;
    wr.offset = kWriteOff;
    wr.aux[1] = static_cast<uint64_t>(part_sector) << 9;
    (void)ring;
    if (g_blk.io(wr, in) < 0) return false;
    // Sync barrier against blk-srv before reusing SHM slot.
    abi::Sqe sync = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd), 0, 0, 0, 302);
    sync.flags = abi::kSqeFlagShm;
    sync.aux[0] = shm_id;
    sync.offset = 0;
    return g_blk.flush(sync) >= 0;
}

struct Ext2Fs {
    abi::IoRing* ring;
    struct BlockRun { uint32_t blk, n; };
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
    uint32_t blocks_count;
    uint32_t inodes_count;
    uint32_t free_blocks_count;
    uint32_t free_inodes_count;
    uint32_t first_data_block;
    uint32_t blocks_per_group;
    uint32_t inodes_per_group;
    uint16_t inode_size;
    uint16_t desc_size;
    uint32_t num_groups;
    uint32_t feature_incompat;
    uint32_t feature_ro_compat;
    uint32_t csum_seed;
    uint16_t want_extra_isize;
    bool     is_ext4;
    bool     has_metadata_csum;
    const char* read_only; // why nothing may be written, or nullptr
    bool     orphans_released;

    // Group 0 cached counters (kept in sync with gd_raw for statfs/compat).
    uint32_t bg_block_bitmap;
    uint32_t bg_inode_bitmap;
    uint32_t bg_inode_table;
    uint16_t bg_free_blocks;
    uint16_t bg_free_inodes;

    uint8_t  sb_raw[1024];
    uint8_t* gd_raw;
    uint32_t gd_blocks;
    size_t   gd_map_bytes;
    bool     sb_gd_dirty;
    bool     trim_disabled;
    uint32_t trim_start;
    uint32_t trim_count;
    uint32_t alloc_hint_group;
    uint32_t alloc_hint_bit;

    struct InodeRaw {
        uint8_t raw[128];
    };
    usr::BlockLruCache blk_cache;
    usr::LruCache<uint32_t, InodeRaw> inode_cache;
    ext2::Journal<Ext2Fs> journal;

    uint32_t gd_block_bitmap(uint32_t g) const { return rd_le32(gd_raw + static_cast<size_t>(g) * desc_size + ext2::kGdBlockBitmap); }
    uint32_t gd_inode_bitmap(uint32_t g) const { return rd_le32(gd_raw + static_cast<size_t>(g) * desc_size + ext2::kGdInodeBitmap); }
    uint32_t gd_inode_table(uint32_t g)  const { return rd_le32(gd_raw + static_cast<size_t>(g) * desc_size + ext2::kGdInodeTable); }
    uint16_t gd_free_blocks(uint32_t g)  const { return rd_le16(gd_raw + static_cast<size_t>(g) * desc_size + ext2::kGdFreeBlocksCount); }
    uint16_t gd_free_inodes(uint32_t g)  const { return rd_le16(gd_raw + static_cast<size_t>(g) * desc_size + ext2::kGdFreeInodesCount); }
    uint16_t gd_used_dirs(uint32_t g)    const { return rd_le16(gd_raw + static_cast<size_t>(g) * desc_size + ext2::kGdUsedDirsCount); }
    void set_gd_free_blocks(uint32_t g, uint16_t v) { wr_le16(gd_raw + static_cast<size_t>(g) * desc_size + ext2::kGdFreeBlocksCount, v); if (g == 0) bg_free_blocks = v; }
    void set_gd_free_inodes(uint32_t g, uint16_t v) { wr_le16(gd_raw + static_cast<size_t>(g) * desc_size + ext2::kGdFreeInodesCount, v); if (g == 0) bg_free_inodes = v; }
    void set_gd_used_dirs(uint32_t g, uint16_t v)   { wr_le16(gd_raw + static_cast<size_t>(g) * desc_size + ext2::kGdUsedDirsCount, v); }

    uint64_t disk_offset(uint32_t blk) const { return static_cast<uint64_t>(blk) * block_size; }
    uint32_t run_blocks() const { return kExt2RunBytes / block_size; }
    // Whether the current content of a block is in its place on the disk, for transfers past the cache
    bool only_on_disk(uint32_t blk) { return blk_cache.peek(blk) == usr::kCacheNil && !journal.moved(blk); }

    bool blk_io_direct(bool is_write, uint32_t blk, uint8_t* buf) {
        const int done = journal.io(is_write, blk, buf);
        return done ? done > 0 : blk_io_home(is_write, blk, buf);
    }

    bool blk_io_home(bool is_write, uint32_t blk, uint8_t* buf) {
        if (g_use_mem_disk) {
            const size_t max_blk = mem_disk_bytes() / block_size;
            if (blk >= max_blk) return false;
            uint8_t* base = g_tftp_disk ? g_tftp_disk : g_mem_disk;
            if (!base) return false;
            uint8_t* mem = base + static_cast<size_t>(blk) * block_size;
            if (is_write) {
                for (size_t i = 0; i < block_size; ++i) mem[i] = buf[i];
            } else {
                for (size_t i = 0; i < block_size; ++i) buf[i] = mem[i];
            }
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

    uint8_t* cache_get(uint32_t blk, uint32_t* slot_out = nullptr) {
        if (!blk_cache.ready()) return nullptr;
        uint32_t s = blk_cache.lookup(blk);
        if (s != usr::kCacheNil) {
            if (slot_out) *slot_out = s;
            return blk_cache.slot_data(s);
        }
        s = blk_cache.insert_or_acquire(blk, [&](uint64_t old_blk, uint8_t* old_data) {
            return blk_io_direct(true, static_cast<uint32_t>(old_blk), old_data);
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
    bool blk_read_run(uint32_t blk, uint32_t n) {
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
    const uint8_t* cache_get_file(const uint8_t ino_raw[128], uint32_t lbn, uint32_t phys, uint32_t end_lbn) {
        if (!blk_cache.ready() || !only_on_disk(phys)) return cache_get(phys);
        if (!run_buf || g_use_mem_disk) {
            const uint32_t max_run = kExt2RunBytes / block_size;
            uint32_t n = 1;
            uint32_t next;
            while (n < max_run && lbn + n <= end_lbn && get_inode_block(ino_raw, lbn + n, next) &&
                   next == phys + n && only_on_disk(next)) {
                ++n;
            }
            if (n > 1 && blk_read_run(phys, n)) {
                for (uint32_t i = 0; i < n; ++i) {
                    const uint32_t s = blk_cache.insert_or_acquire(phys + i, [&](uint64_t old_blk, uint8_t* old_data) {
                        return blk_io_direct(true, static_cast<uint32_t>(old_blk), old_data);
                    });
                    if (s == usr::kCacheNil) break;
                    __builtin_memcpy(blk_cache.slot_data(s), run_buf + static_cast<size_t>(i) * block_size, block_size);
                }
            }
            return cache_get(phys);
        }

        constexpr size_t kMaxExtents = abi::kRingCapacity - 1u;
        struct ExtentRun {
            uint32_t phys_start;
            uint32_t count;
            uint32_t shm_off;
        };
        ExtentRun runs[kMaxExtents]{};
        usr::BlkBatchReq breqs[kMaxExtents]{};
        size_t nruns = 0;
        uint32_t total_blocks = 0;
        const uint32_t max_blocks = kExt2RunBytes / block_size;

        uint32_t cur_lbn = lbn;
        uint32_t cur_phys = phys;
        while (nruns < kMaxExtents && total_blocks < max_blocks && cur_lbn <= end_lbn) {
            uint32_t run_n = 1u;
            uint32_t next_phys = 0;
            while (total_blocks + run_n < max_blocks && cur_lbn + run_n <= end_lbn &&
                   get_inode_block(ino_raw, cur_lbn + run_n, next_phys) &&
                   next_phys == cur_phys + run_n && only_on_disk(next_phys)) {
                ++run_n;
            }
            const uint32_t shm_off = total_blocks * block_size;
            const uint32_t bytes = run_n * block_size;
            runs[nruns] = ExtentRun{cur_phys, run_n, shm_off};
            breqs[nruns] = usr::BlkBatchReq{false, shm_off, disk_offset(cur_phys), bytes};
            ++nruns;
            total_blocks += run_n;
            cur_lbn += run_n;
            if (cur_lbn > end_lbn) break;
            if (!get_inode_block(ino_raw, cur_lbn, cur_phys) || cur_phys == 0 || !only_on_disk(cur_phys)) {
                break;
            }
        }

        if (total_blocks > 1u && g_blk.batch(run_shm_id, run_buf, breqs, nruns)) {
            for (size_t r = 0; r < nruns; ++r) {
                for (uint32_t i = 0; i < runs[r].count; ++i) {
                    const uint32_t s = blk_cache.insert_or_acquire(runs[r].phys_start + i, [&](uint64_t old_blk, uint8_t* old_data) {
                        return blk_io_direct(true, static_cast<uint32_t>(old_blk), old_data);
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
    uint8_t* cache_acquire_for_write(uint32_t blk, bool load_existing, bool file_data = false) {
        if (!blk_cache.ready()) return nullptr;
        bool existed = false;
        const uint32_t s = blk_cache.insert_or_acquire(blk, [&](uint64_t old_blk, uint8_t* old_data) {
            return blk_io_direct(true, static_cast<uint32_t>(old_blk), old_data);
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

    bool read_block(uint32_t blk, uint8_t* out) {
        const uint8_t* p = cache_get(blk);
        if (!p) return false;
        for (size_t i = 0; i < block_size; ++i) out[i] = p[i];
        return true;
    }

    bool write_block(uint32_t blk, const uint8_t* in, bool file_data = false) {
        uint8_t* dst = cache_acquire_for_write(blk, false, file_data);
        if (!dst) return false;
        if (in != dst) {
            for (size_t i = 0; i < block_size; ++i) dst[i] = in[i];
        }
        return true;
    }

    uint32_t inode_csum_seed(uint32_t ino, const uint8_t raw[128]) const {
        const uint32_t ino_le = abi::cpu_to_le32(ino);
        uint32_t c = usr::crc32c(csum_seed, &ino_le, 4);
        return usr::crc32c(c, raw + ext2::kInoGeneration, 4);
    }

    void stamp_gd_csum(uint32_t g) {
        if (!has_metadata_csum || g >= num_groups) return;
        uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
        const uint32_t g_le = abi::cpu_to_le32(g);
        uint32_t c = usr::crc32c(csum_seed, &g_le, 4);
        c = usr::crc32c(c, gd, ext2::kGdChecksum);
        const uint16_t z = 0;
        c = usr::crc32c(c, &z, 2);
        if (desc_size > ext2::kGdChecksum + 2u) {
            c = usr::crc32c(c, gd + ext2::kGdChecksum + 2u, desc_size - ext2::kGdChecksum - 2u);
        }
        wr_le16(gd + ext2::kGdChecksum, static_cast<uint16_t>(c & 0xFFFFu));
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

    void stamp_extent_block(uint32_t ino, const uint8_t ino_raw[128], uint8_t* ebuf) const {
        if (!has_metadata_csum || block_size < 4u) return;
        const uint32_t c = usr::crc32c(inode_csum_seed(ino, ino_raw), ebuf, block_size - 4u);
        wr_le32(ebuf + block_size - 4u, c);
    }

    uint32_t super_block() const { return block_size == 1024u ? 1u : 0u; }
    uint32_t super_in_block() const { return ext2::kSuperOffset % block_size; }
    void stamp_super(uint8_t* sb) const {
        if (has_metadata_csum) wr_le32(sb + ext2::kSbChecksum, usr::crc32c(~0u, sb, ext2::kSbChecksum));
    }

    // With a journal, the counters become part of the transaction when it is committed.
    bool flush_super_and_gd(bool commit = false) {
        if (read_only) return false;
        if (commit && !sb_gd_dirty) return true;
        if (journal.active() && !commit) return sb_gd_dirty = true;
        wr_le32(sb_raw + ext2::kSbFreeBlocksCount, free_blocks_count);
        wr_le32(sb_raw + ext2::kSbFreeInodesCount, free_inodes_count);
        stamp_super(sb_raw);
        if (has_metadata_csum) for (uint32_t g = 0; g < num_groups; ++g) stamp_gd_csum(g);
        if (block_size == 1024u) {
            if (!write_block(1u, sb_raw)) return false;
        } else if (commit) {
            uint8_t* block = cache_acquire_for_write(super_block(), true);
            if (!block) return false;
            __builtin_memcpy(block + super_in_block(), sb_raw, sizeof(sb_raw));
        } else {
            if (!blk_write_sector(*ring, blk_fd, shm_id, shm_buf, ext2::kSuperOffset / 512u, sb_raw) ||
                !blk_write_sector(*ring, blk_fd, shm_id, shm_buf, ext2::kSuperOffset / 512u + 1u, sb_raw + 512)) {
                return false;
            }
        }
        const uint32_t gd_blk = (block_size == 1024u) ? 2u : 1u;
        sb_gd_dirty = false;
        for (uint32_t b = 0; b < gd_blocks; ++b) {
            const uint8_t* now = gd_raw + static_cast<size_t>(b) * block_size;
            if (commit) {
                const uint8_t* before = cache_get(gd_blk + b);
                if (before && __builtin_memcmp(before, now, block_size) == 0) continue;
            }
            if (!write_block(gd_blk + b, now)) return false;
        }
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
                for (size_t i = 0; i < 128; ++i) out[i] = cached->raw[i];
                return true;
            }
        }
        const uint32_t g = (ino - 1u) / inodes_per_group;
        if (g >= num_groups) return false;
        const uint32_t idx = (ino - 1u) % inodes_per_group;
        const uint32_t byte_off = idx * inode_size;
        const uint32_t blk = gd_inode_table(g) + (byte_off / block_size);
        const uint32_t off = byte_off % block_size;
        const uint8_t* p = cache_get(blk);
        if (!p) return false;
        for (size_t i = 0; i < 128; ++i) out[i] = p[off + i];
        if (inode_cache.ready()) {
            if (InodeRaw* ic = inode_cache.insert_or_acquire(ino)) {
                for (size_t i = 0; i < 128; ++i) ic->raw[i] = out[i];
            }
        }
        return true;
    }

    bool write_inode(uint32_t ino, const uint8_t in[128]) {
        if (ino == 0 || ino > inodes_count || inodes_per_group == 0) return false;
        const uint32_t g = (ino - 1u) / inodes_per_group;
        if (g >= num_groups) return false;
        const uint32_t idx = (ino - 1u) % inodes_per_group;
        const uint32_t byte_off = idx * inode_size;
        const uint32_t blk = gd_inode_table(g) + (byte_off / block_size);
        const uint32_t off = byte_off % block_size;
        uint32_t slot = 0;
        uint8_t* p = cache_get(blk, &slot);
        if (!p) return false;
        for (size_t i = 0; i < 128; ++i) p[off + i] = in[i];
        if (has_metadata_csum) {
            uint8_t* full = p + off;
            const uint16_t extra = (inode_size > ext2::kGoodOldInodeSize) ? rd_le16(full + ext2::kInoExtraIsize) : 0u;
            const bool has_hi = (inode_size > ext2::kGoodOldInodeSize && (ext2::kGoodOldInodeSize + extra) >= (ext2::kInoChecksumHi + 2u));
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
                for (size_t i = 0; i < 128; ++i) ic->raw[i] = in[i];
            }
        }
        return true;
    }

    // Group with a backup of the superblock and the group descriptors
    bool has_super(uint32_t g) const {
        if (g <= 1u || !(feature_ro_compat & ext2::kRoCompatSparseSuper)) return true;
        for (uint32_t base = 3; base <= 7u; base += 2u) {
            uint64_t p = base;
            while (p < g) p *= base;
            if (p == g) return true;
        }
        return false;
    }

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
            const uint32_t start = first_data_block + g * blocks_per_group;
            count = blocks_count - start < blocks_per_group ? blocks_count - start : blocks_per_group;
            if (has_super(g)) use(0, 1u + gd_blocks + rd_le16(sb_raw + ext2::kSbReservedGdtBlocks));
            const auto own = [&](uint32_t blk, uint32_t n) { if (blk >= start && blk - start < count) use(blk - start, n); };
            own(gd_block_bitmap(g), 1);
            own(gd_inode_bitmap(g), 1);
            own(gd_inode_table(g), (inodes_per_group * inode_size + block_size - 1u) / block_size);
        }
        use(count, block_size * 8u - count);
        return bm;
    }

    // Allocates 1..want contiguous free blocks in a single group bitmap (in-place in blk_cache).
    // Returns number of contiguous blocks allocated (0 on ENOSPC/I/O error).
    uint32_t alloc_block_run(uint32_t want, uint32_t& out_first, bool zero_in_cache) {
        if (want == 0 || num_groups == 0) return 0;
        if (trim_count) flush_trim();
        const uint32_t start_g = (alloc_hint_group < num_groups) ? alloc_hint_group : 0u;
        for (uint32_t step = 0; step < num_groups; ++step) {
            const uint32_t g = (start_g + step) % num_groups;
            const uint16_t gf = gd_free_blocks(g);
            if (gf == 0) continue;
            uint8_t* bm = bitmap_for_write(g, false);
            if (!bm) continue;
            const uint32_t grp_start = first_data_block + g * blocks_per_group;
            const uint32_t grp_rem = (grp_start < blocks_count) ? (blocks_count - grp_start) : 0u;
            const uint32_t limit = (grp_rem < blocks_per_group) ? grp_rem : blocks_per_group;
            const uint32_t max_bits = block_size * 8u;
            const uint32_t lim = (limit < max_bits) ? limit : max_bits;
            const uint32_t start_i = (step == 0 && alloc_hint_bit < lim) ? alloc_hint_bit : 0u;

            uint32_t found = lim;
            for (uint32_t pass = 0; pass < 2u && found == lim; ++pass) {
                const uint32_t lo = (pass == 0) ? start_i : 0u;
                const uint32_t hi = (pass == 0) ? lim : start_i;
                uint32_t i = lo;
                while (i < hi) {
                    if ((i & 7u) == 0 && i + 8u <= hi && bm[i >> 3] == 0xFFu) {
                        i += 8u;
                        continue;
                    }
                    if ((bm[i >> 3] & (1u << (i & 7u))) == 0) {
                        found = i;
                        break;
                    }
                    ++i;
                }
            }
            if (found == lim) continue;

            uint32_t cap = want;
            if (cap > gf) cap = gf;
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
            set_gd_free_blocks(g, static_cast<uint16_t>(gf - got));
            uint8_t* gd = gd_raw + static_cast<size_t>(g) * desc_size;
            wr_le16(gd + ext2::kGdFlags, static_cast<uint16_t>(rd_le16(gd + ext2::kGdFlags) & ~ext2::kBgBlockUninit));
            sb_gd_dirty = true;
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

    uint32_t alloc_block() {
        uint32_t blk = 0;
        return alloc_block_run(1u, blk, true) ? blk : 0u;
    }

    void flush_trim() {
        if (!trim_count) return;
        const uint32_t s = trim_start, n = trim_count;
        trim_start = 0;
        trim_count = 0;
        if (trim_disabled || g_use_mem_disk || blk_fd < 0) return;
        const abi::BlkDiscardRange r{static_cast<uint64_t>(s) * block_size,
                                     static_cast<uint64_t>(n) * block_size};
        abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(blk_fd),
                                   reinterpret_cast<uintptr_t>(&r), sizeof(r), 0, 303);
        q.flags = abi::kSqeFlagWaitReply;
        q.aux[1] = abi::kBlkDiscard;
        if (g_blk.io(q, nullptr) == abi::kErrNotImpl) trim_disabled = true;
    }

    void note_trim(uint32_t blk, uint32_t n) {
        if (trim_disabled || g_use_mem_disk || n == 0) return;
        if (trim_count > 0u && blk == trim_start + trim_count) {
            trim_count += n;
            return;
        }
        flush_trim();
        trim_start = blk;
        trim_count = n;
    }

    // Clears the blocks in the bitmaps; false if some were free already.
    bool clear_used(uint32_t blk, uint32_t n) {
        bool ok = true;
        while (n > 0) {
            const uint32_t rel = blk - first_data_block, g = rel / blocks_per_group;
            const uint32_t from = rel % blocks_per_group;
            const uint32_t count = blocks_per_group - from < n ? blocks_per_group - from : n;
            uint8_t* bm = g < num_groups && from + count <= block_size * 8u ? bitmap_for_write(g, false) : nullptr;
            if (!bm) return false;
            uint32_t cleared = 0;
            for (uint32_t i = from; i < from + count; ++i) {
                const uint8_t bit = static_cast<uint8_t>(1u << (i & 7u));
                if (bm[i >> 3] & bit) bm[i >> 3] &= static_cast<uint8_t>(~bit), ++cleared;
            }
            update_bitmap_csum(g, false, bm);
            free_blocks_count += cleared;
            set_gd_free_blocks(g, static_cast<uint16_t>(gd_free_blocks(g) + cleared));
            sb_gd_dirty = true;
            ok = ok && cleared == count;
            blk += count;
            n -= count;
        }
        return ok;
    }

    void free_blocks(uint32_t blk, uint32_t n) {
        if (blk == 0 || blk < first_data_block || blk >= blocks_count || n > blocks_count - blk || blocks_per_group == 0) return;
        if (journal.active()) return journal.release(blk, n);
        const bool used = clear_used(blk, n);
        for (uint32_t i = 0; i < n; ++i) blk_cache.invalidate(blk + i);
        if (used) note_trim(blk, n);
    }
    void free_block(uint32_t blk) { free_blocks(blk, 1); }

    // ext2-srv writes the 128-byte base inode only: zero the extra fields (i_extra_isize = 0) of a reused large inode
    void clear_inode_extra(uint32_t ino) {
        if (inode_size <= ext2::kGoodOldInodeSize) return;
        const uint32_t byte_off = ((ino - 1u) % inodes_per_group) * inode_size;
        const uint32_t blk = gd_inode_table((ino - 1u) / inodes_per_group) + byte_off / block_size;
        uint32_t slot = 0;
        uint8_t* p = cache_get(blk, &slot);
        if (!p) return;
        for (uint32_t k = ext2::kGoodOldInodeSize; k < inode_size; ++k) p[byte_off % block_size + k] = 0;
        if (has_metadata_csum || want_extra_isize != 0u) {
            uint16_t extra = want_extra_isize ? want_extra_isize : 32u;
            if (extra > inode_size - ext2::kGoodOldInodeSize) extra = static_cast<uint16_t>(inode_size - ext2::kGoodOldInodeSize);
            wr_le16(p + (byte_off % block_size) + ext2::kInoExtraIsize, extra);
        }
        blk_cache.mark_dirty(slot);
        journal.join(blk);
    }

    uint32_t alloc_inode(bool is_dir = false) {
        for (uint32_t g = 0; g < num_groups; ++g) {
            if (gd_free_inodes(g) == 0) continue;
            uint8_t* bm = bitmap_for_write(g, true);
            if (!bm) continue;
            const uint32_t start_i = (g == 0) ? 10u : 0u;
            for (uint32_t i = start_i; i < inodes_per_group && (i / 8) < block_size; ++i) {
                if ((bm[i / 8] & (1u << (i & 7u))) == 0) {
                    bm[i / 8] |= static_cast<uint8_t>(1u << (i & 7u));
                    update_bitmap_csum(g, true, bm);
                    if (free_inodes_count > 0) --free_inodes_count;
                    const uint16_t gf = gd_free_inodes(g);
                    if (gf > 0) set_gd_free_inodes(g, static_cast<uint16_t>(gf - 1u));
                    if (is_dir) set_gd_used_dirs(g, static_cast<uint16_t>(gd_used_dirs(g) + 1u));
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
                    sb_gd_dirty = true;
                    const uint32_t ino = g * inodes_per_group + i + 1u;
                    clear_inode_extra(ino);
                    return ino;
                }
            }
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
        const uint32_t imb = gd_inode_bitmap(g);
        static uint8_t bm[4096];
        if (!read_block(imb, bm)) return;
        if ((bm[i / 8] & (1u << (i & 7u))) != 0) {
            bm[i / 8] &= static_cast<uint8_t>(~(1u << (i & 7u)));
            write_block(imb, bm);
            update_bitmap_csum(g, true, bm);
            ++free_inodes_count;
            set_gd_free_inodes(g, static_cast<uint16_t>(gd_free_inodes(g) + 1u));
            if (is_dir && gd_used_dirs(g) > 0) set_gd_used_dirs(g, static_cast<uint16_t>(gd_used_dirs(g) - 1u));
            sb_gd_dirty = true;
            inode_cache.invalidate(ino);
        }
    }


    static void ext4_init_inode_extents(uint8_t raw[128]) {
        wr_le32(raw + ext2::kInoFlags, rd_le32(raw + ext2::kInoFlags) | ext2::kExtentsFl);
        wr_le16(raw + ext2::kInoBlock, ext2::kExtMagic);
        wr_le16(raw + ext2::kInoBlock + ext2::kExtHdrEntries, 0u);
        wr_le16(raw + ext2::kInoBlock + ext2::kExtHdrMax, 4u); // inline in inode
        wr_le16(raw + ext2::kInoBlock + ext2::kExtHdrDepth, 0u);
        wr_le32(raw + ext2::kInoBlock + ext2::kExtHdrGeneration, 0u);
    }

    bool ext4_get_block_node(const uint8_t* node, uint32_t lbn, int guard, uint32_t& phys) {
        if (guard > 6 || rd_le16(node + ext2::kExtHdrMagic) != ext2::kExtMagic) return false;
        const uint16_t entries = rd_le16(node + ext2::kExtHdrEntries);
        const uint16_t depth   = rd_le16(node + ext2::kExtHdrDepth);
        const uint32_t capacity = guard ? (block_size - ext2::kExtHdrSize) / ext2::kExtEntrySize : 4u;
        if (entries > capacity) return false;
        if (depth == 0) {
            for (uint16_t i = 0; i < entries; ++i) {
                const uint8_t* ex = node + ext2::kExtHdrSize + i * ext2::kExtEntrySize;
                const uint32_t ee_block = rd_le32(ex + ext2::kExtBlock);
                const uint16_t raw_len  = rd_le16(ex + ext2::kExtLen);
                const bool unwritten    = (raw_len > ext2::kExtInitMaxLen);
                const uint32_t ee_len   = unwritten ? static_cast<uint32_t>(raw_len - ext2::kExtInitMaxLen) : raw_len;
                const uint32_t start_lo = rd_le32(ex + ext2::kExtStartLo);
                if (lbn >= ee_block && lbn - ee_block < ee_len) {
                    if (unwritten) return true;
                    phys = start_lo + (lbn - ee_block);
                    return start_lo != 0 && phys >= start_lo;
                }
            }
            return true;
        }
        // Internal index node: pick last entry with ei_block <= lbn.
        uint32_t child_blk = 0;
        for (uint16_t i = 0; i < entries; ++i) {
            const uint8_t* ix = node + ext2::kExtHdrSize + i * ext2::kExtEntrySize;
            const uint32_t ei_block = rd_le32(ix + ext2::kExtBlock);
            if (ei_block <= lbn) child_blk = rd_le32(ix + ext2::kExtIdxLeafLo);
            else break;
        }
        if (!entries || lbn < rd_le32(node + ext2::kExtHdrSize + ext2::kExtBlock)) return true;
        if (!child_blk) return false;
        const uint8_t* child = cache_get(child_blk);
        return child && ext4_get_block_node(child, lbn, guard + 1, phys);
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
    static void ext4_insert_extent(uint8_t* node, uint32_t i, uint32_t lbn, uint32_t phys, uint32_t n, bool unwritten) {
        ext4_insert_entry(node, i, lbn);
        wr_le16(ext4_entry(node, i) + ext2::kExtLen, static_cast<uint16_t>(unwritten ? n + ext2::kExtInitMaxLen : n));
        wr_le32(ext4_entry(node, i) + ext2::kExtStartLo, phys);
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
    static bool ext4_is_full(uint8_t* node, uint32_t lbn, uint32_t phys) {
        const uint32_t entries = rd_le16(node + ext2::kExtHdrEntries), i = ext4_find_entry(node, lbn);
        uint32_t more = 1;
        if (rd_le16(node + ext2::kExtHdrDepth) == 0 && i < entries) {
            const uint8_t* e = ext4_entry(node, i);
            const uint32_t off = lbn - rd_le32(e + ext2::kExtBlock), len = rd_le16(e + ext2::kExtLen);
            if (len > ext2::kExtInitMaxLen) more = off < len - ext2::kExtInitMaxLen ? 2u : 1u; // the rest stays unwritten
            else if (off == len && len < ext2::kExtInitMaxLen && rd_le32(e + ext2::kExtStartLo) + len == phys) more = 0;
        }
        return entries + more > rd_le16(node + ext2::kExtHdrMax);
    }

    // Moves the entries of a node from `from` on to a new block; returns it, or 0.
    uint32_t ext4_move_entries(uint32_t ino, uint8_t ino_raw[128], uint8_t* node, uint32_t from) {
        usr::Vec<uint8_t> buf;
        const uint32_t blk = buf.resize(block_size) ? alloc_block() : 0u;
        if (blk == 0) return 0;
        const uint32_t n = rd_le16(node + ext2::kExtHdrEntries) - from;
        const uint32_t tail = has_metadata_csum ? 4u : 0u;
        __builtin_memcpy(buf.data(), node, ext2::kExtHdrSize);
        wr_le16(buf.data() + ext2::kExtHdrEntries, static_cast<uint16_t>(n));
        wr_le16(buf.data() + ext2::kExtHdrMax, static_cast<uint16_t>((block_size - ext2::kExtHdrSize - tail) / ext2::kExtEntrySize));
        __builtin_memcpy(ext4_entry(buf.data(), 0), ext4_entry(node, from), n * ext2::kExtEntrySize);
        stamp_extent_block(ino, ino_raw, buf.data());
        if (!write_block(blk, buf.data())) return free_block(blk), 0u;
        wr_le16(node + ext2::kExtHdrEntries, static_cast<uint16_t>(from));
        wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) + sec_per_blk);
        return blk;
    }

    // Maps up to n blocks from lbn on, which have no written extent, to those from phys on. Returns how many, 0: failed.
    uint32_t ext4_set_blocks(uint32_t ino, uint8_t ino_raw[128], uint32_t lbn, uint32_t phys, uint32_t n) {
        uint8_t* const root = ino_raw + ext2::kInoBlock;
        uint32_t depth = rd_le16(root + ext2::kExtHdrDepth);
        if (depth > 5u || !ext4_valid_node(root, depth, true)) return 0;
        uint32_t full = 0; // how many nodes have to be split, from the leaf up
        uint8_t* node = root;
        for (uint32_t d = depth;; --d) {
            full = ext4_is_full(node, lbn, phys) ? full + 1u : 0u;
            if (d == 0) break;
            const uint32_t i = ext4_find_entry(node, lbn), entries = rd_le16(node + ext2::kExtHdrEntries);
            const uint32_t blk = entries ? rd_le32(ext4_entry(node, i < entries ? i : 0u) + ext2::kExtIdxLeafLo) : 0u;
            node = blk ? cache_get(blk) : nullptr;
            if (!node || !ext4_valid_node(node, d - 1u, false)) return 0;
        }
        if (full > depth) {
            const uint32_t first = rd_le32(ext4_entry(root, 0) + ext2::kExtBlock);
            const uint32_t blk = depth < 5u ? ext4_move_entries(ino, ino_raw, root, 0) : 0u;
            if (blk == 0) return 0;
            wr_le16(root + ext2::kExtHdrDepth, static_cast<uint16_t>(++depth));
            ext4_insert_entry(root, 0, first);
            wr_le32(ext4_entry(root, 0) + ext2::kExtIdxLeafLo, blk);
        }
        // From the root down, so that there is room when a child needs an entry.
        usr::Vec<uint8_t> node_buf, child_buf;
        if (!node_buf.resize(block_size) || !child_buf.resize(block_size)) return 0;
        node = root;
        uint32_t node_blk = 0;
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
            uint32_t child_blk = rd_le32(ext4_entry(node, i) + ext2::kExtIdxLeafLo);
            uint8_t* child = child_buf.data();
            if (child_blk == 0 || !read_block(child_blk, child) || !ext4_valid_node(child, depth - 1u, false)) return 0;
            if (depth <= full && ext4_is_full(child, lbn, phys)) {
                const uint32_t entries = rd_le16(child + ext2::kExtHdrEntries);
                const bool append = lbn > rd_le32(ext4_entry(child, entries - 1u) + ext2::kExtBlock);
                const uint32_t from = append ? entries - 1u : entries / 2u;
                const uint32_t first = rd_le32(ext4_entry(child, from) + ext2::kExtBlock);
                const uint32_t blk = ext4_move_entries(ino, ino_raw, child, from);
                if (blk == 0) return 0;
                stamp_extent_block(ino, ino_raw, child);
                if (!write_block(child_blk, child)) return 0;
                ext4_insert_entry(node, i + 1u, first);
                wr_le32(ext4_entry(node, i + 1u) + ext2::kExtIdxLeafLo, blk);
                changed = true;
                if (lbn >= first && !read_block(child_blk = blk, child)) return 0;
            }
            if (changed && !store()) return 0;
            node_buf.swap(child_buf);
            node = node_buf.data();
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
            const uint32_t len = unwritten ? raw_len - ext2::kExtInitMaxLen : raw_len, start = rd_le32(e + ext2::kExtStartLo);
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
        const uint32_t prev_len = prev ? rd_le16(prev + ext2::kExtLen) : 0u;
        if (prev && prev_len + n <= ext2::kExtInitMaxLen && rd_le32(prev + ext2::kExtBlock) + prev_len == lbn &&
            rd_le32(prev + ext2::kExtStartLo) + prev_len == phys) {
            wr_le16(prev + ext2::kExtLen, static_cast<uint16_t>(prev_len + n));
        } else {
            ext4_insert_extent(node, at, lbn, phys, n, false);
        }
        if (!store()) return 0;
        if (replaced.n) {
            free_blocks(replaced.blk, replaced.n);
            wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) - replaced.n * sec_per_blk);
        }
        return n;
    }

    // Unlinks what the tree below a node has from file block `keep` on. The caller writes the node.
    bool ext4_trim_node(uint32_t ino, const uint8_t ino_raw[128], uint8_t* node, uint32_t depth, uint32_t keep, uint32_t& released) {
        if (depth > 5u || !ext4_valid_node(node, depth, node == ino_raw + ext2::kInoBlock)) return false;
        uint32_t entries = rd_le16(node + ext2::kExtHdrEntries);
        usr::Vec<uint8_t> child;
        if (depth && !child.resize(block_size)) return false;
        for (; entries > 0; --entries) {
            uint8_t* e = ext4_entry(node, entries - 1u);
            const uint32_t first = rd_le32(e + ext2::kExtBlock);
            if (depth) {
                const uint32_t blk = rd_le32(e + ext2::kExtIdxLeafLo);
                if (blk == 0 || !read_block(blk, child.data()) ||
                    !ext4_trim_node(ino, ino_raw, child.data(), depth - 1u, keep, released)) return false;
                if (rd_le16(child.data() + ext2::kExtHdrEntries)) {
                    stamp_extent_block(ino, ino_raw, child.data());
                    if (!write_block(blk, child.data())) return false;
                    break;
                }
                release(blk, 1, released);
            } else {
                const uint32_t raw_len = rd_le16(e + ext2::kExtLen), mark = raw_len > ext2::kExtInitMaxLen ? ext2::kExtInitMaxLen : 0u;
                const uint32_t len = raw_len - mark, kept = keep > first ? keep - first : 0u;
                if (kept >= len) break;
                release(rd_le32(e + ext2::kExtStartLo) + kept, len - kept, released);
                if (kept) {
                    wr_le16(e + ext2::kExtLen, static_cast<uint16_t>(kept + mark));
                    break;
                }
            }
        }
        wr_le16(node + ext2::kExtHdrEntries, static_cast<uint16_t>(entries));
        return true;
    }

    // Success with phys == 0 means a hole. A failed metadata read must never look like one.
    bool get_inode_block(const uint8_t ino_raw[128], uint32_t lbn, uint32_t& phys) {
        const uint8_t* blocks = ino_raw + ext2::kInoBlock;
        phys = 0;
        if (rd_le32(ino_raw + ext2::kInoFlags) & ext2::kExtentsFl) {
            return ext4_get_block_node(blocks, lbn, 0, phys);
        }
        if (lbn < ext2::kIndBlock) {
            phys = rd_le32(blocks + lbn * 4);
            return true;
        }
        const uint32_t ppb = block_size / 4;
        uint32_t rel = lbn - ext2::kIndBlock;
        uint32_t root = ext2::kIndBlock;
        uint32_t span = 1; // number of file blocks covered by one pointer at this level
        while (rel >= span * ppb) {
            if (root == ext2::kTIndBlock) return false;
            rel -= span * ppb;
            span *= ppb;
            ++root;
        }
        phys = rd_le32(blocks + root * 4);
        while (phys && span) {
            const uint8_t* table = cache_get(phys);
            if (!table) return false;
            phys = rd_le32(table + (rel / span) * 4);
            rel %= span;
            span /= ppb;
        }
        return true;
    }

    int32_t read_file(const uint8_t ino_raw[128], uint64_t offset, char* dst, size_t len, uint32_t& next_off,
                      uint32_t client_shm_id = 0, uint32_t client_shm_off = 0) {
        if (offset > UINT32_MAX) return 0; // sizes have 32 bits here
        const uint32_t foff = static_cast<uint32_t>(offset);
        const uint32_t fsize = rd_le32(ino_raw + ext2::kInoSize);
        size_t to_read = (foff < fsize) ? (fsize - foff) : 0u;
        if (to_read > len) to_read = len;
        // Sequential reads also prefetch up to one run past the request.
        uint32_t end_lbn = to_read ? static_cast<uint32_t>((foff + to_read - 1u) / block_size) : 0u;
        if (foff == next_off && fsize > 0) {
            const uint32_t last_lbn = (fsize - 1u) / block_size;
            const uint32_t ahead = end_lbn + kExt2RunBytes / block_size;
            end_lbn = ahead < last_lbn ? ahead : last_lbn;
        }
        const bool can_bulk = !g_use_mem_disk && run_buf && blk_cache.ready();
        const uint32_t max_bulk_blocks = kExt2RunBytes / block_size;
        constexpr uint32_t kBlkMaxDirectShm = 256u * 4096u; // matches blk-srv kMaxShmPages * kPageBytes
        constexpr size_t kMaxExtents = abi::kRingCapacity - 1u;

        size_t copied = 0;
        while (copied < to_read) {
            const uint32_t cur = foff + static_cast<uint32_t>(copied);
            const uint32_t lbn = cur / block_size;
            const uint32_t boff = cur % block_size;
            const size_t rem = to_read - copied;

            // Zero-copy direct DMA into caller's SHM pages (>= 1 whole uncached block) or
            // bounce-buffered bulk direct read (>= 2 whole uncached blocks) bypassing blk_cache churn.
            const uint32_t c_off = client_shm_off + static_cast<uint32_t>(copied);
            const bool can_zc = !g_use_mem_disk && blk_cache.ready() && client_shm_id != 0 &&
                                (c_off & 511u) == 0 && c_off < kBlkMaxDirectShm &&
                                (kBlkMaxDirectShm - c_off) >= block_size;
            const uint32_t min_bulk = can_zc ? 1u : 2u;
            if ((can_zc || can_bulk) && boff == 0 && rem >= block_size * min_bulk) {
                uint32_t p0 = 0;
                if (!get_inode_block(ino_raw, lbn, p0)) return abi::kErrIo;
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
                    uint32_t scan_phys = p0;
                    const uint32_t base_off = can_zc ? c_off : 0u;
                    while (nruns < kMaxExtents && total_blks < cap_blocks) {
                        uint32_t run = 1u;
                        uint32_t next_p = 0;
                        while (total_blks + run < cap_blocks &&
                               get_inode_block(ino_raw, scan_lbn + run, next_p) &&
                               next_p == scan_phys + run && only_on_disk(next_p)) {
                            ++run;
                        }
                        const uint32_t shm_off = base_off + total_blks * block_size;
                        breqs[nruns++] = usr::BlkBatchReq{
                            false, shm_off, disk_offset(scan_phys), run * block_size};
                        total_blks += run;
                        scan_lbn += run;
                        if (total_blks >= cap_blocks) break;
                        if (!get_inode_block(ino_raw, scan_lbn, scan_phys) || scan_phys == 0 || !only_on_disk(scan_phys)) {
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
            uint32_t phys;
            if (!get_inode_block(ino_raw, lbn, phys)) return abi::kErrIo;
            if (phys) {
                const uint8_t* block = cache_get_file(ino_raw, lbn, phys, end_lbn);
                if (!block) return abi::kErrIo;
                __builtin_memcpy(dst + copied, block + boff, chunk);
            } else {
                __builtin_memset(dst + copied, 0, chunk);
            }
            copied += chunk;
        }
        if (copied < len) dst[copied] = '\0';
        next_off = foff + static_cast<uint32_t>(copied);
        return static_cast<int32_t>(copied);
    }

    static bool has_extents(const uint8_t ino_raw[128]) {
        return (rd_le32(ino_raw + ext2::kInoFlags) & ext2::kExtentsFl) != 0 && rd_le16(ino_raw + ext2::kInoBlock) == ext2::kExtMagic;
    }

    // Maps some of n blocks, which are contiguous on the disk; returns how many, 0: failed.
    uint32_t set_inode_blocks(uint32_t ino, uint8_t ino_raw[128], uint32_t lbn, uint32_t blk, uint32_t n) {
        if (has_extents(ino_raw)) return ext4_set_blocks(ino, ino_raw, lbn, blk, n);
        return set_inode_block(ino, ino_raw, lbn, blk) ? 1u : 0u;
    }

    bool set_inode_block(uint32_t ino, uint8_t ino_raw[128], uint32_t lbn, uint32_t blk) {
        if (has_extents(ino_raw)) return ext4_set_blocks(ino, ino_raw, lbn, blk, 1) != 0;
        if (lbn < 12) {
            wr_le32(ino_raw + ext2::kInoBlock + lbn * 4, blk);
            return true;
        }
        const uint32_t ppb = block_size / 4;
        if (lbn < 12 + ppb) {
            uint32_t ind = rd_le32(ino_raw + ext2::kInoBlock + ext2::kIndBlock * 4);
            if (ind == 0) {
                ind = alloc_block();
                if (ind == 0) return false;
                wr_le32(ino_raw + ext2::kInoBlock + ext2::kIndBlock * 4, ind);
                wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) + sec_per_blk);
            }
            static uint8_t ibuf[4096];
            if (!read_block(ind, ibuf)) return false;
            wr_le32(ibuf + (lbn - 12) * 4, blk);
            return write_block(ind, ibuf);
        }
        const uint32_t rel = lbn - 12 - ppb;
        const uint32_t dind_cap = ppb * ppb;
        if (rel < dind_cap) {
            const uint32_t l1_idx = rel / ppb;
            const uint32_t l2_idx = rel % ppb;
            uint32_t dind = rd_le32(ino_raw + ext2::kInoBlock + ext2::kDIndBlock * 4);
            if (dind == 0) {
                dind = alloc_block();
                if (dind == 0) return false;
                wr_le32(ino_raw + ext2::kInoBlock + ext2::kDIndBlock * 4, dind);
                wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) + sec_per_blk);
            }
            static uint8_t d1buf[4096];
            if (!read_block(dind, d1buf)) return false;
            uint32_t l2_blk = rd_le32(d1buf + l1_idx * 4);
            if (l2_blk == 0) {
                l2_blk = alloc_block();
                if (l2_blk == 0) return false;
                wr_le32(d1buf + l1_idx * 4, l2_blk);
                if (!write_block(dind, d1buf)) return false;
                wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) + sec_per_blk);
            }
            static uint8_t d2buf[4096];
            if (!read_block(l2_blk, d2buf)) return false;
            wr_le32(d2buf + l2_idx * 4, blk);
            return write_block(l2_blk, d2buf);
        }
        const uint32_t rel3 = rel - dind_cap;
        const uint32_t t1_idx = rel3 / dind_cap;
        const uint32_t t2_idx = (rel3 / ppb) % ppb;
        const uint32_t t3_idx = rel3 % ppb;
        if (t1_idx >= ppb) return false;
        uint32_t tind = rd_le32(ino_raw + ext2::kInoBlock + ext2::kTIndBlock * 4);
        if (tind == 0) {
            tind = alloc_block();
            if (tind == 0) return false;
            wr_le32(ino_raw + ext2::kInoBlock + ext2::kTIndBlock * 4, tind);
            wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) + sec_per_blk);
        }
        static uint8_t t1buf[4096], t2buf[4096], t3buf[4096];
        if (!read_block(tind, t1buf)) return false;
        uint32_t t2_blk = rd_le32(t1buf + t1_idx * 4);
        if (t2_blk == 0) {
            t2_blk = alloc_block();
            if (t2_blk == 0) return false;
            wr_le32(t1buf + t1_idx * 4, t2_blk);
            if (!write_block(tind, t1buf)) return false;
            wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) + sec_per_blk);
        }
        if (!read_block(t2_blk, t2buf)) return false;
        uint32_t t3_blk = rd_le32(t2buf + t2_idx * 4);
        if (t3_blk == 0) {
            t3_blk = alloc_block();
            if (t3_blk == 0) return false;
            wr_le32(t2buf + t2_idx * 4, t3_blk);
            if (!write_block(t2_blk, t2buf)) return false;
            wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) + sec_per_blk);
        }
        if (!read_block(t3_blk, t3buf)) return false;
        wr_le32(t3buf + t3_idx * 4, blk);
        return write_block(t3_blk, t3buf);
    }

    // Freed after the referencing tables and inode are written, so an I/O error cannot cross-link it.
    void release(uint32_t blk, uint32_t n, uint32_t& released) {
        released += n;
        if (!released_blocks.empty() && released_blocks.back().blk + released_blocks.back().n == blk) released_blocks.back().n += n;
        else if (!released_blocks.push(BlockRun{blk, n})) release_failed = true;
    }

    // Drop the suffix of an ext2 block tree, including empty indirect blocks.
    // Each recursion level owns a separate buffer on the single-threaded server.
    bool trim_tree(uint8_t* entry, unsigned depth, uint32_t keep, uint32_t& released) {
        const uint32_t blk = rd_le32(entry);
        if (blk == 0) return true;
        if (depth != 0) {
            static uint8_t buffers[3][4096];
            uint8_t* table = buffers[depth - 1];
            if (!read_block(blk, table)) return false;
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

    // ino is only needed for a size other than 0.
    bool resize_inode(uint8_t raw[128], uint64_t size, uint32_t ino = 0) {
        settle_released(false);
        const uint64_t old_size = size_of(raw);
        if (size <= old_size) {
            uint32_t keep = static_cast<uint32_t>((size + block_size - 1) / block_size);
            uint32_t released = 0;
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
            const uint32_t sectors = rd_le32(raw + ext2::kInoBlocks);
            const uint32_t freed = released * sec_per_blk;
            wr_le32(raw + ext2::kInoBlocks, sectors > freed ? sectors - freed : 0);
        }
        // Holes already read as zero. Clear the retained partial block as well.
        const uint64_t end = size < old_size ? size : old_size;
        if (end % block_size) {
            uint32_t phys;
            if (!get_inode_block(raw, static_cast<uint32_t>(end / block_size), phys)) return false;
            if (phys) {
                static uint8_t tail[4096];
                if (!read_block(phys, tail)) return false;
                for (uint32_t i = end % block_size; i < block_size; ++i) tail[i] = 0;
                if (!write_block(phys, tail, true)) return false;
            }
        }
        wr_le32(raw + ext2::kInoSize, static_cast<uint32_t>(size));
        if ((rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) == ext2::kSIfreg) wr_le32(raw + ext2::kInoSizeHigh, static_cast<uint32_t>(size >> 32));
        return true;
    }

    void free_inode_blocks(uint8_t raw[128]) {
        resize_inode(raw, 0);
    }

    // Gives back an inode without links, with its blocks.
    void release_inode(uint32_t ino, uint8_t raw[128]) {
        const uint16_t type = rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt;
        if (type != ext2::kSIflnk || rd_le32(raw + ext2::kInoSize) > ext2::kFastSymlinkMax) free_inode_blocks(raw);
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
        usr::Vec<uint8_t> block;
        if (!read_inode(file, file_raw) || !block.resize(block_size)) return false;
        const uint32_t blocks = rd_le32(file_raw + ext2::kInoSize) / block_size;
        for (uint32_t lbn = 0; lbn < blocks; ++lbn) {
            uint32_t phys = 0;
            if (!get_inode_block(file_raw, lbn, phys) || phys == 0 || !read_block(phys, block.data())) return false;
            const uint32_t where[2] = {abi::cpu_to_le32(phys), 0};
            const auto csum = [&] { return usr::crc32c(usr::crc32c(inode_csum_seed(file, file_raw), where, sizeof(where)), block.data(), last); };
            if (rd_le32(block.data() + last) != ext2::kOrphanMagic) return false;
            if (has_metadata_csum && rd_le32(block.data() + last + 4u) != csum()) return false;
            bool any = false;
            for (uint32_t at = 0; at < last; at += 4u) {
                const uint32_t ino = rd_le32(block.data() + at);
                if (ino == 0) continue;
                any = true;
                if (ino > 10 && read_inode(ino, raw) && rd_le16(raw + ext2::kInoMode) != 0) settle_orphan(ino, raw);
                wr_le32(block.data() + at, 0);
                journal.end_op();
            }
            if (!any) continue;
            if (has_metadata_csum) wr_le32(block.data() + last + 4u, csum());
            if (!write_block(phys, block.data())) return false;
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
        constexpr uint32_t kKept = ext2::kRoCompatSparseSuper | ext2::kRoCompatLargeFile | ext2::kRoCompatHugeFile | ext2::kRoCompatDirNlink |
                                   ext2::kRoCompatExtraIsize | ext2::kRoCompatMetadataCsum | ext2::kRoCompatOrphanPresent;
        if (ro & ~kKept) return "it has features that writes would break, such as checksums";
        if (!(state & ext2::kStateValid) || (state & ext2::kStateError)) return "it was not unmounted cleanly";
        return nullptr;
    }

    static bool readable(const uint8_t* sb) {
        constexpr uint32_t kKnown = ext2::kIncompatFiletype | ext2::kIncompatRecover | ext2::kIncompatExtents | ext2::kIncompat64Bit |
                                    ext2::kIncompatFlexBg | ext2::kIncompatCsumSeed;
        if (rd_le16(sb + ext2::kSbMagic) != ext2::kMagic) return false;
        if (rd_le32(sb + ext2::kSbRevLevel) < ext2::kDynamicRev) return true;
        const uint32_t incompat = rd_le32(sb + ext2::kSbFeatureIncompat);
        return !(incompat & ~kKnown) && !((incompat & ext2::kIncompat64Bit) && rd_le32(sb + ext2::kSbBlocksCountHi)); // 32 bit block numbers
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
               read_link(n.raw, out.data(), static_cast<uint32_t>(out.size())) == static_cast<int32_t>(out.size());
    }

    uint32_t dir_lookup(uint32_t dir_ino, const char* name, size_t nlen, bool* complete = nullptr) {
        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw)) {
            if (complete) *complete = false;
            return 0;
        }
        if ((rd_le16(ino_raw + ext2::kInoMode) & ext2::kSIfmt) != ext2::kSIfdir) return 0;
        const uint32_t dsize = rd_le32(ino_raw + ext2::kInoSize);
        const uint32_t nblks = (dsize + block_size - 1) / block_size;
        static uint8_t dbuf[4096];
        for (uint32_t b = 0; b < nblks; ++b) {
            uint32_t phys;
            if (!get_inode_block(ino_raw, b, phys) || phys == 0 || !read_block(phys, dbuf)) {
                if (complete) *complete = false;
                continue;
            }
            uint32_t off = 0;
            while (off + ext2::kDeName <= block_size) {
                const uint32_t e_ino = rd_le32(dbuf + off);
                const uint16_t rec_len = rd_le16(dbuf + off + ext2::kDeRecLen);
                const uint8_t e_nlen = dbuf[off + ext2::kDeNameLen];
                if (rec_len < 8 + e_nlen || off + rec_len > block_size) break;
                if (e_ino != 0 && e_nlen == nlen) {
                    bool eq = true;
                    for (size_t i = 0; i < nlen; ++i) {
                        if (static_cast<char>(dbuf[off + ext2::kDeName + i]) != name[i]) { eq = false; break; }
                    }
                    if (eq) return e_ino;
                }
                off += rec_len;
            }
            if (off != block_size && complete) *complete = false;
        }
        return 0;
    }

    // Before a change: makes a directory with an index a plain one. Its index blocks have no checksum entry yet.
    bool dir_drop_index(uint32_t dir_ino, uint8_t dir_raw[128]) {
        const uint32_t flags = rd_le32(dir_raw + ext2::kInoFlags);
        if (!(flags & ext2::kIndexFl)) return true;
        const uint32_t nblks = has_metadata_csum ? rd_le32(dir_raw + ext2::kInoSize) / block_size : 0u;
        for (uint32_t b = 0; b < nblks; ++b) {
            uint32_t phys;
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

    bool dir_add_entry(uint32_t dir_ino, uint32_t child_ino, const char* name, size_t nlen, uint8_t ftype) {
        if (nlen == 0 || nlen > abi::kNameMax) return false;
        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw) || !dir_drop_index(dir_ino, ino_raw)) return false;
        const uint32_t need = static_cast<uint32_t>((8 + nlen + 3) & ~static_cast<size_t>(3));
        const uint32_t dsize = rd_le32(ino_raw + ext2::kInoSize);
        const uint32_t nblks = (dsize + block_size - 1) / block_size;
        static uint8_t dbuf[4096];
        for (uint32_t b = 0; b < nblks; ++b) {
            uint32_t phys;
            if (!get_inode_block(ino_raw, b, phys)) return false;
            if (!phys) continue;
            if (!read_block(phys, dbuf)) return false;
            uint32_t off = 0;
            const uint32_t dir_lim = has_metadata_csum ? (block_size - 12u) : block_size;
            while (off + ext2::kDeName <= dir_lim) {
                const uint32_t e_ino = rd_le32(dbuf + off);
                const uint16_t rec_len = rd_le16(dbuf + off + ext2::kDeRecLen);
                const uint8_t e_nlen = dbuf[off + ext2::kDeNameLen];
                if (rec_len < 8 || off + rec_len > block_size) break;
                if (e_ino == 0 && rec_len == 12u && e_nlen == 0 && dbuf[off + ext2::kDeFileType] == ext2::kFtDirCsum) break;
                const uint32_t actual = (e_ino == 0) ? 0u : static_cast<uint32_t>((8 + e_nlen + 3) & ~3u);
                if (e_ino == 0 && rec_len >= need) {
                    wr_le32(dbuf + off, child_ino);
                    dbuf[off + ext2::kDeNameLen] = static_cast<uint8_t>(nlen);
                    dbuf[off + ext2::kDeFileType] = ftype;
                    for (size_t i = 0; i < nlen; ++i) dbuf[off + ext2::kDeName + i] = static_cast<uint8_t>(name[i]);
                    stamp_dir_block(dir_ino, ino_raw, dbuf);
                    return write_block(phys, dbuf);
                }
                if (e_ino != 0 && rec_len >= actual + need) {
                    const uint16_t rem = static_cast<uint16_t>(rec_len - actual);
                    wr_le16(dbuf + off + ext2::kDeRecLen, static_cast<uint16_t>(actual));
                    const uint32_t noff = off + actual;
                    wr_le32(dbuf + noff, child_ino);
                    wr_le16(dbuf + noff + ext2::kDeRecLen, rem);
                    dbuf[noff + ext2::kDeNameLen] = static_cast<uint8_t>(nlen);
                    dbuf[noff + ext2::kDeFileType] = ftype;
                    for (size_t i = 0; i < nlen; ++i) dbuf[noff + ext2::kDeName + i] = static_cast<uint8_t>(name[i]);
                    stamp_dir_block(dir_ino, ino_raw, dbuf);
                    return write_block(phys, dbuf);
                }
                off += rec_len;
            }
        }
        // Allocate a new directory block if existing blocks are full.
        const uint32_t nb = alloc_block();
        if (nb == 0) return false;
        if (!set_inode_block(dir_ino, ino_raw, nblks, nb)) { free_block(nb); return false; }
        for (uint32_t k = 0; k < block_size; ++k) dbuf[k] = 0;
        wr_le32(dbuf + ext2::kDeInode, child_ino);
        wr_le16(dbuf + ext2::kDeRecLen, static_cast<uint16_t>(has_metadata_csum ? block_size - 12u : block_size));
        dbuf[ext2::kDeNameLen] = static_cast<uint8_t>(nlen);
        dbuf[ext2::kDeFileType] = ftype;
        for (size_t i = 0; i < nlen; ++i) dbuf[ext2::kDeName + i] = static_cast<uint8_t>(name[i]);
        stamp_dir_block(dir_ino, ino_raw, dbuf);
        if (!write_block(nb, dbuf)) return false;
        wr_le32(ino_raw + ext2::kInoSize, dsize + block_size);
        wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) + sec_per_blk);
        return write_inode(dir_ino, ino_raw);
    }

    bool dir_is_empty(uint32_t dir_ino) {
        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw)) return false;
        const uint32_t dsize = rd_le32(ino_raw + ext2::kInoSize);
        const uint32_t nblks = (dsize + block_size - 1) / block_size;
        static uint8_t dbuf[4096];
        for (uint32_t b = 0; b < nblks; ++b) {
            uint32_t phys;
            if (!get_inode_block(ino_raw, b, phys)) return false;
            if (!phys) continue;
            if (!read_block(phys, dbuf)) return false;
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
        static uint8_t dbuf[4096];
        for (uint32_t b = 0; b < (dsize + block_size - 1) / block_size; ++b) {
            uint32_t phys;
            if (!get_inode_block(ino_raw, b, phys) || (phys && !read_block(phys, dbuf))) return false;
            if (!phys) continue;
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
        if (delta < 0 && links <= 1) return;
        wr_le16(raw + ext2::kInoLinksCount, static_cast<uint16_t>(links + delta));
        write_inode(parent_ino, raw);
    }

    void dir_set_dotdot(uint32_t dir_ino, uint32_t new_parent) {
        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw)) return;
        uint32_t phys;
        if (!get_inode_block(ino_raw, 0, phys) || !phys) return;
        static uint8_t dbuf[4096];
        if (!read_block(phys, dbuf)) return;
        uint32_t off = 0;
        while (off + ext2::kDeName <= block_size) {
            const uint16_t rlen = rd_le16(dbuf + off + ext2::kDeRecLen);
            const uint8_t nlen = dbuf[off + ext2::kDeNameLen];
            if (rlen < 8 || off + rlen > block_size) break;
            if (nlen == 2 && dbuf[off + ext2::kDeName] == '.' && dbuf[off + ext2::kDeName + 1] == '.') {
                wr_le32(dbuf + off, new_parent);
                stamp_dir_block(dir_ino, ino_raw, dbuf);
                write_block(phys, dbuf);
                return;
            }
            off += rlen;
        }
    }

    bool dir_remove_entry(uint32_t dir_ino, const char* name, size_t nlen, uint32_t* removed_ino) {
        uint8_t ino_raw[128];
        if (!read_inode(dir_ino, ino_raw) || !dir_drop_index(dir_ino, ino_raw)) return false;
        const uint32_t dsize = rd_le32(ino_raw + ext2::kInoSize);
        const uint32_t nblks = (dsize + block_size - 1) / block_size;
        static uint8_t dbuf[4096];
        for (uint32_t b = 0; b < nblks; ++b) {
            uint32_t phys;
            if (!get_inode_block(ino_raw, b, phys)) return false;
            if (!phys) continue;
            if (!read_block(phys, dbuf)) return false;
            uint32_t off = 0;
            uint32_t prev_off = 0xFFFFFFFFu;
            while (off + ext2::kDeName <= block_size) {
                const uint32_t e_ino = rd_le32(dbuf + off);
                const uint16_t rec_len = rd_le16(dbuf + off + ext2::kDeRecLen);
                const uint8_t e_nlen = dbuf[off + ext2::kDeNameLen];
                if (rec_len < 8 || off + rec_len > block_size) break;
                if (e_ino != 0 && e_nlen == nlen) {
                    bool eq = true;
                    for (size_t i = 0; i < nlen; ++i) {
                        if (static_cast<char>(dbuf[off + ext2::kDeName + i]) != name[i]) { eq = false; break; }
                    }
                    if (eq) {
                        *removed_ino = e_ino;
                        if (prev_off != 0xFFFFFFFFu) {
                            const uint16_t prev_len = rd_le16(dbuf + prev_off + ext2::kDeRecLen);
                            wr_le16(dbuf + prev_off + ext2::kDeRecLen, static_cast<uint16_t>(prev_len + rec_len));
                        } else {
                            wr_le32(dbuf + off, 0);
                        }
                        stamp_dir_block(dir_ino, ino_raw, dbuf);
                        return write_block(phys, dbuf);
                    }
                }
                prev_off = off;
                off += rec_len;
            }
        }
        return false;
    }

    int32_t read_link(const uint8_t raw[128], char* out, uint32_t cap) {
        if ((rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) != ext2::kSIflnk) return abi::kErrInval;
        const uint32_t size = rd_le32(raw + ext2::kInoSize);
        const uint32_t count = size < cap ? size : cap;
        if (size <= ext2::kFastSymlinkMax && rd_le32(raw + ext2::kInoBlocks) == 0) {
            for (uint32_t i = 0; i < count; ++i) out[i] = static_cast<char>(raw[ext2::kInoBlock + i]);
            return static_cast<int32_t>(count);
        }
        uint32_t copied = 0;
        while (copied < count) {
            uint32_t phys;
            if (!get_inode_block(raw, copied / block_size, phys)) return abi::kErrIo;
            if (!phys) return abi::kErrInval;
            const uint8_t* block = cache_get(phys);
            if (!block) return abi::kErrIo;
            const uint32_t remain = count - copied;
            const uint32_t chunk = remain < block_size ? remain : block_size;
            for (uint32_t i = 0; i < chunk; ++i) out[copied + i] = static_cast<char>(block[i]);
            copied += chunk;
        }
        return static_cast<int32_t>(copied);
    }

    int32_t write_file(uint32_t ino, uint8_t ino_raw[128], uint64_t offset, const char* src, size_t wlen,
                       uint32_t client_shm_id = 0, uint32_t client_shm_off = 0) {
        int32_t reply_status = abi::kErrOk;
        if (offset > UINT32_MAX || wlen > UINT32_MAX - offset) return abi::kErrTooBig;
        const uint32_t foff = static_cast<uint32_t>(offset);
        const bool can_bulk = !g_use_mem_disk && run_buf && !read_only;
        const uint32_t max_bulk_blocks = kExt2RunBytes / block_size;
        constexpr uint32_t kBlkMaxDirectShm = 256u * 4096u;
        constexpr size_t kMaxExtents = abi::kRingCapacity - 1u;

        size_t written = 0;
        while (written < wlen) {
            const uint32_t cur = foff + static_cast<uint32_t>(written);
            const uint32_t lbn = cur / block_size;
            const uint32_t boff = cur % block_size;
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
                size_t nruns = 0;
                uint32_t total_blks = 0;
                bool io_err = false;
                bool nomem_err = false;
                const uint32_t base_off = can_zc ? c_off : 0u;

                while (nruns < kMaxExtents && total_blks < cap_blocks) {
                    const uint32_t run_lbn = lbn + total_blks;
                    uint32_t p0 = 0;
                    if (!get_inode_block(ino_raw, run_lbn, p0)) {
                        io_err = true;
                        break;
                    }
                    uint32_t run_phys = 0;
                    uint32_t run_n = 0;
                    if (p0 == 0) {
                        // Count consecutive unallocated whole blocks and allocate a contiguous run.
                        uint32_t want = 1u;
                        uint32_t next_p = 0;
                        while (total_blks + want < cap_blocks &&
                               get_inode_block(ino_raw, run_lbn + want, next_p) &&
                               next_p == 0) {
                            ++want;
                        }
                        run_n = alloc_block_run(want, run_phys, false);
                        if (run_n == 0) {
                            nomem_err = true;
                            break;
                        }
                        uint32_t assigned = 0;
                        while (assigned < run_n) {
                            const uint32_t n = set_inode_blocks(ino, ino_raw, run_lbn + assigned, run_phys + assigned, run_n - assigned);
                            nomem_err = n == 0;
                            if (nomem_err) break;
                            assigned += n;
                        }
                        if (assigned < run_n) {
                            free_blocks(run_phys + assigned, run_n - assigned);
                            run_n = assigned;
                        }
                        if (run_n == 0) break;
                        wr_le32(ino_raw + ext2::kInoBlocks,
                                rd_le32(ino_raw + ext2::kInoBlocks) + run_n * sec_per_blk);
                    } else {
                        run_phys = p0;
                        run_n = 1u;
                        uint32_t next_p = 0;
                        while (total_blks + run_n < cap_blocks &&
                               get_inode_block(ino_raw, run_lbn + run_n, next_p) &&
                               next_p == run_phys + run_n) {
                            ++run_n;
                        }
                    }
                    for (uint32_t k = 0; k < run_n; ++k) (void)blk_cache.invalidate(run_phys + k);
                    const uint32_t rel_off = total_blks * block_size;
                    const uint32_t bytes = run_n * block_size;
                    if (!can_zc) __builtin_memcpy(run_buf + rel_off, src + written + rel_off, bytes);
                    breqs[nruns++] = usr::BlkBatchReq{
                        true, base_off + rel_off, disk_offset(run_phys), bytes};
                    total_blks += run_n;
                    if (nomem_err) break;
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
                        reply_status = abi::kErrIo;
                        break;
                    }
                    written += static_cast<size_t>(total_blks) * block_size;
                    if (io_err) { reply_status = abi::kErrIo; break; }
                    if (nomem_err) { reply_status = abi::kErrNoMem; break; }
                    continue;
                }
                if (io_err) { reply_status = abi::kErrIo; break; }
                if (nomem_err) { reply_status = abi::kErrNoMem; break; }
            }

            size_t chunk = block_size - boff;
            if (chunk > rem) chunk = rem;
            uint32_t phys;
            if (!get_inode_block(ino_raw, lbn, phys)) {
                reply_status = abi::kErrIo;
                break;
            }
            bool is_new = false;
            if (phys == 0) {
                uint32_t nb = 0;
                if (!alloc_block_run(1u, nb, false) || !set_inode_block(ino, ino_raw, lbn, nb)) {
                    if (nb) free_block(nb);
                    reply_status = abi::kErrNoMem;
                    break;
                }
                phys = nb;
                wr_le32(ino_raw + ext2::kInoBlocks, rd_le32(ino_raw + ext2::kInoBlocks) + sec_per_blk);
                is_new = true;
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
        const uint32_t end_off = foff + static_cast<uint32_t>(written);
        if (end_off > size_of(ino_raw)) {
            wr_le32(ino_raw + ext2::kInoSize, end_off);
        }
        const uint32_t now = read_rtc_epoch(*ring);
        wr_le32(ino_raw + ext2::kInoCtime, now);
        wr_le32(ino_raw + ext2::kInoMtime, now);
        if (!write_inode(ino, ino_raw)) return abi::kErrIo;
        return written ? static_cast<int32_t>(written) : reply_status;
    }

    struct Page {
        uint32_t ino, offset, id;
        char* data;
        bool writable;
    };
    usr::Vec<Page> pages;
    uint32_t page_size = 0;

    // Keep one frame per (inode, page offset), including overlapping maps.
    size_t first_page(uint32_t ino, uint32_t offset) const {
        size_t lo = 0, hi = pages.size();
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2;
            const Page& p = pages[mid];
            if (p.ino < ino || (p.ino == ino && p.offset < offset)) lo = mid + 1;
            else hi = mid;
        }
        return lo;
    }

    int32_t map_file(uint32_t ino, const abi::IpcMsg& msg, usr::Vec<uint32_t>& ids) {
        uint8_t raw[128];
        if (!read_inode(ino, raw)) return abi::kErrIo;
        const bool write = msg.file_offset & 1;
        const uint32_t start = static_cast<uint32_t>(msg.file_offset) & ~1u;
        page_size = static_cast<uint32_t>(msg.file_offset >> 32);
        if ((rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) != ext2::kSIfreg ||
            !page_size || !msg.len || msg.len % page_size || start % page_size ||
            start + static_cast<uint64_t>(msg.len) - page_size >= rd_le32(raw + ext2::kInoSize)) return abi::kErrInval;
        if (!ids.reserve(msg.len / page_size)) return abi::kErrNoMem;
        uint32_t next = start;
        for (uint32_t j = 0; j < msg.len; j += page_size) {
            const uint32_t at = start + j;
            const size_t i = first_page(ino, at);
            if (i == pages.size() || pages[i].ino != ino || pages[i].offset != at) {
                if (!pages.reserve(pages.size() + 1)) return abi::kErrNoMem;
                const int32_t id = usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, page_size,
                                                                      abi::kShmPrivate, 0));
                if (id <= 0) return abi::kErrNoMem;
                char* data = reinterpret_cast<char*>(usr::shm_map(*ring, id, page_size));
                if (!data || read_file(raw, at, data, page_size, next) < 0) {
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
    void mapped_io(uint32_t ino, uint32_t off, size_t len, char* dst, const char* src) {
        if (pages.empty() || !len) return;
        for (size_t i = first_page(ino, off & ~(page_size - 1)); i < pages.size(); ++i) {
            auto& p = pages[i];
            if (p.ino != ino || static_cast<uint64_t>(p.offset) >= static_cast<uint64_t>(off) + len) break;
            const uint32_t from = p.offset < off ? off - p.offset : 0;
            const uint32_t pos = p.offset + from - off;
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
                    const uint32_t size = rd_le32(raw + ext2::kInoSize);
                    const uint32_t n = p.offset >= size ? 0 : size - p.offset < page_size ? size - p.offset : page_size;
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
                return blk_io_direct(true, static_cast<uint32_t>(blk), data);
            });
        }

        struct DirtyBlk {
            uint32_t blk;
            uint32_t slot;
        };
        usr::Vec<DirtyBlk> dirty;
        const uint32_t slots = blk_cache.slot_count();
        for (uint32_t i = 0; i < slots; ++i) {
            if (!blk_cache.is_valid(i) || !blk_cache.is_dirty(i)) continue;
            if (!journal.may_write(static_cast<uint32_t>(blk_cache.slot_key(i)), data_only)) continue;
            if (!dirty.push(DirtyBlk{static_cast<uint32_t>(blk_cache.slot_key(i)), i})) {
                return blk_cache.flush_all([&](uint64_t blk, uint8_t* data) {
                    return blk_io_direct(true, static_cast<uint32_t>(blk), data);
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
                const uint32_t start_blk = dirty[pos].blk;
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
        wr_le32(rdir + 0, 2); wr_le16(rdir + 4, 12); rdir[6] = 1; rdir[7] = 2; rdir[8] = '.';
        wr_le32(rdir + 12, 2); wr_le16(rdir + 16, 12); rdir[18] = 2; rdir[19] = 2; rdir[20] = '.'; rdir[21] = '.';
        wr_le32(rdir + 24, 11); wr_le16(rdir + 28, 1000); rdir[30] = 3; rdir[31] = 2;
        rdir[32] = 'e'; rdir[33] = 't'; rdir[34] = 'c';

        // Inode 11: /etc (dir, block 10)
        uint8_t* e = ino_ptr(11);
        wr_le16(e + ext2::kInoMode, ext2::kSIfdir | 0755); wr_le32(e + ext2::kInoSize, 1024); wr_le16(e + ext2::kInoLinksCount, 2); wr_le32(e + ext2::kInoBlocks, 2); wr_le32(e + ext2::kInoBlock, 10);
        uint8_t* edir = g_mem_disk + 10 * 1024;
        wr_le32(edir + 0, 11); wr_le16(edir + 4, 12); edir[6] = 1; edir[7] = 2; edir[8] = '.';
        wr_le32(edir + 12, 2); wr_le16(edir + 16, 12); edir[18] = 2; edir[19] = 2; edir[20] = '.'; edir[21] = '.';
        wr_le32(edir + 24, 12); wr_le16(edir + 28, 1000); edir[30] = 9; edir[31] = 1;
        static constexpr char kHn[] = "hello.txt";
        for (size_t i = 0; i < 9; ++i) edir[32 + i] = static_cast<uint8_t>(kHn[i]);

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
        if (!ok) return load_groups();
        if (!load_groups()) return false;
        const char* const damaged = journal.load(*this, rw);
        if (journal.replayed()) {
            blk_cache.invalidate_all();
            inode_cache.invalidate_all();
            const uint8_t* block = cache_get(super_block());
            if (!block || !readable(block + super_in_block())) return false;
            __builtin_memcpy(sb_raw, block + super_in_block(), sizeof(sb_raw));
            if (!parse_super() || !load_groups()) return false;
        }
        const char* const why = why_read_only(sb_raw);
        read_only = !rw ? "not mounted with rw" : damaged ? damaged : why;
        if (read_only && rw) usr::KlogLine(*ring).s("[ext2] mounted read only: ").s(read_only);
        else if (damaged) usr::KlogLine(*ring).s("[ext2] ").s(damaged);
        return true;
    }

    // This and load_groups() run again after a replay.
    bool parse_super() {
        const uint32_t old_block_size = block_size;
        inodes_count      = rd_le32(sb_raw + ext2::kSbInodesCount);
        blocks_count      = rd_le32(sb_raw + ext2::kSbBlocksCount);
        free_blocks_count = rd_le32(sb_raw + ext2::kSbFreeBlocksCount);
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
        const uint32_t rev = rd_le32(sb_raw + ext2::kSbRevLevel);
        inode_size        = (rev >= ext2::kDynamicRev) ? rd_le16(sb_raw + ext2::kSbInodeSize) : ext2::kGoodOldInodeSize;
        if (inode_size < ext2::kGoodOldInodeSize) inode_size = ext2::kGoodOldInodeSize;
        feature_incompat  = (rev >= ext2::kDynamicRev) ? rd_le32(sb_raw + ext2::kSbFeatureIncompat) : 0u;
        feature_ro_compat = (rev >= ext2::kDynamicRev) ? rd_le32(sb_raw + ext2::kSbFeatureRoCompat) : 0u;
        want_extra_isize  = (rev >= ext2::kDynamicRev) ? rd_le16(sb_raw + ext2::kSbWantExtraIsize) : 0u;
        is_ext4           = (feature_incompat & ext2::kIncompatExtents) != 0;
        has_metadata_csum = (feature_ro_compat & ext2::kRoCompatMetadataCsum) != 0u;
        csum_seed         = !has_metadata_csum ? 0u
                            : (feature_incompat & ext2::kIncompatCsumSeed) ? rd_le32(sb_raw + ext2::kSbChecksumSeed)
                            : usr::crc32c(~0u, sb_raw + ext2::kSbUuid, ext2::kUuidLen);
        desc_size         = ((feature_incompat & ext2::kIncompat64Bit) != 0) ? rd_le16(sb_raw + ext2::kSbDescSize) : ext2::kDescSize;
        if (desc_size < ext2::kDescSize) desc_size = ext2::kDescSize;
        if (desc_size > ext2::kDescSize64) desc_size = ext2::kDescSize64;
        const uint32_t data_blks = (blocks_count > first_data_block) ? (blocks_count - first_data_block) : 1u;
        num_groups = (data_blks + blocks_per_group - 1u) / blocks_per_group;
        if (num_groups == 0) num_groups = 1u;
        if (num_groups > 65536u) num_groups = 65536u;
        const uint32_t gd_bytes = num_groups * desc_size;
        gd_blocks = (gd_bytes + block_size - 1u) / block_size;
        return true;
    }

    bool load_groups() {
        if (gd_raw) usr::cache_kmap_free(*ring, gd_raw, gd_map_bytes);
        gd_raw = reinterpret_cast<uint8_t*>(
            usr::cache_kmap_alloc(*ring, static_cast<size_t>(gd_blocks) * block_size, &gd_map_bytes));
        if (!gd_raw) return false;
        sb_gd_dirty = false;

        const uint32_t gd_blk = (block_size == 1024u) ? 2u : 1u;
        for (uint32_t b = 0; b < gd_blocks; ++b) {
            if (!read_block(gd_blk + b, gd_raw + static_cast<size_t>(b) * block_size)) return false;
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
    uint32_t next_off; // end of the last read, to detect sequential reads
    bool deleted;      // has no name any more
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
    const uint32_t ino = fs.alloc_inode();
    if (ino == 0) return abi::kErrNoMem;
    uint8_t* const raw = at.node.raw;
    __builtin_memset(raw, 0, sizeof(at.node.raw));
    const uint32_t now = read_rtc_epoch(ring);
    wr_le16(raw + ext2::kInoMode, mode & ext2::kSIfmt);
    Ext2Fs::set_owner(raw, who.creates(Ext2Fs::owner(at.dir), mode & 07777u, false));
    wr_le32(raw + ext2::kInoAtime, now);
    wr_le32(raw + ext2::kInoCtime, now);
    wr_le32(raw + ext2::kInoMtime, now);
    wr_le16(raw + ext2::kInoLinksCount, 1u);
    bool ok = true;
    uint32_t phys = 0;
    if (!target) {
        if (fs.is_ext4 && (mode & ext2::kSIfmt) == ext2::kSIfreg) Ext2Fs::ext4_init_inode_extents(raw);
    } else {
        wr_le32(raw + ext2::kInoSize, target_len);
        if (target_len <= ext2::kFastSymlinkMax) {
            __builtin_memcpy(raw + ext2::kInoBlock, target, target_len);
        } else {
            static uint8_t block[4096];
            phys = fs.alloc_block();
            __builtin_memset(block, 0, fs.block_size);
            __builtin_memcpy(block, target, target_len);
            ok = phys != 0 && fs.write_block(phys, block);
            wr_le32(raw + ext2::kInoBlocks, fs.sec_per_blk);
            if (fs.is_ext4) {
                Ext2Fs::ext4_init_inode_extents(raw);
                ok = ok && fs.set_inode_block(ino, raw, 0, phys);
            } else {
                wr_le32(raw + ext2::kInoBlock, phys);
            }
        }
    }
    if (ok && fs.write_inode(ino, raw) &&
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
    const bool ctl = usr::str_eq(pv.data(), pv.len(), ".ctl");
    if (usr::is_fs_space(pv)) return usr::open_fs_space(msg.file_offset);
    if (ctl || usr::str_eq(pv.data(), pv.len(), ".statfs"))
        return abi::must_create(flags) ? abi::kErrExists : static_cast<int32_t>(ctl ? kCtlFid : kStatFsFid);
    const usr::Client who(ring, msg);
    Walked at;
    const int32_t found = walk(fs, who, pv, abi::follow_open(flags), at);
    int32_t status = usr::may_open(fs, who, found, at, flags);
    if (status == abi::kErrOk && found < 0)
        status = make_node(fs, ring, who, at, ext2::kSIfreg | abi::creation_mode(flags, 0644u));
    if (status < 0) return status;
    if (at.node.type() == ext2::kSIfifo && (msg.reserved & abi::kIpcFlagLink)) return abi::kErrNoBatch;
    if (found == abi::kErrOk && at.node.type() != ext2::kSIfifo && (flags & (abi::kOpenWrite | abi::kOpenTrunc)) != 0) {
        if (!fs.begin_write()) return abi::kErrPerm;
        // O_TRUNC on existing regular file: free data blocks and reset size to 0.
        if ((flags & abi::kOpenTrunc) != 0 && at.node.type() == ext2::kSIfreg) {
            const uint64_t old = rd_le32(at.node.raw + ext2::kInoSize);
            const uint64_t zlen = (old + fs.page_size - 1u) & ~(static_cast<uint64_t>(fs.page_size) - 1u);
            fs.mapped_io(at.node.ino, 0, static_cast<size_t>(zlen), nullptr, nullptr);
            fs.free_inode_blocks(at.node.raw);
            fs.settle_released(fs.write_inode(at.node.ino, at.node.raw));
        }
    }
    const int32_t slot = g_fids.free_slot();
    if (slot < 0) return abi::kErrNoMem;
    g_fids[slot].used = true;
    g_fids[slot].readable = (flags & abi::kOpenRead) != 0;
    g_fids[slot].writable = (flags & abi::kOpenWrite) != 0;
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
    if (op == Op::kReadlink) return fs.read_link(raw, page, 4096);
    if (op == Op::kStat || op == Op::kLstat) {
        const abi::FileAttributes a{ino, mode, rd_le32(raw + ext2::kInoSize), rd_le32(raw + ext2::kInoBlocks),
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
    if (op == Op::kSetTimes) {
        wr_le32(raw + ext2::kInoAtime, a.atime);
        wr_le32(raw + ext2::kInoMtime, a.mtime);
    }
    if (!fs.begin_write()) return abi::kErrPerm;
    wr_le32(raw + ext2::kInoCtime, read_rtc_epoch(ring));
    return fs.write_inode(ino, raw) ? 0 : abi::kErrIo;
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
        abi::kServeFileControl | abi::kServeMap | abi::kServeFsSpace | (fs.read_only ? abi::kServeReadOnly : 0u), 102);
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
        if (rd_le16(sb + ext2::kSbMagic) != ext2::kMagic ||
            rd_le32(sb + ext2::kSbBlocksCount) != fs.blocks_count ||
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
    for (bool ending = false;;) {
        fs.journal.end_op();
        auto recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 103);
        fs.journal.ends_wait(recv);
        if (usr::ipc_recv(ring, recv) <= 0) continue;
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
        uint32_t stat_high = 0, fifo = 0, regular = 0;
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
                if (!file.readable || ((msg.file_offset & 1) && !file.writable)) reply_status = abi::kErrPerm;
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
                const uint32_t used_b = (fs.blocks_count >= fs.free_blocks_count) ? (fs.blocks_count - fs.free_blocks_count) : 0u;
                const uint32_t used_i = (fs.inodes_count >= fs.free_inodes_count) ? (fs.inodes_count - fs.free_inodes_count) : 0u;
                const size_t sp = usr::fmt_buf(sbuf, "blocks=%u/%u inodes=%u/%u blksize=%u\n",
                                               used_b, fs.blocks_count, used_i, fs.inodes_count, fs.block_size);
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
                                                    g_fids[fid - 1].next_off, msg.shm_id, msg.shm_offset);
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
            } else {
                const uint32_t ino = g_fids[fid - 1].ino;
                if (!fs.read_inode(ino, raw) || (rd_le16(raw + ext2::kInoMode) & ext2::kSIfmt) != ext2::kSIfreg) {
                    reply_status = abi::kErrInval;
                } else {
                    const uint32_t old = rd_le32(raw + ext2::kInoSize);
                    if (!fs.resize_inode(raw, msg.file_offset, ino)) {
                        fs.settle_released(false);
                        reply_status = abi::kErrNotImpl;
                        goto send_reply;
                    }
                    if (old > msg.file_offset) {
                        const uint64_t end = (static_cast<uint64_t>(old) + fs.page_size - 1u) & ~(static_cast<uint64_t>(fs.page_size) - 1u);
                        fs.mapped_io(ino, msg.file_offset, static_cast<size_t>(end - msg.file_offset), nullptr, nullptr);
                    } else if (msg.file_offset > old) {
                        fs.mapped_io(ino, old, msg.file_offset - old, nullptr, nullptr);
                    }
                    const uint32_t now = read_rtc_epoch(ring);
                    wr_le32(raw + ext2::kInoCtime, now);
                    wr_le32(raw + ext2::kInoMtime, now);
                    const bool written = fs.write_inode(ino, raw);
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
                    ok_ctl = fs.fsync_all();
                    io_error = !ok_ctl;
                } else if (usr::str_eq(cmd, clen, "unmount")) {
                    // Only init can give up the root volume during an orderly reboot.
                    bool in_use = !fs.pages.empty() || (args.root && msg.client_id != 0) || !args.dev;
                    for (size_t i = 0; i < g_fids.size(); ++i) in_use |= g_fids[i].used;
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
            } else if (!g_fids[fid - 1].writable) {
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
                    const uint32_t old_size = rd_le32(ino_raw + ext2::kInoSize);
                    const uint64_t foff = (msg.reserved & abi::kIpcFlagAppend) ? old_size : msg.file_offset;
                    reply_status = fs.write_file(ino, ino_raw, foff, src, wlen,
                                                 client_page ? msg.shm_id : 0u, client_page ? msg.shm_offset : 0u);
                    if (reply_status > 0) {
                        if (foff > old_size) fs.mapped_io(ino, old_size, foff - old_size, nullptr, nullptr);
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
                const uint32_t nino = fs.alloc_inode(true);
                const uint32_t blk = (nino != 0) ? fs.alloc_block() : 0;
                if (nino == 0 || blk == 0) {
                    if (blk != 0) fs.free_block(blk);
                    if (nino != 0) fs.free_inode(nino, true);
                    reply_status = abi::kErrNoMem;
                } else {
                    static uint8_t dbuf[4096];
                    for (uint32_t k = 0; k < fs.block_size; ++k) dbuf[k] = 0;
                    wr_le32(dbuf + 0, nino); wr_le16(dbuf + 4, 12); dbuf[6] = 1; dbuf[7] = 2; dbuf[8] = '.';
                    wr_le32(dbuf + 12, parent_ino);
                    const uint32_t dir_lim = fs.has_metadata_csum ? (fs.block_size - 12u) : fs.block_size;
                    wr_le16(dbuf + 16, static_cast<uint16_t>(dir_lim - 12u));
                    dbuf[18] = 2; dbuf[19] = 2; dbuf[20] = '.'; dbuf[21] = '.';

                    uint8_t raw[128]{};
                    const uint32_t now = read_rtc_epoch(ring);
                    wr_le16(raw + ext2::kInoMode, ext2::kSIfdir);
                    Ext2Fs::set_owner(raw, who.creates(Ext2Fs::owner(at.dir), abi::creation_mode(msg.file_offset, 0755u), true));
                    wr_le32(raw + ext2::kInoSize, fs.block_size);
                    wr_le32(raw + ext2::kInoAtime, now);
                    wr_le32(raw + ext2::kInoCtime, now);
                    wr_le32(raw + ext2::kInoMtime, now);
                    wr_le16(raw + ext2::kInoLinksCount, 2u);     // i_links_count = 2 (. and parent)
                    wr_le32(raw + ext2::kInoBlocks, fs.sec_per_blk);
                    if (fs.is_ext4) {
                        Ext2Fs::ext4_init_inode_extents(raw);
                        fs.set_inode_block(nino, raw, 0, blk);
                    } else {
                        wr_le32(raw + ext2::kInoBlock, blk);
                    }
                    fs.stamp_dir_block(nino, raw, dbuf);
                    fs.write_block(blk, dbuf);
                    if (!fs.write_inode(nino, raw) || !fs.dir_add_entry(parent_ino, nino, at.name, at.len, ext2::kFtDir)) {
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
                        if (up == ino || dp == ino) {
                            reply_status = abi::kErrInval;
                            goto send_reply;
                        }
                    }
                    const uint32_t old_dst = to_found == abi::kErrOk ? to.node.ino : 0u;
                    if (old_dst == ino) goto send_reply;
                    if (old_dst != 0) {
                        uint8_t* const oraw = to.node.raw;
                        const uint16_t otype = to.node.type();
                        const bool odir = otype == ext2::kSIfdir;
                        if (odir != (ftype == 2u) || (odir && !fs.dir_is_empty(old_dst))) {
                            reply_status = odir != (ftype == 2u) ? abi::kErrInval : abi::kErrNotEmpty;
                            goto send_reply;
                        }
                        uint32_t rem_ino = 0;
                        if (!fs.dir_remove_entry(dp, to.name, to.len, &rem_ino)) {
                            reply_status = abi::kErrNoEnt;
                            goto send_reply;
                        }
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
                    uint32_t moved_ino = 0;
                    if (!fs.dir_add_entry(dp, ino, to.name, to.len, ftype)) {
                        reply_status = abi::kErrNoMem;
                    } else if (!fs.dir_remove_entry(sp, from.name, from.len, &moved_ino)) {
                        reply_status = abi::kErrInval;
                    } else if (ftype == 2u && sp != dp) {
                        // Cross-directory move of a subdirectory: update ".." and parent link counts.
                        fs.dir_set_dotdot(ino, dp);
                        fs.adjust_parent_links(sp, -1);
                        fs.adjust_parent_links(dp, 1);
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
                const uint32_t size = rd_le32(raw + ext2::kInoSize);
                const uint16_t type = mode & ext2::kSIfmt;
                const uint32_t kind = type == ext2::kSIfdir ? 2u : type == ext2::kSIflnk ? 3u : type == ext2::kSIfifo ? 5u : 1u;
                abi::StatInfo st{};
                st.size = size;
                stat_high = size >> 28;
                st.kind = kind;
                if (!is_path_shm && msg.shm_id != 0) {
                    if (msg.shm_offset > 4096u || sizeof(abi::StatInfo) > 4096u - msg.shm_offset || !client_page) {
                        reply_status = abi::kErrInval;
                    } else {
                        const auto* s = reinterpret_cast<const uint8_t*>(&st);
                        for (size_t i = 0; i < sizeof(st); ++i) client_page[msg.shm_offset + i] = static_cast<char>(s[i]);
                        reply_status = static_cast<int32_t>((kind << 28) | (size & 0x0FFFFFFFu));
                    }
                } else {
                    reply_status = static_cast<int32_t>((kind << 28) | (size & 0x0FFFFFFFu));
                }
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
        if (stat_high) {
            reply.aux[0] = abi::kReplyStat;
            reply.aux[1] = stat_high;
        }
        usr::reply_link(reply);
        usr::ring_call(ring, reply);
        if (op == static_cast<uint32_t>(abi::OpCode::kMap) && reply_status < 0) fs.flush_pages(true);
        if (ending) usr::exit(ring, 0);
    }
}
