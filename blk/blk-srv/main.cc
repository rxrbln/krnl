// Block device server exposing raw disks and MBR/GPT/APM partitions under /dev/blk*
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "common/stop.h"
#include "common/pci_client.h"
#include "common/pm_hook.h"

KRNL_MOD_NAME("blk-srv");
KRNL_MOD_ROLE("blk");
KRNL_MOD_AUTO(1);
KRNL_MATCH_PCI_CLASS("01:*");
KRNL_MATCH_PCI_CLASS("08:05");
KRNL_MATCH_PCI_CLASS("0c:00");
KRNL_MATCH_PCI_CLASS("0c:04");
KRNL_MATCH_DT("virtio,mmio");
KRNL_MATCH_DT("snps,dw-mshc");
KRNL_MATCH_DT("starfive,jh7110-mmc");
KRNL_MATCH_DT("allwinner,sun50i-a64-mmc");
KRNL_MATCH_DT("brcm,bcm2711-emmc2");
KRNL_MATCH_DT("brcm,bcm2835-sdhost");
KRNL_MATCH_DT("brcm,bcm2835-sdhci");
KRNL_MATCH_DT("sdhci");
KRNL_MATCH_DT("dw-mmc");
#include "abi/endian.h"
#include "blk-srv/crypt.h"
#include "blk-srv/lvm2.h"
#include "blk-srv/partitions.h"
#include "common/klog.h"
#include "common/lru_cache.h"
#include "common/mem.h"
#include "common/ring_client.h"
#include "crypto/wipe.h"
#include "drivers/blk_drv.h"
#include "blk-srv/tape_stream.h"
#include "usr/usr.h"

namespace {

inline void mb() { blk::blk_mb(); }

constexpr size_t kMaxShmPages = 256; // pinned pages per client SHM: up to 1 MiB pipelined ring buffer
constexpr size_t kMaxSgSegs   = 64;  // up to 256 KiB per individual scatter/gather request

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

// Next part of `left` bytes for read_sector/write_sector: whole native sectors first, then a partial one
uint32_t copy_chunk(const blk::BlkDev* dev, uint32_t left) {
    const uint32_t ss = dev->sector_size ? dev->sector_size : 512u;
    const uint32_t cap = dev->max_copy_bytes >= ss ? (dev->max_copy_bytes & ~(ss - 1u)) : ss;
    if (left > cap) return cap;
    return left > ss ? (left & ~(ss - 1u)) : left;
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
    // fid (> 0) on success, kErrBusy on conflict
    int32_t claim(uint32_t disk, uint64_t lo, uint64_t hi, bool excl) {
        for (const Open& o : v_) if (excl && o.excl && o.disk == disk && o.lo < hi && lo < o.hi) return abi::kErrBusy;
        do next_ = (next_ + 1) & 0x7fffffffu; while (!next_ || find(next_) < v_.size());
        return v_.push(Open{next_, disk, lo, hi, excl}) ? static_cast<int32_t>(next_) : static_cast<int32_t>(abi::kErrNoMem);
    }

    bool in_use(uint32_t disk) const {
        for (const Open& o : v_) if (o.disk == disk) return true;
        return false;
    }

    size_t count() const { return v_.size(); }

    void release(uint32_t fid) {
        const size_t i = find(fid);
        if (i < v_.size()) drop(i);
    }

    void forget_disk(uint32_t disk) {
        for (size_t i = v_.size(); i-- > 0;) if (v_[i].disk == disk) drop(i);
    }

private:
    struct Open {
        uint32_t fid;
        uint32_t disk;
        uint64_t lo, hi; // sectors [lo, hi)
        bool excl;
    };

    size_t find(uint32_t fid) const {
        size_t i = 0;
        while (i < v_.size() && v_[i].fid != fid) ++i;
        return i;
    }
    void drop(size_t i) {
        v_[i] = v_.back();
        v_.pop();
    }

    usr::Vec<Open> v_;
    uint32_t next_ = 0;
};

// --- Disks ---

constexpr uint32_t kPageBytes = 4096;
constexpr uint32_t kRequestBytes = 262144;            // largest read or write (256 KiB)
constexpr uint32_t kKeyShift = 48;                    // a cache key is the number of the disk, then that of the page

struct Disk {
    uint32_t     number = 0;
    blk::BlkDev* dev = nullptr; // null: RAM disk
    uint8_t*     ram = nullptr;
    int32_t      ep = -1, ep_name = -1, ep_parts = -1, ep_cdda = -1, ep_flash = -1;
    uint32_t     hold = 0;      // open file with which an encrypted volume holds what it lies on
    const char*  scheme = "none";
    mutable bool written = false; // since the drive has last written its cache
    mutable uint64_t ra_next_page = ~0ULL; // adaptive sequential read-ahead tracker
    mutable uint32_t ra_window = 1u;
    usr::Vec<blk::Partition> parts{};
    const char* name() const { return dev ? dev->name : "ramdisk"; }
    uint32_t sector_size() const {
        const uint32_t ss = dev ? dev->sector_size : 512u;
        return (ss == 512u || ss == 1024u || ss == 2048u || ss == 4096u) ? ss : 512u;
    }
    uint32_t page_sectors() const { return kPageBytes / sector_size(); }
    bool is_whole(int32_t e) const { return e == ep || e == ep_name; }
};

abi::IoRing g_ring;
usr::Vec<Disk*> g_disks; // sorted by number
constexpr uint32_t kUnnumbered = ~0u;
struct Slot {
    uint32_t number;
    blk::BlkDev* dev;
    bool detached = false;
    int32_t ep_empty = -1; // serves the path of the disk while none is in: opens get kErrNoMedium
};
usr::Vec<Slot> g_slots; // persistent controllers, including empty sockets
OpenTable g_opens;
// Opens that found their disk changed, or a drive empty that is only asked now: answered once the slot has
// taken up the disk that is in, with kErrAgain so that the client asks again and opens that one.
struct Reopen {
    uint32_t req_id;
    uint32_t number; // of the disk, to tell whether one is in then
};
usr::Vec<Reopen> g_reopen;
constexpr int32_t kReplyLater = INT32_MIN;
usr::BlockLruCache g_cache; // of all disks
uint32_t g_dma_multi = 0;
uint32_t g_ra_pages = 0;
uint32_t g_flush_merges = 0;
uint32_t g_batch_ios = 0;
uint8_t* g_ra_buf = nullptr;
constexpr uint32_t kMaxRaPages = 32u;  // up to 128 KiB per sequential read-ahead or coalesced flush burst
constexpr size_t   kMaxIpcBatch = abi::kRingCapacity - 1u; // 15 replies + 1 recv fit in one 16-slot IoRing

blk::DmaMem g_dma; // buffer for drivers that only do DMA
uint32_t g_pid = 0;
constexpr size_t kMaxControllers = 2; // others stay free for isolated drivers

constexpr uint32_t kRamdiskFirst = 64, kRamdiskSectors = 448; // 224 KiB, the rest reads as zeros

Disk* find_disk(uint32_t number) {
    for (Disk* d : g_disks) if (d->number == number) return d;
    return nullptr;
}

int32_t serve(const char* path, uint32_t flags) {
    return usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(path), usr::cstr_len(path), flags, 102));
}

void unserve(int32_t ep) {
    if (ep >= 0) usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kUnserve, static_cast<uint32_t>(ep), 0, 0, 0, 102));
}

// "/dev/blk<number>" followed by `suffix` and `n` unless that is 0
struct Path {
    char text[48]{};
    explicit Path(uint32_t number, const char* suffix = "", uint32_t n = 0) {
        if (n) (void)usr::fmt_buf(text, "/dev/blk%u%s%u", number, suffix, n);
        else (void)usr::fmt_buf(text, "/dev/blk%u%s", number, suffix);
    }
};

// The name below /dev/mapper of a volume that is made here, else null
const char* mapped_name(const blk::BlkDev* dev) {
    return blk::is_lvm_dev(dev) ? dev->name + sizeof("lvm:") - 1u : blk::is_crypt_dev(dev) ? dev->name + sizeof("crypt:") - 1u : nullptr;
}

// The buffer grows with the disks; no transfer is going on.
void setup_dma(const blk::BlkDev* dev) {
    if (!dev || !dev->io_direct_batch) return;
    constexpr uint32_t kBounceMax = 65536u;
    const uint32_t want = dev->max_dma_bytes >= kBounceMax ? kBounceMax : kPageBytes;
    for (uint32_t bytes = want; bytes > g_dma.bytes; bytes = bytes > kPageBytes ? kPageBytes : 0u) {
        blk::DmaMem mem;
        if (!mem.alloc(g_ring, bytes, blk::kDma32)) continue;
        g_dma.free(g_ring);
        g_dma = mem;
    }
}

// --- Transfers with a disk ---

bool ram_io(const Disk& d, bool write, uint64_t sec, uint8_t* buf, uint32_t bytes) {
    if (!d.ram) return false;
    const bool inside = sec >= kRamdiskFirst && sec - kRamdiskFirst <= kRamdiskSectors &&
                        (bytes + 511u) / 512u <= kRamdiskSectors - (sec - kRamdiskFirst);
    uint8_t* at = inside ? d.ram + static_cast<size_t>(sec - kRamdiskFirst) * 512u : nullptr;
    if (write && at) __builtin_memcpy(at, buf, bytes);
    else if (!write && at) __builtin_memcpy(buf, at, bytes);
    else if (!write) __builtin_memset(buf, 0, bytes);
    return true;
}

bool dma_io(blk::BlkDev* dev, bool write, uint64_t sec, uint8_t* buf, uint32_t bytes) {
    const uint32_t ss = dev->sector_size ? dev->sector_size : 512u;
    auto* dma = reinterpret_cast<uint8_t*>(g_dma.va);
    uint32_t most = g_dma.bytes & ~(ss - 1u);
    if (dev->max_dma_bytes >= ss && dev->max_dma_bytes < most) most = dev->max_dma_bytes & ~(ss - 1u);
    if (!most) return false;
    for (uint32_t off = 0, chunk; off < bytes; off += chunk) {
        chunk = bytes - off < most ? bytes - off : most;
        if (write) fast_copy(dma, buf + off, chunk);
        const blk::DirectReq req{write, sec + off / ss, g_dma.pa, chunk, 0};
        mb();
        const bool ok = dev->io_direct_batch(dev, g_ring, &req, 1);
        mb();
        if (!ok) return false;
        if (!write) fast_copy(buf + off, dma, chunk);
        if (chunk > ss) ++g_dma_multi;
    }
    return true;
}

bool disk_io(const Disk& d, bool write, uint64_t sec, void* data, uint32_t bytes) {
    auto* buf = static_cast<uint8_t*>(data);
    blk::BlkDev* dev = d.dev;
    if (!dev) return ram_io(d, write, sec, buf, bytes);
    if (write && !dev->write_sector) return false;
    const uint32_t ss = d.sector_size();
    d.written |= write;
    if (dev->io_direct_batch && g_dma.bytes && (bytes & (ss - 1u)) == 0) return dma_io(dev, write, sec, buf, bytes);
    mb();
    for (uint32_t off = 0, chunk; off < bytes; off += chunk) {
        chunk = copy_chunk(dev, bytes - off);
        char* at = reinterpret_cast<char*>(buf + off);
        if (!(write ? dev->write_sector(dev, g_ring, sec + off / ss, at, chunk) : dev->read_sector(dev, g_ring, sec + off / ss, at, chunk))) return false;
    }
    mb();
    return true;
}

// Between a disk and the memory of a client; false if the driver cannot do that, and it all has to be done otherwise.
bool direct_io(const Disk& d, bool write, uint64_t sec, const abi::IpcMsg& msg, uint32_t bytes, bool* ok) {
    blk::BlkDev* dev = d.dev;
    const uint32_t ss = d.sector_size();
    if (!dev || (write && !dev->write_sector) || ((bytes | msg.shm_offset) & (ss - 1u))) return false;
    if (dev->io_direct_shm && msg.shm_id != 0 && bytes <= kRequestBytes) {
        d.written |= write;
        mb();
        *ok = dev->io_direct_shm(dev, g_ring, write, sec, msg.shm_id, msg.shm_offset, bytes);
        mb();
        if (*ok && bytes > ss) ++g_dma_multi;
        return *ok || !blk::is_lvm_dev(dev);
    }
    const uint64_t shm_end = uint64_t{msg.shm_offset} + bytes;
    if (!dev->io_direct_sg || shm_end > uint64_t{kMaxShmPages} * kPageBytes) return false;
    const ShmPins* pins = resolve_client_shm_pages(g_ring, msg.shm_id, static_cast<uint32_t>((shm_end + kPageBytes - 1u) / kPageBytes));
    if (!pins) return false;
    for (uint32_t off = msg.shm_offset, left = bytes, take; left; off += take, left -= take) {
        const uint32_t pg = off / kPageBytes;
        const uint32_t in_page = off % kPageBytes;
        take = kPageBytes - in_page < left ? kPageBytes - in_page : left;
        if (pg >= pins->npages) return false;
        const uint64_t pa = pins->pa[pg] + in_page;
        if (dev->dma32 && pa + take > blk::kDma32) return false;
    }
    const uint32_t most = dev->max_dma_bytes & ~(ss - 1u);
    if (most == 0) return false;
    // A driver takes as many segments as max_dma_bytes has pages; data that starts within a page has one more.
    const size_t max_segs = most <= kPageBytes ? 1u : most / kPageBytes < kMaxSgSegs ? most / kPageBytes : kMaxSgSegs;
    d.written |= write;
    blk::SgSeg segs[kMaxSgSegs]{};
    size_t n = 0;
    uint32_t held = 0; // bytes in segs
    auto submit = [&] {
        mb();
        *ok = dev->io_direct_sg(dev, g_ring, write, sec, segs, n);
        mb();
        sec += held / ss;
        n = held = 0;
        return *ok;
    };
    *ok = true;
    for (uint32_t off = msg.shm_offset, left = bytes, take; left; off += take, left -= take) {
        if (held == most && !submit()) break;
        const uint32_t in_page = off % kPageBytes;
        take = kPageBytes - in_page < left ? kPageBytes - in_page : left;
        if (take > most - held) take = most - held;
        const uint64_t pa = pins->pa[off / kPageBytes] + in_page;
        if (dev->dma32 && pa + take > blk::kDma32) return false;
        const bool joins = n && segs[n - 1u].phys_addr + segs[n - 1u].byte_len == pa;
        if (!joins && n == max_segs && !submit()) break;
        if (joins) segs[n - 1u].byte_len += take;
        else segs[n++] = blk::SgSeg{pa, take};
        held += take;
    }
    if (*ok && held) submit();
    if (!*ok) g_shm.entry(msg.shm_id)->owner = msg.client_id; // the disk may still write there
    if (!*ok && blk::is_lvm_dev(dev)) return false; // another disk may have it
    if (*ok && bytes > ss) ++g_dma_multi;
    return true;
}

// Uncached native-sector bounce fallback (used for end-of-disk partial pages or unaligned I/O without cache).
bool unaligned_io(const Disk& d, bool write, uint64_t byte_off, uint8_t* data, uint32_t len) {
    const uint32_t ss = d.sector_size();
    uint8_t secbuf[kPageBytes];
    for (uint32_t done = 0, take; done < len; done += take) {
        const uint64_t lba = (byte_off + done) / ss;
        const auto off = static_cast<uint32_t>((byte_off + done) % ss);
        take = ss - off < len - done ? ss - off : len - done;
        if (!write || off != 0 || take < ss) {
            if (!disk_io(d, false, lba, secbuf, ss)) return false;
        }
        if (write) {
            fast_copy(secbuf + off, data + done, take);
            if (!disk_io(d, true, lba, secbuf, ss)) return false;
        } else {
            fast_copy(data + done, secbuf + off, take);
        }
    }
    return true;
}

// --- Cache ---

uint64_t page_key(const Disk& d, uint64_t page) { return static_cast<uint64_t>(d.number) << kKeyShift | page; }

bool write_page(uint64_t key, uint8_t* data) {
    const Disk* d = find_disk(static_cast<uint32_t>(key >> kKeyShift));
    return d && disk_io(*d, true, (key & ((uint64_t{1} << kKeyShift) - 1u)) * d->page_sectors(), data, kPageBytes);
}

uint8_t* ensure_ra_buf();

// False when the disk refuses a page, which then stays in the cache.
// Coalesces contiguous dirty pages into multi-page writes up to 64 KiB.
bool flush_disk(const Disk& d) {
    if (!g_cache.ready() || g_cache.stats().dirty_slots == 0) return true;
    struct DirtyPage {
        uint64_t page;
        uint32_t slot;
    };
    usr::Vec<DirtyPage> dirty;
    const uint32_t slots = g_cache.slot_count();
    for (uint32_t i = 0; i < slots; ++i) {
        if (!g_cache.is_valid(i) || !g_cache.is_dirty(i)) continue;
        const uint64_t key = g_cache.slot_key(i);
        if ((key >> kKeyShift) != d.number) continue;
        if (!dirty.push(DirtyPage{key & ((uint64_t{1} << kKeyShift) - 1u), i})) {
            // Fall back to uncoalesced per-page flush on OOM.
            return g_cache.flush_if([&](uint64_t k) { return (k >> kKeyShift) == d.number; }, write_page);
        }
    }
    if (dirty.empty()) return true;

    // Shell-sort dirty pages by page index ascending so adjacent pages coalesce.
    for (size_t gap = dirty.size() / 2u; gap > 0; gap /= 2u) {
        for (size_t i = gap; i < dirty.size(); ++i) {
            const DirtyPage tmp = dirty[i];
            size_t j = i;
            while (j >= gap && dirty[j - gap].page > tmp.page) {
                dirty[j] = dirty[j - gap];
                j -= gap;
            }
            dirty[j] = tmp;
        }
    }

    const uint32_t drv_bytes = d.dev
        ? ((d.dev->io_direct_batch && g_dma.bytes) ? g_dma.bytes : d.dev->max_copy_bytes)
        : kRequestBytes;
    uint32_t max_run = drv_bytes / kPageBytes;
    if (max_run > kMaxRaPages) max_run = kMaxRaPages;
    uint8_t* merge_buf = (max_run >= 2u) ? ensure_ra_buf() : nullptr;

    size_t idx = 0;
    while (idx < dirty.size()) {
        size_t run = 1u;
        if (merge_buf) {
            while (run < max_run && idx + run < dirty.size() &&
                   dirty[idx + run].page == dirty[idx].page + run) {
                ++run;
            }
        }
        const uint64_t start_sec = dirty[idx].page * d.page_sectors();
        if (run >= 2u && merge_buf) {
            for (size_t k = 0; k < run; ++k) {
                fast_copy(merge_buf + k * kPageBytes, g_cache.slot_data(dirty[idx + k].slot), kPageBytes);
            }
            if (!disk_io(d, true, start_sec, merge_buf, static_cast<uint32_t>(run) * kPageBytes)) {
                return false;
            }
            for (size_t k = 0; k < run; ++k) g_cache.mark_flushed(dirty[idx + k].slot);
            g_flush_merges += static_cast<uint32_t>(run - 1u);
        } else {
            if (!disk_io(d, true, start_sec, g_cache.slot_data(dirty[idx].slot), kPageBytes)) {
                return false;
            }
            g_cache.mark_flushed(dirty[idx].slot);
        }
        idx += run;
    }
    return true;
}

// The same, and the drive writes its own cache: the disk may lose its power then. For sync, fsync() and before a disk goes.
bool sync_disk(const Disk& d) {
    if (!flush_disk(d)) return false;
    if (d.written && d.dev && d.dev->sync && !d.dev->sync(d.dev, g_ring)) return false;
    d.written = false;
    return true;
}

bool sync_disks() {
    bool ok = true;
    for (const Disk* d : g_disks) ok &= sync_disk(*d);
    for (const Disk* d : g_disks) ok &= blk::lvm_quiesce(d->dev, g_ring);
    return ok;
}

// Before a transfer past the cache; a write also drops the pages it overlaps.
bool flush_range(const Disk& d, uint64_t byte_off, uint32_t len, bool drop) {
    if (!g_cache.ready() || !len || (!drop && g_cache.stats().dirty_slots == 0)) return true;
    const uint64_t first = byte_off / kPageBytes, last = (byte_off + len - 1u) / kPageBytes;
    for (uint64_t p = first; p <= last; ++p) {
        const uint32_t slot = g_cache.peek(page_key(d, p));
        if (slot != usr::kCacheNil && g_cache.is_dirty(slot) && !g_cache.flush_key(page_key(d, p), write_page)) return false;
    }
    for (uint64_t p = first; drop && p <= last; ++p) (void)g_cache.invalidate(page_key(d, p));
    return true;
}

uint8_t* ensure_ra_buf() {
    if (g_ra_buf) return g_ra_buf;
    uint64_t va = 0;
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kMap, 0, 0, kMaxRaPages * kPageBytes,
                                abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 207);
    sq.aux[0] = reinterpret_cast<uintptr_t>(&va);
    if (usr::ring_call(g_ring, sq) == 0 && va != 0) {
        g_ra_buf = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
    }
    return g_ra_buf;
}

bool try_readahead(const Disk& d, uint64_t page) {
    if (!d.dev || !g_cache.ready() || d.ra_window <= 1u) return false;
    uint32_t max_p = d.ra_window;
    const uint32_t cache_lim = g_cache.slot_count() / 4u;
    if (cache_lim < 2u) return false;
    if (max_p > cache_lim) max_p = cache_lim;
    if (max_p > kMaxRaPages) max_p = kMaxRaPages;
    // Only batch when the driver can actually transfer > 1 page per command
    const uint32_t drv_bytes = (d.dev->io_direct_batch && g_dma.bytes) ? g_dma.bytes : d.dev->max_copy_bytes;
    const uint32_t drv_lim = drv_bytes / kPageBytes;
    if (drv_lim < 2u) return false;
    if (max_p > drv_lim) max_p = drv_lim;
    if (d.dev->sectors != 0u) {
        const uint64_t total_pages = d.dev->sectors / d.page_sectors();
        if (page >= total_pages) return false;
        const uint64_t rem_pages = total_pages - page;
        if (max_p > rem_pages) max_p = static_cast<uint32_t>(rem_pages);
        if (max_p < 2u) return false;
    }

    uint32_t count = 0;
    while (count < max_p && g_cache.peek(page_key(d, page + count)) == usr::kCacheNil) ++count;
    if (count < 2u) return false;

    uint8_t* tmp = ensure_ra_buf();
    if (!tmp || !disk_io(d, false, page * d.page_sectors(), tmp, count * kPageBytes)) return false;

    for (uint32_t i = 0; i < count; ++i) {
        const uint64_t k = page_key(d, page + i);
        const uint32_t s = g_cache.insert_or_acquire(k, write_page);
        if (s != usr::kCacheNil) fast_copy(g_cache.slot_data(s), tmp + i * kPageBytes, kPageBytes);
    }
    d.ra_next_page = page + count;
    g_ra_pages += count - 1u;
    return g_cache.peek(page_key(d, page)) != usr::kCacheNil;
}

bool cached_io(const Disk& d, bool write, uint64_t byte_off, uint8_t* buf, uint32_t len) {
    if (write) d.ra_window = 1u;
    for (uint32_t done = 0, take; done < len; done += take) {
        const uint64_t at = byte_off + done, page = at / kPageBytes, key = page_key(d, page);
        const auto in_page = static_cast<uint32_t>(at % kPageBytes);
        take = kPageBytes - in_page < len - done ? kPageBytes - in_page : len - done;
        uint8_t* data = buf + done;
        uint32_t slot = g_cache.lookup(key);
        if (slot == usr::kCacheNil) {
            if (!write) {
                if (page == d.ra_next_page) {
                    if (d.ra_window < kMaxRaPages) d.ra_window *= 2u;
                    if (try_readahead(d, page)) slot = g_cache.lookup(key);
                } else {
                    d.ra_window = 1u;
                    d.ra_next_page = page + 1u;
                }
            }
            if (slot == usr::kCacheNil) {
                slot = g_cache.insert_or_acquire(key, write_page);
                const bool fill = !write || take < kPageBytes;
                if (slot == usr::kCacheNil || (fill && !disk_io(d, false, page * d.page_sectors(), g_cache.slot_data(slot), kPageBytes))) {
                    (void)g_cache.invalidate(key);
                    d.ra_window = 1u;
                    if (!unaligned_io(d, write, at, data, take)) return false;
                    continue;
                }
                if (!write) d.ra_next_page = page + 1u;
            }
        }
        uint8_t* cached = g_cache.slot_data(slot) + in_page;
        fast_copy(write ? cached : data, write ? data : cached, take);
        if (write) g_cache.mark_dirty(slot);
    }
    const uint32_t limit = g_cache.slot_count() * 3u / 4u;
    if (write && limit && g_cache.stats().dirty_slots >= limit)
        for (const Disk* each : g_disks) (void)flush_disk(*each); // what fails stays, and the next sync reports it
    return true;
}

// --- Disks that come and go ---

void add_disk(blk::BlkDev* dev, uint8_t* ram, uint32_t number) {
    auto* d = usr::make<Disk>();
    size_t at = 0;
    while (at < g_disks.size() && g_disks[at]->number < number) ++at;
    if (!d || !g_disks.push(d)) {
        usr::destroy(d);
        if (dev && !dev->media_ready && dev->release) dev->release(dev, g_ring);
        return;
    }
    for (size_t i = g_disks.size() - 1u; i > at; --i) g_disks[i] = g_disks[i - 1u];
    g_disks[at] = d;
    setup_dma(dev);
    d->number = number;
    d->dev = dev;
    d->ram = ram;
    d->ep = serve(Path(number).text, abi::kServeOpenNotify | abi::kServeBlock | abi::kServeFileControl);
    if (const char* name = mapped_name(dev)) {
        usr::Vec<char> path;
        if (path.fmt("/dev/mapper/%s", name) && path.push('\0')) d->ep_name = serve(path.data(), abi::kServeOpenNotify | abi::kServeBlock | abi::kServeFileControl);
    }
    if (dev) {
        d->scheme = blk::read_partitions(dev, g_ring, &d->parts);
        for (blk::Partition& p : d->parts) p.ep = serve(Path(number, "p", p.number).text, abi::kServeOpenNotify | abi::kServeBlock | abi::kServeFileControl);
    }
    d->ep_parts = serve(Path(number, ".parts").text, 0); // last: tells that the partitions are there
    if (dev && dev->read_cdda) d->ep_cdda = serve(Path(number, ".cdda").text, 0);
    if (dev && dev->flash) d->ep_flash = serve(Path(number, ".nand").text, 0);
    usr::KlogLine(g_ring).s("blk").u(number).s(": ").s(d->name()).s(" (").u(d->sector_size()).s("B), ").u(static_cast<uint32_t>(d->parts.size())).s(" partitions (").s(d->scheme).s(")");
}

Disk* disk_of(const blk::BlkDev* dev) {
    for (Disk* d : g_disks) if (dev && d->dev == dev) return d;
    return nullptr;
}

// Whether `top` is a volume on `d`
bool lies_on(const Disk& top, const Disk& d) { return blk::lvm_uses(top.dev, d.dev) || blk::crypt_uses(top.dev, d.dev); }

// All that volumes on the disk still have to write
bool sync_volumes(const Disk& d) {
    bool ok = true;
    for (const Disk* o : g_disks) if (lies_on(*o, d)) ok = sync_volumes(*o) && sync_disk(*o) && blk::lvm_quiesce(o->dev, g_ring) && ok;
    return ok;
}

// Whether the disk or a volume on it is open
bool in_use(const Disk& d) {
    if (g_opens.in_use(d.number)) return true;
    for (const Disk* o : g_disks) if (lies_on(*o, d) && in_use(*o)) return true;
    return false;
}

// Blocks in the cache are lost, clients get errors from here on. The volumes that cannot do without the disk go first.
void remove_disk(Disk* d) {
    for (size_t i = 0; i < g_disks.size();) {
        blk::BlkDev* const top = g_disks[i]->dev;
        if (blk::is_lvm_dev(top) ? blk::lvm_detach(top, g_ring, d->dev) : !lies_on(*g_disks[i], *d)) { ++i; continue; }
        remove_disk(g_disks[i]);
        i = 0;
    }
    if (d->ep_cdda >= 0) unserve(d->ep_cdda);
    unserve(d->ep_flash);
    unserve(d->ep_parts);
    for (const blk::Partition& p : d->parts) unserve(p.ep);
    unserve(d->ep_name);
    unserve(d->ep);
    g_opens.forget_disk(d->number);
    if (d->hold) g_opens.release(d->hold);
    for (uint32_t i = 0; blk::is_crypt_dev(d->dev) && i < g_cache.slot_count(); ++i)
        if (g_cache.is_valid(i) && g_cache.slot_key(i) >> kKeyShift == d->number) crypto::wipe(g_cache.slot_data(i), kPageBytes);
    if (blk::is_crypt_dev(d->dev) && g_ra_buf) crypto::wipe(g_ra_buf, kMaxRaPages * kPageBytes);
    const uint32_t lost = g_cache.invalidate_if([&](uint64_t key) { return key >> kKeyShift == d->number; });
    {
        usr::KlogLine log(g_ring);
        log.s("blk").u(d->number).s(": ").s(d->name()).s(" removed");
        if (lost) log.s(", ").u(lost * (kPageBytes / 1024u)).s(" KiB were not written");
    }
    size_t k = 0;
    for (Disk* o : g_disks) if (o != d) g_disks[k++] = o;
    g_disks.pop();
    if (d->dev && !d->dev->media_ready && d->dev->release) d->dev->release(d->dev, g_ring);
    usr::destroy(d);
}

// A tape drive is /dev/tape<n>, which rewinds when it is closed, and /dev/tape<n>.nr, which stays where it is.
struct Tape {
    uint32_t number = 0;
    blk::BlkDev* dev = nullptr;
    int32_t ep = -1, ep_nr = -1;
    usr::Vec<char> mem; // one record
    blk::TapeStream stream;
    uint32_t record = 0; // asked for with "record", 0: the default
    uint32_t fid = 0;    // of the one open, 0: free
    bool rewind = false;
};
usr::Vec<Tape*> g_tapes;
uint32_t g_tape_fid = 0;
char g_tape_reply[160]{};

struct TapeIo {
    blk::BlkDev* dev;
    int32_t read(char* buf, uint32_t len) { return dev->tape->read(dev, g_ring, buf, len); }
    int32_t write(const char* buf, uint32_t len) { return dev->tape->write(dev, g_ring, buf, len); }
};

Tape* find_tape(uint32_t number) {
    for (Tape* t : g_tapes) if (t->number == number) return t;
    return nullptr;
}

void add_tape(blk::BlkDev* dev) {
    auto* t = usr::make<Tape>();
    if (!t || !t->mem.resize(dev->tape->max_record) || !g_tapes.push(t)) {
        usr::destroy(t);
        if (dev->release) dev->release(dev, g_ring);
        return;
    }
    while (find_tape(t->number) != t) ++t->number;
    t->dev = dev;
    t->stream.data = t->mem.data();
    t->stream.room = static_cast<uint32_t>(t->mem.size());
    char path[32];
    // a movement of the tape takes as long as it takes
    (void)usr::fmt_buf(path, "/dev/tape%u", t->number);
    t->ep = serve(path, abi::kServeOpenNotify | abi::kServeStreaming);
    (void)usr::fmt_buf(path, "/dev/tape%u.nr", t->number);
    t->ep_nr = serve(path, abi::kServeOpenNotify | abi::kServeStreaming);
    usr::KlogLine(g_ring).s("tape").u(t->number).s(": ").s(dev->name ? dev->name : "tape").s(", records up to ").u(dev->tape->max_record).s(" bytes");
}

void remove_tape(Tape* t) {
    unserve(t->ep);
    unserve(t->ep_nr);
    usr::KlogLine(g_ring).s("tape").u(t->number).s(": removed");
    size_t k = 0;
    for (Tape* o : g_tapes) if (o != t) g_tapes[k++] = o;
    g_tapes.pop();
    if (t->dev->release) t->dev->release(t->dev, g_ring);
    usr::destroy(t);
}

// Keep the slot number reserved when empty, even if another disk arrives.
// Unserve and discard the old disk before the controller can accept new media.
bool reserved(uint32_t number) {
    for (const Slot& slot : g_slots) if (slot.number == number) return true;
    return false;
}

uint32_t next_number() {
    uint32_t number = 0;
    while (find_disk(number) || reserved(number)) ++number;
    return number;
}

// An empty drive keeps its name, as its number stays reserved.
void serve_empty(Slot& slot, bool on) {
    if (on && slot.ep_empty < 0 && slot.number != kUnnumbered && !slot.detached)
        slot.ep_empty = serve(Path(slot.number).text, abi::kServeOpenNotify | abi::kServeBlock);
    if (!on && slot.ep_empty >= 0) {
        unserve(slot.ep_empty);
        slot.ep_empty = -1;
    }
}

void register_device(blk::BlkDev* dev) {
    if (dev->tape) return add_tape(dev);
    const uint32_t number = next_number();
    if (dev->media_ready) {
        if (!g_slots.push(Slot{number, dev})) {
            if (dev->release) dev->release(dev, g_ring);
            return;
        }
        if (!dev->media_ready(dev, g_ring, false)) {
            // Do not leave gaps for unused SATA sockets at boot. An optical drive is there, only its disc is not.
            if (dev->pci_bdf != blk::kNoPci && !dev->optical_cmd) g_slots[g_slots.size() - 1].number = kUnnumbered;
            serve_empty(g_slots[g_slots.size() - 1], true);
            return;
        }
    }
    add_disk(dev, nullptr, number);
}

// Scan disks and partitions for new LVM2 volumes, and for the disks that known ones are missing (safe to call on hot-plug).
void probe_lvm2() {
    if (g_disks.empty()) return;
    usr::Vec<blk::PvSource> pvs;
    usr::Vec<blk::BlkDev*> existing;
    for (const Disk* d : g_disks) {
        if (!d->dev || !d->dev->sectors) continue;
        if (blk::is_lvm_dev(d->dev)) {
            if (!existing.push(d->dev)) return; // it would come twice
            continue;
        }
        const uint32_t ss = d->sector_size();
        (void)pvs.push(blk::PvSource{d->dev, 0, d->dev->sectors, ss});
        for (const blk::Partition& p : d->parts) {
            (void)pvs.push(blk::PvSource{d->dev, p.start, p.count, ss});
        }
    }
    if (pvs.empty()) return;
    usr::Vec<blk::BlkDev*> lvs;
    if (blk::discover_lvm2(g_ring, pvs.data(), pvs.size(), lvs, existing.data(), existing.size()) > 0) {
        for (blk::BlkDev* lv : lvs) register_device(lv);
    }
}

void poll_slots() {
    bool added = false;
    for (Slot& slot : g_slots) {
        if (slot.detached) {
            serve_empty(slot, false);
            continue;
        }
        Disk* disk = find_disk(slot.number);
        const bool ready = slot.dev->media_ready(slot.dev, g_ring, disk != nullptr);
        if (disk && !ready) remove_disk(disk);
        if (!disk && ready) {
            if (slot.number == kUnnumbered) slot.number = next_number();
            serve_empty(slot, false);
            add_disk(slot.dev, nullptr, slot.number);
            added = true;
        }
        serve_empty(slot, !ready);
    }
    if (added) probe_lvm2();
}

// Takes up the USB disks that were plugged in or out since the last look; a scan finds every disk that is not in use.
bool update_disks(bool scan) {
    usr::Vec<blk::BlkDev*> devs;
    if (scan) {
        for (const Disk* d : g_disks) if (d->dev && !devs.push(d->dev)) return false;
        for (const Tape* t : g_tapes) if (!devs.push(t->dev)) return false;
        for (const Slot& slot : g_slots) if (!find_disk(slot.number) && !devs.push(slot.dev)) return false;
    }
    const size_t known = devs.size();
    if (scan) blk::probe_blk_all(g_ring, &devs, kMaxControllers, g_pid, true);
    else blk::usb_disks_find(&devs);
    for (size_t i = 0; i < g_disks.size();) {
        Disk* d = g_disks[i];
        if (d->dev && d->dev->usb_id && !blk::usb_disk_present(d->dev)) remove_disk(d), i = 0;
        else ++i;
    }
    for (size_t i = 0; i < g_tapes.size();) {
        if (g_tapes[i]->dev->usb_id && !blk::usb_disk_present(g_tapes[i]->dev)) remove_tape(g_tapes[i]), i = 0;
        else ++i;
    }
    // An unplugged drive takes its slot along; its disk went above.
    for (size_t i = 0; i < g_slots.size();) {
        blk::BlkDev* dev = g_slots[i].dev;
        if (!dev->usb_id || blk::usb_disk_present(dev)) { ++i; continue; }
        serve_empty(g_slots[i], false);
        g_slots[i] = g_slots[g_slots.size() - 1];
        g_slots.pop();
        if (dev->release) dev->release(dev, g_ring);
    }
    const bool added = devs.size() > known;
    for (size_t i = known; i < devs.size(); ++i) register_device(devs[i]);
    if (scan) {
        for (Slot& slot : g_slots) slot.detached = false;
        poll_slots();
    }
    if (added || scan) probe_lvm2();
    return true;
}

// Hands back a disk that nobody uses: its controller, for example to an isolated driver, or before it is unplugged.
int32_t detach_disk(uint32_t number) {
    Disk* d = find_disk(number);
    if (!d || !d->dev) return abi::kErrNoEnt;
    if (!d->dev->release || (d->dev->pci_bdf == blk::kNoPci && !d->dev->usb_id)) return abi::kErrNotImpl;
    if (in_use(*d)) return abi::kErrBusy;
    if (!sync_volumes(*d) || !sync_disk(*d)) return abi::kErrIo;
    // A non-removable port can be released directly. Keep its controller
    // bound until the last disk goes away.
    if (d->dev->ahci_port && !d->dev->media_ready) {
        for (const Disk* other : g_disks) {
            if (other == d || !other->dev || other->dev->pci_bdf != d->dev->pci_bdf) continue;
            remove_disk(d);
            return abi::kErrOk;
        }
    }
    const uint32_t bdf = d->dev->pci_bdf;
    // A tape drive on the same adapter keeps that bound.
    for (const Tape* t : g_tapes) {
        if (bdf == blk::kNoPci || t->dev->pci_bdf != bdf) continue;
        if (!d->dev->own_release) return abi::kErrBusy;
        remove_disk(d);
        return abi::kErrOk;
    }
    if (bdf != blk::kNoPci) {
        for (const Disk* other : g_disks) {
            if (other == d || !other->dev || other->dev->pci_bdf != bdf) continue;
            for (Slot& slot : g_slots) {
                if (slot.dev != d->dev) continue;
                slot.detached = true;
                serve_empty(slot, false);
                remove_disk(d);
                return abi::kErrOk;
            }
            if (!d->dev->own_release) return abi::kErrBusy;
            remove_disk(d);
            return abi::kErrOk;
        }
    }
    remove_disk(d);
    if (bdf == blk::kNoPci) return abi::kErrOk;
    // Last disk: release every port, including empty and detached sockets.
    for (size_t i = 0; i < g_slots.size();) {
        auto* dev = g_slots[i].dev;
        if (dev->pci_bdf != bdf) { ++i; continue; }
        serve_empty(g_slots[i], false);
        g_slots[i] = g_slots[g_slots.size() - 1];
        g_slots.pop();
        if (dev->release) dev->release(dev, g_ring);
    }
    char row[8];
    usr::pci_format_bdf(row, bdf);
    return usr::pci_unbind(g_ring, row) >= 0 ? abi::kErrOk : abi::kErrBusy;
}

// --- Requests ---

// Client memory of a request, null unless all of it is there
char* client_data(const abi::IpcMsg& msg) {
    char* base = msg.shm_id ? map_client_shm(g_ring, msg.shm_id) : nullptr;
    const uint64_t size = base ? g_shm.entry(msg.shm_id)->size : 0u;
    return msg.shm_offset <= size && msg.len <= size - msg.shm_offset ? base + msg.shm_offset : nullptr;
}

class Text {
public:
    Text& s(const char* t) {
        (void)v_.append(t, usr::cstr_len(t));
        return *this;
    }
    Text& u(uint64_t n) {
        char b[24];
        (void)v_.append(b, usr::append_uint(b, 0, n));
        return *this;
    }
    int32_t read(const abi::IpcMsg& msg) const {
        char* dst = msg.len ? client_data(msg) : nullptr;
        return dst ? static_cast<int32_t>(usr::read_slice(v_.data(), v_.size(), msg.file_offset, dst, msg.len)) : static_cast<int32_t>(abi::kErrInval);
    }

private:
    usr::Vec<char> v_;
};

// --- Encrypted volumes ---

// What lies in the cache of a disk is not what a volume on it reads and writes.
bool drop_cached(const Disk& d) {
    if (!flush_disk(d)) return false;
    (void)g_cache.invalidate_if([&](uint64_t key) { return key >> kKeyShift == d.number; });
    return true;
}

Disk* find_mapped(const char* name, size_t len) {
    for (Disk* d : g_disks) {
        const char* const have = mapped_name(d->dev);
        if (have && usr::cstr_len(have) == len && __builtin_memcmp(have, name, len) == 0) return d;
    }
    return nullptr;
}

int32_t open_crypt(const Disk& d, uint64_t first, uint64_t count, const abi::IpcMsg& msg) {
    if (!abi::client_root(msg)) return abi::kErrPerm;
    char* request = msg.shm_id ? client_data(msg) : nullptr;
    if (!request || !d.dev) return abi::kErrInval;
    const int32_t hold = g_opens.claim(d.number, first, first + count, true);
    if (hold < 0) return hold;
    int32_t error = abi::kErrIo;
    blk::BlkDev* dev = drop_cached(d) ? blk::open_crypt(g_ring, blk::PvSource{d.dev, first, count, d.sector_size()}, request, msg.len, &error) : nullptr;
    crypto::wipe(request, msg.len);
    if (dev && find_mapped(mapped_name(dev), usr::cstr_len(mapped_name(dev)))) {
        dev->release(dev, g_ring);
        dev = nullptr, error = abi::kErrExists;
    }
    if (dev) {
        register_device(dev);
        error = abi::kErrNoMem;
        if (Disk* made = disk_of(dev)) {
            made->hold = static_cast<uint32_t>(hold);
            probe_lvm2();
            return static_cast<int32_t>(msg.len);
        }
    }
    g_opens.release(static_cast<uint32_t>(hold));
    return error;
}

int32_t close_crypt(const char* name, size_t len) {
    Disk* const d = find_mapped(name, len);
    if (!d || !blk::is_crypt_dev(d->dev)) return abi::kErrNoEnt;
    if (in_use(*d)) return abi::kErrBusy;
    if (!sync_disks()) return abi::kErrIo;
    for (const Disk* o : g_disks) if (lies_on(*d, *o) && !drop_cached(*o)) return abi::kErrIo;
    remove_disk(d);
    return abi::kErrOk;
}

char g_optical_reply[512]{};
uint64_t g_trims = 0;
uint64_t g_trim_sectors = 0;

// The ranges may lie at any 4-byte offset of a message: copied out, as strict-alignment CPUs trap on 8-byte loads there.
int32_t discard_ranges(const Disk& d, uint64_t first, uint64_t count, const void* ranges, size_t n) {
    if (!d.dev || !d.dev->discard) return abi::kErrNotImpl;
    const uint32_t ss = d.sector_size();
    for (size_t i = 0; i < n; ++i) {
        abi::BlkDiscardRange r;
        __builtin_memcpy(&r, static_cast<const char*>(ranges) + i * sizeof(r), sizeof(r));
        const uint64_t off = r.offset;
        const uint64_t len = r.length;
        if (len < ss || off > ~uint64_t{0} - len) continue;
        const uint64_t start_sec = (off + ss - 1u) / ss;
        const uint64_t end_sec   = (off + len) / ss;
        if (end_sec <= start_sec || start_sec >= count) continue;
        const uint64_t clamped_end = end_sec < count ? end_sec : count;
        const uint64_t lba = first + start_sec;
        const uint64_t nsecs = clamped_end - start_sec;
        // Flush any dirty boundary pages and drop cached pages overlapping the discarded range.
        if (g_cache.ready()) {
            const uint64_t b0 = lba * ss;
            const uint64_t b1 = (lba + nsecs) * ss - 1u;
            const uint64_t p0 = b0 / kPageBytes;
            const uint64_t p1 = b1 / kPageBytes;
            if (p1 - p0 >= g_cache.slot_count()) {
                if (!drop_cached(d)) return abi::kErrIo;
            } else {
                for (uint64_t p = p0; p <= p1; ++p) {
                    const uint64_t k = page_key(d, p);
                    const uint32_t slot = g_cache.peek(k);
                    if (slot != usr::kCacheNil) {
                        const bool partial = (p == p0 && (b0 % kPageBytes) != 0) ||
                                             (p == p1 && ((b1 + 1u) % kPageBytes) != 0);
                        if (partial && g_cache.is_dirty(slot) && !g_cache.flush_key(k, write_page)) return abi::kErrIo;
                        (void)g_cache.invalidate(k);
                    }
                }
            }
        }
        if (!d.dev->discard(d.dev, g_ring, lba, nsecs)) return abi::kErrIo;
        ++g_trims;
        g_trim_sectors += nsecs;
    }
    return abi::kErrOk;
}

int32_t read_ctl(const abi::IpcMsg& msg) {
    const usr::CacheStats& c = g_cache.stats();
    const Disk* first = find_disk(0);
    Text t;
    t.s("drv=").s(first ? first->name() : "none").s(" hits=").u(c.hits).s(" misses=").u(c.misses).s(" dirty=").u(c.dirty_slots);
    t.s(" dirty_flushes=").u(c.dirty_writes).s(" flush_merges=").u(g_flush_merges).s(" evictions=").u(c.evictions);
    t.s(" dma_multi=").u(g_dma_multi).s(" batch_ios=").u(g_batch_ios).s(" ra_pages=").u(g_ra_pages);
    t.s(" slots=").u(c.slots).s(" bytes=").u(c.capacity_bytes).s(" bs=").u(first ? first->sector_size() : 512u);
    if (first && first->dev && first->dev->sectors) t.s(" sectors=").u(first->dev->sectors);
    if (first && first->dev && !first->dev->write_sector) t.s(" ro=1");
    if (first && first->dev && first->dev->discard) t.s(" trim=1");
    if (g_trims) t.s(" trims=").u(g_trims).s(" trim_sectors=").u(g_trim_sectors);
    for (const Disk* d : g_disks) if (d->number) t.s(" blk").u(d->number).s("=").s(d->name());
    if (g_optical_reply[0]) t.s(" optical=[").s(g_optical_reply).s("]");
    for (const Tape* tape : g_tapes) t.s(" tape").u(tape->number).s("=").s(tape->dev->name ? tape->dev->name : "tape");
    if (g_tape_reply[0]) t.s(" tape=[").s(g_tape_reply).s("]");
    return t.s("\n").read(msg);
}

// "tape <n> record <bytes>" sets the length of the records that are written; every other command is the drive's.
int32_t tape_ctl(const char* text, size_t len) {
    size_t i = 0;
    uint32_t number = 0;
    for (; i < len && text[i] >= '0' && text[i] <= '9' && number < 100000u; ++i) number = number * 10u + static_cast<uint32_t>(text[i] - '0');
    if (i == 0 || i >= len || text[i] != ' ') return abi::kErrInval;
    ++i;
    while (len > i && (text[len - 1u] == '\n' || text[len - 1u] == '\r' || text[len - 1u] == '\0')) --len;
    Tape* t = find_tape(number);
    if (!t) return abi::kErrNoEnt;
    if (t->fid) return abi::kErrBusy;
    g_tape_reply[0] = '\0';
    static constexpr char kRecord[] = "record ";
    if (len - i > sizeof(kRecord) - 1u && __builtin_memcmp(text + i, kRecord, sizeof(kRecord) - 1u) == 0) {
        uint32_t bytes = 0;
        size_t k = i + sizeof(kRecord) - 1u;
        for (; k < len && text[k] >= '0' && text[k] <= '9' && bytes <= t->stream.room; ++k) bytes = bytes * 10u + static_cast<uint32_t>(text[k] - '0');
        if (k != len || !bytes || bytes > t->stream.room) return abi::kErrInval;
        t->record = bytes;
        return abi::kErrOk;
    }
    return t->dev->tape->command(t->dev, g_ring, text + i, len - i, g_tape_reply, sizeof(g_tape_reply));
}

int32_t handle_tape(Tape& t, int32_t ep, const abi::IpcMsg& msg) {
    const auto op = static_cast<abi::OpCode>(msg.op);
    const blk::TapeOps* ops = t.dev->tape;
    TapeIo io{t.dev};
    if (op == abi::OpCode::kOpen) {
        if (t.fid) return abi::kErrBusy;
        const int32_t r = ops->open(t.dev, g_ring);
        if (r != abi::kErrOk) return r;
        t.stream.begin(t.record, ops->block(t.dev));
        if (!t.stream.usable()) return abi::kErrIo;
        do g_tape_fid = (g_tape_fid + 1u) & 0x7fffffffu; while (!g_tape_fid);
        t.fid = g_tape_fid;
        t.rewind = ep == t.ep;
        return static_cast<int32_t>(t.fid);
    }
    if (op == abi::OpCode::kClose) {
        if (!t.fid || msg.fid != t.fid) return abi::kErrOk;
        const int32_t r = t.stream.end(io);
        if (r != abi::kErrOk) usr::KlogLine(g_ring).s("tape").u(t.number).s(": the last record was not written");
        (void)ops->close(t.dev, g_ring, t.rewind);
        t.fid = 0;
        return abi::kErrOk;
    }
    if (!t.fid || msg.fid != t.fid) return abi::kErrBadFd;
    if (!msg.len || msg.len > kRequestBytes) return abi::kErrInval;
    if (op == abi::OpCode::kRead) {
        char* dst = client_data(msg);
        return dst ? t.stream.read(io, dst, msg.len) : static_cast<int32_t>(abi::kErrInval);
    }
    if (op == abi::OpCode::kWrite) {
        const char* src = msg.shm_id ? client_data(msg) : msg.len <= sizeof(msg.data) ? msg.data : nullptr;
        return src ? t.stream.write(io, src, msg.len) : static_cast<int32_t>(abi::kErrInval);
    }
    return abi::kErrInval;
}

// "detach blk<n>", "scan", "lvm resync", "lvm scan", "crypt close <name>", "optical <n> <cmd>", "tape <n> <cmd>", or sync all disks.
int32_t write_ctl(const abi::IpcMsg& msg) {
    static constexpr char kDetach[] = "detach blk", kScan[] = "scan", kOptical[] = "optical ",
                          kLvmResync[] = "lvm resync", kLvmScan[] = "lvm scan", kCryptClose[] = "crypt close ";
    if (!abi::client_root(msg)) return abi::kErrPerm;
    constexpr size_t kPrefix = sizeof(kDetach) - 1u;
    const auto len = static_cast<int32_t>(msg.len);
    const char* text = msg.shm_id ? client_data(msg) : msg.len <= sizeof(msg.data) ? msg.data : nullptr;
    if (text && msg.len > 5u && __builtin_memcmp(text, "tape ", 5u) == 0) {
        const int32_t r = tape_ctl(text + 5u, msg.len - 5u);
        return r == abi::kErrOk ? len : r;
    }
    if (text && msg.len >= sizeof(kLvmResync) - 1u && __builtin_memcmp(text, kLvmResync, sizeof(kLvmResync) - 1u) == 0) {
        bool ok = true;
        for (Disk* d : g_disks) {
            if (d->dev && blk::is_lvm_dev(d->dev)) ok = blk::lvm_resync(d->dev, g_ring) && ok;
        }
        return ok ? len : static_cast<int32_t>(abi::kErrIo);
    }
    if (text && msg.len >= sizeof(kLvmScan) - 1u && __builtin_memcmp(text, kLvmScan, sizeof(kLvmScan) - 1u) == 0) {
        probe_lvm2();
        return len;
    }
    if (text && msg.len > kPrefix && __builtin_memcmp(text, kDetach, kPrefix) == 0) {
        uint32_t number = 0;
        size_t i = kPrefix;
        for (; i < msg.len && text[i] >= '0' && text[i] <= '9' && number < 100000u; ++i) number = number * 10u + static_cast<uint32_t>(text[i] - '0');
        if (i == kPrefix || (i < msg.len && text[i] != '\n' && text[i] != '\0')) return abi::kErrInval;
        const int32_t r = detach_disk(number);
        return r == abi::kErrOk ? len : r;
    }
    if (text && msg.len >= sizeof(kCryptClose) && __builtin_memcmp(text, kCryptClose, sizeof(kCryptClose) - 1u) == 0) {
        if (!abi::client_root(msg)) return abi::kErrPerm;
        size_t n = msg.len;
        while (text[n - 1u] == '\n' || text[n - 1u] == '\0') --n;
        const int32_t r = n >= sizeof(kCryptClose) ? close_crypt(text + sizeof(kCryptClose) - 1u, n - (sizeof(kCryptClose) - 1u)) : static_cast<int32_t>(abi::kErrInval);
        return r == abi::kErrOk ? len : r;
    }
    if (text && msg.len > sizeof(kOptical) - 1u && __builtin_memcmp(text, kOptical, sizeof(kOptical) - 1u) == 0) {
        size_t i = sizeof(kOptical) - 1u;
        uint32_t number = 0;
        const size_t start = i;
        for (; i < msg.len && text[i] >= '0' && text[i] <= '9' && number < 100000u; ++i) number = number * 10u + static_cast<uint32_t>(text[i] - '0');
        if (i == start || i >= msg.len || text[i] != ' ') return abi::kErrInval;
        ++i;
        size_t clen = msg.len - i;
        while (clen > 0 && (text[i + clen - 1u] == '\n' || text[i + clen - 1u] == '\r' || text[i + clen - 1u] == '\0')) --clen;
        const Disk* d = find_disk(number);
        blk::BlkDev* dev = d ? d->dev : nullptr;
        // A drive without a disc takes commands, too: to load its tray
        for (const Slot& slot : g_slots) if (!d && slot.number == number) dev = slot.dev;
        if (!dev || !dev->optical_cmd) return abi::kErrNoEnt;
        if (d) (void)flush_disk(*d);
        g_optical_reply[0] = '\0';
        size_t rlen = 0;
        const bool ok = dev->optical_cmd(dev, g_ring, text + i, clen, g_optical_reply, sizeof(g_optical_reply), &rlen);
        return ok ? len : static_cast<int32_t>(abi::kErrIo);
    }
    if (text && msg.len > 5u && __builtin_memcmp(text, "trim ", 5u) == 0) {
        size_t i = 5u;
        auto parse_u64 = [&](uint64_t& out) -> bool {
            while (i < msg.len && text[i] == ' ') ++i;
            const size_t s = i;
            uint64_t v = 0;
            for (; i < msg.len && text[i] >= '0' && text[i] <= '9'; ++i) v = v * 10u + static_cast<uint64_t>(text[i] - '0');
            if (i == s) return false;
            out = v;
            return true;
        };
        uint64_t num = 0, lba = 0, secs = 0;
        if (!parse_u64(num) || !parse_u64(lba) || !parse_u64(secs) || !secs) return abi::kErrInval;
        const Disk* d = find_disk(static_cast<uint32_t>(num));
        if (!d || !d->dev) return abi::kErrNoEnt;
        const uint32_t ss = d->sector_size();
        const uint64_t cap = d->dev->sectors ? d->dev->sectors : ~uint64_t{0} / ss;
        if (lba >= cap || secs > cap - lba || lba > ~uint64_t{0} / ss || secs > ~uint64_t{0} / ss) return abi::kErrInval;
        const abi::BlkDiscardRange r{lba * ss, secs * ss};
        const int32_t rc = discard_ranges(*d, 0, cap, &r, 1u);
        return rc == abi::kErrOk ? len : rc;
    }
    if (text && msg.len >= sizeof(kScan) - 1u && __builtin_memcmp(text, kScan, sizeof(kScan) - 1u) == 0)
        return update_disks(true) ? len : static_cast<int32_t>(abi::kErrNoMem);
    return sync_disks() ? len : static_cast<int32_t>(abi::kErrIo);
}

int32_t read_parts(const Disk& d, const abi::IpcMsg& msg) {
    Text t;
    t.s("scheme=").s(d.scheme);
    if (d.dev && d.dev->sectors) t.s(" sectors=").u(d.dev->sectors);
    t.s(" bs=").u(d.sector_size()).s("\n");
    usr::Vec<char> raid;
    const auto number = [](const blk::BlkDev* dev) {
        const Disk* const disk = disk_of(dev);
        return disk ? disk->number : ~0u;
    };
    if (blk::lvm_describe(d.dev, number, raid) && raid.push('\0')) t.s(raid.data()).s("\n");
    for (const blk::Partition& p : d.parts) {
        t.s(Path(d.number, "p", p.number).text).s(" lba=").u(p.start).s(" sectors=").u(p.count).s(" type=").s(p.label[0] ? p.label : "part");
        if (p.uuid[0]) t.s(" partuuid=").s(p.uuid);
        t.s("\n");
    }
    return t.read(msg);
}

// Raw flash. The request is copied, as its client could change it after the check.
int32_t handle_flash(const Disk& d, const abi::IpcMsg& msg) {
    const auto op = static_cast<abi::OpCode>(msg.op);
    if (op == abi::OpCode::kClose) return abi::kErrOk;
    if (!abi::client_root(msg)) return abi::kErrPerm;
    char* const data = msg.len && msg.len <= kRequestBytes ? client_data(msg) : nullptr;
    if (!data) return abi::kErrInval;
    if (op == abi::OpCode::kRead) return d.dev->flash->read(d.dev, g_ring, msg.file_offset, data, msg.len);
    abi::NandRequest req;
    if (op != abi::OpCode::kWrite || msg.file_offset != abi::kNandRequest || msg.len < sizeof(req)) return abi::kErrInval;
    __builtin_memcpy(&req, data, sizeof(req));
    uint64_t first = 0, count = 0;
    int32_t r = d.dev->flash->check(d.dev, req, msg.len - static_cast<uint32_t>(sizeof(req)), &first, &count);
    if (r != abi::kErrOk) return r;
    const int32_t hold = g_opens.claim(d.number, first, first + count, true);
    if (hold < 0) return hold;
    r = drop_cached(d) ? d.dev->flash->change(d.dev, g_ring, req, data + sizeof(req)) : static_cast<int32_t>(abi::kErrIo);
    g_opens.release(static_cast<uint32_t>(hold));
    return r == abi::kErrOk ? static_cast<int32_t>(msg.len) : r;
}

int32_t read_write(const Disk& d, uint64_t first, uint64_t count, const abi::IpcMsg& msg) {
    const bool write = msg.op == static_cast<uint32_t>(abi::OpCode::kWrite);
    const bool through = write && (msg.reserved & abi::kIpcFlagWriteThrough) != 0; // swap: no write-back
    if (write && msg.file_offset == abi::kBlkCrypt) return open_crypt(d, first, count, msg);
    if (write && d.dev && !d.dev->write_sector) return abi::kErrPerm;
    if (write && msg.file_offset == abi::kBlkDiscard) {
        const char* payload = msg.shm_id ? client_data(msg) : (msg.len <= sizeof(msg.data) ? msg.data : nullptr);
        if (!payload || !msg.len || (msg.len % sizeof(abi::BlkDiscardRange)) != 0u) return abi::kErrInval;
        return discard_ranges(d, first, count, payload, msg.len / sizeof(abi::BlkDiscardRange));
    }
    if (!write && !msg.len) return (msg.file_offset == abi::kBlkSyncDrive ? sync_disk(d) : flush_disk(d)) ? 0 : static_cast<int32_t>(abi::kErrIo);
    if (!msg.len || msg.len > kRequestBytes) return abi::kErrInval;
    const uint32_t ss = d.sector_size();
    const uint32_t ss_mask = ss - 1u;
    const uint64_t at = msg.file_offset / ss;
    const auto skip = static_cast<uint32_t>(msg.file_offset & ss_mask);
    if (at >= count) return 0; // the end of the partition or disk
    const uint64_t left = count - at > kRequestBytes / ss ? kRequestBytes : (count - at) * ss - skip;
    const uint32_t len = msg.len < left ? msg.len : static_cast<uint32_t>(left);
    const uint64_t base_byte = first * ss;
    if (base_byte / ss != first || msg.file_offset > ~uint64_t{0} - base_byte) return abi::kErrInval;
    const uint64_t byte_off = base_byte + msg.file_offset;
    if (byte_off / kPageBytes >= (uint64_t{1} << kKeyShift)) return abi::kErrInval;
    char* mem = client_data(msg);
    if (!mem) return abi::kErrInval;
    auto* data = reinterpret_cast<uint8_t*>(mem);

    if (len <= kPageBytes && g_cache.ready() && !through)
        return cached_io(d, write, byte_off, data, len) ? static_cast<int32_t>(len) : static_cast<int32_t>(abi::kErrIo);
    if ((byte_off | len) & ss_mask) {
        if (g_cache.ready())
            return cached_io(d, write, byte_off, data, len) ? static_cast<int32_t>(len) : static_cast<int32_t>(abi::kErrIo);
        if (write) return abi::kErrInval;
        return unaligned_io(d, false, byte_off, data, len) ? static_cast<int32_t>(len) : static_cast<int32_t>(abi::kErrIo);
    }
    if (!flush_range(d, byte_off, len, write)) return abi::kErrIo;
    const uint64_t sec = byte_off / ss;
    bool ok = true;
    if (!direct_io(d, write, sec, msg, len, &ok)) {
        ok = disk_io(d, write, sec, data, len);
    }
    return ok ? static_cast<int32_t>(len) : static_cast<int32_t>(abi::kErrIo);
}

int32_t handle(const abi::IpcMsg& msg, int32_t ep_ctl) {
    const auto ep = static_cast<int32_t>(msg.reserved & 0xFFFFu); // flags above
    const auto op = static_cast<abi::OpCode>(msg.op);
    const bool read = op == abi::OpCode::kRead, write = op == abi::OpCode::kWrite, close = op == abi::OpCode::kClose;
    if (ep == ep_ctl) return read ? read_ctl(msg) : write ? write_ctl(msg) : close ? abi::kErrOk : abi::kErrInval;
    for (Tape* t : g_tapes) if (ep == t->ep || ep == t->ep_nr) return handle_tape(*t, ep, msg);
    for (const Slot& slot : g_slots) {
        if (ep != slot.ep_empty) continue;
        if (close) return abi::kErrOk;
        if (op != abi::OpCode::kOpen || !slot.dev->media_look) return abi::kErrNoMedium;
        slot.dev->media_look(slot.dev, g_ring);
        return g_reopen.push(Reopen{msg.req_id, slot.number}) ? kReplyLater : static_cast<int32_t>(abi::kErrNoMedium);
    }
    for (const Disk* d : g_disks) {
        if (ep == d->ep_parts) return read ? read_parts(*d, msg) : close ? abi::kErrOk : abi::kErrInval;
        if (ep == d->ep_flash && d->dev && d->dev->flash) return handle_flash(*d, msg);
        if (ep == d->ep_cdda && d->dev && d->dev->read_cdda) {
            if (close) return abi::kErrOk;
            if (!read || !msg.len || msg.len > kRequestBytes) return abi::kErrInval;
            constexpr uint32_t kCddaBytes = 2352u;
            if ((msg.file_offset % kCddaBytes) != 0u || (msg.len % kCddaBytes) != 0u) return abi::kErrInval;
            char* dst = client_data(msg);
            if (!dst) return abi::kErrInval;
            const uint32_t lba = static_cast<uint32_t>(msg.file_offset / kCddaBytes);
            const uint32_t secs = static_cast<uint32_t>(msg.len / kCddaBytes);
            return d->dev->read_cdda(d->dev, g_ring, lba, dst, secs) ? static_cast<int32_t>(msg.len)
                                                                     : static_cast<int32_t>(abi::kErrIo);
        }
        const uint64_t capacity = d->dev && d->dev->sectors ? d->dev->sectors : ~uint64_t{0} / d->sector_size();
        uint64_t first = 0, count = capacity;
        bool found = d->is_whole(ep);
        for (size_t i = 0; i < d->parts.size() && !found; ++i) {
            if (ep != d->parts[i].ep) continue;
            found = true;
            first = d->parts[i].start;
            count = d->parts[i].count;
        }
        if (!found) continue;
        if (op == abi::OpCode::kOpen && d->dev && d->dev->media_look) d->dev->media_look(d->dev, g_ring);
        if (!close && d->dev && d->dev->media_changed && d->dev->media_changed(d->dev)) {
            if (op != abi::OpCode::kOpen || !d->dev->media_ready || !g_reopen.push(Reopen{msg.req_id, d->number})) return abi::kErrIo;
            return kReplyLater;
        }
        if (first >= capacity || count > capacity - first) return abi::kErrInval;
        if (op == abi::OpCode::kOpen && d->dev && !d->dev->write_sector && (msg.file_offset & abi::kOpenWrite)) return abi::kErrPerm;
        if (op == abi::OpCode::kOpen) return g_opens.claim(d->number, first, first + count, (msg.file_offset & abi::kOpenExclusive) != 0);
        if (op == abi::OpCode::kFileControl) { // fsync: also what an earlier write-back could not store
            if (static_cast<uint32_t>(msg.file_offset) != static_cast<uint32_t>(abi::FileControl::kSync)) return abi::kErrNotImpl;
            return sync_disk(*d) ? abi::kErrOk : static_cast<int32_t>(abi::kErrIo);
        }
        if (close) {
            g_opens.release(msg.fid);
            if (!g_opens.in_use(d->number) && sync_disk(*d)) (void)blk::lvm_quiesce(d->dev, g_ring); // it may be unplugged now
            return abi::kErrOk;
        }
        return read || write ? read_write(*d, first, count, msg) : static_cast<int32_t>(abi::kErrInval);
    }
    return abi::kErrInval;
}

bool prepare_direct_batch_req(const abi::IpcMsg& msg, int32_t ep_ctl,
                              const Disk*& out_disk, blk::SgSeg* seg_buf, size_t max_segs,
                              blk::SgBatchReq& out_sg, uint32_t& out_len) {
    const auto ep = static_cast<int32_t>(msg.reserved & 0xFFFFu);
    if (ep == ep_ctl) return false;
    if ((msg.reserved & abi::kIpcFlagWriteThrough) != 0) return false; // read_write() writes it past the cache
    const auto op = static_cast<abi::OpCode>(msg.op);
    const bool write = (op == abi::OpCode::kWrite);
    if (op != abi::OpCode::kRead && !write) return false;
    if (write && (msg.file_offset == abi::kBlkDiscard || msg.file_offset == abi::kBlkCrypt)) return false;
    if (!msg.len || msg.len > kRequestBytes || !msg.shm_id) return false;
    if (msg.len <= kPageBytes && g_cache.ready()) return false;

    for (const Disk* d : g_disks) {
        if (ep == d->ep_parts || ep == d->ep_cdda || ep == d->ep_flash) return false;
        const uint64_t capacity = d->dev && d->dev->sectors ? d->dev->sectors : ~uint64_t{0} / d->sector_size();
        uint64_t first = 0, count = capacity;
        bool found = d->is_whole(ep);
        for (size_t i = 0; i < d->parts.size() && !found; ++i) {
            if (ep != d->parts[i].ep) continue;
            found = true;
            first = d->parts[i].start;
            count = d->parts[i].count;
        }
        if (!found) continue;

        blk::BlkDev* dev = d->dev;
        if (!dev || (!dev->io_direct_sg_batch && !dev->io_direct_batch)) return false;
        if (write && !dev->write_sector) return false;
        if (dev->media_changed && dev->media_changed(dev)) return false;
        if (first >= capacity || count > capacity - first) return false;

        const uint32_t ss = d->sector_size();
        const uint32_t ss_mask = ss - 1u;
        const uint64_t at = msg.file_offset / ss;
        const auto skip = static_cast<uint32_t>(msg.file_offset & ss_mask);
        if (at >= count) return false;
        const uint64_t left = count - at > kRequestBytes / ss ? kRequestBytes : (count - at) * ss - skip;
        const uint32_t len = msg.len < left ? msg.len : static_cast<uint32_t>(left);
        if (len != msg.len || len > dev->max_dma_bytes) return false;
        const uint64_t base_byte = first * ss;
        if (base_byte / ss != first || msg.file_offset > ~uint64_t{0} - base_byte) return false;
        const uint64_t byte_off = base_byte + msg.file_offset;
        if (byte_off / kPageBytes >= (uint64_t{1} << kKeyShift)) return false;
        if (((byte_off | len | msg.shm_offset) & ss_mask) != 0) return false;
        const uint64_t shm_end = uint64_t{msg.shm_offset} + len;
        if (shm_end > uint64_t{kMaxShmPages} * kPageBytes) return false;
        if (!client_data(msg)) return false;

        const ShmPins* pins = resolve_client_shm_pages(g_ring, msg.shm_id, static_cast<uint32_t>((shm_end + kPageBytes - 1u) / kPageBytes));
        if (!pins) return false;

        size_t n = 0;
        for (uint32_t off = msg.shm_offset, rem = len, take; rem; off += take, rem -= take) {
            const uint32_t pg = off / kPageBytes;
            if (pg >= pins->npages) return false;
            const uint32_t in_page = off % kPageBytes;
            take = (kPageBytes - in_page < rem) ? (kPageBytes - in_page) : rem;
            const uint64_t pa = pins->pa[pg] + in_page;
            if (dev->dma32 && pa + take > blk::kDma32) return false;
            if (n && seg_buf[n - 1u].phys_addr + seg_buf[n - 1u].byte_len == pa) {
                seg_buf[n - 1u].byte_len += take;
            } else {
                if (n >= max_segs) return false;
                seg_buf[n++] = blk::SgSeg{pa, take};
            }
        }
        if (n == 0 || (!dev->io_direct_sg_batch && n != 1u)) return false;
        if (!flush_range(*d, byte_off, len, write)) return false;
        out_disk = d;
        out_sg = blk::SgBatchReq{write, byte_off / ss, seg_buf, n, msg.req_id};
        out_len = len;
        return true;
    }
    return false;
}

uint64_t next_volume_work(uint64_t now) {
    uint64_t next = ~uint64_t{0};
    for (const Disk* d : g_disks) {
        const uint64_t wait = blk::lvm_next_work(d->dev, now);
        if (wait < next) next = wait;
    }
    return next;
}

[[noreturn]] void run(int32_t ep_ctl) {
    (void)usr::take_stop_requests(g_ring);
    // Where the disks at boot did not need the USB service it may still come.
    constexpr uint32_t kAttachMs = 500, kAttachForMs = 20000, kPollMs = 100;
    const uint64_t attach_end = usr::clock_us(g_ring) + kAttachForMs * 1000u;
    bool attach = !blk::usb_disks_event();
    // Volumes resynchronize while there are no requests, and a bit of it is done under continuous traffic, too.
    constexpr uint64_t kSyncEveryUs = 100000, kSyncForUs = 8000;
    uint64_t next_poll = 0, next_sync = 0;
    bool idle = false;
    abi::IpcMsg msgs[kMaxIpcBatch]{};
    uint32_t reply_ids[kMaxIpcBatch]{};
    uint32_t reply_stats[kMaxIpcBatch]{};
    size_t nreplies = 0;

    auto flush_pending_replies = [&]() {
        if (!nreplies) return;
        for (size_t i = 0; i < nreplies; ++i) {
            usr::ring_push(g_ring, usr::make_sqe(abi::OpCode::kIpcReply, reply_ids[i], 0, 0, reply_stats[i], 240));
        }
        abi::sys_ring_enter(&g_ring, 0);
        abi::Cqe cqe;
        while (usr::ring_pop_cqe(g_ring, cqe)) {}
        nreplies = 0;
    };

    usr::PmHook pm;
    (void)pm.init(g_ring, "60-blk");
    struct Medium {
        uint32_t number, sector_size;
        uint64_t sectors;
        size_t partitions;
        char uuid[37];
    };
    usr::Vec<Medium> media;
    bool captured = false, resume_ok = true;

    for (;;) {
        if (usr::stop_requested()) {
            flush_pending_replies();
            const bool ok = sync_disks();
            for (Disk* d : g_disks)
                if (d->dev && !d->dev->media_ready && d->dev->release) d->dev->release(d->dev, g_ring);
            for (const Slot& slot : g_slots)
                if (slot.dev->release) slot.dev->release(slot.dev, g_ring);
            for (Tape* t : g_tapes) {
                TapeIo io{t->dev};
                if (t->fid) (void)t->stream.end(io), (void)t->dev->tape->close(t->dev, g_ring, false);
                if (t->dev->release) t->dev->release(t->dev, g_ring);
            }
            usr::exit(g_ring, ok ? 0 : 1);
        }
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msgs[0]), sizeof(abi::IpcMsg), 0, 241);
        if (!g_slots.empty()) {
            // Check the deadline under continuous traffic as well as on an
            // idle timeout. Complete the previous IPC before ending its service.
            const uint64_t now = usr::clock_us(g_ring);
            if (now >= next_poll || !g_reopen.empty()) {
                flush_pending_replies();
                poll_slots();
                if (!g_reopen.empty()) poll_slots(); // the first look retires the old disk, the second finds the new one
                while (!g_reopen.empty()) {
                    if (nreplies == kMaxIpcBatch) flush_pending_replies();
                    reply_ids[nreplies] = g_reopen.back().req_id;
                    reply_stats[nreplies++] = static_cast<uint32_t>(find_disk(g_reopen.back().number) ? abi::kErrAgain : abi::kErrNoMedium);
                    g_reopen.pop();
                }
                flush_pending_replies();
                next_poll = now + kPollMs * 1000u;
            }
            recv.op_flags |= abi::kIpcRecvTimeout;
            recv.aux[1] = (next_poll - now + 999u) / 1000u;
        }
        if (attach && (blk::usb_disks_attach(g_ring, 0) || usr::clock_us(g_ring) >= attach_end)) attach = false;
        if (const uint32_t* event = blk::usb_disks_event()) {
            recv.op_flags |= abi::kIpcRecvWakeFutex;
            recv.offset = blk::usb_disks_arm();
            recv.aux[2] = reinterpret_cast<uintptr_t>(event);
            if (blk::usb_disks_changed()) {
                flush_pending_replies();
                (void)update_disks(false);
                continue;
            }
        } else if (attach && g_slots.empty()) {
            recv.op_flags |= abi::kIpcRecvTimeout;
            recv.aux[1] = kAttachMs;
        }
        bool volumes = false;
        for (const Disk* d : g_disks) volumes |= blk::is_lvm_dev(d->dev);
        if (volumes) {
            uint64_t now = usr::clock_us(g_ring), wait = next_volume_work(now);
            if (wait == 0 && (idle || now >= next_sync)) {
                flush_pending_replies();
                const uint64_t end = now + (idle ? kSyncForUs : 0);
                do {
                    for (const Disk* d : g_disks) blk::lvm_work(d->dev, g_ring, now);
                    now = usr::clock_us(g_ring);
                    wait = next_volume_work(now);
                } while (wait == 0 && now < end);
                next_sync = now + kSyncEveryUs;
            }
            const uint64_t ms = wait / 1000u + 1u;
            if (wait != ~uint64_t{0} && (!(recv.op_flags & abi::kIpcRecvTimeout) || ms < recv.aux[1])) {
                recv.op_flags |= abi::kIpcRecvTimeout;
                recv.aux[1] = ms;
            }
        }
        if (!(recv.op_flags & abi::kIpcRecvWakeFutex)) usr::stop_ends_wait(recv);

        // Single sys_ring_enter: submit all pending replies + blocking recv (last SQE so sleep never strands SQEs).
        for (size_t i = 0; i < nreplies; ++i) {
            usr::ring_push(g_ring, usr::make_sqe(abi::OpCode::kIpcReply, reply_ids[i], 0, 0, reply_stats[i], 240));
        }
        nreplies = 0;
        usr::ring_push(g_ring, recv);
        abi::sys_ring_enter(&g_ring, 0);

        int32_t r0 = abi::kErrAgain;
        uint32_t r0_flags = 0;
        abi::Cqe cqe;
        while (usr::ring_pop_cqe(g_ring, cqe)) {
            if (cqe.user_data == 241u) {
                r0 = cqe.result;
                r0_flags = cqe.flags;
            }
        }
        idle = r0 <= 0;
        if (r0 <= 0) continue;

        // Drain queued IPC requests only when the kernel signaled kCqeFlagMore (zero extra traps on QD=1).
        size_t nmsgs = 1u;
        bool more = (r0_flags & abi::kCqeFlagMore) != 0;
        while (more && nmsgs < kMaxIpcBatch) {
            usr::ring_push(g_ring, usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
                                                 reinterpret_cast<uintptr_t>(&msgs[nmsgs]),
                                                 sizeof(abi::IpcMsg), abi::kIpcRecvNoWait, 242));
            abi::sys_ring_enter(&g_ring, 0);
            int32_t pr = abi::kErrAgain;
            uint32_t pflags = 0;
            while (usr::ring_pop_cqe(g_ring, cqe)) {
                if (cqe.user_data == 242u) {
                    pr = cqe.result;
                    pflags = cqe.flags;
                }
            }
            if (pr <= 0) break;
            ++nmsgs;
            more = (pflags & abi::kCqeFlagMore) != 0;
        }

        size_t idx = 0;
        while (idx < nmsgs) {
            if (pm.handle_checked(
                    g_ring, msgs[idx],
                    [&]() -> int32_t {
                        flush_pending_replies();
                        (void)sync_disks();
                        media.clear();
                        captured = true;
                        resume_ok = true;
                        for (Disk* d : g_disks) {
                            if (d->dev && d->dev->usb_id) {
                                Medium m{d->number, d->sector_size(), d->dev->sectors, d->parts.size(), {}};
                                if (!d->parts.empty()) __builtin_memcpy(m.uuid, d->parts[0].uuid, sizeof(m.uuid));
                                if (!media.push(m)) captured = false;
                            }
                            if (d->dev && d->dev->suspend) d->dev->suspend(d->dev, g_ring);
                        }
                        usr::KlogLine(g_ring).s("blk-srv: pm suspended");
                        return abi::kErrOk;
                    },
                    [&]() -> int32_t {
                        for (Disk* d : g_disks) {
                            if (!d->dev) continue;
                            if (d->dev->pci_bdf != blk::kNoPci) {
                                (void)usr::pci_set_power_state(g_ring, d->dev->pci_bdf, 0u);
                            }
                            if (d->dev->resume && !d->dev->resume(d->dev, g_ring)) resume_ok = false;
                        }
                        usr::KlogLine(g_ring).s("blk-srv: pm resumed");
                        return abi::kErrOk;
                    },
                    [&]() -> int32_t {
                        if (!resume_ok) return abi::kErrReset;
                        if (!captured || media.empty()) return abi::kErrNotImpl;
                        for (const auto& m : media) {
                            const Disk* d = find_disk(m.number);
                            if (!d || !d->dev || !d->dev->usb_id || !blk::usb_disk_present(d->dev))
                                return abi::kErrIo;
                            if (d->sector_size() != m.sector_size || d->dev->sectors != m.sectors ||
                                d->parts.size() != m.partitions || (m.partitions &&
                                __builtin_memcmp(m.uuid, d->parts[0].uuid, sizeof(m.uuid)))) return abi::kErrReset;
                        }
                        return abi::kErrOk;
                    },
                    [&] {
                        // Process only outstanding USB hotplug notifications.
                        if (blk::usb_disks_changed()) {
                            flush_pending_replies();
                            (void)update_disks(false);
                        }
                        return abi::kErrOk;
                    })) {
                ++idx;
                continue;
            }
            if (nmsgs - idx >= 2u) {
                static blk::SgSeg bsegs[kMaxIpcBatch][kMaxSgSegs];
                const Disk* bdisk = nullptr;
                blk::SgBatchReq sg_reqs[kMaxIpcBatch]{};
                uint32_t blens[kMaxIpcBatch]{};
                uint32_t saved_owners[kMaxIpcBatch]{};
                size_t bcount = 0;
                for (size_t j = idx; j < nmsgs; ++j) {
                    const Disk* d = nullptr;
                    blk::SgBatchReq rq{};
                    uint32_t rlen = 0;
                    if (!prepare_direct_batch_req(msgs[j], ep_ctl, d, bsegs[bcount], kMaxSgSegs, rq, rlen)) break;
                    if (bdisk && d != bdisk) break;
                    const uint32_t ss = d->sector_size();
                    const uint64_t nsec = rlen / ss;
                    bool conflict = false;
                    for (size_t k = 0; k < bcount; ++k) {
                        if (!rq.is_write && !sg_reqs[k].is_write) continue;
                        const uint64_t knsec = blens[k] / ss;
                        if (rq.sector < sg_reqs[k].sector + knsec && sg_reqs[k].sector < rq.sector + nsec) {
                            conflict = true;
                            break;
                        }
                    }
                    if (conflict) break;
                    // Pin this request's SHM mapping against drop_given_up() while preparing subsequent batch entries.
                    if (auto* e = g_shm.entry(msgs[j].shm_id)) {
                        saved_owners[bcount] = e->owner;
                        if (e->owner == 0u) e->owner = 0xFFFFFFFFu;
                    }
                    bdisk = d;
                    sg_reqs[bcount] = rq;
                    blens[bcount] = rlen;
                    ++bcount;
                }
                if (bcount >= 2u && bdisk && bdisk->dev) {
                    for (size_t k = 0; k < bcount; ++k) bdisk->written |= sg_reqs[k].is_write;
                    mb();
                    bool ok = false;
                    if (bdisk->dev->io_direct_sg_batch) {
                        ok = bdisk->dev->io_direct_sg_batch(bdisk->dev, g_ring, sg_reqs, bcount);
                    } else if (bdisk->dev->io_direct_batch) {
                        blk::DirectReq flat[kMaxIpcBatch]{};
                        for (size_t k = 0; k < bcount; ++k) {
                            flat[k] = blk::DirectReq{sg_reqs[k].is_write, sg_reqs[k].sector,
                                                     sg_reqs[k].segs[0].phys_addr, sg_reqs[k].segs[0].byte_len,
                                                     sg_reqs[k].req_id};
                        }
                        ok = bdisk->dev->io_direct_batch(bdisk->dev, g_ring, flat, bcount);
                    }
                    mb();
                    if (ok) {
                        g_batch_ios += static_cast<uint32_t>(bcount);
                        g_dma_multi += static_cast<uint32_t>(bcount);
                    }
                    for (size_t k = bcount; k-- > 0;) {
                        const abi::IpcMsg& m = msgs[idx + k];
                        if (auto* e = g_shm.entry(m.shm_id)) {
                            e->owner = ok ? saved_owners[k] : m.client_id;
                        }
                    }
                    for (size_t k = 0; k < bcount; ++k) {
                        const abi::IpcMsg& m = msgs[idx + k];
                        const int32_t rc = ok ? static_cast<int32_t>(blens[k]) : static_cast<int32_t>(abi::kErrIo);
                        reply_ids[nreplies] = m.req_id;
                        reply_stats[nreplies] = static_cast<uint32_t>(rc);
                        ++nreplies;
                    }
                    idx += bcount;
                    continue;
                }
                for (size_t k = bcount; k-- > 0;) {
                    if (auto* e = g_shm.entry(msgs[idx + k].shm_id)) e->owner = saved_owners[k];
                }
            }

            const abi::IpcMsg& m = msgs[idx];
            const int32_t rc = handle(m, ep_ctl);
            ++idx;
            if (rc == kReplyLater) continue;
            reply_ids[nreplies] = m.req_id;
            reply_stats[nreplies] = static_cast<uint32_t>(rc);
            ++nreplies;
        }
    }
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t task_id) {
    usr::ring_init(g_ring);
    usr::init_heap(&g_ring);

    usr::Vec<blk::BlkDev*> devs;
    g_pid = static_cast<uint32_t>(task_id);
    const bool fallback = !blk::probe_blk_all(g_ring, &devs, kMaxControllers, g_pid);
    uint8_t* ram = nullptr;
    if (fallback) {
        uint64_t va = 0;
        abi::Sqe map = usr::make_sqe(abi::OpCode::kMap, 0, 0, kRamdiskSectors * 512u, abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 107);
        map.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(g_ring, map) == 0) ram = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
    }

    for (const blk::BlkDev* dev : devs) setup_dma(dev); // contiguous memory before the cache takes its share

    // About 2 % of the memory
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
    constexpr size_t kCacheMin = 256u * 1024u, kCacheMax = 16u * 1024u * 1024u;
#elif defined(__mips64) || defined(__sparc__) || (defined(__powerpc__) && !defined(__powerpc64__))
    constexpr size_t kCacheMin = 128u * 1024u, kCacheMax = 1024u * 1024u; // 4 MiB user window: leaves room for the memory of clients
#else
    constexpr size_t kCacheMin = 128u * 1024u, kCacheMax = 4u * 1024u * 1024u;
#endif
    (void)g_cache.init_scaled(g_ring, kPageBytes, 5u, kCacheMin, kCacheMax, 8u);

    if (fallback) add_disk(nullptr, ram, 0);
    for (blk::BlkDev* dev : devs) register_device(dev);
    probe_lvm2();

    static constexpr char kAlias[] = "/disk0", kFirst[] = "/dev/blk0";
    abi::Sqe bind = usr::make_sqe(abi::OpCode::kBind, 0, reinterpret_cast<uintptr_t>(kAlias), sizeof(kAlias) - 1u, 0, 103);
    bind.aux[0] = reinterpret_cast<uintptr_t>(kFirst);
    bind.aux[1] = sizeof(kFirst) - 1u;
    usr::ring_call(g_ring, bind);

    run(serve("/dev/blk0.ctl", 0));
}
