// Block device server exposing raw disks and MBR/GPT/APM partitions under /dev/blk*
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pci_client.h"
#include "abi/endian.h"
#include "blk-srv/partitions.h"
#include "common/klog.h"
#include "common/lru_cache.h"
#include "common/mem.h"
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

// Next part of `left` bytes for read_sector/write_sector: whole sectors first, then a partial one
uint32_t copy_chunk(const blk::BlkDev* dev, uint32_t left) {
    if (left > dev->max_copy_bytes) return dev->max_copy_bytes;
    return left > 512u ? left & ~511u : left;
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

constexpr uint32_t kPageBytes = 4096, kPageSectors = 8;
constexpr uint32_t kRequestBytes = 65536;             // largest read or write
constexpr uint32_t kKeyShift = 48;                    // a cache key is the number of the disk, then that of the page
constexpr uint64_t kMaxSector = kPageSectors * (uint64_t{1} << kKeyShift);

struct Disk {
    uint32_t     number = 0;
    blk::BlkDev* dev = nullptr; // null: RAM disk
    uint8_t*     ram = nullptr;
    int32_t      ep = -1, ep_parts = -1;
    const char*  scheme = "none";
    mutable bool written = false; // since the drive has last written its cache
    usr::Vec<blk::Partition> parts{};
    const char* name() const { return dev ? dev->name : "ramdisk"; }
};

abi::IoRing g_ring;
usr::Vec<Disk*> g_disks; // sorted by number
struct Slot {
    uint32_t number;
    blk::BlkDev* dev;
};
usr::Vec<Slot> g_slots; // persistent controllers, including empty sockets
OpenTable g_opens;
usr::BlockLruCache g_cache; // of all disks
uint32_t g_dma_multi = 0;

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
        size_t at = usr::append_uint(text, usr::append_str(text, 0, "/dev/blk"), number);
        at = usr::append_str(text, at, suffix);
        if (n) at = usr::append_uint(text, at, n);
        text[at] = '\0';
    }
};

// The buffer grows with the disks; no transfer is going on.
void setup_dma(const blk::BlkDev* dev) {
    if (!dev || !dev->io_direct_batch) return;
    const uint32_t want = dev->max_dma_bytes >= kRequestBytes ? kRequestBytes : kPageBytes;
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
    auto* dma = reinterpret_cast<uint8_t*>(g_dma.va);
    uint32_t most = g_dma.bytes;
    if (dev->max_dma_bytes >= 512u && dev->max_dma_bytes < most) most = dev->max_dma_bytes & ~511u;
    for (uint32_t off = 0, chunk; off < bytes; off += chunk) {
        chunk = bytes - off < most ? bytes - off : most;
        if (write) fast_copy(dma, buf + off, chunk);
        const blk::DirectReq req{write, sec + off / 512u, g_dma.pa, chunk, 0};
        mb();
        const bool ok = dev->io_direct_batch(dev, g_ring, &req, 1);
        mb();
        if (!ok) return false;
        if (!write) fast_copy(buf + off, dma, chunk);
        if (chunk > 512u) ++g_dma_multi;
    }
    return true;
}

bool disk_io(const Disk& d, bool write, uint64_t sec, void* data, uint32_t bytes) {
    auto* buf = static_cast<uint8_t*>(data);
    blk::BlkDev* dev = d.dev;
    if (!dev) return ram_io(d, write, sec, buf, bytes);
    if (write && !dev->write_sector) return false;
    d.written |= write;
    if (dev->io_direct_batch && g_dma.bytes && (bytes & 511u) == 0) return dma_io(dev, write, sec, buf, bytes);
    mb();
    for (uint32_t off = 0, chunk; off < bytes; off += chunk) {
        chunk = copy_chunk(dev, bytes - off);
        char* at = reinterpret_cast<char*>(buf + off);
        if (!(write ? dev->write_sector(dev, g_ring, sec + off / 512u, at, chunk) : dev->read_sector(dev, g_ring, sec + off / 512u, at, chunk))) return false;
    }
    mb();
    return true;
}

// Between a disk and the memory of a client; false if the driver cannot do that and nothing was moved.
bool direct_io(const Disk& d, bool write, uint64_t sec, const abi::IpcMsg& msg, uint32_t bytes, bool* ok) {
    blk::BlkDev* dev = d.dev;
    if (!dev || !dev->io_direct_sg || ((bytes | msg.shm_offset) & 511u) || msg.shm_offset + bytes > kMaxShmPages * kPageBytes) return false;
    const ShmPins* pins = resolve_client_shm_pages(g_ring, msg.shm_id, (msg.shm_offset + bytes + kPageBytes - 1u) / kPageBytes);
    if (!pins) return false;
    blk::SgSeg segs[kMaxShmPages]{};
    size_t n = 0;
    for (uint32_t off = msg.shm_offset, left = bytes, take; left; off += take, left -= take) {
        const uint32_t in_page = off % kPageBytes;
        take = kPageBytes - in_page < left ? kPageBytes - in_page : left;
        const uint64_t pa = pins->pa[off / kPageBytes] + in_page;
        if (dev->dma32 && pa + take > blk::kDma32) return false;
        if (n && segs[n - 1u].phys_addr + segs[n - 1u].byte_len == pa) segs[n - 1u].byte_len += take;
        else segs[n++] = blk::SgSeg{pa, take};
    }
    d.written |= write;
    mb();
    *ok = dev->io_direct_sg(dev, g_ring, write, sec, segs, n);
    mb();
    if (!*ok) g_shm.entry(msg.shm_id)->owner = msg.client_id; // the disk may still write there
    else if (bytes > 512u) ++g_dma_multi;
    return true;
}

// --- Cache ---

uint64_t page_key(const Disk& d, uint64_t page) { return static_cast<uint64_t>(d.number) << kKeyShift | page; }

bool write_page(uint64_t key, uint8_t* data) {
    const Disk* d = find_disk(static_cast<uint32_t>(key >> kKeyShift));
    return d && disk_io(*d, true, (key & ((uint64_t{1} << kKeyShift) - 1u)) * kPageSectors, data, kPageBytes);
}

// False when the disk refuses a page, which then stays in the cache.
bool flush_disk(const Disk& d) {
    return g_cache.flush_if([&](uint64_t key) { return key >> kKeyShift == d.number; }, write_page);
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
    return ok;
}

// Before a transfer past the cache; a write also drops the pages it overlaps.
bool flush_range(const Disk& d, uint64_t sec, uint32_t sectors, bool drop) {
    if (!g_cache.ready() || (!drop && g_cache.stats().dirty_slots == 0)) return true;
    const uint64_t first = sec / kPageSectors, last = (sec + sectors - 1u) / kPageSectors;
    for (uint64_t p = first; p <= last; ++p) {
        const uint32_t slot = g_cache.peek(page_key(d, p));
        if (slot != usr::kCacheNil && g_cache.is_dirty(slot) && !g_cache.flush_key(page_key(d, p), write_page)) return false;
    }
    for (uint64_t p = first; drop && p <= last; ++p) (void)g_cache.invalidate(page_key(d, p));
    return true;
}

bool cached_io(const Disk& d, bool write, uint64_t sec, uint8_t* buf, uint32_t sectors) {
    for (uint32_t done = 0, take; done < sectors; done += take) {
        const uint64_t at = sec + done, page = at / kPageSectors, key = page_key(d, page);
        const auto in_page = static_cast<uint32_t>(at % kPageSectors);
        take = kPageSectors - in_page < sectors - done ? kPageSectors - in_page : sectors - done;
        uint8_t* data = buf + done * 512u;
        uint32_t slot = g_cache.lookup(key);
        if (slot == usr::kCacheNil) {
            slot = g_cache.insert_or_acquire(key, write_page);
            const bool fill = !write || take < kPageSectors;
            if (slot == usr::kCacheNil || (fill && !disk_io(d, false, page * kPageSectors, g_cache.slot_data(slot), kPageBytes))) {
                (void)g_cache.invalidate(key);
                if (!disk_io(d, write, at, data, take * 512u)) return false;
                continue;
            }
        }
        uint8_t* cached = g_cache.slot_data(slot) + in_page * 512u;
        fast_copy(write ? cached : data, write ? data : cached, take * 512u);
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
    d->ep = serve(Path(number).text, abi::kServeOpenNotify);
    if (dev) {
        d->scheme = blk::read_partitions(dev, g_ring, &d->parts);
        for (blk::Partition& p : d->parts) p.ep = serve(Path(number, "p", p.number).text, abi::kServeOpenNotify);
    }
    d->ep_parts = serve(Path(number, ".parts").text, 0); // last: tells that the partitions are there
    usr::KlogLine(g_ring).s("blk").u(number).s(": ").s(d->name()).s(", ").u(static_cast<uint32_t>(d->parts.size())).s(" partitions (").s(d->scheme).s(")");
}

// Blocks in the cache are lost, clients get errors from here on.
void remove_disk(Disk* d) {
    unserve(d->ep_parts);
    for (const blk::Partition& p : d->parts) unserve(p.ep);
    unserve(d->ep);
    g_opens.forget_disk(d->number);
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

// Keep the slot number reserved when empty, even if another disk arrives.
// Unserve and discard the old disk before the controller can accept new media.
bool reserved(uint32_t number) {
    for (const Slot& slot : g_slots) if (slot.number == number) return true;
    return false;
}

void poll_slots() {
    for (const Slot& slot : g_slots) {
        Disk* disk = find_disk(slot.number);
        const bool ready = slot.dev->media_ready(slot.dev, g_ring, disk != nullptr);
        if (disk && !ready) remove_disk(disk);
        if (!disk && ready) add_disk(slot.dev, nullptr, slot.number);
    }
}

// Takes up the USB disks that were plugged in or out since the last look; a scan finds every disk that is not in use.
bool update_disks(bool scan) {
    usr::Vec<blk::BlkDev*> devs;
    if (scan) {
        for (const Disk* d : g_disks) if (d->dev && !devs.push(d->dev)) return false;
        for (const Slot& slot : g_slots) if (!find_disk(slot.number) && !devs.push(slot.dev)) return false;
    }
    const size_t known = devs.size();
    if (scan) blk::probe_blk_all(g_ring, &devs, kMaxControllers, g_pid, true);
    else blk::usb_disks_find(&devs);
    for (size_t i = 0; i < g_disks.size();) {
        Disk* d = g_disks[i];
        if (d->dev && d->dev->usb_id && !blk::usb_disk_present(d->dev)) remove_disk(d);
        else ++i;
    }
    for (size_t i = known; i < devs.size(); ++i) {
        uint32_t number = 0;
        while (find_disk(number) || reserved(number)) ++number;
        add_disk(devs[i], nullptr, number);
    }
    return true;
}

// Hands back a disk that nobody uses: its controller, for example to an isolated driver, or before it is unplugged.
int32_t detach_disk(uint32_t number) {
    Disk* d = find_disk(number);
    if (!d || !d->dev) return abi::kErrNoEnt;
    if (!d->dev->release || (d->dev->pci_bdf == blk::kNoPci && !d->dev->usb_id)) return abi::kErrNotImpl;
    if (g_opens.in_use(number)) return abi::kErrBusy;
    if (!sync_disk(*d)) return abi::kErrIo;
    const uint32_t bdf = d->dev->pci_bdf;
    remove_disk(d);
    if (bdf == blk::kNoPci) return abi::kErrOk;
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

int32_t read_ctl(const abi::IpcMsg& msg) {
    const usr::CacheStats& c = g_cache.stats();
    const Disk* first = find_disk(0);
    Text t;
    t.s("drv=").s(first ? first->name() : "none").s(" hits=").u(c.hits).s(" misses=").u(c.misses).s(" dirty=").u(c.dirty_slots);
    t.s(" dirty_flushes=").u(c.dirty_writes).s(" evictions=").u(c.evictions).s(" dma_multi=").u(g_dma_multi);
    t.s(" slots=").u(c.slots).s(" bytes=").u(c.capacity_bytes);
    if (first && first->dev && first->dev->sectors) t.s(" sectors=").u(first->dev->sectors);
    if (first && first->dev && !first->dev->write_sector) t.s(" ro=1");
    for (const Disk* d : g_disks) if (d->number) t.s(" blk").u(d->number).s("=").s(d->name());
    return t.s("\n").read(msg);
}

// "detach blk<n>" or "scan"; anything else writes all disks back.
int32_t write_ctl(const abi::IpcMsg& msg) {
    static constexpr char kDetach[] = "detach blk", kScan[] = "scan";
    constexpr size_t kPrefix = sizeof(kDetach) - 1u;
    const auto len = static_cast<int32_t>(msg.len);
    const char* text = msg.shm_id ? client_data(msg) : msg.len <= sizeof(msg.data) ? msg.data : nullptr;
    if (text && msg.len > kPrefix && __builtin_memcmp(text, kDetach, kPrefix) == 0) {
        uint32_t number = 0;
        size_t i = kPrefix;
        for (; i < msg.len && text[i] >= '0' && text[i] <= '9' && number < 100000u; ++i) number = number * 10u + static_cast<uint32_t>(text[i] - '0');
        if (i == kPrefix || (i < msg.len && text[i] != '\n' && text[i] != '\0')) return abi::kErrInval;
        const int32_t r = detach_disk(number);
        return r == abi::kErrOk ? len : r;
    }
    if (text && msg.len >= sizeof(kScan) - 1u && __builtin_memcmp(text, kScan, sizeof(kScan) - 1u) == 0)
        return update_disks(true) ? len : static_cast<int32_t>(abi::kErrNoMem);
    return sync_disks() ? len : static_cast<int32_t>(abi::kErrIo);
}

int32_t read_parts(const Disk& d, const abi::IpcMsg& msg) {
    Text t;
    t.s("scheme=").s(d.scheme).s("\n");
    for (const blk::Partition& p : d.parts) {
        t.s(Path(d.number, "p", p.number).text).s(" lba=").u(p.start).s(" sectors=").u(p.count).s(" type=").s(p.label[0] ? p.label : "part");
        if (p.uuid[0]) t.s(" partuuid=").s(p.uuid);
        t.s("\n");
    }
    return t.read(msg);
}

int32_t read_write(const Disk& d, uint64_t first, uint64_t count, const abi::IpcMsg& msg) {
    const bool write = msg.op == static_cast<uint32_t>(abi::OpCode::kWrite);
    if (write && d.dev && !d.dev->write_sector) return abi::kErrPerm;
    if (!write && !msg.len) return (msg.file_offset == abi::kBlkSyncDrive ? sync_disk(d) : flush_disk(d)) ? 0 : static_cast<int32_t>(abi::kErrIo);
    if (!msg.len || msg.len > kRequestBytes) return abi::kErrInval;
    const uint64_t at = msg.file_offset / 512u;
    const auto skip = static_cast<uint32_t>(msg.file_offset & 511u);
    if (at >= count) return 0; // the end of the partition or disk
    const uint64_t left = count - at > kRequestBytes / 512u ? kRequestBytes : (count - at) * 512u - skip;
    const uint32_t len = msg.len < left ? msg.len : static_cast<uint32_t>(left);
    const uint32_t sectors = (skip + len + 511u) / 512u;
    const uint64_t sec = first + at;
    if (sec > kMaxSector - sectors) return abi::kErrInval;
    char* mem = client_data(msg);
    if (!mem) return abi::kErrInval;
    auto* data = reinterpret_cast<uint8_t*>(mem);

    if (!skip && (len & 511u) == 0 && len <= kPageBytes && g_cache.ready())
        return cached_io(d, write, sec, data, sectors) ? static_cast<int32_t>(len) : static_cast<int32_t>(abi::kErrIo);
    if (skip && write) return abi::kErrInval;
    if (!flush_range(d, sec, sectors, write)) return abi::kErrIo;
    bool ok = true;
    if (skip) { // whole sectors through a buffer
        uint8_t buf[512];
        for (uint32_t done = 0, take; ok && done < len; done += take) {
            const uint32_t off = (skip + done) % 512u;
            take = 512u - off < len - done ? 512u - off : len - done;
            ok = disk_io(d, false, sec + (skip + done) / 512u, buf, sizeof(buf));
            if (ok) fast_copy(data + done, buf + off, take);
        }
    } else if (!direct_io(d, write, sec, msg, len, &ok)) {
        ok = disk_io(d, write, sec, data, len);
    }
    return ok ? static_cast<int32_t>(len) : static_cast<int32_t>(abi::kErrIo);
}

int32_t handle(const abi::IpcMsg& msg, int32_t ep_ctl) {
    const auto ep = static_cast<int32_t>(msg.reserved);
    const auto op = static_cast<abi::OpCode>(msg.op);
    const bool read = op == abi::OpCode::kRead, write = op == abi::OpCode::kWrite, close = op == abi::OpCode::kClose;
    if (ep == ep_ctl) return read ? read_ctl(msg) : write ? write_ctl(msg) : close ? abi::kErrOk : abi::kErrInval;
    for (const Disk* d : g_disks) {
        if (ep == d->ep_parts) return read ? read_parts(*d, msg) : close ? abi::kErrOk : abi::kErrInval;
        const uint64_t capacity = d->dev && d->dev->sectors ? d->dev->sectors : ~uint64_t{0} / 512u;
        uint64_t first = 0, count = capacity;
        bool found = ep == d->ep;
        for (size_t i = 0; i < d->parts.size() && !found; ++i) {
            if (ep != d->parts[i].ep) continue;
            found = true;
            first = d->parts[i].start;
            count = d->parts[i].count;
        }
        if (!found) continue;
        if (first >= capacity || count > capacity - first) return abi::kErrInval;
        if (op == abi::OpCode::kOpen && d->dev && !d->dev->write_sector && (msg.file_offset & abi::kOpenWrite)) return abi::kErrPerm;
        if (op == abi::OpCode::kOpen) return g_opens.claim(d->number, first, first + count, (msg.file_offset & abi::kOpenExclusive) != 0);
        if (close) {
            g_opens.release(msg.fid);
            if (!g_opens.in_use(d->number)) (void)sync_disk(*d); // it may be unplugged now
            return abi::kErrOk;
        }
        return read || write ? read_write(*d, first, count, msg) : static_cast<int32_t>(abi::kErrInval);
    }
    return abi::kErrInval;
}

[[noreturn]] void run(int32_t ep_ctl) {
    // Where the disks at boot did not need the USB service it may still come.
    constexpr uint32_t kAttachMs = 500, kAttachTries = 40, kPollMs = 100;
    uint32_t tries = blk::usb_disks_event() ? 0u : kAttachTries * (g_slots.empty() ? 1u : kAttachMs / kPollMs);
    uint64_t next_poll = 0;
    abi::IpcMsg msg;
    bool has_reply = false;
    uint32_t reply_id = 0, status = 0;
    for (;;) {
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 241);
        if (!g_slots.empty()) {
            // Check the deadline under continuous traffic as well as on an
            // idle timeout. Complete the previous IPC before ending its service.
            const uint64_t now = usr::clock_us(g_ring);
            if (now >= next_poll) {
                if (has_reply) usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kIpcReply, reply_id, 0, 0, status, 240));
                has_reply = false;
                poll_slots();
                next_poll = now + kPollMs * 1000u;
            }
            recv.op_flags |= abi::kIpcRecvTimeout;
            recv.aux[1] = (next_poll - now + 999u) / 1000u;
        }
        if (tries && blk::usb_disks_attach(g_ring, 0)) tries = 0;
        if (const uint32_t* event = blk::usb_disks_event()) {
            recv.op_flags |= abi::kIpcRecvWakeFutex;
            recv.offset = blk::usb_disks_arm();
            recv.aux[2] = reinterpret_cast<uintptr_t>(event);
            if (blk::usb_disks_changed()) {
                if (has_reply) usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kIpcReply, reply_id, 0, 0, status, 240));
                has_reply = false;
                (void)update_disks(false);
                continue;
            }
        } else if (tries && g_slots.empty()) {
            recv.op_flags |= abi::kIpcRecvTimeout;
            recv.aux[1] = kAttachMs;
        }
        const int32_t r = usr::ipc_reply_and_recv(g_ring, recv, has_reply, reply_id, status);
        has_reply = r > 0;
        if (has_reply) {
            status = static_cast<uint32_t>(handle(msg, ep_ctl));
            reply_id = msg.req_id;
        } else if (tries && r == abi::kErrAgain) {
            --tries;
        }
    }
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t task_id) {
    usr::ring_init(g_ring);
    usr::init_heap(&g_ring);

    usr::Vec<blk::BlkDev*> devs;
    g_pid = static_cast<uint32_t>(task_id);
    blk::probe_blk_all(g_ring, &devs, kMaxControllers, g_pid);
    uint8_t* ram = nullptr;
    if (devs.empty()) {
        uint64_t va = 0;
        abi::Sqe map = usr::make_sqe(abi::OpCode::kMap, 0, 0, kRamdiskSectors * 512u, abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 107);
        map.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(g_ring, map) == 0) ram = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
    }

    for (const blk::BlkDev* dev : devs) setup_dma(dev); // contiguous memory before the cache takes its share

    // About 2 % of the memory
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
    constexpr size_t kCacheMin = 256u * 1024u, kCacheMax = 16u * 1024u * 1024u;
#elif defined(__mips__) || defined(__sparc__) || (defined(__powerpc__) && !defined(__powerpc64__))
    constexpr size_t kCacheMin = 128u * 1024u, kCacheMax = 1024u * 1024u; // 4 MiB user window: leaves room for the memory of clients
#else
    constexpr size_t kCacheMin = 128u * 1024u, kCacheMax = 4u * 1024u * 1024u;
#endif
    (void)g_cache.init_scaled(g_ring, kPageBytes, 5u, kCacheMin, kCacheMax, 8u);

    if (devs.empty()) add_disk(nullptr, ram, 0);
    for (uint32_t i = 0; i < devs.size(); ++i) {
        blk::BlkDev* dev = devs[i];
        if (!dev->media_ready) add_disk(dev, nullptr, i);
        else if (!g_slots.push(Slot{i, dev}) && dev->release) dev->release(dev, g_ring);
    }

    static constexpr char kAlias[] = "/disk0", kFirst[] = "/dev/blk0";
    abi::Sqe bind = usr::make_sqe(abi::OpCode::kBind, 0, reinterpret_cast<uintptr_t>(kAlias), sizeof(kAlias) - 1u, 0, 103);
    bind.aux[0] = reinterpret_cast<uintptr_t>(kFirst);
    bind.aux[1] = sizeof(kFirst) - 1u;
    usr::ring_call(g_ring, bind);

    run(serve("/dev/blk0.ctl", 0));
}
