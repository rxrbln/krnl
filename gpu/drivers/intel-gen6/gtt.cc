// Intel Gen6 to Gen7.5 global GTT: entries, the pool behind FbDev::pixels and driver memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen6.h"
#include "regs.h"

namespace fb::gen6 {

namespace {

// snb_pte_encode(), ivb_pte_encode(), hsw_pte_encode(): address bits 39:32 (38:32 on Haswell) sit in bits 11:4.
uint32_t pte(const Device& d, uint64_t pa, Cache c) {
    const uint32_t lo = static_cast<uint32_t>(pa) | 1u;
    if (d.hsw()) return lo | (static_cast<uint32_t>(pa >> 28) & 0x7f0u) | (c == Cache::kLlc ? 2u << 1 : 0u);
    return lo | (static_cast<uint32_t>(pa >> 28) & 0xff0u) | (c == Cache::kLlc ? 2u << 1 : 1u << 1);
}

uint64_t pte_addr(const Device& d, uint32_t v) {
    return (v & ~0xfffu) | static_cast<uint64_t>(v & (d.hsw() ? 0x7f0u : 0xff0u)) << 28;
}

void set_pte(const Device& d, uint32_t gtt, uint32_t v) { d.wr(d.pte_base + gtt / kPage * 4u, v); }
uint32_t get_pte(const Device& d, uint32_t gtt) { return d.rd(d.pte_base + gtt / kPage * 4u); }

void gtt_flush(Device& d) {
    (void)get_pte(d, 0);
    d.wr(reg::kGfxFlushCntl, 1);
    (void)d.rd(reg::kGfxFlushCntl);
    if (d.bcs) d.bcs->stale_tlb = true;
    if (d.vcs) d.vcs->stale_tlb = true;
    if (d.rcs) d.rcs->stale_tlb = true;
}

// Calls f for every part of [at, end) that is not in use.
template <class F> void holes(const gpu::Vec<GttRange>& used, uint64_t at, uint64_t end, F&& f) {
    while (at < end) {
        const uint64_t from = at;
        uint64_t next = end;
        for (const GttRange& r : used) {
            if (r.at <= at && r.end > at) at = r.end;
            else if (r.at > at && r.at < next) next = r.at;
        }
        if (at == from) f(at, next), at = next;
    }
}

void unmap(const Device& d, uint64_t at, uint64_t end) {
    for (; at < end; at += kPage) set_pte(d, static_cast<uint32_t>(at), d.scratch_pte);
}

// End of the stolen memory the driver may use: below the reserved part, else the last MiB
uint64_t stolen_top(const Device& d) {
    const uint32_t res = d.rd(reg::kStolenReserved);
    return res & 1u ? res & (d.gen7() ? 0x3fffu << 18 : 0xfffu << 20) : d.stolen + d.stolen_size - (1u << 20);
}

} // namespace

// Dirty lines of pages the engines access uncached would overwrite their results later.
void cache_flush([[maybe_unused]] const uint8_t* p, [[maybe_unused]] size_t n) {
#if defined(__i386__) || defined(__x86_64__)
    for (size_t i = 0; i < n; i += 64) asm volatile("clflush %0" : : "m"(p[i]));
#endif
    wmb();
}

bool gtt_init(Device& d, uint32_t gmch, uint32_t bdsm) {
    d.gtt_size = static_cast<uint64_t>(gmch >> 8 & 3u) * (1u << 20) / 4u * kPage;
    d.stolen = bdsm & ~0xfffffu;
    d.stolen_size = static_cast<uint64_t>(gmch >> 3 & 0x1fu) << 25;
    d.log("gtt: bytes ", d.gtt_size, " stolen memory at ", d.stolen);
    d.log("gtt: stolen bytes ", d.stolen_size, " reserved ", d.rd(reg::kStolenReserved));
    return d.gtt_size ? true : d.fail("gtt: no GTT memory");
}

// Without a firmware framebuffer the scanout starts at GTT offset 0 (PRI_SURF: 4 KiB aligned, pages through the GTT,
// HSW vol. 2c p.727): stolen memory from its start, else system pages; pool_init() maps the 128 PTEs behind it with the rest
bool scanout_map(Device& d, uint64_t bytes, uint64_t aperture) {
    const uint32_t n = static_cast<uint32_t>((bytes + kPage - 1) / kPage);
    const uint64_t end = aperture < d.gtt_size ? aperture : d.gtt_size;
    if (uint64_t{n} * kPage >= end) return d.fail("pool: scanout larger than the aperture");
    if (d.stolen && d.stolen_size && stolen_top(d) > d.stolen && stolen_top(d) - d.stolen >= uint64_t{n} * kPage) {
        for (uint32_t i = 0; i < n; ++i) set_pte(d, i * kPage, pte(d, d.stolen + uint64_t{i} * kPage, Cache::kNone));
        d.log("pool: scanout in stolen memory, bytes ", uint64_t{n} * kPage);
    } else {
        gpu::Vec<uint64_t> bus;
        const uint8_t* cpu = bus.resize(n) ? d.sys.dma_alloc(n, bus.data()) : nullptr;
        if (!cpu) return d.fail("pool: no memory for the scanout");
        cache_flush(cpu, uint64_t{n} * kPage);
        for (uint32_t i = 0; i < n; ++i) set_pte(d, i * kPage, pte(d, bus[i], Cache::kNone));
        d.log("pool: scanout in system memory, bytes ", uint64_t{n} * kPage);
    }
    gtt_flush(d);
    return true;
}

// The pool starts at the firmware framebuffer, whose entries stay. Stolen memory follows, then system memory.
// Other entries the display reads stay as well; all that nobody has allocated point to a scratch page.
bool pool_init(Device& d, uint32_t fb_off, uint32_t fb_bytes, uint64_t aperture, uint64_t ram) {
    uint32_t fb_end = fb_off + ((fb_bytes + kPage - 1) & ~(kPage - 1));
    uint64_t end = aperture < d.gtt_size ? aperture : d.gtt_size;
    if (d.gtt_size / kPage * 4 > d.pte_base) return d.fail("pool: invalid GTT size");
    if (d.snb()) {
        if (end < uint64_t{fb_off} + fb_bytes) return d.fail("pool: invalid Sandy Bridge GTT size");
        for (uint32_t at = fb_off; at < fb_end; at += kPage)
            if (!(get_pte(d, at) & 1)) return d.fail("pool: unmapped firmware page");
    }
    if (fb_end >= end) return d.fail("pool: framebuffer outside the aperture");
    gpu::Vec<GttRange> used;
    if (!display_used(d, used)) return d.fail("pool: out of memory");
    for (const GttRange& r : used) // the rest of its last row of tiles
        while (r.at < fb_end && fb_end < r.end && fb_end < end && get_pte(d, fb_end) & 1) fb_end += kPage;
    for (const GttRange& r : used) if (r.at >= fb_end && r.at < end) end = r.at;
    const uint32_t first = get_pte(d, fb_off), last = get_pte(d, fb_end - kPage);
    d.log("pool: framebuffer entries ", first, " to ", last);
    if (!(first & last & 1u)) return d.fail("pool: framebuffer without GTT entries");

    uint64_t next = 0, stolen_end = 0;
    if (d.stolen && d.stolen_size && pte_addr(d, first) >= d.stolen && pte_addr(d, last) < d.stolen + d.stolen_size) {
        next = pte_addr(d, last) + kPage;
        stolen_end = stolen_top(d);
        if (stolen_end <= next || stolen_end > d.stolen + d.stolen_size) stolen_end = next;
        for (const GttRange& r : used)
            for (uint64_t i = r.at < fb_end ? fb_end : r.at; i < r.end && i < d.gtt_size; i += kPage)
                if (const uint64_t pa = pte_addr(d, get_pte(d, static_cast<uint32_t>(i))); pa >= next && pa < stolen_end) stolen_end = pa;
    }
    uint64_t scratch = 0;
    const uint8_t* page = d.sys.dma_alloc(1, &scratch);
    if (!page) return d.fail("pool: no scratch page");
    cache_flush(page, kPage);
    d.scratch_pte = pte(d, scratch, Cache::kNone);
    const uint64_t from_stolen = stolen_end - next;

    // System memory for the rest of the aperture, at most an eighth of it all.
    uint64_t want = end - fb_end > from_stolen ? end - fb_end - from_stolen : 0;
    if (want > ram / 8) want = ram / 8 & ~uint64_t{kPage - 1};
    uint8_t* cpu = nullptr;
    gpu::Vec<uint64_t> bus;
    for (; want >= 1u << 20; want = want / 2 & ~uint64_t{kPage - 1}) {
        const uint32_t n = static_cast<uint32_t>(want / kPage);
        if (bus.resize(n) && (cpu = d.sys.dma_alloc(n, bus.data()))) break;
    }
    if (!cpu) want = 0;
    else cache_flush(cpu, want);

    uint32_t at = fb_end;
    for (; next < stolen_end && at < end; next += kPage, at += kPage) set_pte(d, at, pte(d, next, Cache::kNone));
    for (uint64_t i = 0; i < want / kPage && at < end; ++i, at += kPage) set_pte(d, at, pte(d, bus[i], Cache::kNone));
    uint64_t free = 0;
    if (!used.push({fb_off, at})) return d.fail("pool: out of memory");
    holes(used, 0, d.gtt_size, [&](uint64_t from, uint64_t to) { unmap(d, from, to), free += to - from; });
    gtt_flush(d);
    d.log("gtt: scratch page ", scratch, " for bytes ", free);
    d.log("gtt: bytes kept for other planes ", d.gtt_size - free - (at - fb_off));
    d.pool = fb_off;
    d.vram_bytes = at - fb_off;
    d.log("pool: bytes ", at - fb_off, " from system memory ", want);

    const uint64_t behind = aperture < d.gtt_size ? aperture : 0;
    bool ok = false;
    if (behind) holes(used, behind, d.gtt_size - kPage, [&](uint64_t from, uint64_t to) {
        if (ok) d.gtt_heap.release(from, to - from);
        else ok = d.gtt_heap.init(from, to - from);
        d.sys_reach += to - from;
    });
    d.sys_reach = d.sys_reach / 4 * 3; // the rest is for the driver
    return ok ? true : d.fail("gtt: no space behind the aperture");
}

bool sysmem_alloc(Device& d, Mem& m, uint64_t bytes, Cache cache) {
    const uint32_t n = static_cast<uint32_t>((bytes + kPage - 1) / kPage);
    const uint64_t at = d.gtt_heap.alloc(uint64_t{n} * kPage, kPage);
    gpu::Vec<uint64_t> bus;
    uint32_t handle = 0;
    uint8_t* cpu = at && bus.resize(n) ? d.sys.dma_alloc(n, bus.data(), &handle) : nullptr;
    if (!cpu) {
        if (at) d.gtt_heap.release(at, uint64_t{n} * kPage);
        return false;
    }
    if (cache == Cache::kNone) cache_flush(cpu, n * kPage);
    for (uint32_t i = 0; i < n; ++i) set_pte(d, static_cast<uint32_t>(at) + i * kPage, pte(d, bus[i], cache));
    gtt_flush(d);
    m = Mem{cpu, at, uint64_t{n} * kPage, handle, false};
    return true;
}

// The engines must be done with it.
void sysmem_free(Device& d, Mem& m) {
    unmap(d, m.gtt, m.gtt + m.size);
    gtt_flush(d);
    d.gtt_heap.release(m.gtt, m.size);
    d.sys.dma_free(m.handle);
    m = Mem{};
}

// The first mapping that starts after off
static size_t sys_maps_above(const Device& d, uint64_t off) {
    size_t lo = 0, hi = d.sys_maps.size();
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        if (d.sys_maps[mid].off <= off) lo = mid + 1;
        else hi = mid;
    }
    return lo;
}

const SysMap* sys_map_at(const Device& d, uint64_t off) {
    const size_t i = sys_maps_above(d, off);
    return i && off - d.sys_maps[i - 1].off < d.sys_maps[i - 1].size ? &d.sys_maps[i - 1] : nullptr;
}

static bool sys_map_add(Device& d, const SysMap& m) {
    const size_t to = sys_maps_above(d, m.off);
    size_t i = d.sys_maps.size();
    if (!d.sys_maps.push({})) return false;
    for (; i > to; --i) d.sys_maps[i] = d.sys_maps[i - 1];
    d.sys_maps[i] = m;
    return true;
}

static void sys_map_remove(Device& d, const SysMap* m) {
    for (size_t i = static_cast<size_t>(m - &d.sys_maps[0]); i + 1 < d.sys_maps.size(); ++i) d.sys_maps[i] = d.sys_maps[i + 1];
    d.sys_maps.pop();
}

// Cached entries: the engines see what is in the cache of the CPU, and the CPU what they write.
void sys_hooks(Device& d) {
    d.sys_max_addr = d.hsw() ? 1ull << 39 : 1ull << 40;
    d.hw_sys_map = [](FbDev* self, const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off) {
        Device& d = dev(self);
        const uint64_t size = uint64_t{count} * page;
        const uint64_t at = size && page % kPage == 0 ? d.gtt_heap.alloc(size, kPage) : 0;
        if (!at) return false;
        if (!sys_map_add(d, {at - d.pool, size, cpu, 0})) return d.gtt_heap.release(at, size), false;
        for (uint64_t i = 0; i < size; i += kPage)
            set_pte(d, static_cast<uint32_t>(at + i), pte(d, bus[i / page] + i % page, Cache::kLlc));
        gtt_flush(d);
        off = at - d.pool;
        return true;
    };
    d.hw_sys_unmap = [](FbDev* self, uint64_t off) {
        Device& d = dev(self);
        const SysMap* m = sys_map_at(d, off);
        if (!m) return;
        unmap(d, d.pool + off, d.pool + off + m->size);
        gtt_flush(d); // the engines drop their copies of the entries before the next request
        d.gtt_heap.release(d.pool + off, m->size);
        sys_map_remove(d, m);
    };
    d.hw_sys_take = [](FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
        Device& d = dev(self);
        Mem m;
        if (!bytes || bytes > d.sys_limit || d.sys_used > d.sys_limit - bytes || !sysmem_alloc(d, m, bytes)) return false;
        if (!sys_map_add(d, {m.gtt - d.pool, m.size, m.cpu, m.handle})) return sysmem_free(d, m), false;
        d.sys_used += m.size;
        off = m.gtt - d.pool, cpu = m.cpu;
        return true;
    };
    d.hw_sys_give = [](FbDev* self, uint64_t off) {
        Device& d = dev(self);
        const SysMap* s = sys_map_at(d, off);
        if (!s || !s->handle) return;
        Mem m{s->cpu, d.pool + s->off, s->size, s->handle, false};
        sys_map_remove(d, s);
        d.sys_used -= m.size;
        sysmem_free(d, m);
    };
}

} // namespace fb::gen6
