// vrtl: takes memory that the guest does not use back for the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_balloon.h"

#include "common/proc_value.h"
#include "common/sort.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/unistd.h"

namespace vrtl {

static constexpr uint32_t kFrame = 1u << hw::kVirtioBalloonShift;
static constexpr uint64_t kHugeBytes = uint64_t{512u} * kFrame; // 2 MiB

VirtioBalloon::VirtioBalloon(Vm& vm)
    : VirtioWorkers(vm, {hw::kVirtioPciVendor, hw::kVirtioPciBalloon, hw::kVirtioIdBalloon, 0x00, 0xFF}, hw::kVirtioBalloonFDeflateOnOom | hw::kVirtioBalloonFReporting, kQueues, 1) {
    usr::ring_init(_ring);
    const uint64_t ram = vm.ram_size();
    queue(kReport).most_bytes = ram > ~size_t{0} ? ~size_t{0} : static_cast<size_t>(ram); // a report lists free memory itself
}

VirtioBalloon::~VirtioBalloon() {
    __atomic_store_n(&_ending, 1u, __ATOMIC_SEQ_CST);
    futex_wake(_ending);
    _watcher.join();
    stop();
}

VirtioBalloon* VirtioBalloon::open(Vm& vm) {
    VirtioBalloon* b = new VirtioBalloon(vm);
    if (b->_watcher.start<VirtioBalloon, &VirtioBalloon::watch>(*b)) return b;
    fprintf(stderr, "vrtl: no thread for the balloon\n");
    delete b;
    return nullptr;
}

void VirtioBalloon::reset() {
    VirtioWorkers::reset();
    _buckets.clear();
    _bucket_seq = 0;
    __atomic_store_n(&_config.pages, uint32_t{0}, __ATOMIC_RELAXED);
    __atomic_store_n(&_config.actual, uint32_t{0}, __ATOMIC_RELAXED);
}

void VirtioBalloon::config_write(uint32_t at, uint32_t size, uint32_t v) {
    if (at == offsetof(hw::VirtioBalloonConfig, actual) && size == sizeof(v)) __atomic_store_n(&_config.actual, v, __ATOMIC_RELAXED);
}

size_t VirtioBalloon::request(uint32_t queue, Chain& chain) {
    if (queue == kInflate) inflate(chain);
    else if (queue == kDeflate) deflate(chain);
    else if (queue == kReport) report(chain);
    return 0; // pages that leave the balloon come with their next use
}

void VirtioBalloon::flush_bucket(const HugeBucket& b) {
    const uint64_t base_pfn = uint64_t{b.huge_pfn} * kHugePages;
    if (b.count == kHugePages) {
        if (uint8_t* p = _vm.ram_at(base_pfn * kFrame, kHugeBytes)) _vm.give_back(_ring, p, kHugeBytes);
        return;
    }
    uint32_t i = 0;
    while (i < kHugePages) {
        if (!((b.mask[i >> 6] >> (i & 63u)) & 1ull)) {
            if ((i & 63u) == 0u && b.mask[i >> 6] == 0ull) i += 64u;
            else ++i;
            continue;
        }
        uint32_t end = i + 1u;
        while (end < kHugePages && ((b.mask[end >> 6] >> (end & 63u)) & 1ull)) ++end;
        const uint64_t bytes = uint64_t{end - i} * kFrame;
        if (uint8_t* p = _vm.ram_at((base_pfn + i) * kFrame, bytes)) _vm.give_back(_ring, p, bytes);
        i = end;
    }
}

void VirtioBalloon::evict_oldest_bucket() {
    auto oldest = _buckets.end();
    for (auto it = _buckets.begin(); it != _buckets.end(); ++it) {
        if (oldest == _buckets.end() || static_cast<int32_t>(it->second.seq - oldest->second.seq) < 0) oldest = it;
    }
    if (oldest == _buckets.end()) return;
    flush_bucket(oldest->second);
    _buckets.erase(oldest);
}

void VirtioBalloon::accumulate_pfn(uint32_t pfn) {
    const uint32_t huge_pfn = pfn / kHugePages;
    const uint32_t sub = pfn % kHugePages;
    auto it = _buckets.find(huge_pfn);
    if (it == _buckets.end()) {
        if (_buckets.size() >= kMaxBuckets) evict_oldest_bucket();
        HugeBucket b{};
        b.huge_pfn = huge_pfn;
        b.seq = ++_bucket_seq;
        it = _buckets.emplace(huge_pfn, b).first;
    }
    HugeBucket& b = it->second;
    const uint64_t bit = uint64_t{1} << (sub & 63u);
    if (!(b.mask[sub >> 6] & bit)) {
        b.mask[sub >> 6] |= bit;
        ++b.count;
    }
    b.seq = ++_bucket_seq;
    if (b.count == kHugePages) {
        const uint64_t gpa = uint64_t{huge_pfn} * kHugeBytes;
        if (uint8_t* p = _vm.ram_at(gpa, kHugeBytes)) _vm.give_back(_ring, p, kHugeBytes);
        _buckets.erase(it);
    }
}

void VirtioBalloon::deflate(const Chain& chain) {
    constexpr size_t kMaxFrames = 1024;
    if (_buckets.empty()) return;
    const size_t count = chain.readable() / sizeof(uint32_t);
    if (!count || count > kMaxFrames) return;
    _frames.clear();
    if (!_frames.resize(count)) return;
    chain.read(0, _frames.data(), _frames.size() * sizeof(uint32_t));
    for (const uint32_t pfn : _frames) {
        const auto it = _buckets.find(pfn / kHugePages);
        if (it == _buckets.end()) continue;
        const uint32_t sub = pfn % kHugePages;
        const uint64_t bit = uint64_t{1} << (sub & 63u);
        if (it->second.mask[sub >> 6] & bit) {
            it->second.mask[sub >> 6] &= ~bit;
            if (--it->second.count == 0u) _buckets.erase(it);
        }
    }
}

void VirtioBalloon::report(const Chain& chain) {
    uint8_t* const base = _vm.ram_at(_vm.ram_base(), _vm.ram_low_size());
    const uint64_t total_ram = _vm.ram_size();
    if (!base || total_ram > ~size_t{0}) return;
    const size_t ram_size = static_cast<size_t>(total_ram);
    const uintptr_t bp = reinterpret_cast<uintptr_t>(base);
    struct Span {
        uintptr_t start;
        size_t len;
    };
    usr::Vec<Span> spans;
    chain.each(true, 0, chain.writable(), [&](uint8_t* p, size_t n) {
        const uintptr_t pp = reinterpret_cast<uintptr_t>(p);
        if (pp >= bp && pp - bp <= ram_size && n > 0 && n <= ram_size - (pp - bp) && (pp - bp) % kFrame == 0 && n % kFrame == 0)
            (void)spans.push({pp, n});
        return true;
    });
    if (spans.empty()) return;
    usr::sort(spans, [](const Span& a, const Span& b) { return a.start < b.start; });
    for (size_t i = 0; i < spans.size();) {
        uintptr_t start = spans[i].start;
        size_t len = spans[i].len;
        ++i;
        while (i < spans.size() && spans[i].start <= start + len) {
            const uintptr_t end = spans[i].start + spans[i].len;
            if (end > start + len) len = end - start;
            ++i;
        }
        // Issue whole 2 MiB-aligned runs first so NPT/EPT PDEs unmap without shattering.
        const uintptr_t rel = start - bp;
        const uintptr_t aligned_rel = (rel + static_cast<uintptr_t>(kHugeBytes) - 1u) & ~(static_cast<uintptr_t>(kHugeBytes) - 1u);
        const uintptr_t end_rel = rel + len;
        const uintptr_t aligned_end = end_rel & ~(static_cast<uintptr_t>(kHugeBytes) - 1u);
        if (aligned_end > aligned_rel) {
            if (aligned_rel > rel) _vm.give_back(_ring, base + rel, aligned_rel - rel);
            _vm.give_back(_ring, base + aligned_rel, aligned_end - aligned_rel);
            if (end_rel > aligned_end) _vm.give_back(_ring, base + aligned_end, end_rel - aligned_end);
        } else {
            _vm.give_back(_ring, base + rel, len);
        }
    }
}

void VirtioBalloon::inflate(const Chain& chain) {
    constexpr size_t kMaxFrames = 1024;
    const size_t count = chain.readable() / sizeof(uint32_t);
    if (!count || count > kMaxFrames) return;
    _frames.clear();
    if (!_frames.resize(count)) return;
    chain.read(0, _frames.data(), _frames.size() * sizeof(uint32_t));
    usr::sort(_frames, [](uint32_t a, uint32_t b) { return a < b; });
    // Deduplicate sorted PFNs
    size_t uniq = 0;
    for (size_t i = 0; i < _frames.size(); ++i) {
        if (uniq == 0 || _frames[i] != _frames[uniq - 1u]) _frames[uniq++] = _frames[i];
    }
    _frames.resize(uniq);

    // Issue complete 2 MiB-aligned 512-page runs immediately; accumulate partial 2 MiB blocks
    // across requests so Linux's 256-page batches coalesce into whole 2 MiB huge-page unmaps.
    for (size_t i = 0, n; i < _frames.size(); i += n) {
        for (n = 1; i + n < _frames.size() && static_cast<uint64_t>(_frames[i + n]) == static_cast<uint64_t>(_frames[i]) + n;) ++n;
        const uint64_t run_start = _frames[i];
        const uint64_t run_end = run_start + n;
        const uint64_t aligned_start = (run_start + kHugePages - 1u) & ~uint64_t{kHugePages - 1u};
        const uint64_t aligned_end = run_end & ~uint64_t{kHugePages - 1u};
        if (aligned_end > aligned_start) {
            for (uint64_t p = run_start; p < aligned_start; ++p) accumulate_pfn(static_cast<uint32_t>(p));
            for (uint64_t hp = aligned_start / kHugePages; hp < aligned_end / kHugePages; ++hp) _buckets.erase(static_cast<uint32_t>(hp));
            const uint64_t bytes = (aligned_end - aligned_start) * kFrame;
            if (uint8_t* ptr = _vm.ram_at(aligned_start * kFrame, bytes)) _vm.give_back(_ring, ptr, bytes);
            for (uint64_t p = aligned_end; p < run_end; ++p) accumulate_pfn(static_cast<uint32_t>(p));
        } else {
            for (uint64_t p = run_start; p < run_end; ++p) accumulate_pfn(static_cast<uint32_t>(p));
        }
    }
}

void VirtioBalloon::watch() {
    constexpr uint64_t kSecond = 1'000'000'000;
    for (uint64_t pause = kSecond; !__atomic_load_n(&_ending, __ATOMIC_SEQ_CST); futex_wait(_ending, 0, pause)) {
        char text[512]{};
        uint64_t free = 0, total = 0;
        if (!running() || readfile(AT_FDCWD, "/proc/meminfo", text, sizeof(text) - 1u, 0) <= 0) continue;
        if (!usr::proc_value(text, "free_pages", free) || !usr::proc_value(text, "total_pages", total)) continue;
        uint64_t most = _vm.ram_size() / kFrame / 4u * 3u;
        if (most > ~uint32_t{0}) most = ~uint32_t{0};
        const uint64_t low = total / 16u, enough = total / 8u;
        pause = free < total / 4u ? kSecond / 16u : kSecond;
        const uint64_t has = __atomic_load_n(&_config.actual, __ATOMIC_RELAXED);
        const uint32_t cur = __atomic_load_n(&_config.pages, __ATOMIC_RELAXED);
        uint64_t target = cur;
        if (free < low) target = has + (enough - free);
        else if (free > enough) target -= target < free - enough ? target : free - enough;
        if (target > most) target = most;
        if (target == cur) continue;
        __atomic_store_n(&_config.pages, static_cast<uint32_t>(target), __ATOMIC_RELAXED);
        config_changed();
    }
}

} // namespace vrtl
