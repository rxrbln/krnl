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
    __atomic_store_n(&_config.pages, uint32_t{0}, __ATOMIC_RELAXED);
    __atomic_store_n(&_config.actual, uint32_t{0}, __ATOMIC_RELAXED);
}

void VirtioBalloon::config_write(uint32_t at, uint32_t size, uint32_t v) {
    if (at == offsetof(hw::VirtioBalloonConfig, actual) && size == sizeof(v)) __atomic_store_n(&_config.actual, v, __ATOMIC_RELAXED);
}

size_t VirtioBalloon::request(uint32_t queue, Chain& chain) {
    if (queue == kInflate) inflate(chain);
    if (queue == kReport) {
        uint8_t* const base = _vm.ram_at(_vm.ram_base(), _vm.ram_low_size());
        const uint64_t total_ram = _vm.ram_size();
        if (base && total_ram <= ~size_t{0}) {
            const size_t ram_size = static_cast<size_t>(total_ram);
            const uintptr_t bp = reinterpret_cast<uintptr_t>(base);
            chain.each(true, 0, chain.writable(), [&](uint8_t* p, size_t n) {
                const uintptr_t pp = reinterpret_cast<uintptr_t>(p);
                if (pp >= bp && pp - bp <= ram_size && n > 0 && n <= ram_size - (pp - bp) && (pp - bp) % kFrame == 0 && n % kFrame == 0)
                    _vm.give_back(_ring, p, n);
                return true;
            });
        }
    }
    return 0; // pages that leave the balloon come with their next use
}

void VirtioBalloon::inflate(const Chain& chain) {
    constexpr size_t kMaxFrames = 1024;
    const size_t count = chain.readable() / sizeof(uint32_t);
    if (!count || count > kMaxFrames) return;
    _frames.clear();
    if (!_frames.resize(count)) return;
    chain.read(0, _frames.data(), _frames.size() * sizeof(uint32_t));
    usr::sort(_frames, [](uint32_t a, uint32_t b) { return a < b; });
    for (size_t i = 0, n; i < _frames.size(); i += n) {
        for (n = 1; i + n < _frames.size() && static_cast<uint64_t>(_frames[i + n]) == static_cast<uint64_t>(_frames[i]) + n;) ++n;
        if (uint8_t* p = _vm.ram_at(static_cast<uint64_t>(_frames[i]) * kFrame, n * kFrame)) _vm.give_back(_ring, p, n * kFrame);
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
