// vrtl: takes memory that the guest does not use back for the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "virtio_workers.h"

#include <unordered_map>

namespace vrtl {

// The guest reports its free memory, and gives up more of it, such as file caches, while the host has little.
class VirtioBalloon : public VirtioWorkers {
public:
    ~VirtioBalloon() override;
    static VirtioBalloon* open(Vm& vm); // or prints why it cannot

private:
    explicit VirtioBalloon(Vm& vm);

    enum : uint32_t { kInflate, kDeflate, kReport, kQueues };
    static constexpr uint32_t kHugePages = 512u; // 2 MiB / 4 KiB
    static constexpr size_t kMaxBuckets = 32u;

    struct HugeBucket {
        uint32_t huge_pfn = 0;
        uint16_t count = 0;
        uint32_t seq = 0;
        uint64_t mask[8]{};
    };

    size_t request(uint32_t queue, Chain& chain) override;
    void reset() override;
    const uint8_t* config(size_t& size) const override { return size = sizeof(_config), reinterpret_cast<const uint8_t*>(&_config); }
    void config_write(uint32_t at, uint32_t size, uint32_t v) override;
    void inflate(const Chain& chain);
    void deflate(const Chain& chain);
    void report(const Chain& chain);
    void accumulate_pfn(uint32_t pfn);
    void flush_bucket(const HugeBucket& b);
    void evict_oldest_bucket();
    void watch(); // the memory of the host

    abi::IoRing _ring; // of the thread that takes requests
    usr::Vec<uint32_t> _frames;
    std::unordered_map<uint32_t, HugeBucket> _buckets;
    uint32_t _bucket_seq = 0;
    hw::VirtioBalloonConfig _config{};
    Thread _watcher;
    uint32_t _ending = 0;
};

} // namespace vrtl
