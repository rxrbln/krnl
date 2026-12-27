// vrtl: the VirtIO disk, on an image or block device
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "virtio_workers.h"

namespace vrtl {

class VirtioBlk : public VirtioWorkers {
public:
    static constexpr uint32_t kMaxQueues = 64;

    VirtioBlk(Vm& vm, int fd, uint64_t bytes, bool read_only, bool discards, uint32_t queues);
    ~VirtioBlk() override;

    // Opens an image, or prints why it cannot.
    static VirtioBlk* open(Vm& vm, const char* path, bool read_only, uint32_t queues);

private:
    const uint8_t* config(size_t& size) const override {
        size = sizeof(_config);
        return reinterpret_cast<const uint8_t*>(&_config);
    }
    size_t request(uint32_t queue, Chain& chain) override;
    uint8_t carry_out(Chain& chain, size_t& written);
    bool holds(uint64_t sector, size_t bytes) const { return sector <= _config.capacity && bytes / hw::kVirtioBlkSector <= _config.capacity - sector; }
    uint8_t clear(const Chain& chain, bool discard); // or write zeroes
    uint8_t transfer(const Chain& chain, bool in, uint64_t sector, size_t from, size_t n);

    int _fd;
    bool _read_only;
    bool _discards;
    hw::VirtioBlkConfig _config{};
};

} // namespace vrtl
