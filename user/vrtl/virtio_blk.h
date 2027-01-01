// vrtl: the VirtIO disk, on an image or block device
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "virtio_workers.h"

namespace vrtl {

class VirtioBlk : public VirtioWorkers {
public:
    static constexpr uint32_t kMaxQueues = 64;

    VirtioBlk(Vm& vm, int fd, uint64_t bytes, bool read_only, bool discards, uint32_t queues, bool device = false);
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
    uint8_t transfer(Chain& chain, bool in, uint64_t sector, size_t from, size_t n);

#if !defined(__linux__)
    struct alignas(64) IoSlot {
        abi::IoRing ring{};
        uint32_t shm_id = 0;
        uint8_t* shm_buf = nullptr;
        uint32_t shm_bytes = 0;
        uint32_t busy = 0;
    };
    static constexpr uint32_t kIoSlots = 8;

    IoSlot* acquire_slot();
    void release_slot(IoSlot* slot);
    bool io_shm_batch(IoSlot& slot, bool in, uint64_t file_off, uint32_t total_len);
#endif

    int _fd;
    bool _read_only;
    bool _discards;
    bool _device;
#if !defined(__linux__)
    bool _service_fd = false;
    IoSlot _slots[kIoSlots]{};
#endif
    hw::VirtioBlkConfig _config{};
};

} // namespace vrtl
