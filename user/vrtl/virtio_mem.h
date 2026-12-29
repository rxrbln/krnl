// vrtl: VirtIO-mem dynamic 2 MiB block memory hotplug/unplug device (VirtIO 1.2, device ID 24)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "virtio_workers.h"

#include <vector>

namespace vrtl {

inline constexpr uint16_t kVirtioIdMem = 24;
inline constexpr uint64_t kVirtioMemBlockSize = 2ull << 20; // 2 MiB huge-page aligned blocks

// VirtIO-mem request/response/state wire protocol (VirtIO 1.2 Section 5.13)
inline constexpr uint16_t kVirtioMemReqPlug      = 0;
inline constexpr uint16_t kVirtioMemReqUnplug    = 1;
inline constexpr uint16_t kVirtioMemReqUnplugAll = 2;
inline constexpr uint16_t kVirtioMemReqState     = 3;

inline constexpr uint16_t kVirtioMemRespAck      = 0;
inline constexpr uint16_t kVirtioMemRespNack     = 1;
inline constexpr uint16_t kVirtioMemRespBusy     = 2;
inline constexpr uint16_t kVirtioMemRespError    = 3;

inline constexpr uint16_t kVirtioMemStatePlugged   = 0;
inline constexpr uint16_t kVirtioMemStateUnplugged = 1;
inline constexpr uint16_t kVirtioMemStateMixed     = 2;

struct [[gnu::packed]] VirtioMemConfig {
    uint64_t block_size;
    uint16_t node_id;
    uint8_t  padding[6];
    uint64_t addr;
    uint64_t region_size;
    uint64_t usable_region_size;
    uint64_t plugged_size;
    uint64_t requested_size;
};
static_assert(sizeof(VirtioMemConfig) == 56);

struct [[gnu::packed]] VirtioMemReq {
    uint16_t type;
    uint16_t padding[3];
    union {
        struct [[gnu::packed]] {
            uint64_t addr;
            uint16_t nb_blocks;
            uint16_t padding[3];
        } plug;
        struct [[gnu::packed]] {
            uint64_t addr;
            uint16_t nb_blocks;
            uint16_t padding[3];
        } unplug;
        struct [[gnu::packed]] {
            uint64_t addr;
            uint16_t nb_blocks;
            uint16_t padding[3];
        } state;
    } u;
};
static_assert(sizeof(VirtioMemReq) == 24);

struct [[gnu::packed]] VirtioMemResp {
    uint16_t type;
    uint16_t padding[3];
    union {
        struct [[gnu::packed]] {
            uint16_t state;
        } state;
    } u;
};
static_assert(sizeof(VirtioMemResp) == 10);

// Exposes a 2 MiB-block-granular memory region that guests can dynamically plug and unplug.
// Unplugged blocks are returned to the host via kAdvDontNeed without shattering 2 MiB PDEs.
class VirtioMem : public VirtioWorkers {
public:
    ~VirtioMem() override;

    // Creates a virtio-mem device at guest physical `addr` of `region_size` bytes (both 2 MiB-aligned).
    // If `[addr, addr + region_size)` is not already in guest RAM, allocates lazy SHM and maps it via Vm::show().
    static VirtioMem* open(Vm& vm, uint64_t addr, uint64_t region_size, uint64_t requested_size = 0, uint16_t node_id = 0);

    // Dynamically updates the requested plugged size (rounded down to 2 MiB blocks) and notifies the guest.
    bool set_requested_size(uint64_t bytes);
    uint64_t plugged_size() const;
    uint64_t requested_size() const;
    uint64_t usable_region_size() const;
    uint64_t region_addr() const { return _config.addr; }
    uint64_t region_size() const { return _config.region_size; }
    uint64_t block_size() const { return _config.block_size; }

private:
    VirtioMem(Vm& vm, uint64_t addr, uint64_t region_size, uint64_t requested_size, uint16_t node_id);

    size_t request(uint32_t queue, Chain& chain) override;
    void reset() override;
    const uint8_t* config(size_t& size) const override { return size = sizeof(_config), reinterpret_cast<const uint8_t*>(&_config); }

    bool block_plugged(uint64_t idx) const { return (_plugged[idx >> 6] >> (idx & 63u)) & 1ull; }
    void set_block(uint64_t idx, bool on) {
        if (on) _plugged[idx >> 6] |= uint64_t{1} << (idx & 63u);
        else _plugged[idx >> 6] &= ~(uint64_t{1} << (idx & 63u));
    }
    bool valid_range(uint64_t addr, uint16_t nb_blocks, uint64_t limit_size, uint64_t& first_block) const;
    void give_back_blocks(uint64_t first_block, uint64_t count);

    uint16_t handle_plug(uint64_t addr, uint16_t nb_blocks);
    uint16_t handle_unplug(uint64_t addr, uint16_t nb_blocks);
    uint16_t handle_unplug_all();
    uint16_t handle_state(uint64_t addr, uint16_t nb_blocks, uint16_t& out_state);

    abi::IoRing _ring{};
    Vm::Memory _mem{};
    uint8_t* _host_base = nullptr;
    VirtioMemConfig _config{};
    mutable Mutex _cfg_mutex;
    std::vector<uint64_t> _plugged;
    uint64_t _total_blocks = 0;
};

} // namespace vrtl
