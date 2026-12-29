// vrtl: VirtIO-mem dynamic 2 MiB block memory hotplug/unplug device (VirtIO 1.2, device ID 24)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_mem.h"

#include "libc/stdio.h"
#include "libc/string.h"

namespace vrtl {

namespace {

constexpr uint64_t kBlockMask = kVirtioMemBlockSize - 1u;

uint64_t align_down_block(uint64_t v) { return v & ~kBlockMask; }

} // namespace

VirtioMem::VirtioMem(Vm& vm, uint64_t addr, uint64_t region_size, uint64_t requested_size, uint16_t node_id)
    : VirtioWorkers(vm, {hw::kVirtioPciVendor, static_cast<uint16_t>(hw::kVirtioPciModern + kVirtioIdMem), kVirtioIdMem, 0x05, 0x00, 1}, 0u, 1u, 1u) {
    usr::ring_init(_ring);
    _config.block_size = kVirtioMemBlockSize;
    _config.node_id = node_id;
    _config.addr = addr;
    _config.region_size = region_size;
    _config.usable_region_size = region_size;
    _config.plugged_size = 0;
    _config.requested_size = requested_size;
    _total_blocks = region_size / kVirtioMemBlockSize;
    _plugged.assign(static_cast<size_t>((_total_blocks + 63u) / 64u), 0ull);
}

VirtioMem::~VirtioMem() { stop(); }

VirtioMem* VirtioMem::open(Vm& vm, uint64_t addr, uint64_t region_size, uint64_t requested_size, uint16_t node_id) {
    if ((addr & kBlockMask) != 0u || region_size == 0u || (region_size & kBlockMask) != 0u || addr > ~uint64_t{0} - region_size) {
        fprintf(stderr, "vrtl: virtio-mem region must be 2 MiB aligned and non-empty\n");
        return nullptr;
    }
    uint64_t req = align_down_block(requested_size);
    if (req > region_size) req = region_size;

    VirtioMem* dev = new VirtioMem(vm, addr, region_size, req, node_id);
    if (uint8_t* const ram = vm.ram_at(addr, region_size)) {
        dev->_host_base = ram;
    } else {
        if (!vm.create_memory(region_size, dev->_mem) || !vm.show(addr, region_size, dev->_mem, 0u)) {
            fprintf(stderr, "vrtl: cannot back virtio-mem region of %llu MiB at 0x%llx\n",
                    static_cast<unsigned long long>(region_size >> 20), static_cast<unsigned long long>(addr));
            delete dev;
            return nullptr;
        }
        dev->_host_base = dev->_mem.host;
    }
    // Start fully unplugged: return all 2 MiB blocks to host via kAdvDontNeed.
    dev->give_back_blocks(0u, dev->_total_blocks);
    return dev;
}

bool VirtioMem::set_requested_size(uint64_t bytes) {
    uint64_t target = align_down_block(bytes);
    bool changed = false;
    {
        Guard guard(_cfg_mutex);
        if (target > _config.region_size) target = _config.region_size;
        if (target != _config.requested_size) {
            _config.requested_size = target;
            if (target > _config.usable_region_size) _config.usable_region_size = target;
            changed = true;
        }
    }
    if (changed) config_changed();
    return true;
}

uint64_t VirtioMem::plugged_size() const {
    Guard guard(_cfg_mutex);
    return _config.plugged_size;
}

uint64_t VirtioMem::requested_size() const {
    Guard guard(_cfg_mutex);
    return _config.requested_size;
}

uint64_t VirtioMem::usable_region_size() const {
    Guard guard(_cfg_mutex);
    return _config.usable_region_size;
}

void VirtioMem::give_back_blocks(uint64_t first_block, uint64_t count) {
    if (!_host_base || !count || first_block >= _total_blocks) return;
    if (count > _total_blocks - first_block) count = _total_blocks - first_block;
    const uint64_t offset = first_block * kVirtioMemBlockSize;
    const uint64_t bytes = count * kVirtioMemBlockSize;
    _vm.give_back(_ring, _host_base + static_cast<size_t>(offset), bytes);
}

bool VirtioMem::valid_range(uint64_t addr, uint16_t nb_blocks, uint64_t limit_size, uint64_t& first_block) const {
    if (nb_blocks == 0u || (addr & kBlockMask) != 0u) return false;
    if (addr < _config.addr) return false;
    const uint64_t rel = addr - _config.addr;
    const uint64_t bytes = uint64_t{nb_blocks} * kVirtioMemBlockSize;
    if (rel > limit_size || bytes > limit_size - rel) return false;
    first_block = rel / kVirtioMemBlockSize;
    return first_block + nb_blocks <= _total_blocks;
}

uint16_t VirtioMem::handle_plug(uint64_t addr, uint16_t nb_blocks) {
    Guard guard(_cfg_mutex);
    uint64_t first = 0;
    if (!valid_range(addr, nb_blocks, _config.usable_region_size, first)) return kVirtioMemRespError;
    const uint64_t add_bytes = uint64_t{nb_blocks} * kVirtioMemBlockSize;
    if (_config.plugged_size > _config.requested_size || add_bytes > _config.requested_size - _config.plugged_size)
        return kVirtioMemRespNack;
    for (uint16_t i = 0; i < nb_blocks; ++i) {
        if (block_plugged(first + i)) return kVirtioMemRespError;
    }
    for (uint16_t i = 0; i < nb_blocks; ++i) set_block(first + i, true);
    _config.plugged_size += add_bytes;
    return kVirtioMemRespAck;
}

uint16_t VirtioMem::handle_unplug(uint64_t addr, uint16_t nb_blocks) {
    uint64_t first = 0;
    {
        Guard guard(_cfg_mutex);
        if (!valid_range(addr, nb_blocks, _config.usable_region_size, first)) return kVirtioMemRespError;
        for (uint16_t i = 0; i < nb_blocks; ++i) {
            if (!block_plugged(first + i)) return kVirtioMemRespError;
        }
        for (uint16_t i = 0; i < nb_blocks; ++i) set_block(first + i, false);
        const uint64_t sub_bytes = uint64_t{nb_blocks} * kVirtioMemBlockSize;
        _config.plugged_size = _config.plugged_size >= sub_bytes ? _config.plugged_size - sub_bytes : 0u;
    }
    give_back_blocks(first, nb_blocks);
    return kVirtioMemRespAck;
}

uint16_t VirtioMem::handle_unplug_all() {
    {
        Guard guard(_cfg_mutex);
        for (uint64_t& w : _plugged) w = 0ull;
        _config.plugged_size = 0;
    }
    give_back_blocks(0u, _total_blocks);
    return kVirtioMemRespAck;
}

uint16_t VirtioMem::handle_state(uint64_t addr, uint16_t nb_blocks, uint16_t& out_state) {
    Guard guard(_cfg_mutex);
    uint64_t first = 0;
    if (!valid_range(addr, nb_blocks, _config.region_size, first)) return kVirtioMemRespError;
    uint32_t plugged_cnt = 0;
    for (uint16_t i = 0; i < nb_blocks; ++i) {
        if (block_plugged(first + i)) ++plugged_cnt;
    }
    if (plugged_cnt == 0u) out_state = kVirtioMemStateUnplugged;
    else if (plugged_cnt == nb_blocks) out_state = kVirtioMemStatePlugged;
    else out_state = kVirtioMemStateMixed;
    return kVirtioMemRespAck;
}

size_t VirtioMem::request(uint32_t queue, Chain& chain) {
    if (queue != 0u) return 0;
    VirtioMemReq req{};
    VirtioMemResp resp{};
    if (!chain.get(0, req)) {
        resp.type = kVirtioMemRespError;
        return chain.put(0, resp) ? sizeof(resp) : 0u;
    }
    switch (req.type) {
    case kVirtioMemReqPlug:
        resp.type = handle_plug(req.u.plug.addr, req.u.plug.nb_blocks);
        break;
    case kVirtioMemReqUnplug:
        resp.type = handle_unplug(req.u.unplug.addr, req.u.unplug.nb_blocks);
        break;
    case kVirtioMemReqUnplugAll:
        resp.type = handle_unplug_all();
        break;
    case kVirtioMemReqState: {
        uint16_t st = kVirtioMemStateUnplugged;
        resp.type = handle_state(req.u.state.addr, req.u.state.nb_blocks, st);
        resp.u.state.state = st;
        break;
    }
    default:
        resp.type = kVirtioMemRespError;
        break;
    }
    return chain.put(0, resp) ? sizeof(resp) : 0u;
}

void VirtioMem::reset() {
    VirtioWorkers::reset();
    (void)handle_unplug_all();
}

} // namespace vrtl
