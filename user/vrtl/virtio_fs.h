// vrtl: directories of the host by FUSE messages (virtio-fs)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/fuse.h"
#include "share.h"
#include "virtio_workers.h"

#include <memory>
#include <vector>

namespace vrtl {

class VirtioFs : public VirtioWorkers {
public:
    static constexpr uint32_t kMaxQueues = 8;

    // Prints why it cannot share the directory.
    static VirtioFs* open(Vm& vm, const ShareSpec& spec, uint32_t queues = 1);
    ~VirtioFs() override;

private:
    static constexpr uint32_t kPage = 4096, kMaxPages = 128; // of a read or write
    static constexpr uint64_t kDaxBytes = 64ull << 20;       // 64 MiB read-only DAX SHM window (BAR 4)
    static constexpr size_t kMaxFiles = 2048, kFdCacheSize = 128, kFdMaskWords = (kFdCacheSize + 63u) / 64u, kMaxTotalDirEntries = 131072u;

    struct CachedFd {
        Share::Id id = 0;
        ShareFilePtr file;
        int16_t prev = -1, next = -1;
    };

    VirtioFs(Vm& vm, Share* share, const ShareSpec& spec, uint32_t queues);

    const uint8_t* config(size_t& size) const override {
        size = sizeof(_config);
        return reinterpret_cast<const uint8_t*>(&_config);
    }
    size_t request(uint32_t queue, Chain& chain) override;
    void reset() override;
    void bar_mapped(uint64_t mem_base, uint32_t port_base, uint64_t shm_base) override;

    // Writes the answer behind the header and adds up its size; returns 0 or an errno.
    int carry_out(const abi::FuseInHeader& h, Chain& chain, size_t& written);
    int change(const abi::FuseInHeader& h, const Chain& chain, abi::FuseAttrOut& out);
    int read_directory(uint64_t node, const abi::FuseReadIn& in, bool plus, Chain& chain, size_t& written);
    int setup_mapping(const abi::FuseInHeader& h, const Chain& chain);
    int remove_mapping(const Chain& chain);
    void clear_dax();
    void forget(const abi::FuseInHeader& h, const Chain& chain);

    abi::FuseEntryOut entry_of(Share::Id id, const struct stat& st) const;
    ShareFilePtr file(uint64_t handle);
    ShareFilePtr open_cached(Share::Id id, int& error);
    void evict_cache(Share::Id id);
    int16_t alloc_cache_slot();
    void unlink_cache(int16_t idx);
    void push_front_cache(int16_t idx);
    uint64_t add(ShareFilePtr file, int& error);
    void release(uint64_t handle);

    std::unique_ptr<Share> _share;
    const uint64_t _valid; // seconds for which the guest keeps names and attributes
    const uint32_t _open_flags;
    bool _no_open = false; // the guest reads files without handles
    hw::VirtioFsConfig _config{};
    Mutex _mutex;
    std::unordered_map<uint64_t, ShareFilePtr> _files;
    size_t _dir_entries = 0;
    CachedFd _fd_cache[kFdCacheSize]{};
    std::unordered_map<Share::Id, int16_t> _fd_cache_map;
    uint64_t _fd_used_mask[kFdMaskWords]{};
    int16_t _fd_head = -1, _fd_tail = -1;
    uint64_t _next = 1, _cache_gen = 0;
    Mutex _dax_mutex;
    abi::IoRing _dax_ring{};
    Vm::Memory _dax_mem{};
    uint64_t _dax_mapped_gpa = 0;
    bool _dax_ring_ready = false, _dax_has_maps = false;
};

} // namespace vrtl
