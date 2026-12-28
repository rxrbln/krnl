// vrtl: directories of the host by 9P2000.L
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "share.h"
#include "virtio_workers.h"

#include <memory>

namespace vrtl {

class Virtio9p : public VirtioWorkers {
public:
    // Prints why it cannot share the directory.
    static Virtio9p* open(Vm& vm, const ShareSpec& spec);
    ~Virtio9p() override { stop(); }

private:
    struct Fid {
        Share::Id id;
        uint32_t uid;
        ShareFilePtr file; // once it is open
    };
    struct HeldFid {
        Share* share = nullptr;
        Fid fid{};
        HeldFid() = default;
        ~HeldFid() {
            if (share && fid.id != Share::kRoot) share->forget(fid.id);
        }
        HeldFid(const HeldFid&) = delete;
        HeldFid& operator=(const HeldFid&) = delete;
    };
    class Reader;
    class Writer;

    Virtio9p(Vm& vm, Share* share, const std::string& tag);

    const uint8_t* config(size_t& size) const override {
        size = _config.size();
        return reinterpret_cast<const uint8_t*>(_config.data());
    }
    size_t request(uint32_t queue, Chain& chain) override;
    void reset() override;

    int carry_out(uint8_t type, Chain& chain, Reader& in, Writer& out);
    int walk(const Chain& chain, Reader& in, Writer& out);
    int read_directory(const Fid& fid, uint64_t from, uint32_t bytes, Writer& out);
    bool find(uint32_t number, HeldFid& out);
    int set(uint32_t number, const Fid& fid); // takes over the ID
    int replace(uint32_t number, const Fid& fid); // atomically replaces an existing fid
    int clunk(uint32_t number);
    void clear();

    std::unique_ptr<Share> _share;
    std::string _config; // 16 bits of its length and the tag
    uint32_t _message = kMaxMessage;
    Mutex _mutex;
    std::unordered_map<uint32_t, Fid> _fids;
    size_t _dir_entries = 0;

    static constexpr uint32_t kMaxMessage = 512 * 1024;
    static constexpr size_t kMaxFids = 1024, kMaxTotalDirEntries = 131072u;
};

} // namespace vrtl
