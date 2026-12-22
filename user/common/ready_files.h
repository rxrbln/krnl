// Tells the kernel which events of a kServePoll server's files are true
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/ring_client.h"
#include "common/vec.h"

namespace usr {

inline uint32_t msg_endpoint(const abi::IpcMsg& m) { return m.reserved & 0xFFFFu; }
inline bool msg_nonblock(const abi::IpcMsg& m) { return (m.reserved & abi::kIpcFlagNonBlock) != 0; }

// The files somebody has polled. Servers update before they wait and before a reply that takes away an event.
class ReadyFiles {
    struct File {
        uint32_t endpoint, token, fid, told;
    };
    Vec<File> files_;

    static bool tell(abi::IoRing& ring, const File& f) {
        return ring_call(ring, make_sqe(abi::OpCode::kReady, f.endpoint, f.token, f.fid, f.told, 0)) != abi::kErrNoEnt;
    }

public:
    // Takes a kPoll message; `events` are true now.
    void add(abi::IoRing& ring, const abi::IpcMsg& m, uint32_t events) {
        File f{msg_endpoint(m), static_cast<uint32_t>(m.file_offset), m.fid, events};
        if (!files_.push(f)) f.told = abi::kPollIn | abi::kPollOut; // without memory for it nobody must wait
        (void)tell(ring, f);
    }
    void closed(const abi::IpcMsg& m) {
        for (size_t i = files_.size(); i > 0; --i)
            if (files_[i - 1u].endpoint == msg_endpoint(m) && files_[i - 1u].fid == m.fid &&
                files_[i - 1u].token == m.file_offset) drop(i - 1u);
    }
    // events(endpoint, fid) is asked for the files that `which(endpoint, fid)` selects.
    template <class Events, class Which> void update(abi::IoRing& ring, Events events, Which which) {
        for (size_t i = files_.size(); i > 0; --i) {
            File& f = files_[i - 1u];
            if (!which(f.endpoint, f.fid)) continue;
            const uint32_t now = events(f.endpoint, f.fid);
            if (now == f.told) continue;
            f.told = now;
            if (!tell(ring, f)) drop(i - 1u);
        }
    }
    template <class Events> void update(abi::IoRing& ring, Events events) {
        update(ring, events, [](uint32_t, uint32_t) { return true; });
    }
    bool waiting_for(uint32_t endpoint, uint32_t events) const {
        for (const File& f : files_) if (f.endpoint == endpoint && (f.told & events) == 0) return true;
        return false;
    }

private:
    void drop(size_t i) {
        files_[i] = files_.back();
        files_.pop();
    }
};

} // namespace usr
