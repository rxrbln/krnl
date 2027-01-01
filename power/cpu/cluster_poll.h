// Periodic load sampling for CPU clock servers
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "power/cpu/governor.h"
#include "common/ring_client.h"
#include "common/vec.h"

namespace power {

// One sample per logical CPU, shared by all clock domains. Use kHz so
// even a long idle interval fits the governor's speed-time arithmetic.
class ClusterPoll {
    usr::Vec<ClusterCpu> cpus_;
    usr::Vec<char> text_;
    int32_t fd_ = -1;
    uint64_t due_ = 0;

    void snapshot(abi::IoRing& ring) {
        if (fd_ < 0) fd_ = usr::p9_open(ring, "/proc/cpuidle", abi::kOpenRead);
        for (size_t size = text_.size() ? text_.size() : 1024; fd_ >= 0 && size <= 65536; size *= 2) {
            if (!text_.resize(size)) break;
            const int32_t n = usr::p9_read(ring, fd_, text_.data(), static_cast<uint32_t>(size));
            if (n == static_cast<int32_t>(size)) continue;
            if (n > 0 && text_[n - 1] == '\n') return sample(text_.data(), text_.data() + n);
            break;
        }
        cpus_.clear();
    }

public:
    void sample(const char* first, const char* last) {
        uint64_t seen = 0;
        each_cpu_time(first, last, [&](uint32_t id, uint64_t busy, uint64_t idle, uint64_t brief) {
            if (id >= 64 || brief > idle || (id >= cpus_.size() && !cpus_.resize(id + 1))) return;
            seen |= uint64_t{1} << id;
            cpus_[id].sample(busy, idle, brief);
        });
        for (size_t i = 0; i < cpus_.size(); ++i)
            if (!(seen & (uint64_t{1} << i))) cpus_[i] = {};
    }

    bool demand(uint64_t members, uint32_t current, uint32_t highest, uint32_t& want) {
        const auto result = cluster_demand(cpus_.data(), cpus_.size(), members, current, highest);
        want = result.speed;
        return result.valid;
    }

    // An absolute deadline keeps reads of the status file from delaying
    // the next decision. A fully manual server needs no timer.
    template <class Tick>
    abi::Sqe receive(abi::IoRing& ring, abi::IpcMsg& msg, bool active, Tick tick) {
        auto q = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 22);
        if (active) {
            const uint64_t now = usr::clock_us(ring);
            if (now >= due_) {
                due_ = now + kClusterIntervalUs;
                snapshot(ring);
                tick(*this);
            }
            q.op_flags = abi::kIpcRecvTimeout;
            q.aux[1] = (due_ - now + 999) / 1000;
        } else {
            due_ = 0;
            cpus_.clear();
        }
        return q;
    }
};

} // namespace power
