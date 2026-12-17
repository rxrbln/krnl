// Intel GPU drivers: an engine that makes no progress counts as locked up
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/fb_drv.h"

#include <stddef.h>
#include <stdint.h>

namespace fb::intel {

inline constexpr uint32_t kHangUs = 2000000;         // without any progress, unless the driver sets another limit
inline constexpr uint32_t kHangLookUs = kHangUs / 8; // a blocking wait looks this often
inline constexpr uint32_t kRequestUs = 10000000;     // for one request, with progress

// Looks at an engine with unfinished work, when somebody asks for a fence and from hw_rest() of the driver.
// Device: rd() and sys. base: registers of the engine. fence: the newest one reached, want: the one the caller waits for.
class HangWatch {
public:
    explicit constexpr HangWatch(uint32_t limit_us = kHangUs) : limit_(limit_us) {}

    // While the caller blocks, every kHangLookUs; true when nothing moved for the limit, or the request behind fence takes too long.
    // Sleeps end early, so the clock counts.
    template <class Device> bool look(const Device& d, uint32_t base, bool render, uint32_t fence, uint32_t want) {
        const uint64_t now = d.sys.now_us(), gone = now ? now - last_ : kHangLookUs;
        last_ = now;
        return step(d, base, render, fence, want, gone);
    }

    // The same for a client that polls at its own pace; reading the clock takes longer than a poll
    template <class Device> bool poll(const Device& d, uint32_t base, bool render, uint32_t fence, uint32_t want) {
        if (skip_) return --skip_, false;
        const uint64_t now = d.sys.now_us(), gone = now - last_;
        if (armed_ && gone < kHangUs / 64) return skip_ = fast_ = fast_ < 15 ? fast_ * 2 + 1 : 15, false;
        last_ = now, fast_ = 0;
        return step(d, base, render, fence, want, gone);
    }

    void restart() { armed_ = false; }
    bool overtime() const { return ran_ >= kRequestUs; }

private:
    template <class Device> bool step(const Device& d, uint32_t base, bool render, uint32_t fence, uint32_t want, uint64_t gone) {
        // reached since the caller looked: the time until the next request does not count
        if (static_cast<int32_t>(fence - want) >= 0) return armed_ = false;
        uint32_t at[kPlaces] = {fence, d.rd(base + kActhd)};
        for (size_t i = 2; render && i < kPlaces; ++i) at[i] = d.rd(kCounter[i - 2]);
        const uint32_t units = d.rd(base + kInstdone);
        ran_ = armed_ && fence == at_[0] ? ran_ + gone : 0; // the request behind the fence is the same since the last look
        if (!armed_ || __builtin_memcmp(at, at_, sizeof(at))) {
            __builtin_memcpy(at_, at, sizeof(at));
            units_ = units, still_ = 0;
            return armed_ = true, overtime();
        }
        // Units that go back and forth are no progress, one that gets done for the first time is.
        // A long pause of the caller says little about the engine.
        still_ = units & ~units_ ? 0 : still_ + (gone < kHangLookUs ? static_cast<uint32_t>(gone) : kHangLookUs);
        units_ |= units;
        return still_ >= limit_ || overtime();
    }

    static constexpr uint32_t kInstdone = 0x6c, kActhd = 0x74;
    // They move while one long draw or dispatch runs: primitives, invocations of VS, GS, clipper and PS, GPGPU threads
    static constexpr uint32_t kCounter[] = {0x2318, 0x2320, 0x2328, 0x2338, 0x2348, 0x2290};
    static constexpr size_t kPlaces = 2 + sizeof(kCounter) / sizeof(*kCounter);
    uint32_t limit_;
    uint64_t last_ = 0, ran_ = 0;
    uint32_t at_[kPlaces] = {}, units_ = 0, still_ = 0;
    uint32_t skip_ = 0, fast_ = 0; // polls without a look at the clock, more of them while polls follow quickly
    bool armed_ = false;
};

// The request every reset of an engine found unfinished. They only grow, so the first reset after some work began
// tells whether it was lost.
class ResetLog {
public:
    uint32_t count() const { return count_; }
    void add(uint32_t hung) {
        if (hung_.size() == count_++) (void)hung_.push(hung);
    }
    // Of work that began after `since` resets and ends with request seqno; without memory for the log all counts as lost
    bool lost(uint32_t since, uint32_t seqno) const {
        return since < count_ && (since >= hung_.size() || static_cast<int32_t>(seqno - hung_[since]) >= 0);
    }

private:
    gpu::Vec<uint32_t> hung_;
    uint32_t count_ = 0;
};

} // namespace fb::intel
