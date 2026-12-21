// gpu-srv: limits the GPU time of the unfinished work of each client, so that nobody waits long for the whole GPU
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/drm.h"
#include "drivers/fb_drv.h"

namespace gpusrv {

// Commands that take about the same time in one program; kNone: gives the GPU no work
enum class WorkKind : uint8_t { kDraw, kClear, kCopy, kCompute, kUpload, kOld, kNone };

constexpr WorkKind work_kind(abi::GpuCmdOp op) {
    using Op = abi::GpuCmdOp;
    switch (op) {
    case Op::kNop: return WorkKind::kNone;
    case Op::kPipeDraw: case Op::kPipeDrawIndexed: return WorkKind::kDraw;
    case Op::kPipeClear: return WorkKind::kClear;
    case Op::kPipeCopyBuffer: case Op::kPipeBlit: case Op::kPipeBlitRegion: case Op::kPipeCopyTexBuffer: return WorkKind::kCopy;
    case Op::kPipeDispatch: case Op::kPipeDispatchIndirect: return WorkKind::kCompute;
    case Op::kBufWrite: case Op::kTexWrite: return WorkKind::kUpload;
    default: return op < Op::kPipeShaderCreate ? WorkKind::kOld : WorkKind::kNone;
    }
}

// Work is counted in commands and marked with fences. The time between the fences that pass gives the mean time of the
// kinds of commands of each client, and that the time its unfinished ones take. All times in ns.
class Pace {
    static constexpr size_t kKinds = static_cast<size_t>(WorkKind::kNone);
    struct Counts {
        uint32_t n[kKinds]{}, all = 0;
        void add(const Counts& o, uint32_t sign = 1) {
            for (size_t k = 0; k < kKinds; ++k) n[k] += sign * o.n[k];
            all += sign * o.all;
        }
    };

public:
    static constexpr uint64_t kLimit = 30'000'000; // unfinished work of all clients together; each gets an equal share
    static constexpr uint64_t kStall = 5'000'000'000; // without a fence that passes: the driver has to look
    static constexpr uint32_t kMost = 256; // commands before the next fence: costly ones after many cheap ones show soon

    struct Client {
        Counts queued, fresh; // unfinished commands before and after its last fence
        struct {
            double time = 0, count = 0; // of finished commands, older ones count less
            double start = 1;           // weight of the careful guess for the first ones: kLimit
        } kind[kKinds];
        double slower = 1; // than expected: its work that runs now
    };

    static bool works(const fb::FbDev* dev) { return dev->hw_fence && dev->hw_fence_passed && !dev->hw_lost; }

    // Some drivers can queue far more geometry than fits in their command
    // ring. Cap a client's estimated work without increasing its fair share.
    // Zero restores the normal limit. Outstanding marks remain valid.
    void client_limit(uint64_t ns) { ceiling_ = ns && ns < kLimit ? ns : kLimit; }

    // Whether c may give the GPU another command now: it has nothing unfinished or less than its share. Clock and fences
    // are only asked when that is in doubt or the work since the last fence is worth one.
    template <class Clock> bool next(fb::FbDev* dev, Client& c, WorkKind kind, Clock&& clock) {
        if (c.fresh.all >= kMost || expected(c, c.fresh) * 4 >= share(c) || !ready(c)) {
            const uint64_t now = clock();
            poll(dev, now), mark(dev, c, now);
            if (!ready(c)) return false;
        }
        return ++c.fresh.n[static_cast<size_t>(kind)], ++c.fresh.all, true;
    }
    bool ready(const Client& c) const {
        return !(c.queued.all + c.fresh.all) || (expected(c, c.queued) + expected(c, c.fresh)) * c.slower < share(c);
    }

    // Looks which fences passed
    void poll(fb::FbDev* dev, uint64_t now) {
        size_t n = first_;
        double sum = 0;
        for (; n < marks_.size() && dev->hw_fence_passed(dev, marks_[n].token); ++n) sum += measured(marks_[n]);
        if (n > first_) {
            const uint64_t begin = marks_[first_].when > finished_ ? marks_[first_].when : finished_;
            double t = static_cast<double>(now - begin);
            // The GPU ran dry at an unknown time since the last look
            if (n == marks_.size() && sum < t) t = sum > span(begin, polled_) ? sum : span(begin, polled_);
            for (; first_ < n; ++first_) finish(marks_[first_], t / sum);
            if (first_ * 2 >= marks_.size()) drop_finished();
            finished_ = now;
        }
        polled_ = now;
        if (first_ == marks_.size()) return;
        const Mark& m = marks_[first_];
        const uint64_t begin = m.when > finished_ ? m.when : finished_;
        // Waits for idle have a limit, after which the driver gives a GPU up that hangs
        if (dev->hw_wait_idle && span(begin > looked_ ? begin : looked_, now) > kStall) return looked_ = now, dev->hw_wait_idle(dev);
        if (!m.client) return;
        const double r = span(begin, now) / expected(*m.client, m.work);
        m.client->slower = r > 1 ? r : 1;
    }

    // The client is gone, its work is not
    void forget(const Client& c) {
        busy_ -= c.queued.all != 0;
        for (Mark& m : marks_)
            if (m.client == &c) m.client = nullptr;
    }
    // The GPU has nothing of before; every Client starts anew, too
    void reset() { marks_.clear(), first_ = 0, busy_ = 0; }

private:
    struct Mark {
        Client* client; // null: gone
        uint64_t token, when;
        Counts work;
    };

    // Time of a command as far as known. Those of 1 ms and more pass in a look of their own, so unknown ones are short here.
    static double measured(const Client& c, size_t k) { return c.kind[k].count > 0 ? c.kind[k].time / c.kind[k].count : 1000; }
    static double measured(const Mark& m) {
        double t = 1;
        for (size_t k = 0; k < kKinds; ++k) t += m.work.n[k] * (m.client ? measured(*m.client, k) : kLimit / 4.0);
        return t;
    }
    static double span(uint64_t from, uint64_t to) { return to > from ? static_cast<double>(to - from) : 0; }
    static double expected(const Client& c, const Counts& w) {
        double t = 0;
        for (size_t k = 0; k < kKinds; ++k)
            if (const auto& [time, count, start] = c.kind[k]; w.n[k]) t += w.n[k] * (time + start * kLimit) / (count + start);
        return t;
    }
    double share(const Client& c) const {
        const double fair = static_cast<double>(kLimit) / (busy_ + !c.queued.all);
        return fair < ceiling_ ? fair : ceiling_;
    }

    void mark(fb::FbDev* dev, Client& c, uint64_t now) {
        if (!c.fresh.all) return;
        const uint64_t token = dev->hw_fence(dev);
        if (token && marks_.push({&c, token, now, c.fresh})) busy_ += !c.queued.all, c.queued.add(c.fresh);
        c.fresh = {};
    }

    // It took `ratio` times what was expected
    void finish(const Mark& m, double ratio) {
        if (!m.client) return;
        Client& c = *m.client;
        c.queued.add(m.work, ~0u), busy_ -= !c.queued.all, c.slower = 1;
        for (size_t k = 0; k < kKinds; ++k) {
            auto& [time, count, start] = c.kind[k];
            time += m.work.n[k] * measured(c, k) * ratio, count += m.work.n[k];
            if (time > 4.0 * kLimit) time /= 2, count /= 2, start /= 2;
        }
    }

    void drop_finished() {
        for (size_t i = first_; i < marks_.size(); ++i) marks_[i - first_] = marks_[i];
        for (; first_; --first_) marks_.pop();
    }

    gpu::Vec<Mark> marks_; // in the order of submission, those before first_ passed
    size_t first_ = 0;
    uint64_t finished_ = 0, polled_ = 0; // when the last fence passed, as far as seen, and the last look
    uint64_t looked_ = 0; // when the driver last had to
    uint64_t ceiling_ = kLimit;
    uint32_t busy_ = 0; // clients with unfinished work
};

} // namespace gpusrv
