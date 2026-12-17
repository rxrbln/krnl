// gpu-srv: which client has work in which GPU request, and who lost some in a reset
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/fb_drv.h"

namespace gpusrv {

inline constexpr uint32_t kMaxGuilty = 3; // resets of a process before its commands are refused

// Resets that took work of one client, see abi::DrmResetStatus
struct Losses {
    uint32_t guilty = 0, innocent = 0, unknown = 0;
    bool down = false;
    uint32_t total() const { return guilty + innocent + unknown; }
    bool since(uint32_t before) const { return down || total() != before; } // anything lost after total() was before
    bool refused() const { return guilty >= kMaxGuilty; }
};

// The guilty resets of processes that closed the device and may open it again
class Offenders {
public:
    // lives(pid): whether there is still such a process
    template <class Lives> void keep(uint32_t pid, uint32_t guilty, Lives&& lives) {
        size_t k = 0;
        for (const Entry& e : list_)
            if (e.pid != pid && lives(e.pid)) list_[k++] = e;
        while (list_.size() > k) list_.pop();
        if (guilty) (void)list_.push({pid, guilty});
    }
    uint32_t guilty(uint32_t pid) const {
        for (const Entry& e : list_)
            if (e.pid == pid) return e.guilty;
        return 0;
    }
    size_t size() const { return list_.size(); }

private:
    struct Entry {
        uint32_t pid, guilty;
    };
    gpu::Vec<Entry> list_;
};

class WorkLog {
public:
    // Work added to dev belongs to c until leave()
    void enter(fb::FbDev* dev, Losses& c) {
        bool known = false;
        for (const Losses* k : clients_) known |= k == &c;
        if (!known) (void)clients_.push(&c);
        c.down = down_, cur_ = &c;
        marks_.clear();
        fb::GpuWork w;
        for (uint32_t n = 0; dev->hw_work && dev->hw_work(dev, n, w); ++n) (void)marks_.push(w);
    }

    void leave(fb::FbDev* dev) {
        fb::GpuWork w;
        for (uint32_t n = 0; n < marks_.size() && dev->hw_work(dev, n, w); ++n) {
            if (w.count != marks_[n].count) add({n, marks_[n].next, w.last, cur_});
            drop(n, w.done);
        }
        marks_.clear(), cur_ = nullptr;
    }

    // The client is gone; what it left in the queue still counts as somebody's
    void forget(const Losses& c) {
        for (Run& r : runs_)
            if (r.client == &c) r.client = nullptr;
        for (size_t i = 0; i < clients_.size(); ++i)
            if (clients_[i] == &c) clients_[i] = clients_.back(), clients_.pop();
    }

    // FbDev::gpu_reset
    void reset(fb::FbDev* dev, const fb::GpuReset& r) {
        down_ |= !r.ok;
        if (fb::GpuWork w; r.named && r.engine < marks_.size() && dev->hw_work(dev, r.engine, w)) {
            fb::GpuWork& m = marks_[r.engine];
            if (w.count != m.count) add({r.engine, m.next, r.last, cur_});
            m = w, m.next = r.last + 1;
        }
        uint32_t sharers = r.named && has(nullptr, r, r.hung);
        for (const Losses* c : clients_) sharers += r.named && has(c, r, r.hung);
        for (Losses* c : clients_) {
            c->down = down_;
            if (!r.named) ++c->unknown;
            else if (has(c, r, r.hung)) ++(sharers == 1 ? c->guilty : c->unknown);
            else if (has(c, r, r.last)) ++c->innocent;
            else if (!r.ok) ++(sharers == 1 ? c->innocent : c->unknown); // nobody can go on
        }
        if (r.named) drop(r.engine, r.last);
    }

    size_t size() const { return runs_.size(); }

private:
    struct Run { // consecutive requests with work of one client, null: of one that is gone
        uint32_t engine, first, last;
        Losses* client;
    };

    static bool before(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) < 0; }

    // Whether c has work in the lost requests up to `to`
    bool has(const Losses* c, const fb::GpuReset& r, uint32_t to) const {
        for (const Run& x : runs_)
            if (x.client == c && x.engine == r.engine && !before(x.last, r.hung) && !before(to, x.first)) return true;
        return false;
    }

    void add(const Run& n) {
        for (size_t i = runs_.size(); i-- > 0;) {
            Run& r = runs_[i];
            if (r.engine != n.engine) continue;
            if (r.client != n.client || before(r.last + 1, n.first)) break;
            if (before(r.last, n.last)) r.last = n.last;
            return;
        }
        (void)runs_.push(n);
    }

    void drop(uint32_t engine, uint32_t done) {
        size_t k = 0;
        for (const Run& r : runs_)
            if (r.engine != engine || before(done, r.last)) runs_[k++] = r;
        while (runs_.size() > k) runs_.pop();
    }

    gpu::Vec<Run> runs_; // in the order of submission, unfinished
    gpu::Vec<Losses*> clients_;
    gpu::Vec<fb::GpuWork> marks_; // per engine, at enter()
    Losses* cur_ = nullptr;
    bool down_ = false;
};

} // namespace gpusrv
