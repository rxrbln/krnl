// Per-job memory of the Broadcom render engines: control lists, records and uniforms, returned once the job passed
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "core/vec.h"

namespace fb::bcm {

// bo_alloc(Device&, bytes, Bo&), bo_free(Device&, Bo&) and passed(const Queue&, seq) are those of the driver
template <class Device, class Bo, class Queue, uint32_t kChunkBytes> class Arena {
public:
    static constexpr uint32_t kChunk = kChunkBytes;
    // Zeroed is not promised: callers write what they use
    bool alloc(Device& d, uint32_t bytes, uint32_t align, uint8_t*& cpu, uint32_t& gpu) {
        if (!bytes || !align || (align & (align - 1)) || align > 4096u) return false;
        if (!live_.empty()) {
            const Bo& b = live_.back();
            const uint32_t at = (used_ + align - 1) & ~(align - 1);
            if (at <= b.bytes && b.bytes - at >= bytes) {
                cpu = b.cpu + at, gpu = b.gpu + at, used_ = at + bytes;
                return true;
            }
        }
        Bo bo;
        if (bytes <= kChunk && !spare_.empty()) {
            bo = spare_.back();
            spare_.resize(spare_.size() - 1);
        } else if (!bo_alloc(d, bytes > kChunk ? bytes : kChunk, bo)) {
            return false;
        }
        if (!live_.push(bo)) return bo_free(d, bo), false;
        cpu = bo.cpu, gpu = bo.gpu, used_ = bytes;
        return true;
    }
    // What is in use belongs to the job seq from now on
    void retire(uint64_t seq) {
        uint32_t kept = 0;
        for (uint32_t i = 0; i < live_.size(); ++i)
            if (!held_.push({live_[i], seq})) live_[kept++] = live_[i]; // a later job takes it over, which passes later
        live_.resize(kept);
        used_ = kept ? live_.back().bytes : 0;
    }
    // Chunks of passed jobs come back; keeps at most `keep` spare ones
    void reclaim(Device& d, const Queue& q, uint32_t keep = 8) {
        uint32_t n = 0;
        for (uint32_t i = 0; i < held_.size(); ++i) {
            if (!passed(q, held_[i].seq)) {
                held_[n++] = held_[i];
                continue;
            }
            Bo bo = held_[i].bo;
            if (bo.bytes != kChunk || spare_.size() >= keep || !spare_.push(bo)) bo_free(d, bo);
        }
        held_.resize(n);
        while (spare_.size() > keep) bo_free(d, spare_.back()), spare_.resize(spare_.size() - 1);
    }
    void release(Device& d) {
        for (uint32_t i = 0; i < live_.size(); ++i) bo_free(d, live_[i]);
        for (uint32_t i = 0; i < spare_.size(); ++i) bo_free(d, spare_[i]);
        for (uint32_t i = 0; i < held_.size(); ++i) bo_free(d, held_[i].bo);
        live_.clear(), spare_.clear(), held_.clear();
        used_ = 0;
    }
    // CPU view of a GPU address in a chunk not yet given back, nullptr if none
    const uint8_t* cpu_of(uint32_t gpu, uint32_t* avail) const {
        auto in = [&](const Bo& b) -> const uint8_t* {
            if (gpu < b.gpu || gpu - b.gpu >= b.bytes) return nullptr;
            *avail = static_cast<uint32_t>(b.bytes - (gpu - b.gpu));
            return b.cpu + (gpu - b.gpu);
        };
        for (uint32_t i = 0; i < live_.size(); ++i)
            if (const uint8_t* c = in(live_[i])) return c;
        for (uint32_t i = 0; i < held_.size(); ++i)
            if (const uint8_t* c = in(held_[i].bo)) return c;
        return nullptr;
    }

private:
    struct Held {
        Bo bo;
        uint64_t seq;
    };
    gpu::Vec<Bo> live_, spare_;
    gpu::Vec<Held> held_;
    uint32_t used_ = 0; // of live_.back()
};

// Buffers by GPU address with the work that uses them. Entry has bo, seq and in_batch.
template <class Entry> class BoList {
public:
    // The buffer with [gpu, gpu + bytes), nullptr if none
    Entry* find(uint32_t gpu, uint64_t bytes) {
        const uint32_t at = lower(gpu + 1);
        if (!at) return nullptr;
        Entry& b = v_[at - 1];
        return gpu - b.bo.gpu < b.bo.bytes && bytes <= b.bo.bytes - (gpu - b.bo.gpu) ? &b : nullptr;
    }
    bool add(const Entry& e) {
        const uint32_t at = lower(e.bo.gpu);
        if (!v_.push(e)) return false;
        for (uint32_t i = static_cast<uint32_t>(v_.size()) - 1; i > at; --i) v_[i] = v_[i - 1];
        v_[at] = e;
        return true;
    }
    // Takes the buffer that starts at gpu out of the list
    bool remove(uint32_t gpu, Entry& out) {
        const uint32_t at = lower(gpu);
        if (at >= v_.size() || v_[at].bo.gpu != gpu) return false;
        out = v_[at];
        for (uint32_t i = at; i + 1 < v_.size(); ++i) v_[i] = v_[i + 1];
        v_.pop();
        return true;
    }
    size_t size() const { return v_.size(); }
    Entry& operator[](size_t i) { return v_[i]; }

private:
    // Index of the first buffer at or above gpu
    uint32_t lower(uint32_t gpu) const {
        uint32_t lo = 0, hi = static_cast<uint32_t>(v_.size());
        while (lo < hi) {
            const uint32_t mid = (lo + hi) / 2;
            if (v_[mid].bo.gpu < gpu) lo = mid + 1;
            else hi = mid;
        }
        return lo;
    }
    gpu::Vec<Entry> v_; // sorted
};

} // namespace fb::bcm
