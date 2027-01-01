// Chooses the speed of a CPU from its load
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "power/cpu/governor.h"

namespace power {

void LoadMeter::sample(uint64_t busy_us, uint64_t idle_us) {
    busy_ = busy_us - busy_at_, total_ = busy_ + (idle_us - idle_at_);
    busy_at_ = busy_us, idle_at_ = idle_us;
}

bool LoadMeter::sample(uint64_t busy, uint64_t idle, uint64_t brief, uint8_t preference) {
    const uint64_t wait = waiting(brief, preference);
    busy += wait;
    idle = idle > wait ? idle - wait : 0;
    if (busy < busy_at_ || idle < idle_at_) *this = {};
    if (!baseline_) {
        busy_at_ = busy, idle_at_ = idle;
        busy_ = total_ = 0;
        baseline_ = true;
        return false;
    }
    sample(busy, idle);
    return total_ != 0;
}

void LoadMeter::judge(uint32_t speed, uint32_t highest, uint8_t preference) {
    constexpr uint32_t kSaturated = 95;
    if (!total_) return;
    const uint64_t need = load() >= kSaturated ? highest : busy_ * speed * 100 / (total_ * target_load(preference));
    const uint64_t drop = highest * total_ / fall_us(preference);
    const uint64_t held = need_ > drop ? need_ - drop : 0;
    const uint64_t now = need > held ? need : held;
    need_ = now < highest ? static_cast<uint32_t>(now) : highest;
}

ClusterDemand cluster_demand(ClusterCpu* cpus, size_t count, uint64_t members, uint32_t current, uint32_t highest) {
    ClusterDemand result;
    for (size_t i = 0; i < count && members; ++i, members >>= 1) {
        if (!(members & 1) || !cpus[i].ready) continue;
        auto& meter = cpus[i].meter;
        meter.judge(current, highest, kBalanced);
        if (meter.needed() > result.speed) result.speed = meter.needed();
        if (meter.load() > result.load) result.load = meter.load();
        result.valid = true;
    }
    return result;
}

} // namespace power
