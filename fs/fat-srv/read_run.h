// Consecutive data clusters in a FAT or exFAT chain
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fat {

// Start within a cluster and leave it on the last cluster touched, even
// when the request ends exactly at a boundary. The caller advances then.
template<class Next>
uint32_t read_run(uint32_t& cluster, uint32_t offset, uint32_t bytes, uint32_t limit, Next next) {
    uint32_t n = bytes - offset;
    while (n < limit && next(cluster) == cluster + 1) {
        ++cluster;
        if (limit - n <= bytes) return limit;
        n += bytes;
    }
    return n < limit ? n : limit;
}

} // namespace fat
