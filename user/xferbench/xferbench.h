// Transfer benchmark: what its OpenGL and Vulkan parts share
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "libc/string.h"

namespace xfer {

struct Options {
    uint32_t min_ms = 300; // measured time of a line
    uint64_t min_size = 4096, max_size = 64u << 20;
    uint32_t step = 4; // from one size to the next
    const char* only = nullptr;
};
extern Options g_opt;

// Contents of transfer k: the pattern from another place each time. Its 32-bit words are all different.
constexpr uint32_t kSeeds = 1021, kSeedStep = 64, kMix = 2654435761u;
extern uint8_t* g_pattern;
inline uint32_t seed(uint32_t k) { return k % kSeeds * kSeedStep; }
inline const uint8_t* source(uint32_t k) { return g_pattern + seed(k); }

constexpr uint64_t kMinSize = 4096;
// Transfers between two checks, each with an object or a place of its own
inline uint32_t batch_of(uint64_t size, uint32_t most = 256) {
    const uint64_t n = (uint64_t{16} << 20) / size;
    return n < 1 ? 1 : n > most ? most : static_cast<uint32_t>(n);
}

struct Transfer {
    uint32_t batch = 1;
    virtual bool prepare(uint32_t) { return true; } // before transfers k to k + batch - 1
    virtual bool run(uint32_t k) = 0;               // one transfer and the wait for it; false: refused, see why()
    virtual bool check(uint32_t k) = 0;             // data of transfers k to k + batch - 1
protected:
    ~Transfer() = default;
};

[[gnu::format(printf, 1, 2)]] bool why(const char* format, ...); // returns false
extern char g_why[96];
void measure(const char* path, uint64_t size, uint64_t bytes, Transfer& t);
void refused(const char* path, uint64_t size);

// f(size) for the sizes of a path, unless the command line leaves it out
template <class F> void sizes(const char* path, const F& f) {
    if (g_opt.only && !strstr(path, g_opt.only)) return;
    for (uint64_t n = g_opt.min_size; n <= g_opt.max_size; n *= g_opt.step) f(n);
}

void run_gl();
void run_vk();

} // namespace xfer
