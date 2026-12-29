// Microkernel: random numbers from the timing of interrupts and the CPU's generator
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "crypto/blake2s.h"
#include "crypto/chacha20.h"
#include "internal.h"

namespace kern_int {
namespace {

constexpr uint32_t kSeedEvents = 4 * 256; // with a quarter of a bit each: before /dev/random answers, and for each new seed
constexpr size_t kEvents = 16;      // go into the pool together

kern::SpinLock g_random_lock;
uint8_t g_random_key[crypto::kChaChaKey];
uint8_t g_pool[crypto::kBlake2sHash];
uint64_t g_events[kEvents];
size_t g_event_count = 0;
uint32_t g_pool_events = 0, g_random_reads = 0;
uint64_t g_event_at[3]; // time of the last event and its first two differences
uint64_t g_event_tick = 0;
bool g_random_begun = false, g_random_seeded = false;

uint64_t distance(uint64_t a, uint64_t b) { return a > b ? a - b : b - a; }

// The new key depends on the old one, so that a weak seed never makes it worse.
void mix_key(const void* data, size_t len) {
    crypto::Blake2s(sizeof(g_random_key), g_random_key, sizeof(g_random_key)).update(data, len).final(g_random_key);
}

bool mix_hardware() {
    uint64_t w[8];
    if (!g_hal->random) return false;
    for (uint64_t& x : w) if (!g_hal->random(&x)) return false;
    mix_key(w, sizeof(w));
    crypto::wipe(w, sizeof(w));
    return true;
}

void begin() {
    if (g_random_begun) return;
    g_random_begun = true;
    const uint64_t w[] = {g_hal->timer_now(), g_rtc_base_secs, g_context_switches, g_timer_ticks, g_ipc_replies};
    mix_key(w, sizeof(w)); // can be guessed: counts for nothing
    if (mix_hardware()) g_random_seeded = true;
}

}

// Called for every interrupt. One counts only if none of the first three differences of the times is predictable.
void random_event(uint32_t source) {
    if (g_random_seeded && g_event_tick == g_timer_ticks) return; // enough for later seeds
    if (!g_random_lock.try_lock()) return;
    g_event_tick = g_timer_ticks;
    const uint64_t now = g_hal->timer_now();
    const uint64_t d1 = distance(now, g_event_at[0]), d2 = distance(d1, g_event_at[1]), d3 = distance(d2, g_event_at[2]);
    g_event_at[0] = now, g_event_at[1] = d1, g_event_at[2] = d2;
    if (d1 > 1 && d2 > 1 && d3 > 1 && g_pool_events < kSeedEvents) ++g_pool_events;
    g_events[g_event_count++] = now ^ static_cast<uint64_t>(source) << 40;
    if (g_event_count == kEvents) {
        crypto::Blake2s(sizeof(g_pool), g_pool, sizeof(g_pool)).update(g_events, sizeof(g_events)).final(g_pool);
        g_event_count = 0;
        if (g_pool_events == kSeedEvents) { // never earlier, or a reader of /dev/urandom could follow the pool bit by bit
            begin();
            mix_key(g_pool, sizeof(g_pool));
            (void)mix_hardware();
            g_pool_events = 0;
            __atomic_store_n(&g_random_seeded, true, __ATOMIC_RELEASE);
        }
    }
    g_random_lock.unlock();
}

bool random_seeded() { return __atomic_load_n(&g_random_seeded, __ATOMIC_ACQUIRE); }

bool random_ready() {
    if (random_seeded()) return true;
    kern::SpinLockGuard guard(g_random_lock);
    begin();
    return g_random_seeded;
}

void random_bytes(uint8_t* out, size_t n) {
    kern::SpinLockGuard guard(g_random_lock);
    begin();
    uint32_t s[16];
    uint8_t block[crypto::kChaChaBlock];
    crypto::chacha20_state(s, g_random_key);
    const uint64_t now = g_hal->timer_now();
    s[12] = 0, s[13] = ++g_random_reads, s[14] = static_cast<uint32_t>(now), s[15] = static_cast<uint32_t>(now >> 32);
    crypto::chacha20_block(s, block);
    __builtin_memcpy(g_random_key, block, sizeof(g_random_key)); // what was given out cannot be found again
    while (n) {
        ++s[12];
        crypto::chacha20_block(s, block);
        const size_t part = n < sizeof(block) ? n : sizeof(block);
        __builtin_memcpy(out, block, part);
        out += part, n -= part;
    }
    crypto::wipe(s, sizeof(s));
    crypto::wipe(block, sizeof(block));
}

} // namespace kern_int
