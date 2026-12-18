// RDNA MMIO polling
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-rdna/rdna_device.h"

namespace fb::rdna {

bool Device::wait(uint32_t dw, uint32_t mask, uint32_t value, uint32_t timeout_us) const {
    const auto match = [&]() { return (read(dw) & mask) == value; };
    if (match()) return true;
    const uint64_t start = usr::clock_us(*ring);
    if (start) {
        // Clock is live (may be a fast vDSO read); wait for the full timeout_us.
        const uint64_t max_iters = uint64_t{timeout_us} * 1024u + 1024u;
        for (uint64_t i = 0; i < max_iters; ++i) {
            for (unsigned n = 0; n < 16; ++n)
                if (match()) return true;
            if (usr::clock_us(*ring) - start >= timeout_us) break;
        }
        return match();
    }
    // Fallback when no clock is available.
    for (uint32_t i = 0; i < timeout_us; ++i) {
        for (unsigned n = 0; n < 16; ++n)
            if (match()) return true;
        spin_delay(128);
    }
    return match();
}

void Device::delay(uint32_t us) const {
    if (us >= 1000) usr::sleep_ms(*ring, us / 1000);
    us %= 1000;
    if (!us) return;
    const uint64_t start = usr::clock_us(*ring);
    if (start) {
        const uint64_t max_iters = uint64_t{us} * 1024u + 1024u;
        for (uint64_t i = 0; i < max_iters && usr::clock_us(*ring) - start < us; ++i)
            spin_delay(128);
        return;
    }
    for (uint32_t i = 0; i < us; ++i)
        spin_delay(128);
}

} // namespace fb::rdna
