// Host test of the virtio-blk queue: late and missing completions, the wrap of the index, and the reset after the time limit
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -O2 -Iinclude -Iuser -Iblk scripts/test-virtio-blk.cc -o build/test-virtio-blk && build/test-virtio-blk

#include "fake-kernel.h"

#include "drivers/virtio-blk/driver.cc"

namespace {
alignas(4096) uint8_t dma[4096];
uint32_t regs[128];
blk::VirtioBlkDev dev;
uint64_t done_at[2]; // when the next requests complete, 0 = never

volatile uint16_t& used_idx() {
    return *reinterpret_cast<volatile uint16_t*>(dma + dev.used_off + 2);
}

void step() {
    for (int i = 0; i < 2; ++i) {
        if (!done_at[i] || fake::now_us < done_at[i]) continue;
        done_at[i] = 0;
        dma[dev.buf_off + 0x300 + i] = 0;
        used_idx() = static_cast<uint16_t>(used_idx() + 1u);
        fake::irq_pending = true;
    }
}
} // namespace

int main() {
    abi::IoRing ring{};
    usr::ring_init(ring);
    fake::device = step;
    dev.ready = true;
    dev.base.irq.id = 11;
    dev.io.base = reinterpret_cast<uintptr_t>(regs);
    dev.dma_va = dev.dma_pa = reinterpret_cast<uintptr_t>(dma);
    dev.avail_idx = 0xfffe;
    used_idx() = dev.avail_idx;
    const blk::DirectReq batch[] = {{false, 1, 4096, 512, 0}, {true, 2, 8192, 512, 1}};

    // The second completion wraps the index and comes later than a count of looks would allow.
    done_at[0] = fake::now_us + 300, done_at[1] = fake::now_us + 12000000;
    CHECK(blk::vblk_io_direct_batch(&dev.base, ring, batch, 2));
    CHECK(dev.avail_idx == 0 && dev.base.irq.wakeups == 2 && fake::working >= 12);

    // Another device on the line that interrupts all the time must not use up the wait.
    fake::device = [] { step(); fake::irq_pending = true; };
    done_at[0] = fake::now_us + 12000000;
    CHECK(blk::vblk_io_direct_batch(&dev.base, ring, batch, 1));
    fake::device = step;

    // The time limit resets the device, which drops the live chain, and sets the queue up again.
    regs[usr::kVirtioMmioQueueNumMax / 4] = 8;
    const uint64_t t = fake::now_us;
    CHECK(!blk::vblk_io_direct_batch(&dev.base, ring, batch, 1));
    CHECK(fake::now_us - t >= blk::kIoTimeoutMs * 1000ull);
    CHECK(dev.ready && dev.avail_idx == 0 && used_idx() == 0);
    CHECK(regs[usr::kVirtioMmioStatus / 4] == (1u | 2u | 8u | 4u));

    done_at[0] = fake::now_us + 300;
    CHECK(blk::vblk_io_direct_batch(&dev.base, ring, batch, 1));
    CHECK(dev.avail_idx == 1);
    return fake::result("virtio-blk");
}
