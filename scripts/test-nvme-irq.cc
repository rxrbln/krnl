// Fast NVMe completion batches must periodically consume their pending interrupt.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -O2 -Iinclude -Iuser -Iblk scripts/test-nvme-irq.cc -o build/test-nvme-irq && build/test-nvme-irq

#include "fake-kernel.h"
#include "drivers/nvme/driver.cc"

int main() {
    abi::IoRing ring{};
    usr::ring_init(ring);
    alignas(4096) uint32_t regs[2048]{};
    blk::NvmeSqe sq[blk::kQDepth]{};
    blk::NvmeCqe cq[blk::kQDepth]{};
    blk::NvmeDev d{};
    d.mmio = reinterpret_cast<uintptr_t>(regs);
    d.base.irq.id = 11;
    d.io.sq_va = reinterpret_cast<uintptr_t>(sq);
    d.io.cq_va = reinterpret_cast<uintptr_t>(cq);
    unsigned polls = 0, pending = 0, peak = 0;
    fake::handler = [&](const abi::Sqe& q, int32_t& result) {
        CHECK(static_cast<abi::OpCode>(q.opcode) == abi::OpCode::kIrqPoll && q.handle == 11);
        CHECK(d.io.pending == 0);
        ++polls;
        pending = 0;
        result = 1;
        return true;
    };
    // Pre-fill completions so the driver never sleeps in IrqWait.
    unsigned total = 0;
    for (unsigned batch = 1; batch <= blk::kMaxBatch; ++batch) {
        for (unsigned rep = 0; rep < 128; ++rep) {
            for (unsigned j = 0; j < batch; ++j) {
                const auto slot = blk::nvme_post(d.io, {});
                cq[slot].cid = sq[slot].cdw0 >> 16;
                cq[slot].status = 1u ^ ((total++ / blk::kQDepth) & 1u);
                if (++pending > peak) peak = pending;
            }
            CHECK(blk::nvme_execute_io(&d, ring));
        }
    }
    printf("%u completions, %u IRQ polls, longest streak %u\n", total, polls, peak);
    CHECK(polls == total / blk::kQDepth);
    CHECK(peak <= 2 * blk::kMaxBatch);
    return fake::result("nvme-irq");
}
