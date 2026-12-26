// Per-device DMA memory of network drivers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nic.h"

namespace net {

struct NicDma {
    NicDma* next;
    uintptr_t va;
    uint64_t pa;
    uint32_t len;
};

namespace {

NicDma* g_free_dma = nullptr; // memory of released devices: the kernel takes DMA memory back only at exit

}

uintptr_t nic_dma_alloc(NicDev* nic, abi::IoRing& ring, uint32_t len, uint64_t* pa, uint64_t limit, bool wc) {
    if (!wc) {
        for (NicDma** p = &g_free_dma; *p; p = &(*p)->next) {
            NicDma* b = *p;
            if (b->len < len || b->len > 2u * len + 4096u || (limit && b->pa + b->len > limit)) continue;
            *p = b->next;
            b->next = nic->dma;
            nic->dma = b;
            __builtin_memset(reinterpret_cast<void*>(b->va), 0, b->len);
            *pa = b->pa;
            return b->va;
        }
    }
    auto* b = static_cast<NicDma*>(usr::malloc(sizeof(NicDma)));
    if (!b) return 0;
    len = (len + 4095u) & ~4095u;
    uint64_t va = 0, got = 0;
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, len, wc ? abi::kDmaWc : 0u, 101);
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&got);
    sqe.aux[1] = reinterpret_cast<uintptr_t>(&va);
    sqe.aux[2] = limit;
    if (usr::ring_call(ring, sqe) != 0 || !got) {
        usr::free(b);
        return 0;
    }
    *b = NicDma{nic->dma, static_cast<uintptr_t>(va), got, len};
    nic->dma = b;
    *pa = got;
    return b->va;
}

void nic_recycle_dma(NicDev* nic) {
    while (NicDma* b = nic->dma) {
        nic->dma = b->next;
        b->next = g_free_dma;
        g_free_dma = b;
    }
}

void nic_free(NicDev* nic) {
    if (!nic) return;
    nic_recycle_dma(nic);
    usr::free(nic);
}

bool nic_claim_irq(NicDev* nic, abi::IoRing& ring, uint32_t irq) {
    if (!irq || usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, irq, 0, 0, 0, 107)) != 0) return false;
    nic->irq_id = irq;
    return true;
}

} // namespace net
