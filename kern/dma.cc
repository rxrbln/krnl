// Microkernel: channels of a DMA controller that the devices of a chip share. The kernel alone programs them and checks that a ring lies in
// the caller's own memory.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"

namespace kern_int {

namespace {

struct Ring {
    uint32_t irq, shm, slot; // slot: the task that opened it, others may have claimed the interrupt, too
    hal::PhysAddr state;
};
kern::Vec<Ring> g_rings;

Ring* ring_of(uint32_t irq) {
    for (Ring& r : g_rings) if (r.irq == irq) return &r;
    return nullptr;
}

void tell(const Ring& r, const hal::DmaProgress& p) {
    const uint64_t now = g_hal->timer_now();
    if (kern::PageHeap::direct(r.state)) {
        auto* const dst = reinterpret_cast<abi::DmaRingState*>(kern::PageHeap::ptr(r.state));
        dst->errors = p.errors;
        dst->time = now;
        __atomic_store_n(&dst->done, p.done, __ATOMIC_RELEASE); // the program looks at done first
        return;
    }
    g_hal->phys_write(r.state + offsetof(abi::DmaRingState, errors), &p.errors, sizeof(p.errors));
    g_hal->phys_write(r.state + offsetof(abi::DmaRingState, time), &now, sizeof(now));
    __atomic_thread_fence(__ATOMIC_RELEASE); // the program looks at done first
    g_hal->phys_write(r.state + offsetof(abi::DmaRingState, done), &p.done, sizeof(p.done));
}

int32_t open_ring(Task* t, uint32_t irq, const abi::DmaRing& a) {
    const uint32_t page_sz = g_boot->page_size, unit = 1u << (a.flags & abi::kDmaRingWidth);
    const kern::ShmRef* const ref = process_of(t).vm.shm(a.shm);
    if (!ref || ref->va == 0 || ref->flags) return abi::kErrPerm; // flags: may only read it
    if (ring_of(irq)) return abi::kErrBusy;
    const uint64_t bytes = static_cast<uint64_t>(ref->pages) * page_sz, end = a.offset + uint64_t{a.part} * a.parts;
    if (unit > 4u || a.part == 0 || a.parts < 2u || ((a.offset | a.part) & (unit - 1u)) || end > bytes || (a.state & 7u) ||
        a.state + uint64_t{sizeof(abi::DmaRingState)} > bytes)
        return abi::kErrInval;
    const hal::PhysAddr base = shm_page_pa(a.shm, 0);
    for (size_t i = 1; i < ref->pages; ++i) if (shm_page_pa(a.shm, i) != base + static_cast<hal::PhysAddr>(i) * page_sz) return abi::kErrInval;
    if (!g_rings.reserve(g_rings.size() + 1u)) return abi::kErrNoMem;
    const Ring r{irq, a.shm, t->slot, base + a.state};
    tell(r, {0, 0}); // an interrupt of the ring before may still wait to be seen
    if (!g_hal->dma_open(irq, {base + a.offset, a.part, a.parts, unit, (a.flags & abi::kDmaRingFromDevice) != 0})) return abi::kErrInval;
    kern::SpinLockGuard sg(g_shm_lock);
    ++shm_obj_locked(a.shm)->refs; // it stays while the device writes to it
    g_rings.push_back(r);
    return abi::kErrOk;
}

} // namespace

// The interrupt of a ring: tells the program what is done. False if it is none.
bool dma_ring_irq(uint32_t irq) {
    const Ring* const r = ring_of(irq);
    if (!r) return false;
    tell(*r, g_hal->dma_progress(irq));
    return true;
}

// The ring of a task; that of another one stays
void dma_ring_close(uint32_t irq, uint32_t slot) {
    Ring* const r = ring_of(irq);
    if (!r || r->slot != slot) return;
    g_hal->dma_stop(irq);
    const uint32_t shm = r->shm;
    g_rings.erase(static_cast<size_t>(r - g_rings.begin()));
    shm_unref(shm, 1);
}

void dma_ring_close_process(uint32_t pid) {
    for (size_t i = g_rings.size(); i-- != 0;) {
        const Ring& r = g_rings[i];
        if (r.slot >= g_task_count || g_tasks[r.slot].pid != pid) continue;
        const uint32_t irq = r.irq, shm = r.shm;
        g_hal->dma_stop(irq);
        g_rings.erase(i);
        shm_unref(shm, 1);
    }
}

int32_t handle_dma_ring(Task* t, const abi::Sqe& sqe) {
    const uint32_t irq = sqe.handle;
    if (!g_hal->dma_open) return abi::kErrNotImpl;
    if (!irq_claim(irq, t->slot)) return abi::kErrPerm;
    if (sqe.op_flags == abi::kDmaRingOpen) {
        abi::DmaRing a;
        if (sqe.len != sizeof(a) || !copy_from_user(&a, static_cast<hal::VirtAddr>(sqe.addr), sizeof(a))) return abi::kErrInval;
        return open_ring(t, irq, a);
    }
    if (sqe.op_flags != abi::kDmaRingClose) return abi::kErrInval;
    dma_ring_close(irq, t->slot);
    return abi::kErrOk;
}

} // namespace kern_int
