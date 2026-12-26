// VideoCore IV V3D device: power, identification and registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/device.h"
#include "abi/platform.h"
#include "common/hwio.h"
#include "common/klog.h"
#include "common/ring_client.h"

namespace fb::vc4 {

uint32_t Device::rd(uint32_t r) const { return usr::mmio_le_r32(win + r); }
void Device::wr(uint32_t r, uint32_t v) const { usr::mmio_le_w32(win + r, v); }
uint64_t Device::now_us() const { return usr::clock_us(*ring); }

void write_barrier() { usr::dma_wmb(); }
void read_barrier() { usr::dma_rmb(); }

void pause(Device& d, uint32_t ms) {
    if (d.irq_claimed) (void)usr::ring_call(*d.ring, usr::make_sqe(abi::OpCode::kIrqWait, d.irq, 0, 0, ms, 0x3e5));
    else usr::sleep_ms(*d.ring, 1);
}

void still_working(Device& d) { usr::still_working(*d.ring); }

void log_ident(const Device& d) {
    usr::KlogLine(*d.ring).s("bcm-vc4: V3D 2.1 rev ").u(d.id.rev).s(" slices ").u(d.id.slices).s(" qpus ").u(d.id.qpus)
        .s(" tmus ").u(d.id.tmus).s(" vpm ").u(d.id.vpm_bytes).s(d.irq_claimed ? " irq" : " polled");
}

void report(const Device& d, const char* what, uint32_t a, uint32_t b) {
    usr::KlogLine(*d.ring).s("bcm-vc4: ").s(what).s(" ").x(a, 8).s(" ").x(b, 8);
}
void report(const Device& d, const char* what) { usr::KlogLine(*d.ring).s("bcm-vc4: ").s(what); }

bool pages_alloc(Device& d, uint32_t bytes, uint32_t below, Bo& out) {
    const uint32_t size = (bytes + 4095u) & ~4095u;
    if (!size || size < bytes) return false;
    uint64_t phys = 0, va = 0;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, size, abi::kShmDma, 0x3e2);
    q.aux[0] = reinterpret_cast<uintptr_t>(&phys), q.aux[2] = below;
    const int32_t id = usr::ring_call(*d.ring, q);
    if (id <= 0) return false;
    q = usr::make_sqe(abi::OpCode::kShmMap, static_cast<uint32_t>(id), 0, 0, abi::kMapWc, 0x3e3);
    q.aux[0] = reinterpret_cast<uintptr_t>(&va);
    out = {nullptr, static_cast<uint32_t>(phys) | d.alias, size, static_cast<uint32_t>(id)};
    if (usr::ring_call(*d.ring, q) != 0 || !va || phys + size > below) return bo_free(d, out), false;
    out.cpu = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
    return true;
}

void bo_free(Device& d, Bo& bo) {
    if (bo.shm) usr::ring_call(*d.ring, usr::make_sqe(abi::OpCode::kShmUnmap, bo.shm, 0, 0, 0, 0));
    bo = {};
}

} // namespace fb::vc4
