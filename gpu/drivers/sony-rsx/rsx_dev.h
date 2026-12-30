// PS3 RSX device state shared by the display and the channel; the channel fields follow nv-common/nv04_chan.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/platform.h"
#include "abi/sony_rsx.h"
#include "common/pci_client.h"
#include "core/util/range_heap.h"
#include "core/vec.h"
#include "drivers/fb_drv.h"
#include "drivers/nv-common/nv40_pipe.h"

namespace fb::rsx {

constexpr uint32_t kCursorDim = 64;
constexpr uint32_t kFpArenaBytes = 256u << 10; // fragment programs of draws, below the cursor

// Regions of the HAL's platform device, kDevMapPlatform aux[2]
enum Region : uint32_t {
    kRegionDriverInfo = 1, kRegionDmaControl = 2, kRegionReports = 3, kRegionXdr = 4,
    kRegionPgraph = 5, kRegionPfifo = 6, kRegionPbus = 7, // register pages, when LV1 maps them
};
enum Regs : uint32_t { kRegsPgraph, kRegsPfifo, kRegsPbus, kRegsCount };

struct RsxDev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    uint32_t index = 0;
    uintptr_t vram = 0;
    uint64_t vram_size = 0;
    uint32_t mode_id = 0;
    uint64_t cursor_off = 0;
    uint32_t fp_off = 0;
    uint32_t cursor_image[kCursorDim * kCursorDim]{};
    uint32_t hot_x = 0, hot_y = 0;
    int32_t shift_x = -1, shift_y = -1; // of the image now in local memory
    bool cursor_on = false;
    char info[96]{};
    volatile uint8_t* di = nullptr; // driver_info, big-endian
    uint32_t irq = 0;               // claimed line, 0: polled
    uint32_t irq_mask = 0;
    bool flip_pending = false;
    uint32_t flip_off = 0;
    uint64_t flip_vblank = 0;
    uint64_t vblanks = 0, flips = 0, flips_irq = 0, flips_vblank = 0, flips_timeout = 0, graph_errors = 0;

    // Channel: the push ring at the start of the XDR pool, addressed by the RSX through the context's IO space
    volatile uint8_t* dma_control = nullptr; // PUT, GET, REF
    volatile uint8_t* reports = nullptr;     // semaphores, notifiers, reports
    uint32_t reports_size = 0;
    uint32_t* ring_cpu = nullptr;
    uint32_t ring_gpu = 0;   // IO address of the ring
    uint32_t ring_dw = 0;    // words
    uint32_t last_get = 0;   // GET within the ring, in words
    uint32_t put = 0, cur = 0, free = 0; // nv04_chan.h push state, in words
    bool dead = false;
    uint32_t fence_seq = 0, fence_done = 0;
    uint32_t notify_seq[8]{}; // fence each reports notifier was armed for
    uint64_t kicks = 0, words = 0, copies = 0, fills = 0, lockups = 0;
    // GPU errors: this context's PFIFO channel, the recovery rate limit
    uint32_t hw_channel = 0;
    uint64_t err_window_us = 0;
    uint32_t err_count = 0;
    uint64_t resets = 0;
    volatile uint8_t* regs[kRegsCount]{};
    uint32_t intr_en[kRegsCount]{};

    // System memory for BOs: the XDR pool after the ring, at offsets from sys_base (the end of local memory) on
    struct SysBo {
        uint64_t off, size;
    };
    uint8_t* xdr = nullptr;
    uint64_t xdr_size = 0, sys_base = 0;
    gpu::RangeHeap sys_heap;
    gpu::Vec<SysBo> sys_bos;

    // NV40 (Curie 0x4097) 3D pipe (nv-common/nv40_pipe.h, pipe.cc)
    nv40::PipeCtx p3d;
};

void attach_3d(RsxDev& d);

inline RsxDev* dev_of(FbDev* self) { return reinterpret_cast<RsxDev*>(self); }

inline uint32_t rd_be32(const volatile uint8_t* base, uint32_t off) {
    return abi::be32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(base + off));
}
inline void wr_be32(volatile uint8_t* base, uint32_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(base + off) = abi::cpu_to_be32(v);
}

// The HAL's RSX platform calls (abi/sony_rsx.h)
inline int32_t rsx_call(RsxDev& d, abi::PlatformCall& pc) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&pc), sizeof(pc), abi::kDevMapPlatformCall, 100);
    q.aux[0] = d.index;
    return usr::ring_call(*d.ring, q);
}

inline bool attribute(RsxDev& d, uint64_t attr, uint64_t a, uint64_t b, uint64_t c = 0, uint64_t e = 0) {
    abi::PlatformCall pc{};
    pc.op = abi::kRsxAttribute;
    pc.arg[0] = attr, pc.arg[1] = a, pc.arg[2] = b, pc.arg[3] = c, pc.arg[4] = e;
    return rsx_call(d, pc) == abi::kErrOk;
}

// One of the HAL's regions mapped into this process
inline volatile uint8_t* map_region(RsxDev& d, Region r, uint32_t min_size, uint32_t* size = nullptr) {
    abi::PlatformDevInfo info{};
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info), sizeof(info), abi::kDevMapPlatform, 101);
    q.aux[0] = d.index, q.aux[1] = abi::kPlatformSonyRsx, q.aux[2] = r;
    if (usr::ring_call(*d.ring, q) != 0 || !info.mmio_va || info.mmio_size < min_size) return nullptr;
    if (size) *size = info.mmio_size;
    return reinterpret_cast<volatile uint8_t*>(info.mmio_va);
}

} // namespace fb::rsx
