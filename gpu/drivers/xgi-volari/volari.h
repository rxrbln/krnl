// XGI Volari internal device state and cross-file hooks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/edid.h"
#include "drivers/common/fixed_util.h"
#include "drivers/common/tnl.h"
#include "drivers/fb_drv.h"
#include "drivers/xgi-volari/hw.h"
#include "drivers/xgi-volari/mmio.h"

namespace fb::volari {

namespace pipe = gpu::pipe;
namespace fm = gpu::fmath;
using abi::PipeFmt;
using abi::PipeTexTarget;

enum class Variant : uint8_t {
    kVolariZ,   // 18ca:0020 Volari Z7 / Z9 / Z9s / Z11 (XG20/21/27, 2D only)
    kVolariV,   // 18ca:0040 Volari V3XT / V5 / V8 (XG40/41, 2D+3D)
    kVolariV3,  // 18ca:0042 Volari V3 (XG42, 2D+3D)
};

struct VolariDev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    uintptr_t mmio = 0;
    vga::Io io{};
    Variant variant = Variant::kVolariZ;
    uint16_t device = 0;
    bool has_3d = false;

    uint32_t vram = 0;
    uint32_t qbase = 0;
    uint32_t qsize = 0;
    uint32_t qmask = 0;
    uint32_t cursor_off = 0;
    uint32_t scratch = 0;
    uint32_t scanout = 0;

    uint32_t wp = 0;
    uint32_t pos = 0;
    uint32_t avail = 0;
    bool queue_on = false;
    bool hung = false;
    bool after_2d = false;
    bool pending_2d = false;

    uint64_t seq = 0;
    uint64_t retired = 0;
    uint64_t drain_from = 0;

    uint32_t en0 = 0;
    uint32_t en1 = 0;
    int32_t curs_hot_x = 0;
    int32_t curs_hot_y = 0;

    modes::EdidInfo edid{};
    uint64_t fills = 0;
    uint64_t copies = 0;
    uint64_t triangles = 0;
    uint64_t bursts = 0;
};

extern VolariDev g_volari;

inline VolariDev& dev_of(FbDev* self) { return *reinterpret_cast<VolariDev*>(self); }

// Command queue operations (driver.cc)
void q_put(VolariDev& d, uint32_t v);
void q_even(VolariDev& d);
void q_reg(VolariDev& d, uint32_t reg, uint32_t val);
void q_publish(VolariDev& d);
bool q_room(VolariDev& d, uint32_t dwords);
void q_end_list(VolariDev& d);
bool q_wait_idle(VolariDev& d);

// 3D fixed-function pipe hooks (volari_3d.cc)
void volari_init_pipe(FbDev& b);

// Shared attach (probe_xgi_volari_pci and host tests)
FbDev* attach(abi::IoRing* ring, uint16_t device, uintptr_t vram_va, size_t map_size,
              uintptr_t mmio, const vga::Io& io, bool probe_edid = true);

} // namespace fb::volari
