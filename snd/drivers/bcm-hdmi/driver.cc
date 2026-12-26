// Sound over HDMI on the Raspberry Pi 0 to 4, on the display that the firmware has set up
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "drivers/bcm-hdmi/player.h"
#include "drivers/snd_drv.h"
#include "hal/bcm_mbox.h"

namespace snd {
namespace {

struct BcmHdmi {
    SndDev base{};
    bcm::HdmiPlayer player{};
};

inline BcmHdmi& self(SndDev* d) { return *reinterpret_cast<BcmHdmi*>(d); }

int32_t write_pcm(SndDev* d, abi::IoRing&, const void* pcm, size_t bytes) {
    const uint32_t n = self(d).player.write(static_cast<const uint8_t*>(pcm), static_cast<uint32_t>(bytes / 4u), d->volume);
    d->frames_played += n;
    d->underruns = self(d).player.underruns();
    return static_cast<int32_t>(n * 4u);
}

bool set_volume(SndDev* d, uint8_t volume) {
    d->volume = volume < 100u ? volume : 100u;
    return true;
}

uint32_t set_rate(SndDev* d, abi::IoRing&, uint32_t rate) { return d->sample_rate = self(d).player.set_rate(rate); }

uint32_t poll(SndDev* d, abi::IoRing&) { return self(d).player.poll() ? 20u : 0u; }

bool map_region(abi::IoRing& ring, uint32_t index, uint32_t region, abi::PlatformDevInfo& out) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&out), sizeof(out), abi::kDevMapPlatform, 263);
    q.aux[0] = index, q.aux[1] = abi::kPlatformBcmHdmiAudio, q.aux[2] = region;
    return usr::ring_call(ring, q) == 0 && out.mmio_va;
}

} // namespace

SndDev* probe_bcm_hdmi_audio(abi::IoRing& ring) {
    abi::PlatformDevInfo core{}, fifo{}, dma{}, firmware{};
    uint32_t index = ~0u;
    usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& info) { return core = info, index = i, false; }, abi::kPlatformBcmHdmiAudio);
    if (index == ~0u || !usr::find_platform_dev(ring, abi::kPlatformBcmVc4Disp, firmware)) return nullptr;

    constexpr uint32_t kRing = bcm::HdmiPlayer::kBytes + bcm::HdmiPlayer::kControlBytes, kMessage = 256u;
    uint8_t* mem = nullptr;
    uint64_t pa = 0;
    if (!usr::dma_alloc_wc(ring, kRing + kMessage, uint64_t{1} << 30, mem, pa)) return nullptr;
    const uint32_t alias = hal::bcm::vc_ram_alias(core.mmio_phys);
    auto* const message = reinterpret_cast<volatile uint32_t*>(mem + kRing);
    const auto ask = [&](uint32_t tag, uint32_t* values, uint32_t words) {
        return hal::bcm::mbox_tag(message, tag, values, words, [&] {
            return hal::bcm::mbox_call(static_cast<uintptr_t>(firmware.mmio_va), message, pa + kRing, alias, hal::bcm::kMboxPropCh,
                                       usr::mmio_le_r32, usr::mmio_le_w32, usr::io_mb, usr::io_mb);
        });
    };
    // Without an answer the status stays as it is: QEMU has neither a display nor the transmitter.
    const bool sound = bcm::display_has_sound([&](uint32_t n, uint8_t (&block)[128]) {
        uint32_t v[34] = {n, ~0u};
        if (!ask(hal::bcm::kTagGetEdidBlock, v, 34u) || v[1] != 0u) return false;
        for (uint32_t i = 0; i < 128u; ++i) block[i] = static_cast<uint8_t>(v[2u + i / 4u] >> i % 4u * 8u);
        return true;
    });
    uint32_t pixel[2] = {hal::bcm::kClockPixel, 0};
    if (!sound || !ask(hal::bcm::kTagGetClockRate, pixel, 2u) || !map_region(ring, index, 1, fifo) || !map_region(ring, index, 2, dma)) return nullptr;

    usr::init_heap(&ring);
    auto* d = static_cast<BcmHdmi*>(usr::malloc(sizeof(BcmHdmi)));
    if (!d) return nullptr;
    *d = BcmHdmi{};
    const bool bcm2711 = fifo.mmio_phys - core.mmio_phys == 0x20000u;
    const bcm::Dma c{.channel = static_cast<uintptr_t>(dma.mmio_va), .target_bus = hal::bcm::vc_peripheral(fifo.mmio_phys) + bcm::HdmiPlayer::fifo(bcm2711),
                     .request = bcm2711 ? 10u : 17u, .ring = mem, .ring_bus = static_cast<uint32_t>(pa) | alias};
    if (!d->player.init(c, static_cast<uintptr_t>(core.mmio_va), static_cast<uintptr_t>(fifo.mmio_va), bcm2711, core.clock_hz, pixel[1]))
        return usr::free(d), nullptr;

    d->base.name        = "bcm-hdmi";
    d->base.hw_present  = true;
    d->base.sample_rate = d->player.rate();
    d->base.volume      = 85u;
    d->base.write_pcm   = write_pcm;
    d->base.set_volume  = set_volume;
    d->base.set_rate    = set_rate;
    d->base.poll        = poll;
    usr::KlogLine(ring).s("bcm-hdmi: sound on the display, pixel clock ").u(pixel[1] / 1000u).s(" kHz");
    return &d->base;
}

} // namespace snd
