// Headphone jack of the Raspberry Pi 1 to 4: PWM block and DMA channel that the HAL has set up
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "drivers/bcm-pwm/player.h"
#include "drivers/snd_drv.h"
#include "hal/bcm_mbox.h"

namespace snd {
namespace {

struct BcmPwm {
    SndDev base{};
    bcm::PwmPlayer player{};
};

inline BcmPwm& self(SndDev* d) { return *reinterpret_cast<BcmPwm*>(d); }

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

uint32_t set_rate(SndDev* d, abi::IoRing&, uint32_t rate) {
    (void)self(d).player.set_rate(rate < 8000u ? 8000u : rate > 48000u ? 48000u : rate);
    return d->sample_rate = self(d).player.rate();
}

uint32_t poll(SndDev* d, abi::IoRing&) { return self(d).player.poll() ? 20u : 0u; }

} // namespace

SndDev* probe_bcm_pwm_audio(abi::IoRing& ring) {
    abi::PlatformDevInfo pwm{}, dma{};
    if (!usr::find_platform_dev(ring, abi::kPlatformBcmPwmAudio, pwm) || !usr::find_platform_dev(ring, abi::kPlatformBcmAudioDma, dma)) return nullptr;
    usr::init_heap(&ring);
    auto* d = static_cast<BcmPwm*>(usr::malloc(sizeof(BcmPwm)));
    uint64_t pa = 0, va = 0;
    abi::Sqe alloc = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, bcm::PwmPlayer::kBytes + bcm::PwmPlayer::kControlBytes, 0, 262);
    alloc.aux[0] = reinterpret_cast<uintptr_t>(&pa), alloc.aux[1] = reinterpret_cast<uintptr_t>(&va);
    alloc.aux[2] = uint64_t{1} << 30; // what the aliases on the bus reach
    if (!d || usr::ring_call(ring, alloc) != 0) return usr::free(d), nullptr;
    *d = BcmPwm{};

    const bool second = (pwm.mmio_phys & 0xFFFu) != 0u; // PWM1 of the BCM2711
    const bcm::Dma c{.channel = static_cast<uintptr_t>(dma.mmio_va), .target_bus = hal::bcm::vc_peripheral(pwm.mmio_phys) + 0x18u, .request = second ? 1u : 5u,
                     .ring = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va)), .ring_bus = static_cast<uint32_t>(pa) | hal::bcm::vc_ram_alias(pwm.mmio_phys)};
    if (!pwm.clock_hz || !d->player.init(c, static_cast<uintptr_t>(pwm.mmio_va), pwm.clock_hz, usr::dt_compat_is(pwm, abi::kBcmAudioRightLeft)))
        return usr::free(d), nullptr;

    d->base.name        = "bcm-pwm";
    d->base.hw_present  = true;
    d->base.sample_rate = d->player.rate();
    d->base.volume      = 85u;
    d->base.write_pcm   = write_pcm;
    d->base.set_volume  = set_volume;
    d->base.set_rate    = set_rate;
    d->base.poll        = poll;
    usr::KlogLine(ring).s("bcm-pwm: headphone jack, ").u(pwm.clock_hz / 1'000'000u).s(" MHz");
    return &d->base;
}

} // namespace snd
