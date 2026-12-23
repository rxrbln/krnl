// SPDX-License-Identifier: GPL-2.0-only
// SOF IPC3, Cannon Lake. All calls are serialized by snd-srv.
template <typename... Words>
bool sof_send(HdaDev* d, abi::IoRing& ring, uint32_t cmd, Words... words) {
    constexpr uint32_t busy = 1u << 31;
    const uintptr_t dsp = d->dsp, box = dsp + 0xa0000;
    const uint32_t message[] = {4 * (2 + sizeof...(words)), cmd, static_cast<uint32_t>(words)...};
    if (!wait_bits(ring, dsp, 0xd0, busy, 0)) return false;
    for (unsigned i = 0; i < sizeof(message)/4; ++i) w32(box, i*4, message[i]);
    w32(dsp, 0xd0, busy);
    if (!wait_bits(ring, dsp, 0xd4, busy, busy)) {
        usr::KlogLine(ring).s("[mic] timeout ").x(cmd).s(" recv=").x(r32(dsp,0xc0));
        return false;
    }
    const int32_t err = r32(box, 8);
    w32(dsp, 0xd4, busy);
    if (err < 0) usr::KlogLine(ring).s("[mic] rejected ").x(cmd).s(" err=").x(err);
    return err >= 0;
}

// Pipeline 10 on DSP core 0, 48 frames per millisecond. DMIC0 -> buffer -> host.
bool sof_array(HdaDev* d, abi::IoRing& ring) {
    return sof_send(d,ring,0x30100000,57,10,56,0,1000,0,5000,0,0,1) &&
        sof_send(d,ring,0x30010000,56,2,10,0,16,36,0,2,0,0,2,0,0,0,1,0,2,0,
                 0xc2b00d27,0x4150ffbc,0x5c241aa5,0x4be5c579) &&
        // Both PDM controllers, stereo each, 2.4 to 4.8 MHz, 200 ms ramp.
        sof_send(d,ring,0x80010000,2,0,0x1000000,0,0,0,0,0,0,0,0,
                 0,1,2400000,4800000,48000,0,0x200020,0x3c0028,2,0,0,200,0,0,0,0,0,
                 0,0x10000,1,0,0,0,0,0x10001,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0) &&
        sof_send(d,ring,0x30200000,55,12,10,0,0,1536,0x71,0,0) &&
        sof_send(d,ring,0x30010000,50,1,10,0,16,36,0,0,2,0,0,0,0,0,1,0,0,
                 0x8b9d100c,0x418f6d78,0xe8e0a390,0x2b85d005) &&
        sof_send(d,ring,0x30030000,55,50) && sof_send(d,ring,0x30030000,56,55) &&
        sof_send(d,ring,0x30130000,57);
}

void sof_stop(HdaDev* d, abi::IoRing& ring) {
    (void)sof_send(d,ring,0x60050000,50);
    w32(d->isd, 0, kSdTag);
    (void)wait_bits(ring,d->isd,0,kSdRun,0);
    (void)sof_send(d,ring,0x60030000,50);
    w32(d->pp,0,r32(d->pp,0)&~1u);
    d->array_running = false;
}

bool sof_start(HdaDev* d, abi::IoRing& ring) {
    w32(d->pp,0,r32(d->pp,0)|1);
    if (!prepare_dma(d,ring,d->isd,kSdTag,0,d->dma->capture,d->dma->capture_bdl)) {
        w32(d->pp,0,r32(d->pp,0)&~1u);
        return false;
    }
    w16(d->isd,kSdFmt,0x43);
    if (!sof_send(d,ring,0x60010000,50,0,0,0,84,0,d->dma_pa+offsetof(HdaDmaMem,capture),
                  16,kRingBytes,0,0,0,1,2,0,48000,0x40001,0x40004,16384,1,0,0,0,0,0)) {
        w32(d->pp,0,r32(d->pp,0)&~1u);
        return false;
    }
    w32(d->isd,0,kSdTag|kSdRun);
    if (!sof_send(d,ring,0x60040000,50)) {
        sof_stop(d,ring);
        return false;
    }
    d->recording = d->array_running = true;
    d->captured = d->unread = 0;
    d->capture_us = usr::clock_us(ring);
    return true;
}
