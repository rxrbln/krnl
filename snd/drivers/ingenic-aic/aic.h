// Ingenic JZ4780 AIC: the I2S link to the on-chip codec or the HDMI transmitter, its FIFOs and the codec's register port
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>

#include "common/ingenic_pdma.h"

namespace snd::ingenic {

using Io = usr::pdma::Io;

inline constexpr uint32_t kFifoPort = 0x34; // of the DMA
inline constexpr uint32_t kBitsPerFrame = 64;

// 16-bit stereo in both directions
class Aic {
public:
    void init(const Io& io, uintptr_t regs) { _io = io, _regs = regs; }

    // The link stands still, as it has to before the other two; the bit clock has to run until then where the codec makes it.
    void off();
    void use_codec();                   // which makes the bit clock from SYS_CLK
    void use_hdmi(uint32_t clocks_per_bit); // SYS_CLK over the bit clock

    void replay_start(); // plays silence until the DMA comes
    void replay_stop();
    void replay_dma(bool on) { control(on ? 0 : kTxDma, on ? kTxDma : 0); }
    bool underrun(); // since the last call
    void record_start();
    void record_stop();

    void codec_write(uint8_t reg, uint8_t v);
    uint8_t codec_read(uint8_t reg);

private:
    static constexpr uint32_t kTxDma = 1u << 14;

    uint32_t r(uint32_t reg) const { return _io.read(_regs + reg); }
    void w(uint32_t reg, uint32_t v) const { _io.write(_regs + reg, v); }
    void control(uint32_t clear, uint32_t set) const;
    bool wait_clear(uint32_t reg, uint32_t bits, uint32_t us) const;
    void link(uint32_t config);

    Io _io{};
    uintptr_t _regs = 0;
};

} // namespace snd::ingenic
