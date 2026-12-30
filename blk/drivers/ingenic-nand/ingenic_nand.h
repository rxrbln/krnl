// Ingenic JZ4780 NAND: bus cycles through the NEMC, and its BCH engine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "nand/nand.h"

namespace blk::ingenic {

// The chip select window: ingenic_nand_drv.c:473-477
constexpr uint32_t kData = 0u, kCommand = 0x00400000u, kAddress = 0x00800000u, kWindowBytes = kAddress + 1u;

// NEMC for chip select 1: drivers/memory/jz4780-nemc.c:23,42-44
constexpr uint32_t kNfcsr = 0x50u, kNfcsrSelect = 1u << 1, kNemcBytes = 0x54u;

// BCH engine: jz4780_bch.c:22-58
constexpr uint32_t kBhcr = 0x0u, kBhccr = 0x8u, kBhcnt = 0xCu, kBhdr = 0x10u, kBhpar0 = 0x14u, kBherr0 = 0x84u, kBhint = 0x184u;
constexpr uint32_t kBchBytes = 0x194u;
constexpr uint32_t kBhcrEnable = 1u << 0, kBhcrInit = 1u << 1, kBhcrEncode = 1u << 2, kBhcrStrengthLsb = 4u, kBhcntParityLsb = 16u;
constexpr uint32_t kBhintErrors = 1u << 0, kBhintUncorrectable = 1u << 1, kBhintEncoded = 1u << 2, kBhintDecoded = 1u << 3;
constexpr uint32_t kBhintWordsLsb = 24u, kBhintBitsLsb = 16u, kBhintCountMask = 0x7Fu;
constexpr uint32_t kBherrIndexMask = 0x7FFu, kBherrMaskLsb = 16u, kBherrCount = 64u;
constexpr uint32_t kBchMs = 100u;

// ci20.dts:415-418; the ECC is at the end of the OOB (ingenic_nand_drv.c:52-88), which for 448 bytes is where U-Boot has it, too
constexpr nand::EccCode kCode{1024u, 24u, 42u};

// The first 8 MiB: U-Boot board/imgtec/ci20/cmd_writespl.c. A copy of the SPL starts every 128 pages. Each page of it is
// followed by one with its ECC, 64 bit per 256 bytes; both pass the noise generator of the NEMC. No source tells its
// sequence, or whether its register (PNCR) spares the cycles of the DM9000, so these pages are not decoded.
constexpr uint32_t kBootBytes = 8u << 20;

// `Io` has the registers: nand_r8/nand_w8 and nemc_r/nemc_w and bch_r/bch_w (32 bits), bch_w8, delay_ns(), protect(bool),
// and waits until done(): poll(ms, done), and wait_ready(ms, done) that may sleep until R/B# is high.
template <class Io> class Controller final : public nand::Controller, public nand::Ecc {
public:
    explicit Controller(Io& io) : Ecc(kCode), _io(io) {}

    // The register serves the other chip selects as well; only the bit of this one changes.
    void select(bool on) override {
        const uint32_t v = _io.nemc_r(kNfcsr);
        _io.nemc_w(kNfcsr, on ? v | kNfcsrSelect : v & ~kNfcsrSelect);
    }
    void command(uint8_t c) override { _io.nand_w8(kCommand, c); }
    void address(uint8_t a) override { _io.nand_w8(kAddress, a); }
    void read(uint8_t* out, uint32_t bytes) override {
        for (uint32_t i = 0; i < bytes; ++i) out[i] = _io.nand_r8(kData);
    }
    void write(const uint8_t* in, uint32_t bytes) override {
        for (uint32_t i = 0; i < bytes; ++i) _io.nand_w8(kData, in[i]);
    }
    void delay_ns(uint32_t ns) override { _io.delay_ns(ns); }
    bool wait_ready(uint32_t ms) override {
        return _io.wait_ready(ms, [&] { return (_io.nand_r8(kData) & nand::kStatusReady) != 0; });
    }
    bool protect(bool on) override { return _io.protect(on); }

    bool calculate(const uint8_t* data, uint8_t* ecc) override {
        start(true);
        feed(data, kCode.step);
        const bool ok = finish(kBhintEncoded) != 0;
        for (uint32_t i = 0; ok && i < kCode.bytes; i += 4u) {
            uint8_t word[4];
            abi::wr_le32(word, _io.bch_r(kBhpar0 + i));
            __builtin_memcpy(ecc + i, word, kCode.bytes - i < 4u ? kCode.bytes - i : 4u);
        }
        stop();
        return ok;
    }

private:
    void start(bool encode) {
        _io.bch_w(kBhint, _io.bch_r(kBhint));
        _io.bch_w(kBhcnt, kCode.step | kCode.bytes << kBhcntParityLsb);
        _io.bch_w(kBhcr, kBhcrEnable | kBhcrInit | kCode.strength << kBhcrStrengthLsb | (encode ? kBhcrEncode : 0u));
    }
    void feed(const uint8_t* p, uint32_t bytes) {
        for (; bytes >= 4u; bytes -= 4u, p += 4) _io.bch_w(kBhdr, abi::rd_le32(p));
        while (bytes--) _io.bch_w8(kBhdr, *p++);
    }
    // BHINT once `flag` is set in it, 0 after the time limit
    uint32_t finish(uint32_t flag) {
        uint32_t v = 0;
        if (!_io.poll(kBchMs, [&] { return ((v = _io.bch_r(kBhint)) & flag) != 0; })) return 0;
        return v;
    }
    void stop() {
        _io.bch_w(kBhint, _io.bch_r(kBhint));
        _io.bch_w(kBhccr, kBhcrEnable);
    }

    // The engine corrects nothing itself: it reports halfwords of data and ECC with the bits to flip.
    int32_t correct(uint8_t* data, const uint8_t* ecc) override {
        start(false);
        feed(data, kCode.step);
        feed(ecc, kCode.bytes);
        const uint32_t st = finish(kBhintDecoded);
        int32_t r = st ? 0 : nand::kEccTimeout;
        const uint32_t words = st >> kBhintWordsLsb & kBhintCountMask;
        if (st & kBhintUncorrectable) {
            r = nand::kUncorrectable;
        } else if (st & kBhintErrors) {
            r = static_cast<int32_t>(st >> kBhintBitsLsb & kBhintCountMask);
            if (words > kBherrCount) r = nand::kUncorrectable;
            for (uint32_t i = 0; r >= 0 && i < words; ++i) {
                const uint32_t e = _io.bch_r(kBherr0 + i * 4u), at = (e & kBherrIndexMask) * 2u;
                if (at + 2u > kCode.step) continue; // in the ECC
                abi::wr_le16(data + at, static_cast<uint16_t>(abi::rd_le16(data + at) ^ e >> kBherrMaskLsb));
            }
        }
        stop();
        return r;
    }

    Io& _io;
};

// What can be written: the geometry for which U-Boot (include/configs/ci20.h) and Linux place the ECC alike
inline bool layout_certain(const nand::Geometry& g) {
    return g.page_bytes == 8192u && g.oob_bytes == 448u && g.pages_per_block == 256u;
}

} // namespace blk::ingenic
