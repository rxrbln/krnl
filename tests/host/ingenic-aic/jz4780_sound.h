// Register model of the JZ4780 sound path: CGU (EPLL, I2SCDR), the pins of the CI20, AIC with its FIFOs, codec, PDMA
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Samples pass at the rate that the clocks give. It reports as violations what the manual forbids or what would be heard.

#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace model {

constexpr uint32_t kAic = 0x10020000, kPdma = 0x13420000, kGpio = 0x10010000, kOst = 0x10002000;
constexpr uint32_t kI2scdr = 0x10000060, kEpll = 0x10000018, kClkgr0 = 0x10000020;
constexpr uint32_t kRates[] = {8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000, 88200, 96000};

struct Frame {
    uint64_t ns;
    int16_t l, r;
};

struct Range {
    uint32_t pa, bytes;
    uint8_t* p;
};

struct Soc {
    uint64_t ns = 0;
    std::vector<std::string> violations;
    std::vector<Range> memory; // that the DMA reaches
    std::vector<Frame> jack, hdmi; // what is heard, silence as zeros
    std::map<uint32_t, uint32_t> gpio;

    // Faults
    uint32_t lock_fails = 0;
    bool ramps_end = true, plugged = false;
    int16_t (*mic)(uint64_t n) = nullptr;

    void violation(const std::string& what) {
        if (violations.size() < 20) violations.push_back(what + " at " + std::to_string(ns / 1000) + " us");
    }

    // --- Clocks ---
    uint32_t clkgr0 = ~0u, epll = 0, i2scdr = 0;
    uint64_t epll_lock = 0;

    double sys_hz() const {
        if ((i2scdr & 1u << 27) || (i2scdr >> 30) != 3 || !(epll & 1) || (epll & 2) || ns < epll_lock) return 0;
        const double m = (epll >> 19) + 1, n = (epll >> 13 & 0x3f) + 1, od = (epll >> 9 & 0xf) + 1;
        return 48e6 * m / n / od / ((i2scdr & 0xff) + 1);
    }

    void clock_write(uint32_t a, uint32_t v) {
        const double before = sys_hz();
        if (a == kEpll) {
            if (before) violation("PLL written under a running clock");
            if (((v ^ epll) & 0xfffffe00) && (v & epll & 1)) violation("PLL dividers changed while it is on");
            const double ref = 48e6 / ((v >> 13 & 0x3f) + 1), vco = ref * ((v >> 19) + 1);
            if ((v & 1) && (vco < 300e6 || vco > 1500e6 || ref < 183e3)) violation("PLL out of its range");
            if ((v & 1) && !(epll & 1)) {
                epll_lock = lock_fails ? ~uint64_t{0} : ns + 700'000;
                if (lock_fails) --lock_fails;
            }
            epll = v & ~0x10u;
        } else {
            if (((v ^ i2scdr) & 0xff) && !(v & 1u << 29)) violation("divider written without change enable");
            if ((v ^ i2scdr) >> 30 && before) violation("clock source changed while it runs");
            i2scdr = v & ~(1u << 28);
        }
        if (sys_hz() == before) return;
        if (cr[0x1b] == 0) violation("SYS_CLK changed under a codec that is awake");
        if (aiccr & 3) violation("SYS_CLK changed while the AIC runs");
    }

    // --- Pins ---
    int pin(uint32_t port, uint32_t bit) { // output level, 2 for anything else
        const auto v = [&](uint32_t reg) { return gpio[port << 8 | reg] >> bit & 1; };
        return v(0x10) || !v(0x20) || v(0x30) ? 2 : static_cast<int>(v(0x40));
    }
    bool jack_muted() { return pin(3, 13) != 0; }

    void gpio_write(uint32_t off, uint32_t v) {
        const uint32_t port = off >> 8, reg = off & 0xf0, how = off & 0xf;
        if (how != 4 && how != 8) return violation("GPIO write without set or clear");
        uint32_t allowed = port == 3 ? 1u << 13 : port == 4 ? 1u << 7 : port == 5 ? 1u << 14 : 0;
        if (v & ~allowed) violation("another pin written");
        uint32_t& l = gpio[port << 8 | reg];
        l = how == 4 ? l | v : l & ~v;
        if (!jack_muted() && ns < ramp_end) violation("jack open while the output stage ramps");
    }

    // --- Codec ---
    uint8_t cr[64] = {};
    uint8_t mix[4] = {}, ifr = 0;
    uint32_t rgadw = 0;
    uint64_t reference_at = 0, awake_at = 0, ramp_end = 0, mute_end = 0;
    bool muted = true;
    uint32_t codec_writes = 0;

    void codec_reset() {
        std::memset(cr, 0, sizeof(cr));
        cr[0x1b] = 3, cr[0x0d] = cr[0x17] = cr[0x18] = 0x90, cr[0x08] = cr[0x09] = 0x13, cr[0x11] = 0x30;
        cr[0x28] = cr[0x29] = 6;
    }
    bool dac_on() const { return cr[0x1b] == 0 && !(cr[0x17] & 0x10); }
    bool stage_on() const { return !(cr[0x0d] & 0x10); }
    bool dac_link() const { return dac_on() && cr[0x08] == 0x03 && sys_hz() == 12e6; }
    bool adc_link() const { return cr[0x1b] == 0 && !(cr[0x18] & 0x10) && cr[0x09] == 0x03 && sys_hz() == 12e6; }

    uint8_t codec_read(uint8_t reg) {
        if (sys_hz() != 12e6) violation("codec read without its clock");
        if (reg == 0x25) return static_cast<uint8_t>(ifr | (ramps_end && ramp_end && ns >= ramp_end ? 2 : 0));
        if (reg == 0x07) return static_cast<uint8_t>((ns < ramp_end || (!ramps_end && ramp_end) ? 4 : 0) | (ns < mute_end ? (muted ? 1 : 2) : (muted ? 3 : 0)));
        return cr[reg & 63];
    }

    void codec_write(uint8_t reg, uint8_t v) {
        ++codec_writes;
        if (sys_hz() != 12e6) violation("codec written without its clock");
        if (reg != 0x1b && cr[0x1b]) violation("codec written while it sleeps");
        const uint8_t old = cr[reg & 63], diff = old ^ v;
        cr[reg & 63] = v;
        switch (reg) {
        case 0x25: ifr = static_cast<uint8_t>(ifr & ~v); if (v & 2 && ns >= ramp_end) ramp_end = 0; break;
        case 0x1b:
            if ((diff & 1) && !(v & 1)) reference_at = ns + 250'000'000;
            if ((diff & 2) && !(v & 2)) {
                awake_at = ns + 400'000'000;
                if (ns < reference_at) violation("codec woken before its reference is up");
            }
            if (v && (!(cr[0x17] & 0x10) || !(cr[0x18] & 0x10) || stage_on())) violation("codec put to sleep with a stage on");
            break;
        case 0x0d:
            if (!(diff & 0x10)) break;
            if (!muted || ns < mute_end) violation("output stage switched with the DAC audible");
            if (!dac_on()) violation("output stage switched without the DAC");
            if (cr[0x28] || cr[0x29]) violation("output stage switched without the maximal gain");
            if (!jack_muted()) violation("output stage switched with the jack open");
            ramp_end = ns + 40'000'000;
            break;
        case 0x17:
            if ((diff & 0x10) && !(v & 0x10) && ns < awake_at) violation("DAC on before the codec is awake");
            if ((diff & 0x10) && (v & 0x10)) {
                if (stage_on() || ns < ramp_end) violation("DAC off under the output stage");
                if (aiccr & 2) violation("bit clock stopped under the replay");
            }
            if (diff & 0x80) {
                if (ns < mute_end) violation("mute changed during a change");
                if (!(v & 0x80) && (!stage_on() || (ramps_end && ns < ramp_end))) violation("unmuted before the output stage is up");
                muted = v & 0x80, mute_end = ns + 23'000'000;
            }
            break;
        case 0x18:
            if ((diff & 0x10) && (v & 0x10) && (aiccr & 1)) violation("bit clock stopped under the recording");
            if (!(v & 0x90) && !(old & 0x80) && (diff & 0x80)) violation("ADC mute");
            break;
        case 0x1d:
            if (diff && dac_on() && (aiccr & 2)) violation("rate changed under the replay");
            if (v > 10) violation("DAC rate");
            break;
        case 0x19: if (v & 0x40) mix[v & 3] = cr[0x1a]; break;
        case 0x28: case 0x29: if (v > 31) violation("headphone gain"); break;
        }
    }

    // --- AIC ---
    uint32_t aicfr = 0x07100000, aiccr = 0, i2scr = 0, i2sdiv = 0, aicsr = 0;
    std::vector<int16_t> tx, rx;
    uint64_t tx_next = 0, rx_next = 0, rx_count = 0, dry = 0;

    bool bit_clock_out() const { return (aicfr & 6) == 6 && !(aicfr & 0x20); }
    double replay_hz() const {
        if (!(aicfr & 1) || !(aicfr & 0x10) || (i2scr & 1) || (i2scr & 1u << 12)) return 0;
        if (aicfr & 0x20) return dac_link() ? kRates[cr[0x1d] % 11] : 0;
        return bit_clock_out() && (i2scr & 0x10) ? sys_hz() / ((i2sdiv & 0x1ff) + 1) / 64 : 0;
    }
    double record_hz() const { return (aicfr & 0x21) == 0x21 && !(i2scr & 1u << 12) && adc_link() ? kRates[cr[0x20] & 15] : 0; }

    void aic_write(uint32_t r, uint32_t v) {
        if (clkgr0 & 1u << 8) return violation("AIC written with its clock off");
        const bool clocked = replay_hz() || record_hz();
        switch (r) {
        case 0x00:
            if (((v ^ aicfr) & 0x36) && clocked) violation("I2S directions changed with the bit clock on");
            if ((v >> 16 & 31) * 2 + 16 > 64) violation("the DMA would overrun the transmit FIFO");
            if (((v >> 24 & 15) + 1) * 2 < 16) violation("the DMA would underrun the receive FIFO");
            aicfr = v;
            break;
        case 0x04:
            if (v & 1u << 8) tx.clear();
            if (v & 1u << 7) rx.clear();
            if ((v & 0x3f3f0000) != (1u << 24 | 1u << 19 | 1u << 16) && (v & 3)) violation("sample format");
            aiccr = v & ~0x180u;
            break;
        case 0x10: i2scr = v; break;
        case 0x14: aicsr &= v | ~0x60u; break;
        case 0x30:
            if (v != i2sdiv && clocked) violation("bit clock divider changed while it runs");
            i2sdiv = v;
            break;
        case 0x34:
            if (tx.size() >= 64) return violation("transmit FIFO overrun");
            tx.push_back(static_cast<int16_t>(v));
            break;
        case 0xa4:
            rgadw = v & ~(1u << 16);
            if (v & 1u << 16) codec_write(v >> 8 & 0x7f, v & 0xff);
            break;
        default: violation("AIC register " + std::to_string(r));
        }
    }

    uint32_t aic_read(uint32_t r) {
        switch (r) {
        case 0x00: return aicfr;
        case 0x04: return aiccr;
        case 0x10: return i2scr;
        case 0x14: return aicsr;
        case 0x1c: return (aiccr & 2) && replay_hz() ? 4 : 0;
        case 0x30: return i2sdiv;
        case 0xa4: return rgadw;
        case 0xa8: return codec_read(rgadw >> 8 & 0x7f);
        }
        return violation("AIC register read " + std::to_string(r)), 0;
    }

    void replay_frame() {
        int16_t s[2] = {};
        if (aiccr & 2) {
            if (tx.size() >= 2) s[0] = tx[0], s[1] = tx[1], tx.erase(tx.begin(), tx.begin() + 2);
            else aicsr |= 1u << 5, ++dry;
        }
        if (aicfr & 0x20) {
            if (mix[0] != 0x50) std::swap(s[0], s[1]); // as out of reset
            const bool open = !muted && stage_on() && !jack_muted();
            jack.push_back({ns, open ? s[0] : int16_t{0}, open ? s[1] : int16_t{0}});
        } else {
            hdmi.push_back({ns, s[0], s[1]});
        }
    }

    void record_frame() {
        if (!(aiccr & 1)) return;
        if (rx.size() >= 64) return void(aicsr |= 1u << 6);
        const bool open = !(cr[0x18] & 0x80) && cr[0x11] == 0x01;
        rx.push_back(open && mic ? mic(rx_count) : int16_t{0}), rx.push_back(0);
        ++rx_count;
    }

    // --- PDMA ---
    struct Channel {
        uint32_t dsa = 0, dta = 0, dtc = 0, drt = 0, dcs = 0, dcm = 0, dda = 0;
        bool rung = false, fetched = false;
        uint64_t off_at = 0;
    };
    Channel channel[32];
    uint32_t dmac = 0;

    uint8_t* mem(uint32_t pa, uint32_t bytes) {
        for (const Range& m : memory)
            if (pa >= m.pa && uint64_t{pa} + bytes <= uint64_t{m.pa} + m.bytes) return m.p + (pa - m.pa);
        violation("DMA outside of the memory");
        return nullptr;
    }

    void fetch(Channel& c) {
        const uint8_t* const d = mem(c.dda, 16);
        if (!d) return void(c.dcs &= ~1u);
        uint32_t w[4];
        std::memcpy(w, d, 16);
        c.dcm = w[0], c.dsa = w[1], c.dta = w[2], c.dtc = w[3] & 0xffffff;
        if (!(c.dcm & 1)) violation("descriptor without a link");
        if (!c.dtc) violation("empty descriptor");
        if ((c.dcm >> 8 & 7) != 4 || (c.dcm >> 12 & 15) != 10) violation("transfer unit or port width");
        c.dda = (c.dda & ~0xfffu) | (w[3] >> 24) << 4;
        c.fetched = true;
    }

    void pdma_write(uint32_t r, uint32_t v) {
        if (clkgr0 & 1u << 21) return violation("PDMA written with its clock off");
        if (r == 0x1000) return void(dmac = v);
        if (r == 0x100c) {
            for (uint32_t i = 0; i < 32; ++i)
                if (v >> i & 1) channel[i].rung = true, start(channel[i]);
            return;
        }
        if (r >= 0x400) return violation("PDMA register");
        Channel& c = channel[r / 32];
        if (r / 32 != 4 && r / 32 != 5) violation("a channel of others");
        if ((c.dcs & 1) && (r & 31) != 0x10) violation("channel changed while it runs");
        switch (r & 31) {
        case 0x08: c.dtc = v; break;
        case 0x0c: c.drt = v; break;
        case 0x10:
            if ((c.dcs & 1) && !(v & 1)) c.off_at = ns + 2'000, c.fetched = c.rung = false;
            c.dcs = v;
            start(c);
            break;
        case 0x18: c.dda = v; break;
        default: violation("PDMA channel register");
        }
    }
    void start(Channel& c) {
        if ((dmac & 0xd) != 1) return violation("PDMA is off");
        if (c.rung && (c.dcs & 1) && !c.fetched) fetch(c);
    }
    uint32_t pdma_read(uint32_t r) {
        if (r >= 0x400) return violation("PDMA register read"), 0;
        const Channel& c = channel[r / 32];
        return (r & 31) == 0x08 ? c.dtc : (r & 31) == 0x10 ? c.dcs | (ns < c.off_at ? 1u : 0u) : 0;
    }

    void serve(uint32_t i, bool to_device) {
        Channel& c = channel[i];
        if (!(c.dcs & 1) || !c.fetched) return;
        if (c.drt != (to_device ? 6u : 7u)) return violation("request type");
        if ((to_device ? c.dta : c.dsa) != kAic + 0x34) return violation("FIFO address of the DMA");
        if ((c.dcm >> 22 & 3) != (to_device ? 2u : 1u)) violation("which address moves");
        uint32_t& pa = to_device ? c.dsa : c.dta;
        uint8_t* const p = mem(pa, 32);
        if (!p) return void(c.dcs &= ~1u);
        for (uint32_t k = 0; k < 16; ++k) {
            int16_t s = 0;
            if (to_device) std::memcpy(&s, p + 2 * k, 2), tx.push_back(s);
            else s = rx[k], std::memcpy(p + 2 * k, &s, 2);
        }
        if (!to_device) rx.erase(rx.begin(), rx.begin() + 16);
        pa += 32;
        if (!--c.dtc) fetch(c);
    }

    void dma() {
        while ((aiccr & 1u << 14) && tx.size() <= (aicfr >> 16 & 31) * 2 && (channel[4].dcs & 1) && channel[4].fetched) {
            const size_t n = tx.size();
            serve(4, true);
            if (tx.size() == n) break;
        }
        while ((aiccr & 1u << 15) && rx.size() >= ((aicfr >> 24 & 15) + 1) * 2 && (channel[5].dcs & 1) && channel[5].fetched) {
            const size_t n = rx.size();
            serve(5, false);
            if (rx.size() == n) break;
        }
    }

    // --- Time ---
    void advance(uint64_t us) {
        const uint64_t to = ns + us * 1000;
        dma();
        for (;;) {
            const double p = replay_hz(), c = record_hz();
            if (!p) tx_next = 0;
            else if (!tx_next) tx_next = ns + static_cast<uint64_t>(1e9 / p);
            if (!c) rx_next = 0;
            else if (!rx_next) rx_next = ns + static_cast<uint64_t>(1e9 / c);
            const uint64_t at = tx_next && (!rx_next || tx_next <= rx_next) ? tx_next : rx_next;
            if (!at || at > to) break;
            ns = at;
            if (at == tx_next) replay_frame(), tx_next += static_cast<uint64_t>(1e9 / p);
            else record_frame(), rx_next += static_cast<uint64_t>(1e9 / c);
            dma();
        }
        ns = to;
    }

    uint32_t read(uint32_t a) {
        if (a >= kOst && a < kOst + 0x100) {
            advance(1);
            const uint64_t ticks = ns / 1000 * 3;
            return a == kOst + 0xe4 ? static_cast<uint32_t>(ticks) : a == kOst + 0xe8 ? static_cast<uint32_t>(ticks >> 32) : 0;
        }
        if (a == kEpll) return epll | ((epll & 1) && ns >= epll_lock ? 0x10u : 0);
        if (a == kI2scdr) return i2scdr | ((i2scdr & 1u << 29) && !(epll & 1) ? 1u << 28 : 0);
        if (a == kClkgr0) return clkgr0;
        if (a == kGpio + 0x400) return plugged ? 0 : 1u << 7;
        if (a >= kAic && a < kAic + 0x100) return aic_read(a - kAic);
        if (a >= kPdma && a < kPdma + 0x2000) return pdma_read(a - kPdma);
        return violation("read outside of the registers: " + std::to_string(a)), 0;
    }

    void write(uint32_t a, uint32_t v) {
        if (a == kEpll || a == kI2scdr) return clock_write(a, v);
        if (a == kClkgr0) return void(clkgr0 = v);
        if (a >= kGpio && a < kGpio + 0x600) return gpio_write(a - kGpio, v);
        if (a >= kAic && a < kAic + 0x100) return aic_write(a - kAic, v);
        if (a >= kPdma && a < kPdma + 0x2000) return pdma_write(a - kPdma, v);
        violation("write outside of the registers");
    }

    Soc() { codec_reset(); }
};

} // namespace model
