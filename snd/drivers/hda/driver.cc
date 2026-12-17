// Intel High Definition Audio (HDA) PCI controller driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/snd_drv.h"
#include "common/klog.h"
#include "common/mem.h"
#include "common/pci_client.h"
#include "common/vec.h"

// CORB/RIRB command rings, widget graph discovery and 16-bit stereo playback on the first output stream.

namespace snd {
namespace {

constexpr uintptr_t kHdaGcap      = 0x00;
constexpr uintptr_t kHdaGctl      = 0x08;
constexpr uintptr_t kHdaStatests  = 0x0E;
constexpr uintptr_t kHdaIntctl    = 0x20;
constexpr uintptr_t kHdaCorbLbase = 0x40;
constexpr uintptr_t kHdaCorbUbase = 0x44;
constexpr uintptr_t kHdaCorbWp    = 0x48;
constexpr uintptr_t kHdaCorbRp    = 0x4A;
constexpr uintptr_t kHdaCorbCtl   = 0x4C;
constexpr uintptr_t kHdaCorbSize  = 0x4E;
constexpr uintptr_t kHdaRirbLbase = 0x50;
constexpr uintptr_t kHdaRirbUbase = 0x54;
constexpr uintptr_t kHdaRirbWp    = 0x58;
constexpr uintptr_t kHdaRintCnt   = 0x5A;
constexpr uintptr_t kHdaRirbCtl   = 0x5C;
constexpr uintptr_t kHdaRirbSts   = 0x5D;
constexpr uintptr_t kHdaRirbSize  = 0x5E;

// Output Stream Descriptor offsets (relative to stream_base)
constexpr uintptr_t kSdCtl   = 0x00; // 24-bit (bytes 0..2), status at 0x03
constexpr uintptr_t kSdLpib  = 0x04;
constexpr uintptr_t kSdCbl   = 0x08;
constexpr uintptr_t kSdLvi   = 0x0C;
constexpr uintptr_t kSdFmt   = 0x12;
constexpr uintptr_t kSdBdpl  = 0x18;

constexpr uintptr_t kSdBdpu  = 0x1C;

constexpr uint32_t kSdReset = 1u << 0, kSdRun = 1u << 1, kSdTag = 1u << 20; // stream number 1

// What single controllers need in their config space, device 0: all of the vendor
struct HdaConfig {
    uint16_t vendor, device, reg;
    uint32_t mask, value;
};

constexpr HdaConfig kHdaConfig[] = {
    {0x1022, 0x780d, 0x40, 0x07u << 16, 0x02u << 16}, // AMD Hudson: snoop in byte 0x42, DMA sees cached memory
    {0x8086, 0, 0x44, 0x07u, 0},                      // Intel: traffic class 0 in TCSEL
    {0x8086, 0, 0x78, 1u << 11, 0},                   // and no reads past the CPU caches
};

// Codecs whose GPIO pins switch the amplifiers behind them on, by the vendor of the board
struct HdaAmpPins {
    uint32_t codec;
    uint16_t board;
    uint8_t  pins;
};

constexpr HdaAmpPins kHdaAmpPins[] = {
    {0x10134206, 0x106b, 1u << 1 | 1u << 3}, // CS4206 in Macs: headphones and speakers
    {0x10134208, 0x106b, 1u << 0},
};

// Bit of the rate in the capabilities of a converter and its code in the stream format
struct HdaRate {
    uint32_t rate, cap;
    uint16_t code;
};

constexpr HdaRate kHdaRates[] = {
    {8000, 1u << 0, 0x0500},  {11025, 1u << 1, 0x4300}, {16000, 1u << 2, 0x0200}, {22050, 1u << 3, 0x4100}, {32000, 1u << 4, 0x0a00},
    {44100, 1u << 5, 0x4000}, {48000, 1u << 6, 0x0000}, {88200, 1u << 7, 0x4800}, {96000, 1u << 8, 0x0800},
};
constexpr uint32_t kRate48 = 1u << 6;
constexpr uint16_t kHdaFmt16Stereo = 0x0011u;

struct [[gnu::packed]] HdaBdlEntry {
    uint64_t addr;
    uint32_t length;
    uint32_t ioc;
};
static_assert(sizeof(HdaBdlEntry) == 16);

constexpr uint32_t kRingBytes = 64u * 1024u;
constexpr uint32_t kMaxQueued = 40u * 1024u; // 213 ms at 48 kHz: what a program has written ahead of what is heard
constexpr uint32_t kLead = 1024u;            // the controller may have fetched this much behind its position
constexpr uint32_t kFillMs = 60u;            // a stream starts with this much, or this long after its first data
constexpr uint32_t kTailMs = 20u;            // silence played before it stops

struct HdaDmaMem {
    uint32_t    corb[256]; // each 128-byte aligned
    uint64_t    rirb[256];
    HdaBdlEntry bdl[2];
    uint8_t     pad[992];
    uint8_t     pcm[kRingBytes];
};
static_assert(sizeof(HdaDmaMem) == 4096u + kRingBytes && sizeof(HdaDmaMem) <= abi::kDmaAllocMaxPages * 4096u);

struct HdaAmpNode {
    uint8_t nid;
    uint8_t steps; // of 100 %
    uint8_t size;  // of a step in 0.25 dB
};

struct HdaDev : SndDev {
    uintptr_t  mmio = 0;
    uintptr_t  osd = 0;
    HdaDmaMem* dma = nullptr;
    uint64_t   dma_pa = 0;
    uint16_t   corb_mask = 0xFFu;
    uint16_t   rirb_mask = 0xFFu;
    uint16_t   corb_wp = 0;
    uint16_t   rirb_rp = 0;
    uint8_t    cad = 0;
    uint8_t    outputs = 0;
    usr::Vec<HdaAmpNode> amps{}; // of the volume
    usr::Vec<uint8_t> dacs{};
    uint32_t   rates = ~0u; // that all of them have
    uint16_t   rate_code = 0;
    uint32_t   write_pos = 0;
    uint32_t   played = 0; // position at the last look
    int32_t    queued = 0; // bytes written and not played, negative: silence played since
    uint32_t   silent = 0; // bytes of silence behind write_pos
    uint64_t   looked_us = 0, filled_us = 0;
    enum : uint8_t { kIdle, kFilling, kRunning } state = kIdle;

    uint32_t per_ms(uint32_t ms) const { return static_cast<uint32_t>(uint64_t{sample_rate} * 4u * ms / 1000u); }
    uint32_t ms(uint32_t bytes) const { return static_cast<uint32_t>(uint64_t{bytes} * 1000u / (sample_rate * 4u)) + 1u; }
};

inline void hda_mb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

inline uint8_t  r8(uintptr_t b, uintptr_t o)  { return *reinterpret_cast<volatile uint8_t*>(b + o); }
inline uint16_t r16(uintptr_t b, uintptr_t o) { return abi::le16_to_cpu(*reinterpret_cast<volatile uint16_t*>(b + o)); }
inline uint32_t r32(uintptr_t b, uintptr_t o) { return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(b + o)); }
inline void w8(uintptr_t b, uintptr_t o, uint8_t v)   { *reinterpret_cast<volatile uint8_t*>(b + o) = v; hda_mb(); }
inline void w16(uintptr_t b, uintptr_t o, uint16_t v) { *reinterpret_cast<volatile uint16_t*>(b + o) = abi::cpu_to_le16(v); hda_mb(); }
inline void w32(uintptr_t b, uintptr_t o, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(b + o) = abi::cpu_to_le32(v); hda_mb(); }

bool hda_verb(HdaDev* d, uint8_t cad, uint8_t nid, uint32_t verb, uint32_t param, uint32_t* out_resp) {
    const uint32_t cmd = (static_cast<uint32_t>(cad & 0x0Fu) << 28) |
                         (static_cast<uint32_t>(nid & 0x7Fu) << 20) |
                         ((verb <= 0x0Fu) ? ((verb << 16) | (param & 0xFFFFu))
                                          : ((verb << 8) | (param & 0xFFu)));
    d->corb_wp = static_cast<uint16_t>((d->corb_wp + 1u) & d->corb_mask);
    d->rirb_rp = r16(d->mmio, kHdaRirbWp) & d->rirb_mask; // past a late answer to an earlier command
    d->dma->corb[d->corb_wp] = abi::cpu_to_le32(cmd);
    hda_mb();
    w16(d->mmio, kHdaCorbWp, d->corb_wp);

    for (uint32_t spin = 0; spin < 200000u; ++spin) {
        const uint16_t rwp = r16(d->mmio, kHdaRirbWp) & d->rirb_mask;
        if (rwp != d->rirb_rp) {
            d->rirb_rp = static_cast<uint16_t>((d->rirb_rp + 1u) & d->rirb_mask);
            const uint64_t entry = abi::le64_to_cpu(*reinterpret_cast<volatile uint64_t*>(&d->dma->rirb[d->rirb_rp]));
            w8(d->mmio, kHdaRirbSts, 0x05u); // Clear RINTFL | RIRBOIS
            if (out_resp) *out_resp = static_cast<uint32_t>(entry & 0xFFFFFFFFULL);
            return true;
        }
    }
    return false;
}

struct HdaWidget {
    uint8_t  nid = 0;
    uint8_t  wtype = 0xFFu;
    uint32_t wcaps = 0;
    uint32_t pcaps = 0;
    uint32_t pcfg = 0;
    uint32_t out_amp_caps = 0;
    uint32_t in_amp_caps = 0;
    uint32_t conn_at = 0; // in the list of all connections
    uint32_t conn_len = 0;
};

constexpr uint32_t kWcapInAmp = 1u << 1, kWcapOutAmp = 1u << 2, kWcapOwnAmp = 1u << 3, kWcapConns = 1u << 8, kWcapDigital = 1u << 9,
                   kWcapPower = 1u << 10;

// The step without gain, as more may distort
uint8_t amp_steps(uint32_t caps) {
    const uint8_t steps = static_cast<uint8_t>(caps >> 8 & 0x7Fu), zero_db = static_cast<uint8_t>(caps & 0x7Fu);
    return zero_db && zero_db < steps ? zero_db : steps;
}

uint8_t amp_step_size(uint32_t caps) { return static_cast<uint8_t>((caps >> 16 & 0x7Fu) + 1u); }

void set_out_amp(HdaDev* d, uint8_t nid, uint32_t step) {
    (void)hda_verb(d, d->cad, nid, 0x03u, 0xB000u | step, nullptr); // left and right
}

// The volume is the square root of the amplitude, as it is heard: half of it is 12 dB less.
void set_volume_amp(HdaDev* d, const HdaAmpNode& a, uint32_t percent) {
    uint32_t down = 0; // in 0.25 dB
    for (uint32_t gain = 1u << 16, want = percent * percent * 65536u / 10000u; gain > want && down < 512u; ++down) gain = gain * 63676u >> 16;
    const uint32_t steps = (down + a.size / 2u) / a.size;
    set_out_amp(d, a.nid, !percent ? 0x80u : steps < a.steps ? a.steps - steps : 0u);
}

void hda_unmute_node(HdaDev* d, const HdaWidget& w, uint32_t conn_idx) {
    if (w.wcaps & kWcapPower) (void)hda_verb(d, d->cad, w.nid, 0x705u, 0u, nullptr);
    if (w.wcaps & kWcapOutAmp) set_out_amp(d, w.nid, amp_steps(w.out_amp_caps));
    if ((w.wcaps & kWcapInAmp) && conn_idx < 16u)
        (void)hda_verb(d, d->cad, w.nid, 0x03u, 0x7000u | conn_idx << 8 | amp_steps(w.in_amp_caps), nullptr);
}

// Routes every connected analog output of the codec to a converter. Generic: follows the widget graph of HDA 1.0a.
bool hda_setup_codec(HdaDev* d, uint8_t cad) {
    d->cad = cad;
    const auto param = [&](uint8_t nid, uint32_t id, uint32_t& v) { return hda_verb(d, cad, nid, 0xF00u, id, &v); };
    uint32_t sub = 0;
    if (!param(0u, 0x04u, sub)) return false;
    uint8_t afg = 0;
    for (uint32_t i = 0; i < (sub & 0xFFu) && !afg; ++i) {
        const uint8_t nid = static_cast<uint8_t>((sub >> 16) + i);
        uint32_t type = 0;
        if (param(nid, 0x05u, type) && (type & 0xFFu) == 0x01u) afg = nid;
    }
    if (!afg) return false;

    (void)hda_verb(d, cad, afg, 0x705u, 0u, nullptr); // D0
    uint32_t afg_out_amp = 0, afg_in_amp = 0, wsub = 0;
    (void)param(afg, 0x12u, afg_out_amp);
    (void)param(afg, 0x0Du, afg_in_amp);
    uint32_t afg_pcm = 0;
    (void)param(afg, 0x0Au, afg_pcm);
    if (!param(afg, 0x04u, wsub)) return false;

    usr::Vec<HdaWidget> widgets;
    usr::Vec<uint8_t> conns;
    if (!widgets.resize(wsub & 0xFFu)) return false;
    for (size_t i = 0; i < widgets.size(); ++i) {
        HdaWidget& w = widgets[i];
        w.nid = static_cast<uint8_t>((wsub >> 16) + i);
        if (!param(w.nid, 0x09u, w.wcaps)) continue;
        w.wtype = static_cast<uint8_t>(w.wcaps >> 20 & 0x0Fu);
        w.out_amp_caps = afg_out_amp, w.in_amp_caps = afg_in_amp;
        if ((w.wcaps & kWcapOutAmp) && (w.wcaps & kWcapOwnAmp)) (void)param(w.nid, 0x12u, w.out_amp_caps);
        if ((w.wcaps & kWcapInAmp) && (w.wcaps & kWcapOwnAmp)) (void)param(w.nid, 0x0Du, w.in_amp_caps);
        w.conn_at = static_cast<uint32_t>(conns.size());
        uint32_t clen = 0;
        if ((w.wcaps & kWcapConns) && param(w.nid, 0x0Eu, clen)) {
            const uint32_t bits = clen & 0x80u ? 16u : 8u, count = clen & 0x7Fu, range = 1u << (bits - 1u);
            uint32_t ent = 0, last = 0;
            for (uint32_t k = 0; k < count; ++k) {
                if (k % (32u / bits) == 0 && !hda_verb(d, cad, w.nid, 0xF02u, k, &ent)) break;
                const uint32_t raw = ent >> (k % (32u / bits) * bits) & (range * 2u - 1u), to = raw & 0x7Fu;
                if (raw & range) // all from the one before up to this one
                    for (uint32_t n = last + 1u; n < to; ++n) (void)conns.push(static_cast<uint8_t>(n));
                (void)conns.push(static_cast<uint8_t>(to));
                last = to;
            }
        }
        w.conn_len = static_cast<uint32_t>(conns.size()) - w.conn_at;
        if (w.wtype == 0x4u) {
            (void)param(w.nid, 0x0Cu, w.pcaps);
            (void)hda_verb(d, cad, w.nid, 0xF1Cu, 0u, &w.pcfg);
        }
    }
    if (conns.failed()) return false;

    const auto find_w = [&](uint8_t nid) -> const HdaWidget* {
        for (size_t i = 0; i < widgets.size(); ++i) {
            if (widgets[i].nid == nid) return &widgets[i];
        }
        return nullptr;
    };
    const auto is_dac = [](const HdaWidget& w) { return w.wtype == 0x0u && !(w.wcaps & kWcapDigital); };
    const auto start_dac = [&](const HdaWidget& w) {
        hda_unmute_node(d, w, 0);
        (void)hda_verb(d, cad, w.nid, 0x706u, 0x10u, nullptr); // stream 1, channel 0
        (void)hda_verb(d, cad, w.nid, 0x02u, kHdaFmt16Stereo, nullptr);
        uint32_t pcm = 0;
        if (!(w.wcaps & 1u << 4) || !param(w.nid, 0x0Au, pcm) || !pcm) pcm = afg_pcm; // format override
        d->rates &= pcm | kRate48;
        (void)d->dacs.push(w.nid);
    };
    // The volume is set at one place of a path only, the first behind the converter that has steps.
    const auto volume_at = [&](const HdaWidget& w) {
        const uint8_t steps = w.wcaps & kWcapOutAmp ? amp_steps(w.out_amp_caps) : 0u;
        if (!steps) return false;
        for (size_t i = 0; i < d->amps.size(); ++i) {
            if (d->amps[i].nid == w.nid) return true;
        }
        return d->amps.push(HdaAmpNode{w.nid, steps, amp_step_size(w.out_amp_caps)});
    };

    // Walks backwards from an output pin to the nearest analog converter.
    const auto route_pin = [&](const HdaWidget& pin) -> bool {
        struct Step { const HdaWidget* w; uint32_t conn; };
        Step path[4]{};
        const auto dfs = [&](auto&& self, const HdaWidget* cur, size_t depth) -> bool {
            if (depth >= 4u) return false;
            for (uint32_t ci = 0; ci < cur->conn_len; ++ci) {
                const HdaWidget* src = find_w(conns[cur->conn_at + ci]);
                if (!src) continue;
                bool cycle = false;
                for (size_t k = 0; k < depth; ++k) cycle |= path[k].w == src;
                if (cycle) continue;
                path[depth] = Step{cur, ci};
                if (is_dac(*src)) {
                    start_dac(*src);
                    bool volume = volume_at(*src);
                    for (size_t k = depth + 1u; k-- > 0;) {
                        const HdaWidget& node = *path[k].w;
                        if (node.conn_len > 1u && node.wtype != 0x2u)
                            (void)hda_verb(d, cad, node.nid, 0x701u, path[k].conn, nullptr);
                        hda_unmute_node(d, node, path[k].conn);
                        if (!volume) volume = volume_at(node);
                    }
                    const bool headphone = (pin.pcfg >> 20 & 0xFu) == 2u && (pin.pcaps & 1u << 3);
                    (void)hda_verb(d, cad, pin.nid, 0x707u, headphone ? 0xC0u : 0x40u, nullptr); // output, headphone amplifier
                    if (pin.pcaps & 1u << 16) (void)hda_verb(d, cad, pin.nid, 0x70Cu, 0x02u, nullptr); // external amplifier on
                    return true;
                }
                if ((src->wtype == 0x2u || src->wtype == 0x3u) && self(self, src, depth + 1u)) return true; // mixer, selector
            }
            return false;
        };
        return dfs(dfs, &pin, 0);
    };

    // Line outputs, speakers and headphones that are connected, else any connected output
    for (int pass = 0; pass < 2 && !d->outputs; ++pass) {
        for (size_t i = 0; i < widgets.size(); ++i) {
            const HdaWidget& w = widgets[i];
            if (w.wtype != 0x4u || (w.wcaps & kWcapDigital) || !(w.pcaps & 1u << 4) || w.pcfg >> 30 == 1u) continue;
            if ((pass || (w.pcfg >> 20 & 0xFu) <= 2u) && route_pin(w)) ++d->outputs;
        }
    }
    // Minimal virtual codecs have no connection lists.
    for (size_t i = 0; i < widgets.size() && !d->outputs; ++i) {
        if (is_dac(widgets[i])) start_dac(widgets[i]), (void)volume_at(widgets[i]), ++d->outputs;
    }
    uint32_t codec = 0, board = 0;
    if (param(0u, 0x00u, codec) && hda_verb(d, cad, afg, 0xF20u, 0u, &board)) {
        for (const HdaAmpPins& a : kHdaAmpPins) {
            if (a.codec != codec || a.board != board >> 16) continue;
            (void)hda_verb(d, cad, afg, 0x716u, a.pins, nullptr); // used
            (void)hda_verb(d, cad, afg, 0x717u, a.pins, nullptr); // as outputs
            (void)hda_verb(d, cad, afg, 0x715u, a.pins, nullptr); // that are high
        }
    }
    return d->outputs != 0 && !d->dacs.failed();
}

bool hda_set_volume(SndDev* self, uint8_t vol) {
    auto* d = static_cast<HdaDev*>(self);
    d->volume = vol > 100u ? 100u : vol;
    for (size_t i = 0; i < d->amps.size(); ++i) set_volume_amp(d, d->amps[i], d->volume);
    return true;
}

// Waits up to 100 ms of real time for the bits of a register
bool wait_bits(abi::IoRing& ring, uintptr_t base, uintptr_t reg, uint32_t mask, uint32_t want) {
    const uint64_t start = usr::clock_us(ring);
    for (;;) {
        if ((r32(base, reg) & mask) == want) return true;
        if (usr::clock_us(ring) - start > 100000u) return false;
        usr::sleep_ms(ring, 1);
    }
}

bool stream_stop(HdaDev* d, abi::IoRing& ring) {
    d->state = HdaDev::kIdle;
    w32(d->osd, kSdCtl, kSdTag);
    return wait_bits(ring, d->osd, kSdCtl, kSdRun, 0);
}

// Back to the start of a silent ring
bool stream_prepare(HdaDev* d, abi::IoRing& ring) {
    if (!stream_stop(d, ring)) return false;
    w32(d->osd, kSdCtl, kSdReset);
    if (!wait_bits(ring, d->osd, kSdCtl, kSdReset, kSdReset)) return false;
    w32(d->osd, kSdCtl, 0u);
    if (!wait_bits(ring, d->osd, kSdCtl, kSdReset, 0)) return false;
    __builtin_memset(d->dma->pcm, 0, kRingBytes);
    const uint64_t pcm = d->dma_pa + offsetof(HdaDmaMem, pcm), bdl = d->dma_pa + offsetof(HdaDmaMem, bdl);
    for (uint32_t i = 0; i < 2u; ++i)
        d->dma->bdl[i] = HdaBdlEntry{abi::cpu_to_le64(pcm + i * kRingBytes / 2u), abi::cpu_to_le32(kRingBytes / 2u), 0u};
    hda_mb();
    w32(d->osd, kSdCtl, kSdTag);
    w32(d->osd, kSdCbl, kRingBytes);
    w16(d->osd, kSdLvi, 1u);
    w16(d->osd, kSdFmt, static_cast<uint16_t>(kHdaFmt16Stereo | d->rate_code));
    w32(d->osd, kSdBdpl, static_cast<uint32_t>(bdl));
    w32(d->osd, kSdBdpu, static_cast<uint32_t>(bdl >> 32));
    d->write_pos = d->played = 0, d->queued = 0, d->silent = kRingBytes - kLead;
    return true;
}

// Takes what was played since the last look off the queue and puts silence in its place, as the controller goes round the ring
void stream_follow(HdaDev* d, abi::IoRing& ring) {
    const uint32_t at = r32(d->osd, kSdLpib) % kRingBytes;
    const uint64_t now = usr::clock_us(ring), due = (now - d->looked_us) * d->sample_rate / 250000u;
    uint64_t moved = (at + kRingBytes - d->played) % kRingBytes;
    if (due > moved + kRingBytes / 2u) moved += (due - moved + kRingBytes / 2u) / kRingBytes * kRingBytes; // whole rounds
    d->played = at, d->looked_us = now;
    const int64_t queued = static_cast<int64_t>(d->queued) - static_cast<int64_t>(moved);
    d->queued = queued < -static_cast<int64_t>(kRingBytes) ? -static_cast<int32_t>(kRingBytes) : static_cast<int32_t>(queued);

    const uint32_t want = kRingBytes - kLead - static_cast<uint32_t>(d->queued > 0 ? d->queued : 0);
    while (d->silent < want) {
        const uint32_t from = (d->write_pos + d->silent) % kRingBytes, left = want - d->silent;
        const uint32_t n = left < kRingBytes - from ? left : kRingBytes - from;
        __builtin_memset(d->dma->pcm + from, 0, n);
        d->silent += n;
    }
}

void stream_run(HdaDev* d, abi::IoRing& ring) {
    hda_mb();
    d->looked_us = usr::clock_us(ring);
    w32(d->osd, kSdCtl, kSdTag | kSdRun);
    d->state = HdaDev::kRunning;
}

// Sleeps while bytes are played; false when the position no longer moves
bool stream_wait(HdaDev* d, abi::IoRing& ring, uint32_t bytes) {
    const uint32_t before = d->played;
    for (uint32_t i = 0; i < 20u; ++i) {
        usr::sleep_ms(ring, d->ms(bytes));
        stream_follow(d, ring);
        if (d->played != before) return true;
    }
    (void)stream_stop(d, ring);
    return false;
}

int32_t hda_write_pcm(SndDev* self, abi::IoRing& ring, const void* pcm, size_t bytes) {
    auto* d = static_cast<HdaDev*>(self);
    const uint32_t size = static_cast<uint32_t>(bytes & ~size_t{3});
    if (!pcm || !size) return 0;
    if (d->state == HdaDev::kIdle) {
        if (!stream_prepare(d, ring)) return abi::kErrIo;
        d->state = HdaDev::kFilling, d->filled_us = usr::clock_us(ring);
    }
    const auto* src = static_cast<const uint8_t*>(pcm);
    const int32_t scale = d->amps.size() ? 100 : d->volume * d->volume / 100;
    for (uint32_t done = 0; done < size;) {
        if (d->state == HdaDev::kRunning) {
            stream_follow(d, ring);
            if (d->queued <= 0) {
                ++d->underruns;
                d->write_pos = (d->played + kLead) % kRingBytes, d->queued = kLead, d->silent = kRingBytes - 2u * kLead;
            }
        }
        const uint32_t room = d->queued < static_cast<int32_t>(kMaxQueued) ? kMaxQueued - static_cast<uint32_t>(d->queued) : 0u;
        const uint32_t want = size - done < kMaxQueued / 4u ? size - done : kMaxQueued / 4u;
        if (room < want) {
            if (d->state == HdaDev::kFilling) stream_run(d, ring);
            if (!stream_wait(d, ring, want - room)) return abi::kErrIo;
            continue;
        }
        uint32_t n = size - done < room ? size - done : room;
        if (n > kRingBytes - d->write_pos) n = kRingBytes - d->write_pos;
        uint8_t* dst = d->dma->pcm + d->write_pos;
        if (scale == 100) {
            __builtin_memcpy(dst, src + done, n);
        } else {
            for (uint32_t i = 0; i < n; i += 2u) {
                const int32_t v = static_cast<int16_t>(src[done + i] | src[done + i + 1u] << 8) * scale / 100;
                dst[i] = static_cast<uint8_t>(v), dst[i + 1u] = static_cast<uint8_t>(v >> 8);
            }
        }
        d->write_pos = (d->write_pos + n) % kRingBytes, d->queued += static_cast<int32_t>(n), done += n;
        d->silent = d->silent > n ? d->silent - n : 0u;
    }
    if (d->state == HdaDev::kFilling && d->queued >= static_cast<int32_t>(d->per_ms(kFillMs))) stream_run(d, ring);
    d->frames_played += size / 4u;
    return static_cast<int32_t>(size);
}

uint32_t hda_poll(SndDev* self, abi::IoRing& ring) {
    auto* d = static_cast<HdaDev*>(self);
    if (d->state == HdaDev::kIdle) return 0;
    if (d->state == HdaDev::kFilling) {
        const uint64_t us = usr::clock_us(ring) - d->filled_us;
        if (us < kFillMs * 1000u) return kFillMs - static_cast<uint32_t>(us / 1000u);
        stream_run(d, ring);
    }
    stream_follow(d, ring);
    const int32_t left = d->queued + static_cast<int32_t>(d->per_ms(kTailMs));
    if (left <= 0) return (void)stream_stop(d, ring), 0u;
    return d->ms(static_cast<uint32_t>(left));
}

uint32_t hda_set_rate(SndDev* self, abi::IoRing& ring, uint32_t rate) {
    auto* d = static_cast<HdaDev*>(self);
    const HdaRate* to = nullptr;
    for (const HdaRate& r : kHdaRates) {
        if ((d->rates & r.cap) && (r.rate == rate || (!to && r.cap == kRate48))) to = &r;
        if (to && to->rate == rate) break;
    }
    if (to->rate == d->sample_rate) return d->sample_rate;
    // What is queued plays at the old rate
    if (d->state == HdaDev::kFilling) stream_run(d, ring);
    while (d->state == HdaDev::kRunning) {
        stream_follow(d, ring);
        if (d->queued <= 0) (void)stream_stop(d, ring);
        else (void)stream_wait(d, ring, static_cast<uint32_t>(d->queued));
    }
    d->sample_rate = to->rate, d->rate_code = to->code;
    for (size_t i = 0; i < d->dacs.size(); ++i)
        (void)hda_verb(d, d->cad, d->dacs[i], 0x02u, kHdaFmt16Stereo | d->rate_code, nullptr);
    return d->sample_rate;
}

// Sizes and starts the command rings
void start_command_rings(HdaDev* d) {
    w32(d->mmio, kHdaIntctl, 0u);
    w8(d->mmio, kHdaCorbCtl, 0u);
    w8(d->mmio, kHdaRirbCtl, 0u);
    const auto size_ring = [&](uintptr_t reg, uint16_t& mask) { // 256, 16 or 2 entries
        const uint8_t cap = static_cast<uint8_t>(r8(d->mmio, reg) >> 4), code = cap & 4u ? 2u : cap & 2u ? 1u : 0u;
        mask = code == 2u ? 0xFFu : code ? 0x0Fu : 0x01u;
        w8(d->mmio, reg, code);
    };
    const uint64_t corb = d->dma_pa + offsetof(HdaDmaMem, corb), rirb = d->dma_pa + offsetof(HdaDmaMem, rirb);
    size_ring(kHdaCorbSize, d->corb_mask);
    w32(d->mmio, kHdaCorbLbase, static_cast<uint32_t>(corb));
    w32(d->mmio, kHdaCorbUbase, static_cast<uint32_t>(corb >> 32));
    w16(d->mmio, kHdaCorbWp, 0u);
    w16(d->mmio, kHdaCorbRp, 0x8000u); // reset of the read pointer, which some controllers do not report
    for (uint32_t spin = 0; spin < 1000u && !(r16(d->mmio, kHdaCorbRp) & 0x8000u); ++spin) {}
    w16(d->mmio, kHdaCorbRp, 0u);
    for (uint32_t spin = 0; spin < 1000u && (r16(d->mmio, kHdaCorbRp) & 0x8000u); ++spin) {}
    size_ring(kHdaRirbSize, d->rirb_mask);
    w32(d->mmio, kHdaRirbLbase, static_cast<uint32_t>(rirb));
    w32(d->mmio, kHdaRirbUbase, static_cast<uint32_t>(rirb >> 32));
    w16(d->mmio, kHdaRirbWp, 0x8000u);
    w16(d->mmio, kHdaRintCnt, 0xFFu);
    w8(d->mmio, kHdaRirbSts, 0x05u);
    w8(d->mmio, kHdaCorbCtl, 0x02u);
    w8(d->mmio, kHdaRirbCtl, 0x02u);
}

// nullptr when the device plays, else the reason why not
const char* hda_start(HdaDev* d, abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    for (const HdaConfig& c : kHdaConfig) {
        if (c.vendor != pinfo.vendor || (c.device && c.device != pinfo.device)) continue;
        abi::PciCfgWrite w{c.value, c.mask};
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&w), sizeof(w), abi::kDevMapPciCfgWrite, 223);
        q.aux[0] = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func), q.aux[1] = c.reg;
        if (usr::ring_call(ring, q) != 0) return "config space cannot be set";
    }
    const uint16_t gcap = r16(d->mmio, kHdaGcap);
    if (gcap == 0xFFFFu) return "registers do not answer";
    if (!(gcap >> 12)) return "no output streams";
    d->osd = d->mmio + 0x80u + (gcap >> 8 & 0x0Fu) * 0x20u;

    // The link is reset for 100 us at least, codecs report within 521 us after it
    if (r32(d->mmio, kHdaGctl) & 1u) w16(d->mmio, kHdaStatests, 0x7FFFu);
    w32(d->mmio, kHdaGctl, 0u);
    if (!wait_bits(ring, d->mmio, kHdaGctl, 1u, 0)) return "reset does not begin";
    usr::sleep_ms(ring, 1);
    w32(d->mmio, kHdaGctl, 1u);
    if (!wait_bits(ring, d->mmio, kHdaGctl, 1u, 1u)) return "reset does not end";
    usr::sleep_ms(ring, 2);
    const uint16_t codecs = r16(d->mmio, kHdaStatests) & 0x7FFFu;
    if (!codecs) return "no codec";

    uint64_t va = 0;
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, sizeof(HdaDmaMem), 0, 221);
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&d->dma_pa), sqe.aux[1] = reinterpret_cast<uintptr_t>(&va);
    sqe.aux[2] = gcap & 1u ? 0 : uint64_t{1} << 32; // 64-bit addresses
    if (usr::ring_call(ring, sqe) != 0) return "no DMA memory";
    d->dma = reinterpret_cast<HdaDmaMem*>(static_cast<uintptr_t>(va));

    start_command_rings(d);
    for (uint8_t cad = 0; cad < 15u; ++cad) {
        if ((codecs >> cad & 1u) && hda_setup_codec(d, cad)) return stream_prepare(d, ring) ? nullptr : "stream does not reset";
    }
    return "no analog output";
}

} // namespace

SndDev* probe_hda_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (abi::pci_bar_va(pinfo, 0) == 0 || pinfo.cls != abi::kPciClassMultimedia || pinfo.sub != abi::kPciSubHda) return nullptr;
    auto* d = usr::make<HdaDev>();
    if (!d) return nullptr;
    d->mmio = abi::pci_bar_va(pinfo, 0);
    const char* const why = hda_start(d, ring, pinfo);

    char row[8];
    usr::pci_format_bdf(row, abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func));
    usr::KlogLine log(ring);
    log.s("[snd] ").s(row).s(" ").x(pinfo.vendor, 4).s(":").x(pinfo.device, 4).s(" hda: ");
    if (why) {
        log.s(why);
        w32(d->mmio, kHdaGctl, 0u); // in reset nothing reads or writes memory
        if (d->dma && wait_bits(ring, d->mmio, kHdaGctl, 1u, 0))
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(d->dma), sizeof(HdaDmaMem), 0, 222));
        usr::destroy(d);
        return nullptr;
    }
    uint32_t id = 0;
    (void)hda_verb(d, d->cad, 0u, 0xF00u, 0u, &id);
    log.s("codec ").x(id >> 16, 4).s(":").x(id & 0xFFFFu, 4).s(", ").u(d->outputs).s(" outputs");
    d->name       = "hda";
    d->hw_present = true;
    d->write_pcm  = hda_write_pcm;
    d->set_volume = hda_set_volume;
    d->poll       = hda_poll;
    d->set_rate   = hda_set_rate;
    return d;
}

} // namespace snd
