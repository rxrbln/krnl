// Synopsys DesignWare USB 2.0 OTG (DWC2) as a host: buffer DMA, channels shared by all endpoints, split transactions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "common/hwio.h"
#include "common/klog.h"
#include "common/mem.h"
#include "core/usb.h"

// Registers: JZ4780 programming manual chapter 33, Linux drivers/usb/dwc2/hw.h. What a halted channel means and which
// core revisions differ: Linux drivers/usb/dwc2/hcd_intr.c.

namespace usb {
namespace {

constexpr uint32_t kGOtgCtl = 0x000u, kGAhbCfg = 0x008u, kGUsbCfg = 0x00Cu, kGRstCtl = 0x010u, kGIntSts = 0x014u, kGIntMsk = 0x018u;
constexpr uint32_t kGRxFSiz = 0x024u, kGNpTxFSiz = 0x028u, kGSnpsId = 0x040u, kGHwCfg2 = 0x048u, kGHwCfg3 = 0x04Cu, kGHwCfg4 = 0x050u;
constexpr uint32_t kGDFifoCfg = 0x05Cu, kHPtxFSiz = 0x100u, kPcgCtl = 0xE00u;
constexpr uint32_t kHCfg = 0x400u, kHFir = 0x404u, kHFNum = 0x408u, kHAInt = 0x414u, kHAIntMsk = 0x418u, kHPrt0 = 0x440u;
constexpr uint32_t kHChan = 0x500u, kHChanSize = 0x20u; // and in each channel:
constexpr uint32_t kHcChar = 0x00u, kHcSplt = 0x04u, kHcInt = 0x08u, kHcIntMsk = 0x0Cu, kHcTSiz = 0x10u, kHcDma = 0x14u;

constexpr uint32_t kOtgVbusValid = 3u << 2, kOtgHostHnp = 1u << 10;
constexpr uint32_t kAhbIrqOn = 1u << 0, kAhbDmaOn = 1u << 5;
constexpr uint32_t kUsbTimeoutMax = 7u, kUsbPhyIf16 = 1u << 3, kUsbUlpi = 1u << 4, kUsbPhyFs = 1u << 6, kUsbUlpiDdr = 1u << 7;
constexpr uint32_t kUsbSrpHnp = 3u << 8, kUsbPhyLpClock = 1u << 15, kUsbForceHost = 1u << 29, kUsbForceDev = 1u << 30;
constexpr uint32_t kRstCore = 1u << 0, kRstRxFlush = 1u << 4, kRstTxFlush = 1u << 5, kRstAllTx = 0x10u << 6;
constexpr uint32_t kRstCoreDone = 1u << 29, kRstAhbIdle = 1u << 31;
constexpr uint32_t kIntHostMode = 1u << 0, kIntSof = 1u << 3, kIntPort = 1u << 24, kIntChannel = 1u << 25, kIntDisconnect = 1u << 29;
constexpr uint32_t kHwDynamicFifo = 1u << 19, kHwDedicatedFifo = 1u << 25;

constexpr uint32_t kPortConnected = 1u << 0, kPortConnDetect = 1u << 1, kPortEnabled = 1u << 2, kPortEnChange = 1u << 3;
constexpr uint32_t kPortOverChange = 1u << 5, kPortReset = 1u << 8, kPortPower = 1u << 12;
constexpr uint32_t kPortChanges = kPortConnDetect | kPortEnChange | kPortOverChange, kPortW1c = kPortChanges | kPortEnabled;

constexpr uint32_t kChIn = 1u << 15, kChLowSpeed = 1u << 17, kChOddFrame = 1u << 29, kChDisable = 1u << 30, kChEnable = 1u << 31;
constexpr uint32_t kSplitOn = 1u << 31, kSplitComplete = 1u << 16;
constexpr uint32_t kPosMid = 0u << 14, kPosEnd = 1u << 14, kPosBegin = 2u << 14, kPosAll = 3u << 14;
constexpr uint32_t kDone = 1u << 0, kHalted = 1u << 1, kAhbErr = 1u << 2, kStall = 1u << 3, kNak = 1u << 4, kAck = 1u << 5;
constexpr uint32_t kNyet = 1u << 6, kXactErr = 1u << 7, kBabble = 1u << 8, kOverrun = 1u << 9, kToggleErr = 1u << 10;
constexpr uint32_t kSizPing = 1u << 31, kSizBytes = 0x7FFFFu;
constexpr uint32_t kData0 = 0u, kData2 = 1u, kData1 = 2u, kMData = 3u, kSetup = 3u;

constexpr uint8_t kControl = 0, kIsoc = 1, kBulk = 2, kIntr = 3; // HCCHAR.EPType
constexpr uint32_t kFrameMask = 0x3FFFu, kNoChannel = ~0u;
constexpr uint32_t kMaxErrors = 3, kNaksAtOnce = 3;
constexpr uint32_t kSplitBytes = 188;     // of a full speed packet in one microframe
constexpr uint32_t kSplitTimeout = 800;   // microframes a translator may answer NYET
constexpr uint32_t kShareMs = 2;          // time on the bus for an idle bulk endpoint while others wait for a channel
constexpr uint32_t kCtrlMax = 4096, kSetupRoom = 1024, kPage = 4096;

inline int32_t frames_from(uint32_t from, uint32_t to) { return static_cast<int32_t>((to - from) << 18) >> 18; }
inline uint32_t least(uint32_t a, uint32_t b) { return a < b ? a : b; }
inline uint32_t most(uint32_t a, uint32_t b) { return a > b ? a : b; }

// An endpoint and the transfer it runs. It holds a channel only for the transactions of that transfer.
struct Ep {
    Ep*       next = nullptr;
    UsbPipe*  pipe = nullptr;       // null for the control endpoint
    uint8_t   addr = 0, num = 0, type = kControl;
    UsbSpeed  speed = UsbSpeed::kFull;
    bool      in = false, split = false;
    uint8_t   tt_hub = 0, tt_port = 0;
    uint32_t  mps = 8, mult = 1;
    uint32_t  step = 0;             // (micro)frames between the packets of a periodic endpoint
    uint32_t  limit = 0;            // bytes a channel moves at once
    uintptr_t bounce = 0;           // for what the core cannot access in place
    uint64_t  bounce_pa = 0;

    bool      busy = false, failed = false;
    bool      stuck = false;        // after an error, until it is reset
    bool      timed = false;        // not before frame `due`
    bool      csplit = false, ping = false, ahb = false;
    bool      stopping = false, drop = false;
    uint32_t  pid = kData0, errors = 0, naks = 0;
    uintptr_t va = 0;
    uint64_t  pa = 0;
    uint32_t  len = 0, off = 0;
    uint32_t  chunk = 0, packets = 0; // on the channel
    uint32_t  ch = kNoChannel;
    uint32_t  due = 0, begun = 0;
    uint32_t  slot = 0;             // frame of the next isochronous packet

    bool high() const { return speed == UsbSpeed::kHigh; }
    bool periodic() const { return type == kIsoc || type == kIntr; }
};

struct Dwc2Hcd : UsbHcd {
    uintptr_t regs = 0;
    uint32_t  burst = 0;            // GAHBCFG.HBstLen of the bus
    bool      utmi16 = false;       // 16 bit UTMI+ whatever the core reports
    bool      own_vbus_valid = true; // VbusValid comes from the driver, not from the PHY
    uint32_t  max_bytes = 0, max_packets = 0, perio_words = 0;
    usr::Vec<Ep*> chan{};           // by channel, null when free
    uint32_t  lost = 0;             // channels that did not halt
    Ep*       eps = nullptr;
    Ep        ctl{};
    uintptr_t ctl_va = 0;
    uint64_t  ctl_pa = 0;
    uint8_t   tt_hub[128]{}, tt_port[128]{}; // by device address; entry 0 is the device being enumerated
    bool      high = false;         // the bus: frames are microframes
    bool      changed = false, event = false, raised = false;
    uint32_t  int_mask = 0, wake_ms = ~0u;

    uint32_t r(uint32_t off) const { return usr::mmio_le_r32(regs + off); }
    void     w(uint32_t off, uint32_t v) const { usr::mmio_le_w32(regs + off, v); }
    uint32_t cr(uint32_t c, uint32_t off) const { return r(kHChan + c * kHChanSize + off); }
    void     cw(uint32_t c, uint32_t off, uint32_t v) const { w(kHChan + c * kHChanSize + off, v); }
    uint32_t frame() const { return r(kHFNum) & kFrameMask; }
    uint32_t per_ms() const { return high ? 8u : 1u; }

    bool wait(uint32_t off, uint32_t mask, uint32_t value, uint32_t ms) const {
        for (uint32_t t = 0; t < 1000u + ms; ++t) {
            if ((r(off) & mask) == value) return true;
            if (t >= 1000u) usb_sleep_ms(*ring, 1u);
        }
        return false;
    }

    // --- Channels ---

    void start(Ep& e, uint32_t c, uint32_t now) {
        const uint32_t left = e.len - e.off, wire = (now + 1u) & kFrameMask;
        uint32_t pid = e.pid, tries = 1u, splt = 0u, bytes = 0u;
        e.packets = 1u;
        if (e.split) {
            uint32_t pos = kPosAll;
            if (e.in) {
                e.chunk = e.mps;
            } else if (!e.csplit) {
                e.chunk = least(left, e.type == kIsoc ? kSplitBytes : e.mps);
                if (e.type == kIsoc) pos = e.off ? (left > kSplitBytes ? kPosMid : kPosEnd) : left > kSplitBytes ? kPosBegin : kPosAll;
            }
            bytes = e.csplit && !e.in ? 0u : e.chunk;
            splt = kSplitOn | (e.csplit ? kSplitComplete : 0u) | pos | static_cast<uint32_t>(e.tt_hub) << 7 | e.tt_port;
            if (e.type == kIsoc) tries = 3u, pid = kData0;
        } else {
            bytes = least(left, e.limit);
            if (bytes) e.packets = (bytes + e.mps - 1u) / e.mps;
            if (e.in) bytes = left ? e.packets * e.mps : 0u;
            e.chunk = bytes;
            if (e.periodic()) tries = e.packets;
            if (e.type == kIsoc) {
                pid = !e.high() || e.packets == 1u ? kData0 : !e.in ? kMData : e.packets == 2u ? kData1 : kData2;
            }
        }
        if (e.bounce && !e.in && bytes) __builtin_memcpy(reinterpret_cast<void*>(e.bounce), reinterpret_cast<void*>(e.va + e.off), bytes);
        if (e.bounce) usb_dma_sync(this, e.bounce, bytes);
        cw(c, kHcInt, ~0u);
        cw(c, kHcIntMsk, kHalted | kAhbErr);
        cw(c, kHcSplt, splt);
        cw(c, kHcTSiz, (e.ping ? kSizPing : 0u) | pid << 29 | e.packets << 19 | bytes);
        cw(c, kHcDma, static_cast<uint32_t>((e.bounce ? e.bounce_pa : e.pa + e.off) + dma_offset));
        usr::dma_wmb();
        // The translator keeps the answer of a control split until it is asked for. An interrupt split has to be completed
        // within microframes, or the report is lost: FreeBSD dwc_otg.c:3318, raspberrypi/linux dwc_otg_hcd.c:1934.
        const uint32_t type = e.split && e.type == kIntr ? kControl : e.type;
        cw(c, kHcChar, e.mps | static_cast<uint32_t>(e.num) << 11 | (e.in ? kChIn : 0u) | (e.speed == UsbSpeed::kLow ? kChLowSpeed : 0u) |
                       type << 18 | tries << 20 | static_cast<uint32_t>(e.addr) << 22 |
                       (e.periodic() && (wire & 1u) ? kChOddFrame : 0u) | kChEnable);
        chan[c] = &e;
        e.ch = c;
        e.ping = false;
        if (e.csplit) return;
        e.begun = wire;
        e.timed = e.periodic();
        if (e.type == kIntr) e.due = (wire + e.step) & kFrameMask;
        if (e.type == kIsoc && !e.off) {
            // A late packet moves the ones after it only when a whole interval was missed.
            const uint32_t at = e.split ? wire & ~7u : frames_from(e.slot, wire) >= static_cast<int32_t>(e.step) ? wire : e.slot;
            e.slot = (at + e.step) & kFrameMask;
        }
    }

    // The channel halts later. Periodic ones without splits stop by themselves at the end of their frame.
    void stop_channel(Ep& e) {
        if (e.stopping) return;
        e.stopping = true;
        if (e.periodic() && !e.split) return;
        const uint32_t v = cr(e.ch, kHcChar);
        if (v & kChEnable) cw(e.ch, kHcChar, v | kChDisable);
    }

    // --- Transfers ---

    void load(Ep& e) {
        UsbPipe* const p = e.pipe;
        if (e.busy || e.stuck || p->done == p->tail) return;
        const UsbXfer& x = p->slot(p->done);
        e.busy = true;
        e.len = x.buf == kNoBuf ? 0u : x.len;
        e.off = e.errors = e.naks = 0u;
        e.va = x.buf == kNoBuf ? 0u : reinterpret_cast<uintptr_t>(p->data(x.buf));
        e.pa = x.buf == kNoBuf ? 0u : p->data_pa(x.buf);
        if (e.type != kIsoc) return;
        const uint32_t next = (frame() + 1u) & kFrameMask;
        const int32_t ahead = frames_from(next, e.slot), step = static_cast<int32_t>(e.step);
        if (ahead > step || ahead < -step) e.slot = next;
        e.due = e.slot;
        e.timed = true;
    }

    void finish(Ep& e, bool ok) {
        e.busy = e.csplit = false;
        e.timed = e.timed && e.type == kIntr;
        e.failed = !ok;
        if (!e.pipe) return;
        UsbXfer& x = e.pipe->slot(e.pipe->done);
        x.len = ok ? least(e.off, e.len) : 0u;
        x.state = ok ? XferState::kDone : XferState::kError;
        ++e.pipe->done;
        e.stuck = !ok;
        load(e);
    }

    void moved(Ep& e, uint32_t bytes, uint32_t packets) {
        e.off += bytes;
        if (packets & 1u) e.pid = e.pid == kData0 ? kData1 : kData0;
        if (packets) e.errors = e.naks = 0u;
    }

    void complete(Ep& e, uint32_t bytes) {
        const bool filled = bytes >= e.chunk;
        if (e.in && e.bounce && bytes) {
            usb_dma_sync(this, e.bounce, bytes);
            __builtin_memcpy(reinterpret_cast<void*>(e.va + e.off), reinterpret_cast<void*>(e.bounce), least(bytes, e.len - e.off));
        }
        moved(e, bytes, e.in ? bytes / e.mps + (filled && bytes ? 0u : 1u) : e.packets);
        e.csplit = false;
        if (e.off > e.len) finish(e, false); // more than asked for
        else if (e.off == e.len || (e.in && !filled)) finish(e, true);
    }

    void again(Ep& e, bool ping) {
        e.csplit = false;
        e.ping = ping;
        if (++e.errors >= kMaxErrors) finish(e, false);
    }

    void refused(Ep& e, uint32_t now) {
        e.csplit = false;
        e.errors = 0u;
        // Interrupt endpoints wait for their next interval, others are asked again at once only a few times.
        if (++e.naks < kNaksAtOnce || e.periodic() || (e.type == kControl && e.in)) return;
        e.timed = true;
        e.due = (now + per_ms()) & kFrameMask;
    }

    void isoc_halted(Ep& e, uint32_t why, uint32_t siz, uint32_t now) {
        const bool bad = (why & (kStall | kXactErr | kBabble | kOverrun | kToggleErr)) != 0u;
        const uint32_t got = e.chunk - least(siz & kSizBytes, e.chunk);
        auto lose = [&] {
            e.off = 0u;
            finish(e, true);
        };
        if (bad || !(why & (kDone | kAck | kNyet))) return lose();
        if (!e.split) {
            if (!(why & kDone)) return lose();
            if (e.in && e.bounce && got) {
                usb_dma_sync(this, e.bounce, got);
                __builtin_memcpy(reinterpret_cast<void*>(e.va), reinterpret_cast<void*>(e.bounce), least(got, e.len));
            }
            e.off = e.in ? got : e.len;
            return finish(e, true);
        }
        e.timed = true;
        if (!e.in) {
            e.off += e.chunk;
            if (e.off >= e.len) return finish(e, true);
            e.due = (e.begun + 1u) & kFrameMask; // the parts are sent in consecutive microframes
            return;
        }
        if (!e.csplit) {
            e.csplit = true;
            e.due = (e.begun + 2u) & kFrameMask;
            return;
        }
        if (why & kDone) {
            const uint32_t n = least(got, e.len - e.off);
            if (n) {
                usb_dma_sync(this, e.bounce, n);
                __builtin_memcpy(reinterpret_cast<void*>(e.va + e.off), reinterpret_cast<void*>(e.bounce), n);
            }
            e.off += n;
            if (((siz >> 29) & 3u) != kMData || e.off == e.len) return finish(e, true);
        }
        // Starts, then one microframe more than the packet takes on the slow bus
        const int32_t last = static_cast<int32_t>(3u + (e.mps + kSplitBytes - 1u) / kSplitBytes);
        if (frames_from(e.begun, now) + 1 > last) return lose();
        e.due = (now + 1u) & kFrameMask;
    }

    void halted(Ep& e, uint32_t why) {
        const uint32_t siz = cr(e.ch, kHcTSiz), now = frame();
        const uint32_t left = (siz >> 19) & 0x3FFu, sent = e.packets - least(left, e.packets);
        chan[e.ch] = nullptr;
        e.ch = kNoChannel;
        const bool stopped = e.stopping;
        e.stopping = false;
        if (e.drop) {
            e.busy = e.csplit = false;
            return;
        }
        if (e.ahb || (why & kAhbErr)) {
            e.ahb = false;
            return finish(e, false);
        }
        if (e.type == kIsoc) return isoc_halted(e, why, siz, now);
        if (!(why & kDone) && (why & (kStall | kBabble))) return finish(e, false);
        const bool bad = (why & (kXactErr | kToggleErr)) != 0u;
        if (e.split) {
            if (bad && !(why & kDone)) return again(e, false);
            if (!e.csplit) {
                if (why & (kDone | kAck)) e.csplit = true, e.begun = now;
                else if (why & kNak) refused(e, now);
                else if (!stopped) again(e, false);
            } else if ((why & kDone) || (!e.in && (why & kAck))) {
                complete(e, e.in ? e.chunk - least(siz & kSizBytes, e.chunk) : e.chunk);
            } else if (why & kNak) {
                refused(e, now);
            } else if (!(why & (kNyet | kAck)) || frames_from(e.begun, now) > static_cast<int32_t>(kSplitTimeout)) {
                again(e, false);
            }
            return;
        }
        const bool out = !e.in && e.high() && !e.periodic();
        if (why & kDone) {
            complete(e, e.in ? e.chunk - least(siz & kSizBytes, e.chunk) : e.chunk);
            e.ping = out && (why & kNyet);
            return;
        }
        // Packets, not bytes: those are counted when they leave the memory.
        moved(e, least(sent * e.mps, e.chunk), sent);
        if (bad) {
            if (out && (why & (kNyet | kNak | kAck))) e.errors = 0u;
            again(e, out);
        } else if (why & kNyet) {
            e.ping = out;
        } else if (why & kNak) {
            refused(e, now);
            e.ping = out;
        } else if (e.type == kIntr) {
            e.due = (now + 1u) & kFrameMask; // missed its frame
        } else if (!stopped && !(why & kAck)) {
            again(e, out);
        }
    }

    // --- Schedule ---

    // (Micro)frames until the endpoint may go on; 0 = now
    uint32_t waits(Ep& e, uint32_t now) {
        if (!e.timed || (e.csplit && e.type != kIsoc)) return 0u;
        const uint32_t wire = (now + 1u) & kFrameMask;
        const int32_t w = frames_from(e.type == kIsoc ? wire : now, e.due);
        if (w > static_cast<int32_t>(e.step + 2u * per_ms())) return 0u; // the counter has gone round
        if (w > 0) return static_cast<uint32_t>(w);
        if (e.type != kIsoc || !e.split || e.csplit || e.off) return 0u;
        // The slow bus has to be done with the packet before its frame ends.
        const uint32_t parts = (e.mps + kSplitBytes - 1u) / kSplitBytes, last = e.in ? 3u : parts < 6u ? 6u - parts : 0u;
        if ((wire & 7u) <= last) return 0u;
        e.due = ((wire | 7u) + 1u) & kFrameMask;
        return 8u - (wire & 7u);
    }

    void to_end(Ep& e) {
        Ep** at = &eps;
        while (*at != &e) at = &(*at)->next;
        *at = e.next;
        while (*at) at = &(*at)->next;
        *at = &e;
        e.next = nullptr;
    }

    // Bulk endpoints without data keep their channel until others need it.
    void make_room(uint32_t now, bool urgent) {
        Ep* idle = nullptr;
        uint32_t oldest = urgent ? 0u : kShareMs * per_ms();
        for (Ep* e : chan) {
            if (!e || e->type != kBulk || e->split) continue;
            if (e->stopping) return;
            const uint32_t age = (now - e->begun) & kFrameMask;
            if (age < oldest || !(cr(e->ch, kHcInt) & kNak)) continue;
            idle = e;
            oldest = age;
        }
        if (idle) stop_channel(*idle);
    }

    bool schedule() {
        bool any = false;
        uint32_t c = 0;
        const uint32_t now = frame(), units = per_ms();
        const bool up = (r(kHPrt0) & kPortEnabled) != 0u;
        wake_ms = ~0u;
        bool sof = false;
        for (uint32_t pass = 0; pass < 3u; ++pass) {
            for (Ep *e = eps, *next; e; e = next) {
                next = e->next;
                if (!e->busy || e->ch != kNoChannel || (e->type == kIsoc ? 0u : e->type == kBulk ? 2u : 1u) != pass) continue;
                if (!up) {
                    finish(*e, false);
                    continue;
                }
                const uint32_t w = waits(*e, now);
                if (!w) {
                    if (e->type == kIsoc && e->split && !e->in && e->off && frames_from(e->begun, now) > 0) {
                        e->off = 0u; // too late for the next part
                        finish(*e, true);
                        next = e;
                        continue;
                    }
                    while (c < chan.size() && (chan[c] || (lost >> c & 1u))) ++c;
                    if (c < chan.size()) {
                        start(*e, c, now);
                        if (e->type == kBulk) to_end(*e);
                        any = true;
                        continue;
                    }
                    make_room(now, pass < 2u);
                    wake_ms = 1u;
                    continue;
                }
                // A timer is good enough where the packet may be late, the others count frames.
                const bool relaxed = high && e->step >= 8u;
                const int32_t slack = e->type != kIsoc ? (high && (relaxed || !e->step) ? 8 : 0)
                                    : e->csplit || e->off || !relaxed ? -1 : e->split ? 3 : 4;
                const uint32_t ms = least((w + units - 1u) / units, static_cast<uint32_t>(static_cast<int32_t>(w) + slack) / units);
                if (ms) wake_ms = least(wake_ms, ms);
                else sof = true;
            }
        }
        if (irq_id && sof != ((int_mask & kIntSof) != 0u)) {
            int_mask ^= kIntSof;
            if (sof) w(kGIntSts, kIntSof);
            w(kGIntMsk, int_mask);
        } else if (!irq_id && sof) {
            wake_ms = 1u;
        }
        return any;
    }

    void run() {
        for (uint32_t round = 0; round < 8u; ++round) {
            for (uint32_t bits = r(kHAInt); bits; bits &= bits - 1u) {
                const uint32_t c = static_cast<uint32_t>(__builtin_ctz(bits));
                if (c >= chan.size()) break;
                const uint32_t why = cr(c, kHcInt);
                cw(c, kHcInt, why);
                raised = true;
                Ep* const e = chan[c];
                if (!e) {
                    if (why & kHalted) lost &= ~(1u << c);
                } else if (why & kHalted) {
                    halted(*e, why);
                } else if (why & kAhbErr) {
                    e->ahb = true;
                    stop_channel(*e);
                }
            }
            if (!schedule() || !r(kHAInt)) return;
        }
    }

    // Takes the transfer off its channel; nothing of it is reported.
    void abort(Ep& e) {
        if (e.ch != kNoChannel) {
            e.drop = true;
            stop_channel(e);
            for (uint32_t t = 0; e.ch != kNoChannel && t < 2000u + 20u; ++t) {
                run();
                if (e.ch == kNoChannel) break;
                if (t < 2000u) usb_delay(*ring, 1u); else usb_sleep_ms(*ring, 1u);
            }
            if (e.ch != kNoChannel) { // the core is reset before the next device is used
                lost |= 1u << e.ch;
                chan[e.ch] = nullptr;
                e.ch = kNoChannel;
            }
        }
        e.busy = e.drop = e.stopping = e.csplit = e.timed = e.ping = e.ahb = false;
    }

    // --- Port ---

    void look_at_port() {
        const uint32_t p = r(kHPrt0), what = p & kPortChanges;
        if (what) w(kHPrt0, (p & ~kPortW1c) | what);
        const bool off = !(p & kPortConnected) || ((what & kPortEnChange) && !(p & kPortEnabled));
        if ((what & kPortConnDetect) || (what && off)) changed = event = true;
        if (!off) return;
        for (Ep* e : chan) if (e) stop_channel(*e); // the transfers fail in schedule()
    }

    // --- Core ---

    bool core_reset() const {
        if (!wait(kGRstCtl, kRstAhbIdle, kRstAhbIdle, 100u)) return false;
        w(kGRstCtl, kRstCore);
        if ((r(kGSnpsId) & 0xFFFFu) >= 0x420Au) {
            if (!wait(kGRstCtl, kRstCoreDone, kRstCoreDone, 100u)) return false;
            w(kGRstCtl, kRstCoreDone);
        } else if (!wait(kGRstCtl, kRstCore, 0u, 100u)) {
            return false;
        }
        return wait(kGRstCtl, kRstAhbIdle, kRstAhbIdle, 100u);
    }

    // Two of the largest packets each, one with its status per channel in the receive FIFO, where the memory allows it:
    // Linux hcd.c dwc2_calculate_dynamic_fifo(). The sizes after a reset are the limits of the core.
    void size_fifos() {
        const uint32_t rx_max = r(kGRxFSiz) & 0xFFFFu, np_max = r(kGNpTxFSiz) >> 16, per_max = r(kHPtxFSiz) >> 16;
        perio_words = per_max;
        if (!(r(kGHwCfg2) & kHwDynamicFifo)) return;
        const uint32_t total = r(kGHwCfg3) >> 16, channels = static_cast<uint32_t>(chan.size());
        uint32_t rx = 2u * (1024u / 4u + 2u) + channels, np = 2u * 512u / 4u, per = 3u * 1024u / 4u;
        if (total >= rx + np + per) {
            const uint32_t spare = total - rx - np - per;
            rx += spare / 2u;
            np += spare / 4u;
            per += spare / 4u;
        } else if (total >= 1024u / 4u + 2u + channels + 512u / 4u + 1024u / 4u) {
            np = 512u / 4u;
            per = 1024u / 4u;
            rx = total - np - per;
        } else { // a full speed core
            rx = total / 2u;
            np = per = total / 4u;
        }
        if (rx_max) rx = least(rx, rx_max);
        if (np_max) np = least(np, np_max);
        if (per_max) per = least(per, per_max);
        w(kGRxFSiz, rx);
        w(kGNpTxFSiz, np << 16 | rx);
        w(kHPtxFSiz, per << 16 | (rx + np));
        if ((r(kGHwCfg4) & kHwDedicatedFifo) && (r(kGSnpsId) & 0xFFFFu) >= 0x291Au) {
            w(kGDFifoCfg, (r(kGDFifoCfg) & 0xFFFFu) | (rx + np + per) << 16);
        }
        perio_words = per;
    }

    bool init() {
        const uint32_t hw2 = r(kGHwCfg2), hw3 = r(kGHwCfg3), phy = hw2 >> 6 & 3u;
        const bool full_speed = !phy;
        w(kGAhbCfg, 0u);
        if (!core_reset()) return false;
        uint32_t cfg = r(kGUsbCfg) & ~(kUsbPhyIf16 | kUsbUlpi | kUsbUlpiDdr | kUsbPhyFs | kUsbSrpHnp | kUsbPhyLpClock | kUsbForceDev);
        if (full_speed) cfg |= kUsbPhyFs;
        else if (phy == 2u) cfg |= kUsbUlpi;
        else if (utmi16 || (r(kGHwCfg4) >> 14 & 3u)) cfg |= kUsbPhyIf16;
        w(kGUsbCfg, cfg | kUsbForceHost | kUsbTimeoutMax);
        if (!core_reset()) return false; // takes over the PHY selection
        if (!wait(kGIntSts, kIntHostMode, kIntHostMode, 200u)) return false;

        w(kPcgCtl, 0u);
        w(kHCfg, (r(kHCfg) & ~7u) | (full_speed ? 1u << 2 | 1u : 0u)); // 48 MHz for a full speed PHY
        size_fifos();
        w(kGOtgCtl, (r(kGOtgCtl) & ~kOtgHostHnp) | (own_vbus_valid ? kOtgVbusValid : 0u));
        w(kGRstCtl, kRstTxFlush | kRstAllTx);
        (void)wait(kGRstCtl, kRstTxFlush, 0u, 10u);
        w(kGRstCtl, kRstRxFlush);
        (void)wait(kGRstCtl, kRstRxFlush, 0u, 10u);
        for (Ep* e = eps; e; e = e->next) {
            if (e->ch == kNoChannel) continue;
            chan[e->ch] = nullptr;
            e->ch = kNoChannel;
            finish(*e, false);
        }
        for (uint32_t c = 0; c < chan.size(); ++c) {
            cw(c, kHcIntMsk, 0u);
            cw(c, kHcInt, ~0u);
        }
        lost = 0u;
        // The upper limits are those of the BCM2835: Linux params.c:17
        max_bytes = least((1u << ((hw3 & 15u) + 11u)) - 1u, 65535u);
        max_packets = least((1u << ((hw3 >> 4 & 7u) + 4u)) - 1u, 511u);

        w(kGIntSts, ~0u);
        w(kHAIntMsk, (1u << chan.size()) - 1u);
        w(kGIntMsk, int_mask);
        w(kGAhbCfg, kAhbDmaOn | burst | (irq_id ? kAhbIrqOn : 0u));
        w(kHPrt0, (r(kHPrt0) & ~kPortW1c) | kPortPower);
        usb_sleep_ms(*ring, 20u);
        return true;
    }

    // PHY clocks in a frame: Linux hcd.c dwc2_calc_frame_interval()
    void set_frame_interval() const {
        const uint32_t cfg = r(kGUsbCfg), mhz = cfg & kUsbPhyFs ? 48u : cfg & kUsbPhyIf16 ? 30u : 60u;
        w(kHFir, (r(kHFir) & ~0xFFFFu) | ((high ? 125u : 1000u) * mhz - 1u));
    }

    void set_endpoint(Ep& e, uint8_t addr, UsbSpeed speed, uint8_t num, uint32_t max_pkt) const {
        e.addr = addr;
        e.speed = speed;
        e.num = num;
        e.mps = max_pkt & 0x7FFu;
        e.tt_hub = tt_hub[addr & 0x7Fu];
        e.tt_port = tt_port[addr & 0x7Fu];
        e.split = high && speed != UsbSpeed::kHigh && e.tt_hub;
        e.limit = least(max_bytes / most(e.mps, 1u), max_packets) * e.mps;
    }

    // One stage of a control transfer; the bytes moved, or -1
    int32_t stage(uint32_t pid, bool in, uint32_t at, uint32_t len) {
        ctl.in = in;
        ctl.pid = pid;
        ctl.va = ctl_va + at;
        ctl.pa = ctl_pa + at;
        ctl.len = len;
        ctl.off = ctl.errors = ctl.naks = 0u;
        ctl.ping = ctl.timed = false;
        usb_dma_sync(this, ctl.va, len);
        ctl.busy = true;
        for (uint32_t t = 0; t < 4096u + 500u; ++t) {
            run();
            if (!ctl.busy) break;
            if (t < 4096u) usb_delay(*ring, 1u); else usb_sleep_ms(*ring, 10u);
            // Every transaction ends in some answer or a timeout of the core.
            if (t == 4096u + 10u && ctl.ch != kNoChannel && !cr(ctl.ch, kHcInt)) break;
        }
        if (ctl.busy) {
            abort(ctl);
            return -1;
        }
        if (ctl.failed) return -1;
        if (in) usb_dma_sync(this, ctl.va, ctl.off);
        return static_cast<int32_t>(ctl.off);
    }
};

inline Dwc2Hcd* self(UsbHcd* h) { return static_cast<Dwc2Hcd*>(h); }
inline Ep* ep_of(const UsbPipe* p) { return reinterpret_cast<Ep*>(p->hc_va); }

int32_t dwc2_control_xfer(UsbHcd* hcd, uint8_t addr, UsbSpeed speed, uint16_t max_pkt, const SetupPacket& setup, void* data, uint16_t len) {
    auto* d = self(hcd);
    if (len > hcd->max_ctrl || !max_pkt || addr > 127u || (len && !data)) return -1;
    const bool in = (setup.bmRequestType & 0x80u) != 0u;
    d->set_endpoint(d->ctl, addr, speed, 0u, max_pkt);
    __builtin_memcpy(reinterpret_cast<void*>(d->ctl_va), &setup, sizeof(setup));
    if (d->stage(kSetup, false, 0u, sizeof(setup)) < 0) return -1;
    int32_t got = 0;
    if (len) {
        auto* const page = reinterpret_cast<void*>(d->ctl_va + kSetupRoom);
        if (!in) __builtin_memcpy(page, data, len);
        got = d->stage(kData1, in, kSetupRoom, len);
        if (got < 0) return -1;
        if (in) __builtin_memcpy(data, page, static_cast<uint32_t>(got));
    }
    if (d->stage(kData1, !len || !in, kSetupRoom, 0u) < 0) return -1;
    if (setup.bmRequestType == 0x00u && setup.bRequest == kReqSetAddress) {
        const uint32_t a = abi::le16_to_cpu(setup.wValue) & 0x7Fu;
        d->tt_hub[a] = d->tt_hub[0];
        d->tt_port[a] = d->tt_port[0];
    }
    return got;
}

bool dwc2_hub_child_attach(UsbHcd* hcd, uint8_t hub_addr, uint8_t hub_port, uint8_t /*ports*/, UsbSpeed speed) {
    auto* d = self(hcd);
    const uint32_t hub = hub_addr & 0x7Fu;
    // Below a full speed hub the translator is the one the hub itself is behind.
    const bool split = d->high && speed != UsbSpeed::kHigh, inherit = split && d->tt_hub[hub];
    d->tt_hub[0]  = !split ? 0u : inherit ? d->tt_hub[hub] : hub_addr;
    d->tt_port[0] = !split ? 0u : inherit ? d->tt_port[hub] : hub_port;
    return true;
}

bool dwc2_pipe_open(UsbHcd* hcd, UsbPipe* p) {
    auto* d = self(hcd);
    if (!p->ep_num || p->ep_num > 15u || p->dev_addr > 127u || !(p->max_pkt & 0x7FFu)) return false;
    auto* e = usr::make<Ep>();
    if (!e) return false;
    d->set_endpoint(*e, p->dev_addr, p->speed, p->ep_num, p->max_pkt);
    e->pipe = p;
    e->in = p->is_in;
    e->type = p->is_isoc ? kIsoc : p->is_intr ? kIntr : kBulk;
    bool ok = true;
    if (e->periodic()) {
        const uint32_t power = p->interval ? least(p->interval - 1u, 11u) : 0u, unit = d->high && !e->high() ? 8u : 1u;
        if (e->high()) e->mult = least((p->max_pkt >> 11 & 3u) + 1u, 3u);
        e->step = e->high() || p->is_isoc ? 1u << power : most(p->interval, 1u);
        e->step = least(e->step * unit, 2048u);
        e->limit = e->mps * e->mult;
        ok = e->in || !d->perio_words || least(e->mps, e->split ? kSplitBytes : ~0u) <= d->perio_words * 4u;
    }
    // Received packets are written completely, and transfers start at multiples of four bytes.
    if ((e->in && ((p->is_isoc && e->split) || p->buf_size % e->mps)) || (e->mps & 3u) || (p->buf_size & 3u)) {
        const uint32_t size = most(kPage / e->mps * e->mps, e->mps * e->mult);
        e->limit = least(e->limit, size);
        e->bounce = usb_dma_alloc(*hcd->ring, size, &e->bounce_pa, hcd->dma_limit);
        ok = ok && e->bounce;
    }
    if (!ok) {
        if (e->bounce) usb_dma_free(e->bounce);
        usr::destroy(e);
        return false;
    }
    e->next = d->eps;
    d->eps = e;
    p->hc_va = reinterpret_cast<uintptr_t>(e);
    return true;
}

void dwc2_pipe_queue(UsbHcd* hcd, UsbPipe* p, uint32_t /*n*/) {
    Ep& e = *ep_of(p);
    if (e.busy || e.stuck) return;
    self(hcd)->load(e);
    self(hcd)->run();
}

void dwc2_pipe_poll(UsbHcd* hcd, UsbPipe* /*p*/) { self(hcd)->run(); }

bool dwc2_pipe_reset(UsbHcd* hcd, UsbPipe* p) {
    Ep& e = *ep_of(p);
    e.stuck = true; // nothing starts meanwhile
    self(hcd)->abort(e);
    e.stuck = false;
    e.pid = kData0;
    return true;
}

void dwc2_pipe_close(UsbHcd* hcd, UsbPipe* p) {
    auto* d = self(hcd);
    Ep* const e = ep_of(p);
    if (!e) return;
    e->stuck = true;
    d->abort(*e);
    for (Ep** at = &d->eps; *at; at = &(*at)->next) {
        if (*at != e) continue;
        *at = e->next;
        break;
    }
    if (e->bounce) usb_dma_free(e->bounce);
    usr::destroy(e);
    p->hc_va = 0;
}

bool dwc2_port_connected(UsbHcd* hcd, uint8_t port) { return !port && (self(hcd)->r(kHPrt0) & kPortConnected); }

bool dwc2_port_changed(UsbHcd* hcd, uint8_t port) {
    if (port) return false;
    auto* d = self(hcd);
    d->look_at_port();
    const bool was = d->changed;
    d->changed = false;
    return was;
}

bool dwc2_ports_event(UsbHcd* hcd) {
    const bool was = self(hcd)->event;
    self(hcd)->event = false;
    return was;
}

bool dwc2_port_reset(UsbHcd* hcd, uint8_t port, UsbSpeed* out_speed) {
    auto* d = self(hcd);
    if (d->lost && !d->init()) return false;
    if (!dwc2_port_connected(hcd, port)) return false;
    d->look_at_port();
    const bool was = d->changed;
    d->tt_hub[0] = d->tt_port[0] = 0u;
    d->w(kHPrt0, (d->r(kHPrt0) & ~kPortW1c) | kPortReset);
    usb_sleep_ms(*hcd->ring, 60u);
    d->w(kHPrt0, d->r(kHPrt0) & ~(kPortW1c | kPortReset));
    const bool on = d->wait(kHPrt0, kPortConnected | kPortEnabled, kPortConnected | kPortEnabled, 20u);
    const uint32_t speed = d->r(kHPrt0) >> 17 & 3u;
    d->high = !speed;
    d->set_frame_interval();
    d->look_at_port();
    d->changed = was; // not by the reset itself
    if (on && out_speed) *out_speed = !speed ? UsbSpeed::kHigh : speed == 2u ? UsbSpeed::kLow : UsbSpeed::kFull;
    return on;
}

bool dwc2_irq_enable(UsbHcd* hcd, uint32_t irq) {
    auto* d = self(hcd);
    if (!usb_claim_irq(hcd, irq)) return false;
    d->int_mask = kIntPort | kIntChannel | kIntDisconnect;
    d->w(kGIntMsk, d->int_mask);
    d->w(kGAhbCfg, d->r(kGAhbCfg) | kAhbIrqOn);
    return true;
}

bool dwc2_irq_ack(UsbHcd* hcd) {
    auto* d = self(hcd);
    const uint32_t what = d->r(kGIntSts) & d->int_mask;
    // A poll may have cleared the channel that raised it.
    const bool ours = what || d->raised;
    if (what & (kIntSof | kIntDisconnect)) d->w(kGIntSts, what & (kIntSof | kIntDisconnect));
    if (what & (kIntPort | kIntDisconnect)) d->look_at_port();
    if (what) d->run();
    d->raised = false;
    return ours;
}

uint32_t dwc2_due_ms(UsbHcd* hcd) { return self(hcd)->wake_ms; }

void dwc2_stop(UsbHcd* hcd) {
    auto* d = self(hcd);
    for (Ep* e = d->eps; e; e = e->next) {
        e->stuck = true;
        d->abort(*e);
    }
    d->w(kGIntMsk, 0u);
    d->w(kGAhbCfg, 0u);
    if (d->ctl_va) usb_dma_free(d->ctl_va);
    usr::destroy(d);
}

} // namespace

UsbHcd* probe_dwc2_mmio(abi::IoRing& ring, const abi::PlatformDevInfo& info) {
    const uintptr_t mmio = static_cast<uintptr_t>(info.mmio_va);
    if (!mmio) return nullptr;
    const uint32_t id = usr::mmio_le_r32(mmio + kGSnpsId), hw2 = usr::mmio_le_r32(mmio + kGHwCfg2);
    // "OT", or "U1" and "U2" of the cores for small devices
    if (id >> 16 != 0x4F54u && id >> 16 != 0x5531u && id >> 16 != 0x5532u) return nullptr;
    if ((hw2 >> 3 & 3u) != 2u) {
        usr::KlogLine(ring).s("dwc2-usb: core ").x(id).s(" without its own DMA is not supported");
        return nullptr;
    }
    usr::init_heap(&ring);
    auto* d = usr::make<Dwc2Hcd>();
    if (!d) return nullptr;
    d->regs = mmio;
    d->ring = &ring;
    d->name = "dwc2-usb";
    d->num_ports = 1u;
    d->max_ctrl = kCtrlMax;
    d->max_buf = 16384u;
    d->dma_offset = info.dma_offset;
    // Bus settings of the SoCs: Linux drivers/usb/dwc2/params.c
    d->burst = 1u << 1;
    if (usr::dt_compat_is(info, "brcm,bcm2835-usb") || usr::dt_compat_is(info, "brcm,bcm2708-usb")) d->burst = 1u << 4; // wait for outstanding AXI writes
    if (usr::dt_compat_is(info, "rockchip,rk3066-usb") || usr::dt_compat_is(info, "rockchip,rk3326-usb")) d->burst = 7u << 1;
    if (usr::dt_compat_is(info, "ingenic,jz4780-otg")) d->utmi16 = true, d->own_vbus_valid = false;
    d->dma_syncs = usb_dma_can_sync(ring);

    d->ctl_va = usb_dma_alloc(ring, kSetupRoom + kCtrlMax, &d->ctl_pa, d->dma_limit);
    if (!d->ctl_va || !d->chan.resize((hw2 >> 14 & 15u) + 1u) || !d->init()) {
        usr::KlogLine(ring).s("dwc2-usb: core ").x(id).s(" does not start as a host");
        if (d->ctl_va) usb_dma_free(d->ctl_va);
        usr::destroy(d);
        return nullptr;
    }
    d->eps = &d->ctl;
    d->control_xfer = dwc2_control_xfer;
    d->hub_child_attach = dwc2_hub_child_attach;
    d->pipe_open = dwc2_pipe_open;
    d->pipe_queue = dwc2_pipe_queue;
    d->pipe_poll = dwc2_pipe_poll;
    d->pipe_reset = dwc2_pipe_reset;
    d->pipe_close = dwc2_pipe_close;
    d->port_connected = dwc2_port_connected;
    d->port_changed = dwc2_port_changed;
    d->ports_event = dwc2_ports_event;
    d->port_reset = dwc2_port_reset;
    d->irq_enable = dwc2_irq_enable;
    d->irq_ack = dwc2_irq_ack;
    d->due_ms = dwc2_due_ms;
    d->stop = dwc2_stop;
    return d;
}

} // namespace usb
