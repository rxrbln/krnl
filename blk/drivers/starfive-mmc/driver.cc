// StarFive JH7110 DesignWare MSHC (mmc@16020000) microSD block device
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "drivers/blk_drv.h"

namespace blk {
namespace {

constexpr uint32_t CTRL        = 0x000;
constexpr uint32_t PWREN       = 0x004;
constexpr uint32_t CLKDIV      = 0x008;
constexpr uint32_t CLKSRC      = 0x00c;
constexpr uint32_t CLKENA      = 0x010;
constexpr uint32_t TMOUT       = 0x014;
constexpr uint32_t CTYPE       = 0x018; // bit 0: 4-bit, bit 16: 8-bit
constexpr uint32_t BLKSIZ      = 0x01c;
constexpr uint32_t BYTCNT      = 0x020;
constexpr uint32_t INTMASK     = 0x024;
constexpr uint32_t CMDARG      = 0x028;
constexpr uint32_t CMD         = 0x02c;
constexpr uint32_t RESP0       = 0x030;
constexpr uint32_t RINTSTS     = 0x044;
constexpr uint32_t STATUS      = 0x048;
constexpr uint32_t FIFOTH      = 0x04c;
constexpr uint32_t CDETECT     = 0x050;
constexpr uint32_t VERID       = 0x06c;
constexpr uint32_t UHS_REG     = 0x074;
constexpr uint32_t BMOD        = 0x080;
constexpr uint32_t IDINTEN     = 0x090;

constexpr uint32_t CTRL_RESET       = 1u << 0;
constexpr uint32_t CTRL_FIFO_RESET  = 1u << 1;
constexpr uint32_t CTRL_DMA_RESET   = 1u << 2;
constexpr uint32_t CTRL_DMA_ENABLE  = 1u << 5;
constexpr uint32_t CTRL_USE_IDMAC   = 1u << 25;
constexpr uint32_t CTRL_RESET_ALL   = CTRL_RESET | CTRL_FIFO_RESET | CTRL_DMA_RESET;

constexpr uint32_t STATUS_FIFO_EMPTY = 1u << 2;
constexpr uint32_t STATUS_FIFO_FULL  = 1u << 3;
constexpr uint32_t STATUS_BUSY       = 1u << 9;

constexpr uint32_t INT_RE     = 1u << 1;
constexpr uint32_t INT_CDONE  = 1u << 2;
constexpr uint32_t INT_DTO    = 1u << 3;
constexpr uint32_t INT_TXDR   = 1u << 4;
constexpr uint32_t INT_RXDR   = 1u << 5;
constexpr uint32_t INT_RCRC   = 1u << 6;
constexpr uint32_t INT_DCRC   = 1u << 7;
constexpr uint32_t INT_RTO    = 1u << 8;
constexpr uint32_t INT_DRTO   = 1u << 9;
constexpr uint32_t INT_HTO    = 1u << 10;
constexpr uint32_t INT_FRUN   = 1u << 11;
constexpr uint32_t INT_HLE    = 1u << 12;
constexpr uint32_t INT_SBE    = 1u << 13;
constexpr uint32_t INT_EBE    = 1u << 15;

constexpr uint32_t CMD_START         = 1u << 31;
constexpr uint32_t CMD_USE_HOLD_REG  = 1u << 29;
constexpr uint32_t CMD_UPD_CLK       = 1u << 21;
constexpr uint32_t CMD_ABORT_STOP    = 1u << 14;
constexpr uint32_t CMD_PRV_DAT_WAIT  = 1u << 13;
constexpr uint32_t CMD_DAT_WR        = 1u << 10;
constexpr uint32_t CMD_DAT_EXP       = 1u << 9;
constexpr uint32_t CMD_RESP_CRC      = 1u << 8;
constexpr uint32_t CMD_RESP_LONG     = 1u << 7;
constexpr uint32_t CMD_RESP_EXP      = 1u << 6;

constexpr uint32_t CLKEN_ENABLE  = 1u << 0;
constexpr uint32_t CLKEN_LOW_PWR = 1u << 16;

constexpr uint32_t RSP_R1   = CMD_RESP_EXP | CMD_RESP_CRC;
constexpr uint32_t RSP_R2   = CMD_RESP_EXP | CMD_RESP_LONG | CMD_RESP_CRC;
constexpr uint32_t RSP_R3   = CMD_RESP_EXP;
constexpr uint32_t RSP_R6   = CMD_RESP_EXP | CMD_RESP_CRC;
constexpr uint32_t RSP_R7   = CMD_RESP_EXP | CMD_RESP_CRC;
constexpr uint32_t CMD_ERR  = INT_RTO | INT_RE | INT_RCRC;
constexpr uint32_t DATA_ERR = INT_EBE | INT_SBE | INT_HLE | INT_FRUN | INT_DCRC;
constexpr uint32_t DATA_TOUT = INT_HTO | INT_DRTO;

struct StarFiveMmc {
    BlkDev base;
    uintptr_t mmio = 0;
    uint32_t data_port = 0x200;
    uint32_t bus_hz = 50000000;
    uint32_t fifo_depth = 32;
    uint32_t verid = 0;
    uint32_t rca = 0;
    bool high_capacity = false;
    bool ready = false;

    uint32_t r(uint32_t off) const { return *reinterpret_cast<volatile uint32_t*>(mmio + off); }
    void w(uint32_t off, uint32_t v) const { *reinterpret_cast<volatile uint32_t*>(mmio + off) = v; }
};

template <class Pred>
bool wait_for(abi::IoRing& ring, uint32_t timeout_ms, Pred pred) {
    for (uint32_t ms = 0;; ++ms) {
        for (uint32_t i = 0; i < 1024u; ++i)
            if (pred()) return true;
        if (ms >= timeout_ms) return pred();
        usr::still_working(ring);
        usr::sleep_ms(ring, 1);
    }
}

// Tight poll for FIFO/command completion; no millisecond sleeps while a transfer is in flight.
template <class Pred>
bool spin_for(Pred pred, uint32_t limit) {
    for (uint32_t i = 0; i < limit; ++i)
        if (pred()) return true;
    return pred();
}

bool reset_ctrl(abi::IoRing& ring, StarFiveMmc& d, uint32_t bits) {
    d.w(CTRL, bits);
    return wait_for(ring, 1000u, [&] { return (d.r(CTRL) & bits) == 0; });
}

bool update_clock(abi::IoRing& ring, StarFiveMmc& d) {
    d.w(CMD, CMD_PRV_DAT_WAIT | CMD_UPD_CLK | CMD_START);
    return wait_for(ring, 100u, [&] { return (d.r(CMD) & CMD_START) == 0; });
}

bool set_clock(abi::IoRing& ring, StarFiveMmc& d, uint32_t freq) {
    if (freq == 0) return false;
    const uint64_t denom = static_cast<uint64_t>(freq) * 2u;
    uint32_t div = d.bus_hz == freq ? 0u : static_cast<uint32_t>((static_cast<uint64_t>(d.bus_hz) + denom - 1u) / denom);
    if (div > 0xffu) div = 0xffu;
    d.w(CLKENA, 0);
    d.w(CLKSRC, 0);
    d.w(CLKDIV, div);
    if (!update_clock(ring, d)) return false;
    d.w(CLKENA, CLKEN_ENABLE | CLKEN_LOW_PWR);
    return update_clock(ring, d);
}

bool wait_busy_clear(abi::IoRing& ring, StarFiveMmc& d) {
    return wait_for(ring, 5000u, [&] { return (d.r(STATUS) & STATUS_BUSY) == 0; });
}

bool send_cmd(abi::IoRing& ring, StarFiveMmc& d, uint32_t idx, uint32_t arg,
              uint32_t rflags, uint32_t* resp, bool stop = false) {
    if (!wait_busy_clear(ring, d)) return false;
    d.w(RINTSTS, 0xffffffffu);
    d.w(CMDARG, arg);
    uint32_t flags = idx | CMD_START | CMD_USE_HOLD_REG | rflags;
    flags |= stop ? CMD_ABORT_STOP : CMD_PRV_DAT_WAIT;
    d.w(CMD, flags);
    uint32_t mask = 0;
    if (!wait_for(ring, 5000u, [&] {
            mask = d.r(RINTSTS);
            return (mask & (INT_CDONE | CMD_ERR)) != 0;
        }) || (mask & CMD_ERR)) {
        d.w(RINTSTS, 0xffffffffu);
        return false;
    }
    if (resp) *resp = d.r(RESP0);
    d.w(RINTSTS, mask);
    return true;
}

bool fifo_reset(abi::IoRing& ring, StarFiveMmc& d) {
    uint32_t ctrl = d.r(CTRL);
    ctrl &= ~(CTRL_DMA_ENABLE | CTRL_USE_IDMAC);
    d.w(CTRL, ctrl | CTRL_FIFO_RESET);
    return wait_for(ring, 1000u, [&] { return (d.r(CTRL) & CTRL_FIFO_RESET) == 0; });
}

bool data_cmd(abi::IoRing& ring, StarFiveMmc& d, uint32_t idx, uint32_t arg,
              bool write, uint32_t bytes, uint8_t* buf) {
    if (!wait_busy_clear(ring, d)) return false;
    d.w(RINTSTS, 0xffffffffu);
    d.w(BLKSIZ, 512u);
    d.w(BYTCNT, bytes);
    if (!fifo_reset(ring, d)) return false;
    d.w(CMDARG, arg);
    const uint32_t flags = idx | CMD_START | CMD_USE_HOLD_REG | CMD_PRV_DAT_WAIT |
                           CMD_RESP_EXP | CMD_RESP_CRC | CMD_DAT_EXP |
                           (write ? CMD_DAT_WR : 0u);
    d.w(CMD, flags);
    uint32_t mask = 0;
    if (!wait_for(ring, 5000u, [&] {
            mask = d.r(RINTSTS);
            return (mask & (INT_CDONE | CMD_ERR)) != 0;
        }) || (mask & CMD_ERR)) {
        d.w(RINTSTS, 0xffffffffu);
        return false;
    }

    const uint32_t words = bytes / 4u;
    uint32_t done = 0;
    const uint32_t all_err = CMD_ERR | DATA_ERR | DATA_TOUT;
    bool ok = true;
    if (!write) {
        for (;;) {
            const uint32_t m = d.r(RINTSTS);
            if (m & all_err) { ok = false; break; }
            if (m & (INT_RXDR | INT_DTO)) {
                d.w(RINTSTS, m & (INT_RXDR | INT_DTO));
                while (done < words) {
                    const uint32_t st = d.r(STATUS);
                    if (st & STATUS_FIFO_EMPTY) break;
                    const uint32_t fcnt = (st >> 17) & 0x1fffu;
                    if (fcnt == 0) break;
                    uint32_t take = words - done < fcnt ? words - done : fcnt;
                    while (take-- > 0) {
                        const uint32_t v = d.r(d.data_port);
                        __builtin_memcpy(buf + done * 4u, &v, 4);
                        ++done;
                    }
                }
            }
            if (m & INT_DTO) break;
            if (!(m & (INT_RXDR | INT_DTO))) {
                uint32_t m2 = 0;
                if (!spin_for([&] {
                        m2 = d.r(RINTSTS);
                        return (m2 & (INT_RXDR | INT_DTO | all_err)) != 0;
                    }, 5000000u) || (m2 & all_err)) { ok = false; break; }
            }
        }
    } else {
        for (;;) {
            const uint32_t m = d.r(RINTSTS);
            if (m & all_err) { ok = false; break; }
            if (m & INT_TXDR) {
                while (done < words) {
                    const uint32_t st = d.r(STATUS);
                    if (st & STATUS_FIFO_FULL) break;
                    const uint32_t fcnt = (st >> 17) & 0x1fffu;
                    const uint32_t space = fcnt < d.fifo_depth ? d.fifo_depth - fcnt : 0;
                    if (space == 0) break;
                    uint32_t take = words - done < space ? words - done : space;
                    while (take-- > 0) {
                        uint32_t v = 0;
                        __builtin_memcpy(&v, buf + done * 4u, 4);
                        d.w(d.data_port, v);
                        ++done;
                    }
                }
                d.w(RINTSTS, INT_TXDR);
            }
            if (m & INT_DTO) {
                if (done != words) ok = false;
                break;
            }
            if (!(m & (INT_TXDR | INT_DTO))) {
                uint32_t m2 = 0;
                if (!spin_for([&] {
                        m2 = d.r(RINTSTS);
                        return (m2 & (INT_TXDR | INT_DTO | all_err)) != 0;
                    }, 5000000u) || (m2 & all_err)) { ok = false; break; }
            }
        }
    }
    if (done != words) ok = false;
    d.w(RINTSTS, 0xffffffffu);
    return ok;
}

bool init_card(abi::IoRing& ring, StarFiveMmc& d) {
    d.w(PWREN, 1);
    if (!reset_ctrl(ring, d, CTRL_RESET_ALL)) return false;
    d.w(RINTSTS, 0xffffffffu);
    d.w(INTMASK, 0);
    d.w(TMOUT, 0xffffffffu);
    d.w(IDINTEN, 0);
    d.w(BMOD, 1);
    d.w(FIFOTH, 0x200f0010u); // 32-entry FIFO: RX watermark 15, TX watermark 16
    d.verid = d.r(VERID) & 0xffffu;
    d.data_port = d.verid < 0x240au ? 0x100u : 0x200u;

    if (!set_clock(ring, d, 400000u)) return false;
    d.w(CTYPE, 0); // 1-bit bus
    d.w(UHS_REG, 0);
    usr::sleep_ms(ring, 2);

    uint32_t resp = 0;
    if (!send_cmd(ring, d, 0, 0, 0, nullptr)) return false; // GO_IDLE_STATE
    const bool v2 = send_cmd(ring, d, 8, 0x1AAu, RSP_R7, &resp) && (resp & 0xffu) == 0xaau;
    const uint32_t hcs = v2 ? 0x40000000u : 0u;
    uint32_t ocr = 0;
    bool ready = false;
    for (int i = 0; i < 1000; ++i) {
        if (!send_cmd(ring, d, 55, 0, RSP_R1, nullptr)) return false;
        if (!send_cmd(ring, d, 41, 0x00300000u | hcs, RSP_R3, &resp)) return false;
        ocr = resp;
        if (ocr & 0x80000000u) { ready = true; break; }
        usr::sleep_ms(ring, 1);
    }
    if (!ready) return false;
    d.high_capacity = (ocr & 0x40000000u) != 0;

    if (!send_cmd(ring, d, 2, 0, RSP_R2, &resp)) return false;  // ALL_SEND_CID
    if (!send_cmd(ring, d, 3, 0, RSP_R6, &resp)) return false;  // SEND_RELATIVE_ADDR
    d.rca = (resp >> 16) & 0xffffu;
    if (!send_cmd(ring, d, 7, d.rca << 16, RSP_R1, nullptr)) return false; // SELECT_CARD
    if (!send_cmd(ring, d, 16, 512u, RSP_R1, nullptr)) return false;       // SET_BLOCKLEN
    // ACMD6: switch the card and host to the 4-bit data bus.
    if (!send_cmd(ring, d, 55, d.rca << 16, RSP_R1, nullptr)) return false;
    if (!send_cmd(ring, d, 6, 2u, RSP_R1, nullptr)) return false;
    if (!set_clock(ring, d, 25000000u)) return false;
    d.w(CTYPE, 1u);
    return true;
}

bool mmc_read(BlkDev* self, abi::IoRing& ring, uint64_t sector, char* out_buf, size_t len) {
    auto& d = *reinterpret_cast<StarFiveMmc*>(self);
    if (!d.ready || len == 0 || (len & 511u) != 0) return false;
    const uint64_t addr = d.high_capacity ? sector : sector * 512u;
    if (addr > 0xffffffffULL) return false;
    const uint32_t blocks = static_cast<uint32_t>(len / 512u);
    const bool multi = blocks > 1;
    const bool ok = data_cmd(ring, d, multi ? 18u : 17u, static_cast<uint32_t>(addr),
                             false, static_cast<uint32_t>(len), reinterpret_cast<uint8_t*>(out_buf));
    if (!multi) return ok;
    const bool stop = send_cmd(ring, d, 12, 0, RSP_R1, nullptr, true);
    return ok && stop;
}

bool mmc_write(BlkDev* self, abi::IoRing& ring, uint64_t sector, const char* in_buf, size_t len) {
    auto& d = *reinterpret_cast<StarFiveMmc*>(self);
    if (!d.ready || len == 0 || (len & 511u) != 0) return false;
    const uint64_t addr = d.high_capacity ? sector : sector * 512u;
    if (addr > 0xffffffffULL) return false;
    const uint32_t blocks = static_cast<uint32_t>(len / 512u);
    const bool multi = blocks > 1;
    const bool ok = data_cmd(ring, d, multi ? 25u : 24u, static_cast<uint32_t>(addr),
                             true, static_cast<uint32_t>(len),
                             reinterpret_cast<uint8_t*>(const_cast<char*>(in_buf)));
    if (!multi) return ok;
    const bool stop = send_cmd(ring, d, 12, 0, RSP_R1, nullptr, true);
    return ok && stop;
}

bool mmc_sync(BlkDev* self, abi::IoRing& ring) {
    auto& d = *reinterpret_cast<StarFiveMmc*>(self);
    if (!d.ready) return false;
    if (!wait_busy_clear(ring, d)) return false;
    for (int i = 0; i < 1000; ++i) {
        uint32_t r1 = 0;
        if (!send_cmd(ring, d, 13, d.rca << 16, RSP_R1, &r1)) return false;
        if ((r1 & 0x1f00u) == 0x0900u) return true; // READY_FOR_DATA + Transfer state
        usr::sleep_ms(ring, 1);
    }
    return false;
}

void mmc_release(BlkDev* self, abi::IoRing& /*ring*/) {
    auto* d = reinterpret_cast<StarFiveMmc*>(self);
    d->ready = false;
    usr::destroy(d);
}

} // namespace

BlkDev* probe_starfive_mmc_mmio(abi::IoRing& ring, uintptr_t mmio_va) {
    if (mmio_va == 0) return nullptr;
    usr::init_heap(&ring);
    auto* d = usr::make<StarFiveMmc>();
    if (!d) return nullptr;
    d->mmio = mmio_va;
    d->base.name = "starfive-mmc";
    d->base.max_copy_bytes = 4096u;
    d->base.read_sector = mmc_read;
    d->base.write_sector = mmc_write;
    d->base.sync = mmc_sync;
    d->base.release = mmc_release;
    if (!init_card(ring, *d)) {
        usr::KlogLine(ring).s("blk: starfive-mmc init failed (verid=").x(d->verid)
                              .s(" rca=").u(d->rca).s(" cd=").u(d->r(CDETECT)).s(")");
        usr::destroy(d);
        return nullptr;
    }
    d->ready = true;
    usr::KlogLine(ring).s("blk: starfive-mmc verid=").x(d->verid).s(" rca=").u(d->rca)
                          .s(" hc=").u(d->high_capacity ? 1u : 0u)
                          .s(" bus_hz=").u(d->bus_hz).s(" data=0x").x(d->data_port, 3);
    return &d->base;
}

} // namespace blk
