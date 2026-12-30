// ASPEED AST2400/2500/2600 hardware register, VRAM, DDC I2C, ASTDP, and 2D engine emulator
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/aspeed-ast/ast_regs.h"
#include <stdint.h>
#include <string.h>
#include <vector>

namespace ast_emu {

using namespace fb::ast;

// Minimal open-drain I2C EEPROM slave (addr 0x50) serving a 128-byte EDID block
struct I2cEdidSlave {
    uint8_t edid[128]{};
    bool present = false;
    bool prev_sda = true, prev_scl = true;
    bool drive_sda_low = false;
    enum State { kIdle, kAddr, kAckAddr, kWriteOff, kAckOff, kReadByte, kReadAck } state = kIdle;
    uint8_t shift = 0, bit = 0, offset = 0;
    bool is_read = false;

    void update(bool host_sda, bool host_scl) {
        if (!present) { drive_sda_low = false; return; }
        // START: SDA falling while SCL high
        if (host_scl && prev_scl && prev_sda && !host_sda) {
            state = kAddr; shift = 0; bit = 0; drive_sda_low = false;
        } else if (host_scl && prev_scl && !prev_sda && host_sda) {
            // STOP: SDA rising while SCL high
            state = kIdle; drive_sda_low = false;
        } else if (!prev_scl && host_scl) {
            // Rising edge of SCL: sample host SDA
            if (state == kAddr || state == kWriteOff) {
                shift = static_cast<uint8_t>((shift << 1) | (host_sda ? 1u : 0u));
                ++bit;
            } else if (state == kReadAck) {
                if (!host_sda) { // Master ACK -> next byte
                    ++offset;
                    shift = edid[offset & 0x7Fu];
                    bit = 0;
                } else {
                    state = kIdle;
                }
            }
        } else if (prev_scl && !host_scl) {
            // Falling edge of SCL: update slave SDA output
            switch (state) {
            case kAddr:
                if (bit == 8u) {
                    const uint8_t addr7 = shift >> 1;
                    is_read = (shift & 1u) != 0;
                    if (addr7 == 0x50u) {
                        drive_sda_low = true;
                        state = kAckAddr;
                    } else {
                        drive_sda_low = false;
                        state = kIdle;
                    }
                    bit = 0;
                }
                break;
            case kAckAddr:
                if (is_read) {
                    state = kReadByte;
                    shift = edid[offset & 0x7Fu];
                    bit = 0;
                    drive_sda_low = ((shift & 0x80u) == 0);
                } else {
                    drive_sda_low = false;
                    state = kWriteOff;
                    shift = 0; bit = 0;
                }
                break;
            case kWriteOff:
                if (bit == 8u) {
                    offset = shift;
                    drive_sda_low = true;
                    state = kAckOff;
                    bit = 0;
                }
                break;
            case kAckOff:
                drive_sda_low = false;
                state = kWriteOff;
                shift = 0; bit = 0;
                break;
            case kReadByte:
                ++bit;
                if (bit < 8u) {
                    drive_sda_low = (((shift << bit) & 0x80u) == 0);
                } else {
                    drive_sda_low = false;
                    state = kReadAck;
                }
                break;
            case kReadAck:
                if (state == kReadAck) {
                    state = kReadByte;
                    drive_sda_low = ((shift & 0x80u) == 0);
                }
                break;
            default:
                drive_sda_low = false;
                break;
            }
        }
        prev_sda = host_sda;
        prev_scl = host_scl;
    }

    bool sda_line(bool host_sda) const { return host_sda && !drive_sda_low; }
};

struct AstEmu {
    std::vector<uint8_t> vram;
    uint8_t cr[256]{};
    uint8_t sr[64]{};
    uint8_t gr[32]{};
    uint8_t ar[32]{};
    uint8_t dac[256 * 3]{};
    uint8_t vga_enable = 0x01u;
    uint8_t misc = 0x01u;
    uint8_t sr_idx = 0, cr_idx = 0, gr_idx = 0, ar_idx = 0;
    bool ar_flipflop = false;
    uint16_t dac_widx = 0, dac_sub = 0;
    uint32_t vretrace_polls = 0;

    // P2A bridge
    uint32_t p2a_protect = 0;
    uint32_t p2a_base = 0x1E6E0000u;
    uint32_t scu07c = 0x00000000u;

    // DDC / ASTDP EDID
    I2cEdidSlave ddc{};
    uint8_t astdp_edid[128]{};

    // 2D engine registers
    uint32_t r_srcbase = 0, r_srcpitch = 0, r_dstbase = 0, r_dstpitch = 0;
    uint32_t r_dstxy = 0, r_srcxy = 0, r_rectxy = 0;
    uint32_t r_fg = 0, r_bg = 0, r_mono1 = 0, r_mono2 = 0;
    uint32_t r_clip1 = 0, r_clip2 = 0, r_cmd = 0;
    uint32_t r_cmdq_base = 0, r_cmdq_wr = 0, r_cmdq_rd = 0;
    uint32_t ops_executed = 0;

    explicit AstEmu(size_t vram_bytes = 8u << 20) : vram(vram_bytes, 0u) {
        cr[kCrVramSize] = 0x00u; // 8 MiB
        cr[kCrVramRsrv] = 0x00u; // 0 MiB reserved
    }

    bool unlocked() const { return cr[kCrKey] == kCrKeyPassword; }

    void write_pixel(uint32_t addr, uint32_t cpp, uint32_t val) {
        if (addr + cpp > vram.size()) return;
        for (uint32_t i = 0; i < cpp; ++i)
            vram[addr + i] = static_cast<uint8_t>((val >> (i * 8u)) & 0xFFu);
    }

    uint32_t read_pixel(uint32_t addr, uint32_t cpp) const {
        if (addr + cpp > vram.size()) return 0u;
        uint32_t v = 0;
        for (uint32_t i = 0; i < cpp; ++i)
            v |= static_cast<uint32_t>(vram[addr + i]) << (i * 8u);
        return v;
    }

    void exec_2d(uint32_t cmd) {
        r_cmd = cmd;
        if ((cr[kCr2dCtrl] & kCrA4Eng2dEn) == 0u) return;
        const uint32_t fmt = cmd & 0x30u;
        const uint32_t cpp = (fmt == kCmdColor32) ? 4u : (fmt == kCmdColor16) ? 2u : 1u;
        const uint32_t rop = (cmd >> kCmdRopShift) & 0xFFu;
        const uint32_t w = (r_rectxy >> 16) & 0xFFFu;
        const uint32_t h = r_rectxy & 0xFFFu;
        const uint32_t dst_pitch = r_dstpitch & 0x7FF8u;
        const uint32_t src_pitch = r_srcpitch & 0x7FF8u;
        const uint32_t dx0 = (r_dstxy >> 16) & 0xFFFu;
        const uint32_t dy0 = r_dstxy & 0xFFFu;
        const uint32_t sx0 = (r_srcxy >> 16) & 0xFFFu;
        const uint32_t sy0 = r_srcxy & 0xFFFu;
        const bool x_dec = (cmd & kCmdXDec) != 0;
        const bool y_dec = (cmd & kCmdYDec) != 0;

        if (rop == 0xF0u) {
            for (uint32_t iy = 0; iy < h; ++iy) {
                const uint32_t py = y_dec ? (dy0 - iy) : (dy0 + iy);
                for (uint32_t ix = 0; ix < w; ++ix) {
                    const uint32_t px = x_dec ? (dx0 - ix) : (dx0 + ix);
                    write_pixel(r_dstbase + py * dst_pitch + px * cpp, cpp, r_fg);
                }
            }
            ++ops_executed;
        } else if (rop == 0xCCu) {
            for (uint32_t iy = 0; iy < h; ++iy) {
                const uint32_t dy = y_dec ? (dy0 - iy) : (dy0 + iy);
                const uint32_t sy = y_dec ? (sy0 - iy) : (sy0 + iy);
                for (uint32_t ix = 0; ix < w; ++ix) {
                    const uint32_t dx = x_dec ? (dx0 - ix) : (dx0 + ix);
                    const uint32_t sx = x_dec ? (sx0 - ix) : (sx0 + ix);
                    const uint32_t px = read_pixel(r_srcbase + sy * src_pitch + sx * cpp, cpp);
                    write_pixel(r_dstbase + dy * dst_pitch + dx * cpp, cpp, px);
                }
            }
            ++ops_executed;
        }
    }

    uint8_t mmio_r8(uintptr_t off) {
        if (off < kIoMmVga3c0 || off >= kIoMmVga3c0 + 0x20u) return 0u;
        const uint16_t reg = static_cast<uint16_t>(off - kIoMmVga3c0);
        switch (reg) {
        case 0x01u: return ar[ar_idx & 0x1Fu];
        case 0x03u: return vga_enable;
        case 0x04u: return sr_idx;
        case 0x05u: return sr[sr_idx & 0x3Fu];
        case 0x0Cu: return misc;
        case 0x0Eu: return gr_idx;
        case 0x0Fu: return gr[gr_idx & 0x1Fu];
        case 0x14u: return cr_idx;
        case 0x15u:
            if (cr_idx == kCrDdc) {
                const bool host_scl = (cr[kCrDdc] & 0x01u) == 0u;
                const bool host_sda = (cr[kCrDdc] & 0x04u) == 0u;
                const uint8_t in_scl = host_scl ? 0x10u : 0x00u;
                const uint8_t in_sda = ddc.sda_line(host_sda) ? 0x20u : 0x00u;
                return static_cast<uint8_t>((cr[kCrDdc] & 0x0Fu) | in_scl | in_sda);
            }
            return cr[cr_idx];
        case 0x1Au:
            ar_flipflop = false;
            return (++vretrace_polls & 1u) ? 0x08u : 0x00u;
        default: return 0u;
        }
    }

    void mmio_w8(uintptr_t off, uint8_t v) {
        if (off < kIoMmVga3c0 || off >= kIoMmVga3c0 + 0x20u) return;
        const uint16_t reg = static_cast<uint16_t>(off - kIoMmVga3c0);
        switch (reg) {
        case 0x00u:
            if (!ar_flipflop) ar_idx = v;
            else ar[ar_idx & 0x1Fu] = v;
            ar_flipflop = !ar_flipflop;
            break;
        case 0x02u: misc = v; break;
        case 0x03u: vga_enable = v; break;
        case 0x04u: sr_idx = v; break;
        case 0x05u: sr[sr_idx & 0x3Fu] = v; break;
        case 0x08u: dac_widx = v; dac_sub = 0; break;
        case 0x09u:
            if (dac_widx < 256u && dac_sub < 3u) {
                dac[dac_widx * 3u + dac_sub] = v;
                if (++dac_sub == 3u) { dac_sub = 0; dac_widx = (dac_widx + 1u) & 0xFFu; }
            }
            break;
        case 0x0Eu: gr_idx = v; break;
        case 0x0Fu: gr[gr_idx & 0x1Fu] = v; break;
        case 0x14u: cr_idx = v; break;
        case 0x15u:
            if (cr_idx == kCrKey) {
                cr[kCrKey] = v;
            } else if (cr_idx >= 0x80u && !unlocked()) {
                return; // Extended CRTC write-protected until CR80 = 0xA8
            } else {
                if (cr_idx <= 0x07u && (cr[0x11u] & 0x80u) != 0u) return;
                cr[cr_idx] = v;
                if (cr_idx == kCrDdc) {
                    const bool host_scl = (v & 0x01u) == 0u;
                    const bool host_sda = (v & 0x04u) == 0u;
                    ddc.update(host_sda, host_scl);
                } else if (cr_idx == kCrDpEdidPtr && v < 32u) {
                    // Populate ASTDP EDID mailbox regs CRD6..CRDB
                    cr[kCrDpEdidPtrM] = v;
                    cr[kCrDpEdidStat] = kCrD7EdidValid;
                    const uint32_t base = static_cast<uint32_t>(v) * 4u;
                    cr[kCrDpEdidData0 + 0u] = astdp_edid[base + 0u];
                    cr[kCrDpEdidData0 + 1u] = astdp_edid[base + 1u];
                    cr[kCrDpEdidData0 + 2u] = astdp_edid[base + 2u];
                    cr[kCrDpEdidData0 + 3u] = astdp_edid[base + 3u];
                } else if (cr_idx == kCrDpCtrl) {
                    if (v & kCrE3VideoEn) cr[kCrDpHpdStat] |= kCrDfVideoEn;
                    else cr[kCrDpHpdStat] &= static_cast<uint8_t>(~kCrDfVideoEn);
                }
            }
            break;
        default: break;
        }
    }

    uint32_t mmio_r32(uintptr_t off) const {
        switch (off) {
        case kP2aProtect: return p2a_protect;
        case kP2aBase: return p2a_base;
        case k2dSrcBase: return r_srcbase;
        case k2dSrcPitch: return r_srcpitch;
        case k2dDstBase: return r_dstbase;
        case k2dDstPitch: return r_dstpitch;
        case k2dDstXy: return r_dstxy;
        case k2dSrcXy: return r_srcxy;
        case k2dRectXy: return r_rectxy;
        case k2dFg: return r_fg;
        case k2dBg: return r_bg;
        case k2dCmd: return r_cmd;
        case k2dCmdqBase: return r_cmdq_base;
        case k2dCmdqWrPtr: return r_cmdq_wr;
        case k2dCmdqRdPtr: return r_cmdq_rd; // bit 31 = 0 (idle)
        default:
            if (off >= kP2aWindow && off < kP2aWindow + 0x10000u) {
                const uint32_t ahb = (p2a_base & kP2aBaseMask) | static_cast<uint32_t>(off - kP2aWindow);
                if (ahb == kScu07c) return scu07c;
            }
            return 0u;
        }
    }

    void mmio_w32(uintptr_t off, uint32_t v) {
        switch (off) {
        case kP2aProtect: p2a_protect = v; break;
        case kP2aBase: p2a_base = v & kP2aBaseMask; break;
        case k2dSrcBase: r_srcbase = v; break;
        case k2dSrcPitch: r_srcpitch = v; break;
        case k2dDstBase: r_dstbase = v; break;
        case k2dDstPitch: r_dstpitch = v; break;
        case k2dDstXy: r_dstxy = v; break;
        case k2dSrcXy: r_srcxy = v; break;
        case k2dRectXy: r_rectxy = v; break;
        case k2dFg: r_fg = v; break;
        case k2dBg: r_bg = v; break;
        case k2dMono1: r_mono1 = v; break;
        case k2dMono2: r_mono2 = v; break;
        case k2dClip1: r_clip1 = v; break;
        case k2dClip2: r_clip2 = v; break;
        case k2dCmd: exec_2d(v); break;
        case k2dCmdqBase: r_cmdq_base = v; break;
        case k2dCmdqWrPtr: r_cmdq_wr = v; break;
        default: break;
        }
    }
};

} // namespace ast_emu
