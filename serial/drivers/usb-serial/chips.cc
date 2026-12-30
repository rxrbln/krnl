// USB-to-serial chip protocols: CDC-ACM, Prolific PL2303, FTDI, Silicon Labs CP210x, WCH CH340/CH341
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-serial/usb_serial.h"

namespace serial {
namespace {

// ============================================================================
// 1. Standard USB CDC-ACM (also shared by Prolific PL2303 for line coding & notify)
// ============================================================================

bool cdc_configure(UsbSerial* d, const LineConfig& line) {
    const bool ok_lc = usb_serial_cdc_line_coding(d, line);
    const bool ok_ms = usb_serial_cdc_control_line_state(d, line.dtr, line.rts);
    return ok_lc && ok_ms;
}

// ============================================================================
// 2. Prolific PL2303 (Classic, HX/TA, and HX-N / G-series)
//    Reuses CDC-ACM SET_LINE_CODING, SET_CONTROL_LINE_STATE, SEND_BREAK, and SERIAL_STATE notify.
// ============================================================================

enum Pl2303Variant : uint8_t { kPlClassic = 0, kPlHx = 1, kPlHxn = 2 };

constexpr uint8_t kPlVendorWrite   = 0x01u;
constexpr uint8_t kPlVendorRead    = 0x01u;
constexpr uint8_t kPlHxnWrite      = 0x80u;
constexpr uint8_t kPlHxnRead       = 0x81u;

bool pl_is_hxn_pid(uint16_t vendor, uint16_t product) {
    if (vendor != 0x067Bu) return false;
    return product == 0x23A3u || product == 0x23B3u || product == 0x23C3u ||
           product == 0x23D3u || product == 0x23E3u || product == 0x23F3u;
}

bool pl_vread(UsbSerial* d, uint16_t reg, uint8_t* out) {
    const uint8_t req = (d->chip_variant == kPlHxn) ? kPlHxnRead : kPlVendorRead;
    return usb_serial_ctrl(d, 0xC0u, req, reg, 0u, out, 1u) >= 0;
}

bool pl_vwrite(UsbSerial* d, uint16_t reg, uint16_t val) {
    const uint8_t req = (d->chip_variant == kPlHxn) ? kPlHxnWrite : kPlVendorWrite;
    return usb_serial_ctrl(d, 0x40u, req, reg, val) >= 0;
}

void pl_flush_fifos(UsbSerial* d) {
    if (d->chip_variant == kPlHxn) {
        (void)pl_vwrite(d, 0x07u, 0x03u); // HXN: clear upstream + downstream buffers
    } else {
        (void)pl_vwrite(d, 0x08u, 0u); // HX/classic: reset downstream data pipes
        (void)pl_vwrite(d, 0x09u, 0u);
    }
}

bool pl2303_setup(UsbSerial* d) {
    (void)usb_serial_read_bcd_device(d);
    uint8_t dummy = 0;
    if (pl_is_hxn_pid(d->vendor, d->product)) {
        d->chip_variant = kPlHxn;
    } else if (d->bcd_device >= 0x0300u && usb_serial_ctrl(d, 0xC0u, kPlVendorRead, 0x8484u, 0u, &dummy, 1u) < 0) {
        // HX-N clones/variants on legacy 0x2303 PID reject classic 0x01 vendor reads.
        d->chip_variant = kPlHxn;
    } else if (d->bcd_device >= 0x0300u || usb::client_device(d->hcd).ep0_max_pkt == 64u) {
        d->chip_variant = kPlHx;
    } else {
        d->chip_variant = kPlClassic;
    }

    if (d->chip_variant != kPlHxn) {
        // Standard Prolific HX / classic wake-up & reset sequence (Linux drivers/usb/serial/pl2303.c).
        (void)pl_vread(d, 0x8484u, &dummy);
        (void)pl_vwrite(d, 0x0404u, 0u);
        (void)pl_vread(d, 0x8484u, &dummy);
        (void)pl_vread(d, 0x8383u, &dummy);
        (void)pl_vread(d, 0x8484u, &dummy);
        (void)pl_vwrite(d, 0x0404u, 1u);
        (void)pl_vread(d, 0x8484u, &dummy);
        (void)pl_vread(d, 0x8383u, &dummy);
        (void)pl_vwrite(d, 0x0000u, 1u);
        (void)pl_vwrite(d, 0x0001u, 0u);
        (void)pl_vwrite(d, 0x0002u, d->chip_variant == kPlHx ? 0x44u : 0x24u);
    }
    pl_flush_fifos(d);
    return true;
}

bool pl2303_configure(UsbSerial* d, const LineConfig& line) {
    pl_flush_fifos(d);
    return cdc_configure(d, line);
}

// ============================================================================
// 3. FTDI (FT232AM/BM/R/H, FT2232C/D/H, FT4232H, FT230X/231X/FT-X)
// ============================================================================

enum FtdiVariant : uint8_t { kFtdiAm = 0, kFtdiBm = 1, kFtdiHigh = 2 };

constexpr uint8_t kFtdiReqReset        = 0x00u;
constexpr uint8_t kFtdiReqModemCtrl    = 0x01u;
constexpr uint8_t kFtdiReqFlowCtrl     = 0x02u;
constexpr uint8_t kFtdiReqSetBaud      = 0x03u;
constexpr uint8_t kFtdiReqSetData      = 0x04u;
constexpr uint8_t kFtdiReqSetLatency   = 0x09u;

inline uint16_t ftdi_channel(const UsbSerial* d) {
    return static_cast<uint16_t>(d->fn.ctrl_iface + 1u);
}

bool ftdi_is_high_speed(const UsbSerial* d) {
    return d->chip_variant == kFtdiHigh;
}

bool ftdi_is_multi_iface(const UsbSerial* d) {
    return (d->chip_flags & 1u) != 0u || d->chip_variant == kFtdiHigh ||
           d->product == 0x6010u || d->product == 0x6011u || d->product == 0x6014u ||
           d->product == 0x601Cu || (d->product >= 0x6040u && d->product <= 0x6045u);
}

void ftdi_encode_baud(const UsbSerial* d, uint32_t baud, uint16_t* out_val, uint16_t* out_idx) {
    static constexpr uint8_t kFracCode[8] = { 0u, 3u, 2u, 4u, 1u, 5u, 6u, 7u };
    if (!baud) baud = 115200u;

    uint32_t enc = 0;
    bool hispeed_clk = false;
    if (ftdi_is_high_speed(d) && baud >= 1200u) {
        // H-series 120 MHz / 10 = 12 MHz base clock (bit 9 of wIndex selects /10 clock).
        hispeed_clk = true;
        if (baud >= 12000000u) {
            enc = 0u;
        } else {
            uint32_t div8 = static_cast<uint32_t>((96000000ull + baud / 2u) / baud);
            if (div8 < 8u) div8 = 8u;
            const uint32_t div_int = div8 >> 3;
            const uint32_t frac = kFracCode[div8 & 7u];
            enc = (div_int & 0x3FFFu) | (frac << 14);
        }
    } else {
        // Classic 48 MHz / 16 = 3 MHz base clock.
        if (baud >= 3000000u) {
            enc = 0u;
        } else if (baud >= 2000000u) {
            enc = 1u;
        } else {
            uint32_t div8 = static_cast<uint32_t>((24000000ull + baud / 2u) / baud);
            if (div8 < 8u) div8 = 8u;
            uint32_t div_int = div8 >> 3;
            uint32_t frac_idx = div8 & 7u;
            if (d->chip_variant == kFtdiAm) {
                // Original FT232AM only supports sub-integer fractions 0, 0.125, 0.25, 0.5.
                if (frac_idx > 4u) { ++div_int; frac_idx = 0u; }
                else if (frac_idx == 3u) frac_idx = 4u;
            }
            if (div_int > 0x3FFFu) { div_int = 0x3FFFu; frac_idx = 0u; }
            enc = (div_int & 0x3FFFu) | (static_cast<uint32_t>(kFracCode[frac_idx]) << 14);
        }
    }

    *out_val = static_cast<uint16_t>(enc & 0xFFFFu);
    const uint16_t high = static_cast<uint16_t>((enc >> 16) & 1u);
    if (ftdi_is_multi_iface(d)) {
        *out_idx = static_cast<uint16_t>(ftdi_channel(d) | (high << 8) | (hispeed_clk ? 0x0200u : 0u));
    } else {
        *out_idx = high;
    }
}

bool ftdi_set_data(UsbSerial* d, const LineConfig& line, bool brk) {
    uint16_t val = (line.data_bits >= 7u && line.data_bits <= 8u) ? line.data_bits : 8u;
    if (line.parity == 'o') val |= (1u << 8);
    else if (line.parity == 'e') val |= (2u << 8);
    if (line.stop_bits == 2u) val |= (2u << 11);
    if (brk) val |= (1u << 14);
    return usb_serial_ctrl(d, 0x40u, kFtdiReqSetData, val, ftdi_channel(d)) >= 0;
}

bool ftdi_set_modem(UsbSerial* d, bool dtr, bool rts) {
    const uint16_t val = static_cast<uint16_t>((dtr ? 0x0101u : 0x0100u) | (rts ? 0x0202u : 0x0200u));
    return usb_serial_ctrl(d, 0x40u, kFtdiReqModemCtrl, val, ftdi_channel(d)) >= 0;
}

bool ftdi_set_break(UsbSerial* d, bool on) {
    return ftdi_set_data(d, d->line, on);
}

bool ftdi_setup(UsbSerial* d) {
    (void)usb_serial_read_bcd_device(d);
    if (d->bcd_device == 0x0200u) {
        d->chip_variant = kFtdiAm;
    } else if (d->bcd_device == 0x0700u || d->bcd_device == 0x0800u || d->bcd_device == 0x0900u ||
               d->product == 0x6011u || d->product == 0x6014u || d->product == 0x601Cu ||
               (d->product >= 0x6040u && d->product <= 0x6045u)) {
        d->chip_variant = kFtdiHigh;
    } else {
        d->chip_variant = kFtdiBm;
    }

    const uint16_t ch = ftdi_channel(d);
    if (usb_serial_ctrl(d, 0x40u, kFtdiReqReset, 0u, ch) < 0) return false;
    (void)usb_serial_ctrl(d, 0x40u, kFtdiReqFlowCtrl, 0u, ch); // disable flow control
    if (d->chip_variant != kFtdiAm) {
        (void)usb_serial_ctrl(d, 0x40u, kFtdiReqSetLatency, 1u, ch); // 1 ms latency timer
    }
    return true;
}

bool ftdi_configure(UsbSerial* d, const LineConfig& line) {
    uint16_t bval = 0, bidx = 0;
    ftdi_encode_baud(d, line.baud, &bval, &bidx);
    const bool ok_b = usb_serial_ctrl(d, 0x40u, kFtdiReqSetBaud, bval, bidx) >= 0;
    const bool ok_d = ftdi_set_data(d, line, d->break_on);
    const bool ok_m = ftdi_set_modem(d, line.dtr, line.rts);
    return ok_b && ok_d && ok_m;
}

uint32_t ftdi_rx_decode(UsbSerial* d, const uint8_t* pkt, uint32_t len, uint8_t* out, uint32_t out_cap) {
    // Every FTDI USB packet starts with 2 bytes: [0]=modem status, [1]=line status.
    const uint32_t mps = d->fn.max_pkt_in ? d->fn.max_pkt_in : 64u;
    uint32_t produced = 0;
    for (uint32_t off = 0; off < len; off += mps) {
        const uint32_t chunk = (len - off < mps) ? (len - off) : mps;
        if (chunk < 2u) break;
        const uint8_t ms = pkt[off];
        d->modem_status = ((ms & 0x10u) ? kModemCts : 0u) |
                          ((ms & 0x20u) ? kModemDsr : 0u) |
                          ((ms & 0x40u) ? kModemRi  : 0u) |
                          ((ms & 0x80u) ? kModemDcd : 0u);
        const uint32_t pay = chunk - 2u;
        const uint32_t take = (produced + pay <= out_cap) ? pay : (out_cap - produced);
        if (take) {
            __builtin_memcpy(out + produced, pkt + off + 2u, take);
            produced += take;
        }
    }
    return produced;
}

// ============================================================================
// 4. Silicon Labs CP210x (CP2101 / CP2102 / CP2102N / CP2104 / CP2105 / CP2108)
// ============================================================================

constexpr uint8_t kCpReqIfcEnable  = 0x00u;
constexpr uint8_t kCpReqSetBaudDiv = 0x01u;
constexpr uint8_t kCpReqSetLineCtl = 0x03u;
constexpr uint8_t kCpReqSetBreak   = 0x05u;
constexpr uint8_t kCpReqSetMhs     = 0x07u;
constexpr uint8_t kCpReqSetBaud    = 0x1Eu;

bool cp210x_setup(UsbSerial* d) {
    return usb_serial_ctrl(d, 0x41u, kCpReqIfcEnable, 1u, d->fn.ctrl_iface) >= 0;
}

void cp210x_close(UsbSerial* d) {
    (void)usb_serial_ctrl(d, 0x41u, kCpReqIfcEnable, 0u, d->fn.ctrl_iface);
}

bool cp210x_set_modem(UsbSerial* d, bool dtr, bool rts) {
    const uint16_t val = static_cast<uint16_t>((dtr ? 0x0101u : 0x0100u) | (rts ? 0x0202u : 0x0200u));
    return usb_serial_ctrl(d, 0x41u, kCpReqSetMhs, val, d->fn.ctrl_iface) >= 0;
}

bool cp210x_set_break(UsbSerial* d, bool on) {
    return usb_serial_ctrl(d, 0x41u, kCpReqSetBreak, on ? 1u : 0u, d->fn.ctrl_iface) >= 0;
}

bool cp210x_configure(UsbSerial* d, const LineConfig& line) {
    const uint32_t baud = line.baud ? line.baud : 115200u;
    uint8_t le_baud[4];
    abi::wr_le32(le_baud, baud);
    bool ok_b = false;
    if (!(d->chip_flags & 2u)) {
        ok_b = usb_serial_ctrl(d, 0x41u, kCpReqSetBaud, 0u, d->fn.ctrl_iface, le_baud, sizeof(le_baud)) >= 0;
        if (!ok_b) d->chip_flags |= 2u; // fall back to legacy CP2101 SET_BAUDDIV
    }
    if (!ok_b) {
        uint32_t div = (3686400u + baud / 2u) / baud;
        if (div < 1u) div = 1u;
        if (div > 0xFFFFu) div = 0xFFFFu;
        ok_b = usb_serial_ctrl(d, 0x41u, kCpReqSetBaudDiv, static_cast<uint16_t>(div), d->fn.ctrl_iface) >= 0;
    }

    const uint16_t bits = static_cast<uint16_t>((line.data_bits >= 5u && line.data_bits <= 8u) ? line.data_bits : 8u);
    const uint16_t par  = (line.parity == 'o') ? 1u : (line.parity == 'e' ? 2u : 0u);
    const uint16_t stop = (line.stop_bits == 2u) ? 2u : 0u;
    const uint16_t lctl = static_cast<uint16_t>((bits << 8) | (par << 4) | stop);
    const bool ok_l = usb_serial_ctrl(d, 0x41u, kCpReqSetLineCtl, lctl, d->fn.ctrl_iface) >= 0;
    const bool ok_m = cp210x_set_modem(d, line.dtr, line.rts);
    return ok_b && ok_l && ok_m;
}

// ============================================================================
// 5. WCH CH340 / CH341 (CH340G/C/E/K, CH341A/T)
// ============================================================================

constexpr uint8_t kChReqReadVer   = 0x5Fu;
constexpr uint8_t kChReqReadReg   = 0x95u;
constexpr uint8_t kChReqWriteReg  = 0x9Au;
constexpr uint8_t kChReqInit      = 0xA1u;
constexpr uint8_t kChReqModemCtrl = 0xA4u;

constexpr uint16_t kChRegBreak    = 0x05u;
constexpr uint16_t kChRegPresc    = 0x12u;
constexpr uint16_t kChRegDiv      = 0x13u;
constexpr uint16_t kChRegLcr      = 0x18u;
constexpr uint16_t kChRegLcr2     = 0x25u;

void ch34x_calc_baud(uint32_t baud, uint16_t* out_1312, uint16_t* out_0f2c) {
    if (!baud) baud = 115200u;
    // 8 clock tap combinations from CH340/CH341 48 MHz oscillator:
    // low byte = 0x80 | (fast ? 0x04 : 0) | ps (0..3); clock = (fast ? 12M : 6M) / 8^(3-ps).
    struct Tap { uint32_t clk_x4; uint8_t code; };
    static constexpr Tap kTaps[8] = {
        { 48000000u, 0x87u }, // 12,000,000 Hz
        { 24000000u, 0x83u }, //  6,000,000 Hz
        {  6000000u, 0x86u }, //  1,500,000 Hz
        {  3000000u, 0x82u }, //    750,000 Hz
        {   750000u, 0x85u }, //    187,500 Hz
        {   375000u, 0x81u }, //     93,750 Hz
        {    93750u, 0x84u }, //     23,437.5 Hz
        {    46875u, 0x80u }, //     11,718.75 Hz
    };
    uint32_t best_err = ~0u;
    uint16_t best_1312 = 0xCC83u; // 115200 default
    for (const Tap& t : kTaps) {
        const uint64_t denom = uint64_t{baud} * 4u;
        uint32_t div = static_cast<uint32_t>((uint64_t{t.clk_x4} + denom / 2u) / denom);
        if (div < 2u || div > 255u) continue;
        const uint32_t actual = static_cast<uint32_t>((uint64_t{t.clk_x4} + (uint64_t{div} * 2u)) / (uint64_t{div} * 4u));
        const uint32_t err = actual > baud ? actual - baud : baud - actual;
        if (err < best_err) {
            best_err = err;
            best_1312 = static_cast<uint16_t>(((256u - div) << 8) | t.code);
        }
    }
    *out_1312 = best_1312;
    *out_0f2c = 0x0007u;
}

bool ch34x_set_modem(UsbSerial* d, bool dtr, bool rts) {
    // Active-low DTR (bit 5) and RTS (bit 6).
    const uint16_t bits = static_cast<uint16_t>((dtr ? 0x20u : 0u) | (rts ? 0x40u : 0u));
    return usb_serial_ctrl(d, 0x40u, kChReqModemCtrl, static_cast<uint16_t>(~bits & 0xFFu), 0u) >= 0;
}

bool ch34x_set_break(UsbSerial* d, bool on) {
    uint8_t st[2] = { 0x01u, 0x00u };
    const uint16_t reg = static_cast<uint16_t>((kChRegLcr << 8) | kChRegBreak);
    (void)usb_serial_ctrl(d, 0xC0u, kChReqReadReg, reg, 0u, st, sizeof(st));
    if (on) {
        st[0] &= static_cast<uint8_t>(~0x01u);
        st[1] &= static_cast<uint8_t>(~0x40u);
    } else {
        st[0] |= 0x01u;
        st[1] |= 0x40u;
    }
    const uint16_t idx = static_cast<uint16_t>(st[0] | (static_cast<uint16_t>(st[1]) << 8));
    return usb_serial_ctrl(d, 0x40u, kChReqWriteReg, reg, idx) >= 0;
}

bool ch34x_setup(UsbSerial* d) {
    uint8_t ver[2]{};
    if (usb_serial_ctrl(d, 0xC0u, kChReqReadVer, 0u, 0u, ver, sizeof(ver)) < 0) return false;
    d->chip_variant = ver[0];
    if (usb_serial_ctrl(d, 0x40u, kChReqInit, 0u, 0u) < 0) return false;
    uint8_t st[2]{};
    (void)usb_serial_ctrl(d, 0xC0u, kChReqReadReg, static_cast<uint16_t>((kChRegLcr2 << 8) | kChRegLcr), 0u, st, sizeof(st));
    return true;
}

bool ch34x_configure(UsbSerial* d, const LineConfig& line) {
    uint16_t b1312 = 0, b0f2c = 0;
    ch34x_calc_baud(line.baud, &b1312, &b0f2c);

    uint8_t lcr = 0xC0u; // ENABLE_RX | ENABLE_TX
    const uint8_t db = (line.data_bits >= 5u && line.data_bits <= 8u) ? line.data_bits : 8u;
    lcr |= static_cast<uint8_t>(db - 5u);
    if (line.stop_bits == 2u) lcr |= 0x04u;
    if (line.parity == 'o') lcr |= 0x08u;
    else if (line.parity == 'e') lcr |= 0x18u;

    const bool ok1 = usb_serial_ctrl(d, 0x40u, kChReqWriteReg,
                                     static_cast<uint16_t>((kChRegLcr2 << 8) | kChRegLcr), lcr) >= 0;
    const bool ok2 = usb_serial_ctrl(d, 0x40u, kChReqWriteReg,
                                     static_cast<uint16_t>((kChRegDiv << 8) | kChRegPresc), b1312) >= 0;
    const bool ok3 = usb_serial_ctrl(d, 0x40u, kChReqWriteReg, 0x0F2Cu, b0f2c) >= 0;
    const bool ok4 = ch34x_set_modem(d, line.dtr, line.rts);
    return ok1 && ok2 && ok3 && ok4;
}

void ch34x_notify(UsbSerial* d, const uint8_t* pkt, uint32_t len) {
    if (len < 4u) return;
    // Byte 2 carries active-low modem input status bits: bit0=CTS, bit1=DSR, bit2=RI, bit3=DCD.
    const uint8_t st = static_cast<uint8_t>(~pkt[2]);
    d->modem_status = ((st & 0x01u) ? kModemCts : 0u) |
                      ((st & 0x02u) ? kModemDsr : 0u) |
                      ((st & 0x04u) ? kModemRi  : 0u) |
                      ((st & 0x08u) ? kModemDcd : 0u);
}

} // namespace

const UsbSerialOps kUsbSerialCdcAcm = {
    "cdc-acm",
    usb::UsbSerialKind::kCdcAcm,
    nullptr,
    cdc_configure,
    usb_serial_cdc_control_line_state,
    usb_serial_cdc_send_break,
    nullptr,
    usb_serial_cdc_notify,
    nullptr,
};

const UsbSerialOps kUsbSerialPl2303 = {
    "pl2303",
    usb::UsbSerialKind::kPl2303,
    pl2303_setup,
    pl2303_configure,
    usb_serial_cdc_control_line_state,
    usb_serial_cdc_send_break,
    nullptr,
    usb_serial_cdc_notify,
    nullptr,
};

const UsbSerialOps kUsbSerialFtdi = {
    "ftdi",
    usb::UsbSerialKind::kFtdi,
    ftdi_setup,
    ftdi_configure,
    ftdi_set_modem,
    ftdi_set_break,
    ftdi_rx_decode,
    nullptr,
    nullptr,
};

const UsbSerialOps kUsbSerialCp210x = {
    "cp210x",
    usb::UsbSerialKind::kCp210x,
    cp210x_setup,
    cp210x_configure,
    cp210x_set_modem,
    cp210x_set_break,
    nullptr,
    nullptr,
    cp210x_close,
};

const UsbSerialOps kUsbSerialCh34x = {
    "ch34x",
    usb::UsbSerialKind::kCh34x,
    ch34x_setup,
    ch34x_configure,
    ch34x_set_modem,
    ch34x_set_break,
    nullptr,
    ch34x_notify,
    nullptr,
};

} // namespace serial
