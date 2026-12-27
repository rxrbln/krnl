// Microsoft HID-over-I2C v1.0 transport driver (modern ELAN/Synaptics/ALPS/Goodix/FocalTech/Cirque touchpads)
// Discovers devices via ACPI PNP0C50/ACPI0C50 (_CRS I2cSerialBusV2 + _DSM) or DesignWare I2C probe,
// switches Precision Touchpads into multitouch mode, and feeds reports into shared hid::Input.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "acpi/client/client.h"
#include "common/klog.h"
#include "common/mem.h"
#include "core/hid_input.h"
#include "drivers/hid_drv.h"
#include "i2c/client/client.h"

namespace hid {
namespace {

// Microsoft HID-over-I2C v1.0 opcodes (high byte of command word).
constexpr uint8_t kOpReset     = 0x01u;
constexpr uint8_t kOpSetReport = 0x03u;
constexpr uint8_t kOpSetPower  = 0x08u;

constexpr uint8_t kPowerOn     = 0x00u;
constexpr uint8_t kPowerSleep  = 0x01u;
constexpr uint8_t kReportTypeFeature = 0x03u;

constexpr uint16_t kHidDescLen     = 0x001Eu; // 30 bytes
constexpr uint16_t kHidDescVersion = 0x0100u; // v1.00

// ACPI HID-over-I2C _DSM UUID: 3cdff6f7-4267-4555-ad05-b30a3d8938de (little-endian GUID bytes).
constexpr uint8_t kI2cHidDsmUuid[16] = {
    0xF7u, 0xF6u, 0xDFu, 0x3Cu, 0x67u, 0x42u, 0x55u, 0x45u,
    0xADu, 0x05u, 0xB3u, 0x0Au, 0x3Du, 0x89u, 0x38u, 0xDEu,
};

struct [[gnu::packed]] I2cHidDesc {
    uint16_t desc_length;
    uint16_t bcd_version;
    uint16_t report_desc_length;
    uint16_t report_desc_register;
    uint16_t input_register;
    uint16_t max_input_length;
    uint16_t output_register;
    uint16_t max_output_length;
    uint16_t command_register;
    uint16_t data_register;
    uint16_t vendor_id;
    uint16_t product_id;
    uint16_t version_id;
    uint32_t reserved;
};
static_assert(sizeof(I2cHidDesc) == 30, "I2C-HID descriptor must be 30 bytes");

struct AcpiCandidate {
    uint16_t addr = 0;
    uint16_t desc_reg = 0;
};

constexpr size_t kMaxI2cHidDevs = 4;
constexpr size_t kMaxAcpiCandidates = 8;

struct I2cHidInst {
    i2c::Client* client = nullptr;
    uint32_t     bus_index = 0;
    uint16_t     addr = 0;
    uint16_t     desc_reg = 0;
    I2cHidDesc   desc{};
    Input        input{};
    uint8_t      pkt_buf[128]{};
    uint32_t     read_errs = 0;
    uint64_t     next_idle_read = 0;
    bool         active = false;
};

struct I2cHidDriver {
    HidDev     base{};
    I2cHidInst devs[kMaxI2cHidDevs]{};
    size_t     count = 0;
};

I2cHidDriver g_i2c_hid{};

bool str_eq(const char* a, const char* b) {
    while (*a && *a == *b) ++a, ++b;
    return *a == *b;
}

void delay_ms(abi::IoRing& ring, uint32_t ms) {
    // Yield briefly using kSleep / bounded loop.
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, ms, 0, 62)) < 0) {
        for (uint32_t i = 0; i < ms * 4000u; ++i) asm volatile("" ::: "memory");
    }
}

// Parse ACPI _CRS buffer for an I2cSerialBusV2 (tag 0x8E, SerialBusType == 1) 7-bit address.
bool parse_crs_i2c_addr(const uint8_t* buf, size_t len, uint16_t* addr_out) {
    size_t pos = 0;
    while (pos < len) {
        const uint8_t tag = buf[pos];
        if ((tag & 0x80u) == 0u) {
            // Small resource descriptor: bits 2..0 = length
            const size_t slen = tag & 0x07u;
            if ((tag >> 3) == 0x0Fu) break; // End Tag
            if (pos + 1u + slen > len) break;
            pos += 1u + slen;
            continue;
        }
        // Large resource descriptor: 1 byte tag + 2 bytes LE length
        if (pos + 3u > len) break;
        const size_t llen = static_cast<size_t>(abi::rd_le16(buf + pos + 1u));
        if (pos + 3u + llen > len) break;
        // Tag 0x8E = Generic Serial Bus Connection Descriptor; byte +5 = SerialBusType (1 = I2C).
        // Per ACPI 6.x Table 6-226:
        //   +0: tag (0x8E), +1..2: length, +3: rev, +4: res_src_idx, +5: type (1=I2C),
        //   +6: gen_flags, +7..8: type_flags, +9: type_rev, +10..11: type_data_len,
        //   +12..15: connection_speed, +16..17: slave_address (LE16)
        if (tag == 0x8Eu && llen >= 15u && buf[pos + 5u] == 1u) {
            const uint16_t addr = abi::rd_le16(buf + pos + 16u) & 0x3FFu;
            if (addr >= 0x08u && addr <= 0x77u) {
                *addr_out = addr;
                return true;
            }
        }
        pos += 3u + llen;
    }
    return false;
}

// Discover ACPI PNP0C50 / ACPI0C50 I2C-HID devices and extract (i2c_addr, hid_desc_reg).
size_t discover_acpi_candidates(abi::IoRing& ring, AcpiCandidate* out, size_t cap) {
    acpi::Client acpi(ring);
    size_t found = 0;
    auto visit = [&](const char* path) {
        if (found >= cap) return;
        // 1. Evaluate _DSM(UUID, 1, 1, {}) to obtain wHIDDescRegister.
        acpi::Writer args;
        args.data(abi::kAcpiBuffer, kI2cHidDsmUuid, sizeof(kI2cHidDsmUuid))
            .num(1u)
            .num(1u)
            .package(0u);
        uint64_t desc_reg = 0;
        if (acpi.eval(path, "_DSM", &args) != 0) return;
        {
            acpi::Reader rd = acpi.reply();
            if (!rd.next_int(desc_reg) || desc_reg > 0xFFFFu) return;
        }
        // 2. Evaluate _CRS to extract the 7-bit I2C slave address.
        if (acpi.eval(path, "_CRS") != 0) return;
        acpi::Reader rd = acpi.reply();
        acpi::Reader::Item it{};
        if (!rd.next(it) || it.type != abi::kAcpiBuffer || !it.data) return;
        uint16_t addr = 0;
        if (!parse_crs_i2c_addr(it.data, it.len, &addr)) return;

        for (size_t i = 0; i < found; ++i) {
            if (out[i].addr == addr && out[i].desc_reg == static_cast<uint16_t>(desc_reg)) return;
        }
        out[found++] = {addr, static_cast<uint16_t>(desc_reg)};
    };
    acpi.each("PNP0C50", visit);
    acpi.each("ACPI0C50", visit);
    return found;
}

bool i2c_hid_read_reg(i2c::Client& cli, uint16_t addr, uint16_t reg, uint8_t* out, uint16_t len) {
    const uint8_t reg_le[2] = {static_cast<uint8_t>(reg & 0xFFu), static_cast<uint8_t>(reg >> 8)};
    abi::I2cMsg msgs[2]{};
    msgs[0].addr  = addr;
    msgs[0].flags = 0;
    msgs[0].len   = 2;
    msgs[1].addr  = addr;
    msgs[1].flags = abi::kI2cMsgRead;
    msgs[1].len   = len;
    return cli.xfer(msgs, 2, reg_le, 2, out, len, abi::kI2cReqForce) == static_cast<int32_t>(len);
}

bool i2c_hid_write_raw(i2c::Client& cli, uint16_t addr, const uint8_t* data, uint16_t len) {
    abi::I2cMsg msg{};
    msg.addr  = addr;
    msg.flags = 0;
    msg.len   = len;
    return cli.xfer(&msg, 1, data, len, nullptr, 0, abi::kI2cReqForce) >= 0;
}

int32_t i2c_hid_read_raw(i2c::Client& cli, uint16_t addr, uint8_t* out, uint16_t len) {
    abi::I2cMsg msg{};
    msg.addr  = addr;
    msg.flags = abi::kI2cMsgRead;
    msg.len   = len;
    return cli.xfer(&msg, 1, nullptr, 0, out, len, abi::kI2cReqForce);
}

bool i2c_hid_send_cmd(i2c::Client& cli, uint16_t addr, uint16_t cmd_reg, uint8_t opcode, uint8_t arg) {
    const uint8_t cmd[4] = {
        static_cast<uint8_t>(cmd_reg & 0xFFu), static_cast<uint8_t>(cmd_reg >> 8),
        arg, opcode,
    };
    return i2c_hid_write_raw(cli, addr, cmd, sizeof(cmd));
}

bool i2c_hid_set_feature(i2c::Client& cli, uint16_t addr, const I2cHidDesc& d, bool numbered,
                         uint8_t rid, const uint8_t* pay, size_t pay_len) {
    uint8_t buf[96]{};
    size_t n = 0;
    // [cmd_reg_lo, cmd_reg_hi, (report_type<<4)|(rid<15?rid:15), kOpSetReport]
    buf[n++] = static_cast<uint8_t>(d.command_register & 0xFFu);
    buf[n++] = static_cast<uint8_t>(d.command_register >> 8);
    buf[n++] = static_cast<uint8_t>((kReportTypeFeature << 4) | (rid < 15u ? rid : 15u));
    buf[n++] = kOpSetReport;
    if (rid >= 15u) buf[n++] = rid;
    // [data_reg_lo, data_reg_hi, data_len_lo, data_len_hi, (optional rid), payload...]
    buf[n++] = static_cast<uint8_t>(d.data_register & 0xFFu);
    buf[n++] = static_cast<uint8_t>(d.data_register >> 8);
    const bool include_id = numbered && rid != 0u;
    const uint16_t data_len = static_cast<uint16_t>(2u + (include_id ? 1u : 0u) + pay_len);
    if (n + data_len > sizeof(buf)) return false;
    buf[n++] = static_cast<uint8_t>(data_len & 0xFFu);
    buf[n++] = static_cast<uint8_t>(data_len >> 8);
    if (include_id) buf[n++] = rid;
    if (pay_len) {
        __builtin_memcpy(buf + n, pay, pay_len);
        n += pay_len;
    }
    return i2c_hid_write_raw(cli, addr, buf, static_cast<uint16_t>(n));
}

bool decode_hid_desc(const uint8_t raw[30], I2cHidDesc* out) {
    out->desc_length          = abi::rd_le16(raw + 0);
    out->bcd_version          = abi::rd_le16(raw + 2);
    out->report_desc_length   = abi::rd_le16(raw + 4);
    out->report_desc_register = abi::rd_le16(raw + 6);
    out->input_register       = abi::rd_le16(raw + 8);
    out->max_input_length     = abi::rd_le16(raw + 10);
    out->output_register      = abi::rd_le16(raw + 12);
    out->max_output_length    = abi::rd_le16(raw + 14);
    out->command_register     = abi::rd_le16(raw + 16);
    out->data_register        = abi::rd_le16(raw + 18);
    out->vendor_id            = abi::rd_le16(raw + 20);
    out->product_id           = abi::rd_le16(raw + 22);
    out->version_id           = abi::rd_le16(raw + 24);
    out->reserved             = abi::rd_le32(raw + 26);

    if (out->desc_length != kHidDescLen) return false;
    if (out->bcd_version != kHidDescVersion) return false;
    if (out->report_desc_length < 16u || out->report_desc_length > abi::kI2cIoMax - sizeof(abi::I2cResp)) return false;
    if (out->max_input_length < 4u || out->max_input_length > 1024u) return false;
    return true;
}

bool attach_i2c_hid(abi::IoRing& ring, uint32_t bus_idx, uint16_t addr, uint16_t desc_reg, I2cHidInst& inst) {
    auto* cli = static_cast<i2c::Client*>(usr::malloc(sizeof(i2c::Client)));
    if (!cli) return false;
    new (cli) i2c::Client(ring);
    if (!cli->open_index(bus_idx)) {
        usr::destroy(cli);
        return false;
    }

    // 1. Read and validate the 30-byte HID-over-I2C descriptor.
    uint8_t raw_desc[30]{};
    if (!i2c_hid_read_reg(*cli, addr, desc_reg, raw_desc, sizeof(raw_desc)) ||
        !decode_hid_desc(raw_desc, &inst.desc)) {
        usr::destroy(cli);
        return false;
    }

    // 2. Power ON and RESET per HID-over-I2C v1.0 section 7.2.1 & 7.2.8.
    (void)i2c_hid_send_cmd(*cli, addr, inst.desc.command_register, kOpSetPower, kPowerOn);
    delay_ms(ring, 2);
    (void)i2c_hid_send_cmd(*cli, addr, inst.desc.command_register, kOpReset, 0);
    // Drain the 2-byte 0x0000 reset completion sentinel (bounded 50 ms wait).
    for (uint32_t t = 0; t < 10u; ++t) {
        delay_ms(ring, 5);
        uint8_t sentinel[2]{0xFFu, 0xFFu};
        if (i2c_hid_read_raw(*cli, addr, sentinel, 2) == 2 && sentinel[0] == 0u && sentinel[1] == 0u) break;
    }

    // 3. Read the HID Report Descriptor and initialize shared hid::Input.
    usr::Vec<uint8_t> rdesc;
    if (!rdesc.resize(inst.desc.report_desc_length) ||
        !i2c_hid_read_reg(*cli, addr, inst.desc.report_desc_register, rdesc.data(), inst.desc.report_desc_length) ||
        !inst.input.init(rdesc.data(), rdesc.size())) {
        usr::destroy(cli);
        return false;
    }

    // 4. Switch Precision Touchpads into full multitouch mode via SET_REPORT(Feature).
    bool ptp_enabled = false;
    if (inst.input.touchpad()) {
        uint8_t rid = 0;
        uint8_t pay[64]{};
        size_t pay_len = 0;
        if (inst.input.ptp_mode_report(&rid, pay, sizeof(pay), &pay_len) &&
            i2c_hid_set_feature(*cli, addr, inst.desc, inst.input.map().numbered, rid, pay, pay_len)) {
            ptp_enabled = true;
            inst.input.set_touchpad_active(true);
            if (inst.input.ptp_selective_report(&rid, pay, sizeof(pay), &pay_len)) {
                (void)i2c_hid_set_feature(*cli, addr, inst.desc, inst.input.map().numbered, rid, pay, pay_len);
            }
        }
    }

    inst.client = cli;
    inst.bus_index = bus_idx;
    inst.addr = addr;
    inst.desc_reg = desc_reg;
    inst.read_errs = 0;
    inst.active = true;

    usr::KlogLine(ring).s("i2c-hid: bus=").u(bus_idx)
                       .s(" addr=0x").x(addr, 2)
                       .s(" vid:pid=").x(inst.desc.vendor_id, 4).s(":").x(inst.desc.product_id, 4)
                       .s(" rdesc=").u(inst.desc.report_desc_length)
                       .s(" maxin=").u(inst.desc.max_input_length)
                       .s(inst.input.touchpad() ? (ptp_enabled ? " [PTP touchpad]" : " [touchpad]") : " [hid]");
    return true;
}

void i2c_hid_poll_hw(HidDev* self, abi::IoRing& ring, const EventSink& sink) {
    auto* drv = reinterpret_cast<I2cHidDriver*>(self);
    for (size_t i = 0; i < drv->count; ++i) {
        I2cHidInst& inst = drv->devs[i];
        if (!inst.active || !inst.client) continue;
        // Keep draining pointer reports without doing a synchronous I2C transfer
        // on every HID wakeup when no application is reading the pointer.
        if (!sink.pointer_open && inst.input.pointer_only()) {
            uint64_t sec;
            uint32_t ns;
            if (usr::clock_monotonic(ring, &sec, &ns)) {
                const uint64_t ms = sec * 1000 + ns / 1000000;
                if (ms < inst.next_idle_read) continue;
                inst.next_idle_read = ms + 100;
            }
        } else {
            inst.next_idle_read = 0;
        }
        uint16_t read_len = inst.desc.max_input_length;
        if (read_len > sizeof(inst.pkt_buf)) read_len = static_cast<uint16_t>(sizeof(inst.pkt_buf));

        // Drain up to 4 queued reports per poll tick without starving other HID devices.
        for (uint32_t k = 0; k < 4u; ++k) {
            const int32_t n = i2c_hid_read_raw(*inst.client, inst.addr, inst.pkt_buf, read_len);
            if (n < 2) {
                ++inst.read_errs;
                break;
            }
            inst.read_errs = 0;
            const uint16_t pkt_len = abi::rd_le16(inst.pkt_buf);
            // 0x0000 or 0xFFFF means no pending input report.
            if (pkt_len < 3u || pkt_len == 0xFFFFu || pkt_len > static_cast<uint16_t>(n)) break;
            inst.input.report(inst.pkt_buf + 2, pkt_len - 2u, sink);
        }
    }
}

void i2c_hid_suspend(HidDev* self, abi::IoRing&) {
    auto* drv = reinterpret_cast<I2cHidDriver*>(self);
    for (size_t i = 0; i < drv->count; ++i) {
        I2cHidInst& inst = drv->devs[i];
        if (!inst.active || !inst.client) continue;
        (void)i2c_hid_send_cmd(*inst.client, inst.addr, inst.desc.command_register, kOpSetPower, kPowerSleep);
    }
}

void i2c_hid_resume(HidDev* self, abi::IoRing& ring) {
    auto* drv = reinterpret_cast<I2cHidDriver*>(self);
    for (size_t i = 0; i < drv->count; ++i) {
        I2cHidInst& inst = drv->devs[i];
        if (!inst.active || !inst.client) continue;
        (void)i2c_hid_send_cmd(*inst.client, inst.addr, inst.desc.command_register, kOpSetPower, kPowerOn);
        delay_ms(ring, 2);
        (void)i2c_hid_send_cmd(*inst.client, inst.addr, inst.desc.command_register, kOpReset, 0);
        for (uint32_t t = 0; t < 10u; ++t) {
            delay_ms(ring, 5);
            uint8_t sentinel[2]{0xFFu, 0xFFu};
            if (i2c_hid_read_raw(*inst.client, inst.addr, sentinel, 2) == 2 && sentinel[0] == 0u && sentinel[1] == 0u) break;
        }
        if (inst.input.touchpad()) {
            uint8_t rid = 0;
            uint8_t pay[64]{};
            size_t pay_len = 0;
            if (inst.input.ptp_mode_report(&rid, pay, sizeof(pay), &pay_len) &&
                i2c_hid_set_feature(*inst.client, inst.addr, inst.desc, inst.input.map().numbered, rid, pay, pay_len)) {
                inst.input.set_touchpad_active(true);
                if (inst.input.ptp_selective_report(&rid, pay, sizeof(pay), &pay_len)) {
                    (void)i2c_hid_set_feature(*inst.client, inst.addr, inst.desc, inst.input.map().numbered, rid, pay, pay_len);
                }
            }
        }
        inst.read_errs = 0;
        inst.next_idle_read = 0;
    }
}

} // namespace

HidDev* probe_i2c_hid(abi::IoRing& ring) {
    g_i2c_hid = I2cHidDriver{};

    // Enumerate raw-I2C-capable adapters exposed by i2c-srv (/dev/i2c/0..N).
    uint32_t raw_buses[8]{};
    bool is_dw_bus[8]{};
    size_t bus_count = 0;
    {
        i2c::Client probe_cli(ring);
        for (uint32_t idx = 0; idx < 16u && bus_count < 8u; ++idx) {
            abi::I2cAdapterInfo info{};
            if (!probe_cli.open_index(idx, &info)) break;
            if ((info.func & abi::kI2cFuncI2c) == 0u) continue;
            raw_buses[bus_count] = idx;
            is_dw_bus[bus_count] = str_eq(info.driver, "dw-i2c");
            ++bus_count;
        }
    }
    if (bus_count == 0) return nullptr;

    auto already_attached = [&](uint32_t bus_idx, uint16_t addr) {
        for (size_t i = 0; i < g_i2c_hid.count; ++i) {
            if (g_i2c_hid.devs[i].bus_index == bus_idx && g_i2c_hid.devs[i].addr == addr) return true;
        }
        return false;
    };

    // 1. Prefer ACPI PNP0C50 / ACPI0C50 (_DSM + _CRS) exact addresses and HID descriptor registers.
    AcpiCandidate acpi_cands[kMaxAcpiCandidates]{};
    const size_t acpi_count = discover_acpi_candidates(ring, acpi_cands, kMaxAcpiCandidates);
    for (size_t c = 0; c < acpi_count && g_i2c_hid.count < kMaxI2cHidDevs; ++c) {
        for (size_t b = 0; b < bus_count && g_i2c_hid.count < kMaxI2cHidDevs; ++b) {
            if (already_attached(raw_buses[b], acpi_cands[c].addr)) continue;
            if (attach_i2c_hid(ring, raw_buses[b], acpi_cands[c].addr, acpi_cands[c].desc_reg,
                               g_i2c_hid.devs[g_i2c_hid.count])) {
                ++g_i2c_hid.count;
                break;
            }
        }
    }

    // 2. Fallback: safely probe well-known modern laptop I2C-HID touchpad addresses on DesignWare I2C busses.
    if (g_i2c_hid.count == 0) {
        constexpr AcpiCandidate kCommonTouchpads[] = {
            {0x15u, 0x0001u}, // ELAN Precision Touchpad
            {0x2Cu, 0x0020u}, // Synaptics / ALPS / Cirque / ASUS PTP
            {0x2Cu, 0x0001u}, // Synaptics / ALPS alternate descriptor reg
            {0x20u, 0x0020u}, // Synaptics RMI4-over-HID
            {0x20u, 0x0001u}, // Synaptics alternate
            {0x38u, 0x0001u}, // FocalTech Precision Touchpad
            {0x4Cu, 0x0001u}, // PixArt / ITE Precision Touchpad
            {0x5Du, 0x0001u}, // Goodix Precision Touchpad
        };
        for (size_t b = 0; b < bus_count && g_i2c_hid.count < kMaxI2cHidDevs; ++b) {
            if (!is_dw_bus[b]) continue;
            for (const AcpiCandidate& cand : kCommonTouchpads) {
                if (g_i2c_hid.count >= kMaxI2cHidDevs) break;
                if (already_attached(raw_buses[b], cand.addr)) continue;
                if (attach_i2c_hid(ring, raw_buses[b], cand.addr, cand.desc_reg,
                                   g_i2c_hid.devs[g_i2c_hid.count])) {
                    ++g_i2c_hid.count;
                }
            }
        }
    }

    if (g_i2c_hid.count == 0) return nullptr;

    g_i2c_hid.base.name       = "i2c-hid";
    g_i2c_hid.base.hw_present = true;
    g_i2c_hid.base.poll_ms    = 8u; // ~125 Hz smooth touchpad polling
    g_i2c_hid.base.poll_hw    = i2c_hid_poll_hw;
    g_i2c_hid.base.suspend    = i2c_hid_suspend;
    g_i2c_hid.base.resume     = i2c_hid_resume;
    return &g_i2c_hid.base;
}

} // namespace hid
