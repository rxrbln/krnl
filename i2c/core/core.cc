// Generic I2C/SMBus core: transfers, SMBus emulation in both directions, PEC and probing
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/i2c.h"

namespace i2c {
namespace {

constexpr uint16_t kRd = abi::kI2cMsgRead;
constexpr uint16_t kRecvLen = abi::kI2cMsgRecvLen;

uint32_t op_func(SmbusOp op, bool read) {
    switch (op) {
    case SmbusOp::kQuick:         return abi::kI2cFuncQuick;
    case SmbusOp::kByte:          return read ? abi::kI2cFuncReadByte : abi::kI2cFuncWriteByte;
    case SmbusOp::kByteData:      return read ? abi::kI2cFuncReadByteData : abi::kI2cFuncWriteByteData;
    case SmbusOp::kWordData:      return read ? abi::kI2cFuncReadWordData : abi::kI2cFuncWriteWordData;
    case SmbusOp::kProcCall:      return abi::kI2cFuncProcCall;
    case SmbusOp::kBlockData:     return read ? abi::kI2cFuncReadBlockData : abi::kI2cFuncWriteBlockData;
    case SmbusOp::kBlockProcCall: return abi::kI2cFuncBlockProcCall;
    case SmbusOp::kI2cBlockData:  return read ? abi::kI2cFuncReadI2cBlock : abi::kI2cFuncWriteI2cBlock;
    }
    return 0;
}

void copy(uint8_t* dst, const uint8_t* src, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
}

uint8_t msg_pec(uint8_t crc, const Msg& m, size_t len) {
    const uint8_t a = static_cast<uint8_t>((m.addr << 1) | ((m.flags & kRd) ? 1u : 0u));
    crc = pec_crc8(crc, &a, 1);
    return pec_crc8(crc, m.buf, len);
}

int32_t native_retry(Adapter& ad, uint16_t addr, uint16_t flags, bool read, uint8_t cmd, SmbusOp op,
                     SmbusData* data) {
    int32_t r = abi::kErrInval;
    for (uint32_t t = 0; t <= ad.retries; ++t) {
        r = ad.ops->smbus_xfer(ad, addr, flags, read, cmd, op, data);
        if (r != abi::kI2cErrArbLost) break;
    }
    const bool counted = (op == SmbusOp::kBlockData && read) || op == SmbusOp::kBlockProcCall;
    if (r >= 0 && counted && (data->block[0] == 0 || data->block[0] > kBlockMax)) return abi::kI2cErrProto;
    return r;
}

// Linux i2c_smbus_xfer_emulated(): express one SMBus protocol as one or two I2C messages.
int32_t smbus_emulated(Adapter& ad, uint16_t addr, uint16_t flags, bool read, uint8_t cmd, SmbusOp op,
                       SmbusData* data) {
    uint8_t buf0[kBlockMax + 3]{}, buf1[kBlockMax + 3]{};
    Msg msg[2] = {{addr, 0, 1, buf0}, {addr, kRd, 0, buf1}};
    size_t n = read ? 2 : 1;
    const bool pec = (flags & kXferPec) && op != SmbusOp::kQuick && op != SmbusOp::kI2cBlockData;
    buf0[0] = cmd;
    switch (op) {
    case SmbusOp::kQuick:
        msg[0].len = 0;
        msg[0].flags = read ? kRd : 0;
        n = 1;
        break;
    case SmbusOp::kByte:
        if (read) {
            msg[0].flags = kRd;
            n = 1;
        }
        break;
    case SmbusOp::kByteData:
        if (read) {
            msg[1].len = 1;
        } else {
            msg[0].len = 2;
            buf0[1] = data->byte;
        }
        break;
    case SmbusOp::kWordData:
        if (read) {
            msg[1].len = 2;
        } else {
            msg[0].len = 3;
            buf0[1] = static_cast<uint8_t>(data->word);
            buf0[2] = static_cast<uint8_t>(data->word >> 8);
        }
        break;
    case SmbusOp::kProcCall:
        n = 2;
        read = true;
        msg[0].len = 3;
        msg[1].len = 2;
        buf0[1] = static_cast<uint8_t>(data->word);
        buf0[2] = static_cast<uint8_t>(data->word >> 8);
        break;
    case SmbusOp::kBlockData:
        if (read) {
            msg[1].flags |= kRecvLen;
            msg[1].len = 1;
        } else {
            if (data->block[0] == 0 || data->block[0] > kBlockMax) return abi::kErrInval;
            msg[0].len = static_cast<uint16_t>(data->block[0] + 2);
            copy(buf0 + 1, data->block, data->block[0] + 1u);
        }
        break;
    case SmbusOp::kBlockProcCall:
        if (data->block[0] == 0 || data->block[0] > kBlockMax) return abi::kErrInval;
        n = 2;
        read = true;
        msg[0].len = static_cast<uint16_t>(data->block[0] + 2);
        copy(buf0 + 1, data->block, data->block[0] + 1u);
        msg[1].flags |= kRecvLen;
        msg[1].len = 1;
        break;
    case SmbusOp::kI2cBlockData:
        if (data->block[0] == 0 || data->block[0] > kBlockMax) return abi::kErrInval;
        if (read) {
            msg[1].len = data->block[0];
        } else {
            msg[0].len = static_cast<uint16_t>(data->block[0] + 1);
            copy(buf0 + 1, data->block + 1, data->block[0]);
        }
        break;
    default:
        return abi::kErrNotImpl;
    }

    uint8_t partial = 0;
    if (pec) {
        if (!(msg[0].flags & kRd)) {
            if (n == 1) {
                buf0[msg[0].len] = msg_pec(0, msg[0], msg[0].len);
                ++msg[0].len;
            } else {
                partial = msg_pec(0, msg[0], msg[0].len);
            }
        }
        if (msg[n - 1].flags & kRd) ++msg[n - 1].len;
    }

    const int32_t st = transfer(ad, msg, n);
    if (st < 0) return st;
    if (static_cast<size_t>(st) != n) return abi::kI2cErrProto;

    if (pec && (msg[n - 1].flags & kRd)) {
        const Msg& m = msg[n - 1];
        if (m.len == 0 || msg_pec(partial, m, m.len - 1u) != m.buf[m.len - 1u]) return abi::kI2cErrPec;
    }
    if (!read) return 0;
    switch (op) {
    case SmbusOp::kByte:
        data->byte = buf0[0];
        break;
    case SmbusOp::kByteData:
        data->byte = buf1[0];
        break;
    case SmbusOp::kWordData:
    case SmbusOp::kProcCall:
        data->word = static_cast<uint16_t>(buf1[0] | (buf1[1] << 8));
        break;
    case SmbusOp::kI2cBlockData:
        copy(data->block + 1, buf1, data->block[0]);
        break;
    case SmbusOp::kBlockData:
    case SmbusOp::kBlockProcCall:
        if (buf1[0] == 0 || buf1[0] > kBlockMax) return abi::kI2cErrProto;
        copy(data->block, buf1, buf1[0] + 1u);
        break;
    default:
        break;
    }
    return 0;
}

// I2C messages on an SMBus-only controller, where an SMBus protocol has the same wire format.
int32_t xfer_over_smbus(Adapter& ad, Msg* m, size_t n) {
    if (!ad.ops || !ad.ops->smbus_xfer) return abi::kErrNotImpl;
    for (size_t i = 0; i < n; ++i) {
        if (m[i].flags & (abi::kI2cMsgTen | abi::kI2cMsgNoStart)) return abi::kErrNotImpl;
    }
    SmbusData d{};
    auto run = [&](uint16_t addr, bool rd, uint8_t cmd, SmbusOp op) -> int32_t {
        if (!(ad.hw_func & op_func(op, rd))) return abi::kErrNotImpl;
        return native_retry(ad, addr, 0, rd, cmd, op, &d);
    };
    if (n == 1) {
        Msg& a = m[0];
        const bool rd = (a.flags & kRd) != 0;
        int32_t r = abi::kErrNotImpl;
        if (a.flags & kRecvLen) {
            return abi::kErrNotImpl;
        } else if (a.len == 0) {
            r = run(a.addr, rd, 0, SmbusOp::kQuick);
        } else if (rd && a.len == 1) {
            r = run(a.addr, true, 0, SmbusOp::kByte);
            if (r >= 0) a.buf[0] = d.byte;
        } else if (rd) {
            return abi::kErrNotImpl;
        } else if (a.len == 1) {
            r = run(a.addr, false, a.buf[0], SmbusOp::kByte);
        } else if (a.len == 2 && (ad.hw_func & abi::kI2cFuncWriteByteData)) {
            d.byte = a.buf[1];
            r = run(a.addr, false, a.buf[0], SmbusOp::kByteData);
        } else if (a.len == 3 && (ad.hw_func & abi::kI2cFuncWriteWordData)) {
            d.word = static_cast<uint16_t>(a.buf[1] | (a.buf[2] << 8));
            r = run(a.addr, false, a.buf[0], SmbusOp::kWordData);
        } else if (a.len - 1u <= kBlockMax) {
            d.block[0] = static_cast<uint8_t>(a.len - 1u);
            copy(d.block + 1, a.buf + 1, a.len - 1u);
            r = run(a.addr, false, a.buf[0], SmbusOp::kI2cBlockData);
        }
        return r < 0 ? r : 1;
    }
    if (n != 2 || (m[0].flags & kRd) || !(m[1].flags & kRd) || m[0].addr != m[1].addr) return abi::kErrNotImpl;
    const Msg& w = m[0];
    Msg& r = m[1];
    int32_t st = abi::kErrNotImpl;
    if (w.len == 1 && (r.flags & kRecvLen)) {
        st = run(w.addr, true, w.buf[0], SmbusOp::kBlockData);
        if (st >= 0) {
            copy(r.buf, d.block, d.block[0] + 1u);
            r.len = static_cast<uint16_t>(d.block[0] + 1u);
        }
    } else if (w.len == 1 && r.len == 1 && (ad.hw_func & abi::kI2cFuncReadByteData)) {
        st = run(w.addr, true, w.buf[0], SmbusOp::kByteData);
        if (st >= 0) r.buf[0] = d.byte;
    } else if (w.len == 1 && r.len == 2 && (ad.hw_func & abi::kI2cFuncReadWordData)) {
        st = run(w.addr, true, w.buf[0], SmbusOp::kWordData);
        if (st >= 0) {
            r.buf[0] = static_cast<uint8_t>(d.word);
            r.buf[1] = static_cast<uint8_t>(d.word >> 8);
        }
    } else if (w.len == 1 && r.len >= 1 && r.len <= kBlockMax) {
        d.block[0] = static_cast<uint8_t>(r.len);
        st = run(w.addr, true, w.buf[0], SmbusOp::kI2cBlockData);
        if (st >= 0) copy(r.buf, d.block + 1, r.len);
    } else if (w.len == 3 && r.len == 2 && !(r.flags & kRecvLen)) {
        d.word = static_cast<uint16_t>(w.buf[1] | (w.buf[2] << 8));
        st = run(w.addr, false, w.buf[0], SmbusOp::kProcCall);
        if (st >= 0) {
            r.buf[0] = static_cast<uint8_t>(d.word);
            r.buf[1] = static_cast<uint8_t>(d.word >> 8);
        }
    }
    return st < 0 ? st : 2;
}

size_t append(char* dst, size_t pos, size_t cap, const char* s) {
    while (s && *s && pos + 1 < cap) dst[pos++] = *s++;
    dst[pos] = '\0';
    return pos;
}

} // namespace

void set_name(Adapter& ad, const char* a, const char* b, uint32_t hex) {
    size_t p = append(ad.name, 0, sizeof(ad.name), a);
    p = append(ad.name, p, sizeof(ad.name), b);
    if (hex == ~0u) return;
    char h[8] = " at ";
    p = append(ad.name, p, sizeof(ad.name), h);
    static constexpr char kHex[] = "0123456789abcdef";
    for (int s = 12; s >= 0; s -= 4) {
        h[0] = kHex[(hex >> s) & 0xFu];
        h[1] = '\0';
        p = append(ad.name, p, sizeof(ad.name), h);
    }
}

uint32_t functionality(const Adapter& ad) {
    uint32_t f = ad.hw_func;
    if (ad.ops && ad.ops->master_xfer) {
        f |= abi::kI2cFuncI2c | abi::kI2cFuncSmbusEmul;
        if (ad.no_zero_len) f &= ~abi::kI2cFuncQuick;
    }
    return f;
}

int32_t transfer(Adapter& ad, Msg* msgs, size_t n) {
    if (!msgs || n == 0 || n > abi::kI2cXferMaxMsgs) return abi::kErrInval;
    for (size_t i = 0; i < n; ++i) {
        if (msgs[i].len && !msgs[i].buf) return abi::kErrInval;
        if ((msgs[i].flags & abi::kI2cMsgTen) ? msgs[i].addr > 0x3FFu : msgs[i].addr > 0x7Fu) return abi::kErrInval;
    }
    if (!ad.ops) return abi::kErrNotImpl;
    if (!ad.ops->master_xfer) return xfer_over_smbus(ad, msgs, n);
    int32_t r = abi::kErrInval;
    for (uint32_t t = 0; t <= ad.retries; ++t) {
        r = ad.ops->master_xfer(ad, msgs, n);
        if (r != abi::kI2cErrArbLost) break;
    }
    if (r < 0) return r;
    return r == static_cast<int32_t>(n) ? r : abi::kI2cErrProto;
}

int32_t smbus_xfer(Adapter& ad, uint16_t addr, uint16_t flags, bool read, uint8_t cmd, SmbusOp op,
                   SmbusData* data) {
    if (addr > 0x7Fu || !ad.ops) return abi::kErrInval;
    SmbusData local{};
    if (!data) data = &local;
    const bool pec = (flags & kXferPec) != 0;
    const uint32_t need = op_func(op, read);
    if (!need) return abi::kErrNotImpl;
    if (ad.ops->smbus_xfer && (ad.hw_func & need) && (!pec || (ad.hw_func & abi::kI2cFuncSmbusPec))) {
        return native_retry(ad, addr, flags, read, cmd, op, data);
    }
    // The length comes from the slave: only for controllers that know kI2cMsgRecvLen
    const bool counted = (op == SmbusOp::kBlockData && read) || op == SmbusOp::kBlockProcCall;
    if (!ad.ops->master_xfer || (counted && !(ad.hw_func & abi::kI2cFuncReadBlockData))) return abi::kErrNotImpl;
    return smbus_emulated(ad, addr, flags, read, cmd, op, data);
}

int32_t smbus_quick(Adapter& ad, uint16_t addr, bool read) {
    return smbus_xfer(ad, addr, 0, read, 0, SmbusOp::kQuick, nullptr);
}

int32_t smbus_read_byte(Adapter& ad, uint16_t addr) {
    SmbusData d{};
    const int32_t r = smbus_xfer(ad, addr, 0, true, 0, SmbusOp::kByte, &d);
    return r < 0 ? r : d.byte;
}

int32_t smbus_write_byte(Adapter& ad, uint16_t addr, uint8_t val) {
    return smbus_xfer(ad, addr, 0, false, val, SmbusOp::kByte, nullptr);
}

int32_t smbus_read_byte_data(Adapter& ad, uint16_t addr, uint8_t cmd) {
    SmbusData d{};
    const int32_t r = smbus_xfer(ad, addr, 0, true, cmd, SmbusOp::kByteData, &d);
    return r < 0 ? r : d.byte;
}

int32_t smbus_write_byte_data(Adapter& ad, uint16_t addr, uint8_t cmd, uint8_t val) {
    SmbusData d{};
    d.byte = val;
    return smbus_xfer(ad, addr, 0, false, cmd, SmbusOp::kByteData, &d);
}

int32_t smbus_read_word_data(Adapter& ad, uint16_t addr, uint8_t cmd) {
    SmbusData d{};
    const int32_t r = smbus_xfer(ad, addr, 0, true, cmd, SmbusOp::kWordData, &d);
    return r < 0 ? r : d.word;
}

int32_t smbus_write_word_data(Adapter& ad, uint16_t addr, uint8_t cmd, uint16_t val) {
    SmbusData d{};
    d.word = val;
    return smbus_xfer(ad, addr, 0, false, cmd, SmbusOp::kWordData, &d);
}

int32_t smbus_read_word_swapped(Adapter& ad, uint16_t addr, uint8_t cmd) {
    const int32_t r = smbus_read_word_data(ad, addr, cmd);
    return r < 0 ? r : static_cast<int32_t>(((r & 0xFF) << 8) | ((r >> 8) & 0xFF));
}

int32_t smbus_read_block_data(Adapter& ad, uint16_t addr, uint8_t cmd, uint8_t* out) {
    SmbusData d{};
    const int32_t r = smbus_xfer(ad, addr, 0, true, cmd, SmbusOp::kBlockData, &d);
    if (r < 0) return r;
    copy(out, d.block + 1, d.block[0]);
    return d.block[0];
}

int32_t smbus_read_i2c_block(Adapter& ad, uint16_t addr, uint8_t cmd, uint8_t* out, uint8_t len) {
    if (len == 0 || len > kBlockMax) return abi::kErrInval;
    SmbusData d{};
    d.block[0] = len;
    const int32_t r = smbus_xfer(ad, addr, 0, true, cmd, SmbusOp::kI2cBlockData, &d);
    if (r < 0) return r;
    copy(out, d.block + 1, len);
    return len;
}

int32_t smbus_write_i2c_block(Adapter& ad, uint16_t addr, uint8_t cmd, const uint8_t* in, uint8_t len) {
    if (len == 0 || len > kBlockMax) return abi::kErrInval;
    SmbusData d{};
    d.block[0] = len;
    copy(d.block + 1, in, len);
    return smbus_xfer(ad, addr, 0, false, cmd, SmbusOp::kI2cBlockData, &d);
}

int32_t read_reg_block(Adapter& ad, uint16_t addr, uint8_t reg, uint8_t* out, size_t len) {
    if (!out || len == 0) return abi::kErrInval;
    const uint32_t f = functionality(ad);
    if (f & abi::kI2cFuncI2c) {
        size_t done = 0;
        while (done < len) {
            const size_t chunk = (len - done > 0xFFFFu) ? 0xFFFFu : len - done;
            uint8_t off = static_cast<uint8_t>(reg + done);
            Msg m[2] = {{addr, 0, 1, &off}, {addr, kRd, static_cast<uint16_t>(chunk), out + done}};
            const int32_t r = transfer(ad, m, 2);
            if (r < 0) return r;
            done += chunk;
        }
        return static_cast<int32_t>(len);
    }
    // A failing I2C block read (controller or device quirk) degrades to byte reads.
    bool block = (f & abi::kI2cFuncReadI2cBlock) != 0;
    for (size_t done = 0; done < len;) {
        const uint8_t off = static_cast<uint8_t>(reg + done);
        int32_t r = -1;
        if (block) {
            const uint8_t chunk = static_cast<uint8_t>((len - done > kBlockMax) ? kBlockMax : len - done);
            r = smbus_read_i2c_block(ad, addr, off, out + done, chunk);
            block = r > 0;
        }
        if (!block) {
            r = smbus_read_byte_data(ad, addr, off);
            if (r >= 0) {
                out[done] = static_cast<uint8_t>(r);
                r = 1;
            }
        }
        if (r < 0) return r;
        done += static_cast<size_t>(r);
    }
    return static_cast<int32_t>(len);
}

bool probe_address(Adapter& ad, uint16_t addr) {
    if (addr < 0x03u || addr > 0x77u) return false;
    const uint32_t f = functionality(ad);
    int32_t r;
    if (addr == 0x73u && (f & abi::kI2cFuncReadByteData)) {
        r = smbus_read_byte_data(ad, addr, 0);   // Fujitsu-Siemens hwmon chips, as Linux
    } else if ((addr & ~0x07u) == 0x30u || (addr & ~0x0Fu) == 0x50u || !(f & abi::kI2cFuncQuick)) {
        r = smbus_read_byte(ad, addr);
    } else {
        r = smbus_quick(ad, addr, false);
    }
    return r >= 0;
}

uint8_t pec_crc8(uint8_t crc, const uint8_t* p, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        crc = static_cast<uint8_t>(crc ^ p[i]);
        for (int b = 0; b < 8; ++b) crc = static_cast<uint8_t>((crc & 0x80u) ? (crc << 1) ^ 0x07u : crc << 1);
    }
    return crc;
}

const char* strerror(int32_t err) {
    switch (err) {
    case abi::kErrOk:          return "ok";
    case abi::kErrInval:       return "invalid argument";
    case abi::kErrPerm:        return "permission denied";
    case abi::kErrNoEnt:       return "no such adapter";
    case abi::kErrNoMem:       return "out of memory";
    case abi::kErrNotImpl:     return "not supported by adapter";
    case abi::kErrTimedOut:    return "timeout";
    case abi::kI2cErrNak:      return "no acknowledge";
    case abi::kI2cErrArbLost:  return "arbitration lost";
    case abi::kI2cErrBusy:     return "bus busy";
    case abi::kI2cErrProto:    return "protocol error";
    case abi::kI2cErrPec:      return "PEC mismatch";
    case abi::kI2cErrStuck:    return "bus stuck";
    case abi::kI2cErrDenied:   return "protected address";
    default:                   return "error";
    }
}

} // namespace i2c
