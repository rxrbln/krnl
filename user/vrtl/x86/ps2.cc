// vrtl: the 8042 keyboard controller
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "ps2.h"

namespace vrtl {

using namespace hw;

namespace {

// Multi-byte reply continuation states stored in _command (disjoint from 8042 command bytes).
constexpr uint8_t kPendingKbdReset = 0x01;
constexpr uint8_t kPendingKbdId1 = 0x02;
constexpr uint8_t kPendingKbdId2 = 0x03;
constexpr uint8_t kPendingAuxReset1 = 0x04;
constexpr uint8_t kPendingAuxReset2 = 0x05;
constexpr uint8_t kPendingAuxId = 0x06;
constexpr uint8_t kPendingAuxStat1 = 0x07;
constexpr uint8_t kPendingAuxStat2 = 0x08;
constexpr uint8_t kPendingAuxStat3 = 0x09;

constexpr uint8_t kPs2Ack = 0xFA, kPs2BatOk = 0xAA, kPs2Echo = 0xEE;
constexpr uint8_t kPs2CmdDisableAux = 0xA7, kPs2CmdTestAux = 0xA9, kPs2CmdDisableKbd = 0xAD;
constexpr uint8_t kPs2CmdReadOutput = 0xD0, kPs2CmdWriteKbdOut = 0xD2, kPs2CmdWriteAuxOut = 0xD3;

} // namespace

void Ps2::answer(uint8_t v, uint8_t status) {
    _data = v;
    _status = static_cast<uint8_t>(kIdle | kPs2StatOutFull | status);
}

void Ps2::io(uint16_t port, bool in, uint8_t& v) {
    if (in) {
        v = port == kPs2Stat ? _status : _data;
        if (port == kPs2Data) {
            _status = kIdle;
            switch (_command) {
            case kPendingKbdReset: _command = 0; answer(kPs2BatOk); break;
            case kPendingKbdId1: _command = kPendingKbdId2; answer(0xAB); break;
            case kPendingKbdId2: _command = 0; answer(0x41); break;
            case kPendingAuxReset1: _command = kPendingAuxReset2; answer(kPs2BatOk, kPs2StatAux); break;
            case kPendingAuxReset2: _command = 0; answer(0x00, kPs2StatAux); break;
            case kPendingAuxId: _command = 0; answer(0x00, kPs2StatAux); break;
            case kPendingAuxStat1: _command = kPendingAuxStat2; answer(0x00, kPs2StatAux); break;
            case kPendingAuxStat2: _command = kPendingAuxStat3; answer(0x02, kPs2StatAux); break;
            case kPendingAuxStat3: _command = 0; answer(0x64, kPs2StatAux); break;
            default: break;
            }
        }
    } else if (port == kPs2Cmd) {
        _command = 0;
        switch (v) {
        case kPs2CmdReadConfig: return answer(_config);
        case kPs2CmdTest: return answer(kPs2TestOk);
        case kPs2CmdTestKbd: return answer(0);
        case kPs2CmdTestAux: return answer(0);
        case kPs2CmdDisableAux: _config |= kPs2ConfigAuxOff; return;
        case kPs2CmdEnableAux: _config &= static_cast<uint8_t>(~kPs2ConfigAuxOff); return;
        case kPs2CmdDisableKbd: _config |= kPs2ConfigKbdOff; return;
        case kPs2CmdEnableKbd: _config &= static_cast<uint8_t>(~kPs2ConfigKbdOff); return;
        case kPs2CmdReadOutput: return answer(0x03); // system reset + A20 enabled
        case kPs2CmdWriteConfig:
        case kPs2CmdWriteAux:
        case kPs2CmdWriteOutput:
        case kPs2CmdWriteKbdOut:
        case kPs2CmdWriteAuxOut: _command = v; return;
        case kPs2CmdReset: _reset = true; return;
        default: return;
        }
    } else {
        const uint8_t command = _command;
        _command = 0;
        if (command == kPs2CmdWriteConfig) {
            _config = v;
        } else if (command == kPs2CmdWriteOutput) {
            if (!(v & 1u)) _reset = true;
        } else if (command == kPs2CmdWriteKbdOut) {
            answer(v);
        } else if (command == kPs2CmdWriteAuxOut) {
            answer(v, kPs2StatAux);
        } else if (command == kPs2CmdWriteAux) {
            answer(kPs2Ack, kPs2StatAux);
            if (v == 0xFF) _command = kPendingAuxReset1;
            else if (v == 0xF2) _command = kPendingAuxId;
            else if (v == 0xE9) _command = kPendingAuxStat1;
        } else {
            // Direct keyboard command/data byte on port 0x60
            if (v == kPs2Echo) {
                answer(kPs2Echo);
            } else if (v == 0xFF) {
                _keys.clear(), _next = 0;
                answer(kPs2Ack);
                _command = kPendingKbdReset;
            } else if (v == 0xF2) {
                answer(kPs2Ack);
                _command = kPendingKbdId1;
            } else {
                answer(kPs2Ack);
            }
        }
    }
}

void Ps2::next_key() {
    if (_next == _keys.size() || (_status & kPs2StatOutFull)) return;
    answer(_keys[_next++]);
    if (_next == _keys.size()) _keys.clear(), _next = 0;
}

} // namespace vrtl
