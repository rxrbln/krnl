// /dev/snd/midi: serves a real hardware ISA MPU-401 port when present
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/midi.h"

namespace snd {

int32_t Midi::open() {
    if (!_port || _open_id) return abi::kErrBusy;
    _open_id = _last_id = _last_id < INT32_MAX ? _last_id + 1u : 1u;
    return static_cast<int32_t>(_open_id);
}

void Midi::close(uint32_t id) {
    if (_open_id && _open_id == id) _open_id = 0;
}

int32_t Midi::write(uint32_t id, const uint8_t* p, size_t n) {
    if (!_port || !_open_id || _open_id != id || !n) return abi::kErrInval;
    return _port->write(_port, p, n);
}

int32_t Midi::read(uint32_t id, uint8_t* p, size_t n) {
    if (!_port || !_open_id || _open_id != id) return abi::kErrInval;
    return _port->read(_port, p, n);
}

} // namespace snd
