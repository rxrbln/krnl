// /dev/snd/midi: serves a real hardware ISA MPU-401 port when present
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/snd_drv.h"

namespace snd {

class Midi {
public:
    void init(MidiDev* port) { _port = port; }
    bool available() const { return _port != nullptr; }

    int32_t open();
    void close(uint32_t id);
    int32_t write(uint32_t id, const uint8_t* p, size_t n);
    int32_t read(uint32_t id, uint8_t* p, size_t n);

private:
    MidiDev* _port = nullptr;
    uint32_t _last_id = 0, _open_id = 0;
};

} // namespace snd
