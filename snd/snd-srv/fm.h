// /dev/snd/opl3: serves a real hardware ISA OPL2/OPL3 chip when present
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/audio.h"
#include "drivers/snd_drv.h"

namespace snd {

class Fm {
public:
    void init(Opl3Dev* chip) { _chip = chip; }
    bool available() const { return _chip != nullptr; }

    int32_t open();
    void close(uint32_t id);
    int32_t write(uint32_t id, const char* p, size_t n);
    size_t status(uint32_t id, char* out, size_t room) const;

private:
    void set(uint32_t bank, uint8_t reg, uint8_t value);
    void reset();
    void note(uint32_t channel, uint32_t hz, bool on);

    Opl3Dev* _chip = nullptr;
    uint32_t _last_id = 0, _open_id = 0;
};

} // namespace snd
