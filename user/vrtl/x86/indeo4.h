// vrtl: decoder for IV41 AVI packets
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

namespace vrtl {

class Indeo4 {
public:
    Indeo4(uint32_t width, uint32_t height);
    ~Indeo4();
    Indeo4(const Indeo4&) = delete;
    Indeo4& operator=(const Indeo4&) = delete;
    bool decode(const uint8_t* packet, uint32_t size, uint32_t* pixels);
private:
    struct State;
    State* _state;
};

}
