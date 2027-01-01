// vrtl: Win16 Video for Windows stream and decompression APIs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "avi.h"
#include "movie_overlay.h"
#include "indeo4.h"
#include <memory>
#include <stdint.h>
#include <vector>

namespace vrtl {

class Win;

class WinAvi {
public:
    uint32_t dispatch(Win& w, bool msvideo, uint16_t ordinal, uint32_t args);

private:
    struct Stream {
        std::shared_ptr<Avi> clip;
        bool audio = false;
    };
    struct Codec {
        bool used = false;
        uint32_t width = 0, height = 0;
        std::unique_ptr<Indeo4> decoder;
        std::vector<uint32_t> pixels;
        std::vector<uint8_t> palette;
    };
    std::vector<Stream> _streams;
    std::vector<Codec> _codecs;
    uint32_t codec(Win& w, uint16_t ordinal, uint32_t args);
};

}
