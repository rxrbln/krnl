// VideoCore IV control list packets as text for hang reports
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/cl.h"

namespace fb::vc4::cl {

namespace {

const char* name(uint8_t op) {
    switch (op) {
    case kHalt: return "halt";
    case kNop: return "nop";
    case kFlush: return "flush";
    case kFlushAllState: return "flush all state";
    case kStartTileBinning: return "start tile binning";
    case kIncrementSemaphore: return "increment semaphore";
    case kWaitSemaphore: return "wait semaphore";
    case kBranch: return "branch";
    case kBranchSubList: return "branch to sub list";
    case kReturn: return "return";
    case kStoreMs: return "store tile";
    case kStoreMsEof: return "store tile, end of frame";
    case kStoreFull: return "store full tile";
    case kLoadFull: return "load full tile";
    case kStoreGeneral: return "store general";
    case kLoadGeneral: return "load general";
    case kIndexedPrimList: return "indexed primitives";
    case kVertexArrayPrims: return "vertex array";
    case kPrimListFormat: return "primitive list format";
    case kGlShaderState: return "GL shader state";
    case kNvShaderState: return "NV shader state";
    case kVgShaderState: return "VG shader state";
    case kConfigBits: return "configuration bits";
    case kFlatShadeFlags: return "flat shade flags";
    case kPointSize: return "point size";
    case kLineWidth: return "line width";
    case kRhtX: return "RHT X boundary";
    case kDepthOffset: return "depth offset";
    case kClipWindow: return "clip window";
    case kViewportOffset: return "viewport offset";
    case kZClip: return "Z clipping planes";
    case kClipperXy: return "clipper XY scale";
    case kClipperZ: return "clipper Z scale";
    case kBinningConfig: return "binning configuration";
    case kRenderingConfig: return "rendering configuration";
    case kClearColors: return "clear colours";
    case kTileCoordinates: return "tile coordinates";
    default: return "unknown";
    }
}

} // namespace

void dump_packet(const uint8_t* p, char* out, size_t cap) {
    size_t n = 0;
    auto put = [&](const char* s) {
        while (*s && n + 1 < cap) out[n++] = *s++;
    };
    put(name(p[0]));
    for (uint32_t i = 1; i < length(p[0]); ++i) {
        const char hex[4] = {' ', "0123456789abcdef"[p[i] >> 4], "0123456789abcdef"[p[i] & 15], 0};
        put(hex);
    }
    if (cap) out[n] = 0;
}

} // namespace fb::vc4::cl
