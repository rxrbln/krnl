// GPU mip-level, GEM import-right, and local-VRAM residency validation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#include "../../../gpu/gpu-srv/drm_cs.cc"
#include "../../../gpu/gpu-srv/drm_ctl.cc"

int main() {
    SurfaceView surface{};
    surface.width = 16;
    surface.height = 8;
    surface.stride = 64;
    surface.mip_levels = 3;
    uint32_t off = 0, width = 0, height = 0, pitch = 0;
    CHECK(tex_level(surface, 0, off, width, height, pitch) && width == 16 && height == 8 && pitch == 64);
    CHECK(tex_level(surface, 2, off, width, height, pitch) && width == 4 && height == 2 && pitch == 4);
    CHECK(!tex_level(surface, 3, off, width, height, pitch));
    CHECK(!tex_level(surface, 32, off, width, height, pitch));

    CHECK(!gem_import_rights_valid(0));
    CHECK(!gem_import_rights_valid(2));
    CHECK(!gem_import_rights_valid(-1));
    CHECK(gem_import_rights_valid(abi::kGemRightImport));
    CHECK(gem_import_rights_valid(abi::kGemRightImport | 2u));

    GemBo bo{};
    CHECK(!bo_local_vram(bo));
    bo.in_vram = true, bo.vram_off = 4096;
    CHECK(bo_local_vram(bo));
    abi::DrmResp resp{};
    bo_residency(bo, resp);
    CHECK((resp.caps & abi::kDrmCapVramBo) != 0 && resp.vram_off == 4096);
    bo.sys = true;
    CHECK(!bo_local_vram(bo));
    bo_residency(bo, resp);
    CHECK(resp.vram_off == 0 && !(resp.caps & abi::kDrmCapVramBo));
    bo.sys = false, bo.high = true;
    CHECK(!bo_local_vram(bo));
    resp.caps |= abi::kDrmCapVramBo;
    bo_residency(bo, resp);
    CHECK(resp.vram_off == 0 && !(resp.caps & abi::kDrmCapVramBo));
    bo.high = false, bo.keyed = true;
    CHECK(!bo_local_vram(bo));
    resp.caps |= abi::kDrmCapVramBo;
    bo_residency(bo, resp);
    CHECK(resp.vram_off == 0 && !(resp.caps & abi::kDrmCapVramBo));
    return fake::result("GPU validation");
}
