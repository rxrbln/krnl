// NVIDIA Turing / Ampere / Ada PGRAPH firmware loader: /nfs/firmware, then /lib/firmware
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "tur.h"
#include "drivers/common/firmware.h"

namespace fb::tur {
namespace {

bool fw_file(void* ctx, const char* name, FwFile& out, size_t min_bytes, size_t max_bytes) {
    return static_cast<const fw::Reader*>(ctx)->load(name, &out.data, &out.len, min_bytes, max_bytes);
}

} // namespace

bool gr_init_files(Device& d, abi::IoRing& ring) {
    fw::Reader reader(ring);
    d.fw_loader = {fw_file, &reader};
    const bool ok = gr_init(d);
    d.fw_loader = {};
    return ok;
}

} // namespace fb::tur
