// SPIR-V to shader IR frontend (single translation unit over the parts in spirv/)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/spirv/module.cc"
#include "core/shader/spirv/inst.cc"
#include "core/shader/spirv/cfg.cc"
#include "core/shader/spirv/glsl.cc"
#include "core/shader/spirv/image.cc"
#include "core/shader/spirv/tess.cc"
#include "core/shader/spirv/compute.cc"
