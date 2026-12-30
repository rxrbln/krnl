#!/bin/sh
# Disassemble generated pixel shaders with LLVM and check the lowering.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
drv=gpu/drivers/amd-rdna
"${CXX:-g++}" -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -Iuser -Igpu \
    "$drv"/rdna_cg.cc "$drv"/rdna_graphics_cg.cc "$drv"/rdna_format.cc gpu/core/pipe.cc gpu/core/shader/ir.cc "$drv"/test/fragment_test.cc -o "$tmp/test"
"$tmp/test" > "$tmp/code"
python3 -B - "$tmp/code" "$drv/test" <<'PY'
import os
import re
import shutil
import sys

sys.path.insert(0, sys.argv[2])
from llvm_roundtrip import disassemble

mc = os.getenv("LLVM_MC") or shutil.which("llvm-mc") or "llvm-mc-19"
shaders = {}
for block in open(sys.argv[1]).read().split("# ")[1:]:
    head, code = block.split("\n", 1)
    name, cpu = head.split()
    dis = disassemble(mc, cpu, code)
    ops = [re.sub(r"^(?:export|exp) (\w+),?", r"exp \1", " ".join(line.split(";")[0].split()))
           for line in dis.splitlines() if "encoding:" in line]
    shaders[name, cpu] = ops


def has(ops, *want):
    for w in want:
        assert any(op.startswith(w) for op in ops), w


has(shaders["dual", "gfx1030"], "buffer_load_format_xyzw", "v_cvt_f64_f32", "v_mul_f64", "v_add_f64",
    "v_fma_f64", "v_cmp_lt_f64", "v_cvt_f32_f64", "exp mrt0", "exp mrt1")
has(shaders["perspective", "gfx1030"], "v_rcp_f32")
assert not any(op.startswith("v_rcp_f32") for op in shaders["linear", "gfx1030"])

short = shaders["single", "gfx1030"]
has(short, "image_sample v[3:6], v[7:8]", "s_wqm_b32 exec_lo, exec_lo")
assert not any(op.startswith("s_cbranch") for op in short)

for cpu in ("gfx1030", "gfx1100", "gfx1200"):
    g = shaders["general", cpu]
    gfx11 = cpu in ("gfx1100", "gfx1200")
    gfx12 = cpu == "gfx1200"
    wqm = "s_wqm_b32 exec_lo, exec_lo"
    assert g[0] == "s_mov_b32 s10, exec_lo"
    assert g[1:3] == ([wqm, "s_mov_b32 m0, s9"] if gfx11 else ["s_mov_b32 m0, s9", g[2]])
    if cpu == "gfx1030":
        has(g, "v_mul_f32_e32 v3, v24, v8", "v_add_f32_e32 v3, v3, v28", "v_mul_f32_e32 v3, v16, v8")
        has(g, "v_interp_mov_f32_e32 v24, p0, attr0.x", "v_interp_p1_f32_e32 v28, v2, attr1.x",
            "v_interp_p2_f32_e32 v28, v3, attr1.x", "v_interp_mov_f32_e32 v32, p0, attr2.x")
    else:
        wait_exp = "s_wait_expcnt 0x0" if gfx12 else "s_waitcnt expcnt(0)"
        pload = "ds_param_load v10, attr0.x" if gfx12 else "lds_param_load v10, attr0.x"
        has(g, pload, wait_exp, "v_mov_b32_dpp v24, v10 quad_perm:[0,0,0,0]",
            "v_interp_p10_f32 v28, v10, v2, v10", "v_interp_p2_f32 v28, v10, v3, v28")
    has(g, "v_mul_f32_e32 v37, s4, v5", "v_add_f32_e32 v37, s5, v37", "v_cmp_lt_f32_e32 vcc_lo, 0, v8",
        "s_andn2_b32 s10, s10, s11" if cpu == "gfx1030" else "s_and_not1_b32 s10, s10, s11")
    assert g[-1] == "s_endpgm" and g[-2].startswith("exp mrt2 v48, v49, v50, v51 done")
    assert g[-3].startswith("exp mrt0 v44, v45, v46, v47") and "done" not in g[-3]
    assert g[-4] == "s_mov_b32 exec_lo, s10"
    t = shaders["textured", cpu]
    assert t[1] == wqm
    img_v = "[" if gfx12 else "v["
    has(t, "s_load_dwordx8 s[88:95], s[0:1], 0x40" if cpu == "gfx1030" else "s_load_b256 s[88:95], s[0:1], 0x40",
        "image_sample v[3:6], " + img_v, "image_sample_b_o v[3:6], " + img_v, "image_sample_l v[3:6], " + img_v,
        "image_sample_d v[3:6], " + img_v, "image_load_mip v[3:6], " + img_v, "image_get_resinfo v[3:6], v",
        "v_mov_b32_dpp v10, v7 quad_perm:[0,0,2,2]", "v_sub_f32_dpp v3, v7, v10 quad_perm:[1,1,3,3]",
        "v_mov_b32_dpp v10, v7 quad_perm:[0,1,0,1]", "v_sub_f32_dpp v4, v7, v10 quad_perm:[2,3,2,3]")
    assert any("dim:SQ_RSRC_IMG_2D_ARRAY" in op for op in t) and any("dim:SQ_RSRC_IMG_3D" in op for op in t)
    assert t[-3].startswith("exp mrtz v") and "done" not in t[-3] and t[-2].startswith("exp mrt0 ")
    e = shaders["empty", cpu]
    assert e[-2] == ("exp null off, off, off, off done vm" if cpu == "gfx1030" else "exp mrt0 off, off, off, off done")
    print(cpu + ": pixel shader lowering and LLVM round-trip passed")
PY
