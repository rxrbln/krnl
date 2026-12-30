#!/bin/sh
# Disassemble generated fetch, transform, control flow and export instructions.
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
drv=gpu/drivers/amd-rdna
"${CXX:-g++}" -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -Iuser -Igpu \
    "$drv"/rdna_cg.cc gpu/core/shader/ir.cc "$drv"/test/vertex_test.cc -o "$tmp/test"
python3 -B - "$tmp/test" "$drv/test" <<'PY'
import os
import re
import shutil
import subprocess
import sys

sys.path.insert(0, sys.argv[2])
from llvm_roundtrip import disassemble

mc = os.getenv("LLVM_MC") or shutil.which("llvm-mc") or "llvm-mc-19"
code = subprocess.check_output([sys.argv[1]], text=True)
shaders = code.split("end\n")
assert len(shaders) == 17 and not shaders[-1]
for i, cpu in enumerate(("gfx1010", "gfx1032", "gfx1102", "gfx1200")):
    program, general, vertex_id, instanced = shaders[4 * i:4 * i + 4]
    dis = disassemble(mc, cpu, program)
    # LLVM releases differ in the comma after an export target and GFX12 prints "export".
    ops = [re.sub(r"^(?:export|exp) (\w+),?", r"exp \1", " ".join(line.split(";")[0].split()))
           for line in dis.splitlines() if "encoding:" in line]
    gfx11 = cpu in ("gfx1102", "gfx1200")
    gfx12 = cpu == "gfx1200"
    # Bound attributes: typed loads by record, the format converts; the current value is raw.
    assert not any(op.startswith(("v_mul_lo_u32", "v_cmp_ge_u32")) for op in ops)
    for regs in ("20:23", "24:27"):
        want = ("buffer_load_format_xyzw v[%s], v0, s[12:15], null idxen th:TH_LOAD_BYPASS scope:SCOPE_SYS"
                if gfx12 else "buffer_load_format_xyzw v[%s], v0, s[12:15], 0 idxen glc dlc") % regs
        assert want in ops, (regs, ops)
    raw_load = ("buffer_load_b128 v[28:31], v11, s[12:15], null offen th:TH_LOAD_BYPASS scope:SCOPE_SYS"
                if gfx12 else ("buffer_load_b128" if gfx11 else "buffer_load_dwordx4") + " v[28:31], v11, s[12:15], 0 offen glc dlc")
    assert raw_load in ops, ops
    smem = "s_load_b128" if gfx11 else "s_load_dwordx4"
    assert ops.count(smem + " s[12:15], s[2:3], 0x30") == 1
    if gfx11:
        assert ops[0] == "s_bfe_u32 s6, s3, 0x40018" and "exp prim v0, off, off, off done" in ops
        assert ops[ops.index("s_mov_b64 s[102:103], s[14:15]") + 1] == "v_mov_b32_e32 v0, v5"
        wait_vs = "s_wait_storecnt 0x0" if gfx12 else "s_waitcnt_vscnt null, 0x0"
        br_len = "8" if gfx12 else "7"
        assert ops[-7:] == ["s_mov_b32 exec_lo, s4", "s_cbranch_execz " + br_len, "v_mbcnt_lo_u32_b32 v10, -1, s6",
                            "buffer_store_b128 v[32:35], v10, s[100:103], s5 idxen", wait_vs,
                            "exp pos0 v36, v37, v38, v39 done", "s_endpgm"], ops[-7:]
        assert not any(op.startswith("v_and_b32") and op.endswith("0x3ff, v0") for op in ops)
    else:
        assert ops[0] == "s_mov_b32 s4, exec_lo"
        assert ops[-4:] == ["s_mov_b32 exec_lo, s4", "exp pos0 v36, v37, v38, v39 done",
                            "exp param0 v32, v33, v34, v35", "s_endpgm"]
    ops = [re.sub(r"^(?:export|exp) (\w+),?", r"exp \1", " ".join(line.split(";")[0].split()))
           for line in disassemble(mc, cpu, general).splitlines() if "encoding:" in line]
    if gfx11:
        wait_vs = "s_wait_storecnt 0x0" if gfx12 else "s_waitcnt_vscnt null, 0x0"
        br_len = "11" if gfx12 else "9"
        assert ops[-8:] == ["s_mov_b32 exec_lo, s4", "s_cbranch_execz " + br_len, "v_mbcnt_lo_u32_b32 v10, -1, s6",
                            "buffer_store_b128 v[36:39], v10, s[100:103], s5 idxen",
                            "buffer_store_b128 v[32:35], v10, s[100:103], s5 idxen offset:16",
                            wait_vs, "exp pos0 v36, v37, v38, v39 done", "s_endpgm"], ops[-8:]
    else:
        assert ops[-5:] == ["s_mov_b32 exec_lo, s4", "exp pos0 v36, v37, v38, v39 done",
                            "exp param0 v36, v37, v38, v39", "exp param1 v32, v33, v34, v35", "s_endpgm"], ops[-5:]
    ops = [" ".join(line.split(";")[0].split())
           for line in disassemble(mc, cpu, vertex_id).splitlines() if "encoding:" in line]
    load = ("s_load_b32" if gfx11 else "s_load_dword") + " s12, s[0:1], 0x20"  # after two V#s
    assert ops[ops.index(load) + 2] == "v_add_nc_u32_e32 v20, s12, v0", ops
    for c in range(4):
        assert "v_mov_b32_e32 v%d, v%d" % (24 + c, 8 if gfx11 else 3) in ops, ops
    ops = [" ".join(line.split(";")[0].split())
           for line in disassemble(mc, cpu, instanced).splitlines() if "encoding:" in line]
    iv = "v8" if gfx11 else "v3"
    load = ("buffer_load_format_xyzw v[{}], {}, s[12:15], null idxen th:TH_LOAD_BYPASS scope:SCOPE_SYS"
            if gfx12 else "buffer_load_format_xyzw v[{}], {}, s[12:15], 0 idxen glc dlc")
    assert load.format("20:23", iv) in ops, ops
    assert "v_lshrrev_b32_e32 v11, 2, " + iv in ops and load.format("24:27", "v11") in ops, ops
    # by 3: q = (t + ((x - t) >> 1)) >> 1 with t = mulhi(x, 0x55555556)
    at = ops.index("v_mul_hi_u32 v10, 0x55555556, " + iv)
    assert ops[at + 1:at + 5] == ["v_sub_nc_u32_e32 v11, %s, v10" % iv, "v_lshrrev_b32_e32 v11, 1, v11",
                                  "v_add_nc_u32_e32 v11, v10, v11", "v_lshrrev_b32_e32 v11, 1, v11"], ops[at:at + 6]
    assert load.format("28:31", "v11") in ops[at + 5:], ops[at:]
    print(cpu + ": vertex shader ABI and LLVM round-trip passed")
PY
