#!/bin/sh
# Disassemble generated GFX10.3 tessellation (LS-HS + TES) and geometry (ES-GS + Copy VS) shaders.
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
drv=gpu/drivers/amd-rdna
"${CXX:-g++}" -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -Iuser -Igpu \
    "$drv"/rdna_cg.cc gpu/core/shader/ir.cc "$drv"/test/tess_gs_test.cc -o "$tmp/test"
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
assert len(shaders) == 9 and not shaders[-1], len(shaders)
lshs, tes, esgs1, copy1, esgs2, copy2, esgs3, copy3 = shaders[:-1]

def to_ops(blob):
    dis = disassemble(mc, "gfx1032", blob)
    return [re.sub(r"^(exp \w+),", r"\1", " ".join(line.split(";")[0].split()))
            for line in dis.splitlines() if "encoding:" in line]

# 1. Merged LS-HS: saves s2/s3/s4, runs LS -> LDS -> barrier -> HS -> offchip + TF ring.
ops = to_ops(lshs)
assert ops[0:3] == ["s_mov_b32 s64, s2", "s_mov_b32 s65, s3", "s_mov_b32 s66, s4"], ops[:5]
assert "v_mbcnt_lo_u32_b32 v19, -1, 0" in ops
assert "ds_write_b32 v11, v10" in ops and "s_barrier" in ops
assert any(op.startswith("buffer_store_dword") and "s66 offen glc" in op for op in ops)
assert ops[-1] == "s_endpgm"

# 2. TES: loads offchip buffer via s64, exports pos0 + param0.
ops = to_ops(tes)
assert ops[0] == "s_mov_b32 s64, s9"
assert any(op.startswith("buffer_load_dword") and "s64 offen glc dlc" in op for op in ops)
assert any(op.startswith("exp pos0 ") and op.endswith("done") for op in ops)
assert any(op.startswith("exp param0 ") for op in ops)
assert ops[-1] == "s_endpgm"

# 3. Merged ES-GS (VS+GS): saves s2/s3/s4 + extracts gs_wave_id from s3[23:16], ES -> LDS -> barrier -> GS -> GSVS ring + MSG_GS EMIT/CUT/DONE.
for blob in (esgs1, esgs2, esgs3):
    ops = to_ops(blob)
    assert ops[0:4] == ["s_mov_b32 s66, s2", "s_mov_b32 s65, s3", "s_bfe_u32 s67, s3, 0x80010", "s_mov_b32 s64, s4"], ops[:5]
    assert "v_mbcnt_lo_u32_b32 v20, -1, 0" in ops
    assert "s_barrier" in ops
    assert "s_sendmsg sendmsg(MSG_GS, GS_OP_EMIT, 0)" in ops
    assert "s_sendmsg sendmsg(MSG_GS, GS_OP_CUT, 0)" in ops
    assert ops[-3:] == ["s_mov_b32 m0, s67", "s_sendmsg sendmsg(MSG_GS_DONE, GS_OP_NOP)", "s_endpgm"], ops[-4:]
    # On-chip ES offsets are dwords. The GSVS ring swizzles 16 lanes at a time.
    assert "v_lshlrev_b32_e32 v11, 2, v10" in ops
    assert "v_and_b32_e32 v22, 15, v20" in ops and "v_and_b32_e32 v10, 16, v20" in ops
# Save the hardware invocation ID before ES overwrites v3, then read it in GS.
ops = to_ops(esgs2)
assert ops.index("v_and_b32_e32 v23, 31, v3") < ops.index("s_barrier") < ops.index("v_mov_b32_e32 v7, v23")
# Combined TES+GS loads offchip buffer via s64 in ES phase.
assert any(op.startswith("buffer_load_dword") and "s64 offen glc dlc" in op for op in to_ops(esgs3))

# 4. Copy VS: loads GSVS ring via v0 << 2, exports pos0 (+ pos1 for point size) + param0.
for blob, has_ps in ((copy1, False), (copy2, True), (copy3, False)):
    ops = to_ops(blob)
    assert ops[0] in ("s_load_dwordx4 s[12:15], s[0:1], null", "s_load_dwordx4 s[12:15], s[0:1], 0x0"), ops[0]
    assert "v_lshlrev_b32_e32 v8, 2, v0" in ops
    assert any(op.startswith("exp pos0 ") for op in ops)
    assert any(op.startswith("exp pos1 ") and op.endswith("done") for op in ops) == has_ps
    assert any(op.startswith("exp param0 ") for op in ops)
    assert ops[-1] == "s_endpgm"

print("gfx1032: tessellation and geometry shader ABI and LLVM round-trip passed")
PY
