#!/bin/sh
# Assemble the expected graphics shaders independently using LLVM.
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
drv=gpu/drivers/amd-rdna
"${CXX:-g++}" -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude -Iuser -Igpu \
    "$drv"/rdna_graphics_cg.cc "$drv"/rdna_format.cc gpu/core/pipe.cc "$drv"/rdna_cg.cc gpu/core/shader/ir.cc "$drv"/test/graphics_test.cc -o "$tmp/test"
python3 - "$tmp/test" <<'PY'
import os
import re
import shutil
import subprocess
import sys

def encoding(text):
    out = []
    for line in text.splitlines():
        enc = re.findall(r"0x([0-9a-f]{2})", "".join(re.findall(r"encoding: \[([^]]*)\]", line)))
        # V_MBCNT_LO has no SRC2: newer LLVM fills it with inline zero, the driver leaves it clear
        if "v_mbcnt_lo_u32_b32" in line and len(enc) == 8 and (int(enc[6], 16) | int(enc[7], 16) << 8) >> 2 & 0x1ff == 0x80:
            enc[7] = "%02x" % (int(enc[7], 16) & ~0x02)
        out += enc
    return "".join(out)

mc = os.getenv("LLVM_MC") or shutil.which("llvm-mc") or "llvm-mc-19"
data = iter(subprocess.check_output([sys.argv[1]], text=True).splitlines())
vs = """
v_lshlrev_b32_e32 v0, 5, v0
buffer_load_dwordx4 v[1:4], v0, s[0:3], 0 offen glc dlc
buffer_load_dwordx4 v[5:8], v0, s[0:3], 0 offen offset:16 glc dlc
s_waitcnt vmcnt(0)
exp pos0 v1, v2, v3, v4 done
exp param0 v5, v6, v7, v8
s_endpgm
"""
tail = "exp mrt0 v2, v3, v4, v5 done vm\ns_endpgm\n"
smooth = [f"v_interp_p1_f32 v{2+i}, v0, attr0.{c}\nv_interp_p2_f32 v{2+i}, v1, attr0.{c}\n"
          for i, c in enumerate("xyzw")]
flat = [f"v_interp_mov_f32 v{2+i}, p0, attr0.{c}\n" for i, c in enumerate("xyzw")]
sample = "image_sample_lz v[2:5], v[2:3], s[0:7], s[8:11] dmask:0xf dim:SQ_RSRC_IMG_2D glc dlc\ns_waitcnt vmcnt(0)\n"
other = "image_sample_lz v[4:7], v[12:13], s[16:23], s[24:27] dmask:0xf dim:SQ_RSRC_IMG_2D glc dlc\ns_waitcnt vmcnt(0)\n"
for cpu in ("gfx1010", "gfx1032"):
    for expected in (vs, "s_mov_b32 m0, s0\n" + "".join(smooth) + tail,
                     "s_mov_b32 m0, s0\n" + "".join(flat) + tail,
                     "s_mov_b32 m0, s12\n" + "".join(smooth[:2]) + sample + tail, other):
        spec = subprocess.run([mc, "-triple=amdgcn", "-mcpu=" + cpu, "-show-encoding"],
                              input=expected, text=True, capture_output=True, check=True)
        assert not spec.stderr, spec.stderr
        assert encoding(spec.stdout) == next(data), expected
    print(cpu + ": graphics descriptor and LLVM shader checks passed")

def lane_mask(dst):
    return f"s_bfm_b32 s1, s7, 0\ns_bitcmp1_b32 s7, 5\ns_cselect_b32 {dst}, -1, s1\n"
ngg = ("s_bfe_u32 s6, s3, 0x40018\ns_lshl_b32 s6, s6, 5\ns_bfe_u32 s7, s3, 0x80008\n" + lane_mask("exec_lo") +
       "s_cbranch_execz 2\nexp prim v0, off, off, off done\ns_waitcnt expcnt(0)\ns_and_b32 s7, s3, 0xff\n" + lane_mask("s4") +
       "s_mov_b32 exec_lo, s4\ns_and_b32 s5, s5, 0x7fff\ns_lshl_b32 s5, s5, 9\n"
       "s_mov_b64 s[0:1], s[8:9]\ns_mov_b64 s[100:101], s[12:13]\ns_mov_b64 s[2:3], s[10:11]\n"
       "s_mov_b64 s[102:103], s[14:15]\nv_mov_b32 v0, v5\n")
vs11 = ngg + """v_lshlrev_b32 v0, 5, v0
buffer_load_b128 v[1:4], v0, s[0:3], 0 offen glc dlc
buffer_load_b128 v[5:8], v0, s[0:3], 0 offen offset:16 glc dlc
s_waitcnt vmcnt(0)
s_mov_b32 exec_lo, s4
s_cbranch_execz 7
v_mbcnt_lo_u32_b32 v9, -1, s6
buffer_store_b128 v[5:8], v9, s[100:103], s5 idxen
s_waitcnt_vscnt null, 0x0
exp pos0 v1, v2, v3, v4 done
s_endpgm
"""
def ps11(m0, body):
    return f"s_mov_b32 m0, {m0}\ns_mov_b32 s20, exec_lo\ns_wqm_b32 exec_lo, exec_lo\n" + body + \
        "s_mov_b32 exec_lo, s20\nexp mrt0 v2, v3, v4, v5 done\ns_endpgm\n"
smooth11 = [f"lds_param_load v{6+i}, attr0.{c} wait_vdst:0\n"
            f"v_interp_p10_f32 v{2+i}, v{6+i}, v0, v{6+i} wait_exp:0\n"
            f"v_interp_p2_f32 v{2+i}, v{6+i}, v1, v{2+i} wait_exp:0\n" for i, c in enumerate("xyzw")]
flat11 = [f"lds_param_load v{6+i}, attr0.{c} wait_vdst:0\ns_waitcnt expcnt(0)\n"
          f"v_mov_b32_dpp v{2+i}, v{6+i} quad_perm:[0,0,0,0] row_mask:0xf bank_mask:0xf\n" for i, c in enumerate("xyzw")]
sample11 = "image_sample_lz v[2:5], v[2:3], s[0:7], s[8:11] dmask:0xf dim:SQ_RSRC_IMG_2D glc\ns_waitcnt vmcnt(0)\n"
other11 = "image_sample_lz v[4:7], v[12:13], s[16:23], s[24:27] dmask:0xf dim:SQ_RSRC_IMG_2D glc\ns_waitcnt vmcnt(0)\n"
for expected in (vs11, ps11("s0", "".join(smooth11)), ps11("s0", "".join(flat11)),
                 ps11("s12", "".join(smooth11[:2]) + sample11), other11):
    spec = subprocess.run([mc, "-triple=amdgcn", "-mcpu=gfx1102", "-show-encoding"],
                          input=expected, text=True, capture_output=True, check=True)
    assert not spec.stderr, spec.stderr
    got = next(data)
    want = encoding(spec.stdout)
    if got != want:
        dis = subprocess.run([mc, "-triple=amdgcn", "-mcpu=gfx1102", "-disassemble", "-show-encoding"],
                             input=" ".join("0x" + got[i:i+2] for i in range(0, len(got), 2)),
                             text=True, capture_output=True)
        sys.exit("gfx1102 mismatch\nexpected:\n" + expected + "\ngenerated:\n" + dis.stdout + dis.stderr)
print("gfx1102: NGG primitive shader, GFX11 interpolation and LLVM shader checks passed")

ngg12 = ("s_bfe_u32 s6, s3, 0x40018\ns_lshl_b32 s6, s6, 5\ns_bfe_u32 s7, s3, 0x80008\n" + lane_mask("exec_lo") +
         "s_cbranch_execz 2\nexp prim v0, off, off, off done\ns_wait_expcnt 0x0\ns_and_b32 s7, s3, 0xff\n" + lane_mask("s4") +
         "s_mov_b32 exec_lo, s4\ns_and_b32 s5, s5, 0x7fff\ns_lshl_b32 s5, s5, 9\n"
         "s_mov_b64 s[0:1], s[8:9]\ns_mov_b64 s[100:101], s[12:13]\ns_mov_b64 s[2:3], s[10:11]\n"
         "s_mov_b64 s[102:103], s[14:15]\nv_mov_b32 v0, v5\n")
vs12 = ngg12 + """v_lshlrev_b32 v0, 5, v0
buffer_load_b128 v[1:4], v0, s[0:3], null offen th:TH_LOAD_BYPASS scope:SCOPE_SYS
buffer_load_b128 v[5:8], v0, s[0:3], null offen offset:16 th:TH_LOAD_BYPASS scope:SCOPE_SYS
s_wait_loadcnt 0x0
s_mov_b32 exec_lo, s4
s_cbranch_execz 8
v_mbcnt_lo_u32_b32 v9, -1, s6
buffer_store_b128 v[5:8], v9, s[100:103], s5 idxen
s_wait_storecnt 0x0
exp pos0 v1, v2, v3, v4 done
s_endpgm
"""
smooth12 = [f"lds_param_load v{6+i}, attr0.{c}\n"
            f"v_interp_p10_f32 v{2+i}, v{6+i}, v0, v{6+i} wait_exp:0\n"
            f"v_interp_p2_f32 v{2+i}, v{6+i}, v1, v{2+i} wait_exp:0\n" for i, c in enumerate("xyzw")]
flat12 = [f"lds_param_load v{6+i}, attr0.{c}\ns_wait_expcnt 0x0\n"
          f"v_mov_b32_dpp v{2+i}, v{6+i} quad_perm:[0,0,0,0] row_mask:0xf bank_mask:0xf\n" for i, c in enumerate("xyzw")]
sample12 = "image_sample_lz v[2:5], [v2, v3], s[0:7], s[8:11] dmask:0xf dim:SQ_RSRC_IMG_2D th:TH_LOAD_BYPASS scope:SCOPE_SYS\ns_wait_samplecnt 0x0\n"
other12 = "image_sample_lz v[4:7], [v12, v13], s[16:23], s[24:27] dmask:0xf dim:SQ_RSRC_IMG_2D th:TH_LOAD_BYPASS scope:SCOPE_SYS\ns_wait_samplecnt 0x0\n"
for expected in (vs12, ps11("s0", "".join(smooth12)), ps11("s0", "".join(flat12)),
                 ps11("s12", "".join(smooth12[:2]) + sample12), other12):
    spec = subprocess.run([mc, "-triple=amdgcn", "-mcpu=gfx1200", "-show-encoding"],
                          input=expected, text=True, capture_output=True, check=True)
    assert not spec.stderr, spec.stderr
    got = next(data)
    want = encoding(spec.stdout)
    if got != want:
        dis = subprocess.run([mc, "-triple=amdgcn", "-mcpu=gfx1200", "-disassemble", "-show-encoding"],
                             input=" ".join("0x" + got[i:i+2] for i in range(0, len(got), 2)),
                             text=True, capture_output=True)
        sys.exit("gfx1200 mismatch\nexpected:\n" + expected + "\ngenerated:\n" + dis.stdout + dis.stderr)
print("gfx1200: NGG primitive shader, GFX12 interpolation, VBUFFER/VSAMPLE and LLVM shader checks passed")
assert next(data, None) is None
PY
