# Decode with LLVM independently of the driver. Execute the integer and buffer
# subset used by the first three test programs and check their observable stores.
# SPDX-License-Identifier: GPL-2.0-only

import operator
import os
import re
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from llvm_roundtrip import disassemble  # noqa: E402

MASK = 0xffffffff
ALU = {
    "v_mov_b32": lambda x: x,
    "v_add_nc_u32": operator.add,
    "v_sub_nc_u32": operator.sub,
    "v_mul_lo_u32": operator.mul,
    "v_max_u32": max,
    "v_and_b32": operator.and_,
    "v_or_b32": operator.or_,
    "v_lshrrev_b32": lambda n, x: x >> (n & 31),
    "v_lshlrev_b32": lambda n, x: x << (n & 31),
}
CMP = {"eq": operator.eq, "ne": operator.ne, "lt": operator.lt, "ge": operator.ge, "gt": operator.gt}


def wave(program, packed, width, buffers, constants=()):
    scalar = {"s8": 0, "s9": 0, "s10": 0, "exec_lo": MASK, "null": 0}
    lanes = []
    for i in range(32):
        x, y = i % width, i // width
        lanes.append({"v0": x | y << 10} if packed else {"v0": x, "v1": y, "v2": 0})

    def read(reg, lane=None):
        if reg in scalar:
            return scalar[reg]
        if reg.startswith("v"):
            return lane[reg]
        return int(reg, 0) & MASK

    pc = 0
    for _ in range(10000):
        op, args, size = program[pc]
        pc += size
        active = scalar["exec_lo"]
        if op == "s_endpgm":
            return
        if op.startswith("s_waitcnt") or op.startswith("s_wait_"):
            continue
        dst, *src = args
        if op.startswith("s_load_"):
            assert dst == "s[12:15]" and src[0] in ("s[0:1]", "s[2:3]")
            table = buffers if src[0] == "s[0:1]" else constants
            buf = table[read(src[1]) // 16]
            scalar["s14"] = len(buf) * 4
        elif op == "s_mov_b32":
            scalar[dst] = read(src[0])
        elif op == "s_and_saveexec_b32":
            scalar[dst], scalar["exec_lo"] = active, active & read(src[0])
        elif op in ("s_and_b32", "s_andn2_b32", "s_and_not1_b32"):
            x, y = map(read, src)
            scalar[dst] = x & (y if op == "s_and_b32" else ~y)
            scc = scalar[dst] != 0
        elif op in ("s_sub_u32", "s_sub_co_u32"):
            scalar[dst] = (read(src[0]) - read(src[1])) & MASK
        elif op == "s_cmp_lg_u32":
            scc = read(dst) != read(src[0])
        elif op == "s_cselect_b32":
            scalar[dst] = read(src[0] if scc else src[1])
        elif op in ("s_cbranch_scc1", "s_cbranch_execnz"):
            take = scc if op == "s_cbranch_scc1" else active
            if take:
                pc += ((int(dst, 0) + 32768) & 65535) - 32768
        else:
            if op.startswith("v_cmp_"):
                assert dst == "vcc_lo"
                scalar[dst] = 0
            for n, lane in enumerate(lanes):
                if not active >> n & 1:
                    continue
                if op.startswith("v_cmp_"):
                    if CMP[op.split("_")[2]](read(src[0], lane), read(src[1], lane)):
                        scalar[dst] |= 1 << n
                elif op == "v_cndmask_b32":
                    lane[dst] = read(src[read(src[2]) >> n & 1], lane)
                elif op.startswith("buffer_"):
                    assert src[1] == "s[12:15]" and (src[2].startswith("0 offen") or src[2].startswith("null offen"))
                    addr = read(src[0], lane)
                    assert addr % 4 == 0 and addr < len(buf) * 4
                    if op.startswith("buffer_store"):
                        buf[addr // 4] = read(dst, lane)
                    else:
                        assert op.startswith("buffer_load") and ("glc dlc" in src[2] or "TH_LOAD_BYPASS" in src[2])
                        lane[dst] = buf[addr // 4]
                else:
                    lane[dst] = ALU[op](*(read(r, lane) for r in src)) & MASK
    raise AssertionError("wave did not terminate")


def test(programs, packed):
    output = [0xbad] * 128
    wave(programs[0], packed, 32, [output])
    for i in range(31):
        q, r = divmod(MASK, i) if i else (0, 0)
        assert output[4*i:4*i+4] == [q, r, sum(range(2, i+1, 2)), MASK if i & 1 else 0]
    assert output[-4:] == [0xbad] * 4

    words = list(range(64))
    wave(programs[1], packed, 8, [words])
    assert words == [5 * (i ^ 1) for i in range(64)]

    source = list(range(23))
    output = [0xbad] * 132
    wave(programs[2], packed, 32, [source, output], [[7, 3, 0, 0], [92, 0, 0, 0]])
    assert output[:4] == [23, 0xbad, 0xbad, 0xbad]
    for i in range(32):
        expected = [i * 7 + 3, i, 0, i] if i < 23 else [0xbad] * 4
        assert output[4*i+4:4*i+8] == expected


def main():
    mc = os.getenv("LLVM_MC") or shutil.which("llvm-mc") or "llvm-mc-19"
    for isa, cpu in enumerate(("gfx1010", "gfx1032", "gfx1100", "gfx1200")):
        code = subprocess.check_output([sys.argv[1], str(isa)], text=True)
        programs, prog, pc = [], {}, 0
        for line in disassemble(mc, cpu, code).splitlines():
            if "encoding:" not in line:
                continue
            text, encoding = line.split(";")
            size = encoding.count("0x") // 4
            op, _, operands = text.strip().partition(" ")
            prog[pc] = op.removesuffix("_e32"), operands.strip().split(", "), size
            pc += size
            if op == "s_endpgm":
                programs.append(prog)
                prog, pc = {}, 0
        assert len(programs) == (11 if isa == 1 else 10) and not prog
        if isa == 1:
            gathers = [(op, args[-1]) for op, args, _ in programs[-2].values() if op.startswith("image_gather4")]
            assert len(gathers) == 4
            for i, (op, args) in enumerate(gathers):
                assert op == ("image_gather4_lz_o" if i == 3 else "image_gather4_lz")
                assert f"dmask:0x{1 << i:x}" in args
        div = [op for op, _, _ in programs[-1].values() if op.startswith("v_div_")]
        assert div == ["v_div_scale_f32", "v_div_scale_f32", "v_div_fmas_f32", "v_div_fixup_f32"]
        test(programs, isa >= 2)
        print(f"{cpu}: {len(programs)} shaders round-tripped, 3 wave results checked")


if __name__ == "__main__":
    main()
