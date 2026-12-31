#!/usr/bin/env python3
# Extracts and checks the VP9 tables of the "VP9 Bitstream & Decoding Process Specification" (v0.7)
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage: pdftotext -layout <spec>.pdf spec.txt; gen_vp9_tables.py spec.txt > lib/media/video_vp9_tables.h

import re
import sys

NAMES = {}


def enum(names, start=0):
    for i, n in enumerate(names.split()):
        NAMES[n] = start + i


# Values of the symbolic names, sections 3 and 7 of the specification
enum("DC_PRED V_PRED H_PRED D45_PRED D135_PRED D117_PRED D153_PRED D207_PRED D63_PRED TM_PRED "
     "NEARESTMV NEARMV ZEROMV NEWMV")
enum("BLOCK_4X4 BLOCK_4X8 BLOCK_8X4 BLOCK_8X8 BLOCK_8X16 BLOCK_16X8 BLOCK_16X16 BLOCK_16X32 BLOCK_32X16 "
     "BLOCK_32X32 BLOCK_32X64 BLOCK_64X32 BLOCK_64X64")
enum("BLOCK_INVALID", 14)
enum("TX_4X4 TX_8X8 TX_16X16 TX_32X32")
enum("DCT_DCT ADST_DCT DCT_ADST ADST_ADST")
enum("PARTITION_NONE PARTITION_HORZ PARTITION_VERT PARTITION_SPLIT")
enum("EIGHTTAP EIGHTTAP_SMOOTH EIGHTTAP_SHARP BILINEAR")
enum("BOTH_ZERO ZERO_PLUS_PREDICTED BOTH_PREDICTED NEW_PLUS_NON_INTRA BOTH_NEW INTRA_PLUS_NON_INTRA BOTH_INTRA")
enum("INVALID_CASE", 9)
enum("MV_JOINT_ZERO MV_JOINT_HNZVZ MV_JOINT_HZVNZ MV_JOINT_HNZVNZ")
enum(" ".join("MV_CLASS_%d" % i for i in range(11)))

# name, C type, dimensions
TABLES = [
    ("inv_map_table", "uint8_t", [255]), ("max_txsize_lookup", "uint8_t", [13]),
    ("ss_size_lookup", "uint8_t", [13, 2, 2]), ("mv_ref_blocks", "int8_t", [13, 8, 2]),
    ("mode_2_counter", "uint8_t", [14]), ("counter_to_context", "uint8_t", [19]),
    ("idx_n_column_to_subblock", "uint8_t", [4, 2]), ("subpel_filters", "int16_t", [4, 16, 8]),
    ("dc_qlookup", "int16_t", [3, 256]), ("ac_qlookup", "int16_t", [3, 256]), ("cos64_lookup", "int16_t", [33]),
    ("partition_tree", "int8_t", [6]), ("intra_mode_tree", "int8_t", [18]), ("segment_tree", "int8_t", [14]),
    ("tx_size_32_tree", "int8_t", [6]), ("tx_size_16_tree", "int8_t", [4]), ("tx_size_8_tree", "int8_t", [2]),
    ("inter_mode_tree", "int8_t", [6]), ("interp_filter_tree", "int8_t", [4]), ("mv_joint_tree", "int8_t", [6]),
    ("mv_class_tree", "int8_t", [20]), ("mv_fr_tree", "int8_t", [6]),
    ("default_scan_4x4", "uint16_t", [16]), ("col_scan_4x4", "uint16_t", [16]), ("row_scan_4x4", "uint16_t", [16]),
    ("default_scan_8x8", "uint16_t", [64]), ("col_scan_8x8", "uint16_t", [64]), ("row_scan_8x8", "uint16_t", [64]),
    ("default_scan_16x16", "uint16_t", [256]), ("col_scan_16x16", "uint16_t", [256]),
    ("row_scan_16x16", "uint16_t", [256]), ("default_scan_32x32", "uint16_t", [1024]),
    ("b_width_log2_lookup", "uint8_t", [13]), ("b_height_log2_lookup", "uint8_t", [13]),
    ("num_4x4_blocks_wide_lookup", "uint8_t", [13]), ("num_4x4_blocks_high_lookup", "uint8_t", [13]),
    ("mi_width_log2_lookup", "uint8_t", [13]), ("num_8x8_blocks_wide_lookup", "uint8_t", [13]),
    ("num_8x8_blocks_high_lookup", "uint8_t", [13]), ("size_group_lookup", "uint8_t", [13]),
    ("tx_mode_to_biggest_tx_size", "uint8_t", [5]), ("subsize_lookup", "uint8_t", [4, 13]),
    ("coefband_4x4", "uint8_t", [16]), ("coefband_8x8plus", "uint8_t", [1024]), ("energy_class", "uint8_t", [12]),
    ("mode2txfm_map", "uint8_t", [14]), ("cat_probs", "uint8_t", [7, 14]), ("pareto_table", "uint8_t", [128, 8]),
    ("kf_partition_probs", "uint8_t", [16, 3]), ("kf_y_mode_probs", "uint8_t", [10, 10, 9]),
    ("kf_uv_mode_probs", "uint8_t", [10, 9]), ("default_partition_probs", "uint8_t", [16, 3]),
    ("default_y_mode_probs", "uint8_t", [4, 9]), ("default_uv_mode_probs", "uint8_t", [10, 9]),
    ("default_skip_prob", "uint8_t", [3]), ("default_is_inter_prob", "uint8_t", [4]),
    ("default_comp_mode_prob", "uint8_t", [5]), ("default_comp_ref_prob", "uint8_t", [5]),
    ("default_single_ref_prob", "uint8_t", [5, 2]), ("default_mv_sign_prob", "uint8_t", [2]),
    ("default_mv_bits_prob", "uint8_t", [2, 10]), ("default_mv_class0_bit_prob", "uint8_t", [2]),
    ("default_tx_probs", "uint8_t", [4, 2, 3]), ("default_inter_mode_probs", "uint8_t", [7, 3]),
    ("default_interp_filter_probs", "uint8_t", [4, 2]), ("default_mv_joint_probs", "uint8_t", [3]),
    ("default_mv_class_probs", "uint8_t", [2, 10]), ("default_mv_class0_fr_probs", "uint8_t", [2, 2, 3]),
    ("default_mv_class0_hp_prob", "uint8_t", [2]), ("default_mv_fr_probs", "uint8_t", [2, 3]),
    ("default_mv_hp_prob", "uint8_t", [2]), ("default_coef_probs", "uint8_t", [4, 2, 2, 6, 6, 3]),
]


def fail(msg):
    sys.exit("gen_vp9_tables: " + msg)


def load(path):
    pages = open(path, encoding="utf-8", errors="replace").read().split("\f")
    out = []
    for n, page in enumerate(pages, 1):
        for line in page.split("\n"):
            # Page footer, which may share a line with a table row, page header, and a page number that stands alone
            line = re.sub(r"(?:^\s*\d+\s+)?Copyright \S+ 2017 .*All Rights Reserved(?:\s+\d+\s*$)?", "", line)
            s = line.strip()
            if "Decoding Process Specification - v0.7" in s or s == str(n - 6):
                continue
            out.append(re.sub(r"//.*", "", line))
    return re.sub(r"/\*.*?\*/", "", "\n".join(out), flags=re.S)


def parse(text, name):
    m = re.search(r"(?<![A-Za-z0-9_])" + name + r"(?:\s*\[[^\]]*\])+\s*=\s*\{", text)
    if not m:
        fail("no table " + name)
    toks = re.finditer(r"[{}]|-?\s*\(?[A-Za-z0-9_]+(?:\s*-\s*[A-Za-z0-9_]+\))?|\S", text[m.end() - 1:])
    stack = [[]]
    for t in toks:
        t = re.sub(r"\s+", "", t.group(0))
        if t == ",":
            continue
        if t == "{":
            stack.append([])
        elif t == "}":
            top = stack.pop()
            stack[-1].append(top)
            if len(stack) == 1:
                return stack[0][0]
        else:
            neg = t.startswith("-")
            body = t[1:] if neg else t
            val = 0
            for i, part in enumerate(body.strip("()").split("-")):
                v = int(part) if part.isdigit() else NAMES.get(part)
                if v is None:
                    fail("%s: unknown token %s" % (name, t))
                val = v if i == 0 else val - v
            stack[-1].append(-val if neg else val)
    fail("%s: no end" % name)


def shape(name, v, dims):
    if not dims:
        if isinstance(v, list):
            fail(name + ": nested too deep")
        return
    # cat_probs is the only table whose rows have different lengths
    if not isinstance(v, list) or (len(v) != dims[0] and not (name == "cat_probs" and len(v) <= dims[0])):
        fail("%s: expected %d entries, found %s" % (name, dims[0], len(v) if isinstance(v, list) else v))
    for e in v:
        shape(name, e, dims[1:])


def flat(v):
    return [x for e in v for x in flat(e)] if isinstance(v, list) else [v]


def check(name, v):
    f = flat(v)
    if "_scan_" in name and sorted(f) != list(range(len(f))):
        fail(name + ": not a permutation")
    if "_scan_" in name:
        # The coefficient contexts need the neighbours above and to the left to be decoded first
        n = int(len(f) ** 0.5)
        at = {p: i for i, p in enumerate(f)}
        for p in f:
            if not name.startswith("row") and p >= n and at[p - n] > at[p]:
                fail(name + ": neighbour above comes later")
            if not name.startswith("col") and p % n and at[p - 1] > at[p]:
                fail(name + ": neighbour to the left comes later")
    if name == "subpel_filters" and any(sum(r) != 128 for t in v for r in t):
        fail(name + ": filter sum")
    if name in ("subpel_filters",) and any(t[i] != t[16 - i][::-1] for t in v[:3] for i in range(1, 16)):
        fail(name + ": not symmetric")
    if name in ("dc_qlookup", "ac_qlookup") and any(a > b for r in v for a, b in zip(r, r[1:])):
        fail(name + ": not monotonic")
    if name.startswith("coefband") and any(a > b for a, b in zip(f, f[1:])):
        fail(name + ": not monotonic")
    # The document itself has one rounding step of 1 backwards near the end
    if name == "pareto_table" and any(a[k] > b[k] + 1 for a, b in zip(v, v[1:]) for k in range(8)):
        fail(name + ": not monotonic")
    if name == "inv_map_table" and (sorted(set(f)) != list(range(1, 255)) or f[-1] != 253):
        fail(name + ": not a map onto 1..254")
    if name == "cos64_lookup":
        import math
        if any(x != round(16384 * math.cos(i * math.pi / 64)) for i, x in enumerate(f)):
            fail(name + ": differs from its formula")
    if name.endswith("_tree"):
        leaves = sorted(-x for x in f if x <= 0)
        if leaves != list(range(len(f) // 2 + 1)) or sorted(x for x in f if x > 0) != list(range(2, len(f), 2)):
            fail(name + ": not a tree")
    if ("prob" in name or name == "pareto_table") and name not in ("cat_probs", "default_tx_probs", "default_coef_probs"):
        if min(f) < 1 or max(f) > 255:
            fail(name + ": probability out of range")
    if name == "default_coef_probs":
        for tx in v:
            for blk in tx:
                for ref in blk:
                    for b, band in enumerate(ref):
                        for c, ctx in enumerate(band):
                            unused = b == 0 and c >= 3
                            if (max(ctx) != 0) if unused else (min(ctx) < 1 or max(ctx) > 255):
                                fail(name + ": bad entry")


def emit(v, dims, indent):
    pad = " " * indent
    line = str(v).replace("[", "{").replace("]", "}")
    if len(line) + indent + 1 <= 116:
        return pad + line
    if len(dims) == 1:
        lines, cur = [], pad + "   "
        for x in v:
            if len(cur) + len(str(x)) + 2 > 116:
                lines.append(cur)
                cur = pad + "   "
            cur += " %d," % x
        return pad + "{\n" + "\n".join(lines + [cur]) + "\n" + pad + "}"
    return pad + "{\n" + ",\n".join(emit(e, dims[1:], indent + 1) for e in v) + "\n" + pad + "}"


def main():
    text = load(sys.argv[1])
    print("// VP9 tables, extracted from the VP9 Bitstream & Decoding Process Specification v0.7 by")
    print("// scripts/gen_vp9_tables.py, do not edit")
    print("// Copyright (C) 2026 René Rebe <rene@exactco.de>")
    print("// SPDX-License-Identifier: GPL-2.0-only\n")
    print("#pragma once\n\n#include <cstdint>\n\nnamespace media::vp9_detail::tab {\n")
    total = 0
    for name, ctype, dims in TABLES:
        v = parse(text, name)
        shape(name, v, dims)
        check(name, v)
        total += len(flat(v))
        print("inline constexpr %s %s%s =\n%s;\n" % (ctype, name, "".join("[%d]" % d for d in dims), emit(v, dims, 0)))
    print("} // namespace media::vp9_detail::tab")
    print("%d tables, %d entries, all checks passed" % (len(TABLES), total), file=sys.stderr)


main()
