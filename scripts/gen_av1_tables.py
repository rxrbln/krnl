#!/usr/bin/env python3
# Extracts and checks the AV1 tables of the "AV1 Bitstream & Decoding Process Specification"
# Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
# Usage: with the .md files of https://github.com/AOMediaCodec/av1-spec in DIR
#        gen_av1_tables.py DIR > lib/media/video_av1_tables.h

import glob
import math
import re
import sys

NAMES = {}


def enum(names, start=0):
    for i, n in enumerate(names.split()):
        NAMES[n] = start + i


# Values of the symbolic names, sections 3 and 6 of the specification
enum("BLOCK_4X4 BLOCK_4X8 BLOCK_8X4 BLOCK_8X8 BLOCK_8X16 BLOCK_16X8 BLOCK_16X16 BLOCK_16X32 BLOCK_32X16 BLOCK_32X32 "
     "BLOCK_32X64 BLOCK_64X32 BLOCK_64X64 BLOCK_64X128 BLOCK_128X64 BLOCK_128X128 BLOCK_4X16 BLOCK_16X4 BLOCK_8X32 "
     "BLOCK_32X8 BLOCK_16X64 BLOCK_64X16 BLOCK_INVALID")
enum("TX_4X4 TX_8X8 TX_16X16 TX_32X32 TX_64X64 TX_4X8 TX_8X4 TX_8X16 TX_16X8 TX_16X32 TX_32X16 TX_32X64 TX_64X32 "
     "TX_4X16 TX_16X4 TX_8X32 TX_32X8 TX_16X64 TX_64X16")
enum("DCT_DCT ADST_DCT DCT_ADST ADST_ADST FLIPADST_DCT DCT_FLIPADST FLIPADST_FLIPADST ADST_FLIPADST FLIPADST_ADST "
     "IDTX V_DCT H_DCT V_ADST H_ADST V_FLIPADST H_FLIPADST")
enum("DC_PRED V_PRED H_PRED D45_PRED D135_PRED D113_PRED D157_PRED D203_PRED D67_PRED SMOOTH_PRED SMOOTH_V_PRED "
     "SMOOTH_H_PRED PAETH_PRED UV_CFL_PRED")

TX = ("4x4 8x8 16x16 32x32 64x64 4x8 8x4 8x16 16x8 16x32 32x16 32x64 64x32 4x16 16x4 8x32 32x8 16x64 64x16").split()

# name, C type, dimensions, name in the specification
enum("WEDGE_HORIZONTAL WEDGE_VERTICAL WEDGE_OBLIQUE27 WEDGE_OBLIQUE63 WEDGE_OBLIQUE117 WEDGE_OBLIQUE153")

TABLES = [
    ("subpel_filters", "int16_t", [6, 16, 8], "Subpel_Filters"),
    ("ii_weights_1d", "uint8_t", [128], "Ii_Weights_1d"),
    ("wedge_master_oblique_even", "uint8_t", [64], "Wedge_Master_Oblique_Even"),
    ("wedge_master_oblique_odd", "uint8_t", [64], "Wedge_Master_Oblique_Odd"),
    ("wedge_master_vertical", "uint8_t", [64], "Wedge_Master_Vertical"),
    ("wedge_codebook", "uint8_t", [3, 16, 3], "Wedge_Codebook"),
    ("wedge_bits", "uint8_t", [22], "Wedge_Bits"),
    ("warped_filters", "int16_t", [193, 8], "Warped_Filters"),
    ("div_lut", "int16_t", [257], "Div_Lut"),
    ("block_w4", "uint8_t", [22], "Num_4x4_Blocks_Wide"), ("block_h4", "uint8_t", [22], "Num_4x4_Blocks_High"),
    ("size_group", "uint8_t", [22], "Size_Group"), ("max_tx_size_rect", "uint8_t", [22], "Max_Tx_Size_Rect"),
    ("max_tx_depth", "uint8_t", [22], "Max_Tx_Depth"), ("partition_subsize", "uint8_t", [10, 22], "Partition_Subsize"),
    ("subsampled_size", "uint8_t", [22, 2, 2], "Subsampled_Size"), ("split_tx_size", "uint8_t", [19], "Split_Tx_Size"),
    ("tx_w_log2", "uint8_t", [19], "Tx_Width_Log2"), ("tx_h_log2", "uint8_t", [19], "Tx_Height_Log2"),
    ("tx_size_sqr", "uint8_t", [19], "Tx_Size_Sqr"), ("tx_size_sqr_up", "uint8_t", [19], "Tx_Size_Sqr_Up"),
    ("adjusted_tx_size", "uint8_t", [19], "Adjusted_Tx_Size"), ("tx_row_shift", "uint8_t", [19], "Transform_Row_Shift"),
    ("mode_to_txfm", "uint8_t", [14], "Mode_To_Txfm"), ("mode_to_angle", "uint8_t", [13], "Mode_To_Angle"),
    ("intra_mode_context", "uint8_t", [13], "Intra_Mode_Context"),
    ("palette_color_context", "int8_t", [9], "Palette_Color_Context"),
    ("dr_intra_derivative", "int16_t", [90], "Dr_Intra_Derivative"),
    ("intra_filter_taps", "int8_t", [5, 8, 7], "Intra_Filter_Taps"),
    ("filter_intra_mode_to_dir", "uint8_t", [5], "Filter_Intra_Mode_To_Intra_Dir"),
    ("sm_weights_4", "uint8_t", [4], "Sm_Weights_Tx_4x4"), ("sm_weights_8", "uint8_t", [8], "Sm_Weights_Tx_8x8"),
    ("sm_weights_16", "uint8_t", [16], "Sm_Weights_Tx_16x16"), ("sm_weights_32", "uint8_t", [32], "Sm_Weights_Tx_32x32"),
    ("sm_weights_64", "uint8_t", [64], "Sm_Weights_Tx_64x64"),
    ("tx_type_in_set_intra", "uint8_t", [3, 16], "Tx_Type_In_Set_Intra"),
    ("tx_type_in_set_inter", "uint8_t", [4, 16], "Tx_Type_In_Set_Inter"),
    ("tx_type_intra_inv_set1", "uint8_t", [7], "Tx_Type_Intra_Inv_Set1"),
    ("tx_type_intra_inv_set2", "uint8_t", [5], "Tx_Type_Intra_Inv_Set2"),
    ("tx_type_inter_inv_set1", "uint8_t", [16], "Tx_Type_Inter_Inv_Set1"),
    ("tx_type_inter_inv_set2", "uint8_t", [12], "Tx_Type_Inter_Inv_Set2"),
    ("tx_type_inter_inv_set3", "uint8_t", [2], "Tx_Type_Inter_Inv_Set3"),
    ("coeff_base_ctx_offset", "uint8_t", [19, 5, 5], "Coeff_Base_Ctx_Offset"),
    ("dc_qlookup", "int16_t", [3, 256], "Dc_Qlookup"), ("ac_qlookup", "int16_t", [3, 256], "Ac_Qlookup"),
    ("cos128_lookup", "int16_t", [65], "Cos128_Lookup"),
    ("cdef_uv_dir", "uint8_t", [2, 2, 8], "Cdef_Uv_Dir"), ("cdef_directions", "int8_t", [8, 2, 2], "Cdef_Directions"),
    ("upscale_filter", "int16_t", [64, 8], "Upscale_Filter"), ("sgr_params", "uint8_t", [16, 4], "Sgr_Params"),
    ("gaussian_sequence", "int16_t", [2048], "Gaussian_Sequence"),
]
TABLES += [("scan_" + s, "uint16_t", [int(s.split("x")[0]) * int(s.split("x")[1])], "Default_Scan_" + s)
           for s in TX if "64" not in s]

# CDFs: name, dimensions with the number of symbols last, names in the specification. Several tables become
# one with a leading index, shorter rows are padded.
CDFS = [
    ("is_inter", [4, 2], "Is_Inter"),
    ("skip_mode", [3, 2], "Skip_Mode"),
    ("segment_id_predicted", [3, 2], "Segment_Id_Predicted"),
    ("comp_mode", [5, 2], "Comp_Mode"),
    ("single_ref", [3, 6, 2], "Single_Ref"),
    ("comp_ref_type", [5, 2], "Comp_Ref_Type"),
    ("comp_ref", [3, 3, 2], "Comp_Ref"),
    ("comp_bwd_ref", [3, 2, 2], "Comp_Bwd_Ref"),
    ("uni_comp_ref", [3, 3, 2], "Uni_Comp_Ref"),
    ("compound_mode", [8, 8], "Compound_Mode"),
    ("new_mv", [6, 2], "New_Mv"),
    ("zero_mv", [2, 2], "Zero_Mv"),
    ("ref_mv", [6, 2], "Ref_Mv"),
    ("drl_mode", [3, 2], "Drl_Mode"),
    ("mv_class0_fr", [2, 2, 4], "Mv_Class0_Fr"),
    ("mv_fr", [2, 4], "Mv_Fr"),
    ("mv_class0_hp", [2], "Mv_Class0_Hp"),
    ("mv_hp", [2], "Mv_Hp"),
    ("interp_filter", [16, 3], "Interp_Filter"),
    ("motion_mode", [22, 3], "Motion_Mode"),
    ("use_obmc", [22, 2], "Use_Obmc"),
    ("inter_intra", [3, 2], "Inter_Intra"),
    ("inter_intra_mode", [3, 4], "Inter_Intra_Mode"),
    ("wedge_inter_intra", [22, 2], "Wedge_Inter_Intra"),
    ("wedge_index", [22, 16], "Wedge_Index"),
    ("compound_idx", [6, 2], "Compound_Idx"),
    ("comp_group_idx", [6, 2], "Comp_Group_Idx"),
    ("compound_type", [22, 2], "Compound_Type"),
    ("intra_frame_y_mode", [5, 5, 13], "Intra_Frame_Y_Mode"), ("y_mode", [4, 13], "Y_Mode"),
    ("uv_mode", [2, 13, 14], "Uv_Mode_Cfl_Not_Allowed Uv_Mode_Cfl_Allowed"), ("angle_delta", [8, 7], "Angle_Delta"),
    ("intrabc", [2], "Intrabc"),
    ("partition", [5, 4, 10], "Partition_W8 Partition_W16 Partition_W32 Partition_W64 Partition_W128"),
    ("tx_depth", [4, 3, 3], "Tx_8x8 Tx_16x16 Tx_32x32 Tx_64x64"), ("txfm_split", [21, 2], "Txfm_Split"),
    ("filter_intra_mode", [5], "Filter_Intra_Mode"), ("filter_intra", [22, 2], "Filter_Intra"),
    ("segment_id", [3, 8], "Segment_Id"), ("skip", [3, 2], "Skip"),
    ("palette_y_size", [7, 7], "Palette_Y_Size"), ("palette_uv_size", [7, 7], "Palette_Uv_Size"),
    ("palette_color_y", [7, 5, 8], " ".join("Palette_Size_%d_Y_Color" % i for i in range(2, 9))),
    ("palette_color_uv", [7, 5, 8], " ".join("Palette_Size_%d_Uv_Color" % i for i in range(2, 9))),
    ("palette_y_mode", [7, 3, 2], "Palette_Y_Mode"), ("palette_uv_mode", [2, 2], "Palette_Uv_Mode"),
    ("delta_q", [4], "Delta_Q"), ("delta_lf", [4], "Delta_Lf"),
    ("intra_tx_type_set1", [2, 13, 7], "Intra_Tx_Type_Set1"), ("intra_tx_type_set2", [3, 13, 5], "Intra_Tx_Type_Set2"),
    ("inter_tx_type_set1", [2, 16], "Inter_Tx_Type_Set1"), ("inter_tx_type_set2", [12], "Inter_Tx_Type_Set2"),
    ("inter_tx_type_set3", [4, 2], "Inter_Tx_Type_Set3"),
    ("cfl_sign", [8], "Cfl_Sign"), ("cfl_alpha", [6, 16], "Cfl_Alpha"), ("use_wiener", [2], "Use_Wiener"),
    ("use_sgrproj", [2], "Use_Sgrproj"), ("restoration_type", [3], "Restoration_Type"),
    ("mv_joint", [4], "Mv_Joint"), ("mv_class", [2, 11], "Mv_Class"), ("mv_class0_bit", [2], "Mv_Class0_Bit"),
    ("mv_bit", [10, 2], "Mv_Bit"), ("mv_sign", [2], "Mv_Sign"),
    ("txb_skip", [4, 5, 13, 2], "Txb_Skip"),
    ("eob_pt", [4, 7, 2, 2, 11], " ".join("Eob_Pt_%d" % (16 << i) for i in range(7))),
    ("eob_extra", [4, 5, 2, 9, 2], "Eob_Extra"), ("dc_sign", [4, 2, 3, 2], "Dc_Sign"),
    ("coeff_base_eob", [4, 5, 2, 4, 3], "Coeff_Base_Eob"), ("coeff_base", [4, 5, 2, 42, 4], "Coeff_Base"),
    ("coeff_br", [4, 5, 2, 21, 4], "Coeff_Br"),
]


def fail(msg):
    sys.exit("gen_av1_tables: " + msg)


def load(path):
    text = "\n".join(open(f, encoding="utf-8").read() for f in sorted(glob.glob(path + "/[01]*.md")))
    for m in re.finditer(r"^\| `(\w+)`\s*\|\s*(\d+)\s*\|", text, flags=re.M):
        NAMES.setdefault(m.group(1), int(m.group(2)))
    text = re.sub(r"- +(?=[0-9])", "-", text)
    return re.sub(r"/\*.*?\*/", "", re.sub(r"//.*", "", text), flags=re.S)


def parse(text, name):
    m = re.search(r"^[ \t]*" + name + r"\s*(?:\[[^=]*\])\s*=\s*(?=\{)", text, flags=re.M)
    if not m:
        fail("no table " + name)
    stack = [[]]
    for t in re.finditer(r"[{},]|-?\w+(?:\s*[+*]\s*\d+)?|\S", text[m.end():]):
        t = t.group(0)
        if t == "{":
            stack.append([])
        elif t == "}":
            top = stack.pop()
            stack[-1].append(top)
            if len(stack) == 1:
                return stack[0][0]
        elif t != ",":
            val = []
            for part in re.split(r"[+*]", t):
                part = part.strip()
                val.append(int(part) if re.fullmatch(r"-?\d+", part) else NAMES.get(part))
                if val[-1] is None:
                    fail("%s: unknown token %s" % (name, t))
            stack[-1].append(math.prod(val) if "*" in t else sum(val))
    fail("%s: no end" % name)


def shape(name, v, dims):
    if not dims:
        if isinstance(v, list):
            fail(name + ": nested too deep")
        return
    if not isinstance(v, list) or len(v) != dims[0]:
        fail("%s: expected %d entries, found %s" % (name, dims[0], len(v) if isinstance(v, list) else v))
    for e in v:
        shape(name, e, dims[1:])


def flat(v):
    return [x for e in v for x in flat(e)] if isinstance(v, list) else [v]


# Rows of n symbols become n - 1 values of 32768 minus the cumulative probability and the counter
def invert(name, v, symbols):
    if isinstance(v[0], list):
        return [invert(name, e, symbols) for e in v]
    if v[-2:] != [32768, 0] or any(a > b for a, b in zip(v[:-1], v[1:-1])) or len(v) - 1 > symbols:
        fail("%s: not a CDF %s" % (name, v))
    return [32768 - x for x in v[:-2]] + [0] * (symbols - len(v) + 2)


def cdf(text, name, dims, sources):
    parts = [invert(s, parse(text, "Default_" + s + "_Cdf"), dims[-1]) for s in sources.split()]
    if name == "eob_pt":  # the two largest have no context, and the index of the quantizer comes first
        parts = [p if i < 5 else [[[r, r] for r in q] for q in p] for i, p in enumerate(parts)]
        return [[p[q] for p in parts] for q in range(4)]
    if name == "mv_class" and not isinstance(parts[0][0], list):
        return [parts[0], parts[0]]
    return parts if len(parts) > 1 else parts[0]


def check(name, v):
    f = flat(v)
    if name.startswith("scan_"):
        w, h = (int(x) for x in name[5:].split("x"))
        at = {p: i for i, p in enumerate(f)}
        if sorted(f) != list(range(w * h)):
            fail(name + ": not a permutation")
        # The contexts need the coefficients to the right and below to be decoded first, which is in reverse order
        if any((p % w and at[p - 1] > at[p]) or (p >= w and at[p - w] > at[p]) for p in f):
            fail(name + ": wrong order")
    if name in ("upscale_filter", "subpel_filters", "warped_filters") and any(
            sum(f[i:i + 8]) != 128 for i in range(0, len(f), 8)):
        fail(name + ": filter sum")
    if name in ("dc_qlookup", "ac_qlookup") and any(a > b for r in v for a, b in zip(r, r[1:])):
        fail(name + ": not monotonic")
    if name.startswith("sm_weights") and any(a < b for a, b in zip(f, f[1:])):
        fail(name + ": not monotonic")
    if name == "cos128_lookup" and any(x != round(4096 * math.cos(i * math.pi / 128)) for i, x in enumerate(f)):
        fail(name + ": differs from its formula")
    if name.startswith("tx_type_in") and "inv" in name and len(set(f)) != len(f):
        fail(name + ": not unique")


# The matrices of all sizes follow from the one of 32x32, which is symmetric, and the one of 32x16
def quantizer_matrix(text):
    full = parse(text, "Quantizer_Matrix")
    offset = parse(text, "Qm_Offset")
    shape("Quantizer_Matrix", full, [15, 2, 3344])
    out = []
    for level in full:
        out.append([])
        for m in level:
            sq = m[offset[3]:offset[3] + 1024]
            wide = m[offset[10]:offset[10] + 512]
            out[-1].append([sq[i * 32 + j] for i in range(32) for j in range(i + 1)] + wide)
            for s, o in zip(TX, offset):
                w, h = (min(32, int(x)) for x in s.split("x"))
                fw, fh = (32, 32) if w == h else (32, 16) if w > h else (16, 32)
                rw, rh = fw // w, fh // h
                at = [[((rh * i + (rh + 1) // 2 - 1), (rw * j + (rw + 1) // 2 - 1)) for j in range(w)] for i in range(h)]
                want = [sq[y * 32 + x] if w == h else wide[y * 32 + x] if w > h else wide[x * 32 + y]
                        for row in at for y, x in row]
                if want != m[o:o + w * h]:
                    fail("quantizer matrix %s is not derived" % s)
    return out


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
    print("// AV1 tables, extracted from the AV1 Bitstream & Decoding Process Specification by")
    print("// scripts/gen_av1_tables.py, do not edit")
    print("// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>")
    print("// SPDX-License-Identifier: GPL-2.0-only\n")
    print("#pragma once\n\n#include <cstdint>\n\nnamespace media::av1_detail::tab {\n")
    total = 0

    def put(name, ctype, dims, v):
        nonlocal total
        shape(name, v, dims)
        check(name, v)
        bits = int(ctype.strip("uint_")) - (ctype[0] != "u")
        if not all((-(1 << bits) if ctype[0] != "u" else 0) <= x < 1 << bits for x in flat(v)):
            fail(name + ": out of range for " + ctype)
        total += len(flat(v))
        print("inline constexpr %s %s%s =\n%s;\n" % (ctype, name, "".join("[%d]" % d for d in dims), emit(v, dims, 0)))

    for name, ctype, dims, source in TABLES:
        put(name, ctype, dims, parse(text, source))
    print("// For each level, and luma or chroma: the lower left half of 32x32, then 32x16. The others are derived.")
    put("quantizer_matrix", "uint8_t", [15, 2, 528 + 512], quantizer_matrix(text))
    print("// Default CDFs, as 32768 minus the values of the specification. The last entry of a row is the counter.\n")
    for name, dims, sources in CDFS:
        put("cdf_" + name, "uint16_t", dims, cdf(text, name, dims, sources))
    print("} // namespace media::av1_detail::tab")
    print("%d tables, %d entries, all checks passed" % (len(TABLES) + len(CDFS) + 1, total), file=sys.stderr)


main()
