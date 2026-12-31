#!/usr/bin/env python3
# Makes lib/encoding/tables.h and lib/encoding/indexes.dat from the index files of the Encoding Standard
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""make-encodings.py <directory with encodings.json and index-*.txt of https://encoding.spec.whatwg.org/>"""
import json
import pathlib
import sys
import zlib

LICENSE = """
// The data is from the Encoding Standard, https://encoding.spec.whatwg.org/
//
// Copyright (c) WHATWG (Apple, Google, Mozilla, Microsoft). BSD 3-Clause License:
//
// Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
// following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
//    disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
//    products derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
// INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
// WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
"""

MANY = ["big5", "euc-kr", "gb18030", "jis0208", "jis0212"]

src, out = pathlib.Path(sys.argv[1]), pathlib.Path(__file__).parent.parent / "lib/encoding"


def index(name):
    pairs = (l.split("\t")[:2] for l in open(src / f"index-{name}.txt", encoding="utf-8") if l.strip() and l[0] != "#")
    return {int(p): int(c, 16) for p, c in pairs}


def packed(name):
    """For each pointer 0 without a character, else 1 + the distance to the character after the last one, zigzag, 7 bits a byte."""
    table, data, last = index(name), bytearray(), -1
    for p in range(max(table) + 1):
        v = 0
        if p in table:
            d = table[p] - last - 1
            v = (d * 2 if d >= 0 else -d * 2 - 1) + 1
            last = table[p]
        while v >= 128:
            data.append(v & 127 | 128)
            v >>= 7
        data.append(v)
    return max(table) + 1, bytes(data)


def lines(values):
    text, line = [], "   "
    for v in values:
        if len(line) + len(v) + 2 > 150:
            text.append(line)
            line = "   "
        line += f" {v},"
    return "\n".join(text + [line])


def ident(name):
    return "".join(w[:1].upper() + w[1:].lower() for w in name.replace("_", "-").split("-"))


groups = json.load(open(src / "encodings.json", encoding="utf-8"))
single = [e["name"] for e in groups[1]["encodings"]]
names = ["UTF-8"] + single + [e["name"] for g in groups[2:] for e in g["encodings"]]
assert groups[1]["heading"] == "Legacy single-byte encodings" and len(names) == sum(len(g["encodings"]) for g in groups)
labels = sorted((l, e["name"]) for g in groups for e in g["encodings"] for l in e["labels"])

h = ["// Names, labels and characters of the encodings of the web, made by scripts/make-encodings.py\n// Copyright (C) 2026 René Rebe <rene@exactco.de>\n// SPDX-License-Identifier: GPL-2.0-only AND BSD-3-Clause\n//" + LICENSE,
     '#pragma once\n\n#include "encoding.h"\n\nnamespace encoding {\n',
     "inline constexpr std::string_view kNames[] = { // in the order of Encoding\n" + lines(['""'] + [f'"{n}"' for n in names]) + "\n};\n",
     "struct Label {\n    std::string_view label;\n    Encoding encoding;\n};\n",
     "inline constexpr Label kLabels[] = { // sorted\n" + lines([f'{{"{l}", Encoding::{ident(n)}}}' for l, n in labels]) + "\n};\n",
     f"// The characters of 0x80 to 0xFF, 0 = none, from Encoding::{ident(single[0])} on\ninline constexpr uint16_t kSingleByte[][128] = {{"]
for n in single:
    t = index("iso-8859-8" if n == "ISO-8859-8-I" else n.lower())
    h.append(f"    {{ // {n}\n" + lines([f"{t.get(i, 0):#x}" for i in range(128)]) + "\n    },")
h.append("};\n")
ranges, kana = index("gb18030-ranges"), index("iso-2022-jp-katakana")
h.append("struct Range {\n    uint32_t pointer, character;\n};\n")
h.append("inline constexpr Range kGb18030Ranges[] = {\n" + lines([f"{{{p}, {c:#x}}}" for p, c in sorted(ranges.items())]) + "\n};\n")
h.append("// The wide form of U+FF61 to U+FF9F\ninline constexpr uint16_t kIso2022JpKatakana[] = {\n" + lines([f"{c:#x}" for _, c in sorted(kana.items())]) + "\n};\n")
blob, sizes = b"", []
for n in MANY:
    size, data = packed(n)
    sizes.append(str(size))
    blob += data
h.append("// indexes.dat holds the indexes " + ", ".join(MANY) + " with so many pointers\ninline constexpr uint32_t kIndexSizes[] = {" + ", ".join(sizes) + "};")
h.append(f"inline constexpr uint32_t kUnpackedSize = {len(blob)};\n")
h.append("} // namespace encoding")
(out / "tables.h").write_text("\n".join(h) + "\n", encoding="utf-8")
(out / "indexes.dat").write_bytes(zlib.compress(blob, 9))
