#!/usr/bin/env python3
# Makes lib/unicode/data/ from the files of the Unicode character database that ICU has in source/data/unidata
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
"""make-unicode.py DIR            writes the files
make-unicode.py --check [DIR]  fails if a file was changed by hand, or with DIR if it is not what DIR gives
make-unicode.py --copy         writes lib/unicode/copy.h only, after a change of another header there
make-unicode.py --rivr DIR     prints rivr/lib/std/uwidth.rv, the columns of characters

DIR holds ppucd.txt, emoji-sequences.txt, emoji-zwj-sequences.txt and norm2/uts46.txt."""
import hashlib
import re
import sys
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "lib/unicode/data"
COUNT = 0x110000
FLAGS = {  # of utf8::Property, in the order of their bits
    "Alpha": "Alphabetic", "WSpace": "White_Space", "Upper": "Uppercase", "Lower": "Lowercase", "Cased": "Cased", "CI": "Case_Ignorable",
    "SD": "Soft_Dotted", "DI": "Default_Ignorable", "IDS": "ID_Start", "IDC": "ID_Continue", "Emoji": "Emoji", "EPres": "Emoji_Presentation",
    "EMod": "Emoji_Modifier", "EBase": "Emoji_Modifier_Base", "ExtPict": "Extended_Pictographic", "RI": "Regional_Indicator"}
SETS = [  # the other binary properties of ECMA-262
    "AHex", "Bidi_C", "Bidi_M", "CWCF", "CWCM", "CWKCF", "CWL", "CWT", "CWU", "Dash", "Dep", "Dia", "EComp", "Ext", "Gr_Base", "Gr_Ext", "Hex",
    "IDSB", "IDST", "Ideo", "Join_C", "LOE", "Math", "NChar", "Pat_Syn", "Pat_WS", "QMark", "Radical", "STerm", "Term", "UIdeo", "VS", "XIDC",
    "XIDS"]


class Database:
    """chars[c] is a dict of the properties of c; many characters share one."""

    def __init__(self, directory):
        defaults, block, first, last = {}, {}, 1, 0
        self.values, self.names, self.chars = {}, {}, []
        for line in open(directory / "ppucd.txt", encoding="utf-8"):
            f = line.rstrip("\n").split(";")
            if f[0] == "ucd":
                self.version = f[1]
            elif f[0] == "property":
                self.names[f[2]] = [n for n in f[2:] if n]
            elif f[0] == "value":
                self.values.setdefault(f[1], {})[f[2]] = f[2:]
            elif f[0] in ("defaults", "block", "cp", "unassigned"):
                a, _, b = f[1].partition("..")
                a, b = int(a, 16), int(b or a, 16)
                if f[0] == "defaults":
                    self.apply(defaults, f[2:])
                    self.chars = [defaults] * COUNT
                    continue
                if f[0] == "block":
                    block, first, last = dict(defaults), a, b
                    p = block
                else:  # what a block says is for its assigned characters (toolutil/ppucd.cpp of ICU)
                    p = dict(block if f[0] == "cp" and first <= a <= last else defaults)
                self.apply(p, f[2:])
                self.chars[a:b + 1] = [p] * (b - a + 1)

    @staticmethod
    def apply(p, fields):
        for f in fields:
            if "=" in f:
                key, value = f.split("=", 1)
                p[key] = value
            elif f[0] == "-":
                p.pop(f[1:], None)
            else:
                p[f] = True

    def map(self, key):
        """The value of key(properties) for each character"""
        cache = {}
        for p in self.chars:
            if id(p) not in cache:
                cache[id(p)] = key(p)
        return [cache[id(p)] for p in self.chars]

    def used(self, prop, first):
        """The values that characters have, first those of `first`"""
        have = {p[prop] for p in {id(p): p for p in self.chars}.values()}
        return first + [v for v in self.values[prop] if v in have and v not in first]


def lines(items):
    out, line = [], "   "
    for item in items:
        if len(line) + len(item) + 2 > 150:
            out.append(line)
            line = "   "
        line += f" {item},"
    return "\n".join(out + [line])


def array(kind, name, values):
    return f"inline constexpr {kind} {name}[{len(values)}] = {{\n{lines(map(str, values))}\n}};\n"


def fit(values):
    return "uint8_t" if max(values) < 256 else "uint16_t" if max(values) < 65536 else "uint32_t"


def staged(name, values):
    """Three arrays, in which equal blocks are stored once, with the block sizes that make them smallest"""
    def blocks(v, bits):
        seen, index = {}, []
        for i in range(0, len(v), 1 << bits):
            index.append(seen.setdefault(tuple(v[i:i + (1 << bits)]), len(seen)))
        return index, [x for b in seen for x in b]

    def size(v):
        return len(v) * {"uint8_t": 1, "uint16_t": 2, "uint32_t": 4}[fit(v)]
    best = None
    for low_bits in range(3, 8):
        index, low = blocks(values, low_bits)
        for mid_bits in range(3, 8):
            top, mid = blocks(index, mid_bits)
            bytes_ = size(top) + size(mid) + size(low)
            if best is None or bytes_ < best[0]:
                best = bytes_, top, mid, low, mid_bits, low_bits
    bytes_, top, mid, low, mid_bits, low_bits = best
    return (f"// {bytes_:,} bytes\n" + "".join(array(fit(v), f"{name}{part}", v) for part, v in (("Top", top), ("Mid", mid), ("Low", low)))
            + f"using {name[1:]}Table = Staged<{name}Top, {name}Mid, {name}Low, {mid_bits}, {low_bits}>;\n")


def records(values):
    """(index of each value, the values) with the one of U+10FFFF first"""
    seen = {values[-1]: 0}
    return [seen.setdefault(v, len(seen)) for v in values], list(seen)


def enum(name, names):
    return f"enum class {name} : uint8_t {{\n{lines(names)}\n}};\n"


def names_of(lists):
    """Names of values one behind the other: each ends with a zero, each value with another one"""
    out = []
    for names in lists:
        out.append("".join(f"{n}\\0" for n in dict.fromkeys(names)) + "\\0")
    text, line = [], ""
    for o in out:
        if len(line) + len(o) > 140:
            text.append(f'    "{line}"')
            line = ""
        line += o
    return "\n".join(text + [f'    "{line}"'])


def distances(is_in):
    """The places where a set begins and ends, each as its distance to the last one, seven bits a byte"""
    out, last, now = [], 0, False
    for c in range(COUNT + 1):
        x = c < COUNT and is_in[c]
        if x != now:
            v, last, now = c - last, c, x
            while v >= 128:
                out.append(v & 127 | 128)
                v >>= 7
            out.append(v)
    return out


def characters(db):
    categories = db.used("gc", ["Lu", "Ll", "Lt", "Lm", "Lo", "Mn", "Mc", "Me", "Nd", "Nl", "No"])
    values, kinds = records(db.map(lambda p: (categories.index(p["gc"]), sum(1 << i for i, f in enumerate(FLAGS) if f in p))))
    return f"""namespace utf8 {{

{enum("Category", categories)}
enum class Property : uint8_t {{
{lines(FLAGS.values())}
}};

namespace data {{

struct Character {{
    Category category;
    uint16_t flags; // 1 << Property
}};
{array("Character", "kCharacters", [f"{{Category::{categories[c]}, {f:#x}}}" for c, f in kinds])}
{staged("kCharacter", values)}
}} // namespace data
}} // namespace utf8
"""


def scripts(db):
    used = db.used("sc", ["Zyyy", "Zinh"])
    long = [db.values["sc"][s][1] for s in used]
    ranges, lists, last = [], {}, None
    for c, scx in enumerate(db.map(lambda p: "" if p["scx"] in ("<script>", p["sc"]) else p["scx"])):
        if scx:
            k = lists.setdefault(tuple(sorted(used.index(s) for s in scx.split())), len(lists))
            if last == (c - 1, k):
                ranges[-1][1] += 1
            else:
                ranges.append([c, 1, k])
            last = c, k
    starts, flat = [0], []
    for x in lists:
        flat += x
        starts.append(len(flat))
    index = db.map(lambda p: used.index(p["sc"]))
    return f"""namespace utf8 {{

{enum("Script", long)}
namespace data {{

{staged("kScript", index)}
// Characters with more than one script, or another one, in Script_Extensions
struct Extension {{
    uint32_t first;
    uint16_t count;
    uint8_t  list;
}};
{array("Extension", "kExtensions", [f"{{{a:#x}, {n}, {k}}}" for a, n, k in ranges])}
// The scripts of list i are kExtensionScripts[kExtensionStart[i]] up to those of the next list
{array(fit(starts), "kExtensionStart", starts)}{array("uint8_t", "kExtensionScripts", flat)}
}} // namespace data
}} // namespace utf8
"""


def bidi(db):
    classes = db.used("bc", ["L", "R", "AL", "EN", "ES", "ET", "AN", "CS", "NSM", "BN", "B", "S", "WS", "ON"])
    joins = db.used("jt", ["U"])
    values, kinds = records(db.map(lambda p: (classes.index(p["bc"]), joins.index(p["jt"]))))
    pairs = [(c, int(m, 16)) for c, m in enumerate(db.map(lambda p: p.get("bmg", "<"))) if m[0] != "<"]
    partner = dict(pairs)
    assert partner == {b: a for a, b in pairs}
    for c, p in enumerate(db.chars):  # so bidi.h needs no table of brackets
        kind = {"Ps": "o", "Pe": "c"}.get(p["gc"], "n") if p["bc"] == "ON" and c in partner else "n"
        assert kind == p.get("bpt", "n") and (kind == "n" or int(p["bpb"], 16) == partner[c]), hex(c)
    return f"""namespace utf8 {{

// As the standard shortens them
{enum("Bidi", classes)}{enum("Join", joins)}
namespace data {{

struct Direction {{
    Bidi bidi;
    Join join;
}};
{array("Direction", "kDirections", [f"{{Bidi::{classes[b]}, Join::{joins[j]}}}" for b, j in kinds])}
{staged("kDirection", values)}
// Pairs, sorted: a character and the one with its mirrored picture
{array("uint32_t", "kMirrored", [f"{v:#x}" for p in pairs for v in p])}
}} // namespace data
}} // namespace utf8
"""


def joined(db):
    """Arabic letters by how they join: their old compatibility characters, for fonts without rules for it"""
    kinds = ["Iso", "Fin", "Init", "Med"]
    letters, alefs = {}, {}
    for c, p in enumerate(db.chars):
        if p["dt"] in kinds and (0xFB50 <= c < 0xFE00 or 0xFE70 <= c < 0xFF00):
            m = [int(x, 16) for x in p["dm"].split()]
            if len(m) == 1:
                letters.setdefault(m[0], {})[p["dt"]] = c
            elif m[0] == 0x644 and m[1] in (0x622, 0x623, 0x625, 0x627):
                alefs.setdefault(m[1], {})[p["dt"]] = c
    assert all(set(f) == {"Iso", "Fin"} for f in alefs.values()) and len(alefs) == 4
    assert all(c < 0x10000 for c in letters)
    return f"""namespace utf8::data {{

struct Joined {{
    uint16_t letter, forms[4]; // alone, last, first, in the middle; 0 if there is none
}};
// Sorted by letter
{array("Joined", "kJoined", [f"{{{c:#x}, {{{', '.join(f'{f.get(k, 0):#x}' for k in kinds)}}}}}" for c, f in sorted(letters.items())])}
// Lam with the letter behind it as one character: alone, last
{array("Joined", "kLamAlef", [f"{{{c:#x}, {{{f['Iso']:#x}, {f['Fin']:#x}, 0, 0}}}}" for c, f in sorted(alefs.items())])}
}} // namespace utf8::data
"""


def normalization(db):
    checks = [("NFD_QC", "N"), ("NFKD_QC", "N"), ("NFC_QC", "N"), ("NFC_QC", "M"), ("NFKC_QC", "N"), ("NFKC_QC", "M")]
    values, kinds = records(db.map(lambda p: (int(p.get("ccc", 0)), sum(1 << i for i, (q, v) in enumerate(checks) if p.get(q, "Y") == v))))
    ccc = [kinds[v][0] for v in values]
    steps = {c: (p["dt"] == "Can", [int(x, 16) for x in p["dm"].split()]) for c, p in enumerate(db.chars)
             if p["dt"] != "None" and p["dm"][:1] != "<" and not 0xAC00 <= c < 0xD7A4}

    def whole(c, compatible):
        if c not in steps or not (steps[c][0] or compatible):
            return [c]
        return [x for part in steps[c][1] for x in whole(part, compatible)]
    index, texts, data = [0] * COUNT, {}, []
    for c in steps:
        both = [whole(c, compatible) for compatible in (False, True)]
        for t in both:  # is in canonical order
            assert all(not 0 < ccc[y] < ccc[x] for x, y in zip(t, t[1:]))
        canonical, compatible = ("".join(map(chr, t)).encode() for t in both)
        entry = [len(compatible)] + list(compatible)
        if steps[c][0]:
            entry = [len(canonical) | 0x40] + list(canonical)
            if compatible != canonical:
                entry = [entry[0] | 0x80] + entry[1:] + [len(compatible)] + list(compatible)
        assert len(canonical) < 64 and len(compatible) < 64
        key = tuple(entry)
        if key not in texts:
            texts[key] = len(data) + 1
            data += entry
        index[c] = texts[key]
    pairs = sorted((d[0], d[1], c) for c, (canonical, d) in steps.items() if canonical and len(d) == 2 and "Comp_Ex" not in db.chars[c])
    near = [p for p in pairs if max(p) < 0x10000]
    far = [p for p in pairs if max(p) >= 0x10000]
    return f"""namespace utf8::data {{

enum : uint8_t {{ kNotD = 1, kNotKD = 2, kNotC = 4, kMaybeC = 8, kNotKC = 16, kMaybeKC = 32 }}; // the quick checks

struct Mark {{
    uint8_t combining_class, checks;
}};
{array("Mark", "kMarks", [f"{{{c}, {q}}}" for c, q in kinds])}
{staged("kMark", values)}
// 1 + the place of a character's decomposition in kDecompositions, 0 without one. Hangul has none here
{staged("kDecomposition", index)}
// All the way down, in UTF-8 behind its count of bytes: with 0x40 a canonical one, with 0x80 another one for compatibility follows
{array("uint8_t", "kDecompositions", data)}
// Two characters and the one that they make, sorted: those below 10000, and the others
{array("uint16_t", "kPairs", [f"{v:#x}" for p in near for v in p])}{array("uint32_t", "kFarPairs", [f"{v:#x}" for p in far for v in p])}
}} // namespace utf8::data
"""


def case(db):
    def one(p, c, key):
        v = p[key]
        return 0 if v[0] == "<" else int(v, 16) - c

    def more(p, key, simple):  # "<" stands for the character itself, and none for the simple mapping
        v = p.get(key, "<")
        return v if v[0] != "<" and v != p[simple] and " " in v else None
    full, values = [], []
    for c, p in enumerate(db.chars):
        steps = tuple(one(p, c, k) for k in ("suc", "slc", "stc", "scf"))
        several = [more(p, k, s) for k, s in (("uc", "suc"), ("tc", "stc"), ("cf", "scf"))]
        assert more(p, "lc", "slc") is None or c == 0x130
        if any(several):
            full.append((c, [[int(x, 16) for x in v.split()] if v else [] for v in several]))
        values.append((*steps, any(several)))
    values, kinds = records(values)
    entries = [f"{{{c:#x}, {{{', '.join('{' + ', '.join(f'{x:#x}' for x in (m + [0] * 3)[:3]) + '}' for m in maps)}}}}}" for c, maps in full]
    return f"""namespace utf8::data {{

struct Case {{
    int32_t upper, lower, title, fold; // distances to the character that stands for it alone
    bool    several;                   // it is in kSeveral too
}};
{array("Case", "kCases", ["{" + ", ".join(str(x).lower() for x in k) + "}" for k in kinds])}
{staged("kCase", values)}
// Characters that become more than one, sorted; without characters where one stands alone. Lower case has only U+0130
struct Several {{
    uint32_t c;
    uint16_t to[3][3]; // upper, title, fold
}};
{array("Several", "kSeveral", entries)}
}} // namespace utf8::data
"""


def columns(db):
    """0 for marks and the like, 2 for wide characters; those not assigned between two of the same kind are as these"""
    def kind(p, c):
        zero = (p["gc"] in ("Mn", "Me", "Cf") and c != 0xAD) or 0x1160 <= c <= 0x11FF or 0xD7B0 <= c <= 0xD7FF
        return 0 if zero else 2 if p["ea"] in ("W", "F") else 1
    out, last, gap = [], 1, 0
    for c, p in enumerate(db.chars):
        out.append(kind(p, c))
        if p["gc"] == "Cn":
            gap += 1
        else:
            if gap and out[-1] == last != 1:
                out[c - gap:c] = [last] * gap
            last, gap = out[-1], 0
    return out


def graphemes(db):
    breaks, conjuncts = db.used("GCB", ["XX"]), ["None", "Consonant", "Extend", "Linker"]
    flags = {"Emoji": "kEmoji", "EPres": "kPicture", "EMod": "kSkinColor", "ExtPict": "kPictographic"}
    keys = db.map(lambda p: (breaks.index(p["GCB"]), conjuncts.index(p["InCB"]), sum(1 << i for i, f in enumerate(flags) if f in p)))
    values, kinds = records([(*k, w) for k, w in zip(keys, columns(db))])
    return f"""namespace utf8::data {{

// As the standard shortens them
{enum("Break", breaks)}enum class Conjunct : uint8_t {{ {", ".join(["No"] + conjuncts[1:])} }};
enum : uint8_t {{ {", ".join(f"{n} = {1 << i}" for i, n in enumerate(flags.values()))} }}; // Emoji, Emoji_Presentation, Emoji_Modifier, Extended_Pictographic

struct Grapheme {{
    Break    type;
    Conjunct conjunct;
    uint8_t  flags, width; // columns on a terminal
}};
{array("Grapheme", "kGraphemes", [f"{{Break::{breaks[b]}, Conjunct::{(['No'] + conjuncts[1:])[j]}, {f}, {w}}}" for b, j, f, w in kinds])}
{staged("kGrapheme", values)}
}} // namespace utf8::data
"""


def segments(db):
    alias = {"AI": "AL", "SG": "AL", "XX": "AL", "CJ": "NS"}  # LB1
    flags = ["kPictogram", "kLetter", "kWide", "kInitialQuote", "kFinalQuote", "kFuturePicture"]

    def line(p):
        return ("CM" if p["gc"] in ("Mn", "Mc") else "AL") if p["lb"] == "SA" else alias.get(p["lb"], p["lb"])

    def key(p):
        k = line(p)
        is_set = ("ExtPict" in p, "Alpha" in p or p["WB"] in ("LE", "HL", "NU", "KA"), p["ea"] in ("F", "W", "H"),
                  k == "QU" and p["gc"] == "Pi", k == "QU" and p["gc"] == "Pf", "ExtPict" in p and p["gc"] == "Cn")
        return p["WB"], p["SB"], k, sum(1 << i for i, x in enumerate(is_set) if x)
    values, kinds = records(db.map(key))
    names = [["XX"] + sorted({k[i] for k in kinds} - {"XX"}) for i in range(3)]
    return f"""namespace utf8::data {{

// As the standard shortens them. No character has Line::XX, which stands for the start and the end of the text
{enum("WordBreak", names[0])}{enum("SentenceBreak", names[1])}{enum("Line", names[2])}enum : uint8_t {{ {", ".join(f"{n} = {1 << i}" for i, n in enumerate(flags))} }};

struct Segment {{
    WordBreak     word;
    SentenceBreak sentence;
    Line          line;
    uint8_t       flags;
}};
{array("Segment", "kSegments", [f"{{WordBreak::{w}, SentenceBreak::{s}, Line::{k}, {f}}}" for w, s, k, f in kinds])}
{staged("kSegment", values)}
}} // namespace utf8::data
"""


def sets(db, directory):
    groups = {}
    categories = db.used("gc", ["Lu", "Ll", "Lt", "Lm", "Lo", "Mn", "Mc", "Me", "Nd", "Nl", "No"])
    for v, names in db.values["gc"].items():
        groups[v] = names, sum(1 << i for i, c in enumerate(categories) if c == v or c[0] == v or (v == "LC" and c in ("Lu", "Ll", "Lt")))
    data, starts = [], []

    def add(is_in):
        starts.append(len(data))
        data.extend(distances(is_in))
    for s in SETS:
        add(db.map(lambda p: s in p))

    # Sequences: how many characters are as in the one before, how many follow, and those as places in an alphabet
    kinds = {k: [] for k in ("Basic_Emoji", "Emoji_Keycap_Sequence", "RGI_Emoji_Modifier_Sequence", "RGI_Emoji_Flag_Sequence",
                             "RGI_Emoji_Tag_Sequence", "RGI_Emoji_ZWJ_Sequence")}
    for name in ("emoji-sequences.txt", "emoji-zwj-sequences.txt"):
        for line in open(directory / name, encoding="utf-8"):
            f = line.split("#")[0].split(";") if not line.startswith("#") else []
            if len(f) < 2:
                continue
            a, _, b = f[0].strip().partition("..")
            seqs = [(c,) for c in range(int(a, 16), int(b, 16) + 1)] if b else [tuple(int(x, 16) for x in a.split())]
            kinds[f[1].strip()] += seqs
    basic = kinds.pop("Basic_Emoji")
    single, styled = {s[0] for s in basic if len(s) == 1}, {s[0] for s in basic if len(s) == 2}
    assert all(len(s) == 1 or s[1:] == (0xFE0F,) for s in basic)
    add([c in single for c in range(COUNT)])
    add([c in styled for c in range(COUNT)])
    modified = set(kinds.pop("RGI_Emoji_Modifier_Sequence"))
    bases = {s[0] for s in modified}
    assert modified == {(b, m) for b in bases for m in range(0x1F3FB, 0x1F400)}
    add([c in bases for c in range(COUNT)])
    for seqs in kinds.values():
        seqs.sort()
    alphabet = sorted({c for seqs in kinds.values() for s in seqs for c in s})
    assert len(alphabet) <= 256
    packed, places = [], [0]
    for seqs in kinds.values():
        last = ()
        for s in seqs:
            same = next((i for i, (x, y) in enumerate(zip(s, last)) if x != y), min(len(s), len(last)))
            assert same < 16 and len(s) - same < 16
            packed += [same << 4 | len(s) - same] + [alphabet.index(c) for c in s[same:]]
            last = s
        places.append(len(packed))
    used = db.used("sc", ["Zyyy", "Zinh"])
    return f"""namespace utf8::data {{

inline constexpr char kCategoryNames[] =
{names_of(n for n, _ in groups.values())};
{array("uint32_t", "kCategoryMasks", [f"{m:#x}" for _, m in groups.values()])}
inline constexpr char kScriptNames[] = // in the order of Script
{names_of(db.values["sc"][s] for s in used)};

inline constexpr char kPropertyNames[] = // in the order of Property, then of kSets
{names_of([*(db.names[f] for f in FLAGS), *(db.names[s] for s in SETS)])};

// Where each set begins in kSets: the places where it begins and ends, as distances of seven bits a byte.
// The last three: Basic_Emoji of one character, those before U+FE0F, and what the five skin colors follow in RGI_Emoji
{array(fit(starts + [len(data)]), "kSetStart", starts + [len(data)])}{array("uint8_t", "kSets", data)}
inline constexpr char kSequenceNames[] = // in the order of kSequences
{names_of([k] for k in kinds)};
// Sequences of more than one character: characters as in the one before << 4 | those that follow, as places in kSequenceAlphabet
{array(fit(places), "kSequenceStart", places)}{array("uint32_t", "kSequenceAlphabet", [f"{c:#x}" for c in alphabet])}{array("uint8_t", "kSequences", packed)}
}} // namespace utf8::data
"""



HEADER = """// {title} (Unicode {version})
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only AND Unicode-3.0
// Made by scripts/make-unicode.py, do not edit. SHA-256 of all that follows this line: {digest}
// The data: Copyright © 1991-2026 Unicode, Inc., see LICENSE

#include "../copy.h"

#ifndef LIB_UNICODE_DATA_{guard}_H
#define LIB_UNICODE_DATA_{guard}_H

#include "../staged.h"

"""


def hosts(db, directory):
    refused = {0xFFFD}  # the file writes it for what is refused
    for line in open(directory / "norm2/uts46.txt", encoding="utf-8"):
        if m := re.match(r"([0-9A-F]+)(?:\.\.([0-9A-F]+))?\s*>FFFD\b", line):
            refused.update(range(int(m[1], 16), int(m[2] or m[1], 16) + 1))
    ranges = []
    for c in sorted(c for c in refused if db.chars[c]["gc"] not in ("Cn", "Co", "Cs")):
        if not ranges or c != ranges[-1][1] + 1:
            ranges.append([c, c])
        ranges[-1][1] = c
    return f"""namespace utf8::data {{

// First and last of the assigned characters that UTS 46 refuses in the names of hosts
{array("uint32_t", "kRefused", [f"{v:#x}" for r in ranges for v in r])}
}} // namespace utf8::data
"""


def digest(text):
    return hashlib.sha256(text.split("\n", 4)[4].encode()).hexdigest()


def header(name, title, version):
    return HEADER.replace("{title}", title).replace("{version}", version).replace("{guard}", name[:-2].upper())


COPY = """// Two copies of this library in one source file have to be the same one. Each header includes this before its guard
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Made by scripts/make-unicode.py --copy: the number is the SHA-256 of all other headers, its first 64 bits

#if defined(LIB_UNICODE_COPY) && LIB_UNICODE_COPY != {number}
#error "two versions of lib/unicode"
#endif
#define LIB_UNICODE_COPY {number}
"""


def copy_header():
    lib = OUT.parent
    names = sorted(p.relative_to(lib).as_posix() for p in lib.rglob("*.h") if p != lib / "copy.h")
    sums = "".join(f"{hashlib.sha256((lib / n).read_bytes()).hexdigest()} {n}\n" for n in names)
    return COPY.replace("{number}", "0x" + hashlib.sha256(sums.encode()).hexdigest()[:16] + "u")


def files(directory):
    db = Database(directory)
    out = {}
    for name, title, body in (("case.h", "Capital and small letters", case(db)),
                              ("characters.h", "General category and binary properties", characters(db)),
                              ("scripts.h", "Scripts and script extensions", scripts(db)),
                              ("bidi.h", "Directions, mirrored characters and how letters join", bidi(db)),
                              ("graphemes.h", "Where characters as people see them end, and their columns", graphemes(db)),
                              ("hosts.h", "Names of hosts", hosts(db, directory)),
                              ("joined.h", "Arabic letters by how they join", joined(db)),
                              ("normalization.h", "Combining classes, decompositions and compositions", normalization(db)),
                              ("segments.h", "Where words, sentences and lines end", segments(db)),
                              ("sets.h", "Names of properties and what they stand for", sets(db, directory))):
        text = header(name, title, db.version) + body + "\n#endif\n"
        out[name] = text.replace("{digest}", digest(text))
    version = f"namespace utf8 {{\n\ninline constexpr char kUnicodeVersion[] = \"{db.version}\";\n\n}} // namespace utf8\n"
    text = header("version.h", "The version of all data here", db.version).replace('#include "../staged.h"\n\n', "") + version + "\n#endif\n"
    out["version.h"] = text.replace("{digest}", digest(text))
    return out


def rivr_columns(directory):
    db = Database(directory)
    ranges = {0: [], 2: []}
    last = 1
    for c, w in enumerate(columns(db)):
        if w != 1:
            if w != last or (w == 0 and c - ranges[0][-1][0] > 0x7FF):
                ranges[w].append([c, c])
            ranges[w][-1][1] = c
        last = w
    return f"""// rivr - std.uwidth: the characters without a column, and those with two (Unicode {db.version})
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Made by krnl's scripts/make-unicode.py

// first << 11 | (last - first)
pub const []u32 UTF8_ZERO = [
{lines(f"{a << 11 | b - a:#x}" for a, b in ranges[0])}
];

// first, last
pub const []u32 UTF8_WIDE = [
{lines(f"{v:#x}" for r in ranges[2] for v in r)}
];"""


def main(args):
    if args[:1] == ["--rivr"] and len(args) == 2:
        return print(rivr_columns(Path(args[1])))
    copy = OUT.parent / "copy.h"
    if args == ["--copy"]:
        return copy.write_text(copy_header(), encoding="utf-8")
    check = args[:1] == ["--check"]
    args = args[check:]
    if len(args) != 1 and not (check and not args):
        sys.exit(__doc__)
    bad = []
    if check:
        for path in sorted(OUT.glob("*.h")):
            text = path.read_text(encoding="utf-8")
            if f"this line: {digest(text)}\n" not in text:
                bad.append(f"{path}: changed by hand, change scripts/make-unicode.py and run it")
        if not list(OUT.glob("*.h")):
            bad.append(f"{OUT}: no files")
    if args:
        made = files(Path(args[0]))
        for name, text in made.items():
            path = OUT / name
            if not check:
                path.write_text(text, encoding="utf-8")
            elif not path.exists() or path.read_text(encoding="utf-8") != text:
                bad.append(f"{path}: not what {args[0]} gives")
        bad += [f"{p}: not made by the script" for p in OUT.glob("*.h") if p.name not in made]
    if not check:
        copy.write_text(copy_header(), encoding="utf-8")
    elif not copy.exists() or copy.read_text(encoding="utf-8") != copy_header():
        bad.append(f"{copy}: older than the other headers, run scripts/make-unicode.py --copy")
    if bad:
        sys.exit("\n".join(bad))
    print("Unicode data:", "as made" if check else "written")


if __name__ == "__main__":
    main(sys.argv[1:])
