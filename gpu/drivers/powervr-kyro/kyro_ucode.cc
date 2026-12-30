// KYRO II PMX2 firmware: the vendor PCore images linked into video memory, T0/T1 boot, the CCB rings and BG3D render
// packets (René Rebe's kyro_ucode.c of the Linux KYRO driver; images from /nfs/firmware, then /lib/firmware)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/powervr-kyro/kyro_internal.h"

#include "common/klog.h"
#include "drivers/common/firmware.h"

namespace fb::kyro {

namespace {

constexpr uint32_t kHeap0End = 0x00ff0000u, kHeap1Base = 0x00ff0000u, kHeap2Base = 0x00ff8000u, kVramTop = 16u << 20;
constexpr uint32_t kCcbBytes = 0x00011000u, kCtlBytes = 0x00001000u;
constexpr uint32_t kTaStatusBytes = 0xa0u, kVbufferBytes = 0x08u;
constexpr uint32_t kPbRingBlocks = 8u, kPbRingBytes = 0x10u + (kPbRingBlocks + 1u) * 4u, kPbListBytes = kPbRingBlocks * 4u;
constexpr uint32_t kPbBlock0 = 0x880000u;
constexpr uint32_t kRenderPacket = 0x5c0u;
constexpr uint32_t kRegs = 32, kBanks = 2;

using Map = uint8_t[kBanks][kRegs];

void ulog(KyroDev* d, const char* a, uint32_t v = ~0u, const char* b = nullptr) {
    if (!d->ring) return;
    usr::KlogLine l(*d->ring);
    l.s("[kyro] ").s(a);
    if (v != ~0u) l.u(v);
    if (b) l.s(b);
}

bool str_eq(const char* a, const char* b) {
    while (*a && *a == *b) ++a, ++b;
    return *a == *b;
}

struct Section {
    uint32_t index = 0, kind = 0, pool = 0, align = 0, size = 0;
    size_t data_at = 0;
    uint32_t dev = 0;
    size_t stage = 0; // dword offset in Image::stage, staged when dev is set
    bool staged = false;
};

// One parsed PMX2 container (ucode_parse): offsets of its tables
struct Image {
    const uint8_t* data = nullptr;
    size_t size = 0;
    const char* strings = nullptr;
    uint32_t strings_size = 0;
    const char* name = nullptr;
    uint32_t nbanks = 0, nregexp = 0, nsections = 0, nreal = 0, nfixgroups = 0, nimportgroups = 0, nexports = 0, nthreadfix = 0,
             nregimports = 0, napis = 0;
    size_t banks_at = 0, regexp_at = 0, fixgroups_at = 0, importgroups_at = 0, exports_at = 0, threadfix_at = 0, regimports_at = 0,
           apis_at = 0;
    gpu::Vec<Section> sec;
    gpu::Vec<uint32_t> stage;

    bool span(size_t off, size_t bytes) const { return off <= size && bytes <= size - off; }
    bool array(size_t off, uint32_t count, size_t stride, size_t& end) const {
        if (stride && count > (~size_t{0}) / stride) return false;
        if (!span(off, size_t{count} * stride)) return false;
        end = off + size_t{count} * stride;
        return true;
    }
    bool u32(size_t off, uint32_t& v) const {
        if (!span(off, 4)) return false;
        v = uint32_t{data[off]} | uint32_t{data[off + 1]} << 8 | uint32_t{data[off + 2]} << 16 | uint32_t{data[off + 3]} << 24;
        return true;
    }
    uint32_t at(size_t off) const {
        uint32_t v = 0;
        (void)u32(off, v);
        return v;
    }
    bool string(uint32_t off, const char*& s) const {
        if (off >= strings_size) return false;
        for (uint32_t i = off; i < strings_size; ++i)
            if (!strings[i]) return s = strings + off, true;
        return false;
    }
    bool counted(size_t& off, uint32_t limit, size_t stride, uint32_t& count, size_t& table_at) const {
        size_t end;
        if (!u32(off, count) || count > limit) return false;
        table_at = off, off += 4;
        if (!array(off, count, stride, end)) return false;
        off = end;
        return true;
    }
    uint32_t* word(uint32_t section, uint32_t dword) {
        if (section >= nsections || !sec[section].staged || dword >= sec[section].size / 4) return nullptr;
        return &stage[sec[section].stage + dword];
    }
};

bool parse(Image& u, const uint8_t* data, size_t size, const char* expected) {
    u.data = data, u.size = size;
    uint32_t type, flag, count, real = 0;
    size_t off, end;
    if (size < 0x14 || !u.u32(0, type) || type > 2 || !u.u32(8, flag) || flag > 1 || !u.u32(0x10, u.strings_size) ||
        !u.span(0x14, u.strings_size))
        return false;
    u.strings = reinterpret_cast<const char*>(data + 0x14);
    off = 0x14 + size_t{u.strings_size};
    if (!u.u32(off, u.nbanks) || u.nbanks > 16) return false;
    off += 4, u.banks_at = off;
    for (uint32_t i = 0; i < u.nbanks; ++i) {
        uint32_t shared, priv;
        if (!u.u32(off, shared) || !u.u32(off + 4, priv) || shared > kRegs || priv > kRegs - shared || !u.array(off + 8, shared + priv, 4, end))
            return false;
        off = end;
    }
    if (!u.counted(off, 256, 16, u.nregexp, u.regexp_at) || !u.u32(off, u.nsections) || !u.u32(off + 4, u.nreal) || u.nsections > 4096 ||
        u.nreal > u.nsections)
        return false;
    off += 8;
    if (!u.array(off, u.nsections, 20, end) || !u.sec.resize(u.nsections)) return false;
    for (uint32_t i = 0; i < u.nsections; ++i) {
        Section& s = u.sec[i];
        const size_t p = off + size_t{i} * 20;
        s = Section{};
        s.index = u.at(p), s.kind = u.at(p + 4), s.pool = u.at(p + 8), s.align = u.at(p + 12), s.size = u.at(p + 16);
        if (s.index != i || s.kind < 1 || s.kind > 3 || (s.size & 3)) return false;
        real += s.kind != 3;
    }
    if (real != u.nreal) return false;
    off = end;
    for (uint32_t i = 0; i < u.nsections; ++i) {
        Section& s = u.sec[i];
        if (s.kind == 3) continue;
        s.data_at = off;
        if (!u.span(off, s.size)) return false;
        off += s.size;
    }
    uint32_t* const groups[2] = {&u.nfixgroups, &u.nimportgroups};
    size_t* const groups_at[2] = {&u.fixgroups_at, &u.importgroups_at};
    for (uint32_t g = 0; g < 2; ++g) {
        uint32_t* n = groups[g];
        if (!u.u32(off, *n) || *n > 128) return false;
        *groups_at[g] = off, off += 4;
        for (uint32_t i = 0; i < *n; ++i) {
            if (!u.u32(off + 8, count) || count > 2048 || !u.array(off + 12, count, 28, end)) return false;
            off = end;
        }
    }
    if (!u.counted(off, 256, 16, u.nexports, u.exports_at) || !u.counted(off, 2048, 16, u.nthreadfix, u.threadfix_at) ||
        !u.counted(off, 2048, 36, u.nregimports, u.regimports_at) || !u.counted(off, 32, 8, u.napis, u.apis_at) || !u.u32(off, count) ||
        !u.string(count, u.name))
        return false;
    off += 4;
    return off == u.size && str_eq(u.name, expected);
}

uint32_t vram_rd(KyroDev* d, uint32_t off) { return d->base.pixels[off / 4]; }
void vram_wr(KyroDev* d, uint32_t off, uint32_t v) { d->base.pixels[off / 4] = v; }
void vram_zero(KyroDev* d, uint32_t off, uint32_t bytes) {
    for (uint32_t i = 0; i < bytes; i += 4) vram_wr(d, off + i, 0);
}

bool heap_alloc(Ucode& uc, uint32_t heap, uint32_t size, uint32_t align, uint32_t& off) {
    if (heap >= 3) return false;
    if (!align || align == ~0u) align = 64;
    if ((align & (align - 1)) || align > 0x10000) return false;
    const uint32_t at = (uc.heap[heap].next + align - 1) & ~(align - 1);
    if (at < uc.heap[heap].next || at > uc.heap[heap].end || size > uc.heap[heap].end - at) return false;
    uc.heap[heap].next = at + size, off = at;
    return true;
}

bool name_add(Ucode& uc, const char* s, uint32_t& off) {
    size_t n = 0;
    while (s[n]) ++n;
    off = static_cast<uint32_t>(uc.names.size());
    return uc.names.append(s, n + 1);
}

bool table_add(Ucode& uc, gpu::Vec<UcSymbol>& t, const char* module, const char* name, uint32_t value) {
    UcSymbol s{0, 0, value};
    return name_add(uc, module, s.module) && name_add(uc, name, s.name) && t.push(s);
}

bool table_find(const Ucode& uc, const gpu::Vec<UcSymbol>& t, const char* module, const char* name, uint32_t& value) {
    for (const UcSymbol& s : t)
        if (str_eq(&uc.names[s.module], module) && str_eq(&uc.names[s.name], name)) return value = s.value, true;
    return false;
}

bool symbol_add(Ucode& uc, const char* module, const char* name, uint32_t dev) { return table_add(uc, uc.symbols, module, name, dev); }
bool symbol_find(const Ucode& uc, const char* module, const char* name, uint32_t& dev) { return table_find(uc, uc.symbols, module, name, dev); }
bool reg_add(Ucode& uc, const char* module, const char* name, uint32_t index) { return table_add(uc, uc.regs, module, name, index); }
bool reg_find(const Ucode& uc, const char* module, const char* name, uint32_t& index) { return table_find(uc, uc.regs, module, name, index); }

} // namespace

// Register operands of one PCore instruction: their bit positions and banks (kyro_ucode.c operands)
int ucode_operands(uint32_t word, int* shift, int* bank) {
    const int cls = static_cast<int>(word >> 28);
    const int b27 = word >> 27 & 1, b26 = word >> 26 & 1, b25 = word >> 25 & 1, b24 = word >> 24 & 1;
    const int def = b24 ? 2 : 1;
    int n = 0;
    shift[0] = 19, shift[1] = 14, shift[2] = 9, shift[3] = 4;
    bank[0] = bank[1] = bank[2] = bank[3] = def;
    if (cls <= 4) {
        if (!b26 && !b25) n = 3;
        else if (!b26 && b25) n = 1;
        else if (b26 && !b25) n = 3, bank[0] = word >> 5 & 15;
        else {
            n = 2;
            if (word >> 5 & 1) bank[0] = word >> 1 & 15;
        }
    } else if (cls <= 7) {
        if (!b26 && !b25) n = 3;
        else if (!b26 && b25) n = 2;
        else n = b25 ? 2 : 3, bank[0] = word >> 5 & 15;
    } else if (cls == 8) {
        shift[0] = 14, shift[1] = 9;
        if (!b26 && !b25) n = 2;
        else if (!b26 && b25) n = 1, shift[0] = 19;
        else if (b26 && !b25) n = 2;
        else n = 1;
    } else if (cls == 10) {
        if (!b27) {
            const int file = word >> 10 & 15;
            n = 2, bank[0] = file ? file : ((word >> 9 & 1) ? 2 : 1), bank[1] = word >> 5 & 15;
        } else if (b26 && b25) {
            n = 3, bank[0] = word >> 5 & 15, bank[1] = 1, bank[2] = 2;
        }
    } else if (cls == 11 || cls == 12) {
        n = b25 ? 2 : 3, bank[0] = word >> 1 & 15, bank[1] = bank[2] = (word & 1) ? 2 : 1;
    } else if (cls == 13) {
        const int file = (word & 1) ? 2 : 1;
        n = 4, bank[0] = bank[1] = file, bank[2] = bank[3] = 2;
    } else if (cls == 14) {
        const int file = b27 ? 2 : 1;
        shift[0] = 19, shift[1] = 14, bank[0] = file, bank[1] = 2;
        if (!b26 && !b25) n = 2;
        else if (!b26 && b25) n = 1;
        else if (b26 && !b25) n = 2, bank[1] = file;
        else n = 1;
    }
    return n;
}

namespace {

uint32_t patch_regs(uint32_t word, const Map& map) {
    int shift[4], bank[4];
    const int n = ucode_operands(word, shift, bank);
    for (int i = 0; i < n; ++i) {
        const int b = bank[i] - 1;
        if (b < 0 || b >= static_cast<int>(kBanks)) continue;
        const uint32_t index = word >> shift[i] & 0x1f;
        word = (word & ~(0x1fu << shift[i])) | uint32_t{map[b][index]} << shift[i];
    }
    return word;
}

bool bank_alloc(Ucode& uc, uint32_t thread, uint32_t bank, uint32_t shared, uint32_t priv, const uint32_t* flags, uint8_t* map) {
    uint32_t cursor = 0;
    auto take = [&](uint32_t& r) {
        for (r = 0; r < kRegs && uc.used[bank][r]; ++r) {}
        if (r == kRegs) return false;
        uc.used[bank][r] = 1, --uc.free[bank];
        return true;
    };
    if (priv > uc.free[bank] || shared > uc.free[bank] - priv + uc.tcount[thread][bank]) return false;
    for (uint32_t i = 0; i < shared + priv; ++i) {
        uint32_t r;
        if (flags[i] & 0x20000000u) {
            if (!take(r)) return false;
            map[i] = static_cast<uint8_t>(r);
            continue;
        }
        while (cursor < kRegs && !uc.tshared[thread][bank][cursor]) ++cursor;
        if (cursor < kRegs) {
            ++uc.tshared[thread][bank][cursor];
            map[i] = static_cast<uint8_t>(cursor++);
            continue;
        }
        if (!take(r)) return false;
        ++uc.tshared[thread][bank][r], ++uc.tcount[thread][bank];
        map[i] = static_cast<uint8_t>(r);
    }
    return true;
}

bool apply_fixup(Image& u, size_t at, uint32_t value) {
    uint32_t section, dword, mask, right, left, keep, mode;
    if (!u.u32(at, section) || !u.u32(at + 4, dword) || !u.u32(at + 8, mask) || !u.u32(at + 12, right) || !u.u32(at + 16, left) ||
        !u.u32(at + 20, keep) || !u.u32(at + 24, mode) || mode || left > 31)
        return false;
    uint32_t* w = u.word(section, dword);
    if (!w) return false;
    const uint32_t contribution = right > 31 ? 0 : (value >> right) & mask;
    *w = (*w & keep) | contribution << left;
    return true;
}

bool allocate_sections(Ucode& uc, Image& u) {
    size_t words = 0;
    for (const Section& s : u.sec) words += s.kind == 3 ? 0 : s.size / 4;
    if (!u.stage.resize(words)) return false;
    size_t next = 0;
    for (Section& s : u.sec) {
        if (s.kind == 3) continue;
        if ((s.pool & 0xffff0000u) || s.pool < 1 || s.pool > 3) return false;
        uint32_t off;
        if (!heap_alloc(uc, s.pool - 1, s.size, s.align, off)) return false;
        s.dev = uc.fb_phys + off, s.stage = next, s.staged = true;
        for (uint32_t i = 0; i < s.size / 4; ++i) u.stage[next + i] = u.at(s.data_at + size_t{i} * 4);
        next += s.size / 4;
    }
    return true;
}

bool map_banks(Ucode& uc, const Image& u, uint32_t thread, Map& map) {
    size_t at = u.banks_at;
    for (uint32_t b = 0; b < kBanks; ++b)
        for (uint32_t i = 0; i < kRegs; ++i) map[b][i] = static_cast<uint8_t>(i);
    for (uint32_t b = 0; b < u.nbanks; ++b) {
        const uint32_t shared = u.at(at), priv = u.at(at + 4);
        uint32_t flags[kRegs];
        for (uint32_t j = 0; j < shared + priv; ++j) flags[j] = u.at(at + 8 + size_t{j} * 4);
        if (b < kBanks && shared + priv && !bank_alloc(uc, thread, b, shared, priv, flags, map[b])) return false;
        at += 8 + size_t{shared + priv} * 4;
    }
    return true;
}

bool relocate(Ucode& uc, Image& u, uint32_t thread, const Map& map) {
    size_t at = u.fixgroups_at + 4;
    for (uint32_t g = 0; g < u.nfixgroups; ++g) {
        const uint32_t section = u.at(at), dword = u.at(at + 4), count = u.at(at + 8);
        at += 12;
        if (section >= u.nsections || !u.sec[section].staged || dword > (~0u - u.sec[section].dev) / 4) return false;
        const uint32_t value = u.sec[section].dev + dword * 4;
        for (uint32_t j = 0; j < count; ++j, at += 28)
            if (!apply_fixup(u, at, value)) return false;
    }
    at = u.importgroups_at + 4;
    for (uint32_t g = 0; g < u.nimportgroups; ++g) {
        const char *module, *name;
        uint32_t value;
        const uint32_t count = u.at(at + 8);
        if (!u.string(u.at(at), module) || !u.string(u.at(at + 4), name) || !symbol_find(uc, module, name, value)) return false;
        at += 12;
        for (uint32_t j = 0; j < count; ++j, at += 28)
            if (!apply_fixup(u, at, value)) return false;
    }
    at = u.threadfix_at + 4;
    for (uint32_t i = 0; i < u.nthreadfix; ++i, at += 16) {
        const uint32_t keep = u.at(at + 8), shift = u.at(at + 12);
        uint32_t* w = u.word(u.at(at), u.at(at + 4));
        if (shift > 31 || !w) return false;
        *w = (*w & keep) | thread << shift;
    }
    for (Section& s : u.sec)
        if (s.staged && s.kind == 1)
            for (uint32_t j = 0; j < s.size / 4; ++j) u.stage[s.stage + j] = patch_regs(u.stage[s.stage + j], map);
    at = u.regimports_at + 4;
    for (uint32_t i = 0; i < u.nregimports; ++i, at += 36) {
        const char *module, *name;
        uint32_t index;
        const uint32_t keep = u.at(at + 16), mask1 = u.at(at + 20), shift1 = u.at(at + 24), mask2 = u.at(at + 28), shift2 = u.at(at + 32);
        uint32_t* w = u.word(u.at(at + 8), u.at(at + 12));
        if (!u.string(u.at(at), module) || !u.string(u.at(at + 4), name) || !reg_find(uc, module, name, index) || shift1 > 31 || shift2 > 31 || !w)
            return false;
        *w = (*w & keep) | (index & mask1) << shift1 | (index & mask2) << shift2;
    }
    return true;
}

bool publish(Ucode& uc, Image& u, const Map& map, uint32_t& entry) {
    size_t at = u.regexp_at + 4;
    for (uint32_t i = 0; i < u.nregexp; ++i, at += 16) {
        const char* name;
        const uint32_t bank = u.at(at + 8);
        uint32_t index = u.at(at + 12);
        if (!u.string(u.at(at), name) || index >= kRegs) return false;
        if (bank >= 1 && bank <= kBanks) index = map[bank - 1][index];
        if (!reg_add(uc, u.name, name, index)) return false;
    }
    at = u.exports_at + 4;
    for (uint32_t i = 0; i < u.nexports; ++i, at += 16) {
        const char* name;
        const uint32_t section = u.at(at + 4), dword = u.at(at + 8);
        if (!u.string(u.at(at), name) || !u.word(section, dword)) return false;
        const uint32_t dev = u.sec[section].dev + dword * 4;
        if (!symbol_add(uc, u.name, name, dev)) return false;
        if (str_eq(name, "T0BootCode.Init") || str_eq(name, "T1BootCode.Init")) entry = dev;
    }
    uint32_t* api = str_eq(u.name, "pmx2rt3d") ? uc.rt3d_api
                  : str_eq(u.name, "pmx2bg3d") ? uc.bg3d_api
                  : str_eq(u.name, "pmx22dpc") ? uc.d2_api : nullptr;
    const uint32_t napi = api == uc.rt3d_api ? 4u : api == uc.bg3d_api ? 20u : 15u;
    if (!api) return true;
    if (u.napis != napi) return false;
    at = u.apis_at + 4;
    for (uint32_t i = 0; i < u.napis; ++i, at += 8) {
        const uint32_t section = u.at(at), dword = u.at(at + 4);
        if (!u.word(section, dword)) return false;
        api[i] = u.sec[section].dev + dword * 4;
    }
    return true;
}

bool dev_to_offset(const Ucode& uc, uint32_t dev, uint32_t bytes, uint32_t& off) {
    if (dev < uc.fb_phys) return false;
    const uint32_t at = dev - uc.fb_phys;
    if (at >= kVramTop || bytes > kVramTop - at) return false;
    off = at;
    return true;
}

bool load_one(KyroDev* d, const UcFile& f, const char* expected, uint32_t thread, uint32_t& entry) {
    Ucode& uc = d->uc;
    Image u;
    Map map;
    if (!f.data || !parse(u, f.data, f.size, expected)) return ulog(d, "PMX2 malformed or unexpected container ", ~0u, expected), false;
    if (!allocate_sections(uc, u) || !map_banks(uc, u, thread, map) || !relocate(uc, u, thread, map) || !publish(uc, u, map, entry))
        return ulog(d, "PMX2 linking failed: ", ~0u, expected), false;
    for (const Section& s : u.sec) {
        uint32_t off;
        if (!s.staged) continue;
        if (!dev_to_offset(uc, s.dev, s.size, off) || off < kUcodeBase) return ulog(d, "PMX2 section outside the firmware heaps: ", ~0u, expected), false;
        for (uint32_t i = 0; i < s.size / 4; ++i) vram_wr(d, off + i * 4, u.stage[s.stage + i]);
    }
    (void)vram_rd(d, kUcodeBase); // posted writes out before another module imports these sections
    return true;
}


bool write_dev(KyroDev* d, uint32_t dev, uint32_t value) {
    uint32_t off;
    if (!dev_to_offset(d->uc, dev, 4, off)) return false;
    vram_wr(d, off, value);
    return true;
}

// A bounded poll of a word in video memory for one of the bits of mask
bool poll_vram(KyroDev* d, uint32_t off, uint32_t mask, uint32_t timeout_us, uint32_t& value) {
    const uint64_t t0 = now_us(d->ring);
    for (uint32_t spins = 0;; ++spins) {
        value = vram_rd(d, off);
        if (value & mask) return true;
        if (now_us(d->ring) - t0 >= timeout_us || spins >= timeout_us) return false;
        delay_us(d->ring, 1);
    }
}

bool setup_comif_one(KyroDev* d, const char* module, const char* name, uint32_t thread, uint32_t slot) {
    Ucode& uc = d->uc;
    uint32_t dev, off;
    if (!symbol_find(uc, module, name, dev) || !dev_to_offset(uc, dev, 32, off)) return false;
    static constexpr uint32_t kZero[] = {0x00, 0x04, 0x0c, 0x10, 0x18, 0x1c};
    for (uint32_t o : kZero) vram_wr(d, off + o, 0);
    vram_wr(d, off + 0x08, uc.reg_phys + (thread ? kDoorbell1 : kDoorbell0));
    uc.comif[slot] = dev;
    return true;
}

bool comif_call(KyroDev* d, uint32_t thread, uint32_t entry, uint32_t arg) {
    uint32_t off, status;
    if (thread > 1 || !entry || !dev_to_offset(d->uc, d->uc.comif[thread], 0x24, off)) return false;
    vram_wr(d, off + 0x04, 0);
    vram_wr(d, off + 0x20, arg);
    vram_wr(d, off + 0x00, entry);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    (void)vram_rd(d, off);
    wr(d, thread ? kDoorbell1 : kDoorbell0, 0x8001);
    return poll_vram(d, off + 0x04, 1, 250000, status);
}

bool setup_ccb(KyroDev* d) {
    static constexpr const char* module[2] = {"T0BOOT", "T1BOOT"};
    Ucode& uc = d->uc;
    for (uint32_t t = 0; t < 2; ++t) {
        uint32_t ring_off, ctl_off, base, read_off;
        if (!heap_alloc(uc, 0, kCcbBytes, 0x1000, ring_off) || !heap_alloc(uc, 0, kCtlBytes, 0x1000, ctl_off)) return false;
        uc.ring_dev[t] = uc.fb_phys + ring_off, uc.ctl_dev[t] = uc.fb_phys + ctl_off, uc.ring_write[t] = 0;
        vram_zero(d, ring_off, kCcbBytes), vram_zero(d, ctl_off, kCtlBytes);
        if (!symbol_find(uc, module[t], "DataSection.dwBase", base) || !symbol_find(uc, module[t], "DataSection.dwHostReadOff", read_off) ||
            !write_dev(d, base, uc.ring_dev[t]) || !write_dev(d, read_off, uc.ctl_dev[t]))
            return false;
    }
    return true;
}

// pvrs33dpb.o:SetupPBBlocks: an n + 1 circular index space with n block addresses; the status entry's +0x40/+0x44 are
// the block list address and count of RT3D's allocator
bool setup_ta_state(KyroDev* d) {
    Ucode& uc = d->uc;
    uint32_t status_off, vbuffer_off, ring_off, list_off;
    if (!heap_alloc(uc, 0, kTaStatusBytes, 64, status_off) || !heap_alloc(uc, 0, kVbufferBytes, 8, vbuffer_off) ||
        !heap_alloc(uc, 0, kPbRingBytes, 16, ring_off) || !heap_alloc(uc, 0, kPbListBytes, 8, list_off))
        return false;
    uc.ta_status_dev = uc.fb_phys + status_off, uc.vbuffer_dev = uc.fb_phys + vbuffer_off;
    uc.pb_ring_dev = uc.fb_phys + ring_off, uc.pb_list_dev = uc.fb_phys + list_off;
    vram_zero(d, status_off, kTaStatusBytes), vram_zero(d, vbuffer_off, kVbufferBytes);
    vram_zero(d, ring_off, kPbRingBytes), vram_zero(d, list_off, kPbListBytes);
    vram_wr(d, ring_off + 0x00, kPbRingBlocks + 1);
    vram_wr(d, ring_off + 0x04, 0);
    vram_wr(d, ring_off + 0x08, kPbRingBlocks);
    for (uint32_t i = 0; i < kPbRingBlocks; ++i) vram_wr(d, ring_off + 0x10 + i * 4, kPbBlock0 + i * 0x20000u);
    vram_wr(d, status_off + 0x10, 0x80000000u);
    vram_wr(d, status_off + 0x40, uc.pb_list_dev);
    vram_wr(d, status_off + 0x44, 0);
    (void)vram_rd(d, vbuffer_off + 0x04);
    return true;
}

// The event handler table of T1Boot spliced before the boot: 0x001 and 0x400 to RT3D, 0x800 to the CCB kicker
bool setup_events(KyroDev* d) {
    Ucode& uc = d->uc;
    struct {
        uint32_t mask, handler;
    } ev[3] = {{0x001, uc.rt3d_api[2]}, {0x400, uc.rt3d_api[1]}, {0x800, 0}};
    uint32_t handler, a_off, b_off;
    if (!symbol_find(uc, "T1BOOT", "T1BootCode.EventHandler", handler) || !symbol_find(uc, "T1BOOT", "T1BootCode.ProcessKicker", ev[2].handler) ||
        !ev[0].handler || !ev[1].handler || !ev[2].handler || !dev_to_offset(uc, handler + 4, 4, a_off) || !dev_to_offset(uc, handler + 16, 4, b_off))
        return false;
    const uint32_t ta = vram_rd(d, a_off) & 0xfff80007u, tb = vram_rd(d, b_off) & 0xfff80005u;
    for (uint32_t i = 0; i < 3; ++i) {
        const uint32_t target = handler + i * 16, branch = 0xf0000004u | (((ev[i].handler - target - 12) * 8) & 0x7ffe0u);
        if (!write_dev(d, target + 4, ta | ev[i].mask << 3) || !write_dev(d, target + 8, branch) || !write_dev(d, target + 16, tb | 0x80)) return false;
    }
    const uint32_t target = handler + 3 * 16, back = 0xf0000000u | ((0u - 3u * 16u * 8u - 0x40u) & 0x7ffe0u);
    return write_dev(d, target + 4, back) && write_dev(d, target + 8, ta) &&
           write_dev(d, target + 16, tb | ((0x10u - 3u * 16u) & 0xffffu) << 3 | 2);
}

bool boot(KyroDev* d) {
    Ucode& uc = d->uc;
    uint32_t st0_dev, st1_dev, st0, st1, value;
    if (!uc.t0_entry || !symbol_find(uc, "T0BOOT", "DataSection.dwStatus", st0_dev) || !symbol_find(uc, "T1BOOT", "DataSection.dwStatus", st1_dev) ||
        !dev_to_offset(uc, st0_dev, 4, st0) || !dev_to_offset(uc, st1_dev, 4, st1))
        return false;
    vram_wr(d, st0, 0), vram_wr(d, st1, 0);
    (void)vram_rd(d, st1);
    wr(d, kIntMask, 0xffff);
    wr(d, kSoftReset, 0xfffffb82u);
    wr(d, kCore1Translation, uc.fb_phys & 0xfc000000u);
    wr(d, kThread0Entry, uc.t0_entry - 4);
    delay_us(d->ring, 1000);
    wr(d, kSoftReset, 0x00007fffu);
    wr(d, kThread0, 1);
    if (!poll_vram(d, st0, 1, 250000, value)) return ulog(d, "PMX2 T0 boot timeout, status ", value), false;
    if (!poll_vram(d, st1, 1, 250000, value)) return ulog(d, "PMX2 T1 boot timeout, status ", value), false;
    wr(d, kAlutWindow, 0);
    return true;
}

uint32_t ccb_read_stable(KyroDev* d, uint32_t ctl_off) {
    uint32_t first = vram_rd(d, ctl_off) & 0xffff;
    for (uint32_t tries = 0; tries < 16; ++tries) {
        const uint32_t second = vram_rd(d, ctl_off) & 0xffff;
        if (second == first) return second;
        first = second;
    }
    return first;
}

// One complete packet into the ring of a thread, its doorbell rung; wait: until the firmware's read cursor passed it
bool ccb_submit(KyroDev* d, uint32_t ring, const uint32_t* packet, uint32_t length, bool wait) {
    Ucode& uc = d->uc;
    uint32_t ring_off, ctl_off;
    if (ring > 1 || !packet || length < 8 || length > 0x1000 || (length & 3) || packet[0] != length ||
        !dev_to_offset(uc, uc.ring_dev[ring], kCcbBytes, ring_off) || !dev_to_offset(uc, uc.ctl_dev[ring], 4, ctl_off))
        return false;
    const uint32_t limit = 5000;
    uint32_t before = ccb_read_stable(d, ctl_off), free = (before - uc.ring_write[ring] + 0xffff) & 0xffff;
    for (uint32_t t = 0; free <= length && t < limit; ++t) { // an earlier packet has not retired yet
        delay_us(d->ring, 100);
        before = ccb_read_stable(d, ctl_off), free = (before - uc.ring_write[ring] + 0xffff) & 0xffff;
    }
    if (free <= length) return ulog(d, "PMX2 CCB full, ring ", ring), false;
    const uint32_t start = uc.ring_write[ring], next = (start + length) & 0xffff;
    for (uint32_t i = 0; i < length / 4; ++i) vram_wr(d, ring_off + start + i * 4, packet[i]);
    uc.ring_write[ring] = next;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    (void)vram_rd(d, ring_off + start + length - 4);
    wr(d, ring ? kDoorbell1 : kDoorbell0, 1);
    if (!wait) return true;
    for (uint32_t t = 0; t < limit; ++t) {
        if (ccb_read_stable(d, ctl_off) == next) return true;
        delay_us(d->ring, 100);
    }
    return ulog(d, "PMX2 CCB timeout, ring ", ring), false;
}

bool dump_t1_event_mask(KyroDev* d, uint32_t& mask) {
    uint32_t packet[0x40 / 4] = {}, entry, data, off;
    if (!symbol_find(d->uc, "T0BOOT", "T0BootCode.DumpTh1EventMsk", entry) || !symbol_find(d->uc, "T0BOOT", "T0DumpRegData", data) ||
        !dev_to_offset(d->uc, data, 0x2c, off))
        return false;
    packet[0] = sizeof(packet), packet[1] = entry;
    vram_wr(d, off + 0x28, 0);
    if (!ccb_submit(d, 0, packet, sizeof(packet), true)) return false;
    mask = vram_rd(d, off + 0x28);
    return true;
}

// The PCore threads stop, TA and ISP quiesce
void halt(KyroDev* d) {
    wr(d, kThread0, 0);
    wr(d, kThread1, 0);
    wr(d, kIntMask, 0xffff);
    wr(d, kSoftReset, rd(d, kSoftReset) & ~(kRst3d | kRstTa));
    (void)rd(d, kIntMask);
}

} // namespace

// kyro_ucode_init: four images linked in order (plus optional VSYNC + pmx22dpc for 2D CCB blitter),
// the TA state, COMIF and CCB set up, the events spliced, both threads booted, then the initial event mask set.
bool ucode_start_with_2d(KyroDev* d, const UcFile* files, const UcFile* vsync, const UcFile* d2, const char*& why) {
    static constexpr struct {
        const char* name;
        uint32_t thread;
    } kImages[kUcFiles] = {{"T1BOOT", 1}, {"T0BOOT", 0}, {"pmx2rt3d", 1}, {"pmx2bg3d", 0}};
    render_wait(d);
    ucode_stop(d);
    Ucode& uc = d->uc;
    const uint32_t fb_phys = uc.fb_phys, reg_phys = uc.reg_phys;
    uc.symbols.clear(), uc.regs.clear(), uc.names.clear();
    uc = Ucode{};
    uc.fb_phys = fb_phys, uc.reg_phys = reg_phys;
    why = "firmware needs 32-bit BAR addresses";
    if (!fb_phys || fb_phys > ~0u - kVramTop || !reg_phys || reg_phys > ~0u - kDoorbell1) return false;
    uc.heap[0] = {kUcodeBase, kHeap0End}, uc.heap[1] = {kHeap1Base, kHeap2Base}, uc.heap[2] = {kHeap2Base, kVramTop};
    uc.used[0][0] = 1, uc.free[0] = kRegs - 1, uc.free[1] = kRegs;
    uint32_t unused = 0, mask = 0;
    bool ok = true;
    bool want_2d = vsync && vsync->data && d2 && d2->data;
    why = "firmware image";
    for (uint32_t i = 0; ok && i < kUcFiles; ++i) ok = load_one(d, files[i], kImages[i].name, kImages[i].thread, i == 1 ? uc.t0_entry : unused);
    if (ok && want_2d) {
        why = "2D firmware image";
        ok = load_one(d, *vsync, "VSYNC", 1, unused) && load_one(d, *d2, "pmx22dpc", 0, unused);
        uint32_t fence_off = 0;
        if (ok && (!uc.d2_api[0] || !uc.d2_api[1] || !heap_alloc(uc, 0, 16u, 16u, fence_off))) ok = false;
        if (ok) {
            uc.d2_fence_dev = uc.fb_phys + fence_off;
            vram_zero(d, fence_off, 16u);
        }
    }
    if (ok) why = "firmware set-up", ok = setup_ta_state(d) && setup_comif_one(d, "T0BOOT", "DataSection.AsyncCOMIF", 0, 0) &&
                                           setup_comif_one(d, "T1BOOT", "DataSection.AsyncCOMIF", 1, 1) &&
                                           setup_comif_one(d, "T0BOOT", "DataSection.IsrCOMIF", 0, 2) && setup_ccb(d) && setup_events(d);
    if (ok) why = "firmware boot", ok = boot(d);
    uint32_t entry;
    if (ok) why = "firmware event mask", ok = symbol_find(uc, "T1BOOT", "T1BootCode.SetEventMask", entry) && comif_call(d, 1, entry, ~0x800u) &&
                                               dump_t1_event_mask(d, mask);
    if (ok && !uc.bg3d_api[0]) why = "firmware without a BG3D render entry", ok = false;
    if (!ok) {
        halt(d);
        vram_zero(d, kUcodeBase, kVramTop - kUcodeBase);
        uc.symbols.clear(), uc.regs.clear(), uc.names.clear();
        d->base.hw_2d_accel = false;
        return false;
    }
    uc.event_mask = mask, uc.on = true, uc.d2_on = want_2d;
    d->base.hw_2d_accel = uc.d2_on;
    ulog(d, "PMX2 firmware running, T1 event mask ", mask);
    return true;
}

bool ucode_start(KyroDev* d, const UcFile* files, const char*& why) {
    return ucode_start_with_2d(d, files, nullptr, nullptr, why);
}

// The four images from the firmware directories (plus optional VSYNC + 2D firmware if present)
bool ucode_load(KyroDev* d, const char*& why) {
    static constexpr const char* kNames[kUcFiles] = {"powervr/kyro/pbPMX2_T1Boot.bin", "powervr/kyro/pbPMX2_T0Boot.bin",
                                                       "powervr/kyro/pbPMX2RT3DCode.bin", "powervr/kyro/pbPMX2BG3DCode.bin"};
    why = "no ring";
    if (!d->ring) return false;
    fw::Reader rd(*d->ring);
    UcFile f[kUcFiles] = {};
    uint8_t* buf[kUcFiles] = {};
    bool ok = true;
    for (uint32_t i = 0; ok && i < kUcFiles; ++i)
        if (!(ok = rd.load(kNames[i], &buf[i], &f[i].size, 0x14, 4u << 20))) ulog(d, "PMX2 image not found: ", ~0u, kNames[i]), why = "firmware image missing";
        else f[i].data = buf[i];
    UcFile vsync_f{}, d2_f{};
    uint8_t *vsync_buf = nullptr, *d2_buf = nullptr;
    bool have_2d = false;
    if (ok && rd.load("powervr/kyro/pbVSyncCode.bin", &vsync_buf, &vsync_f.size, 0x14, 4u << 20) &&
        rd.load("powervr/kyro/pbPMX22DCode.bin", &d2_buf, &d2_f.size, 0x14, 4u << 20)) {
        vsync_f.data = vsync_buf, d2_f.data = d2_buf, have_2d = true;
    }
    if (ok) ok = ucode_start_with_2d(d, f, have_2d ? &vsync_f : nullptr, have_2d ? &d2_f : nullptr, why);
    for (uint8_t* b : buf)
        if (b) usr::free(b);
    if (vsync_buf) usr::free(vsync_buf);
    if (d2_buf) usr::free(d2_buf);
    return ok;
}

void ucode_stop(KyroDev* d) {
    Ucode& uc = d->uc;
    if (!uc.on) return;
    render_wait(d);
    halt(d);
    vram_zero(d, kUcodeBase, kVramTop - kUcodeBase);
    uc.on = false;
    uc.d2_on = false;
    d->base.hw_2d_accel = false;
}

// kyro_ucode_render_write: with the firmware, the render registers, fog LUT and texture mapping go into the next render
// packet; BG3D resets the ISP itself, so host writes of the reset register are left out
bool ucode_capture(KyroDev* d, uint32_t reg, uint32_t value) {
    Ucode& uc = d->uc;
    if (!uc.on || (reg & 3)) return false;
    if (reg >= 0x608 && reg <= 0x67c) return uc.render_regs[(reg - 0x608) / 4] = value, true;
    if (reg >= 0x400 && reg < 0x600) return uc.fog_table[(reg - 0x400) / 4] = value, true;
    switch (reg) {
    case kTexRemap: return uc.render_mapping[0] = value, true;
    case kTexWindow: return uc.render_mapping[1] = value, true;
    case 0xc08: return uc.render_mapping[2] = value, true;
    case 0xc30: return uc.render_mapping[3] = value, true;
    case kSoftReset: return true;
    default: return false;
    }
}

// kyro_ucode_render_submit: flag 0x40 loads the register pairs; the status slot holds no TA allocation, and the
// firmware sets bit 1 of +0x10 when the scene is done, 0xf0 on an error
bool ucode_render_submit(KyroDev* d) {
    Ucode& uc = d->uc;
    uint32_t off;
    if (!uc.on || !dev_to_offset(uc, uc.ta_status_dev, kTaStatusBytes, off)) return false;
    uint32_t packet[kRenderPacket / 4] = {};
    packet[0] = kRenderPacket, packet[1] = uc.bg3d_api[0], packet[2] = 0x40;
    packet[0x20 / 4] = uc.pb_ring_dev, packet[0x24 / 4] = uc.ta_status_dev, packet[0x2c / 4] = 162;
    uint32_t* pair = packet + 0x60 / 4;
    for (uint32_t reg = 0x400; reg < 0x600; reg += 4) *pair++ = reg, *pair++ = uc.fog_table[(reg - 0x400) / 4];
    const uint32_t map_regs[4] = {kTexRemap, kTexWindow, 0xc08, 0xc30};
    for (uint32_t i = 0; i < 4; ++i) *pair++ = map_regs[i], *pair++ = uc.render_mapping[i];
    for (uint32_t reg = 0x608; reg <= 0x67c; reg += 4) *pair++ = reg, *pair++ = uc.render_regs[(reg - 0x608) / 4];
    vram_zero(d, off, kTaStatusBytes);
    vram_wr(d, off + 0x10, 1);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (ccb_submit(d, 0, packet, kRenderPacket, false)) return true;
    ulog(d, "BG3D render submission failed");
    return false;
}

// kyro_ucode_render_wait: the status word, first polled, then within a second
bool ucode_render_wait(KyroDev* d) {
    Ucode& uc = d->uc;
    uint32_t off, status = 0;
    if (!dev_to_offset(uc, uc.ta_status_dev, kTaStatusBytes, off)) return false;
    if (!poll_vram(d, off + 0x10, 0xf2, 1000000, status) || (status & 0xf0)) {
        ulog(d, "BG3D render failed, status ", status);
        return false;
    }
    return true;
}

namespace {

uint32_t d2_format_word(uint32_t bytes) {
    switch (bytes) {
    case 1u: return k2dFmtPal8;
    case 2u: return k2dFmtRgb565;
    case 3u: return k2dFmtRgb888;
    case 4u: return k2dFmtArgb8888;
    default: return 0u;
    }
}

bool d2_area_ok(const KyroDev* d, const Area& a, uint32_t w, uint32_t h, uint32_t bytes, uint32_t& stride_px) {
    if (!bytes || !a.pitch || (a.pitch % bytes) != 0u) return false;
    stride_px = a.pitch / bytes;
    if (!stride_px || stride_px > 0xffffu || a.x > 0xffffu || a.y > 0xffffu || w > 0xffffu || h > 0xffffu) return false;
    if (a.x > stride_px || w > stride_px - a.x) return false;
    if (a.off >= d->vram || a.off > ~0u - d->uc.fb_phys) return false;
    const uint64_t end = a.off + uint64_t{a.y + h - 1u} * a.pitch + uint64_t{a.x + w} * bytes;
    return end <= d->vram;
}

bool d2_wait_fence(KyroDev* d, uint32_t fence_off, uint32_t want) {
    const uint64_t t0 = now_us(d->ring);
    for (uint32_t spins = 0;; ++spins) {
        if (vram_rd(d, fence_off) == want) return true;
        if (now_us(d->ring) - t0 >= 250000u || spins >= 250000u) return false;
        delay_us(d->ring, 1);
    }
}

bool d2_sync_3d(KyroDev* d) {
    if (!d->scene.empty() || d->scene.clear || d->running) return render_scene(d, true);
    return true;
}

bool areas_overlap(const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    const uint64_t d0 = dst.off + uint64_t{dst.y} * dst.pitch + uint64_t{dst.x} * bytes;
    const uint64_t d1 = dst.off + uint64_t{dst.y + h - 1u} * dst.pitch + uint64_t{dst.x + w} * bytes;
    const uint64_t s0 = src.off + uint64_t{src.y} * src.pitch + uint64_t{src.x} * bytes;
    const uint64_t s1 = src.off + uint64_t{src.y + h - 1u} * src.pitch + uint64_t{src.x + w} * bytes;
    if (!(d0 < s1 && s0 < d1)) return false;
    if (dst.off == src.off && dst.pitch == src.pitch)
        return dst.x < src.x + w && src.x < dst.x + w && dst.y < src.y + h && src.y < dst.y + h;
    return true;
}

} // namespace

// Hardware solid fill via PMX2 2D firmware (pbPMX22DCode api[0], 0x40-byte CCB packet on ring 0; §20.13.33).
bool kyro_hw_fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    KyroDev* d = dev_of(self);
    Ucode& uc = d->uc;
    if (!uc.on || !uc.d2_on || d->dead || !uc.d2_api[0] || !uc.d2_fence_dev) return false;
    if (!w || !h) return true;
    const uint32_t fmt = d2_format_word(bytes);
    uint32_t stride_px = 0, fence_off = 0;
    if (!fmt || !d2_area_ok(d, dst, w, h, bytes, stride_px) || !dev_to_offset(uc, uc.d2_fence_dev, 4u, fence_off)) return false;
    if (!d2_sync_3d(d)) return false;
    const uint32_t seq = ++uc.d2_fence_seq ? uc.d2_fence_seq : ++uc.d2_fence_seq;
    vram_wr(d, fence_off, 0u);
    uint32_t pkt[k2dFillPacket / 4u] = {};
    pkt[0x00u / 4u] = k2dFillPacket;
    pkt[0x04u / 4u] = uc.d2_api[0];
    pkt[0x08u / 4u] = fmt;
    pkt[0x0cu / 4u] = pixel;
    pkt[0x10u / 4u] = uc.fb_phys + static_cast<uint32_t>(dst.off);
    pkt[0x14u / 4u] = stride_px;
    pkt[0x18u / 4u] = (w << 16) | dst.x;
    pkt[0x1cu / 4u] = (dst.y << 16) | h;
    pkt[0x28u / 4u] = seq;
    pkt[0x2cu / 4u] = uc.d2_fence_dev;
    if (!ccb_submit(d, 0, pkt, k2dFillPacket, true) || !d2_wait_fence(d, fence_off, seq)) {
        ulog(d, "PMX2 2D fill timeout");
        return false;
    }
    ++uc.d2_fills;
    return true;
}

// Hardware screen-to-screen blit via PMX2 2D firmware (pbPMX22DCode api[1], 0x80-byte CCB packet on ring 0; §17.8, §36.2).
// Refuses overlapping copies (PMX2SimpleFormatBlit ignores copy direction; §17.2) so gpu-srv uses memmove safely.
bool kyro_hw_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    KyroDev* d = dev_of(self);
    Ucode& uc = d->uc;
    if (!uc.on || !uc.d2_on || d->dead || !uc.d2_api[1] || !uc.d2_fence_dev) return false;
    if (!w || !h) return true;
    const uint32_t fmt = d2_format_word(bytes);
    uint32_t dst_stride_px = 0, src_stride_px = 0, fence_off = 0;
    if (!fmt || !d2_area_ok(d, dst, w, h, bytes, dst_stride_px) || !d2_area_ok(d, src, w, h, bytes, src_stride_px) ||
        !dev_to_offset(uc, uc.d2_fence_dev, 4u, fence_off))
        return false;
    if (areas_overlap(dst, src, w, h, bytes)) return false;
    if (!d2_sync_3d(d)) return false;
    const uint32_t seq = ++uc.d2_fence_seq ? uc.d2_fence_seq : ++uc.d2_fence_seq;
    vram_wr(d, fence_off, 0u);
    uint32_t pkt[k2dBlitPacket / 4u] = {};
    pkt[0x00u / 4u] = k2dBlitPacket;
    pkt[0x04u / 4u] = uc.d2_api[1];
    pkt[0x08u / 4u] = uc.fb_phys + static_cast<uint32_t>(src.off);
    pkt[0x0cu / 4u] = uc.fb_phys + static_cast<uint32_t>(dst.off);
    pkt[0x10u / 4u] = (src.x << 16) | h;
    pkt[0x14u / 4u] = (dst.y << 16) | src.y;
    pkt[0x18u / 4u] = (w << 16) | dst.x;
    pkt[0x1cu / 4u] = (src_stride_px << 16) | dst_stride_px;
    pkt[0x30u / 4u] = seq;
    pkt[0x34u / 4u] = uc.d2_fence_dev;
    pkt[0x38u / 4u] = seq;
    pkt[0x3cu / 4u] = uc.d2_fence_dev;
    pkt[0x40u / 4u] = fmt;
    if (!ccb_submit(d, 0, pkt, k2dBlitPacket, true) || !d2_wait_fence(d, fence_off, seq)) {
        ulog(d, "PMX2 2D blit timeout");
        return false;
    }
    ++uc.d2_blits;
    return true;
}

bool kyro_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    const uint32_t bytes = (self->bpp + 7u) / 8u;
    return kyro_hw_fill_area(self, Area{dst_vram_off, pitch_px * bytes, x, y}, w, h, bytes, rgb);
}

bool kyro_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    const uint32_t bytes = (self->bpp + 7u) / 8u;
    return kyro_hw_copy_area(self, Area{dst_vram_off, pitch_px * bytes, dx, dy},
                             Area{src_vram_off, pitch_px * bytes, sx, sy}, w, h, bytes);
}

} // namespace fb::kyro
