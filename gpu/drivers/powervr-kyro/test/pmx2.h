// Synthetic PMX2 firmware containers for the host test, in the layout kyro_ucode.c parses: banks, register exports,
// sections, fixups, imports, exports, thread and register fixups, API tables; four images for pcore.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/powervr-kyro/test/pcore.h"

#include <cstdint>
#include <string>
#include <vector>

namespace pmx2 {

struct Fixup {
    uint32_t section, dword, mask, right, left, keep;
};
struct Group {
    std::string module, name; // imports only
    uint32_t section = 0, dword = 0;
    std::vector<Fixup> fix;
};
struct Section {
    uint32_t kind = 1, pool = 1, align = 64;
    std::vector<uint32_t> words; // kind 3: the size only
    uint32_t bss = 0;
};
struct Bank {
    uint32_t shared = 0, priv = 0; // the private ones first
};
struct RegExport {
    std::string name;
    uint32_t bank, index;
};
struct Export {
    std::string name;
    uint32_t section, dword;
};
struct ThreadFix {
    uint32_t section, dword, keep, shift;
};
struct RegImport {
    std::string module, name;
    uint32_t section, dword, keep, mask1, shift1, mask2, shift2;
};

struct Image {
    std::string name;
    std::vector<Bank> banks;
    std::vector<RegExport> regexp;
    std::vector<Section> sec;
    std::vector<Group> fixgroups, imports;
    std::vector<Export> exports;
    std::vector<ThreadFix> threadfix;
    std::vector<RegImport> regimports;
    std::vector<std::pair<uint32_t, uint32_t>> apis;

    std::vector<uint8_t> bytes() const {
        std::string strings(1, '\0');
        auto str = [&](const std::string& s) {
            const size_t at = strings.find(s + '\0');
            if (at != std::string::npos && at) return static_cast<uint32_t>(at);
            const uint32_t off = static_cast<uint32_t>(strings.size());
            strings += s, strings += '\0';
            return off;
        };
        std::vector<uint32_t> body;
        auto put = [&](uint32_t v) { body.push_back(v); };
        put(static_cast<uint32_t>(banks.size()));
        for (const Bank& b : banks) {
            put(b.shared), put(b.priv);
            for (uint32_t i = 0; i < b.priv; ++i) put(0x20000000u);
            for (uint32_t i = 0; i < b.shared; ++i) put(0);
        }
        put(static_cast<uint32_t>(regexp.size()));
        for (const RegExport& r : regexp) put(str(r.name)), put(0), put(r.bank), put(r.index);
        uint32_t real = 0;
        for (const Section& s : sec) real += s.kind != 3;
        put(static_cast<uint32_t>(sec.size())), put(real);
        for (size_t i = 0; i < sec.size(); ++i)
            put(static_cast<uint32_t>(i)), put(sec[i].kind), put(sec[i].pool), put(sec[i].align),
                put(sec[i].kind == 3 ? sec[i].bss : static_cast<uint32_t>(sec[i].words.size() * 4));
        for (const Section& s : sec)
            if (s.kind != 3)
                for (uint32_t w : s.words) put(w);
        auto groups = [&](const std::vector<Group>& g, bool import) {
            put(static_cast<uint32_t>(g.size()));
            for (const Group& x : g) {
                if (import) put(str(x.module)), put(str(x.name));
                else put(x.section), put(x.dword);
                put(static_cast<uint32_t>(x.fix.size()));
                for (const Fixup& f : x.fix) put(f.section), put(f.dword), put(f.mask), put(f.right), put(f.left), put(f.keep), put(0);
            }
        };
        groups(fixgroups, false), groups(imports, true);
        put(static_cast<uint32_t>(exports.size()));
        for (const Export& e : exports) put(str(e.name)), put(e.section), put(e.dword), put(0);
        put(static_cast<uint32_t>(threadfix.size()));
        for (const ThreadFix& t : threadfix) put(t.section), put(t.dword), put(t.keep), put(t.shift);
        put(static_cast<uint32_t>(regimports.size()));
        for (const RegImport& r : regimports)
            put(str(r.module)), put(str(r.name)), put(r.section), put(r.dword), put(r.keep), put(r.mask1), put(r.shift1), put(r.mask2), put(r.shift2);
        put(static_cast<uint32_t>(apis.size()));
        for (const auto& a : apis) put(a.first), put(a.second);
        put(str(name));
        while (strings.size() & 3) strings += '\0';
        std::vector<uint8_t> out;
        auto put8 = [&](uint32_t v) {
            for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(v >> (8 * i)));
        };
        put8(0), put8(0), put8(0), put8(0), put8(static_cast<uint32_t>(strings.size()));
        out.insert(out.end(), strings.begin(), strings.end());
        for (uint32_t w : body) put8(w);
        return out;
    }
};

// A fixup that fills the low 28 bits of a class 9 word with an address
inline Fixup low28(uint32_t section, uint32_t dword) { return {section, dword, 0x0fffffffu, 0, 0, 0xf0000000u}; }
inline uint32_t fn(uint32_t f) { return emu::kTagFn | f; }

// A symbol name longer than any fixed name field
constexpr const char* kLongName = "T1BootCode.Init.AnAliasWithANameOfMoreThanOneHundredCharactersToCheckThatTheLoaderKeepsItsNamesWithoutAFixedLimit";

// T1BOOT, T0BOOT, pmx2rt3d, pmx2bg3d in their load order
inline std::vector<Image> images() {
    using namespace emu;
    std::vector<Image> v(4);
    Image& t1 = v[0];
    t1.name = "T1BOOT";
    t1.banks = {{4, 2}};
    t1.regexp = {{"Reg.Ccb", 1, 3}};
    Section code;
    code.words.assign(28, 0x90000000u);
    code.words[0] = fn(kFnKicker), code.words[1] = 3u << 19 | 1u << 14 | 2u << 9; // class 0: three bank 1 registers
    code.words[2] = fn(kFnSetMask);
    code.words[5] = 0x90000005u, code.words[8] = 0x90000004u; // the event handler's templates at +4 and +16
    code.words[24] = fn(kFnT1Init), code.words[25] = kTagThread;
    Section data;
    data.kind = 2, data.words.assign(12, 0);
    Section bss;
    bss.kind = 3, bss.bss = 64;
    t1.sec = {code, data, bss};
    t1.exports = {{"T1BootCode.ProcessKicker", 0, 0}, {"T1BootCode.SetEventMask", 0, 2}, {"T1BootCode.EventHandler", 0, 4},
                  {"T1BootCode.Init", 0, 24},         {"DataSection.dwStatus", 1, 0},    {"DataSection.dwBase", 1, 1},
                  {"DataSection.dwHostReadOff", 1, 2}, {"DataSection.AsyncCOMIF", 1, 4}, {kLongName, 0, 24}};
    t1.threadfix = {{0, 25, ~3u, 0}};

    Image& t0 = v[1];
    t0.name = "T0BOOT";
    t0.banks = {{2, 0}};
    Section c0;
    const uint32_t locals[][2] = {{kBootT0Status, 0}, {kBootT0Base, 1}, {kBootT0Read, 2}, {kBootT0Comif, 4}, {kBootIsrComif, 12}, {kBootDump, 20}};
    const char* imported[][2] = {{"DataSection.dwStatus", nullptr}, {"DataSection.dwBase", nullptr}, {"DataSection.dwHostReadOff", nullptr},
                                 {"DataSection.AsyncCOMIF", nullptr}, {"T1BootCode.EventHandler", nullptr}, {kLongName, nullptr}};
    const uint32_t imported_id[] = {kBootT1Status, kBootT1Base, kBootT1Read, kBootT1Comif, kBootEvents, kBootT1Init};
    c0.words.push_back(fn(kFnT0Init));
    for (const auto& l : locals) {
        c0.words.push_back(kTagBoot | l[0]), c0.words.push_back(0x90000000u);
        t0.fixgroups.push_back({"", "", 1, l[1], {low28(0, static_cast<uint32_t>(c0.words.size() - 1))}});
    }
    for (size_t i = 0; i < 6; ++i) {
        c0.words.push_back(kTagBoot | imported_id[i]), c0.words.push_back(0x90000000u);
        t0.imports.push_back({"T1BOOT", imported[i][0], 0, 0, {low28(0, static_cast<uint32_t>(c0.words.size() - 1))}});
    }
    c0.words.push_back(kTagBoot | kBootSplit), c0.words.push_back(0x90000000u), c0.words.push_back(0x90000000u);
    {
        const uint32_t lo = static_cast<uint32_t>(c0.words.size() - 2), hi = lo + 1;
        t0.fixgroups.push_back({"", "", 1, 0, {{0, lo, 0xffffu, 0, 0, 0xffff0000u}, {0, hi, 0xffffu, 16, 0, 0xffff0000u}}});
    }
    c0.words.push_back(kTagEnd);
    const uint32_t dump = static_cast<uint32_t>(c0.words.size());
    c0.words.push_back(fn(kFnDumpMask));
    Section d0;
    d0.kind = 2, d0.pool = 2, d0.words.assign(32, 0); // the event branches of RT3D reach 32 KiB: code in pool 1
    t0.sec = {c0, d0};
    t0.exports = {{"T0BootCode.Init", 0, 0},          {"T0BootCode.DumpTh1EventMsk", 0, dump}, {"DataSection.dwStatus", 1, 0},
                  {"DataSection.dwBase", 1, 1},       {"DataSection.dwHostReadOff", 1, 2},    {"DataSection.AsyncCOMIF", 1, 4},
                  {"DataSection.IsrCOMIF", 1, 12},    {"T0DumpRegData", 1, 20}};

    Image& rt = v[2];
    rt.name = "pmx2rt3d";
    rt.banks = {{0, 0}, {1, 1}};
    Section cr;
    cr.words = {fn(kFnEvt001), kTagReg, fn(kFnEvt400), fn(kFnTaStart), fn(kFnTaFlush)};
    rt.sec = {cr};
    rt.regimports = {{"T1BOOT", "Reg.Ccb", 0, 1, ~31u, 31, 0, 0, 0}};
    rt.apis = {{0, 3}, {0, 2}, {0, 0}, {0, 4}};

    Image& bg = v[3];
    bg.name = "pmx2bg3d";
    Section cb;
    cb.pool = 3, cb.words.assign(20, fn(kFnOther)), cb.words[0] = fn(kFnRender);
    bg.sec = {cb};
    for (uint32_t i = 0; i < 20; ++i) bg.apis.push_back({0, i});
    return v;
}

// Synthetic VSYNC and pbPMX22DCode (pmx22dpc, 15 API entries: api[0]=fill, api[1]=blit) images
inline std::pair<Image, Image> images_2d() {
    using namespace emu;
    Image vs;
    vs.name = "VSYNC";
    vs.banks = {{3, 0}};
    vs.regexp = {{"D0T1PSFLIP_QUEUE", 1, 0}, {"D0T1PSFLIP_ROFF", 1, 1}, {"D0T1PSFLIP_WOFF", 1, 2}};
    Section cv;
    cv.words = {fn(kFnOther), fn(kFnOther)};
    vs.sec = {cv};

    Image d2;
    d2.name = "pmx22dpc";
    Section cd;
    cd.pool = 1, cd.words.assign(15, fn(kFnOther));
    cd.words[0] = fn(kFn2dFill);
    cd.words[1] = fn(kFn2dBlit);
    d2.sec = {cd};
    for (uint32_t i = 0; i < 15; ++i) d2.apis.push_back({0, i});
    return {vs, d2};
}

} // namespace pmx2
