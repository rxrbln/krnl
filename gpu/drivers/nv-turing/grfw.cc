// NVIDIA Turing / Ampere / Ada PGRAPH firmware files: parsing & validation of FECS/GPCCS ucode and GR init tables
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "grfw.h"
#include "tur.h"
#include "usr/usr.h"

namespace fb::tur {
namespace {

constexpr size_t kTableMax = 1u << 20, kUcodeMax = 128u << 10;

uint32_t le32(const uint8_t* p) {
    return uint32_t{p[0]} | uint32_t{p[1]} << 8 | uint32_t{p[2]} << 16 | uint32_t{p[3]} << 24;
}

const char* path(char (&buf)[64], const char* dir, const char* chip, const char* mid, const char* name,
                 const char* ext) {
    const char* parts[] = {dir, chip, mid, name, ext};
    size_t p = 0;
    for (const char* s : parts)
        for (; *s && p + 1 < sizeof buf; ++s) buf[p++] = *s;
    buf[p] = '\0';
    return buf;
}

struct File {
    FwFile f;
    File() = default;
    File(const File&) = delete;
    File& operator=(const File&) = delete;
    ~File() { if (f.data) usr::free(f.data); }
};

bool load(const FwLoader& ld, const char* name, File& out, size_t max, GrFw& fw) {
    size_t i = 0;
    for (; name[i] && i + 1 < sizeof fw.file; ++i) fw.file[i] = name[i];
    fw.file[i] = '\0';
    return ld.load && ld.load(ld.ctx, name, out.f, 4, max);
}

bool load_ucode(const FwLoader& ld, const Chip& chip, const char* name, gpu::Vec<uint32_t>& out, GrFw& fw,
                const char*& why) {
    char buf[64];
    File f;
    if (!load(ld, path(buf, "nvidia/", chip.name, "/gr/", name, ".bin"), f, kUcodeMax, fw)) {
        why = "gr: no ctxsw microcode (nvidia/<chip>/gr/fecs_inst.bin ...)";
        return false;
    }
    return parse_ucode(f.f.data, f.f.len, out, kUcodeMax, why);
}

template <class Parse>
bool load_table(const FwLoader& ld, const Chip& chip, const char* name, GrFw& fw, Parse&& parse, const char*& why) {
    char buf[64];
    File f;
    if (!load(ld, path(buf, "nvidia/", chip.name, "/gr/", name, ".bin"), f, kTableMax, fw)) {
        why = "gr: no init tables (nvidia/<chip>/gr/sw_*.bin)";
        return false;
    }
    return parse(f.f.data, f.f.len);
}

} // namespace

bool parse_av(const uint8_t* p, size_t n, gpu::Vec<GrInit>& out, const char*& why) {
    out.clear();
    if (!n || n % 8) return why = "gr: av table size not a multiple of 8", false;
    if (!out.reserve(n / 8)) return why = "gr: no memory for tables", false;
    for (size_t i = 0; i < n; i += 8) (void)out.push({le32(p + i), le32(p + i + 4)});
    return true;
}

bool parse_aiv(const uint8_t* p, size_t n, gpu::Vec<GrInit>& out, const char*& why) {
    out.clear();
    if (!n || n % 12) return why = "gr: aiv table size not a multiple of 12", false;
    if (!out.reserve(n / 12)) return why = "gr: no memory for tables", false;
    for (size_t i = 0; i < n; i += 12) (void)out.push({le32(p + i), le32(p + i + 8)});
    return true;
}

bool parse_methods(const uint8_t* p, size_t n, const Chip& chip, gpu::Vec<GrMthd>& out, const char*& why) {
    out.clear();
    if (!n || n % 8) return why = "gr: method table size not a multiple of 8", false;
    if (!out.reserve(n / 8)) return why = "gr: no memory for tables", false;
    for (size_t i = 0; i < n; i += 8) {
        const uint32_t a = le32(p + i), cls = a & 0xffff, mthd = (a >> 16) << 2;
        if (cls != chip.cls3d && cls != chip.cls_compute && cls != chip.cls_i2m && cls != kClass2d)
            return why = "gr: method table names a class the chip lacks", false;
        if (mthd >= 0x4000) return why = "gr: method table entry beyond the class methods", false;
        (void)out.push({static_cast<uint16_t>(cls), static_cast<uint16_t>(mthd), le32(p + i + 4)});
    }
    return true;
}

bool parse_ucode(const uint8_t* p, size_t n, gpu::Vec<uint32_t>& out, size_t max_bytes, const char*& why) {
    out.clear();
    if (!n || n % 4 || n > max_bytes) return why = "gr: microcode size invalid", false;
    if (!out.reserve(n / 4)) return why = "gr: no memory for microcode", false;
    for (size_t i = 0; i < n; i += 4) (void)out.push(le32(p + i));
    return true;
}

bool check_regs(const gpu::Vec<GrInit>& l, uint32_t& bad) {
    for (const GrInit& e : l)
        if (e.addr < 0x400000 || e.addr >= 0x600000 || (e.addr & 3)) return bad = e.addr, false;
    return true;
}

bool check_bundles(const gpu::Vec<GrInit>& l, uint32_t& bad) {
    for (const GrInit& e : l)
        if (e.addr >= 0x20000) return bad = e.addr, false;
    return true;
}

bool gr_fw_load(const FwLoader& ld, const Chip& chip, GrFw& fw, const char*& why) {
    fw.abi = CtxswAbi::kNvidia;
    if (!load_ucode(ld, chip, "fecs_inst", fw.fecs.code, fw, why) ||
        !load_ucode(ld, chip, "fecs_data", fw.fecs.data, fw, why) ||
        !load_ucode(ld, chip, "gpccs_inst", fw.gpccs.code, fw, why) ||
        !load_ucode(ld, chip, "gpccs_data", fw.gpccs.data, fw, why))
        return false;
    auto av = [&](gpu::Vec<GrInit>& out) { return [&](const uint8_t* p, size_t n) { return parse_av(p, n, out, why); }; };
    if (!load_table(ld, chip, "sw_nonctx", fw, av(fw.nonctx), why) ||
        !load_table(ld, chip, "sw_ctx", fw, [&](const uint8_t* p, size_t n) { return parse_aiv(p, n, fw.ctx, why); },
                    why) ||
        !load_table(ld, chip, "sw_bundle_init", fw, av(fw.bundle), why) ||
        !load_table(ld, chip, "sw_method_init", fw,
                    [&](const uint8_t* p, size_t n) { return parse_methods(p, n, chip, fw.method, why); }, why))
        return false;
    fw.bad = 0;
    if (!check_regs(fw.nonctx, fw.bad) || !check_regs(fw.ctx, fw.bad))
        return why = "gr: init table register outside PGRAPH", false;
    if (!check_bundles(fw.bundle, fw.bad)) return why = "gr: bundle id out of range", false;
    fw.file[0] = '\0';
    return true;
}

} // namespace fb::tur
