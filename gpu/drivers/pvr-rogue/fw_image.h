// PowerVR Rogue (BXE-4-32, JH7110) firmware image parsing
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The StarFive DDK 1.19 rgx.fw file is a 32-bit MIPS ELF with a 4 KiB
// firmware-info footer (FW_INFO_VERSION 2).  The layout offsets used by the
// boot code below are documented in fw_defs.h and match the DDK 1.19
// rgx_fwif_km.h / rgx_mips.h headers.

#pragma once

#include "drivers/pvr-rogue/fw_defs.h"
#include <stddef.h>
#include <stdint.h>

namespace pvr::rogue::fw {

constexpr uint64_t kExpectedBvnc = 0x00240032003600B6ULL; // 36.50.54.182
constexpr uint32_t kFwInfoVersion = 2u;
constexpr uint32_t kFwInfoHeaderSize = 40u;
constexpr uint32_t kLayoutEntrySize = 24u;
constexpr uint32_t kMaxLayoutEntries = 8u;
constexpr uint32_t kExpectedPageSize = 4096u;
constexpr uint32_t kFwHeapSize = kFwRawHeapSize;
constexpr uint32_t kShaderExpectedVersion = 0x00010113u; // TQ shaders 1, DDK 1.19
constexpr uint32_t kShaderHeaderSize = 24u;

enum SectionId : uint32_t {
    kMetaCode = 0,
    kMetaPrivateData,
    kMetaCorememCode,
    kMetaCorememData,
    kMipsCode,
    kMipsExceptionsCode,
    kMipsBootCode,
    kMipsPrivateData,
    kMipsBootData,
    kMipsStack,
    kRiscvUncachedCode,
    kRiscvCachedCode,
    kRiscvPrivateData,
    kRiscvCorememCode,
    kRiscvCorememData,
};

enum SectionType : uint32_t {
    kTypeNone = 0,
    kFwCode,
    kFwData,
    kFwCorememCode,
    kFwCorememData,
};

struct LayoutEntry {
    uint32_t id;
    uint32_t type;
    uint32_t base_addr;
    uint32_t max_size;
    uint32_t alloc_size;
    uint32_t alloc_offset;
};

struct Image {
    uint32_t fw_info_version = 0;
    uint32_t fw_page_size = 0;
    uint32_t fw_flags = 0;
    uint32_t fw_version_major = 0;
    uint32_t fw_version_minor = 0;
    uint32_t fw_version_build = 0;
    uint64_t bvnc = 0;
    uint32_t entry_count = 0;
    LayoutEntry entries[kMaxLayoutEntries]{};
    uint32_t code_size = 0;
    uint32_t data_size = 0;
    uint32_t data_heap_offset = 0;

    const LayoutEntry* find(uint32_t id) const {
        for (uint32_t i = 0; i < entry_count; ++i) {
            if (entries[i].id == id) return &entries[i];
        }
        return nullptr;
    }
};

struct ShaderHeader {
    uint32_t version = 0;
    uint32_t num_fragment = 0;
    uint32_t size_fragment = 0;
    uint32_t num_tdm_fragment = 0;
    uint32_t size_tdm_fragment = 0;
    uint32_t size_client = 0;
};

inline uint16_t rd16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t rd32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

inline uint64_t rd64(const uint8_t* p) {
    return static_cast<uint64_t>(rd32(p)) | (static_cast<uint64_t>(rd32(p + 4)) << 32);
}

inline bool parse_fw(const uint8_t* data, size_t size, Image& out, const char** why = nullptr) {
    auto fail = [&](const char* reason) {
        if (why) *why = reason;
        return false;
    };
    if (!data || size <= kBlockSize || (size % kBlockSize) != 0) {
        return fail("size not a positive multiple of 4096");
    }
    const uint8_t* info = data + size - kBlockSize;
    const uint32_t version = rd32(info + 0);
    const uint32_t header_len = rd32(info + 4);
    const uint32_t entry_num = rd32(info + 8);
    const uint32_t entry_size = rd32(info + 12);
    const uint64_t bvnc = rd64(info + 16);
    const uint32_t page_size = rd32(info + 24);
    const uint32_t flags = rd32(info + 28);
    const uint32_t pvr_major = rd16(info + 32);
    const uint32_t pvr_minor = rd16(info + 34);
    const uint32_t pvr_build = rd32(info + 36);

    if (version != kFwInfoVersion) return fail("unsupported firmware info version");
    if (header_len != kFwInfoHeaderSize || entry_size != kLayoutEntrySize) return fail("firmware info header/layout size");
    if (entry_num == 0 || entry_num > kMaxLayoutEntries) return fail("invalid layout entry count");
    if (header_len + entry_num * entry_size > kBlockSize) return fail("layout table outside footer");
    if (bvnc != kExpectedBvnc) return fail("firmware BVNC mismatch");
    if (page_size != kExpectedPageSize) return fail("unsupported firmware page size");
    if (pvr_major != 1u) return fail("unsupported DDK major version");

    Image tmp{};
    tmp.fw_info_version = version;
    tmp.fw_page_size = page_size;
    tmp.fw_flags = flags;
    tmp.fw_version_major = pvr_major;
    tmp.fw_version_minor = pvr_minor;
    tmp.fw_version_build = pvr_build;
    tmp.bvnc = bvnc;
    tmp.entry_count = entry_num;

    for (uint32_t i = 0; i < entry_num; ++i) {
        const uint8_t* e = info + header_len + i * entry_size;
        LayoutEntry& le = tmp.entries[i];
        le.id = rd32(e + 0);
        le.type = rd32(e + 4);
        le.base_addr = rd32(e + 8);
        le.max_size = rd32(e + 12);
        le.alloc_size = rd32(e + 16);
        le.alloc_offset = rd32(e + 20);
        if (le.id > kRiscvCorememData || le.type > kFwCorememData) return fail("bad layout entry");
        if (le.alloc_size == 0 || le.alloc_size > le.max_size) return fail("bad layout allocation size");
        if (le.base_addr > 0xFFFFFFFFu - le.alloc_size) return fail("layout address overflow");
        if (le.type == kFwCode) {
            if (le.alloc_offset > 0xFFFFFFFFu - le.alloc_size) return fail("code allocation overflow");
            if (le.alloc_size > 0x100000u - tmp.code_size) return fail("code allocation too large");
            tmp.code_size += le.alloc_size;
        } else if (le.type == kFwData) {
            if (le.alloc_offset > 0xFFFFFFFFu - le.alloc_size) return fail("data allocation overflow");
            if (le.alloc_size > 0x100000u - tmp.data_size) return fail("data allocation too large");
            tmp.data_size += le.alloc_size;
        }
    }

    const LayoutEntry* code = tmp.find(kMipsCode);
    const LayoutEntry* exc = tmp.find(kMipsExceptionsCode);
    const LayoutEntry* boot = tmp.find(kMipsBootCode);
    const LayoutEntry* priv = tmp.find(kMipsPrivateData);
    const LayoutEntry* boot_data = tmp.find(kMipsBootData);
    const LayoutEntry* stack = tmp.find(kMipsStack);
    if (!code || !exc || !boot || !priv || !boot_data || !stack) return fail("missing MIPS firmware section");
    if (code->type != kFwCode || exc->type != kFwCode || boot->type != kFwCode ||
        priv->type != kFwData || boot_data->type != kFwData || stack->type != kFwData) {
        return fail("MIPS section type mismatch");
    }
    if (code->base_addr != kMipsHeapBase) return fail("unexpected MIPS code base address");
    const LayoutEntry* code_secs[] = {code, exc, boot};
    for (const LayoutEntry* code_sec : code_secs) {
        if ((code_sec->alloc_offset & 0xFFFu) != 0 ||
            code_sec->alloc_offset > tmp.code_size ||
            code_sec->alloc_size > tmp.code_size - code_sec->alloc_offset) {
            return fail("code section outside code allocation");
        }
    }
    const LayoutEntry* data_secs[] = {priv, boot_data, stack};
    for (const LayoutEntry* data_sec : data_secs) {
        if ((data_sec->alloc_offset & 0xFFFu) != 0 ||
            data_sec->alloc_offset > tmp.data_size ||
            data_sec->alloc_size > tmp.data_size - data_sec->alloc_offset) {
            return fail("data section outside data allocation");
        }
    }
    tmp.data_heap_offset = priv->base_addr & kFwHeapMask;
    if ((tmp.data_heap_offset & 0xFFFu) != 0 ||
        tmp.data_heap_offset > kFwHeapSize - tmp.data_size ||
        (priv->base_addr & ~kFwHeapMask) != kMipsHeapBase) {
        return fail("bad firmware data heap address");
    }
    if (tmp.data_heap_offset < tmp.code_size) return fail("firmware code/data heap overlap");
    out = tmp;
    return true;
}

inline bool load_elf(const uint8_t* data, size_t size, const Image& image,
                     uint8_t* code, uint32_t code_size, uint8_t* data_buf, uint32_t data_size,
                     const char** why = nullptr) {
    auto fail = [&](const char* reason) {
        if (why) *why = reason;
        return false;
    };
    if (!data || size < 52 || data[0] != 0x7f || data[1] != 'E' || data[2] != 'L' || data[3] != 'F')
        return fail("not an ELF file");
    if (data[4] != 1 || data[5] != 1 || rd16(data + 16) != 2 || rd16(data + 18) != 8)
        return fail("not a 32-bit LE MIPS executable");
    const uint32_t phoff = rd32(data + 28);
    const uint16_t phentsize = rd16(data + 42);
    const uint16_t phnum = rd16(data + 44);
    static constexpr uint16_t kElfPhentsize32 = 32;
    if (phentsize != kElfPhentsize32 || phnum == 0 || phnum > 16) return fail("bad ELF program header table");
    if (static_cast<uint64_t>(phoff) + static_cast<uint64_t>(phnum) * phentsize > size)
        return fail("ELF program headers outside file");

    uint32_t loaded = 0;
    for (uint16_t i = 0; i < phnum; ++i) {
        const uint8_t* ph = data + phoff + static_cast<uint32_t>(i) * phentsize;
        if (rd32(ph + 0) != 1u) continue; // PT_LOAD
        const uint32_t p_offset = rd32(ph + 4);
        const uint32_t p_vaddr = rd32(ph + 8);
        const uint32_t p_filesz = rd32(ph + 16);
        const uint32_t p_memsz = rd32(ph + 20);
        if (p_filesz > p_memsz || static_cast<uint64_t>(p_offset) + p_filesz > size)
            return fail("ELF segment outside file");
        if (p_memsz == 0) continue;
        if (p_vaddr > 0xFFFFFFFFu - p_memsz) return fail("ELF segment address overflow");
        const uint32_t vaddr_end = p_vaddr + p_memsz;
        const LayoutEntry* le = nullptr;
        for (uint32_t e = 0; e < image.entry_count; ++e) {
            const LayoutEntry& cand = image.entries[e];
            if (cand.type != kFwCode && cand.type != kFwData) continue;
            if (cand.base_addr > 0xFFFFFFFFu - cand.alloc_size) continue;
            const uint32_t end = cand.base_addr + cand.alloc_size;
            if (p_vaddr >= cand.base_addr && vaddr_end <= end) {
                le = &cand;
                break;
            }
        }
        if (!le) return fail("ELF segment not inside a firmware code/data section");
        uint8_t* dst = nullptr;
        uint32_t dst_size = 0;
        if (le->type == kFwCode) {
            dst = code; dst_size = code_size;
        } else {
            dst = data_buf; dst_size = data_size;
        }
        const uint64_t off64 = static_cast<uint64_t>(le->alloc_offset) + (p_vaddr - le->base_addr);
        if (!dst || off64 + p_memsz > dst_size) return fail("ELF segment outside firmware allocation");
        uint8_t* target = dst + static_cast<uint32_t>(off64);
        if (p_filesz) __builtin_memcpy(target, data + p_offset, p_filesz);
        if (p_memsz > p_filesz) __builtin_memset(target + p_filesz, 0, p_memsz - p_filesz);
        ++loaded;
    }
    if (loaded == 0) return fail("ELF has no loadable segment");
    return true;
}

inline bool parse_shader(const uint8_t* data, size_t size, ShaderHeader& hdr,
                         const char** why = nullptr) {
    auto fail = [&](const char* reason) {
        if (why) *why = reason;
        return false;
    };
    if (!data || size < kShaderHeaderSize) return fail("shader firmware too small");
    ShaderHeader tmp{};
    tmp.version = rd32(data + 0);
    tmp.num_fragment = rd32(data + 4);
    tmp.size_fragment = rd32(data + 8);
    tmp.num_tdm_fragment = rd32(data + 12);
    tmp.size_tdm_fragment = rd32(data + 16);
    tmp.size_client = rd32(data + 20);
    if (tmp.version != kShaderExpectedVersion) return fail("shader firmware version mismatch");
    if (tmp.size_client < kShaderHeaderSize || tmp.size_client > size) return fail("shader client section size");
    if (tmp.size_tdm_fragment > tmp.size_fragment) return fail("shader TDM section size");
    if (tmp.size_fragment > size - tmp.size_client) return fail("shader fragment section size");
    if (static_cast<uint64_t>(tmp.size_client) + tmp.size_fragment != size) return fail("shader file size mismatch");
    hdr = tmp;
    return true;
}

} // namespace pvr::rogue::fw
