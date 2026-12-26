// Unified Intel Wi-Fi Linux firmware loader & TLV / legacy v1/v2 .ucode parser
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-wifi/common.h"

namespace net::iwl {

namespace {

// Linux iwlwifi/fw/file.h constants
constexpr size_t   kTlvHeaderSize           = 88u; // zero(4) + magic(4) + human[64] + ver(4) + build(4) + ignore(8)
constexpr size_t   kTlvEntryHeaderSize      = 8u;  // type(4) + length(4)
constexpr uint32_t kRtcInstLowerBound       = 0x000000u;
constexpr uint32_t kRtcDataLowerBound       = 0x800000u;
constexpr uint32_t kCpu1Cpu2Separator       = 0xFFFFCCCCu;
constexpr uint32_t kPagingSeparator         = 0xAAAABBBBu;

// Linux enum iwl_ucode_tlv_type (iwlwifi/fw/file.h)
constexpr uint32_t kTlvInst                 = 1u;
constexpr uint32_t kTlvData                 = 2u;
constexpr uint32_t kTlvInit                 = 3u;
constexpr uint32_t kTlvInitData             = 4u;
constexpr uint32_t kTlvBoot                 = 5u;
constexpr uint32_t kTlvWowlanInst           = 16u;
constexpr uint32_t kTlvWowlanData           = 17u;
constexpr uint32_t kTlvFlags                = 18u;
constexpr uint32_t kTlvSecRt                = 19u;
constexpr uint32_t kTlvSecInit              = 20u;
constexpr uint32_t kTlvSecWowlan            = 21u;
constexpr uint32_t kTlvDefCalib             = 22u;
constexpr uint32_t kTlvPhySku               = 23u;
constexpr uint32_t kTlvSecureSecRt          = 24u;
constexpr uint32_t kTlvSecureSecInit        = 25u;
constexpr uint32_t kTlvSecureSecWowlan      = 26u;
constexpr uint32_t kTlvNumOfCpu             = 27u;
constexpr uint32_t kTlvApiChangesSet        = 29u;
constexpr uint32_t kTlvEnabledCapabilities  = 30u;
constexpr uint32_t kTlvPaging               = 32u;
constexpr uint32_t kTlvSecRtUsniffer        = 34u;
constexpr uint32_t kTlvFwVersion            = 36u;
constexpr uint32_t kTlvCmdVersions          = 48u;
constexpr uint32_t kTlvIml                  = 52u;
constexpr uint32_t kTlvUmacDebugAddrs       = 54u;
constexpr uint32_t kTlvLmacDebugAddrs       = 55u;
constexpr uint32_t kTlvFwFseqVersion        = 60u;
constexpr uint32_t kTlvPnvmData             = 74u;
constexpr uint32_t kTlvFwNumStations        = 0x100u;

// Linux enum iwl_ucode_tlv_api / iwl_ucode_tlv_capa bits
constexpr uint32_t kApiBitNewVersion        = 20u;  // set 0, bit 20
constexpr uint32_t kCapaBitUltraHbChannels  = 48u;  // set 1, bit 16
constexpr uint32_t kCapaBitSetLtrGen2       = 50u;  // set 1, bit 18
constexpr uint32_t kCapaBitMultiQueueRx     = 68u;  // set 2, bit 4
constexpr uint32_t kCapaBitMldApiSupport    = 110u; // set 3, bit 14

// Alignment-safe, endian-safe little-endian readers using abi::le*_to_cpu.
inline uint32_t read_le32(const uint8_t* p) {
    uint32_t v = 0;
    __builtin_memcpy(&v, p, sizeof(v));
    return abi::le32_to_cpu(v);
}

inline uint16_t read_le16(const uint8_t* p) {
    uint16_t v = 0;
    __builtin_memcpy(&v, p, sizeof(v));
    return abi::le16_to_cpu(v);
}

size_t cstr_copy(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0u) return 0u;
    size_t n = 0u;
    while (src && src[n] != '\0' && n + 1u < cap) {
        dst[n] = src[n];
        ++n;
    }
    dst[n] = '\0';
    return n;
}

bool cstr_eq(const char* a, const char* b) {
    if (a == b) return true;
    if (!a || !b) return false;
    while (*a != '\0' && *a == *b) {
        ++a;
        ++b;
    }
    return *a == *b;
}

size_t cstr_append(char* dst, size_t cap, size_t pos, const char* src) {
    if (!dst || cap == 0u) return 0u;
    if (pos >= cap) pos = cap - 1u;
    while (src && *src != '\0' && pos + 1u < cap) {
        dst[pos++] = *src++;
    }
    dst[pos] = '\0';
    return pos;
}

size_t cstr_append_u32(char* dst, size_t cap, size_t pos, uint32_t val) {
    if (!dst || cap == 0u) return 0u;
    if (pos >= cap) pos = cap - 1u;
    char digits[12];
    size_t k = 0u;
    do {
        digits[k++] = static_cast<char>('0' + (val % 10u));
        val /= 10u;
    } while (val != 0u && k < sizeof(digits));
    while (k > 0u && pos + 1u < cap) {
        dst[pos++] = digits[--k];
    }
    dst[pos] = '\0';
    return pos;
}

void format_ucode_ver(char dst[64], uint32_t ver) {
    size_t p = 0u;
    p = cstr_append_u32(dst, 64u, p, (ver >> 24) & 0xFFu);
    p = cstr_append(dst, 64u, p, ".");
    p = cstr_append_u32(dst, 64u, p, (ver >> 16) & 0xFFu);
    p = cstr_append(dst, 64u, p, ".");
    p = cstr_append_u32(dst, 64u, p, (ver >> 8) & 0xFFu);
    p = cstr_append(dst, 64u, p, ".");
    (void)cstr_append_u32(dst, 64u, p, ver & 0xFFu);
}

bool append_section(FwSection* secs, size_t& count, const uint8_t* data,
                    uint32_t len, uint32_t offset, bool is_umac) {
    if (count >= kMaxFwSections) return false;
    secs[count].data = data;
    secs[count].len = len;
    secs[count].offset = offset;
    secs[count].is_umac = is_umac;
    ++count;
    return true;
}

bool handle_sec_tlv(FwPaging& paging, FwSection* secs, size_t& count, bool& in_umac, bool& in_paging,
                    const uint8_t* tlv_data, uint32_t tlv_len) {
    if (tlv_len < 4u) return false;
    const uint32_t sec_offset = read_le32(tlv_data);
    const uint8_t* sec_data = tlv_data + 4u;
    const uint32_t sec_len = tlv_len - 4u;

    if (sec_offset == kCpu1Cpu2Separator) {
        in_umac = true;
        return true;
    }
    if (sec_offset == kPagingSeparator) {
        in_paging = true;
        return true;
    }
    if (in_paging) {
        if (!sec_len || !paging.sections.push({sec_data, sec_len, sec_offset, false})) return false;
        if (sec_offset == 0x440000u) paging.css = {sec_data, sec_len, sec_offset, false};
        if (sec_offset == 0x1000000u) paging.pages = {sec_data, sec_len, sec_offset, false};
        return true;
    }
    if (sec_len == 0u) {
        return true;
    }
    return append_section(secs, count, sec_data, sec_len, sec_offset, in_umac);
}

void clear_parsed_fields(FwImage& img) {
    img.human_ver[0] = '\0';
    img.ucode_ver = 0u;
    img.init_paging = {};
    img.rt_paging = {};
    img.paging_size = 0;
    img.phy_context_ver = img.scd_queue_ver = 0;
    img.dynamic_quota = false;
    img.phy_cfg = 0u;
    img.flags = 0u;
    img.num_cpus = 1u;
    img.is_tlv = false;
    img.has_init = false;
    img.is_gen2_fw = false;
    img.uses_wide_cmd = false;
    img.rt_sec_count = 0u;
    img.init_sec_count = 0u;
    img.iml_sec = {};
    img.boot_sec = {};
}

bool parse_tlv_firmware(FwImage& img, const uint8_t* buf, size_t size) {
    if (size < kTlvHeaderSize) return false;
    if (read_le32(buf + 0u) != 0u || read_le32(buf + 4u) != kIwlTlvMagic) return false;

    img.is_tlv = true;

    // Copy human-readable version string (64 bytes at offset 8), guaranteeing NUL termination.
    size_t hlen = 0u;
    while (hlen < 63u && buf[8u + hlen] != 0u) {
        img.human_ver[hlen] = static_cast<char>(buf[8u + hlen]);
        ++hlen;
    }
    img.human_ver[hlen] = '\0';

    img.ucode_ver = read_le32(buf + 72u);
    // offset 76: build (u32), offset 80: ignore (u64)

    bool has_cpu_count = false;
    bool rt_in_umac = false;
    bool rt_in_paging = false;
    bool init_in_umac = false;
    bool init_in_paging = false;
    bool has_new_version = false;
    bool has_mq_rx = false;
    bool has_mvm_sec = false;

    size_t pos = kTlvHeaderSize;
    while (size - pos >= kTlvEntryHeaderSize) {
        const uint32_t tlv_type = read_le32(buf + pos);
        const uint32_t tlv_len  = read_le32(buf + pos + 4u);
        const size_t   data_pos = pos + kTlvEntryHeaderSize;

        if (tlv_len > size - data_pos) return false;

        const size_t pad = (4u - (tlv_len & 3u)) & 3u;
        if (pad > (size - data_pos) - tlv_len) return false;

        const uint8_t* tlv_data = buf + data_pos;
        pos = data_pos + tlv_len + pad;

        switch (tlv_type) {
        case kTlvInst:
            if (tlv_len > 0u &&
                !append_section(img.rt_secs, img.rt_sec_count, tlv_data, tlv_len, kRtcInstLowerBound, false)) {
                return false;
            }
            break;
        case kTlvData:
            if (tlv_len > 0u &&
                !append_section(img.rt_secs, img.rt_sec_count, tlv_data, tlv_len, kRtcDataLowerBound, false)) {
                return false;
            }
            break;
        case kTlvInit:
            if (tlv_len > 0u) {
                if (!append_section(img.init_secs, img.init_sec_count, tlv_data, tlv_len, kRtcInstLowerBound, false)) {
                    return false;
                }
                img.has_init = true;
            }
            break;
        case kTlvInitData:
            if (tlv_len > 0u) {
                if (!append_section(img.init_secs, img.init_sec_count, tlv_data, tlv_len, kRtcDataLowerBound, false)) {
                    return false;
                }
                img.has_init = true;
            }
            break;
        case kTlvBoot:
            if (tlv_len > 0u) {
                img.boot_sec.data = tlv_data;
                img.boot_sec.len = tlv_len;
                img.boot_sec.offset = kRtcInstLowerBound;
                img.boot_sec.is_umac = false;
            }
            break;
        case kTlvFlags:
            if (tlv_len < 4u || (tlv_len & 3u) != 0u) return false;
            img.flags = read_le32(tlv_data);
            break;
        case kTlvSecRt:
        case kTlvSecureSecRt:
            if (!handle_sec_tlv(img.rt_paging, img.rt_secs, img.rt_sec_count, rt_in_umac, rt_in_paging, tlv_data, tlv_len)) {
                return false;
            }
            has_mvm_sec = true;
            break;
        case kTlvSecInit:
        case kTlvSecureSecInit:
            if (!handle_sec_tlv(img.init_paging, img.init_secs, img.init_sec_count, init_in_umac, init_in_paging, tlv_data, tlv_len)) {
                return false;
            }
            if (img.init_sec_count > 0u) img.has_init = true;
            has_mvm_sec = true;
            break;
        case kTlvSecRtUsniffer:
            if (tlv_len < 4u) return false;
            // Optional sniffer runtime image; ignored during normal operation.
            break;
        case kTlvDefCalib:
            if (tlv_len == 12u && read_le32(tlv_data) <= 1u) {
                auto& image = read_le32(tlv_data) ? img.init_paging : img.rt_paging;
                image.flow = read_le32(tlv_data + 4);
                image.event = read_le32(tlv_data + 8);
            }
            break;
        case kTlvPaging:
            if (tlv_len == 4u) img.paging_size = read_le32(tlv_data);
            break;
        case kTlvPhySku:
            if (tlv_len != 4u) return false;
            img.phy_cfg = read_le32(tlv_data);
            break;
        case kTlvNumOfCpu:
            if (tlv_len != 4u) return false;
            {
                const uint32_t cpus = read_le32(tlv_data);
                if (cpus < 1u || cpus > 4u) return false;
                img.num_cpus = cpus;
                has_cpu_count = true;
            }
            break;
        case kTlvApiChangesSet:
            if (tlv_len != 8u) return false;
            {
                const uint32_t api_index = read_le32(tlv_data);
                const uint32_t api_flags = read_le32(tlv_data + 4u);
                if (api_index == (kApiBitNewVersion / 32u) &&
                    (api_flags & (1u << (kApiBitNewVersion % 32u))) != 0u) {
                    has_new_version = true;
                }
            }
            break;
        case kTlvEnabledCapabilities:
            if (tlv_len != 8u) return false;
            {
                const uint32_t cap_index = read_le32(tlv_data);
                const uint32_t cap_bits  = read_le32(tlv_data + 4u);
                if (cap_index == 44 / 32 && (cap_bits & (1u << (44 % 32)))) img.dynamic_quota = true;
                if (cap_index == (kCapaBitMultiQueueRx / 32u) &&
                    (cap_bits & (1u << (kCapaBitMultiQueueRx % 32u))) != 0u) {
                    has_mq_rx = true;
                }
                if (cap_index == (kCapaBitUltraHbChannels / 32u) &&
                    (cap_bits & (1u << (kCapaBitUltraHbChannels % 32u))) != 0u) {
                    img.is_gen2_fw = true;
                }
                if (cap_index == (kCapaBitSetLtrGen2 / 32u) &&
                    (cap_bits & (1u << (kCapaBitSetLtrGen2 % 32u))) != 0u) {
                    img.is_gen2_fw = true;
                }
                if (cap_index == (kCapaBitMldApiSupport / 32u) &&
                    (cap_bits & (1u << (kCapaBitMldApiSupport % 32u))) != 0u) {
                    img.is_gen2_fw = true;
                }
            }
            break;
        case kTlvIml:
            if (tlv_len > 0u) {
                img.iml_sec.data = tlv_data;
                img.iml_sec.len = tlv_len;
                img.iml_sec.offset = 0u;
                img.iml_sec.is_umac = false;
                img.is_gen2_fw = true;
            }
            break;
        case kTlvUmacDebugAddrs:
        case kTlvLmacDebugAddrs:
        case kTlvFwFseqVersion:
            img.is_gen2_fw = true;
            break;
        case kTlvPnvmData:
            if (tlv_len > 0u && img.pnvm_raw.empty()) {
                (void)img.pnvm_raw.append(reinterpret_cast<const char*>(tlv_data), tlv_len);
            }
            img.is_gen2_fw = true;
            break;
        case kTlvFwNumStations:
            if (tlv_len != 4u) return false;
            break;
        case kTlvFwVersion:
            if (tlv_len == 12u) {
                // major(4), minor(4), local_comp(4); also check 16-bit header sanity via read_le16 if needed
                const uint32_t major = read_le32(tlv_data);
                const uint32_t minor = read_le32(tlv_data + 4u);
                const uint16_t comp  = read_le16(tlv_data + 8u);
                if (img.human_ver[0] == '\0') {
                    size_t p = 0u;
                    p = cstr_append_u32(img.human_ver, sizeof(img.human_ver), p, major);
                    p = cstr_append(img.human_ver, sizeof(img.human_ver), p, ".");
                    p = cstr_append_u32(img.human_ver, sizeof(img.human_ver), p, minor);
                    p = cstr_append(img.human_ver, sizeof(img.human_ver), p, ".");
                    (void)cstr_append_u32(img.human_ver, sizeof(img.human_ver), p, comp);
                }
            }
            break;
        case kTlvCmdVersions:
            // Entries contain opcode, group, command version and notification version.
            for (size_t j = 0; j + 4 <= tlv_len; j += 4) {
                const auto* v = tlv_data + j;
                if (v[1] == 1 && v[0] == 0x08) img.phy_context_ver = v[2];
                if (v[1] == 5 && v[0] == 0x17) img.scd_queue_ver = v[2];
            }
            img.uses_wide_cmd = true;
            break;
        case kTlvWowlanInst:
        case kTlvWowlanData:
        case kTlvSecWowlan:
        case kTlvSecureSecWowlan:
        default:
            // Ignored or optional TLVs.
            break;
        }
    }

    // Reject truncated/garbage trailing bytes after last TLV.
    if (pos != size) return false;
    if (img.rt_sec_count == 0u) return false;

    // The single-CPU 7260 also ends its images with a CPU separator.
    // Only infer the count when the firmware omits NUM_OF_CPU.
    if (!has_cpu_count && (rt_in_umac || init_in_umac)) {
        img.num_cpus = 2u;
    }

    if (has_mvm_sec || has_mq_rx || img.is_gen2_fw) {
        img.uses_wide_cmd = true;
    }
    if (!img.has_init && has_new_version && img.ucode_ver >= 48u) {
        img.is_gen2_fw = true;
    }

    if (img.api_ver == 0u) {
        img.api_ver = has_new_version ? img.ucode_ver : ((img.ucode_ver >> 8) & 0xFFu);
    }
    if (img.human_ver[0] == '\0') {
        format_ucode_ver(img.human_ver, img.ucode_ver);
    }

    return true;
}

bool parse_legacy_firmware(FwImage& img, const uint8_t* buf, size_t size) {
    // Legacy v1 header is 24 bytes (api <= 2); v2 header is 28 bytes (api >= 3, adds build u32).
    if (size < 24u) return false;

    const uint32_t ver = read_le32(buf + 0u);
    if (ver == 0u) return false;

    const uint32_t api_ver = (ver >> 8) & 0xFFu;
    size_t hdr_size = 24u;
    uint32_t inst_size = 0u;
    uint32_t data_size = 0u;
    uint32_t init_size = 0u;
    uint32_t init_data_size = 0u;
    uint32_t boot_size = 0u;

    if (api_ver <= 2u) {
        hdr_size       = 24u;
        inst_size      = read_le32(buf + 4u);
        data_size      = read_le32(buf + 8u);
        init_size      = read_le32(buf + 12u);
        init_data_size = read_le32(buf + 16u);
        boot_size      = read_le32(buf + 20u);
    } else {
        if (size < 28u) return false;
        hdr_size       = 28u;
        // offset 4: build (u32)
        inst_size      = read_le32(buf + 8u);
        data_size      = read_le32(buf + 12u);
        init_size      = read_le32(buf + 16u);
        init_data_size = read_le32(buf + 20u);
        boot_size      = read_le32(buf + 24u);
    }

    const uint64_t expected = static_cast<uint64_t>(hdr_size) +
                              static_cast<uint64_t>(inst_size) +
                              static_cast<uint64_t>(data_size) +
                              static_cast<uint64_t>(init_size) +
                              static_cast<uint64_t>(init_data_size) +
                              static_cast<uint64_t>(boot_size);
    if (expected != static_cast<uint64_t>(size) || inst_size == 0u) {
        return false;
    }

    img.is_tlv = false;
    img.ucode_ver = ver;
    if (img.api_ver == 0u) img.api_ver = api_ver;
    format_ucode_ver(img.human_ver, ver);

    size_t off = hdr_size;
    if (!append_section(img.rt_secs, img.rt_sec_count, buf + off, inst_size, kRtcInstLowerBound, false)) {
        return false;
    }
    off += inst_size;

    if (data_size > 0u) {
        if (!append_section(img.rt_secs, img.rt_sec_count, buf + off, data_size, kRtcDataLowerBound, false)) {
            return false;
        }
        off += data_size;
    }

    if (init_size > 0u) {
        if (!append_section(img.init_secs, img.init_sec_count, buf + off, init_size, kRtcInstLowerBound, false)) {
            return false;
        }
        img.has_init = true;
        off += init_size;
    }

    if (init_data_size > 0u) {
        if (!append_section(img.init_secs, img.init_sec_count, buf + off, init_data_size, kRtcDataLowerBound, false)) {
            return false;
        }
        img.has_init = true;
        off += init_data_size;
    }

    if (boot_size > 0u) {
        img.boot_sec.data = buf + off;
        img.boot_sec.len = boot_size;
        img.boot_sec.offset = kRtcInstLowerBound;
        img.boot_sec.is_umac = false;
    }

    return img.rt_sec_count > 0u;
}

} // namespace

bool load_fw_file(abi::IoRing& ring, const char* filename, usr::Vec<char>& out) {
    if (!filename || filename[0] == '\0') return false;

    static constexpr const char* kDirs[] = {
        "/nfs/firmware/",
        "/lib/firmware/",
        "/ext2/lib/firmware/",
        "/boot/",
    };

    char path[160];
    for (const char* dir : kDirs) {
        size_t p = cstr_copy(path, sizeof(path), dir);
        size_t flen = 0u;
        while (filename[flen] != '\0') ++flen;
        if (p + flen + 1u > sizeof(path)) continue;
        (void)cstr_append(path, sizeof(path), p, filename);

        out.clear();
        // usr::read_all appends a trailing NUL terminator on success; pop it for exact binary length.
        if (usr::read_all(ring, path, out) && out.size() > 1u) {
            out.pop();
            return true;
        }
    }

    out.clear();
    return false;
}

bool parse_iwl_firmware(FwImage& img) {
    clear_parsed_fields(img);

    const size_t size = img.raw.size();
    if (size < 8u) return false;

    const auto* buf = reinterpret_cast<const uint8_t*>(img.raw.data());
    const uint32_t word0 = read_le32(buf + 0u);
    const uint32_t word1 = read_le32(buf + 4u);

    if (word0 == 0u && word1 == kIwlTlvMagic) {
        return parse_tlv_firmware(img, buf, size);
    }
    return parse_legacy_firmware(img, buf, size);
}

namespace {

bool try_load_with_prefix(abi::IoRing& ring, const ChipInfo& chip,
                          const char* fw_prefix, const char* pnvm_prefix,
                          FwImage& out) {
    if (!fw_prefix || fw_prefix[0] == '\0') return false;

    char name[96];
    for (int api = static_cast<int>(chip.api_max); api >= static_cast<int>(chip.api_min); --api) {
        const uint32_t uapi = static_cast<uint32_t>(api);

        // Build "<fw_prefix><api>.ucode"
        size_t p = cstr_copy(name, sizeof(name), fw_prefix);
        p = cstr_append_u32(name, sizeof(name), p, uapi);
        (void)cstr_append(name, sizeof(name), p, ".ucode");

        bool loaded = load_fw_file(ring, name, out.raw);

        // Linux 6.16+ MLD core-numbered fallback: "<fw_prefix>c<core>.ucode"
        if (!loaded && chip.family == Family::kMld && uapi >= 100u) {
            p = cstr_copy(name, sizeof(name), fw_prefix);
            p = cstr_append(name, sizeof(name), p, "c");
            p = cstr_append_u32(name, sizeof(name), p, uapi);
            (void)cstr_append(name, sizeof(name), p, ".ucode");
            loaded = load_fw_file(ring, name, out.raw);
        }

        if (!loaded) continue;

        (void)cstr_copy(out.filename, sizeof(out.filename), name);
        out.api_ver = uapi;

        if (parse_iwl_firmware(out)) {
            // Optional external PNVM image for Gen 3/4 (AX210/AX211/BE200/BE201/BE211)
            if (pnvm_prefix && pnvm_prefix[0] != '\0') {
                char pnvm_name[96];
                size_t q = cstr_copy(pnvm_name, sizeof(pnvm_name), pnvm_prefix);
                (void)cstr_append(pnvm_name, sizeof(pnvm_name), q, ".pnvm");
                usr::Vec<char> ext_pnvm;
                if (load_fw_file(ring, pnvm_name, ext_pnvm)) {
                    out.pnvm_raw.swap(ext_pnvm);
                }
            }
            return true;
        }

        out.reset();
    }

    out.reset();
    return false;
}

} // namespace

bool load_iwl_firmware(abi::IoRing& ring, const ChipInfo& chip, FwImage& out,
                       uint32_t hw_rev, uint32_t hw_rf_id) {
    out.reset();
    if (!chip.fw_prefix || chip.fw_prefix[0] == '\0') return false;

    // Exact filename mode (ipw2100 / ipw2200)
    if (chip.api_min == 0u && chip.api_max == 0u) {
        if (!load_fw_file(ring, chip.fw_prefix, out.raw)) {
            out.reset();
            return false;
        }
        (void)cstr_copy(out.filename, sizeof(out.filename), chip.fw_prefix);
        out.api_ver = 0u;
        return true;
    }

    if (chip.api_max < chip.api_min) return false;

    char resolved_fw[64];
    char resolved_pnvm[64];
    if (resolve_fw_prefix(chip, hw_rev, hw_rf_id,
                          resolved_fw, sizeof(resolved_fw),
                          resolved_pnvm, sizeof(resolved_pnvm)) &&
        !cstr_eq(resolved_fw, chip.fw_prefix)) {
        const char* pnvm = (resolved_pnvm[0] != '\0') ? resolved_pnvm : nullptr;
        if (try_load_with_prefix(ring, chip, resolved_fw, pnvm, out)) {
            return true;
        }
    }

    return try_load_with_prefix(ring, chip, chip.fw_prefix, chip.pnvm_prefix, out);
}

} // namespace net::iwl
