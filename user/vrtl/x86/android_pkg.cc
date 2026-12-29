// vrtl: Android boot.img (v0-v4) and APK (ZIP + Deflate + AXML AndroidManifest) parser
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "android_pkg.h"

#if defined(__linux__)
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#else
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"
#endif

#include <algorithm>
#include <string_view>

namespace vrtl {

namespace {

inline uint16_t rd16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t rd32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

inline size_t align_up(size_t v, size_t a) {
    return (v + a - 1u) & ~(a - 1u);
}

std::string cstr_bounded(const uint8_t* p, size_t max_len) {
    size_t n = 0;
    while (n < max_len && p[n] != 0) ++n;
    return std::string(reinterpret_cast<const char*>(p), n);
}

// --- RFC 1951 raw DEFLATE ---

struct BitReader {
    const uint8_t* src;
    size_t len;
    size_t pos = 0;
    uint32_t buf = 0;
    int bits = 0;

    bool need(int n) {
        while (bits < n) {
            if (pos >= len) return false;
            buf |= static_cast<uint32_t>(src[pos++]) << bits;
            bits += 8;
        }
        return true;
    }

    bool read(int n, uint32_t& out) {
        if (n == 0) return out = 0, true;
        if (!need(n)) return false;
        out = buf & ((1u << n) - 1u);
        buf >>= n;
        bits -= n;
        return true;
    }

    void align_byte() {
        // Rewind any already-buffered whole bytes back into the byte stream so stored
        // DEFLATE blocks (RFC 1951 sec 3.2.4) read LEN/NLEN immediately after the pad bits.
        const int drop = bits & 7;
        buf >>= drop;
        bits -= drop;
        pos -= static_cast<size_t>(bits >> 3);
        buf = 0;
        bits = 0;
    }
};

struct HuffTable {
    static constexpr int kMaxBits = 15;
    uint16_t count[kMaxBits + 1]{};
    uint16_t symbol[288]{};
    int max_bits = 0;

    bool build(const uint8_t* lens, int n) {
        memset(count, 0, sizeof(count));
        max_bits = 0;
        for (int i = 0; i < n; ++i) {
            if (lens[i] > kMaxBits) return false;
            if (lens[i]) {
                ++count[lens[i]];
                if (lens[i] > max_bits) max_bits = lens[i];
            }
        }
        if (max_bits == 0) return true;
        int left = 1;
        for (int b = 1; b <= kMaxBits; ++b) {
            left <<= 1;
            left -= count[b];
            if (left < 0) return false;
        }
        uint16_t offs[kMaxBits + 1]{};
        for (int b = 1; b < kMaxBits; ++b) offs[b + 1] = static_cast<uint16_t>(offs[b] + count[b]);
        for (int i = 0; i < n; ++i) {
            if (lens[i]) symbol[offs[lens[i]]++] = static_cast<uint16_t>(i);
        }
        return true;
    }

    bool decode(BitReader& br, uint16_t& out) const {
        int code = 0, first = 0, index = 0;
        for (int len = 1; len <= max_bits; ++len) {
            uint32_t bit = 0;
            if (!br.read(1, bit)) return false;
            code |= static_cast<int>(bit);
            const int c = count[len];
            if (code - c < first) {
                out = symbol[index + (code - first)];
                return true;
            }
            index += c;
            first = (first + c) << 1;
            code <<= 1;
        }
        return false;
    }
};

bool decode_huff_block(BitReader& br, const HuffTable& lit, const HuffTable& dist, std::vector<uint8_t>& dst, size_t max_out) {
    static constexpr uint16_t kLenBase[29] = {
        3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
        35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    static constexpr uint8_t kLenExtra[29] = {
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
        3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    static constexpr uint16_t kDistBase[30] = {
        1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
        257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
    static constexpr uint8_t kDistExtra[30] = {
        0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
        7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};

    for (;;) {
        uint16_t sym = 0;
        if (!lit.decode(br, sym)) return false;
        if (sym < 256u) {
            if (dst.size() >= max_out) return false;
            dst.push_back(static_cast<uint8_t>(sym));
        } else if (sym == 256u) {
            return true;
        } else if (sym <= 285u) {
            const uint32_t li = sym - 257u;
            uint32_t extra = 0;
            if (!br.read(kLenExtra[li], extra)) return false;
            const size_t match_len = kLenBase[li] + extra;
            uint16_t dsym = 0;
            if (!dist.decode(br, dsym) || dsym >= 30u) return false;
            uint32_t dextra = 0;
            if (!br.read(kDistExtra[dsym], dextra)) return false;
            const size_t match_dist = kDistBase[dsym] + dextra;
            if (match_dist == 0 || match_dist > dst.size() || dst.size() + match_len > max_out) return false;
            for (size_t i = 0; i < match_len; ++i) dst.push_back(dst[dst.size() - match_dist]);
        } else {
            return false;
        }
    }
}

// --- Android Binary XML (AXML / ResXMLTree) ---

constexpr uint16_t kResStringPoolType = 0x0001u;
constexpr uint16_t kResXmlType = 0x0003u;
constexpr uint16_t kResXmlStartElement = 0x0102u;
constexpr uint16_t kResXmlEndElement = 0x0103u;
constexpr uint32_t kStringPoolUtf8Flag = 1u << 8;

void append_utf8(std::string& out, uint32_t cp) {
    if (cp < 0x80u) {
        out.push_back(static_cast<char>(cp));
    } else if (cp < 0x800u) {
        out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp < 0x10000u) {
        out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else {
        out.push_back(static_cast<char>(0xF0u | (cp >> 18)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    }
}

bool parse_string_pool(const uint8_t* chunk, size_t chunk_size, std::vector<std::string>& pool) {
    static constexpr size_t kMaxPoolBytes = 16u << 20;
    if (chunk_size < 28u) return false;
    const uint32_t str_count = rd32(chunk + 8);
    const uint32_t flags = rd32(chunk + 16);
    const uint32_t strings_start = rd32(chunk + 20);
    if (str_count > 131072u || strings_start > chunk_size) return false;
    if (strings_start < 28u || static_cast<size_t>(str_count) > (strings_start - 28u) / 4u) return false;
    const bool is_utf8 = (flags & kStringPoolUtf8Flag) != 0u;
    pool.clear();
    pool.reserve(str_count);
    size_t total_bytes = 0;
    for (uint32_t i = 0; i < str_count; ++i) {
        const uint32_t off = rd32(chunk + 28u + static_cast<size_t>(i) * 4u);
        if (off > chunk_size - strings_start) {
            pool.emplace_back();
            continue;
        }
        size_t at = static_cast<size_t>(strings_start) + off;
        if (at >= chunk_size) {
            pool.emplace_back();
            continue;
        }
        std::string s;
        if (is_utf8) {
            // Skip UTF-16 char length (1 or 2 bytes)
            if (at >= chunk_size) { pool.emplace_back(); continue; }
            if (chunk[at++] & 0x80u) { if (at >= chunk_size) { pool.emplace_back(); continue; } ++at; }
            // Read UTF-8 byte length (1 or 2 bytes)
            if (at >= chunk_size) { pool.emplace_back(); continue; }
            uint32_t blen = chunk[at++];
            if (blen & 0x80u) {
                if (at >= chunk_size) { pool.emplace_back(); continue; }
                blen = ((blen & 0x7Fu) << 8) | chunk[at++];
            }
            if (blen > chunk_size - at) blen = static_cast<uint32_t>(chunk_size - at);
            if (blen > kMaxPoolBytes - total_bytes) return false;
            s.assign(reinterpret_cast<const char*>(chunk + at), blen);
        } else {
            if (chunk_size - at < 2u) { pool.emplace_back(); continue; }
            uint32_t ulen = rd16(chunk + at);
            at += 2u;
            if (ulen & 0x8000u) {
                if (chunk_size - at < 2u) { pool.emplace_back(); continue; }
                ulen = ((ulen & 0x7FFFu) << 16) | rd16(chunk + at);
                at += 2u;
            }
            for (uint32_t k = 0; k < ulen && chunk_size - at >= 2u; ++k, at += 2u) {
                append_utf8(s, rd16(chunk + at));
                if (s.size() > kMaxPoolBytes - total_bytes) return false;
            }
        }
        total_bytes += s.size();
        pool.push_back(std::move(s));
    }
    return true;
}

std::string str_at(const std::vector<std::string>& pool, uint32_t idx) {
    return idx < pool.size() ? pool[idx] : std::string();
}

bool parse_axml_manifest(const uint8_t* buf, size_t size, ApkInfo& out) {
    if (size < 8u || rd16(buf) != kResXmlType) return false;
    const uint32_t total = rd32(buf + 4);
    const size_t end = total <= size ? total : size;
    size_t pos = rd16(buf + 2);
    if (pos < 8u || pos > end) return false;

    std::vector<std::string> pool;
    bool in_activity = false, in_intent_filter = false;
    bool saw_main_action = false, saw_launcher_cat = false;
    std::string cur_activity;

    while (end - pos >= 8u) {
        const uint16_t type = rd16(buf + pos);
        const uint16_t hdr_size = rd16(buf + pos + 2);
        const uint32_t chunk_size = rd32(buf + pos + 4);
        if (chunk_size < 8u || hdr_size < 8u || chunk_size > end - pos) break;

        if (type == kResStringPoolType) {
            (void)parse_string_pool(buf + pos, chunk_size, pool);
        } else if (type == kResXmlStartElement && chunk_size >= 36u && hdr_size <= chunk_size) {
            const uint32_t name_idx = rd32(buf + pos + 20);
            const uint16_t attr_start = rd16(buf + pos + 24);
            const uint16_t attr_size = rd16(buf + pos + 26);
            const uint16_t attr_count = rd16(buf + pos + 28);
            const std::string tag = str_at(pool, name_idx);

            const size_t chunk_end = pos + chunk_size;
            const size_t attrs_base = pos + 16u + attr_start;
            auto each_attr = [&](auto&& fn) {
                if (attr_size < 20u || attrs_base > chunk_end) return;
                for (uint16_t i = 0; i < attr_count; ++i) {
                    const size_t off_i = static_cast<size_t>(i) * attr_size;
                    if (off_i > chunk_end - attrs_base || chunk_end - (attrs_base + off_i) < 20u) break;
                    const size_t a = attrs_base + off_i;
                    const uint32_t aname = rd32(buf + a + 4);
                    const uint32_t raw_str = rd32(buf + a + 8);
                    const uint8_t vtype = buf[a + 15];
                    const uint32_t vdata = rd32(buf + a + 16);
                    fn(str_at(pool, aname), raw_str, vtype, vdata);
                }
            };

            if (tag == "manifest") {
                each_attr([&](const std::string& an, uint32_t raw, uint8_t vt, uint32_t vd) {
                    if (an == "package") out.package = raw < pool.size() ? pool[raw] : (vt == 3u ? str_at(pool, vd) : "");
                    else if (an == "versionName") out.version_name = raw < pool.size() ? pool[raw] : (vt == 3u ? str_at(pool, vd) : "");
                    else if (an == "versionCode" && (vt == 0x10u || vt == 0x11u)) out.version_code = vd;
                });
            } else if (tag == "uses-sdk") {
                each_attr([&](const std::string& an, uint32_t /*raw*/, uint8_t vt, uint32_t vd) {
                    if (an == "minSdkVersion" && (vt == 0x10u || vt == 0x11u)) out.min_sdk = vd;
                    else if (an == "targetSdkVersion" && (vt == 0x10u || vt == 0x11u)) out.target_sdk = vd;
                });
            } else if (tag == "activity" || tag == "activity-alias") {
                in_activity = true;
                cur_activity.clear();
                each_attr([&](const std::string& an, uint32_t raw, uint8_t vt, uint32_t vd) {
                    if (an == "name" || (tag == "activity-alias" && an == "targetActivity" && cur_activity.empty())) {
                        const std::string v = raw < pool.size() ? pool[raw] : (vt == 3u ? str_at(pool, vd) : "");
                        if (!v.empty()) cur_activity = v;
                    }
                });
            } else if (tag == "intent-filter" && in_activity) {
                in_intent_filter = true;
                saw_main_action = false;
                saw_launcher_cat = false;
            } else if (tag == "action" && in_intent_filter) {
                each_attr([&](const std::string& an, uint32_t raw, uint8_t vt, uint32_t vd) {
                    if (an == "name") {
                        const std::string v = raw < pool.size() ? pool[raw] : (vt == 3u ? str_at(pool, vd) : "");
                        if (v == "android.intent.action.MAIN") saw_main_action = true;
                    }
                });
            } else if (tag == "category" && in_intent_filter) {
                each_attr([&](const std::string& an, uint32_t raw, uint8_t vt, uint32_t vd) {
                    if (an == "name") {
                        const std::string v = raw < pool.size() ? pool[raw] : (vt == 3u ? str_at(pool, vd) : "");
                        if (v == "android.intent.category.LAUNCHER") saw_launcher_cat = true;
                    }
                });
            }
        } else if (type == kResXmlEndElement && chunk_size >= 24u) {
            const std::string tag = str_at(pool, rd32(buf + pos + 20));
            if (tag == "intent-filter" && in_intent_filter) {
                if (saw_main_action && saw_launcher_cat && out.launch_activity.empty() && !cur_activity.empty()) {
                    if (!out.package.empty() && cur_activity[0] == '.') {
                        out.launch_activity = out.package + "/" + cur_activity;
                    } else if (!out.package.empty() && cur_activity.find('.') == std::string::npos) {
                        out.launch_activity = out.package + "/." + cur_activity;
                    } else if (!out.package.empty()) {
                        out.launch_activity = out.package + "/" + cur_activity;
                    } else {
                        out.launch_activity = cur_activity;
                    }
                }
                in_intent_filter = false;
            } else if (tag == "activity" || tag == "activity-alias") {
                in_activity = false;
                in_intent_filter = false;
                cur_activity.clear();
            }
        }
        pos += chunk_size;
    }
    return !out.package.empty();
}

} // namespace

bool parse_android_boot_img(const uint8_t* data, size_t size, AndroidBootImg& out) {
    out = {};
    if (!data || size < 64u || memcmp(data, "ANDROID!", 8) != 0) return false;
    const uint32_t hdr_ver = rd32(data + 40);
    if (hdr_ver > 4u) return false;
    out.header_version = hdr_ver;

    size_t page_size = 4096u;
    size_t kernel_size = 0, ramdisk_size = 0;
    if (hdr_ver <= 2u) {
        if (size < 1632u) return false;
        kernel_size = rd32(data + 8);
        ramdisk_size = rd32(data + 16);
        page_size = rd32(data + 36);
        if (page_size < 2048u || page_size > 65536u || (page_size & (page_size - 1u)) != 0u) return false;
        out.os_version = rd32(data + 44);
        out.cmdline = cstr_bounded(data + 64, 512u);
        const std::string extra = cstr_bounded(data + 608, 1024u);
        if (!extra.empty()) {
            if (!out.cmdline.empty()) out.cmdline.push_back(' ');
            out.cmdline += extra;
        }
    } else {
        if (size < 1580u) return false;
        kernel_size = rd32(data + 8);
        ramdisk_size = rd32(data + 12);
        out.os_version = rd32(data + 16);
        page_size = 4096u;
        out.cmdline = cstr_bounded(data + 44, 1536u);
    }

    if (kernel_size == 0 || kernel_size > size) return false;
    const size_t kernel_off = page_size;
    if (kernel_off > size || kernel_size > size - kernel_off) return false;
    const size_t ramdisk_off = align_up(kernel_off + kernel_size, page_size);
    if (ramdisk_size > 0 && (ramdisk_off > size || ramdisk_size > size - ramdisk_off)) return false;

    out.page_size = static_cast<uint32_t>(page_size);
    out.kernel = data + kernel_off;
    out.kernel_size = kernel_size;
    out.ramdisk = ramdisk_size ? (data + ramdisk_off) : nullptr;
    out.ramdisk_size = ramdisk_size;
    return true;
}

bool inflate_raw(const uint8_t* src, size_t src_len, std::vector<uint8_t>& dst, size_t max_out) {
    dst.clear();
    BitReader br{src, src_len};
    uint32_t bfinal = 0;
    do {
        uint32_t btype = 0;
        if (!br.read(1, bfinal) || !br.read(2, btype)) return false;
        if (btype == 0u) {
            br.align_byte();
            if (br.len - br.pos < 4u) return false;
            const uint16_t len = rd16(br.src + br.pos);
            const uint16_t nlen = rd16(br.src + br.pos + 2);
            br.pos += 4u;
            if ((len ^ nlen) != 0xFFFFu || len > br.len - br.pos || len > max_out - dst.size()) return false;
            dst.insert(dst.end(), br.src + br.pos, br.src + br.pos + len);
            br.pos += len;
        } else if (btype == 1u) {
            uint8_t lit_lens[288], dist_lens[30];
            for (int i = 0; i <= 143; ++i) lit_lens[i] = 8;
            for (int i = 144; i <= 255; ++i) lit_lens[i] = 9;
            for (int i = 256; i <= 279; ++i) lit_lens[i] = 7;
            for (int i = 280; i <= 287; ++i) lit_lens[i] = 8;
            memset(dist_lens, 5, sizeof(dist_lens));
            HuffTable lit, dist;
            if (!lit.build(lit_lens, 288) || !dist.build(dist_lens, 30)) return false;
            if (!decode_huff_block(br, lit, dist, dst, max_out)) return false;
        } else if (btype == 2u) {
            uint32_t hlit = 0, hdist = 0, hclen = 0;
            if (!br.read(5, hlit) || !br.read(5, hdist) || !br.read(4, hclen)) return false;
            hlit += 257u;
            hdist += 1u;
            hclen += 4u;
            if (hlit > 286u || hdist > 30u) return false;
            static constexpr uint8_t kOrder[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
            uint8_t clens[19]{};
            for (uint32_t i = 0; i < hclen; ++i) {
                uint32_t v = 0;
                if (!br.read(3, v)) return false;
                clens[kOrder[i]] = static_cast<uint8_t>(v);
            }
            HuffTable ct;
            if (!ct.build(clens, 19)) return false;
            uint8_t lens[286 + 30]{};
            const uint32_t total = hlit + hdist;
            for (uint32_t i = 0; i < total;) {
                uint16_t sym = 0;
                if (!ct.decode(br, sym)) return false;
                if (sym < 16u) {
                    lens[i++] = static_cast<uint8_t>(sym);
                } else {
                    uint8_t repeat_val = 0;
                    uint32_t repeat_cnt = 0;
                    if (sym == 16u) {
                        if (i == 0 || !br.read(2, repeat_cnt)) return false;
                        repeat_val = lens[i - 1u];
                        repeat_cnt += 3u;
                    } else if (sym == 17u) {
                        if (!br.read(3, repeat_cnt)) return false;
                        repeat_cnt += 3u;
                    } else if (sym == 18u) {
                        if (!br.read(7, repeat_cnt)) return false;
                        repeat_cnt += 11u;
                    } else {
                        return false;
                    }
                    if (i + repeat_cnt > total) return false;
                    for (uint32_t k = 0; k < repeat_cnt; ++k) lens[i++] = repeat_val;
                }
            }
            HuffTable lit, dist;
            if (!lit.build(lens, static_cast<int>(hlit)) || !dist.build(lens + hlit, static_cast<int>(hdist))) return false;
            if (!decode_huff_block(br, lit, dist, dst, max_out)) return false;
        } else {
            return false;
        }
    } while (!bfinal);
    return true;
}

bool inspect_apk(const uint8_t* data, size_t size, ApkInfo& out, std::string* err) {
    out = {};
    if (!data || size < 22u) {
        if (err) *err = "file too small to be a ZIP/APK";
        return false;
    }
    // Locate End of Central Directory (0x06054b50) within last 64 KiB + 22 bytes.
    const size_t min_eocd = size > 65557u ? size - 65557u : 0u;
    size_t eocd = size;
    for (size_t i = size - 22u;; --i) {
        if (rd32(data + i) == 0x06054B50u) {
            const uint16_t comment_len = rd16(data + i + 20);
            if (i + 22u + comment_len == size) {
                eocd = i;
                break;
            }
        }
        if (i == min_eocd) break;
    }
    if (eocd == size) {
        if (err) *err = "ZIP EOCD signature not found";
        return false;
    }
    const uint16_t entries = rd16(data + eocd + 10);
    const uint32_t cd_size = rd32(data + eocd + 12);
    const uint32_t cd_off = rd32(data + eocd + 16);
    if (cd_off > size || cd_size > size - cd_off) {
        if (err) *err = "ZIP central directory out of bounds";
        return false;
    }
    out.entry_count = entries;

    bool found_manifest = false;
    uint16_t man_method = 0;
    uint32_t man_comp_size = 0, man_uncomp_size = 0, man_lho = 0;

    size_t pos = cd_off;
    const size_t cd_end = static_cast<size_t>(cd_off) + cd_size;
    for (uint32_t i = 0; i < entries && pos + 46u <= cd_end; ++i) {
        if (rd32(data + pos) != 0x02014B50u) break;
        const uint16_t method = rd16(data + pos + 10);
        const uint32_t csize = rd32(data + pos + 20);
        const uint32_t usize = rd32(data + pos + 24);
        const uint16_t nlen = rd16(data + pos + 28);
        const uint16_t elen = rd16(data + pos + 30);
        const uint16_t clen = rd16(data + pos + 32);
        const uint32_t lho = rd32(data + pos + 42);
        if (pos + 46u + nlen + elen + clen > cd_end) break;

        const std::string_view name(reinterpret_cast<const char*>(data + pos + 46u), nlen);
        if (name == "AndroidManifest.xml") {
            found_manifest = true;
            man_method = method;
            man_comp_size = csize;
            man_uncomp_size = usize;
            man_lho = lho;
        } else if (name == "classes.dex") {
            out.has_dex = true;
        } else if (name.size() > 4u && name.substr(0, 4) == "lib/") {
            const size_t slash = name.find('/', 4u);
            if (slash != std::string_view::npos && slash > 4u && name.size() > 3u && name.substr(name.size() - 3u) == ".so") {
                const std::string abi(name.substr(4u, slash - 4u));
                if (std::find(out.abis.begin(), out.abis.end(), abi) == out.abis.end()) {
                    out.abis.push_back(abi);
                    if (abi == "x86_64") out.has_x86_64 = true;
                    else if (abi == "x86") out.has_x86 = true;
                    else if (abi == "arm64-v8a") out.has_arm64 = true;
                    else if (abi == "armeabi-v7a") out.has_armeabi = true;
                }
            }
        }
        pos += 46u + nlen + elen + clen;
    }

    if (!found_manifest) {
        if (err) *err = "AndroidManifest.xml not found in APK";
        return false;
    }
    if (man_lho > size || size - man_lho < 30u || rd32(data + man_lho) != 0x04034B50u) {
        if (err) *err = "invalid local file header for AndroidManifest.xml";
        return false;
    }
    const size_t lfh_nlen = rd16(data + man_lho + 26);
    const size_t lfh_elen = rd16(data + man_lho + 28);
    if (30u + lfh_nlen + lfh_elen > size - man_lho) {
        if (err) *err = "AndroidManifest.xml payload out of bounds";
        return false;
    }
    const size_t payload_off = static_cast<size_t>(man_lho) + 30u + lfh_nlen + lfh_elen;
    if (man_comp_size > size - payload_off) {
        if (err) *err = "AndroidManifest.xml payload out of bounds";
        return false;
    }

    std::vector<uint8_t> manifest_buf;
    const uint8_t* mdata = nullptr;
    size_t msize = 0;
    static constexpr size_t kMaxManifestOut = 16u << 20;
    if (man_method == 0u) {
        mdata = data + payload_off;
        msize = man_comp_size;
    } else if (man_method == 8u) {
        const size_t raw_limit = man_uncomp_size ? std::max<size_t>(man_uncomp_size, 4096u) : (4u << 20);
        const size_t limit = std::min<size_t>(raw_limit, kMaxManifestOut);
        if (!inflate_raw(data + payload_off, man_comp_size, manifest_buf, limit)) {
            if (err) *err = "failed to deflate AndroidManifest.xml";
            return false;
        }
        mdata = manifest_buf.data();
        msize = manifest_buf.size();
    } else {
        if (err) *err = "unsupported ZIP compression method for AndroidManifest.xml";
        return false;
    }

    if (!parse_axml_manifest(mdata, msize, out)) {
        if (err) *err = "failed to parse AndroidManifest.xml binary XML";
        return false;
    }
    return true;
}

bool inspect_apk_file(const char* path, ApkInfo& out, std::string* err) {
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        if (err) *err = strerror(errno);
        return false;
    }
    const off_t len = lseek(fd, 0, SEEK_END);
    if (len <= 0 || len > (256ll << 20)) {
        close(fd);
        if (err) *err = len < 0 ? strerror(errno) : "invalid APK size";
        return false;
    }
    if (lseek(fd, 0, SEEK_SET) != 0) {
        close(fd);
        if (err) *err = strerror(errno);
        return false;
    }
    std::vector<uint8_t> buf(static_cast<size_t>(len));
    size_t done = 0;
    while (done < buf.size()) {
        const ssize_t n = read(fd, buf.data() + done, buf.size() - done);
        if (n <= 0) {
            close(fd);
            if (err) *err = n < 0 ? strerror(errno) : "unexpected EOF";
            return false;
        }
        done += static_cast<size_t>(n);
    }
    close(fd);
    return inspect_apk(buf.data(), buf.size(), out, err);
}

} // namespace vrtl
