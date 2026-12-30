// LVM2 physical volume discovery, VG metadata parser, and virtual logical volume BlkDevs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "blk-srv/lvm2.h"

#include "abi/endian.h"
#include "blk-srv/raid.h"
#include "common/klog.h"
#include "common/mem.h"
#include "common/ring_client.h"
#include "common/vec.h"

namespace blk {
namespace {

constexpr uint32_t kLvmSectorSize = 512u;
constexpr uint32_t kInitialCrc    = 0xf597a6cfu;
constexpr uint32_t kMissingPv     = ~0u;
constexpr uint64_t kMaxMdaRead    = 4u * 1024u * 1024u; // 4 MiB safety cap on VG metadata text
constexpr uint32_t kRawLocnIgnored = 1u;

// --- Small freestanding helpers ---

uint32_t lvm_crc32(uint32_t initial, const uint8_t* buf, size_t size) {
    static constexpr uint32_t kCrcTab[16] = {
        0x00000000u, 0x1db71064u, 0x3b6e20c8u, 0x26d930acu,
        0x76dc4190u, 0x6b6b51f4u, 0x4db26158u, 0x5005713cu,
        0xedb88320u, 0xf00f9344u, 0xd6d6a3e8u, 0xcb61b38cu,
        0x9b64c2b0u, 0x86d3d2d4u, 0xa00ae278u, 0xbdbdf21cu,
    };
    uint32_t crc = initial;
    for (size_t i = 0; i < size; ++i) {
        crc ^= buf[i];
        crc = (crc >> 4) ^ kCrcTab[crc & 0xfu];
        crc = (crc >> 4) ^ kCrcTab[crc & 0xfu];
    }
    return crc;
}

bool str_eq(const char* a, const char* b) {
    size_t i = 0;
    while (a[i] && b[i]) {
        if (a[i] != b[i]) return false;
        ++i;
    }
    return a[i] == b[i];
}

bool str_contains(const char* haystack, const char* needle) {
    const size_t nlen = usr::cstr_len(needle);
    if (nlen == 0) return true;
    const size_t hlen = usr::cstr_len(haystack);
    if (hlen < nlen) return false;
    for (size_t i = 0; i + nlen <= hlen; ++i) {
        if (__builtin_memcmp(haystack + i, needle, nlen) == 0) return true;
    }
    return false;
}

void copy_str(char* dst, size_t cap, const char* src, size_t len) {
    if (!cap) return;
    const size_t n = len < cap - 1u ? len : cap - 1u;
    if (n) __builtin_memcpy(dst, src, n);
    dst[n] = '\0';
}

// Strip hyphens from a PV UUID (binary header stores 32 raw chars; text metadata uses 6-4-4-4-4-4-6).
void normalize_uuid(const char* in, size_t in_len, char (&out)[33]) {
    size_t k = 0;
    for (size_t i = 0; i < in_len && k < 32u; ++i) {
        if (in[i] == '-') continue;
        out[k++] = in[i];
    }
    out[k] = '\0';
}

uint32_t pv_sector_size(const PvSource& pv) {
    uint32_t ss = pv.sector_size ? pv.sector_size : (pv.dev ? pv.dev->sector_size : 512u);
    if (ss != 512u && ss != 1024u && ss != 2048u && ss != 4096u) ss = 512u;
    return ss;
}

// Byte-addressed read/write over a PvSource (handles 512B, 2048B, and 4096B native sectors).
bool pv_io_bytes(abi::IoRing& ring, const PvSource& pv, bool write, uint64_t byte_off, uint8_t* buf, size_t len) {
    if (!pv.dev || !pv.dev->read_sector) return false;
    if (write && !pv.dev->write_sector) return false;
    if (len == 0) return true;

    const uint32_t ss = pv_sector_size(pv);
    const uint64_t total_bytes = pv.sector_count * ss;
    if (byte_off > total_bytes || len > total_bytes - byte_off) return false;

    const uint32_t max_copy = pv.dev->max_copy_bytes >= ss ? (pv.dev->max_copy_bytes & ~(ss - 1u)) : ss;
    uint8_t sec_buf[4096];

    size_t done = 0;
    while (done < len) {
        const uint64_t cur = byte_off + done;
        const uint64_t lba = pv.start_lba + cur / ss;
        const uint32_t off = static_cast<uint32_t>(cur % ss);
        const size_t left = len - done;

        // Aligned multi-sector fast path.
        if (off == 0 && left >= ss) {
            size_t chunk = left & ~static_cast<size_t>(ss - 1u);
            if (chunk > max_copy) chunk = max_copy;
            const bool ok = write
                ? pv.dev->write_sector(pv.dev, ring, lba, reinterpret_cast<const char*>(buf + done), chunk)
                : pv.dev->read_sector(pv.dev, ring, lba, reinterpret_cast<char*>(buf + done), chunk);
            if (!ok) return false;
            done += chunk;
            continue;
        }

        // Unaligned or partial native sector bounce path.
        const size_t take = (ss - off < left) ? static_cast<size_t>(ss - off) : left;
        if (!write || off != 0 || take < ss) {
            if (!pv.dev->read_sector(pv.dev, ring, lba, reinterpret_cast<char*>(sec_buf), ss)) return false;
        }
        if (write) {
            __builtin_memcpy(sec_buf + off, buf + done, take);
            if (!pv.dev->write_sector(pv.dev, ring, lba, reinterpret_cast<const char*>(sec_buf), ss)) return false;
        } else {
            __builtin_memcpy(buf + done, sec_buf + off, take);
        }
        done += take;
    }
    return true;
}

// --- On-disk PV / MDA discovery ---

struct MdaDesc {
    uint64_t offset = 0;
    uint64_t size = 0;
};

struct DiscoveredPv {
    PvSource src{};
    char     uuid[33]{};
    uint64_t device_size = 0;
    uint64_t pe_start = 0; // in 512-byte sectors (from data_area[0].offset / 512)
    MdaDesc  mdas[2]{};
    uint32_t mda_count = 0;
    uint64_t seqno = 0;    // of the metadata on it
};

bool probe_pv_label(abi::IoRing& ring, const PvSource& src, DiscoveredPv& out) {
    uint8_t sec[kLvmSectorSize];
    for (uint64_t s = 0; s < 4u; ++s) {
        if (!pv_io_bytes(ring, src, false, s * kLvmSectorSize, sec, kLvmSectorSize)) continue;
        if (__builtin_memcmp(sec, "LABELONE", 8) != 0) continue;
        if (abi::rd_le64(sec + 8) != s) continue;
        const uint32_t crc = abi::rd_le32(sec + 16);
        if (lvm_crc32(kInitialCrc, sec + 20, kLvmSectorSize - 20u) != crc) continue;
        const uint32_t pv_off = abi::rd_le32(sec + 20);
        if (__builtin_memcmp(sec + 24, "LVM2 001", 8) != 0) continue;
        if (pv_off < 32u || pv_off > kLvmSectorSize - 40u) continue;

        out = DiscoveredPv{};
        out.src = src;
        normalize_uuid(reinterpret_cast<const char*>(sec + pv_off), 32u, out.uuid);
        out.device_size = abi::rd_le64(sec + pv_off + 32u);

        // Parse null-terminated data_areas[] list of {offset, size} pairs.
        uint32_t pos = pv_off + 40u;
        bool got_data = false;
        while (pos + 16u <= kLvmSectorSize) {
            const uint64_t off = abi::rd_le64(sec + pos);
            const uint64_t sz  = abi::rd_le64(sec + pos + 8u);
            pos += 16u;
            if (off == 0 && sz == 0) break;
            if (!got_data) {
                out.pe_start = off / kLvmSectorSize;
                got_data = true;
            }
        }

        // Parse null-terminated metadata_areas[] list of {offset, size} pairs.
        while (pos + 16u <= kLvmSectorSize) {
            const uint64_t off = abi::rd_le64(sec + pos);
            const uint64_t sz  = abi::rd_le64(sec + pos + 8u);
            pos += 16u;
            if (off == 0 && sz == 0) break;
            if (out.mda_count < 2u && sz >= kLvmSectorSize) {
                out.mdas[out.mda_count++] = MdaDesc{off, sz};
            }
        }
        return true;
    }
    return false;
}

bool read_mda_text(abi::IoRing& ring, const PvSource& src, const MdaDesc& mda, usr::Vec<char>& out_text) {
    static constexpr uint8_t kMdaMagic[16] = {
        0x20, 'L', 'V', 'M', '2', 0x20, 'x', '[', '5', 'A', '%', 'r', '0', 'N', '*', '>'
    };

    uint8_t hdr[kLvmSectorSize];
    if (!pv_io_bytes(ring, src, false, mda.offset, hdr, kLvmSectorSize)) return false;
    const uint32_t hdr_crc = abi::rd_le32(hdr);
    if (lvm_crc32(kInitialCrc, hdr + 4, kLvmSectorSize - 4u) != hdr_crc) return false;
    if (__builtin_memcmp(hdr + 4, kMdaMagic, 16) != 0) return false;
    if (abi::rd_le32(hdr + 20) != 1u) return false;

    const uint64_t mda_size = abi::rd_le64(hdr + 32);
    if (mda_size < kLvmSectorSize * 2u) return false;

    // Scan raw_locns[] (24 bytes each, starting at offset 40) for the first active, valid metadata entry.
    for (uint32_t pos = 40u; pos + 24u <= kLvmSectorSize; pos += 24u) {
        const uint64_t r_off  = abi::rd_le64(hdr + pos);
        const uint64_t r_size = abi::rd_le64(hdr + pos + 8u);
        const uint32_t r_crc  = abi::rd_le32(hdr + pos + 16u);
        const uint32_t r_flg  = abi::rd_le32(hdr + pos + 20u);
        if (r_off == 0 && r_size == 0) break;
        if ((r_flg & kRawLocnIgnored) != 0) continue;
        if (r_off < kLvmSectorSize || r_off >= mda_size) continue;
        if (r_size == 0 || r_size > mda_size - kLvmSectorSize || r_size > kMaxMdaRead) continue;

        out_text.clear();
        if (!out_text.resize(static_cast<size_t>(r_size) + 1u)) return false;
        auto* dst = reinterpret_cast<uint8_t*>(out_text.data());

        if (r_size <= mda_size - r_off) {
            if (!pv_io_bytes(ring, src, false, mda.offset + r_off, dst, static_cast<size_t>(r_size))) continue;
        } else {
            // Circular wrap-around back to byte 512 of the MDA.
            const size_t part1 = static_cast<size_t>(mda_size - r_off);
            const size_t part2 = static_cast<size_t>(r_size) - part1;
            if (!pv_io_bytes(ring, src, false, mda.offset + r_off, dst, part1)) continue;
            if (!pv_io_bytes(ring, src, false, mda.offset + kLvmSectorSize, dst + part1, part2)) continue;
        }
        out_text[static_cast<size_t>(r_size)] = '\0';

        if (lvm_crc32(kInitialCrc, dst, static_cast<size_t>(r_size)) != r_crc) continue;
        return true;
    }
    return false;
}

// --- LVM2 text metadata recursive-descent parser ---

enum class SegType : uint8_t {
    Linear,
    Striped,
    Raid0,
    Raid1,
    Raid5,
};

enum class Raid5Layout : uint8_t {
    LeftSymmetric,   // raid5, raid5_ls (default)
    LeftAsymmetric,  // raid5_la
    RightSymmetric,  // raid5_rs
    RightAsymmetric, // raid5_ra
};

struct ParsedPv {
    char     name[48]{};
    char     id[48]{}; // as in the text
    char     uuid[33]{};
    uint64_t pe_start = 0;
    uint64_t pe_count = 0;
    bool     has_pe_start = false;
    bool     missing = false; // its data is old, or was when the group was last changed
    bool     apart = false; // it was in use without the others, and they without it
};

struct ParsedLegRef {
    char     target[64]{};
    uint64_t offset = 0;
};

struct ParsedSeg {
    uint64_t    start_extent = 0;
    uint64_t    extent_count = 0;
    SegType     type = SegType::Linear;
    Raid5Layout raid5_layout = Raid5Layout::LeftSymmetric;
    uint32_t    stripe_count = 0;
    uint32_t    stripe_size = 0;
    uint32_t    device_count = 0;
    uint32_t    region_size = 0; // sectors
    uint32_t    leg_off = 0;
    uint32_t    leg_cnt = 0;
    uint32_t    meta_off = 0; // the metadata of each leg
    uint32_t    meta_cnt = 0;
    char        mirror_log[64]{};
    bool        mirror = false; // of dm-mirror
    bool        moved = false;  // data does not begin at the start of the legs
    bool        supported = false;
};

struct ParsedLv {
    char     name[64]{};
    uint32_t seg_off = 0;
    uint32_t seg_cnt = 0;
    bool     has_status = false;
    bool     visible = true;
    bool     rebuild = false;
};

struct ParsedVg {
    char     name[48]{};
    char     id[48]{};
    uint64_t seqno = 0;
    uint64_t extent_size = 0;
    usr::Vec<ParsedPv>     pvs{};
    usr::Vec<ParsedLv>     lvs{};
    usr::Vec<ParsedSeg>    segs{};
    usr::Vec<ParsedLegRef> leg_refs{};
    usr::Vec<ParsedLegRef> meta_refs{};
};

enum class TokKind : uint8_t {
    Eof,
    Ident,
    String,
    Int,
    LBrace,
    RBrace,
    LBracket,
    RBracket,
    Equal,
    Comma,
};

struct Token {
    TokKind     kind = TokKind::Eof;
    const char* ptr = nullptr;
    size_t      len = 0;
    uint64_t    num = 0;
};

class Parser {
public:
    Parser(const char* text, size_t len) : s_(text), len_(len) { advance(); }

    bool parse_vg(ParsedVg& vg) {
        // Locate the top-level `<vg_name> { ... }` block, skipping any top-level scalars.
        while (tok_.kind != TokKind::Eof) {
            if (tok_.kind != TokKind::Ident) {
                advance();
                continue;
            }
            const Token name_tok = tok_;
            advance();
            if (tok_.kind == TokKind::LBrace) {
                copy_str(vg.name, sizeof(vg.name), name_tok.ptr, name_tok.len);
                advance(); // '{'
                return parse_vg_body(vg);
            }
            if (tok_.kind == TokKind::Equal) {
                advance();
                skip_value();
            }
        }
        return false;
    }

private:
    static bool is_space(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }
    static bool is_digit(char c) { return c >= '0' && c <= '9'; }
    static bool is_ident_char(char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
               (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.' || c == '+';
    }

    bool tok_eq(const char* lit) const {
        const size_t n = usr::cstr_len(lit);
        return tok_.len == n && __builtin_memcmp(tok_.ptr, lit, n) == 0;
    }

    void advance() {
        // Skip whitespace and `# ...` comments.
        while (pos_ < len_) {
            if (is_space(s_[pos_])) {
                ++pos_;
            } else if (s_[pos_] == '#') {
                while (pos_ < len_ && s_[pos_] != '\n') ++pos_;
            } else {
                break;
            }
        }
        if (pos_ >= len_ || s_[pos_] == '\0') {
            tok_ = Token{TokKind::Eof, s_ + pos_, 0, 0};
            return;
        }
        const char c = s_[pos_];
        switch (c) {
        case '{': tok_ = Token{TokKind::LBrace,   s_ + pos_, 1, 0}; ++pos_; return;
        case '}': tok_ = Token{TokKind::RBrace,   s_ + pos_, 1, 0}; ++pos_; return;
        case '[': tok_ = Token{TokKind::LBracket, s_ + pos_, 1, 0}; ++pos_; return;
        case ']': tok_ = Token{TokKind::RBracket, s_ + pos_, 1, 0}; ++pos_; return;
        case '=': tok_ = Token{TokKind::Equal,    s_ + pos_, 1, 0}; ++pos_; return;
        case ',': tok_ = Token{TokKind::Comma,    s_ + pos_, 1, 0}; ++pos_; return;
        default: break;
        }
        if (c == '"') {
            ++pos_;
            const size_t start = pos_;
            while (pos_ < len_ && s_[pos_] != '"' && s_[pos_] != '\0') {
                if (s_[pos_] == '\\' && pos_ + 1u < len_) pos_ += 2u;
                else ++pos_;
            }
            const size_t slen = pos_ - start;
            if (pos_ < len_ && s_[pos_] == '"') ++pos_;
            tok_ = Token{TokKind::String, s_ + start, slen, 0};
            return;
        }
        if (is_ident_char(c)) {
            const size_t start = pos_;
            while (pos_ < len_ && is_ident_char(s_[pos_])) ++pos_;
            const size_t tlen = pos_ - start;
            // Pure unsigned decimal integer -> TokKind::Int.
            bool all_digits = true;
            uint64_t val = 0;
            for (size_t i = 0; i < tlen; ++i) {
                const char ch = s_[start + i];
                if (!is_digit(ch)) {
                    all_digits = false;
                    break;
                }
                val = val * 10u + static_cast<uint64_t>(ch - '0');
            }
            if (all_digits && tlen > 0) {
                tok_ = Token{TokKind::Int, s_ + start, tlen, val};
            } else {
                tok_ = Token{TokKind::Ident, s_ + start, tlen, 0};
            }
            return;
        }
        // Unexpected character: skip and try next.
        ++pos_;
        advance();
    }

    void skip_block() {
        if (tok_.kind != TokKind::LBrace) return;
        int depth = 1;
        advance();
        while (tok_.kind != TokKind::Eof && depth > 0) {
            if (tok_.kind == TokKind::LBrace) ++depth;
            else if (tok_.kind == TokKind::RBrace) --depth;
            advance();
        }
    }

    void skip_list() {
        if (tok_.kind != TokKind::LBracket) return;
        int depth = 1;
        advance();
        while (tok_.kind != TokKind::Eof && depth > 0) {
            if (tok_.kind == TokKind::LBracket) ++depth;
            else if (tok_.kind == TokKind::RBracket) --depth;
            advance();
        }
    }

    void skip_value() {
        if (tok_.kind == TokKind::LBracket) skip_list();
        else if (tok_.kind == TokKind::LBrace) skip_block();
        else if (tok_.kind != TokKind::Eof) advance();
    }

    bool parse_vg_body(ParsedVg& vg) {
        while (tok_.kind != TokKind::Eof && tok_.kind != TokKind::RBrace) {
            if (tok_.kind != TokKind::Ident) {
                advance();
                continue;
            }
            if (tok_eq("id")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::String) {
                        copy_str(vg.id, sizeof(vg.id), tok_.ptr, tok_.len);
                        advance();
                    } else {
                        skip_value();
                    }
                }
            } else if (tok_eq("seqno")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::Int) { vg.seqno = tok_.num; advance(); }
                    else skip_value();
                }
            } else if (tok_eq("extent_size")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::Int) { vg.extent_size = tok_.num; advance(); }
                    else skip_value();
                }
            } else if (tok_eq("physical_volumes")) {
                advance();
                if (tok_.kind == TokKind::LBrace) {
                    advance();
                    parse_physical_volumes(vg);
                }
            } else if (tok_eq("logical_volumes")) {
                advance();
                if (tok_.kind == TokKind::LBrace) {
                    advance();
                    parse_logical_volumes(vg);
                }
            } else {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    skip_value();
                } else if (tok_.kind == TokKind::LBrace) {
                    skip_block();
                }
            }
        }
        if (tok_.kind == TokKind::RBrace) advance();
        return vg.name[0] != '\0' && vg.extent_size > 0;
    }

    void parse_physical_volumes(ParsedVg& vg) {
        while (tok_.kind != TokKind::Eof && tok_.kind != TokKind::RBrace) {
            if (tok_.kind != TokKind::Ident) {
                advance();
                continue;
            }
            ParsedPv pv{};
            copy_str(pv.name, sizeof(pv.name), tok_.ptr, tok_.len);
            advance();
            if (tok_.kind != TokKind::LBrace) {
                if (tok_.kind == TokKind::Equal) { advance(); skip_value(); }
                continue;
            }
            advance(); // '{'
            while (tok_.kind != TokKind::Eof && tok_.kind != TokKind::RBrace) {
                if (tok_.kind != TokKind::Ident) { advance(); continue; }
                if (tok_eq("id")) {
                    advance();
                    if (tok_.kind == TokKind::Equal) {
                        advance();
                        if (tok_.kind == TokKind::String) {
                            normalize_uuid(tok_.ptr, tok_.len, pv.uuid);
                            copy_str(pv.id, sizeof(pv.id), tok_.ptr, tok_.len);
                            advance();
                        } else {
                            skip_value();
                        }
                    }
                } else if (tok_eq("pe_start")) {
                    advance();
                    if (tok_.kind == TokKind::Equal) {
                        advance();
                        if (tok_.kind == TokKind::Int) {
                            pv.pe_start = tok_.num;
                            pv.has_pe_start = true;
                            advance();
                        } else {
                            skip_value();
                        }
                    }
                } else if (tok_eq("status") || tok_eq("flags")) {
                    advance();
                    if (tok_.kind == TokKind::Equal) advance();
                    if (tok_.kind != TokKind::LBracket) continue;
                    for (; tok_.kind != TokKind::Eof && tok_.kind != TokKind::RBracket; advance())
                        pv.missing |= tok_.kind == TokKind::String && tok_eq("MISSING");
                } else if (tok_eq("pe_count")) {
                    advance();
                    if (tok_.kind == TokKind::Equal) {
                        advance();
                        if (tok_.kind == TokKind::Int) { pv.pe_count = tok_.num; advance(); }
                        else skip_value();
                    }
                } else {
                    advance();
                    if (tok_.kind == TokKind::Equal) { advance(); skip_value(); }
                    else if (tok_.kind == TokKind::LBrace) skip_block();
                }
            }
            if (tok_.kind == TokKind::RBrace) advance();
            if (pv.name[0] && pv.uuid[0]) (void)vg.pvs.push(pv);
        }
        if (tok_.kind == TokKind::RBrace) advance();
    }

    void parse_logical_volumes(ParsedVg& vg) {
        while (tok_.kind != TokKind::Eof && tok_.kind != TokKind::RBrace) {
            if (tok_.kind != TokKind::Ident) {
                advance();
                continue;
            }
            ParsedLv lv{};
            copy_str(lv.name, sizeof(lv.name), tok_.ptr, tok_.len);
            lv.seg_off = static_cast<uint32_t>(vg.segs.size());
            advance();
            if (tok_.kind != TokKind::LBrace) {
                if (tok_.kind == TokKind::Equal) { advance(); skip_value(); }
                continue;
            }
            advance(); // '{'
            while (tok_.kind != TokKind::Eof && tok_.kind != TokKind::RBrace) {
                if (tok_.kind != TokKind::Ident) { advance(); continue; }
                if (tok_eq("status")) {
                    advance();
                    if (tok_.kind == TokKind::Equal) {
                        advance();
                        if (tok_.kind == TokKind::LBracket) {
                            lv.has_status = true;
                            lv.visible = false;
                            advance();
                            while (tok_.kind != TokKind::Eof && tok_.kind != TokKind::RBracket) {
                                if (tok_.kind == TokKind::String && tok_eq("VISIBLE")) lv.visible = true;
                                if (tok_.kind == TokKind::String && tok_eq("REBUILD")) lv.rebuild = true;
                                advance();
                            }
                            if (tok_.kind == TokKind::RBracket) advance();
                        } else {
                            skip_value();
                        }
                    }
                } else if (tok_.len >= 7u && __builtin_memcmp(tok_.ptr, "segment", 7) == 0 &&
                           !tok_eq("segment_count")) {
                    advance();
                    if (tok_.kind == TokKind::LBrace) {
                        advance();
                        ParsedSeg seg{};
                        parse_segment(vg, seg);
                        (void)vg.segs.push(seg);
                    } else if (tok_.kind == TokKind::Equal) {
                        advance();
                        skip_value();
                    }
                } else {
                    advance();
                    if (tok_.kind == TokKind::Equal) { advance(); skip_value(); }
                    else if (tok_.kind == TokKind::LBrace) skip_block();
                }
            }
            if (tok_.kind == TokKind::RBrace) advance();
            lv.seg_cnt = static_cast<uint32_t>(vg.segs.size()) - lv.seg_off;
            if (lv.name[0]) (void)vg.lvs.push(lv);
        }
        if (tok_.kind == TokKind::RBrace) advance();
    }

    void parse_leg_list(ParsedVg& vg) {
        if (tok_.kind != TokKind::LBracket) {
            skip_value();
            return;
        }
        advance(); // '['
        while (tok_.kind != TokKind::Eof && tok_.kind != TokKind::RBracket) {
            if (tok_.kind == TokKind::Comma) {
                advance();
                continue;
            }
            if (tok_.kind == TokKind::String) {
                ParsedLegRef ref{};
                copy_str(ref.target, sizeof(ref.target), tok_.ptr, tok_.len);
                advance();
                if (tok_.kind == TokKind::Comma) advance();
                if (tok_.kind == TokKind::Int) {
                    ref.offset = tok_.num;
                    advance();
                }
                if (ref.target[0]) (void)(str_contains(ref.target, "_rmeta_") ? vg.meta_refs : vg.leg_refs).push(ref);
            } else {
                advance();
            }
        }
        if (tok_.kind == TokKind::RBracket) advance();
    }

    void parse_segment(ParsedVg& vg, ParsedSeg& seg) {
        seg.leg_off = static_cast<uint32_t>(vg.leg_refs.size());
        seg.meta_off = static_cast<uint32_t>(vg.meta_refs.size());
        char type_str[32]{};

        while (tok_.kind != TokKind::Eof && tok_.kind != TokKind::RBrace) {
            if (tok_.kind != TokKind::Ident) { advance(); continue; }
            if (tok_eq("start_extent")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::Int) { seg.start_extent = tok_.num; advance(); }
                    else skip_value();
                }
            } else if (tok_eq("extent_count")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::Int) { seg.extent_count = tok_.num; advance(); }
                    else skip_value();
                }
            } else if (tok_eq("type")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::String) {
                        copy_str(type_str, sizeof(type_str), tok_.ptr, tok_.len);
                        advance();
                    } else {
                        skip_value();
                    }
                }
            } else if (tok_eq("stripe_count")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::Int) { seg.stripe_count = static_cast<uint32_t>(tok_.num); advance(); }
                    else skip_value();
                }
            } else if (tok_eq("stripe_size")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::Int) { seg.stripe_size = static_cast<uint32_t>(tok_.num); advance(); }
                    else skip_value();
                }
            } else if (tok_eq("region_size") || tok_eq("data_offset")) {
                const bool region = tok_eq("region_size");
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::Int && region) seg.region_size = static_cast<uint32_t>(tok_.num);
                    if (tok_.kind == TokKind::Int && !region) seg.moved = tok_.num != 0;
                    skip_value();
                }
            } else if (tok_eq("mirror_log")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::String) copy_str(seg.mirror_log, sizeof(seg.mirror_log), tok_.ptr, tok_.len);
                    skip_value();
                }
            } else if (tok_eq("device_count") || tok_eq("mirror_count")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    if (tok_.kind == TokKind::Int) { seg.device_count = static_cast<uint32_t>(tok_.num); advance(); }
                    else skip_value();
                }
            } else if (tok_eq("stripes") || tok_eq("mirrors")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    parse_leg_list(vg);
                }
            } else if (tok_eq("raids")) {
                advance();
                if (tok_.kind == TokKind::Equal) {
                    advance();
                    parse_leg_list(vg);
                }
            } else {
                advance();
                if (tok_.kind == TokKind::Equal) { advance(); skip_value(); }
                else if (tok_.kind == TokKind::LBrace) skip_block();
            }
        }
        if (tok_.kind == TokKind::RBrace) advance();
        seg.leg_cnt = static_cast<uint32_t>(vg.leg_refs.size()) - seg.leg_off;
        seg.meta_cnt = static_cast<uint32_t>(vg.meta_refs.size()) - seg.meta_off;
        seg.mirror = str_eq(type_str, "mirror");

        if (str_eq(type_str, "linear")) {
            seg.type = SegType::Linear;
            seg.stripe_count = 1u;
            seg.supported = true;
        } else if (str_eq(type_str, "striped")) {
            if (seg.stripe_count <= 1u && seg.leg_cnt == 1u) {
                seg.type = SegType::Linear;
                seg.stripe_count = 1u;
            } else {
                seg.type = SegType::Striped;
                if (seg.stripe_count == 0) seg.stripe_count = seg.leg_cnt;
            }
            seg.supported = true;
        } else if (str_eq(type_str, "raid0") || str_eq(type_str, "raid0_meta")) {
            seg.type = SegType::Raid0;
            if (seg.stripe_count == 0) seg.stripe_count = seg.device_count ? seg.device_count : seg.leg_cnt;
            seg.supported = true;
        } else if (str_eq(type_str, "raid1") || str_eq(type_str, "mirror")) {
            seg.type = SegType::Raid1;
            seg.stripe_count = seg.device_count ? seg.device_count : seg.leg_cnt;
            seg.supported = true;
        } else if (str_eq(type_str, "raid5") || str_eq(type_str, "raid5_ls") ||
                   str_eq(type_str, "raid5_la") || str_eq(type_str, "raid5_rs") ||
                   str_eq(type_str, "raid5_ra")) {
            seg.type = SegType::Raid5;
            if (str_eq(type_str, "raid5_la"))      seg.raid5_layout = Raid5Layout::LeftAsymmetric;
            else if (str_eq(type_str, "raid5_rs")) seg.raid5_layout = Raid5Layout::RightSymmetric;
            else if (str_eq(type_str, "raid5_ra")) seg.raid5_layout = Raid5Layout::RightAsymmetric;
            else                                   seg.raid5_layout = Raid5Layout::LeftSymmetric;
            if (seg.stripe_count == 0) seg.stripe_count = seg.device_count ? seg.device_count : seg.leg_cnt;
            seg.supported = true;
        }
    }

    const char* s_;
    size_t len_;
    size_t pos_ = 0;
    Token tok_{};
};

// --- Runtime virtual LV BlkDev ---

struct ExtRun {
    uint64_t start_ext = 0; // extent offset within leg
    uint64_t ext_count = 0;
    uint32_t pv_idx = kMissingPv;
    uint64_t pv_pe = 0;     // starting physical extent on PV
};

struct Leg {
    uint32_t run_off = 0;
    uint32_t run_cnt = 0;
};

struct Segment {
    uint64_t start_extent = 0;
    uint64_t extent_count = 0;
    SegType  type = SegType::Linear;
    uint32_t stripe_count = 1u;
    uint32_t stripe_size = 0; // in 512-byte sectors
    uint32_t leg_off = 0;
    uint32_t leg_cnt = 0;
};

struct BoundPv {
    DiscoveredPv disk{};
    char         uuid[33]{};
    uint64_t     pe_start = 0;    // in 512-byte sectors
    bool         present = false; // the disk is there, and the group does not call it missing
    bool         used = false;    // by this volume
};

constexpr uint32_t kNoLeg = ~0u;

struct LvmDev {
    BlkDev dev{};
    char vg_name[48]{};
    char vg_id[48]{};
    char lv_name[48]{};
    char name_buf[104]{};
    uint64_t extent_size = 0; // in 512-byte sectors
    usr::Vec<BoundPv> pvs{};  // of the group
    usr::Vec<Segment> segs{};
    usr::Vec<Leg>     legs{};
    usr::Vec<ExtRun>  runs{};

    struct Disks final : RaidLegs {
        LvmDev* lv = nullptr;
        bool data(abi::IoRing& ring, uint32_t leg, bool write, uint64_t at, uint8_t* buf, size_t len) override;
        bool meta(abi::IoRing& ring, uint32_t leg, bool write, uint64_t at, uint8_t* buf, size_t len) override;
        bool sync(abi::IoRing& ring, uint32_t leg) override;
        bool give_up(abi::IoRing& ring, uint64_t legs, bool log) override;
    } disks{};
    bool     redundant = false; // one segment of raid1, mirror or raid5
    RaidSet  raid{};
    uint32_t meta_off = kNoLeg, log_leg = kNoLeg; // in legs
};

usr::Vec<LvmDev*> g_volumes; // all that are in use

const Segment* find_segment(const LvmDev& lv, uint64_t le) {
    for (const Segment& s : lv.segs) if (le >= s.start_extent && le < s.start_extent + s.extent_count) return &s;
    return nullptr;
}

// Hands the parts of a leg to move(disk, byte on it, bytes done, length); `done` counts on for all of them.
template <class Move> bool leg_io(const LvmDev& lv, uint32_t leg_index, uint64_t at, size_t done, size_t len, Move move) {
    if (leg_index >= lv.legs.size()) return false;
    const Leg& leg = lv.legs[leg_index];
    const uint64_t extent = lv.extent_size * kLvmSectorSize;
    while (len) {
        const ExtRun* run = nullptr;
        for (uint32_t i = 0; i < leg.run_cnt && !run; ++i) {
            const ExtRun& r = lv.runs[leg.run_off + i];
            if (at / extent >= r.start_ext && at / extent < r.start_ext + r.ext_count) run = &r;
        }
        if (!run || run->pv_idx >= lv.pvs.size() || !lv.pvs[run->pv_idx].present) return false;
        const BoundPv& pv = lv.pvs[run->pv_idx];
        const uint64_t in_run = at - run->start_ext * extent, left = run->ext_count * extent - in_run;
        const size_t n = len < left ? len : static_cast<size_t>(left);
        if (!move(pv.disk.src, pv.pe_start * kLvmSectorSize + run->pv_pe * extent + in_run, done, n)) return false;
        at += n, done += n, len -= n;
    }
    return true;
}

// The same for a part of the volume, but for raid5
template <bool kDirect = false, class Move> bool lv_io(LvmDev& lv, abi::IoRing& ring, bool write, uint64_t sector, size_t len, Move move) {
    if (sector >= lv.dev.sectors || len > (lv.dev.sectors - sector) * kLvmSectorSize) return false;
    const uint64_t start = sector * kLvmSectorSize, extent = lv.extent_size * kLvmSectorSize;
    for (size_t done = 0, n; done < len; done += n) {
        const Segment* seg = find_segment(lv, (start + done) / extent);
        if (!seg || !seg->leg_cnt) return false;
        const uint64_t at = start + done - seg->start_extent * extent, left = seg->extent_count * extent - at;
        n = len - done < left ? len - done : static_cast<size_t>(left);
        bool ok = false;
        if (seg->type == SegType::Linear) {
            ok = leg_io(lv, seg->leg_off, at, done, n, move);
        } else if (seg->type == SegType::Striped || seg->type == SegType::Raid0) {
            const uint64_t stripe = uint64_t{seg->stripe_size} * kLvmSectorSize, number = at / stripe;
            if (n > stripe - at % stripe) n = static_cast<size_t>(stripe - at % stripe);
            ok = leg_io(lv, seg->leg_off + static_cast<uint32_t>(number % seg->stripe_count), number / seg->stripe_count * stripe + at % stripe, done, n, move);
        } else if (seg->type == SegType::Raid1) {
            const auto each = [&](uint32_t leg) { return leg_io(lv, seg->leg_off + leg, at, done, n, move); };
            ok = kDirect ? lv.raid.mirrored_direct(ring, write, at, n, each) : lv.raid.mirrored(ring, write, at, n, each);
        }
        if (!ok) return false;
    }
    return true;
}

bool leg_uses(const LvmDev& lv, uint32_t leg, size_t pv) {
    if (leg >= lv.legs.size()) return false;
    for (uint32_t i = 0; i < lv.legs[leg].run_cnt; ++i) if (lv.runs[lv.legs[leg].run_off + i].pv_idx == pv) return true;
    return false;
}

// Whether leg `i` of a redundant volume, or its log, has something on the disk
bool raid_leg_uses(const LvmDev& lv, uint32_t i, size_t pv) {
    if (i == kMirrorLog) return leg_uses(lv, lv.log_leg, pv);
    return leg_uses(lv, i, pv) || (lv.meta_off != kNoLeg && leg_uses(lv, lv.meta_off + i, pv));
}

bool raid_leg_there(const LvmDev& lv, uint32_t i) {
    bool any = false;
    for (size_t pv = 0; pv < lv.pvs.size(); ++pv) {
        if (!raid_leg_uses(lv, i, pv)) continue;
        if (!lv.pvs[pv].present) return false;
        any = true;
    }
    return any;
}

void set_transfers(LvmDev& lv);

// The volume does without this disk from now on.
void lose_pv(abi::IoRing& ring, LvmDev& lv, BoundPv& pv) {
    pv.present = false;
    pv.disk = DiscoveredPv{};
    if (!pv.used || !lv.redundant) return;
    if (lv.log_leg != kNoLeg && !raid_leg_there(lv, kMirrorLog)) lv.raid.log_gone();
    for (uint32_t i = 0; i < lv.raid.legs(); ++i) if (!raid_leg_there(lv, i)) lv.raid.gone(ring, i);
    set_transfers(lv);
}

bool LvmDev::Disks::data(abi::IoRing& ring, uint32_t leg, bool write, uint64_t at, uint8_t* buf, size_t len) {
    return leg_io(*lv, leg, at, 0, len, [&](const PvSource& pv, uint64_t to, size_t done, size_t n) { return pv_io_bytes(ring, pv, write, to, buf + done, n); });
}

bool LvmDev::Disks::meta(abi::IoRing& ring, uint32_t leg, bool write, uint64_t at, uint8_t* buf, size_t len) {
    return leg_io(*lv, leg == kMirrorLog ? lv->log_leg : lv->meta_off + leg, at, 0, len,
                  [&](const PvSource& pv, uint64_t to, size_t done, size_t n) { return pv_io_bytes(ring, pv, write, to, buf + done, n); });
}

bool LvmDev::Disks::sync(abi::IoRing& ring, uint32_t leg) {
    for (size_t pv = 0; pv < lv->pvs.size(); ++pv) {
        if (!raid_leg_uses(*lv, leg, pv)) continue;
        BlkDev* const d = lv->pvs[pv].disk.src.dev;
        if (!lv->pvs[pv].present || !d || (d->sync && !d->sync(d, ring))) return false;
    }
    return true;
}

bool lvm_io_span(LvmDev* lv, abi::IoRing& ring, bool write, uint64_t sector, uint8_t* buf, size_t len) {
    if (lv->redundant && lv->segs[0].type == SegType::Raid5) {
        if (sector >= lv->dev.sectors || len > (lv->dev.sectors - sector) * kLvmSectorSize) return false;
        return write ? lv->raid.write(ring, sector * kLvmSectorSize, buf, len) : lv->raid.read(ring, sector * kLvmSectorSize, buf, len);
    }
    return lv_io(*lv, ring, write, sector, len, [&](const PvSource& pv, uint64_t to, size_t done, size_t n) { return pv_io_bytes(ring, pv, write, to, buf + done, n); });
}

bool lvm_read_sector(BlkDev* self, abi::IoRing& ring, uint64_t sector, char* out_buf, size_t len) {
    return lvm_io_span(reinterpret_cast<LvmDev*>(self), ring, false, sector, reinterpret_cast<uint8_t*>(out_buf), len);
}

bool lvm_write_sector(BlkDev* self, abi::IoRing& ring, uint64_t sector, const char* in_buf, size_t len) {
    return lvm_io_span(reinterpret_cast<LvmDev*>(self), ring, true, sector,
                       const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(in_buf)), len);
}

size_t slice_sg(const SgSeg* src, size_t src_n, size_t byte_off, size_t byte_len, SgSeg* dst, size_t max_dst) {
    size_t out_n = 0;
    size_t pos = 0;
    size_t rem = byte_len;
    for (size_t i = 0; i < src_n && rem > 0; ++i) {
        const size_t seg_end = pos + src[i].byte_len;
        if (seg_end > byte_off) {
            const size_t in_seg = (byte_off > pos) ? (byte_off - pos) : 0u;
            const size_t avail = src[i].byte_len - in_seg;
            const size_t take = (rem < avail) ? rem : avail;
            if (out_n >= max_dst) return 0;
            dst[out_n++] = SgSeg{src[i].phys_addr + in_seg, static_cast<uint32_t>(take)};
            rem -= take;
        }
        pos = seg_end;
    }
    return rem == 0 ? out_n : 0u;
}

// The sector of the disk for a direct transfer, if that is possible
bool pv_direct(const PvSource& pv, bool write, uint64_t byte_off, size_t len, uint64_t* sector) {
    const uint32_t ss = pv_sector_size(pv);
    const uint64_t total = pv.sector_count * ss;
    if (!pv.dev || (write && !pv.dev->write_sector) || ((byte_off | len) & (ss - 1u)) || byte_off > total || len > total - byte_off) return false;
    *sector = pv.start_lba + byte_off / ss;
    return true;
}

bool lvm_io_direct_sg(BlkDev* self, abi::IoRing& ring, bool write, uint64_t sector, const SgSeg* segs, size_t seg_count) {
    size_t len = 0;
    for (size_t i = 0; i < seg_count; ++i) len += segs[i].byte_len;
    if (!len || (len & (kLvmSectorSize - 1u)) != 0) return false;
    return lv_io<true>(*reinterpret_cast<LvmDev*>(self), ring, write, sector, len, [&](const PvSource& pv, uint64_t to, size_t done, size_t n) {
        SgSeg sub[17];
        uint64_t at = 0;
        const size_t count = slice_sg(segs, seg_count, done, n, sub, 17u);
        if (!count || !pv_direct(pv, write, to, n, &at) || !pv.dev->io_direct_sg) return false;
        for (size_t i = 0; i < count && pv.dev->dma32; ++i) if (sub[i].phys_addr + sub[i].byte_len > kDma32) return false;
        return pv.dev->io_direct_sg(pv.dev, ring, write, at, sub, count);
    });
}

bool lvm_io_direct_shm(BlkDev* self, abi::IoRing& ring, bool write, uint64_t sector, uint32_t shm_id, uint32_t shm_offset, uint32_t byte_len) {
    if (!shm_id || !byte_len || (byte_len & (kLvmSectorSize - 1u)) != 0) return false;
    return lv_io<true>(*reinterpret_cast<LvmDev*>(self), ring, write, sector, byte_len, [&](const PvSource& pv, uint64_t to, size_t done, size_t n) {
        uint64_t at = 0;
        return pv_direct(pv, write, to, n, &at) && pv.dev->io_direct_shm &&
               pv.dev->io_direct_shm(pv.dev, ring, write, at, shm_id, shm_offset + static_cast<uint32_t>(done), static_cast<uint32_t>(n));
    });
}

bool lvm_sync(BlkDev* self, abi::IoRing& ring) {
    auto* lv = reinterpret_cast<LvmDev*>(self);
    if (lv->redundant) return lv->raid.sync(ring);
    bool ok = true;
    for (const BoundPv& pv : lv->pvs) {
        BlkDev* d = pv.disk.src.dev;
        if (pv.present && pv.used && d && d->sync && !d->sync(d, ring)) ok = false;
    }
    return ok;
}

void lvm_release(BlkDev* self, abi::IoRing&) {
    size_t kept = 0;
    for (LvmDev* v : g_volumes) if (&v->dev != self) g_volumes[kept++] = v;
    while (g_volumes.size() > kept) g_volumes.pop();
    usr::destroy(reinterpret_cast<LvmDev*>(self));
}

// --- Metadata of the group ---

// The text with the PVs of these ids marked as missing and the next sequence number
bool mark_missing(const usr::Vec<char>& text, uint64_t seqno, const usr::Vec<const char*>& ids, usr::Vec<char>& out) {
    const size_t size = text.size() - 1u; // a NUL was added behind it
    auto find = [&](size_t from, const char* what) {
        const size_t n = usr::cstr_len(what);
        for (; from + n <= size; ++from) if (__builtin_memcmp(text.data() + from, what, n) == 0) return from + n;
        return size_t{0};
    };
    struct Insert {
        size_t at;
        bool list_has_more;
    };
    usr::Vec<Insert> inserts;
    for (const char* id : ids) {
        const size_t at = find(0, id), flags = at ? find(at, "flags = [") : 0, end = at ? find(at, "}") : 0;
        if (!flags || !end || flags > end) return false;
        size_t k = inserts.size();
        if (!inserts.push(Insert{flags, text[flags] != ']'})) return false;
        for (; k && inserts[k].at < inserts[k - 1u].at; --k) {
            const Insert t = inserts[k];
            inserts[k] = inserts[k - 1u], inserts[k - 1u] = t;
        }
    }
    const size_t number = find(0, "\nseqno = ");
    if (!number || inserts.empty() || number > inserts[0].at) return false;
    size_t done = number, digits = number;
    while (digits < size && text[digits] >= '0' && text[digits] <= '9') ++digits;
    char next[24];
    bool ok = out.append(text.data(), number) && out.append(next, usr::append_uint(next, 0, seqno + 1u));
    done = digits;
    for (const Insert& i : inserts) {
        ok = ok && out.append(text.data() + done, i.at - done) && out.append("\"MISSING\"", 9) && (!i.list_has_more || out.append(", ", 2));
        done = i.at;
    }
    return ok && out.append(text.data() + done, size - done);
}

// Writes the text behind the present one, then the header that points to it.
bool write_mda_text(abi::IoRing& ring, const PvSource& src, const MdaDesc& mda, const usr::Vec<char>& text) {
    uint8_t hdr[kLvmSectorSize];
    if (!pv_io_bytes(ring, src, false, mda.offset, hdr, kLvmSectorSize)) return false;
    const uint64_t size = abi::rd_le64(hdr + 32), old = abi::rd_le64(hdr + 40), old_size = abi::rd_le64(hdr + 48);
    auto rounded = [](uint64_t n) { return (n + kLvmSectorSize - 1u) / kLvmSectorSize * kLvmSectorSize; };
    if (!old_size || rounded(old_size) + rounded(text.size()) + kLvmSectorSize > size) return false;
    uint64_t at = rounded(old + old_size);
    if (at >= size) at = old + old_size > size ? rounded(old + old_size - size + kLvmSectorSize) : kLvmSectorSize; // it goes on after the header
    auto* data = reinterpret_cast<uint8_t*>(const_cast<char*>(text.data()));
    const size_t first = text.size() < size - at ? text.size() : static_cast<size_t>(size - at);
    BlkDev* const d = src.dev;
    if (!pv_io_bytes(ring, src, true, mda.offset + at, data, first) ||
        !pv_io_bytes(ring, src, true, mda.offset + kLvmSectorSize, data + first, text.size() - first) || (d->sync && !d->sync(d, ring))) return false;
    abi::wr_le64(hdr + 40, at);
    abi::wr_le64(hdr + 48, text.size());
    abi::wr_le32(hdr + 56, lvm_crc32(kInitialCrc, data, text.size()));
    abi::wr_le32(hdr, lvm_crc32(kInitialCrc, hdr + 4, kLvmSectorSize - 4u));
    return pv_io_bytes(ring, src, true, mda.offset, hdr, kLvmSectorSize) && (!d->sync || d->sync(d, ring));
}

bool LvmDev::Disks::give_up(abi::IoRing& ring, uint64_t legs, bool log) {
    usr::Vec<bool> lost;
    if (!lost.resize(lv->pvs.size())) return false;
    for (size_t pv = 0; pv < lv->pvs.size(); ++pv) {
        bool good = false;
        for (uint32_t i = 0; i < lv->raid.legs(); ++i) {
            if (!raid_leg_uses(*lv, i, pv)) continue;
            if (legs >> i & 1u) lost[pv] = true;
            else good |= lv->raid.leg(i) == RaidSet::Leg::InSync;
        }
        if (log && raid_leg_uses(*lv, kMirrorLog, pv)) lost[pv] = true;
        if (lost[pv] && good) return false; // it still has a leg that is needed
    }
    // The mark is for the whole group: the other volumes in it have to do without these disks as well.
    for (const LvmDev* v : g_volumes) {
        if (v == lv || !v->redundant || !str_eq(v->vg_id, lv->vg_id)) continue;
        uint64_t without = 0;
        for (size_t pv = 0; pv < v->pvs.size(); ++pv)
            for (uint32_t i = 0; lost[pv] && i < v->raid.legs(); ++i) if (raid_leg_uses(*v, i, pv)) without |= uint64_t{1} << i;
        if (v->raid.alive() && !v->raid.alive_without(without)) return false;
    }
    ParsedVg vg;
    usr::Vec<char> text, t;
    for (size_t i = 0; i < lv->pvs.size(); ++i) {
        const DiscoveredPv& d = lv->pvs[i].disk;
        for (uint32_t m = 0; lv->pvs[i].present && !lost[i] && m < d.mda_count; ++m) {
            ParsedVg found;
            if (!read_mda_text(ring, d.src, d.mdas[m], t) || !Parser(t.data(), t.size()).parse_vg(found) || !str_eq(found.id, lv->vg_id) || found.seqno <= vg.seqno) continue;
            vg.seqno = found.seqno;
            vg.pvs = static_cast<usr::Vec<ParsedPv>&&>(found.pvs);
            text.swap(t);
        }
    }
    usr::Vec<const char*> ids;
    for (const ParsedPv& p : vg.pvs)
        for (size_t i = 0; i < lv->pvs.size(); ++i) if (lost[i] && !p.missing && str_eq(p.uuid, lv->pvs[i].uuid) && !ids.push(p.id)) return false;
    if (vg.pvs.empty()) return false;
    const auto leave = [&] {
        for (LvmDev* v : g_volumes)
            for (size_t pv = 0; str_eq(v->vg_id, lv->vg_id) && v->redundant && pv < v->pvs.size(); ++pv) if (lost[pv] && v->pvs[pv].present) lose_pv(ring, *v, v->pvs[pv]);
    };
    usr::Vec<char> changed;
    if (ids.empty() ? !changed.append(text.data(), text.size() - 1u) : !mark_missing(text, vg.seqno, ids, changed)) return false;
    // Each disk that stays has to say so: with only one that does not, the lost one would count as good.
    uint32_t marked = 0;
    for (size_t i = 0; i < lv->pvs.size(); ++i) {
        const DiscoveredPv& d = lv->pvs[i].disk;
        for (uint32_t m = 0; lv->pvs[i].present && !lost[i] && m < d.mda_count; ++m, ++marked) {
            ParsedVg found;
            const bool has = ids.empty() && read_mda_text(ring, d.src, d.mdas[m], t) && Parser(t.data(), t.size()).parse_vg(found) && found.seqno == vg.seqno;
            if (!has && !write_mda_text(ring, d.src, d.mdas[m], changed)) return false;
        }
    }
    if (!marked) return false;
    if (!ids.empty()) usr::KlogLine(ring).s("lvm2: ").s(lv->vg_name).s(": the metadata calls ").u(static_cast<uint32_t>(ids.size())).s(" disk(s) missing now");
    leave();
    return true;
}

// --- VG Assembly ---

bool is_internal_lv(const ParsedLv& lv) {
    if (str_contains(lv.name, "_rmeta_") || str_contains(lv.name, "_rimage_") ||
        str_contains(lv.name, "_mimage_") || str_contains(lv.name, "_mlog")) {
        return true;
    }
    return lv.has_status && !lv.visible;
}

int32_t find_parsed_pv(const ParsedVg& vg, const char* name) {
    for (size_t i = 0; i < vg.pvs.size(); ++i) {
        if (str_eq(vg.pvs[i].name, name)) return static_cast<int32_t>(i);
    }
    return -1;
}

const ParsedLv* find_parsed_lv(const ParsedVg& vg, const char* name) {
    for (size_t i = 0; i < vg.lvs.size(); ++i) {
        if (str_eq(vg.lvs[i].name, name)) return &vg.lvs[i];
    }
    return nullptr;
}

// Adds a leg: a disk, or a linear volume like `<lv>_rimage_0`. False if it is not understood; the disks may be missing.
bool add_leg(const ParsedVg& vg, LvmDev& lv, const ParsedLegRef& ref, uint64_t leg_extents) {
    Leg leg{static_cast<uint32_t>(lv.runs.size()), 0};
    const int32_t pv = find_parsed_pv(vg, ref.target);
    if (pv >= 0) {
        if (!lv.runs.push(ExtRun{0, leg_extents, static_cast<uint32_t>(pv), ref.offset})) return false;
    } else {
        const ParsedLv* sub = find_parsed_lv(vg, ref.target);
        if (!sub || !sub->seg_cnt) return false;
        for (uint32_t s = 0; s < sub->seg_cnt; ++s) {
            const ParsedSeg& seg = vg.segs[sub->seg_off + s];
            if (!seg.supported || seg.type != SegType::Linear || !seg.leg_cnt) return false;
            const ParsedLegRef& on = vg.leg_refs[seg.leg_off];
            const int32_t at = find_parsed_pv(vg, on.target);
            if (at < 0) return false;
            if (seg.start_extent + seg.extent_count <= ref.offset) continue;
            const uint64_t clip = seg.start_extent < ref.offset ? ref.offset - seg.start_extent : 0;
            if (!lv.runs.push(ExtRun{seg.start_extent + clip - ref.offset, seg.extent_count - clip, static_cast<uint32_t>(at), on.offset + clip})) return false;
        }
    }
    leg.run_cnt = static_cast<uint32_t>(lv.runs.size()) - leg.run_off;
    for (uint32_t i = leg.run_off; i < lv.runs.size(); ++i) lv.pvs[lv.runs[i].pv_idx].used = true;
    return lv.legs.push(leg);
}

const char* seg_type_name(SegType t) {
    switch (t) {
    case SegType::Linear:  return "linear";
    case SegType::Striped: return "striped";
    case SegType::Raid0:   return "raid0";
    case SegType::Raid1:   return "raid1";
    case SegType::Raid5:   return "raid5";
    }
    return "unknown";
}

// What the disks that are there can do now
void set_transfers(LvmDev& lv) {
    bool writable = !lv.redundant || !lv.raid.read_only(), sg = true, shm = true, dma32 = false;
    for (const BoundPv& pv : lv.pvs) {
        if (!pv.present || !pv.used) continue;
        const BlkDev* d = pv.disk.src.dev;
        writable = writable && d->write_sector;
        sg = sg && d->io_direct_sg;
        shm = shm && d->io_direct_shm;
        dma32 = dma32 || d->dma32;
    }
    const bool parity = lv.redundant && lv.segs[0].type == SegType::Raid5;
    lv.dev.dma32 = dma32;
    lv.dev.write_sector = writable ? lvm_write_sector : nullptr;
    lv.dev.io_direct_sg = sg && !parity ? lvm_io_direct_sg : nullptr;
    lv.dev.io_direct_shm = shm && !parity ? lvm_io_direct_shm : nullptr;
}

void bind_pv(BoundPv& to, const ParsedPv& pv, const DiscoveredPv& disk) {
    to.disk = disk;
    to.pe_start = pv.has_pe_start ? pv.pe_start : disk.pe_start;
    to.present = true;
}

// Null, or why the volume cannot be used
const char* start_raid(abi::IoRing& ring, const ParsedVg& vg, const ParsedSeg& ps, LvmDev& lv) {
    const Segment& seg = lv.segs[0];
    const uint64_t extent = lv.extent_size * kLvmSectorSize;
    RaidShape shape;
    shape.level = seg.type == SegType::Raid5 ? 5u : 1u;
    shape.layout = ps.raid5_layout == Raid5Layout::LeftAsymmetric ? 0u : ps.raid5_layout == Raid5Layout::RightAsymmetric ? 1u : ps.raid5_layout == Raid5Layout::LeftSymmetric ? 2u : 3u;
    shape.legs = seg.leg_cnt;
    shape.stripe = seg.stripe_size * kLvmSectorSize;
    const uint64_t columns = shape.level == 5 ? seg.stripe_count - 1u : 1u;
    shape.leg_bytes = (seg.extent_count + columns - 1u) / columns * extent;
    shape.region = uint64_t{ps.region_size} * kLvmSectorSize;
    shape.name = lv.name_buf + sizeof("lvm:") - 1u;
    if (ps.moved) return "its data was moved by a reshape";
    if (ps.mirror) {
        shape.record = RaidRecord::CoreLog;
        if (ps.mirror_log[0]) {
            ParsedLegRef log{};
            copy_str(log.target, sizeof(log.target), ps.mirror_log, usr::cstr_len(ps.mirror_log));
            const uint32_t at = static_cast<uint32_t>(lv.legs.size());
            if (add_leg(vg, lv, log, 1u)) {
                lv.log_leg = at;
                shape.record = RaidRecord::MirrorLog;
                shape.meta_bytes = extent;
            } else {
                shape.record = RaidRecord::None;
            }
        }
    } else if (ps.meta_cnt == ps.leg_cnt) {
        const uint32_t at = static_cast<uint32_t>(lv.legs.size());
        for (uint32_t i = 0; i < ps.meta_cnt; ++i) if (!add_leg(vg, lv, vg.meta_refs[ps.meta_off + i], 1u)) return "its metadata is not supported";
        lv.meta_off = at;
        shape.record = RaidRecord::DmRaid;
        shape.meta_bytes = ~uint64_t{0};
        for (uint32_t i = 0; i < ps.meta_cnt; ++i) {
            const Leg& leg = lv.legs[at + i];
            uint64_t extents = 0;
            for (uint32_t r = 0; r < leg.run_cnt; ++r) extents += lv.runs[leg.run_off + r].ext_count;
            if (extents * extent < shape.meta_bytes) shape.meta_bytes = extents * extent;
        }
    }
    uint64_t present = 0, rebuild = 0, given_up = 0;
    bool log_given_up = false;
    for (uint32_t i = 0; i < seg.leg_cnt && i < 64u; ++i) {
        if (raid_leg_there(lv, i)) present |= uint64_t{1} << i;
        const ParsedLv* sub = find_parsed_lv(vg, vg.leg_refs[ps.leg_off + i].target);
        if (sub && sub->rebuild) rebuild |= uint64_t{1} << i;
        for (size_t pv = 0; pv < vg.pvs.size(); ++pv) {
            if (!vg.pvs[pv].missing || !raid_leg_uses(lv, i, pv)) continue;
            if (vg.pvs[pv].apart) return "its disks were used without each other";
            given_up |= uint64_t{1} << i;
        }
    }
    for (size_t pv = 0; pv < vg.pvs.size(); ++pv) log_given_up |= vg.pvs[pv].missing && raid_leg_uses(lv, kMirrorLog, pv);
    return lv.raid.start(ring, &lv.disks, shape, present, rebuild, given_up, raid_leg_there(lv, kMirrorLog), log_given_up);
}

LvmDev* assemble_lv(abi::IoRing& ring, const ParsedVg& vg, const ParsedLv& plv, const usr::Vec<DiscoveredPv>& found_pvs) {
    LvmDev* lv = plv.seg_cnt ? usr::make<LvmDev>() : nullptr;
    if (!lv) return nullptr;
    lv->disks.lv = lv;
    copy_str(lv->vg_name, sizeof(lv->vg_name), vg.name, usr::cstr_len(vg.name));
    copy_str(lv->vg_id, sizeof(lv->vg_id), vg.id, usr::cstr_len(vg.id));
    copy_str(lv->lv_name, sizeof(lv->lv_name), plv.name, usr::cstr_len(plv.name));
    (void)usr::fmt_buf(lv->name_buf, "lvm:%s-%s", lv->vg_name, lv->lv_name);
    lv->extent_size = vg.extent_size;
    auto refuse = [&](const char* why) -> LvmDev* {
        usr::KlogLine(ring).s("lvm2: ").s(lv->name_buf + sizeof("lvm:") - 1u).s(" is not available: ").s(why);
        usr::destroy(lv);
        return nullptr;
    };

    for (const ParsedPv& pv : vg.pvs) {
        BoundPv bound;
        __builtin_memcpy(bound.uuid, pv.uuid, sizeof(bound.uuid));
        for (const DiscoveredPv& d : found_pvs) if (!pv.missing && str_eq(pv.uuid, d.uuid)) bind_pv(bound, pv, d);
        if (!lv->pvs.push(bound)) return refuse("no memory");
    }

    uint64_t total_extents = 0;
    for (uint32_t s = 0; s < plv.seg_cnt; ++s) {
        const ParsedSeg& ps = vg.segs[plv.seg_off + s];
        if (!ps.supported || !ps.extent_count || !ps.leg_cnt) return refuse("its type is not supported");
        Segment seg{};
        seg.start_extent = ps.start_extent;
        seg.extent_count = ps.extent_count;
        seg.type         = ps.type;
        seg.stripe_count = ps.stripe_count ? ps.stripe_count : ps.leg_cnt;
        seg.stripe_size  = ps.stripe_size;
        seg.leg_off      = static_cast<uint32_t>(lv->legs.size());
        seg.leg_cnt      = ps.leg_cnt;
        const bool redundant = seg.type == SegType::Raid1 || seg.type == SegType::Raid5;
        if (((seg.type != SegType::Linear && !redundant) || seg.type == SegType::Raid5) && (!seg.stripe_size || !seg.stripe_count || seg.stripe_count > ps.leg_cnt))
            return refuse("its layout is not supported");
        if (redundant && plv.seg_cnt != 1u) return refuse("its layout is not supported");
        lv->redundant = redundant;
        if (seg.type == SegType::Raid5) seg.stripe_count = ps.leg_cnt;

        uint64_t columns = 1;
        if (seg.type == SegType::Striped || seg.type == SegType::Raid0) columns = seg.stripe_count;
        if (seg.type == SegType::Raid5) columns = ps.leg_cnt > 1u ? ps.leg_cnt - 1u : 1u;
        for (uint32_t l = 0; l < ps.leg_cnt; ++l)
            if (!add_leg(vg, *lv, vg.leg_refs[ps.leg_off + l], (seg.extent_count + columns - 1u) / columns)) return refuse("its layout is not supported");
        if (!lv->segs.push(seg)) return refuse("no memory");
        if (seg.start_extent + seg.extent_count > total_extents) total_extents = seg.start_extent + seg.extent_count;
    }
    if (!total_extents) return refuse("it is empty");
    if (lv->redundant) {
        if (const char* why = start_raid(ring, vg, vg.segs[plv.seg_off], *lv)) return refuse(why);
    } else {
        for (const BoundPv& pv : lv->pvs) if (pv.used && !pv.present) return refuse("a disk is missing");
    }

    lv->dev.name           = lv->name_buf;
    lv->dev.sector_size    = kLvmSectorSize;
    lv->dev.max_copy_bytes = 65536u;
    lv->dev.max_dma_bytes  = 65536u;
    lv->dev.sectors        = total_extents * lv->extent_size;
    lv->dev.read_sector    = lvm_read_sector;
    lv->dev.sync           = lvm_sync;
    lv->dev.release        = lvm_release;
    set_transfers(*lv);
    return lv;
}

// Disks of the group that are there again. What a leg has missed comes from the others.
void rejoin(abi::IoRing& ring, LvmDev& lv, const ParsedVg& vg, const usr::Vec<DiscoveredPv>& found) {
    uint64_t known = 0;
    for (const BoundPv& pv : lv.pvs)
        for (const DiscoveredPv& d : found) if (pv.present && pv.disk.src.dev == d.src.dev && str_eq(pv.uuid, d.uuid) && d.seqno > known) known = d.seqno;
    bool any = false;
    for (BoundPv& pv : lv.pvs) {
        for (const ParsedPv& p : vg.pvs) {
            if (pv.present || p.missing || !str_eq(p.uuid, pv.uuid)) continue;
            for (const DiscoveredPv& d : found) {
                if (pv.present || !str_eq(d.uuid, pv.uuid) || !d.src.dev->write_sector) continue;
                if (d.seqno > known) {
                    usr::KlogLine(ring).s("lvm2: ").s(lv.name_buf + sizeof("lvm:") - 1u).s(": a disk is left out: the group was changed on it without the others");
                    continue;
                }
                bind_pv(pv, p, d);
                any = true;
            }
        }
    }
    if (!any) return;
    set_transfers(lv);
    for (uint32_t i = 0; lv.redundant && i < lv.raid.legs(); ++i) if (raid_leg_there(lv, i)) lv.raid.back(ring, i);
    if (lv.redundant && raid_leg_there(lv, kMirrorLog)) lv.raid.log_back(ring);
}

} // namespace

size_t discover_lvm2(abi::IoRing& ring, const PvSource* pvs, size_t pv_count,
                     usr::Vec<BlkDev*>& out_lvs, BlkDev* const* existing, size_t existing_count) {
    if (!pvs || pv_count == 0) return 0;

    usr::Vec<DiscoveredPv> found_pvs;
    for (size_t i = 0; i < pv_count; ++i) {
        if (!pvs[i].dev || pvs[i].sector_count == 0) continue;
        DiscoveredPv dpv{};
        if (!probe_pv_label(ring, pvs[i], dpv)) continue;

        bool dup = false;
        for (size_t j = 0; j < found_pvs.size(); ++j) {
            if (str_eq(found_pvs[j].uuid, dpv.uuid)) {
                dup = true;
                break;
            }
        }
        if (!dup) (void)found_pvs.push(dpv);
    }
    if (found_pvs.empty()) return 0;

    // Parse VG metadata from each PV's MDA(s), retaining the highest seqno per VG.
    struct Text {
        ParsedVg* vg;
        size_t pv;
    };
    usr::Vec<Text> texts;
    usr::Vec<ParsedVg*> vgs;
    usr::Vec<char> mda_text;
    for (size_t i = 0; i < found_pvs.size(); ++i) {
        DiscoveredPv& dpv = found_pvs[i];
        for (uint32_t m = 0; m < dpv.mda_count; ++m) {
            if (!read_mda_text(ring, dpv.src, dpv.mdas[m], mda_text)) continue;

            ParsedVg* parsed = usr::make<ParsedVg>();
            if (!parsed) continue;
            Parser parser(mda_text.data(), mda_text.size());
            if (!parser.parse_vg(*parsed)) {
                usr::destroy(parsed);
                continue;
            }
            if (!texts.push(Text{parsed, i})) {
                usr::destroy(parsed);
                continue;
            }
            if (parsed->seqno > dpv.seqno) dpv.seqno = parsed->seqno;

            // Deduplicate by VG name/id, keeping the highest seqno.
            size_t same = vgs.size();
            for (size_t k = 0; k < vgs.size(); ++k) {
                const bool same_id = parsed->id[0] && vgs[k]->id[0] && str_eq(vgs[k]->id, parsed->id);
                if (same_id || str_eq(vgs[k]->name, parsed->name)) {
                    same = k;
                    break;
                }
            }
            if (same < vgs.size()) {
                if (parsed->seqno > vgs[same]->seqno) vgs[same] = parsed;
            } else {
                (void)vgs.push(parsed);
            }
        }
    }
    const auto missing = [](const ParsedVg& vg, const char* uuid) {
        for (const ParsedPv& p : vg.pvs) if (p.missing && str_eq(p.uuid, uuid)) return true;
        return false;
    };
    // A disk that is called missing, and itself does without one that is not
    for (ParsedVg* vg : vgs) {
        for (const Text& t : texts) {
            const DiscoveredPv& on = found_pvs[t.pv];
            if (t.vg == vg || !str_eq(t.vg->id, vg->id) || t.vg->seqno != on.seqno || !missing(*vg, on.uuid)) continue;
            bool apart = false;
            for (const ParsedPv& p : t.vg->pvs) apart |= p.missing && !missing(*vg, p.uuid);
            for (ParsedPv& p : vg->pvs) p.apart |= apart && str_eq(p.uuid, on.uuid);
        }
    }

    size_t added = 0;
    for (size_t v = 0; v < vgs.size(); ++v) {
        const ParsedVg& vg = *vgs[v];
        for (size_t l = 0; l < vg.lvs.size(); ++l) {
            const ParsedLv& plv = vg.lvs[l];
            if (is_internal_lv(plv)) continue;

            char cand_name[104]{};
            (void)usr::fmt_buf(cand_name, "lvm:%s-%s", vg.name, plv.name);
            BlkDev* known = nullptr;
            for (size_t e = 0; e < existing_count; ++e) if (is_lvm_dev(existing[e]) && str_eq(existing[e]->name, cand_name)) known = existing[e];
            for (BlkDev* d : out_lvs) if (str_eq(d->name, cand_name)) known = d;
            if (known) {
                auto* lv = reinterpret_cast<LvmDev*>(known);
                if (str_eq(lv->vg_id, vg.id)) rejoin(ring, *lv, vg, found_pvs);
                continue;
            }

            LvmDev* lv = assemble_lv(ring, vg, plv, found_pvs);
            if (!lv) continue;

            if (!g_volumes.push(lv) || !out_lvs.push(&lv->dev)) {
                lvm_release(&lv->dev, ring);
                continue;
            }
            ++added;
            const uint32_t mb = static_cast<uint32_t>((lv->dev.sectors * kLvmSectorSize) / (1024u * 1024u));
            usr::KlogLine log(ring);
            log.s("lvm2: ").s(lv->name_buf).s(" (").s(seg_type_name(lv->segs[0].type))
               .s(", ").u(mb).s(" MiB)");
            if (lv->redundant && lv->raid.degraded()) log.s(" (degraded)");
            if (lv->redundant && lv->raid.read_only()) log.s(" (read only)");
        }
    }

    for (const Text& t : texts) usr::destroy(t.vg);
    return added;
}

bool is_lvm_dev(const BlkDev* dev) {
    return dev && dev->read_sector == lvm_read_sector;
}

bool lvm_uses(const BlkDev* dev, const BlkDev* pv) {
    if (!is_lvm_dev(dev)) return false;
    for (const BoundPv& p : reinterpret_cast<const LvmDev*>(dev)->pvs) if (p.present && p.used && p.disk.src.dev == pv) return true;
    return false;
}

bool lvm_detach(BlkDev* dev, abi::IoRing& ring, const BlkDev* pv) {
    if (!is_lvm_dev(dev)) return true;
    auto& lv = *reinterpret_cast<LvmDev*>(dev);
    const bool used = lvm_uses(dev, pv);
    for (BoundPv& p : lv.pvs) if (p.disk.src.dev == pv) lose_pv(ring, lv, p);
    if (!used) return true;
    if (!lv.redundant || !lv.raid.alive()) return false;
    (void)lv.raid.record(ring); // else the next write or sync reports it
    return true;
}

uint64_t lvm_next_work(const BlkDev* dev, uint64_t now_us) {
    const auto* lv = is_lvm_dev(dev) ? reinterpret_cast<const LvmDev*>(dev) : nullptr;
    return lv && lv->redundant ? lv->raid.next_work(now_us) : RaidSet::kNever;
}

void lvm_work(BlkDev* dev, abi::IoRing& ring, uint64_t now_us) {
    auto* lv = is_lvm_dev(dev) ? reinterpret_cast<LvmDev*>(dev) : nullptr;
    if (lv && lv->redundant) lv->raid.work(ring, now_us);
}

bool lvm_quiesce(BlkDev* dev, abi::IoRing& ring) {
    auto* lv = is_lvm_dev(dev) ? reinterpret_cast<LvmDev*>(dev) : nullptr;
    return !lv || !lv->redundant || lv->raid.quiesce(ring);
}

bool lvm_resync(BlkDev* dev, abi::IoRing& ring) {
    auto* lv = is_lvm_dev(dev) ? reinterpret_cast<LvmDev*>(dev) : nullptr;
    if (!lv || !lv->redundant) return true;
    if (lv->raid.read_only()) return false;
    for (uint32_t i = 0; i < lv->raid.legs(); ++i) if (raid_leg_there(*lv, i)) lv->raid.back(ring, i);
    lv->raid.check(ring);
    return true;
}

bool lvm_describe(const BlkDev* dev, uint32_t (*number)(const BlkDev*), usr::Vec<char>& out) {
    const auto* lv = is_lvm_dev(dev) ? reinterpret_cast<const LvmDev*>(dev) : nullptr;
    if (!lv || !lv->redundant) return false;
    const RaidSet& raid = lv->raid;
    out.fmt("raid=%s state=%s", seg_type_name(lv->segs[0].type), raid.read_only() ? "read-only" : raid.degraded() ? "degraded" : "complete");
    for (uint32_t i = 0; i < raid.legs(); ++i) {
        out.fmt(" leg%u=", i);
        bool any = false;
        for (size_t pv = 0; pv < lv->pvs.size(); ++pv) {
            if (!lv->pvs[pv].present || !raid_leg_uses(*lv, i, pv)) continue;
            out.fmt(any ? "+blk%u" : "blk%u", number(lv->pvs[pv].disk.src.dev));
            any = true;
        }
        const RaidSet::Leg state = raid.leg(i);
        out.fmt("%s%s", any ? ":" : "", state == RaidSet::Leg::InSync ? "in-sync" : state == RaidSet::Leg::Stale ? "stale" : any ? "failed" : "missing");
    }
    if (raid.syncing()) out.fmt(" sync=%u%%%s", raid.synced_percent(), raid.waits() ? " (starts with the first write)" : "");
    if (raid.degraded() && raid.doubtful()) out.fmt(" doubtful=%uK", static_cast<uint32_t>(raid.doubtful() / 1024u));
    return !out.failed();
}

} // namespace blk
