// Generic PCMCIA / PC Card CIS (Card Information Structure) tuple parser
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace pcmcia {

// Standard PCMCIA 2.1 / PC Card 95 CIS Tuple Codes
constexpr uint8_t kCisTplNull          = 0x00u;
constexpr uint8_t kCisTplDevice        = 0x01u;
constexpr uint8_t kCisTplVers1         = 0x15u; // Level 1 version / product info strings
constexpr uint8_t kCisTplConfig        = 0x1Au; // Configuration map (COR base address)
constexpr uint8_t kCisTplCfTableEntry  = 0x1Bu; // Configuration table entry (I/O, IRQ, Vcc)
constexpr uint8_t kCisTplManfId        = 0x20u; // Manufacturer ID + Card ID
constexpr uint8_t kCisTplFuncId        = 0x21u; // Function ID (0x06 = Network Adapter)
constexpr uint8_t kCisTplFunce         = 0x22u; // Function Extension (e.g. LAN Node ID / MAC)
constexpr uint8_t kCisTplEnd           = 0xFFu;

// Standard PCMCIA Function IDs (CISTPL_FUNCID)
constexpr uint8_t kFuncMulti           = 0x00u;
constexpr uint8_t kFuncMemory          = 0x01u;
constexpr uint8_t kFuncSerial          = 0x02u;
constexpr uint8_t kFuncParallel        = 0x03u;
constexpr uint8_t kFuncFixedDisk       = 0x04u;
constexpr uint8_t kFuncVideo           = 0x05u;
constexpr uint8_t kFuncNetwork         = 0x06u;
constexpr uint8_t kFuncAims            = 0x07u;
constexpr uint8_t kFuncScsi            = 0x08u;

// Configuration Option Register (COR) bits at Attribute Memory + config_base
constexpr uint8_t kCorSoftReset        = 0x80u;
constexpr uint8_t kCorLevelReq         = 0x40u; // Level-triggered interrupts (PCI/CardBus)
constexpr uint8_t kCorIndexMask        = 0x3Fu;

struct CisInfo {
    bool     valid = false;
    bool     has_manfid = false;
    bool     has_funcid = false;
    bool     has_config = false;
    bool     has_cftable = false;
    bool     has_mac = false;

    uint16_t manf_id = 0;
    uint16_t card_id = 0;
    uint8_t  func_id = 0xFFu;

    uint32_t config_base = 0;       // COR offset in Attribute Memory
    uint8_t  config_last_idx = 0;
    uint8_t  config_index = 1u;     // Selected CFTABLE entry index
    uint16_t io_base = 0;           // Requested fixed I/O base (0 = any)
    uint16_t io_len = 0x40u;        // I/O window length in bytes
    bool     io_16bit = true;

    uint8_t  mac[6]{};              // Optional LAN Node ID from CISTPL_FUNCE
    char     vers[4][48]{};         // Up to 4 NUL-terminated product strings from CISTPL_VERS_1
    uint8_t  vers_count = 0;
};

namespace detail {

inline uint32_t read_le_var(const uint8_t* p, uint8_t nbytes) {
    uint32_t v = 0;
    for (uint8_t i = 0; i < nbytes && i < 4u; ++i) {
        v |= static_cast<uint32_t>(p[i]) << (i * 8u);
    }
    return v;
}

inline void parse_vers1(const uint8_t* d, uint8_t len, CisInfo* out) {
    if (len < 3u) return;
    // Bytes 0..1: major, minor version; followed by NUL-terminated ASCII strings ending in 0xFF.
    uint8_t pos = 2u;
    out->vers_count = 0;
    while (pos < len && out->vers_count < 4u) {
        if (d[pos] == 0xFFu) break;
        char* dst = out->vers[out->vers_count];
        size_t j = 0;
        while (pos < len && d[pos] != 0x00u && d[pos] != 0xFFu) {
            if (j + 1u < sizeof(out->vers[0])) dst[j++] = static_cast<char>(d[pos]);
            ++pos;
        }
        dst[j] = '\0';
        if (j > 0u) ++out->vers_count;
        if (pos < len && d[pos] == 0x00u) ++pos;
    }
}

inline void parse_config(const uint8_t* d, uint8_t len, CisInfo* out) {
    if (len < 3u) return;
    const uint8_t rasz = static_cast<uint8_t>((d[0] & 0x03u) + 1u); // TPCC_RADR size (1..4 bytes)
    out->config_last_idx = static_cast<uint8_t>(d[1] & 0x3Fu);
    if (static_cast<uint32_t>(2u + rasz) > len) return;
    out->config_base = read_le_var(d + 2u, rasz);
    out->has_config = true;
}

inline void skip_power_desc(const uint8_t* d, uint8_t len, uint8_t* pos) {
    if (*pos >= len) return;
    const uint8_t pmask = d[(*pos)++];
    for (uint8_t bit = 0; bit < 7u; ++bit) {
        if ((pmask & (1u << bit)) == 0u) continue;
        while (*pos < len && (d[*pos] & 0x80u) != 0u) ++(*pos);
        if (*pos < len) ++(*pos);
    }
}

inline void parse_cftable(const uint8_t* d, uint8_t len, CisInfo* out) {
    if (len < 2u) return;
    uint8_t pos = 0;
    const uint8_t idx_byte = d[pos++];
    const uint8_t idx = static_cast<uint8_t>(idx_byte & 0x3Fu);
    const bool has_if = (idx_byte & 0x80u) != 0u;
    const bool is_def = (idx_byte & 0x40u) != 0u;
    if (has_if) {
        if (pos >= len) return;
        ++pos; // TPCE_IF
    }
    if (pos >= len) return;
    const uint8_t fs = d[pos++]; // TPCE_FS (feature selection byte)

    // Power description structures (bits 1:0 = count 0..3)
    const uint8_t pwr_cnt = static_cast<uint8_t>(fs & 0x03u);
    for (uint8_t i = 0; i < pwr_cnt; ++i) skip_power_desc(d, len, &pos);

    // Timing (bit 2)
    if ((fs & 0x04u) != 0u && pos < len) {
        const uint8_t t = d[pos++];
        if ((t & 0x03u) != 0x03u && pos < len) ++pos;
        if (((t >> 2) & 0x07u) != 0x07u && pos < len) ++pos;
        if (((t >> 5) & 0x07u) != 0x07u && pos < len) ++pos;
    }

    // I/O space description (bit 3)
    uint16_t io_base = 0;
    uint16_t io_len = 0;
    bool io_16 = true;
    bool got_io = false;
    if ((fs & 0x08u) != 0u && pos < len) {
        const uint8_t io = d[pos++];
        const uint8_t addr_lines = static_cast<uint8_t>(io & 0x1Fu);
        io_16 = (io & 0x40u) != 0u;
        if (addr_lines > 0u && addr_lines <= 12u) {
            io_len = static_cast<uint16_t>(1u << addr_lines);
            got_io = true;
        }
        if ((io & 0x80u) != 0u && pos < len) {
            const uint8_t rd = d[pos++];
            const uint8_t asz_code = static_cast<uint8_t>((rd >> 4) & 0x03u);
            const uint8_t lsz_code = static_cast<uint8_t>((rd >> 6) & 0x03u);
            const uint8_t asz = asz_code == 3u ? 4u : asz_code;
            const uint8_t lsz = lsz_code == 3u ? 4u : lsz_code;
            if (static_cast<uint32_t>(pos + asz + lsz) <= len) {
                if (asz > 0u) io_base = static_cast<uint16_t>(read_le_var(d + pos, asz));
                pos = static_cast<uint8_t>(pos + asz);
                if (lsz > 0u) io_len = static_cast<uint16_t>(read_le_var(d + pos, lsz) + 1u);
                got_io = (io_len > 0u);
            }
        }
    }

    // Prefer the first entry with an I/O window (or default entry if none seen yet).
    if (!out->has_cftable || (got_io && (!out->has_cftable || is_def))) {
        if (idx != 0u) out->config_index = idx;
        if (got_io) {
            out->io_base = io_base;
            out->io_len = io_len;
            out->io_16bit = io_16;
            out->has_cftable = true;
        } else if (!out->has_cftable) {
            out->has_cftable = true;
        }
    }
}

} // namespace detail

// Parses a compact CIS byte stream (even bytes already extracted from Attribute Memory).
inline bool parse_cis(const uint8_t* cis, size_t len, CisInfo* out) {
    if (!cis || !out || len < 2u) return false;
    *out = CisInfo{};
    size_t pos = 0;
    uint32_t tuples = 0;

    while (pos < len && tuples < 128u) {
        const uint8_t code = cis[pos++];
        if (code == kCisTplEnd) {
            out->valid = out->has_manfid || out->has_config || out->has_funcid || out->vers_count > 0u;
            return out->valid;
        }
        if (code == kCisTplNull) continue;
        if (pos >= len) break;
        const uint8_t link = cis[pos++];
        if (link == 0xFFu) break;
        if (pos + link > len) break;
        const uint8_t* body = cis + pos;
        ++tuples;

        switch (code) {
        case kCisTplVers1:
            detail::parse_vers1(body, link, out);
            break;
        case kCisTplManfId:
            if (link >= 4u) {
                out->manf_id = static_cast<uint16_t>(body[0]) | (static_cast<uint16_t>(body[1]) << 8);
                out->card_id = static_cast<uint16_t>(body[2]) | (static_cast<uint16_t>(body[3]) << 8);
                out->has_manfid = true;
            }
            break;
        case kCisTplFuncId:
            if (link >= 1u) {
                out->func_id = body[0];
                out->has_funcid = true;
            }
            break;
        case kCisTplFunce:
            // LAN Node ID (MAC): type=0x04, len=0x06, followed by 6 MAC bytes
            if (out->func_id == kFuncNetwork && link >= 8u && body[0] == 0x04u && body[1] == 0x06u) {
                for (size_t i = 0; i < 6u; ++i) out->mac[i] = body[2u + i];
                out->has_mac = true;
            }
            break;
        case kCisTplConfig:
            detail::parse_config(body, link, out);
            break;
        case kCisTplCfTableEntry:
            detail::parse_cftable(body, link, out);
            break;
        default:
            break;
        }
        pos += link;
    }

    out->valid = out->has_manfid || out->has_config || out->has_funcid || out->vers_count > 0u;
    return out->valid;
}

inline bool cis_contains_str(const CisInfo& cis, const char* needle) {
    if (!needle || !*needle) return false;
    for (uint8_t i = 0; i < cis.vers_count; ++i) {
        const char* hay = cis.vers[i];
        for (size_t h = 0; hay[h]; ++h) {
            size_t k = 0;
            while (needle[k] && hay[h + k] && hay[h + k] == needle[k]) ++k;
            if (!needle[k]) return true;
        }
    }
    return false;
}

} // namespace pcmcia
