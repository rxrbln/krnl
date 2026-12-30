// Reusable zero-dependency WebRTC real-time media transport library:
//   - STUN (RFC 5389) & ICE Candidates (RFC 5245 / RFC 8445)
//   - SDP (RFC 4566 / RFC 8829 JSEP) parser, formatter, and Offer/Answer engine
//   - RTP / RTCP (RFC 3550 / RFC 4585 / RFC 5104 / RFC 5285)
//   - H.264 (RFC 6184), Opus (RFC 7587), and VP9 (draft-ietf-payload-vp9) RTP packetizers/depacketizers
//   - SRTP / SRTCP (RFC 3711 AES_CM_128_HMAC_SHA1_80) & DTLS X.509 SHA-256 fingerprint/identity
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "crypto/aes.h"
#include "crypto/hmac.h"
#include "crypto/sha1.h"
#include "crypto/sha256.h"
#include "crypto/wipe.h"
#include "media/types.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace media::rtc {

// ============================================================================
// Internal low-level helpers (endian-safe, exception-free, UBSan-clean)
// ============================================================================
namespace detail {

inline void append_u8(std::vector<uint8_t>& out, uint8_t v) {
    out.push_back(v);
}

inline void append_be16(std::vector<uint8_t>& out, uint16_t v) {
    uint8_t b[2];
    abi::wr_be16(b, v);
    out.insert(out.end(), b, b + 2);
}

inline void append_be32(std::vector<uint8_t>& out, uint32_t v) {
    uint8_t b[4];
    abi::wr_be32(b, v);
    out.insert(out.end(), b, b + 4);
}

inline void append_be64(std::vector<uint8_t>& out, uint64_t v) {
    uint8_t b[8];
    abi::wr_be64(b, v);
    out.insert(out.end(), b, b + 8);
}

inline void append_bytes(std::vector<uint8_t>& out, const uint8_t* p, size_t n) {
    if (n > 0 && p) out.insert(out.end(), p, p + n);
}

// IEEE 802.3 / ISO 3309 CRC-32 (used by RFC 5389 STUN FINGERPRINT).
inline uint32_t crc32_ieee(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = static_cast<uint32_t>(-(static_cast<int32_t>(crc & 1u)));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

inline char ascii_lower(char c) {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

inline char ascii_upper(char c) {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
}

inline bool iequals(std::string_view a, std::string_view b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (ascii_lower(a[i]) != ascii_lower(b[i])) return false;
    }
    return true;
}

inline std::string_view trim(std::string_view s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n'))
        s.remove_prefix(1);
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n'))
        s.remove_suffix(1);
    return s;
}

inline std::vector<std::string_view> split_ws(std::string_view s) {
    std::vector<std::string_view> out;
    size_t i = 0;
    while (i < s.size()) {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) ++i;
        if (i >= s.size()) break;
        size_t start = i;
        while (i < s.size() && s[i] != ' ' && s[i] != '\t') ++i;
        out.push_back(s.substr(start, i - start));
    }
    return out;
}

inline bool parse_u64(std::string_view s, uint64_t& out) {
    if (s.empty()) return false;
    uint64_t v = 0;
    for (char c : s) {
        if (c < '0' || c > '9') return false;
        const uint64_t d = static_cast<uint64_t>(c - '0');
        if (v > (UINT64_MAX - d) / 10u) return false;
        v = v * 10u + d;
    }
    out = v;
    return true;
}

inline bool parse_u32(std::string_view s, uint32_t& out) {
    uint64_t v = 0;
    if (!parse_u64(s, v) || v > UINT32_MAX) return false;
    out = static_cast<uint32_t>(v);
    return true;
}

inline bool parse_u16(std::string_view s, uint16_t& out) {
    uint64_t v = 0;
    if (!parse_u64(s, v) || v > UINT16_MAX) return false;
    out = static_cast<uint16_t>(v);
    return true;
}

inline bool parse_u8(std::string_view s, uint8_t& out) {
    uint64_t v = 0;
    if (!parse_u64(s, v) || v > UINT8_MAX) return false;
    out = static_cast<uint8_t>(v);
    return true;
}

inline bool parse_hex_u16(std::string_view s, uint16_t& out) {
    if (s.empty() || s.size() > 4) return false;
    uint16_t v = 0;
    for (char c : s) {
        uint16_t d = 0;
        if (c >= '0' && c <= '9') d = static_cast<uint16_t>(c - '0');
        else if (c >= 'a' && c <= 'f') d = static_cast<uint16_t>(10 + (c - 'a'));
        else if (c >= 'A' && c <= 'F') d = static_cast<uint16_t>(10 + (c - 'A'));
        else return false;
        v = static_cast<uint16_t>((v << 4) | d);
    }
    out = v;
    return true;
}

inline std::string u64_to_str(uint64_t v) {
    if (v == 0) return "0";
    char buf[24];
    size_t n = 0;
    while (v > 0) {
        buf[n++] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    }
    std::string s(n, '0');
    for (size_t i = 0; i < n; ++i) s[i] = buf[n - 1 - i];
    return s;
}

inline std::string hex_u16_lower(uint16_t v) {
    static constexpr char kHex[] = "0123456789abcdef";
    if (v == 0) return "0";
    char buf[4];
    size_t n = 0;
    while (v > 0) {
        buf[n++] = kHex[v & 0xFu];
        v >>= 4;
    }
    std::string s(n, '0');
    for (size_t i = 0; i < n; ++i) s[i] = buf[n - 1 - i];
    return s;
}

inline std::string deterministic_token(uint64_t seed, std::string_view tag, size_t len) {
    static constexpr char kAlpha[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz";
    uint8_t sbuf[8];
    abi::wr_be64(sbuf, seed);
    uint8_t digest[crypto::Sha256::kHash];
    crypto::Sha256().update(sbuf, sizeof(sbuf)).update(tag.data(), tag.size()).final(digest);
    std::string out;
    out.reserve(len);
    for (size_t i = 0; i < len; ++i) {
        out.push_back(kAlpha[digest[i % sizeof(digest)] % 62u]);
    }
    return out;
}

inline uint32_t deterministic_u32(uint64_t seed, std::string_view tag) {
    uint8_t sbuf[8];
    abi::wr_be64(sbuf, seed);
    uint8_t digest[crypto::Sha256::kHash];
    crypto::Sha256().update(sbuf, sizeof(sbuf)).update(tag.data(), tag.size()).final(digest);
    uint32_t v = abi::rd_be32(digest);
    return v == 0 ? 1u : v;
}

} // namespace detail

// ============================================================================
// 4b. DTLS X.509 SHA-256 Fingerprint & Deterministic Self-Signed Identity
//     (placed before SDP so create_offer/create_answer can generate defaults)
// ============================================================================

struct DtlsFingerprint {
    // Exact RFC 8122 uppercase colon-separated SHA-256 fingerprint ("AA:BB:...").
    static std::string from_der(const uint8_t* der, size_t len) {
        static constexpr char kHex[] = "0123456789ABCDEF";
        uint8_t digest[crypto::Sha256::kHash];
        crypto::Sha256().update(der, len).final(digest);
        std::string out;
        out.reserve(crypto::Sha256::kHash * 3 - 1);
        for (size_t i = 0; i < crypto::Sha256::kHash; ++i) {
            if (i > 0) out.push_back(':');
            out.push_back(kHex[(digest[i] >> 4) & 0xFu]);
            out.push_back(kHex[digest[i] & 0xFu]);
        }
        return out;
    }

    static std::string from_der(const std::vector<uint8_t>& der) {
        return from_der(der.empty() ? nullptr : der.data(), der.size());
    }

    static bool verify(const uint8_t* der, size_t len, std::string_view expected_fp) {
        return detail::iequals(from_der(der, len), detail::trim(expected_fp));
    }

    static bool verify(const std::vector<uint8_t>& der, std::string_view expected_fp) {
        return verify(der.empty() ? nullptr : der.data(), der.size(), expected_fp);
    }
};

// Minimal ASN.1 DER builder for self-signed DTLS X.509v3 certificate identity.
struct DtlsIdentity {
    std::vector<uint8_t>    cert_der;
    std::array<uint8_t, 32> private_key{};
    std::string             fingerprint_sha256;

    ~DtlsIdentity() {
        crypto::wipe(private_key.data(), private_key.size());
    }

    static DtlsIdentity generate(std::string_view common_name = "brwsr-webrtc",
                                 uint64_t seed = 0x5745425254433031ULL) {
        DtlsIdentity id;

        // Derive deterministic 32-byte private key and public material via SHA-256.
        uint8_t sbuf[8];
        abi::wr_be64(sbuf, seed);
        crypto::Sha256().update("dtls-priv:", 10).update(sbuf, 8)
            .update(common_name.data(), common_name.size()).final(id.private_key.data());

        uint8_t pub_x[32], pub_y[32], serial_hash[32];
        crypto::Sha256().update("dtls-pubx:", 10).update(id.private_key.data(), 32).final(pub_x);
        crypto::Sha256().update("dtls-puby:", 10).update(id.private_key.data(), 32).final(pub_y);
        crypto::Sha256().update("dtls-ser:", 9).update(id.private_key.data(), 32).final(serial_hash);

        auto der_tlv = [](uint8_t tag, const std::vector<uint8_t>& val) {
            std::vector<uint8_t> out;
            out.push_back(tag);
            const size_t n = val.size();
            if (n < 0x80u) {
                out.push_back(static_cast<uint8_t>(n));
            } else if (n <= 0xFFu) {
                out.push_back(0x81u);
                out.push_back(static_cast<uint8_t>(n));
            } else {
                out.push_back(0x82u);
                out.push_back(static_cast<uint8_t>((n >> 8) & 0xFFu));
                out.push_back(static_cast<uint8_t>(n & 0xFFu));
            }
            detail::append_bytes(out, val.data(), val.size());
            return out;
        };

        auto concat = [](const std::vector<std::vector<uint8_t>>& parts) {
            std::vector<uint8_t> out;
            for (const auto& p : parts) detail::append_bytes(out, p.data(), p.size());
            return out;
        };

        // version [0] EXPLICIT INTEGER v3 (2)
        const auto version = der_tlv(0xA0, der_tlv(0x02, {0x02}));

        // serialNumber INTEGER (positive 8-byte serial)
        std::vector<uint8_t> ser(8);
        for (size_t i = 0; i < 8; ++i) ser[i] = serial_hash[i];
        ser[0] &= 0x7Fu;
        if (ser[0] == 0) ser[0] = 0x01;
        const auto serial = der_tlv(0x02, ser);

        // AlgorithmIdentifier: ecdsa-with-SHA256 (1.2.840.10045.4.3.2)
        const auto alg_ecdsa_sha256 = der_tlv(0x30, {
            0x06, 0x08, 0x2A, 0x86, 0x48, 0xCE, 0x3D, 0x04, 0x03, 0x02
        });

        // Name: SEQUENCE { SET { SEQUENCE { OID commonName (2.5.4.3), UTF8String cn } } }
        std::vector<uint8_t> cn_bytes(common_name.begin(), common_name.end());
        if (cn_bytes.empty()) cn_bytes = {'w', 'e', 'b', 'r', 't', 'c'};
        const auto oid_cn = std::vector<uint8_t>{0x06, 0x03, 0x55, 0x04, 0x03};
        const auto name = der_tlv(0x30, der_tlv(0x31, der_tlv(0x30, concat({oid_cn, der_tlv(0x0C, cn_bytes)}))));

        // Validity: UTCTime 2026-01-01 .. 2036-01-01
        const std::string t0 = "260101000000Z";
        const std::string t1 = "360101000000Z";
        const auto validity = der_tlv(0x30, concat({
            der_tlv(0x17, std::vector<uint8_t>(t0.begin(), t0.end())),
            der_tlv(0x17, std::vector<uint8_t>(t1.begin(), t1.end()))
        }));

        // SubjectPublicKeyInfo: id-ecPublicKey (1.2.840.10045.2.1) + prime256v1 (1.2.840.10045.3.1.7)
        const auto spki_alg = der_tlv(0x30, {
            0x06, 0x07, 0x2A, 0x86, 0x48, 0xCE, 0x3D, 0x02, 0x01,
            0x06, 0x08, 0x2A, 0x86, 0x48, 0xCE, 0x3D, 0x03, 0x01, 0x07
        });
        std::vector<uint8_t> pub_bitstr;
        pub_bitstr.reserve(66);
        pub_bitstr.push_back(0x00); // unused bits
        pub_bitstr.push_back(0x04); // uncompressed EC point
        detail::append_bytes(pub_bitstr, pub_x, 32);
        detail::append_bytes(pub_bitstr, pub_y, 32);
        const auto spki = der_tlv(0x30, concat({spki_alg, der_tlv(0x03, pub_bitstr)}));

        // TBSCertificate
        const auto tbs = der_tlv(0x30, concat({version, serial, alg_ecdsa_sha256, name, validity, name, spki}));

        // Deterministic self-signature DER SEQUENCE { INTEGER r, INTEGER s }
        uint8_t sig_r[32], sig_s[32];
        crypto::Hmac<crypto::Sha256>(id.private_key.data(), 32).update("r", 1).update(tbs.data(), tbs.size()).final(sig_r);
        crypto::Hmac<crypto::Sha256>(id.private_key.data(), 32).update("s", 1).update(tbs.data(), tbs.size()).final(sig_s);
        auto der_uint256 = [&](const uint8_t b[32]) {
            std::vector<uint8_t> v;
            if (b[0] & 0x80u) v.push_back(0x00);
            detail::append_bytes(v, b, 32);
            return der_tlv(0x02, v);
        };
        const auto sig_seq = der_tlv(0x30, concat({der_uint256(sig_r), der_uint256(sig_s)}));
        std::vector<uint8_t> sig_bitstr;
        sig_bitstr.reserve(1 + sig_seq.size());
        sig_bitstr.push_back(0x00);
        detail::append_bytes(sig_bitstr, sig_seq.data(), sig_seq.size());

        // Certificate ::= SEQUENCE { tbsCertificate, signatureAlgorithm, signatureValue }
        id.cert_der = der_tlv(0x30, concat({tbs, alg_ecdsa_sha256, der_tlv(0x03, sig_bitstr)}));
        id.fingerprint_sha256 = DtlsFingerprint::from_der(id.cert_der);
        return id;
    }
};

// ============================================================================
// 1. STUN (RFC 5389) & ICE Candidate Engine (RFC 5245 / RFC 8445)
// ============================================================================

constexpr uint32_t kStunMagicCookie    = 0x2112A442u;
constexpr uint32_t kStunFingerprintXor = 0x5354554Eu;
constexpr size_t   kStunHeaderSize     = 20;

// STUN Message Types (RFC 5389)
constexpr uint16_t kStunBindingRequest       = 0x0001u;
constexpr uint16_t kStunBindingIndication    = 0x0011u;
constexpr uint16_t kStunBindingResponse      = 0x0101u;
constexpr uint16_t kStunBindingErrorResponse = 0x0111u;

// STUN Attribute Types (RFC 5389 / RFC 5245 / RFC 8445)
constexpr uint16_t kStunAttrMappedAddress     = 0x0001u;
constexpr uint16_t kStunAttrUsername          = 0x0006u;
constexpr uint16_t kStunAttrMessageIntegrity  = 0x0008u;
constexpr uint16_t kStunAttrErrorCode         = 0x0009u;
constexpr uint16_t kStunAttrUnknownAttributes = 0x000Au;
constexpr uint16_t kStunAttrRealm             = 0x0014u;
constexpr uint16_t kStunAttrNonce             = 0x0015u;
constexpr uint16_t kStunAttrXorMappedAddress  = 0x0020u;
constexpr uint16_t kStunAttrPriority          = 0x0024u;
constexpr uint16_t kStunAttrUseCandidate      = 0x0025u;
constexpr uint16_t kStunAttrSoftware          = 0x8022u;
constexpr uint16_t kStunAttrAlternateServer   = 0x8023u;
constexpr uint16_t kStunAttrFingerprint       = 0x8028u;
constexpr uint16_t kStunAttrIceControlled     = 0x8029u;
constexpr uint16_t kStunAttrIceControlling    = 0x802Au;

constexpr uint8_t kStunFamilyIpv4 = 0x01u;
constexpr uint8_t kStunFamilyIpv6 = 0x02u;

struct StunAddress {
    uint8_t                 family = kStunFamilyIpv4;
    uint16_t                port = 0;
    std::array<uint8_t, 16> addr{};

    bool operator==(const StunAddress& o) const {
        if (family != o.family || port != o.port) return false;
        const size_t n = (family == kStunFamilyIpv6) ? 16u : 4u;
        return std::memcmp(addr.data(), o.addr.data(), n) == 0;
    }
    bool operator!=(const StunAddress& o) const { return !(*this == o); }

    static StunAddress ipv4(uint8_t a, uint8_t b, uint8_t c, uint8_t d, uint16_t p) {
        StunAddress out;
        out.family = kStunFamilyIpv4;
        out.port = p;
        out.addr[0] = a;
        out.addr[1] = b;
        out.addr[2] = c;
        out.addr[3] = d;
        return out;
    }

    static StunAddress ipv6(const std::array<uint8_t, 16>& bytes, uint16_t p) {
        StunAddress out;
        out.family = kStunFamilyIpv6;
        out.port = p;
        out.addr = bytes;
        return out;
    }

    static bool from_string(std::string_view ip, uint16_t port, StunAddress& out) {
        out = StunAddress{};
        out.port = port;
        if (ip.find(':') == std::string_view::npos) {
            // IPv4: a.b.c.d
            out.family = kStunFamilyIpv4;
            size_t pos = 0;
            for (int part = 0; part < 4; ++part) {
                size_t dot = (part < 3) ? ip.find('.', pos) : ip.size();
                if (dot == std::string_view::npos) return false;
                if (part == 3 && ip.find('.', pos) != std::string_view::npos) return false;
                uint8_t octet = 0;
                if (!detail::parse_u8(ip.substr(pos, dot - pos), octet)) return false;
                out.addr[static_cast<size_t>(part)] = octet;
                pos = dot + 1;
            }
            return true;
        }

        // IPv6 with optional "::" zero compression
        out.family = kStunFamilyIpv6;
        uint16_t words[8]{};
        const size_t dcolon = ip.find("::");
        if (dcolon != std::string_view::npos && ip.find("::", dcolon + 2) != std::string_view::npos)
            return false; // multiple "::"

        auto parse_groups = [](std::string_view seg, uint16_t* dst, size_t max_n, size_t& count) -> bool {
            count = 0;
            if (seg.empty()) return true;
            size_t p = 0;
            while (p <= seg.size()) {
                if (count >= max_n) return false;
                size_t colon = seg.find(':', p);
                const size_t end = (colon == std::string_view::npos) ? seg.size() : colon;
                uint16_t val = 0;
                if (!detail::parse_hex_u16(seg.substr(p, end - p), val)) return false;
                dst[count++] = val;
                if (colon == std::string_view::npos) break;
                p = colon + 1;
            }
            return true;
        };

        if (dcolon == std::string_view::npos) {
            size_t n = 0;
            if (!parse_groups(ip, words, 8, n) || n != 8) return false;
        } else {
            uint16_t left[8]{}, right[8]{};
            size_t nl = 0, nr = 0;
            if (!parse_groups(ip.substr(0, dcolon), left, 8, nl)) return false;
            if (!parse_groups(ip.substr(dcolon + 2), right, 8, nr)) return false;
            if (nl + nr > 7) return false; // "::" must compress at least 1 group
            for (size_t i = 0; i < nl; ++i) words[i] = left[i];
            for (size_t i = 0; i < nr; ++i) words[8 - nr + i] = right[i];
        }

        for (size_t i = 0; i < 8; ++i) {
            abi::wr_be16(out.addr.data() + i * 2, words[i]);
        }
        return true;
    }

    std::string ip_string() const {
        if (family == kStunFamilyIpv4) {
            return detail::u64_to_str(addr[0]) + "." + detail::u64_to_str(addr[1]) + "." +
                   detail::u64_to_str(addr[2]) + "." + detail::u64_to_str(addr[3]);
        }
        uint16_t w[8];
        for (size_t i = 0; i < 8; ++i) w[i] = abi::rd_be16(addr.data() + i * 2);
        // Find longest run of >= 2 zeros (RFC 5952)
        size_t best_pos = 8, best_len = 0;
        for (size_t i = 0; i < 8; ) {
            if (w[i] != 0) { ++i; continue; }
            size_t j = i;
            while (j < 8 && w[j] == 0) ++j;
            if (j - i >= 2 && j - i > best_len) {
                best_pos = i;
                best_len = j - i;
            }
            i = j;
        }
        std::string s;
        for (size_t i = 0; i < 8; ) {
            if (best_len >= 2 && i == best_pos) {
                s += "::";
                i += best_len;
                continue;
            }
            if (!s.empty() && s.back() != ':') s.push_back(':');
            s += detail::hex_u16_lower(w[i]);
            ++i;
        }
        return s;
    }
};

struct StunAttribute {
    uint16_t             type = 0;
    std::vector<uint8_t> value;
};

struct StunMessage {
    // Exact 20-byte RFC 5389 header
    uint16_t                type = 0;
    uint16_t                length = 0;
    uint32_t                magic_cookie = kStunMagicCookie;
    std::array<uint8_t, 12> transaction_id{};

    // Raw parsed attributes (in wire order)
    std::vector<StunAttribute> attributes;

    // Decoded convenience fields
    std::string             username;
    std::string             software;
    bool                    has_mapped_address = false;
    StunAddress             mapped_address{};
    bool                    has_xor_mapped_address = false;
    StunAddress             xor_mapped_address{};
    bool                    has_priority = false;
    uint32_t                priority = 0;
    bool                    use_candidate = false;
    bool                    has_ice_controlling = false;
    uint64_t                ice_controlling = 0;
    bool                    has_ice_controlled = false;
    uint64_t                ice_controlled = 0;
    bool                    has_error_code = false;
    uint16_t                error_code = 0;
    std::string             error_reason;
    bool                    has_message_integrity = false;
    std::array<uint8_t, 20> message_integrity{};
    size_t                  message_integrity_offset = 0;
    bool                    has_fingerprint = false;
    uint32_t                fingerprint = 0;
    size_t                  fingerprint_offset = 0;

    bool is_request() const          { return (type & 0x0110u) == 0x0000u; }
    bool is_indication() const       { return (type & 0x0110u) == 0x0010u; }
    bool is_success_response() const { return (type & 0x0110u) == 0x0100u; }
    bool is_error_response() const   { return (type & 0x0110u) == 0x0110u; }

    static bool is_stun_packet(const uint8_t* data, size_t size) {
        if (!data || size < kStunHeaderSize) return false;
        if ((data[0] & 0xC0u) != 0) return false;
        if (abi::rd_be32(data + 4) != kStunMagicCookie) return false;
        const uint16_t len = abi::rd_be16(data + 2);
        return (len & 3u) == 0 && (kStunHeaderSize + len) <= size;
    }
};

namespace detail {

inline void append_stun_attr(std::vector<uint8_t>& buf, uint16_t type, const uint8_t* val, uint16_t len) {
    append_be16(buf, type);
    append_be16(buf, len);
    append_bytes(buf, val, len);
    const size_t pad = (4u - (len & 3u)) & 3u;
    for (size_t i = 0; i < pad; ++i) buf.push_back(0);
}

inline void encode_stun_addr(const StunAddress& addr, bool xor_addr,
                             const std::array<uint8_t, 12>& txid,
                             std::vector<uint8_t>& out) {
    out.clear();
    out.push_back(0x00);
    out.push_back(addr.family);
    const uint16_t port = xor_addr ? static_cast<uint16_t>(addr.port ^ (kStunMagicCookie >> 16)) : addr.port;
    append_be16(out, port);

    uint8_t cookie[4];
    abi::wr_be32(cookie, kStunMagicCookie);

    const size_t n = (addr.family == kStunFamilyIpv6) ? 16u : 4u;
    for (size_t i = 0; i < n; ++i) {
        uint8_t b = addr.addr[i];
        if (xor_addr) {
            b ^= (i < 4) ? cookie[i] : txid[i - 4];
        }
        out.push_back(b);
    }
}

inline bool decode_stun_addr(const uint8_t* val, size_t len, bool xor_addr,
                             const std::array<uint8_t, 12>& txid,
                             StunAddress& out) {
    if (len < 8) return false;
    out = StunAddress{};
    out.family = val[1];
    if (out.family != kStunFamilyIpv4 && out.family != kStunFamilyIpv6) return false;
    const size_t addr_len = (out.family == kStunFamilyIpv6) ? 16u : 4u;
    if (len < 4u + addr_len) return false;

    const uint16_t raw_port = abi::rd_be16(val + 2);
    out.port = xor_addr ? static_cast<uint16_t>(raw_port ^ (kStunMagicCookie >> 16)) : raw_port;

    uint8_t cookie[4];
    abi::wr_be32(cookie, kStunMagicCookie);
    for (size_t i = 0; i < addr_len; ++i) {
        uint8_t b = val[4 + i];
        if (xor_addr) {
            b ^= (i < 4) ? cookie[i] : txid[i - 4];
        }
        out.addr[i] = b;
    }
    return true;
}

inline void finalize_stun_packet(std::vector<uint8_t>& pkt,
                                 std::string_view integrity_key,
                                 bool add_fingerprint) {
    if (!integrity_key.empty()) {
        // RFC 5389 §15.4: length covers up to and including MESSAGE-INTEGRITY (24 bytes).
        const uint16_t mi_len = static_cast<uint16_t>((pkt.size() + 24u) - kStunHeaderSize);
        abi::wr_be16(pkt.data() + 2, mi_len);
        uint8_t hmac_out[crypto::Sha1::kHash];
        crypto::hmac<crypto::Sha1>(hmac_out, integrity_key.data(), integrity_key.size(),
                                   pkt.data(), pkt.size());
        append_stun_attr(pkt, kStunAttrMessageIntegrity, hmac_out, 20);
        crypto::wipe(hmac_out, sizeof(hmac_out));
    }

    if (add_fingerprint) {
        // RFC 5389 §15.5: length covers up to and including FINGERPRINT (8 bytes).
        const uint16_t fp_len = static_cast<uint16_t>((pkt.size() + 8u) - kStunHeaderSize);
        abi::wr_be16(pkt.data() + 2, fp_len);
        const uint32_t fp = crc32_ieee(pkt.data(), pkt.size()) ^ kStunFingerprintXor;
        uint8_t fp_bytes[4];
        abi::wr_be32(fp_bytes, fp);
        append_stun_attr(pkt, kStunAttrFingerprint, fp_bytes, 4);
    }

    abi::wr_be16(pkt.data() + 2, static_cast<uint16_t>(pkt.size() - kStunHeaderSize));
}

} // namespace detail

inline std::vector<uint8_t> build_binding_request(
    const std::array<uint8_t, 12>& transaction_id,
    std::string_view username = {},
    std::string_view password = {},
    uint32_t priority = 0,
    bool use_candidate = false,
    bool ice_controlling = false,
    uint64_t tie_breaker = 0,
    bool add_fingerprint = true)
{
    std::vector<uint8_t> pkt;
    pkt.reserve(128);
    detail::append_be16(pkt, kStunBindingRequest);
    detail::append_be16(pkt, 0); // length patched during finalization
    detail::append_be32(pkt, kStunMagicCookie);
    detail::append_bytes(pkt, transaction_id.data(), 12);

    if (!username.empty()) {
        detail::append_stun_attr(pkt, kStunAttrUsername,
                                 reinterpret_cast<const uint8_t*>(username.data()),
                                 static_cast<uint16_t>(username.size()));
    }
    if (priority != 0) {
        uint8_t b[4];
        abi::wr_be32(b, priority);
        detail::append_stun_attr(pkt, kStunAttrPriority, b, 4);
    }
    if (use_candidate) {
        detail::append_stun_attr(pkt, kStunAttrUseCandidate, nullptr, 0);
    }
    if (tie_breaker != 0) {
        uint8_t b[8];
        abi::wr_be64(b, tie_breaker);
        detail::append_stun_attr(pkt,
                                 ice_controlling ? kStunAttrIceControlling : kStunAttrIceControlled,
                                 b, 8);
    }

    detail::finalize_stun_packet(pkt, password, add_fingerprint);
    return pkt;
}

inline std::vector<uint8_t> build_binding_response(
    const std::array<uint8_t, 12>& transaction_id,
    const StunAddress& mapped_address,
    std::string_view password = {},
    bool include_legacy_mapped_address = false,
    bool add_fingerprint = true)
{
    std::vector<uint8_t> pkt;
    pkt.reserve(128);
    detail::append_be16(pkt, kStunBindingResponse);
    detail::append_be16(pkt, 0);
    detail::append_be32(pkt, kStunMagicCookie);
    detail::append_bytes(pkt, transaction_id.data(), 12);

    std::vector<uint8_t> enc;
    detail::encode_stun_addr(mapped_address, true, transaction_id, enc);
    detail::append_stun_attr(pkt, kStunAttrXorMappedAddress, enc.data(), static_cast<uint16_t>(enc.size()));

    if (include_legacy_mapped_address) {
        detail::encode_stun_addr(mapped_address, false, transaction_id, enc);
        detail::append_stun_attr(pkt, kStunAttrMappedAddress, enc.data(), static_cast<uint16_t>(enc.size()));
    }

    detail::finalize_stun_packet(pkt, password, add_fingerprint);
    return pkt;
}

inline bool parse_stun(const uint8_t* data, size_t size, StunMessage& out) {
    out = StunMessage{};
    if (!StunMessage::is_stun_packet(data, size)) return false;

    out.type = abi::rd_be16(data);
    out.length = abi::rd_be16(data + 2);
    out.magic_cookie = abi::rd_be32(data + 4);
    std::memcpy(out.transaction_id.data(), data + 8, 12);

    const size_t total = kStunHeaderSize + out.length;
    size_t pos = kStunHeaderSize;
    while (pos < total) {
        if (total - pos < 4) return false;
        const size_t attr_offset = pos;
        const uint16_t attr_type = abi::rd_be16(data + pos);
        const uint16_t attr_len  = abi::rd_be16(data + pos + 2);
        pos += 4;
        if (attr_len > total - pos) return false;

        const uint8_t* val = data + pos;
        StunAttribute raw;
        raw.type = attr_type;
        if (attr_len > 0) raw.value.assign(val, val + attr_len);
        out.attributes.push_back(std::move(raw));

        switch (attr_type) {
        case kStunAttrUsername:
            out.username.assign(reinterpret_cast<const char*>(val), attr_len);
            break;
        case kStunAttrSoftware:
            out.software.assign(reinterpret_cast<const char*>(val), attr_len);
            break;
        case kStunAttrMappedAddress:
            if (detail::decode_stun_addr(val, attr_len, false, out.transaction_id, out.mapped_address))
                out.has_mapped_address = true;
            break;
        case kStunAttrXorMappedAddress:
            if (detail::decode_stun_addr(val, attr_len, true, out.transaction_id, out.xor_mapped_address))
                out.has_xor_mapped_address = true;
            break;
        case kStunAttrPriority:
            if (attr_len == 4) {
                out.has_priority = true;
                out.priority = abi::rd_be32(val);
            }
            break;
        case kStunAttrUseCandidate:
            out.use_candidate = true;
            break;
        case kStunAttrIceControlling:
            if (attr_len == 8) {
                out.has_ice_controlling = true;
                out.ice_controlling = abi::rd_be64(val);
            }
            break;
        case kStunAttrIceControlled:
            if (attr_len == 8) {
                out.has_ice_controlled = true;
                out.ice_controlled = abi::rd_be64(val);
            }
            break;
        case kStunAttrErrorCode:
            if (attr_len >= 4) {
                out.has_error_code = true;
                const uint16_t cls = static_cast<uint16_t>(val[2] & 0x07u);
                const uint16_t num = val[3];
                out.error_code = static_cast<uint16_t>(cls * 100u + num);
                if (attr_len > 4)
                    out.error_reason.assign(reinterpret_cast<const char*>(val + 4), attr_len - 4);
            }
            break;
        case kStunAttrMessageIntegrity:
            if (attr_len == 20) {
                out.has_message_integrity = true;
                out.message_integrity_offset = attr_offset;
                std::memcpy(out.message_integrity.data(), val, 20);
            }
            break;
        case kStunAttrFingerprint:
            if (attr_len == 4) {
                out.has_fingerprint = true;
                out.fingerprint_offset = attr_offset;
                out.fingerprint = abi::rd_be32(val);
            }
            break;
        default:
            break;
        }

        const size_t padded = (static_cast<size_t>(attr_len) + 3u) & ~size_t{3u};
        if (padded > total - pos) return false;
        pos += padded;
    }
    return true;
}

inline bool parse_stun(const std::vector<uint8_t>& pkt, StunMessage& out) {
    return parse_stun(pkt.empty() ? nullptr : pkt.data(), pkt.size(), out);
}

inline bool verify_stun_integrity(const uint8_t* data, size_t size, std::string_view key) {
    StunMessage msg;
    if (!parse_stun(data, size, msg) || !msg.has_message_integrity) return false;
    if (msg.message_integrity_offset < kStunHeaderSize) return false;

    // Header length must reflect the end of MESSAGE-INTEGRITY (attr_offset + 24 - 20).
    const uint16_t adjusted_len = static_cast<uint16_t>(msg.message_integrity_offset + 4u);
    uint8_t hdr4[4] = {data[0], data[1], 0, 0};
    abi::wr_be16(hdr4 + 2, adjusted_len);

    uint8_t expected[crypto::Sha1::kHash];
    crypto::Hmac<crypto::Sha1>(key.data(), key.size())
        .update(hdr4, 4)
        .update(data + 4, msg.message_integrity_offset - 4)
        .final(expected);

    const bool ok = crypto::equal(expected, msg.message_integrity.data(), 20);
    crypto::wipe(expected, sizeof(expected));
    return ok;
}

inline bool verify_stun_integrity(const std::vector<uint8_t>& pkt, std::string_view key) {
    return verify_stun_integrity(pkt.empty() ? nullptr : pkt.data(), pkt.size(), key);
}

inline bool verify_stun_fingerprint(const uint8_t* data, size_t size) {
    StunMessage msg;
    if (!parse_stun(data, size, msg) || !msg.has_fingerprint) return false;
    const size_t total = kStunHeaderSize + msg.length;
    // RFC 5389 §15.5: FINGERPRINT must be the last attribute in the message.
    if (msg.fingerprint_offset + 8u != total) return false;
    const uint32_t computed = detail::crc32_ieee(data, msg.fingerprint_offset) ^ kStunFingerprintXor;
    return computed == msg.fingerprint;
}

inline bool verify_stun_fingerprint(const std::vector<uint8_t>& pkt) {
    return verify_stun_fingerprint(pkt.empty() ? nullptr : pkt.data(), pkt.size());
}

// ICE Candidate (RFC 5245 §15.1 / RFC 8445 §5.1)
struct IceCandidate {
    std::string foundation;
    uint32_t    component = 1;
    std::string protocol = "udp";
    uint32_t    priority = 0;
    std::string ip;
    uint16_t    port = 0;
    std::string type = "host"; // "host", "srflx", "prflx", "relay"
    std::string related_addr;
    uint16_t    related_port = 0;
    std::string tcp_type;
    int         generation = -1;
    std::string ufrag;
    std::vector<std::pair<std::string, std::string>> extensions;

    static uint32_t default_type_preference(std::string_view typ) {
        if (detail::iequals(typ, "host"))  return 126u;
        if (detail::iequals(typ, "prflx")) return 110u;
        if (detail::iequals(typ, "srflx")) return 100u;
        return 0u; // relay
    }

    // RFC 8445 §5.1.2.1 priority formula.
    static uint32_t compute_priority(uint32_t type_pref, uint32_t local_pref, uint32_t comp_id) {
        const uint32_t c = (comp_id >= 1 && comp_id <= 256) ? (256u - comp_id) : 0u;
        return ((type_pref & 0x7Fu) << 24) | ((local_pref & 0xFFFFu) << 8) | (c & 0xFFu);
    }

    static bool parse(std::string_view line, IceCandidate& out) {
        out = IceCandidate{};
        line = detail::trim(line);
        if (line.rfind("a=", 0) == 0) line.remove_prefix(2);
        if (line.rfind("candidate:", 0) == 0) line.remove_prefix(10);

        const auto toks = detail::split_ws(line);
        if (toks.size() < 8) return false;

        out.foundation = std::string(toks[0]);
        if (!detail::parse_u32(toks[1], out.component) || out.component == 0) return false;
        out.protocol = std::string(toks[2]);
        for (char& c : out.protocol) c = detail::ascii_lower(c);
        if (!detail::parse_u32(toks[3], out.priority)) return false;
        out.ip = std::string(toks[4]);
        if (!detail::parse_u16(toks[5], out.port)) return false;
        if (!detail::iequals(toks[6], "typ")) return false;
        out.type = std::string(toks[7]);
        for (char& c : out.type) c = detail::ascii_lower(c);

        for (size_t i = 8; i + 1 < toks.size(); i += 2) {
            const std::string_view k = toks[i];
            const std::string_view v = toks[i + 1];
            if (detail::iequals(k, "raddr")) {
                out.related_addr = std::string(v);
            } else if (detail::iequals(k, "rport")) {
                if (!detail::parse_u16(v, out.related_port)) return false;
            } else if (detail::iequals(k, "tcptype")) {
                out.tcp_type = std::string(v);
            } else if (detail::iequals(k, "generation")) {
                uint32_t g = 0;
                if (!detail::parse_u32(v, g)) return false;
                out.generation = static_cast<int>(g);
            } else if (detail::iequals(k, "ufrag")) {
                out.ufrag = std::string(v);
            } else {
                out.extensions.emplace_back(std::string(k), std::string(v));
            }
        }
        return true;
    }

    std::string format() const {
        std::string s = "candidate:";
        s += foundation.empty() ? "1" : foundation;
        s += " " + detail::u64_to_str(component);
        s += " " + (protocol.empty() ? std::string("udp") : protocol);
        s += " " + detail::u64_to_str(priority);
        s += " " + ip;
        s += " " + detail::u64_to_str(port);
        s += " typ " + (type.empty() ? std::string("host") : type);
        if (!related_addr.empty()) {
            s += " raddr " + related_addr + " rport " + detail::u64_to_str(related_port);
        }
        if (!tcp_type.empty()) s += " tcptype " + tcp_type;
        if (generation >= 0)   s += " generation " + detail::u64_to_str(static_cast<uint64_t>(generation));
        if (!ufrag.empty())    s += " ufrag " + ufrag;
        for (const auto& kv : extensions) {
            s += " " + kv.first + " " + kv.second;
        }
        return s;
    }
};

inline bool parse_ice_candidate(std::string_view line, IceCandidate& out) {
    return IceCandidate::parse(line, out);
}

inline std::string format_ice_candidate(const IceCandidate& c) {
    return c.format();
}

// ============================================================================
// 2. SDP (RFC 4566 / RFC 8829 JSEP) Parser & Offer/Answer Generator
// ============================================================================

struct SdpCodec {
    uint8_t                  pt = 0;
    std::string              name;
    uint32_t                 clock_rate = 0;
    uint32_t                 channels = 0;
    std::string              fmtp;
    std::vector<std::string> rtcp_fb;
};

struct SdpMedia {
    std::string               kind; // "audio", "video", "application"
    uint16_t                  port = 9;
    std::string               proto = "UDP/TLS/RTP/SAVPF";
    std::vector<std::string>  fmts; // non-numeric formats (e.g. "webrtc-datachannel")
    std::string               connection = "IN IP4 0.0.0.0";
    std::string               mid;
    std::string               direction = "sendrecv"; // sendrecv, sendonly, recvonly, inactive
    std::string               ice_ufrag;
    std::string               ice_pwd;
    std::string               ice_options = "trickle";
    std::string               fingerprint_algo = "sha-256";
    std::string               fingerprint_sha256;
    std::string               setup = "actpass"; // actpass, active, passive
    bool                      rtcp_mux = true;
    bool                      rtcp_rsize = false;
    std::vector<SdpCodec>     codecs;
    uint32_t                  ssrc = 0;
    std::string               cname;
    std::string               msid;
    uint16_t                  sctp_port = 0;
    uint32_t                  max_message_size = 0;
    std::vector<IceCandidate> candidates;

    SdpCodec* find_codec(uint8_t pt) {
        for (auto& c : codecs) {
            if (c.pt == pt) return &c;
        }
        return nullptr;
    }
    const SdpCodec* find_codec(uint8_t pt) const {
        for (const auto& c : codecs) {
            if (c.pt == pt) return &c;
        }
        return nullptr;
    }
    const SdpCodec* find_codec_by_name(std::string_view name) const {
        for (const auto& c : codecs) {
            if (detail::iequals(c.name, name)) return &c;
        }
        return nullptr;
    }
};

struct SdpSession {
    int                      version = 0;
    std::string              origin_user = "-";
    std::string              session_id = "4611731400430051336";
    uint64_t                 session_version = 2;
    std::string              origin_addr = "127.0.0.1";
    std::string              session_name = "-";
    std::string              timing = "0 0";
    std::vector<std::string> bundle_mids;
    std::string              msid_semantic = "WMS";

    // Optional session-level attributes inherited by media sections if omitted there
    std::string              ice_ufrag;
    std::string              ice_pwd;
    std::string              ice_options;
    std::string              fingerprint_algo = "sha-256";
    std::string              fingerprint_sha256;

    std::vector<SdpMedia>    media;

    const SdpMedia* find_media(std::string_view kind) const {
        for (const auto& m : media) {
            if (detail::iequals(m.kind, kind)) return &m;
        }
        return nullptr;
    }

    static bool parse(std::string_view text, SdpSession& out);
    static SdpSession parse_sdp(std::string_view text);
    std::string format() const;
    static SdpSession create_offer(bool has_audio, bool has_video, bool has_datachannel,
                                   std::string_view fingerprint_sha256 = {},
                                   std::string_view ice_ufrag = {},
                                   std::string_view ice_pwd = {},
                                   uint64_t seed = 0x5745425254434F46ULL);
    static SdpSession create_answer(const SdpSession& remote_offer,
                                    std::string_view fingerprint_sha256 = {},
                                    std::string_view ice_ufrag = {},
                                    std::string_view ice_pwd = {},
                                    uint64_t seed = 0x574542525443414EULL);
};

inline bool parse_sdp(std::string_view text, SdpSession& out) {
    out = SdpSession{};
    out.msid_semantic.clear();
    out.bundle_mids.clear();

    SdpMedia* cur = nullptr;
    size_t pos = 0;
    bool saw_version = false;

    while (pos < text.size()) {
        size_t nl = text.find('\n', pos);
        if (nl == std::string_view::npos) nl = text.size();
        std::string_view line = text.substr(pos, nl - pos);
        pos = (nl < text.size()) ? (nl + 1) : text.size();
        if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
        if (line.size() < 2 || line[1] != '=') continue;

        const char key = line[0];
        const std::string_view val = line.substr(2);

        if (key == 'v') {
            uint32_t v = 0;
            if (detail::parse_u32(val, v)) {
                out.version = static_cast<int>(v);
                saw_version = true;
            }
        } else if (key == 'o') {
            const auto toks = detail::split_ws(val);
            if (toks.size() >= 6) {
                out.origin_user = std::string(toks[0]);
                out.session_id = std::string(toks[1]);
                detail::parse_u64(toks[2], out.session_version);
                out.origin_addr = std::string(toks[5]);
            }
        } else if (key == 's') {
            out.session_name = std::string(val);
        } else if (key == 't') {
            out.timing = std::string(val);
        } else if (key == 'c') {
            if (cur) cur->connection = std::string(val);
        } else if (key == 'm') {
            const auto toks = detail::split_ws(val);
            if (toks.size() < 4) continue;
            SdpMedia m;
            m.kind = std::string(toks[0]);
            detail::parse_u16(toks[1], m.port);
            m.proto = std::string(toks[2]);
            m.rtcp_mux = false;
            m.rtcp_rsize = false;
            m.ice_ufrag = out.ice_ufrag;
            m.ice_pwd = out.ice_pwd;
            m.ice_options = out.ice_options;
            m.fingerprint_algo = out.fingerprint_algo;
            m.fingerprint_sha256 = out.fingerprint_sha256;
            for (size_t i = 3; i < toks.size(); ++i) {
                uint8_t pt = 0;
                if (detail::iequals(m.kind, "application") || !detail::parse_u8(toks[i], pt)) {
                    m.fmts.emplace_back(toks[i]);
                } else {
                    SdpCodec c;
                    c.pt = pt;
                    m.codecs.push_back(std::move(c));
                }
            }
            out.media.push_back(std::move(m));
            cur = &out.media.back();
        } else if (key == 'a') {
            const size_t colon = val.find(':');
            const std::string_view attr = (colon == std::string_view::npos) ? val : val.substr(0, colon);
            const std::string_view aval = (colon == std::string_view::npos) ? std::string_view{} : val.substr(colon + 1);

            if (!cur) {
                if (attr == "group") {
                    const auto toks = detail::split_ws(aval);
                    if (toks.size() >= 2 && detail::iequals(toks[0], "BUNDLE")) {
                        for (size_t i = 1; i < toks.size(); ++i)
                            out.bundle_mids.emplace_back(toks[i]);
                    }
                } else if (attr == "msid-semantic") {
                    out.msid_semantic = std::string(detail::trim(aval));
                } else if (attr == "ice-ufrag") {
                    out.ice_ufrag = std::string(aval);
                } else if (attr == "ice-pwd") {
                    out.ice_pwd = std::string(aval);
                } else if (attr == "ice-options") {
                    out.ice_options = std::string(aval);
                } else if (attr == "fingerprint") {
                    const auto toks = detail::split_ws(aval);
                    if (toks.size() >= 2) {
                        out.fingerprint_algo = std::string(toks[0]);
                        out.fingerprint_sha256 = std::string(toks[1]);
                    }
                }
                continue;
            }

            if (attr == "mid") {
                cur->mid = std::string(aval);
            } else if (attr == "sendrecv" || attr == "sendonly" || attr == "recvonly" || attr == "inactive") {
                cur->direction = std::string(attr);
            } else if (attr == "ice-ufrag") {
                cur->ice_ufrag = std::string(aval);
            } else if (attr == "ice-pwd") {
                cur->ice_pwd = std::string(aval);
            } else if (attr == "ice-options") {
                cur->ice_options = std::string(aval);
            } else if (attr == "fingerprint") {
                const auto toks = detail::split_ws(aval);
                if (toks.size() >= 2) {
                    cur->fingerprint_algo = std::string(toks[0]);
                    cur->fingerprint_sha256 = std::string(toks[1]);
                }
            } else if (attr == "setup") {
                cur->setup = std::string(aval);
            } else if (attr == "rtcp-mux") {
                cur->rtcp_mux = true;
            } else if (attr == "rtcp-rsize") {
                cur->rtcp_rsize = true;
            } else if (attr == "rtpmap") {
                const auto toks = detail::split_ws(aval);
                uint8_t pt = 0;
                if (toks.size() >= 2 && detail::parse_u8(toks[0], pt)) {
                    SdpCodec* c = cur->find_codec(pt);
                    if (!c) {
                        cur->codecs.push_back(SdpCodec{pt, {}, 0, 0, {}, {}});
                        c = &cur->codecs.back();
                    }
                    const std::string_view spec = toks[1];
                    const size_t s1 = spec.find('/');
                    if (s1 != std::string_view::npos) {
                        c->name = std::string(spec.substr(0, s1));
                        const size_t s2 = spec.find('/', s1 + 1);
                        if (s2 == std::string_view::npos) {
                            detail::parse_u32(spec.substr(s1 + 1), c->clock_rate);
                        } else {
                            detail::parse_u32(spec.substr(s1 + 1, s2 - (s1 + 1)), c->clock_rate);
                            detail::parse_u32(spec.substr(s2 + 1), c->channels);
                        }
                    } else {
                        c->name = std::string(spec);
                    }
                }
            } else if (attr == "fmtp") {
                const size_t sp = aval.find(' ');
                uint8_t pt = 0;
                if (sp != std::string_view::npos && detail::parse_u8(aval.substr(0, sp), pt)) {
                    if (SdpCodec* c = cur->find_codec(pt)) {
                        c->fmtp = std::string(detail::trim(aval.substr(sp + 1)));
                    }
                }
            } else if (attr == "rtcp-fb") {
                const size_t sp = aval.find(' ');
                uint8_t pt = 0;
                if (sp != std::string_view::npos && detail::parse_u8(aval.substr(0, sp), pt)) {
                    if (SdpCodec* c = cur->find_codec(pt)) {
                        c->rtcp_fb.emplace_back(detail::trim(aval.substr(sp + 1)));
                    }
                }
            } else if (attr == "ssrc") {
                const size_t sp = aval.find(' ');
                uint32_t ssrc_val = 0;
                if (sp != std::string_view::npos && detail::parse_u32(aval.substr(0, sp), ssrc_val)) {
                    if (cur->ssrc == 0) cur->ssrc = ssrc_val;
                    const std::string_view rest = detail::trim(aval.substr(sp + 1));
                    if (rest.rfind("cname:", 0) == 0 && cur->ssrc == ssrc_val) {
                        cur->cname = std::string(rest.substr(6));
                    } else if (rest.rfind("msid:", 0) == 0 && cur->ssrc == ssrc_val && cur->msid.empty()) {
                        cur->msid = std::string(rest.substr(5));
                    }
                }
            } else if (attr == "msid") {
                cur->msid = std::string(detail::trim(aval));
            } else if (attr == "sctp-port") {
                detail::parse_u16(detail::trim(aval), cur->sctp_port);
            } else if (attr == "max-message-size") {
                detail::parse_u32(detail::trim(aval), cur->max_message_size);
            } else if (attr == "candidate") {
                IceCandidate cand;
                if (IceCandidate::parse(val, cand)) {
                    cur->candidates.push_back(std::move(cand));
                }
            }
        }
    }
    return saw_version && !out.media.empty();
}

inline SdpSession parse_sdp(std::string_view text) {
    SdpSession s;
    parse_sdp(text, s);
    return s;
}

inline std::string format_sdp(const SdpSession& s) {
    std::string out;
    out.reserve(2048);
    out += "v=" + detail::u64_to_str(static_cast<uint64_t>(s.version)) + "\r\n";
    out += "o=" + s.origin_user + " " + s.session_id + " " + detail::u64_to_str(s.session_version)
        + " IN IP4 " + s.origin_addr + "\r\n";
    out += "s=" + s.session_name + "\r\n";
    out += "t=" + s.timing + "\r\n";

    if (!s.bundle_mids.empty()) {
        out += "a=group:BUNDLE";
        for (const auto& mid : s.bundle_mids) out += " " + mid;
        out += "\r\n";
    }
    if (!s.msid_semantic.empty()) {
        out += "a=msid-semantic: " + s.msid_semantic + "\r\n";
    }

    for (const auto& m : s.media) {
        out += "m=" + m.kind + " " + detail::u64_to_str(m.port) + " " + m.proto;
        if (!m.codecs.empty()) {
            for (const auto& c : m.codecs) out += " " + detail::u64_to_str(c.pt);
        } else if (!m.fmts.empty()) {
            for (const auto& f : m.fmts) out += " " + f;
        } else {
            out += " 0";
        }
        out += "\r\n";
        out += "c=" + (m.connection.empty() ? std::string("IN IP4 0.0.0.0") : m.connection) + "\r\n";

        const std::string& ufrag = !m.ice_ufrag.empty() ? m.ice_ufrag : s.ice_ufrag;
        const std::string& pwd   = !m.ice_pwd.empty() ? m.ice_pwd : s.ice_pwd;
        const std::string& fp    = !m.fingerprint_sha256.empty() ? m.fingerprint_sha256 : s.fingerprint_sha256;
        const std::string& algo  = !m.fingerprint_algo.empty() ? m.fingerprint_algo : s.fingerprint_algo;

        if (!ufrag.empty()) out += "a=ice-ufrag:" + ufrag + "\r\n";
        if (!pwd.empty())   out += "a=ice-pwd:" + pwd + "\r\n";
        if (!m.ice_options.empty()) out += "a=ice-options:" + m.ice_options + "\r\n";
        if (!fp.empty())    out += "a=fingerprint:" + (algo.empty() ? std::string("sha-256") : algo) + " " + fp + "\r\n";
        if (!m.setup.empty()) out += "a=setup:" + m.setup + "\r\n";
        if (!m.mid.empty()) out += "a=mid:" + m.mid + "\r\n";
        if (!m.direction.empty() && !detail::iequals(m.kind, "application"))
            out += "a=" + m.direction + "\r\n";
        if (m.rtcp_mux)     out += "a=rtcp-mux\r\n";
        if (m.rtcp_rsize)   out += "a=rtcp-rsize\r\n";

        for (const auto& c : m.codecs) {
            out += "a=rtpmap:" + detail::u64_to_str(c.pt) + " " + c.name + "/" + detail::u64_to_str(c.clock_rate);
            if (c.channels > 0) out += "/" + detail::u64_to_str(c.channels);
            out += "\r\n";
            for (const auto& fb : c.rtcp_fb) {
                out += "a=rtcp-fb:" + detail::u64_to_str(c.pt) + " " + fb + "\r\n";
            }
            if (!c.fmtp.empty()) {
                out += "a=fmtp:" + detail::u64_to_str(c.pt) + " " + c.fmtp + "\r\n";
            }
        }

        if (m.sctp_port > 0) {
            out += "a=sctp-port:" + detail::u64_to_str(m.sctp_port) + "\r\n";
        }
        if (m.max_message_size > 0) {
            out += "a=max-message-size:" + detail::u64_to_str(m.max_message_size) + "\r\n";
        }
        if (!m.msid.empty()) {
            out += "a=msid:" + m.msid + "\r\n";
        }
        if (m.ssrc != 0) {
            out += "a=ssrc:" + detail::u64_to_str(m.ssrc) + " cname:"
                + (m.cname.empty() ? std::string("brwsr") : m.cname) + "\r\n";
        }
        for (const auto& cand : m.candidates) {
            out += "a=" + cand.format() + "\r\n";
        }
    }
    return out;
}

inline SdpSession create_offer(bool has_audio, bool has_video, bool has_datachannel,
                               std::string_view fingerprint_sha256 = {},
                               std::string_view ice_ufrag = {},
                               std::string_view ice_pwd = {},
                               uint64_t seed = 0x5745425254434F46ULL)
{
    SdpSession s;
    s.version = 0;
    s.origin_user = "-";
    s.session_id = detail::u64_to_str(0x1000000000000000ULL | (seed & 0x0FFFFFFFFFFFFFFFULL));
    s.session_version = 2;
    s.origin_addr = "127.0.0.1";
    s.session_name = "-";
    s.timing = "0 0";
    s.msid_semantic = "WMS";

    const std::string fp = fingerprint_sha256.empty()
        ? DtlsIdentity::generate("brwsr-offer", seed).fingerprint_sha256
        : std::string(fingerprint_sha256);
    const std::string ufrag = ice_ufrag.empty() ? detail::deterministic_token(seed, "ufrag", 8) : std::string(ice_ufrag);
    const std::string pwd   = ice_pwd.empty()   ? detail::deterministic_token(seed, "pwd", 24)  : std::string(ice_pwd);
    const std::string cname = detail::deterministic_token(seed, "cname", 16);

    s.ice_ufrag = ufrag;
    s.ice_pwd = pwd;
    s.fingerprint_sha256 = fp;

    size_t mid_idx = 0;

    if (has_audio) {
        SdpMedia a;
        a.kind = "audio";
        a.port = 9;
        a.proto = "UDP/TLS/RTP/SAVPF";
        a.mid = detail::u64_to_str(mid_idx++);
        a.direction = "sendrecv";
        a.ice_ufrag = ufrag;
        a.ice_pwd = pwd;
        a.fingerprint_sha256 = fp;
        a.setup = "actpass";
        a.rtcp_mux = true;
        a.ssrc = detail::deterministic_u32(seed, "audio-ssrc");
        a.cname = cname;
        a.msid = "brwsr-stream audio0";
        a.codecs = {
            SdpCodec{111, "opus", 48000, 2, "minptime=10;useinbandfec=1", {"transport-cc"}},
            SdpCodec{63,  "red",  48000, 2, "111/111", {}},
            SdpCodec{126, "telephone-event", 48000, 0, "", {}},
        };
        s.bundle_mids.push_back(a.mid);
        s.media.push_back(std::move(a));
    }

    if (has_video) {
        SdpMedia v;
        v.kind = "video";
        v.port = 9;
        v.proto = "UDP/TLS/RTP/SAVPF";
        v.mid = detail::u64_to_str(mid_idx++);
        v.direction = "sendrecv";
        v.ice_ufrag = ufrag;
        v.ice_pwd = pwd;
        v.fingerprint_sha256 = fp;
        v.setup = "actpass";
        v.rtcp_mux = true;
        v.rtcp_rsize = true;
        v.ssrc = detail::deterministic_u32(seed, "video-ssrc");
        v.cname = cname;
        v.msid = "brwsr-stream video0";
        const std::vector<std::string> vfb = {"nack", "nack pli", "ccm fir", "transport-cc"};
        v.codecs = {
            SdpCodec{102, "H264", 90000, 0, "level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=42e01f", vfb},
            SdpCodec{103, "rtx",  90000, 0, "apt=102", {}},
            SdpCodec{98,  "VP9",  90000, 0, "profile-id=0", vfb},
            SdpCodec{99,  "rtx",  90000, 0, "apt=98", {}},
            SdpCodec{45,  "AV1",  90000, 0, "", vfb},
            SdpCodec{46,  "rtx",  90000, 0, "apt=45", {}},
            SdpCodec{116, "red",  90000, 0, "", {}},
            SdpCodec{117, "rtx",  90000, 0, "apt=116", {}},
        };
        s.bundle_mids.push_back(v.mid);
        s.media.push_back(std::move(v));
    }

    if (has_datachannel) {
        SdpMedia d;
        d.kind = "application";
        d.port = 9;
        d.proto = "UDP/DTLS/SCTP";
        d.fmts = {"webrtc-datachannel"};
        d.mid = detail::u64_to_str(mid_idx++);
        d.direction = "sendrecv";
        d.ice_ufrag = ufrag;
        d.ice_pwd = pwd;
        d.fingerprint_sha256 = fp;
        d.setup = "actpass";
        d.rtcp_mux = false;
        d.sctp_port = 5000;
        d.max_message_size = 262144;
        s.bundle_mids.push_back(d.mid);
        s.media.push_back(std::move(d));
    }

    return s;
}

inline SdpSession create_answer(const SdpSession& remote_offer,
                                std::string_view fingerprint_sha256 = {},
                                std::string_view ice_ufrag = {},
                                std::string_view ice_pwd = {},
                                uint64_t seed = 0x574542525443414EULL)
{
    SdpSession ans;
    ans.version = 0;
    ans.origin_user = "-";
    ans.session_id = detail::u64_to_str(0x2000000000000000ULL | (seed & 0x0FFFFFFFFFFFFFFFULL));
    ans.session_version = 2;
    ans.origin_addr = "127.0.0.1";
    ans.session_name = "-";
    ans.timing = "0 0";
    ans.msid_semantic = remote_offer.msid_semantic.empty() ? "WMS" : remote_offer.msid_semantic;

    const std::string fp = fingerprint_sha256.empty()
        ? DtlsIdentity::generate("brwsr-answer", seed).fingerprint_sha256
        : std::string(fingerprint_sha256);
    const std::string ufrag = ice_ufrag.empty() ? detail::deterministic_token(seed, "ufrag", 8) : std::string(ice_ufrag);
    const std::string pwd   = ice_pwd.empty()   ? detail::deterministic_token(seed, "pwd", 24)  : std::string(ice_pwd);
    const std::string cname = detail::deterministic_token(seed, "cname", 16);

    ans.ice_ufrag = ufrag;
    ans.ice_pwd = pwd;
    ans.fingerprint_sha256 = fp;

    auto is_supported_audio = [](std::string_view name) {
        return detail::iequals(name, "opus") || detail::iequals(name, "red") ||
               detail::iequals(name, "telephone-event");
    };
    auto is_supported_video = [](std::string_view name) {
        return detail::iequals(name, "H264") || detail::iequals(name, "VP9") ||
               detail::iequals(name, "AV1")  || detail::iequals(name, "VP8") ||
               detail::iequals(name, "red");
    };
    auto parse_rtx_apt = [](std::string_view fmtp, uint8_t& apt) -> bool {
        size_t pos = fmtp.find("apt=");
        if (pos == std::string_view::npos) return false;
        pos += 4;
        size_t end = pos;
        while (end < fmtp.size() && fmtp[end] >= '0' && fmtp[end] <= '9') ++end;
        return detail::parse_u8(fmtp.substr(pos, end - pos), apt);
    };

    for (size_t i = 0; i < remote_offer.media.size(); ++i) {
        const auto& rm = remote_offer.media[i];
        SdpMedia lm;
        lm.kind = rm.kind;
        lm.port = (rm.port == 0) ? 0 : 9;
        lm.proto = rm.proto;
        lm.mid = rm.mid.empty() ? detail::u64_to_str(i) : rm.mid;
        lm.ice_ufrag = ufrag;
        lm.ice_pwd = pwd;
        lm.ice_options = rm.ice_options.empty() ? "trickle" : rm.ice_options;
        lm.fingerprint_algo = "sha-256";
        lm.fingerprint_sha256 = fp;
        lm.rtcp_mux = rm.rtcp_mux;
        lm.rtcp_rsize = rm.rtcp_rsize;

        // DTLS setup role negotiation (RFC 4145 / RFC 8829)
        if (detail::iequals(rm.setup, "active"))       lm.setup = "passive";
        else if (detail::iequals(rm.setup, "passive")) lm.setup = "active";
        else                                           lm.setup = "active"; // remote actpass -> local active

        // Direction negotiation (RFC 3264)
        if (detail::iequals(rm.direction, "sendonly"))      lm.direction = "recvonly";
        else if (detail::iequals(rm.direction, "recvonly")) lm.direction = "sendonly";
        else if (detail::iequals(rm.direction, "inactive")) lm.direction = "inactive";
        else                                                lm.direction = "sendrecv";

        if (detail::iequals(rm.kind, "application")) {
            lm.fmts = rm.fmts.empty() ? std::vector<std::string>{"webrtc-datachannel"} : rm.fmts;
            lm.sctp_port = rm.sctp_port ? rm.sctp_port : 5000;
            lm.max_message_size = rm.max_message_size ? rm.max_message_size : 262144;
        } else {
            const bool is_audio = detail::iequals(rm.kind, "audio");
            std::vector<uint8_t> accepted_pts;
            // First pass: non-RTX supported codecs
            for (const auto& rc : rm.codecs) {
                if (detail::iequals(rc.name, "rtx")) continue;
                if ((is_audio && is_supported_audio(rc.name)) ||
                    (!is_audio && is_supported_video(rc.name))) {
                    lm.codecs.push_back(rc);
                    accepted_pts.push_back(rc.pt);
                }
            }
            // Second pass: RTX associated with an accepted primary codec
            for (const auto& rc : rm.codecs) {
                if (!detail::iequals(rc.name, "rtx")) continue;
                uint8_t apt = 0;
                if (parse_rtx_apt(rc.fmtp, apt) &&
                    std::find(accepted_pts.begin(), accepted_pts.end(), apt) != accepted_pts.end()) {
                    lm.codecs.push_back(rc);
                }
            }
            if (lm.codecs.empty()) {
                lm.port = 0;
                lm.direction = "inactive";
            } else if (lm.direction == "sendrecv" || lm.direction == "sendonly") {
                lm.ssrc = detail::deterministic_u32(seed, rm.kind + "-" + lm.mid);
                lm.cname = cname;
                lm.msid = "brwsr-ans " + rm.kind + lm.mid;
            }
        }

        if (lm.port != 0 && !remote_offer.bundle_mids.empty()) {
            if (std::find(remote_offer.bundle_mids.begin(), remote_offer.bundle_mids.end(), lm.mid)
                != remote_offer.bundle_mids.end()) {
                ans.bundle_mids.push_back(lm.mid);
            }
        }
        ans.media.push_back(std::move(lm));
    }

    return ans;
}

inline bool SdpSession::parse(std::string_view text, SdpSession& out) {
    return ::media::rtc::parse_sdp(text, out);
}
inline SdpSession SdpSession::parse_sdp(std::string_view text) {
    return ::media::rtc::parse_sdp(text);
}
inline std::string SdpSession::format() const {
    return ::media::rtc::format_sdp(*this);
}
inline SdpSession SdpSession::create_offer(bool has_audio, bool has_video, bool has_datachannel,
                                           std::string_view fingerprint_sha256,
                                           std::string_view ice_ufrag,
                                           std::string_view ice_pwd,
                                           uint64_t seed) {
    return ::media::rtc::create_offer(has_audio, has_video, has_datachannel,
                                      fingerprint_sha256, ice_ufrag, ice_pwd, seed);
}
inline SdpSession SdpSession::create_answer(const SdpSession& remote_offer,
                                            std::string_view fingerprint_sha256,
                                            std::string_view ice_ufrag,
                                            std::string_view ice_pwd,
                                            uint64_t seed) {
    return ::media::rtc::create_answer(remote_offer, fingerprint_sha256, ice_ufrag, ice_pwd, seed);
}

// ============================================================================
// 3. RTP / RTCP (RFC 3550 / RFC 5285 / RFC 4585 / RFC 5104)
//    + H.264 (RFC 6184), Opus (RFC 7587), VP9 (draft-ietf-payload-vp9)
// ============================================================================

constexpr size_t   kRtpFixedHeaderSize   = 12;
constexpr uint16_t kRtpExtOneByteProfile = 0xBEDEu;
constexpr uint16_t kRtpExtTwoByteProfile = 0x1000u;

struct RtpHeaderExtension {
    uint16_t             id = 0; // 1..14 (one-byte) or 1..255 (two-byte)
    std::vector<uint8_t> data;
};

struct RtpPacket {
    uint8_t                         version = 2;
    bool                            padding = false;
    bool                            extension = false;
    bool                            marker = false;
    uint8_t                         payload_type = 0;
    uint16_t                        sequence_number = 0;
    uint32_t                        timestamp = 0;
    uint32_t                        ssrc = 0;
    std::vector<uint32_t>           csrcs;
    uint16_t                        extension_profile = kRtpExtOneByteProfile;
    std::vector<RtpHeaderExtension> extensions;
    std::vector<uint8_t>            raw_extension_data;
    std::vector<uint8_t>            payload;
    uint8_t                         padding_len = 0;

    // Exact header length (12 + 4*CC + optional extension) or 0 if invalid/truncated.
    static size_t header_length(const uint8_t* data, size_t size) {
        if (!data || size < kRtpFixedHeaderSize) return 0;
        if ((data[0] >> 6) != 2u) return 0;
        const size_t cc = data[0] & 0x0Fu;
        size_t off = kRtpFixedHeaderSize + cc * 4u;
        if (off > size) return 0;
        if (data[0] & 0x10u) { // X bit
            if (size - off < 4) return 0;
            const size_t ext_words = abi::rd_be16(data + off + 2);
            off += 4u + ext_words * 4u;
            if (off > size) return 0;
        }
        return off;
    }

    // RFC 5761 / RFC 7983 RTP vs RTCP demux check.
    static bool is_rtp_packet(const uint8_t* data, size_t size) {
        if (!data || size < kRtpFixedHeaderSize) return false;
        if ((data[0] >> 6) != 2u) return false;
        const uint8_t b1 = data[1];
        return !(b1 >= 192u && b1 <= 223u);
    }

    static bool is_rtcp_packet(const uint8_t* data, size_t size) {
        if (!data || size < 8) return false;
        if ((data[0] >> 6) != 2u) return false;
        const uint8_t b1 = data[1];
        return (b1 >= 192u && b1 <= 223u);
    }

    bool serialize(std::vector<uint8_t>& out) const {
        if (csrcs.size() > 15) return false;
        out.clear();

        const bool has_ext = extension || !extensions.empty() || !raw_extension_data.empty();
        const bool has_pad = padding || (padding_len > 0);
        const uint8_t pad_bytes = has_pad ? (padding_len > 0 ? padding_len : uint8_t{1}) : uint8_t{0};

        out.reserve(kRtpFixedHeaderSize + csrcs.size() * 4u + payload.size() + pad_bytes + 16u);

        const uint8_t b0 = static_cast<uint8_t>(
            ((version & 0x03u) << 6) |
            (has_pad ? 0x20u : 0x00u) |
            (has_ext ? 0x10u : 0x00u) |
            static_cast<uint8_t>(csrcs.size() & 0x0Fu));
        const uint8_t b1 = static_cast<uint8_t>(
            (marker ? 0x80u : 0x00u) | (payload_type & 0x7Fu));

        out.push_back(b0);
        out.push_back(b1);
        detail::append_be16(out, sequence_number);
        detail::append_be32(out, timestamp);
        detail::append_be32(out, ssrc);
        for (uint32_t csrc : csrcs) detail::append_be32(out, csrc);

        if (has_ext) {
            std::vector<uint8_t> ext_buf;
            uint16_t prof = extension_profile;
            if (!extensions.empty()) {
                bool use_two_byte = (prof & 0xFFF0u) == kRtpExtTwoByteProfile;
                for (const auto& e : extensions) {
                    if (e.id == 0 || e.id > 14 || e.data.empty() || e.data.size() > 16)
                        use_two_byte = true;
                }
                if (use_two_byte) {
                    if ((prof & 0xFFF0u) != kRtpExtTwoByteProfile) prof = kRtpExtTwoByteProfile;
                    for (const auto& e : extensions) {
                        if (e.id == 0 || e.id > 255 || e.data.size() > 255) return false;
                        ext_buf.push_back(static_cast<uint8_t>(e.id));
                        ext_buf.push_back(static_cast<uint8_t>(e.data.size()));
                        detail::append_bytes(ext_buf, e.data.data(), e.data.size());
                    }
                } else {
                    prof = kRtpExtOneByteProfile;
                    for (const auto& e : extensions) {
                        const uint8_t hdr = static_cast<uint8_t>((e.id << 4) | ((e.data.size() - 1u) & 0x0Fu));
                        ext_buf.push_back(hdr);
                        detail::append_bytes(ext_buf, e.data.data(), e.data.size());
                    }
                }
            } else {
                ext_buf = raw_extension_data;
            }
            while ((ext_buf.size() & 3u) != 0) ext_buf.push_back(0);
            if (ext_buf.size() / 4u > UINT16_MAX) return false;
            detail::append_be16(out, prof);
            detail::append_be16(out, static_cast<uint16_t>(ext_buf.size() / 4u));
            detail::append_bytes(out, ext_buf.data(), ext_buf.size());
        }

        detail::append_bytes(out, payload.data(), payload.size());
        if (has_pad) {
            for (uint8_t i = 1; i < pad_bytes; ++i) out.push_back(0);
            out.push_back(pad_bytes);
        }
        return true;
    }

    std::vector<uint8_t> serialize() const {
        std::vector<uint8_t> out;
        serialize(out);
        return out;
    }

    static bool parse(const uint8_t* data, size_t size, RtpPacket& out) {
        out = RtpPacket{};
        if (!data || size < kRtpFixedHeaderSize) return false;

        out.version = static_cast<uint8_t>(data[0] >> 6);
        if (out.version != 2u) return false;
        out.padding = (data[0] & 0x20u) != 0;
        out.extension = (data[0] & 0x10u) != 0;
        const size_t cc = data[0] & 0x0Fu;

        out.marker = (data[1] & 0x80u) != 0;
        out.payload_type = static_cast<uint8_t>(data[1] & 0x7Fu);
        out.sequence_number = abi::rd_be16(data + 2);
        out.timestamp = abi::rd_be32(data + 4);
        out.ssrc = abi::rd_be32(data + 8);

        size_t pos = kRtpFixedHeaderSize;
        if (size - pos < cc * 4u) return false;
        out.csrcs.reserve(cc);
        for (size_t i = 0; i < cc; ++i) {
            out.csrcs.push_back(abi::rd_be32(data + pos));
            pos += 4;
        }

        if (out.extension) {
            if (size - pos < 4) return false;
            out.extension_profile = abi::rd_be16(data + pos);
            const size_t ext_len = static_cast<size_t>(abi::rd_be16(data + pos + 2)) * 4u;
            pos += 4;
            if (ext_len > size - pos) return false;
            const uint8_t* ep = data + pos;
            out.raw_extension_data.assign(ep, ep + ext_len);

            if (out.extension_profile == kRtpExtOneByteProfile) {
                size_t i = 0;
                while (i < ext_len) {
                    const uint8_t h = ep[i++];
                    if (h == 0x00u) continue;
                    const uint8_t id = static_cast<uint8_t>(h >> 4);
                    if (id == 15u) break;
                    const size_t elen = static_cast<size_t>(h & 0x0Fu) + 1u;
                    if (elen > ext_len - i) return false;
                    RtpHeaderExtension e;
                    e.id = id;
                    e.data.assign(ep + i, ep + i + elen);
                    out.extensions.push_back(std::move(e));
                    i += elen;
                }
            } else if ((out.extension_profile & 0xFFF0u) == kRtpExtTwoByteProfile) {
                size_t i = 0;
                while (i < ext_len) {
                    const uint8_t id = ep[i++];
                    if (id == 0x00u) continue;
                    if (i >= ext_len) return false;
                    const size_t elen = ep[i++];
                    if (elen > ext_len - i) return false;
                    RtpHeaderExtension e;
                    e.id = id;
                    if (elen > 0) e.data.assign(ep + i, ep + i + elen);
                    out.extensions.push_back(std::move(e));
                    i += elen;
                }
            }
            pos += ext_len;
        }

        size_t payload_end = size;
        if (out.padding) {
            if (pos >= size) return false;
            const uint8_t pad = data[size - 1];
            if (pad == 0 || static_cast<size_t>(pad) > (size - pos)) return false;
            out.padding_len = pad;
            payload_end = size - pad;
        }

        if (payload_end > pos) {
            out.payload.assign(data + pos, data + payload_end);
        }
        return true;
    }

    static bool parse(const std::vector<uint8_t>& pkt, RtpPacket& out) {
        return parse(pkt.empty() ? nullptr : pkt.data(), pkt.size(), out);
    }
};

// RTCP (RFC 3550 / RFC 4585 / RFC 5104)
constexpr uint8_t kRtcpSr   = 200; // Sender Report
constexpr uint8_t kRtcpRr   = 201; // Receiver Report
constexpr uint8_t kRtcpSdes = 202; // Source Description
constexpr uint8_t kRtcpBye  = 203; // Goodbye
constexpr uint8_t kRtcpPsfb = 206; // Payload-Specific Feedback (PLI=1, FIR=4)

constexpr uint8_t kRtcpPsfbPli = 1;
constexpr uint8_t kRtcpPsfbFir = 4;
constexpr uint8_t kRtcpSdesCname = 1;

struct RtcpReportBlock {
    uint32_t ssrc = 0;
    uint8_t  fraction_lost = 0;
    int32_t  cumulative_lost = 0; // 24-bit signed (-8388608 .. 8388607)
    uint32_t highest_seq = 0;
    uint32_t jitter = 0;
    uint32_t lsr = 0;
    uint32_t dlsr = 0;
};

struct RtcpSenderReport {
    uint32_t                     ssrc = 0;
    uint32_t                     ntp_sec = 0;
    uint32_t                     ntp_frac = 0;
    uint32_t                     rtp_timestamp = 0;
    uint32_t                     packet_count = 0;
    uint32_t                     octet_count = 0;
    std::vector<RtcpReportBlock> reports;
};

struct RtcpReceiverReport {
    uint32_t                     ssrc = 0;
    std::vector<RtcpReportBlock> reports;
};

struct RtcpSdesItem {
    uint8_t     type = kRtcpSdesCname;
    std::string value;
};

struct RtcpSdesChunk {
    uint32_t                 ssrc = 0;
    std::vector<RtcpSdesItem> items;
};

struct RtcpSdes {
    std::vector<RtcpSdesChunk> chunks;
};

struct RtcpBye {
    std::vector<uint32_t> ssrcs;
    std::string           reason;
};

struct RtcpFirEntry {
    uint32_t ssrc = 0;
    uint8_t  seq_nr = 0;
};

struct RtcpPsfb {
    uint8_t                   fmt = kRtcpPsfbPli; // 1 = PLI, 4 = FIR
    uint32_t                  sender_ssrc = 0;
    uint32_t                  media_ssrc = 0;
    std::vector<RtcpFirEntry> fir_entries;
};

struct RtcpPacket {
    uint8_t            type = 0;
    uint8_t            count_or_fmt = 0;
    RtcpSenderReport   sr{};
    RtcpReceiverReport rr{};
    RtcpSdes           sdes{};
    RtcpBye            bye{};
    RtcpPsfb           psfb{};

    static RtcpPacket make_sr(const RtcpSenderReport& sr) {
        RtcpPacket p;
        p.type = kRtcpSr;
        p.count_or_fmt = static_cast<uint8_t>(std::min<size_t>(sr.reports.size(), 31));
        p.sr = sr;
        return p;
    }

    static RtcpPacket make_rr(const RtcpReceiverReport& rr) {
        RtcpPacket p;
        p.type = kRtcpRr;
        p.count_or_fmt = static_cast<uint8_t>(std::min<size_t>(rr.reports.size(), 31));
        p.rr = rr;
        return p;
    }

    static RtcpPacket make_sdes(uint32_t ssrc, std::string_view cname) {
        RtcpPacket p;
        p.type = kRtcpSdes;
        p.count_or_fmt = 1;
        RtcpSdesChunk ch;
        ch.ssrc = ssrc;
        ch.items.push_back(RtcpSdesItem{kRtcpSdesCname, std::string(cname)});
        p.sdes.chunks.push_back(std::move(ch));
        return p;
    }

    static RtcpPacket make_bye(const std::vector<uint32_t>& ssrcs, std::string_view reason = {}) {
        RtcpPacket p;
        p.type = kRtcpBye;
        p.count_or_fmt = static_cast<uint8_t>(std::min<size_t>(ssrcs.size(), 31));
        p.bye.ssrcs = ssrcs;
        p.bye.reason = std::string(reason);
        return p;
    }

    static RtcpPacket make_pli(uint32_t sender_ssrc, uint32_t media_ssrc) {
        RtcpPacket p;
        p.type = kRtcpPsfb;
        p.count_or_fmt = kRtcpPsfbPli;
        p.psfb.fmt = kRtcpPsfbPli;
        p.psfb.sender_ssrc = sender_ssrc;
        p.psfb.media_ssrc = media_ssrc;
        return p;
    }

    static RtcpPacket make_fir(uint32_t sender_ssrc, uint32_t media_ssrc, uint8_t seq_nr) {
        RtcpPacket p;
        p.type = kRtcpPsfb;
        p.count_or_fmt = kRtcpPsfbFir;
        p.psfb.fmt = kRtcpPsfbFir;
        p.psfb.sender_ssrc = sender_ssrc;
        p.psfb.media_ssrc = 0; // RFC 5104 §4.3.1.1: media_ssrc is unused (0) in FIR
        p.psfb.fir_entries.push_back(RtcpFirEntry{media_ssrc, seq_nr});
        return p;
    }

    std::vector<uint8_t> serialize() const {
        std::vector<uint8_t> body;
        uint8_t rc = count_or_fmt & 0x1Fu;

        auto append_rb = [&](const RtcpReportBlock& rb) {
            detail::append_be32(body, rb.ssrc);
            const uint32_t lost24 = static_cast<uint32_t>(rb.cumulative_lost) & 0x00FFFFFFu;
            const uint32_t word = (static_cast<uint32_t>(rb.fraction_lost) << 24) | lost24;
            detail::append_be32(body, word);
            detail::append_be32(body, rb.highest_seq);
            detail::append_be32(body, rb.jitter);
            detail::append_be32(body, rb.lsr);
            detail::append_be32(body, rb.dlsr);
        };

        if (type == kRtcpSr) {
            const size_t n = std::min<size_t>(sr.reports.size(), 31);
            rc = static_cast<uint8_t>(n);
            detail::append_be32(body, sr.ssrc);
            detail::append_be32(body, sr.ntp_sec);
            detail::append_be32(body, sr.ntp_frac);
            detail::append_be32(body, sr.rtp_timestamp);
            detail::append_be32(body, sr.packet_count);
            detail::append_be32(body, sr.octet_count);
            for (size_t i = 0; i < n; ++i) append_rb(sr.reports[i]);
        } else if (type == kRtcpRr) {
            const size_t n = std::min<size_t>(rr.reports.size(), 31);
            rc = static_cast<uint8_t>(n);
            detail::append_be32(body, rr.ssrc);
            for (size_t i = 0; i < n; ++i) append_rb(rr.reports[i]);
        } else if (type == kRtcpSdes) {
            const size_t n = std::min<size_t>(sdes.chunks.size(), 31);
            rc = static_cast<uint8_t>(n);
            for (size_t i = 0; i < n; ++i) {
                const auto& ch = sdes.chunks[i];
                detail::append_be32(body, ch.ssrc);
                for (const auto& item : ch.items) {
                    const size_t ilen = std::min<size_t>(item.value.size(), 255);
                    body.push_back(item.type);
                    body.push_back(static_cast<uint8_t>(ilen));
                    detail::append_bytes(body, reinterpret_cast<const uint8_t*>(item.value.data()), ilen);
                }
                body.push_back(0); // end-of-items terminator
                while ((body.size() & 3u) != 0) body.push_back(0);
            }
        } else if (type == kRtcpBye) {
            const size_t n = std::min<size_t>(bye.ssrcs.size(), 31);
            rc = static_cast<uint8_t>(n);
            for (size_t i = 0; i < n; ++i) detail::append_be32(body, bye.ssrcs[i]);
            if (!bye.reason.empty()) {
                const size_t rlen = std::min<size_t>(bye.reason.size(), 255);
                body.push_back(static_cast<uint8_t>(rlen));
                detail::append_bytes(body, reinterpret_cast<const uint8_t*>(bye.reason.data()), rlen);
                while ((body.size() & 3u) != 0) body.push_back(0);
            }
        } else if (type == kRtcpPsfb) {
            rc = psfb.fmt & 0x1Fu;
            detail::append_be32(body, psfb.sender_ssrc);
            detail::append_be32(body, psfb.media_ssrc);
            if (psfb.fmt == kRtcpPsfbFir) {
                for (const auto& f : psfb.fir_entries) {
                    detail::append_be32(body, f.ssrc);
                    body.push_back(f.seq_nr);
                    body.push_back(0);
                    body.push_back(0);
                    body.push_back(0);
                }
            }
        }

        while ((body.size() & 3u) != 0) body.push_back(0);
        const uint16_t words_minus_one = static_cast<uint16_t>(body.size() / 4u);

        std::vector<uint8_t> out;
        out.reserve(4 + body.size());
        out.push_back(static_cast<uint8_t>((2u << 6) | (rc & 0x1Fu)));
        out.push_back(type);
        detail::append_be16(out, words_minus_one);
        detail::append_bytes(out, body.data(), body.size());
        return out;
    }

    static std::vector<uint8_t> serialize_compound(const std::vector<RtcpPacket>& packets) {
        std::vector<uint8_t> out;
        for (const auto& p : packets) {
            auto b = p.serialize();
            detail::append_bytes(out, b.data(), b.size());
        }
        return out;
    }

    static bool parse_one(const uint8_t* data, size_t size, RtcpPacket& out, size_t& consumed) {
        out = RtcpPacket{};
        consumed = 0;
        if (!data || size < 4) return false;
        if ((data[0] >> 6) != 2u) return false;
        const bool has_pad = (data[0] & 0x20u) != 0;
        out.count_or_fmt = static_cast<uint8_t>(data[0] & 0x1Fu);
        out.type = data[1];
        const size_t pkt_len = (static_cast<size_t>(abi::rd_be16(data + 2)) + 1u) * 4u;
        if (pkt_len > size) return false;

        size_t payload_end = pkt_len;
        if (has_pad) {
            const uint8_t pad = data[pkt_len - 1];
            if (pad == 0 || static_cast<size_t>(pad) > pkt_len - 4u) return false;
            payload_end = pkt_len - pad;
        }

        auto read_rb = [&](size_t& pos, RtcpReportBlock& rb) -> bool {
            if (payload_end - pos < 24) return false;
            rb.ssrc = abi::rd_be32(data + pos);
            const uint32_t w = abi::rd_be32(data + pos + 4);
            rb.fraction_lost = static_cast<uint8_t>(w >> 24);
            const uint32_t raw24 = w & 0x00FFFFFFu;
            rb.cumulative_lost = (raw24 & 0x00800000u)
                ? static_cast<int32_t>(raw24 | 0xFF000000u)
                : static_cast<int32_t>(raw24);
            rb.highest_seq = abi::rd_be32(data + pos + 8);
            rb.jitter = abi::rd_be32(data + pos + 12);
            rb.lsr = abi::rd_be32(data + pos + 16);
            rb.dlsr = abi::rd_be32(data + pos + 20);
            pos += 24;
            return true;
        };

        size_t pos = 4;
        if (out.type == kRtcpSr) {
            if (payload_end - pos < 24) return false;
            out.sr.ssrc = abi::rd_be32(data + pos);
            out.sr.ntp_sec = abi::rd_be32(data + pos + 4);
            out.sr.ntp_frac = abi::rd_be32(data + pos + 8);
            out.sr.rtp_timestamp = abi::rd_be32(data + pos + 12);
            out.sr.packet_count = abi::rd_be32(data + pos + 16);
            out.sr.octet_count = abi::rd_be32(data + pos + 20);
            pos += 24;
            for (uint8_t i = 0; i < out.count_or_fmt; ++i) {
                RtcpReportBlock rb;
                if (!read_rb(pos, rb)) return false;
                out.sr.reports.push_back(rb);
            }
        } else if (out.type == kRtcpRr) {
            if (payload_end - pos < 4) return false;
            out.rr.ssrc = abi::rd_be32(data + pos);
            pos += 4;
            for (uint8_t i = 0; i < out.count_or_fmt; ++i) {
                RtcpReportBlock rb;
                if (!read_rb(pos, rb)) return false;
                out.rr.reports.push_back(rb);
            }
        } else if (out.type == kRtcpSdes) {
            for (uint8_t c = 0; c < out.count_or_fmt; ++c) {
                if (payload_end - pos < 4) return false;
                RtcpSdesChunk ch;
                ch.ssrc = abi::rd_be32(data + pos);
                pos += 4;
                while (pos < payload_end) {
                    const uint8_t itype = data[pos++];
                    if (itype == 0) {
                        while (pos < payload_end && (pos & 3u) != 0) ++pos;
                        break;
                    }
                    if (pos >= payload_end) return false;
                    const uint8_t ilen = data[pos++];
                    if (ilen > payload_end - pos) return false;
                    RtcpSdesItem item;
                    item.type = itype;
                    item.value.assign(reinterpret_cast<const char*>(data + pos), ilen);
                    ch.items.push_back(std::move(item));
                    pos += ilen;
                }
                out.sdes.chunks.push_back(std::move(ch));
            }
        } else if (out.type == kRtcpBye) {
            if (payload_end - pos < static_cast<size_t>(out.count_or_fmt) * 4u) return false;
            for (uint8_t i = 0; i < out.count_or_fmt; ++i) {
                out.bye.ssrcs.push_back(abi::rd_be32(data + pos));
                pos += 4;
            }
            if (pos < payload_end) {
                const uint8_t rlen = data[pos++];
                if (rlen > payload_end - pos) return false;
                out.bye.reason.assign(reinterpret_cast<const char*>(data + pos), rlen);
            }
        } else if (out.type == kRtcpPsfb) {
            if (payload_end - pos < 8) return false;
            out.psfb.fmt = out.count_or_fmt;
            out.psfb.sender_ssrc = abi::rd_be32(data + pos);
            out.psfb.media_ssrc = abi::rd_be32(data + pos + 4);
            pos += 8;
            if (out.psfb.fmt == kRtcpPsfbFir) {
                while (payload_end - pos >= 8) {
                    RtcpFirEntry f;
                    f.ssrc = abi::rd_be32(data + pos);
                    f.seq_nr = data[pos + 4];
                    out.psfb.fir_entries.push_back(f);
                    pos += 8;
                }
            }
        }

        consumed = pkt_len;
        return true;
    }

    static bool parse(const uint8_t* data, size_t size, RtcpPacket& out) {
        size_t consumed = 0;
        return parse_one(data, size, out, consumed);
    }

    static bool parse(const std::vector<uint8_t>& pkt, RtcpPacket& out) {
        return parse(pkt.empty() ? nullptr : pkt.data(), pkt.size(), out);
    }

    static bool parse_compound(const uint8_t* data, size_t size, std::vector<RtcpPacket>& out) {
        out.clear();
        if (!data || size < 4) return false;
        size_t pos = 0;
        while (pos < size) {
            RtcpPacket p;
            size_t consumed = 0;
            if (!parse_one(data + pos, size - pos, p, consumed) || consumed == 0) return false;
            out.push_back(std::move(p));
            pos += consumed;
        }
        return !out.empty();
    }

    static bool parse_compound(const std::vector<uint8_t>& pkt, std::vector<RtcpPacket>& out) {
        return parse_compound(pkt.empty() ? nullptr : pkt.data(), pkt.size(), out);
    }
};

// ----------------------------------------------------------------------------
// H.264 RTP Packetizer & Depacketizer (RFC 6184: Single NAL, FU-A, STAP-A)
// ----------------------------------------------------------------------------

class H264RtpPacketizer {
public:
    H264RtpPacketizer(uint32_t ssrc = 0x48323634u, uint8_t payload_type = 102,
                      size_t mtu = 1200, uint16_t start_seq = 1)
        : ssrc_(ssrc), pt_(payload_type), mtu_(mtu < 16 ? 16 : mtu), seq_(start_seq) {}

    uint16_t next_seq() const { return seq_; }
    size_t mtu() const { return mtu_; }

    // Packetize a single raw NALU (or Annex-B NALU with start code).
    void packetize_nalu(const uint8_t* nalu, size_t size, uint32_t timestamp,
                        bool marker, std::vector<RtpPacket>& out) {
        if (!nalu || size == 0) return;
        // Strip leading Annex-B start code if present
        if (size >= 4 && nalu[0] == 0 && nalu[1] == 0 && nalu[2] == 0 && nalu[3] == 1) {
            nalu += 4;
            size -= 4;
        } else if (size >= 3 && nalu[0] == 0 && nalu[1] == 0 && nalu[2] == 1) {
            nalu += 3;
            size -= 3;
        }
        if (size == 0) return;

        if (size <= mtu_) {
            RtpPacket pkt;
            pkt.payload_type = pt_;
            pkt.sequence_number = seq_++;
            pkt.timestamp = timestamp;
            pkt.ssrc = ssrc_;
            pkt.marker = marker;
            pkt.payload.assign(nalu, nalu + size);
            out.push_back(std::move(pkt));
            return;
        }

        // RFC 6184 §5.8 FU-A fragmentation
        const uint8_t nal_hdr = nalu[0];
        const uint8_t fu_indicator = static_cast<uint8_t>((nal_hdr & 0xE0u) | 28u);
        const uint8_t nal_type = static_cast<uint8_t>(nal_hdr & 0x1Fu);

        const uint8_t* body = nalu + 1;
        size_t rem = size - 1;
        const size_t max_frag = mtu_ - 2;
        bool first = true;

        while (rem > 0) {
            const size_t chunk = (rem > max_frag) ? max_frag : rem;
            const bool last = (chunk == rem);
            uint8_t fu_header = nal_type;
            if (first) fu_header |= 0x80u; // S bit
            if (last)  fu_header |= 0x40u; // E bit

            RtpPacket pkt;
            pkt.payload_type = pt_;
            pkt.sequence_number = seq_++;
            pkt.timestamp = timestamp;
            pkt.ssrc = ssrc_;
            pkt.marker = last && marker;
            pkt.payload.reserve(2 + chunk);
            pkt.payload.push_back(fu_indicator);
            pkt.payload.push_back(fu_header);
            detail::append_bytes(pkt.payload, body, chunk);
            out.push_back(std::move(pkt));

            body += chunk;
            rem -= chunk;
            first = false;
        }
    }

    // Split an Annex-B bitstream (one or more NALUs) and packetize into RTP packets.
    void packetize_annexb(const uint8_t* data, size_t size, uint32_t timestamp,
                          std::vector<RtpPacket>& out, bool frame_marker = true) {
        if (!data || size == 0) return;

        struct Span { size_t off; size_t len; };
        std::vector<Span> nalus;

        auto find_start_code = [&](size_t from, size_t& sc_pos, size_t& sc_len) -> bool {
            for (size_t i = from; i + 2 < size; ++i) {
                if (data[i] == 0 && data[i + 1] == 0) {
                    if (data[i + 2] == 1) {
                        sc_pos = i;
                        sc_len = 3;
                        return true;
                    }
                    if (i + 3 < size && data[i + 2] == 0 && data[i + 3] == 1) {
                        sc_pos = i;
                        sc_len = 4;
                        return true;
                    }
                }
            }
            return false;
        };

        size_t sc_pos = 0, sc_len = 0;
        if (!find_start_code(0, sc_pos, sc_len)) {
            packetize_nalu(data, size, timestamp, frame_marker, out);
            return;
        }

        size_t nalu_start = sc_pos + sc_len;
        while (nalu_start < size) {
            size_t next_pos = 0, next_len = 0;
            if (find_start_code(nalu_start, next_pos, next_len)) {
                if (next_pos > nalu_start) nalus.push_back(Span{nalu_start, next_pos - nalu_start});
                nalu_start = next_pos + next_len;
            } else {
                nalus.push_back(Span{nalu_start, size - nalu_start});
                break;
            }
        }

        for (size_t i = 0; i < nalus.size(); ++i) {
            const bool is_last = (i + 1 == nalus.size());
            packetize_nalu(data + nalus[i].off, nalus[i].len, timestamp,
                           is_last && frame_marker, out);
        }
    }

private:
    uint32_t ssrc_;
    uint8_t  pt_;
    size_t   mtu_;
    uint16_t seq_;
};

class H264RtpDepacketizer {
public:
    void reset() {
        in_fu_ = false;
        fu_buf_.clear();
    }

    // Push an RTP packet; appends any completed Annex-B NALUs (with 00 00 00 01 start code)
    // to `out_annexb`. Returns true if at least one complete NALU was emitted.
    bool push(const RtpPacket& pkt, std::vector<uint8_t>& out_annexb) {
        if (pkt.payload.empty()) return false;
        const uint8_t* p = pkt.payload.data();
        const size_t n = pkt.payload.size();
        const uint8_t nal_type = static_cast<uint8_t>(p[0] & 0x1Fu);

        auto emit_start_code = [](std::vector<uint8_t>& dst) {
            static constexpr uint8_t kSc[4] = {0, 0, 0, 1};
            dst.insert(dst.end(), kSc, kSc + 4);
        };

        if (nal_type >= 1 && nal_type <= 23) {
            // Single NAL unit packet
            in_fu_ = false;
            fu_buf_.clear();
            emit_start_code(out_annexb);
            detail::append_bytes(out_annexb, p, n);
            return true;
        }

        if (nal_type == 24) {
            // RFC 6184 §5.7.1 STAP-A aggregation packet
            in_fu_ = false;
            fu_buf_.clear();
            size_t pos = 1;
            bool emitted = false;
            while (pos + 2 <= n) {
                const uint16_t nalu_len = abi::rd_be16(p + pos);
                pos += 2;
                if (nalu_len == 0 || nalu_len > n - pos) return emitted;
                emit_start_code(out_annexb);
                detail::append_bytes(out_annexb, p + pos, nalu_len);
                pos += nalu_len;
                emitted = true;
            }
            return emitted;
        }

        if (nal_type == 28) {
            // RFC 6184 §5.8 FU-A fragmentation unit
            if (n < 2) {
                reset();
                return false;
            }
            const uint8_t fu_ind = p[0];
            const uint8_t fu_hdr = p[1];
            const bool start = (fu_hdr & 0x80u) != 0;
            const bool end   = (fu_hdr & 0x40u) != 0;
            const uint8_t orig_nal_hdr = static_cast<uint8_t>((fu_ind & 0xE0u) | (fu_hdr & 0x1Fu));

            constexpr size_t kMaxReassemblyBytes = 16u * 1024u * 1024u;
            if (start) {
                if (n - 2 > kMaxReassemblyBytes - 5u) {
                    reset();
                    return false;
                }
                fu_buf_.clear();
                emit_start_code(fu_buf_);
                fu_buf_.push_back(orig_nal_hdr);
                detail::append_bytes(fu_buf_, p + 2, n - 2);
                in_fu_ = true;
                fu_last_seq_ = pkt.sequence_number;
                fu_timestamp_ = pkt.timestamp;
            } else {
                if (!in_fu_) return false;
                const uint16_t expected_seq = static_cast<uint16_t>(fu_last_seq_ + 1u);
                if (pkt.sequence_number != expected_seq || pkt.timestamp != fu_timestamp_) {
                    reset();
                    return false;
                }
                if (fu_buf_.size() > kMaxReassemblyBytes || (n - 2) > kMaxReassemblyBytes - fu_buf_.size()) {
                    reset();
                    return false;
                }
                detail::append_bytes(fu_buf_, p + 2, n - 2);
                fu_last_seq_ = pkt.sequence_number;
            }

            if (end && in_fu_) {
                detail::append_bytes(out_annexb, fu_buf_.data(), fu_buf_.size());
                reset();
                return true;
            }
            return false;
        }

        return false;
    }

private:
    bool                 in_fu_ = false;
    uint16_t             fu_last_seq_ = 0;
    uint32_t             fu_timestamp_ = 0;
    std::vector<uint8_t> fu_buf_;
};

// ----------------------------------------------------------------------------
// Opus RTP Packetizer & Depacketizer (RFC 7587, 48 kHz RTP clock)
// ----------------------------------------------------------------------------

constexpr uint32_t kOpusRtpClockRate = 48000;

class OpusRtpPacketizer {
public:
    OpusRtpPacketizer(uint32_t ssrc = 0x4F505553u, uint8_t payload_type = 111,
                      uint16_t start_seq = 1, uint32_t start_ts = 0)
        : ssrc_(ssrc), pt_(payload_type), seq_(start_seq), ts_(start_ts) {}

    uint16_t next_seq() const { return seq_; }
    uint32_t next_timestamp() const { return ts_; }

    // Default duration: 20 ms at 48 kHz = 960 samples.
    RtpPacket packetize(const uint8_t* opus_frame, size_t size,
                        uint32_t samples_48k = 960, bool marker = false) {
        RtpPacket pkt;
        pkt.payload_type = pt_;
        pkt.sequence_number = seq_++;
        pkt.timestamp = ts_;
        pkt.ssrc = ssrc_;
        pkt.marker = marker;
        if (opus_frame && size > 0) pkt.payload.assign(opus_frame, opus_frame + size);
        ts_ += samples_48k;
        return pkt;
    }

    RtpPacket packetize(const std::vector<uint8_t>& opus_frame,
                        uint32_t samples_48k = 960, bool marker = false) {
        return packetize(opus_frame.empty() ? nullptr : opus_frame.data(),
                         opus_frame.size(), samples_48k, marker);
    }

private:
    uint32_t ssrc_;
    uint8_t  pt_;
    uint16_t seq_;
    uint32_t ts_;
};

class OpusRtpDepacketizer {
public:
    bool depacketize(const RtpPacket& pkt, std::vector<uint8_t>& out_opus,
                     uint32_t* out_timestamp = nullptr) const {
        if (pkt.payload.empty()) return false;
        out_opus = pkt.payload;
        if (out_timestamp) *out_timestamp = pkt.timestamp;
        return true;
    }
};

// ----------------------------------------------------------------------------
// VP9 RTP Packetizer & Depacketizer (draft-ietf-payload-vp9)
// ----------------------------------------------------------------------------

class Vp9RtpPacketizer {
public:
    Vp9RtpPacketizer(uint32_t ssrc = 0x56503930u, uint8_t payload_type = 98,
                     size_t mtu = 1200, uint16_t start_seq = 1)
        : ssrc_(ssrc), pt_(payload_type), mtu_(mtu < 16 ? 16 : mtu), seq_(start_seq) {}

    uint16_t next_seq() const { return seq_; }

    void packetize_frame(const uint8_t* frame, size_t size, uint32_t timestamp,
                         bool keyframe, std::vector<RtpPacket>& out) {
        if (!frame || size == 0) return;
        const size_t max_payload = mtu_ - 1; // 1-byte VP9 payload descriptor
        size_t off = 0;
        while (off < size) {
            const size_t chunk = (size - off > max_payload) ? max_payload : (size - off);
            const bool is_b = (off == 0);
            const bool is_e = (off + chunk == size);

            // |I=0|P|L=0|F=0|B|E|V=0|Z=0|
            uint8_t desc = 0;
            if (!keyframe) desc |= 0x40u; // P bit (inter-predicted)
            if (is_b)      desc |= 0x08u; // B bit (beginning of frame)
            if (is_e)      desc |= 0x04u; // E bit (end of frame)

            RtpPacket pkt;
            pkt.payload_type = pt_;
            pkt.sequence_number = seq_++;
            pkt.timestamp = timestamp;
            pkt.ssrc = ssrc_;
            pkt.marker = is_e;
            pkt.payload.reserve(1 + chunk);
            pkt.payload.push_back(desc);
            detail::append_bytes(pkt.payload, frame + off, chunk);
            out.push_back(std::move(pkt));
            off += chunk;
        }
    }

private:
    uint32_t ssrc_;
    uint8_t  pt_;
    size_t   mtu_;
    uint16_t seq_;
};

class Vp9RtpDepacketizer {
public:
    void reset() {
        in_frame_ = false;
        buf_.clear();
    }

    bool push(const RtpPacket& pkt, std::vector<uint8_t>& out_frame, bool* out_keyframe = nullptr) {
        if (pkt.payload.empty()) return false;
        const uint8_t* p = pkt.payload.data();
        const size_t n = pkt.payload.size();

        // Parse draft-ietf-payload-vp9 payload descriptor
        const uint8_t b0 = p[0];
        const bool has_i = (b0 & 0x80u) != 0;
        const bool has_p = (b0 & 0x40u) != 0;
        const bool has_l = (b0 & 0x20u) != 0;
        const bool has_f = (b0 & 0x10u) != 0;
        const bool is_b  = (b0 & 0x08u) != 0;
        const bool is_e  = (b0 & 0x04u) != 0;
        const bool has_v = (b0 & 0x02u) != 0;

        size_t pos = 1;
        if (has_i) {
            if (pos >= n) return false;
            const bool m = (p[pos] & 0x80u) != 0;
            pos += m ? 2u : 1u;
            if (pos > n) return false;
        }
        if (has_l) {
            if (pos >= n) return false;
            pos += 1;
            if (!has_f) {
                if (pos >= n) return false;
                pos += 1; // TL0PICIDX
            }
        }
        if (has_f && has_p) {
            // 1..3 P_DIFF bytes while N bit (bit 0) is set
            for (int refs = 0; refs < 3; ++refs) {
                if (pos >= n) return false;
                const uint8_t pd = p[pos++];
                if ((pd & 0x01u) == 0) break;
            }
        }
        if (has_v) {
            if (pos >= n) return false;
            const uint8_t ss = p[pos++];
            const size_t n_s = static_cast<size_t>((ss >> 5) & 0x07u) + 1u;
            const bool y = (ss & 0x10u) != 0;
            const bool g = (ss & 0x08u) != 0;
            if (y) {
                if (n - pos < n_s * 4u) return false;
                pos += n_s * 4u;
            }
            if (g) {
                if (pos >= n) return false;
                const size_t n_g = p[pos++];
                for (size_t i = 0; i < n_g; ++i) {
                    if (pos >= n) return false;
                    const size_t r = (p[pos++] >> 2) & 0x03u;
                    if (n - pos < r) return false;
                    pos += r;
                }
            }
        }
        if (pos > n) return false;

        constexpr size_t kMaxReassemblyBytes = 16u * 1024u * 1024u;
        if (is_b) {
            if (n - pos > kMaxReassemblyBytes) {
                reset();
                return false;
            }
            buf_.clear();
            detail::append_bytes(buf_, p + pos, n - pos);
            in_frame_ = true;
            keyframe_ = !has_p;
            last_seq_ = pkt.sequence_number;
            timestamp_ = pkt.timestamp;
        } else {
            if (!in_frame_) return false;
            const uint16_t expected_seq = static_cast<uint16_t>(last_seq_ + 1u);
            if (pkt.sequence_number != expected_seq || pkt.timestamp != timestamp_) {
                reset();
                return false;
            }
            if (buf_.size() > kMaxReassemblyBytes || (n - pos) > kMaxReassemblyBytes - buf_.size()) {
                reset();
                return false;
            }
            detail::append_bytes(buf_, p + pos, n - pos);
            last_seq_ = pkt.sequence_number;
        }

        if (is_e && in_frame_) {
            out_frame = std::move(buf_);
            if (out_keyframe) *out_keyframe = keyframe_;
            reset();
            return true;
        }
        return false;
    }

private:
    bool                 in_frame_ = false;
    bool                 keyframe_ = false;
    uint16_t             last_seq_ = 0;
    uint32_t             timestamp_ = 0;
    std::vector<uint8_t> buf_;
};

// ============================================================================
// 4. SRTP / SRTCP (RFC 3711) — AES_CM_128_HMAC_SHA1_80
// ============================================================================

constexpr size_t kSrtpMasterKeyLen  = 16;
constexpr size_t kSrtpMasterSaltLen = 14;
constexpr size_t kSrtpEncKeyLen     = 16;
constexpr size_t kSrtpAuthKeyLen    = 20;
constexpr size_t kSrtpSaltKeyLen    = 14;
constexpr size_t kSrtpAuthTagLen    = 10; // HMAC-SHA1-80

// RFC 3711 §4.3.1 key derivation labels
constexpr uint8_t kSrtpLabelEnc      = 0x00;
constexpr uint8_t kSrtpLabelAuth     = 0x01;
constexpr uint8_t kSrtpLabelSalt     = 0x02;
constexpr uint8_t kSrtcpLabelEnc     = 0x03;
constexpr uint8_t kSrtcpLabelAuth    = 0x04;
constexpr uint8_t kSrtcpLabelSalt    = 0x05;

struct SrtpSessionKeys {
    std::array<uint8_t, kSrtpEncKeyLen>  srtp_enc{};
    std::array<uint8_t, kSrtpAuthKeyLen> srtp_auth{};
    std::array<uint8_t, kSrtpSaltKeyLen> srtp_salt{};
    std::array<uint8_t, kSrtpEncKeyLen>  srtcp_enc{};
    std::array<uint8_t, kSrtpAuthKeyLen> srtcp_auth{};
    std::array<uint8_t, kSrtpSaltKeyLen> srtcp_salt{};

    ~SrtpSessionKeys() {
        crypto::wipe(this, sizeof(*this));
    }
};

// RFC 3711 §4.3.1 / §4.3.3 AES-128-CM PRF key derivation.
inline void derive_srtp_key(const uint8_t master_key[kSrtpMasterKeyLen],
                            const uint8_t master_salt[kSrtpMasterSaltLen],
                            uint8_t label,
                            uint8_t* out, size_t out_len,
                            uint64_t r = 0)
{
    uint8_t iv[16]{};
    std::memcpy(iv, master_salt, kSrtpMasterSaltLen);
    // key_id = (label << 48) | r (56 bits), XORed right-aligned with 112-bit master_salt (bytes 7..13).
    iv[7] ^= label;
    iv[8]  ^= static_cast<uint8_t>((r >> 40) & 0xFFu);
    iv[9]  ^= static_cast<uint8_t>((r >> 32) & 0xFFu);
    iv[10] ^= static_cast<uint8_t>((r >> 24) & 0xFFu);
    iv[11] ^= static_cast<uint8_t>((r >> 16) & 0xFFu);
    iv[12] ^= static_cast<uint8_t>((r >> 8) & 0xFFu);
    iv[13] ^= static_cast<uint8_t>(r & 0xFFu);

    const crypto::Aes128 aes(master_key);
    uint8_t block[16];
    size_t pos = 0;
    uint16_t ctr = 0;
    while (pos < out_len) {
        abi::wr_be16(iv + 14, ctr++);
        aes.encrypt(iv, block);
        const size_t part = (out_len - pos < 16u) ? (out_len - pos) : 16u;
        std::memcpy(out + pos, block, part);
        pos += part;
    }
    crypto::wipe(iv, sizeof(iv));
    crypto::wipe(block, sizeof(block));
}

inline SrtpSessionKeys derive_session_keys(const uint8_t master_key[kSrtpMasterKeyLen],
                                           const uint8_t master_salt[kSrtpMasterSaltLen])
{
    SrtpSessionKeys k;
    derive_srtp_key(master_key, master_salt, kSrtpLabelEnc,   k.srtp_enc.data(),   k.srtp_enc.size());
    derive_srtp_key(master_key, master_salt, kSrtpLabelAuth,  k.srtp_auth.data(),  k.srtp_auth.size());
    derive_srtp_key(master_key, master_salt, kSrtpLabelSalt,  k.srtp_salt.data(),  k.srtp_salt.size());
    derive_srtp_key(master_key, master_salt, kSrtcpLabelEnc,  k.srtcp_enc.data(),  k.srtcp_enc.size());
    derive_srtp_key(master_key, master_salt, kSrtcpLabelAuth, k.srtcp_auth.data(), k.srtcp_auth.size());
    derive_srtp_key(master_key, master_salt, kSrtcpLabelSalt, k.srtcp_salt.data(), k.srtcp_salt.size());
    return k;
}

class SrtpSession {
public:
    SrtpSession() = default;
    ~SrtpSession() { reset(); }

    SrtpSession(const SrtpSession&) = delete;
    SrtpSession& operator=(const SrtpSession&) = delete;

    bool init(const uint8_t master_key[kSrtpMasterKeyLen],
              const uint8_t master_salt[kSrtpMasterSaltLen]) {
        if (!master_key || !master_salt) return false;
        reset();
        keys_ = derive_session_keys(master_key, master_salt);
        initialized_ = true;
        return true;
    }

    void reset() {
        crypto::wipe(&keys_, sizeof(keys_));
        initialized_ = false;
        tx_rtp_.clear();
        rx_rtp_.clear();
        tx_rtcp_index_ = 0;
        rx_rtcp_init_ = false;
        rx_rtcp_top_ = 0;
        rx_rtcp_mask_ = 0;
    }

    bool initialized() const { return initialized_; }
    const SrtpSessionKeys& session_keys() const { return keys_; }

    // RFC 3711 §3.3 SRTP Protect (AES_CM_128_HMAC_SHA1_80).
    bool protect_rtp(const uint8_t* rtp_bytes, size_t rtp_len, std::vector<uint8_t>& out_srtp) {
        if (!initialized_ || !rtp_bytes) return false;
        const size_t hdr_len = RtpPacket::header_length(rtp_bytes, rtp_len);
        if (hdr_len == 0) return false;

        const uint16_t seq  = abi::rd_be16(rtp_bytes + 2);
        const uint32_t ssrc = abi::rd_be32(rtp_bytes + 8);

        auto& st = tx_rtp_[ssrc];
        uint32_t roc = st.roc;
        if (!st.initialized) {
            st.initialized = true;
            st.roc = 0;
            st.s_l = seq;
            roc = 0;
        } else {
            roc = estimate_roc(st.roc, st.s_l, seq);
            const uint64_t new_idx = (static_cast<uint64_t>(roc) << 16) | seq;
            const uint64_t top_idx = (static_cast<uint64_t>(st.roc) << 16) | st.s_l;
            if (new_idx > top_idx) {
                st.roc = roc;
                st.s_l = seq;
            }
        }

        const uint64_t idx = (static_cast<uint64_t>(roc) << 16) | seq;

        std::vector<uint8_t> tmp(rtp_len + kSrtpAuthTagLen);
        std::memcpy(tmp.data(), rtp_bytes, rtp_len);

        // Encrypt payload (everything after RTP header) with AES-128-CM.
        if (rtp_len > hdr_len) {
            aes_cm_xor(keys_.srtp_enc.data(), keys_.srtp_salt.data(), ssrc, idx,
                       tmp.data() + hdr_len, rtp_len - hdr_len);
        }

        // Authenticate entire header + encrypted payload || ROC (big-endian 32-bit).
        uint8_t roc_be[4];
        abi::wr_be32(roc_be, roc);
        uint8_t digest[crypto::Sha1::kHash];
        crypto::Hmac<crypto::Sha1>(keys_.srtp_auth.data(), keys_.srtp_auth.size())
            .update(tmp.data(), rtp_len)
            .update(roc_be, 4)
            .final(digest);

        std::memcpy(tmp.data() + rtp_len, digest, kSrtpAuthTagLen);
        crypto::wipe(digest, sizeof(digest));
        out_srtp = std::move(tmp);
        return true;
    }

    bool protect_rtp(const std::vector<uint8_t>& rtp_bytes, std::vector<uint8_t>& out_srtp) {
        return protect_rtp(rtp_bytes.empty() ? nullptr : rtp_bytes.data(), rtp_bytes.size(), out_srtp);
    }

    // RFC 3711 §3.3 SRTP Unprotect with 80-bit HMAC-SHA1 verification & 64-packet replay window.
    bool unprotect_rtp(const uint8_t* srtp_bytes, size_t srtp_len, std::vector<uint8_t>& out_rtp) {
        if (!initialized_ || !srtp_bytes || srtp_len < kRtpFixedHeaderSize + kSrtpAuthTagLen)
            return false;

        const size_t rtp_len = srtp_len - kSrtpAuthTagLen;
        const size_t hdr_len = RtpPacket::header_length(srtp_bytes, rtp_len);
        if (hdr_len == 0) return false;

        const uint16_t seq  = abi::rd_be16(srtp_bytes + 2);
        const uint32_t ssrc = abi::rd_be32(srtp_bytes + 8);
        const uint8_t* tag  = srtp_bytes + rtp_len;

        auto it = rx_rtp_.find(ssrc);
        uint32_t v = 0;
        if (it != rx_rtp_.end() && it->second.initialized) {
            const auto& st = it->second;
            // Prevent underflow if ROC == 0 and packet appears wrapped backward.
            if (st.roc == 0 && st.s_l < 32768u && seq > static_cast<uint32_t>(st.s_l) + 32768u)
                return false;
            v = estimate_roc(st.roc, st.s_l, seq);
        }

        const uint64_t idx = (static_cast<uint64_t>(v) << 16) | seq;
        if (it != rx_rtp_.end() && it->second.initialized) {
            const auto& st = it->second;
            const uint64_t top_idx = (static_cast<uint64_t>(st.roc) << 16) | st.s_l;
            if (idx <= top_idx) {
                const uint64_t diff = top_idx - idx;
                if (diff >= 64u || ((st.replay_mask & (uint64_t{1} << diff)) != 0))
                    return false; // Replay or too old
            }
        }

        // Verify 80-bit HMAC-SHA1(k_a, srtp_packet_without_tag || v) in constant time.
        uint8_t roc_be[4];
        abi::wr_be32(roc_be, v);
        uint8_t digest[crypto::Sha1::kHash];
        crypto::Hmac<crypto::Sha1>(keys_.srtp_auth.data(), keys_.srtp_auth.size())
            .update(srtp_bytes, rtp_len)
            .update(roc_be, 4)
            .final(digest);

        const bool auth_ok = crypto::equal(digest, tag, kSrtpAuthTagLen);
        crypto::wipe(digest, sizeof(digest));
        if (!auth_ok) return false;
        if (it == rx_rtp_.end() && rx_rtp_.size() >= 1024u) return false;

        // Decrypt payload after authentication succeeds.
        std::vector<uint8_t> tmp(rtp_len);
        std::memcpy(tmp.data(), srtp_bytes, rtp_len);
        if (rtp_len > hdr_len) {
            aes_cm_xor(keys_.srtp_enc.data(), keys_.srtp_salt.data(), ssrc, idx,
                       tmp.data() + hdr_len, rtp_len - hdr_len);
        }

        // Commit replay window & ROC state.
        auto& st = (it != rx_rtp_.end()) ? it->second : rx_rtp_[ssrc];
        if (!st.initialized) {
            st.initialized = true;
            st.roc = v;
            st.s_l = seq;
            st.replay_mask = 1ULL;
        } else {
            const uint64_t top_idx = (static_cast<uint64_t>(st.roc) << 16) | st.s_l;
            if (idx > top_idx) {
                const uint64_t diff = idx - top_idx;
                st.replay_mask = (diff >= 64u) ? 1ULL : ((st.replay_mask << diff) | 1ULL);
                st.roc = v;
                st.s_l = seq;
            } else {
                const uint64_t diff = top_idx - idx;
                st.replay_mask |= (uint64_t{1} << diff);
            }
        }

        out_rtp = std::move(tmp);
        return true;
    }

    bool unprotect_rtp(const std::vector<uint8_t>& srtp_bytes, std::vector<uint8_t>& out_rtp) {
        return unprotect_rtp(srtp_bytes.empty() ? nullptr : srtp_bytes.data(), srtp_bytes.size(), out_rtp);
    }

    // RFC 3711 §3.4 SRTCP Protect (AES_CM_128_HMAC_SHA1_80).
    bool protect_rtcp(const uint8_t* rtcp_bytes, size_t rtcp_len, std::vector<uint8_t>& out_srtcp) {
        if (!initialized_ || !rtcp_bytes || rtcp_len < 8) return false;
        if ((rtcp_bytes[0] >> 6) != 2u) return false;

        const uint32_t ssrc = abi::rd_be32(rtcp_bytes + 4);
        const uint32_t idx = tx_rtcp_index_ & 0x7FFFFFFFu;
        tx_rtcp_index_ = (tx_rtcp_index_ + 1u) & 0x7FFFFFFFu;

        std::vector<uint8_t> tmp(rtcp_len + 4u + kSrtpAuthTagLen);
        std::memcpy(tmp.data(), rtcp_bytes, rtcp_len);

        if (rtcp_len > 8u) {
            aes_cm_xor(keys_.srtcp_enc.data(), keys_.srtcp_salt.data(), ssrc,
                       static_cast<uint64_t>(idx), tmp.data() + 8u, rtcp_len - 8u);
        }

        // E-bit = 1 (encrypted) | 31-bit SRTCP index
        abi::wr_be32(tmp.data() + rtcp_len, 0x80000000u | idx);

        uint8_t digest[crypto::Sha1::kHash];
        crypto::Hmac<crypto::Sha1>(keys_.srtcp_auth.data(), keys_.srtcp_auth.size())
            .update(tmp.data(), rtcp_len + 4u)
            .final(digest);

        std::memcpy(tmp.data() + rtcp_len + 4u, digest, kSrtpAuthTagLen);
        crypto::wipe(digest, sizeof(digest));
        out_srtcp = std::move(tmp);
        return true;
    }

    bool protect_rtcp(const std::vector<uint8_t>& rtcp_bytes, std::vector<uint8_t>& out_srtcp) {
        return protect_rtcp(rtcp_bytes.empty() ? nullptr : rtcp_bytes.data(), rtcp_bytes.size(), out_srtcp);
    }

    // RFC 3711 §3.4 SRTCP Unprotect with 80-bit HMAC-SHA1 verification & replay check.
    bool unprotect_rtcp(const uint8_t* srtcp_bytes, size_t srtcp_len, std::vector<uint8_t>& out_rtcp) {
        if (!initialized_ || !srtcp_bytes || srtcp_len < 8u + 4u + kSrtpAuthTagLen) return false;
        if ((srtcp_bytes[0] >> 6) != 2u) return false;

        const size_t rtcp_len = srtcp_len - 4u - kSrtpAuthTagLen;
        const uint32_t e_and_idx = abi::rd_be32(srtcp_bytes + rtcp_len);
        const bool encrypted = (e_and_idx & 0x80000000u) != 0;
        const uint32_t idx = e_and_idx & 0x7FFFFFFFu;
        const uint8_t* tag = srtcp_bytes + rtcp_len + 4u;

        if (rx_rtcp_init_ && idx <= rx_rtcp_top_) {
            const uint32_t diff = rx_rtcp_top_ - idx;
            if (diff >= 64u || ((rx_rtcp_mask_ & (uint64_t{1} << diff)) != 0))
                return false; // Replay or outside window
        }

        uint8_t digest[crypto::Sha1::kHash];
        crypto::Hmac<crypto::Sha1>(keys_.srtcp_auth.data(), keys_.srtcp_auth.size())
            .update(srtcp_bytes, rtcp_len + 4u)
            .final(digest);

        const bool auth_ok = crypto::equal(digest, tag, kSrtpAuthTagLen);
        crypto::wipe(digest, sizeof(digest));
        if (!auth_ok) return false;

        std::vector<uint8_t> tmp(rtcp_len);
        std::memcpy(tmp.data(), srtcp_bytes, rtcp_len);
        if (encrypted && rtcp_len > 8u) {
            const uint32_t ssrc = abi::rd_be32(srtcp_bytes + 4);
            aes_cm_xor(keys_.srtcp_enc.data(), keys_.srtcp_salt.data(), ssrc,
                       static_cast<uint64_t>(idx), tmp.data() + 8u, rtcp_len - 8u);
        }

        if (!rx_rtcp_init_) {
            rx_rtcp_init_ = true;
            rx_rtcp_top_ = idx;
            rx_rtcp_mask_ = 1ULL;
        } else if (idx > rx_rtcp_top_) {
            const uint32_t diff = idx - rx_rtcp_top_;
            rx_rtcp_mask_ = (diff >= 64u) ? 1ULL : ((rx_rtcp_mask_ << diff) | 1ULL);
            rx_rtcp_top_ = idx;
        } else {
            const uint32_t diff = rx_rtcp_top_ - idx;
            rx_rtcp_mask_ |= (uint64_t{1} << diff);
        }

        out_rtcp = std::move(tmp);
        return true;
    }

    bool unprotect_rtcp(const std::vector<uint8_t>& srtcp_bytes, std::vector<uint8_t>& out_rtcp) {
        return unprotect_rtcp(srtcp_bytes.empty() ? nullptr : srtcp_bytes.data(), srtcp_bytes.size(), out_rtcp);
    }

private:
    struct StreamState {
        bool     initialized = false;
        uint32_t roc = 0;
        uint16_t s_l = 0;
        uint64_t replay_mask = 0;
    };

    // RFC 3711 Appendix A ROC estimation.
    static uint32_t estimate_roc(uint32_t roc, uint16_t s_l, uint16_t seq) {
        if (s_l < 32768u) {
            if (static_cast<uint32_t>(seq) > static_cast<uint32_t>(s_l) + 32768u) {
                return (roc > 0) ? (roc - 1u) : 0u;
            }
            return roc;
        }
        if (static_cast<uint32_t>(s_l) - 32768u > static_cast<uint32_t>(seq)) {
            return roc + 1u;
        }
        return roc;
    }

    // RFC 3711 §4.1.1 AES-128-CM keystream XOR:
    //   IV = (k_s << 16) ^ (SSRC << 64) ^ (idx << 16)
    static void aes_cm_xor(const uint8_t key[16], const uint8_t salt[14],
                           uint32_t ssrc, uint64_t idx48,
                           uint8_t* data, size_t len) {
        uint8_t iv[16]{};
        std::memcpy(iv, salt, 14);
        // SSRC << 64 occupies bytes [4..7]
        iv[4] ^= static_cast<uint8_t>((ssrc >> 24) & 0xFFu);
        iv[5] ^= static_cast<uint8_t>((ssrc >> 16) & 0xFFu);
        iv[6] ^= static_cast<uint8_t>((ssrc >> 8) & 0xFFu);
        iv[7] ^= static_cast<uint8_t>(ssrc & 0xFFu);
        // idx (48-bit) << 16 occupies bytes [8..13]
        iv[8]  ^= static_cast<uint8_t>((idx48 >> 40) & 0xFFu);
        iv[9]  ^= static_cast<uint8_t>((idx48 >> 32) & 0xFFu);
        iv[10] ^= static_cast<uint8_t>((idx48 >> 24) & 0xFFu);
        iv[11] ^= static_cast<uint8_t>((idx48 >> 16) & 0xFFu);
        iv[12] ^= static_cast<uint8_t>((idx48 >> 8) & 0xFFu);
        iv[13] ^= static_cast<uint8_t>(idx48 & 0xFFu);

        const crypto::Aes128 aes(key);
        uint8_t ks[16];
        size_t pos = 0;
        uint16_t ctr = 0;
        while (pos < len) {
            abi::wr_be16(iv + 14, ctr++);
            aes.encrypt(iv, ks);
            const size_t part = (len - pos < 16u) ? (len - pos) : 16u;
            for (size_t i = 0; i < part; ++i) data[pos + i] ^= ks[i];
            pos += part;
        }
        crypto::wipe(iv, sizeof(iv));
        crypto::wipe(ks, sizeof(ks));
    }

    SrtpSessionKeys                         keys_{};
    bool                                    initialized_ = false;
    std::unordered_map<uint32_t, StreamState> tx_rtp_;
    std::unordered_map<uint32_t, StreamState> rx_rtp_;
    uint32_t                                tx_rtcp_index_ = 0;
    bool                                    rx_rtcp_init_ = false;
    uint32_t                                rx_rtcp_top_ = 0;
    uint64_t                                rx_rtcp_mask_ = 0;
};

} // namespace media::rtc
