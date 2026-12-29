// SMB2/SMB3 network filesystem client server over TCP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "common/klog.h"
#include "common/random.h"
#include "common/access.h"
#include "common/open_files.h"
#include "common/read_all.h"
#include "common/ring_client.h"
#include "common/vec.h"
#include "crypto/aes_modes.h"
#include "crypto/hmac.h"
#include "crypto/md4.h"
#include "crypto/md5.h"
#include "crypto/sha256.h"
#include "fs/upcase.h"

namespace {

// ---------------------------------------------------------------------------
// SHM mapping for client IPC requests + local SHM for /dev/net/tcp I/O
// ---------------------------------------------------------------------------

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t off = 0, uint32_t len = 0) {
    static usr::ClientShmWindow w{0u};
    return w.map(ring, shm_id, off, len);
}

uint32_t g_tcp_shm_bytes = 0;
uint32_t g_tcp_shm_id = 0;
uint8_t* g_tcp_shm_buf = nullptr;

bool ensure_tcp_shm(abi::IoRing& ring) {
    if (g_tcp_shm_buf != nullptr) return true;
    constexpr uint32_t kShmCandidates[] = {65536u, 32768u, 16384u, 8192u, 4096u};
    for (uint32_t bytes : kShmCandidates) {
        const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, bytes, 0, 201));
        if (id <= 0) continue;
        if (const uintptr_t va = usr::shm_map(ring, static_cast<uint32_t>(id))) {
            g_tcp_shm_id = static_cast<uint32_t>(id);
            g_tcp_shm_buf = reinterpret_cast<uint8_t*>(va);
            g_tcp_shm_bytes = bytes;
            return true;
        }
        usr::shm_unmap(ring, static_cast<uint32_t>(id));
    }
    return false;
}

// ---------------------------------------------------------------------------
// String / UTF-16LE / ASN.1 DER utilities
// ---------------------------------------------------------------------------

bool starts_with(const char* s, size_t len, const char* pre) {
    size_t i = 0;
    while (pre[i] != '\0') {
        if (i >= len || s[i] != pre[i]) return false;
        ++i;
    }
    return true;
}

void copy_str(char* dst, size_t cap, const char* src, size_t len) {
    if (cap == 0) return;
    size_t n = (len < cap - 1u) ? len : (cap - 1u);
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
    dst[n] = '\0';
}

bool cstr_eq(const char* a, const char* b) {
    while (*a != '\0' && *a == *b) { ++a; ++b; }
    return *a == *b;
}

void copy_cstr(char* dst, size_t cap, const char* src) {
    copy_str(dst, cap, src, usr::cstr_len(src));
}

// False if the text is not valid.
bool append_utf16le(usr::Vec<uint8_t>& out, const char* s, size_t len, bool upper = false, bool slash_to_bs = false) {
    return utf8::to_utf16(s, len, [&](uint16_t c) {
        if (slash_to_bs && c == '/') c = '\\';
        if (upper) c = static_cast<uint16_t>(upcase::upper(c));
        (void)out.push(static_cast<uint8_t>(c));
        (void)out.push(static_cast<uint8_t>(c >> 8));
    });
}

void decode_utf16le_to_utf8(const uint8_t* src, size_t byte_len, usr::Vec<char>& out) {
    utf8::from_utf16(byte_len / 2u, [&](size_t i) { return uint32_t{abi::rd_le16(src + i * 2u)}; }, [&](uint32_t c) {
        char b[utf8::kMostBytes];
        (void)out.append(b, utf8::encode(c, b));
    });
}

void der_wrap(uint8_t tag, const uint8_t* body, size_t body_len, usr::Vec<uint8_t>& out) {
    out.clear();
    (void)out.push(tag);
    if (body_len < 128u) {
        (void)out.push(static_cast<uint8_t>(body_len));
    } else if (body_len < 256u) {
        (void)out.push(0x81u);
        (void)out.push(static_cast<uint8_t>(body_len));
    } else {
        (void)out.push(0x82u);
        (void)out.push(static_cast<uint8_t>((body_len >> 8) & 0xFFu));
        (void)out.push(static_cast<uint8_t>(body_len & 0xFFu));
    }
    (void)out.append(body, body_len);
}

// NIST SP800-108 Counter Mode KDF (HMAC-SHA256, L=128 bits) for SMB 3.0/3.0.2
void sp800_108_kdf128(const uint8_t ki[16], const uint8_t* label, size_t label_len,
                      const uint8_t* ctx, size_t ctx_len, uint8_t out[16]) {
    uint8_t ctr[4], lbits[4], digest[32];
    const uint8_t zero = 0u;
    abi::wr_be32(ctr, 1u);
    abi::wr_be32(lbits, 128u);
    crypto::Hmac<crypto::Sha256>(ki, 16u).update(ctr, 4u).update(label, label_len).update(&zero, 1u).update(ctx, ctx_len).update(lbits, 4u).final(digest);
    __builtin_memcpy(out, digest, 16u);
}

using SmbCcm = crypto::AesCcm<11, 16>;

// ---------------------------------------------------------------------------
// SMB2/SMB3 constants
// ---------------------------------------------------------------------------

constexpr uint32_t kSmb2Magic          = 0x424D53FEu; // 0xFE 'S' 'M' 'B'
constexpr uint32_t kSmb3TransformMagic = 0x424D53FDu; // 0xFD 'S' 'M' 'B'
constexpr size_t   kSmb2HdrLen         = 64u;
constexpr size_t   kSmb3TransformHdrLen = 52u;

constexpr uint16_t kCmdNegotiate      = 0u;
constexpr uint16_t kCmdSessionSetup   = 1u;
constexpr uint16_t kCmdLogoff         = 2u;
constexpr uint16_t kCmdTreeConnect    = 3u;
constexpr uint16_t kCmdTreeDisconnect = 4u;
constexpr uint16_t kCmdCreate         = 5u;
constexpr uint16_t kCmdClose          = 6u;
constexpr uint16_t kCmdRead           = 8u;
constexpr uint16_t kCmdWrite          = 9u;
constexpr uint16_t kCmdQueryDirectory = 14u;
constexpr uint16_t kCmdSetInfo        = 17u;

constexpr uint32_t kFlagAsync              = 0x00000002u;
constexpr uint32_t kFlagSigned             = 0x00000008u;
constexpr uint16_t kSecModeSigningRequired = 0x0002u;
constexpr uint32_t kCapEncryption          = 0x00000040u;
constexpr uint16_t kSessFlagIsGuest        = 0x0001u;
constexpr uint16_t kSessFlagIsNull         = 0x0002u;
constexpr uint16_t kSessFlagEncryptData    = 0x0004u;
constexpr uint32_t kShareFlagEncryptData   = 0x00008000u;

constexpr uint8_t  kInfoTypeFile       = 1u;
constexpr uint8_t  kFileRenameInfo     = 0x0Au;
constexpr uint8_t  kFileEndOfFileInfo  = 0x14u;

constexpr uint32_t kStatusSuccess          = 0x00000000u;
constexpr uint32_t kStatusPending          = 0x00000103u;
constexpr uint32_t kStatusNoMoreFiles      = 0x80000006u;
constexpr uint32_t kStatusEndOfFile        = 0xC0000011u;
constexpr uint32_t kStatusMoreProcessing   = 0xC0000016u;
constexpr uint32_t kStatusObjectNameColl   = 0xC0000035u;
constexpr uint32_t kStatusAccessDenied     = 0xC0000022u;
constexpr uint32_t kStatusInvalidParameter = 0xC000000Du;
constexpr uint32_t kStatusSharingViolation = 0xC0000043u;
constexpr uint32_t kStatusDirNotEmpty      = 0xC0000101u;
constexpr uint32_t kStatusNotADirectory    = 0xC0000103u;

constexpr uint32_t kAttrDirectory = 0x00000010u;
constexpr uint32_t kAttrNormal    = 0x00000080u;

constexpr uint32_t kAccessRead     = 0x00120089u;
constexpr uint32_t kAccessReadWrite = 0x0012019Fu;
constexpr uint32_t kAccessReadAttr = 0x00000080u;
constexpr uint32_t kAccessDelete   = 0x00010000u;

constexpr uint32_t kShareAll = 0x00000007u;

constexpr uint32_t kDispOpen        = 1u;
constexpr uint32_t kDispCreate      = 2u;
constexpr uint32_t kDispOpenIf      = 3u;
constexpr uint32_t kDispOverwrite   = 4u;
constexpr uint32_t kDispOverwriteIf = 5u;

constexpr uint32_t kOptDirectory     = 0x00000001u;
constexpr uint32_t kOptNonDirectory  = 0x00000040u;
constexpr uint32_t kOptDeleteOnClose = 0x00001000u;

constexpr uint64_t kWinEpochDiff = 116444736000000000ULL;

struct SmbFileId {
    uint8_t raw[16]{};
};

// ---------------------------------------------------------------------------
// SMB2/SMB3 Client
// ---------------------------------------------------------------------------

struct SmbClient {
    int32_t clone_fd = -1;
    int32_t ctl_fd = -1;
    int32_t data_fd = -1;
    bool    mounted = false;

    char     server_ip[32]{};
    char     server_port[12]{};
    char     share_name[64]{};
    char     username[64]{};
    char     password[64]{};
    char     mount_path[64]{};

    uint16_t dialect = 0;
    uint16_t server_sec_mode = 0;
    uint64_t message_id = 0;
    uint64_t session_id = 0;
    uint32_t tree_id = 0;
    uint32_t max_read = 65536u;
    uint32_t max_write = 65536u;
    uint32_t max_transact = 65536u;
    uint32_t ops_count = 0;
    uint32_t last_status = 0;
    const char* last_err = "none";

    bool     want_sign = false;
    bool     want_encrypt = false;
    bool     keys_derived = false;
    bool     sign_active = false;
    bool     encrypt_active = false;
    uint64_t enc_nonce_ctr = 0;
    struct { // drawn for each connection
        uint8_t guid[16], challenge[8], nonce[3];
    } random{};
    uint8_t  session_base_key[16]{};
    uint8_t  signing_key[16]{};
    uint8_t  encrypt_key[16]{};
    uint8_t  decrypt_key[16]{};

    int32_t open_retry(abi::IoRing& ring, const char* path, uint32_t flags) {
        const size_t len = usr::cstr_len(path);
        int32_t fd = abi::kErrAgain;
        for (int tries = 0; tries < 500 && fd == abi::kErrAgain; ++tries) {
            fd = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kOpen, 0,
                                                    reinterpret_cast<uintptr_t>(path),
                                                    static_cast<uint32_t>(len), flags, 219));
            if (fd == abi::kErrAgain) {
                if (tries < 64) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 220));
                else usr::sleep_ms(ring, 1u);
            }
        }
        return fd;
    }

    void close_tcp(abi::IoRing& ring) {
        if (data_fd >= 0) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(data_fd), 0, 0, 0, 210));
            data_fd = -1;
        }
        if (ctl_fd >= 0) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(ctl_fd), 0, 0, 0, 211));
            ctl_fd = -1;
        }
        if (clone_fd >= 0) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(clone_fd), 0, 0, 0, 212));
            clone_fd = -1;
        }
        mounted = false;
        dialect = 0;
        server_sec_mode = 0;
        session_id = 0;
        tree_id = 0;
        message_id = 0;
        keys_derived = false;
        sign_active = false;
        encrypt_active = false;
        enc_nonce_ctr = 0;
        __builtin_memset(session_base_key, 0, sizeof(session_base_key));
        __builtin_memset(signing_key, 0, sizeof(signing_key));
        __builtin_memset(encrypt_key, 0, sizeof(encrypt_key));
        __builtin_memset(decrypt_key, 0, sizeof(decrypt_key));
    }

    bool tcp_write_all(abi::IoRing& ring, const uint8_t* data, size_t len) {
        if (data_fd < 0 || !ensure_tcp_shm(ring)) return false;
        size_t off = 0;
        const size_t max_chunk = (g_tcp_shm_bytes > 2048u) ? (g_tcp_shm_bytes - 2048u) : 1460u;
        while (off < len) {
            size_t chunk = len - off;
            if (chunk > max_chunk) chunk = max_chunk;
            __builtin_memcpy(g_tcp_shm_buf + 2048u, data + off, chunk);
            abi::Sqe sqe = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(data_fd),
                                         0, static_cast<uint32_t>(chunk), 0, 213);
            sqe.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply; // the next chunk uses the same buffer
            sqe.offset = 2048u;
            sqe.aux[0] = g_tcp_shm_id;
            int32_t w = abi::kErrAgain;
            for (int tries = 0; tries < 500 && w == abi::kErrAgain; ++tries) {
                w = usr::ring_call(ring, sqe);
                if (w == abi::kErrAgain) {
                    if (tries < 64) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 214));
                    else usr::sleep_ms(ring, 1u);
                }
            }
            if (w <= 0) return false;
            const size_t wrote = (static_cast<size_t>(w) < chunk) ? static_cast<size_t>(w) : chunk;
            off += wrote;
        }
        return true;
    }

    // Without the rest of a record nothing later on the connection can be read.
    bool tcp_read_exact(abi::IoRing& ring, uint8_t* dst, size_t len, bool record_start = false) {
        if (data_fd < 0 || !ensure_tcp_shm(ring)) return false;
        size_t off = 0;
        int empty_tries = 0;
        while (off < len) {
            size_t chunk = len - off;
            if (chunk > g_tcp_shm_bytes) chunk = g_tcp_shm_bytes;
            abi::Sqe sqe = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(data_fd),
                                         0, static_cast<uint32_t>(chunk), 0, 215);
            sqe.flags = abi::kSqeFlagShm;
            sqe.offset = 0;
            sqe.aux[0] = g_tcp_shm_id;
            const int32_t r = usr::ring_call(ring, sqe);
            if (r == abi::kErrAgain) {
                if (++empty_tries > 600) {
                    if (!record_start || off) close_tcp(ring);
                    last_err = "rx_timeout";
                    return false;
                }
                if (empty_tries > 64) usr::sleep_ms(ring, 2u);
                else usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 216));
                continue;
            }
            if (r <= 0) { close_tcp(ring); last_err = "rx_eof"; return false; }
            empty_tries = 0;
            const size_t got = (static_cast<size_t>(r) < chunk) ? static_cast<size_t>(r) : chunk;
            __builtin_memcpy(dst + off, g_tcp_shm_buf, got);
            off += got;
        }
        return true;
    }

    bool connect_tcp(abi::IoRing& ring, const char* ip, const char* port) {
        close_tcp(ring);
        if (!ensure_tcp_shm(ring)) { last_err = "shm"; return false; }

        clone_fd = open_retry(ring, "/dev/net/tcp/clone", abi::kOpenRead | abi::kOpenWrite);
        if (clone_fd < 0) { last_err = "clone"; return false; }

        g_tcp_shm_buf[0] = 0;
        abi::Sqe rsqe = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(clone_fd), 0, 15u, 0, 221);
        rsqe.flags = abi::kSqeFlagShm;
        rsqe.offset = 0;
        rsqe.aux[0] = g_tcp_shm_id;
        int32_t cn = abi::kErrAgain;
        for (int tries = 0; tries < 500 && cn == abi::kErrAgain; ++tries) {
            cn = usr::ring_call(ring, rsqe);
            if (cn == abi::kErrAgain) {
                if (tries < 64) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 222));
                else usr::sleep_ms(ring, 1u);
            }
        }
        if (cn <= 0) { last_err = "clone_rd"; close_tcp(ring); return false; }

        char cid[16]{};
        size_t clen = 0;
        while (clen < 15u && g_tcp_shm_buf[clen] >= '0' && g_tcp_shm_buf[clen] <= '9') {
            cid[clen] = static_cast<char>(g_tcp_shm_buf[clen]);
            ++clen;
        }
        cid[clen] = '\0';
        if (clen == 0) { last_err = "clone_id"; close_tcp(ring); return false; }

        char ctl_path[64], data_path[64];
        (void)usr::fmt_buf(ctl_path, "/dev/net/tcp/%s/ctl", cid);
        (void)usr::fmt_buf(data_path, "/dev/net/tcp/%s/data", cid);

        ctl_fd = open_retry(ring, ctl_path, abi::kOpenRead | abi::kOpenWrite);
        if (ctl_fd < 0) { last_err = "ctl_open"; close_tcp(ring); return false; }

        char cmd[96];
        const size_t p = usr::fmt_buf(cmd, "connect %s!%s", ip, port);
        for (size_t i = 0; i < p; ++i) g_tcp_shm_buf[2048u + i] = static_cast<uint8_t>(cmd[i]);

        abi::Sqe wsqe = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(ctl_fd),
                                      0, static_cast<uint32_t>(p), 0, 217);
        wsqe.flags = abi::kSqeFlagShm;
        wsqe.offset = 2048u;
        wsqe.aux[0] = g_tcp_shm_id;
        int32_t cw = abi::kErrAgain;
        for (int tries = 0; tries < 500 && cw == abi::kErrAgain; ++tries) {
            cw = usr::ring_call(ring, wsqe);
            if (cw == abi::kErrAgain) {
                if (tries < 64) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 218));
                else usr::sleep_ms(ring, 1u);
            }
        }
        if (cw < 0) { last_err = "tcp_conn"; close_tcp(ring); return false; }

        data_fd = open_retry(ring, data_path, abi::kOpenRead | abi::kOpenWrite);
        if (data_fd < 0) { last_err = "data_open"; close_tcp(ring); return false; }
        return true;
    }

    // Build a 64-byte SMB2 header at the start of `pkt` (after 4-byte NetBIOS header placeholder).
    bool begin_smb2(usr::Vec<uint8_t>& pkt, uint16_t cmd, size_t body_len, uint16_t credit_charge = 1u) {
        pkt.clear();
        if (!pkt.resize(4u + kSmb2HdrLen + body_len)) return false;
        uint8_t* h = pkt.data() + 4u;
        abi::wr_le32(h + 0u, kSmb2Magic);
        abi::wr_le16(h + 4u, static_cast<uint16_t>(kSmb2HdrLen));
        abi::wr_le16(h + 6u, (dialect >= 0x0210u) ? credit_charge : 0u);
        abi::wr_le32(h + 8u, 0u);           // Status
        abi::wr_le16(h + 12u, cmd);
        abi::wr_le16(h + 14u, 31u);         // CreditRequest
        abi::wr_le32(h + 16u, 0u);          // Flags
        abi::wr_le32(h + 20u, 0u);          // NextCommand
        abi::wr_le64(h + 24u, message_id);
        abi::wr_le32(h + 32u, 0u);          // Reserved
        abi::wr_le32(h + 36u, tree_id);
        abi::wr_le64(h + 40u, session_id);
        return true;
    }

    void compute_smb_signature(const uint8_t* msg, size_t len, uint8_t out[16]) const {
        if (dialect >= 0x0300u) {
            crypto::aes_cmac(out, crypto::Aes128(signing_key), msg, len);
        } else {
            uint8_t digest[32];
            crypto::hmac<crypto::Sha256>(digest, signing_key, 16u, msg, len);
            __builtin_memcpy(out, digest, 16u);
        }
    }

    bool transact(abi::IoRing& ring, usr::Vec<uint8_t>& pkt, usr::Vec<uint8_t>& resp, uint32_t* out_status) {
        if (pkt.size() < 4u + kSmb2HdrLen) return false;
        const uint32_t smb_len = static_cast<uint32_t>(pkt.size() - 4u);

        const uint16_t expected_cmd = abi::rd_le16(pkt.data() + 4u + 12u);
        const uint64_t expected_mid = message_id++;
        abi::wr_le64(pkt.data() + 4u + 24u, expected_mid);

        // Sign outgoing SMB2 message when signing is active and not encrypting
        if (sign_active && keys_derived && !encrypt_active) {
            uint8_t* h = pkt.data() + 4u;
            abi::wr_le32(h + 16u, abi::rd_le32(h + 16u) | kFlagSigned);
            __builtin_memset(h + 48u, 0, 16u);
            uint8_t sig[16];
            compute_smb_signature(h, smb_len, sig);
            __builtin_memcpy(h + 48u, sig, 16u);
        }

        if (encrypt_active && keys_derived) {
            usr::Vec<uint8_t> enc;
            if (!enc.resize(4u + kSmb3TransformHdrLen + smb_len)) {
                last_err = "oom";
                return false;
            }
            const uint32_t total_len = static_cast<uint32_t>(kSmb3TransformHdrLen + smb_len);
            abi::wr_be32(enc.data(), total_len & 0x00FFFFFFu);
            uint8_t* th = enc.data() + 4u;
            abi::wr_le32(th + 0u, kSmb3TransformMagic);
            // 11-byte CCM nonce (remaining 5 bytes zero-padded)
            uint8_t nonce11[11]{};
            __builtin_memcpy(nonce11, random.nonce, sizeof(random.nonce));
            abi::wr_le64(nonce11 + 3u, ++enc_nonce_ctr);
            __builtin_memcpy(th + 20u, nonce11, 11u);
            __builtin_memset(th + 31u, 0, 5u);
            abi::wr_le32(th + 36u, smb_len);
            abi::wr_le16(th + 40u, 0u);     // Reserved
            abi::wr_le16(th + 42u, 0x0001u); // AES-128-CCM / Encrypted
            abi::wr_le64(th + 44u, session_id);

            if (!SmbCcm(encrypt_key).seal(th + kSmb3TransformHdrLen, th + 4u, th + 20u, th + 20u, 32u,
                                          pkt.data() + 4u, smb_len)) {
                last_err = "encrypt";
                return false;
            }

            if (!tcp_write_all(ring, enc.data(), enc.size())) {
                last_err = "tx";
                return false;
            }
        } else {
            abi::wr_be32(pkt.data(), smb_len & 0x00FFFFFFu);
            if (!tcp_write_all(ring, pkt.data(), pkt.size())) {
                last_err = "tx";
                return false;
            }
        }

        for (uint32_t tries = 0; tries < 16u; ++tries) {
            uint8_t nb[4]{};
            if (!tcp_read_exact(ring, nb, 4u, true)) {
                last_err = "rx_nb";
                return false;
            }
            const uint32_t nb_word = abi::rd_be32(nb);
            if ((nb_word >> 24) == 0x85u) continue; // NetBIOS session keep-alive
            const uint32_t rlen = nb_word & 0x00FFFFFFu;
            if (rlen < kSmb2HdrLen || rlen > 512u * 1024u) {
                last_err = "rx_len";
                close_tcp(ring);
                return false;
            }
            resp.clear();
            if (!resp.resize(rlen)) {
                last_err = "oom";
                close_tcp(ring);
                return false;
            }
            if (!tcp_read_exact(ring, resp.data(), rlen)) {
                last_err = "rx_body";
                return false;
            }

            const uint32_t magic = abi::rd_le32(resp.data());
            if (magic == kSmb3TransformMagic) {
                if (!keys_derived || resp.size() < kSmb3TransformHdrLen + kSmb2HdrLen) {
                    last_err = "enc_hdr";
                    return false;
                }
                const uint32_t orig_len = abi::rd_le32(resp.data() + 36u);
                if (orig_len < kSmb2HdrLen || kSmb3TransformHdrLen + orig_len > resp.size()) {
                    last_err = "enc_len";
                    return false;
                }
                usr::Vec<uint8_t> plain;
                if (!plain.resize(orig_len)) {
                    last_err = "oom";
                    return false;
                }
                if (!SmbCcm(decrypt_key).open(plain.data(), resp.data() + 4u, resp.data() + 20u, resp.data() + 20u, 32u,
                                              resp.data() + kSmb3TransformHdrLen, orig_len)) {
                    last_err = "decrypt";
                    return false;
                }
                resp = static_cast<usr::Vec<uint8_t>&&>(plain);
                if (abi::rd_le32(resp.data()) != kSmb2Magic) {
                    last_err = "bad_magic";
                    return false;
                }
            } else if (magic == kSmb2Magic) {
                if (encrypt_active) {
                    last_err = "unencrypted";
                    return false;
                }
                if (sign_active && keys_derived) {
                    const uint32_t st_hdr = abi::rd_le32(resp.data() + 8u);
                    const uint32_t flags = abi::rd_le32(resp.data() + 16u);
                    const bool async_pending = (st_hdr == kStatusPending) && ((flags & kFlagAsync) != 0u);
                    if ((flags & kFlagSigned) == 0u) {
                        if (!async_pending) {
                            last_err = "unsigned";
                            return false;
                        }
                    } else {
                        uint8_t got_sig[16];
                        __builtin_memcpy(got_sig, resp.data() + 48u, 16u);
                        __builtin_memset(resp.data() + 48u, 0, 16u);
                        uint8_t exp_sig[16];
                        compute_smb_signature(resp.data(), resp.size(), exp_sig);
                        __builtin_memcpy(resp.data() + 48u, got_sig, 16u);
                        if (!crypto::equal(got_sig, exp_sig, 16u)) {
                            last_err = "bad_sig";
                            return false;
                        }
                    }
                }
            } else {
                last_err = "bad_magic";
                return false;
            }

            if (abi::rd_le64(resp.data() + 24u) != expected_mid) continue; // of a request that was given up
            if (abi::rd_le16(resp.data() + 12u) != expected_cmd ||
                (session_id != 0u && abi::rd_le64(resp.data() + 40u) != session_id)) {
                last_err = "bad_reply_hdr";
                return false;
            }

            const uint32_t st = abi::rd_le32(resp.data() + 8u);
            if (st == kStatusPending) continue; // Wait for final async completion
            last_status = st;
            ++ops_count;
            if (out_status) *out_status = st;
            return true;
        }
        last_err = "pending_loop";
        return false;
    }

    // 1. NEGOTIATE (cmd 0)
    bool smb_negotiate(abi::IoRing& ring) {
        static constexpr uint16_t kDialects[4] = {0x0202u, 0x0210u, 0x0300u, 0x0302u};
        // Body: 36B fixed + 8B dialects = 44B
        constexpr size_t kBodyLen = 36u + 8u;
        if (!usr::wait_random(ring, &random, sizeof(random))) {
            last_err = "random";
            return false;
        }
        usr::Vec<uint8_t> req, resp;
        if (!begin_smb2(req, kCmdNegotiate, kBodyLen, 0u)) return false;
        uint8_t* b = req.data() + 4u + kSmb2HdrLen;

        abi::wr_le16(b + 0u, 36u);          // StructureSize
        abi::wr_le16(b + 2u, 4u);           // DialectCount
        abi::wr_le16(b + 4u, 1u);           // SecurityMode: SIGNING_ENABLED
        abi::wr_le16(b + 6u, 0u);           // Reserved
        abi::wr_le32(b + 8u, kCapEncryption); // Capabilities: SMB2_GLOBAL_CAP_ENCRYPTION
        __builtin_memcpy(b + 12u, random.guid, 16u);
        abi::wr_le64(b + 28u, 0u);          // ClientStartTime

        for (size_t i = 0; i < 4u; ++i) abi::wr_le16(b + 36u + i * 2u, kDialects[i]);

        uint32_t st = 1u;
        if (!transact(ring, req, resp, &st) || st != kStatusSuccess || resp.size() < kSmb2HdrLen + 64u) {
            last_err = "negotiate";
            return false;
        }
        const uint8_t* rb = resp.data() + kSmb2HdrLen;
        server_sec_mode = abi::rd_le16(rb + 2u);
        dialect = abi::rd_le16(rb + 4u);
        bool dialect_ok = false;
        for (size_t i = 0; i < 4u; ++i) {
            if (dialect == kDialects[i]) { dialect_ok = true; break; }
        }
        if (!dialect_ok) {
            last_err = "bad_dialect";
            return false;
        }
        max_transact = abi::rd_le32(rb + 28u);
        max_read = abi::rd_le32(rb + 32u);
        max_write = abi::rd_le32(rb + 36u);
        if (max_read == 0u || max_read > 65536u) max_read = 65536u;
        if (max_write == 0u || max_write > 65536u) max_write = 65536u;
        if (max_transact == 0u || max_transact > 65536u) max_transact = 65536u;
        return true;
    }

    // Build SPNEGO NegTokenInit wrapping NTLMSSP Type 1 (Negotiate)
    void build_ntlm_type1_spnego(usr::Vec<uint8_t>& out) {
        uint8_t ntlm1[32]{};
        __builtin_memcpy(ntlm1, "NTLMSSP\0", 8u);
        abi::wr_le32(ntlm1 + 8u, 1u);          // Type 1
        abi::wr_le32(ntlm1 + 12u, 0x00088207u); // UNICODE | OEM | REQUEST_TARGET | NTLM | EXTENDED_SESSIONSECURITY

        static constexpr uint8_t kOidSpnego[8] = {0x06, 0x06, 0x2B, 0x06, 0x01, 0x05, 0x05, 0x02};
        static constexpr uint8_t kOidNtlm[12]  = {0x06, 0x0A, 0x2B, 0x06, 0x01, 0x04, 0x01, 0x82, 0x37, 0x02, 0x02, 0x0A};

        usr::Vec<uint8_t> mech_list, mech_types, oct_tok, mech_tok, seq_body, seq, neg_init, gss_body;
        der_wrap(0x30u, kOidNtlm, sizeof(kOidNtlm), mech_list);
        der_wrap(0xA0u, mech_list.data(), mech_list.size(), mech_types);
        der_wrap(0x04u, ntlm1, sizeof(ntlm1), oct_tok);
        der_wrap(0xA2u, oct_tok.data(), oct_tok.size(), mech_tok);
        (void)seq_body.append(mech_types.data(), mech_types.size());
        (void)seq_body.append(mech_tok.data(), mech_tok.size());
        der_wrap(0x30u, seq_body.data(), seq_body.size(), seq);
        der_wrap(0xA0u, seq.data(), seq.size(), neg_init);
        (void)gss_body.append(kOidSpnego, sizeof(kOidSpnego));
        (void)gss_body.append(neg_init.data(), neg_init.size());
        der_wrap(0x60u, gss_body.data(), gss_body.size(), out);
    }

    // Build SPNEGO NegTokenResp wrapping NTLMSSP Type 3 (Authenticate)
    void build_ntlm_type3_spnego(const uint8_t challenge[8],
                                 const uint8_t* target_info, size_t target_info_len,
                                 usr::Vec<uint8_t>& out) {
        usr::Vec<uint8_t> lm_resp, nt_resp, dom_u16, user_u16, ws_u16;
        const size_t ulen = usr::cstr_len(username);
        const size_t plen = usr::cstr_len(password);

        if (ulen > 0u) {
            append_utf16le(user_u16, username, ulen);
            append_utf16le(ws_u16, "KRNL", 4u);

            // NT_Hash = MD4(UTF-16LE(password))
            usr::Vec<uint8_t> pass_u16;
            append_utf16le(pass_u16, password, plen);
            uint8_t nt_hash[16]{};
            crypto::Md4().update(pass_u16.data(), pass_u16.size()).final(nt_hash);

            // ResponseKeyNT = HMAC-MD5(NT_Hash, UTF-16LE(UPPER(user) + domain))
            usr::Vec<uint8_t> user_dom_u16;
            append_utf16le(user_dom_u16, username, ulen, /*upper=*/true);
            uint8_t resp_key_nt[16]{};
            crypto::hmac<crypto::Md5>(resp_key_nt, nt_hash, sizeof(nt_hash), user_dom_u16.data(), user_dom_u16.size());

            // Reuse server timestamp from TargetInfo (AvId=7) if present, else synthesize one
            uint64_t ts = kWinEpochDiff + 1700000000ULL * 10000000ULL;
            for (size_t off = 0; off + 4u <= target_info_len; ) {
                const uint16_t av_id = abi::rd_le16(target_info + off);
                const uint16_t av_len = abi::rd_le16(target_info + off + 2u);
                if (av_id == 0u || off + 4u + av_len > target_info_len) break;
                if (av_id == 7u && av_len == 8u) {
                    ts = abi::rd_le64(target_info + off + 4u);
                    break;
                }
                off += 4u + av_len;
            }

            // NTLMv2 client blob (`temp`)
            usr::Vec<uint8_t> chal_and_blob;
            (void)chal_and_blob.append(challenge, 8u);
            const size_t blob_start = chal_and_blob.size();
            uint8_t blob_hdr[28]{};
            blob_hdr[0] = 0x01u; // RespType
            blob_hdr[1] = 0x01u; // HiRespType
            abi::wr_le64(blob_hdr + 8u, ts);
            __builtin_memcpy(blob_hdr + 16u, random.challenge, 8u);
            (void)chal_and_blob.append(blob_hdr, sizeof(blob_hdr));
            if (target_info && target_info_len > 0u) {
                (void)chal_and_blob.append(target_info, target_info_len);
            } else {
                const uint8_t eol[4]{};
                (void)chal_and_blob.append(eol, sizeof(eol));
            }
            const uint8_t pad4[4]{};
            (void)chal_and_blob.append(pad4, sizeof(pad4));

            uint8_t nt_proof[16]{};
            crypto::hmac<crypto::Md5>(nt_proof, resp_key_nt, sizeof(resp_key_nt), chal_and_blob.data(), chal_and_blob.size());
            // NTLMv2 SessionBaseKey = HMAC-MD5(ResponseKeyNT, NTProofStr)
            crypto::hmac<crypto::Md5>(session_base_key, resp_key_nt, sizeof(resp_key_nt), nt_proof, sizeof(nt_proof));
            (void)nt_resp.append(nt_proof, sizeof(nt_proof));
            (void)nt_resp.append(chal_and_blob.data() + blob_start, chal_and_blob.size() - blob_start);
            (void)lm_resp.resize(24u);
        } else {
            __builtin_memset(session_base_key, 0, sizeof(session_base_key));
        }

        // Assemble NTLMSSP Type 3 message (64-byte header + payloads)
        usr::Vec<uint8_t> ntlm3;
        (void)ntlm3.resize(64u);
        __builtin_memcpy(ntlm3.data(), "NTLMSSP\0", 8u);
        abi::wr_le32(ntlm3.data() + 8u, 3u); // Type 3

        auto put_secbuf = [&](size_t field_off, const usr::Vec<uint8_t>& v) {
            const uint32_t off = static_cast<uint32_t>(ntlm3.size());
            const uint16_t len = static_cast<uint16_t>(v.size());
            abi::wr_le16(ntlm3.data() + field_off + 0u, len);
            abi::wr_le16(ntlm3.data() + field_off + 2u, len);
            abi::wr_le32(ntlm3.data() + field_off + 4u, off);
            if (!v.empty()) (void)ntlm3.append(v.data(), v.size());
        };

        put_secbuf(12u, lm_resp);
        put_secbuf(20u, nt_resp);
        put_secbuf(28u, dom_u16);
        put_secbuf(36u, user_u16);
        put_secbuf(44u, ws_u16);
        // EncryptedRandomSessionKey (empty)
        abi::wr_le16(ntlm3.data() + 52u, 0u);
        abi::wr_le16(ntlm3.data() + 54u, 0u);
        abi::wr_le32(ntlm3.data() + 56u, static_cast<uint32_t>(ntlm3.size()));
        abi::wr_le32(ntlm3.data() + 60u, ulen > 0u ? 0x00088205u : 0x00008205u);

        // Wrap in SPNEGO NegTokenResp: A1 [ 30 [ A2 [ 04 [ ntlm3 ] ] ] ]
        usr::Vec<uint8_t> oct_tok, resp_tok, seq;
        der_wrap(0x04u, ntlm3.data(), ntlm3.size(), oct_tok);
        der_wrap(0xA2u, oct_tok.data(), oct_tok.size(), resp_tok);
        der_wrap(0x30u, resp_tok.data(), resp_tok.size(), seq);
        der_wrap(0xA1u, seq.data(), seq.size(), out);
    }

    // 2. SESSION_SETUP (cmd 1)
    bool smb_session_setup(abi::IoRing& ring) {
        usr::Vec<uint8_t> tok1;
        build_ntlm_type1_spnego(tok1);

        usr::Vec<uint8_t> req, resp;
        if (!begin_smb2(req, kCmdSessionSetup, 24u + tok1.size())) return false;
        uint8_t* b = req.data() + 4u + kSmb2HdrLen;
        abi::wr_le16(b + 0u, 25u);          // StructureSize
        b[2] = 0u;                          // Flags
        b[3] = 1u;                          // SecurityMode: SIGNING_ENABLED
        abi::wr_le32(b + 4u, 0u);           // Capabilities
        abi::wr_le32(b + 8u, 0u);           // Channel
        abi::wr_le16(b + 12u, static_cast<uint16_t>(kSmb2HdrLen + 24u));
        abi::wr_le16(b + 14u, static_cast<uint16_t>(tok1.size()));
        abi::wr_le64(b + 16u, 0u);          // PreviousSessionId
        __builtin_memcpy(b + 24u, tok1.data(), tok1.size());

        uint32_t st = 1u;
        if (!transact(ring, req, resp, &st)) { last_err = "sess1_tx"; return false; }
        session_id = abi::rd_le64(resp.data() + 40u);
        const bool require_auth = (username[0] != '\0') || want_sign || want_encrypt;
        if (st == kStatusSuccess && !require_auth) return true;
        if (st != kStatusMoreProcessing || resp.size() < kSmb2HdrLen + 8u) {
            last_err = "sess1_st";
            return false;
        }

        // Locate NTLMSSP Type 2 challenge inside SecurityBuffer
        const uint8_t* rb = resp.data() + kSmb2HdrLen;
        const uint16_t sec_off = abi::rd_le16(rb + 4u);
        const uint16_t sec_len = abi::rd_le16(rb + 6u);
        uint8_t challenge[8]{};
        const uint8_t* tinfo = nullptr;
        size_t tinfo_len = 0;

        if (static_cast<size_t>(sec_off) + sec_len <= resp.size()) {
            const uint8_t* sec = resp.data() + sec_off;
            for (size_t i = 0; i + 48u <= sec_len; ++i) {
                if (__builtin_memcmp(sec + i, "NTLMSSP\0", 8u) == 0 &&
                    abi::rd_le32(sec + i + 8u) == 2u) {
                    __builtin_memcpy(challenge, sec + i + 24u, 8u);
                    const uint16_t til = abi::rd_le16(sec + i + 40u);
                    const uint32_t tio = abi::rd_le32(sec + i + 44u);
                    if (til > 0u && tio <= sec_len - i && til <= sec_len - i - tio) {
                        tinfo = sec + i + tio;
                        tinfo_len = til;
                    }
                    break;
                }
            }
        }

        usr::Vec<uint8_t> tok3;
        build_ntlm_type3_spnego(challenge, tinfo, tinfo_len, tok3);

        usr::Vec<uint8_t> req2, resp2;
        if (!begin_smb2(req2, kCmdSessionSetup, 24u + tok3.size())) return false;
        uint8_t* b2 = req2.data() + 4u + kSmb2HdrLen;
        abi::wr_le16(b2 + 0u, 25u);
        b2[2] = 0u;
        b2[3] = 1u;
        abi::wr_le32(b2 + 4u, 0u);
        abi::wr_le32(b2 + 8u, 0u);
        abi::wr_le16(b2 + 12u, static_cast<uint16_t>(kSmb2HdrLen + 24u));
        abi::wr_le16(b2 + 14u, static_cast<uint16_t>(tok3.size()));
        abi::wr_le64(b2 + 16u, 0u);
        __builtin_memcpy(b2 + 24u, tok3.data(), tok3.size());

        if (!transact(ring, req2, resp2, &st) || st != kStatusSuccess) {
            last_err = "sess2_auth";
            return false;
        }
        session_id = abi::rd_le64(resp2.data() + 40u);

        uint16_t sess_flags = 0u;
        if (resp2.size() >= kSmb2HdrLen + 4u) {
            sess_flags = abi::rd_le16(resp2.data() + kSmb2HdrLen + 2u);
        }
        const bool is_guest = (username[0] == '\0') || ((sess_flags & (kSessFlagIsGuest | kSessFlagIsNull)) != 0u);
        if ((username[0] != '\0' || want_sign || want_encrypt) && is_guest) {
            last_err = "guest_downgrade";
            return false;
        }
        if (want_encrypt && dialect < 0x0300u) {
            last_err = "no_smb3_enc";
            return false;
        }
        if (!is_guest) {
            if (dialect >= 0x0300u) {
                static constexpr uint8_t kLblSign[] = "SMB2AESCMAC";
                static constexpr uint8_t kCtxSign[] = "SmbSign";
                static constexpr uint8_t kLblCcm[]  = "SMB2AESCCM";
                static constexpr uint8_t kCtxEnc[]  = "ServerIn ";
                static constexpr uint8_t kCtxDec[]  = "ServerOut";
                sp800_108_kdf128(session_base_key, kLblSign, sizeof(kLblSign), kCtxSign, sizeof(kCtxSign), signing_key);
                sp800_108_kdf128(session_base_key, kLblCcm,  sizeof(kLblCcm),  kCtxEnc,  sizeof(kCtxEnc),  encrypt_key);
                sp800_108_kdf128(session_base_key, kLblCcm,  sizeof(kLblCcm),  kCtxDec,  sizeof(kCtxDec),  decrypt_key);
            } else {
                __builtin_memcpy(signing_key, session_base_key, 16u);
            }
            keys_derived = true;
            if (want_sign || ((server_sec_mode & kSecModeSigningRequired) != 0u)) {
                sign_active = true;
            }
            if (dialect >= 0x0300u && (want_encrypt || ((sess_flags & kSessFlagEncryptData) != 0u))) {
                encrypt_active = true;
            }
        }
        return true;
    }

    // 3. TREE_CONNECT (cmd 3)
    bool smb_tree_connect(abi::IoRing& ring) {
        char unc[128];
        const size_t ulen = usr::fmt_buf(unc, "\\%s\\%s", server_ip, share_name);
        usr::Vec<uint8_t> path_u16;
        append_utf16le(path_u16, "\\", 1u);
        append_utf16le(path_u16, unc, ulen);

        usr::Vec<uint8_t> req, resp;
        if (!begin_smb2(req, kCmdTreeConnect, 8u + path_u16.size())) return false;
        uint8_t* b = req.data() + 4u + kSmb2HdrLen;
        abi::wr_le16(b + 0u, 9u);          // StructureSize
        abi::wr_le16(b + 2u, 0u);          // Flags/Reserved
        abi::wr_le16(b + 4u, static_cast<uint16_t>(kSmb2HdrLen + 8u));
        abi::wr_le16(b + 6u, static_cast<uint16_t>(path_u16.size()));
        __builtin_memcpy(b + 8u, path_u16.data(), path_u16.size());

        uint32_t st = 1u;
        if (!transact(ring, req, resp, &st) || st != kStatusSuccess) {
            last_err = "tree_conn";
            return false;
        }
        tree_id = abi::rd_le32(resp.data() + 36u);
        if (resp.size() >= kSmb2HdrLen + 16u) {
            const uint32_t share_flags = abi::rd_le32(resp.data() + kSmb2HdrLen + 4u);
            if ((share_flags & kShareFlagEncryptData) != 0u && dialect >= 0x0300u && keys_derived) {
                encrypt_active = true;
            }
        }
        return true;
    }

    // 4. TREE_DISCONNECT (cmd 4) & LOGOFF (cmd 2)
    void smb_disconnect(abi::IoRing& ring) {
        if (data_fd >= 0 && tree_id != 0u) {
            usr::Vec<uint8_t> req, resp;
            if (begin_smb2(req, kCmdTreeDisconnect, 4u)) {
                abi::wr_le16(req.data() + 4u + kSmb2HdrLen, 4u);
                (void)transact(ring, req, resp, nullptr);
            }
            tree_id = 0u;
        }
        if (data_fd >= 0 && session_id != 0u) {
            usr::Vec<uint8_t> req, resp;
            if (begin_smb2(req, kCmdLogoff, 4u)) {
                abi::wr_le16(req.data() + 4u + kSmb2HdrLen, 4u);
                (void)transact(ring, req, resp, nullptr);
            }
            session_id = 0u;
        }
        close_tcp(ring);
    }

    bool mount(abi::IoRing& ring, const char* ip, const char* port, const char* share,
               const char* user, const char* pass, bool sign = false, bool encrypt = false) {
        smb_disconnect(ring);
        copy_cstr(server_ip, sizeof(server_ip), ip);
        copy_cstr(server_port, sizeof(server_port), port);
        while (*share == '/') ++share;
        copy_cstr(share_name, sizeof(share_name), share);
        copy_cstr(username, sizeof(username), user ? user : "");
        copy_cstr(password, sizeof(password), pass ? pass : "");
        want_sign = sign;
        want_encrypt = encrypt;

        last_err = "none";
        last_status = 0u;
        if (!connect_tcp(ring, server_ip, server_port)) return false;
        if (!smb_negotiate(ring) || !smb_session_setup(ring) || !smb_tree_connect(ring)) {
            close_tcp(ring);
            return false;
        }
        mounted = true;
        return true;
    }

    // 5. CREATE (cmd 5)
    bool smb_create(abi::IoRing& ring, const char* path, size_t plen,
                    uint32_t desired_access, uint32_t file_attrs,
                    uint32_t create_disp, uint32_t create_opts,
                    SmbFileId* out_fid, uint64_t* out_size,
                    uint32_t* out_attrs, uint64_t* out_mtime) {
        if (!mounted) return false;
        while (plen > 0u && path[0] == '/') { ++path; --plen; }
        while (plen > 0u && path[plen - 1u] == '/') --plen;
        if (plen == 1u && path[0] == '.') plen = 0u;

        usr::Vec<uint8_t> name_u16;
        if (!append_utf16le(name_u16, path, plen, /*upper=*/false, /*slash_to_bs=*/true)) return false;
        const size_t buf_bytes = name_u16.empty() ? 1u : name_u16.size();

        usr::Vec<uint8_t> req, resp;
        if (!begin_smb2(req, kCmdCreate, 56u + buf_bytes)) return false;
        uint8_t* b = req.data() + 4u + kSmb2HdrLen;
        abi::wr_le16(b + 0u, 57u);          // StructureSize
        b[2] = 0u;                          // SecurityFlags
        b[3] = 0u;                          // RequestedOplockLevel = NONE
        abi::wr_le32(b + 4u, 2u);           // ImpersonationLevel = Impersonation
        abi::wr_le64(b + 8u, 0u);           // SmbCreateFlags
        abi::wr_le64(b + 16u, 0u);          // Reserved
        abi::wr_le32(b + 24u, desired_access);
        abi::wr_le32(b + 28u, file_attrs);
        abi::wr_le32(b + 32u, kShareAll);
        abi::wr_le32(b + 36u, create_disp);
        abi::wr_le32(b + 40u, create_opts);
        abi::wr_le16(b + 44u, static_cast<uint16_t>(kSmb2HdrLen + 56u));
        abi::wr_le16(b + 46u, static_cast<uint16_t>(name_u16.size()));
        abi::wr_le32(b + 48u, 0u);          // CreateContextsOffset
        abi::wr_le32(b + 52u, 0u);          // CreateContextsLength
        if (!name_u16.empty()) __builtin_memcpy(b + 56u, name_u16.data(), name_u16.size());

        uint32_t st = 1u;
        if (!transact(ring, req, resp, &st) || st != kStatusSuccess || resp.size() < kSmb2HdrLen + 80u) {
            return false;
        }
        const uint8_t* rb = resp.data() + kSmb2HdrLen;
        if (out_mtime) *out_mtime = abi::rd_le64(rb + 24u); // LastWriteTime
        if (out_size)  *out_size  = abi::rd_le64(rb + 48u); // EndofFile
        if (out_attrs) *out_attrs = abi::rd_le32(rb + 56u); // FileAttributes
        if (out_fid)   __builtin_memcpy(out_fid->raw, rb + 64u, 16u);
        return true;
    }

    // 6. CLOSE (cmd 6)
    bool smb_close(abi::IoRing& ring, const SmbFileId& fid) {
        if (!mounted) return false;
        usr::Vec<uint8_t> req, resp;
        if (!begin_smb2(req, kCmdClose, 24u)) return false;
        uint8_t* b = req.data() + 4u + kSmb2HdrLen;
        abi::wr_le16(b + 0u, 24u);
        abi::wr_le16(b + 2u, 0u);
        abi::wr_le32(b + 4u, 0u);
        __builtin_memcpy(b + 8u, fid.raw, 16u);
        uint32_t st = 1u;
        return transact(ring, req, resp, &st) && st == kStatusSuccess;
    }

    // 7. READ (cmd 8)
    int32_t smb_read(abi::IoRing& ring, const SmbFileId& fid, uint64_t offset, uint32_t count, char* dst) {
        if (!mounted) return abi::kErrInval;
        if (count == 0u) return 0;
        if (count > max_read) count = max_read;
        const uint16_t charge = static_cast<uint16_t>((count + 65535u) / 65536u);

        usr::Vec<uint8_t> req, resp;
        if (!begin_smb2(req, kCmdRead, 49u, charge)) return abi::kErrNoMem;
        uint8_t* b = req.data() + 4u + kSmb2HdrLen;
        abi::wr_le16(b + 0u, 49u);          // StructureSize
        b[2] = 0x50u;                       // Padding
        b[3] = 0u;                          // Flags
        abi::wr_le32(b + 4u, count);        // Length
        abi::wr_le64(b + 8u, offset);       // Offset
        __builtin_memcpy(b + 16u, fid.raw, 16u);
        abi::wr_le32(b + 32u, 0u);          // MinimumCount
        abi::wr_le32(b + 36u, 0u);          // Channel
        abi::wr_le32(b + 40u, 0u);          // RemainingBytes
        abi::wr_le16(b + 44u, 0u);          // ReadChannelInfoOffset
        abi::wr_le16(b + 46u, 0u);          // ReadChannelInfoLength
        b[48] = 0u;

        uint32_t st = 1u;
        if (!transact(ring, req, resp, &st)) return abi::kErrIo;
        if (st == kStatusEndOfFile) return 0;
        if (st != kStatusSuccess || resp.size() < kSmb2HdrLen + 16u) return abi::kErrIo;

        const uint8_t* rb = resp.data() + kSmb2HdrLen;
        const uint8_t data_off = rb[2];
        const uint32_t data_len = abi::rd_le32(rb + 4u);
        if (data_off > resp.size() || data_len > resp.size() - data_off) return abi::kErrIo;
        const uint32_t copy_len = (data_len < count) ? data_len : count;
        if (copy_len > 0u) __builtin_memcpy(dst, resp.data() + data_off, copy_len);
        return static_cast<int32_t>(copy_len);
    }

    // 8. WRITE (cmd 9)
    int32_t smb_write(abi::IoRing& ring, const SmbFileId& fid, uint64_t offset, const char* src, uint32_t count) {
        if (!mounted) return abi::kErrInval;
        if (count == 0u) return 0;
        if (count > max_write) count = max_write;
        const uint16_t charge = static_cast<uint16_t>((count + 65535u) / 65536u);

        usr::Vec<uint8_t> req, resp;
        if (!begin_smb2(req, kCmdWrite, 48u + count, charge)) return abi::kErrNoMem;
        uint8_t* b = req.data() + 4u + kSmb2HdrLen;
        abi::wr_le16(b + 0u, 49u);          // StructureSize
        abi::wr_le16(b + 2u, static_cast<uint16_t>(kSmb2HdrLen + 48u)); // DataOffset
        abi::wr_le32(b + 4u, count);        // Length
        abi::wr_le64(b + 8u, offset);       // Offset
        __builtin_memcpy(b + 16u, fid.raw, 16u);
        abi::wr_le32(b + 32u, 0u);          // Channel
        abi::wr_le32(b + 36u, 0u);          // RemainingBytes
        abi::wr_le16(b + 40u, 0u);          // WriteChannelInfoOffset
        abi::wr_le16(b + 42u, 0u);          // WriteChannelInfoLength
        abi::wr_le32(b + 44u, 0u);          // Flags
        __builtin_memcpy(b + 48u, src, count);

        uint32_t st = 1u;
        if (!transact(ring, req, resp, &st) || st != kStatusSuccess || resp.size() < kSmb2HdrLen + 8u) {
            return abi::kErrIo;
        }
        const uint32_t wrote = abi::rd_le32(resp.data() + kSmb2HdrLen + 4u);
        return static_cast<int32_t>(wrote);
    }

    // 9. QUERY_DIRECTORY (cmd 14): FileDirectoryInformation (0x01)
    bool smb_query_dir(abi::IoRing& ring, const SmbFileId& fid, usr::DirText& out) {
        if (!mounted) return false;
        const uint32_t out_len = (max_transact < 16384u) ? max_transact : 16384u;

        for (uint32_t page = 0; page < 4096u; ++page) {
            const bool first = (page == 0u);
            usr::Vec<uint8_t> req, resp;
            if (!begin_smb2(req, kCmdQueryDirectory, 34u)) return false;
            uint8_t* b = req.data() + 4u + kSmb2HdrLen;
            abi::wr_le16(b + 0u, 33u);      // StructureSize
            b[2] = 0x01u;                   // FileInformationClass = FileDirectoryInformation
            b[3] = first ? 0x01u : 0x00u; // SMB2_RESTART_SCANS on first call
            abi::wr_le32(b + 4u, 0u);       // FileIndex
            __builtin_memcpy(b + 8u, fid.raw, 16u);
            abi::wr_le16(b + 24u, static_cast<uint16_t>(kSmb2HdrLen + 32u));
            abi::wr_le16(b + 26u, 2u);      // FileNameLength = 2 ("*" in UTF-16LE)
            abi::wr_le32(b + 28u, out_len); // OutputBufferLength
            b[32] = '*';
            b[33] = 0u;

            uint32_t st = 1u;
            if (!transact(ring, req, resp, &st)) return false;
            if (st == kStatusNoMoreFiles) return true;
            if (st != kStatusSuccess || resp.size() < kSmb2HdrLen + 8u) return false;

            const uint8_t* rb = resp.data() + kSmb2HdrLen;
            const uint16_t buf_off = abi::rd_le16(rb + 2u);
            const uint32_t buf_len = abi::rd_le32(rb + 4u);
            if (buf_len == 0u || buf_off > resp.size() || buf_len > resp.size() - buf_off) return false;

            const uint8_t* base = resp.data() + buf_off;
            size_t off = 0;
            uint32_t iters = 0;
            while (off <= buf_len && buf_len - off >= 64u) {
                if (++iters > 65536u) return false;
                const uint32_t next_off = abi::rd_le32(base + off);
                const uint32_t attrs = abi::rd_le32(base + off + 56u);
                const uint32_t name_bytes = abi::rd_le32(base + off + 60u);
                if (name_bytes > buf_len - off - 64u) return false;

                usr::Vec<char> name;
                decode_utf16le_to_utf8(base + off + 64u, name_bytes, name);
                const bool is_dot = (name.size() == 1u && name[0] == '.') ||
                                    (name.size() == 2u && name[0] == '.' && name[1] == '.');
                if (!name.empty() && !is_dot) out.add(name.data(), name.size(), (attrs & kAttrDirectory) != 0u);
                if (next_off == 0u) break;
                if (next_off > buf_len - off) return false;
                off += next_off;
            }
        }
        return false;
    }

    bool smb_stat_path(abi::IoRing& ring, const char* path, size_t plen,
                       bool* out_is_dir, uint64_t* out_size, uint64_t* out_mtime) {
        SmbFileId fid{};
        uint32_t attrs = 0u;
        if (!smb_create(ring, path, plen, kAccessReadAttr, 0u, kDispOpen, 0u,
                        &fid, out_size, &attrs, out_mtime)) {
            return false;
        }
        if (out_is_dir) *out_is_dir = (attrs & kAttrDirectory) != 0u;
        (void)smb_close(ring, fid);
        return true;
    }

    // Why an operation on a path failed
    int32_t path_error() const {
        switch (last_status) {
        case kStatusObjectNameColl: return abi::kErrExists;
        case kStatusAccessDenied: return abi::kErrPerm;
        case kStatusInvalidParameter: return abi::kErrInval;
        case kStatusSharingViolation: return abi::kErrBusy;
        case kStatusDirNotEmpty: return abi::kErrNotEmpty;
        case kStatusNotADirectory: return abi::kErrNotDir;
        default: return abi::kErrNoEnt;
        }
    }

    bool smb_mkdir(abi::IoRing& ring, const char* path, size_t plen) {
        SmbFileId fid{};
        if (!smb_create(ring, path, plen, kAccessReadWrite, kAttrDirectory,
                        kDispCreate, kOptDirectory, &fid, nullptr, nullptr, nullptr)) {
            return false;
        }
        (void)smb_close(ring, fid);
        return true;
    }

    // 10. SET_INFO (cmd 17)
    bool smb_set_info(abi::IoRing& ring, const SmbFileId& fid, uint8_t info_type,
                      uint8_t info_class, const uint8_t* data, size_t len) {
        if (!mounted) return false;
        usr::Vec<uint8_t> req, resp;
        if (!begin_smb2(req, kCmdSetInfo, 32u + len)) return false;
        uint8_t* b = req.data() + 4u + kSmb2HdrLen;
        abi::wr_le16(b + 0u, 33u);          // StructureSize
        b[2] = info_type;                   // InfoType
        b[3] = info_class;                  // FileInfoClass
        abi::wr_le32(b + 4u, static_cast<uint32_t>(len)); // BufferLength
        abi::wr_le16(b + 8u, static_cast<uint16_t>(kSmb2HdrLen + 32u)); // BufferOffset
        abi::wr_le16(b + 10u, 0u);          // Reserved
        abi::wr_le32(b + 12u, 0u);          // AdditionalInformation
        __builtin_memcpy(b + 16u, fid.raw, 16u);
        if (len > 0u) __builtin_memcpy(b + 32u, data, len);

        uint32_t st = 1u;
        return transact(ring, req, resp, &st) && st == kStatusSuccess;
    }

    bool smb_ftruncate(abi::IoRing& ring, const SmbFileId& fid, uint64_t new_size) {
        uint8_t eof[8];
        abi::wr_le64(eof, new_size);
        return smb_set_info(ring, fid, kInfoTypeFile, kFileEndOfFileInfo, eof, sizeof(eof));
    }

    bool smb_rename(abi::IoRing& ring, const char* src, size_t slen, const char* dst, size_t dlen) {
        while (dlen > 0u && dst[0] == '/') { ++dst; --dlen; }
        while (dlen > 0u && dst[dlen - 1u] == '/') --dlen;
        if (dlen == 0u) return false;

        SmbFileId fid{};
        if (!smb_create(ring, src, slen, kAccessDelete | kAccessReadAttr, 0u,
                        kDispOpen, 0u, &fid, nullptr, nullptr, nullptr)) {
            return false;
        }

        usr::Vec<uint8_t> dst_u16;
        if (!append_utf16le(dst_u16, dst, dlen, /*upper=*/false, /*slash_to_bs=*/true)) {
            smb_close(ring, fid);
            return false;
        }

        // FILE_RENAME_INFORMATION_TYPE_2 (SMB2/SMB3): 20-byte header + UTF-16LE FileName
        usr::Vec<uint8_t> info;
        if (!info.resize(20u + dst_u16.size())) {
            (void)smb_close(ring, fid);
            return false;
        }
        info[0] = 1u; // ReplaceIfExists = TRUE
        abi::wr_le64(info.data() + 8u, 0u); // RootDirectory = 0
        abi::wr_le32(info.data() + 16u, static_cast<uint32_t>(dst_u16.size()));
        __builtin_memcpy(info.data() + 20u, dst_u16.data(), dst_u16.size());

        const bool ok = smb_set_info(ring, fid, kInfoTypeFile, kFileRenameInfo, info.data(), info.size());
        const uint32_t status = last_status;
        (void)smb_close(ring, fid);
        if (!ok) last_status = status;
        return ok;
    }

    bool smb_unlink(abi::IoRing& ring, const char* path, size_t plen, bool dir_only) {
        SmbFileId fid{};
        if (!smb_create(ring, path, plen, kAccessDelete, 0u,
                        kDispOpen, kOptDeleteOnClose | (dir_only ? kOptDirectory : 0u), &fid, nullptr, nullptr, nullptr)) {
            return false;
        }
        return smb_close(ring, fid);
    }
};

// ---------------------------------------------------------------------------
// Mount specification parsing & open handle table
// ---------------------------------------------------------------------------

struct OpenFid {
    bool      used = false;
    bool      is_dir = false;
    SmbFileId file_id{};
    uint64_t  size = 0;
    uint64_t  mtime = 0;
};

struct MountSpec {
    bool has_smb = false;
    bool sign = false;
    bool encrypt = false;
    char ip[32]{};
    char port[12]{};
    char share[64]{};
    char user[64]{};
    char pass[64]{};
    char at[64]{};
};

// Parse "<IPv4>:/<share>" or "<IPv4>:<port>:/<share>"
bool parse_smb_target(const char* s, size_t len, MountSpec& out) {
    size_t c1 = len;
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == ':') { c1 = i; break; }
    }
    if (c1 == 0u || c1 >= len) return false;
    copy_str(out.ip, sizeof(out.ip), s, c1);

    size_t share_pos = c1 + 1u;
    if (share_pos < len && s[share_pos] == '/') {
        copy_cstr(out.port, sizeof(out.port), "445");
    } else {
        size_t c2 = len;
        for (size_t i = share_pos; i < len; ++i) {
            if (s[i] == ':') { c2 = i; break; }
        }
        if (c2 == share_pos || c2 + 1u >= len || s[c2 + 1u] != '/') return false;
        copy_str(out.port, sizeof(out.port), s + share_pos, c2 - share_pos);
        share_pos = c2 + 1u;
    }

    while (share_pos < len && s[share_pos] == '/') ++share_pos;
    if (share_pos >= len) return false;
    copy_str(out.share, sizeof(out.share), s + share_pos, len - share_pos);
    out.has_smb = true;
    return true;
}

bool parse_mount_line(const char* s, size_t len, MountSpec& out) {
    out = MountSpec{};
    copy_cstr(out.port, sizeof(out.port), "445");
    size_t p = 0;
    while (p < len) {
        while (p < len && (s[p] == ' ' || s[p] == '\t' || s[p] == '\n' || s[p] == '\r')) ++p;
        if (p >= len) break;
        const size_t start = p;
        while (p < len && s[p] != ' ' && s[p] != '\t' && s[p] != '\n' && s[p] != '\r') ++p;
        const char* tok = s + start;
        const size_t tlen = p - start;

        if (starts_with(tok, tlen, "smb=")) {
            if (!parse_smb_target(tok + 4u, tlen - 4u, out)) return false;
        } else if (starts_with(tok, tlen, "dev=")) {
            if (!parse_smb_target(tok + 4u, tlen - 4u, out)) return false;
        } else if (starts_with(tok, tlen, "user=")) {
            copy_str(out.user, sizeof(out.user), tok + 5u, tlen - 5u);
        } else if (starts_with(tok, tlen, "pass=")) {
            copy_str(out.pass, sizeof(out.pass), tok + 5u, tlen - 5u);
        } else if (starts_with(tok, tlen, "at=")) {
            copy_str(out.at, sizeof(out.at), tok + 3u, tlen - 3u);
        } else if (starts_with(tok, tlen, "sign=")) {
            out.sign = (tlen > 5u && tok[5] == '1');
        } else if (starts_with(tok, tlen, "encrypt=")) {
            out.encrypt = (tlen > 8u && tok[8] == '1');
        }
    }
    return out.has_smb;
}

usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;
SmbClient g_smb;

uint32_t alloc_fid() {
    const int32_t i = g_fids.free_slot();
    if (i < 0) return 0;
    g_fids[i] = OpenFid{};
    g_fids[i].used = true;
    return static_cast<uint32_t>(i) + 1u;
}

void close_all_fids(abi::IoRing& ring) {
    for (size_t i = 0; i < g_fids.size(); ++i) {
        if (g_fids[i].used) {
            (void)g_smb.smb_close(ring, g_fids[i].file_id);
            g_fids[i].used = false;
        }
    }
    g_fids.close_all();
}

void fill_stat_reply(abi::IoRing& ring, const abi::IpcMsg& msg, abi::Sqe& reply, int32_t& reply_status,
                     bool is_dir, uint64_t fsize, uint64_t mtime_ft) {
    const uint32_t kind = is_dir ? 2u : 1u;
    const uint32_t sz32 = is_dir ? 0u : static_cast<uint32_t>(fsize);
    reply.aux[0] = abi::kReplyStat;
    reply.aux[1] = sz32 >> 28;
    reply.aux[2] = abi::kStatModeValid | (is_dir ? 0755u : 0644u);

    if (mtime_ft > kWinEpochDiff) {
        const uint64_t t = mtime_ft - kWinEpochDiff;
        reply.aux[1] |= abi::kReplyStatMtime;
        reply.offset = t / 10000000ULL;
        reply.len = static_cast<uint32_t>((t % 10000000ULL) * 100ULL);
    }

    abi::StatInfo st{};
    st.kind = kind;
    st.size = sz32;
    st.blocks = (sz32 + 511u) / 512u;
    if (msg.shm_id != 0 && (msg.reserved & abi::kIpcFlagPathShm) == 0) {
        char* dst = map_client_shm(ring, msg.shm_id, msg.shm_offset, sizeof(st));
        if (dst) __builtin_memcpy(dst + msg.shm_offset, &st, sizeof(st));
    }
    reply_status = static_cast<int32_t>((kind << 28) | (sz32 & 0x0FFFFFFFu));
}

int32_t serve_mount(abi::IoRing& ring, const char* path) {
    copy_cstr(g_smb.mount_path, sizeof(g_smb.mount_path), path);
    abi::Sqe sq = usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(g_smb.mount_path),
        static_cast<uint32_t>(usr::cstr_len(g_smb.mount_path)),
        abi::kServePrefix | abi::kServeBatch | abi::kServeFiles, 261);
    usr::set_serve_fstype(sq, "smb3");
    return usr::ring_call(ring, sq);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    static constexpr char kCtlPath[] = "/dev/smb";
    const int32_t ep_ctl = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kCtlPath), sizeof(kCtlPath) - 1u, 0, 260));

    MountSpec boot_spec{};
    usr::Vec<char> proc_args;
    const bool has_boot_mount = usr::read_all(ring, "/proc/args", proc_args) &&
                                parse_mount_line(proc_args.data(), proc_args.size(), boot_spec);

    const char* init_mnt = (boot_spec.at[0] != '\0') ? boot_spec.at : "/smb";
    int32_t ep_mnt = serve_mount(ring, init_mnt);

    if (has_boot_mount) {
        for (uint32_t i = 0; i < 120u; ++i) {
            usr::Vec<char> dhcp;
            if (usr::read_all(ring, "/dev/net/dhcp", dhcp) &&
                starts_with(dhcp.data(), dhcp.size(), "dhcp=OK")) break;
            usr::sleep_ms(ring, 100u);
        }
        const bool ok = g_smb.mount(ring, boot_spec.ip, boot_spec.port, boot_spec.share,
                                    boot_spec.user, boot_spec.pass, boot_spec.sign, boot_spec.encrypt);
        usr::KlogLine(ring).s(ok ? "[smb-srv] mounted //" : "[smb-srv] mount failed: //")
            .s(boot_spec.ip).s("/").s(boot_spec.share).s(" at ").s(g_smb.mount_path);
    }

    abi::IpcMsg msg{};
    for (;;) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
            reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 262));
        if (r <= 0) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 264));
            continue;
        }

        const int32_t ep = static_cast<int32_t>(msg.reserved & 0xFFFFu);
        const uint32_t op = msg.op;
        int32_t reply_status = abi::kErrOk;
        auto reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, 0, 263);

        const bool linked = (msg.reserved & abi::kIpcFlagLink) != 0;
        const bool last_fid = (msg.reserved & abi::kIpcFlagLastFid) != 0;
        usr::ClientChain* chain = nullptr;
        if (linked || last_fid) {
            chain = g_chains.get(msg.client_id);
            if (!chain) { reply_status = abi::kErrNoMem; goto send_reply; }
            if (last_fid) msg.fid = chain->fid;
            if (chain->err < 0 && op != static_cast<uint32_t>(abi::OpCode::kClose)) {
                reply_status = chain->err;
                goto send_reply;
            }
        }

        if (ep == ep_ctl) {
            if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
                char* dst = (msg.shm_id != 0) ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                if (!dst) {
                    reply_status = abi::kErrInval;
                } else {
                    char out[512];
                    size_t p = usr::fmt_buf(out, "mounted=%u", g_smb.mounted ? 1u : 0u);
                    if (g_smb.mounted) {
                        p = usr::fmt_append(out, p, " server=%s:%s share=%s dialect=0x%04x user=%s",
                                            g_smb.server_ip, g_smb.server_port, g_smb.share_name,
                                            static_cast<unsigned>(g_smb.dialect),
                                            g_smb.username[0] ? g_smb.username : "guest");
                    }
                    p = usr::fmt_append(out, p, " signed=%u encrypted=%u at=%s ops=%u err=%s ntstatus=0x%08x\n",
                                        g_smb.sign_active ? 1u : 0u, g_smb.encrypt_active ? 1u : 0u,
                                        g_smb.mount_path, g_smb.ops_count, g_smb.last_err, g_smb.last_status);
                    size_t start = 0;
                    const size_t n = usr::read_window(p, msg.file_offset, msg.len, &start);
                    for (size_t i = 0; i < n; ++i) dst[msg.shm_offset + i] = out[start + i];
                    if (n < msg.len) dst[msg.shm_offset + n] = '\0';
                    reply_status = static_cast<int32_t>(n);
                }
            } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
                if (!abi::client_root(msg)) {
                    reply_status = abi::kErrPerm;
                    goto send_reply;
                }
                const char* src = msg.data;
                size_t wlen = msg.len;
                if (msg.shm_id != 0) {
                    const char* cbuf = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
                    if (!cbuf) { reply_status = abi::kErrInval; goto send_reply; }
                    src = cbuf + msg.shm_offset;
                } else if (wlen > sizeof(msg.data)) {
                    wlen = sizeof(msg.data);
                }

                if (starts_with(src, wlen, "umount") || starts_with(src, wlen, "disconnect")) {
                    close_all_fids(ring);
                    g_smb.smb_disconnect(ring);
                    reply_status = static_cast<int32_t>(wlen);
                } else {
                    MountSpec spec{};
                    if (parse_mount_line(src, wlen, spec)) {
                        close_all_fids(ring);
                        if (spec.at[0] != '\0' && !cstr_eq(spec.at, g_smb.mount_path)) {
                            if (ep_mnt >= 0) {
                                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnserve,
                                                                   static_cast<uint32_t>(ep_mnt), 0, 0, 0, 265));
                            }
                            ep_mnt = serve_mount(ring, spec.at);
                        }
                        if (g_smb.mount(ring, spec.ip, spec.port, spec.share, spec.user, spec.pass,
                                        spec.sign, spec.encrypt)) {
                            reply_status = static_cast<int32_t>(wlen);
                        } else {
                            reply_status = abi::kErrIo;
                        }
                    } else {
                        reply_status = abi::kErrInval;
                    }
                }
            } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
                reply_status = abi::kErrInval;
            }
            goto send_reply;
        }

        if (ep != ep_mnt || !g_smb.mounted) {
            if (ep == ep_mnt && op == static_cast<uint32_t>(abi::OpCode::kClose) && g_fids.open(msg.fid)) {
                g_fids.close(msg.fid);
                reply_status = abi::kErrOk;
            } else {
                reply_status = abi::kErrNoEnt;
            }
            goto send_reply;
        }

        if (!usr::may_request(ring, msg)) {
            reply_status = abi::kErrPerm;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            usr::IpcPathView pv(ring, msg);
            if (!pv.ok()) { reply_status = abi::kErrInval; goto send_reply; }
            const uint32_t fid = alloc_fid();
            if (fid == 0u) { reply_status = abi::kErrNoMem; goto send_reply; }
            OpenFid& f = g_fids[fid - 1u];

            const uint32_t oflags = static_cast<uint32_t>(msg.file_offset);
            const bool want_write = (oflags & (abi::kOpenWrite | abi::kOpenCreate | abi::kOpenTrunc | abi::kOpenAppend)) != 0u;
            const uint32_t access = want_write ? kAccessReadWrite : kAccessRead;
            uint32_t disp = kDispOpen;
            uint32_t opts = 0u;
            uint32_t fattrs = 0u;
            if (abi::must_create(oflags)) {
                disp = kDispCreate;
                opts = kOptNonDirectory;
                fattrs = kAttrNormal;
            } else if ((oflags & (abi::kOpenCreate | abi::kOpenTrunc)) == (abi::kOpenCreate | abi::kOpenTrunc)) {
                disp = kDispOverwriteIf;
                opts = kOptNonDirectory;
                fattrs = kAttrNormal;
            } else if ((oflags & abi::kOpenCreate) != 0u) {
                disp = kDispOpenIf;
                opts = kOptNonDirectory;
                fattrs = kAttrNormal;
            } else if ((oflags & abi::kOpenTrunc) != 0u) {
                disp = kDispOverwrite;
                opts = kOptNonDirectory;
                fattrs = kAttrNormal;
            }

            uint32_t out_attrs = 0u;
            if (!g_smb.smb_create(ring, pv.data(), pv.len(), access, fattrs, disp, opts,
                                  &f.file_id, &f.size, &out_attrs, &f.mtime)) {
                f.used = false;
                if (g_smb.last_status == kStatusObjectNameColl) reply_status = abi::kErrExists;
                else if (g_smb.last_status == kStatusAccessDenied) reply_status = abi::kErrPerm;
                else reply_status = abi::kErrNoEnt;
            } else {
                f.is_dir = (out_attrs & kAttrDirectory) != 0u;
                reply_status = static_cast<int32_t>(fid);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const uint32_t fid = msg.fid;
            if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                char* dst = (msg.shm_id != 0) ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                if (!dst) {
                    reply_status = abi::kErrInval;
                } else {
                    OpenFid& f = g_fids[fid - 1u];
                    if (f.is_dir) {
                        reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                            return g_smb.smb_query_dir(ring, f.file_id, out) ? abi::kErrOk : abi::kErrIo;
                        });
                    } else {
                        const int32_t n = g_smb.smb_read(ring, f.file_id, msg.file_offset, msg.len,
                                                         dst + msg.shm_offset);
                        if (n >= 0 && static_cast<uint32_t>(n) < msg.len) {
                            dst[msg.shm_offset + static_cast<uint32_t>(n)] = '\0';
                        }
                        reply_status = n;
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            const uint32_t fid = msg.fid;
            if (!g_fids.open(fid) || g_fids[fid - 1u].is_dir) {
                reply_status = abi::kErrBadFd;
            } else {
                const char* src = msg.data;
                size_t wlen = msg.len;
                if (msg.shm_id != 0) {
                    const char* cbuf = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
                    if (!cbuf) { reply_status = abi::kErrInval; goto send_reply; }
                    src = cbuf + msg.shm_offset;
                } else if (wlen > sizeof(msg.data)) {
                    wlen = sizeof(msg.data);
                }
                OpenFid& f = g_fids[fid - 1u];
                const uint64_t at = (msg.reserved & abi::kIpcFlagAppend) ? f.size : msg.file_offset;
                const int32_t w = g_smb.smb_write(ring, f.file_id, at, src, static_cast<uint32_t>(wlen));
                if (w > 0 && at + static_cast<uint32_t>(w) > f.size) f.size = at + static_cast<uint32_t>(w);
                reply_status = w;
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFtruncate)) {
            const uint32_t fid = msg.fid;
            if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else if (OpenFid& f = g_fids[fid - 1u]; f.is_dir) {
                reply_status = abi::kErrInval;
            } else if (!g_smb.smb_ftruncate(ring, f.file_id, msg.file_offset)) {
                reply_status = (g_smb.last_status == kStatusAccessDenied) ? abi::kErrPerm : abi::kErrInval;
            } else {
                f.size = msg.file_offset;
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            const uint32_t fid = msg.fid;
            if (g_fids.open(fid)) {
                (void)g_smb.smb_close(ring, g_fids[fid - 1u].file_id);
                g_fids.close(fid);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            if (msg.fid != 0u) {
                if (!g_fids.open(msg.fid)) {
                    reply_status = abi::kErrBadFd;
                } else {
                    const OpenFid& f = g_fids[msg.fid - 1u];
                    fill_stat_reply(ring, msg, reply, reply_status, f.is_dir, f.size, f.mtime);
                }
            } else {
                usr::IpcPathView pv(ring, msg);
                bool is_dir = false;
                uint64_t fsize = 0, mtime = 0;
                if (!pv.ok() || !g_smb.smb_stat_path(ring, pv.data(), pv.len(), &is_dir, &fsize, &mtime)) {
                    reply_status = abi::kErrNoEnt;
                } else {
                    fill_stat_reply(ring, msg, reply, reply_status, is_dir, fsize, mtime);
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir)) {
            usr::IpcPathView pv(ring, msg);
            if (!pv.ok() || !g_smb.smb_mkdir(ring, pv.data(), pv.len())) {
                reply_status = pv.ok() ? g_smb.path_error() : static_cast<int32_t>(abi::kErrInval);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kUnlink)) {
            usr::IpcPathView pv(ring, msg);
            if (!pv.ok() || !g_smb.smb_unlink(ring, pv.data(), pv.len(), (msg.file_offset & abi::kUnlinkDir) != 0)) {
                reply_status = pv.ok() ? g_smb.path_error() : static_cast<int32_t>(abi::kErrInval);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRename)) {
            usr::IpcRenamePaths rp(ring, msg);
            if (!rp.ok()) {
                reply_status = abi::kErrInval;
            } else if (!g_smb.smb_rename(ring, rp.src(), rp.slen(), rp.dst(), rp.dlen())) {
                reply_status = g_smb.path_error();
            }
        } else {
            reply_status = abi::kErrNotImpl;
        }

    send_reply:
        if (chain) {
            if (chain->err < 0) reply_status = chain->err;
            if (!linked) {
                chain->fid = 0;
                chain->err = 0;
            } else if (reply_status < 0) {
                chain->err = reply_status;
            } else if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
                chain->fid = static_cast<uint32_t>(reply_status);
            }
        }
        reply.op_flags = static_cast<uint32_t>(reply_status);
        usr::ring_call(ring, reply);
    }
}
