// NFSv4.1 network filesystem client server over TCP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/ring_client.h"
#include "common/stat_reply.h"

namespace {

// ---------------------------------------------------------------------------
// SHM mapping for client IPC requests + local SHM for /net/tcp I/O
// ---------------------------------------------------------------------------

inline void nfs_fast_copy(void* dst, const void* src, size_t n) {
    auto* d = reinterpret_cast<uint8_t*>(dst);
    const auto* s = reinterpret_cast<const uint8_t*>(src);
    if (((reinterpret_cast<uintptr_t>(d) | reinterpret_cast<uintptr_t>(s)) & 7u) == 0u) {
        auto* d64 = reinterpret_cast<uint64_t*>(d);
        const auto* s64 = reinterpret_cast<const uint64_t*>(s);
        size_t w = n >> 3;
        while (w >= 4u) {
            d64[0] = s64[0];
            d64[1] = s64[1];
            d64[2] = s64[2];
            d64[3] = s64[3];
            d64 += 4;
            s64 += 4;
            w -= 4u;
        }
        while (w > 0u) {
            *d64++ = *s64++;
            --w;
        }
        d = reinterpret_cast<uint8_t*>(d64);
        s = reinterpret_cast<const uint8_t*>(s64);
        n &= 7u;
    }
    while (n > 0u) {
        *d++ = *s++;
        --n;
    }
}

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t off = 0, uint32_t len = 0) {
    static usr::ClientShmWindow w{0u};
    return w.map(ring, shm_id, off, len);
}

// Keep unread record bytes below the transmit region. A pipelined
// connection can send another request before it consumes the next reply.
constexpr uint32_t kTcpPrefix = 2048u;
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
// XDR (RFC 4506) big-endian encoder / decoder
// ---------------------------------------------------------------------------

struct XdrEnc {
    uint8_t* buf;
    size_t   cap;
    size_t   pos;
    bool     ok;

    XdrEnc(uint8_t* b, size_t c) : buf(b), cap(c), pos(0), ok(true) {}

    void put_u32(uint32_t v) {
        if (!ok || pos + 4 > cap) { ok = false; return; }
        buf[pos++] = static_cast<uint8_t>((v >> 24) & 0xFFu);
        buf[pos++] = static_cast<uint8_t>((v >> 16) & 0xFFu);
        buf[pos++] = static_cast<uint8_t>((v >> 8)  & 0xFFu);
        buf[pos++] = static_cast<uint8_t>(v & 0xFFu);
    }

    void put_u64(uint64_t v) {
        put_u32(static_cast<uint32_t>(v >> 32));
        put_u32(static_cast<uint32_t>(v & 0xFFFFFFFFu));
    }

    void put_fixed(const void* data, size_t len) {
        const size_t pad = (4u - (len & 3u)) & 3u;
        if (!ok || pos + len + pad > cap) { ok = false; return; }
        nfs_fast_copy(buf + pos, data, len);
        pos += len;
        for (size_t i = 0; i < pad; ++i) buf[pos++] = 0;
    }

    void put_opaque(const void* data, size_t len) {
        put_u32(static_cast<uint32_t>(len));
        put_fixed(data, len);
    }

    void put_str(const char* s, size_t len) {
        put_opaque(s, len);
    }

    void put_cstr(const char* s) {
        size_t n = 0;
        while (s[n] != '\0') ++n;
        put_opaque(s, n);
    }
};

struct XdrDec {
    const uint8_t* buf;
    size_t         len;
    size_t         pos;
    bool           ok;

    XdrDec(const uint8_t* b, size_t l) : buf(b), len(l), pos(0), ok(true) {}

    uint32_t get_u32() {
        if (!ok || pos + 4 > len) { ok = false; return 0; }
        const uint32_t v = (static_cast<uint32_t>(buf[pos]) << 24) |
                           (static_cast<uint32_t>(buf[pos + 1]) << 16) |
                           (static_cast<uint32_t>(buf[pos + 2]) << 8) |
                           static_cast<uint32_t>(buf[pos + 3]);
        pos += 4;
        return v;
    }

    uint64_t get_u64() {
        const uint64_t hi = get_u32();
        const uint64_t lo = get_u32();
        return (hi << 32) | lo;
    }

    void skip(size_t n) {
        const size_t pad = (4u - (n & 3u)) & 3u;
        if (!ok || n > len || pos > len - n || pad > len - pos - n) { ok = false; return; }
        pos += n + pad;
    }

    void get_fixed(void* out, size_t n) {
        const size_t pad = (4u - (n & 3u)) & 3u;
        if (!ok || n > len || pos > len - n || pad > len - pos - n) { ok = false; return; }
        auto* d = reinterpret_cast<uint8_t*>(out);
        for (size_t i = 0; i < n; ++i) d[i] = buf[pos + i];
        pos += n + pad;
    }

    uint32_t get_opaque(void* out, size_t cap) {
        const uint32_t n = get_u32();
        if (!ok) return 0;
        const size_t pad = (4u - (n & 3u)) & 3u;
        if (n > len || pos > len - n || pad > len - pos - n) { ok = false; return 0; }
        if (out != nullptr) {
            const size_t cp = (n < cap) ? n : cap;
            nfs_fast_copy(out, buf + pos, cp);
        }
        pos += n + pad;
        return n;
    }
};

// ---------------------------------------------------------------------------
// NFSv4.1 (RFC 8881) & ONC-RPC v2 (RFC 5531) constants
// ---------------------------------------------------------------------------

constexpr uint32_t kRpcProgNfs    = 100003u;
constexpr uint32_t kRpcVersNfs4   = 4u;
constexpr uint32_t kRpcProcComp   = 1u;

constexpr uint32_t kNfs4Ok        = 0u;
constexpr uint32_t kNfs4ErrPerm   = 1u;
constexpr uint32_t kNfs4ErrAccess = 13u;
constexpr uint32_t kNfs4ErrExist  = 17u;
constexpr uint32_t kNfs4ErrNotDir = 20u;
constexpr uint32_t kNfs4ErrInval  = 22u;
constexpr uint32_t kNfs4ErrRoFs   = 30u;
constexpr uint32_t kNfs4ErrNotEmpty = 66u;
constexpr uint32_t kNfs4ErrDelay  = 10008u;
constexpr uint32_t kNfs4ErrGrace  = 10013u;
constexpr uint32_t kNfs4ErrOldStateId = 10024u;

constexpr uint32_t kOpClose           = 4u;
constexpr uint32_t kOpCommit          = 5u;
constexpr uint32_t kOpCreate          = 6u;
constexpr uint32_t kOpGetAttr         = 9u;
constexpr uint32_t kOpGetFh           = 10u;
constexpr uint32_t kOpLookup          = 15u;
constexpr uint32_t kOpOpen            = 18u;
constexpr uint32_t kOpPutFh           = 22u;
constexpr uint32_t kOpPutRootFh       = 24u;
constexpr uint32_t kOpRead            = 25u;
constexpr uint32_t kOpReadDir         = 26u;
constexpr uint32_t kOpRemove          = 28u;
constexpr uint32_t kOpRename          = 29u;
constexpr uint32_t kOpSaveFh          = 32u;
constexpr uint32_t kOpSetAttr         = 34u;
constexpr uint32_t kOpWrite           = 38u;
constexpr uint32_t kOpExchangeId      = 42u;
constexpr uint32_t kOpCreateSession   = 43u;
constexpr uint32_t kOpSequence        = 53u;
constexpr uint32_t kOpReclaimComplete = 58u;

constexpr uint32_t kNf4Reg            = 1u;
constexpr uint32_t kNf4Dir            = 2u;
constexpr uint32_t kFattrTypeBit      = 1u << 1; // FATTR4_TYPE (1)
constexpr uint32_t kFattrSizeBit      = 1u << 4; // FATTR4_SIZE (4)
constexpr uint32_t kFattrRdattrErrorBit = 1u << 11; // FATTR4_RDATTR_ERROR (11): no failure of the whole READDIR
constexpr uint32_t kFattrMtimeBit     = 1u << 21; // FATTR4_TIME_MODIFY (53)
constexpr uint32_t kFattrModeBit      = 1u << 1; // word1 bit 1 = FATTR4_MODE (33)

constexpr uint32_t kOpenAccessRead    = 1u;
constexpr uint32_t kOpenAccessWrite   = 2u;
constexpr uint32_t kOpenAccessBoth    = 3u;

constexpr size_t kMaxFhLen    = 128;
constexpr size_t kRpcHdrSlack = 4096u;
constexpr size_t kRpcIoSlack = 512u; // RPC + SEQUENCE + PUTFH + READ/WRITE arguments around the payload

struct NfsFh {
    uint8_t data[kMaxFhLen]{};
    uint32_t len = 0;
};

struct NfsStateId {
    uint32_t seqid = 0;
    uint8_t  other[12]{};
};

// ---------------------------------------------------------------------------
// String / path utilities
// ---------------------------------------------------------------------------

bool starts_with(const char* s, size_t len, const char* pre) {
    size_t i = 0;
    while (pre[i] != '\0') {
        if (i >= len || s[i] != pre[i]) return false;
        ++i;
    }
    return true;
}

bool split_parent(const char* path, size_t len,
                  const char** par, size_t* plen,
                  const char** leaf, size_t* llen) {
    while (len > 0 && path[0] == '/') { ++path; --len; }
    while (len > 0 && path[len - 1] == '/') --len;
    if (len == 0) return false;
    size_t slash = len;
    for (size_t i = 0; i < len; ++i) {
        if (path[i] == '/') slash = i;
    }
    if (slash == len) {
        *par = ""; *plen = 0;
        *leaf = path; *llen = len;
    } else {
        *par = path; *plen = slash;
        *leaf = path + slash + 1; *llen = len - slash - 1;
    }
    return *llen > 0;
}

// ---------------------------------------------------------------------------
// NFSv4.1 TCP / ONC-RPC Client
// ---------------------------------------------------------------------------

struct NfsClient {
    int32_t  clone_fd = -1;
    int32_t  ctl_fd = -1;
    int32_t  data_fd = -1;
    bool     mounted = false;

    char     server_ip[32]{};
    char     server_port[12]{};
    char     export_path[64]{};

    uint32_t xid = 1;
    uint64_t client_id = 0;
    uint32_t create_seq = 0;
    uint8_t  session_id[16]{};
    uint32_t slot_seq = 1;
    // Slot zero is reserved for demand I/O and recovery. Never retry a
    // speculative READ with an uncertain sequence number.
    struct Ahead {
        uint8_t* data = nullptr;
        uint32_t cap = 0;
        uint64_t offset = 0;
        uint32_t seq = 1, id = 0, fid = 0, len = 0;
        bool pending = false, eof = false;
    } ahead[2];
    uint32_t highest_slot() const {
        uint32_t hi = slots > 0 ? slots - 1u : 0u;
        for (uint32_t i = 0; i < 2; ++i)
            if (ahead[i].pending && i + 1u > hi) hi = i + 1u;
        return hi;
    }
    uint32_t slots = 1, prefetched = 0, merged = 0;
    bool read_eof = false;
    bool     seq_pending = false;
    size_t   seq_off = 0;       // SEQUENCE op offset in the compound being encoded
    size_t   tx_off = 0;        // compounds are encoded at tx_buf + tx_off (behind a request kept for resend)
    bool     recovering = false;
    uint32_t recoveries = 0;
    uint32_t stale_replies = 0;
    uint32_t recov_status = 0; // SEQUENCE status of the last recovery
    uint32_t recov_tries = 0;
    uint32_t delay_tries = 0, delays = 0;
    uint32_t rpc_count = 0;
    uint32_t tx_sleeps = 0, rx_sleeps = 0;
    uint32_t wr_calls = 0, wr_max = 0, wr_inval = 0;
    int32_t wr_last = 0;
    uint32_t wr_sent = 0;
    uint64_t write_verifier = 0; // of the last WRITE: changes when the server restarts
    uint32_t write_committed = 0; // stability level of the last WRITE (2 == FILE_SYNC4)
    uint32_t ra_hits = 0, ra_fills = 0;
    const char* last_err = "none";
    uint32_t last_status = 0;

    // 64 KiB read-ahead buffer for small sequential reads (e.g. 4 KiB ELF/file readers)
    uint8_t* ra_buf = nullptr;
    uint32_t ra_cap = 0;
    uint32_t ra_fid = 0;
    uint64_t ra_off = 0;
    uint32_t ra_len = 0;
    bool     ra_eof = false;

    void ra_invalidate(uint32_t fid = 0) {
        for (auto& a : ahead) if (!fid || a.fid == fid) a.fid = 0;
        if (fid == 0 || ra_fid == fid) ra_fid = 0, ra_len = 0, ra_eof = false;
    }

    bool ensure_ra_buf(abi::IoRing& ring) {
        if (ra_buf != nullptr) return true;
        const uint32_t want = (max_nfs_read >= 65536u) ? 65536u : static_cast<uint32_t>((max_nfs_read + 4095u) & ~4095u);
        if (want < 8192u) return false;
        uint64_t va = 0;
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kMap, 0, 0, want,
                                    abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 206);
        sq.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(ring, sq) != 0 || va == 0) return false;
        ra_buf = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
        ra_cap = want;
        return true;
    }

    NfsFh    root_fh{};

    uint8_t* tx_buf = nullptr;
    uint8_t* rx_buf = nullptr;
    size_t   rpc_buf_cap = 0;
    size_t   max_nfs_read = 16384u;
    size_t   max_nfs_write = 16384u;
    uint32_t srv_max_req = 0, srv_max_resp = 0;

    bool ensure_rpc_bufs(abi::IoRing& ring) {
        if (tx_buf != nullptr && rx_buf != nullptr && rpc_buf_cap > kRpcHdrSlack) return true;
        if (!ensure_tcp_shm(ring)) return false;
        // Dynamically size RPC TX/RX buffers to match available SHM and virtual memory.
        constexpr size_t kRpcCandidates[] = {69632u, 36864u, 20480u, 8192u};
        for (size_t cap : kRpcCandidates) {
            if (cap - kRpcHdrSlack > g_tcp_shm_bytes && cap > 8192u) continue;
            uint64_t tva = 0, rva = 0;
            abi::Sqe tsq = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(cap),
                                         abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 203);
            abi::Sqe rsq = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(cap),
                                         abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 204);
            tsq.aux[0] = reinterpret_cast<uintptr_t>(&tva);
            rsq.aux[0] = reinterpret_cast<uintptr_t>(&rva);
            if (usr::ring_call(ring, tsq) != 0) continue;
            if (usr::ring_call(ring, rsq) != 0) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, static_cast<uintptr_t>(tva),
                                                   static_cast<uint32_t>(cap), 0, 205));
                continue;
            }
            tx_buf = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(tva));
            rx_buf = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(rva));
            rpc_buf_cap = cap;
            max_nfs_read = cap - kRpcHdrSlack;
            max_nfs_write = max_nfs_read;
            return true;
        }
        return false;
    }

    void close_tcp(abi::IoRing& ring, bool keep_mounted = false) {
        ra_invalidate();
        buffered = 0;
        for (auto& a : ahead) {
            if (a.pending) slots = 1;
            a.pending = false;
        }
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
        if (!keep_mounted) mounted = false;
    }

    bool tcp_write_all(abi::IoRing& ring, const uint8_t* data, size_t len) {
        if (data_fd < 0 || !ensure_tcp_shm(ring)) return false;
        size_t off = 0;
        const size_t max_chunk = (g_tcp_shm_bytes > kTcpPrefix) ? (g_tcp_shm_bytes - kTcpPrefix) : 1460u;
        while (off < len) {
            size_t chunk = len - off;
            if (chunk > max_chunk) chunk = max_chunk;
            nfs_fast_copy(g_tcp_shm_buf + kTcpPrefix, data + off, chunk);
            abi::Sqe sqe = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(data_fd),
                                         0, static_cast<uint32_t>(chunk), 0, 213);
            sqe.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply; // the next chunk uses the same buffer
            sqe.offset = kTcpPrefix;
            sqe.aux[0] = g_tcp_shm_id;
            int32_t w = abi::kErrAgain;
            for (int tries = 0; tries < 500 && w == abi::kErrAgain; ++tries) {
                w = usr::ring_call(ring, sqe);
                if (w == abi::kErrAgain && tries != 0) {
                    if (tries < 64) {
                        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 214));
                    } else {
                        ++tx_sleeps;
                        usr::sleep_ms(ring, 1u);
                    }
                }
            }
            if (w <= 0) return false;
            const size_t wrote = (static_cast<size_t>(w) < chunk) ? static_cast<size_t>(w) : chunk;
            off += wrote;
        }
        return true;
    }

    size_t buffered = 0, cursor = 0;

    bool tcp_read_exact(abi::IoRing& ring, uint8_t* dst, size_t len, unsigned probes = 0) {
        if (data_fd < 0 || !ensure_tcp_shm(ring)) return false;
        size_t off = 0;
        int empty_tries = 0;
        while (off < len) {
            const size_t remaining = len - off;
            if (buffered) {
                const size_t take = remaining < buffered ? remaining : buffered;
                nfs_fast_copy(dst + off, g_tcp_shm_buf + cursor, take);
                cursor += take;
                buffered -= take;
                off += take;
                continue;
            }
            // Fetch the record marker and short replies in one net-srv IPC.
            // Larger reads request only the current fragment, so any surplus
            // is always confined to the reserved prefix.
            size_t chunk = remaining < kTcpPrefix ? kTcpPrefix : remaining;
            if (chunk > g_tcp_shm_bytes) chunk = g_tcp_shm_bytes;
            abi::Sqe sqe = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(data_fd),
                                         0, static_cast<uint32_t>(chunk), 0, 215);
            sqe.flags = abi::kSqeFlagShm;
            if (probes) sqe.flags |= abi::kSqeFlagNonBlock;
            sqe.offset = 0;
            sqe.aux[0] = g_tcp_shm_id;
            const int32_t r = usr::ring_call(ring, sqe);
            if (r == abi::kErrWouldBlock && probes) {
                --probes;
                empty_tries = 0;
                continue;
            }
            if (r == abi::kErrAgain) {
                // Reissue the sleeping IPC to collect its reply before polling.
                // A normal net-srv read already waits for TCP data.
                if (++empty_tries <= 4) continue;
                if (empty_tries > 8) { last_status = static_cast<uint32_t>(-r); return false; }
                abi::PollFd fd{data_fd, abi::kPollIn, 0};
                ++rx_sleeps;
                if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kPoll, 0, reinterpret_cast<uintptr_t>(&fd),
                                                       1, 1000, 216)) < 0) return false;
                continue;
            }
            if (r <= 0) { last_status = static_cast<uint32_t>(r < 0 ? -r : 0); return false; }
            empty_tries = 0;
            if (static_cast<size_t>(r) > chunk) return false;
            probes = 0;
            buffered = static_cast<size_t>(r);
            cursor = 0;
        }
        return true;
    }

    int32_t open_retry(abi::IoRing& ring, const char* path, uint32_t flags) {
        size_t len = 0;
        while (path[len] != '\0') ++len;
        int32_t fd = abi::kErrAgain;
        for (int tries = 0; tries < 500 && fd == abi::kErrAgain; ++tries) {
            fd = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kOpen, 0,
                                                    reinterpret_cast<uintptr_t>(path),
                                                    static_cast<uint32_t>(len), flags, 219));
            if (fd == abi::kErrAgain) {
                if (tries < 64) {
                    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 220));
                } else {
                    usr::sleep_ms(ring, 1u);
                }
            }
        }
        return fd;
    }

    bool connect_tcp(abi::IoRing& ring, const char* ip, const char* port) {
        close_tcp(ring);
        if (!ensure_rpc_bufs(ring)) { last_err = "shm"; return false; }

        clone_fd = open_retry(ring, "/dev/net/tcp/clone", abi::kOpenRead | abi::kOpenWrite);
        if (clone_fd < 0) { last_err = "clone"; last_status = static_cast<uint32_t>(-clone_fd); return false; }

        // Read conversation ID from /net/tcp/clone via SHM
        g_tcp_shm_buf[0] = 0;
        abi::Sqe rsqe = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(clone_fd), 0, 15u, 0, 221);
        rsqe.flags = abi::kSqeFlagShm;
        rsqe.offset = 0;
        rsqe.aux[0] = g_tcp_shm_id;
        int32_t cn = abi::kErrAgain;
        for (int tries = 0; tries < 500 && cn == abi::kErrAgain; ++tries) {
            cn = usr::ring_call(ring, rsqe);
            if (cn == abi::kErrAgain) {
                if (tries < 64) {
                    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 222));
                } else {
                    usr::sleep_ms(ring, 1u);
                }
            }
        }
        if (cn <= 0) { close_tcp(ring); return false; }
        char cid[16]{};
        size_t clen = 0;
        while (clen < 15u && g_tcp_shm_buf[clen] >= '0' && g_tcp_shm_buf[clen] <= '9') {
            cid[clen] = static_cast<char>(g_tcp_shm_buf[clen]);
            ++clen;
        }
        cid[clen] = '\0';
        if (clen == 0) { close_tcp(ring); return false; }

        char ctl_path[64], data_path[64];
        (void)usr::fmt_buf(ctl_path, "/dev/net/tcp/%s/ctl", cid);
        (void)usr::fmt_buf(data_path, "/dev/net/tcp/%s/data", cid);

        ctl_fd = open_retry(ring, ctl_path, abi::kOpenRead | abi::kOpenWrite);
        if (ctl_fd < 0) { close_tcp(ring); return false; }

        // Use a privileged/reserved source port (< 1024) so Linux nfsd accepts without 'insecure'.
        // Seed from /dev/urandom on first connect so reboots never collide with stale server sockets.
        static uint16_t next_priv_port = 0u;
        if (next_priv_port == 0u) {
            uint16_t rnd = 0u;
            const int32_t ufd = open_retry(ring, "/dev/urandom", abi::kOpenRead);
            if (ufd >= 0) {
                abi::Sqe rsq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(ufd),
                                             reinterpret_cast<uintptr_t>(&rnd), 2u, 0, 223);
                (void)usr::ring_call(ring, rsq);
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(ufd), 0, 0, 0, 224));
            }
            next_priv_port = static_cast<uint16_t>(700u + (rnd % 320u));
        }
        const uint16_t lport = next_priv_port;
        next_priv_port = (next_priv_port < 1019u) ? static_cast<uint16_t>(next_priv_port + 1u) : 700u;

        char cmd[96];
        const size_t p = usr::fmt_buf(cmd, "connect %s!%s!%u", ip, port, static_cast<unsigned>(lport));
        for (size_t i = 0; i < p; ++i) g_tcp_shm_buf[kTcpPrefix + i] = static_cast<uint8_t>(cmd[i]);

        abi::Sqe wsqe = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(ctl_fd),
                                      0, static_cast<uint32_t>(p), 0, 217);
        wsqe.flags = abi::kSqeFlagShm;
        wsqe.offset = kTcpPrefix;
        wsqe.aux[0] = g_tcp_shm_id;
        int32_t cw = abi::kErrAgain;
        for (int tries = 0; tries < 500 && cw == abi::kErrAgain; ++tries) {
            cw = usr::ring_call(ring, wsqe);
            if (cw == abi::kErrAgain) {
                if (tries < 64) {
                    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 218));
                } else {
                    usr::sleep_ms(ring, 1u);
                }
            }
        }
        if (cw < 0) { last_err = "tcp_conn"; last_status = static_cast<uint32_t>(-cw); close_tcp(ring); return false; }

        data_fd = open_retry(ring, data_path, abi::kOpenRead | abi::kOpenWrite);
        if (data_fd < 0) { last_err = "data_open"; last_status = static_cast<uint32_t>(-data_fd); close_tcp(ring); return false; }
        return true;
    }

    // Current caller credentials propagated into ONC-RPC AUTH_SYS.
    uint32_t cur_uid = 0;
    uint32_t cur_gid = 0;

    // Begin an ONC-RPC v2 CALL for NFSv4.1 COMPOUND into tx_buf[4..] (leaving 4B RM header).
    XdrEnc begin_compound(uint32_t num_ops) {
        seq_pending = false;
        if (!tx_buf || rpc_buf_cap <= tx_off + 4u) return XdrEnc(nullptr, 0);
        XdrEnc enc(tx_buf + tx_off + 4, rpc_buf_cap - tx_off - 4);
        const uint32_t cur_xid = ++xid;
        enc.put_u32(cur_xid);
        enc.put_u32(0u);            // CALL
        enc.put_u32(2u);            // RPC version 2
        enc.put_u32(kRpcProgNfs);
        enc.put_u32(kRpcVersNfs4);
        enc.put_u32(kRpcProcComp);
        // AUTH_SYS (flavor=1): stamp(4) + "krnl"(8) + uid(4) + gid(4) + gids_len(4) = 24 bytes
        enc.put_u32(1u);
        enc.put_u32(24u);
        enc.put_u32(0u);
        enc.put_cstr("krnl");
        enc.put_u32(cur_uid);
        enc.put_u32(cur_gid);
        enc.put_u32(0u);
        // AUTH_NONE verifier
        enc.put_u32(0u);
        enc.put_u32(0u);
        // COMPOUND4args
        enc.put_cstr("");           // tag
        enc.put_u32(1u);            // minorversion = 1 (NFSv4.1)
        enc.put_u32(num_ops);
        return enc;
    }

    void put_sequence(XdrEnc& enc, uint32_t slot = 0) {
        seq_pending = true;
        seq_off = enc.pos;
        enc.put_u32(kOpSequence);
        enc.put_fixed(session_id, 16);
        enc.put_u32(slot ? ahead[slot - 1].seq : slot_seq);      // sa_sequenceid
        enc.put_u32(slot);          // sa_slotid
        const uint32_t hi = highest_slot();
        enc.put_u32(slot > hi ? slot : hi); // sa_highest_slotid
        enc.put_u32(0u);            // sa_cachethis = false
    }

    bool parse_sequence(XdrDec& dec) {
        const uint32_t op = dec.get_u32();
        const uint32_t st = dec.get_u32();
        if (!dec.ok || op != kOpSequence || st != kNfs4Ok) return false;
        dec.skip(16);               // sr_sessionid
        (void)dec.get_u32();        // sr_sequenceid
        (void)dec.get_u32();        // sr_slotid
        (void)dec.get_u32();        // sr_highest_slotid
        const uint32_t target = dec.get_u32();
        if (target < slots - 1) slots = target + 1;
        (void)dec.get_u32();        // sr_status_flags
        return dec.ok;
    }

    bool receive_record(abi::IoRing& ring, size_t& total, unsigned probes = 0) {
        total = 0;
        bool last = false;
        for (int frags = 0; !last && frags < 64; ++frags) {
            uint8_t hdr[4]{};
            if (!tcp_read_exact(ring, hdr, 4u, frags == 0 ? probes : 0)) {
                last_err = "rx_hdr";
                return false;
            }
            const uint32_t f = (static_cast<uint32_t>(hdr[0]) << 24) |
                               (static_cast<uint32_t>(hdr[1]) << 16) |
                               (static_cast<uint32_t>(hdr[2]) << 8) |
                               static_cast<uint32_t>(hdr[3]);
            last = (f & 0x80000000u) != 0;
            const size_t flen = static_cast<size_t>(f & 0x7FFFFFFFu);
            if (flen > rpc_buf_cap - total) {
                last_err = "rx_big"; last_status = static_cast<uint32_t>(flen);
                return false;
            }
            if (flen > 0 && !tcp_read_exact(ring, rx_buf + total, flen)) {
                last_err = "rx_body";
                return false;
            }
            total += flen;
        }
        if (!last || total < 4) { last_err = "rx_frag"; return false; }
        return true;
    }

    // A reply may overtake an earlier READ or arrive during a foreground call.
    // Even discarded reads must advance their slot after a successful SEQUENCE.
    bool accept_ahead(uint32_t id, size_t total) {
        for (uint32_t i = 0; i < 2; ++i) {
            Ahead& a = ahead[i];
            if (!a.pending || a.id != id) continue;
            ++rpc_count;
            a.pending = false;
            const uint32_t fid = a.fid;
            a.fid = 0;
            XdrDec d(rx_buf, total);
            d.skip(4);
            if (d.get_u32() != 1 || d.get_u32() != 0) { slots = 1; return true; }
            d.skip(4);
            d.get_opaque(nullptr, 0);
            if (d.get_u32() != 0) { slots = 1; return true; }
            const uint32_t status = d.get_u32();
            d.get_opaque(nullptr, 0);
            const uint32_t ops = d.get_u32();
            if (!ops || d.get_u32() != kOpSequence || d.get_u32() != kNfs4Ok) {
                slots = 1;
                return true;
            }
            for (uint8_t b : session_id) {
                if (d.pos >= d.len || d.buf[d.pos++] != b) { slots = 1; return true; }
            }
            if (d.get_u32() != a.seq || d.get_u32() != i + 1 || !d.ok) { slots = 1; return true; }
            ++a.seq;
            d.skip(4);
            const uint32_t target = d.get_u32();
            if (target < slots - 1) slots = target + 1;
            d.skip(4);
            if (!fid || status || ops != 3 || d.get_u32() != kOpPutFh || d.get_u32() ||
                d.get_u32() != kOpRead || d.get_u32()) return true;
            a.eof = d.get_u32() != 0;
            a.len = d.get_opaque(a.data, max_nfs_read);
            if (d.ok && a.len <= max_nfs_read && (a.len || a.eof)) a.fid = fid;
            return true;
        }
        return false;
    }

    // Transmit tx_buf with Record Marking, receive full reply, validate RPC header & COMPOUND status.
    // Automatically reconnects TCP and retries once if an idle mounted connection was dropped by nfsd.
    bool call_compound(abi::IoRing& ring, const XdrEnc& enc, XdrDec& out_dec, uint32_t* out_status,
                       uint32_t* out_res_ops, unsigned probes = 0) {
        if (!enc.ok) { seq_pending = false; return false; }
        uint8_t* const msg = enc.buf - 4;
        const uint32_t rm = 0x80000000u | static_cast<uint32_t>(enc.pos);
        msg[0] = static_cast<uint8_t>((rm >> 24) & 0xFFu);
        msg[1] = static_cast<uint8_t>((rm >> 16) & 0xFFu);
        msg[2] = static_cast<uint8_t>((rm >> 8)  & 0xFFu);
        msg[3] = static_cast<uint8_t>(rm & 0xFFu);

        const bool had_seq = seq_pending;
        const size_t call_seq = seq_off;
        seq_pending = false;

        size_t total = 0;
        const bool was_mounted = mounted;
        const int max_attempts = was_mounted ? 2 : 1;
        for (int attempt = 0; attempt < max_attempts; ++attempt) {
            if (was_mounted && data_fd < 0) {
                if (!connect_tcp(ring, server_ip, server_port)) return false;
                mounted = true;
            }
            if (!tcp_write_all(ring, msg, enc.pos + 4u)) {
                last_err = "tx";
                if (was_mounted) close_tcp(ring, /*keep_mounted=*/true);
                if (attempt + 1 < max_attempts) continue;
                return false;
            }

            bool matched = false;
            // Replies to earlier transmissions of a resent call can arrive first: skip records of other xids.
            for (uint32_t stale = 0; stale < 64; ++stale) {
                if (!receive_record(ring, total, stale == 0 ? probes : 0)) break;
                const uint32_t rx_xid = XdrDec(rx_buf, total).get_u32();
                if (accept_ahead(rx_xid, total)) continue;
                if (rx_xid == xid) { matched = true; break; }
                ++stale_replies;
            }
            if (!matched) {
                if (was_mounted) close_tcp(ring, /*keep_mounted=*/true);
                if (attempt + 1 < max_attempts) continue;
                return false;
            }
            ++rpc_count;
            break;
        }

        XdrDec dec(rx_buf, total);
        const uint32_t rxid = dec.get_u32();
        const uint32_t mtype = dec.get_u32();
        const uint32_t rstat = dec.get_u32();
        (void)dec.get_u32();        // verf flavor
        dec.get_opaque(nullptr, 0); // verf body
        const uint32_t astat = dec.get_u32();
        if (!dec.ok || rxid != xid || mtype != 1u || rstat != 0u || astat != 0u) {
            last_err = "rpc_hdr"; last_status = (rstat << 16) | (astat & 0xFFFFu);
            if (mounted && (!dec.ok || rxid != xid)) close_tcp(ring, /*keep_mounted=*/true);
            return false;
        }

        const uint32_t cstatus = dec.get_u32();
        dec.get_opaque(nullptr, 0); // tag
        const uint32_t nres = dec.get_u32();
        if (!dec.ok) return false;
        uint32_t seq_st = kNfs4Ok; // status of this compound's SEQUENCE: the slot advances only when it succeeded
        if (had_seq && nres) {
            XdrDec peek = dec;
            const uint32_t op = peek.get_u32();
            seq_st = peek.get_u32();
            if (!peek.ok || op != kOpSequence) seq_st = kNfs4Ok;
            else if (seq_st == kNfs4Ok) ++slot_seq;
        }
        if (cstatus != kNfs4Ok) last_err = "status", last_status = cstatus;
        if ((cstatus == kNfs4ErrDelay || cstatus == kNfs4ErrGrace) && delay_tries < 12) {
            // Server busy (e.g. expiring this client's state from before a reboot) or restarted, when it opens
            // no files at first: resend after 0.1 s .. 3.2 s.
            const uint32_t ms = 100u << (delay_tries < 5 ? delay_tries : 5u);
            ++delay_tries, ++delays;
            usr::still_working(ring);
            usr::sleep_ms(ring, ms);
            restamp(enc, had_seq ? call_seq : kNoSeq);
            seq_pending = had_seq, seq_off = call_seq;
            return call_compound(ring, enc, out_dec, out_status, out_res_ops);
        }
        delay_tries = 0;
        if (had_seq && !recovering && recov_tries < 2u && session_lost(seq_st)) {
            ++recov_tries;
            if (recover_session(ring, enc)) {
                recov_status = seq_st;
                seq_pending = true, seq_off = call_seq;
                const bool ok = call_compound(ring, enc, out_dec, out_status, out_res_ops);
                recov_tries = 0;
                return ok;
            }
            recov_tries = 0;
        }
        if (!recovering) recov_tries = 0;
        if (out_status) *out_status = cstatus;
        if (out_res_ops) *out_res_ops = nres;
        out_dec = dec;
        return true;
    }

    // Owner unique per machine (MAC address) and a verifier per boot (RFC 5661 2.4): machines sharing an owner
    // replace each other's client state on the server; recoveries keep the verifier so the state survives.
    char     owner[48]{};
    uint8_t  boot_verf[8]{};
    bool     owner_ready = false;

    // via_shm: files of user space servers are read through shared memory, kernel devices directly.
    size_t read_small(abi::IoRing& ring, const char* path, void* dst, uint32_t len, bool via_shm) {
        if (via_shm && (!ensure_tcp_shm(ring) || len > g_tcp_shm_bytes)) return 0;
        const int32_t fd = open_retry(ring, path, abi::kOpenRead);
        if (fd < 0) return 0;
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd),
                                    via_shm ? 0 : reinterpret_cast<uintptr_t>(dst), len, 0, 223);
        if (via_shm) rd.flags = abi::kSqeFlagShm, rd.aux[0] = g_tcp_shm_id;
        int32_t r = abi::kErrAgain;
        for (int tries = 0; tries < 500 && r == abi::kErrAgain; ++tries) {
            r = usr::ring_call(ring, rd);
            if (r == abi::kErrAgain) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 222));
        }
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 224));
        if (r <= 0) return 0;
        const size_t n = static_cast<uint32_t>(r) < len ? static_cast<size_t>(r) : len;
        if (via_shm) __builtin_memcpy(dst, g_tcp_shm_buf, n);
        return n;
    }

    void init_owner(abi::IoRing& ring) {
        if (read_small(ring, "/dev/urandom", boot_verf, sizeof(boot_verf), false) != sizeof(boot_verf))
            __builtin_memcpy(boot_verf, "KRNL4101", 8);
        char mac[32]{};
        const size_t n = read_small(ring, "/dev/net/mac", mac, sizeof(mac) - 1, true);
        size_t p = usr::append_str(owner, 0, "krnl-nfs41-");
        for (size_t i = 0; i < n && mac[i] > ' ' && p + 1 < sizeof(owner); ++i)
            if (mac[i] != ':') owner[p++] = mac[i];
        if (n == 0) // no MAC address: still unique, but the server keeps the old client until its lease ends
            for (uint8_t b : boot_verf)
                owner[p++] = "0123456789abcdef"[b >> 4], owner[p++] = "0123456789abcdef"[b & 15];
        owner[p] = '\0';
        owner_ready = true;
    }

    // SEQUENCE status: the server dropped the client or session (lease expiry, restart) or the slot got out of
    // step (lost reply). Only SEQUENCE reports these for the session; later ops return EXPIRED for stateids.
    static bool session_lost(uint32_t st) {
        switch (st) {
        case 10011: case 10022: case 10052: case 10053: case 10055: case 10063: case 10068: case 10077: case 10078:
            return true; // EXPIRED STALE_CLIENTID BADSESSION BADSLOT CONN_NOT_BOUND SEQ_MISORDERED RETRY_UNCACHED_REP BAD_HIGH_SLOT DEADSESSION
        default: return false;
        }
    }

    // New client and session on a new connection; the kept request gets the new session id and slot sequence.
    bool recover_session(abi::IoRing& ring, const XdrEnc& enc) {
        const size_t used = static_cast<size_t>(enc.buf - tx_buf) + enc.pos, keep_seq = seq_off;
        const size_t off = (used + 63u) & ~size_t{63};
        if (!mounted || off + 2048u > rpc_buf_cap) return false; // the session compounds need < 2 KiB
        const size_t old_off = tx_off;
        recovering = true, tx_off = off;
        close_tcp(ring, /*keep_mounted=*/true);
        const bool ok = mount_once(ring, server_ip, server_port, export_path);
        recovering = false, tx_off = old_off, mounted = true;
        if (!ok) return false;
        ++recoveries;
        restamp(enc, keep_seq);
        return true;
    }

    // A resend is a new call: fresh xid and, for SEQUENCE compounds, the current session and slot sequence.
    static constexpr size_t kNoSeq = ~size_t{0};
    void restamp(const XdrEnc& enc, size_t seq) {
        auto put = [](uint8_t* d, uint32_t v) {
            d[0] = static_cast<uint8_t>(v >> 24), d[1] = static_cast<uint8_t>(v >> 16);
            d[2] = static_cast<uint8_t>(v >> 8), d[3] = static_cast<uint8_t>(v);
        };
        put(enc.buf, ++xid);
        if (seq == kNoSeq) return;
        __builtin_memcpy(enc.buf + seq + 4, session_id, 16);
        put(enc.buf + seq + 20, slot_seq);
        put(enc.buf + seq + 28, highest_slot());
    }

    // Establish NFSv4.1 session: EXCHANGE_ID -> CREATE_SESSION -> RECLAIM_COMPLETE + PUTROOTFH (+ export LOOKUP) + GETFH
    bool mount(abi::IoRing& ring, const char* ip, const char* port, const char* exp_path) {
        for (int attempt = 0; attempt < 2; ++attempt) {
            if (mount_once(ring, ip, port, exp_path)) return true;
            close_tcp(ring);
        }
        return false;
    }

    bool mount_once(abi::IoRing& ring, const char* ip, const char* port, const char* exp_path) {
        last_err = "none"; last_status = 0;
        if (!owner_ready) init_owner(ring);
        if (!connect_tcp(ring, ip, port)) return false;

        // 1. EXCHANGE_ID (use unique verifier per boot/mount so server never returns NFS4ERR_COMPLETE_ALREADY)
        {
            XdrEnc enc = begin_compound(1u);
            enc.put_u32(kOpExchangeId);
            enc.put_fixed(boot_verf, 8);
            enc.put_cstr(owner);
            enc.put_u32(0u); // eia_flags
            enc.put_u32(0u); // SP4_NONE
            enc.put_u32(0u); // eia_client_impl_id len = 0

            XdrDec dec(nullptr, 0);
            uint32_t cst = 0, nres = 0;
            if (!call_compound(ring, enc, dec, &cst, &nres)) {
                close_tcp(ring); return false;
            }
            if (cst != kNfs4Ok || nres < 1) {
                last_err = "exch_id"; last_status = cst;
                close_tcp(ring); return false;
            }
            const uint32_t op = dec.get_u32();
            const uint32_t st = dec.get_u32();
            if (!dec.ok || op != kOpExchangeId || st != kNfs4Ok) { last_err = "exch_op"; last_status = st; close_tcp(ring); return false; }
            client_id = dec.get_u64();
            create_seq = dec.get_u32();
        }

        // 2. CREATE_SESSION
        {
            XdrEnc enc = begin_compound(1u);
            enc.put_u32(kOpCreateSession);
            enc.put_u64(client_id);
            enc.put_u32(create_seq);
            enc.put_u32(0u); // csa_flags
            auto put_chan = [&](uint32_t max_reqs) {
                enc.put_u32(0u);                                // headerpadsize
                enc.put_u32(static_cast<uint32_t>(rpc_buf_cap)); // maxrequestsize
                enc.put_u32(static_cast<uint32_t>(rpc_buf_cap)); // maxresponsesize
                enc.put_u32(static_cast<uint32_t>(rpc_buf_cap)); // maxresponsesize_cached
                enc.put_u32(16u);                               // maxoperations
                enc.put_u32(max_reqs);
                enc.put_u32(0u);                                // rdma_ird len
            };
            put_chan(4u);
            put_chan(1u);
            enc.put_u32(0x40000000u); // cb_program
            enc.put_u32(1u);          // sec_parms count
            enc.put_u32(0u);          // AUTH_NONE

            XdrDec dec(nullptr, 0);
            uint32_t cst = 0, nres = 0;
            if (!call_compound(ring, enc, dec, &cst, &nres)) {
                close_tcp(ring); return false;
            }
            if (cst != kNfs4Ok || nres < 1) {
                last_err = "csess"; last_status = cst;
                close_tcp(ring); return false;
            }
            const uint32_t op = dec.get_u32();
            const uint32_t st = dec.get_u32();
            if (!dec.ok || op != kOpCreateSession || st != kNfs4Ok) { last_err = "csess_op"; last_status = st; close_tcp(ring); return false; }
            dec.get_fixed(session_id, 16);
            (void)dec.get_u32(); // csr_sequenceid
            (void)dec.get_u32(); // csr_flags
            (void)dec.get_u32(); // fore channel headerpadsize
            const uint32_t max_req = dec.get_u32(), max_resp = dec.get_u32();
            // READ/WRITE payloads must fit the request and response sizes the server granted.
            if (dec.ok) {
                srv_max_req = max_req;
                srv_max_resp = max_resp;
                if (max_req > kRpcIoSlack && max_nfs_write > max_req - kRpcIoSlack) max_nfs_write = max_req - kRpcIoSlack;
                if (max_resp > kRpcIoSlack && max_nfs_read > max_resp - kRpcIoSlack) max_nfs_read = max_resp - kRpcIoSlack;
            }
            dec.skip(8); // cached response size and max operations
            const uint32_t requests = dec.get_u32();
            slots = dec.ok && requests > 1 ? (requests > 3 ? 3 : requests) : 1;
            for (auto& a : ahead) a.seq = 1;
            slot_seq = 1u;
        }

        // 3. SEQUENCE + RECLAIM_COMPLETE + PUTROOTFH + [LOOKUP export...] + GETFH
        {
            // Count export path components
            uint32_t comps = 0;
            const char* q = exp_path;
            while (*q != '\0') {
                while (*q == '/') ++q;
                if (*q == '\0') break;
                ++comps;
                while (*q != '\0' && *q != '/') ++q;
            }
            XdrEnc enc = begin_compound(4u + comps);
            put_sequence(enc);
            enc.put_u32(kOpReclaimComplete);
            enc.put_u32(0u); // rca_one_fs = false
            enc.put_u32(kOpPutRootFh);
            q = exp_path;
            while (*q != '\0') {
                while (*q == '/') ++q;
                if (*q == '\0') break;
                const char* s = q;
                while (*q != '\0' && *q != '/') ++q;
                enc.put_u32(kOpLookup);
                enc.put_str(s, static_cast<size_t>(q - s));
            }
            enc.put_u32(kOpGetFh);

            XdrDec dec(nullptr, 0);
            uint32_t cst = 0, nres = 0;
            if (!call_compound(ring, enc, dec, &cst, &nres)) {
                close_tcp(ring); return false;
            }
            if (cst != kNfs4Ok || nres < 4u + comps) {
                last_err = "lookup"; last_status = cst;
                close_tcp(ring); return false;
            }
            if (!parse_sequence(dec)) { close_tcp(ring); return false; }
            if (dec.get_u32() != kOpReclaimComplete || dec.get_u32() != kNfs4Ok) { close_tcp(ring); return false; }
            if (dec.get_u32() != kOpPutRootFh || dec.get_u32() != kNfs4Ok) { close_tcp(ring); return false; }
            for (uint32_t i = 0; i < comps; ++i) {
                if (dec.get_u32() != kOpLookup || dec.get_u32() != kNfs4Ok) { close_tcp(ring); return false; }
            }
            if (dec.get_u32() != kOpGetFh || dec.get_u32() != kNfs4Ok) { close_tcp(ring); return false; }
            root_fh.len = dec.get_opaque(root_fh.data, sizeof(root_fh.data));
            if (!dec.ok || root_fh.len == 0 || root_fh.len > kMaxFhLen) { close_tcp(ring); return false; }
        }

        // Save mount metadata
        size_t i = 0;
        for (; ip[i] != '\0' && i + 1 < sizeof(server_ip); ++i) server_ip[i] = ip[i];
        server_ip[i] = '\0';
        i = 0;
        for (; port[i] != '\0' && i + 1 < sizeof(server_port); ++i) server_port[i] = port[i];
        server_port[i] = '\0';
        i = 0;
        for (; exp_path[i] != '\0' && i + 1 < sizeof(export_path); ++i) export_path[i] = exp_path[i];
        export_path[i] = '\0';
        mounted = true;
        return true;
    }

    // Extra GETATTR values follow TYPE and SIZE in attribute number order.
    // The view borrows the current RPC reply until the next request.
    struct StatAttrs {
        uint32_t mask = 0; // bitmap word 1, narrowed to the returned attributes
        XdrDec values{nullptr, 0};
    };

    bool parse_getattr(XdrDec& dec, uint32_t* out_type, uint64_t* out_size, StatAttrs* attrs = nullptr) {
        if (dec.get_u32() != kOpGetAttr || dec.get_u32() != kNfs4Ok) return false;
        const uint32_t bmlen = dec.get_u32();
        if (!dec.ok || bmlen > 16u) return false;
        uint32_t bm0 = 0, bm1 = 0;
        for (uint32_t i = 0; i < bmlen && dec.ok; ++i) {
            const uint32_t w = dec.get_u32();
            if (i == 0) bm0 = w;
            if (i == 1) bm1 = w;
        }
        const uint32_t attr_len = dec.get_u32();
        const size_t attr_start = dec.pos;
        uint32_t ftype = kNf4Reg;
        uint64_t fsize = 0;
        if (bm0 & kFattrTypeBit) ftype = dec.get_u32();
        if (bm0 & kFattrSizeBit) fsize = dec.get_u64();
        const size_t consumed = dec.pos - attr_start;
        if (!dec.ok || consumed > attr_len || attr_len > dec.len - attr_start) return false;
        if (attrs) {
            if (bm1 & ~attrs->mask) return false;
            attrs->mask = bm1;
            attrs->values = XdrDec(dec.buf + dec.pos, attr_len - consumed);
        }
        if (consumed < attr_len) dec.skip(attr_len - consumed);
        else {
            const size_t pad = (4u - (attr_len & 3u)) & 3u;
            if (pad > 0 && dec.pos + pad <= dec.len) dec.pos += pad;
        }
        if (out_type) *out_type = ftype;
        if (out_size) *out_size = fsize;
        return dec.ok;
    }

    // Lookup path relative to root_fh and optionally fetch FH + TYPE + SIZE
    bool lookup_path(abi::IoRing& ring, const char* path, size_t plen,
                     NfsFh* out_fh, uint32_t* out_type, uint64_t* out_size, StatAttrs* attrs = nullptr,
                     NfsFh* parent = nullptr) {
        if (!mounted) return false;
        uint32_t comps = 0;
        bool last_is_dot = false;
        size_t pos = 0;
        while (pos < plen) {
            while (pos < plen && path[pos] == '/') ++pos;
            if (pos >= plen) break;
            const size_t s = pos;
            while (pos < plen && path[pos] != '/') ++pos;
            last_is_dot = (pos - s == 1u && path[s] == '.');
            if (last_is_dot) continue;
            ++comps;
        }
        // Cache the parent only for this open. Preserve the operation
        // budget of deep lookups, and never reuse handles across callers.
        const bool allow_parent = parent && !last_is_dot;
        if (allow_parent && comps == 1) *parent = root_fh;
        const bool save_parent = allow_parent && comps > 1 && comps <= 11;
        const uint32_t nops = 2u + comps + save_parent + (out_fh ? 1u : 0u) + ((out_type || out_size || attrs) ? 1u : 0u);
        XdrEnc enc = begin_compound(nops);
        put_sequence(enc);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(root_fh.data, root_fh.len);
        pos = 0;
        uint32_t remaining = comps;
        while (pos < plen) {
            while (pos < plen && path[pos] == '/') ++pos;
            if (pos >= plen) break;
            const size_t s = pos;
            while (pos < plen && path[pos] != '/') ++pos;
            if (pos - s == 1u && path[s] == '.') continue;
            if (save_parent && --remaining == 0) enc.put_u32(kOpGetFh);
            enc.put_u32(kOpLookup);
            enc.put_str(path + s, pos - s);
        }
        if (out_fh) enc.put_u32(kOpGetFh);
        if (out_type || out_size || attrs) {
            enc.put_u32(kOpGetAttr);
            enc.put_u32(attrs ? 2u : 1u);
            enc.put_u32(kFattrTypeBit | kFattrSizeBit);
            if (attrs) enc.put_u32(attrs->mask);
        }

        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        if (!call_compound(ring, enc, dec, &cst, &nres)) return false;
        if (!parse_sequence(dec) || cst != kNfs4Ok) return false;
        if (dec.get_u32() != kOpPutFh || dec.get_u32() != kNfs4Ok) return false;
        for (uint32_t i = 0; i < comps; ++i) {
            if (save_parent && i + 1 == comps) {
                if (dec.get_u32() != kOpGetFh || dec.get_u32() != kNfs4Ok) return false;
                const uint32_t len = dec.get_opaque(parent->data, sizeof(parent->data));
                if (!dec.ok || !len || len > kMaxFhLen) return false;
                parent->len = len;
            }
            if (dec.get_u32() != kOpLookup || dec.get_u32() != kNfs4Ok) return false;
        }
        if (out_fh) {
            if (dec.get_u32() != kOpGetFh || dec.get_u32() != kNfs4Ok) return false;
            out_fh->len = dec.get_opaque(out_fh->data, sizeof(out_fh->data));
            if (!dec.ok || out_fh->len == 0 || out_fh->len > kMaxFhLen) return false;
        }
        if (out_type || out_size || attrs) {
            if (!parse_getattr(dec, out_type, out_size, attrs)) return false;
        }
        return dec.ok;
    }

    bool getattr(abi::IoRing& ring, const NfsFh& fh, uint32_t* out_type, uint64_t* out_size, StatAttrs* attrs = nullptr) {
        if (!mounted || fh.len == 0) return false;
        XdrEnc enc = begin_compound(3u);
        put_sequence(enc);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(fh.data, fh.len);
        enc.put_u32(kOpGetAttr);
        enc.put_u32(attrs ? 2u : 1u);
        enc.put_u32(kFattrTypeBit | kFattrSizeBit);
        if (attrs) enc.put_u32(attrs->mask);

        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        if (!call_compound(ring, enc, dec, &cst, &nres)) return false;
        if (!parse_sequence(dec) || cst != kNfs4Ok) return false;
        if (dec.get_u32() != kOpPutFh || dec.get_u32() != kNfs4Ok) return false;
        return parse_getattr(dec, out_type, out_size, attrs);
    }

    // OPEN file (existing or create) in parent dir FH
    bool open_file(abi::IoRing& ring, const NfsFh& dir_fh, const char* name, size_t nlen,
                   uint32_t open_flags, uint32_t owner_id, NfsFh* out_fh, NfsStateId* out_sid) {
        if (!mounted) return false;
        const bool want_create = (open_flags & abi::kOpenCreate) != 0;
        const uint32_t access = ((open_flags & abi::kOpenWrite) && (open_flags & abi::kOpenRead))
                                ? kOpenAccessBoth
                                : ((open_flags & abi::kOpenWrite) ? kOpenAccessWrite : kOpenAccessRead);
        uint8_t owner_buf[8] = {
            'k', 'r', 'n', 'l',
            static_cast<uint8_t>((owner_id >> 24) & 0xFFu),
            static_cast<uint8_t>((owner_id >> 16) & 0xFFu),
            static_cast<uint8_t>((owner_id >> 8) & 0xFFu),
            static_cast<uint8_t>(owner_id & 0xFFu),
        };
        XdrEnc enc = begin_compound(4u);
        put_sequence(enc);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(dir_fh.data, dir_fh.len);
        enc.put_u32(kOpOpen);
        enc.put_u32(0u);        // seqid (ignored in NFSv4.1)
        enc.put_u32(access | 0x00000400u); // share_access | OPEN4_SHARE_ACCESS_WANT_NO_DELEG
        enc.put_u32(0u);        // share_deny = NONE
        enc.put_u64(client_id); // owner.clientid
        enc.put_opaque(owner_buf, sizeof(owner_buf)); // per-fid open_owner so concurrent opens get distinct stateids
        if (want_create) {
            enc.put_u32(1u);    // OPEN4_CREATE
            enc.put_u32(abi::must_create(open_flags) ? 1u : 0u); // GUARDED4 or UNCHECKED4
            enc.put_u32(2u);    // attrmask: 2 words
            enc.put_u32(0u);
            enc.put_u32(kFattrModeBit);
            enc.put_u32(4u);    // attr_vals len = 4
            enc.put_u32(0644u); // mode
        } else {
            enc.put_u32(0u);    // OPEN4_NOCREATE
        }
        enc.put_u32(0u);        // CLAIM_NULL
        enc.put_str(name, nlen);
        enc.put_u32(kOpGetFh);

        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        if (!call_compound(ring, enc, dec, &cst, &nres)) return false;
        if (!parse_sequence(dec) || cst != kNfs4Ok) return false;
        if (dec.get_u32() != kOpPutFh || dec.get_u32() != kNfs4Ok) return false;
        if (dec.get_u32() != kOpOpen || dec.get_u32() != kNfs4Ok) return false;
        out_sid->seqid = dec.get_u32();
        dec.get_fixed(out_sid->other, 12);
        // change_info4 (atomic:u32, before:u64, after:u64) + rflags:u32
        (void)dec.get_u32(); (void)dec.get_u64(); (void)dec.get_u64();
        (void)dec.get_u32();
        // attrset bitmap
        const uint32_t abm = dec.get_u32();
        if (!dec.ok || abm > 16u) return false;
        for (uint32_t i = 0; i < abm && dec.ok; ++i) (void)dec.get_u32();
        // delegation: OPEN_DELEGATE_NONE (0) or OPEN_DELEGATE_NONE_EXT (3)
        const uint32_t deleg = dec.get_u32();
        if (deleg == 3u) {
            const uint32_t why = dec.get_u32();
            if (why == 1u || why == 2u) (void)dec.get_u32(); // ond_server_will_push_deleg / signal_avail
        } else if (deleg != 0u) {
            return false;
        }
        if (dec.get_u32() != kOpGetFh || dec.get_u32() != kNfs4Ok) return false;
        out_fh->len = dec.get_opaque(out_fh->data, sizeof(out_fh->data));
        if (!dec.ok || out_fh->len == 0 || out_fh->len > kMaxFhLen) return false;
        if ((open_flags & abi::kOpenTrunc) != 0u) {
            if (!setattr_size(ring, *out_fh, *out_sid, 0u)) return false;
            ra_invalidate();
        }
        return true;
    }

    bool setattr_size(abi::IoRing& ring, const NfsFh& fh, const NfsStateId& sid, uint64_t new_size) {
        if (!mounted || fh.len == 0) return false;
        XdrEnc enc = begin_compound(3u);
        put_sequence(enc);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(fh.data, fh.len);
        enc.put_u32(kOpSetAttr);
        enc.put_u32(sid.seqid);
        enc.put_fixed(sid.other, 12);
        enc.put_u32(1u);            // attrmask: 1 word
        enc.put_u32(kFattrSizeBit); // FATTR4_SIZE (4)
        enc.put_u32(8u);            // attr_vals len = 8
        enc.put_u64(new_size);

        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        if (!call_compound(ring, enc, dec, &cst, &nres)) return false;
        if (!parse_sequence(dec) || cst != kNfs4Ok) return false;
        if (dec.get_u32() != kOpPutFh || dec.get_u32() != kNfs4Ok) return false;
        if (dec.get_u32() != kOpSetAttr || dec.get_u32() != kNfs4Ok) return false;
        return dec.ok;
    }

    static void put_commit(XdrEnc& enc) {
        enc.put_u32(kOpCommit);
        enc.put_u64(0u); // offset = 0
        enc.put_u32(0u); // count = 0 (commit to EOF)
    }

    // COMMIT for all that was written. `now` is the server's verifier: another one than
    // the writes got tells that it lost them in a restart (RFC 8881 18.3.3).
    bool commit_file(abi::IoRing& ring, const NfsFh& fh, uint64_t& now) {
        if (!mounted || fh.len == 0) return false;
        XdrEnc enc = begin_compound(3u);
        put_sequence(enc);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(fh.data, fh.len);
        put_commit(enc);
        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        if (!call_compound(ring, enc, dec, &cst, &nres) || !parse_sequence(dec) || cst != kNfs4Ok) return false;
        if (dec.get_u32() != kOpPutFh || dec.get_u32() != kNfs4Ok) return false;
        if (dec.get_u32() != kOpCommit || dec.get_u32() != kNfs4Ok) return false;
        now = dec.get_u64();
        return dec.ok;
    }

    // With the verifier of uncommitted writes also a COMMIT. False if data may be lost or the file stays open on the server.
    bool close_file(abi::IoRing& ring, const NfsFh& fh, NfsStateId sid, const uint64_t* verifier) {
        if (!mounted || fh.len == 0) return false;
        bool stored = true;
        for (uint32_t tries = 0; tries < 3u; ++tries) {
            XdrEnc enc = begin_compound(verifier ? 4u : 3u);
            put_sequence(enc);
            enc.put_u32(kOpPutFh);
            enc.put_opaque(fh.data, fh.len);
            if (verifier) put_commit(enc);
            enc.put_u32(kOpClose);
            enc.put_u32(0u); // seqid
            enc.put_u32(sid.seqid);
            enc.put_fixed(sid.other, 12);
            XdrDec dec(nullptr, 0);
            uint32_t cst = 1, nres = 0;
            if (!call_compound(ring, enc, dec, &cst, &nres) || !parse_sequence(dec)) return false;
            if (dec.get_u32() != kOpPutFh || dec.get_u32() != kNfs4Ok) return false;
            if (verifier) {
                if (dec.get_u32() != kOpCommit) return false;
                if (dec.get_u32() != kNfs4Ok) { // then the server did not get to CLOSE
                    stored = false, verifier = nullptr;
                    continue;
                }
                stored = dec.get_u64() == *verifier;
                verifier = nullptr;
            }
            if (dec.get_u32() != kOpClose) return false;
            const uint32_t st = dec.get_u32();
            if (st != kNfs4ErrOldStateId) return stored && dec.ok && (st == kNfs4Ok || stateid_lost(st));
            sid.seqid = 0; // the current one
        }
        return false;
    }

    // Stateids of the client a session recovery replaced: I/O retries with the anonymous stateid (RFC 5661 8.2.3).
    static bool stateid_lost(uint32_t st) { return st == 10011 || st == 10023 || st == 10025 || st == 10047; }
    template <class Io> int32_t with_stateid(const NfsStateId& sid, Io&& io) {
        int32_t r = io(sid);
        if (r == abi::kErrInval && last_status == kNfs4ErrOldStateId) {
            NfsStateId current = sid;
            current.seqid = 0;
            r = io(current);
        }
        return r == abi::kErrInval && stateid_lost(last_status) ? io(NfsStateId{}) : r;
    }

    void prefetch(abi::IoRing& ring, uint32_t fid, const NfsFh& fh, const NfsStateId& sid, uint64_t offset) {
        for (uint32_t n = 1; n < slots; ++n, offset += max_nfs_read) {
            Ahead* free = nullptr;
            bool found = false;
            for (uint32_t i = 0; i + 1 < slots; ++i) {
                Ahead& a = ahead[i];
                if (a.fid == fid && a.offset == offset) found = true;
                if (!a.pending && !a.fid) free = &a;
            }
            if (found) continue;
            if (!free || offset + max_nfs_read < offset) break;
            Ahead& a = *free;
            if (!a.data || a.cap < max_nfs_read) {
                uint8_t* buf = static_cast<uint8_t*>(usr::malloc(max_nfs_read));
                if (!buf) break;
                if (a.data) usr::free(a.data);
                a.data = buf;
                a.cap = static_cast<uint32_t>(max_nfs_read);
            }
            XdrEnc enc = begin_compound(3);
            put_sequence(enc, 1 + static_cast<uint32_t>(&a - ahead));
            seq_pending = false;
            put_read(enc, fh, sid, offset, max_nfs_read);
            if (!enc.ok) break;
            uint8_t* const msg = enc.buf - 4;
            XdrEnc header(msg, 4);
            header.put_u32(0x80000000u | static_cast<uint32_t>(enc.pos));
            a.pending = true;
            a.fid = fid;
            a.id = xid;
            a.offset = offset;
            if (!tcp_write_all(ring, msg, enc.pos + 4)) {
                close_tcp(ring, true);
                break;
            }
        }
    }

    int32_t read_file(abi::IoRing& ring, uint32_t fid, const NfsFh& fh, const NfsStateId& sid,
                      uint64_t offset, uint32_t count, char* dst) {
        for (auto& a : ahead) {
            if (a.fid != fid || a.offset != offset || count < max_nfs_read) continue;
            uint32_t stale = 0;
            while (a.pending) {
                size_t total = 0;
                if (!receive_record(ring, total)) {
                    close_tcp(ring, true);
                    break;
                }
                const uint32_t rx_xid = XdrDec(rx_buf, total).get_u32();
                if (!accept_ahead(rx_xid, total)) {
                    ++stale_replies;
                    if (++stale >= 64u) {
                        close_tcp(ring, true);
                        break;
                    }
                }
            }
            if (!a.fid) break;
            nfs_fast_copy(reinterpret_cast<uint8_t*>(dst), a.data, a.len);
            read_eof = a.eof;
            a.fid = 0;
            ++prefetched;
            return static_cast<int32_t>(a.len);
        }
        for (auto& a : ahead) a.fid = 0;
        return with_stateid(sid, [&](const NfsStateId& s) { return read_file_sid(ring, fh, s, offset, count, dst); });
    }

    int32_t write_file(abi::IoRing& ring, const NfsFh& fh, const NfsStateId& sid,
                       uint64_t offset, const char* src, uint32_t count) {
        return with_stateid(sid, [&](const NfsStateId& s) { return write_file_sid(ring, fh, s, offset, src, count); });
    }

    void put_read(XdrEnc& enc, const NfsFh& fh, const NfsStateId& sid, uint64_t offset, uint32_t count) {
        enc.put_u32(kOpPutFh);
        enc.put_opaque(fh.data, fh.len);
        enc.put_u32(kOpRead);
        enc.put_u32(sid.seqid);
        enc.put_fixed(sid.other, 12);
        enc.put_u64(offset);
        enc.put_u32(count);
    }

    int32_t read_file_sid(abi::IoRing& ring, const NfsFh& fh, const NfsStateId& sid,
                          uint64_t offset, uint32_t count, char* dst) {
        if (!mounted) return abi::kErrInval;
        if (count > max_nfs_read) count = static_cast<uint32_t>(max_nfs_read);
        XdrEnc enc = begin_compound(3u);
        put_sequence(enc);
        put_read(enc, fh, sid, offset, count);
        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        if (!call_compound(ring, enc, dec, &cst, &nres)) return abi::kErrInval;
        if (!parse_sequence(dec) || cst != kNfs4Ok) return abi::kErrInval;
        if (dec.get_u32() != kOpPutFh || dec.get_u32() != kNfs4Ok) return abi::kErrInval;
        if (dec.get_u32() != kOpRead || dec.get_u32() != kNfs4Ok) return abi::kErrInval;
        read_eof = dec.get_u32() != 0;
        const uint32_t n = dec.get_opaque(dst, count);
        const uint32_t clamped = (n < count) ? n : count;
        return dec.ok ? static_cast<int32_t>(clamped) : abi::kErrInval;
    }

    int32_t write_file_sid(abi::IoRing& ring, const NfsFh& fh, const NfsStateId& sid,
                           uint64_t offset, const char* src, uint32_t count) {
        if (!mounted) return abi::kErrInval;
        if (count > max_nfs_write) count = static_cast<uint32_t>(max_nfs_write);
        wr_sent = count;
        XdrEnc enc = begin_compound(3u);
        put_sequence(enc);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(fh.data, fh.len);
        enc.put_u32(kOpWrite);
        enc.put_u32(sid.seqid);
        enc.put_fixed(sid.other, 12);
        enc.put_u64(offset);
        enc.put_u32(0u); // UNSTABLE4 (avoids per-chunk server fsync stall)
        enc.put_opaque(src, count);

        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        // For a small synchronous write the reply often arrives as net-srv
        // finishes transmitting. Give it a few chances to pick up the frame
        // before waiting for an interrupt. Only the first record marker uses
        // this budget. The write still completes on the server's reply.
        const unsigned probes = count <= 8192u ? 4u : 0u;
        if (!call_compound(ring, enc, dec, &cst, &nres, probes)) return abi::kErrInval;
        if (!parse_sequence(dec) || cst != kNfs4Ok) return abi::kErrInval;
        if (dec.get_u32() != kOpPutFh || dec.get_u32() != kNfs4Ok) return abi::kErrInval;
        if (dec.get_u32() != kOpWrite || dec.get_u32() != kNfs4Ok) return abi::kErrInval;
        const uint32_t wrote = dec.get_u32();
        write_committed = dec.get_u32();
        write_verifier = dec.get_u64();
        return dec.ok ? static_cast<int32_t>(wrote) : abi::kErrInval;
    }

    bool readdir_list(abi::IoRing& ring, const NfsFh& dir_fh, usr::DirText& out) {
        if (!mounted) return false;
        uint64_t cookie = 0u;
        uint8_t cookieverf[8]{};
        for (uint32_t pages = 0; pages < 4096u; ++pages) {
            XdrEnc enc = begin_compound(3u);
            put_sequence(enc);
            enc.put_u32(kOpPutFh);
            enc.put_opaque(dir_fh.data, dir_fh.len);
            enc.put_u32(kOpReadDir);
            enc.put_u64(cookie);
            enc.put_fixed(cookieverf, 8);
            uint32_t maxcount = max_nfs_read < 32768u ? static_cast<uint32_t>(max_nfs_read) : 32768u;
            if (maxcount < 1024u) maxcount = 1024u;
            if (rpc_buf_cap > 0u && maxcount > rpc_buf_cap) maxcount = static_cast<uint32_t>(rpc_buf_cap);
            const uint32_t dircount = maxcount / 2u;
            enc.put_u32(dircount);      // dircount
            enc.put_u32(maxcount);      // maxcount
            enc.put_u32(1u);            // attr_request: one word
            enc.put_u32(kFattrTypeBit | kFattrRdattrErrorBit);

            XdrDec dec(nullptr, 0);
            uint32_t cst = 1, nres = 0;
            if (!call_compound(ring, enc, dec, &cst, &nres)) return false;
            if (!parse_sequence(dec) || cst != kNfs4Ok) return false;
            if (dec.get_u32() != kOpPutFh || dec.get_u32() != kNfs4Ok) return false;
            if (dec.get_u32() != kOpReadDir || dec.get_u32() != kNfs4Ok) return false;
            dec.get_fixed(cookieverf, 8);

            bool got_entry = false;
            while (dec.ok && dec.get_u32() != 0u) {
                cookie = dec.get_u64();
                char name[abi::kNameMax];
                const uint32_t nlen = dec.get_opaque(name, sizeof(name));
                const uint32_t bmlen = dec.get_u32();
                if (!dec.ok || bmlen > 16u) return false;
                uint32_t attrs = 0;
                for (uint32_t i = 0; i < bmlen && dec.ok; ++i) attrs |= dec.get_u32() & (i ? 0u : ~0u);
                uint8_t type[4]{};
                dec.get_opaque(type, sizeof(type));
                const bool is_dir = (attrs & kFattrTypeBit) != 0 && abi::rd_be32(type) == kNf4Dir;
                if (!dec.ok) return false;
                got_entry = true;
                if (nlen <= sizeof(name)) out.add(name, nlen, is_dir); // no path can name a longer one
            }
            const bool eof = dec.get_u32() != 0u;
            if (!dec.ok || (!eof && !got_entry)) return false;
            if (eof) return true;
        }
        return false;
    }

    // Why an operation on a path failed. last_status has to be 0 before it.
    int32_t path_error() const {
        switch (last_status) {
        case kNfs4ErrExist: return abi::kErrExists;
        case kNfs4ErrNotDir: return abi::kErrNotDir;
        case kNfs4ErrNotEmpty: return abi::kErrNotEmpty;
        case kNfs4ErrInval: return abi::kErrInval;
        case kNfs4ErrPerm:
        case kNfs4ErrAccess:
        case kNfs4ErrRoFs: return abi::kErrPerm;
        case kNfs4ErrDelay:
        case kNfs4ErrGrace: return abi::kErrBusy;
        default: return abi::kErrNoEnt;
        }
    }

    bool mkdir_at(abi::IoRing& ring, const NfsFh& dir_fh, const char* name, size_t nlen) {
        if (!mounted) return false;
        XdrEnc enc = begin_compound(3u);
        put_sequence(enc);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(dir_fh.data, dir_fh.len);
        enc.put_u32(kOpCreate);
        enc.put_u32(kNf4Dir);
        enc.put_str(name, nlen);
        enc.put_u32(2u); // attrmask 2 words
        enc.put_u32(0u);
        enc.put_u32(kFattrModeBit);
        enc.put_u32(4u);
        enc.put_u32(0755u);

        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        if (!call_compound(ring, enc, dec, &cst, &nres)) return false;
        return parse_sequence(dec) && cst == kNfs4Ok;
    }

    bool remove_at(abi::IoRing& ring, const NfsFh& dir_fh, const char* name, size_t nlen) {
        if (!mounted) return false;
        XdrEnc enc = begin_compound(3u);
        put_sequence(enc);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(dir_fh.data, dir_fh.len);
        enc.put_u32(kOpRemove);
        enc.put_str(name, nlen);

        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        if (!call_compound(ring, enc, dec, &cst, &nres)) return false;
        return parse_sequence(dec) && cst == kNfs4Ok;
    }

    bool rename_at(abi::IoRing& ring, const NfsFh& src_dir, const char* old_n, size_t olen,
                   const NfsFh& dst_dir, const char* new_n, size_t nlen) {
        if (!mounted) return false;
        XdrEnc enc = begin_compound(5u);
        put_sequence(enc);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(src_dir.data, src_dir.len);
        enc.put_u32(kOpSaveFh);
        enc.put_u32(kOpPutFh);
        enc.put_opaque(dst_dir.data, dst_dir.len);
        enc.put_u32(kOpRename);
        enc.put_str(old_n, olen);
        enc.put_str(new_n, nlen);

        XdrDec dec(nullptr, 0);
        uint32_t cst = 1, nres = 0;
        if (!call_compound(ring, enc, dec, &cst, &nres)) return false;
        return parse_sequence(dec) && cst == kNfs4Ok;
    }
};

// ---------------------------------------------------------------------------
// Open handle table + VFS server loop
// ---------------------------------------------------------------------------

struct OpenFid {
    bool       used = false;
    bool       is_dir = false;
    bool       dirty = false; // written since the last COMMIT
    bool       lost = false;  // by a restart of the server between two writes
    uint64_t   verifier = 0;  // of these writes
    uint64_t   next_read = 0;
    NfsFh      fh{};
    NfsStateId sid{};
};
usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;
NfsClient g_nfs;

uint32_t alloc_fid() {
    const int32_t i = g_fids.free_slot();
    if (i < 0) return 0;
    g_fids[i] = OpenFid{};
    g_fids[i].used = true;
    return static_cast<uint32_t>(i) + 1u;
}

// All writes to f's file, also those by other descriptors, whose own fsync and close tell of an
// error too. Without any there is no COMMIT: servers grant it only to those who may write.
bool sync_file(abi::IoRing& ring, OpenFid& f) {
    const auto same = [&](const OpenFid& o) {
        return o.used && !o.is_dir && o.fh.len == f.fh.len && !__builtin_memcmp(o.fh.data, f.fh.data, f.fh.len);
    };
    bool dirty = false, ok = true;
    for (size_t i = 0; i < g_fids.size(); ++i) dirty = dirty || (same(g_fids[i]) && g_fids[i].dirty);
    uint64_t now = 0;
    const bool done = dirty && g_nfs.commit_file(ring, f.fh, now);
    for (size_t i = 0; i < g_fids.size(); ++i) {
        OpenFid& o = g_fids[i];
        if (!same(o)) continue;
        o.lost = o.lost || (o.dirty && (!done || o.verifier != now));
        o.dirty = false;
        ok = ok && !o.lost;
    }
    f.lost = false; // an error is reported once
    return ok;
}

bool parse_mount_cmd(const char* s, size_t len, char* ip, size_t ip_cap,
                     char* port, size_t port_cap, char* exp_p, size_t exp_cap) {
    // Format: "mount <ip> [port] [export]"
    size_t p = 6;
    while (p < len && s[p] == ' ') ++p;
    size_t n = 0;
    while (p < len && s[p] != ' ' && s[p] != '\n' && s[p] != '\r' && n + 1 < ip_cap) ip[n++] = s[p++];
    ip[n] = '\0';
    if (n == 0) return false;

    while (p < len && s[p] == ' ') ++p;
    n = 0;
    while (p < len && s[p] != ' ' && s[p] != '\n' && s[p] != '\r' && n + 1 < port_cap) port[n++] = s[p++];
    if (n == 0) { port[0] = '2'; port[1] = '0'; port[2] = '4'; port[3] = '9'; port[4] = '\0'; }
    else port[n] = '\0';

    while (p < len && s[p] == ' ') ++p;
    n = 0;
    while (p < len && s[p] != ' ' && s[p] != '\n' && s[p] != '\r' && n + 1 < exp_cap) exp_p[n++] = s[p++];
    if (n == 0) { exp_p[0] = '/'; exp_p[1] = '\0'; }
    else exp_p[n] = '\0';
    return true;
}

void mount_at_boot(abi::IoRing& ring) {
    const usr::MountArgs args(ring);
    if (!args.dev) return;
    const char* start = args.dev;
    const char* path = start;
    while (*path && *path != ':') ++path;
    char ip[32]{};
    if (path == start || path - start >= static_cast<ptrdiff_t>(sizeof(ip)) ||
        *path != ':' || path[1] != '/') {
        usr::KlogLine(ring).s("[nfs-srv] expected nfs=<IPv4>:/export");
        return;
    }
    for (size_t i = 0; start + i < path; ++i) ip[i] = start[i];
    for (uint32_t i = 0; i < 120u; ++i) {
        usr::Vec<char> dhcp;
        if (usr::read_all(ring, "/dev/net/dhcp", dhcp) &&
            starts_with(dhcp.data(), dhcp.size(), "dhcp=OK")) break;
        usr::sleep_ms(ring, 100u);
    }
    // DHCP can finish before the first TCP connection can carry an RPC.
    // Back off only on transport setup failures, never on an NFS rejection.
    bool mounted = g_nfs.mount(ring, ip, "2049", path + 1);
    for (uint32_t delay = 250; !mounted && delay <= 2000; delay *= 2) {
        const char* err = g_nfs.last_err;
        if (!starts_with(err, usr::cstr_len(err), "tx") && !starts_with(err, usr::cstr_len(err), "tcp_conn")) break;
        usr::sleep_ms(ring, delay);
        mounted = g_nfs.mount(ring, ip, "2049", path + 1);
    }
    usr::KlogLine(ring).s(mounted ? "[nfs-srv] mounted " : "[nfs-srv] mount failed: ")
        .s(ip).s(":").s(path + 1);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    static constexpr char kCtlPath[] = "/nfs/ctl";
    static constexpr char kMntPath[] = "/nfs";

    const int32_t ep_ctl = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kCtlPath), sizeof(kCtlPath) - 1, 0, 260));
    abi::Sqe mnt_sq = usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kMntPath), sizeof(kMntPath) - 1,
        abi::kServePrefix | abi::kServeBatch | abi::kServeFiles | abi::kServeFileControl, 261);
    usr::set_serve_fstype(mnt_sq, "nfs4");
    const int32_t ep_mnt = usr::ring_call(ring, mnt_sq);

    mount_at_boot(ring);
    abi::IpcMsg msg{}, next{};
    bool queued = false, has_reply = false;
    abi::Sqe reply{};
    for (;;) {
        if (queued) {
            // Write gathering has already taken the next message off the queue.
            usr::ring_call(ring, reply);
            has_reply = false;
            msg = next;
            queued = false;
        } else {
            const int32_t r = usr::ipc_reply_and_recv(ring, abi::kIpcRecvAny, &msg, has_reply ? &reply : nullptr);
            has_reply = false;
            if (r <= 0) continue;
        }

        const int32_t ep = static_cast<int32_t>(msg.reserved & 0xFFFFu);
        const uint32_t op = msg.op;
        int32_t reply_status = abi::kErrOk;
        reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, 0, 263);
        if (g_nfs.cur_uid != msg.client_uid || g_nfs.cur_gid != msg.client_gid) g_nfs.ra_invalidate();
        g_nfs.cur_uid = msg.client_uid;
        g_nfs.cur_gid = msg.client_gid;

        // In a batched open/read-or-write/close the kernel sends the later
        // requests before it knows the fid returned by the open.
        const bool linked = (msg.reserved & abi::kIpcFlagLink) != 0;
        const bool last_fid = (msg.reserved & abi::kIpcFlagLastFid) != 0;
        usr::ClientChain* chain = nullptr;
        if (linked || last_fid) {
            chain = g_chains.get(msg.client_id);
            if (!chain) { reply_status = abi::kErrNoMem; goto send_reply; }
            if (last_fid) msg.fid = chain->fid;
            // Skip work after the first error, but still release an open fid.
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
                    // labels, 16 numbers of up to 20 digits, the address, export and error strings
                    char out[256 + 16 * 20 + sizeof(g_nfs.owner) + sizeof(g_nfs.server_ip) + sizeof(g_nfs.server_port) + sizeof(g_nfs.export_path)];
                    size_t p = usr::fmt_buf(out, "mounted=%u", g_nfs.mounted ? 1u : 0u);
                    if (g_nfs.mounted) {
                        p = usr::fmt_append(out, p, " server=%s:%s export=%s",
                                            g_nfs.server_ip, g_nfs.server_port, g_nfs.export_path);
                    }
                    p = usr::fmt_append(
                        out, p,
                        " rpcs=%u rahit=%u rafill=%u txsleep=%u rxsleep=%u wr=%u wrmax=%u wrinval=%u maxwr=%u"
                        " tcpshm=%u srvreq=%u srvresp=%u wrlast=%u wrsent=%u owner=%s recov=%u recov_st=%u"
                        " prefetch=%u merged=%u stale=%u delays=%u err=%s st=%u\n",
                        g_nfs.rpc_count, g_nfs.ra_hits, g_nfs.ra_fills, g_nfs.tx_sleeps, g_nfs.rx_sleeps,
                        g_nfs.wr_calls, g_nfs.wr_max, g_nfs.wr_inval, static_cast<unsigned>(g_nfs.max_nfs_write),
                        g_tcp_shm_bytes, g_nfs.srv_max_req, g_nfs.srv_max_resp, static_cast<unsigned>(g_nfs.wr_last),
                        g_nfs.wr_sent, g_nfs.owner, g_nfs.recoveries, g_nfs.recov_status,
                        g_nfs.prefetched, g_nfs.merged, g_nfs.stale_replies, g_nfs.delays, g_nfs.last_err, g_nfs.last_status);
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
                if (starts_with(src, wlen, "mount ")) {
                    char ip[32]{}, port[12]{}, exp_p[64]{};
                    g_fids.close_all();
                    if (parse_mount_cmd(src, wlen, ip, sizeof(ip), port, sizeof(port), exp_p, sizeof(exp_p)) &&
                        g_nfs.mount(ring, ip, port, exp_p)) {
                        reply_status = static_cast<int32_t>(wlen);
                    } else {
                        reply_status = abi::kErrInval;
                    }
                } else if (starts_with(src, wlen, "umount")) {
                    g_nfs.close_tcp(ring);
                    g_fids.close_all();
                    reply_status = static_cast<int32_t>(wlen);
                } else {
                    reply_status = abi::kErrInval;
                }
            } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
                reply_status = abi::kErrInval;
            }
            goto send_reply;
        }

        if (ep != ep_mnt || !g_nfs.mounted) {
            if (ep == ep_mnt && op == static_cast<uint32_t>(abi::OpCode::kClose) &&
                g_fids.open(msg.fid)) {
                g_fids.close(msg.fid);
                reply_status = abi::kErrOk;
            } else {
                reply_status = abi::kErrNoEnt;
            }
            goto send_reply;
        }

        if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            usr::IpcPathView pv(ring, msg);
            if (!pv.ok()) { reply_status = abi::kErrInval; goto send_reply; }
            const char* pdata = pv.data();
            const size_t plen = pv.len();
            const uint32_t fid = alloc_fid();
            if (fid == 0) { reply_status = abi::kErrNoMem; goto send_reply; }
            OpenFid& f = g_fids[fid - 1];
            if (plen == 0 || (plen == 1u && pdata[0] == '.')) {
                f.is_dir = true;
                f.fh = g_nfs.root_fh;
                reply_status = static_cast<int32_t>(fid);
            } else {
                g_nfs.last_status = 0;
                uint32_t ftype = kNf4Reg;
                NfsFh fh{};
                NfsFh dir_fh{};
                const bool exists = g_nfs.lookup_path(ring, pdata, plen, &fh, &ftype, nullptr, nullptr, &dir_fh);
                if (exists && abi::must_create(msg.file_offset)) {
                    f.used = false;
                    reply_status = abi::kErrExists;
                } else if (exists && ftype == kNf4Dir) {
                    f.is_dir = true;
                    f.fh = fh;
                    reply_status = static_cast<int32_t>(fid);
                } else {
                    const char* par = nullptr; const char* leaf = nullptr;
                    size_t parl = 0, leafl = 0;
                    if (!split_parent(pdata, plen, &par, &parl, &leaf, &leafl) ||
                        (!dir_fh.len && !g_nfs.lookup_path(ring, par, parl, &dir_fh, nullptr, nullptr)) ||
                        !g_nfs.open_file(ring, dir_fh, leaf, leafl, msg.file_offset, fid, &f.fh, &f.sid)) {
                        f.used = false;
                        reply_status = g_nfs.path_error();
                    } else {
                        f.is_dir = false;
                        reply_status = static_cast<int32_t>(fid);
                    }
                }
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
                    OpenFid& f = g_fids[fid - 1];
                    if (f.is_dir) {
                        reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                            return g_nfs.readdir_list(ring, f.fh, out) ? abi::kErrOk : abi::kErrIo;
                        });
                    } else {
                        int32_t n = 0;
                        char* out = dst + msg.shm_offset;
                        const uint32_t want = msg.len;
                        const bool sequential = msg.file_offset && msg.file_offset == f.next_read;
                        // Serve from 64 KiB read-ahead buffer if present; fill ahead on small reads
                        if (want > 0u && want < g_nfs.max_nfs_read && g_nfs.ensure_ra_buf(ring)) {
                            uint32_t done = 0;
                            while (done < want) {
                                const uint64_t pos = msg.file_offset + done;
                                if (g_nfs.ra_fid == fid && pos >= g_nfs.ra_off && pos < g_nfs.ra_off + g_nfs.ra_len) {
                                    const uint32_t avail = static_cast<uint32_t>((g_nfs.ra_off + g_nfs.ra_len) - pos);
                                    const uint32_t take = (want - done < avail) ? (want - done) : avail;
                                    nfs_fast_copy(reinterpret_cast<uint8_t*>(out + done),
                                                  g_nfs.ra_buf + (pos - g_nfs.ra_off), take);
                                    done += take;
                                    ++g_nfs.ra_hits;
                                    if (done < want && g_nfs.ra_eof && pos + take == g_nfs.ra_off + g_nfs.ra_len) break;
                                    continue;
                                }
                                if (g_nfs.ra_fid == fid && g_nfs.ra_eof && pos == g_nfs.ra_off + g_nfs.ra_len) {
                                    if (!done) g_nfs.ra_invalidate(fid); // the file may have grown at the next read
                                    break;
                                }
                                const uint32_t fetch = (g_nfs.ra_cap < g_nfs.max_nfs_read)
                                                           ? g_nfs.ra_cap
                                                           : static_cast<uint32_t>(g_nfs.max_nfs_read);
                                const int32_t got = g_nfs.read_file(ring, fid, f.fh, f.sid, pos, fetch,
                                                                    reinterpret_cast<char*>(g_nfs.ra_buf));
                                if (got < 0) {
                                    n = (done > 0u) ? static_cast<int32_t>(done) : got;
                                    goto read_done;
                                }
                                ++g_nfs.ra_fills;
                                g_nfs.ra_fid = fid;
                                g_nfs.ra_off = pos;
                                g_nfs.ra_len = static_cast<uint32_t>(got);
                                g_nfs.ra_eof = g_nfs.read_eof;
                                if (sequential && !g_nfs.ra_eof && got == static_cast<int32_t>(fetch))
                                    g_nfs.prefetch(ring, fid, f.fh, f.sid, pos + fetch);
                                if (got == 0) break;
                            }
                            n = static_cast<int32_t>(done);
                        } else {
                            n = g_nfs.read_file(ring, fid, f.fh, f.sid, msg.file_offset, want, out);
                            if (sequential && n > 0 && !g_nfs.read_eof && static_cast<size_t>(n) == g_nfs.max_nfs_read)
                                g_nfs.prefetch(ring, fid, f.fh, f.sid, msg.file_offset + n);
                        }
                    read_done:
                        f.next_read = n > 0 ? msg.file_offset + n : 0;
                        if (n >= 0 && dst && static_cast<uint32_t>(n) < msg.len) {
                            dst[msg.shm_offset + static_cast<uint32_t>(n)] = '\0';
                        }
                        reply_status = n;
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            const uint32_t fid = msg.fid;
            if (!g_fids.open(fid) || g_fids[fid - 1].is_dir) {
                reply_status = abi::kErrBadFd;
            } else {
                const char* src = msg.data;
                size_t wlen = msg.len;
                ++g_nfs.wr_calls;
                if (msg.len > g_nfs.wr_max) g_nfs.wr_max = msg.len;
                if (msg.shm_id != 0) {
                    const char* cbuf = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
                    if (!cbuf) { ++g_nfs.wr_inval; reply_status = abi::kErrInval; goto send_reply; }
                    src = cbuf + msg.shm_offset;
                } else if (wlen > sizeof(msg.data)) {
                    wlen = sizeof(msg.data);
                }
                uint64_t at = msg.file_offset;
                if ((msg.reserved & abi::kIpcFlagAppend) && !g_nfs.getattr(ring, g_fids[fid - 1].fh, nullptr, &at)) {
                    reply_status = abi::kErrIo;
                    goto send_reply;
                }
                // Only gather already queued, independent writes into the same
                // shared window. No successful completion before the server reply.
                struct Piece { uint32_t id, len; };
                Piece pieces[16]{{msg.req_id, msg.len}};
                unsigned count = 1;
                while (count < 16 && msg.shm_id && msg.len && wlen < g_nfs.max_nfs_write &&
                       msg.reserved == static_cast<uint32_t>(ep_mnt) &&
                       map_client_shm(ring, msg.shm_id, msg.shm_offset, wlen + 1)) {
                    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
                            reinterpret_cast<uintptr_t>(&next), sizeof(next), abi::kIpcRecvNoWait, 262)) <= 0) break;
                    queued = true;
                    if (next.op != op || next.reserved != msg.reserved || next.client_id != msg.client_id ||
                        next.client_uid != msg.client_uid || next.client_gid != msg.client_gid || next.fid != fid ||
                        next.shm_id != msg.shm_id || next.shm_offset != msg.shm_offset + wlen ||
                        at + wlen < at || next.file_offset != at + wlen || !next.len ||
                        next.len > g_nfs.max_nfs_write - wlen ||
                        !map_client_shm(ring, msg.shm_id, msg.shm_offset, wlen + next.len)) break;
                    queued = false;
                    pieces[count++] = {next.req_id, next.len};
                    wlen += next.len;
                    ++g_nfs.merged;
                    ++g_nfs.wr_calls;
                }
                g_nfs.ra_invalidate();
                reply_status = g_nfs.write_file(ring, g_fids[fid - 1].fh, g_fids[fid - 1].sid,
                                                at, src, static_cast<uint32_t>(wlen));
                g_nfs.wr_last = reply_status;
                if (OpenFid& f = g_fids[fid - 1]; reply_status > 0) {
                    f.lost = f.lost || (f.dirty && f.verifier != g_nfs.write_verifier);
                    f.verifier = g_nfs.write_verifier;
                    if (g_nfs.write_committed != 2u) f.dirty = true;
                }
                if (count > 1) {
                    int32_t left = reply_status;
                    for (unsigned i = 0; i < count; ++i) {
                        const int32_t len = static_cast<int32_t>(pieces[i].len);
                        const int32_t part = left < len ? left : len;
                        if (left > 0) left -= part;
                        if (!i) reply_status = part;
                        else usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, pieces[i].id, 0, 0,
                                                               static_cast<uint32_t>(part), 263));
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFtruncate)) {
            if (!g_fids.open(msg.fid)) reply_status = abi::kErrBadFd;
            else if (const OpenFid& f = g_fids[msg.fid - 1u]; f.is_dir || !g_nfs.setattr_size(ring, f.fh, f.sid, msg.file_offset)) reply_status = abi::kErrInval;
            else g_nfs.ra_invalidate();
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFileControl)) {
            if (static_cast<uint32_t>(msg.file_offset) != static_cast<uint32_t>(abi::FileControl::kSync)) {
                reply_status = abi::kErrNotImpl;
            } else if (!g_fids.open(msg.fid)) {
                reply_status = abi::kErrBadFd;
            } else if (OpenFid& f = g_fids[msg.fid - 1]; !f.is_dir && !sync_file(ring, f)) {
                reply_status = abi::kErrIo;
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            const uint32_t fid = msg.fid;
            if (g_fids.open(fid)) {
                g_nfs.ra_invalidate(fid);
                const OpenFid& f = g_fids[fid - 1];
                if (!f.is_dir && (!g_nfs.close_file(ring, f.fh, f.sid, f.dirty ? &f.verifier : nullptr) || f.lost)) reply_status = abi::kErrIo;
                g_fids.close(fid);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            NfsClient::StatAttrs attrs;
            usr::IpcPathView pv(ring, msg);
            attrs.mask |= kFattrModeBit;
            uint32_t ftype = kNf4Reg;
            attrs.mask |= kFattrMtimeBit;
            uint64_t fsize = 0;
            const bool found = msg.fid != 0 ? g_fids.open(msg.fid) && g_nfs.getattr(ring, g_fids[msg.fid - 1].fh, &ftype, &fsize, &attrs)
                                            : pv.ok() && g_nfs.lookup_path(ring, pv.data(), pv.len(), nullptr, &ftype, &fsize, &attrs);
            if (!found) {
                reply_status = abi::kErrNoEnt;
            } else {
                usr::StatReply stat;
                const bool is_dir = ftype == kNf4Dir;
                if (attrs.mask & kFattrModeBit) stat.permissions(attrs.values.get_u32());
                if (attrs.mask & kFattrMtimeBit) {
                    const uint64_t sec = attrs.values.get_u64();
                    stat.modified(sec, attrs.values.get_u32());
                }
                if (!attrs.values.ok || stat.nsec >= 1000000000u) { reply_status = abi::kErrIo; goto send_reply; }
                reply_status = stat.status(is_dir ? 2u : 1u, is_dir ? 0u : fsize);
                stat.put(reply);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir)) {
            usr::IpcPathView pv(ring, msg);
            const char* par = nullptr; const char* leaf = nullptr;
            size_t parl = 0, leafl = 0;
            NfsFh dir_fh{};
            g_nfs.last_status = 0;
            if (!pv.ok()) {
                reply_status = abi::kErrInval;
            } else if (!split_parent(pv.data(), pv.len(), &par, &parl, &leaf, &leafl) ||
                       !g_nfs.lookup_path(ring, par, parl, &dir_fh, nullptr, nullptr) ||
                       !g_nfs.mkdir_at(ring, dir_fh, leaf, leafl)) {
                reply_status = g_nfs.path_error();
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kUnlink)) {
            usr::IpcPathView pv(ring, msg);
            const char* par = nullptr; const char* leaf = nullptr;
            size_t parl = 0, leafl = 0;
            NfsFh dir_fh{}, fh{};
            uint32_t type = kNf4Dir;
            g_nfs.last_status = 0;
            if (!pv.ok()) {
                reply_status = abi::kErrInval;
            } else if (!split_parent(pv.data(), pv.len(), &par, &parl, &leaf, &leafl) ||
                       ((msg.file_offset & abi::kUnlinkDir) != 0 && !g_nfs.lookup_path(ring, pv.data(), pv.len(), &fh, &type, nullptr))) {
                reply_status = g_nfs.path_error();
            } else if (type != kNf4Dir) {
                reply_status = abi::kErrNotDir;
            } else if (!g_nfs.lookup_path(ring, par, parl, &dir_fh, nullptr, nullptr) || !g_nfs.remove_at(ring, dir_fh, leaf, leafl)) {
                reply_status = g_nfs.path_error();
            } else {
                g_nfs.ra_invalidate();
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRename)) {
            usr::IpcRenamePaths rp(ring, msg);
            if (!rp.ok()) {
                reply_status = abi::kErrInval;
            } else {
                const char* src = rp.src();
                const size_t slen = rp.slen();
                const char* dst = rp.dst();
                const size_t dlen = rp.dlen();
                const char* sp = nullptr; const char* sl = nullptr;
                const char* dp = nullptr; const char* dl = nullptr;
                size_t spl = 0, sll = 0, dpl = 0, dll = 0;
                NfsFh sdir{}, ddir{};
                g_nfs.last_status = 0;
                if (!split_parent(src, slen, &sp, &spl, &sl, &sll) ||
                    !split_parent(dst, dlen, &dp, &dpl, &dl, &dll) ||
                    !g_nfs.lookup_path(ring, sp, spl, &sdir, nullptr, nullptr) ||
                    !g_nfs.lookup_path(ring, dp, dpl, &ddir, nullptr, nullptr) ||
                    !g_nfs.rename_at(ring, sdir, sl, sll, ddir, dl, dll)) {
                    reply_status = g_nfs.path_error();
                } else {
                    g_nfs.ra_invalidate();
                }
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
        has_reply = true;
    }
}
