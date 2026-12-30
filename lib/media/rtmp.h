// Generic zero-dependency RTMP 1.0 / RTMPS live streaming publisher & protocol engine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/types.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#if defined(__linux__) && __STDC_HOSTED__
#include <arpa/inet.h>
#include <cerrno>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#endif

namespace media {

// ============================================================================
// 1. Adobe AMF0 Encoder & Decoder
// ============================================================================

namespace amf0 {

enum class Type : uint8_t {
    Number      = 0x00,
    Boolean     = 0x01,
    String      = 0x02,
    Object      = 0x03,
    Null        = 0x05,
    Undefined   = 0x06,
    Reference   = 0x07,
    EcmaArray   = 0x08,
    ObjectEnd   = 0x09,
    StrictArray = 0x0A,
    Date        = 0x0B,
    LongString  = 0x0C,
};

struct Prop;

struct Value {
    Type type = Type::Null;
    double num = 0.0;
    bool flag = false;
    std::string str;
    std::vector<Prop> props;  // Object / EcmaArray
    std::vector<Value> items; // StrictArray

    Value();
    Value(const Value&);
    Value(Value&&) noexcept;
    Value& operator=(const Value&);
    Value& operator=(Value&&) noexcept;
    ~Value();

    bool is_number() const { return type == Type::Number; }
    bool is_boolean() const { return type == Type::Boolean; }
    bool is_string() const { return type == Type::String || type == Type::LongString; }
    bool is_object() const { return type == Type::Object; }
    bool is_ecma_array() const { return type == Type::EcmaArray; }
    bool is_object_like() const { return type == Type::Object || type == Type::EcmaArray; }
    bool is_null() const { return type == Type::Null; }
    bool is_undefined() const { return type == Type::Undefined; }
    bool is_strict_array() const { return type == Type::StrictArray; }

    const Value* find(std::string_view key) const;

    std::string_view get_string(std::string_view key, std::string_view def = {}) const {
        const Value* v = find(key);
        return (v && v->is_string()) ? std::string_view(v->str) : def;
    }

    double get_number(std::string_view key, double def = 0.0) const {
        const Value* v = find(key);
        return (v && v->is_number()) ? v->num : def;
    }

    bool get_bool(std::string_view key, bool def = false) const {
        const Value* v = find(key);
        return (v && v->is_boolean()) ? v->flag : def;
    }
};

struct Prop {
    std::string first;
    Value second;
};

inline Value::Value() = default;
inline Value::Value(const Value&) = default;
inline Value::Value(Value&&) noexcept = default;
inline Value& Value::operator=(const Value&) = default;
inline Value& Value::operator=(Value&&) noexcept = default;
inline Value::~Value() = default;

inline const Value* Value::find(std::string_view key) const {
    if (!is_object_like()) return nullptr;
    for (const auto& kv : props) {
        if (kv.first == key) return &kv.second;
    }
    return nullptr;
}

inline Value number(double d) {
    Value v;
    v.type = Type::Number;
    v.num = d;
    return v;
}

inline Value boolean(bool b) {
    Value v;
    v.type = Type::Boolean;
    v.flag = b;
    return v;
}

inline Value string(std::string s) {
    Value v;
    v.type = (s.size() > 0xFFFFu) ? Type::LongString : Type::String;
    v.str = std::move(s);
    return v;
}

inline Value null() {
    Value v;
    v.type = Type::Null;
    return v;
}

inline Value undefined() {
    Value v;
    v.type = Type::Undefined;
    return v;
}

inline Value object(std::vector<Prop> props = {}) {
    Value v;
    v.type = Type::Object;
    v.props = std::move(props);
    return v;
}

inline Value ecma_array(std::vector<Prop> props = {}) {
    Value v;
    v.type = Type::EcmaArray;
    v.props = std::move(props);
    return v;
}

inline Value strict_array(std::vector<Value> items = {}) {
    Value v;
    v.type = Type::StrictArray;
    v.items = std::move(items);
    return v;
}

namespace detail {

inline void append_be16(std::vector<uint8_t>& out, uint16_t v) {
    uint8_t buf[2];
    abi::wr_be16(buf, v);
    out.insert(out.end(), buf, buf + 2);
}

inline void append_be32(std::vector<uint8_t>& out, uint32_t v) {
    uint8_t buf[4];
    abi::wr_be32(buf, v);
    out.insert(out.end(), buf, buf + 4);
}

inline void append_be64(std::vector<uint8_t>& out, uint64_t v) {
    uint8_t buf[8];
    abi::wr_be64(buf, v);
    out.insert(out.end(), buf, buf + 8);
}

inline void append_utf8_key(std::vector<uint8_t>& out, const std::string& key) {
    uint16_t klen = static_cast<uint16_t>(std::min<size_t>(key.size(), 0xFFFFu));
    append_be16(out, klen);
    if (klen > 0) {
        const auto* p = reinterpret_cast<const uint8_t*>(key.data());
        out.insert(out.end(), p, p + klen);
    }
}

constexpr int kMaxDepth = 32;
constexpr size_t kMaxContainerItems = 65536;

} // namespace detail

inline void encode(const Value& v, std::vector<uint8_t>& out) {
    switch (v.type) {
    case Type::Number: {
        out.push_back(static_cast<uint8_t>(Type::Number));
        uint64_t bits = 0;
        std::memcpy(&bits, &v.num, sizeof(bits));
        detail::append_be64(out, bits);
        break;
    }
    case Type::Boolean: {
        out.push_back(static_cast<uint8_t>(Type::Boolean));
        out.push_back(v.flag ? 1u : 0u);
        break;
    }
    case Type::String:
    case Type::LongString: {
        if (v.str.size() <= 0xFFFFu) {
            out.push_back(static_cast<uint8_t>(Type::String));
            uint16_t slen = static_cast<uint16_t>(v.str.size());
            detail::append_be16(out, slen);
            if (slen > 0) {
                const auto* p = reinterpret_cast<const uint8_t*>(v.str.data());
                out.insert(out.end(), p, p + slen);
            }
        } else {
            out.push_back(static_cast<uint8_t>(Type::LongString));
            uint32_t slen = static_cast<uint32_t>(
                std::min<size_t>(v.str.size(), 0xFFFFFFFFu));
            detail::append_be32(out, slen);
            if (slen > 0) {
                const auto* p = reinterpret_cast<const uint8_t*>(v.str.data());
                out.insert(out.end(), p, p + slen);
            }
        }
        break;
    }
    case Type::Object: {
        out.push_back(static_cast<uint8_t>(Type::Object));
        for (const auto& kv : v.props) {
            detail::append_utf8_key(out, kv.first);
            encode(kv.second, out);
        }
        out.push_back(0x00u);
        out.push_back(0x00u);
        out.push_back(static_cast<uint8_t>(Type::ObjectEnd));
        break;
    }
    case Type::EcmaArray: {
        out.push_back(static_cast<uint8_t>(Type::EcmaArray));
        uint32_t count = static_cast<uint32_t>(
            std::min<size_t>(v.props.size(), 0xFFFFFFFFu));
        detail::append_be32(out, count);
        for (const auto& kv : v.props) {
            detail::append_utf8_key(out, kv.first);
            encode(kv.second, out);
        }
        out.push_back(0x00u);
        out.push_back(0x00u);
        out.push_back(static_cast<uint8_t>(Type::ObjectEnd));
        break;
    }
    case Type::StrictArray: {
        out.push_back(static_cast<uint8_t>(Type::StrictArray));
        uint32_t count = static_cast<uint32_t>(
            std::min<size_t>(v.items.size(), 0xFFFFFFFFu));
        detail::append_be32(out, count);
        for (const auto& item : v.items) {
            encode(item, out);
        }
        break;
    }
    case Type::Undefined: {
        out.push_back(static_cast<uint8_t>(Type::Undefined));
        break;
    }
    case Type::Null:
    default: {
        out.push_back(static_cast<uint8_t>(Type::Null));
        break;
    }
    }
}

inline std::vector<uint8_t> encode(const Value& v) {
    std::vector<uint8_t> out;
    encode(v, out);
    return out;
}

inline std::vector<uint8_t> encode_values(const std::vector<Value>& values) {
    std::vector<uint8_t> out;
    for (const auto& v : values) {
        encode(v, out);
    }
    return out;
}

inline bool decode(ByteReader& r, Value& out, int depth = 0) {
    if (depth > detail::kMaxDepth) return false;
    uint8_t marker = 0;
    if (!r.read_u8(marker)) return false;

    out = Value{};
    switch (static_cast<Type>(marker)) {
    case Type::Number: {
        uint64_t bits = 0;
        if (!r.read_be64(bits)) return false;
        out.type = Type::Number;
        std::memcpy(&out.num, &bits, sizeof(out.num));
        return true;
    }
    case Type::Boolean: {
        uint8_t b = 0;
        if (!r.read_u8(b)) return false;
        out.type = Type::Boolean;
        out.flag = (b != 0);
        return true;
    }
    case Type::String: {
        uint16_t slen = 0;
        if (!r.read_be16(slen)) return false;
        if (r.remaining() < slen) return false;
        out.type = Type::String;
        out.str.resize(slen);
        if (slen > 0 && !r.read_bytes(reinterpret_cast<uint8_t*>(out.str.data()), slen))
            return false;
        return true;
    }
    case Type::LongString: {
        uint32_t slen = 0;
        if (!r.read_be32(slen)) return false;
        if (r.remaining() < slen) return false;
        out.type = Type::LongString;
        out.str.resize(slen);
        if (slen > 0 && !r.read_bytes(reinterpret_cast<uint8_t*>(out.str.data()), slen))
            return false;
        return true;
    }
    case Type::Null: {
        out.type = Type::Null;
        return true;
    }
    case Type::Undefined: {
        out.type = Type::Undefined;
        return true;
    }
    case Type::Reference: {
        uint16_t idx = 0;
        if (!r.read_be16(idx)) return false;
        out.type = Type::Null;
        return true;
    }
    case Type::Date: {
        uint64_t bits = 0;
        uint16_t tz = 0;
        if (!r.read_be64(bits) || !r.read_be16(tz)) return false;
        out.type = Type::Number;
        std::memcpy(&out.num, &bits, sizeof(out.num));
        return true;
    }
    case Type::Object:
    case Type::EcmaArray: {
        const bool is_ecma = (static_cast<Type>(marker) == Type::EcmaArray);
        if (is_ecma) {
            uint32_t approx_count = 0;
            if (!r.read_be32(approx_count)) return false;
            (void)approx_count;
        }
        out.type = is_ecma ? Type::EcmaArray : Type::Object;
        while (out.props.size() < detail::kMaxContainerItems) {
            uint16_t klen = 0;
            if (!r.read_be16(klen)) return false;
            if (klen == 0) {
                uint8_t end_marker = 0;
                if (!r.read_u8(end_marker)) return false;
                if (end_marker == static_cast<uint8_t>(Type::ObjectEnd)) return true;
                return false;
            }
            if (r.remaining() < klen) return false;
            std::string key(klen, '\0');
            if (!r.read_bytes(reinterpret_cast<uint8_t*>(key.data()), klen)) return false;
            Value val;
            if (!decode(r, val, depth + 1)) return false;
            out.props.emplace_back(std::move(key), std::move(val));
        }
        return false;
    }
    case Type::StrictArray: {
        uint32_t count = 0;
        if (!r.read_be32(count)) return false;
        if (count > detail::kMaxContainerItems || count > r.remaining()) return false;
        out.type = Type::StrictArray;
        out.items.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            Value item;
            if (!decode(r, item, depth + 1)) return false;
            out.items.push_back(std::move(item));
        }
        return true;
    }
    default:
        return false;
    }
}

inline bool decode(const uint8_t* data, size_t len, Value& out, size_t* consumed = nullptr) {
    if (!data && len > 0) return false;
    ByteReader r(data, len);
    if (!decode(r, out, 0)) return false;
    if (consumed) *consumed = r.pos();
    return true;
}

inline bool decode_all(const uint8_t* data, size_t len, std::vector<Value>& out) {
    out.clear();
    if (!data && len > 0) return false;
    ByteReader r(data, len);
    while (!r.eof()) {
        Value v;
        if (!decode(r, v, 0)) return false;
        out.push_back(std::move(v));
    }
    return true;
}

} // namespace amf0

// ============================================================================
// 2. RTMP / RTMPS URL Parser
// ============================================================================

struct RtmpUrl {
    bool        tls = false;
    std::string scheme;     // "rtmp" or "rtmps"
    std::string host;
    uint16_t    port = 1935;
    std::string app;        // e.g. "live2" (YouTube), "app" (Twitch)
    std::string stream_key; // e.g. "<key>" (may be empty if not in URL)
    std::string tc_url;     // e.g. "rtmp://a.rtmp.youtube.com/live2"

    bool valid() const {
        return !scheme.empty() && !host.empty() && port != 0 && !app.empty() && !tc_url.empty();
    }

    static bool parse(std::string_view url, RtmpUrl& out) {
        out = RtmpUrl{};
        auto ieq = [](std::string_view a, std::string_view b) -> bool {
            if (a.size() != b.size()) return false;
            for (size_t i = 0; i < a.size(); ++i) {
                char ca = a[i];
                char cb = b[i];
                if (ca >= 'A' && ca <= 'Z') ca = static_cast<char>(ca + ('a' - 'A'));
                if (cb >= 'A' && cb <= 'Z') cb = static_cast<char>(cb + ('a' - 'A'));
                if (ca != cb) return false;
            }
            return true;
        };

        size_t pos = 0;
        if (url.size() >= 8 && ieq(url.substr(0, 8), "rtmps://")) {
            out.tls = true;
            out.scheme = "rtmps";
            out.port = 443;
            pos = 8;
        } else if (url.size() >= 7 && ieq(url.substr(0, 7), "rtmp://")) {
            out.tls = false;
            out.scheme = "rtmp";
            out.port = 1935;
            pos = 7;
        } else {
            return false;
        }

        const size_t slash = url.find('/', pos);
        if (slash == std::string_view::npos) return false;

        std::string_view authority = url.substr(pos, slash - pos);
        if (authority.empty()) return false;

        std::string_view host_part;
        std::string_view port_part;
        if (authority.front() == '[') {
            // IPv6 literal: [::1] or [::1]:1935
            size_t close_br = authority.find(']');
            if (close_br == std::string_view::npos || close_br <= 1) return false;
            host_part = authority.substr(1, close_br - 1);
            if (close_br + 1 < authority.size()) {
                if (authority[close_br + 1] != ':') return false;
                port_part = authority.substr(close_br + 2);
                if (port_part.empty()) return false;
            }
        } else {
            size_t colon = authority.rfind(':');
            if (colon != std::string_view::npos) {
                host_part = authority.substr(0, colon);
                port_part = authority.substr(colon + 1);
                if (port_part.empty()) return false;
            } else {
                host_part = authority;
            }
        }

        if (host_part.empty()) return false;
        out.host = std::string(host_part);

        if (!port_part.empty()) {
            uint32_t parsed = 0;
            for (char c : port_part) {
                if (c < '0' || c > '9') return false;
                parsed = parsed * 10u + static_cast<uint32_t>(c - '0');
                if (parsed > 65535u) return false;
            }
            if (parsed == 0) return false;
            out.port = static_cast<uint16_t>(parsed);
        }

        std::string_view rest = url.substr(slash + 1);
        if (rest.empty()) return false;

        size_t next_slash = rest.find('/');
        if (next_slash == std::string_view::npos) {
            out.app = std::string(rest);
            out.stream_key.clear();
        } else {
            out.app = std::string(rest.substr(0, next_slash));
            out.stream_key = std::string(rest.substr(next_slash + 1));
        }

        if (out.app.empty()) return false;

        out.tc_url = out.scheme + "://" + std::string(authority) + "/" + out.app;
        return out.valid();
    }
};

// ============================================================================
// 3. Transport-Agnostic Byte Stream Interface (+ optional POSIX TCP helper)
// ============================================================================

struct RtmpTransport {
    virtual ~RtmpTransport() = default;
    virtual bool write_all(const uint8_t* data, size_t len) = 0;
    virtual bool read_exact(uint8_t* data, size_t len) = 0;
    virtual void close() = 0;
};

#if defined(__linux__) && __STDC_HOSTED__
class PosixTcpRtmpTransport : public RtmpTransport {
public:
    explicit PosixTcpRtmpTransport(int fd = -1) : fd_(fd) {}
    ~PosixTcpRtmpTransport() override { close(); }

    PosixTcpRtmpTransport(const PosixTcpRtmpTransport&) = delete;
    PosixTcpRtmpTransport& operator=(const PosixTcpRtmpTransport&) = delete;

    PosixTcpRtmpTransport(PosixTcpRtmpTransport&& other) noexcept : fd_(other.fd_) {
        other.fd_ = -1;
    }
    PosixTcpRtmpTransport& operator=(PosixTcpRtmpTransport&& other) noexcept {
        if (this != &other) {
            close();
            fd_ = other.fd_;
            other.fd_ = -1;
        }
        return *this;
    }

    bool connect(const std::string& host, uint16_t port, int timeout_ms = 10000) {
        close();
        char port_buf[16];
        size_t p = 0;
        uint32_t v = port;
        char rev[16];
        size_t r = 0;
        do {
            rev[r++] = static_cast<char>('0' + (v % 10u));
            v /= 10u;
        } while (v > 0);
        while (r > 0) port_buf[p++] = rev[--r];
        port_buf[p] = '\0';

        struct addrinfo hints {};
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_STREAM;
        hints.ai_protocol = IPPROTO_TCP;

        struct addrinfo* res = nullptr;
        if (::getaddrinfo(host.c_str(), port_buf, &hints, &res) != 0 || !res) {
            return false;
        }

        int sock = -1;
        for (struct addrinfo* it = res; it != nullptr; it = it->ai_next) {
            sock = ::socket(it->ai_family, it->ai_socktype, it->ai_protocol);
            if (sock < 0) continue;

            int one = 1;
            ::setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

            if (timeout_ms > 0) {
                struct timeval tv {};
                tv.tv_sec = timeout_ms / 1000;
                tv.tv_usec = (timeout_ms % 1000) * 1000;
                ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                ::setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
            }

            if (::connect(sock, it->ai_addr, it->ai_addrlen) == 0) {
                break;
            }
            ::close(sock);
            sock = -1;
        }
        ::freeaddrinfo(res);
        if (sock < 0) return false;
        fd_ = sock;
        return true;
    }

    bool write_all(const uint8_t* data, size_t len) override {
        if (len == 0) return true;
        if (fd_ < 0 || !data) return false;
        size_t sent = 0;
        while (sent < len) {
            ssize_t n = ::send(fd_, data + sent, len - sent, MSG_NOSIGNAL);
            if (n < 0) {
                if (errno == EINTR) continue;
                return false;
            }
            if (n == 0) return false;
            sent += static_cast<size_t>(n);
        }
        return true;
    }

    bool read_exact(uint8_t* data, size_t len) override {
        if (len == 0) return true;
        if (fd_ < 0 || !data) return false;
        size_t got = 0;
        while (got < len) {
            ssize_t n = ::recv(fd_, data + got, len - got, 0);
            if (n < 0) {
                if (errno == EINTR) continue;
                return false;
            }
            if (n == 0) return false;
            got += static_cast<size_t>(n);
        }
        return true;
    }

    void close() override {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    int fd() const { return fd_; }
    bool is_open() const { return fd_ >= 0; }

private:
    int fd_ = -1;
};
#endif // defined(__linux__) && __STDC_HOSTED__

// ============================================================================
// 4. RTMP 1.0 Chunk Stream Multiplexer & Demultiplexer
// ============================================================================

enum class RtmpMsgType : uint8_t {
    SetChunkSize     = 1,
    Abort            = 2,
    Ack              = 3,
    UserControl      = 4,
    WindowAckSize    = 5,
    SetPeerBandwidth = 6,
    Audio            = 8,
    Video            = 9,
    DataAMF3         = 15,
    SharedObjAMF3    = 16,
    CommandAMF3      = 17,
    DataAMF0         = 18,
    SharedObjAMF0    = 19,
    CommandAMF0      = 20,
    Aggregate        = 22,
};

enum class RtmpUserControlEvent : uint16_t {
    StreamBegin      = 0,
    StreamEOF        = 1,
    StreamDry        = 2,
    SetBufferLength  = 3,
    StreamIsRecorded = 4,
    PingRequest      = 6,
    PingResponse     = 7,
};

constexpr uint8_t  kRtmpVersion          = 3;
constexpr size_t   kRtmpHandshakeSize    = 1536;
constexpr uint32_t kRtmpDefaultChunkSize = 128;
constexpr uint32_t kRtmpMaxChunkSize     = 0x7FFFFFFFu;
constexpr uint32_t kRtmpExtendedTsMarker = 0x00FFFFFFu;
constexpr uint32_t kRtmpMaxMsgLength     = 0x00FFFFFFu; // 24-bit message length max

constexpr uint32_t kRtmpCsidProtocol     = 2;
constexpr uint32_t kRtmpCsidCommand      = 3;
constexpr uint32_t kRtmpCsidAudio        = 4;
constexpr uint32_t kRtmpCsidData         = 5;
constexpr uint32_t kRtmpCsidVideo        = 6;

struct RtmpMessage {
    uint32_t             csid = 0;
    uint32_t             timestamp = 0;
    RtmpMsgType          type = RtmpMsgType::CommandAMF0;
    uint32_t             stream_id = 0;
    std::vector<uint8_t> payload;
};

class RtmpChunkStream {
public:
    void reset() {
        in_chunk_size_ = kRtmpDefaultChunkSize;
        out_chunk_size_ = kRtmpDefaultChunkSize;
        peer_window_ack_size_ = 0;
        bytes_received_ = 0;
        bytes_acked_ = 0;
        in_states_.clear();
        out_states_.clear();
    }

    uint32_t in_chunk_size() const { return in_chunk_size_; }
    uint32_t out_chunk_size() const { return out_chunk_size_; }
    void set_in_chunk_size(uint32_t sz) {
        if (sz >= 1 && sz <= kRtmpMaxChunkSize) in_chunk_size_ = sz;
    }
    void set_out_chunk_size(uint32_t sz) {
        if (sz >= 1 && sz <= kRtmpMaxChunkSize) out_chunk_size_ = sz;
    }

    uint32_t bytes_received() const { return bytes_received_; }
    void set_peer_window_ack_size(uint32_t sz) { peer_window_ack_size_ = sz; }
    uint32_t peer_window_ack_size() const { return peer_window_ack_size_; }

    // Write a complete RTMP message, chunked using out_chunk_size_ and header formats 0/1/2/3.
    bool write_message(RtmpTransport& transport,
                       uint32_t csid,
                       uint32_t timestamp,
                       RtmpMsgType type,
                       uint32_t stream_id,
                       const uint8_t* payload,
                       size_t len,
                       bool force_fmt0 = false) {
        if (csid < 2 || csid > 65599) return false;
        if (len > kRtmpMaxMsgLength) return false;
        if (len > 0 && !payload) return false;

        OutState& st = out_states_[csid];

        uint8_t fmt = 0;
        uint32_t ts_val = timestamp;
        uint32_t delta = 0;
        bool has_delta = false;

        if (!force_fmt0 && st.initialized && stream_id == st.stream_id &&
            timestamp >= st.timestamp) {
            delta = timestamp - st.timestamp;
            has_delta = true;
            if (len != st.length || type != st.type) {
                fmt = 1;
                ts_val = delta;
            } else if (!st.has_delta || delta != st.delta || delta >= kRtmpExtendedTsMarker ||
                       st.has_extended_ts) {
                fmt = 2;
                ts_val = delta;
            } else {
                fmt = 3;
                ts_val = delta;
            }
        } else {
            fmt = 0;
            ts_val = timestamp;
        }

        const bool ext_ts = (fmt != 3) && (ts_val >= kRtmpExtendedTsMarker);
        const uint32_t hdr_ts = ext_ts ? kRtmpExtendedTsMarker : ts_val;

        uint8_t hdr[24];
        size_t hpos = encode_basic_header(hdr, fmt, csid);

        if (fmt == 0) {
            wr_be24(hdr + hpos, hdr_ts);
            hpos += 3;
            wr_be24(hdr + hpos, static_cast<uint32_t>(len));
            hpos += 3;
            hdr[hpos++] = static_cast<uint8_t>(type);
            abi::wr_le32(hdr + hpos, stream_id); // RTMP spec: stream_id is little-endian!
            hpos += 4;
        } else if (fmt == 1) {
            wr_be24(hdr + hpos, hdr_ts);
            hpos += 3;
            wr_be24(hdr + hpos, static_cast<uint32_t>(len));
            hpos += 3;
            hdr[hpos++] = static_cast<uint8_t>(type);
        } else if (fmt == 2) {
            wr_be24(hdr + hpos, hdr_ts);
            hpos += 3;
        }

        if (ext_ts) {
            abi::wr_be32(hdr + hpos, ts_val);
            hpos += 4;
        }

        // Update outbound state before emitting chunks
        st.initialized = true;
        st.timestamp = timestamp;
        st.delta = has_delta ? delta : 0;
        st.has_delta = has_delta;
        st.length = static_cast<uint32_t>(len);
        st.type = type;
        st.stream_id = stream_id;
        st.has_extended_ts = ext_ts;

        // First chunk
        size_t first_chunk = std::min<size_t>(len, out_chunk_size_);
        if (!transport.write_all(hdr, hpos)) return false;
        if (first_chunk > 0 && !transport.write_all(payload, first_chunk)) return false;

        // Continuation chunks (fmt 3)
        size_t offset = first_chunk;
        while (offset < len) {
            uint8_t cont[8];
            size_t cpos = encode_basic_header(cont, 3, csid);
            if (ext_ts) {
                abi::wr_be32(cont + cpos, ts_val);
                cpos += 4;
            }
            size_t chunk_len = std::min<size_t>(len - offset, out_chunk_size_);
            if (!transport.write_all(cont, cpos)) return false;
            if (!transport.write_all(payload + offset, chunk_len)) return false;
            offset += chunk_len;
        }

        return true;
    }

    bool write_message(RtmpTransport& transport, const RtmpMessage& msg, bool force_fmt0 = false) {
        return write_message(transport, msg.csid, msg.timestamp, msg.type, msg.stream_id,
                             msg.payload.data(), msg.payload.size(), force_fmt0);
    }

    // Protocol control message helpers (csid 2, stream_id 0)
    bool send_set_chunk_size(RtmpTransport& transport, uint32_t chunk_size) {
        if (chunk_size < 1 || chunk_size > kRtmpMaxChunkSize) return false;
        uint8_t buf[4];
        abi::wr_be32(buf, chunk_size & kRtmpMaxChunkSize);
        if (!write_message(transport, kRtmpCsidProtocol, 0, RtmpMsgType::SetChunkSize, 0,
                           buf, sizeof(buf))) {
            return false;
        }
        out_chunk_size_ = chunk_size;
        return true;
    }

    bool send_abort(RtmpTransport& transport, uint32_t csid) {
        uint8_t buf[4];
        abi::wr_be32(buf, csid);
        return write_message(transport, kRtmpCsidProtocol, 0, RtmpMsgType::Abort, 0,
                             buf, sizeof(buf));
    }

    bool send_ack(RtmpTransport& transport, uint32_t seq_num) {
        uint8_t buf[4];
        abi::wr_be32(buf, seq_num);
        return write_message(transport, kRtmpCsidProtocol, 0, RtmpMsgType::Ack, 0,
                             buf, sizeof(buf));
    }

    bool send_window_ack_size(RtmpTransport& transport, uint32_t window_size) {
        uint8_t buf[4];
        abi::wr_be32(buf, window_size);
        return write_message(transport, kRtmpCsidProtocol, 0, RtmpMsgType::WindowAckSize, 0,
                             buf, sizeof(buf));
    }

    bool send_set_peer_bandwidth(RtmpTransport& transport, uint32_t window_size,
                                 uint8_t limit_type = 2) {
        uint8_t buf[5];
        abi::wr_be32(buf, window_size);
        buf[4] = limit_type;
        return write_message(transport, kRtmpCsidProtocol, 0, RtmpMsgType::SetPeerBandwidth, 0,
                             buf, sizeof(buf));
    }

    bool send_user_control(RtmpTransport& transport, RtmpUserControlEvent event,
                           const uint8_t* data, size_t len) {
        if (len > 0 && !data) return false;
        std::vector<uint8_t> buf(2 + len);
        abi::wr_be16(buf.data(), static_cast<uint16_t>(event));
        if (len > 0) std::memcpy(buf.data() + 2, data, len);
        return write_message(transport, kRtmpCsidProtocol, 0, RtmpMsgType::UserControl, 0,
                             buf.data(), buf.size());
    }

    bool send_stream_begin(RtmpTransport& transport, uint32_t stream_id) {
        uint8_t buf[4];
        abi::wr_be32(buf, stream_id);
        return send_user_control(transport, RtmpUserControlEvent::StreamBegin, buf, sizeof(buf));
    }

    bool send_ping_request(RtmpTransport& transport, uint32_t ts) {
        uint8_t buf[4];
        abi::wr_be32(buf, ts);
        return send_user_control(transport, RtmpUserControlEvent::PingRequest, buf, sizeof(buf));
    }

    bool send_ping_response(RtmpTransport& transport, uint32_t ts) {
        uint8_t buf[4];
        abi::wr_be32(buf, ts);
        return send_user_control(transport, RtmpUserControlEvent::PingResponse, buf, sizeof(buf));
    }

    // Read next complete RTMP message (demultiplexing interleaved chunk streams).
    // Automatically applies inbound SetChunkSize (type 1), Abort (type 2), and
    // sends Ack (type 3) when peer_window_ack_size_ is exceeded.
    bool read_message(RtmpTransport& transport, RtmpMessage& out) {
        while (true) {
            uint8_t b0 = 0;
            if (!read_counted(transport, &b0, 1)) return false;

            const uint8_t fmt = static_cast<uint8_t>((b0 >> 6) & 0x03u);
            uint32_t csid = static_cast<uint32_t>(b0 & 0x3Fu);
            if (csid == 0) {
                uint8_t b1 = 0;
                if (!read_counted(transport, &b1, 1)) return false;
                csid = 64u + b1;
            } else if (csid == 1) {
                uint8_t b12[2];
                if (!read_counted(transport, b12, 2)) return false;
                csid = 64u + b12[0] + (static_cast<uint32_t>(b12[1]) << 8);
            }
            if (csid < 2 || csid > 65599) return false;
            if (in_states_.find(csid) == in_states_.end() && in_states_.size() >= 64u) return false;

            InState& st = in_states_[csid];
            const bool is_continuation = (st.bytes_read > 0);

            if (fmt == 0) {
                uint8_t hdr[11];
                if (!read_counted(transport, hdr, 11)) return false;
                uint32_t ts = rd_be24(hdr);
                uint32_t len = rd_be24(hdr + 3);
                uint8_t type_id = hdr[6];
                uint32_t stream_id = abi::rd_le32(hdr + 7);
                bool ext = (ts == kRtmpExtendedTsMarker);
                if (ext) {
                    uint8_t ext_buf[4];
                    if (!read_counted(transport, ext_buf, 4)) return false;
                    ts = abi::rd_be32(ext_buf);
                }
                st.initialized = true;
                st.timestamp = ts;
                st.delta = 0;
                st.has_delta = false;
                st.has_extended_ts = ext;
                st.length = len;
                st.type = static_cast<RtmpMsgType>(type_id);
                st.stream_id = stream_id;
                st.bytes_read = 0;
                st.buf.clear();
            } else if (fmt == 1) {
                if (!st.initialized) return false;
                uint8_t hdr[7];
                if (!read_counted(transport, hdr, 7)) return false;
                uint32_t delta = rd_be24(hdr);
                uint32_t len = rd_be24(hdr + 3);
                uint8_t type_id = hdr[6];
                bool ext = (delta == kRtmpExtendedTsMarker);
                if (ext) {
                    uint8_t ext_buf[4];
                    if (!read_counted(transport, ext_buf, 4)) return false;
                    delta = abi::rd_be32(ext_buf);
                }
                st.timestamp = static_cast<uint32_t>(st.timestamp + delta);
                st.delta = delta;
                st.has_delta = true;
                st.has_extended_ts = ext;
                st.length = len;
                st.type = static_cast<RtmpMsgType>(type_id);
                st.bytes_read = 0;
                st.buf.clear();
            } else if (fmt == 2) {
                if (!st.initialized) return false;
                uint8_t hdr[3];
                if (!read_counted(transport, hdr, 3)) return false;
                uint32_t delta = rd_be24(hdr);
                bool ext = (delta == kRtmpExtendedTsMarker);
                if (ext) {
                    uint8_t ext_buf[4];
                    if (!read_counted(transport, ext_buf, 4)) return false;
                    delta = abi::rd_be32(ext_buf);
                }
                st.timestamp = static_cast<uint32_t>(st.timestamp + delta);
                st.delta = delta;
                st.has_delta = true;
                st.has_extended_ts = ext;
                st.bytes_read = 0;
                st.buf.clear();
            } else { // fmt == 3
                if (!st.initialized) return false;
                if (is_continuation) {
                    if (st.has_extended_ts) {
                        uint8_t ext_buf[4];
                        if (!read_counted(transport, ext_buf, 4)) return false;
                    }
                } else {
                    if (st.has_extended_ts) {
                        uint8_t ext_buf[4];
                        if (!read_counted(transport, ext_buf, 4)) return false;
                        uint32_t ext_val = abi::rd_be32(ext_buf);
                        if (st.has_delta) {
                            st.delta = ext_val;
                            st.timestamp = static_cast<uint32_t>(st.timestamp + ext_val);
                        } else {
                            st.timestamp = ext_val;
                        }
                    } else {
                        st.timestamp = static_cast<uint32_t>(st.timestamp + st.delta);
                    }
                    st.buf.clear();
                }
            }

            if (st.length > kRtmpMaxMsgLength) return false;
            if (st.bytes_read == 0) {
                st.buf.clear();
            }

            const size_t remaining = st.length - st.bytes_read;
            size_t to_read = std::min<size_t>(remaining, in_chunk_size_);
            // Read chunk payload in bounded 64 KiB slices so SetChunkSize cannot pre-allocate megabytes before data arrives.
            while (to_read > 0) {
                const size_t slice = std::min<size_t>(to_read, 65536u);
                st.buf.resize(st.bytes_read + slice);
                if (!read_counted(transport, st.buf.data() + st.bytes_read, slice))
                    return false;
                st.bytes_read += static_cast<uint32_t>(slice);
                to_read -= slice;
            }

            if (st.bytes_read == st.length) {
                out.csid = csid;
                out.timestamp = st.timestamp;
                out.type = st.type;
                out.stream_id = st.stream_id;
                out.payload = std::move(st.buf);
                st.buf.clear();
                st.bytes_read = 0;

                // Apply protocol-level framing messages immediately
                if (out.type == RtmpMsgType::SetChunkSize && out.payload.size() >= 4) {
                    uint32_t new_sz = abi::rd_be32(out.payload.data()) & kRtmpMaxChunkSize;
                    if (new_sz < 1) return false;
                    in_chunk_size_ = new_sz;
                } else if (out.type == RtmpMsgType::Abort && out.payload.size() >= 4) {
                    uint32_t abort_csid = abi::rd_be32(out.payload.data());
                    auto it = in_states_.find(abort_csid);
                    if (it != in_states_.end()) {
                        it->second.bytes_read = 0;
                        it->second.buf.clear();
                    }
                }

                // Send Ack if peer window ack threshold was crossed
                if (peer_window_ack_size_ > 0 &&
                    static_cast<uint32_t>(bytes_received_ - bytes_acked_) >= peer_window_ack_size_) {
                    bytes_acked_ = bytes_received_;
                    if (!send_ack(transport, bytes_received_)) return false;
                }

                return true;
            }
        }
    }

private:
    struct OutState {
        bool        initialized = false;
        uint32_t    timestamp = 0;
        uint32_t    delta = 0;
        bool        has_delta = false;
        bool        has_extended_ts = false;
        uint32_t    length = 0;
        RtmpMsgType type = RtmpMsgType::CommandAMF0;
        uint32_t    stream_id = 0;
    };

    struct InState {
        bool                 initialized = false;
        uint32_t             timestamp = 0;
        uint32_t             delta = 0;
        bool                 has_delta = false;
        bool                 has_extended_ts = false;
        uint32_t             length = 0;
        RtmpMsgType          type = RtmpMsgType::CommandAMF0;
        uint32_t             stream_id = 0;
        uint32_t             bytes_read = 0;
        std::vector<uint8_t> buf;
    };

    static size_t encode_basic_header(uint8_t* dst, uint8_t fmt, uint32_t csid) {
        const uint8_t fmt_bits = static_cast<uint8_t>((fmt & 0x03u) << 6);
        if (csid < 64u) {
            dst[0] = static_cast<uint8_t>(fmt_bits | csid);
            return 1;
        }
        if (csid < 320u) {
            dst[0] = fmt_bits;
            dst[1] = static_cast<uint8_t>(csid - 64u);
            return 2;
        }
        uint32_t v = csid - 64u;
        dst[0] = static_cast<uint8_t>(fmt_bits | 1u);
        dst[1] = static_cast<uint8_t>(v & 0xFFu);
        dst[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
        return 3;
    }

    static uint32_t rd_be24(const uint8_t* p) {
        return (static_cast<uint32_t>(p[0]) << 16) |
               (static_cast<uint32_t>(p[1]) << 8)  |
               static_cast<uint32_t>(p[2]);
    }

    static void wr_be24(uint8_t* p, uint32_t v) {
        p[0] = static_cast<uint8_t>((v >> 16) & 0xFFu);
        p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
        p[2] = static_cast<uint8_t>(v & 0xFFu);
    }

    bool read_counted(RtmpTransport& transport, uint8_t* dst, size_t len) {
        if (!transport.read_exact(dst, len)) return false;
        bytes_received_ = static_cast<uint32_t>(bytes_received_ + static_cast<uint32_t>(len));
        return true;
    }

    uint32_t in_chunk_size_ = kRtmpDefaultChunkSize;
    uint32_t out_chunk_size_ = kRtmpDefaultChunkSize;
    uint32_t peer_window_ack_size_ = 0;
    uint32_t bytes_received_ = 0;
    uint32_t bytes_acked_ = 0;
    std::unordered_map<uint32_t, InState>  in_states_;
    std::unordered_map<uint32_t, OutState> out_states_;
};

// ============================================================================
// 5. RTMP 1.0 / RTMPS Live Publisher
// ============================================================================

namespace rtmp_detail {

// Deterministic fast xorshift64* PRNG for handshake random bytes (zero external deps).
inline void fill_handshake_random(uint8_t* dst, size_t len, uint64_t seed) {
    uint64_t x = seed ? seed : 0x9E3779B97F4A7C15ULL;
    for (size_t i = 0; i < len; ++i) {
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        uint64_t r = x * 0x2545F4914F6CDD1DULL;
        dst[i] = static_cast<uint8_t>((r >> 56) & 0xFFu);
    }
}

} // namespace rtmp_detail

class RtmpPublisher {
public:
    static constexpr uint32_t kDefaultOutChunkSize = 4096;

    void set_out_chunk_size(uint32_t chunk_size) {
        if (chunk_size >= 1 && chunk_size <= kRtmpMaxChunkSize) {
            preferred_out_chunk_size_ = chunk_size;
        }
    }

    bool connect(RtmpTransport& transport, std::string_view url_str) {
        RtmpUrl url;
        if (!RtmpUrl::parse(url_str, url)) {
            last_error_ = "invalid RTMP URL";
            return false;
        }
        return connect(transport, url);
    }

    bool connect(RtmpTransport* transport, std::string_view url_str) {
        if (!transport) {
            last_error_ = "null transport";
            return false;
        }
        return connect(*transport, url_str);
    }

    bool connect(RtmpTransport& transport, const RtmpUrl& url) {
        if (!url.valid()) {
            last_error_ = "invalid RtmpUrl";
            return false;
        }
        return connect(transport, url.app, url.tc_url, url.stream_key);
    }

    bool connect(RtmpTransport* transport, const RtmpUrl& url) {
        if (!transport) {
            last_error_ = "null transport";
            return false;
        }
        return connect(*transport, url);
    }

    bool connect(RtmpTransport* transport,
                 std::string_view app,
                 std::string_view tc_url,
                 std::string_view stream_key) {
        if (!transport) {
            last_error_ = "null transport";
            return false;
        }
        return connect(*transport, app, tc_url, stream_key);
    }

    bool connect(RtmpTransport& transport,
                 std::string_view app,
                 std::string_view tc_url,
                 std::string_view stream_key) {
        reset_state();
        transport_ = &transport;
        app_ = std::string(app);
        tc_url_ = std::string(tc_url);
        stream_key_ = std::string(stream_key);

        // 1. RTMP v3 Handshake: C0+C1 (1537) -> S0+S1+S2 (3073) -> C2 (1536)
        if (!do_handshake()) {
            transport_ = nullptr;
            return false;
        }

        // 2. Negotiate outbound chunk size (default 4096)
        if (!chunks_.send_set_chunk_size(*transport_, preferred_out_chunk_size_)) {
            last_error_ = "failed to send SetChunkSize";
            transport_ = nullptr;
            return false;
        }

        // 3. AMF0 "connect" command
        const double connect_tx = next_tx_id();
        {
            std::vector<amf0::Value> args;
            args.push_back(amf0::string("connect"));
            args.push_back(amf0::number(connect_tx));
            args.push_back(amf0::object({
                {"app",            amf0::string(app_)},
                {"type",           amf0::string("nonprivate")},
                {"flashVer",       amf0::string("FMLE/3.0")},
                {"tcUrl",          amf0::string(tc_url_)},
                {"fpad",           amf0::boolean(false)},
                {"capabilities",   amf0::number(15.0)},
                {"audioCodecs",    amf0::number(3575.0)}, // Includes AAC (0x0400)
                {"videoCodecs",    amf0::number(252.0)},  // Includes H.264/AVC (0x0080)
                {"videoFunction",  amf0::number(1.0)},
                {"objectEncoding", amf0::number(0.0)},    // AMF0
            }));
            if (!send_command(0, args)) {
                last_error_ = "failed to send connect";
                transport_ = nullptr;
                return false;
            }
        }

        std::vector<amf0::Value> resp;
        if (!wait_for_result(connect_tx, resp)) {
            if (last_error_.empty()) last_error_ = "connect failed";
            transport_ = nullptr;
            return false;
        }
        if (resp.size() >= 4 && resp[3].is_object_like()) {
            std::string_view code = resp[3].get_string("code");
            if (!code.empty() && code != "NetConnection.Connect.Success") {
                last_error_ = "connect rejected: " + std::string(code);
                transport_ = nullptr;
                return false;
            }
        }

        // 4. releaseStream, FCPublish, createStream
        {
            const double release_tx = next_tx_id();
            std::vector<amf0::Value> rel_args = {
                amf0::string("releaseStream"),
                amf0::number(release_tx),
                amf0::null(),
                amf0::string(stream_key_),
            };
            if (!send_command(0, rel_args)) {
                last_error_ = "failed to send releaseStream";
                transport_ = nullptr;
                return false;
            }

            const double fcpub_tx = next_tx_id();
            std::vector<amf0::Value> fc_args = {
                amf0::string("FCPublish"),
                amf0::number(fcpub_tx),
                amf0::null(),
                amf0::string(stream_key_),
            };
            if (!send_command(0, fc_args)) {
                last_error_ = "failed to send FCPublish";
                transport_ = nullptr;
                return false;
            }

            const double create_tx = next_tx_id();
            std::vector<amf0::Value> cs_args = {
                amf0::string("createStream"),
                amf0::number(create_tx),
                amf0::null(),
            };
            if (!send_command(0, cs_args)) {
                last_error_ = "failed to send createStream";
                transport_ = nullptr;
                return false;
            }

            if (!wait_for_result(create_tx, resp)) {
                if (last_error_.empty()) last_error_ = "createStream failed";
                transport_ = nullptr;
                return false;
            }
            if (resp.size() < 4 || !resp[3].is_number() || resp[3].num < 1.0) {
                last_error_ = "invalid stream_id in createStream response";
                transport_ = nullptr;
                return false;
            }
            stream_id_ = static_cast<uint32_t>(resp[3].num);
        }

        // 5. publish(stream_key, "live") on stream_id_
        {
            const double pub_tx = next_tx_id();
            std::vector<amf0::Value> pub_args = {
                amf0::string("publish"),
                amf0::number(pub_tx),
                amf0::null(),
                amf0::string(stream_key_),
                amf0::string("live"),
            };
            if (!send_command(stream_id_, pub_args)) {
                last_error_ = "failed to send publish";
                transport_ = nullptr;
                return false;
            }

            if (!wait_for_publish_start(pub_tx)) {
                if (last_error_.empty()) last_error_ = "publish rejected";
                transport_ = nullptr;
                return false;
            }
        }

        connected_ = true;
        return true;
    }

    bool send_metadata(uint32_t width,
                       uint32_t height,
                       double fps,
                       double video_kbps,
                       double audio_kbps,
                       uint32_t sample_rate,
                       uint32_t channels) {
        if (!connected_ || !transport_) return false;
        std::vector<amf0::Value> vals;
        vals.push_back(amf0::string("@setDataFrame"));
        vals.push_back(amf0::string("onMetaData"));
        vals.push_back(amf0::ecma_array({
            {"width",           amf0::number(static_cast<double>(width))},
            {"height",          amf0::number(static_cast<double>(height))},
            {"framerate",       amf0::number(fps)},
            {"videocodecid",    amf0::number(7.0)},  // FLV H.264 / AVC
            {"videodatarate",   amf0::number(video_kbps)},
            {"audiocodecid",    amf0::number(10.0)}, // FLV AAC
            {"audiodatarate",   amf0::number(audio_kbps)},
            {"audiosamplerate", amf0::number(static_cast<double>(sample_rate))},
            {"audiosamplesize", amf0::number(16.0)},
            {"stereo",          amf0::boolean(channels >= 2)},
            {"audiochannels",   amf0::number(static_cast<double>(channels))},
            {"encoder",         amf0::string("brwsr-rtmp")},
        }));
        std::vector<uint8_t> payload = amf0::encode_values(vals);
        return chunks_.write_message(*transport_, kRtmpCsidData, 0, RtmpMsgType::DataAMF0,
                                     stream_id_, payload.data(), payload.size());
    }

    bool send_avc_config(const uint8_t* avcc_data, size_t avcc_len) {
        if (!connected_ || !transport_) return false;
        if (avcc_len > 0 && !avcc_data) return false;
        std::vector<uint8_t> payload(5 + avcc_len);
        payload[0] = 0x17u; // Keyframe (1) | AVC (7)
        payload[1] = 0x00u; // AVC sequence header
        payload[2] = 0x00u; // CTS = 0
        payload[3] = 0x00u;
        payload[4] = 0x00u;
        if (avcc_len > 0) std::memcpy(payload.data() + 5, avcc_data, avcc_len);
        return chunks_.write_message(*transport_, kRtmpCsidVideo, 0, RtmpMsgType::Video,
                                     stream_id_, payload.data(), payload.size());
    }

    bool send_aac_config(const uint8_t* asc_data, size_t asc_len) {
        if (!connected_ || !transport_) return false;
        if (asc_len > 0 && !asc_data) return false;
        std::vector<uint8_t> payload(2 + asc_len);
        payload[0] = 0xAFu; // AAC (10) | 44kHz (3) | 16-bit (1) | Stereo (1)
        payload[1] = 0x00u; // AAC sequence header
        if (asc_len > 0) std::memcpy(payload.data() + 2, asc_data, asc_len);
        return chunks_.write_message(*transport_, kRtmpCsidAudio, 0, RtmpMsgType::Audio,
                                     stream_id_, payload.data(), payload.size());
    }

    bool send_video_frame(const uint8_t* avcc_nals,
                          size_t len,
                          uint32_t pts_ms,
                          int32_t cts_ms,
                          bool is_keyframe) {
        if (!connected_ || !transport_) return false;
        if (len > 0 && !avcc_nals) return false;
        std::vector<uint8_t> payload(5 + len);
        payload[0] = is_keyframe ? 0x17u : 0x27u; // Keyframe(1) or Inter(2) | AVC(7)
        payload[1] = 0x01u;                       // AVC NALU
        const uint32_t cts_u = static_cast<uint32_t>(cts_ms) & 0x00FFFFFFu;
        payload[2] = static_cast<uint8_t>((cts_u >> 16) & 0xFFu);
        payload[3] = static_cast<uint8_t>((cts_u >> 8) & 0xFFu);
        payload[4] = static_cast<uint8_t>(cts_u & 0xFFu);
        if (len > 0) std::memcpy(payload.data() + 5, avcc_nals, len);
        return chunks_.write_message(*transport_, kRtmpCsidVideo, pts_ms, RtmpMsgType::Video,
                                     stream_id_, payload.data(), payload.size());
    }

    bool send_audio_frame(const uint8_t* raw_aac, size_t len, uint32_t pts_ms) {
        if (!connected_ || !transport_) return false;
        if (len > 0 && !raw_aac) return false;
        std::vector<uint8_t> payload(2 + len);
        payload[0] = 0xAFu; // AAC | 44kHz | 16-bit | Stereo
        payload[1] = 0x01u; // AAC raw
        if (len > 0) std::memcpy(payload.data() + 2, raw_aac, len);
        return chunks_.write_message(*transport_, kRtmpCsidAudio, pts_ms, RtmpMsgType::Audio,
                                     stream_id_, payload.data(), payload.size());
    }

    void close() {
        if (transport_) {
            if (connected_) {
                const double unpub_tx = next_tx_id();
                std::vector<amf0::Value> fc_unpub = {
                    amf0::string("FCUnpublish"),
                    amf0::number(unpub_tx),
                    amf0::null(),
                    amf0::string(stream_key_),
                };
                send_command(0, fc_unpub);

                const double del_tx = next_tx_id();
                std::vector<amf0::Value> del_stream = {
                    amf0::string("deleteStream"),
                    amf0::number(del_tx),
                    amf0::null(),
                    amf0::number(static_cast<double>(stream_id_)),
                };
                send_command(0, del_stream);
            }
            transport_->close();
        }
        reset_state();
    }

    bool is_connected() const { return connected_; }
    uint32_t stream_id() const { return stream_id_; }
    const std::string& last_error() const { return last_error_; }
    const RtmpChunkStream& chunk_stream() const { return chunks_; }

private:
    void reset_state() {
        chunks_.reset();
        transport_ = nullptr;
        connected_ = false;
        stream_id_ = 0;
        tx_id_ = 0.0;
        sent_window_ack_size_ = 0;
        last_error_.clear();
    }

    double next_tx_id() {
        tx_id_ += 1.0;
        return tx_id_;
    }

    bool do_handshake() {
        // Build C0 (1 byte) + C1 (1536 bytes)
        std::vector<uint8_t> c0c1(1 + kRtmpHandshakeSize, 0);
        c0c1[0] = kRtmpVersion;
        // C1[0..3] = timestamp (0), C1[4..7] = zero (0), C1[8..1535] = random
        uint64_t seed = 0x52544D503130ULL ^
                        reinterpret_cast<uintptr_t>(this) ^
                        static_cast<uint64_t>(app_.size() * 1315423911ULL);
        rtmp_detail::fill_handshake_random(c0c1.data() + 1 + 8, kRtmpHandshakeSize - 8, seed);

        if (!transport_->write_all(c0c1.data(), c0c1.size())) {
            last_error_ = "handshake write C0+C1 failed";
            return false;
        }

        // Read S0 (1) + S1 (1536) + S2 (1536) = 3073 bytes
        std::vector<uint8_t> s0s1s2(1 + kRtmpHandshakeSize * 2);
        if (!transport_->read_exact(s0s1s2.data(), s0s1s2.size())) {
            last_error_ = "handshake read S0+S1+S2 failed";
            return false;
        }
        if (s0s1s2[0] != kRtmpVersion) {
            last_error_ = "unsupported RTMP server version";
            return false;
        }

        // Send C2 (1536 bytes) echoing S1 verbatim
        if (!transport_->write_all(s0s1s2.data() + 1, kRtmpHandshakeSize)) {
            last_error_ = "handshake write C2 failed";
            return false;
        }
        return true;
    }

    bool send_command(uint32_t stream_id, const std::vector<amf0::Value>& args) {
        std::vector<uint8_t> payload = amf0::encode_values(args);
        return chunks_.write_message(*transport_, kRtmpCsidCommand, 0, RtmpMsgType::CommandAMF0,
                                     stream_id, payload.data(), payload.size());
    }

    bool handle_control_message(const RtmpMessage& msg) {
        switch (msg.type) {
        case RtmpMsgType::WindowAckSize:
            if (msg.payload.size() >= 4) {
                uint32_t win = abi::rd_be32(msg.payload.data());
                chunks_.set_peer_window_ack_size(win);
            }
            return true;
        case RtmpMsgType::SetPeerBandwidth:
            if (msg.payload.size() >= 5) {
                uint32_t win = abi::rd_be32(msg.payload.data());
                if (win > 0 && win != sent_window_ack_size_) {
                    sent_window_ack_size_ = win;
                    return chunks_.send_window_ack_size(*transport_, win);
                }
            }
            return true;
        case RtmpMsgType::UserControl:
            if (msg.payload.size() >= 6) {
                uint16_t evt = abi::rd_be16(msg.payload.data());
                if (evt == static_cast<uint16_t>(RtmpUserControlEvent::PingRequest)) {
                    uint32_t ping_ts = abi::rd_be32(msg.payload.data() + 2);
                    return chunks_.send_ping_response(*transport_, ping_ts);
                }
            }
            return true;
        default:
            return true;
        }
    }

    bool wait_for_result(double expected_tx, std::vector<amf0::Value>& out_vals) {
        for (int iter = 0; iter < 64; ++iter) {
            RtmpMessage msg;
            if (!chunks_.read_message(*transport_, msg)) {
                last_error_ = "transport read failed while awaiting _result";
                return false;
            }
            if (!handle_control_message(msg)) {
                last_error_ = "control message response failed";
                return false;
            }
            if (msg.type != RtmpMsgType::CommandAMF0) continue;

            std::vector<amf0::Value> vals;
            if (!amf0::decode_all(msg.payload.data(), msg.payload.size(), vals)) continue;
            if (vals.size() < 2 || !vals[0].is_string() || !vals[1].is_number()) continue;

            const std::string& cmd = vals[0].str;
            const double tx = vals[1].num;
            if (tx != expected_tx) continue;

            if (cmd == "_result") {
                out_vals = std::move(vals);
                return true;
            }
            if (cmd == "_error") {
                if (vals.size() >= 4 && vals[3].is_object_like()) {
                    std::string_view desc = vals[3].get_string("description");
                    std::string_view code = vals[3].get_string("code");
                    last_error_ = !desc.empty() ? std::string(desc)
                                                : (!code.empty() ? std::string(code) : "_error");
                } else {
                    last_error_ = "server returned _error";
                }
                return false;
            }
        }
        last_error_ = "timed out waiting for _result";
        return false;
    }

    bool wait_for_publish_start(double publish_tx) {
        for (int iter = 0; iter < 64; ++iter) {
            RtmpMessage msg;
            if (!chunks_.read_message(*transport_, msg)) {
                last_error_ = "transport read failed while awaiting publish onStatus";
                return false;
            }
            if (!handle_control_message(msg)) {
                last_error_ = "control message response failed";
                return false;
            }
            if (msg.type != RtmpMsgType::CommandAMF0) continue;

            std::vector<amf0::Value> vals;
            if (!amf0::decode_all(msg.payload.data(), msg.payload.size(), vals)) continue;
            if (vals.empty() || !vals[0].is_string()) continue;

            const std::string& cmd = vals[0].str;
            if (cmd == "onStatus" && vals.size() >= 4 && vals[3].is_object_like()) {
                std::string_view code = vals[3].get_string("code");
                std::string_view level = vals[3].get_string("level");
                if (code == "NetStream.Publish.Start") {
                    return true;
                }
                if (level == "error" || code == "NetStream.Publish.BadName" ||
                    code == "NetStream.Publish.Rejected" || code == "NetStream.Failed") {
                    last_error_ = "publish failed: " + std::string(code);
                    return false;
                }
            } else if (cmd == "_error" && vals.size() >= 2 && vals[1].is_number() &&
                       vals[1].num == publish_tx) {
                last_error_ = "publish returned _error";
                return false;
            }
        }
        last_error_ = "timed out waiting for NetStream.Publish.Start";
        return false;
    }

    RtmpTransport*  transport_ = nullptr;
    RtmpChunkStream chunks_;
    uint32_t        preferred_out_chunk_size_ = kDefaultOutChunkSize;
    bool            connected_ = false;
    uint32_t        stream_id_ = 0;
    double          tx_id_ = 0.0;
    uint32_t        sent_window_ack_size_ = 0;
    std::string     app_;
    std::string     tc_url_;
    std::string     stream_key_;
    std::string     last_error_;
};

// ============================================================================
// 6. In-Process RTMP Loopback Server (for deterministic offline testing)
// ============================================================================

struct RtmpReceivedFrame {
    MediaType            type = MediaType::Unknown;
    uint32_t             timestamp_ms = 0;
    int32_t              cts_ms = 0;
    bool                 is_keyframe = false;
    std::vector<uint8_t> data;
};

class RtmpLoopbackServer {
public:
    void set_out_chunk_size(uint32_t chunk_size) {
        if (chunk_size >= 1 && chunk_size <= kRtmpMaxChunkSize) {
            out_chunk_size_ = chunk_size;
        }
    }

    void set_send_ping_during_connect(bool enable, uint32_t token = 0x12345678u) {
        send_ping_during_connect_ = enable;
        ping_token_ = token;
    }

    bool serve(RtmpTransport* transport) {
        return transport ? serve(*transport) : false;
    }

    bool serve(RtmpTransport& transport) {
        reset();

        // 1. Server-side RTMP v3 Handshake
        std::vector<uint8_t> c0c1(1 + kRtmpHandshakeSize);
        if (!transport.read_exact(c0c1.data(), c0c1.size())) return false;
        if (c0c1[0] != kRtmpVersion) return false;

        std::vector<uint8_t> s0s1s2(1 + kRtmpHandshakeSize * 2, 0);
        s0s1s2[0] = kRtmpVersion;
        rtmp_detail::fill_handshake_random(s0s1s2.data() + 1 + 8, kRtmpHandshakeSize - 8,
                                           0x535256523130ULL);
        // S2 echoes C1
        std::memcpy(s0s1s2.data() + 1 + kRtmpHandshakeSize, c0c1.data() + 1, kRtmpHandshakeSize);

        if (!transport.write_all(s0s1s2.data(), s0s1s2.size())) return false;

        std::vector<uint8_t> c2(kRtmpHandshakeSize);
        if (!transport.read_exact(c2.data(), c2.size())) return false;
        // Verify C2 echoes S1 random payload
        if (std::memcmp(c2.data() + 8, s0s1s2.data() + 1 + 8, kRtmpHandshakeSize - 8) != 0) {
            return false;
        }
        handshake_ok_ = true;

        // 2. Process RTMP messages until peer closes
        RtmpChunkStream chunks;
        RtmpMessage msg;
        while (chunks.read_message(transport, msg)) {
            if (msg.type == RtmpMsgType::CommandAMF0) {
                if (!handle_command(transport, chunks, msg)) return false;
            } else if (msg.type == RtmpMsgType::DataAMF0) {
                handle_data(msg);
            } else if (msg.type == RtmpMsgType::Video) {
                handle_video(msg);
            } else if (msg.type == RtmpMsgType::Audio) {
                handle_audio(msg);
            } else if (msg.type == RtmpMsgType::UserControl) {
                if (msg.payload.size() >= 6) {
                    uint16_t evt = abi::rd_be16(msg.payload.data());
                    if (evt == static_cast<uint16_t>(RtmpUserControlEvent::PingResponse)) {
                        ping_response_received_ = true;
                        last_ping_response_ts_ = abi::rd_be32(msg.payload.data() + 2);
                    }
                }
            }
        }
        return handshake_ok_;
    }

    bool handshake_ok() const { return handshake_ok_; }
    const std::string& app() const { return app_; }
    const std::string& tc_url() const { return tc_url_; }
    const std::string& stream_key() const { return stream_key_; }
    const std::string& publish_type() const { return publish_type_; }
    bool has_metadata() const { return has_metadata_; }
    const amf0::Value& metadata() const { return metadata_; }
    const std::vector<uint8_t>& avc_config() const { return avc_config_; }
    const std::vector<uint8_t>& aac_config() const { return aac_config_; }
    const std::vector<RtmpReceivedFrame>& frames() const { return frames_; }
    bool saw_fc_unpublish() const { return saw_fc_unpublish_; }
    bool saw_delete_stream() const { return saw_delete_stream_; }
    bool ping_response_received() const { return ping_response_received_; }
    uint32_t last_ping_response_ts() const { return last_ping_response_ts_; }

private:
    void reset() {
        handshake_ok_ = false;
        next_stream_id_ = 1;
        app_.clear();
        tc_url_.clear();
        stream_key_.clear();
        publish_type_.clear();
        has_metadata_ = false;
        metadata_ = amf0::Value{};
        avc_config_.clear();
        aac_config_.clear();
        frames_.clear();
        saw_fc_unpublish_ = false;
        saw_delete_stream_ = false;
        ping_response_received_ = false;
        last_ping_response_ts_ = 0;
    }

    bool send_command(RtmpTransport& transport, RtmpChunkStream& chunks, uint32_t stream_id,
                      const std::vector<amf0::Value>& vals) {
        std::vector<uint8_t> payload = amf0::encode_values(vals);
        return chunks.write_message(transport, kRtmpCsidCommand, 0, RtmpMsgType::CommandAMF0,
                                    stream_id, payload.data(), payload.size());
    }

    bool handle_command(RtmpTransport& transport, RtmpChunkStream& chunks,
                        const RtmpMessage& msg) {
        std::vector<amf0::Value> vals;
        if (!amf0::decode_all(msg.payload.data(), msg.payload.size(), vals)) return false;
        if (vals.size() < 2 || !vals[0].is_string() || !vals[1].is_number()) return true;

        const std::string& cmd = vals[0].str;
        const double tx_id = vals[1].num;

        if (cmd == "connect") {
            if (vals.size() >= 3 && vals[2].is_object_like()) {
                app_ = std::string(vals[2].get_string("app"));
                tc_url_ = std::string(vals[2].get_string("tcUrl"));
            }
            if (!chunks.send_window_ack_size(transport, 2500000u)) return false;
            if (!chunks.send_set_peer_bandwidth(transport, 2500000u, 2u)) return false;
            if (out_chunk_size_ != kRtmpDefaultChunkSize) {
                if (!chunks.send_set_chunk_size(transport, out_chunk_size_)) return false;
            }
            if (!chunks.send_stream_begin(transport, 0)) return false;
            if (send_ping_during_connect_) {
                if (!chunks.send_ping_request(transport, ping_token_)) return false;
            }

            std::vector<amf0::Value> reply = {
                amf0::string("_result"),
                amf0::number(tx_id),
                amf0::object({
                    {"fmsVer",       amf0::string("FMS/3,0,1,123")},
                    {"capabilities", amf0::number(31.0)},
                }),
                amf0::object({
                    {"level",          amf0::string("status")},
                    {"code",           amf0::string("NetConnection.Connect.Success")},
                    {"description",    amf0::string("Connection succeeded.")},
                    {"objectEncoding", amf0::number(0.0)},
                }),
            };
            return send_command(transport, chunks, 0, reply);
        }

        if (cmd == "releaseStream") {
            std::vector<amf0::Value> reply = {
                amf0::string("_result"),
                amf0::number(tx_id),
                amf0::null(),
                amf0::undefined(),
            };
            return send_command(transport, chunks, 0, reply);
        }

        if (cmd == "FCPublish") {
            std::vector<amf0::Value> reply = {
                amf0::string("_result"),
                amf0::number(tx_id),
                amf0::null(),
                amf0::undefined(),
            };
            return send_command(transport, chunks, 0, reply);
        }

        if (cmd == "createStream") {
            const uint32_t assigned_id = next_stream_id_++;
            std::vector<amf0::Value> reply = {
                amf0::string("_result"),
                amf0::number(tx_id),
                amf0::null(),
                amf0::number(static_cast<double>(assigned_id)),
            };
            return send_command(transport, chunks, 0, reply);
        }

        if (cmd == "publish") {
            if (vals.size() >= 4 && vals[3].is_string()) {
                stream_key_ = vals[3].str;
            }
            if (vals.size() >= 5 && vals[4].is_string()) {
                publish_type_ = vals[4].str;
            }
            if (!chunks.send_stream_begin(transport, msg.stream_id)) return false;

            std::vector<amf0::Value> status = {
                amf0::string("onStatus"),
                amf0::number(0.0),
                amf0::null(),
                amf0::object({
                    {"level",       amf0::string("status")},
                    {"code",        amf0::string("NetStream.Publish.Start")},
                    {"description", amf0::string("Start publishing")},
                }),
            };
            return send_command(transport, chunks, msg.stream_id, status);
        }

        if (cmd == "FCUnpublish") {
            saw_fc_unpublish_ = true;
            return true;
        }

        if (cmd == "deleteStream") {
            saw_delete_stream_ = true;
            return true;
        }

        return true;
    }

    void handle_data(const RtmpMessage& msg) {
        std::vector<amf0::Value> vals;
        if (!amf0::decode_all(msg.payload.data(), msg.payload.size(), vals)) return;
        if (vals.size() >= 3 && vals[0].is_string() && vals[0].str == "@setDataFrame" &&
            vals[1].is_string() && vals[1].str == "onMetaData") {
            metadata_ = std::move(vals[2]);
            has_metadata_ = true;
        } else if (vals.size() >= 2 && vals[0].is_string() && vals[0].str == "onMetaData") {
            metadata_ = std::move(vals[1]);
            has_metadata_ = true;
        }
    }

    void handle_video(const RtmpMessage& msg) {
        if (msg.payload.size() < 5) return;
        const uint8_t b0 = msg.payload[0];
        const uint8_t frame_type = static_cast<uint8_t>((b0 >> 4) & 0x0Fu);
        const uint8_t codec_id = static_cast<uint8_t>(b0 & 0x0Fu);
        if (codec_id != 7u) return; // AVC / H.264

        const uint8_t avc_pkt_type = msg.payload[1];
        const uint32_t cts_raw = (static_cast<uint32_t>(msg.payload[2]) << 16) |
                                 (static_cast<uint32_t>(msg.payload[3]) << 8)  |
                                 static_cast<uint32_t>(msg.payload[4]);
        const int32_t cts = (cts_raw & 0x00800000u)
                                ? static_cast<int32_t>(cts_raw | 0xFF000000u)
                                : static_cast<int32_t>(cts_raw);

        if (avc_pkt_type == 0u) {
            avc_config_.assign(msg.payload.begin() + 5, msg.payload.end());
        } else if (avc_pkt_type == 1u) {
            RtmpReceivedFrame f;
            f.type = MediaType::Video;
            f.timestamp_ms = msg.timestamp;
            f.cts_ms = cts;
            f.is_keyframe = (frame_type == 1u);
            f.data.assign(msg.payload.begin() + 5, msg.payload.end());
            frames_.push_back(std::move(f));
        }
    }

    void handle_audio(const RtmpMessage& msg) {
        if (msg.payload.size() < 2) return;
        const uint8_t b0 = msg.payload[0];
        const uint8_t sound_format = static_cast<uint8_t>((b0 >> 4) & 0x0Fu);
        if (sound_format != 10u) return; // AAC

        const uint8_t aac_pkt_type = msg.payload[1];
        if (aac_pkt_type == 0u) {
            aac_config_.assign(msg.payload.begin() + 2, msg.payload.end());
        } else if (aac_pkt_type == 1u) {
            RtmpReceivedFrame f;
            f.type = MediaType::Audio;
            f.timestamp_ms = msg.timestamp;
            f.cts_ms = 0;
            f.is_keyframe = true;
            f.data.assign(msg.payload.begin() + 2, msg.payload.end());
            frames_.push_back(std::move(f));
        }
    }

    uint32_t                       out_chunk_size_ = 4096;
    bool                           send_ping_during_connect_ = false;
    uint32_t                       ping_token_ = 0x12345678u;
    bool                           handshake_ok_ = false;
    uint32_t                       next_stream_id_ = 1;
    std::string                    app_;
    std::string                    tc_url_;
    std::string                    stream_key_;
    std::string                    publish_type_;
    bool                           has_metadata_ = false;
    amf0::Value                    metadata_;
    std::vector<uint8_t>           avc_config_;
    std::vector<uint8_t>           aac_config_;
    std::vector<RtmpReceivedFrame> frames_;
    bool                           saw_fc_unpublish_ = false;
    bool                           saw_delete_stream_ = false;
    bool                           ping_response_received_ = false;
    uint32_t                       last_ping_response_ts_ = 0;
};

} // namespace media
