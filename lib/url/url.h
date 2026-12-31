// URLs as the URL Standard (https://url.spec.whatwg.org) parses, changes and writes them. All text is UTF-8
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>

namespace url {

// Turns the name of a host into its ASCII form, false if it is none: utf8::host_to_ascii. Without it only ASCII names are hosts
using ToAscii = bool (*)(std::string_view name, std::string& out);
// A query in the encoding of its document: raw bytes, and %26%23NNNN%3B for characters that it lacks. For special schemes but ws: and wss:
struct EncodeQuery {
    void (*call)(const void* context, std::string_view utf8, std::string& bytes) = nullptr;
    const void* context = nullptr;
};

// The percent-encode sets of the standard, each for one part
enum class Part : uint8_t { Opaque = 1, Fragment = 2, Query = 4, SpecialQuery = 8, Path = 16, Credentials = 32 };

namespace data {

constexpr bool is_digit(char c) { return c >= '0' && c <= '9'; }
constexpr bool is_alpha(char c) { return static_cast<uint8_t>((c | 0x20) - 'a') < 26; }
constexpr char lower(char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c; }
constexpr int  hex(char c) { return is_digit(c) ? c - '0' : is_alpha(c) && (c | 0x20) <= 'f' ? (c | 0x20) - 'a' + 10 : -1; }

constexpr uint8_t kForbiddenHost = 64;   // in any host
constexpr uint8_t kForbiddenDomain = 128; // in a host of a special scheme

struct Table {
    uint8_t of[256] = {}; // the sets that have a byte

    constexpr void add(std::string_view bytes, uint8_t sets) {
        for (const char c : bytes) of[static_cast<uint8_t>(c)] |= sets;
    }
    constexpr Table() {
        for (int c = 0; c < 256; ++c) of[c] = c < 0x20 || c > 0x7E ? 63 : 0;
        for (int c = 0; c < 0x20; ++c) of[c] |= kForbiddenDomain;
        for (int c = 0x7F; c < 256; ++c) of[c] |= kForbiddenDomain;
        constexpr uint8_t kFragment = 2, kQuery = 4 | 8, kPath = 16 | 32;
        add(" \"<>", kFragment | kQuery | kPath);
        add("`", kFragment | kPath);
        add("#", kQuery | kPath);
        add("'", 8);
        add("?^{}", kPath);
        add("/:;=@[\\]|", 32);
        add(std::string_view("\0\t\n\r #/:<>?@[\\]^|", 17), kForbiddenHost | kForbiddenDomain);
        add("%", kForbiddenDomain);
    }
};
inline constexpr Table kTable;

constexpr bool in(char c, uint8_t sets) { return (kTable.of[static_cast<uint8_t>(c)] & sets) != 0; }
constexpr bool any_in(std::string_view s, uint8_t sets) {
    for (const char c : s)
        if (in(c, sets)) return true;
    return false;
}

} // namespace data

inline void encode(std::string_view s, Part part, std::string& to) {
    size_t from = 0;
    for (size_t i = 0; i < s.size(); ++i) {
        if (!data::in(s[i], static_cast<uint8_t>(part))) continue;
        to.append(s.data() + from, i - from);
        const auto c = static_cast<uint8_t>(s[i]);
        const char escape[] = {'%', "0123456789ABCDEF"[c >> 4], "0123456789ABCDEF"[c & 15]};
        to.append(escape, 3);
        from = i + 1;
    }
    to.append(s.data() + from, s.size() - from);
}

inline std::string decode(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (size_t i = 0; i < s.size(); ++i) {
        const int high = s[i] == '%' && i + 2 < s.size() ? data::hex(s[i + 1]) : -1, low = high >= 0 ? data::hex(s[i + 2]) : -1;
        out.push_back(low >= 0 ? static_cast<char>(high << 4 | low) : s[i]);
        if (low >= 0) i += 2;
    }
    return out;
}

// The port that a special scheme has without one, 0 for file:, -1 for schemes that are not special
constexpr int default_port(std::string_view scheme) {
    return scheme == "https" || scheme == "wss" ? 443 : scheme == "http" || scheme == "ws" ? 80 : scheme == "ftp" ? 21 : scheme == "file" ? 0 : -1;
}

struct Url {
    std::string scheme, username, password;
    std::string host; // as written: [::1]
    std::string path; // "/a/b", or anything if it is opaque; empty only if the scheme is not special
    std::string query, fragment;
    int  port = -1; // -1: that of the scheme
    bool has_host = false, opaque = false, has_query = false, has_fragment = false;

    bool special() const { return default_port(scheme) >= 0; }

    // False if this is no URL, which leaves this one as it was
    bool parse(std::string_view input, const Url* base = nullptr, ToAscii to_ascii = nullptr, EncodeQuery encode_query = {});

    std::string host_port() const { return port < 0 ? host : host + ":" + std::to_string(port); }
    std::string href(bool with_fragment = true) const;
    std::string origin(ToAscii to_ascii = nullptr) const; // the hook is for blob: with an address that has a host

    // The attributes of the class URL of scripts. What is wrong changes nothing
    void set_protocol(std::string_view value);
    void set_username(std::string_view value);
    void set_password(std::string_view value);
    void set_host(std::string_view value, ToAscii to_ascii = nullptr) { _set_host(value, to_ascii, false); }
    void set_hostname(std::string_view value, ToAscii to_ascii = nullptr) { _set_host(value, to_ascii, true); }
    void set_port(std::string_view value);
    void set_path(std::string_view value);
    void set_query(std::string_view value);
    void set_fragment(std::string_view value);

private:
    struct Hooks {
        ToAscii     to_ascii = nullptr;
        EncodeQuery encode_query;
    };

    bool _is_slash(char c) const { return c == '/' || (c == '\\' && special()); }
    bool _no_credentials() const { return host.empty() || scheme == "file"; }
    size_t _authority_end(std::string_view s) const {
        size_t i = 0;
        while (i < s.size() && s[i] != '?' && s[i] != '#' && !_is_slash(s[i])) ++i;
        return i;
    }
    // Before the colon of the port
    static size_t _host_end(std::string_view s) {
        size_t i = 0;
        for (bool brackets = false; i < s.size() && (s[i] != ':' || brackets); ++i) brackets = s[i] == '[' || (brackets && s[i] != ']');
        return i;
    }

    // Each reads the text from its part on to the end
    bool _parse(std::string_view s, const Url* base, const Hooks& hooks);
    bool _relative(std::string_view s, const Url& base, const Hooks& hooks);
    bool _authority(std::string_view s, const Hooks& hooks);
    bool _file(std::string_view s, const Url* base, const Hooks& hooks);
    bool _file_host(std::string_view s, const Hooks& hooks);
    void _path_start(std::string_view s, const Hooks& hooks);
    void _segments(std::string_view s, const Hooks& hooks, bool whole = false); // behind the first slash
    void _query_or_fragment(std::string_view s, const Hooks& hooks);
    void _set_host(std::string_view value, ToAscii to_ascii, bool name_only);
    void _set_port(std::string_view s);

    void _take_authority(const Url& from) {
        username = from.username, password = from.password, host = from.host;
        port = from.port, has_host = from.has_host;
    }
    void _drop_segment();
};

namespace data {

enum class Input { Address, Part, Exact };

// U+FFFD for halves of surrogate pairs, which scripts can make; without the characters that the parser skips, unless it is Exact
class Cleaned {
public:
    Cleaned(std::string_view s, Input input) : _view(s) {
        if (input == Input::Address) {
            while (!_view.empty() && static_cast<uint8_t>(_view.front()) <= ' ') _view.remove_prefix(1);
            while (!_view.empty() && static_cast<uint8_t>(_view.back()) <= ' ') _view.remove_suffix(1);
        }
        size_t from = 0;
        for (size_t i = 0; i < _view.size(); ++i) {
            const char c = _view[i];
            const bool half = c == '\xED' && i + 2 < _view.size() && static_cast<uint8_t>(_view[i + 1]) >= 0xA0;
            if (!half && (input == Input::Exact || (c != '\t' && c != '\n' && c != '\r'))) continue;
            _text.append(_view.data() + from, i - from);
            if (half) _text += "\xEF\xBF\xBD", i += 2;
            from = i + 1;
        }
        if (from != 0) _view = _text.append(_view.data() + from, _view.size() - from);
    }
    Cleaned(const Cleaned&) = delete;
    Cleaned& operator=(const Cleaned&) = delete;
    std::string_view view() const { return _view; }

private:
    std::string_view _view;
    std::string      _text;
};

// One part of an IPv4 address: decimal, octal or hexadecimal. Large values stay above 32 bits
constexpr bool ipv4_number(std::string_view s, uint64_t& out) {
    if (s.empty()) return false;
    int base = 10;
    if (s.size() >= 2 && s[0] == '0') {
        base = lower(s[1]) == 'x' ? 16 : 8;
        s.remove_prefix(base == 16 ? 2 : 1);
    }
    out = 0;
    for (const char c : s) {
        const int d = hex(c);
        if (d < 0 || d >= base) return false;
        if (out <= UINT32_MAX) out = out * static_cast<uint64_t>(base) + static_cast<uint64_t>(d);
    }
    return true;
}

constexpr bool ends_in_number(std::string_view host) {
    if (!host.empty() && host.back() == '.') host.remove_suffix(1);
    const std::string_view last = host.substr(host.rfind('.') + 1);
    if (last.empty() || !is_digit(last[0])) return false;
    uint64_t v = 0;
    return last.find_first_not_of("0123456789") == std::string_view::npos || ipv4_number(last, v);
}

inline bool parse_ipv4(std::string_view s, std::string& out) {
    if (!s.empty() && s.back() == '.') s.remove_suffix(1);
    uint64_t address = 0, last = 0;
    int parts = 0;
    for (size_t from = 0; from <= s.size(); ++parts) {
        const size_t dot = s.find('.', from), to = dot == std::string_view::npos ? s.size() : dot;
        if (parts == 4 || last > 255 || !ipv4_number(s.substr(from, to - from), last)) return false;
        if (to < s.size()) address = address << 8 | last;
        from = to + 1;
    }
    const int bits = 8 * (5 - parts); // that the last part has
    if (last >> bits != 0) return false;
    address = address << bits | last;
    out.clear();
    for (int shift = 24; shift >= 0; shift -= 8) (out += std::to_string(address >> shift & 255)) += shift ? "." : "";
    return true;
}

inline bool parse_ipv6(std::string_view s, std::string& out) {
    uint16_t a[8] = {};
    int count = 0, gap = -1;
    size_t i = 0;
    const auto at = [&](size_t k) { return k < s.size() ? s[k] : '\0'; };
    if (at(0) == ':') {
        if (at(1) != ':') return false;
        i = 2, gap = 0;
    }
    while (i < s.size()) {
        if (count == 8) return false;
        if (s[i] == ':') {
            if (gap >= 0) return false;
            gap = count, ++i;
            continue;
        }
        const size_t from = i;
        unsigned v = 0;
        while (i < s.size() && i - from < 4 && hex(s[i]) >= 0) v = v << 4 | static_cast<unsigned>(hex(s[i++]));
        if (at(i) == '.') { // four decimal numbers without leading zeros
            if (i == from || count > 6) return false;
            i = from;
            for (int k = 0; k < 4; ++k) {
                if (k > 0 && at(i++) != '.') return false;
                const size_t first = i;
                unsigned byte = 0;
                while (is_digit(at(i)) && i - first < 4) byte = byte * 10 + static_cast<unsigned>(s[i++] - '0');
                if (i == first || byte > 255 || (s[first] == '0' && i - first > 1)) return false;
                a[count + k / 2] = static_cast<uint16_t>(a[count + k / 2] << 8 | byte);
            }
            if (i < s.size()) return false;
            count += 2;
            break;
        }
        a[count++] = static_cast<uint16_t>(v);
        if (i < s.size() && (s[i] != ':' || ++i == s.size())) return false;
    }
    if (gap < 0 && count != 8) return false;
    if (gap >= 0 && count == 8) return false;
    if (gap >= 0) {
        for (int k = 0; k < count - gap; ++k) a[7 - k] = std::exchange(a[count - 1 - k], uint16_t(0));
    }
    // The longest run of zeros, two at least, becomes ::
    int run = -1, length = 1;
    for (int k = 0, e = 0; k < 8; k = e + 1) {
        for (e = k; e < 8 && a[e] == 0;) ++e;
        if (e - k > length) run = k, length = e - k;
    }
    out = "[";
    for (int k = 0; k < 8; ++k) {
        if (k == run) {
            out += k ? ":" : "::";
            k += length - 1;
            continue;
        }
        for (int shift = 12, any = 0; shift >= 0; shift -= 4) {
            const int d = a[k] >> shift & 15;
            if (d || any || !shift) out.push_back("0123456789abcdef"[d]), any = 1;
        }
        if (k < 7) out.push_back(':');
    }
    out.push_back(']');
    return true;
}

inline bool parse_host(std::string_view s, bool special, ToAscii to_ascii, std::string& out) {
    if (!s.empty() && s[0] == '[') return s.size() > 1 && s.back() == ']' && parse_ipv6(s.substr(1, s.size() - 2), out);
    if (!special) {
        if (any_in(s, kForbiddenHost)) return false;
        out.clear();
        encode(s, Part::Opaque, out);
        return true;
    }
    std::string name, ascii;
    if (s.find('%') != std::string_view::npos) s = name = decode(s);
    bool plain = true;
    for (size_t i = 0; i < s.size(); ++i) plain = plain && static_cast<uint8_t>(s[i]) < 0x80 && !(s[i] == '-' && i >= 3 && s[i - 1] == '-' && lower(s[i - 2]) == 'n');
    if (plain || !to_ascii) {
        ascii = s;
        for (char& c : ascii) c = lower(c);
    } else if (!to_ascii(s, ascii)) {
        return false;
    }
    if (ascii.empty() || any_in(ascii, kForbiddenDomain)) return false;
    if (ends_in_number(ascii)) return parse_ipv4(ascii, out);
    out = std::move(ascii);
    return true;
}

// C: or, if `written` by a person, C|
constexpr bool is_drive(std::string_view s, bool written) { return s.size() == 2 && is_alpha(s[0]) && (s[1] == ':' || (written && s[1] == '|')); }
constexpr bool starts_with_drive(std::string_view s) {
    return is_drive(s.substr(0, 2), true) && (s.size() == 2 || s[2] == '/' || s[2] == '\\' || s[2] == '?' || s[2] == '#');
}

// Of a segment that is . or .. in any spelling, else 0
constexpr int dots(std::string_view s) {
    int n = 0;
    for (; !s.empty() && n < 3; ++n) {
        const bool escaped = s.size() >= 3 && s[0] == '%' && s[1] == '2' && lower(s[2]) == 'e';
        if (!escaped && s[0] != '.') return 0;
        s.remove_prefix(escaped ? 3 : 1);
    }
    return n < 3 ? n : 0;
}

// The digits at the start as a port; -1 without digits, -2 if it is too large
constexpr int port_of(std::string_view s, size_t& digits) {
    int v = -1;
    for (digits = 0; digits < s.size() && is_digit(s[digits]); ++digits)
        if (v != -2 && (v = (v < 0 ? 0 : v) * 10 + (s[digits] - '0')) > 65535) v = -2;
    return v;
}

} // namespace data

inline std::string Url::href(bool with_fragment) const {
    std::string out;
    out.reserve(scheme.size() + username.size() + password.size() + host.size() + path.size() + query.size() + fragment.size() + 16);
    (out += scheme) += ':';
    if (has_host) {
        out += "//";
        if (!username.empty() || !password.empty()) {
            out += username;
            if (!password.empty()) (out += ':') += password;
            out += '@';
        }
        out += host;
        if (port >= 0) (out += ':') += std::to_string(port);
    } else if (!opaque && path.size() > 1 && path[1] == '/') {
        out += "/."; // or the path would be read as a host
    }
    out += path;
    if (has_query) (out += '?') += query;
    if (has_fragment && with_fragment) (out += '#') += fragment;
    return out;
}

inline std::string Url::origin(ToAscii to_ascii) const {
    if (scheme == "blob") {
        Url inner;
        return inner.parse(path, nullptr, to_ascii) && (inner.scheme == "http" || inner.scheme == "https") ? inner.origin() : "null";
    }
    return default_port(scheme) > 0 ? scheme + "://" + host_port() : "null";
}

inline bool Url::parse(std::string_view input, const Url* base, ToAscii to_ascii, EncodeQuery encode_query) {
    const data::Cleaned cleaned(input, data::Input::Address);
    Url next;
    if (!next._parse(cleaned.view(), base, {to_ascii, encode_query})) return false;
    *this = std::move(next);
    return true;
}

inline bool Url::_parse(std::string_view s, const Url* base, const Hooks& hooks) {
    size_t n = 0;
    if (!s.empty() && data::is_alpha(s[0]))
        while (n < s.size() && (data::is_alpha(s[n]) || data::is_digit(s[n]) || s[n] == '+' || s[n] == '-' || s[n] == '.')) ++n;
    if (n == 0 || n == s.size() || s[n] != ':') {
        if (!base || (base->opaque && (s.empty() || s[0] != '#'))) return false;
        return base->scheme == "file" ? _file(s, base, hooks) : _relative(s, *base, hooks);
    }
    scheme = s.substr(0, n);
    for (char& c : scheme) c = data::lower(c);
    s.remove_prefix(n + 1);
    if (scheme == "file") return _file(s, base && base->scheme == "file" ? base : nullptr, hooks);
    if (special()) {
        if (base && base->scheme == scheme && s.substr(0, 2) != "//") return _relative(s, *base, hooks);
        while (!s.empty() && _is_slash(s[0])) s.remove_prefix(1);
        return _authority(s, hooks);
    }
    if (s.substr(0, 2) == "//") return _authority(s.substr(2), hooks);
    if (!s.empty() && s[0] == '/') {
        _segments(s.substr(1), hooks);
        return true;
    }
    opaque = true;
    size_t end = s.find_first_of("?#");
    if (end == std::string_view::npos) end = s.size();
    const bool space = end > 0 && end < s.size() && s[end - 1] == ' ';
    encode(s.substr(0, end - space), Part::Opaque, path);
    if (space) path += "%20"; // that it stays when the rest is taken away
    _query_or_fragment(s.substr(end), hooks);
    return true;
}

inline bool Url::_relative(std::string_view s, const Url& base, const Hooks& hooks) {
    scheme = base.scheme;
    if (!s.empty() && _is_slash(s[0])) {
        if (s.size() > 1 && _is_slash(s[1])) {
            s.remove_prefix(2);
            while (special() && !s.empty() && _is_slash(s[0])) s.remove_prefix(1);
            return _authority(s, hooks);
        }
        _take_authority(base);
        _segments(s.substr(1), hooks);
        return true;
    }
    _take_authority(base);
    path = base.path, opaque = base.opaque;
    if (s.empty() || s[0] == '#') query = base.query, has_query = base.has_query;
    if (!s.empty() && s[0] != '?' && s[0] != '#') {
        _drop_segment();
        _segments(s, hooks);
    } else {
        _query_or_fragment(s, hooks);
    }
    return true;
}

inline bool Url::_authority(std::string_view s, const Hooks& hooks) {
    const size_t end = _authority_end(s);
    std::string_view name = s.substr(0, end);
    if (const size_t at = name.rfind('@'); at != std::string_view::npos) {
        const std::string_view credentials = name.substr(0, at);
        const size_t colon = credentials.find(':');
        encode(credentials.substr(0, colon), Part::Credentials, username);
        if (colon != std::string_view::npos) encode(credentials.substr(colon + 1), Part::Credentials, password);
        name.remove_prefix(at + 1);
        if (name.empty()) return false;
    }
    const size_t colon = _host_end(name);
    if (colon == 0 && (special() || !name.empty())) return false;
    if (!data::parse_host(name.substr(0, colon), special(), hooks.to_ascii, host)) return false;
    has_host = true;
    if (colon < name.size()) {
        size_t digits = 0;
        port = data::port_of(name.substr(colon + 1), digits);
        if (port == -2 || colon + 1 + digits != name.size()) return false;
        if (port == default_port(scheme)) port = -1;
    }
    _path_start(s.substr(end), hooks);
    return true;
}

inline bool Url::_file(std::string_view s, const Url* base, const Hooks& hooks) {
    scheme = "file";
    has_host = true;
    if (!s.empty() && _is_slash(s[0])) {
        s.remove_prefix(1);
        if (!s.empty() && _is_slash(s[0])) return _file_host(s.substr(1), hooks);
        if (base) {
            host = base->host;
            const std::string_view first = std::string_view(base->path).substr(0, 4);
            if (!data::starts_with_drive(s) && first.size() >= 3 && data::is_drive(first.substr(1, 2), false) && (first.size() == 3 || first[3] == '/'))
                path = first.substr(0, 3);
        }
    } else if (base) {
        host = base->host, path = base->path;
        if (s.empty() || s[0] == '#') query = base->query, has_query = base->has_query;
        if (s.empty() || s[0] == '?' || s[0] == '#') {
            _query_or_fragment(s, hooks);
            return true;
        }
        if (data::starts_with_drive(s)) path.clear();
        else _drop_segment();
    }
    _segments(s, hooks);
    return true;
}

inline bool Url::_file_host(std::string_view s, const Hooks& hooks) {
    const size_t end = _authority_end(s);
    if (data::is_drive(s.substr(0, end), true)) {
        _segments(s, hooks);
        return true;
    }
    if (end != 0 && !data::parse_host(s.substr(0, end), true, hooks.to_ascii, host)) return false;
    if (host == "localhost") host.clear();
    _path_start(s.substr(end), hooks);
    return true;
}

inline void Url::_path_start(std::string_view s, const Hooks& hooks) {
    if (!s.empty() && _is_slash(s[0])) _segments(s.substr(1), hooks);
    else if (special()) _segments(s, hooks);
    else _query_or_fragment(s, hooks);
}

inline void Url::_drop_segment() {
    if (scheme == "file" && path.size() == 3 && data::is_drive(std::string_view(path).substr(1), false)) return;
    const size_t slash = path.rfind('/');
    path.resize(slash == std::string::npos ? 0 : slash);
}

inline void Url::_segments(std::string_view s, const Hooks& hooks, bool whole) {
    size_t end = whole ? s.size() : s.find_first_of("?#");
    if (end == std::string_view::npos) end = s.size();
    path.reserve(path.size() + end + 1);
    const bool backslash = special();
    for (size_t from = 0; from <= end;) {
        size_t to = from;
        while (to < end && s[to] != '/' && (s[to] != '\\' || !backslash)) ++to;
        const std::string_view segment = s.substr(from, to - from);
        const int dots = segment.empty() || (segment[0] != '.' && segment[0] != '%') ? 0 : data::dots(segment);
        if (dots == 2) _drop_segment();
        if (dots == 0) {
            const bool drive = path.empty() && scheme == "file" && data::is_drive(segment, true);
            path.push_back('/');
            encode(segment, Part::Path, path);
            if (drive) path.back() = ':';
        } else if (to == end) {
            path.push_back('/');
        }
        from = to + 1;
    }
    _query_or_fragment(s.substr(end), hooks);
}

inline void Url::_query_or_fragment(std::string_view s, const Hooks& hooks) {
    if (!s.empty() && s[0] == '?') {
        const size_t hash = s.find('#'), end = hash == std::string_view::npos ? s.size() : hash;
        const Part part = special() ? Part::SpecialQuery : Part::Query;
        has_query = true;
        query.clear();
        if (hooks.encode_query.call && special() && scheme != "ws" && scheme != "wss") {
            std::string bytes;
            hooks.encode_query.call(hooks.encode_query.context, s.substr(1, end - 1), bytes);
            encode(bytes, part, query);
        } else {
            encode(s.substr(1, end - 1), part, query);
        }
        s.remove_prefix(end);
    }
    if (!s.empty()) {
        has_fragment = true;
        fragment.clear();
        encode(s.substr(1), Part::Fragment, fragment);
    }
}

inline void Url::set_protocol(std::string_view value) {
    const data::Cleaned cleaned(value, data::Input::Part);
    std::string_view s = cleaned.view();
    s = s.substr(0, s.find(':'));
    if (s.empty() || !data::is_alpha(s[0])) return;
    std::string next;
    for (const char c : s) {
        if (!data::is_alpha(c) && !data::is_digit(c) && c != '+' && c != '-' && c != '.') return;
        next.push_back(data::lower(c));
    }
    if ((default_port(next) >= 0) != special()) return;
    if (next == "file" && (!username.empty() || !password.empty() || port >= 0)) return;
    if (scheme == "file" && host.empty()) return;
    scheme = std::move(next);
    if (port == default_port(scheme)) port = -1;
}

inline void Url::set_username(std::string_view value) {
    if (_no_credentials()) return;
    username.clear();
    encode(data::Cleaned(value, data::Input::Exact).view(), Part::Credentials, username);
}

inline void Url::set_password(std::string_view value) {
    if (_no_credentials()) return;
    password.clear();
    encode(data::Cleaned(value, data::Input::Exact).view(), Part::Credentials, password);
}

inline void Url::_set_host(std::string_view value, ToAscii to_ascii, bool name_only) {
    if (opaque) return;
    const data::Cleaned cleaned(value, data::Input::Part);
    const std::string_view s = cleaned.view().substr(0, _authority_end(cleaned.view()));
    std::string next;
    if (scheme == "file") {
        if (!s.empty() && !data::parse_host(s, true, to_ascii, next)) return;
        host = next == "localhost" ? std::string() : std::move(next);
        has_host = true;
        return;
    }
    const size_t colon = _host_end(s);
    if (colon < s.size() && (colon == 0 || name_only)) return;
    if (colon == 0 && (special() || !username.empty() || !password.empty() || port >= 0)) return;
    if (!data::parse_host(s.substr(0, colon), special(), to_ascii, next)) return;
    host = std::move(next);
    has_host = true;
    if (colon < s.size()) _set_port(s.substr(colon + 1));
}

inline void Url::_set_port(std::string_view s) {
    size_t digits = 0;
    const int next = data::port_of(s, digits);
    if (next >= 0) port = next == default_port(scheme) ? -1 : next;
}

inline void Url::set_port(std::string_view value) {
    if (_no_credentials()) return;
    if (value.empty()) port = -1;
    else _set_port(data::Cleaned(value, data::Input::Part).view());
}

inline void Url::set_path(std::string_view value) {
    if (opaque) return;
    const data::Cleaned cleaned(value, data::Input::Part);
    const std::string_view s = cleaned.view();
    path.clear();
    if (!s.empty() && _is_slash(s[0])) _segments(s.substr(1), {}, true);
    else if (special() || !s.empty() || !has_host) _segments(s, {}, true);
}

inline void Url::set_query(std::string_view value) {
    query.clear();
    has_query = !value.empty();
    if (!value.empty() && value[0] == '?') value.remove_prefix(1);
    encode(data::Cleaned(value, data::Input::Part).view(), special() ? Part::SpecialQuery : Part::Query, query);
}

inline void Url::set_fragment(std::string_view value) {
    fragment.clear();
    has_fragment = !value.empty();
    if (!value.empty() && value[0] == '#') value.remove_prefix(1);
    encode(data::Cleaned(value, data::Input::Part).view(), Part::Fragment, fragment);
}

} // namespace url
