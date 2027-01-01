// Tests of the URL parser, on the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// usage: test-url [the directory url/resources of the web-platform-tests]

#include "encoding/encoding.h"
#include "unicode/host.h"
#include "url/url.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

int failed = 0;

void check(const std::string& what, std::string_view got, std::string_view want) {
    if (got == want) return;
    ++failed;
    std::printf("FAIL %s: \"%.*s\", not \"%.*s\"\n", what.c_str(), static_cast<int>(got.size()), got.data(), static_cast<int>(want.size()), want.data());
}

bool to_ascii(std::string_view name, std::string& out) { return utf8::host_to_ascii(name, out); }

void set(url::Url& u, std::string_view attribute, std::string_view v) {
    if (attribute == "protocol") u.set_protocol(v);
    else if (attribute == "username") u.set_username(v);
    else if (attribute == "password") u.set_password(v);
    else if (attribute == "host") u.set_host(v, to_ascii);
    else if (attribute == "hostname") u.set_hostname(v, to_ascii);
    else if (attribute == "port") u.set_port(v);
    else if (attribute == "pathname") u.set_path(v);
    else if (attribute == "search") u.set_query(v);
    else if (attribute == "hash") u.set_fragment(v);
    else if (attribute == "href") u.parse(v, nullptr, to_ascii);
    else check("attribute", attribute, "one that is known");
}

std::string get(const url::Url& u, std::string_view attribute) {
    if (attribute == "href") return u.href();
    if (attribute == "origin") return u.origin(to_ascii);
    if (attribute == "protocol") return u.scheme + ":";
    if (attribute == "username") return u.username;
    if (attribute == "password") return u.password;
    if (attribute == "host") return u.host_port();
    if (attribute == "hostname") return u.host;
    if (attribute == "port") return u.port < 0 ? "" : std::to_string(u.port);
    if (attribute == "pathname") return u.path;
    if (attribute == "search") return u.query.empty() ? "" : "?" + u.query;
    if (attribute == "hash") return u.fragment.empty() ? "" : "#" + u.fragment;
    return "no such attribute";
}

// Address, base, attribute that is set, its value, href afterwards; nullptr: none, or no URL
const struct {
    const char *input, *base, *attribute, *value, *href;
} kCases[] = {
    {" \011HTTP://A.b\012/x y/\360\237\230\200\?a b'#` ", nullptr, nullptr, nullptr, "http://a.b/x%20y/%F0%9F%98%80\?a%20b%27#%60"},
    {"http://h", nullptr, nullptr, nullptr, "http://h/"},
    {"http:h", nullptr, nullptr, nullptr, "http://h/"},
    {"http:\\\\h\\a\\..\\b", nullptr, nullptr, nullptr, "http://h/b"},
    {"http://u:p:q@@h:80/", nullptr, nullptr, nullptr, "http://u:p%3Aq%40@h/"},
    {"http://@h", nullptr, nullptr, nullptr, "http://h/"},
    {"http://:@h", nullptr, nullptr, nullptr, "http://h/"},
    {"https://h:443/", nullptr, nullptr, nullptr, "https://h/"},
    {"http://h:0080/", nullptr, nullptr, nullptr, "http://h/"},
    {"http://h:0/", nullptr, nullptr, nullptr, "http://h:0/"},
    {"ws://h:80\?q", nullptr, nullptr, nullptr, "ws://h/\?q"},
    {"ftp://h:21/%7Ea", nullptr, nullptr, nullptr, "ftp://h/%7Ea"},
    {"", nullptr, nullptr, nullptr, nullptr},
    {"x", nullptr, nullptr, nullptr, nullptr},
    {"//h", nullptr, nullptr, nullptr, nullptr},
    {"http://", nullptr, nullptr, nullptr, nullptr},
    {"http://a b", nullptr, nullptr, nullptr, nullptr},
    {"http://%zz/", nullptr, nullptr, nullptr, nullptr},
    {"http://a%00b", nullptr, nullptr, nullptr, nullptr},
    {"http://a%", nullptr, nullptr, nullptr, nullptr},
    {"http://h:65536", nullptr, nullptr, nullptr, nullptr},
    {"http://h:8x", nullptr, nullptr, nullptr, nullptr},
    {"http://u@/x", nullptr, nullptr, nullptr, nullptr},
    {"http://:80", nullptr, nullptr, nullptr, nullptr},
    {"http://[::1", nullptr, nullptr, nullptr, nullptr},
    {"http://[1::2::3]", nullptr, nullptr, nullptr, nullptr},
    {"http://[1:2:3:4:5:6:7:8:9]", nullptr, nullptr, nullptr, nullptr},
    {"http://[::1.2.3]", nullptr, nullptr, nullptr, nullptr},
    {"http://[::1.2.3.256]", nullptr, nullptr, nullptr, nullptr},
    {"http://[::01.2.3.4]", nullptr, nullptr, nullptr, nullptr},
    {"http://[::1%eth0]", nullptr, nullptr, nullptr, nullptr},
    {"http://[1:2:3:4:5:6:7:]", nullptr, nullptr, nullptr, nullptr},
    {"http://1.2.3.4.5", nullptr, nullptr, nullptr, nullptr},
    {"http://256.1.1.1", nullptr, nullptr, nullptr, nullptr},
    {"http://4294967296", nullptr, nullptr, nullptr, nullptr},
    {"http://08.1", nullptr, nullptr, nullptr, nullptr},
    {"http://1..2", nullptr, nullptr, nullptr, nullptr},
    {"http://a.1", nullptr, nullptr, nullptr, nullptr},
    {"http://a.0x1g.09", nullptr, nullptr, nullptr, nullptr},
    {"foo://a b", nullptr, nullptr, nullptr, nullptr},
    {"foo://a<b", nullptr, nullptr, nullptr, nullptr},
    {"foo://h:x", nullptr, nullptr, nullptr, nullptr},
    {"1a:b", nullptr, nullptr, nullptr, nullptr},
    {":x", nullptr, nullptr, nullptr, nullptr},
    {"http://a|b", nullptr, nullptr, nullptr, nullptr},
    {"http://a^b", nullptr, nullptr, nullptr, nullptr},
    {"http://1.2.3", nullptr, nullptr, nullptr, "http://1.2.0.3/"},
    {"http://0x7f.1", nullptr, nullptr, nullptr, "http://127.0.0.1/"},
    {"http://0377.0.0.1.", nullptr, nullptr, nullptr, "http://255.0.0.1/"},
    {"http://4294967295", nullptr, nullptr, nullptr, "http://255.255.255.255/"},
    {"http://0x", nullptr, nullptr, nullptr, "http://0.0.0.0/"},
    {"http://1.2.3.4x", nullptr, nullptr, nullptr, "http://1.2.3.4x/"},
    {"http://%31%2e2.3.4", nullptr, nullptr, nullptr, "http://1.2.3.4/"},
    {"foo://1.2.3", nullptr, nullptr, nullptr, "foo://1.2.3"},
    {"http://[1:0:0:4:0:0:0:8]", nullptr, nullptr, nullptr, "http://[1:0:0:4::8]/"},
    {"http://[::ffff:1.2.3.4]", nullptr, nullptr, nullptr, "http://[::ffff:102:304]/"},
    {"http://[0:0:0:0:0:0:0:0]", nullptr, nullptr, nullptr, "http://[::]/"},
    {"http://[1:2:3:4:5:6:7::]", nullptr, nullptr, nullptr, "http://[1:2:3:4:5:6:7:0]/"},
    {"http://[ABCD::]:81", nullptr, nullptr, nullptr, "http://[abcd::]:81/"},
    {"foo://[1:0::]/", nullptr, nullptr, nullptr, "foo://[1::]/"},
    {"foo://\303\244%C3", nullptr, nullptr, nullptr, "foo://%C3%A4%C3"},
    {"foo://H/\303\244{}", nullptr, nullptr, nullptr, "foo://H/%C3%A4%7B%7D"},
    {"foo:a b", nullptr, nullptr, nullptr, "foo:a b"},
    {"foo:a b \?\303\244 '", nullptr, nullptr, nullptr, "foo:a b%20\?%C3%A4%20'"},
    {"foo:/a/../b", nullptr, nullptr, nullptr, "foo:/b"},
    {"foo:/.//b", nullptr, nullptr, nullptr, "foo:/.//b"},
    {"foo:", nullptr, nullptr, nullptr, "foo:"},
    {"foo://", nullptr, nullptr, nullptr, "foo://"},
    {"javascript:a(\"<b>\")", nullptr, nullptr, nullptr, "javascript:a(\"<b>\")"},
    {"mailto:a@b\?subject=x y", nullptr, nullptr, nullptr, "mailto:a@b\?subject=x%20y"},
    {"data:text/html,<p>\303\244", nullptr, nullptr, nullptr, "data:text/html,<p>%C3%A4"},
    {"http://h/a/./b/%2E/c/%2e%2E/d/..", nullptr, nullptr, nullptr, "http://h/a/b/"},
    {"http://h/..//x", nullptr, nullptr, nullptr, "http://h//x"},
    {"http://h/a/.../b", nullptr, nullptr, nullptr, "http://h/a/.../b"},
    {"http://h/%41%zz\\^|`", nullptr, nullptr, nullptr, "http://h/%41%zz/%5E|%60"},
    {"http://h/\?`{}|^\"<>", nullptr, nullptr, nullptr, "http://h/\?`{}|^%22%3C%3E"},
    {"http://h/\?#", nullptr, nullptr, nullptr, "http://h/\?#"},
    {"http://h/#a#b\?c", nullptr, nullptr, nullptr, "http://h/#a#b\?c"},
    {"file:///C|/a/../..", nullptr, nullptr, nullptr, "file:///C:/"},
    {"file:c:\\x", nullptr, nullptr, nullptr, "file:///c:/x"},
    {"file://localhost/x", nullptr, nullptr, nullptr, "file:///x"},
    {"file://C:/x", nullptr, nullptr, nullptr, "file:///C:/x"},
    {"file://h/C:/../y", nullptr, nullptr, nullptr, "file://h/C:/y"},
    {"file:", nullptr, nullptr, nullptr, "file:///"},
    {"file:////x", nullptr, nullptr, nullptr, "file:////x"},
    {"file://a b/", nullptr, nullptr, nullptr, nullptr},
    {"file:/C|a", nullptr, nullptr, nullptr, "file:///C|a"},
    {"", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/a/b/c\?q"},
    {"#", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/a/b/c\?q#"},
    {"\?", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/a/b/c\?"},
    {"d", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/a/b/d"},
    {"../../../d\?x", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/d\?x"},
    {".", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/a/b/"},
    {"/d", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/d"},
    {"//i/d", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://i/d"},
    {"\\\\i\\d", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://i/d"},
    {"http:d", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/a/b/d"},
    {"http:/d", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/d"},
    {"https:d", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "https://d/"},
    {"foo:d", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "foo:d"},
    {";d", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/a/b/;d"},
    {"d:", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "d:"},
    {"./d:e", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://u:p@h:81/a/b/d:e"},
    {"///i", "http://u:p@h:81/a/b/c\?q#f", nullptr, nullptr, "http://i/"},
    {"x", "foo:a", nullptr, nullptr, nullptr},
    {"#x", "foo:a\?q#y", nullptr, nullptr, "foo:a\?q#x"},
    {"", "foo:a#y", nullptr, nullptr, nullptr},
    {"../x", "foo://h/a/b", nullptr, nullptr, "foo://h/x"},
    {"//i", "foo:/a", nullptr, nullptr, "foo://i"},
    {"..//x", "foo:/a", nullptr, nullptr, "foo:/.//x"},
    {"D|/y", "file:///C:/x", nullptr, nullptr, "file:///D:/y"},
    {"/y", "file:///C:/x/z", nullptr, nullptr, "file:///C:/y"},
    {"..", "file:///C:/x", nullptr, nullptr, "file:///C:/"},
    {"//i/y", "file:///C:/x", nullptr, nullptr, "file://i/y"},
    {"\?q", "file://h/x\?r", nullptr, nullptr, "file://h/x\?q"},
    {"y", "file:", nullptr, nullptr, "file:///y"},
    {"x", "nope", nullptr, nullptr, nullptr},
    {"http://h:81/", nullptr, "protocol", "https:x", "https://h:81/"},
    {"http://h:443/", nullptr, "protocol", "https", "https://h/"},
    {"http://h/", nullptr, "protocol", "foo", "http://h/"},
    {"http://h/", nullptr, "protocol", "1", "http://h/"},
    {"http://u@h/", nullptr, "protocol", "file", "http://u@h/"},
    {"foo://h/", nullptr, "protocol", "b+r", "b+r://h/"},
    {"http://h/", nullptr, "username", "a@:\303\244", "http://a%40%3A%C3%A4@h/"},
    {"http://a:b@h/", nullptr, "username", "", "http://:b@h/"},
    {"http://a:b@h/", nullptr, "password", "", "http://a@h/"},
    {"file:///x", nullptr, "username", "a", "file:///x"},
    {"foo:x", nullptr, "password", "a", "foo:x"},
    {"http://h:81/x", nullptr, "host", "i:82/y", "http://i:82/x"},
    {"http://h:81/x", nullptr, "host", "i", "http://i:81/x"},
    {"http://h:81/x", nullptr, "host", "i:", "http://i:81/x"},
    {"http://h:81/x", nullptr, "host", "i:x", "http://i:81/x"},
    {"http://h/x", nullptr, "host", "", "http://h/x"},
    {"http://h/x", nullptr, "host", "a b", "http://h/x"},
    {"foo://h/x", nullptr, "host", "", "foo:///x"},
    {"foo:x", nullptr, "host", "i", "foo:x"},
    {"http://h:81/", nullptr, "hostname", "i:82", "http://h:81/"},
    {"http://h/", nullptr, "hostname", "0x1", "http://0.0.0.1/"},
    {"file://h/x", nullptr, "host", "", "file:///x"},
    {"file:///x", nullptr, "hostname", "localhost", "file:///x"},
    {"foo://u@h/", nullptr, "host", "", "foo://u@h/"},
    {"http://h/", nullptr, "port", "82x", "http://h:82/"},
    {"http://h:81/", nullptr, "port", "80", "http://h/"},
    {"http://h:81/", nullptr, "port", "", "http://h/"},
    {"http://h:81/", nullptr, "port", "65536", "http://h:81/"},
    {"http://h:81/", nullptr, "port", "x", "http://h:81/"},
    {"file://h/", nullptr, "port", "1", "file://h/"},
    {"http://h/x\?q#f", nullptr, "pathname", "a/../b\?#\303\244", "http://h/b%3F%23%C3%A4\?q#f"},
    {"http://h/x", nullptr, "pathname", "", "http://h/"},
    {"foo://h/x", nullptr, "pathname", "", "foo://h"},
    {"foo:x", nullptr, "pathname", "y", "foo:x"},
    {"foo:/x", nullptr, "pathname", "//y", "foo:/.//y"},
    {"http://h/\?q", nullptr, "search", "\?a'#", "http://h/\?a%27%23"},
    {"foo://h\?q", nullptr, "search", "a'", "foo://h\?a'"},
    {"http://h/\?q#f", nullptr, "search", "", "http://h/#f"},
    {"http://h/", nullptr, "search", "\?", "http://h/\?"},
    {"http://h/#f", nullptr, "hash", "#a b", "http://h/#a%20b"},
    {"http://h/#f", nullptr, "hash", "", "http://h/"},
    {"http://h/", nullptr, "hash", "#", "http://h/#"},
    {"file:a:b/c/../../x", nullptr, nullptr, nullptr, "file:///x"},
    {"file:a:b/c", nullptr, nullptr, nullptr, "file:///a:b/c"},
    {"foo:/x", nullptr, "hostname", "", "foo:///x"},
    {"foo:/.//x", nullptr, "host", "h", "foo://h//x"},
    {"foo://h:0/", nullptr, "protocol", "bar", "bar://h:0/"},
    {"http://h/\303\244%zz", nullptr, "hostname", "\303\244.B", "http://xn--4ca.b/%C3%A4%zz"},
    {"http://h/", nullptr, "username", "a\tb\355\240\200", "http://a%09b%EF%BF%BD@h/"},
    {"http://h/a\355\240\200b\351", nullptr, nullptr, nullptr, "http://h/a%EF%BF%BDb%E9"}, // raw bytes of a server stay
    {"http://xn--\303\244/", nullptr, nullptr, nullptr, nullptr},
    {"http://xn--a\303\244-/", nullptr, nullptr, nullptr, nullptr},
    {"http://h:000000000000000000000080/", nullptr, nullptr, nullptr, "http://h/"},
    {"http://h:99999999999999999999999/", nullptr, nullptr, nullptr, nullptr},
};

void test_cases() {
    for (const auto& c : kCases) {
        const std::string what = std::string(c.input) + (c.base ? std::string(" with base ") + c.base : "") + (c.attribute ? std::string(" ") + c.attribute + " = " + c.value : "");
        url::Url base, u;
        const bool ok = (!c.base || base.parse(c.base, nullptr, to_ascii)) && u.parse(c.input, c.base ? &base : nullptr, to_ascii);
        if (ok && c.attribute) set(u, c.attribute, c.value);
        const std::string got = ok ? u.href() : "no URL";
        check(what, got, c.href ? c.href : "no URL");
        url::Url again;
        if (ok) check("again " + got, again.parse(got, nullptr, to_ascii) ? again.href() : "no URL", got);
    }
}

void encode_query(const void* context, std::string_view s, std::string& bytes) {
    encoding::StreamEncoder encoder(*static_cast<const encoding::Encoding*>(context));
    for (const char *p = s.data(), *end = p + s.size(); p < end;)
        if (const uint32_t missing = encoder.encode(utf8::take_wtf(p, end), bytes)) bytes += "%26%23" + std::to_string(missing) + "%3B";
    encoder.finish(bytes);
}

void test_interface() {
    url::Url u;
    const auto origin = [&](const char* s) { return u.parse(s) ? u.origin(to_ascii) : "no URL"; };
    check("origin", origin("https://u@h:81/x"), "https://h:81");
    check("origin of blob:", origin("blob:https://h/x"), "https://h");
    check("origin of blob: with a name", origin("blob:https:\303\244"), "https://xn--4ca");
    check("origin of others", origin("file:///x") + origin("foo://h") + origin("blob:foo://h"), "nullnullnull");
    check("origin of blob: in blob:", origin("blob:blob:https://h/x"), "null");
    check("a name without the hook", u.parse("http://\303\244/") ? u.href() : "no URL", "no URL");
    const auto parsed = [&](const char* s) {
        const char* what = u.parse(s, &u) ? "" : "no URL, still ";
        return what + u.href();
    };
    parsed("http://h/x");
    check("itself as base", parsed("y?z"), "http://h/y?z");
    check("what is no URL", parsed("http://a b/"), "no URL, still http://h/y?z");
    const encoding::Encoding latin = encoding::encoding_of_label("latin1");
    const auto query = [&](const char* s) { return u.parse(s, nullptr, nullptr, {encode_query, &latin}) ? u.href() : "no URL"; };
    check("query in latin1", query("http://h/\303\244?\303\244'\342\202\254\316\251#\303\244"), "http://h/%C3%A4?%E4%27%80%26%23937%3B#%C3%A4");
    check("query of ws:", query("ws://h/?\303\244"), "ws://h/?%C3%A4");
    check("query of foo:", query("foo:?\303\244"), "foo:?%C3%A4");
    check("decode", url::decode("%41%zz%4%C3%a4%"), "A%zz%4\303\244%");
}

// JSON, as much as the data of the web-platform-tests needs
struct Json {
    char kind = 0; // the first character of the value
    std::string name, text; // no name in an array
    std::vector<Json> items;

    const Json* find(std::string_view wanted) const {
        for (const Json& item : items)
            if (item.name == wanted) return &item;
        return nullptr;
    }
};

class Reader {
public:
    explicit Reader(std::string text) : _s(std::move(text)) {}
    Json value() {
        Json v;
        v.kind = next();
        if (v.kind == '"') {
            v.text = string();
        } else if (v.kind == '{' || v.kind == '[') {
            const char close = v.kind == '{' ? '}' : ']';
            for (++_i; next() != close && next() != 0;) {
                std::string name;
                if (v.kind == '{') name = string(), next(), ++_i;
                v.items.push_back(value());
                v.items.back().name = std::move(name);
                if (next() == ',') ++_i;
            }
            ++_i;
        } else {
            while (_i < _s.size() && std::string_view(",]} \n\r\t").find(_s[_i]) == std::string_view::npos) v.text.push_back(_s[_i++]);
        }
        return v;
    }

private:
    char next() {
        while (_i < _s.size() && (_s[_i] == ' ' || _s[_i] == '\n' || _s[_i] == '\r' || _s[_i] == '\t')) ++_i;
        return _i < _s.size() ? _s[_i] : '\0';
    }
    uint32_t unit() { return static_cast<uint32_t>(std::stoul(_s.substr((_i += 4) - 4, 4), nullptr, 16)); }
    std::string string() {
        std::string out;
        for (++_i; _i < _s.size() && _s[_i] != '"';) {
            if (_s[_i] != '\\') {
                out.push_back(_s[_i++]);
                continue;
            }
            const char c = _s[++_i];
            ++_i;
            constexpr std::string_view kNames = "bfnrt", kBytes = "\b\f\n\r\t";
            if (const size_t k = kNames.find(c); k != std::string_view::npos) {
                out.push_back(kBytes[k]);
            } else if (c == 'u') {
                uint32_t v = unit();
                if (v >> 10 == 0x36 && _s.compare(_i, 2, "\\u") == 0) {
                    const size_t back = _i;
                    _i += 2;
                    if (const uint32_t low = unit(); low >> 10 == 0x37) v = 0x10000 + ((v & 0x3FF) << 10 | (low & 0x3FF));
                    else _i = back;
                }
                utf8::append(out, v);
            } else {
                out.push_back(c);
            }
        }
        ++_i;
        return out;
    }

    std::string _s;
    size_t      _i = 0;
};

Json load(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    std::string text{std::istreambuf_iterator<char>(file), {}};
    if (text.empty()) check("file", path, "one that can be read");
    return Reader(std::move(text)).value();
}

size_t test_web_platform_urls(const std::string& path) {
    size_t n = 0;
    for (const Json& c : load(path).items) {
        if (c.kind != '{') continue;
        const Json &input = *c.find("input"), &from = *c.find("base");
        url::Url base, u;
        const bool based = from.kind == '"';
        const std::string what = "\"" + input.text + "\" with base \"" + from.text + "\"";
        const bool ok = (!based || base.parse(from.text, nullptr, to_ascii)) && u.parse(input.text, based ? &base : nullptr, to_ascii);
        ++n;
        if (c.find("failure")) {
            check(what, ok ? u.href() : "no URL", "no URL");
            continue;
        }
        if (!ok) check(what, "no URL", c.find("href")->text);
        for (const Json& want : c.items)
            if (ok && want.name != "input" && want.name != "base" && want.name != "searchParams" && want.name != "comment") check(what + " " + want.name, get(u, want.name), want.text);
    }
    return n;
}

size_t test_web_platform_setters(const std::string& path) {
    size_t n = 0;
    for (const Json& cases : load(path).items) {
        const std::string& attribute = cases.name;
        if (attribute == "comment") continue;
        for (const Json& c : cases.items) {
            const std::string &href = c.find("href")->text, &value = c.find("new_value")->text, what = href + " " + attribute + " = \"" + value + "\"";
            url::Url u;
            ++n;
            if (!u.parse(href, nullptr, to_ascii)) {
                check(what, "no URL", href);
                continue;
            }
            set(u, attribute, value);
            for (const Json& want : c.find("expected")->items) check(what + ": " + want.name, get(u, want.name), want.text);
        }
    }
    return n;
}

// Seal characters are new in Unicode 18, which the web-platform-tests do not have yet
bool has_seal(std::string_view host) {
    while (!host.empty()) {
        const std::string_view label = host.substr(0, host.find('.'));
        host.remove_prefix(std::min(label.size() + 1, host.size()));
        std::u32string decoded;
        if (label.substr(0, 4) != "xn--" || !utf8::data::from_punycode(std::u32string(label.begin() + 4, label.end()), decoded)) continue;
        for (const char32_t c : decoded)
            if (c >= 0x3D000 && c < 0x3FC40) return true;
    }
    return false;
}

size_t test_web_platform_hosts(const std::string& path) {
    size_t n = 0;
    for (const Json& c : load(path).items) {
        if (c.kind != '{') continue;
        const Json& want = *c.find("output");
        url::Url u;
        const std::string& name = c.find("input")->text;
        if (name.empty()) continue;
        ++n;
        const std::string got = u.parse("https://" + name + "/x", nullptr, to_ascii) ? u.host : "no URL";
        if (want.kind == '"' || !has_seal(got)) check("host " + name, got, want.kind == '"' ? want.text : "no URL");
    }
    return n;
}

size_t test_web_platform_queries(const std::string& path) {
    size_t n = 0;
    for (const Json& c : load(path).items) {
        if (c.kind != '{') continue;
        for (const Json& want : c.find("output")->items) {
            const encoding::Encoding e = encoding::encoding_of_label(want.name);
            url::Url u;
            const bool ok = u.parse("https://h/?" + c.find("input")->text, nullptr, nullptr, {encode_query, &e});
            ++n;
            check(want.name + " " + c.find("input")->text, ok ? u.query : "no URL", want.text);
        }
    }
    return n;
}

} // namespace

int main(int argc, char** argv) {
    test_cases();
    test_interface();
    if (argc > 1) {
        const std::string from = std::string(argv[1]) + "/";
        const size_t urls = test_web_platform_urls(from + "urltestdata.json"), setters = test_web_platform_setters(from + "setters_tests.json");
        const size_t hosts = test_web_platform_hosts(from + "toascii.json") + test_web_platform_hosts(from + "IdnaTestV2.json");
        const size_t queries = test_web_platform_queries(from + "percent-encoding.json");
        std::printf("web-platform-tests: %zu URLs, %zu setters, %zu hosts, %zu queries\n", urls, setters, hosts, queries);
    }
    if (failed) std::printf("url: %d wrong\n", failed);
    else std::printf("url: %zu cases right\n", std::size(kCases));
    return failed != 0;
}
