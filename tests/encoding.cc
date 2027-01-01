// Tests of the encodings, on the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "encoding/encoding.h"
#include "unicode/text.h"

#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <utility>

namespace {

int failed = 0;

#define CHECK(cond) ((cond) ? void() : void((++failed, std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond))))

using namespace encoding;

struct Fnv {
    uint64_t sum = 0xcbf29ce484222325u;
    void add(std::string_view s) {
        for (const char c : s) sum = (sum ^ static_cast<uint8_t>(c)) * 0x100000001b3u;
    }
};

std::string decoded(Encoding e, std::string_view bytes, size_t piece = 0) {
    StreamDecoder d(e);
    std::string out;
    for (size_t i = 0; piece && i < bytes.size(); i += piece) d.decode(bytes.substr(i, piece), out, false);
    d.decode(piece ? std::string_view() : bytes, out, true);
    return out;
}

// All pairs of bytes, and all characters of the first plane. The sums are from a second implementation of the standard
void test_all_characters() {
    const struct {
        const char* label;
        uint64_t decoded, encoded;
    } sums[] = {
        {"gbk", 0xfaa1d3918a1c45d2u, 0x8300003f8d900285u},    {"gb18030", 0xfaa1d3918a1c45d2u, 0x3b157b51c28dbeb1u},
        {"big5", 0x8d8b0a1e381225b2u, 0xbbfcfdeca9f50a47u},   {"euc-jp", 0x7049b46e4e25ce53u, 0x3200c7904ae0dfb8u},
        {"shift_jis", 0x3b6241e3bc9a8cf1u, 0x8f64c1682e9ac659u}, {"euc-kr", 0x6fe6c2595c6e82f0u, 0x68491477ce3460dau},
    };
    for (const auto& want : sums) {
        const Encoding e = encoding_of_label(want.label);
        Fnv in, out;
        bool pieces = true;
        for (int a = 0; a < 256; ++a)
            for (int b = 0; b < 256; ++b) {
                const char bytes[] = {static_cast<char>(a), static_cast<char>(b), 'A'};
                const std::string text = decoded(e, {bytes, 3});
                in.add(text);
                pieces = pieces && decoded(e, {bytes, 3}, 1) == text;
            }
        for (uint32_t c = 0; c < 0x10000; ++c) {
            if (c >= 0xD800 && c <= 0xDFFF) continue;
            std::string text;
            utf8::append(text, c);
            out.add(encode_text(text, e));
        }
        if (in.sum != want.decoded || out.sum != want.encoded) std::fprintf(stderr, "  %s: %llx %llx\n", want.label, static_cast<unsigned long long>(in.sum), static_cast<unsigned long long>(out.sum));
        CHECK(in.sum == want.decoded && out.sum == want.encoded && pieces);
    }
    // Four bytes each: every character beyond the first plane comes back
    bool same = true;
    for (uint32_t c = 0x10000; c < 0x110000; c += 61) {
        std::string text;
        utf8::append(text, c);
        const std::string bytes = encode_text(text, Encoding::Gb18030);
        same = same && bytes.size() == 4 && decoded(Encoding::Gb18030, bytes) == text && decoded(Encoding::Gb18030, bytes, 1) == text;
    }
    CHECK(same);
}

void test_single_bytes() {
    int count = 0;
    for (int i = static_cast<int>(Encoding::Ibm866); i <= static_cast<int>(Encoding::XMacCyrillic); ++i, ++count) {
        const auto e = static_cast<Encoding>(i);
        bool same = encoding_of_label(encoding_name(e)) == e;
        for (int b = 0; b < 256; ++b) {
            const std::string byte(1, static_cast<char>(b)), text = decoded(e, byte);
            same = same && (text == "\uFFFD" || encode_text(text, e) == byte);
        }
        CHECK(same);
    }
    CHECK(count == 28);
    CHECK(decoded(encoding_of_label(" Latin1\n"), "\x80\x85\x9F\xE9\x81") == "€…Ÿé\u0081");
    CHECK(decoded(encoding_of_label("koi8-r"), "\xF0\xD2\xC9\xD7\xC5\xD4") == "Привет");
    CHECK(decoded(encoding_of_label("x-user-defined"), "a\x80\xFF") == "a\uF780\uF7FF" && encode_text("a\uF7FF\u00FF", Encoding::XUserDefined) == "a\xFF&#255;");
}

void test_utf() {
    // One U+FFFD for the longest start of a character
    const std::pair<std::string_view, std::string_view> texts[] = {
        {"a\xC3\xA9\xE2\x82\xAC\xF0\x9F\x98\x80z", "aé€😀z"},
        {"\xC0\x80|\xE0\x80\x80|\xED\xA0\x80|\xF4\x90\x80\x80|\xFF", "\uFFFD\uFFFD|\uFFFD\uFFFD\uFFFD|\uFFFD\uFFFD\uFFFD|\uFFFD\uFFFD\uFFFD\uFFFD|\uFFFD"},
        {"\xE2\x82|\xF0\x9F\x98|\xF0\x9F|\xE2\x28\xA1", "\uFFFD|\uFFFD|\uFFFD|\uFFFD(\uFFFD"},
        {"\xE2\x82", "\uFFFD"},
        {"\xF0\x9F\x98\xF0\x9F\x98\x80", "\uFFFD😀"},
    };
    for (const auto& [bytes, text] : texts) {
        CHECK(decoded(Encoding::Utf8, bytes) == text);
        for (size_t piece = 1; piece < 5; ++piece) CHECK(decoded(Encoding::Utf8, bytes, piece) == text);
        CHECK(utf8::is_valid(bytes.data(), bytes.size()) == (bytes == text) && utf8::is_valid(text.data(), text.size()));
        std::string out;
        CHECK(StreamDecoder(Encoding::Utf8, true).decode(bytes, out, true) == (bytes == text));
    }
    const std::string_view wide("a\0\x3D\xD8\x00\xDE\x3D\xD8z\0\x00\xDC\x41", 13);
    for (size_t piece = 0; piece < 5; ++piece) CHECK(decoded(Encoding::Utf16le, wide, piece) == "a😀\uFFFDz\uFFFD\uFFFD");
    CHECK(decoded(Encoding::Utf16be, std::string_view("\xD8\x3D\0a", 4)) == "\uFFFDa");
    CHECK(decoded(Encoding::Replacement, "<script>") == "\uFFFD" && decoded(Encoding::Replacement, "").empty());

    Encoding used = Encoding::None;
    CHECK(decode_text("\xEF\xBB\xBFé", Encoding::Windows1252, &used) == "é" && used == Encoding::Utf8);
    CHECK(decode_text(std::string_view("\xFF\xFE\xE9\0", 4), Encoding::Utf8, &used) == "é" && used == Encoding::Utf16le);
    std::string bytes("\xFE\xFF\0\xE9", 4), plain = "\xE9";
    decode_in_place(bytes, Encoding::Utf8, &used);
    CHECK(bytes == "é" && used == Encoding::Utf16be);
    decode_in_place(plain, Encoding::Windows1252, &used);
    CHECK(plain == "é" && used == Encoding::Windows1252);
}

void test_iso_2022_jp() {
    const std::pair<std::string_view, std::string_view> texts[] = {
        {"a\x1B$B$\"\x1B(Bb", "aあb"},
        {"\x1B(J\\~\x1B(I1\x1B(B~", "¥‾ｱ~"},
        {"\x1B$A", "\uFFFD$A"},
        {"\x1B$B$\x1B(B", "\uFFFD"},
        {"\x1B(B\x1B(Ba", "\uFFFDa"}, // nothing between them
        {"\x1B", "\uFFFD"},
        {"\x1B$", "\uFFFD$"},
        {"\x0E\xA4", "\uFFFD\uFFFD"},
    };
    for (const auto& [bytes, text] : texts)
        for (size_t piece = 0; piece < 3; ++piece) CHECK(decoded(Encoding::Iso2022Jp, bytes, piece) == text);
    CHECK(encode_text("aあ¥ｱ\x1B😀", Encoding::Iso2022Jp) == "a\x1B$B$\"\x1B(J\\\x1B$B%\"\x1B(B&#65533;&#128512;");
}

void test_labels() {
    CHECK(encoding_of_label("UTF8") == Encoding::Utf8 && encoding_of_label("iso-8859-1") == Encoding::Windows1252 && encoding_of_label("gb2312") == Encoding::Gbk);
    CHECK(encoding_of_label("utf-7") == Encoding::None && encoding_of_label("") == Encoding::None && encoding_of_label("hz-gb-2312") == Encoding::Replacement);
    CHECK(output_encoding(Encoding::Utf16le) == Encoding::Utf8 && output_encoding(Encoding::Big5) == Encoding::Big5);
    CHECK(encoding_name(Encoding::ShiftJis) == "Shift_JIS" && encoding_name(Encoding::Utf8) == "UTF-8" && encoding_name(Encoding::Utf16le) == "UTF-16LE");
    CHECK(encode_text("é😀\xED\xA0\x80", Encoding::Windows1252) == "\xE9&#128512;&#65533;");
}

} // namespace

int main() {
    test_all_characters();
    test_single_bytes();
    test_utf();
    test_iso_2022_jp();
    test_labels();
    if (failed == 0) std::puts("Encodings are right");
    return failed != 0;
}
