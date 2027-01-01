// The encodings of the web: labels, decoding to UTF-8 and encoding from it, by the Encoding Standard
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "encoding.h"
#include "tables.h"

#include "../../user/common/decompress.h"
#include "../../rivr/lib/unicode/text.h"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <utility>
#include <vector>

#ifdef __clang__
#pragma clang diagnostic ignored "-Wc23-extensions"
#endif
static constexpr unsigned char kPacked[] = {
#embed "indexes.dat"
};

namespace encoding {

static_assert(std::size(kNames) == static_cast<size_t>(Encoding::XUserDefined) + 1);

namespace {

constexpr uint32_t kNone = ~0u;

// The indexes of the many-byte encodings: character by pointer, 0 = none
struct Indexes {
    std::vector<uint32_t> big5, euc_kr, gb18030, jis0208, jis0212;

    Indexes() {
        std::vector<uint8_t> data(kUnpackedSize);
        size_t size = 0;
        if (!usr::inflate_zlib(kPacked, sizeof(kPacked), data.data(), data.size(), &size)) size = 0;
        const uint8_t *p = data.data(), *end = p + size;
        std::vector<uint32_t>* const all[] = {&big5, &euc_kr, &gb18030, &jis0208, &jis0212};
        for (size_t i = 0; i < std::size(all); ++i) {
            all[i]->resize(kIndexSizes[i]);
            int64_t last = -1;
            for (uint32_t& c : *all[i]) {
                uint32_t v = 0;
                for (int shift = 0; p < end; shift += 7) {
                    v |= (*p & 0x7Fu) << shift;
                    if (!(*p++ & 0x80u)) break;
                }
                if (!v--) continue;
                last += 1 + (v & 1 ? -static_cast<int64_t>(v >> 1) - 1 : static_cast<int64_t>(v >> 1));
                c = static_cast<uint32_t>(last);
            }
        }
    }
};

const Indexes& indexes() {
    static const Indexes* const all = new Indexes;
    return *all;
}

uint32_t at(const std::vector<uint32_t>& index, uint32_t pointer) {
    return pointer < index.size() && index[pointer] ? index[pointer] : kNone;
}

uint32_t gb18030_character(uint32_t pointer) {
    if ((pointer > 39419 && pointer < 189000) || pointer > 1237575) return kNone;
    if (pointer == 7457) return 0xE7C7;
    const auto* r = std::upper_bound(std::begin(kGb18030Ranges), std::end(kGb18030Ranges), pointer, [](uint32_t p, const Range& e) { return p < e.pointer; }) - 1;
    return r->character + pointer - r->pointer;
}

uint32_t gb18030_pointer(uint32_t c) {
    if (c == 0xE7C7) return 7457;
    const auto* r = std::upper_bound(std::begin(kGb18030Ranges), std::end(kGb18030Ranges), c, [](uint32_t v, const Range& e) { return v < e.character; }) - 1;
    return r->pointer + c - r->character;
}

constexpr bool in(int byte, int first, int last) { return byte >= first && byte <= last; }

bool is_single_byte(Encoding e) { return e >= Encoding::Ibm866 && e <= Encoding::XMacCyrillic; }

} // namespace

Encoding encoding_of_label(std::string_view label) {
    constexpr std::string_view kSpace = "\t\n\f\r ";
    const size_t from = std::min(label.find_first_not_of(kSpace), label.size());
    std::string key(label.substr(from, label.find_last_not_of(kSpace) + 1 - from));
    for (char& x : key) x = static_cast<char>(x >= 'A' && x <= 'Z' ? x + 32 : x);
    const auto* l = std::lower_bound(std::begin(kLabels), std::end(kLabels), key, [](const Label& e, const std::string& k) { return e.label < std::string_view(k); });
    return l != std::end(kLabels) && l->label == std::string_view(key) ? l->encoding : Encoding::None;
}

std::string_view encoding_name(Encoding encoding) { return kNames[static_cast<size_t>(encoding)]; }

Encoding output_encoding(Encoding e) {
    return e == Encoding::None || e == Encoding::Replacement || e == Encoding::Utf16be || e == Encoding::Utf16le ? Encoding::Utf8 : e;
}

// The handlers of the standard. A step takes one byte, or kEnd.
struct DecoderSteps {
    static constexpr int kEnd = -1;
    StreamDecoder& d;
    std::string& out;

    void put(uint32_t c) { utf8::append(out, c); }
    void error() {
        if (d._fatal) d._failed = true;
        else out += "\xEF\xBF\xBD";
    }
    // For a pointer of a two-byte character whose second byte is `byte`
    void put_or_error(uint32_t c, int byte) {
        if (c != kNone) return put(c);
        error();
        if (byte < 0x80) step(byte); // it was no part of it
    }

    void utf16(int byte) {
        if (byte == kEnd) {
            if (d._count || d._surrogate) error();
            d._count = 0, d._surrogate = 0;
            return;
        }
        if (!d._count) return d._held[0] = static_cast<uint8_t>(byte), d._count = 1, void();
        d._count = 0;
        const uint32_t unit = d._encoding == Encoding::Utf16be ? d._held[0] * 256u + static_cast<uint32_t>(byte) : static_cast<uint32_t>(byte) * 256u + d._held[0];
        if (const uint32_t first = std::exchange(d._surrogate, 0)) {
            if ((unit & 0xFC00u) == 0xDC00u) return put(0x10000u + ((first & 0x3FFu) << 10) + (unit & 0x3FFu));
            error();
        }
        if ((unit & 0xFC00u) == 0xD800u) d._surrogate = unit;
        else if ((unit & 0xFC00u) == 0xDC00u) error();
        else put(unit);
    }

    void gb18030(int byte) {
        const uint8_t n = d._count, first = d._held[0], second = d._held[1], third = d._held[2];
        if (byte == kEnd) {
            if (n) error();
            d._count = 0;
        } else if (n == 0) {
            if (byte < 0x80) put(static_cast<uint32_t>(byte));
            else if (byte == 0x80) put(0x20AC);
            else if (byte == 0xFF) error();
            else d._held[0] = static_cast<uint8_t>(byte), d._count = 1;
        } else if (n == 1) {
            if (in(byte, 0x30, 0x39)) return d._held[1] = static_cast<uint8_t>(byte), d._count = 2, void();
            d._count = 0;
            const bool trail = in(byte, 0x40, 0x7E) || in(byte, 0x80, 0xFE);
            put_or_error(trail ? at(indexes().gb18030, (first - 0x81u) * 190 + static_cast<uint32_t>(byte) - (byte < 0x7F ? 0x40 : 0x41)) : kNone, byte);
        } else if (n == 2) {
            if (in(byte, 0x81, 0xFE)) return d._held[2] = static_cast<uint8_t>(byte), d._count = 3, void();
            d._count = 0;
            error();
            step(second), step(byte);
        } else {
            d._count = 0;
            if (in(byte, 0x30, 0x39)) {
                const uint32_t c = gb18030_character((first - 0x81u) * 12600 + (second - 0x30u) * 1260 + (third - 0x81u) * 10 + static_cast<uint32_t>(byte) - 0x30);
                return c == kNone ? error() : put(c);
            }
            error();
            step(second), step(third), step(byte);
        }
    }

    // Big5, EUC-JP, Shift_JIS and EUC-KR
    void two_bytes(int byte) {
        const Encoding e = d._encoding;
        if (byte == kEnd) {
            if (d._count) error();
            d._count = 0, d._flag = false;
            return;
        }
        const auto b = static_cast<uint32_t>(byte);
        if (!d._count) {
            if (byte < 0x80 || (byte == 0x80 && e == Encoding::ShiftJis)) return put(b);
            if (e == Encoding::ShiftJis && in(byte, 0xA1, 0xDF)) return put(0xFF61 - 0xA1 + b);
            const bool lead = e == Encoding::EucJp ? byte == 0x8E || byte == 0x8F || in(byte, 0xA1, 0xFE)
                            : e == Encoding::ShiftJis ? in(byte, 0x81, 0x9F) || in(byte, 0xE0, 0xFC) : in(byte, 0x81, 0xFE);
            if (!lead) return error();
            d._held[0] = static_cast<uint8_t>(byte), d._count = 1;
            return;
        }
        const uint32_t lead = d._held[0];
        if (e == Encoding::EucJp) {
            if (lead == 0x8E && in(byte, 0xA1, 0xDF)) return d._count = 0, put(0xFF61 - 0xA1 + b);
            if (lead == 0x8F && in(byte, 0xA1, 0xFE)) return d._flag = true, d._held[0] = static_cast<uint8_t>(byte), void();
        }
        d._count = 0;
        const Indexes& all = indexes();
        uint32_t c = kNone;
        if (e == Encoding::Big5) {
            if (in(byte, 0x40, 0x7E) || in(byte, 0xA1, 0xFE)) {
                const uint32_t pointer = (lead - 0x81) * 157 + b - (byte < 0x7F ? 0x40 : 0x62);
                if (pointer == 1133 || pointer == 1135 || pointer == 1164 || pointer == 1166) {
                    put(pointer < 1164 ? 0xCA : 0xEA);
                    return put(pointer == 1133 || pointer == 1164 ? 0x304 : 0x30C);
                }
                c = at(all.big5, pointer);
            }
        } else if (e == Encoding::EucJp) {
            const auto& index = std::exchange(d._flag, false) ? all.jis0212 : all.jis0208;
            if (in(static_cast<int>(lead), 0xA1, 0xFE) && in(byte, 0xA1, 0xFE)) c = at(index, (lead - 0xA1) * 94 + b - 0xA1);
        } else if (e == Encoding::ShiftJis) {
            if (in(byte, 0x40, 0x7E) || in(byte, 0x80, 0xFC)) {
                const uint32_t pointer = (lead - (lead < 0xA0 ? 0x81 : 0xC1)) * 188 + b - (byte < 0x7F ? 0x40 : 0x41);
                c = pointer >= 8836 && pointer <= 10715 ? 0xE000 - 8836 + pointer : at(all.jis0208, pointer);
            }
        } else if (in(byte, 0x41, 0xFE)) {
            c = at(all.euc_kr, (lead - 0x81) * 190 + b - 0x41);
        }
        put_or_error(c, byte);
    }

    void iso2022jp(int byte) {
        using Jis = StreamDecoder::Jis;
        switch (d._state) {
        case Jis::Ascii:
        case Jis::Roman:
        case Jis::Katakana:
        case Jis::Lead:
            if (byte == kEnd) return;
            if (byte == 0x1B) return d._state = Jis::EscapeStart, void();
            d._flag = false;
            if (d._state == Jis::Katakana) return in(byte, 0x21, 0x5F) ? put(0xFF61u - 0x21 + static_cast<uint32_t>(byte)) : error();
            if (d._state == Jis::Lead) {
                if (!in(byte, 0x21, 0x7E)) return error();
                return d._held[0] = static_cast<uint8_t>(byte), d._state = Jis::Trail, void();
            }
            if (byte > 0x7F || byte == 0x0E || byte == 0x0F) return error();
            if (d._state == Jis::Roman && (byte == 0x5C || byte == 0x7E)) return put(byte == 0x5C ? 0xA5 : 0x203E);
            return put(static_cast<uint32_t>(byte));
        case Jis::Trail: {
            d._state = byte == 0x1B ? Jis::EscapeStart : Jis::Lead;
            const uint32_t c = in(byte, 0x21, 0x7E) ? at(indexes().jis0208, (d._held[0] - 0x21u) * 94 + static_cast<uint32_t>(byte) - 0x21) : kNone;
            return c == kNone ? error() : put(c);
        }
        case Jis::EscapeStart:
            if (byte == 0x24 || byte == 0x28) return d._held[0] = static_cast<uint8_t>(byte), d._state = Jis::Escape, void();
            d._flag = false, d._state = d._output_state;
            error();
            return byte == kEnd ? void() : step(byte);
        case Jis::Escape: {
            const int lead = d._held[0];
            const bool known = lead == 0x28 ? byte == 0x42 || byte == 0x4A || byte == 0x49 : byte == 0x40 || byte == 0x42;
            if (known) {
                d._state = d._output_state = lead == 0x24 ? Jis::Lead : byte == 0x42 ? Jis::Ascii : byte == 0x4A ? Jis::Roman : Jis::Katakana;
                return std::exchange(d._flag, true) ? error() : void();
            }
            d._flag = false, d._state = d._output_state;
            error();
            step(lead);
            return step(byte);
        }
        }
    }

    void step(int byte) {
        switch (d._encoding) {
        case Encoding::Gbk:
        case Encoding::Gb18030: return gb18030(byte);
        case Encoding::Big5:
        case Encoding::EucJp:
        case Encoding::ShiftJis:
        case Encoding::EucKr: return two_bytes(byte);
        case Encoding::Iso2022Jp: return iso2022jp(byte);
        case Encoding::Utf16be:
        case Encoding::Utf16le: return utf16(byte);
        case Encoding::Replacement:
            if (byte != kEnd && !std::exchange(d._flag, true)) error();
            return;
        case Encoding::XUserDefined:
            if (byte != kEnd) put(byte < 0x80 ? static_cast<uint32_t>(byte) : 0xF700u + static_cast<uint32_t>(byte));
            return;
        default: { // one byte each
            if (byte == kEnd) return;
            const uint32_t c = byte < 0x80 ? static_cast<uint32_t>(byte) : kSingleByte[static_cast<size_t>(d._encoding) - static_cast<size_t>(Encoding::Ibm866)][byte - 0x80];
            return c || !byte ? put(c) : error();
        }
        }
    }

    void from_utf8(std::string_view bytes, bool last) {
        size_t i = 0;
        while (d._count && i < bytes.size()) { // goes on with what the last piece began
            char s[4];
            std::memcpy(s, d._held, sizeof(d._held));
            s[d._count] = bytes[i];
            const utf8::Sequence q = utf8::sequence(s, d._count + 1u);
            if (q.cut) {
                d._held[d._count++] = static_cast<uint8_t>(bytes[i++]);
                continue;
            }
            if (q.c != utf8::kInvalid) out.append(s, q.bytes), ++i;
            else error();
            d._count = 0;
        }
        while (i < bytes.size() && !d._failed) {
            const char* const s = bytes.data() + i;
            const size_t left = bytes.size() - i, good = utf8::valid_prefix(s, left);
            out.append(s, good);
            i += good;
            if (good == left) break;
            const utf8::Sequence q = utf8::sequence(s + good, left - good);
            i += q.bytes;
            if (q.cut) std::memcpy(d._held, s + good, q.bytes), d._count = q.bytes;
            else error();
        }
        if (last && d._count) d._count = 0, error();
    }
};

bool StreamDecoder::decode(std::string_view bytes, std::string& out, bool last) {
    DecoderSteps steps{*this, out};
    if (_failed) return false;
    if (_encoding == Encoding::Utf8 || _encoding == Encoding::None) {
        steps.from_utf8(bytes, last);
        return !_failed;
    }
    const bool wide = _encoding == Encoding::Utf16be || _encoding == Encoding::Utf16le || _encoding == Encoding::Replacement;
    for (size_t i = 0; i < bytes.size() && !_failed;) {
        if (!wide && !_count && _encoding != Encoding::Iso2022Jp) {
            const size_t plain = utf8::ascii_prefix(bytes.data() + i, bytes.size() - i);
            out += bytes.substr(i, plain);
            if ((i += plain) == bytes.size()) break;
        }
        steps.step(static_cast<uint8_t>(bytes[i++]));
    }
    if (last && !_failed) {
        // ISO-2022-JP gives bytes back at its end, which need an end of their own
        do steps.step(DecoderSteps::kEnd); while (!_failed && _state >= Jis::Trail);
    }
    return !_failed;
}

double StreamDecoder::save(bool mark) const {
    return static_cast<double>(_held[0] | _held[1] << 8 | _held[2] << 16 | static_cast<uint64_t>(_count) << 24 | static_cast<uint64_t>(_flag) << 26 |
        static_cast<uint64_t>(_state) << 27 | static_cast<uint64_t>(_output_state) << 30 | static_cast<uint64_t>(_surrogate) << 33 | static_cast<uint64_t>(mark) << 49);
}

bool StreamDecoder::restore(double saved) {
    const uint64_t v = saved > 0 && saved < static_cast<double>(uint64_t{1} << 50) ? static_cast<uint64_t>(saved) : 0;
    const uint8_t held[3] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v >> 16)};
    if (_encoding == Encoding::Iso2022Jp) {
        _held[0] = held[0];
        _flag = v >> 26 & 1;
        _state = static_cast<Jis>(std::min<uint64_t>(v >> 27 & 7, static_cast<uint64_t>(Jis::Escape)));
        _output_state = static_cast<Jis>(std::min<uint64_t>(v >> 30 & 7, static_cast<uint64_t>(Jis::Lead)));
    } else { // reads the bytes again, so no number makes a state that cannot be
        std::string bytes, out;
        if (const auto first = static_cast<uint32_t>(v >> 33 & 0xFFFF)) {
            const char high = static_cast<char>(first >> 8), low = static_cast<char>(first);
            bytes += {_encoding == Encoding::Utf16be ? high : low, _encoding == Encoding::Utf16be ? low : high};
        }
        if (v >> 26 & 1) bytes += '\x8F';
        bytes.append(reinterpret_cast<const char*>(held), std::min<size_t>(v >> 24 & 3, sizeof(held)));
        decode(bytes, out, false);
    }
    return v >> 49;
}

Encoding byte_order_mark(std::string_view bytes, size_t& length) {
    const auto starts = [&](std::string_view mark) { return bytes.substr(0, length = mark.size()) == mark; };
    if (starts("\xEF\xBB\xBF")) return Encoding::Utf8;
    if (starts("\xFE\xFF")) return Encoding::Utf16be;
    if (starts("\xFF\xFE")) return Encoding::Utf16le;
    length = 0;
    return Encoding::None;
}

std::string decode_text(std::string_view bytes, Encoding encoding, Encoding* used) {
    size_t mark = 0;
    if (const Encoding e = byte_order_mark(bytes, mark); e != Encoding::None) encoding = e;
    if (used) *used = encoding;
    std::string out;
    out.reserve(bytes.size());
    StreamDecoder(encoding).decode(bytes.substr(mark), out, true);
    return out;
}

void decode_in_place(std::string& bytes, Encoding encoding, Encoding* used) {
    size_t mark = 0;
    const Encoding e = byte_order_mark(bytes, mark);
    if (e == Encoding::Utf8 || (e == Encoding::None && encoding == Encoding::Utf8)) {
        if (used) *used = Encoding::Utf8;
        if (mark) bytes.erase(0, mark);
        if (utf8::is_valid(bytes.data(), bytes.size())) return;
        bytes = decode_text(bytes, Encoding::Utf8);
        return;
    }
    bytes = decode_text(bytes, encoding, used);
}

std::string_view decode_view(std::string_view bytes, Encoding encoding, std::string& storage, Encoding* used) {
    size_t mark = 0;
    const Encoding e = byte_order_mark(bytes, mark);
    if ((e == Encoding::None ? encoding : e) == Encoding::Utf8 && utf8::is_valid(bytes.data(), bytes.size())) {
        if (used) *used = Encoding::Utf8;
        return bytes.substr(mark);
    }
    return storage = decode_text(bytes, encoding, used);
}

// The pointers of an encoding by character
struct StreamEncoder::Index {
    struct Entry {
        uint32_t character, pointer;
    };
    std::vector<Entry> entries;

    // The first pointer counts of those with the same character, for `last_of` the last one
    template <class Keep, class Last> Index(const std::vector<uint32_t>& index, Keep&& keep, Last&& last_of) {
        for (uint32_t p = 0; p < index.size(); ++p)
            if (index[p] && keep(p)) entries.push_back({index[p], p});
        std::sort(entries.begin(), entries.end(), [&](const Entry& a, const Entry& b) {
            return a.character != b.character ? a.character < b.character : last_of(a.character) ? a.pointer > b.pointer : a.pointer < b.pointer;
        });
        entries.erase(std::unique(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) { return a.character == b.character; }), entries.end());
    }
    uint32_t pointer(uint32_t c) const {
        const auto e = std::lower_bound(entries.begin(), entries.end(), c, [](const Entry& a, uint32_t v) { return a.character < v; });
        return e != entries.end() && e->character == c ? e->pointer : kNone;
    }
};

const StreamEncoder::Index& StreamEncoder::index_of(Encoding e) {
    const auto all = [](uint32_t) { return true; };
    const auto none = [](uint32_t) { return false; };
    if (e == Encoding::Big5) {
        // The extensions of Hong Kong are only read
        static const Index* const big5 = new Index(indexes().big5, [](uint32_t p) { return p >= (0xA1 - 0x81) * 157; }, [](uint32_t c) {
            return c == 0x2550 || c == 0x255E || c == 0x2561 || c == 0x256A || c == 0x5341 || c == 0x5345;
        });
        return *big5;
    }
    if (e == Encoding::EucKr) {
        static const Index* const euc_kr = new Index(indexes().euc_kr, all, none);
        return *euc_kr;
    }
    if (e == Encoding::ShiftJis) {
        static const Index* const shift_jis = new Index(indexes().jis0208, [](uint32_t p) { return p < 8272 || p > 8835; }, none);
        return *shift_jis;
    }
    if (e == Encoding::EucJp || e == Encoding::Iso2022Jp) {
        static const Index* const jis0208 = new Index(indexes().jis0208, all, none);
        return *jis0208;
    }
    static const Index* const gb18030 = new Index(indexes().gb18030, all, none);
    return *gb18030;
}

StreamEncoder::StreamEncoder(Encoding encoding) : _encoding(output_encoding(encoding)) {
    if (_encoding >= Encoding::Gbk && _encoding <= Encoding::EucKr) _index = &index_of(_encoding);
}

uint32_t StreamEncoder::encode(uint32_t c, std::string& out) {
    const auto put = [&](uint32_t a, uint32_t b) { out += static_cast<char>(a), out += static_cast<char>(b); };
    if (c > 0x10FFFF || utf8::is_surrogate(c)) c = utf8::kReplacement;
    if (_encoding == Encoding::Utf8) return utf8::append(out, c), 0;
    if (_encoding == Encoding::Iso2022Jp) {
        enum : uint8_t { Ascii, Roman, Kanji };
        const auto enter = [&](uint8_t state) {
            if (_state != state) out += state == Ascii ? "\x1B(B" : state == Roman ? "\x1B(J" : "\x1B$B";
            _state = state;
        };
        if (_state != Kanji && (c == 0x0E || c == 0x0F || c == 0x1B)) return 0xFFFD;
        if (c < 0x80) {
            if (_state != Roman || c == 0x5C || c == 0x7E) enter(Ascii);
            // Those three are errors in the state that was entered, too
            if (c == 0x0E || c == 0x0F || c == 0x1B) return 0xFFFD;
            return out += static_cast<char>(c), 0;
        }
        if (c == 0xA5 || c == 0x203E) return enter(Roman), out += c == 0xA5 ? '\\' : '~', 0;
        const uint32_t wide = c == 0x2212 ? 0xFF0D : c >= 0xFF61 && c <= 0xFF9F ? kIso2022JpKatakana[c - 0xFF61] : c;
        const uint32_t pointer = _index->pointer(wide);
        if (pointer == kNone) {
            if (_state == Kanji) enter(Ascii);
            return wide;
        }
        enter(Kanji);
        return put(pointer / 94 + 0x21, pointer % 94 + 0x21), 0;
    }
    if (c < 0x80) return out += static_cast<char>(c), 0;
    if (_encoding == Encoding::XUserDefined) return c >= 0xF780 && c <= 0xF7FF ? (out += static_cast<char>(c - 0xF700), 0) : c;
    if (is_single_byte(_encoding)) {
        const auto& table = kSingleByte[static_cast<size_t>(_encoding) - static_cast<size_t>(Encoding::Ibm866)];
        const auto* found = std::find(std::begin(table), std::end(table), c);
        if (found == std::end(table)) return c;
        return out += static_cast<char>(0x80 + (found - table)), 0;
    }
    if (_encoding == Encoding::EucJp || _encoding == Encoding::ShiftJis) {
        const bool euc = _encoding == Encoding::EucJp;
        if (c == 0x80 && !euc) return out += '\x80', 0;
        if (c == 0xA5 || c == 0x203E) return out += c == 0xA5 ? '\\' : '~', 0;
        if (c >= 0xFF61 && c <= 0xFF9F) {
            if (euc) out += '\x8E';
            return out += static_cast<char>(c - 0xFF61 + 0xA1), 0;
        }
        if (c == 0x2212) c = 0xFF0D;
        const uint32_t pointer = _index->pointer(c);
        if (pointer == kNone) return c;
        if (euc) return put(pointer / 94 + 0xA1, pointer % 94 + 0xA1), 0;
        const uint32_t lead = pointer / 188, trail = pointer % 188;
        return put(lead + (lead < 0x1F ? 0x81 : 0xC1), trail + (trail < 0x3F ? 0x40 : 0x41)), 0;
    }
    const bool gbk = _encoding == Encoding::Gbk;
    if (gbk || _encoding == Encoding::Gb18030) {
        if (c == 0xE5E5) return c;
        if (gbk && c == 0x20AC) return out += '\x80', 0;
        // They were characters of private use before GB18030-2022
        static constexpr struct {
            uint16_t character, bytes;
        } kOld[] = {{0xE78D, 0xA6D9}, {0xE78E, 0xA6DA}, {0xE78F, 0xA6DB}, {0xE790, 0xA6DC}, {0xE791, 0xA6DD}, {0xE792, 0xA6DE},
                    {0xE793, 0xA6DF}, {0xE794, 0xA6EC}, {0xE795, 0xA6ED}, {0xE796, 0xA6F3}, {0xE81E, 0xFE59}, {0xE826, 0xFE61},
                    {0xE82B, 0xFE66}, {0xE82C, 0xFE67}, {0xE832, 0xFE6D}, {0xE843, 0xFE7E}, {0xE854, 0xFE90}, {0xE864, 0xFEA0}};
        for (const auto& old : kOld)
            if (old.character == c) return put(old.bytes >> 8, old.bytes & 0xFFu), 0;
    }
    uint32_t pointer = _index->pointer(c);
    if (pointer != kNone) {
        if (_encoding == Encoding::EucKr) return put(pointer / 190 + 0x81, pointer % 190 + 0x41), 0;
        const uint32_t row = _encoding == Encoding::Big5 ? 157 : 190, trail = pointer % row;
        return put(pointer / row + 0x81, trail + (trail < 0x3F ? 0x40 : row == 157 ? 0x62 : 0x41)), 0;
    }
    if (_encoding != Encoding::Gb18030) return c;
    pointer = gb18030_pointer(c);
    put(pointer / 12600 + 0x81, pointer / 1260 % 10 + 0x30);
    put(pointer / 10 % 126 + 0x81, pointer % 10 + 0x30);
    return 0;
}

void StreamEncoder::finish(std::string& out) {
    if (std::exchange(_state, 0)) out += "\x1B(B";
}

std::string encode_text(std::string_view text, Encoding encoding) {
    encoding = output_encoding(encoding);
    if (encoding == Encoding::Utf8 && utf8::is_valid(text.data(), text.size())) return std::string(text);
    std::string out;
    out.reserve(text.size());
    StreamEncoder encoder(encoding);
    const char *p = text.data(), *end = p + text.size();
    while (p < end) {
        if (const uint32_t missing = encoder.encode(utf8::take_wtf(p, end), out))
            for (const char digit : "&#" + std::to_string(missing) + ";") encoder.encode(static_cast<uint8_t>(digit), out);
    }
    encoder.finish(out);
    return out;
}

} // namespace encoding
