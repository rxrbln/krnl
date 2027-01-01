// vrtl: IV41 packet decoder and YUV410 presentation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The bundled FFmpeg n7.1.4 Indeo sources in iv41/ retain their LGPL-2.1+
// notices. This translation unit supplies the small runtime they require.
#include "indeo4.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

namespace vrtl {
namespace {

struct GetBitContext {
    const uint8_t* bytes;
    int size, pos;
};
int init_get_bits8(GetBitContext* gb, const uint8_t* data, int size) {
    if (size < 1 || size > 16 * 1024 * 1024) return -1;
    *gb = {data, 8 * size, 0};
    return 0;
}
inline int get_bits_left(const GetBitContext* gb) { return gb->size - gb->pos; }
inline int get_bits_count(const GetBitContext* gb) { return gb->pos; }
inline unsigned show_bits(const GetBitContext* gb, int bits) {
    const int off = gb->pos >> 3, left = (gb->size >> 3) - off;
    uint32_t word = 0;
    if (left >= 4) memcpy(&word, gb->bytes + off, 4);
    else for (int i = 0; i < left; ++i) word |= uint32_t{gb->bytes[off + i]} << (8 * i);
    return (word >> (gb->pos & 7)) & ((1u << bits) - 1);
}
inline void skip_bits(GetBitContext* gb, int bits) {
    gb->pos += bits;
    if (gb->pos > gb->size) gb->pos = gb->size + 1;
}
inline void skip_bits_long(GetBitContext* gb, int bits) { skip_bits(gb, bits); }
inline void align_get_bits(GetBitContext* gb) { skip_bits(gb, -gb->pos & 7); }
inline int get_bits(GetBitContext* gb, int bits) {
    const unsigned n = show_bits(gb, bits);
    skip_bits(gb, bits);
    return n;
}
inline int get_bits1(GetBitContext* gb) { return get_bits(gb, 1); }

struct VLCElem { uint8_t symbol, length; };
struct VLC { VLCElem* table; int table_allocated; };
void ff_vlc_free(VLC* vlc) { free(vlc->table); *vlc = {}; }
int init_huffman(VLC* vlc, int count, const uint8_t* lengths, const uint16_t* codes, bool fixed) {
    if (!fixed) vlc->table = static_cast<VLCElem*>(calloc(8192, sizeof(VLCElem)));
    if (!vlc->table) return -1;
    for (int i = 0; i < count; ++i) {
        int code = 0;
        for (int j = 0; j < lengths[i]; ++j) code = (code << 1) | ((codes[i] >> j) & 1);
        for (; code < 8192; code += 1 << lengths[i])
            vlc->table[code] = {static_cast<uint8_t>(i), lengths[i]};
    }
    return 0;
}
inline int get_vlc2(GetBitContext* gb, const VLCElem* table, int bits, int) {
    const VLCElem item = table[show_bits(gb, bits)];
    if (!item.length) { gb->pos = gb->size + 1; return 0; }
    skip_bits(gb, item.length);
    return item.symbol;
}

struct AVCodecContext { void* priv_data; int width, height; };
struct AVPacket { const uint8_t* data; int size; };
struct AVFrame { uint8_t* data[3]; int linesize[3]; int mask_bit = 0; };
bool valid_size(const AVCodecContext* c, int w, int h) { return w == c->width && h == c->height; }
int ff_set_dimensions(const AVCodecContext* c, int w, int h) { return valid_size(c, w, h) ? 0 : -1; }
AVFrame* av_frame_alloc() { return new AVFrame{}; }
void av_frame_unref(AVFrame* f) { free(f->data[0]); *f = {}; }
void av_frame_free(AVFrame** f) { if (*f) av_frame_unref(*f); delete *f; *f = nullptr; }
void av_frame_move_ref(AVFrame* to, AVFrame* from) { av_frame_unref(to); *to = *from; *from = {}; }
int ff_get_buffer(const AVCodecContext* c, AVFrame* f, int) {
    if (f->data[0]) return 0;
    const int w = (c->width + 15) & ~15, h = (c->height + 15) & ~15;
    auto* p = static_cast<uint8_t*>(calloc(w * h, 2));
    if (!p) return -1;
    *f = {{p, p + w * h, p + w * h + (w * h / 16)}, {w, w / 4, w / 4}};
    return 0;
}

template<class T> void av_freep(T** p) { free(*p); *p = nullptr; }
inline int av_clip(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }
inline int av_clip_uintp2(int v, int bits) { return av_clip(v, 0, (1 << bits) - 1); }
inline uint8_t av_clip_uint8(int v) { return av_clip(v, 0, 255); }
#define av_log(...) ((void)0)
#define ff_dlog(...) ((void)0)
#define avpriv_request_sample(...) ((void)0)
#define AVERROR(e) (-(e))
#define AVERROR_INVALIDDATA (-1)
#define AVERROR_PATCHWELCOME (-2)
#define check_data(cond) do { if (!(cond)) return -1; } while (0)
#define FFSWAP(T, a, b) do { T tmp = (a); (a) = (b); (b) = tmp; } while (0)
#define FFMIN(a,b) ((a) < (b) ? (a) : (b))
#define FFSIGN(v) ((v) > 0 ? 1 : -1)
#define FFALIGN(a,b) (((a) + (b) - 1) & ~((b) - 1))
#define FF_ARRAY_ELEMS(a) int(sizeof(a)/sizeof((a)[0]))

constexpr uint8_t ff_zigzag_direct[64] = {
     0, 1, 8,16, 9, 2, 3,10,17,24,32,25,18,11, 4, 5,
    12,19,26,33,40,48,41,34,27,20,13, 6, 7,14,21,28,
    35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,
    58,59,52,45,38,31,39,46,53,60,61,54,47,55,62,63
};
#include "iv41/ivi.h"
#include "iv41/indeo4data.h"
#include "iv41/ivi_dsp.inc"
#include "iv41/ivi.inc"
#include "iv41/indeo4.inc"
}

// Single-tile IV41 transparency plane. A custom Huffman table codes
// alternating transparent and opaque runs across successive scan lines.
// A zero symbol extends the current run by 255 without changing color.
static bool decode_mask(GetBitContext bits, int offset, uint32_t* pixels, unsigned width, unsigned height) {
    bits.pos = offset;
    if (get_bits_left(&bits) < 107 || get_bits(&bits, 8) != 0x23) return false;
    skip_bits(&bits, 95); // bounding rectangle and key color
    const int rows = get_bits(&bits, 4);
    if (!rows) return false;
    unsigned base[16], extra[16], symbols = 0;
    for (int i = 0; i < rows; ++i) {
        extra[i] = get_bits(&bits, 4);
        base[i] = symbols;
        symbols += 1u << extra[i];
    }
    align_get_bits(&bits);
    if (symbols < 256 || get_bits_left(&bits) < 40) return false;
    const int start = bits.pos;
    if (get_bits1(&bits)) return false;
    const int bytes = ivi_dec_tile_data_size(&bits);
    if (bytes < 1 || bytes > (bits.size - start) / 8 || start + 8 * bytes <= bits.pos) return false;
    bits.size = start + 8 * bytes;
    bool opaque = get_bits1(&bits);
    // Each mask row is padded to a DWORD boundary.
    const unsigned pitch = (width + 31) & ~31u;
    const unsigned count = pitch * height;
    unsigned pos = 0;
    while (pos < count) {
        int row = 0;
        while (row + 1 < rows && get_bits1(&bits)) ++row;
        unsigned suffix = 0;
        for (unsigned j = 0; j < extra[row]; ++j) suffix = (suffix << 1) | get_bits1(&bits);
        const unsigned symbol = base[row] + suffix;
        const unsigned run = symbol ? symbol : 255;
        if (get_bits_left(&bits) < 0 || symbol > 255 || run > count - pos) return false;
        if (!opaque)
            for (unsigned i = pos; i < pos + run; ++i)
                if (i % pitch < width) pixels[i / pitch * width + i % pitch] &= 0x00ffffffu;
        pos += run;
        if (symbol) opaque = !opaque;
    }
    return true;
}

struct Indeo4::State {
    IVI45DecContext context{};
    AVCodecContext codec;
    AVFrame frame{};
    bool ready;
    State(int w, int h) : codec{&context, w, h}, ready(!decode_init(&codec)) {}
    ~State() {
        av_frame_unref(&frame);
        ff_ivi_decode_close(&codec);
    }
};

Indeo4::Indeo4(uint32_t width, uint32_t height) : _state(new State(width, height)) {}
Indeo4::~Indeo4() { delete _state; }

bool Indeo4::decode(const uint8_t* packet, uint32_t size, uint32_t* pixels) {
    if (!_state->ready) return false;
    AVPacket pkt{packet, static_cast<int>(size)};
    AVFrame& f = _state->frame;
    int got = 0;
    if (ff_ivi_decode_frame(&_state->codec, &f, &got, &pkt) < 0) {
        _state->ready = false;
        return false;
    }
    if (!got) return true;
    auto* first = pixels;
    for (int y = 0; y < _state->codec.height; ++y) {
        const auto* luma = f.data[0] + y * f.linesize[0];
        const auto* u = f.data[1] + (y / 4) * f.linesize[1];
        const auto* v = f.data[2] + (y / 4) * f.linesize[2];
        for (int x = 0; x < _state->codec.width; ++x) {
            const int c = 298 * (luma[x] - 16) + 128;
            const int d = u[x / 4] - 128, e = v[x / 4] - 128;
            *pixels++ = 0xff000000u | av_clip_uint8((c + 409 * e) >> 8) << 16 |
                        av_clip_uint8((c - 100 * d - 208 * e) >> 8) << 8 | av_clip_uint8((c + 516 * d) >> 8);
        }
    }
    if (f.mask_bit && !decode_mask({packet, int(size * 8), 0}, f.mask_bit, first, _state->codec.width, _state->codec.height)) {
        // Keep the color frame usable if the mask is damaged or unsupported.
        for (auto* p = first; p != pixels; ++p) *p |= 0xff000000u;
    }
    return true;
}

}
