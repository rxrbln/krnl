// Compares every displayed AV1 picture with the raw planes from another decoder
// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Usage: av1_cmp clip.ivf reference.yuv
//        av1_cmp picture.obu [reference.yuv | -time | -rgba out [cp tc mc full]]
//        av1_cmp -sum picture.obu...: one checksum of the planes of all pictures
// Reference: dav1d -i picture.obu -o reference.yuv

#include "media/media.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using media::av1_detail::Decoder;
using media::av1_detail::Picture;

static bool read_file(const char* name, std::vector<uint8_t>& d) {
    FILE* f = std::fopen(name, "rb");
    if (!f) return false;
    uint8_t buf[65536];
    for (size_t n; (n = std::fread(buf, 1, sizeof(buf), f)) > 0;) d.insert(d.end(), buf, buf + n);
    std::fclose(f);
    return true;
}

struct Compare {
    const std::vector<uint8_t>& ref;
    size_t pos = 0, frames = 0, bad_planes = 0;
    bool missing = false;

    void operator()(const Picture& p) {
        ++frames;
        const size_t bytes = p.bit_depth > 8 ? 2 : 1;
        for (int i = 0; i < p.plane_count(); ++i) {
            const int w = p.plane_width(i), h = p.plane_height(i);
            size_t bad = 0;
            int worst = 0, x0 = -1, y0 = -1;
            for (int y = 0; y < h; ++y) {
                for (int x = 0; x < w; ++x, pos += bytes) {
                    if (pos + bytes > ref.size()) {
                        missing = true;
                        return;
                    }
                    const int want = bytes == 2 ? ref[pos] | ref[pos + 1] << 8 : ref[pos], diff = std::abs(want - *p.planes[i].at(x, y));
                    if (!diff) continue;
                    if (!bad++) x0 = x, y0 = y;
                    worst = std::max(worst, diff);
                }
            }
            if (!bad) continue;
            ++bad_planes;
            std::printf("  frame %zu plane %d: %zu of %d samples differ by up to %d, first at %d,%d\n", frames, i, bad, w * h, worst, x0, y0);
        }
    }
};

// The tools that the blocks of the last frame used, not only those that its header allows
static std::string features(const Decoder& d) {
    const auto& s = d.sequence();
    const auto& h = d.frame();
    const auto& u = d.usage();
    char t[256];
    std::snprintf(t, sizeof(t), "%ux%u %dbit %s p%d sb%d tiles%dx%d q%d", h.upscaled_width, h.height, s.bit_depth,
                  s.mono ? "400" : !s.ss_x ? "444" : s.ss_y ? "420" : "422", s.profile, s.sb128 ? 128 : 64, h.tile_cols(), h.tile_rows(), h.base_q);
    std::string r = t;
    const auto add = [&](const char* name, uint32_t n) {
        if (!n) return;
        std::snprintf(t, sizeof(t), " %s:%u", name, n);
        r += t;
    };
    const auto add_set = [&](const char* name, uint32_t n) {
        if (!n) return;
        std::snprintf(t, sizeof(t), " %s:%x", name, n);
        r += t;
    };
    add("intra-only", h.type == media::av1_detail::INTRA_ONLY_FRAME);
    add("show-existing", h.show_existing);
    add("reduced-still", s.reduced_still);
    add("no-cdf-update", h.disable_cdf_update);
    add_set("blocks", u.block_sizes);
    add_set("tx", u.tx_sizes);
    add_set("txtypes", u.tx_types);
    add("reduced-tx", h.reduced_tx_set);
    add("split-tx", u.split_tx);
    add("palette-y", u.palette_y);
    add("palette-uv", u.palette_uv);
    add("intrabc", u.intrabc);
    add("cfl", u.cfl);
    add("filter-intra", u.filter_intra);
    add("directional", u.directional);
    add("smooth", u.smooth);
    add("paeth", u.paeth);
    add_set("segments", h.seg_enabled ? u.segments : 0);
    add("delta-q", u.delta_q);
    add("delta-lf", u.delta_lf);
    add("delta-lf-multi", h.delta_lf_multi && u.delta_lf);
    add("lossless", u.lossless);
    add("qmatrix", u.qmatrix);
    if (h.lf_level[0] || h.lf_level[1]) {
        std::snprintf(t, sizeof(t), " lf:%d,%d,%d,%d/%d", h.lf_level[0], h.lf_level[1], h.lf_level[2], h.lf_level[3], h.lf_sharpness);
        r += t;
    }
    add("cdef", u.cdef);
    add("superres", h.superres_denom == 8 ? 0 : h.superres_denom);
    add("wiener", u.wiener);
    add("sgrproj", u.sgrproj);
    add("grain", h.grain.apply);
    add("grain-from-luma", h.grain.apply && h.grain.chroma_from_luma);
    add("grain-overlap", h.grain.apply && h.grain.overlap);
    return r;
}

static int checksum(int count, char** names) {
    uint64_t sum = 0xcbf29ce484222325u;
    const auto add = [&](int v) { sum = (sum ^ static_cast<uint64_t>(v)) * 0x100000001b3u; };
    int shown = 0;
    for (int i = 0; i < count; ++i) {
        std::vector<uint8_t> d;
        if (!read_file(names[i], d)) return 2;
        const auto dec = std::make_unique<Decoder>();
        add(dec->decode(d.data(), d.size(), [&](const Picture& p) {
            ++shown;
            for (int k = 0; k < p.plane_count(); ++k)
                for (int y = 0; y < p.plane_height(k); ++y)
                    for (int x = 0; x < p.plane_width(k); ++x) add(*p.planes[k].at(x, y));
        }));
    }
    std::printf("%d of %d %016llx\n", shown, count, static_cast<unsigned long long>(sum));
    return 0;
}

int main(int argc, char** argv) {
    std::vector<uint8_t> d, ref;
    if (argc > 2 && !std::strcmp(argv[1], "-sum")) return checksum(argc - 2, argv + 2);
    if (argc < 2 || !read_file(argv[1], d)) return 2;
    const char* mode = argc > 2 ? argv[2] : "";
    if (!std::strcmp(mode, "-rgba")) {
        if (argc < 4) return 2;
        media::Av1VideoDecoder dec;
        media::StreamInfo info;
        info.type = media::MediaType::Video;
        info.codec = media::CodecId::Av1;
        const auto arg = [&](int i) { return static_cast<uint8_t>(std::atoi(argv[i])); };
        if (argc > 7) dec.set_container_color_config(arg(4), arg(5), arg(6), arg(7));
        media::Packet pkt;
        pkt.data = d;
        media::VideoFrame out;
        if (!dec.open(info) || !dec.decode(pkt, out)) return 1;
        FILE* f = std::fopen(argv[3], "wb");
        if (!f) return 2;
        std::fwrite(out.rgba.data(), 1, out.rgba.size(), f);
        std::fclose(f);
        return 0;
    }
    if (!std::strcmp(mode, "-time")) {
        double best = 1e9;
        for (int i = 0; i < 20; ++i) {
            const auto dec = std::make_unique<Decoder>();
            const auto from = std::chrono::steady_clock::now();
            if (!dec->decode(d.data(), d.size(), [](const Picture&) {})) return 1;
            best = std::min(best, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - from).count());
        }
        std::printf("%s: %.2f ms\n", argv[1], best);
        return 0;
    }
    if (*mode && !read_file(mode, ref)) return 2;
    const auto dec = std::make_unique<Decoder>();
    Compare cmp{ref};
    const auto show = [&](const Picture& p) { if (*mode) cmp(p); };
    bool complete = true;
    if (d.size() >= 4 && !std::memcmp(d.data(), "DKIF", 4)) {
        media::IvfDemuxer demux;
        if (!demux.open(d.data(), d.size()) || demux.streams()[0].codec != media::CodecId::Av1) return 2;
        media::Packet pkt;
        while (demux.read_packet(pkt)) {
            if (!dec->decode(pkt.data.data(), pkt.data.size(), show)) {
                complete = false;
                break;
            }
        }
    } else {
        complete = dec->decode(d.data(), d.size(), show);
    }
    const bool ok = complete && (!*mode || (cmp.frames && !cmp.missing && !cmp.bad_planes && cmp.pos == ref.size()));
    std::printf("%s %s %s%s\n", ok ? "OK" : "FAIL", argv[1], features(*dec).c_str(), complete ? "" : " (not decoded)");
    return ok ? 0 : 1;
}
