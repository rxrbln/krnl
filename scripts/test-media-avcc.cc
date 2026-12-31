// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -Iinclude -Ilib -Iuser scripts/test-media-avcc.cc -o /tmp/test-media-avcc
#include "media/video.h"
#include <cassert>

int main() {
    // One 32x32 solid red frame encoded with x264 Baseline, without SEI.
    const std::vector<uint8_t> sps = {
        0x67, 0x42, 0xc0, 0x0a, 0xd9, 0x09, 0x6c, 0x04, 0x40, 0, 0,
        3, 0, 0x40, 0, 0, 3, 0, 0x83, 0xc4, 0x89, 0x92};
    const std::vector<uint8_t> pps = {0x68, 0xcb, 0x83, 0xcb, 0x20};
    const std::vector<uint8_t> idr = {
        0x65, 0x88, 0x84, 0x05, 0x7c, 0x46, 0x28, 0, 0x0b, 0x8c, 0xc7,
        0, 1, 0x3a, 0x18, 0xe0, 0, 0x36, 0x0d, 0x27, 0x5d, 0x78};
    media::StreamInfo stream{};
    stream.codec = media::CodecId::H264;
    stream.extradata = {1, 0x42, 0xc0, 0x0a, 0xff, 0xe1, 0, static_cast<uint8_t>(sps.size())};
    stream.extradata.insert(stream.extradata.end(), sps.begin(), sps.end());
    stream.extradata.insert(stream.extradata.end(), {1, 0, static_cast<uint8_t>(pps.size())});
    stream.extradata.insert(stream.extradata.end(), pps.begin(), pps.end());
    media::H264VideoDecoder dec;
    media::VideoFrame frame;
    for (unsigned len : {255u, 256u, 359u, 511u, 512u}) {
        assert(dec.open(stream));
        media::Packet pkt;
        // Length-prefixed filler data followed by the actual slice.
        pkt.data = {0, 0, static_cast<uint8_t>(len >> 8), static_cast<uint8_t>(len), 0x0c};
        pkt.data.resize(4 + len - 1, 0xff);
        pkt.data.insert(pkt.data.end(), {0x80, 0, 0, 0, static_cast<uint8_t>(idr.size())});
        pkt.data.insert(pkt.data.end(), idr.begin(), idr.end());
        assert(dec.decode(pkt, frame));
        assert(frame.width == 32 && frame.height == 32 && frame.rgba[0] > 200);
        // A seek resets frame storage but does not resend the avcC record.
        dec.reset();
        media::VideoFrame after_seek;
        assert(dec.decode(pkt, after_seek));
        assert(after_seek.width == 32 && after_seek.height == 32 && after_seek.rgba == frame.rgba);
    }
    // Reopening with no avcC must restore Annex B detection.
    stream.extradata.clear();
    assert(dec.open(stream));
    media::Packet pkt;
    for (const auto* nal : {&sps, &pps, &idr}) {
        pkt.data.insert(pkt.data.end(), {0, 0, 1});
        pkt.data.insert(pkt.data.end(), nal->begin(), nal->end());
    }
    assert(dec.decode(pkt, frame));
    assert(frame.width == 32 && frame.height == 32 && frame.rgba[0] > 200);
}
