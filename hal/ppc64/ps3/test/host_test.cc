// Host test of the PS3 HAL's pure parts: repository keys, ps3av packets and mode choice, the AV manager's
// command order against a scripted AV port, system manager packets, command line numbers, console dirty rows
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "../lv1.h"
#include "../repository.h"
#include "../sysmgr.h"
#include "hw/ps3av.h"
#include "drivers/sony-rsx/modes.h"
#include "../../../common/cmdline.h"
#include "../../../common/fb_text.h"

extern "C" const uint8_t g_mod_font8x8_start[4 + 256 * 8] = {};

namespace av = hw::ps3av;

int g_checks = 0, g_failed = 0;

void expect(const char* what, uint64_t got, uint64_t want) {
    ++g_checks;
    if (got == want) return;
    ++g_failed;
    std::printf("FAIL %s: 0x%llx, expected 0x%llx\n", what, static_cast<unsigned long long>(got),
                static_cast<unsigned long long>(want));
}

// --- a fake LV1 that answers repository reads from a table ---

struct Node {
    uint64_t lpar, n1, n2, n3, n4, v1, v2;
};
std::vector<Node> g_repo;
std::vector<std::vector<uint64_t>> g_calls;

namespace ps3::lv1 {
Result call(uint64_t num, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5, uint64_t a6, uint64_t a7,
            uint64_t a8) {
    g_calls.push_back({num, a1, a2, a3, a4, a5, a6, a7, a8});
    if (num == kGetLogicalPartitionId) return {0, {2}};
    if (num == kReadRepositoryNode) {
        for (const Node& n : g_repo)
            if (n.lpar == a1 && n.n1 == a2 && n.n2 == a3 && n.n3 == a4 && n.n4 == a5) return {0, {n.v1, n.v2}};
        return {-6, {}};
    }
    return {-17, {}};
}
} // namespace ps3::lv1

void test_repository() {
    namespace repo = ps3::repo;
    // repository.c:76-99: "bi" first field 0x62690000, further fields left-aligned big-endian
    expect("first_field bi", repo::first_field("bi"), 0x62690000u);
    expect("first_field be 1", repo::first_field("be", 1), 0x62650001u);
    expect("field pu", repo::field("pu"), 0x7075000000000000ull);
    expect("field rm_size", repo::field("rm_size"), 0x726d5f73697a6500ull);
    expect("field vir_uart", repo::field("vir_uart"), 0x7669725f75617274ull);
    expect("field 8 chars cut", repo::field("highmemXY"), repo::field("highmemX"));

    const uint64_t bi = repo::first_field("bi"), be = repo::first_field("be");
    g_repo = {
        {2, bi, repo::field("pu"), 1, repo::field("rm_size"), 0x8000000, 0},
        {1, be, 0, 0, 0, 0x300, 0},
        {1, be, 0x300, repo::field("clock"), 0, 79800000, 0},
        {2, bi, repo::field("vir_uart"), repo::field("port"), repo::field("avset"), 5, 0},
        {2, repo::first_field("highmem"), repo::field("region"), repo::field("base"), 0, 0x10000000, 0},
        {2, repo::first_field("highmem"), repo::field("region"), repo::field("size"), 0, 0x6000000, 0},
    };
    const uint64_t lpar = repo::current_lpar();
    expect("current lpar", lpar, 2);
    const repo::Value rm = repo::rm_size(lpar, 1);
    expect("rm_size ok", rm.ok, 1);
    expect("rm_size", rm.v1, 0x8000000);
    const repo::Value tb = repo::tb_freq();
    expect("tb_freq ok", tb.ok, 1);
    expect("tb_freq", tb.v1, 79800000);
    expect("vuart avset", repo::vuart_port(lpar, "avset", 0), 5);
    expect("vuart sysmgr default", repo::vuart_port(lpar, "sysmgr", 2), 2);
    const repo::Value hm = repo::highmem(lpar);
    expect("highmem", hm.ok && hm.v1 == 0x10000000 && hm.v2 == 0x6000000, 1);
    g_calls.clear();
    repo::rm_size(7, 3);
    expect("read node argument order", g_calls.size() == 1 && g_calls[0][0] == ps3::lv1::kReadRepositoryNode &&
                                           g_calls[0][1] == 7 && g_calls[0][2] == bi && g_calls[0][4] == 3, 1);
}

// --- ps3av packets ---

void test_packets() {
    uint8_t p[av::kPacketMax];
    const av::Mode* m = av::mode(5);
    expect("mode 1080p60", m && m->width == 1920 && m->height == 1080 && m->vid == 0x0b && m->av_vid == 0x04, 1);
    expect("mode flags masked", av::mode(5 | av::kModeDvi) == m, 1);
    expect("no mode 0", av::mode(0) == nullptr, 1);
    expect("no mode 18", av::mode(18) == nullptr, 1);

    expect("video_mode len", av::video_mode(p, 1, *av::mode(1)), 48);
    expect("vm version", av::rd16(p), 0x205);
    expect("vm size", av::rd16(p + 2), 44);
    expect("vm cid", av::rd32(p + 4), av::kVideoMode);
    expect("vm head", av::rd32(p + 8), 1);
    expect("vm 480i head B vid", av::rd32(p + 16), 0x10);
    expect("vm width", av::rd16(p + 22), 720);
    expect("vm height", av::rd16(p + 26), 480);
    expect("vm pitch", av::rd32(p + 28), 2880);
    expect("vm format", av::rd32(p + 36), 7);
    av::video_mode(p, 0, *av::mode(1));
    expect("vm 480i head A vid", av::rd32(p + 16), 0x01);

    expect("av_video_cs len", av::av_video_cs(p, 0x10, *av::mode(3), av::kCsYuv444), 20);
    expect("cs size", av::rd16(p + 2), 16);
    expect("cs port", av::rd16(p + 8), 0x10);
    expect("cs av_vid", av::rd16(p + 10), 0x02);
    expect("cs out yuv", av::rd16(p + 12), 1);
    expect("cs in rgb", av::rd16(p + 14), 0);
    expect("cs aspect 16:9", p[19], 0);

    const av::HwConf hw{1, 1, 1};
    const size_t len = av::avb_param(p, 3, hw);
    expect("avb len", len, 16 + 2 * 48 + 2 * 20);
    expect("avb size", av::rd16(p + 2), len - 4);
    expect("avb cid", av::rd32(p + 4), av::kAvbParam);
    expect("avb video", av::rd16(p + 8), 2);
    expect("avb audio", av::rd16(p + 10), 0);
    expect("avb av video", av::rd16(p + 12), 2);
    expect("avb head 0", av::rd32(p + 16 + 8), 0);
    expect("avb head 1", av::rd32(p + 64 + 8), 1);
    expect("avb hdmi port", av::rd16(p + 112 + 8), 0x00);
    expect("avb hdmi rgb", av::rd16(p + 112 + 12), 0);
    expect("avb avmulti port", av::rd16(p + 132 + 8), 0x10);
    expect("avb avmulti yuv", av::rd16(p + 132 + 12), 1);
    av::avb_param(p, 3 | av::kModeRgb, hw);
    expect("avb rgb flag", av::rd16(p + 132 + 12), 0);
    expect("avb hdmi only", av::avb_param(p, 16, hw), 16 + 2 * 48 + 1 * 20);
}

std::vector<uint8_t> monitor_reply(uint8_t type, const char* name, uint32_t r60, uint32_t n60, uint32_t r50, uint32_t n50,
                                   uint32_t vesa, uint32_t nvesa) {
    std::vector<uint8_t> r(12 + 64, 0);
    r[23] = type;
    std::memcpy(&r[24], name, std::strlen(name) < 16 ? std::strlen(name) : 16);
    av::be32(&r[40], r60), av::be32(&r[44], n60), av::be32(&r[48], r50), av::be32(&r[52], n50);
    av::be32(&r[64], vesa), av::be32(&r[68], nvesa);
    return r;
}

void test_monitor() {
    auto mode = [](const std::vector<uint8_t>& r, uint32_t region) { return av::monitor_mode(r.data(), r.size(), region); };
    expect("native 1080p60", mode(monitor_reply(1, "TV", 0x400f, 0x4000, 0, 0, 0, 0), av::kRegion60), 5);
    expect("native wins", mode(monitor_reply(1, "TV", 0x400f, 0x0004, 0, 0, 0, 0), av::kRegion60), 3);
    expect("supported", mode(monitor_reply(1, "TV", 0x000c, 0, 0, 0, 0, 0), av::kRegion60), 4);
    expect("wuxga first", mode(monitor_reply(2, "PC", 0x4000, 0, 0, 0, 0x8, 0), av::kRegion60), 13 | av::kModeDvi);
    expect("50 Hz", mode(monitor_reply(1, "TV", 0, 0, 0x4, 0, 0, 0), av::kRegion50), 8);
    expect("default 60", mode(monitor_reply(1, "TV", 0, 0, 0, 0, 0, 0), av::kRegion60), 2);
    expect("default 50", mode(monitor_reply(1, "TV", 0, 0, 0, 0, 0, 0), av::kRegion50), 7);
    expect("no monitor", mode(monitor_reply(0, "", 0x400f, 0, 0, 0, 0, 0), av::kRegion60), 0);
    expect("quirk L226WTQ", mode(monitor_reply(1, "L226WTQ", 0x400f, 0, 0, 0, 0, 0), av::kRegion60), 3);
    expect("quirk prefix only", mode(monitor_reply(1, "L226WTQX", 0x400f, 0, 0, 0, 0, 0), av::kRegion60), 5);
    expect("short reply", av::monitor_mode(monitor_reply(1, "TV", 0x4000, 0, 0, 0, 0, 0).data(), 40, 1), 0);
    expect("region ntsc", av::region(0), av::kRegion60);
    expect("region pal rgb", av::region(1), av::kRegion50 | av::kRegionRgb);
    expect("region secam", av::region(3), av::kRegion50);
}

// --- the AV manager against a scripted port: replies in order, events in between ---

struct FakeAv {
    std::vector<uint32_t> sent;
    std::vector<std::vector<uint8_t>> monitor;
    std::deque<uint8_t> rx;
    uint32_t slept = 0;
    bool event_first = true;
    bool display = false; // only what the HAL lets a display driver send
    uint32_t refused = 0;

    void reply(uint32_t cid, const std::vector<uint8_t>& body) {
        std::vector<uint8_t> r(8 + body.size());
        av::be16(&r[0], av::kVersion);
        av::be16(&r[2], static_cast<uint16_t>(r.size() - 4));
        av::be32(&r[4], cid);
        std::memcpy(&r[8], body.data(), body.size());
        rx.insert(rx.end(), r.begin(), r.end());
    }

    bool write(const uint8_t* p, size_t n) {
        const uint32_t cid = av::rd32(p + 4);
        if (av::rd16(p) != av::kVersion || av::rd16(p + 2) + 4u != n) return false;
        if (display && !av::display_packet_ok(p, n)) return ++refused, false;
        sent.push_back(cid);
        if (event_first) reply(0x10000001u, {0, 0, 0, 0}), event_first = false;
        if (cid == av::kGetHwConf) reply(cid | av::kReply, {0, 0, 0, 0, 0, 1, 0, 1, 0, 1, 0, 0});
        else if (cid == av::kGetMonitorInfo && !monitor.empty()) {
            std::vector<uint8_t> body(monitor.front().begin() + 8, monitor.front().end());
            reply(cid | av::kReply, body);
        } else reply(cid | av::kReply, {0, 0, 0, 0});
        return true;
    }
    size_t read(uint8_t* p, size_t n, uint32_t) {
        size_t i = 0;
        for (; i < n && !rx.empty(); ++i) p[i] = rx.front(), rx.pop_front();
        return i;
    }
    void sleep_ms(uint32_t ms) { slept += ms; }
};

void test_manager() {
    FakeAv io;
    io.monitor.push_back(monitor_reply(1, "TV", 0x400f, 0x4000, 0, 0, 0, 0));
    av::Manager<FakeAv> m{io};
    expect("init", m.init(), 1);
    expect("hw hdmi", m.hw.hdmi, 1);
    expect("hw avmulti", m.hw.avmulti, 1);
    expect("init order", io.sent == std::vector<uint32_t>{av::kVideoInit, av::kAudioInit, av::kAvInit, av::kGetHwConf}, 1);
    expect("auto mode", m.auto_mode(av::kRegion60), 5);
    io.sent.clear();
    expect("set_mode", m.set_mode(5), 1);
    const std::vector<uint32_t> want = {av::kAvVideoMute, av::kAvVideoMute, av::kTvMute, av::kAvVideoDisableSig, av::kTvMute,
                                        av::kAvVideoDisableSig, av::kAvbParam, av::kAvVideoMute, av::kAvVideoMute};
    expect("set_mode order", io.sent == want, 1);
    expect("set_mode sleeps", io.slept, 1900);
    expect("mode id", m.mode_id, 5);
    io.sent.clear();
    m.set_mode(12);
    expect("vesa after a set: no 480p", io.sent.size(), want.size());

    // the AV backend needs one broadcast mode before the first VESA one [ps3av.c:565-572]
    FakeAv vio;
    av::Manager<FakeAv> mv{vio};
    mv.init();
    vio.sent.clear();
    mv.set_mode(12);
    expect("first vesa sends 480p", vio.sent.size() == want.size() + 1 && vio.sent[6] == av::kAvbParam && vio.sent[7] == av::kAvbParam, 1);

    FakeAv none;
    av::Manager<FakeAv> m2{none};
    m2.init();
    expect("no monitor info: avmulti 576i rgb", m2.auto_mode(av::kRegion50 | av::kRegionRgb), 6 | av::kModeRgb);

    // the driver's manager after the HAL's init: every packet of a mode set passes the HAL check
    FakeAv dio;
    dio.display = true;
    dio.monitor.push_back(monitor_reply(1, "TV", 0x400f, 0x4000, 0, 0, 0, 0));
    av::Manager<FakeAv> md{dio};
    expect("driver hw_conf", md.hw_conf(), 1);
    expect("driver auto", md.auto_mode(av::kRegion60), 5);
    expect("driver set 1080p", md.set_mode(5), 1);
    expect("driver set vesa hdcp off", md.set_mode(12 | av::kModeHdcpOff), 1);
    expect("driver set 576i rgb", md.set_mode(6 | av::kModeRgb), 1);
    expect("driver refused none", dio.refused, 0);
    expect("driver init refused", md.init(), 0);
    expect("init counted refused", dio.refused, 1);
}

void test_display_filter() {
    uint8_t p[av::kPacketMax + 8] = {};
    av::header(p, av::kTvMute, 12);
    expect("tv mute ok", av::display_packet_ok(p, 12), 1);
    expect("length mismatch", av::display_packet_ok(p, 16), 0);
    expect("short", av::display_packet_ok(p, 4), 0);
    av::header(p, av::kAvInit, 12);
    expect("av init refused", av::display_packet_ok(p, 12), 0);
    av::header(p, av::kAudioInit, 8);
    expect("audio refused", av::display_packet_ok(p, 8), 0);
    av::header(p, 0x9999, 12);
    expect("unknown refused", av::display_packet_ok(p, 12), 0);
    av::be16(p, 0x204);
    expect("version", av::display_packet_ok(p, 12), 0);

    const av::HwConf hw{1, 1, 1};
    const size_t n = av::avb_param(p, 5, hw);
    expect("avb ok", n && av::display_packet_ok(p, n), 1);
    av::be32(p + 16 + 4, av::kAvVideoCs);
    expect("avb wrong video packet", av::display_packet_ok(p, n), 0);
    av::avb_param(p, 5, hw);
    av::be16(p + 10, 1);
    expect("avb audio count refused", av::display_packet_ok(p, n), 0);
    av::avb_param(p, 5, hw);
    av::be16(p + 8, static_cast<uint16_t>(av::rd16(p + 8) + 1));
    expect("avb count past length", av::display_packet_ok(p, n), 0);
}

void test_sysmgr() {
    namespace sm = ps3::sysmgr;
    uint8_t p[sm::kPacket];
    sm::set_next_op(p, sm::kLparReboot, 0);
    const uint8_t next_op[] = {1, 16, 0, 0, 0, 0, 0, 16, 0, 5, 0, 0, 0, 0, 0, 0, 3, 0x82, 3, 0, 0, 0, 0, 0};
    expect("next_op", std::memcmp(p, next_op, sizeof(next_op)) == 0, 1);
    sm::set_attr(p, 0x12345678);
    expect("attr service", sm::service(p), sm::kSetAttr);
    expect("attr word", p[16] == 1 && p[20] == 0x12 && p[23] == 0x78, 1);
    sm::request_shutdown(p);
    expect("request", p[9] == 1 && p[16] == 1 && p[17] == 1 && p[18] == 0, 1);
    sm::response(p, 0);
    expect("response", sm::service(p) == sm::kResponse && p[16] == 1 && p[20] == 0, 1);
    uint8_t h[16] = {1, 16, 0, 0, 0, 0, 0, 16, 0, 3};
    const uint8_t cmd[16] = {1, 1};
    expect("payload size", sm::payload_size(h), 16);
    expect("shutdown command", sm::is_shutdown_command(h, cmd), 1);
    h[7] = 12;
    expect("bad payload size", sm::payload_size(h), 0);
}

void test_cmdline() {
    uint64_t v = 0;
    expect("decimal", hal::cmdline_uint("root=/dev/sda ps3av=5 quiet", "ps3av", v) && v == 5, 1);
    expect("hex", hal::cmdline_uint("ps3av=0x1005", "ps3av", v) && v == 0x1005, 1);
    expect("prefix word", hal::cmdline_uint("xps3av=3", "ps3av", v), 0);
    expect("longer key", hal::cmdline_uint("ps3avx=3", "ps3av", v), 0);
    expect("garbage", hal::cmdline_uint("ps3av=3k", "ps3av", v), 0);
    expect("empty", hal::cmdline_uint("ps3av=", "ps3av", v), 0);
}

void test_dirty() {
    std::vector<uint32_t> frame(64 * 48);
    hal::FbText t;
    t.width = 64, t.height = 48, t.stride = 64;
    t.attach(reinterpret_cast<uintptr_t>(frame.data()));
    uint32_t top = 0, bottom = 0;
    expect("attach dirty", t.take_dirty(top, bottom) && top == 0 && bottom == 48, 1);
    expect("taken", t.take_dirty(top, bottom), 0);
    t.write("ab", 2);
    expect("text row", t.take_dirty(top, bottom) && top == 0 && bottom == 16, 1);
    t.write("\nc", 2);
    expect("next row", t.take_dirty(top, bottom) && top == 14 && bottom == 32, 1); // and the cursor that was above
    t.write("d", 1);
    expect("same row", t.take_dirty(top, bottom) && top == 16 && bottom == 32, 1);
}

// The RSX driver's mode choice by size and its DRM list
void test_rsx_modes() {
    namespace rsx = fb::rsx;
    expect("keep current 1080i", rsx::pick(1920, 1080, 4), 4);
    expect("720p in 60 Hz", rsx::pick(1280, 720, 4), 3);
    expect("720p in 50 Hz", rsx::pick(1280, 720, 9), 8);
    expect("1080 progressive", rsx::pick(1920, 1080, 3), 5);
    expect("480 progressive", rsx::pick(720, 480, 3), 2);
    expect("576 from 60 Hz", rsx::pick(720, 576, 3), 7);
    expect("1360x768 refused", rsx::pick(1360, 768, 3), 0);
    expect("1360x768 current", rsx::pick(1360, 768, 17), 17);
    expect("no size", rsx::pick(800, 600, 3), 0);

    std::vector<abi::DrmModeInfo> list;
    rsx::modes(5, 256u << 20, [&](const abi::DrmModeInfo& m) { list.push_back(m); });
    expect("list size", list.size(), 9); // 720x480@60, 1280x720@60, 1920x1080@60, 720x576@50, 1280x720@50, 1920x1080@50, WXGA, SXGA, WUXGA
    uint32_t current = 0;
    for (const auto& m : list)
        if (m.flags & abi::kDrmModeFlagCurrent) {
            ++current;
            expect("current 1080p60", m.width == 1920 && m.height == 1080 && m.refresh_hz == 60 && m.clock_khz == 148346, 1);
            expect("1080p60 htotal", m.htotal, 2200);
            expect("1080p60 vtotal", m.vtotal, 1125);
        }
    expect("one current", current, 1);
    list.clear();
    rsx::modes(1, 256u << 20, [&](const abi::DrmModeInfo& m) { list.push_back(m); });
    expect("480i current listed instead of 480p", list.size() == 9 && (list[0].flags & abi::kDrmModeFlagCurrent) && list[0].clock_khz == 13500, 1);
    list.clear();
    rsx::modes(5, 4u << 20, [&](const abi::DrmModeInfo& m) { list.push_back(m); });
    expect("small memory", list.size(), 5); // 480p, 720p60, 576p, 720p50, WXGA
}

int main() {
    test_repository();
    test_packets();
    test_monitor();
    test_manager();
    test_sysmgr();
    test_cmdline();
    test_dirty();
    test_rsx_modes();
    test_display_filter();
    std::printf("%s: %d checks, %d failed\n", g_failed ? "FAIL" : "PASS", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
