// Host checks of A64 VE discovery, command setup and output lifetime.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "fake-kernel.h"
#include "drivers/sunxi-ve/driver.cc"
#include <fstream>
#include <iterator>
#include <vector>

namespace gpusrv_int {
bool held{};
bool vram_take(fb::FbDev* fb, uint64_t bytes, uint64_t align, uint64_t& off) {
    CHECK(bytes == fb->scanout_span && align == 4096);
    if (held || fb->scanout_count < 2) return false;
    held = true;
    off = fb->fb_bytes + fb->scanout_span;
    return true;
}
void vram_give(fb::FbDev* fb, uint64_t off, uint64_t bytes) {
    CHECK(held && off == fb->fb_bytes + fb->scanout_span && bytes == fb->scanout_span);
    held = false;
}
} // namespace gpusrv_int

namespace {
using namespace fb::ve;
abi::IoRing ring;
uint32_t regs[1024];
bool present{}, reject_map{};
int requests{};
uint32_t outcome = 1;
std::vector<uint8_t> allocations[40];
unsigned live{};

bool reply(const abi::Sqe& q, int32_t& result) {
    switch (static_cast<abi::OpCode>(q.opcode)) {
    case abi::OpCode::kDevMap: {
        if (q.op_flags != abi::kDevMapPlatform || q.aux[1] != abi::kPlatformA64Ve) return false;
        ++requests;
        if (q.aux[0] < 3) result = abi::kErrPerm;
        else if (q.aux[0] > 3 || !present) result = abi::kErrNoEnt;
        else {
            auto& info = *reinterpret_cast<abi::PlatformDevInfo*>(q.addr);
            info.kind = abi::kPlatformA64Ve;
            info.mmio_phys = 0x01c0e000;
            info.mmio_size = 4096;
            info.mmio_va = reinterpret_cast<uintptr_t>(regs);
            info.clock_hz = 402000000;
        }
        return true;
    }
    case abi::OpCode::kShmCreate:
        CHECK(q.op_flags == abi::kShmDma && q.aux[2] == (1ull << 32));
        for (unsigned i = 1; i < 40; ++i) if (allocations[i].empty()) {
            *reinterpret_cast<uint64_t*>(q.aux[0]) = 0x40000000u + i * 0x500000u;
            allocations[i].resize(q.len);
            ++live;
            result = i;
            return true;
        }
        result = abi::kErrNoMem;
        return true;
    case abi::OpCode::kShmMap:
        if (reject_map) result = abi::kErrNoMem;
        else *reinterpret_cast<uint64_t*>(q.aux[0]) = reinterpret_cast<uintptr_t>(allocations[q.handle].data());
        return true;
    case abi::OpCode::kShmUnmap:
        CHECK(!allocations[q.handle].empty());
        allocations[q.handle].clear();
        --live;
        return true;
    default: return false;
    }
}

void clip(Decoder& decoder, const char* path) {
    std::ifstream file(path, std::ios::binary);
    std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(file)), {});
    CHECK(!bytes.empty());
    const auto n = bytes.size();
    unsigned sent = 0, done = 0;
    const void* owner = &file;
    Result result{};
    auto receive = [&](bool drain) {
        auto* stream = decoder.find(owner);
        if (!stream || !stream->count) return;
        std::vector<uint8_t> raw(stream->previous.info().packed_size(), 255);
        int rc = decoder.receive(owner, 0, {raw.data()}, raw.size(), drain, result);
        CHECK(!rc || (rc == abi::kErrAgain && !drain));
        if (rc) return;
        ++done;
        CHECK(raw.front() == 0 && raw.back() == 0);
    };
    for (unsigned begin = 0; begin < n;) {
        unsigned end = begin + 1;
        while (end + 4 < n && (bytes[end] || bytes[end + 1] || bytes[end + 2] ||
               bytes[end + 3] != 1 || bytes[end + 4] != 9)) ++end;
        if (end + 4 >= n) end = n;
        const int rc = decoder.decode(owner, bytes.data() + begin, end - begin, result);
        CHECK(rc == 0);
        if (rc) break;
        CHECK(regs[Mode / 4] == 7 && regs[Trigger / 4] == 8);
        CHECK(regs[FormatOut / 4] == 0x40 && regs[ChromaSize / 4] == result.frame.width * result.frame.height / 4);
        CHECK(regs[Strides / 4] == (result.frame.width | (result.frame.width << 15)));
        CHECK((regs[Neighbor / 4] & 16383) == 0 && regs[Target / 4] <= max_h264_refs);
        CHECK(regs[VldLength / 4] <= (end - begin) * 8);
        auto& stream = static_cast<Engine*>(decoder.device)->streams[0];
        for (auto& a : stream.output) for (auto& b : stream.output)
            if (&a != &b && a) CHECK(a != b);
        ++sent;
        receive(false);
        begin = end;
    }
    for (unsigned i = 0; i < Session::capacity && sent > done; ++i) receive(true);
    CHECK(sent == done && sent > 0);
    decoder.release(owner);
    CHECK(live == 2); // shared input and scratch
    std::printf("%s: %u access units\n", path, done);
}
void overlay_test() {
    // DE2 mixer 1 register model. Latch on the first sleep of each vblank.
    static uint32_t mixer[4096], scaler[1024], csc[1024];
    static fb::FbDev fb{};
    constexpr unsigned frame = 320 * 192 * 3 / 2;
    constexpr unsigned span = (frame + 4095u) & ~4095u;
    std::vector<uint8_t> pixels(5 * 0x40000), src(frame, 0x41);
    fb.pixels = reinterpret_cast<uint32_t*>(pixels.data());
    fb.width = 320;
    fb.height = 180;
    fb.pitch = 1280;
    fb.fb_bytes = 0x40000;
    fb.scanout_dma = 0x50000000;
    fb.scanout_span = fb.fb_bytes;
    fb.scanout_count = 1;
    fb.scanout_extra[0] = 0x51000000;
    fb::de2::mixer = {mixer, &ring, false};
    auto& m = fb::de2::mixer;
    m.write(fb::de2::Mixer::kRoute, 1);
    m.write(fb::de2::Mixer::kAddress, 0x60000000);
    m.write(fb::de2::Mixer::kBlend, 0x101);
    m.write(fb::sunxi_de2::kBldChIsize0, Overlay::dimensions(320, 180));
    fake::device = [] { mixer[2] = 0; };
    Overlay plane{};
    plane.scaler = scaler;
    plane.csc = csc;
    FrameInfo h{};
    h.width = h.visible_width = 320;
    h.height = 192;
    h.visible_height = 180;
    Output out{nullptr, fb.pitch, fb.width, fb.height, fb.fb_bytes, true};
    // A pending UI flip owns the mixer until the address has latched.
    fb.fb_dma = 0x60000000;
    fb.vram_bytes = pixels.size();
    CHECK(!m.queued && m.queue(fb, fb.fb_bytes));
    CHECK(m.queued && !m.queue(fb, fb.fb_bytes));
    CHECK(plane.show(fb, 0, src.data(), out, h) == abi::kErrNotImpl);
    CHECK(m.show(fb, fb.fb_bytes) && !m.queued);
    // Some mixers also accept an asynchronous return to the boot surface.
    if (m.queue(fb, 0)) {
        CHECK(m.queued && !m.queue(fb, 0));
        CHECK(plane.show(fb, 0, src.data(), out, h) == abi::kErrNotImpl);
    }
    CHECK(m.show(fb, 0) && !m.queued);
    CHECK(m.read(fb::de2::Mixer::kAddress) == fb.fb_dma);
    // Reject dynamically allocated slots, the active UI and nonmatching formats.
    out.gpu += fb.fb_bytes;
    CHECK(plane.show(fb, 0, src.data(), out, h) == abi::kErrNotImpl);
    out.gpu = 0;
    CHECK(plane.show(fb, 0, src.data(), out, h) == abi::kErrNotImpl);
    out.gpu = fb.fb_bytes;
    h.visible_width -= 2;
    CHECK(plane.show(fb, 0, src.data(), out, h) == abi::kErrNotImpl);
    h.visible_width += 2;
    CHECK(m.read(fb::de2::Mixer::kRoute) == 1 && !m.read(Overlay::kAttr));
    CHECK(!plane.show(fb, 0, src.data(), out, h));
    CHECK(m.read(Overlay::kY) == fb.scanout_dma && m.read(Overlay::kUV) == fb.scanout_dma + 320 * 192);
    CHECK(m.read(fb::de2::Mixer::kRoute) == 0 && m.read(Overlay::kAttr) == Overlay::kNv12);
    CHECK(scaler[0] == 0x11 && scaler[0x88 / 4] == (1 << 20) && scaler[0xc8 / 4] == (1 << 19));
    CHECK(csc[0] == 1 && csc[4] == 1192);
    CHECK(plane.show(fb, 1, src.data(), out, h) == abi::kErrBusy);
    src.front() = 0x42;
    CHECK(!plane.show(fb, 0, src.data(), out, h));
    CHECK(m.read(Overlay::kY) == fb.scanout_dma + span);
    CHECK(pixels[fb.fb_bytes] == 0x41 && pixels[fb.fb_bytes + span] == 0x42);
    fb.scanout_extra[0] = 0;
    fb.scanout_count = 2;
    fb.hw_scanout_frame = [](fb::FbDev* d, unsigned i, bool acquire) {
        CHECK(bool(d->scanout_extra[i]) != acquire);
        d->scanout_extra[i] = acquire ? 0x51000000u + i * 0x100000u : 0u;
        return true;
    };
    Stream stream{};
    stream.reserve(fb);
    stream.reserve(fb);
    CHECK(gpusrv_int::held && fb.scanout_extra[0] && fb.scanout_extra[1]);
    H264 prev{};
    Dma* f = stream.available(prev, true, frame, plane.scanning);
    CHECK(f == stream.direct && f->cpu == pixels.data() + fb.fb_bytes * 2);
    CHECK(!plane.show(fb, 0, f->cpu, out, h, f->pa + 0x40000000));
    CHECK(m.read(Overlay::kY) == fb.scanout_dma + fb.fb_bytes);
    CHECK(plane.direct == 1 && plane.copied == 2 && plane.scanning == m.read(Overlay::kY));
    CHECK(stream.available(prev, true, frame, plane.scanning) == stream.direct + 1);
    stream.output[1] = stream.direct + 1;
    stream.dpb[0] = stream.direct + 2;
    prev.num_refs = 1;
    prev.refs[0].slot = 0;
    CHECK(stream.available(prev, false, frame, plane.scanning) == stream.direct + 3);
    CHECK(stream.available(prev, true, frame, plane.scanning) == stream.direct + 2);
    CHECK(stream.available(prev, false, fb.fb_bytes, plane.scanning) == stream.frames);
    for (unsigned i = 0; i < 6; ++i) stream.output[i] = stream.direct + i;
    CHECK(stream.available(prev, true, frame, plane.scanning) == stream.frames);
    h.full_range = true;
    CHECK(!plane.show(fb, 0, src.data(), out, h));
    CHECK(plane.config.full_range && !plane.scanning && plane.copied == 1 && !plane.direct);
    CHECK(plane.restore() && m.read(fb::de2::Mixer::kRoute) == 1 && !m.read(Overlay::kAttr));
    CHECK(!scaler[0] && !csc[0] && m.read(fb::de2::Mixer::kAddress) == 0x60000000);
    stream.release_scanout(fb);
    CHECK(!gpusrv_int::held && !fb.scanout_extra[0] && !fb.scanout_extra[1]);
    fake::device = nullptr;
    CHECK(plane.show(fb, 1, src.data(), out, h) == abi::kErrIo);
    CHECK(plane.failed && m.read(fb::de2::Mixer::kRoute) == 1 && !m.read(Overlay::kAttr));
    CHECK(plane.show(fb, 1, src.data(), out, h) == abi::kErrNotImpl);
    m = {};
}
} // namespace

int main(int argc, char** argv) {
    usr::ring_init(ring);
    fake::handler = reply;
    fake::device = [] {
        if (regs[Trigger / 4] == 8) regs[Status / 4] = outcome;
    };
    fb::FbDev display{};
    fb::attach_sunxi_ve(ring, display);
    CHECK(!display.video && requests == 4);
    present = true;
    fb::attach_sunxi_ve(ring, display);
    CHECK(!display.video && !live);
    regs[Version / 4] = ~0u;
    fb::attach_sunxi_ve(ring, display);
    CHECK(!display.video && !live);
    regs[Version / 4] = 0x16800000;
    fb::attach_sunxi_ve(ring, display);
    CHECK(display.video && display.video->h264_slots && !display.video->hevc_slots && !live);
    const auto count = requests;
    fb::attach_sunxi_ve(ring, display);
    CHECK(requests == count);
    Dma buffer{};
    reject_map = true;
    CHECK(!buffer.allocate(ring, 12345) && !live);
    reject_map = false;
    CHECK(buffer.allocate(ring, 12345) && buffer.capacity == 16384 && live == 1);
    CHECK(buffer.pa == 0x500000); // MBUS starts at physical 0x40000000
    CHECK(buffer.allocate(ring, 4) && buffer.capacity == 16384 && live == 1);
    CHECK(buffer.allocate(ring, 1000000) && buffer.capacity >= 1000000 && live == 1);
    buffer.release(ring);
    CHECK(!live);
    for (int i = 1; i < argc; ++i) clip(*display.video, argv[i]);
    auto* engine = static_cast<Engine*>(display.video->device);
    engine->input.release(ring);
    engine->scratch.release(ring);
    CHECK(!live);
    gpu::destroy(engine);
    overlay_test();
    return fake::result("sunxi-ve");
}
