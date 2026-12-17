// Host test: buffers whose pages a client shares with the GPU: contents, limits, and when the pages are free again
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mock_kernel.h"
#include <atomic>

using abi::GpuCmdOp;

namespace {

int g_checks, g_failed;
void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) ++g_failed, printf("FAIL %s\n", what);
}

constexpr size_t kVram = 16u << 20;
constexpr uint32_t kMiB = 1u << 20;
std::vector<uint32_t> g_vram(kVram / 4);
fb::FbDev g_card;
std::atomic<uint64_t> g_token, g_done;
std::atomic<int> g_waits, g_maps, g_unmaps;
std::atomic<bool> g_refuse;

// What the GPU reaches behind the video memory
std::map<uint64_t, std::vector<uint64_t>> g_table;
std::atomic<uint64_t> g_next{kVram + 4096};

uint8_t* at(uint64_t off) {
    if (off < kVram) return reinterpret_cast<uint8_t*>(g_vram.data()) + off;
    const auto it = --g_table.upper_bound(off);
    const uint64_t in = off - it->first;
    return reinterpret_cast<uint8_t*>(it->second.at(in / 4096)) + in % 4096;
}

struct Client {
    uint32_t pid, shm;
    explicit Client(uint32_t p) : pid(p), shm(100 + p) { mock::g_kernel.shm[shm].resize(kMiB); }
    uint8_t* mem() { return mock::g_kernel.shm[shm].data(); }
    int32_t post(abi::OpCode op, uint32_t len) {
        mock::Request r;
        mock::g_kernel.post(r, pid, op, len ? shm : 0, len);
        return mock::g_kernel.wait(r);
    }
    int32_t call(const abi::DrmReq& r) { return memcpy(mem(), &r, sizeof(r)), post(abi::OpCode::kWrite, sizeof(r)); }
    abi::DrmResp ask(const abi::DrmReq& r) {
        abi::DrmResp a{};
        (void)call(r), post(abi::OpCode::kRead, sizeof(a));
        return memcpy(&a, mem(), sizeof(a)), a;
    }
    abi::DrmResp make(uint32_t bytes, uint32_t flags = abi::kGemFlagBuffer | abi::kGemFlagShm) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = flags, r.width = bytes;
        return ask(r);
    }
    abi::DrmResp resources() {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGetResources);
        return ask(r);
    }
    uint32_t caps() { return resources().caps; }
    void close(uint32_t h) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemClose), r.handle = h;
        check(call(r) >= 0, "gem close");
    }
    int32_t submit(std::vector<uint32_t> cmd, GpuCmdOp op, uint32_t from = 0) {
        cmd.insert(cmd.begin(), static_cast<uint32_t>(op) | static_cast<uint32_t>(cmd.size() + 1) << 16);
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit), r.cs_bytes = static_cast<uint32_t>(cmd.size() * 4);
        r.cs_shm_id = from ? from : shm, r.cs_shm_off = from ? 0 : 4096;
        memcpy(mock::g_kernel.shm[r.cs_shm_id].data() + r.cs_shm_off, cmd.data(), cmd.size() * 4);
        return call(r);
    }
    int32_t read(uint32_t h, uint32_t off, uint32_t n, uint32_t to) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kBufRead), r.handle = h, r.x = off, r.width = n;
        r.cs_shm_id = to, r.cs_shm_off = 4096;
        return call(r);
    }
    void leave() { post(abi::OpCode::kClose, 0); }
};

bool exists(uint32_t shm) {
    std::lock_guard<std::mutex> l(mock::g_kernel.m);
    return mock::g_kernel.shm.count(shm) != 0;
}
bool gone_soon(uint32_t shm) { // the server looks at it 50 ms after the last request
    for (int i = 0; i < 400 && exists(shm); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    return !exists(shm);
}
void finish_all() { g_done = g_token.load(); }

void contents(bool gpu) {
    Client c(10);
    check(c.caps() & abi::kDrmCapShmBuffer, "the capability");
    const int maps = g_maps;
    const abi::DrmResp a = c.make(5000), b = c.make(3 * kMiB), v = c.make(8192, abi::kGemFlagBuffer);
    check(!a.status && a.shm_id && a.size == 5000 && !b.status && b.shm_id && b.shm_id != a.shm_id, "two buffers");
    check(!v.status && !v.shm_id, "one that is not shared");
    check(g_maps - maps == (gpu ? 2 : 0), "the GPU has their pages");
    auto &pa = mock::g_kernel.shm[a.shm_id], &pb = mock::g_kernel.shm[b.shm_id];
    check(pa.size() == 8192 && pb.size() == 3 * kMiB && mock::g_kernel.granted[a.shm_id] == c.pid, "whole pages for this client alone");
    bool zero = true;
    for (uint8_t x : pa) zero &= !x;
    check(zero, "filled with 0");

    for (size_t i = 0; i < pb.size(); ++i) pb[i] = static_cast<uint8_t>(i * 7 + (i >> 12));
    check(c.submit({a.handle, 100, b.handle, 2 * kMiB + 8, 4096}, GpuCmdOp::kPipeCopyBuffer) >= 0 &&
          !memcmp(&pa[100], &pb[2 * kMiB + 8], 4096), "a copy between them without any transfer");
    check(c.submit({v.handle, 0, a.handle, 0, 5000}, GpuCmdOp::kPipeCopyBuffer) >= 0 && c.read(v.handle, 0, 5000, c.shm) >= 0 &&
          !memcmp(c.mem() + 4096, pa.data(), 5000), "a copy into an ordinary one");
    check(c.submit({b.handle, 4092, 8, 0x11223344, 0x55667788}, GpuCmdOp::kBufWrite) >= 0 && pb[4092] == 0x44 && pb[4099] == 0x55, "kBufWrite");
    check(c.read(b.handle, 4090, 70000, c.shm) >= 0 && !memcmp(c.mem() + 4096, &pb[4090], 70000), "kBufRead");
    check(c.submit({a.handle, 4000, b.handle, 0, 1001}, GpuCmdOp::kPipeCopyBuffer) < 0, "a copy past the end is refused");

    check(c.submit({b.handle, 0, a.handle, 0, 16}, GpuCmdOp::kPipeCopyBuffer, b.shm_id) < 0, "commands from a shared buffer are refused");
    check(c.read(a.handle, 0, 64, b.shm_id) < 0, "results into one, too");
    check(exists(b.shm_id) && c.read(b.handle, 4090, 70000, c.shm) >= 0, "and it stays as it is");
    c.leave(), finish_all();
    check(gone_soon(a.shm_id) && gone_soon(b.shm_id) && !g_card.sys_used, "the client leaves: all pages are free");
}

void life() {
    Client c(11);
    const abi::DrmResp a = c.make(kMiB);
    const int unmaps = g_unmaps, waits = g_waits;
    c.close(a.handle);
    check(exists(a.shm_id) && g_unmaps == unmaps && g_waits == waits && g_card.sys_used == kMiB, "closed in use: the pages stay and count");
    finish_all();
    check(gone_soon(a.shm_id) && g_unmaps == unmaps + 1 && !g_card.sys_used, "free once the fence passed");

    g_refuse = true;
    const size_t objects = mock::g_kernel.granted.size();
    check(c.make(kMiB).status == abi::kErrNoMem && mock::g_kernel.granted.size() == objects && !g_card.sys_used, "the GPU cannot map it: nothing is left");
    g_refuse = false;
    c.leave();
}

void limits() {
    Client a(12), b(13), d(14);
    (void)a.caps();
    g_card.sys_limit = 8 * kMiB;
    check(a.resources().vram_off == 4, "the client can ask for its limit");
    const abi::DrmResp x = a.make(3 * kMiB), y = a.make(kMiB);
    check(!x.status && !y.status && a.make(1).status == abi::kErrNoMem, "half of the limit for one client");
    check(!b.make(3 * kMiB).status && !d.make(kMiB).status, "other clients have their own");
    check(d.make(kMiB).status == abi::kErrNoMem, "all clients together");
    const int waits = g_waits;
    a.close(x.handle);
    check(!a.make(2 * kMiB).status && g_waits == waits + 1, "room that only waits for its fence");
    g_card.sys_used += 2 * kMiB;
    check(d.make(kMiB).status == abi::kErrNoMem, "what the driver holds counts");
    g_card.sys_used -= 2 * kMiB;
    check(a.make(0).status == abi::kErrInval, "no size");
    a.leave(), b.leave(), d.leave(), finish_all();
    check(gone_soon(y.shm_id) && !g_card.sys_used, "all free");
    g_card.sys_limit = 64 * kMiB;
}

void reset() {
    Client c(15);
    const abi::DrmResp a = c.make(kMiB), b = c.make(kMiB);
    g_card.gpu_reset(&g_card, {false, true, 1, 0, 0}), g_card.gpu_reset(&g_card, {true, true, 0, 0, 0});
    c.close(a.handle), finish_all();
    (void)c.make(64, abi::kGemFlagBuffer); // looks at the fences
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    check(exists(a.shm_id) && g_card.sys_used == 2 * kMiB, "an engine may still run: the pages stay and count");
    g_card.gpu_reset(&g_card, {true, true, 1, 0, 0});
    (void)c.make(64, abi::kGemFlagBuffer);
    check(gone_soon(a.shm_id) && exists(b.shm_id) && g_card.sys_used == kMiB, "a reset that works frees them");
    c.leave(), finish_all();
    check(gone_soon(b.shm_id), "the other one");
}

void without_hooks() {
    const auto map = g_card.hw_sys_map;
    g_card.hw_sys_map = nullptr;
    Client c(16);
    const abi::DrmResp a = c.make(kMiB);
    check(!(c.caps() & abi::kDrmCapShmBuffer) && !a.status && a.handle && !a.shm_id, "a driver without the hooks: an ordinary buffer");
    c.leave(), finish_all();
    g_card.hw_sys_map = map;
}

} // namespace

fb::FbDev* fb::probe_fb(abi::IoRing&) {
    fb::FbDev& d = g_card;
    d.name = "mock", d.pixels = g_vram.data(), d.hw_present = true;
    d.sys_reach = 16 * kMiB, d.width = 320, d.height = 200, d.pitch = 1280, d.bpp = 32, d.fb_bytes = 1280 * 200, d.vram_bytes = kVram;
    d.hw_wait_idle = [](fb::FbDev*) { ++g_waits, finish_all(); };
    d.hw_rest = [](fb::FbDev*) { return g_done >= g_token; };
    d.hw_fence = [](fb::FbDev*) -> uint64_t { return ++g_token; };
    d.hw_fence_passed = [](fb::FbDev*, uint64_t token) { return token <= g_done; };
    d.pipe_draw = [](fb::FbDev*, gpu::pipe::State&, const gpu::pipe::Draw&) { return false; };
    d.pipe_copy = [](fb::FbDev*, uint64_t to, uint64_t from, uint64_t n) {
        for (uint64_t i = 0; i < n; ++i) *at(to + i) = *at(from + i);
        return true;
    };
    d.hw_sys_map = [](fb::FbDev*, const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off) {
        check(page == 4096 && reinterpret_cast<uintptr_t>(cpu) == bus[0], "arguments of hw_sys_map");
        if (g_refuse) return false;
        off = g_next, g_next += (uint64_t{count} + 1) * page;
        return g_table[off].assign(bus, bus + count), ++g_maps, true;
    };
    d.hw_sys_unmap = [](fb::FbDev*, uint64_t off) { g_unmaps += static_cast<int>(g_table.erase(off)); };
    return &d;
}

int main() {
    std::thread(server_main, 0).detach();
    {
        Client c(9);
        (void)c.caps(), c.leave();
        check(g_card.sys_limit == 16 * kMiB, "the limit follows what the GPU reaches"), g_card.sys_limit = 64 * kMiB;
    }
    contents(true);
    life();
    limits();
    reset();
    without_hooks();
    g_card.pipe_draw = nullptr, g_card.hw_sys_map = nullptr; // the pipe in software
    contents(false);
    check(g_maps == g_unmaps && g_table.empty(), "no entry is left");
    printf("shared_test: %d checks, %d failed\n", g_checks, g_failed);
    fflush(stdout);
    _Exit(g_failed != 0);
}
