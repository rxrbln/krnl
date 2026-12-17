// Host test: each open of /dev/dri/card0 is a client of its own, with its objects and losses; the process keeps the screen,
// its memory objects and the refusal after three guilty resets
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
std::vector<uint32_t> g_vram(kVram / 4);
fb::FbDev g_card;
std::atomic<uint64_t> g_token, g_done;
fb::GpuWork g_engine; // one engine: each copy is one request

// One open of the device, by its opener or by a process that inherited it
struct File {
    uint32_t pid, fid, shm;
    uint16_t uid;
    File(uint32_t p, uint16_t u = 0) : pid(p), fid(static_cast<uint32_t>(mock::g_kernel.open_drm(p, u))), shm(100 + p), uid(u) {
        mock::g_kernel.shm[shm].resize(1u << 16);
    }
    File(const File& f, uint32_t child) : pid(child), fid(f.fid), shm(100 + child), uid(f.uid) { mock::g_kernel.shm[shm].resize(1u << 16); }
    uint8_t* mem() { return mock::g_kernel.shm[shm].data(); }
    int32_t post(abi::OpCode op, uint32_t len) {
        mock::Request r;
        mock::g_kernel.post(r, pid, op, len ? shm : 0, len, mock::Kernel::kDrm, 0, fid, uid);
        return mock::g_kernel.wait(r);
    }
    int32_t call(const abi::DrmReq& r) { return memcpy(mem(), &r, sizeof(r)), post(abi::OpCode::kWrite, sizeof(r)); }
    abi::DrmResp ask(const abi::DrmReq& r, int32_t* status = nullptr) {
        abi::DrmResp a{};
        const int32_t s = call(r);
        if (status) *status = s;
        if (post(abi::OpCode::kRead, sizeof(a)) < 0) return a.status = abi::kErrReset, a;
        return memcpy(&a, mem(), sizeof(a)), a;
    }
    uint32_t buffer(uint32_t value) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = abi::kGemFlagBuffer, r.width = 4096;
        const abi::DrmResp a = ask(r);
        return !a.status && submit({a.handle, 0, 4, value}, GpuCmdOp::kBufWrite) >= 0 ? a.handle : 0;
    }
    int32_t close(uint32_t h) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemClose), r.handle = h;
        return call(r);
    }
    int32_t submit(std::vector<uint32_t> cmd, GpuCmdOp op) {
        cmd.insert(cmd.begin(), static_cast<uint32_t>(op) | static_cast<uint32_t>(cmd.size() + 1) << 16);
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit), r.cs_bytes = static_cast<uint32_t>(cmd.size() * 4);
        r.cs_shm_id = shm, r.cs_shm_off = 4096;
        memcpy(mem() + 4096, cmd.data(), cmd.size() * 4);
        return call(r);
    }
    int32_t copy(uint32_t to, uint32_t from) { return submit({to, 0, from, 0, 4}, GpuCmdOp::kPipeCopyBuffer); }
    bool holds(uint32_t h, uint32_t value) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kBufRead), r.handle = h, r.width = 4, r.cs_shm_id = shm, r.cs_shm_off = 8192;
        return call(r) >= 0 && abi::rd_le32(mem() + 8192) == value;
    }
    // guilty, innocent, unknown, flags
    std::vector<uint32_t> losses() {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kResetStatus), r.cs_shm_id = shm, r.cs_shm_off = 8192;
        if (call(r) < 0) return {};
        return {abi::rd_le32(mem() + 8196), abi::rd_le32(mem() + 8200), abi::rd_le32(mem() + 8204), abi::rd_le32(mem() + 8208)};
    }
    int32_t show() {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kModeSetCrtc), r.handle = abi::kDrmHandleScanout;
        return call(r);
    }
    void leave() { mock::g_kernel.close_drm(pid, fid); }
};

void idle() { g_engine.done = g_engine.last; } // all earlier requests are complete

// The request that hung was the last copy
void hang() {
    const uint32_t hung = g_engine.done + 1, last = g_engine.last;
    g_engine.next = last + 1, g_engine.done = last;
    g_card.gpu_reset(&g_card, {true, true, 0, hung, last});
}

void two_files() {
    File a(20), b(20);
    check(a.fid > 0 && b.fid > 0 && a.fid != b.fid, "two opens of one process are two files");
    const uint32_t x = a.buffer(0x1111), y = b.buffer(0x2222);
    check(x && y && a.holds(x, 0x1111) && b.holds(y, 0x2222), "each has its buffer");
    check(!b.holds(x, 0x1111) && b.close(x) == abi::kErrPerm && b.copy(y, x) < 0, "the other file's handle is refused");
    a.leave();
    check(b.holds(y, 0x2222) && b.copy(y, y) >= 0, "one closed: the other's buffers live on");
    check(!b.holds(x, 0x1111) && a.post(abi::OpCode::kWrite, 0) == abi::kErrReset, "the closed one's are gone");
    b.leave();
}

void forks() {
    { // the child closes last
        File p(21);
        File c(p, 22);
        const uint32_t x = p.buffer(0x3333), y = c.buffer(0x4444);
        check(x && y && c.holds(x, 0x3333) && p.holds(y, 0x4444), "a child uses the file of its parent");
        c.leave();
        check(p.post(abi::OpCode::kWrite, 0) == abi::kErrReset, "closed by the child: the file is gone");
    }
    { // the parent closes last
        File p(23);
        File c(p, 24);
        const uint32_t x = c.buffer(0x5555);
        check(x && p.holds(x, 0x5555), "the parent sees what the child made");
        p.leave();
        check(c.post(abi::OpCode::kWrite, 0) == abi::kErrReset, "closed by the parent: the file is gone");
    }
    File u(25);
    const uint32_t fid = u.fid;
    u.fid = 0x7ffffff0;
    check(u.post(abi::OpCode::kWrite, 0) == abi::kErrReset, "a file the server does not know: an error, no new client");
    u.fid = fid, u.leave();
}

bool mapped(uint32_t shm) { return g_shm.find(shm) != 0; } // by the server, the test runs in its process

// A fork that uses two opens of its parent keeps its memory objects while one of them is open
void inherited() {
    File a(26), b(26);
    File ca(a, 27), cb(b, 27);
    const uint32_t x = cb.buffer(0x6666);
    check(x && ca.holds(x, 0) == false && mapped(cb.shm), "the child uses both");
    a.leave();
    check(mapped(cb.shm) && cb.holds(x, 0x6666), "one closed: the child's object stays mapped and usable through the other");
    mock::Request r;
    mock::g_kernel.post(r, 27, abi::OpCode::kClose, 0, 0, "/dev/fb0/ctl"), (void)mock::g_kernel.wait(r);
    check(mapped(cb.shm) && cb.holds(x, 0x6666), "the child closes /dev/fb0/ctl: still mapped");
    b.leave();
    check(!mapped(cb.shm), "the last open went: unmapped");
}

void guilty() {
    File a(30), b(30), c(31);
    const uint32_t xa = a.buffer(1), xb = b.buffer(2), xc = c.buffer(3);
    idle(), check(a.copy(xa, xa) >= 0, "a"), hang();
    idle(), check(b.copy(xb, xb) >= 0, "b"), hang();
    idle(), check(a.copy(xa, xa) >= 0, "a again"), hang();
    const auto la = a.losses(), lb = b.losses(), lc = c.losses();
    check(la.size() == 4 && la[0] == 2 && la[1] == 0 && la[2] == 0, "each file counts its own guilty resets");
    check(lb.size() == 4 && lb[0] == 1 && lc.size() == 4 && lc[0] == 0, "only the file that hung is guilty");
    check(la[3] & lb[3] & abi::kResetGpuDown && !(lc[3] & abi::kResetGpuDown), "three of the process: all its files are told");
    check(a.copy(xa, xa) == abi::kErrReset && b.copy(xb, xb) == abi::kErrReset, "and refused");
    check(c.copy(xc, xc) >= 0, "another process goes on");
    a.leave(), b.leave();
    File d(30);
    const auto ld = d.losses();
    check(ld.size() == 4 && ld[0] == 0 && (ld[3] & abi::kResetGpuDown) && d.submit({}, GpuCmdOp::kNop) == abi::kErrReset,
          "a new file of the process is refused, without guilty resets of its own");
    d.leave(), c.leave();
}

void screen() {
    File a(40, 1000), b(40, 1000), o(41, 1000);
    check(a.show() >= 0 && b.show() >= 0 && o.show() == abi::kErrPerm, "the first process has the screen with all its files");
    a.leave();
    check(b.show() >= 0 && o.show() == abi::kErrPerm, "it keeps it while one is open");
    b.leave();
    File n(41, 1000);
    check(n.show() >= 0, "after its last file the next process gets it");
    n.leave(), o.leave();
}

} // namespace

fb::FbDev* fb::probe_fb(abi::IoRing&) {
    fb::FbDev& d = g_card;
    d.name = "mock", d.pixels = g_vram.data(), d.hw_present = true;
    d.width = 320, d.height = 200, d.pitch = 1280, d.bpp = 32, d.fb_bytes = 1280 * 200, d.vram_bytes = kVram;
    d.hw_wait_idle = [](fb::FbDev*) { g_done = g_token.load(); };
    d.hw_rest = [](fb::FbDev*) { return g_done >= g_token; };
    d.hw_fence = [](fb::FbDev*) -> uint64_t { return ++g_token; };
    d.hw_fence_passed = [](fb::FbDev*, uint64_t token) { return token <= g_done; };
    d.hw_work = [](fb::FbDev*, uint32_t n, fb::GpuWork& w) { return !n && (w = g_engine, true); };
    d.pipe_draw = [](fb::FbDev*, gpu::pipe::State&, const gpu::pipe::Draw&) { return false; };
    d.pipe_copy = [](fb::FbDev*, uint64_t to, uint64_t from, uint64_t n) {
        memmove(reinterpret_cast<uint8_t*>(g_vram.data()) + to, reinterpret_cast<uint8_t*>(g_vram.data()) + from, n);
        ++g_engine.count, g_engine.last = g_engine.next++;
        return true;
    };
    return &d;
}

int main() {
    g_engine = {0, 1, 0, 0};
    std::thread(server_main, 0).detach();
    two_files();
    forks();
    inherited();
    guilty();
    screen();
    printf("file_test: %d checks, %d failed\n", g_checks, g_failed);
    fflush(stdout);
    _Exit(g_failed != 0);
}
