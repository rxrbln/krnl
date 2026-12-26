// Host test: a driver gives its ring up (FbDev::hw_lost). GPU work is refused with kErrReset and every client sees
// kResetGpuDown, also when the driver withdraws its hooks; freeing, queries, fences and the display go on. Once the
// driver has a ring again, new opens work and old ones stay refused.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mock_kernel.h"
#include "soft_card.h"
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
fb::FbDev g_card, g_hooks; // the card, and its hooks while it has a ring
std::atomic<uint64_t> g_token, g_done;
std::atomic<int> g_gpu_copies, g_shaders, g_destroyed, g_freed, g_queries, g_busy; // g_busy: GPU work asked for while lost

bool lost() { return g_card.hw_lost; }
void work() { g_busy += lost(); }

struct File {
    uint32_t pid, fid, shm;
    explicit File(uint32_t p) : pid(p), fid(static_cast<uint32_t>(mock::g_kernel.open_drm(p))), shm(100 + p) {
        mock::g_kernel.shm[shm].resize(1u << 16);
    }
    uint8_t* mem() { return mock::g_kernel.shm[shm].data(); }
    int32_t post(abi::OpCode op, uint32_t len) {
        mock::Request r;
        mock::g_kernel.post(r, pid, op, len ? shm : 0, len, mock::Kernel::kDrm, 0, fid);
        return mock::g_kernel.wait(r);
    }
    int32_t call(const abi::DrmReq& r) { // 0 or the error
        memcpy(mem(), &r, sizeof(r));
        const int32_t s = post(abi::OpCode::kWrite, sizeof(r));
        return s < 0 ? s : 0;
    }
    abi::DrmResp ask(const abi::DrmReq& r) {
        abi::DrmResp a{};
        (void)call(r);
        if (post(abi::OpCode::kRead, sizeof(a)) < 0) return a.status = abi::kErrReset, a;
        return memcpy(&a, mem(), sizeof(a)), a;
    }
    int32_t submit(std::vector<uint32_t> cmd, GpuCmdOp op) {
        cmd.insert(cmd.begin(), static_cast<uint32_t>(op) | static_cast<uint32_t>(cmd.size() + 1) << 16);
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit), r.cs_bytes = static_cast<uint32_t>(cmd.size() * 4);
        r.cs_shm_id = shm, r.cs_shm_off = 4096;
        memcpy(mem() + 4096, cmd.data(), cmd.size() * 4);
        return call(r);
    }
    uint32_t buffer() {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = abi::kGemFlagBuffer, r.width = 4096;
        const abi::DrmResp a = ask(r);
        return a.status ? 0 : a.handle;
    }
    int32_t close(uint32_t h) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemClose), r.handle = h;
        return call(r);
    }
    int32_t shader(uint32_t id, int stage = 0) {
        static const auto prog = soft::build("void main() { gl_Position = gl_Vertex; }", "void main() { gl_FragColor = vec4(1.0); }");
        const std::vector<uint8_t>& w = prog->wire[stage];
        std::vector<uint32_t> cmd(2 + (w.size() + 3) / 4);
        cmd[0] = id, cmd[1] = static_cast<uint32_t>(w.size());
        memcpy(&cmd[2], w.data(), w.size());
        return submit(cmd, GpuCmdOp::kPipeShaderCreate);
    }
    int32_t copy(uint32_t to, uint32_t from) { return submit({to, 0, from, 0, 4}, GpuCmdOp::kPipeCopyBuffer); }
    int32_t draw() { return submit({static_cast<uint32_t>(abi::PipePrim::kTriangles), 0, 3, 1, 0}, GpuCmdOp::kPipeDraw); }
    // available of the query's result, ~0 for an error
    uint32_t query(uint32_t id, bool wait) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kPipeQuery), r.handle = id, r.flags = wait ? abi::kPipeQueryWait : 0u;
        r.cs_shm_id = shm, r.cs_shm_off = 8192;
        return call(r) < 0 ? ~0u : abi::rd_le32(mem() + 8196);
    }
    bool down() {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kResetStatus), r.cs_shm_id = shm, r.cs_shm_off = 8192;
        return call(r) >= 0 && (abi::rd_le32(mem() + 8208) & abi::kResetGpuDown);
    }
    int32_t read(uint32_t h) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kReadPixels), r.handle = h, r.width = 8, r.height = 8, r.cs_shm_id = shm, r.cs_shm_off = 8192;
        return ask(r).status;
    }
    uint32_t surface(uint32_t kind = abi::kGemFlag2d) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = abi::kGemFlagVram | kind, r.width = 64, r.height = 32;
        r.fmt = static_cast<uint32_t>(abi::Fmt2d::kXrgb8888);
        const abi::DrmResp a = ask(r);
        return a.status ? 0 : a.handle;
    }
    int32_t show(uint32_t h) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kModeSetCrtc), r.handle = h;
        return call(r);
    }
    void leave() { mock::g_kernel.close_drm(pid, fid); }
};

// As nv-tesla and nv-fermi did: the ring goes, queued work is lost, and the driver may take its hooks away
void lose(bool withdraw) {
    g_card.hw_lost = true;
    g_card.gpu_reset(&g_card, {false, false, 0, 0, 0});
    if (!withdraw) return;
    g_card.pipe_draw = nullptr, g_card.pipe_copy = nullptr, g_card.pipe_shader_create = nullptr;
    g_card.pipe_query_create = nullptr, g_card.pipe_query_begin = nullptr, g_card.pipe_query_end = nullptr;
    g_card.hw_fence = nullptr, g_card.hw_fence_passed = nullptr, g_card.hw_wait_idle = nullptr;
}
// The driver has a new ring: its hooks are back and the flag goes
void recover() {
    const fb::FbDev h = g_hooks;
    g_card.pipe_draw = h.pipe_draw, g_card.pipe_copy = h.pipe_copy, g_card.pipe_shader_create = h.pipe_shader_create;
    g_card.pipe_query_create = h.pipe_query_create, g_card.pipe_query_begin = h.pipe_query_begin, g_card.pipe_query_end = h.pipe_query_end;
    g_card.hw_fence = h.hw_fence, g_card.hw_fence_passed = h.hw_fence_passed, g_card.hw_wait_idle = h.hw_wait_idle;
    g_card.hw_lost = false;
}

void lost_ring(bool withdraw) {
    File a(10 + withdraw * 10);
    const uint32_t x = a.buffer(), y = a.buffer();
    check(x && y && !a.shader(1) && !a.shader(2, 1) && !a.submit({1, 2}, GpuCmdOp::kPipeBindShaders), "objects");
    check(!a.copy(y, x) && g_gpu_copies == 1, "a copy on the GPU");
    check(!a.submit({7, static_cast<uint32_t>(abi::PipeQueryType::kFence), 0}, GpuCmdOp::kPipeQueryBegin) &&
          !a.submit({7}, GpuCmdOp::kPipeQueryEnd) && a.query(7, false) == 0u, "a fence of work not done");
    const uint32_t rows = a.surface(0), flat = a.surface();
    check(rows && flat && !a.read(rows) && !a.read(flat), "reads of rows");
    lose(withdraw);
    File b(11 + withdraw * 10); // opened after the loss
    const int busy = g_busy;
    check(a.copy(y, x) == abi::kErrReset && a.draw() == abi::kErrReset && a.shader(3) == abi::kErrReset &&
          a.submit({0, 0, 0}, GpuCmdOp::kPipeClear) == abi::kErrReset && a.submit({1, 1, 1}, GpuCmdOp::kPipeDispatch) == abi::kErrReset,
          "copies, draws, shaders, clears and compute are refused, not done in software");
    check(b.shader(1) == abi::kErrReset && b.copy(y, x) == abi::kErrReset, "for a file opened after the loss, too");
    check(g_gpu_copies == 1, "no copy ran");
    check(a.down() && b.down(), "every client is told that the GPU is down");
    check(a.query(7, true) == abi::kPipeQueryLost, "the fence's work was lost, without a wait");
    check(!a.submit({8, static_cast<uint32_t>(abi::PipeQueryType::kFence), 0}, GpuCmdOp::kPipeQueryBegin) &&
          !a.submit({8}, GpuCmdOp::kPipeQueryEnd) && a.query(8, true) == abi::kPipeQueryLost && !a.submit({8}, GpuCmdOp::kPipeQueryDestroy),
          "new fences and queries are lost at once");
    check(a.read(rows) == abi::kErrReset && !a.read(flat), "rows that the GPU may have drawn to are not read, 2D surfaces are");
    check(!b.read(b.surface(0)), "a file without lost work reads its rows");
    const int destroyed = g_destroyed, freed = g_freed, queries = g_queries;
    check(!a.submit({1}, GpuCmdOp::kPipeShaderDestroy) && !a.close(x) && !a.submit({7}, GpuCmdOp::kPipeQueryDestroy),
          "objects can be freed");
    const uint32_t d = b.buffer(), s = b.surface();
    check(d && !b.show(abi::kDrmHandleScanout), "the display goes on");
    check(s && !b.submit({s, 1, 2, 30, 20, 0x123456}, GpuCmdOp::kFillRect), "2D goes on with the CPU");
    abi::DrmReq atlas{};
    atlas.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    atlas.flags = abi::kGemFlag2d | abi::kGemFlagShm;
    atlas.fmt = static_cast<uint32_t>(abi::Fmt2d::kA1);
    atlas.width = 32, atlas.height = 8;
    const uint32_t font = b.ask(atlas).handle;
    check(font && !b.submit({font, 0, 0, 0, 0, 32, 1, 0x55aa55aa}, GpuCmdOp::kTexWrite), "font upload after loss");
    check(b.submit({font, 0, 0, 0, 0, 32, 2, 0}, GpuCmdOp::kTexWrite) == abi::kErrInval, "short atlas upload");
    atlas.flags = abi::kGemFlag2d | abi::kGemFlagVram;
    const uint32_t video = b.ask(atlas).handle;
    check(video && b.submit({video, 0, 0, 0, 0, 32, 1, 0}, GpuCmdOp::kTexWrite) == abi::kErrReset, "no VRAM atlas uploads");
    check(b.submit({d, 0, 0, 0, 0, 1, 1, 0}, GpuCmdOp::kTexWrite) == abi::kErrReset, "no pipe buffer uploads");
    check(g_busy == busy, "nothing asks the lost ring for work or waits on it");
    check(g_destroyed == destroyed && g_freed == freed && g_queries == queries, "freed objects stay held while the GPU may still use them");

    recover();
    File c(12 + withdraw * 10);
    check(!c.shader(1) && !c.copy(c.buffer(), c.buffer()) && g_gpu_copies == 2 && !c.down(), "a new open works again");
    check(a.copy(y, x) == abi::kErrReset && a.shader(4) == abi::kErrReset && a.down() && g_gpu_copies == 2,
          "a file from before stays refused and down");
    check(!a.submit({2}, GpuCmdOp::kPipeShaderDestroy) && !a.close(y), "and can still free its objects");
    check(g_destroyed > destroyed && g_freed > freed && g_queries < queries, "what was held goes with the new ring");
    a.leave(), b.leave(), c.leave();
    g_gpu_copies = 0;
}

} // namespace

fb::FbDev* fb::probe_fb(abi::IoRing&) {
    fb::FbDev& d = g_card;
    d.name = "mock", d.pixels = g_vram.data(), d.hw_present = true;
    d.width = 320, d.height = 200, d.pitch = 1280, d.bpp = 32, d.fb_bytes = 1280 * 200, d.vram_bytes = kVram;
    d.hw_wait_idle = [](fb::FbDev*) { work(), g_done = g_token.load(); };
    d.hw_rest = [](fb::FbDev*) { return g_done >= g_token; };
    d.hw_fence = [](fb::FbDev*) -> uint64_t { return work(), ++g_token; };
    d.hw_fence_passed = [](fb::FbDev*, uint64_t token) { return token <= g_done; };
    d.hw_vram_free = [](fb::FbDev*, uint64_t, uint64_t) { ++g_freed; };
    d.pipe_draw = [](fb::FbDev*, gpu::pipe::State&, const gpu::pipe::Draw&) { return work(), true; };
    d.pipe_caps = [](fb::FbDev*, abi::PipeCaps& c) { c.max_tex_size = 4096, c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed); };
    d.pipe_2d_pitch = 64, d.pipe_cpu_upload = true;
    d.pipe_copy = [](fb::FbDev*, uint64_t to, uint64_t from, uint64_t n) {
        work(), ++g_gpu_copies;
        memmove(reinterpret_cast<uint8_t*>(g_vram.data()) + to, reinterpret_cast<uint8_t*>(g_vram.data()) + from, n);
        return true;
    };
    d.pipe_shader_create = [](fb::FbDev*, const gpu::shader::Module&) -> gpu::pipe::Shader* {
        return work(), ++g_shaders, reinterpret_cast<gpu::pipe::Shader*>(new int);
    };
    d.pipe_shader_destroy = [](fb::FbDev*, gpu::pipe::Shader* s) { --g_shaders, ++g_destroyed, delete reinterpret_cast<int*>(s); };
    d.pipe_query_create = [](fb::FbDev*, abi::PipeQueryType, uint32_t) -> gpu::pipe::Query* {
        return work(), ++g_queries, reinterpret_cast<gpu::pipe::Query*>(new int);
    };
    d.pipe_query_begin = [](fb::FbDev*, gpu::pipe::Query*) { return work(), true; };
    d.pipe_query_end = [](fb::FbDev*, gpu::pipe::Query*) { return work(), true; };
    d.pipe_query_result = [](fb::FbDev*, gpu::pipe::Query*, bool, uint64_t& v) {
        return v = 0, lost() ? fb::QueryState::kLost : fb::QueryState::kPending;
    };
    d.pipe_query_destroy = [](fb::FbDev*, gpu::pipe::Query* q) { --g_queries, delete reinterpret_cast<int*>(q); };
    g_hooks = d;
    return &d;
}

int main() {
    std::thread(server_main, 0).detach();
    lost_ring(false);
    lost_ring(true);
    printf("lost_test: %d checks, %d failed\n", g_checks, g_failed);
    fflush(stdout);
    _Exit(g_failed != 0);
}
