// Host test: shaders and memory that queued GPU work may still use are released when its fence passes, without waiting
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

// --- a GPU whose work completes when the test says so ---

constexpr size_t kVram = 16u << 20;
constexpr int kCodeSlots = 4;
std::vector<uint32_t> g_vram(kVram / 4);
fb::FbDev g_card;
std::atomic<uint64_t> g_token, g_done;
std::atomic<int> g_waits, g_shaders, g_destroyed, g_freed;

uint64_t fence(fb::FbDev*) { return ++g_token; }
bool fence_passed(fb::FbDev*, uint64_t token) { return token <= g_done; }

void finish(uint64_t token) { g_done = token; }
void finish_all() { g_done = g_token.load(); }

// Clients of the server
struct Client {
    uint32_t pid, shm;
    std::vector<uint32_t> cs;

    explicit Client(uint32_t p) : pid(p), shm(100 + p) { mock::g_kernel.shm[shm].resize(1u << 20); }
    uint8_t* mem() { return mock::g_kernel.shm[shm].data(); }
    int32_t post(abi::OpCode op, uint32_t len) {
        mock::Request r;
        mock::g_kernel.post(r, pid, op, len ? shm : 0, len);
        return mock::g_kernel.wait(r);
    }
    int32_t call(const abi::DrmReq& r) { return memcpy(mem(), &r, sizeof(r)), post(abi::OpCode::kWrite, sizeof(r)); }
    void leave() { post(abi::OpCode::kClose, 0); }
    uint32_t buffer(uint32_t bytes) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = abi::kGemFlagBuffer, r.width = bytes;
        if (call(r) < 0) return 0;
        post(abi::OpCode::kRead, sizeof(abi::DrmResp));
        abi::DrmResp a;
        return memcpy(&a, mem(), sizeof(a)), a.handle;
    }
    void close(uint32_t h) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemClose), r.handle = h;
        check(call(r) >= 0, "gem close");
    }
    bool submit(std::vector<uint32_t> cmd, GpuCmdOp op) {
        cmd.insert(cmd.begin(), static_cast<uint32_t>(op) | static_cast<uint32_t>(cmd.size() + 1) << 16);
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit), r.cs_bytes = static_cast<uint32_t>(cmd.size() * 4);
        r.cs_shm_id = shm, r.cs_shm_off = 4096;
        memcpy(mem() + 4096, cmd.data(), cmd.size() * 4);
        return call(r) >= 0;
    }
    bool shader(uint32_t id, int stage = 0) {
        static const auto prog = soft::build("void main() { gl_Position = gl_Vertex; }", "void main() { gl_FragColor = vec4(1.0); }");
        const std::vector<uint8_t>& w = prog->wire[stage];
        std::vector<uint32_t> cmd(2 + (w.size() + 3) / 4);
        cmd[0] = id, cmd[1] = static_cast<uint32_t>(w.size());
        memcpy(&cmd[2], w.data(), w.size());
        return submit(cmd, GpuCmdOp::kPipeShaderCreate);
    }
    bool destroy(uint32_t id) { return submit({id}, GpuCmdOp::kPipeShaderDestroy); }
};

bool soon(const std::atomic<int>& v, int want) { // the server looks at it 50 ms after the last request
    for (int i = 0; i < 400 && v != want; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    return v == want;
}

void shaders() {
    Client c(10);
    check(c.shader(1) && c.shader(2) && g_shaders == 2, "two shaders");
    check(c.destroy(1), "destroy");
    check(g_waits == 0 && g_destroyed == 0, "a shader in use stays, nothing waits");
    const uint64_t first = g_token;
    check(c.shader(2) && g_waits == 0 && g_destroyed == 0, "a replaced shader stays, too");
    finish(first);
    check(c.shader(3) && g_destroyed == 1, "only the shader whose fence passed is freed");
    finish_all();
    check(soon(g_destroyed, 2) && g_waits == 0, "the other one without a further request");

    check(c.shader(4) && c.shader(5) && g_shaders == kCodeSlots, "all memory for shaders in use");
    check(c.destroy(4) && g_destroyed == 2, "destroy");
    check(c.shader(6) && g_waits == 1 && g_destroyed == 3, "memory of a retired shader is needed: the server waits for it");
    check(c.shader(7) && g_waits == 1 && g_shaders == kCodeSlots, "nothing retired: no wait, the shader runs in software");

    c.leave();
    check(g_waits == 1 && g_destroyed == 3, "a client leaves: nothing waits for its shaders");
    finish_all();
    check(soon(g_destroyed, 7) && g_shaders == 0, "they go when their fence passed");
}

void memory() {
    Client a(11), b(12);
    const int waits = g_waits, freed = g_freed;
    const uint32_t h = a.buffer(5u << 20);
    check(h && b.buffer(1u << 20), "buffers");
    a.close(h);
    check(g_waits == waits && g_freed == freed, "a closed buffer stays, nothing waits");
    const uint32_t small = b.buffer(5u << 20);
    check(small && g_waits == waits && g_freed == freed, "other memory while there is some");
    (void)b.buffer(8u << 20); // more than is free in one piece
    check(g_waits == waits + 1 && g_freed == freed + 1, "memory runs out: the server waits for the retired range");
    check(b.buffer(5u << 20) && g_waits == waits + 1, "which is free again");
    b.leave();
    check(g_waits == waits + 1 && g_freed == freed + 1, "a client leaves: nothing waits for its buffers");
    finish_all();
    check(soon(g_freed, freed + 4), "they go when their fence passed");
    a.leave();
}

void without_fences() {
    g_card.hw_fence = nullptr, g_card.hw_fence_passed = nullptr;
    Client c(13);
    const int waits = g_waits, destroyed = g_destroyed;
    check(c.shader(1) && c.destroy(1) && g_waits == waits + 1 && g_destroyed == destroyed + 1, "no fences: wait, then destroy");
    check(c.shader(1), "create");
    c.leave();
    check(g_waits == waits + 2 && g_destroyed == destroyed + 2, "the same when a client leaves");
}

// A draw the driver refuses, with no software stand-in, fails and lists the driver's reason
void refusal() {
    Client c(14);
    const auto listed = [] {
        gpu::Vec<char> v;
        gpusrv::pipe_sw_stats(v), (void)v.push('\0');
        return strstr(v.data(), "pipe_fail[draw:test_refusal]=1") != nullptr;
    };
    check(c.shader(1) && c.shader(2, 1) && c.submit({1, 2}, GpuCmdOp::kPipeBindShaders), "shaders");
    const fb::FbDev card = g_card;
    g_card.pipe_draw_supported = [](fb::FbDev* d, const gpu::pipe::State&, const gpu::pipe::Draw&) {
        return d->pipe_reason = "test refusal", false;
    };
    g_card.pixels = nullptr; // no software stand-in
    const bool before = listed();
    const bool drawn = c.submit({static_cast<uint32_t>(abi::PipePrim::kTriangles), 0, 3, 1, 0}, GpuCmdOp::kPipeDraw);
    g_card.pipe_draw_supported = card.pipe_draw_supported, g_card.pixels = card.pixels;
    check(!before && !drawn && listed(), "a refused draw fails and lists the driver's reason");
    c.leave();
}

// A draw that pipe_draw_supported accepted comes marked, so the driver need not check it again
void marked() {
    Client c(15);
    static int seen; // 0: no draw, 1: unmarked, 2: marked
    const fb::FbDev card = g_card;
    g_card.pipe_draw = [](fb::FbDev*, gpu::pipe::State&, const gpu::pipe::Draw& d) { return seen = 1 + d.supported, true; };
    g_card.pipe_draw_supported = [](fb::FbDev*, const gpu::pipe::State&, const gpu::pipe::Draw&) { return true; };
    g_card.pipe_query_create = [](fb::FbDev*, abi::PipeQueryType, uint32_t) { return reinterpret_cast<gpu::pipe::Query*>(new int); };
    g_card.pipe_query_destroy = [](fb::FbDev*, gpu::pipe::Query* q) { delete reinterpret_cast<int*>(q); };
    g_card.pipe_query_begin = g_card.pipe_query_end = [](fb::FbDev*, gpu::pipe::Query*) { return true; };
    g_card.pipe_query_result = [](fb::FbDev*, gpu::pipe::Query*, bool, uint64_t& v) { return v = 0, fb::QueryState::kReady; };
    check(c.shader(1) && c.shader(2, 1) && c.submit({1, 2}, GpuCmdOp::kPipeBindShaders), "shaders");
    const std::vector<uint32_t> draw{static_cast<uint32_t>(abi::PipePrim::kTriangles), 0, 3, 1, 0};
    check(c.submit(draw, GpuCmdOp::kPipeDraw) && seen == 2, "accepted by pipe_draw_supported: marked");
    // a samples query that begins changes the state after pipe_draw_supported: the next draw is checked again
    check(c.submit({9, static_cast<uint32_t>(abi::PipeQueryType::kSamplesPassed), 0}, GpuCmdOp::kPipeQueryBegin), "query");
    check(c.submit(draw, GpuCmdOp::kPipeDraw) && seen == 1, "counting samples from this draw on: not marked");
    check(c.submit(draw, GpuCmdOp::kPipeDraw) && seen == 2, "then marked again");
    check(c.submit({9}, GpuCmdOp::kPipeQueryEnd), "query end");
    g_card.pipe_draw_supported = nullptr, seen = 0;
    check(c.submit(draw, GpuCmdOp::kPipeDraw) && seen == 1, "without it: not marked");
    c.leave();
    g_card = card;
}

// Reuse the very same bindings before and after a buffer write. An
// unchanged vertex layout must not keep the old contents version alive.
void geometry_write() {
    Client c(16);
    const auto card = g_card;
    g_card.pipe_draw = nullptr;
    const uint32_t h = c.buffer(256);
    static uint64_t version;
    static unsigned compiled, released;
    static int program;
    g_card.pipe_shader_create = [](fb::FbDev*, const gpu::shader::Module& ir) -> gpu::pipe::Shader* {
        check(ir.stage == gpu::shader::Stage::kFragment, "raster hook compiles only fragment shaders");
        return ++compiled == 1 ? reinterpret_cast<gpu::pipe::Shader*>(&program) : nullptr;
    };
    g_card.pipe_shader_destroy = [](fb::FbDev*, gpu::pipe::Shader* shader) {
        check(shader == reinterpret_cast<gpu::pipe::Shader*>(&program), "retire raster shader");
        ++released;
    };
    g_card.pipe_raster = [](fb::FbDev*, const gpu::pipe::State& st, const gpu::pipe::Draw&) {
        auto* expected = reinterpret_cast<gpu::pipe::Shader*>(&program);
        check(st.fs && st.fs != expected && st.raster_fs == (compiled == 1 ? expected : nullptr),
              "raster program accompanies the software shader");
        version = st.vb[0].version;
        return fb::FbDev::RasterResult::kSubmitted;
    };
    check(c.shader(1) && c.shader(2, 1) && c.submit({1, 2}, GpuCmdOp::kPipeBindShaders), "geometry shaders");
    check(h && c.submit({0, h, 0, 16, 0}, GpuCmdOp::kPipeSetVertexBuffer) &&
          c.submit({1, 0, 0, static_cast<uint32_t>(abi::PipeFmt::kR32G32B32A32Float), 0}, GpuCmdOp::kPipeSetVertexAttribs),
          "bind geometry once");
    const std::vector<uint32_t> draw{static_cast<uint32_t>(abi::PipePrim::kTriangles), 0, 3, 1, 0};
    check(c.submit(draw, GpuCmdOp::kPipeDraw) && version, "initial geometry");
    const auto first = version;
    check(c.submit(draw, GpuCmdOp::kPipeDraw) && first == version, "reuse geometry");
    check(c.submit({h, 4, 4, 0x3f800000}, GpuCmdOp::kBufWrite), "partial geometry write");
    check(c.submit(draw, GpuCmdOp::kPipeDraw) && version && first != version, "refresh geometry without rebinding");

    check(compiled == 1 && !released, "draws reuse the raster program");
    check(c.shader(2, 1) && c.submit(draw, GpuCmdOp::kPipeDraw) && compiled == 2 && released == 1,
          "replacing a shader with a declined version clears the raster program");

    // Only successful prefixes advance the start of the original range.
    static unsigned calls;
    calls = 0;
    g_card.pipe_raster = [](fb::FbDev* dev, const gpu::pipe::State&, const gpu::pipe::Draw& part) {
        using Result = fb::FbDev::RasterResult;
        const unsigned first[] = {1, 1, 4, 4, 7}, count[] = {9, 3, 6, 3, 3};
        check(calls < 5 && part.first == first[calls] && part.count == count[calls] &&
              !dev->pipe_raster_prefix, "ordered raster retries");
        ++calls;
        if (part.count == 3) return calls == 4 ? Result::kEmpty : Result::kSubmitted;
        dev->pipe_raster_prefix = 3;
        return Result::kDeclined;
    };
    check(c.submit({draw[0], 1, 9, 1, 0}, GpuCmdOp::kPipeDraw) && calls == 5, "split triangle list");
    c.leave();
    g_card = card;
}

} // namespace

fb::FbDev* fb::probe_fb(abi::IoRing&) {
    fb::FbDev& d = g_card;
    d.name = "mock", d.pixels = g_vram.data(), d.hw_present = true;
    d.width = 320, d.height = 200, d.pitch = 1280, d.bpp = 32, d.fb_bytes = 1280 * 200, d.vram_bytes = kVram;
    d.hw_wait_idle = [](fb::FbDev*) { ++g_waits, finish_all(); };
    d.hw_vram_free = [](fb::FbDev*, uint64_t, uint64_t) { ++g_freed; };
    d.hw_rest = [](fb::FbDev*) { return g_done >= g_token; };
    d.hw_fence = fence, d.hw_fence_passed = fence_passed;
    d.pipe_draw = [](fb::FbDev*, gpu::pipe::State&, const gpu::pipe::Draw&) { return false; };
    d.pipe_shader_create = [](fb::FbDev*, const gpu::shader::Module&) -> gpu::pipe::Shader* {
        return g_shaders < kCodeSlots ? ++g_shaders, reinterpret_cast<gpu::pipe::Shader*>(new int) : nullptr;
    };
    d.pipe_shader_destroy = [](fb::FbDev*, gpu::pipe::Shader* s) { --g_shaders, ++g_destroyed, delete reinterpret_cast<int*>(s); };
    return &d;
}

int main() {
    std::thread(server_main, 0).detach();
    shaders();
    memory();
    without_fences();
    refusal();
    marked();
    geometry_write();
    printf("retire_test: %d checks, %d failed\n", g_checks, g_failed);
    fflush(stdout);
    _Exit(g_failed != 0);
}
