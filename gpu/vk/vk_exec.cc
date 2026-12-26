// libvk queue execution: recorded commands translated to the gpu::pipe command stream
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vk/vk_cmd.h"
#include "abi/endian.h"
#include "core/util/sw_fmt.h"

using abi::GpuCmdOp;
using namespace vki;

namespace vki {

namespace {

constexpr size_t kChunk = 60u * 1024u; // payload bytes per kBufWrite / kPipeShaderCreate

constexpr size_t cs_cap() { return kWindowBytes - sizeof(abi::DrmReq); }

} // namespace

bool cs_flush(VkDevice_T& d) {
    Vec<uint32_t>& w = d.cs.words;
    if (w.empty()) return true;
    Window win(d.file);
    const uint32_t bytes = static_cast<uint32_t>(w.size() * 4u);
    if (!win.slot || win.payload_bytes() < bytes) return ++d.cs.errors, w.clear(), false;
    uint8_t* dst = win.payload();
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    __builtin_memcpy(dst, w.data(), bytes);
#else
    for (size_t i = 0; i < w.size(); ++i) abi::wr_le32(dst + i * 4u, w[i]);
#endif
    w.clear();
    d.cs.idle = false, ++d.cs.sent;
    const int32_t r = win.submit_inline(bytes, d.cs.losses);
    if (r >= 0) return true;
    ++d.cs.errors;
    // kErrReset: lost work, or the server is gone. Other codes refuse this call only, unless the server does not answer.
    const uint32_t known = d.cs.losses;
    d.cs.lost |= r == abi::kErrReset || r == abi::kErrTimedOut || !losses_read(d) || d.cs.losses != known;
    return false;
}

bool losses_read(VkDevice_T& d) {
    Stream& s = d.cs;
    Window win(d.file);
    const uint8_t* res = win.payload();
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kResetStatus);
    r.cs_shm_id = win.id, r.cs_shm_off = sizeof(abi::DrmReq);
    abi::DrmResp resp{};
    if (!win.call(r, &resp)) return resp.status && resp.status != abi::kErrReset; // lost: no answer, a file of an earlier server
    s.losses = abi::rd_le32(res + 4) + abi::rd_le32(res + 8) + abi::rd_le32(res + 12);
    return !(abi::rd_le32(res + 16) & abi::kResetGpuDown);
}

void cs_words(VkDevice_T& d, const uint32_t* w, size_t n) {
    if ((d.cs.words.size() + n) * 4u > cs_cap()) cs_flush(d);
    d.cs.words.append(w, n);
}

void cs_data(VkDevice_T& d, GpuCmdOp op, const uint32_t* args, size_t nargs, const void* data, size_t bytes) {
    const size_t dw = (bytes + 3u) / 4u, total = 1u + nargs + dw;
    if ((d.cs.words.size() + total) * 4u > cs_cap()) cs_flush(d);
    Vec<uint32_t>& w = d.cs.words;
    const size_t pos = w.size();
    if (!w.resize(pos + total)) return;
    w[pos] = abi::gpu_cmd_hdr(op, static_cast<uint16_t>(total));
    for (size_t i = 0; i < nargs; ++i) w[pos + 1 + i] = args[i];
    w[pos + total - 1] = 0;
    if (bytes) __builtin_memcpy(&w[pos + 1 + nargs], data, bytes);
}

uint32_t gem_create(VkDevice_T& d, abi::DrmReq& r) {
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    abi::DrmResp resp{};
    return drm_call(r, &resp, d.file) ? resp.handle : 0u;
}

void gem_close(VkDevice_T& d, uint32_t h) {
    if (!h) return;
    cs_flush(d);
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
    r.handle = h;
    drm_call(r, nullptr, d.file);
}

namespace {

enum class Poll : uint8_t { kPending, kReady, kFailed };

// Result of an ended query whose commands were submitted
Poll query_poll(VkDevice_T& d, uint32_t query, uint64_t& value) {
    Window win(d.file);
    const uint8_t* res = win.payload();
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kPipeQuery);
    r.handle = query, r.cs_shm_id = win.id, r.cs_shm_off = sizeof(abi::DrmReq);
    if (!win.call(r, nullptr)) return ++d.cs.errors, Poll::kFailed;
    const uint32_t state = abi::rd_le32(res + 4);
    if (state == abi::kPipeQueryLost) return d.cs.lost = true, Poll::kFailed;
    if (!state) return Poll::kPending;
    value = abi::rd_le32(res + 8) | uint64_t{abi::rd_le32(res + 12)} << 32;
    return Poll::kReady;
}

// Polls: the kernel ends a server call after 5 s, which a legal draw may exceed
bool query_wait(VkDevice_T& d, uint32_t query, uint64_t& value) {
    cs_flush(d);
    Poll p = query_poll(d, query, value);
    if (p != Poll::kPending) return p == Poll::kReady;
    for (PollWait w; p == Poll::kPending; p = query_poll(d, query, value)) w.pause();
    return p == Poll::kReady;
}

void fence_cmd(VkDevice_T& d, uint32_t query) {
    const uint32_t w[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeQueryBegin, 4), query, static_cast<uint32_t>(abi::PipeQueryType::kFence), 0,
                           abi::gpu_cmd_hdr(GpuCmdOp::kPipeQueryEnd, 2), query};
    cs_words(d, w, 6);
}

void query_destroy(VkDevice_T& d, uint32_t query) {
    const uint32_t w[2] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeQueryDestroy, 2), query};
    cs_words(d, w, 2);
}

// Takes the bytes over in which gem differs from known, whole words where possible
void take_changes(const uint8_t* gem, uint8_t* known, uint8_t* host, size_t n) {
    constexpr uint64_t kOnes = 0x0101010101010101ull;
    size_t i = 0;
    for (uint64_t g, k; i + 8 <= n; i += 8) {
        __builtin_memcpy(&g, gem + i, 8), __builtin_memcpy(&k, known + i, 8);
        if (g == k) continue;
        const uint64_t x = g ^ k;
        __builtin_memcpy(known + i, &g, 8);
        if (!((x - kOnes) & ~x & kOnes << 7)) { // no equal byte
            __builtin_memcpy(host + i, &g, 8);
            continue;
        }
        for (size_t b = 0; b < 8; ++b) {
            uint8_t was;
            __builtin_memcpy(&was, reinterpret_cast<const uint8_t*>(&k) + b, 1);
            if (gem[i + b] != was) host[i + b] = gem[i + b];
        }
    }
    for (; i < n; ++i)
        if (gem[i] != known[i]) host[i] = known[i] = gem[i];
}

// Ranges in which the host's copy differs from what the GPU buffer holds
struct Changes {
    const uint8_t *host, *known;
    size_t size;
    static constexpr size_t kBlock = 64, kJoin = 4; // equal blocks that part two ranges

    bool differ(size_t at, size_t n) const {
        uint64_t x, y;
        for (; n >= 8; n -= 8, at += 8) {
            __builtin_memcpy(&x, host + at, 8), __builtin_memcpy(&y, known + at, 8);
            if (x != y) return true;
        }
        for (; n; --n, ++at)
            if (host[at] != known[at]) return true;
        return false;
    }
    size_t block(size_t at) const { return size - at < kBlock ? size - at : kBlock; }
    // The next range of at most max bytes from at on; exact: without any equal byte
    bool next(size_t& at, size_t& end, size_t max, bool exact) const {
        while (at < size && !differ(at, block(at))) at += block(at);
        if (at >= size) return false;
        if (exact) {
            while (at < size && host[at] == known[at]) ++at;
            for (end = at; end < size && end - at < max && host[end] != known[end];) ++end;
            return at < size;
        }
        end = at + block(at);
        for (size_t b = end, equal = 0; b < size && b - at + block(b) <= max && equal < kJoin; b += block(b))
            if (differ(b, block(b))) end = b + block(b), equal = 0;
            else ++equal;
        return true;
    }
};

// Bytes of a buffer the GPU does not write to, in parts: f(data, position, bytes)
template <class F> bool buf_parts(VkDevice_T& d, uint32_t gem, uint64_t off, uint64_t bytes, F f) {
    Window win(d.file);
    const uint8_t* shm = win.payload();
    const uint64_t cap = win.payload_bytes();
    if (!cap) return ++d.cs.errors, false;
    for (uint64_t pos = 0; pos < bytes;) {
        const auto n = static_cast<size_t>(bytes - pos < cap ? bytes - pos : cap);
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kBufRead);
        r.handle = gem, r.x = static_cast<uint32_t>(off + pos), r.width = static_cast<uint32_t>(n);
        r.cs_shm_id = win.id, r.cs_shm_off = sizeof(abi::DrmReq);
        if (!win.call(r, nullptr)) return ++d.cs.errors, false;
        f(shm, static_cast<size_t>(pos), n);
        pos += n;
    }
    return true;
}

bool buf_read(VkDevice_T& d, uint32_t gem, uint64_t off, uint8_t* dst, uint64_t bytes) {
    return gpu_idle(d) && buf_parts(d, gem, off, bytes, [&](const uint8_t* p, size_t pos, size_t n) { __builtin_memcpy(dst + pos, p, n); });
}

// Everything the GPU wrote to host-visible memory so far
bool read_back(VkDevice_T& d) {
    if (d.gpu_written.empty()) return true;
    if (!gpu_idle(d)) return false;
    for (Memory* m : d.gpu_written) {
        uint8_t *known = m->known + m->gpu_lo, *host = m->host + m->gpu_lo;
        (void)buf_parts(d, m->gem, m->gpu_lo, m->gpu_hi - m->gpu_lo,
                        [&](const uint8_t* p, size_t pos, size_t n) { take_changes(p, known + pos, host + pos, n); });
        m->gpu_lo = ~uint64_t{0}, m->gpu_hi = 0;
    }
    d.gpu_written.clear();
    for (Batch& b : d.batches) b.read_back = false;
    return true;
}

} // namespace

void PollWait::pause() {
    constexpr uint32_t kYieldUs = 20000, kClockPolls = 16;
    const bool sleep = elapsed_us() >= kYieldUs;
    if (sleep) host_sleep_ms(1);
    else if (++polls % kClockPolls) return;
    const uint64_t t = host_now_us();
    now = t ? t : now + 1000u;
}

bool gpu_idle(VkDevice_T& d) {
    if (d.cs.idle && d.cs.words.empty()) return true;
    fence_cmd(d, kIdleQuery);
    uint64_t v;
    return d.cs.idle = query_wait(d, kIdleQuery, v);
}

// Memory of the host-visible type: pages shared with the GPU, or a copy where gpu-srv has none
bool mem_host(VkDevice_T& d, Memory& m) {
    const auto n = static_cast<size_t>(m.size);
    if (d.phys->inst->conn.caps & abi::kDrmCapShmBuffer) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = abi::kGemFlagBuffer | abi::kGemFlagShm;
        r.width = static_cast<uint32_t>(m.size);
        abi::DrmResp a{};
        if (!drm_call(r, &a, d.file)) return false;
        m.gem = a.handle, m.shm_id = a.shm_id;
        return m.shm_id && (m.host = buf_map(m.shm_id, n));
    }
    m.host = static_cast<uint8_t*>(usr::malloc(n)), m.known = static_cast<uint8_t*>(usr::malloc(n));
    if (!m.host || !m.known) return false;
    __builtin_memset(m.host, 0, n), __builtin_memset(m.known, 0, n);
    return true;
}

// Uploads the bytes the host changed. Equal ones between them join the same command, unless the GPU may be writing
// them; with many such changes it is waited for instead.
bool mem_gem(VkDevice_T& d, Memory& m) {
    constexpr size_t kSplit = 64;
    if (!m.gem) {
        abi::DrmReq r{};
        r.flags = abi::kGemFlagBuffer;
        r.width = static_cast<uint32_t>(m.size);
        m.gem = gem_create(d, r); // zeroed, as known is
        if (!m.gem) return false;
        if (m.known && m.dirty_hi == 0 && !m.mapped) m.mark_dirty(0, m.size);
    }
    if (!m.known || (!m.host_dirty && !m.mapped) || m.upload_epoch == d.epoch) return true;
    uint64_t lo = m.dirty_lo, hi = m.dirty_hi;
    if (m.mapped) {
        if (m.map_lo < lo) lo = m.map_lo;
        if (m.map_hi > hi) hi = m.map_hi;
    }
    if (hi > m.size) hi = m.size;
    m.host_dirty = false, m.dirty_lo = ~uint64_t{0}, m.dirty_hi = 0, m.upload_epoch = d.epoch;
    if (lo >= hi) return true;
    const Changes c{m.host, m.known, static_cast<size_t>(hi)};
    size_t parts = 0;
    for (size_t at = static_cast<size_t>(lo), end; c.next(at, end, kChunk, m.gpu_hi != 0); at = end) {
        if (m.gpu_hi && ++parts > kSplit && !read_back(d)) return false;
        __builtin_memcpy(m.known + at, m.host + at, end - at);
        const uint32_t a[3] = {m.gem, static_cast<uint32_t>(at), static_cast<uint32_t>(end - at)};
        cs_data(d, GpuCmdOp::kBufWrite, a, 3, m.known + at, end - at);
    }
    return true;
}

void mem_release(VkDevice_T& d, Memory& m) {
    for (size_t i = 0; i < d.gpu_written.size(); ++i)
        if (d.gpu_written[i] == &m) d.gpu_written[i] = d.gpu_written.back(), d.gpu_written.pop();
    gem_close(d, m.gem);
    if (m.shm_id) {
        if (m.host) buf_unmap(m.shm_id);
        return;
    }
    usr::free(m.host), usr::free(m.known);
}

void mem_written(VkDevice_T& d, Memory& m, uint64_t off, uint64_t bytes) {
    if (!m.known || !bytes) return;
    if (m.gpu_hi == 0) d.gpu_written.push(&m);
    if (off < m.gpu_lo) m.gpu_lo = off;
    if (off + bytes > m.gpu_hi) m.gpu_hi = off + bytes < m.size ? off + bytes : m.size;
}

uint32_t upload_shader(VkDevice_T& d, const gpu::shader::Module& mod) {
    Vec<uint8_t> wire;
    if (!gpu::shader::serialize(mod, wire) || wire.empty()) return 0;
    return upload_wire(d, wire.data(), wire.size());
}

uint32_t upload_wire(VkDevice_T& d, const uint8_t* wire, size_t bytes) {
    static uint32_t next_id = 1; // shader ids are per process (one gpu-srv client)
    if (!bytes || bytes > 0xffffffffu) return 0;
    const uint32_t id = __atomic_fetch_add(&next_id, 1u, __ATOMIC_RELAXED);
    if (bytes <= kChunk) {
        const uint32_t a[2] = {id, static_cast<uint32_t>(bytes)};
        cs_data(d, GpuCmdOp::kPipeShaderCreate, a, 2, wire, bytes);
        return id;
    }
    abi::DrmReq r{};
    r.flags = abi::kGemFlagBuffer;
    r.width = static_cast<uint32_t>(bytes);
    const uint32_t bo = gem_create(d, r);
    if (!bo) return 0;
    for (size_t off = 0; off < bytes; off += kChunk) {
        const size_t n = bytes - off < kChunk ? bytes - off : kChunk;
        const uint32_t a[3] = {bo, static_cast<uint32_t>(off), static_cast<uint32_t>(n)};
        cs_data(d, GpuCmdOp::kBufWrite, a, 3, wire + off, n);
    }
    const uint32_t w[5] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeShaderCreateBo, 5), id, bo, 0, static_cast<uint32_t>(bytes)};
    cs_words(d, w, 5);
    gem_close(d, bo);
    return id;
}

void shader_destroy(VkDevice_T& d, uint32_t id) {
    if (!id) return;
    const uint32_t w[2] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeShaderDestroy, 2), id};
    cs_words(d, w, 2);
}

uint32_t query_id() {
    static uint32_t next = kIdleQuery + 1; // per process, as it is one client of gpu-srv
    return __atomic_fetch_add(&next, 1u, __ATOMIC_RELAXED);
}

void query_fetch(VkDevice_T& d, QueryPool& q, uint32_t index, bool wait) {
    if (q.avail[index] != kEnded) return;
    if (!wait) cs_flush(d);
    for (uint32_t j = 0; j < q.nvals; ++j) {
        const uint32_t i = index * q.nvals + j;
        uint64_t value = 0;
        if (wait) (void)query_wait(d, q.ids[i], value);
        else if (query_poll(d, q.ids[i], value) == Poll::kPending) return;
        q.value[i] = value;
    }
    q.avail[index] = kAvailable;
}

uint32_t query_bytes(const QueryPool& q, uint32_t k, VkQueryResultFlags flags, uint8_t* dst) {
    const bool b64 = flags & VK_QUERY_RESULT_64_BIT, av = q.avail[k] == kAvailable;
    const uint32_t n = q.nvals + ((flags & VK_QUERY_RESULT_WITH_AVAILABILITY_BIT) ? 1u : 0u);
    for (uint32_t i = 0; i < n; ++i) {
        const uint64_t v = i < q.nvals ? (av ? q.value[k * q.nvals + i] : 0u) : av ? 1u : 0u;
        if (b64) __builtin_memcpy(dst + 8 * i, &v, 8);
        else {
            const uint32_t x = static_cast<uint32_t>(v);
            __builtin_memcpy(dst + 4 * i, &x, 4);
        }
    }
    return n * (b64 ? 8u : 4u);
}

void query_pool_release(VkDevice_T& d, QueryPool& q) {
    for (uint32_t id : q.ids)
        if (id) query_destroy(d, id);
    cs_flush(d);
}

void batch_end(VkDevice_T& d, Fence* fence) {
    constexpr size_t kPoll = 16, kMost = 256; // batches of a program that never waits
    for (uint32_t h : d.tex_temp) gem_close(d, h);
    d.tex_temp.clear();
    if (d.batches.size() >= kPoll) batches_poll(d, false);
    uint64_t v;
    if (d.batches.size() >= kMost && query_wait(d, d.batches[0].query, v)) batches_poll(d, true);
    uint32_t query = 0;
    if (!d.batch_queries.empty()) query = d.batch_queries.back(), d.batch_queries.pop();
    else query = query_id();
    fence_cmd(d, query);
    cs_flush(d);
    if (!d.batches.push({d.epoch, d.cs.sent, query, fence, false, !d.gpu_written.empty()})) {
        (void)gpu_idle(d), batches_poll(d, true); // no memory to track it: complete it now
        (void)read_back(d);
        d.completed = d.epoch;
        if (fence) fence->signaled = true;
        query_destroy(d, query);
    }
    ++d.epoch;
}

void batches_poll(VkDevice_T& d, bool wait) {
    Vec<Batch>& b = d.batches;
    size_t passed = 0;
    for (uint64_t v; passed < b.size(); ++passed) {
        if (b[passed].passed) continue;
        if (d.cs.lost) break;
        const Poll p = query_poll(d, b[passed].query, v);
        if (p == Poll::kPending) break;
        if (p == Poll::kFailed && !gpu_idle(d)) break; // a refused command kept the fence from the server
        b[passed].passed = true;
    }
    if (!passed) return;
    const bool all = passed == b.size();
    if (all && b.back().sent == d.cs.sent && d.cs.words.empty()) d.cs.idle = true;
    size_t n = 0;
    for (; n < passed; ++n) {
        if (b[n].read_back && ((!all && !wait) || !read_back(d))) break;
        if (b[n].fence) b[n].fence->signaled = true;
        d.completed = b[n].seq;
        if (!d.batch_queries.push(b[n].query)) query_destroy(d, b[n].query);
    }
    for (size_t i = n; n && i < b.size(); ++i) b[i - n] = b[i];
    while (n--) b.pop();
}

void fence_abandon(VkDevice_T& d, Fence* f) {
    f->signaled = true; // nobody waits for work that does not run
    for (Batch& b : d.batches)
        if (b.fence == f) b.fence = nullptr;
    for (size_t i = d.queue.head; i < d.queue.pending.size(); ++i)
        if (d.queue.pending[i]->fence == f) d.queue.pending[i]->fence = nullptr;
}

void batches_release(VkDevice_T& d) {
    for (const Batch& b : d.batches) query_destroy(d, b.query);
    for (uint32_t q : d.batch_queries) query_destroy(d, q);
    d.batches.reset(), d.batch_queries.reset();
}

} // namespace vki

namespace {

abi::PipeTexTarget view_target(VkImageViewType t, uint32_t samples) {
    using abi::PipeTexTarget;
    if (samples > 1) return t == VK_IMAGE_VIEW_TYPE_2D_ARRAY ? PipeTexTarget::k2DMSArray : PipeTexTarget::k2DMS;
    switch (t) {
    case VK_IMAGE_VIEW_TYPE_1D: return PipeTexTarget::k1D;
    case VK_IMAGE_VIEW_TYPE_3D: return PipeTexTarget::k3D;
    case VK_IMAGE_VIEW_TYPE_CUBE: return PipeTexTarget::kCube;
    case VK_IMAGE_VIEW_TYPE_1D_ARRAY: return PipeTexTarget::k1DArray;
    case VK_IMAGE_VIEW_TYPE_2D_ARRAY: return PipeTexTarget::k2DArray;
    case VK_IMAGE_VIEW_TYPE_CUBE_ARRAY: return PipeTexTarget::kCubeArray;
    default: return PipeTexTarget::k2D;
    }
}

uint32_t mip(uint32_t v, uint32_t l) { return v >> l ? v >> l : 1u; }

// Integer format that copies the texels of a colour format of this size unchanged
abi::PipeFmt raw_fmt(uint32_t bytes) {
    switch (bytes) {
    case 1: return abi::PipeFmt::kR8Uint;
    case 2: return abi::PipeFmt::kR16Uint;
    case 4: return abi::PipeFmt::kR32Uint;
    case 8: return abi::PipeFmt::kR32G32Uint;
    case 16: return abi::PipeFmt::kR32G32B32A32Uint;
    default: return abi::PipeFmt::kNone;
    }
}

uint32_t blit_mask(VkImageAspectFlags a) {
    if (a & VK_IMAGE_ASPECT_COLOR_BIT) return abi::kPipeBlitColor;
    return ((a & VK_IMAGE_ASPECT_DEPTH_BIT) ? abi::kPipeBlitDepth : 0u) |
           ((a & VK_IMAGE_ASPECT_STENCIL_BIT) ? abi::kPipeBlitStencil : 0u);
}

// Bytes per texel (or block) of the aspect a buffer copy transfers.
uint32_t aspect_bytes(const FormatInfo& fi, VkImageAspectFlags a) {
    if (a == VK_IMAGE_ASPECT_STENCIL_BIT) return 1;
    return fi.bytes;
}

uint32_t aspect_flags(const FormatInfo& fi, VkImageAspectFlags a) {
    if ((fi.aspects & kAspStencil) || fi.pipe == abi::PipeFmt::kZ24UnormS8Uint) {
        if (a == VK_IMAGE_ASPECT_DEPTH_BIT) return abi::kPipeCopyDepth;
        if (a == VK_IMAGE_ASPECT_STENCIL_BIT) return abi::kPipeCopyStencil;
    }
    return 0;
}

struct SetBind {
    DescriptorSet* set = nullptr;
    uint32_t dyn = 0, ndyn = 0; // range in Exec::dyn
};

// View format for the pipe, kNone where the view has the image's own; swapchain surfaces are B8G8R8A8 unorm
uint32_t view_fmt(const ImageView& v) {
    return (v.format == v.image->format && !v.image->swapchain) || !(v.range.aspectMask & VK_IMAGE_ASPECT_COLOR_BIT)
               ? 0u : static_cast<uint32_t>(format_info(v.format).pipe);
}

struct Exec {
    VkDevice_T& d;
    explicit Exec(VkDevice_T& dev) : d(dev) {}

    RenderPass* rp = nullptr;
    Framebuffer* fb = nullptr;
    VkRect2D area{};
    uint32_t subpass = 0;
    Vec<VkClearValue> clears;

    Pipeline* pipe = nullptr;
    bool empty_targets = false; // the subpass has no attachments: the pipeline's samples are sent with the targets
    bool pipe_dirty = true, vp_dirty = true, sc_dirty = true, rs_dirty = true, ds_dirty = true, bc_dirty = true;
    bool vb_dirty = true, ib_dirty = true, push_dirty = true, desc_dirty = true;
    VkViewport vp[abi::kPipeMaxViewports]{};
    VkRect2D sc[abi::kPipeMaxViewports]{};
    float line_width = 1.0f, bias[3] = {}, blend_const[4] = {}, zbounds[2] = {0.0f, 1.0f};
    uint32_t stencil[3][2] = {{0xff, 0xff}, {0xff, 0xff}, {0, 0}};
    CVb vb[16]{};
    CBindIndex ib{};
    Vec<SetBind> sets, csets; // graphics and compute bind points
    Vec<uint32_t> dyn;
    Pipeline* cpipe = nullptr;
    bool cpipe_dirty = true, cdesc_dirty = true, cpush_dirty = true;
    bool waiting = false; // for an event the host sets
    struct Push {
        uint8_t data[gpu::shader::kDrawConstVec4 * 16];
        uint32_t draw[4]; // by DrawConst
    } push{};

    template <size_t N> void emit(const uint32_t (&a)[N]) { cs_words(d, a, N); }

    // --- render targets and clears ---
    // n layers of each view from layer_add on
    // empty: samples of draws without attachments (0 = 1)
    void targets(uint32_t ncolor, const ImageView* const* color, const ImageView* zs, uint32_t layer_add = 0, uint32_t n = 1,
                 uint32_t empty = 0) {
        Vec<uint32_t> t;
        t.push(abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetTargets, static_cast<uint16_t>(5 + 4 * ncolor + (empty ? 1 : 0))));
        t.push(ncolor);
        t.push(zs ? zs->image->gem : abi::kPipeNone);
        t.push(zs ? zs->range.baseMipLevel : 0);
        t.push(zs ? abi::pipe_layers(zs->range.baseArrayLayer + layer_add, n) : 0);
        for (uint32_t i = 0; i < ncolor; ++i) {
            t.push(color[i]->image->gem);
            t.push(color[i]->range.baseMipLevel);
            t.push(abi::pipe_layers(color[i]->range.baseArrayLayer + layer_add, n));
        }
        for (uint32_t i = 0; i < ncolor; ++i) t.push(view_fmt(*color[i]));
        if (empty) t.push(empty);
        cs_words(d, t.data(), t.size());
    }

    // view: format the colour image is accessed in, kNone for its own
    void raw_targets(uint32_t color_gem, uint32_t zs_gem, uint32_t level, uint32_t layer, abi::PipeFmt view = abi::PipeFmt::kNone) {
        if (color_gem) {
            const uint32_t t[9] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetTargets, 9), 1, abi::kPipeNone, 0, 0, color_gem, level, layer,
                                   static_cast<uint32_t>(view)};
            emit(t);
        } else {
            const uint32_t t[5] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetTargets, 5), 0, zs_gem, level, layer};
            emit(t);
        }
    }

    void scissor_rect(int32_t x, int32_t y, uint32_t wd, uint32_t ht) {
        const uint32_t s[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetScissor, 6), 1, static_cast<uint32_t>(x < 0 ? 0 : x),
                               static_cast<uint32_t>(y < 0 ? 0 : y), wd, ht};
        emit(s);
        sc_dirty = true;
    }

    void clear(uint32_t mask, const VkClearValue& v) {
        const uint32_t c[8] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeClear, 8), mask | abi::kPipeClearNoMasks,
                               v.color.uint32[0], v.color.uint32[1], v.color.uint32[2],
                               v.color.uint32[3], f32_bits(v.depthStencil.depth), v.depthStencil.stencil & 0xffu};
        emit(c);
    }

    // color: clear value in .color; depth/stencil: mask selects the aspects
    void clear_ds_values(uint32_t mask, const VkClearValue& v) {
        VkClearValue x{};
        x.depthStencil = v.depthStencil;
        clear(mask, x);
    }

    const ImageView* att(uint32_t a) const { return a == VK_ATTACHMENT_UNUSED || a >= fb->att.size() ? nullptr : fb->att[a]; }

    void subpass_targets() {
        const Subpass& sp = rp->subpasses[subpass];
        Vec<const ImageView*> col;
        for (uint32_t i = 0; i < sp.ncolor; ++i) {
            const ImageView* v = att(rp->refs[sp.color + i]);
            if (!v) break; // targets are dense: an unused location ends the list
            col.push(v);
        }
        const ImageView* zs = att(sp.ds);
        empty_targets = col.size() == 0 && !zs;
        targets(static_cast<uint32_t>(col.size()), col.data(), zs, 0, layer_step(), empty_targets && pipe ? pipe->samples : 0);
    }

    // Framebuffer layers one kPipeSetTargets reaches: all with geometry shaders, which select them
    uint32_t layer_step() const { return (d.phys->inst->conn.pipe.features & abi::kPipeFeatGeometry) ? fb->layers : 1; }

    void begin_subpass() {
        const Subpass& sp = rp->subpasses[subpass];
        bool cleared = false;
        auto clear_att = [&](uint32_t a) {
            if (a == VK_ATTACHMENT_UNUSED || rp->first_use[a] != subpass || a >= clears.size()) return;
            const VkAttachmentDescription& ad = rp->att[a];
            const ImageView* v = att(a);
            if (!v) return;
            const FormatInfo& fi = format_info(ad.format);
            uint32_t mask = 0;
            if (fi.aspects & kAspColor) {
                if (ad.loadOp == VK_ATTACHMENT_LOAD_OP_CLEAR) mask = abi::kPipeClearColor;
            } else {
                if ((fi.aspects & kAspDepth) && ad.loadOp == VK_ATTACHMENT_LOAD_OP_CLEAR) mask |= abi::kPipeClearDepth;
                if ((fi.aspects & kAspStencil) && ad.stencilLoadOp == VK_ATTACHMENT_LOAD_OP_CLEAR) mask |= abi::kPipeClearStencil;
            }
            if (!mask) return;
            for (uint32_t l = 0, n = layer_step(); l < fb->layers; l += n) {
                if (mask & abi::kPipeClearColor) targets(1, &v, nullptr, l, n);
                else targets(0, nullptr, v, l, n);
                scissor_rect(area.offset.x, area.offset.y, area.extent.width, area.extent.height);
                if (mask & abi::kPipeClearColor) clear(mask, clears[a]);
                else clear_ds_values(mask, clears[a]);
            }
            cleared = true;
        };
        for (uint32_t i = 0; i < sp.ncolor; ++i) clear_att(rp->refs[sp.color + i]);
        clear_att(sp.ds);
        for (uint32_t i = 0; i < sp.ninput; ++i) clear_att(rp->refs[sp.input + i]);
        (void)cleared;
        subpass_targets();
        vp_dirty = sc_dirty = true;
    }

    void end_subpass() {
        const Subpass& sp = rp->subpasses[subpass];
        if (sp.resolve == ~0u) return;
        for (uint32_t i = 0; i < sp.ncolor; ++i) {
            const ImageView* s = att(rp->refs[sp.color + i]);
            const ImageView* t = att(rp->refs[sp.resolve + i]);
            if (!s || !t) continue;
            for (uint32_t l = 0; l < fb->layers; ++l) blit_views(s, t, l);
        }
    }

    void blit_views(const ImageView* s, const ImageView* t, uint32_t layer) {
        const uint32_t x1 = area.offset.x + area.extent.width, y1 = area.offset.y + area.extent.height;
        const uint32_t b[23] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeBlitRegion, 23), t->image->gem, t->range.baseMipLevel,
                                t->range.baseArrayLayer + layer, s->image->gem, s->range.baseMipLevel,
                                s->range.baseArrayLayer + layer, static_cast<uint32_t>(area.offset.x), static_cast<uint32_t>(area.offset.y), x1, y1,
                                static_cast<uint32_t>(area.offset.x), static_cast<uint32_t>(area.offset.y), x1, y1,
                                static_cast<uint32_t>(area.offset.x), static_cast<uint32_t>(area.offset.y),
                                area.extent.width, area.extent.height, abi::kPipeBlitColor,
                                static_cast<uint32_t>(abi::PipeFilter::kNearest), view_fmt(*t), view_fmt(*s)};
        emit(b);
    }

    void clear_attachments(const CClearAtt& c) {
        const auto* a = static_cast<const VkClearAttachment*>(trailing(&c, sizeof(c)));
        const auto* r = reinterpret_cast<const VkClearRect*>(reinterpret_cast<const uint8_t*>(a) +
                                                             ((sizeof(*a) * c.na + 7u) & ~size_t{7}));
        if (!rp) return;
        const Subpass& sp = rp->subpasses[subpass];
        for (uint32_t i = 0; i < c.na; ++i) {
            const ImageView* v = nullptr;
            uint32_t mask = 0;
            if (a[i].aspectMask & VK_IMAGE_ASPECT_COLOR_BIT) {
                if (a[i].colorAttachment >= sp.ncolor) continue;
                v = att(rp->refs[sp.color + a[i].colorAttachment]);
                mask = abi::kPipeClearColor;
            } else {
                v = att(sp.ds);
                if (a[i].aspectMask & VK_IMAGE_ASPECT_DEPTH_BIT) mask |= abi::kPipeClearDepth;
                if (a[i].aspectMask & VK_IMAGE_ASPECT_STENCIL_BIT) mask |= abi::kPipeClearStencil;
            }
            if (!v) continue;
            for (uint32_t k = 0; k < c.nr; ++k)
                for (uint32_t l = 0; l < r[k].layerCount; ++l) {
                    if (mask & abi::kPipeClearColor) targets(1, &v, nullptr, r[k].baseArrayLayer + l);
                    else targets(0, nullptr, v, r[k].baseArrayLayer + l);
                    scissor_rect(r[k].rect.offset.x, r[k].rect.offset.y, r[k].rect.extent.width, r[k].rect.extent.height);
                    if (mask & abi::kPipeClearColor) clear(mask, a[i].clearValue);
                    else clear_ds_values(mask, a[i].clearValue);
                }
        }
        subpass_targets();
        vp_dirty = sc_dirty = true;
    }

    // A one-level 2D texture valid for this submission.
    uint32_t temp_texture(abi::PipeFmt f, uint32_t w, uint32_t h) {
        abi::DrmReq r{};
        r.flags = abi::kGemFlagTexture;
        r.width = w, r.height = h, r.levels = 1, r.depth = 1;
        r.fmt = static_cast<uint32_t>(f), r.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
        cs_flush(d);
        const uint32_t tex = gem_create(d, r);
        if (!tex || !d.tex_temp.push(tex)) return tex ? (gem_close(d, tex), 0u) : 0u;
        return tex;
    }

    // Linear colour images live in buffer memory: each slice is cleared as a texture and copied into its rows.
    void clear_linear(Image& img, const VkClearValue& v, abi::PipeFmt view, const VkImageSubresourceRange* r, uint32_t n) {
        const FormatInfo& fi = format_info(img.format);
        if (!img.mem || !mem_gem(d, *img.mem) || fi.block != 1 || !(fi.aspects & kAspColor)) return;
        const bool is3d = img.type == VK_IMAGE_TYPE_3D;
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t nl = r[i].levelCount == VK_REMAINING_MIP_LEVELS ? img.levels - r[i].baseMipLevel : r[i].levelCount;
            for (uint32_t lv = r[i].baseMipLevel; lv < r[i].baseMipLevel + nl; ++lv) {
                const uint32_t w = mip(img.extent.width, lv), h = mip(img.extent.height, lv);
                const uint32_t first = is3d ? 0 : r[i].baseArrayLayer;
                const uint32_t cnt = is3d ? mip(img.extent.depth, lv)
                                          : r[i].layerCount == VK_REMAINING_ARRAY_LAYERS ? img.layers - first : r[i].layerCount;
                const uint32_t tex = temp_texture(fi.pipe, w, h);
                if (!tex) return;
                raw_targets(tex, 0, 0, 0, view);
                scissor_rect(0, 0, w, h);
                clear(abi::kPipeClearColor, v);
                VkDeviceSize rp, lp;
                for (uint32_t l = first; l < first + cnt; ++l) {
                    uint64_t off = img.offset + linear_level_offset(img, lv, is3d ? 0 : l, rp, lp);
                    if (is3d) off += rp * h * l;
                    const uint32_t w14[14] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeCopyTexBuffer, 14), abi::kPipeCopyToBuffer, tex, 0, 0, 0, 0,
                                              w, h, 1, img.mem->gem, static_cast<uint32_t>(off), static_cast<uint32_t>(rp),
                                              static_cast<uint32_t>(rp * h)};
                    emit(w14);
                }
            }
        }
        mem_written(d, *img.mem, img.offset, image_size(img));
    }

    void clear_image(const CClearImage& c, bool color) {
        const auto* r = static_cast<const VkImageSubresourceRange*>(trailing(&c, sizeof(c)));
        Image& img = *c.img;
        // Formats without render support clear as packed integer texels
        VkClearValue value = c.value;
        abi::PipeFmt view = abi::PipeFmt::kNone;
        if (color && format_info(img.format).pipe == abi::PipeFmt::kR9G9B9E5Float)
            view = abi::PipeFmt::kR32Uint, value.color.uint32[0] = gpu::sw::pack_rgb9e5(c.value.color.float32);
        if (!img.gem) {
            if (color && img.tiling == VK_IMAGE_TILING_LINEAR) clear_linear(img, value, view, r, c.n);
            return;
        }
        for (uint32_t i = 0; i < c.n; ++i) {
            const uint32_t nl = r[i].levelCount == VK_REMAINING_MIP_LEVELS ? img.levels - r[i].baseMipLevel : r[i].levelCount;
            for (uint32_t lv = r[i].baseMipLevel; lv < r[i].baseMipLevel + nl; ++lv) {
                const uint32_t depth = img.type == VK_IMAGE_TYPE_3D ? mip(img.extent.depth, lv) : 0;
                const uint32_t first = depth ? 0 : r[i].baseArrayLayer;
                const uint32_t n = depth ? depth
                                         : r[i].layerCount == VK_REMAINING_ARRAY_LAYERS ? img.layers - first : r[i].layerCount;
                uint32_t mask = abi::kPipeClearColor;
                if (!color) {
                    mask = 0;
                    if (r[i].aspectMask & VK_IMAGE_ASPECT_DEPTH_BIT) mask |= abi::kPipeClearDepth;
                    if (r[i].aspectMask & VK_IMAGE_ASPECT_STENCIL_BIT) mask |= abi::kPipeClearStencil;
                }
                for (uint32_t l = first; l < first + n; ++l) {
                    raw_targets(color ? img.gem : 0, img.gem, lv, l, view);
                    scissor_rect(0, 0, mip(img.extent.width, lv), mip(img.extent.height, lv));
                    if (color) clear(mask, value);
                    else clear_ds_values(mask, c.value);
                }
            }
        }
    }

    // --- pipeline state ---
    bool is_dyn(VkDynamicState s) const { return pipe->dynamic & (1u << s); }

    void emit_pipeline() {
        Pipeline& p = *pipe;
        const uint32_t sh[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeBindShaders, p.tes.id ? 6 : 4), p.vs.id, p.fs.id, p.gs.id, p.tcs.id, p.tes.id};
        cs_words(d, sh, p.tes.id ? 6 : 4);
        if (p.tes.id) { // the levels are for draws without control shader
            const float one = 1.0f;
            const uint32_t l = f32_bits(one), tw[8] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetTessellation, 8), p.patch_vertices, l, l, l, l, l, l};
            emit(tw);
        }
        Vec<uint32_t> a;
        a.push(0u), a.push(0u);
        for (const VkVertexInputAttributeDescription& at : p.attribs) {
            const FormatInfo& fi = format_info(at.format);
            a.push(at.location), a.push(at.binding), a.push(static_cast<uint32_t>(fi.pipe)), a.push(at.offset);
            if (fi.bytes <= 16) continue; // three or four doubles: the others at the next location
            const abi::PipeFmt rest = fi.bytes == 24 ? abi::PipeFmt::kR32G32Uint : fi.pipe;
            a.push(at.location + 1), a.push(at.binding), a.push(static_cast<uint32_t>(rest)), a.push(at.offset + 16);
        }
        if (a.failed()) return;
        a[0] = abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetVertexAttribs, static_cast<uint16_t>(a.size()));
        a[1] = static_cast<uint32_t>(a.size() / 4);
        cs_words(d, a.data(), a.size());
        for (size_t i = 0; i < p.blend.size(); ++i) {
            const VkPipelineColorBlendAttachmentState& b = p.blend[i];
            const uint32_t bw[10] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetBlend, 10), static_cast<uint32_t>(i), b.blendEnable ? 1u : 0u,
                                     static_cast<uint32_t>(b.srcColorBlendFactor), static_cast<uint32_t>(b.dstColorBlendFactor),
                                     static_cast<uint32_t>(b.colorBlendOp), static_cast<uint32_t>(b.srcAlphaBlendFactor),
                                     static_cast<uint32_t>(b.dstAlphaBlendFactor), static_cast<uint32_t>(b.alphaBlendOp),
                                     b.colorWriteMask & 0xfu};
            emit(bw);
        }
        const uint32_t lo[3] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetLogicOp, 3), p.cb.logicOpEnable ? 1u : 0u,
                                p.cb.logicOpEnable ? static_cast<uint32_t>(p.cb.logicOp) : static_cast<uint32_t>(abi::PipeLogicOp::kCopy)};
        emit(lo);
        const uint32_t sm[4] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetSamples, 4), p.sample_mask, p.sample_flags,
                                __builtin_bit_cast(uint32_t, p.min_shading)};
        emit(sm);
        if (empty_targets && rp) targets(0, nullptr, nullptr, 0, layer_step(), p.samples); // rasterizationSamples rule
        for (uint32_t i = 0; i < p.viewports; ++i) {
            if (!is_dyn(VK_DYNAMIC_STATE_VIEWPORT)) vp[i] = p.viewport[i];
            if (!is_dyn(VK_DYNAMIC_STATE_SCISSOR)) sc[i] = p.scissor[i];
        }
        if (!is_dyn(VK_DYNAMIC_STATE_LINE_WIDTH)) line_width = p.rs.lineWidth;
        if (!is_dyn(VK_DYNAMIC_STATE_DEPTH_BIAS))
            bias[0] = p.rs.depthBiasConstantFactor, bias[1] = p.rs.depthBiasClamp, bias[2] = p.rs.depthBiasSlopeFactor;
        if (!is_dyn(VK_DYNAMIC_STATE_BLEND_CONSTANTS))
            for (int i = 0; i < 4; ++i) blend_const[i] = p.cb.blendConstants[i];
        if (!is_dyn(VK_DYNAMIC_STATE_STENCIL_COMPARE_MASK)) stencil[0][0] = p.ds.front.compareMask, stencil[0][1] = p.ds.back.compareMask;
        if (!is_dyn(VK_DYNAMIC_STATE_STENCIL_WRITE_MASK)) stencil[1][0] = p.ds.front.writeMask, stencil[1][1] = p.ds.back.writeMask;
        if (!is_dyn(VK_DYNAMIC_STATE_STENCIL_REFERENCE)) stencil[2][0] = p.ds.front.reference, stencil[2][1] = p.ds.back.reference;
        if (!is_dyn(VK_DYNAMIC_STATE_DEPTH_BOUNDS)) zbounds[0] = p.ds.minDepthBounds, zbounds[1] = p.ds.maxDepthBounds;
        vp_dirty = sc_dirty = rs_dirty = ds_dirty = bc_dirty = vb_dirty = ib_dirty = push_dirty = desc_dirty = true;
        pipe_dirty = false;
    }

    void emit_raster() {
        const VkPipelineRasterizationStateCreateInfo& r = pipe->rs;
        uint32_t f = abi::kPipeRsClipHalfZ | abi::kPipeRsFlatFirst | abi::kPipeRsPointSprite;
        if (r.frontFace == VK_FRONT_FACE_COUNTER_CLOCKWISE) f |= abi::kPipeRsFrontCcw;
        if (r.depthClampEnable) f |= abi::kPipeRsDepthClamp;
        if (pipe->samples > 1) f |= abi::kPipeRsMultisample;
        if (r.depthBiasEnable) f |= abi::kPipeRsOffsetFill | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint;
        if (pipe->discard) f |= abi::kPipeRsDiscard; // pre-rasterization stages still run
        const StageProgram& last = pipe->gs.id ? pipe->gs : pipe->tes.id ? pipe->tes : pipe->vs;
        if (last.point_size) f |= abi::kPipeRsProgPointSize;
        const uint32_t pm = r.polygonMode == VK_POLYGON_MODE_LINE ? 1u : r.polygonMode == VK_POLYGON_MODE_POINT ? 2u : 0u;
        const uint32_t clip = last.refl.clip_distances >= 8 ? 0xffu : (1u << last.refl.clip_distances) - 1u;
        const uint32_t rw[11] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetRaster, 11), f, r.cullMode & 3u, pm, pm,
                                 f32_bits(bias[2]), f32_bits(bias[0]), f32_bits(bias[1]), f32_bits(1.0f), f32_bits(line_width), clip};
        emit(rw);
        rs_dirty = false;
    }

    void stencil_words(uint32_t* o, const VkStencilOpState& s, int face) {
        o[0] = static_cast<uint32_t>(s.compareOp) & 7u, o[1] = static_cast<uint32_t>(s.failOp) & 7u;
        o[2] = static_cast<uint32_t>(s.depthFailOp) & 7u, o[3] = static_cast<uint32_t>(s.passOp) & 7u;
        o[4] = stencil[2][face] & 0xffu, o[5] = stencil[0][face] & 0xffu, o[6] = stencil[1][face] & 0xffu;
    }

    void emit_ds() {
        const VkPipelineDepthStencilStateCreateInfo& s = pipe->ds;
        uint32_t w[19]{};
        const uint16_t n = s.depthBoundsTestEnable ? 19 : 17;
        w[0] = abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetDepthStencil, n);
        w[1] = (s.depthTestEnable ? abi::kPipeDsDepthTest : 0u) | (s.depthTestEnable && s.depthWriteEnable ? abi::kPipeDsDepthWrite : 0u) |
               (s.stencilTestEnable ? abi::kPipeDsStencil : 0u) | (s.depthBoundsTestEnable ? abi::kPipeDsDepthBounds : 0u);
        w[2] = static_cast<uint32_t>(s.depthCompareOp) & 7u;
        stencil_words(w + 3, s.front, 0);
        stencil_words(w + 10, s.back, 1);
        w[17] = f32_bits(zbounds[0]), w[18] = f32_bits(zbounds[1]);
        cs_words(d, w, n);
        ds_dirty = false;
    }

    void emit_viewport_scissor() {
        if (pipe->discard) return; // the pipeline's viewport state is ignored, the dynamic one may be unset
        if (pipe->viewports > 1) {
            if (!vp_dirty && !sc_dirty) return;
            uint32_t w[2 + abi::kPipeMaxViewports * abi::kPipeViewportWords], *o = w + 2;
            const uint32_t n = pipe->viewports;
            w[0] = abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetViewports, static_cast<uint16_t>(2 + n * abi::kPipeViewportWords)), w[1] = n;
            for (uint32_t i = 0; i < n; ++i) {
                const float f[6] = {vp[i].x, vp[i].y, vp[i].width, vp[i].height, vp[i].minDepth, vp[i].maxDepth};
                for (float x : f) *o++ = f32_bits(x);
                const VkOffset2D at = sc[i].offset;
                *o++ = 1, *o++ = static_cast<uint32_t>(at.x < 0 ? 0 : at.x), *o++ = static_cast<uint32_t>(at.y < 0 ? 0 : at.y);
                *o++ = sc[i].extent.width, *o++ = sc[i].extent.height;
            }
            cs_words(d, w, static_cast<size_t>(o - w));
            vp_dirty = sc_dirty = false;
            return;
        }
        if (vp_dirty) {
            const uint32_t v[7] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetViewport, 7), f32_bits(vp[0].x), f32_bits(vp[0].y),
                                   f32_bits(vp[0].width), f32_bits(vp[0].height), f32_bits(vp[0].minDepth), f32_bits(vp[0].maxDepth)};
            emit(v);
            vp_dirty = false;
        }
        if (sc_dirty) {
            scissor_rect(sc[0].offset.x, sc[0].offset.y, sc[0].extent.width, sc[0].extent.height);
            sc_dirty = false;
        }
    }

    // --- resources ---
    const Descriptor* find_desc(uint32_t set, uint32_t binding, uint32_t index, const DescriptorSetLayoutBinding** lb,
                                const SetBind** sb) {
        const Vec<SetBind>& sets = bind_sets ? *bind_sets : this->sets;
        if (set >= sets.size() || !sets[set].set) return nullptr;
        const DescriptorSet* s = sets[set].set;
        const DescriptorSetLayoutBinding* b = s->layout->find(binding);
        if (!b || index >= b->count) return nullptr;
        if (lb) *lb = b;
        if (sb) *sb = &sets[set];
        return &s->desc[b->first + index];
    }

    // A 1D texture holding the texels of a buffer view, valid for this submission.
    uint32_t texel_texture(const BufferView& bv) {
        const FormatInfo& fi = format_info(bv.format);
        Buffer* b = bv.buffer;
        if (!b || !b->mem || fi.pipe == abi::PipeFmt::kNone || !fi.texture || fi.block != 1 || !mem_gem(d, *b->mem)) return 0;
        if (bv.range > 0xffffffffu) return 0;
        const uint32_t n = static_cast<uint32_t>(bv.range) / fi.bytes;
        if (!n) return 0;
        abi::DrmReq r{};
        r.flags = abi::kGemFlagTexture;
        r.width = n, r.height = 1, r.levels = 1, r.depth = 1;
        r.fmt = static_cast<uint32_t>(fi.pipe), r.target = static_cast<uint32_t>(abi::PipeTexTarget::k1D);
        cs_flush(d);
        const uint32_t tex = gem_create(d, r);
        if (!tex || !d.tex_temp.push(tex)) return tex ? (gem_close(d, tex), 0u) : 0u;
        const uint32_t row = n * fi.bytes;
        const uint32_t w[14] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeCopyTexBuffer, 14), 0, tex, 0, 0, 0, 0, n, 1, 1,
                                b->mem->gem, static_cast<uint32_t>(b->offset + bv.offset), row, row};
        emit(w);
        return tex;
    }

    // The view's range sampled in place as a buffer texture.
    bool texel_bind(uint32_t stage, uint32_t unit, const BufferView& bv) {
        const FormatInfo& fi = format_info(bv.format);
        Buffer* b = bv.buffer;
        if (!b || !b->mem || fi.pipe == abi::PipeFmt::kNone || !fi.texture || fi.block != 1 || !mem_gem(d, *b->mem)) return false;
        const uint64_t off = b->offset + bv.offset;
        if (bv.range > 0xffffffffu || off > 0xffffffffu) return false;
        const uint32_t n = static_cast<uint32_t>(bv.range) / fi.bytes;
        if (!n || n > d.phys->inst->conn.pipe.max_texel_buffer) return false;
        const uint32_t tw[7] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetTexBuffer, 7), stage, unit, b->mem->gem,
                                static_cast<uint32_t>(fi.pipe), static_cast<uint32_t>(off), n};
        emit(tw);
        return true;
    }

    const Vec<SetBind>* bind_sets = nullptr; // bind point of the stage being bound, null: graphics

    // Storage buffer descriptor range: handle, offset and size; false when unbound
    bool sbuf_range(const gpu::shader::SbufBinding& u, uint32_t& h, uint32_t& off, uint32_t& size, Memory*& mem) {
        const DescriptorSetLayoutBinding* lb = nullptr;
        const SetBind* sb = nullptr;
        const Descriptor* ds = find_desc(u.set, u.binding, u.index, &lb, &sb);
        if (!ds || !ds->buffer || !ds->buffer->mem || !mem_gem(d, *ds->buffer->mem)) return false;
        uint64_t o = ds->buffer->offset + ds->offset;
        if (lb->dynamic != 0xffffffffu && lb->dynamic + u.index < sb->ndyn) o += dyn[sb->dyn + lb->dynamic + u.index];
        const uint64_t avail = ds->buffer->size > ds->offset ? ds->buffer->size - ds->offset : 0;
        const uint64_t n = ds->range == VK_WHOLE_SIZE || ds->range > avail ? avail : ds->range;
        const uint32_t r = d.phys->inst->conn.pipe.max_storage_range; // addressable bytes, 0: the whole range
        const uint64_t lim = r ? r : 0xffffffffu;
        if (o > 0xffffffffu || !n) return false;
        h = ds->buffer->mem->gem, off = static_cast<uint32_t>(o), size = static_cast<uint32_t>(n > lim ? lim : n);
        mem = ds->buffer->mem;
        return true;
    }

    // imageSize components of a view: 1D (w, layers), 2D / cube (w, h, layers or cubes), 3D (w, h, d)
    struct ViewSize {
        uint32_t v[4];
        operator const uint32_t*() const { return v; }
    };
    static ViewSize view_size(const ImageView& v) {
        const uint32_t l = v.range.baseMipLevel;
        auto mip = [l](uint32_t x) { return x >> l ? x >> l : 1u; };
        const VkExtent3D& e = v.image->extent;
        const uint32_t n = v.range.layerCount;
        switch (v.type) {
        case VK_IMAGE_VIEW_TYPE_1D: case VK_IMAGE_VIEW_TYPE_1D_ARRAY: return {{mip(e.width), n, 0, 0}};
        case VK_IMAGE_VIEW_TYPE_3D: return {{mip(e.width), mip(e.height), mip(e.depth), 0}};
        case VK_IMAGE_VIEW_TYPE_CUBE: case VK_IMAGE_VIEW_TYPE_CUBE_ARRAY: return {{mip(e.width), mip(e.height), n / 6, 0}};
        default: return {{mip(e.width), mip(e.height), n, 0}};
        }
    }

    static void put_sizes(Vec<uint32_t>& sizes, uint32_t off, const uint32_t* v) {
        if (off == gpu::shader::kNoBinding) return;
        const size_t i = off / 4u;
        if (sizes.size() < i + 4) sizes.resize(i + 4);
        for (uint32_t k = 0; k < 4 && i + k < sizes.size(); ++k) sizes[i + k] = v[k];
    }

    // Storage texel buffer descriptor: handle, format, byte offset and texel count; false when unbound
    bool texel_range(const Descriptor* ds, uint32_t& h, uint32_t& fmt, uint32_t& off, uint32_t& n, Memory*& mem) {
        const BufferView* bv = ds ? ds->texel : nullptr;
        const Buffer* b = bv ? bv->buffer : nullptr;
        if (!b || !b->mem || !mem_gem(d, *b->mem)) return false;
        const FormatInfo& fi = format_info(bv->format);
        const uint64_t o = b->offset + bv->offset;
        if (fi.pipe == abi::PipeFmt::kNone || fi.block != 1 || !fi.bytes || o > 0xffffffffu || bv->range > 0xffffffffu) return false;
        const uint32_t cnt = static_cast<uint32_t>(bv->range) / fi.bytes;
        if (!cnt) return false;
        h = b->mem->gem, fmt = static_cast<uint32_t>(fi.pipe), off = static_cast<uint32_t>(o), n = static_cast<uint32_t>(cnt);
        mem = b->mem;
        return true;
    }

    void bind_stage(uint32_t stage, const StageProgram& prog, bool dirty) {
        const gpu::shader::SpirvReflection& r = prog.refl;
        if (!prog.id) return;
        if (r.push_constant_size || r.draw_consts) {
            const uint32_t a[3] = {stage, 0, r.draw_consts ? static_cast<uint32_t>(sizeof(push)) : static_cast<uint32_t>(sizeof(push.data))};
            cs_data(d, GpuCmdOp::kPipeSetConstants, a, 3, &push, a[2]);
        }
        if (!dirty) return;
        Vec<uint32_t> sizes; // OpArrayLength ranges in the hidden sizes cbuf
        for (const gpu::shader::SbufBinding& u : r.sbufs) {
            uint32_t h = abi::kPipeNone, off = 0, size = 0;
            Memory* mem = nullptr;
            sbuf_range(u, h, off, size, mem);
            if (u.size_offset != gpu::shader::kNoBinding) {
                const size_t i = u.size_offset / 4u;
                if (sizes.size() <= i) sizes.resize(i + 1);
                if (i < sizes.size()) sizes[i] = size;
            }
            const uint32_t w[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetStorageBuffer, 6), stage, u.unit, h, off, size};
            emit(w);
        }
        for (const gpu::shader::ImageBinding& im : r.images) {
            const Descriptor* ds = find_desc(im.set, im.binding, im.index, nullptr, nullptr);
            if (im.buffer) {
                uint32_t h, fmt, off, n;
                Memory* mem;
                if (!texel_range(ds, h, fmt, off, n, mem)) h = abi::kPipeNone, fmt = off = n = 0;
                const uint32_t w[7] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetStorageTexelBuffer, 7), stage, im.unit, h, fmt, off, n};
                emit(w);
                const uint32_t sz[4] = {n, 0, 0, 0};
                put_sizes(sizes, im.size_offset, sz);
                continue;
            }
            const ImageView* v = ds ? ds->view : nullptr;
            uint32_t h = abi::kPipeNone, fmt = abi::kPipeNone, level = 0, first = 0, layers = 0;
            if (!im.buffer && v && v->image->gem && !v->image->swapchain) {
                h = v->image->gem, level = v->range.baseMipLevel;
                const uint32_t vf = static_cast<uint32_t>(format_info(v->format).pipe);
                if (vf) fmt = vf;
                if (v->image->type != VK_IMAGE_TYPE_3D) first = v->range.baseArrayLayer, layers = v->range.layerCount;
            }
            const uint32_t w[8] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetImage, 8), stage, im.unit, h, fmt, level, first, layers};
            emit(w);
            if (v) put_sizes(sizes, im.size_offset, view_size(*v));
        }
        for (const gpu::shader::UboBinding& u : r.ubos) {
            const DescriptorSetLayoutBinding* lb = nullptr;
            const SetBind* sb = nullptr;
            const Descriptor* ds = find_desc(u.set, u.binding, u.index, &lb, &sb);
            uint32_t h = abi::kPipeNone, off = 0, size = 0;
            if (ds && ds->buffer && ds->buffer->mem && mem_gem(d, *ds->buffer->mem)) {
                uint64_t o = ds->buffer->offset + ds->offset;
                if (lb->dynamic != 0xffffffffu && lb->dynamic + u.index < sb->ndyn) o += dyn[sb->dyn + lb->dynamic + u.index];
                h = ds->buffer->mem->gem, off = static_cast<uint32_t>(o);
                size = static_cast<uint32_t>(ds->range > gpu::shader::kMaxStorageBufferBytes ? gpu::shader::kMaxStorageBufferBytes : ds->range);
            }
            if (u.size_offset != gpu::shader::kNoBinding) {
                const size_t i = u.size_offset / 4u;
                if (sizes.size() <= i) sizes.resize(i + 1);
                if (i < sizes.size()) sizes[i] = size;
            }
            const uint32_t w[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeBindConstBuffer, 6), stage, u.cbuf, h, off, size};
            emit(w);
        }
        for (const gpu::shader::TexBinding& t : r.textures) {
            if (t.samples_offset == gpu::shader::kNoBinding) continue;
            const Descriptor* ds = find_desc(t.image_set, t.image_binding, t.image_index, nullptr, nullptr);
            const uint32_t n[4] = {ds && ds->view ? ds->view->image->samples : 0u, 0, 0, 0};
            put_sizes(sizes, t.samples_offset, n);
        }
        if (r.sizes_cbuf && !sizes.empty()) {
            const uint32_t a[3] = {stage, r.sizes_cbuf, static_cast<uint32_t>(sizes.size() * 4u)};
            cs_data(d, GpuCmdOp::kPipeSetConstants, a, 3, sizes.data(), sizes.size() * 4u);
        }
        for (const gpu::shader::TexBinding& t : r.textures) {
            const Descriptor* ds = find_desc(t.image_set, t.image_binding, t.image_index, nullptr, nullptr);
            const ImageView* v = ds ? ds->view : nullptr;
            const Sampler* s = nullptr;
            if (t.combined) s = ds ? ds->sampler : nullptr;
            else if (t.sampler_set != gpu::shader::kNoBinding)
                if (const Descriptor* sd = find_desc(t.sampler_set, t.sampler_binding, t.sampler_index, nullptr, nullptr)) s = sd->sampler;
            uint32_t h = abi::kPipeNone, target = static_cast<uint32_t>(abi::PipeTexTarget::k2D), swz = 0, base = 0, maxl = 0;
            uint32_t first = 0, layers = 0, fmt = 0;
            swz = abi::kPipeSwzR | abi::kPipeSwzG << 8 | abi::kPipeSwzB << 16 | uint32_t{abi::kPipeSwzA} << 24;
            const bool in_place = t.kind == gpu::shader::TexKind::kTexelBuffer && d.phys->inst->conn.pipe.max_texel_buffer;
            if (in_place) {
                if (!(ds && ds->texel && texel_bind(stage, t.unit, *ds->texel))) {
                    const uint32_t tw[10] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetTexture, 10), stage, t.unit, abi::kPipeNone};
                    emit(tw);
                }
            } else if (t.kind == gpu::shader::TexKind::kTexelBuffer) {
                // without buffer textures, texel buffers are read as a 1D texture copy of the view's range
                target = static_cast<uint32_t>(abi::PipeTexTarget::k1D);
                if (ds && ds->texel) h = texel_texture(*ds->texel);
                if (!h) h = abi::kPipeNone;
            } else if (v && v->image->gem && !v->image->swapchain) {
                VkImageViewType type = v->type;
                if (t.kind == gpu::shader::TexKind::kInputAttachment)
                    type = t.target == gpu::shader::TexTarget::k2DArray || t.target == gpu::shader::TexTarget::k2DMSArray
                               ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
                const abi::PipeTexTarget vt = view_target(type, v->image->samples);
                h = v->image->gem, target = static_cast<uint32_t>(vt), fmt = view_fmt(*v);
                if (v->range.aspectMask == VK_IMAGE_ASPECT_STENCIL_BIT) fmt = static_cast<uint32_t>(abi::PipeFmt::kS8Uint);
                swz = v->swz[0] | v->swz[1] << 8 | v->swz[2] << 16 | uint32_t{v->swz[3]} << 24;
                base = v->range.baseMipLevel, maxl = base + v->range.levelCount - 1u;
                if (vt != abi::PipeTexTarget::k3D) first = v->range.baseArrayLayer, layers = v->range.layerCount;
                // storage images read whole texels without the component mapping
                if (t.kind == gpu::shader::TexKind::kStorageImage) {
                    const uint8_t* fs = format_info(v->format).swz;
                    swz = fs[0] | fs[1] << 8 | fs[2] << 16 | uint32_t{fs[3]} << 24;
                    maxl = base;
                    // the shader addresses cube faces as 2D array layers
                    if (vt == abi::PipeTexTarget::kCube || vt == abi::PipeTexTarget::kCubeArray)
                        target = static_cast<uint32_t>(abi::PipeTexTarget::k2DArray);
                }
            }
            if (!in_place) {
                const uint32_t tw[11] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetTexture, 11), stage, t.unit, h, target, swz, base, maxl,
                                         first, layers, fmt};
                emit(tw);
            }
            VkSamplerCreateInfo sc{};
            if (s) sc = s->ci;
            else sc.maxLod = 1000.0f;
            const bool ints = sc.borderColor == VK_BORDER_COLOR_INT_OPAQUE_BLACK || sc.borderColor == VK_BORDER_COLOR_INT_OPAQUE_WHITE;
            const bool white = sc.borderColor == VK_BORDER_COLOR_FLOAT_OPAQUE_WHITE || sc.borderColor == VK_BORDER_COLOR_INT_OPAQUE_WHITE;
            const uint32_t one = ints ? 1u : f32_bits(1.0f), rgb = white ? one : 0u;
            const uint32_t alpha = white || sc.borderColor == VK_BORDER_COLOR_FLOAT_OPAQUE_BLACK || sc.borderColor == VK_BORDER_COLOR_INT_OPAQUE_BLACK ? one : 0u;
            const uint32_t sw[20] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetSampler, 20), stage, t.unit,
                                     static_cast<uint32_t>(sc.addressModeU), static_cast<uint32_t>(sc.addressModeV),
                                     static_cast<uint32_t>(sc.addressModeW), sc.minFilter == VK_FILTER_LINEAR ? 1u : 0u,
                                     sc.magFilter == VK_FILTER_LINEAR ? 1u : 0u,
                                     sc.mipmapMode == VK_SAMPLER_MIPMAP_MODE_LINEAR ? 2u : 1u, f32_bits(sc.mipLodBias),
                                     f32_bits(sc.minLod), f32_bits(sc.maxLod),
                                     sc.anisotropyEnable ? static_cast<uint32_t>(sc.maxAnisotropy) : 1u,
                                     sc.compareEnable ? static_cast<uint32_t>(sc.compareOp) & 7u : abi::kPipeNone,
                                     rgb, rgb, rgb, alpha,
                                     sc.unnormalizedCoordinates ? abi::kPipeSamplerUnnormalized : 0u, f32_bits(kMaxSamplerLodBias)};
            emit(sw);
        }
    }

    bool prepare_draw(bool indexed, uint32_t first_instance) {
        if (!pipe || !pipe->prim_ok) return false;
        uint32_t& known = push.draw[gpu::shader::kDrawFirstInstance];
        if (known != first_instance) known = first_instance, push_dirty |= pipe->vs.refl.draw_consts != 0;
        if (pipe_dirty) emit_pipeline();
        if (rs_dirty) emit_raster();
        if (ds_dirty) emit_ds();
        if (bc_dirty) {
            const uint32_t b[5] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetBlendColor, 5), f32_bits(blend_const[0]),
                                   f32_bits(blend_const[1]), f32_bits(blend_const[2]), f32_bits(blend_const[3])};
            emit(b);
            bc_dirty = false;
        }
        emit_viewport_scissor();
        if (vb_dirty) {
            for (const VkVertexInputBindingDescription& b : pipe->bindings) {
                uint32_t h = abi::kPipeNone, off = 0;
                if (b.binding < 16 && vb[b.binding].buf && vb[b.binding].buf->mem && mem_gem(d, *vb[b.binding].buf->mem))
                    h = vb[b.binding].buf->mem->gem, off = static_cast<uint32_t>(vb[b.binding].buf->offset + vb[b.binding].off);
                const uint32_t w[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetVertexBuffer, 6), b.binding, h, off, b.stride,
                                       b.inputRate == VK_VERTEX_INPUT_RATE_INSTANCE ? 1u : 0u};
                emit(w);
            }
            vb_dirty = false;
        }
        if (indexed && ib_dirty) {
            if (!ib.buf || !ib.buf->mem || !mem_gem(d, *ib.buf->mem)) return false;
            const bool b32 = ib.type == VK_INDEX_TYPE_UINT32;
            const uint32_t w[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeSetIndexBuffer, 6), ib.buf->mem->gem,
                                   static_cast<uint32_t>(ib.buf->offset + ib.off), b32 ? 4u : 2u, pipe->restart ? 1u : 0u,
                                   b32 ? 0xffffffffu : 0xffffu};
            emit(w);
            ib_dirty = false;
        }
        if (push_dirty || desc_dirty) {
            bind_stage(0, pipe->vs, desc_dirty);
            bind_stage(1, pipe->fs, desc_dirty);
            bind_stage(3, pipe->gs, desc_dirty);
            bind_stage(4, pipe->tcs, desc_dirty);
            bind_stage(5, pipe->tes, desc_dirty);
            push_dirty = desc_dirty = false;
        }
        return true;
    }

    // --- compute ---
    bool prepare_dispatch() {
        if (!cpipe || !cpipe->cs.id) return false;
        if (cpipe_dirty) {
            const uint32_t b[2] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeBindCompute, 2), cpipe->cs.id};
            emit(b);
            cpipe_dirty = false, cdesc_dirty = cpush_dirty = true;
        }
        if (cpush_dirty || cdesc_dirty) {
            bind_sets = &csets;
            bind_stage(2, cpipe->cs, cdesc_dirty);
            bind_sets = nullptr;
            cpush_dirty = cdesc_dirty = false;
        }
        return true;
    }

    // Host-visible memory of the storage buffers a stage writes is read back after the submission
    void stage_written(const StageProgram& prog) {
        for (const gpu::shader::SbufBinding& u : prog.refl.sbufs) {
            uint32_t h, off, size;
            Memory* mem = nullptr;
            if (u.writes && sbuf_range(u, h, off, size, mem)) mem_written(d, *mem, off, size);
        }
        for (const gpu::shader::ImageBinding& im : prog.refl.images) {
            uint32_t h, fmt, off, n;
            Memory* mem = nullptr;
            const Descriptor* ds = im.buffer && im.writes ? find_desc(im.set, im.binding, im.index, nullptr, nullptr) : nullptr;
            if (ds && texel_range(ds, h, fmt, off, n, mem)) mem_written(d, *mem, off, n * format_info(ds->texel->format).bytes);
        }
    }

    void dispatch_written() {
        bind_sets = &csets;
        stage_written(cpipe->cs);
        bind_sets = nullptr;
    }

    void draw_written() {
        const StageProgram* stages[5] = {&pipe->vs, &pipe->fs, &pipe->gs, &pipe->tcs, &pipe->tes};
        for (const StageProgram* sp : stages)
            if (sp->id) stage_written(*sp);
    }

    void dispatch(uint32_t x, uint32_t y, uint32_t z) {
        if (!x || !y || !z || !prepare_dispatch()) return;
        const uint32_t w[4] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeDispatch, 4), x, y, z};
        emit(w);
        dispatch_written();
    }

    void dispatch_indirect(const CDispatchIndirect& c) {
        if (!c.buf || !c.buf->mem || !mem_gem(d, *c.buf->mem) || !prepare_dispatch()) return;
        const uint64_t off = c.buf->offset + c.off;
        if (off > 0xffffffffu) return;
        const uint32_t w[3] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeDispatchIndirect, 3), c.buf->mem->gem, static_cast<uint32_t>(off)};
        emit(w);
        dispatch_written();
    }

    void draw(uint32_t count, uint32_t inst, uint32_t first, uint32_t first_inst) {
        if (!count || !inst || !prepare_draw(false, first_inst)) return;
        const uint32_t w[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeDraw, 6), static_cast<uint32_t>(pipe->prim), first, count, inst, first_inst};
        emit(w);
        draw_written();
    }

    void draw_indexed(uint32_t count, uint32_t inst, uint32_t first, int32_t vo, uint32_t first_inst) {
        if (!count || !inst || !prepare_draw(true, first_inst)) return;
        const uint32_t w[7] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeDrawIndexed, 7), static_cast<uint32_t>(pipe->prim), first, count,
                               static_cast<uint32_t>(vo), inst, first_inst};
        emit(w);
        draw_written();
    }

    void draw_indirect(const CDrawIndirect& c) {
        if (!c.count || !c.buf->mem || !mem_gem(d, *c.buf->mem)) return;
        const uint32_t sz = c.indexed ? 20u : 16u;
        const uint64_t span = uint64_t{c.count - 1} * c.stride + sz;
        const Memory& m = *c.buf->mem;
        const uint64_t at = c.buf->offset + c.off;
        Vec<uint8_t> copy;
        if (m.shm_id ? !gpu_idle(d) : !copy.resize(static_cast<size_t>(span)) || !buf_read(d, m.gem, at, copy.data(), span)) return;
        const uint8_t* p = m.shm_id ? m.host + at : copy.data();
        for (uint32_t i = 0; i < c.count; ++i) {
            uint32_t v[5];
            __builtin_memcpy(v, p + uint64_t{i} * c.stride, sz);
            if (c.indexed) draw_indexed(v[0], v[1], v[2], static_cast<int32_t>(v[3]), v[4]);
            else draw(v[0], v[1], v[2], v[3]);
        }
    }

    // --- transfers ---
    bool scratch(uint64_t bytes) {
        if (d.scratch && d.scratch_bytes >= bytes) return true;
        gem_close(d, d.scratch);
        abi::DrmReq r{};
        r.flags = abi::kGemFlagBuffer;
        r.width = static_cast<uint32_t>(bytes);
        d.scratch = gem_create(d, r);
        d.scratch_bytes = d.scratch ? static_cast<uint32_t>(bytes) : 0u;
        return d.scratch != 0;
    }

    // Copies an image region to or from a linear buffer range (row_bytes / layer_bytes apart).
    void image_buffer(Image& img, const VkImageSubresourceLayers& sub, VkOffset3D o, VkExtent3D e, uint32_t gem, uint64_t off,
                      uint64_t row_bytes, uint64_t layer_bytes, bool to_buffer) {
        const FormatInfo& fi = format_info(img.format);
        const bool is3d = img.type == VK_IMAGE_TYPE_3D;
        const uint32_t layer = is3d ? static_cast<uint32_t>(o.z) : sub.baseArrayLayer;
        const uint32_t layers = is3d ? e.depth : sub.layerCount;
        if (img.tiling == VK_IMAGE_TILING_LINEAR) {
            if (!img.mem || !mem_gem(d, *img.mem)) return;
            VkDeviceSize rp, lp;
            const uint64_t rows = (e.height + fi.block - 1u) / fi.block;
            const uint64_t row = uint64_t{(e.width + fi.block - 1u) / fi.block} * fi.bytes;
            for (uint32_t l = 0; l < layers; ++l) {
                const uint64_t base = img.offset + linear_level_offset(img, sub.mipLevel, is3d ? 0 : layer + l, rp, lp);
                const uint64_t slice = is3d ? rp * ((mip(img.extent.height, sub.mipLevel) + fi.block - 1u) / fi.block) * (layer + l) : 0;
                for (uint64_t y = 0; y < rows; ++y) {
                    const uint64_t io = base + slice + (o.y / fi.block + y) * rp + uint64_t{static_cast<uint32_t>(o.x) / fi.block} * fi.bytes;
                    const uint64_t bo = off + l * layer_bytes + y * row_bytes;
                    const uint32_t w[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeCopyBuffer, 6), to_buffer ? gem : img.mem->gem,
                                           static_cast<uint32_t>(to_buffer ? bo : io), to_buffer ? img.mem->gem : gem,
                                           static_cast<uint32_t>(to_buffer ? io : bo), static_cast<uint32_t>(row)};
                    emit(w);
                }
            }
            if (!to_buffer) mem_written(d, *img.mem, img.offset, image_size(img));
            return;
        }
        if (!img.gem) return;
        const uint32_t w[14] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeCopyTexBuffer, 14),
                                (to_buffer ? abi::kPipeCopyToBuffer : 0u) | aspect_flags(fi, sub.aspectMask), img.gem, sub.mipLevel,
                                layer, static_cast<uint32_t>(o.x), static_cast<uint32_t>(o.y), e.width, e.height, layers, gem,
                                static_cast<uint32_t>(off), static_cast<uint32_t>(row_bytes), static_cast<uint32_t>(layer_bytes)};
        emit(w);
    }

    void buffer_image(const CCopy& c, bool to_buffer) {
        const auto* r = static_cast<const VkBufferImageCopy*>(trailing(&c, sizeof(c)));
        Buffer& b = *static_cast<Buffer*>(to_buffer ? c.dst : c.src);
        Image& img = *static_cast<Image*>(to_buffer ? c.src : c.dst);
        if (!b.mem || !mem_gem(d, *b.mem)) return;
        const FormatInfo& fi = format_info(img.format);
        for (uint32_t i = 0; i < c.n; ++i) {
            const uint32_t rl = r[i].bufferRowLength ? r[i].bufferRowLength : r[i].imageExtent.width;
            const uint32_t ih = r[i].bufferImageHeight ? r[i].bufferImageHeight : r[i].imageExtent.height;
            const uint64_t row = uint64_t{(rl + fi.block - 1u) / fi.block} * aspect_bytes(fi, r[i].imageSubresource.aspectMask);
            const uint64_t layer = row * ((ih + fi.block - 1u) / fi.block);
            const uint64_t off = b.offset + r[i].bufferOffset;
            image_buffer(img, r[i].imageSubresource, r[i].imageOffset, r[i].imageExtent, b.mem->gem, off, row, layer, to_buffer);
            if (to_buffer) {
                const uint32_t n = img.type == VK_IMAGE_TYPE_3D ? r[i].imageExtent.depth : r[i].imageSubresource.layerCount;
                mem_written(d, *b.mem, off, layer * n);
            }
        }
    }

    // Sample by sample between images of the same sample count; buffers hold no multisampled texels
    void copy_samples(const Image& s, const Image& t, const VkImageCopy& r) {
        const uint32_t mask = blit_mask(r.srcSubresource.aspectMask);
        const uint32_t view = mask == abi::kPipeBlitColor ? static_cast<uint32_t>(raw_fmt(format_info(s.format).bytes)) : 0u;
        auto u = [](int32_t v) { return static_cast<uint32_t>(v); };
        const uint32_t w = r.extent.width, h = r.extent.height;
        for (uint32_t l = 0; l < r.srcSubresource.layerCount; ++l) {
            const uint32_t b[23] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeBlitRegion, 23), t.gem, 0, r.dstSubresource.baseArrayLayer + l,
                                    s.gem, 0, r.srcSubresource.baseArrayLayer + l,
                                    u(r.dstOffset.x), u(r.dstOffset.y), u(r.dstOffset.x) + w, u(r.dstOffset.y) + h,
                                    u(r.srcOffset.x), u(r.srcOffset.y), u(r.srcOffset.x) + w, u(r.srcOffset.y) + h,
                                    0, 0, t.extent.width, t.extent.height, mask,
                                    static_cast<uint32_t>(abi::PipeFilter::kNearest), view, view};
            emit(b);
        }
    }

    void copy_image(const CCopy& c) {
        const auto* r = static_cast<const VkImageCopy*>(trailing(&c, sizeof(c)));
        Image& s = *static_cast<Image*>(c.src);
        Image& t = *static_cast<Image*>(c.dst);
        if (s.samples > 1) {
            for (uint32_t i = 0; i < c.n && s.gem && t.gem; ++i) copy_samples(s, t, r[i]);
            return;
        }
        const FormatInfo& fs = format_info(s.format);
        for (uint32_t i = 0; i < c.n; ++i) {
            const uint32_t layers = s.type == VK_IMAGE_TYPE_3D ? r[i].extent.depth : r[i].srcSubresource.layerCount;
            const uint64_t row = uint64_t{(r[i].extent.width + fs.block - 1u) / fs.block} * fs.bytes;
            const uint64_t layer = row * ((r[i].extent.height + fs.block - 1u) / fs.block);
            if (!scratch(layer * layers)) return;
            VkExtent3D se = r[i].extent, te = r[i].extent;
            // size-compatible formats with different block sizes copy the same number of bytes
            const FormatInfo& ft = format_info(t.format);
            if (fs.block != ft.block) {
                if (fs.block > ft.block) te.width = (se.width + 3u) / 4u, te.height = (se.height + 3u) / 4u;
                else te.width = se.width * 4u, te.height = se.height * 4u;
            }
            VkImageSubresourceLayers ss = r[i].srcSubresource, ts = r[i].dstSubresource;
            if (s.type == VK_IMAGE_TYPE_3D) ss.layerCount = 1;
            if (t.type == VK_IMAGE_TYPE_3D) ts.layerCount = 1;
            VkOffset3D to = r[i].dstOffset;
            if (t.type != VK_IMAGE_TYPE_3D) te.depth = 1, ts.layerCount = layers;
            else te.depth = layers;
            if (s.type != VK_IMAGE_TYPE_3D) se.depth = 1;
            image_buffer(s, ss, r[i].srcOffset, se, d.scratch, 0, row, layer, true);
            image_buffer(t, ts, to, te, d.scratch, 0, row, layer, false);
        }
    }

    void blit_image(const CCopy& c, bool resolve) {
        Image& s = *static_cast<Image*>(c.src);
        Image& t = *static_cast<Image*>(c.dst);
        if (!s.gem || !t.gem) return;
        const uint32_t n = c.n;
        for (uint32_t i = 0; i < n; ++i) {
            VkImageBlit b{};
            if (resolve) {
                const VkImageResolve& rr = static_cast<const VkImageResolve*>(trailing(&c, sizeof(c)))[i];
                b.srcSubresource = rr.srcSubresource, b.dstSubresource = rr.dstSubresource;
                b.srcOffsets[0] = rr.srcOffset, b.dstOffsets[0] = rr.dstOffset;
                b.srcOffsets[1] = {rr.srcOffset.x + static_cast<int32_t>(rr.extent.width), rr.srcOffset.y + static_cast<int32_t>(rr.extent.height),
                                   rr.srcOffset.z + static_cast<int32_t>(rr.extent.depth)};
                b.dstOffsets[1] = {rr.dstOffset.x + static_cast<int32_t>(rr.extent.width), rr.dstOffset.y + static_cast<int32_t>(rr.extent.height),
                                   rr.dstOffset.z + static_cast<int32_t>(rr.extent.depth)};
            } else {
                b = static_cast<const VkImageBlit*>(trailing(&c, sizeof(c)))[i];
            }
            const uint32_t mask = blit_mask(b.srcSubresource.aspectMask);
            const uint32_t dl = b.dstSubresource.mipLevel, sl = b.srcSubresource.mipLevel;
            const bool d3 = t.type == VK_IMAGE_TYPE_3D, s3 = s.type == VK_IMAGE_TYPE_3D;
            const int32_t dz0 = d3 ? b.dstOffsets[0].z : 0, dz1 = d3 ? b.dstOffsets[1].z : static_cast<int32_t>(b.dstSubresource.layerCount);
            const int32_t sz0 = s3 ? b.srcOffsets[0].z : 0, sz1 = s3 ? b.srcOffsets[1].z : static_cast<int32_t>(b.srcSubresource.layerCount);
            const int32_t lo = dz0 < dz1 ? dz0 : dz1, hi = dz0 < dz1 ? dz1 : dz0;
            const bool zlin = s3 && mask == abi::kPipeBlitColor && c.filter == VK_FILTER_LINEAR;
            const int32_t sdepth = static_cast<int32_t>(mip(s.extent.depth, sl));
            for (int32_t z = lo; z < hi; ++z) {
                // source coordinate of the slice centre, sz0 + num / den (Vulkan 1.3 section 20.5)
                int64_t num = int64_t{2 * (z - dz0) + 1} * (sz1 - sz0), den = 2 * int64_t{dz1 - dz0};
                if (den < 0) num = -num, den = -den;
                // nearest: the slice it lies in; linear: the slices around it, half a slice lower, clamped to the edge
                if (zlin) num = 2 * num - den, den *= 2;
                const int64_t q = num >= 0 ? num / den : -((-num + den - 1) / den);
                int32_t sz = sz0 + static_cast<int32_t>(q), sz2 = sz + 1;
                float zw = zlin ? static_cast<float>(static_cast<double>(num - q * den) / static_cast<double>(den)) : 0.0f;
                if (zlin) {
                    sz = sz < 0 ? 0 : sz >= sdepth ? sdepth - 1 : sz, sz2 = sz2 < 0 ? 0 : sz2 >= sdepth ? sdepth - 1 : sz2;
                    if (sz == sz2) zw = 0.0f;
                }
                const uint32_t tl = d3 ? static_cast<uint32_t>(z) : b.dstSubresource.baseArrayLayer + static_cast<uint32_t>(z);
                const uint32_t sl2 = s3 ? static_cast<uint32_t>(sz) : b.srcSubresource.baseArrayLayer + static_cast<uint32_t>(sz);
                uint32_t zwb;
                __builtin_memcpy(&zwb, &zw, 4);
                const uint32_t words = zw > 0.0f ? 25u : 21u;
                const uint32_t w[25] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeBlitRegion, words), t.gem, dl, tl, s.gem, sl, sl2,
                                        static_cast<uint32_t>(b.dstOffsets[0].x), static_cast<uint32_t>(b.dstOffsets[0].y),
                                        static_cast<uint32_t>(b.dstOffsets[1].x), static_cast<uint32_t>(b.dstOffsets[1].y),
                                        static_cast<uint32_t>(b.srcOffsets[0].x), static_cast<uint32_t>(b.srcOffsets[0].y),
                                        static_cast<uint32_t>(b.srcOffsets[1].x), static_cast<uint32_t>(b.srcOffsets[1].y), 0, 0,
                                        mip(t.extent.width, dl), mip(t.extent.height, dl), mask,
                                        mask == abi::kPipeBlitColor && c.filter == VK_FILTER_LINEAR ? 1u : 0u,
                                        static_cast<uint32_t>(abi::PipeFmt::kNone), static_cast<uint32_t>(abi::PipeFmt::kNone),
                                        static_cast<uint32_t>(sz2), zwb};
                cs_words(d, w, words);
            }
        }
    }

    void buf_write(Buffer& b, uint64_t off, const uint8_t* data, uint64_t size) {
        if (!b.mem || !mem_gem(d, *b.mem)) return;
        for (uint64_t pos = 0; pos < size; pos += kChunk) {
            const uint64_t n = size - pos < kChunk ? size - pos : kChunk;
            const uint32_t a[3] = {b.mem->gem, static_cast<uint32_t>(b.offset + off + pos), static_cast<uint32_t>(n)};
            cs_data(d, GpuCmdOp::kBufWrite, a, 3, data + pos, static_cast<size_t>(n));
        }
        mem_written(d, *b.mem, b.offset + off, size);
    }

    void fill(const CUpdate& c) {
        uint64_t size = c.size == VK_WHOLE_SIZE ? (c.dst->size - c.off) & ~uint64_t{3} : c.size;
        Vec<uint32_t> pat;
        const uint64_t n = size < kChunk ? size : kChunk;
        if (!pat.resize(static_cast<size_t>(n / 4u))) return;
        for (uint32_t& v : pat) v = c.data;
        for (uint64_t pos = 0; pos < size; pos += n) {
            const uint64_t k = size - pos < n ? size - pos : n;
            buf_write(*c.dst, c.off + pos, reinterpret_cast<const uint8_t*>(pat.data()), k);
        }
    }

    // --- queries ---
    void copy_queries(const CCopyQuery& c) {
        const uint32_t ws = (c.flags & VK_QUERY_RESULT_64_BIT) ? 8u : 4u;
        for (uint32_t i = 0; i < c.count; ++i) {
            const uint32_t k = c.first + i;
            query_fetch(d, *c.pool, k, true);
            if (!c.pool->avail[k] && !(c.flags & (VK_QUERY_RESULT_PARTIAL_BIT | VK_QUERY_RESULT_WITH_AVAILABILITY_BIT))) continue;
            uint8_t b[(abi::kPipeQueryStats + 1) * 8];
            const uint32_t w = query_bytes(*c.pool, k, c.flags, b);
            // without availability or partial results, unavailable values are not written
            const uint32_t skip = c.pool->avail[k] || (c.flags & VK_QUERY_RESULT_PARTIAL_BIT) ? 0u : c.pool->nvals * ws;
            buf_write(*c.dst, c.off + i * c.stride + skip, b + skip, w - skip);
        }
    }

    // --- dispatch ---
    // Position in a command buffer; a kExecute record stays current while its secondaries run.
    struct Frame {
        const VkCommandBuffer_T* cb;
        size_t pos;
        uint32_t exec_next; // secondaries of the current kExecute started so far
    };
    Vec<Frame> frames;

    void start(const VkCommandBuffer_T& cb) { frames.push({&cb, 0, 0}); }
    bool resume(); // true: finished, false: waiting for an event
    void op(const Hdr& h, const void* a);
};

bool events_set(const CWaitEvents& c) {
    const auto* e = static_cast<const uint8_t*>(trailing(&c, sizeof(c)));
    for (uint32_t i = 0; i < c.n; ++i) {
        Event* ev;
        __builtin_memcpy(&ev, e + i * sizeof(Event*), sizeof(ev));
        if (!ev->set) return false;
    }
    return true;
}

bool Exec::resume() {
    if (waiting && !frames.empty()) {
        const Hdr& h = *reinterpret_cast<const Hdr*>(frames.back().cb->cmds.data() + frames.back().pos);
        if (!events_set(*reinterpret_cast<const CWaitEvents*>(&h + 1))) return false;
        waiting = false, vb_dirty = ib_dirty = desc_dirty = cdesc_dirty = true;
    }
    while (!frames.empty()) {
        Frame& f = frames.back();
        if (f.pos >= f.cb->cmds.size()) {
            frames.pop();
            continue;
        }
        const Hdr& h = *reinterpret_cast<const Hdr*>(f.cb->cmds.data() + f.pos);
        const void* a = f.cb->cmds.data() + f.pos + sizeof(Hdr);
        if (h.op == Op::kExecute) {
            const CExecute& c = *static_cast<const CExecute*>(a);
            if (f.exec_next < c.n) {
                const VkCommandBuffer_T* sec = static_cast<const VkCommandBuffer*>(trailing(a, sizeof(c)))[f.exec_next++];
                if (!frames.push({sec, 0, 0})) return true; // out of memory: the remaining commands are dropped
                continue;
            }
            f.exec_next = 0;
        } else if (h.op == Op::kWaitEvents && !events_set(*static_cast<const CWaitEvents*>(a))) {
            return false;
        } else {
            op(h, a);
        }
        frames.back().pos += h.size;
    }
    return true;
}

void Exec::op(const Hdr& h, const void* a) {
    {
        switch (h.op) {
        case Op::kBindPipeline: {
            const CBindPipeline& c = *static_cast<const CBindPipeline*>(a);
            if (c.compute) {
                if (c.p != cpipe) cpipe = c.p, cpipe_dirty = true;
            } else if (c.p != pipe) {
                pipe = c.p, pipe_dirty = true;
            }
            break;
        }
        case Op::kViewport: {
            const auto& c = *static_cast<const CViewport*>(a);
            if (c.index < abi::kPipeMaxViewports) vp[c.index] = c.vp, vp_dirty = true;
            break;
        }
        case Op::kScissor: {
            const auto& c = *static_cast<const CScissor*>(a);
            if (c.index < abi::kPipeMaxViewports) sc[c.index] = c.sc, sc_dirty = true;
            break;
        }
        case Op::kLineWidth: line_width = static_cast<const CFloat*>(a)->v[0], rs_dirty = true; break;
        case Op::kDepthBias:
            for (int i = 0; i < 3; ++i) bias[i] = static_cast<const CFloat*>(a)->v[i];
            rs_dirty = true;
            break;
        case Op::kBlendConstants:
            for (int i = 0; i < 4; ++i) blend_const[i] = static_cast<const CFloat*>(a)->v[i];
            bc_dirty = true;
            break;
        case Op::kDepthBounds:
            zbounds[0] = static_cast<const CFloat*>(a)->v[0], zbounds[1] = static_cast<const CFloat*>(a)->v[1];
            ds_dirty = true;
            break;
        case Op::kStencil: {
            const CStencil& s = *static_cast<const CStencil*>(a);
            if (s.faces & VK_STENCIL_FACE_FRONT_BIT) stencil[s.which][0] = s.value;
            if (s.faces & VK_STENCIL_FACE_BACK_BIT) stencil[s.which][1] = s.value;
            ds_dirty = true;
            break;
        }
        case Op::kBindSets: {
            const CBindSets& c = *static_cast<const CBindSets*>(a);
            const auto* s = static_cast<DescriptorSet* const*>(trailing(a, sizeof(c)));
            const auto* dy = reinterpret_cast<const uint32_t*>(reinterpret_cast<const uint8_t*>(s) +
                                                               ((sizeof(DescriptorSet*) * c.count + 7u) & ~size_t{7}));
            Vec<SetBind>& bs = c.compute ? csets : sets;
            if (bs.size() < c.first + c.count) bs.resize(c.first + c.count);
            uint32_t k = 0;
            for (uint32_t i = 0; i < c.count && c.first + i < bs.size(); ++i) {
                SetBind& b = bs[c.first + i];
                b.set = s[i];
                b.ndyn = s[i] ? s[i]->layout->dynamic_count : 0u;
                b.dyn = static_cast<uint32_t>(dyn.size());
                for (uint32_t j = 0; j < b.ndyn; ++j) dyn.push(k < c.ndyn ? dy[k++] : 0u);
            }
            (c.compute ? cdesc_dirty : desc_dirty) = true;
            break;
        }
        case Op::kBindIndex: ib = *static_cast<const CBindIndex*>(a), ib_dirty = true; break;
        case Op::kBindVertex: {
            const CBindVertex& c = *static_cast<const CBindVertex*>(a);
            const auto* v = static_cast<const CVb*>(trailing(a, sizeof(c)));
            for (uint32_t i = 0; i < c.count; ++i)
                if (c.first + i < 16) vb[c.first + i] = v[i];
            vb_dirty = true;
            break;
        }
        case Op::kPushConstants: {
            const CPush& c = *static_cast<const CPush*>(a);
            if (c.offset < sizeof(push.data))
                __builtin_memcpy(push.data + c.offset, trailing(a, sizeof(c)), c.offset + c.size > sizeof(push.data) ? sizeof(push.data) - c.offset : c.size);
            push_dirty = cpush_dirty = true;
            break;
        }
        case Op::kDispatch: {
            const CDispatch& c = *static_cast<const CDispatch*>(a);
            dispatch(c.x, c.y, c.z);
            break;
        }
        case Op::kDispatchIndirect: dispatch_indirect(*static_cast<const CDispatchIndirect*>(a)); break;
        case Op::kDraw: {
            const CDraw& c = *static_cast<const CDraw*>(a);
            draw(c.count, c.instances, c.first, c.first_instance);
            break;
        }
        case Op::kDrawIndexed: {
            const CDraw& c = *static_cast<const CDraw*>(a);
            draw_indexed(c.count, c.instances, c.first, c.vertex_offset, c.first_instance);
            break;
        }
        case Op::kDrawIndirect: draw_indirect(*static_cast<const CDrawIndirect*>(a)); break;
        case Op::kCopyBuffer: {
            const CCopy& c = *static_cast<const CCopy*>(a);
            const auto* r = static_cast<const VkBufferCopy*>(trailing(a, sizeof(c)));
            Buffer& s = *static_cast<Buffer*>(c.src);
            Buffer& t = *static_cast<Buffer*>(c.dst);
            if (!s.mem || !t.mem || !mem_gem(d, *s.mem) || !mem_gem(d, *t.mem)) break;
            for (uint32_t i = 0; i < c.n; ++i) {
                const uint32_t w[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeCopyBuffer, 6), t.mem->gem,
                                       static_cast<uint32_t>(t.offset + r[i].dstOffset), s.mem->gem,
                                       static_cast<uint32_t>(s.offset + r[i].srcOffset), static_cast<uint32_t>(r[i].size)};
                emit(w);
                mem_written(d, *t.mem, t.offset + r[i].dstOffset, r[i].size);
            }
            break;
        }
        case Op::kCopyImage: copy_image(*static_cast<const CCopy*>(a)); break;
        case Op::kBlitImage: blit_image(*static_cast<const CCopy*>(a), false); break;
        case Op::kResolveImage: blit_image(*static_cast<const CCopy*>(a), true); break;
        case Op::kBufferToImage: buffer_image(*static_cast<const CCopy*>(a), false); break;
        case Op::kImageToBuffer: buffer_image(*static_cast<const CCopy*>(a), true); break;
        case Op::kUpdateBuffer: {
            const CUpdate& c = *static_cast<const CUpdate*>(a);
            buf_write(*c.dst, c.off, static_cast<const uint8_t*>(trailing(a, sizeof(c))), c.size);
            break;
        }
        case Op::kFillBuffer: fill(*static_cast<const CUpdate*>(a)); break;
        case Op::kClearColorImage: clear_image(*static_cast<const CClearImage*>(a), true); break;
        case Op::kClearDsImage: clear_image(*static_cast<const CClearImage*>(a), false); break;
        case Op::kClearAttachments: clear_attachments(*static_cast<const CClearAtt*>(a)); break;
        case Op::kEvent: {
            const CEvent& c = *static_cast<const CEvent*>(a);
            if (c.ev->batch <= d.completed) c.ev->shown = c.ev->set;
            c.ev->set = c.set, c.ev->batch = d.epoch;
            break;
        }
        case Op::kResetQuery: {
            const CQuery& c = *static_cast<const CQuery*>(a);
            for (uint32_t i = 0; i < c.count; ++i) {
                c.pool->avail[c.first + i] = kUnavailable;
                for (uint32_t j = 0; j < c.pool->nvals; ++j) c.pool->value[(c.first + i) * c.pool->nvals + j] = 0;
            }
            break;
        }
        case Op::kBeginQuery: {
            const CQuery& c = *static_cast<const CQuery*>(a);
            QueryPool& q = *c.pool;
            if (q.type != VK_QUERY_TYPE_OCCLUSION && q.type != VK_QUERY_TYPE_PIPELINE_STATISTICS) break;
            q.avail[c.first] = kUnavailable;
            // statistics: one pipe query per flag, in the order of the bits
            for (uint32_t j = 0, bits = q.stats; j < q.nvals; ++j, bits &= bits - 1) {
                uint32_t& id = q.ids[c.first * q.nvals + j];
                if (!id) id = query_id();
                const uint32_t type = q.type == VK_QUERY_TYPE_OCCLUSION ? static_cast<uint32_t>(abi::PipeQueryType::kSamplesPassed)
                                                                       : abi::kPipeQueryStatFirst + static_cast<uint32_t>(__builtin_ctz(bits));
                const uint32_t w[4] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeQueryBegin, 4), id, type, 0};
                emit(w);
            }
            break;
        }
        case Op::kEndQuery: {
            const CQuery& c = *static_cast<const CQuery*>(a);
            QueryPool& q = *c.pool;
            if ((q.type != VK_QUERY_TYPE_OCCLUSION && q.type != VK_QUERY_TYPE_PIPELINE_STATISTICS) || (q.nvals && !q.ids[c.first * q.nvals]))
                break;
            for (uint32_t j = 0; j < q.nvals; ++j) {
                const uint32_t w[2] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeQueryEnd, 2), q.ids[c.first * q.nvals + j]};
                if (w[1]) emit(w);
            }
            q.avail[c.first] = kEnded;
            break;
        }
        case Op::kTimestamp: {
            const CQuery& c = *static_cast<const CQuery*>(a);
            QueryPool& q = *c.pool;
            if (q.type != VK_QUERY_TYPE_TIMESTAMP) break;
            if (!timestamp_bits(d.phys->inst->conn.pipe)) { // the value carries no timing information
                q.value[c.first] = 0, q.avail[c.first] = kAvailable;
                break;
            }
            if (!q.ids[c.first]) q.ids[c.first] = query_id();
            // written once all earlier commands completed, whatever the stage: stages may be later ones
            const uint32_t w[6] = {abi::gpu_cmd_hdr(GpuCmdOp::kPipeQueryBegin, 4), q.ids[c.first],
                                   static_cast<uint32_t>(abi::PipeQueryType::kTimestamp), 0,
                                   abi::gpu_cmd_hdr(GpuCmdOp::kPipeQueryEnd, 2), q.ids[c.first]};
            emit(w);
            q.avail[c.first] = kEnded;
            break;
        }
        case Op::kCopyQueryResults: copy_queries(*static_cast<const CCopyQuery*>(a)); break;
        case Op::kBeginRenderPass: {
            const CBeginRp& c = *static_cast<const CBeginRp*>(a);
            rp = c.rp, fb = c.fb, area = c.area, subpass = 0;
            clears.clear();
            clears.append(static_cast<const VkClearValue*>(trailing(a, sizeof(c))), c.nclear);
            begin_subpass();
            break;
        }
        case Op::kNextSubpass:
            if (!rp) break;
            end_subpass();
            ++subpass;
            begin_subpass();
            break;
        case Op::kEndRenderPass:
            if (rp) end_subpass();
            rp = nullptr, fb = nullptr, empty_targets = false;
            break;
        case Op::kExecute:
        case Op::kWaitEvents: break; // handled by resume()
        }
    }
}

} // namespace

namespace vki {

struct QueueRun {
    Exec e;
    explicit QueueRun(VkDevice_T& d) : e(d) {}
};

bool queue_pump(VkQueue_T& q) {
    VkDevice_T& d = *q.dev;
    while (q.head < q.pending.size()) {
        Submission& s = *q.pending[q.head];
        if (!q.run && !s.next)
            for (Semaphore* w : s.wait) w->signaled = false;
        for (;;) {
            if (!q.run) {
                if (s.next == s.cbs.size()) break;
                if (void* m = host_alloc(d.a(), sizeof(QueueRun), VK_SYSTEM_ALLOCATION_SCOPE_COMMAND)) q.run = new (m) QueueRun(d);
                if (!q.run) {
                    d.cs.lost = true; // the command buffer cannot run
                    ++s.next;
                    continue;
                }
                q.run->e.start(*s.cbs[s.next++]);
            }
            if (!q.run->e.resume()) {
                // the host sees the results so far; what it writes meanwhile is uploaded when bound again
                if (!q.run->e.waiting) batch_end(d, nullptr);
                q.run->e.waiting = true;
                return false;
            }
            destroy(d.a(), q.run);
            q.run = nullptr;
        }
        if (!s.present.empty()) (void)present_items(d, s.present.data(), s.present.size());
        if (!s.cbs.empty() || (s.fence && !d.batches.empty())) batch_end(d, s.fence);
        else if (s.fence) s.fence->signaled = true;
        for (Semaphore* g : s.signal) g->signaled = true;
        destroy(d.a(), &s);
        q.pending[q.head++] = nullptr;
    }
    q.pending.clear(), q.head = 0;
    return true;
}

void queue_drop(VkQueue_T& q) {
    const VkAllocationCallbacks* a = q.dev->a();
    if (q.run) destroy(a, q.run), q.run = nullptr;
    for (size_t i = q.head; i < q.pending.size(); ++i) destroy(a, q.pending[i]);
    q.pending.reset(), q.head = 0;
}

} // namespace vki

namespace {

// Copies a batch; false when memory runs out.
bool queue_add(VkQueue_T& q, Submission* s) {
    if (!s) return false;
    if (s->cbs.failed() || s->wait.failed() || s->signal.failed() || s->present.failed() || !q.pending.push(s)) {
        destroy(q.dev->a(), s);
        return false;
    }
    return true;
}

} // namespace

// The batches are queued and run at once until a command buffer waits for an event the host sets later.
VKAPI_ATTR VkResult VKAPI_CALL vkQueueSubmit(VkQueue queue, uint32_t n, const VkSubmitInfo* subs, VkFence fence) {
    Guard g(queue->dev->lock);
    VkDevice_T& d = *queue->dev;
    const uint32_t errors = d.cs.errors;
    for (uint32_t i = 0; i < n || (!n && fence); ++i) {
        Submission* s = make<Submission>(d.a());
        if (s && n) {
            const VkSubmitInfo& si = subs[i];
            for (uint32_t k = 0; k < si.commandBufferCount; ++k) s->cbs.push(si.pCommandBuffers[k]);
            for (uint32_t k = 0; k < si.waitSemaphoreCount; ++k) s->wait.push(VKO(Semaphore, si.pWaitSemaphores[k]));
            for (uint32_t k = 0; k < si.signalSemaphoreCount; ++k) s->signal.push(VKO(Semaphore, si.pSignalSemaphores[k]));
        }
        if (s && (i + 1 >= n)) s->fence = VKO(Fence, fence);
        if (!queue_add(*queue, s)) return VK_ERROR_OUT_OF_HOST_MEMORY;
        if (!n) break;
    }
    queue_pump(*queue);
    const VkResult r = device_status(d, errors);
    if (r != VK_SUCCESS && fence) fence_abandon(d, VKO(Fence, fence)); // the application may destroy it now
    return r;
}

VKAPI_ATTR VkResult VKAPI_CALL vkQueuePresentKHR(VkQueue queue, const VkPresentInfoKHR* pi) {
    Guard g(queue->dev->lock);
    Submission* s = make<Submission>(queue->dev->a());
    if (s) {
        for (uint32_t i = 0; i < pi->waitSemaphoreCount; ++i) s->wait.push(VKO(Semaphore, pi->pWaitSemaphores[i]));
        for (uint32_t i = 0; i < pi->swapchainCount; ++i) s->present.push({VKO(Swapchain, pi->pSwapchains[i]), pi->pImageIndices[i]});
    }
    if (!queue_add(*queue, s)) return VK_ERROR_OUT_OF_HOST_MEMORY;
    VkDevice_T& d = *queue->dev;
    const uint32_t errors = d.cs.errors;
    const bool ran = queue_pump(*queue);
    const VkResult r = device_status(d, errors);
    if (pi->pResults)
        for (uint32_t i = 0; i < pi->swapchainCount; ++i) pi->pResults[i] = ran ? r : VK_SUCCESS;
    return r;
}

VKAPI_ATTR VkResult VKAPI_CALL vkQueueBindSparse(VkQueue queue, uint32_t n, const VkBindSparseInfo* info, VkFence fence) {
    Guard g(queue->dev->lock);
    // no sparse binding support: only the synchronization of the batches takes effect
    VkDevice_T& d = *queue->dev;
    const uint32_t errors = d.cs.errors;
    Submission* s = make<Submission>(d.a());
    for (uint32_t i = 0; s && i < n; ++i) {
        for (uint32_t k = 0; k < info[i].waitSemaphoreCount; ++k) s->wait.push(VKO(Semaphore, info[i].pWaitSemaphores[k]));
        for (uint32_t k = 0; k < info[i].signalSemaphoreCount; ++k) s->signal.push(VKO(Semaphore, info[i].pSignalSemaphores[k]));
    }
    if (s) s->fence = VKO(Fence, fence);
    if (!queue_add(*queue, s)) return VK_ERROR_OUT_OF_HOST_MEMORY;
    queue_pump(*queue);
    return device_status(d, errors);
}
