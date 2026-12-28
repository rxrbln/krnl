// vrtl: the VirtIO GPU without 3D: the guest's pictures in a window, with its keyboard and mouse
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_gpu.h"

#include "machine.h"

namespace vrtl {

using namespace hw;

VirtioGpu::VirtioGpu(Vm& vm, const char* title) : VirtioDevice(vm, {kVirtioPciVendor, kVirtioPciModern + kVirtioIdGpu, kVirtioIdGpu, 0x03, 0x80, 1}, kVgpuFeatEdid, kVgpuQueues), _window(_ring, title) {
    usr::ring_init(_ring);
}

VirtioGpu::~VirtioGpu() {
    __atomic_store_n(&_stopping, true, __ATOMIC_SEQ_CST);
    _work.signal();
    _thread.join();
}

void VirtioGpu::config_write(uint32_t at, uint32_t size, uint32_t v) {
    if (at == offsetof(VgpuConfig, events_clear) && size == 4u) {
        __atomic_and_fetch(&_config.events_read, ~v, __ATOMIC_RELAXED);
    }
}

// running() is false: the thread takes nothing more.
void VirtioGpu::reset() {
    Guard guard(_mutex);
    _resources.clear();
    _pixel_bytes = 0;
    _backing_entries = 0;
    _scanout = 0, _view = {}, _cursor = {};
    _last_cur_shown = false, _last_cur_y0 = _last_cur_y1 = 0;
    _dirty_y0 = ~0u, _dirty_y1 = 0;
    mark_dirty_all();
}

void VirtioGpu::mark_dirty(uint32_t y0, uint32_t y1) {
    _dirty = true;
    if (y0 < _dirty_y0) _dirty_y0 = y0;
    if (y1 > _dirty_y1) _dirty_y1 = y1;
}

bool VirtioGpu::take(uint32_t i, Chain& chain) {
    Guard guard(queue(i).mutex);
    return running() && queue(i).pop(_vm, chain);
}

void VirtioGpu::give(uint32_t i, const Chain& chain, size_t written) {
    Guard guard(queue(i).mutex);
    queue(i).push(_vm, chain, written);
    interrupt(i);
}

void VirtioGpu::work() {
    constexpr uint32_t kBatch = 16;
    Chain batch[kBatch];
    size_t batch_written[kBatch]{};
    while (!__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) {
        const uint32_t seen = _work.count();
        bool poll_events = false;
        uint64_t wait_ns = kNever;
        {
            Guard guard(_mutex);
            uint32_t ctrl_limit = 0, cursor_limit = 0;
            {
                Guard qg(queue(kVgpuControlQueue).mutex);
                ctrl_limit = queue(kVgpuControlQueue).size;
            }
            {
                Guard qg(queue(kVgpuCursorQueue).mutex);
                cursor_limit = queue(kVgpuCursorQueue).size;
            }
            bool ctrl_any = false;
            for (uint32_t total = 0; total < ctrl_limit;) {
                uint32_t n = 0;
                const uint32_t want = ctrl_limit - total < kBatch ? ctrl_limit - total : kBatch;
                {
                    Guard qg(queue(kVgpuControlQueue).mutex);
                    while (n < want && running() && queue(kVgpuControlQueue).pop(_vm, batch[n])) ++n;
                }
                if (!n) break;
                for (uint32_t k = 0; k < n; ++k) {
                    VgpuCtrlHdr request{}, header{};
                    size_t written = sizeof(header);
                    header.type = batch[k].get(0, request) ? control(batch[k], batch[k], written) : uint32_t{kVgpuRespErrUnspec};
                    if (request.flags & kVgpuFlagFence) header.flags = kVgpuFlagFence, header.fence_id = request.fence_id, header.ctx_id = request.ctx_id;
                    batch_written[k] = batch[k].put(0, header) ? written : 0;
                }
                {
                    Guard qg(queue(kVgpuControlQueue).mutex);
                    for (uint32_t k = 0; k < n; ++k) queue(kVgpuControlQueue).put(_vm, batch[k].head(), batch_written[k]);
                }
                ctrl_any = true;
                total += n;
                if (n < want) break;
            }
            if (ctrl_any) {
                Guard qg(queue(kVgpuControlQueue).mutex);
                queue(kVgpuControlQueue).publish(_vm);
                if (running()) interrupt(kVgpuControlQueue);
            }
            bool cursor_any = false;
            for (uint32_t total = 0; total < cursor_limit;) {
                uint32_t n = 0;
                const uint32_t want = cursor_limit - total < kBatch ? cursor_limit - total : kBatch;
                {
                    Guard qg(queue(kVgpuCursorQueue).mutex);
                    while (n < want && running() && queue(kVgpuCursorQueue).pop(_vm, batch[n])) ++n;
                }
                if (!n) break;
                for (uint32_t k = 0; k < n; ++k) cursor(batch[k]);
                {
                    Guard qg(queue(kVgpuCursorQueue).mutex);
                    for (uint32_t k = 0; k < n; ++k) queue(kVgpuCursorQueue).put(_vm, batch[k].head(), 0);
                }
                cursor_any = true;
                total += n;
                if (n < want) break;
            }
            if (cursor_any) {
                Guard qg(queue(kVgpuCursorQueue).mutex);
                queue(kVgpuCursorQueue).publish(_vm);
                if (running()) interrupt(kVgpuCursorQueue);
            }
            const uint64_t now = now_ns();
            if (now >= _next_frame) {
                if (_dirty) show();
                poll_events = true;
                _next_frame = now + kFrameNs;
            }
            if (_window.shown() || _dirty) wait_ns = now < _next_frame ? _next_frame - now : 0u;
            for (const uint32_t i : {uint32_t{kVgpuControlQueue}, uint32_t{kVgpuCursorQueue}}) {
                Guard queue_guard(queue(i).mutex);
                if (running() && queue(i).ask(_vm, true)) _work.signal();
            }
        }
        if (poll_events) events();
        if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) break;
        if (wait_ns > 0u) _work.wait(seen, wait_ns);
    }
}

// --- Requests ---

VirtioGpu::Resource* VirtioGpu::resource(uint32_t id) {
    const auto found = _resources.find(id);
    return found == _resources.end() ? nullptr : &found->second;
}

uint32_t VirtioGpu::control(const Chain& chain, Chain& answer, size_t& written) {
    VgpuCtrlHdr h{};
    (void)chain.get(0, h);
    switch (h.type) {
    case kVgpuCmdGetDisplayInfo: {
        VgpuRespDisplayInfo info{};
        info.pmodes[0] = {{0, 0, _disp_w, _disp_h}, 1, 0};
        written = sizeof(info);
        return answer.put(0, info) ? uint32_t{kVgpuRespOkDisplayInfo} : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdGetEdid: {
        VgpuGetEdid req{};
        if (!chain.get(0, req) || req.scanout != 0) return kVgpuRespErrParameter;
        VgpuRespEdid resp{};
        resp.size = 128;
        uint8_t* const ed = resp.edid;
        static constexpr uint8_t kHeader[8] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
        memcpy(ed, kHeader, 8);
        ed[8] = 0x5A, ed[9] = 0x52; // "VR" manufacturer ID
        ed[10] = 0x01, ed[11] = 0x00, ed[16] = 1, ed[17] = 36; // 2026
        ed[18] = 1, ed[19] = 4; // EDID 1.4
        ed[20] = 0xA5, ed[21] = 34, ed[22] = 27, ed[23] = 120, ed[24] = 0x06; // digital, preferred timing
        // Detailed Timing Descriptor #1 at byte 54 for _disp_w x _disp_h @ 60 Hz
        const uint32_t ha = _disp_w, va = _disp_h, hb = 160, vb = 32;
        const uint32_t pclk10k = ((ha + hb) * (va + vb) * 60u) / 10000u;
        ed[54] = static_cast<uint8_t>(pclk10k), ed[55] = static_cast<uint8_t>(pclk10k >> 8);
        ed[56] = static_cast<uint8_t>(ha), ed[57] = static_cast<uint8_t>(hb);
        ed[58] = static_cast<uint8_t>(((ha >> 8) & 0x0Fu) << 4 | ((hb >> 8) & 0x0Fu));
        ed[59] = static_cast<uint8_t>(va), ed[60] = static_cast<uint8_t>(vb);
        ed[61] = static_cast<uint8_t>(((va >> 8) & 0x0Fu) << 4 | ((vb >> 8) & 0x0Fu));
        ed[62] = 16, ed[63] = 32, ed[64] = 0x13, ed[66] = 80, ed[67] = 60, ed[71] = 0x1E;
        uint8_t sum = 0;
        for (uint32_t i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + ed[i]);
        ed[127] = static_cast<uint8_t>(-sum);
        written = sizeof(resp);
        return answer.put(0, resp) ? uint32_t{kVgpuRespOkEdid} : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdResourceCreate2d: {
        VgpuResourceCreate2d c{};
        return chain.get(0, c) ? create(c) : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdResourceUnref: {
        VgpuResourceUnref u{};
        if (!chain.get(0, u)) return kVgpuRespErrResource;
        const auto it = _resources.find(u.resource_id);
        if (it == _resources.end()) return kVgpuRespErrResource;
        const size_t bytes = it->second.pixels.size() * sizeof(uint32_t);
        const size_t backing_n = it->second.backing.size();
        _pixel_bytes = _pixel_bytes >= bytes ? _pixel_bytes - bytes : 0;
        _backing_entries = _backing_entries >= backing_n ? _backing_entries - backing_n : 0;
        _resources.erase(it);
        if (_scanout == u.resource_id) _scanout = 0, mark_dirty_all();
        return kVgpuRespOkNoData;
    }
    case kVgpuCmdSetScanout: {
        VgpuSetScanout s{};
        return chain.get(0, s) ? set_scanout(s) : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdResourceFlush: {
        VgpuResourceFlush f{};
        if (!chain.get(0, f) || !resource(f.resource_id)) return kVgpuRespErrResource;
        if (f.resource_id == _scanout && f.r.width && f.r.height) {
            const uint64_t fx0 = f.r.x, fx1 = fx0 + f.r.width;
            const uint64_t vx0 = _view.x, vx1 = vx0 + _view.width;
            if (fx0 < vx1 && fx1 > vx0) {
                const uint64_t fy0 = f.r.y;
                const uint64_t fy1 = fy0 + f.r.height;
                const uint64_t view_y = _view.y;
                const uint64_t vy0 = fy0 > view_y ? fy0 - view_y : 0u;
                const uint64_t vy1 = fy1 > view_y ? fy1 - view_y : 0u;
                const uint32_t cy0 = vy0 < _view.height ? static_cast<uint32_t>(vy0) : _view.height;
                const uint32_t cy1 = vy1 < _view.height ? static_cast<uint32_t>(vy1) : _view.height;
                if (cy0 < cy1) mark_dirty(cy0, cy1);
            }
        }
        return kVgpuRespOkNoData;
    }
    case kVgpuCmdTransferToHost2d: {
        VgpuTransferToHost2d t{};
        return chain.get(0, t) ? transfer(t) : uint32_t{kVgpuRespErrUnspec};
    }
    case kVgpuCmdResourceAttachBack: return attach(chain);
    case kVgpuCmdResourceDetachBack: {
        VgpuResourceUnref d{};
        Resource* const r = chain.get(0, d) ? resource(d.resource_id) : nullptr;
        if (!r) return kVgpuRespErrResource;
        _backing_entries = _backing_entries >= r->backing.size() ? _backing_entries - r->backing.size() : 0;
        r->backing.clear();
        return kVgpuRespOkNoData;
    }
    default: return kVgpuRespErrUnspec;
    }
}

uint32_t VirtioGpu::create(const VgpuResourceCreate2d& c) {
    switch (c.format) {
    case kVgpuFmtB8G8R8A8Unorm2d: case kVgpuFmtB8G8R8X8Unorm2d: case kVgpuFmtA8R8G8B8Unorm2d: case kVgpuFmtX8R8G8B8Unorm2d:
    case kVgpuFmtR8G8B8A8Unorm2d: case kVgpuFmtX8B8G8R8Unorm2d: case kVgpuFmtA8B8G8R8Unorm2d: case kVgpuFmtR8G8B8X8Unorm2d: break;
    default: return kVgpuRespErrParameter;
    }
    if (!c.resource_id || resource(c.resource_id)) return kVgpuRespErrResource;
    if (!c.width || !c.height || c.width > kMaxSide || c.height > kMaxSide) return kVgpuRespErrParameter;
    const size_t pixels = size_t{c.width} * c.height;
    const size_t bytes = pixels * sizeof(uint32_t);
    if (_resources.size() >= kMaxResources || bytes > kMaxPixelBytes - _pixel_bytes) return kVgpuRespErrOutOfMemory;
    Resource& r = _resources[c.resource_id];
    r.format = c.format, r.width = c.width, r.height = c.height;
    r.pixels.assign(pixels, 0);
    _pixel_bytes += bytes;
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::attach(const Chain& chain) {
    constexpr uint32_t kMostEntries = 16384;
    VgpuResourceAttachBacking a{};
    const size_t head = offsetof(VgpuResourceAttachBacking, entry);
    if (chain.read(0, &a, head) != head) return kVgpuRespErrUnspec;
    Resource* const r = resource(a.resource_id);
    if (!r) return kVgpuRespErrResource;
    if (a.nr_entries > kMostEntries) return kVgpuRespErrParameter;
    const size_t other_entries = _backing_entries >= r->backing.size() ? _backing_entries - r->backing.size() : 0;
    if (a.nr_entries > kMaxBackingEntries - other_entries) return kVgpuRespErrOutOfMemory;
    const size_t bytes = size_t{a.nr_entries} * sizeof(VgpuMemEntry);
    if (chain.readable() < head || bytes > chain.readable() - head) return kVgpuRespErrUnspec;
    std::vector<VgpuMemEntry> next(a.nr_entries);
    if (chain.read(head, next.data(), bytes) != bytes) return kVgpuRespErrUnspec;
    _backing_entries = other_entries + next.size();
    r->backing.swap(next);
    return kVgpuRespOkNoData;
}

// Convert a row (or contiguous pixel block) of guest pixels in `format` in-place to 0xAARRGGBB.
static void convert_row(uint32_t* row, size_t count, uint32_t format) {
    switch (format) {
    case kVgpuFmtB8G8R8A8Unorm2d: return;
    case kVgpuFmtB8G8R8X8Unorm2d: {
        size_t x = 0;
        if ((reinterpret_cast<uintptr_t>(row) & 7u) != 0u && x < count) row[x++] |= 0xFF000000u;
        uint64_t* const row64 = reinterpret_cast<uint64_t*>(row + x);
        const size_t pairs = (count - x) / 2u;
        for (size_t i = 0; i < pairs; ++i) row64[i] |= 0xFF000000FF000000ull;
        x += pairs * 2u;
        if (x < count) row[x] |= 0xFF000000u;
        return;
    }
    case kVgpuFmtA8R8G8B8Unorm2d:
        for (size_t x = 0; x < count; ++x) row[x] = __builtin_bswap32(row[x]);
        return;
    case kVgpuFmtX8R8G8B8Unorm2d:
        for (size_t x = 0; x < count; ++x) row[x] = __builtin_bswap32(row[x]) | 0xFF000000u;
        return;
    case kVgpuFmtR8G8B8A8Unorm2d:
        for (size_t x = 0; x < count; ++x) {
            const uint32_t v = row[x];
            row[x] = (v & 0xFF00FF00u) | (v >> 16 & 0xFFu) | (v & 0xFFu) << 16;
        }
        return;
    case kVgpuFmtR8G8B8X8Unorm2d:
        for (size_t x = 0; x < count; ++x) {
            const uint32_t v = row[x];
            row[x] = (v & 0x0000FF00u) | (v >> 16 & 0xFFu) | (v & 0xFFu) << 16 | 0xFF000000u;
        }
        return;
    case kVgpuFmtA8B8G8R8Unorm2d:
        for (size_t x = 0; x < count; ++x) {
            const uint32_t v = row[x];
            row[x] = v >> 8 | v << 24;
        }
        return;
    default: // X8B8G8R8
        for (size_t x = 0; x < count; ++x) row[x] = row[x] >> 8 | 0xFF000000u;
        return;
    }
}

uint32_t VirtioGpu::transfer(const VgpuTransferToHost2d& t) {
    Resource* const r = resource(t.resource_id);
    if (!r) return kVgpuRespErrResource;
    if (t.r.x > r->width || t.r.width > r->width - t.r.x || t.r.y > r->height || t.r.height > r->height - t.r.y) return kVgpuRespErrParameter;
    if (!t.r.height || !t.r.width) return kVgpuRespOkNoData;
    const uint64_t stride = uint64_t{r->width} * 4u, row_bytes = uint64_t{t.r.width} * 4u, gap = stride - row_bytes;
    size_t bi = 0;
    uint64_t boff = 0;
    auto advance = [&](uint64_t skip) -> bool {
        while (bi < r->backing.size()) {
            const uint64_t rem = r->backing[bi].length - boff;
            if (skip < rem) {
                boff += skip;
                return true;
            }
            skip -= rem;
            boff = 0;
            ++bi;
        }
        return skip == 0u;
    };
    if (!advance(t.offset)) return kVgpuRespErrUnspec;
    const uint32_t fmt = r->format;
    auto copy_bytes = [&](uint8_t* out, size_t left) -> bool {
        while (left) {
            if (bi >= r->backing.size()) return false;
            const VgpuMemEntry& e = r->backing[bi];
            if (e.length == 0u) {
                ++bi;
                continue;
            }
            const size_t avail = static_cast<size_t>(e.length - boff);
            const size_t part = avail < left ? avail : left;
            if (boff > ~uint64_t{0} - e.addr) return false;
            const uint8_t* const from = _vm.at(e.addr + boff, part);
            if (!from) return false;
            memcpy(out, from, part);
            out += part, left -= part, boff += part;
            if (boff == e.length) boff = 0, ++bi;
        }
        return true;
    };
    // Full-width contiguous fast path: copy all rows in one scatter walk and convert once.
    if (gap == 0u) {
        uint32_t* const dst = &r->pixels[size_t{t.r.y} * r->width];
        const size_t total_pixels = size_t{t.r.width} * t.r.height;
        if (!copy_bytes(reinterpret_cast<uint8_t*>(dst), total_pixels * sizeof(uint32_t))) return kVgpuRespErrUnspec;
        if (fmt != kVgpuFmtB8G8R8A8Unorm2d) convert_row(dst, total_pixels, fmt);
        return kVgpuRespOkNoData;
    }
    // Single-backing-extent fast path for sub-rectangle transfers: one _vm.at() for all rows.
    while (bi < r->backing.size() && r->backing[bi].length == 0u) ++bi;
    const uint64_t span = uint64_t{t.r.height - 1u} * stride + row_bytes;
    if (bi < r->backing.size() && span <= r->backing[bi].length - boff && boff <= ~uint64_t{0} - r->backing[bi].addr) {
        const uint8_t* const src_base = _vm.at(r->backing[bi].addr + boff, span);
        if (src_base) {
            for (uint32_t y = 0; y < t.r.height; ++y) {
                uint32_t* const row = &r->pixels[size_t{t.r.y + y} * r->width + t.r.x];
                memcpy(row, src_base + size_t{y} * static_cast<size_t>(stride), static_cast<size_t>(row_bytes));
                if (fmt != kVgpuFmtB8G8R8A8Unorm2d) convert_row(row, t.r.width, fmt);
            }
            return kVgpuRespOkNoData;
        }
    }
    for (uint32_t y = 0; y < t.r.height; ++y) {
        uint32_t* const row = &r->pixels[size_t{t.r.y + y} * r->width + t.r.x];
        if (!copy_bytes(reinterpret_cast<uint8_t*>(row), static_cast<size_t>(row_bytes))) return kVgpuRespErrUnspec;
        if (fmt != kVgpuFmtB8G8R8A8Unorm2d) convert_row(row, t.r.width, fmt);
        if (y + 1u < t.r.height && !advance(gap)) return kVgpuRespErrUnspec;
    }
    return kVgpuRespOkNoData;
}

uint32_t VirtioGpu::set_scanout(const VgpuSetScanout& s) {
    if (s.scanout_id) return kVgpuRespErrScanout;
    if (!s.resource_id) return _scanout = 0, mark_dirty_all(), kVgpuRespOkNoData;
    const Resource* const r = resource(s.resource_id);
    if (!r) return kVgpuRespErrResource;
    if (!s.r.width || !s.r.height || s.r.x > r->width || s.r.width > r->width - s.r.x || s.r.y > r->height || s.r.height > r->height - s.r.y) return kVgpuRespErrParameter;
    _scanout = s.resource_id, _view = s.r;
    mark_dirty_all();
    return kVgpuRespOkNoData;
}

void VirtioGpu::cursor(const Chain& chain) {
    VgpuUpdateCursor c{};
    if (!chain.get(0, c) || c.pos.scanout_id) return;
    if (c.hdr.type != kVgpuCmdUpdateCursor && c.hdr.type != kVgpuCmdMoveCursor) return;
    if (_last_cur_shown && _last_cur_y0 < _last_cur_y1) mark_dirty(_last_cur_y0, _last_cur_y1);
    _cursor.x = c.pos.x, _cursor.y = c.pos.y;
    if (c.hdr.type == kVgpuCmdUpdateCursor) {
        const Resource* const r = resource(c.resource_id);
        _cursor.shown = r && r->width == kVgpuCursorSize && r->height == kVgpuCursorSize;
        if (_cursor.shown) _cursor.pixels = r->pixels, _cursor.hot_x = c.hot_x, _cursor.hot_y = c.hot_y;
    }
    if (_cursor.shown) {
        const int64_t top = static_cast<int64_t>(_cursor.y) - static_cast<int64_t>(_cursor.hot_y);
        const int64_t bot = top + static_cast<int64_t>(kVgpuCursorSize);
        const uint32_t cy0 = top <= 0 ? 0u : (top < _view.height ? static_cast<uint32_t>(top) : _view.height);
        const uint32_t cy1 = bot <= 0 ? 0u : (bot < _view.height ? static_cast<uint32_t>(bot) : _view.height);
        if (cy0 < cy1) mark_dirty(cy0, cy1);
    }
}

// --- The window ---

void VirtioGpu::show() {
    _dirty = false;
    const bool full = _dirty_all;
    uint32_t y0 = full ? 0u : _dirty_y0, y1 = full ? _view.height : _dirty_y1;
    _dirty_all = false, _dirty_y0 = ~0u, _dirty_y1 = 0;
    const Resource* const r = resource(_scanout);
    if (!r) {
        if (_window.shown()) _window.hide();
        _last_cur_shown = false, _last_cur_y0 = _last_cur_y1 = 0;
        return;
    }
    Picture& p = _picture;
    const bool resized = p.width != _view.width || p.height != _view.height || p.pixels.size() != size_t{_view.width} * _view.height;
    p.width = _view.width, p.height = _view.height, p.sx = p.sy = 1;
    if (resized) p.pixels.resize(size_t{p.width} * p.height), y0 = 0, y1 = p.height;
    if (y1 > p.height) y1 = p.height;
    if (y0 >= y1) return;
    _last_cur_shown = _cursor.shown;
    if (_cursor.shown) {
        const int64_t top = static_cast<int64_t>(_cursor.y) - static_cast<int64_t>(_cursor.hot_y);
        const int64_t bot = top + static_cast<int64_t>(kVgpuCursorSize);
        _last_cur_y0 = top <= 0 ? 0u : (top < p.height ? static_cast<uint32_t>(top) : p.height);
        _last_cur_y1 = bot <= 0 ? 0u : (bot < p.height ? static_cast<uint32_t>(bot) : p.height);
    } else {
        _last_cur_y0 = _last_cur_y1 = 0;
    }
    if (_view.x == 0 && p.width == r->width) {
        memcpy(&p.pixels[size_t{y0} * p.width], &r->pixels[size_t{_view.y + y0} * r->width], size_t{p.width} * (y1 - y0) * sizeof(uint32_t));
    } else {
        for (uint32_t y = y0; y < y1; ++y)
            memcpy(&p.pixels[size_t{y} * p.width], &r->pixels[size_t{_view.y + y} * r->width + _view.x], size_t{p.width} * sizeof(uint32_t));
    }
    // Composite only cursor rows intersecting [y0, y1); rows outside [y0, y1) keep their already-composited pixels.
    for (uint32_t y = 0; _cursor.shown && y < kVgpuCursorSize; ++y) {
        const int64_t at_y = static_cast<int64_t>(_cursor.y) - static_cast<int64_t>(_cursor.hot_y) + static_cast<int64_t>(y);
        if (at_y < static_cast<int64_t>(y0) || at_y >= static_cast<int64_t>(y1)) continue;
        for (uint32_t x = 0; x < kVgpuCursorSize; ++x) {
            const int64_t at_x = static_cast<int64_t>(_cursor.x) - static_cast<int64_t>(_cursor.hot_x) + static_cast<int64_t>(x);
            if (at_x < 0 || at_x >= static_cast<int64_t>(p.width)) continue;
            const uint32_t c = _cursor.pixels[size_t{y} * kVgpuCursorSize + x], alpha = c >> 24;
            if (!alpha) continue;
            uint32_t& to = p.pixels[size_t{static_cast<uint32_t>(at_y)} * p.width + static_cast<uint32_t>(at_x)];
            if (alpha == 255u) {
                to = c & 0xFFFFFFu;
                continue;
            }
            const uint32_t inv = 255u - alpha;
            const uint32_t rb = ((((c & 0x00FF00FFu) * alpha + (to & 0x00FF00FFu) * inv + 0x00800080u) >> 8) & 0x00FF00FFu);
            const uint32_t g = ((((c & 0x0000FF00u) * alpha + (to & 0x0000FF00u) * inv + 0x00008000u) >> 8) & 0x0000FF00u);
            to = rb | g;
        }
    }
    (void)_window.show(p, true, y0, y1);
}

void VirtioGpu::events() {
    constexpr uint16_t kInputRelWheel = 8;
    _window.events([this](const abi::WmEvent& e) {
        if (e.type == Window::kEvWheel) {
            if (_input && e.a) _input->send(kInputRel, kInputRelWheel, static_cast<uint32_t>(e.a));
            return;
        }
        switch (static_cast<abi::WmEvType>(e.type)) {
        case abi::WmEvType::kClose:
            if (_machine) _machine->stop(Machine::Stop::kQuit);
            else if (_board) _board->stop(Stop::kQuit);
            break;
        case abi::WmEvType::kKey:
            if (_input && e.a > 0) _input->send(kInputKey, static_cast<uint16_t>(e.a), e.b ? 1 : 0);
            break;
        case abi::WmEvType::kPointerMove: {
            const int32_t now[2] = {e.a, e.b};
            if (_input) {
                const uint32_t w = _picture.width ? _picture.width : _disp_w, h = _picture.height ? _picture.height : _disp_h;
                const uint32_t cx = now[0] < 0 ? 0u : static_cast<uint32_t>(now[0]) >= w ? w - 1u : static_cast<uint32_t>(now[0]);
                const uint32_t cy = now[1] < 0 ? 0u : static_cast<uint32_t>(now[1]) >= h ? h - 1u : static_cast<uint32_t>(now[1]);
                _input->send_abs(w > 1u ? cx * 32767u / (w - 1u) : 0u, h > 1u ? cy * 32767u / (h - 1u) : 0u);
            }
            _pointer[0] = now[0], _pointer[1] = now[1];
            break;
        }
        case abi::WmEvType::kResize: {
            if (e.a >= 64 && e.b >= 64 && static_cast<uint32_t>(e.a) <= kMaxSide && static_cast<uint32_t>(e.b) <= kMaxSide) {
                bool changed = false;
                {
                    Guard guard(_mutex);
                    if (static_cast<uint32_t>(e.a) != _disp_w || static_cast<uint32_t>(e.b) != _disp_h) {
                        _disp_w = static_cast<uint32_t>(e.a), _disp_h = static_cast<uint32_t>(e.b);
                        __atomic_or_fetch(&_config.events_read, 1u, __ATOMIC_RELEASE); // VIRTIO_GPU_EVENT_DISPLAY
                        changed = true;
                    }
                }
                if (changed) config_changed();
            }
            break;
        }
        case abi::WmEvType::kPointerBtn:
            if (_input && e.a >= 0 && e.a < 3) _input->send(kInputKey, static_cast<uint16_t>(kInputButtonLeft + e.a), e.b ? 1 : 0);
            break;
        default: break;
        }
    });
}

} // namespace vrtl
