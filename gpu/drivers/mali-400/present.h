// Utgard retained color windows and pixel processor copies to fixed scanout
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

// Rebind only while the engines are idle. The first five windows are
// command storage, heap, color and depth staging and retained depth.
constexpr uint32_t kTileAperture = DepthCache::kAperture + kDmaSize;
constexpr uint32_t kScreenAperture = kTileAperture + kDmaSize;
constexpr uint32_t kScreenBytes = kGpuVa + (1u << 22) - kScreenAperture;
static_assert(kScreenAperture < kGpuVa + (1u << 22));

uint64_t color_readbacks;
bool partial_height;

struct ColorWindow {
    uint8_t* cpu;
    uint32_t physical;
    P::Rect box;

    void map(Job& job) const {
        for (unsigned off = 0; off < kDmaSize; off += kPageBytes)
            job.table[(kTileAperture - kGpuVa + off) / kPageBytes] = cpu_to_le32((physical + off) | 7u);
    }
};

// Keep both back buffers across swaps. A clear needs only its packed
// color until a host access requires a linear image.
struct ColorTarget {
    P::Surface surface;
    P::Rect region;
    uint32_t rgba, bgra;
    gpu::Vec<ColorWindow> slots;
    unsigned count;
    bool preserve = false, linear = false;

    void discard() {
        surface = {};
        count = 0;
        linear = preserve = false;
    }

    void store() {
        const auto pixel = gpu::splat(cpu_to_le32(bgra));
        for (unsigned y = 0; !preserve && y < region.h; ++y) {
            auto* row = raster32::at(surface, region.x, region.y + y);
            for (unsigned x = 0; x < region.w; x += 4) __builtin_memcpy(row + 4 * x, &pixel, 16);
        }
        for (unsigned i = 0; i < count; ++i) {
            const auto& slot = slots[i];
            const auto& r = slot.box;
            for (unsigned y = 0; y < r.h; ++y)
                copy_span(raster32::at(surface, r.x, r.y + y), slot.cpu + y * r.w * 4, r.w * 4);
            ++color_readbacks;
        }
        discard();
    }

    bool bind(Commands& cmd, const P::Rect& box, bool& reuse) {
        for (unsigned i = 0; i < count; ++i) {
            auto& slot = slots[i];
            if (slot.box.x != box.x || slot.box.y != box.y) continue;
            slot.map(cmd.j);
            cmd.color_va = kTileAperture;
            cmd.color_pitch = box.w * 4;
            reuse = true;
            return true;
        }
        if (count == slots.size() && !slots.push({})) return false;
        auto& slot = slots[count];
        if (!slot.cpu) {
            uint64_t pa = 0, va = 0;
            if (!Mali400::allocate_window(*cmd.gpu.io, pa, va)) return false;
            slot.cpu = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
            slot.physical = uint32_t(pa);
        }
        slot.box = box;
        if (preserve) {
            for (unsigned y = 0; y < box.h; ++y)
                copy_span(slot.cpu + y * box.w * 4, raster32::at(surface, box.x, box.y + y), box.w * 4);
        }
        slot.map(cmd.j);
        cmd.color_va = kTileAperture;
        cmd.color_pitch = box.w * 4;
        return true;
    }
};

ColorTarget colors[2]{};

void resolve_colors(uintptr_t start, uint64_t bytes) {
    for (auto& t : colors) if (overlaps(t.surface.mem, start, bytes)) t.store();
}

void discard_colors(uintptr_t start, uint64_t bytes) {
    for (auto& t : colors) if (overlaps(t.surface.mem, start, bytes)) t.discard();
}

void prepare_color_clear(const P::State& st, const P::Clear& op, const P::Rect& r) {
    if (!(op.mask & abi::kPipeClearColor)) return;
    for (unsigned i = 0; i < st.ncolor; ++i) {
        const auto& c = st.color[i];
        for (auto& t : colors) {
            if (!overlaps(t.surface.mem, c.mem.vram, c.mem.size)) continue;
            if (RenderPass::same(t.surface, c) && contains(r, t.region) &&
                ((op.mask & abi::kPipeClearNoMasks) || st.blend[i].color_mask == 15))
                t.discard();
            else t.store();
        }
    }
}

// PP writeback covers complete tile rows. A short last row can be
// copied as a full tile high strip ending at the same bottom edge. Its
// level-zero texture address must still be 256-byte aligned.
bool can_copy_height(const P::Rect& r) {
    if (!(r.h % kTileSize)) return true;
    const unsigned tail = r.h % kWindow;
    return partial_height && tail >= kTileSize && !((tail - kTileSize) * r.w * 4 % 256);
}

bool defer_color(FbDev* display, const P::Surface& c, const P::Clear& clear) {
    uint8_t pixel[16];
    const auto& r = color_clear.region;
    if (!raster32::valid_surface(c) || !display->fb_dma || c.fmt != abi::PipeFmt::kB8G8R8A8Unorm ||
        c.width > 2048 || c.height > 1280 || c.mem.size <= kPageBytes ||
        overlaps(c.mem, reinterpret_cast<uintptr_t>(display->pixels), display->fb_bytes) ||
        r.w % kTileSize || !can_copy_height(r) || !gpu::sw::sw_pack_clear(c.fmt, clear, pixel)) return false;

    // A third target can use the ordinary staging path without displacing
    // either pending image or consuming further DMA memory.
    for (auto& t : colors) {
        if (t.surface.valid()) continue;
        t.surface = c;
        t.region = r;
        t.rgba = color_clear.rgba;
        t.bgra = abi::rd_le32(pixel);
        return true;
    }
    return false;
}

ColorTarget* retain_color(const P::Surface& c, bool cleared, const P::Rect* clip) {
    for (auto& t : colors) {
        if (!overlaps(t.surface.mem, c.mem.vram, c.mem.size)) continue;
        if (RenderPass::same(t.surface, c) && ((cleared && !t.count) ||
            (clip && (t.linear || contains(*clip, t.region)) && contains(t.region, *clip)))) return &t;
        t.store();
    }
    // A partial update can start from a linear host image. Import each
    // window only once and preserve the rest of the host image on resolve.
    if (clip && clip->w % kTileSize == 0 && clip->h % kTileSize == 0 &&
        clip->w <= 2048 && clip->h <= 1280 && c.fmt == abi::PipeFmt::kB8G8R8A8Unorm &&
        clip->x + clip->w <= c.width && clip->y + clip->h <= c.height) {
        for (auto& t : colors) {
            if (t.surface.valid()) continue;
            t.surface = c;
            t.region = *clip;
            t.preserve = true;
            return &t;
        }
    }
    return nullptr;
}

// Only a prevalidated scanout DMA range may be aliased here. Map one
// horizontal strip write-only, reusing its PTEs for all its windows.
struct ScreenMap {
    Mali400& gpu;
    uint32_t bytes = 0;

    uint32_t map(uint32_t dst, uint32_t pitch, uint32_t w, uint32_t h) {
        const uint32_t page = dst & ~(kPageBytes - 1);
        if (!w || !h || w > pitch / 4) return 0;
        const uint64_t size = dst - page + uint64_t{h - 1} * pitch + w * 4;
        if (size > kScreenBytes || size > (uint64_t{1} << 32) - page) return 0;
        auto* entries = gpu.job->table + (kScreenAperture - kGpuVa) / kPageBytes;
        unsigned off = 0;
        for (; off < size; off += kPageBytes) entries[off / kPageBytes] = cpu_to_le32((page + off) | 5u);
        for (; off < bytes; off += kPageBytes) entries[off / kPageBytes] = 0;
        bytes = uint32_t(size);
        return kScreenAperture + (dst - page);
    }

    ~ScreenMap() {
        auto* entries = gpu.job->table + (kScreenAperture - kGpuVa) / kPageBytes;
        for (unsigned off = 0; off < bytes; off += kPageBytes) entries[off / kPageBytes] = 0;
    }
};

// The PLBU sees identical geometry and state addresses across equally
// sized copies. Only the source and destination translations change.
struct CopyBatch {
    Mali400::Batch jobs;
    uint32_t width = 0, height = 0;
    unsigned textures = 0;
};

bool copy_rows(CopyBatch& batch, uint32_t dst, uint32_t pitch, uint32_t w, uint32_t h,
               uint32_t clear, const ColorWindow* left, const ColorWindow* right, uint32_t first) {
    Commands cmd{batch.jobs.gpu};
    cmd.color_va = dst;
    cmd.color_pitch = pitch;
    cmd.begin(w, h);
    const unsigned width = w > kWindow ? kWindow : w;
    if (left) {
        left->map(cmd.j);
        cmd.reload(width, h, false, false, kTileAperture + first * width * 4);
    }
    if (right) {
        // Depth is idle during present. Its aperture can hold another
        // private source window for the lifetime of this copy.
        constexpr uint32_t va = DepthCache::kAperture;
        for (unsigned off = 0; off < kDmaSize; off += kPageBytes)
            cmd.j.table[(va - kGpuVa + off) / kPageBytes] = cpu_to_le32((right->physical + off) | 3u);
        cmd.reload(width, h, false, false, va + first * width * 4, width);
    }
    const unsigned textures = unsigned(left != nullptr) | (unsigned(right != nullptr) << 1);
    cmd.reuse_bins = batch.width == w && batch.height == h && batch.textures == textures;
    batch.width = w;
    batch.height = h;
    batch.textures = textures;
    return cmd.run(w, h, false, false, clear, &batch.jobs);
}

bool copy_window(CopyBatch& batch, uint32_t dst, uint32_t pitch, uint32_t w, uint32_t h,
                 uint32_t clear, const ColorWindow* src, const ColorWindow* right = nullptr) {
    const unsigned rows = h - h % kTileSize;
    if (!rows || !copy_rows(batch, dst, pitch, w, rows, clear, src, right, 0)) return false;
    if (rows == h) return true;
    // Overwrite only identical pixels inside this window. Never map or
    // write even one extra row beyond the requested scanout rectangle.
    const unsigned first = h - kTileSize;
    return copy_rows(batch, dst + first * pitch, pitch, w, kTileSize, clear, src, right, first);
}

bool copy_window(Mali400& gpu, uint32_t dst, uint32_t pitch, uint32_t w, uint32_t h,
                 uint32_t clear, const ColorWindow* src) {
    ScreenMap screen{gpu};
    CopyBatch batch{{gpu}};
    const uint32_t va = screen.map(dst, pitch, w, h);
    return va && copy_window(batch, va, pitch, w, h, clear, src) && batch.jobs.finish();
}

using WindowFrames = fb::WindowMailbox<copy_span, dma_barrier>;
static WindowFrames frames;
static bool release_present(FbDev*);

static bool can_seed_frames(const FbDev& d, const P::Rect& r) {
    // A full-screen write already covers both spares before use. A
    // short last strip needs room to back up to a full tile. All source
    // rows must be aligned for an unnormalized texture reload.
    return (r.w != d.width || r.h != d.height) && d.width && d.width <= 2048 &&
        !(d.width % 64) && d.pitch == d.width * 4 && d.height >= kWindow &&
        !(d.scanout_dma % kPageBytes) && !(d.scanout_span % kPageBytes);
}

// Copy the inherited desktop to both window buffers with one texture
// fetch. Use only the display aperture, leaving color and depth intact.
static bool seed_frames(FbDev* d) {
    constexpr unsigned base = FrameMap::kDisplayVa, span = 2u << 20;
    const unsigned pitch = d->pitch;
    static_assert(kWindow * 2048 * 4 <= span);
    bool ok = true;
    for (unsigned row = 0; row < d->height; row += kWindow) {
        const unsigned left = d->height - row;
        const unsigned h = left >= kWindow ? kWindow : (left + 15) & ~15u;
        // A short final strip overlaps its predecessor by at most 15 rows.
        const unsigned y = left >= kWindow ? row : d->height - h;
        const unsigned off = y * pitch, delta = off % kPageBytes, page = off - delta;
        const unsigned bytes = delta + h * pitch;
        frame_map.map(base, d->fb_dma + page, bytes, 3);
        frame_map.map(base + span, d->scanout_dma + page, bytes, 5);
        frame_map.map(base + 2 * span, d->scanout_dma + d->scanout_span + page, bytes, 5);
        Commands cmd{device};
        frame_map.begin(cmd, {0, 0, d->width, h});
        cmd.reload(d->width, h, false, false, base + delta);
        cmd.color_va = base + span + delta;
        cmd.mirror = base + 2 * span + delta;
        cmd.color_pitch = cmd.mirror_pitch = pitch;
        ok = cmd.run(d->width, h, false, false);
        if (!ok) break;
    }
    frame_map.unmap(base, 3 * span);
    return ok;
}

static Result show_tiles(FbDev* display, uintptr_t start, uint32_t pitch, const P::Rect& r, bool post) {
    if (!finish_present(display, true) || !frames.submit(display, false)) return Result::kFailed;

    if (frames.active() && (!post || !frames.matches(r)) && !release_present(display)) return Result::kFailed;
    const uint64_t addr = display->fb_dma;
    const uint64_t bytes = uint64_t{display->pitch} * display->height;
    const bool valid = device.ready && addr && display->bpp == 32 && !(display->pitch % 8) && !(addr % kPageBytes) &&
        bytes <= display->fb_bytes && bytes <= (uint64_t{1} << 32) && addr <= (uint64_t{1} << 32) - bytes &&
        r.w && r.h && !(r.x % kTileSize) && r.y + uint64_t(r.h) <= display->height &&
        r.x + uint64_t(r.w) <= display->pitch / 4;
    const bool linear = valid && bytes <= (8u << 20);
    Writeback copy{start, pitch, r, false, post};
    if (!flush_pass(display, false, linear ? &copy : nullptr)) return Result::kFailed;
    if (copy.done) return Result::kSubmitted;
    if (!valid || uint64_t{display->pitch} * kWindow + kPageBytes > kScreenBytes) return Result::kDeclined;
    for (const auto& t : colors) {
        if (!t.surface.valid() || start != t.surface.mem.vram || pitch != t.surface.pitch ||
            r.x != t.region.x || r.y != t.region.y || r.w != t.region.w || r.h != t.region.h) continue;
        if (t.linear && t.count) {
            if (!linear || !frame_map.ensure(device)) return Result::kDeclined;
            for (unsigned i = 0; i < t.count; ++i) {
                const auto& slot = t.slots[i];
                frame_map.map(FrameMap::kColorVa + (slot.box.y - r.y) * r.w * 4,
                              slot.physical, slot.box.h * r.w * 4);
            }
            frame_map.map(FrameMap::kDisplayVa, uint32_t(frames.address(display)), unsigned(bytes), 5);
            Commands cmd{device};
            if (copy_plan.matches(r)) copy_plan.reuse(cmd);
            else {
                frame_map.begin(cmd, r);
                cmd.reload(r.w, r.h, false, false, FrameMap::kColorVa);
            }
            cmd.color_va = FrameMap::kDisplayVa + r.y * display->pitch + r.x * 4;
            cmd.color_pitch = display->pitch;
            const auto t0 = usr::clock_us(*device.io);
            // A sparse frame needs a copy of the whole retained image.
            // Keep the source and display mappings until the PP retires.
            Mali400::Batch jobs{device};
            cmd.post = post && frames.active() && spare.table_pa;
            const bool ok = cmd.run(r.w, r.h, false, false, 0, cmd.post ? &jobs : nullptr);
            device.present_us += usr::clock_us(*device.io) - t0;
            if (ok && jobs.pending_pp) {
                if (post_pixels(display, jobs, true, t.surface.mem, {})) return Result::kSubmitted;
                frame_map.unmap(FrameMap::kDisplayVa, unsigned(bytes));
                display->hw_info = "mali400-present-failed";
                device.ready = false;
                return Result::kFailed;
            }
            frame_map.unmap(FrameMap::kDisplayVa, unsigned(bytes));
            if (!ok) {
                display->hw_info = "mali400-present-failed";
                device.ready = false;
                return Result::kFailed;
            }
            return frames.show(display) ? Result::kSubmitted : Result::kFailed;
        }
        if (!release_present(display)) return Result::kFailed;
        if (t.preserve && t.count != ((r.w + kWindow - 1) / kWindow) * ((r.h + kWindow - 1) / kWindow))
            return Result::kDeclined;
        ScreenMap screen{device};
        CopyBatch batch{{device}};
        // Every back-buffer window is either a PP render or the original
        // clear. Restore that clear even where the new image has no geometry.
        for (unsigned y = 0; y < r.h; y += kWindow) {
            const unsigned h = r.h - y < kWindow ? r.h - y : kWindow;
            const uint32_t dst = uint32_t(addr) + (r.y + y) * display->pitch + r.x * 4;
            const uint32_t va = screen.map(dst, display->pitch, r.w, h);
            for (unsigned x = 0; x < r.w;) {
                const unsigned left = r.w - x;
                const unsigned w = left >= 2 * kWindow ? 2 * kWindow : left >= kWindow ? kWindow : left;
                const ColorWindow* src = nullptr;
                const ColorWindow* right = nullptr;
                for (unsigned i = 0; i < t.count; ++i) {
                    const auto& b = t.slots[i].box;
                    if (b.y != r.y + y) continue;
                    if (b.x == r.x + x) src = &t.slots[i];
                    if (w > kWindow && b.x == r.x + x + kWindow) right = &t.slots[i];
                }
                if (!va || !copy_window(batch, va + x * 4, display->pitch, w, h, t.rgba, src, right)) {
                    display->hw_info = "mali400-present-failed";
                    device.ready = false;
                    return Result::kFailed;
                }
                x += w;
            }
        }
        if (!batch.jobs.finish()) {
            display->hw_info = "mali400-mmu-failed";
            device.ready = false;
            return Result::kFailed;
        }
        return Result::kSubmitted;
    }
    return release_present(display) ? Result::kDeclined : Result::kFailed;
}

Result present_tiles(FbDev* display, uintptr_t start, uint32_t pitch, const P::Rect& r) {
    return show_tiles(display, start, pitch, r, false);
}

Result post_tiles(FbDev* display, uintptr_t start, uint32_t pitch, const P::Rect& r) {
    return show_tiles(display, start, pitch, r, true);
}

// Use existing scratch planes as the source and a padded destination.
// Verify ordinary copies independently, then check both the overlap and the guard rows.
bool verify_present(Mali400& gpu) {
    const auto* table = gpu.job->table;
    const uint32_t src = abi::le32_to_cpu(table[(kColor - kGpuVa) / kPageBytes]) & ~(kPageBytes - 1);
    const uint32_t dst = abi::le32_to_cpu(table[(kDepth - kGpuVa) / kPageBytes]) & ~(kPageBytes - 1);
    const ColorWindow slot{gpu.color, src, {0, 0, 32, 24}};
    for (unsigned i = 0; i < 32 * 32; ++i) abi::wr_le32(gpu.color + 4 * i, 0xff102030u + i);
    auto check = [&](unsigned h) {
        __builtin_memset(gpu.depth, 0, 48 * 32 * 4);
        if (!copy_window(gpu, dst, 48 * 4, 32, h, 0, &slot)) return false;
        for (unsigned y = 0; y < 32; ++y) {
            for (unsigned x = 0; x < 48; ++x) {
                const auto color = abi::rd_le32(gpu.depth + (y * 48 + x) * 4);
                if (color != (y < h && x < 32 ? 0xff102030u + y * 32 + x : 0u)) return false;
            }
        }
        return true;
    };
    if (!check(16)) return false;
    partial_height = check(24);
    __builtin_memset(gpu.color, 0, 32 * 32 * 4);
    __builtin_memset(gpu.depth, 0, 48 * 32 * 4);
    return true;
}
