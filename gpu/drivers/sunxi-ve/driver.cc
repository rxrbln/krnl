// Allwinner A64 Video Engine, progressive H.264 on the boot framebuffer.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Register layout and programming sequence from the Linux Cedrus driver
// (Jens Kuske, Florent Revest, Paul Kocialkowski and Bootlin).

#include "avc.h"
#include "overlay.h"
#include "common/hwio.h"
#include "common/klog.h"
#include "core/mem.h"
#include "drivers/fb_drv.h"
#include "gpu-srv/srv_internal.h"
#include "video/decode.h"

namespace fb::ve {
using namespace gpu::video;
enum Reg : unsigned {
    Mode = 0, BufferControl = 0x50, ChromaSize = 0xc4, Strides = 0xc8, FormatOut = 0xec, Version = 0xf0,
    Sps = 0x200, Pps = 0x204, Header = 0x208, Header2 = 0x20c, WeightDenom = 0x210, Qp = 0x21c,
    Control = 0x220, Trigger = 0x224, Status = 0x228, Mb = 0x22c, VldStart = 0x230,
    VldOffset = 0x234, VldLength = 0x238, VldEnd = 0x23c, Rotate = 0x240, Target = 0x24c,
    PictureInfo = 0x250, Neighbor = 0x254, Error = 0x2b8, SramOffset = 0x2e0, SramData = 0x2e4
};

struct Dma {
    uint32_t id{}, pa{}, capacity{};
    uint8_t* cpu{};

    void release(abi::IoRing& ring) {
        if (id) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, id, 0, 0, 0, 0));
        *this = {};
    }
    bool allocate(abi::IoRing& ring, uint32_t bytes) {
        if (id && bytes <= capacity) return true;
        // Only idle entries from Stream::available can be resized.
        if (id) release(ring);
        // A decoded HD luma plane alone exceeds the 1 MiB kDmaAlloc limit.
        const unsigned size = (bytes + 4095u) & ~4095u;
        uint64_t phys = 0, va = 0;
        auto sqe = usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, size, abi::kShmDma, 0);
        sqe.aux[0] = reinterpret_cast<uintptr_t>(&phys);
        sqe.aux[2] = 1ull << 32;
        const int rc = usr::ring_call(ring, sqe);
        if (rc <= 0) return false;
        id = rc;
        sqe = usr::make_sqe(abi::OpCode::kShmMap, id, 0, 0, abi::kMapWc, 0);
        sqe.aux[0] = reinterpret_cast<uintptr_t>(&va);
        // Unlike the DE2 mixer, VE addresses DRAM through MBUS relative to
        // SDRAM start. The A64 DTB omits the VE interconnects property.
        constexpr uint64_t dram = 0x40000000;
        if (usr::ring_call(ring, sqe) || !va || phys < dram || phys > (1ull << 32) - size) {
            release(ring);
            return false;
        }
        cpu = reinterpret_cast<uint8_t*>(uintptr_t(va));
        pa = uint32_t(phys - dram);
        capacity = size;
        return true;
    }
};

struct Stream {
    // A queued output can outlive the reference occupying the same DPB
    // index. Keep its allocation pinned until both users have let go.
    Dma frames[Session::capacity + max_h264_refs]{};
    Dma* dpb[max_h264_refs + 1]{};
    Dma* output[Session::capacity]{};
    unsigned decoded{};
    // Once a client requests full-screen presentation, decode subsequent
    // pictures directly into server-owned scanout pages. Each slot holds
    // two HD pictures including motion vectors. Never use the client's BO
    // for references: closing or reusing it must not invalidate the DPB.
    Dma direct[6]{};
    uint64_t spare{};
    bool extra[2]{}, reserved{};

    void reserve(FbDev& fb) {
        if (reserved) return;
        reserved = true;
        const uint64_t span = fb.scanout_span;
        auto add = [&](unsigned first, uint64_t off) {
            const uint64_t phys = fb.scanout_address(off - fb.fb_bytes);
            if (phys < 0x40000000 || phys + span > (1ull << 32) || off + span > fb.vram_bytes) return;
            auto* base = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(fb.pixels)) + off;
            const uint32_t half = uint32_t(span / 2) & ~4095u;
            for (unsigned j = 0; j < 2; ++j)
                direct[first + j] = {0, uint32_t(phys - 0x40000000) + j * half, half, base + j * half};
        };
        uint64_t off = 0;
        if (gpusrv_int::vram_take(&fb, span, 4096, off)) {
            if (off >= fb.fb_bytes && fb.scanout_address(off - fb.fb_bytes) &&
                off - fb.fb_bytes < fb.scanout_count * span) {
                spare = off;
                add(0, off);
            } else gpusrv_int::vram_give(&fb, off, span);
        }
        for (unsigned i = 0; i < 2; ++i) {
            if (!fb.hw_scanout_frame || fb.scanout_extra[i]) continue;
            if (!fb.hw_scanout_frame(&fb, i, true) &&
                (!fb.hw_vram_reclaim || !fb.hw_vram_reclaim(&fb) || !fb.hw_scanout_frame(&fb, i, true))) continue;
            extra[i] = true;
            add(2 + i * 2, fb.fb_bytes + (fb.scanout_count + i) * span);
        }
    }

    void release_scanout(FbDev& fb) {
        if (spare) gpusrv_int::vram_give(&fb, spare, fb.scanout_span);
        for (unsigned i = 0; i < 2; ++i)
            if (extra[i]) fb.hw_scanout_frame(&fb, i, false);
    }

    Dma* available(const H264& prev, bool idr, unsigned bytes, uint32_t scanning) {
        auto idle = [&](Dma& f) {
            bool busy = false;
            for (auto* p : output) busy |= p == &f;
            if (!idr)
                for (unsigned i = 0; i < prev.num_refs; ++i) busy |= dpb[prev.refs[i].slot] == &f;
            return !busy;
        };
        for (auto& f : direct)
            if (f.capacity >= bytes && f.pa + 0x40000000 != scanning && idle(f)) return &f;
        for (auto& f : frames) if (idle(f)) return &f;
        return nullptr;
    }
};

struct Engine {
    abi::IoRing* ring{};
    FbDev* display{};
    uintptr_t base{};
    Decoder decoder{};
    Stream streams[Decoder::sessions]{};
    Dma input{}, scratch{};
    bool halted{};

    uint32_t rd(Reg reg) const { return usr::mmio_le_r32(base + reg); }
    void wr(Reg reg, uint32_t v) { usr::mmio_le_w32(base + reg, v); }

    bool wait(bool flush) {
        const auto start = usr::clock_us(*ring);
        for (unsigned i = 0; i < 10000000; ++i) {
            const unsigned status = rd(Status);
            if (flush ? !(status & 256) : (status & 7)) return flush || (status & 7) == 1;
            if ((i & 1023u) == 1023u && usr::clock_us(*ring) - start >= 250000) break;
        }
        return false;
    }

    void surface(unsigned idx, const Dma& f, int32_t poc, const H264& h) {
        const uint32_t size = h.width * h.height;
        const uint32_t mv = f.pa + size + size / 2;
        wr(SramOffset, (0x100 + 8 * idx) * 4);
        wr(SramData, uint32_t(poc));
        wr(SramData, uint32_t(poc));
        wr(SramData, 0); // progressive
        wr(SramData, f.pa);
        wr(SramData, f.pa + size);
        wr(SramData, mv);
        wr(SramData, mv + size / (h.direct ? 16 : 8));
        wr(SramData, 0);
    }

    bool run(const Slice& s, const uint8_t* data, uint32_t bytes) {
        __builtin_memcpy(input.cpu, data, bytes);
        __builtin_memset(input.cpu + bytes, 0, 64);
        usr::dma_wmb();
        wr(VldLength, bytes * 8);
        wr(VldOffset, 0);
        wr(VldEnd, input.pa + bytes);
        wr(VldStart, 0x70000000u | (input.pa & 0x0ffffff0u) | (input.pa >> 28));
        wr(BufferControl, 0); // intra prediction and deblocking fit in SRAM
        wr(Trigger, 7); // initialize the variable-length decoder
        // The hardware offset does not handle emulation-prevention bytes.
        for (unsigned left = s.bits; left;) {
            unsigned bits = left > 32 ? 32 : left;
            wr(Trigger, (bits << 8) | 3);
            if (!wait(true)) return false;
            left -= bits;
        }
        if (s.weighted) {
            wr(WeightDenom, s.denom);
            wr(SramOffset, 0);
            for (const auto& list : s.weights) for (auto word : list) wr(SramData, word);
        }
        for (unsigned list = 0; list < 2; ++list) {
            wr(SramOffset, (0x190 + 9 * list) * 4);
            for (auto word : s.refs[list]) wr(SramData, word);
        }
        wr(Pps, s.pps);
        wr(Sps, s.sps);
        wr(Header, s.shs);
        wr(Header2, s.shs2);
        wr(Qp, s.qp);
        wr(Status, 7);
        wr(Control, 0); // poll completion, no interrupt delivery
        wr(Trigger, 8); // decode AVC slice
        if (!wait(false)) return false;
        wr(Status, 7);
        usr::dma_rmb();
        return true;
    }

    int32_t submit(unsigned slot, const AccessUnit& pic, const AccessUnit& prev, const uint8_t* data) {
        if (halted) return abi::kErrIo;
        const H264& h = pic.avc.state;
        const H264& old = prev.avc.state;
        if (pic.codec != Codec::H264 || h.width > 2048 || h.height > 1088 || ((h.width | h.height) & 15) ||
            !pic.valid(prev) ||
            !pic.size || pic.size > max_access_unit) return abi::kErrNotImpl;
        auto& stream = streams[slot / Session::capacity];
        const unsigned size = h.width * h.height;
        const unsigned bytes = size + size / 2 + size / 4;
        Dma* frame = stream.available(old, pic.idr, bytes, overlay.scanning);
        // Allow 32 bytes per macroblock per MV field even if the current
        // SPS uses direct_8x8_inference. An IDR may replace that SPS.
        if (!frame || (frame->capacity < bytes && !frame->allocate(*ring, bytes)) ||
            !scratch.allocate(*ring, 256 * 1024 + 3 * 16384) ||
            !input.allocate(*ring, max_access_unit + 64)) return abi::kErrNoMem;
        wr(Mode, (1u << 20) | (3u << 16) | 1); // 2 MiB write mode, 128-bit DDR, AVC
        struct ModeReset {
            Engine* self;
            ~ModeReset() { self->wr(Mode, 7); }
        } mode_reset{this};
        wr(FormatOut, 4u << 4); // linear NV12
        wr(ChromaSize, size / 4);
        wr(Strides, (h.width / 2 << 16) | h.width);
        wr(Rotate, 0);
        wr(PictureInfo, scratch.pa);
        wr(Neighbor, (scratch.pa + 256 * 1024 + 16383u) & ~16383u);
        // No stale addresses from other sessions, including unused slots.
        wr(SramOffset, 0x100 * 4);
        for (unsigned i = 0; i < 18 * 8; ++i) wr(SramData, 0);
        if (!pic.idr) {
            for (unsigned i = 0; i < old.num_refs; ++i) {
                const auto& r = old.refs[i];
                if (!stream.dpb[r.slot]) return abi::kErrInval;
                surface(r.slot, *stream.dpb[r.slot], r.poc, h);
            }
        }
        surface(h.slot, *frame, h.poc, h);
        wr(Target, h.slot);
        for (unsigned pos = 0; pos < pic.size;) {
            const unsigned begin = pos + 3;
            if (begin >= pic.size) return abi::kErrInval;
            pos = start_code(data, begin + 1, pic.size);
            unsigned end = pos;
            while (end > begin && !data[end - 1]) --end;
            Slice s{};
            if (!s.read(h, old, data + begin, end - begin)) return abi::kErrNotImpl;
            if (!run(s, data + begin, end - begin)) {
                usr::KlogLine(*ring).s("[sunxi-ve] slice failed status=").x(rd(Status), 8)
                    .s(" error=").x(rd(Error), 8).s(" mb=").u(rd(Mb)).s(" bits=").u(s.bits);
                // Fail closed. Keep all DMA allocations pinned if the
                // hardware might still be using them after a timeout.
                halted = true;
                wr(Control, 0);
                wr(Mode, 7);
                return abi::kErrIo;
            }
        }
        stream.output[slot % Session::capacity] = stream.dpb[h.slot] = frame;
        ++stream.decoded;
        return 0;
    }

    Rows rows{};
    Overlay overlay{};

    int32_t complete(unsigned slot, Output out, const FrameInfo& h) {
        auto*& frame = streams[slot / Session::capacity].output[slot % Session::capacity];
        if (!frame) return abi::kErrIo;
        auto* dst = out.cpu;
        if (out.gpu != UINT64_MAX) {
            const auto span = display->vram_bytes ? display->vram_bytes : display->fb_bytes;
            const auto bytes = out.width ? uint64_t(out.pitch) * out.height : h.packed_size();
            if (out.gpu > span || bytes > span - out.gpu || !display->pixels) return abi::kErrInval;
            dst = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(display->pixels)) + out.gpu;
        }
        const unsigned owner = slot / Session::capacity;
        if (out.display) {
            const uint32_t address = frame->id ? 0 : frame->pa + 0x40000000;
            if (auto rc = overlay.show(*display, owner, frame->cpu, out, h, address)) return rc;
            streams[owner].reserve(*display);
        } else if (out.width) {
            if (overlay.owner == owner && !overlay.restore()) return abi::kErrIo;
            if (!dst || !rows.present(dst, frame->cpu, out, h)) return abi::kErrNotImpl;
        } else if (dst) {
            h.copy_planes(h.width, [&](unsigned from, unsigned to, unsigned bytes, unsigned rows) {
                for (unsigned i = 0; i < rows; ++i)
                    __builtin_memcpy(dst + to + i * bytes, frame->cpu + from + i * h.width, bytes);
                return true;
            });
        }
        usr::dma_wmb();
        frame = nullptr;
        return 0;
    }

    void close(unsigned index) {
        if (overlay.owner == index) overlay.restore();
        auto& s = streams[index];
        usr::KlogLine(*ring).s("[sunxi-ve] H.264 frames decoded=").u(s.decoded);
        if (halted) return;
        // A failed restore must leave both fixed and optional slots pinned.
        if (overlay.owner != index) s.release_scanout(*display);
        for (auto& frame : s.frames) frame.release(*ring);
        s = {};
    }
};
} // namespace fb::ve

namespace fb {
void attach_sunxi_ve(abi::IoRing& ring, FbDev& display) {
    using namespace ve;
    if (display.video) return;
    for (unsigned i = 0;; ++i) {
        abi::PlatformDevInfo info{};
        auto map = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info),
                                 sizeof(info), abi::kDevMapPlatform, 0);
        map.aux[0] = i;
        map.aux[1] = abi::kPlatformA64Ve;
        const auto rc = usr::ring_call(ring, map);
        if (rc == abi::kErrNoEnt) return;
        if (rc || info.kind != abi::kPlatformA64Ve) continue;
        if (!info.mmio_va || info.mmio_phys != 0x01c0e000 || info.mmio_size != 0x1000 || info.dma_offset) return;
        const auto version = usr::mmio_le_r32(info.mmio_va + Version) >> 16;
        if (!version || version == 0xffff) return;
        auto* engine = gpu::make<Engine>();
        if (!engine) return;
        engine->ring = &ring;
        engine->display = &display;
        engine->base = info.mmio_va;
        auto& d = engine->decoder;
        d.device = engine;
        d.h264_slots = Session::capacity;
        d.submit = [](void* dev, unsigned slot, const AccessUnit& pic, const AccessUnit& prev,
                      const uint8_t* data, uint32_t) {
            return static_cast<Engine*>(dev)->submit(slot, pic, prev, data);
        };
        d.complete = [](void* dev, unsigned slot, uint32_t, Output out, const FrameInfo& h) {
            return static_cast<Engine*>(dev)->complete(slot, out, h);
        };
        d.close = [](void* dev, unsigned index) { static_cast<Engine*>(dev)->close(index); };
        if (engine->overlay.attach(ring, i, display)) {
            d.can_display = true;
            display.hw_vram_free = [](FbDev* fb, uint64_t offset, uint64_t) {
                auto& overlay = static_cast<Engine*>(fb->video->device)->overlay;
                if (overlay.surface == offset) overlay.restore();
            };
        }
        display.video = &d;
        usr::KlogLine(ring).s("[sunxi-ve] H.264 version=").x(version, 4).s(" Hz=").u(info.clock_hz)
            .s(" overlay=").u(d.can_display);
        return;
    }
}
} // namespace fb
