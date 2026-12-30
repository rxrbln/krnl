// 3Dlabs Permedia 2 (TI TVP4020), Permedia 2v, Permedia 3 (GLINT R3) and GLINT R4: probe, memory, command DMA, fences, reset
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/3dlabs-permedia/pm_internal.h"

namespace fb::pm {

PmDev g_pm;

namespace {

constexpr uint32_t kSlotBytes = 65536, kSlots = 8;
// Memory setup of a Permedia 2 without video BIOS POST (pm2fb)
constexpr uint32_t kUnpostedBoot = 0x31, kUnpostedConfig = 0x259fffff, kDefaultBoot = 0x20, kDefaultConfig = 0xe6002021;
constexpr uint32_t kMinReserve = 1u << 20;

void restore_memory(PmDev* d) {
    if (is_pm3(d)) {
        for (uint32_t i = 0; i < kPm3LocalMemRegs; ++i) glint::w32(d->mmio, kPm3LocalMemCaps + i * 8, d->local_mem[i]);
        return;
    }
    glint::w32(d->mmio, kMemControl, d->mem_control);
    glint::w32(d->mmio, kBootAddress, d->boot_address);
    glint::w32(d->mmio, kMemConfig, d->mem_config);
}

// Soft reset, there is no DMA abort; the display setup is saved around it (needs hw test whether it is cleared)
bool soft_reset(glint::Ring& r) {
    auto* d = static_cast<PmDev*>(r.ctx);
    if (!d->reset_enabled) {
        usr::KlogLine(*d->io).s("[permedia] engine stopped, soft reset disabled (set reset 1)");
        return false;
    }
    const uint32_t saved_regs[] = {glint::kChipConfig, glint::kAperture0, glint::kAperture1, glint::kFifoDiscon,
                                   is_pm3(d) ? kPm3MemBypassWriteMask : kBypassWriteMask,
                                   is_pm3(d) ? kPm3ByAperture1Mode : kFbWriteMask, is_pm3(d) ? kPm3ByAperture2Mode : kFbWriteMask};
    constexpr uint32_t kSaved = sizeof(saved_regs) / 4, kVideo = (kVideoRegsEnd - kScreenBase) / 8 + 1;
    uint32_t saved[kSaved], video[kVideo];
    for (uint32_t i = 0; i < kSaved; ++i) saved[i] = glint::r32(d->mmio, saved_regs[i]);
    for (uint32_t i = 0; i < kVideo; ++i) video[i] = glint::r32(d->mmio, kScreenBase + i * 8);
    if (d->chip == Chip::kPm2v) glint::w32(d->mmio, kRdIndexHigh, 0);
    glint::w32(d->mmio, glint::kResetStatus, 0);
    bool done = false;
    for (const uint64_t end = usr::clock_us(*d->io) + 10000; !done && usr::clock_us(*d->io) < end;)
        done = !(glint::r32(d->mmio, glint::kResetStatus) & glint::kBeingReset);
    restore_memory(d);
    for (uint32_t i = 0; i < kSaved; ++i) glint::w32(d->mmio, saved_regs[i], saved[i]);
    for (uint32_t i = 0; i < kVideo; ++i) glint::w32(d->mmio, kScreenBase + i * 8, video[i]);
    if (d->ring.irq_claimed) glint::w32(d->mmio, glint::kIntEnable, kIntSync);
    glint::pm_read_output(r, false);
    ++d->resets;
    return done;
}

void on_reset(glint::Ring& r, bool ok, uint64_t hung) {
    auto* d = static_cast<PmDev*>(r.ctx);
    usr::KlogLine(*d->io).s("[permedia] engine reset after batch ").u(static_cast<uint32_t>(hung)).s(ok ? ", recovered" : ", lost");
    d->engine_dirty = true, d->tex_level = ~0u, d->flip_pending = false;
    if (!ok) d->base.hw_lost = true;
    if (ok) emit_reset(d);
    if (d->base.gpu_reset) d->base.gpu_reset(&d->base, {ok, true, 0u, static_cast<uint32_t>(hung), static_cast<uint32_t>(r.queued)});
}

// Video memory the boot console scans out, at least kMinReserve, at most half (Linux glint_pm2/3.c)
uint32_t console_bytes(const PmDev* d) {
    uint64_t size = kMinReserve;
    if (glint::r32(d->mmio, kVideoControl) & kVideoEnable) {
        const uint32_t lines = glint::r32(d->mmio, kVTotal) + 1 - glint::r32(d->mmio, kVbEnd);
        const uint64_t unit = is_pm3(d) ? 16 : 8;
        const uint64_t s = (uint64_t{glint::r32(d->mmio, kScreenBase)} + uint64_t{glint::r32(d->mmio, kScreenStride)} * (lines + 32)) * unit;
        size = s > size ? s : size;
    }
    const uint64_t half = d->base.vram_bytes / 2;
    return static_cast<uint32_t>(((size < half ? size : half) + 4095) & ~4095ull);
}

// Permedia 3: 1 MiB steps up to the aperture; 32 MiB banks are mirrored, smaller configurations wrap (pm3fb)
size_t pm3_memory_bytes(PmDev* d, size_t aperture) {
    constexpr uint32_t kStep = 1u << 20, kPattern = 0x00345678;
    const uint32_t steps = static_cast<uint32_t>((aperture < kPm3ApertureBytes ? aperture : kPm3ApertureBytes) / kStep), half = steps / 2;
    gpu::Vec<uint32_t> saved;
    if (!half || !saved.resize(steps)) return 0;
    auto at = [&](uint32_t i) { return reinterpret_cast<volatile uint32_t*>(d->vram + size_t{i} * kStep); };
    const uint32_t bypass = glint::r32(d->mmio, kPm3MemBypassWriteMask);
    glint::w32(d->mmio, kPm3MemBypassWriteMask, 0xffffffff);
    for (uint32_t i = 0; i < steps; ++i) saved[i] = *at(i);
    uint32_t size = 0;
    for (uint32_t i = 0; i < half; ++i) {
        *at(i) = i * kPattern;
        glint::mb();
        if (*at(i) != i * kPattern) break;
        size = i + 1;
    }
    if (size == half) {
        for (uint32_t i = 0; i < half; ++i) *at(i) = 0;
        glint::mb();
        for (uint32_t i = half; i < steps; ++i) {
            *at(i) = i * kPattern;
            glint::mb();
            if (*at(i) != i * kPattern || *at(i - half)) break;
            size = i + 1;
        }
    }
    for (uint32_t i = steps; i-- > 0;) *at(i) = saved[i];
    glint::mb();
    glint::w32(d->mmio, kPm3MemBypassWriteMask, bypass);
    return size_t{size} * kStep;
}

int32_t dma_keep(PmDev* d, bool keep) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciDmaKeep, 0);
    q.aux[0] = d->bdf, q.aux[1] = keep;
    return usr::ring_call(*d->io, q);
}

// An earlier driver may have left a batch in the engine
void take_over(PmDev* d) {
    for (const uint64_t end = usr::clock_us(*d->io) + 100000; glint::r32(d->mmio, glint::kDmaCount) && usr::clock_us(*d->io) < end;)
        usr::sleep_ms(*d->io, 1);
    if (glint::r32(d->mmio, glint::kDmaCount)) {
        usr::KlogLine(*d->io).s("[permedia] DMA busy before the start, count ").u(glint::r32(d->mmio, glint::kDmaCount));
        (void)soft_reset(d->ring);
    }
    glint::pm_read_output(d->ring, false);
    if (const int32_t r = dma_keep(d, true); r < 0) usr::KlogLine(*d->io).s("[permedia] memory is not kept after a crash, error ").u(static_cast<uint32_t>(-r));
}

void setup_ring(PmDev* d) {
    glint::Ring& r = d->ring;
    r.mmio = d->mmio, r.io = d->io, r.ctx = d;
    r.start = glint::pm_start, r.trailer = glint::pm_trailer, r.read_output = glint::pm_read_output;
    r.reset = soft_reset, r.on_reset = on_reset;
    for (uint32_t slots = kSlots; slots >= 2; slots /= 2) {
        uint64_t pa = 0, va = 0;
        const uint32_t bytes = slots * kSlotBytes;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, bytes, 0, 131);
        q.aux[0] = reinterpret_cast<uintptr_t>(&pa);
        q.aux[1] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(*d->io, q) == 0 && pa && va && pa + bytes <= 0xffffffffull) {
            d->dma_va = static_cast<uintptr_t>(va);
            if (glint::ring_init(r, reinterpret_cast<uint8_t*>(d->dma_va), static_cast<uint32_t>(pa), kSlotBytes, slots)) return;
        }
    }
    usr::KlogLine(*d->io).s("[permedia] no DMA memory, commands go through the input FIFO");
    (void)glint::ring_init(r, nullptr, 0, 0, 0);
}

void claim_irq(PmDev* d) {
    glint::w32(d->mmio, glint::kIntEnable, 0);
    glint::w32(d->mmio, glint::kIntFlags, ~0u);
    if (!d->irq || usr::ring_call(*d->io, usr::make_sqe(abi::OpCode::kIrqClaim, d->irq, 0, 0, 0, 133)) != 0) return;
    d->ring.irq = d->irq, d->ring.irq_mask = kIntSync, d->ring.irq_claimed = true;
    glint::w32(d->mmio, glint::kIntEnable, kIntSync);
}

void pm_hw_flush(FbDev* self) {
    PmDev* d = dev_of(self);
    (void)glint::ring_kick(d->ring);
}

uint64_t pm_hw_fence(FbDev* self) { return glint::ring_kick(dev_of(self)->ring); }

bool pm_hw_fence_passed(FbDev* self, uint64_t token) { return glint::ring_poll(dev_of(self)->ring, token); }

void pm_stop(FbDev* self) {
    PmDev* d = dev_of(self);
    if (!self->hw_lost) pm_wait_idle(self);
    glint::w32(d->mmio, glint::kIntEnable, 0);
    if (!self->hw_lost) (void)dma_keep(d, false);
}

void pm_hw_status(FbDev* self, gpu::Vec<char>& out) {
    const PmDev* d = dev_of(self);
    auto s = [&](const char* t) { (void)out.append(t, usr::cstr_len(t)); };
    auto u = [&](uint64_t v) {
        char b[24];
        (void)out.append(b, usr::append_uint(b, 0, v));
    };
    s(" dma="), s(d->ring.va ? "slots" : "fifo"), s(" irq="), s(d->ring.irq_claimed ? "sync" : "poll");
    s(" depth="), u(self->depth()), s(" batches="), u(d->ring.done), s(" draws="), u(d->draws), s(" tris="), u(d->tris);
    s(" uploads="), u(d->tex_uploads), s(" resets="), u(d->resets), s(" reset="), u(d->reset_enabled);
    if (d->mode.clock) s(" clock="), u(d->mode.clock);
}

bool pm_hw_set(FbDev* self, const char* key, size_t len, uint32_t value) {
    PmDev* d = dev_of(self);
    auto eq = [&](const char* k) { return usr::cstr_len(k) == len && !__builtin_memcmp(k, key, len); };
    if (eq("reset")) return d->reset_enabled = value != 0, true;
    return false;
}

} // namespace

Chip chip_of_device(uint16_t device) {
    switch (device) {
    case abi::kPciDev3dlabsPermedia4:
    case abi::kPciDev3dlabsGlintR4:
    case abi::kPciDev3dlabsGlintR4Alt: return Chip::kR4;
    case abi::kPciDev3dlabsPermedia3:  return Chip::kPm3;
    case abi::kPciDev3dlabsPermedia2v: return Chip::kPm2v;
    default:                           return Chip::kPm2;
    }
}

// Engine state of the start and after each reset (Linux glint_pm2/pm3_submit.c reset lists)
void emit_reset(PmDev* d) {
    struct Pair {
        uint16_t tag;
        uint32_t v;
    };
    using namespace glint;
    static constexpr Pair kCommon[] = {
        {kFilterMode, kFilterSyncTagData}, {kStatisticMode, 0}, {kRasterizerMode, 0}, {kScissorMode, kScissorScreen},
        {kScreenSize, 0}, {kWindowOrigin, 0}, {kColorDdaMode, 0}, {kAlphaBlendMode, 0}, {kDitherMode, 0},
        {kLogicalOpMode, 0}, {kFogMode, 0}, {kAreaStippleMode, 0}, {kWindow, 0}, {kDepthMode, 0}, {kStencilMode, 0},
        {kFbHardwareWriteMask, ~0u}, {kFbSoftwareWriteMask, ~0u}, {kLbWriteMode, 0}, {kFbWriteMode, 0},
        {pm::kDeltaMode, 0}, {pm::kYuvMode, 0}, {kLineStippleMode, 0},
    };
    static constexpr Pair kPm2[] = {
        {kWindow, kWindowDisableLbUpdate}, {kLbReadMode, 0}, {kFbReadMode, 0}, {pm::kFbReadPixel, 0}, {kFbPixelOffset, 0},
        {kFbSourceOffset, 0}, {kLbSourceOffset, 0}, {kFbWindowBase, 0}, {kLbWindowBase, 0}, {pm::kTextureReadMode, 0},
        {pm::kTextureBaseAddress, 0}, {pm::kTextureMapFormat, 0}, {pm::kTexelLutMode, 0}, {kTextureColorMode, 0},
        {kTextureAddressMode, 0}, {pm::kTextureDataFormat, 0},
    };
    static constexpr Pair kPm3[] = {
        {kAlphaTestMode, 0}, {kAntialiasMode, 0}, {pm::kPixelSize, 0}, {pm::kConfig2D, 0}, {pm::kFbDestReadMode, 0}, {pm::kFbSourceReadMode, 0},
        {pm::kLbDestReadMode, 0}, {pm::kLbSourceReadMode, 0}, {pm::kFbWriteBufferAddr0, 0}, {pm::kFbWriteBufferOffset0, 0},
        {pm::kFbDestReadBufferAddr0, 0}, {pm::kFbDestReadBufferOffset0, 0}, {pm::kFbSourceReadBufferAddr, 0},
        {pm::kFbSourceReadBufferOffset, 0}, {pm::kLbWriteBufferAddr, 0}, {pm::kLbWriteBufferOffset, 0},
        {pm::kLbDestReadBufferAddr, 0}, {pm::kLbDestReadBufferOffset, 0}, {pm::kLbSourceReadBufferAddr, 0},
        {pm::kLbSourceReadBufferOffset, 0}, {pm::kTextureReadMode0, 0}, {pm::kTextureReadMode1, 0},
        {pm::kTextureCoordMode, 0}, {pm::kTextureFilterMode, 0}, {pm::kTextureIndexMode0, 0}, {pm::kTextureIndexMode1, 0},
        {pm::kTextureApplicationMode, 0}, {pm::kTextureCompositeMode, 0}, {pm::kLutMode, pm::kPm3LutModeDefault},
        {pm::kTextureLayoutMode, pm::kPm3TlmDefault}, {pm::kTextureCacheReplacementMode, pm::kPm3TcrmDefault},
        {pm::kTextureLodBiasS, 0}, {pm::kTextureLodBiasT, 0}, {pm::kLodRange0, pm::kPm3LodRangeDefault},
        {pm::kLodRange1, pm::kPm3LodRangeDefault}, {pm::kChromaTestMode, 0}, {pm::kAlphaBlendColorMode, 0},
        {pm::kAlphaBlendAlphaMode, 0}, {kRouterMode, 0}, {pm::kGidMode, 0}, {pm::kDeltaControl, 0}, {pm::kXBias, 0},
        {pm::kYBias, 0}, {pm::kSpanColorMask, ~0u}, {pm::kFbDestReadEnables, 0xff00ffff},
    };
    const Pair* extra = is_pm3(d) ? kPm3 : kPm2;
    const uint32_t n_common = sizeof(kCommon) / sizeof(Pair), n_extra = is_pm3(d) ? sizeof(kPm3) / sizeof(Pair) : sizeof(kPm2) / sizeof(Pair);
    if (!room(d, 2 * (n_common + n_extra))) return;
    for (uint32_t i = 0; i < n_common; ++i) reg(d, kCommon[i].tag, kCommon[i].v);
    // RouterMode only on the Permedia 3: writing it locked up a Permedia 2 (Mesa permedia)
    for (uint32_t i = 0; i < n_extra; ++i) reg(d, extra[i].tag, extra[i].v);
    d->engine_dirty = true, d->engine_3d = false, d->tex_level = ~0u;
}

bool pm_flush_wait(PmDev* d) { return glint::ring_idle(d->ring); }

void pm_wait_idle(FbDev* self) {
    PmDev* d = dev_of(self);
    if (self->hw_lost) return;
    // reads of the CPU after the engine wrote: everything written reaches memory first (PRM p.211)
    if (room(d, 2)) reg(d, glint::kWaitForCompletion, 0);
    (void)pm_flush_wait(d);
}

} // namespace fb::pm

namespace fb {
using namespace pm;

FbDev* probe_3dlabs_permedia_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    const uintptr_t regs = abi::pci_bar_va(pinfo, 0), mem = abi::pci_bar_va(pinfo, 1);
    if (!regs || !mem || pinfo.bar[0].map_size < 0x10000 || !pinfo.bar[1].map_size) return nullptr;
    PmDev& d = g_pm;
    d = PmDev{};
    d.io = &ring, d.mmio = regs, d.vram = reinterpret_cast<volatile uint8_t*>(mem), d.irq = pinfo.irq;
    d.bdf = uint32_t{pinfo.bus} << 8 | uint32_t{pinfo.slot} << 3 | pinfo.func;
    d.chip = chip_of_device(pinfo.device);
    d.base.name = d.chip == Chip::kR4 ? (pinfo.device == abi::kPciDev3dlabsPermedia4 ? "3dlabs-permedia4" : "3dlabs-glint-r4")
                : d.chip == Chip::kPm3 ? "3dlabs-permedia3"
                : d.chip == Chip::kPm2v ? "3dlabs-permedia2v"
                : "3dlabs-permedia2";
    d.reset_enabled = !is_pm3(&d);
    d.ring.ctx = &d, d.ring.mmio = regs, d.ring.io = &ring;

    size_t bytes;
    if (is_pm3(&d)) {
        for (uint32_t i = 0; i < kPm3LocalMemRegs; ++i) d.local_mem[i] = glint::r32(regs, kPm3LocalMemCaps + i * 8);
        bytes = pm3_memory_bytes(&d, static_cast<size_t>(pinfo.bar[1].map_size));
        glint::w32(regs, kPm3MemBypassWriteMask, 0xffffffff);
    } else {
        d.mem_control = glint::r32(regs, kMemControl), d.boot_address = glint::r32(regs, kBootAddress), d.mem_config = glint::r32(regs, kMemConfig);
        if (!d.mem_control && d.boot_address == kUnpostedBoot && d.mem_config == kUnpostedConfig) {
            usr::KlogLine(ring).s("[permedia] memory not set up by the video BIOS, using the pm2fb setup");
            d.boot_address = kDefaultBoot, d.mem_config = kDefaultConfig;
            restore_memory(&d);
        }
        glint::w32(regs, kBypassWriteMask, 0xffffffff);
        glint::w32(regs, kFbWriteMask, 0xffffffff);
        bytes = size_t{((d.mem_config >> 29) & 3u) + 1u} << 21; // 2 MiB per bank
    }
    if (bytes > pinfo.bar[1].map_size) bytes = static_cast<size_t>(pinfo.bar[1].map_size);
    if (!bytes) return nullptr;
    usr::KlogLine(ring).s("[permedia] ").s(d.base.name).s(", video memory ").u(static_cast<uint32_t>(bytes >> 10)).s(" KiB");

    FbDev& b = d.base;
    b.hw_present = true, b.hw_2d_accel = true, b.hw_3d_accel = true, b.hw_cursor = true;
    b.hw_stencil = is_pm3(&d), b.hw_depth24 = false;
    b.pixels = reinterpret_cast<volatile uint32_t*>(mem), b.vram_bytes = bytes;
    b.scanout_align = 4096;
    // packed 24 bits only on the Permedia 2 and 2v, the Permedia 3 video unit has no such pixel size
    b.depths = kDepth8 | kDepth15 | kDepth16 | kDepth32 | (is_pm3(&d) ? 0u : kDepth24);
    b.hw_set_mode = pm_hw_set_mode, b.hw_set_scanout = pm_hw_set_scanout;
    b.hw_queue_scanout = pm_hw_queue_scanout, b.hw_scanout_pending = pm_hw_scanout_pending;
    b.hw_flush = pm_hw_flush, b.hw_wait_idle = pm_wait_idle, b.hw_fence = pm_hw_fence, b.hw_fence_passed = pm_hw_fence_passed;
    b.hw_stop = pm_stop, b.hw_status = pm_hw_status, b.hw_set = pm_hw_set;
    b.hw_cursor_set = pm_hw_cursor_set, b.hw_cursor_move = pm_hw_cursor_move;

    setup_ring(&d);
    take_over(&d);
    claim_irq(&d);
    emit_reset(&d);
    pm_init_2d(b);
    pm_init_pipe(b);
    pm_read_edid(&d);

    abi::FbBootInfo binfo{};
    const bool boot = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&binfo), sizeof(binfo), 6, 111)) == 0 &&
                      binfo.present && binfo.width && binfo.height && (binfo.bpp == 32 || binfo.bpp == 16);
    modes::ModeTiming m;
    const bool edid = !boot && d.edid.valid && modes::mode_preferred(d.edid, max_clock(d.chip), m);
    const uint32_t w = boot ? binfo.width : edid ? m.hdisplay : 1024u, h = boot ? binfo.height : edid ? m.vdisplay : 768u;
    // the largest depth whose front, back and depth buffer leave a quarter of video memory to textures
    auto fits = [&](uint32_t cpp) { return (2 * uint64_t{screen_pitch(d.chip, w, cpp * 8)} + uint64_t{w} * (is_pm3(&d) ? 4 : 2)) * h <= bytes * 3 / 4; };
    const uint32_t depth = fits(4) ? 32 : 16;
    if (pm_hw_set_mode(&b, w, h, depth) || pm_hw_set_mode(&b, 640, 480, depth)) return &b;
    if (!boot) return nullptr;
    // no timing for it: the boot console's mode stays, its memory is not given out
    b.width = binfo.width, b.height = binfo.height, b.pitch = binfo.pitch;
    (void)b.set_depth(binfo.bpp);
    b.fb_bytes = size_t{binfo.pitch} * binfo.height;
    b.vram_heap_start = console_bytes(&d) > b.fb_bytes ? console_bytes(&d) : 0;
    return &b;
}

} // namespace fb
