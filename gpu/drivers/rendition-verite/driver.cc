// Rendition Verite: probe, the RISC and its GL microcode, bus master command lists, idle and lockups
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/rendition-verite/verite_internal.h"

#include "common/klog.h"
#include "common/pci_client.h"
#include "drivers/common/firmware.h"

namespace fb::verite {

VeriteDev g_verite;

namespace {

constexpr uint64_t kLockupUs = 2000000;
constexpr uint32_t kSpinPolls = 2000, kPollMax = 100000; // polls of a register without a clock (host test), ~100 ms of PCI reads

const uint8_t* g_fw = nullptr; // the microcode file, kept for reloads after a lockup
size_t g_fw_len = 0;

bool poll8(VeriteDev* d, uint32_t r, uint8_t mask, uint8_t want) {
    for (uint32_t i = 0; i < kPollMax; ++i)
        if ((reg8(d, r) & mask) == want) return true;
    return false;
}

void dbg_set(VeriteDev* d, uint8_t set, uint8_t clear) { wreg8(d, kDebug, static_cast<uint8_t>((reg8(d, kDebug) & ~clear) | set)); }

// One instruction through the decode stage of the held RISC
bool force(VeriteDev* d, uint32_t ins) {
    const uint8_t si = reg8(d, kStateIndex);
    wreg8(d, kStateIndex, kStateIr);
    wreg32(d, kStateData, ins);
    bool ok = false;
    for (uint32_t i = 0; i < kPollMax && !ok; ++i) ok = reg32(d, kStateData) == ins;
    if (ok) {
        dbg_set(d, kDebugHoldRisc | kDebugStepRisc, 0);
        ok = poll8(d, kDebug, kDebugHoldRisc | kDebugStepRisc, kDebugHoldRisc);
    }
    wreg8(d, kStateIndex, si);
    return ok;
}

// Register idx = v; special registers below 64 go through sp, which the entry sets afterwards
bool write_rf(VeriteDev* d, uint32_t idx, uint32_t v) {
    const uint32_t special = idx < 64 ? idx : 0;
    if (special) idx = kRiscSp;
    bool ok;
    if (!(v & 0xff000000u)) {
        ok = force(d, insn_imm(kOpLi, idx, v));
        if (ok && (v & 0x00ff0000u)) ok = force(d, insn(kOpAddif, idx, idx, v >> 16));
    } else {
        ok = force(d, insn_imm(kOpLui, idx, v >> 16)) && force(d, insn(kOpAddsl8, idx, idx, v >> 8 & 0xffu)) &&
             force(d, insn(kOpAddi, idx, idx, v & 0xffu));
    }
    if (ok && special) ok = force(d, insn(kOpAdd, special, 0, kRiscSp)) && force(d, 0) && force(d, 0) && force(d, 0); // hazard
    return ok;
}

// Every line of the instruction cache fetched again, the cache on again
bool flush_icache(VeriteDev* d) {
    bool ok = write_rf(d, kRiscRa, kFlagIcacheOff) && force(d, insn(kOpOr, kRiscFlag, kRiscFlag, kRiscRa)) && force(d, 0) &&
              force(d, 0) && force(d, 0);
    for (uint32_t c = 0; ok && c < 2 * kIcacheBytes; c += kIcacheLine) ok = force(d, kOpJmp << 24 | c >> 2);
    return ok && write_rf(d, kRiscRa, kFlagIcacheOff) && force(d, insn(kOpAndn, kRiscFlag, kRiscFlag, kRiscRa)) && force(d, 0);
}

uint32_t rd_be32(const uint8_t* p) { return uint32_t{p[0]} << 24 | uint32_t{p[1]} << 16 | uint32_t{p[2]} << 8 | p[3]; }
uint16_t rd_be16(const uint8_t* p) { return static_cast<uint16_t>(p[0] << 8 | p[1]); }

// Engine words through the aperture: the bus word in MemEndian order, little-endian on the bus
void vram_w(VeriteDev* d, uint32_t at, uint32_t v) { *word_at(d, at) = abi::cpu_to_le32(aperture_word(d->aperture, v)); }
uint32_t vram_r(VeriteDev* d, uint32_t at) { return aperture_word(d->aperture, abi::le32_to_cpu(*word_at(d, at))); }

// PT_LOAD segments of the big-endian ELF module into the reserve above the context block; the entry, 0 if unusable
uint32_t elf_load(VeriteDev* d, const uint8_t* img, size_t len) {
    if (len < 52 || img[0] != 0x7f || img[1] != 'E' || img[2] != 'L' || img[3] != 'F' || img[4] != 1 || img[5] != 2) return 0;
    const uint32_t phoff = rd_be32(img + 28), entry = rd_be32(img + 24);
    const uint32_t phsize = rd_be16(img + 42), phnum = rd_be16(img + 44);
    if (phsize != 32 || phoff > len || uint64_t{phnum} * 32 > len - phoff) return 0;
    for (uint32_t i = 0; i < phnum; ++i) {
        const uint8_t* ph = img + phoff + 32 * i;
        const uint32_t off = rd_be32(ph + 4), pa = rd_be32(ph + 12), fsz = rd_be32(ph + 16), msz = rd_be32(ph + 20);
        if (rd_be32(ph) != 1) continue; // PT_LOAD
        if (pa % 4 || fsz > msz || uint64_t{off} + fsz > len || pa < kUcCtx + kUcCtxBytes || uint64_t{pa} + msz > kUcReserve) return 0;
        for (uint32_t j = 0; j < msz; j += 4) vram_w(d, pa + j, j + 4 <= fsz ? rd_be32(img + off + j) : 0u);
        for (uint32_t j = 0; j + 4 <= fsz; j += 4)
            if (vram_r(d, pa + j) != rd_be32(img + off + j)) {
                if (d->ring) usr::KlogLine(*d->ring).s("[verite] microcode verify failed at ").x(pa + j);
                return 0;
            }
    }
    return entry >= kUcCtx + kUcCtxBytes && entry < kUcReserve && !(entry & 3u) ? entry : 0;
}

void drain_output(VeriteDev* d) {
    for (uint32_t i = 0; i < 64 && (reg8(d, kFifoOutValid) & 7u); ++i) (void)r32(d->fifo_out, 0);
}

void lockup(VeriteDev* d, const char* why) {
    ++d->lockups;
    if (d->ring)
        usr::KlogLine(*d->ring).s("[verite] engine lockup (").s(why).s("): status ").x(reg8(d, kStatus), 2).s(" fifo free ")
            .u(reg8(d, kFifoInFree) & 0x1fu).s(" intr ").x(reg16(d, kIntr), 4).s(" cmdptr ").x(reg32(d, kDmaCmdPtr));
    // A stuck engine with display fetch running keeps the memory controller busy: video off for the reset and the reload
    wreg32(d, kCrtcCtl, reg32(d, kCrtcCtl) & ~kCrtcVideoEn);
    risc_hold(d);
    wreg8(d, kMode, static_cast<uint8_t>(reg8(d, kMode) & ~kModeDmaEn));
    dbg_set(d, kDebugSoftReset, 0);
    sleep_ms(d, 1);
    dbg_set(d, kDebugHoldRisc, kDebugSoftReset);
    d->dma_running = d->uc_running = false;
    d->words.clear();
    if (!ucode_install(d, g_fw, g_fw_len)) {
        d->dead = d->base.hw_lost = true;
        if (d->ring) usr::KlogLine(*d->ring).s("[verite] microcode did not start again, drawing disabled");
    }
    wreg32(d, kCrtcCtl, reg32(d, kCrtcCtl) | kCrtcVideoEn);
}

// The list that runs was fetched completely: DMACmdPtr bit 0 clears (as the vendor driver waits)
bool dma_wait(VeriteDev* d) {
    if (!d->dma_running) return true;
    const uint64_t start = now_us(d);
    for (uint32_t polls = 0; reg32(d, kDmaCmdPtr) & 1u; ++polls) {
        if (reg16(d, kIntr) & kIntrDmaErr) return lockup(d, "DMA error"), false;
        if (polls < kSpinPolls) continue;
        if (!d->ring || now_us(d) - start > kLockupUs) return lockup(d, "DMA"), false;
        sleep_ms(d, 1);
    }
    d->dma_running = false;
    return true;
}

void hw_status(FbDev* self, gpu::Vec<char>& out) {
    const VeriteDev* d = dev_of(self);
    auto num = [&](const char* key, uint64_t v) {
        char s[24];
        int n = 0;
        do s[n++] = static_cast<char>('0' + v % 10), v /= 10;
        while (v);
        out.append(" ", 1), out.append(key, __builtin_strlen(key)), out.append("=", 1);
        while (n) out.append(&s[--n], 1);
    };
    num("lists", d->lists), num("list_words", d->list_words), num("state_skips", d->state_skips), num("triangles", d->triangles);
    num("fills", d->fills), num("blits", d->blits), num("lockups", d->lockups);
}

// Memory size as the X driver finds it: the first megabyte that aliases 0 or does not keep a pattern; raw words, so the
// MemEndian mode does not matter
uint32_t probe_vram(VeriteDev* d, uint64_t bar) {
    volatile uint32_t* m = d->mem;
    const uint32_t start = 0x12345678u, pattern = 0xf5faaf5fu, w0 = m[0];
    uint32_t off = 1u << 20;
    m[0] = start;
    for (; off < bar; off += 1u << 20) {
        const uint32_t v = m[off / 4];
        if (v == start) break;
        m[off / 4] = v ^ pattern;
        const bool kept = m[off / 4] == (v ^ pattern) && m[0] == start;
        m[off / 4] = v;
        if (!kept) break;
    }
    m[0] = w0;
    return off;
}

} // namespace

void sleep_ms(VeriteDev* d, uint32_t ms) {
    if (d->ring) usr::sleep_ms(*d->ring, ms);
}
uint64_t now_us(VeriteDev* d) { return d->ring ? usr::clock_us(*d->ring) : 0; }

uint32_t aperture_word(uint32_t m, uint32_t v) {
    switch (m & 3u) {
    case 1: return __builtin_bswap32(v);
    case 2: return (v & 0x00ff00ffu) << 8 | (v >> 8 & 0x00ff00ffu);
    case 3: return v >> 16 | v << 16;
    default: return v;
    }
}

// The engine keeps the left pixel in the high bits of a word; a host load of the bus word is byte reversed on big-endian
uint32_t aperture_for(uint32_t cpp) {
    if (abi::is_big_endian()) return 1;
    return cpp == 4 ? 0u : cpp == 2 ? 3u : 1u;
}

// The CPU's view of local memory; writes through the old mode are done first
void set_aperture(VeriteDev* d, uint32_t m) {
    (void)d->mem[0];
    d->aperture = m;
    wreg8(d, kMemEndian, static_cast<uint8_t>(m));
}

// Held once the pixel, triangle and fill engines idle; a RISC that does not stop is reset (the memory setup stays)
bool risc_hold(VeriteDev* d) {
    dbg_set(d, kDebugHoldRisc, 0);
    if (poll8(d, kStatus, kStatusHeld, kStatusHeld)) return true;
    wreg8(d, kMode, static_cast<uint8_t>(reg8(d, kMode) & ~kModeDmaEn));
    dbg_set(d, kDebugSoftReset | kDebugHoldRisc, 0);
    sleep_ms(d, 1);
    dbg_set(d, kDebugHoldRisc, kDebugSoftReset);
    d->uc_running = d->dma_running = false;
    return poll8(d, kStatus, kStatusHeld, kStatusHeld);
}

// Loads the GL module and enters it like the X driver's monitor (%128 = 0: first init, %129: the context block, ra: a
// halt trap); the RISC then waits in its dispatch loop
bool ucode_install(VeriteDev* d, const uint8_t* img, size_t len) {
    d->uc_running = false;
    if (!img || !d->has_3d || !risc_hold(d)) return false;
    wreg8(d, kMode, static_cast<uint8_t>(reg8(d, kMode) & ~kModeDmaEn));
    const uint32_t entry = elf_load(d, img, len);
    if (!entry) return false;
    vram_w(d, kUcHalt, kOpHalt << 24 | 0x42);
    for (uint32_t i = 0; i < kUcCtxBytes; i += 4) vram_w(d, kUcCtx + i, 0); // garbage there derails context_init
    (void)d->mem[0];
    bool ok = flush_icache(d) && write_rf(d, 128, 0) && write_rf(d, 129, kUcCtx) && write_rf(d, kRiscSp, kUcStack) &&
              write_rf(d, kRiscRa, kUcHalt) && force(d, 0) && force(d, 0) && force(d, 0) && force(d, kOpJmp << 24 | entry >> 2) &&
              force(d, 0);
    if (!ok) return false;
    wreg16(d, kIntr, kIntrHalt | kIntrFifoErr | kIntrDmaErr);
    wreg8(d, kLowWaterMark, 15); // the bus master asks for the next burst at 16 free entries
    dbg_set(d, 0, kDebugHoldRisc);
    if (!poll8(d, kStatus, kStatusInStall | kStatusHalted, kStatusInStall)) {
        if (d->ring) usr::KlogLine(*d->ring).s("[verite] microcode did not start, status ").x(reg8(d, kStatus), 2);
        return false;
    }
    pe_forget(d);
    d->uc_running = true;
    return true;
}

void pe_forget(VeriteDev* d) {
    d->pe_valid = d->pe_valid_hi = 0;
    d->uv_valid = d->uv_offset_zero = false;
    d->prev_cmd = 0;
}

void cmd(VeriteDev* d, uint32_t w) {
    if (d->words.size() >= kDmaBufBytes / 4) list_kick(d);
    if (!d->words.push(w)) d->dead = true;
}

void cmd_words(VeriteDev* d, const uint32_t* w, uint32_t n) {
    for (uint32_t i = 0; i < n; ++i) cmd(d, w[i]);
}

// Pixel engine register through state group 1; the microcode keeps it until the next write
void spr(VeriteDev* d, uint32_t reg, uint32_t v) {
    uint32_t& valid = reg < 32 ? d->pe_valid : d->pe_valid_hi;
    const uint32_t b = 1u << (reg & 31u);
    if ((valid & b) && d->pe[reg] == v) return (void)++d->state_skips;
    d->pe[reg] = v, valid |= b;
    cmd(d, state_word(kGroupSpr, 0, reg));
    cmd(d, v);
}

// U and V scale of the microcode (16.16 texels across the coordinate range 0..1), offsets 0
void uv_scale(VeriteDev* d, uint32_t u, uint32_t v) {
    if (!d->uv_offset_zero) {
        cmd(d, state_word(kGroupUvOffset, 0, 0)), cmd(d, 0);
        cmd(d, state_word(kGroupUvOffset, 0, 1)), cmd(d, 0);
        d->uv_offset_zero = true;
    }
    if (d->uv_valid && d->uv_scale[0] == u && d->uv_scale[1] == v) return (void)++d->state_skips;
    cmd(d, state_word(kGroupUvScale, 0, 0)), cmd(d, u);
    cmd(d, state_word(kGroupUvScale, 0, 1)), cmd(d, v);
    d->uv_scale[0] = u, d->uv_scale[1] = v, d->uv_valid = true;
}

// The words so far as one bus master list in the free half; CPU FIFO stores while the display fetches lock the card up
void list_kick(VeriteDev* d) {
    if (d->words.empty()) return;
    if (d->dead || !dma_wait(d) || !d->uc_running) return d->words.clear();
    const uint32_t n = static_cast<uint32_t>(d->words.size());
    const uint32_t off = kDmaPairBlock + d->half * kDmaBufBytes;
    volatile uint32_t* buf = reinterpret_cast<volatile uint32_t*>(d->dma_va + off);
    for (uint32_t i = 0; i < n; ++i) buf[i] = abi::cpu_to_le32(d->words[i]);
    volatile uint32_t* pairs = reinterpret_cast<volatile uint32_t*>(d->dma_va);
    pairs[0] = abi::cpu_to_le32(d->dma_pa + off);
    pairs[1] = abi::cpu_to_le32(n << 2);
    pairs[2] = 0;
    pairs[3] = abi::cpu_to_le32(kDmaLink); // a link to nothing ends the chain
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    wreg8(d, kMode, static_cast<uint8_t>(reg8(d, kMode) | kModeDmaEn));
    wreg32(d, kDmaCmdPtr, d->dma_pa);
    d->dma_running = true;
    d->half ^= 1u;
    ++d->lists, d->list_words += n;
    d->words.clear();
}

bool engine_idle(VeriteDev* d) {
    drain_output(d); // the RISC must never stall on a full output FIFO
    constexpr uint8_t idle = kStatusIdle | kStatusPixelIdle | kStatusFillIdle;
    return (reg8(d, kStatus) & idle) == idle && (reg8(d, kFifoInFree) & 0x1fu) == kFifoEntries &&
           !(reg8(d, kMemEndian) & kMemEndianDmaBusy) && !(reg32(d, kDmaCmdPtr) & 1u);
}

void verite_flush(FbDev* self) { list_kick(dev_of(self)); }

void verite_wait_idle(FbDev* self) {
    VeriteDev* d = dev_of(self);
    list_kick(d);
    if (!d->uc_running) return;
    const uint64_t start = now_us(d);
    for (uint32_t polls = 0; !engine_idle(d); ++polls) {
        if (polls < kSpinPolls) continue;
        if (!d->ring || now_us(d) - start > kLockupUs) return lockup(d, "idle");
        sleep_ms(d, 1);
    }
    d->dma_running = false;
}

} // namespace fb::verite

namespace fb {
using namespace verite;

FbDev* probe_rendition_verite_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    // V2x00: BAR0 local memory, BAR1 I/O, BAR2 FIFO windows and registers
    // V1000: BAR0 local memory, BAR1 256-byte I/O registers (BAR2 MMIO if present)
    if (p.device != kDevV1000 && p.device != kDevV2x00) return nullptr;
    const bool v1000 = p.device == kDevV1000;
    const uintptr_t fb_va = abi::pci_bar_va(p, 0), mmio = abi::pci_bar_va(p, 2);
    const bool has_mmio = mmio != 0 && p.bar[2].map_size >= kMmioSize;
    uint16_t io_port = 0;
    for (uint32_t i = 0; i < abi::kPciNumBars; ++i)
        if (abi::pci_bar_is_io(p, i)) io_port = abi::pci_bar_port(p, i);
    if (!fb_va) return nullptr;
    if (!v1000 && !has_mmio) return nullptr;
    if (v1000 && !has_mmio && (!kHasPortIo || !io_port)) return nullptr;

    VeriteDev& d = g_verite;
    d = VeriteDev{};
    d.ring = &ring, d.device = p.device, d.revision = p.rev, d.io_port = io_port;
    if (has_mmio) d.regs = mmio + kRegBase, d.fifo_out = mmio + kFifoSwapB3B0;
    d.has_3d = !v1000;
    d.uc_reserve = d.has_3d ? kUcReserve : 0u;
    d.base.name = v1000 ? "rendition-v1000" : "rendition-verite";
    d.mem = reinterpret_cast<volatile uint32_t*>(fb_va);
    d.vram = probe_vram(&d, p.bar[0].map_size);
    if (d.vram < 2u << 20) return nullptr;
    // V2x00: gpu-srv sees local memory from behind the microcode reserve (v2000gl.uc is linked at 0x8000)
    // V1000: no GL microcode loaded, all local memory is available to gpu-srv
    d.base.pixels = d.mem + d.uc_reserve / 4;
    usr::KlogLine(ring).s("[verite] ").s(v1000 ? "V1000" : "V2x00").s(" rev ").u(d.revision).s(", ").u(d.vram >> 20).s(" MB")
        .s(v1000 && !has_mmio ? " (I/O BAR1)" : "");

    // Command lists from system memory below 4 GiB (V2x00 only; V1000 has no triangle engine / v1000gl.uc path)
    if (d.has_3d) {
        uint64_t pa = 0, va = 0;
        const uint32_t total = 2 * kDmaPairBlock + 2 * kDmaBufBytes;
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, total, 0, 131);
        sq.aux[0] = reinterpret_cast<uintptr_t>(&pa);
        sq.aux[1] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(ring, sq) == 0 && pa && va && pa + total <= 0xffffffffull) {
            const uint32_t skip = static_cast<uint32_t>(-pa & (kDmaPairBlock - 1)); // the pair block on its 16 KiB boundary
            d.dma_va = static_cast<uintptr_t>(va) + skip, d.dma_pa = static_cast<uint32_t>(pa) + skip;
        }
    }

    d.base.vram_bytes = d.vram - d.uc_reserve;
    d.base.hw_present = true;
    d.base.hw_status = hw_status;
    d.base.hw_flush = verite_flush, d.base.hw_wait_idle = verite_wait_idle;
    d.base.hw_set_mode = verite_hw_set_mode, d.base.hw_set_scanout = verite_hw_set_scanout;
    d.base.scanout_align = 4096;
    // V1000 supports 8/16/32 bpp (xf86-video-rendition rejects 15 bpp on V1000); V2x00 adds 15 bpp; neither has packed 24 bpp
    d.base.depths = v1000 ? (kDepth8 | kDepth16 | kDepth32) : (kDepth8 | kDepth15 | kDepth16 | kDepth32);
    if (!verite_display_init(&d)) return nullptr;

    if (!d.has_3d) {
        usr::KlogLine(ring).s("[verite] V1000 display-only mode (no V1000 3D microcode)");
        return &d.base;
    }

    fw::Reader rd(ring);
    uint8_t* img = nullptr;
    size_t len = 0;
    if (!d.dma_va) usr::KlogLine(ring).s("[verite] no DMA memory, no acceleration");
    else if (!rd.load(kUcFile, &img, &len, 64, 1u << 20)) usr::KlogLine(ring).s("[verite] ").s(kUcFile).s(" not found, no acceleration");
    else if (g_fw = img, g_fw_len = len; !ucode_install(&d, img, len)) usr::KlogLine(ring).s("[verite] microcode did not start, no acceleration");
    if (d.uc_running) {
        d.base.hw_2d_accel = d.base.hw_3d_accel = true;
        init_2d(d.base);
        init_pipe(d.base);
    }
    return &d.base;
}

} // namespace fb
