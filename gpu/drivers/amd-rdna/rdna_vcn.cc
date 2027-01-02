// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Navi 23 VCN3, PSP-managed dynamic power gating and hardware video rings.
// Register sequence from AMD's vcn_v3_0.c, VMID 0 private VRAM only.
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/amd-rdna/rdna_vcn_packets.h"
#include "drivers/amd-rdna/rdna_hevc.h"
#include "drivers/amd-rdna/rdna_av1.h"
#include "drivers/amd-rdna/rdna_enc_packets.h"

namespace fb::rdna {
namespace vcn {
static uint8_t* cpu(Device& d, uint32_t offset) {
    return reinterpret_cast<uint8_t*>(d.vram + offset);
}

static uint32_t load(Device& d, uint32_t offset) {
    d.invalidate();
    return *reinterpret_cast<volatile uint32_t*>(cpu(d, offset));
}

// Each command page stays private until its fence retires. The shared ring
// holds create, up to eight pictures and destroy per session.
static void enqueue(Device& d, uint32_t page, uint32_t seq, const Buffer& cmd) {
    auto& v = d.vcn;
    auto packet = dispatch(d.mc + page, cmd.count, seq);
    __builtin_memset(cpu(d, page + fence), 0, 4);
    __builtin_memcpy(cpu(d, page + ib), cmd.words, cmd.count * 4);
    __builtin_memcpy(cpu(d, v.allocation + ring + v.tail * 4), packet.words, packet.count * 4);
    v.tail = (v.tail + packet.count) % ring_words;
    *reinterpret_cast<uint32_t*>(cpu(d, v.allocation + shared + 52)) = v.tail;
    d.flush();
    d.write(v.base + 0x16, v.tail);
    d.write(v.base + 0x2e1, v.tail);
}

// Only change power requests on a fresh SMU setup owned by this server.
static bool video_active(Device& d, bool active) {
    auto& v = d.vcn;
    const auto& s = d.smu;
    if (s.dpm_step != 6 || d.base.hw_lost) return true;
    // With fabric DPM, the JPEG request holds both fabric and SoC high
    // for VCN. Let firmware arbitrate with graphics clock requests.
    if (s.features & (1u << 4)) {
        if (v.decoder.jpeg_slots && (s.features & (1u << 22)) && active == v.jpeg_idle) {
            if (smu_message(d, active ? 0x2c : 0x2d, 0) != 1) return !active;
            v.jpeg_idle = !active;
        }
        return true;
    }
    // Without fabric DPM, request a soft SOCCLK floor for video alone.
    if (!(s.features & (1u << 5))) return true;
    constexpr uint32_t soc = 1u << 16;
    if (!v.soc_min) {
        uint32_t lo, hi;
        if (!active || smu_message(d, 0x1d, soc, &lo) != 1 ||
            smu_message(d, 0x1e, soc, &hi) != 1 || !lo || lo >= hi || hi > 2000) return true;
        v.soc_min = v.soc_floor = lo;
        v.soc_max = hi;
    }
    const auto target = active ? v.soc_max : v.soc_min;
    if (v.soc_floor != target && smu_message(d, 0x19, soc | target) == 1) v.soc_floor = target;
    return true;
}

static void release_if_idle(Device& d) {
    auto& v = d.vcn;
    if (v.enc.bytes || v.lost) return;
    for (const auto& stream : v.streams) if (stream.bytes) return;
    video_active(d, false);
    *reinterpret_cast<volatile uint32_t*>(cpu(d, v.allocation + live)) = 0;
    d.flush();
}

static bool reap(void* opaque);

static void close(void* opaque, unsigned stream) {
    auto& d = *static_cast<Device*>(opaque);
    auto& v = d.vcn.streams[stream];
    if (!v.session || d.vcn.lost) return;
    const uint32_t start = v.start;
    // JPEG jobs are stateless. The last fence on that FIFO covers every
    // prior picture and replaces the video session's destroy command.
    if (v.jpeg) {
        v.retiring = v.last_seq;
        v.session = 0;
        v.closed = usr::clock_us(*d.ring);
        d.vcn.decoder.reap = reap;
        return;
    }
    Header msg{40, 40, 0, 2, v.session, 0, {}};
    __builtin_memcpy(cpu(d, start + destroy), &msg, sizeof(msg));
    v.retiring = v.session;
    v.session = 0;
    v.closed = usr::clock_us(*d.ring);
    d.vcn.decoder.reap = reap;
    enqueue(d, start + destroy, v.retiring, commands(d.mc + start, destroy));
}

static int32_t poll(Device& d, uint32_t page, uint32_t seq, uint64_t since) {
    if (d.vcn.lost) return abi::kErrIo;
    if (load(d, page + fence) == seq) return 0;
    if (usr::clock_us(*d.ring) - since < 2000000) return abi::kErrAgain;
    d.vcn.lost = true;
    return abi::kErrIo;
}

// A dead engine may still DMA. Quarantine its allocations until reset.
static bool reap(void* opaque) {
    auto& d = *static_cast<Device*>(opaque);
    bool pending = false;
    for (auto& v : d.vcn.streams) {
        if (!v.retiring) continue;
        const auto rc = poll(d, v.jpeg ? v.last_page : v.start + destroy, v.retiring, v.closed);
        if (rc == abi::kErrAgain) {
            pending = true;
            continue;
        }
        if (rc || d.base.hw_lost) {
            d.vcn.lost = true;
            d.vcn.decoder.reap = nullptr;
            return false;
        }
        const uint64_t origin = reinterpret_cast<uintptr_t>(d.base.pixels) - d.vram;
        if (v.high) d.base.high_give(&d.base, v.high, v.mem.dpb_bytes);
        d.base.vram_give(&d.base, v.start - origin, v.bytes);
        v = {};
    }
    if (!pending) {
        d.vcn.decoder.reap = nullptr;
        release_if_idle(d);
    }
    return pending;
}

static int32_t allocate(Device& d, Vcn::Stream& v, Layout mem) {
    auto& fb = d.base;
    if (!fb.vram_take || !fb.vram_give || fb.hw_lost) return abi::kErrIo;
    // Reconstructed frames never need CPU mapping. Prefer the high heap
    // when the graphics queue can clear it, otherwise use visible VRAM.
    uint64_t high = 0, off = 0;
    if (mem.dpb_bytes && fb.high_take && fb.high_give && fb.high_write && d.wait_gfx)
        high = fb.high_take(&fb, mem.dpb_bytes);
    const uint32_t bytes = mem.bytes() + (high ? 0 : mem.dpb_bytes);
    if (!fb.vram_take(&fb, bytes, 65536, off)) {
        if (high) fb.high_give(&fb, high, mem.dpb_bytes);
        return abi::kErrNoMem;
    }
    const uint64_t origin = reinterpret_cast<uintptr_t>(fb.pixels) - d.vram;
    if (!video_active(d, true)) {
        fb.vram_give(&fb, off, bytes);
        if (high) fb.high_give(&fb, high, mem.dpb_bytes);
        return abi::kErrIo;
    }
    v.mem = mem;
    v.start = origin + off;
    v.bytes = bytes;
    *reinterpret_cast<volatile uint32_t*>(cpu(d, d.vcn.allocation + live)) = live_magic;
    d.flush();
    __builtin_memset(cpu(d, v.start), 0, bytes);
    // The graphics queue checks gpu_range on each clear. Publish the private
    // exclusion after this trusted upload, before returning to client IPC.
    const bool cleared = !high || (fb.high_write(&fb, high, nullptr, mem.dpb_bytes) && d.wait_gfx(d));
    v.high = high;
    if (!cleared) {
        d.vcn.lost = true;
        return abi::kErrIo;
    }
    return 0;
}

template<class T>
static void message(Device& d, uint32_t page, const T& msg) {
    static_assert(sizeof(T) <= ib);
    __builtin_memcpy(cpu(d, page), &msg, sizeof(msg));
}

static int32_t submit(void* opaque, unsigned i, const gpu::video::AccessUnit& pic,
                      const gpu::video::AccessUnit& prev, const uint8_t* data, uint32_t seq) {
    using gpu::video::Codec;
    auto& d = *static_cast<Device*>(opaque);
    if (d.vcn.lost) return abi::kErrIo;
    const auto& h = pic.info();
    const bool av1 = pic.codec == Codec::Av1;
    if (i >= streams * slots || (av1 && i % slots >= av1_slots)) return abi::kErrInval;
    const unsigned stream = i / slots;
    auto& v = d.vcn.streams[stream];
    if (v.retiring) return abi::kErrAgain;
    if (pic.codec == Codec::Jpeg) {
        if (i % slots >= 2) return abi::kErrInval;
        if (!v.session) {
            const uint32_t target = h.plane_offset(h.planes(), row_pitch(h), h.height);
            if (int32_t rc = allocate(d, v, {0, 0, align64k(output + target), 2})) return rc;
            v.jpeg = true;
            v.session = stream + 1;
        }
        const uint32_t page = d.vcn.page(i);
        __builtin_memcpy(cpu(d, page + bitstream), data, pic.size);
        __builtin_memset(cpu(d, page + bitstream + pic.size), 0, -pic.size & 127u);
        __builtin_memset(cpu(d, page + fence), 0, 4);
        v.submitted[i % slots] = usr::clock_us(*d.ring);
        if (!jpeg_submit(d, page, seq, pic.size, h)) {
            d.vcn.lost = true;
            return abi::kErrIo;
        }
        v.last_seq = seq;
        v.last_page = page;
        return 0;
    }
    const uint32_t type = av1 ? 0x13 : pic.codec == Codec::Hevc ? 0x10 : 7;
    if (!v.session) {
        if (int32_t rc = allocate(d, v, layout(type, h))) return rc;
        const uint32_t start = v.start;
        if (av1) seed_av1(cpu(d, start + hardware));
        v.session = stream + 1;
        struct {
            Header header;
            uint32_t stream, flags, width, height;
        } msg{{40, 56, 1, 0, v.session, 0, {1, 40, 16, 0}}, type, 0, h.width, h.height};
        message(d, start + create, msg);
        enqueue(d, start + create, v.session, commands(d.mc + start, create));
    }
    if (i % slots >= v.mem.pages) return abi::kErrInval;
    const uint32_t page = d.vcn.page(i);
    switch (pic.codec) {
    case Codec::Jpeg: return abi::kErrInval;
    case Codec::Vp9:
    case Codec::Mpeg2:
    case Codec::Mpeg4:
    case Codec::Vc1: return abi::kErrNotImpl;
    case Codec::H264:
        message(d, page, picture(v.session, seq, pic.avc, prev.avc.state));
        __builtin_memset(cpu(d, page + scaling), 16, 224);
        break;
    case Codec::Hevc:
        message(d, page, hevc_picture(v.session, seq, pic.hevc, prev.hevc, pic.size));
        __builtin_memset(cpu(d, page + scaling), 16, 992);
        break;
    case Codec::Av1:
        message(d, page, av1_picture(v.session, seq, pic.av1, prev.av1, pic.size));
        break;
    }
    uint32_t report[11]{44, 44};
    __builtin_memcpy(cpu(d, page + feedback), report, sizeof(report));
    __builtin_memcpy(cpu(d, page + bitstream), data, pic.size);
    __builtin_memset(cpu(d, page + bitstream + pic.size), 0, -pic.size & 127u);
    v.submitted[i % slots] = usr::clock_us(*d.ring);
    const uint64_t base = d.mc + v.start;
    const uint64_t dpb = v.high ? d.buffer_address(v.high) : base + v.mem.bytes();
    enqueue(d, page, seq, commands(base, page - v.start, dpb, av1));
    return 0;
}

static int32_t complete(void* opaque, unsigned i, uint32_t seq, gpu::video::Output target, const gpu::video::FrameInfo& h) {
    auto& d = *static_cast<Device*>(opaque);
    uint32_t page = d.vcn.page(i);
    if (int32_t rc = poll(d, page, seq, d.vcn.streams[i / slots].submitted[i % slots])) return rc;
    if (!d.vcn.streams[i / slots].jpeg && load(d, page + feedback + 24)) return abi::kErrIo;
    const uint32_t src = page + output, stride = row_pitch(h);
    if (target.width || target.gpu != UINT64_MAX)
        return video_output(d, src, stride, target, h) ? 0 : abi::kErrIo;
    if (target.cpu && !h.copy_planes(stride, [&](uint32_t from, uint32_t to, uint32_t bytes, uint32_t rows) {
        for (unsigned y = 0; y < rows; ++y)
            readback(d, target.cpu + to + y * bytes, cpu(d, src + from + y * stride), bytes);
        return true;
    })) return abi::kErrInval;
    return 0;
}
} // namespace vcn

namespace venc {
// VCN 3.0 DPG loses both encode queues on power down. Restore them in
// the unused part of the 1 MiB firmware allocation for each transaction.
// See AMD vcn_v3_0_pause_dpg_mode and vcn_v2_0_enc_ring_emit_{ib,fence}.
using vcn::cpu;
constexpr uint32_t rb = 0xe0000, rb_bytes = 16384, command = rb + 2 * rb_bytes;
constexpr uint32_t max_words = 4096, done = command + max_words * 4;
static_assert(done + 4 <= vcn::live);

static void resume(Device& d) {
    const auto pause = d.vcn.base + 0x14;
    d.write(pause, d.read(pause) & ~12u);
    (void)d.read(pause);
}

enum class PauseResult { kOk, kBusy, kFault };

static PauseResult pause(Device& d) {
    auto& v = d.vcn;
    const uint32_t power = v.base + 4, ctl = v.base + 0x14;
    v.enc.stage = 1;
    // Wait for the decode ring to drain before touching its pointer state.
    if (!d.wait(power, 3, 1, 100000)) return PauseResult::kBusy;
    d.write(ctl, (d.read(ctl) & ~8u) | 4u);
    if (!d.wait(ctl, 8, 8, 100000)) return PauseResult::kFault;
    v.enc.stage = 2;
    d.write(power, d.read(power) | (1u << 31));
    for (unsigned i = 0; i < 2; ++i) {
        const uint64_t addr = d.mc + v.allocation + rb + i * rb_bytes;
        const uint32_t reg = v.base + 0xaa + i * 5;
        auto* mode = cpu(d, v.allocation + vcn::shared + 58 + i);
        *mode = 1; // FW_QUEUE_RING_RESET
        d.flush();
        d.write(reg, uint32_t(addr));
        d.write(reg + 1, addr >> 32);
        d.write(reg + 2, rb_bytes / 4);
        d.write(reg + 3, 0);
        d.write(reg + 4, 0);
        *mode = 0;
        d.flush();
    }
    d.write(v.base + 0x2e0, vcn::load(d, v.allocation + vcn::shared + 48));
    d.write(v.base + 0x2e1, v.tail);
    d.write(power, d.read(power) & ~(1u << 31));
    if (!d.wait(power, 3, 2, 100000)) return PauseResult::kFault;
    v.enc.stage = 3;
    return PauseResult::kOk;
}

// Submit one task at a time. The fence is written by firmware after the IB;
// checking RPTR as well leaves no pending END when DPG is resumed.
static bool run(Device& d, uint32_t index, uint32_t length) {
    const auto& v = d.vcn;
    const uint64_t base = d.mc + v.allocation;
    const uint64_t fence = base + done;
    const uint64_t ib = base + command;
    const uint32_t seq = index + 1;
    uint32_t packet[16]{};
    if (length) {
        packet[0] = 2; // VCN_ENC_CMD_IB, VMID 0
        packet[2] = uint32_t(ib);
        packet[3] = ib >> 32;
        packet[4] = length;
    }
    packet[5] = 3; // VCN_ENC_CMD_FENCE
    packet[6] = uint32_t(fence);
    packet[7] = fence >> 32;
    packet[8] = seq;
    packet[9] = 1; // VCN_ENC_CMD_END
    __builtin_memset(cpu(d, v.allocation + done), 0, 4);
    __builtin_memcpy(cpu(d, v.allocation + rb + index * sizeof(packet)), packet, sizeof(packet));
    d.flush();
    d.write(v.base + 0xae, seq * 16);
    for (unsigned i = 0; i < 10000; ++i) {
        if (vcn::load(d, v.allocation + done) == seq)
            return d.wait(v.base + 0xad, ~0u, seq * 16, 100000);
        d.delay(50);
    }
    return false;
}

static int32_t encode(void* opaque, const gpu::video::EncodeJob& job, uint32_t& written) {
    auto& d = *static_cast<Device*>(opaque);
    auto& fb = d.base;
    auto& v = d.vcn;
    auto& e = v.enc;
    if (v.lost || fb.hw_lost || e.bytes || !fb.vram_take || !fb.vram_give) return abi::kErrIo;
    const auto mem = layout(job.width, job.height, job.capacity);
    gpu::Vec<uint32_t> words;
    uint64_t off = 0;
    if (!mem.bytes || !words.resize(max_words) || !fb.vram_take(&fb, mem.bytes, 65536, off)) return abi::kErrNoMem;
    const uint64_t start = reinterpret_cast<uintptr_t>(fb.pixels) - d.vram + off;
    unsigned used = 0, count[3]{};
    if (d.mc + start + mem.bytes > (1ull << 40) ||
        !build(words.data(), max_words, used, d.mc + start, mem, job.width, job.height, job.qp, job.capacity, count) ||
        used > max_words || count[0] + count[1] + count[2] != used) {
        fb.vram_give(&fb, off, mem.bytes);
        return abi::kErrInval;
    }
    if (!vcn::video_active(d, true)) {
        fb.vram_give(&fb, off, mem.bytes);
        return abi::kErrIo;
    }
    e.offset = off;
    e.bytes = mem.bytes;
    auto* data = cpu(d, start);
    __builtin_memset(data, 0, mem.bytes);
    const uint32_t rows = (job.height + 15) & ~15u;
    for (unsigned plane = 0; plane < 2; ++plane) {
        const auto* src = job.nv12 + (plane ? job.width * job.height : 0);
        auto* dst = data + (plane ? mem.uv : mem.input);
        for (unsigned y = 0; y < (rows >> plane); ++y) {
            __builtin_memcpy(dst, src, job.width);
            dst += mem.pitch;
            if (y + 1 < (job.height >> plane)) src += job.width;
        }
    }
    *reinterpret_cast<volatile uint32_t*>(cpu(d, v.allocation + vcn::live)) = vcn::live_magic;
    d.flush();
    const PauseResult paused = pause(d);
    if (paused == PauseResult::kFault) {
        v.lost = true;
        return abi::kErrIo;
    }
    int32_t rc = abi::kErrAgain;
    if (paused == PauseResult::kOk) {
        unsigned pos = 0;
        for (unsigned i = 0; i < 3; ++i) {
            __builtin_memcpy(cpu(d, v.allocation + command), words.data() + pos, count[i] * 4);
            if (!run(d, i, count[i])) {
                // A stalled engine may still DMA. Keep its private range and
                // live marker until reboot, as for a failed decoder fence.
                e.stage = 5 + i;
                v.lost = true;
                return abi::kErrIo;
            }
            pos += count[i];
        }
        e.stage = 4;
        d.invalidate();
        uint32_t feedback[16];
        __builtin_memcpy(feedback, data + mem.feedback, sizeof(feedback));
        // Feedback[8] counts trailing alignment bytes. The AUD starts at
        // the bitstream base even when the firmware pads the last dword.
        const uint32_t n = output_bytes(feedback);
        const uint8_t* stream = data + mem.output;
        constexpr auto& aud = gpu::video::avc_aud;
        rc = abi::kErrIo;
        if (n > sizeof(aud) && feedback[6] <= job.capacity && !__builtin_memcmp(stream, aud, sizeof(aud))) {
            readback(d, job.output, stream, n);
            written = n;
            rc = 0;
        }
    }
    resume(d);
    fb.vram_give(&fb, off, e.bytes);
    e.bytes = 0;
    vcn::release_if_idle(d);
    return rc;
}

static void start(Device& d) {
    auto& e = d.vcn.enc;
    const PauseResult paused = pause(d);
    if (paused == PauseResult::kOk && run(d, 0, 0)) {
        e.stage = 4;
        e.api = {&d, encode, 2};
        d.base.encoder = &e.api;
        resume(d);
    } else if (paused == PauseResult::kBusy) {
        resume(d);
    } else {
        d.vcn.lost = true;
    }
}
} // namespace venc

void vcn_start(Device& d) {
    using namespace vcn;
    auto& v = d.vcn;
    v.stage = 1;
    const auto* ip = d.ip.find(kHwVcn);
    v.base = d.ip.base(kHwVcn, 1);
    const uint64_t base = d.mc + v.allocation;
    if (!ip || ip->version() != ip_version(3, 0, 16) || ip->harvest || v.base != 0x7e00 ||
        !v.firmware || !v.allocation || base + allocation_bytes > (1ull << 40) ||
        d.ip.version(kHwMp1) != ip_version(11, 0, 12)) return;
    v.stage = 2;
    // PowerUpVcn is only valid with SMU11 FEATURE_MM_DPM_PG enabled.
    if ((d.smu.features & (1u << 22)) && smu_message(d, 0x2a, 0) != 1) return;
    auto write = [&](uint32_t r, uint32_t value) { d.write(v.base + r, value); };
    auto modify = [&](uint32_t r, uint32_t clear, uint32_t set) {
        write(r, (d.read(v.base + r) & ~clear) | set);
    };
    v.stage = 3;
    __builtin_memset(cpu(d, v.allocation), 0, allocation_bytes);
    *reinterpret_cast<uint32_t*>(cpu(d, v.allocation + shared)) = 0xb40;
    modify(4, 3, 1);
    modify(4, 0, 0x104); // PG_MODE, PG_EN

    // The PSP validates a fixed list of internal VCN register/value pairs.
    // It supplies protected firmware and stack addresses itself.
    uint32_t image[80]{};
    unsigned n = 0;
    auto reg = [&](uint32_t r, uint32_t value) {
        image[n++] = r < 0x80 ? 0xc000 + r : r - 0x80;
        image[n++] = value;
    };
    // CGC clocks, VCPU reset and master interrupt mask.
    reg(0x8a, 0x105);
    reg(0x88, 0);
    reg(0x8c, 1);
    reg(0x8e, 0);
    reg(0x156, 0x1ff00200);
    reg(0xa1, 0);
    // LMI coherency and MPC replacement / mux configuration.
    reg(0x4a8, 0x307308);
    reg(0x2cc, 0x10);
    reg(0x2ce, 0x040c2040);
    reg(0x2d0, 0x040c2040);
    reg(0x2d2, 0x88);
    auto window = [&](uint32_t bar, uint32_t offset, uint64_t addr, uint32_t bytes) {
        reg(bar, uint32_t(addr));
        reg(bar + 1, addr >> 32);
        reg(offset, 0);
        reg(offset + 1, bytes);
    };
    window(0x43c, 0x140, 0, 0);
    window(0x468, 0x142, 0, context - stack);
    window(0x46c, 0x144, base + context, shared - context);
    window(0x438, 0x152, base + shared, 4096);
    reg(0x4a, d.read(d.regs.gb_addr_config));
    // RBC IB checks, LMI arbitration and VCPU reset release.
    reg(0x26c, 0x10);
    reg(0x26b, 3);
    reg(0x4a6, 0);
    reg(0xc6, 0);
    reg(0x156, 0x0ff00200);
    reg(0xa1, 2);
    reg(0x156, 0x0ff00200); // trailing entry required by PSP size check
    constexpr uint32_t sram = 0xa1000;
    __builtin_memcpy(cpu(d, v.allocation + sram), image, n * 4);
    d.flush();
    v.stage = 4;
    if (!vcn_load_sram(d, base + sram, n * 4)) return;
    v.stage = 5;
    write(0x2de, 0x1101010e); // RBC_RB_CNTL, 16 KiB ring with software RPTR reset
    modify(4, 0, 0x80000000); // stall DPG across ring reset
    write(0x2e6, 0);
    write(0x2df, (base + ring) >> 34);
    *cpu(d, v.allocation + shared + 57) = 1; // multi_queue.decode_queue_mode, ring reset
    d.flush();
    write(0x432, uint32_t(base + ring));
    write(0x433, (base + ring) >> 32);
    write(0x2e0, 0);
    write(0x16, 0);
    write(0x2e1, 0);
    *cpu(d, v.allocation + shared + 57) = 0;
    d.flush();

    modify(4, 0x80000000, 0);
    (void)d.read(v.base + 4);
    // Verify command fetch and DMA writeback before advertising the API.
    Buffer nop;
    nop.pad(16);
    enqueue(d, v.allocation + probe, 1, nop);
    for (unsigned retry = 0; retry < 1000; ++retry) {
        if (load(d, v.allocation + probe + fence) == 1) {
            v.stage = 6;
            v.decoder.h264_slots = v.decoder.hevc_slots = slots;
            v.decoder.av1_slots = av1_slots;
            v.decoder.av1_mono = true;
            if (jpeg_start(d)) v.decoder.jpeg_slots = 2;
            v.decoder.hevc10 = v.decoder.av1_10 = true;
            v.decoder.device = &d;
            v.decoder.submit = submit;
            v.decoder.complete = complete;
            v.decoder.close = vcn::close;
            d.base.video = &v.decoder;
            venc::start(d);
            if (!v.lost) video_active(d, false);
            return;
        }
        d.delay(100);
    }
    v.lost = true;
}
} // namespace fb::rdna
