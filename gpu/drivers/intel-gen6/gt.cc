// Intel Gen6 to Gen7.5 GT power and clocks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen6.h"
#include "drivers/intel-common/render.h"
#include "regs.h"

#include "core/i2c.h"

namespace fb::gen6 {

namespace {

constexpr uint32_t kAckUs = 50000;
constexpr uint32_t kStepMhz = 50;

template <class... T> void add(gpu::Vec<char>& out, const char* key, T... value) {
    char buf[48];
    size_t n = usr::append_str(buf, 0, key);
    ((n = usr::append_uint(buf, n, value)), ...);
    (void)out.append(buf, n);
}

void status_hook(FbDev* self, gpu::Vec<char>& out) {
    Device& d = dev(self);
    (void)out.append(" pipe=", 6);
    (void)out.push(static_cast<char>('A' + d.disp.pipe / reg::kPipeStride));
    add(out, " scanline=", d.rd(reg::kScanline + d.disp.pipe) & 0x1fff);
    const Engine* const engines[] = {d.rcs, d.bcs, d.vcs};
    for (const Engine* e : engines) {
        if (!e) continue;
        (void)out.push(' '), (void)out.append(e->name, 3);
        (void)out.append(e->ok ? "=up" : "=down", e->ok ? 3 : 5);
        (void)out.push(' '), (void)out.append(e->name, 3);
        add(out, "_seqno=", e->seqno);
    }
    // Looking at its clock would wake the GT.
    if (d.power.awake) add(out, " gt_mhz=", (d.rd(reg::kRpStat) >> (d.hsw() ? 7 : 8) & 0x7f) * kStepMhz);
    add(out, " gt_request_mhz=", d.power.clock * kStepMhz);
    if (d.irq.on) add(out, " irq_sleeps=", d.irq.sleeps);
    add(out, " rc6=", d.power.rc6 ? 1u : 0u);
    add(out, " rc6_ms=", uint64_t{d.rd(reg::kRc6Time)} * 128 / 100000);
    const uint32_t plane = d.disp.pipe;
    add(out, " plane_tiled=", d.rd(plane + reg::kDspCntr) & reg::kDspTiled ? 1u : 0u);
    add(out, " plane_stride=", d.rd(plane + reg::kDspStride));
    add(out, " plane_offset=", uint64_t{d.rd(plane + reg::kDspSurfLive) - d.pool});
    if (Crc c; crc_read(d, c)) {
        add(out, " crc_frame=", c.frame), add(out, " crc=", c.sum[0]);
        for (uint32_t i = 1; d.snb() && i < 3; ++i) add(out, ":", c.sum[i]);
    }
    if (const Render* r = d.r3d) {
        add(out, " shadows=", r->shadows_made), add(out, " shadow_kib=", r->shadow_bytes >> 10);
        add(out, " stencil_copies=", r->stencil_copies), add(out, " stencil_copy_kib=", r->stencil_bytes >> 10);
        add(out, " shader_tests=", r->shader_tests);
    }
    if (d.disp.self_refresh) add(out, " self_refresh=1 underrun=", underrun_seen(d) ? 1u : 0u);
}

bool set_hook(FbDev* self, const char* key, size_t len, uint32_t value) {
    Device& d = dev(self);
    const auto is = [&](const char* name) { return usr::cstr_len(name) == len && __builtin_memcmp(key, name, len) == 0; };
    if (is("clock_saving")) {
        d.power.clock_saving = value != 0;
        if (!value) clock_request(d, d.power.rp0);
        return true;
    }
    if (is("rc6")) return rc6_enable(d, value != 0), true;
    if (is("crc")) return crc_set(d, value);
    if (is("plane_tiled")) return !value && d.disp.crc && show_untiled(d);
    if (is("fence_irq")) return value ? irq_start(d, d.irq.line) : irq_stop(d), true;
    if (is("fence_near")) return d.irq.near = value, true;
    if (is("watermarks")) return watermarks(d, value != 0), true;
    if (is("clock_floor")) return clock_floor(d, value != 0), true;
    return render_set(d, key, len, value);
}

void sleep(Device& d) {
    // Sent again before the next command: the state of the pipeline is not kept while the GT sleeps.
    Engine* const engines[] = {d.rcs, d.bcs, d.vcs};
    for (Engine* e : engines) if (e) e->setup_due = e->setup != nullptr;
    const intel::Io& io = d;
    (void)io.rd(reg::kRpnSwReq); // the queued writes are done
    io.wr(d.power.wake_reg, d.power.wake_reg == reg::kForcewakeMt ? intel::masked_dis(1) : 0);
    (void)io.rd(d.power.ack_reg);
    d.power.awake = false;
}

// Lost engines get another reset at growing intervals; false when there is nothing left to try or to do
bool try_return(Device& d) {
    constexpr uint32_t kTries = 8, kFirstUs = 1000000;
    if (d.tries == kTries) return false;
    const uint64_t now = d.sys.now_us();
    if (now < d.next_try) return true;
    d.next_try = now + (uint64_t{kFirstUs} << d.tries++);
    if (d.r3d) (void)draws_submit(d); // open draws use memory that goes back; without their engine they are dropped
    if (engines_return(d)) d.tries = 0;
    return true;
}

bool rest_hook(FbDev* self) {
    Device& d = dev(self);
    if (d.hw_lost) return !try_return(d);
    Engine* const engines[] = {d.rcs, d.bcs, d.vcs};
    for (Engine* e : engines)
        if (e && !engine_poll(*e, request_seqno(*e))) return false;
    const bool may_sleep = d.power.rc6 && d.power.awake && rcs_park(d);
    if (d.power.clock_saving) clock_request(d, d.power.rpn);
    if (may_sleep) sleep(d);
    return true;
}

// Mailbox of the power controller
bool pcode(Device& d, uint32_t command, uint32_t& data) {
    constexpr uint32_t kError = 0xff, kPcodeUs = 20500;
    if (d.rd(reg::kPcode) & reg::kPcodeReady) return false;
    d.wr(reg::kPcodeData, data);
    d.wr(reg::kPcodeData1, 0);
    d.wr(reg::kPcode, reg::kPcodeReady | command);
    if (!d.wait(reg::kPcode, reg::kPcodeReady, 0, kPcodeUs) || d.rd(reg::kPcode) & kError) return false;
    data = d.rd(reg::kPcodeData);
    return true;
}

// Some firmware of Sandy Bridge sets a voltage for RC6 that is too low.
void rc6_voltage(Device& d) {
    constexpr uint32_t kBaseMv = 245, kStepMv = 5, kLeastMv = 450;
    uint32_t vids = 0;
    if (!pcode(d, reg::kPcodeReadRc6Vids, vids)) return d.log("gt: no RC6 voltage from the power controller");
    const uint32_t mv = (vids & 0xff) * kStepMv + kBaseMv;
    d.log("gt: RC6 voltage setting ", vids);
    if (mv >= kLeastMv) return;
    vids = (vids & 0xffff00) | (kLeastMv - kBaseMv) / kStepMv;
    d.log("gt: RC6 voltage raised ", pcode(d, reg::kPcodeWriteRc6Vids, vids));
}

} // namespace

void Device::fifo_wait() const {
    constexpr uint32_t kFree = 0x7f, kReserved = 20, kTimeoutUs = 10000;
    if (!fifo_free && !wait_for([&] {
            const uint32_t n = rd(reg::kGtFifoCtl) & kFree;
            return n > kReserved ? (fifo_free = n - kReserved) != 0 : false;
        }, kTimeoutUs)) {
        log("gt: register write queue full");
        return;
    }
    --fifo_free;
}

bool Device::wake() const {
    const intel::Io& io = *this;
    power.awake = true;
    fifo_free = 0;
    if (!io.wait(power.ack_reg, 1, 0, kAckUs)) log("gt: forcewake still acknowledged from before"); // the firmware may hold it
    io.wr(power.wake_reg, power.wake_reg == reg::kForcewakeMt ? intel::masked_en(1) : 1);
    // The threads need a moment longer than the acknowledge (WaRsForcewakeWaitTC0).
    if (io.wait(power.ack_reg, 1, 1, kAckUs) && io.wait(reg::kGtThreadStatus, 7, 0, kAckUs)) return true;
    log("gt: no forcewake acknowledge");
    return false;
}

bool forcewake_init(Device& d) {
    Power& p = d.power;
    p.wake_reg = reg::kForcewakeMt, p.ack_reg = d.hsw() ? reg::kForcewakeAckHsw : reg::kForcewakeAckMt;
    if (d.snb() || (!d.hsw() && !(d.wake() && d.rd(reg::kEcobus) & 1u << 5)))
        p.wake_reg = reg::kForcewake, p.ack_reg = reg::kForcewakeAck;
    return d.wake() || d.fail("gt: no forcewake acknowledge");
}

void clock_request(Device& d, uint32_t steps) {
    if (!steps || steps == d.power.clock) return;
    d.wr(reg::kRpnSwReq, d.hsw() ? steps << 24 : steps << 25);
    d.power.clock = steps;
}

// Without a request the GT stays at the slowest clock.
void clocks_init(Device& d) {
    const uint32_t cap = d.rd(reg::kRpStateCap);
    d.power.rp0 = cap & 0xff, d.power.rpn = cap >> 16 & 0xff;
    if (!d.power.rp0) return;
    d.wr(reg::kRpDownTimeout, 50000);
    d.wr(reg::kRpIdleHyst, 10);
    clock_request(d, d.power.rp0);
    d.log("gt: RP0 in 50 MHz steps ", d.power.rp0, " RPn ", d.power.rpn);
}

// gen6_rc6_enable() of i915; RC6p does not work well on Sandy Bridge and is gone on Haswell.
void rc6_enable(Device& d, bool on) {
    d.power.rc6 = false;
    d.wr(reg::kRcControl, 0);
    d.wr(reg::kRcState, 0);
    if (!on) return;
    static constexpr uint32_t kSettings[][2] = {
        {reg::kRc1WakeRate, 1000 << 16}, {reg::kRc6WakeRate, 40 << 16 | 30}, {reg::kRc6ppWakeRate, 30},
        {reg::kRcInterval, 125000}, {reg::kRcIdleHyst, 25}, {reg::kRcSleep, 0},
        {reg::kRcsBase + reg::kMaxIdle, 10}, {reg::kVcsBase + reg::kMaxIdle, 10}, {reg::kBcsBase + reg::kMaxIdle, 10},
        {reg::kRc1eThreshold, 1000}, {reg::kRc6Threshold, 50000}, {reg::kRc6pThreshold, 150000}, {reg::kRc6ppThreshold, 64000},
    };
    for (const auto& [at, value] : kSettings) d.wr(at, value);
    if (d.hsw()) d.wr(reg::kVecsBase + reg::kMaxIdle, 10);
    if (d.snb()) rc6_voltage(d);
    d.wr(reg::kRcControl, reg::kRcHwEnable | reg::kRcEventMode | reg::kRcRc6);
    d.power.rc6 = true;
}

// A CPU that waits for the GT runs slowly, and with it the ring to the memory: gen6_update_ring_freq() of i915.
void clock_floor(Device& d, bool on) {
    constexpr uint32_t kMhz = 100, kLeastCpu = 8, kFastGt = 750 / kStepMhz, kCpuDropMhz = 90;
    const uint32_t cpu_mhz = i2c::counter_khz() / 1000;
    if (!d.power.rp0 || (!cpu_mhz && !d.hsw())) return;
    const uint32_t dram = (d.rd(reg::kDramClock) & 0xf) * 8 / 3; // in steps of 100 MHz, from 266 MHz
    for (uint32_t gt = d.power.rpn; gt <= d.power.rp0; ++gt) {
        uint32_t cpu = 0, ring = 0;
        if (on && d.hsw()) {
            ring = gt * 5 / 4 > dram ? gt * 5 / 4 : dram;
        } else if (on) {
            const uint32_t drop = (d.power.rp0 - gt) * kCpuDropMhz;
            cpu = gt < kFastGt || cpu_mhz < drop + kLeastCpu * kMhz ? kLeastCpu : (cpu_mhz - drop + kMhz / 2) / kMhz;
        }
        uint32_t entry = ring << 16 | cpu << 8 | gt;
        if (!pcode(d, reg::kPcodeWriteClockFloor, entry)) return d.log("gt: no lowest CPU clock for GT clock ", gt);
    }
    if (on) d.log("gt: lowest CPU clock set for a CPU of MHz ", cpu_mhz);
}

void gt_stop(Device& d) {
    clock_request(d, d.power.rpn);
    if (d.power.awake) sleep(d);
}

void power_hook(Device& d) {
    d.hw_status = status_hook;
    d.hw_set = set_hook;
    d.hw_rest = rest_hook;
}

} // namespace fb::gen6
