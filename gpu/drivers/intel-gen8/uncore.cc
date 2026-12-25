// Intel Gen8 to Gen11 forcewake and the ctl status of the driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen8.h"
#include "regs.h"

namespace fb::gen8 {

namespace {

constexpr uint32_t kFwMedia = 0xa270, kFwMediaAck = 0x0d88; // Gen9
constexpr uint32_t kAckUs = 50000;
constexpr uint32_t kFwBit = 1u << 0; // the driver's thread bit in the request registers

bool request(const Device& d, uint32_t req, uint32_t ack, bool on) {
    if (!req) return true;
    const intel::Io& io = d;
    io.wr(req, on ? intel::masked_en(kFwBit) : intel::masked_dis(kFwBit));
    return io.wait(ack, kFwBit, on ? kFwBit : 0, kAckUs);
}

template <class... T> void add(gpu::Vec<char>& out, const char* key, T... value) {
    char buf[48];
    size_t n = usr::append_str(buf, 0, key);
    ((n = usr::append_uint(buf, n, value)), ...);
    (void)out.append(buf, n);
}

// Only adjust a running firmware-configured panel. Leave frequency, polarity and power alone.
uint32_t panel_pwm(const Device& d) {
    if (d.chip.device != 0x5916 || !(d.rd(reg::kDdiFuncCtlEdp) & reg::kDdiFuncEnable) ||
        !(d.rd(reg::kPpControl) & reg::kPpBacklight) || !(d.rd(reg::kPwmCtl) & reg::kPwmEnable)) return 0;
    const uint32_t pwm = d.rd(reg::kPwmPeriodDuty);
    return pwm != ~0u && (pwm & 0xffff) <= (pwm >> 16) ? pwm : 0;
}

bool set_hook(FbDev* self, const char* key, size_t len, uint32_t value) {
    if (len != 10 || __builtin_memcmp(key, "brightness", 10) || !value || value > 100) return false;
    Device& d = dev(self);
    const uint32_t pwm = panel_pwm(d);
    if (!pwm) return false;
    const uint32_t duty = ((pwm >> 16) * value + 50) / 100;
    const uint32_t next = (pwm & 0xffff0000) | (duty ? duty : 1);
    d.wr(reg::kPwmPeriodDuty, next);
    return d.rd(reg::kPwmPeriodDuty) == next;
}

void status_hook(FbDev* self, gpu::Vec<char>& out) {
    Device& d = dev(self);
    (void)out.append(" pipe=", 6);
    (void)out.push(static_cast<char>('A' + d.disp.index));
    const Engine* const engines[] = {d.rcs, d.bcs, d.vcs};
    for (const Engine* e : engines) {
        if (!e) continue;
        (void)out.push(' '), (void)out.append(e->name, 3);
        (void)out.append(e->ok ? "=up" : "=down", e->ok ? 3 : 5);
        (void)out.push(' '), (void)out.append(e->name, 3);
        add(out, "_seqno=", e->seqno);
        (void)out.push(' '), (void)out.append(e->name, 3);
        add(out, "_resets=", e->resets);
    }
    add(out, " ppgtt_tables=", d.ppgtt.pages());
    add(out, " plane_offset=", d.shown);
    if (d.scanout_y_align) add(out, " tiled_flips=", d.tiled_flips);
    if (const uint32_t pwm = panel_pwm(d)) {
        const uint32_t period = pwm >> 16;
        add(out, " brightness=", ((pwm & 0xffff) * 100 + period / 2) / period);
    }
}

} // namespace

// Gen8 has one domain for the GT; Gen9 separates render, media and GTI/blitter, CHV splits render and media.
bool forcewake_init(Device& d) {
    if (d.chip.platform == Platform::kChv) {
        d.fw_req = reg::kFwChvRender, d.fw_ack = reg::kFwChvRenderAck;
        d.fw2_req = reg::kFwChvMedia, d.fw2_ack = reg::kFwChvMediaAck; // BCS domain not documented, both are held
    } else {
        d.fw_req = reg::kFwMt, d.fw_ack = reg::kFwMtAck;
        if (d.gen9()) d.fw2_req = reg::kFwRender, d.fw2_ack = reg::kFwRenderAck;
    }
    if (!d.wake()) return d.fail("forcewake: no acknowledge");
    return true;
}

bool Device::wake() const {
    awake = true; // the requests below are not GT registers
    if (request(*this, fw_req, fw_ack, true) && request(*this, fw2_req, fw2_ack, true) &&
        (!video_requested || request(*this, kFwMedia, kFwMediaAck, true))) return true;
    log("forcewake: request not acknowledged ", fw_req);
    if (video_requested) sleep(); // a failed media request must not leave VCS marked awake
    return false;
}

// Gen9 Core RP0 and RPn use 50 MHz units. The software request uses
// thirds of that step. Leave low-power parts on their firmware policy.
void Device::request_render_clock() {
    if (rp_active || (chip.platform != Platform::kSkl && chip.platform != Platform::kKbl && chip.platform != Platform::kCfl)) return;
    const uint32_t cap = rd(reg::kRpStateCap);
    const uint32_t top = cap & 0xff, low = (cap >> 16) & 0xff;
    if (!low || low > top || top * 3 > 0x1ff) return;
    rp_saved = rd(reg::kRpnswreq);
    wr(reg::kRpnswreq, (top * 3) << 23);
    rp_active = true;
}

void Device::sleep() const {
    if (!awake) return;
    if (rp_active) {
        wr(reg::kRpnswreq, rp_saved);
        rp_active = false;
    }
    if (video_requested) (void)request(*this, kFwMedia, kFwMediaAck, false);
    (void)request(*this, fw2_req, fw2_ack, false);
    (void)request(*this, fw_req, fw_ack, false);
    awake = false;
}

void status_hooks(Device& d) { d.hw_status = status_hook, d.hw_set = set_hook; }

} // namespace fb::gen8
