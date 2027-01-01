// PINE A64+ cluster transitions, thermal limits and failures
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string_view>

constexpr unsigned pll = 0x01c20000, ths = 0x01c25000;
std::map<unsigned, unsigned> regs;
unsigned rail = 60;
bool fail_write = false, lock_pll = true;
unsigned drop_at, drops, lose_ack, fail_reads, writes;
bool silent, stuck;
unsigned pending, delay_reads;

static void check_supply(unsigned voltage) {
    const unsigned mhz = 48 * (1 + ((regs[pll] >> 8) & 31));
    assert(mhz == 816 || (mhz == 1008 && voltage >= 70) || (mhz == 1152 && voltage == 75));
}

namespace pine::audio {
unsigned& reg(unsigned address) { return regs[address]; }

bool pmic_byte(uint8_t addr, uint8_t& val, bool write = false) {
    if (write) {
        assert(addr == 0x21 && !pending && val < 128);
        ++writes;
        if (fail_write || (stuck && rail == 74)) return false;
        if (val == drop_at && drops) {
            --drops;
            return silent;
        }
        assert(rail + 1 == val || rail == val + 1u);
        check_supply(val);
        rail = val;
        pending = delay_reads;
        if (rail == lose_ack) {
            lose_ack = 0;
            return false;
        }
    } else if (addr == 0x21 && fail_reads) {
        --fail_reads;
        return false;
    } else if (addr == 0x21) {
        val = rail | (pending ? 0 : 128);
        if (pending) --pending;
    } else val = addr == 3 ? 0x41 : 2;
    return true;
}
}

static uint64_t timer() {
    static uint64_t ticks = 0;
    if (!(regs[pll] & (1u << 28))) {
        assert(regs[pll + 0x50] == 0x10102);
        assert(!pending);
        check_supply(rail);
        if (lock_pll) regs[pll] |= 1u << 28;
    }
    return ++ticks;
}

#include "power.h"

int main(int argc, char** argv) {
    const std::string_view mode = argc > 1 ? argv[1] : "write";
    using namespace pine::power;
    regs[pll] = 0x90001031;
    regs[pll + 0x50] = 0x20102;
    init(timer, 1000000);
    assert(deadline(500000) == 500000);
    assert(!available); // Missing sensor calibration.
    regs[0x01c14234] = 0x791077e;
    regs[0x01c14238] = 0x784;
    rail = 74;
    init(timer, 1000000);
    assert(!available && !writes); // Leave non-stock firmware settings alone.
    rail = 60;
    init(timer, 1000000);
    assert(available);
    static hal::CpuTimes times[4]{};
    static unsigned reads;
    const auto snapshot = [](hal::CpuTimes* out, size_t count) {
        assert(count == 4);
        for (size_t i = 0; i < count; ++i) out[i] = times[i];
        ++reads;
    };
    uint64_t t = next_poll - 100000;
    assert(deadline(t + 1) == t + 1 && deadline(t + 200000) == next_poll);
    poll(next_poll - 1, snapshot);
    assert(!reads);
    auto step = [&](unsigned pct, unsigned raw, unsigned expected, unsigned fresh = 0x700,
                    unsigned core = 3, unsigned brief = 0) {
        for (unsigned i = 0; i < 4; ++i) {
            const unsigned busy = core == i ? 1000 * pct : 0;
            times[i].busy_us += busy;
            times[i].idle_us += 100000 - busy;
            if (core == i) times[i].brief_us += brief * 1000;
        }
        regs[ths + 0x48] = fresh;
        regs[ths + 0x80] = regs[ths + 0x84] = 1900;
        regs[ths + 0x88] = raw;
        poll(t += 100000, snapshot);
        hal::CpuPower out{};
        assert(report(out) && out.mhz == expected);
        if (reads > 1) assert(out.busy == pct + brief);
    };
    step(99, 1900, 816); // establish the baseline
    step(70, 1900, 816); // below the shared balanced target of 75%
    step(80, 1900, 1008);
    step(80, 1900, 1152);
    step(60, 1900, 1008);
    step(0, 1900, 816);
    step(60, 1900, 1008, 0x700, 0, 20); // a short wait counts as busy
    step(0, 1900, 816);
    step(95, 1900, 1152, 0x700, 1); // saturation on one secondary CPU
    // Hottest sensor trips the limit. Hold it until below the recovery threshold.
    step(99, 1600, 816);
    step(99, 1670, 816);
    step(99, 1710, 1152);
    step(90, 0, 816);
    step(99, 1900, 1152);
    for (int i = 0; i < 10; ++i) step(90, 1900, 1152, 0);
    step(90, 1900, 816, 0);
    // The PMIC exposes the new selector while the output is still moving.
    // Do not write the next step or raise the clock until bit 7 is set.
    delay_reads = 3;
    step(99, 1900, 1152);
    step(0, 1900, 816);
    assert(!fault && !pending && rail == 60);
    delay_reads = 0;
    if (mode == "unfinished") {
        delay_reads = 1000;
        const unsigned start = writes;
        step(99, 1900, 816);
        hal::CpuPower out{};
        assert(report(out) && out.fault && !out.mv && pending);
        assert(writes == start + 1 && rail == 61 && idle_clock());
        puts("A64 DVM timeout checks passed");
        return 0;
    }

    // Lose the last write from 1.28 V to 1.30 V. Only the missing step
    // may repeat. A lost reply after a successful write needs no rewrite.
    step(80, 1900, 1008);
    unsigned before = writes;
    drop_at = 75;
    drops = 1;
    step(99, 1900, 1152);
    assert(!fault && rail == 75 && writes == before + 6);
    before = writes;
    lose_ack = 74;
    step(0, 1900, 816);
    assert(!fault && rail == 60 && writes == before + 15 && !lose_ack);
    fail_reads = 1;
    step(80, 1900, 1008);
    assert(!fault && rail == 70 && !fail_reads);
    silent = true;
    drop_at = 73;
    drops = 1;
    step(99, 1900, 1152);
    assert(!fault && rail == 75 && !drops);
    silent = false;
    step(0, 1900, 816);

    if (mode != "write" && mode != "timeout") {
        step(80, 1900, 1008);
        drop_at = 75;
        drops = 2;
        stuck = mode == "stuck";
        lock_pll = mode != "rollback-timeout";
        if (mode == "offline") fail_reads = 20;
        before = writes;
        step(99, 1900, lock_pll ? 816 : 1008);
        hal::CpuPower out{};
        assert(report(out) && out.fault && writes <= before + 20);
        if (mode == "offline") assert(out.mv == 0 && rail == 70 && writes == before);
        else if (stuck || !lock_pll) assert(out.mv == 1280 && rail == 74);
        else assert(out.mv == 1100 && rail == 60 && !drops && idle_clock());
        before = writes;
        set_speed(1152);
        assert(writes == before);
        puts("A64 regulator fault checks passed");
        return 0;
    }
    fail_write = mode == "write";
    lock_pll = fail_write;
    step(99, 1900, 816);
    assert(fault && deadline(t + 500000) == t + 500000);
    if (!lock_pll) assert(regs[pll + 0x50] == 0x10102 && rail == 75);
    else assert(rail == 60 && regs[pll] == 0x90001031);
    puts("A64 power checks passed");
}
