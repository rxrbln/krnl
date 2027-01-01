// bcm-temp: Raspberry Pi temperature (/dev/hwmon/bcm-temp) and clock of the ARM cores (/dev/cpufreq) from the firmware
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "abi/platform.h"
#include "abi/ring.h"
#include "hal/bcm_mbox.h"
#include "common/hwio.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "common/vec.h"
#include "core/hwmon.h"
#include "clock.h"

KRNL_MOD_NAME("bcm-temp-drv");
KRNL_MOD_ROLE("hwmon");
KRNL_MOD_CAPS("server,super");
KRNL_MOD_AUTO(1);
KRNL_MATCH_DT("bcm-thermal");

namespace {

using namespace hal::bcm;

struct BcmMbox {
    uintptr_t mmio_va = 0;
    volatile uint32_t* buf = nullptr;
    uint64_t pa = 0;
    uint32_t alias = kVcBusAliasUncached; // of RAM on the bus

    bool call() const {
        return hal::bcm::mbox_call(
            mmio_va, buf, pa, alias, kMboxPropCh,
            usr::mmio_le_r32, usr::mmio_le_w32, usr::io_mb, usr::io_mb);
    }

    uint32_t query_u32(uint32_t tag, uint32_t id) const {
        buf[0] = 8u * 4u;
        buf[1] = 0u;
        buf[2] = tag;
        buf[3] = 8u;
        buf[4] = 4u;
        buf[5] = id;
        buf[6] = 0u;
        buf[7] = 0u;
        return call() && (buf[4] & kMboxRespOk) && (buf[4] & 0x7fffffffu) >= 8u ? buf[6] : 0u;
    }

    uint32_t set_arm_clock_hz(uint32_t hz) const {
        buf[0] = 9u * 4u;
        buf[1] = 0u;
        buf[2] = kTagSetClockRate;
        buf[3] = 12u;
        buf[4] = 12u;
        buf[5] = kClockArm;
        buf[6] = hz;
        buf[7] = 0u; // skip_turbo = 0
        buf[8] = 0u;
        return call() && (buf[4] & kMboxRespOk) && (buf[4] & 0x7fffffffu) >= 8u ? buf[6] : 0u;
    }
};

// temp1 is the sensor of the SoC, temp2 where the firmware slows the cores down
uint32_t channels(hwmon::Device&) { return 2u; }

bool info(hwmon::Device&, uint32_t ch, hwmon::ChannelInfo* out) {
    if (ch > 1u) return false;
    out->type = hwmon::Type::kTemp, out->index = static_cast<uint8_t>(ch + 1u);
    hwmon::set_name(out->label, sizeof(out->label), ch ? "limit" : "SoC");
    return true;
}

int32_t read(hwmon::Device& d, uint32_t ch, int64_t* value) {
    const uint32_t mc = static_cast<const BcmMbox*>(d.priv)->query_u32(ch ? kTagGetMaxTemp : kTagGetTemperature, 0u);
    *value = mc;
    return mc ? int32_t{hwmon::kOk} : abi::kErrIo;
}

constexpr hwmon::DeviceOps kOps{channels, info, read};

void text_sink(void* ctx, const char* s, size_t n) { (void)static_cast<usr::Vec<char>*>(ctx)->append(s, n); }

bool parse_freq_hz(const char* p, size_t n, uint32_t* out_hz) {
    size_t i = 0;
    while (i < n && (p[i] == ' ' || p[i] == '\t')) ++i;
    if (i >= n || p[i] < '0' || p[i] > '9') return false;
    uint64_t v = 0;
    while (i < n && p[i] >= '0' && p[i] <= '9') {
        v = v * 10u + static_cast<uint64_t>(p[i] - '0');
        if (v > 0xFFFFFFFFULL) return false;
        ++i;
    }
    if (i < n && (p[i] == 'M' || p[i] == 'm')) {
        v *= 1000000ULL;
        ++i;
    } else if (i < n && (p[i] == 'K' || p[i] == 'k')) {
        v *= 1000ULL;
        ++i;
    }
    if (v == 0 || v > 0xFFFFFFFFULL) return false;
    *out_hz = static_cast<uint32_t>(v);
    return true;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    abi::PlatformDevInfo thermal_dev{};
    bool found = false;
    usr::for_each_platform_dev(ring, [&](uint32_t, const abi::PlatformDevInfo& dev) {
        if (dev.kind == abi::kPlatformBcmThermal && dev.mmio_va && dev.mmio_size >= 0x40u) {
            thermal_dev = dev;
            found = true;
            return false;
        }
        return true;
    }, abi::kPlatformBcmThermal);

    if (!found) usr::exit(ring, 0);

    uint64_t dma_pa = 0;
    uint8_t* dma_mem = nullptr;
    if (!usr::dma_alloc_wc(ring, 4096u, uint64_t{1} << 30, dma_mem, dma_pa)) usr::exit(ring, 1);

    BcmMbox mbox{};
    mbox.mmio_va = static_cast<uintptr_t>(thermal_dev.mmio_va);
    mbox.buf     = reinterpret_cast<volatile uint32_t*>(dma_mem);
    mbox.pa      = dma_pa;
    mbox.alias   = vc_ram_alias(thermal_dev.mmio_phys);

    static constexpr char kThermalPath[] = "/dev/hwmon/bcm-temp";
    static constexpr char kCpufreqPath[] = "/dev/cpufreq";
    const int32_t ep_thermal = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                                  reinterpret_cast<uintptr_t>(kThermalPath),
                                                                  sizeof(kThermalPath) - 1, 0, 20), 0644));
    const int32_t ep_cpufreq = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
                                                                  reinterpret_cast<uintptr_t>(kCpufreqPath),
                                                                  sizeof(kCpufreqPath) - 1, 0, 21), 0644));
    if (ep_thermal < 0 || ep_cpufreq < 0) usr::exit(ring, 1);

    const uint32_t t0 = mbox.query_u32(kTagGetTemperature, 0u);
    const uint32_t f0 = mbox.query_u32(kTagGetClockRate, kClockArm);
    usr::KlogLine(ring).s("bcm-temp: ").u(t0 / 1000u).s(" C, ARM cores at ").u(f0 / 1000000u).s(" MHz");

    hwmon::Device dev{.ops = &kOps, .priv = &mbox};
    hwmon::set_name(dev.chip, sizeof(dev.chip), "bcm-temp");
    hwmon::set_name(dev.bus, sizeof(dev.bus), "mailbox");
    hwmon::Registry reg;
    reg.add(dev);

    usr::Vec<char> text[2]; // of both nodes, from the read at their start
    usr::ClientShmWindow shm;
    bcm::ArmClock clock;
    clock.enable(mbox);
    power::ClusterPoll poll;
    abi::IpcMsg msg{};
    for (;;) {
        const auto recv = poll.receive(ring, msg, clock.automatic, [&](auto& load) { clock.update(mbox, load); });
        if (usr::ring_call(ring, recv) <= 0) continue;

        const int32_t ep = static_cast<int32_t>(msg.reserved & 0xFFFFu);
        const auto op = static_cast<abi::OpCode>(msg.op);
        char* page = msg.shm_id ? shm.map(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
        char* shm_buf = page ? page + msg.shm_offset : nullptr;
        uint64_t reply_addr = 0;
        uint32_t reply_len = 0;
        int32_t status = abi::kErrNotImpl;

        if (op == abi::OpCode::kOpen || op == abi::OpCode::kClose || op == abi::OpCode::kStat) {
            status = 0;
        } else if (op == abi::OpCode::kRead) {
            usr::Vec<char>& t = text[ep == ep_cpufreq];
            if (msg.file_offset == 0u) {
                t.clear();
                if (ep == ep_thermal) hwmon::format(reg, text_sink, &t);
                else (void)t.fmt("cur_hz=%u min_hz=%u max_hz=%u governor=%s\n", mbox.query_u32(kTagGetClockRate, kClockArm),
                                 mbox.query_u32(kTagGetMinClockRate, kClockArm), mbox.query_u32(kTagGetMaxClockRate, kClockArm),
                                 clock.automatic ? "balanced" : "manual");
            }
            if (shm_buf) {
                status = static_cast<int32_t>(hwmon::read_slice(t.data(), t.size(), msg.file_offset, shm_buf, msg.len));
            } else if (msg.shm_id) {
                status = abi::kErrInval;
            } else {
                size_t at = 0;
                reply_len = static_cast<uint32_t>(usr::read_window(t.size(), msg.file_offset, msg.len, &at));
                reply_addr = reinterpret_cast<uintptr_t>(t.data() + at);
                status = static_cast<int32_t>(reply_len);
            }
        } else if (ep == ep_cpufreq && op == abi::OpCode::kWrite) {
            const char* src = shm_buf ? shm_buf : (msg.shm_id || msg.len > sizeof(msg.data) ? nullptr : msg.data);
            uint32_t target_hz = 0;
            if ((msg.client_caps & abi::kCapHwCtl) == 0) {
                status = abi::kErrPerm;
            } else if (src && (msg.len == 4 || (msg.len == 5 && src[4] == '\n')) && !__builtin_memcmp(src, "auto", 4)) {
                status = clock.enable(mbox) ? static_cast<int32_t>(msg.len) : abi::kErrIo;
            } else if (!src || !parse_freq_hz(src, msg.len, &target_hz)) {
                status = abi::kErrInval;
            } else {
                const uint32_t lo = mbox.query_u32(kTagGetMinClockRate, kClockArm);
                const uint32_t hi = mbox.query_u32(kTagGetMaxClockRate, kClockArm);
                if (lo && target_hz < lo) target_hz = lo;
                if (hi && target_hz > hi) target_hz = hi;
                status = mbox.set_arm_clock_hz(target_hz) ? static_cast<int32_t>(msg.len) : abi::kErrIo;
                if (status > 0) clock.automatic = false;
            }
        }

        const abi::Sqe rep = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, reply_addr, reply_len, static_cast<uint32_t>(status), 23);
        usr::ring_call(ring, rep);
    }
}
