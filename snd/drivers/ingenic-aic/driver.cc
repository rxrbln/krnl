// Ingenic JZ4780 sound (MIPS Creator CI20): headphone jack, HDMI and microphone
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/hdmi_audio.h"
#include "abi/ingenic_aic.h"
#include "abi/platform.h"
#include "common/hwio.h"
#include "common/klog.h"
#include "common/shm_map.h"
#include "drivers/ingenic-aic/player.h"
#include "drivers/snd_drv.h"

namespace snd {
namespace {

using namespace ingenic;

constexpr uint32_t kPlayBytes = 64u << 10; // the longest ring of the sound server
constexpr uint32_t kRecordAt = 4096;       // in the memory of the HAL, behind the descriptors
constexpr uint8_t kMicPin = 2;             // AIP2

// The HDMI transmitter of the display driver, which may start later than the sound server, or again
class HdmiSink {
public:
    explicit HdmiSink(abi::IoRing& ring) : _ring(ring), _page(ring) {}

    uint32_t rates(uint64_t now) {
        if (_sink && !__atomic_load_n(&_sink->live, __ATOMIC_ACQUIRE)) disconnect(now + kRetryUs);
        if (!_sink && now >= _retry && !connect()) disconnect(now + kRetryUs);
        return _sink ? __atomic_load_n(&_sink->rates, __ATOMIC_ACQUIRE) : 0;
    }

    bool stream(uint32_t rate, uint64_t now) {
        if (!_sink) return !rate;
        const abi::HdmiAudioStream s{rate};
        __builtin_memcpy(_request, &s, sizeof(s));
        abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(_fd), 0, sizeof(s), 0, 250);
        q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        q.aux[0] = _request_id;
        if (usr::call_service(_ring, q) == static_cast<int32_t>(sizeof(s))) return true;
        disconnect(now + kRefusedUs);
        return false;
    }

private:
    static constexpr uint64_t kRetryUs = 1'000'000, kRefusedUs = 10'000'000;

    bool connect() {
        if (!_request) {
            const int32_t id = usr::ring_call(_ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 251));
            if (id <= 0) return false;
            _request = reinterpret_cast<char*>(usr::shm_map(_ring, static_cast<uint32_t>(id)));
            _request_id = static_cast<uint32_t>(id);
            if (!_request) return (void)usr::shm_unmap(_ring, _request_id), false;
        }
        _fd = usr::p9_open(_ring, "/dev/fb0/audio", abi::kOpenRead | abi::kOpenWrite);
        abi::HdmiAudioInfo info{};
        if (_fd < 0 || _page.read(_fd, 0, true, sizeof(info)) != static_cast<int32_t>(sizeof(info))) return false;
        __builtin_memcpy(&info, _page.data(), sizeof(info));
        _sink = reinterpret_cast<const abi::HdmiAudioSink*>(usr::shm_map(_ring, info.shm_id));
        _sink_id = info.shm_id;
        return _sink;
    }

    void disconnect(uint64_t retry) {
        if (_sink) (void)usr::shm_unmap(_ring, _sink_id);
        if (_fd >= 0) (void)usr::ring_call(_ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(_fd), 0, 0, 0, 252));
        _sink = nullptr, _fd = -1, _retry = retry;
    }

    abi::IoRing& _ring;
    usr::SharedPage _page;
    char* _request = nullptr;
    uint32_t _request_id = 0, _sink_id = 0;
    int32_t _fd = -1;
    const abi::HdmiAudioSink* _sink = nullptr;
    uint64_t _retry = 0;
};

class Ci20Board final : public Board {
public:
    Ci20Board(abi::IoRing& ring, uint32_t index) : _ring(ring), _index(index), _hdmi(ring) {}

    uint64_t now_us() override { return usr::clock_us(_ring); }
    void sleep_ms(uint32_t ms) override { usr::sleep_ms(_ring, ms); }
    bool clock(uint32_t hz) override { return call(abi::kAicClock, hz) == hz; }
    void mute(bool on) override { (void)call(abi::kAicMute, on); }
    bool jack() override { return call(abi::kAicJack, 0) == 1; }
    uint32_t hdmi_rates() override { return _hdmi.rates(now_us()); }
    bool hdmi_stream(uint32_t rate) override { return _hdmi.stream(rate, now_us()); }

private:
    uint64_t call(uint32_t op, uint64_t arg) {
        abi::PlatformCall c{};
        c.op = op, c.arg[0] = arg;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&c), sizeof(c), abi::kDevMapPlatformCall, 0);
        q.aux[0] = _index;
        const int32_t r = usr::ring_call(_ring, q);
        if (r >= 0) return c.ret[0];
        usr::KlogLine(_ring).s("[ingenic-aic] request ").u(op).s(" failed: -").u(static_cast<uint32_t>(-r));
        return ~uint64_t{0};
    }

    abi::IoRing& _ring;
    uint32_t _index;
    HdmiSink _hdmi;
};

struct AicDev : SndDev {
    Player player{};
};

constexpr const char* kOutputs[] = {"auto", "jack", "hdmi"}; // enum Output

Player& player(SndDev* self) { return static_cast<AicDev*>(self)->player; }

bool play_open(SndDev* self, abi::IoRing&, uint32_t, const PcmFormat& f, const PlayRing& mem, uint32_t& from) {
    if (f.bits != 16 || f.channels != 2 || !player(self).open(f.rate, mem.data, mem.bytes, from)) return false;
    self->sample_rate = f.rate;
    return true;
}

bool play_run(SndDev* self, abi::IoRing&, uint32_t, bool on) { return player(self).run(on), true; }
uint32_t play_position(SndDev* self, abi::IoRing&, uint32_t, uint32_t ready) { return player(self).position(ready); }

int32_t read_pcm(SndDev* self, abi::IoRing&, void* pcm, size_t bytes) {
    player(self).set_boost(self->boost_db);
    const int32_t n = player(self).record(static_cast<uint8_t*>(pcm), static_cast<uint32_t>(bytes));
    if (n > 0) self->frames_recorded += static_cast<uint32_t>(n) / 4u;
    return n;
}

void stop_capture(SndDev* self, abi::IoRing&) { player(self).record_stop(); }

uint32_t poll(SndDev* self, abi::IoRing&) {
    const uint32_t ms = player(self).step();
    self->underruns = player(self).underruns();
    return ms;
}

int32_t ctl_cmd(SndDev* self, abi::IoRing&, const char* cmd, size_t len) {
    constexpr size_t kWord = 7, kName = 4;
    const size_t n = len && cmd[len - 1] == '\n' ? len - 1 : len;
    if (n != kWord + kName || __builtin_memcmp(cmd, "output ", kWord)) return abi::kErrInval;
    for (uint32_t i = 0; i < sizeof(kOutputs) / sizeof(kOutputs[0]); ++i) {
        if (__builtin_memcmp(cmd + kWord, kOutputs[i], kName)) continue;
        player(self).prefer(static_cast<Output>(i));
        return static_cast<int32_t>(len);
    }
    return abi::kErrInval;
}

size_t ctl_status(SndDev* self, char* out, size_t cap) {
    const Player& p = player(self);
    return usr::fmt_append(out, cap, 0, "output=%s link=%s plugged=%u hdmi_rates=%x codec_timeouts=%u\n", kOutputs[static_cast<uint32_t>(p.preferred())],
                           p.link_name(), p.plugged() ? 1u : 0u, p.hdmi_rates(), p.codec_timeouts());
}

bool map_region(abi::IoRing& ring, uint32_t index, uint32_t region, abi::PlatformDevInfo& out) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&out), sizeof(out), abi::kDevMapPlatform, 0);
    q.aux[0] = index, q.aux[1] = abi::kPlatformIngenicAic, q.aux[2] = region;
    return usr::ring_call(ring, q) == 0 && out.mmio_va;
}

} // namespace

SndDev* probe_ingenic_aic(abi::IoRing& ring) {
    abi::PlatformDevInfo aic{}, pdma{}, mem{};
    uint32_t index = 0;
    usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& info) { return aic = info, index = i, false; }, abi::kPlatformIngenicAic);
    if (!aic.mmio_va) return nullptr;
    uint8_t* play = nullptr;
    uint64_t play_pa = 0;
    if (!map_region(ring, index, 1, pdma) || !map_region(ring, index, 2, mem) || mem.mmio_size <= kRecordAt || !usr::dma_alloc_wc(ring, kPlayBytes, uint64_t{1} << 32, play, play_pa)) {
        usr::KlogLine(ring).s("[ingenic-aic] no DMA registers or memory");
        return nullptr;
    }

    static Ci20Board board(ring, index);
    static AicDev dev;
    const uint32_t mem_pa = static_cast<uint32_t>(mem.mmio_phys);
    Memory m;
    m.play = play, m.play_pa = static_cast<uint32_t>(play_pa), m.play_bytes = kPlayBytes;
    m.desc = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(mem.mmio_va)), m.desc_pa = mem_pa;
    m.record = reinterpret_cast<const volatile uint32_t*>(static_cast<uintptr_t>(mem.mmio_va) + kRecordAt);
    m.record_pa = mem_pa + kRecordAt, m.record_bytes = static_cast<uint32_t>(mem.mmio_size) - kRecordAt;
    static abi::IoRing* s_ring = &ring;
    const Io io{[](uintptr_t a) { return usr::mmio_le_r32(a); }, [](uintptr_t a, uint32_t v) { usr::mmio_le_w32(a, v); },
                [](uint32_t us) { for (const uint64_t end = usr::clock_us(*s_ring) + us; usr::clock_us(*s_ring) <= end;) {} }};
    dev.player.init(io, static_cast<uintptr_t>(aic.mmio_va), static_cast<uintptr_t>(pdma.mmio_va), static_cast<uint32_t>(aic.mmio_phys), board, m);

    dev.name = "ingenic-aic";
    dev.hw_present = true;
    dev.streams = 1;
    dev.play_open = play_open, dev.play_run = play_run, dev.play_position = play_position;
    dev.read_pcm = read_pcm, dev.stop_capture = stop_capture;
    (void)dev.inputs.push({kMicPin, 0, true});
    dev.boost_db = 20;
    dev.poll = poll;
    dev.ctl_cmd = ctl_cmd, dev.ctl_status = ctl_status;
    usr::KlogLine(ring).s("[ingenic-aic] jack ").s(dev.player.plugged() ? "plugged" : "empty").s(", HDMI through /dev/fb0/audio");
    return &dev;
}

} // namespace snd
