// VirtIO sound: each output stream of the device plays a ring by itself, and the host mixes them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "common/mem.h"
#include "common/virtio.h"
#include "drivers/snd_drv.h"

namespace snd {
namespace {

using namespace hw;
using usr::VirtioTransport;

constexpr uint32_t kPeriods = 64; // of a ring: 5 ms at 48 kHz
constexpr uint32_t kMaxQueue = 256, kDescriptors = 3; // of a transfer: number of the stream, samples, status

// Memory of one queue: descriptors, available and used ring, and what its requests need besides samples
struct QueueMem {
    VirtqDesc desc[kMaxQueue];
    struct {
        uint16_t flags, index, ring[kMaxQueue], used_event;
    } avail;
    alignas(4) struct {
        uint16_t flags, index;
        VirtqUsedElem ring[kMaxQueue];
    } used;
};
struct Transfer {
    uint32_t stream;
    VirtioSoundPcmStatus status;
};
struct SoundMem {
    alignas(4096) QueueMem control;
    alignas(4096) QueueMem tx;
    alignas(4096) Transfer transfers[kMaxQueue / kDescriptors];
    union {
        VirtioSoundQuery query;
        VirtioSoundPcmRequest request;
        VirtioSoundPcmParams params;
    } ask;
    uint32_t code; // of the answer, before the structures
    uint8_t answer[2048];
};

struct Queue {
    QueueMem* mem = nullptr;
    uint16_t number = 0, size = 0, next = 0, seen = 0;
    uintptr_t notify = 0;
};

struct StreamState {
    uint32_t number = 0; // of the device
    uint64_t formats = 0, rates = 0;
    uint32_t min_channels = 1, max_channels = 2;
    PlayRing ring{};
    uint32_t period = 0, done = 0, posted = 0; // offset that is played, and the bytes behind it that the device has
    uint32_t pending = 0;                      // transfers
    uint32_t last_end = 0;                     // of what was ready
    bool running = false;
};

struct VirtioSound : SndDev {
    VirtioTransport io{};
    SoundMem* mem = nullptr;
    uint64_t mem_pa = 0;
    Queue control{}, tx{};
    usr::Vec<StreamState> outputs{};
    struct Slot {
        uint32_t output, bytes;
        bool used;
    } slots[kMaxQueue / kDescriptors]{};

    uint64_t pa(const void* p) const { return mem_pa + (reinterpret_cast<uintptr_t>(p) - reinterpret_cast<uintptr_t>(mem)); }
};

uint16_t used_index(const Queue& q) {
    return abi::le16_to_cpu(__atomic_load_n(&q.mem->used.index, __ATOMIC_ACQUIRE));
}

void submit(VirtioSound* d, Queue& q, uint32_t first) {
    q.mem->avail.ring[q.next % q.size] = abi::cpu_to_le16(static_cast<uint16_t>(first));
    __atomic_store_n(&q.mem->avail.index, abi::cpu_to_le16(++q.next), __ATOMIC_SEQ_CST);
    d->io.notify(q.number, q.notify);
}

void describe(VirtqDesc& desc, uint64_t at, uint32_t bytes, uint16_t flags, uint32_t next) {
    desc = {abi::cpu_to_le64(at), abi::cpu_to_le32(bytes), abi::cpu_to_le16(flags), abi::cpu_to_le16(static_cast<uint16_t>(next))};
}

// Sends mem->ask; true if the device agrees, with `answer` bytes in mem->answer
bool request(VirtioSound* d, abi::IoRing& ring, uint32_t bytes, uint32_t answer = 0) {
    Queue& q = d->control;
    if (answer > sizeof(d->mem->answer)) return false;
    d->mem->code = 0;
    describe(q.mem->desc[0], d->pa(&d->mem->ask), bytes, kVringDescFNext, 1);
    describe(q.mem->desc[1], d->pa(&d->mem->code), static_cast<uint32_t>(sizeof(d->mem->code)) + answer, kVringDescFWrite, 0);
    submit(d, q, 0);
    const uint64_t start = usr::clock_us(ring);
    while (used_index(q) != q.next) {
        if (usr::clock_us(ring) - start > 1'000'000u) return false;
        usr::sleep_ms(ring, 1);
    }
    return abi::le32_to_cpu(__atomic_load_n(&d->mem->code, __ATOMIC_ACQUIRE)) == kVirtioSoundOk;
}

bool command(VirtioSound* d, abi::IoRing& ring, uint32_t code, uint32_t stream) {
    d->mem->ask.request = {abi::cpu_to_le32(code), abi::cpu_to_le32(stream)};
    return request(d, ring, sizeof(VirtioSoundPcmRequest));
}

// Takes back the transfers that have been played
void collect(VirtioSound* d) {
    Queue& q = d->tx;
    for (const uint16_t end = used_index(q); q.seen != end; ++q.seen) {
        const uint32_t slot = abi::le32_to_cpu(q.mem->used.ring[q.seen % q.size].id) / kDescriptors;
        if (slot >= sizeof(d->slots) / sizeof(d->slots[0]) || !d->slots[slot].used) continue;
        StreamState& s = d->outputs[d->slots[slot].output];
        d->slots[slot].used = false;
        s.done = (s.done + d->slots[slot].bytes) % s.ring.bytes, s.posted -= d->slots[slot].bytes, --s.pending;
    }
}

void feed(VirtioSound* d, uint32_t output, uint32_t ready) {
    StreamState& s = d->outputs[output];
    const uint32_t slots = d->tx.size / kDescriptors;
    const uint32_t per = d->outputs.empty() ? 0u : (slots / static_cast<uint32_t>(d->outputs.size()));
    const uint32_t most = per > 0u ? per : (slots > 0u ? 1u : 0u);
    const uint32_t end = (s.done + ready) % s.ring.bytes;
    const bool rest = end == s.last_end; // no more has come: a part of a period, too
    s.last_end = end;
    for (uint32_t slot = 0; s.pending < most && ready > s.posted; ++slot) {
        const uint32_t at = (s.done + s.posted) % s.ring.bytes;
        uint32_t n = s.period - at % s.period;
        if (n > s.ring.bytes - at) n = s.ring.bytes - at;
        if (n > ready - s.posted) {
            if (!rest) return;
            n = ready - s.posted;
        }
        while (slot < slots && d->slots[slot].used) ++slot;
        if (slot >= slots) return;
        d->slots[slot] = {output, n, true};
        Transfer& t = d->mem->transfers[slot];
        t.stream = abi::cpu_to_le32(s.number);
        const uint32_t first = slot * kDescriptors;
        describe(d->tx.mem->desc[first], d->pa(&t.stream), sizeof(t.stream), kVringDescFNext, first + 1u);
        describe(d->tx.mem->desc[first + 1u], s.ring.pa + at, n, kVringDescFNext, first + 2u);
        describe(d->tx.mem->desc[first + 2u], d->pa(&t.status), sizeof(t.status), kVringDescFWrite, 0);
        s.posted += n, ++s.pending;
        submit(d, d->tx, first);
    }
}

bool sound_run(SndDev* self, abi::IoRing& ring, uint32_t output, bool on) {
    auto* d = static_cast<VirtioSound*>(self);
    StreamState& s = d->outputs[output];
    if (on == s.running) return true;
    if (on) return s.running = command(d, ring, kVirtioSoundPcmStart, s.number);
    s.running = false;
    // Released, the device gives back the transfers it still has.
    const bool ok = command(d, ring, kVirtioSoundPcmStop, s.number) && command(d, ring, kVirtioSoundPcmRelease, s.number);
    const uint32_t done = s.done;
    collect(d);
    s.done = done; // these were not heard
    return ok && !s.pending;
}

bool sound_open(SndDev* self, abi::IoRing& ring, uint32_t output, const PcmFormat& f, const PlayRing& mem, uint32_t& from) {
    auto* d = static_cast<VirtioSound*>(self);
    StreamState& s = d->outputs[output];
    const uint8_t format = f.bits == 8u ? kVirtioSoundU8 : f.bits == 16u ? kVirtioSoundS16 : f.bits == 24u ? kVirtioSoundS24Packed : kVirtioSoundS32;
    uint8_t rate = 0;
    constexpr uint8_t kRates = sizeof(kVirtioSoundRates) / sizeof(kVirtioSoundRates[0]);
    while (rate < kRates && kVirtioSoundRates[rate] != f.rate) ++rate;
    if (rate == kRates || !(s.rates >> rate & 1u) || !(s.formats >> format & 1u) || f.channels < s.min_channels || f.channels > s.max_channels || s.pending) return false;
    const uint32_t period = mem.bytes / kPeriods / f.frame() * f.frame();
    d->mem->ask.params = {.request = {abi::cpu_to_le32(kVirtioSoundPcmSetParams), abi::cpu_to_le32(s.number)}, .buffer_bytes = abi::cpu_to_le32(period * (kPeriods / 4u)),
                          .period_bytes = abi::cpu_to_le32(period), .features = 0, .channels = static_cast<uint8_t>(f.channels), .format = format, .rate = rate, .reserved = 0};
    if (!request(d, ring, sizeof(VirtioSoundPcmParams)) || !command(d, ring, kVirtioSoundPcmPrepare, s.number)) return false;
    s.ring = mem, s.period = period, s.done = from, s.posted = 0, s.last_end = from;
    d->sample_rate = f.rate;
    return true;
}

uint32_t sound_position(SndDev* self, abi::IoRing&, uint32_t output, uint32_t ready) {
    auto* d = static_cast<VirtioSound*>(self);
    StreamState& s = d->outputs[output];
    const uint32_t before = s.done;
    collect(d);
    const uint32_t moved = (s.done + s.ring.bytes - before) % s.ring.bytes;
    feed(d, output, ready > moved ? ready - moved : 0u);
    return s.done;
}

bool set_queue(VirtioSound* d, Queue& q, uint16_t number, QueueMem* mem) {
    const uint16_t max = d->io.queue_max(number);
    q.mem = mem, q.number = number, q.size = max < kMaxQueue ? max : static_cast<uint16_t>(kMaxQueue);
    if (q.size < kDescriptors) return false;
    q.mem->avail.flags = abi::cpu_to_le16(kVringAvailNoInterrupt); // the server looks every few ms
    q.notify = d->io.setup_queue(number, q.size, d->pa(mem->desc), d->pa(&mem->avail), d->pa(&mem->used));
    return true;
}

// nullptr when it plays, else the reason why not
const char* start(VirtioSound* d, abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (!d->io.init_pci_modern(pinfo, abi::pci_bar_va(pinfo, pinfo.virtio.bar_idx))) return "no VirtIO 1.0 registers";
    usr::pci_dma_on(ring, pinfo);
    d->io.reset();
    if (!d->io.negotiate(0)) return "features refused";

    uint64_t va = 0;
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, sizeof(SoundMem), 0, 280);
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&d->mem_pa), sqe.aux[1] = reinterpret_cast<uintptr_t>(&va);
    if (usr::ring_call(ring, sqe) != 0) return "no DMA memory";
    d->mem = reinterpret_cast<SoundMem*>(static_cast<uintptr_t>(va));
    __builtin_memset(static_cast<void*>(d->mem), 0, sizeof(SoundMem));
    if (!set_queue(d, d->control, kVirtioSoundControl, &d->mem->control) || !set_queue(d, d->tx, kVirtioSoundTx, &d->mem->tx)) return "no queues";
    d->io.driver_ok();

    constexpr uint32_t kMost = sizeof(SoundMem::answer) / sizeof(VirtioSoundPcmInfo);
    const uint32_t have = pinfo.virtio.dev_off ? usr::mmio_le_r32(abi::pci_bar_va(pinfo, pinfo.virtio.bar_idx) + pinfo.virtio.dev_off + offsetof(VirtioSoundConfig, streams)) : 0u, count = have < kMost ? have : kMost;
    d->mem->ask.query = {abi::cpu_to_le32(kVirtioSoundPcmInfo), 0, abi::cpu_to_le32(count), abi::cpu_to_le32(sizeof(VirtioSoundPcmInfo))};
    if (!count || !request(d, ring, sizeof(VirtioSoundQuery), count * static_cast<uint32_t>(sizeof(VirtioSoundPcmInfo)))) return "no streams";
    for (uint32_t i = 0; i < count; ++i) {
        VirtioSoundPcmInfo info;
        __builtin_memcpy(&info, d->mem->answer + i * sizeof(info), sizeof(info));
        if (info.direction != kVirtioSoundOutput) continue;
        StreamState s{};
        s.number = i, s.formats = abi::le64_to_cpu(info.formats), s.rates = abi::le64_to_cpu(info.rates), s.min_channels = info.min_channels, s.max_channels = info.max_channels;
        (void)d->outputs.push(s);
    }
    return d->outputs.empty() ? "no output" : nullptr;
}

void sound_suspend(SndDev* self, abi::IoRing& ring) {
    auto* d = static_cast<VirtioSound*>(self);
    for (uint32_t i = 0; i < d->outputs.size(); ++i) {
        if (d->outputs[i].running) (void)sound_run(self, ring, i, false);
    }
    d->io.reset();
}

bool sound_resume(SndDev* self, abi::IoRing& ring) {
    auto* d = static_cast<VirtioSound*>(self);
    if (d->pci_bdf != 0u) usr::pci_dma_on(ring, d->pci_bdf);
    d->io.reset();
    if (!d->io.negotiate(0)) return false;
    __builtin_memset(static_cast<void*>(&d->mem->control), 0, sizeof(QueueMem));
    __builtin_memset(static_cast<void*>(&d->mem->tx), 0, sizeof(QueueMem));
    d->control.next = d->control.seen = 0;
    d->tx.next = d->tx.seen = 0;
    for (auto& sl : d->slots) sl = {};
    for (StreamState& s : d->outputs) {
        s.running = false;
        s.posted = 0;
        s.pending = 0;
    }
    if (!set_queue(d, d->control, kVirtioSoundControl, &d->mem->control) ||
        !set_queue(d, d->tx, kVirtioSoundTx, &d->mem->tx)) {
        return false;
    }
    d->io.driver_ok();
    return true;
}

} // namespace

SndDev* probe_virtio_snd_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (pinfo.device != kVirtioPciModern + kVirtioIdSound) return nullptr;
    auto* d = usr::make<VirtioSound>();
    if (!d) return nullptr;
    const char* const why = start(d, ring, pinfo);
    usr::KlogLine log(ring);
    log.s("[snd] virtio: ");
    if (why) {
        log.s(why);
        d->io.reset();
        if (d->mem) (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(d->mem), sizeof(SoundMem), 0, 281));
        usr::destroy(d);
        return nullptr;
    }
    log.u(d->outputs.size()).s(" output streams");
    d->name = "virtio-snd", d->hw_present = true;
    d->pci_bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    d->streams = static_cast<uint32_t>(d->outputs.size());
    d->play_open = sound_open, d->play_run = sound_run, d->play_position = sound_position;
    d->suspend = sound_suspend, d->resume = sound_resume;
    return d;
}

} // namespace snd
