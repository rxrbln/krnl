// A stream that nothing can hold up, from a synchronous serial port that makes its own clock, through a DMA ring of the kernel: what is lost, how
// late the program sees a part, what is left of the processor. Nothing has to be connected; the port drives its clock and frame pins.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/pthread.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/time.h"
#include "libc/unistd.h"
#include "abi/platform.h"
#include "common/bfin_sport.h"
#include "common/dma_ring.h"
#include "common/pci_client.h"

namespace {

constexpr uint32_t kLine = 2048u, kLines = 128u, kWord = 14u; // bits, in 16
constexpr uint32_t kBeyond = 0x10001u * (0xFFFFu << kWord & 0xFFFFu);
constexpr usr::SportFormat kFast{16'000'000u, 16u, kWord, usr::kSportTwoLines};
constexpr usr::SportFormat kSlow{1'000'000u, 16u, 16u, 0u}, kWait{200'000u, 16u, 16u, 0u};

abi::IoRing g_ring;
uint32_t g_hz; // of the core
volatile uint32_t g_spare;    // counts while nothing else runs
volatile bool g_end;

int32_t call(abi::OpCode op, uint32_t handle, const void* addr, uint32_t len, uint32_t flags, uint64_t offset = 0, uint64_t a0 = 0, uint64_t a1 = 0) {
    abi::Sqe q = usr::make_sqe(op, handle, reinterpret_cast<uintptr_t>(addr), len, flags, 1);
    q.offset = offset, q.aux[0] = a0, q.aux[1] = a1;
    return usr::ring_call(g_ring, q);
}

uint32_t ticks() {
    uint32_t t;
    asm volatile("%0 = CYCLES;" : "=d"(t));
    return t;
}

void* spare(void*) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetPrio, 0, 0, 0, 19u, 1));
    while (!g_end) g_spare = g_spare + 1;
    return nullptr;
}

} // namespace

extern "C" int main(int argc, char** argv) { // with an argument on that CPU
    usr::ring_init(g_ring);
    abi::PlatformDevInfo dev{};
    if (!usr::find_platform_dev(g_ring, abi::kPlatformBfinSport, dev)) return printf("[bfin-dma] no serial port\n"), 1;
    const usr::Sport port{dev};
    const uint32_t input = port.channel(port.kReceive), output = port.channel(port.kSend);
    const uint32_t kIn = abi::kDmaRingFromDevice | port.width(kFast);
    auto* const copy = static_cast<uint32_t*>(malloc(kLine));
    int32_t rc = call(abi::OpCode::kIrqClaim, input, nullptr, 0, 0);
    if (rc == 0) rc = call(abi::OpCode::kIrqClaim, output, nullptr, 0, 0);
    if (rc != 0) return printf("[bfin-dma] no interrupt (%d)\n", static_cast<int>(rc)), 1;
    if (argc > 1) (void)call(abi::OpCode::kSetAffinity, 0, nullptr, 0, 1u << strtoul(argv[1], nullptr, 0));
    pthread_t thread;
    if (pthread_create(&thread, nullptr, spare, nullptr) != 0) return 1;

    sleep(3); // the rest of the system comes up
    timespec a{}, b{};
    clock_gettime(CLOCK_MONOTONIC, &a);
    const uint32_t before = g_spare, start = ticks();
    sleep(1);
    const uint32_t spent = ticks() - start, free_rate = g_spare - before; // in so many clocks
    clock_gettime(CLOCK_MONOTONIC, &b);
    g_hz = static_cast<uint32_t>(uint64_t{spent} * 1000000000u / static_cast<uint64_t>((b.tv_sec - a.tv_sec) * 1000000000LL + b.tv_nsec - a.tv_nsec));
    const uint32_t per_us = g_hz / 1000000u;

    enum Use { kLook, kRead, kCopy };
    struct Way { const char* name; uint32_t lines; bool cached; Use use; };
    static constexpr Way kWays[] = {
        {"1 line an interrupt", 1, false, kLook},  {"8 lines", 8, false, kLook},     {"32 lines", 32, false, kLook},
        {"8 lines, read past the cache", 8, false, kRead}, {"8 lines, read", 8, true, kRead}, {"8 lines, copied and read", 8, true, kCopy},
    };
    for (const Way& w : kWays) {
        usr::DmaStream in;
        rc = in.open(g_ring, input, kIn, kLine * w.lines, kLines / w.lines, w.cached);
        if (rc == 0) rc = in.start(g_ring);
        uint32_t seen = 0, waits = 0, late = 0, sum = 0;
        uint32_t odd = 0; // bits beyond a word's
        const uint32_t from = g_spare, t0 = ticks();
        if (rc != 0 || !port.start(port.kReceive, kFast)) return printf("[bfin-dma] no stream (%d)\n", static_cast<int>(rc)), 1;
        while (ticks() - t0 < 2u * g_hz) {
            const int32_t got = in.wait(g_ring, 100u);
            if (got == abi::kErrAgain) continue;
            if (got <= 0) break;
            const uint32_t delay = ticks() - static_cast<uint32_t>(in.state->time);
            sum += delay / 64u, ++waits;
            if (delay > late) late = delay;
            while (const uint8_t* const part = in.next()) {
                for (uint32_t n = 0; n < w.lines; ++n, ++seen) {
                    const void* line = part + n * kLine;
                    if (w.use == kCopy) line = memcpy(copy, line, kLine);
                    if (w.use != kLook) for (uint32_t i = 0; i < kLine / 4u; ++i) odd |= static_cast<const uint32_t*>(line)[i] & kBeyond;
                }
            }
        }
        const uint32_t time = ticks() - t0, spare_now = g_spare - from;
        const bool lost = port.failed(port.kReceive) || in.lost;
        const uint32_t errors = in.state->errors;
        in.close(g_ring); // first the channel (anomaly 05000278)
        port.stop(port.kReceive);
        const uint32_t due = static_cast<uint32_t>(uint64_t{time} * port.rate(kFast) / kFast.frame / (kLine / 4u) / g_hz);
        printf("[bfin-dma] %s: lines=%u of %u%s waits=%u late avg=%u max=%u us, busy %u %%, errors=%u%s\n", w.name,
               static_cast<unsigned>(seen), static_cast<unsigned>(due), lost ? " SOME LOST" : "", static_cast<unsigned>(waits),
               static_cast<unsigned>(waits ? sum / waits * 64u / per_us : 0u), static_cast<unsigned>(late / per_us),
               static_cast<unsigned>(100u - uint64_t{spare_now} * 100u * spent / free_rate / time), static_cast<unsigned>(errors), odd ? " ODD" : "");
    }
    g_end = true;
    pthread_join(thread, nullptr);
    // The next word comes long after the interrupt of the last one, and there are only two parts
    {
        constexpr uint32_t kFew = 50u;
        usr::DmaStream in;
        rc = in.open(g_ring, input, abi::kDmaRingFromDevice | port.width(kWait), kFew * 2u, 2u);
        if (rc == 0) rc = in.start(g_ring);
        if (rc != 0 || !port.start(port.kReceive, kWait)) return printf("[bfin-dma] no slow stream (%d)\n", static_cast<int>(rc)), 1;
        uint32_t seen = 0;
        const uint32_t t0 = ticks();
        while (ticks() - t0 < g_hz) {
            if (in.wait(g_ring, 100u) <= 0) continue;
            while (in.next()) ++seen;
        }
        const uint32_t due = port.rate(kWait) / kWait.frame / kFew;
        printf("[bfin-dma] two parts: %u of %u%s %s\n", static_cast<unsigned>(seen), static_cast<unsigned>(due), in.lost ? " SOME LOST" : "",
               seen + 2u >= due ? "ok" : "FAILED");
        in.close(g_ring);
        port.stop(port.kReceive);
    }
    // The other way, with nothing else to do: the clocks of the port and of the program have to agree although the core rests
    constexpr uint32_t kWords = 32u, kSeconds = 4u;
    usr::DmaStream out;
    rc = out.open(g_ring, output, port.width(kSlow), kWords * 2u, 64u);
    if (rc == 0) memset(out.mem, 0, kWords * 2u * 64u), rc = out.start(g_ring);
    if (rc != 0 || !port.start(port.kSend, kSlow)) return printf("[bfin-dma] no output (%d)\n", static_cast<int>(rc)), 1;
    uint32_t sent = 0;
    const uint32_t t0 = ticks();
    while (ticks() - t0 < kSeconds * g_hz) {
        if (out.wait(g_ring, 100u) <= 0) continue;
        while (out.next()) ++sent;
    }
    printf("[bfin-dma] sent: parts=%u of %u%s errors=%u\n", static_cast<unsigned>(sent), static_cast<unsigned>(port.rate(kSlow) * kSeconds / kSlow.frame / kWords),
           port.failed(port.kSend) || out.lost ? " SOME MISSED" : "", static_cast<unsigned>(out.state->errors));
    out.close(g_ring);
    port.stop(port.kSend);
    // What the kernel has to refuse
    constexpr uint32_t kMemory = kLine * kLines + 4096u;
    uint64_t phys = 0;
    const int32_t shm = call(abi::OpCode::kShmCreate, 0, nullptr, kMemory, abi::kShmDma, 0, reinterpret_cast<uintptr_t>(&phys));
    if (shm <= 0 || !usr::shm_map(g_ring, static_cast<uint32_t>(shm))) return printf("[bfin-dma] no memory (%d)\n", static_cast<int>(shm)), 1;
    const auto refused = [&](uint32_t irq, uint32_t offset, uint32_t part, uint32_t parts, uint32_t state) {
        const abi::DmaRing a{static_cast<uint32_t>(shm), kIn, offset, part, parts, state};
        const bool ok = call(abi::OpCode::kDmaRing, irq, &a, sizeof(a), abi::kDmaRingOpen) < 0;
        if (!ok) printf("[bfin-dma] irq=%u offset=%#x part=%#x parts=%#x state=%#x taken\n", static_cast<unsigned>(irq), static_cast<unsigned>(offset),
                        static_cast<unsigned>(part), static_cast<unsigned>(parts), static_cast<unsigned>(state));
        if (!ok) call(abi::OpCode::kDmaRing, irq, nullptr, 0, abi::kDmaRingClose);
        return ok;
    };
    const bool all = refused(input, 0, kLine, kLines + 8u, 0) & refused(input, 0xFFFFF000u, 0x1000u, 2, 0) &
                     refused(input, 0, 0x10000u, 0x10000u, 0) & refused(input, 0, kLine, 4, kMemory + 4096u) &
                     refused(input, 0, kLine, 4, 0xFFFFFFFCu) & refused(input, 1, kLine, 4, 0) & refused(output + 1u, 0, kLine, 4, 0);
    printf("[bfin-dma] refused: %s\n", all ? "ok" : "FAILED");
    // The kernel stops what still runs at the end: a second run finds the channel free
    usr::DmaStream left;
    rc = left.open(g_ring, input, kIn, kLine, kLines, true);
    if (rc == 0) rc = left.start(g_ring);
    (void)port.start(port.kReceive, kFast);
    return rc != 0;
}
