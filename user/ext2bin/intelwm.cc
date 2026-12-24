// Gen9 firmware framebuffer: fill in missing low power watermarks before running a graphics server.
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/acpi.h"
#include "common/pci_client.h"
#include "libc/fcntl.h"
#include "libc/internal.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"
#include "libc/unistd.h"
#include "../../gpu/drivers/intel-gen8/watermarks.h"

namespace {
using namespace fb::gen8;

uint64_t now_us() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec) * 1000000 + t.tv_nsec / 1000;
}

struct Console {
    volatile uint32_t* mmio = nullptr;
    uint32_t rd(uint32_t r) const { return mmio[r / 4]; }
    void wr(uint32_t r, uint32_t v) { mmio[r / 4] = v; }

    template <class Cond> bool wait_for(Cond cond, uint32_t us) const {
        const uint64_t end = now_us() + us;
        do {
            if (cond()) return true;
        } while (now_us() < end);
        return cond();
    }
    bool wait(uint32_t r, uint32_t mask, uint32_t v, uint32_t us) const {
        return wait_for([&] { return (rd(r) & mask) == v; }, us);
    }

    bool open() {
        const int fd = ::open("/dev/fb0/ctl", O_RDONLY);
        if (fd >= 0) {
            close(fd);
            return false;
        }
        auto& ring = krnl_libc::ring();
        auto cfg = [&](uint32_t off) {
            uint32_t v;
            return usr::pci_cfg_read32(ring, 0x10, off, &v) ? v : ~0u;
        };
        const uint32_t id = cfg(0), command = cfg(4), low = cfg(0x10), high = cfg(0x14);
        if ((id & 0xffff) != 0x8086 || !wm::supported(id >> 16) || command == ~0u || !(command & 2) ||
            (low & 15) != 4 || high == ~0u) return false;
        const uint64_t base = uint64_t{high} << 32 | (low & ~15u);
        if (!base || (base & 0xffffff)) return false;
        uint64_t addr = 0;
        auto q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&addr), sizeof(addr), abi::kDevMapPhys, 1);
        q.aux[0] = base;
        q.aux[1] = 0x139000;
        if (usr::ring_call(ring, q) < 0 || !addr) return false;
        mmio = reinterpret_cast<volatile uint32_t*>(addr);
        return true;
    }
};
} // namespace

extern "C" int main(int argc, char** argv) {
    const bool test = argc == 2 && !strcmp(argv[1], "test");
    const bool apply = argc == 2 && !strcmp(argv[1], "apply");
    if (!test && !apply && argc != 1) return puts("usage: intelwm [test|apply]"), 2;
    Console d;
    if (!d.open()) return puts("intelwm: display in use, unsupported GPU or insufficient privileges"), 1;
    wm::Plan plan;
    if (!plan.prepare(d)) return puts("intelwm: no eligible firmware display or latency data"), 1;
    printf("%ux%u clock bound %u kHz\n", plan.mode.width(), plan.mode.height(), plan.clock);
    for (unsigned i = 0; i < 8; ++i) printf("WM%u %08x -> %08x\n", i, plan.original[i], plan.target[i]);
    if (!test && !apply) return 0;
    switch (plan.apply(d)) {
    case wm::Plan::Result::Skipped: return puts("intelwm: configuration changed"), 1;
    case wm::Plan::Result::Restored: return puts("intelwm: verification failed, restored"), 1;
    case wm::Plan::Result::RestoreFailed: return puts("intelwm: restore not verified"), 1;
    case wm::Plan::Result::Applied: break;
    }
    if (apply) return puts("intelwm: applied"), 0;
    const uint32_t frame = d.rd(reg::kFrameCount);
    sleep(12);
    const uint32_t frames = d.rd(reg::kFrameCount) - frame;
    const bool ok = plan.matches(d, plan.target) && frames;
    if (!plan.restore(d)) return puts("intelwm: restore not verified"), 1;
    printf("intelwm: %u frames, verified=%u, restored\n", frames, ok);
    return ok ? 0 : 1;
}
