// Host test of DCN cursor adoption and register programming.
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "abi/cursor.h"
#include "drivers/amd-rdna/rdna_device.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>

namespace fb::rdna {
void Device::delay(uint32_t us) const { assert(us == 20000); }
bool Device::wait(uint32_t reg, uint32_t mask, uint32_t value, uint32_t timeout) const {
    assert(reg == dcn.cursor.dpp && mask == 0x10000 && !value && timeout == 50000);
    return (read(reg) & mask) == value;
}
} // namespace fb::rdna

using namespace fb::rdna;
namespace {
constexpr uint32_t kBase = 0x34c0, kMpc = 0x9000, kBoot = 0x1000;
uint32_t mmio[0x20000], vram[0x40000], shape[4096];

void check(bool navi33, bool apu, uint32_t pipe, bool renoir = false) {
    std::memset(mmio, 0, sizeof(mmio));
    Device d{};
    auto& b = d.base;
    d.mmio = reinterpret_cast<uintptr_t>(mmio);
    d.vram = reinterpret_cast<uintptr_t>(vram);
    d.mc = 0x123400000000ull;
    d.physical = 0x80000000;
    d.bytes = sizeof(vram);
    d.isa = renoir ? Isa::kGfx9Display : navi33 ? Isa::kGfx11 : Isa::kGfx103;
    d.apu = apu;
    b.pixels = reinterpret_cast<volatile uint32_t*>(d.vram + kBoot);
    b.width = 512;
    b.height = 384;
    b.pitch = 2048;
    b.fb_bytes = b.pitch * b.height;
    d.floor = kBoot + b.fb_bytes;
    if (renoir) {
        mmio[kBase + 0x1b41 + pipe * 0x80] = 1;
    } else if (navi33 || apu) {
        assert(d.ip.ips.push({kHwDmu, 0, 3, uint8_t(navi33 ? 2 : 1), uint8_t(navi33 ? 1 : 5), 0, 0, 4}));
        for (uint32_t base : {0x12u, 0xc0u, kBase, kMpc}) assert(d.ip.base_list.push(base));
        d.dcn.active = true;
        d.dcn.base = kBase;
        d.dcn.pipe = pipe;
    }
    const uint32_t fb = kBase + (navi33 || (apu && !renoir) ? 0x475 : 0x493);
    mmio[fb] = mmio[fb + 1] = d.mc >> 24;
    mmio[fb + 2] = d.physical >> 24;
    const uint32_t h = kBase + pipe * 0xdc, inuse = h + (navi33 ? 0x624 : 0x625);
    mmio[h + 0x60a] = mmio[inuse] = kBoot;
    mmio[h + 0x60b] = mmio[inuse + 1] = d.mc >> 32;
    mmio[h + 0x5e5] = 8;
    mmio[h + 0x5ea] = b.width | (b.height << 16);
    mmio[h + 0x607] = b.pitch / 4 - (navi33 || apu);
    mmio[h + 0x5f6] = 7;
    const uint32_t settings = h + (renoir ? 0x65e : navi33 ? 0x65b : 0x65c);
    mmio[settings + 1] = 1u << 18; // half a reference cycle per pixel
    const uint32_t mpcc = renoir ? kBase + 0x1271 + pipe * 0x1b : kMpc + pipe * (navi33 ? 0x15 : 0x20);
    mmio[mpcc] = pipe;
    mmio[mpcc + 2] = 1;
    const uint32_t lock = renoir ? kBase + 0x1366 : kMpc + (navi33 ? 0x3b0 : 0x518);
    const uint32_t cur = h + 0x678, dpp = kBase + (renoir ? 0xce0 : 0xcf1) + pipe * 0x16b;

    // No private allocation, cursor writes or advertised hooks on rejection.
    auto reject = [&](uint32_t reg, uint32_t value) {
        const uint32_t saved = mmio[reg];
        mmio[reg] = value;
        dcn_attach_cursor(d);
        assert(!b.hw_cursor && !b.hw_cursor_set && !b.hw_cursor_move && d.bytes == sizeof(vram));
        assert(mmio[reg] == value && !mmio[cur + 1]);
        mmio[reg] = saved;
    };
    reject(fb + 2, 0);
    reject(inuse, kBoot + 256);
    reject(inuse + 1, mmio[inuse + 1] | (1u << 28));
    reject(h + 0x61b, 0x100);
    reject(h + 0x5e7, 4);
    reject(h + 0x5f3, 1);
    reject(h + 0x607, 10);
    reject(mpcc, 15);
    reject(mpcc + 2, 15);
    reject(lock, 1);
    reject(cur, 1);
    reject(cur + 6, 1);
    reject(dpp, 1);
    mmio[kBase + 0x60b] = d.mc >> 32;
    reject(kBase + 0x60a, kBoot); // another pipe reading the boot surface
    if (renoir) {
        reject(kBase + 0x5ea, 640 | (480 << 16));
        reject(kBase + 0x1b41, 1);
        reject(kBase + 0x1b41 + pipe * 0x80, 0);
        reject(mpcc + 2, 0);
    } else if (!navi33 && !apu) {
        --mmio[h + 0x607];
        assert(dcn_boot_plane(d) == h);
        ++mmio[h + 0x607];
    } else {
        d.dcn.pipe = 0;
        dcn_attach_cursor(d);
        assert(!b.hw_cursor);
        d.dcn.pipe = pipe;
        ++d.ip.ips[0].revision;
        dcn_attach_cursor(d);
        assert(!b.hw_cursor);
        --d.ip.ips[0].revision;
    }
    d.bytes = d.floor + 4096;
    dcn_attach_cursor(d);
    assert(!b.hw_cursor && d.bytes == d.floor + 4096);
    d.bytes = sizeof(vram);
    dcn_attach_cursor(d);
    if (renoir) assert(d.dcn.active && d.dcn.pipe == pipe && d.dcn.fb_off == kBoot);
    assert(b.hw_cursor && b.hw_cursor_set && b.hw_cursor_move);
    assert(d.bytes == sizeof(vram) - 32768 && !mmio[cur] && !mmio[dpp]);
    assert(b.hw_cursor_move(&b, 103, 54, true) && !mmio[cur]);
    assert(!b.hw_cursor_set(&b, nullptr, 0, 0));
    if (navi33) mmio[cur] = 4;
    shape[0] = 0xff102030;
    shape[4095] = 0x80603010;
    assert(b.hw_cursor_set(&b, shape, 3, 4));
    assert(mmio[cur] == (navi33 || (apu && !renoir) ? 0x03000305u : 0x03000301u) && mmio[dpp] == 0x31 && !mmio[lock]);
    assert(mmio[cur + 1] == d.bytes && mmio[cur + 2] == d.mc >> 32);
    assert(mmio[cur + 3] == 0x00400040 && mmio[cur + 4] == 0x00670036);
    assert(mmio[cur + 5] == 0x30004 && mmio[cur + 7] == 50);
    assert(mmio[settings] == 0x300 && mmio[settings + 1] == 1u << 18);
    assert(mmio[h + 0x5f6] == (navi33 ? 3u : 7u));
    assert(abi::le32_to_cpu(vram[d.bytes / 4]) == shape[0]);
    assert(abi::le32_to_cpu(vram[d.bytes / 4 + 4095]) == shape[4095]);
    shape[0] = 0xffabcdef;
    mmio[dpp] |= 0x10000;
    assert(!b.hw_cursor_set(&b, shape, 1, 1) && mmio[cur + 1] == d.bytes);
    assert(b.hw_cursor_move(&b, 103, 54, true) && mmio[cur + 5] == 0x30004);
    mmio[dpp] &= ~0x10000u;
    assert(b.hw_cursor_set(&b, shape, 1, 1));
    assert(mmio[cur + 1] == d.bytes + 16384 && mmio[cur + 5] == 0x10001 && mmio[cur + 7] == 51);
    assert(abi::le32_to_cpu(vram[d.bytes / 4]) == 0xff102030);
    assert(abi::le32_to_cpu(vram[d.bytes / 4 + 4096]) == shape[0]);
    assert(b.hw_cursor_move(&b, -2, -3, true));
    assert(!mmio[cur + 4] && mmio[cur + 5] == 0x30004 && !mmio[cur + 7]);
    assert(b.hw_cursor_move(&b, 512, 384, true) && (mmio[cur] & 1));
    assert(b.hw_cursor_move(&b, 513, 384, true) && !(mmio[cur] & 1) && !(mmio[dpp] & 1));
    assert(b.hw_cursor_move(&b, 1, 1, true) && (mmio[dpp] & 1));
    assert(b.hw_cursor_move(&b, INT32_MIN, INT32_MAX, true) && !(mmio[cur] & 1));
    assert(b.hw_cursor_move(&b, 0, 0, true) && (mmio[dpp] & 1));
    assert(b.hw_cursor_move(&b, 0, 0, false) && !(mmio[cur] & 1) && !(mmio[dpp] & 1));
    // Exercise the same shape decoder and hotspot data as gpu-srv.
    auto* file = std::fopen("assets/cursor.cur", "rb");
    assert(file);
    uint8_t asset[4096];
    const size_t len = std::fread(asset, 1, sizeof(asset), file);
    std::fclose(file);
    for (uint32_t i = 0; i < 4; ++i) {
        uint32_t hx, hy;
        assert(abi::cursor::decode_asset_argb64x64(asset, len, static_cast<abi::cursor::Shape>(i), shape, &hx, &hy));
        assert(b.hw_cursor_set(&b, shape, hx, hy));
        assert(b.hw_cursor_move(&b, 0, 0, true));
        assert(mmio[cur + 5] == ((hx << 16) | hy));
        for (uint32_t j = 0; j < 4096; ++j)
            assert(abi::le32_to_cpu(vram[mmio[cur + 1] / 4 + j]) == shape[j]);
    }
    assert(mmio[h + 0x60a] == kBoot && !mmio[h + 0x61b] && !mmio[lock]);
}
} // namespace

int main() {
    check(false, true, 1, true);
    check(false, false, 4);
    check(false, true, 2);
    check(true, false, 3);
    std::puts("RDNA DCN cursor tests passed");
}
