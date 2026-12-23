// SPDX-License-Identifier: GPL-2.0-only
// clang++ -std=c++20 -Iinclude -Igpu -Iuser -Ii2c -ffunction-sections -Wl,--gc-sections scripts/test-intel-gen9.cc -o
// /tmp/test-gen9
#include "drivers/intel-gen9/driver.cc"
namespace usr {
void* malloc(size_t n) { return __builtin_malloc(n); }
void free(void* p) { __builtin_free(p); }
} // namespace usr
int main() {
    static uint32_t regs[0x1000000 / 4];
    static uint32_t aperture[1920 * 1080];
    abi::PciDevInfo p{};
    p.bar[0].va = reinterpret_cast<uintptr_t>(regs);
    p.bar[0].flags = abi::kPciBarMapped;
    p.bar[0].map_size = sizeof(regs);
    p.bar[2].va = reinterpret_cast<uintptr_t>(aperture);
    p.bar[2].flags = abi::kPciBarMapped;
    p.bar[2].map_size = sizeof(aperture);
    p.fb_boot_bar = 2;
    p.fb_boot_bpp = 32;
    p.fb_boot_width = 1024;
    p.fb_boot_height = 768;
    p.fb_boot_pitch = 4096;
    auto probe = [&] { return fb::probe_panel(p, false); };
    if (probe())
        return 1;
    regs[0x6f400 / 4] = 0x80000000;
    auto d = probe();
    if (!d || d->pixels != aperture || d->fb_bytes != 1024 * 768 * 4)
        return 2;
    auto brightness = [&](unsigned n) { return d->hw_set(d, "brightness", 10, n); };
    if (brightness(50))
        return 3;
    regs[0xc8250 / 4] = 0x80000000;
    regs[0xc8254 / 4] = 1000;
    regs[0xc8258 / 4] = 250;
    if (brightness(4) || brightness(101) || !brightness(75) || regs[0xc8258 / 4] != 750)
        return 4;
    gpu::Vec<char> out;
    d->hw_status(d, out);
    out.push(0);
    if (!__builtin_strstr(out.data(), "brightness=75"))
        return 7;
    p.fb_boot_off = sizeof(aperture) - 4;
    if (probe())
        return 5;
    p.fb_boot_off = ~0ull;
    if (probe())
        return 6;
    p.fb_boot_off = 0;
    regs[0x6f000 / 4] = 0x81f077f;
    regs[0x6f00c / 4] = 0x4750437;
    regs[0x70180 / 4] = 0x84000000;
    regs[0x70188 / 4] = 64;
    regs[0x70190 / 4] = 0x02ff03ff;
    regs[0x6001c / 4] = 0x03ff02ff;
    regs[0x70240 / 4] = 0x80004004;
    regs[0x68180 / 4] = 0x90800000;
    regs[0x68174 / 4] = 0x7800438;
    for (unsigned i = 0; i < 2025; i++)
        regs[0x800000 / 4 + i * 2] = 0x10000001 + i * 4096;
    if (probe()->hw_set_mode)
        return 8;
    regs[0x800000 / 4 + 2025 * 2] = 0x10000001 + 2025 * 4096;
    d = probe();
    if (!d->hw_set_mode || !d->hw_get_modes)
        return 9;
    gpu::Vec<abi::DrmModeInfo> modes;
    d->hw_get_modes(d, modes);
    if (modes.size() != 2 || modes[0].width != 1920 || modes[1].width != 1024)
        return 10;
    if (d->hw_set_mode(d, 1920, 1080, 32) || d->width != 1024)
        return 11; // no vblank
    if (d->hw_set_mode(d, 1280, 720, 32) || d->hw_set_mode(d, 1920, 1080, 16))
        return 12;
    regs[0x70188 / 4] = 120;
    regs[0x70190 / 4] = 0x0437077f;
    regs[0x6001c / 4] = 0x077f0437;
    regs[0x68180 / 4] = regs[0x68174 / 4] = 0;
    if (probe()->width != 1920 || d->height != 1080 || d->pitch != 7680)
        return 13;
    auto hdmi = [&](unsigned n) { return d->hw_set(d, "hdmi", 4, n); };
    regs[0x45404 / 4] = 0x50000005;
    regs[0x7027c / 4] = 0x01bd0000;
    regs[0x7127c / 4] = 0x037b01be;
    regs[0x64ea8 / 4] = 0x18;
    regs[0x64eac / 4] = 0xa1;
    regs[0x6c058 / 4] = 9;
    regs[0x6c05c / 4] = 0xa00001;
    if (hdmi(2) || hdmi(1) || !hdmi(0)) return 14;
    regs[0xc4000 / 4] = 1u << 21;
    regs[0x71008 / 4] = 0x80000000;
    if (hdmi(1) || regs[0x71008 / 4] != 0x80000000 || fb::g_panel.failure) return 15;
    regs[0x71008 / 4] = 0;
    if (hdmi(1) || fb::g_panel.failure != fb::Panel::Power || regs[0x45404 / 4] != 0x50000005) return 16;
    regs[0x45404 / 4] |= 16;
    if (hdmi(1) || fb::g_panel.failure != fb::Panel::Lock || regs[0x45404 / 4] != 0x50000015 ||
        regs[0x6c058 / 4] != 9 || regs[0x6c05c / 4] != 0xa00001 || regs[0x46014 / 4] ||
        regs[0x6c040 / 4] || regs[0x6c044 / 4] || regs[0x70180 / 4] != 0x84000000) return 17;
    return 0;
}
