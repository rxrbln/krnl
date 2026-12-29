// Terminal sequences on the boot console's screens: VGA text and framebuffer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <string>
#include <vector>

#include <sys/mman.h>

#include "hal/common/fb_text.h"
#include "hal/common/x86_vga.h"

// Font of full blocks, but for the space
struct Font {
    uint8_t data[4 + 256 * 8];
    constexpr Font() : data{} {
        for (int i = 4; i < 4 + 256 * 8; ++i) data[i] = (i - 4) / 8 == ' ' ? 0 : 0xFF;
    }
};
extern constinit const Font g_font asm("g_mod_font8x8_start");
constinit const Font g_font;

namespace {

constexpr uintptr_t kText = 0x20000000;
using Vga = hal::x86::VgaText<kText>;
int g_checks = 0, g_fails = 0;
uint16_t g_cursor = 0;
uint8_t g_index = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) ++g_fails, std::printf("FAIL: %s\n", what);
}

void outb(uint16_t port, uint8_t v) {
    if (port == 0x3D4) g_index = v;
    else if (g_index == 0x0E) g_cursor = static_cast<uint16_t>((g_cursor & 0xFF) | v << 8);
    else if (g_index == 0x0F) g_cursor = static_cast<uint16_t>((g_cursor & 0xFF00) | v);
}

void put(Vga& v, const std::string& s) {
    for (char c : s) v.putc(c);
    v.update_cursor(outb);
}

std::string line(uint32_t row) {
    std::string s;
    for (uint32_t c = 0; c < 80; ++c) s += static_cast<char>(Vga::cells(row)[c]);
    return s.substr(0, s.find_last_not_of(' ') + 1);
}
uint8_t attribute(uint32_t row, uint32_t col) { return static_cast<uint8_t>(Vga::cells(row)[col] >> 8); }
bool at(uint32_t row, uint32_t col) { return g_cursor == row * 80 + col; }

void test_vga() {
    Vga v;
    v.clear();
    // The screen of rivr's vi
    const std::string wide(80, 'x');
    std::string s = "\x1b[?25l\x1b[H" + wide + "\x1b[K\r\nsecond\x1b[K\r\n";
    for (int i = 2; i < 23; ++i) s += "~\x1b[K\r\n";
    put(v, s);
    check(g_cursor == 80 * 25, "hidden cursor");
    put(v, "\x1b[7mfile  2,4\x1b[0m\x1b[K\x1b[2;4H\x1b[?25h");
    check(at(1, 3), "vi's cursor");
    check(line(0).substr(0, 79) == wide.substr(0, 79) && line(1) == "second" && line(22) == "~" && line(23) == "file  2,4", "a full row takes one row");
    check(attribute(23, 0) == 0x70 && attribute(23, 20) == 0x07 && attribute(1, 0) == 0x07, "status in reverse");
    put(v, "\x1b[A\x1b[2C");
    check(at(0, 5), "up and right");
    put(v, "\x1b[B\x1b[4D");
    check(at(1, 1), "down and left");
    put(v, "\x1b[99;999H");
    check(at(24, 79), "limits");
    put(v, "\x1b[H");
    check(at(0, 0), "home");
    put(v, "\x1b[3dab\x1b[10Gc\x1b[2K");
    check(at(2, 10) && line(2).empty(), "row, column, clear line");

    v.clear();
    put(v, "one\r\ntwo\r\nthree\x1b[2;2H\x1b[J");
    check(line(0) == "one" && line(1) == "t" && line(2).empty(), "clear below");
    put(v, "\x1b[2J");
    check(line(0).empty() && at(1, 1), "clear keeps the cursor");
    put(v, "\x1b[H" + wide);
    check(at(0, 79), "waits at the end of a row");
    put(v, "y");
    check(at(1, 1) && line(1) == "y", "then wraps");
    put(v, "\x1b[25;1Hlast\nnext");
    check(line(23) == "last" && line(24) == "next", "scrolls");
    put(v, "\x1b[2;1H\x1b[01;34mdir\x1b[0m \x1b[38;5;34mz\x1b[41mr\x1b[m.");
    check(attribute(1, 0) == 0x09 && attribute(1, 4) == 0x07 && attribute(1, 5) == 0x47 && attribute(1, 6) == 0x07, "colors");
    put(v, "\r\x1b[K\x1b]0;title\a\x1b(B\x1b[>c\x1b[?7lok");
    check(line(1) == "ok", "sequences without effect");
    put(v, "\x1b[1\n2");
    check(line(2).back() == '2', "broken off sequence");
    put(v, "\x1b[5;6H\x1b" "7\x1b[H\x1b" "8");
    check(at(4, 5), "saved cursor");
}

bool lit(const std::vector<uint32_t>& f, uint32_t w, uint32_t row, uint32_t col) { return f[(row * 16 + 4) * w + col * 8 + 3] != 0; }
bool underlined(const std::vector<uint32_t>& f, uint32_t w, uint32_t row, uint32_t col) { return f[(row * 16 + 15) * w + col * 8 + 3] != 0; }

void test_framebuffer() {
    constexpr uint32_t kWidth = 84, kHeight = 70; // not whole characters
    std::vector<uint32_t> f(kWidth * kHeight);
    hal::FbText t;
    t.width = t.stride = kWidth, t.height = kHeight;
    t.attach(reinterpret_cast<uintptr_t>(f.data()));
    const auto put = [&](const std::string& s) { t.write(s.data(), s.size()); };
    put("ab\x1b[3;5Hc");
    check(lit(f, kWidth, 0, 0) && lit(f, kWidth, 0, 1) && lit(f, kWidth, 2, 4) && !lit(f, kWidth, 2, 5), "framebuffer addressing");
    check(underlined(f, kWidth, 2, 5) && !underlined(f, kWidth, 0, 2), "framebuffer cursor");
    put("\x1b[H");
    check(!underlined(f, kWidth, 2, 5) && !underlined(f, kWidth, 0, 0), "cursor inverts the character below");
    put("\x1b[?25l");
    check(underlined(f, kWidth, 0, 0), "hidden cursor leaves the character");
    put("\x1b[2J\x1b[Ha\nbb\nccc\ndddd");
    uint32_t top, bottom;
    t.take_dirty(top, bottom);
    put("\nX");
    check(t.row == 3 && t.col == 1 && lit(f, kWidth, 0, 1) && lit(f, kWidth, 1, 2) &&
          lit(f, kWidth, 2, 3) && lit(f, kWidth, 3, 0) && !lit(f, kWidth, 3, 1), "newline scrolls and clears the last row");
    check(t.take_dirty(top, bottom) && top == 0 && bottom == 64, "scroll dirties all complete rows");
    put("123456789");
    check(lit(f, kWidth, 3, 9) && !lit(f, kWidth, 2, 9), "full bottom row waits for more text");
    put("z");
    check(t.row == 3 && t.col == 1 && lit(f, kWidth, 2, 9) && !lit(f, kWidth, 3, 1), "long line scrolls once");
}

void test_efi_scroll() {
    hal::FramebufferText<8> t;
    t.width = 16, t.height = 19, t.stride = 20;
    t.bg = 0x101820;
    std::vector<uint32_t> f(t.stride * t.height, 0xdeadbeef);
    t.attach(reinterpret_cast<uintptr_t>(f.data()));
    for (char c : std::string("aa\n\x1b[32mbb\nX")) t.feed(c);
    check(t.row == 1 && t.col == 1 && f[0] == t.rgb(2) && f[8] == t.rgb(2) &&
          f[8 * t.stride] == t.rgb(2) && f[8 * t.stride + 8] == t.bg, "EFI scrolls once after a full line");
    check(f[16] == 0xdeadbeef && f[16 * t.stride] == t.bg, "scroll preserves pitch padding and partial rows");
    t.feed('\n');
    check(f[0] == t.rgb(2) && f[8] == t.bg && f[8 * t.stride] == t.bg, "repeated scroll clears stale cells");
}

} // namespace

int main() {
    if (mmap(reinterpret_cast<void*>(kText), 4096 * 2, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) == MAP_FAILED) return 2;
    test_vga();
    test_framebuffer();
    test_efi_scroll();
    std::printf("%s: %d checks, %d failed\n", g_fails ? "FAIL" : "PASS", g_checks, g_fails);
    return g_fails != 0;
}
