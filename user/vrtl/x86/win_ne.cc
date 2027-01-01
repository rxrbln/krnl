// vrtl: Win16 NE (New Executable) loader, 16-bit LDT selector manager, and Pascal API thunk bridge
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"
#include "win_fnt.h"
#include "common/ttf_font.h"

#include "hw/x86_regs.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "libc/unistd.h"

#include <algorithm>

namespace vrtl {
void gdi_draw_text_pixels(uint8_t* dp, uint32_t bw, uint32_t bh, uint32_t pitch, uint32_t bpp, bool top_down, int32_t x, int32_t y,
                          int32_t clip_l, int32_t clip_t, int32_t clip_r, int32_t clip_b, const std::string& text, uint32_t fg_argb,
                          uint32_t bg_argb, bool opaque, int32_t scale);

// Optional host fonts. Cache glyph coverage and use the same advances for
// GetTextExtentPoint, DrawText(DT_CALCRECT) and output.
struct Win16Face {
    usr::TtfFont font;
    WinFnt bitmap;
    unsigned style = 0; // bold, italic
    bool slant = false;
    void metrics(unsigned h, float& asc, float& desc, float& gap) {
        if (!bitmap.height) return font.vmetrics(font.scale_for_pixel_height(h), asc, desc, gap);
        asc = float(bitmap.ascent * h) / bitmap.height;
        desc = asc - h;
        gap = 0;
    }
    std::unordered_map<unsigned, usr::TtfGlyph> glyphs;

    std::string family;
    unsigned registrations = 1;
    Win16Face() = default;
    explicit Win16Face(const char* var, const char* fallback = nullptr) {
        if (const char* path = ::getenv("VRTL_WIN_FONTS"); path && *path) {
            const auto dir = std::string(path) + "/";
            if (!font.load_file(dir + var) && fallback) slant = font.load_file(dir + fallback);
        }
    }
    const usr::TtfGlyph& glyph(unsigned ch, unsigned height) {
        const auto key = height * 256u + ch;
        auto it = glyphs.find(key);
        if (it != glyphs.end()) return it->second;
        auto& g = glyphs[key];
        if (bitmap.height) {
            const auto& src = bitmap.glyphs[ch >= bitmap.first && ch <= bitmap.last ? ch - bitmap.first : bitmap.fallback];
            const unsigned w = std::min(256u, (src.width * height + bitmap.height / 2) / bitmap.height);
            g.width = w;
            g.height = height;
            g.advance = w;
            g.bearing_y = (bitmap.ascent * height + bitmap.height / 2) / bitmap.height;
            g.alpha.resize(w * height);
            // FNT stores vertical strips of eight pixels, high bit first.
            for (unsigned y = 0; y < height; ++y)
                for (unsigned x = 0; x < w; ++x) {
                    const unsigned sx = x * src.width / w, sy = y * bitmap.height / height;
                    g.alpha[y * w + x] = src.bits[(sx / 8) * bitmap.height + sy] & (128 >> (sx % 8)) ? 255 : 0;
                }
        } else font.rasterize(ch, float(height), g);
        return g;
    }
    int measure(const std::string& text, int h) {
        float width = 0;
        for (unsigned char ch : text) width += glyph(ch, h).advance;
        return int(width + 0.5f);
    }
};
namespace {
// Read the family name (name ID 1) from the TrueType naming table. Win16
// face names are ANSI byte strings limited to LF_FACESIZE including NUL.
std::string win16_family(const std::vector<uint8_t>& bytes, unsigned id) {
    const auto* data = bytes.data();
    if (bytes.size() < 12) return {};
    const unsigned count = abi::rd_be16(data + 4);
    if (count > (bytes.size() - 12) / 16) return {};
    for (unsigned i = 0; i < count; ++i) {
        const auto* rec = data + 12 + 16 * i;
        if (memcmp(rec, "name", 4)) continue;
        const auto off = abi::rd_be32(rec + 8), size = abi::rd_be32(rec + 12);
        if (off > bytes.size() || size > bytes.size() - off || size < 6) return {};
        const auto* table = data + off;
        const unsigned n = abi::rd_be16(table + 2), strings = abi::rd_be16(table + 4);
        if (n > (size - 6) / 12) return {};
        for (unsigned j = 0; j < n; ++j) {
            const auto* name = table + 6 + j * 12;
            if (abi::rd_be16(name + 6) != id) continue;
            const unsigned len = abi::rd_be16(name + 8), start = strings + abi::rd_be16(name + 10);
            if (start + len > size || !len) continue;
            const unsigned step = abi::rd_be16(name) == 1 ? 1 : 2;
            std::string family;
            for (unsigned k = step - 1; k < len && family.size() < 31; k += step)
                family += static_cast<char>(table[start + k]);
            if (!family.empty()) return family;
        }
    }
    return {};
}

Win16Face* win16_face(bool serif, bool bold, bool italic = false) {
    if (italic) {
        static Win16Face sans("LiberationSans-Italic.ttf", "LiberationSans-Regular.ttf");
        static Win16Face sans_bold("LiberationSans-BoldItalic.ttf", "LiberationSans-Bold.ttf");
        static Win16Face roman("LiberationSerif-Italic.ttf", "LiberationSerif-Regular.ttf");
        static Win16Face roman_bold("LiberationSerif-BoldItalic.ttf", "LiberationSerif-Bold.ttf");
        auto* face = serif ? (bold ? &roman_bold : &roman) : (bold ? &sans_bold : &sans);
        if (face->font.loaded()) return face;
    }
    static Win16Face normal("LiberationSans-Regular.ttf"), heavy("LiberationSans-Bold.ttf");
    static Win16Face roman("LiberationSerif-Regular.ttf"), roman_bold("LiberationSerif-Bold.ttf");
    auto* face = serif ? (bold ? &roman_bold : &roman) : (bold ? &heavy : &normal);
    return face->font.loaded() ? face : nullptr;
}

// PALETTEENTRY uses the opposite byte order from a DIB's RGBQUAD.
uint32_t swap_red_blue(uint32_t c) {
    return ((c & 255) << 16) | (c & 0xff00ff00u) | ((c >> 16) & 255);
}

uint32_t halftone_rgb(unsigned i) {
    static constexpr uint32_t system[] = {
        0x000000, 0x800000, 0x008000, 0x808000, 0x000080, 0x800080, 0x008080, 0xc0c0c0, 0xc0dcc0, 0xa6caf0,
        0xfffbf0, 0xa0a0a4, 0x808080, 0xff0000, 0x00ff00, 0xffff00, 0x0000ff, 0xff00ff, 0x00ffff, 0xffffff};
    if (i < 10 || i >= 246) return system[i < 10 ? i : i - 236];
    if (i >= 226) return (i - 225) * 255 / 21 * 0x010101;
    i -= 10;
    return ((i % 6) << 16 | (i / 6 % 6) << 8 | i / 36) * 51;
}

uint8_t nearest_rgb(const uint32_t* palette, unsigned count, uint32_t rgb) {
    unsigned best = 1u << 24;
    uint8_t index = 0;
    for (unsigned i = 0; i < count; ++i) {
        const int r = int(palette[i] >> 16 & 255) - int(rgb >> 16 & 255);
        const int g = int(palette[i] >> 8 & 255) - int(rgb >> 8 & 255);
        const int b = int(palette[i] & 255) - int(rgb & 255);
        const unsigned error = r * r + g * g + b * b;
        if (error < best) {
            best = error;
            index = i;
        }
        if (!error) break;
    }
    return index;
}

void win16_text(Win16Face& face, int h, const std::string& text, int x, int y, int l, int t, int r, int b, uint32_t color,
                uint8_t* bits, int width, int height, int pitch, bool top_down, const uint32_t* palette, bool guest) {
    if (!bits) return;
    float ascent, descent, gap;
    face.metrics(h, ascent, descent, gap);
    const int baseline = y + int(ascent + 0.5f);
    float pen = x;
    // Cache repeated colors within a run. The palette can change between calls.
    uint32_t keys[256]{};
    uint8_t indices[256]{};
    for (unsigned char c : text) {
        const auto& g = face.glyph(c, h);
        const int gx = int(pen + 0.5f) + g.bearing_x, gy = baseline - g.bearing_y;
        pen += g.advance;
        for (int yy = 0; yy < g.height; ++yy) {
            const int py = gy + yy;
            if (py < t || py >= b || py < 0 || py >= height) continue;
            auto* row = bits + (top_down ? py : height - 1 - py) * pitch;
            for (int xx = 0; xx < g.width; ++xx) {
                const int px = gx + xx + (face.slant ? (baseline - py) / 5 : 0);
                if (px < l || px >= r || px < 0 || px >= width) continue;
                const unsigned a = g.alpha[yy * g.width + xx];
                if (!a) continue;
                uint32_t bg;
                if (palette)
                    bg = palette[row[px]];
                else
                    memcpy(&bg, row + px * 4, 4), bg = guest ? Vm::little(bg) : bg;
                auto blend = [&](unsigned shift) {
                    return (((color >> shift & 255) * a + (bg >> shift & 255) * (255 - a) + 127) / 255);
                };
                uint32_t p = 0xff000000u | (blend(16) << 16) | (blend(8) << 8) | blend(0);
                if (palette) {
                    const auto key = (p * 2654435761u) >> 24;
                    if (keys[key] != p) {
                        keys[key] = p;
                        indices[key] = nearest_rgb(palette, 256, p);
                    }
                    row[px] = indices[key];
                } else
                    p = guest ? Vm::little(p) : p, memcpy(row + px * 4, &p, 4);
            }
        }
    }
}

uint16_t u16le(const uint8_t* p) { return Vm::load<uint16_t>(p); }
uint32_t u32le(const uint8_t* p) { return Vm::load<uint32_t>(p); }

uint64_t make_desc16(uint32_t base, uint32_t limit, uint16_t attrib) {
    const uint32_t lim = limit & 0xFFFFu;
    return static_cast<uint64_t>(lim) | (static_cast<uint64_t>(limit & 0xf0000u) << 32) |
           (static_cast<uint64_t>(base & 0xFFFFFFu) << 16) | (static_cast<uint64_t>(attrib & 0xFFu) << 40) |
           (static_cast<uint64_t>((attrib >> 8) & 0xFu) << 52) | (static_cast<uint64_t>((base >> 24) & 0xFFu) << 56);
}

// Pascal left-to-right argument reader for 16-bit far calls.
struct W16Args {
    const Win& w;
    uint32_t cur;
    uint16_t u16() { cur -= 2u; return w.rd16(cur); }
    int16_t  s16() { return static_cast<int16_t>(u16()); }
    uint32_t u32() { cur -= 4u; return w.rd32(cur); }
    void far_raw(uint16_t& sel, uint16_t& off) {
        cur -= 4u;
        off = w.rd16(cur);
        sel = w.rd16(cur + 2u);
    }
    uint32_t far_va() {
        uint16_t sel = 0, off = 0;
        far_raw(sel, off);
        return sel ? w.win16_far_to_va(sel, off) : 0u;
    }
};

uint32_t w16_stock_to_w32(uint16_t h) {
    if ((h & 0xFF00u) == 0x8000u) return 0x80000000u | (h & 0xFFu);
    return h;
}

uint16_t w32_stock_to_w16(uint32_t h) {
    if ((h & 0xFFFFFF00u) == 0x80000000u) return static_cast<uint16_t>(0x8000u | (h & 0xFFu));
    return static_cast<uint16_t>(h & 0xFFFFu);
}

// Return Pascal arg byte count (and cdecl flag) for known Win16 module/ordinal pairs.
void win16_ordinal_abi(const std::string& mod, uint16_t ord, uint16_t& arg_bytes, bool& is_cdecl) {
    arg_bytes = 0;
    is_cdecl = false;
    if (mod == "kernel") {
        switch (ord) {
        case 47: arg_bytes = 4; break;
        case 353: arg_bytes = 10; break;
        case 10: case 22: case 199: arg_bytes = 2; break;
        case 55: case 65: arg_bytes = 4; break;
        case 6: case 56: arg_bytes = 6; break;
        case 57: arg_bytes = 10; break;
        case 97: arg_bytes = 12; break;
        case 58: arg_bytes = 18; break;
        case 4: case 137: arg_bytes = 6; break;
        case 23: case 24: case 191: case 192: arg_bytes = 2; break;
        case 15: arg_bytes = 6; break; // GlobalAlloc
        case 16: arg_bytes = 8; break; // GlobalReAlloc
        case 17:
        case 18:
        case 19:
        case 20:
        case 21: arg_bytes = 2; break; // GlobalFree through GlobalHandle
        case 49: arg_bytes = 8; break; // GetModuleFileName
        case 50: arg_bytes = 6; break; // GetProcAddress
        case 349:
        case 350: arg_bytes = 10; break;
        case 74: arg_bytes = 10; break; // OpenFile
        case 81: arg_bytes = 2; break;  // _lclose
        case 82:
        case 84:
        case 86: arg_bytes = 8; break;
        case 83:
        case 85: arg_bytes = 6; break;
        case 90:
        case 115: arg_bytes = 4; break;
        case 107:
        case 136:
        case 169: arg_bytes = 2; break;
        case 348: arg_bytes = 12; break;
        case 89: arg_bytes = 8; break; // lstrcat
        case 95: arg_bytes = 4; break; // LoadLibrary
        case 96: arg_bytes = 2; break; // FreeLibrary
        case 134:
        case 135: arg_bytes = 6; break;  // GetWindowsDirectory, GetSystemDirectory
        case 31: case 150: case 30: arg_bytes = 2;  break; // WaitEvent(hTask)
        case 60:  arg_bytes = 10; break; // FindResource(hInst, lpName, lpType)
        case 61:  arg_bytes = 4;  break; // LoadResource(hInst, hRsrc)
        case 63: arg_bytes = 2; break;   // FreeResource
        case 62:  arg_bytes = 2;  break; // LockResource(hRes)
        case 88:  arg_bytes = 8;  break; // lstrcpy(dst, src)
        case 91:  arg_bytes = 0;  break; // InitTask()
        case 102: arg_bytes = 0;  break; // DOS3Call()
        case 127: arg_bytes = 14; break; // GetPrivateProfileInt(app, key, def, file)
        case 128: arg_bytes = 22; break; // GetPrivateProfileString(app, key, def, buf, sz, file)
        case 129: arg_bytes = 16; break; // WritePrivateProfileString(app, key, str, file)
        default:  arg_bytes = 0;  break;
        }
        if (ord == 5) arg_bytes = 4;   // LocalAlloc
        if (ord == 7) arg_bytes = 2;   // LocalFree
        if (ord == 8) arg_bytes = 2;   // LocalLock
        if (ord == 9) arg_bytes = 2;   // LocalUnlock
        if (ord == 25) arg_bytes = 4;  // GlobalCompact
        if (ord == 48) arg_bytes = 2;  // GetModuleUsage
        if (ord == 51) arg_bytes = 6;  // MakeProcInstance
        if (ord == 52) arg_bytes = 4;  // FreeProcInstance
        if (ord == 166) arg_bytes = 6; // WinExec
        if (ord == 346) arg_bytes = 8; // IsBadHugeReadPtr
    } else if (mod == "user") {
        switch (ord) {
        case 180: arg_bytes = 2; break;
        case 472: arg_bytes = 4; break;
        case 308: arg_bytes = 10; break;
        case 35: case 59: case 67: case 137: case 142: case 207: case 229: case 269: case 277: case 436: arg_bytes = 2; break;
        case 141: case 145: case 268: arg_bytes = 4; break;
        case 7: case 24: case 25: case 82: case 90: case 227: case 250: case 466: arg_bytes = 6; break;
        case 26: case 54: case 190: case 200: case 244: case 271: case 430: arg_bytes = 8; break;
        case 102: case 181: case 404: arg_bytes = 10; break;
        case 89: case 161: arg_bytes = 12; break;
        case 232: arg_bytes = 14; break;
        case 239: arg_bytes = 16; break;
        case 406: arg_bytes = 18; break;
        case 221: arg_bytes = 20; break;
        case 1:   arg_bytes = 12; break; // MessageBox(hwnd, txt, cap, type)
        case 153: arg_bytes = 12; break; // ChangeMenu
        case 168: case 166: arg_bytes = 2; break; // HideCaret
        case 471: arg_bytes = 8; break; // lstrcmpi
        case 5:   arg_bytes = 2;  break; // InitApp(hInst)
        case 6:   arg_bytes = 2;  break; // PostQuitMessage(code)
        case 10:  arg_bytes = 10; break; // SetTimer(hwnd, id, elapse, proc)
        case 12:  arg_bytes = 4;  break; // KillTimer(hwnd, id)
        case 15:  arg_bytes = 0;  break; // GetTickCount()
        case 18:  arg_bytes = 2;  break; // SetCapture(hwnd)
        case 19:  arg_bytes = 0;  break; // ReleaseCapture()
        case 28:  arg_bytes = 6;  break; // ClientToScreen(hwnd, lppt)
        case 31:  arg_bytes = 2;  break; // IsIconic(hwnd)
        case 39:  arg_bytes = 6;  break; // BeginPaint(hwnd, lpps)
        case 40:  arg_bytes = 6;  break; // EndPaint(hwnd, lpps)
        case 41:  arg_bytes = 30; break; // CreateWindow(...)
        case 42:  arg_bytes = 4;  break; // ShowWindow(hwnd, cmd)
        case 45:  arg_bytes = 2;  break; // BringWindowToTop(hwnd)
        case 50:  arg_bytes = 8;  break; // FindWindow(cls, title)
        case 53:  arg_bytes = 2;  break; // DestroyWindow(hwnd)
        case 56:  arg_bytes = 12; break; // MoveWindow(hwnd, x, y, w, h, repaint)
        case 57:  arg_bytes = 4;  break; // RegisterClass(lpwc)
        case 66:  arg_bytes = 2;  break; // GetDC(hwnd)
        case 68:  arg_bytes = 4;  break; // ReleaseDC(hwnd, hdc)
        case 72:  arg_bytes = 12; break; // SetRect(lprc, l, t, r, b)
        case 76:  arg_bytes = 8;  break; // PtInRect(lprc, pt)
        case 87:  arg_bytes = 12; break; // DialogBox(hInst, tmpl, hwndParent, dlgProc)
        case 88:  arg_bytes = 4;  break; // EndDialog(hdlg, res)
        case 91:  arg_bytes = 4;  break; // GetDlgItem
        case 92:  arg_bytes = 8;  break; // SetDlgItemText(hdlg, id, str)
        case 93:  arg_bytes = 10; break; // GetDlgItemText(hdlg, id, buf, max)
        case 94:  arg_bytes = 8;  break; // SetDlgItemInt(hdlg, id, val, signed)
        case 95:  arg_bytes = 10; break; // GetDlgItemInt(hdlg, id, lpTrans, signed)
        case 101: arg_bytes = 12; break; // SendDlgItemMessage
        case 107: arg_bytes = 10; break; // DefWindowProc(hwnd, msg, wp, lp)
        case 108: arg_bytes = 10; break; // GetMessage(lpmsg, hwnd, min, max)
        case 109: arg_bytes = 12; break; // PeekMessage(lpmsg, hwnd, min, max, rem)
        case 110: arg_bytes = 10; break; // PostMessage(hwnd, msg, wp, lp)
        case 111: arg_bytes = 10; break; // SendMessage(hwnd, msg, wp, lp)
        case 113: arg_bytes = 4;  break; // TranslateMessage(lpmsg)
        case 114: arg_bytes = 4;  break; // DispatchMessage(lpmsg)
        case 124: arg_bytes = 2;  break; // UpdateWindow(hwnd)
        case 125: arg_bytes = 8;  break; // InvalidateRect(hwnd, lprc, erase)
        case 133:
        case 135: arg_bytes = 4; break;
        case 134: arg_bytes = 6; break;
        case 136: arg_bytes = 8; break;
        case 150: arg_bytes = 6;  break; // LoadMenu(hInst, lpName)
        case 154: arg_bytes = 6;  break; // CheckMenuItem(hMenu, id, flags)
        case 155: arg_bytes = 6;  break; // EnableMenuItem(hMenu, id, flags)
        case 158: arg_bytes = 4;  break; // SetMenu(hwnd, hMenu)
        case 171: arg_bytes = 12; break; // WinHelp(hwnd, file, cmd, data)
        case 173: arg_bytes = 6;  break; // LoadCursor(hInst, lpName)
        case 174: arg_bytes = 6;  break; // LoadIcon(hInst, lpName)
        case 176: arg_bytes = 10; break; // LoadString(hInst, id, buf, max)
        case 177: arg_bytes = 6;  break; // LoadAccelerators(hInst, lpName)
        case 178: arg_bytes = 8;  break; // TranslateAccelerator(hwnd, haccel, lpmsg)
        case 179: arg_bytes = 2;  break; // GetSystemMetrics(idx)
        case 77: arg_bytes = 8; break;
        case 79: arg_bytes = 12; break;
        case 266: arg_bytes = 2; break;  // SetMessageQueue
        case 286: arg_bytes = 0;  break; // GetDesktopWindow()
        case 287: arg_bytes = 2;  break; // GetLastActivePopup(hwnd)
        case 403: arg_bytes = 6; break;  // UnregisterClass
        case 420: arg_bytes = 0; is_cdecl = true; break; // wsprintf(buf, fmt, ...)
        default:  arg_bytes = 0;  break;
        }
        if (ord == 17) arg_bytes = 4;   // GetCursorPos
        if (ord == 22) arg_bytes = 2;   // SetFocus
        if (ord == 29) arg_bytes = 6;   // ScreenToClient
        if (ord == 32) arg_bytes = 6;   // GetWindowRect
        if (ord == 33) arg_bytes = 6;   // GetClientRect
        if (ord == 34) arg_bytes = 4;   // EnableWindow
        if (ord == 36) arg_bytes = 8;   // GetWindowText
        if (ord == 37) arg_bytes = 6;   // SetWindowText
        if (ord == 46) arg_bytes = 2;   // GetParent
        if (ord == 47) arg_bytes = 2;   // IsWindow
        if (ord == 48) arg_bytes = 4;   // IsChild
        if (ord == 49) arg_bytes = 2;   // IsWindowVisible
        if (ord == 58) arg_bytes = 8;   // GetClassName
        if (ord == 61) arg_bytes = 14;  // ScrollWindow
        if (ord == 62) arg_bytes = 8;   // SetScrollPos
        if (ord == 63) arg_bytes = 4;   // GetScrollPos
        if (ord == 64) arg_bytes = 10;  // SetScrollRange
        if (ord == 65) arg_bytes = 12;  // GetScrollRange
        if (ord == 69) arg_bytes = 2;   // SetCursor
        if (ord == 71) arg_bytes = 2;   // ShowCursor
        if (ord == 74) arg_bytes = 8;   // CopyRect
        if (ord == 78) arg_bytes = 8;   // InflateRect
        if (ord == 80) arg_bytes = 12;  // UnionRect
        if (ord == 81) arg_bytes = 8;   // FillRect
        if (ord == 83) arg_bytes = 8;   // FrameRect
        if (ord == 84) arg_bytes = 8;   // DrawIcon
        if (ord == 85) arg_bytes = 14;  // DrawText
        if (ord == 100) arg_bytes = 12; // DlgDirList
        if (ord == 104) arg_bytes = 2;  // MessageBeep
        if (ord == 106) arg_bytes = 2;  // GetKeyState
        if (ord == 118) arg_bytes = 4;  // RegisterWindowMessage
        if (ord == 122) arg_bytes = 14; // CallWindowProc
        if (ord == 127) arg_bytes = 6;  // ValidateRect
        if (ord == 129) arg_bytes = 4;  // GetClassWord
        if (ord == 152) arg_bytes = 2;  // DestroyMenu
        if (ord == 156) arg_bytes = 4;  // GetSystemMenu
        if (ord == 157) arg_bytes = 2;  // GetMenu
        if (ord == 159) arg_bytes = 4;  // GetSubMenu
        if (ord == 160) arg_bytes = 2;  // DrawMenuBar
        if (ord == 163) arg_bytes = 8;  // CreateCaret
        if (ord == 165) arg_bytes = 4;  // SetCaretPos
        if (ord == 167) arg_bytes = 2;  // ShowCaret
        if (ord == 175) arg_bytes = 6;  // LoadBitmap
        if (ord == 225) arg_bytes = 10; // EnumTaskWindows
        if (ord == 230) arg_bytes = 4;  // GetNextWindow
        if (ord == 249) arg_bytes = 2;  // GetAsyncKeyState
        if (ord == 258) arg_bytes = 10; // MapWindowPoints
        if (ord == 262) arg_bytes = 4;  // GetWindow
        if (ord == 263) arg_bytes = 2;  // GetMenuItemCount
        if (ord == 264) arg_bytes = 4;  // GetMenuItemID
        if (ord == 267) arg_bytes = 6;  // ShowScrollBar
        if (ord == 272) arg_bytes = 2;  // IsZoomed
        if (ord == 282) arg_bytes = 6;  // SelectPalette
        if (ord == 283) arg_bytes = 2;  // RealizePalette
        if (ord == 284) arg_bytes = 2;  // GetFreeSystemResources
        if (ord == 410) arg_bytes = 12; // InsertMenu
        if (ord == 411) arg_bytes = 10; // AppendMenu
        if (ord == 412) arg_bytes = 6;  // RemoveMenu
        if (ord == 413) arg_bytes = 6;  // DeleteMenu
        if (ord == 414) arg_bytes = 12; // ModifyMenu
        if (ord == 416) arg_bytes = 16; // TrackPopupMenu
        if (ord == 431) arg_bytes = 4;  // AnsiUpper
        if (ord == 432) arg_bytes = 4;  // AnsiLower
        if (ord == 457) arg_bytes = 2;  // DestroyIcon
        if (ord == 458) arg_bytes = 2;  // DestroyCursor
    } else if (mod == "gdi") {
        switch (ord) {
        case 75: case 79: case 90: case 95: case 97: arg_bytes = 2; break;
        case 11: case 12: case 13: case 14: case 15: case 154: arg_bytes = 6; break;
        case 91: arg_bytes = 8; break;
        case 74: arg_bytes = 10; break;
        case 38: arg_bytes = 14; break;
        case 30: case 60: case 150: case 374: arg_bytes = 2; break;
        case 3: case 7: case 39: case 44: case 65: case 373: arg_bytes = 4; break;
        case 77: case 101: case 104: case 156: arg_bytes = 6; break;
        case 36: case 37: case 47: case 64: case 82: case 99: case 308: arg_bytes = 8; break;
        case 22: case 24: case 27: case 172: arg_bytes = 10; break;
        case 28: case 29: case 70: arg_bytes = 14; break;
        case 153: arg_bytes = 16; break;
        case 23: case 26: case 440: case 441: arg_bytes = 18; break;
        case 351: arg_bytes = 22; break;
        case 35: arg_bytes = 24; break;
        case 439: arg_bytes = 32; break;
        case 2: arg_bytes = 4; break;
        case 4:   arg_bytes = 4;  break; // SetROP2(hdc, mode)
        case 19:  arg_bytes = 6;  break; // LineTo(hdc, x, y)
        case 20:  arg_bytes = 6;  break; // MoveTo(hdc, x, y)
        case 83: arg_bytes = 6; break; // GetPixel
        case 31:  arg_bytes = 10; break; // SetPixel(hdc, x, y, cr)
        case 34:  arg_bytes = 20; break; // BitBlt(dst, dx, dy, w, h, src, sx, sy, rop)
        case 45:  arg_bytes = 4;  break; // SelectObject(hdc, h)
        case 52:  arg_bytes = 2;  break; // CreateCompatibleDC(hdc)
        case 471: arg_bytes = 12; break;
        case 93: arg_bytes = 6; break;
        case 57: arg_bytes = 4; break;   // CreateFontIndirect
        case 61:  arg_bytes = 8;  break; // CreatePen(style, width, cr)
        case 66:  arg_bytes = 4;  break; // CreateSolidBrush(cr)
        case 68:  arg_bytes = 2;  break; // DeleteDC(hdc)
        case 69:  arg_bytes = 2;  break; // DeleteObject(h)
        case 80:  arg_bytes = 4;  break; // GetDeviceCaps(hdc, idx)
        case 87:  arg_bytes = 2;  break; // GetStockObject(idx)
        case 442: arg_bytes = 20; break; // CreateDIBitmap
        case 443: arg_bytes = 28; break; // SetDIBitsToDevice
        default:  arg_bytes = 0;  break;
        }
        if (ord == 1) arg_bytes = 6;    // SetBkColor
        if (ord == 9) arg_bytes = 6;    // SetTextColor
        if (ord == 33) arg_bytes = 12;  // TextOut
        if (ord == 48) arg_bytes = 12;  // CreateBitmap
        if (ord == 51) arg_bytes = 6;   // CreateCompatibleBitmap
        if (ord == 53) arg_bytes = 16;  // CreateDC
        if (ord == 119) arg_bytes = 4;  // AddFontResource
        if (ord == 136) arg_bytes = 4;  // RemoveFontResource
        if (ord == 330) arg_bytes = 14; // EnumFontFamilies
        if (ord == 345) arg_bytes = 2;  // GetTextAlign
        if (ord == 346) arg_bytes = 4;  // SetTextAlign
        if (ord == 360) arg_bytes = 4;  // CreatePalette
        if (ord == 363) arg_bytes = 10; // GetPaletteEntries
        if (ord == 364) arg_bytes = 10; // SetPaletteEntries
        if (ord == 367) arg_bytes = 10; // AnimatePalette
        if (ord == 370) arg_bytes = 6;  // GetNearestPaletteIndex
        if (ord == 375) arg_bytes = 10; // GetSystemPaletteEntries
        if (ord == 468) arg_bytes = 6;  // GetBitmapDimensionEx
        if (ord == 483) arg_bytes = 10; // MoveToEx
    } else if (mod == "toolhelp") {
        if (ord == 59 || ord == 60) arg_bytes = 4;
        if (ord == 61) arg_bytes = 8;
        if (ord == 62 || ord == 66) arg_bytes = 6;
        if (ord == 67) arg_bytes = 12;
        if (ord == 68 || ord == 72) arg_bytes = 4;
    } else if (mod == "keyboard") {
        if (ord == 4) arg_bytes = 14;
        if (ord == 5 || ord == 6) arg_bytes = 8;
    } else if (mod == "commdlg") {
        if (ord == 1 || ord == 2) arg_bytes = 4; // GetOpenFileName, GetSaveFileName
    } else if (mod == "avifile") {
        switch (ord) {
        case 102: arg_bytes = 14; break; // AVIFileOpen
        case 103: arg_bytes = 22; break; // AVIStreamOpenFromFile
        case 130: case 131: case 141: case 161: arg_bytes = 4; break;
        case 132: case 133: arg_bytes = 8; break;
        case 143: case 164: arg_bytes = 16; break;
        case 162: case 163: arg_bytes = 12; break;
        case 167: arg_bytes = 28; break; // AVIStreamRead
        }
    } else if (mod == "msvideo") {
        switch (ord) {
        case 204: arg_bytes = 2; break; // ICClose
        case 205: arg_bytes = 12; break; // ICSendMessage
        case 207: is_cdecl = true; break; // ICMessage
        case 213: arg_bytes = 18; break; // ICLocate
        }
    } else if (mod == "mmsystem") {
        if (ord == 2) arg_bytes = 6; // sndPlaySound
        if (ord == 605 || ord == 606) arg_bytes = 2;
        if (ord == 701) arg_bytes = 12;  // mciSendCommand
        if (ord == 402) arg_bytes = 8;   // waveOutGetDevCaps
        if (ord == 403) arg_bytes = 8;   // waveOutGetErrorText
        if (ord == 404) arg_bytes = 22;  // waveOutOpen
        if (ord == 405) arg_bytes = 2;   // waveOutClose
        if (ord == 406) arg_bytes = 8;   // waveOutPrepareHeader
        if (ord == 407) arg_bytes = 8;   // waveOutUnprepareHeader
        if (ord == 408) arg_bytes = 8;   // waveOutWrite
        if (ord == 418) arg_bytes = 6; // waveOutSetPlaybackRate
        if (ord == 411) arg_bytes = 2;   // waveOutReset
        if (ord == 412) arg_bytes = 8;   // waveOutGetPosition
        if (ord == 602) arg_bytes = 14;  // timeSetEvent
        if (ord == 603) arg_bytes = 2;   // timeKillEvent
        if (ord == 703) arg_bytes = 4;   // mciGetDeviceID
        if (ord == 707) arg_bytes = 6;   // mciSetDriverData
        if (ord == 708) arg_bytes = 2;   // mciGetDriverData
        if (ord == 1210) arg_bytes = 12; // mmioOpen
        if (ord == 1211) arg_bytes = 4;  // mmioClose
        if (ord == 1212) arg_bytes = 10; // mmioRead
        if (ord == 1214) arg_bytes = 8;  // mmioSeek
        if (ord == 1215) arg_bytes = 8;  // mmioGetInfo
        if (ord == 1219) arg_bytes = 8;  // mmioAdvance
        if (ord == 1223) arg_bytes = 12; // mmioDescend
        if (ord == 1224) arg_bytes = 8;  // mmioAscend
    } else if (mod == "sound") {
        switch (ord) {
        case 1: case 2: case 9: case 10: arg_bytes = 0; break;
        case 4: arg_bytes = 8; break;  // SetVoiceNote
        case 5: arg_bytes = 10; break; // SetVoiceAccent
        default: arg_bytes = 0; break;
        }
    } else if (mod == "shell") {
        if (ord == 22) arg_bytes = 12; // ShellAbout(hwnd, app, other, icon)
    }
}

} // namespace

// MCI destination rectangles are relative to the movie's client window.
// Clip before scaling so partially obscured/off-screen frames never index outside the desktop.
void Win::present_movie(uint16_t hwnd, const uint32_t* pixels, unsigned w, unsigned h,
                        int x, int y, int dw, int dh) {
    if (!pixels || !w || !h || !_pic.width || !_pic.height || _pic.pixels.size() != size_t(_pic.width) * _pic.height) return;
    int32_t ox = 0, oy = 0;
    int cw = _pic.width, ch = _pic.height;
    if (hwnd) {
        auto* obj = get_handle(hwnd, HandleKind::kWindow);
        if (!obj || !obj->wnd) return;
        wnd_screen_origin(hwnd, ox, oy);
        cw = obj->wnd->w;
        ch = obj->wnd->h;
    }
    if (!dw) dw = w;
    if (!dh) dh = h;
    if (dw <= 0 || dh <= 0) return;
    if (!hwnd && !x && !y) {
        x = (cw - dw) / 2;
        y = (ch - dh) / 2;
    }
    const int64_t left = int64_t(ox) + x, top = int64_t(oy) + y;
    const int64_t x0 = std::max<int64_t>(std::max(0, ox), left);
    const int64_t y0 = std::max<int64_t>(std::max(0, oy), top);
    const int64_t x1 = std::min<int64_t>(_pic.width, std::min(int64_t(ox) + cw, left + dw));
    const int64_t y1 = std::min<int64_t>(_pic.height, std::min(int64_t(oy) + ch, top + dh));
    if (x1 <= x0 || y1 <= y0) return;
    for (int64_t row = y0; row < y1; ++row) {
        const auto* src = pixels + (row - top) * h / dh * w;
        auto* dst = _pic.pixels.data() + row * _pic.width;
        for (int64_t col = x0; col < x1; ++col)
            dst[col] = src[(col - left) * w / dw];
    }
    present_pic_band(y0, y1);
}

bool Win::is_ne16(const char* path) {
    if (!path || !*path) return false;
    const int fd = ::open(path, O_RDONLY);
    if (fd < 0) return false;
    uint8_t dos[64]{};
    const ssize_t n = ::read(fd, dos, sizeof(dos));
    if (n < 64 || dos[0] != 'M' || dos[1] != 'Z') {
        ::close(fd);
        return false;
    }
    const uint32_t ne_off = u32le(dos + 0x3Cu);
    if (ne_off < 64 || ne_off > (1u << 24)) {
        ::close(fd);
        return false;
    }
    uint8_t sig[0x37]{};
    if (::lseek(fd, static_cast<off_t>(ne_off), SEEK_SET) != static_cast<off_t>(ne_off) ||
        ::read(fd, sig, sizeof(sig)) != static_cast<ssize_t>(sizeof(sig))) {
        ::close(fd);
        return false;
    }
    ::close(fd);
    // Phar Lap 286|DOS-Extender uses an NE header with target OS 0x81 or 0x82.
    // Run its MZ stub under DOS instead of loading it as Win16.
    return sig[0] == 'N' && sig[1] == 'E' && sig[0x36] != 0x81u && sig[0x36] != 0x82u;
}

uint16_t Win::win16_alloc_seg(uint32_t base, uint32_t limit, bool code) {
    // Win16 uses the full GDT page. Keep the user32 LDT limit.
    uint16_t slot = _win16_next_slot;
    for (size_t i = 0; i < _win16_segs.size(); ++i) {
        if (!_win16_segs[i].sel) {
            slot = static_cast<uint16_t>(8u + i);
            break;
        }
    }
    if (slot >= (_hw_user32 ? 127u : 8192u)) return 0;
    const uint16_t dpl = _hw_user32 ? 0x60u : 0u;
    const uint16_t attrib = static_cast<uint16_t>((code ? hw::kSegCode16 : hw::kSegData16) | dpl);
    const uint16_t sel = _hw_vmx_svm ? static_cast<uint16_t>(slot << 3)
                                     : static_cast<uint16_t>((slot << 3) | 7u);
    const uint32_t lim = std::min(limit, 0xfffffu);
    const uint64_t desc = make_desc16(base, lim, attrib);
    if (_hw_vmx_svm) {
        Vm::store(_base + _win16_gdt_va + slot * 8u, desc);
    } else if (_hw_user32) {
        if (!_vm.set_ldt(slot, 1u, &desc)) return 0;
    }
    if (slot == _win16_next_slot) {
        ++_win16_next_slot;
        _win16_segs.push_back({sel, base, lim, attrib});
    } else {
        _win16_segs[slot - 8u] = {sel, base, lim, attrib};
    }
    return sel;
}

bool Win::win16_lookup_seg(uint16_t sel, abi::x86::VmSeg& out) const {
    const uint16_t masked = sel & 0xFFF8u;
    for (const Win16Seg& s : _win16_segs) {
        if (s.sel && (s.sel & 0xFFF8u) == masked) {
            out = abi::x86::VmSeg{sel, s.attrib, s.limit, s.base};
            return true;
        }
    }
    return false;
}

uint32_t Win::win16_far_to_va(uint16_t sel, uint16_t off) const {
    const uint16_t masked = sel & 0xFFF8u;
    for (const Win16Seg& s : _win16_segs) {
        if (s.sel && (s.sel & 0xFFF8u) == masked) return off <= s.limit ? (s.base + off) : 0u;
    }
    return 0;
}

uint16_t Win::win16_emit_thunk(const std::string& mod, uint16_t ord, uint16_t arg_bytes, bool is_cdecl) {
    const std::string key = mod + "#" + std::to_string(ord);
    if (auto it = _win16_thunk_off.find(key); it != _win16_thunk_off.end()) return it->second;
    const uint32_t w16_id = static_cast<uint32_t>(_win16_thunks.size());
    const uint32_t off32 = (w16_id + 1u) * 16u;
    if (off32 + 16u > 0xff00u) return 0; // final page holds __fpMath guest helpers
    const uint16_t off = static_cast<uint16_t>(off32);
    _win16_thunks.push_back({mod, ord, arg_bytes, is_cdecl});
    _win16_thunk_off[key] = off;

    uint8_t* p = _base + _win16_thunk_va + off;
    memset(p, 0x90, 16u);
    const uint32_t api_id = kApiWin16Base + w16_id;
    // 66 B8 <api_id:u32>   mov eax, api_id (32-bit operand override in 16-bit CS)
    p[0] = 0x66u;
    p[1] = 0xB8u;
    Vm::store(p + 2, api_id);
    uint8_t pos = 6u;
    pos = static_cast<uint8_t>(pos + emit_trap_bytes(p + pos));
    if (!is_cdecl && arg_bytes > 0) {
        p[pos++] = 0xCAu; // retf imm16
        Vm::store(p + pos, arg_bytes);
    } else {
        p[pos++] = 0xCBu; // retf
    }
    if (mod == "win87em" && ord == 1) {
        memmove(p + 1, p, pos);
        p[0] = 0x50; // push ax before the trap overwrites it
        auto put = [&](unsigned offset, std::initializer_list<uint8_t> bytes) {
            memcpy(_base + _win16_thunk_va + offset, bytes.begin(), bytes.size());
        };
        put(0xff00, {0xdb,0xe3,0x31,0xc0,0xcb}); // fninit; xor ax,ax; retf
        put(0xff10, {0x55,0x89,0xe5,0x50,0xd9,0x6e,0xfe,0x58,0x5d,0xcb}); // fldcw [bp-2]
        put(0xff20, {0x55,0x89,0xe5,0x50,0xd9,0x7e,0xfe,0x58,0x5d,0xcb}); // fnstcw [bp-2]
        for (unsigned off : {0xff30u, 0xff60u}) {
            put(off, {
                0x55,0x89,0xe5,0x50,0x50,0x50, // push bp; mov bp,sp; reserve six bytes
                0xd9,0x7e,0xfe,                 // fnstcw [bp-2]
                0x25,0x00,0x0c,0x89,0x46,0xfc, // [bp-4] = ax & 0x0c00
                0x8b,0x46,0xfe,0x25,0xff,0xf3, // replace rounding mode
                0x09,0x46,0xfc,0xd9,0x6e,0xfc  // fldcw [bp-4]
            });
        }
        put(0xff30+24, {0xd9,0xfc,0xd9,0x6e,0xfe,0xc9,0xcb}); // frndint; restore cw; leave; retf
        put(0xff60+24, {0xdb,0x5e,0xfa,0x58,0x5a,0xd9,0x6e,0xfe,0xc9,0xcb}); // fistp dword [bp-6]; pop ax,dx
        put(0xff90, {0xdf,0xe0,0x25,0x3f,0,0xcb}); // fnstsw ax; and ax,63
        put(0xffa0, {0xdb,0xe2,0x31,0xc0,0xcb}); // fnclex; xor ax,ax
        put(0xffb0, {0xdf,0xe0,0xc1,0xe8,11,0xf7,0xd8,0x83,0xe0,7,0xcb}); // (-TOP) & 7
    }
    return off;
}

void Win::win16_invoke_wndproc(abi::x86::VmRegs& regs, uint32_t farproc, uint16_t hwnd, uint16_t msg, uint16_t wp, uint32_t lp,
                               bool preserve_ret, const MmTimer* timer, std::shared_ptr<Win16FontEnum> fonts, bool enum_window) {
    if (_win16_cb_frames.size() >= 64u) return;
    const uint16_t proc_off = static_cast<uint16_t>(farproc & 0xFFFFu);
    const uint16_t proc_sel = static_cast<uint16_t>((farproc >> 16) & 0xFFFFu);
    abi::x86::VmSeg cs_seg{};
    if (!proc_sel || !win16_lookup_seg(proc_sel, cs_seg)) return;
    uint16_t sp = static_cast<uint16_t>(regs.rsp & 0xFFFFu);
    // ENUMLOGFONT16 (146 bytes) and NEWTEXTMETRIC16 (41 bytes plus padding)
    // live above the callback arguments until the guest returns.
    const unsigned needed = fonts ? 192 + 18 : timer ? 20 : enum_window ? 10 : 14;
    if (sp < needed || !gptr(uint32_t(regs.ss.base) + sp - needed, needed) || sp - 1u > regs.ss.limit) return;

    Win16CbFrame f;
    f.saved_cs = regs.cs;
    f.saved_ss = regs.ss;
    f.saved_ds = regs.ds;
    f.saved_es = regs.es;
    f.saved_rip = static_cast<uint32_t>(regs.rip);
    f.saved_rsp = static_cast<uint32_t>(regs.rsp);
    f.saved_rax = static_cast<uint32_t>(regs.rax);
    f.saved_rdx = static_cast<uint32_t>(regs.rdx);
    f.preserve_ret = preserve_ret;
    f.mm_timer = timer != nullptr;
    f.fonts = fonts;
    _win16_cb_frames.push_back(f);

    const uint32_t ss_base = static_cast<uint32_t>(regs.ss.base);
    auto push16 = [&](uint16_t v) {
        sp = static_cast<uint16_t>(sp - 2u);
        wr16(ss_base + sp, v);
    };
    // Pascal callbacks push arguments left to right, high word first.
    auto push32 = [&](uint32_t v) {
        push16(v >> 16);
        push16(v);
    };
    if (fonts) {
        sp -= 192;
        const auto& item = fonts->names[fonts->next++];
        const auto& name = item.family;
        const unsigned h = item.height ? item.height : 16;
        const unsigned weight = item.style & 1 ? 700 : 400;
        static const char* const styles[] = {"Regular", "Bold", "Italic", "Bold Italic"};
        const uint32_t lf = ss_base + sp, tm = lf + 146;
        memset(_base + lf, 0, 192);
        wr16(lf, h);
        wr16(lf + 8, weight);
        _base[lf + 10] = item.style >> 1;
        _base[lf + 17] = 0x22;
        write_cstr(lf + 18, 32, name);
        write_cstr(lf + 50, 64, name);
        write_cstr(lf + 114, 32, styles[item.style]);
        wr16(tm, h);
        wr16(tm + 2, h - h / 4);
        wr16(tm + 4, h / 4);
        wr16(tm + 10, h / 2);
        wr16(tm + 12, h);
        wr16(tm + 14, weight);
        _base[tm + 16] = item.style >> 1;
        _base[tm + 19] = 32;
        _base[tm + 20] = 255;
        _base[tm + 21] = '?';
        _base[tm + 22] = 32;
        _base[tm + 23] = item.height ? 1 : 5;
        wr16(tm + 27, 96);
        wr16(tm + 29, 96);
        wr32(tm + 31, item.style ? ((item.style & 1) << 5) | (item.style >> 1) : 0x40);
        wr16(tm + 35, 16);
        wr16(tm + 37, 16);
        wr16(tm + 39, 8);
        const uint32_t far_lf = uint32_t(regs.ss.selector) << 16 | sp;
        push32(far_lf);
        push32(far_lf + 146);
        push16(item.height ? 1 : 4); // RASTER_FONTTYPE / TRUETYPE_FONTTYPE
        push32(fonts->param);
    } else if (timer) {
        push16(timer->id);
        push16(0);
        push32(timer->user_data);
        push32(0);
        push32(0);
    } else {
        push16(hwnd);
        if (!enum_window) { push16(msg); push16(wp); }
        push32(lp);
    }
    push16(_win16_thunk_sel);
    push16(0x0000u); // callback-return stub at offset 0

    regs.rsp = (regs.rsp & ~0xFFFFull) | sp;
    regs.cs = cs_seg;
    regs.rip = proc_off;
    regs.rflags &= ~hw::kEflagsDf;
    abi::x86::VmSeg ds_seg{};
    if (win16_lookup_seg(_win16_dgroup_sel, ds_seg)) regs.ds = ds_seg;
    regs.rax = (regs.rax & ~0xFFFFull) | _win16_dgroup_sel;
}

void Win::win16_enum_window(abi::x86::VmRegs& regs, uint32_t proc, uint32_t param, std::vector<uint16_t> list) {
    while (!list.empty() && !get_handle(list.back(), HandleKind::kWindow)) list.pop_back();
    if (list.empty()) return;
    const auto hwnd = list.back();
    list.pop_back();
    const size_t depth = _win16_cb_frames.size();
    win16_invoke_wndproc(regs, proc, hwnd, 0, 0, param, false, nullptr, {}, true);
    if (_win16_cb_frames.size() == depth) return;
    auto& frame = _win16_cb_frames.back();
    frame.enum_proc = proc;
    frame.enum_param = param;
    frame.enum_windows = std::move(list);
}

void Win::win16_update_cursor() {
    if (!_window || !_win16_cursor_set) return;
    const auto id = _window->desktop_id();
    if (!id || id == _win16_cursor_window) return;
    _win16_cursor_window = id;
    const auto* o = get_handle(_win16_cursor, HandleKind::kCursor);
    if (_win16_cursor_count < 0 || !o) {
        _window->set_cursor(_win16_cursor_count < 0 || (!_win16_cursor && _win16_cursor_explicit) ? 1 : 0, nullptr, 0, 0);
        return;
    }
    uint32_t rows[64]{};
    int hx = 15, hy = 15;
    auto pixel = [&](int x, int y, bool light) {
        rows[2*y] |= 1u << x;
        if (light) rows[2*y+1] |= 1u << x;
    };
    if (o->aux0) {
        const auto p = o->aux0 + 4;
        unsigned w = rd32(p+4), h = rd32(p+8)/2, depth = rd16(p+14);
        if (!w || !h || w > 256 || h > 256 || (depth != 1 && depth != 4 && depth != 8 && depth != 24 && depth != 32)) return;
        const unsigned colors = depth <= 8 ? 1u << depth : 0;
        const unsigned pitch = (w*depth+31)/32*4, mask_pitch = (w+31)/32*4;
        if (44 + colors*4 + h*(pitch + mask_pitch) > o->aux1) return;
        hx = std::min(31u, rd16(p-4)*32u/w);
        hy = std::min(31u, rd16(p-2)*32u/h);
        for (unsigned y = 0; y < 32; ++y) {
            const unsigned sy = h-1-y*h/32, row = p+40+colors*4+sy*pitch;
            const unsigned mask = p+40+colors*4+h*pitch+sy*mask_pitch;
            for (unsigned x = 0; x < 32; ++x) {
                const unsigned sx = x*w/32, bit = sx*depth;
                const auto pos = row+bit/8;
                const auto color = colors ? rd32(p+40+4*((rd8(pos) >> (8-depth-bit%8)) & (colors-1)))
                                          : rd16(pos) | (uint32_t(rd8(pos+2)) << 16);
                if (rd8(mask+sx/8) & (128 >> (sx%8))) {
                    if (color & 0xffffff) pixel(x, y, (x+y)&1);
                } else pixel(x, y, (color & 0x808080) != 0);
            }
        }
    } else {
        const auto stock = o->aux2;
        if (stock == 32512) { _window->set_cursor(0, nullptr, 0, 0); return; }
        for (int y = 0; y < 32; ++y) for (int x = 0; x < 32; ++x) {
            const int u = x-15, v = y-15, dx = u < 0 ? -u : u, dy = v < 0 ? -v : v;
            bool draw;
            switch (stock) {
            case 32513: draw = dy <= 11 && (dx <= 1 || (dy == 11 && dx <= 5)); break; // I-beam
            case 32514: case 32650: draw = dy <= 11 && (dx <= dy || (dy == 11 && dx <= 12)); break;
            case 32516: draw = (v >= -12 && v <= 12 && dx <= 1) || (v < 0 && dx <= v+12); break;
            case 32642: draw = dx < 12 && (u == v || (dx == 11 && dy >= 5 && u*v > 0)); break;
            case 32643: draw = dx < 12 && (u == -v || (dx == 11 && dy >= 5 && u*v < 0)); break;
            case 32644: draw = dx <= 12 && (dy <= 1 || dy <= dx-7); break;
            case 32645: draw = dy <= 12 && (dx <= 1 || dx <= dy-7); break;
            case 32648: draw = (dx*dx+dy*dy >= 100 && dx*dx+dy*dy <= 144) || (u == v && dx <= 8); break;
            default: draw = (dx <= 1 && dy <= 12) || (dy <= 1 && dx <= 12); break;
            }
            if (draw) pixel(x, y, stock == 32514 ? dx+2 < dy : !dx || !dy);
        }
    }
    _window->set_cursor(2, rows, hx, hy);
}

void Win::win16_toggle_caret() {
    _win16_next_blink = tick_ms() + _win16_blink;
    auto& c = _win16_caret;
    auto* obj = get_handle(c.hwnd, HandleKind::kWindow);
    if (!obj || !obj->wnd || !obj->wnd->visible) return;
    int x, y;
    wnd_screen_origin(c.hwnd, x, y);
    int l = std::max({0, x, x + c.x}), t = std::max({0, y, y + c.y});
    int r = std::min({int(_pic.width), x + obj->wnd->w, x + c.x + c.width});
    int b = std::min({int(_pic.height), y + obj->wnd->h, y + c.y + c.height});
    auto* bmp = c.bitmap > 1 ? get_handle(c.bitmap, HandleKind::kBitmap) : nullptr;
    const auto* d = bmp ? bmp->dib.get() : nullptr;
    for (int row = t; row < b; ++row) {
        for (int col = l; col < r; ++col) {
            uint32_t mask = 0xffffff;
            if (d) {
                const unsigned sy = row - y - c.y, sx = col - x - c.x;
                if (sy >= d->height || sx >= d->width) continue;
                auto p = d->bits_va + (d->top_down ? sy : d->height-1-sy)*d->pitch;
                mask = d->bpp == 32 ? rd32(p + sx*4) & 0xffffff : rd8(p+sx) ? 0xffffff : 0;
            }
            if (c.bitmap != 1 || ((row + col) & 1)) _pic.pixels[row * _pic.width + col] ^= mask;
        }
    }
    c.drawn = !c.drawn;
    if (_window && b > t) present_desktop(t, b);
}

bool Win::win16_callback_return(Machine& machine, abi::x86::VmRegs& regs) {
    if (_win16_cb_frames.empty()) {
        machine.stop(Machine::Stop::kPowerOff);
        return false;
    }
    Win16CbFrame f = std::move(_win16_cb_frames.back());
    _win16_cb_frames.pop_back();
    if (f.mm_timer) _in_mm_timer = false;
    if (f.destroy_hwnd) win16_release_window(f.destroy_hwnd);
    const uint16_t ret_ax = static_cast<uint16_t>(regs.rcx & 0xFFFFu);
    const uint16_t ret_dx = static_cast<uint16_t>(regs.rdx & 0xFFFFu);
    regs.cs = f.saved_cs;
    regs.ss = f.saved_ss;
    regs.ds = f.saved_ds;
    regs.es = f.saved_es;
    regs.rip = f.saved_rip;
    regs.rsp = f.saved_rsp;
    if (f.preserve_ret) {
        regs.rax = f.saved_rax;
        regs.rdx = f.saved_rdx;
    } else {
        regs.rax = (regs.rax & ~0xFFFFull) | ret_ax;
        regs.rdx = (regs.rdx & ~0xFFFFull) | ret_dx;
    }
    if (f.menu) {
        const auto depth = _win16_cb_frames.size();
        const auto result = win16_continue_menu(machine, regs, std::move(f.menu));
        if (_win16_cb_frames.size() == depth) {
            regs.rax = (regs.rax & ~0xffffull) | result;
            regs.rdx &= ~0xffffull;
        }
    }
    if (f.file_dialog) {
        const size_t depth = _win16_cb_frames.size();
        const bool accepted = win16_file_dialog(machine, regs, std::move(f.file_dialog), ret_ax);
        if (depth == _win16_cb_frames.size()) {
            regs.rax = (regs.rax & ~0xffffull) | unsigned(accepted);
            regs.rdx &= ~0xffffull;
        }
        return !machine.stopped();
    }
    if (ret_ax && !f.enum_windows.empty())
        win16_enum_window(regs, f.enum_proc, f.enum_param, std::move(f.enum_windows));
    if (ret_ax && f.fonts && f.fonts->next < f.fonts->names.size())
        win16_invoke_wndproc(regs, f.fonts->proc, 0, 0, 0, 0, false, nullptr, f.fonts);
    return true;
}

void Win::win16_resources(const std::vector<uint8_t>& img, uint32_t ne, uint16_t module) {
    const uint32_t res_off = ne + u16le(img.data() + ne + 0x24u);
    // Parse NE resource table into guest memory (16-bit selectors allocated lazily on LockResource)
    if (res_off + 2u <= img.size() && res_off < ne + u16le(img.data() + ne + 0x26u)) {
        const uint16_t rshift = u16le(img.data() + res_off);
        uint32_t p = res_off + 2u;
        while (rshift < 16u && p + 2u <= img.size()) {
            const uint16_t rt = u16le(img.data() + p);
            if (rt == 0) break;
            if (p + 8u > img.size()) break;
            const uint16_t cnt = u16le(img.data() + p + 2u);
            p += 8u;
            for (uint16_t i = 0; i < cnt && p + 12u <= img.size(); ++i, p += 12u) {
                const uint64_t roff = static_cast<uint64_t>(u16le(img.data() + p + 0u)) << rshift;
                const uint64_t rlen = static_cast<uint64_t>(u16le(img.data() + p + 2u)) << rshift;
                const uint16_t rid = u16le(img.data() + p + 6u);
                if (rlen == 0 || rlen > (16u << 20) || roff > img.size() || rlen > img.size() - roff) continue;
                const uint32_t alloc_sz = (static_cast<uint32_t>(rlen) + 4095u) & ~4095u;
                const uint32_t rva = vm_alloc(0, alloc_sz, 4096u);
                if (!rva) continue;
                memcpy(_base + rva, img.data() + roff, static_cast<size_t>(rlen));
                Win16Rsrc res;
                res.module = module;
                if (!(rt & 0x8000u) && res_off + rt < img.size()) {
                    const uint8_t len = img[res_off + rt];
                    if (res_off + rt + 1u + len <= img.size())
                        res.type_str = to_lower(std::string(reinterpret_cast<const char*>(img.data() + res_off + rt + 1u), len));
                }
                res.type_id = (rt & 0x8000u) ? static_cast<uint16_t>(rt & 0x7FFFu) : 0u;
                if (rid & 0x8000u) {
                    res.name_id = static_cast<uint16_t>(rid & 0x7FFFu);
                } else if (res_off + rid < img.size()) {
                    const uint8_t ln = img[res_off + rid];
                    if (res_off + rid + 1u + ln <= img.size())
                        res.name_str = to_lower(std::string(reinterpret_cast<const char*>(img.data() + res_off + rid + 1u), ln));
                }
                if (_trace)
                    fprintf(stderr, "res %x type %x %s name %x %s size %u\n", module, res.type_id, res.type_str.c_str(),
                            res.name_id, res.name_str.c_str(), unsigned(rlen));
                res.va = rva;
                res.size = static_cast<uint32_t>(rlen);
                res.sel = 0; // allocated lazily on LockResource
                // Resource handles are one-based indices. Never shift a live module's entries.
                auto hole = std::find_if(_win16_rsrcs.begin(), _win16_rsrcs.end(), [](const auto& r) { return !r.va; });
                if (hole != _win16_rsrcs.end()) *hole = std::move(res);
                else _win16_rsrcs.push_back(std::move(res));
            }
        }
    }
    // Old NE linkers encode named types and names in RT_NAMETABLE records.
    for (const auto& table : _win16_rsrcs) {
        if (table.module != module || table.type_id != 15u) continue;
        for (uint32_t pos = 0; pos + 8u <= table.size;) {
            const uint32_t at = table.va + pos;
            const uint16_t length = rd16(at);
            if (length < 8u || length > table.size - pos) break;
            const auto type = read_cstr(at + 6u, length - 6u);
            if (type.size() + 7u >= length) break;
            const auto name = read_cstr(at + 7u + type.size(), length - 7u - type.size());
            for (auto& r : _win16_rsrcs) {
                if (r.module != module || r.type_id != (rd16(at + 2u) & 0x7fffu) || r.name_id != (rd16(at + 4u) & 0x7fffu))
                    continue;
                if (!type.empty()) r.type_str = to_lower(type);
                if (!name.empty()) r.name_str = to_lower(name);
            }
            pos += length;
        }
    }
}

bool Win::win16_load_segments(const std::vector<uint8_t>& img, uint32_t ne, std::vector<uint16_t>& seg_sels,
                              std::vector<uint32_t>& seg_vas, std::vector<uint32_t>& seg_data_end) {
    const uint16_t auto_ds = u16le(img.data() + ne + 0x0eu);
    const uint16_t init_ss = u16le(img.data() + ne + 0x1au);
    const uint16_t seg_cnt = u16le(img.data() + ne + 0x1cu);
    const uint16_t mod_cnt = u16le(img.data() + ne + 0x1Eu);
    const uint32_t seg_off = ne + u16le(img.data() + ne + 0x22u);
    const uint32_t mod_off = ne + u16le(img.data() + ne + 0x28u);
    const uint32_t imp_off = ne + u16le(img.data() + ne + 0x2Au);
    const uint16_t shift   = u16le(img.data() + ne + 0x32u);

    if (shift >= 16u || seg_cnt == 0 || seg_off > img.size() || static_cast<uint64_t>(seg_cnt) * 8u > img.size() - seg_off) return false;
    // Parse imported module names
    std::vector<std::string> mod_names;
    mod_names.reserve(mod_cnt);
    for (uint16_t i = 0; i < mod_cnt; ++i) {
        if (mod_off + i * 2u + 2u > img.size()) { mod_names.emplace_back(); continue; }
        const uint16_t no = u16le(img.data() + mod_off + i * 2u);
        if (imp_off + no >= img.size()) { mod_names.emplace_back(); continue; }
        const uint8_t ln = img[imp_off + no];
        if (imp_off + no + 1u + ln > img.size()) { mod_names.emplace_back(); continue; }
        mod_names.push_back(to_lower(std::string(reinterpret_cast<const char*>(img.data() + imp_off + no + 1u), ln)));
    }

    // Allocate & load every NE segment (1-based)
    seg_sels.assign(seg_cnt + 1u, 0);
    seg_vas.assign(seg_cnt + 1u, 0);
    std::vector<uint32_t> seg_alloc_szs(seg_cnt + 1u, 0);
    seg_data_end.assign(seg_cnt + 1u, 0);
    for (uint16_t s = 1; s <= seg_cnt; ++s) {
        const uint8_t* se = img.data() + seg_off + (s - 1u) * 8u;
        const uint16_t sec = u16le(se + 0u);
        const uint32_t fsz = (sec != 0) ? (u16le(se + 2u) ? u16le(se + 2u) : 0x10000u) : 0u;
        const uint16_t sfl = u16le(se + 4u);
        uint32_t msz = u16le(se + 6u);
        if (msz == 0 && (sec != 0 || fsz != 0)) msz = 0x10000u;
        if (msz < fsz) msz = fsz;
        const bool is_data = (sfl & 1u) != 0u;
        uint32_t alloc_sz = (is_data || s == auto_ds || s == init_ss) ? 65536u : ((msz + 4095u) & ~4095u);
        if (alloc_sz < 4096u) alloc_sz = 4096u;
        if (alloc_sz > 65536u) alloc_sz = 65536u;
        const uint32_t va = vm_alloc(0, alloc_sz, 4096u);
        if (!va) return false;
        memset(_base + va, 0, alloc_sz);
        const uint64_t foff = static_cast<uint64_t>(sec) << shift;
        if (sec != 0 && fsz > 0 && foff <= img.size() && fsz <= img.size() - foff) {
            memcpy(_base + va, img.data() + foff, fsz);
        }
        const uint16_t sel = win16_alloc_seg(va, alloc_sz - 1u, !is_data);
        if (!sel) return false;
        _win16_segs[(sel >> 3) - 8].number = s;
        seg_sels[s] = sel;
        seg_vas[s] = va;
        seg_alloc_szs[s] = alloc_sz;
        seg_data_end[s] = msz;
    }

    // Apply NE per-segment relocations
    for (uint16_t s = 1; s <= seg_cnt; ++s) {
        const uint8_t* se = img.data() + seg_off + (s - 1u) * 8u;
        const uint16_t sec = u16le(se + 0u);
        const uint32_t fsz = (sec != 0) ? (u16le(se + 2u) ? u16le(se + 2u) : 0x10000u) : 0u;
        const uint16_t sfl = u16le(se + 4u);
        if (!(sfl & 0x0100u) || sec == 0) continue;
        const uint64_t ro = (static_cast<uint64_t>(sec) << shift) + fsz;
        if (ro > img.size() || img.size() - ro < 2u) continue;
        const uint16_t rc = u16le(img.data() + ro);
        for (uint16_t r = 0; r < rc; ++r) {
            const uint64_t re = ro + 2u + static_cast<uint64_t>(r) * 8u;
            if (re > img.size() || img.size() - re < 8u) break;
            const uint8_t addr_t = img[re + 0u];
            const uint8_t rel_t  = img[re + 1u];
            const uint16_t off   = u16le(img.data() + re + 2u);
            const uint16_t a     = u16le(img.data() + re + 4u);
            const uint16_t b     = u16le(img.data() + re + 6u);
            const bool additive  = (rel_t & 4u) != 0u;
            const uint8_t rkind  = rel_t & 3u;

            uint16_t tgt_sel = 0, tgt_off = 0;
            if (rkind == 0u) { // INTERNALREF
                if (a >= 1u && a <= seg_cnt) { tgt_sel = seg_sels[a]; tgt_off = b; }
            } else if (rkind == 1u) { // IMPORTORDINAL
                const std::string mname = (a >= 1u && a <= mod_names.size()) ? mod_names[a - 1u] : "";
                if (mname == "kernel" && (b == 113u || b == 114u)) {
                    tgt_off = b == 113u ? 3u : 8u;           // __AHSHIFT, __AHINCR
                } else if (mname == "kernel" && b == 178u) { // __WINFLAGS constant
                    tgt_sel = 0;
                    tgt_off = 0x0415u; // WF_PMODE | WF_CPU386 | WF_ENHANCED | WF_80x87
                } else {
                    uint16_t ab = 0; bool cd = false;
                    win16_ordinal_abi(mname, b, ab, cd);
                    tgt_sel = _win16_thunk_sel;
                    tgt_off = win16_emit_thunk(mname, b, ab, cd);
                }
            } else if (rkind == 2u) { // IMPORTNAME
                const std::string mname = (a >= 1u && a <= mod_names.size()) ? mod_names[a - 1u] : "";
                tgt_sel = _win16_thunk_sel;
                tgt_off = win16_emit_thunk(mname, b, 0u, false);
            }

            const uint32_t patch_sz = (addr_t == 3u) ? 4u : 2u;
            uint16_t cur = off;
            for (uint32_t guard = 0; guard < 4096u && cur != 0xFFFFu; ++guard) {
                if (static_cast<uint32_t>(cur) + patch_sz > seg_alloc_szs[s]) break;
                const uint32_t patch_va = seg_vas[s] + cur;
                const uint16_t nxt = additive ? 0xFFFFu : rd16(patch_va);
                if (addr_t == 2u) { // SELECTOR
                    wr16(patch_va, additive ? static_cast<uint16_t>(rd16(patch_va) + tgt_sel) : tgt_sel);
                } else if (addr_t == 3u) { // POINTER32 (16:16)
                    wr16(patch_va, additive ? static_cast<uint16_t>(rd16(patch_va) + tgt_off) : tgt_off);
                    wr16(patch_va + 2u, tgt_sel);
                } else if (addr_t == 5u) { // OFFSET16
                    wr16(patch_va, additive ? static_cast<uint16_t>(rd16(patch_va) + tgt_off) : tgt_off);
                }
                if (nxt == cur) break;
                cur = nxt;
            }
        }
    }

    return true;
}

// Map NE entry ordinals and both the resident and nonresident export names.
bool Win::win16_load_exports(const std::vector<uint8_t>& img, uint32_t ne, uint16_t module) {
    const uint64_t table64 = static_cast<uint64_t>(ne) + u16le(img.data() + ne + 4u);
    const uint64_t end64 = table64 + u16le(img.data() + ne + 6u);
    if (table64 >= end64 || end64 > img.size()) return false;
    const size_t table = static_cast<size_t>(table64);
    const size_t end = static_cast<size_t>(end64);
    struct RawEntry {
        uint16_t seg = 0;
        uint16_t off = 0;
        bool valid = false;
    };
    std::vector<RawEntry> raw_entries(1);
    bool any_entry = false;
    for (size_t p = table; p < end;) {
        const unsigned count = img[p++];
        if (!count) break;
        if (p >= end || raw_entries.size() + count > 65536u) return false;
        const unsigned bundle = img[p++];
        if (!bundle) {
            raw_entries.resize(raw_entries.size() + count);
            continue;
        }
        for (unsigned j = 0; j < count; ++j) {
            if (end - p < (bundle == 255u ? 6u : 3u)) return false;
            const uint8_t flags = img[p++];
            uint16_t seg = static_cast<uint16_t>(bundle);
            if (bundle == 255u) {
                p += 2;
                seg = img[p++];
            }
            const uint16_t off = u16le(img.data() + p);
            p += 2;
            const bool valid = (flags & 1u) != 0u && seg != 0u;
            if (valid) any_entry = true;
            raw_entries.push_back({seg, off, valid});
        }
    }
    if (!any_entry) return false;
    std::vector<uint16_t> sels;
    std::vector<uint32_t> vas, ends;
    if (!win16_load_segments(img, ne, sels, vas, ends)) return false;
    for (auto sel : sels) if (sel) _win16_segs[(sel >> 3) - 8].owner = module;
    std::vector<uint32_t> entries(raw_entries.size(), 0);
    const auto prefix = std::to_string(module) + ":";
    bool found = false;
    for (size_t i = 1; i < raw_entries.size(); ++i) {
        const RawEntry& re = raw_entries[i];
        if (!re.valid || re.seg >= sels.size() || re.off >= ends[re.seg]) continue;
        entries[i] = (uint32_t{sels[re.seg]} << 16) | re.off;
        _win16_exports[prefix + "#" + std::to_string(i)] = entries[i];
        found = true;
    }
    auto names = [&](uint64_t start, uint64_t len) {
        if (start > img.size() || len > img.size() - start) return;
        size_t p = static_cast<size_t>(start);
        const size_t limit = static_cast<size_t>(start + len);
        while (p < limit) {
            const unsigned n = img[p++];
            if (!n || limit - p < n + 2u) break;
            const uint16_t ord = u16le(img.data() + p + n);
            if (ord < entries.size() && entries[ord]) {
                const std::string name(reinterpret_cast<const char*>(img.data() + p), n);
                _win16_exports[prefix + to_lower(name)] = entries[ord];
            }
            p += n + 2u;
        }
    };
    const uint16_t res_off = u16le(img.data() + ne + 0x26u);
    const uint16_t mod_off = u16le(img.data() + ne + 0x28u);
    if (mod_off > res_off) names(static_cast<uint64_t>(ne) + res_off, static_cast<uint64_t>(mod_off - res_off));
    const uint64_t nonresident = u32le(img.data() + ne + 0x2cu);
    const uint64_t nonresident_len = u16le(img.data() + ne + 0x20u);
    names(nonresident, nonresident_len);
    return found;
}

uint16_t Win::win16_register_message(const std::string& name) {
    if (name.empty()) return 0;
    auto it = _win16_messages.find(name);
    if (it != _win16_messages.end()) return it->second;
    if (_win16_messages.size() >= 16384) return 0;
    const auto id = static_cast<uint16_t>(0xc000 + _win16_messages.size());
    _win16_messages.emplace(name, id);
    return id;
}

bool Win::win16_proxy(uint16_t hwnd) const {
    if (hwnd)
        for (const auto& peer : _win16_peers)
            if (peer.proxy == hwnd) return true;
    return false;
}

// A linked Win16 process has its own virtual desktop. Only its windows
// belong on the host display, leaving the launching application visible.
bool Win::present_desktop(uint32_t y0, uint32_t y1) {
    if (!_win16_child || _pic.is16()) return _window->show(_pic, false, y0, y1);
    if (_pic.pixels.size() < size_t(_pic.width) * _pic.height) return false;
    int l = _pic.width, t = _pic.height, r = 0, b = 0;
    for (auto hwnd : _win16_activation_order) {
        const auto* obj = get_handle(hwnd, HandleKind::kWindow);
        if (!obj || !obj->wnd || win16_proxy(hwnd)) continue;
        const auto& w = *obj->wnd;
        if (!w.visible || (w.style & 0x60000000u) || w.w <= 0 || w.h <= 0) continue;
        l = std::min(l, w.x);
        t = std::min(t, w.y);
        r = std::max(r, w.x + w.w);
        b = std::max(b, w.y + w.h);
    }
    l = std::max(l, 0);
    t = std::max(t, 0);
    r = std::min(r, int(_pic.width));
    b = std::min(b, int(_pic.height));
    if (l >= r || t >= b) return true;
    _peer_x = l;
    _peer_y = t;
    auto& view = _peer_view;
    view.width = r - l;
    view.height = b - t;
    view.sx = _pic.sx;
    view.sy = _pic.sy;
    view.format = _pic.format;
    view.pixels.resize(size_t(view.width) * view.height);
    for (unsigned y = 0; y < view.height; ++y)
        memcpy(view.pixels.data() + y * view.width, _pic.pixels.data() + (y + t) * _pic.width + l,
               view.width * sizeof(uint32_t));
    return _window->show(view, true);
}

// Modal Win16 windows can be hidden before their backing state is freed.
// Return input to the last visible window, including nested dialogs.
void Win::win16_activate(uint16_t hwnd, bool show) {
    auto& order = _win16_activation_order;
    for (size_t i = 0; i < order.size(); ++i) {
        if (order[i] != hwnd) continue;
        order.erase(order.begin() + i);
        break;
    }
    if (show) {
        order.push_back(hwnd);
        _active_hwnd = hwnd;
        return;
    }
    if (_win16_capture_hwnd == hwnd) _win16_capture_hwnd = 0;
    if (_focus_hwnd == hwnd) _focus_hwnd = 0;
    if (_active_hwnd == hwnd) _active_hwnd = order.empty() ? 0 : order.back();
}

void Win::win16_peer_visible(bool show) {
    if (!_win16_host_window) return;
    _allow_window = show;
    if (!show) {
        _window.reset();
    } else if (Window::possible(_vm.ring())) {
        if (!_window) _window = std::make_unique<Window>(_vm.ring(), _gl_title.c_str());
        if (_pic.width && _pic.height) present_desktop(0u, ~0u);
    }
}

bool Win::win16_send(uint16_t proxy, Win16Packet packet) {
    // Each packet fits in one atomic pipe write. Translate registered
    // messages by name because their numeric IDs are process-local.
    static_assert(sizeof(packet) <= 512);
    for (auto& peer : _win16_peers) {
        if (!proxy || peer.proxy != proxy) continue;
        if (packet.type == Win16Packet::Message) {
            if (packet.msg < 0xc000) return false;
            for (const auto& entry : _win16_messages)
                if (entry.second == packet.msg && entry.first.size() < sizeof(packet.name))
                    memcpy(packet.name, entry.first.c_str(), entry.first.size() + 1);
            if (!packet.name[0]) return false;
        }
        return ::write(peer.output, &packet, sizeof(packet)) == sizeof(packet);
    }
    return false;
}

void Win::win16_poll_peers() {
    if (_win16_peers.empty() || !_main_hwnd) return;
    const auto now = qpc_now();
    if (now < _win16_next_poll) return;
    _win16_next_poll = now + 5000;
    for (auto it = _win16_peers.begin(); it != _win16_peers.end();) {
        auto& peer = *it;
        if (!peer.local) peer.local = _main_hwnd;
        auto* local = get_handle(peer.local, HandleKind::kWindow);
        if (!local || !local->wnd) { ++it; continue; }
        const auto& w = *local->wnd;
        if (peer.title != w.title || peer.cls != w.class_name) {
            Win16Packet packet{Win16Packet::Window};
            snprintf(packet.name, sizeof(packet.name), "%s", w.title.c_str());
            snprintf(packet.cls, sizeof(packet.cls), "%s", w.class_name.c_str());
            if (::write(peer.output, &packet, sizeof(packet)) == sizeof(packet)) {
                peer.title = w.title;
                peer.cls = w.class_name;
            }
        }
        Win16Packet packet{};
        ssize_t n = -1;
        for (unsigned i = 0; i < 16; ++i) {
            n = ::read(peer.input, &packet, sizeof(packet));
            if (n != sizeof(packet)) break;
            packet.name[sizeof(packet.name)-1] = packet.cls[sizeof(packet.cls)-1] = 0;
            if (packet.type == Win16Packet::Window) {
                if (!peer.proxy) {
                    HandleObj obj;
                    obj.kind = HandleKind::kWindow;
                    obj.wnd = std::make_unique<WinWnd>();
                    obj.wnd->wndproc = _win16_def_wndproc;
                    peer.proxy = alloc_handle(std::move(obj));
                }
                auto* o = get_handle(peer.proxy, HandleKind::kWindow);
                if (!o || !o->wnd) continue;
                o->wnd->title = packet.name;
                o->wnd->class_name = packet.cls;
            } else if (packet.type == Win16Packet::Message) {
                if (packet.msg < 0xc000) continue;
                if (const auto msg = win16_register_message(packet.name))
                    push_msg({peer.local, msg, packet.wp, packet.lp, tick_ms()});
            } else if (packet.type == Win16Packet::Show) {
                local = get_handle(peer.local, HandleKind::kWindow);
                local->wnd->visible = packet.wp != 0;
                if (peer.parent) {
                    // A remote show after a local hide must restore the helper
                    // to the drawing and input order before presenting it.
                    win16_activate(peer.local, packet.wp != 0);
                    win16_peer_visible(packet.wp != 0);
                }
                if (packet.wp) {
                    push_msg({peer.local, 6, 1});
                    push_msg({peer.local, 15});
                }
            }
        }
        if (!n) {
            if (peer.proxy) win16_release_window(peer.proxy);
            if (peer.parent && !_allow_window) push_msg({0, 0x12}); // hidden helper lost its launcher
            ::close(peer.input);
            ::close(peer.output);
            it = _win16_peers.erase(it);
        } else ++it;
    }
}

bool Win::start_win16(Machine& machine, const char* path, int argc, char* const* argv) {
    _win16 = true;
    if (const char* link = getenv("VRTL_WIN16_LINK")) {
        int in, out, hidden;
        auto pipe_fd = [](int fd) {
            struct stat st{};
            const auto flags = fcntl(fd, F_GETFL);
            return fd > 2 && flags >= 0 && (flags & O_NONBLOCK) &&
                   !fstat(fd, &st) && S_ISFIFO(st.st_mode);
        };
        if (sscanf(link, "%d,%d,%d", &in, &out, &hidden) == 3 && in != out && pipe_fd(in) && pipe_fd(out)) {
            fcntl(in, F_SETFD, FD_CLOEXEC);
            fcntl(out, F_SETFD, FD_CLOEXEC);
            _win16_child = true;
            _win16_host_window = _allow_window;
            if (hidden) _allow_window = false;
            _win16_peers.push_back({in, out, true, 0, 0, {}, {}});
            if (const auto* dir = getenv("VRTL_WIN16_PROFILE_DIR")) {
                _win16_profile_dir = dir;
                if (!_win16_profile_dir.empty() && _win16_profile_dir.back() != '\\') _win16_profile_dir += '\\';
            }
        }
        unsetenv("VRTL_WIN16_PROFILE_DIR");
        unsetenv("VRTL_WIN16_LINK");
    }
    const char* full = ::getenv("VRTL_WIN16_FULL_SEGMENTS");
    _win16_full_segments = !full || strcmp(full, "0") != 0;
    _next_vm_va = kWin16HeapVa;
    // Keep the guest desktop independent of host presentation scaling.
    if (const char* mode = ::getenv("VRTL_WIN_RESOLUTION"); mode && *mode) {
        char* end = nullptr;
        const unsigned long w = ::strtoul(mode, &end, 10);
        if (w >= 640 && w <= 4096 && (*end == 'x' || *end == 'X')) {
            const unsigned long h = ::strtoul(end + 1, &end, 10);
            if (h >= 480 && h <= 4096 && !*end) {
                _win16_width = static_cast<uint16_t>(w);
                _win16_height = static_cast<uint16_t>(h);
            }
        }
    }
    const int fd = ::open(_exe_path.c_str(), O_RDONLY);
    if (fd < 0) return false;
    struct stat st{};
    if (::fstat(fd, &st) != 0 || st.st_size < 128 || st.st_size > 16 * 1024 * 1024) {
        ::close(fd);
        return false;
    }
    std::vector<uint8_t> img(static_cast<size_t>(st.st_size));
    size_t got = 0;
    while (got < img.size()) {
        const ssize_t n = ::read(fd, img.data() + got, img.size() - got);
        if (n <= 0) break;
        got += static_cast<size_t>(n);
    }
    ::close(fd);
    img.resize(got);
    if (img.size() < 128u || img[0] != 'M' || img[1] != 'Z') return false;
    const uint32_t ne = u32le(img.data() + 0x3Cu);
    if (ne > img.size() || img.size() - ne < 64u || img[ne] != 'N' || img[ne + 1u] != 'E') return false;

    const uint16_t auto_ds = u16le(img.data() + ne + 0x0Eu);
    const uint16_t stack_sz = u16le(img.data() + ne + 0x12u);
    const uint16_t init_ip = u16le(img.data() + ne + 0x14u);
    const uint16_t init_cs = u16le(img.data() + ne + 0x16u);
    const uint16_t init_sp = u16le(img.data() + ne + 0x18u);
    const uint16_t init_ss = u16le(img.data() + ne + 0x1Au);
    const uint16_t seg_cnt = u16le(img.data() + ne + 0x1Cu);
    _win16_stack_sz = stack_sz ? stack_sz : 0x2000u;

    // Set up GDT/PD for hardware VT-x/SVM if active
    if (_hw_vmx_svm) {
        _win16_gdt_va = vm_alloc(0, 65536u, 4096u);
        if (!_win16_gdt_va) return false;
        auto* gdt = reinterpret_cast<abi::Le<uint64_t>*>(_base + _win16_gdt_va);
        gdt[0] = 0;
        gdt[1] = 0x00CF9B000000FFFFull;
        gdt[2] = 0x00CF93000000FFFFull;
        gdt[3] = 0x00008B0000000067ull;
        for (uint32_t i = 0; i < 1024u; ++i) wr32(kPdVa + i * 4u, (i << 22) | 0x87u);
    }

    // Allocate 64 KiB 16-bit thunk code segment and emit callback-return stub at offset 0
    _win16_thunk_va = vm_alloc(0, 65536u, 4096u);
    if (!_win16_thunk_va) return false;
    _win16_thunk_sel = win16_alloc_seg(_win16_thunk_va, 0xFFFFu, true);
    if (!_win16_thunk_sel) return false;
    {
        uint8_t* p = _base + _win16_thunk_va;
        memset(p, 0x90, 16u);
        // 66 89 C1  mov ecx, eax  (preserve AX across trap id load)
        // 66 B8 <kApiWin16CbReturn:u32>
        // <trap>
        p[0] = 0x66u;
        p[1] = 0x89u;
        p[2] = 0xC1u;
        p[3] = 0x66u;
        p[4] = 0xB8u;
        const uint32_t cb_id = kApiWin16CbReturn;
        Vm::store(p + 5, cb_id);
        (void)emit_trap_bytes(p + 9);
    }
    const uint16_t def_off = win16_emit_thunk("user", 107u, 10u, false);
    _win16_def_wndproc = (static_cast<uint32_t>(_win16_thunk_sel) << 16) | def_off;

    WinClass edit;
    edit.name = "edit";
    edit.window_extra = 6;
    edit.wndproc = (uint32_t{_win16_thunk_sel} << 16) | win16_emit_thunk("edit", 107u, 10u, false);
    _classes[edit.name] = edit;

    std::vector<uint16_t> seg_sels;
    std::vector<uint32_t> seg_vas, seg_data_end;
    if (!win16_load_segments(img, ne, seg_sels, seg_vas, seg_data_end)) return false;

    // Build minimal DOS PSP segment for InitTask() BEFORE resources so PSP always gets a selector
    const uint32_t psp_va = vm_alloc(0, 4096u, 4096u);
    if (!psp_va) return false;
    memset(_base + psp_va, 0, 4096u);
    std::string cmd_tail;
    for (int i = 1; i < argc; ++i) {
        if (i > 1) cmd_tail.push_back(' ');
        if (argv[i]) cmd_tail += argv[i];
    }
    if (cmd_tail.size() > 125u) cmd_tail.resize(125u);
    wr8(psp_va + 0x80u, static_cast<uint8_t>(cmd_tail.size()));
    if (!cmd_tail.empty()) memcpy(_base + psp_va + 0x81u, cmd_tail.data(), cmd_tail.size());
    wr8(psp_va + 0x81u + static_cast<uint32_t>(cmd_tail.size()), '\r');
    write_cstr(psp_va + 0x200, 32, "C:\\WINDOWS\\WIN.INI");
    _win16_psp_sel = win16_alloc_seg(psp_va, 0x0FFFu, false);
    if (!_win16_psp_sel) return false;

    win16_resources(img, ne, 0);

    if (init_cs < 1u || init_cs > seg_cnt) return false;
    const uint16_t dgroup_idx = (auto_ds >= 1u && auto_ds <= seg_cnt) ? auto_ds : ((init_ss >= 1u && init_ss <= seg_cnt) ? init_ss : 1u);
    _win16_dgroup_sel = seg_sels[dgroup_idx];
    _win16_dgroup_va = seg_vas[dgroup_idx];
    const uint16_t ss_idx = (init_ss >= 1u && init_ss <= seg_cnt) ? init_ss : dgroup_idx;
    const uint32_t sp_calc = (static_cast<uint32_t>(seg_data_end[ss_idx]) + _win16_stack_sz + 1u) & ~1u;
    const uint16_t start_sp = init_sp ? init_sp : static_cast<uint16_t>(sp_calc > 0xFFFEu ? 0xFFFEu : sp_calc);
    // Win16 DGROUP header (pLocalHeap at +6, pAtomTable at +8, pStackTop at +10, pStackMin at +12, pStackBot at +14)
    wr16(_win16_dgroup_va + 10u, static_cast<uint16_t>(seg_data_end[ss_idx]));
    wr16(_win16_dgroup_va + 12u, start_sp);
    wr16(_win16_dgroup_va + 14u, start_sp);
    const uint32_t heap_start = ss_idx == dgroup_idx ? start_sp : seg_data_end[dgroup_idx];
    _win16_heaps[_win16_dgroup_sel] = {(std::max(16u, heap_start) + 3u) & ~3u, 65536u, {}};
    _win16_usage[_win16_dgroup_sel] = 1;

    const size_t slash = _exe_path.find_last_of('/');
    const std::string exe_base = slash == std::string::npos ? _exe_path : _exe_path.substr(slash + 1u);
    _gl_title = exe_base;
    _win16_program = _win_cwd;
    if (_win16_program.empty() || _win16_program.back() != '\\') _win16_program += '\\';
    _win16_program += exe_base;

    // Initial 16-bit protected-mode CPU state
    abi::x86::VmRegs r{};
    r.rip = init_ip;
    r.rsp = start_sp;
    r.rdi = _win16_dgroup_sel; // hInstance
    r.rsi = 0u;                // hPrevInstance
    r.rcx = _win16_stack_sz;
    r.rdx = 1u;                // SW_SHOWNORMAL
    r.rflags = _hw_vmx_svm ? hw::kEflagsFixed : (hw::kEflagsFixed | hw::kEflagsIf);
    r.cr0 = hw::kCr0Pe | hw::kCr0Et | hw::kCr0Ne;
    if (_hw_vmx_svm) {
        // Win16 C runtimes also call DOS directly. Preserve AX across the API
        // trap and return through a 16-bit interrupt frame instead of RETF.
        const uint32_t idt = vm_alloc(0, 4096u);
        const uint16_t off = win16_emit_thunk("dos", 0x21u, 0u, false);
        if (!idt || !off) return false;
        uint8_t* p = _base + _win16_thunk_va + off;
        const uint32_t len = 6u + emit_trap_bytes(p + 6u);
        memmove(p + 1u, p, len);
        p[0] = 0x50u;        // push ax
        p[len + 1u] = 0xCFu; // iret
        wr32(idt + 0x21u * 8u, (uint32_t{_win16_thunk_sel} << 16) | off);
        wr32(idt + 0x21u * 8u + 4u, 0x8700u);
        for (unsigned v = 0; v < 256; ++v) {
            if (v == 0x21) continue;
            const uint16_t stub = win16_emit_thunk("fault", v, 0, false);
            if (!stub) return false;
            wr32(idt + 8 * v, (uint32_t(_win16_thunk_sel) << 16) | stub);
            wr32(idt + 8 * v + 4, 0x8700);
        }
        _win16_idt = idt;
        _win16_fp_default[0] = rd32(idt + 16*8);
        _win16_fp_default[1] = rd32(idt + 0x3e*8);
        r.idtr = {0, 0, 2047u, idt};
        r.cr0 |= hw::kCr0Pg;
        r.cr3 = kPdVa;
        r.cr4 = hw::kCr4Pse | hw::kCr4Osfxsr | hw::kCr4Osxmmexcpt;
        r.tr = {0x18u, hw::kSegTss32, 0x0067u, 0};
        r.ldtr = {0, hw::kSegLdt, 0xFFFFu, 0};
        r.gdtr = {0, 0, 0xFFFFu, _win16_gdt_va};
    } else if (!_hw_user32) {
        r.cr4 = hw::kCr4Osfxsr | hw::kCr4Osxmmexcpt;
    }
    (void)win16_lookup_seg(seg_sels[init_cs], r.cs);
    (void)win16_lookup_seg(seg_sels[ss_idx], r.ss);
    (void)win16_lookup_seg(_win16_dgroup_sel, r.ds);
    (void)win16_lookup_seg(_win16_psp_sel, r.es);
    r.fs = r.ds;
    r.gs = r.ds;

    _threads.clear();
    GuestThread main_t;
    main_t.tid = 1001u;
    main_t.regs = r;
    main_t.alive = true;
    _threads.push_back(std::move(main_t));
    _cur_thread = 0;

    if (_allow_window && Window::possible(_vm.ring())) {
        _window = std::make_unique<Window>(_vm.ring(), exe_base.c_str());
    }
    if (_trace) {
        fprintf(stderr, "vrtl[win16]: loaded %s CS:IP=%04x:%04x SS:SP=%04x:%04x DS=%04x segs=%u rsrcs=%zu\n",
                path, r.cs.selector, init_ip, r.ss.selector, start_sp, r.ds.selector, seg_cnt, _win16_rsrcs.size());
    }
    return machine.cpu(0).set_regs(r);
}

// Win16 OPENFILENAME uses packed far pointers and 16-bit window handles.
// Keep comments and unrelated keys intact. Commit through the same drive-relative
// helpers as ordinary file I/O so writes cannot escape the guest drive.
bool Win::win16_write_profile(uint32_t section, uint32_t name, uint32_t value, uint32_t file) {
    if (!section && !name && !value) return true; // flush request, no pending cache
    const auto path = read_cstr(file), app = read_cstr(section), key = read_cstr(name), data = read_cstr(value, 65535);
    if (path.empty() || app.empty() || (name && key.empty()) || app.find_first_of("]\r\n") != std::string::npos ||
        key.find_first_of("=\r\n") != std::string::npos || data.find_first_of("\r\n") != std::string::npos) return false;
    const bool remove = !name || !value;
    std::string content;
    struct stat st{};
    bool ro = false;
    if (win_stat(path, st, &ro)) {
        std::vector<uint8_t> bytes;
        if (ro || !S_ISREG(st.st_mode) || !win_read_file(path, bytes, 65535)) return false;
        if (!bytes.empty()) content.assign(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        if (content.find('\0') != std::string::npos) return false;
    } else if (remove) return true;

    const auto wanted = to_lower(app), field = to_lower(key);
    size_t section_at = std::string::npos, start = content.size(), end = content.size();
    for (size_t pos = 0; pos < content.size();) {
        const size_t line = pos;
        const size_t nl = content.find('\n', pos);
        const size_t limit = nl == std::string::npos ? content.size() : nl;
        pos = nl == std::string::npos ? limit : limit + 1;
        size_t first = line;
        while (first < limit && (content[first] == ' ' || content[first] == '\t')) ++first;
        if (first == limit || content[first] == ';' || content[first] == '#') continue;
        if (content[first] == '[') {
            const size_t rb = content.find(']', first + 1);
            if (rb >= limit) continue;
            if (section_at != std::string::npos) {
                start = end = line;
                break;
            }
            if (to_lower(content.substr(first + 1, rb - first - 1)) == wanted) section_at = line;
        } else if (name && section_at != std::string::npos) {
            size_t eq = content.find('=', first);
            if (eq >= limit) continue;
            while (eq > first && (content[eq - 1] == ' ' || content[eq - 1] == '\t')) --eq;
            if (to_lower(content.substr(first, eq - first)) == field) {
                start = line;
                end = pos;
                break;
            }
        }
    }
    if (!name && section_at != std::string::npos) start = section_at;
    if (remove && start == end) return true;
    std::string replacement;
    if (!remove) {
        if (start && content[start - 1] != '\n') replacement += "\r\n";
        if (section_at == std::string::npos) replacement += "[" + app + "]\r\n";
        replacement += key + "=" + data + "\r\n";
    }
    if (content.size() - (end - start) + replacement.size() > 65535u) return false;
    content.replace(start, end - start, replacement);
    const auto tmp = path + ".tmp";
    const int fd = win_open(tmp, O_WRONLY | O_CREAT | O_EXCL, 0644, true);
    if (fd < 0) return false;
    size_t done = 0;
    while (done < content.size()) {
        const auto n = ::write(fd, content.data() + done, content.size() - done);
        if (n <= 0) break;
        done += n;
    }
    if (::close(fd) == 0 && done == content.size() && win_rename(tmp, path)) return true;
    win_unlink(tmp);
    return false;
}

namespace {
constexpr uint16_t kPopup = 0x10, kSeparator = 0x800, kByPosition = 0x400;
std::string menu_label(const std::string& raw) {
    std::string s;
    for (size_t i = 0; i < raw.size(); ++i) {
        if (raw[i] == '&') {
            if (i + 1 == raw.size() || raw[i+1] != '&') continue;
            ++i;
        }
        s += raw[i] == '\t' ? ' ' : raw[i];
    }
    return s;
}
} // namespace

uint16_t Win::win16_new_menu() {
    for (uint16_t id = 1; id < 0x8000; ++id) {
        if (_win16_menus.emplace(id, Win16Menu{}).second) return id;
    }
    return 0;
}

void Win::win16_release_window(uint16_t hwnd) {
    if (_win16_caret.hwnd == hwnd) _win16_caret = {};
    auto* ho = get_handle(hwnd, HandleKind::kWindow);
    if (ho && ho->wnd) {
        if (ho->wnd->win16_menu) win16_destroy_menu(ho->wnd->win16_menu);
        if (ho->wnd->win16_system_menu) win16_destroy_menu(ho->wnd->win16_system_menu);
    }
    (void)close_handle_kind(hwnd, kind_bit(HandleKind::kWindow));
}

void Win::win16_destroy_menu(uint16_t menu) {
    std::vector<uint16_t> pending{menu};
    while (!pending.empty()) {
        auto it = _win16_menus.find(pending.back());
        pending.pop_back();
        if (it == _win16_menus.end()) continue;
        for (const auto& item : it->second)
            if (item.flags & kPopup) pending.push_back(item.id);
        for (auto& ho : _handles) {
            if (!ho.wnd) continue;
            if (ho.wnd->win16_menu == it->first) ho.wnd->win16_menu = 0;
            if (ho.wnd->win16_system_menu == it->first) ho.wnd->win16_system_menu = 0;
        }
        _win16_menus.erase(it);
    }
}

int Win::win16_choose(Machine& machine, const Win16Menu& items, int x, int y,
                      const std::string& title, const std::string& message, int selected) {
    const bool box = !title.empty();
    const int count = int(items.size());
    auto enabled = [&](int i) { return !(items[i].flags & (kSeparator | 3)); };
    if (!count) return -1;
    if (selected >= count) selected = 0;
    for (int i = 0; i < count && !enabled(selected); ++i) selected = (selected + 1) % count;
    if (!enabled(selected)) return -1;
    if (_window) ensure_pic(_win16_width, _win16_height);
    const int sw = _pic.width, sh = _pic.height;
    if (!_window || sw < 180 || sh < 120) return box ? selected : -1;
    std::vector<std::string> lines;
    int width = box ? std::min(sw, 480) : 140;
    int row = 22;
    if (box) {
        std::string line;
        for (char ch : message) {
            if (ch == '\r') continue;
            if (ch == '\n' || int(line.size()) >= (width-24)/12) {
                lines.push_back(line);
                line.clear();
            }
            if (ch != '\n') line += ch;
        }
        lines.push_back(line);
    } else {
        for (const auto& item : items) {
            width = std::min(sw, std::max(width, item.width ? item.width + 6 : int(item.text.size()) * 12 + 48));
            row = std::min(sh - 9, std::max<int>(row, item.height));
        }
    }
    const int header = box ? std::min(sh - 32, 40 + int(lines.size()) * 20) : 3;
    const int rows = box ? 1 : std::min(count, (sh - 9) / row);
    const int height = header + rows * row + 6;
    x = box ? (sw-width)/2 : std::max(0, std::min(x, sw-width));
    y = box ? (sh-height)/2 : std::max(0, std::min(y, sh-height));
    auto line = [&](int r) { return _pic.pixels.data() + (y+r)*sw + x; };
    std::vector<uint32_t> saved(width*height);
    for (int r = 0; r < height; ++r) std::copy_n(line(r), width, saved.data() + r*width);
    auto fill = [&](int l, int t, int w, int h, uint32_t color) {
        for (int r = t; r < t+h; ++r) std::fill_n(line(r)+l, w, 0xff000000u | color);
    };
    auto label = [&](int l, int t, int right, const std::string& text, uint32_t color) {
        auto* bits = reinterpret_cast<uint8_t*>(_pic.pixels.data());
        if (auto* face = win16_face(false, false))
            win16_text(*face, 16, text, x+l, y+t, x+l, y+t, x+right, y+height, color,
                       bits, sw, sh, sw*4, true, nullptr, false);
        else
            gdi_draw_text_pixels(bits, sw, sh, sw*4, 32, true, x+l, y+t, x+l, y+t, x+right,
                                 y+height, text, Vm::little(color | 0xff000000), 0, false, 2);
    };
    const int button = (width-8)/count;
    int page = 0;
    auto draw = [&]() {
        page = box ? 0 : selected / rows * rows;
        fill(0, 0, width, height, 0x303030);
        fill(1, 1, width-2, height-2, box ? 0xc0c0c0 : 0xffffff);
        if (box) {
            fill(4, 4, width-8, 22, 0x000080);
            label(10, 6, width-8, title, 0xffffff);
            for (int i = 0; i < int(lines.size()) && 32 + 20*i + 16 <= header; ++i)
                label(10, 32 + 20*i, width-8, lines[i], 0);
        }
        for (int i = page; i < (box ? count : std::min(count, page+rows)); ++i) {
            int l = box ? 4 + i*button : 3, t = box ? header : header + (i-page)*row;
            int w = box ? button-3 : width-6;
            if (items[i].flags & kSeparator) { fill(l, t+10, w, 1, 0x888888); continue; }
            if (box || i == selected) fill(l, t, w, row, i == selected ? 0x000080 : 0xeeeeee);
            if (items[i].flags & 0x100) {
                items[i].blit(line(t)+l, sw, w, row, i == selected);
                continue;
            }
            uint32_t col = enabled(i) ? (i == selected ? 0xffffff : 0) : 0x888888;
            label(l+(box ? 6 : 20), t+2, l+w-2, menu_label(items[i].text), col);
            if (items[i].flags & 8) label(l+3, t+2, l+19, "*", col);
            if (items[i].flags & kPopup) label(l+w-16, t+2, l+w, ">", col);
        }
        return present_desktop(y, y+height);
    };
    bool done = !draw();
    int result = done && box ? selected : -1;
    while (!done && !machine.stopped() && !_quit_posted) {
        pump_window_events();
        _media.pump(*this);
        for (size_t i = 0; !done && i < _msg_queue.size();) {
            const auto m = _msg_queue[i];
            if (m.msg != 0x100 && m.msg != 0x101 && (m.msg < 0x200 || m.msg > 0x209)) { ++i; continue; }
            erase_msg_at(i);
            const int old = selected;
            if (m.msg == 0x100) {
                if (m.wparam == 27) {
                    done = !box || count == 1;
                    if (box && count == 1) result = 0;
                    for (int j = 0; box && j < count; ++j)
                        if (items[j].id == 2) { result = j; done = true; }
                } else if (m.wparam == 13 || m.wparam == 32) { done = true; result = selected; }
                else if (m.wparam == 9 || (m.wparam >= 37 && m.wparam <= 40)) {
                    int delta = m.wparam == 37 || m.wparam == 38 ? -1 : 1;
                    do selected = (selected + delta + count) % count; while (!enabled(selected));
                } else if (m.wparam >= 'A' && m.wparam <= 'Z') {
                    for (int j = 0; j < count; ++j) {
                        const auto& s = items[j].text;
                        auto key = box ? 0u : s.find('&') + 1;
                        if ((box || key) && key < s.size() && (s[key] & 0xdfu) == m.wparam && enabled(j)) {
                            result = j; done = true; break;
                        }
                    }
                }
            } else if (m.msg == 0x202 || (!box && (m.msg == 0x200 || m.msg == 0x205))) {
                int dx = m.pt_x - x - 4, dy = m.pt_y - y - header;
                int j = box ? dx/button : page + dy/row;
                if (dx >= 0 && dx < width-8 && dy >= 0 && dy < rows*row && j < count) {
                    if (enabled(j)) {
                        selected = j;
                        if (m.msg != 0x200) { result = j; done = true; }
                    }
                } else if (!box && m.msg != 0x200) done = true;
            }
            if (selected != old && !done && !draw()) done = true;
        }
        if (!done) { timespec wait{0, 8'000'000L}; nanosleep(&wait, nullptr); }
    }
    for (int r = 0; r < height; ++r) std::copy_n(saved.data()+r*width, width, line(r));
    present_desktop(y, y+height);
    return result;
}

// Menu initialization can replace the items. Keep handles and positions in
// the continuation, never iterators into a menu across guest callbacks.
uint16_t Win::win16_continue_menu(Machine& machine, abi::x86::VmRegs& regs, std::shared_ptr<Win16MenuRun> run) {
    auto& r = *run;
    auto call = [&](uint16_t msg, uint16_t wp, uint32_t lp, bool structure = false) {
        auto* owner = get_handle(r.owner, HandleKind::kWindow);
        if (!owner || !owner->wnd || !owner->wnd->wndproc || owner->wnd->wndproc == _win16_def_wndproc) return false;
        const size_t depth = _win16_cb_frames.size();
        const auto sp = regs.rsp;
        if (structure) {
            regs.rsp -= 28;
            lp = (uint32_t(regs.ss.selector) << 16) | uint16_t(regs.rsp);
        }
        win16_invoke_wndproc(regs, owner->wnd->wndproc, r.owner, msg, wp, lp, true);
        if (_win16_cb_frames.size() == depth) { regs.rsp = sp; return false; }
        auto& frame = _win16_cb_frames.back();
        frame.saved_rsp = sp;
        frame.menu = run;
        return true;
    };
    while (r.depth < 32) {
        // Run initialization once per menu, then request the owner-drawn
        // dimensions and cache the normal and selected renderings. Each
        // callback returns here with the original stack pointer restored.
        if (r.phase == 0) {
            r.phase = 1;
            if (!(r.flags & 0x80) && call(0x116, r.root, 0)) return 0; // WM_INITMENU
        }
        if (r.phase == 1) {
            r.phase = 2;
            if (r.root != r.menu && !r.depth) {
                auto root = _win16_menus.find(r.root);
                if (root == _win16_menus.end() || r.pos >= root->second.size()) return 0;
                const auto& item = root->second[r.pos];
                if (!(item.flags & kPopup) || (item.flags & 3)) return 0;
                r.menu = item.id;
            }
            auto* owner = get_handle(r.owner, HandleKind::kWindow);
            bool system = owner && owner->wnd && owner->wnd->win16_system_menu == r.menu;
            if (!(r.flags & 0x80) && call(0x117, r.menu, r.pos | (system ? 0x10000u : 0))) return 0;
        }
        auto it = _win16_menus.find(r.menu);
        Win16Menu* items = it == _win16_menus.end() ? nullptr : &it->second;
        Win16MenuItem* item = items && r.index < items->size() ? &(*items)[r.index] : nullptr;
        const uint32_t sp = uint16_t(regs.rsp);
        const uint32_t p = uint32_t(regs.ss.base) + sp - 28;
        if (r.dc) {
            auto* bitmap = get_handle(r.bmp, HandleKind::kBitmap);
            if (bitmap && bitmap->dib && bitmap->dib->bits_va == r.bits) {
                if (item && item->data == r.data && uint32_t(item->width) * item->height == r.area) {
                    auto& pixels = item->pixels[r.phase == 5];
                    pixels.resize(r.area);
                    Vm::load(pixels.data(), _base + r.bits, r.area);
                }
                vm_free(r.bits);
                close_handle(r.bmp);
            }
            close_handle_kind(r.dc, kind_bit(HandleKind::kDc));
            r.dc = 0;
        }
        if (!items) return 0;
        if (item && r.index < 4096 && (item->flags & 0x100) && sp >= 42 && sp-1 <= regs.ss.limit && gptr(p, 28)) {
            if (r.phase == 2) {
                r.data = item->data;
                r.phase = 3;
                memset(_base+p, 0, 28);
                wr16(p, 1); // ODT_MENU
                wr16(p+4, item->id);
                wr16(p+6, 120);
                wr16(p+8, 22);
                wr32(p+10, item->data);
                if (call(0x2c, 0, 0, true)) return 0; // WM_MEASUREITEM
            }
            if (r.phase == 3 && item->data == r.data) {
                item->width = std::max(1, std::min(1024, int(rd16(p+6))));
                item->height = std::max(1, std::min(r.bar ? 22 : 256, int(rd16(p+8))));
                item->pixels[0].clear();
                item->pixels[1].clear();
            }
            if (item->data == r.data && r.phase <= (r.bar ? 3 : 4)) {
                const bool selected = r.phase == 4;
                ++r.phase;
                r.area = item->width * item->height;
                if (r.area && r.remaining >= r.area && (r.bits = vm_alloc(0, r.area * 4))) {
                    r.remaining -= r.area;
                    HandleObj bmp;
                    bmp.kind = HandleKind::kBitmap;
                    bmp.dib = std::make_unique<GdiBitmap>();
                    auto& b = *bmp.dib;
                    b.width = item->width;
                    b.height = item->height;
                    b.bpp = 32;
                    b.pitch = b.width * 4;
                    b.top_down = true;
                    b.bits_va = r.bits;
                    std::fill_n(reinterpret_cast<uint32_t*>(_base+r.bits), r.area, Vm::little(selected ? 0xff000080u : 0xffeeeeeeu));
                    r.bmp = alloc_handle(std::move(bmp));
                    HandleObj dc;
                    dc.kind = HandleKind::kDc;
                    dc.aux1 = r.bmp;
                    r.dc = alloc_handle(std::move(dc));
                    memset(_base+p, 0, 28);
                    wr16(p, 1);
                    wr16(p+4, item->id);
                    wr16(p+6, 1); // ODA_DRAWENTIRE
                    wr16(p+8, (item->flags & 2) | ((item->flags & 1) << 1) | (item->flags & 8) | selected);
                    wr16(p+10, r.menu);
                    wr16(p+12, r.dc);
                    wr16(p+18, item->width);
                    wr16(p+20, item->height);
                    wr32(p+22, r.data);
                    if (r.bmp && r.dc && call(0x2b, 0, 0, true)) return 0; // WM_DRAWITEM
                    if (r.dc) close_handle(r.dc);
                    if (r.bmp) close_handle(r.bmp);
                    vm_free(r.bits);
                    r.dc = 0;
                }
            }
        }
        if (item) { ++r.index; r.phase = 2; continue; }
        if (r.bar) {
            win16_menu_bar(machine, regs, r.owner, false, 0, 0, true);
            return 1;
        }
        const int i = win16_choose(machine, *items, r.x, r.y);
        if (i < 0) return 0;
        const auto& choice = (*items)[i];
        if (choice.flags & kPopup) {
            ++r.depth;
            r.menu = choice.id;
            r.pos = i;
            r.index = 0;
            r.phase = 1;
            continue;
        }
        if (r.flags & 0x100) return choice.id;
        if (!(r.flags & 0x80)) push_msg({r.owner, choice.id >= 0xf000 ? 0x112u : 0x111u, choice.id, 0, tick_ms()});
        return 1;
    }
    return 0;
}

void Win::Win16MenuItem::blit(uint32_t* dst, int stride, int w, int h, bool selected) const {
    const auto& image = pixels[selected];
    if (image.size() != size_t(width) * height) return;
    for (int i = 0; i < std::min<int>(height, h); ++i)
        std::copy_n(image.data()+i*width, std::min<int>(width, w), dst+i*stride);
}

bool Win::win16_menu_bar(Machine& machine, abi::x86::VmRegs& regs, uint16_t hwnd, bool click, int mx, int my, bool ready) {
    auto* ho = get_handle(hwnd, HandleKind::kWindow);
    if (!ho || !ho->wnd) return false;
    auto& wnd = *ho->wnd;
    auto it = _win16_menus.find(wnd.win16_menu);
    if (it == _win16_menus.end() || !wnd.visible) return false;
    if (!ready && !click) {
        for (const auto& item : it->second) {
            if (!(item.flags & 0x100)) continue;
            auto run = std::make_shared<Win16MenuRun>();
            run->menu = wnd.win16_menu;
            run->owner = hwnd;
            run->bar = true;
            run->phase = 2;
            win16_continue_menu(machine, regs, run);
            return true;
        }
    }
    if (!_window || wnd.menu_height() < 22) return false;
    const int y = std::max(wnd.y, 0), right = std::min(int(_pic.width), wnd.x+wnd.w);
    int x = std::max(wnd.x, 0);
    if (x >= right || y+22 > int(_pic.height)) return false;
    if (click && (my < y || my >= y+22 || mx < x || mx >= right)) return false;
    if (!click)
        for (int r = y; r < y+22; ++r)
            std::fill_n(_pic.pixels.data() + r*_pic.width + x, right-x, 0xffeeeeeeu);
    auto* face = win16_face(false, false);
    auto* bits = reinterpret_cast<uint8_t*>(_pic.pixels.data());
    for (const auto& item : it->second) {
        auto text = menu_label(item.text);
        const int next = std::min(right, x + (item.width ? item.width : 16 + (face ? face->measure(text, 16) : int(text.size())*12)));
        if (click && mx >= x && mx < next && !(item.flags & (3 | kSeparator))) {
            if (item.flags & kPopup) {
                auto run = std::make_shared<Win16MenuRun>();
                run->menu = item.id;
                run->root = wnd.win16_menu;
                run->pos = &item - it->second.data();
                run->owner = hwnd;
                run->x = x;
                run->y = y+22;
                win16_continue_menu(machine, regs, run);
            }
            else push_msg({hwnd, 0x111, item.id, 0, tick_ms()});
            return true;
        }
        if (!click && (item.flags & 0x100)) {
            item.blit(_pic.pixels.data() + y*_pic.width + x, _pic.width, next-x, 22, false);
        } else if (!click && next > x+8) {
            const uint32_t color = (item.flags & 3) ? 0x888888 : 0;
            if (face) win16_text(*face, 16, text, x+8, y+2, x, y, next, y+22, color,
                                 bits, _pic.width, _pic.height, _pic.width*4, true, nullptr, false);
            else gdi_draw_text_pixels(bits, _pic.width, _pic.height, _pic.width*4, 32, true,
                                      x+8, y+2, x, y, next, y+22, text, Vm::little(color | 0xff000000u), 0, false, 2);
        }
        x = next;
        if (x >= right) break;
    }
    if (!click) present_desktop(y, y+22);
    return true;
}

uint16_t Win::win16_menu_api(Machine& machine, abi::x86::VmRegs& regs, uint16_t ord, uint32_t args) {
    W16Args a{*this, args};
    if (ord == 151 || ord == 415) return win16_new_menu();
    const uint16_t handle = a.u16();
    if (ord == 150) { // Win 3.x RT_MENU is packed and uses ANSI strings.
        uint16_t sel, id;
        a.far_raw(sel, id);
        const auto name = sel ? to_lower(read_cstr(win16_far_to_va(sel, id), 256)) : "";
        const uint16_t module = handle == _win16_dgroup_sel ? 0 : handle;
        for (const auto& res : _win16_rsrcs) {
            if (res.type_id != 4 || res.module != module || (sel ? res.name_str != name : res.name_id != id)) continue;
            if (res.size < 4 || rd16(res.va)) return 0;
            uint32_t pos = 4 + rd16(res.va+2);
            auto parse = [&](auto& self, unsigned depth) -> uint16_t {
                if (depth >= 32) return 0;
                const uint16_t h = win16_new_menu();
                if (!h) return 0;
                while (pos+2 <= res.size) {
                    uint16_t flags = rd16(res.va+pos), cmd = 0;
                    pos += 2;
                    if (!(flags & kPopup)) {
                        if (pos+2 > res.size) break;
                        cmd = rd16(res.va+pos);
                        pos += 2;
                    }
                    const auto start = pos;
                    while (pos < res.size && rd8(res.va+pos)) ++pos;
                    if (pos == res.size || pos-start > 4096) break;
                    const auto text = read_cstr(res.va+start, pos-start+1);
                    ++pos;
                    if (flags & kPopup) {
                        cmd = self(self, depth+1);
                        if (!cmd) break;
                    } else if (!cmd && text.empty()) flags |= kSeparator;
                    _win16_menus[h].push_back({uint16_t(flags & ~0x80), cmd, text});
                    if (flags & 0x80) return h;
                }
                win16_destroy_menu(h);
                return 0;
            };
            return parse(parse, 0);
        }
        return 0;
    }
    if (ord == 156 || ord == 157 || ord == 158 || ord == 160) {
        auto* ho = get_handle(handle, HandleKind::kWindow);
        if (!ho || !ho->wnd) return 0;
        auto& wnd = *ho->wnd;
        if (ord == 156) {
            auto& sys = wnd.win16_system_menu;
            if (a.u16()) { win16_destroy_menu(sys); sys = 0; return 0; }
            if (!sys) {
                sys = win16_new_menu();
                if (sys) _win16_menus[sys] = {{0,0xf120,"&Restore"}, {0,0xf010,"&Move"}, {0,0xf000,"&Size"},
                                              {0,0xf020,"Mi&nimize"}, {0,0xf030,"Ma&ximize"}, {kSeparator,0,""},
                                              {0,0xf060,"&Close"}};
            }
            return sys;
        }
        if (ord == 157) return wnd.win16_menu;
        if (ord == 158) {
            const auto menu = a.u16();
            if (menu && !_win16_menus.count(menu)) return 0;
            const int old = wnd.menu_height();
            wnd.win16_menu = menu;
            if (old != wnd.menu_height()) {
                const auto size = (uint32_t(wnd.h - wnd.menu_height()) << 16) | uint16_t(wnd.w);
                push_msg({handle, 5, 0, size, tick_ms()});
                push_msg({handle, 15, 0, 0, tick_ms()});
            }
        }
        win16_menu_bar(machine, regs, handle);
        return 1;
    }
    auto it = _win16_menus.find(handle);
    const uint16_t error = ord == 154 || ord == 155 || ord == 263 || ord == 264 ? 0xffff : 0;
    if (it == _win16_menus.end()) return error;
    if (ord == 152) { win16_destroy_menu(handle); return 1; }
    auto* items = &it->second;
    if (ord == 263) return items->size();
    if (ord == 159 || ord == 264) {
        auto i = a.u16();
        if (i >= items->size()) return error;
        const auto& item = (*items)[i];
        return bool(item.flags & kPopup) == (ord == 159) ? item.id : error;
    }
    if (ord == 416) {
        const auto flags = a.u16();
        const auto x = a.s16(), y = a.s16();
        (void)a.u16();
        auto run = std::make_shared<Win16MenuRun>();
        run->menu = run->root = handle;
        run->owner = a.u16();
        run->x = x;
        run->y = y;
        run->flags = flags;
        return win16_continue_menu(machine, regs, run);
    }
    uint16_t target = ord == 411 ? 0xffff : a.u16();
    uint32_t ptr = 0;
    uint16_t cmd = 0, flags;
    if (ord == 153) {
        ptr = a.u32();
        cmd = a.u16();
        flags = a.u16();
        ord = flags & 0x1000 ? 412 : flags & 0x200 ? 413 : flags & 0x100 ? 411 : flags & 0x80 ? 414 : 410;
        flags &= ~0x1380;
    } else {
        flags = a.u16();
        if (ord == 410 || ord == 411 || ord == 414) { cmd = a.u16(); ptr = a.u32(); }
    }
    size_t index = target;
    if (ord == 411 || (ord == 410 && target == 0xffff)) index = items->size();
    else if (!(flags & kByPosition)) {
        std::vector<const Win16Menu*> visited;
        auto find = [&](auto& self, Win16Menu& entries, int depth) -> bool {
            if (depth >= 32 || std::find(visited.begin(), visited.end(), &entries) != visited.end()) return false;
            visited.push_back(&entries);
            for (size_t i = 0; i < entries.size(); ++i) {
                auto& item = entries[i];
                if (item.flags & kPopup) {
                    auto sub = _win16_menus.find(item.id);
                    if (sub != _win16_menus.end() && self(self, sub->second, depth+1)) return true;
                } else if (item.id == target) { items = &entries; index = i; return true; }
            }
            return false;
        };
        if (!find(find, *items, 0)) return error;
    }
    if (index > items->size() || (index == items->size() && ord != 410 && ord != 411)) return error;
    if (ord == 154 || ord == 155) {
        const uint16_t mask = ord == 154 ? 8 : 3;
        auto& state = (*items)[index].flags;
        auto old = state & mask;
        state = (state & ~mask) | (flags & mask);
        return old;
    }
    if (ord == 412 || ord == 413) {
        const auto old = (*items)[index];
        items->erase(items->begin() + index);
        if (ord == 413 && (old.flags & kPopup)) win16_destroy_menu(old.id);
        return 1;
    }
    if ((flags & kPopup) && (!_win16_menus.count(cmd) || cmd == handle)) return 0;
    if (!ptr && !(flags & (kPopup | 0x104))) flags |= kSeparator;
    Win16MenuItem item{uint16_t(flags & ~kByPosition), cmd,
                       ptr && !(flags & (0x104 | kSeparator)) ? read_cstr(win16_far_to_va(ptr >> 16, ptr), 1024) : ""};
    item.data = ptr;
    if (ord == 414) {
        const auto old = (*items)[index];
        (*items)[index] = std::move(item);
        if ((old.flags & kPopup) && (!(flags & kPopup) || old.id != cmd)) win16_destroy_menu(old.id);
    } else items->insert(items->begin()+index, std::move(item));
    return 1;
}

// Win16 DLGTEMPLATE is byte-packed. Keep the standard file picker layout,
// taking the title, button labels and additional controls from the template.
bool Win::win16_file_template(Win16FileDialog& d, uint32_t p) {
    const auto flags = rd32(p + 48);
    const auto instance = rd16(p + 6);
    uint32_t pos = 0, size = 0;
    if (flags & 0x80) { // OFN_ENABLETEMPLATEHANDLE
        abi::x86::VmSeg seg{};
        if (win16_lookup_seg(instance, seg)) {
            pos = seg.base;
            size = std::min(seg.limit, 65535u) + 1;
        } else if (instance && instance <= _win16_rsrcs.size()) {
            const auto& r = _win16_rsrcs[instance - 1];
            pos = r.va;
            size = r.size;
        }
    } else {
        const auto ptr = rd32(p + 68);
        const auto name = to_lower(read_cstr(win16_far_to_va(ptr >> 16, ptr), 256));
        for (const auto& r : _win16_rsrcs) {
            if (r.type_id != 5 || r.module != (instance == _win16_dgroup_sel ? 0 : instance)) continue;
            if (ptr >> 16 ? name.empty() || name != r.name_str : r.name_id != uint16_t(ptr)) continue;
            pos = r.va;
            size = r.size;
            break;
        }
    }
    if (!pos || size < 16 || !gptr(pos, size)) return false;
    const uint32_t end = pos + size;
    const auto style = rd32(pos);
    const auto count = rd8(pos + 4);
    pos += 13;
    auto field = [&](std::string& out, bool ordinal) {
        if (pos >= end) return false;
        if (ordinal && rd8(pos) == 0xff) {
            pos += 3;
            return pos <= end;
        }
        const auto start = pos;
        while (pos < end && rd8(pos)) ++pos;
        if (pos == end) return false;
        out = read_cstr(start, std::min(256u, pos - start));
        ++pos;
        return true;
    };
    std::string skip;
    if (!field(skip, true) || !field(skip, false) || !field(d.title, false)) return false;
    if (style & 0x40) {
        pos += 2;
        if (!field(skip, false)) return false;
    }
    for (unsigned i = 0; i < count; ++i) {
        if (end - pos < 15) return false;
        const auto id = rd16(pos + 8);
        const auto bits = rd32(pos + 10);
        pos += 14;
        std::string cls, label;
        if (rd8(pos) & 0x80) {
            static constexpr const char* classes[] = {"button", "edit", "static", "listbox", "scrollbar", "combobox"};
            const auto which = rd8(pos++) & 0x7f;
            if (which < 6) cls = classes[which];
        } else if (!field(cls, false)) return false;
        if (!field(label, true) || pos >= end) return false;
        const auto extra = rd8(pos++);
        if (extra > end - pos) return false;
        pos += extra;
        d.controls.push_back({id, 0, bits, to_lower(cls), label});
    }
    return true;
}

// A guest hook runs on the emulated CPU. Resume the modal operation from its
// callback frame, including nested common dialogs, without recursively running it.
bool Win::win16_file_dialog(Machine& machine, abi::x86::VmRegs& regs, std::shared_ptr<Win16FileDialog> d, uint16_t reply) {
    auto send = [&](uint16_t msg, uint16_t wp, uint32_t lp) {
        if (!d->hook) return false;
        const size_t depth = _win16_cb_frames.size();
        win16_invoke_wndproc(regs, d->hook, d->hwnd, msg, wp, lp);
        if (_win16_cb_frames.size() == depth) {
            _win16_dialog_error = 0x0b;
            d->accepted = false;
            return false;
        }
        d->last = msg;
        _win16_cb_frames.back().file_dialog = d;
        return true;
    };
    auto finish = [&]() {
        for (const auto& c : d->controls)
            if (c.hwnd) win16_release_window(c.hwnd);
        if (d->hwnd) win16_release_window(d->hwnd);
        return d->accepted;
    };
    if (!d->last) {
        _win16_dialog_error = 0;
        const auto p = win16_far_to_va(d->ofn >> 16, d->ofn);
        if (!p || !gptr(p, 72) || rd32(p) < 72) { _win16_dialog_error = 1; return false; }
        const auto flags = rd32(p + 48);
        if ((flags & 0xc0) && !win16_file_template(*d, p)) { _win16_dialog_error = 6; return false; }
        if (flags & 0x20) {
            d->hook = rd32(p + 64);
            abi::x86::VmSeg seg{};
            if (!win16_lookup_seg(d->hook >> 16, seg) || !(seg.attrib & 8) || uint16_t(d->hook) > seg.limit) {
                _win16_dialog_error = 0x0b;
                return false;
            }
            auto make = [&](uint16_t parent, uint16_t id, const std::string& cls, const std::string& text) {
                HandleObj obj;
                obj.kind = HandleKind::kWindow;
                obj.wnd = std::make_unique<WinWnd>();
                obj.wnd->title = text;
                obj.wnd->class_name = cls;
                obj.wnd->ctrl_id = id;
                obj.wnd->parent = parent;
                return uint16_t(alloc_handle(std::move(obj)));
            };
            d->hwnd = make(rd16(p + 4), 0, "#32770", d->title);
            if (!d->hwnd) return false;
            for (uint16_t id : {1, 2, 0x480}) {
                bool found = false;
                for (const auto& c : d->controls) if (c.id == id) found = true;
                if (!found) d->controls.push_back({id, 0, 0, id == 0x480 ? "edit" : "button", ""});
            }
            for (auto& c : d->controls) {
                if (c.id == 0x480) {
                    const auto str = rd32(p + 24);
                    c.label = read_cstr(win16_far_to_va(str >> 16, str), std::min(rd32(p + 28), 260u));
                }
                if (c.label.empty() && c.id == 1) c.label = d->save ? "Save" : "Open";
                if (c.label.empty() && c.id == 2) c.label = "Cancel";
                c.hwnd = make(d->hwnd, c.id, c.cls, c.label);
                if (!c.hwnd) return finish();
                get_handle(d->hwnd, HandleKind::kWindow)->wnd->children.push_back(c.hwnd);
            }
            if (send(0x110, 0, d->ofn)) return false; // WM_INITDIALOG
            return finish();
        }
    }
    if (d->last == 2) return finish();
    if (d->ended) {
        if (send(2, 0, 0)) return false;
        return finish();
    }
    if (d->last == 0x111 && !reply && d->command <= 2) {
        const auto ok = _win16_messages.find("commdlg_filenameok");
        if (d->accepted && ok != _win16_messages.end() && send(ok->second, 0, d->ofn)) return false;
        if (send(2, 0, 0)) return false;
        return finish();
    }
    if (d->last >= 0xc000 && !reply) {
        if (send(2, 0, 0)) return false;
        return finish();
    }
    for (auto& c : d->controls) {
        const auto* h = get_handle(c.hwnd, HandleKind::kWindow);
        if (h && h->wnd) c.label = h->wnd->title;
    }
    d->command = 0;
    d->accepted = win16_run_picker(machine, *d);
    if (d->hook && !_win16_dialog_error) {
        if (!d->command) d->command = d->accepted ? 1 : 2;
        uint16_t source = 0;
        for (const auto& c : d->controls) if (c.id == d->command) source = c.hwnd;
        if (send(0x111, d->command, source)) return false; // WM_COMMAND
    }
    return finish();
}

bool Win::win16_run_picker(Machine& machine, Win16FileDialog& d) {
    const auto ofn = d.ofn;
    const bool save = d.save;
    _win16_dialog_error = 0;
    auto address = [&](uint32_t ptr, uint32_t bytes) -> uint32_t {
        const uint16_t off = ptr;
        abi::x86::VmSeg seg{};
        if (!bytes || bytes > 65536u - off || !win16_lookup_seg(ptr >> 16, seg) ||
            off + bytes - 1 > seg.limit || !gptr(seg.base + off, bytes)) return 0;
        return seg.base + off;
    };
    const auto p = address(ofn, 72);
    if (!p || rd32(p) < 72) {
        _win16_dialog_error = 1; // CDERR_STRUCTSIZE
        return false;
    }
    const auto capacity = rd32(p + 28), file = address(rd32(p + 24), capacity);
    if (!file || !_window || _pic.width < 480 || _pic.height < 336) return false;
    auto string_at = [&](uint32_t ptr) {
        std::string s;
        for (unsigned i = 0; i < 260 && i < 65536u - uint16_t(ptr); ++i) {
            const auto va = address(ptr + i, 1);
            if (!va || !rd8(va)) break;
            s += char(rd8(va));
        }
        return s;
    };
    auto title = string_at(rd32(p + 44));
    if (title.empty()) title = d.title;
    if (title.empty()) title = save ? "Save As" : "Open";
    std::string ok_text = save ? "Save" : "Open", cancel_text = "Cancel";
    std::vector<const Win16FileDialog::Control*> extra;
    for (const auto& c : d.controls) {
        if (c.id == 1 && !c.label.empty()) ok_text = c.label;
        else if (c.id == 2 && !c.label.empty()) cancel_text = c.label;
        else if (c.id > 2 && (c.id < 0x400 || c.id >= 0x500) && (c.style & 0x10000000u) &&
                 (c.cls == "static" || c.cls == "button") && extra.size() < 3) extra.push_back(&c);
    }
    auto dir = string_at(rd32(p + 40));
    if (dir.empty()) dir = _win_cwd;
    auto spec = read_cstr(file, std::min(260u, capacity));
    const auto slash = spec.find_last_of("/\\");
    if (slash != std::string::npos) {
        dir = spec.substr(0, slash + 1);
        spec.erase(0, slash + 1);
    }
    if (!d.dir.empty()) dir = d.dir, spec = d.spec;
    for (const auto& c : d.controls)
        if (c.id == 0x480 && c.hwnd && c.label.find_first_of("/\\:") == std::string::npos) spec = c.label;
    const auto rp = resolve_win_path(dir);
    if (!rp.valid || (save && rp.read_only)) return false;
    struct stat directory{};
    if (save && (!win_stat(dir, directory) || !S_ISDIR(directory.st_mode))) return false;
    dir = std::string(1, rp.drive) + ":\\";
    for (const auto& part : rp.comps) dir += part + "\\";
    auto pattern = spec;
    if (pattern.find_first_of("*?") == std::string::npos) {
        const uint32_t filter = rd32(p + 8);
        const auto label = string_at(filter);
        pattern = label.empty() ? "" : string_at(filter + label.size() + 1);
    }
    if (pattern.empty() || pattern == "*.*") pattern = "*";
    std::vector<std::string> files, folders;
    int count = 0, selected = 0;
    auto refresh = [&]() {
        FindState found;
        win_find_entries(dir, "*", found);
        files.clear();
        folders.clear();
        if (dir.size() > 3) folders.push_back("..");
        for (const auto& entry : found.entries) {
            if (entry.name == "." || entry.name == ".." || entry.name.find_first_of("/\\:") != std::string::npos) continue;
            if (entry.attrs & 0x10) folders.push_back(entry.name);
            else if (wildcard_match(pattern.c_str(), entry.name.c_str())) files.push_back(entry.name);
        }
        auto less = [](const auto& a, const auto& b) { return to_lower(a) < to_lower(b); };
        std::sort(files.begin(), files.end(), less);
        std::sort(folders.begin(), folders.end(), less);
        for (int i = 0; i < 26; ++i)
            if (!_drives[i].host_dir.empty() && (!save || !_drives[i].read_only) && dir[0] != 'A' + i)
                folders.push_back(std::string(1, char('A' + i)) + ":");
        count = int(files.size() + folders.size());
        selected = 0;
        for (int i = 0; i < int(files.size()); ++i)
            if (to_lower(files[i]) == to_lower(spec)) selected = i;
    };
    refresh();
    auto folder = [&](int index) { return index >= int(files.size()) && index < count; };
    bool navigating = !save;
    std::string typed = spec.find_first_of("*?") == std::string::npos ? spec : "";
    std::string extension = string_at(rd32(p + 56));
    if (extension.empty() && pattern.size() > 2 && pattern.substr(0, 2) == "*.") extension = pattern.substr(2);
    if (extension.find_first_of("*?;/\\:") != std::string::npos) extension.clear();
    std::string chosen;
    bool confirm = false, replace_text = true;
    auto valid_name = [](const std::string& n) {
        return !n.empty() && n != "." && n != ".." && n.find_first_of("/\\:*?\"<>|") == std::string::npos;
    };
    if (_trace) fprintf(stderr, "win16: %s dialog %s%s (%d files)\n", save ? "save" : "open", dir.c_str(), pattern.c_str(), count);

    constexpr int width = 480, height = 336;
    const int rows = (save ? 8 : 10) - int(!extra.empty());
    const int left = (_pic.width - width) / 2, top = (_pic.height - height) / 2;
    std::vector<uint32_t> saved(width * height);
    auto line = [&](int y) { return _pic.pixels.data() + (top + y) * _pic.width + left; };
    for (int y = 0; y < height; ++y) std::copy_n(line(y), width, saved.data() + y * width);
    auto rect = [&](int x, int y, int w, int h, uint32_t color) {
        for (int i = 0; i < h; ++i) std::fill_n(line(y + i) + x, w, color | 0xff000000u);
    };
    auto text = [&](int x, int y, const std::string& s, uint32_t color, bool bold = false) {
        auto* bits = reinterpret_cast<uint8_t*>(_pic.pixels.data());
        if (auto* face = win16_face(false, bold))
            win16_text(*face, 17, s, left+x, top+y, left, top, left+width-12, top+height, color,
                       bits, _pic.width, _pic.height, _pic.width*4, true, nullptr, false);
        else
            gdi_draw_text_pixels(bits, _pic.width, _pic.height, _pic.width*4, 32, true, left+x, top+y,
                                 left, top, left+width-12, top+height, s, Vm::little(0xff000000u | color), 0, false, 2);
    };
    int page = 0;
    auto draw = [&]() {
        page = selected / rows * rows;
        rect(0, 0, width, height, 0x202020);
        rect(2, 2, width-4, height-4, 0xc0c0c0);
        rect(5, 5, width-10, 26, 0x000080);
        text(12, 9, title, 0xffffff, true);
        text(14, 38, dir + pattern, 0);
        rect(12, 62, 456, rows * 22 + 2, 0x404040);
        rect(13, 63, 454, rows * 22, 0xffffff);
        if (!count) text(20, 68, "No matching files", 0x606060);
        for (int i = page; i < std::min(page + rows, count); ++i) {
            const int y = 63 + (i - page) * 22;
            if (selected == i) rect(13, y, 454, 22, 0x000080);
            const auto label = folder(i) ? "[" + folders[i - files.size()] + "]" : files[i];
            text(20, y + 2, label, selected == i ? 0xffffff : 0);
        }
        if (save) {
            text(14, 254, confirm ? "Replace?" : "File name", 0);
            rect(105, 248, 363, 30, 0x404040);
            rect(106, 249, 361, 28, replace_text ? 0x000080 : 0xffffff);
            const auto tail = typed.size() > 29 ? typed.substr(typed.size() - 29) : typed;
            text(111, 254, replace_text ? tail : tail + "|", replace_text ? 0xffffff : 0);
        }
        for (int k = 0; k < int(extra.size()); ++k) {
            const auto& c = *extra[k];
            const int x = 12 + k * 152, y = 63 + rows * 22 + 2;
            if (c.cls == "button") rect(x, y, 150, 21, 0xe8e8e8);
            text(x + 3, y + 1, c.label.substr(0, 15), 0);
        }
        auto button = [&](int x, const char* label, bool enabled) {
            rect(x, 294, 100, 30, 0x404040);
            rect(x, 294, 98, 28, 0xffffff);
            rect(x+2, 296, 96, 26, 0xc0c0c0);
            text(x+16, 300, label, enabled ? 0 : 0x777777);
        };
        if (count > rows) {
            button(12, "Previous", page > 0);
            button(120, "Next", page + rows < count);
        }
        button(260, navigating && folder(selected) ? "Open" : confirm ? "Replace" : ok_text.c_str(),
               save ? (navigating && folder(selected)) || valid_name(typed) : count > 0);
        button(368, cancel_text.c_str(), true);
        present_desktop(top, top + height);
    };
    draw();
    bool accept = false, cancel = false;
    int last_click = -1;
    uint32_t clicked_at = 0;
    while (!machine.stopped() && !_quit_posted && !accept && !cancel) {
        pump_window_events();
        _media.pump(*this);
        for (size_t i = 0; i < _msg_queue.size() && !accept && !cancel;) {
            const auto m = _msg_queue[i];
            if (m.msg != 0x100 && m.msg != 0x101 && (m.msg < 0x200 || m.msg > 0x209)) { ++i; continue; }
            erase_msg_at(i);
            const int previous = selected;
            bool edit = false, pick = false;
            if (m.msg == 0x100) {
                switch (m.wparam) {
                case 13: accept = save ? (navigating && folder(selected)) || valid_name(typed) : count > 0; break;
                case 27:
                    if (confirm) { confirm = false; draw(); }
                    else cancel = true;
                    break;
                case 8: case 46:
                    if (save) {
                        if (replace_text || m.wparam == 46) typed.clear();
                        else if (!typed.empty()) typed.pop_back();
                        edit = true;
                    }
                    break;
                case 33: selected -= rows; break;
                case 34: selected += rows; break;
                case 35: selected = count - 1; break;
                case 36: selected = 0; break;
                case 38: --selected; break;
                case 40: ++selected; break;
                default:
                    if (save) {
                        const auto vk = m.wparam;
                        char c = 0;
                        if (vk >= 'A' && vk <= 'Z') c = char(_key_state[16] ? vk : vk + 32);
                        else if ((vk >= '0' && vk <= '9') || vk == ' ') c = char(vk);
                        else if (vk == 0xbd) c = _key_state[16] ? '_' : '-';
                        else if (vk == 0xbe) c = '.';
                        if (c) {
                            if (replace_text) typed.clear();
                            if (typed.size() < 255) typed += c;
                            edit = true;
                        }
                    }
                    break;
                }
            } else if (m.msg == 0x202) {
                const int x = m.pt_x - left, y = m.pt_y - top;
                if (x >= 12 && x < 12 + 152 * int(extra.size()) && y >= 65 + rows * 22 && y < 86 + rows * 22) {
                    const auto& c = *extra[(x - 12) / 152];
                    if (d.hook && c.cls == "button" && !(c.style & 0x08000000u)) {
                        d.command = c.id;
                        cancel = true;
                    }
                } else if (save && x >= 105 && x < 468 && y >= 248 && y < 278) {
                    replace_text = true;
                    navigating = false;
                    confirm = false;
                    draw();
                } else if (x >= 13 && x < 467 && y >= 63 && y < 63 + rows * 22) {
                    const int item = page + (y - 63) / 22;
                    if (item < count) {
                        accept = item == last_click && m.time - clicked_at <= 500;
                        pick = true;
                        selected = last_click = item;
                        clicked_at = m.time;
                    }
                } else if (y >= 294 && y < 324) {
                    if (x >= 368 && x < 468) cancel = true;
                    if (x >= 260 && x < 360) accept = save ? (navigating && folder(selected)) || valid_name(typed) : count > 0;
                    if (x >= 12 && x < 112 && page) selected = page - rows;
                    if (x >= 120 && x < 220 && page + rows < count) selected = page + rows;
                }
            }
            selected = std::max(0, std::min(selected, count - 1));
            if (edit || pick || selected != previous) {
                navigating = !edit;
                if (save && !edit && count && !folder(selected)) typed = files[selected];
                replace_text = !edit;
                confirm = false;
                draw();
            }
            if (accept && navigating && folder(selected)) {
                const auto& name = folders[selected - files.size()];
                const auto target = resolve_win_path((name.back() == ':' ? name : dir + name) + "\\");
                accept = false;
                if (!target.valid || (save && target.read_only)) continue;
                std::string next = std::string(1, target.drive) + ":\\";
                for (const auto& part : target.comps) next += part + "\\";
                struct stat st{};
                if (!win_stat(next, st) || !S_ISDIR(st.st_mode)) continue;
                dir = next;
                refresh();
                last_click = -1;
                navigating = !save;
                confirm = false;
                draw();
            }
            if (save && accept) {
                chosen = typed;
                if (!extension.empty() && chosen.find('.') == std::string::npos) chosen += "." + extension;
                struct stat st{};
                const bool exists = win_stat(dir + chosen, st);
                if (!valid_name(chosen) || (exists && !S_ISREG(st.st_mode))) accept = false;
                else if (exists && !confirm) {
                    confirm = true;
                    accept = false;
                    draw();
                }
            }
        }
        if (!accept && !cancel) {
            timespec wait{0, 8'000'000L};
            nanosleep(&wait, nullptr);
        }
    }
    for (int y = 0; y < height; ++y) std::copy_n(saved.data() + y * width, width, line(y));
    present_desktop(top, top + height);
    d.dir = dir;
    d.spec = save ? typed : accept ? files[selected] : spec;
    for (const auto& c : d.controls) {
        if (c.id != 0x480) continue;
        auto* edit = get_handle(c.hwnd, HandleKind::kWindow);
        if (edit && edit->wnd) edit->wnd->title = d.spec;
    }
    if (!accept) return false;
    const auto& name = save ? chosen : files[selected];
    const auto path = dir + name;
    if (path.size() >= capacity) {
        _win16_dialog_error = 0x3003; // FNERR_BUFFERTOOSMALL
        if (capacity >= 2) wr16(file, path.size() + 1);
        return false;
    }
    write_cstr(file, capacity, path);
    const auto title_cap = rd32(p + 36);
    if (const auto out = address(rd32(p + 32), title_cap)) write_cstr(out, title_cap, name);
    wr16(p + 52, dir.size());
    const auto dot = name.rfind('.');
    wr16(p + 54, dot == std::string::npos ? 0 : dir.size() + dot + 1);
    if (_trace) fprintf(stderr, "win16: selected %s\n", path.c_str());
    return true;
}

bool Win::win16_dispatch(Machine& machine, abi::x86::VmRegs& regs, uint32_t w16_id) {
    if (w16_id >= _win16_thunks.size()) {
        fprintf(stderr, "vrtl[win16]: invalid thunk id %u\n", w16_id);
        machine.stop(Machine::Stop::kError);
        return false;
    }
    // LoadLibrary and GetProcAddress may grow the thunk table during dispatch.
    const Win16Thunk tk = _win16_thunks[w16_id];
    const uint32_t sp_va = static_cast<uint32_t>(regs.ss.base) + (static_cast<uint32_t>(regs.rsp) & 0xFFFFu) + 4u;
    W16Args a{*this, sp_va + tk.arg_bytes};

    if (_trace >= 2u) {
        fprintf(stderr, "vrtl[win16]: %s#%u (args=%uB) SP=%04x\n",
                tk.mod.c_str(), tk.ord, tk.arg_bytes, static_cast<uint32_t>(regs.rsp & 0xFFFFu));
    }

    if (tk.mod == "user" && (tk.ord == 50 || tk.ord == 108 || tk.ord == 109)) win16_poll_peers();
    if (!_win16_children.empty() && tk.mod == "user" && (tk.ord == 108 || tk.ord == 109)) {
        for (auto it = _win16_children.begin(); it != _win16_children.end();) {
            if (waitpid(*it, nullptr, WNOHANG) != 0) it = _win16_children.erase(it);
            else ++it;
        }
    }
    auto dlg_item = [&](uint16_t parent, uint16_t id) -> uint16_t {
        const auto* dlg = get_handle(parent, HandleKind::kWindow);
        if (!dlg || !dlg->wnd) return 0;
        for (auto h : dlg->wnd->children) {
            const auto* child = get_handle(h, HandleKind::kWindow);
            if (child && child->wnd && child->wnd->parent == parent && child->wnd->ctrl_id == id) return h;
        }
        return 0;
    };
    auto file_handle = [&](uint16_t h) -> uint32_t { return h < 256 ? _win16_dos_files[h] : h; };
    bool custom_regs = false;
    uint32_t ret = 0;
    const size_t cb_before = _win16_cb_frames.size();
    auto track_indices = [&](const GdiBitmap& src, int dx, int dy, int dw, int dh, int sx, int sy, int sw, int sh) {
        if (!_win16_animated || dw <= 0 || dh <= 0 || sw <= 0 || sh <= 0) return;
        const auto* palette = get_handle(_win16_realized, HandleKind::kPalette);
        if (!palette || !_pic.width || _pic.pixels.size() != size_t(_pic.width) * _pic.height) return;
        if (_win16_indices.size() != _pic.pixels.size() || _win16_index_width != _pic.width) {
            _win16_index_width = _pic.width;
            _win16_indices.assign(_pic.pixels.size(), 256);
        }
        const auto* bits = src.bpp == 8 && !src.mono && !src.movie_overlay ? gptr(src.bits_va, src.pitch * src.height) : nullptr;
        bool dirty = false;
        for (int y = std::max(0, dy); y < std::min(int(_pic.height), dy + dh); ++y) {
            const int v = sy + int(int64_t(y - dy) * sh / dh);
            if (v < 0 || v >= int(src.height)) continue;
            const unsigned row = src.top_down ? v : src.height - 1 - v;
            for (int x = std::max(0, dx); x < std::min(int(_pic.width), dx + dw); ++x) {
                const int u = sx + int(int64_t(x - dx) * sw / dw);
                if (u < 0 || u >= int(src.width)) continue;
                const unsigned pos = y * _pic.width + x;
                _win16_indices[pos] = 256;
                if (!bits) continue;
                const unsigned i = bits[row * src.pitch + u];
                if (i >= palette->palette_entries.size() || !(palette->palette_entries[i] & 0x01000000)) continue;
                auto& pixel = _pic.pixels[pos];
                const auto rgb = pixel & 0xffffff;
                if (rgb != _win16_initial_rgb[i] && rgb != _gdi_palette[i]) continue;
                _win16_indices[pos] = i;
                if (rgb != _gdi_palette[i]) {
                    pixel = 0xff000000u | _gdi_palette[i];
                    dirty = true;
                }
            }
        }
        if (dirty) present_pic_band(std::max(0, dy), std::min(int(_pic.height), dy + dh));
    };
    auto selected_face = [](const HandleObj* font) {
        if (font && font->font_face) return font->font_face.get();
        return win16_face(font && font->flag0, font && font->aux2 >= 600, font && font->flag1);
    };

    auto draw_run = [&](const HandleObj& dc, Win16Face* face, int fh, int scale, const std::string& text, int x, int y,
                        int l, int t, int r, int b, bool opaque) {
        auto* bm = get_handle(dc.aux1, HandleKind::kBitmap);
        auto* d = bm ? bm->dib.get() : nullptr;
        if (d && d->bpp != 8 && d->bpp != 32) return false;
        if (!d && _pic.pixels.size() != size_t(_pic.width) * _pic.height) return false;
        const int width = d ? d->width : _pic.width, height = d ? d->height : _pic.height;
        const int pitch = d ? d->pitch : width * 4;
        const bool top_down = !d || d->top_down, indexed = d && d->bpp == 8;
        auto* bits = d ? gptr(d->bits_va, pitch * height) : reinterpret_cast<uint8_t*>(_pic.pixels.data());
        if (!bits) return false;
        if (!d) {
            int32_t ox, oy;
            wnd_screen_origin(dc.aux0, ox, oy);
            x += ox; l += ox; r += ox;
            y += oy; t += oy; b += oy;
        }
        const auto fg = 0xff000000u | swap_red_blue(dc.text_color);
        const auto bg = 0xff000000u | swap_red_blue(dc.bk_color);
        const auto order = [&](uint32_t c) { return d ? Vm::little(c) : c; }; // pixels of the guest's bitmaps are its own
        const auto bg_pixel = indexed ? nearest_rgb(d->palette, 256, bg) : bg;
        if (!face) {
            const auto fg_pixel = indexed ? nearest_rgb(d->palette, 256, fg) : fg;
            gdi_draw_text_pixels(bits, width, height, pitch, indexed ? 8 : 32, top_down, x, y, l, t, r, b, text,
                                 d ? fg_pixel : Vm::little(fg_pixel), d ? bg_pixel : Vm::little(bg_pixel), opaque, scale);
            return true;
        }
        if (opaque) {
            const int left = std::max(x, 0), right = std::min(width, x + face->measure(text, fh));
            for (int i = std::max(y, 0); i < std::min(height, y + fh) && left < right; ++i) {
                auto* row = bits + (top_down ? i : height - i - 1) * pitch;
                if (indexed) memset(row + left, bg_pixel, right - left);
                else {
                    auto* scan = reinterpret_cast<uint32_t*>(row);
                    std::fill(scan + left, scan + right, order(bg_pixel));
                }
            }
        }
        win16_text(*face, fh, text, x, y, l, t, r, b, fg, bits, width, height, pitch, top_down, indexed ? d->palette : nullptr, d != nullptr);
        return true;
    };

    auto set_ret = [&](uint32_t v) {
        regs.rax = (regs.rax & ~0xFFFFull) | (v & 0xFFFFu);
        regs.rdx = (regs.rdx & ~0xFFFFull) | ((v >> 16) & 0xFFFFu);
    };

    auto free_win16_segs = [&](uint16_t first_sel, uint32_t count) {
        const uint16_t first_slot = first_sel >> 3;
        if (first_slot < 8u) return;
        // Keep freed slots loadable with a zero-range expand-down descriptor so
        // guest code restoring a saved ES (including continuation selectors) does not #GP.
        const uint64_t empty = _hw_vmx_svm ? make_desc16(0, 0xffffu, 0x94u)
                             : _hw_user32  ? make_desc16(0, 0xffffu, 0xf4u)
                                           : 0ull;
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t slot = first_slot + i;
            const size_t idx = slot - 8u;
            if (idx >= _win16_segs.size()) break;
            if (_hw_vmx_svm)
                Vm::store(_base + _win16_gdt_va + slot * 8u, empty);
            else if (_hw_user32)
                (void)_vm.set_ldt(slot, 1u, &empty);
            _win16_segs[idx] = {};
        }
    };

    auto alloc_win16_seg_run = [&](uint32_t base, uint32_t size, uint32_t count) -> uint16_t {
        if (!count || !size) return 0u;
        const uint32_t max_slots = _hw_user32 ? 127u : 8192u;
        uint32_t start_slot = _win16_next_slot;
        uint32_t run = 0;
        bool found_run = false;
        for (size_t i = 0; i < _win16_segs.size(); ++i) {
            if (!_win16_segs[i].sel) {
                if (++run == count) {
                    start_slot = static_cast<uint32_t>(8u + i + 1u - count);
                    found_run = true;
                    break;
                }
            } else {
                run = 0;
            }
        }
        if (!found_run) start_slot = static_cast<uint32_t>(_win16_next_slot - run);
        if (count > max_slots || start_slot > max_slots - count) return 0u;
        const uint16_t dpl = _hw_user32 ? 0x60u : 0u;
        const uint16_t attrib = static_cast<uint16_t>(hw::kSegData16 | dpl);
        const uint16_t first_sel = _hw_vmx_svm ? static_cast<uint16_t>(start_slot << 3)
                                               : static_cast<uint16_t>((start_slot << 3) | 7u);
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t slot = start_slot + i;
            const uint16_t sel = _hw_vmx_svm ? static_cast<uint16_t>(slot << 3)
                                             : static_cast<uint16_t>((slot << 3) | 7u);
            const uint32_t seg_base = base + i * 65536u;
            const uint32_t rem = size - i * 65536u;
            const uint32_t lim = std::min(std::max(65535u, rem - 1u), 0xfffffu);
            const uint64_t desc = make_desc16(seg_base, lim, attrib);
            if (_hw_vmx_svm) {
                Vm::store(_base + _win16_gdt_va + slot * 8u, desc);
            } else if (_hw_user32) {
                if (!_vm.set_ldt(slot, 1u, &desc)) {
                    free_win16_segs(first_sel, i);
                    return 0u;
                }
            }
            if (slot == _win16_next_slot) {
                ++_win16_next_slot;
                _win16_segs.push_back({sel, seg_base, lim, attrib});
            } else {
                _win16_segs[slot - 8u] = {sel, seg_base, lim, attrib};
            }
        }
        return first_sel;
    };

    auto fire_mm_timer = [&]() {
        if (_in_mm_timer || _mm_timers.empty()) return false;
        const uint32_t now = tick_ms();
        for (size_t i = 0; i < _mm_timers.size(); ++i) {
            const auto mt = _mm_timers[i];
            if (static_cast<int32_t>(now - mt.next_fire_ms) < 0) continue;
            win16_invoke_wndproc(regs, mt.callback_va, 0, 0, 0, 0, true, &mt);
            if (_win16_cb_frames.size() == cb_before) return false;
            _in_mm_timer = true;
            if (mt.flags & 1u)
                _mm_timers[i].next_fire_ms = now + mt.interval_ms;
            else
                _mm_timers.erase(_mm_timers.begin() + i);
            if (_trace) fprintf(stderr, "win16: fired timer %u\n", mt.id);
            return true;
        }
        return false;
    };

    // Windows with WS_CLIPSIBLINGS share the desktop bitmap. Subtract visible
    // siblings above the destination, preserving the source offset of each piece.
    auto blit_visible = [&](uint32_t hwnd, int x, int y, int w, int h, auto draw) {
        if (w <= 0 || h <= 0) return;
        const auto* obj = get_handle(hwnd, HandleKind::kWindow);
        const auto* win = obj ? obj->wnd.get() : nullptr;
        const auto* parent = win && (win->style & 0x04000000u) ? get_handle(win->parent, HandleKind::kWindow) : nullptr;
        if (!parent || !parent->wnd) {
            draw(0, 0, w, h);
            return;
        }
        struct Rect { int l, t, r, b; };
        std::vector<Rect> pieces;
        bool above = false;
        for (auto c : parent->wnd->children) {
            if (c == hwnd) {
                above = true;
                continue;
            }
            if (!above) continue;
            const auto* sibling = get_handle(c, HandleKind::kWindow);
            if (!sibling || !sibling->wnd) continue;
            const auto& other = *sibling->wnd;
            if (!other.visible || other.parent != win->parent || !(other.style & 0x40000000u)) continue;
            const int l = other.x - win->x - x, t = other.y - win->y - y;
            const int r = l + other.w, b = t + other.h;
            if (l >= w || t >= h || r <= 0 || b <= 0 || l >= r || t >= b) continue;
            if (l <= 0 && t <= 0 && r >= w && b >= h) return;
            if (pieces.empty()) pieces.push_back({0, 0, w, h});
            for (size_t i = pieces.size(); i-- > 0;) {
                const auto p = pieces[i];
                if (p.r <= l || p.b <= t || p.l >= r || p.t >= b) continue;
                pieces[i] = pieces.back();
                pieces.pop_back();
                if (p.t < t) pieces.push_back({p.l, p.t, p.r, t});
                if (p.b > b) pieces.push_back({p.l, b, p.r, p.b});
                if (p.l < l) pieces.push_back({p.l, std::max(p.t, t), l, std::min(p.b, b)});
                if (p.r > r) pieces.push_back({r, std::max(p.t, t), p.r, std::min(p.b, b)});
            }
            if (pieces.empty()) return;
        }
        if (pieces.empty()) draw(0, 0, w, h);
        for (auto p : pieces) draw(p.l, p.t, p.r - p.l, p.b - p.t);
    };

    if (tk.mod == "fault") {
        if (_trace) {
            // A 16-bit interrupt gate saves IP, CS and FLAGS. Some exceptions
            // also push an error code above the return address.
            const bool error = tk.ord == 8 || (tk.ord >= 10 && tk.ord <= 14) || tk.ord == 17 || tk.ord == 21;
            const uint32_t frame = sp_va - 4u + (error ? 2u : 0u);
            const uint16_t ip = rd16(frame), cs = rd16(frame + 2);
            fprintf(stderr, "vrtl[win16]: unhandled interrupt %u at %04x:%04x", tk.ord, cs, ip);
            if (error) fprintf(stderr, " error=%04x", rd16(sp_va - 4u));
            fprintf(stderr, " SS:SP=%04x:%04x DS=%04x ES=%04x ES.limit=%x"
                            " SI=%04x DI=%04x BP=%04x BX=%04x CX=%04x DX=%04x",
                    regs.ss.selector, uint16_t(regs.rsp), regs.ds.selector, regs.es.selector, regs.es.limit,
                    uint16_t(regs.rsi), uint16_t(regs.rdi), uint16_t(regs.rbp), uint16_t(regs.rbx),
                    uint16_t(regs.rcx), uint16_t(regs.rdx));
            for (unsigned i = 0; i < 15 && ip + i <= 0xffff; ++i) {
                const auto va = win16_far_to_va(cs, ip + i);
                if (!va) break;
                fprintf(stderr, "%s%02x", i ? " " : " code=", rd8(va));
            }
            fprintf(stderr, "\n");
        }
        machine.stop(Machine::Stop::kError);
        return false;
    }
    auto segment = [&](uint16_t sel) -> Win16Seg* {
        const size_t index = (sel >> 3) - 8u;
        return index < _win16_segs.size() && _win16_segs[index].sel == sel ? &_win16_segs[index] : nullptr;
    };
    uint32_t largest = 0, available = 0;
    if ((tk.mod == "kernel" && (tk.ord == 25 || tk.ord == 169)) || tk.mod == "toolhelp") {
        largest = available = _arena_size - std::min<uint64_t>(_arena_size, _next_vm_va);
        for (const auto& block : _vm_blocks) {
            if (!block.free) continue;
            largest = std::max(largest, block.size);
            available += block.size;
        }
    }
    const bool int21 = tk.mod == "dos";
    if (int21 || tk.mod == "kernel") {
        switch (int21 ? 102u : tk.ord) {
        case 1: // FatalExit
        case 137: { // FatalAppExit
            if (tk.ord == 137) {
                (void)a.u16();
                fprintf(stderr, "vrtl[win16]: %s\n", read_cstr(a.far_va(), 1024).c_str());
            }
            _exit_code = 1;
            machine.stop(Machine::Stop::kError);
            break;
        }
        case 3: ret = 0x00060a03u; break; // Windows 3.10, DOS 6.0
        case 4: { // LocalInit(selector, first, last), or size at end of segment
            uint16_t sel = a.u16();
            if (!sel) sel = regs.ds.selector;
            uint32_t first = a.u16(), end = a.u16();
            abi::x86::VmSeg seg{};
            if (!win16_lookup_seg(sel, seg) || (seg.attrib & 8u)) break;
            const uint32_t limit = std::min(65536u, seg.limit + 1u);
            if (!first) {
                if (end > limit) break;
                first = limit - end;
                end = limit;
            } else ++end;
            first = (std::max(16u, first) + 3u) & ~3u;
            if (first >= end || end > limit) break;
            _win16_heaps[sel] = {first, end, {}};
            ret = 1;
            break;
        }
        case 5: case 6: case 7: case 8: case 9: case 10: {
            const uint16_t param = a.u16();
            if (tk.ord == 7) ret = param;
            const auto it = _win16_heaps.find(regs.ds.selector);
            if (it == _win16_heaps.end()) break;
            auto& heap = it->second;
            auto& blocks = heap.blocks;
            if (tk.ord == 5) { // LocalAlloc. Movable handles address a separate offset word.
                const uint32_t size = (std::max(1u, unsigned(a.u16())) + 3u) & ~3u;
                const bool movable = param & 2;
                const uint32_t need = size + (movable ? 4 : 0);
                uint32_t start = heap.first;
                auto pos = blocks.begin();
                while (pos != blocks.end() && start + need > pos->start) {
                    start = pos->end;
                    ++pos;
                }
                if (start + need > heap.end || !gptr(regs.ds.base + start, need)) break;
                const uint16_t offset = start + (movable ? 4 : 0);
                const uint16_t handle = start + (movable ? 2 : 0);
                if (movable) wr16(regs.ds.base + handle, offset);
                if (param & 0x40) memset(_base + regs.ds.base + offset, 0, size);
                blocks.insert(pos, LocalBlock{start, start + need, handle, 0});
                ret = handle;
                break;
            }
            for (auto pos = blocks.begin(); pos != blocks.end(); ++pos) {
                if (pos->handle != param) continue;
                const auto start = pos->start + ((param & 2) ? 4 : 0);
                if (tk.ord == 10) ret = pos->end - start;
                else if (tk.ord == 6) {
                    const unsigned bytes = a.u16(), flags = a.u16();
                    const unsigned end = start + ((bytes+3u) & ~3u);
                    const auto next = pos+1;
                    if (!bytes || end > (next == blocks.end() ? heap.end : next->start)) break;
                    if ((flags & 0x40) && end > pos->end) memset(_base+regs.ds.base+pos->end, 0, end-pos->end);
                    pos->end = end;
                    ret = param;
                } else if (tk.ord == 7) {
                    blocks.erase(pos);
                    ret = 0;
                } else if (tk.ord == 8) {
                    if ((param & 2) && pos->locks < 255) ++pos->locks;
                    ret = pos->start + ((param & 2) ? 4 : 0);
                } else if (pos->locks) ret = --pos->locks != 0;
                break;
            }
            break;
        }
        case 23: case 24: case 191: case 192: {
            uint16_t h = a.u16();
            if (h == 0xffff) h = regs.ds.selector;
            auto* seg = segment(h);
            if (!seg) break;
            auto& count = tk.ord >= 191 ? seg->page_locks : seg->locks;
            if (tk.ord == 23 || tk.ord == 191) {
                if (count < 65535) ++count;
            } else if (count) --count;
            ret = tk.ord >= 191 ? count : h;
            break;
        }
        case 22: {
            auto* seg = segment(a.u16());
            ret = seg ? std::min<unsigned>(255, seg->locks) : 0x8000;
            break;
        }
        case 47: { // GetModuleHandle
            auto ptr = a.u32();
            if (!(ptr >> 16)) {
                if (!ptr) ret = _win16_dgroup_sel;
                else if (_win16_usage.count(ptr)) ret = ptr;
                break;
            }
            auto name = to_lower(read_cstr(win16_far_to_va(ptr >> 16, ptr), 256));
            auto stem = [](std::string value) {
                value = value.substr(value.find_last_of("\\/") + 1);
                return to_lower(value.substr(0, value.find_last_of('.')));
            };
            if (stem(name) == "mmsystem" && _win16_usage.count(0x7f02)) ret = 0x7f02;
            else if (stem(name) == "wing" && _win16_usage.count(0x7f01)) ret = 0x7f01;
            else if (stem(name) == stem(_exe_path)) ret = _win16_dgroup_sel;
            else for (const auto& lib : _win16_libraries) if (stem(name) == stem(lib.first)) ret = lib.second;
            break;
        }
        case 55: case 56: { // Catch / Throw, nine-word CATCHBUF
            const auto ptr = a.far_va();
            if (!ptr || !gptr(ptr, 18)) break;
            if (tk.ord == 55) {
                wr16(ptr, regs.rsp+8); wr16(ptr+2, regs.rbp);
                wr16(ptr+4, regs.rsi); wr16(ptr+6, regs.rdi);
                wr16(ptr+8, regs.ds.selector); wr16(ptr+10, regs.ss.selector);
                wr16(ptr+12, rd16(sp_va-4)); wr16(ptr+14, rd16(sp_va-2));
                wr16(ptr+16, _win16_cb_frames.size());
            } else {
                abi::x86::VmSeg cs{}, ds{}, ss{};
                const uint16_t target_ip = rd16(ptr+12);
                const uint16_t target_cb = rd16(ptr+16);
                if (!win16_lookup_seg(rd16(ptr+14), cs) || !(cs.attrib & 8) || target_ip > cs.limit ||
                    !win16_lookup_seg(rd16(ptr+8), ds) || !win16_lookup_seg(rd16(ptr+10), ss) ||
                    (ss.attrib & 8) || target_cb > _win16_cb_frames.size()) break;
                regs.rsp = rd16(ptr); regs.rbp = rd16(ptr+2);
                regs.rsi = rd16(ptr+4); regs.rdi = rd16(ptr+6);
                regs.cs = cs; regs.ss = ss; regs.ds = ds; regs.rip = target_ip;
                _win16_cb_frames.resize(target_cb);
                set_ret(a.u16());
                custom_regs = true;
            }
            break;
        }
        case 65: {
            (void)a.u16();
            const auto index = a.u16();
            if (index && index <= _win16_rsrcs.size()) ret = _win16_rsrcs[index-1].size;
            break;
        }
        case 199: ret = std::min<unsigned>(a.u16(), 255); break;
        case 353: {
            const auto dst = a.u32(), src = a.far_va();
            const auto n = a.s16();
            const auto va = win16_far_to_va(dst >> 16, dst);
            if (n > 0 && va && src && gptr(va,n)) {
                write_cstr(va, n, read_cstr(src, n));
                ret = dst;
            }
            break;
        }
        case 25: ret = largest; break; // GlobalCompact
        case 36: ret = (uint32_t{_win16_psp_sel} << 16) | _win16_psp_sel; break;
        case 48: { // GetModuleUsage
            const auto it = _win16_usage.find(a.u16());
            if (it != _win16_usage.end()) ret = it->second;
            break;
        }
        case 52: { // FreeProcInstance
            const auto it = _win16_instances.find(a.u32());
            if (it != _win16_instances.end() && !--it->second) _win16_instances.erase(it);
            break;
        }
        case 96: { // FreeLibrary
            const uint16_t h = a.u16();
            auto it = _win16_usage.find(h);
            if (it == _win16_usage.end() || h == _win16_dgroup_sel || !it->second) break;
            if (--it->second) break;
            _win16_usage.erase(it);
            for (auto lib = _win16_libraries.begin(); lib != _win16_libraries.end(); ++lib)
                if (lib->second == h) { _win16_libraries.erase(lib); break; }
            const auto prefix = std::to_string(h) + ":";
            for (auto e = _win16_exports.begin(); e != _win16_exports.end();) {
                if (!e->first.compare(0, prefix.size(), prefix)) e = _win16_exports.erase(e);
                else ++e;
            }
            for (auto& res : _win16_rsrcs) {
                if (res.module != h) continue;
                for (size_t i = 1; i < _handles.size(); ++i) {
                    const auto& obj = _handles[i];
                    if ((obj.kind == HandleKind::kIcon || obj.kind == HandleKind::kCursor) && obj.aux0 == res.va) {
                        const auto handle = 256 + 4*i;
                        if (_win16_cursor == handle) {
                            _win16_cursor = 0;
                            _win16_cursor_explicit = false;
                            _win16_cursor_window = 0;
                        }
                        close_handle(handle);
                    }
                }
                if (res.sel) free_win16_segs(res.sel, 1);
                vm_free(res.va);
                res = {};
            }
            while (!_win16_rsrcs.empty() && !_win16_rsrcs.back().va) _win16_rsrcs.pop_back();
            for (auto& seg : _win16_segs) {
                if (seg.owner != h) continue;
                _win16_heaps.erase(seg.sel);
                if (_win16_idt) for (unsigned i = 0; i < 2; ++i) {
                    const auto gate = _win16_idt + (i ? 0x3e : 16)*8;
                    if (rd16(gate+2) == seg.sel) wr32(gate, _win16_fp_default[i]);
                }
                invalidate_jit(seg.base, seg.limit+1);
                vm_free(seg.base);
                free_win16_segs(seg.sel, 1);
            }
            break;
        }
        case 107: ret = _win16_error_mode; _win16_error_mode = a.u16(); break;
        case 115: fprintf(stderr, "%s", read_cstr(a.far_va(), 4096).c_str()); break;
        case 166: { // WinExec. Launch only guest Windows or DOS MZ images through vrtl.
            const auto cmd = read_cstr(a.far_va(), 512);
            const auto show = a.u16();
            if (_trace) fprintf(stderr, "WinExec %s\n", cmd.c_str());
            ret = 2; // file not found
            auto begin = cmd.find_first_not_of(" \t");
            if (begin == std::string::npos) break;
            const bool quoted = cmd[begin] == '"';
            if (quoted) ++begin;
            const auto end = cmd.find_first_of(quoted ? "\"" : " \t", begin);
            std::string name = cmd.substr(begin, end - begin);
            if (name.find('.') == std::string::npos) name += ".exe";
            struct stat st{};
            if (!win_stat(name, st) || !S_ISREG(st.st_mode)) break;
            const auto path = translate_path(name);
            ret = 11; // invalid executable
            if (path.empty() || path.front() == '-') break;
            if (!is_ne16(path.c_str()) && !is_pe32(path.c_str())) {
                const int fd = win_open(name, O_RDONLY, 0, false);
                if (fd < 0) break;
                char magic[2]{};
                const auto n = read(fd, magic, 2);
                close(fd);
                if (n != 2 || magic[0] != 'M' || magic[1] != 'Z') break;
            }
            int pc[2] = {-1, -1}, cp[2] = {-1, -1};
            const bool link = is_ne16(path.c_str()) && !pipe2(pc, O_NONBLOCK | O_CLOEXEC) && !pipe2(cp, O_NONBLOCK | O_CLOEXEC);
            const Win16Link helper{pc[0], cp[1], !show};
            Child child;
            ret = start_process(link ? name : "", cmd.substr(begin - quoted), _env, _win_cwd, _std, false, child,
                                (show || link) && _allow_window ? "window" : "none", link ? &helper : nullptr);
            if (pc[0] >= 0) close(pc[0]);
            if (cp[1] >= 0) close(cp[1]);
            if (!ret && link) {
                const uint16_t owner = _active_hwnd ? _active_hwnd : _main_hwnd;
                _win16_peers.push_back({cp[0], pc[1], false, 0, owner, {}, {}});
                win16_poll_peers();
            } else {
                if (pc[1] >= 0) close(pc[1]);
                if (cp[0] >= 0) close(cp[0]);
            }
            if (!ret) _win16_children.push_back(static_cast<int>(child.pid)), ret = 33;
            else if (ret > 31u) ret = 3u; // WinExec errors are <= 31 (3: ERROR_PATH_NOT_FOUND)
            break;
        }
        case 169: ret = available; break;
        case 203: // DebugBreak without an attached debugger
            fprintf(stderr, "vrtl[win16]: DebugBreak at %04x:%04x\n", rd16(sp_va - 2), rd16(sp_va - 4));
            machine.stop(Machine::Stop::kError);
            break;
        case 346: { // IsBadHugeReadPtr
            uint16_t sel, off;
            a.far_raw(sel, off);
            uint32_t left = a.u32();
            while (left) {
                const auto* seg = segment(sel);
                const uint32_t n = std::min(left, 65536u - off);
                if (!seg || off + n - 1u > seg->limit || !gptr(seg->base + off, n)) break;
                left -= n;
                if (!left || sel > 0xfff7 || !segment(sel + 8) || segment(sel + 8)->base != seg->base + 65536u) break;
                sel += 8;
                off = 0;
            }
            ret = left != 0;
            break;
        }
        case 15: case 16: { // GlobalAlloc / GlobalReAlloc
            const uint16_t arg = a.u16();
            uint32_t size = a.u32();
            Win16Seg old{};
            if (tk.ord == 16) {
                const uint16_t flags = a.u16();
                const auto* seg = segment(arg);
                if (!seg || !seg->global_size) break;
                old = *seg;
                if (flags & 0x80) { ret = arg; break; } // GMEM_MODIFY
                if (size && size <= (old.global_size + 65535u) / 65536u * 65536u &&
                    (_win16_full_segments || old.global_size > 65536 || size <= old.global_size)) {
                    if (size > old.global_size && (flags & 0x40))
                        memset(_base + old.base + old.global_size, 0, size - old.global_size);
                    const uint32_t slots = (size + 65535u) / 65536u;
                    free_win16_segs(arg + slots * 8u, (old.global_size + 65535u) / 65536u - slots);
                    for (uint32_t i = 0; i < slots; ++i) {
                        auto* s = segment(static_cast<uint16_t>(arg + i * 8u));
                        if (!s) break;
                        const uint32_t rem = size - i * 65536u;
                        const uint32_t lim = (slots == 1 && !_win16_full_segments)
                                                 ? (size - 1u)
                                                 : std::min(std::max(65535u, rem - 1u), 0xfffffu);
                        s->limit = lim;
                        const uint32_t slot = static_cast<uint32_t>(s->sel) >> 3;
                        const uint64_t desc = make_desc16(s->base, lim, s->attrib);
                        if (_hw_vmx_svm) memcpy(_base + _win16_gdt_va + slot * 8u, &desc, 8u);
                        else if (_hw_user32) (void)_vm.set_ldt(slot, 1u, &desc);
                    }
                    segment(arg)->global_size = size;
                    ret = arg;
                    break;
                }
                if (old.page_locks || old.locks || !(flags & 2)) break;
            }
            if (!size) size = 1;
            if (size > _arena_size || size > 8192u * 65536u) break;
            const uint32_t count = (size + 65535u) / 65536u;
            // Some games index past the start of a map with wrapped 16-bit
            // offsets. By default give each selector its own
            // zero-filled backing, keeping GlobalSize at the requested size.
            const uint32_t capacity = count == 1 && !_win16_full_segments ? size : count * 65536u;
            const uint32_t va = vm_alloc(0, capacity);
            if (!va) break;
            const uint16_t sel = count == 1 ? win16_alloc_seg(va, capacity - 1u, false)
                                            : alloc_win16_seg_run(va, size, count);
            if (!sel) {
                vm_free(va);
                break;
            }
            if (old.sel) {
                memcpy(_base + va, _base + old.base, std::min(old.global_size, size));
                free_win16_segs(arg, (old.global_size + 65535u) / 65536u);
                _win16_heaps.erase(arg);
                vm_free(old.base);
            }
            _win16_segs[(sel >> 3) - 8u].global_size = size;
            ret = sel;
            break;
        }
        case 17:
        case 18:
        case 19:
        case 20:
        case 21: {
            const uint16_t handle = a.u16();
            if (tk.ord == 17) ret = handle;
            for (Win16Seg& seg : _win16_segs) {
                if (!seg.global_size || seg.sel != handle) continue;
                if (tk.ord == 17) { // GlobalFree
                    const uint16_t slot = handle >> 3;
                    // Guest code can restore a saved ES after GlobalFree. A 16-bit expand-down
                    // segment with limit 0xffff is loadable but has no accessible offsets.
                    const uint64_t empty = _hw_vmx_svm ? make_desc16(0, 0xffffu, 0x94u)
                                         : _hw_user32  ? make_desc16(0, 0xffffu, 0xf4u)
                                                       : 0ull;
                    if (_hw_vmx_svm)
                        Vm::store(_base + _win16_gdt_va + slot * 8u, empty);
                    else if (_hw_user32 && !_vm.set_ldt(slot, 1u, &empty))
                        break;
                    const uint32_t count = (seg.global_size + 65535u) / 65536u;
                    if (count > 1) free_win16_segs(handle + 8u, count - 1u);
                    _win16_heaps.erase(handle);
                    vm_free(seg.base);
                    seg = {};
                    ret = 0;
                } else if (tk.ord == 18) { // GlobalLock
                    if (seg.locks < 0xFFFFu) ++seg.locks;
                    ret = uint32_t{handle} << 16;
                } else if (tk.ord == 19) { // GlobalUnlock
                    if (seg.locks) --seg.locks;
                    ret = seg.locks != 0;
                } else if (tk.ord == 20)
                    ret = seg.global_size; // GlobalSize
                else
                    ret = (uint32_t{handle} << 16) | handle; // GlobalHandle
                break;
            }
            break;
        }
        case 49: { // GetModuleFileName
            const uint16_t module = a.u16();
            const uint32_t dst = a.far_va();
            const uint16_t cap = a.u16();
            if (!module || module == _win16_dgroup_sel) ret = write_cstr(dst, cap, _win16_program);
            else for (const auto& lib : _win16_libraries)
                if (lib.second == module) ret = write_cstr(dst, cap, lib.first);
            break;
        }
        case 74:
        case 85: {
            const uint32_t path = a.far_va();
            const uint32_t info = tk.ord == 74 ? a.far_va() : 0;
            const uint16_t mode = a.u16();
            const std::string name = read_cstr((mode & 0x8000u) && info ? info + 8u : path, 128u);
            ret = 0xFFFFu;
            if (name.empty() || name.size() >= 128u || (mode & 0x200u)) break;
            if (info && gptr(info, 136u)) {
                wr32(info, 0x188u);
                wr32(info + 4u, 0);
                write_cstr(info + 8u, 128u, name);
            }
            if (mode & 0x100u) {
                ret = 0;
                break;
            }
            if (tk.ord == 74 && (mode & 0x4000u)) { // OF_EXIST
                struct stat st{};
                if (win_stat(name, st) && S_ISREG(st.st_mode)) ret = 1;
                else if (info) wr16(info + 2u, 2u);
                break;
            }
            const bool create = tk.ord == 74 && (mode & 0x1000u) != 0u;
            const uint32_t access = create ? 0xC0000000u
                                           : ((mode & 3u) == 0 ? 0x80000000u : (mode & 3u) == 1 ? 0x40000000u : 0xc0000000u);
            // Older runtimes probe the system DLL with _lopen before using LoadLibrary.
            if (access == 0x80000000u && to_lower(name) == "c:\\windows\\system\\mmsystem.dll") {
                HandleObj module;
                module.kind = HandleKind::kFile;
                module.str0 = name;
                ret = alloc_handle(std::move(module));
                if (!ret) ret = 0xffff;
                break;
            }
            ret = open_file(name, access, create ? 2u : 3u);
            if (_trace) fprintf(stderr, "OpenFile %s %x = %x\n", name.c_str(), mode, ret);
            if (ret == 0xFFFFFFFFu) {
                if (info) wr16(info + 2u, 2u);
            }
            break;
        }
        case 81: {
            auto h = a.u16();
            ret = get_handle(file_handle(h), HandleKind::kFile) && close_handle(file_handle(h)) ? 0 : 0xffffu;
            if (h < 256) _win16_dos_files[h] = 0;
            break;
        }
        case 82:
        case 349: {
            auto* h = get_handle(file_handle(a.u16()), HandleKind::kFile);
            const uint32_t dst = a.far_va();
            const uint32_t count = tk.ord == 349 ? a.u32() : a.u16();
            ret = 0xffffu;
            if (!h || h->fd < 0 || !dst || !gptr(dst, count)) break;
            uint32_t done = 0;
            while (done < count) {
                const auto n = ::read(h->fd, _base + dst + done, count - done);
                if (n <= 0) break;
                done += static_cast<uint32_t>(n);
            }
            ret = done;
            break;
        }
        case 86:  // _lwrite
        case 350: { // _hwrite
            auto* h = get_handle(file_handle(a.u16()), HandleKind::kFile);
            const auto src = a.far_va();
            const uint32_t count = tk.ord == 350 ? a.u32() : a.u16();
            ret = tk.ord == 350 ? 0xffffffffu : 0xffffu;
            if (!h || h->fd < 0 || h->flag1 || count > 0x7fffffffu) break;
            if (!count) {
                const auto pos = ::lseek(h->fd, 0, SEEK_CUR);
                if (pos >= 0 && !::ftruncate(h->fd, pos)) ret = 0;
                break;
            }
            if (!src || !gptr(src, count)) break;
            uint32_t done = 0;
            while (done < count) {
                const auto n = ::write(h->fd, _base + src + done, count - done);
                if (n <= 0) break;
                done += static_cast<uint32_t>(n);
            }
            if (done) ret = done;
            break;
        }
        case 84: {
            auto* h = get_handle(file_handle(a.u16()), HandleKind::kFile);
            const int32_t offset = static_cast<int32_t>(a.u32());
            const uint16_t origin = a.u16();
            ret = 0xffffffffu;
            if (h && h->fd >= 0 && origin <= 2u)
                ret = static_cast<uint32_t>(::lseek(h->fd, offset, origin == 0 ? SEEK_SET : origin == 1 ? SEEK_CUR : SEEK_END));
            break;
        }
        case 136: { // GetDriveType (zero-based drive)
            const auto index = a.u16();
            if (index < 26 && !_drives[index].host_dir.empty()) ret = _drives[index].cdrom ? 4u : 3u; // Win16 treats CD drives as remote.
            break;
        }
        case 90: ret = read_cstr(a.far_va(), 65535u).size(); break;
        case 348: {
            const uint32_t dst = a.far_va(), src = a.far_va(), size = a.u32();
            if (dst && src && gptr(dst, size) && gptr(src, size)) memmove(_base + dst, _base + src, size);
            break;
        }
        case 50: { // GetProcAddress
            const uint16_t module = a.u16();
            uint16_t selector, offset;
            a.far_raw(selector, offset);

            const std::string name = selector ? to_lower(read_cstr(win16_far_to_va(selector, offset), 128u)) : "";
            if (module == 0x7f02u && _win16_usage.count(module)) {
                static constexpr struct { const char* name; uint16_t ord; } media[] = {
                    {"sndplaysound",2}, {"waveoutgetnumdevs",401}, {"waveoutgetdevcaps",402},
                    {"waveoutgeterrortext",403}, {"waveoutopen",404}, {"waveoutclose",405},
                    {"waveoutprepareheader",406}, {"waveoutunprepareheader",407}, {"waveoutwrite",408},
                    {"waveoutreset",411}, {"waveoutgetposition",412}, {"waveoutsetplaybackrate",418},
                    {"timegettime",607}, {"mcisendcommand",701}, {"mcigetdeviceid",703}
                };
                for (const auto& item : media) {
                    if (selector ? name != item.name : offset != item.ord) continue;
                    uint16_t bytes;
                    bool cdecl;
                    win16_ordinal_abi("mmsystem", item.ord, bytes, cdecl);
                    const auto off = win16_emit_thunk("mmsystem", item.ord, bytes, cdecl);
                    if (off) ret = (uint32_t(_win16_thunk_sel) << 16) | off;
                    break;
                }
                if (_trace) fprintf(stderr, "MMSYSTEM export %s -> %x\n", name.c_str(), ret);
                break;
            }
            if (module != 0x7f01u) {
                const std::string key = std::to_string(module) + ":" + (selector ? name : "#" + std::to_string(offset));
                auto entry = _win16_exports.find(key);
                if (entry != _win16_exports.end()) ret = entry->second;
                if (_trace) fprintf(stderr, "NE export %s -> %x\n", key.c_str(), ret);
                break;
            }
            if (_trace) fprintf(stderr, "WinG import %s %x\n", name.c_str(), offset);
            static constexpr struct {
                const char* name;
                uint16_t bytes;
            } exports[] = {{"wingcreatedc", 0},
                           {"wingrecommenddibformat", 4},
                           {"wingcreatebitmap", 10},
                           {"winggetdibpointer", 6},
                           {"winggetdibcolortable", 10},
                           {"wingsetdibcolortable", 10},
                           {"wingcreatehalftonepalette", 0},
                           {"wingcreatehalftonebrush", 8},
                           {"wingbitblt", 16},
                           {"wingstretchblt", 20}};
            for (uint16_t i = 0; i < 10; ++i) {
                if (selector ? (name != exports[i].name) : (offset != 1001u + i)) continue;
                const uint16_t off = win16_emit_thunk("wing", i + 1u, exports[i].bytes, false);
                if (off) ret = (uint32_t{_win16_thunk_sel} << 16) | off;
                break;
            }
            break;
        }
        case 51: { // MakeProcInstance(lpProc, hInstance)
            ret = a.u32();
            (void)a.u16();
            if (ret) ++_win16_instances[ret];
            break;
        }
        case 95: {
            const std::string name = to_lower(read_cstr(a.far_va(), 256u));
            const auto slash = name.find_last_of("\\/");
            if (name.substr(slash+1) == "mmsystem.dll" || name == "mmsystem")
                ret = 0x7f02u;
            else if (name.substr(slash + 1u) == "wing.dll")
                ret = 0x7f01u;
            else if (auto it = _win16_libraries.find(name); it != _win16_libraries.end())
                ret = it->second;
            else {
                ret = 2u;
                if (name.empty() || _win16_libraries.size() >= 128u) break;
                const int fd = win_open(name, O_RDONLY, 0, false);
                if (fd < 0) break;
                struct stat st{};
                if (::fstat(fd, &st) || st.st_size < 128 || st.st_size > (16 << 20)) {
                    ::close(fd);
                    break;
                }
                std::vector<uint8_t> data(static_cast<size_t>(st.st_size));
                size_t got = 0;
                while (got < data.size()) {
                    const auto n = ::read(fd, data.data() + got, data.size() - got);
                    if (n <= 0) break;
                    got += static_cast<size_t>(n);
                }
                ::close(fd);
                if (got != data.size() || u16le(data.data()) != 0x5a4du) break;
                const uint32_t ne = u32le(data.data() + 0x3cu);
                if (ne > got - 64u || u16le(data.data() + ne) != 0x454eu) break;
                uint16_t module = 0x7000;
                while (_win16_usage.count(module)) ++module;
                win16_resources(data, ne, module);
                const auto count = std::count_if(_win16_rsrcs.begin(), _win16_rsrcs.end(),
                                                  [&](const auto& r) { return r.module == module; });
                if (_trace) fprintf(stderr, "NE module %s: %zu resources\n", name.c_str(), size_t(count));
                const bool has_exports = win16_load_exports(data, ne, module);
                if (!count && !has_exports) break;
                _win16_libraries[name] = module;
                ret = module;
            }
            if (ret >= 32 && _win16_usage[ret] < 65535) ++_win16_usage[ret];
            break;
        }
        case 131: ret = (uint32_t{_win16_psp_sel} << 16) | 0x100u; break; // GetDOSEnvironment: empty
        case 132: ret = 0x0415u; break;                                   // GetWinFlags, as for __WINFLAGS
        case 134:
        case 135: {
            const uint32_t dst = a.far_va();
            const uint16_t cap = a.u16();
            const std::string path = tk.ord == 134 ? "C:\\WINDOWS" : "C:\\WINDOWS\\SYSTEM";
            ret = cap > path.size() ? write_cstr(dst, cap, path) : path.size() + 1u;
            break;
        }
        case 31: { // PostEvent
            const auto task = a.u16();
            if ((!task || task == _win16_psp_sel) && _win16_events != 65535) ++_win16_events;
            break;
        }
        case 29: case 117: case 150: case 30: { // Yield, OldYield, DirectedYield, WaitEvent
            const uint16_t task = tk.arg_bytes ? a.u16() : 0;
            if (task && task != _win16_psp_sel) break;
            if (tk.ord == 30 && _win16_events) { --_win16_events; break; }
            do {
                pump_window_events();
                pump_timers();
                _media.pump(*this);
                if (fire_mm_timer()) {
                    _win16_cb_frames.back().saved_rax = 1;
                    break;
                }
                if (!_msg_queue.empty() || _quit_posted || machine.stopped()) break;
                const timespec delay{0, 1000000};
                nanosleep(&delay, nullptr);
                ret = 1;
            } while (tk.ord == 30 && (_window || !_timers.empty() || (!_in_mm_timer && !_mm_timers.empty())));
            break;
        }
        case 60: { // FindResource(hInst, lpName, lpType)
            uint16_t module = a.u16();
            if (module == _win16_dgroup_sel) module = 0;
            uint16_t nsel = 0, noff = 0, tsel = 0, toff = 0;
            a.far_raw(nsel, noff);
            a.far_raw(tsel, toff);
            const auto type = tsel ? to_lower(read_cstr(win16_far_to_va(tsel, toff), 128)) : "";
            const uint16_t tid = tsel ? 0u : toff;
            const uint16_t nid = nsel ? 0u : noff;
            const std::string nstr = nsel ? to_lower(read_cstr(win16_far_to_va(nsel, noff), 128u)) : "";
            for (size_t i = 0; i < _win16_rsrcs.size(); ++i) {
                const Win16Rsrc& r = _win16_rsrcs[i];
                if (r.module != module || (tsel ? (type.empty() || r.type_str != type) : (!tid || r.type_id != tid))) continue;
                if (nid ? (r.name_id == nid) : (!nstr.empty() && r.name_str == nstr)) {
                    ret = static_cast<uint32_t>(i + 1u);
                    break;
                }
            }
            break;
        }
        case 61: { // LoadResource(hInst, hRsrc)
            (void)a.u16();
            ret = a.u16();
            break;
        }
        case 63: break; // FreeResource: module owns the data
        case 62: { // LockResource(hRes) -> FAR* (sel:0)
            const uint16_t hr = a.u16();
            if (hr >= 1u && hr <= _win16_rsrcs.size()) {
                Win16Rsrc& res = _win16_rsrcs[hr - 1u];
                if (!res.sel && res.size) res.sel = win16_alloc_seg(res.va, res.size - 1u, false);
                ret = static_cast<uint32_t>(res.sel) << 16;
            }
            break;
        }
        case 88:
        case 89: { // lstrcpy, lstrcat
            uint16_t dsel = 0, doff = 0;
            a.far_raw(dsel, doff);
            const uint32_t dst_va = win16_far_to_va(dsel, doff);
            const uint32_t src_va = a.far_va();
            if (dst_va && src_va) {
                std::string s;
                if (tk.ord == 89) s = read_cstr(dst_va, 4096u);
                s += read_cstr(src_va, 4096u);
                write_cstr(dst_va, static_cast<uint32_t>(s.size() + 1u), s);
            }
            ret = (static_cast<uint32_t>(dsel) << 16) | doff;
            break;
        }
        case 91: { // InitTask()
            custom_regs = true;
            regs.rax = (regs.rax & ~0xFFFFull) | 1u;
            regs.rcx = (regs.rcx & ~0xFFFFull) | _win16_stack_sz;
            regs.rdx = (regs.rdx & ~0xFFFFull) | 1u; // SW_SHOWNORMAL
            regs.rbx = (regs.rbx & ~0xFFFFull) | 0x81u; // command tail in PSP
            regs.rsi = 0u; // hPrevInstance
            regs.rdi = (regs.rdi & ~0xFFFFull) | _win16_dgroup_sel; // hInstance
            (void)win16_lookup_seg(_win16_psp_sel, regs.es);
            break;
        }
        case 102: { // DOS3Call or direct INT 21h
            if (int21) {
                regs.rax = rd16(sp_va - 4u);

                regs.rsp = static_cast<uint16_t>(regs.rsp + 2u);
            }
            custom_regs = true;
            auto set_cf = [&](bool carry) {
                if (int21)
                    wr16(sp_va + 2u, static_cast<uint16_t>((rd16(sp_va + 2u) & ~1u) | (carry ? 1u : 0u)));
                else if (carry)
                    regs.rflags |= 1ull;
                else
                    regs.rflags &= ~1ull;
            };
            const uint8_t ah = static_cast<uint8_t>((regs.rax >> 8) & 0xFFu);
            if (ah >= 0x3cu && ah <= 0x40u) {
                const uint16_t handle = static_cast<uint16_t>(regs.rbx);
                const uint32_t ptr = win16_far_to_va(regs.ds.selector, regs.rdx & 0xffffu);
                int result = -1;
                if ((ah == 0x3cu || ah == 0x3du) && ptr) {
                    const auto path = read_cstr(ptr, 256u);
                    const uint32_t f = open_file(path,
                                                 ah == 0x3cu            ? 0xc0000000u
                                                 : (regs.rax & 3u) == 1 ? 0x40000000u
                                                 : (regs.rax & 3u) == 2 ? 0xc0000000u
                                                                        : 0x80000000u,
                                                 ah == 0x3cu ? 2u : 3u);
                    if (f != 0xffffffffu) {
                        for (unsigned j = 5; j < 256; ++j)
                            if (!_win16_dos_files[j]) {
                                _win16_dos_files[j] = f;
                                result = j;
                                break;
                            }
                        if (result < 0) close_handle(f);
                    }
                } else if (ah >= 0x3eu) {
                    auto* obj = get_handle(file_handle(handle), HandleKind::kFile);
                    const uint16_t n = static_cast<uint16_t>(regs.rcx);
                    if (obj && obj->fd >= 0) {
                        if (ah == 0x3eu) {
                            result = close_handle(file_handle(handle)) ? 0 : -1;
                            if (handle < 256) _win16_dos_files[handle] = 0;
                        } else if (ptr && gptr(ptr, n))
                            result = ah == 0x40u ? ::write(obj->fd, _base + ptr, n) : ::read(obj->fd, _base + ptr, n);
                    }
                }
                regs.rax = result < 0 ? (ah == 0x3du ? 2u : 6u) : static_cast<uint32_t>(result);
                set_cf(result < 0);
                break;
            }
            if ((regs.rax & 0xffffu) == 0x4300u) {
                const auto path = win16_far_to_va(regs.ds.selector, regs.rdx & 0xffffu);
                const auto name = path ? read_cstr(path, 256u) : "";
                struct stat st{};
                bool read_only = false;
                if (!name.empty() && win_stat(name, st, &read_only)) {
                    regs.rcx = (S_ISDIR(st.st_mode) ? 0x10u : 0x20u) | (read_only ? 1u : 0u);
                    set_cf(false);
                } else {
                    regs.rax = 2;
                    set_cf(true);
                }
                break;
            }
            if (ah == 0x42u) {
                auto* h = get_handle(file_handle(static_cast<uint16_t>(regs.rbx)), HandleKind::kFile);
                const uint16_t origin = static_cast<uint16_t>(regs.rax & 255u);
                if (h && h->fd >= 0 && origin < 3u) {
                    const int32_t delta = static_cast<int32_t>((regs.rcx << 16) | (regs.rdx & 0xffffu));
                    const auto pos = ::lseek(h->fd, delta, origin == 0 ? SEEK_SET : origin == 1 ? SEEK_CUR : SEEK_END);
                    if (pos >= 0) {
                        regs.rax = static_cast<uint32_t>(pos) & 0xffffu;
                        regs.rdx = (static_cast<uint32_t>(pos) >> 16) & 0xffffu;
                        set_cf(false);
                        break;
                    }
                }
                regs.rax = origin < 3u ? 6u : 1u;
                set_cf(true);
                break;
            }
            if (ah == 0x44u && !(regs.rax & 255u)) {
                regs.rdx = (regs.rbx & 0xFFFFu) < 3u ? 0x80u : 0u;
                set_cf(false);
                break;
            }
            if (ah == 0x30u) { // Get DOS version -> 6.22
                regs.rax = (regs.rax & ~0xFFFFull) | 0x1606u;
                regs.rbx = 0;
                regs.rcx = 0;
                set_cf(false);
            } else if (ah == 0x4Cu) { // Exit process
                _exit_code = static_cast<int>(regs.rax & 0xFFu);
                machine.stop(Machine::Stop::kPowerOff);
                return false;
            } else if (ah == 0x2Cu) { // Get system time
                const uint32_t ms = tick_ms();
                regs.rcx = ((ms / 3600000u % 24u) << 8) | (ms / 60000u % 60u);
                regs.rdx = ((ms / 1000u % 60u) << 8) | (ms / 10u % 100u);
                set_cf(false);
            } else {
                if (int21) {
                    regs.rax = 1u; // invalid function
                    set_cf(true);
                } else {
                    set_cf(false);
                }
            }
            break;
        }
        case 57: case 127: { // GetPrivateProfileInt
            const auto section = a.far_va(), key = a.far_va();
            const auto fallback = a.u16();
            const auto file = tk.ord < 100 ? win16_far_to_va(_win16_psp_sel, 0x200) : a.far_va();
            const auto value = section && key ? profile_value(section, key, file) : std::string();
            ret = value.empty() ? fallback : static_cast<uint16_t>(strtol(value.c_str(), nullptr, 0));
            break;
        }
        case 58: case 128: { // GetPrivateProfileString
            const auto section = a.far_va(), key = a.far_va(), fallback = a.far_va(), buf = a.far_va();
            const auto cap = a.u16();
            const auto file = tk.ord < 100 ? win16_far_to_va(_win16_psp_sel, 0x200) : a.far_va();
            if (!buf || !cap || !gptr(buf, cap)) break;
            if (section && key) {
                auto val = profile_value(section, key, file, read_cstr(fallback));
                if (val.size() >= 2 && (val.front() == '"' || val.front() == '\'') && val.front() == val.back())
                    val = val.substr(1, val.size() - 2);
                ret = write_cstr(buf, cap, val);
            } else { // Enumerating sections or keys returns a double-NUL-terminated list.
                const auto names = profile_value(section, key, file);
                if (cap == 1) { wr8(buf, 0); break; }
                ret = names.size() >= cap ? cap - 2u : static_cast<uint32_t>(names.size());
                if (ret) memcpy(_base + buf, names.data(), ret);
                wr8(buf + ret, 0);
                if (names.size() >= cap || !ret) wr8(buf + ret + 1u, 0);
            }
            break;
        }
        case 129: { // WritePrivateProfileString
            const auto section = a.far_va(), key = a.far_va(), value = a.far_va(), file = a.far_va();
            ret = win16_write_profile(section, key, value, file);
            break;
        }
        default: break;
        }
    } else if (tk.mod == "toolhelp") {
        const uint32_t p = a.far_va();
        if (!p || !gptr(p, 4)) goto done_dispatch;
        const uint32_t size = rd32(p);
        switch (tk.ord) {
        case 59: case 60: case 61: case 62: { // MODULEENTRY
            if (size < 276 || !gptr(p, 276)) break;
            std::vector<uint16_t> modules;
            for (const auto& pair : _win16_usage) if (pair.second) modules.push_back(pair.first);
            std::sort(modules.begin(), modules.end());
            uint16_t h = 0;
            if (tk.ord == 59) h = _win16_dgroup_sel;
            else if (tk.ord == 60) h = rd16(p+274);
            else if (tk.ord == 61) {
                auto name = to_lower(read_cstr(a.far_va(), 256));
                name = name.substr(0, name.find_last_of('.'));
                auto matches = [&](std::string path) {
                    path = path.substr(path.find_last_of("\\/") + 1);
                    return to_lower(path.substr(0, path.find_last_of('.'))) == name;
                };
                if (matches(_exe_path)) h = _win16_dgroup_sel;
                else if (name == "wing") h = 0x7f01;
                else for (const auto& lib : _win16_libraries) if (matches(lib.first)) h = lib.second;
            } else {
                h = a.u16();
                if (!h) h = _win16_dgroup_sel;
                if (const auto* seg = segment(h); seg && seg->number)
                    h = seg->owner ? seg->owner : _win16_dgroup_sel;
            }
            auto usage = _win16_usage.find(h);
            if (usage == _win16_usage.end() || !usage->second) break;
            std::string path = h == _win16_dgroup_sel ? _exe_path : "";
            if (h == 0x7f01) path = "WING.DLL";
            if (h == 0x7f02) path = "MMSYSTEM.DLL";
            for (const auto& item : _win16_libraries) if (item.second == h) path = item.first;
            const auto name = path.substr(path.find_last_of("\\/") + 1);
            memset(_base + p + 4, 0, 272);
            write_cstr(p + 4, 10, name.substr(0, name.find_last_of('.')));
            wr16(p + 14, h);
            wr16(p + 16, usage->second);
            const auto next = std::upper_bound(modules.begin(), modules.end(), h);
            wr16(p + 274, next == modules.end() ? 0 : *next);
            write_cstr(p + 18, 256, h == _win16_dgroup_sel ? _win16_program : path);
            ret = 1;
            break;
        }
        case 66: case 67: case 68: { // STACKTRACEENTRY, walk a Win16 BP chain.
            if (size < 20 || !gptr(p, 20)) break;
            uint16_t ss, bp, cs, ip;
            if (tk.ord == 66) {
                const auto task = a.u16();
                if (task && task != _win16_psp_sel) break;
                ss = regs.ss.selector; bp = regs.rbp;
                cs = rd16(sp_va-2); ip = rd16(sp_va-4);
            } else if (tk.ord == 67) {
                ss = a.u16(); cs = a.u16(); ip = a.u16(); bp = a.u16();
            } else {
                ss = rd16(p+6); bp = rd16(p+8) & ~1u; cs = rd16(p+10);
                const auto frame = win16_far_to_va(ss, bp);
                if (!bp || !frame || bp > 65532 || !win16_far_to_va(ss, bp+3) || !gptr(frame, 4)) break;
                const uint16_t prev = rd16(frame);
                if ((prev & ~1u) <= bp) break;
                ip = rd16(frame+2);
                if (prev & 1) {
                    if (bp > 65530 || !win16_far_to_va(ss, bp+5)) break;
                    cs = rd16(frame+4);
                }
                bp = prev & ~1u;
            }
            const auto* code = segment(cs);
            if (!code || !(code->attrib & 8) || ip > code->limit || !win16_far_to_va(ss, bp)) break;
            wr16(p+4, _win16_psp_sel); wr16(p+6, ss); wr16(p+8, bp);
            wr16(p+10, cs); wr16(p+12, ip);
            wr16(p+14, code->owner ? code->owner : _win16_dgroup_sel);
            wr16(p+16, code->number); wr16(p+18, 0);
            ret = 1;
            break;
        }
        case 72: { // MEMMANINFO, page counts except for largest block and page size
            if (size < 42 || !gptr(p, 42)) break;
            const uint32_t total = _arena_size / 4096, free = available / 4096;
            uint32_t locked = 0;
            for (const auto& seg : _win16_segs)
                if (seg.page_locks) locked += (seg.global_size + 4095u) / 4096u;
            const auto unlocked = total - std::min(total, locked);
            wr32(p+4, largest); wr32(p+8, free); wr32(p+12, unlocked);
            wr32(p+16, total); wr32(p+20, unlocked); wr32(p+24, free);
            wr32(p+28, total); wr32(p+32, free); wr32(p+36, 0);
            wr16(p+40, 4096);
            ret = 1;
            break;
        }
        }
    } else if (tk.mod == "keyboard" && tk.ord == 6) {
        // US OEM code page 437 to Windows ANSI. Use '?' for unmappable glyphs.
        static constexpr uint8_t ansi[] = {
            0xc7, 0xfc, 0xe9, 0xe2, 0xe4, 0xe0, 0xe5, 0xe7, 0xea, 0xeb, 0xe8, 0xef, 0xee, 0xec, 0xc4, 0xc5,
            0xc9, 0xe6, 0xc6, 0xf4, 0xf6, 0xf2, 0xfb, 0xf9, 0xff, 0xd6, 0xdc, 0xa2, 0xa3, 0xa5, 0x3f, 0x83,
            0xe1, 0xed, 0xf3, 0xfa, 0xf1, 0xd1, 0xaa, 0xba, 0xbf, 0x3f, 0xac, 0xbd, 0xbc, 0xa1, 0xab, 0xbb,
            0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f,
            0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f,
            0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f,
            0x3f, 0xdf, 0x3f, 0x3f, 0x3f, 0x3f, 0xb5, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f,
            0x3f, 0xb1, 0x3f, 0x3f, 0x3f, 0x3f, 0xf7, 0x3f, 0xb0, 0x3f, 0xb7, 0x3f, 0x3f, 0xb2, 0x3f, 0xa0,
        };
        const auto src = a.far_va(), dst = a.far_va();
        if (src && dst) {
            auto str = read_cstr(src, 65535);
            if (gptr(dst, str.size()+1)) {
                for (auto& ch : str) if (uint8_t(ch) >= 128) ch = ansi[uint8_t(ch)-128];
                write_cstr(dst, str.size()+1, str);
                ret = 1;
            }
        }
    } else if (tk.mod == "win87em" && tk.ord == 1) {
        // __fpMath is a register interface. Run x87 operations inside the
        // guest so hardware and software CPUs both see their own x87 stack.
        const uint16_t ax = rd16(sp_va - 4);
        regs.rsp += 2;
        custom_regs = true;
        regs.rax = ax;
        switch (uint16_t(regs.rbx)) {
        case 0: case 1: regs.rip = 0xff00; break;
        case 2: case 3: { // Remove or install the 16-bit x87 exception handler (DX:AX).
            const uint32_t handler = uint16_t(regs.rbx) == 3 ? (uint32_t(regs.rdx) << 16) | ax : 0;
            auto* code = segment(handler >> 16);
            if (handler && (!code || !(code->attrib & 8) || ax > code->limit)) break;
            if (_win16_idt) {
                wr32(_win16_idt + 16*8, handler ? handler : _win16_fp_default[0]);
                wr32(_win16_idt + 0x3e*8, handler ? handler : _win16_fp_default[1]);
            }
            if (uint16_t(regs.rbx) == 2) regs.rip = 0xff00;
            break;
        }
        case 4: regs.rip = 0xff10; break;
        case 5: regs.rip = 0xff20; break;
        case 6: regs.rip = 0xff30; break;
        case 7: regs.rip = 0xff60; break;
        case 8: regs.rip = 0xff90; break;
        case 9: regs.rip = 0xffa0; break;
        case 10: regs.rip = 0xffb0; break;
        case 11: set_ret(1); break;
        default:
            if (_trace) fprintf(stderr, "win87em: unsupported service %u\n", uint16_t(regs.rbx));
            break;
        }
    } else if (tk.mod == "commdlg") {
        if (tk.ord == 1 || tk.ord == 2) {
            auto dlg = std::make_shared<Win16FileDialog>();
            dlg->ofn = a.u32();
            dlg->save = tk.ord == 2;
            ret = win16_file_dialog(machine, regs, std::move(dlg));
        }
        else if (tk.ord == 26) ret = _win16_dialog_error; // CommDlgExtendedError
        else _win16_dialog_error = 0;
    } else if (tk.mod == "avifile" || tk.mod == "msvideo") {
        ret = _avi.dispatch(*this, tk.mod == "msvideo", tk.ord, a.cur);
    } else if (tk.mod == "mmsystem") {
        switch (tk.ord) {
        case 602: { // timeSetEvent
            const auto delay = a.u16();
            (void)a.u16(); // resolution
            const uint32_t callback = a.u32(), user = a.u32();
            const auto flags = a.u16();
            if (!delay || !win16_far_to_va(callback >> 16, callback) || _mm_timers.size() >= 32) break;
            do {
                ret = static_cast<uint16_t>(_next_mm_timer_id++);
            } while (!ret || std::any_of(_mm_timers.begin(), _mm_timers.end(), [&](const MmTimer& t) { return t.id == ret; }));
            _mm_timers.push_back({ret, delay, tick_ms() + delay, callback, user, flags});
            if (_trace)
                fprintf(stderr, "win16: set timer %u delay %u callback %x user %x flags %x\n", ret, delay, callback, user, flags);
            break;
        }
        case 603: { // timeKillEvent
            const auto id = a.u16();
            ret = 97; // TIMERR_NOCANDO
            for (size_t i = 0; i < _mm_timers.size(); ++i) {
                if (_mm_timers[i].id != id) continue;
                _mm_timers.erase(_mm_timers.begin() + i);
                ret = 0;
                break;
            }
            if (_trace) fprintf(stderr, "win16: kill timer %u result %u\n", id, ret);
            break;
        }
        case 605: case 606: { // The host tick already has millisecond resolution.
            const uint16_t period = a.u16();
            if (!period) { ret = 97; break; }
            if (tk.ord == 605) {
                if (_win16_periods[period] == 65535) ret = 97;
                else ++_win16_periods[period];
            } else {
                auto it = _win16_periods.find(period);
                if (it == _win16_periods.end()) ret = 97;
                else if (!--it->second) _win16_periods.erase(it);
            }
            break;
        }
        case 418: ret = 8; break; // MMSYSERR_NOTSUPPORTED: fixed-rate output
        case 607: ret = tick_ms(); break; // timeGetTime
        default: ret = _media.dispatch(*this, tk.ord, a.cur); break;
        }
    } else if (tk.mod == "gdi") {
        switch (tk.ord) {
        case 2:
        case 345:
        case 346: { // SetBkMode, GetTextAlign, SetTextAlign
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            if (!dc) break;
            if (tk.ord == 2) {
                ret = dc->bk_mode;
                dc->bk_mode = a.u16();
            } else {
                ret = dc->text_align;
                if (tk.ord == 346) dc->text_align = a.u16();
            }
            break;
        }
        case 468: { // GetBitmapDimensionEx: no logical dimensions set
            const auto* bitmap = get_handle(a.u16(), HandleKind::kBitmap);
            const auto size = a.far_va();
            if (bitmap && size && gptr(size, 4)) {
                wr32(size, 0);
                ret = 1;
            }
            break;
        }
        case 4: { // SetROP2(hdc, mode)
            HandleObj* dc = get_handle(a.u16(), HandleKind::kDc);
            const uint16_t mode = a.u16();
            ret = dc ? dc->rop2 : 13u;
            if (dc) dc->rop2 = mode;
            break;
        }
        case 19: { // LineTo(hdc, x, y)
            HandleObj* dc = get_handle(a.u16(), HandleKind::kDc);
            const int32_t x1 = a.s16(), y1 = a.s16();
            if (dc) {
                int32_t x0 = dc->cur_x, y0 = dc->cur_y;
                dc->cur_x = x1; dc->cur_y = y1;
                uint32_t cr = 0u;
                const uint32_t ph = ((dc->pen_h & 0xFFFFFF00u) == 0x80000000u) ? dc->pen_h : w16_stock_to_w32(static_cast<uint16_t>(dc->pen_h));
                if ((ph & 0xFFFFFF00u) == 0x80000000u) {
                    if ((ph & 0xFFu) == 8u) { ret = 1u; break; }
                    if ((ph & 0xFFu) == 6u) cr = 0x00FFFFFFu;
                } else if (HandleObj* po = get_handle(ph, HandleKind::kPen)) {
                    cr = po->aux0;
                }
                uint32_t argb = 0xFF000000u | ((cr & 0xFFu) << 16) | (cr & 0xFF00u) | ((cr >> 16) & 0xFFu);
                if (dc->rop2 == 1u /* R2_BLACK */) argb = 0xFF000000u;
                else if (dc->rop2 == 16u /* R2_WHITE */) argb = 0xFFFFFFFFu;
                const int32_t dx = x1 > x0 ? (x1 - x0) : (x0 - x1);
                const int32_t dy = y1 > y0 ? (y1 - y0) : (y0 - y1);
                const int32_t sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
                int32_t err = dx - dy;
                auto* bmp = get_handle(dc->aux1, HandleKind::kBitmap);
                auto* d = bmp ? bmp->dib.get() : nullptr;
                if (d && d->bpp != 32) break;
                auto* pixels = d ? reinterpret_cast<uint32_t*>(gptr(d->bits_va, d->pitch * d->height)) : _pic.pixels.data();
                if (!pixels) break;
                int32_t ox = 0, oy = 0;
                if (!d) wnd_screen_origin(dc->aux0, ox, oy);
                const int width = d ? d->width : _pic.width, height = d ? d->height : _pic.height;
                for (int32_t step = 0; step < 4096 && (x0 != x1 || y0 != y1); ++step) {
                    const int32_t px = x0 + ox, py = y0 + oy;
                    if (px >= 0 && py >= 0 && px < width && py < height) {
                        const int row = d && !d->top_down ? height - 1 - py : py;
                        uint32_t& at = pixels[row * (d ? d->pitch / 4 : width) + px];
                        uint32_t dst_px = d ? Vm::little(at) : at;
                        if (dc->rop2 == 6u /* R2_NOT */) dst_px = 0xFF000000u | (~dst_px & 0x00FFFFFFu);
                        else if (dc->rop2 == 7u /* R2_XORPEN */) dst_px = 0xFF000000u | ((dst_px ^ argb) & 0x00FFFFFFu);
                        else dst_px = argb;
                        at = d ? Vm::little(dst_px) : dst_px;
                    }
                    if (x0 == x1 && y0 == y1) break;
                    const int32_t e2 = 2 * err;
                    if (e2 > -dy) { err -= dy; x0 += sx; }
                    if (e2 < dx)  { err += dx; y0 += sy; }
                }
            }
            ret = 1u;
            break;
        }
        case 1: { // SetBkColor
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            if (dc) {
                ret = dc->bk_color;
                dc->bk_color = a.u32();
            }
            break;
        }
        case 9: {
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            if (dc) {
                ret = dc->text_color;
                dc->text_color = a.u32();
            }
            break;
        }
        case 483:  // MoveToEx
        case 20: { // MoveTo(hdc, x, y) -> DWORD (y<<16 | x)
            HandleObj* dc = get_handle(a.u16(), HandleKind::kDc);
            const int16_t nx = a.s16(), ny = a.s16();
            if (dc) {
                ret = (static_cast<uint32_t>(static_cast<uint16_t>(dc->cur_y)) << 16) | static_cast<uint16_t>(dc->cur_x);
                if (tk.ord == 483) {
                    const auto pt = a.far_va();
                    if (pt && gptr(pt, 4)) wr32(pt, ret);
                    ret = 1;
                }
                dc->cur_x = nx; dc->cur_y = ny;
            }
            break;
        }
        case 83: case 31: { // GetPixel / SetPixel
            const auto* dc = get_handle(a.u16(), HandleKind::kDc);
            const int32_t x = a.s16(), y = a.s16();
            const uint32_t cr = tk.ord == 31 ? a.u32() : 0;
            ret = 0xffffffffu;
            if (!dc || x < 0 || y < 0) break;
            const auto* bmp = get_handle(dc->aux1, HandleKind::kBitmap);
            const auto color = 0xff000000u | swap_red_blue(cr);
            if (bmp && bmp->dib) {
                const auto& d = *bmp->dib;
                if (unsigned(x) >= d.width || unsigned(y) >= d.height) break;
                const auto row = d.bits_va + (d.top_down ? y : d.height - 1 - y) * d.pitch;
                if (tk.ord == 83) {
                    if (d.bpp == 32) ret = swap_red_blue(rd32(row+x*4)) & 0xffffff;
                    else if (d.bpp == 8) ret = swap_red_blue(d.palette[rd8(row+x)]) & 0xffffff;
                    break;
                }
                if (d.bpp == 32) wr32(row + x * 4, color);
                else if (d.bpp == 8) wr8(row + x, nearest_rgb(d.palette, 256, color));
                else break;
            } else if (unsigned(x) < _pic.width && unsigned(y) < _pic.height) {
                const auto index = y * _pic.width + x;
                if (tk.ord == 83) { ret = swap_red_blue(_pic.pixels[index]) & 0xffffff; break; }
                if (index < _win16_indices.size()) _win16_indices[index] = 256;
                _pic.pixels[index] = color;
            } else break;
            ret = cr;
            break;
        }
        case 34: { // BitBlt(dst, dx, dy, w, h, src, sx, sy, rop)
            const uint32_t ddc_h = a.u16();
            const int32_t dx = a.s16(), dy = a.s16(), w = a.s16(), h = a.s16();
            const uint32_t sdc_h = a.u16();
            const int32_t sx = a.s16(), sy = a.s16();
            const uint32_t rop = a.u32();
            HandleObj* ddc = get_handle(ddc_h, HandleKind::kDc);
            HandleObj* sdc = get_handle(sdc_h, HandleKind::kDc);
            HandleObj* sbmp = (sdc && sdc->aux1) ? get_handle(sdc->aux1, HandleKind::kBitmap) : nullptr;
            HandleObj* dbmp = (ddc && ddc->aux1) ? get_handle(ddc->aux1, HandleKind::kBitmap) : nullptr;
            if (sbmp && sbmp->dib && !dbmp && w > 0 && h > 0) {
                int32_t ox, oy;
                wnd_screen_origin(ddc ? ddc->aux0 : 0, ox, oy);
                blit_visible(ddc ? ddc->aux0 : 0, dx, dy, w, h, [&](int x, int y, int width, int height) {
                    present_gdi_bitmap(*sbmp->dib, dx + ox + x, dy + oy + y, width, height, sx + x, sy + y, rop,
                                       ddc ? ddc->text_color : 0u, ddc ? ddc->bk_color : 0x00FFFFFFu);
                    if (rop == 0x00cc0020u)
                        track_indices(*sbmp->dib, dx + ox + x, dy + oy + y, width, height, sx + x, sy + y, width, height);
                });
            } else if (sdc && dbmp && dbmp->dib && w > 0 && h > 0) {
                int32_t source_x = 0, source_y = 0;
                if (!sbmp) wnd_screen_origin(sdc->aux0, source_x, source_y);
                GdiBitmap screen;
                screen.width = _pic.width;
                screen.height = _pic.height;
                screen.pitch = screen.width * 4;
                screen.bpp = 32;
                screen.top_down = true;
                const GdiBitmap& s = sbmp && sbmp->dib ? *sbmp->dib : screen;
                GdiBitmap& d = *dbmp->dib;
                const uint8_t* sp =
                    &s == &screen ? reinterpret_cast<const uint8_t*>(_pic.pixels.data()) : gptr(s.bits_va, s.pitch * s.height);
                uint8_t* dp = gptr(d.bits_va, d.pitch * d.height);
                auto rgb24 = [](uint32_t c) { return ((c & 255) << 16) | (c & 0xff00) | ((c >> 16) & 255); };
                if (sp && dp && (d.bpp == 32 || d.mono)) {
                    for (int32_t y = 0; y < h; ++y) {
                        const int32_t syy = source_y + sy + y, dyy = dy + y;
                        if (syy < 0 || syy >= static_cast<int32_t>(s.height) || dyy < 0 || dyy >= static_cast<int32_t>(d.height)) continue;
                        const uint32_t sr = s.top_down ? static_cast<uint32_t>(syy) : (s.height - 1u - static_cast<uint32_t>(syy));
                        const uint32_t dr = d.top_down ? static_cast<uint32_t>(dyy) : (d.height - 1u - static_cast<uint32_t>(dyy));
                        const uint8_t* srow = sp + sr * s.pitch;
                        uint8_t* drow = dp + dr * d.pitch;
                        for (int32_t x = 0; x < w; ++x) {
                            const int32_t sxx = source_x + sx + x, dxx = dx + x;
                            if (sxx < 0 || sxx >= static_cast<int32_t>(s.width) || dxx < 0 || dxx >= static_cast<int32_t>(d.width)) continue;
                            uint32_t rgb = 0;
                            if (s.mono)
                                rgb = rgb24(srow[sxx] ? ddc->bk_color : ddc->text_color);
                            else if (s.bpp == 8)
                                rgb = s.palette[srow[sxx]];
                            else if (s.bpp == 32)
                                rgb = &s == &screen ? _pic.pixels[size_t{sr} * s.width + sxx] : Vm::load<uint32_t>(srow + sxx * 4);
                            else
                                continue;
                            if (d.mono) {
                                drow[dxx] = (rgb & 0xffffffu) == rgb24(sdc->bk_color);
                                continue;
                            }
                            uint32_t dst = Vm::load<uint32_t>(drow + dxx * 4);
                            if (rop == 0x00660046u) rgb ^= dst; // SRCINVERT
                            if (rop == 0x008800c6u) rgb &= dst; // SRCAND
                            rgb |= 0xff000000u;
                            Vm::store(drow + dxx * 4, rgb);
                        }
                    }
                }
            }
            ret = 1u;
            break;
        }
        case 45: { // SelectObject(hdc, hobj)
            HandleObj* dc = get_handle(a.u16(), HandleKind::kDc);
            const uint16_t raw_h = a.u16();
            const uint32_t h = w16_stock_to_w32(raw_h);
            if (!dc) { ret = 0; break; }
            if ((h & 0xFFFFFF00u) == 0x80000000u) {
                const uint32_t sid = h & 0xFFu;
                if (sid <= 5u) { ret = w32_stock_to_w16(dc->brush_h); dc->brush_h = h; }
                else if (sid >= 6u && sid <= 8u) { ret = w32_stock_to_w16(dc->pen_h); dc->pen_h = h; }
                else { ret = w32_stock_to_w16(dc->font_h); dc->font_h = h; }
            } else if (HandleObj* obj = get_handle(h)) {
                if (obj->kind == HandleKind::kBitmap && !dc->temp_bmp) { ret = static_cast<uint16_t>(dc->aux1); dc->aux1 = h; }
                else if (obj->kind == HandleKind::kBrush) { ret = w32_stock_to_w16(dc->brush_h); dc->brush_h = h; }
                else if (obj->kind == HandleKind::kPen) { ret = w32_stock_to_w16(dc->pen_h); dc->pen_h = h; }
                else if (obj->kind == HandleKind::kFont) { ret = w32_stock_to_w16(dc->font_h); dc->font_h = h; }
            }
            break;
        }
        case 363: // GetPaletteEntries
        case 364: // SetPaletteEntries
        case 367: // AnimatePalette
        case 375: { // GetSystemPaletteEntries
            const auto h = a.u16();
            const unsigned first = a.u16(), count = a.u16();
            const auto ptr = a.far_va();
            const bool system = tk.ord == 375;
            auto* pal = get_handle(h, HandleKind::kPalette);
            if (system && !get_handle(h, HandleKind::kDc)) break;
            const bool stock = !system && h == 0x800f;
            if (!system && !stock && !pal) break;
            const unsigned n = system ? 256 : stock ? 20 : pal->palette_entries.size();
            const bool read = tk.ord == 363 || system;
            if (read && !ptr) { ret = n; break; }
            if (first >= n || !ptr || (stock && !read)) break;
            const auto size = std::min(n - first, count);
            if (!gptr(ptr, size * 4)) break;
            uint32_t previous[256];
            const bool animate = tk.ord == 367 && _win16_realized == h && _win16_animated;
            if (animate) memcpy(previous, _gdi_palette, sizeof(previous));
            for (unsigned i = 0; i < size; ++i) {
                const auto j = first + i;
                if (read) {
                    const auto rgb = system ? (_gdi_palette_realized ? _gdi_palette[j] : halftone_rgb(j))
                                    : stock ? halftone_rgb(j < 10 ? j : j + 236) : pal->palette_entries[j];
                    wr32(ptr + i * 4, swap_red_blue(rgb));
                } else {
                    auto& entry = pal->palette_entries[j];
                    const auto value = swap_red_blue(rd32(ptr + i * 4));
                    if (tk.ord == 364)
                        entry = value;
                    else if (entry & 0x01000000u) { // PC_RESERVED
                        entry = (entry & 0xff000000u) | (value & 0xffffff);
                        if (_win16_realized == h) _gdi_palette[j] = entry & 0xffffff;
                    }
                }
            }
            if (animate && _win16_indices.size() == _pic.pixels.size() && _win16_index_width == _pic.width) {
                unsigned top = _pic.height, bottom = 0;
                for (size_t p = 0; p < _win16_indices.size(); ++p) {
                    const unsigned index = _win16_indices[p];
                    if (index < first || index >= first + size || previous[index] == _gdi_palette[index]) continue;
                    // A later true-color draw may have covered this indexed pixel.
                    if ((_pic.pixels[p] & 0xffffff) != previous[index]) { _win16_indices[p] = 256; continue; }
                    _pic.pixels[p] = 0xff000000u | _gdi_palette[index];
                    const unsigned row = p / _pic.width;
                    top = std::min(top, row);
                    bottom = row + 1;
                }
                if (bottom) present_pic_band(top, bottom);
            }
            ret = size;
            break;
        }
        case 370: { // GetNearestPaletteIndex
            const auto* pal = get_handle(a.u16(), HandleKind::kPalette);
            const auto cr = a.u32();
            const uint32_t rgb = ((cr & 255) << 16) | (cr & 0xff00) | ((cr >> 16) & 255);
            if (pal && !pal->palette_entries.empty())
                ret = nearest_rgb(pal->palette_entries.data(), pal->palette_entries.size(), rgb);
            else
                ret = nearest_rgb(_gdi_palette, 256, rgb);
            break;
        }
        case 360: {
            const uint32_t p = a.far_va();
            if (!p || !gptr(p, 4)) break;
            const uint32_t n = rd16(p + 2);
            if (n > 256 || !gptr(p, 4 + n * 4)) break;
            HandleObj palette;
            palette.kind = HandleKind::kPalette;
            if (!n) break;
            for (uint32_t i = 0; i < n; ++i) palette.palette_entries.push_back(swap_red_blue(rd32(p + 4 + i * 4)));
            ret = alloc_handle(std::move(palette));
            break;
        }
        case 48: { // CreateBitmap, unpack a word-aligned monochrome mask.
            const int w = a.s16(), h = a.s16();
            const auto planes = a.u16(), depth = a.u16();
            const auto bits = a.far_va();
            if (w < 1 || h < 1 || w > 4096 || h > 4096 || planes != 1 || depth != 1) break;
            const int pitch = ((w + 15) / 16) * 2;
            if (bits && !gptr(bits, pitch * h)) break;
            HandleObj obj;
            obj.kind = HandleKind::kBitmap;
            obj.dib = std::make_unique<GdiBitmap>();
            auto& d = *obj.dib;
            d.width = w;
            d.height = h;
            d.pitch = w;
            d.bpp = 8;
            d.mono = d.top_down = true;
            const uint32_t bits_va = vm_alloc(0, w * h);
            if (!bits_va) break;
            d.bits_va = bits_va;
            for (int y = 0; bits && y < h; ++y)
                for (int x = 0; x < w; ++x) wr8(d.bits_va + y * w + x, (rd8(bits + y * pitch + x / 8) >> (7 - x % 8)) & 1);
            ret = alloc_handle(std::move(obj));
            if (!ret) vm_free(bits_va);
            break;
        }
        case 51: { // CreateCompatibleBitmap
            const auto dc = a.u16();
            const int w = a.s16(), h = a.s16();
            if (!get_handle(dc, HandleKind::kDc) || w < 1 || h < 1 || w > 4096 || h > 4096) break;
            HandleObj obj;
            obj.kind = HandleKind::kBitmap;
            obj.dib = std::make_unique<GdiBitmap>();
            auto& b = *obj.dib;
            b.width = w;
            b.height = h;
            b.pitch = w * 4;
            b.bpp = 32;
            b.top_down = true;
            const uint32_t bits_va = vm_alloc(0, b.pitch * b.height);
            if (!bits_va) break;
            b.bits_va = bits_va;
            ret = alloc_handle(std::move(obj));
            if (!ret) vm_free(bits_va);
            break;
        }
        case 82: { // GetObject: Win16 BITMAP
            const auto* o = get_handle(a.u16(), HandleKind::kBitmap);
            const auto n = a.u16();
            const auto out = a.far_va();
            if (!o || !o->dib || n < 14 || !out || !gptr(out, 14)) break;
            const auto& d = *o->dib;
            wr16(out, 0); wr16(out+2, d.width); wr16(out+4, d.height);
            wr16(out+6, d.mono ? ((d.width+15)/16)*2 : d.pitch); wr8(out+8, 1); wr8(out+9, d.mono ? 1 : d.bpp);
            wr32(out+10, 0);
            ret = 14;
            break;
        }
        case 53: // CreateDC
        case 52: { // CreateCompatibleDC(hdc)
            HandleObj dc;
            dc.kind = HandleKind::kDc;
            uint32_t page = 0, bits = 0;
            if (tk.ord == 53) {
                const auto driver = a.far_va(), device = a.far_va(), output = a.far_va();
                const auto name = driver ? to_lower(read_cstr(driver, 128)) : "";
                const auto model = device ? read_cstr(device, 128) : "";
                const auto port = output ? to_lower(read_cstr(output, 128)) : "";
                if (name != "display" && (name == "winspool" || name == "printer" || name == "pscript" ||
                    name == "generic" || port.substr(0, 3) == "lpt" || port == "file:" || !model.empty())) {
                    // A printer DC owns a white, 96-dpi Letter page, never a
                    // window. DeleteDC discards an unsubmitted page.
                    HandleObj obj;
                    obj.kind = HandleKind::kBitmap;
                    obj.dib = std::make_unique<GdiBitmap>();
                    auto& d = *obj.dib;
                    d.width = 816;
                    d.height = 1056;
                    d.bpp = 32;
                    d.pitch = d.width * 4;
                    d.top_down = true;
                    bits = vm_alloc(0, d.pitch * d.height);
                    if (!bits) break;
                    d.bits_va = bits;
                    memset(_base + bits, 255, d.pitch * d.height);
                    page = alloc_handle(std::move(obj));
                    if (!page) { vm_free(bits); break; }
                    dc.aux1 = dc.temp_bmp = page;
                    dc.str0 = model;
                } else if (!name.empty() && name != "display") break;
            } else {
                (void)a.u16();
                // A memory DC starts with a stock monochrome pixel. The first
                // SelectObject must return a valid bitmap that can be restored.
                if (!_win16_stock_bitmap) {
                    HandleObj stock;
                    stock.kind = HandleKind::kBitmap;
                    stock.dib = std::make_unique<GdiBitmap>();
                    auto& b = *stock.dib;
                    b.width = b.height = b.pitch = 1;
                    b.bpp = 8;
                    b.mono = b.top_down = true;
                    b.palette[1] = 0xffffff;
                    const auto va = vm_alloc(0, 1);
                    if (!va) break;
                    b.bits_va = va;
                    _win16_stock_bitmap = alloc_handle(std::move(stock));
                    if (!_win16_stock_bitmap) { vm_free(va); break; }
                }
                dc.aux1 = _win16_stock_bitmap;
            }
            ret = alloc_handle(std::move(dc));
            if (!ret && page) { close_handle(page); vm_free(bits); }
            break;
        }
        case 119: // AddFontResource
        case 136: { // RemoveFontResource
            const auto path = read_cstr(a.far_va(), 260);
            const auto key = to_lower(path);
            auto it = _win16_fonts.find(key);
            if (tk.ord == 136) {
                if (it == _win16_fonts.end()) break;
                if (!--it->second.front()->registrations) _win16_fonts.erase(it);
                ret = 1;
            } else if (it != _win16_fonts.end()) {
                ++it->second.front()->registrations;
                ret = it->second.size();
            } else {
                std::vector<uint8_t> bytes;
                if (!win_read_file(path, bytes, 32u << 20)) break;
                std::vector<std::shared_ptr<Win16Face>> faces;
                auto face = std::make_shared<Win16Face>();
                face->family = win16_family(bytes, 1);
                if (!face->family.empty()) {
                    const auto style = to_lower(win16_family(bytes, 2));
                    if (style.find("bold") != std::string::npos) face->style |= 1;
                    if (style.find("italic") != std::string::npos || style.find("oblique") != std::string::npos) face->style |= 2;
                    if (face->font.load_memory(std::move(bytes))) faces.push_back(face);
                } else {
                    WinFnt::load(bytes, [&](const uint8_t* p, size_t n) {
                        if (faces.size() >= 128) return;
                        auto raster = std::make_shared<Win16Face>();
                        if (!raster->bitmap.read(p, n)) return;
                        raster->family = raster->bitmap.name;
                        raster->style = raster->bitmap.bold | (raster->bitmap.italic << 1);
                        faces.push_back(std::move(raster));
                    });
                }
                ret = faces.size();
                if (ret) _win16_fonts[key] = std::move(faces);
            }
            break;
        }
        case 330: { // EnumFontFamilies
            if (!get_handle(a.u16(), HandleKind::kDc)) break;
            const auto filter = a.far_va();
            const auto requested = filter ? to_lower(read_cstr(filter, 32)) : "";
            auto fonts = std::make_shared<Win16FontEnum>();
            fonts->proc = a.u32();
            fonts->param = a.u32();
            auto add = [&](const std::string& family, unsigned style, unsigned height) {
                if (!requested.empty() && to_lower(family) != requested) return;
                for (const auto& item : fonts->names)
                    if (to_lower(item.family) == to_lower(family) &&
                        (requested.empty() || (item.style == style && item.height == height))) return;
                fonts->names.push_back({family, style, height});
            };
            for (unsigned style = 0; style < 4; ++style) {
                add("Arial", style, 0);
                add("Times New Roman", style, 0);
            }
            for (const auto& entry : _win16_fonts)
                for (const auto& face : entry.second) add(face->family, face->style, face->bitmap.height);
            if (!fonts->names.empty()) win16_invoke_wndproc(regs, fonts->proc, 0, 0, 0, 0, false, nullptr, fonts);
            break;
        }
        case 57: { // CreateFontIndirect
            const uint32_t lf = a.far_va();
            if (!lf || !gptr(lf, 50)) break;
            HandleObj font;
            font.kind = HandleKind::kFont;
            const int h = static_cast<int16_t>(rd16(lf));
            font.aux0 = h ? static_cast<uint32_t>(h < 0 ? -h : h) : 16u;
            font.aux1 = rd16(lf + 2);
            font.aux2 = rd16(lf + 8);
            const auto name = to_lower(read_cstr(lf + 18, 32));
            font.flag1 = rd8(lf + 10) != 0;
            const unsigned style = (font.aux2 >= 600) | (font.flag1 << 1);
            unsigned best = ~0u;
            for (const auto& entry : _win16_fonts)
                for (const auto& face : entry.second) {
                    if (to_lower(face->family) != name) continue;
                    const auto size = face->bitmap.height ? face->bitmap.height : font.aux0;
                    const auto score = (face->style == style ? 0u : 65536u) +
                                       (size > font.aux0 ? size - font.aux0 : font.aux0 - size);
                    if (score < best) { font.font_face = face; best = score; }
                }
            font.flag0 = name.find("times") != std::string::npos || name.find("roman") != std::string::npos;
            ret = alloc_handle(std::move(font));
            break;
        }
        case 33: { // TextOut
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            int x = a.s16(), y = a.s16();
            const auto src = a.far_va();
            const int count = a.s16();
            if (!dc || count < 0 || !src || !gptr(src, count)) break;
            const auto text = read_cstr(src, count);
            const auto* font = get_handle(dc->font_h, HandleKind::kFont);
            const int fh = font && font->aux0 ? font->aux0 : 16;
            auto* face = fh <= 96 ? selected_face(font) : nullptr;
            const int scale = fh >= 15 ? 2 : 1;
            const int width = face ? face->measure(text, fh) : int(text.size()) * 6 * scale;
            const int height = face ? fh : 7 * scale;
            if (dc->text_align & 1) { x = dc->cur_x; y = dc->cur_y; }
            const auto horizontal = dc->text_align & 6;
            if (horizontal == 6) x -= width / 2;
            else if (horizontal == 2) x -= width;
            if ((dc->text_align & 24) == 24) {
                int baseline = height - height / 4;
                if (face) {
                    float ascent, descent, gap;
                    face->metrics(fh, ascent, descent, gap);
                    baseline = int(ascent + 0.5f);
                }
                y -= baseline;
            } else if (dc->text_align & 8) y -= height;
            ret = draw_run(*dc, face, fh, scale, text, x, y, -65536, -65536, 65536, 65536, dc->bk_mode == 2);
            if (ret && (dc->text_align & 1) && horizontal != 6) dc->cur_x = horizontal == 2 ? x : x + width;
            break;
        }
        case 471: { // GetTextExtentPoint
            const auto* dc = get_handle(a.u16(), HandleKind::kDc);
            const auto text = a.far_va();
            const int16_t count = a.s16();
            const auto size = a.far_va();
            if (!dc || count < 0 || !text || !gptr(text, count) || !size || !gptr(size, 4)) break;
            const auto* font = get_handle(dc->font_h, HandleKind::kFont);
            const uint32_t h = font && font->aux0 ? font->aux0 : 16u;
            const uint32_t w = font && font->aux1 ? font->aux1 : (h + 1) / 2;
            auto* tf = selected_face(font);
            const auto width = tf && h <= 96 ? tf->measure(read_cstr(text, count), h) : w * count;
            wr16(size, width);
            wr16(size + 2, h);
            ret = 1;
            break;
        }
        case 93: { // GetTextMetrics
            const auto* dc = get_handle(a.u16(), HandleKind::kDc);
            const uint32_t tm = a.far_va();
            if (!dc || !tm || !gptr(tm, 31)) break;
            const auto* font = get_handle(dc->font_h, HandleKind::kFont);
            const uint32_t h = font && font->aux0 ? font->aux0 : 16u;
            const uint32_t w = font && font->aux1 ? font->aux1 : (h + 1) / 2;
            uint32_t ascent = h - h / 4, average = w, widest = w, leading = 0;
            const bool bold = font && font->aux2 >= 600;
            auto* tf = h <= 96 ? selected_face(font) : nullptr;
            if (tf) {
                float asc, desc, gap;
                tf->metrics(h, asc, desc, gap);
                ascent = std::min(h, static_cast<uint32_t>(std::max(0.0f, asc) + 0.5f));
                leading = static_cast<uint32_t>(std::max(0.0f, gap) + 0.5f);
                // Use the same advances as GetTextExtentPoint and DrawText.
                const int letters = tf->measure("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ", h);
                average = std::max(1, (letters + 26) / 52);
                widest = average;
                for (unsigned c = 32; c < 256; ++c)
                    widest = std::max(widest, static_cast<uint32_t>((tf->bitmap.height ? tf->glyph(c, h).advance : tf->font.advance(c, float(h))) + 0.5f));
            }
            memset(_base + tm, 0, 31);
            wr16(tm, h);
            wr16(tm + 2, ascent);
            wr16(tm + 4, h - ascent);
            wr16(tm + 8, leading);
            wr16(tm + 10, average);
            wr16(tm + 12, widest);
            wr16(tm + 14, bold ? 700 : 400);
            if (font && font->flag1) _base[tm + 16] = 1;
            if (tf) _base[tm + 23] = tf->bitmap.height ? 1 : 5; // TMPF_FIXED_PITCH (variable pitch) | TMPF_TRUETYPE
            _base[tm + 19] = tf && tf->bitmap.height ? tf->bitmap.first : 32;
            _base[tm + 20] = tf && tf->bitmap.height ? tf->bitmap.last : 255;
            _base[tm + 21] = tf && tf->bitmap.height ? tf->bitmap.first + tf->bitmap.fallback : '?';
            _base[tm + 22] = 32;
            wr16(tm + 27, 96);
            wr16(tm + 29, 96);
            ret = 1;
            break;
        }
        case 61: { // CreatePen(style, width, cr)
            const uint16_t style = a.u16(), width = a.u16();
            const uint32_t cr = a.u32();
            HandleObj o; o.kind = HandleKind::kPen; o.aux0 = cr; o.aux1 = style; o.aux2 = width;
            ret = alloc_handle(std::move(o));
            break;
        }
        case 66: { // CreateSolidBrush(cr)
            HandleObj o; o.kind = HandleKind::kBrush; o.aux0 = a.u32();
            ret = alloc_handle(std::move(o));
            break;
        }
        case 68: { // DeleteDC
            const auto h = a.u16();
            auto* dc = get_handle(h, HandleKind::kDc);
            if (!dc) break;
            if (dc->temp_bmp) {
                const auto* page = get_handle(dc->temp_bmp, HandleKind::kBitmap);
                if (page && page->dib) vm_free(page->dib->bits_va);
                close_handle_kind(dc->temp_bmp, kind_bit(HandleKind::kBitmap));
            }
            ret = close_handle(h);
            break;
        }
        case 69: { // DeleteObject
            const uint16_t h = a.u16();
            if (h && h == _win16_stock_bitmap) { ret = 1; break; }
            if (h == _win16_realized) {
                _win16_realized = 0;
                _win16_animated = false;
                _win16_indices.clear();
            }
            if ((h & 0xFF00u) == 0x8000u) {
                ret = 1u;
                break;
            }
            if (HandleObj* o = get_handle(h, HandleKind::kBitmap)) {
                if (o->dib && o->dib->bits_va && o->dib->owns_bits) vm_free(o->dib->bits_va);
                if (o->flag0 && o->aux0 && o->aux1) free_win16_segs(static_cast<uint16_t>(o->aux0), o->aux1);
            }
            ret = close_handle(h) ? 1u : 0u;
            break;
        }
        case 80: { // GetDeviceCaps(hdc, idx)
            const auto* dc = get_handle(a.u16(), HandleKind::kDc);
            const auto cap = a.u16();
            if (dc && dc->temp_bmp) {
                switch (cap) {
                case 2: ret = 1; break; // DT_RASPRINTER
                case 4: ret = 216; break; // millimeters
                case 6: ret = 279; break;
                case 8: case 110: ret = 816; break;
                case 10: case 111: ret = 1056; break;
                case 12: ret = 32; break;
                case 14: ret = 1; break;
                case 24: ret = 0xffff; break;
                case 38: ret = 0x0201; break; // RC_BITBLT | RC_DIBTODEV
                case 88: case 90: ret = 96; break;
                }
                break;
            }
            switch (cap) {
            case 2:  ret = 2u; break;      // DT_RASDISPLAY
            case 8: ret = _win16_width; break;   // HORZRES
            case 10: ret = _win16_height; break; // VERTRES
            case 12: ret = 32u; break;     // BITSPIXEL
            case 14: ret = 1u; break;      // PLANES
            case 24: ret = 256u; break;    // NUMCOLORS (>2 -> color bitmaps!)
            case 88: case 90: ret = 96u; break;
            default: ret = 0u; break;
            }
            break;
        }
        case 87: { // GetStockObject(idx)
            ret = 0x8000u | (a.u16() & 0xFFu);
            break;
        }
        case 442: { // CreateDIBitmap(hdc, lpbmih, fdwInit, lpbInit, lpbmi, fuUsage)
            (void)a.u16();
            const uint32_t bmih_va = a.far_va();
            const uint32_t fdw_init = a.u32();
            const uint32_t bits_va = a.far_va();
            const uint32_t bmi_va = a.far_va();
            (void)a.u16();
            const uint32_t hdr_va = bmi_va ? bmi_va : bmih_va;
            if (hdr_va && gptr(hdr_va, 40u)) {
                const uint32_t bih_sz = rd32(hdr_va);
                const int32_t bw = static_cast<int32_t>(rd32(hdr_va + 4u));
                const int32_t bh = static_cast<int32_t>(rd32(hdr_va + 8u));
                const uint16_t bpp = rd16(hdr_va + 14u);
                const uint32_t clr_used = rd32(hdr_va + 32u);
                const int64_t ah64 = bh < 0 ? -static_cast<int64_t>(bh) : static_cast<int64_t>(bh);
                if (bih_sz >= 40u && bih_sz <= 124u && bw > 0 && bw <= 4096 && ah64 > 0 && ah64 <= 4096 &&
                    (bpp == 1u || bpp == 4u || bpp == 8u || bpp == 16u || bpp == 24u || bpp == 32u)) {
                    const uint32_t ah = static_cast<uint32_t>(ah64);
                    const uint64_t spitch = ((static_cast<uint64_t>(bw) * bpp + 31u) / 32u) * 4u;
                    const uint32_t max_pal = (bpp <= 8u) ? (1u << bpp) : 0u;
                    const uint32_t n_pal = (bpp <= 8u) ? (clr_used ? (clr_used < max_pal ? clr_used : max_pal) : max_pal)
                                                       : (clr_used < 256u ? clr_used : 256u);
                    const uint64_t hdr_total = static_cast<uint64_t>(bih_sz) + static_cast<uint64_t>(n_pal) * 4u;
                    const uint64_t bits_total = spitch * ah;
                    if (hdr_total <= 65536u && bits_total <= (16u << 20)) {
                        std::vector<uint8_t> tmp(static_cast<size_t>(hdr_total + bits_total), 0u);
                        if (const uint8_t* hp = gptr(hdr_va, static_cast<uint32_t>(hdr_total))) memcpy(tmp.data(), hp, static_cast<size_t>(hdr_total));
                        if ((fdw_init & 4u /* CBM_INIT */) && bits_va && bits_va < _arena_size) {
                            const uint64_t avail = _arena_size - bits_va;
                            const uint32_t cn = static_cast<uint32_t>(bits_total < avail ? bits_total : avail);
                            if (const uint8_t* bp = gptr(bits_va, cn)) memcpy(tmp.data() + hdr_total, bp, cn);
                        }
                        ret = create_bitmap_from_dib(tmp.data(), tmp.size(), 0u, static_cast<uint32_t>(hdr_total));
                    }
                }
            }
            break;
        }
        case 443: { // SetDIBitsToDevice(hdc, dx, dy, w, h, sx, sy, uStart, cScans, lpvBits, lpbmi, fuUsage)
            const auto* dc = get_handle(a.u16(), HandleKind::kDc);
            const auto* page = dc ? get_handle(dc->temp_bmp, HandleKind::kBitmap) : nullptr;
            const auto* d = page ? page->dib.get() : nullptr;
            const int32_t dx = a.s16(), dy = a.s16(), w = a.s16(), h = a.s16();
            const int32_t sx = a.s16(), sy = a.s16();
            (void)a.u16(); // uStart
            const uint16_t cscans = a.u16();
            const uint32_t bits_va = a.far_va();
            const uint32_t bmi_va = a.far_va();
            const bool indexed = a.u16() == 1; // DIB_PAL_COLORS uses a WORD lookup table.
            const auto* palette = dc ? get_handle(dc->palette_h, HandleKind::kPalette) : nullptr;
            if (w > 0 && h > 0 && bits_va && bmi_va && gptr(bmi_va, 40u)) {
                const uint32_t bih_sz = rd32(bmi_va);
                const int32_t bw = static_cast<int32_t>(rd32(bmi_va + 4u));
                const uint16_t bpp = rd16(bmi_va + 14u);
                const uint32_t clr_used = rd32(bmi_va + 32u);
                if (bih_sz >= 40u && bih_sz <= 124u && bw > 0 && bw <= 4096 &&
                    (bpp == 1u || bpp == 4u || bpp == 8u || bpp == 24u)) {
                    const uint32_t max_pal = (bpp <= 8u) ? (1u << bpp) : 0u;
                    const uint32_t n_pal = (bpp <= 8u) ? (clr_used ? (clr_used < max_pal ? clr_used : max_pal) : max_pal) : 0u;
                    const uint64_t pal_off = static_cast<uint64_t>(bmi_va) + bih_sz;
                    uint32_t pal32[256]{};
                    unsigned indices[256]{};
                    for (uint32_t i = 0; i < n_pal && i < 256u; ++i) {
                        indices[i] = i;
                        if (indexed) {
                            if (pal_off + i * 2 > 0xfffffffd || !gptr(pal_off + i * 2, 2)) break;
                            const unsigned index = rd16(pal_off + i * 2) & 255;
                            indices[i] = index;
                            const auto rgb = palette && index < palette->palette_entries.size()
                                                 ? palette->palette_entries[index] : _gdi_palette[index];
                            pal32[i] = 0xff000000u | rgb;
                            continue;
                        }
                        const uint64_t pe_va = pal_off + static_cast<uint64_t>(i) * 4u;
                        if (pe_va <= 0xFFFFFFFBu) {
                            if (const uint8_t* pe = gptr(static_cast<uint32_t>(pe_va), 4u)) {
                                pal32[i] = 0xFF000000u | (uint32_t{pe[2]} << 16) | (uint32_t{pe[1]} << 8) | pe[0];
                            }
                        }
                    }
                    const uint64_t spitch = ((static_cast<uint64_t>(bw) * bpp + 31u) / 32u) * 4u;
                    const uint32_t rows = cscans ? cscans : static_cast<uint32_t>(h);
                    const uint64_t total_bits = spitch * rows;
                    if (!d) ensure_pic(static_cast<uint32_t>(dx + w > 200 ? dx + w : 200),
                               static_cast<uint32_t>(dy + h > 200 ? dy + h : 200));
                    const auto width = d ? d->width : _pic.width, height = d ? d->height : _pic.height;
                    auto* pixels = d ? reinterpret_cast<uint32_t*>(gptr(d->bits_va, d->pitch * d->height)) : _pic.pixels.data();
                    const bool track = !d && _win16_animated && palette && dc->palette_h == _win16_realized;
                    if (track && (_win16_indices.size() != _pic.pixels.size() || _win16_index_width != width)) {
                        _win16_index_width = width;
                        _win16_indices.assign(_pic.pixels.size(), 256);
                    }
                    if (pixels && total_bits <= _arena_size && total_bits <= 0xFFFFF000ull) {
                        if (const uint8_t* bp = gptr(bits_va, static_cast<uint32_t>(total_bits))) {
                            for (int32_t y = 0; y < h; ++y) {
                                const int32_t dyy = dy + y;
                                const int32_t srow_idx = static_cast<int32_t>(rows) - 1 - (sy + y);
                                if (dyy < 0 || dyy >= static_cast<int32_t>(height) || srow_idx < 0 || srow_idx >= static_cast<int32_t>(rows)) continue;
                                const uint8_t* srow = bp + static_cast<size_t>(srow_idx) * static_cast<size_t>(spitch);
                                uint32_t* drow = pixels + static_cast<size_t>(dyy) * width;
                                for (int32_t x = 0; x < w; ++x) {
                                    const int32_t dxx = dx + x, sxx = sx + x;
                                    if (dxx < 0 || dxx >= static_cast<int32_t>(width) || sxx < 0 || sxx >= bw) continue;
                                    uint32_t px = 0xFF000000u;
                                    unsigned index = 256;
                                    if (bpp <= 8) {
                                        const unsigned bit = sxx * bpp;
                                        const auto value = (srow[bit / 8] >> (8 - bpp - bit % 8)) & ((1u << bpp) - 1);
                                        px = pal32[value];
                                        if (value < n_pal) index = indices[value];
                                    } else {
                                        px |= (uint32_t{srow[sxx * 3 + 2]} << 16) | (uint32_t{srow[sxx * 3 + 1]} << 8) | srow[sxx * 3];
                                    }
                                    if (track) {
                                        auto& stored = _win16_indices[dyy * width + dxx];
                                        stored = 256;
                                        if (index < palette->palette_entries.size() && (palette->palette_entries[index] & 0x01000000u) &&
                                            (indexed || (px & 0xffffff) == _win16_initial_rgb[index] || (px & 0xffffff) == _gdi_palette[index])) {
                                            stored = index;
                                            px = 0xff000000u | _gdi_palette[index];
                                        }
                                    }
                                    drow[dxx] = d ? Vm::little(px) : px;
                                }
                            }
                            if (!d && _allow_window && _window && dy + h > 0 && _paint_depth == 0u)
                                present_desktop(static_cast<uint32_t>(dy < 0 ? 0 : dy), static_cast<uint32_t>(dy + h));
                        }
                    }
                }
            }
            ret = cscans;
            break;
        }
        default: break;
        }
    } else if (tk.mod == "user" || tk.mod == "edit") {
        auto save_underlay = [&](uint16_t hwnd, WinWnd& win) {
            if (!win.win16_underlay.empty()) return;
            int32_t x, y;
            wnd_screen_origin(hwnd, x, y);
            y -= win.menu_height();
            const int left = std::max(0, x), top = std::max(0, y);
            const int right = std::min<int>(_pic.width, x + win.w), bottom = std::min<int>(_pic.height, y + win.h);
            if (right <= left || bottom <= top) return;
            const uint32_t width = right - left, height = bottom - top;
            win.underlay_x = left;
            win.underlay_y = top;
            win.underlay_width = width;
            win.win16_underlay.resize(size_t(width) * height);
            for (uint32_t row = 0; row < height; ++row)
                memcpy(win.win16_underlay.data() + row * width, _pic.pixels.data() + (top + row) * _pic.width + left,
                       width * sizeof(uint32_t));
        };
        auto hide_window = [&](uint16_t hwnd) {
            auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (!obj || !obj->wnd) return;
            auto& w = *obj->wnd;
            const bool visible = w.visible;
            w.visible = false;
            win16_activate(hwnd, false);
            // A queued paint for a hidden control can overwrite the newly exposed window.
            for (size_t i = _msg_queue.size(); i > 0; --i) {
                const auto& m = _msg_queue[i - 1];
                if (m.msg != 0x000f) continue;
                const auto* child = get_handle(m.hwnd, HandleKind::kWindow);
                if (m.hwnd == hwnd || (child && child->wnd && child->wnd->parent == hwnd)) erase_msg_at(i - 1);
            }
            if (!visible) return;
            // A modal loop can consume WM_PAINT without dispatching it. Restore
            // the pixels beneath the popup immediately, including the rows outside
            // the next dirty rectangle.
            if (w.underlay_width && w.underlay_x + w.underlay_width <= _pic.width && w.underlay_y < _pic.height) {
                const auto rows = std::min<size_t>(_pic.height - w.underlay_y, w.win16_underlay.size() / w.underlay_width);
                for (size_t y = 0; y < rows; ++y)
                    memcpy(_pic.pixels.data() + (w.underlay_y + y) * _pic.width + w.underlay_x,
                           w.win16_underlay.data() + y * w.underlay_width, w.underlay_width * sizeof(uint32_t));
                if (_window && rows) present_desktop(w.underlay_y, w.underlay_y + rows);
                std::vector<uint32_t>().swap(w.win16_underlay);
                w.underlay_width = 0;
            }
            if (w.style & 0x40000000u) return;
            // Repaint in stacking order to pick up changes while covered.
            for (const auto h : _win16_activation_order) {
                const auto* win = get_handle(h, HandleKind::kWindow);
                if (!win || !win->wnd || !win->wnd->visible) continue;
                WinMsg paint;
                paint.msg = 0x000f;
                paint.hwnd = h;
                push_msg(paint);
                for (const auto c : win->wnd->children) {
                    const auto* child = get_handle(c, HandleKind::kWindow);
                    if (!child || !child->wnd || child->wnd->parent != h || !child->wnd->visible ||
                        !(child->wnd->style & 0x40000000u))
                        continue;
                    paint.hwnd = c;
                    push_msg(paint);
                }
            }
        };
        switch (tk.ord) {
        case 1: { // MessageBox(hwnd, txt, cap, type)
            (void)a.u16();
            const std::string txt = read_cstr(a.far_va(), 512u);
            const std::string cap = read_cstr(a.far_va(), 128u);
            const uint16_t type = a.u16();
            fprintf(stderr, "vrtl[win16:MsgBox] [%s]: %s\n", cap.c_str(), txt.c_str());
            Win16Menu buttons;
            switch (type & 15) {
            case 1: buttons = {{0,1,"OK"}, {0,2,"Cancel"}}; break;
            case 2: buttons = {{0,3,"Abort"}, {0,4,"Retry"}, {0,5,"Ignore"}}; break;
            case 3: buttons = {{0,6,"Yes"}, {0,7,"No"}, {0,2,"Cancel"}}; break;
            case 4: buttons = {{0,6,"Yes"}, {0,7,"No"}}; break;
            case 5: buttons = {{0,4,"Retry"}, {0,2,"Cancel"}}; break;
            default: buttons = {{0,1,"OK"}}; break;
            }
            const int selected = win16_choose(machine, buttons, 0, 0, cap.empty() ? "Error" : cap, txt, (type >> 8) & 3);
            ret = selected < 0 ? 0 : buttons[selected].id;
            break;
        }
        case 5: { // InitApp
            const uint16_t instance = a.u16();
            ret = instance == _win16_dgroup_sel || !instance;
            break;
        }
        case 232: { // SetWindowPos
            const auto h = a.u16();
            (void)a.u16();
            const int x = a.s16(), y = a.s16(), w = a.s16(), height = a.s16();
            const auto flags = a.u16();
            auto* o = get_handle(h, HandleKind::kWindow);
            if (!o || !o->wnd) break;
            auto& wnd = *o->wnd;
            if (!(flags & 1)) { wnd.w = std::max(w,0); wnd.h = std::max(height,0); }
            if (!(flags & 2)) { wnd.x = x; wnd.y = y; }
            if (flags & 0x40) wnd.visible = true;
            if (flags & 0x80) wnd.visible = false;
            if (!wnd.parent && !(flags & 0x10)) win16_activate(h, wnd.visible);
            if (wnd.visible && !(flags & 8)) push_msg({h, 15});
            ret = 1;
            break;
        }
        case 31: case 36: case 37: case 45: case 58: {
            const auto hwnd = a.u16();
            auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (!obj || !obj->wnd) break;
            auto& w = *obj->wnd;
            if (tk.ord == 31) ret = !!(w.style & 0x20000000u);
            else if (tk.ord == 37) {
                const auto title = a.far_va();
                w.title = title ? read_cstr(title, 32767) : "";
                if (w.visible) push_msg({hwnd, 0xf});
                ret = 1;
            } else if (tk.ord == 45) {
                if (win16_proxy(hwnd)) {
                    ret = win16_send(hwnd, {Win16Packet::Show, 0, 1});
                    break;
                }
                if (w.parent) {
                    auto* parent = get_handle(w.parent, HandleKind::kWindow);
                    if (parent && parent->wnd) {
                        auto& list = parent->wnd->children;
                        auto it = std::find(list.begin(), list.end(), hwnd);
                        if (it != list.end()) { list.erase(it); list.push_back(hwnd); }
                    }
                } else if (w.visible) win16_activate(hwnd, true);
                ret = 1;
            } else {
                const auto dst = a.far_va();
                const auto n = a.s16();
                if (dst && n > 0 && gptr(dst, n)) ret = write_cstr(dst, n, tk.ord == 58 ? w.class_name : w.title);
            }
            break;
        }
        case 50: case 403: { // FindWindow / UnregisterClass
            uint16_t sel, off;
            a.far_raw(sel, off);
            std::string name;
            if (sel) name = to_lower(read_cstr(win16_far_to_va(sel, off), 256));
            else if (off) {
                auto it = _class_atoms.find(off);
                if (it == _class_atoms.end()) break;
                name = it->second;
            }
            auto title = tk.ord == 50 ? a.far_va() : 0;
            auto match = title ? to_lower(read_cstr(title, 32767)) : "";
            bool used = false;
            for (size_t i = 1; i < _handles.size(); ++i) {
                const auto& w = _handles[i].wnd;
                if (!w || ((sel || off) && w->class_name != name)) continue;
                used = true;
                if (tk.ord == 50 && !(w->style & 0x40000000u) && (!title || to_lower(w->title) == match)) {
                    ret = 256 + 4 * i;
                    break;
                }
            }
            if (tk.ord == 403 && !used) {
                auto it = _classes.find(name);
                if (it == _classes.end() || it->second.hinstance != a.u16()) break;
                _class_atoms.erase(it->second.atom);
                _classes.erase(it);
                ret = 1;
            }
            break;
        }
        case 61: { // ScrollWindow: intersect the source, destination and client clip.
            const uint16_t hwnd = a.u16();
            const int dx = a.s16(), dy = a.s16();
            const uint32_t rect = a.far_va(), clip = a.far_va();
            auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (!obj || !obj->wnd) break;
            int x, y;
            wnd_screen_origin(hwnd, x, y);
            int l = std::max(x, 0), t = std::max(y, 0);
            int r = std::min<int>(x + obj->wnd->w, _pic.width), b = std::min<int>(y + obj->wnd->h - obj->wnd->menu_height(), _pic.height);
            auto intersect = [&](uint32_t p) {
                if (!p || !gptr(p, 8)) return;
                l = std::max(l, x + int16_t(rd16(p)));
                t = std::max(t, y + int16_t(rd16(p+2)));
                r = std::min(r, x + int16_t(rd16(p+4)));
                b = std::min(b, y + int16_t(rd16(p+6)));
            };
            intersect(clip);
            intersect(rect);
            const int width = r - l - std::abs(dx), rows = b - t - std::abs(dy);
            if (width > 0 && rows > 0 && obj->wnd->visible) {
                for (int i = 0; i < rows; ++i) {
                    const int row = dy > 0 ? b - 1 - i : t + i;
                    auto* dst = _pic.pixels.data() + row * _pic.width + l + std::max(dx, 0);
                    memmove(dst, dst - dy * int(_pic.width) - dx, width * 4);
                }
                if (_window) present_desktop(t, b);
            }
            if (!rect) for (auto child : obj->wnd->children) {
                auto* c = get_handle(child, HandleKind::kWindow);
                if (c && c->wnd) { c->wnd->x += dx; c->wnd->y += dy; }
            }
            if (dx || dy) push_msg({hwnd, 0xf});
            ret = 1;
            break;
        }
        case 62: case 63: case 64: case 65: case 267: {
            const uint16_t hwnd = a.u16(), bar = a.u16();
            auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (!obj || !obj->wnd || bar > (tk.ord == 267 ? 3 : 2)) break;
            auto& w = *obj->wnd;
            auto& sb = w.scroll[bar == 3 ? 0 : bar];
            auto show = [&](unsigned which, bool visible) {
                w.scroll[which].shown = visible;
                if (which == 2) w.visible = visible;
                else {
                    const uint32_t bit = which ? 0x200000 : 0x100000;
                    w.style = visible ? w.style | bit : w.style & ~bit;
                }
            };
            if (tk.ord == 267) {
                const bool visible = a.u16() != 0;
                if (bar == 3) { show(0, visible); show(1, visible); }
                else show(bar, visible);
                ret = 1;
            } else if (tk.ord == 65) {
                const auto lo = a.far_va(), hi = a.far_va();
                if (!lo || !hi || !gptr(lo, 2) || !gptr(hi, 2)) break;
                wr16(lo, sb.min);
                wr16(hi, sb.max);
                ret = 1;
            } else if (tk.ord == 64) {
                const auto lo = a.s16(), hi = a.s16();
                if (hi < lo) break;
                sb.min = lo;
                sb.max = hi;
                sb.pos = std::clamp(sb.pos, lo, hi);
                if (bar != 2) show(bar, lo != hi);
                ret = 1;
            } else {
                ret = uint16_t(sb.pos);
                if (tk.ord == 62) sb.pos = std::clamp(a.s16(), sb.min, sb.max);
            }
            break;
        }
        case 74: case 80: { // CopyRect / UnionRect
            const auto dst = a.far_va(), src = a.far_va();
            if (!dst || !src || !gptr(dst, 8) || !gptr(src, 8)) break;
            if (tk.ord == 74) {
                memmove(_base + dst, _base + src, 8);
                ret = 1;
                break;
            }
            const auto other = a.far_va();
            if (!other || !gptr(other, 8)) break;
            auto empty = [&](uint32_t p) {
                return int16_t(rd16(p)) >= int16_t(rd16(p+4)) || int16_t(rd16(p+2)) >= int16_t(rd16(p+6));
            };
            if (empty(src) && empty(other)) { memset(_base + dst, 0, 8); break; }
            if (empty(src) || empty(other)) memmove(_base + dst, _base + (empty(src) ? other : src), 8);
            else for (int i = 0; i < 8; i += 2) {
                int16_t first = rd16(src+i), second = rd16(other+i);
                wr16(dst+i, i < 4 ? std::min(first, second) : std::max(first, second));
            }
            ret = 1;
            break;
        }
        case 118: {
            const auto name = to_lower(read_cstr(a.far_va(), 256));
            ret = win16_register_message(name);
            break;
        }
        case 168: _win16_blink = a.u16(); _win16_next_blink = tick_ms()+_win16_blink; ret = 1; break;
        case 169: ret = _win16_blink; break;
        case 163: case 164: case 165: case 166: case 167: {
            auto& c = _win16_caret;
            const auto hwnd = tk.ord == 163 || tk.ord >= 166 ? a.u16() : 0;
            if (tk.ord == 163 ? !get_handle(hwnd, HandleKind::kWindow) : !c.hwnd || (hwnd && hwnd != c.hwnd)) break;
            if (c.drawn) win16_toggle_caret();
            if (tk.ord == 163) {
                c = {};
                c.hwnd = hwnd;
                c.bitmap = a.u16();
                c.width = std::max<int>(1, a.s16());
                c.height = std::max<int>(1, a.s16());
                if (c.bitmap > 1) {
                    auto* bmp = get_handle(c.bitmap, HandleKind::kBitmap);
                    if (!bmp || !bmp->dib) { c = {}; break; }
                    c.width = bmp->dib->width;
                    c.height = bmp->dib->height;
                }
            } else if (tk.ord == 164) c = {};
            else if (tk.ord == 165) { c.x = a.s16(); c.y = a.s16(); }
            else c.show += tk.ord == 167 ? 1 : -1;
            if (c.show >= 0) win16_toggle_caret();
            ret = 1;
            break;
        }
        case 225: {
            const uint16_t task = a.u16();
            const auto proc = a.u32(), param = a.u32();
            if ((task && task != _win16_psp_sel) || !win16_far_to_va(proc >> 16, proc)) break;
            std::vector<uint16_t> list;
            for (size_t i = 1; i < _handles.size() && i < 16320; ++i) {
                const auto& w = _handles[i].wnd;
                if (w && !(w->style & 0x40000000u)) list.push_back(256 + i * 4);
            }
            if (!list.empty()) win16_enum_window(regs, proc, param, std::move(list));
            break;
        }
        case 266: {
            const auto limit = a.u16();
            if (limit && limit <= 4096 && limit >= _msg_queue.size()) {
                _win16_queue_limit = limit;
                ret = 1;
            }
            break;
        }
        case 284: { // Free percentage of USER/GDI handle capacity.
            const uint32_t used = _handles.size() - _free_handles.size();
            if (a.u16() <= 2) ret = 100 - std::min(100u, used * 100u / 4096u);
            break;
        }
        case 431: case 432: {
            const auto p = a.u32();
            auto convert = [&](uint8_t c) -> uint8_t {
                if (tk.ord == 431) {
                    if ((c >= 'a' && c <= 'z') || (c >= 224 && c != 247 && c != 255)) return c - 32;
                } else if ((c >= 'A' && c <= 'Z') || (c >= 192 && c < 223 && c != 215)) return c + 32;
                return c;
            };
            if (!(p >> 16)) ret = convert(p);
            else {
                const uint32_t va = win16_far_to_va(p >> 16, p);
                if (!va) break;
                const auto str = read_cstr(va, 65536u - uint16_t(p));
                for (size_t i = 0; i < str.size(); ++i) wr8(va + i, convert(str[i]));
                ret = p;
            }
            break;
        }
        case 471: {
            const auto first = to_lower(read_cstr(a.far_va(), 65536));
            const auto second = to_lower(read_cstr(a.far_va(), 65536));
            ret = first < second ? 0xffff : first > second;
            break;
        }
        case 6:  { // PostQuitMessage(code)
            _exit_code = a.s16();
            _quit_posted = true;
            WinMsg m; m.msg = 0x0012u; m.wparam = static_cast<uint32_t>(_exit_code);
            push_msg(m);
            break;
        }
        case 10: { // SetTimer(hwnd, id, elapse, proc)
            const uint16_t hwnd = a.u16(), id = a.u16(), ms = a.u16();
            const uint32_t proc = a.u32();
            const uint32_t interval = ms < 10u ? 10u : ms;
            const uint32_t now = tick_ms();
            for (WinTimer& t : _timers) {
                if (t.hwnd == hwnd && t.id == id) {
                    t.interval_ms = interval; t.next_fire_ms = now + interval; t.timer_proc = proc;
                    ret = id ? id : 1u;
                    goto done_dispatch;
                }
            }
            _timers.push_back({hwnd, id ? id : 1u, interval, now + interval, proc});
            ret = id ? id : 1u;
            break;
        }
        case 12: { // KillTimer(hwnd, id)
            const uint16_t hwnd = a.u16(), id = a.u16();
            for (size_t i = 0; i < _timers.size(); ++i) {
                if (_timers[i].hwnd == hwnd && _timers[i].id == id) { _timers.erase(_timers.begin() + static_cast<ptrdiff_t>(i)); break; }
            }
            ret = 1u;
            break;
        }
        case 13:
        case 15: ret = tick_ms(); break; // GetTickCount()
        case 18: { const uint16_t prev = _win16_capture_hwnd; _win16_capture_hwnd = a.u16(); ret = prev; break; }
        case 19: _win16_capture_hwnd = 0; ret = 1u; break;
        case 28:
        case 29: { // ClientToScreen / ScreenToClient
            const auto hwnd = a.u16();
            const auto pt = a.far_va();
            if (!pt || !gptr(pt, 4) || !get_handle(hwnd, HandleKind::kWindow)) break;
            int32_t x, y;
            wnd_screen_origin(hwnd, x, y);
            wr16(pt, rd16(pt) + (tk.ord == 28 ? x : -x));
            wr16(pt + 2, rd16(pt + 2) + (tk.ord == 28 ? y : -y));
            ret = 1;
            break;
        }
        case 272: { // IsZoomed
            auto* obj = get_handle(a.u16(), HandleKind::kWindow);
            ret = obj && obj->wnd && (obj->wnd->style & 0x01000000u);
            break;
        }
        case 32:
        case 33: { // GetWindowRect / GetClientRect
            const uint16_t hwnd = a.u16();
            const uint32_t rect = a.far_va();
            auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (!obj || !obj->wnd || !rect || !gptr(rect, 8)) break;
            int32_t x = 0, y = 0;
            if (tk.ord == 32) {
                wnd_screen_origin(hwnd, x, y);
                y -= obj->wnd->menu_height();
            }
            wr16(rect, x);
            wr16(rect + 2, y);
            wr16(rect + 4, x + obj->wnd->w);
            wr16(rect + 6, y + obj->wnd->h - (tk.ord == 33 ? obj->wnd->menu_height() : 0));
            ret = 1;
            break;
        }
        case 39: { // BeginPaint(hwnd, lpps)
            ++_paint_depth;
            const uint16_t hwnd = a.u16();
            const uint32_t ps_va = a.far_va();
            for (size_t i = _msg_queue.size(); i > 0; --i)
                if (_msg_queue[i - 1].hwnd == hwnd && _msg_queue[i - 1].msg == 15) erase_msg_at(i - 1);
            int32_t w = 200, h = 200;
            uint32_t cls_brush = 0;
            if (HandleObj* wo = get_handle(hwnd, HandleKind::kWindow); wo && wo->wnd) {
                w = wo->wnd->w > 0 ? wo->wnd->w : 200;
                h = wo->wnd->h > 0 ? wo->wnd->h - wo->wnd->menu_height() : 200;
                if (auto cit = _classes.find(wo->wnd->class_name); cit != _classes.end()) cls_brush = cit->second.hbrush;
            }
            ensure_pic(static_cast<uint32_t>(w), static_cast<uint32_t>(h));
            int32_t ox, oy;
            wnd_screen_origin(hwnd, ox, oy);
            const int left = std::max(0, ox), top = std::max(0, oy);
            const int right = std::min<int>(_pic.width, ox + w), bottom = std::min<int>(_pic.height, oy + h);
            // A popup may be shown before its owner's queued paint runs.
            if (auto* obj = get_handle(hwnd, HandleKind::kWindow);
                obj && obj->wnd && obj->wnd->visible && (obj->wnd->style & 0x80000000u))
                save_underlay(hwnd, *obj->wnd);
            if (cls_brush && _pic.width && _pic.height) {
                bool is_null = false;
                const uint32_t cr = resolve_brush_colorref(w16_stock_to_w32(static_cast<uint16_t>(cls_brush)), is_null);
                if (!is_null) {
                    const uint32_t argb = 0xFF000000u | ((cr & 0xFFu) << 16) | (cr & 0xFF00u) | ((cr >> 16) & 0xFFu);
                    for (int y = top; y < bottom && left < right; ++y) {
                        uint32_t* row = _pic.pixels.data() + size_t(y) * _pic.width;
                        std::fill(row + left, row + right, argb);
                    }
                }
            }
            HandleObj o; o.kind = HandleKind::kDc; o.aux0 = hwnd;
            const uint16_t hdc = static_cast<uint16_t>(alloc_handle(std::move(o)));
            if (ps_va && gptr(ps_va, 32u)) {
                memset(gptr(ps_va, 32u), 0, 32u);
                wr16(ps_va + 0u, hdc);
                wr16(ps_va + 2u, 1u); // fErase
                wr16(ps_va + 4u, 0u);
                wr16(ps_va + 6u, 0u);
                wr16(ps_va + 8u, static_cast<uint16_t>(w));
                wr16(ps_va + 10u, static_cast<uint16_t>(h));
            }
            ret = hdc;
            break;
        }
        case 40: { // EndPaint(hwnd, lpps)
            if (_paint_depth > 0u) --_paint_depth;
            const uint16_t painted = a.u16();
            const uint32_t ps_va = a.far_va();
            if (ps_va && gptr(ps_va, 2u)) (void)close_handle(rd16(ps_va));
            if (_allow_window && _pic.width && _pic.height) {
                if (!_window && Window::possible(_vm.ring()))
                    _window = std::make_unique<Window>(_vm.ring(), _gl_title.empty() ? "Win16" : _gl_title.c_str());
                win16_menu_bar(machine, regs, painted);
                if (_window) present_desktop(0u, ~0u);
            }
            ret = 1u;
            break;
        }
        case 41: { // CreateWindow(cls, title, style, x, y, w, h, parent, menu, inst, param)
            const std::string cls = to_lower(read_cstr(a.far_va(), 128u));
            const std::string title = read_cstr(a.far_va(), 256u);
            const uint32_t style = a.u32();
            const int16_t rx = a.s16(), ry = a.s16(), rw = a.s16(), rh = a.s16();
            const uint16_t parent = a.u16(), menu = a.u16(), hinst = a.u16();
            (void)a.u32(); // param
            auto w = std::make_unique<WinWnd>();
            w->class_name = cls;
            w->title = title;
            w->style = style;
            w->enabled = !(style & 0x08000000u);
            w->x = (rx == static_cast<int16_t>(0x8000)) ? 0 : rx;
            w->y = (ry == static_cast<int16_t>(0x8000)) ? 0 : ry;
            w->w = rw == static_cast<int16_t>(0x8000) ? _win16_width : std::max<int>(0, rw);
            w->h = rh == static_cast<int16_t>(0x8000) ? _win16_height : std::max<int>(0, rh);

            w->parent = parent;
            if (style & 0x40000000u) w->ctrl_id = menu;
            else if (_win16_menus.count(menu)) w->win16_menu = menu;
            w->hinstance = hinst;
            w->visible = (style & 0x10000000u) != 0u;
            if (_trace)
                fprintf(stderr, "window %s title %s size %d,%d visible %u\n", cls.c_str(), title.c_str(), w->w, w->h, w->visible);
            auto cit = _classes.find(cls);
            w->wndproc = (cit != _classes.end() && cit->second.wndproc) ? cit->second.wndproc : _win16_def_wndproc;
            const uint32_t wp = w->wndproc;
            ensure_pic(static_cast<uint32_t>(w->w), static_cast<uint32_t>(w->h));
            HandleObj ho; ho.kind = HandleKind::kWindow; ho.wnd = std::move(w);
            const uint16_t hwnd = static_cast<uint16_t>(alloc_handle(std::move(ho)));
            if (auto* par = get_handle(parent, HandleKind::kWindow); par && par->wnd) par->wnd->children.push_back(hwnd);
            if (hwnd && (style & 0x10000000u) && !(style & 0x40000000u)) {
                auto& order = _win16_activation_order;
                if (std::find(order.begin(), order.end(), hwnd) == order.end()) order.push_back(hwnd);
            }
            if (!_main_hwnd) { _main_hwnd = hwnd; _active_hwnd = hwnd; }
            ret = hwnd;
            if (wp && wp != _win16_def_wndproc) {
                set_ret(hwnd);
                win16_invoke_wndproc(regs, wp, hwnd, 0x0001u /* WM_CREATE */, 0u, 0u, true);
            }
            break;
        }
        case 42: { // ShowWindow(hwnd, cmd)
            const uint16_t hwnd = a.u16(), cmd = a.u16();
            if (win16_proxy(hwnd)) {
                ret = win16_send(hwnd, {Win16Packet::Show, 0, cmd});
                break;
            }
            if (_win16_child && hwnd == _main_hwnd) win16_peer_visible(cmd != 0);
            if (HandleObj* wo = get_handle(hwnd, HandleKind::kWindow); wo && wo->wnd) {
                auto& win = *wo->wnd;
                if (cmd == 2 || cmd == 6 || cmd == 7) win.style |= 0x20000000u;
                else if (cmd == 1 || cmd == 3 || cmd == 9) win.style &= ~0x20000000u;
                const auto old_w = win.w, old_h = win.h;
                if (cmd == 3 && !(win.style & 0x40000000u)) { // SW_SHOWMAXIMIZED
                    if (!win.restore_w) {
                        win.restore_x = win.x;
                        win.restore_y = win.y;
                        win.restore_w = win.w;
                        win.restore_h = win.h;
                    }
                    win.x = win.y = 0;
                    win.w = _win16_width;
                    win.h = _win16_height;
                    win.style |= 0x01000000u;
                } else if ((cmd == 1 || cmd == 9) && win.restore_w) {
                    win.x = win.restore_x;
                    win.y = win.restore_y;
                    win.w = win.restore_w;
                    win.h = win.restore_h;
                    win.restore_w = 0;
                    win.style &= ~0x01000000u;
                }
                if (old_w != win.w || old_h != win.h) {
                    const uint32_t size = (uint32_t(win.h - win.menu_height()) << 16) | uint16_t(win.w);
                    push_msg({hwnd, 0x0005u /* WM_SIZE */, cmd == 3 ? 2u : 0u, size, tick_ms(), 0, 0, 0});
                }
                if (_trace && cmd) fprintf(stderr, "placement %d %d %d %d %x %x\n", win.x, win.y, win.w, win.h, hwnd, win.style);
                // Child windows may draw directly through GetDC before WM_PAINT.
                if (cmd && !win.visible && (win.style & 0x40000000u)) save_underlay(hwnd, win);
                if (!cmd)
                    hide_window(hwnd);
                else
                    wo->wnd->visible = true;
                if (_trace) fprintf(stderr, "show %x cmd %u\n", hwnd, cmd);
                if (cmd && cmd != 4 && cmd != 8 && !(win.style & 0x40000000u)) win16_activate(hwnd, true);
                if (wo->wnd->visible) {
                    WinMsg pm; pm.hwnd = hwnd; pm.msg = 0x000Fu /* WM_PAINT */;
                    push_msg(pm);
                    for (auto child : wo->wnd->children) {
                        auto* ctrl = get_handle(child, HandleKind::kWindow);
                        if (ctrl && ctrl->wnd && ctrl->wnd->parent == hwnd && ctrl->wnd->visible) {
                            pm.hwnd = child;
                            push_msg(pm);
                        }
                    }
                }
            }
            ret = 1u;
            break;
        }
        case 258: {
            const uint16_t from = a.u16(), to = a.u16();
            const uint32_t pt = a.far_va(), count = a.u16();
            int32_t x1, y1, x2, y2;
            wnd_screen_origin(from, x1, y1);
            wnd_screen_origin(to, x2, y2);
            if (pt && gptr(pt, 4u * count))
                for (unsigned i = pt; i < pt + count * 4u; i += 4u) {
                    wr16(i, rd16(i) + x1 - x2);
                    wr16(i + 2, rd16(i + 2) + y1 - y2);
                }
            ret = (static_cast<uint32_t>(y1 - y2) << 16) | uint16_t(x1 - x2);
            break;
        }
        case 249: // GetAsyncKeyState, current down state
            pump_window_events_throttled();
            [[fallthrough]];
        case 106: ret = (_key_state[a.u16() & 255u] & 128u) ? 0x8000u : 0; break;
        case 17: { // GetCursorPos
            pump_window_events_throttled();
            const auto p = a.far_va();
            if (p && gptr(p, 4)) {
                wr16(p, _cursor_x);
                wr16(p + 2, _cursor_y);
                ret = 1;
            }
            break;
        }
        case 22: { // SetFocus
            const auto h = a.u16();
            const auto* target = get_handle(h, HandleKind::kWindow);
            if (h && (!target || !target->wnd || !target->wnd->enabled)) break;
            ret = _focus_hwnd;
            if (win16_proxy(h)) win16_send(h, {Win16Packet::Show, 0, 1});
            else _focus_hwnd = h;
            break;
        }
        case 23: ret = _focus_hwnd; break;
        case 34: { // EnableWindow
            auto* obj = get_handle(a.u16(), HandleKind::kWindow);
            const auto enabled = a.u16() != 0;
            if (obj && obj->wnd) {
                ret = !obj->wnd->enabled;
                obj->wnd->enabled = enabled;
                if (enabled)
                    obj->wnd->style &= ~0x08000000u;
                else
                    obj->wnd->style |= 0x08000000u;
            }
            break;
        }
        case 48: { // IsChild
            const auto parent = a.u16();
            auto h = a.u16();
            for (int depth = 0; parent && h && depth < 32; ++depth) {
                const auto* obj = get_handle(h, HandleKind::kWindow);
                if (!obj || !obj->wnd || !(obj->wnd->style & 0x40000000u)) break;
                h = obj->wnd->parent;
                if (h == parent) {
                    ret = 1;
                    break;
                }
            }
            break;
        }
        case 122: { // CallWindowProc
            const auto proc = a.u32();
            const auto hwnd = a.u16(), msg = a.u16(), wp = a.u16();
            const auto lp = a.u32();
            if (proc) win16_invoke_wndproc(regs, proc, hwnd, msg, wp, lp);
            break;
        }
        case 127: { // ValidateRect: retire whole-client paints only.
            const auto hwnd = a.u16();
            const auto p = a.far_va();
            const auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (!obj || !obj->wnd) break;
            if (!p || (gptr(p, 8) && int16_t(rd16(p)) <= 0 && int16_t(rd16(p + 2)) <= 0 && int16_t(rd16(p + 4)) >= obj->wnd->w &&
                       int16_t(rd16(p + 6)) >= obj->wnd->h)) {
                for (size_t i = _msg_queue.size(); i > 0; --i)
                    if (_msg_queue[i - 1].hwnd == hwnd && _msg_queue[i - 1].msg == 15) erase_msg_at(i - 1);
            }
            ret = 1;
            break;
        }
        case 129: { // GetClassWord
            const auto* obj = get_handle(a.u16(), HandleKind::kWindow);
            const auto index = a.s16();
            if (!obj || !obj->wnd) break;
            const auto it = _classes.find(obj->wnd->class_name);
            if (it == _classes.end()) break;
            const auto& cls = it->second;
            if (index == -32) ret = cls.atom;
            if (index == -26) ret = cls.style;
            if (index == -18) ret = cls.window_extra;
            if (index == -16) ret = cls.hinstance;
            if (index == -10) ret = cls.hbrush;
            break;
        }
        case 230:
        case 262: { // GetNextWindow / GetWindow
            const auto hwnd = a.u16(), cmd = a.u16();
            const auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (!obj || !obj->wnd) break;
            const auto& win = *obj->wnd;
            const bool child = (win.style & 0x40000000u) != 0;
            if (cmd == 4) {
                ret = child ? 0 : win.parent;
                break;
            }
            std::vector<uint16_t> siblings;
            if (cmd == 5 || child) {
                const auto parent = cmd == 5 ? hwnd : win.parent;
                const auto* p = get_handle(parent, HandleKind::kWindow);
                if (!p || !p->wnd) break;
                for (auto h : p->wnd->children) {
                    const auto* c = get_handle(h, HandleKind::kWindow);
                    if (c && c->wnd && c->wnd->parent == parent && (c->wnd->style & 0x40000000u)) siblings.push_back(h);
                }
            } else {
                for (auto it = _win16_activation_order.rbegin(); it != _win16_activation_order.rend(); ++it) {
                    const auto* w = get_handle(*it, HandleKind::kWindow);
                    if (w && w->wnd && !(w->wnd->style & 0x40000000u)) siblings.push_back(*it);
                }
            }
            if (siblings.empty()) break;
            if (cmd == 0 || cmd == 5) ret = siblings.front();
            if (cmd == 1) ret = siblings.back();
            for (size_t i = 0; i < siblings.size(); ++i) {
                if (siblings[i] != hwnd) continue;
                if (cmd == 2 && i + 1 < siblings.size()) ret = siblings[i + 1];
                if (cmd == 3 && i) ret = siblings[i - 1];
                break;
            }
            break;
        }

        case 46:
        case 49: {
            auto* wo = get_handle(a.u16(), HandleKind::kWindow);
            if (wo && wo->wnd) ret = tk.ord == 46 ? wo->wnd->parent : wo->wnd->visible;
            break;
        }
        case 47: ret = get_handle(a.u16(), HandleKind::kWindow) != nullptr; break;
        case 53: { // DestroyWindow
            const uint16_t hwnd = a.u16();
            if (win16_proxy(hwnd)) break;
            for (const auto& frame : _win16_cb_frames)
                if (frame.destroy_hwnd == hwnd) { set_ret(0); return true; }
            hide_window(hwnd);
            uint32_t wndproc = 0;
            uint32_t parent = 0;
            if (HandleObj* wo = get_handle(hwnd, HandleKind::kWindow); wo && wo->wnd) {
                wndproc = wo->wnd->wndproc;
                parent = wo->wnd->parent;
            }
            if (HandleObj* po = get_handle(parent, HandleKind::kWindow); po && po->wnd) {
                auto& ch = po->wnd->children;
                ch.erase(std::remove(ch.begin(), ch.end(), static_cast<uint32_t>(hwnd)), ch.end());
            }
            if (hwnd == _win16_capture_hwnd) _win16_capture_hwnd = 0;
            if (hwnd == _capture_hwnd) _capture_hwnd = 0;
            if (hwnd == _focus_hwnd) _focus_hwnd = 0;
            if (hwnd == _active_hwnd) _active_hwnd = _main_hwnd;
            if (hwnd == _main_hwnd) { _main_hwnd = 0; if (_active_hwnd == hwnd) _active_hwnd = 0; }
            for (size_t i = 0; i < _timers.size();) {
                if (_timers[i].hwnd == hwnd) _timers.erase(_timers.begin() + static_cast<ptrdiff_t>(i));
                else ++i;
            }
            for (size_t i = 0; i < _msg_queue.size();) {
                if (_msg_queue[i].hwnd == hwnd) erase_msg_at(i);
                else ++i;
            }
            if (wndproc && wndproc != _win16_def_wndproc) {
                set_ret(1u);
                win16_invoke_wndproc(regs, wndproc, hwnd, 0x0002u /* WM_DESTROY */, 0u, 0u, true);
            }
            // WM_DESTROY still needs access to the window's extra bytes.
            if (_win16_cb_frames.size() > cb_before)
                _win16_cb_frames.back().destroy_hwnd = hwnd;
            else
                win16_release_window(hwnd);
            ret = 1u;
            break;
        }
        case 56: { // MoveWindow(hwnd, x, y, w, h, repaint)
            const uint16_t hwnd = a.u16();
            const int16_t x = a.s16(), y = a.s16(), w = a.s16(), h = a.s16();
            const uint16_t repaint = a.u16();
            if (HandleObj* wo = get_handle(hwnd, HandleKind::kWindow); wo && wo->wnd) {
                wo->wnd->x = x; wo->wnd->y = y;
                if (w > 0) wo->wnd->w = w;
                if (h > 0) wo->wnd->h = h;
                if (repaint) {
                    WinMsg pm; pm.hwnd = hwnd; pm.msg = 0x000Fu;
                    push_msg(pm);
                }
            }
            ret = 1u;
            break;
        }
        case 57: { // RegisterClass(lpwc)
            const uint32_t wc = a.far_va();
            if (!wc || !gptr(wc, 26u)) { ret = 0; break; }
            WinClass c;
            c.style = rd16(wc + 0u);
            c.window_extra = rd16(wc + 8u);
            c.wndproc = rd32(wc + 2u); // off16 | (sel16 << 16)
            c.hinstance = rd16(wc + 10u);
            c.hbrush = rd16(wc + 16u);
            const uint16_t cname_off = rd16(wc + 22u), cname_sel = rd16(wc + 24u);
            c.name = to_lower(read_cstr(win16_far_to_va(cname_sel, cname_off), 128u));
            if (c.name.empty()) c.name = "win16cls";
            c.atom = _next_class_atom++;
            _classes[c.name] = c;
            _class_atoms[c.atom] = c.name;
            ret = c.atom;
            break;
        }
        case 66: { // GetDC(hwnd)
            HandleObj o; o.kind = HandleKind::kDc; o.aux0 = a.u16();
            ret = alloc_handle(std::move(o));
            break;
        }
        case 68: { // ReleaseDC(hwnd, hdc)
            (void)a.u16();
            ret = close_handle_kind(a.u16(), kind_bit(HandleKind::kDc)) ? 1u : 0u;
            break;
        }
        case 72: { // SetRect(lprc, l, t, r, b)
            const uint32_t rva = a.far_va();
            const int16_t l = a.s16(), t = a.s16(), r = a.s16(), b = a.s16();
            if (rva && gptr(rva, 8u)) {
                wr16(rva + 0u, static_cast<uint16_t>(l));
                wr16(rva + 2u, static_cast<uint16_t>(t));
                wr16(rva + 4u, static_cast<uint16_t>(r));
                wr16(rva + 6u, static_cast<uint16_t>(b));
            }
            ret = 1u;
            break;
        }
        case 76: { // PtInRect(lprc, pt)
            const uint32_t rva = a.far_va();
            const uint32_t pt = a.u32();
            const int16_t px = static_cast<int16_t>(pt & 0xFFFFu);
            const int16_t py = static_cast<int16_t>((pt >> 16) & 0xFFFFu);
            if (rva && gptr(rva, 8u)) {
                const int16_t l = static_cast<int16_t>(rd16(rva + 0u));
                const int16_t t = static_cast<int16_t>(rd16(rva + 2u));
                const int16_t r = static_cast<int16_t>(rd16(rva + 4u));
                const int16_t b = static_cast<int16_t>(rd16(rva + 6u));
                ret = (px >= l && px < r && py >= t && py < b) ? 1u : 0u;
            }
            break;
        }
        case 77:
        case 78: { // OffsetRect, InflateRect
            const uint32_t dst = a.far_va();
            const int16_t dx = a.s16(), dy = a.s16();
            if (!dst || !gptr(dst, 8)) break;
            for (unsigned i = 0; i < 8; i += 4) {
                const int sign = tk.ord == 78 && !i ? -1 : 1;
                wr16(dst + i, rd16(dst + i) + sign * dx);
                wr16(dst + i + 2, rd16(dst + i + 2) + sign * dy);
            }
            ret = 1;
            break;
        }
        case 79: { // IntersectRect
            const uint32_t dst = a.far_va(), x = a.far_va(), y = a.far_va();
            if (!dst || !x || !y || !gptr(dst, 8) || !gptr(x, 8) || !gptr(y, 8)) break;
            auto coord = [&](uint32_t va) { return static_cast<int16_t>(rd16(va)); };
            const int16_t l = std::max(coord(x), coord(y)), t = std::max(coord(x + 2), coord(y + 2));
            const int16_t r = std::min(coord(x + 4), coord(y + 4)), b = std::min(coord(x + 6), coord(y + 6));
            if (l >= r || t >= b)
                memset(_base + dst, 0, 8);
            else {
                wr16(dst, l);
                wr16(dst + 2, t);
                wr16(dst + 4, r);
                wr16(dst + 6, b);
                ret = 1;
            }
            break;
        }
        case 81: // FillRect
        case 83: // FrameRect
        case 84: { // DrawIcon
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            if (!dc) break;
            auto* bmp = get_handle(dc->aux1, HandleKind::kBitmap);
            auto* d = bmp ? bmp->dib.get() : nullptr;
            if (d && d->bpp != 32 && d->bpp != 8) break;
            auto* pixels = d ? gptr(d->bits_va, d->pitch * d->height) : reinterpret_cast<uint8_t*>(_pic.pixels.data());
            if (!pixels) break;
            int32_t ox = 0, oy = 0;
            if (!d) wnd_screen_origin(dc->aux0, ox, oy);
            const int width = d ? d->width : _pic.width, height = d ? d->height : _pic.height;
            const auto pitch = d ? d->pitch : width * 4;
            const auto row = [&](int y) { return pixels + (d && !d->top_down ? height - 1 - y : y) * pitch; };
            const bool indexed = d && d->bpp == 8;
            const auto order = [&](uint32_t c) { return d ? Vm::little(c) : c; };
            if (tk.ord != 84) {
                const uint32_t rc = a.far_va();
                const auto brush = w16_stock_to_w32(a.u16());
                if (!rc || !gptr(rc, 8)) break;
                bool hollow = false;
                const auto color = swap_red_blue(resolve_brush_colorref(brush, hollow)) | 0xff000000u;
                if (hollow) break;
                const auto index = indexed ? nearest_rgb(d->palette, 256, color) : 0;
                const int l = int16_t(rd16(rc)) + ox, r = int16_t(rd16(rc + 4)) + ox;
                const int t = int16_t(rd16(rc + 2)) + oy, b = int16_t(rd16(rc + 6)) + oy;
                auto fill = [&](int y, int left, int right) {
                    left = std::max(0, left);
                    right = std::min(width, right);
                    if (left >= right) return;
                    if (indexed) memset(row(y) + left, index, right - left);
                    else {
                        auto* scan = reinterpret_cast<uint32_t*>(row(y));
                        std::fill(scan + left, scan + right, order(color));
                    }
                };
                for (int y = std::max(0, t); y < std::min(height, b) && l < r; ++y) {
                    if (tk.ord == 81 || y == t || y == b - 1) fill(y, l, r);
                    else { fill(y, l, l + 1); fill(y, r - 1, r); }
                }
                ret = 1;
                break;
            }
            ox += a.s16();
            oy += a.s16();
            const auto* icon = get_handle(a.u16(), HandleKind::kIcon);
            if (!icon) break;
            const auto dib = icon->aux0;
            const unsigned w = dib ? rd32(dib + 4) : 32, h = dib ? rd32(dib + 8) / 2 : 32;
            const unsigned depth = dib ? rd16(dib + 14) : 1;
            if (!w || !h || h > 256 || (depth != 1 && depth != 4 && depth != 8 && depth != 24 && depth != 32)) break;
            const unsigned colors = depth <= 8 ? 1u << depth : 0;
            const auto stride = (w * depth + 31) / 32 * 4, mask_stride = (w + 31) / 32 * 4;
            const auto offset = 40 + colors * 4;
            if (dib && (rd32(dib + 16) || offset + (stride + mask_stride) * h > icon->aux1)) break;
            for (int y = 0; y < 32; ++y) {
                if (oy + y < 0 || oy + y >= height) continue;
                auto* dst = row(oy + y);
                const auto sy = h - 1 - y * h / 32;
                const auto src = dib + offset + sy * stride;
                const auto mask = dib + offset + h * stride + sy * mask_stride;
                for (int x = 0; x < 32; ++x) {
                    if (ox + x < 0 || ox + x >= width) continue;
                    const auto sx = x * w / 32;
                    auto color = indexed ? d->palette[dst[ox + x]] : order(reinterpret_cast<uint32_t*>(dst)[ox + x]);
                    if (!dib && icon->aux2 >= 32513 && icon->aux2 <= 32516) {
                        const int dx = int(x)-15, dy = int(y)-15, r2 = dx*dx + dy*dy;
                        const auto stock = icon->aux2;
                        if (stock == 32515) {
                            if (y < 2 || y > 28 || 2*std::abs(dx) > int(y)) continue;
                            color = (std::abs(dx) <= 1 && ((y >= 10 && y <= 20) || y == 24)) ? 0 : 0xffdf00;
                        } else {
                            if (r2 > 196) continue;
                            bool ink = stock == 32513 ? std::abs(dx) <= 7 && std::abs(std::abs(dx)-std::abs(dy)) <= 2
                                : stock == 32514 ? (dy < 0 && (dx*dx+(dy+5)*(dy+5) >= 12 && dx*dx+(dy+5)*(dy+5) <= 30) &&
                                                    (dx >= 0 || dy <= -5)) || (std::abs(dx) <= 1 && (std::abs(dy) <= 3 || dy == 7))
                                : std::abs(dx) <= 1 && ((dy >= -3 && dy <= 8) || dy == -7);
                            color = ink ? 0xffffff : stock == 32513 ? 0xc00000 : 0x0040aa;
                        }
                    } else if (!dib) {
                        if (x < 2 || x > 29 || y < 2 || y > 29) continue;
                        color = (x == 2 || x == 29 || y == 2 || y == 29) ? 0 : y < 9 ? 0x000080 : 0xffffff;
                    } else {
                        if (!(_base[mask + sx / 8] & (0x80 >> (sx & 7)))) color = 0;
                        if (colors) {
                            const auto bit = sx * depth;
                            const auto i = (_base[src + bit / 8] >> (8 - depth - bit % 8)) & (colors - 1);
                            color ^= rd32(dib + 40 + i * 4);
                        } else {
                            const auto p = src + sx * (depth / 8);
                            color ^= rd16(p) | uint32_t(_base[p + 2]) << 16;
                        }
                    }
                    if (indexed) dst[ox + x] = nearest_rgb(d->palette, 256, color);
                    else reinterpret_cast<uint32_t*>(dst)[ox + x] = order(0xff000000u | color);
                }
            }
            ret = 1;
            break;
        }
        case 85: { // DrawText
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            const auto src = a.far_va();
            const int count = a.s16();
            const auto rc = a.far_va();
            const unsigned fmt = a.u16();
            if (!dc || !src || !rc || !gptr(rc, 8)) break;
            const auto text = read_cstr(src, count < 0 ? 1024 : std::min(count, 1024));
            const int l = int16_t(rd16(rc)), t = int16_t(rd16(rc + 2)), r = int16_t(rd16(rc + 4)), b = int16_t(rd16(rc + 6));
            const auto* face = get_handle(dc->font_h, HandleKind::kFont);
            const int scale = (b - t >= 15 && r - l >= int(text.size()) * 12) ? 2 : 1;
            const int fh = face && face->aux0 ? face->aux0 : 16;
            auto* tf = fh <= 96 ? selected_face(face) : nullptr;
            const int tw = tf ? tf->measure(text, fh) : int(text.size()) * 6 * scale, th = tf ? fh : 7 * scale;
            ret = th;
            if (fmt & 1024) {
                wr16(rc + 4, l + tw);
                wr16(rc + 6, t + th);
                break;
            }
            int x = (fmt & 1) ? (l + r - tw) / 2 : (fmt & 2) ? r - tw : l;
            int y = (fmt & 4) ? (t + b - th) / 2 : (fmt & 8) ? b - th : t;
            if (dc->text_align & 1u) { // TA_UPDATECP
                // A partial repaint can clip either edge of the text. Keep
                // the glyph origin set by MoveToEx across the clipped run.
                x = dc->cur_x;
                y = dc->cur_y;
                dc->cur_x = static_cast<int16_t>(x + tw);
            }
            if (_trace) fprintf(stderr, "DRAW %s (%d,%d) %x %x\n", text.c_str(), x, y, dc->text_color, fmt);
            draw_run(*dc, tf, fh, scale, text, x, y, l, t, r, b, false);
            break;
        }
        case 87: ret = 2u; break; // DialogBox -> IDCANCEL (headless/stub)
        case 88: { // EndDialog
            const auto hwnd = a.u16(), result = a.u16();
            for (const auto& f : _win16_cb_frames) {
                if (!f.file_dialog || f.file_dialog->hwnd != hwnd) continue;
                f.file_dialog->ended = true;
                f.file_dialog->accepted = result != 0;
                break;
            }
            ret = 1;
            break;
        }
        case 91: { // GetDlgItem
            const auto parent = a.u16();
            ret = dlg_item(parent, a.u16());
            break;
        }
        case 100: { // DlgDirList: Win16 file dialogs enumerate drives via hidden list boxes.
            const auto parent = a.u16();
            const auto spec = read_cstr(a.far_va(), 260);
            const auto id = a.u16();
            (void)a.u16(); // static path label
            const auto flags = a.u16();
            const auto hwnd = dlg_item(parent, id);
            auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (_trace) fprintf(stderr, "DlgDirList %x id=%x list=%x flags=%x path=%s\n", parent, id, hwnd, flags, spec.c_str());
            if (!obj || !obj->wnd) break;
            auto& list = obj->wnd->list_items;
            list.clear();
            if (!(flags & 0xc000) || (flags & 0x37)) {
                auto slash = spec.find_last_of("/\\");
                const auto pattern = spec.substr(slash + 1);
                FindState found;
                win_find_entries(slash == std::string::npos ? "" : spec.substr(0, slash + 1),
                                 pattern.empty() || pattern == "*.*" ? "*" : pattern, found);
                for (const auto& e : found.entries) {
                    if (e.attrs & 0x10) {
                        if (flags & 0x10) list.push_back("[" + to_lower(e.name) + "]");
                    } else if (!(flags & 0x8000) || (e.attrs & flags & 0x27))
                        list.push_back(to_lower(e.name));
                }
            }
            if (flags & 0x4000) {
                for (unsigned i = 0; i < 26; ++i)
                    if (!_drives[i].host_dir.empty()) list.push_back(std::string("[-") + char('a' + i) + "-]");
            }
            ret = 1;
            break;
        }
        case 92:
        case 93: { // SetDlgItemText, GetDlgItemText
            const auto hwnd = a.u16(), id = a.u16();
            const auto ptr = a.far_va();
            auto* child = get_handle(dlg_item(hwnd, id), HandleKind::kWindow);
            if (!child || !child->wnd) break;
            if (tk.ord == 92) {
                child->wnd->title = read_cstr(ptr);
                ret = 1;
            } else ret = write_cstr(ptr, a.u16(), child->wnd->title);
            break;
        }
        case 94: ret = 1u; break; // SetDlgItemInt
        case 95: ret = 0u; break; // GetDlgItemInt
        case 107: { // DefWindowProc(hwnd, msg, wp, lp)
            const uint16_t hwnd = a.u16(), msg = a.u16(), wp = a.u16();
            const uint32_t lp = a.u32();
            if (tk.mod == "edit") {
                auto* obj = get_handle(hwnd, HandleKind::kWindow);
                if (!obj || !obj->wnd) break;
                auto& w = *obj->wnd;
                bool repaint = msg == 0x000f || msg == 0x0102 || msg == 0x000c;
                if (msg == 0x0030) { // WM_SETFONT
                    w.edit_font = wp;
                    repaint = (lp & 0xffffu) != 0;
                } else if (msg == 0x0031) { // WM_GETFONT
                    ret = w.edit_font;
                } else if (msg == 0x000c) { // WM_SETTEXT
                    w.title = lp ? read_cstr(win16_far_to_va(lp >> 16, lp), 32767) : "";
                    ret = 1;
                } else if (msg == 0x000d) { // WM_GETTEXT
                    const auto dst = win16_far_to_va(lp >> 16, lp);
                    if (dst && wp) ret = write_cstr(dst, wp, w.title);
                } else if (msg == 0x000e) {
                    ret = w.title.size();
                } else if (msg == 0x0415) { // EM_LIMITTEXT
                    w.edit_limit = wp ? wp : 32767;
                } else if (msg == 0x0102) {
                    if (wp == 8 && !w.title.empty()) w.title.pop_back();
                    if (wp >= 32 && wp < 127 && w.title.size() < w.edit_limit) w.title += static_cast<char>(wp);
                }
                // WM_SETTEXT can arrive before the dialog saves its background.
                auto* parent = get_handle(w.parent, HandleKind::kWindow);
                if (repaint && w.visible &&
                    (!parent || !parent->wnd || parent->wnd->visible)) {
                    int32_t x = 0, y = 0;
                    wnd_screen_origin(hwnd, x, y);
                    const int left = std::max(0, x), top = std::max(0, y);
                    const int right = std::min<int>(_pic.width, x + w.w), bottom = std::min<int>(_pic.height, y + w.h);
                    if (left < right && top < bottom) {
                        const int border = (w.style & 0x00800000u) ? 1 : 0; // WS_BORDER
                        auto* pixels = _pic.pixels.data();
                        for (int row = top; row < bottom; ++row) {
                            auto* line = pixels + row * _pic.width;
                            const bool edge = border && (row == y || row == y + w.h - 1);
                            std::fill(line + left, line + right, edge ? 0xff000000u : 0xffffffffu);
                            if (border && left == x) line[left] = 0xff000000u;
                            if (border && right == x + w.w) line[right - 1] = 0xff000000u;
                        }
                        const auto* font = get_handle(w.edit_font, HandleKind::kFont);
                        const int fh = font && font->aux0 ? font->aux0 : 16;
                        auto* tf = fh <= 96 ? selected_face(font) : nullptr;
                        const int scale = fh >= 14 ? 2 : 1;
                        const int th = tf ? fh : 7 * scale;
                        const int tw = tf ? tf->measure(w.title, fh) : int(w.title.size()) * 6 * scale;
                        const int tx = x + border + 2, ty = y + (w.h - th) / 2;
                        auto* bits = reinterpret_cast<uint8_t*>(pixels);
                        if (tf)
                            win16_text(*tf, fh, w.title, tx, ty, left + border, top + border, right - border, bottom - border,
                                       0, bits, _pic.width, _pic.height, _pic.width * 4, true, nullptr, false);
                        else
                            gdi_draw_text_pixels(bits, _pic.width, _pic.height, _pic.width * 4, 32, true, tx, ty,
                                                 left + border, top + border, right - border, bottom - border,
                                                 w.title, Vm::little(0xff000000u), 0xffffffffu, false, scale);
                        if (_focus_hwnd == hwnd && tx + tw >= left + border && tx + tw < right - border) {
                            for (int row = std::max(ty, top + border); row < std::min(ty + th, bottom - border); ++row)
                                pixels[row * _pic.width + tx + tw] = 0xff000000u;
                        }
                        present_pic_band(top, bottom, false);
                    }
                }
                break;
            }
            if (msg == 0x0010u /* WM_CLOSE */) {
                if (HandleObj* wo = get_handle(hwnd, HandleKind::kWindow); wo && wo->wnd && wo->wnd->wndproc) {
                    set_ret(0u);
                    win16_invoke_wndproc(regs, wo->wnd->wndproc, hwnd, 0x0002u /* WM_DESTROY */, 0u, 0u, true);
                }
            } else if (msg == 0x0002u && hwnd == _main_hwnd) {
                _quit_posted = true;
                WinMsg qm; qm.msg = 0x0012u;
                push_msg(qm);
            } else if (msg == 0x0014u /* WM_ERASEBKGND */) {
                ret = 1u;
            }
            (void)wp;
            break;
        }
        case 108: { // GetMessage(lpmsg, hwnd, min, max)
            const uint32_t mva = a.far_va();
            (void)a.u16(); (void)a.u16(); (void)a.u16();
            _media.pump(*this);
            while (_msg_queue.empty() && !machine.stopped() && !_quit_posted) {
                win16_poll_peers();
                pump_window_events();
                _media.pump(*this);
                pump_timers();
                if (!_msg_queue.empty()) break;
                if (fire_mm_timer()) {
                    // Resume the blocked GetMessage thunk with its arguments intact.
                    _win16_cb_frames.back().saved_rip = (w16_id + 1u) * 16u;
                    return true;
                }
                uint32_t wait_ms = 5u;
                if (!_timers.empty()) {
                    const uint32_t now = tick_ms();
                    for (const WinTimer& t : _timers) {
                        const int32_t rem = static_cast<int32_t>(t.next_fire_ms - now);
                        if (rem <= 0) { wait_ms = 1u; break; }
                        if (static_cast<uint32_t>(rem) < wait_ms) wait_ms = static_cast<uint32_t>(rem);
                    }
                }
                timespec ts{0, static_cast<long>(wait_ms) * 1'000'000L};
                nanosleep(&ts, nullptr);
            }
            if (_msg_queue.empty()) {
                ret = 0u;
                break;
            }
            const WinMsg m = _msg_queue.front();
            _msg_queue.pop_front();
            if (mva && gptr(mva, 18u)) {
                wr16(mva + 0u, static_cast<uint16_t>(m.hwnd ? m.hwnd : _main_hwnd));
                wr16(mva + 2u, static_cast<uint16_t>(m.msg));
                wr16(mva + 4u, static_cast<uint16_t>(m.wparam));
                wr32(mva + 6u, m.lparam);
                wr32(mva + 10u, m.time ? m.time : tick_ms());
                wr16(mva + 14u, static_cast<uint16_t>(m.pt_x));
                wr16(mva + 16u, static_cast<uint16_t>(m.pt_y));
            }
            ret = (m.msg == 0x0012u) ? 0u : 1u;
            break;
        }
        case 109: { // PeekMessage(lpmsg, hwnd, min, max, rem)
            const uint32_t mva = a.far_va();
            (void)a.u16(); (void)a.u16(); (void)a.u16();
            const uint16_t rem = a.u16();
            pump_window_events_throttled();
            _media.pump(*this);
            pump_timers();
            if (_msg_queue.empty()) {
                if (++_empty_peeks >= 64u) {
                    _empty_peeks = 0u;
                    timespec ts{0, 1'000'000L};
                    nanosleep(&ts, nullptr);
                }
                ret = 0u;
                break;
            }
            _empty_peeks = 0u;
            const WinMsg m = _msg_queue.front();
            if (rem & 1u) _msg_queue.pop_front();
            if (mva && gptr(mva, 18u)) {
                wr16(mva + 0u, static_cast<uint16_t>(m.hwnd ? m.hwnd : _main_hwnd));
                wr16(mva + 2u, static_cast<uint16_t>(m.msg));
                wr16(mva + 4u, static_cast<uint16_t>(m.wparam));
                wr32(mva + 6u, m.lparam);
                wr32(mva + 10u, m.time ? m.time : tick_ms());
                wr16(mva + 14u, static_cast<uint16_t>(m.pt_x));
                wr16(mva + 16u, static_cast<uint16_t>(m.pt_y));
            }
            ret = 1u;
            break;
        }
        case 110: { // PostMessage(hwnd, msg, wp, lp)
            WinMsg m;
            m.hwnd = a.u16(); m.msg = a.u16(); m.wparam = a.u16(); m.lparam = a.u32();
            if (win16_proxy(m.hwnd)) {
                ret = win16_send(m.hwnd, {Win16Packet::Message, uint16_t(m.msg), uint16_t(m.wparam), m.lparam});
                break;
            }
            push_msg(m);
            ret = 1u;
            break;
        }
        case 101: // SendDlgItemMessage
        case 111: { // SendMessage(hwnd, msg, wp, lp)
            uint16_t hwnd = a.u16();
            if (tk.ord == 101) hwnd = dlg_item(hwnd, a.u16());
            const uint16_t msg = a.u16(), wp = a.u16();
            const uint32_t lp = a.u32();
            auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (obj && obj->wnd && obj->wnd->class_name == "listbox") {
                auto& list = obj->wnd->list_items;
                if (msg == 0x40c) ret = list.size(); // LB_GETCOUNT
                else if (msg == 0x405) list.clear(); // LB_RESETCONTENT
                else if (msg == 0x40a || msg == 0x40b) { // LB_GETTEXT / LB_GETTEXTLEN
                    ret = 0xffffffffu;
                    if (wp < list.size()) {
                        const auto& item = list[wp];
                        const auto dst = win16_far_to_va(lp >> 16, lp);
                        if (msg == 0x40b || (dst && gptr(dst, item.size() + 1))) {
                            if (msg == 0x40a) write_cstr(dst, item.size() + 1, item);
                            ret = item.size();
                        }
                    }
                }
                break;
            }
            if (HandleObj* wo = get_handle(hwnd, HandleKind::kWindow); wo && wo->wnd && wo->wnd->wndproc &&
                wo->wnd->wndproc != _win16_def_wndproc) {
                win16_invoke_wndproc(regs, wo->wnd->wndproc, hwnd, msg, wp, lp, false);
            }
            break;
        }
        case 113: { // TranslateMessage(lpmsg)
            const uint32_t mva = a.far_va();
            if (mva && gptr(mva, 18u) && rd16(mva + 2u) == 0x0100u /* WM_KEYDOWN */) {
                const uint16_t hwnd = rd16(mva + 0u);
                const uint16_t vk = rd16(mva + 4u);
                const uint32_t lp = rd32(mva + 6u);
                uint32_t ch = 0;
                if (vk >= 'A' && vk <= 'Z') ch = (_key_state[0x10] & 0x80u) ? vk : (vk + 32u);
                else if (vk >= '0' && vk <= '9') ch = vk;
                else if (vk == 0x20u || vk == 0x0Du || vk == 0x08u || vk == 0x09u || vk == 0x1Bu) ch = vk;
                if (ch && _msg_queue.size() < _win16_queue_limit) {
                    _msg_queue.push_front({hwnd, 0x0102u /* WM_CHAR */, ch, lp, tick_ms(), _cursor_x, _cursor_y, 0});
                    ret = 1u;
                }
            }
            break;
        }
        case 114: { // DispatchMessage(lpmsg)
            const uint32_t mva = a.far_va();
            if (mva && gptr(mva, 18u)) {
                const uint16_t hwnd = rd16(mva + 0u);
                const uint16_t msg  = rd16(mva + 2u);
                const uint16_t wp   = rd16(mva + 4u);
                const uint32_t lp   = rd32(mva + 6u);
                // Keep clicks in the non-client menu out of guest client handlers.
                if (msg == 0x201 || msg == 0x202) {
                    auto* obj = get_handle(hwnd, HandleKind::kWindow);
                    const int mx = int16_t(rd16(mva+14)), my = int16_t(rd16(mva+16));
                    if (obj && obj->wnd && mx >= obj->wnd->x && mx < obj->wnd->x + obj->wnd->w &&
                        my >= obj->wnd->y && my < obj->wnd->y + obj->wnd->menu_height()) {
                        if (msg == 0x202) win16_menu_bar(machine, regs, hwnd, true, mx, my);
                        break;
                    }
                }
                if (msg == 0x0113u /* WM_TIMER */ && lp != 0u) {
                    win16_invoke_wndproc(regs, lp, hwnd, msg, wp, tick_ms(), false);
                } else if (HandleObj* wo = get_handle(hwnd, HandleKind::kWindow); wo && wo->wnd && wo->wnd->wndproc &&
                    wo->wnd->wndproc != _win16_def_wndproc) {
                    win16_invoke_wndproc(regs, wo->wnd->wndproc, hwnd, msg, wp, lp, false);
                }
            }
            break;
        }
        case 124: { // UpdateWindow(hwnd)
            const uint16_t hwnd = a.u16();
            if (HandleObj* wo = get_handle(hwnd, HandleKind::kWindow); wo && wo->wnd && wo->wnd->wndproc &&
                wo->wnd->wndproc != _win16_def_wndproc) {
                set_ret(1u);
                win16_invoke_wndproc(regs, wo->wnd->wndproc, hwnd, 0x000Fu /* WM_PAINT */, 0u, 0u, true);
            }
            ret = 1u;
            break;
        }
        case 133:
        case 134:
        case 135:
        case 136: {
            auto* obj = get_handle(a.u16(), HandleKind::kWindow);
            const int idx = a.s16();
            const unsigned bytes = tk.ord >= 135 ? 4 : 2;
            const bool set = (tk.ord & 1) == 0;
            const uint32_t value = !set ? 0 : bytes == 4 ? a.u32() : a.u16();
            if (!obj || !obj->wnd) break;
            auto& w = *obj->wnd;
            if (idx >= 0 && idx + bytes <= sizeof(w.extra)) {
                ret = bytes == 4 ? Vm::load<uint32_t>(w.extra + idx) : Vm::load<uint16_t>(w.extra + idx);
                if (set && bytes == 4) Vm::store(w.extra + idx, value);
                else if (set) Vm::store(w.extra + idx, static_cast<uint16_t>(value));
            } else {
                auto prop = [&](auto& v) {
                    ret = v;
                    if (set) v = value;
                };
                switch (idx) {
                case -4: prop(w.wndproc); break;
                case -6: prop(w.hinstance); break;
                case -8: prop(w.parent); break;
                case -12: prop(w.ctrl_id); break;
                case -16: prop(w.style); break;
                case -21: prop(w.user_data); break;
                }
            }
            if (bytes == 2) ret &= 0xffffu;
            break;
        }
        case 125: { // InvalidateRect(hwnd, lprc, erase)
            const uint16_t hwnd = a.u16();
            (void)a.far_va(); (void)a.u16();
            WinMsg pm; pm.hwnd = hwnd ? hwnd : _main_hwnd; pm.msg = 0x000Fu;
            push_msg(pm);
            ret = 1u;
            break;
        }
        case 104: // MessageBeep
            _media.beep(*this);
            ret = 1;
            break;
        case 150: case 151: case 152: case 153: case 154: case 155:
        case 156: case 157: case 158: case 159: case 160: case 263: case 264:
        case 410: case 411: case 412: case 413: case 414: case 415: case 416:
            ret = win16_menu_api(machine, regs, tk.ord, a.cur);
            break;
        case 171: ret = 1u; break; // WinHelp
        case 282: { // SelectPalette
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            const auto h = a.u16();
            if (!dc || (h != 0x800f && !get_handle(h, HandleKind::kPalette))) break;
            ret = dc->palette_h;
            dc->palette_h = h;
            break;
        }
        case 283: { // RealizePalette
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            if (!dc) break;
            const auto* pal = get_handle(dc->palette_h, HandleKind::kPalette);
            if (!pal && dc->palette_h != 0x800f) break;
            for (unsigned i = 0; i < 256; ++i) {
                const bool mapped = pal && i < pal->palette_entries.size();
                const auto rgb = mapped ? pal->palette_entries[i] & 0xffffff : halftone_rgb(i);
                if ((!pal || mapped) && (!_gdi_palette_realized || rgb != _gdi_palette[i])) ++ret;
                _gdi_palette[i] = rgb;
            }
            if (_win16_realized != dc->palette_h) _win16_indices.clear();
            _win16_realized = dc->palette_h;
            _win16_animated = false;
            if (pal) {
                for (auto entry : pal->palette_entries)
                    if (entry & 0x01000000u) _win16_animated = true;
                memcpy(_win16_initial_rgb, _gdi_palette, sizeof(_win16_initial_rgb));
            }
            _gdi_palette_realized = true;
            break;
        }
        case 69: { // SetCursor
            const auto cursor = a.u16();
            if (cursor && !get_handle(cursor, HandleKind::kCursor)) break;
            ret = _win16_cursor;
            _win16_cursor = cursor;
            _win16_cursor_explicit = true;
            _win16_cursor_set = true;
            _win16_cursor_window = 0;
            win16_update_cursor();
            break;
        }
        case 71: // ShowCursor
            _win16_cursor_count += a.u16() ? 1 : -1;
            _win16_cursor_set = true;
            _win16_cursor_window = 0;
            win16_update_cursor();
            ret = _win16_cursor_count;
            break;
        case 457: // DestroyIcon
        case 458: { // DestroyCursor
            const auto h = a.u16();
            const auto kind = tk.ord == 457 ? HandleKind::kIcon : HandleKind::kCursor;
            if (h != _win16_cursor) ret = close_handle_kind(h, kind_bit(kind));
            break;
        }
        case 173: // LoadCursor
        case 174: { // LoadIcon
            const auto instance = a.u16();
            const auto module = instance == _win16_dgroup_sel ? 0 : instance;
            uint16_t sel, id;
            a.far_raw(sel, id);
            const auto name = sel ? to_lower(read_cstr(win16_far_to_va(sel, id), 128)) : "";
            const bool icon = tk.ord == 174;
            HandleObj image;
            image.kind = icon ? HandleKind::kIcon : HandleKind::kCursor;
            if (!instance && !sel && id >= 32512) {
                image.aux2 = id; // Stock system image
            } else {
                // A group lists alternative sizes and color depths by numeric resource ID.
                unsigned best = ~0u;
                for (const auto& group : _win16_rsrcs) {
                    if (group.module != module || group.type_id != (icon ? 14 : 12) ||
                        (sel ? group.name_str != name : group.name_id != id) || group.size < 6) continue;
                    const unsigned count = rd16(group.va + 4);
                    if (count > (group.size - 6) / 14) continue;
                    for (unsigned i = 0; i < count; ++i) {
                        const auto e = group.va + 6 + 14 * i;
                        const auto target = rd16(e + 12);
                        for (const auto& part : _win16_rsrcs) {
                            if (part.module != module || part.type_id != (icon ? 3 : 1) || part.name_id != target ||
                                part.size < (icon ? 40u : 44u)) continue;
                            const auto dib = part.va + (icon ? 0 : 4);
                            const auto w = rd32(dib + 4);
                            const auto depth = rd16(dib + 14);
                            if (rd32(dib) != 40 || w > 256 || depth > 32) continue;
                            const unsigned score = (w > 32 ? w - 32 : 32 - w) * 64 + 32 - depth;
                            if (score >= best) continue;
                            best = score;
                            image.aux0 = part.va;
                            image.aux1 = part.size;
                        }
                    }
                }
                if (!image.aux0) break;
            }
            for (size_t i = 1; i < _handles.size(); ++i) {
                const auto& obj = _handles[i];
                if (obj.kind == image.kind && obj.aux0 == image.aux0 && obj.aux2 == image.aux2) {
                    ret = (i << 2) + 0x100;
                    break;
                }
            }
            if (!ret) ret = alloc_handle(std::move(image));
            break;
        }
        case 176: { // LoadString(hInst, id, buf, max) — NE RT_STRING is 1-byte length-prefixed ASCII!
            uint16_t module = a.u16();
            if (module == _win16_dgroup_sel) module = 0;
            const uint16_t uid = a.u16();
            const uint32_t buf_va = a.far_va();
            const uint16_t cap = a.u16();
            const uint16_t block_id = static_cast<uint16_t>((uid >> 4) + 1u);
            const uint16_t index = uid & 15u;
            bool has_module = false;
            if (module != 0) {
                for (const Win16Rsrc& r : _win16_rsrcs) {
                    if (r.module == module) {
                        has_module = true;
                        break;
                    }
                }
            }
            const Win16Rsrc* found = nullptr;
            for (const Win16Rsrc& r : _win16_rsrcs) {
                if (r.type_id != 6u || r.name_id != block_id) continue;
                if (has_module) {
                    if (r.module == module) {
                        found = &r;
                        break;
                    }
                } else {
                    if (r.module == 0) {
                        found = &r;
                        break;
                    }
                    if (!found) found = &r;
                }
            }
            if (found) {
                uint32_t off = 0;
                for (uint16_t i = 0; i <= index && off < found->size; ++i) {
                    const uint8_t slen = rd8(found->va + off);
                    ++off;
                    if (i == index) {
                        std::string s;
                        for (uint8_t k = 0; k < slen && off + k < found->size; ++k)
                            s.push_back(static_cast<char>(rd8(found->va + off + k)));
                        ret = (buf_va && cap) ? write_cstr(buf_va, cap, s) : static_cast<uint32_t>(s.size());
                        break;
                    }
                    off += slen;
                }
            }
            break;
        }
        case 175: { // LoadBitmap
            uint16_t module = a.u16(), sel, id;
            a.far_raw(sel, id);
            if (module == _win16_dgroup_sel) module = 0;
            const auto name = sel ? to_lower(read_cstr(win16_far_to_va(sel, id), 128)) : "";
            for (const auto& r : _win16_rsrcs) {
                if (r.module != module || r.type_id != 2u || (sel ? (name.empty() || r.name_str != name) : (!id || r.name_id != id)))
                    continue;
                ret = create_bitmap_from_dib(gptr(r.va, r.size), r.size, 0, 0);
                break;
            }
            if (!ret && !module && !sel && id == 32754) { // OBM_CLOSE system-menu glyph
                HandleObj image;
                image.kind = HandleKind::kBitmap;
                image.dib = std::make_unique<GdiBitmap>();
                auto& d = *image.dib;
                d.width = d.height = 16;
                d.mono = true;
                d.bpp = 8;
                d.pitch = 16;
                d.palette[1] = 0xffffff;
                const auto bits = vm_alloc(0, 256);
                if (!bits) break;
                d.bits_va = bits;
                memset(_base+bits, 1, 256);
                for (int y : {7,8}) memset(_base+bits+y*16+2, 0, 12);
                ret = alloc_handle(std::move(image));
                if (!ret) vm_free(bits);
            }
            if (_trace) fprintf(stderr, "load bitmap %x %x %s -> %x\n", module, id, name.c_str(), ret);
            break;
        }
        case 177: ret = 0u; break; // LoadAccelerators
        case 178: ret = 0u; break; // TranslateAccelerator
        case 179: { // GetSystemMetrics(idx)
            switch (a.u16()) {
            case 0: ret = _win16_width; break;  // SM_CXSCREEN
            case 1: ret = _win16_height; break; // SM_CYSCREEN
            case 15: ret = 22; break; // SM_CYMENU
            default: ret = 0u; break;
            }
            break;
        }
        case 286: ret = static_cast<uint16_t>(_main_hwnd); break; // GetDesktopWindow
        case 287: ret = a.u16(); break; // GetLastActivePopup
        case 420: { // wsprintf(LPSTR buf, LPCSTR fmt, ...) — CDECL!
            // On stack right above far ret addr: [sp+0]=buf_off, [sp+2]=buf_sel, [sp+4]=fmt_off, [sp+6]=fmt_sel, [sp+8..]=varargs
            const uint32_t buf_va = win16_far_to_va(rd16(sp_va + 2u), rd16(sp_va + 0u));
            const uint32_t fmt_va = win16_far_to_va(rd16(sp_va + 6u), rd16(sp_va + 4u));
            const std::string fmt = read_cstr(fmt_va, 512u);
            std::string out;
            uint32_t vp = sp_va + 8u;
            for (size_t i = 0; i < fmt.size(); ++i) {
                if (fmt[i] != '%' || i + 1u >= fmt.size()) { out.push_back(fmt[i]); continue; }
                ++i;
                bool is_long = false;
                while (i < fmt.size() && (fmt[i] == '-' || fmt[i] == '0' || (fmt[i] >= '1' && fmt[i] <= '9'))) ++i;
                if (i < fmt.size() && fmt[i] == 'l') { is_long = true; ++i; }
                if (i >= fmt.size()) break;
                char tmp[64]{};
                if (fmt[i] == 'd' || fmt[i] == 'i') {
                    const int32_t v = is_long ? static_cast<int32_t>(rd32(vp)) : static_cast<int16_t>(rd16(vp));
                    vp += is_long ? 4u : 2u;
                    snprintf(tmp, sizeof(tmp), "%d", v);
                    out += tmp;
                } else if (fmt[i] == 'u') {
                    const uint32_t v = is_long ? rd32(vp) : rd16(vp);
                    vp += is_long ? 4u : 2u;
                    snprintf(tmp, sizeof(tmp), "%u", v);
                    out += tmp;
                } else if (fmt[i] == 'x' || fmt[i] == 'X') {
                    const uint32_t v = is_long ? rd32(vp) : rd16(vp);
                    vp += is_long ? 4u : 2u;
                    snprintf(tmp, sizeof(tmp), fmt[i] == 'X' ? "%X" : "%x", v);
                    out += tmp;
                } else if (fmt[i] == 's') {
                    const uint32_t sva = win16_far_to_va(rd16(vp + 2u), rd16(vp));
                    vp += 4u;
                    out += read_cstr(sva, 512u);
                } else if (fmt[i] == 'c') {
                    out.push_back(static_cast<char>(rd16(vp) & 0xFFu));
                    vp += 2u;
                } else {
                    out.push_back(fmt[i]);
                }
            }
            ret = buf_va ? write_cstr(buf_va, 512u, out) : 0u;
            break;
        }
        default: break;
        }
    } else if (tk.mod == "wing") {
        if (tk.ord == 1) {
            HandleObj dc;
            dc.kind = HandleKind::kDc;
            ret = alloc_handle(std::move(dc));
        } else if (tk.ord == 2) {
            const uint32_t bmi = a.far_va();
            if (bmi && gptr(bmi, 40)) {
                memset(_base + bmi, 0, 40);
                wr32(bmi, 40);
                wr32(bmi + 8, 1);
                wr16(bmi + 12, 1);
                wr16(bmi + 14, 8);
                ret = 1;
            }
        } else if (tk.ord == 3) {
            (void)a.u16();
            const uint32_t bmi = a.far_va(), out = a.far_va();
            if (!bmi || !gptr(bmi, 40) || (out && !gptr(out, 4))) goto done_dispatch;
            const uint32_t bi_size = rd32(bmi);
            if (bi_size < 40u || bi_size > 4096u || !gptr(bmi, bi_size)) goto done_dispatch;
            const uint32_t width = rd32(bmi + 4);
            const int32_t height = static_cast<int32_t>(rd32(bmi + 8));
            const uint16_t bpp = rd16(bmi + 14);
            const uint32_t clr_used = rd32(bmi + 32u);
            if (_trace) fprintf(stderr, "bitmap %u x %d x %u\n", width, height, bpp);
            if (!width || width > 4096 || !height || height < -4096 || height > 4096 || bpp != 8) goto done_dispatch;
            HandleObj obj;
            obj.kind = HandleKind::kBitmap;
            obj.dib = std::make_unique<GdiBitmap>();
            auto& b = *obj.dib;
            b.width = width;
            b.height = height < 0 ? -height : height;
            b.bpp = bpp;
            b.top_down = height < 0;
            b.pitch = (width + 3u) & ~3u;
            const uint32_t size = b.pitch * b.height;
            const uint32_t pages = (size + 65535u) / 65536u;
            const uint32_t bits_va = vm_alloc(0, pages * 65536u);
            if (!bits_va) goto done_dispatch;
            const uint16_t first_sel = alloc_win16_seg_run(bits_va, size, pages);
            if (!first_sel) {
                vm_free(bits_va);
                goto done_dispatch;
            }
            b.bits_va = bits_va;
            obj.aux0 = first_sel;
            obj.aux1 = pages;
            obj.flag0 = true;
            const uint32_t clr_n = std::min(256u, clr_used ? clr_used : 256u);
            if (clr_n && gptr(bmi + bi_size, clr_n * 4u)) Vm::load(b.palette, _base + bmi + bi_size, clr_n);
            ret = alloc_handle(std::move(obj));
            if (!ret) {
                free_win16_segs(first_sel, pages);
                vm_free(bits_va);
                goto done_dispatch;
            }
            if (out) wr32(out, uint32_t{first_sel} << 16);
        } else if (tk.ord == 4) {
            auto* obj = get_handle(a.u16(), HandleKind::kBitmap);
            const uint32_t hdr_va = a.far_va();
            if (obj && obj->dib && obj->flag0) {
                if (hdr_va && gptr(hdr_va, 40u)) {
                    const auto& b = *obj->dib;
                    memset(_base + hdr_va, 0, 40u);
                    wr32(hdr_va + 0u, 40u);
                    wr32(hdr_va + 4u, b.width);
                    wr32(hdr_va + 8u, b.top_down ? static_cast<uint32_t>(-static_cast<int32_t>(b.height)) : b.height);
                    wr16(hdr_va + 12u, 1u);
                    wr16(hdr_va + 14u, static_cast<uint16_t>(b.bpp));
                    wr32(hdr_va + 16u, 0u);
                    wr32(hdr_va + 20u, b.pitch * b.height);
                }
                ret = obj->aux0 << 16;
            }
        } else if (tk.ord == 5 || tk.ord == 6) {
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            auto* obj = dc ? get_handle(dc->aux1, HandleKind::kBitmap) : nullptr;
            const uint32_t start = a.u16(), count = a.u16(), ptr = a.far_va();
            if (obj && obj->dib && start + count <= 256 && ptr && gptr(ptr, 4 * count)) {
                auto* pal = obj->dib->palette + start;
                if (tk.ord == 5)
                    Vm::store(_base + ptr, pal, count);
                else
                    Vm::load(pal, _base + ptr, count);
                ret = count;
            }
        } else if (tk.ord == 7) { // WinGCreateHalftonePalette
            HandleObj palette;
            palette.kind = HandleKind::kPalette;
            for (unsigned i = 0; i < 256; ++i) palette.palette_entries.push_back(halftone_rgb(i));
            ret = alloc_handle(std::move(palette));
        } else if (tk.ord == 8) { // WinGCreateHalftoneBrush: true-color display, no dithering required.
            if (get_handle(a.u16(), HandleKind::kDc)) {
                HandleObj brush;
                brush.kind = HandleKind::kBrush;
                brush.aux0 = a.u32();
                ret = alloc_handle(std::move(brush));
            }
        } else if (tk.ord == 9 || tk.ord == 10) {
            const auto dst = a.u16();
            const int dx = a.s16(), dy = a.s16(), w = a.s16(), h = a.s16();
            const auto src = a.u16();
            const int sx = a.s16(), sy = a.s16();
            const int sw = tk.ord == 10 ? a.s16() : w, sh = tk.ord == 10 ? a.s16() : h;
            auto* dc = get_handle(src, HandleKind::kDc);
            auto* bitmap = dc ? get_handle(dc->aux1, HandleKind::kBitmap) : nullptr;
            if (bitmap && bitmap->dib && get_handle(dst, HandleKind::kDc)) {
                const auto* destdc = get_handle(dst, HandleKind::kDc);
                int32_t ox, oy;
                wnd_screen_origin(destdc->aux0, ox, oy);
                const auto* target = get_handle(destdc->aux0, HandleKind::kWindow);
                // GetDC can be used to prepare a hidden window. Its client area
                // is not visible on the desktop until the first show and paint.
                if (!target || !target->wnd || target->wnd->visible) {
                    // A codec may negotiate an enlarged output while the guest keeps its
                    // original WinG allocation. Apply that scale at the final full-frame blit.
                    const auto& surface = *bitmap->dib;
                    if (tk.ord == 9 && target && target->wnd && !dx && !dy && !sx && !sy &&
                        surface.movie_width && surface.movie_height && sw == int(surface.width) && sh == int(surface.height) &&
                        target->wnd->w == int(surface.movie_width) && target->wnd->h == int(surface.movie_height)) {
                        present_gdi_bitmap_stretch(surface, ox, oy, target->wnd->w, target->wnd->h, 0, 0, sw, sh);
                    } else if (w == sw && h == sh)
                        blit_visible(destdc->aux0, dx, dy, w, h, [&](int x, int y, int width, int height) {
                            present_gdi_bitmap(*bitmap->dib, dx + ox + x, dy + oy + y, width, height, sx + x, sy + y);
                            track_indices(surface, dx + ox + x, dy + oy + y, width, height, sx + x, sy + y, width, height);
                        });
                    else {
                        present_gdi_bitmap_stretch(*bitmap->dib, dx + ox, dy + oy, w, h, sx, sy, sw, sh);
                        track_indices(surface, dx + ox, dy + oy, w, h, sx, sy, sw, sh);
                    }
                }
                // WinG writes directly to the shared desktop. Repaint controls covered
                // by a parent blit when WS_CLIPCHILDREN protects their client areas.
                if (target && target->wnd && target->wnd->visible && (target->wnd->style & 0x02000000u)) {
                    for (auto c : target->wnd->children) {
                        const auto* obj = get_handle(c, HandleKind::kWindow);
                        if (!obj || !obj->wnd) continue;
                        const auto& child = *obj->wnd;
                        if (!child.visible || child.parent != destdc->aux0 || !(child.style & 0x40000000u) ||
                            child.x >= dx + w || child.y >= dy + h || child.x + child.w <= dx || child.y + child.h <= dy)
                            continue;
                        bool pending = false;
                        for (const auto& m : _msg_queue) {
                            if (m.hwnd == c && m.msg == 0x000f) {
                                pending = true;
                                break;
                            }
                        }
                        if (!pending) push_msg({c, 0x000f, 0, 0, tick_ms(), 0, 0, 0});
                    }
                }
                ret = 1;
            }
        }
    } else if (tk.mod == "sound") {
        ret = (tk.ord == 1u) ? 1u : 0u;
    } else if (tk.mod == "shell") {
        ret = 1u;
    }

done_dispatch:
    if (!custom_regs && _win16_cb_frames.size() == cb_before) {
        set_ret(ret);
        if (tk.mod == "user" && (tk.ord == 108 || tk.ord == 109)) fire_mm_timer();
    }
    return !machine.stopped();
}

} // namespace vrtl
