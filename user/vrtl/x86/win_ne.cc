// vrtl: Win16 NE (New Executable) loader, 16-bit LDT selector manager, and Pascal API thunk bridge
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"
#include "common/ttf_font.h"

#include "hw/x86_regs.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/time.h"
#include "libc/unistd.h"

#include <algorithm>

namespace vrtl {
void gdi_draw_text_pixels(uint8_t* dp, uint32_t bw, uint32_t bh, uint32_t pitch, uint32_t bpp, bool top_down, int32_t x, int32_t y,
                          int32_t clip_l, int32_t clip_t, int32_t clip_r, int32_t clip_b, const std::string& text, uint32_t fg_argb,
                          uint32_t bg_argb, bool opaque, int32_t scale);

namespace {
// Optional host fonts. Cache glyph coverage and use the same advances for
// GetTextExtentPoint, DrawText(DT_CALCRECT) and output.
struct Win16Face {
    usr::TtfFont font;
    std::unordered_map<unsigned, usr::TtfGlyph> glyphs;

    explicit Win16Face(const char* var) {
        if (const char* path = ::getenv("VRTL_WIN_FONTS"); path && *path) font.load_file(std::string(path) + "/" + var);
    }
    const usr::TtfGlyph& glyph(unsigned ch, unsigned height) {
        const auto key = height * 256u + ch;
        auto it = glyphs.find(key);
        if (it != glyphs.end()) return it->second;
        auto& g = glyphs[key];
        font.rasterize(ch, float(height), g);
        return g;
    }
    int measure(const std::string& text, int h) {
        float width = 0;
        for (unsigned char ch : text) width += glyph(ch, h).advance;
        return int(width + 0.5f);
    }
};
Win16Face* win16_face(bool serif, bool bold) {
    static Win16Face normal("LiberationSans-Regular.ttf"), heavy("LiberationSans-Bold.ttf");
    static Win16Face roman("LiberationSerif-Regular.ttf"), roman_bold("LiberationSerif-Bold.ttf");
    auto* face = serif ? (bold ? &roman_bold : &roman) : (bold ? &heavy : &normal);
    return face->font.loaded() ? face : nullptr;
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
                uint8_t* bits, int width, int height, int pitch, bool top_down, const uint32_t* palette) {
    if (!bits) return;
    float ascent, descent, gap;
    face.font.vmetrics(face.font.scale_for_pixel_height(h), ascent, descent, gap);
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
                const int px = gx + xx;
                if (px < l || px >= r || px < 0 || px >= width) continue;
                const unsigned a = g.alpha[yy * g.width + xx];
                if (!a) continue;
                uint32_t bg;
                if (palette)
                    bg = palette[row[px]];
                else
                    memcpy(&bg, row + px * 4, 4);
                auto blend = [&](unsigned shift) {
                    return (((color >> shift & 255) * a + (bg >> shift & 255) * (255 - a) + 127) / 255);
                };
                const uint32_t p = 0xff000000u | (blend(16) << 16) | (blend(8) << 8) | blend(0);
                if (palette) {
                    const auto key = (p * 2654435761u) >> 24;
                    if (keys[key] != p) {
                        keys[key] = p;
                        indices[key] = nearest_rgb(palette, 256, p);
                    }
                    row[px] = indices[key];
                } else
                    memcpy(row + px * 4, &p, 4);
            }
        }
    }
}

uint16_t u16le(const uint8_t* p) {
    uint16_t v = 0;
    memcpy(&v, p, 2u);
    return v;
}

uint32_t u32le(const uint8_t* p) {
    uint32_t v = 0;
    memcpy(&v, p, 4u);
    return v;
}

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
        case 30:  arg_bytes = 2;  break; // WaitEvent(hTask)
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
        case 1:   arg_bytes = 12; break; // MessageBox(hwnd, txt, cap, type)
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
        case 92:  arg_bytes = 8;  break; // SetDlgItemText(hdlg, id, str)
        case 93:  arg_bytes = 10; break; // GetDlgItemText(hdlg, id, buf, max)
        case 94:  arg_bytes = 8;  break; // SetDlgItemInt(hdlg, id, val, signed)
        case 95:  arg_bytes = 10; break; // GetDlgItemInt(hdlg, id, lpTrans, signed)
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
        case 2: arg_bytes = 4; break;
        case 4:   arg_bytes = 4;  break; // SetROP2(hdc, mode)
        case 19:  arg_bytes = 6;  break; // LineTo(hdc, x, y)
        case 20:  arg_bytes = 6;  break; // MoveTo(hdc, x, y)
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
    } else if (mod == "keyboard" && ord == 6) {
        arg_bytes = 8; // OemToAnsi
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
        memcpy(_base + _win16_gdt_va + slot * 8u, &desc, 8u);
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
    if (off32 + 16u > 65536u) return 0;
    const uint16_t off = static_cast<uint16_t>(off32);
    _win16_thunks.push_back({mod, ord, arg_bytes, is_cdecl});
    _win16_thunk_off[key] = off;

    uint8_t* p = _base + _win16_thunk_va + off;
    memset(p, 0x90, 16u);
    const uint32_t api_id = kApiWin16Base + w16_id;
    // 66 B8 <api_id:u32>   mov eax, api_id (32-bit operand override in 16-bit CS)
    p[0] = 0x66u;
    p[1] = 0xB8u;
    memcpy(p + 2, &api_id, 4u);
    uint8_t pos = 6u;
    pos = static_cast<uint8_t>(pos + emit_trap_bytes(p + pos));
    if (!is_cdecl && arg_bytes > 0) {
        p[pos++] = 0xCAu; // retf imm16
        memcpy(p + pos, &arg_bytes, 2u);
    } else {
        p[pos++] = 0xCBu; // retf
    }
    return off;
}

void Win::win16_invoke_wndproc(abi::x86::VmRegs& regs, uint32_t farproc, uint16_t hwnd, uint16_t msg, uint16_t wp, uint32_t lp,
                               bool preserve_ret, const MmTimer* timer) {
    if (_win16_cb_frames.size() >= 64u) return;
    const uint16_t proc_off = static_cast<uint16_t>(farproc & 0xFFFFu);
    const uint16_t proc_sel = static_cast<uint16_t>((farproc >> 16) & 0xFFFFu);
    abi::x86::VmSeg cs_seg{};
    if (!proc_sel || !win16_lookup_seg(proc_sel, cs_seg)) return;
    uint16_t sp = static_cast<uint16_t>(regs.rsp & 0xFFFFu);
    if (sp < (timer ? 20u : 14u)) return;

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
    if (timer) {
        push16(timer->id);
        push16(0);
        push32(timer->user_data);
        push32(0);
        push32(0);
    } else {
        push16(hwnd);
        push16(msg);
        push16(wp);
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

bool Win::win16_callback_return(Machine& machine, abi::x86::VmRegs& regs) {
    if (_win16_cb_frames.empty()) {
        machine.stop(Machine::Stop::kPowerOff);
        return false;
    }
    const Win16CbFrame f = _win16_cb_frames.back();
    _win16_cb_frames.pop_back();
    if (f.mm_timer) _in_mm_timer = false;
    if (f.destroy_hwnd) (void)close_handle_kind(f.destroy_hwnd, kind_bit(HandleKind::kWindow));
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
                _win16_rsrcs.push_back(std::move(res));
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

bool Win::start_win16(Machine& machine, const char* path, int argc, char* const* argv) {
    _win16 = true;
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
        auto* gdt = reinterpret_cast<uint64_t*>(_base + _win16_gdt_va);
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
        memcpy(p + 5, &cb_id, 4u);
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

    const size_t slash = _exe_path.find_last_of('/');
    const std::string exe_base = slash == std::string::npos ? _exe_path : _exe_path.substr(slash + 1u);
    _gl_title = exe_base;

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

bool Win::win16_dispatch(Machine& machine, abi::x86::VmRegs& regs, uint32_t w16_id) {
    if (w16_id >= _win16_thunks.size()) {
        fprintf(stderr, "vrtl[win16]: invalid thunk id %u\n", w16_id);
        machine.stop(Machine::Stop::kError);
        return false;
    }
    const Win16Thunk& tk = _win16_thunks[w16_id];
    const uint32_t sp_va = static_cast<uint32_t>(regs.ss.base) + (static_cast<uint32_t>(regs.rsp) & 0xFFFFu) + 4u;
    W16Args a{*this, sp_va + tk.arg_bytes};

    if (_trace >= 2u) {
        fprintf(stderr, "vrtl[win16]: %s#%u (args=%uB) SP=%04x\n",
                tk.mod.c_str(), tk.ord, tk.arg_bytes, static_cast<uint32_t>(regs.rsp & 0xFFFFu));
    }

    auto file_handle = [&](uint16_t h) -> uint32_t { return h < 256 ? _win16_dos_files[h] : h; };
    bool custom_regs = false;
    uint32_t ret = 0;
    const size_t cb_before = _win16_cb_frames.size();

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
                memcpy(_base + _win16_gdt_va + slot * 8u, &empty, 8u);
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
                memcpy(_base + _win16_gdt_va + slot * 8u, &desc, 8u);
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
        if (_trace) fprintf(stderr, "vrtl[win16]: unhandled interrupt %u\n", tk.ord);
        machine.stop(Machine::Stop::kError);
        return false;
    }
    const bool int21 = tk.mod == "dos";
    if (int21 || tk.mod == "kernel") {
        switch (int21 ? 102u : tk.ord) {
        case 15: { // GlobalAlloc
            (void)a.u16();
            uint32_t size = a.u32();
            if (!size) size = 1;
            if (size > _arena_size || size > 8192u * 65536u) break;
            const uint32_t count = (size + 65535u) / 65536u;
            const uint32_t va = vm_alloc(0, count == 1 ? size : count * 65536u);
            if (!va) break;
            const uint16_t sel = count == 1 ? win16_alloc_seg(va, size - 1u, false)
                                            : alloc_win16_seg_run(va, size, count);
            if (!sel) {
                vm_free(va);
                break;
            }
            memset(_base + va, 0, size);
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
                        memcpy(_base + _win16_gdt_va + slot * 8u, &empty, 8u);
                    else if (_hw_user32 && !_vm.set_ldt(slot, 1u, &empty))
                        break;
                    const uint32_t count = (seg.global_size + 65535u) / 65536u;
                    if (count > 1) free_win16_segs(handle + 8u, count - 1u);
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
            if (!module || module == _win16_dgroup_sel) {
                const auto slash = _exe_path.find_last_of('/');
                ret = write_cstr(dst, cap, "C:\\" + _exe_path.substr(slash + 1u));
            }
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
            const bool create = tk.ord == 74 && (mode & 0x1000u) != 0u;
            const uint32_t access = create ? 0xC0000000u
                                           : ((mode & 3u) == 0 ? 0x80000000u : (mode & 3u) == 1 ? 0x40000000u : 0xc0000000u);
            ret = open_file(name, access, create ? 2u : 3u);
            if (_trace) fprintf(stderr, "OpenFile %s %x = %x\n", name.c_str(), mode, ret);
            if (ret == 0xFFFFFFFFu) {
                if (info) wr16(info + 2u, 2u);
            } else if (mode & 0x4000u)
                close_handle(ret);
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
        case 84: {
            auto* h = get_handle(file_handle(a.u16()), HandleKind::kFile);
            const int32_t offset = static_cast<int32_t>(a.u32());
            const uint16_t origin = a.u16();
            ret = 0xffffffffu;
            if (h && h->fd >= 0 && origin <= 2u)
                ret = static_cast<uint32_t>(::lseek(h->fd, offset, origin == 0 ? SEEK_SET : origin == 1 ? SEEK_CUR : SEEK_END));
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
            break;
        }
        case 95: {
            const std::string name = to_lower(read_cstr(a.far_va(), 256u));
            const auto slash = name.find_last_of("\\/");
            if (name.substr(slash + 1u) == "wing.dll")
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
                const auto start = _win16_rsrcs.size();
                const uint16_t module = static_cast<uint16_t>(0x7000u + _win16_libraries.size());
                win16_resources(data, ne, module);
                if (_trace) fprintf(stderr, "NE module %s: %zu resources\n", name.c_str(), _win16_rsrcs.size() - start);
                const bool has_exports = win16_load_exports(data, ne, module);
                if (_win16_rsrcs.size() == start && !has_exports) break;
                _win16_libraries[name] = module;
                ret = module;
            }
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
        case 30: ret = 0u; break; // WaitEvent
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
                const auto f = name.empty() ? 0xffffffffu : open_file(name, 0x80000000u, 3u);
                if (f != 0xffffffffu) {
                    close_handle(f);
                    regs.rcx = 0x20;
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
        case 127: { // GetPrivateProfileInt(app, key, def, file)
            const std::string app = to_lower(read_cstr(a.far_va(), 128u));
            const std::string key = to_lower(read_cstr(a.far_va(), 128u));
            const int16_t def_val = a.s16();
            const std::string fn  = to_lower(read_cstr(a.far_va(), 128u));
            auto it = _win16_ini.find(fn + "|" + app + "|" + key);
            ret = (it != _win16_ini.end()) ? static_cast<uint16_t>(strtol(it->second.c_str(), nullptr, 10))
                                           : static_cast<uint16_t>(def_val);
            break;
        }
        case 128: { // GetPrivateProfileString(app, key, def, buf, sz, file)
            const std::string app = to_lower(read_cstr(a.far_va(), 128u));
            const std::string key = to_lower(read_cstr(a.far_va(), 128u));
            const std::string def_s = read_cstr(a.far_va(), 256u);
            const uint32_t buf_va = a.far_va();
            const uint16_t cap = a.u16();
            const std::string fn = to_lower(read_cstr(a.far_va(), 128u));
            auto it = _win16_ini.find(fn + "|" + app + "|" + key);
            const std::string& val = (it != _win16_ini.end()) ? it->second : def_s;
            ret = (buf_va && cap) ? write_cstr(buf_va, cap, val) : 0u;
            break;
        }
        case 129: { // WritePrivateProfileString(app, key, str, file)
            const std::string app = to_lower(read_cstr(a.far_va(), 128u));
            const std::string key = to_lower(read_cstr(a.far_va(), 128u));
            const uint32_t str_va = a.far_va();
            const std::string fn  = to_lower(read_cstr(a.far_va(), 128u));
            if (str_va) {
                const std::string k = fn + "|" + app + "|" + key;
                if (_win16_ini.find(k) != _win16_ini.end() || _win16_ini.size() < 4096u) {
                    _win16_ini[k] = read_cstr(str_va, 256u);
                }
            }
            ret = 1u;
            break;
        }
        default: break;
        }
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
        case 607: ret = tick_ms(); break; // timeGetTime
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
                        uint32_t& dst_px = pixels[row * (d ? d->pitch / 4 : width) + px];
                        if (dc->rop2 == 6u /* R2_NOT */) dst_px = 0xFF000000u | (~dst_px & 0x00FFFFFFu);
                        else if (dc->rop2 == 7u /* R2_XORPEN */) dst_px = 0xFF000000u | ((dst_px ^ argb) & 0x00FFFFFFu);
                        else dst_px = argb;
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
        case 31: { // SetPixel(hdc, x, y, cr)
            (void)a.u16();
            const int32_t x = a.s16(), y = a.s16();
            const uint32_t cr = a.u32();
            if (x >= 0 && y >= 0 && x < static_cast<int32_t>(_pic.width) && y < static_cast<int32_t>(_pic.height)) {
                _pic.pixels[static_cast<size_t>(y) * _pic.width + static_cast<size_t>(x)] =
                    0xFF000000u | ((cr & 0xFFu) << 16) | (cr & 0xFF00u) | ((cr >> 16) & 0xFFu);
            }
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
                                memcpy(&rgb, srow + sxx * 4, 4);
                            else
                                continue;
                            if (d.mono) {
                                drow[dxx] = (rgb & 0xffffffu) == rgb24(sdc->bk_color);
                                continue;
                            }
                            uint32_t dst;
                            memcpy(&dst, drow + dxx * 4, 4);
                            if (rop == 0x00660046u) rgb ^= dst; // SRCINVERT
                            if (rop == 0x008800c6u) rgb &= dst; // SRCAND
                            rgb |= 0xff000000u;
                            memcpy(drow + dxx * 4, &rgb, 4);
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
                if (obj->kind == HandleKind::kBitmap) { ret = static_cast<uint16_t>(dc->aux1); dc->aux1 = h; }
                else if (obj->kind == HandleKind::kBrush) { ret = w32_stock_to_w16(dc->brush_h); dc->brush_h = h; }
                else if (obj->kind == HandleKind::kPen) { ret = w32_stock_to_w16(dc->pen_h); dc->pen_h = h; }
                else if (obj->kind == HandleKind::kFont) { ret = w32_stock_to_w16(dc->font_h); dc->font_h = h; }
            }
            break;
        }
        case 370: { // GetNearestPaletteIndex
            const auto* pal = get_handle(a.u16(), HandleKind::kPalette);
            const auto cr = a.u32();
            const uint32_t rgb = ((cr & 255) << 16) | (cr & 0xff00) | ((cr >> 16) & 255);
            ret = nearest_rgb(_gdi_palette, pal && pal->aux2 ? std::min(256u, pal->aux2) : 256u, rgb);
            break;
        }
        case 360: {
            const uint32_t p = a.far_va();
            if (!p || !gptr(p, 4)) break;
            const uint32_t n = rd16(p + 2);
            if (n > 256 || !gptr(p, 4 + n * 4)) break;
            HandleObj palette;
            palette.kind = HandleKind::kPalette;
            palette.aux2 = n;
            for (uint32_t i = 0; i < n; ++i) {
                const auto c = rd32(p + 4 + i * 4);
                _gdi_palette[i] = ((c & 255) << 16) | (c & 0xff00) | ((c >> 16) & 255);
            }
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
        case 52: { // CreateCompatibleDC(hdc)
            (void)a.u16();
            HandleObj o; o.kind = HandleKind::kDc;
            ret = alloc_handle(std::move(o));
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
            font.flag0 = name.find("times") != std::string::npos || name.find("roman") != std::string::npos;
            ret = alloc_handle(std::move(font));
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
            auto* tf = win16_face(font && font->flag0, font && font->aux2 >= 600);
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
            auto* tf = h <= 96 ? win16_face(font && font->flag0, bold) : nullptr;
            if (tf) {
                float asc, desc, gap;
                tf->font.vmetrics(tf->font.scale_for_pixel_height(h), asc, desc, gap);
                ascent = std::min(h, static_cast<uint32_t>(std::max(0.0f, asc) + 0.5f));
                leading = static_cast<uint32_t>(std::max(0.0f, gap) + 0.5f);
                // Use the same advances as GetTextExtentPoint and DrawText.
                const int letters = tf->measure("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ", h);
                average = std::max(1, (letters + 26) / 52);
                widest = average;
                for (unsigned c = 32; c < 256; ++c)
                    widest = std::max(widest, static_cast<uint32_t>(tf->font.advance(c, static_cast<float>(h)) + 0.5f));
            }
            memset(_base + tm, 0, 31);
            wr16(tm, h);
            wr16(tm + 2, ascent);
            wr16(tm + 4, h - ascent);
            wr16(tm + 8, leading);
            wr16(tm + 10, average);
            wr16(tm + 12, widest);
            wr16(tm + 14, bold ? 700 : 400);
            if (tf) _base[tm + 23] = 0x05; // TMPF_FIXED_PITCH (variable pitch) | TMPF_TRUETYPE
            _base[tm + 19] = 32;
            _base[tm + 20] = 255;
            _base[tm + 21] = '?';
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
        case 68: ret = close_handle(a.u16()) ? 1u : 0u; break; // DeleteDC
        case 69: { // DeleteObject
            const uint16_t h = a.u16();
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
            (void)a.u16();
            switch (a.u16()) {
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
            (void)a.u16();
            const int32_t dx = a.s16(), dy = a.s16(), w = a.s16(), h = a.s16();
            const int32_t sx = a.s16(), sy = a.s16();
            (void)a.u16(); // uStart
            const uint16_t cscans = a.u16();
            const uint32_t bits_va = a.far_va();
            const uint32_t bmi_va = a.far_va();
            (void)a.u16();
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
                    for (uint32_t i = 0; i < n_pal && i < 256u; ++i) {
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
                    ensure_pic(static_cast<uint32_t>(dx + w > 200 ? dx + w : 200),
                               static_cast<uint32_t>(dy + h > 200 ? dy + h : 200));
                    if (total_bits <= _arena_size && total_bits <= 0xFFFFF000ull) {
                        if (const uint8_t* bp = gptr(bits_va, static_cast<uint32_t>(total_bits))) {
                            for (int32_t y = 0; y < h; ++y) {
                                const int32_t dyy = dy + y;
                                const int32_t srow_idx = static_cast<int32_t>(rows) - 1 - (sy + y);
                                if (dyy < 0 || dyy >= static_cast<int32_t>(_pic.height) || srow_idx < 0 || srow_idx >= static_cast<int32_t>(rows)) continue;
                                const uint8_t* srow = bp + static_cast<size_t>(srow_idx) * static_cast<size_t>(spitch);
                                uint32_t* drow = _pic.pixels.data() + static_cast<size_t>(dyy) * _pic.width;
                                for (int32_t x = 0; x < w; ++x) {
                                    const int32_t dxx = dx + x, sxx = sx + x;
                                    if (dxx < 0 || dxx >= static_cast<int32_t>(_pic.width) || sxx < 0 || sxx >= bw) continue;
                                    uint32_t px = 0xFF000000u;
                                    if (bpp == 4u) {
                                        const uint8_t bv = srow[sxx >> 1];
                                        px = pal32[(sxx & 1) ? (bv & 0x0Fu) : (bv >> 4)];
                                    } else if (bpp == 1u) {
                                        const uint8_t bit = (srow[sxx >> 3] >> (7 - (sxx & 7))) & 1u;
                                        px = pal32[bit];
                                    } else if (bpp == 8u) {
                                        px = pal32[srow[sxx]];
                                    } else if (bpp == 24u) {
                                        px = 0xFF000000u | (uint32_t{srow[sxx * 3 + 2]} << 16) | (uint32_t{srow[sxx * 3 + 1]} << 8) | srow[sxx * 3];
                                    }
                                    drow[dxx] = px;
                                }
                            }
                            if (_allow_window && _window && dy + h > 0 && _paint_depth == 0u)
                                _window->show(_pic, false, static_cast<uint32_t>(dy < 0 ? 0 : dy), static_cast<uint32_t>(dy + h));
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
        // Modal Win16 windows can be hidden before their backing state is freed.
        // Return input to the last visible window, including nested dialogs.
        auto activate = [&](uint16_t hwnd, bool show) {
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
        };
        auto save_underlay = [&](uint16_t hwnd, WinWnd& win) {
            if (!win.win16_underlay.empty()) return;
            int32_t x, y;
            wnd_screen_origin(hwnd, x, y);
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
            activate(hwnd, false);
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
                if (_window && rows) _window->show(_pic, false, w.underlay_y, w.underlay_y + rows);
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
            ret = ((type & 0x0Fu) == 3u || (type & 0x0Fu) == 4u) ? 6u : 1u;
            break;
        }
        case 5:  ret = 1u; break; // InitApp(hInst)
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
        case 266: ret = 1u; break; // SetMessageQueue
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
        case 31: ret = 0u; break; // IsIconic(hwnd)
        case 32:
        case 33: { // GetWindowRect / GetClientRect
            const uint16_t hwnd = a.u16();
            const uint32_t rect = a.far_va();
            auto* obj = get_handle(hwnd, HandleKind::kWindow);
            if (!obj || !obj->wnd || !rect || !gptr(rect, 8)) break;
            int32_t x = 0, y = 0;
            if (tk.ord == 32) wnd_screen_origin(hwnd, x, y);
            wr16(rect, x);
            wr16(rect + 2, y);
            wr16(rect + 4, x + obj->wnd->w);
            wr16(rect + 6, y + obj->wnd->h);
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
                h = wo->wnd->h > 0 ? wo->wnd->h : 200;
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
            (void)a.u16();
            const uint32_t ps_va = a.far_va();
            if (ps_va && gptr(ps_va, 2u)) (void)close_handle(rd16(ps_va));
            if (_allow_window && _pic.width && _pic.height) {
                if (!_window && Window::possible(_vm.ring()))
                    _window = std::make_unique<Window>(_vm.ring(), _gl_title.empty() ? "Win16" : _gl_title.c_str());
                if (_window) _window->show(_pic, false, 0u, ~0u);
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
            w->ctrl_id = menu;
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
            if (HandleObj* wo = get_handle(hwnd, HandleKind::kWindow); wo && wo->wnd) {
                auto& win = *wo->wnd;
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
                    const uint32_t size = (uint32_t(win.h) << 16) | uint16_t(win.w);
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
                if (cmd && cmd != 4 && cmd != 8 && !(win.style & 0x40000000u)) activate(hwnd, true);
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
            _focus_hwnd = h;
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
        case 45: ret = 1u; break; // BringWindowToTop
        case 50: ret = 0u; break; // FindWindow -> 0 (not already running!)
        case 53: { // DestroyWindow
            const uint16_t hwnd = a.u16();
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
                (void)close_handle_kind(hwnd, kind_bit(HandleKind::kWindow));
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
        case 81: { // FillRect
            auto* dc = get_handle(a.u16(), HandleKind::kDc);
            const uint32_t rc = a.far_va();
            const auto brush = w16_stock_to_w32(a.u16());
            if (!dc || !rc || !gptr(rc, 8)) break;
            auto* bmp = get_handle(dc->aux1, HandleKind::kBitmap);
            auto* d = bmp ? bmp->dib.get() : nullptr;
            if (d && d->bpp != 32) break;
            auto* pixels = d ? reinterpret_cast<uint32_t*>(gptr(d->bits_va, d->pitch * d->height)) : _pic.pixels.data();
            bool hollow = false;
            const auto cr = resolve_brush_colorref(brush, hollow);
            if (!pixels || hollow) break;
            const uint32_t color = 0xff000000u | ((cr & 255) << 16) | (cr & 0xff00) | ((cr >> 16) & 255);
            int32_t ox = 0, oy = 0;
            if (!d) wnd_screen_origin(dc->aux0, ox, oy);
            const int width = d ? d->width : _pic.width, height = d ? d->height : _pic.height;
            const int l = std::max<int>(0, int16_t(rd16(rc)) + ox), r = std::min<int>(width, int16_t(rd16(rc + 4)) + ox);
            const int t = std::max<int>(0, int16_t(rd16(rc + 2)) + oy), b = std::min<int>(height, int16_t(rd16(rc + 6)) + oy);
            for (int y = t; y < b && l < r; ++y) {
                const int row = d && !d->top_down ? height - 1 - y : y;
                auto* scan = pixels + row * (d ? d->pitch / 4 : width);
                std::fill(scan + l, scan + r, color);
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
            auto* tf = fh <= 96 ? win16_face(face && face->flag0, face && face->aux2 >= 600) : nullptr;
            const int tw = tf ? tf->measure(text, fh) : int(text.size()) * 6 * scale, th = tf ? fh : 7 * scale;
            ret = th;
            if (fmt & 1024) {
                wr16(rc + 4, l + tw);
                wr16(rc + 6, t + th);
                break;
            }
            int32_t ox, oy;
            wnd_screen_origin(dc->aux0, ox, oy);
            const int x = (fmt & 1) ? (l + r - tw) / 2 : (fmt & 2) ? r - tw : l;
            const int y = (fmt & 4) ? (t + b - th) / 2 : (fmt & 8) ? b - th : t;
            const auto cr = dc->text_color;
            if (_trace) fprintf(stderr, "DRAW %s (%d,%d) %x %x\n", text.c_str(), x + ox, y + oy, cr, fmt);
            auto* bm = get_handle(dc->aux1, HandleKind::kBitmap);
            if (tf) {
                const uint32_t fg = ((cr & 255) << 16) | (cr & 0xff00) | ((cr >> 16) & 255);
                auto* d = bm ? bm->dib.get() : nullptr;
                if (d && (d->bpp == 32 || d->bpp == 8))
                    win16_text(*tf, fh, text, x, y, l, t, r, b, fg, gptr(d->bits_va, d->pitch * d->height), d->width, d->height,
                               d->pitch, d->top_down, d->bpp == 8 ? d->palette : nullptr);
                else if (!d)
                    win16_text(*tf, fh, text, x + ox, y + oy, l + ox, t + oy, r + ox, b + oy, fg,
                               reinterpret_cast<uint8_t*>(_pic.pixels.data()), _pic.width, _pic.height, _pic.width * 4, true,
                               nullptr);
            } else if (bm && bm->dib) {
                auto& d = *bm->dib;
                gdi_draw_text_pixels(gptr(d.bits_va, d.pitch * d.height), d.width, d.height, d.pitch, d.bpp, d.top_down, x, y, l, t,
                                     r, b, text, 0xff000000u | ((cr & 255) << 16) | (cr & 0xff00) | ((cr >> 16) & 255), 0, false,
                                     scale);
            } else if (_pic.pixels.size() == size_t(_pic.width) * _pic.height)
                gdi_draw_text_pixels(reinterpret_cast<uint8_t*>(_pic.pixels.data()), _pic.width, _pic.height, _pic.width * 4, 32,
                                     true, x + ox, y + oy, l + ox, t + oy, r + ox, b + oy, text,
                                     0xff000000u | ((cr & 255) << 16) | (cr & 0xff00) | ((cr >> 16) & 255), 0, false, scale);
            break;
        }
        case 87: ret = 2u; break; // DialogBox -> IDCANCEL (headless/stub)
        case 88: ret = 1u; break; // EndDialog
        case 92: ret = 1u; break; // SetDlgItemText
        case 93: ret = 0u; break; // GetDlgItemText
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
                        auto* tf = fh <= 96 ? win16_face(font && font->flag0, font && font->aux2 >= 600) : nullptr;
                        const int scale = fh >= 14 ? 2 : 1;
                        const int th = tf ? fh : 7 * scale;
                        const int tw = tf ? tf->measure(w.title, fh) : int(w.title.size()) * 6 * scale;
                        const int tx = x + border + 2, ty = y + (w.h - th) / 2;
                        auto* bits = reinterpret_cast<uint8_t*>(pixels);
                        if (tf)
                            win16_text(*tf, fh, w.title, tx, ty, left + border, top + border, right - border, bottom - border,
                                       0, bits, _pic.width, _pic.height, _pic.width * 4, true, nullptr);
                        else
                            gdi_draw_text_pixels(bits, _pic.width, _pic.height, _pic.width * 4, 32, true, tx, ty,
                                                 left + border, top + border, right - border, bottom - border,
                                                 w.title, 0xff000000u, 0xffffffffu, false, scale);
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
            while (_msg_queue.empty() && !machine.stopped() && !_quit_posted) {
                pump_window_events();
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
            push_msg(m);
            ret = 1u;
            break;
        }
        case 111: { // SendMessage(hwnd, msg, wp, lp)
            const uint16_t hwnd = a.u16(), msg = a.u16(), wp = a.u16();
            const uint32_t lp = a.u32();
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
                if (ch && _msg_queue.size() < 4096u) {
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
                memcpy(&ret, w.extra + idx, bytes);
                if (set) memcpy(w.extra + idx, &value, bytes);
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
        case 150: ret = 1u; break; // LoadMenu
        case 154: ret = 0u; break; // CheckMenuItem
        case 155: ret = 0u; break; // EnableMenuItem
        case 158: ret = 1u; break; // SetMenu
        case 171: ret = 1u; break; // WinHelp
        case 173: ret = 1u; break; // LoadCursor
        case 174: ret = 1u; break; // LoadIcon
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
            if (_trace) fprintf(stderr, "load bitmap %x %x %s -> %x\n", module, id, name.c_str(), ret);
            break;
        }
        case 177: ret = 0u; break; // LoadAccelerators
        case 178: ret = 0u; break; // TranslateAccelerator
        case 179: { // GetSystemMetrics(idx)
            switch (a.u16()) {
            case 0: ret = _win16_width; break;  // SM_CXSCREEN
            case 1: ret = _win16_height; break; // SM_CYSCREEN
            default: ret = 0u; break;  // Zero non-client frame/menu so client maps cleanly at (0,0)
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
            if (clr_n && gptr(bmi + bi_size, clr_n * 4u)) memcpy(b.palette, _base + bmi + bi_size, clr_n * 4u);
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
                    memcpy(_base + ptr, pal, count * 4);
                else
                    memcpy(pal, _base + ptr, count * 4);
                ret = count;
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
                    if (w == sw && h == sh)
                        blit_visible(destdc->aux0, dx, dy, w, h, [&](int x, int y, int width, int height) {
                            present_gdi_bitmap(*bitmap->dib, dx + ox + x, dy + oy + y, width, height, sx + x, sy + y);
                        });
                    else
                        present_gdi_bitmap_stretch(*bitmap->dib, dx + ox, dy + oy, w, h, sx, sy, sw, sh);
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
