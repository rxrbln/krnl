// vrtl: Win32 RT_DIALOG (DLGTEMPLATE) parser, Win95 3D dialog renderer, and modal dialog engine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"

#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"

namespace vrtl {

namespace {

constexpr uint32_t kWmGetText       = 0x000Du;
constexpr uint32_t kWmGetTextLength = 0x000Eu;
constexpr uint32_t kWmSetText       = 0x000Cu;
constexpr uint32_t kWmPaint         = 0x000Fu;
constexpr uint32_t kWmClose         = 0x0010u;
constexpr uint32_t kWmKeyDown       = 0x0100u;
constexpr uint32_t kWmChar          = 0x0102u;
constexpr uint32_t kWmInitDialog    = 0x0110u;
constexpr uint32_t kWmCommand       = 0x0111u;
constexpr uint32_t kWmTimer         = 0x0113u;
constexpr uint32_t kWmLButtonDown   = 0x0201u;
constexpr uint32_t kEmSetLimitText  = 0x00C5u;
constexpr uint32_t kBmGetCheck      = 0x00F0u;
constexpr uint32_t kBmSetCheck      = 0x00F1u;
constexpr uint32_t kPbmSetRange     = 0x0401u;
constexpr uint32_t kPbmSetPos       = 0x0402u;
constexpr uint32_t kPbmDeltaPos     = 0x0403u;
constexpr uint32_t kPbmSetStep      = 0x0404u;
constexpr uint32_t kPbmStepIt       = 0x0405u;
constexpr uint32_t kPbmSetRange32   = 0x0406u;
constexpr uint32_t kPbmGetRange     = 0x0407u;
constexpr uint32_t kPbmGetPos       = 0x0408u;

// Minimal compact 5x7 ASCII font (0x20..0x7E) stored as 5 column bytes per glyph (LSB = top row)
const uint8_t kFont5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00}, {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, {0x40,0x40,0x40,0x40,0x40},
    {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78}, {0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20},
    {0x38,0x44,0x44,0x48,0x7F}, {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02}, {0x0C,0x52,0x52,0x52,0x3E},
    {0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00}, {0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78}, {0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38},
    {0x7C,0x14,0x14,0x14,0x08}, {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20},
    {0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C}, {0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C}, {0x44,0x64,0x54,0x4C,0x44}, {0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x7F,0x00,0x00}, {0x00,0x41,0x36,0x08,0x00}, {0x08,0x04,0x08,0x10,0x08},
};

void fill_rect(Picture& pic, int32_t x, int32_t y, int32_t w, int32_t h, uint32_t col) {
    if (w <= 0 || h <= 0) return;
    int32_t x0 = x < 0 ? 0 : x;
    int32_t y0 = y < 0 ? 0 : y;
    int32_t x1 = x + w > static_cast<int32_t>(pic.width)  ? static_cast<int32_t>(pic.width)  : x + w;
    int32_t y1 = y + h > static_cast<int32_t>(pic.height) ? static_cast<int32_t>(pic.height) : y + h;
    for (int32_t yy = y0; yy < y1; ++yy) {
        uint32_t* row = pic.pixels.data() + static_cast<size_t>(yy) * pic.width;
        for (int32_t xx = x0; xx < x1; ++xx) row[xx] = col;
    }
}

void draw_bevel(Picture& pic, int32_t x, int32_t y, int32_t w, int32_t h, bool sunken) {
    const uint32_t hi = sunken ? 0xFF606060u : 0xFFFFFFFFu;
    const uint32_t lo = sunken ? 0xFFFFFFFFu : 0xFF404040u;
    fill_rect(pic, x, y, w, 1, hi);
    fill_rect(pic, x, y, 1, h, hi);
    fill_rect(pic, x, y + h - 1, w, 1, lo);
    fill_rect(pic, x + w - 1, y, 1, h, lo);
}

void draw_text(Picture& pic, int32_t x, int32_t y, int32_t max_w, int32_t max_h, const std::string& s, uint32_t col) {
    int32_t cx = x, cy = y;
    for (char ch : s) {
        if (ch == '&') continue; // skip Win32 accelerator underline marker
        if (ch == '\r') continue;
        if (ch == '\n') { cx = x; cy += 10; continue; }
        if (max_w > 0 && cx + 6 > x + max_w) { cx = x; cy += 10; }
        if (max_h > 0 && cy + 7 > y + max_h) break;
        if (ch >= 0x20 && ch <= 0x7E) {
            const uint8_t* g = kFont5x7[ch - 0x20];
            for (int32_t col_i = 0; col_i < 5; ++col_i) {
                const uint8_t bits = g[col_i];
                for (int32_t row_i = 0; row_i < 7; ++row_i) {
                    if (bits & (1u << row_i)) {
                        const int32_t px = cx + col_i, py = cy + row_i;
                        if (px >= 0 && py >= 0 && px < static_cast<int32_t>(pic.width) && py < static_cast<int32_t>(pic.height)) {
                            pic.pixels[static_cast<size_t>(py) * pic.width + static_cast<size_t>(px)] = col;
                        }
                    }
                }
            }
        }
        cx += 6;
    }
}

// Parse UTF-16LE NUL-terminated string or 0xFFFF+ordinal from DLGTEMPLATE resource
std::string read_dlg_sz_or_ord(const Win& w, uint32_t base, uint32_t& off, uint32_t limit, uint16_t* ord_out = nullptr) {
    if (ord_out) *ord_out = 0;
    if (off + 2u > limit) return {};
    const uint16_t first = w.rd16(base + off);
    off += 2u;
    if (first == 0u) return {};
    if (first == 0xFFFFu) {
        if (off + 2u <= limit) {
            const uint16_t ord = w.rd16(base + off);
            off += 2u;
            if (ord_out) *ord_out = ord;
        }
        return {};
    }
    std::string out;
    out.push_back(static_cast<char>(first & 0xFFu));
    while (off + 2u <= limit) {
        const uint16_t ch = w.rd16(base + off);
        off += 2u;
        if (ch == 0u) break;
        if (out.size() < 4096u) out.push_back(static_cast<char>(ch & 0xFFu));
    }
    return out;
}

} // namespace

void Win::register_dialogs() {
    auto u = [&](const char* name, uint8_t n, ApiFn fn) { return register_api("user32.dll", name, 0, n, fn); };
    u("DialogBoxParamA",     5, &Win::u32_dialog_box_param_a);
    u("DialogBoxParamW",     5, &Win::u32_dialog_box_param_w);
    u("CreateDialogParamA",  5, &Win::u32_create_dialog_param_a);
    u("EndDialog",           2, &Win::u32_end_dialog);
    _def_dlg_proc_va = u("DefDlgProcA", 4, &Win::u32_def_dlg_proc_a);
    u("DefDlgProcW",         4, &Win::u32_def_dlg_proc_a);
    u("IsDialogMessageA",    2, &Win::u32_is_dialog_message_a);
    u("IsDialogMessageW",    2, &Win::u32_is_dialog_message_a);
    u("GetDlgItem",          2, &Win::u32_get_dlg_item);
    u("GetDlgCtrlID",        1, &Win::u32_get_dlg_ctrl_id);
    u("GetDlgItemTextA",     4, &Win::u32_get_dlg_item_text_a);
    u("SetDlgItemTextA",     3, &Win::u32_set_dlg_item_text_a);
    u("SendDlgItemMessageA", 5, &Win::u32_send_dlg_item_msg_a);
    u("CheckDlgButton",      3, &Win::u32_check_dlg_button);
    u("IsDlgButtonChecked",  2, &Win::u32_is_dlg_button_checked);
    u("CheckRadioButton",    4, &Win::u32_check_radio_button);
}

uint32_t Win::u32_dialog_box_param_a(Machine&, abi::x86::VmRegs& regs) { return u32_dialog_box_common(regs, false); }
uint32_t Win::u32_dialog_box_param_w(Machine&, abi::x86::VmRegs& regs) { return u32_dialog_box_common(regs, true); }

uint32_t Win::u32_dialog_box_common(abi::x86::VmRegs& regs, bool wide) {
    const uint32_t hinst     = arg(regs, 0);
    const uint32_t tmpl_arg  = arg(regs, 1);
    const uint32_t dlg_proc  = arg(regs, 3);
    const uint32_t init_param= arg(regs, 4);

    std::string rname;
    uint32_t nid = 0;
    if (tmpl_arg < 0x10000u) nid = tmpl_arg; else rname = wide ? read_wstr_ascii(tmpl_arg) : read_cstr(tmpl_arg);
    if (_dlg_stack.size() >= 16u) return 0xFFFFFFFFu;
    uint32_t rsz = 0;
    const uint32_t rva = find_pe_resource(hinst, 5u /* RT_DIALOG */, {}, nid, rname, rsz);
    if (!rva || rsz < 18u) {
        fprintf(stderr, "vrtl[win]: DialogBoxParamA template 0x%x not found\n", tmpl_arg);
        return 0xFFFFFFFFu;
    }

    DialogState dlg;
    dlg.dlg_proc = dlg_proc;
    // Save caller return address & post-stdcall ESP so EndDialog resumes directly after the call
    dlg.saved_rip = rd32(static_cast<uint32_t>(regs.rsp));
    dlg.saved_rsp = static_cast<uint32_t>(regs.rsp) + 4u + 5u * 4u;

    uint32_t off = 0;
    const uint16_t sig0 = rd16(rva + 0u), sig1 = rd16(rva + 2u);
    const bool is_ex = (sig0 == 1u && sig1 == 0xFFFFu);
    if (is_ex && rsz < 26u) return 0xFFFFFFFFu;
    uint32_t style = 0;
    uint16_t n_items = 0;
    int16_t dx = 0, dy = 0, dcx = 240, dcy = 160;
    if (is_ex) {
        style   = rd32(rva + 12u);
        n_items = rd16(rva + 16u);
        dx  = static_cast<int16_t>(rd16(rva + 18u));
        dy  = static_cast<int16_t>(rd16(rva + 20u));
        dcx = static_cast<int16_t>(rd16(rva + 22u));
        dcy = static_cast<int16_t>(rd16(rva + 24u));
        off = 26u;
    } else {
        style   = rd32(rva + 0u);
        n_items = rd16(rva + 8u);
        dx  = static_cast<int16_t>(rd16(rva + 10u));
        dy  = static_cast<int16_t>(rd16(rva + 12u));
        dcx = static_cast<int16_t>(rd16(rva + 14u));
        dcy = static_cast<int16_t>(rd16(rva + 16u));
        off = 18u;
    }
    (void)dx; (void)dy;
    // Scale Win32 dialog units (~1.75x horizontally, ~1.75x vertically) and center in 640x480
    dlg.w = (static_cast<int32_t>(dcx) * 7) / 4 + 16;
    dlg.h = (static_cast<int32_t>(dcy) * 7) / 4 + 34;
    if (dlg.w < 200) dlg.w = 200;
    if (dlg.w > 620) dlg.w = 620;
    if (dlg.h < 100) dlg.h = 100;
    if (dlg.h > 460) dlg.h = 460;
    dlg.x = (640 - dlg.w) / 2;
    dlg.y = (480 - dlg.h) / 2;

    (void)read_dlg_sz_or_ord(*this, rva, off, rsz); // menu
    (void)read_dlg_sz_or_ord(*this, rva, off, rsz); // window class
    dlg.title = read_dlg_sz_or_ord(*this, rva, off, rsz);
    if (style & 0x0040u /* DS_SETFONT */) {
        if (off + 2u <= rsz) off += 2u; // pointsize
        if (is_ex && off + 4u <= rsz) off += 4u; // weight + italic + charset
        (void)read_dlg_sz_or_ord(*this, rva, off, rsz); // typeface
    }

    // Create dialog HWND
    {
        auto wnd = std::make_unique<WinWnd>();
        wnd->class_name = "#32770";
        wnd->title = dlg.title;
        wnd->wndproc = dlg_proc;
        wnd->style = style;
        wnd->x = dlg.x; wnd->y = dlg.y; wnd->w = dlg.w; wnd->h = dlg.h;
        wnd->visible = true;
        HandleObj ho;
        ho.kind = HandleKind::kWindow;
        ho.wnd = std::move(wnd);
        dlg.hdlg = alloc_handle(std::move(ho));
        if (!dlg.hdlg) return 0xFFFFFFFFu;
    }

    // Parse all DLGITEMTEMPLATE controls (capped to prevent handle exhaustion)
    if (n_items > 256u) n_items = 256u;
    for (uint16_t i = 0; i < n_items; ++i) {
        if (off > rsz || (off + 3u) < off) break;
        off = (off + 3u) & ~3u; // DWORD-aligned
        const uint32_t item_hdr = is_ex ? 24u : 18u;
        if (off > rsz || rsz - off < item_hdr) break;
        DlgCtrl c;
        if (is_ex) {
            c.style = rd32(rva + off + 8u);
            c.x  = (static_cast<int16_t>(rd16(rva + off + 12u)) * 7) / 4;
            c.y  = (static_cast<int16_t>(rd16(rva + off + 14u)) * 7) / 4;
            c.w  = (static_cast<int16_t>(rd16(rva + off + 16u)) * 7) / 4;
            c.h  = (static_cast<int16_t>(rd16(rva + off + 18u)) * 7) / 4;
            c.id = static_cast<uint16_t>(rd32(rva + off + 20u));
            off += 24u;
        } else {
            c.style = rd32(rva + off + 0u);
            c.x  = (static_cast<int16_t>(rd16(rva + off + 8u)) * 7) / 4;
            c.y  = (static_cast<int16_t>(rd16(rva + off + 10u)) * 7) / 4;
            c.w  = (static_cast<int16_t>(rd16(rva + off + 12u)) * 7) / 4;
            c.h  = (static_cast<int16_t>(rd16(rva + off + 14u)) * 7) / 4;
            c.id = rd16(rva + off + 16u);
            off += 18u;
        }
        uint16_t cls_ord = 0;
        const std::string cls_str = read_dlg_sz_or_ord(*this, rva, off, rsz, &cls_ord);
        if (cls_ord) {
            c.atom = cls_ord;
        } else {
            const std::string cl = to_lower(cls_str);
            if (cl == "button") c.atom = 0x0080u;
            else if (cl == "edit") c.atom = 0x0081u;
            else if (cl == "static") c.atom = 0x0082u;
            else if (cl == "listbox" || cl == "systreeview32") c.atom = 0x0083u;
            else if (cl == "combobox") c.atom = 0x0085u;
            else if (cl == "msctls_progress32" || cl == "msctls_progress") c.atom = 0x0086u;
            else c.atom = 0x0082u;
        }
        c.text = read_dlg_sz_or_ord(*this, rva, off, rsz);
        if (off + 2u <= rsz) {
            const uint16_t extra = rd16(rva + off);
            off += 2u;
            if (extra > rsz - off) break;
            off += extra;
        }
        auto cw = std::make_unique<WinWnd>();
        cw->class_name = cls_str;
        cw->title = c.text;
        cw->x = c.x; cw->y = c.y; cw->w = c.w; cw->h = c.h;
        cw->style = c.style;
        cw->user_data = c.id;
        cw->visible = true;
        HandleObj cho;
        cho.kind = HandleKind::kWindow;
        cho.wnd = std::move(cw);
        c.hwnd = alloc_handle(std::move(cho));

        if (dlg.focus_idx < 0 && c.atom == 0x0081u) dlg.focus_idx = static_cast<int32_t>(dlg.ctrls.size());
        dlg.ctrls.push_back(std::move(c));
    }
    if (dlg.focus_idx < 0) {
        for (size_t i = 0; i < dlg.ctrls.size(); ++i) {
            if (dlg.ctrls[i].atom == 0x0080u) { dlg.focus_idx = static_cast<int32_t>(i); break; }
        }
    }

    if (!_allow_window || (!_window && !Window::possible(_vm.ring()))) {
        fprintf(stderr, "vrtl[win]: Dialog \"%s\" (%zu controls):\n", dlg.title.c_str(), dlg.ctrls.size());
        for (const DlgCtrl& c : dlg.ctrls) {
            if (!c.text.empty()) fprintf(stderr, "  [%u] %s\n", c.id, c.text.c_str());
        }
    }

    const uint32_t hdlg = dlg.hdlg;
    const uint32_t first_ctrl = (dlg.focus_idx >= 0 && static_cast<size_t>(dlg.focus_idx) < dlg.ctrls.size())
                                ? dlg.ctrls[static_cast<size_t>(dlg.focus_idx)].hwnd : 0u;
    if (_pic.width && _pic.height && _pic.pixels.size() == size_t{_pic.width} * _pic.height) {
        dlg.saved_bg = _pic.pixels;
        dlg.saved_bg_w = _pic.width;
        dlg.saved_bg_h = _pic.height;
    }
    _dlg_stack.push_back(std::move(dlg));

    // Point execution at the modal dialog loop stub, then invoke WM_INITDIALOG on top of it
    regs.rip = _dlg_loop_stub_va;
    regs.rsp = _dlg_stack.back().saved_rsp;
    if (dlg_proc) {
        const uint32_t args[4] = {hdlg, kWmInitDialog, first_ctrl, init_param};
        invoke_callback(regs, dlg_proc, args, 4u);
    }
    return 0u;
}

uint32_t Win::u32_create_dialog_param_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hinst      = arg(regs, 0);
    const uint32_t tmpl_arg   = arg(regs, 1);
    const uint32_t parent_h   = arg(regs, 2);
    const uint32_t dlg_proc   = arg(regs, 3);
    const uint32_t init_param = arg(regs, 4);

    std::string rname;
    uint32_t nid = 0;
    if (tmpl_arg < 0x10000u) nid = tmpl_arg; else rname = read_cstr(tmpl_arg);
    uint32_t rsz = 0;
    const uint32_t rva = find_pe_resource(hinst, 5u /* RT_DIALOG */, {}, nid, rname, rsz);
    if (!rva || rsz < 18u) return 0u;

    uint32_t off = 0;
    const uint16_t sig0 = rd16(rva + 0u), sig1 = rd16(rva + 2u);
    const bool is_ex = (sig0 == 1u && sig1 == 0xFFFFu);
    if (is_ex && rsz < 26u) return 0u;
    uint32_t style = 0;
    uint16_t n_items = 0;
    int16_t dx = 0, dy = 0, dcx = 240, dcy = 160;
    if (is_ex) {
        style   = rd32(rva + 12u);
        n_items = rd16(rva + 16u);
        dx  = static_cast<int16_t>(rd16(rva + 18u));
        dy  = static_cast<int16_t>(rd16(rva + 20u));
        dcx = static_cast<int16_t>(rd16(rva + 22u));
        dcy = static_cast<int16_t>(rd16(rva + 24u));
        off = 26u;
    } else {
        style   = rd32(rva + 0u);
        n_items = rd16(rva + 8u);
        dx  = static_cast<int16_t>(rd16(rva + 10u));
        dy  = static_cast<int16_t>(rd16(rva + 12u));
        dcx = static_cast<int16_t>(rd16(rva + 14u));
        dcy = static_cast<int16_t>(rd16(rva + 16u));
        off = 18u;
    }
    int32_t wx = (static_cast<int32_t>(dx) * 7) / 4;
    int32_t wy = (static_cast<int32_t>(dy) * 7) / 4;
    int32_t ww = (static_cast<int32_t>(dcx) * 7) / 4 + 16;
    int32_t wh = (static_cast<int32_t>(dcy) * 7) / 4 + 34;
    if (ww < 64) ww = 64;
    if (ww > 4096) ww = 4096;
    if (wh < 32) wh = 32;
    if (wh > 4096) wh = 4096;

    (void)read_dlg_sz_or_ord(*this, rva, off, rsz); // menu
    (void)read_dlg_sz_or_ord(*this, rva, off, rsz); // window class
    const std::string title = read_dlg_sz_or_ord(*this, rva, off, rsz);
    if (style & 0x0040u /* DS_SETFONT */) {
        if (off + 2u <= rsz) off += 2u;
        if (is_ex && off + 4u <= rsz) off += 4u;
        (void)read_dlg_sz_or_ord(*this, rva, off, rsz);
    }

    auto wnd = std::make_unique<WinWnd>();
    wnd->class_name = "#32770";
    wnd->title = title;
    wnd->wndproc = _def_dlg_proc_va ? _def_dlg_proc_va : _def_wndproc_va;
    wnd->style = style;
    wnd->parent = parent_h;
    wnd->hinstance = hinst;
    wnd->x = wx; wnd->y = wy; wnd->w = ww; wnd->h = wh;
    wnd->visible = (style & 0x10000000u /* WS_VISIBLE */) != 0u;
    if (dlg_proc) memcpy(wnd->extra + 4u, &dlg_proc, 4u); // DWL_DLGPROC
    HandleObj ho;
    ho.kind = HandleKind::kWindow;
    ho.wnd = std::move(wnd);
    const uint32_t hdlg = alloc_handle(std::move(ho));
    if (!hdlg) return 0u;
    if (parent_h) {
        if (HandleObj* po = get_handle(parent_h, HandleKind::kWindow); po && po->wnd) {
            po->wnd->children.push_back(hdlg);
        }
    }

    uint32_t first_ctrl = 0u;
    if (n_items > 256u) n_items = 256u;
    for (uint16_t i = 0; i < n_items; ++i) {
        if (off > rsz || (off + 3u) < off) break;
        off = (off + 3u) & ~3u;
        const uint32_t item_hdr = is_ex ? 24u : 18u;
        if (off > rsz || rsz - off < item_hdr) break;
        uint32_t cstyle = 0;
        int32_t cx = 0, cy = 0, cw_v = 0, ch_v = 0;
        uint16_t cid = 0;
        if (is_ex) {
            cstyle = rd32(rva + off + 8u);
            cx = (static_cast<int16_t>(rd16(rva + off + 12u)) * 7) / 4;
            cy = (static_cast<int16_t>(rd16(rva + off + 14u)) * 7) / 4;
            cw_v = (static_cast<int16_t>(rd16(rva + off + 16u)) * 7) / 4;
            ch_v = (static_cast<int16_t>(rd16(rva + off + 18u)) * 7) / 4;
            cid = static_cast<uint16_t>(rd32(rva + off + 20u));
            off += 24u;
        } else {
            cstyle = rd32(rva + off + 0u);
            cx = (static_cast<int16_t>(rd16(rva + off + 8u)) * 7) / 4;
            cy = (static_cast<int16_t>(rd16(rva + off + 10u)) * 7) / 4;
            cw_v = (static_cast<int16_t>(rd16(rva + off + 12u)) * 7) / 4;
            ch_v = (static_cast<int16_t>(rd16(rva + off + 14u)) * 7) / 4;
            cid = rd16(rva + off + 16u);
            off += 18u;
        }
        uint16_t cls_ord = 0;
        const std::string cls_str = read_dlg_sz_or_ord(*this, rva, off, rsz, &cls_ord);
        const std::string ctext = read_dlg_sz_or_ord(*this, rva, off, rsz);
        if (off + 2u <= rsz) {
            const uint16_t extra = rd16(rva + off);
            off += 2u;
            if (extra > rsz - off) break;
            off += extra;
        }
        auto cw = std::make_unique<WinWnd>();
        cw->class_name = cls_ord ? ("#" + std::to_string(cls_ord)) : to_lower(cls_str);
        cw->title = ctext;
        cw->wndproc = _def_wndproc_va;
        cw->parent = hdlg;
        cw->ctrl_id = cid;
        cw->user_data = cid;
        cw->style = cstyle;
        cw->x = cx; cw->y = cy; cw->w = cw_v; cw->h = ch_v;
        cw->visible = (cstyle & 0x10000000u) != 0u;
        HandleObj cho;
        cho.kind = HandleKind::kWindow;
        cho.wnd = std::move(cw);
        const uint32_t ch = alloc_handle(std::move(cho));
        if (ch) {
            if (!first_ctrl && (cstyle & 0x00010000u /* WS_TABSTOP */)) first_ctrl = ch;
            if (HandleObj* do_h = get_handle(hdlg, HandleKind::kWindow); do_h && do_h->wnd) {
                do_h->wnd->children.push_back(ch);
            }
        }
    }

    regs.rax = hdlg;
    if (dlg_proc) {
        const uint32_t args[4] = {hdlg, kWmInitDialog, first_ctrl, init_param};
        invoke_callback(regs, dlg_proc, args, 4u, true);
    }
    return hdlg;
}

void Win::render_active_dialog() {
    if (_dlg_stack.empty()) return;
    DialogState& dlg = _dlg_stack.back();
    if (!dlg.dirty) return;
    dlg.dirty = false;
    if (!_allow_window) return;
    if (!_window && Window::possible(_vm.ring())) {
        _window = std::make_unique<Window>(_vm.ring(), dlg.title.empty() ? "vrtl Win32" : dlg.title.c_str());
    }
    if (!_window) return;

    if (_pic.format != abi::Fmt2d::kXrgb8888 || _pic.width < 640u || _pic.height < 480u ||
        _pic.pixels.size() != static_cast<size_t>(_pic.width) * _pic.height) {
        _pic.format = abi::Fmt2d::kXrgb8888;
        _pic.width = 640u;
        _pic.height = 480u;
        _pic.pixels.assign(640u * 480u, 0xFF102038u);
    }

    // Dialog frame & title bar
    fill_rect(_pic, dlg.x, dlg.y, dlg.w, dlg.h, 0xFFC0C0C0u);
    draw_bevel(_pic, dlg.x, dlg.y, dlg.w, dlg.h, false);
    fill_rect(_pic, dlg.x + 3, dlg.y + 3, dlg.w - 6, 18, 0xFF000080u);
    const std::string title = dlg.title.empty() ? "Setup" : dlg.title;
    draw_text(_pic, dlg.x + 8, dlg.y + 8, dlg.w - 16, 10, title, 0xFFFFFFFFu);

    const int32_t ox = dlg.x + 8;
    const int32_t oy = dlg.y + 24;
    for (size_t i = 0; i < dlg.ctrls.size(); ++i) {
        const DlgCtrl& c = dlg.ctrls[i];
        const int32_t cx = ox + c.x, cy = oy + c.y;
        const bool focused = static_cast<int32_t>(i) == dlg.focus_idx;
        if (c.atom == 0x0081u) { // EDIT
            fill_rect(_pic, cx, cy, c.w, c.h, 0xFFFFFFFFu);
            draw_bevel(_pic, cx, cy, c.w, c.h, true);
            std::string shown = c.text;
            if (focused) shown.push_back('_');
            draw_text(_pic, cx + 4, cy + 4, c.w - 8, c.h - 4, shown, 0xFF000000u);
            if (focused) draw_bevel(_pic, cx - 1, cy - 1, c.w + 2, c.h + 2, false);
        } else if (c.atom == 0x0086u) { // PROGRESS BAR (msctls_progress32)
            fill_rect(_pic, cx, cy, c.w, c.h, 0xFFE0E0E0u);
            draw_bevel(_pic, cx, cy, c.w, c.h, true);
            const int64_t span = static_cast<int64_t>(c.prog_max) - static_cast<int64_t>(c.prog_min);
            int64_t rel = static_cast<int64_t>(c.prog_pos) - static_cast<int64_t>(c.prog_min);
            if (rel < 0) rel = 0;
            if (span > 0 && rel > span) rel = span;
            const int32_t inner_w = c.w > 4 ? c.w - 4 : 0;
            const int32_t inner_h = c.h > 4 ? c.h - 4 : 0;
            const int32_t fill_w = (span > 0 && inner_w > 0) ? static_cast<int32_t>((rel * inner_w) / span) : 0;
            if (fill_w > 0 && inner_h > 0) {
                for (int32_t bx = 0; bx < fill_w; bx += 10) {
                    const int32_t bw = (bx + 8 <= fill_w) ? 8 : (fill_w - bx);
                    fill_rect(_pic, cx + 2 + bx, cy + 2, bw, inner_h, 0xFF000080u);
                }
            }
        } else if (c.atom == 0x0083u) { // LISTBOX / TREEVIEW
            fill_rect(_pic, cx, cy, c.w, c.h, 0xFFFFFFFFu);
            draw_bevel(_pic, cx, cy, c.w, c.h, true);
            if (!c.text.empty()) draw_text(_pic, cx + 4, cy + 4, c.w - 8, c.h - 8, c.text, 0xFF000000u);
        } else if (c.atom == 0x0080u) { // BUTTON
            const uint32_t btype = c.style & 0x0Fu;
            if (btype == 2u || btype == 3u || btype == 4u || btype == 9u) { // checkbox / radio
                fill_rect(_pic, cx, cy + 2, 12, 12, 0xFFFFFFFFu);
                draw_bevel(_pic, cx, cy + 2, 12, 12, true);
                if (c.checked) fill_rect(_pic, cx + 3, cy + 5, 6, 6, 0xFF000000u);
                draw_text(_pic, cx + 16, cy + 4, c.w - 16, c.h, c.text, 0xFF000000u);
            } else {
                fill_rect(_pic, cx, cy, c.w, c.h, focused ? 0xFFD8D8E8u : 0xFFC0C0C0u);
                draw_bevel(_pic, cx, cy, c.w, c.h, false);
                draw_text(_pic, cx + 6, cy + (c.h > 10 ? (c.h - 7) / 2 : 2), c.w - 8, c.h, c.text, 0xFF000000u);
            }
        } else { // STATIC / other
            draw_text(_pic, cx, cy, c.w, c.h, c.text, 0xFF000000u);
        }
    }
    _last_dlg_render_ns = qpc_now() * 1000ull;
    _window->show(_pic, false);
}

void Win::maybe_render_active_dialog(bool force) {
    if (_dlg_stack.empty() || !_dlg_stack.back().dirty) return;
    const uint64_t now_ns = qpc_now() * 1000ull;
    if (force || now_ns - _last_dlg_render_ns >= 33'000'000ull) {
        render_active_dialog();
    }
}

uint32_t Win::u32_message_box_a(Machine&, abi::x86::VmRegs& regs) { return u32_message_box_common(regs, false); }
uint32_t Win::u32_message_box_w(Machine&, abi::x86::VmRegs& regs) { return u32_message_box_common(regs, true); }

uint32_t Win::u32_check_dlg_button(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdlg = arg(regs, 0), id = arg(regs, 1), chk = arg(regs, 2);
    for (DialogState& d : _dlg_stack) {
        if (d.hdlg != hdlg) continue;
        for (DlgCtrl& c : d.ctrls) {
            if (c.id == id) { c.checked = (chk != 0u); d.dirty = true; return 1u; }
        }
    }
    return 1u;
}

uint32_t Win::u32_is_dlg_button_checked(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdlg = arg(regs, 0), id = arg(regs, 1);
    for (const DialogState& d : _dlg_stack) {
        if (d.hdlg != hdlg) continue;
        for (const DlgCtrl& c : d.ctrls) {
            if (c.id == id) return c.checked ? 1u : 0u;
        }
    }
    return 0u;
}

uint32_t Win::u32_check_radio_button(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdlg = arg(regs, 0), first = arg(regs, 1), last = arg(regs, 2), check = arg(regs, 3);
    for (DialogState& d : _dlg_stack) {
        if (d.hdlg != hdlg) continue;
        for (DlgCtrl& c : d.ctrls) {
            if (c.id >= first && c.id <= last) c.checked = (c.id == check);
        }
        d.dirty = true;
        return 1u;
    }
    return 1u;
}

uint32_t Win::u32_message_box_common(abi::x86::VmRegs& regs, bool wide) {
    const std::string text = wide ? read_wstr_ascii(arg(regs, 1), 2048u) : read_cstr(arg(regs, 1), 2048u);
    const std::string cap  = wide ? read_wstr_ascii(arg(regs, 2), 256u) : read_cstr(arg(regs, 2), 256u);
    const uint32_t utype   = arg(regs, 3);
    fprintf(stderr, "vrtl[win:MsgBox] [%s]: %s\n", cap.c_str(), text.c_str());

    const uint32_t btn_type = utype & 0x0Fu;
    const uint32_t headless_ret = (btn_type == 3u || btn_type == 4u) ? 6u /* IDYES */ : 1u /* IDOK */;
    if (_dlg_stack.size() >= 16u || !_allow_window || (!_window && !Window::possible(_vm.ring()))) {
        return headless_ret;
    }

    DialogState dlg;
    dlg.dlg_proc = 0u; // Built-in modal MessageBox (handled directly by handle_dialog_loop)
    dlg.saved_rip = rd32(static_cast<uint32_t>(regs.rsp));
    dlg.saved_rsp = static_cast<uint32_t>(regs.rsp) + 4u + 4u * 4u;
    dlg.title = cap.empty() ? "Message" : cap;

    // Estimate wrapped line count at ~68 chars per line (420px text width, 6px/char)
    int32_t lines = 1, col = 0;
    for (char ch : text) {
        if (ch == '\r') continue;
        if (ch == '\n' || col >= 68) { ++lines; col = 0; }
        else ++col;
    }
    if (lines < 2) lines = 2;
    if (lines > 24) lines = 24;
    const int32_t text_w = 420;
    const int32_t text_h = lines * 10 + 12;
    dlg.w = text_w + 28;
    dlg.h = text_h + 68;
    if (dlg.h < 110) dlg.h = 110;
    if (dlg.h > 420) dlg.h = 420;
    dlg.x = (640 - dlg.w) / 2;
    dlg.y = (480 - dlg.h) / 2;

    {
        auto wnd = std::make_unique<WinWnd>();
        wnd->class_name = "#32770";
        wnd->title = dlg.title;
        wnd->x = dlg.x; wnd->y = dlg.y; wnd->w = dlg.w; wnd->h = dlg.h;
        wnd->visible = true;
        HandleObj ho;
        ho.kind = HandleKind::kWindow;
        ho.wnd = std::move(wnd);
        dlg.hdlg = alloc_handle(std::move(ho));
        if (!dlg.hdlg) return headless_ret;
    }

    auto add_ctrl = [&](uint16_t id, uint16_t atom, int32_t x, int32_t y, int32_t w, int32_t h, const std::string& t) {
        DlgCtrl c;
        c.id = id; c.atom = atom; c.x = x; c.y = y; c.w = w; c.h = h; c.text = t;
        auto cw = std::make_unique<WinWnd>();
        cw->title = t; cw->x = x; cw->y = y; cw->w = w; cw->h = h; cw->user_data = id; cw->visible = true;
        HandleObj cho; cho.kind = HandleKind::kWindow; cho.wnd = std::move(cw);
        c.hwnd = alloc_handle(std::move(cho));
        dlg.ctrls.push_back(std::move(c));
    };

    add_ctrl(0xFFFFu, 0x0082u, 6, 8, text_w, dlg.h - 68, text);

    struct BtnSpec { uint16_t id; const char* label; };
    std::vector<BtnSpec> btns;
    switch (btn_type) {
    case 1u: btns = {{1u, "OK"}, {2u, "Cancel"}}; break;                         // MB_OKCANCEL
    case 2u: btns = {{3u, "Abort"}, {4u, "Retry"}, {5u, "Ignore"}}; break;       // MB_ABORTRETRYIGNORE
    case 3u: btns = {{6u, "Yes"}, {7u, "No"}, {2u, "Cancel"}}; break;            // MB_YESNOCANCEL
    case 4u: btns = {{6u, "Yes"}, {7u, "No"}}; break;                            // MB_YESNO
    case 5u: btns = {{4u, "Retry"}, {2u, "Cancel"}}; break;                      // MB_RETRYCANCEL
    default: btns = {{1u, "OK"}}; break;                                         // MB_OK
    }
    const int32_t bw = 76, bh = 24, gap = 10;
    const int32_t total_bw = static_cast<int32_t>(btns.size()) * bw + static_cast<int32_t>(btns.size() - 1u) * gap;
    int32_t bx = (dlg.w - 16 - total_bw) / 2;
    const int32_t by = dlg.h - 24 - bh - 10;
    dlg.focus_idx = static_cast<int32_t>(dlg.ctrls.size());
    for (const BtnSpec& b : btns) {
        add_ctrl(b.id, 0x0080u, bx, by, bw, bh, b.label);
        bx += bw + gap;
    }

    if (_pic.width && _pic.height && _pic.pixels.size() == size_t{_pic.width} * _pic.height) {
        dlg.saved_bg = _pic.pixels;
        dlg.saved_bg_w = _pic.width;
        dlg.saved_bg_h = _pic.height;
    }
    _dlg_stack.push_back(std::move(dlg));
    regs.rip = _dlg_loop_stub_va;
    regs.rsp = _dlg_stack.back().saved_rsp;
    return 0u;
}

void Win::handle_dialog_loop(Machine& machine, abi::x86::VmRegs& regs) {
    if (_dlg_stack.empty()) {
        machine.stop(Machine::Stop::kPowerOff);
        return;
    }
    DialogState& dlg = _dlg_stack.back();
    if (dlg.ended) {
        const uint32_t ret_rip = dlg.saved_rip;
        const uint32_t ret_rsp = dlg.saved_rsp;
        const uint32_t ret_val = dlg.result;
        if (dlg.saved_bg_w && dlg.saved_bg_h && dlg.saved_bg.size() == size_t{dlg.saved_bg_w} * dlg.saved_bg_h) {
            _pic.width = dlg.saved_bg_w;
            _pic.height = dlg.saved_bg_h;
            _pic.pixels = std::move(dlg.saved_bg);
            if (_window) _window->show(_pic, false);
        }
        for (const DlgCtrl& c : dlg.ctrls) close_handle(c.hwnd);
        close_handle(dlg.hdlg);
        _dlg_stack.pop_back();
        if (!_dlg_stack.empty()) _dlg_stack.back().dirty = true;
        regs.rip = ret_rip;
        regs.rsp = ret_rsp;
        regs.rax = ret_val;
        return;
    }

    // Headless mode: cannot interact visually, dismiss cleanly with IDCANCEL/0
    if (!_allow_window || (!_window && !Window::possible(_vm.ring()))) {
        dlg.ended = true;
        dlg.result = 0u;
        return;
    }

    render_active_dialog();
    pump_window_events();
    pump_timers();
    mix_dsound_audio();
    const bool thread_quit = _cur_thread < _threads.size() && _threads[_cur_thread].quit_posted;
    if (thread_quit || (_quit_posted && (_threads.size() <= 1u || _cur_thread == 0u))) {
        dlg.ended = true;
        dlg.result = 2u; // IDCANCEL
        return;
    }

    // Consume queued input events for the active dialog
    for (;;) {
        size_t match_idx = _msg_queue.size();
        for (size_t i = 0; i < _msg_queue.size(); ++i) {
            if (msg_matches_filter(_msg_queue[i], 0u, 0u, 0u)) { match_idx = i; break; }
        }
        if (match_idx == _msg_queue.size()) break;
        const WinMsg m = _msg_queue[match_idx];
        erase_msg_at(match_idx);
        if (m.msg == kWmClose) {
            dlg.ended = true;
            dlg.result = 2u;
            return;
        }
        if (m.msg == kWmTimer) {
            if (m.lparam != 0) {
                const uint32_t args[4] = {m.hwnd, kWmTimer, m.wparam, tick_ms()};
                invoke_callback(regs, m.lparam, args, 4u, false);
                return;
            }
            if (m.hwnd == dlg.hdlg && dlg.dlg_proc) {
                const uint32_t args[4] = {dlg.hdlg, kWmTimer, m.wparam, 0u};
                invoke_callback(regs, dlg.dlg_proc, args, 4u);
                return;
            }
            if (HandleObj* o = get_handle(m.hwnd, HandleKind::kWindow); o && o->wnd && o->wnd->wndproc && o->wnd->wndproc != _def_wndproc_va) {
                const uint32_t args[4] = {m.hwnd, kWmTimer, m.wparam, 0u};
                invoke_callback(regs, o->wnd->wndproc, args, 4u, false);
                return;
            }
            continue;
        }
        if (m.msg == kWmPaint) {
            if (m.hwnd == dlg.hdlg) dlg.dirty = true;
            continue;
        }
        if (m.hwnd == dlg.hdlg && m.msg >= 0x0400u) {
            // Forward posted WM_USER / WM_APP messages (e.g. worker thread completion / progress) to DlgProc
            if (dlg.dlg_proc) {
                const uint32_t args[4] = {dlg.hdlg, m.msg, m.wparam, m.lparam};
                invoke_callback(regs, dlg.dlg_proc, args, 4u);
                return;
            }
        }
        if (m.msg == kWmKeyDown) {
            if (m.wparam == 0x1Bu) { // Escape -> IDCANCEL (or single button for MB_OK)
                if (dlg.dlg_proc) {
                    const uint32_t args[4] = {dlg.hdlg, kWmCommand, 2u, 0u};
                    invoke_callback(regs, dlg.dlg_proc, args, 4u);
                } else {
                    uint32_t esc_id = 1u;
                    for (const DlgCtrl& c : dlg.ctrls) if (c.atom == 0x0080u && c.id == 2u) esc_id = 2u;
                    dlg.ended = true;
                    dlg.result = esc_id;
                }
                return;
            }
            if (m.wparam == 0x09u && !dlg.ctrls.empty()) { // Tab -> cycle EDIT/BUTTON focus
                for (size_t step = 1; step <= dlg.ctrls.size(); ++step) {
                    const size_t ni = static_cast<size_t>((dlg.focus_idx + static_cast<int32_t>(step)) % static_cast<int32_t>(dlg.ctrls.size()));
                    if (dlg.ctrls[ni].atom == 0x0081u || dlg.ctrls[ni].atom == 0x0080u) {
                        dlg.focus_idx = static_cast<int32_t>(ni);
                        dlg.dirty = true;
                        break;
                    }
                }
            } else if (m.wparam == 0x08u && dlg.focus_idx >= 0 && static_cast<size_t>(dlg.focus_idx) < dlg.ctrls.size()) { // Backspace
                DlgCtrl& c = dlg.ctrls[static_cast<size_t>(dlg.focus_idx)];
                if (c.atom == 0x0081u && !c.text.empty()) {
                    c.text.pop_back();
                    if (HandleObj* ho = get_handle(c.hwnd, HandleKind::kWindow); ho && ho->wnd) ho->wnd->title = c.text;
                    dlg.dirty = true;
                }
            } else if (m.wparam == 0x0Du) { // Enter -> trigger focused button or IDOK (1)
                uint32_t cmd_id = 1u, cmd_hwnd = 0u;
                if (dlg.focus_idx >= 0 && static_cast<size_t>(dlg.focus_idx) < dlg.ctrls.size() &&
                    dlg.ctrls[static_cast<size_t>(dlg.focus_idx)].atom == 0x0080u) {
                    cmd_id = dlg.ctrls[static_cast<size_t>(dlg.focus_idx)].id;
                    cmd_hwnd = dlg.ctrls[static_cast<size_t>(dlg.focus_idx)].hwnd;
                }
                if (dlg.dlg_proc) {
                    const uint32_t args[4] = {dlg.hdlg, kWmCommand, cmd_id, cmd_hwnd};
                    invoke_callback(regs, dlg.dlg_proc, args, 4u);
                } else {
                    dlg.ended = true;
                    dlg.result = cmd_id;
                }
                return;
            } else if (m.msg == kWmKeyDown && dlg.focus_idx >= 0 && static_cast<size_t>(dlg.focus_idx) < dlg.ctrls.size()) {
                uint32_t ch = m.ch;
                if (!ch) {
                    if (m.wparam == 0x20u || (m.wparam >= '0' && m.wparam <= '9')) ch = m.wparam;
                    else if (m.wparam >= 'A' && m.wparam <= 'Z') {
                        ch = (_key_state[0x10] & 0x80u) ? m.wparam : (m.wparam - 'A' + 'a');
                    }
                }
                if (ch >= 0x20u && ch < 0x7Fu) {
                    DlgCtrl& c = dlg.ctrls[static_cast<size_t>(dlg.focus_idx)];
                    if (c.atom == 0x0081u && c.text.size() < c.max_chars) {
                        c.text.push_back(static_cast<char>(ch));
                        if (HandleObj* ho = get_handle(c.hwnd, HandleKind::kWindow); ho && ho->wnd) ho->wnd->title = c.text;
                        dlg.dirty = true;
                    }
                }
            }
        } else if (m.msg == kWmChar && dlg.focus_idx >= 0 && static_cast<size_t>(dlg.focus_idx) < dlg.ctrls.size()) {
            DlgCtrl& c = dlg.ctrls[static_cast<size_t>(dlg.focus_idx)];
            if (c.atom == 0x0081u && m.wparam >= 0x20u && m.wparam < 0x7Fu && c.text.size() < c.max_chars) {
                c.text.push_back(static_cast<char>(m.wparam));
                if (HandleObj* ho = get_handle(c.hwnd, HandleKind::kWindow); ho && ho->wnd) ho->wnd->title = c.text;
                dlg.dirty = true;
            }
        } else if (m.msg == kWmLButtonDown) {
            const int32_t mx = static_cast<int16_t>(m.lparam & 0xFFFFu);
            const int32_t my = static_cast<int16_t>((m.lparam >> 16) & 0xFFFFu);
            const int32_t ox = dlg.x + 8, oy = dlg.y + 24;
            for (size_t i = 0; i < dlg.ctrls.size(); ++i) {
                DlgCtrl& c = dlg.ctrls[i];
                if (mx >= ox + c.x && mx < ox + c.x + c.w && my >= oy + c.y && my < oy + c.y + c.h) {
                    if (c.atom == 0x0081u) {
                        dlg.focus_idx = static_cast<int32_t>(i);
                        dlg.dirty = true;
                    } else if (c.atom == 0x0080u) {
                        dlg.focus_idx = static_cast<int32_t>(i);
                        const uint32_t btype = c.style & 0x0Fu;
                        if (btype == 2u || btype == 3u) c.checked = !c.checked;
                        dlg.dirty = true;
                        if (dlg.dlg_proc) {
                            const uint32_t args[4] = {dlg.hdlg, kWmCommand, c.id, c.hwnd};
                            invoke_callback(regs, dlg.dlg_proc, args, 4u);
                        } else {
                            dlg.ended = true;
                            dlg.result = c.id;
                        }
                        return;
                    }
                    break;
                }
            }
        }
    }

    // Yield to background worker threads or sleep briefly
    if (!yield_thread(machine, regs, false)) {
        timespec ts{0, 5'000'000};
        nanosleep(&ts, nullptr);
    }
}

uint32_t Win::u32_def_dlg_proc_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0);
    const uint32_t msg  = arg(regs, 1);
    const uint32_t wp   = arg(regs, 2);
    const uint32_t lp   = arg(regs, 3);
    if (msg == 0x0081u /* WM_NCCREATE */) return 1u;
    if (HandleObj* o = get_handle(hwnd, HandleKind::kWindow); o && o->wnd) {
        uint32_t dlgproc = 0;
        memcpy(&dlgproc, o->wnd->extra + 4u, 4u); // DWL_DLGPROC
        if (dlgproc && dlgproc != _def_wndproc_va && dlgproc != _def_dlg_proc_va) {
            bool active = false;
            for (const CallbackFrame& cf : _cb_frames) {
                if (cf.fn_va == dlgproc && cf.arg0 == hwnd && cf.arg1 == msg && cf.arg2 == wp && cf.arg3 == lp) {
                    active = true;
                    break;
                }
            }
            if (!active) {
                const size_t before = _cb_frames.size();
                const uint32_t cb_args[4] = {hwnd, msg, wp, lp};
                invoke_callback(regs, dlgproc, cb_args, 4u, false);
                if (_cb_frames.size() > before) return 0u;
            }
        }
    }
    return def_wndproc_dispatch(regs, hwnd, msg, wp, lp);
}

uint32_t Win::u32_is_dialog_message_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdlg = arg(regs, 0);
    const uint32_t msg_va = arg(regs, 1);
    if (!hdlg || !msg_va || !gptr(msg_va, 28u)) return 0u;
    HandleObj* dho = get_handle(hdlg, HandleKind::kWindow);
    if (!dho || !dho->wnd) return 0u;
    const uint32_t msg = rd32(msg_va + 4u);
    const uint32_t wp  = rd32(msg_va + 8u);
    if (msg != kWmKeyDown) return 0u;

    // Collect visible, enabled WS_TABSTOP controls inside hdlg
    std::vector<uint32_t> tabs;
    uint32_t idok_h = 0, idcancel_h = 0;
    for (uint32_t ch : dho->wnd->children) {
        HandleObj* co = get_handle(ch, HandleKind::kWindow);
        if (!co || !co->wnd || !co->wnd->visible || !co->wnd->enabled) continue;
        if (co->wnd->style & 0x00010000u /* WS_TABSTOP */) tabs.push_back(ch);
        if (co->wnd->ctrl_id == 1u) idok_h = ch;
        if (co->wnd->ctrl_id == 2u) idcancel_h = ch;
    }
    if (tabs.empty() && !idok_h && !idcancel_h) return 0u;

    if (wp == 0x09u /* VK_TAB */ || wp == 0x28u /* VK_DOWN */ || wp == 0x27u /* VK_RIGHT */ ||
        wp == 0x26u /* VK_UP */  || wp == 0x25u /* VK_LEFT */) {
        if ((wp == 0x25u || wp == 0x27u) && _focus_hwnd) {
            if (HandleObj* fo = get_handle(_focus_hwnd, HandleKind::kWindow);
                fo && fo->wnd && (fo->wnd->class_name == "edit" || fo->wnd->class_name == "#129")) {
                return 0u;
            }
        }
        if (tabs.empty()) return 0u;
        const bool backwards = (wp == 0x26u || wp == 0x25u) || (wp == 0x09u && (_key_state[0x10] & 0x80u));
        size_t cur = 0;
        bool found = false;
        for (size_t i = 0; i < tabs.size(); ++i) if (tabs[i] == _focus_hwnd) { cur = i; found = true; break; }
        const size_t next = !found ? 0u : (backwards ? (cur + tabs.size() - 1u) % tabs.size() : (cur + 1u) % tabs.size());
        const uint32_t old_f = _focus_hwnd;
        const uint32_t new_f = tabs[next];
        _focus_hwnd = new_f;
        if (old_f && old_f != new_f) {
            push_msg({old_f, 0x0008u /* WM_KILLFOCUS */, new_f, 0u, tick_ms(), _cursor_x, _cursor_y, 0});
            queue_paint_tree(old_f);
        }
        push_msg({new_f, 0x0007u /* WM_SETFOCUS */, old_f, 0u, tick_ms(), _cursor_x, _cursor_y, 0});
        queue_paint_tree(new_f);
        return 1u;
    }
    if (wp == 0x0Du /* VK_RETURN */) {
        // In Win32 dialogs, Return dispatches WM_COMMAND(IDOK=1) unless a default pushbutton overrides it.
        push_msg({hdlg, kWmCommand, 1u, idok_h, tick_ms(), _cursor_x, _cursor_y, 0});
        return 1u;
    }
    if (wp == 0x20u /* VK_SPACE */) {
        if (_focus_hwnd) {
            for (uint32_t ch : tabs) {
                if (ch == _focus_hwnd) {
                    HandleObj* co = get_handle(ch, HandleKind::kWindow);
                    if (co && co->wnd && (co->wnd->class_name == "button" || co->wnd->class_name == "#128")) {
                        const uint32_t cid = co->wnd->ctrl_id & 0xFFFFu;
                        push_msg({hdlg, kWmCommand, cid ? cid : 1u, ch, tick_ms(), _cursor_x, _cursor_y, 0});
                        return 1u;
                    }
                    break;
                }
            }
        }
        return 0u;
    }
    if (wp == 0x1Bu /* VK_ESCAPE */) {
        push_msg({hdlg, kWmCommand, 2u, idcancel_h, tick_ms(), _cursor_x, _cursor_y, 0});
        return 1u;
    }
    return 0u;
}

uint32_t Win::u32_end_dialog(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdlg = arg(regs, 0), res = arg(regs, 1);
    for (size_t i = _dlg_stack.size(); i-- > 0;) {
        if (_dlg_stack[i].hdlg == hdlg || hdlg == 0) {
            _dlg_stack[i].ended = true;
            _dlg_stack[i].result = res;
            return 1u;
        }
    }
    return 1u;
}

uint32_t Win::u32_get_dlg_item(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdlg = arg(regs, 0), id = arg(regs, 1);
    for (const DialogState& d : _dlg_stack) {
        if (d.hdlg == hdlg) {
            for (const DlgCtrl& c : d.ctrls) if (c.id == id) return c.hwnd;
        }
    }
    if (HandleObj* po = get_handle(hdlg, HandleKind::kWindow); po && po->wnd) {
        for (uint32_t ch : po->wnd->children) {
            if (HandleObj* co = get_handle(ch, HandleKind::kWindow); co && co->wnd && co->wnd->ctrl_id == id) {
                return ch;
            }
        }
    }
    return 0u;
}

uint32_t Win::u32_get_dlg_ctrl_id(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 0), HandleKind::kWindow);
    if (!h || !h->wnd) return 0u;
    return h->wnd->ctrl_id ? h->wnd->ctrl_id : h->wnd->user_data;
}

uint32_t Win::u32_get_dlg_item_text_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdlg = arg(regs, 0), id = arg(regs, 1), dst = arg(regs, 2), cap = arg(regs, 3);
    for (const DialogState& d : _dlg_stack) {
        if (d.hdlg == hdlg) {
            for (const DlgCtrl& c : d.ctrls) {
                if (c.id == id) return write_cstr(dst, cap, c.text);
            }
        }
    }
    if (HandleObj* po = get_handle(hdlg, HandleKind::kWindow); po && po->wnd) {
        for (uint32_t ch : po->wnd->children) {
            if (HandleObj* co = get_handle(ch, HandleKind::kWindow); co && co->wnd && co->wnd->ctrl_id == id) {
                return write_cstr(dst, cap, co->wnd->title);
            }
        }
    }
    if (dst && cap) wr8(dst, 0u);
    return 0u;
}

uint32_t Win::u32_set_dlg_item_text_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdlg = arg(regs, 0), id = arg(regs, 1);
    const std::string txt = read_cstr(arg(regs, 2));
    for (DialogState& d : _dlg_stack) {
        if (d.hdlg == hdlg) {
            for (DlgCtrl& c : d.ctrls) {
                if (c.id == id) {
                    c.text = txt;
                    if (HandleObj* ho = get_handle(c.hwnd, HandleKind::kWindow); ho && ho->wnd) ho->wnd->title = txt;
                    d.dirty = true;
                    maybe_render_active_dialog(false);
                    return 1u;
                }
            }
        }
    }
    if (HandleObj* po = get_handle(hdlg, HandleKind::kWindow); po && po->wnd) {
        for (uint32_t ch : po->wnd->children) {
            if (HandleObj* co = get_handle(ch, HandleKind::kWindow); co && co->wnd && co->wnd->ctrl_id == id) {
                co->wnd->title = txt;
                queue_paint_tree(ch);
                if (co->wnd->wndproc && co->wnd->wndproc != _def_wndproc_va) {
                    const uint32_t cb_args[4] = {ch, kWmSetText, 0u, arg(regs, 2)};
                    invoke_callback(regs, co->wnd->wndproc, cb_args, 4u, false);
                }
                return 1u;
            }
        }
    }
    return 0u;
}

uint32_t Win::handle_ctrl_msg(DialogState& d, DlgCtrl& c, uint32_t msg, uint32_t wp, uint32_t lp) {
    if (msg == kWmSetText) {
        c.text = read_cstr(lp);
        if (HandleObj* ho = get_handle(c.hwnd, HandleKind::kWindow); ho && ho->wnd) ho->wnd->title = c.text;
        d.dirty = true;
        maybe_render_active_dialog(false);
        return 1u;
    }
    if (msg == kWmGetText) return write_cstr(lp, wp, c.text);
    if (msg == kWmGetTextLength) return static_cast<uint32_t>(c.text.size());
    if (msg == kEmSetLimitText) { c.max_chars = wp ? wp : 256u; return 1u; }
    if (msg == kBmGetCheck) return c.checked ? 1u : 0u;
    if (msg == kBmSetCheck) { c.checked = wp != 0u; d.dirty = true; maybe_render_active_dialog(false); return 0u; }
    if (msg == kPbmSetRange) {
        const uint32_t prev = (static_cast<uint32_t>(c.prog_min) & 0xFFFFu) | ((static_cast<uint32_t>(c.prog_max) & 0xFFFFu) << 16);
        c.prog_min = static_cast<int32_t>(lp & 0xFFFFu);
        c.prog_max = static_cast<int32_t>((lp >> 16) & 0xFFFFu);
        if (c.prog_max <= c.prog_min) c.prog_max = c.prog_min + 100;
        d.dirty = true;
        maybe_render_active_dialog(false);
        return prev;
    }
    if (msg == kPbmSetRange32) {
        c.prog_min = static_cast<int32_t>(wp);
        c.prog_max = static_cast<int32_t>(lp);
        if (c.prog_max <= c.prog_min) {
            const int64_t next = static_cast<int64_t>(c.prog_min) + 100;
            c.prog_max = next > 2147483647ll ? 2147483647 : static_cast<int32_t>(next);
        }
        d.dirty = true;
        maybe_render_active_dialog(false);
        return 0u;
    }
    if (msg == kPbmSetPos) {
        const uint32_t prev = static_cast<uint32_t>(c.prog_pos);
        c.prog_pos = static_cast<int32_t>(wp);
        d.dirty = true;
        maybe_render_active_dialog(false);
        return prev;
    }
    if (msg == kPbmDeltaPos) {
        const uint32_t prev = static_cast<uint32_t>(c.prog_pos);
        int64_t next = static_cast<int64_t>(c.prog_pos) + static_cast<int32_t>(wp);
        if (next < -2147483648ll) next = -2147483648ll;
        if (next > 2147483647ll) next = 2147483647ll;
        c.prog_pos = static_cast<int32_t>(next);
        d.dirty = true;
        maybe_render_active_dialog(false);
        return prev;
    }
    if (msg == kPbmSetStep) {
        const uint32_t prev = static_cast<uint32_t>(c.prog_step);
        c.prog_step = static_cast<int32_t>(wp);
        return prev;
    }
    if (msg == kPbmStepIt) {
        const uint32_t prev = static_cast<uint32_t>(c.prog_pos);
        const int64_t next = static_cast<int64_t>(c.prog_pos) + c.prog_step;
        c.prog_pos = (next > c.prog_max || next < -2147483648ll) ? c.prog_min : static_cast<int32_t>(next);
        d.dirty = true;
        maybe_render_active_dialog(false);
        return prev;
    }
    if (msg == kPbmGetRange) {
        if (lp && gptr(lp, 8u)) {
            wr32(lp + 0u, static_cast<uint32_t>(c.prog_min));
            wr32(lp + 4u, static_cast<uint32_t>(c.prog_max));
        }
        return static_cast<uint32_t>(wp ? c.prog_min : c.prog_max);
    }
    if (msg == kPbmGetPos) return static_cast<uint32_t>(c.prog_pos);
    return 0u;
}

uint32_t Win::u32_send_dlg_item_msg_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdlg = arg(regs, 0), id = arg(regs, 1), msg = arg(regs, 2), wp = arg(regs, 3), lp = arg(regs, 4);
    for (DialogState& d : _dlg_stack) {
        if (d.hdlg != hdlg) continue;
        for (DlgCtrl& c : d.ctrls) {
            if (c.id != id) continue;
            return handle_ctrl_msg(d, c, msg, wp, lp);
        }
    }
    if (HandleObj* po = get_handle(hdlg, HandleKind::kWindow); po && po->wnd) {
        for (uint32_t ch : po->wnd->children) {
            if (HandleObj* co = get_handle(ch, HandleKind::kWindow); co && co->wnd && co->wnd->ctrl_id == id) {
                if (co->wnd->wndproc && co->wnd->wndproc != _def_wndproc_va) {
                    const uint32_t cb_args[4] = {ch, msg, wp, lp};
                    invoke_callback(regs, co->wnd->wndproc, cb_args, 4u, false);
                    return 0u;
                }
                return def_wndproc_dispatch(regs, ch, msg, wp, lp);
            }
        }
    }
    return 0u;
}

} // namespace vrtl
