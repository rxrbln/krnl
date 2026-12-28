// vrtl: Extended Win9x / StarCraft compatibility APIs (crtdll, PE .rsrc, kernel32, advapi32, user32, gdi32, winmm, shell32)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

int ci_cmp_char(char a, char b) {
    if (a >= 'A' && a <= 'Z') a = static_cast<char>(a - 'A' + 'a');
    if (b >= 'A' && b <= 'Z') b = static_cast<char>(b - 'A' + 'a');
    return static_cast<unsigned char>(a) - static_cast<unsigned char>(b);
}

std::string format_guest_printf(const Win& w, const std::string& fmt, uint32_t va_list_ptr) {
    constexpr size_t kMaxOut = 4096u;
    constexpr int kMaxWidth = 256;
    std::string out;
    uint32_t ap = va_list_ptr;
    for (size_t i = 0; i < fmt.size() && out.size() < kMaxOut;) {
        if (fmt[i] != '%' || i + 1 >= fmt.size()) {
            out.push_back(fmt[i++]);
            continue;
        }
        ++i;
        if (fmt[i] == '%') { out.push_back('%'); ++i; continue; }
        bool left = false, zero = false;
        while (i < fmt.size() && (fmt[i] == '-' || fmt[i] == '0' || fmt[i] == '+' || fmt[i] == ' ')) {
            if (fmt[i] == '-') left = true;
            if (fmt[i] == '0') zero = true;
            ++i;
        }
        int width = 0;
        if (i < fmt.size() && fmt[i] == '*') {
            const int32_t rv = static_cast<int32_t>(w.rd32(ap));
            ap += 4u;
            ++i;
            if (rv < 0) {
                left = true;
                width = (rv < -kMaxWidth) ? kMaxWidth : static_cast<int>(-rv);
            } else {
                width = (rv > kMaxWidth) ? kMaxWidth : static_cast<int>(rv);
            }
        } else {
            while (i < fmt.size() && fmt[i] >= '0' && fmt[i] <= '9') {
                if (width < kMaxWidth) width = width * 10 + (fmt[i] - '0');
                ++i;
            }
            if (width > kMaxWidth) width = kMaxWidth;
        }
        int prec = -1;
        if (i < fmt.size() && fmt[i] == '.') {
            ++i;
            prec = 0;
            if (i < fmt.size() && fmt[i] == '*') {
                const int32_t pv = static_cast<int32_t>(w.rd32(ap));
                ap += 4u;
                ++i;
                if (pv < 0) prec = -1;
                else prec = (pv > static_cast<int32_t>(kMaxOut)) ? static_cast<int>(kMaxOut) : static_cast<int>(pv);
            } else {
                while (i < fmt.size() && fmt[i] >= '0' && fmt[i] <= '9') {
                    if (prec < static_cast<int>(kMaxOut)) prec = prec * 10 + (fmt[i] - '0');
                    ++i;
                }
                if (prec > static_cast<int>(kMaxOut)) prec = static_cast<int>(kMaxOut);
            }
        }
        bool is_i64 = false;
        while (i < fmt.size() && (fmt[i] == 'l' || fmt[i] == 'h' || fmt[i] == 'I')) {
            if (fmt[i] == 'I' && i + 2 < fmt.size() && fmt[i + 1] == '6' && fmt[i + 2] == '4') {
                is_i64 = true;
                i += 3;
            } else if (fmt[i] == 'I' && i + 2 < fmt.size() && fmt[i + 1] == '3' && fmt[i + 2] == '2') {
                i += 3;
            } else {
                ++i;
            }
        }
        if (i >= fmt.size()) break;
        const char spec = fmt[i++];
        char tmp[128]{};
        std::string piece;
        bool is_int_spec = false;
        if (spec == 's' || spec == 'S') {
            const uint32_t sp = w.rd32(ap); ap += 4u;
            const size_t max_len = (prec >= 0) ? static_cast<size_t>(prec) : kMaxOut;
            piece = sp ? w.read_cstr(sp, max_len) : "(null)";
            if (prec >= 0 && piece.size() > static_cast<size_t>(prec)) piece.resize(static_cast<size_t>(prec));
        } else if (spec == 'c') {
            piece.push_back(static_cast<char>(w.rd32(ap) & 0xFFu)); ap += 4u;
        } else if (spec == 'd' || spec == 'i') {
            is_int_spec = true;
            if (is_i64) {
                const int64_t sv = static_cast<int64_t>(static_cast<uint64_t>(w.rd32(ap)) | (static_cast<uint64_t>(w.rd32(ap + 4u)) << 32));
                ap += 8u;
                if (!(prec == 0 && sv == 0)) snprintf(tmp, sizeof(tmp), "%lld", static_cast<long long>(sv));
            } else {
                const int32_t sv = static_cast<int32_t>(w.rd32(ap)); ap += 4u;
                if (!(prec == 0 && sv == 0)) snprintf(tmp, sizeof(tmp), "%d", sv);
            }
            piece = tmp;
        } else if (spec == 'u') {
            is_int_spec = true;
            if (is_i64) {
                const uint64_t uv = static_cast<uint64_t>(w.rd32(ap)) | (static_cast<uint64_t>(w.rd32(ap + 4u)) << 32);
                ap += 8u;
                if (!(prec == 0 && uv == 0)) snprintf(tmp, sizeof(tmp), "%llu", static_cast<unsigned long long>(uv));
            } else {
                const uint32_t uv = w.rd32(ap); ap += 4u;
                if (!(prec == 0 && uv == 0)) snprintf(tmp, sizeof(tmp), "%u", uv);
            }
            piece = tmp;
        } else if (spec == 'x' || spec == 'p' || spec == 'X') {
            is_int_spec = true;
            const char* fmt_s = (spec == 'X') ? (is_i64 ? "%llX" : "%X") : (is_i64 ? "%llx" : "%x");
            if (is_i64) {
                const uint64_t uv = static_cast<uint64_t>(w.rd32(ap)) | (static_cast<uint64_t>(w.rd32(ap + 4u)) << 32);
                ap += 8u;
                if (!(prec == 0 && uv == 0)) snprintf(tmp, sizeof(tmp), fmt_s, static_cast<unsigned long long>(uv));
            } else {
                const uint32_t uv = w.rd32(ap); ap += 4u;
                if (!(prec == 0 && uv == 0)) snprintf(tmp, sizeof(tmp), fmt_s, uv);
            }
            piece = tmp;
        } else if (spec == 'f' || spec == 'g' || spec == 'e' || spec == 'G' || spec == 'E') {
            uint64_t raw = static_cast<uint64_t>(w.rd32(ap)) | (static_cast<uint64_t>(w.rd32(ap + 4u)) << 32);
            ap += 8u;
            double dv = 0;
            memcpy(&dv, &raw, 8u);
            char fspec[16]{};
            if (prec >= 0) snprintf(fspec, sizeof(fspec), "%%.%d%c", prec > 64 ? 64 : prec, spec);
            else snprintf(fspec, sizeof(fspec), "%%%c", spec);
            snprintf(tmp, sizeof(tmp), fspec, dv);
            piece = tmp;
        } else {
            piece.push_back(spec);
        }
        if (is_int_spec && prec > 0) {
            const bool neg = !piece.empty() && piece[0] == '-';
            const size_t digits = piece.size() - (neg ? 1u : 0u);
            const size_t want_prec = static_cast<size_t>(prec > kMaxWidth ? kMaxWidth : prec);
            if (want_prec > digits) {
                piece.insert(neg ? 1u : 0u, want_prec - digits, '0');
            }
        }
        auto append_capped = [&](const std::string& s) {
            const size_t avail = kMaxOut - out.size();
            if (!avail) return;
            out.append(s, 0, s.size() < avail ? s.size() : avail);
        };
        auto pad_capped = [&](size_t n, char ch) {
            const size_t avail = kMaxOut - out.size();
            if (!avail) return;
            out.append(n < avail ? n : avail, ch);
        };
        if (width > static_cast<int>(piece.size())) {
            const size_t pad = static_cast<size_t>(width) - piece.size();
            const bool zero_pad = zero && !left && !(is_int_spec && prec >= 0);
            const char pc = zero_pad ? '0' : ' ';
            if (left) {
                append_capped(piece);
                pad_capped(pad, ' ');
            } else if (zero_pad && !piece.empty() && (piece[0] == '-' || piece[0] == '+')) {
                pad_capped(1u, piece[0]);
                pad_capped(pad, '0');
                append_capped(piece.substr(1u));
            } else {
                pad_capped(pad, pc);
                append_capped(piece);
            }
        } else {
            append_capped(piece);
        }
    }
    return out;
}

} // namespace

std::string Win::format_printf(const std::string& fmt, uint32_t va_list_ptr) const {
    return format_guest_printf(*this, fmt, va_list_ptr);
}

uint32_t Win::register_native_stub(const char* dll, const char* name, const uint8_t* code, size_t len, uint16_t ordinal) {
    const uint32_t va = (_next_thunk_va + 15u) & ~15u;
    if (va + len > kThunkLimitVa) return 0u;
    memcpy(_base + va, code, len);
    _next_thunk_va = static_cast<uint32_t>((va + len + 15u) & ~15u);
    const std::string dl = to_lower(dll);
    if (name && *name) _api_by_name[dl + "!" + name] = va;
    if (ordinal != 0) _api_by_ord[dl + "#" + std::to_string(ordinal)] = va;
    return va;
}

uint32_t Win::find_pe_resource(uint32_t hmod, uint32_t type_id, const std::string& type_name,
                               uint32_t name_id, const std::string& res_name, uint32_t& out_size) const {
    out_size = 0;
    const Module* m = nullptr;
    const uint32_t target = hmod ? hmod : _main_hmodule;
    for (const Module& mod : _modules) {
        if (mod.base == target) { m = &mod; break; }
    }
    if (!m || !m->rsrc_rva || !m->rsrc_size) return 0u;
    if (m->rsrc_rva >= m->image_size || m->rsrc_size > m->image_size - m->rsrc_rva) return 0u;
    if (static_cast<uint64_t>(m->base) + m->rsrc_rva + m->rsrc_size > _arena_size) return 0u;
    const uint32_t rsrc_base = m->base + m->rsrc_rva;

    auto find_entry = [&](uint32_t dir_off, bool want_str, const std::string& want_name, uint32_t want_id,
                          bool first_any) -> uint32_t {
        if (dir_off > m->rsrc_size || m->rsrc_size - dir_off < 16u) return 0u;
        const uint32_t dir_va = rsrc_base + dir_off;
        const uint16_t n_named = rd16(dir_va + 12u);
        const uint16_t n_id    = rd16(dir_va + 14u);
        const uint32_t total = static_cast<uint32_t>(n_named) + n_id;
        for (uint32_t i = 0; i < total; ++i) {
            if (static_cast<uint64_t>(dir_off) + 16ull + uint64_t{i + 1u} * 8ull > m->rsrc_size) break;
            const uint32_t ent_va = dir_va + 16u + i * 8u;
            const uint32_t id_or_off = rd32(ent_va + 0u);
            const uint32_t data_off  = rd32(ent_va + 4u);
            if (first_any) return data_off;
            const bool is_str = (id_or_off & 0x80000000u) != 0u;
            if (want_str) {
                if (!is_str) continue;
                const uint32_t noff = id_or_off & 0x7FFFFFFFu;
                if (noff > m->rsrc_size || m->rsrc_size - noff < 2u) continue;
                const uint16_t slen = rd16(rsrc_base + noff);
                std::string s;
                for (uint16_t k = 0; k < slen && static_cast<uint64_t>(noff) + 2ull + uint64_t{k + 1u} * 2ull <= m->rsrc_size; ++k) {
                    s.push_back(static_cast<char>(rd16(rsrc_base + noff + 2u + k * 2u) & 0xFFu));
                }
                if (to_lower(s) == to_lower(want_name)) return data_off;
            } else {
                if (is_str) continue;
                if (id_or_off == want_id) return data_off;
            }
        }
        return 0u;
    };

    const uint32_t l1 = find_entry(0u, !type_name.empty(), type_name, type_id, false);
    if (!(l1 & 0x80000000u)) return 0u;
    const uint32_t l2 = find_entry(l1 & 0x7FFFFFFFu, !res_name.empty(), res_name, name_id, false);
    if (!(l2 & 0x80000000u)) return 0u;
    const uint32_t l3 = find_entry(l2 & 0x7FFFFFFFu, false, {}, 0u, true);
    if (!l3 || (l3 & 0x80000000u)) return 0u;
    if (l3 > m->rsrc_size || m->rsrc_size - l3 < 16u) return 0u;
    const uint32_t data_rva = rd32(rsrc_base + l3 + 0u);
    const uint32_t data_sz  = rd32(rsrc_base + l3 + 4u);
    if (!data_rva || data_rva >= m->image_size || data_sz > m->image_size - data_rva) return 0u;
    if (static_cast<uint64_t>(m->base) + data_rva + data_sz > _arena_size) return 0u;
    out_size = data_sz;
    return m->base + data_rva;
}

void Win::register_compat() {
    // --- Native x86 x87 FPU stubs for crtdll/msvcrt ---
    // _ftol: pops ST(0), truncates toward zero, returns 64-bit int in EDX:EAX
    static constexpr uint8_t kFtolCode[] = {
        0x83, 0xEC, 0x0C,             // sub esp, 12
        0xD9, 0x7C, 0x24, 0x08,       // fnstcw [esp+8]
        0x66, 0x8B, 0x44, 0x24, 0x08, // mov ax, [esp+8]
        0x66, 0x0D, 0x00, 0x0C,       // or ax, 0x0C00 (round toward zero)
        0x66, 0x89, 0x44, 0x24, 0x0A, // mov [esp+10], ax
        0xD9, 0x6C, 0x24, 0x0A,       // fldcw [esp+10]
        0xDF, 0x3C, 0x24,             // fistp qword ptr [esp]
        0xD9, 0x6C, 0x24, 0x08,       // fldcw [esp+8]
        0x58,                         // pop eax
        0x5A,                         // pop edx
        0x83, 0xC4, 0x04,             // add esp, 4
        0xC3                          // ret
    };
    // _CIpow: ST(1)^ST(0) -> ST(0) via fyl2x, frndint, f2xm1, fscale
    static constexpr uint8_t kCiPowCode[] = {
        0xD9, 0xC9,                   // fxch st(1)  (st(0)=base, st(1)=exp)
        0xD9, 0xF1,                   // fyl2x       (st(0)=exp*log2(base))
        0xD9, 0xC0,                   // fld st(0)
        0xD9, 0xFC,                   // frndint     (st(0)=int, st(1)=val)
        0xDC, 0xE9,                   // fsub st(1), st(0) (st(1)=frac)
        0xD9, 0xC9,                   // fxch st(1)  (st(0)=frac, st(1)=int)
        0xD9, 0xF0,                   // f2xm1       (st(0)=2^frac - 1)
        0xD9, 0xE8,                   // fld1
        0xDE, 0xC1,                   // faddp       (st(0)=2^frac, st(1)=int)
        0xD9, 0xFD,                   // fscale      (st(0)=2^(int+frac))
        0xDD, 0xD9,                   // fstp st(1)
        0xC3                          // ret
    };

    for (const char* crt : {"crtdll.dll", "msvcrt.dll"}) {
        register_native_stub(crt, "_ftol",  kFtolCode,  sizeof(kFtolCode));
        register_native_stub(crt, "_CIpow", kCiPowCode, sizeof(kCiPowCode));
        register_api(crt, "_strupr",   0, 1, &Win::crt_strupr,   true);
        register_api(crt, "_stricmp",  0, 2, &Win::crt_stricmp,  true);
        register_api(crt, "_strnicmp", 0, 3, &Win::crt_strnicmp, true);
        register_api(crt, "strncmp",   0, 3, &Win::crt_strncmp,  true);
        register_api(crt, "strpbrk",   0, 2, &Win::crt_strpbrk,  true);
        register_api(crt, "strstr",    0, 2, &Win::crt_strstr,   true);
        register_api(crt, "strtol",    0, 3, &Win::crt_strtol,   true);
        register_api(crt, "strtoul",   0, 3, &Win::crt_strtoul,  true);
        register_api(crt, "toupper",   0, 1, &Win::crt_toupper,  true);
        register_api(crt, "wcslen",    0, 1, &Win::crt_wcslen,   true);
        register_api(crt, "wcstombs",  0, 3, &Win::crt_wcstombs, true);
        register_api(crt, "_fullpath", 0, 3, &Win::crt_fullpath, true);
        register_api(crt, "vsprintf",  0, 3, &Win::crt_vsprintf, true);
        register_api(crt, "_purecall", 0, 0, &Win::k32_ret_zero, true);
        register_api(crt, "qsort",     0, 4, &Win::k32_ret_zero, true);
    }

    // --- Missing kernel32.dll APIs ---
    auto k = [&](const char* name, uint8_t n, ApiFn fn) { register_api("kernel32.dll", name, 0, n, fn); };
    k("SetHandleCount",            1, &Win::k32_set_handle_count);
    k("DisableThreadLibraryCalls", 1, &Win::k32_ret_one);
    k("lstrcpynA",                 3, &Win::k32_lstrcpyn_a);
    k("SetEndOfFile",              1, &Win::k32_set_end_of_file);
    k("SetFileAttributesA",        2, &Win::k32_ret_one);
    k("GetTempPathA",              2, &Win::k32_get_temp_path_a);
    k("GetTempFileNameA",          4, &Win::k32_get_temp_filename_a);
    k("GetLogicalDriveStringsA",   2, &Win::k32_get_logical_drives_str_a);
    k("MulDiv",                    3, &Win::k32_mul_div);
    k("SetStdHandle",              2, &Win::k32_ret_one);
    k("GetEnvironmentStringsW",    0, &Win::k32_get_env_strings_w);
    k("FreeEnvironmentStringsW",   1, &Win::k32_ret_one);
    k("FindResourceA",             3, &Win::k32_find_resource_a);
    k("LoadResource",              2, &Win::k32_load_resource);
    k("LockResource",              1, &Win::k32_lock_resource);
    k("SizeofResource",            2, &Win::k32_sizeof_resource);
    k("FreeResource",              1, &Win::k32_ret_zero);
    k("CompareStringA",            6, &Win::k32_compare_string_a);
    k("CompareStringW",            6, &Win::k32_compare_string_w);
    k("LCMapStringA",              6, &Win::k32_lcmap_string_a);
    k("LCMapStringW",              6, &Win::k32_lcmap_string_w);
    k("GetStringTypeA",            5, &Win::k32_get_string_type_a);
    k("GetStringTypeW",            4, &Win::k32_get_string_type_w);
    k("GetLocaleInfoA",            4, &Win::k32_get_locale_info_a);
    k("GetLocaleInfoW",            4, &Win::k32_get_locale_info_w);
    k("GetDateFormatA",            6, &Win::k32_ret_zero);
    k("GetTimeFormatA",            6, &Win::k32_ret_zero);
    k("GetTimeZoneInformation",    1, &Win::k32_get_tz_info);
    k("FileTimeToLocalFileTime",   2, &Win::k32_ft_to_local_ft);
    k("FileTimeToSystemTime",      2, &Win::k32_ft_to_systime);
    k("SystemTimeToFileTime",      2, &Win::k32_systime_to_ft);
    k("CompareFileTime",           2, &Win::k32_compare_ft);
    k("FormatMessageA",            7, &Win::k32_format_message_a);
    k("SetEnvironmentVariableA",   2, &Win::k32_ret_one);
    k("GetProfileIntA",            3, &Win::k32_get_profile_int_a);
    k("VirtualLock",               2, &Win::k32_ret_one);
    k("VirtualUnlock",             2, &Win::k32_ret_one);
    k("UnhandledExceptionFilter",  1, &Win::k32_ret_zero);
    k("SetConsoleCtrlHandler",     2, &Win::k32_ret_one);
    k("CreateThread",              6, &Win::k32_create_thread);
    k("ExitThread",                1, &Win::k32_exit_thread);
    k("ResumeThread",              1, &Win::k32_resume_thread);
    k("OpenEventA",                3, &Win::k32_open_event_a);
    k("WaitForMultipleObjects",    4, &Win::k32_wait_multiple);
    k("GetFullPathNameA",          4, &Win::k32_get_full_path_name_a);
    k("GetShortPathNameA",         3, &Win::k32_get_short_path_name_a);
    k("GetWindowsDirectoryA",      2, &Win::k32_get_windows_dir_a);
    k("GetSystemDirectoryA",       2, &Win::k32_get_system_dir_a);
    k("MoveFileExA",               3, &Win::k32_move_file_ex_a);
    k("RemoveDirectoryA",          1, &Win::k32_remove_dir_a);
    k("SetVolumeLabelA",           2, &Win::k32_ret_one);
    k("WritePrivateProfileStringA",4, &Win::k32_ret_one);
    k("lstrcmpA",                  2, &Win::k32_lstrcmp_a);
    k("CreateProcessA",           10, &Win::k32_create_process_a);
    k("GetExitCodeProcess",        2, &Win::k32_get_exit_code_process);
    k("LoadModule",                2, &Win::k32_ret_zero);
    k("RaiseException",            4, &Win::k32_ret_zero);
    k("RtlUnwind",                 4, &Win::k32_ret_zero);

    // --- Missing advapi32.dll APIs ---
    auto a = [&](const char* name, uint8_t n, ApiFn fn) { register_api("advapi32.dll", name, 0, n, fn); };
    a("GetUserNameA",          2, &Win::adv_get_user_name_a);
    a("RegOpenKeyA",           3, &Win::adv_reg_open_legacy_a);
    a("RegDeleteValueA",       2, &Win::adv_reg_delete_value_a);
    a("RegDeleteKeyA",         2, &Win::adv_reg_delete_key_a);
    a("RegEnumKeyA",           4, &Win::adv_reg_enum_key_a);
    a("RegEnumValueA",         8, &Win::adv_reg_enum_value_a);
    a("RegQueryInfoKeyA",     12, &Win::adv_reg_query_info_key_a);
    a("RegFlushKey",           1, &Win::k32_ret_zero);
    a("OpenProcessToken",      3, &Win::adv_open_process_token);
    a("LookupPrivilegeValueA", 3, &Win::k32_ret_one);
    a("AdjustTokenPrivileges", 6, &Win::k32_ret_one);

    // --- Missing user32.dll APIs (exact stdcall arg counts!) ---
    auto u = [&](const char* name, uint8_t n, ApiFn fn) { register_api("user32.dll", name, 0, n, fn); };
    u("LoadStringA",              4, &Win::u32_load_string_a);
    u("CallWindowProcA",          5, &Win::u32_call_wndproc_a);
    u("SetPropA",                 3, &Win::u32_set_prop_a);
    u("GetPropA",                 2, &Win::u32_get_prop_a);
    u("RemovePropA",              2, &Win::u32_remove_prop_a);
    u("FindWindowA",              2, &Win::u32_find_window_a);
    u("FindWindowExA",            4, &Win::k32_ret_zero);
    u("GetWindowTextA",           3, &Win::u32_get_window_text_a);
    u("GetWindowTextLengthA",     1, &Win::k32_ret_zero);
    u("SetWindowTextA",           2, &Win::u32_set_window_text_a);
    u("IsWindow",                 1, &Win::u32_is_window);
    u("IsWindowVisible",          1, &Win::u32_is_window_visible);
    u("IsWindowEnabled",          1, &Win::u32_is_window);
    u("IsIconic",                 1, &Win::k32_ret_zero);
    u("IsChild",                  2, &Win::k32_ret_zero);
    u("EnableWindow",             2, &Win::k32_ret_one);
    u("GetClassInfoA",            3, &Win::u32_get_class_info_a);
    u("GetClassLongA",            2, &Win::k32_ret_zero);
    u("SetClassLongA",            3, &Win::k32_ret_zero);
    u("GetClassNameA",            3, &Win::u32_get_class_name_a);
    u("UnregisterClassA",         2, &Win::k32_ret_one);
    u("GetWindowThreadProcessId", 2, &Win::u32_get_window_thread_pid);
    u("GetDesktopWindow",         0, &Win::u32_get_active_window);
    u("GetParent",                1, &Win::k32_ret_zero);
    u("GetTopWindow",             1, &Win::u32_get_active_window);
    u("GetWindow",                2, &Win::k32_ret_zero);
    u("GetFocus",                 0, &Win::u32_get_focus);
    u("GetLastActivePopup",       1, &Win::u32_get_active_window);
    u("SetActiveWindow",          1, &Win::u32_get_active_window);
    u("SetWindowPos",             7, &Win::k32_ret_one);
    u("AdjustWindowRectEx",       4, &Win::k32_ret_one);
    u("ClientToScreen",           2, &Win::u32_client_screen);
    u("ScreenToClient",           2, &Win::u32_client_screen);
    u("ClipCursor",               1, &Win::k32_ret_one);
    u("CreateCursor",             7, &Win::k32_ret_one);
    u("DestroyCursor",            1, &Win::k32_ret_one);
    u("SetRect",                  5, &Win::u32_set_rect);
    u("OffsetRect",               3, &Win::u32_offset_rect);
    u("PtInRect",                 3, &Win::u32_pt_in_rect);
    u("IntersectRect",            3, &Win::u32_intersect_rect);
    u("InvalidateRect",           3, &Win::u32_update_window);
    u("GetUpdateRgn",             3, &Win::k32_ret_zero);
    u("GetSysColor",              1, &Win::u32_get_sys_color);
    u("SetTimer",                 4, &Win::u32_set_timer);
    u("KillTimer",                2, &Win::u32_kill_timer);
    u("SystemParametersInfoA",    4, &Win::k32_ret_one);
    u("WaitForInputIdle",         2, &Win::k32_ret_zero);
    u("EnumWindows",              2, &Win::k32_ret_one);
    u("LoadAcceleratorsA",        2, &Win::k32_ret_zero);
    u("DestroyAcceleratorTable",  1, &Win::k32_ret_one);
    u("TranslateAcceleratorA",    3, &Win::k32_ret_zero);
    u("wvsprintfA",               3, &Win::u32_wvsprintf_a);
    u("WaitMessage",              0, &Win::u32_wait_message);
    u("LoadImageA",               6, &Win::k32_ret_one);
    u("MessageBeep",              1, &Win::k32_ret_one);
    u("ExitWindowsEx",            2, &Win::k32_ret_one);
    u("DrawEdge",                 4, &Win::k32_ret_one);
    u("DrawFocusRect",            2, &Win::k32_ret_one);
    u("DrawTextA",                5, &Win::k32_ret_one);

    // --- Missing gdi32.dll APIs ---
    auto g = [&](const char* name, uint8_t n, ApiFn fn) { register_api("gdi32.dll", name, 0, n, fn); };
    g("CreatePalette",            1, &Win::gdi_create_palette);
    g("SelectPalette",            3, &Win::k32_ret_one);
    g("RealizePalette",           1, &Win::k32_ret_zero);
    g("GetPaletteEntries",        4, &Win::k32_ret_zero);
    g("SetPaletteEntries",        4, &Win::gdi_set_palette_entries);
    g("SetDIBColorTable",         4, &Win::gdi_set_dib_color_table);
    g("GetSystemPaletteEntries",  4, &Win::k32_ret_zero);
    g("GetSystemPaletteUse",      1, &Win::k32_ret_one);
    g("CreateCompatibleBitmap",   3, &Win::gdi_create_compat_bitmap);
    g("CreateDIBitmap",           6, &Win::gdi_create_di_bitmap);
    g("GetDIBits",                7, &Win::k32_ret_zero);
    g("StretchBlt",              11, &Win::gdi_stretch_blt);
    g("StretchDIBits",           13, &Win::gdi_stretch_dibits);
    g("PatBlt",                   6, &Win::k32_ret_one);
    g("SetStretchBltMode",        2, &Win::k32_ret_one);
    g("CreateFontA",             14, &Win::gdi_create_font);
    g("CreateFontIndirectA",      1, &Win::gdi_create_font);
    g("TextOutA",                 5, &Win::k32_ret_one);
    g("ExtTextOutA",              8, &Win::k32_ret_one);
    g("GetTextExtentPoint32A",    4, &Win::gdi_get_text_extent_a);
    g("GetTextExtentExPointA",    7, &Win::k32_ret_one);
    g("GetTextMetricsA",          2, &Win::gdi_get_text_metrics_a);
    g("GetCharABCWidthsA",        4, &Win::k32_ret_one);
    g("SetBkColor",               2, &Win::k32_ret_zero);
    g("SetBkMode",                2, &Win::k32_ret_one);
    g("SetTextColor",             2, &Win::k32_ret_zero);
    g("SetTextAlign",             2, &Win::k32_ret_zero);
    g("GetPixel",                 3, &Win::k32_ret_zero);
    g("SetPixel",                 4, &Win::k32_ret_zero);
    g("MoveToEx",                 4, &Win::k32_ret_one);
    g("Rectangle",                5, &Win::k32_ret_one);
    g("CreateRectRgn",            4, &Win::gdi_create_rect_rgn);
    g("CombineRgn",               4, &Win::k32_ret_one);
    g("RectInRegion",             2, &Win::k32_ret_zero);
    g("GetRegionData",            3, &Win::k32_ret_zero);
    g("GetObjectA",               3, &Win::gdi_get_object_a);
    g("GetCurrentObject",         2, &Win::k32_ret_one);
    g("GdiFlush",                 0, &Win::k32_ret_one);

    // --- Missing winmm.dll / shell32.dll / comdlg32.dll APIs ---
    auto mm = [&](const char* name, uint8_t n, ApiFn fn) { register_api("winmm.dll", name, 0, n, fn); };
    mm("timeSetEvent",           5, &Win::k32_ret_one);
    mm("timeKillEvent",          1, &Win::k32_ret_zero);
    mm("waveOutOpen",            6, &Win::k32_ret_one); // MMSYSERR_ERROR -> forces DirectSound path!
    mm("waveOutClose",           1, &Win::k32_ret_zero);
    mm("waveOutPrepareHeader",   3, &Win::k32_ret_zero);
    mm("waveOutUnprepareHeader", 3, &Win::k32_ret_zero);
    mm("waveOutWrite",           3, &Win::k32_ret_zero);
    mm("waveOutReset",           1, &Win::k32_ret_zero);
    mm("waveOutSetVolume",       2, &Win::k32_ret_zero);
    mm("waveOutGetID",           2, &Win::k32_ret_zero);
    mm("PlaySoundA",             3, &Win::k32_ret_one);

    register_api("shell32.dll",  "FindExecutableA",           3, 3, &Win::k32_ret_zero);
    register_api("shell32.dll",  "SHGetPathFromIDListA",      0, 2, &Win::k32_ret_zero);
    register_api("shell32.dll",  "SHGetSpecialFolderLocation",0, 3, &Win::k32_ret_efail);
    register_api("shell32.dll",  "SHGetDesktopFolder",        0, 1, &Win::sh_get_desktop_folder);
    register_api("shell32.dll",  "SHGetFileInfoA",            0, 5, &Win::k32_ret_zero);
    register_api("shell32.dll",  "SHGetMalloc",               0, 1, &Win::sh_get_malloc);
    register_api("comdlg32.dll", "GetSaveFileNameA",          0, 1, &Win::k32_ret_zero);

    auto cm = [&](const char* lbl, uint8_t n, ApiFn fn) { return register_com_method(lbl, n, fn); };
    const uint32_t sh_qi  = cm("SH::QI", 3, &Win::k32_ret_efail);
    const uint32_t sh_add = cm("SH::AddRef", 1, &Win::k32_ret_one);
    const uint32_t sh_rel = cm("SH::Release", 1, &Win::k32_ret_zero);
    _vt_shfolder = alloc_com_vtable({
        sh_qi, sh_add, sh_rel,
        cm("IShellFolder::ParseDisplayName", 7, &Win::k32_ret_efail),
        cm("IShellFolder::EnumObjects",      4, &Win::sh_folder_enum),
        cm("IShellFolder::BindToObject",     5, &Win::k32_ret_efail),
        cm("IShellFolder::BindToStorage",    5, &Win::k32_ret_efail),
        cm("IShellFolder::CompareIDs",       4, &Win::k32_ret_zero),
        cm("IShellFolder::CreateViewObject", 4, &Win::k32_ret_efail),
        cm("IShellFolder::GetAttributesOf",  4, &Win::k32_ret_efail),
        cm("IShellFolder::GetUIObjectOf",    7, &Win::k32_ret_efail),
        cm("IShellFolder::GetDisplayNameOf", 4, &Win::k32_ret_efail),
        cm("IShellFolder::SetNameOf",        6, &Win::k32_ret_efail),
    });
    _vt_shmalloc = alloc_com_vtable({
        sh_qi, sh_add, sh_rel,
        cm("IMalloc::Alloc",        2, &Win::sh_malloc_alloc),
        cm("IMalloc::Realloc",      3, &Win::sh_malloc_realloc),
        cm("IMalloc::Free",         2, &Win::sh_malloc_free),
        cm("IMalloc::GetSize",      2, &Win::sh_malloc_get_size),
        cm("IMalloc::DidAlloc",     2, &Win::k32_ret_one),
        cm("IMalloc::HeapMinimize", 1, &Win::k32_ret_zero),
    });
    _vt_shenum = alloc_com_vtable({
        sh_qi, sh_add, sh_rel,
        cm("IEnumIDList::Next",  4, &Win::sh_enum_next),
        cm("IEnumIDList::Skip",  2, &Win::k32_ret_one),
        cm("IEnumIDList::Reset", 1, &Win::k32_ret_zero),
        cm("IEnumIDList::Clone", 2, &Win::k32_ret_efail),
    });
    const uint32_t sl_qi = cm("IShellLink::QI", 3, &Win::sh_link_qi);
    _vt_shlink = alloc_com_vtable({
        sl_qi, sh_add, sh_rel,
        cm("IShellLink::GetPath",             5, &Win::k32_ret_zero),
        cm("IShellLink::GetIDList",           2, &Win::k32_ret_zero),
        cm("IShellLink::SetIDList",           2, &Win::k32_ret_zero),
        cm("IShellLink::GetDescription",      3, &Win::k32_ret_zero),
        cm("IShellLink::SetDescription",      2, &Win::k32_ret_zero),
        cm("IShellLink::GetWorkingDirectory", 3, &Win::k32_ret_zero),
        cm("IShellLink::SetWorkingDirectory", 2, &Win::k32_ret_zero),
        cm("IShellLink::GetArguments",        3, &Win::k32_ret_zero),
        cm("IShellLink::SetArguments",        2, &Win::k32_ret_zero),
        cm("IShellLink::GetHotkey",           2, &Win::k32_ret_zero),
        cm("IShellLink::SetHotkey",           2, &Win::k32_ret_zero),
        cm("IShellLink::GetShowCmd",          2, &Win::k32_ret_zero),
        cm("IShellLink::SetShowCmd",          2, &Win::k32_ret_zero),
        cm("IShellLink::GetIconLocation",     4, &Win::k32_ret_zero),
        cm("IShellLink::SetIconLocation",     3, &Win::k32_ret_zero),
        cm("IShellLink::SetRelativePath",     3, &Win::k32_ret_zero),
        cm("IShellLink::Resolve",             3, &Win::k32_ret_zero),
        cm("IShellLink::SetPath",             2, &Win::k32_ret_zero),
    });
    _vt_shpersist = alloc_com_vtable({
        sl_qi, sh_add, sh_rel,
        cm("IPersistFile::GetClassID",    2, &Win::k32_ret_zero),
        cm("IPersistFile::IsDirty",       1, &Win::k32_ret_one),
        cm("IPersistFile::Load",          3, &Win::k32_ret_zero),
        cm("IPersistFile::Save",          3, &Win::sh_persist_save),
        cm("IPersistFile::SaveCompleted", 2, &Win::k32_ret_zero),
        cm("IPersistFile::GetCurFile",    2, &Win::k32_ret_efail),
    });
}

// ============================================================================
// crtdll / msvcrt implementations
// ============================================================================

uint32_t Win::crt_strupr(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t va = arg(regs, 0);
    if (!va || va >= _arena_size) return 0;
    for (uint32_t i = 0; i < 65536u && va + i < _arena_size; ++i) {
        const uint8_t c = rd8(va + i);
        if (!c) break;
        if (c >= 'a' && c <= 'z') wr8(va + i, static_cast<uint8_t>(c - 'a' + 'A'));
    }
    return va;
}

uint32_t Win::crt_stricmp(Machine&, abi::x86::VmRegs& regs) {
    const std::string a = read_cstr(arg(regs, 0));
    const std::string b = read_cstr(arg(regs, 1));
    size_t i = 0;
    for (; i < a.size() && i < b.size(); ++i) {
        const int d = ci_cmp_char(a[i], b[i]);
        if (d != 0) return static_cast<uint32_t>(d);
    }
    if (i < a.size()) return 1u;
    if (i < b.size()) return 0xFFFFFFFFu;
    return 0u;
}

uint32_t Win::crt_strnicmp(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t n = arg(regs, 2);
    const std::string a = read_cstr(arg(regs, 0), n);
    const std::string b = read_cstr(arg(regs, 1), n);
    for (size_t i = 0; i < n; ++i) {
        const char ca = i < a.size() ? a[i] : '\0';
        const char cb = i < b.size() ? b[i] : '\0';
        const int d = ci_cmp_char(ca, cb);
        if (d != 0) return static_cast<uint32_t>(d);
        if (ca == '\0') break;
    }
    return 0u;
}

uint32_t Win::crt_strncmp(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t n = arg(regs, 2);
    const std::string a = read_cstr(arg(regs, 0), n);
    const std::string b = read_cstr(arg(regs, 1), n);
    return static_cast<uint32_t>(strncmp(a.c_str(), b.c_str(), n));
}

uint32_t Win::crt_strpbrk(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t s_va = arg(regs, 0);
    const std::string accept = read_cstr(arg(regs, 1));
    if (!s_va || s_va >= _arena_size) return 0u;
    for (uint32_t i = 0; i < 65536u && s_va + i < _arena_size; ++i) {
        const char c = static_cast<char>(rd8(s_va + i));
        if (!c) return 0u;
        if (accept.find(c) != std::string::npos) return s_va + i;
    }
    return 0u;
}

uint32_t Win::crt_strstr(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hay_va = arg(regs, 0);
    const std::string hay = read_cstr(hay_va);
    const std::string ndl = read_cstr(arg(regs, 1));
    if (ndl.empty()) return hay_va;
    const size_t pos = hay.find(ndl);
    return pos == std::string::npos ? 0u : (hay_va + static_cast<uint32_t>(pos));
}

uint32_t Win::crt_strtol(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t s_va = arg(regs, 0);
    const uint32_t end_va = arg(regs, 1);
    const int base = static_cast<int>(arg(regs, 2));
    const std::string s = read_cstr(s_va);
    char* endp = nullptr;
    const long v = strtol(s.c_str(), &endp, base);
    if (end_va) wr32(end_va, s_va + static_cast<uint32_t>(endp - s.c_str()));
    return static_cast<uint32_t>(static_cast<int32_t>(v));
}

uint32_t Win::crt_strtoul(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t s_va = arg(regs, 0);
    const uint32_t end_va = arg(regs, 1);
    const int base = static_cast<int>(arg(regs, 2));
    const std::string s = read_cstr(s_va);
    char* endp = nullptr;
    const unsigned long v = strtoul(s.c_str(), &endp, base);
    if (end_va) wr32(end_va, s_va + static_cast<uint32_t>(endp - s.c_str()));
    return static_cast<uint32_t>(v);
}

uint32_t Win::crt_toupper(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t c = arg(regs, 0);
    return (c >= 'a' && c <= 'z') ? (c - 'a' + 'A') : c;
}

uint32_t Win::crt_wcslen(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t va = arg(regs, 0);
    if (!va) return 0u;
    uint32_t n = 0;
    while (rd16(va + n * 2u) != 0u && n < 65536u) ++n;
    return n;
}

uint32_t Win::crt_wcstombs(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t dst = arg(regs, 0);
    const std::string s = read_wstr_ascii(arg(regs, 1));
    const uint32_t cap = arg(regs, 2);
    if (!dst) return static_cast<uint32_t>(s.size());
    return write_cstr(dst, cap, s);
}

uint32_t Win::crt_fullpath(Machine&, abi::x86::VmRegs& regs) {
    uint32_t dst = arg(regs, 0);
    const std::string rel = read_cstr(arg(regs, 1));
    uint32_t cap = arg(regs, 2);
    std::string full;
    if (rel.size() >= 2 && rel[1] == ':') full = rel;
    else if (!rel.empty() && (rel[0] == '\\' || rel[0] == '/')) {
        full.push_back(_cur_drive);
        full.push_back(':');
        full += rel;
    } else {
        full = _win_cwd;
        if (!full.empty() && full.back() != '\\') full.push_back('\\');
        full += rel;
    }
    for (char& c : full) if (c == '/') c = '\\';
    if (!dst) {
        cap = static_cast<uint32_t>(full.size() + 1u);
        dst = heap_alloc(cap, false);
        if (!dst) return 0u;
    }
    write_cstr(dst, cap, full);
    return dst;
}

uint32_t Win::crt_vsprintf(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t dst = arg(regs, 0);
    const std::string fmt = read_cstr(arg(regs, 1));
    const uint32_t ap = arg(regs, 2);
    const std::string out = format_guest_printf(*this, fmt, ap);
    return write_cstr(dst, 4096u, out);
}

// ============================================================================
// Extended kernel32 & advapi32
// ============================================================================

uint32_t Win::k32_set_handle_count(Machine&, abi::x86::VmRegs& regs) { return arg(regs, 0); }

uint32_t Win::k32_lstrcpyn_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t dst = arg(regs, 0);
    const std::string src = read_cstr(arg(regs, 1));
    const uint32_t cap = arg(regs, 2);
    if (dst && cap) write_cstr(dst, cap, src);
    return dst;
}

uint32_t Win::k32_set_end_of_file(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 0), HandleKind::kFile);
    if (!h || h->fd < 0) return 0u;
    const off_t cur = ::lseek(h->fd, 0, SEEK_CUR);
    return (cur >= 0 && ::ftruncate(h->fd, cur) == 0) ? 1u : 0u;
}

uint32_t Win::k32_get_temp_path_a(Machine&, abi::x86::VmRegs& regs) {
    return write_cstr(arg(regs, 1), arg(regs, 0), "C:\\TEMP\\");
}

uint32_t Win::k32_get_temp_filename_a(Machine&, abi::x86::VmRegs& regs) {
    const std::string dir = read_cstr(arg(regs, 0));
    const std::string pfx = read_cstr(arg(regs, 1));
    const uint32_t uniq = arg(regs, 2) ? arg(regs, 2) : _temp_seq++;
    const uint32_t out = arg(regs, 3);
    char buf[128]{};
    snprintf(buf, sizeof(buf), "%s%s%s%04X.TMP", dir.c_str(),
             (!dir.empty() && dir.back() != '\\') ? "\\" : "", pfx.substr(0, 3).c_str(), uniq & 0xFFFFu);
    write_cstr(out, 260u, buf);
    return uniq;
}

uint32_t Win::k32_get_logical_drives_str_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t cap = arg(regs, 0);
    const uint32_t buf = arg(regs, 1);
    static constexpr char kDrives[] = "C:\\\0D:\\\0";
    const uint32_t len = sizeof(kDrives) - 1u; // 8 bytes including final double NUL -> returns 8
    if (buf && cap >= len + 1u) {
        if (uint8_t* p = gptr(buf, len + 1u)) memcpy(p, kDrives, len + 1u);
    }
    return len;
}

uint32_t Win::k32_mul_div(Machine&, abi::x86::VmRegs& regs) {
    const int64_t a = static_cast<int32_t>(arg(regs, 0));
    const int64_t b = static_cast<int32_t>(arg(regs, 1));
    const int64_t c = static_cast<int32_t>(arg(regs, 2));
    if (c == 0) return 0xFFFFFFFFu;
    const int64_t prod = a * b;
    const int64_t half = (c >= 0 ? c : -c) / 2;
    const int64_t adj = (prod >= 0) ? half : -half;
    const int64_t res = (prod + adj) / c;
    if (res < -2147483648ll || res > 2147483647ll) return 0xFFFFFFFFu;
    return static_cast<uint32_t>(static_cast<int32_t>(res));
}

uint32_t Win::k32_get_env_strings_w(Machine&, abi::x86::VmRegs&) {
    if (!_env_w_va) {
        _env_w_va = heap_alloc(256u, true);
        if (_env_w_va) {
            static constexpr char kEnv[] = "PATH=C:\\\0WINDIR=C:\\WINDOWS\0";
            for (size_t i = 0; i < sizeof(kEnv); ++i) {
                wr16(_env_w_va + static_cast<uint32_t>(i) * 2u, static_cast<uint8_t>(kEnv[i]));
            }
        }
    }
    return _env_w_va;
}

uint32_t Win::k32_find_resource_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hmod = arg(regs, 0);
    const uint32_t name_arg = arg(regs, 1);
    const uint32_t type_arg = arg(regs, 2);
    std::string rname, tname;
    uint32_t nid = 0, tid = 0;
    if (name_arg < 0x10000u) nid = name_arg; else rname = read_cstr(name_arg);
    if (type_arg < 0x10000u) tid = type_arg; else tname = read_cstr(type_arg);
    uint32_t sz = 0;
    const uint32_t va = find_pe_resource(hmod, tid, tname, nid, rname, sz);
    if (!va) { set_last_error(1813u); return 0u; }
    HandleObj obj;
    obj.kind = HandleKind::kResource;
    obj.aux0 = va;
    obj.aux1 = sz;
    return alloc_handle(std::move(obj));
}

uint32_t Win::k32_load_resource(Machine&, abi::x86::VmRegs& regs) { return arg(regs, 1); }

uint32_t Win::k32_lock_resource(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 0), HandleKind::kResource);
    return h ? h->aux0 : 0u;
}

uint32_t Win::k32_sizeof_resource(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 1), HandleKind::kResource);
    return h ? h->aux1 : 0u;
}

uint32_t Win::k32_compare_string_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t flags = arg(regs, 1);
    const int32_t c1 = static_cast<int32_t>(arg(regs, 3));
    const int32_t c2 = static_cast<int32_t>(arg(regs, 5));
    const std::string s1 = read_cstr(arg(regs, 2), c1 >= 0 ? static_cast<size_t>(c1) : 4096u);
    const std::string s2 = read_cstr(arg(regs, 4), c2 >= 0 ? static_cast<size_t>(c2) : 4096u);
    const bool nocase = (flags & 1u) != 0u;
    const std::string a = nocase ? to_lower(s1) : s1;
    const std::string b = nocase ? to_lower(s2) : s2;
    return a < b ? 1u : (a > b ? 3u : 2u); // CSTR_LESS_THAN=1, EQUAL=2, GREATER_THAN=3
}

uint32_t Win::k32_compare_string_w(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t flags = arg(regs, 1);
    const int32_t c1 = static_cast<int32_t>(arg(regs, 3));
    const int32_t c2 = static_cast<int32_t>(arg(regs, 5));
    const std::string s1 = read_wstr_ascii(arg(regs, 2), c1 >= 0 ? static_cast<size_t>(c1) : 2048u);
    const std::string s2 = read_wstr_ascii(arg(regs, 4), c2 >= 0 ? static_cast<size_t>(c2) : 2048u);
    const bool nocase = (flags & 1u) != 0u;
    const std::string a = nocase ? to_lower(s1) : s1;
    const std::string b = nocase ? to_lower(s2) : s2;
    return a < b ? 1u : (a > b ? 3u : 2u);
}

uint32_t Win::k32_lcmap_string_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t flags = arg(regs, 1);
    const int32_t slen = static_cast<int32_t>(arg(regs, 3));
    std::string s = read_cstr(arg(regs, 2), slen >= 0 ? static_cast<size_t>(slen) : 4096u);
    const uint32_t dst = arg(regs, 4);
    const uint32_t dlen = arg(regs, 5);
    if (flags & 0x0100u) s = to_lower(s);
    else if (flags & 0x0200u) for (char& c : s) if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    const uint32_t need = static_cast<uint32_t>(s.size() + (slen < 0 ? 1u : 0u));
    if (!dst || !dlen) return need;
    write_cstr(dst, dlen, s);
    return need < dlen ? need : dlen;
}

uint32_t Win::k32_lcmap_string_w(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t flags = arg(regs, 1);
    const int32_t slen = static_cast<int32_t>(arg(regs, 3));
    std::string s = read_wstr_ascii(arg(regs, 2), slen >= 0 ? static_cast<size_t>(slen) : 2048u);
    const uint32_t dst = arg(regs, 4);
    const uint32_t dlen = arg(regs, 5);
    if (flags & 0x0100u) s = to_lower(s);
    else if (flags & 0x0200u) for (char& c : s) if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    const uint32_t need = static_cast<uint32_t>(s.size() + (slen < 0 ? 1u : 0u));
    if (!dst || !dlen) return need;
    write_wstr_ascii(dst, dlen, s);
    return need < dlen ? need : dlen;
}

static uint16_t ascii_ctype1(unsigned char c) {
    uint16_t t = 0;
    if (c >= 'A' && c <= 'Z') t |= 0x0001u | 0x0100u;
    if (c >= 'a' && c <= 'z') t |= 0x0002u | 0x0100u;
    if (c >= '0' && c <= '9') t |= 0x0004u | 0x0080u;
    if ((c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f')) t |= 0x0080u;
    if (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' || c == '\f') t |= 0x0008u;
    if (c == ' ' || c == '\t') t |= 0x0040u;
    if (c < 0x20 || c == 0x7F) t |= 0x0020u;
    if ((c >= 0x21 && c <= 0x2F) || (c >= 0x3A && c <= 0x40) || (c >= 0x5B && c <= 0x60) || (c >= 0x7B && c <= 0x7E)) t |= 0x0010u;
    return t;
}

uint32_t Win::k32_get_string_type_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t src = arg(regs, 2);
    int32_t len = static_cast<int32_t>(arg(regs, 3));
    const uint32_t out = arg(regs, 4);
    if (!src || !out) return 0u;
    const size_t req = len >= 0 ? (static_cast<size_t>(len) < 65536u ? static_cast<size_t>(len) : 65536u) : 4096u;
    const std::string s = read_cstr(src, req);
    const size_t n = len >= 0 ? req : (s.size() + 1u);
    if (n > 0 && !gptr(out, static_cast<uint32_t>(n * 2u))) return 0u;
    for (size_t i = 0; i < n; ++i) {
        wr16(out + static_cast<uint32_t>(i) * 2u, ascii_ctype1(i < s.size() ? static_cast<unsigned char>(s[i]) : 0u));
    }
    return 1u;
}

uint32_t Win::k32_get_string_type_w(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t src = arg(regs, 1);
    int32_t len = static_cast<int32_t>(arg(regs, 2));
    const uint32_t out = arg(regs, 3);
    if (!src || !out) return 0u;
    const size_t req = len >= 0 ? (static_cast<size_t>(len) < 65536u ? static_cast<size_t>(len) : 65536u) : 2048u;
    const std::string s = read_wstr_ascii(src, req);
    const size_t n = len >= 0 ? req : (s.size() + 1u);
    if (n > 0 && !gptr(out, static_cast<uint32_t>(n * 2u))) return 0u;
    for (size_t i = 0; i < n; ++i) {
        wr16(out + static_cast<uint32_t>(i) * 2u, ascii_ctype1(i < s.size() ? static_cast<unsigned char>(s[i]) : 0u));
    }
    return 1u;
}

uint32_t Win::k32_get_locale_info_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t lctype = arg(regs, 1) & 0xFFFFu;
    const uint32_t dst = arg(regs, 2);
    const uint32_t cap = arg(regs, 3);
    const char* val = "1252";
    if (lctype == 0x000Eu) val = ".";
    else if (lctype == 0x000Fu) val = ",";
    else if (lctype == 0x0002u) val = "English (United States)";
    const uint32_t need = static_cast<uint32_t>(strlen(val) + 1u);
    if (!dst || !cap) return need;
    write_cstr(dst, cap, val);
    return need;
}

uint32_t Win::k32_get_locale_info_w(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t dst = arg(regs, 2);
    const uint32_t cap = arg(regs, 3);
    const char* val = "1252";
    const uint32_t need = static_cast<uint32_t>(strlen(val) + 1u);
    if (!dst || !cap) return need;
    write_wstr_ascii(dst, cap, val);
    return need;
}

uint32_t Win::k32_get_tz_info(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t va = arg(regs, 0);
    if (uint8_t* p = gptr(va, 172u)) memset(p, 0, 172u);
    return 0u; // TIME_ZONE_ID_UNKNOWN
}

uint32_t Win::k32_ft_to_local_ft(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t in = arg(regs, 0), out = arg(regs, 1);
    if (!in || !out) return 0u;
    wr32(out + 0u, rd32(in + 0u));
    wr32(out + 4u, rd32(in + 4u));
    return 1u;
}

uint32_t Win::k32_ft_to_systime(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t in = arg(regs, 0), out = arg(regs, 1);
    if (!in || !out || !gptr(in, 8u) || !gptr(out, 16u)) return 0u;
    const uint64_t ft = static_cast<uint64_t>(rd32(in)) | (static_cast<uint64_t>(rd32(in + 4u)) << 32);
    const uint64_t total_sec = ft / 10'000'000ull;
    const uint16_t msec = static_cast<uint16_t>((ft % 10'000'000ull) / 10'000ull);
    const uint64_t days_1601 = total_sec / 86400ull;
    const uint32_t rem_sec = static_cast<uint32_t>(total_sec % 86400ull);
    const uint16_t dow = static_cast<uint16_t>((days_1601 + 1ull) % 7ull); // 1601-01-01 was Monday

    // Convert days since 1601-01-01 -> civil Gregorian date (Howard Hinnant algorithm)
    int64_t z = static_cast<int64_t>(days_1601) - 134774 + 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const uint32_t doe = static_cast<uint32_t>(z - era * 146097);
    const uint32_t yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    int64_t y = static_cast<int64_t>(yoe) + era * 400;
    const uint32_t doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    const uint32_t mp = (5u * doy + 2u) / 153u;
    const uint32_t d = doy - (153u * mp + 2u) / 5u + 1u;
    const uint32_t m = mp < 10u ? mp + 3u : mp - 9u;
    y += (m <= 2u);

    wr16(out + 0u, static_cast<uint16_t>(y));
    wr16(out + 2u, static_cast<uint16_t>(m));
    wr16(out + 4u, dow);
    wr16(out + 6u, static_cast<uint16_t>(d));
    wr16(out + 8u, static_cast<uint16_t>(rem_sec / 3600u));
    wr16(out + 10u, static_cast<uint16_t>((rem_sec % 3600u) / 60u));
    wr16(out + 12u, static_cast<uint16_t>(rem_sec % 60u));
    wr16(out + 14u, msec);
    return 1u;
}

uint32_t Win::k32_systime_to_ft(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t in = arg(regs, 0), out = arg(regs, 1);
    if (!in || !out || !gptr(in, 16u) || !gptr(out, 8u)) return 0u;
    int64_t y = rd16(in + 0u);
    const uint32_t m = rd16(in + 2u);
    const uint32_t d = rd16(in + 6u);
    const uint32_t hr = rd16(in + 8u);
    const uint32_t mn = rd16(in + 10u);
    const uint32_t sc = rd16(in + 12u);
    const uint32_t ms = rd16(in + 14u);
    if (y < 1601 || m < 1u || m > 12u || d < 1u || d > 31u) return 0u;

    y -= (m <= 2u);
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const uint32_t yoe = static_cast<uint32_t>(y - era * 400);
    const uint32_t doy = (153u * (m > 2u ? m - 3u : m + 9u) + 2u) / 5u + d - 1u;
    const uint32_t doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    const int64_t unix_days = era * 146097 + static_cast<int64_t>(doe) - 719468;
    const int64_t days_1601 = unix_days + 134774;
    if (days_1601 < 0) return 0u;
    const uint64_t total_sec = static_cast<uint64_t>(days_1601) * 86400ull +
                               static_cast<uint64_t>(hr) * 3600ull +
                               static_cast<uint64_t>(mn) * 60ull + sc;
    const uint64_t ft = total_sec * 10'000'000ull + static_cast<uint64_t>(ms) * 10'000ull;
    wr32(out + 0u, static_cast<uint32_t>(ft & 0xFFFFFFFFu));
    wr32(out + 4u, static_cast<uint32_t>(ft >> 32));
    return 1u;
}

uint32_t Win::k32_compare_ft(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t a = arg(regs, 0), b = arg(regs, 1);
    const uint64_t va = static_cast<uint64_t>(rd32(a)) | (static_cast<uint64_t>(rd32(a + 4u)) << 32);
    const uint64_t vb = static_cast<uint64_t>(rd32(b)) | (static_cast<uint64_t>(rd32(b + 4u)) << 32);
    return va < vb ? 0xFFFFFFFFu : (va > vb ? 1u : 0u);
}

uint32_t Win::k32_format_message_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t dst = arg(regs, 4);
    const uint32_t cap = arg(regs, 5);
    return write_cstr(dst, cap, "Win32 error");
}

uint32_t Win::k32_get_profile_int_a(Machine&, abi::x86::VmRegs& regs) { return arg(regs, 2); }

uint32_t Win::k32_create_thread(Machine&, abi::x86::VmRegs& regs) {
    constexpr size_t kMaxThreads = 256u;
    const uint32_t req_stack = arg(regs, 1);
    const uint32_t start_va  = arg(regs, 2);
    const uint32_t param     = arg(regs, 3);
    const uint32_t flags     = arg(regs, 4);
    const uint32_t tid_va    = arg(regs, 5);
    if (!start_va || _threads.size() >= kMaxThreads) return 0u;
    if (req_stack > 16u * 1024u * 1024u) return 0u;

    const uint32_t stack_sz = req_stack >= 262144u ? ((req_stack + 4095u) & ~4095u) : 262144u;
    const uint32_t stack_base = vm_alloc(0, stack_sz, 4096u);
    const uint32_t teb_va = vm_alloc(0, 4096u, 4096u);
    if (!stack_base || !teb_va) {
        if (stack_base) (void)vm_free(stack_base);
        if (teb_va) (void)vm_free(teb_va);
        return 0u;
    }

    const uint32_t tid = _next_tid++;
    const uint32_t stack_top = stack_base + stack_sz - 16u;
    wr32(teb_va + 0x00u, 0xFFFFFFFFu);
    wr32(teb_va + 0x04u, stack_top);
    wr32(teb_va + 0x08u, stack_base);
    wr32(teb_va + 0x18u, teb_va);
    wr32(teb_va + 0x20u, 1000u);
    wr32(teb_va + 0x24u, tid);
    wr32(teb_va + 0x30u, kPebVa);

    // Push stdcall ThreadProc(param) frame returning to _thread_exit_stub_va
    uint32_t sp = stack_top;
    sp -= 4u; wr32(sp, param);
    sp -= 4u; wr32(sp, _thread_exit_stub_va);

    const size_t tidx = _threads.size();
    const uint16_t fs_sel = alloc_teb_selector(teb_va);
    if (!fs_sel) {
        (void)vm_free(stack_base);
        (void)vm_free(teb_va);
        return 0u;
    }

    GuestThread gt;
    gt.tid = tid;
    gt.stack_base = stack_base;
    gt.stack_size = stack_sz;
    gt.teb_va = teb_va;
    gt.fs_sel = fs_sel;
    gt.regs = regs;
    gt.regs.rip = start_va;
    gt.regs.rsp = sp;
    gt.regs.rax = gt.regs.rbx = gt.regs.rcx = gt.regs.rdx = 0;
    gt.regs.rsi = gt.regs.rdi = gt.regs.rbp = 0;
    gt.regs.fs = {fs_sel, _fs_attrib, 0x00000FFFu, teb_va};
    gt.tls_vals.assign(_tls_used.size(), 0u);
    gt.suspend_count = (flags & 0x4u /* CREATE_SUSPENDED */) ? 1u : 0u;
    gt.alive = true;

    HandleObj obj;
    obj.kind = HandleKind::kThread;
    obj.aux0 = static_cast<uint32_t>(tidx);
    obj.aux1 = tid;
    const uint32_t h = alloc_handle(std::move(obj));
    if (!h) {
        (void)vm_free(stack_base);
        (void)vm_free(teb_va);
        return 0u;
    }
    gt.handle = h;
    _threads.push_back(std::move(gt));
    if (tid_va) wr32(tid_va, tid);
    return h;
}

uint32_t Win::k32_exit_thread(Machine& machine, abi::x86::VmRegs& regs) {
    exit_current_thread(machine, regs, arg(regs, 0));
    return 0u;
}

uint32_t Win::k32_resume_thread(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 0), HandleKind::kThread);
    if (!h || h->aux0 >= _threads.size()) return 0xFFFFFFFFu;
    GuestThread& gt = _threads[h->aux0];
    const uint32_t prev = gt.suspend_count;
    if (gt.suspend_count > 0u) --gt.suspend_count;
    return prev;
}

uint32_t Win::k32_open_event_a(Machine&, abi::x86::VmRegs& regs) {
    const std::string name = to_lower(read_cstr(arg(regs, 2)));
    if (!name.empty()) {
        for (size_t i = 1; i < _handles.size(); ++i) {
            if (_handles[i].kind == HandleKind::kEvent && _handles[i].str0 == name) {
                return static_cast<uint32_t>((i << 2) + 0x100u);
            }
        }
    }
    set_last_error(2u /* ERROR_FILE_NOT_FOUND */);
    return 0u;
}

uint32_t Win::k32_wait_multiple(Machine& machine, abi::x86::VmRegs& regs) {
    const uint32_t count = arg(regs, 0);
    const uint32_t arr = arg(regs, 1);
    const bool wait_all = arg(regs, 2) != 0u;
    const uint32_t ms = arg(regs, 3);
    pump_window_events();
    mix_dsound_audio();
    if (count > 0 && arr) {
        const uint32_t n = count < 64u ? count : 64u;
        auto is_signaled = [&](uint32_t hv) -> bool {
            HandleObj* h = get_handle(hv);
            if (!h) return true;
            if (h->kind == HandleKind::kThread) return !(h->aux0 < _threads.size() && !_threads[h->aux0].exited);
            if (h->kind == HandleKind::kEvent) return h->flag1;
            return true;
        };
        auto consume = [&](uint32_t hv) {
            if (HandleObj* h = get_handle(hv); h && h->kind == HandleKind::kEvent && !h->flag0) h->flag1 = false;
        };
        if (wait_all) {
            bool all_ok = true;
            for (uint32_t i = 0; i < n; ++i) {
                if (!is_signaled(rd32(arr + i * 4u))) { all_ok = false; break; }
            }
            if (all_ok) {
                for (uint32_t i = 0; i < n; ++i) consume(rd32(arr + i * 4u));
                return 0u;
            }
        } else {
            for (uint32_t i = 0; i < n; ++i) {
                const uint32_t hv = rd32(arr + i * 4u);
                if (is_signaled(hv)) {
                    consume(hv);
                    return i;
                }
            }
        }
        if (ms == 0) return 0x00000102u; // WAIT_TIMEOUT
        if (_threads.size() > 1u) {
            regs.rax = 0u;
            GuestThread& cur = _threads[_cur_thread];
            cur.wait_handle = 0u;
            cur.wait_handles.clear();
            cur.wait_handles.reserve(n);
            for (uint32_t i = 0; i < n; ++i) cur.wait_handles.push_back(rd32(arr + i * 4u));
            cur.wait_all = wait_all;
            cur.wait_deadline_ns = (ms == 0xFFFFFFFFu) ? 0ull : (qpc_now() * 1000ull + static_cast<uint64_t>(ms) * 1'000'000ull);
            if (yield_thread(machine, regs, true)) return 0u;
            return static_cast<uint32_t>(regs.rax);
        }
        if (ms != 0xFFFFFFFFu) {
            timespec ts{0, static_cast<long>((ms > 50u ? 50u : ms) * 1'000'000u)};
            nanosleep(&ts, nullptr);
            return 0x00000102u;
        }
    }
    return 0u; // WAIT_OBJECT_0
}

uint32_t Win::k32_get_full_path_name_a(Machine&, abi::x86::VmRegs& regs) {
    const std::string rel = read_cstr(arg(regs, 0));
    const uint32_t cap = arg(regs, 1);
    const uint32_t dst = arg(regs, 2);
    const uint32_t ppart = arg(regs, 3);
    std::string full;
    if (rel.size() >= 2 && rel[1] == ':') full = rel;
    else if (!rel.empty() && (rel[0] == '\\' || rel[0] == '/')) {
        full.push_back(_cur_drive);
        full.push_back(':');
        full += rel;
    } else {
        full = _win_cwd;
        if (!full.empty() && full.back() != '\\') full.push_back('\\');
        full += rel;
    }
    for (char& c : full) if (c == '/') c = '\\';
    const uint32_t n = write_cstr(dst, cap, full);
    if (ppart) {
        const size_t sl = full.find_last_of('\\');
        wr32(ppart, sl == std::string::npos ? dst : (dst + static_cast<uint32_t>(sl + 1u)));
    }
    return n;
}

uint32_t Win::k32_get_short_path_name_a(Machine&, abi::x86::VmRegs& regs) {
    return write_cstr(arg(regs, 1), arg(regs, 2), read_cstr(arg(regs, 0)));
}

uint32_t Win::k32_create_process_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t pi = arg(regs, 9);
    if (pi && gptr(pi, 16u)) {
        HandleObj pe; pe.kind = HandleKind::kEvent; pe.flag0 = true; pe.flag1 = true;
        HandleObj te; te.kind = HandleKind::kEvent; te.flag0 = true; te.flag1 = true;
        wr32(pi + 0u, alloc_handle(std::move(pe)));
        wr32(pi + 4u, alloc_handle(std::move(te)));
        wr32(pi + 8u, 1002u);
        wr32(pi + 12u, 1003u);
    }
    return 1u;
}

uint32_t Win::k32_get_exit_code_process(Machine&, abi::x86::VmRegs& regs) {
    if (const uint32_t p = arg(regs, 1)) wr32(p, 0u);
    return 1u;
}

uint32_t Win::k32_get_windows_dir_a(Machine&, abi::x86::VmRegs& regs) {
    return write_cstr(arg(regs, 0), arg(regs, 1), "C:\\WINDOWS");
}

uint32_t Win::k32_get_system_dir_a(Machine&, abi::x86::VmRegs& regs) {
    return write_cstr(arg(regs, 0), arg(regs, 1), "C:\\WINDOWS\\SYSTEM");
}

uint32_t Win::k32_move_file_ex_a(Machine&, abi::x86::VmRegs& regs) {
    bool is_ro = false;
    if (win_rename(read_cstr(arg(regs, 0)), read_cstr(arg(regs, 1)), &is_ro)) {
        set_last_error(0u);
        return 1u;
    }
    set_last_error(is_ro ? 5u /* ERROR_ACCESS_DENIED */ : 2u);
    return 0u;
}

uint32_t Win::k32_remove_dir_a(Machine&, abi::x86::VmRegs& regs) {
    bool is_ro = false;
    if (win_rmdir(read_cstr(arg(regs, 0)), &is_ro)) {
        set_last_error(0u);
        return 1u;
    }
    set_last_error(is_ro ? 5u /* ERROR_ACCESS_DENIED */ : 2u);
    return 0u;
}

uint32_t Win::k32_lstrcmp_a(Machine&, abi::x86::VmRegs& regs) {
    return static_cast<uint32_t>(strcmp(read_cstr(arg(regs, 0)).c_str(), read_cstr(arg(regs, 1)).c_str()));
}

uint32_t Win::adv_get_user_name_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t buf = arg(regs, 0), psz = arg(regs, 1);
    if (!psz) return 0u;
    const uint32_t cap = rd32(psz);
    const uint32_t n = write_cstr(buf, cap, "Player");
    wr32(psz, n + 1u);
    return 1u;
}

uint32_t Win::adv_reg_open_legacy_a(Machine&, abi::x86::VmRegs& regs) {
    // RegOpenKeyA(hKey, lpSubKey, phkResult) -> resolve root/handle identically to RegOpenKeyExA
    const uint32_t hkey = arg(regs, 0);
    const uint32_t out = arg(regs, 2);
    std::string prefix;
    if (!resolve_reg_key(hkey, prefix)) return 87u; // ERROR_INVALID_PARAMETER
    std::string sub = read_cstr(arg(regs, 1));
    while (!sub.empty() && sub.front() == '\\') sub.erase(sub.begin());
    while (!sub.empty() && sub.back() == '\\') sub.pop_back();
    const std::string full = to_lower(sub.empty() ? prefix : (prefix + "\\" + sub));
    bool found = (_registry.find(full) != _registry.end()) || sub.empty();
    if (!found) {
        const std::string pfx = full + "\\";
        for (const auto& kv : _registry) {
            if (kv.first.size() > pfx.size() && kv.first.compare(0, pfx.size(), pfx) == 0) {
                found = true;
                break;
            }
        }
    }
    if (!found) return 2u; // ERROR_FILE_NOT_FOUND
    HandleObj obj;
    obj.kind = HandleKind::kRegKey;
    obj.str0 = full;
    const uint32_t h = alloc_handle(std::move(obj));
    if (!h) return 8u;
    if (out) wr32(out, h);
    return 0u;
}

uint32_t Win::adv_reg_delete_value_a(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 0), HandleKind::kRegKey);
    if (!h) return 6u;
    const std::string name = to_lower(read_cstr(arg(regs, 1)));
    auto it = _registry.find(h->str0);
    if (it != _registry.end()) {
        it->second.erase(name);
        save_registry();
    }
    return 0u;
}

uint32_t Win::adv_reg_delete_key_a(Machine&, abi::x86::VmRegs& regs) {
    std::string base;
    if (!resolve_reg_key(arg(regs, 0), base)) return 6u;
    std::string sub = read_cstr(arg(regs, 1));
    while (!sub.empty() && sub.front() == '\\') sub.erase(sub.begin());
    while (!sub.empty() && sub.back() == '\\') sub.pop_back();
    const std::string full = to_lower(sub.empty() ? base : (base + "\\" + sub));
    _registry.erase(full);
    save_registry();
    return 0u;
}

uint32_t Win::adv_reg_enum_key_a(Machine&, abi::x86::VmRegs& regs) {
    std::string base;
    if (!resolve_reg_key(arg(regs, 0), base)) return 6u;
    const std::string pfx = base + "\\";
    const uint32_t want = arg(regs, 1);
    uint32_t idx = 0;
    for (const auto& kv : _registry) {
        if (kv.first.size() > pfx.size() && kv.first.compare(0, pfx.size(), pfx) == 0) {
            const std::string rest = kv.first.substr(pfx.size());
            if (rest.find('\\') == std::string::npos) {
                if (idx == want) {
                    write_cstr(arg(regs, 2), arg(regs, 3), rest);
                    return 0u;
                }
                ++idx;
            }
        }
    }
    return 259u; // ERROR_NO_MORE_ITEMS
}

uint32_t Win::adv_reg_enum_value_a(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 0), HandleKind::kRegKey);
    if (!h) return 259u;
    auto it = _registry.find(h->str0);
    if (it == _registry.end()) return 259u;
    const uint32_t want = arg(regs, 1);
    uint32_t idx = 0;
    for (const auto& kv : it->second) {
        if (idx++ == want) {
            const uint32_t pnc = arg(regs, 3);
            const uint32_t ncap = pnc ? rd32(pnc) : 0u;
            const uint32_t nw = write_cstr(arg(regs, 2), ncap, kv.first);
            if (pnc) wr32(pnc, nw);
            if (const uint32_t pt = arg(regs, 5)) wr32(pt, kv.second.type);
            if (const uint32_t pds = arg(regs, 7)) {
                const uint32_t dcap = rd32(pds);
                const uint32_t cpy = kv.second.data.size() < dcap ? static_cast<uint32_t>(kv.second.data.size()) : dcap;
                if (const uint32_t pd = arg(regs, 6); pd && cpy) {
                    if (uint8_t* p = gptr(pd, cpy)) memcpy(p, kv.second.data.data(), cpy);
                }
                wr32(pds, static_cast<uint32_t>(kv.second.data.size()));
            }
            return 0u;
        }
    }
    return 259u;
}

uint32_t Win::adv_reg_query_info_key_a(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 0), HandleKind::kRegKey);
    uint32_t nvals = 0;
    if (h) {
        if (auto it = _registry.find(h->str0); it != _registry.end()) nvals = static_cast<uint32_t>(it->second.size());
    }
    if (const uint32_t p = arg(regs, 4)) wr32(p, 0u);
    if (const uint32_t p = arg(regs, 5)) wr32(p, 64u);
    if (const uint32_t p = arg(regs, 7)) wr32(p, nvals);
    if (const uint32_t p = arg(regs, 8)) wr32(p, 64u);
    if (const uint32_t p = arg(regs, 9)) wr32(p, 256u);
    return 0u;
}

uint32_t Win::adv_open_process_token(Machine&, abi::x86::VmRegs& regs) {
    if (const uint32_t out = arg(regs, 2)) wr32(out, 0x0000BEEFu);
    return 1u;
}

uint32_t Win::u32_wvsprintf_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t dst = arg(regs, 0);
    const std::string fmt = read_cstr(arg(regs, 1));
    const uint32_t ap = arg(regs, 2);
    return write_cstr(dst, 1024u, format_guest_printf(*this, fmt, ap));
}

uint32_t Win::u32_wait_message(Machine& machine, abi::x86::VmRegs& regs) {
    pump_window_events();
    mix_dsound_audio();
    if (_threads.size() > 1u) {
        regs.rax = 1u;
        (void)yield_thread(machine, regs, false);
    }
    if (_msg_queue.empty()) {
        timespec ts{0, 2'000'000};
        nanosleep(&ts, nullptr);
        pump_window_events();
    }
    return 1u;
}

uint32_t Win::gdi_set_dib_color_table(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdc = arg(regs, 0), start = arg(regs, 1), count = arg(regs, 2), tbl = arg(regs, 3);
    HandleObj* dc = get_handle(hdc, HandleKind::kDc);
    HandleObj* bmp = (dc && dc->aux1) ? get_handle(dc->aux1, HandleKind::kBitmap) : nullptr;
    if (!tbl || start >= 256u) return 0u;
    uint32_t set_n = 0;
    for (uint32_t i = 0; i < count && start + i < 256u; ++i) {
        const uint32_t b = rd8(tbl + i * 4u + 0u);
        const uint32_t g = rd8(tbl + i * 4u + 1u);
        const uint32_t r = rd8(tbl + i * 4u + 2u);
        const uint32_t rgb = (r << 16) | (g << 8) | b;
        _gdi_palette[start + i] = rgb;
        if (bmp && bmp->dib) bmp->dib->palette[start + i] = rgb;
        ++set_n;
    }
    return set_n;
}

uint32_t Win::gdi_set_palette_entries(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t start = arg(regs, 1), count = arg(regs, 2), tbl = arg(regs, 3);
    if (!tbl || start >= 256u) return 0u;
    uint32_t set_n = 0;
    for (uint32_t i = 0; i < count && start + i < 256u; ++i) {
        const uint32_t r = rd8(tbl + i * 4u + 0u);
        const uint32_t g = rd8(tbl + i * 4u + 1u);
        const uint32_t b = rd8(tbl + i * 4u + 2u);
        _gdi_palette[start + i] = (r << 16) | (g << 8) | b;
        ++set_n;
    }
    return set_n;
}

uint32_t Win::gdi_stretch_blt(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t dst_dc_h = arg(regs, 0);
    const int32_t  dx       = static_cast<int32_t>(arg(regs, 1));
    const int32_t  dy       = static_cast<int32_t>(arg(regs, 2));
    const int32_t  dw       = static_cast<int32_t>(arg(regs, 3));
    const int32_t  dh       = static_cast<int32_t>(arg(regs, 4));
    const uint32_t src_dc_h = arg(regs, 5);
    const int32_t  sx       = static_cast<int32_t>(arg(regs, 6));
    const int32_t  sy       = static_cast<int32_t>(arg(regs, 7));
    const int32_t  sw       = static_cast<int32_t>(arg(regs, 8));
    const int32_t  sh       = static_cast<int32_t>(arg(regs, 9));

    if (dw <= 0 || dh <= 0 || sw <= 0 || sh <= 0) return 1u;
    HandleObj* sdc = get_handle(src_dc_h, HandleKind::kDc);
    HandleObj* sbmp = (sdc && sdc->aux1) ? get_handle(sdc->aux1, HandleKind::kBitmap) : nullptr;
    if (!sbmp || !sbmp->dib) return 1u;

    HandleObj* ddc = get_handle(dst_dc_h, HandleKind::kDc);
    HandleObj* dbmp = (ddc && ddc->aux1) ? get_handle(ddc->aux1, HandleKind::kBitmap) : nullptr;
    if (dbmp && dbmp->dib && dbmp->dib->bpp == sbmp->dib->bpp) {
        const GdiBitmap& s = *sbmp->dib;
        GdiBitmap& d = *dbmp->dib;
        const uint64_t s_total = static_cast<uint64_t>(s.pitch) * s.height;
        const uint64_t d_total = static_cast<uint64_t>(d.pitch) * d.height;
        if (s_total > _arena_size || d_total > _arena_size) return 1u;
        const uint8_t* sp = gptr(s.bits_va, static_cast<uint32_t>(s_total));
        uint8_t* dp = gptr(d.bits_va, static_cast<uint32_t>(d_total));
        if (sp && dp) {
            const size_t by = s.bpp / 8u;
            const uint64_t step_x = (static_cast<uint64_t>(static_cast<uint32_t>(sw)) << 16) / static_cast<uint32_t>(dw);
            const uint64_t step_y = (static_cast<uint64_t>(static_cast<uint32_t>(sh)) << 16) / static_cast<uint32_t>(dh);
            const int64_t y_start = dy < 0 ? -static_cast<int64_t>(dy) : 0;
            const int64_t y_end = (static_cast<int64_t>(dy) + dh > static_cast<int64_t>(d.height))
                                      ? (static_cast<int64_t>(d.height) - dy) : static_cast<int64_t>(dh);
            const int64_t x_start = dx < 0 ? -static_cast<int64_t>(dx) : 0;
            const int64_t x_end = (static_cast<int64_t>(dx) + dw > static_cast<int64_t>(d.width))
                                      ? (static_cast<int64_t>(d.width) - dx) : static_cast<int64_t>(dw);
            if (x_start < x_end && y_start < y_end) {
                uint64_t acc_y = static_cast<uint64_t>(y_start) * step_y;
                for (int64_t y = y_start; y < y_end; ++y, acc_y += step_y) {
                    const int64_t ry = static_cast<int64_t>(sy) + static_cast<int64_t>(acc_y >> 16);
                    if (ry < 0 || ry >= static_cast<int64_t>(s.height)) continue;
                    const uint32_t sr = s.top_down ? static_cast<uint32_t>(ry) : (s.height - 1u - static_cast<uint32_t>(ry));
                    const uint32_t ty = static_cast<uint32_t>(static_cast<int64_t>(dy) + y);
                    const uint32_t dr = d.top_down ? ty : (d.height - 1u - ty);
                    const uint8_t* srow = sp + static_cast<size_t>(sr) * s.pitch;
                    uint8_t* drow = dp + static_cast<size_t>(dr) * d.pitch;
                    uint64_t acc_x = static_cast<uint64_t>(x_start) * step_x;
                    for (int64_t x = x_start; x < x_end; ++x, acc_x += step_x) {
                        const int64_t rx = static_cast<int64_t>(sx) + static_cast<int64_t>(acc_x >> 16);
                        if (rx < 0 || rx >= static_cast<int64_t>(s.width)) continue;
                        memcpy(drow + static_cast<size_t>(static_cast<int64_t>(dx) + x) * by,
                               srow + static_cast<size_t>(rx) * by, by);
                    }
                }
            }
        }
        return 1u;
    }

    present_gdi_bitmap_stretch(*sbmp->dib, dx, dy, dw, dh, sx, sy, sw, sh);
    return 1u;
}

uint32_t Win::gdi_stretch_dibits(Machine&, abi::x86::VmRegs& regs) {
    const int32_t dx = static_cast<int32_t>(arg(regs, 1));
    const int32_t dy = static_cast<int32_t>(arg(regs, 2));
    const int32_t dw = static_cast<int32_t>(arg(regs, 3));
    const int32_t dh = static_cast<int32_t>(arg(regs, 4));
    const int32_t sx = static_cast<int32_t>(arg(regs, 5));
    const int32_t sy = static_cast<int32_t>(arg(regs, 6));
    const int32_t sw = static_cast<int32_t>(arg(regs, 7));
    const int32_t sh = static_cast<int32_t>(arg(regs, 8));
    const uint32_t bits = arg(regs, 9), bmi = arg(regs, 10);
    if (!bits || !bmi || !gptr(bmi, 40u)) return 0u;
    const uint32_t hdr_sz = rd32(bmi + 0u);
    const int32_t w = static_cast<int32_t>(rd32(bmi + 4u));
    const int32_t raw_h = static_cast<int32_t>(rd32(bmi + 8u));
    const bool top_down = raw_h < 0;
    const int64_t h64 = top_down ? -static_cast<int64_t>(raw_h) : static_cast<int64_t>(raw_h);
    const uint16_t raw_bpp = rd16(bmi + 14u);
    const uint16_t bpp = raw_bpp ? raw_bpp : 8u;
    if (w <= 0 || w > 4096 || h64 <= 0 || h64 > 4096) return 0u;
    if (bpp != 8u && bpp != 16u && bpp != 24u && bpp != 32u) return 0u;
    const uint32_t h = static_cast<uint32_t>(h64);
    const uint32_t pitch = ((static_cast<uint32_t>(w) * bpp + 31u) / 32u) * 4u;
    const uint64_t total = static_cast<uint64_t>(pitch) * h;
    if (total == 0 || total > _arena_size || total > 0xFFFFF000ull || !gptr(bits, static_cast<uint32_t>(total))) return 0u;

    GdiBitmap tmp{};
    tmp.bits_va = bits;
    tmp.width = static_cast<uint32_t>(w);
    tmp.height = h;
    tmp.bpp = bpp;
    tmp.pitch = pitch;
    tmp.top_down = top_down;
    const uint32_t pal_off = (hdr_sz >= 40u && hdr_sz <= 124u) ? hdr_sz : 40u;
    for (uint32_t i = 0; i < 256u; ++i) {
        if (bpp == 8u && gptr(bmi + pal_off + i * 4u, 4u)) {
            tmp.palette[i] = (static_cast<uint32_t>(rd8(bmi + pal_off + i * 4u + 2u)) << 16) |
                             (static_cast<uint32_t>(rd8(bmi + pal_off + i * 4u + 1u)) << 8) |
                             rd8(bmi + pal_off + i * 4u + 0u);
        } else {
            tmp.palette[i] = _gdi_palette[i];
        }
    }
    present_gdi_bitmap_stretch(tmp, dx, dy, dw > 0 ? dw : w, dh > 0 ? dh : static_cast<int32_t>(h),
                               sx, sy, sw > 0 ? sw : w, sh > 0 ? sh : static_cast<int32_t>(h));
    return h;
}

// ============================================================================
// Extended user32 & gdi32
// ============================================================================

uint32_t Win::u32_load_string_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hinst = arg(regs, 0);
    const uint32_t uid   = arg(regs, 1);
    const uint32_t buf   = arg(regs, 2);
    const uint32_t cap   = arg(regs, 3);
    const uint32_t block_id = (uid >> 4) + 1u;
    const uint32_t index = uid & 15u;
    uint32_t rsz = 0;
    const uint32_t va = find_pe_resource(hinst, 6u /* RT_STRING */, {}, block_id, {}, rsz);
    if (!va || !rsz) return 0u;
    uint32_t off = 0;
    for (uint32_t i = 0; i <= index && off + 2u <= rsz; ++i) {
        const uint16_t slen = rd16(va + off);
        off += 2u;
        if (i == index) {
            std::string s;
            for (uint16_t k = 0; k < slen && off + (k + 1u) * 2u <= rsz; ++k) {
                s.push_back(static_cast<char>(rd16(va + off + k * 2u) & 0xFFu));
            }
            if (!buf || !cap) return static_cast<uint32_t>(s.size());
            return write_cstr(buf, cap, s);
        }
        const uint32_t bytes = static_cast<uint32_t>(slen) * 2u;
        if (bytes > rsz - off) break;
        off += bytes;
    }
    return 0u;
}

uint32_t Win::u32_call_wndproc_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t proc = arg(regs, 0);
    const uint32_t args[4] = {arg(regs, 1), arg(regs, 2), arg(regs, 3), arg(regs, 4)};
    if (proc && proc != _def_wndproc_va) {
        invoke_callback(regs, proc, args, 4u);
        return 0u;
    }
    return 0u;
}

uint32_t Win::u32_set_prop_a(Machine&, abi::x86::VmRegs& regs) {
    constexpr size_t kMaxWndProps = 4096u;
    const uint32_t hwnd = arg(regs, 0);
    const uint32_t key_arg = arg(regs, 1);
    const uint32_t val = arg(regs, 2);
    const std::string key = key_arg < 0x10000u ? ("#" + std::to_string(key_arg)) : to_lower(read_cstr(key_arg));
    auto& pmap = _wnd_props[hwnd];
    const bool existed = pmap.find(key) != pmap.end();
    if (!existed && _wnd_props_count >= kMaxWndProps) return 0u;
    pmap[key] = val;
    if (!existed) ++_wnd_props_count;
    return 1u;
}

uint32_t Win::u32_get_prop_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0);
    const uint32_t key_arg = arg(regs, 1);
    const std::string key = key_arg < 0x10000u ? ("#" + std::to_string(key_arg)) : to_lower(read_cstr(key_arg));
    auto it = _wnd_props.find(hwnd);
    if (it == _wnd_props.end()) return 0u;
    auto vit = it->second.find(key);
    return vit != it->second.end() ? vit->second : 0u;
}

uint32_t Win::u32_remove_prop_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0);
    const uint32_t key_arg = arg(regs, 1);
    const std::string key = key_arg < 0x10000u ? ("#" + std::to_string(key_arg)) : to_lower(read_cstr(key_arg));
    auto it = _wnd_props.find(hwnd);
    if (it == _wnd_props.end()) return 0u;
    auto vit = it->second.find(key);
    if (vit == it->second.end()) return 0u;
    const uint32_t prev = vit->second;
    it->second.erase(vit);
    if (_wnd_props_count > 0) --_wnd_props_count;
    return prev;
}

uint32_t Win::u32_find_window_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t cls_va = arg(regs, 0), title_va = arg(regs, 1);
    const std::string want_cls = cls_va ? to_lower(read_cstr(cls_va)) : "";
    const std::string want_title = title_va ? to_lower(read_cstr(title_va)) : "";
    for (size_t i = 1; i < _handles.size(); ++i) {
        if (_handles[i].kind != HandleKind::kWindow || !_handles[i].wnd) continue;
        if (!want_cls.empty() && to_lower(_handles[i].wnd->class_name) != want_cls) continue;
        if (!want_title.empty() && to_lower(_handles[i].wnd->title) != want_title) continue;
        return static_cast<uint32_t>((i << 2) + 0x100u);
    }
    return 0u;
}

uint32_t Win::k32_ret_efail(Machine&, abi::x86::VmRegs&) {
    return 0x80004005u; // E_FAIL
}

uint32_t Win::sh_get_desktop_folder(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t out = arg(regs, 0);
    if (!out) return 0x80070057u;
    if (!_sh_folder_obj) {
        _sh_folder_obj = heap_alloc(8u, true);
        if (_sh_folder_obj) wr32(_sh_folder_obj, _vt_shfolder);
    }
    wr32(out, _sh_folder_obj);
    return _sh_folder_obj ? 0u : 0x8007000Eu;
}

uint32_t Win::sh_get_malloc(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t out = arg(regs, 0);
    if (!out) return 0x80070057u;
    if (!_sh_malloc_obj) {
        _sh_malloc_obj = heap_alloc(8u, true);
        if (_sh_malloc_obj) wr32(_sh_malloc_obj, _vt_shmalloc);
    }
    wr32(out, _sh_malloc_obj);
    return _sh_malloc_obj ? 0u : 0x8007000Eu;
}

uint32_t Win::sh_malloc_alloc(Machine&, abi::x86::VmRegs& regs) { return heap_alloc(arg(regs, 1), true); }
uint32_t Win::sh_malloc_realloc(Machine&, abi::x86::VmRegs& regs) { return heap_realloc(arg(regs, 1), arg(regs, 2), true); }
uint32_t Win::sh_malloc_free(Machine&, abi::x86::VmRegs& regs) { (void)heap_free(arg(regs, 1)); return 0u; }
uint32_t Win::sh_malloc_get_size(Machine&, abi::x86::VmRegs& regs) { return heap_size(arg(regs, 1)); }
uint32_t Win::sh_folder_enum(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t out = arg(regs, 3);
    if (!out) return 0x80070057u;
    if (!_sh_enum_obj) {
        _sh_enum_obj = heap_alloc(8u, true);
        if (_sh_enum_obj) wr32(_sh_enum_obj, _vt_shenum);
    }
    wr32(out, _sh_enum_obj);
    return _sh_enum_obj ? 0u : 0x8007000Eu;
}
uint32_t Win::sh_enum_next(Machine&, abi::x86::VmRegs& regs) {
    if (const uint32_t pf = arg(regs, 3)) wr32(pf, 0u);
    return 1u; // S_FALSE (end of enumeration)
}

uint32_t Win::ole_co_create_instance(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t ppv = arg(regs, 4);
    if (!ppv) return 0x80070057u;
    if (!_sh_link_obj) {
        _sh_link_obj = heap_alloc(8u, true);
        if (_sh_link_obj) wr32(_sh_link_obj, _vt_shlink);
    }
    wr32(ppv, _sh_link_obj);
    return _sh_link_obj ? 0u : 0x8007000Eu;
}

uint32_t Win::sh_link_qi(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t ppv = arg(regs, 2);
    if (!ppv) return 0x80070057u;
    if (!_sh_persist_obj) {
        _sh_persist_obj = heap_alloc(8u, true);
        if (_sh_persist_obj) wr32(_sh_persist_obj, _vt_shpersist);
    }
    wr32(ppv, _sh_persist_obj);
    return _sh_persist_obj ? 0u : 0x8007000Eu;
}

uint32_t Win::sh_persist_save(Machine&, abi::x86::VmRegs& regs) {
    const std::string wpath = read_wstr_ascii(arg(regs, 1));
    if (!wpath.empty()) {
        bool is_ro = false;
        const int fd = win_open(wpath, O_WRONLY | O_CREAT | O_TRUNC, 0644, true, &is_ro);
        if (fd < 0) {
            return is_ro ? 0x80070005u /* E_ACCESSDENIED */ : 0x80004005u /* E_FAIL */;
        }
        const char hdr[4] = {'L', 0, 0, 0};
        (void)::write(fd, hdr, sizeof(hdr));
        ::close(fd);
    }
    return 0u; // S_OK
}

uint32_t Win::u32_get_window_text_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0);
    for (const DialogState& d : _dlg_stack) {
        if (d.hdlg == hwnd) return write_cstr(arg(regs, 1), arg(regs, 2), d.title);
        for (const DlgCtrl& c : d.ctrls) {
            if (c.hwnd == hwnd) return write_cstr(arg(regs, 1), arg(regs, 2), c.text);
        }
    }
    HandleObj* h = get_handle(hwnd, HandleKind::kWindow);
    if (!h || !h->wnd) return 0u;
    return write_cstr(arg(regs, 1), arg(regs, 2), h->wnd->title);
}

uint32_t Win::u32_set_window_text_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0);
    const std::string txt = read_cstr(arg(regs, 1));
    bool hit_dlg = false;
    for (DialogState& d : _dlg_stack) {
        if (d.hdlg == hwnd) { d.title = txt; d.dirty = true; hit_dlg = true; }
        for (DlgCtrl& c : d.ctrls) {
            if (c.hwnd == hwnd) { c.text = txt; d.dirty = true; hit_dlg = true; }
        }
    }
    if (hit_dlg) maybe_render_active_dialog(false);
    HandleObj* h = get_handle(hwnd, HandleKind::kWindow);
    if (!h || !h->wnd) return 0u;
    h->wnd->title = txt;
    return 1u;
}

uint32_t Win::u32_is_window(Machine&, abi::x86::VmRegs& regs) {
    return get_handle(arg(regs, 0), HandleKind::kWindow) ? 1u : 0u;
}

uint32_t Win::u32_is_window_visible(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 0), HandleKind::kWindow);
    return (h && h->wnd && h->wnd->visible) ? 1u : 0u;
}

uint32_t Win::u32_get_class_info_a(Machine&, abi::x86::VmRegs& regs) {
    const std::string name = to_lower(read_cstr(arg(regs, 1)));
    const uint32_t out = arg(regs, 2);
    auto it = _classes.find(name);
    if (it == _classes.end()) return 0u;
    if (out) {
        if (uint8_t* p = gptr(out, 40u)) memset(p, 0, 40u);
        wr32(out + 0u, it->second.style);
        wr32(out + 4u, it->second.wndproc);
        wr32(out + 16u, it->second.hinstance);
        wr32(out + 28u, it->second.hbrush);
    }
    return 1u;
}

uint32_t Win::u32_get_class_name_a(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* h = get_handle(arg(regs, 0), HandleKind::kWindow);
    if (!h || !h->wnd) return 0u;
    return write_cstr(arg(regs, 1), arg(regs, 2), h->wnd->class_name);
}

uint32_t Win::u32_get_window_thread_pid(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t ppid = arg(regs, 1);
    if (ppid) wr32(ppid, 1000u);
    return 1001u;
}

uint32_t Win::u32_set_rect(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t rc = arg(regs, 0);
    if (!rc) return 0u;
    wr32(rc + 0u, arg(regs, 1));
    wr32(rc + 4u, arg(regs, 2));
    wr32(rc + 8u, arg(regs, 3));
    wr32(rc + 12u, arg(regs, 4));
    return 1u;
}

uint32_t Win::u32_offset_rect(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t rc = arg(regs, 0);
    const int32_t dx = static_cast<int32_t>(arg(regs, 1));
    const int32_t dy = static_cast<int32_t>(arg(regs, 2));
    if (!rc) return 0u;
    wr32(rc + 0u, static_cast<uint32_t>(static_cast<int32_t>(rd32(rc + 0u)) + dx));
    wr32(rc + 4u, static_cast<uint32_t>(static_cast<int32_t>(rd32(rc + 4u)) + dy));
    wr32(rc + 8u, static_cast<uint32_t>(static_cast<int32_t>(rd32(rc + 8u)) + dx));
    wr32(rc + 12u, static_cast<uint32_t>(static_cast<int32_t>(rd32(rc + 12u)) + dy));
    return 1u;
}

uint32_t Win::u32_pt_in_rect(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t rc = arg(regs, 0);
    const int32_t x = static_cast<int32_t>(arg(regs, 1));
    const int32_t y = static_cast<int32_t>(arg(regs, 2));
    if (!rc) return 0u;
    const int32_t l = static_cast<int32_t>(rd32(rc + 0u));
    const int32_t t = static_cast<int32_t>(rd32(rc + 4u));
    const int32_t r = static_cast<int32_t>(rd32(rc + 8u));
    const int32_t b = static_cast<int32_t>(rd32(rc + 12u));
    return (x >= l && x < r && y >= t && y < b) ? 1u : 0u;
}

uint32_t Win::u32_intersect_rect(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t dst = arg(regs, 0), r1 = arg(regs, 1), r2 = arg(regs, 2);
    if (!dst || !r1 || !r2) return 0u;
    const int32_t l = static_cast<int32_t>(rd32(r1 + 0u)) > static_cast<int32_t>(rd32(r2 + 0u)) ? static_cast<int32_t>(rd32(r1 + 0u)) : static_cast<int32_t>(rd32(r2 + 0u));
    const int32_t t = static_cast<int32_t>(rd32(r1 + 4u)) > static_cast<int32_t>(rd32(r2 + 4u)) ? static_cast<int32_t>(rd32(r1 + 4u)) : static_cast<int32_t>(rd32(r2 + 4u));
    const int32_t r = static_cast<int32_t>(rd32(r1 + 8u)) < static_cast<int32_t>(rd32(r2 + 8u)) ? static_cast<int32_t>(rd32(r1 + 8u)) : static_cast<int32_t>(rd32(r2 + 8u));
    const int32_t b = static_cast<int32_t>(rd32(r1 + 12u)) < static_cast<int32_t>(rd32(r2 + 12u)) ? static_cast<int32_t>(rd32(r1 + 12u)) : static_cast<int32_t>(rd32(r2 + 12u));
    if (l >= r || t >= b) {
        wr32(dst + 0u, 0); wr32(dst + 4u, 0); wr32(dst + 8u, 0); wr32(dst + 12u, 0);
        return 0u;
    }
    wr32(dst + 0u, static_cast<uint32_t>(l)); wr32(dst + 4u, static_cast<uint32_t>(t));
    wr32(dst + 8u, static_cast<uint32_t>(r)); wr32(dst + 12u, static_cast<uint32_t>(b));
    return 1u;
}

uint32_t Win::u32_client_screen(Machine&, abi::x86::VmRegs&) { return 1u; }
uint32_t Win::u32_get_sys_color(Machine&, abi::x86::VmRegs&) { return 0x00C0C0C0u; }
uint32_t Win::u32_set_timer(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0);
    uint32_t id = arg(regs, 1);
    uint32_t elapse = arg(regs, 2);
    const uint32_t proc = arg(regs, 3);
    if (elapse < 10u) elapse = 10u;
    if (id == 0) id = _next_timer_id++;
    const uint32_t now = tick_ms();
    for (WinTimer& t : _timers) {
        if (t.hwnd == hwnd && t.id == id) {
            t.interval_ms = elapse;
            t.next_fire_ms = now + elapse;
            t.timer_proc = proc;
            return id;
        }
    }
    if (_timers.size() >= 256u) return 0u;
    _timers.push_back({hwnd, id, elapse, now + elapse, proc});
    return id;
}
uint32_t Win::u32_kill_timer(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0), id = arg(regs, 1);
    for (size_t i = 0; i < _timers.size(); ++i) {
        if (_timers[i].hwnd == hwnd && _timers[i].id == id) {
            _timers.erase(_timers.begin() + static_cast<ptrdiff_t>(i));
            return 1u;
        }
    }
    return 0u;
}
uint32_t Win::u32_get_focus(Machine&, abi::x86::VmRegs&) { return _main_hwnd; }

uint32_t Win::gdi_create_palette(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t lp = arg(regs, 0);
    if (lp) {
        const uint16_t count = rd16(lp + 2u);
        const uint32_t n = count > 256u ? 256u : count;
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t r = rd8(lp + 4u + i * 4u + 0u);
            const uint32_t g = rd8(lp + 4u + i * 4u + 1u);
            const uint32_t b = rd8(lp + 4u + i * 4u + 2u);
            _gdi_palette[i] = (r << 16) | (g << 8) | b;
        }
    }
    HandleObj obj; obj.kind = HandleKind::kPalette;
    return alloc_handle(std::move(obj));
}

uint32_t Win::gdi_create_rect_rgn(Machine&, abi::x86::VmRegs&) {
    HandleObj obj; obj.kind = HandleKind::kRegion;
    return alloc_handle(std::move(obj));
}

uint32_t Win::gdi_get_text_extent_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t len = arg(regs, 2);
    const uint32_t out = arg(regs, 3);
    if (out) { wr32(out + 0u, len * 8u); wr32(out + 4u, 14u); }
    return 1u;
}

uint32_t Win::gdi_get_text_metrics_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t out = arg(regs, 1);
    if (uint8_t* p = gptr(out, 56u)) memset(p, 0, 56u);
    if (out) { wr32(out + 0u, 14u); wr32(out + 4u, 11u); wr32(out + 8u, 3u); wr32(out + 20u, 8u); wr32(out + 24u, 12u); }
    return 1u;
}

uint32_t Win::gdi_get_object_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t n = arg(regs, 1), buf = arg(regs, 2);
    if (buf && n) if (uint8_t* p = gptr(buf, n)) memset(p, 0, n);
    return n;
}

uint32_t Win::gdi_create_font(Machine&, abi::x86::VmRegs&) {
    HandleObj obj; obj.kind = HandleKind::kFont;
    return alloc_handle(std::move(obj));
}

uint32_t Win::gdi_create_compat_bitmap(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hdc = arg(regs, 0);
    const int32_t w = static_cast<int32_t>(arg(regs, 1));
    const int32_t h = static_cast<int32_t>(arg(regs, 2));
    if (w <= 0 || w > 4096 || h <= 0 || h > 4096) return 0u;

    uint32_t bpp = _dd_bpp;
    const uint32_t* pal_src = _gdi_palette;
    if (HandleObj* dc = get_handle(hdc, HandleKind::kDc); dc && dc->aux1) {
        if (HandleObj* bh = get_handle(dc->aux1, HandleKind::kBitmap); bh && bh->dib) {
            bpp = bh->dib->bpp;
            pal_src = bh->dib->palette;
        }
    }
    if (bpp != 8u && bpp != 16u && bpp != 24u && bpp != 32u) bpp = 32u;
    const uint32_t pitch = ((static_cast<uint32_t>(w) * bpp + 31u) / 32u) * 4u;
    const uint64_t total = static_cast<uint64_t>(pitch) * static_cast<uint32_t>(h);
    if (total == 0 || total > _arena_size || total > 0xFFFFF000ull) return 0u;
    const uint32_t bits = vm_alloc(0, static_cast<uint32_t>(total), 4096u);
    if (!bits) return 0u;

    auto dib = std::make_unique<GdiBitmap>();
    dib->bits_va = bits;
    dib->width = static_cast<uint32_t>(w);
    dib->height = static_cast<uint32_t>(h);
    dib->bpp = bpp;
    dib->pitch = pitch;
    dib->top_down = true;
    memcpy(dib->palette, pal_src, sizeof(dib->palette));

    HandleObj obj;
    obj.kind = HandleKind::kBitmap;
    obj.aux0 = bits;
    obj.aux1 = static_cast<uint32_t>(w);
    obj.aux2 = static_cast<uint32_t>(h);
    obj.dib = std::move(dib);
    const uint32_t bh = alloc_handle(std::move(obj));
    if (!bh) {
        (void)vm_free(bits);
        return 0u;
    }
    return bh;
}

uint32_t Win::gdi_create_di_bitmap(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t bmih = arg(regs, 1);
    const uint32_t fdw_init = arg(regs, 2);
    const uint32_t init_bits = arg(regs, 3);
    const uint32_t bmi = arg(regs, 4);
    if (!bmih || !gptr(bmih, 40u)) return 0u;
    const int32_t w = static_cast<int32_t>(rd32(bmih + 4u));
    const int32_t raw_h = static_cast<int32_t>(rd32(bmih + 8u));
    const bool top_down = raw_h < 0;
    const int64_t h64 = top_down ? -static_cast<int64_t>(raw_h) : static_cast<int64_t>(raw_h);
    const uint16_t raw_bpp = rd16(bmih + 14u);
    const uint16_t bpp = raw_bpp ? raw_bpp : 8u;
    if (w <= 0 || w > 4096 || h64 <= 0 || h64 > 4096) return 0u;
    if (bpp != 8u && bpp != 16u && bpp != 24u && bpp != 32u) return 0u;
    const uint32_t h = static_cast<uint32_t>(h64);
    const uint32_t pitch = ((static_cast<uint32_t>(w) * bpp + 31u) / 32u) * 4u;
    const uint64_t total = static_cast<uint64_t>(pitch) * h;
    if (total == 0 || total > _arena_size || total > 0xFFFFF000ull) return 0u;
    const uint32_t bits = vm_alloc(0, static_cast<uint32_t>(total), 4096u);
    if (!bits) return 0u;

    if ((fdw_init & 4u /* CBM_INIT */) && init_bits) {
        const uint8_t* src = gptr(init_bits, static_cast<uint32_t>(total));
        uint8_t* dst = gptr(bits, static_cast<uint32_t>(total));
        if (src && dst) memcpy(dst, src, static_cast<size_t>(total));
    }

    auto dib = std::make_unique<GdiBitmap>();
    dib->bits_va = bits;
    dib->width = static_cast<uint32_t>(w);
    dib->height = h;
    dib->bpp = bpp;
    dib->pitch = pitch;
    dib->top_down = top_down;
    const uint32_t pal_bmi = bmi ? bmi : bmih;
    const uint32_t hdr_sz = rd32(pal_bmi + 0u);
    const uint32_t pal_off = (hdr_sz >= 40u && hdr_sz <= 124u) ? hdr_sz : 40u;
    for (uint32_t i = 0; i < 256u; ++i) {
        if (bpp == 8u && gptr(pal_bmi + pal_off + i * 4u, 4u)) {
            dib->palette[i] = (static_cast<uint32_t>(rd8(pal_bmi + pal_off + i * 4u + 2u)) << 16) |
                              (static_cast<uint32_t>(rd8(pal_bmi + pal_off + i * 4u + 1u)) << 8) |
                              rd8(pal_bmi + pal_off + i * 4u + 0u);
        } else {
            dib->palette[i] = _gdi_palette[i];
        }
    }

    HandleObj obj;
    obj.kind = HandleKind::kBitmap;
    obj.aux0 = bits;
    obj.aux1 = static_cast<uint32_t>(w);
    obj.aux2 = h;
    obj.dib = std::move(dib);
    const uint32_t bh = alloc_handle(std::move(obj));
    if (!bh) {
        (void)vm_free(bits);
        return 0u;
    }
    return bh;
}

} // namespace vrtl
