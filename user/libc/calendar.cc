// UTC calendar conversion and C locale time formatting
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/time.h"

namespace {

bool leap_year(int64_t year) {
    return year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
}

struct Formatter {
    char* out;
    size_t remaining; // Excludes the terminating NUL.
    const tm& t;

    bool put(char c) {
        if (!remaining) return false;
        *out++ = c;
        --remaining;
        return true;
    }

    bool text(const char* str, size_t limit = SIZE_MAX) {
        while (limit && *str) {
            if (!put(*str++)) return false;
            --limit;
        }
        return true;
    }

    // Keep a single copy of the digit loop across all numeric conversions.
    [[gnu::noinline]] bool number(int64_t value, int width = 2, char pad = '0') {
        // Even the largest representable tm_year + 1900 fits in a uint32_t.
        uint32_t n = static_cast<uint32_t>(value < 0 ? -value : value);
        char digits[10];
        int count = 0;
        do {
            digits[count++] = static_cast<char>('0' + n % 10);
            n /= 10;
        } while (n);
        if (value < 0 && !put('-')) return false;
        while (width-- > count) {
            if (!put(pad)) return false;
        }
        while (count) {
            if (!put(digits[--count])) return false;
        }
        return true;
    }

    bool conversion(char c) {
        static constexpr char weekdays[][10] = {
            "Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday"
        };
        static constexpr char months[][10] = {
            "January", "February", "March", "April", "May", "June",
            "July", "August", "September", "October", "November", "December"
        };
        const int64_t year = static_cast<int64_t>(t.tm_year) + 1900;
        const int iso_day = t.tm_wday == 0 ? 7 : t.tm_wday;
        switch (c) {
            case '%': return put('%');
            case 'n': return put('\n');
            case 't': return put('\t');
            case 'a': case 'A':
                return t.tm_wday >= 0 && t.tm_wday < 7 && text(weekdays[t.tm_wday], c == 'a' ? 3 : 10);
            case 'b': case 'B': case 'h':
                return t.tm_mon >= 0 && t.tm_mon < 12 && text(months[t.tm_mon], c == 'B' ? 10 : 3);
            case 'c': return format("%a %b %e %T %Y");
            case 'C': return number((year < 0 ? year - 99 : year) / 100);
            case 'd': return number(t.tm_mday);
            case 'D': case 'x': return format("%m/%d/%y");
            case 'e': return number(t.tm_mday, 2, ' ');
            case 'F': return format("%Y-%m-%d");
            case 'H': return number(t.tm_hour);
            case 'I': return number(t.tm_hour % 12 ? t.tm_hour % 12 : 12);
            case 'j': return number(t.tm_yday + 1, 3);
            case 'm': return number(t.tm_mon + 1);
            case 'M': return number(t.tm_min);
            case 'p': return text(t.tm_hour < 12 ? "AM" : "PM");
            case 'r': return format("%I:%M:%S %p");
            case 'R': return format("%H:%M");
            case 'S': return number(t.tm_sec);
            case 'T': case 'X': return format("%H:%M:%S");
            case 'u': return number(iso_day, 1);
            case 'U': return number((t.tm_yday + 7 - t.tm_wday) / 7);
            case 'w': return number(t.tm_wday, 1);
            case 'W': return number((t.tm_yday + 8 - iso_day) / 7);
            case 'g': case 'G': case 'V': {
                // Each ISO week belongs to the year containing its Thursday.
                int thursday = t.tm_yday + 4 - iso_day;
                int64_t iso_year = year;
                if (thursday < 0) {
                    --iso_year;
                    thursday += 365 + leap_year(iso_year);
                } else if (thursday >= 365 + leap_year(year)) {
                    ++iso_year;
                    thursday -= 365 + leap_year(year);
                }
                if (c == 'V') return number(1 + thursday / 7);
                if (c == 'G') return number(iso_year, 4);
                return number((iso_year % 100 + 100) % 100);
            }
            case 'y': return number((year % 100 + 100) % 100);
            case 'Y': return number(year, 4);
            case 'z': return text("+0000");
            case 'Z': return text("UTC");
            default: return false;
        }
    }

    bool format(const char* fmt) {
        while (*fmt) {
            if (*fmt != '%') {
                if (!put(*fmt++)) return false;
                continue;
            }
            ++fmt;
            // The C locale has no alternative era or numeral representation.
            if (*fmt == 'E' || *fmt == 'O') ++fmt;
            if (!*fmt || !conversion(*fmt++)) return false;
        }
        return true;
    }
};

} // namespace

extern "C" {

struct tm* gmtime_r(const time_t* timep, struct tm* result) {
    if (!timep || !result) return nullptr;
    const int64_t t = *timep;
    int64_t days = t / 86400;
    int rem = static_cast<int>(t % 86400);
    if (rem < 0) { rem += 86400; --days; }

    // Gregorian 400-year cycles start in March so the leap day comes last.
    const int64_t z = days + 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = static_cast<unsigned>(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    const unsigned d = doy - (153 * mp + 2) / 5 + 1;
    const unsigned m = mp < 10 ? mp + 3 : mp - 9;
    const int64_t year = era * 400 + yoe + (m <= 2);
    if (year - 1900 < INT32_MIN || year - 1900 > INT32_MAX) return nullptr;

    result->tm_hour = rem / 3600;
    result->tm_min  = (rem % 3600) / 60;
    result->tm_sec  = rem % 60;
    result->tm_wday = static_cast<int>((days + 4) % 7);
    if (result->tm_wday < 0) result->tm_wday += 7;
    result->tm_year = static_cast<int>(year - 1900);
    result->tm_mon  = static_cast<int>(m - 1);
    result->tm_mday = static_cast<int>(d);
    // January 1 is day 306 of the March-based year.
    result->tm_yday = static_cast<int>(doy) + (m <= 2 ? -306 : 59 + leap_year(year));
    result->tm_isdst = 0;
    result->tm_gmtoff = 0;
    result->tm_zone = "UTC";
    return result;
}

struct tm* gmtime(const time_t* timep) {
    static struct tm buf;
    return gmtime_r(timep, &buf);
}

struct tm* localtime(const time_t* timep) { return gmtime(timep); }
struct tm* localtime_r(const time_t* timep, struct tm* result) { return gmtime_r(timep, result); }

size_t strftime(char* s, size_t max, const char* format, const struct tm* tm) {
    if (!s || max == 0 || !format || !tm) return 0;
    Formatter writer{s, max - 1, *tm};
    if (!writer.format(format)) {
        *s = '\0';
        return 0;
    }
    *writer.out = '\0';
    return writer.out - s;
}

} // extern "C"
