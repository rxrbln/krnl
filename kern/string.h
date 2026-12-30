// Minimal freestanding dynamic string class for kernel formatting
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

#include "abi/fmt.h"
#include "pmm.h"

namespace kern {

using abi::vformat;

// Freestanding dynamic string with 64-byte Small String Optimization (SSO)
// and automatic page-backed heap growth via kern::Pmm.
class String {
public:
    static constexpr size_t kSsoCap = 64;

    static void set_allocator(Pmm* pmm, uintptr_t phys_direct_base = 0) {
        pmm_ = pmm;
        phys_direct_base_ = phys_direct_base;
    }

    static uintptr_t phys_direct_base() { return phys_direct_base_; }

    String() {
        sso_[0] = '\0';
        data_ = sso_;
        len_ = 0;
        cap_ = kSsoCap;
        heap_pa_ = 0;
        heap_pages_ = 0;
    }

    explicit String(const char* s) : String() {
        if (s) append(s);
    }

    String(const char* s, size_t n) : String() {
        if (s && n > 0) append(s, n);
    }

    String(const String& other) : String() {
        if (other.len_ > 0) append(other.data_, other.len_);
    }

    String(String&& other) noexcept : String() {
        move_from(other);
    }

    ~String() {
        release_heap();
    }

    String& operator=(const String& other) {
        if (this != &other) {
            clear();
            if (other.len_ > 0) append(other.data_, other.len_);
        }
        return *this;
    }

    String& operator=(String&& other) noexcept {
        if (this != &other) {
            release_heap();
            move_from(other);
        }
        return *this;
    }

    const char* c_str() const { return data_; }
    const char* data() const { return data_; }
    char* data() { return data_; }
    size_t size() const { return len_; }
    size_t length() const { return len_; }
    size_t capacity() const { return cap_; }
    bool empty() const { return len_ == 0; }
    char operator[](size_t i) const { return data_[i]; }
    char& operator[](size_t i) { return data_[i]; }

    void clear() {
        len_ = 0;
        data_[0] = '\0';
    }

    void reset() {
        release_heap();
        data_ = sso_;
        sso_[0] = '\0';
        len_ = 0;
        cap_ = kSsoCap;
    }

    void set_size(size_t n) {
        if (n >= cap_) n = cap_ - 1;
        len_ = n;
        data_[len_] = '\0';
    }

    bool assign(const char* s, size_t n) {
        clear();
        if (!s || n == 0) return true;
        if (!reserve(n)) return false;
        for (size_t i = 0; i < n; ++i) data_[i] = s[i];
        len_ = n;
        data_[len_] = '\0';
        return true;
    }

    bool reserve(size_t needed_chars) {
        if (needed_chars >= (~static_cast<size_t>(0)) - Pmm::kPageSize) return false;
        const size_t req = needed_chars + 1; // +1 for NUL terminator
        if (req <= cap_) return true;
        if (!pmm_) return false;

        // Grow geometrically (at least 1 page), guarding against size_t wraparound.
        size_t new_bytes = (cap_ < Pmm::kPageSize) ? Pmm::kPageSize
                         : (cap_ > (~static_cast<size_t>(0)) / 2u ? req : (cap_ * 2u));
        while (new_bytes < req) {
            if (new_bytes > (~static_cast<size_t>(0)) / 2u) {
                new_bytes = req;
                break;
            }
            new_bytes *= 2u;
        }
        if (new_bytes > (~static_cast<size_t>(0)) - (Pmm::kPageSize - 1u)) return false;
        const size_t new_pages = (new_bytes + Pmm::kPageSize - 1) / Pmm::kPageSize;

        const hal::PhysAddr new_pa = pmm_->alloc_contiguous(new_pages);
        if (new_pa == 0) return false;
#if __SIZEOF_POINTER__ == 4
        if (new_pa + static_cast<uint64_t>(new_pages) * Pmm::kPageSize > 0xFFFFFFFFULL) {
            pmm_->free_contiguous(new_pa, new_pages);
            return false;
        }
#endif
        char* new_buf = reinterpret_cast<char*>(phys_direct_base_ + static_cast<uintptr_t>(new_pa));
        for (size_t i = 0; i < len_; ++i) new_buf[i] = data_[i];
        new_buf[len_] = '\0';

        release_heap();
        data_ = new_buf;
        cap_ = new_pages * Pmm::kPageSize;
        heap_pa_ = new_pa;
        heap_pages_ = new_pages;
        return true;
    }

    void push_back(char c) {
        if (!reserve(len_ + 1)) return;
        data_[len_++] = c;
        data_[len_] = '\0';
    }

    void append(const char* s, size_t n) {
        if (!s || n == 0) return;
        if (!reserve(len_ + n)) {
            if (len_ + 1 >= cap_) return;
            n = cap_ - 1 - len_;
        }
        for (size_t i = 0; i < n; ++i) data_[len_ + i] = s[i];
        len_ += n;
        data_[len_] = '\0';
    }

    void append(const char* s) {
        if (!s) return;
        size_t n = 0;
        while (s[n] != '\0') ++n;
        append(s, n);
    }

    void append(const String& other) {
        append(other.data_, other.len_);
    }

    String& operator+=(char c) { push_back(c); return *this; }
    String& operator+=(const char* s) { append(s); return *this; }
    String& operator+=(const String& other) { append(other); return *this; }

    void append_uint(uint64_t v, size_t min_width = 0, char pad = ' ') {
        char tmp[24];
        size_t n = 0;
        if (v == 0) {
            tmp[n++] = '0';
        } else {
            // Avoid __udivdi3/__umoddi3 on 32-bit freestanding targets.
            while (v > 0xFFFFFFFFULL) {
                uint64_t q = 0;
                uint32_t rem = 0;
                for (int bit = 63; bit >= 0; --bit) {
                    rem = (rem << 1) | static_cast<uint32_t>((v >> bit) & 1u);
                    if (rem >= 10u) {
                        rem -= 10u;
                        q |= (1ULL << bit);
                    }
                }
                tmp[n++] = static_cast<char>('0' + rem);
                v = q;
            }
            uint32_t v32 = static_cast<uint32_t>(v);
            while (v32 > 0) {
                tmp[n++] = static_cast<char>('0' + (v32 % 10u));
                v32 /= 10u;
            }
            for (size_t i = 0; i < n / 2; ++i) {
                const char t = tmp[i];
                tmp[i] = tmp[n - 1 - i];
                tmp[n - 1 - i] = t;
            }
        }
        while (n < min_width) { push_back(pad); --min_width; }
        append(tmp, n);
    }

    void append_int(int64_t v, size_t min_width = 0, char pad = ' ') {
        if (v < 0) {
            push_back('-');
            if (min_width > 0) --min_width;
            append_uint(static_cast<uint64_t>(-(v + 1)) + 1u, min_width, pad);
        } else {
            append_uint(static_cast<uint64_t>(v), min_width, pad);
        }
    }

    void append_hex(uint64_t v, bool with_prefix = true, size_t min_width = 0, char pad = '0') {
        static constexpr char kHex[] = "0123456789abcdef";
        if (with_prefix) append("0x", 2);
        char tmp[16];
        size_t n = 0;
        bool started = false;
        for (int s = 60; s >= 0; s -= 4) {
            const uint32_t d = static_cast<uint32_t>((v >> s) & 0xFu);
            if (d != 0 || started || s == 0) {
                tmp[n++] = kHex[d];
                started = true;
            }
        }
        while (n < min_width) { push_back(pad); --min_width; }
        append(tmp, n);
    }

    // Minimal printf-style formatter delegating to kern::vformat.
    [[gnu::format(printf, 2, 3)]] void fmt(const char* pattern, ...) {
        if (!pattern) return;
        va_list ap;
        va_start(ap, pattern);
        vformat([this](const char* s, size_t n) { append(s, n); }, pattern, ap);
        va_end(ap);
    }

private:
    void release_heap() {
        if (heap_pa_ != 0 && heap_pages_ != 0 && pmm_) {
            pmm_->free_contiguous(heap_pa_, heap_pages_);
        }
        heap_pa_ = 0;
        heap_pages_ = 0;
    }

    void move_from(String& other) {
        if (other.heap_pa_ != 0) {
            data_ = other.data_;
            len_ = other.len_;
            cap_ = other.cap_;
            heap_pa_ = other.heap_pa_;
            heap_pages_ = other.heap_pages_;
            other.data_ = other.sso_;
            other.sso_[0] = '\0';
            other.len_ = 0;
            other.cap_ = kSsoCap;
            other.heap_pa_ = 0;
            other.heap_pages_ = 0;
        } else {
            for (size_t i = 0; i <= other.len_; ++i) sso_[i] = other.sso_[i];
            data_ = sso_;
            len_ = other.len_;
            cap_ = kSsoCap;
            heap_pa_ = 0;
            heap_pages_ = 0;
            other.len_ = 0;
            other.sso_[0] = '\0';
        }
    }

    static inline Pmm* pmm_ = nullptr;
    static inline uintptr_t phys_direct_base_ = 0;

    char sso_[kSsoCap];
    char* data_;
    size_t len_;
    size_t cap_;
    hal::PhysAddr heap_pa_;
    size_t heap_pages_;
};

} // namespace kern
