// Minimal growable array for trivially copyable element types
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/fmt.h"
#include "usr/usr.h"
#include <stddef.h>
#include <stdint.h>

namespace usr {

// No exceptions: failed growth sets a sticky error flag and drops the element.
template <class T> class Vec {
public:
    constexpr Vec() = default;
    Vec(const Vec&) = delete;
    Vec& operator=(const Vec&) = delete;
    Vec(Vec&& o) noexcept : p_(o.p_), n_(o.n_), cap_(o.cap_), err_(o.err_) { o.p_ = nullptr, o.n_ = o.cap_ = 0; }
    Vec& operator=(Vec&& o) noexcept {
        if (this != &o) {
            reset();
            p_ = o.p_, n_ = o.n_, cap_ = o.cap_, err_ = o.err_;
            o.p_ = nullptr, o.n_ = o.cap_ = 0;
        }
        return *this;
    }
    ~Vec() { usr::free(p_); }

    size_t capacity_for(size_t n) const {
        if (n <= cap_) return cap_;
        if (n > (SIZE_MAX / sizeof(T)) / 2u) return 0;
        size_t c = cap_ ? cap_ : 8;
        while (c < n) c *= 2;
        return c;
    }
    bool reserve(size_t n) {
        if (n <= cap_) return true;
        const size_t c = capacity_for(n);
        if (c == 0) return !(err_ = true);
        auto* q = static_cast<T*>(malloc(c * sizeof(T)));
        if (!q) return !(err_ = true);
        const T* const s = p_;
        for (size_t i = 0, e = n_; i < e; ++i) q[i] = s[i];
        usr::free(p_);
        p_ = q, cap_ = c;
        return true;
    }
    bool push(const T& v) {
        if (n_ == cap_ && !reserve(n_ + 1)) return false;
        p_[n_++] = v;
        return true;
    }
    // Grows with value-initialized elements or shrinks.
    bool resize(size_t n) {
        if (!reserve(n)) return false;
        if (n > n_) {
            if constexpr (__is_trivial(T)) {
                __builtin_memset(static_cast<void*>(p_ + n_), 0, (n - n_) * sizeof(T));
            } else {
                for (size_t i = n_; i < n; ++i) p_[i] = T{};
            }
        }
        n_ = n;
        return true;
    }
    bool append(const T* v, size_t n) {
        if (!reserve(n_ + n)) return false;
        if (n) {
            T* const d = p_ + n_;
            if constexpr (__is_trivially_copyable(T)) {
                __builtin_memcpy(d, v, n * sizeof(T));
            } else {
                for (size_t i = 0; i < n; ++i) d[i] = v[i];
            }
            n_ += n;
        }
        return true;
    }
    bool copy_from(const Vec& o) {
        clear();
        return append(o.p_, o.n_);
    }
    [[gnu::format(printf, 2, 3)]] bool fmt(const char* pattern, ...) {
        static_assert(sizeof(T) == 1, "Vec::fmt requires byte-sized element type");
        va_list ap;
        va_start(ap, pattern);
        abi::vformat([this](const char* s, size_t n) { (void)append(reinterpret_cast<const T*>(s), n); }, pattern, ap);
        va_end(ap);
        return !err_;
    }

    void clear() { n_ = 0; }
    void swap(Vec& o) noexcept {
        T* tp = p_; p_ = o.p_; o.p_ = tp;
        size_t tn = n_; n_ = o.n_; o.n_ = tn;
        size_t tc = cap_; cap_ = o.cap_; o.cap_ = tc;
        bool te = err_; err_ = o.err_; o.err_ = te;
    }
    void pop() { if (n_) --n_; }
    void reset() {
        usr::free(p_);
        p_ = nullptr, n_ = cap_ = 0, err_ = false;
    }

    size_t size() const { return n_; }
    size_t capacity() const { return cap_; }
    bool empty() const { return !n_; }
    bool failed() const { return err_; }
    T* data() { return p_; }
    const T* data() const { return p_; }
    T& operator[](size_t i) { return p_[i]; }
    const T& operator[](size_t i) const { return p_[i]; }
    T& back() { return p_[n_ - 1]; }
    const T& back() const { return p_[n_ - 1]; }
    T* begin() { return p_; }
    T* end() { return p_ + n_; }
    const T* begin() const { return p_; }
    const T* end() const { return p_ + n_; }

private:
    T* p_ = nullptr;
    size_t n_ = 0, cap_ = 0;
    bool err_ = false;
};

} // namespace usr
