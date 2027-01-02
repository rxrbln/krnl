// Opus range decoder: entropy coded symbols from the front, raw bits from the back of a frame (RFC 6716, section 4.1)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace media::opus {

inline int ilog(uint32_t v) { return v ? 32 - __builtin_clz(v) : 0; }

class RangeDecoder {
public:
    RangeDecoder(const uint8_t* data, size_t size) : data_(data), size_(size) {
        last_ = front_byte();
        range_ = 128;
        value_ = 127 - (last_ >> 1);
        normalize();
    }

    // Cumulative frequency of the next symbol out of a total; update() has to follow.
    uint32_t decode(uint32_t total) {
        scale_ = range_ / total;
        return total - std::min(value_ / scale_ + 1, total);
    }
    uint32_t decode_bin(unsigned bits) {
        scale_ = range_ >> bits;
        return (1u << bits) - std::min(value_ / scale_ + 1, 1u << bits);
    }
    void update(uint32_t low, uint32_t high, uint32_t total) {
        const uint32_t s = scale_ * (total - high);
        value_ -= s;
        range_ = low ? scale_ * (high - low) : range_ - s;
        normalize();
    }

    // A flag that is set with a probability of 1 / (1 << logp)
    bool bit_logp(unsigned logp) {
        const uint32_t s = range_ >> logp;
        const bool set = value_ < s;
        if (set) range_ = s;
        else value_ -= s, range_ -= s;
        normalize();
        return set;
    }

    // A symbol of a table of inverse cumulative frequencies that ends with 0
    int icdf(const uint8_t* table, unsigned bits) {
        const uint32_t r = range_ >> bits;
        uint32_t above, s = range_;
        int symbol = -1;
        do above = s, s = r * table[++symbol]; while (value_ < s);
        value_ -= s;
        range_ = above - s;
        normalize();
        return symbol;
    }

    // An equally distributed number below total (> 1)
    uint32_t uint(uint32_t total) {
        const uint32_t top = total - 1;
        const int bits = ilog(top);
        if (bits <= 8) {
            const uint32_t v = decode(total);
            update(v, v + 1, total);
            return v;
        }
        const unsigned low = unsigned(bits - 8);
        const uint32_t n = (top >> low) + 1, high = decode(n);
        update(high, high + 1, n);
        return std::min(high << low | raw(low), top);
    }

    uint32_t raw(unsigned bits) {
        while (window_bits_ < bits) {
            const uint64_t b = back_ < size_ ? data_[size_ - ++back_] : 0;
            window_ |= b << window_bits_;
            window_bits_ += 8;
        }
        const uint32_t v = uint32_t(window_ & ((uint64_t(1) << bits) - 1));
        window_ >>= bits;
        window_bits_ -= bits;
        total_bits_ += int(bits);
        return v;
    }

    // Used bits, rounded up, and the same in 1/8 bits
    int tell() const { return total_bits_ - ilog(range_); }
    int tell_frac() const {
        int l = ilog(range_);
        uint32_t r = range_ >> (l - 16);
        for (int i = 0; i < 3; i++) {
            r = r * r >> 15;
            const int b = int(r >> 16);
            l = l << 1 | b;
            r >>= b;
        }
        return (total_bits_ << 3) - l;
    }

    int bits() const { return int(size_ * 8); }
    size_t size() const { return size_; }
    uint32_t range() const { return range_; }

    // The last bytes belong to something else.
    void shrink(size_t bytes) { size_ -= std::min(bytes, size_); }
    // Counts everything up to the end as read.
    void skip_rest() { total_bits_ += bits() - tell(); }

private:
    uint32_t front_byte() { return front_ < size_ ? data_[front_++] : 0; }
    void normalize() {
        while (range_ <= 1u << 23) {
            total_bits_ += 8;
            range_ <<= 8;
            const uint32_t previous = last_;
            last_ = front_byte();
            value_ = ((value_ << 8) + (255 & ~(previous << 7 | last_ >> 1))) & 0x7fffffff;
        }
    }

    const uint8_t* data_;
    size_t size_, front_ = 0, back_ = 0;
    uint32_t range_ = 0, value_ = 0, scale_ = 0, last_ = 0;
    uint64_t window_ = 0;
    unsigned window_bits_ = 0;
    int total_bits_ = 9;
};

} // namespace media::opus
