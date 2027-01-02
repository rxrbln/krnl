// Opus range coder: entropy coded symbols from the front, raw bits from the back of a frame (RFC 6716, sections 4.1 and 5.1)
// Decoder and encoder have the same interface: each call gets the value to write last and returns the value that the other
// side sees, so that one source can describe a layout for both.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace media::opus {

inline int ilog(uint32_t v) { return v ? 32 - __builtin_clz(v) : 0; }

class RangeCoder {
public:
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
    uint32_t range() const { return range_; }

protected:
    uint32_t range_ = 0;
    int total_bits_ = 0;
};

class RangeDecoder : public RangeCoder {
public:
    static constexpr bool kEncodes = false;

    RangeDecoder(const uint8_t* data, size_t size) : data_(data), size_(size) {
        last_ = front_byte();
        range_ = 128;
        total_bits_ = 9;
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
    bool bit_logp(unsigned logp, bool = false) {
        const uint32_t s = range_ >> logp;
        const bool set = value_ < s;
        if (set) range_ = s;
        else value_ -= s, range_ -= s;
        normalize();
        return set;
    }

    // A symbol of a table of inverse cumulative frequencies that ends with 0
    int icdf(const uint8_t* table, unsigned bits, int = 0) {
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
    uint32_t uint(uint32_t total, uint32_t = 0) {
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

    uint32_t raw(unsigned bits, uint32_t = 0) {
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

    int bits() const { return int(size_ * 8); }
    size_t size() const { return size_; }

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
    uint32_t value_ = 0, scale_ = 0, last_ = 0;
    uint64_t window_ = 0;
    unsigned window_bits_ = 0;
};

class RangeEncoder : public RangeCoder {
public:
    static constexpr bool kEncodes = true;

    explicit RangeEncoder(size_t size) : data_(size) {
        range_ = 1u << 31;
        total_bits_ = 33;
    }

    // The symbol with the cumulative frequencies from low to high out of a total
    void encode(uint32_t low, uint32_t high, uint32_t total) { narrow(range_ / total, low, high, total); }

    bool bit_logp(unsigned logp, bool v) {
        const uint32_t s = range_ >> logp;
        if (v) value_ += range_ - s, range_ = s;
        else range_ -= s;
        normalize();
        return v;
    }
    int icdf(const uint8_t* table, unsigned bits, int v) {
        const uint32_t total = 1u << bits;
        narrow(range_ >> bits, v ? total - table[v - 1] : 0, total - table[v], total);
        return v;
    }
    uint32_t uint(uint32_t total, uint32_t v) {
        const uint32_t top = total - 1;
        const int bits = ilog(top);
        if (bits <= 8) {
            encode(v, v + 1, total);
        } else {
            const unsigned low = unsigned(bits - 8);
            encode(v >> low, (v >> low) + 1, (top >> low) + 1);
            raw(low, v & ((1u << low) - 1));
        }
        return v;
    }
    uint32_t raw(unsigned bits, uint32_t v) {
        window_ |= uint64_t(v) << window_bits_;
        window_bits_ += bits;
        total_bits_ += int(bits);
        for (; window_bits_ >= 8; window_bits_ -= 8, window_ >>= 8) {
            if (front_ + back_ < data_.size()) data_[data_.size() - ++back_] = uint8_t(window_);
            else full_ = true;
        }
        return v;
    }

    int bits() const { return int(data_.size() * 8); }

    // Section 5.1.5: as few bits as tell the last symbol from the others. Empty if more was written than there is room for.
    std::vector<uint8_t> finish() {
        int left = 32 - ilog(range_);
        uint32_t mask = 0x7fffffffu >> left, end = (value_ + mask) & ~mask;
        if ((end | mask) >= value_ + range_) {
            left++;
            mask >>= 1;
            end = (value_ + mask) & ~mask;
        }
        for (; left > 0; left -= 8, end = (end << 8) & 0x7fffffff) carry(end >> 23);
        if (last_ >= 0 || waiting_) carry(0);
        if (window_bits_) {
            // The last raw bits may share a byte with bits that the range coder does not need.
            if (back_ >= data_.size() || (front_ + back_ >= data_.size() && unsigned(-left) < window_bits_)) full_ = true;
            else data_[data_.size() - back_ - 1] |= uint8_t(window_);
        }
        if (full_) data_.clear();
        return std::move(data_);
    }

private:
    void narrow(uint32_t scale, uint32_t low, uint32_t high, uint32_t total) {
        if (low) value_ += range_ - scale * (total - low), range_ = scale * (high - low);
        else range_ -= scale * (total - high);
        normalize();
    }
    void normalize() {
        for (; range_ <= 1u << 23; range_ <<= 8, total_bits_ += 8) {
            carry(value_ >> 23);
            value_ = (value_ << 8) & 0x7fffffff;
        }
    }
    // Bytes of 255 wait for a carry from below.
    void carry(uint32_t v) {
        if (v == 255) {
            waiting_++;
            return;
        }
        if (last_ >= 0) put(uint32_t(last_) + (v >> 8));
        for (; waiting_; waiting_--) put(255 + (v >> 8));
        last_ = int(v & 255);
    }
    void put(uint32_t v) {
        if (front_ + back_ < data_.size()) data_[front_++] = uint8_t(v);
        else full_ = true;
    }

    std::vector<uint8_t> data_;
    size_t front_ = 0, back_ = 0, waiting_ = 0;
    uint32_t value_ = 0;
    int last_ = -1;
    bool full_ = false;
    uint64_t window_ = 0;
    unsigned window_bits_ = 0;
};

} // namespace media::opus
