// Open files and linked request state of a file server, growing with its clients
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/ring_client.h"
#include "common/vec.h"

namespace usr {

// The listing of a directory: names with a NUL between them, and "/" behind those of directories
class DirText {
public:
    void add(const char* name, size_t len, bool is_dir) {
        if (!text_.empty()) (void)text_.push('\0');
        (void)text_.append(name, len);
        if (is_dir) (void)text_.push('/');
    }

private:
    friend class DirListings;
    Vec<char> text_;
};

// What the readers of open directories get. It stays the same while they read on and remove the files that they have seen.
class DirListings {
public:
    // The part at offset. fill(DirText&) returns 0 or an error, and is called at offset 0.
    template <class Fill> int32_t read(uint32_t fid, uint64_t offset, char* dst, size_t cap, Fill&& fill) {
        Listing* found = nullptr;
        for (Listing& l : v_)
            if (l.fid == fid) found = &l;
        if (!found || offset == 0) {
            DirText t;
            const int32_t status = fill(t);
            if (status < 0) return status;
            const size_t len = t.text_.size();
            char* const text = t.text_.failed() ? nullptr : static_cast<char*>(malloc(len + 1u)); // Vec reserves up to twice as much
            if (!text || (!found && !v_.push(Listing{}))) return usr::free(text), static_cast<int32_t>(abi::kErrNoMem);
            if (!found) found = &v_.back();
            if (len) __builtin_memcpy(text, t.text_.data(), len);
            usr::free(found->text);
            *found = {fid, text, len};
        }
        return static_cast<int32_t>(read_slice(found->text, found->len, offset, dst, cap));
    }
    void forget(uint32_t fid) {
        for (Listing& l : v_) {
            if (l.fid != fid) continue;
            usr::free(l.text);
            l = v_.back();
            v_.pop();
            return;
        }
    }
    void forget_all() {
        for (Listing& l : v_) usr::free(l.text);
        v_.clear();
    }

private:
    struct Listing {
        uint32_t fid = 0;
        char* text = nullptr;
        size_t len = 0;
    };
    Vec<Listing> v_;
};

// Fids count from 1 and index size() entries from 0. T has a `used` flag; growing moves the entries.
template <class T> class OpenFiles {
public:
    // Index of an unused entry for the caller to fill, -1 when out of memory.
    int32_t free_slot() {
        while (first_free_ < v_.size() && v_[first_free_].used) ++first_free_;
        if (first_free_ == v_.size() && !v_.push(T{})) return -1;
        return static_cast<int32_t>(first_free_);
    }
    bool open(uint32_t fid) const { return fid != 0 && fid <= v_.size() && v_[fid - 1u].used; }
    void close(uint32_t fid) {
        if (!open(fid)) return;
        v_[fid - 1u].used = false;
        listings_.forget(fid);
        if (fid - 1u < first_free_) first_free_ = fid - 1u;
    }
    void close_all() {
        v_.clear();
        listings_.forget_all();
        first_free_ = 0;
    }
    template <class Fill> int32_t read_dir(uint32_t fid, uint64_t offset, char* dst, size_t cap, Fill&& fill) {
        return listings_.read(fid, offset, dst, cap, static_cast<Fill&&>(fill));
    }
    // Whether an open with these flags finds the file, for which same(entry) is true, open the other way: a program that
    // runs (kOpenExec) cannot be written, and one open for writing cannot run.
    template <class Same> bool text_busy(uint32_t flags, Same&& same) {
        const bool exec = (flags & abi::kOpenExec) != 0, write = (flags & (abi::kOpenWrite | abi::kOpenTrunc)) != 0;
        if (exec && write) return true;
        if (!exec && !write) return false;
        for (const T& f : v_)
            if (f.used && (exec ? f.writable : f.exec) && same(f)) return true;
        return false;
    }
    T& operator[](size_t i) { return v_[i]; }
    size_t size() const { return v_.size(); }

private:
    Vec<T> v_;
    DirListings listings_;
    size_t first_free_ = 0; // no unused entry below
};

// What a client's linked requests have reached so far.
struct ClientChain {
    uint32_t client_id = 0;
    uint32_t fid = 0;
    int32_t err = 0;
};

class ClientChains {
public:
    // State of a client, nullptr when out of memory. Valid until the next call.
    ClientChain* get(uint32_t client_id) {
        ClientChain* idle = nullptr; // nothing pending, the same as no entry
        for (ClientChain& c : v_) {
            if (c.client_id == client_id) return &c;
            if (!idle && c.fid == 0 && c.err == 0) idle = &c;
        }
        if (!idle) {
            if (!v_.push(ClientChain{})) return nullptr;
            idle = &v_.back();
        }
        idle->client_id = client_id;
        return idle;
    }

private:
    Vec<ClientChain> v_;
};

} // namespace usr
