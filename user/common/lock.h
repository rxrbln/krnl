// Lock for tables that all threads of a program share
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "usr/usr.h"

#if __STDC_HOSTED__
#include <mutex>
#else
#include "ring_client.h"
#endif

namespace usr {

// A heap session must not end while its thread holds one: allocate in Session::outside() meanwhile.
class Lock {
#if __STDC_HOSTED__
    std::mutex m_;

public:
    void lock() { m_.lock(); }
    void unlock() { m_.unlock(); }
#else
    Mutex m_; // waits on the ring of the calling thread; before init_heap() there is one thread

public:
    void lock() {
        if (abi::IoRing* r = heap_ring()) m_.lock(*r);
    }
    void unlock() {
        if (abi::IoRing* r = heap_ring()) m_.unlock(*r);
    }
#endif
};

class Guard {
    Lock& l_;

public:
    explicit Guard(Lock& l) : l_(l) { l_.lock(); }
    ~Guard() { l_.unlock(); }
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;
};

} // namespace usr
