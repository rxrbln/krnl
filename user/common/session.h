// Work that gives up as a whole when the heap has no memory left
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "tlsf.h"
#include "usr/usr.h"

#if __STDC_HOSTED__
#include <setjmp.h>
#else
#include "libc/setjmp.h"
#endif

namespace usr {

#if __STDC_HOSTED__ && !defined(USR_SESSIONS)
// Host tests use the allocator of the host, which does not fail.
class Session {
public:
    template <class Body> static bool run(Body&& body) { return body(), true; }
    template <class Body> static void outside(Body&& body) { body(); }
    static void give_up() {}
};
#else

// That of the calling thread, nullptr without one. Like heap_ring() for one thread in libusr, replaced by libc.
class Session;
Session*& heap_session();

// Between open() and close() every block that the thread allocates belongs to the session. An allocation that fails
// frees all of them and jumps back to run(), without any destructor: the work may own nothing but such blocks, hold no lock,
// and neither free nor grow a block from before. Afterwards the blocks are ordinary ones, or those of the session around it.
class Session {
public:
    // False: there was not enough memory, and nothing is left of what body() allocated.
    template <class Body> [[gnu::noinline]] static bool run(Body&& body) {
        Session s;
        if (setjmp(s.env_)) return false; // fail() has closed it; nothing else is read here
        s.open();
        body();
        s.close();
        return true;
    }

    // Calls body(), whose blocks do not belong to the session, for tables that live on. Failures there do not end it.
    template <class Body> static void outside(Body&& body) {
        Session* const s = heap_session();
        heap_session() = nullptr;
        body();
        heap_session() = s;
    }
    // Ends the session of the thread like an allocation that fails, if it has one.
    static void give_up() {
        if (heap_session()) heap_session()->fail();
    }

    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;

private:
    friend void* malloc(size_t size);
    friend void* realloc(void* ptr, size_t size);

    Session() = default;
    void open();
    void close();
    [[noreturn]] void fail();

    heap::Tlsf::List blocks_;
    Session* outer_ = nullptr;
    jmp_buf env_;
};

#endif

} // namespace usr
