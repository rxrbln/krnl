// Shared internals of the libc modules
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "abi/tty.h"
#include "lock.h"

#include <stddef.h>
#include <stdint.h>

// What libc keeps for a thread, above its stack. The kernel accesses the ring directly when it is within one page.
struct alignas(2048) __krnl_thread {
    abi::IoRing ring;
    volatile uint32_t tid;   // the kernel clears it and wakes joiners when the thread has left its stack
    volatile uint32_t state; // joinable, detached or exited
    void* (*entry)(void*);
    void* arg;               // of entry, then the result
    void* map;               // stack and control block, nullptr for the initial thread and stacks of the program
    size_t map_size;
    struct Value {
        uint32_t key;
        void* ptr;
    };
    Value* values;           // thread-specific data by the index of the key
    size_t value_count;
    struct __pthread_cleanup* cleanup;
    struct ThreadDtor {
        void (*fn)(void*);
        void* arg;
        void* dso;
        ThreadDtor* next;
    };
    ThreadDtor* thread_dtors;
    __krnl_thread* next;     // in the list of exited detached threads
    volatile uint32_t interrupted; // signal handlers without SA_RESTART that ran
};

namespace krnl_libc {

int32_t tty_control(int fd, abi::TtyControl cmd, void* data, uint32_t len, bool write = false);

using Thread = __krnl_thread;
extern __thread Thread* t_self;
extern bool g_threaded;              // another thread was started once
extern Thread* g_first;              // the thread the kernel takes for the process
extern volatile uint32_t g_others;   // threads besides it
enum class Fork { kPrepare, kParent, kChild };
extern void (*g_thread_fork)(Fork phase);

inline abi::IoRing& ring() { return t_self->ring; }
void release_buffers(); // of the calling thread
void sync_streams();    // before exit: others go on reading where the program stopped
void sock_release_buffer(bool unmap);
void run_thread_dtors();
void* heap_alloc_aligned(size_t alignment, size_t size);
int err_to_errno(int32_t r, int default_err = 5 /* EIO */);

size_t tls_room();               // bytes a thread's static thread-local block takes
uintptr_t make_tls(uintptr_t at); // builds it there and returns the thread pointer

void futex_wait(volatile uint32_t* at, uint32_t expected, uint32_t ms = 0);
void futex_wake(volatile uint32_t* at, uint32_t count); // 0 = all

extern Lock g_exit_list_lock, g_clock_lock;
extern Lock g_exiting;           // held to the end by the thread that calls exit
extern Thread* g_exiting_thread;

struct Sock;

// What libc knows about an open file; descriptors made by dup share it. The kernel keeps the position.
struct OpenFile {
    uint32_t refs; // descriptors and calls in progress
    Sock* sock;    // from malloc, nullptr for files
    bool pipe;
    bool append;   // known with the owner
    enum : uint8_t { kNotAsked, kKernel, kServer, kTerminal } owner;
    enum : uint8_t { kUnknown, kRegular, kOther } kind; // queried on the first large server I/O
    char path[];
};

// Keeps the record of a descriptor while a call uses it.
class FileRef {
    OpenFile* f_ = nullptr;

public:
    FileRef() = default;
    explicit FileRef(int fd);
    FileRef(FileRef&& o) : f_(o.f_) { o.f_ = nullptr; }
    ~FileRef();
    FileRef& operator=(const FileRef&) = delete;
    explicit operator bool() const { return f_ != nullptr; }
    OpenFile* operator->() const { return f_; }
    OpenFile* get() const { return f_; }
};

// A socket's descriptor is the one of its current file below /net.
bool is_sock(int fd);
bool set_sock(int fd, Sock* s);      // owns s from now on, also when it fails
bool replace_fd(int fd, int by);     // fd stays with what `by` refers to and its close-on-exec flag, `by` is closed

// Waits until an event of the file is true; false if it was already, as for servers that do not tell.
bool wait_ready(int fd, uint16_t events, uint16_t* now = nullptr);
// A read or write that waits as long as it has to. Servers answer kErrAgain while they cannot go on.
// With kSqeFlagNonBlock it does not wait, with `wait_here` it waits instead of the server, unless the file is non-blocking.
int32_t file_call(abi::Sqe sq, bool wait_here = false);
int dup_from(int fd, int lowest, bool close_on_exec = false); // F_DUPFD
int32_t file_control(int fd, const char* path, abi::FileControl op, void* data, size_t bytes);
int32_t file_status(int fd, uint32_t flags); // kFileStatus

} // namespace krnl_libc
