// Standard POSIX signal numbers and handler declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*sighandler_t)(int);
typedef int sig_atomic_t;
typedef uint64_t sigset_t;

#define SIG_DFL ((sighandler_t)0)
#define SIG_IGN ((sighandler_t)1)
#define SIG_ERR ((sighandler_t)-1)

#define SIGHUP   1
#define SIGINT   2
#define SIGQUIT  3
#define SIGILL   4
#define SIGTRAP  5
#define SIGABRT  6
#define SIGBUS   7
#define SIGFPE   8
#define SIGKILL  9
#define SIGUSR1  10
#define SIGSEGV  11
#define SIGUSR2  12
#define SIGPIPE  13
#define SIGALRM  14
#define SIGTERM  15
#define SIGCHLD  17
#define SIGCONT  18
#define SIGTSTP  20
#define SIGWINCH 28

#define SA_SIGINFO   4
#define SA_ONSTACK   0x08000000
#define SA_RESTART   0x10000000
#define SA_NODEFER   0x40000000
#define SA_RESETHAND 0x80000000

#define SEGV_MAPERR  1
#define SEGV_ACCERR  2

typedef struct {
    int32_t  si_signo;
    int32_t  si_errno;
    int32_t  si_code;
    uint32_t si_error;
    void*    si_addr;
#if __SIZEOF_POINTER__ == 4
    uint32_t _si_addr_pad;
#endif
    uint64_t si_trapno;
} siginfo_t;

typedef int64_t greg_t;
#define NGREG 23
typedef greg_t gregset_t[NGREG];

enum {
    REG_R8 = 0,
    REG_R9 = 1,
    REG_R10 = 2,
    REG_R11 = 3,
    REG_R12 = 4,
    REG_R13 = 5,
    REG_R14 = 6,
    REG_R15 = 7,
    REG_RDI = 8,
    REG_RSI = 9,
    REG_RBP = 10,
    REG_RBX = 11,
    REG_RDX = 12,
    REG_RAX = 13,
    REG_RCX = 14,
    REG_RSP = 15,
    REG_RIP = 16,
    REG_EFL = 17,
    REG_CSGSFS = 18,
    REG_ERR = 19,
    REG_TRAPNO = 20,
    REG_OLDMASK = 21,
    REG_CR2 = 22
};

typedef struct {
    gregset_t gregs;
} mcontext_t;

typedef struct ucontext {
    uint64_t         uc_flags;
    struct ucontext* uc_link;
#if __SIZEOF_POINTER__ == 4
    uint32_t         _uc_link_pad;
#endif
    sigset_t         uc_sigmask;
    mcontext_t       uc_mcontext;
} ucontext_t;

struct sigaction {
    union {
        sighandler_t sa_handler;
        void (*sa_sigaction)(int, siginfo_t*, void*);
    };
    sigset_t sa_mask;
    int      sa_flags;
};

static inline int sigemptyset(sigset_t* set) {
    if (!set) return -1;
    *set = 0;
    return 0;
}

static inline int sigfillset(sigset_t* set) {
    if (!set) return -1;
    *set = ~((sigset_t)0);
    return 0;
}

static inline int sigaddset(sigset_t* set, int signum) {
    if (!set || signum <= 0 || signum >= 32) return -1;
    *set |= ((sigset_t)1 << signum);
    return 0;
}

static inline int sigdelset(sigset_t* set, int signum) {
    if (!set || signum <= 0 || signum >= 32) return -1;
    *set &= ~((sigset_t)1 << signum);
    return 0;
}

static inline int sigismember(const sigset_t* set, int signum) {
    if (!set || signum <= 0 || signum >= 32) return -1;
    return (*set & ((sigset_t)1 << signum)) != 0;
}

sighandler_t signal(int signum, sighandler_t handler);
int          sigaction(int signum, const struct sigaction* act, struct sigaction* oldact);
int          raise(int sig);

#ifdef __cplusplus
}
#endif
