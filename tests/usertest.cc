// Guest side of the test of users: what the shell cannot try. Runs as a normal user with a file that has mode 0222.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/ring_client.h"
#include "common/shm_map.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/sys/wait.h"
#include "libc/fcntl.h"
#include "libc/unistd.h"

namespace {

int g_failed = 0;

void check(const char* what, bool ok) {
    if (!ok) ++g_failed, printf("FAIL: %s\n", what);
}

// Opens the file, reads and closes it in one call to the kernel; the result of the read
int32_t read_in_batch(abi::IoRing& ring, uint32_t shm, const char* path, uint32_t flags) {
    abi::Sqe sq[3] = {
        usr::make_sqe(abi::OpCode::kOpen, 0, reinterpret_cast<uintptr_t>(path), static_cast<uint32_t>(strlen(path)), flags, 1),
        usr::make_sqe(abi::OpCode::kRead, 0, 0, 64, 0, 2),
        usr::make_sqe(abi::OpCode::kClose, 0, 0, 0, 0, 3),
    };
    sq[0].flags = abi::kSqeFlagLink;
    sq[1].flags = abi::kSqeFlagShm | abi::kSqeFlagLink | abi::kSqeFlagLastFd;
    sq[1].aux[0] = shm;
    sq[2].flags = abi::kSqeFlagLastFd;
    for (const abi::Sqe& s : sq) usr::ring_push(ring, s);
    int32_t result = abi::kErrIo;
    for (int done = 0; done < 3;) {
        if (const intptr_t r = usr::ring_enter(ring); r < 0) return static_cast<int32_t>(r);
        for (abi::Cqe c; usr::ring_pop_cqe(ring, c); ++done) if (c.user_data == 2) result = c.result;
    }
    return result;
}

// Whether the status of pid shows the wait fields of a blocked task
bool shows_wait(pid_t pid) {
    char path[32], text[512];
    snprintf(path, sizeof(path), "/proc/%d/status", static_cast<int>(pid));
    const int fd = ::open(path, O_RDONLY);
    const ssize_t n = fd >= 0 ? ::read(fd, text, sizeof(text) - 1) : -1;
    if (fd >= 0) ::close(fd);
    text[n > 0 ? n : 0] = '\0';
    return strstr(text, " wait=") != nullptr;
}

// A failed call sets this errno.
void check_errno(const char* what, int64_t r, int expected) {
    const int e = errno;
    if (r >= 0 || e != expected) ++g_failed, printf("FAIL: %s: %lld, errno %d instead of %d\n", what, static_cast<long long>(r), e, expected);
    errno = 0;
}

// As a user without the right to look into the directory of `closed`; `file` is a regular file.
int errno_test(const char* file, const char* closed) {
    char below[256];
    snprintf(below, sizeof(below), "%s/x", file);
    struct stat st;
    check_errno("open nothing", ::open("/var/tmp/none", O_RDONLY), ENOENT);
    check_errno("open an empty path", ::open("", O_RDONLY), ENOENT);
    check_errno("open below a file", ::open(below, O_RDONLY), ENOTDIR);
    check_errno("open in a closed directory", ::open(closed, O_RDONLY), EACCES);
    check_errno("open an existing file as new", ::open(file, O_WRONLY | O_CREAT | O_EXCL, 0600), EEXIST);
    check_errno("stat nothing", stat("/var/tmp/none", &st), ENOENT);
    check_errno("stat below a file", stat(below, &st), ENOTDIR);
    check_errno("stat in a closed directory", stat(closed, &st), EACCES);
    check_errno("stat of no file", fstat(99, &st), EBADF);
    check_errno("mkdir of an existing file", mkdir(file, 0700), EEXIST);
    check_errno("mkdir below a file", mkdir(below, 0700), ENOTDIR);
    check_errno("unlink nothing", unlink("/var/tmp/none"), ENOENT);
    check_errno("unlink below a file", unlink(below), ENOTDIR);
    check_errno("rmdir of a file", rmdir(file), ENOTDIR);
    check_errno("chdir to a file", chdir(file), ENOTDIR);
    check_errno("chdir to nothing", chdir("/var/tmp/none"), ENOENT);
    check_errno("dup of no file", dup(99), EBADF);
    check_errno("dup2 of no file", dup2(99, 98), EBADF);
    check_errno("close of no file", ::close(99), EBADF);
    check_errno("wait without a child", waitpid(-1, nullptr, 0), ECHILD);
    check_errno("wait for somebody else's child", waitpid(1, nullptr, 0), ECHILD);
    check_errno("kill nobody", kill(0x3fffffff, SIGTERM), ESRCH);

    struct sigaction act{};
    act.sa_handler = [](int) {}; // without SA_RESTART
    sigaction(SIGUSR1, &act, nullptr);
    int hold[2];
    check("pipe", pipe(hold) == 0);
    const pid_t parent = getpid(), child = fork();
    if (child == 0) {
        char c;
        ::close(hold[1]);
        usleep(200000);
        kill(parent, SIGUSR1);
        (void)::read(hold[0], &c, 1);
        _exit(0);
    }
    check_errno("wait ended by a signal", waitpid(child, nullptr, 0), EINTR);
    ::close(hold[0]), ::close(hold[1]);
    check("wait again", waitpid(child, nullptr, 0) == child);
    return printf(g_failed ? "errno: %d failed\n" : "errno: OK\n", g_failed), g_failed != 0;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    if (argc == 4 && !strcmp(argv[1], "errno")) return errno_test(argv[2], argv[3]); // <file> <path in a closed directory>
    // By libc, whatever the tools of the shell do
    if (argc == 4 && !strcmp(argv[1], "chmod")) return chmod(argv[3], static_cast<uint32_t>(strtoul(argv[2], nullptr, 8))) != 0;
    if (argc == 4 && !strcmp(argv[1], "rename")) return rename(argv[2], argv[3]) != 0;
    if (argc == 4 && !strcmp(argv[1], "symlink")) return symlink(argv[2], argv[3]) != 0;
    if (argc == 5 && !strcmp(argv[1], "bind")) { // <alias> <target> <file to print then>
        static abi::IoRing ring;
        usr::ring_init(ring);
        abi::Sqe s = usr::make_sqe(abi::OpCode::kBind, 0, reinterpret_cast<uintptr_t>(argv[2]), static_cast<uint32_t>(strlen(argv[2])), 0, 0);
        s.aux[0] = reinterpret_cast<uintptr_t>(argv[3]);
        s.aux[1] = strlen(argv[3]);
        usr::SharedPage page(ring);
        const int32_t rc = usr::ring_call(ring, s), fd = rc == 0 ? usr::p9_open(ring, argv[4], abi::kOpenRead) : rc;
        const int32_t n = fd >= 0 ? page.read(fd, 0) : fd;
        return printf("%.*s", n > 0 ? n : 0, page.data()), n <= 0;
    }
    if (argc == 4 && !strcmp(argv[1], "batch")) { // <path> <times>
        static abi::IoRing ring;
        usr::ring_init(ring);
        usr::SharedPage page(ring);
        const int32_t shm = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 0));
        for (long i = strtol(argv[3], nullptr, 10); shm > 0 && i > 0; --i)
            if (const int32_t n = read_in_batch(ring, static_cast<uint32_t>(shm), argv[2], abi::kOpenRead); n <= 0) return printf("batch: %d\n", n), 1;
        return shm <= 0;
    }
    if (argc == 4 && !strcmp(argv[1], "status")) { // <pid> <uid>: opened as root, read with that uid
        static abi::IoRing ring;
        usr::ring_init(ring);
        usr::SharedPage page(ring);
        char path[32];
        snprintf(path, sizeof(path), "/proc/%s/status", argv[2]);
        const int32_t fd = usr::p9_open(ring, path, abi::kOpenRead);
        if (fd < 0 || setuid(static_cast<uid_t>(strtoul(argv[3], nullptr, 10))) != 0) return 1;
        const int32_t n = page.read(fd, 0);
        return printf("%.*s\n", n > 0 ? n : 0, page.data()), n <= 0;
    }
    if (argc == 4 && !strcmp(argv[1], "write")) { // <path> <text>: the result of one write that waits for the server
        static abi::IoRing ring;
        usr::ring_init(ring);
        const int32_t fd = usr::p9_open(ring, argv[2], abi::kOpenWrite);
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(argv[3]),
                                    static_cast<uint32_t>(strlen(argv[3])), 0, 1);
        wr.flags = abi::kSqeFlagWaitReply;
        const int32_t r = fd < 0 ? fd : usr::ring_call(ring, wr);
        return printf("write: %d\n", r), r < 0;
    }
    if (argc == 3 && !strcmp(argv[1], "ringro")) { // <file>: a ring whose completions fall on a read-only page
        static abi::IoRing ring;
        usr::ring_init(ring);
        const uint32_t page = static_cast<uint32_t>(sysconf(_SC_PAGESIZE));
        uint64_t va = 0;
        abi::Sqe map = usr::make_sqe(abi::OpCode::kMap, 0, 0, 2u * page, abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 1);
        map.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(ring, map) != 0 || !va) return printf("ringro: no map\n"), 1;
        abi::Sqe unmap = usr::make_sqe(abi::OpCode::kUnmap, 0, va + page, page, 0, 2);
        abi::Sqe ro = usr::make_sqe(abi::OpCode::kMap, 0, va + page, page, abi::kProtRead | abi::kMapLazy, 3);
        uint64_t ro_va = 0;
        ro.aux[0] = reinterpret_cast<uintptr_t>(&ro_va);
        if (usr::ring_call(ring, unmap) != 0 || usr::ring_call(ring, ro) != 0 || ro_va != va + page) return printf("ringro: no read-only page\n"), 1;
        auto* odd = reinterpret_cast<abi::IoRing*>(va + page - offsetof(abi::IoRing, cq));
        usr::ring_init(*odd);
        const int fd = ::open(argv[2], O_WRONLY | O_CREAT | O_TRUNC, 0600);
        if (fd < 0) return printf("ringro: no file\n"), 1;
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>("x"), 1, 0, 4);
        wr.flags = abi::kSqeFlagWaitReply;
        usr::ring_push(*odd, wr);
        intptr_t res[3]{};
        for (intptr_t& r : res) r = abi::sys_ring_enter(odd, 0); // a call that blocks for the server is entered twice
        ::close(fd);
        struct stat st {};
        const bool there = ::stat(argv[2], &st) == 0;
        printf("ringro: enter %d %d %d, the write ran %lld times\n", static_cast<int>(res[0]), static_cast<int>(res[1]), static_cast<int>(res[2]),
               there ? static_cast<long long>(st.st_size) : -1ll);
        return !there || st.st_size != 0;
    }
    if (argc >= 3 && !strcmp(argv[1], "ringwait")) { // <block|signal|ipc> [file]: each entry returns the completions it posted
        static abi::IoRing ring;
        static volatile sig_atomic_t got;
        usr::ring_init(ring);
        const bool sig = !strcmp(argv[2], "signal"), ipc = !strcmp(argv[2], "ipc");
        int p[2] = {-1, -1};
        const int null_fd = ::open("/dev/null", O_WRONLY);
        const int rfd = ipc ? (argc == 4 ? ::open(argv[3], O_WRONLY | O_CREAT | O_TRUNC, 0600) : -1) : (pipe(p) == 0 ? p[0] : -1);
        if (null_fd < 0 || rfd < 0) return printf("ringwait: no files\n"), 1;
        if (sig) signal(SIGALRM, [](int) { got = 1; });
        const pid_t self = getpid();
        if (!ipc && fork() == 0) { // the read waits for this child
            usleep(200000);
            if (sig) kill(self, SIGALRM), usleep(200000);
            _exit(::write(p[1], "z", 1) == 1 ? 0 : 1);
        }
        static char buf[4];
        usr::ring_push(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(null_fd), reinterpret_cast<uintptr_t>("w"), 1, 0, 1));
        // ipc: a write that waits for the file server's reply
        abi::Sqe rd = usr::make_sqe(ipc ? abi::OpCode::kWrite : abi::OpCode::kRead, static_cast<uint32_t>(rfd),
                                    reinterpret_cast<uintptr_t>(ipc ? "x" : buf), 1, 0, 2);
        if (ipc) rd.flags = abi::kSqeFlagWaitReply;
        usr::ring_push(ring, rd);
        int entries = 0, wrong = 0;
        int32_t read_res = abi::kErrAgain;
        while (read_res == abi::kErrAgain && entries < 64) { // a read that has to wait completes with kErrAgain, then is made again
            const uint32_t cq0 = ring.cq_tail;
            const intptr_t r = abi::sys_ring_enter(&ring, 0);
            const uint32_t posted = ring.cq_tail - cq0;
            if (entries < 4) printf("ringwait: enter %d, %u posted%s\n", static_cast<int>(r), posted, got ? ", after the handler" : "");
            wrong += r != static_cast<intptr_t>(posted);
            ++entries;
            for (; ring.cq_head != ring.cq_tail; ++ring.cq_head)
                if (ring.cq[ring.cq_head & abi::kRingMask].user_data == 2) read_res = ring.cq[ring.cq_head & abi::kRingMask].result;
            if (read_res == abi::kErrAgain) usr::ring_push(ring, rd);
        }
        if (!ipc) wait(nullptr);
        printf("ringwait %s: %d entries, %d wrong, read %d%s\n", argv[2], entries, wrong, static_cast<int>(read_res), sig && !got ? ", no signal" : "");
        return wrong != 0 || read_res != 1 || (sig && !got);
    }
    if (argc == 2 && !strcmp(argv[1], "outro")) { // results that go to a read-only page: the call fails before its effect
        static abi::IoRing ring;
        usr::ring_init(ring);
        const uint32_t page = static_cast<uint32_t>(sysconf(_SC_PAGESIZE));
        const auto map = [&](uint64_t at, uint32_t prot, uint64_t out) {
            abi::Sqe m = usr::make_sqe(abi::OpCode::kMap, 0, at, page, prot | abi::kMapLazy, 1);
            m.aux[0] = out;
            return usr::ring_call(ring, m);
        };
        uint64_t ro = 0, fixed = 0, got = 0;
        if (map(0, abi::kProtRead, reinterpret_cast<uintptr_t>(&ro)) != 0 || map(0, abi::kProtRead | abi::kProtWrite, reinterpret_cast<uintptr_t>(&fixed)) != 0 ||
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, fixed, page, 0, 2)) != 0) return printf("outro: no pages\n"), 1;
        // kMap at a fixed address: no mapping stays there
        const int32_t map_bad = map(fixed, abi::kProtRead | abi::kProtWrite, ro);
        const int32_t map_again = map(fixed, abi::kProtRead | abi::kProtWrite, reinterpret_cast<uintptr_t>(&got));
        // kRemap of it: it keeps its size
        abi::Sqe r = usr::make_sqe(abi::OpCode::kRemap, 0, fixed, page, 0, 3);
        r.aux[0] = 2u * page;
        r.aux[1] = ro;
        const int32_t remap_bad = usr::ring_call(ring, r);
        r.aux[1] = reinterpret_cast<uintptr_t>(&got);
        const int32_t remap_again = usr::ring_call(ring, r);
        // a socket read, the id of a passed SHM to the read-only page: the byte stays
        int32_t s[2] = {-1, -1};
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSocketPair, 0, reinterpret_cast<uintptr_t>(s), sizeof(s), 0, 4)) != 0 ||
            ::write(s[0], "x", 1) != 1) return printf("outro: no socket\n"), 1;
        static char c;
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(s[1]), reinterpret_cast<uintptr_t>(&c), 1, 0, 5);
        rd.aux[0] = ro;
        const int32_t read_bad = usr::ring_call(ring, rd);
        rd.aux[0] = 0;
        // a second byte, so a lost first one shows as "y" instead of a read that waits
        if (::write(s[0], "y", 1) != 1) return printf("outro: no socket\n"), 1;
        const int32_t read_again = usr::ring_call(ring, rd);
        printf("outro: map %d %d, remap %d %d, read %d %d %c\n", map_bad, map_again, remap_bad, remap_again, read_bad, read_again, c);
        return !(map_bad < 0 && map_again == 0 && remap_bad < 0 && remap_again == 0 && read_bad < 0 && read_again == 1 && c == 'x');
    }
    if (argc == 2 && !strcmp(argv[1], "caps")) { // its own caps, as /proc shows them
        char path[32], text[512];
        snprintf(path, sizeof(path), "/proc/%d/status", static_cast<int>(getpid()));
        const int fd = open(path, O_RDONLY);
        const ssize_t n = fd < 0 ? -1 : read(fd, text, sizeof(text) - 1);
        const char* caps = n > 0 ? (text[n] = '\0', strstr(text, " caps=")) : nullptr;
        return caps ? printf("%.*s\n", static_cast<int>(strcspn(caps + 1, " ")), caps + 1), 0 : 1;
    }
    if (argc >= 3 && !strcmp(argv[1], "noswap")) { // <program> <arguments>...: that program, its pages never swapped out
        static abi::IoRing ring;
        usr::ring_init(ring);
        struct stat st{};
        const int efd = open(argv[2], O_RDONLY);
        if (efd < 0 || fstat(efd, &st) != 0) return 1;
        char* elf = static_cast<char*>(malloc(static_cast<size_t>(st.st_size)));
        for (off_t at = 0; elf && at < st.st_size;) {
            const ssize_t got = read(efd, elf + at, static_cast<size_t>(st.st_size - at));
            if (got <= 0) return 1;
            at += got;
        }
        close(efd);
        size_t len = 0;
        for (int i = 2; i < argc; ++i) len += strlen(argv[i]) + 1;
        char* args = static_cast<char*>(malloc(len));
        if (!elf || !args) return 1;
        for (int i = 2, at = 0; i < argc; ++i) {
            const size_t n = strlen(argv[i]) + 1;
            memcpy(args + at, argv[i], n);
            at += static_cast<int>(n);
        }
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, ~0u, reinterpret_cast<uintptr_t>(elf), static_cast<uint32_t>(st.st_size),
                                    abi::kSpawnElfBuf | abi::kSpawnArgv | abi::kSpawnNoSwap, 2);
        sp.aux[0] = reinterpret_cast<uintptr_t>(args), sp.aux[1] = len;
        sp.aux[2] = abi::spawn_stdio(0, 1, 2);
        const int32_t pid = usr::ring_call(ring, sp);
        int status = 0;
        return pid < 0 ? (printf("spawn: %d\n", pid), 1) : waitpid(pid, &status, 0) == pid ? WEXITSTATUS(status) : 1;
    }
    if (argc >= 4 && !strcmp(argv[1], "mask")) { // <caps> <command of usertest>...: that in a child with at most these caps
        static abi::IoRing ring;
        usr::ring_init(ring);
        struct stat st{};
        const int efd = open("/bin/usertest", O_RDONLY);
        if (efd < 0 || fstat(efd, &st) != 0) return 1;
        char* elf = static_cast<char*>(malloc(static_cast<size_t>(st.st_size)));
        for (off_t at = 0; elf && at < st.st_size;) {
            const ssize_t got = read(efd, elf + at, static_cast<size_t>(st.st_size - at));
            if (got <= 0) return 1;
            at += got;
        }
        close(efd);
        char args[256];
        int n = snprintf(args, sizeof(args), "usertest");
        for (int i = 3; i < argc && n + 1 < static_cast<int>(sizeof(args)); ++i)
            n += 1 + snprintf(args + n + 1, sizeof(args) - static_cast<size_t>(n) - 1, "%s", argv[i]);
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, static_cast<uint32_t>(strtoul(argv[2], nullptr, 0)) | abi::kCapSpawn,
                                    reinterpret_cast<uintptr_t>(elf), static_cast<uint32_t>(st.st_size),
                                    abi::kSpawnElfBuf | abi::kSpawnArgv, 2);
        sp.aux[0] = reinterpret_cast<uintptr_t>(args), sp.aux[1] = static_cast<uint32_t>(n + 1);
        sp.aux[2] = abi::spawn_stdio(1, 1, 2);
        const int32_t pid = usr::ring_call(ring, sp);
        int status = 0;
        return pid < 0 ? (printf("spawn: %d\n", pid), 1) : waitpid(pid, &status, 0) == pid ? WEXITSTATUS(status) : 1;
    }
    if (argc == 3 && !strcmp(argv[1], "svc")) { // <command>: what init answers, as a kErr code
        static abi::IoRing ring;
        usr::ring_init(ring);
        const int32_t fd = usr::p9_open(ring, "/proc/svc", abi::kOpenWrite);
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(argv[2]),
                                    static_cast<uint32_t>(strlen(argv[2])), 0, 1);
        wr.flags = abi::kSqeFlagWaitReply;
        const int32_t r = fd < 0 ? fd : usr::ring_call(ring, wr);
        return printf("svc: %d\n", r), r < 0;
    }
    if (argc == 2 && !strcmp(argv[1], "family")) { // the parent sees the wait fields of its blocked child, a sibling not
        const pid_t a = fork();
        if (a == 0) _exit(sleep(5) != 0);
        if (a < 0) return 1;
        usleep(300000);
        const bool parent = shows_wait(a);
        const pid_t b = fork();
        if (b == 0) _exit(shows_wait(a) ? 1 : 0);
        int st = -1;
        const bool sibling = b > 0 && waitpid(b, &st, 0) == b && WIFEXITED(st) && WEXITSTATUS(st) == 0;
        kill(a, SIGKILL);
        waitpid(a, &st, 0);
        printf("family: parent=%s sibling=%s\n", parent ? "OK" : "FAIL", sibling ? "OK" : "FAIL");
        return !(parent && sibling);
    }
    if (argc == 4 && !strcmp(argv[1], "umask")) {
        umask(static_cast<mode_t>(strtoul(argv[2], nullptr, 8)));
        return mkdir(argv[3], 0777) != 0;
    }
    if (argc != 3 || getuid() == 0) return puts("usage, not as root: usertest <file with mode 0222> <readable file>"), 1;
    static abi::IoRing ring;
    usr::ring_init(ring);
    usr::SharedPage page(ring);
    const int32_t shm = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 0));
    if (shm <= 0) return puts("no shared memory"), 1;
    const char *drop = argv[1], *readable = argv[2];

    check("a readable file in a batch", read_in_batch(ring, static_cast<uint32_t>(shm), readable, abi::kOpenRead) > 0);
    check("read permission in a batch", read_in_batch(ring, static_cast<uint32_t>(shm), drop, abi::kOpenRead) < 0);
    check("reading a file opened for writing in a batch", read_in_batch(ring, static_cast<uint32_t>(shm), drop, abi::kOpenWrite) < 0);
    check("reading a file opened for nothing in a batch", read_in_batch(ring, static_cast<uint32_t>(shm), drop, 0) < 0);
    const int32_t fd = usr::p9_open(ring, drop, abi::kOpenWrite);
    check("opening for writing", fd >= 0);
    check("reading a file opened for writing", fd >= 0 && page.read(fd, 0) < 0);

    check("opening a file of others for nothing", usr::p9_open(ring, drop, 0) < 0);
    check("opening a device of root for nothing", usr::p9_open(ring, "/dev/blk0", 0) < 0);
    check("ending a process of root", kill(1, SIGKILL) != 0);

    const gid_t group = 0;
    check("uid 0 again", setuid(0) != 0 && getuid() != 0);
    check("gid 0", setgid(0) != 0 && getgid() != 0);
    check("another user", setuid(getuid() + 1) != 0);
    check("supplementary groups", setgroups(1, &group) != 0);
    if (!g_failed) puts("usertest: OK");
    return g_failed != 0;
}
