// Files and descriptors: many at once, shared positions, inheritance, close-on-exec, large reads and writes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/file_position.h"
#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/ioctl.h"
#include "libc/sys/mman.h"
#include "libc/sys/resource.h"
#include "libc/sys/socket.h"
#include "libc/sys/select.h"
#include "libc/sys/uio.h"
#include "libc/sys/stat.h"
#include "libc/sys/time.h"
#include "libc/sys/wait.h"
#include "libc/termios.h"
#include "libc/unistd.h"

namespace {

constexpr char kFile[] = "/ext2/tmp/filetest.txt", kText[] = "0123456789abcdef";
int g_bad = 0;

void check(bool ok, const char* what, int at) {
    if (ok) return;
    if (++g_bad <= 10) printf("[filetest] %s failed at %d, errno=%d\n", what, at, errno);
}

void files(int n) {
    int* fd = static_cast<int*>(malloc(static_cast<size_t>(n) * sizeof(int)));
    char c = 0;
    int top = 0;
    for (int i = 0; fd && i < n; ++i) {
        fd[i] = open(kFile, O_RDONLY);
        check(fd[i] >= 0, "open", i);
        if (fd[i] > top) top = fd[i];
        check(lseek(fd[i], i % 16, SEEK_SET) == i % 16, "lseek", i);
    }
    for (int i = 0; fd && i < n; ++i) check(read(fd[i], &c, 1) == 1 && c == kText[i % 16], "read", i);
    if (!fd) return;
    check(top >= n, "descriptor number", top);
    // Two descriptors of one open file have one offset.
    const int d = dup(fd[0]);
    check(d > top && read(d, &c, 1) == 1 && c == kText[1] && read(fd[0], &c, 1) == 1 && c == kText[2], "dup", d);
    const int far = top + 300;
    check(dup2(fd[0], far) == far && close(fd[0]) == 0 && read(far, &c, 1) == 1 && c == kText[3], "dup2", far);
    close(far);
    close(d);
    check(read(far, &c, 1) < 0 && close(far) < 0, "closed descriptor", far);
    check(close(-1) < 0 && errno == EBADF && read(-1, &c, 1) < 0 && dup(-1) < 0, "negative descriptor", -1);
    for (int i = 1; i < n; ++i) close(fd[i]);
    free(fd);
}

void pipes(int n) {
    const auto count = static_cast<size_t>(n);
    int(*p)[2] = static_cast<int(*)[2]>(calloc(count, sizeof(*p)));
    auto* set = static_cast<struct pollfd*>(calloc(count, sizeof(struct pollfd)));
    char c = 0;
    for (int i = 0; p && set && i < n; ++i) {
        check(pipe(p[i]) == 0, "pipe", i);
        set[i].fd = p[i][0];
        set[i].events = POLLIN;
    }
    if (!p || !set) return check(false, "memory for pipes", n);
    check(poll(set, static_cast<nfds_t>(n), 0) == 0, "poll of empty pipes", n);
    // The child answers through every third inherited pipe.
    const pid_t pid = fork();
    if (pid == 0) {
        for (int i = 0; i < n; i += 3) {
            c = static_cast<char>(i);
            if (write(p[i][1], &c, 1) != 1) _exit(1);
        }
        _exit(0);
    }
    int st = -1;
    check(pid > 0 && waitpid(pid, &st, 0) == pid && st == 0, "child", st);
    check(poll(set, static_cast<nfds_t>(n), 1000) == (n + 2) / 3, "poll", n);
    for (int i = 0; i < n; ++i) {
        const bool written = i % 3 == 0;
        check(((set[i].revents & POLLIN) != 0) == written, "poll result", i);
        if (written) check(read(p[i][0], &c, 1) == 1 && c == static_cast<char>(i), "pipe data", i);
        close(p[i][0]);
        close(p[i][1]);
    }
    free(set);
    free(p);
}

// Sockets between files: either kind keeps its meaning whatever its number is.
void sockets(int n) {
    for (int round = 0; round < n; ++round) {
        const int f = open(kFile, O_RDONLY), s = socket(AF_INET, SOCK_DGRAM, 0), g = open(kFile, O_RDONLY);
        char c = 0;
        struct pollfd p = {s, POLLOUT, 0};
        check(f >= 0 && s >= 0 && g >= 0, "socket", round);
        check(read(f, &c, 1) == 1 && c == kText[0] && read(g, &c, 1) == 1 && c == kText[0], "file beside a socket", round);
        check(poll(&p, 1, 0) == 1 && lseek(s, 0, SEEK_SET) < 0, "poll of a socket", round);
        check(close(s) == 0 && close(f) == 0 && close(g) == 0, "close", round);
    }
}

constexpr size_t kLarge = 10000;

bool fails(ssize_t r, int error) { return r == -1 && errno == error; }

void metadata_and_locks() {
    constexpr char path[] = "/ext2/tmp/record.lock", link[] = "/ext2/tmp/record.link";
    const int fd = open(path, O_CREAT | O_RDWR | O_TRUNC, 0644);
    check(fd >= 0, "create lock file", fd);
    if (fd < 0) return;
    const timeval times[] = {{123456, 0}, {234567, 0}};
    struct stat a{}, b{};
    check(fchmod(fd, 0600) == 0 && fchown(fd, getuid(), getgid()) == 0 && utimes(path, times) == 0 &&
          stat(path, &a) == 0 && fstat(fd, &b) == 0 && a.st_dev && a.st_dev == b.st_dev && a.st_ino &&
          a.st_ino == b.st_ino && a.st_nlink == 1 && a.st_blksize && (a.st_mode & 0777) == 0600 &&
          b.st_atime == 123456 && b.st_mtime == 234567, "file attributes", fd);
    char target[8] = {};
    unlink(link);
    check(symlink("record.lock", link) == 0 && lstat(link, &b) == 0 && S_ISLNK(b.st_mode) &&
          stat(link, &b) == 0 && b.st_ino == a.st_ino && readlink(link, target, 6) == 6 &&
          memcmp(target, "record", 6) == 0 && fails(readlink(path, target, sizeof(target)), EINVAL), "readlink", fd);
    unlink(link);

    // SQLite's locking bytes are beyond EOF. Split an exclusive range,
    // then check the hole and both fragments from another process.
    constexpr off_t start = 0x40000000;
    struct flock range{F_WRLCK, SEEK_SET, start, 512, 0};
    check(fcntl(fd, F_SETLK, &range) == 0, "write lock", fd);
    range = {F_UNLCK, SEEK_SET, start + 1, 1, 0};
    check(fcntl(fd, F_SETLK, &range) == 0, "split lock", fd);
    const pid_t owner = getpid();
    const pid_t child = fork();
    if (child == 0) {
        const int other = open(path, O_RDWR);
        struct flock q{F_RDLCK, SEEK_SET, start, 1, 0};
        if (fcntl(other, F_GETLK, &q) || q.l_type != F_WRLCK || q.l_pid != owner || q.l_len != 1) _exit(1);
        q = {F_WRLCK, SEEK_SET, start + 1, 1, 0};
        if (fcntl(other, F_SETLK, &q)) _exit(2);
        q.l_start++;
        if (!fails(fcntl(other, F_SETLK, &q), EAGAIN)) _exit(3);
        _exit(0);
    }
    int status = -1;
    check(child > 0 && waitpid(child, &status, 0) == child && !status, "conflicting lock", status);
    const int copy = dup(fd);
    check(copy >= 0 && close(copy) == 0, "close duplicate", copy);
    const pid_t next = fork();
    if (next == 0) {
        struct flock q{F_WRLCK, SEEK_SET, 0, 0, 0};
        _exit(fcntl(fd, F_SETLK, &q) != 0);
    }
    check(next > 0 && waitpid(next, &status, 0) == next && !status, "release on close", status);
    range = {F_WRLCK, SEEK_SET, 0, 0, 0};
    check(fcntl(fd, F_SETLK, &range) == 0 && fsync(fd) == 0, "release on exit", fd);
    check(unlink(path) == 0 && fstat(fd, &a) == 0 && !a.st_nlink, "unlinked inode", fd);
    close(fd);
}

void mapped_lifetime() {
    constexpr char path[] = "/ext2/tmp/filetest.lifetime";
    const size_t page = sysconf(_SC_PAGESIZE);
    const int fd = open(path, O_CREAT | O_TRUNC | O_RDWR, 0644);
    if (fd < 0) return check(false, "create mapped file", errno);
    check(ftruncate(fd, 2 * page) == 0, "size mapped file", errno);
    auto* p = static_cast<char*>(mmap(nullptr, 2 * page, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
    if (p != MAP_FAILED) {
        p[0] = 'a';
        p[page - 1] = p[page] = p[2 * page - 1] = 'b';
        check(ftruncate(fd, page - 1) == 0 && p[0] == 'a' && !p[page - 1] && !p[page] && !p[2 * page - 1],
              "truncate clears mapped tail", errno);
        check(msync(p, 2 * page, MS_SYNC) == 0 && lseek(fd, 0, SEEK_END) == static_cast<off_t>(page - 1),
              "sync preserves truncated size", errno);
        char c = 'x';
        check(ftruncate(fd, 2 * page) == 0 && pread(fd, &c, 1, page) == 1 && !c && !p[page],
              "regrow without stale data", errno);
        check(unlink(path) == 0, "unlink mapped file", errno);
        p[0] = 'c';
        check(pread(fd, &c, 1, 0) == 1 && c == 'c', "unlinked mapped inode", errno);
        close(fd);
        // A new file may reuse the inode. Late stores must stay on the old frames.
        const int other = open(path, O_CREAT | O_EXCL | O_RDWR, 0644);
        check(other >= 0 && write(other, "d", 1) == 1 && p[0] == 'c', "replace mapped file", errno);
        p[0] = 'e';
        check(msync(p, 2 * page, MS_SYNC) == 0, "sync detached mapping", errno);
        check(munmap(p, 2 * page) == 0 && pread(other, &c, 1, 0) == 1 && c == 'd', "replacement unchanged", errno);
        if (other >= 0) close(other);
    } else {
        check(false, "map lifetime", errno);
        close(fd);
    }
    unlink(path);
}

void mapped_writers(int fd, size_t page) {
    auto* p = static_cast<char*>(mmap(nullptr, page, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
    if (p == MAP_FAILED) return check(false, "map writers", errno);
    int ready[2];
    if (pipe(ready) == 0) {
        const pid_t child = fork();
        if (!child) {
            close(ready[0]);
            if (write(ready[1], "x", 1) != 1) _exit(1);
            for (size_t i = 1; i < page; i += 2) p[i] = 'b';
            _exit(msync(p, page, MS_SYNC) != 0);
        }
        close(ready[1]);
        char token;
        check(read(ready[0], &token, 1) == 1, "start mapped writers", errno);
        close(ready[0]);
        for (size_t i = 0; i < page; i += 2) p[i] = 'a';
        int status = -1;
        check(child > 0 && waitpid(child, &status, 0) == child && !status, "mapped writer exit", status);
    } else check(false, "mapped writer pipe", errno);
    check(msync(p, page, MS_SYNC) == 0, "sync writers", errno);
    check(munmap(p, page) == 0, "unmap writers", errno);
    char buf[256];
    for (size_t off = 0; off < page; off += sizeof(buf)) {
        if (pread(fd, buf, sizeof(buf), off) != sizeof(buf)) return check(false, "read writers", off);
        for (size_t i = 0; i < sizeof(buf); ++i)
            if (buf[i] != (i % 2 ? 'b' : 'a')) return check(false, "lost mapped write", off + i);
    }
}

int shm_pages() {
    char buf[512];
    const ssize_t n = readfile(AT_FDCWD, "/proc/meminfo", buf, sizeof(buf) - 1, 0);
    if (n <= 0) return -1;
    buf[n] = 0;
    const char* field = strstr(buf, " shm_pages=");
    return field ? atoi(field + sizeof(" shm_pages=") - 1) : -1;
}

void mapped_exit(int count) {
    constexpr char path[] = "/ext2/tmp/filetest.exit";
    const size_t page = sysconf(_SC_PAGESIZE);
    const int fd = open(path, O_CREAT | O_TRUNC | O_RDWR, 0644);
    if (fd < 0) return check(false, "create exit file", errno);
    // Keep the file sparse. Each child pins a batch of distinct frames and
    // dirties just one. Leave both mappings live at exit, without msync.
    check(ftruncate(fd, count * page) == 0, "size exit file", errno);
    mapped_writers(fd, page);
    const int before = shm_pages();
    check(before >= 0, "read SHM usage", before);
    for (int round = 0; round < 4; ++round) {
        const pid_t child = fork();
        if (!child) {
            auto* p = static_cast<char*>(mmap(nullptr, count * page, PROT_READ, MAP_SHARED, fd, 0));
            auto* q = static_cast<char*>(mmap(nullptr, page, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
            if (p == MAP_FAILED || q == MAP_FAILED) _exit(1);
            if (shm_pages() < before + count / 2) _exit(2);
            for (int i = 1; i < count; ++i) if (p[i * page]) _exit(3);
            q[0] = '0' + round;
            _exit(p[0] != q[0]);
        }
        int status = -1;
        check(child > 0 && waitpid(child, &status, 0) == child && !status, "exit with live mappings", status);
        char c;
        check(pread(fd, &c, 1, 0) == 1 && c == '0' + round, "exit writeback", round);
        // Release notifications are asynchronous. Allow unrelated SHM activity.
        int after = shm_pages();
        for (int i = 0; i < 100 && after > before + 16; ++i) {
            usleep(10000);
            after = shm_pages();
        }
        check(after >= 0 && after <= before + 16, "release mapped frames on exit", after);
    }
    close(fd);
    unlink(path);
}

void mapped_files() {
    constexpr char path[] = "/ext2/tmp/filetest.map";
    const size_t page = sysconf(_SC_PAGESIZE);
    const int fd = open(path, O_CREAT | O_TRUNC | O_RDWR, 0644);
    check(fd >= 0 && ftruncate(fd, 2 * page) == 0 && pwrite(fd, "a", 1, page) == 1, "map setup", fd);
    if (fd < 0) return;
    const int rd = open(path, O_RDONLY);
    const int rw = PROT_READ | PROT_WRITE;
    check(mmap(nullptr, page, rw, MAP_SHARED, rd, 0) == MAP_FAILED && errno == EACCES, "read-only mapping rights", rd);
    check(mmap(nullptr, page, rw, MAP_SHARED, fd, 1) == MAP_FAILED && errno == EINVAL, "unaligned mapping", fd);
    auto* a = static_cast<char*>(mmap(nullptr, 2 * page, rw, MAP_SHARED, fd, 0));
    auto* b = static_cast<char*>(mmap(nullptr, page, PROT_READ, MAP_SHARED, rd, page));
    auto* c = static_cast<char*>(mmap(nullptr, page, rw, MAP_PRIVATE, rd, page));
    check(a != MAP_FAILED && b != MAP_FAILED && c != MAP_FAILED, "file mmap", errno);
    if (a != MAP_FAILED && b != MAP_FAILED && c != MAP_FAILED) {
        check(a[page] == 'a' && *b == 'a' && *c == 'a', "map contents", fd);
        *c = 'p';
        a[page] = 'b';
        char value = 0;
        check(*b == 'b' && pread(fd, &value, 1, page) == 1 && value == 'b', "mapped read", fd);
        check(pwrite(fd, "c", 1, page) == 1 && *b == 'c' && *c == 'p', "mapped write", fd);
        check(mprotect(b, page, rw) == -1 && errno == EACCES, "read-only alias", rd);
        const pid_t child = fork();
        if (!child) {
            const int other = open(path, O_RDWR);
            auto* x = static_cast<char*>(mmap(nullptr, page, rw, MAP_SHARED, other, page));
            if (x == MAP_FAILED || *x != 'c') _exit(1);
            *x = 'd';
            _exit(0);
        }
        int status = -1;
        check(child > 0 && waitpid(child, &status, 0) == child && !status && *b == 'd', "shared file after fork", status);
    }
    close(rd);
    close(fd);
    if (b != MAP_FAILED) munmap(b, page);
    if (c != MAP_FAILED) munmap(c, page);
    if (a != MAP_FAILED) {
        check(munmap(a, page) == 0, "partial unmap", errno);
        a[page] = 'e';
        check(msync(a + page, page, MS_SYNC) == 0 && munmap(a + page, page) == 0, "sync after close", errno);
        const int in = open(path, O_RDONLY);
        char value = 0;
        check(in >= 0 && pread(in, &value, 1, page) == 1 && value == 'e', "mapped writeback", in);
        close(in);
    }
    unlink(path);
}

void large() {
    static char out[kLarge], in[kLarge + 1];
    for (size_t i = 0; i < kLarge; ++i) out[i] = static_cast<char>(i % 64 == 63 ? '\n' : 'a' + i / 64 % 26);
    const int fd = open(kFile, O_RDWR | O_CREAT | O_TRUNC, 0644);
    ssize_t n = pwrite(fd, out, kLarge, 0);
    check(n == static_cast<ssize_t>(kLarge), "pwrite of 10000 bytes", static_cast<int>(n));
    n = pread(fd, in, sizeof(in), 0);
    check(n == static_cast<ssize_t>(kLarge) && memcmp(in, out, kLarge) == 0, "pread of 10000 bytes", static_cast<int>(n));
    n = pread(fd, in, 5000, 3000);
    check(n == 5000 && memcmp(in, out + 3000, 5000) == 0, "pread at an offset", static_cast<int>(n));
    check(read(fd, in, 1) == 1 && in[0] == out[0], "position after pwrite and pread", 0);
    close(fd);
    errno = 0;
    check(fails(pwrite(fd, out, kLarge, 0), EBADF) && fails(write(fd, out, 1), EBADF) && fails(pread(fd, in, kLarge, 0), EBADF), "closed file", errno);
    const int ro = open(kFile, O_RDONLY);
    errno = 0;
    check(pwrite(ro, out, kLarge, 0) == -1 && errno != 0, "pwrite without the right to write", errno);
    close(ro);

    check(writefile(AT_FDCWD, kFile, out, 5000, 0) == 5000 && readfile(AT_FDCWD, kFile, in, kLarge, 0) == 5000 && memcmp(in, out, 5000) == 0, "writefile and readfile", 5000);
    check(fails(readfile(AT_FDCWD, "/ext2/tmp/none", in, 10, 0), ENOENT), "readfile without the file", errno);
    FILE* f = fopen(kFile, "w");
    const size_t put = f ? fwrite(out, 1, kLarge, f) : 0;
    if (f) fclose(f);
    f = fopen(kFile, "r");
    size_t lines = 0;
    while (f && fgets(in, 100, f) && memcmp(in, out + 64 * lines, strlen(in)) == 0) ++lines;
    check(put == kLarge && lines == (kLarge + 63) / 64 && f && feof(f) && !ferror(f), "lines of a stream", static_cast<int>(lines));
    if (f) fclose(f);

    int p[2];
    check(pipe(p) == 0 && fails(pwrite(p[1], out, 10, 0), ESPIPE) && fails(pread(p[0], in, 10, 0), ESPIPE) && fails(lseek(p[0], 0, SEEK_CUR), ESPIPE), "pipe without a position", errno);
    close(p[0]), close(p[1]);

    char* value = in;
    memset(value, 'v', 3000);
    value[3000] = '\0';
    const bool had_path = getenv("PATH") != nullptr;
    const bool set = setenv("FILETEST", value, 1) == 0;
    const char* got = getenv("FILETEST");
    check(set && got && strcmp(got, value) == 0 && had_path == (getenv("PATH") != nullptr), "long environment", got ? static_cast<int>(strlen(got)) : -1);
}

void environment() {
    constexpr char kValue[] = " two  words\tand\na = more ";
    const auto is = [](const char* name, const char* want) {
        const char* v = getenv(name);
        return v && want ? strcmp(v, want) == 0 : !v && !want;
    };
    check(setenv("SPACES", kValue, 0) == 0 && is("SPACES", kValue), "value with spaces", errno);
    check(setenv("SPACES", "x", 0) == 0 && is("SPACES", kValue), "setenv without overwriting", errno);
    check(setenv("SPACE", "", 1) == 0 && is("SPACE", "") && is("SPACES", kValue), "empty value", errno);
    check(setenv("SPACES", "y z", 1) == 0 && is("SPACES", "y z"), "setenv of a new value", errno);
    check(unsetenv("SPACES") == 0 && is("SPACES", nullptr) && is("SPACE", "") && unsetenv("SPACES") == 0, "unsetenv", errno);
    check(fails(setenv("", "x", 1), EINVAL) && fails(setenv("A=B", "x", 1), EINVAL) && fails(unsetenv("A=B"), EINVAL), "name of no variable", errno);
    unsetenv("SPACE");
}

void vector_io() {
    int p[2];
    if (pipe(p) < 0) { check(false, "pipe for readv", errno); return; }
    char a[] = "abc", b[] = "def";
    const iovec out[] = {{a, 3}, {nullptr, 0}, {b, 3}};
    char buf[8] = {};
    const iovec in[] = {{buf, 2}, {buf + 3, 5}};
    const iovec overflow[] = {{buf, SSIZE_MAX}, {buf, 1}};
    check(writev(p[1], overflow, 2) == -1 && errno == EINVAL, "writev overflow", errno);
    check(readv(p[0], in, IOV_MAX + 1) == -1 && errno == EINVAL, "readv count", errno);
    check(writev(p[1], nullptr, 0) == 0 && readv(p[0], out + 1, 1) == 0, "empty vectors", errno);

    fd_set r, w, e;
    FD_ZERO(&r);
    FD_ZERO(&w);
    FD_SET(p[0], &r);
    FD_SET(p[1], &w);
    const int nfds = (p[0] > p[1] ? p[0] : p[1]) + 1;
    timeval now = {};
    check(select(nfds, &r, &w, nullptr, &now) == 1 && !FD_ISSET(p[0], &r) && FD_ISSET(p[1], &w),
          "select empty pipe", errno);
    FD_SET(p[0], &r);
    timeval wait = {0, 1000};
    check(select(nfds, &r, nullptr, nullptr, &wait) == 0 && !FD_ISSET(p[0], &r), "select timeout", errno);
    timeval bad = {0, 1000000};
    check(select(0, nullptr, nullptr, nullptr, &bad) == -1 && errno == EINVAL, "select invalid usec", errno);
    check(writev(p[1], out, 3) == 6, "writev pipe", errno);
    FD_SET(p[0], &r);
    timeval long_wait = {INT64_MAX, 0};
    check(select(nfds, &r, &w, nullptr, &long_wait) == 2 && FD_ISSET(p[0], &r) && FD_ISSET(p[1], &w),
          "select both pipe ends", errno);
    check(readv(p[0], in, 2) == 6 && !memcmp(buf, "ab\0cdef", 8), "short readv across vectors", errno);
    close(p[1]);
    check(select(nfds, &r, nullptr, nullptr, &now) == 1 && FD_ISSET(p[0], &r) && readv(p[0], in, 2) == 0,
          "select and readv at EOF", errno);
    FD_ZERO(&e);
    FD_SET(p[1], &e);
    check(select(nfds, nullptr, nullptr, &e, &now) == -1 && errno == EBADF, "select invalid exception fd", errno);
    close(p[0]);
}

void stream_offsets(const char* dir) {
    char path[128];
    snprintf(path, sizeof(path), "%s/filetest.off", dir);
    FILE* f = fopen64(path, "w+");
    if (!f) { check(false, "fopen64", errno); return; }
    const int fd = fileno(f);
    char data[600], copy[600];
    for (size_t i = 0; i < sizeof(data); ++i) data[i] = static_cast<char>(i);
    iovec out[] = {{data, 100}, {data + 100, 500}};
    iovec in[] = {{copy, 500}, {copy + 500, 100}};
    check(writev(fd, out, 2) == 600 && ftello(f) == 600 && fseeko(f, 0, SEEK_SET) == 0 &&
          readv(fd, in, 2) == 600 && !memcmp(copy, data, 600), "vector file transfer", errno);
    rewind(f);
    check(fgetc(f) == 0 && fgetc(f) == 1 && ungetc(1, f) == 1 && ftello64(f) == 1 &&
          fseeko64(f, 2, SEEK_CUR) == 0 && fgetc(f) == 3, "relative buffered seek", errno);
    check(fseeko(f, 0, SEEK_END) == 0 && fgetc(f) == EOF && feof(f), "stream end", errno);
    constexpr off_t large = (static_cast<off_t>(1) << 32) + 37;
    check(fseeko64(f, large, SEEK_SET) == 0 && !feof(f) && ftello(f) == large &&
          fseeko(f, -1, SEEK_CUR) == 0 && ftello64(f) == large - 1, "64-bit position", errno);
    if (sizeof(long) < sizeof(off_t))
        check(ftell(f) == -1 && errno == EOVERFLOW, "ftell on a large file position", errno);
    check(fseeko(f, INT64_MAX, SEEK_CUR) == -1 && errno == EOVERFLOW && ftello(f) == large - 1,
          "seek overflow preserves position", errno);
    fclose(f);
    unlink(path);
}

void creation(const char* dir) {
    char path[64];
    snprintf(path, sizeof(path), "%s/filetest.new", dir);
    unlink(path);
    struct stat none = {};
    check(fails(open(path, O_WRONLY), ENOENT) && fails(open(path, O_RDWR | O_TRUNC | O_APPEND), ENOENT) &&
          fails(stat(path, &none), ENOENT), "open of no file without O_CREAT", errno);
    const int first = open(path, O_WRONLY | O_CREAT | O_EXCL, 0644);
    check(first >= 0 && write(first, "x", 1) == 1 && close(first) == 0, "O_EXCL of a new file", first);
    errno = 0;
    check(fails(open(path, O_WRONLY | O_CREAT | O_EXCL | O_TRUNC, 0644), EEXIST), "O_EXCL of an existing file", errno);
    check(fails(open(dir, O_RDONLY | O_CREAT | O_EXCL, 0644), EEXIST), "O_EXCL of a directory", errno);
    errno = 0;
    FILE* existing = fopen(path, "wbx");
    check(!existing && errno == EEXIST, "fopen with x of an existing file", errno);
    if (existing) fclose(existing);
    struct stat st = {};
    check(stat(path, &st) == 0 && st.st_size == 1, "the file after O_EXCL", static_cast<int>(st.st_size));
    const int again = open(path, O_WRONLY | O_CREAT, 0644);
    check(again >= 0 && close(again) == 0 && unlink(path) == 0, "without O_EXCL", again);
    FILE* created = fopen(path, "w+x");
    check(created && fclose(created) == 0 && unlink(path) == 0, "fopen with x of a new file", errno);
}

// A terminal takes as much as fits: a short count, then EAGAIN.
void short_write() {
    const int ctl = open("/dev/pts/1/ctl", O_WRONLY), master = open("/dev/pts/1/master", O_RDWR | O_NONBLOCK);
    constexpr size_t kSize = 100000;
    char* text = static_cast<char*>(calloc(kSize, 1));
    if (ctl < 0 || master < 0 || !text || write(ctl, "reset", 5) != 5 || write(ctl, "rawon", 5) != 5) return check(false, "terminal", ctl);
    const ssize_t n = write(master, text, kSize);
    check(n > 4096 && n < static_cast<ssize_t>(kSize), "short write", static_cast<int>(n));
    errno = 0;
    check(fails(write(master, text, kSize), EAGAIN) && fails(write(master, text, 1), EAGAIN), "write to a full terminal", errno);
    write(ctl, "reset", 5);
    free(text);
    close(ctl), close(master);
}

int flag(int fd) { return fcntl(fd, F_GETFD); }

// The other program: argv has the descriptors it must have, and those it must not have after "-".
int after_exec(int argc, char** argv) {
    bool open = true;
    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "-") == 0) open = false;
        else if (flag(atoi(argv[i])) != (open ? 0 : -1)) return i;
    }
    return 0;
}

constexpr char kProgram[] = "/boot/filetest";

int run(char* const argv[]) {
    const pid_t pid = fork();
    if (pid == 0) {
        execv(kProgram, argv);
        _exit(100);
    }
    int st = -1;
    return waitpid(pid, &st, 0) == pid ? st : -1;
}

// The other program: its argument i is a letter of i % 50 copies, the last has spaces and the one before nothing.
constexpr int kArgs = 300;

size_t argument(int i, char* out) {
    if (i == kArgs - 1) return strlen(strcpy(out, " two  words "));
    const size_t n = i == kArgs - 2 ? 0 : static_cast<size_t>(i % 50);
    memset(out, 'a' + i % 26, n);
    out[n] = '\0';
    return n;
}

int long_arguments(int argc, char** argv) {
    char want[64];
    for (int i = 2; i < argc; ++i) {
        (void)argument(i, want);
        if (strcmp(argv[i], want) != 0) return 1;
    }
    const char *env = getenv("LONG"), *last = getenv("LAST");
    return argc != kArgs ? 2 : !env || strlen(env) != 2000 ? 3 : !last || strcmp(last, " 1  2 ") != 0 ? 4 : getenv("PATH") ? 5 : 0;
}

void arguments() {
    static char text[kArgs][64], env[2006] = "LONG=";
    static char* argv[kArgs + 1];
    for (int i = 2; i < kArgs; ++i) (void)argument(i, text[i]), argv[i] = text[i];
    argv[0] = strcpy(text[0], "filetest"), argv[1] = strcpy(text[1], "--arguments");
    memset(env + 5, 'e', 2000);
    char* const envp[] = {env, const_cast<char*>("LAST= 1  2 "), nullptr};
    const pid_t pid = fork();
    if (pid == 0) {
        execve(kProgram, argv, envp);
        _exit(100);
    }
    int st = -1;
    check(pid > 0 && waitpid(pid, &st, 0) == pid && st == 0, "arguments of the other program", st);

    constexpr size_t kTooLong = 16u << 20;
    auto* big = static_cast<char*>(malloc(kTooLong + 1));
    if (!big) return check(false, "memory for an argument", 0);
    memset(big, 'x', kTooLong);
    big[kTooLong] = '\0';
    char* const huge[] = {argv[0], big, nullptr};
    check(fails(execve(kProgram, huge, nullptr), E2BIG), "too long an argument", errno);
    check(fails(execve(kProgram, huge, envp), E2BIG) && getenv("LAST") == nullptr && getenv("FILETEST") != nullptr, "environment after a failed exec", errno);
    check(fails(execve("/boot/none", argv, envp), ENOENT), "exec of no file", errno);
    check(mkdir("/ext2/tmp/filetest.dir", 0755) == 0 && fails(execve("/ext2/tmp/filetest.dir", argv, envp), EACCES), "exec of a directory", errno);
    rmdir("/ext2/tmp/filetest.dir");
    free(big);
}

// Everything that system() writes into a pipe or terminal in place of descriptor to, with what is given as its input
bool system_gives(const char* command, int to, int out, int in, const char* input, const char* want) {
    int given[2];
    if (pipe(given) != 0) return false;
    write(given[1], input, strlen(input));
    close(given[1]);
    const int kept[2] = {dup(0), dup(to)};
    dup2(given[0], 0), dup2(out, to);
    const int st = system(command);
    dup2(kept[0], 0), dup2(kept[1], to);
    close(kept[0]), close(kept[1]), close(given[0]);
    char got[600] = {};
    size_t n = 0;
    struct pollfd p = {in, POLLIN, 0};
    while (n + 1 < sizeof(got) && poll(&p, 1, 0) == 1 && (p.revents & POLLIN)) {
        const ssize_t r = read(in, got + n, sizeof(got) - 1 - n);
        if (r <= 0) break;
        n += static_cast<size_t>(r);
    }
    if (st == 0 && strcmp(got, want) == 0) return true;
    printf("[filetest] system(%s) status %d gave: %s\n", command, st, got);
    return false;
}

// The other program: copies its input to descriptor argv[2], then writes its other arguments there.
int copy(int argc, char** argv) {
    const int to = atoi(argv[2]);
    char buf[64];
    for (ssize_t n; (n = read(0, buf, sizeof(buf))) > 0;) if (write(to, buf, static_cast<size_t>(n)) != n) return 1;
    for (int i = 3; i < argc; ++i) if (write(to, argv[i], strlen(argv[i])) < 0 || write(to, "\n", 1) != 1) return 1;
    return 0;
}

void shell_command() {
    int p[2];
    if (pipe(p) != 0) return check(false, "pipe for system", errno);
    check(system_gives("/boot/filetest --copy 1", 1, p[1], p[0], "some input\n", "some input\n"), "input and output of system", 1);
    check(system_gives("/boot/filetest --copy 2 err", 2, p[1], p[0], "", "err\n"), "errors of system", 2);
    check(system_gives("/boot/filetest --copy 1 'two  words' | /boot/filetest --copy 1 end", 1, p[1], p[0], "in\n", "in\ntwo  words\nend\n"), "pipeline of system", 1);
    char command[500] = "/boot/filetest --copy 1 ", want[400] = {};
    memset(want, 'w', 350);
    strcat(command, want), strcat(want, "\n");
    check(system_gives(command, 1, p[1], p[0], "", want), "long command of system", 350);
    check(WEXITSTATUS(system("/boot/filetest --copy")) != 0, "status of system", 0);
    close(p[0]), close(p[1]);
    const int ctl = open("/dev/pts/1/ctl", O_WRONLY), master = open("/dev/pts/1/master", O_RDWR), slave = open("/dev/pts/1/slave", O_RDWR);
    check(ctl >= 0 && master >= 0 && slave >= 0 && write(ctl, "reset", 5) == 5, "terminal for system", ctl);
    check(system_gives("/boot/filetest --copy 1 one; /boot/filetest --copy 1 two | /boot/filetest --copy 1", 1, slave, master, "", "one\ntwo\n"), "system in a terminal", 1);
    write(ctl, "reset", 5);
    close(slave), close(master), close(ctl);
}

// The text of a file, from malloc
char* contents(const char* path, size_t* len = nullptr) {
    const int fd = open(path, O_RDONLY);
    struct stat st = {};
    if (fd < 0 || fstat(fd, &st) != 0) return nullptr;
    auto* text = static_cast<char*>(calloc(st.st_size + 1u, 1));
    const ssize_t n = text ? read(fd, text, st.st_size) : -1;
    close(fd);
    if (len) *len = n > 0 ? static_cast<size_t>(n) : 0;
    return text;
}

bool holds(const char* path, const char* want) {
    char* text = contents(path);
    const bool ok = text && strcmp(text, want) == 0;
    if (!ok) printf("[filetest] %s has: %s\n", path, text ? text : "nothing");
    free(text);
    return ok;
}

// Runs fn in n processes at once; the sum of their results
template <typename Fn>
int in_processes(int n, Fn fn) {
    int sum = 0;
    for (int i = 0; i < n; ++i) {
        const pid_t pid = fork();
        if (pid == 0) _exit(fn(i));
        if (pid < 0) ++sum;
    }
    for (int i = 0, st = 0; i < n && wait(&st) > 0; ++i) sum += st != 0;
    return sum;
}

// system() with files as its standard streams
int system_with(const char* command, int in, int out) {
    const int kept[3] = {dup(0), dup(1), dup(2)};
    dup2(in, 0), dup2(out, 1), dup2(out, 2);
    const int st = system(command);
    for (int i = 0; i < 3; ++i) dup2(kept[i], i), close(kept[i]);
    return st;
}

abi::IoRing g_handler_ring;
int g_handler_fd = -1;
volatile int* g_handled; // shared with the parent
[[noreturn]] void write_in_handler(uintptr_t) {
    (void)usr::write_all(g_handler_ring, g_handler_fd, "h", 1);
    *g_handled = *g_handled + 1;
    for (;;) (void)usr::ring_call(g_handler_ring, usr::make_sqe(abi::OpCode::kSigReturn, 0, 0, 0, 0, 0));
}

// Whether only zeros are in n bytes of the file from `at` on.
bool zeros(int fd, off_t at, size_t n) {
    char b[512];
    for (size_t done = 0; done < n;) {
        const size_t want = n - done < sizeof(b) ? n - done : sizeof(b);
        if (lseek(fd, at + static_cast<off_t>(done), SEEK_SET) < 0 || read(fd, b, want) != static_cast<ssize_t>(want)) return false;
        for (size_t i = 0; i < want; ++i) if (b[i] != 0) return false;
        done += want;
    }
    return true;
}

// Sizes set by one open file and seen by another.
void sizes(const char* dir) {
    char path[64], c = 0;
    snprintf(path, sizeof(path), "%s/filetest.siz", dir);
    const int a = open(path, O_RDWR | O_CREAT | O_TRUNC, 0644), b = open(path, O_RDWR);
    static char block[3000];
    memset(block, 'x', sizeof(block));
    check(write(a, block, sizeof(block)) == 3000 && lseek(b, 0, SEEK_END) == 3000, "size after a write", b);
    check(ftruncate(b, 700) == 0 && lseek(a, 0, SEEK_END) == 700 && ftruncate(a, 2500) == 0 && zeros(b, 700, 1800), "ftruncate", errno);
    check(pread(b, &c, 1, 699) == 1 && c == 'x', "what ftruncate leaves", c);
    check(lseek(a, 5000, SEEK_SET) == 5000 && write(a, "y", 1) == 1 && zeros(b, 700, 4300) && read(b, &c, 1) == 1 && c == 'y', "write behind the end", c);
    // A sparse ext2 file crosses the old 28-bit stat reply boundary without filling the disk.
    if (strncmp(dir, "/ext2/", 6) == 0) {
        constexpr off_t at = 1u << 28;
        struct stat st{};
        check(pwrite(a, "z", 1, at) == 1 && stat(path, &st) == 0 && st.st_size == at + 1 &&
              fstat(b, &st) == 0 && st.st_size == at + 1 && lseek(b, 0, SEEK_END) == at + 1 &&
              pread(b, &c, 1, at) == 1 && c == 'z', "ext2 size beyond 256 MiB", errno);
    }
    const int d = open(path, O_RDWR | O_TRUNC);
    check(lseek(a, 0, SEEK_END) == 0 && read(a, &c, 1) == 0 && write(a, "new", 3) == 3 && holds(path, "new"), "file emptied by another open", d);
    close(d);
    check(rename(path, path) == 0 && holds(path, "new"), "rename to the same name", errno);
    close(a);
    close(b);
    unlink(path);
}

// Deletes files it has open and waits: for tests of what is left after the machine stops.
int hold(int argc, char** argv) {
    for (int i = 2; i < argc; ++i) {
        const int fd = open(argv[i], O_RDWR | O_CREAT, 0644);
        if (fd < 0 || write(fd, argv[i], strlen(argv[i])) < 0 || unlink(argv[i]) != 0) return 1;
    }
    printf("[filetest] holds %d deleted files\n", argc - 2);
    for (;;) usleep(100000);
}

// What the file system says about its free space, empty where it has no such file.
void space(const char* dir, char (&text)[128]) {
    const int fd = strncmp(dir, "/ext2", 5) == 0 ? open("/ext2/.statfs", O_RDONLY) : -1;
    const ssize_t n = fd >= 0 ? read(fd, text, sizeof(text) - 1) : 0;
    text[n > 0 ? n : 0] = '\0';
    if (fd >= 0) close(fd);
}

// Open files whose name is gone or belongs to another file.
void deleted(const char* dir) {
    char path[64], other[64], c = 0;
    snprintf(path, sizeof(path), "%s/filetest.siz", dir);
    snprintf(other, sizeof(other), "%s/filetest.oth", dir);
    unlink(path);
    unlink(other);
    char before[128], after[128];
    usleep(300000); // for the closes of the checks before this one
    space(dir, before);
    const int a = open(path, O_RDWR | O_CREAT | O_TRUNC, 0644), b = open(path, O_RDWR);
    static char block[3000];
    check(write(a, "new", 3) == 3 && unlink(path) == 0 && lseek(a, 0, SEEK_SET) == 0 && write(a, "gone", 4) == 4, "write to a deleted file", errno);
    const int e = open(path, O_RDWR | O_CREAT | O_EXCL, 0644);
    check(write(e, block, sizeof(block)) == 3000 && lseek(b, 1, SEEK_SET) == 1 && read(b, &c, 1) == 1 && c == 'o', "a deleted file beside a new one", c);
    const int o = open(other, O_RDWR | O_CREAT | O_TRUNC, 0644);
    check(write(o, "old", 3) == 3 && rename(path, other) == 0 && lseek(o, 0, SEEK_SET) == 0 && read(o, &c, 1) == 1 && c == 'o' && lseek(e, 0, SEEK_END) == 3000,
          "a replaced file", c);
    const int open_files[] = {a, b, e, o};
    for (const int fd : open_files) close(fd);
    unlink(other);

    // Several at once, closed in another order, also by the end of a process.
    const auto many = [&] {
        int fds[12];
        bool ok = true;
        for (int i = 0; i < 12; ++i) {
            fds[i] = open(path, O_RDWR | O_CREAT | O_EXCL, 0644);
            ok = ok && write(fds[i], block, 2000u + static_cast<unsigned>(i)) == 2000 + i && unlink(path) == 0;
        }
        for (int i = 0; i < 12; ++i) ok = ok && lseek(fds[i * 5 % 12], 0, SEEK_END) == 2000 + i * 5 % 12;
        for (int i = 0; i < 12; i += 2) ok = close(fds[i * 5 % 12]) == 0 && ok;
        return ok;
    };
    int st = -1;
    const pid_t child = fork();
    if (child == 0) _exit(many() ? 0 : 1);
    check(waitpid(child, &st, 0) == child && st == 0, "deleted files of a process", st);

    // Killed at any time, also between an open and its answer.
    for (unsigned round = 0; round < 16; ++round) {
        const pid_t pid = fork();
        if (pid == 0) for (;;) {
            const int fd = open(path, O_RDWR | O_CREAT, 0644);
            (void)write(fd, block, 600);
            unlink(path);
            close(fd);
        }
        usleep(5000u + round * 1700u);
        kill(pid, abi::kSigKill);
        check(waitpid(pid, &st, 0) == pid && WIFSIGNALED(st), "a killed process", st);
        unlink(path);
    }
    check(mkdir(path, 0755) == 0, "mkdir", errno);
    check(fails(mkdir(path, 0755), EEXIST), "mkdir of a directory that exists", errno);
    const int d = open(path, O_RDONLY);
    struct stat info = {};
    check(d >= 0 && rmdir(path) == 0 && fstat(d, &info) == 0 && S_ISDIR(info.st_mode) && fails(stat(path, &info), ENOENT), "a deleted directory", errno);
    close(d);
    // Servers hear of the last close a little later.
    space(dir, after);
    for (int i = 0; i < 100 && strcmp(before, after) != 0; ++i) usleep(50000), space(dir, after);
    if (strcmp(before, after) != 0) printf("[filetest] %s before, %s after\n", before, after);
    check(strcmp(before, after) == 0, "space of deleted files", 0);
}

// The processes that have an open file share its position, and write one after the other.
void positions(const char* dir) {
    char path[64], other[64], command[300];
    snprintf(path, sizeof(path), "%s/filetest.pos", dir);
    snprintf(other, sizeof(other), "%s/filetest.oth", dir);
    char c = 0;
    int fd = open(path, O_RDWR | O_CREAT | O_TRUNC, 0644);
    check(write(fd, "ab", 2) == 2 && in_processes(1, [&](int) { return write(fd, "cd", 2) != 2; }) == 0 && lseek(fd, 0, SEEK_CUR) == 4 &&
          write(fd, "ef", 2) == 2 && holds(path, "abcdef"), "position after a child wrote", fd);
    check(in_processes(1, [&](int) { return lseek(fd, -4, SEEK_END) != 2; }) == 0 && read(fd, &c, 1) == 1 && c == 'c', "position after a child's lseek", c);
    check(rename(path, other) == 0 && lseek(fd, 0, SEEK_END) == 6, "end of a renamed file", errno);
    struct stat st = {};
    check(fstat(fd, &st) == 0 && st.st_size == 6 && S_ISREG(st.st_mode), "fstat of a renamed file", static_cast<int>(st.st_size));
    check(fails(lseek(fd, -7, SEEK_END), EINVAL) && lseek(fd, 0, SEEK_CUR) == 6 && fails(lseek(fd, 0, 7), EINVAL), "lseek before the start", errno);
    close(fd);
    fd = open(dir, O_RDONLY);
    check(fd >= 0 && fstat(fd, &st) == 0 && S_ISDIR(st.st_mode) && close(fd) == 0 && stat(dir, &st) == 0 && S_ISDIR(st.st_mode), "stat of a directory", fd);

    // system()
    fd = open(path, O_RDWR | O_CREAT | O_TRUNC, 0644);
    check(write(fd, "one\ntwo\nthree\nfour\n", 19) == 19 && lseek(fd, 0, SEEK_SET) == 0, "lines", fd);
    int out = open(other, O_RDWR | O_CREAT | O_TRUNC, 0644);
    check(write(out, "start\n", 6) == 6 && read(fd, command, 4) == 4, "before system", out);
    check(system_with("/boot/filetest --line; /boot/filetest --line", fd, out) == 0 && write(out, "end\n", 4) == 4 && read(fd, &c, 1) == 1 && c == 'f' &&
          holds(other, "start\ntwo\ntwo\nthree\nthree\nend\n"), "files as streams of system", c);
    snprintf(command, sizeof(command), "/boot/filetest --copy 1 < %s > %s; /boot/filetest --copy 1 more >> %s", path, other, other);
    check(system_with(command, fd, out) == 0 && holds(other, "one\ntwo\nthree\nfour\nour\nmore\n"), "redirections of sh", 0);
    if (access("/ext2/bin/cat", F_OK) == 0) {
        check(ftruncate(out, 0) == 0 && lseek(out, 0, SEEK_SET) == 0 && lseek(fd, 14, SEEK_SET) == 14, "start again", errno);
        snprintf(command, sizeof(command), "/ext2/bin/cat %s; /ext2/bin/cat", path);
        check(system_with(command, fd, out) == 0 && write(out, "end\n", 4) == 4 && holds(other, "one\ntwo\nthree\nfour\nfour\nend\n"), "two programs write one file", 0);
        snprintf(command, sizeof(command), "/ext2/bin/cat %s > %s; /ext2/bin/cat < %s >> %s", path, other, path, other);
        check(system_with(command, 0, 1) == 0 && holds(other, "one\ntwo\nthree\nfour\none\ntwo\nthree\nfour\n"), "cat with redirections", 0);
    }
    close(out);

    // Streams
    check(lseek(fd, 0, SEEK_SET) == 0, "lseek", fd);
    FILE* f = fdopen(dup(fd), "r");
    char line[16];
    check(f && fgets(line, sizeof(line), f) && strcmp(line, "one\n") == 0 && ftell(f) == 4 && fflush(f) == 0 && lseek(fd, 0, SEEK_CUR) == 4, "position after fflush", 4);
    check(f && fgets(line, sizeof(line), f) && strcmp(line, "two\n") == 0 && fseek(f, 1, SEEK_CUR) == 0 && fgetc(f) == 'h' && fclose(f) == 0 && lseek(fd, 0, SEEK_CUR) == 10,
          "position after fclose", 10);
    close(fd);
    f = fopen(path, "w+");
    check(f && fputs("xyz", f) >= 0 && fseek(f, 1, SEEK_SET) == 0 && fgetc(f) == 'y' && fputs("Z", f) >= 0 && fclose(f) == 0 && holds(path, "xyZ"), "stream w+", errno);

    // O_APPEND
    fd = open(path, O_RDWR | O_APPEND), out = open(path, O_WRONLY | O_APPEND);
    check(write(fd, "1", 1) == 1 && write(out, "2", 1) == 1 && write(fd, "3", 1) == 1 && lseek(fd, 0, SEEK_CUR) == 6 && lseek(fd, 0, SEEK_SET) == 0 &&
          write(fd, "4", 1) == 1 && lseek(fd, 0, SEEK_CUR) == 7 && holds(path, "xyZ1234"), "O_APPEND", errno);
    close(fd), close(out);
    f = fopen(path, "a");
    check(f && ftell(f) == 7 && fputs("5", f) >= 0 && ftell(f) == 8 && fclose(f) == 0 && holds(path, "xyZ12345"), "stream a", errno);
    fd = open(path, O_WRONLY | O_TRUNC);
    check(close(fd) == 0 && in_processes(3, [&](int i) {
        const int own = open(path, O_WRONLY | O_APPEND);
        char text[9] = {};
        memset(text, 'a' + i, 8);
        for (int k = 0; k < 40; ++k) if (write(own, text, 8) != 8) return 1;
        return 0;
    }) == 0, "append at once", errno);
    size_t len = 0, whole = 0;
    char* text = contents(path, &len);
    for (size_t i = 0; text && i + 8 <= len; i += 8) whole += memcmp(text + i, text + i + 1, 7) == 0;
    check(len == 960 && whole == 120, "records of O_APPEND", static_cast<int>(len));
    free(text);

    // Writes of more than one request at once, with signals
    constexpr size_t kRecord = 5000;
    constexpr int kWriters = 3, kRecords = 6;
    fd = open(path, O_RDWR | O_TRUNC);
    check(in_processes(kWriters, [&](int i) {
        char record[kRecord];
        memset(record, 'a' + i, sizeof(record));
        for (int k = 0; k < kRecords; ++k) if (write(fd, record, sizeof(record)) != static_cast<ssize_t>(sizeof(record))) return 1;
        return 0;
    }) == 0, "write at once", errno);
    text = contents(path, &len);
    whole = 0;
    for (size_t i = 0; text && i + kRecord <= len; i += kRecord) whole += memcmp(text + i, text + i + 1, kRecord - 1) == 0;
    check(len == kRecord * kWriters * kRecords && whole == kWriters * kRecords, "records of writes at once", static_cast<int>(whole));
    free(text);

    check(ftruncate(fd, 0) == 0 && lseek(fd, 0, SEEK_SET) == 0, "start again", errno);
    g_handled = static_cast<volatile int*>(mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));
    if (g_handled == MAP_FAILED) return check(false, "shared memory", errno);
    *g_handled = 0;
    const pid_t writer = fork();
    if (writer == 0) {
        char record[kRecord];
        memset(record, 'w', sizeof(record));
        usr::ring_init(g_handler_ring);
        g_handler_fd = fd;
        (void)usr::ring_call(g_handler_ring, usr::make_sqe(abi::OpCode::kSigAction, abi::kSigUsr1, reinterpret_cast<uintptr_t>(write_in_handler), 0, 0, 0));
        for (int k = 0; k < 12 || *g_handled < 3; ++k) if (write(fd, record, sizeof(record)) != static_cast<ssize_t>(sizeof(record))) _exit(1);
        _exit(0);
    }
    int end = -1, sent = 0;
    for (int ms = 0; waitpid(writer, &end, WNOHANG) == 0; ++ms, usleep(1000)) {
        if (*g_handled == sent && ms > 2) kill(writer, abi::kSigUsr1), ++sent;
        if (ms == 20000) kill(writer, abi::kSigKill);
    }
    text = contents(path, &len);
    size_t run = 0, handled = 0, broken = 0;
    for (size_t i = 0; text && i < len; ++i) {
        if (text[i] == 'w') { ++run; continue; }
        ++handled, broken += run % kRecord != 0;
    }
    check(end == 0 && run >= 12 * kRecord && run % kRecord == 0 && handled >= 3 && static_cast<int>(handled) == *g_handled && broken == 0, "writes of a signal handler", static_cast<int>(handled));
    free(text);
    munmap(const_cast<int*>(g_handled), 4096);

    // A killed process does not keep the position.
    for (int i = 0; i < 12; ++i) {
        const pid_t pid = fork();
        if (pid == 0) {
            char record[kRecord] = {};
            for (;;) (void)pwrite(fd, record, 1, 0), (void)lseek(fd, 0, SEEK_SET), (void)write(fd, record, sizeof(record));
        }
        usleep(2000 + static_cast<uint32_t>(i) * 700u);
        kill(pid, abi::kSigKill);
        check(lseek(fd, 0, SEEK_SET) == 0, "position after a kill", i); // before the process is collected
        waitpid(pid, nullptr, 0);
        check(lseek(fd, 0, SEEK_SET) == 0 && write(fd, "x", 1) == 1 && lseek(fd, 0, SEEK_CUR) == 1, "write after a kill", i);
    }
    close(fd);
    check(unlink(path) == 0 && unlink(other) == 0, "unlink", errno);

    int p[2];
    check(pipe(p) == 0 && fstat(p[0], &st) == 0 && (st.st_mode & S_IFMT) == S_IFIFO && fails(lseek(p[0], 0, SEEK_CUR), ESPIPE), "pipe", errno);
    close(p[0]), close(p[1]);
}

// The other program: writes a line of its input to its output and its errors, and leaves the rest to others.
int one_line() {
    char line[64];
    return fgets(line, sizeof(line), stdin) && fputs(line, stdout) >= 0 && fputs(line, stderr) >= 0 ? 0 : 1;
}

void close_on_exec() {
    enum { kPlain, kMarked, kOpened, kCopy, kCopy2, kCopy3, kLow, kCleared, kSocket, kBound, kUdp, kPipe, kPipeOut, kTerminal, kCount };
    int fd[kCount];
    fd[kPlain] = open(kFile, O_RDONLY | O_CREAT);
    fd[kMarked] = dup(fd[kPlain]);
    check(flag(fd[kMarked]) == 0 && fcntl(fd[kMarked], F_SETFD, FD_CLOEXEC) == 0 && flag(fd[kMarked]) == FD_CLOEXEC, "F_SETFD", fd[kMarked]);
    check(flag(fd[kPlain]) == 0, "flag of the other descriptor", fd[kPlain]); // of the same open file
    fd[kOpened] = open(kFile, O_RDONLY | O_CLOEXEC);
    fd[kCopy] = dup(fd[kOpened]);
    fd[kCopy2] = dup2(fd[kOpened], 150);
    fd[kCopy3] = dup3(fd[kPlain], 151, O_CLOEXEC);
    fd[kLow] = fcntl(fd[kPlain], F_DUPFD_CLOEXEC, 100);
    fd[kCleared] = open(kFile, O_RDONLY | O_CLOEXEC);
    check(fcntl(fd[kCleared], F_SETFL, O_NONBLOCK) == 0 && flag(fd[kCleared]) == FD_CLOEXEC && fcntl(fd[kCleared], F_SETFD, 0) == 0 &&
              fcntl(fd[kCleared], F_GETFL) == (O_RDONLY | O_NONBLOCK), "flags beside each other", fd[kCleared]);
    fd[kSocket] = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    fd[kBound] = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    check(listen(fd[kBound], 1) == 0 && fcntl(fd[kBound], F_GETFL) == (O_RDWR | O_NONBLOCK), "listener", fd[kBound]); // its file is another one now
    fd[kUdp] = socket(AF_INET, SOCK_DGRAM, 0);
    check(pipe2(fd + kPipe, O_CLOEXEC | O_NONBLOCK) == 0, "pipe2", fd[kPipe]);
    char c;
    check(fails(read(fd[kPipe], &c, 1), EAGAIN), "pipe2 with O_NONBLOCK", errno);
    fd[kTerminal] = open("/dev/pts/1/slave", O_RDWR | O_CLOEXEC);
    check(fails(dup3(fd[kPlain], fd[kPlain], 0), EINVAL) && fails(dup3(fd[kPlain], 152, O_APPEND), EINVAL) && fails(pipe2(fd + kPipe, O_APPEND), EINVAL), "wrong flags", errno);

    constexpr bool kStays[kCount] = {true, false, false, true, true, false, false, true, false, false, true, false, false, false};
    char text[kCount][12];
    char* argv[kCount + 4] = {const_cast<char*>("filetest"), const_cast<char*>("--after-exec")};
    int n = 2;
    for (int stays = 1; stays >= 0; --stays) {
        if (!stays) argv[n++] = const_cast<char*>("-");
        for (int i = 0; i < kCount; ++i) {
            check(fd[i] >= 0 && flag(fd[i]) == (kStays[i] ? 0 : FD_CLOEXEC), "flag", i);
            if (kStays[i] != (stays != 0)) continue;
            snprintf(text[i], sizeof(text[i]), "%d", fd[i]);
            argv[n++] = text[i];
        }
    }
    const int st = run(argv);
    check(st == 0, "descriptors of the other program", st);
    // Spawn gives the standard streams of its request only, which the new program keeps.
    const char child[] = "filetest\0--after-exec\0" "0\0" "1\0" "2\0-\0" "150";
    static constexpr char kModule[] = "filetest";
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>(kModule), sizeof(kModule) - 1, abi::kSpawnArgv, 0);
    sp.aux[0] = reinterpret_cast<uintptr_t>(child), sp.aux[1] = sizeof(child);
    sp.aux[2] = abi::spawn_stdio(fd[kOpened], fd[kPipeOut], fd[kMarked]);
    abi::IoRing ring;
    usr::ring_init(ring);
    const int32_t spawned = usr::ring_call(ring, sp);
    int status = -1;
    check(spawned > 0 && waitpid(spawned, &status, 0) == spawned && status == 0, "descriptors of a spawned program", spawned > 0 ? status : spawned);
    // An exec that fails closes nothing, and the end of the copy in the other program is told to readers.
    execv("/boot/none", argv);
    check(flag(fd[kMarked]) == FD_CLOEXEC, "after a failed exec", fd[kMarked]);
    int go[2], done[2];
    check(pipe(go) == 0 && pipe2(done, O_CLOEXEC) == 0, "pipes", go[0]);
    const pid_t pid = fork();
    if (pid == 0) {
        close(go[1]), dup2(go[0], 0);
        char* const wait[] = {const_cast<char*>("filetest"), const_cast<char*>("--wait"), nullptr};
        execv(kProgram, wait);
        _exit(100);
    }
    close(done[1]), close(go[0]);
    struct pollfd p = {done[0], POLLIN, 0};
    check(poll(&p, 1, 5000) == 1 && p.revents == POLLHUP && waitpid(pid, nullptr, WNOHANG) == 0, "hang-up by exec", p.revents);
    close(go[1]), close(done[0]);
    int end = -1;
    check(waitpid(pid, &end, 0) == pid && end == 0, "program after exec", end);
    for (const int one : fd) close(one);
}

volatile sig_atomic_t g_winches = 0;
void window_changed(int signum) {
    if (signum == SIGWINCH) g_winches = g_winches + 1;
}

bool wait_window_change() {
    if (g_winches == 0) (void)poll(nullptr, 0, 1000);
    return g_winches == 1;
}

// Run with all standard streams redirected. Only the controlling terminal
// identifies the right slave, including across a fork followed by exec.
int check_ctty(bool detached) {
    const int fd = open("/dev/tty", O_RDWR);
    if (detached) {
        if (fd < 0) return errno == ENXIO ? 0 : 1;
        close(fd);
        return 1;
    }
    if (fd < 0 || !isatty(fd) || (fcntl(fd, F_GETFL) & O_NONBLOCK)) return 2;
    if (write(fd, "T", 1) != 1 || ioctl(fd, TIOCNOTTY) != 0) return 3;
    close(fd);
    return check_ctty(true);
}

void controlling_terminal(int master, int slave, int ctl) {
    check(ioctl(master, TIOCSCTTY, 0) == -1 && errno == ENOTTY &&
          ioctl(ctl, TIOCSCTTY, 0) == -1 && errno == ENOTTY, "reject master and control", master);
    check(ioctl(slave, TIOCSCTTY, 0) == 0, "attach slave", slave);
    int ends[2];
    if (pipe(ends) < 0) return check(false, "ctty pipe", errno);
    const pid_t pid = fork();
    if (pid == 0) {
        if (dup2(ends[0], 0) != 0 || dup2(ends[1], 1) != 1 || dup2(ends[1], 2) != 2) _exit(99);
        close(master);
        close(slave);
        close(ctl);
        char* const args[] = {const_cast<char*>("filetest"), const_cast<char*>("--ctty"), nullptr};
        execv(kProgram, args);
        _exit(100);
    }
    int status = -1;
    char c = 0;
    check(pid > 0 && waitpid(pid, &status, 0) == pid && status == 0 &&
          read(master, &c, 1) == 1 && c == 'T', "controlling tty after fork and exec", status);
    abi::IoRing ring;
    usr::ring_init(ring);
    for (unsigned mode = 0; mode < 3; ++mode) {
        const char* args = mode == 2 ? "filetest --detached" : "filetest --ctty";
        const uint32_t flags = mode == 2 ? abi::kSpawnDetach : mode == 1 ? abi::kSpawnTty : 0;
        auto sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>("filetest"), 8, flags, 0);
        sp.offset = slave;
        sp.aux[0] = reinterpret_cast<uintptr_t>(args);
        sp.aux[1] = strlen(args);
        sp.aux[2] = abi::spawn_stdio(ends[0], ends[1], ends[1]);
        const int child = usr::ring_call(ring, sp);
        check(child > 0 && waitpid(child, &status, 0) == child && status == 0 &&
              (mode == 2 || (read(master, &c, 1) == 1 && c == 'T')), "spawn controlling tty", mode);
    }
    close(ends[0]);
    close(ends[1]);
}

void terminals() {
    char buf[80]{};
    const int ctl = open("/dev/pts/ptmx", O_RDWR);
    if (ctl < 0) return check(false, "allocate PTY", 0);
    const ssize_t n = read(ctl, buf, sizeof(buf) - 1);
    if (n < 5 || strncmp(buf, "pty=", 4) != 0) {
        close(ctl);
        return check(false, "read PTY index", ctl);
    }
    const int index = atoi(buf + 4);
    snprintf(buf, sizeof(buf), "/dev/pts/%d/master", index);
    const int master = open(buf, O_RDWR | O_NONBLOCK);
    snprintf(buf, sizeof(buf), "/dev/pts/%d/slave", index);
    const int slave = open(buf, O_RDWR | O_NONBLOCK);
    check(master >= 0 && slave >= 0, "open PTY", index);
    if (slave < 0 || master < 0) {
        if (slave >= 0) close(slave);
        if (master >= 0) close(master);
        close(ctl);
        return;
    }

    int pipes[2]{};
    if (pipe(pipes) == 0) {
        check(isatty(pipes[0]) == 0 && errno == ENOTTY, "pipe is not a terminal", pipes[0]);
        struct winsize notty{};
        check(ioctl(pipes[0], TIOCGWINSZ, &notty) == -1 && errno == ENOTTY, "pipe window error", pipes[0]);
        const int input = dup(0);
        check(input >= 0, "save stdin", input);
        if (input >= 0) {
            check(dup2(pipes[0], 0) == 0 && isatty(0) == 0 && errno == ENOTTY, "redirected stdin", 0);
            check(close(0) == 0 && isatty(0) == 0 && errno == EBADF, "closed stdin", 0);
            check(dup2(input, 0) == 0 && isatty(0) == 1, "restore stdin", 0);
            close(input);
        }
        close(pipes[0]);
        close(pipes[1]);
    } else {
        check(false, "create pipe", 0);
    }
    check(isatty(-1) == 0 && errno == EBADF, "invalid tty descriptor", -1);
    check(isatty(slave) == 1 && isatty(master) == 1, "PTY data descriptors are terminals", slave);
    check(isatty(ctl) == 0 && errno == ENOTTY, "PTY control is not a terminal", ctl);
    check(ioctl(slave, 0x1234u) == -1 && errno == ENOTTY, "unsupported tty ioctl", slave);

    struct winsize desired{35, 120, 960, 560}, observed{};
    check(ioctl(master, TIOCSWINSZ, &desired) == 0 && ioctl(slave, TIOCGWINSZ, &observed) == 0 &&
          observed.ws_row == 35 && observed.ws_col == 120 &&
          observed.ws_xpixel == 960 && observed.ws_ypixel == 560, "shared PTY window", slave);

    const int fg_len = snprintf(buf, sizeof(buf), "fg %d", getpid());
    check(write(ctl, buf, static_cast<size_t>(fg_len)) == fg_len, "assign PTY foreground", ctl);
    ++desired.ws_col;
    check(ioctl(master, TIOCSWINSZ, &desired) == 0 &&
          ioctl(slave, TIOCGWINSZ, &observed) == 0 && observed.ws_col == desired.ws_col,
          "default SIGWINCH is ignored", master);
    check(signal(SIGWINCH, window_changed) == SIG_DFL, "install resize handler", slave);
    check(ioctl(master, TIOCSWINSZ, &desired) == 0, "repeat same window size", master);
    usleep(25000);
    check(g_winches == 0, "unchanged size sends no signal", slave);
    ++desired.ws_col;
    check(ioctl(master, TIOCSWINSZ, &desired) == 0, "change window size", master);
    check(wait_window_change(), "changed size sends SIGWINCH", slave);
    check(ioctl(slave, TIOCGWINSZ, &observed) == 0 && observed.ws_col == desired.ws_col,
          "new dimensions visible after notification", slave);
    check(signal(SIGWINCH, SIG_DFL) == window_changed, "restore resize disposition", slave);
    check(write(ctl, "fg 0", 4) == 4, "clear PTY foreground before hangup", ctl);

    struct termios saved{}, mode{};
    check(tcgetattr(slave, &saved) == 0 && (saved.c_lflag & ICANON), "initial canonical mode", slave);
    mode = saved;
    mode.c_lflag |= ECHO;
    check(tcsetattr(slave, TCSANOW, &mode) == 0, "enable echo", slave);

    struct pollfd p{slave, POLLIN, 0}, m{master, POLLIN, 0};
    check(poll(&p, 1, 0) == 0 && read(slave, buf, sizeof(buf)) == -1 && errno == EAGAIN,
          "empty nonblocking PTY", slave);
    check(write(master, "a", 1) == 1 && poll(&p, 1, 0) == 0, "canonical input waits for newline", slave);
    check(poll(&m, 1, 0) == 1 && read(master, buf, sizeof(buf)) == 1 && buf[0] == 'a', "canonical echo", master);
    check(write(master, "\n", 1) == 1 && poll(&p, 1, 100) == 1 &&
          read(slave, buf, sizeof(buf)) == 2 && buf[0] == 'a' && buf[1] == '\n', "canonical line", slave);
    check(read(master, buf, sizeof(buf)) == 2 && buf[0] == '\r' && buf[1] == '\n', "canonical newline echo", master);

    cfmakeraw(&mode);
    check(tcsetattr(slave, TCSANOW, &mode) == 0, "set raw attributes", slave);
    check(tcgetattr(slave, &mode) == 0 && (mode.c_lflag & (ICANON | ECHO | ISIG)) == 0, "read back raw attributes", slave);
    check(write(master, "\x03", 1) == 1 && poll(&p, 1, 0) == 1 && read(slave, buf, sizeof(buf)) == 1 &&
          buf[0] == 0x03 && poll(&m, 1, 0) == 0, "raw character without Enter or echo", slave);

    const int copy = dup(slave);
    int nonblock = 0;
    check(copy >= 0 && (fcntl(copy, F_GETFL) & O_NONBLOCK) && ioctl(copy, FIONBIO, &nonblock) == 0 &&
          fcntl(slave, F_GETFL) == O_RDWR, "duplicated descriptor shares status flags", copy);
    mode.c_cc[VMIN] = 0;
    check(tcsetattr(slave, TCSANOW, &mode) == 0 && read(slave, buf, sizeof(buf)) == 0, "VMIN=0 returns immediately", slave);
    check(fcntl(slave, F_SETFL, O_NONBLOCK) == 0, "reenable nonblocking", slave);
    if (copy >= 0) close(copy);
    check(poll(&p, 1, 25) == 0, "idle terminal poll times out", slave);

    check(write(master, "discard", 7) == 7 && tcsetattr(slave, TCSAFLUSH, &saved) == 0 &&
          tcgetattr(slave, &mode) == 0 && mode.c_lflag == saved.c_lflag &&
          poll(&p, 1, 0) == 0 && write(master, "z\n", 2) == 2 &&
          read(slave, buf, sizeof(buf)) == 2 && buf[0] == 'z', "restore mode and flush pending input", slave);
    snprintf(buf, sizeof(buf), "/dev/pts/%d/master", index);
    const int other_master = open(buf, O_RDWR);
    check(other_master >= 0 && fcntl(other_master, F_GETFL) == O_RDWR, "independent PTY open", other_master);
    if (other_master >= 0) {
        close(other_master);
        check(poll(&p, 1, 0) == 0, "other master close leaves the PTY open", slave);
    }
    // Reopening and closing the same slave must leave the poll above subscribed.
    const int previous = open("/dev/tty", O_RDWR);
    controlling_terminal(master, slave, ctl);
    close(master);
    check(check_ctty(true) == 0, "hangup revokes controlling tty", index);
    check(poll(&p, 1, 100) == 1 && (p.revents & POLLHUP) && read(slave, buf, sizeof(buf)) == 0, "PTY hangup", slave);
    close(slave);
    close(ctl);
    const int next = open("/dev/pts/ptmx", O_RDWR);
    check(next >= 0 && read(next, buf, sizeof(buf) - 1) >= 5 && atoi(buf + 4) == index &&
          check_ctty(true) == 0, "reused PTY does not inherit controlling tty", index);
    if (next >= 0) close(next);
    if (previous >= 0) {
        check(ioctl(previous, TIOCSCTTY, 0) == 0, "restore controlling tty", previous);
        close(previous);
    }
}

int serial_terminal() {
    struct termios saved{}, raw{};
    struct winsize size{};
    if (!isatty(0) || !isatty(1) || tcgetattr(0, &saved) != 0 ||
        ioctl(1, TIOCGWINSZ, &size) != 0 || size.ws_col == 0 || size.ws_row == 0) return 1;
    raw = saved;
    cfmakeraw(&raw);
    if (tcsetattr(0, TCSAFLUSH, &raw) != 0) return 1;
    printf("[filetest] serial raw ready\n");
    fflush(stdout);
    struct pollfd p{0, POLLIN, 0};
    char byte = 0;
    const bool received = poll(&p, 1, 5000) == 1 && read(0, &byte, 1) == 1 && byte == 'x';
    struct termios restored{};
    if (tcsetattr(0, TCSANOW, &saved) != 0 || tcgetattr(0, &restored) != 0 ||
        restored.c_lflag != saved.c_lflag || !received) return 1;
    printf("[filetest] serial raw OK\n");
    return 0;
}

int serial_resize() {
    struct winsize size{};
    if (ioctl(1, TIOCGWINSZ, &size) != 0 || size.ws_col == 0 || size.ws_row == 0 ||
        signal(SIGWINCH, window_changed) == SIG_ERR) return 1;
    const int ctl = open("/dev/consctl", O_WRONLY);
    char fg[24];
    const int len = snprintf(fg, sizeof(fg), "fg %d", getpid());
    if (ctl < 0 || write(ctl, fg, static_cast<size_t>(len)) != len) return 1;
    struct winsize resized = size;
    ++resized.ws_col;
    const bool notified = ioctl(1, TIOCSWINSZ, &resized) == 0 && wait_window_change();
    signal(SIGWINCH, SIG_DFL);
    const bool restored = ioctl(1, TIOCSWINSZ, &size) == 0;
    (void)write(ctl, "fg 0", 4);
    close(ctl);
    if (!restored || !notified) return 1;
    printf("[filetest] serial resize OK\n");
    return 0;
}

} // namespace

// filetest [files] [pipes], --directory for the checks of one file system, or --hold; with --after-exec, --arguments, --copy, --wait and --line it is the program that the test executes
extern "C" int main(int argc, char** argv) {
    if (argc > 1 && strcmp(argv[1], "--mmap-stress") == 0) {
        mapped_exit(4096);
        printf("[filetest] mmap stress (4 x 4096 pages) failed=%d\n", g_bad);
        return g_bad ? 1 : 0;
    }
    if (argc > 1 && strcmp(argv[1], "--serial") == 0) return serial_terminal();
    if (argc > 1 && strcmp(argv[1], "--serial-resize") == 0) return serial_resize();
    if (argc > 1 && strcmp(argv[1], "--ctty") == 0) return check_ctty(false);
    if (argc > 1 && strcmp(argv[1], "--detached") == 0) return check_ctty(true);
    if (argc > 1 && strcmp(argv[1], "--tty") == 0) {
        terminals();
        printf(g_bad ? "[filetest] POSIX tty FAIL\n" : "[filetest] POSIX tty OK\n");
        return g_bad ? 1 : 0;
    }
    if (argc > 1 && strcmp(argv[1], "--after-exec") == 0) return after_exec(argc, argv);
    if (argc > 1 && strcmp(argv[1], "--arguments") == 0) return long_arguments(argc, argv);
    if (argc > 1 && strcmp(argv[1], "--copy") == 0) return argc > 2 ? copy(argc, argv) : 7;
    if (argc > 1 && strcmp(argv[1], "--wait") == 0) return getchar() == EOF && feof(stdin) ? 0 : 1;
    if (argc > 1 && strcmp(argv[1], "--line") == 0) return one_line();
    if (argc > 2 && strcmp(argv[1], "--hold") == 0) return hold(argc, argv);
    if (argc > 2 && strcmp(argv[1], "--directory") == 0) {
        stream_offsets(argv[2]);
        creation(argv[2]);
        positions(argv[2]);
        sizes(argv[2]);
        deleted(argv[2]);
        printf("[filetest] %s failed=%d\n", argv[2], g_bad);
        return g_bad ? 1 : 0;
    }
    struct rlimit rl = {};
    getrlimit(RLIMIT_NOFILE, &rl);
    const int nf = argc > 1 ? atoi(argv[1]) : 400, np = argc > 2 ? atoi(argv[2]) : 150;
    const int fd = open(kFile, O_CREAT | O_WRONLY | O_TRUNC, 0644);
    check(fd >= 0 && write(fd, kText, 16) == 16 && close(fd) == 0, "create", fd);
    metadata_and_locks();
    mapped_files();
    mapped_lifetime();
    mapped_exit(256);
    files(nf);
    pipes(np);
    sockets(4);
    large();
    environment();
    vector_io();
    stream_offsets("/ext2/tmp");
    creation("/ext2/tmp");
    positions("/ext2/tmp");
    sizes("/ext2/tmp");
    deleted("/ext2/tmp");
    short_write();
    close_on_exec();
    arguments();
    shell_command();
    unlink(kFile);
    const int before = g_bad;
    terminals();
    printf(g_bad == before ? "[filetest] POSIX tty OK\n" : "[filetest] POSIX tty FAIL\n");
    printf("[filetest] files=%d pipes=%d limit=%lu failed=%d\n", nf, np, static_cast<unsigned long>(rl.rlim_cur), g_bad);
    return g_bad ? 1 : 0;
}
