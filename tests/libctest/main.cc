// POSIX libc and BSD socket self-test suite
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/limits.h"
#include "libc/math.h"
#include "libc/setjmp.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/time.h"
#include "abi/vdso.h"
#include "libc/unistd.h"
#include "libc/fcntl.h"
#include "libc/dirent.h"
#include "libc/sys/stat.h"
#include "libc/sys/mman.h"
#include "libc/sys/socket.h"
#include "libc/sys/wait.h"
#include "libc/poll.h"
#include "abi/endian.h"

bool jump_ok();
bool serve_ok();
bool wide_ok();

static bool copy_program(const char* from, const char* to) {
    const int in = open(from, O_RDONLY), out = open(to, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    bool ok = in >= 0 && out >= 0;
    char buf[4096];
    for (ssize_t n; ok && (n = read(in, buf, sizeof(buf))) != 0;) ok = n > 0 && write(out, buf, static_cast<size_t>(n)) == n;
    if (in >= 0) close(in);
    if (out >= 0) close(out);
    return ok && chmod(to, 0755) == 0;
}

// Exercise a full shared window and a short tail, then switch between
// small and large requests on the same descriptor without moving its offset.
static bool large_file_io() {
    constexpr size_t n = 65536 + 137;
    auto* src = static_cast<uint8_t*>(malloc(n));
    auto* dst = static_cast<uint8_t*>(malloc(n + 1));
    const char* path = "/var/tmp/lctmp/window";
    const int fd = open(path, O_RDWR | O_CREAT | O_TRUNC, 0600);
    bool ok = false;
    if (fd >= 0 && src && dst) {
        for (size_t i = 0; i < n; ++i) src[i] = static_cast<uint8_t>(i ^ (i >> 9));
        dst[n] = 0x5a;
        ok = write(fd, src, n) == static_cast<ssize_t>(n) &&
             pread(fd, dst, n + 1, 0) == static_cast<ssize_t>(n) &&
             !memcmp(src, dst, n) && dst[n] == 0x5a &&
             pwrite(fd, "xyz", 3, 65535) == 3 &&
             pread(fd, dst, 4096, 65534) == 139 && !memcmp(dst + 1, "xyz", 3) &&
             lseek(fd, 0, SEEK_CUR) == static_cast<off_t>(n) && read(fd, dst, n) == 0;
    }
    if (fd >= 0) {
        close(fd);
        unlink(path);
    }
    free(dst);
    free(src);
    return ok;
}

static bool calendar_test() {
    const time_t leap_day = 1709164800;
    struct tm date{};
    char buf[15];
    return gmtime_r(&leap_day, &date) == &date && date.tm_yday == 59 &&
           strftime(buf, sizeof(buf), "%F %j", &date) == 14 &&
           strcmp(buf, "2024-02-29 060") == 0 &&
           strftime(buf, sizeof(buf) - 1, "%F %j", &date) == 0;
}

extern "C" int main(int argc, char** argv) {
    if (argc > 1 && strcmp(argv[1], "serve") == 0) return serve_ok() ? 0 : 1; // needs kCapServer
    if (!jump_ok()) return 6;
    if (!calendar_test()) return 5;
    // 1. Standard POSIX pipe + fork + write + read + waitpid.
    int p[2] = {-1, -1};
    bool fp_ok = false;
    if (pipe(p) == 0) {
        const pid_t pid = fork();
        if (pid == 0) {
            close(p[0]);
            const char* msg = "LIBC-PIPE";
            write(p[1], msg, strlen(msg));
            close(p[1]);
            exit(0);
        }
        if (pid > 0) {
            close(p[1]);
            char buf[32];
            memset(buf, 0, sizeof(buf));
            const ssize_t n = read(p[0], buf, sizeof(buf) - 1);
            close(p[0]);
            int st = -1;
            const pid_t w = waitpid(pid, &st, 0);
            fp_ok = (w == pid && st == 0 && n == 9 && strcmp(buf, "LIBC-PIPE") == 0);
        }
    }

    // 2. Standard malloc + calloc + realloc + free + snprintf.
    bool mem_ok = false;
    char* a = static_cast<char*>(calloc(1, 32));
    if (a && a[0] == 0 && a[31] == 0) {
        strcpy(a, "krnl-");
        a = static_cast<char*>(realloc(a, 128));
        if (a && strcmp(a, "krnl-") == 0) {
            char fmtbuf[64];
            snprintf(fmtbuf, sizeof(fmtbuf), "%s%d-%x", a, 83, 0x2a);
            mem_ok = (strcmp(fmtbuf, "krnl-83-2a") == 0);
        }
    }
    free(a);
    long double ld = 0, tiny = 0;
    char ldbuf[32];
    mem_ok = mem_ok && sscanf("-1234.625 4.9406564584124654e-324", "%Lf %Lf", &ld, &tiny) == 2 && static_cast<double>(ld) == -1234.625 &&
             static_cast<double>(tiny) == 4.9406564584124654e-324 && snprintf(ldbuf, sizeof(ldbuf), "%.3Lf", ld) == 9 &&
             strcmp(ldbuf, "-1234.625") == 0;
    const char* unknown = "a % 16, %-3y%d"; // printed as it is
    mem_ok = mem_ok && snprintf(ldbuf, sizeof(ldbuf), unknown, 7) == 13 && strcmp(ldbuf, "a % 16, %-3y7") == 0;

    // 3. Standard open + read + close on /dev/urandom.
    bool rng_ok = false;
    const int rfd = open("/dev/urandom", O_RDONLY);
    if (rfd >= 0) {
        uint8_t r[8];
        memset(r, 0, sizeof(r));
        const ssize_t n = read(rfd, r, sizeof(r));
        close(rfd);
        bool nz = false;
        for (size_t i = 0; i < sizeof(r); ++i) {
            if (r[i] != 0) nz = true;
        }
        rng_ok = (n == 8 && nz);
    }

    // 4. POSIX mkdir + open/write + stat + rename + opendir/readdir + unlink.
    // Names with spaces keep their full spelling through the directory read ABI.
    bool fs_ok = false;
    if (mkdir("/var/tmp/lctmp", 0755) == 0) {
        const int f = open("/var/tmp/lctmp/a", O_WRONLY | O_CREAT, 0666);
        if (f >= 0) {
            write(f, "posix-fs", 8);
            const bool synced = fsync(f) == 0;
            close(f);
            struct stat st{};
            if (synced && stat("/var/tmp/lctmp/a", &st) == 0 && S_ISREG(st.st_mode) && st.st_size == 8 &&
                rename("/var/tmp/lctmp/a", "/var/tmp/lctmp/b") == 0) {
                const int sf = open("/var/tmp/lctmp/space file", O_WRONLY | O_CREAT | O_TRUNC, 0666);
                const bool space_file = sf >= 0 && write(sf, "space", 5) == 5;
                if (sf >= 0) close(sf);
                const bool space_dir = mkdir("/var/tmp/lctmp/space dir", 0755) == 0;
                DIR* dir = opendir("/var/tmp/lctmp");
                bool saw_b = false, saw_file = false, saw_dir = false;
                if (dir) {
                    struct dirent* ent;
                    while ((ent = readdir(dir)) != nullptr) {
                        if (strcmp(ent->d_name, "b") == 0) saw_b = true;
                        if (strcmp(ent->d_name, "space file") == 0 && ent->d_type == DT_REG) saw_file = true;
                        if (strcmp(ent->d_name, "space dir") == 0 && ent->d_type == DT_DIR) saw_dir = true;
                    }
                    closedir(dir);
                }
                if (saw_b && saw_file && saw_dir && space_file && space_dir &&
                    unlink("/var/tmp/lctmp/b") == 0 && unlink("/var/tmp/lctmp/space file") == 0 &&
                    rmdir("/var/tmp/lctmp/space dir") == 0) fs_ok = true;
            }
        }
    }

    // 5. POSIX BSD socket(AF_INET, SOCK_DGRAM) + bind + connect + send + poll + recv over loopback.
    bool sock_ok = false;
    {
        const int to = socket(AF_INET, SOCK_DGRAM, 0), from = socket(AF_INET, SOCK_DGRAM, 0);
        struct sockaddr_in sin{};
        socklen_t sin_len = sizeof(sin);
        sin.sin_family = AF_INET;
        sin.sin_addr.s_addr = abi::cpu_to_be32(0x7F000001u); // 127.0.0.1
        auto* addr = reinterpret_cast<struct sockaddr*>(&sin);
        if (to >= 0 && from >= 0 && bind(to, addr, sizeof(sin)) == 0 && getsockname(to, addr, &sin_len) == 0 && sin.sin_port != 0 &&
            connect(from, addr, sizeof(sin)) == 0 && send(from, "bsd-sock", 8, 0) == 8) {
            struct pollfd pfd{to, POLLIN, 0};
            char got[16]{};
            sock_ok = poll(&pfd, 1, 2000) == 1 && recv(to, got, sizeof(got), 0) == 8 && strcmp(got, "bsd-sock") == 0;
        }
        if (to >= 0) close(to);
        if (from >= 0) close(from);
    }

    // 6. POSIX FILE* stdio (fopen/fprintf/fclose/fgets) + setenv/getenv + TCP bind/listen.
    bool stdio_ok = false;
    {
        FILE* wf = fopen("/var/tmp/lctmp/stdio.txt", "w");
        if (wf) {
            fprintf(wf, "hello-%d\n", 98);
            fclose(wf);
            FILE* rf = fopen("/var/tmp/lctmp/stdio.txt", "r");
            if (rf) {
                char line[32]{};
                if (fgets(line, sizeof(line), rf) && strcmp(line, "hello-98\n") == 0) {
                    stdio_ok = true;
                }
                fclose(rf);
            }
            unlink("/var/tmp/lctmp/stdio.txt");
        }
    }
    bool env_ok = (setenv("LIBC_KRNL", "yes98", 1) == 0);
    if (env_ok) {
        const char* v = getenv("LIBC_KRNL");
        env_ok = (v != nullptr && strcmp(v, "yes98") == 0);
    }
    bool srv_sock_ok = false;
    {
        const int ls = socket(AF_INET, SOCK_STREAM, 0);
        if (ls >= 0) {
            struct sockaddr_in sin{};
            sin.sin_family = AF_INET;
            sin.sin_port = abi::cpu_to_be16(9198);
            sin.sin_addr.s_addr = 0;
            if (bind(ls, reinterpret_cast<const struct sockaddr*>(&sin), sizeof(sin)) == 0 &&
                listen(ls, 2) == 0) {
                srv_sock_ok = true;
            }
            close(ls);
        }
    }

    // 7. POSIX poll() + chdir()/getcwd() + fork()+dup2()+execv() of a program from a file system.
    static constexpr char kWc[] = "/var/tmp/lctmp/wc";
    bool exec_ok = copy_program("/boot/wc", kWc);
    if (!exec_ok) printf("[libctest] no copy of /boot/wc in %s\n", kWc);
    if (exec_ok) {
        exec_ok = false;
        int in_p[2] = {-1, -1}, out_p[2] = {-1, -1};
        char cwd_buf[64]{};
        const bool cd_ok = (chdir("/nonexistent") != 0 && chdir("/var/tmp") == 0 &&
                            getcwd(cwd_buf, sizeof(cwd_buf)) != nullptr && strcmp(cwd_buf, "/var/tmp") == 0 &&
                            chdir("/") == 0);
        if (cd_ok && pipe(in_p) == 0 && pipe(out_p) == 0) {
            struct pollfd pfd{};
            pfd.fd = in_p[1];
            pfd.events = POLLOUT;
            const bool poll_out = (poll(&pfd, 1, 0) == 1 && (pfd.revents & POLLOUT) != 0);
            write(in_p[1], "hello world", 11);
            close(in_p[1]);
            pfd.fd = in_p[0];
            pfd.events = POLLIN;
            const bool poll_in = (poll(&pfd, 1, 0) == 1 && (pfd.revents & POLLIN) != 0);

            const pid_t cpid = fork();
            if (cpid == 0) {
                if (in_p[0] != 0) { dup2(in_p[0], 0); close(in_p[0]); }
                if (out_p[1] != 1) { dup2(out_p[1], 1); close(out_p[1]); }
                if (out_p[0] != 0 && out_p[0] != 1) close(out_p[0]);
                char* const argv[] = {const_cast<char*>(kWc), nullptr};
                execv(kWc, argv);
                _exit(127);
            }
            close(in_p[0]);
            close(out_p[1]);
            if (cpid > 0) {
                int st = -1;
                waitpid(cpid, &st, 0);
                char obuf[64]{};
                const ssize_t on = read(out_p[0], obuf, sizeof(obuf) - 1);
                close(out_p[0]);
                exec_ok = (poll_out && poll_in && st == 0 && on > 0 &&
                           strncmp(obuf, "lines=1 words=2 bytes=11", 24) == 0);
            } else {
                close(out_p[0]);
            }
        }
        unlink(kWc);
    }

    // 8. Batched readfile/writefile (kernel attr file, IPC small/large files, dirfd, ENOENT cancel).
    bool rf_ok = false;
    {
        uint8_t rbuf[8]{};
        const ssize_t rn = readfile(AT_FDCWD, "/dev/urandom", rbuf, sizeof(rbuf), 0);
        bool rnz = false;
        for (size_t i = 0; i < sizeof(rbuf); ++i) if (rbuf[i] != 0) rnz = true;

        const char* msg = "batch-io";
        const ssize_t wn = writefile(AT_FDCWD, "/var/tmp/lctmp/rf.txt", msg, 8, 0);
        char sbuf[32]{};
        const ssize_t sn = readfile(AT_FDCWD, "/var/tmp/lctmp/rf.txt", sbuf, sizeof(sbuf) - 1, 0);

        bool dirfd_ok = false;
        const int dfd = open("/var/tmp/lctmp", O_RDONLY);
        if (dfd >= 0) {
            char dbuf[32]{};
            const ssize_t dn = readfile(dfd, "rf.txt", dbuf, sizeof(dbuf) - 1, 0);
            dirfd_ok = (dn >= 8 && strcmp(dbuf, "batch-io") == 0);
            close(dfd);
        }

        // Large (> 104B) writefile + readfile exercising the 3-SQE SHM batch path.
        char lsrc[160]{};
        for (size_t i = 0; i < sizeof(lsrc); ++i) lsrc[i] = static_cast<char>('A' + (i % 26));
        const ssize_t lwn = writefile(AT_FDCWD, "/var/tmp/lctmp/rf_big.txt", lsrc, sizeof(lsrc), 0);
        char ldst[160]{};
        const ssize_t lrn = readfile(AT_FDCWD, "/var/tmp/lctmp/rf_big.txt", ldst, sizeof(ldst), 0);
        const bool big_ok = (lwn == static_cast<ssize_t>(sizeof(lsrc)) &&
                             lrn == static_cast<ssize_t>(sizeof(ldst)) &&
                             memcmp(lsrc, ldst, sizeof(lsrc)) == 0);

        const ssize_t miss = readfile(AT_FDCWD, "/var/tmp/lctmp/no_such_file", sbuf, sizeof(sbuf), 0);
        unlink("/var/tmp/lctmp/rf.txt");
        unlink("/var/tmp/lctmp/rf_big.txt");

        rf_ok = (rn == 8 && rnz && wn == 8 && sn >= 8 && strcmp(sbuf, "batch-io") == 0 &&
                 dirfd_ok && big_ok && miss == -1 && large_file_io());
    }
    fs_ok = rmdir("/var/tmp/lctmp") == 0 && fs_ok; // everything in there is gone

    // 10. POSIX PATH_MAX (4096) / NAME_MAX (255) end-to-end test with >150-byte nested paths.
    static_assert(PATH_MAX == 4096, "PATH_MAX must be 4096");
    static_assert(NAME_MAX == 255, "NAME_MAX must be 255");
    static constexpr char kRoot[] = "/var/tmp";
    bool path_max_ok = access(kRoot, F_OK) != 0;
    if (path_max_ok) {
        printf("[libctest] path_max skipped: no %s\n", kRoot);
    } else {
        char deep_dir[80], long_file[256], long_file2[256];
        snprintf(deep_dir, sizeof(deep_dir), "%s/piglit/tests/spec/glsl-1.10/execution/variable-indexing", kRoot);
        static constexpr char kName[] = "vs-temp-array-mat4-index-col-row-wr-long-path-verification-for-posix-path-max.shader_test";
        snprintf(long_file, sizeof(long_file), "%s/%s", deep_dir, kName);
        snprintf(long_file2, sizeof(long_file2), "%s/vs-temp-array-mat4-index-col-row-wr-renamed-long-path-verification-path-max.shader_test", deep_dir);
        const size_t root_len = sizeof(kRoot) - 1;
        for (size_t i = root_len + 1; i <= strlen(deep_dir); ++i) {
            if (deep_dir[i] != '/' && deep_dir[i] != '\0') continue;
            const char end = deep_dir[i];
            deep_dir[i] = '\0';
            mkdir(deep_dir, 0755);
            deep_dir[i] = end;
        }
        const char* payload = "[require]\nGLSL >= 1.10\n";
        const size_t plen = strlen(payload);
        bool wr_ok = false, rd_ok = false, st_ok = false, cwd_ok = false, ren_ok = false, unl_ok = false;

        int fd = open(long_file, O_CREAT | O_RDWR | O_TRUNC, 0666);
        if (fd >= 0) {
            const ssize_t wn = write(fd, payload, plen);
            wr_ok = (wn == static_cast<ssize_t>(plen));
            close(fd);
        }
        struct stat st{};
        if (stat(long_file, &st) == 0 && S_ISREG(st.st_mode) && st.st_size == static_cast<uint32_t>(plen)) {
            st_ok = true;
        }
        fd = open(long_file, O_RDONLY);
        if (fd >= 0) {
            struct stat fst{};
            char rbuf[64]{};
            const ssize_t rn = read(fd, rbuf, sizeof(rbuf) - 1);
            rd_ok = (fstat(fd, &fst) == 0 && fst.st_size == static_cast<uint32_t>(plen) &&
                     rn == static_cast<ssize_t>(plen) && strcmp(rbuf, payload) == 0);
            close(fd);
        }
        char cwdbuf[256]{};
        if (chdir(deep_dir) == 0 && getcwd(cwdbuf, sizeof(cwdbuf)) != nullptr &&
            strcmp(cwdbuf, deep_dir) == 0) {
            const int rfd = open(kName, O_RDONLY);
            if (rfd >= 0) {
                char rbuf[64]{};
                const ssize_t rn = read(rfd, rbuf, sizeof(rbuf) - 1);
                cwd_ok = (rn == static_cast<ssize_t>(plen) && strcmp(rbuf, payload) == 0);
                close(rfd);
            }
            chdir("/");
        }
        if (rename(long_file, long_file2) == 0) {
            struct stat st2{};
            ren_ok = (stat(long_file, &st2) != 0 && stat(long_file2, &st2) == 0 &&
                      st2.st_size == static_cast<uint32_t>(plen));
        }
        if (unlink(long_file2) == 0) {
            struct stat st3{};
            unl_ok = (stat(long_file2, &st3) != 0);
        }
        const size_t file_len = strlen(long_file);
        for (char* end = deep_dir + strlen(deep_dir); end > deep_dir + root_len; end = strrchr(deep_dir, '/')) {
            *end = '\0';
            rmdir(deep_dir);
        }
        path_max_ok = (file_len > 150 && wr_ok && st_ok && rd_ok && cwd_ok && ren_ok && unl_ok);
    }

    // Exercise the shader math runtime on the 7400, including a value just
    // above the halfway point between two floats. Avoid constant folding.
#if defined(__powerpc__) && !defined(__powerpc64__)
    volatile int64_t negative = -4294967297LL;
    volatile uint64_t midpoint = (1ULL << 63) + (1ULL << 39);
    volatile double fraction = -4294967297.75;
    if (static_cast<double>(negative) != -4294967297.0 ||
        static_cast<float>(negative) != -0x1p32f ||
        static_cast<float>(midpoint) != 0x1p63f ||
        static_cast<float>(midpoint + 1) != 0x1.000002p63f ||
        static_cast<int64_t>(fraction) != -4294967297LL) return 2;
#endif
    if (sqrtf(0.25f) != 0.5f) return 3;

    // Demand-zero private mmap reused far beyond its size, and MAP_SHARED anonymous memory across fork.
    bool mmap_ok = true;
    void* first = nullptr;
    for (int i = 0; i < 64 && mmap_ok; ++i) {
        const size_t len = 512u * 1024u;
        auto* m = static_cast<volatile unsigned char*>(mmap(nullptr, len, PROT_READ | PROT_WRITE,
                                                            MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
        if (m == MAP_FAILED || m[0] != 0 || m[len - 1] != 0) mmap_ok = false;
        if (!mmap_ok) break;
        if (!first) first = const_cast<unsigned char*>(m);
        m[0] = 1;
        m[len - 1] = 2;
        mmap_ok = (const_cast<unsigned char*>(m) == first) && munmap(const_cast<unsigned char*>(m), len) == 0;
    }
    auto* sh = static_cast<volatile int*>(mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));
    if (mmap_ok && sh != MAP_FAILED) {
        *sh = 0;
        const pid_t pid = fork();
        if (pid == 0) {
            *sh = 42;
            exit(0);
        }
        int st = -1;
        mmap_ok = pid > 0 && waitpid(pid, &st, 0) == pid && st == 0 && *sh == 42;
        munmap(const_cast<int*>(sh), 4096);
    } else {
        mmap_ok = false;
    }
    if (!mmap_ok) return 4;

#if defined(__x86_64__)
    // More address space than any one page directory covers; system calls and forked processes reach all of it.
    constexpr size_t kBig = size_t{3} << 30, kStep = size_t{512} << 20;
    auto* big = static_cast<unsigned char*>(mmap(nullptr, kBig, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    if (big == MAP_FAILED) return 5;
    bool big_ok = true;
    for (size_t at = 0; at < kBig; at += kStep) big_ok = big_ok && big[at] == 0, big[at] = static_cast<unsigned char>(1 + at / kStep);
    const pid_t child = fork();
    if (child == 0) {
        for (size_t at = 0; at < kBig; at += kStep)
            if (big[at] != 1 + at / kStep) exit(1);
        big[kBig - 1] = 9;
        exit(0);
    }
    int big_st = -1, big_p[2];
    big_ok = big_ok && child > 0 && waitpid(child, &big_st, 0) == child && big_st == 0 && big[kBig - 1] == 0;
    if (!big_ok || pipe(big_p) != 0) return 5;
    big_ok = write(big_p[1], big + kStep, 1) == 1 && read(big_p[0], big + kBig - 4096, 1) == 1 && big[kBig - 4096] == 2;
    close(big_p[0]), close(big_p[1]);
    if (munmap(big, kBig) != 0 || !big_ok) return 5;
#endif

    // 11. vDSO high-resolution monotonic timer verification.
    bool vdso_ok = true;
    {
        uint64_t s0 = 0, s1 = 0;
        uint32_t ns0 = 0, ns1 = 0;
        const bool active = abi::vdso_monotonic_timespec(&s0, &ns0);
#if defined(__aarch64__) || defined(__riscv) || defined(__powerpc__) || (defined(__sparc__) && defined(__arch64__))
        if (!active) vdso_ok = false;
#endif
        if (active) {
            uint64_t prev = s0 * 1000000000ULL + ns0;
            for (int i = 0; i < 1000; ++i) {
                uint64_t sc = 0;
                uint32_t nsc = 0;
                if (!abi::vdso_monotonic_timespec(&sc, &nsc) || nsc >= 1000000000u) {
                    vdso_ok = false;
                    break;
                }
                const uint64_t cur = sc * 1000000000ULL + nsc;
                if (cur < prev) { vdso_ok = false; break; }
                prev = cur;
            }
            usleep(15000);
            if (!abi::vdso_monotonic_timespec(&s1, &ns1) || ns1 >= 1000000000u) {
                vdso_ok = false;
            } else {
                const uint64_t t0 = s0 * 1000000000ULL + ns0;
                const uint64_t t1 = s1 * 1000000000ULL + ns1;
                const uint64_t dt_ns = t1 >= t0 ? (t1 - t0) : 0ULL;
                struct timespec cg{};
                const int cg_rc = clock_gettime(CLOCK_MONOTONIC, &cg);
                const uint64_t t_cg = static_cast<uint64_t>(cg.tv_sec) * 1000000000ULL +
                                      static_cast<uint64_t>(cg.tv_nsec);
                if (dt_ns < 5000000ULL || dt_ns > 5000000000ULL || cg_rc != 0 || t_cg < t1) {
                    vdso_ok = false;
                }
            }
        }
    }

    const struct {
        const char* name;
        bool ok;
    } parts[] = {{"fp", fp_ok}, {"mem", mem_ok}, {"rng", rng_ok}, {"fs", fs_ok}, {"sock", sock_ok}, {"stdio", stdio_ok}, {"env", env_ok}, {"srv_sock", srv_sock_ok}, {"exec", exec_ok}, {"rf", rf_ok}, {"path_max", path_max_ok}, {"vdso", vdso_ok}, {"wide", wide_ok()}};
    bool all = true;
    for (const auto& p : parts)
        if (!p.ok) printf("[libctest] %s failed\n", p.name), all = false;
    return all ? 0 : 1;
}
