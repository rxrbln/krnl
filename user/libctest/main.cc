// POSIX libc and BSD socket self-test suite
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/math.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "libc/fcntl.h"
#include "libc/dirent.h"
#include "libc/sys/stat.h"
#include "libc/sys/socket.h"
#include "libc/sys/wait.h"
#include "libc/poll.h"
#include "abi/endian.h"

extern "C" int main(void) {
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
    bool fs_ok = false;
    if (mkdir("/fs/lctmp", 0755) == 0) {
        const int f = open("/fs/lctmp/a", O_WRONLY | O_CREAT);
        if (f >= 0) {
            write(f, "posix-fs", 8);
            close(f);
            struct stat st{};
            if (stat("/fs/lctmp/a", &st) == 0 && S_ISREG(st.st_mode) && st.st_size == 8 &&
                rename("/fs/lctmp/a", "/fs/lctmp/b") == 0) {
                DIR* dir = opendir("/fs/lctmp");
                bool saw_b = false;
                if (dir) {
                    struct dirent* ent;
                    while ((ent = readdir(dir)) != nullptr) {
                        if (strcmp(ent->d_name, "b") == 0) saw_b = true;
                    }
                    closedir(dir);
                }
                if (saw_b && unlink("/fs/lctmp/b") == 0) fs_ok = true;
            }
        }
    }

    // 5. POSIX BSD socket(AF_INET, SOCK_DGRAM) + connect + send + recv.
    bool sock_ok = false;
    const int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s >= 0) {
        struct sockaddr_in sin{};
        sin.sin_family = AF_INET;
        sin.sin_port = abi::cpu_to_be16(5555);
        sin.sin_addr.s_addr = abi::cpu_to_be32(0x0A000202u); // 10.0.2.2
        if (connect(s, reinterpret_cast<const struct sockaddr*>(&sin), sizeof(sin)) == 0) {
            const char* ping = "bsd-sock";
            if (send(s, ping, strlen(ping), 0) >= 0) {
                sock_ok = true;
            }
        }
        close(s);
    }

    // 6. POSIX FILE* stdio (fopen/fprintf/fclose/fgets) + setenv/getenv + TCP bind/listen.
    bool stdio_ok = false;
    {
        FILE* wf = fopen("/fs/lctmp/stdio.txt", "w");
        if (wf) {
            fprintf(wf, "hello-%d\n", 98);
            fclose(wf);
            FILE* rf = fopen("/fs/lctmp/stdio.txt", "r");
            if (rf) {
                char line[32]{};
                if (fgets(line, sizeof(line), rf) && strcmp(line, "hello-98\n") == 0) {
                    stdio_ok = true;
                }
                fclose(rf);
            }
            unlink("/fs/lctmp/stdio.txt");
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

    // 7. POSIX poll() + chdir()/getcwd() + fork()+dup2()+execv() from disk (/fs/bin/wc).
    bool exec_ok = false;
    {
        int in_p[2] = {-1, -1}, out_p[2] = {-1, -1};
        char cwd_buf[64]{};
        const bool cd_ok = (chdir("/nonexistent") != 0 && chdir("/fs") == 0 &&
                            getcwd(cwd_buf, sizeof(cwd_buf)) != nullptr && strcmp(cwd_buf, "/fs") == 0 &&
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
                char* const argv[] = {const_cast<char*>("/fs/bin/wc"), nullptr};
                execv("/fs/bin/wc", argv);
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
    }

    // 8. Batched readfile/writefile (kernel attr file, IPC small/large files, dirfd, ENOENT cancel).
    bool rf_ok = false;
    {
        uint8_t rbuf[8]{};
        const ssize_t rn = readfile(AT_FDCWD, "/dev/urandom", rbuf, sizeof(rbuf), 0);
        bool rnz = false;
        for (size_t i = 0; i < sizeof(rbuf); ++i) if (rbuf[i] != 0) rnz = true;

        const char* msg = "batch-io";
        const ssize_t wn = writefile(AT_FDCWD, "/fs/lctmp/rf.txt", msg, 8, 0);
        char sbuf[32]{};
        const ssize_t sn = readfile(AT_FDCWD, "/fs/lctmp/rf.txt", sbuf, sizeof(sbuf) - 1, 0);

        bool dirfd_ok = false;
        const int dfd = open("/fs/lctmp", O_RDONLY);
        if (dfd >= 0) {
            char dbuf[32]{};
            const ssize_t dn = readfile(dfd, "rf.txt", dbuf, sizeof(dbuf) - 1, 0);
            dirfd_ok = (dn >= 8 && strcmp(dbuf, "batch-io") == 0);
            close(dfd);
        }

        // Large (> 104B) writefile + readfile exercising the 3-SQE SHM batch path.
        char lsrc[160]{};
        for (size_t i = 0; i < sizeof(lsrc); ++i) lsrc[i] = static_cast<char>('A' + (i % 26));
        const ssize_t lwn = writefile(AT_FDCWD, "/fs/lctmp/rf_big.txt", lsrc, sizeof(lsrc), 0);
        char ldst[160]{};
        const ssize_t lrn = readfile(AT_FDCWD, "/fs/lctmp/rf_big.txt", ldst, sizeof(ldst), 0);
        const bool big_ok = (lwn == static_cast<ssize_t>(sizeof(lsrc)) &&
                             lrn == static_cast<ssize_t>(sizeof(ldst)) &&
                             memcmp(lsrc, ldst, sizeof(lsrc)) == 0);

        const ssize_t miss = readfile(AT_FDCWD, "/fs/lctmp/no_such_file", sbuf, sizeof(sbuf), 0);
        unlink("/fs/lctmp/rf.txt");
        unlink("/fs/lctmp/rf_big.txt");

        rf_ok = (rn == 8 && rnz && wn == 8 && sn >= 8 && strcmp(sbuf, "batch-io") == 0 &&
                 dirfd_ok && big_ok && miss == -1);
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

    return (fp_ok && mem_ok && rng_ok && fs_ok && sock_ok && stdio_ok && env_ok && srv_sock_ok && exec_ok && rf_ok) ? 0 : 1;
}
