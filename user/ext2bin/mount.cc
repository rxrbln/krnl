// mount — mount block devices, image files (auto-loop), NFS shares, or Plan 9 services
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace {

int list_mounts() {
    const int fd = open("/proc/mounts", O_RDONLY);
    if (fd < 0) {
        perror("mount: /proc/mounts");
        return 1;
    }
    char buf[4096];
    ssize_t n;
    while ((n = read(fd, buf, sizeof(buf))) > 0) {
        fwrite(buf, 1, static_cast<size_t>(n), stdout);
    }
    close(fd);
    return 0;
}

void resolve_abs(const char* in, char* out, size_t cap) {
    if (!in || !*in || in[0] == '/') {
        snprintf(out, cap, "%s", in ? in : "");
        return;
    }
    char cwd[256];
    if (!getcwd(cwd, sizeof(cwd))) strcpy(cwd, "/");
    const char* rel = (in[0] == '.' && in[1] == '/') ? in + 2 : in;
    const size_t cl = strlen(cwd);
    snprintf(out, cap, (cl > 0 && cwd[cl - 1] == '/') ? "%s%s" : "%s/%s", cwd, rel);
}

bool is_spec_prefix(const char* s) {
    return strncmp(s, "/dev/", 5) == 0 || strncmp(s, "UUID=", 5) == 0 ||
           strncmp(s, "LABEL=", 6) == 0 || strncmp(s, "PARTUUID=", 9) == 0;
}

int write_cmd(const char* path, const char* cmd) {
    const int fd = open(path, O_WRONLY);
    if (fd < 0) return -1;
    const size_t len = strlen(cmd);
    const ssize_t n = write(fd, cmd, len);
    const int saved = errno;
    close(fd);
    errno = saved;
    return n == static_cast<ssize_t>(len) ? 0 : -1;
}

void usage() {
    fprintf(stderr,
            "usage: mount [-t TYPE] [-o OPTS] [-r] SOURCE TARGET\n"
            "       mount                                (list mounts)\n");
}

} // namespace

extern "C" int main(int argc, char** argv) {
    if (argc == 1) return list_mounts();

    const char* fstype = nullptr;
    const char* opts = nullptr;
    bool ro = false;
    bool rw = false;
    bool want_loop = false;
    const char* src = nullptr;
    const char* tgt = nullptr;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "-t") == 0 && i + 1 < argc) {
            fstype = argv[++i];
        } else if (strcmp(argv[i], "-o") == 0 && i + 1 < argc) {
            opts = argv[++i];
            for (const char* p = opts; *p;) {
                const char* q = strchr(p, ',');
                const size_t n = q ? static_cast<size_t>(q - p) : strlen(p);
                if (n == 4 && memcmp(p, "loop", 4) == 0) want_loop = true;
                else if (n == 2 && memcmp(p, "ro", 2) == 0) { ro = true; rw = false; }
                else if (n == 2 && memcmp(p, "rw", 2) == 0) { rw = true; ro = false; }
                p = q ? q + 1 : p + n;
            }
        } else if (strcmp(argv[i], "-r") == 0 || strcmp(argv[i], "--read-only") == 0) {
            ro = true;
            rw = false;
        } else if (strcmp(argv[i], "-w") == 0 || strcmp(argv[i], "--rw") == 0) {
            rw = true;
            ro = false;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            usage();
            return 0;
        } else if (argv[i][0] == '-') {
            usage();
            return 2;
        } else if (!src) {
            src = argv[i];
        } else if (!tgt) {
            tgt = argv[i];
        } else {
            usage();
            return 2;
        }
    }
    if (!src || !tgt) {
        usage();
        return 2;
    }

    char abs_tgt[256];
    resolve_abs(tgt, abs_tgt, sizeof(abs_tgt));

    // NFS share: "ip:/export" or "ip:port:/export"
    if (fstype && (strcmp(fstype, "nfs") == 0 || strcmp(fstype, "nfs4") == 0)) {
        const char* colon = strchr(src, ':');
        if (!colon) {
            fprintf(stderr, "mount: invalid nfs source '%s'\n", src);
            return 1;
        }
        char host[64]{};
        const size_t hlen = static_cast<size_t>(colon - src);
        if (hlen >= sizeof(host)) return 1;
        memcpy(host, src, hlen);
        const char* rest = colon + 1;
        char cmd[256];
        const char* c2 = strchr(rest, ':');
        if (c2) {
            snprintf(cmd, sizeof(cmd), "mount %s %.*s %s", host, static_cast<int>(c2 - rest), rest,
                     c2[1] ? c2 + 1 : "/");
        } else {
            snprintf(cmd, sizeof(cmd), "mount %s %s", host, *rest ? rest : "/");
        }
        if (write_cmd("/nfs/ctl", cmd) != 0) {
            perror("mount: /nfs/ctl");
            return 1;
        }
        if (strcmp(abs_tgt, "/nfs") != 0) {
            abi::IoRing ring;
            usr::ring_init(ring);
            abi::Sqe mq = usr::make_sqe(abi::OpCode::kMount, 0, reinterpret_cast<uintptr_t>(abs_tgt),
                                        static_cast<uint32_t>(strlen(abs_tgt)), 0, 1);
            mq.aux[0] = reinterpret_cast<uintptr_t>("/nfs");
            mq.aux[1] = 4;
            if (usr::ring_call(ring, mq) < 0) {
                fprintf(stderr, "mount: failed to bind /nfs at %s\n", abs_tgt);
                return 1;
            }
        }
        return 0;
    }

    // Decide whether this is a block volume/image file (handled by init via /proc/svc) or a service name.
    bool use_svc = want_loop || fstype != nullptr || rw || ro || is_spec_prefix(src) ||
                   src[0] == '/' || strchr(src, '/') != nullptr;
    char abs_src[256];
    if (is_spec_prefix(src)) {
        snprintf(abs_src, sizeof(abs_src), "%s", src);
    } else {
        resolve_abs(src, abs_src, sizeof(abs_src));
        if (!use_svc) {
            struct stat st{};
            if (stat(abs_src, &st) == 0 && S_ISREG(st.st_mode)) use_svc = true;
        }
    }

    if (use_svc) {
        char cmd[384];
        size_t pos = static_cast<size_t>(snprintf(cmd, sizeof(cmd), "mount"));
        if (fstype) pos += static_cast<size_t>(snprintf(cmd + pos, sizeof(cmd) - pos, " -t %s", fstype));
        if (want_loop) {
            pos += static_cast<size_t>(snprintf(cmd + pos, sizeof(cmd) - pos, " -o loop%s",
                                                rw ? ",rw" : (ro ? ",ro" : "")));
        } else if (rw) {
            pos += static_cast<size_t>(snprintf(cmd + pos, sizeof(cmd) - pos, " rw"));
        } else if (ro) {
            pos += static_cast<size_t>(snprintf(cmd + pos, sizeof(cmd) - pos, " ro"));
        }
        snprintf(cmd + pos, sizeof(cmd) - pos, " %s %s", abs_src, abs_tgt);
        if (write_cmd("/proc/svc", cmd) != 0) {
            fprintf(stderr, "mount: mounting %s on %s failed: %s\n", src, tgt, strerror(errno));
            return 1;
        }
        return 0;
    }

    // Plain Plan 9 service mount: "mount <service> <target>"
    abi::IoRing ring;
    usr::ring_init(ring);
    abi::Sqe mq = usr::make_sqe(abi::OpCode::kMount, 0, reinterpret_cast<uintptr_t>(abs_tgt),
                                static_cast<uint32_t>(strlen(abs_tgt)), 0, 1);
    mq.aux[0] = reinterpret_cast<uintptr_t>(src);
    mq.aux[1] = strlen(src);
    if (usr::ring_call(ring, mq) != abi::kErrOk) {
        fprintf(stderr, "mount: mounting %s on %s failed\n", src, tgt);
        return 1;
    }
    return 0;
}
