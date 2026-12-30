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

bool safe_ctl_arg(const char* s, size_t n) {
    if (!s || n == 0) return false;
    for (size_t i = 0; i < n; ++i) {
        if (static_cast<unsigned char>(s[i]) <= 0x20u) return false;
    }
    return true;
}

bool resolve_abs(const char* in, char* out, size_t cap) {
    if (!in || !*in) return false;
    if (in[0] == '/') {
        const int n = snprintf(out, cap, "%s", in);
        return n > 0 && static_cast<size_t>(n) < cap;
    }
    char cwd[256];
    if (!getcwd(cwd, sizeof(cwd))) strcpy(cwd, "/");
    const char* rel = (in[0] == '.' && in[1] == '/') ? in + 2 : in;
    const size_t cl = strlen(cwd);
    const int n = snprintf(out, cap, (cl > 0 && cwd[cl - 1] == '/') ? "%s%s" : "%s/%s", cwd, rel);
    return n > 0 && static_cast<size_t>(n) < cap;
}

bool append_fmt(char* buf, size_t cap, size_t& pos, const char* fmt, ...) {
    if (pos >= cap) return false;
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf + pos, cap - pos, fmt, ap);
    va_end(ap);
    if (n < 0 || static_cast<size_t>(n) >= cap - pos) return false;
    pos += static_cast<size_t>(n);
    return true;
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
    const char* loop_offset = nullptr;
    size_t loop_offset_len = 0;
    const char* subvol = nullptr;
    size_t subvol_len = 0;
    const char* subvolid = nullptr;
    size_t subvolid_len = 0;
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
                else if (n > 7 && memcmp(p, "offset=", 7) == 0) {
                    for (size_t k = 7; k < n; ++k) {
                        if (p[k] < '0' || p[k] > '9') {
                            fprintf(stderr, "mount: invalid offset option '%.*s'\n", static_cast<int>(n), p);
                            return 2;
                        }
                    }
                    want_loop = true;
                    loop_offset = p + 7;
                    loop_offset_len = n - 7;
                } else if (n > 7 && memcmp(p, "subvol=", 7) == 0) {
                    subvol = p + 7;
                    subvol_len = n - 7;
                } else if (n > 9 && memcmp(p, "subvolid=", 9) == 0) {
                    for (size_t k = 9; k < n; ++k) {
                        if (p[k] < '0' || p[k] > '9') {
                            fprintf(stderr, "mount: invalid subvolid option '%.*s'\n", static_cast<int>(n), p);
                            return 2;
                        }
                    }
                    subvolid = p + 9;
                    subvolid_len = n - 9;
                } else {
                    fprintf(stderr, "mount: unsupported mount option '%.*s'\n", static_cast<int>(n), p);
                    return 2;
                }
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
    if (!safe_ctl_arg(src, strlen(src)) || !safe_ctl_arg(tgt, strlen(tgt)) ||
        (fstype && !safe_ctl_arg(fstype, strlen(fstype))) ||
        (subvol && !safe_ctl_arg(subvol, subvol_len))) {
        fprintf(stderr, "mount: whitespace or control characters not allowed in mount arguments\n");
        return 2;
    }

    char abs_tgt[256];
    if (!resolve_abs(tgt, abs_tgt, sizeof(abs_tgt))) {
        fprintf(stderr, "mount: target path too long\n");
        return 1;
    }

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
        int cn = 0;
        if (c2) {
            cn = snprintf(cmd, sizeof(cmd), "mount %s %.*s %s", host, static_cast<int>(c2 - rest), rest,
                          c2[1] ? c2 + 1 : "/");
        } else {
            cn = snprintf(cmd, sizeof(cmd), "mount %s %s", host, *rest ? rest : "/");
        }
        if (cn <= 0 || static_cast<size_t>(cn) >= sizeof(cmd)) {
            fprintf(stderr, "mount: nfs command too long\n");
            return 1;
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
        const int sn = snprintf(abs_src, sizeof(abs_src), "%s", src);
        if (sn <= 0 || static_cast<size_t>(sn) >= sizeof(abs_src)) {
            fprintf(stderr, "mount: source path too long\n");
            return 1;
        }
    } else {
        if (!resolve_abs(src, abs_src, sizeof(abs_src))) {
            fprintf(stderr, "mount: source path too long\n");
            return 1;
        }
        if (!use_svc) {
            struct stat st{};
            if (stat(abs_src, &st) == 0 && S_ISREG(st.st_mode)) use_svc = true;
        }
    }

    if (use_svc) {
        char cmd[384];
        size_t pos = 0;
        bool ok = append_fmt(cmd, sizeof(cmd), pos, "mount");
        if (ok && fstype) ok = append_fmt(cmd, sizeof(cmd), pos, " -t %s", fstype);
        if (ok && (want_loop || subvol || subvolid)) {
            const char* sep = " -o ";
            auto add_opt = [&](const char* fmt, const char* val = nullptr, int vlen = 0) {
                if (!ok) return;
                ok = val ? append_fmt(cmd, sizeof(cmd), pos, "%s%s%.*s", sep, fmt, vlen, val)
                         : append_fmt(cmd, sizeof(cmd), pos, "%s%s", sep, fmt);
                sep = ",";
            };
            if (want_loop) add_opt("loop");
            if (rw) add_opt("rw");
            else if (ro) add_opt("ro");
            if (loop_offset) add_opt("offset=", loop_offset, static_cast<int>(loop_offset_len));
            if (subvol) add_opt("subvol=", subvol, static_cast<int>(subvol_len));
            if (subvolid) add_opt("subvolid=", subvolid, static_cast<int>(subvolid_len));
        } else if (ok && rw) {
            ok = append_fmt(cmd, sizeof(cmd), pos, " rw");
        } else if (ok && ro) {
            ok = append_fmt(cmd, sizeof(cmd), pos, " ro");
        }
        if (ok) ok = append_fmt(cmd, sizeof(cmd), pos, " %s %s", abs_src, abs_tgt);
        if (!ok) {
            fprintf(stderr, "mount: command too long\n");
            return 1;
        }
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
