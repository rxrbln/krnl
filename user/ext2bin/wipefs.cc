// wipefs: inspect and erase filesystem, swap, LUKS, and partition-table magic signatures
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "fs/blkid.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/getopt.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace {

int usage() {
    fprintf(stderr,
            "usage: wipefs [-a] [-i] [-n] [-f] [-q] [-o offset]... [-t types] device...\n"
            "  -a: wipe all detected filesystem, swap, LUKS, and partition-table signatures\n"
            "  -i: ask before wiping each signature\n"
            "  -o: wipe only the signature at byte offset (decimal or 0x hex)\n"
            "  -t: filter by comma-separated types (prefix 'no' to negate, e.g. -t nodisk)\n"
            "  -n: dry run, do not write to the device\n"
            "  -f: force wiping\n"
            "  -q: quiet\n");
    return 1;
}

bool type_matches_filter(const char* type, const char* filter) {
    if (!filter || !*filter) return true;
    bool negate = false;
    const char* p = filter;
    if (strncmp(p, "no", 2) == 0) {
        negate = true;
        p += 2;
    }
    const size_t tlen = strlen(type);
    bool listed = false;
    while (*p) {
        const char* comma = strchr(p, ',');
        const size_t n = comma ? static_cast<size_t>(comma - p) : strlen(p);
        if (n == tlen && memcmp(p, type, n) == 0) {
            listed = true;
            break;
        }
        p = comma ? comma + 1 : p + n;
    }
    return negate ? !listed : listed;
}

// Unified reader/writer over either a blk-srv BlockDev (/dev/blk*, /dev/loop*) or a regular image file.
struct Target {
    bool is_blk = false;
    usr::BlockDev blk{};
    int fd = -1;
    uint64_t bytes = 0;
    uint32_t sector = 512u;

    bool open_target(const char* path, bool rw) {
        if (strncmp(path, "/dev/blk", 8) == 0 || strncmp(path, "/dev/loop", 9) == 0) {
            is_blk = true;
            if (!blk.open_or_tell("wipefs", path, rw)) return false;
            bytes = blk.bytes;
            sector = blk.sector;
            return true;
        }
        fd = open(path, rw ? O_RDWR : O_RDONLY);
        if (fd < 0) {
            fprintf(stderr, "wipefs: %s: cannot open (errno=%d)\n", path, errno);
            return false;
        }
        struct stat st{};
        if (fstat(fd, &st) == 0 && st.st_size > 0) bytes = static_cast<uint64_t>(st.st_size);
        return true;
    }

    bool read_at(uint64_t off, uint8_t* dst, size_t len) {
        if (is_blk) {
            uint8_t sec[512];
            size_t done = 0;
            while (done < len) {
                const uint64_t cur = off + done;
                const uint64_t sec_off = cur & ~511ULL;
                const size_t in_sec = static_cast<size_t>(cur & 511ULL);
                const size_t n = (512u - in_sec < len - done) ? (512u - in_sec) : (len - done);
                if (!blk.read(sec_off, sec, sizeof(sec))) return false;
                memcpy(dst + done, sec + in_sec, n);
                done += n;
            }
            return true;
        }
        size_t done = 0;
        while (done < len) {
            const ssize_t r = pread(fd, dst + done, len - done, static_cast<off_t>(off + done));
            if (r <= 0) return false;
            done += static_cast<size_t>(r);
        }
        return true;
    }

    bool wipe_bytes(uint64_t off, uint32_t len, uint8_t* old_out) {
        if (len == 0u) return true;
        if (!read_at(off, old_out, len)) return false;
        if (is_blk) {
            blkid::Signature tmp{};
            tmp.magic_off = off;
            tmp.magic_len = len;
            return blk.wipe_signature(tmp);
        }
        uint8_t zeros[64]{};
        size_t done = 0;
        while (done < len) {
            const size_t n = (len - done < sizeof(zeros)) ? (len - done) : sizeof(zeros);
            const ssize_t w = pwrite(fd, zeros, n, static_cast<off_t>(off + done));
            if (w <= 0) return false;
            done += static_cast<size_t>(w);
        }
        return true;
    }

    bool finish(bool rw) {
        if (is_blk) return blk.finish() || !rw;
        bool ok = true;
        if (rw && fd >= 0) ok = (fsync(fd) == 0);
        if (fd >= 0) close(fd);
        fd = -1;
        return ok;
    }
};

bool probe_target(Target& t, usr::Vec<blkid::Signature>& sigs) {
    sigs.clear();
    usr::Vec<uint8_t> head;
    if (!head.resize(blkid::kProbeBytes)) return false;
    for (size_t at = 0; at < head.size(); at += 4096u) {
        if (!t.read_at(at, head.data() + at, 4096u)) memset(head.data() + at, 0, 4096u);
    }
    blkid::probe_head(head.data(), head.size(), [&](const blkid::Signature& s) { (void)sigs.push(s); });
    if (t.bytes > 0) {
        blkid::probe_backups(t.bytes, t.sector,
                             [&](uint64_t off, uint8_t* dst, size_t len) { return t.read_at(off, dst, len); },
                             [&](const blkid::Signature& s) { (void)sigs.push(s); });
    }
    return true;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    bool wipe_all = false;
    bool interactive = false;
    bool dry_run = false;
    bool quiet = false;
    const char* type_filter = nullptr;
    usr::Vec<uint64_t> offsets;

    for (int c; (c = getopt(argc, argv, "ainfqo:t:h")) != -1;) {
        switch (c) {
        case 'a': wipe_all = true; break;
        case 'i': interactive = true; break;
        case 'n': dry_run = true; break;
        case 'f': break; // accepted for Linux wipefs compatibility
        case 'q': quiet = true; break;
        case 't': type_filter = optarg; break;
        case 'o': {
            uint64_t off = 0;
            if (!usr::parse_num(optarg, uint64_t{0}, ~uint64_t{0}, &off) || !offsets.push(off)) {
                fprintf(stderr, "wipefs: invalid offset '%s'\n", optarg);
                return 1;
            }
            break;
        }
        default: return usage();
        }
    }
    if (optind >= argc) return usage();

    const bool do_wipe = wipe_all || !offsets.empty();
    const bool open_rw = do_wipe && !dry_run;
    int exit_code = 0;
    bool printed_header = false;

    for (int argi = optind; argi < argc; ++argi) {
        const char* const path = argv[argi];
        Target t;
        if (!t.open_target(path, open_rw)) {
            exit_code = 1;
            continue;
        }
        usr::Vec<blkid::Signature> sigs;
        if (!probe_target(t, sigs)) {
            fprintf(stderr, "wipefs: %s: out of memory\n", path);
            (void)t.finish(false);
            return 1;
        }

        if (!do_wipe) {
            if (!quiet && !printed_header && !sigs.empty()) {
                printf("%-16s %-10s %-12s %-36s %s\n", "DEVICE", "OFFSET", "TYPE", "UUID", "LABEL");
                printed_header = true;
            }
            for (size_t i = 0; i < sigs.size(); ++i) {
                const blkid::Signature& s = sigs[i];
                if (!type_matches_filter(s.type, type_filter)) continue;
                printf("%-16s 0x%-8llx %-12s %-36s %s%s\n",
                       path,
                       static_cast<unsigned long long>(s.magic_off),
                       s.type,
                       s.uuid[0] ? s.uuid : "",
                       s.label[0] ? s.label : "",
                       s.is_backup ? (s.label[0] ? " [backup]" : "[backup]") : "");
            }
            (void)t.finish(false);
            continue;
        }

        for (size_t i = 0; i < sigs.size(); ++i) {
            const blkid::Signature& s = sigs[i];
            if (!type_matches_filter(s.type, type_filter)) continue;
            if (!wipe_all) {
                bool want = false;
                for (size_t k = 0; k < offsets.size(); ++k) {
                    if (offsets[k] == s.magic_off) { want = true; break; }
                }
                if (!want) continue;
            }
            if (interactive) {
                printf("wipefs: %s: erase %u bytes of %s signature at 0x%llx? [y/N] ",
                       path, s.magic_len, s.type, static_cast<unsigned long long>(s.magic_off));
                fflush(stdout);
                char ans[16]{};
                if (!fgets(ans, sizeof(ans), stdin) || (ans[0] != 'y' && ans[0] != 'Y')) continue;
            }
            uint8_t old[32]{};
            const uint32_t mlen = s.magic_len <= sizeof(old) ? s.magic_len : static_cast<uint32_t>(sizeof(old));
            if (dry_run) {
                if (!t.read_at(s.magic_off, old, mlen)) {
                    fprintf(stderr, "wipefs: %s: read error at 0x%llx\n", path, static_cast<unsigned long long>(s.magic_off));
                    exit_code = 1;
                    continue;
                }
            } else if (!t.wipe_bytes(s.magic_off, mlen, old)) {
                fprintf(stderr, "wipefs: %s: failed to erase %s signature at 0x%llx\n",
                        path, s.type, static_cast<unsigned long long>(s.magic_off));
                exit_code = 1;
                continue;
            }
            if (!quiet) {
                printf("%s: %u bytes %s at offset 0x%08llx (%s):",
                       path, mlen, dry_run ? "would be erased" : "were erased",
                       static_cast<unsigned long long>(s.magic_off), s.type);
                for (uint32_t b = 0; b < mlen; ++b) printf(" %02x", old[b]);
                printf("\n");
            }
        }
        if (!t.finish(open_rw)) {
            fprintf(stderr, "wipefs: %s: sync failed\n", path);
            exit_code = 1;
        }
    }
    return exit_code;
}
