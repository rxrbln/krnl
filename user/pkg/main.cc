// kpkg — Native Package & Atomic Btrfs Snapshot Rollback Manager for krnl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "kpkg_core.h"

#ifndef KPKG_HOST_TEST
#include "common/ring_client.h"

namespace {

int open_btrfs_ctl(const char* mount, int flags) {
    char path[abi::kPathMax];
    const int n = snprintf(path, sizeof(path), "%s/.ctl", strcmp(mount, "/") == 0 ? "" : mount);
    if (n <= 0 || static_cast<size_t>(n) >= sizeof(path)) return -1;
    return open(path, flags);
}

bool krnl_btrfs_detect(const char* root_dir, char* mount_out, size_t mount_cap, void*) {
    if (!root_dir || !mount_out || mount_cap == 0) return false;
    char canon[abi::kPathMax];
    char back[abi::kPathMax];
    if (!getcwd(back, sizeof(back))) return false;
    if (chdir(root_dir) != 0) return false;
    const bool got = getcwd(canon, sizeof(canon)) != nullptr;
    (void)chdir(back);
    if (!got) return false;

    char mount[abi::kPathMax];
    mount[0] = '\0';
    abi::IoRing ring;
    usr::ring_init(ring);
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(canon),
                                static_cast<uint32_t>(strlen(canon)), abi::kStatMount, 1);
    sq.aux[0] = reinterpret_cast<uintptr_t>(mount);
    sq.aux[1] = sizeof(mount);
    if (usr::ring_call(ring, sq) < 0 || !mount[0]) return false;

    const int fd = open_btrfs_ctl(mount, O_RDONLY);
    if (fd < 0) return false;
    char hdr[32];
    const ssize_t n = pread(fd, hdr, sizeof(hdr) - 1, 0);
    close(fd);
    if (n <= 6 || strncmp(hdr, "btrfs ", 6) != 0) return false;

    kpkg::copy_str(mount_out, mount_cap, mount);
    return true;
}

bool krnl_btrfs_ctl_cmd(const char* mount, const char* verb, const char* arg1, const char* arg2) {
    char line[2 * abi::kPathMax + 32];
    size_t len = 0;
    const char* words[] = { verb, arg1, arg2 };
    for (const char* w : words) {
        if (!w || !w[0]) continue;
        const size_t wl = strlen(w);
        if (len + (len ? 1u : 0u) + wl >= sizeof(line)) return false;
        if (len) line[len++] = '\0';
        memcpy(line + len, w, wl);
        len += wl;
    }
    const int fd = open_btrfs_ctl(mount, O_WRONLY);
    if (fd < 0) return false;
    const bool ok = write(fd, line, len) == static_cast<ssize_t>(len);
    close(fd);
    return ok;
}

bool krnl_btrfs_snapshot(const char* mount, const char* src_path, const char* dst_path, bool read_only, void*) {
    return krnl_btrfs_ctl_cmd(mount, read_only ? "snapshot-ro" : "snapshot", src_path, dst_path);
}

bool krnl_btrfs_delete(const char* mount, const char* snap_path, void*) {
    return krnl_btrfs_ctl_cmd(mount, "delete", snap_path, nullptr);
}

bool krnl_btrfs_list(const char* mount, void (*cb)(const char* line, void* cb_ctx), void* cb_ctx, void*) {
    if (!cb) return false;
    const int fd = open_btrfs_ctl(mount, O_RDONLY);
    if (fd < 0) return false;
    kpkg::ByteBuf buf;
    char part[2048];
    for (;;) {
        const ssize_t n = read(fd, part, sizeof(part));
        if (n <= 0) break;
        if (!buf.append(part, static_cast<size_t>(n))) { close(fd); return false; }
    }
    close(fd);
    if (buf.len <= 6 || strncmp(buf.c_str(), "btrfs ", 6) != 0) return false;

    unsigned lines = 0;
    size_t pos = 0;
    const char* text = buf.c_str();
    while (pos < buf.len) {
        size_t eol = pos;
        while (eol < buf.len && text[eol] != '\n') ++eol;
        if (lines >= 2 && eol > pos) {
            char line[512];
            const size_t cpy = (eol - pos) < sizeof(line) - 1 ? (eol - pos) : sizeof(line) - 1;
            memcpy(line, text + pos, cpy);
            line[cpy] = '\0';
            cb(line, cb_ctx);
        }
        ++lines;
        pos = (eol < buf.len) ? (eol + 1) : buf.len;
    }
    return true;
}

const kpkg::BtrfsOps g_krnl_btrfs_ops = {
    &krnl_btrfs_detect,
    &krnl_btrfs_snapshot,
    &krnl_btrfs_delete,
    &krnl_btrfs_list,
    nullptr,
};

} // namespace

extern "C" int main(int argc, char** argv) {
    return kpkg::run_cli(argc, argv, &g_krnl_btrfs_ops);
}
#else
int main(int argc, char** argv) {
    return kpkg::run_cli(argc, argv, nullptr);
}
#endif
