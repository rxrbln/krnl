// Native Package & Atomic Rollback Manager (kpkg) core implementation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef KPKG_HOST_TEST
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#else
#include "libc/dirent.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/time.h"
#include "libc/unistd.h"
#endif

#include "abi/endian.h"
#include "crypto/sha256.h"

namespace kpkg {

constexpr size_t kPathMax = 512;
constexpr size_t kNameMax = 128;
constexpr size_t kShaHexLen = 64;
constexpr size_t kHeaderSize = 64;
constexpr uint16_t kFormatVersion = 1;

// ---- Minimal freestanding dynamic containers (no libstdc++ / exceptions / RTTI) ----

struct ByteBuf {
    uint8_t* data = nullptr;
    size_t   len  = 0;
    size_t   cap  = 0;

    ByteBuf() = default;
    ByteBuf(const ByteBuf&) = delete;
    ByteBuf& operator=(const ByteBuf&) = delete;
    ByteBuf(ByteBuf&& o) noexcept : data(o.data), len(o.len), cap(o.cap) { o.data = nullptr; o.len = o.cap = 0; }
    ByteBuf& operator=(ByteBuf&& o) noexcept {
        if (this != &o) {
            free(data);
            data = o.data; len = o.len; cap = o.cap;
            o.data = nullptr; o.len = o.cap = 0;
        }
        return *this;
    }
    ~ByteBuf() { free(data); }

    bool reserve(size_t n) {
        if (n <= cap) return true;
        if (n > (SIZE_MAX / 2u)) return false;
        size_t nc = cap ? cap : 256;
        while (nc < n) nc *= 2;
        auto* p = static_cast<uint8_t*>(realloc(data, nc));
        if (!p) return false;
        data = p;
        cap = nc;
        return true;
    }
    bool append(const void* src, size_t n) {
        if (n > SIZE_MAX - len - 1u) return false;
        if (!reserve(len + n + 1)) return false;
        if (n > 0) memcpy(data + len, src, n);
        len += n;
        data[len] = 0;
        return true;
    }
    bool append_str(const char* s) { return append(s, strlen(s)); }
    bool append_u8(uint8_t b) { return append(&b, 1); }
    void clear() { len = 0; if (data) data[0] = 0; }
    const char* c_str() const { return data ? reinterpret_cast<const char*>(data) : ""; }
};

template <typename T>
struct List {
    T*     items = nullptr;
    size_t count = 0;
    size_t cap   = 0;

    List() = default;
    List(const List&) = delete;
    List& operator=(const List&) = delete;
    ~List() { free(items); }

    bool reserve(size_t n) {
        if (n <= cap) return true;
        if (n > (SIZE_MAX / sizeof(T)) / 2u) return false;
        size_t nc = cap ? cap : 8;
        while (nc < n) nc *= 2;
        auto* p = static_cast<T*>(realloc(items, nc * sizeof(T)));
        if (!p) return false;
        items = p;
        cap = nc;
        return true;
    }
    bool push(const T& v) {
        if (!reserve(count + 1)) return false;
        items[count++] = v;
        return true;
    }
    void clear() { count = 0; }
    T& operator[](size_t i) { return items[i]; }
    const T& operator[](size_t i) const { return items[i]; }
};

// ---- Btrfs snapshot abstraction (real krnl /.ctl or mock in host tests) ----

struct BtrfsOps {
    bool (*detect)(const char* root_dir, char* mount_out, size_t mount_cap, void* ctx) = nullptr;
    bool (*snapshot)(const char* mount, const char* src_path, const char* dst_path, bool read_only, void* ctx) = nullptr;
    bool (*del_snapshot)(const char* mount, const char* snap_path, void* ctx) = nullptr;
    bool (*list)(const char* mount, void (*cb)(const char* line, void* cb_ctx), void* cb_ctx, void* ctx) = nullptr;
    void* ctx = nullptr;
};

// ---- Package data structures ----

struct FileEntry {
    char     relpath[kPathMax];
    uint32_t mode;
    uint64_t size;
    uint8_t  sha256[32];
    char     sha256_hex[kShaHexLen + 1];
    size_t   payload_off; // offset of file bytes in loaded archive buffer
};

struct PkgMeta {
    char     name[kNameMax];
    char     version[64];
    char     arch[32];
    char     description[256];
    char     depends[512];
    char     conflicts[512];
    uint64_t install_time;
    uint32_t file_count;
};

struct SnapRecord {
    char     name[128];
    uint64_t timestamp;
    char     backend[16]; // "btrfs" or "backup"
    char     action[32];
    char     pkg_name[kNameMax];
    char     path[kPathMax];
};

// ---- String, hex, SHA-256, and filesystem helpers ----

inline void sha256_to_hex(const uint8_t hash[32], char out[kShaHexLen + 1]) {
    static constexpr char kHex[] = "0123456789abcdef";
    for (size_t i = 0; i < 32; ++i) {
        out[i * 2]     = kHex[(hash[i] >> 4) & 0xFu];
        out[i * 2 + 1] = kHex[hash[i] & 0xFu];
    }
    out[64] = '\0';
}

inline bool hex_to_sha256(const char* hex, uint8_t out[32]) {
    if (!hex || strlen(hex) != 64) return false;
    auto nib = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    for (size_t i = 0; i < 32; ++i) {
        const int hi = nib(hex[i * 2]);
        const int lo = nib(hex[i * 2 + 1]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

inline void copy_str(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t i = 0;
    while (src[i] && i + 1 < cap) { dst[i] = src[i]; ++i; }
    dst[i] = '\0';
}

inline bool is_safe_relpath(const char* p) {
    if (!p || !p[0] || p[0] == '/') return false;
    const char* cur = p;
    while (*cur) {
        const char* slash = strchr(cur, '/');
        const size_t seg_len = slash ? static_cast<size_t>(slash - cur) : strlen(cur);
        if (seg_len == 0) return false; // empty segment or trailing slash
        if (seg_len == 1 && cur[0] == '.') return false;
        if (seg_len == 2 && cur[0] == '.' && cur[1] == '.') return false;
        if (!slash) break;
        cur = slash + 1;
    }
    return true;
}

inline bool is_valid_pkg_name(const char* s) {
    if (!s || !s[0] || strlen(s) >= kNameMax) return false;
    for (const char* p = s; *p; ++p) {
        const bool ok = (*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z') ||
                        (*p >= '0' && *p <= '9') || *p == '-' || *p == '_' || *p == '.' || *p == '+';
        if (!ok) return false;
    }
    if (strcmp(s, ".") == 0 || strcmp(s, "..") == 0) return false;
    return true;
}

inline bool join_path(char* out, size_t cap, const char* root, const char* rel) {
    if (!out || cap == 0) return false;
    if (!root || !root[0] || strcmp(root, "/") == 0) {
        if (!rel || !rel[0]) { copy_str(out, cap, "/"); return true; }
        const char* r = (rel[0] == '/') ? (rel + 1) : rel;
        const int n = snprintf(out, cap, "/%s", r);
        return n > 0 && static_cast<size_t>(n) < cap;
    }
    size_t rlen = strlen(root);
    while (rlen > 1 && root[rlen - 1] == '/') --rlen;
    if (!rel || !rel[0]) {
        if (rlen + 1 > cap) return false;
        memcpy(out, root, rlen);
        out[rlen] = '\0';
        return true;
    }
    const char* r = (rel[0] == '/') ? (rel + 1) : rel;
    const int n = snprintf(out, cap, "%.*s/%s", static_cast<int>(rlen), root, r);
    return n > 0 && static_cast<size_t>(n) < cap;
}

inline bool mkdir_p(const char* path, uint32_t mode = 0755u) {
    if (!path || !path[0]) return false;
    char tmp[kPathMax];
    copy_str(tmp, sizeof(tmp), path);
    size_t len = strlen(tmp);
    while (len > 1 && tmp[len - 1] == '/') tmp[--len] = '\0';
    for (size_t i = 1; i < len; ++i) {
        if (tmp[i] == '/') {
            tmp[i] = '\0';
            struct stat st{};
            if (lstat(tmp, &st) != 0) {
                if (mkdir(tmp, mode) != 0 && errno != EEXIST) return false;
                if (lstat(tmp, &st) != 0 || !S_ISDIR(st.st_mode)) return false;
            } else if (!S_ISDIR(st.st_mode)) {
                return false;
            }
            tmp[i] = '/';
        }
    }
    struct stat st{};
    if (lstat(tmp, &st) == 0) return S_ISDIR(st.st_mode);
    if (mkdir(tmp, mode) != 0 && errno != EEXIST) return false;
    return lstat(tmp, &st) == 0 && S_ISDIR(st.st_mode);
}

inline bool ensure_parent_dir(const char* path, uint32_t mode = 0755u) {
    const char* slash = strrchr(path, '/');
    if (!slash || slash == path) return true;
    char dir[kPathMax];
    const size_t n = static_cast<size_t>(slash - path);
    if (n >= sizeof(dir)) return false;
    memcpy(dir, path, n);
    dir[n] = '\0';
    return mkdir_p(dir, mode);
}

inline bool read_entire_file(const char* path, ByteBuf& out) {
    out.clear();
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return false;
    uint8_t chunk[8192];
    for (;;) {
        const ssize_t n = read(fd, chunk, sizeof(chunk));
        if (n < 0) { close(fd); return false; }
        if (n == 0) break;
        if (!out.append(chunk, static_cast<size_t>(n))) { close(fd); return false; }
    }
    close(fd);
    return true;
}

inline bool write_all_fd(int fd, const void* data, size_t len) {
    const auto* p = static_cast<const uint8_t*>(data);
    size_t done = 0;
    while (done < len) {
        const ssize_t n = write(fd, p + done, len - done);
        if (n <= 0) return false;
        done += static_cast<size_t>(n);
    }
    return true;
}

inline bool write_file_atomic(const char* path, const void* data, size_t len, uint32_t mode) {
    if (!ensure_parent_dir(path)) return false;
    struct stat dst_st{};
    if (lstat(path, &dst_st) == 0 && (S_ISLNK(dst_st.st_mode) || S_ISDIR(dst_st.st_mode))) {
        return false;
    }
    char tmp[kPathMax];
    const int tn = snprintf(tmp, sizeof(tmp), "%s.kpkg.%ld.tmp", path, static_cast<long>(getpid()));
    if (tn <= 0 || static_cast<size_t>(tn) >= sizeof(tmp)) return false;
    (void)unlink(tmp);
    const uint32_t safe_mode = mode & 0777u;
    int flags = O_WRONLY | O_CREAT | O_EXCL;
#ifdef O_NOFOLLOW
    flags |= O_NOFOLLOW;
#endif
    const int fd = open(tmp, flags, safe_mode);
    if (fd < 0) return false;
    const bool ok = write_all_fd(fd, data, len);
    close(fd);
    if (!ok) {
        unlink(tmp);
        return false;
    }
    (void)chmod(tmp, safe_mode);
    if (rename(tmp, path) != 0) {
        unlink(tmp);
        return false;
    }
    return true;
}

inline bool copy_file_atomic(const char* src, const char* dst, uint32_t mode_override = 0) {
    struct stat st{};
    if (stat(src, &st) != 0 || !S_ISREG(st.st_mode)) return false;
    ByteBuf data;
    if (!read_entire_file(src, data)) return false;
    const uint32_t mode = mode_override ? (mode_override & 0777u) : (st.st_mode & 0777u);
    return write_file_atomic(dst, data.data, data.len, mode ? mode : 0644u);
}

inline bool hash_file_sha256(const char* path, uint8_t out[32], uint64_t* out_size = nullptr) {
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return false;
    crypto::Sha256 h;
    uint8_t chunk[8192];
    uint64_t total = 0;
    for (;;) {
        const ssize_t n = read(fd, chunk, sizeof(chunk));
        if (n < 0) { close(fd); return false; }
        if (n == 0) break;
        h.update(chunk, static_cast<size_t>(n));
        total += static_cast<uint64_t>(n);
    }
    close(fd);
    h.final(out);
    if (out_size) *out_size = total;
    return true;
}

// Comma-separated token membership check (e.g., "libc,zlib" contains "zlib").
inline bool csv_contains(const char* csv, const char* target) {
    if (!csv || !csv[0] || !target || !target[0]) return false;
    const size_t tlen = strlen(target);
    const char* p = csv;
    while (*p) {
        while (*p == ' ' || *p == '\t' || *p == ',') ++p;
        if (!*p) break;
        const char* end = p;
        while (*end && *end != ',') ++end;
        const char* trim = end;
        while (trim > p && (trim[-1] == ' ' || trim[-1] == '\t')) --trim;
        if (static_cast<size_t>(trim - p) == tlen && memcmp(p, target, tlen) == 0) return true;
        p = (*end == ',') ? (end + 1) : end;
    }
    return false;
}

// ---- Manifest parsing & serialization ----

inline bool is_clean_meta_value(const char* s) {
    if (!s) return false;
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(s); *p; ++p) {
        if (*p < 0x20u || *p == 0x7Fu) return false; // rejects '\t', '\r', '\n', and control chars
    }
    return true;
}

inline bool parse_manifest(const char* text, size_t len, PkgMeta& meta, List<FileEntry>& files) {
    memset(&meta, 0, sizeof(meta));
    files.clear();
    if (!text) return false;

    size_t pos = 0;
    while (pos < len) {
        size_t eol = pos;
        while (eol < len && text[eol] != '\n' && text[eol] != '\r') ++eol;
        const size_t llen = eol - pos;
        if (llen > 0 && text[pos] != '#') {
            char line[1024];
            const size_t cpy = llen < sizeof(line) - 1 ? llen : sizeof(line) - 1;
            memcpy(line, text + pos, cpy);
            line[cpy] = '\0';

            char* eq = strchr(line, '=');
            if (eq) {
                *eq = '\0';
                const char* key = line;
                const char* val = eq + 1;
                if (strcmp(key, "name") == 0) {
                    if (!is_clean_meta_value(val)) return false;
                    copy_str(meta.name, sizeof(meta.name), val);
                } else if (strcmp(key, "version") == 0) {
                    if (!is_clean_meta_value(val)) return false;
                    copy_str(meta.version, sizeof(meta.version), val);
                } else if (strcmp(key, "arch") == 0) {
                    if (!is_clean_meta_value(val)) return false;
                    copy_str(meta.arch, sizeof(meta.arch), val);
                } else if (strcmp(key, "description") == 0) {
                    if (!is_clean_meta_value(val)) return false;
                    copy_str(meta.description, sizeof(meta.description), val);
                } else if (strcmp(key, "depends") == 0) {
                    if (!is_clean_meta_value(val)) return false;
                    copy_str(meta.depends, sizeof(meta.depends), val);
                } else if (strcmp(key, "conflicts") == 0) {
                    if (!is_clean_meta_value(val)) return false;
                    copy_str(meta.conflicts, sizeof(meta.conflicts), val);
                } else if (strcmp(key, "file") == 0) {
                    // Format: <octal_mode> <size> <64-hex-sha256> <relpath>
                    char* s1 = const_cast<char*>(strchr(val, ' '));
                    if (!s1) return false;
                    char* s2 = strchr(s1 + 1, ' ');
                    if (!s2) return false;
                    char* s3 = strchr(s2 + 1, ' ');
                    if (!s3) return false;

                    FileEntry fe{};
                    fe.mode = static_cast<uint32_t>(strtoul(val, nullptr, 8)) & 0777u;
                    fe.size = static_cast<uint64_t>(strtoull(s1 + 1, nullptr, 10));
                    if (static_cast<size_t>(s3 - (s2 + 1)) != kShaHexLen) return false;
                    memcpy(fe.sha256_hex, s2 + 1, kShaHexLen);
                    fe.sha256_hex[kShaHexLen] = '\0';
                    if (!hex_to_sha256(fe.sha256_hex, fe.sha256)) return false;
                    copy_str(fe.relpath, sizeof(fe.relpath), s3 + 1);
                    if (!is_safe_relpath(fe.relpath)) return false;
                    if (!files.push(fe)) return false;
                }
            }
        }
        pos = eol;
        while (pos < len && (text[pos] == '\n' || text[pos] == '\r')) ++pos;
    }
    meta.file_count = static_cast<uint32_t>(files.count);
    return is_valid_pkg_name(meta.name) && meta.version[0] != '\0' && meta.arch[0] != '\0';
}

inline bool format_manifest(const PkgMeta& meta, const List<FileEntry>& files, ByteBuf& out) {
    out.clear();
    char line[1024];
    auto add_kv = [&](const char* k, const char* v) -> bool {
        if (!v || !v[0]) return true;
        const int n = snprintf(line, sizeof(line), "%s=%s\n", k, v);
        return n > 0 && static_cast<size_t>(n) < sizeof(line) && out.append(line, static_cast<size_t>(n));
    };
    if (!add_kv("name", meta.name)) return false;
    if (!add_kv("version", meta.version)) return false;
    if (!add_kv("arch", meta.arch)) return false;
    if (!add_kv("description", meta.description)) return false;
    if (!add_kv("depends", meta.depends)) return false;
    if (!add_kv("conflicts", meta.conflicts)) return false;

    for (size_t i = 0; i < files.count; ++i) {
        const FileEntry& f = files[i];
        const int n = snprintf(line, sizeof(line), "file=%04o %llu %s %s\n",
                               static_cast<unsigned>(f.mode & 07777u),
                               static_cast<unsigned long long>(f.size),
                               f.sha256_hex, f.relpath);
        if (n <= 0 || static_cast<size_t>(n) >= sizeof(line)) return false;
        if (!out.append(line, static_cast<size_t>(n))) return false;
    }
    return true;
}

// ---- Recursive directory walk for `kpkg create` ----

inline bool walk_dir_collect(const char* base_dir, const char* rel_prefix, List<FileEntry>& out) {
    char dir_path[kPathMax];
    if (rel_prefix && rel_prefix[0]) {
        if (!join_path(dir_path, sizeof(dir_path), base_dir, rel_prefix)) return false;
    } else {
        copy_str(dir_path, sizeof(dir_path), base_dir);
    }

    DIR* d = opendir(dir_path);
    if (!d) return false;
    while (struct dirent* ent = readdir(d)) {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) continue;
        // Skip metadata control files at package root.
        if ((!rel_prefix || !rel_prefix[0]) &&
            (strcmp(ent->d_name, "PKGINFO") == 0 || strcmp(ent->d_name, ".kpkginfo") == 0)) {
            continue;
        }
        char rel[kPathMax];
        if (rel_prefix && rel_prefix[0]) {
            const int n = snprintf(rel, sizeof(rel), "%s/%s", rel_prefix, ent->d_name);
            if (n <= 0 || static_cast<size_t>(n) >= sizeof(rel)) { closedir(d); return false; }
        } else {
            copy_str(rel, sizeof(rel), ent->d_name);
        }
        char full[kPathMax];
        if (!join_path(full, sizeof(full), base_dir, rel)) { closedir(d); return false; }

        struct stat st{};
        if (lstat(full, &st) != 0) { closedir(d); return false; }
        if (S_ISDIR(st.st_mode)) {
            if (!walk_dir_collect(base_dir, rel, out)) { closedir(d); return false; }
        } else if (S_ISREG(st.st_mode)) {
            if (!is_safe_relpath(rel)) { closedir(d); return false; }
            FileEntry fe{};
            copy_str(fe.relpath, sizeof(fe.relpath), rel);
            fe.mode = st.st_mode & 0777u;
            if (!hash_file_sha256(full, fe.sha256, &fe.size)) { closedir(d); return false; }
            sha256_to_hex(fe.sha256, fe.sha256_hex);
            if (!out.push(fe)) { closedir(d); return false; }
        }
    }
    closedir(d);
    return true;
}

inline void sort_file_entries(List<FileEntry>& files) {
    // Simple insertion sort (deterministic order, zero stack/recursion overhead).
    for (size_t i = 1; i < files.count; ++i) {
        FileEntry key = files[i];
        size_t j = i;
        while (j > 0 && strcmp(files[j - 1].relpath, key.relpath) > 0) {
            files[j] = files[j - 1];
            --j;
        }
        files[j] = key;
    }
}

// ---- .kpkg archive parsing & integrity verification ----

struct LoadedArchive {
    ByteBuf         raw;
    PkgMeta         meta;
    ByteBuf         manifest_text;
    List<FileEntry> files;
};

inline bool load_and_verify_archive(const char* pkg_path, LoadedArchive& arch, FILE* err_out = stderr) {
    if (!read_entire_file(pkg_path, arch.raw)) {
        fprintf(err_out, "kpkg: cannot read '%s': %s\n", pkg_path, strerror(errno));
        return false;
    }
    if (arch.raw.len < kHeaderSize) {
        fprintf(err_out, "kpkg: '%s': archive truncated (too small)\n", pkg_path);
        return false;
    }
    const uint8_t* h = arch.raw.data;
    if (h[0] != 'K' || h[1] != 'P' || h[2] != 'K' || h[3] != 'G') {
        fprintf(err_out, "kpkg: '%s': invalid magic (not a .kpkg archive)\n", pkg_path);
        return false;
    }
    const uint16_t ver = abi::rd_le16(h + 4);
    if (ver != kFormatVersion) {
        fprintf(err_out, "kpkg: '%s': unsupported format version %u\n", pkg_path, static_cast<unsigned>(ver));
        return false;
    }
    const uint32_t manifest_sz = abi::rd_le32(h + 8);
    const uint32_t file_count  = abi::rd_le32(h + 12);
    const uint64_t payload_sz  = abi::rd_le64(h + 16);
    const uint8_t* expected_sha = h + 24;

    if (manifest_sz > arch.raw.len - kHeaderSize ||
        payload_sz != static_cast<uint64_t>(arch.raw.len - kHeaderSize - manifest_sz)) {
        fprintf(err_out, "kpkg: '%s': archive size mismatch\n", pkg_path);
        return false;
    }

    // Verify full-archive SHA-256 over manifest + payload.
    uint8_t actual_sha[32];
    crypto::Sha256 sha;
    sha.update(arch.raw.data + kHeaderSize, arch.raw.len - kHeaderSize);
    sha.final(actual_sha);
    if (!crypto::equal(actual_sha, expected_sha, 32)) {
        fprintf(err_out, "kpkg: '%s': archive SHA-256 integrity check FAILED\n", pkg_path);
        return false;
    }

    arch.manifest_text.clear();
    if (!arch.manifest_text.append(arch.raw.data + kHeaderSize, manifest_sz)) return false;
    if (!parse_manifest(arch.manifest_text.c_str(), manifest_sz, arch.meta, arch.files)) {
        fprintf(err_out, "kpkg: '%s': invalid manifest metadata\n", pkg_path);
        return false;
    }
    if (arch.files.count != file_count) {
        fprintf(err_out, "kpkg: '%s': manifest file count (%zu) != header (%u)\n",
                pkg_path, arch.files.count, static_cast<unsigned>(file_count));
        return false;
    }

    // Parse & verify every payload entry against manifest.
    size_t off = kHeaderSize + manifest_sz;
    const size_t end = arch.raw.len;
    for (uint32_t i = 0; i < file_count; ++i) {
        if (end - off < 46u) {
            fprintf(err_out, "kpkg: '%s': truncated payload entry header\n", pkg_path);
            return false;
        }
        const uint16_t plen = abi::rd_le16(arch.raw.data + off);
        const uint32_t mode = abi::rd_le32(arch.raw.data + off + 2) & 0777u;
        const uint64_t fsz  = abi::rd_le64(arch.raw.data + off + 6);
        const uint8_t* fsha = arch.raw.data + off + 14;
        off += 46;
        if (plen == 0 || plen >= kPathMax || plen > end - off || fsz > end - off - plen) {
            fprintf(err_out, "kpkg: '%s': corrupt payload entry bounds\n", pkg_path);
            return false;
        }
        char pbuf[kPathMax];
        memcpy(pbuf, arch.raw.data + off, plen);
        pbuf[plen] = '\0';
        off += plen;

        FileEntry& mf = arch.files[i];
        if (!is_safe_relpath(pbuf) || strcmp(pbuf, mf.relpath) != 0 ||
            mode != mf.mode || fsz != mf.size || !crypto::equal(fsha, mf.sha256, 32)) {
            fprintf(err_out, "kpkg: '%s': payload metadata mismatch for '%s'\n", pkg_path, pbuf);
            return false;
        }

        // Re-hash payload bytes and verify against manifest SHA-256.
        uint8_t calc[32];
        crypto::Sha256 fh;
        fh.update(arch.raw.data + off, static_cast<size_t>(fsz));
        fh.final(calc);
        if (!crypto::equal(calc, mf.sha256, 32)) {
            fprintf(err_out, "kpkg: '%s': payload SHA-256 mismatch for '%s'\n", pkg_path, pbuf);
            return false;
        }
        mf.payload_off = off;
        off += static_cast<size_t>(fsz);
    }
    if (off != end) {
        fprintf(err_out, "kpkg: '%s': trailing garbage in payload\n", pkg_path);
        return false;
    }
    return true;
}

// ---- Local Package Database (/var/lib/kpkg/) ----

struct Context {
    char            root[kPathMax];
    const BtrfsOps* btrfs = nullptr;
    // Optional failure-injection hook for automated rollback testing (0 = disabled).
    size_t          fail_after_n_files = 0;

    explicit Context(const char* root_dir = "/", const BtrfsOps* b = nullptr) : btrfs(b) {
        copy_str(root, sizeof(root), (root_dir && root_dir[0]) ? root_dir : "/");
    }

    bool db_dir(char* out, size_t cap) const { return join_path(out, cap, root, "var/lib/kpkg"); }
    bool db_file(char* out, size_t cap) const { return join_path(out, cap, root, "var/lib/kpkg/db.txt"); }
    bool manifests_dir(char* out, size_t cap) const { return join_path(out, cap, root, "var/lib/kpkg/manifests"); }
    bool snapshots_file(char* out, size_t cap) const { return join_path(out, cap, root, "var/lib/kpkg/snapshots.txt"); }
    bool backups_dir(char* out, size_t cap) const { return join_path(out, cap, root, "var/lib/kpkg/backups"); }

    static bool manifest_file(const char* name, char* rel, size_t cap) { // below the root
        const int n = snprintf(rel, cap, "var/lib/kpkg/manifests/%s.manifest", name);
        return n > 0 && static_cast<size_t>(n) < cap;
    }
    bool manifest_path(const char* name, char* out, size_t cap) const {
        char rel[kPathMax];
        return manifest_file(name, rel, sizeof(rel)) && join_path(out, cap, root, rel);
    }

    bool ensure_db_dirs() const {
        char p[kPathMax];
        return db_dir(p, sizeof(p)) && mkdir_p(p) &&
               manifests_dir(p, sizeof(p)) && mkdir_p(p) &&
               backups_dir(p, sizeof(p)) && mkdir_p(p);
    }

    // A list that does not exist yet is empty, any other that cannot be read is an error.
    static bool missing(const char* path) {
        if (errno == ENOENT) return true;
        fprintf(stderr, "kpkg: cannot read %s: %s\n", path, strerror(errno));
        return false;
    }

    bool load_db(List<PkgMeta>& pkgs) const {
        pkgs.clear();
        char p[kPathMax];
        if (!db_file(p, sizeof(p))) return false;
        ByteBuf raw;
        if (!read_entire_file(p, raw)) return missing(p);

        const char* text = raw.c_str();
        size_t pos = 0;
        while (pos < raw.len) {
            size_t eol = pos;
            while (eol < raw.len && text[eol] != '\n' && text[eol] != '\r') ++eol;
            if (eol > pos) {
                char line[1024];
                const size_t cpy = (eol - pos) < sizeof(line) - 1 ? (eol - pos) : sizeof(line) - 1;
                memcpy(line, text + pos, cpy);
                line[cpy] = '\0';

                // Tab-separated: name\tversion\tarch\tdepends\tconflicts\tinstall_time\tfile_count
                char* fields[7]{};
                size_t nf = 0;
                char* cur = line;
                while (nf < 7) {
                    fields[nf++] = cur;
                    char* tab = strchr(cur, '\t');
                    if (!tab) break;
                    *tab = '\0';
                    cur = tab + 1;
                }
                PkgMeta m{};
                copy_str(m.name, sizeof(m.name), fields[0]);
                if (nf >= 7 && is_valid_pkg_name(m.name)) {
                    copy_str(m.version, sizeof(m.version), fields[1]);
                    copy_str(m.arch, sizeof(m.arch), fields[2]);
                    copy_str(m.depends, sizeof(m.depends), fields[3]);
                    copy_str(m.conflicts, sizeof(m.conflicts), fields[4]);
                    m.install_time = static_cast<uint64_t>(strtoull(fields[5], nullptr, 10));
                    m.file_count = static_cast<uint32_t>(strtoul(fields[6], nullptr, 10));
                    if (!pkgs.push(m)) return false;
                }
            }
            pos = eol;
            while (pos < raw.len && (text[pos] == '\n' || text[pos] == '\r')) ++pos;
        }
        return true;
    }

    bool save_db(const List<PkgMeta>& pkgs) const {
        if (!ensure_db_dirs()) return false;
        ByteBuf buf;
        char line[1024];
        for (size_t i = 0; i < pkgs.count; ++i) {
            const PkgMeta& m = pkgs[i];
            const int n = snprintf(line, sizeof(line), "%s\t%s\t%s\t%s\t%s\t%llu\t%u\n",
                                   m.name, m.version, m.arch, m.depends, m.conflicts,
                                   static_cast<unsigned long long>(m.install_time),
                                   static_cast<unsigned>(m.file_count));
            if (n <= 0 || static_cast<size_t>(n) >= sizeof(line)) return false;
            if (!buf.append(line, static_cast<size_t>(n))) return false;
        }
        char p[kPathMax];
        return db_file(p, sizeof(p)) && write_file_atomic(p, buf.data, buf.len, 0644u);
    }

    bool load_pkg_manifest(const char* name, PkgMeta& meta, List<FileEntry>& files) const {
        char mp[kPathMax];
        if (!manifest_path(name, mp, sizeof(mp))) return false;
        ByteBuf raw;
        if (!read_entire_file(mp, raw)) return false;
        return parse_manifest(raw.c_str(), raw.len, meta, files);
    }

    bool load_snapshots(List<SnapRecord>& snaps) const {
        snaps.clear();
        char p[kPathMax];
        if (!snapshots_file(p, sizeof(p))) return false;
        ByteBuf raw;
        if (!read_entire_file(p, raw)) return missing(p);

        const char* text = raw.c_str();
        size_t pos = 0;
        while (pos < raw.len) {
            size_t eol = pos;
            while (eol < raw.len && text[eol] != '\n' && text[eol] != '\r') ++eol;
            if (eol > pos) {
                char line[1024];
                const size_t cpy = (eol - pos) < sizeof(line) - 1 ? (eol - pos) : sizeof(line) - 1;
                memcpy(line, text + pos, cpy);
                line[cpy] = '\0';
                char* f[6]{};
                size_t nf = 0;
                char* cur = line;
                while (nf < 6) {
                    f[nf++] = cur;
                    char* tab = strchr(cur, '\t');
                    if (!tab) break;
                    *tab = '\0';
                    cur = tab + 1;
                }
                if (nf >= 6) {
                    SnapRecord sr{};
                    copy_str(sr.name, sizeof(sr.name), f[0]);
                    sr.timestamp = static_cast<uint64_t>(strtoull(f[1], nullptr, 10));
                    copy_str(sr.backend, sizeof(sr.backend), f[2]);
                    copy_str(sr.action, sizeof(sr.action), f[3]);
                    copy_str(sr.pkg_name, sizeof(sr.pkg_name), f[4]);
                    copy_str(sr.path, sizeof(sr.path), f[5]);
                    if (!snaps.push(sr)) return false;
                }
            }
            pos = eol;
            while (pos < raw.len && (text[pos] == '\n' || text[pos] == '\r')) ++pos;
        }
        return true;
    }

    bool append_snapshot_record(const SnapRecord& sr) const {
        List<SnapRecord> snaps;
        if (!load_snapshots(snaps)) return false;
        if (!snaps.push(sr)) return false;
        ByteBuf buf;
        char line[1024];
        for (size_t i = 0; i < snaps.count; ++i) {
            const SnapRecord& s = snaps[i];
            const int n = snprintf(line, sizeof(line), "%s\t%llu\t%s\t%s\t%s\t%s\n",
                                   s.name, static_cast<unsigned long long>(s.timestamp),
                                   s.backend, s.action, s.pkg_name, s.path);
            if (n <= 0 || static_cast<size_t>(n) >= sizeof(line)) return false;
            if (!buf.append(line, static_cast<size_t>(n))) return false;
        }
        char p[kPathMax];
        return ensure_db_dirs() && snapshots_file(p, sizeof(p)) &&
               write_file_atomic(p, buf.data, buf.len, 0644u);
    }
};

inline const PkgMeta* find_pkg(const List<PkgMeta>& pkgs, const char* name, size_t* out_idx = nullptr) {
    for (size_t i = 0; i < pkgs.count; ++i) {
        if (strcmp(pkgs[i].name, name) == 0) {
            if (out_idx) *out_idx = i;
            return &pkgs[i];
        }
    }
    return nullptr;
}

// ---- Pre-transaction Snapshot + Backup Journal ----

struct TxSnapshot {
    SnapRecord record{};
    char       backup_root[kPathMax];
    bool       has_btrfs = false;
    bool       has_backup = false;
};

// Recursively copy `var/lib/kpkg/db.txt` and `manifests/*` into `<snap_dir>/var/lib/kpkg/`
// plus all currently installed package files into `<snap_dir>/` for non-Btrfs full rollback.
inline bool create_backup_tree(const Context& ctx, const char* snap_dir) {
    if (!mkdir_p(snap_dir)) return false;

    // Save db.txt
    char src_db[kPathMax], dst_db[kPathMax];
    if (ctx.db_file(src_db, sizeof(src_db)) && join_path(dst_db, sizeof(dst_db), snap_dir, "var/lib/kpkg/db.txt")) {
        struct stat st{};
        if (stat(src_db, &st) == 0 && S_ISREG(st.st_mode)) {
            if (!copy_file_atomic(src_db, dst_db, 0644u)) return false;
        } else {
            // Empty db marker
            if (!write_file_atomic(dst_db, "", 0, 0644u)) return false;
        }
    }

    // Save all installed package manifests and their owned files.
    List<PkgMeta> pkgs;
    if (!ctx.load_db(pkgs)) return false;
    char dst_mdir[kPathMax];
    if (!join_path(dst_mdir, sizeof(dst_mdir), snap_dir, "var/lib/kpkg/manifests") || !mkdir_p(dst_mdir)) {
        return false;
    }

    for (size_t i = 0; i < pkgs.count; ++i) {
        char sm[kPathMax], dm[kPathMax], rel_m[kPathMax];
        const int rn = snprintf(rel_m, sizeof(rel_m), "var/lib/kpkg/manifests/%s.manifest", pkgs[i].name);
        if (rn <= 0 || static_cast<size_t>(rn) >= sizeof(rel_m)) return false;
        if (!ctx.manifest_path(pkgs[i].name, sm, sizeof(sm)) ||
            !join_path(dm, sizeof(dm), snap_dir, rel_m)) return false;
        (void)copy_file_atomic(sm, dm, 0644u);

        PkgMeta pm{};
        List<FileEntry> pfiles;
        if (ctx.load_pkg_manifest(pkgs[i].name, pm, pfiles)) {
            for (size_t k = 0; k < pfiles.count; ++k) {
                char sf[kPathMax], df[kPathMax];
                if (!join_path(sf, sizeof(sf), ctx.root, pfiles[k].relpath) ||
                    !join_path(df, sizeof(df), snap_dir, pfiles[k].relpath)) continue;
                struct stat st{};
                if (stat(sf, &st) == 0 && S_ISREG(st.st_mode)) {
                    if (!copy_file_atomic(sf, df, st.st_mode & 07777u)) return false;
                }
            }
        }
    }
    return true;
}

inline bool take_pre_tx_snapshot(const Context& ctx, const char* action, const char* pkg_name, TxSnapshot& out) {
    memset(&out, 0, sizeof(out));
    const uint64_t ts = static_cast<uint64_t>(time(nullptr));

    // Generate unique snapshot name even if multiple transactions happen within the same second.
    static uint32_t s_seq = 0;
    ++s_seq;
    snprintf(out.record.name, sizeof(out.record.name), "kpkg-%llu-%u-%s-%s",
             static_cast<unsigned long long>(ts), static_cast<unsigned>(s_seq), action, pkg_name);
    out.record.timestamp = ts;
    copy_str(out.record.action, sizeof(out.record.action), action);
    copy_str(out.record.pkg_name, sizeof(out.record.pkg_name), pkg_name);

    // 1. Try real Btrfs snapshot via krnl's /.ctl interface if root is on Btrfs.
    char mount[kPathMax];
    if (ctx.btrfs && ctx.btrfs->detect && ctx.btrfs->snapshot &&
        ctx.btrfs->detect(ctx.root, mount, sizeof(mount), ctx.btrfs->ctx)) {
        char snap_dir[kPathMax];
        if (join_path(snap_dir, sizeof(snap_dir), mount, ".kpkg-snapshots") && mkdir_p(snap_dir)) {
            char snap_path[kPathMax];
            if (join_path(snap_path, sizeof(snap_path), snap_dir, out.record.name)) {
                if (ctx.btrfs->snapshot(mount, ctx.root, snap_path, true, ctx.btrfs->ctx)) {
                    out.has_btrfs = true;
                    copy_str(out.record.backend, sizeof(out.record.backend), "btrfs");
                    copy_str(out.record.path, sizeof(out.record.path), snap_path);
                    (void)ctx.append_snapshot_record(out.record);
                    printf("kpkg: created Btrfs pre-transaction snapshot '%s' at %s\n",
                           out.record.name, snap_path);
                }
            }
        }
    }

    // 2. Always create/record backup tree if not on Btrfs (graceful fallback), AND use it for fast
    //    in-process transaction abort rollback.
    char bdir[kPathMax];
    if (ctx.backups_dir(bdir, sizeof(bdir)) &&
        join_path(out.backup_root, sizeof(out.backup_root), bdir, out.record.name)) {
        if (create_backup_tree(ctx, out.backup_root)) {
            out.has_backup = true;
            if (!out.has_btrfs) {
                copy_str(out.record.backend, sizeof(out.record.backend), "backup");
                copy_str(out.record.path, sizeof(out.record.path), out.backup_root);
                (void)ctx.append_snapshot_record(out.record);
            }
        } else {
            out.backup_root[0] = '\0';
        }
    } else {
        out.backup_root[0] = '\0';
    }
    return out.has_btrfs || out.has_backup;
}

// Per-file journal entry for immediate atomic rollback on write/extraction failure.
struct JournalEntry {
    char relpath[kPathMax];
    bool existed_before;
    char backup_file[kPathMax];
    uint32_t old_mode;
};

// The file rel, which is written next, and its copy
inline bool enter_journal(const Context& ctx, const TxSnapshot& snap, const char* rel, List<JournalEntry>& journal) {
    char dst[kPathMax];
    if (!join_path(dst, sizeof(dst), ctx.root, rel)) return false;
    JournalEntry je{};
    copy_str(je.relpath, sizeof(je.relpath), rel);
    struct stat st{};
    if (lstat(dst, &st) == 0) {
        if (!S_ISREG(st.st_mode)) {
            fprintf(stderr, "kpkg: '/%s' is no regular file\n", rel);
            return false;
        }
        je.existed_before = true;
        je.old_mode = st.st_mode & 07777u;
        if (!snap.has_backup || !snap.backup_root[0] ||
            !join_path(je.backup_file, sizeof(je.backup_file), snap.backup_root, rel)) {
            fprintf(stderr, "kpkg: cannot save '/%s': no backup tree\n", rel);
            return false;
        }
        struct stat bst{};
        if (stat(je.backup_file, &bst) != 0 && !copy_file_atomic(dst, je.backup_file, je.old_mode)) {
            fprintf(stderr, "kpkg: cannot save '/%s': %s\n", rel, strerror(errno));
            return false;
        }
    } else if (errno != ENOENT) {
        fprintf(stderr, "kpkg: cannot stat '/%s': %s\n", rel, strerror(errno));
        return false;
    }
    return journal.push(je);
}

inline void rollback_journal(const Context& ctx, const List<JournalEntry>& journal) {
    for (size_t i = journal.count; i > 0; --i) {
        const JournalEntry& je = journal[i - 1];
        char dst[kPathMax];
        if (!join_path(dst, sizeof(dst), ctx.root, je.relpath)) continue;
        if (je.existed_before) {
            if (je.backup_file[0]) {
                (void)copy_file_atomic(je.backup_file, dst, je.old_mode);
            }
        } else {
            (void)unlink(dst);
        }
    }
}

// ---- Subcommand implementations ----

inline int cmd_create(int argc, char** argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: kpkg create <dir> <out.kpkg> [--name N] [--version V] [--arch A] [--depends D] [--conflicts C]\n");
        return 1;
    }
    const char* src_dir = argv[0];
    const char* out_path = argv[1];

    struct stat st{};
    if (stat(src_dir, &st) != 0 || !S_ISDIR(st.st_mode)) {
        fprintf(stderr, "kpkg: '%s' is not a directory\n", src_dir);
        return 1;
    }

    PkgMeta meta{};
    // Default metadata from directory basename.
    const char* base = strrchr(src_dir, '/');
    copy_str(meta.name, sizeof(meta.name), base && base[1] ? (base + 1) : src_dir);
    copy_str(meta.version, sizeof(meta.version), "1.0.0");
    copy_str(meta.arch, sizeof(meta.arch), "x86_64");

    // Load optional PKGINFO or .kpkginfo inside src_dir.
    const char* info_names[] = { "PKGINFO", ".kpkginfo" };
    for (const char* iname : info_names) {
        char ipath[kPathMax];
        ByteBuf ibuf;
        if (join_path(ipath, sizeof(ipath), src_dir, iname) && read_entire_file(ipath, ibuf)) {
            List<FileEntry> dummy;
            PkgMeta parsed{};
            const char* text = ibuf.c_str();
            size_t pos = 0;
            while (pos < ibuf.len) {
                size_t eol = pos;
                while (eol < ibuf.len && text[eol] != '\n' && text[eol] != '\r') ++eol;
                if (eol > pos && text[pos] != '#') {
                    char line[512];
                    const size_t cpy = (eol - pos) < sizeof(line) - 1 ? (eol - pos) : sizeof(line) - 1;
                    memcpy(line, text + pos, cpy);
                    line[cpy] = '\0';
                    if (char* eq = strchr(line, '=')) {
                        *eq = '\0';
                        const char* k = line;
                        const char* v = eq + 1;
                        if (strcmp(k, "name") == 0) copy_str(meta.name, sizeof(meta.name), v);
                        else if (strcmp(k, "version") == 0) copy_str(meta.version, sizeof(meta.version), v);
                        else if (strcmp(k, "arch") == 0) copy_str(meta.arch, sizeof(meta.arch), v);
                        else if (strcmp(k, "description") == 0) copy_str(meta.description, sizeof(meta.description), v);
                        else if (strcmp(k, "depends") == 0) copy_str(meta.depends, sizeof(meta.depends), v);
                        else if (strcmp(k, "conflicts") == 0) copy_str(meta.conflicts, sizeof(meta.conflicts), v);
                    }
                }
                pos = eol;
                while (pos < ibuf.len && (text[pos] == '\n' || text[pos] == '\r')) ++pos;
            }
            (void)dummy;
            (void)parsed;
            break;
        }
    }

    // Parse optional CLI metadata overrides.
    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "--name") == 0 && i + 1 < argc) copy_str(meta.name, sizeof(meta.name), argv[++i]);
        else if (strcmp(argv[i], "--version") == 0 && i + 1 < argc) copy_str(meta.version, sizeof(meta.version), argv[++i]);
        else if (strcmp(argv[i], "--arch") == 0 && i + 1 < argc) copy_str(meta.arch, sizeof(meta.arch), argv[++i]);
        else if (strcmp(argv[i], "--depends") == 0 && i + 1 < argc) copy_str(meta.depends, sizeof(meta.depends), argv[++i]);
        else if (strcmp(argv[i], "--conflicts") == 0 && i + 1 < argc) copy_str(meta.conflicts, sizeof(meta.conflicts), argv[++i]);
        else if (strcmp(argv[i], "--description") == 0 && i + 1 < argc) copy_str(meta.description, sizeof(meta.description), argv[++i]);
        else {
            fprintf(stderr, "kpkg: unknown option '%s'\n", argv[i]);
            return 1;
        }
    }

    if (!is_valid_pkg_name(meta.name)) {
        fprintf(stderr, "kpkg: invalid package name '%s'\n", meta.name);
        return 1;
    }

    List<FileEntry> files;
    if (!walk_dir_collect(src_dir, "", files)) {
        fprintf(stderr, "kpkg: failed to scan '%s'\n", src_dir);
        return 1;
    }
    sort_file_entries(files);
    meta.file_count = static_cast<uint32_t>(files.count);

    ByteBuf manifest;
    if (!format_manifest(meta, files, manifest)) {
        fprintf(stderr, "kpkg: failed to format manifest\n");
        return 1;
    }

    ByteBuf payload;
    for (size_t i = 0; i < files.count; ++i) {
        const FileEntry& fe = files[i];
        char full[kPathMax];
        if (!join_path(full, sizeof(full), src_dir, fe.relpath)) return 1;
        ByteBuf fdata;
        if (!read_entire_file(full, fdata) || fdata.len != fe.size) {
            fprintf(stderr, "kpkg: failed to read '%s'\n", full);
            return 1;
        }
        uint8_t eh[46];
        const uint16_t plen = static_cast<uint16_t>(strlen(fe.relpath));
        abi::wr_le16(eh + 0, plen);
        abi::wr_le32(eh + 2, fe.mode);
        abi::wr_le64(eh + 6, fe.size);
        memcpy(eh + 14, fe.sha256, 32);
        if (!payload.append(eh, sizeof(eh)) ||
            !payload.append(fe.relpath, plen) ||
            !payload.append(fdata.data, fdata.len)) {
            fprintf(stderr, "kpkg: out of memory building payload\n");
            return 1;
        }
    }

    // Compute full-archive SHA-256 over manifest + payload.
    uint8_t archive_sha[32];
    crypto::Sha256 sha;
    sha.update(manifest.data, manifest.len);
    sha.update(payload.data, payload.len);
    sha.final(archive_sha);

    uint8_t hdr[kHeaderSize];
    memset(hdr, 0, sizeof(hdr));
    hdr[0] = 'K'; hdr[1] = 'P'; hdr[2] = 'K'; hdr[3] = 'G';
    abi::wr_le16(hdr + 4, kFormatVersion);
    abi::wr_le16(hdr + 6, 0);
    abi::wr_le32(hdr + 8, static_cast<uint32_t>(manifest.len));
    abi::wr_le32(hdr + 12, static_cast<uint32_t>(files.count));
    abi::wr_le64(hdr + 16, static_cast<uint64_t>(payload.len));
    memcpy(hdr + 24, archive_sha, 32);

    ByteBuf out_pkg;
    if (!out_pkg.reserve(kHeaderSize + manifest.len + payload.len) ||
        !out_pkg.append(hdr, sizeof(hdr)) ||
        !out_pkg.append(manifest.data, manifest.len) ||
        !out_pkg.append(payload.data, payload.len)) {
        fprintf(stderr, "kpkg: out of memory\n");
        return 1;
    }

    if (!write_file_atomic(out_path, out_pkg.data, out_pkg.len, 0644u)) {
        fprintf(stderr, "kpkg: failed to write '%s': %s\n", out_path, strerror(errno));
        return 1;
    }

    char hex[kShaHexLen + 1];
    sha256_to_hex(archive_sha, hex);
    printf("kpkg: created %s (%s %s %s, %zu files, sha256=%.16s...)\n",
           out_path, meta.name, meta.version, meta.arch, files.count, hex);
    return 0;
}

inline bool check_deps_and_conflicts(const Context& ctx, const List<PkgMeta>& installed,
                                     const PkgMeta& incoming, const List<FileEntry>& incoming_files,
                                     bool is_upgrade) {
    // 1. Check dependencies (comma-separated).
    if (incoming.depends[0]) {
        const char* p = incoming.depends;
        while (*p) {
            while (*p == ' ' || *p == '\t' || *p == ',') ++p;
            if (!*p) break;
            const char* end = p;
            while (*end && *end != ',') ++end;
            const char* trim = end;
            while (trim > p && (trim[-1] == ' ' || trim[-1] == '\t')) --trim;
            char dep[kNameMax];
            const size_t dlen = static_cast<size_t>(trim - p);
            if (dlen > 0 && dlen < sizeof(dep)) {
                memcpy(dep, p, dlen);
                dep[dlen] = '\0';
                if (!find_pkg(installed, dep)) {
                    fprintf(stderr, "kpkg: missing dependency '%s' required by '%s'\n", dep, incoming.name);
                    return false;
                }
            }
            p = (*end == ',') ? (end + 1) : end;
        }
    }

    // 2. Check conflicts (both directions) and file ownership collisions against other installed packages.
    for (size_t i = 0; i < installed.count; ++i) {
        const PkgMeta& other = installed[i];
        if (is_upgrade && strcmp(other.name, incoming.name) == 0) continue;
        if (csv_contains(incoming.conflicts, other.name)) {
            fprintf(stderr, "kpkg: '%s' conflicts with installed package '%s'\n", incoming.name, other.name);
            return false;
        }
        if (csv_contains(other.conflicts, incoming.name)) {
            fprintf(stderr, "kpkg: installed package '%s' conflicts with '%s'\n", other.name, incoming.name);
            return false;
        }

        PkgMeta om{};
        List<FileEntry> ofiles;
        if (ctx.load_pkg_manifest(other.name, om, ofiles)) {
            for (size_t a = 0; a < incoming_files.count; ++a) {
                for (size_t b = 0; b < ofiles.count; ++b) {
                    if (strcmp(incoming_files[a].relpath, ofiles[b].relpath) == 0) {
                        fprintf(stderr, "kpkg: file conflict: '/%s' is already owned by '%s'\n",
                                incoming_files[a].relpath, other.name);
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

inline int install_or_upgrade(const Context& ctx, const char* pkg_path, bool is_upgrade) {
    LoadedArchive arch;
    if (!load_and_verify_archive(pkg_path, arch)) return 1;

    if (!ctx.ensure_db_dirs()) {
        fprintf(stderr, "kpkg: cannot initialize package database under '%s'\n", ctx.root);
        return 1;
    }

    List<PkgMeta> installed;
    if (!ctx.load_db(installed)) {
        fprintf(stderr, "kpkg: failed to read package database\n");
        return 1;
    }

    size_t existing_idx = 0;
    const PkgMeta* existing = find_pkg(installed, arch.meta.name, &existing_idx);
    if (!is_upgrade && existing) {
        fprintf(stderr, "kpkg: package '%s' (%s) is already installed (use 'kpkg upgrade')\n",
                existing->name, existing->version);
        return 1;
    }
    if (is_upgrade && !existing) {
        fprintf(stderr, "kpkg: package '%s' is not installed (use 'kpkg install')\n", arch.meta.name);
        return 1;
    }

    if (!check_deps_and_conflicts(ctx, installed, arch.meta, arch.files, is_upgrade)) {
        return 1;
    }

    // Load old manifest if upgrading so we know which obsolete files to clean up.
    PkgMeta old_meta{};
    List<FileEntry> old_files;
    if (is_upgrade) {
        (void)ctx.load_pkg_manifest(arch.meta.name, old_meta, old_files);
    }

    // Take pre-transaction snapshot (Btrfs if available + backup tree).
    TxSnapshot snap;
    if (!take_pre_tx_snapshot(ctx, is_upgrade ? "upgrade" : "install", arch.meta.name, snap)) {
        fprintf(stderr, "kpkg: cannot save the installed files: %s\n", strerror(errno));
        return 1;
    }

    // Extract files atomically while recording a per-file rollback journal.
    List<JournalEntry> journal;
    bool failed = false;

    for (size_t i = 0; i < arch.files.count; ++i) {
        if (ctx.fail_after_n_files > 0 && i >= ctx.fail_after_n_files) {
            fprintf(stderr, "kpkg: simulated transaction failure after %zu file(s)\n", i);
            failed = true;
            break;
        }
        const FileEntry& fe = arch.files[i];
        char dst[kPathMax];
        if (!join_path(dst, sizeof(dst), ctx.root, fe.relpath)) { failed = true; break; }

        if (!enter_journal(ctx, snap, fe.relpath, journal)) { failed = true; break; }

        if (!write_file_atomic(dst, arch.raw.data + fe.payload_off, static_cast<size_t>(fe.size), fe.mode)) {
            fprintf(stderr, "kpkg: failed to extract '/%s': %s\n", fe.relpath, strerror(errno));
            failed = true;
            break;
        }

        // Verify extracted file on disk matches expected SHA-256.
        uint8_t check_sha[32];
        if (!hash_file_sha256(dst, check_sha) || !crypto::equal(check_sha, fe.sha256, 32)) {
            fprintf(stderr, "kpkg: post-write SHA-256 verification failed for '/%s'\n", fe.relpath);
            failed = true;
            break;
        }
    }

    if (failed) {
        fprintf(stderr, "kpkg: transaction failed — rolling back '%s'...\n", arch.meta.name);
        rollback_journal(ctx, journal);
        return 1;
    }

    // Write manifest & update DB atomically BEFORE removing obsolete upgrade files so rollback preserves old files.
    arch.meta.install_time = static_cast<uint64_t>(time(nullptr));
    char mp[kPathMax], rel[kPathMax];
    if (!ctx.manifest_file(arch.meta.name, rel, sizeof(rel)) || !join_path(mp, sizeof(mp), ctx.root, rel) ||
        !enter_journal(ctx, snap, rel, journal) || !write_file_atomic(mp, arch.manifest_text.data, arch.manifest_text.len, 0644u)) {
        fprintf(stderr, "kpkg: failed to write manifest — rolling back '%s'...\n", arch.meta.name);
        rollback_journal(ctx, journal);
        return 1;
    }

    if (is_upgrade) {
        installed[existing_idx] = arch.meta;
    } else {
        if (!installed.push(arch.meta)) {
            rollback_journal(ctx, journal);
            return 1;
        }
    }
    if (!ctx.save_db(installed)) {
        fprintf(stderr, "kpkg: failed to update package DB — rolling back '%s'...\n", arch.meta.name);
        rollback_journal(ctx, journal);
        return 1;
    }

    // On upgrade, remove obsolete files from the previous version only after DB & manifest commit succeeded.
    if (is_upgrade) {
        for (size_t i = 0; i < old_files.count; ++i) {
            bool still_present = false;
            for (size_t j = 0; j < arch.files.count; ++j) {
                if (strcmp(old_files[i].relpath, arch.files[j].relpath) == 0) {
                    still_present = true;
                    break;
                }
            }
            if (!still_present) {
                char old_dst[kPathMax];
                if (join_path(old_dst, sizeof(old_dst), ctx.root, old_files[i].relpath)) {
                    (void)unlink(old_dst);
                }
            }
        }
    }

    printf("kpkg: %s %s %s (%zu files)\n",
           is_upgrade ? "upgraded" : "installed",
           arch.meta.name, arch.meta.version, arch.files.count);
    return 0;
}

inline int cmd_remove(const Context& ctx, const char* name) {
    if (!is_valid_pkg_name(name)) {
        fprintf(stderr, "kpkg: invalid package name '%s'\n", name ? name : "");
        return 1;
    }
    List<PkgMeta> installed;
    if (!ctx.load_db(installed)) return 1;

    size_t idx = 0;
    const PkgMeta* target = find_pkg(installed, name, &idx);
    if (!target) {
        fprintf(stderr, "kpkg: package '%s' is not installed\n", name);
        return 1;
    }

    // Check reverse dependencies.
    for (size_t i = 0; i < installed.count; ++i) {
        if (i == idx) continue;
        if (csv_contains(installed[i].depends, name)) {
            fprintf(stderr, "kpkg: cannot remove '%s': required by installed package '%s'\n",
                    name, installed[i].name);
            return 1;
        }
    }

    TxSnapshot snap;
    if (!take_pre_tx_snapshot(ctx, "remove", name, snap)) {
        fprintf(stderr, "kpkg: cannot save the installed files: %s\n", strerror(errno));
        return 1;
    }

    PkgMeta meta{};
    List<FileEntry> files;
    if (ctx.load_pkg_manifest(name, meta, files)) {
        for (size_t i = 0; i < files.count; ++i) {
            char dst[kPathMax];
            if (join_path(dst, sizeof(dst), ctx.root, files[i].relpath)) {
                (void)unlink(dst);
            }
        }
    }

    char mp[kPathMax];
    if (ctx.manifest_path(name, mp, sizeof(mp))) {
        (void)unlink(mp);
    }

    // Remove entry from DB.
    List<PkgMeta> updated;
    for (size_t i = 0; i < installed.count; ++i) {
        if (i != idx) (void)updated.push(installed[i]);
    }
    if (!ctx.save_db(updated)) {
        fprintf(stderr, "kpkg: failed to update DB after removing '%s'\n", name);
        return 1;
    }
    printf("kpkg: removed %s (%zu files)\n", name, files.count);
    return 0;
}

inline int cmd_list(const Context& ctx) {
    List<PkgMeta> installed;
    if (!ctx.load_db(installed)) return 1;
    if (installed.count == 0) {
        printf("No packages installed.\n");
        return 0;
    }
    for (size_t i = 0; i < installed.count; ++i) {
        const PkgMeta& m = installed[i];
        printf("%-20s %-12s %-10s (%u files)\n",
               m.name, m.version, m.arch, static_cast<unsigned>(m.file_count));
    }
    return 0;
}

inline int cmd_info(const Context& ctx, const char* name) {
    List<PkgMeta> installed;
    if (!ctx.load_db(installed)) return 1;
    const PkgMeta* m = find_pkg(installed, name);
    if (!m) {
        fprintf(stderr, "kpkg: package '%s' is not installed\n", name);
        return 1;
    }
    PkgMeta full_meta{};
    List<FileEntry> files;
    const bool has_manifest = ctx.load_pkg_manifest(name, full_meta, files);

    printf("Name:        %s\n", m->name);
    printf("Version:     %s\n", m->version);
    printf("Arch:        %s\n", m->arch);
    if (has_manifest && full_meta.description[0]) {
        printf("Description: %s\n", full_meta.description);
    }
    printf("Depends:     %s\n", m->depends[0] ? m->depends : "(none)");
    printf("Conflicts:   %s\n", m->conflicts[0] ? m->conflicts : "(none)");
    printf("Installed:   %llu\n", static_cast<unsigned long long>(m->install_time));
    printf("Files (%zu):\n", files.count);
    for (size_t i = 0; i < files.count; ++i) {
        printf("  %04o %8llu %.16s  /%s\n",
               static_cast<unsigned>(files[i].mode),
               static_cast<unsigned long long>(files[i].size),
               files[i].sha256_hex, files[i].relpath);
    }
    return 0;
}

inline bool verify_one_pkg(const Context& ctx, const char* name, size_t& ok_files, size_t& bad_files) {
    PkgMeta meta{};
    List<FileEntry> files;
    if (!ctx.load_pkg_manifest(name, meta, files)) {
        fprintf(stderr, "kpkg: missing or corrupt manifest for '%s'\n", name);
        ++bad_files;
        return false;
    }
    bool all_ok = true;
    for (size_t i = 0; i < files.count; ++i) {
        const FileEntry& fe = files[i];
        char dst[kPathMax];
        if (!join_path(dst, sizeof(dst), ctx.root, fe.relpath)) { ++bad_files; all_ok = false; continue; }

        struct stat st{};
        if (stat(dst, &st) != 0 || !S_ISREG(st.st_mode)) {
            printf("MISSING  %s: /%s\n", name, fe.relpath);
            ++bad_files;
            all_ok = false;
            continue;
        }
        uint8_t actual[32];
        uint64_t actual_sz = 0;
        if (!hash_file_sha256(dst, actual, &actual_sz)) {
            printf("UNREADABLE %s: /%s\n", name, fe.relpath);
            ++bad_files;
            all_ok = false;
            continue;
        }
        if (actual_sz != fe.size || !crypto::equal(actual, fe.sha256, 32)) {
            printf("MODIFIED %s: /%s\n", name, fe.relpath);
            ++bad_files;
            all_ok = false;
            continue;
        }
        if ((st.st_mode & 0777u) != (fe.mode & 0777u)) {
            printf("MODE     %s: /%s (expected %04o, got %04o)\n",
                   name, fe.relpath, static_cast<unsigned>(fe.mode & 0777u), static_cast<unsigned>(st.st_mode & 0777u));
            ++bad_files;
            all_ok = false;
            continue;
        }
        ++ok_files;
    }
    return all_ok;
}

inline int cmd_verify(const Context& ctx, const char* pkg_name) {
    List<PkgMeta> installed;
    if (!ctx.load_db(installed)) return 1;

    size_t ok_files = 0, bad_files = 0;
    if (pkg_name && pkg_name[0]) {
        if (!find_pkg(installed, pkg_name)) {
            fprintf(stderr, "kpkg: package '%s' is not installed\n", pkg_name);
            return 1;
        }
        (void)verify_one_pkg(ctx, pkg_name, ok_files, bad_files);
    } else {
        for (size_t i = 0; i < installed.count; ++i) {
            (void)verify_one_pkg(ctx, installed[i].name, ok_files, bad_files);
        }
    }
    if (bad_files == 0) {
        printf("kpkg: verify OK (%zu files verified)\n", ok_files);
        return 0;
    }
    fprintf(stderr, "kpkg: verify FAILED (%zu ok, %zu mismatch/missing)\n", ok_files, bad_files);
    return 1;
}

inline int cmd_rollback(const Context& ctx, const char* target_snap) {
    List<SnapRecord> snaps;
    if (!ctx.load_snapshots(snaps)) return 1;

    // List snapshots if no argument or "--list".
    if (!target_snap || !target_snap[0] || strcmp(target_snap, "--list") == 0) {
        bool any = false;
        if (snaps.count > 0) {
            printf("Recorded kpkg snapshots:\n");
            for (size_t i = 0; i < snaps.count; ++i) {
                const SnapRecord& s = snaps[i];
                printf("  %-36s [%-6s] %-8s %-14s %s\n",
                       s.name, s.backend, s.action, s.pkg_name, s.path);
            }
            any = true;
        }
        char mount[kPathMax];
        if (ctx.btrfs && ctx.btrfs->detect && ctx.btrfs->list &&
            ctx.btrfs->detect(ctx.root, mount, sizeof(mount), ctx.btrfs->ctx)) {
            struct ListCbCtx { bool header = false; bool found = false; };
            ListCbCtx lctx{};
            auto cb = [](const char* line, void* arg) {
                auto* lc = static_cast<ListCbCtx*>(arg);
                if (strstr(line, "kpkg-")) {
                    if (!lc->header) {
                        printf("Btrfs subvolume snapshots:\n");
                        lc->header = true;
                    }
                    printf("  %s\n", line);
                    lc->found = true;
                }
            };
            (void)ctx.btrfs->list(mount, cb, &lctx, ctx.btrfs->ctx);
            if (lctx.found) any = true;
        }
        if (!any) printf("No snapshots available.\n");
        return 0;
    }

    // Locate requested snapshot (or "latest").
    const SnapRecord* chosen = nullptr;
    if (strcmp(target_snap, "latest") == 0) {
        if (snaps.count > 0) chosen = &snaps[snaps.count - 1];
    } else {
        for (size_t i = snaps.count; i > 0; --i) {
            if (strcmp(snaps[i - 1].name, target_snap) == 0 ||
                strcmp(snaps[i - 1].path, target_snap) == 0) {
                chosen = &snaps[i - 1];
                break;
            }
        }
    }
    if (!chosen) {
        fprintf(stderr, "kpkg: snapshot '%s' not found\n", target_snap);
        return 1;
    }

    struct stat sst{};
    if (stat(chosen->path, &sst) != 0 || !S_ISDIR(sst.st_mode)) {
        fprintf(stderr, "kpkg: snapshot directory '%s' does not exist\n", chosen->path);
        return 1;
    }

    // Load current installed DB and snapshot's DB.
    List<PkgMeta> cur_pkgs;
    if (!ctx.load_db(cur_pkgs)) return 1;

    Context snap_ctx(chosen->path, nullptr);
    List<PkgMeta> snap_pkgs;
    if (!snap_ctx.load_db(snap_pkgs)) {
        fprintf(stderr, "kpkg: failed to read snapshot DB in '%s'\n", chosen->path);
        return 1;
    }

    // 1. Remove files owned by currently installed packages that do not exist in the snapshot.
    size_t removed_files = 0;
    for (size_t i = 0; i < cur_pkgs.count; ++i) {
        PkgMeta cm{};
        List<FileEntry> cfiles;
        if (!ctx.load_pkg_manifest(cur_pkgs[i].name, cm, cfiles)) continue;
        for (size_t k = 0; k < cfiles.count; ++k) {
            char in_snap[kPathMax], in_cur[kPathMax];
            if (!join_path(in_snap, sizeof(in_snap), chosen->path, cfiles[k].relpath) ||
                !join_path(in_cur, sizeof(in_cur), ctx.root, cfiles[k].relpath)) continue;
            struct stat st{};
            if (stat(in_snap, &st) != 0) {
                if (unlink(in_cur) == 0) ++removed_files;
            }
        }
        // Remove manifests for packages not present in snapshot.
        if (!find_pkg(snap_pkgs, cur_pkgs[i].name)) {
            char mp[kPathMax];
            if (ctx.manifest_path(cur_pkgs[i].name, mp, sizeof(mp))) (void)unlink(mp);
        }
    }

    // 2. Restore every package manifest and owned file from the snapshot.
    size_t restored_files = 0;
    for (size_t i = 0; i < snap_pkgs.count; ++i) {
        char sm[kPathMax], dm[kPathMax];
        if (snap_ctx.manifest_path(snap_pkgs[i].name, sm, sizeof(sm)) &&
            ctx.manifest_path(snap_pkgs[i].name, dm, sizeof(dm))) {
            (void)copy_file_atomic(sm, dm, 0644u);
        }
        PkgMeta pm{};
        List<FileEntry> pfiles;
        if (snap_ctx.load_pkg_manifest(snap_pkgs[i].name, pm, pfiles)) {
            for (size_t k = 0; k < pfiles.count; ++k) {
                char sf[kPathMax], df[kPathMax];
                if (!join_path(sf, sizeof(sf), chosen->path, pfiles[k].relpath) ||
                    !join_path(df, sizeof(df), ctx.root, pfiles[k].relpath)) continue;
                if (!copy_file_atomic(sf, df, pfiles[k].mode)) {
                    fprintf(stderr, "kpkg: warning: failed to restore '/%s' from snapshot\n", pfiles[k].relpath);
                } else {
                    ++restored_files;
                }
            }
        }
    }

    // 3. Restore db.txt atomically.
    if (!ctx.save_db(snap_pkgs)) {
        fprintf(stderr, "kpkg: failed to restore package database\n");
        return 1;
    }

    printf("kpkg: rolled back to '%s' [%s] (%zu files restored, %zu files removed)\n",
           chosen->name, chosen->backend, restored_files, removed_files);
    return 0;
}

inline int print_usage() {
    fprintf(stderr,
            "usage: kpkg [--root <dir>] <command> [args...]\n"
            "commands:\n"
            "  create <dir> <out.kpkg> [--name N] [--version V] [--arch A] [--depends D] [--conflicts C]\n"
            "  install <file.kpkg>      Verify, snapshot, and atomically install package\n"
            "  upgrade <file.kpkg>      Verify, snapshot, and atomically upgrade package\n"
            "  remove <name>            Check reverse deps, snapshot, and remove package\n"
            "  list                     List installed packages\n"
            "  info <name>              Show package metadata and owned files\n"
            "  verify [name]            Re-hash installed files against package DB\n"
            "  rollback [snapshot]      List or roll back to a pre-transaction snapshot\n");
    return 1;
}

inline int run_cli(int argc, char** argv, const BtrfsOps* btrfs = nullptr) {
    const char* env_root = getenv("KPKG_ROOT");
    const char* root_dir = (env_root && env_root[0]) ? env_root : "/";

    int i = 1;
    while (i < argc && argv[i][0] == '-') {
        if (strcmp(argv[i], "--root") == 0 && i + 1 < argc) {
            root_dir = argv[i + 1];
            i += 2;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            return print_usage();
        } else {
            break;
        }
    }
    if (i >= argc) return print_usage();

    const char* cmd = argv[i++];
    Context ctx(root_dir, btrfs);

    if (strcmp(cmd, "create") == 0) {
        return cmd_create(argc - i, argv + i);
    }
    if (strcmp(cmd, "install") == 0) {
        if (i >= argc) return print_usage();
        return install_or_upgrade(ctx, argv[i], false);
    }
    if (strcmp(cmd, "upgrade") == 0) {
        if (i >= argc) return print_usage();
        return install_or_upgrade(ctx, argv[i], true);
    }
    if (strcmp(cmd, "remove") == 0) {
        if (i >= argc) return print_usage();
        return cmd_remove(ctx, argv[i]);
    }
    if (strcmp(cmd, "list") == 0) {
        return cmd_list(ctx);
    }
    if (strcmp(cmd, "info") == 0) {
        if (i >= argc) return print_usage();
        return cmd_info(ctx, argv[i]);
    }
    if (strcmp(cmd, "verify") == 0) {
        return cmd_verify(ctx, i < argc ? argv[i] : nullptr);
    }
    if (strcmp(cmd, "rollback") == 0) {
        return cmd_rollback(ctx, i < argc ? argv[i] : nullptr);
    }
    fprintf(stderr, "kpkg: unknown command '%s'\n", cmd);
    return print_usage();
}

} // namespace kpkg
