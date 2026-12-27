// Subvolumes, snapshots, compression and scrub of a mounted btrfs volume, by its server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace {

int usage() {
    fprintf(stderr, "usage: btrfs subvolume create path...\n"
                    "       btrfs subvolume snapshot [-r] source target\n"
                    "       btrfs subvolume delete path...\n"
                    "       btrfs subvolume list path\n"
                    "       btrfs subvolume get-default path\n"
                    "       btrfs subvolume set-default subvolid path\n"
                    "       btrfs property get path [compression]\n"
                    "       btrfs property set path compression zlib|lzo|zstd|none|\"\"\n"
                    "       btrfs scrub start [-B] [-r] path\n"
                    "       btrfs scrub status|cancel path\n");
    return 1;
}

int fail(const char* path, const char* why) {
    fprintf(stderr, "btrfs: %s: %s\n", path, why);
    return 1;
}

// A path as the server knows it, and the mount point. The last component may be missing.
struct Place {
    char path[abi::kPathMax];
    char mount[abi::kPathMax];

    bool find(const char* name, bool is_dir) {
        char dir[abi::kPathMax], back[abi::kPathMax];
        size_t len = strlen(name);
        while (len > 1 && name[len - 1] == '/') --len;
        if (len == 0 || len >= sizeof(dir) || !getcwd(back, sizeof(back))) return false;
        size_t leaf = is_dir ? len : 0;
        for (size_t i = 0; !is_dir && i < len; ++i) {
            if (name[i] == '/') leaf = i + 1;
        }
        memcpy(dir, name, leaf);
        dir[leaf] = '\0';
        if (chdir(leaf ? dir : ".") != 0) return false;
        const bool ok = getcwd(path, sizeof(path)) != nullptr;
        if (chdir(back) != 0 || !ok) return false;

        abi::IoRing ring;
        usr::ring_init(ring);
        auto sq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path), static_cast<uint32_t>(strlen(path)), abi::kStatMount, 1);
        sq.aux[0] = reinterpret_cast<uintptr_t>(mount);
        sq.aux[1] = sizeof(mount);
        if (usr::call_service(ring, sq) < 0) return false;
        const size_t at = strlen(path), rest = len - leaf;
        if (rest == 0) return true;
        const bool slash = at > 0 && path[at - 1] != '/';
        if (at + slash + rest >= sizeof(path)) return false;
        if (slash) path[at] = '/';
        memcpy(path + at + slash, name + leaf, rest);
        path[at + slash + rest] = '\0';
        return true;
    }
};

int open_control(const char* mount, int flags) {
    char path[abi::kPathMax];
    const int len = snprintf(path, sizeof(path), "%s/.ctl", strcmp(mount, "/") ? mount : "");
    return len < 0 || static_cast<size_t>(len) >= sizeof(path) ? -1 : open(path, flags);
}

// With an answer, it goes there up to the end of the line.
int command(const char* mount, const char* name, const char* first, const char* second, char* answer = nullptr, size_t size = 0) {
    static char line[2 * abi::kPathMax + 32];
    size_t len = 0;
    const char* const words[] = {name, first, second};
    for (const char* const word : words) {
        if (!word || !*word) continue;
        if (len) line[len++] = '\0';
        memcpy(line + len, word, strlen(word));
        len += strlen(word);
    }
    const int fd = open_control(mount, answer ? O_RDWR : O_WRONLY);
    if (fd < 0) return fail(mount, "not a btrfs volume");
    bool ok = write(fd, line, len) == static_cast<ssize_t>(len);
    if (ok && answer) {
        const ssize_t got = pread(fd, answer, size - 1, 0);
        ok = got >= 0;
        answer[ok ? got : 0] = '\0';
        answer[strcspn(answer, "\n")] = '\0';
    }
    const int error = errno;
    close(fd);
    return ok ? 0 : fail(second && !strncmp(name, "snapshot", 8) ? second : first, strerror(error));
}

int property(int argc, char** argv) {
    static Place at;
    if (argc < 2 || (argc > 2 && strcmp(argv[2], "compression"))) return usage();
    const bool is_set = !strcmp(argv[0], "set");
    if (is_set ? argc != 4 : strcmp(argv[0], "get") || argc > 3) return usage();
    struct stat st;
    if (stat(argv[1], &st) != 0 || !at.find(argv[1], S_ISDIR(st.st_mode))) return fail(argv[1], strerror(errno));
    if (is_set) {
        if (*argv[3] && strcmp(argv[3], "zlib") && strcmp(argv[3], "lzo") && strcmp(argv[3], "zstd") && strcmp(argv[3], "none"))
            return fail(argv[3], "only zlib, lzo, zstd and none are known");
        return command(at.mount, "compression", at.path, argv[3]);
    }
    char value[32];
    const int status = command(at.mount, "get-compression", at.path, nullptr, value, sizeof(value));
    if (status == 0 && *value) printf("compression=%s\n", value);
    return status;
}

// The line of the server about scrub
struct ScrubStatus {
    char text[4096];

    bool read(const char* mount) {
        const int fd = open_control(mount, O_RDONLY);
        if (fd < 0) return false;
        const ssize_t n = pread(fd, text, sizeof(text) - 1, 0);
        close(fd);
        text[n > 0 ? n : 0] = '\0';
        char* const line = strstr(text, "\nscrub ");
        if (strncmp(text, "btrfs ", 6) || !line) return false;
        used = number(" used=");
        memmove(text, line + 1, strlen(line));
        text[strcspn(text, "\n")] = '\0';
        return true;
    }
    unsigned long long number(const char* name) const {
        const char* const at = strstr(text, name);
        return at ? strtoull(at + strlen(name), nullptr, 10) : 0;
    }
    bool is(const char* state) const {
        const char* const at = strstr(text, " state=");
        return at && !strncmp(at + 7, state, strlen(state)) && at[7 + strlen(state)] == ' ';
    }
    unsigned long long used = 0;
};

int show_scrub(const ScrubStatus& s) {
    if (s.is("none")) return printf("no scrub since the volume was mounted\n"), 0;
    const auto started = static_cast<time_t>(s.number(" started="));
    const unsigned long long seconds = s.number(" seconds="), data = s.number(" data_bytes="), trees = s.number(" tree_bytes="), done = data + trees;
    const unsigned long long errors = s.number(" read=") + s.number(" csum=") + s.number(" verify=") + s.number(" super=");
    char when[64];
    struct tm tm;
    strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", localtime_r(&started, &tm));
    printf("Scrub started:    %s%s\n", when, s.number(" check=") ? ", without repair" : "");
    printf("Status:           %.*s\n", static_cast<int>(strcspn(s.text + 12, " ")), s.text + 12);
    printf("Duration:         %llu:%02llu:%02llu\n", seconds / 3600, seconds / 60 % 60, seconds % 60);
    printf("Data:             %llu bytes in %llu extents\n", data, s.number(" data_extents="));
    printf("Metadata:         %llu bytes in %llu nodes\n", trees, s.number(" tree_extents="));
    if (s.is("running") && s.used) printf("Done:             %llu %%\n", done >= s.used ? 100 : done / (s.used / 100 + 1));
    if (s.number(" no_csum=")) printf("No checksum:      %llu sectors\n", s.number(" no_csum="));
    if (s.number(" unverified=")) printf("Unverified:       %llu sectors, the checksum tree is damaged\n", s.number(" unverified="));
    if (!errors) return printf("Error summary:    no errors found\n"), 0;
    printf("Error summary:    read=%llu csum=%llu verify=%llu super=%llu\n", s.number(" read="), s.number(" csum="), s.number(" verify="), s.number(" super="));
    printf("  Corrected:      %llu\n  Correctable:    %llu\n  Uncorrectable:  %llu\n", s.number(" corrected="), s.number(" correctable="), s.number(" uncorrectable="));
    return 0;
}

int scrub(int argc, char** argv) {
    static Place at;
    static ScrubStatus status;
    bool is_waiting = false, only_check = false;
    const char* const what = argv[0];
    const bool is_start = !strcmp(what, "start");
    for (; is_start && argc > 2 && argv[1][0] == '-'; --argc, ++argv) {
        if (!strcmp(argv[1], "-B")) is_waiting = true;
        else if (!strcmp(argv[1], "-r")) only_check = true;
        else return usage();
    }
    if (argc != 2) return usage();
    const char* const path = argv[1];
    if (!at.find(path, true)) return fail(path, strerror(errno));
    if (!status.read(at.mount)) return fail(at.mount, "not a btrfs volume");
    if (!strcmp(what, "status")) return show_scrub(status);
    if (is_start && status.is("running")) return fail(at.mount, "scrub is running already");
    if (!is_start && strcmp(what, "cancel")) return usage();
    if (!is_start && !status.is("running")) return fail(at.mount, "no scrub is running");
    const int result = command(at.mount, "scrub", !is_start ? "cancel" : only_check ? "start-ro" : "start", nullptr);
    if (result || !is_start) return result;
    if (!is_waiting) return printf("scrub started on %s\n", at.mount), 0;
    do {
        usleep(100000);
        if (!status.read(at.mount)) return fail(at.mount, strerror(errno));
    } while (status.is("running"));
    show_scrub(status);
    return !status.is("finished") ? 1 : status.number(" uncorrectable=") || status.number(" unverified=") ? 3 : 0; // as the tool of Linux
}

int snapshot(int argc, char** argv) {
    static Place from, to;
    bool is_read_only = false;
    if (argc > 0 && !strcmp(argv[0], "-r")) is_read_only = true, --argc, ++argv;
    if (argc != 2) return usage();
    if (!from.find(argv[0], true)) return fail(argv[0], strerror(errno));
    char target[abi::kPathMax];
    const char* name = argv[1];
    struct stat st;
    if (stat(name, &st) == 0 && S_ISDIR(st.st_mode)) { // into it, with the name of the source
        const char* const leaf = strrchr(from.path, '/');
        const int len = snprintf(target, sizeof(target), "%s/%s", name, leaf ? leaf + 1 : from.path);
        if (len < 0 || static_cast<size_t>(len) >= sizeof(target)) return fail(name, "name too long");
        name = target;
    }
    if (!to.find(name, false)) return fail(name, strerror(errno));
    if (strcmp(from.mount, to.mount)) return fail(name, "not on the volume of the source");
    return command(from.mount, is_read_only ? "snapshot-ro" : "snapshot", from.path, to.path);
}

int list(const char* path) {
    static Place at;
    if (!at.find(path, true)) return fail(path, strerror(errno));
    const int fd = open_control(at.mount, O_RDONLY);
    if (fd < 0) return fail(at.mount, "not a btrfs volume");
    char part[4096];
    unsigned lines = 0; // the first two are about the volume and scrub
    bool is_btrfs = true;
    ssize_t n = 0;
    for (bool start = true; (n = read(fd, part, sizeof(part))) > 0; start = false) {
        if (start) is_btrfs = n > 6 && !strncmp(part, "btrfs ", 6);
        for (ssize_t i = 0; is_btrfs && i < n; ++i) {
            if (lines >= 2) putchar(part[i]);
            else if (part[i] == '\n') ++lines;
        }
    }
    close(fd);
    return n < 0 ? fail(at.mount, strerror(errno)) : is_btrfs ? 0 : fail(at.mount, "not a btrfs volume");
}

int get_default(const char* path) {
    static Place at;
    if (!at.find(path, true)) return fail(path, strerror(errno));
    const int fd = open_control(at.mount, O_RDONLY);
    if (fd < 0) return fail(at.mount, "not a btrfs volume");
    char buf[4096];
    const ssize_t n = pread(fd, buf, sizeof(buf) - 1, 0);
    close(fd);
    if (n <= 0) return fail(at.mount, strerror(errno));
    buf[n] = '\0';
    if (strncmp(buf, "btrfs ", 6) != 0) return fail(at.mount, "not a btrfs volume");
    const char* def = strstr(buf, " default=");
    if (!def) return fail(at.mount, "missing default subvolume");
    const unsigned long long id = strtoull(def + 9, nullptr, 10);
    printf("ID %llu\n", id);
    return 0;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    static Place at;
    if (argc >= 4 && !strcmp(argv[1], "scrub")) return scrub(argc - 2, argv + 2);
    if (argc >= 3 && !strcmp(argv[1], "property")) return property(argc - 2, argv + 2);
    if (argc < 4 || strncmp(argv[1], "subvolume", strlen(argv[1])) || !argv[1][0]) return usage();
    const char* const what = argv[2];
    if (!strcmp(what, "snapshot")) return snapshot(argc - 3, argv + 3);
    if (!strcmp(what, "list")) return argc == 4 ? list(argv[3]) : usage();
    if (!strcmp(what, "get-default")) return argc == 4 ? get_default(argv[3]) : usage();
    if (!strcmp(what, "set-default")) {
        if (argc != 5) return usage();
        if (!at.find(argv[4], true)) return fail(argv[4], strerror(errno));
        return command(at.mount, "set-default", argv[3], nullptr);
    }
    const bool create = !strcmp(what, "create");
    if (!create && strcmp(what, "delete")) return usage();
    int status = 0;
    for (int i = 3; i < argc; ++i) {
        status |= at.find(argv[i], false) ? command(at.mount, create ? "subvolume" : "delete", at.path, nullptr) : fail(argv[i], strerror(errno));
    }
    return status;
}
