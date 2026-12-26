// Start, inspect and export kernel trace captures
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/trace.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

static bool transfer(int fd, void* data, size_t size, bool output) {
    char* p = static_cast<char*>(data);
    while (size) {
        ssize_t n = output ? write(fd, p, size) : read(fd, p, size);
        if (n <= 0) return false;
        p += n;
        size -= n;
    }
    return true;
}

static bool snapshot(int fd, bool dump) {
    abi::TraceHeader h{};
    if (!transfer(fd, &h, sizeof(h), false) || h.magic != abi::kTraceMagic || h.state > 2) return false;
    if (!dump) {
        const char* states[] = {"empty", "running", "frozen"};
        printf("%s events=%llu lost=%llu\n", states[h.state], (unsigned long long)h.total, (unsigned long long)h.lost);
        return true;
    }
    if (h.state != 2 || h.lost > h.total || !transfer(1, &h, sizeof(h), true)) return false;
    uint64_t left = (h.total - h.lost) * sizeof(abi::TraceRecord);
    char buf[4096];
    while (left) {
        size_t n = left < sizeof(buf) ? static_cast<size_t>(left) : sizeof(buf);
        if (!transfer(fd, buf, n, false) || !transfer(1, buf, n, true)) return false;
        left -= n;
    }
    return true;
}

extern "C" int main(int argc, char** argv) {
    char command[24]{};
    const char* cmd = argc > 1 ? argv[1] : "";
    const bool start = !strcmp(cmd, "start"), mark = !strcmp(cmd, "mark");
    bool dump = !strcmp(cmd, "dump"), query = dump || !strcmp(cmd, "status");
    if (!(start && (argc == 2 || (argc == 3 && (!strcmp(argv[2], "fault") || !strcmp(argv[2], "tsc"))) ||
                    (argc == 4 && (!strcmp(argv[2], "wake") || !strcmp(argv[2], "ipc"))))) &&
        !(mark && argc == 3) && !(argc == 2 && (query || !strcmp(cmd, "stop") || !strcmp(cmd, "clear")))) {
        fprintf(stderr, "usage: trace start [tsc|fault|wake USEC|ipc N] | mark ID | status | stop | dump | clear\n");
        return 2;
    }
    if (argc > 2) {
        const char* arg = argv[argc - 1];
        int n = snprintf(command, sizeof(command), "%s %s", mark ? "mark" : argc == 3 ? "start" : !strcmp(argv[2], "ipc") ? "start ipc" : "start wake", arg);
        if (n < 0 || static_cast<size_t>(n) >= sizeof(command)) return 2;
        cmd = command;
    }
    int fd = open("/proc/trace", query ? O_RDONLY : O_WRONLY);
    bool ok = fd >= 0 && (query ? snapshot(fd, dump) : write(fd, cmd, strlen(cmd)) == static_cast<ssize_t>(strlen(cmd)));
    if (fd >= 0) close(fd);
    if (!ok) fprintf(stderr, "trace: %s failed (check privileges and capture state)\n", cmd);
    return ok ? 0 : 1;
}
