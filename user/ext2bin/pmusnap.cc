// Bracket a CPU counter snapshot with two trace markers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

static bool capture(int perf, int trace) {
    // Use a single read. A second read would regenerate /proc/perf.
    static char buf[65536];
    const unsigned id = static_cast<unsigned>(getpid());
    char mark[24];
    const int len = snprintf(mark, sizeof(mark), "mark %u", id);
    if (write(trace, mark, len) != len) return false;
    const ssize_t n = read(perf, buf, sizeof(buf));
    if (write(trace, mark, len) != len || n <= 0 || size_t(n) == sizeof(buf)) return false;
    buf[n] = 0;
    // Leave task names and unrelated profiler output out of the snapshot.
    bool found = false;
    for (char* line = buf; *line;) {
        char* end = strchr(line, '\n');
        if (!end) return false;
        *end = 0;
        if (!strncmp(line, "pmu cpu=", 8) || !strncmp(line, "llc cpu=", 8)) {
            if (!found && printf("marker=%u\n", id) < 0) return false;
            if (printf("%s\n", line) < 0) return false;
            found = true;
        }
        line = end + 1;
    }
    return found && fflush(stdout) == 0;
}

extern "C" int main() {
    int perf = open("/proc/perf", O_RDONLY);
    int trace = open("/proc/trace", O_WRONLY);
    bool ok = perf >= 0 && trace >= 0 && capture(perf, trace);
    if (trace >= 0) close(trace);
    if (perf >= 0) close(perf);
    if (!ok) fprintf(stderr, "pmusnap: need running trace, active counters and a complete /proc/perf read\n");
    return ok ? 0 : 1;
}
