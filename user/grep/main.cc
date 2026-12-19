// Pattern-matching line filter utility
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/string.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"

namespace {

bool contains(const char* hay, size_t hay_len, const char* pat, size_t pat_len) {
    if (pat_len == 0) return true;
    if (pat_len > hay_len) return false;
    for (size_t i = 0; i + pat_len <= hay_len; ++i) {
        if (memcmp(hay + i, pat, pat_len) == 0) return true;
    }
    return false;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    const char* pat = (argc >= 2) ? argv[1] : ((argc == 1) ? argv[0] : "");
    const size_t pat_len = strlen(pat);

    char* line = nullptr;
    size_t capacity = 0;
    int status = 0;
    for (;;) {
        const ssize_t n = getline(&line, &capacity, stdin);
        if (n < 0) {
            if (!feof(stdin) || ferror(stdin)) status = 2;
            break;
        }
        const size_t len = static_cast<size_t>(n);
        const size_t text_len = len - (line[len - 1] == '\n');
        if (contains(line, text_len, pat, pat_len) && fwrite(line, 1, len, stdout) != len) {
            status = 2;
            break;
        }
    }
    free(line);
    return status;
}
