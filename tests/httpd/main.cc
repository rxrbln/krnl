// Built-in static HTTP/1.1 server over /net/tcp
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

int parse_id(const char* s) {
    if (s[0] < '0' || s[0] > '9') return -1;
    return atoi(s);
}

bool has_dotdot(const char* s) {
    for (size_t i = 0; s[i] != '\0'; ++i) {
        if (s[i] == '.' && s[i + 1] == '.') return true;
    }
    return false;
}

} // namespace

extern "C" int main(void) {
    // Announce Plan 9 TCP listener on port 8081.
    const int l_clone = open("/dev/net/tcp/clone", O_RDONLY);
    if (l_clone < 0) return 2;

    char idbuf[16]{};
    read(l_clone, idbuf, sizeof(idbuf) - 1);
    const int lid = parse_id(idbuf);
    if (lid < 0) {
        close(l_clone);
        return 3;
    }

    char path[48];
    snprintf(path, sizeof(path), "/dev/net/tcp/%d/ctl", lid);
    writefile(AT_FDCWD, path, "announce 8081", 13, O_WRONLY);

    snprintf(path, sizeof(path), "/dev/net/tcp/%d/listen", lid);
    const int l_lis = open(path, O_RDONLY);

    for (;;) {
        struct pollfd pfd{l_lis, POLLIN, 0};
        poll(&pfd, 1, -1);

        memset(idbuf, 0, sizeof(idbuf));
        read(l_lis, idbuf, sizeof(idbuf) - 1);
        const int aid = parse_id(idbuf);
        if (aid < 0) {
            usleep(10000);
            continue;
        }

        snprintf(path, sizeof(path), "/dev/net/tcp/%d/data", aid);
        const int a_data = open(path, O_RDWR);
        if (a_data >= 0) {
            char req[256]{};
            for (uint32_t tries = 0; tries < 200; ++tries) {
                req[0] = '\0';
                read(a_data, req, sizeof(req) - 1);
                if (req[0] != '\0') break;
                usleep(1000);
            }

            // Parse "GET <url> HTTP/..."
            char url[64]{};
            size_t ulen = 0;
            if (strncmp(req, "GET ", 4) == 0) {
                const char* p = req + 4;
                while (*p && *p != ' ' && *p != '\r' && *p != '\n' && ulen + 1 < sizeof(url)) {
                    url[ulen++] = *p++;
                }
            }
            url[ulen] = '\0';

            if (strcmp(url, "/quit") == 0) {
                static constexpr char kBye[] = "HTTP/1.1 200 OK\r\nContent-Length: 3\r\n\r\nbye";
                write(a_data, kBye, sizeof(kBye) - 1);
                close(a_data);
                break;
            }

            char body[256]{};
            size_t blen = 0;
            bool ok_200 = false;
            if (ulen > 1 && !has_dotdot(url)) {
                const ssize_t rn = readfile(AT_FDCWD, url, body, sizeof(body) - 1, 0);
                if (rn >= 0) {
                    body[sizeof(body) - 1] = '\0';
                    blen = strlen(body);
                    ok_200 = true;
                }
            }

            char resp[384];
            int rlen = 0;
            if (ok_200) {
                rlen = snprintf(resp, sizeof(resp),
                                "HTTP/1.1 200 OK\r\nContent-Length: %u\r\n\r\n%s",
                                static_cast<unsigned>(blen), body);
            } else {
                rlen = snprintf(resp, sizeof(resp),
                                "HTTP/1.1 404 Not Found\r\nContent-Length: 9\r\n\r\nNot Found");
            }
            if (rlen > 0) {
                size_t wlen = static_cast<size_t>(rlen);
                if (wlen >= sizeof(resp)) wlen = sizeof(resp) - 1;
                write(a_data, resp, wlen);
            }
            close(a_data); // ends the connection
        }
    }
    return 0;
}
