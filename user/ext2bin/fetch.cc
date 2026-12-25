// Minimal HTTP/1.1 fetch utility over /net/tcp
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "libc/sys/socket.h"
#include "abi/endian.h"

namespace {

uint32_t parse_ipv4(const char* s) {
    uint32_t parts[4] = {0, 0, 0, 0};
    int idx = 0;
    for (const char* p = s; *p != '\0' && idx < 4; ++p) {
        if (*p == '.') {
            ++idx;
        } else if (*p >= '0' && *p <= '9') {
            parts[idx] = parts[idx] * 10u + static_cast<uint32_t>(*p - '0');
        } else {
            break;
        }
    }
    return ((parts[0] & 0xFFu) << 24) | ((parts[1] & 0xFFu) << 16) |
           ((parts[2] & 0xFFu) << 8) | (parts[3] & 0xFFu);
}

bool parse_url(const char* url, char* host_out, size_t host_cap, int& port_out, const char*& path_out) {
    if (strncmp(url, "http://", 7) != 0) return false;
    const char* p = url + 7;
    size_t hlen = 0;
    while (*p != '\0' && *p != ':' && *p != '/') {
        if (hlen + 1 < host_cap) host_out[hlen++] = *p;
        ++p;
    }
    host_out[hlen] = '\0';
    port_out = 80;
    if (*p == ':') {
        ++p;
        int port = 0;
        while (*p >= '0' && *p <= '9') {
            port = port * 10 + (*p - '0');
            ++p;
        }
        if (port > 0 && port <= 65535) port_out = port;
    }
    path_out = (*p == '/') ? p : "/";
    return hlen > 0;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    const char* host = nullptr;
    int port = 0;
    const char* path = nullptr;
    const char* out_path = nullptr;
    char host_buf[64]{};

    int arg_idx = 1;
    if (argc >= 2 && strncmp(argv[1], "http://", 7) == 0) {
        if (!parse_url(argv[1], host_buf, sizeof(host_buf), port, path)) {
            fprintf(stderr, "fetch: invalid url %s\n", argv[1]);
            return 1;
        }
        host = host_buf;
        arg_idx = 2;
    } else if (argc >= 4) {
        host = argv[1];
        port = atoi(argv[2]);
        path = argv[3];
        arg_idx = 4;
    } else {
        fprintf(stderr, "usage: fetch <http://ip[:port]/path | ip port path> [-o file]\n");
        return 1;
    }

    for (int i = arg_idx; i < argc; ++i) {
        if (strcmp(argv[i], "-o") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        }
    }

    if (!host || port <= 0 || port > 65535 || !path) return 1;

    const int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return 1;

    struct sockaddr_in sin{};
    sin.sin_family = AF_INET;
    sin.sin_port = abi::cpu_to_be16(static_cast<uint16_t>(port));
    if (dns_resolve(host, &sin.sin_addr.s_addr) != 0) {
        sin.sin_addr.s_addr = abi::cpu_to_be32(parse_ipv4(host));
    }
    if (connect(s, reinterpret_cast<const struct sockaddr*>(&sin), sizeof(sin)) != 0) {
        close(s);
        fprintf(stderr, "fetch: connect failed\n");
        return 7; // like curl: no connection, so a caller can tell it from other failures
    }

    char req[256]{};
    const int rn = snprintf(req, sizeof(req), "GET %s HTTP/1.0\r\nHost: %s\r\n\r\n", path, host);
    if (rn <= 0 || send(s, req, static_cast<size_t>(rn), 0) <= 0) {
        close(s);
        return 1;
    }

    // The header ends at the first empty line, the body behind it goes out as it arrives
    size_t cap = 4096, total = 0, head = 0;
    char* rx = static_cast<char*>(malloc(cap));
    ssize_t n = 0;
    while (rx && !head && (n = recv(s, rx + total, cap - total - 1, 0)) > 0) {
        const size_t from = total > 3 ? total - 3 : 0;
        total += static_cast<size_t>(n);
        rx[total] = '\0';
        if (const char* end = strstr(rx + from, "\r\n\r\n")) head = static_cast<size_t>(end - rx) + 4;
        if (!head && total + 1 == cap) {
            char* more = static_cast<char*>(realloc(rx, cap *= 2));
            if (!more) free(rx);
            rx = more;
        }
    }
    const char* status = head && strncmp(rx, "HTTP/", 5) == 0 ? strchr(rx, ' ') : nullptr;
    if (!status || strncmp(status, " 200", 4) != 0) {
        fprintf(stderr, status ? "fetch: HTTP status%.4s\n" : "fetch: no HTTP response\n", status);
        return 1;
    }
    bool has_clen = false;
    unsigned long long content_len = 0;
    for (const char* line = strstr(rx, "\r\n"); line && line + 4 < rx + head; line = strstr(line + 2, "\r\n")) {
        if (strncasecmp(line + 2, "Content-Length:", 15) == 0) content_len = strtoull(line + 17, nullptr, 10), has_clen = true;
    }

    FILE* out = out_path ? fopen(out_path, "w") : stdout;
    if (!out) {
        fprintf(stderr, "fetch: cannot write %s\n", out_path);
        return 1;
    }
    unsigned long long done = 0;
    const char* at = rx + head;
    for (size_t have = total - head;; at = rx) {
        if (has_clen && have > content_len - done) have = static_cast<size_t>(content_len - done);
        if (have && fwrite(at, 1, have, out) != have) {
            fprintf(stderr, "fetch: write failed\n");
            return 1;
        }
        done += have;
        if ((has_clen && done == content_len) || (n = recv(s, rx, cap, 0)) <= 0) break;
        have = static_cast<size_t>(n);
    }
    close(s);
    free(rx);
    if ((out_path ? fclose(out) : fflush(out)) != 0 || n < 0 || (has_clen && done != content_len)) {
        fprintf(stderr, "fetch: incomplete after %llu bytes\n", done);
        return 1;
    }
    if (out_path) printf("fetch: %llu bytes -> %s\n", done, out_path);
    return 0;
}
