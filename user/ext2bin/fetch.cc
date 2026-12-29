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

bool parse_ipv4(const char* s, uint32_t* out) {
    if (!s || !*s) return false;
    uint32_t parts[4] = {0, 0, 0, 0};
    int idx = 0, digits = 0;
    for (const char* p = s; *p != '\0'; ++p) {
        if (*p == '.') {
            if (digits == 0 || idx >= 3) return false;
            ++idx;
            digits = 0;
        } else if (*p >= '0' && *p <= '9') {
            parts[idx] = parts[idx] * 10u + static_cast<uint32_t>(*p - '0');
            if (parts[idx] > 255u) return false;
            ++digits;
        } else {
            return false;
        }
    }
    if (idx != 3 || digits == 0) return false;
    *out = (parts[0] << 24) | (parts[1] << 16) | (parts[2] << 8) | parts[3];
    return true;
}

bool safe_http_token(const char* s) {
    if (!s || !*s) return false;
    for (const char* p = s; *p; ++p) {
        const unsigned char c = static_cast<unsigned char>(*p);
        if (c <= 0x20u || c >= 0x7Fu) return false;
    }
    return true;
}

bool parse_url(const char* url, char* host_out, size_t host_cap, int& port_out, const char*& path_out) {
    if (strncmp(url, "http://", 7) != 0) return false;
    const char* p = url + 7;
    size_t hlen = 0;
    while (*p != '\0' && *p != ':' && *p != '/') {
        if (hlen + 1 >= host_cap) return false;
        host_out[hlen++] = *p++;
    }
    host_out[hlen] = '\0';
    port_out = 80;
    if (*p == ':') {
        ++p;
        int port = 0;
        if (*p < '0' || *p > '9') return false;
        while (*p >= '0' && *p <= '9') {
            if (port > 65535) return false;
            port = port * 10 + (*p - '0');
            ++p;
        }
        if (port <= 0 || port > 65535 || (*p != '\0' && *p != '/')) return false;
        port_out = port;
    }
    path_out = (*p == '/') ? p : "/";
    return safe_http_token(host_out) && safe_http_token(path_out);
}

bool parse_clen_value(const char* s, const char* end, unsigned long long& out) {
    while (s < end && (*s == ' ' || *s == '\t')) ++s;
    while (end > s && (end[-1] == ' ' || end[-1] == '\t')) --end;
    if (s >= end) return false;
    unsigned long long v = 0;
    for (; s < end; ++s) {
        if (*s < '0' || *s > '9') return false;
        const unsigned d = static_cast<unsigned>(*s - '0');
        if (v > (~0ULL - d) / 10ULL) return false;
        v = v * 10ULL + d;
    }
    out = v;
    return true;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    const char* host = nullptr;
    int port = 0;
    const char* path = nullptr;
    const char* out_path = nullptr;
    char host_buf[256]{};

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

    if (!safe_http_token(host) || port <= 0 || port > 65535 || !safe_http_token(path) || path[0] != '/') {
        fprintf(stderr, "fetch: invalid host, port, or path\n");
        return 1;
    }

    const int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return 1;

    struct sockaddr_in sin{};
    sin.sin_family = AF_INET;
    sin.sin_port = abi::cpu_to_be16(static_cast<uint16_t>(port));
    if (dns_resolve(host, &sin.sin_addr.s_addr) != 0) {
        uint32_t ip = 0;
        if (!parse_ipv4(host, &ip)) {
            close(s);
            fprintf(stderr, "fetch: could not resolve host '%s'\n", host);
            return 6;
        }
        sin.sin_addr.s_addr = abi::cpu_to_be32(ip);
    }
    if (connect(s, reinterpret_cast<const struct sockaddr*>(&sin), sizeof(sin)) != 0) {
        close(s);
        fprintf(stderr, "fetch: connect failed\n");
        return 7; // like curl: no connection, so a caller can tell it from other failures
    }

    const size_t room = strlen(path) + strlen(host) + 64;
    char* const req = static_cast<char*>(malloc(room));
    const int rn = req ? snprintf(req, room, "GET %s HTTP/1.0\r\nHost: %s\r\n\r\n", path, host) : 0;
    if (rn <= 0) {
        close(s);
        fprintf(stderr, "fetch: out of memory\n");
        return 1;
    }
    for (size_t sent = 0; sent < static_cast<size_t>(rn);) {
        const ssize_t w = send(s, req + sent, static_cast<size_t>(rn) - sent, 0);
        if (w <= 0) {
            close(s);
            return 1;
        }
        sent += static_cast<size_t>(w);
    }
    free(req);

    // The header ends at the first empty line, the body behind it goes out as it arrives
    constexpr size_t kMaxHdrBytes = 65536u;
    size_t cap = 4096, total = 0, head = 0;
    char* rx = static_cast<char*>(malloc(cap));
    ssize_t n = 0;
    while (rx && !head && (n = recv(s, rx + total, cap - total - 1, 0)) > 0) {
        const size_t from = total > 3 ? total - 3 : 0;
        total += static_cast<size_t>(n);
        rx[total] = '\0';
        if (const char* end = strstr(rx + from, "\r\n\r\n")) head = static_cast<size_t>(end - rx) + 4;
        if (!head && total + 1 == cap) {
            if (cap >= kMaxHdrBytes) {
                free(rx);
                rx = nullptr;
                break;
            }
            char* more = static_cast<char*>(realloc(rx, cap *= 2));
            if (!more) free(rx);
            rx = more;
        }
    }
    const char* status = rx && head && strncmp(rx, "HTTP/", 5) == 0 ? strchr(rx, ' ') : nullptr;
    if (!status || strncmp(status, " 200", 4) != 0) {
        fprintf(stderr, status ? "fetch: HTTP status%.4s\n" : "fetch: no HTTP response\n", status);
        free(rx);
        close(s);
        return 1;
    }
    bool has_clen = false;
    unsigned long long content_len = 0;
    for (const char* line = strstr(rx, "\r\n"); line && line + 4 < rx + head; line = strstr(line + 2, "\r\n")) {
        if (strncasecmp(line + 2, "Content-Length:", 15) == 0) {
            const char* eol = strstr(line + 17, "\r\n");
            unsigned long long parsed = 0;
            if (!eol || !parse_clen_value(line + 17, eol, parsed) || (has_clen && parsed != content_len)) {
                fprintf(stderr, "fetch: invalid Content-Length\n");
                free(rx);
                close(s);
                return 1;
            }
            content_len = parsed;
            has_clen = true;
        }
    }

    FILE* out = out_path ? fopen(out_path, "w") : stdout;
    if (!out) {
        fprintf(stderr, "fetch: cannot write %s\n", out_path);
        free(rx);
        close(s);
        return 1;
    }
    unsigned long long done = 0;
    const char* at = rx + head;
    for (size_t have = total - head;; at = rx) {
        if (has_clen && have > content_len - done) have = static_cast<size_t>(content_len - done);
        if (have && fwrite(at, 1, have, out) != have) {
            fprintf(stderr, "fetch: write failed\n");
            if (out_path) fclose(out);
            free(rx);
            close(s);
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
