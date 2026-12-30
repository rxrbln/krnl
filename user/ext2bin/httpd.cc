// Disk-resident production static HTTP/1.1 server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/ring.h"
#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/socket.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"
#include "../libc/internal.h"

namespace {

constexpr size_t kMaxConns = 128;
constexpr size_t kMaxReqHdr = 8192;
constexpr size_t kMaxRespHdr = 1024;
constexpr size_t kIoChunk = 65536;
constexpr uint64_t kReqTimeoutMs = 15000;
constexpr uint64_t kWriteTimeoutMs = 30000;
constexpr uint64_t kIdleTimeoutMs = 30000;
constexpr uint32_t kMaxKeepAliveReqs = 100;

uint64_t now_ms() {
    return usr::clock_us(krnl_libc::ring()) / 1000u;
}

bool ascii_ieq(const char* a, const char* b, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        char ca = a[i], cb = b[i];
        if (ca >= 'A' && ca <= 'Z') ca = static_cast<char>(ca + ('a' - 'A'));
        if (cb >= 'A' && cb <= 'Z') cb = static_cast<char>(cb + ('a' - 'A'));
        if (ca != cb) return false;
    }
    return true;
}

int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

const char* mime_type(const char* path) {
    const char* dot = strrchr(path, '.');
    if (!dot) return "application/octet-stream";
    ++dot;
    const size_t n = strlen(dot);
    static constexpr struct { const char* ext; const char* mime; } kTypes[] = {
        {"html", "text/html; charset=utf-8"},
        {"htm",  "text/html; charset=utf-8"},
        {"css",  "text/css; charset=utf-8"},
        {"js",   "application/javascript; charset=utf-8"},
        {"mjs",  "application/javascript; charset=utf-8"},
        {"json", "application/json; charset=utf-8"},
        {"txt",  "text/plain; charset=utf-8"},
        {"xml",  "application/xml; charset=utf-8"},
        {"svg",  "image/svg+xml"},
        {"png",  "image/png"},
        {"jpg",  "image/jpeg"},
        {"jpeg", "image/jpeg"},
        {"gif",  "image/gif"},
        {"webp", "image/webp"},
        {"ico",  "image/x-icon"},
        {"wasm", "application/wasm"},
        {"pdf",  "application/pdf"},
    };
    for (const auto& t : kTypes) {
        if (strlen(t.ext) == n && ascii_ieq(dot, t.ext, n)) return t.mime;
    }
    return "application/octet-stream";
}

// Decodes URI path (before '?'/'#'), rejecting control chars, NUL, backslashes,
// encoded slashes, and any '..' path segment.
bool sanitize_uri(const char* uri, size_t len, char* out, size_t cap, bool chrooted) {
    if (!len || uri[0] != '/') return false;
    size_t out_n = 0;
    for (size_t i = 0; i < len; ++i) {
        char c = uri[i];
        if (c == '?' || c == '#') break;
        if (c == '%') {
            if (i + 2 >= len) return false;
            const int hi = hex_val(uri[i + 1]), lo = hex_val(uri[i + 2]);
            if (hi < 0 || lo < 0) return false;
            c = static_cast<char>((hi << 4) | lo);
            i += 2;
            // Reject encoded path separators to prevent traversal smuggling.
            if (c == '/' || c == '\\') return false;
        }
        if (static_cast<unsigned char>(c) < 0x20u || c == 0x7fu || c == '\\') return false;
        if (c == '/' && out_n > 0 && out[out_n - 1] == '/') continue; // collapse '//'
        if (out_n + 1 >= cap) return false;
        out[out_n++] = c;
    }
    out[out_n] = '\0';
    if (!out_n || out[0] != '/') return false;

    // Reject '.' and '..' path segments strictly.
    for (size_t i = 0; i < out_n;) {
        if (out[i] == '/') { ++i; continue; }
        size_t j = i;
        while (j < out_n && out[j] != '/') ++j;
        const size_t seg = j - i;
        if ((seg == 1 && out[i] == '.') || (seg == 2 && out[i] == '.' && out[i + 1] == '.')) return false;
        i = j;
    }

    if (chrooted && (strcmp(out, "/dev") == 0 || strncmp(out, "/dev/", 5) == 0)) return false;
    return true;
}

struct Conn {
    enum State : uint8_t { kFree, kReadReq, kWriteResp } state = kFree;
    int sock = -1;
    int file_fd = -1;
    bool keep_alive = false;
    bool http11 = false;
    bool head_only = false;
    uint32_t reqs = 0;
    uint64_t deadline_ms = 0;

    char req[kMaxReqHdr + 1]{};
    size_t req_len = 0;

    char resp[kMaxRespHdr]{};
    size_t resp_len = 0;
    size_t resp_sent = 0;
    uint64_t file_off = 0;
    uint64_t file_rem = 0;
};

char g_io_buf[kIoChunk];
Conn g_conns[kMaxConns];

void close_conn(Conn& c) {
    if (c.file_fd >= 0) {
        close(c.file_fd);
        c.file_fd = -1;
    }
    if (c.sock >= 0) {
        close(c.sock);
        c.sock = -1;
    }
    c.state = Conn::kFree;
    c.req_len = 0;
    c.resp_len = c.resp_sent = 0;
    c.file_off = c.file_rem = 0;
    c.keep_alive = false;
    c.reqs = 0;
}

void prepare_error(Conn& c, int code, const char* reason, const char* body, const char* extra_hdr = nullptr) {
    if (c.file_fd >= 0) {
        close(c.file_fd);
        c.file_fd = -1;
    }
    const size_t blen = strlen(body);
    const char* proto = c.http11 ? "HTTP/1.1" : "HTTP/1.0";
    const char* conn_hdr = c.keep_alive ? "keep-alive" : "close";
    const int n = snprintf(c.resp, sizeof(c.resp),
                           "%s %d %s\r\n"
                           "Content-Type: text/plain; charset=utf-8\r\n"
                           "X-Content-Type-Options: nosniff\r\n"
                           "%s"
                           "Content-Length: %zu\r\n"
                           "Connection: %s\r\n\r\n"
                           "%s",
                           proto, code, reason,
                           extra_hdr ? extra_hdr : "",
                           blen, conn_hdr,
                           c.head_only ? "" : body);
    c.resp_len = (n > 0 && static_cast<size_t>(n) < sizeof(c.resp)) ? static_cast<size_t>(n) : 0;
    c.resp_sent = 0;
    c.file_off = 0;
    c.file_rem = 0;
    c.state = Conn::kWriteResp;
    c.deadline_ms = now_ms() + kWriteTimeoutMs;
}

// Finds end of HTTP headers ("\r\n\r\n" or "\n\n"). Returns total header byte length or 0 if incomplete.
size_t find_header_end(const char* buf, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (i + 3 < len && buf[i] == '\r' && buf[i + 1] == '\n' && buf[i + 2] == '\r' && buf[i + 3] == '\n') {
            return i + 4;
        }
        if (i + 1 < len && buf[i] == '\n' && buf[i + 1] == '\n') {
            return i + 2;
        }
    }
    return 0;
}

void parse_and_prepare(Conn& c, size_t hdr_end, const char* root, bool once, bool chrooted) {
    c.head_only = false;
    c.http11 = false;
    c.keep_alive = false;

    const char* line_end = static_cast<const char*>(memchr(c.req, '\n', hdr_end));
    if (!line_end) {
        prepare_error(c, 400, "Bad Request", "bad request\n");
        return;
    }
    size_t line_len = static_cast<size_t>(line_end - c.req);
    if (line_len > 0 && c.req[line_len - 1] == '\r') --line_len;

    const char* sp1 = static_cast<const char*>(memchr(c.req, ' ', line_len));
    if (!sp1) {
        prepare_error(c, 400, "Bad Request", "bad request\n");
        return;
    }
    const size_t method_len = static_cast<size_t>(sp1 - c.req);
    const char* uri = sp1 + 1;
    const size_t rest_len = line_len - method_len - 1;
    const char* sp2 = static_cast<const char*>(memchr(uri, ' ', rest_len));
    const size_t uri_len = sp2 ? static_cast<size_t>(sp2 - uri) : rest_len;
    if (sp2) {
        const char* ver = sp2 + 1;
        const size_t ver_len = line_len - static_cast<size_t>(ver - c.req);
        if (ver_len == 8 && memcmp(ver, "HTTP/1.1", 8) == 0) {
            c.http11 = true;
            c.keep_alive = !once;
        } else if (ver_len != 8 || memcmp(ver, "HTTP/1.0", 8) != 0) {
            prepare_error(c, 505, "HTTP Version Not Supported", "unsupported version\n");
            return;
        }
    }

    // Parse Connection header for keep-alive control.
    const char* p = line_end + 1;
    const char* end = c.req + hdr_end;
    while (p < end) {
        const char* nl = static_cast<const char*>(memchr(p, '\n', static_cast<size_t>(end - p)));
        if (!nl) break;
        size_t hlen = static_cast<size_t>(nl - p);
        if (hlen > 0 && p[hlen - 1] == '\r') --hlen;
        if (hlen > 11 && ascii_ieq(p, "Connection:", 11)) {
            const char* v = p + 11;
            const char* ve = p + hlen;
            while (v < ve && (*v == ' ' || *v == '\t')) ++v;
            while (ve > v && (ve[-1] == ' ' || ve[-1] == '\t')) --ve;
            const size_t vlen = static_cast<size_t>(ve - v);
            if (vlen == 5 && ascii_ieq(v, "close", 5)) c.keep_alive = false;
            else if (!once && vlen == 10 && ascii_ieq(v, "keep-alive", 10)) c.keep_alive = true;
        }
        p = nl + 1;
    }

    if (c.reqs + 1 >= kMaxKeepAliveReqs) c.keep_alive = false;

    const bool is_get = method_len == 3 && memcmp(c.req, "GET", 3) == 0;
    const bool is_head = method_len == 4 && memcmp(c.req, "HEAD", 4) == 0;
    if (!is_get && !is_head) {
        c.keep_alive = false;
        prepare_error(c, 405, "Method Not Allowed", "method not allowed\n", "Allow: GET, HEAD\r\n");
        return;
    }
    c.head_only = is_head;

    char clean[1024];
    if (!sanitize_uri(uri, uri_len, clean, sizeof(clean), chrooted)) {
        prepare_error(c, 400, "Bad Request", "bad path\n");
        return;
    }

    const size_t clen = strlen(clean);
    const bool trailing_slash = clen > 0 && clean[clen - 1] == '/';
    char full[1536];
    const size_t rlen = strlen(root);
    const char* root_pfx = (rlen == 1 && root[0] == '/') ? "" : root;
    const int pn = trailing_slash
                       ? snprintf(full, sizeof(full), "%s%sindex.html", root_pfx, clean)
                       : snprintf(full, sizeof(full), "%s%s", root_pfx, clean);
    if (pn <= 0 || static_cast<size_t>(pn) >= sizeof(full)) {
        prepare_error(c, 414, "URI Too Long", "uri too long\n");
        return;
    }

    // Reject intermediate symlinks beneath root so a symlinked directory cannot escape docroot.
    const size_t base_off = strlen(root_pfx);
    for (size_t i = base_off + 1; full[i] != '\0'; ++i) {
        if (full[i] != '/') continue;
        full[i] = '\0';
        struct stat dst{};
        const bool ok = (lstat(full, &dst) == 0 && S_ISDIR(dst.st_mode));
        full[i] = '/';
        if (!ok) {
            prepare_error(c, 404, "Not Found", "not found\n");
            return;
        }
    }

    const int fd = open(full, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    struct stat st{};
    if (fd < 0 || fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
        if (fd >= 0) close(fd);
        prepare_error(c, 404, "Not Found", "not found\n");
        return;
    }

    c.file_fd = fd;
    c.file_off = 0;
    c.file_rem = c.head_only ? 0u : static_cast<uint64_t>(st.st_size);
    const char* proto = c.http11 ? "HTTP/1.1" : "HTTP/1.0";
    const char* conn_hdr = c.keep_alive ? "keep-alive" : "close";
    const int hn = snprintf(c.resp, sizeof(c.resp),
                            "%s 200 OK\r\n"
                            "Content-Type: %s\r\n"
                            "X-Content-Type-Options: nosniff\r\n"
                            "Content-Length: %llu\r\n"
                            "Connection: %s\r\n\r\n",
                            proto, mime_type(full),
                            static_cast<unsigned long long>(st.st_size),
                            conn_hdr);
    if (hn <= 0 || static_cast<size_t>(hn) >= sizeof(c.resp)) {
        prepare_error(c, 500, "Internal Server Error", "internal error\n");
        return;
    }
    c.resp_len = static_cast<size_t>(hn);
    c.resp_sent = 0;
    c.state = Conn::kWriteResp;
    c.deadline_ms = now_ms() + kWriteTimeoutMs;
}

void process_buffered_req(Conn& c, const char* root, bool once, bool chrooted) {
    c.req[c.req_len] = '\0';
    const size_t hdr_end = find_header_end(c.req, c.req_len);
    if (!hdr_end) {
        if (c.req_len >= kMaxReqHdr) {
            c.keep_alive = false;
            prepare_error(c, 431, "Request Header Fields Too Large", "headers too large\n");
        }
        return;
    }
    parse_and_prepare(c, hdr_end, root, once, chrooted);
    // Preserve any pipelined bytes for keep-alive reuse.
    if (c.req_len > hdr_end) {
        memmove(c.req, c.req + hdr_end, c.req_len - hdr_end);
        c.req_len -= hdr_end;
    } else {
        c.req_len = 0;
    }
}

void handle_read(Conn& c, const char* root, bool once, bool chrooted) {
    const size_t room = kMaxReqHdr - c.req_len;
    if (!room) {
        c.keep_alive = false;
        prepare_error(c, 431, "Request Header Fields Too Large", "headers too large\n");
        return;
    }
    const ssize_t n = recv(c.sock, c.req + c.req_len, room, MSG_DONTWAIT);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return;
        close_conn(c);
        return;
    }
    if (n == 0) {
        close_conn(c);
        return;
    }
    c.req_len += static_cast<size_t>(n);
    process_buffered_req(c, root, once, chrooted);
}

// Returns true if a full response completed (used by --once).
bool handle_write(Conn& c, bool once) {
    while (c.resp_sent < c.resp_len) {
        const ssize_t s = send(c.sock, c.resp + c.resp_sent, c.resp_len - c.resp_sent, MSG_DONTWAIT);
        if (s < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) return false;
            close_conn(c);
            return false;
        }
        if (s == 0) {
            close_conn(c);
            return false;
        }
        c.resp_sent += static_cast<size_t>(s);
        c.deadline_ms = now_ms() + kWriteTimeoutMs;
    }

    while (c.file_rem > 0 && c.file_fd >= 0) {
        const size_t want = c.file_rem < kIoChunk ? static_cast<size_t>(c.file_rem) : kIoChunk;
        const ssize_t r = pread(c.file_fd, g_io_buf, want, static_cast<off_t>(c.file_off));
        if (r <= 0) {
            // File shrank or I/O error: abort connection so client detects truncated body.
            close_conn(c);
            return false;
        }
        const ssize_t s = send(c.sock, g_io_buf, static_cast<size_t>(r), MSG_DONTWAIT);
        if (s < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) return false;
            close_conn(c);
            return false;
        }
        if (s == 0) {
            close_conn(c);
            return false;
        }
        c.file_off += static_cast<uint64_t>(s);
        c.file_rem -= static_cast<uint64_t>(s);
        c.deadline_ms = now_ms() + kWriteTimeoutMs;
        if (static_cast<size_t>(s) < static_cast<size_t>(r)) return false;
    }

    if (c.file_fd >= 0) {
        close(c.file_fd);
        c.file_fd = -1;
    }
    ++c.reqs;
    if (once || !c.keep_alive) {
        close_conn(c);
        return true;
    }
    c.resp_len = c.resp_sent = 0;
    c.state = Conn::kReadReq;
    c.deadline_ms = now_ms() + kIdleTimeoutMs;
    return true;
}

bool parse_u32_strict(const char* s, uint32_t& out) {
    if (!s || !*s) return false;
    uint64_t v = 0;
    for (const char* p = s; *p; ++p) {
        if (*p < '0' || *p > '9') return false;
        v = v * 10u + static_cast<uint64_t>(*p - '0');
        if (v > 0xFFFFFFFFULL) return false;
    }
    out = static_cast<uint32_t>(v);
    return true;
}

bool drop_privileges(const char* root, bool do_chroot, bool has_uid, bool has_gid, uint32_t uid, uint32_t gid) {
    abi::IoRing& ring = krnl_libc::ring();
    if (do_chroot) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnshare, 0, 0, 0, 0, 0)) != abi::kErrOk) {
            fputs("httpd: unshare failed\n", stderr);
            return false;
        }
        char net_bind[512];
        const size_t rlen = strlen(root);
        const char* pfx = (rlen == 1 && root[0] == '/') ? "" : root;
        const int n = snprintf(net_bind, sizeof(net_bind), "%s/dev/net", pfx);
        if (n <= 0 || static_cast<size_t>(n) >= sizeof(net_bind)) {
            fputs("httpd: chroot path too long\n", stderr);
            return false;
        }
        abi::Sqe bsq = usr::make_sqe(abi::OpCode::kBind, 0, reinterpret_cast<uintptr_t>(net_bind),
                                     static_cast<uint32_t>(n), 0, 0);
        bsq.aux[0] = reinterpret_cast<uintptr_t>("/dev/net");
        bsq.aux[1] = 8;
        if (usr::ring_call(ring, bsq) != abi::kErrOk) {
            fputs("httpd: bind /dev/net into chroot failed\n", stderr);
            return false;
        }
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kRoot, 0, reinterpret_cast<uintptr_t>(root),
                                               static_cast<uint32_t>(rlen), 0, 0)) != abi::kErrOk) {
            fputs("httpd: chroot failed\n", stderr);
            return false;
        }
    }
    if (has_uid || has_gid) {
        const uint32_t target_uid = has_uid ? uid : static_cast<uint32_t>(getuid());
        const uint32_t target_gid = has_gid ? gid : target_uid;
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kGroups, 0, 0, 0, abi::kGroupsSet, 0)) != abi::kErrOk ||
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetUid, target_uid, 0, 0, target_gid, 0)) != abi::kErrOk) {
            fputs("httpd: setuid failed\n", stderr);
            return false;
        }
    }
    return true;
}

void usage() {
    fputs("usage: httpd [port] <docroot> [--once] [--chroot] [--uid UID] [--gid GID]\n", stderr);
}

} // namespace

extern "C" int main(int argc, char** argv) {
    uint16_t port = 8082;
    bool once = false;
    bool do_chroot = false;
    bool has_uid = false;
    bool has_gid = false;
    uint32_t uid = 0, gid = 0;
    const char* root = nullptr;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--once") == 0) {
            once = true;
        } else if (strcmp(argv[i], "--chroot") == 0) {
            do_chroot = true;
        } else if (strcmp(argv[i], "--uid") == 0 && i + 1 < argc) {
            if (!parse_u32_strict(argv[++i], uid)) {
                fputs("httpd: invalid --uid\n", stderr);
                return 2;
            }
            has_uid = true;
        } else if (strcmp(argv[i], "--gid") == 0 && i + 1 < argc) {
            if (!parse_u32_strict(argv[++i], gid)) {
                fputs("httpd: invalid --gid\n", stderr);
                return 2;
            }
            has_gid = true;
        } else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            usage();
            return 0;
        } else if (argv[i][0] == '/') {
            root = argv[i];
        } else if (argv[i][0] == '-') {
            usage();
            return 2;
        } else {
            uint32_t p = 0;
            if (!parse_u32_strict(argv[i], p) || p == 0 || p > 65535) {
                usage();
                return 2;
            }
            port = static_cast<uint16_t>(p);
        }
    }

    if (!root) {
        fputs("httpd: explicit document root directory required\n", stderr);
        usage();
        return 2;
    }

    // Strip trailing slashes from docroot (unless root is "/").
    char root_buf[512];
    const int rn = snprintf(root_buf, sizeof(root_buf), "%s", root);
    if (rn <= 0 || static_cast<size_t>(rn) >= sizeof(root_buf)) {
        fputs("httpd: document root path too long\n", stderr);
        return 2;
    }
    size_t rlen = static_cast<size_t>(rn);
    while (rlen > 1 && root_buf[rlen - 1] == '/') root_buf[--rlen] = '\0';

    struct stat rst{};
    if (stat(root_buf, &rst) != 0 || !S_ISDIR(rst.st_mode)) {
        fprintf(stderr, "httpd: document root '%s' is not a directory\n", root_buf);
        return 1;
    }

    signal(SIGPIPE, SIG_IGN);

    const int ls = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (ls < 0) {
        perror("httpd: socket");
        return 1;
    }
    int one = 1;
    (void)setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    struct sockaddr_in sin{};
    sin.sin_family = AF_INET;
    sin.sin_port = abi::cpu_to_be16(port);
    sin.sin_addr.s_addr = 0;
    if (bind(ls, reinterpret_cast<const struct sockaddr*>(&sin), sizeof(sin)) != 0) {
        perror("httpd: bind");
        close(ls);
        return 1;
    }
    if (listen(ls, 128) != 0) {
        perror("httpd: listen");
        close(ls);
        return 1;
    }

    if (!drop_privileges(root_buf, do_chroot, has_uid, has_gid, uid, gid)) {
        close(ls);
        return 1;
    }
    const char* active_root = do_chroot ? "/" : root_buf;

    pollfd pfds[kMaxConns + 1];
    size_t slot_map[kMaxConns + 1];

    bool done = false;
    while (!done) {
        nfds_t nfds = 0;
        size_t active = 0;
        for (size_t i = 0; i < kMaxConns; ++i) {
            if (g_conns[i].state != Conn::kFree) ++active;
        }
        if (active < kMaxConns) {
            pfds[nfds].fd = ls;
            pfds[nfds].events = POLLIN;
            pfds[nfds].revents = 0;
            slot_map[nfds] = kMaxConns; // sentinel for listener
            ++nfds;
        }
        for (size_t i = 0; i < kMaxConns; ++i) {
            const Conn& c = g_conns[i];
            if (c.state == Conn::kFree) continue;
            pfds[nfds].fd = c.sock;
            pfds[nfds].events = (c.state == Conn::kReadReq) ? POLLIN : POLLOUT;
            pfds[nfds].revents = 0;
            slot_map[nfds] = i;
            ++nfds;
        }

        const int ready = poll(pfds, nfds, 1000);
        const uint64_t now = now_ms();

        if (ready > 0) {
            for (nfds_t i = 0; i < nfds; ++i) {
                const short re = pfds[i].revents;
                if (!re) continue;
                const size_t idx = slot_map[i];
                if (idx == kMaxConns) {
                    // Accept all pending connections up to kMaxConns.
                    for (;;) {
                        size_t free_idx = kMaxConns;
                        for (size_t k = 0; k < kMaxConns; ++k) {
                            if (g_conns[k].state == Conn::kFree) {
                                free_idx = k;
                                break;
                            }
                        }
                        if (free_idx == kMaxConns) break;
                        const int cs = accept4(ls, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
                        if (cs < 0) break;
                        Conn& nc = g_conns[free_idx];
                        nc.state = Conn::kReadReq;
                        nc.sock = cs;
                        nc.file_fd = -1;
                        nc.req_len = 0;
                        nc.resp_len = nc.resp_sent = 0;
                        nc.file_off = nc.file_rem = 0;
                        nc.keep_alive = false;
                        nc.reqs = 0;
                        nc.deadline_ms = now + kReqTimeoutMs;
                        if (once) break;
                    }
                    continue;
                }
                Conn& c = g_conns[idx];
                if (c.state == Conn::kFree) continue;
                if ((re & POLLNVAL) || (re & ~(POLLIN | POLLOUT | POLLHUP))) {
                    close_conn(c);
                    continue;
                }
                if (c.state == Conn::kReadReq && (re & (POLLIN | POLLHUP))) {
                    handle_read(c, active_root, once, do_chroot);
                    while (c.state == Conn::kWriteResp) {
                        if (handle_write(c, once) && once) { done = true; break; }
                        if (c.state == Conn::kReadReq && c.req_len > 0) {
                            process_buffered_req(c, active_root, once, do_chroot);
                        } else {
                            break;
                        }
                    }
                } else if (c.state == Conn::kWriteResp && (re & (POLLOUT | POLLHUP))) {
                    while (c.state == Conn::kWriteResp) {
                        if (handle_write(c, once) && once) { done = true; break; }
                        if (c.state == Conn::kReadReq && c.req_len > 0) {
                            process_buffered_req(c, active_root, once, do_chroot);
                        } else {
                            break;
                        }
                    }
                }
            }
        }

        // Enforce read/write/idle deadlines.
        for (size_t i = 0; i < kMaxConns; ++i) {
            Conn& c = g_conns[i];
            if (c.state != Conn::kFree && now >= c.deadline_ms) {
                close_conn(c);
            }
        }
    }

    for (size_t i = 0; i < kMaxConns; ++i) {
        if (g_conns[i].state != Conn::kFree) close_conn(g_conns[i]);
    }
    close(ls);
    return 0;
}
