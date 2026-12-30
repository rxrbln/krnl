// Native /net packet viewer and classic PCAP reader/writer.
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/capture.h"
#include "abi/endian.h"
#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/getopt.h"
#include "libc/poll.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace {

using abi::CaptureLink;
using abi::rd_be16;
using abi::rd_be32;

constexpr unsigned kIp = 0x0800, kIp6 = 0x86dd, kArp = 0x0806;
constexpr unsigned kIcmp = 1, kTcp = 6, kUdp = 17, kIcmp6 = 58;
constexpr uint32_t kMaxPacket = 262144; // also accept files made with a larger snapshot than /net
volatile sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

template <typename T> bool number(const char* s, unsigned long max, T& result) {
    if (*s < '0' || *s > '9') return false;
    char* end;
    errno = 0;
    const unsigned long value = strtoul(s, &end, 10);
    if (errno || *end || value > max) return false;
    result = static_cast<T>(value);
    return true;
}

struct Packet {
    unsigned type = 0, proto = 0, link_len = 0;
    const uint8_t *src = nullptr, *dst = nullptr, *transport = nullptr;
    unsigned size = 0, declared = 0; // captured and declared transport bytes
    bool fragment = false;
    bool ports() const { return (proto == kTcp || proto == kUdp) && size >= 4; }

    void parse(CaptureLink link, const uint8_t* p, unsigned n) {
        if (link == CaptureLink::kEthernet) {
            if (n < 14) return;
            type = rd_be16(p + 12);
            link_len = 14;
            while ((type == 0x8100 || type == 0x88a8) && n - link_len >= 4) {
                type = rd_be16(p + link_len + 2);
                link_len += 4;
            }
            p += link_len;
            n -= link_len;
        } else if (n) {
            type = p[0] >> 4 == 4 ? kIp : p[0] >> 4 == 6 ? kIp6 : 0;
        }
        unsigned at, total;
        if (type == kIp) {
            if (n < 20 || p[0] >> 4 != 4) return;
            at = (p[0] & 15u) * 4;
            total = rd_be16(p + 2);
            if (at < 20 || at > total) return;
            if (n > total) n = total;
            src = p + 12;
            dst = p + 16;
            proto = p[9];
            fragment = (rd_be16(p + 6) & 0x1fff) != 0;
        } else if (type == kIp6) {
            if (n < 40 || p[0] >> 4 != 6) return;
            total = 40 + rd_be16(p + 4);
            if (n > total) n = total;
            src = p + 8;
            dst = p + 24;
            proto = p[6];
            at = 40;
            while (proto == 0 || proto == 43 || proto == 60 || proto == 44 || proto == 51) {
                if (n - at < 8) return;
                const unsigned len = proto == 44 ? 8 : proto == 51 ? (p[at + 1] + 2) * 4 : (p[at + 1] + 1) * 8;
                if (len > n - at) return;
                fragment = proto == 44 && (rd_be16(p + at + 2) & 0xfff8);
                proto = p[at];
                at += len;
                if (fragment) break;
            }
        } else return;
        // Non-initial fragments do not begin with transport headers.
        if (fragment || at > n) return;
        transport = p + at;
        size = n - at;
        declared = total - at;
    }
};

struct Filter {
    unsigned type = 0, proto = 0, port = 0;
    enum Side { kNone, kEither, kSrc, kDst } side = kNone;

    bool parse(int count, char** args) {
        // Quoted expressions and separate shell arguments have the same grammar.
        char* argv[7];
        int argc = 0;
        for (int j = 0; j < count; ++j) {
            char* state = nullptr;
            for (char* s = strtok_r(args[j], " \t", &state); s; s = strtok_r(nullptr, " \t", &state)) {
                if (argc == 7) return false;
                argv[argc++] = s;
            }
        }
        int i = 0;
        auto take = [&](const char* s) {
            if (i == argc || strcmp(argv[i], s)) return false;
            ++i;
            return true;
        };
        if (take("ip")) type = kIp;
        else if (take("ip6")) type = kIp6;
        else if (take("arp")) type = kArp;
        if (type && take("and") && i == argc) return false;
        if (take("tcp")) proto = kTcp;
        else if (take("udp")) proto = kUdp;
        else if (take("icmp")) proto = kIcmp;
        else if (take("icmp6")) proto = kIcmp6;
        if ((type == kArp && proto) || (type == kIp && proto == kIcmp6) || (type == kIp6 && proto == kIcmp)) return false;
        if (i == argc) return true;
        if (type == kArp || proto == kIcmp || proto == kIcmp6) return false;
        if (proto) take("and");
        side = take("src") ? kSrc : take("dst") ? kDst : kEither;
        return take("port") && i + 1 == argc && number(argv[i], 65535, port);
    }

    bool matches(const Packet& p) const {
        if ((type && p.type != type) || (proto && p.proto != proto)) return false;
        if ((proto == kIcmp && p.type != kIp) || (proto == kIcmp6 && p.type != kIp6)) return false;
        return side == kNone || (p.ports() && ((side != kDst && rd_be16(p.transport) == port) ||
                                                (side != kSrc && rd_be16(p.transport + 2) == port)));
    }
};

// Format each summary as a single write to the console.
struct Line {
    char buf[1024];
    size_t used = 0;

    void add(const char* fmt, ...) {
        va_list ap;
        va_start(ap, fmt);
        const int n = vsnprintf(buf + used, sizeof(buf) - used, fmt, ap);
        va_end(ap);
        if (n > 0) used += static_cast<size_t>(n) < sizeof(buf) - used ? n : sizeof(buf) - used - 1;
    }

    void mac(const uint8_t* p) {
        add("%02x:%02x:%02x:%02x:%02x:%02x", p[0], p[1], p[2], p[3], p[4], p[5]);
    }

    void address(const uint8_t* p, bool v6 = false) {
        if (!v6) return add("%u.%u.%u.%u", p[0], p[1], p[2], p[3]);
        unsigned start = 8, longest = 1, run = 0;
        for (unsigned i = 0; i < 8; ++i) {
            run = rd_be16(p + 2 * i) ? 0 : run + 1;
            if (run > longest) start = i + 1 - run, longest = run;
        }
        for (unsigned i = 0; i < 8;) {
            if (i == start) {
                add("::");
                i += longest;
            } else {
                if (i && i != start + longest) add(":");
                add("%x", rd_be16(p + 2 * i++));
            }
        }
    }

    void arp(const uint8_t* p, unsigned n) {
        add("ARP");
        if (n < 28) return add(" [|arp]");
        if (rd_be16(p) != 1 || rd_be16(p + 2) != kIp || p[4] != 6 || p[5] != 4) return;
        if (rd_be16(p + 6) == 1) {
            add(", Request who-has ");
            address(p + 24);
            add(" tell ");
            address(p + 14);
        } else if (rd_be16(p + 6) == 2) {
            add(", Reply ");
            address(p + 14);
            add(" is-at ");
            mac(p + 8);
        } else add(", op %u", rd_be16(p + 6));
    }

    void dns(const uint8_t* p, unsigned n) {
        if (n < 12) return add(" [|dns]");
        add(", DNS %u", rd_be16(p));
        if (p[2] & 0x80) add(" reply rcode %u answers %u", p[3] & 15, rd_be16(p + 6));
        else add(" query");
        if (!rd_be16(p + 4)) return;
        // Only the first question. Never follow compression pointers or emit terminal controls.
        add(" ");
        unsigned i = 12;
        while (i < n && p[i]) {
            const unsigned len = p[i++];
            if (len > 63 || len > n - i || i + len > 267) return add("[|dns]");
            for (unsigned j = 0; j < len; ++j) {
                const uint8_t c = p[i++];
                add("%c", c > 32 && c < 127 ? c : '?');
            }
            add(".");
        }
        if (n - i < 5) return add("[|dns]");
        const unsigned type = rd_be16(p + i + 1);
        if (type == 1 || type == 28) add(type == 1 ? " A" : " AAAA");
        else add(" type %u", type);
    }

    void ip(const Packet& pkt) {
        const bool v6 = pkt.type == kIp6;
        if (!pkt.src) return add(v6 ? "[|ip6]" : "[|ip]");
        const uint8_t* p = pkt.transport;
        const unsigned n = pkt.size;
        add(v6 ? "IP6 " : "IP ");
        address(pkt.src, v6);
        if (pkt.ports()) add(".%u", rd_be16(p));
        add(" > ");
        address(pkt.dst, v6);
        if (pkt.ports()) add(".%u", rd_be16(p + 2));
        if (pkt.fragment) return add(": fragment, proto %u", pkt.proto);
        if (!p) return add(" [|ip]");
        if (pkt.proto == kTcp) {
            if (n < 20) return add(": [|tcp]");
            const unsigned hdr = (p[12] >> 4) * 4;
            if (hdr < 20 || hdr > n) return add(": [|tcp]");
            add(": TCP Flags [");
            for (unsigned i = 0; i < 8; ++i) if (p[13] & (1u << i)) add("%c", "FSRP.UEW"[i]);
            add("], seq %u", rd_be32(p + 4));
            if (p[13] & 16) add(", ack %u", rd_be32(p + 8));
            add(", win %u, length %u", rd_be16(p + 14), pkt.declared - hdr);
        } else if (pkt.proto == kUdp) {
            if (n < 8 || rd_be16(p + 4) < 8) return add(": [|udp]");
            const unsigned len = rd_be16(p + 4);
            add(": UDP, length %u", len - 8);
            if (rd_be16(p) == 53 || rd_be16(p + 2) == 53) dns(p + 8, (n < len ? n : len) - 8);
        } else if (pkt.proto == (v6 ? kIcmp6 : kIcmp)) {
            if (n < 4) return add(": [|icmp]");
            add(v6 ? ": ICMP6" : ": ICMP");
            const bool request = p[0] == (v6 ? 128 : 8);
            if (request || p[0] == (v6 ? 129 : 0)) {
                add(" echo %s", request ? "request" : "reply");
                if (n >= 8) add(", id %u, seq %u", rd_be16(p + 4), rd_be16(p + 6));
            } else add(" type %u, code %u", p[0], p[1]);
        } else add(": proto %u, length %u", pkt.proto, n);
    }
};

void dump_hex(const uint8_t* p, unsigned n) {
    constexpr char digits[] = "0123456789abcdef";
    for (unsigned i = 0; i < n; i += 16) {
        char hex[49], ascii[17];
        unsigned j = 0;
        for (; j < 16 && j < n - i; ++j) {
            const uint8_t c = p[i + j];
            hex[3 * j] = digits[c >> 4];
            hex[3 * j + 1] = digits[c & 15];
            hex[3 * j + 2] = ' ';
            ascii[j] = c >= 32 && c < 127 ? c : '.';
        }
        hex[3 * j] = ascii[j] = 0;
        printf("  0x%04x  %-48s  %s\n", i, hex, ascii);
    }
}

struct Record {
    uint32_t sec, usec, captured, original;
};

struct Input {
    int fd = -1;
    bool live = false, big = false, nano = false;
    CaptureLink link = CaptureLink::kEthernet;
    uint32_t snap = 65535, dropped = 0;
    uint64_t epoch = 0;
    uint8_t buf[4096];
    size_t at = 0, end = 0;

    // Both headers and bodies can cross read boundaries. EOF between records is clean.
    int exact(void* dst, size_t len) {
        size_t done = 0;
        while (done < len) {
            if (stopped) return 0;
            if (at == end) {
                const ssize_t r = read(fd, buf, sizeof(buf));
                if (!r) return done ? -1 : 0;
                if (r < 0) {
                    if (errno == EINTR) continue;
                    if (errno != EAGAIN) return -1;
                    pollfd wait{fd, POLLIN, 0};
                    if (poll(&wait, 1, 250) < 0 && errno != EINTR) return -1;
                    continue;
                }
                at = 0;
                end = static_cast<size_t>(r);
            }
            const size_t take = end - at < len - done ? end - at : len - done;
            memcpy(static_cast<uint8_t*>(dst) + done, buf + at, take);
            done += take;
            at += take;
        }
        return 1;
    }

    uint32_t word(const uint8_t* p) const { return big ? rd_be32(p) : abi::rd_le32(p); }

    bool file_header() {
        uint8_t h[24];
        if (exact(h, sizeof(h)) != 1) return false;
        const uint32_t magic = abi::rd_le32(h);
        big = magic == 0xd4c3b2a1 || magic == 0x4d3cb2a1;
        nano = word(h) == 0xa1b23c4d;
        if (!nano && word(h) != 0xa1b2c3d4) return false;
        if (word(h + 4) != (big ? 0x00020004u : 0x00040002u)) return false;
        snap = word(h + 16);
        const unsigned type = word(h + 20) & 0xffff;
        if (!snap || (type != 1 && type != 101)) return false;
        link = static_cast<CaptureLink>(type);
        return true;
    }

    bool start(const char* name, bool promisc) {
        char path[64];
        if (!*name || strchr(name, '/') || snprintf(path, sizeof(path), "/dev/net/%s/capture", name) >= 64) return false;
        fd = open(path, O_RDWR | O_NONBLOCK);
        if (fd < 0) return false;
        live = true;
        if (!strcmp(name, "lo") || !strncmp(name, "wg", 2) || !strncmp(name, "tun", 3) || !strncmp(name, "wwan", 4)) link = CaptureLink::kRawIp;
        char cmd[32];
        const int len = snprintf(cmd, sizeof(cmd), "snaplen %u", snap);
        if (write(fd, cmd, len) != len) return false;
        if (promisc && link == CaptureLink::kEthernet && write(fd, "promisc on", 10) != 10) {
            if (errno != ENOSYS) return false;
            fprintf(stderr, "tcpdump: %s does not support promiscuous mode; continuing normally\n", name);
        }
        timespec wall{}, mono{};
        if (clock_gettime(CLOCK_REALTIME, &wall) || clock_gettime(CLOCK_MONOTONIC, &mono)) return false;
        const int64_t offset = (wall.tv_sec - mono.tv_sec) * 1000000 + (wall.tv_nsec - mono.tv_nsec) / 1000;
        if (offset > 0) epoch = static_cast<uint64_t>(offset);
        return true;
    }

    int next(Record& r, uint8_t* data) {
        if (live) {
            abi::CaptureHeader h;
            const int rc = exact(&h, sizeof(h));
            if (rc != 1) return rc;
            if (h.version != 1 || h.link != link || h.captured > 65535 || h.captured > h.original) return -1;
            const uint64_t ts = epoch + h.timestamp_us;
            r.sec = static_cast<uint32_t>(ts / 1000000u);
            r.usec = static_cast<uint32_t>(ts % 1000000u);
            r.original = h.original;
            r.captured = h.captured;
            dropped = h.dropped;
        } else {
            uint8_t h[16];
            const int rc = exact(h, sizeof(h));
            if (rc != 1) return rc;
            r = {word(h), word(h + 4), word(h + 8), word(h + 12)};
            if (nano) r.usec /= 1000;
            if (r.usec >= 1000000 || r.captured > r.original || r.captured > snap || r.captured > kMaxPacket) return -1;
        }
        if (exact(data, r.captured) != 1) return stopped ? 0 : -1;
        // A live packet may have queued between open and the snaplen command.
        if (r.captured > snap) r.captured = snap;
        return 1;
    }
};

bool send_all(int fd, const uint8_t* p, size_t n) {
    while (n) {
        const ssize_t w = write(fd, p, n);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) return false;
        n -= w;
        p += w;
    }
    return true;
}

int create_output(const char* path) {
    if (!strcmp(path, "-")) return STDOUT_FILENO;
    // libc open() currently ignores its mode argument. Set creation permissions through the file ABI.
    abi::IoRing ring;
    usr::ring_init(ring);
    return usr::p9_open(ring, path, abi::kOpenWrite | abi::kOpenCreate | abi::kOpenTrunc |
                                   abi::kCreateMode | (0600u << abi::kCreateModeShift));
}

bool write_header(int fd, const Input& in) {
    uint8_t h[24]{};
    abi::wr_le32(h, 0xa1b2c3d4);
    abi::wr_le16(h + 4, 2);
    abi::wr_le16(h + 6, 4);
    abi::wr_le32(h + 16, in.snap);
    abi::wr_le32(h + 20, static_cast<uint32_t>(in.link));
    return send_all(fd, h, sizeof(h));
}

void display(const Record& r, const uint8_t* data, const Packet& pkt, bool ethernet, bool hex) {
    Line line;
    const unsigned t = r.sec % 86400;
    line.add("%02u:%02u:%02u.%06u ", t / 3600, t / 60 % 60, t % 60, r.usec);
    if (ethernet && pkt.link_len) {
        line.mac(data + 6);
        line.add(" > ");
        line.mac(data);
        line.add(", ethertype 0x%04x, length %u: ", pkt.type, r.original);
    }
    if (pkt.type == kArp) line.arp(data + pkt.link_len, r.captured - pkt.link_len);
    else if (pkt.type == kIp || pkt.type == kIp6) line.ip(pkt);
    else if (!pkt.type) line.add("[|link]");
    else line.add("ethertype 0x%04x, length %u", pkt.type, r.original);
    if (r.captured < r.original) line.add(" [captured %u of %u]", r.captured, r.original);
    printf("%s\n", line.buf);
    if (hex) dump_hex(data + pkt.link_len, r.captured - pkt.link_len);
}

int usage(int rc) {
    fputs("usage: tcpdump [-nepX] [-c count] [-i interface] [-s bytes] [-w file] [filter]\n"
          "       tcpdump [-neX] [-c count] -r file [filter]\n"
          "filter: [ip|ip6] [tcp|udp|icmp|icmp6] [[src|dst] port N]  or  arp\n"
          "Default interface: eth0. Use -p for normal reception. Addresses and ports are numeric (-n, -nn).\n"
          "-e shows Ethernet headers, -X shows hex and ASCII. Use - for PCAP stdin or stdout.\n",
          rc ? stderr : stdout);
    return rc;
}

int fail(const char* message) {
    fprintf(stderr, "tcpdump: %s\n", message);
    return 1;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    const char *name = nullptr, *input = nullptr, *output = nullptr;
    unsigned limit = 0;
    bool hex = false, ethernet = false, snap_set = false, promisc = true;
    Input in;
    for (int opt; (opt = getopt(argc, argv, "c:ehi:npr:s:w:X")) != -1;) {
        switch (opt) {
        case 'c':
            if (!number(optarg, UINT32_MAX, limit) || !limit) return usage(1);
            break;
        case 'e': ethernet = true; break;
        case 'h': return usage(0);
        case 'i': name = optarg; break;
        case 'n': break; // numeric by default, including -nn
        case 'p': promisc = false; break;
        case 'r': input = optarg; break;
        case 's':
            if (!number(optarg, 65535, in.snap)) return usage(1);
            if (!in.snap) in.snap = 65535;
            snap_set = true;
            break;
        case 'w': output = optarg; break;
        case 'X': hex = true; break;
        default: return usage(1);
        }
    }
    if (input && (name || output || snap_set)) return usage(1);
    Filter filter;
    if (!filter.parse(argc - optind, argv + optind)) return usage(1);
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    if (input) {
        in.fd = !strcmp(input, "-") ? STDIN_FILENO : open(input, O_RDONLY);
        if (in.fd < 0) return fail("cannot open input file");
        if (!in.file_header()) return fail("invalid or unsupported PCAP header");
    } else {
        if (!name) name = "eth0";
        if (!in.start(name, promisc)) return fail("cannot open capture (check interface and root access)");
    }

    // Leave room in front of the payload for a PCAP record header.
    auto* buf = static_cast<uint8_t*>(malloc(16 + (in.live ? 65535 : kMaxPacket)));
    if (!buf) return fail("out of memory");
    uint8_t* data = buf + 16;
    int out = -1;
    if (output) {
        out = create_output(output);
        if (out < 0 || !write_header(out, in)) return fail("cannot write PCAP header");
    }
    if (in.live) fprintf(stderr, "tcpdump: listening on %s, snapshot length %u bytes\n", name, in.snap);
    unsigned count = 0;
    int rc = 0;
    while (!stopped && (!limit || count < limit)) {
        Record r;
        const int status = in.next(r, data);
        if (!status) break;
        if (status < 0) return fail("invalid, truncated or unreadable packet record");
        Packet pkt;
        pkt.parse(in.link, data, r.captured);
        if (!filter.matches(pkt)) continue;
        if (out >= 0) {
            abi::wr_le32(buf, r.sec);
            abi::wr_le32(buf + 4, r.usec);
            abi::wr_le32(buf + 8, r.captured);
            abi::wr_le32(buf + 12, r.original);
            if (!send_all(out, buf, 16 + r.captured)) return fail("cannot write packet");
        } else {
            display(r, data, pkt, ethernet, hex);
            if (ferror(stdout)) return fail("cannot write output");
        }
        ++count;
    }
    if (out >= 0 && close(out)) rc = fail("cannot close PCAP file");
    close(in.fd);
    free(buf);
    if (in.live) fprintf(stderr, "%u packets captured, %u dropped by capture queue\n", count, in.dropped);
    return rc;
}
