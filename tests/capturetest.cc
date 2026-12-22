// Guest regression checks for /dev/net/<interface>/capture on the test-rivr disk.
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/capture.h"
#include "abi/endian.h"
#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

#define CHECK(test) do { if (!(test)) { printf("capturetest line %d: %s\n", __LINE__, #test); return 1; } } while (0)

namespace {

constexpr char kLoop[] = "/dev/net/lo/capture";

bool echo(int fd, uint8_t sequence) {
    uint8_t msg[1408]{127, 0, 0, 1};
    abi::wr_be16(msg + 4, 9000); // net-srv's UDP loopback echo port
    abi::wr_be16(msg + 6, sizeof(msg) - 8);
    msg[8] = sequence;
    uint8_t reply[sizeof(msg)];
    return write(fd, msg, sizeof(msg)) == sizeof(msg) && read(fd, reply, sizeof(reply)) == sizeof(reply) &&
           !memcmp(msg, reply, sizeof(msg));
}

bool next(int fd, abi::CaptureHeader& h, uint8_t* data, size_t size) {
    // Read across a split header even when several packets are queued.
    return read(fd, &h, 3) == 3 && read(fd, reinterpret_cast<uint8_t*>(&h) + 3, sizeof(h) - 3) == sizeof(h) - 3 &&
           h.version == 1 && h.timestamp_us && h.captured <= h.original && h.captured <= size &&
           read(fd, data, h.captured) == static_cast<ssize_t>(h.captured);
}

}

extern "C" int main(int argc, char** argv) {
    if (argc == 2 && !strcmp(argv[1], "--isolated")) {
        constexpr char ctl[] = "/dev/ether0/ctl";
        abi::IoRing ring;
        usr::ring_init(ring);
        const int fd = open(ctl, O_WRONLY);
        CHECK(fd >= 0);
        CHECK(usr::p9_open(ring, ctl, abi::kOpenWrite) == abi::kErrBusy);
        CHECK(write(fd, "promisc on!", 11) < 0 && errno == EINVAL);
        CHECK(write(fd, "promisc on\n", 11) == 11);
        CHECK(write(fd, "promisc off", 11) == 11);
        CHECK(write(fd, "promisc on", 10) == 10);
        CHECK(usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetUid, 1000, 0, 0, 1000, 0)) == 0);
        CHECK(usr::p9_open(ring, ctl, abi::kOpenWrite) == abi::kErrPerm);
        CHECK(write(fd, "promisc off", 11) < 0);
        const int data = open("/dev/ether0/data", O_RDONLY);
        char byte;
        CHECK(data >= 0 && read(data, &byte, 1) < 0);
        close(data);
        // Leave the filter enabled and the descriptor open to exercise exit cleanup.
        printf("Isolated control passed\n");
        return 0;
    }

    const int slow = open(kLoop, O_RDONLY | O_NONBLOCK);
    const int fast = open(kLoop, O_RDWR | O_NONBLOCK);
    const int udp = open("/dev/net/udp/datagram", O_RDWR);
    CHECK(slow >= 0 && fast >= 0 && udp >= 0);
    uint8_t data[2048];
    abi::CaptureHeader h{};
    pollfd p{fast, POLLIN, 0};
    CHECK(poll(&p, 1, 0) == 0);
    CHECK(read(fast, data, 1) == -1 && errno == EAGAIN);
    CHECK(write(fast, "snaplen 0", 9) < 0 && write(fast, "snaplen 65536", 13) < 0);
    CHECK(write(fast, "snaplen 29", 10) == 10);
    CHECK(write(fast, "promisc on", 10) < 0 && errno == ENOSYS);
    CHECK(write(fast, "promisc off", 11) == 11);

    // Leave one reader behind until its queue overflows. The other and UDP must keep working.
    uint64_t last = 0;
    for (unsigned i = 0; i < 50; ++i) {
        CHECK(echo(udp, i));
        CHECK(poll(&p, 1, 1000) == 1 && (p.revents & POLLIN));
        for (unsigned j = 0; j < 2; ++j) {
            CHECK(next(fast, h, data, sizeof(data)));
            CHECK(h.timestamp_us >= last && !h.dropped && h.captured == 29 && h.original == 1428);
            CHECK(h.link == abi::CaptureLink::kRawIp && h.direction == abi::CaptureDirection::kLoopback);
            CHECK(data[0] == 0x45 && data[9] == 17 && data[28] == i && abi::rd_be16(data + (j ? 20 : 22)) == 9000);
            last = h.timestamp_us;
        }
        CHECK(poll(&p, 1, 0) == 0);
    }
    close(fast);
    unsigned queued = 0;
    while (next(slow, h, data, sizeof(data))) {
        CHECK(!h.dropped && h.captured == 1428 && data[28] == queued / 2);
        ++queued;
    }
    CHECK(queued && queued < 100 && errno == EAGAIN);
    CHECK(echo(udp, 50)); // wrap the ring and report the intervening losses
    CHECK(next(slow, h, data, sizeof(data)) && h.dropped == 100 - queued && data[28] == 50);
    close(slow);
    close(udp);

    const int eth = open("/dev/net/eth0/capture", O_RDWR | O_NONBLOCK);
    CHECK(eth >= 0);
    CHECK(write(eth, "promisc", 7) < 0 && errno == EINVAL);
    CHECK(write(eth, "promisc on off", 14) < 0 && errno == EINVAL);
    if (write(eth, "promisc on", 10) == 10) {
        CHECK(write(eth, "promisc on", 10) == 10);
        CHECK(write(eth, "promisc off", 11) == 11);
        CHECK(write(eth, "promisc off", 11) == 11);
        const int status = open("/dev/net/eth0/status", O_RDONLY);
        CHECK(status >= 0);
        const ssize_t n = read(status, data, sizeof(data) - 1);
        CHECK(n > 0);
        data[n] = 0;
        CHECK(!strstr(reinterpret_cast<char*>(data), "promisc"));
        close(status);
    } else {
        CHECK(errno == ENOSYS);
    }
    const int ping = open("/dev/net/ping", O_WRONLY);
    CHECK(ping >= 0 && write(ping, "10.0.2.2", 8) == 8);
    bool tx = false, rx = false;
    while (!rx && next(eth, h, data, sizeof(data))) {
        CHECK(h.link == abi::CaptureLink::kEthernet && h.captured == h.original);
        if (h.captured < 42 || abi::rd_be16(data + 12) != 0x0800 || data[23] != 1) continue;
        if (data[34] == 8 && h.direction == abi::CaptureDirection::kTx) tx = true;
        if (data[34] == 0 && h.direction == abi::CaptureDirection::kRx) rx = true;
    }
    CHECK(tx && rx);
    close(eth);
    close(ping);

    abi::IoRing ring;
    usr::ring_init(ring);
    CHECK(usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetUid, 1000, 0, 0, 1000, 0)) == 0);
    CHECK(usr::p9_open(ring, kLoop, abi::kOpenRead) == abi::kErrPerm);
    printf("Packet capture passed\n");
    return 0;
}
