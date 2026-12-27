// Read-only system information commands formerly provided by the C++ shell.
// SPDX-License-Identifier: GPL-2.0-only

#include "common/accounts.h"
#include "common/ring_client.h"
#include "libc/fcntl.h"
#include "libc/stdlib.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include <stdint.h>

static int whoami(abi::IoRing& ring, uint32_t uid) {
    usr::Accounts accounts;
    usr::Account a;
    if (accounts.load(ring) && accounts.by_uid(uid, a)) return puts(a.name) < 0;
    return puts(uid == 0 ? "root" : "unknown") < 0;
}

static int id(abi::IoRing& ring, uint32_t uid, uint32_t gid) {
    usr::Accounts accounts;
    usr::Account a;
    (void)accounts.load(ring);
    auto name = [](const char* s) { if (s) printf("(%s)", s); };
    printf("uid=%u", uid);
    if (accounts.by_uid(uid, a)) name(a.name);
    printf(" gid=%u", gid);
    name(accounts.group_name(gid));
    const int n = getgroups(0, nullptr);
    usr::Vec<gid_t> groups;
    if (n > 0 && groups.resize(static_cast<size_t>(n)) && getgroups(n, groups.data()) == n) {
        for (const gid_t& g : groups) {
            printf(&g == groups.begin() ? " groups=%u" : ",%u", static_cast<unsigned>(g));
            name(accounts.group_name(g));
        }
    }
    return puts("") < 0;
}

extern "C" int main(int argc, char** argv) {
    if (!argc) return 1;
    const char* slash = strrchr(argv[0], '/');
    const char* name = slash ? slash + 1 : argv[0];
    const bool status = !strcmp(name, "svc") && argc == 2 && !strcmp(argv[1], "status");
    if (!status && argc != 1) {
        fprintf(stderr, "usage: %s\n", name);
        return 1;
    }
    if (!strcmp(name, "id") || !strcmp(name, "whoami")) {
        abi::IoRing ring;
        usr::ring_init(ring);
        const uint32_t ids = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetUid, 0xffffffffu, 0, 0, 0, 1));
        if (!strcmp(name, "whoami")) return whoami(ring, ids & 0xffffu);
        return id(ring, ids & 0xffffu, ids >> 16);
    }
    const char* path = nullptr;
    if (!strcmp(name, "mounts")) path = "/proc/mounts";
    if (!strcmp(name, "free")) path = "/proc/meminfo";
    if (!strcmp(name, "svc")) path = status ? "/proc/services" : "/proc/svc";
    if (!strcmp(name, "lsdrv")) path = "/dev/drivers";
    const bool ticks = !strcmp(name, "ticks");
    if (ticks) path = "/dev/ticks";
    if (!path) return 1;
    const int fd = open(path, O_RDONLY);
    if (fd < 0) {
        perror(path);
        return 1;
    }
    if (ticks) {
        uint64_t value;
        const ssize_t n = read(fd, &value, sizeof(value));
        close(fd);
        if (n != sizeof(value)) {
            fprintf(stderr, "ticks: cannot read clock\n");
            return 1;
        }
        return printf("%llu\n", static_cast<unsigned long long>(value)) < 0;
    }
    bool newline = true;
    char buf[4096];
    for (;;) {
        const ssize_t n = read(fd, buf, sizeof(buf));
        if (n <= 0) {
            if (n < 0) perror(path);
            close(fd);
            return n < 0 || (!newline && write(1, "\n", 1) != 1);
        }
        newline = buf[n - 1] == '\n';
        for (ssize_t pos = 0; pos < n;) {
            const ssize_t written = write(1, buf + pos, n - pos);
            if (written <= 0) {
                perror(name);
                close(fd);
                return 1;
            }
            pos += written;
        }
    }
}
