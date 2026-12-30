// Minimal TCP/UDP netcat utility over /net/*
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

bool has_suffix(const char* buf, size_t len, const char* sfx) {
    const size_t sl = strlen(sfx);
    return len >= sl && memcmp(buf + len - sl, sfx, sl) == 0;
}

} // namespace

// Standalone netcat utility (/net/tcp/clone -> listen streaming).
extern "C" int main(int argc, char** argv) {
    const char* port_s = nullptr;
    if (argc >= 2 && strcmp(argv[0], "-l") == 0) {
        port_s = argv[1];
    } else if (argc >= 3 && strcmp(argv[1], "-l") == 0) {
        port_s = argv[2];
    }
    if (!port_s) return 0;

    const int lclone = open("/dev/net/tcp/clone", O_RDONLY);
    if (lclone < 0) return 1;

    char cid[16]{};
    read(lclone, cid, sizeof(cid) - 1);

    char ctl_path[32], lis_path[32], acmd[32];
    snprintf(ctl_path, sizeof(ctl_path), "/dev/net/tcp/%s/ctl", cid);
    snprintf(lis_path, sizeof(lis_path), "/dev/net/tcp/%s/listen", cid);
    const int alen = snprintf(acmd, sizeof(acmd), "announce %s", port_s);

    const int lctl = open(ctl_path, O_RDWR);
    if (lctl >= 0 && alen > 0) {
        const size_t wlen = static_cast<size_t>(alen) < sizeof(acmd) ? static_cast<size_t>(alen) : sizeof(acmd) - 1u;
        write(lctl, acmd, wlen);
    }

    const int llis = open(lis_path, O_RDONLY);
    char acc_id[16]{};
    for (uint32_t tries = 0; tries < 500 && acc_id[0] == '\0'; ++tries) {
        read(llis, acc_id, sizeof(acc_id) - 1);
        if (acc_id[0] == '\0') usleep(5000);
    }

    int exit_code = 2;
    if (acc_id[0] != '\0') {
        char data_path[32], actl_path[32];
        snprintf(data_path, sizeof(data_path), "/dev/net/tcp/%s/data", acc_id);
        snprintf(actl_path, sizeof(actl_path), "/dev/net/tcp/%s/ctl", acc_id);

        const int adata = open(data_path, O_RDWR), actl = open(actl_path, O_RDWR);

        char stream[256]{};
        size_t slen = 0;
        for (uint32_t tries = 0; tries < 500 && !has_suffix(stream, slen, "END"); ++tries) {
            char chunk[128]{};
            const ssize_t rn = read(adata, chunk, sizeof(chunk) - 1);
            if (rn > 0) {
                for (ssize_t i = 0; i < rn && slen + 1 < sizeof(stream); ++i) stream[slen++] = chunk[i];
                stream[slen] = '\0';
            } else {
                usleep(5000);
            }
        }
        if (has_suffix(stream, slen, "END")) {
            char reply[300];
            const int rlen = snprintf(reply, sizeof(reply), "NC-OK:%s", stream);
            if (rlen > 0) {
                const size_t wlen = static_cast<size_t>(rlen) < sizeof(reply) ? static_cast<size_t>(rlen) : sizeof(reply) - 1u;
                write(adata, reply, wlen);
            }
            for (int y = 0; y < 10; ++y) usleep(0);
            exit_code = 0;
        }
        if (actl >= 0) {
            write(actl, "close", 5);
            close(actl);
        }
        if (adata >= 0) close(adata);
    }

    if (lctl >= 0) {
        write(lctl, "close", 5);
        close(lctl);
    }
    if (llis >= 0) close(llis);
    close(lclone);
    return exit_code;
}
