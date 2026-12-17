// Descriptors of a server that ended, and the order in which a server gets the requests to its files
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/ready_files.h"
#include "common/ring_client.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/sys/wait.h"
#include "libc/unistd.h"

namespace usr { abi::IoRing* heap_ring(); }

namespace {

// Answers every read with its letter and the fid; fids count from 1. Ends at the request of its parent, which may not
// kill a server.
[[noreturn]] void serve(const char* path, uint32_t flags, char letter) {
    abi::IoRing& ring = *usr::heap_ring();
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(path),
                                                          static_cast<uint32_t>(strlen(path)), flags, 1));
    if (ep < 0) _exit(1);
    for (uint32_t fids = 0;;) {
        abi::IpcMsg msg;
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv, static_cast<uint32_t>(ep),
                                               reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 2)) <= 0) continue;
        int32_t status = abi::kErrInval;
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            status = static_cast<int32_t>(++fids);
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead) && msg.len >= 2) {
            if (char* at = usr::map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len)) {
                at[msg.shm_offset] = letter, at[msg.shm_offset + 1] = static_cast<char>('0' + msg.fid);
                status = 2;
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            continue;
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            _exit(0);
        }
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(status), 3));
    }
}

// Reads of either path answer with the letter written last to the other one; 'x' ends the server. The sleep lets
// requests to both gather.
[[noreturn]] void serve_pair(const char* const (&paths)[2]) {
    abi::IoRing& ring = *usr::heap_ring();
    int32_t ep[2];
    for (int i = 0; i < 2; ++i) {
        ep[i] = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(paths[i]),
                                                   static_cast<uint32_t>(strlen(paths[i])), 0, 1));
        if (ep[i] < 0) _exit(1);
    }
    for (char written[2] = {'-', '-'};;) {
        abi::IpcMsg msg;
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg),
                                               sizeof(msg), 0, 2)) <= 0) continue;
        const int at = static_cast<int32_t>(usr::msg_endpoint(msg)) == ep[1];
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) continue;
        int32_t status = abi::kErrInval;
        if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite) && msg.shm_id == 0) {
            if (msg.data[0] == 'x') _exit(0);
            written[at] = msg.data[0], status = 1;
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead) && msg.len >= 2) {
            if (char* to = usr::map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len)) {
                to[msg.shm_offset] = written[!at], to[msg.shm_offset + 1] = static_cast<char>('0' + at), status = 2;
            }
        }
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(status), 3));
        usr::sleep_ms(ring, 50);
    }
}

int32_t open_file(const char* path, uint32_t flags = abi::kOpenRead) {
    abi::IoRing& ring = *usr::heap_ring();
    int32_t fd = -1;
    for (int i = 0; i < 200 && fd < 0; ++i) {
        if (i) usr::sleep_ms(ring, 10);
        fd = usr::p9_open(ring, path, flags);
    }
    return fd;
}

struct Server {
    const char* path;
    pid_t pid;
    Server(const char* p, uint32_t flags, char letter) : path(p), pid(fork()) {
        if (pid == 0) serve(path, flags, letter);
    }
    void end() const {
        const int fd = open_file(path, abi::kOpenWrite);
        int st;
        if (fd >= 0 && write(fd, "x", 1) < 0) waitpid(pid, &st, 0);
        close(fd);
    }
};

struct Reader {
    abi::IoRing& ring = *usr::heap_ring();
    uint32_t shm = static_cast<uint32_t>(usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096, 0, 1)));
    char* at = reinterpret_cast<char*>(usr::shm_map(ring, shm, 4096));
    ~Reader() { usr::shm_unmap(ring, shm); }

    int32_t read(int32_t fd) {
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, 2, 0, 4);
        rd.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply, rd.aux[0] = shm;
        return usr::ring_call(ring, rd);
    }
    bool says(int32_t fd, const char* text) { return read(fd) == 2 && at[0] == text[0] && at[1] == text[1]; }
};

} // namespace

bool serve_ok() {
    Reader r;
    if (!r.at) return false;
    bool ok = true;
    const auto check = [&](bool good, const char* what) {
        if (!good) printf("[libctest] serve: %s\n", what), ok = false;
    };
    { // of an exact path without opens: goes on with the next server of the path, not with one of another path
        const Server a("/serve-a", 0, 'A');
        const int32_t fa = open_file("/serve-a");
        check(r.says(fa, "A0"), "read");
        a.end();
        const Server b("/serve-b", 0, 'B');
        const int32_t fb = open_file("/serve-b");
        check(r.says(fb, "B0") && r.read(fa) < 0, "a descriptor reached the server of another path");
        const Server c("/serve-a", 0, 'C');
        const int32_t fc = open_file("/serve-a");
        check(r.says(fc, "C0") && r.says(fa, "C0") && r.says(fb, "B0"), "the next server of the path");
        close(fa), close(fb), close(fc);
        b.end(), c.end();
    }
    const struct {
        const char *path, *first, *second;
        uint32_t flags;
    } kinds[] = {{"/serve-p", "/serve-p/x", "/serve-p/y", abi::kServePrefix}, {"/serve-n", "/serve-n", "/serve-n", abi::kServeOpenNotify}};
    for (const auto& k : kinds) { // with fids: ends with the server
        const Server d(k.path, k.flags, 'D');
        const int32_t old = open_file(k.first);
        check(r.says(old, "D1"), "read of a file");
        d.end();
        const Server e(k.path, k.flags, 'E');
        const int32_t fe = open_file(k.second);
        check(r.says(fe, "E1") && r.read(old) == abi::kErrReset, "a descriptor became another file of the next server");
        close(old);
        check(r.says(fe, "E1"), "closing the old one closed the new one");
        close(fe), e.end();
    }
    { // a request to one file does not overtake an earlier one to another file of the server
        static constexpr const char* kPair[2] = {"/serve-1", "/serve-2"};
        const pid_t pid = fork();
        if (pid == 0) serve_pair(kPair);
        const int32_t f[2] = {open_file(kPair[0], abi::kOpenRead | abi::kOpenWrite), open_file(kPair[1], abi::kOpenRead | abi::kOpenWrite)};
        const auto send = [&](int32_t fd, const char* letter) {
            return usr::ring_call(r.ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                                        reinterpret_cast<uintptr_t>(letter), 1, 0, 5));
        };
        check(r.says(f[0], "-0"), "read of a server with two files");
        check(send(f[0], "a") == 1 && r.says(f[1], "a1"), "the read of the second file overtook a write to the first");
        check(send(f[1], "b") == 1 && r.says(f[0], "b0"), "the read of the first file overtook a write to the second");
        int st;
        if (send(f[0], "x") == 1) waitpid(pid, &st, 0);
        close(f[0]), close(f[1]);
    }
    return ok;
}
