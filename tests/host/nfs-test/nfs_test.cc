// The NFS client against a server that answers COMMIT, CLOSE, READ and WRITE as a test says
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#define _start nfs_server_start
#include "../../../fs/nfs-srv/main.cc"
#undef _start

#include <deque>
#include <vector>

namespace {

struct Call {
    uint32_t op, seqid; // of the stateid
};
std::vector<Call> calls;
std::deque<uint32_t> answers; // the status of each of these operations, then OK
uint64_t verifier = 7;

std::string request, reply;

void put(std::string& out, uint32_t v) {
    for (int s = 24; s >= 0; s -= 8) out += static_cast<char>(v >> s);
}
void put(std::string& out, uint64_t v) { put(out, static_cast<uint32_t>(v >> 32)), put(out, static_cast<uint32_t>(v)); }

// One request after its record mark
void serve(const uint8_t* data, size_t n) {
    XdrDec d(data, n);
    const uint32_t xid = d.get_u32();
    d.skip(20); // call, RPC version, program, version, procedure
    for (int i = 0; i < 2; ++i) d.get_u32(), d.get_opaque(nullptr, 0);
    d.get_opaque(nullptr, 0); // tag
    d.get_u32();              // minor version
    const uint32_t ops = d.get_u32();
    std::string results;
    uint32_t status = 0, done = 0;
    for (; done < ops && !status; ++done) {
        const uint32_t op = d.get_u32();
        put(results, op);
        if (op == kOpSequence) {
            d.skip(32);
            put(results, 0u);
            results.append(36, '\0');
            continue;
        }
        if (op == kOpPutFh) {
            d.get_opaque(nullptr, 0);
            put(results, 0u);
            continue;
        }
        if (op == kOpClose) d.get_u32();
        const uint32_t seqid = op == kOpCommit ? 0 : d.get_u32();
        d.skip(op == kOpClose ? 12 : op == kOpRead ? 24 : op == kOpCommit ? 12 : 24);
        if (op == kOpWrite) d.get_opaque(nullptr, 0);
        calls.push_back({op, seqid});
        if (!answers.empty()) status = answers.front(), answers.pop_front();
        put(results, status);
        if (status) continue;
        if (op == kOpCommit) put(results, verifier);
        else if (op == kOpClose) results.append(16, '\0');
        else if (op == kOpWrite) put(results, 4u), put(results, 0u), put(results, verifier);
        else put(results, 1u), put(results, 4u), results += "data";
    }
    CHECK(d.ok && done);
    std::string r;
    for (const uint32_t v : {xid, 1u, 0u, 0u, 0u, 0u, status, 0u, done}) put(r, v);
    r += results;
    put(reply, 0x80000000u | static_cast<uint32_t>(r.size()));
    reply += r;
}

bool network(const abi::Sqe& q, int32_t& r) {
    if (q.handle != 5) return false;
    if (static_cast<abi::OpCode>(q.opcode) == abi::OpCode::kWrite) {
        request.append(reinterpret_cast<const char*>(g_tcp_shm_buf) + q.offset, q.len);
        const auto* p = reinterpret_cast<const uint8_t*>(request.data());
        if (request.size() >= 4 && request.size() - 4 >= (abi::rd_be32(p) & 0x7FFFFFFFu)) serve(p + 4, request.size() - 4), request.clear();
        return r = static_cast<int32_t>(q.len), true;
    }
    if (static_cast<abi::OpCode>(q.opcode) != abi::OpCode::kRead) return false;
    const size_t n = reply.size() < q.len ? reply.size() : q.len;
    __builtin_memcpy(g_tcp_shm_buf, reply.data(), n);
    reply.erase(0, n);
    return r = static_cast<int32_t>(n), true;
}

// What the next call has to send: pairs of operation and seqid
bool sent(std::initializer_list<Call> want) {
    bool same = calls.size() == want.size() && reply.empty() && answers.empty();
    size_t i = 0;
    for (const Call& c : want) same = same && calls[i].op == c.op && calls[i].seqid == c.seqid, ++i;
    calls.clear();
    return same;
}

} // namespace

abi::IoRing ring;

int main() {
    usr::ring_init(ring);
    fake::handler = network;
    static uint8_t window[65536], tx[20480], rx[20480];
    g_tcp_shm_buf = window, g_tcp_shm_id = 1, g_tcp_shm_bytes = sizeof(window);
    NfsClient& c = g_nfs;
    c.tx_buf = tx, c.rx_buf = rx, c.rpc_buf_cap = sizeof(rx);
    c.mounted = true, c.data_fd = 5, c.slots = 1;
    NfsFh fh{};
    fh.len = 4;
    NfsStateId sid{};
    sid.seqid = 3;
    char data[8]{};

    CHECK(c.write_file(ring, fh, sid, 0, "data", 4) == 4 && sent({{kOpWrite, 3}}));
    const uint64_t written = c.write_verifier;
    CHECK(written == 7);
    uint64_t now = 0;
    CHECK(c.commit_file(ring, fh, now) && now == written && sent({{kOpCommit, 0}}));
    CHECK(c.close_file(ring, fh, sid, &written) && sent({{kOpCommit, 0}, {kOpClose, 3}}));
    CHECK(c.close_file(ring, fh, sid, nullptr) && sent({{kOpClose, 3}}));

    // The server has started again since the writes: their data is lost, the file closes all the same.
    verifier = 8;
    CHECK(c.commit_file(ring, fh, now) && now != written && sent({{kOpCommit, 0}}));
    CHECK(!c.close_file(ring, fh, sid, &written) && sent({{kOpCommit, 0}, {kOpClose, 3}}));
    answers = {5}; // NFS4ERR_IO
    CHECK(!c.close_file(ring, fh, sid, &written) && sent({{kOpCommit, 0}, {kOpClose, 3}}));
    answers = {5};
    CHECK(!c.commit_file(ring, fh, now) && sent({{kOpCommit, 0}}));

    // fsync covers the writes by all descriptors of the file, and sends nothing without any.
    OpenFid& reader = g_fids[alloc_fid() - 1u];
    reader.fh = fh;
    CHECK(sync_file(ring, reader) && sent({}));
    OpenFid& writer = g_fids[alloc_fid() - 1u];
    writer.fh = fh, writer.dirty = true, writer.verifier = verifier;
    CHECK(sync_file(ring, g_fids[0]) && !writer.dirty && sent({{kOpCommit, 0}}));
    writer.dirty = true, writer.verifier = written;
    CHECK(!sync_file(ring, g_fids[0]) && sent({{kOpCommit, 0}}));
    CHECK(!sync_file(ring, writer) && sent({}));
    CHECK(sync_file(ring, writer) && sent({}));

    // An old stateid is tried again as the current one, one of a lost client as the anonymous one.
    answers = {kNfs4ErrOldStateId};
    CHECK(c.close_file(ring, fh, sid, nullptr) && sent({{kOpClose, 3}, {kOpClose, 0}}));
    answers = {10025}; // NFS4ERR_BAD_STATEID: closed already
    CHECK(c.close_file(ring, fh, sid, nullptr) && sent({{kOpClose, 3}}));
    answers = {5};
    CHECK(!c.close_file(ring, fh, sid, nullptr) && sent({{kOpClose, 3}}));
    answers = {kNfs4ErrOldStateId};
    CHECK(c.read_file(ring, 1, fh, sid, 0, 4, data) == 4 && sent({{kOpRead, 3}, {kOpRead, 0}}) && data[0] == 'd');
    answers = {kNfs4ErrOldStateId, 10025};
    CHECK(c.write_file(ring, fh, sid, 0, "data", 4) == 4 && sent({{kOpWrite, 3}, {kOpWrite, 0}, {kOpWrite, 0}}));
    return fake::result("nfs");
}
