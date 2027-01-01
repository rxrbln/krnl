// Host test of the ext4 journal: runs ext2-srv on images of mke2fs, cuts the power after any write, replays and checks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// c++ -std=c++20 -O2 -Iinclude -Iuser scripts/test-ext4-journal.cc -o objs/test-ext4-journal && objs/test-ext4-journal tmp/journal
// Arguments: directory for the images [volume, or "all"] [power cuts for each volume] [seed]
// Needs mke2fs, debugfs and e2fsck. With -fsanitize=address,undefined it also covers damaged journals well.

#include "fake-kernel.h"

#define _start ext2_server_start
#include "../fs/ext2-srv/main.cc"
#undef _start

#include <fcntl.h>
#include <pthread.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <thread>
#include <utility>
#include <vector>

namespace usr {
int32_t close(abi::IoRing&, int32_t) { return 0; }
[[noreturn]] void exit(abi::IoRing&, uint32_t);
} // namespace usr

namespace {

using Bytes = std::vector<uint8_t>;
std::string g_dir;
std::mt19937 g_rng;
uint32_t pick(uint32_t n) { return n ? static_cast<uint32_t>(g_rng() % n) : 0; }

// --- The disk: a mapped image file ---

struct Event {
    bool flush;
    uint64_t at;
    Bytes data;
    uint32_t op, synced; // the request that runs, and the last one that the server has reported as on the disk
};

struct Disk {
    uint8_t* mem = nullptr;
    size_t bytes = 0;
    std::vector<Event>* trace = nullptr; // records what is written
    std::vector<std::pair<uint64_t, Bytes>>* undo = nullptr;
    uint32_t op = 0, synced = 0;
    uint64_t written = 0;

    void store(uint64_t at, const uint8_t* data, size_t n) {
        if (undo) undo->push_back({at, Bytes(mem + at, mem + at + n)});
        memcpy(mem + at, data, n);
    }
} g_disk;

void roll_back(std::vector<std::pair<uint64_t, Bytes>>& undo) {
    for (size_t i = undo.size(); i--;) memcpy(g_disk.mem + undo[i].first, undo[i].second.data(), undo[i].second.size());
    undo.clear();
}

bool open_image(const std::string& path) {
    const int fd = open(path.c_str(), O_RDWR);
    struct stat st{};
    if (fd < 0 || fstat(fd, &st)) return false;
    void* p = mmap(nullptr, static_cast<size_t>(st.st_size), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED) return false;
    if (g_disk.mem) munmap(g_disk.mem, g_disk.bytes);
    g_disk.mem = static_cast<uint8_t*>(p);
    g_disk.bytes = static_cast<size_t>(st.st_size);
    return true;
}

int run(const std::string& cmd, std::string* out = nullptr) {
    std::string text;
    FILE* f = popen(("{ " + cmd + "; } 2>&1").c_str(), "r");
    if (!f) return -1;
    char buf[4096];
    for (size_t n; (n = fread(buf, 1, sizeof(buf), f)) > 0;) text.append(buf, n);
    const int rc = pclose(f);
    if (out) *out = text;
    return WIFEXITED(rc) ? WEXITSTATUS(rc) : -1;
}

// --- blk-srv ends and is started again: what its cache held since the last flush may be lost ---

struct Crashes {
    bool on = false, dead = false;
    uint32_t per = 0;           // one in so many requests ends the server
    uint32_t refuse = 0, again = 0; // opens before the successor serves; requests until it ends too
    bool after_commit = false;  // the last write was a commit block of the journal
    std::vector<std::pair<uint64_t, Bytes>> unflushed; // contents before the writes since the last flush
    unsigned count = 0, in_flush = 0, commit_flush = 0, twice = 0, lost = 0;
} g_crash;

constexpr int32_t kFdNewDisk = 23;

// Whether this request finds the server ended
bool crashes(bool flush) {
    Crashes& c = g_crash;
    if (!c.on) return false;
    if (c.dead) return true;
    const bool again = c.again && --c.again == 0;
    bool now = again;
    if (now) ++c.twice;
    if (!now && flush && c.after_commit && pick(4) == 0) now = true, ++c.commit_flush;
    if (!now && c.per && pick(c.per) == 0) now = true;
    if (!now) return false;
    ++c.count;
    c.in_flush += flush;
    // The cache wrote back the older writes or none
    const size_t keep = pick(2) ? 0 : pick(static_cast<uint32_t>(c.unflushed.size()) + 1);
    for (size_t i = c.unflushed.size(); i-- > keep;) memcpy(g_disk.mem + c.unflushed[i].first, c.unflushed[i].second.data(), c.unflushed[i].second.size());
    c.lost += static_cast<unsigned>(c.unflushed.size() - keep);
    c.unflushed.clear();
    c.dead = true;
    c.refuse = pick(3);
    c.again = !again && pick(3) == 0 ? 1 + pick(8) : 0; // once more, likely in the replay
    return true;
}

// --- The kernel, as far as the server uses it ---

std::map<uint32_t, Bytes*> g_shm;
std::map<uint64_t, size_t> g_maps;
uint32_t g_cache_pages = 0;
std::string g_klog;
constexpr uint32_t kPathShm = 501;
constexpr int32_t kFdArgs = 10, kFdDisk = 20, kFdMem = 21, kFdLog = 22;

// Requests go from the test to the thread of the server and back, one at a time.
std::mutex g_lock;
std::condition_variable g_turn;
bool g_have = false, g_idle = false, g_nap = false, g_ended = false;
usr::WakeTimer* g_timer = nullptr; // of the file system that runs: its thread does not, receive() lets the time pass
abi::IpcMsg g_msg;
int32_t g_status = 0;
bool g_syncs = false;

int32_t receive(const abi::Sqe& q) {
    std::unique_lock lk(g_lock);
    for (;;) {
        if (g_have) break;
        if (g_nap) {
            CHECK(q.handle == abi::kIpcRecvAny);
            if (g_timer && g_timer->running()) {
                CHECK(g_timer->ms() == 5000 && (q.op_flags & abi::kIpcRecvWakeFutex) && *reinterpret_cast<uint32_t*>(q.aux[2]) == q.offset);
                fake::now_us += g_timer->ms() * 1000u;
                g_timer->end();
                return 0;
            }
            g_nap = false; // nothing left to commit
        }
        g_idle = true;
        g_turn.notify_all();
        g_turn.wait(lk);
    }
    memcpy(reinterpret_cast<void*>(q.addr), &g_msg, sizeof(g_msg));
    g_have = false;
    return sizeof(g_msg);
}

bool kernel(const abi::Sqe& q, int32_t& r) {
    auto* at = reinterpret_cast<char*>(static_cast<uintptr_t>(q.addr));
    switch (static_cast<abi::OpCode>(q.opcode)) {
    case abi::OpCode::kIpcRecv: r = receive(q); return true;
    case abi::OpCode::kThreadSpawn: g_timer = reinterpret_cast<usr::WakeTimer*>(q.aux[1]); return r = 0, true;
    case abi::OpCode::kFutexWake: return r = 0, true;
    case abi::OpCode::kIpcReply:
        g_status = static_cast<int32_t>(q.op_flags);
        if (g_syncs && g_status >= 0) g_disk.synced = g_disk.op;
        r = 0;
        return true;
    case abi::OpCode::kOpen: {
        const std::string path(at, q.len);
        r = path == "/proc/args" ? kFdArgs : path == "/dev/blk0" ? kFdDisk : path == "/proc/meminfo" ? kFdMem : path == "/dev/klog" ? kFdLog : abi::kErrNoEnt;
        if (r == kFdDisk && g_crash.dead) r = g_crash.refuse ? (--g_crash.refuse, abi::kErrNoEnt) : kFdNewDisk;
        return true;
    }
    case abi::OpCode::kDup2:
        CHECK(q.handle == static_cast<uint32_t>(kFdNewDisk) && q.op_flags == static_cast<uint32_t>(kFdDisk) && g_crash.dead);
        g_crash.dead = false;
        return r = kFdDisk, true;
    case abi::OpCode::kShmCreate:
        r = static_cast<int32_t>(g_shm.size()) + 1;
        g_shm[static_cast<uint32_t>(r)] = new Bytes(q.len);
        return true;
    case abi::OpCode::kShmMap: {
        const auto it = g_shm.find(q.handle);
        if (it == g_shm.end()) return r = abi::kErrInval, true;
        *reinterpret_cast<uint64_t*>(q.aux[0]) = reinterpret_cast<uintptr_t>(it->second->data());
        if (q.aux[1]) *reinterpret_cast<uint64_t*>(q.aux[1]) = q.len && q.len < it->second->size() ? q.len : it->second->size();
        return r = 0, true;
    }
    case abi::OpCode::kShmUnmap: r = 0; return true;
    case abi::OpCode::kMap: {
        void* p = calloc(1, q.len);
        g_maps[reinterpret_cast<uintptr_t>(p)] = q.len;
        *reinterpret_cast<uint64_t*>(q.aux[0]) = reinterpret_cast<uintptr_t>(p);
        return r = 0, true;
    }
    case abi::OpCode::kUnmap:
        free(at);
        g_maps.erase(q.addr);
        return r = 0, true;
    case abi::OpCode::kRead: {
        if (q.handle == kFdArgs || q.handle == kFdMem) {
            const std::string text = q.handle == kFdArgs ? "dev=/dev/blk0 at=/ext2 rw\n" : "total_pages=" + std::to_string(g_cache_pages) + "\n";
            const uint64_t from = q.handle == kFdArgs ? q.aux[1] : 0;
            r = from < text.size() ? static_cast<int32_t>(std::min<size_t>(text.size() - from, q.len)) : 0;
            memcpy(at, text.data() + from, static_cast<size_t>(r));
            return true;
        }
        if (q.handle != kFdDisk) return false;
        if (crashes(q.len == 0)) return r = abi::kErrReset, true;
        if (q.len == 0) {
            g_crash.unflushed.clear();
            g_crash.after_commit = false;
            if (g_disk.trace && q.aux[1] == abi::kBlkSyncDrive) g_disk.trace->push_back({true, 0, {}, g_disk.op, g_disk.synced});
            return r = 0, true;
        }
        if (q.aux[1] > g_disk.bytes || q.len > g_disk.bytes - q.aux[1]) return r = abi::kErrInval, true;
        memcpy(g_shm.at(static_cast<uint32_t>(q.aux[0]))->data() + q.offset, g_disk.mem + q.aux[1], q.len);
        return r = static_cast<int32_t>(q.len), true;
    }
    case abi::OpCode::kWrite: {
        if (q.handle == kFdLog) return g_klog.append(at, q.len), r = static_cast<int32_t>(q.len), true;
        if (q.handle != kFdDisk) return false;
        if (q.aux[1] == abi::kBlkDiscard && !(q.flags & abi::kSqeFlagShm)) return r = abi::kErrNotImpl, true;
        if (q.aux[1] > g_disk.bytes || q.len > g_disk.bytes - q.aux[1]) return r = abi::kErrInval, true;
        if (crashes(false)) return r = abi::kErrReset, true;
        const uint8_t* data = g_shm.at(static_cast<uint32_t>(q.aux[0]))->data() + q.offset;
        if (g_crash.on) {
            g_crash.unflushed.push_back({q.aux[1], Bytes(g_disk.mem + q.aux[1], g_disk.mem + q.aux[1] + q.len)});
            g_crash.after_commit = q.len >= 1024 && abi::rd_be32(data) == jbd2::kMagic && abi::rd_be32(data + jbd2::kHdrType) == jbd2::kCommit;
        }
        if (g_disk.trace) g_disk.trace->push_back({false, q.aux[1], Bytes(data, data + q.len), g_disk.op, g_disk.synced});
        g_disk.store(q.aux[1], data, q.len);
        g_disk.written += q.len;
        return r = static_cast<int32_t>(q.len), true;
    }
    default: return false;
    }
}

int32_t request(abi::OpCode op, uint32_t fid, const std::string& path, uint64_t offset, uint32_t shm = 0, uint32_t len = 0) {
    std::unique_lock lk(g_lock);
    g_msg = {};
    g_msg.op = static_cast<uint32_t>(op);
    g_msg.fid = fid;
    g_msg.client_id = 7;
    g_msg.len = len ? len : static_cast<uint32_t>(path.size());
    g_msg.shm_id = shm;
    g_msg.file_offset = offset;
    if (path.size() < sizeof(g_msg.data)) {
        memcpy(g_msg.data, path.data(), path.size());
    } else {
        if (!g_shm.count(kPathShm)) g_shm[kPathShm] = new Bytes(8192);
        memcpy(g_shm[kPathShm]->data(), path.c_str(), path.size() + 1);
        g_msg.shm_id = kPathShm;
        if (op != abi::OpCode::kWrite) g_msg.reserved = abi::kIpcFlagPathShm;
    }
    g_idle = false;
    g_have = true;
    g_turn.notify_all();
    g_turn.wait(lk, [] { return g_idle; });
    return g_status;
}

void idle() {
    std::unique_lock lk(g_lock);
    g_idle = false;
    g_nap = true;
    g_turn.notify_all();
    g_turn.wait(lk, [] { return g_idle; });
}

} // namespace

[[noreturn]] void usr::exit(abi::IoRing&, uint32_t) {
    {
        std::unique_lock lk(g_lock);
        g_ended = true;
        g_turn.notify_all();
    }
    pthread_exit(nullptr);
}

namespace {

// --- What the volume should have ---

struct Inode {
    uint16_t mode = 0;
    uint32_t links = 0;
    std::shared_ptr<const Bytes> data = std::make_shared<Bytes>(); // or the target of a symlink
    bool operator==(const Inode& o) const { return mode == o.mode && links == o.links && data->size() == o.data->size(); }
};
struct State {
    std::map<std::string, uint32_t> names;
    std::map<uint32_t, Inode> inodes;
};

bool same_names(const State& a, const State& b, std::string* why = nullptr) {
    const auto differs = [&](const std::string& what) { return why ? (*why = what, false) : false; };
    for (const auto& [name, ino] : a.names) {
        const auto it = b.names.find(name);
        if (it == b.names.end()) return differs(name + " is missing");
        const Inode &x = a.inodes.at(ino), &y = b.inodes.at(it->second);
        if (!(x == y)) return differs(name + ": mode, links or size differ: " + std::to_string(x.mode) + "/" + std::to_string(y.mode) + " " +
                                      std::to_string(x.links) + "/" + std::to_string(y.links) + " " + std::to_string(x.data->size()) + "/" + std::to_string(y.data->size()));
    }
    if (a.names.size() != b.names.size())
        for (const auto& [name, ino] : b.names) if (!a.names.count(name)) return differs(name + " is too much");
    return true;
}

// The names are those after request i. Each sector of a file has its content after i, or after a later request:
// file data is written before the metadata.
bool legal_at(const State& found, const std::vector<State>& states, uint32_t i, uint32_t last, std::string* why) {
    if (!same_names(states[i], found, why)) return false;
    for (const auto& [name, ino] : states[i].names) {
        const Bytes& have = *found.inodes.at(found.names.at(name)).data;
        for (size_t at = 0; at < have.size(); at += 512) {
            const size_t n = std::min<size_t>(512, have.size() - at);
            bool ok = false;
            for (uint32_t j = i; j <= last && !ok; ++j) {
                const auto it = states[j].inodes.find(ino);
                if (it == states[j].inodes.end()) break;
                const Bytes& want = *it->second.data;
                ok = want.size() >= at + n && memcmp(want.data() + at, have.data() + at, n) == 0;
                if (!ok && want.size() < at + n) { // cut off by a truncation, whose rest of the block is zero
                    ok = true;
                    for (size_t k = 0; k < n && ok; ++k) ok = have[at + k] == (at + k < want.size() ? want[at + k] : 0);
                }
            }
            if (!ok) return why ? (*why = name + ": wrong data at " + std::to_string(at), false) : false;
        }
    }
    return true;
}

bool legal(const State& found, const std::vector<State>& states, uint32_t synced, uint32_t last, std::string& why) {
    for (uint32_t i = last + 1; i-- > synced;) if (legal_at(found, states, i, last, nullptr)) return true;
    (void)legal_at(found, states, last, last, &why);
    why = "no state from " + std::to_string(synced) + " to " + std::to_string(last) + ", the last: " + why;
    return false;
}

// --- The file system without the server loop ---

struct Mounted {
    abi::IoRing ring{};
    Bytes shm, run;
    std::unique_ptr<Ext2Fs> fs{new Ext2Fs{}};
    std::map<uint64_t, size_t> outer;
    usr::WakeTimer* const outer_timer = std::exchange(g_timer, nullptr);
    bool ok;

    explicit Mounted(bool rw) {
        outer.swap(g_maps);
        usr::ring_init(ring);
        fs->ring = &ring;
        fs->blk_fd = kFdDisk;
        CHECK(g_blk.init(ring, "/dev/blk0", abi::kOpenRead | abi::kOpenWrite | abi::kOpenExclusive, kFdDisk));
        fs->shm_id = 1001, fs->run_shm_id = 1002;
        g_shm[1001] = new Bytes(kExt2ShmBytes), g_shm[1002] = new Bytes(kExt2RunBytes);
        fs->shm_buf = reinterpret_cast<char*>(g_shm[1001]->data());
        fs->run_buf = g_shm[1002]->data();
        ok = fs->mount(rw, false);
    }
    ~Mounted() {
        fs.reset();
        for (const auto& [p, n] : g_maps) free(reinterpret_cast<void*>(p));
        g_maps.swap(outer);
        g_timer = outer_timer;
        delete g_shm[1001];
        delete g_shm[1002];
        g_shm.erase(1001), g_shm.erase(1002);
    }

    bool read_tree(State& s, uint32_t dir = ext2::kRootIno, const std::string& path = "", int depth = 0) {
        uint8_t raw[128];
        if (depth > 40 || !fs->read_inode(dir, raw)) return false;
        const uint32_t blocks = rd_le32(raw + ext2::kInoSize) / fs->block_size;
        if (blocks > fs->blocks_count) return false;
        Bytes block(fs->block_size);
        for (uint32_t b = 0; b < blocks; ++b) {
            uint32_t phys = 0;
            if (!fs->get_inode_block(raw, b, phys) || !phys || !fs->read_block(phys, block.data())) return false;
            for (uint32_t off = 0; off + 8 <= fs->block_size;) {
                const uint32_t ino = rd_le32(&block[off]), len = rd_le16(&block[off + 4]), n = block[off + 6];
                if (len < 8 + n || len > fs->block_size - off) return false;
                const std::string name(reinterpret_cast<const char*>(&block[off + 8]), n);
                off += len;
                if (ino == 0 || name == "." || name == "..") continue;
                const std::string full = path.empty() ? name : path + "/" + name;
                uint8_t child[128];
                if (!fs->read_inode(ino, child) || s.names.size() > 2000) return false;
                s.names[full] = ino;
                Inode& node = s.inodes[ino];
                node.mode = rd_le16(child + ext2::kInoMode);
                node.links = rd_le16(child + ext2::kInoLinksCount);
                const uint16_t type = node.mode & ext2::kSIfmt;
                if (type == ext2::kSIfdir) {
                    if (!read_tree(s, ino, full, depth + 1)) return false;
                    continue;
                }
                const uint32_t size = rd_le32(child + ext2::kInoSize);
                if (size > 8u << 20) return false;
                Bytes data(size + 1);
                uint32_t next = 0;
                const int32_t got = type == ext2::kSIflnk ? fs->read_link(child, reinterpret_cast<char*>(data.data()), size)
                                                          : fs->read_file(child, 0, reinterpret_cast<char*>(data.data()), size, next);
                if (got != static_cast<int32_t>(size)) return false;
                data.pop_back();
                node.data = std::make_shared<Bytes>(std::move(data));
            }
        }
        return true;
    }
};

// Replays the journal as the first change of a mounted volume does.
bool replay(State& s, std::string& why, bool unmount = true) {
    Mounted m(true);
    if (!m.ok) return why = "not mounted", false;
    State before;
    if (!m.read_tree(before)) return why = "cannot be read before the replay", false;
    if (!m.fs->begin_write()) return why = std::string("read only: ") + (m.fs->read_only ? m.fs->read_only : "?"), false;
    if (!m.read_tree(s)) return why = "cannot be read after the replay", false;
    if (!same_names(before, s, &why)) return why = "a mount before the replay shows other content: " + why, false;
    if (unmount && !m.fs->unmount()) return why = "not unmounted", false;
    return true;
}

// --- Requests of a program ---

struct Client {
    std::vector<State> states{1};
    std::map<uint32_t, uint32_t> open_files; // fid to inode of the model
    uint32_t next_ino = 1, shm = 0;
    bool may_fail = false;
    unsigned failures = 0;

    State& now() { return states.back(); }

    // The state is known before the request, as it may be on the disk before the answer.
    int32_t step(const State& after, abi::OpCode op, uint32_t fid, const std::string& path, uint64_t offset, uint32_t id = 0, uint32_t len = 0) {
        states.push_back(after);
        g_disk.op = static_cast<uint32_t>(states.size()) - 1;
        const int32_t r = request(op, fid, path, offset, id, len);
        if (r < 0) {
            ++failures;
            if (!may_fail) {
                CHECK(!"a request failed");
                fprintf(stderr, "op %u %s: %d\n", static_cast<unsigned>(op), path.c_str(), r);
            }
            states.back() = states[states.size() - 2];
        }
        return r;
    }

    int32_t open(const std::string& path, uint32_t flags) {
        State s = now();
        const auto it = s.names.find(path);
        if (it == s.names.end()) {
            s.names[path] = next_ino;
            s.inodes[next_ino++] = {static_cast<uint16_t>(ext2::kSIfreg | 0644), 1};
        } else if (flags & abi::kOpenTrunc) {
            s.inodes[it->second].data = std::make_shared<Bytes>();
        }
        const uint32_t ino = s.names[path];
        const int32_t fid = step(s, abi::OpCode::kOpen, 0, path, flags);
        if (fid > 0) open_files[static_cast<uint32_t>(fid)] = ino;
        return fid;
    }
    void close(uint32_t fid) {
        const uint32_t ino = open_files[fid];
        open_files.erase(fid);
        State s = now();
        drop(s, ino);
        step(s, abi::OpCode::kClose, fid, "", 0);
    }
    void drop(State& s, uint32_t ino) {
        for (const auto& [fid, i] : open_files) if (i == ino) return;
        if (s.inodes.count(ino) && s.inodes[ino].links == 0) s.inodes.erase(ino);
    }
    int32_t write(uint32_t fid, uint64_t at, uint32_t n) {
        State s = now();
        Inode& i = s.inodes[open_files[fid]];
        auto data = std::make_shared<Bytes>(*i.data);
        if (data->size() < at + n) data->resize(at + n);
        for (uint32_t k = 0; k < n; ++k) (*data)[at + k] = static_cast<uint8_t>(g_rng() | 1u);
        memcpy(g_shm[shm]->data(), data->data() + at, n);
        i.data = data;
        const int32_t r = step(s, abi::OpCode::kWrite, fid, "", at, shm, n);
        if (!may_fail) CHECK(r == static_cast<int32_t>(n));
        return r;
    }
    void truncate(uint32_t fid, uint32_t size) {
        State s = now();
        Inode& i = s.inodes[open_files[fid]];
        auto data = std::make_shared<Bytes>(*i.data);
        data->resize(size);
        i.data = data;
        step(s, abi::OpCode::kFtruncate, fid, "", size);
    }
    void sync(uint32_t fid) {
        g_syncs = true;
        step(now(), abi::OpCode::kFileControl, fid, "", static_cast<uint32_t>(abi::FileControl::kSync) | static_cast<uint64_t>(shm) << 32);
        g_syncs = false;
    }
    void sync_all() {
        g_syncs = true;
        step(now(), abi::OpCode::kAdvise, 0, "", 0);
        g_syncs = false;
    }
    int32_t ctl(const State& s, const std::string& cmd) { return step(s, abi::OpCode::kWrite, kCtlFid, cmd, 0); }

    static std::string parent(const std::string& p) { return p.find('/') == std::string::npos ? "" : p.substr(0, p.rfind('/')); }
    void add_links(State& s, const std::string& dir, int n) {
        if (!dir.empty()) s.inodes[s.names[dir]].links += static_cast<uint32_t>(n);
    }
    void mkdir(const std::string& p) {
        State s = now();
        s.names[p] = next_ino;
        s.inodes[next_ino++] = {static_cast<uint16_t>(ext2::kSIfdir | 0755), 2};
        add_links(s, parent(p), 1);
        step(s, abi::OpCode::kMkdir, 0, p, 0);
    }
    bool is_dir(const State& s, const std::string& p) { return (s.inodes.at(s.names.at(p)).mode & ext2::kSIfmt) == ext2::kSIfdir; }
    bool is_file(const State& s, const std::string& p) { return (s.inodes.at(s.names.at(p)).mode & ext2::kSIfmt) == ext2::kSIfreg; }
    void remove(State& s, const std::string& p) {
        const uint32_t ino = s.names[p];
        s.names.erase(p);
        if ((s.inodes[ino].mode & ext2::kSIfmt) == ext2::kSIfdir) {
            add_links(s, parent(p), -1);
            s.inodes.erase(ino);
        } else {
            --s.inodes[ino].links;
            drop(s, ino);
        }
    }
    void unlink(const std::string& p) {
        State s = now();
        remove(s, p);
        step(s, abi::OpCode::kUnlink, 0, p, 0);
    }
    void rename(const std::string& a, const std::string& b) {
        State s = now();
        const bool dir = is_dir(s, a);
        if (s.names.count(b)) remove(s, b);
        std::vector<std::pair<std::string, uint32_t>> moved;
        for (auto it = s.names.begin(); it != s.names.end();) {
            if (it->first == a || it->first.starts_with(a + "/")) {
                moved.push_back({b + it->first.substr(a.size()), it->second});
                it = s.names.erase(it);
            } else ++it;
        }
        for (const auto& m : moved) s.names[m.first] = m.second;
        if (dir && parent(a) != parent(b)) add_links(s, parent(a), -1), add_links(s, parent(b), 1);
        step(s, abi::OpCode::kRename, 0, a + '\0' + b, b.size(), 0, static_cast<uint32_t>(a.size()));
    }
    void link(const std::string& a, const std::string& b) {
        State s = now();
        s.names[b] = s.names[a];
        ++s.inodes[s.names[a]].links;
        step(s, abi::OpCode::kLink, 0, a + '\0' + b, b.size(), 0, static_cast<uint32_t>(a.size()));
    }
    void symlink(const std::string& p, const std::string& target) {
        State s = now();
        s.names[p] = next_ino;
        s.inodes[next_ino++] = {static_cast<uint16_t>(ext2::kSIflnk | 0777), 1, std::make_shared<Bytes>(target.begin(), target.end())};
        ctl(s, "symlink " + p + " " + target);
    }
    void chmod(const std::string& p, uint16_t mode) {
        State s = now();
        Inode& i = s.inodes[s.names[p]];
        i.mode = static_cast<uint16_t>((i.mode & ext2::kSIfmt) | mode);
        char cmd[80];
        snprintf(cmd, sizeof(cmd), "chmod %o %s", mode, p.c_str());
        ctl(s, cmd);
    }

    template <class F> std::string any(F&& want) {
        std::vector<std::string> v;
        for (const auto& [name, ino] : now().names) if (want(name)) v.push_back(name);
        return v.empty() ? "" : v[pick(static_cast<uint32_t>(v.size()))];
    }
    std::string new_name() {
        const std::string dir = pick(3) ? any([&](const std::string& p) { return is_dir(now(), p) && p != "lost+found" && std::count(p.begin(), p.end(), '/') < 3; }) : "";
        for (;;) {
            std::string n = (dir.empty() ? "" : dir + "/") + "f" + std::to_string(pick(1000)) + std::string(pick(4) ? 0 : pick(12), 'x');
            if (!now().names.count(n)) return n;
        }
    }

    void random_step(uint32_t max_file) {
        const auto file = [&] { return any([&](const std::string& p) { return is_file(now(), p); }); };
        const uint32_t what = pick(100);
        fake::now_us += pick(400000);
        if (what < 25) {
            const int32_t fid = open(new_name(), abi::kOpenRead | abi::kOpenWrite | abi::kOpenCreate | (pick(2) ? abi::kOpenTrunc : 0));
            if (fid <= 0) return;
            const uint32_t size = pick(4) ? pick(9000) : pick(max_file);
            for (uint32_t at = 0; at < size;) {
                const uint32_t n = std::min(size - at, 1 + pick(pick(2) ? 262144 : 6000));
                if (write(static_cast<uint32_t>(fid), at, n) <= 0) break;
                at += n;
            }
            if (pick(6) == 0) sync(static_cast<uint32_t>(fid));
            if (pick(5) || open_files.size() > 6) close(static_cast<uint32_t>(fid));
        } else if (what < 45) {
            const std::string p = file();
            if (p.empty() || (now().inodes[now().names[p]].mode & 0200) == 0) return;
            const int32_t fid = open(p, abi::kOpenRead | abi::kOpenWrite);
            if (fid <= 0) return;
            const uint32_t size = static_cast<uint32_t>(now().inodes[now().names[p]].data->size());
            if (pick(3) == 0) truncate(static_cast<uint32_t>(fid), pick(2) ? pick(size + 1) : size + pick(20000));
            else if (size < 4 * max_file) write(static_cast<uint32_t>(fid), pick(2) ? size + pick(2) * pick(30000) : pick(size + 1), 1 + pick(pick(2) ? 60000 : 3000));
            close(static_cast<uint32_t>(fid));
        } else if (what < 60) {
            const std::string p = any([&](const std::string& n) { return !is_dir(now(), n); });
            if (!p.empty()) unlink(p);
        } else if (what < 66) mkdir(new_name());
        else if (what < 71) {
            const std::string p = any([&](const std::string& n) {
                if (!is_dir(now(), n) || n == "lost+found") return false;
                const auto next = now().names.upper_bound(n + "/");
                return next == now().names.end() || !next->first.starts_with(n + "/");
            });
            if (!p.empty()) unlink(p);
        } else if (what < 80) {
            const std::string a = any([&](const std::string& n) { return n != "lost+found"; });
            const std::string b = pick(3) || a.empty() || is_dir(now(), a) ? new_name() : any([&](const std::string& n) { return !is_dir(now(), n); });
            if (!a.empty() && a != b && !b.starts_with(a + "/") && !(now().names.count(b) && now().names[a] == now().names[b])) rename(a, b);
        } else if (what < 84) {
            const std::string p = file();
            if (!p.empty()) link(p, new_name());
        } else if (what < 88) // a long target has a block of its own, which may begin like one of the journal
            symlink(new_name(), (pick(2) ? "\xC0\x3B\x39\x98" : "") + std::string(pick(2) ? 10 : 65, static_cast<char>('a' + pick(26))));
        else if (what < 91) {
            const std::string p = file();
            if (!p.empty()) chmod(p, static_cast<uint16_t>(0200 | pick(0777)));
        } else if (what < 95) {
            if (!open_files.empty()) close(open_files.begin()->first);
        } else if (what < 97) sync_all();
        else idle();
    }
};

// --- Volumes ---

struct Volume {
    const char* name;
    const char* options; // of mke2fs
    const char* size;
    uint32_t pages;      // memory of the machine, which sets the size of the cache
    uint32_t steps, max_file;
    bool journal, full;
    uint32_t crash_per = 0; // one in so many disk requests ends blk-srv
};
constexpr Volume kVolumes[] = {
    {"ext4-1k", "-t ext4 -b 1024 -J size=1", "24M", 1024, 900, 300000, true, false},
    {"ext4-4k", "-t ext4 -b 4096 -J size=4", "64M", 65536, 1500, 700000, true, false},
    {"ext4-4k-small-cache", "-t ext4 -b 4096 -J size=4", "64M", 1024, 900, 400000, true, false},
    {"ext4-2k-no-csum", "-t ext4 -b 2048 -J size=2 -O ^metadata_csum,^64bit,^metadata_csum_seed", "32M", 2048, 900, 300000, true, false},
    {"ext4-groups", "-t ext4 -b 1024 -g 2048 -J size=2 -O ^resize_inode", "40M", 4096, 900, 300000, true, false},
    {"ext4-meta-bg", "-t ext4 -b 1024 -g 1024 -J size=1 -O meta_bg,^resize_inode", "40M", 4096, 900, 300000, true, false},
    {"ext4-super2", "-t ext4 -b 1024 -g 2048 -J size=1 -O sparse_super2", "40M", 4096, 900, 300000, true, false},
    {"ext3-1k", "-t ext3 -b 1024 -J size=1", "24M", 1024, 900, 300000, true, false},
    {"ext4-full", "-t ext4 -b 1024 -J size=1", "9M", 1024, 1200, 900000, true, true},
    {"ext4-fast-commit", "-t ext4 -b 4096 -J size=8 -O fast_commit", "64M", 65536, 500, 300000, true, false},
    {"ext4-no-journal", "-t ext4 -b 1024 -O ^has_journal", "24M", 1024, 900, 300000, false, false},
    {"ext2", "-t ext2 -b 1024", "24M", 1024, 900, 300000, false, false},
    {"ext4-blk-srv-ends", "-t ext4 -b 1024 -J size=1", "24M", 1024, 900, 300000, true, false, 150},
    {"ext4-4k-blk-srv-ends", "-t ext4 -b 4096 -J size=4", "64M", 1024, 900, 400000, true, false, 100},
    {"ext2-blk-srv-ends", "-t ext2 -b 1024", "24M", 1024, 900, 300000, false, false, 150},
};

std::string image(const char* name, const char* what = "") { return g_dir + "/" + name + what + ".img"; }

bool make_volume(const std::string& path, const std::string& options, const std::string& size) {
    std::string out;
    const int rc = run("rm -f " + path + " && truncate -s " + size + " " + path + " && /sbin/mke2fs -q -F " + options + " " + path, &out);
    if (rc) fprintf(stderr, "mke2fs %s: %s\n", options.c_str(), out.c_str());
    return rc == 0;
}

// e2fsck finds nothing to repair; with replay it runs the journal and the orphans first.
bool check_image(const std::string& path, std::string& why, bool replay = false) {
    const int rc = run("/sbin/e2fsck " + std::string(replay ? "-fy " : "-fn ") + path, &why);
    if (!replay) return rc == 0;
    static const std::string kSmaller = ".  Optimize? yes"; // an extent tree after a truncation, no error
    size_t repairs = 0;
    for (size_t at = 0; (at = why.find("? yes", at)) != std::string::npos; at += 5) repairs += why.compare(at + 5 - kSmaller.size(), kSmaller.size(), kSmaller) != 0;
    return (rc == 0 || rc == 1) && repairs == 0;
}

unsigned g_cuts = 0, g_torn_commits = 0, g_refused_commits = 0;

void report(const char* volume, size_t event, uint32_t op, const std::string& why) {
    if (fake::failed < 5) fprintf(stderr, "%s, cut after event %zu in request %u: %s\n", volume, event, op, why.c_str());
    CHECK(!"the volume survived a power cut");
}

// The writes since the last flush may have reached the disk or not, whole or in part.
void cut_power(const Volume& v, const std::vector<Event>& trace, size_t first, size_t end, const std::vector<State>& states, const std::string& path) {
    std::vector<std::pair<uint64_t, Bytes>> undo;
    g_disk.undo = &undo;
    const uint32_t kind = pick(4), super_block = v.max_file ? rd_le32(g_disk.mem + 1024 + ext2::kSbLogBlockSize) : 0;
    const uint64_t super_end = super_block ? 1024u << super_block : 2048;
    for (size_t i = first; i < end; ++i) {
        const Event& e = trace[i];
        if (e.flush || kind == 1 || (kind >= 2 && pick(2))) continue;
        for (size_t at = 0; at < e.data.size();) {
            // Linux relies on the superblock to be written as a whole, too.
            const size_t n = e.at + at < super_end || kind != 3 ? e.data.size() - at : std::min<size_t>(e.data.size() - at, 512);
            if (kind != 3 || n > 512 || pick(2)) g_disk.store(e.at + at, e.data.data() + at, n);
            at += n;
        }
    }
    bool torn_commit = false;
    for (size_t i = first; i < end; ++i) {
        const Bytes& d = trace[i].data;
        if (trace[i].flush || d.size() < 1024 || abi::rd_be32(d.data()) != jbd2::kMagic || abi::rd_be32(d.data() + jbd2::kHdrType) != jbd2::kCommit) continue;
        const uint8_t* now = g_disk.mem + trace[i].at;
        torn_commit = torn_commit || (memcmp(now, d.data(), 512) == 0 && memcmp(now, d.data(), d.size()) != 0);
    }
    ++g_cuts;
    g_torn_commits += torn_commit;
    const uint32_t op = end ? trace[end - 1].op : 0, synced = end ? trace[end - 1].synced : 0;
    std::string why;
    if (pick(4) == 0) { // e2fsck replays what we wrote
        const std::string copy = path + ".copy";
        CHECK(run("cp --sparse=always " + path + " " + copy) == 0);
        bool usable = check_image(copy, why, true);
        // e2fsck 1.47.4, unlike Linux and ext2-srv, rejects a commit block of which only the header is new. It has to repair the volume then.
        if (!usable && torn_commit && why.find("was corrupt, replay was aborted") != std::string::npos) {
            ++g_refused_commits;
            usable = check_image(copy, why);
        }
        if (!usable) report(v.name, end, op, "e2fsck repaired more than the journal: " + why);
        else {
            const Disk before = g_disk;
            g_disk.mem = nullptr, g_disk.undo = nullptr;
            State s;
            CHECK(open_image(copy));
            {
                Mounted m(false);
                if (!m.ok || !m.read_tree(s)) report(v.name, end, op, "cannot be read after e2fsck");
                else if (!v.full && !legal(s, states, synced, op, why)) report(v.name, end, op, "after e2fsck: " + why);
            }
            munmap(g_disk.mem, g_disk.bytes);
            g_disk = before;
        }
    }
    if (pick(4) == 0) { // and another cut during the replay
        std::vector<Event> again;
        std::vector<std::pair<uint64_t, Bytes>> inner;
        g_disk.undo = &inner;
        g_disk.trace = &again;
        State s;
        if (!replay(s, why, pick(2))) report(v.name, end, op, "first replay: " + why);
        g_disk.trace = nullptr;
        roll_back(inner);
        g_disk.undo = &undo;
        const size_t stop = pick(static_cast<uint32_t>(again.size()) + 1);
        size_t flushed = 0;
        for (size_t i = 0; i < stop; ++i) if (again[i].flush) flushed = i;
        for (size_t i = 0; i < stop; ++i) if (!again[i].flush && (i < flushed || pick(2))) g_disk.store(again[i].at, again[i].data.data(), again[i].data.size());
    }
    State s;
    if (!replay(s, why)) report(v.name, end, op, why);
    else if (!v.full && !legal(s, states, synced, op, why)) report(v.name, end, op, why);
    else if (!check_image(path, why)) report(v.name, end, op, "e2fsck: " + why);
    roll_back(undo);
    g_disk.undo = nullptr;
}

// --- Journals that others wrote ---

// The log of an image, read apart from the code under test
struct Log {
    std::vector<uint32_t> blocks; // of the journal, on the disk
    uint32_t bs = 0, first = 0, last = 0, start = 0, sequence = 0, incompat = 0;
    struct Block { uint32_t pos, type, of; }; // type 0: data, of the descriptor at `of`
    std::vector<Block> found;

    uint8_t* at(uint32_t pos) const { return g_disk.mem + static_cast<uint64_t>(blocks[pos]) * bs; }

    explicit Log(uint32_t ino = ext2::kJournalIno) {
        Mounted m(false);
        uint8_t raw[128];
        CHECK(m.ok && m.fs->read_inode(ino, raw));
        bs = m.fs->block_size;
        uint64_t phys = 0;
        uint32_t run = 0;
        for (uint32_t b = 0; b < rd_le32(raw + ext2::kInoSize) / bs && m.fs->map_inode_extent(raw, b, phys, run); ++b)
            blocks.push_back(static_cast<uint32_t>(phys));
        const uint8_t* s = at(0);
        first = abi::rd_be32(s + jbd2::kSbFirst), last = abi::rd_be32(s + jbd2::kSbMaxLen), start = abi::rd_be32(s + jbd2::kSbStart);
        sequence = abi::rd_be32(s + jbd2::kSbSequence), incompat = abi::rd_be32(s + jbd2::kSbFeatureIncompat);
        if (incompat & jbd2::kIncompatFastCommit) last -= abi::rd_be32(s + jbd2::kSbNumFcBlocks) ? abi::rd_be32(s + jbd2::kSbNumFcBlocks) : 256;
        const uint32_t tag_size = jbd2::tag_bytes(incompat), tail = incompat & (jbd2::kIncompatCsumV2 | jbd2::kIncompatCsumV3) ? 4 : 0;
        const auto next = [&](uint32_t p) { return p + 1 == last ? first : p + 1; };
        for (uint32_t pos = start, left = last - first; pos && left; --left) {
            const uint8_t* b = at(pos);
            if (abi::rd_be32(b) != jbd2::kMagic || abi::rd_be32(b + 8) != sequence) break;
            const uint32_t type = abi::rd_be32(b + 4), of = pos;
            found.push_back({pos, type, 0});
            pos = next(pos);
            if (type == jbd2::kCommit) ++sequence;
            if (type != jbd2::kDescriptor) continue;
            for (uint32_t tag = jbd2::kHdrSize; tag + tag_size <= bs - tail;) {
                const uint32_t flags = abi::rd_be16(b + tag + jbd2::kTagFlags);
                found.push_back({pos, 0, of});
                pos = next(pos);
                tag += tag_size + (flags & jbd2::kFlagSameUuid ? 0 : 16);
                if (flags & jbd2::kFlagLastTag) break;
            }
        }
    }
    uint32_t count(uint32_t type) const { return static_cast<uint32_t>(std::count_if(found.begin(), found.end(), [&](const Block& b) { return b.type == type; })); }
    uint32_t find(uint32_t type, uint32_t nth) const {
        for (const Block& b : found) if (b.type == type && nth-- == 0) return b.pos;
        return 0;
    }

    // Checksums of version 1, which no tool writes any more
    void add_crc32() const {
        abi::wr_be32(at(0) + jbd2::kSbFeatureCompat, jbd2::kCompatChecksum);
        uint32_t crc = ~0u;
        for (const Block& b : found) {
            if (b.type == jbd2::kCommit) {
                at(b.pos)[jbd2::kCommitCsumType] = jbd2::kCsumCrc32;
                at(b.pos)[jbd2::kCommitCsumSize] = 4;
                abi::wr_be32(at(b.pos) + jbd2::kCommitCsum, crc);
                crc = ~0u;
            }
            if (b.type != 0 && b.type != jbd2::kDescriptor) continue;
            for (uint32_t i = 0; i < bs * 8; ++i) {
                const uint32_t bit = at(b.pos)[i / 8] >> (7 - i % 8) & 1u;
                crc = (crc << 1) ^ ((crc >> 31) ^ bit ? 0x04C11DB7u : 0u);
            }
        }
    }
};

struct Format {
    const char* name;
    const char* options;
    const char* open; // debugfs
    bool crc32;
};
constexpr Format kFormats[] = {
    {"debugfs-ext3", "-t ext3 -b 1024 -J size=1", "jo", false},
    {"debugfs-ext3-4k", "-t ext3 -b 4096 -J size=4", "jo", false},
    {"debugfs-v1", "-t ext3 -b 1024 -J size=1", "jo", true},
    {"debugfs-v2", "-t ext4 -b 4096 -J size=4", "jo -c -v 2", false},
    {"debugfs-v3", "-t ext4 -b 4096 -J size=4", "jo -c -v 3", false},
    {"debugfs-v3-1k", "-t ext4 -b 1024 -J size=1", "jo -c -v 3", false},
    {"debugfs-v2-32bit", "-t ext4 -b 2048 -J size=2 -O ^64bit", "jo -c -v 2", false},
    {"debugfs-v3-32bit", "-t ext4 -b 1024 -J size=1 -O ^64bit", "jo -c -v 3", false},
    {"debugfs-no-csum-64bit", "-t ext4 -b 1024 -J size=1", "jo", false},
    {"debugfs-fast-commit", "-t ext4 -b 1024 -J size=2 -O fast_commit", "jo -c -v 3", false},
};

// What a mount says, with the content of the file; nothing is written.
struct Mount {
    std::string reason;
    Bytes data;
    bool writable = false;
};
Mount try_mount(bool rw) {
    Mount r;
    std::vector<std::pair<uint64_t, Bytes>> undo;
    g_disk.undo = &undo;
    {
        Mounted m(rw);
        State s;
        CHECK(m.ok && m.read_tree(s) && s.names.count("f"));
        CHECK(undo.empty()); // a mount alone
        if (s.names.count("f")) r.data = *s.inodes[s.names["f"]].data;
        r.writable = m.fs->begin_write();
        r.reason = m.fs->read_only ? m.fs->read_only : "";
        if (!r.writable) CHECK(undo.empty());
    }
    roll_back(undo);
    g_disk.undo = nullptr;
    return r;
}

void test_format(const Format& f) {
    const std::string path = image(f.name), copy = path + ".copy", data = g_dir + "/" + f.name + ".data", script = g_dir + "/" + f.name + ".cmd";
    std::string out;
    g_cache_pages = 4096;
    if (!make_volume(path, f.options, "24M") || !open_image(path)) return CHECK(!"mke2fs");
    const uint32_t bs = 1024u << rd_le32(g_disk.mem + 1024 + ext2::kSbLogBlockSize), n = 240;
    const auto put = [&](const std::string& name, const Bytes& b) {
        FILE* o = fopen(name.c_str(), "wb");
        CHECK(o && fwrite(b.data(), 1, b.size(), o) == b.size());
        if (o) fclose(o);
    };
    const auto fresh = [&](uint32_t blocks) {
        Bytes b(static_cast<size_t>(blocks) * bs);
        for (uint8_t& x : b) x = static_cast<uint8_t>(g_rng());
        for (uint32_t i = 0; i < blocks; i += 3) abi::wr_be32(&b[static_cast<size_t>(i) * bs], jbd2::kMagic); // needs the escape flag
        return b;
    };
    const Bytes old = fresh(n), all = fresh(n), some = fresh(20), again = fresh(1), last = fresh(8);
    put(data + "0", old), put(data + "1", all), put(data + "2", some), put(data + "3", again), put(data + "4", last);
    CHECK(run("/sbin/debugfs -w -R 'write " + data + "0 f' " + path, &out) == 0);
    std::vector<uint32_t> phys(n);
    {
        Mounted m(false);
        uint8_t raw[128];
        const uint32_t ino = m.ok ? m.fs->dir_lookup(ext2::kRootIno, "f", 1) : 0;
        CHECK(ino && m.fs->read_inode(ino, raw));
        for (uint32_t i = 0; i < n; ++i) CHECK(m.fs->get_inode_block(raw, i, phys[i]) && phys[i]);
    }
    const auto list = [&](uint32_t from, uint32_t count) {
        std::string l;
        for (uint32_t i = from; i < from + count; ++i) l += (l.empty() ? "" : ",") + std::to_string(phys[i]);
        return l;
    };
    // Three transactions change the file, the second revokes blocks of the first; the last has no commit.
    FILE* cmd = fopen(script.c_str(), "w");
    fprintf(cmd, "%s\njw -b %s %s1\njw -r %s\njw -b %s %s2\njw -b %s %s3\njw -c -b %s %s4\njc\n", f.open, list(0, n).c_str(), data.c_str(),
            list(100, 40).c_str(), list(20, 20).c_str(), data.c_str(), list(110, 1).c_str(), data.c_str(), list(0, 8).c_str(), data.c_str());
    fclose(cmd);
    CHECK(run("/sbin/debugfs -w -f " + script + " " + path, &out) == 0);
    Bytes want = all;
    memcpy(&want[100 * bs], &old[100 * bs], 40 * bs);
    memcpy(&want[20 * bs], some.data(), 20 * bs);
    memcpy(&want[110 * bs], again.data(), bs);

    const Log log;
    CHECK(log.count(jbd2::kCommit) == 4 && log.count(0) == n + 20 + 1 + 8 && log.count(jbd2::kRevoke) >= 1);
    CHECK(rd_le32(g_disk.mem + 1024 + ext2::kSbFeatureIncompat) & ext2::kIncompatRecover);
    if (f.crc32) log.add_crc32();

    Mount m = try_mount(false);
    CHECK(m.data == want && !m.writable && m.reason == "not mounted with rw");
    m = try_mount(true);
    CHECK(m.data == want && m.writable);

    // e2fsck leaves the same volume. It is written back in place, then compared.
    CHECK(run("cp --sparse=always " + path + " " + copy + " && /sbin/e2fsck -y -E journal_only " + copy, &out) <= 1);
    {
        std::vector<std::pair<uint64_t, Bytes>> undo;
        g_disk.undo = &undo;
        State s;
        std::string why;
        CHECK(replay(s, why));
        CHECK(why.empty());
        CHECK(check_image(path, why));
        const Disk ours = g_disk;
        g_disk.mem = nullptr, g_disk.undo = nullptr;
        CHECK(open_image(copy));
        uint32_t differ = 0;
        for (uint32_t b = 0; b < ours.bytes / bs; ++b) {
            if (b == 1024 / bs || std::find(log.blocks.begin(), log.blocks.end(), b) != log.blocks.end()) continue;
            differ += memcmp(ours.mem + static_cast<uint64_t>(b) * bs, g_disk.mem + static_cast<uint64_t>(b) * bs, bs) != 0;
        }
        CHECK(differ == 0);
        munmap(g_disk.mem, g_disk.bytes);
        g_disk = ours;
        roll_back(undo);
        g_disk.undo = nullptr;
    }

    const auto changed = [&](uint8_t* at, uint8_t value) { // for one mount
        const uint8_t before = *at;
        *at = value;
        const Mount r = try_mount(true);
        *at = before;
        return r;
    };
    uint8_t* const jsb = log.at(0);
    const bool csum = (log.incompat & (jbd2::kIncompatCsumV2 | jbd2::kIncompatCsumV3)) != 0;
    // The commit of the third transaction is lost: the first two count.
    m = changed(log.at(log.find(jbd2::kCommit, 2)), 0);
    CHECK(m.writable && memcmp(m.data.data(), all.data(), 20 * bs) == 0 && memcmp(&m.data[100 * bs], &old[100 * bs], 40 * bs) == 0);
    if (csum || f.crc32) {
        uint8_t* const block = log.at(log.find(0, n + 5));
        m = changed(block + 77, static_cast<uint8_t>(block[77] ^ 4));
        CHECK(!m.writable && m.reason == "a transaction in its journal is damaged");
        CHECK(memcmp(m.data.data(), all.data(), 100 * bs) == 0 && memcmp(&m.data[100 * bs], &old[100 * bs], 40 * bs) == 0);
    }
    m = changed(jsb + jbd2::kSbFeatureIncompat, 0x40);
    CHECK(!m.writable && m.reason == "its journal has unknown features");
    m = changed(jsb + jbd2::kSbErrno + 3, 5);
    CHECK(!m.writable && m.reason == (csum ? "its journal is damaged" : "its journal has recorded an error") && m.data == (csum ? old : want));
    m = changed(jsb + jbd2::kSbBlockSize + 2, 1);
    CHECK(!m.writable && m.reason == "its journal is damaged" && m.data == old);
    if (log.incompat == 0) {
        m = changed(jsb + jbd2::kHdrType + 3, jbd2::kSuperV1);
        CHECK(!m.writable && m.reason == "its journal has the format of version 1");
    }
    m = changed(g_disk.mem + 1024 + ext2::kSbJournalInum, 0);
    CHECK(!m.writable && m.reason == "its journal is on another device");
    if (log.incompat & jbd2::kIncompatFastCommit) {
        uint8_t* fc = log.at(log.last + 1);
        CHECK(try_mount(true).writable);
        abi::wr_le16(fc, jbd2::kFcHead), abi::wr_le16(fc + 2, 8), abi::wr_le32(fc + 4, 0), abi::wr_le32(fc + 8, log.sequence);
        abi::wr_le16(fc + 12, jbd2::kFcTail), abi::wr_le16(fc + 14, static_cast<uint16_t>(bs - 16)), abi::wr_le32(fc + 16, log.sequence);
        abi::wr_le32(fc + 20, usr::crc32c(0, fc, 20));
        m = try_mount(true);
        CHECK(!m.writable && m.reason == "its journal has fast commits, which only Linux and e2fsck replay" && m.data == want);
        CHECK(changed(fc + 20, static_cast<uint8_t>(fc[20] ^ 1)).writable);
        CHECK(changed(fc + 8, static_cast<uint8_t>(fc[8] ^ 1)).writable);
    }
    for (const char* e : {"0", "1", "2", "3", "4"}) unlink((data + e).c_str());
    unlink(script.c_str()), unlink(copy.c_str());
    if (fake::failed == 0) unlink(path.c_str());
}

// --- What Linux leaves on a volume, and ext2-srv does not make by itself ---

void test_shapes(const char* name, const std::string& options) {
    const std::string path = image(name), from = g_dir + "/" + name + ".from", script = g_dir + "/" + name + ".cmd";
    std::string out;
    g_cache_pages = 4096;
    // A directory with two levels of index, a file of unwritten extents, and orphans in the orphan file
    CHECK(run("rm -rf " + from + " && mkdir -p " + from + "/big && cd " + from + "/big && seq -f 'a-file-with-a-long-name-%g' 1 9000 | xargs touch", &out) == 0);
    CHECK(make_volume(path, options + " -N 12000 -d " + from, "64M"));
    run("rm -rf " + from);
    CHECK(run("/sbin/e2fsck -fyD " + path, &out) <= 1);
    FILE* cmd = fopen(script.c_str(), "w");
    fprintf(cmd, "write /bin/sh gone\nwrite /bin/sh cut\nwrite /dev/null pre\nfallocate pre 0 999\nsif pre size 0\n");
    fclose(cmd);
    CHECK(run("/sbin/debugfs -w -f " + script + " " + path, &out) == 0);
    unlink(script.c_str());
    if (!open_image(path)) return CHECK(!"image");
    const uint32_t bs = 1024u << rd_le32(g_disk.mem + 1024 + ext2::kSbLogBlockSize);
    std::vector<uint8_t> model;
    std::string why;
    {
        Mounted m(true);
        Ext2Fs& fs = *m.fs;
        uint8_t raw[128];
        const uint32_t gone = fs.dir_lookup(ext2::kRootIno, "gone", 4), cut = fs.dir_lookup(ext2::kRootIno, "cut", 3), big = fs.dir_lookup(ext2::kRootIno, "big", 3);
        CHECK(m.ok && gone && cut && big && fs.read_inode(big, raw));
        CHECK(rd_le32(raw + ext2::kInoFlags) & ext2::kIndexFl);
        CHECK(fs.begin_write());
        // Linux has deleted one and shortened the other when the power went.
        uint32_t removed = 0;
        CHECK(fs.dir_remove_entry(ext2::kRootIno, "gone", 4, &removed) && removed == gone && fs.read_inode(gone, raw));
        wr_le16(raw + ext2::kInoLinksCount, 0);
        CHECK(fs.write_inode(gone, raw) && fs.read_inode(cut, raw));
        wr_le32(raw + ext2::kInoSize, 5000);
        CHECK(fs.write_inode(cut, raw));
        const uint32_t file = rd_le32(fs.sb_raw + ext2::kSbOrphanFileInum);
        uint32_t phys = 0;
        CHECK(file && fs.read_inode(file, raw) && fs.get_inode_block(raw, 1, phys) && phys);
        Bytes block(bs);
        CHECK(fs.read_block(phys, block.data()) && rd_le32(&block[bs - 8]) == ext2::kOrphanMagic);
        wr_le32(&block[8], gone), wr_le32(&block[100], cut);
        const uint32_t where[2] = {phys, 0};
        wr_le32(&block[bs - 4], usr::crc32c(usr::crc32c(fs.inode_csum_seed(file, raw), where, 8), block.data(), bs - 8));
        CHECK(fs.write_block(phys, block.data()));
        fs.feature_ro_compat |= ext2::kRoCompatOrphanPresent;
        wr_le32(fs.sb_raw + ext2::kSbFeatureRoCompat, fs.feature_ro_compat);
        CHECK(fs.flush_super_and_gd() && fs.unmount());
    }
    CHECK(run("cp " + path + " " + path + ".copy") == 0);
    CHECK(check_image(path + ".copy", why, true) && why.find("Clearing orphaned inode") != std::string::npos && why.find("Truncating orphaned inode") != std::string::npos);
    unlink((path + ".copy").c_str());
    {
        Mounted m(true);
        Ext2Fs& fs = *m.fs;
        CHECK(m.ok && fs.begin_write() && !(fs.feature_ro_compat & ext2::kRoCompatOrphanPresent));
        CHECK(fs.unmount());
    }
    CHECK(check_image(path, why));
    if (fake::failed) fprintf(stderr, "%s orphans: %s\n", name, why.c_str());
    {
        Mounted m(true);
        Ext2Fs& fs = *m.fs;
        uint8_t raw[128], big_raw[128];
        const uint32_t big = fs.dir_lookup(ext2::kRootIno, "big", 3), pre = fs.dir_lookup(ext2::kRootIno, "pre", 3);
        CHECK(m.ok && fs.begin_write() && big && pre);
        for (uint32_t i = 1; i < 400; ++i) {
            const std::string old = "a-file-with-a-long-name-" + std::to_string(i * 20), fresh = "new" + std::to_string(i);
            uint32_t ino = 0;
            CHECK(fs.dir_remove_entry(big, old.data(), old.size(), &ino) && ino);
            CHECK(fs.dir_add_entry(big, ino, fresh.data(), fresh.size(), ext2::kFtRegFile));
            fs.journal.end_op();
        }
        // HTree index must be preserved across 400 removes + 400 adds + leaf splits!
        CHECK(fs.read_inode(big, big_raw) && (rd_le32(big_raw + ext2::kInoFlags) & ext2::kIndexFl) != 0);
        // Verify both warm dcache and cold HTree lookups on newly added and existing entries.
        CHECK(fs.dir_lookup(big, "new250", 6) != 0);
        fs.dcache.clear();
        CHECK(fs.dir_lookup(big, "new250", 6) != 0);
        CHECK(fs.dir_lookup(big, "a-file-with-a-long-name-20", 26) == 0);
        CHECK(fs.dir_lookup(big, "a-file-with-a-long-name-21", 26) != 0);
        // Blocks in any order into holes and unwritten extents, then cut at any place
        const uint32_t blocks = 12000;
        Bytes data(4 * bs);
        const auto check_data = [&](const char* when) {
            Bytes have(model.size() + 1);
            uint32_t next = 0;
            const bool same = fs.read_inode(pre, raw) && fs.read_file(raw, 0, reinterpret_cast<char*>(have.data()), model.size(), next) == static_cast<int32_t>(model.size()) &&
                              memcmp(have.data(), model.data(), model.size()) == 0;
            CHECK(same);
            if (!same) fprintf(stderr, "%s: the file differs %s\n", name, when);
        };
        for (uint32_t round = 0; round < 3; ++round) {
            for (uint32_t i = 0; i < 2500; ++i) {
                const uint32_t n = 1 + pick(pick(4) ? static_cast<uint32_t>(bs) : 4 * bs), at = pick(pick(3) ? blocks : 1000) * bs + (pick(3) ? 0 : pick(bs));
                for (uint32_t k = 0; k < n; ++k) data[k] = static_cast<uint8_t>(g_rng());
                if (model.size() < at + n) model.resize(at + n);
                memcpy(&model[at], data.data(), n);
                if (!fs.read_inode(pre, raw) || fs.write_file(pre, raw, at, reinterpret_cast<const char*>(data.data()), n) != static_cast<int32_t>(n)) CHECK(!"write");
                fs.journal.end_op();
            }
            CHECK(fs.read_inode(pre, raw) && rd_le16(raw + ext2::kInoBlock + ext2::kExtHdrDepth) >= (bs == 1024 ? 2 : 1));
            check_data("after the writes");
            const uint32_t size = pick(static_cast<uint32_t>(model.size()));
            CHECK(fs.resize_inode(raw, size, pre));
            fs.settle_released(fs.write_inode(pre, raw));
            model.resize(size);
            check_data("after the truncation");
            fs.journal.end_op();
            CHECK(fs.fsync_all());
        }
        CHECK(fs.unmount());
    }
    CHECK(check_image(path, why));
    if (fake::failed) fprintf(stderr, "%s: %s\n", name, why.c_str());
    else unlink(path.c_str());
}
constexpr struct { const char *name, *options; } kShapes[] = {
    {"shapes-1k", "-t ext4 -b 1024 -J size=4"},
    {"shapes-4k", "-t ext4 -b 4096 -J size=4"},
};

// Tests ext4 completeness: HTree auto-convert & multi-level growth, gdt_csum (CRC16),
// external xattr block cleanup, >4 GiB 64-bit sparse files, extended timestamps, and fast-commit replay.
void test_ext4_features() {
    std::string out, why;
    g_cache_pages = 4096;

    // 1. Auto-HTree creation + multi-level growth + >4 GiB sparse file + extended timestamps + xattr cleanup.
    {
        const std::string path = image("ext4-features");
        CHECK(make_volume(path, "-t ext4 -b 4096 -J size=4 -N 4096", "32M"));
        // Create a file with an external xattr block (large value > inline space) via debugfs.
        const std::string script = g_dir + "/ea.cmd";
        FILE* f = fopen(script.c_str(), "w");
        fprintf(f, "write /dev/null has_xattr\nea_set has_xattr user.big %0400d\n", 42);
        fclose(f);
        CHECK(run("/sbin/debugfs -w -f " + script + " " + path, &out) == 0);
        unlink(script.c_str());

        CHECK(open_image(path));
        {
            Mounted m(true);
            Ext2Fs& fs = *m.fs;
            CHECK(m.ok && fs.begin_write());

            // 1a. Verify external xattr block exists and is cleanly released on unlink (no leak in e2fsck).
            uint32_t xino = 0;
            uint8_t xraw[128];
            CHECK(fs.dir_remove_entry(ext2::kRootIno, "has_xattr", 9, &xino) && xino != 0 && fs.read_inode(xino, xraw));
            CHECK(rd_le32(xraw + ext2::kInoFileAcl) != 0);
            fs.release_inode(xino, xraw);
            fs.journal.end_op();

            // 1b. Auto-convert plain directory to HTree and grow it past 600 entries.
            const uint32_t hdir = fs.alloc_inode(true, ext2::kRootIno);
            const uint64_t hblk = fs.alloc_block();
            CHECK(hdir && hblk);
            uint8_t hraw[128]{};
            const RtcTime ts{2200000000LL, 123456789u}; // post-2038 timestamp + nsec!
            wr_le16(hraw + ext2::kInoMode, ext2::kSIfdir | 0755u);
            wr_le32(hraw + ext2::kInoSize, fs.block_size);
            wr_le32(hraw + ext2::kInoAtime, static_cast<uint32_t>(ts.sec));
            wr_le32(hraw + ext2::kInoMtime, static_cast<uint32_t>(ts.sec));
            wr_le32(hraw + ext2::kInoCtime, static_cast<uint32_t>(ts.sec));
            wr_le16(hraw + ext2::kInoLinksCount, 2u);
            fs.add_inode_blocks(hraw, 1);
            Ext2Fs::ext4_init_inode_extents(hraw);
            CHECK(fs.set_inode_block(hdir, hraw, 0, hblk));
            uint8_t* d0 = fs.cache_acquire_for_write(hblk, false);
            CHECK(d0 != nullptr);
            memset(d0, 0, fs.block_size);
            wr_le32(d0, hdir); wr_le16(d0 + 4, 12); d0[6] = 1; d0[7] = ext2::kFtDir; d0[8] = '.';
            wr_le32(d0 + 12, ext2::kRootIno); wr_le16(d0 + 16, static_cast<uint16_t>(fs.dir_leaf_limit() - 12u));
            d0[18] = 2; d0[19] = ext2::kFtDir; d0[20] = '.'; d0[21] = '.';
            fs.stamp_dir_block(hdir, hraw, d0);
            CHECK(fs.write_inode_ex(hdir, hraw, Ext2Fs::kTimeAtime | Ext2Fs::kTimeMtime | Ext2Fs::kTimeCtime | Ext2Fs::kTimeCrtime, &ts));
            CHECK(fs.dir_add_entry(ext2::kRootIno, hdir, "htree", 5, ext2::kFtDir));
            fs.adjust_parent_links(ext2::kRootIno, 1);

            for (uint32_t i = 0; i < 650; ++i) {
                const uint32_t fino = fs.alloc_inode(false, hdir);
                CHECK(fino != 0);
                uint8_t fraw[128]{};
                wr_le16(fraw + ext2::kInoMode, ext2::kSIfreg | 0644u);
                wr_le16(fraw + ext2::kInoLinksCount, 1u);
                Ext2Fs::ext4_init_inode_extents(fraw);
                CHECK(fs.write_inode(fino, fraw));
                const std::string nm = "entry-with-long-name-number-" + std::to_string(i);
                CHECK(fs.dir_add_entry(hdir, fino, nm.data(), nm.size(), ext2::kFtRegFile));
                if ((i & 31u) == 31u) fs.journal.end_op();
            }
            CHECK(fs.read_inode(hdir, hraw) && (rd_le32(hraw + ext2::kInoFlags) & ext2::kIndexFl) != 0);
            fs.dcache.clear();
            for (uint32_t i = 0; i < 650; i += 13) {
                const std::string nm = "entry-with-long-name-number-" + std::to_string(i);
                CHECK(fs.dir_lookup(hdir, nm.data(), nm.size()) != 0);
            }
            CHECK(fs.dir_lookup(hdir, "does-not-exist", 14) == 0);

            // 1c. > 4 GiB 64-bit sparse file (write + read at 5 GiB, then truncate).
            const uint32_t bigf = fs.alloc_inode(false, ext2::kRootIno);
            CHECK(bigf != 0);
            uint8_t braw[128]{};
            wr_le16(braw + ext2::kInoMode, ext2::kSIfreg | 0644u);
            wr_le16(braw + ext2::kInoLinksCount, 1u);
            Ext2Fs::ext4_init_inode_extents(braw);
            CHECK(fs.write_inode(bigf, braw));
            CHECK(fs.dir_add_entry(ext2::kRootIno, bigf, "sparse5g", 8, ext2::kFtRegFile));
            const uint64_t off5g = 5ULL << 30;
            static constexpr char kMsg[] = "hello-above-4gib!";
            CHECK(fs.write_file(bigf, braw, off5g, kMsg, sizeof(kMsg) - 1) == static_cast<int32_t>(sizeof(kMsg) - 1));
            CHECK(Ext2Fs::size_of(braw) == off5g + sizeof(kMsg) - 1);
            CHECK((fs.feature_ro_compat & ext2::kRoCompatLargeFile) != 0);
            char rbuf[32]{};
            uint64_t next64 = 0;
            CHECK(fs.read_file(braw, off5g, rbuf, sizeof(kMsg) - 1, next64) == static_cast<int32_t>(sizeof(kMsg) - 1));
            CHECK(memcmp(rbuf, kMsg, sizeof(kMsg) - 1) == 0);
            // Hole below 5 GiB reads as zeroes.
            char zbuf[64];
            memset(zbuf, 0xAA, sizeof(zbuf));
            CHECK(fs.read_file(braw, 1ULL << 30, zbuf, sizeof(zbuf), next64) == static_cast<int32_t>(sizeof(zbuf)));
            bool all_zero = true;
            for (char c : zbuf) all_zero = all_zero && c == 0;
            CHECK(all_zero);

            CHECK(fs.unmount());
        }
        CHECK(check_image(path, why));
        if (fake::failed) fprintf(stderr, "ext4-features: %s\n", why.c_str());
        else unlink(path.c_str());
    }

    // 2. Classic ext4 RO_COMPAT_GDT_CSUM (CRC16 group descriptor checksums without metadata_csum).
    {
        const std::string path = image("ext4-gdt-csum");
        CHECK(make_volume(path, "-t ext4 -b 1024 -J size=2 -O ^metadata_csum,uninit_bg", "16M"));
        CHECK(open_image(path));
        {
            Mounted m(true);
            Ext2Fs& fs = *m.fs;
            CHECK(m.ok && fs.has_gdt_csum && !fs.has_metadata_csum && fs.begin_write());
            for (uint32_t i = 0; i < 40; ++i) {
                const uint32_t ino = fs.alloc_inode(false, ext2::kRootIno);
                CHECK(ino != 0);
                uint8_t raw[128]{};
                wr_le16(raw + ext2::kInoMode, ext2::kSIfreg | 0644u);
                wr_le16(raw + ext2::kInoLinksCount, 1u);
                Ext2Fs::ext4_init_inode_extents(raw);
                CHECK(fs.write_inode(ino, raw));
                const std::string nm = "gdt-" + std::to_string(i);
                CHECK(fs.dir_add_entry(ext2::kRootIno, ino, nm.data(), nm.size(), ext2::kFtRegFile));
                const char payload[512] = "crc16-gdt-csum-data";
                CHECK(fs.write_file(ino, raw, 0, payload, sizeof(payload)) == sizeof(payload));
            }
            CHECK(fs.unmount());
        }
        CHECK(check_image(path, why));
        if (fake::failed) fprintf(stderr, "ext4-gdt-csum: %s\n", why.c_str());
        else unlink(path.c_str());
    }

    // 3. JBD2 Fast Commit replay (LINK + UNLINK + ADD_RANGE + INODE + TAIL with CRC32C) and unsupported FC features refusal.
    {
        const std::string path = image("ext4-fc-replay");
        CHECK(make_volume(path, "-t ext4 -b 4096 -J size=4 -O fast_commit", "32M"));
        CHECK(open_image(path));
        uint32_t target_ino = 0;
        uint64_t fc_data_blk = 0;
        uint8_t target_raw[128]{};
        {
            Mounted m(true);
            Ext2Fs& fs = *m.fs;
            CHECK(m.ok && fs.begin_write());
            target_ino = fs.alloc_inode(false, ext2::kRootIno);
            CHECK(target_ino != 0);
            wr_le16(target_raw + ext2::kInoMode, ext2::kSIfreg | 0644u);
            wr_le16(target_raw + ext2::kInoLinksCount, 1u);
            Ext2Fs::ext4_init_inode_extents(target_raw);
            CHECK(fs.write_inode(target_ino, target_raw));
            CHECK(fs.dir_add_entry(ext2::kRootIno, target_ino, "orig", 4, ext2::kFtRegFile));
            // Reserve a free block number for ADD_RANGE (allocate then free so it's valid and currently free on disk).
            fc_data_blk = fs.alloc_block();
            CHECK(fc_data_blk != 0);
            fs.free_block(fc_data_blk);
            CHECK(fs.unmount());
        }
        // Enable JBD2_FEATURE_INCOMPAT_FAST_COMMIT on jsb (mke2fs reserves s_num_fc_blks=16 but leaves jsb incompat=0 until Linux uses FC).
        {
            const Log init_log;
            uint8_t* jsb0 = init_log.at(0);
            const uint32_t inc0 = abi::rd_be32(jsb0 + jbd2::kSbFeatureIncompat) | jbd2::kIncompatFastCommit;
            abi::wr_be32(jsb0 + jbd2::kSbFeatureIncompat, inc0);
            constexpr uint32_t kZero = 0;
            uint32_t c = usr::crc32c(usr::crc32c(~0u, jsb0, jbd2::kSbChecksum), &kZero, 4);
            c = usr::crc32c(c, jsb0 + jbd2::kSbChecksum + 4u, jbd2::kSbSize - jbd2::kSbChecksum - 4u);
            abi::wr_be32(jsb0 + jbd2::kSbChecksum, c);
        }
        // Simulate a crash with a valid fast-commit linking "fc_added" -> target_ino, unlinking "orig",
        // and adding a data block extent + size update via INODE + ADD_RANGE.
        const Log log;
        CHECK((log.incompat & jbd2::kIncompatFastCommit) != 0);
        CHECK(log.last + 1u < log.blocks.size());
        // Write payload into the data block that ADD_RANGE will attach.
        static constexpr char kFcPayload[] = "fast-commit-data-block!";
        memset(g_disk.mem + fc_data_blk * log.bs, 0, log.bs);
        memcpy(g_disk.mem + fc_data_blk * log.bs, kFcPayload, sizeof(kFcPayload) - 1);
        // Mark filesystem as needing recovery and journal as active at first_.
        uint8_t* sb = g_disk.mem + 1024;
        const uint32_t old_inc = rd_le32(sb + ext2::kSbFeatureIncompat);
        wr_le32(sb + ext2::kSbFeatureIncompat, old_inc | ext2::kIncompatRecover);
        wr_le32(sb + ext2::kSbChecksum, usr::crc32c(~0u, sb, ext2::kSbChecksum));
        uint8_t* jsb = log.at(0);
        abi::wr_be32(jsb + jbd2::kSbStart, abi::rd_be32(jsb + jbd2::kSbFirst));
        {
            constexpr uint32_t kZero = 0;
            uint32_t c = usr::crc32c(usr::crc32c(~0u, jsb, jbd2::kSbChecksum), &kZero, 4);
            c = usr::crc32c(c, jsb + jbd2::kSbChecksum + 4u, jbd2::kSbSize - jbd2::kSbChecksum - 4u);
            abi::wr_be32(jsb + jbd2::kSbChecksum, c);
        }
        uint8_t* fc = log.at(log.last + 1);
        memset(fc, 0, log.bs);
        uint32_t at = 0;
        // HEAD: features=0, tid=sequence
        abi::wr_le16(fc + at, jbd2::kFcHead); abi::wr_le16(fc + at + 2, 8);
        abi::wr_le32(fc + at + 4, 0); abi::wr_le32(fc + at + 8, log.sequence);
        at += 12;
        // INODE: update target_ino size and block count (8 sectors = 4096B)
        wr_le32(target_raw + ext2::kInoSize, static_cast<uint32_t>(sizeof(kFcPayload) - 1));
        wr_le32(target_raw + ext2::kInoBlocks, log.bs / 512u);
        abi::wr_le16(fc + at, jbd2::kFcInode); abi::wr_le16(fc + at + 2, 4 + 128);
        abi::wr_le32(fc + at + 4, target_ino);
        memcpy(fc + at + 8, target_raw, 128);
        at += 4 + 4 + 128;
        // ADD_RANGE: attach fc_data_blk at logical block 0 of target_ino
        abi::wr_le16(fc + at, jbd2::kFcAddRange); abi::wr_le16(fc + at + 2, 4 + 12);
        abi::wr_le32(fc + at + 4, target_ino);
        abi::wr_le32(fc + at + 8 + ext2::kExtBlock, 0);
        abi::wr_le16(fc + at + 8 + ext2::kExtLen, 1);
        abi::wr_le16(fc + at + 8 + ext2::kExtStartHi, static_cast<uint16_t>(fc_data_blk >> 32));
        abi::wr_le32(fc + at + 8 + ext2::kExtStartLo, static_cast<uint32_t>(fc_data_blk));
        at += 4 + 4 + 12;
        // LINK: parent=2, ino=target_ino, name="fc_added"
        abi::wr_le16(fc + at, jbd2::kFcLink); abi::wr_le16(fc + at + 2, 16);
        abi::wr_le32(fc + at + 4, ext2::kRootIno); abi::wr_le32(fc + at + 8, target_ino);
        memcpy(fc + at + 12, "fc_added", 8);
        at += 20;
        // UNLINK: parent=2, ino=target_ino, name="orig"
        abi::wr_le16(fc + at, jbd2::kFcUnlink); abi::wr_le16(fc + at + 2, 12);
        abi::wr_le32(fc + at + 4, ext2::kRootIno); abi::wr_le32(fc + at + 8, target_ino);
        memcpy(fc + at + 12, "orig", 4);
        at += 16;
        // TAIL: tid=sequence, crc32c
        abi::wr_le16(fc + at, jbd2::kFcTail); abi::wr_le16(fc + at + 2, static_cast<uint16_t>(log.bs - at - 4));
        abi::wr_le32(fc + at + 4, log.sequence);
        abi::wr_le32(fc + at + 8, usr::crc32c(0, fc, at + 8));

        // Test unsupported FC feature bit -> safely mounts read-only!
        {
            abi::wr_le32(fc + 4, 1);
            abi::wr_le32(fc + at + 8, usr::crc32c(0, fc, at + 8));
            Mounted m(true);
            CHECK(m.ok && m.fs->read_only != nullptr);
            abi::wr_le32(fc + 4, 0);
            abi::wr_le32(fc + at + 8, usr::crc32c(0, fc, at + 8));
        }
        // Valid FC -> replays cleanly, restores file contents, and passes e2fsck!
        {
            Mounted m(true);
            Ext2Fs& fs = *m.fs;
            CHECK(m.ok && fs.begin_write());
            CHECK(fs.dir_lookup(ext2::kRootIno, "fc_added", 8) == target_ino);
            CHECK(fs.dir_lookup(ext2::kRootIno, "orig", 4) == 0);
            uint8_t rraw[128]{};
            char rbuf[32]{};
            uint64_t next64 = 0;
            CHECK(fs.read_inode(target_ino, rraw));
            CHECK(fs.read_file(rraw, 0, rbuf, sizeof(kFcPayload) - 1, next64) == static_cast<int32_t>(sizeof(kFcPayload) - 1));
            CHECK(memcmp(rbuf, kFcPayload, sizeof(kFcPayload) - 1) == 0);
            CHECK(fs.unmount());
        }
        CHECK(check_image(path, why));
        if (fake::failed) fprintf(stderr, "ext4-fc-replay: %s\n", why.c_str());
        else unlink(path.c_str());
    }
}

// Damaged journals: any answer will do, as long as there is one.
void fuzz(uint32_t rounds) {
    const Log log;
    const bool v3 = (log.incompat & jbd2::kIncompatCsumV3) != 0;
    std::vector<uint32_t> used{0};
    for (const Log::Block& b : log.found) if (b.type) used.insert(used.end(), 3, b.pos); else used.push_back(b.pos);
    unsigned replayed = 0;
    for (uint32_t i = 0; i < rounds; ++i) {
        std::vector<std::pair<uint64_t, Bytes>> undo;
        g_disk.undo = &undo;
        for (uint32_t k = 1 + pick(6); k > 0; --k) {
            const uint32_t pos = used[pick(static_cast<uint32_t>(used.size()))];
            const uint32_t at = pick(3) ? pick(24) * 4 : pick(log.bs / 4) * 4;
            uint8_t value[4];
            const uint32_t old = abi::rd_be32(log.at(pos) + at);
            const uint32_t values[] = {static_cast<uint32_t>(g_rng()), old + 1, old - 1, old ^ (1u << pick(32)), pick(70000), 0, ~0u};
            abi::wr_be32(value, values[pick(7)]);
            g_disk.store(static_cast<uint64_t>(log.at(pos) - g_disk.mem) + at, value, 4);
        }
        // With valid checksums, more of it is believed.
        const auto seal = [&](uint32_t pos, uint32_t where, uint32_t crc) {
            uint8_t sum[4] = {};
            const uint64_t base = static_cast<uint64_t>(log.at(pos) - g_disk.mem);
            g_disk.store(base + where, sum, 4);
            abi::wr_be32(sum, usr::crc32c(crc, log.at(pos), pos ? log.bs : jbd2::kSbSize));
            g_disk.store(base + where, sum, 4);
        };
        if (v3 && pick(8)) {
            const uint32_t seed = usr::crc32c(~0u, log.at(0) + jbd2::kSbUuid, 16);
            seal(0, jbd2::kSbChecksum, ~0u);
            for (const Log::Block& b : log.found) if (b.type) seal(b.pos, b.type == jbd2::kCommit ? jbd2::kCommitCsum : log.bs - 4, seed);
        }
        {
            Mounted m(true);
            State s;
            if (m.ok) {
                (void)m.read_tree(s);
                if (m.fs->begin_write()) {
                    ++replayed;
                    const uint32_t ino = m.fs->alloc_inode();
                    if (ino) m.fs->free_inode(ino);
                    m.fs->journal.end_op();
                    (void)m.fs->unmount();
                }
            }
        }
        roll_back(undo);
        g_disk.undo = nullptr;
    }
    printf("%u damaged journals, %u of them replayed in part\n", rounds, replayed);
}

void test_volume(const Volume& v, uint32_t cuts) {
    const std::string path = image(v.name);
    if (!make_volume(path, v.options, v.size) || !open_image(path)) return CHECK(!"mke2fs");
    const Bytes empty(g_disk.mem, g_disk.mem + g_disk.bytes);
    std::vector<Event> trace;
    if (cuts) g_disk.trace = &trace;
    g_cache_pages = v.pages;

    Client c;
    c.may_fail = v.full;
    c.shm = 500;
    g_shm[500] = new Bytes(262144);
    c.now().names["lost+found"] = 1;
    {
        Mounted m(false);
        State s;
        CHECK(m.ok && m.read_tree(s));
        c.now().inodes[1] = s.inodes[s.names["lost+found"]];
        c.next_ino = 2;
    }
    g_crash = {};
    g_crash.on = v.crash_per != 0, g_crash.per = v.crash_per;
    std::thread server([] { ext2_server_start(0); });
    {
        std::unique_lock lk(g_lock);
        g_turn.wait(lk, [] { return g_idle; });
    }
    for (uint32_t i = 0; i < v.steps && fake::failed == 0; ++i) c.random_step(v.max_file);
    while (!c.open_files.empty()) c.close(c.open_files.begin()->first);
    const size_t end = trace.size();
    const auto last_op = static_cast<uint32_t>(c.states.size()) - 1;
    {
        std::unique_lock lk(g_lock); // the server ends with this request
        g_msg = {};
        g_msg.op = static_cast<uint32_t>(abi::OpCode::kWrite);
        g_msg.fid = kCtlFid;
        g_msg.client_id = 7;
        g_msg.len = 7;
        memcpy(g_msg.data, "unmount", 7);
        g_idle = false;
        g_have = true;
        g_turn.notify_all();
        g_turn.wait(lk, [] { return g_idle || g_ended; });
        if (!g_ended) {
            fprintf(stderr, "%s: not unmounted, status %d %s\n", v.name, g_status, g_klog.c_str());
            CHECK(!"unmounted");
            server.detach();
            return;
        }
    }
    server.join();
    CHECK(g_status == 7);
    if (g_crash.on) {
        printf("%s: blk-srv ended %u times, %u in a flush, %u in the flush of a commit, %u times in the replay, %u writes lost\n", v.name, g_crash.count,
               g_crash.in_flush, g_crash.commit_flush, g_crash.twice, g_crash.lost);
        CHECK(g_crash.count > 0 && g_crash.twice > 0 && g_crash.lost > 0 && (!v.journal || (g_crash.in_flush > 0 && g_crash.commit_flush > 0)));
        CHECK(g_blk.reconnects() >= g_crash.count);
        CHECK(!g_crash.dead);
        g_crash.on = false;
    }
    g_disk.trace = nullptr;

    std::string why;
    State s;
    {
        Mounted m(false);
        CHECK(m.ok && m.read_tree(s));
        CHECK((m.fs->feature_incompat & ext2::kIncompatRecover) == 0);
    }
    if (!v.full && !legal(s, c.states, last_op, last_op, why)) report(v.name, end, last_op, "unmounted: " + why);
    if (!check_image(path, why)) report(v.name, end, last_op, "unmounted, e2fsck: " + why);
    if (!v.full) { // the same content for another reader
        const std::string out = g_dir + "/" + v.name + ".files";
        CHECK(run("rm -rf " + out + " && mkdir " + out + " && /sbin/debugfs -R 'rdump / " + out + "' " + path + " >/dev/null 2>&1 && chmod -R u+rwx " + out) == 0);
        for (const auto& [name, ino] : c.now().names) {
            if (!c.is_file(c.now(), name)) continue;
            const Bytes& want = *c.now().inodes[ino].data;
            Bytes have(want.size() + 1);
            FILE* f = fopen((out + "/" + name).c_str(), "rb");
            const size_t n = f ? fread(have.data(), 1, have.size(), f) : 0;
            if (f) fclose(f);
            CHECK(n == want.size() && memcmp(have.data(), want.data(), n) == 0);
        }
        run("rm -rf " + out);
    }
    printf("%s: %u requests, %u refused, %zu writes and flushes, %.1f MiB\n", v.name, last_op, c.failures, trace.size(), static_cast<double>(g_disk.written) / 1048576);

    if (v.journal && fake::failed == 0 && cuts) {
        memcpy(g_disk.mem, empty.data(), empty.size());
        std::vector<size_t> at(cuts);
        for (size_t& x : at) x = pick(static_cast<uint32_t>(trace.size()) + 1);
        std::sort(at.begin(), at.end());
        size_t flushed = 0; // all before it is on the disk
        for (const size_t x : at) {
            size_t flush = x;
            while (flush > flushed && !trace[flush - 1].flush) --flush;
            for (; flushed < flush; ++flushed) if (!trace[flushed].flush) g_disk.store(trace[flushed].at, trace[flushed].data.data(), trace[flushed].data.size());
            cut_power(v, trace, flushed, x, c.states, path);
            if (fake::failed >= 5) break;
        }
        printf("%s: %u power cuts, %u of them in a commit block, %u of these refused by e2fsck\n", v.name, g_cuts, g_torn_commits, g_refused_commits);
        for (size_t end = trace.size() / 2; flushed < end || trace[flushed].op == trace[flushed - 1].op; ++flushed)
            if (!trace[flushed].flush) g_disk.store(trace[flushed].at, trace[flushed].data.data(), trace[flushed].data.size());
        fuzz(cuts * 2);
    }
    if (fake::failed == 0) unlink(path.c_str());
    unlink((path + ".copy").c_str());
}

[[noreturn]] void finish(const char* name) {
    const int rc = fake::result(name);
    fflush(stdout);
    _exit(rc);
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) return fprintf(stderr, "usage: %s directory [volume|all] [cuts] [seed]\n", argv[0]), 2;
    g_dir = argv[1];
    mkdir(g_dir.c_str(), 0755);
    const std::string only = argc > 2 ? argv[2] : "all";
    const auto cuts = static_cast<uint32_t>(argc > 3 ? atoi(argv[3]) : 200);
    const auto seed = static_cast<uint32_t>(argc > 4 ? atoi(argv[4]) : 1);
    fake::handler = kernel;
    // The server keeps its state in static objects, so each volume has a process.
    int failed = 0, known = 0;
    for (const Volume& v : kVolumes) {
        if (only != "all" && only != v.name) continue;
        ++known;
        if (fork()) continue;
        g_rng.seed(seed);
        test_volume(v, cuts);
        finish(v.name);
    }
    for (const Format& f : kFormats) {
        if (only != "all" && only != f.name) continue;
        ++known;
        if (fork()) continue;
        g_rng.seed(seed);
        test_format(f);
        finish(f.name);
    }
    for (const auto& v : kShapes) {
        if (only != "all" && only != v.name) continue;
        ++known;
        if (fork()) continue;
        g_rng.seed(seed);
        test_shapes(v.name, v.options);
        finish(v.name);
    }
    if (only == "all" || only == "ext4-features") {
        ++known;
        if (!fork()) {
            g_rng.seed(seed);
            test_ext4_features();
            finish("ext4-features");
        }
    }
    for (int status = 0; wait(&status) > 0;) {
        failed += status != 0;
        if (WIFSIGNALED(status)) printf("ended by signal %d\n", WTERMSIG(status));
    }
    if (!known) return fprintf(stderr, "no such volume\n"), 2;
    printf("ext4-journal: %d of %d failed\n", failed, known);
    return failed != 0;
}
