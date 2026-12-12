#include "../common/ring_client.h"

namespace {

uintptr_t init_shm_va() {
#if __SIZEOF_POINTER__ == 8
    return 0x0000001000090000ULL;
#else
    return 0x10090000U;
#endif
}

struct ManagedSvc {
    const char* name;
    uint32_t    caps;
    int32_t     pid;
};

bool str_eq(const char* a, const char* b) {
    while (*a && *b) {
        if (*a++ != *b++) return false;
    }
    return *a == '\0' && *b == '\0';
}

bool starts_with(const char* s, const char* pfx) {
    while (*pfx) {
        if (*s++ != *pfx++) return false;
    }
    return true;
}

int32_t spawn_with_caps(abi::IoRing& ring, const char* name, uint32_t caps, uint32_t op_flags) {
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kSpawn, caps,
                                reinterpret_cast<uintptr_t>(name),
                                static_cast<uint32_t>(usr::cstr_len(name)),
                                op_flags, 10);
    return usr::ring_call(ring, sq);
}

int32_t find_live_pid(abi::IoRing& ring, const char* name, int32_t fallback) {
    const int32_t pfd = usr::p9_open(ring, "/proc/ps", abi::kOpenRead);
    if (pfd < 0) return fallback;
    char buf[256]{};
    const int32_t n = usr::p9_read(ring, pfd, buf, sizeof(buf) - 1);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(pfd), 0, 0, 0, 28));
    if (n <= 0) return fallback;
    buf[n] = '\0';
    // Format: "#<id> <name> <state> ..."
    int32_t found = fallback;
    for (int32_t i = 0; i < n; ++i) {
        if (buf[i] != '#') continue;
        ++i;
        int32_t id = 0;
        while (i < n && buf[i] >= '0' && buf[i] <= '9') {
            id = id * 10 + (buf[i++] - '0');
        }
        while (i < n && buf[i] == ' ') ++i;
        size_t j = 0;
        while (name[j] != '\0' && i + static_cast<int32_t>(j) < n && buf[i + static_cast<int32_t>(j)] == name[j]) {
            ++j;
        }
        if (name[j] == '\0' && i + static_cast<int32_t>(j) < n && buf[i + static_cast<int32_t>(j)] == ' ') {
            const char st = (i + static_cast<int32_t>(j) + 1 < n) ? buf[i + static_cast<int32_t>(j) + 1] : 'Z';
            if (st != 'Z') found = id;
        }
    }
    return found;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    ManagedSvc svcs[5] = {
        {"cons-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"blk-srv",   abi::kCapBlk | abi::kCapServer,     -1},
        {"fs-srv",    abi::kCapServer,                    -1},
        {"net-srv",   abi::kCapNet | abi::kCapServer,     -1},
        {"tmpfs-srv", abi::kCapServer,                    -1},
    };
    ManagedSvc daemons[8] = {
        {"syslogd",  abi::kCapBind, -1},
        {"httpd",    abi::kCapBind, -1},
        {"rshd",     0u, -1},
        {"ext2-srv", abi::kCapServer, -1},
        {"devmgr",   abi::kCapServer | abi::kCapSpawn, -1},
        {"hid-srv",  abi::kCapConsole | abi::kCapServer, -1},
        {"fb-srv",   abi::kCapConsole | abi::kCapServer, -1},
        {"snd-srv",  abi::kCapConsole | abi::kCapServer, -1},
    };

    // 1. Bring up core user-space servers with least-privilege capability delegation.
    for (size_t i = 0; i < 4; ++i) {
        svcs[i].pid = spawn_with_caps(ring, svcs[i].name, svcs[i].caps, abi::kSpawnServer);
    }

    // 2. On SMP, Core 1 already runs tmpfs-srv (#5); on UP, spawn tmpfs-srv (#5) here.
    const int32_t probe = usr::p9_open(ring, "/tmp/note", abi::kOpenRead);
    if (probe >= 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(probe), 0, 0, 0, 11));
        svcs[4].pid = 5;
    } else {
        svcs[4].pid = spawn_with_caps(ring, svcs[4].name, svcs[4].caps, abi::kSpawnServer);
    }

#if defined(KRNL_GUI) || defined(KRNL_INTERACTIVE)
    // Make the disk-backed utilities available to the interactive shell.
    daemons[3].pid = spawn_with_caps(ring, daemons[3].name, daemons[3].caps, abi::kSpawnServer);
#endif

#ifdef KRNL_GUI
    // Graphical desktop/terminal boot: start the devices, then fbterm (-> sh over PTY).
    daemons[5].pid = spawn_with_caps(ring, daemons[5].name, daemons[5].caps, abi::kSpawnServer);
    daemons[6].pid = spawn_with_caps(ring, daemons[6].name, daemons[6].caps, abi::kSpawnServer);
    (void)spawn_with_caps(ring, "fbterm", abi::kCapSpawn | abi::kCapBind, 0);
#else
    // 3. Spawn initial client workloads (hello=#6 + Plan 9 shell sh=#7) in a single atomic ring batch
    // so hello (#6) cannot preempt init and claim PID #7 before sh is spawned on slower targets.
    {
        static constexpr char kHello[] = "hello";
        static constexpr char kSh[] = "sh";
        abi::Sqe s1 = usr::make_sqe(abi::OpCode::kSpawn, abi::kCapSpawn | abi::kCapBind,
                                    reinterpret_cast<uintptr_t>(kHello), sizeof(kHello) - 1, 0, 10);
        abi::Sqe s2 = usr::make_sqe(abi::OpCode::kSpawn, abi::kCapSuper | abi::kCapSpawn | abi::kCapBind,
                                    reinterpret_cast<uintptr_t>(kSh), sizeof(kSh) - 1, 0, 11);
        usr::ring_push(ring, s1);
        usr::ring_push(ring, s2);
        abi::sys_ring_enter(&ring, 0);
        ring.cq_head = ring.cq_tail;
    }
#endif

    // 4. Serve /proc/svc for live service inspection and supervised restarts.
    static constexpr char kSvcPath[] = "/proc/svc";
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0,
                                                          reinterpret_cast<uintptr_t>(kSvcPath),
                                                          sizeof(kSvcPath) - 1, 0, 12));
    if (ep < 0) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    uint32_t restarts = 0;
    abi::IpcMsg msg{};
    char reply_buf[192];
    usr::ShmCache shm_cache{};
    shm_cache.init(init_shm_va());
    bool has_reply = false;
    uint32_t reply_req_id = 0;
    uint32_t reply_status = 0;
    uintptr_t reply_addr = 0;
    uint32_t reply_len = 0;

    for (;;) {
        const int32_t r = usr::ipc_reply_and_recv(ring, static_cast<uint32_t>(ep), &msg,
                                                  has_reply, reply_req_id, reply_status,
                                                  reply_addr, reply_len);
        has_reply = false;
        reply_addr = 0;
        reply_len = 0;
        if (r <= 0) continue;

        if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            size_t pos = 0;
            for (size_t i = 0; i < 5; ++i) {
                if (i > 0 && pos + 1 < sizeof(reply_buf)) reply_buf[pos++] = ' ';
                pos = usr::append_str(reply_buf, pos, svcs[i].name);
                pos = usr::append_str(reply_buf, pos, ":#");
                pos = usr::append_uint(reply_buf, pos, static_cast<uint64_t>(svcs[i].pid >= 0 ? svcs[i].pid : 0));
            }
            pos = usr::append_str(reply_buf, pos, " restarts=");
            pos = usr::append_uint(reply_buf, pos, restarts);
            for (size_t i = 0; i < 3; ++i) {
                if (daemons[i].pid >= 0 && pos + 20 < sizeof(reply_buf)) {
                    reply_buf[pos++] = ' ';
                    pos = usr::append_str(reply_buf, pos, daemons[i].name);
                    pos = usr::append_str(reply_buf, pos, ":#");
                    pos = usr::append_uint(reply_buf, pos, static_cast<uint64_t>(daemons[i].pid));
                }
            }
            reply_buf[pos] = '\0';
            if (msg.shm_id != 0) {
                char* base = shm_cache.map(ring, msg.shm_id);
                if (base) {
                    char* dst = base + msg.shm_offset;
                    const size_t n = pos < msg.len ? pos : msg.len;
                    for (size_t i = 0; i < n; ++i) dst[i] = reply_buf[i];
                    if (n < msg.len) dst[n] = '\0';
                }
                has_reply = true;
                reply_req_id = msg.req_id;
                reply_status = static_cast<uint32_t>(pos);
            } else {
                has_reply = true;
                reply_req_id = msg.req_id;
                reply_addr = reinterpret_cast<uintptr_t>(reply_buf);
                reply_len = static_cast<uint32_t>(pos);
                reply_status = static_cast<uint32_t>(pos);
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            char cmd[64];
            size_t clen = 0;
            if (msg.shm_id != 0) {
                char* base = shm_cache.map(ring, msg.shm_id);
                if (base) {
                    const char* src = base + msg.shm_offset;
                    clen = msg.len < sizeof(cmd) - 1 ? msg.len : sizeof(cmd) - 1;
                    for (size_t i = 0; i < clen; ++i) cmd[i] = src[i];
                }
            } else {
                clen = msg.len < sizeof(cmd) - 1 ? msg.len : sizeof(cmd) - 1;
                for (size_t i = 0; i < clen; ++i) cmd[i] = msg.data[i];
            }
            while (clen > 0 && (cmd[clen - 1] == '\n' || cmd[clen - 1] == '\r' || cmd[clen - 1] == ' ')) {
                --clen;
            }
            cmd[clen] = '\0';

            if (starts_with(cmd, "restart ")) {
                const char* target = cmd + 8;
                for (size_t i = 0; i < 5; ++i) {
                    if (str_eq(svcs[i].name, target)) {
                        const int32_t live_pid = find_live_pid(ring, svcs[i].name, svcs[i].pid);
                        if (live_pid >= 0) {
                            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill,
                                                               static_cast<uint32_t>(live_pid), 0, 0, 0, 24));
                            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait,
                                                               static_cast<uint32_t>(live_pid), 0, 0, 0, 25));
                        }
                        svcs[i].pid = spawn_with_caps(ring, svcs[i].name, svcs[i].caps, abi::kSpawnServer);
                        ++restarts;
                        break;
                    }
                }
            } else if (starts_with(cmd, "start ")) {
                const char* target = cmd + 6;
                for (size_t i = 0; i < 8; ++i) {
                    if (str_eq(daemons[i].name, target)) {
                        const int32_t live_pid = (daemons[i].pid >= 0)
                                                     ? find_live_pid(ring, daemons[i].name, daemons[i].pid)
                                                     : -1;
                        if (live_pid < 0) {
                            const uint32_t fl = ((daemons[i].caps & abi::kCapServer) != 0) ? abi::kSpawnServer : 0u;
                            daemons[i].pid = spawn_with_caps(ring, daemons[i].name, daemons[i].caps, fl);
                        }
                        break;
                    }
                }
            } else if (starts_with(cmd, "stop ")) {
                const char* target = cmd + 5;
                for (size_t i = 0; i < 8; ++i) {
                    if (str_eq(daemons[i].name, target)) {
                        if (daemons[i].pid >= 0) {
                            const int32_t live_pid = find_live_pid(ring, daemons[i].name, daemons[i].pid);
                            if (live_pid >= 0) {
                                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill,
                                                                   static_cast<uint32_t>(live_pid), 0, 0, 0, 24));
                                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait,
                                                                   static_cast<uint32_t>(live_pid), 0, 0, 0, 25));
                            }
                            daemons[i].pid = -1;
                        }
                        break;
                    }
                }
            }
            if (msg.req_id != 0) {
                has_reply = true;
                reply_req_id = msg.req_id;
                reply_status = abi::kErrOk;
            }
        } else if (msg.req_id != 0) {
            has_reply = true;
            reply_req_id = msg.req_id;
            reply_status = abi::kErrOk;
        }
    }
}
