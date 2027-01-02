// Minimal user-space hello world verification program
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/pci.h"
#include "common/file_position.h"
#include "common/ring_client.h"
#include "usr/usr.h"

namespace {

alignas(16) uint8_t g_sig_stack[4096];
volatile uint32_t g_sig_usr1 = 0;
volatile uint32_t g_sig_alrm = 0;

void test_sig_handler(uintptr_t sig) {
    if (sig == abi::kSigUsr1) g_sig_usr1 = 1;
    else if (sig == abi::kSigAlrm) g_sig_alrm = 1;
    abi::IoRing sring;
    usr::ring_init(sring);
    usr::ring_push(sring, usr::make_sqe(abi::OpCode::kSigReturn, 0, 0, 0, 0, 99));
    abi::sys_ring_enter(&sring, 0);
    for (;;) {}
}

[[gnu::noinline]] uint32_t grow_stack_sum(uint32_t depth) {
    volatile uint8_t frame[2048];
    for (size_t i = 0; i < sizeof(frame); i += 512) {
        frame[i] = static_cast<uint8_t>(depth);
    }
    if (depth == 0) {
        return static_cast<uint32_t>(frame[0]);
    }
    const uint32_t sub = grow_stack_sum(depth - 1u);
    return sub + static_cast<uint32_t>(frame[(depth & 3u) * 512u]);
}

[[gnu::noinline]] bool deep_stack_syscall_ok(abi::IoRing& ring) {
    // 72 KiB stack buffer (untouched): kernel copy_to_user must demand-fault the lazy stack page.
    char deep_buf[72u * 1024u];
    const int32_t fd = usr::p9_open(ring, "/proc/cwd", abi::kOpenRead);
    if (fd < 0) return false;
    const int32_t n = usr::p9_read(ring, fd, &deep_buf[0], 64u);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 95));
    return n > 0 && deep_buf[0] == '/';
}

uint32_t parse_proc_field(abi::IoRing& ring, const char* path, const char* key) {
    const int32_t fd = usr::p9_open(ring, path, abi::kOpenRead);
    if (fd < 0) return 0;
    char buf[512]{};
    const int32_t n = usr::p9_read(ring, fd, buf, sizeof(buf) - 1);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 90));
    if (n <= 0) return 0;
    const size_t klen = usr::cstr_len(key);
    for (int32_t i = 0; i + static_cast<int32_t>(klen) < n; ++i) {
        bool match = true;
        for (size_t j = 0; j < klen; ++j) {
            if (buf[i + static_cast<int32_t>(j)] != key[j]) { match = false; break; }
        }
        if (match) {
            uint32_t v = 0;
            for (int32_t p = i + static_cast<int32_t>(klen); p < n && buf[p] >= '0' && buf[p] <= '9'; ++p) {
                v = v * 10u + static_cast<uint32_t>(buf[p] - '0');
            }
            return v;
        }
    }
    return 0;
}

uint32_t parse_meminfo_field(abi::IoRing& ring, const char* key) {
    return parse_proc_field(ring, "/proc/meminfo", key);
}

#if (defined(__sparc__) && defined(__arch64__)) || defined(__alpha__)
constexpr uintptr_t kVmPage = 8192u;
#else
constexpr uintptr_t kVmPage = 4096u;
#endif
constexpr uint32_t kVmRw = abi::kProtRead | abi::kProtWrite;

bool vm_map(abi::IoRing& ring, size_t len, uint32_t flags, uintptr_t* out, uintptr_t hint = 0) {
    uint64_t va = 0;
    abi::Sqe mp = usr::make_sqe(abi::OpCode::kMap, 0, hint, static_cast<uint32_t>(len), flags, 300);
    mp.aux[0] = reinterpret_cast<uintptr_t>(&va);
    const bool ok = usr::ring_call(ring, mp) == 0 && va != 0;
    *out = static_cast<uintptr_t>(va);
    return ok;
}

bool vm_unmap(abi::IoRing& ring, uintptr_t va, size_t len) {
    return usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va, static_cast<uint32_t>(len), 0, 301)) == 0;
}

int32_t vm_wait(abi::IoRing& ring, int32_t tid) {
    int32_t rc = abi::kErrAgain;
    while (rc == abi::kErrAgain) {
        rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(tid), 0, 0, 0, 302));
    }
    return rc;
}

struct VmStressStats {
    uint64_t churn_bytes;
    size_t chunk;
    size_t maps;
    uint32_t shm;
    uint32_t shm_auto;
    uint32_t shm_hi;
    uint32_t cycles;
};

// Lazy map/unmap of one chunk until `total` bytes went through; first fit must reuse the same VA.
uint32_t vm_stress_churn(abi::IoRing& ring, size_t chunk, uint64_t total, uint32_t flags, VmStressStats& st) {
    uintptr_t first = 0;
    for (uint64_t sum = 0; sum < total; sum += chunk) {
        uintptr_t va = 0;
        if (!vm_map(ring, chunk, flags, &va)) return 1;
        if (first == 0) first = va;
        if (va != first) return 2;
        const size_t step = (flags & abi::kMapLazy) ? chunk - kVmPage : kVmPage;
        for (size_t off = 0; off < chunk; off += step) {
            auto* p = reinterpret_cast<volatile uint32_t*>(va + off);
            if (*p != 0) return 3;
            *p = 0x5A5A0000u | static_cast<uint32_t>(off >> 12);
        }
        if (!vm_unmap(ring, va, chunk)) return 4;
        st.churn_bytes += chunk;
    }
    return 0;
}

// More concurrent guarded mappings than the former fixed VMA table; freed holes must be refilled in order.
uint32_t vm_stress_many(abi::IoRing& ring, VmStressStats& st) {
    constexpr size_t kMax = 256;
    uintptr_t vas[kMax];
    size_t n = 0;
    while (n < kMax && vm_map(ring, kVmPage, kVmRw | abi::kMapLazy | abi::kMapGuard, &vas[n])) {
        *reinterpret_cast<volatile uint8_t*>(vas[n]) = static_cast<uint8_t>(n);
        ++n;
    }
    st.maps = n;
    uint32_t rc = (n < 64) ? 10u : 0u;
    for (size_t i = 0; rc == 0 && i < n; ++i) {
        if (*reinterpret_cast<volatile uint8_t*>(vas[i]) != static_cast<uint8_t>(i)) rc = 11;
    }
    for (size_t i = 1; rc == 0 && i < n; i += 2) {
        if (!vm_unmap(ring, vas[i], kVmPage)) rc = 12;
    }
    for (size_t i = 1; rc == 0 && i < n; i += 2) {
        uintptr_t va = 0;
        if (!vm_map(ring, kVmPage, kVmRw | abi::kMapLazy | abi::kMapGuard, &va) || va != vas[i]) rc = 13;
        else if (*reinterpret_cast<volatile uint8_t*>(va) != 0) rc = 14;
    }
    for (size_t i = 0; i < n; ++i) vm_unmap(ring, vas[i], kVmPage);
    if (rc != 0) return rc;

    // Hole punch (VMA split), partial protect, fixed-address refill and remap growth.
    uintptr_t va = 0, hole = 0;
    if (!vm_map(ring, 4 * kVmPage, kVmRw, &va)) return 15;
    for (size_t p = 0; p < 4; ++p) *reinterpret_cast<volatile uint32_t*>(va + p * kVmPage) = 0xC0DE0000u + p;
    if (!vm_unmap(ring, va + kVmPage, 2 * kVmPage)) return 16;
    if (*reinterpret_cast<volatile uint32_t*>(va) != 0xC0DE0000u ||
        *reinterpret_cast<volatile uint32_t*>(va + 3 * kVmPage) != 0xC0DE0003u) return 17;
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kProtect, 0, va, kVmPage, abi::kProtRead, 303)) != 0) return 18;
    if (!vm_map(ring, kVmPage, kVmRw | abi::kMapLazy, &hole, va + kVmPage) || hole != va + kVmPage) return 19;
    *reinterpret_cast<volatile uint32_t*>(hole) = 1u;
    if (!vm_unmap(ring, va, 4 * kVmPage)) return 20;

    if (!vm_map(ring, 2 * kVmPage, kVmRw | abi::kMapLazy, &va)) return 21;
    *reinterpret_cast<volatile uint32_t*>(va) = 0xFEEDu;
    uint64_t nva = 0;
    abi::Sqe rm = usr::make_sqe(abi::OpCode::kRemap, 0, va, 2 * kVmPage, 0, 304);
    rm.aux[0] = 16 * kVmPage;
    rm.aux[1] = reinterpret_cast<uintptr_t>(&nva);
    if (usr::ring_call(ring, rm) != 0 || nva == 0) return 22;
    const uintptr_t g = static_cast<uintptr_t>(nva);
    if (*reinterpret_cast<volatile uint32_t*>(g) != 0xFEEDu ||
        *reinterpret_cast<volatile uint32_t*>(g + 15 * kVmPage) != 0) return 23;
    if (!vm_unmap(ring, g, 16 * kVmPage)) return 24;
    return 0;
}

// More live SHM objects than the former global table and one object larger than its page cap.
uint32_t vm_stress_shm(abi::IoRing& ring, VmStressStats& st) {
    constexpr uint32_t kCount = 80, kBigPages = 32;
    int32_t ids[kCount];
    uintptr_t base = 0, big = 0;
    if (!vm_map(ring, kCount * kVmPage, kVmRw | abi::kMapLazy, &base) || !vm_unmap(ring, base, kCount * kVmPage)) return 30;
    uint32_t made = 0, rc = 0;
    for (; made < kCount; ++made) {
        ids[made] = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kVmPage, 0, 305));
        if (ids[made] <= 0) {
            rc = 31;
            break;
        }
        const uintptr_t va = base + made * kVmPage;
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmMap, static_cast<uint32_t>(ids[made]), va, kVmPage, 0, 306)) != 0) {
            rc = 32;
            ++made;
            break;
        }
        *reinterpret_cast<volatile int32_t*>(va) = ids[made];
    }
    for (uint32_t i = 0; rc == 0 && i < made; ++i) {
        if (*reinterpret_cast<volatile int32_t*>(base + i * kVmPage) != ids[i]) rc = 33;
    }
    for (uint32_t i = 0; i < made; ++i) {
        if (ids[i] > 0 && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, static_cast<uint32_t>(ids[i]), 0, 0, 0, 307)) != 0 && rc == 0) rc = 34;
    }
    st.shm = made;
    if (rc != 0) return rc;

    const int32_t bid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kBigPages * kVmPage, 0, 308));
    if (bid <= 0) return 35;
    if (!vm_map(ring, kBigPages * kVmPage, kVmRw | abi::kMapLazy, &big) || !vm_unmap(ring, big, kBigPages * kVmPage) ||
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmMap, static_cast<uint32_t>(bid), big, kBigPages * kVmPage, 0, 309)) != 0) {
        rc = 36;
    } else {
        auto* last = reinterpret_cast<volatile uint32_t*>(big + (kBigPages - 1) * kVmPage);
        if (*last != 0) rc = 37;
        *last = 0xB16u;
    }
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, static_cast<uint32_t>(bid), 0, 0, 0, 310)) != 0 && rc == 0) rc = 38;
    return rc;
}

int32_t vm_io_retry(abi::IoRing& ring, const abi::Sqe& sqe) {
    int32_t rc = abi::kErrAgain;
    for (uint32_t tries = 0; rc == abi::kErrAgain && tries < 2000; ++tries) rc = usr::ring_call(ring, sqe);
    return rc;
}

// Moves len bytes between tmpfs (/tmp/note) and SHM object sid through the server's client mapping.
int32_t vm_tmpfs_io(abi::IoRing& ring, bool write, uint32_t sid, uint32_t len) {
    static constexpr char kNote[] = "/tmp/note";
    const uint32_t oflags = write ? abi::kOpenWrite | abi::kOpenTrunc : abi::kOpenRead;
    int32_t fd = abi::kErrAgain;
    for (uint32_t tries = 0; fd == abi::kErrAgain && tries < 2000; ++tries) fd = usr::p9_open(ring, kNote, oflags);
    if (fd < 0) return fd;
    abi::Sqe io = usr::make_sqe(write ? abi::OpCode::kWrite : abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, len, 0, 320);
    io.flags = abi::kSqeFlagShm | (write ? abi::kSqeFlagWaitReply : 0);
    io.aux[0] = sid;
    const int32_t n = vm_io_retry(ring, io);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 321));
    return n;
}

// Kernel-placed SHM mappings for ids far above the former 64-entry tables, checked
// through a server (tmpfs client window) and a forked child's own kernel-chosen VAs.
uint32_t vm_stress_shm_auto(abi::IoRing& ring, VmStressStats& st) {
    constexpr uint32_t kCount = 256, kChild = 64, kMsg = 48;
    uint32_t ids[kCount];
    usr::ShmVaMap map;
    uint32_t made = 0, hi = 0, rc = 0;
    for (; made < kCount; ++made) {
        const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kVmPage, 0, 322));
        if (id <= 0) {
            rc = 60;
            break;
        }
        ids[made] = static_cast<uint32_t>(id);
        char* va = map.map(ring, ids[made], kVmPage, (made % 8u) == 0 ? abi::kMapGuard : 0u);
        if (!va) {
            usr::shm_unmap(ring, ids[made]);
            rc = 61;
            break;
        }
        reinterpret_cast<volatile uint32_t*>(va)[0] = ids[made] ^ 0x5A000000u;
        reinterpret_cast<volatile uint32_t*>(va + kVmPage)[-1] = ~ids[made];
        if (ids[made] > hi) hi = ids[made];
    }
    st.shm_auto = made;
    st.shm_hi = hi;
    if (rc == 0 && hi <= 200u) rc = 62;
    // Distinct, non-overlapping VAs; nothing may sit in a guard page.
    for (uint32_t i = 0; rc == 0 && i < made; ++i) {
        const uintptr_t a = map.find(ids[i]);
        const uintptr_t a_end = a + ((i % 8u) == 0 ? 2u : 1u) * kVmPage;
        if (a == 0 || usr::shm_map(ring, ids[i], kVmPage) != a) rc = 63;
        for (uint32_t j = 0; rc == 0 && j < made; ++j) {
            const uintptr_t b = map.find(ids[j]);
            if (j != i && b >= a && b < a_end) rc = 64;
        }
        const auto* p = reinterpret_cast<const volatile uint32_t*>(a);
        if (rc == 0 && (p[0] != (ids[i] ^ 0x5A000000u) || p[kVmPage / 4u - 1u] != ~ids[i])) rc = 65;
    }
    // Server path: tmpfs maps the two highest ids into its client window; /tmp/note is restored afterwards.
    if (rc == 0) {
        const uint32_t wid = ids[made - 1u], rid = ids[made - 2u];
        char* w = reinterpret_cast<char*>(map.find(wid));
        char* r = reinterpret_cast<char*>(map.find(rid));
        char saved[256];
        const int32_t sn = vm_tmpfs_io(ring, false, rid, sizeof(saved) - 1u);
        for (int32_t i = 0; i < sn; ++i) saved[i] = r[i];
        for (uint32_t i = 0; i < kMsg; ++i) w[i] = static_cast<char>('A' + (wid + i) % 26u);
        for (uint32_t i = 0; i < kMsg; ++i) r[i] = 0;
        if (sn < 0 || vm_tmpfs_io(ring, true, wid, kMsg) != static_cast<int32_t>(kMsg) ||
            vm_tmpfs_io(ring, false, rid, kMsg) != static_cast<int32_t>(kMsg)) {
            rc = 66;
        }
        for (uint32_t i = 0; rc == 0 && i < kMsg; ++i) {
            if (r[i] != w[i]) rc = 67;
        }
        for (int32_t i = 0; i < sn; ++i) w[i] = saved[i];
        if (sn > 0 && vm_tmpfs_io(ring, true, wid, static_cast<uint32_t>(sn)) != sn && rc == 0) rc = 68;
    }
    // Fork path: the child maps the next highest ids at kernel-chosen VAs and answers in place.
    if (rc == 0) {
        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 323));
        if (pid == 0) {
            uint32_t crc = 0;
            for (uint32_t i = made - 2u - kChild; crc == 0 && i < made - 2u; ++i) {
                auto* p = reinterpret_cast<volatile uint32_t*>(usr::shm_map(ring, ids[i], kVmPage));
                if (!p || p[0] != (ids[i] ^ 0x5A000000u)) crc = 1;
                else p[1] = ids[i] * 7u;
                usr::shm_unmap(ring, ids[i]);
            }
            usr::queue_exit(ring, crc);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        if (pid < 0 || vm_wait(ring, pid) != 0) rc = 69;
        for (uint32_t i = made - 2u - kChild; rc == 0 && i < made - 2u; ++i) {
            if (reinterpret_cast<const volatile uint32_t*>(map.find(ids[i]))[1] != ids[i] * 7u) rc = 70;
        }
    }
    map.unmap_all(ring);
    if (rc == 0 && map.size() != 0) rc = 71;
    return rc;
}

// Spawn/exit and fork/exit cycles; address spaces, VMA lists and page tables must all be returned.
uint32_t vm_stress_cycles(abi::IoRing& ring, uint32_t n, VmStressStats& st) {
    static constexpr char kMod[] = "hello";
    for (uint32_t i = 0; i < n; ++i) {
        const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>(kMod),
                                                              sizeof(kMod) - 1, 2u, 311));
        if (tid < 0 || vm_wait(ring, tid) != 0) return 40;
        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 312));
        if (pid == 0) {
            usr::queue_exit(ring, 0u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        if (pid < 0 || vm_wait(ring, pid) != 0) return 41;
        ++st.cycles;
    }
    return 0;
}

// Free pages within 64 of want before timeout_ms, polled every 10 ms
bool vm_free_back(abi::IoRing& ring, uint32_t want, uint32_t timeout_ms) {
    for (uint32_t ms = 0;; ms += 10) {
        if (parse_meminfo_field(ring, "free_pages=") + 64u >= want) return true;
        if (ms >= timeout_ms) return false;
        usr::sleep_ms(ring, 10u);
    }
}

// Killed and faulting children give back their pages before anyone reaps them; the reap still reports the code.
uint32_t vm_stress_unreaped(abi::IoRing& ring, size_t bytes) {
    const uint32_t pages = static_cast<uint32_t>(bytes / kVmPage);
    int32_t pids[2] = {-1, -1};
    for (uint32_t k = 0; k < 2; ++k) {
        const uint32_t free0 = parse_meminfo_field(ring, "free_pages=");
        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 315));
        if (pid == 0) {
            uintptr_t va = 0;
            if (vm_map(ring, bytes, kVmRw, &va))
                for (size_t o = 0; o < bytes; o += kVmPage) reinterpret_cast<volatile uint8_t*>(va)[o] = 1;
            if (k == 1) *reinterpret_cast<volatile uint32_t*>(kVmPage / 2) = 1; // user fault: killed
            for (;;) usr::sleep_ms(ring, 500u);
        }
        if (pid < 0) return 80;
        pids[k] = pid;
        if (k == 0) {
            uint32_t ms = 0;
            while (parse_meminfo_field(ring, "free_pages=") + pages > free0 + 64u && ms < 2000) // others free some, too
                usr::sleep_ms(ring, 10u), ms += 10;
            if (ms >= 2000) return 81;
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill, static_cast<uint32_t>(pid), 0, 0, 0, 318)) != 0)
                return 82;
        }
        if (!vm_free_back(ring, free0, 2000)) return 83 + k;
    }
    if (vm_wait(ring, pids[0]) != 137 || vm_wait(ring, pids[1]) < 128) return 85;
    return 0;
}

uint32_t vm_stress_round(abi::IoRing& ring, size_t chunk, uint64_t churn_total, uint32_t cycles, VmStressStats& st) {
    uint32_t rc = vm_stress_churn(ring, chunk, churn_total, kVmRw | abi::kMapLazy, st);
    const size_t eager = (chunk / 2 < 2u * 1024u * 1024u) ? chunk / 2 : 2u * 1024u * 1024u;
    if (rc == 0) rc = vm_stress_churn(ring, eager, 32u * static_cast<uint64_t>(eager), kVmRw, st);
    if (rc == 0) rc = vm_stress_many(ring, st);
    if (rc == 0) rc = vm_stress_shm(ring, st);
    if (rc == 0) rc = vm_stress_shm_auto(ring, st);
    if (rc == 0) rc = vm_stress_cycles(ring, cycles, st);
    if (rc == 0) rc = vm_stress_unreaped(ring, chunk < 2u * 1024u * 1024u ? chunk : 2u * 1024u * 1024u);
    return rc;
}

// Memory that the kernel or a server keeps after the reader of a file is done with it, or was killed: a bit for each kind.
uint32_t lost_memory(abi::IoRing& ring) {
    static constexpr const char* kFiles[] = {"/proc/svc", "/dev/blk0"}; // of servers that keep clients' memory mapped
    constexpr uint32_t kRounds = 40, kMay = 12; // others run at the same time
    uint32_t bad = 0;
    auto read_new = [&](const char* path) {
        const int32_t fd = usr::p9_open(ring, path, abi::kOpenRead);
        if (fd < 0) return false;
        usr::SharedPage page(ring);
        const bool ok = page.read(fd, 0) > 0;
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 90));
        return ok;
    };
    auto sampling = [&](const char* on) {
        const int32_t fd = usr::p9_open(ring, "/proc/perf", abi::kOpenWrite);
        const uint32_t len = static_cast<uint32_t>(usr::cstr_len(on));
        const bool ok = fd >= 0 && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                                                      reinterpret_cast<uintptr_t>(on), len, 0, 91)) > 0;
        if (fd >= 0) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 92));
        return ok;
    };
    const bool sampled = sampling("on 4096");
    uint32_t before = parse_meminfo_field(ring, "kernel_pages=");
    for (uint32_t i = 0; i < kRounds; ++i) (void)parse_proc_field(ring, "/proc/perf", "ticks=");
    if (!sampled || !before || parse_meminfo_field(ring, "kernel_pages=") > before + kMay) bad |= 1u;
    if (!sampling("off")) bad |= 1u;

    for (size_t f = 0; f < sizeof(kFiles) / sizeof(kFiles[0]); ++f) {
        if (!read_new(kFiles[f]) && f == 0) bad |= 2u;
        before = parse_meminfo_field(ring, "shm_active=");
        for (uint32_t i = 0; i < kRounds; ++i) (void)read_new(kFiles[f]);
        if (parse_meminfo_field(ring, "shm_active=") > before + kMay) bad |= 2u << f;
    }

    before = parse_meminfo_field(ring, "shm_active=");
    for (uint32_t i = 0; i < kRounds; ++i) {
        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 93));
        if (pid == 0) for (;;) (void)read_new(kFiles[0]);
        if (pid < 0) return bad | 8u;
        usr::sleep_ms(ring, 2u + i % 3u);
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kKill, static_cast<uint32_t>(pid), 0, 0, 0, 94));
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 95));
    }
    if (parse_meminfo_field(ring, "shm_active=") > before + kMay) bad |= 8u;
    return bad;
}

// VM scalability stress: VA reuse far beyond the address space, many mappings, SHM, task cycles, no leaks.
uint32_t vm_stress(abi::IoRing& ring, char* out, size_t cap) {
    size_t chunk = 256u * 1024u * 1024u;
    uintptr_t va = 0;
    while (chunk >= 16u * kVmPage && !vm_map(ring, chunk, kVmRw | abi::kMapLazy, &va)) chunk /= 2;
    if (chunk < 16u * kVmPage || !vm_unmap(ring, va, chunk)) return 5;
    // A warm-up round populates page tables and kernel tables, so the measured round must not grow.
    const uint32_t t0 = parse_proc_field(ring, "/dev/time", "uptime_ms=");
    VmStressStats warm{}, st{};
    uint32_t rc = vm_stress_round(ring, chunk, chunk, 4, warm);
    const uint32_t free0 = parse_meminfo_field(ring, "free_pages=");
    if (rc == 0) rc = vm_stress_round(ring, chunk, 5ULL << 30, 16, st);
    const uint32_t free1 = parse_meminfo_field(ring, "free_pages=");
    const uint32_t leaked = (free1 < free0) ? free0 - free1 : 0u;
    if (rc == 0 && (free0 == 0 || leaked > 64u)) rc = 50;
    const uint32_t ms = parse_proc_field(ring, "/dev/time", "uptime_ms=") - t0;
    size_t pos = 0;
    auto put = [&](const char* s) { while (*s && pos + 1 < cap) out[pos++] = *s++; };
    auto num = [&](uint64_t v) {
        char tmp[24];
        size_t n = 0;
        do { tmp[n++] = static_cast<char>('0' + v % 10u); v /= 10u; } while (v != 0);
        while (n > 0 && pos + 1 < cap) out[pos++] = tmp[--n];
    };
    put("churn=");
    num(st.churn_bytes >> 20);
    put("MiB chunk=");
    num(chunk >> 10);
    put("KiB maps=");
    num(st.maps);
    put(" shm=");
    num(st.shm);
    put(" shm_auto=");
    num(st.shm_auto);
    put(" shm_hi=");
    num(st.shm_hi);
    put(" cycles=");
    num(st.cycles);
    put(" leaked=");
    num(leaked);
    put(" rc=");
    num(rc);
    put(" ms=");
    num(ms);
    put("\n");
    out[pos] = '\0';
    return rc;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t task_id) {
    const uint32_t mode = static_cast<uint32_t>((task_id >> 24) & 0xFFu);
    // Fault-isolation test mode (op_flags=1): trigger an unmapped user read.
    if (mode == 18u) {
        // Zero-privilege scoped PCI driver test: spawned by devmgr with kSpawnNoCaps and args="pci=BB:SS.F".
        abi::IoRing ring;
        usr::ring_init(ring);
        int32_t exit_code = 1;
        const int32_t afd = usr::p9_open(ring, "/proc/args", abi::kOpenRead);
        char abuf[32]{};
        int32_t an = 0;
        if (afd >= 0) {
            an = usr::p9_read(ring, afd, abuf, sizeof(abuf) - 1);
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(afd), 0, 0, 0, 1));
        }
        if (usr::starts_with(abuf, static_cast<size_t>(an), "pci=") && an >= 11 &&
            abuf[6] == ':' && abuf[9] == '.') {
            auto h2 = [](const char* s) -> uint8_t {
                auto d = [](char c) -> uint8_t {
                    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
                    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(10 + c - 'a');
                    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(10 + c - 'A');
                    return 0;
                };
                return static_cast<uint8_t>((d(s[0]) << 4) | d(s[1]));
            };
            const uint32_t bdf = abi::pci_encode_bdf(h2(abuf + 4), h2(abuf + 7),
                                                     static_cast<uint8_t>(abuf[10] - '0'));
            abi::PciDevInfo info{};
            int32_t r = abi::kErrPerm;
            for (int tries = 0; tries < 50; ++tries) {
                abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                           reinterpret_cast<uintptr_t>(&info),
                                           sizeof(info), 3, 2);
                q.aux[0] = bdf;
                r = usr::ring_call(ring, q);
                if (r == 0) break;
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 3));
            }
            if (r == 0 && info.present != 0 && info.vendor != 0) {
                uint32_t cfg_id = 0;
                abi::Sqe qc = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                            reinterpret_cast<uintptr_t>(&cfg_id),
                                            sizeof(cfg_id), 4, 4);
                qc.aux[0] = bdf;
                qc.aux[1] = 0x00;
                const int32_t rc = usr::ring_call(ring, qc);
                // Verify we are denied access to a non-owned BDF.
                abi::PciDevInfo other{};
                abi::Sqe qo = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                            reinterpret_cast<uintptr_t>(&other),
                                            sizeof(other), 3, 5);
                qo.aux[0] = abi::pci_encode_bdf(0, 31, 7);
                const int32_t ro = usr::ring_call(ring, qo);
                if (rc == 0 &&
                    static_cast<uint16_t>(cfg_id & 0xFFFFu) == info.vendor &&
                    static_cast<uint16_t>((cfg_id >> 16) & 0xFFFFu) == info.device &&
                    ro != 0) {
                    exit_code = 0;
                }
            }
        }
        usr::queue_exit(ring, static_cast<uint32_t>(exit_code));
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }
    if (mode == 1u) {
        volatile uint32_t* bad = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(0x4));
        (void)*bad;
        for (;;) {}
    }

    abi::IoRing ring;
    usr::ring_init(ring);

    // VM stress (mode == 20): reports a summary line on fd 1, exit code 0 or the failing check.
    if (mode == 20u) {
        char out[160];
        const uint32_t rc = vm_stress(ring, out, sizeof(out));
        (void)usr::write_all(ring, 1, out, usr::cstr_len(out));
        usr::queue_exit(ring, rc);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // What the kernel and servers keep (mode == 22)
    if (mode == 22u) {
        usr::queue_exit(ring, lost_memory(ring));
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Console burst (mode == 21): 64 lines without pacing, each with its own open, posted write and close of
    // /dev/cons as driver logs do; every line must reach the console.
    if (mode == 21u) {
        uint32_t lost = 0;
        for (uint32_t i = 0; i < 64; ++i) {
            char line[48];
            const size_t pos = usr::fmt_buf(line, "[cons-burst] line %u of 64\n", i);
            const int32_t fd = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
            if (fd < 0) {
                ++lost;
                continue;
            }
            const int32_t w = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                                                 reinterpret_cast<uintptr_t>(line),
                                                                 static_cast<uint32_t>(pos), 0, 0));
            if (w != static_cast<int32_t>(pos)) ++lost;
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
        }
        usr::queue_exit(ring, lost);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Quick-exit mode (op_flags=2): used by sh reaptest to stress spawn/reap slot recycling.
    if (mode == 2u) {
        usr::queue_exit(ring, 0);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Capability-attenuation sandbox test (op_flags=5 | kSpawnNoCaps): all privileged ops must return EPERM.
    if (mode == 5u) {
        abi::ConsoleDevInfo dev{};
        const int32_t r_dev = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                                                 reinterpret_cast<uintptr_t>(&dev),
                                                                 sizeof(dev), 0, 30));
        static constexpr char kMod[] = "hello";
        const int32_t r_sp = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                                reinterpret_cast<uintptr_t>(kMod),
                                                                sizeof(kMod) - 1, 2, 31));
        static constexpr char kA[] = "/x";
        static constexpr char kB[] = "/y";
        abi::Sqe b = usr::make_sqe(abi::OpCode::kBind, 0, reinterpret_cast<uintptr_t>(kA), 2, 0, 32);
        b.aux[0] = reinterpret_cast<uintptr_t>(kB);
        b.aux[1] = 2;
        const int32_t r_bind = usr::ring_call(ring, b);
        const uint32_t code = (r_dev == abi::kErrPerm && r_sp == abi::kErrPerm && r_bind == abi::kErrPerm) ? 0u : 1u;
        usr::queue_exit(ring, code);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Pipeline producer mode (op_flags=3): read /proc/args -> write to inherited fd 1 (stdout pipe).
    if (mode == 3u) {
        const int32_t afd = usr::p9_open(ring, "/proc/args", abi::kOpenRead);
        if (afd >= 0) {
            char buf[64];
            const int32_t n = usr::p9_read(ring, afd, buf, sizeof(buf) - 1);
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(afd), 0, 0, 0, 20));
            if (n > 0) {
                (void)usr::write_all(ring, 1, buf, static_cast<size_t>(n));
            }
        }
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, 1, 0, 0, 0, 22));
        usr::queue_exit(ring, 0);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Pipeline uppercase filter mode (op_flags=4): read fd 0 (stdin pipe) -> uppercase -> write fd 1.
    if (mode == 4u) {
        char buf[64];
        usr::FileReader input;
        for (;;) {
            const int32_t n = input.read(ring, 0, buf, sizeof(buf));
            if (n <= 0) break;
            for (int32_t i = 0; i < n; ++i) {
                if (buf[i] >= 'a' && buf[i] <= 'z') buf[i] = static_cast<char>(buf[i] - 'a' + 'A');
            }
            (void)usr::write_all(ring, 1, buf, static_cast<size_t>(n));
        }
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, 0, 0, 0, 0, 24));
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, 1, 0, 0, 0, 25));
        usr::queue_exit(ring, 0);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Sleep worker mode (op_flags=6): blocks in kSleep until SIGINT/Ctrl-C or timeout.
    if (mode == 6u) {
        int32_t r = abi::kErrAgain;
        while (r == abi::kErrAgain) {
            r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 500, 33));
        }
        usr::queue_exit(ring, 0);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // W^X & kProtect RO fault test mode (op_flags=7):
    // 1. Multi-page kMap(8192, R|W) succeeds and writes both pages.
    // 2. W^X violation (kMap R|W|X and kProtect R|W|X) must return kErrPerm.
    // 3. kProtect(R) succeeds, readback matches, and writing to the RO page must fault!
    if (mode == 7u) {
        uint64_t va = 0;
        abi::Sqe m1 = usr::make_sqe(abi::OpCode::kMap, 0, 0, 8192, abi::kProtRead | abi::kProtWrite, 40);
        m1.aux[0] = reinterpret_cast<uintptr_t>(&va);
        const int32_t rm1 = usr::ring_call(ring, m1);

        uint64_t va_wx = 0;
        abi::Sqe mwx = usr::make_sqe(abi::OpCode::kMap, 0, 0, 4096,
                                     abi::kProtRead | abi::kProtWrite | abi::kProtExec, 41);
        mwx.aux[0] = reinterpret_cast<uintptr_t>(&va_wx);
        const int32_t rwx1 = usr::ring_call(ring, mwx);

        const int32_t rwx2 = usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kProtect, 0, static_cast<uintptr_t>(va), 8192,
            abi::kProtRead | abi::kProtWrite | abi::kProtExec, 42));

        if (rm1 != abi::kErrOk || va == 0 || rwx1 != abi::kErrPerm || rwx2 != abi::kErrPerm) {
            usr::queue_exit(ring, 2);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }

        volatile uint32_t* p0 = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(va));
        volatile uint32_t* p1 = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(va + 4096));
        *p0 = 0x12345678u;
        *p1 = 0xCAFEBABEu;

        const int32_t rro = usr::ring_call(ring, usr::make_sqe(
            abi::OpCode::kProtect, 0, static_cast<uintptr_t>(va), 8192, abi::kProtRead, 43));
        if (rro != abi::kErrOk || *p0 != 0x12345678u || *p1 != 0xCAFEBABEu) {
            usr::queue_exit(ring, 3);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }

        // Intentional write to read-only page: must trigger hardware page fault & kernel kill!
        *p1 = 0xDEADBEEFu;
        usr::queue_exit(ring, 4);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // kUnmap PTE-invalidation fault test mode (op_flags=8):
    // Maps a page, writes it, unmaps it, then reads it — must trigger hardware fault!
    if (mode == 8u) {
        uint64_t va = 0;
        abi::Sqe m1 = usr::make_sqe(abi::OpCode::kMap, 0, 0, 4096, abi::kProtRead | abi::kProtWrite, 44);
        m1.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(ring, m1) != abi::kErrOk || va == 0) {
            usr::queue_exit(ring, 2);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        volatile uint32_t* p = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(va));
        *p = 0x55AA55AAu;
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, static_cast<uintptr_t>(va), 4096, 0, 45)) != abi::kErrOk) {
            usr::queue_exit(ring, 3);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        // Intentional read from unmapped page: must trigger hardware page fault!
        (void)*p;
        usr::queue_exit(ring, 4);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // SIGALRM test mode (op_flags=9): arm 30ms kAlarm then sleep 500ms -> must exit 142 (128+14).
    if (mode == 9u) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kAlarm, 0, 0, 0, 30, 46));
        int32_t r = abi::kErrAgain;
        while (r == abi::kErrAgain) {
            r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 500, 47));
        }
        usr::queue_exit(ring, 0);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // kFork + in-place kExec test mode (op_flags=10):
    // 1. Creates a pipe p[2] and calls kFork.
    // 2. Child (pid==0) writes "fork-ok" into p[1], closes p[0]/p[1], then calls kExec("hello", 2) in-place!
    // 3. Parent (pid>0) closes p[1], reads "fork-ok" from p[0], waits for child (exit==0), exits 0!
    if (mode == 10u) {
        int32_t p[2] = {-1, -1};
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kPipe, 0,
                                               reinterpret_cast<uintptr_t>(p), sizeof(p), 0, 48)) != abi::kErrOk) {
            usr::queue_exit(ring, 2);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 49));
        if (pid < 0) {
            usr::queue_exit(ring, 3);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        if (pid == 0) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(p[0]), 0, 0, 0, 50));
            static constexpr char kMsg[] = "fork-ok";
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(p[1]),
                                               reinterpret_cast<uintptr_t>(kMsg), sizeof(kMsg) - 1, 0, 51));
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(p[1]), 0, 0, 0, 52));
            static constexpr char kMod[] = "hello";
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kExec, 0, reinterpret_cast<uintptr_t>(kMod),
                                               sizeof(kMod) - 1, 2u, 53));
            usr::queue_exit(ring, 4);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(p[1]), 0, 0, 0, 54));
        char rx[32]{};
        int32_t n = abi::kErrAgain;
        while (n == abi::kErrAgain) {
            n = usr::p9_read(ring, p[0], rx, sizeof(rx) - 1);
        }
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(p[0]), 0, 0, 0, 55));
        int32_t rc = abi::kErrAgain;
        while (rc == abi::kErrAgain) {
            rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 56));
        }
        const bool ok = (n >= 0 && usr::str_eq(rx, static_cast<size_t>(n), "fork-ok") && rc == 0);
        usr::queue_exit(ring, ok ? 0u : 5u);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Milestone 69: Copy-on-Write kFork test (mode == 11).
    if (mode == 11u) {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__hppa__)
        constexpr uintptr_t kCowVa = 0x0000001000160000ULL;
#else
        constexpr uintptr_t kCowVa = 0x10160000U;
#endif
        const int32_t mr = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kMap, 0, kCowVa, 4096,
                                                              abi::kProtRead | abi::kProtWrite, 57));
        if (mr != 0) {
            usr::queue_exit(ring, 1u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        volatile char* p = reinterpret_cast<volatile char*>(kCowVa);
        static constexpr char kOrig[] = "PARENT-ORIG";
        for (size_t i = 0; i < sizeof(kOrig); ++i) p[i] = kOrig[i];

        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 58));
        if (pid < 0) {
            usr::queue_exit(ring, 2u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        if (pid == 0) {
            const bool saw_orig = (p[0] == 'P' && p[7] == 'O');
            static constexpr char kChild[] = "CHILD-COW!";
            for (size_t i = 0; i < sizeof(kChild); ++i) p[i] = kChild[i];
            const bool saw_child = (p[0] == 'C' && p[6] == 'C');
            usr::queue_exit(ring, (saw_orig && saw_child) ? 0u : 3u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        int32_t rc = abi::kErrAgain;
        while (rc == abi::kErrAgain) {
            rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 59));
        }
        const bool still_orig = (p[0] == 'P' && p[7] == 'O');
        p[7] = 'N';
        p[8] = 'E';
        p[9] = 'W';
        const bool updated = usr::starts_with(const_cast<const char*>(p + 7), "NEW");
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, kCowVa, 4096, 0, 60));
        usr::queue_exit(ring, (rc == 0 && still_orig && updated) ? 0u : 4u);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Milestone 70: User-space signal handler test (mode == 12).
    if (mode == 12u) {
        g_sig_usr1 = 0;
        g_sig_alrm = 0;
        const uintptr_t stk_top = reinterpret_cast<uintptr_t>(g_sig_stack + sizeof(g_sig_stack));
        const uintptr_t hfn = reinterpret_cast<uintptr_t>(&test_sig_handler);
        abi::Sqe sa1 = usr::make_sqe(abi::OpCode::kSigAction, abi::kSigUsr1, hfn, 0, 0, 61);
        sa1.aux[0] = stk_top;
        abi::Sqe sa2 = usr::make_sqe(abi::OpCode::kSigAction, abi::kSigAlrm, hfn, 0, 0, 62);
        sa2.aux[0] = stk_top;
        abi::Sqe sa3 = usr::make_sqe(abi::OpCode::kSigAction, abi::kSigTerm, abi::kSigIgn, 0, 0, 63);
        usr::ring_call(ring, sa1);
        usr::ring_call(ring, sa2);
        usr::ring_call(ring, sa3);
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kAlarm, 0, 0, 0, 40u, 64));
        for (uint32_t spins = 0; spins < 20u && (g_sig_usr1 == 0 || g_sig_alrm == 0); ++spins) {
            while (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 10u, 65)) == abi::kErrAgain &&
                   (g_sig_usr1 == 0 || g_sig_alrm == 0)) {}
        }
        const uint32_t code = (g_sig_usr1 == 1 && g_sig_alrm == 1) ? 0u : (10u + g_sig_usr1 * 2u + g_sig_alrm);
        usr::queue_exit(ring, code);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Milestone 75: MAP_SHARED across kFork + file-backed kMap (mode == 13).
    if (mode == 13u) {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__hppa__)
        constexpr uintptr_t kSharedVa = 0x0000001000170000ULL;
#else
        constexpr uintptr_t kSharedVa = 0x10170000U;
#endif
        constexpr uintptr_t kBootVa = kSharedVa + kVmPage;
        constexpr uintptr_t kFsVa   = kSharedVa + 2 * kVmPage;

        // 1. MAP_SHARED page across kFork
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kMap, 0, kSharedVa, kVmPage,
                                               abi::kProtRead | abi::kProtWrite | abi::kMapShared, 66)) != 0) {
            usr::queue_exit(ring, 1u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        volatile char* sp = reinterpret_cast<volatile char*>(kSharedVa);
        sp[0] = 'I'; sp[1] = 'N'; sp[2] = 'I'; sp[3] = 'T'; sp[4] = '\0';

        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 67));
        if (pid < 0) {
            usr::queue_exit(ring, 2u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        if (pid == 0) {
            static constexpr char kMsg[] = "SHARED-OK!";
            for (size_t i = 0; i < sizeof(kMsg); ++i) sp[i] = kMsg[i];
            usr::queue_exit(ring, 0u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        int32_t rc = abi::kErrAgain;
        while (rc == abi::kErrAgain) {
            rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 68));
        }
        const bool shared_ok = (rc == 0 && sp[0] == 'S' && sp[7] == 'O' && sp[8] == 'K');

        // 2. Kernel file-backed kMap on /boot/hello (RO)
        const int32_t bfd = usr::p9_open(ring, "/boot/hello", abi::kOpenRead);
        bool boot_ok = false;
        if (bfd >= 0) {
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kMap, static_cast<uint32_t>(bfd),
                                                   kBootVa, kVmPage, abi::kProtRead | abi::kMapFile, 69)) == 0) {
                const volatile uint8_t* elf = reinterpret_cast<const volatile uint8_t*>(kBootVa);
                boot_ok = usr::starts_with(const_cast<const uint8_t*>(elf), "\x7F" "ELF");
            }
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(bfd), 0, 0, 0, 70));
        }

        // 3. Service file-backed mmap of /persist + kProtect RO
        bool fs_ok = false;
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kMap, 0, kFsVa, kVmPage,
                                               abi::kProtRead | abi::kProtWrite, 71)) == 0) {
            const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 0, 0, 72));
            char* sbuf = sid > 0 ? reinterpret_cast<char*>(usr::shm_map(ring, static_cast<uint32_t>(sid), 4096)) : nullptr;
            if (sbuf) sbuf[0] = '\0';
            int32_t ffd = abi::kErrAgain;
            while (ffd == abi::kErrAgain) ffd = usr::p9_open(ring, "/persist", abi::kOpenRead);
            if (ffd >= 0 && sbuf) {
                abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(ffd), 0, 64, 0, 74);
                rd.flags = abi::kSqeFlagShm;
                rd.aux[0] = static_cast<uint32_t>(sid);
                rd.offset = 0;
                while (usr::ring_call(ring, rd) == abi::kErrAgain) {}
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(ffd), 0, 0, 0, 75));
                char* fp = reinterpret_cast<char*>(kFsVa);
                for (size_t i = 0; i < 64; ++i) fp[i] = sbuf[i];
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kProtect, 0, kFsVa, kVmPage, abi::kProtRead, 76));
                fs_ok = (fp[0] == 'p' && fp[11] == 'd' && fp[16] == 'o' && fp[17] == 'k');
            }
            if (sid > 0) usr::shm_unmap(ring, static_cast<uint32_t>(sid));
        }

        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, kSharedVa, 3 * kVmPage, 0, 78));
        usr::queue_exit(ring, (shared_ok && boot_ok && fs_ok) ? 0u : 5u);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Milestone 76: Bidirectional kSocketPair + kPoll + SHM handle passing across kFork (mode == 14).
    if (mode == 14u) {
        int32_t s[2] = {-1, -1};
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSocketPair, 0,
                                               reinterpret_cast<uintptr_t>(s), sizeof(s), 0, 79)) != 0) {
            usr::queue_exit(ring, 1u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 0, 0, 80));
        const uintptr_t sva = sid > 0 ? usr::shm_map(ring, static_cast<uint32_t>(sid), 4096) : 0;
        if (sva == 0) {
            usr::queue_exit(ring, 1u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        volatile char* sbuf = reinterpret_cast<volatile char*>(sva);
        static constexpr char kInit[] = "ZERO-COPY-SHM!";
        for (size_t i = 0; i < sizeof(kInit); ++i) sbuf[i] = kInit[i];

        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 82));
        if (pid < 0) {
            usr::queue_exit(ring, 2u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        if (pid == 0) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(s[0]), 0, 0, 0, 83));
            char rx[16]{};
            uint32_t rx_shm = 0;
            int32_t n = abi::kErrAgain;
            while (n == abi::kErrAgain) {
                abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(s[1]),
                                            reinterpret_cast<uintptr_t>(rx), sizeof(rx) - 1, 0, 84);
                rd.aux[0] = reinterpret_cast<uintptr_t>(&rx_shm);
                n = usr::ring_call(ring, rd);
            }
            bool ok = (n >= 0 && usr::str_eq(rx, static_cast<size_t>(n), "PING") && rx_shm != 0);
            if (ok) {
                if (const uintptr_t cva = usr::shm_map(ring, rx_shm, 4096)) {
                    volatile char* cbuf = reinterpret_cast<volatile char*>(cva);
                    ok = (cbuf[0] == 'Z' && cbuf[10] == 'S' && cbuf[12] == 'M');
                    static constexpr char kReplyShm[] = "PONG-SHM";
                    for (size_t i = 0; i < sizeof(kReplyShm); ++i) cbuf[i] = kReplyShm[i];
                    usr::shm_unmap(ring, rx_shm);
                } else {
                    ok = false;
                }
            }
            static constexpr char kPong[] = "PONG";
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(s[1]),
                                               reinterpret_cast<uintptr_t>(kPong), 4, 0, 87));
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(s[1]), 0, 0, 0, 88));
            usr::queue_exit(ring, ok ? 0u : 3u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }

        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(s[1]), 0, 0, 0, 83));
        static constexpr char kPing[] = "PING";
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(s[0]),
                                    reinterpret_cast<uintptr_t>(kPing), 4, 0, 84);
        wr.aux[0] = static_cast<uint64_t>(sid);
        usr::ring_call(ring, wr);

        char rx[16]{};
        int32_t n = abi::kErrAgain;
        while (n == abi::kErrAgain) {
            n = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(s[0]),
                                                   reinterpret_cast<uintptr_t>(rx), sizeof(rx) - 1, 0, 85));
        }
        int32_t rc = abi::kErrAgain;
        while (rc == abi::kErrAgain) {
            rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 86));
        }
        abi::PollFd pfd{s[0], abi::kPollIn | abi::kPollOut, 0};
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kPoll, 0, reinterpret_cast<uintptr_t>(&pfd), 1, 0, 87));
        const bool hup_ok = (pfd.revents & abi::kPollHup) != 0;
        const bool duplex_ok = (n >= 0 && usr::str_eq(rx, static_cast<size_t>(n), "PONG"));
        const bool shm_ok = (sbuf[0] == 'P' && sbuf[5] == 'S' && sbuf[7] == 'M');
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(s[0]), 0, 0, 0, 88));
        usr::shm_unmap(ring, static_cast<uint32_t>(sid));
        usr::queue_exit(ring, (rc == 0 && duplex_ok && shm_ok && hup_ok) ? 0u : 4u);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Dynamic long-argv verification (mode == 19): read /proc/argv (> 128 B, > 15 args).
    if (mode == 19u) {
        char buf[1024]{};
        const int32_t fd = usr::p9_open(ring, "/proc/argv", abi::kOpenRead);
        int32_t n = -1;
        if (fd >= 0) {
            n = usr::p9_read(ring, fd, buf, sizeof(buf));
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 96));
        }
        size_t argc = 0;
        const char* last = nullptr;
        if (n > 256) {
            for (int32_t i = 0; i < n; ++i) {
                if (i == 0 || buf[i - 1] == '\0') last = &buf[i];
                if (buf[i] == '\0') ++argc;
            }
        }
        static constexpr char kExpectLast[] = "arg23-0123456789abcdef";
        bool last_ok = (last != nullptr);
        if (last_ok) {
            for (size_t i = 0; i < sizeof(kExpectLast); ++i) {
                if (last[i] != kExpectLast[i]) { last_ok = false; break; }
            }
        }
        const bool ok = (n > 256 && argc == 24u && buf[0] == 'h' && buf[1] == 'e' && last_ok);
        usr::queue_exit(ring, ok ? 0u : 1u);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Milestone 78: Demand-zero paging (kMapLazy) + automatic stack growth + guard page (mode == 15).
    if (mode == 15u) {
        const uint32_t free0 = parse_meminfo_field(ring, "free_pages=");
        const uint32_t dem0 = parse_meminfo_field(ring, "demand=");
        uint64_t va = 0;
        abi::Sqe mp = usr::make_sqe(abi::OpCode::kMap, 0, 0, 16384,
                                    abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 91);
        mp.aux[0] = reinterpret_cast<uintptr_t>(&va);
        const int32_t mrc = usr::ring_call(ring, mp);
        const uint32_t free1 = parse_meminfo_field(ring, "free_pages=");
        bool lazy_ok = (mrc == 0 && va != 0 && free1 == free0);
        if (lazy_ok) {
            // An untouched page still reserves its address against a fixed mapping.
            const int32_t overlap = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kMap, 0, va + 8192,
                                                                       4096, abi::kProtRead, 91));
            if (overlap != abi::kErrExists && overlap != abi::kErrInval) lazy_ok = false;
            auto* p0 = reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(va));
            auto* p2 = reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(va + 8192));
            if (*p0 != 0 || *p2 != 0) lazy_ok = false;
            *p0 = 0xA5;
            *p2 = 0x5A;
            if (*p0 != 0xA5 || *p2 != 0x5A) lazy_ok = false;
            const uint32_t dem1 = parse_meminfo_field(ring, "demand=");
            const uint32_t free2 = parse_meminfo_field(ring, "free_pages=");
            if (dem1 < dem0 + 2u || free2 + 2u > free0) lazy_ok = false;
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va, 16384, 0, 92)) != 0) {
                lazy_ok = false;
            }
        }

        // Grow user stack past 64 KiB (~74 KiB recursion depth) and pass an untouched
        // 72 KiB stack buffer directly to a syscall (copy_to_user demand-faulting).
        const uint32_t st0 = parse_meminfo_field(ring, "stack=");
        const uint32_t sum = grow_stack_sum(36u);
        const uint32_t st1 = parse_meminfo_field(ring, "stack=");
        const bool deep_ok = deep_stack_syscall_ok(ring);
        const bool stack_ok = (sum == 666u && st1 > st0 && deep_ok);

        // Guard page verification: forked child probes past the stack reservation and must trap.
        bool guard_ok = false;
        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 93));
        if (pid == 0) {
            volatile uint8_t anchor = 0;
            const uintptr_t base = reinterpret_cast<uintptr_t>(&anchor) & ~static_cast<uintptr_t>(4095u);
            for (uintptr_t off = 64u * 1024u; off <= 16u * 1024u * 1024u; off += 64u * 1024u) {
                volatile uint8_t* p = reinterpret_cast<volatile uint8_t*>(base - off);
                *p = 1u;
            }
            usr::queue_exit(ring, 0u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        if (pid > 0) {
            int32_t rc = abi::kErrAgain;
            while (rc == abi::kErrAgain) {
                rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 94));
            }
            guard_ok = (rc >= 128);
        }

        // Resident PROT_NONE + restore: data must survive PROT_NONE -> RW while user access traps.
        bool prot_none_ok = true;
#if defined(__x86_64__) || defined(__i386__) || defined(__aarch64__) || (defined(__riscv) && __riscv_xlen == 64)
        {
            uint64_t pva = 0;
            abi::Sqe pm = usr::make_sqe(abi::OpCode::kMap, 0, 0, 8192, abi::kProtRead | abi::kProtWrite, 95);
            pm.aux[0] = reinterpret_cast<uintptr_t>(&pva);
            if (usr::ring_call(ring, pm) != 0 || pva == 0) {
                prot_none_ok = false;
            } else {
                auto* pw = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(pva));
                pw[0] = 0xCAFEBABEu;
                pw[1024] = 0x12345678u;
                if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kProtect, 0, pva, 8192, 0, 96)) != 0) {
                    prot_none_ok = false;
                } else {
                    const int32_t cpid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 97));
                    if (cpid == 0) {
                        volatile uint32_t v = *reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(pva));
                        (void)v;
                        usr::queue_exit(ring, 0u);
                        abi::sys_ring_enter(&ring, 0);
                        for (;;) {}
                    }
                    int32_t crc = -1;
                    if (cpid > 0) {
                        crc = abi::kErrAgain;
                        while (crc == abi::kErrAgain) {
                            crc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(cpid), 0, 0, 0, 98));
                        }
                    }
                    if (crc < 128) prot_none_ok = false;
                    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kProtect, 0, pva, 8192,
                                                           abi::kProtRead | abi::kProtWrite, 99)) != 0 ||
                        pw[0] != 0xCAFEBABEu || pw[1024] != 0x12345678u) {
                        prot_none_ok = false;
                    }
                }
                if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, pva, 8192, 0, 100)) != 0) {
                    prot_none_ok = false;
                }
            }
        }
#endif

        // 2 MiB Transparent Huge Pages (demand-fault, 2 MiB CoW fork split, partial mprotect/munmap auto-split).
        bool thp_ok = true;
#if defined(__x86_64__) || defined(__aarch64__) || (defined(__riscv) && __riscv_xlen == 64)
        {
            constexpr uint32_t kTwoMeg = 2u * 1024u * 1024u;
            const uint32_t thp0 = parse_meminfo_field(ring, "thp=");
            uint64_t hva = 0;
            abi::Sqe hm = usr::make_sqe(abi::OpCode::kMap, 0, 0, 2u * kTwoMeg,
                                        abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 101);
            hm.aux[0] = reinterpret_cast<uintptr_t>(&hva);
            if (usr::ring_call(ring, hm) != 0 || hva == 0 || (hva & (kTwoMeg - 1u)) != 0) {
                thp_ok = false;
            } else {
                auto* hp = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(hva));
                hp[0] = 0xA1B2C3D4u;
                hp[1024] = 0x11223344u; // page 1
                hp[kTwoMeg / 4u + 1024] = 0x55667788u; // second 2 MiB huge page
                const uint32_t thp1 = parse_meminfo_field(ring, "thp=");
                if (thp1 < thp0 + 2u) thp_ok = false;

                // Fork with 2 MiB huge pages: child writes page 1 (auto-splits CoW), parent stays intact.
                const int32_t hpid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 102));
                if (hpid == 0) {
                    const bool pre_ok = (hp[0] == 0xA1B2C3D4u && hp[1024] == 0x11223344u && hp[kTwoMeg / 4u + 1024] == 0x55667788u);
                    hp[1024] = 0x99887766u;
                    const bool post_ok = (hp[0] == 0xA1B2C3D4u && hp[1024] == 0x99887766u);
                    usr::queue_exit(ring, (pre_ok && post_ok) ? 0u : 1u);
                    abi::sys_ring_enter(&ring, 0);
                    for (;;) {}
                }
                int32_t hrc = -1;
                if (hpid > 0) {
                    hrc = abi::kErrAgain;
                    while (hrc == abi::kErrAgain) {
                        hrc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(hpid), 0, 0, 0, 103));
                    }
                }
                if (hrc != 0 || hp[0] != 0xA1B2C3D4u || hp[1024] != 0x11223344u) thp_ok = false;

                // Partial mprotect + re-coalesce + partial munmap auto-split of second 2 MiB page.
                if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kProtect, 0, hva + 8192u, 4096u, abi::kProtRead, 104)) != 0 ||
                    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kProtect, 0, hva + 8192u, 4096u,
                                                           abi::kProtRead | abi::kProtWrite, 105)) != 0 ||
                    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, hva + kTwoMeg + 8192u, 4096u, 0, 106)) != 0 ||
                    hp[kTwoMeg / 4u + 1024] != 0x55667788u) {
                    thp_ok = false;
                }
                if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, hva, 2u * kTwoMeg, 0, 107)) != 0) {
                    thp_ok = false;
                }
            }
        }
#endif

        usr::queue_exit(ring, (lazy_ok && stack_ok && guard_ok && prot_none_ok && thp_ok) ? 0u : 1u);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Milestone 79: Priority / nice scheduler & SMP CPU affinity (mode == 16).
    if (mode == 16u) {
        // The priority comparison requires both children to compete for
        // the same CPU. Fork inherits this mask. Exercise CPU 1 afterwards.
        // The mask grows with the machine: ask for its size, then read and later restore all of it.
        usr::init_heap(&ring);
        uint32_t first = 0;
        const int32_t aff_bytes = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, reinterpret_cast<uintptr_t>(&first),
                                                                     sizeof(first), abi::kAffinityGet, 108));
        auto* aff_all = aff_bytes > 0 ? static_cast<uint32_t*>(usr::malloc(static_cast<size_t>(aff_bytes))) : nullptr;
        bool aff_ok = aff_all && (first & 1u) != 0 &&
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, reinterpret_cast<uintptr_t>(aff_all),
                                               static_cast<uint32_t>(aff_bytes), abi::kAffinityGet, 108)) == aff_bytes && aff_all[0] == first;
        const uint32_t aff0 = first;
        if (aff_ok) {
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, 0, 0, 1u, 109)) != 0) aff_ok = false;
            // Apply the mask before either fork if we started on CPU 1.
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 109));
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, 0, 0, 0u, 110)) != 1) aff_ok = false;
            const uint32_t none[2] = {0, 0}, beyond[2] = {1u, 0};
            if ((first & 0x80000000u) == 0 &&
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, 0, 0, 0x80000000u, 111)) != abi::kErrInval) aff_ok = false;
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, reinterpret_cast<uintptr_t>(none), sizeof(none),
                                                   abi::kAffinitySet, 111)) != abi::kErrInval) aff_ok = false;
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, reinterpret_cast<uintptr_t>(beyond), sizeof(beyond),
                                                   abi::kAffinitySet, 111)) != 0) aff_ok = false;
        }
        const int32_t orig_nice = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetPrio, 0, 0, 0, 0x7FFFFFFFu, 95));
        bool prio_ok = (orig_nice == 0);
        int32_t p[2] = {-1, -1};
        if (prio_ok && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kPipe, 0, reinterpret_cast<uintptr_t>(p), sizeof(p), 0, 96)) == 0) {
            // Spawn low-priority (nice=10) child first, then high-priority (nice=-5) child.
            const int32_t lo_pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 97));
            if (lo_pid == 0) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetPrio, 0, 0, 0, 10u, 98));
                // Yield once so parent can fork high-priority sibling before we finish.
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 99));
                volatile uint32_t acc = 0;
                for (uint32_t i = 0; i < 60000u; ++i) acc += i;
                const char tag = 'L';
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(p[1]),
                                                   reinterpret_cast<uintptr_t>(&tag), 1, 0, 100));
                usr::queue_exit(ring, (acc != 0) ? 0u : 1u);
                abi::sys_ring_enter(&ring, 0);
                for (;;) {}
            }
            const int32_t hi_pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 101));
            if (hi_pid == 0) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetPrio, 0, 0, 0, static_cast<uint32_t>(-5), 102));
                volatile uint32_t acc = 0;
                for (uint32_t i = 0; i < 60000u; ++i) acc += i;
                const char tag = 'H';
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(p[1]),
                                                   reinterpret_cast<uintptr_t>(&tag), 1, 0, 103));
                usr::queue_exit(ring, (acc != 0) ? 0u : 1u);
                abi::sys_ring_enter(&ring, 0);
                for (;;) {}
            }
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(p[1]), 0, 0, 0, 104));
            int32_t r1 = abi::kErrAgain, r2 = abi::kErrAgain;
            while (r1 == abi::kErrAgain) r1 = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(hi_pid), 0, 0, 0, 105));
            while (r2 == abi::kErrAgain) r2 = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(lo_pid), 0, 0, 0, 106));
            char order[4]{};
            size_t got = 0;
            while (got < 2) {
                const int32_t n = usr::p9_read(ring, p[0], order + got, 2 - got);
                if (n <= 0) break;
                got += static_cast<size_t>(n);
            }
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(p[0]), 0, 0, 0, 107));
            prio_ok = (r1 == 0 && r2 == 0 && got == 2 && order[0] == 'H' && order[1] == 'L');
        } else {
            prio_ok = false;
        }

        if (aff_ok) {
            if ((aff0 & 2) != 0) {
                if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, 0, 0, 2u, 112)) != 0) {
                    aff_ok = false;
                } else {
                    static constexpr char kMod[] = "hello";
                    const int32_t c1_tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                                              reinterpret_cast<uintptr_t>(kMod),
                                                                              sizeof(kMod) - 1, 2u, 113));
                    int32_t c1_rc = abi::kErrAgain;
                    while (c1_tid >= 0 && c1_rc == abi::kErrAgain) {
                        c1_rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(c1_tid), 0, 0, 0, 114));
                    }
                    if (c1_tid < 0 || c1_rc != 0) aff_ok = false;
                }
            }
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, reinterpret_cast<uintptr_t>(aff_all),
                                                   static_cast<uint32_t>(aff_bytes), abi::kAffinitySet, 115)) != 0) aff_ok = false;
        }

        usr::queue_exit(ring, (prio_ok && aff_ok) ? 0u : 1u);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Milestone 80: Per-process planB mount namespaces (kUnshare) & 16 KiB multi-page SHM (mode == 17).
    if (mode == 17u) {
        // 1. Multi-page (16 KiB / 4-page) SHM create, map, write across page 0 & page 3, unmap.
        bool shm4_ok = false;
        const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 16384, 0, 116));
        const uintptr_t sva = sid > 0 ? usr::shm_map(ring, static_cast<uint32_t>(sid), 16384) : 0;
        if (sva != 0) {
            auto* b = reinterpret_cast<volatile uint8_t*>(sva);
            b[0] = 0x11;
            b[4096] = 0x22;
            b[8192] = 0x33;
            b[16383] = 0x44;
            shm4_ok = (b[0] == 0x11 && b[4096] == 0x22 && b[8192] == 0x33 && b[16383] == 0x44);
            usr::shm_unmap(ring, static_cast<uint32_t>(sid));
        }

        // 2. Per-process namespace isolation via kFork + kUnshare + private kBind + private kUnmount whiteout.
        bool ns_ok = false;
        const int32_t pid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 119));
        if (pid == 0) {
            bool cok = (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnshare, 0, 0, 0, 0, 120)) == 0);
            static constexpr char kAlias[] = "/my/ns";
            static constexpr char kTarget[] = "/tmp/note";
            abi::Sqe b = usr::make_sqe(abi::OpCode::kBind, 0, reinterpret_cast<uintptr_t>(kAlias),
                                       sizeof(kAlias) - 1, 0, 121);
            b.aux[0] = reinterpret_cast<uintptr_t>(kTarget);
            b.aux[1] = sizeof(kTarget) - 1;
            if (usr::ring_call(ring, b) != 0) cok = false;
            if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmount, 0,
                                                   reinterpret_cast<uintptr_t>(kTarget),
                                                   sizeof(kTarget) - 1, 0, 122)) != 0) cok = false;
            // Inside child's private namespace: /tmp/note is hidden (ENOENT), /my/ns works!
            const int32_t hidden_fd = usr::p9_open(ring, "/tmp/note", abi::kOpenRead);
            const int32_t alias_fd = usr::p9_open(ring, "/my/ns", abi::kOpenRead);
            if (hidden_fd != abi::kErrNoEnt || alias_fd < 0) cok = false;
            if (alias_fd >= 0) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(alias_fd), 0, 0, 0, 123));
            // Many binds with long names, each then hidden.
            char name[96];
            for (uint32_t step = 0; step < 3; ++step) {
                for (uint32_t i = 0; i < 60; ++i) {
                    const size_t len = usr::fmt_buf(name, "/my/a-directory-with-a-name-longer-than-thirty-two-characters/%u", i);
                    b.addr = reinterpret_cast<uintptr_t>(name);
                    b.len = static_cast<uint32_t>(len);
                    if (step == 0 && usr::ring_call(ring, b) != 0) cok = false;
                    if (step == 2 && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmount, 0, b.addr, b.len, 0, 122)) != 0) cok = false;
                    if (step == 0) continue;
                    const int32_t fd = usr::p9_open(ring, name, abi::kOpenRead);
                    if (step == 1 ? fd < 0 : fd != abi::kErrNoEnt) cok = false;
                    if (fd >= 0) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 123));
                }
            }
            usr::queue_exit(ring, cok ? 0u : 2u);
            abi::sys_ring_enter(&ring, 0);
            for (;;) {}
        }
        if (pid > 0) {
            int32_t rc = abi::kErrAgain;
            while (rc == abi::kErrAgain) {
                rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(pid), 0, 0, 0, 124));
            }
            // Parent namespace must be unaffected: /tmp/note still visible, /my/ns is ENOENT!
            const int32_t p_orig = usr::p9_open(ring, "/tmp/note", abi::kOpenRead);
            const int32_t p_alias = usr::p9_open(ring, "/my/ns", abi::kOpenRead);
            if (p_orig >= 0) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(p_orig), 0, 0, 0, 125));
            ns_ok = (rc == 0 && p_orig >= 0 && p_alias == abi::kErrNoEnt);
        }

        usr::queue_exit(ring, (shm4_ok && ns_ok) ? 0u : 1u);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Core 1 U-mode worker path: batch 3 kNop + kExit directly to Core 1's local kernel instance.
    if (task_id == 100) {
        usr::ring_push(ring, usr::make_sqe(abi::OpCode::kNop, 0, 0, 0, 0, 1));
        usr::ring_push(ring, usr::make_sqe(abi::OpCode::kNop, 0, 0, 0, 0, 2));
        usr::ring_push(ring, usr::make_sqe(abi::OpCode::kNop, 0, 0, 0, 0, 3));
        usr::queue_exit(ring, 0);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Verify capability enforcement: unprivileged client cannot call kDevMap.
    abi::ConsoleDevInfo dev{};
    const int32_t cap_check = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                                                 reinterpret_cast<uintptr_t>(&dev),
                                                                 sizeof(dev), 0, 99));

    int32_t cons_fd = abi::kErrNoEnt;
    while (cons_fd < 0) {
        cons_fd = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
    }
    const int32_t ticks_fd = usr::p9_open(ring, "/dev/ticks", abi::kOpenRead);

    // First client (task #6) dynamically spawns a peer client via kSpawn!
    int32_t spawned_id = -1;
    if (task_id == 6) {
        static constexpr char kMod[] = "hello";
        spawned_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                        reinterpret_cast<uintptr_t>(kMod),
                                                        sizeof(kMod) - 1, 0, 98));
    }

    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 0, 0, 10));
    char* shm_buf = shm_id > 0 ? reinterpret_cast<char*>(usr::shm_map(ring, static_cast<uint32_t>(shm_id), 4096)) : nullptr;
    if (!shm_buf) {
        usr::queue_exit(ring, 1u);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }
    size_t pos = usr::fmt_buf(shm_buf, 256, "[user #%llu] Hello via zero-copy SHM! (dev_map=%s",
                              static_cast<unsigned long long>(task_id), (cap_check == abi::kErrPerm) ? "EPERM" : "ERR");
    if (spawned_id >= 0) pos = usr::fmt_append(shm_buf, 256, pos, ", spawned=#%u", static_cast<unsigned>(spawned_id));
    pos = usr::fmt_append(shm_buf, 256, pos, ")\n");

    abi::Sqe zc = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(cons_fd),
                                0, static_cast<uint32_t>(pos), 0, 12);
    zc.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
    zc.aux[0] = static_cast<uint64_t>(shm_id);
    zc.offset = 0;
    usr::ring_call(ring, zc);

    uint64_t ticks = 0;
    while (ticks < 4) {
        usr::p9_read(ring, ticks_fd, &ticks, sizeof(ticks));
    }

    // /etc/motd from ext2-srv (backed by blk-srv DMA); a diskless volume has none.
    int32_t motd_fd = abi::kErrNoEnt;
    for (int tries = 0; tries < 100 && motd_fd < 0; ++tries) {
        motd_fd = usr::p9_open(ring, "/etc/motd", abi::kOpenRead);
        if (motd_fd < 0) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 10, 15));
    }
    char* motd_buf = shm_buf + 512;
    for (size_t i = 0; i < 64; ++i) motd_buf[i] = '\0';
    if (motd_fd >= 0) {
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(motd_fd),
                                    0, 63, 0, 15);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = static_cast<uint64_t>(shm_id);
        rd.offset = 512;
        usr::ring_call(ring, rd);
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(motd_fd), 0, 0, 0, 16));
        for (size_t i = 0; i < 64; ++i) if (motd_buf[i] == '\n') motd_buf[i] = '\0';
    }

    uint32_t remote_val = 0;
    const int32_t remote_fd = usr::p9_open(ring, "/dev/remote", abi::kOpenRead);
    if (remote_fd >= 0) {
        usr::p9_read(ring, remote_fd, &remote_val, sizeof(remote_val));
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(remote_fd), 0, 0, 0, 19));
    }

    size_t pos2 = usr::fmt_buf(shm_buf + 256, 256, "[user #%llu] Done ticks=%llu motd=\"%s\"",
                               static_cast<unsigned long long>(task_id), static_cast<unsigned long long>(ticks), motd_buf);
    if (remote_fd >= 0) pos2 = usr::fmt_append(shm_buf + 256, 256, pos2, " remote_core1=%u", remote_val);
    pos2 = usr::fmt_append(shm_buf + 256, 256, pos2, "\n");

    abi::Sqe zc2 = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(cons_fd),
                                 0, static_cast<uint32_t>(pos2), 0, 20);
    zc2.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
    zc2.aux[0] = static_cast<uint64_t>(shm_id);
    zc2.offset = 256;
    usr::ring_call(ring, zc2);
    usr::queue_close(ring, ticks_fd, 21);
    usr::queue_close(ring, cons_fd, 22);
    usr::queue_exit(ring, 0);
    abi::sys_ring_enter(&ring, 0);

    for (;;) {
    }
}
