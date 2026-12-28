// Network server: any number of interfaces, IPv4/IPv6 routing, TCP and UDP behind /net
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "common/klog.h"
#include "common/lru_cache.h"
#include "common/pci_client.h"
#include "common/pm_hook.h"
#include "common/random.h"
#include "common/stop.h"
#include "crypto/chacha20.h"
#include "net.h"

KRNL_MOD_NAME("net-srv");
KRNL_MOD_ROLE("net");
KRNL_MOD_AUTO(1);
KRNL_MATCH_PCI_CLASS("02:*");
KRNL_MATCH_DT("starfive,jh7110-dwmac");
KRNL_MATCH_DT("brcm,bcm2711-genet-v5");
KRNL_MATCH_DT("bcm-genet");
KRNL_MATCH_DT("raspberrypi,rp1-gem");
KRNL_MATCH_DT("cdns,macb");
KRNL_MATCH_DT("allwinner,sun8i-h3-emac");

namespace net {

abi::IoRing g_ring;
uint32_t g_now = 0;
uint32_t g_pid = 0;

namespace {

constexpr uint32_t kIdleMs = 1000;
uint32_t g_timers_at = 0;
int32_t g_random_fd = -1, g_secure_fd = -1;

// Fast userspace ChaCha20 CSPRNG to avoid blocking IPC on /dev/urandom in packet hot paths.
struct FastRng {
    uint8_t key[crypto::kChaChaKey]{};
    uint32_t counter = 0;
    uint32_t block[16]{};
    uint32_t index = 16;
    uint32_t blocks_left = 0;
    uint32_t reseed_at = 0;
    bool seeded = false;

    void reseed() {
        uint8_t seed[crypto::kChaChaKey]{};
        bool got = usr::try_random(g_ring, g_secure_fd, seed, sizeof(seed));
        if (!got) {
            if (g_random_fd < 0) g_random_fd = usr::p9_open(g_ring, "/dev/urandom", abi::kOpenRead);
            if (g_random_fd >= 0) {
                const int32_t n = usr::p9_read(g_ring, g_random_fd, seed, sizeof(seed));
                got = n == static_cast<int32_t>(sizeof(seed));
            }
        }
        if (!got) {
            // Mix clock, PID, stack address, and existing key as non-blocking fallback.
            const uint64_t us = usr::clock_us(g_ring);
            const uintptr_t sp = reinterpret_cast<uintptr_t>(&seed);
            for (size_t i = 0; i < sizeof(seed); ++i) {
                seed[i] ^= static_cast<uint8_t>((us >> ((i & 7u) * 8u)) ^ (sp >> ((i & 7u) * 8u)) ^ (g_pid + i * 131u));
            }
        }
        for (size_t i = 0; i < sizeof(key); ++i) key[i] ^= seed[i];
        crypto::wipe(seed, sizeof(seed));
        counter = 0;
        index = 16;
        blocks_left = 65536;
        reseed_at = g_now + 60000u;
        seeded = true;
    }

    uint32_t next32() {
        if (!seeded || !blocks_left || due(reseed_at)) reseed();
        if (index >= 16) {
            uint32_t st[16]{};
            crypto::chacha20_state(st, key);
            st[12] = counter++;
            st[13] = g_now;
            st[14] = g_pid;
            st[15] = blocks_left;
            uint8_t out[crypto::kChaChaBlock];
            crypto::chacha20_block(st, out);
            for (size_t i = 0; i < 16; ++i) block[i] = abi::rd_le32(out + i * 4u);
            crypto::wipe(out, sizeof(out));
            crypto::wipe(st, sizeof(st));
            index = 0;
            --blocks_left;
        }
        return block[index++];
    }
} g_rng;

// Milliseconds since boot via lock-free vDSO TSC (with kClock fallback).
inline void read_clock() {
    const uint64_t us = usr::clock_us(g_ring);
    if (us) g_now = static_cast<uint32_t>(us / 1000u);
}

void run_timers() {
    if (!due(g_timers_at)) return;
    g_timers_at = g_now + kIdleMs;
    ifaces_timers();
    routes_timers();
    ip_timers();
    tcp_timers();
    wg_timers();
    fw_timers();
    queries_timers();
    files_timers();
}

[[noreturn]] void serve() {
    (void)usr::take_stop_requests(g_ring);
    usr::PmHook pm;
    (void)pm.init(g_ring, "30-net");
    struct Adapter {
        NicBus bus;
        uint32_t unit;
        uint8_t mac[6];
        bool mastering = false;
    };
    Vec<Adapter> expected;
    bool captured = false, resumed = true, missing_usb = false;
    auto handle_msg = [&](abi::IpcMsg& msg) {
        if (pm.handle_checked(
                g_ring, msg,
                [&]() -> int32_t {
                    expected.clear();
                    captured = true;
                    resumed = true;
                    for (Iface* ifc : g_ifaces) {
                        if (!ifc || !ifc->nic || ifc->nic->pm_suspended) continue;
                        const auto* nic = ifc->nic;
                        if (ifc->up && (nic->bus == NicBus::kUsb || nic->bus == NicBus::kPci)) {
                            Adapter a{nic->bus, nic->unit, {}};
                            __builtin_memcpy(a.mac, nic->mac, sizeof(a.mac));
                            if (a.bus == NicBus::kPci) {
                                uint16_t cmd = 0;
                                if (!usr::pci_cfg_read16(g_ring, a.unit, abi::kPciRegCommand, &cmd) || cmd == 0xFFFFu) captured = false;
                                else a.mastering = (cmd & abi::kPciCmdBusMaster) != 0;
                            }
                            if (!expected.push(a)) captured = false;
                        }
                        if (ifc->nic->suspend) {
                            ifc->nic->suspend(ifc->nic, g_ring);
                            if (ifc->nic->bus == NicBus::kPci) {
                                (void)usr::pci_set_power_state(g_ring, ifc->nic->unit, 3u);
                            }
                            ifc->nic->pm_suspended = true;
                        }
                    }
                    usr::KlogLine(g_ring).s("net-srv: pm suspended");
                    return abi::kErrOk;
                },
                [&]() -> int32_t {
                    for (Iface* ifc : g_ifaces) {
                        if (!ifc || !ifc->nic) continue;
                        if (ifc->nic->bus == NicBus::kPci && ifc->up) {
                            (void)usr::pci_set_power_state(g_ring, ifc->nic->unit, 0u);
                        }
                        if (ifc->up && ifc->nic->resume) {
                            const bool ok = ifc->nic->resume(ifc->nic, g_ring);
                            if (!ok) {
                                usr::KlogLine(g_ring).s("net-srv: resume failed for ").s(ifc->name);
                                resumed = false;
                            }
                            // A reset can lose association or change the attached network.
                            // Recheck carrier and renew DHCP after the next link-up.
                            if (ifc->nic->pm_suspended && ifc->link && ifc->nic->bus == NicBus::kPci) {
                                ifc->link = false;
                                if (ifc->bond_master) bond_select(ifc->bond_master);
                                else link_changed(ifc);
                            }
                            ifc->nic->pm_suspended = !ok;
                            ifc->link_at = g_now;
                            wake_at(g_now);
                        } else if (!ifc->up && ifc->nic->pm_suspended && ifc->nic->bus == NicBus::kPci) {
                            // Keep administratively downed NIC parked in D3hot across S3 wake.
                            (void)usr::pci_set_power_state(g_ring, ifc->nic->unit, 3u);
                        }
                    }
                    usr::KlogLine(g_ring).s("net-srv: pm resumed");
                    return abi::kErrOk;
                },
                [&]() -> int32_t {
                    if (!resumed) return abi::kErrReset;
                    if (!captured || expected.empty()) return abi::kErrNotImpl;
                    missing_usb = false;
                    for (const auto& a : expected) {
                        NicDev* found = nullptr;
                        for (auto* iface : g_ifaces) {
                            auto* n = iface ? iface->nic : nullptr;
                            if (!n || n->bus != a.bus || (a.bus == NicBus::kPci && n->unit != a.unit) ||
                                __builtin_memcmp(n->mac, a.mac, sizeof(a.mac))) continue;
                            if (!iface->up) return abi::kErrNotImpl;
                            if (!n->removed || !n->removed(n)) found = n;
                        }
                        if (!found) {
                            if (a.bus != NicBus::kUsb) return abi::kErrReset;
                            missing_usb = true;
                            continue;
                        }
                        if (found->pm_suspended) return abi::kErrReset;
                        if (a.bus == NicBus::kPci) {
                            uint32_t id = 0;
                            if (!usr::pci_cfg_read32(g_ring, found->unit, 0, &id) || id == ~0u || !id)
                                return abi::kErrReset;
                            uint16_t cmd = 0;
                            if (a.mastering && (!usr::pci_cfg_read16(g_ring, found->unit, abi::kPciRegCommand, &cmd) ||
                                                 cmd == 0xFFFFu || !(cmd & abi::kPciCmdBusMaster))) {
                                usr::KlogLine(g_ring).s("net-srv: bus mastering lost on PCI ").x(a.unit);
                                return abi::kErrReset;
                            }
                        }
                        // No carrier or association is normal for an idle adapter.
                        if (found->wifi && found->wifi->status) {
                            WifiStatus status{};
                            if (!found->wifi->status(found, &status) || status.state == WifiState::kError)
                                return abi::kErrReset;
                        }
                    }
                    return missing_usb ? abi::kErrIo : abi::kErrOk;
                },
                [&] {
                    if (!missing_usb) return abi::kErrNotImpl;
                    check_hotplug();
                    return abi::kErrOk;
                })) {
            return;
        }
        files_message(msg);
    };
    bool more = true;
    for (;;) {
        if (usr::stop_requested()) {
            for (size_t i = g_ifaces.size(); i-- > 0;) (void)iface_remove(g_ifaces[i]);
            usr::exit(g_ring, 0);
        }
        read_clock();
        more = poll_all();
        run_timers();
        tcp_flush();
        files_retry();
        tcp_flush();
        tx_kick_all();
        abi::IpcMsg msg;
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 0);
        const uint32_t wait = due(g_timers_at) ? 0 : g_timers_at - g_now;
        bool blocking = false;
        if (more || !wait) recv.op_flags = abi::kIpcRecvNoWait;
        else blocking = arm_wait(recv, wait);
        if (blocking && !(recv.op_flags & abi::kIpcRecvWakeFutex)) usr::stop_ends_wait(recv);
        const int32_t r = usr::ipc_recv(g_ring, recv);
        read_clock();
        if (r > 0) {
            handle_msg(msg);
            abi::Sqe drain = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), abi::kIpcRecvNoWait, 0);
            for (uint32_t i = 0; i < 15u && usr::ipc_recv(g_ring, drain) > 0; ++i) {
                handle_msg(msg);
            }
            tcp_flush();
            tx_kick_all();
        } else if (blocking) {
            note_wakeup(r == abi::kErrAgain, static_cast<uint32_t>(recv.aux[1]));
        }
    }
}

}

void wake_at(uint32_t t) {
    if (static_cast<int32_t>(t - g_timers_at) < 0) g_timers_at = t;
}

uint32_t random32() {
    return g_rng.next32();
}

bool secure_random(void* p, size_t n) {
    return usr::try_random(g_ring, g_secure_fd, p, n);
}

bool utc_time(uint64_t* sec, uint32_t* nsec) {
    abi::ClockTime t{};
    if (usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&t), sizeof(t), abi::kClockRealtime, 0)) != abi::kErrOk) return false;
    *sec = t.sec, *nsec = t.nsec;
    return true;
}

uint64_t ram_bytes() { return usr::query_system_ram_bytes(g_ring); }

} // namespace net

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t task_id) {
    using namespace net;
    usr::ring_init(g_ring);
    usr::init_heap(&g_ring);
    g_pid = static_cast<uint32_t>(task_id);
    read_clock();
    if (ifaces_init() && files_init()) {
        scan_nics();
        serve();
    }
    usr::exit(g_ring, 1);
}
