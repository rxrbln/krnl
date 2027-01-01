// apple-cpufreq: Apple Silicon CPU cluster DVFS frequency & P-state server (/dev/cpufreq)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "abi/platform.h"
#include "domain.h"
#include "common/fdt_prop.h"
#include "common/klog.h"
#include "common/mem.h"
#include "common/pci_client.h"
#include "common/ring_client.h"
#include "common/vec.h"
#include "usr/usr.h"

KRNL_MOD_NAME("apple-cpufreq-drv");
KRNL_MOD_ROLE("cpufreq");
KRNL_MOD_CAPS("server,super");
KRNL_MOD_AUTO(1);
KRNL_MATCH_DT("apple,cluster-cpufreq");
KRNL_MATCH_DT("apple,t8103-cluster-cpufreq");
KRNL_MATCH_DT("apple,t8112-cluster-cpufreq");
KRNL_MATCH_DT("apple,t8122-cluster-cpufreq");
KRNL_MATCH_DT("apple,t8132-cluster-cpufreq");
KRNL_MATCH_DT("apple,t8142-cluster-cpufreq");

namespace {

constexpr char kServePath[] = "/dev/cpufreq";

struct ClusterEntry {
    uint32_t           index = 0u;
    apple::ClusterDvfs dvfs{};
    apple::Domain      domain{};
    char               compat[32]{};
};

void copy_cstr(char* dst, size_t cap, const char* src) {
    if (!cap) return;
    size_t i = 0;
    while (src && i + 1u < cap && src[i] != '\0') {
        dst[i] = src[i];
        ++i;
    }
    dst[i] = '\0';
}

bool skip_ws(const char* s, size_t len, size_t& pos) {
    const size_t start = pos;
    while (pos < len && (s[pos] == ' ' || s[pos] == '\t')) ++pos;
    return pos > start;
}

bool consume_word(const char* s, size_t len, size_t& pos, const char* word) {
    const size_t wlen = usr::cstr_len(word);
    if (pos + wlen > len || __builtin_memcmp(s + pos, word, wlen) != 0) return false;
    pos += wlen;
    return true;
}

bool parse_u32(const char* s, size_t len, size_t& pos, uint32_t& out) {
    if (pos >= len || s[pos] < '0' || s[pos] > '9') return false;
    uint32_t v = 0u;
    size_t digits = 0u;
    while (pos < len && s[pos] >= '0' && s[pos] <= '9') {
        if (digits >= 10u) return false;
        const uint32_t d = static_cast<uint32_t>(s[pos++] - '0');
        if (v > (0xFFFFFFFFu - d) / 10u) return false;
        v = v * 10u + d;
        ++digits;
    }
    out = v;
    return true;
}

// Parses "cluster <n> pstate <p>" or "cluster <n> auto" with optional surrounding whitespace / trailing newline.
bool parse_pstate_cmd(const char* s, size_t len, uint32_t& cluster_out, uint32_t& pstate_out) {
    while (len > 0u && (s[len - 1u] == '\n' || s[len - 1u] == '\r' || s[len - 1u] == ' ' || s[len - 1u] == '\t')) {
        --len;
    }
    size_t pos = 0u;
    (void)skip_ws(s, len, pos);
    if (!consume_word(s, len, pos, "cluster") || !skip_ws(s, len, pos)) return false;
    if (!parse_u32(s, len, pos, cluster_out) || !skip_ws(s, len, pos)) return false;
    if (consume_word(s, len, pos, "auto")) {
        pstate_out = UINT32_MAX;
        return pos == len;
    }
    if (!consume_word(s, len, pos, "pstate") || !skip_ws(s, len, pos)) return false;
    if (!parse_u32(s, len, pos, pstate_out) || pstate_out == UINT32_MAX) return false;
    return pos == len;
}

class CpufreqService {
public:
    CpufreqService(abi::IoRing& ring, usr::Vec<ClusterEntry>& clusters)
        : _ring(ring), _clusters(clusters) {}

    [[noreturn]] void run() {
        const int32_t ep = usr::ring_call(
            _ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kServePath),
                                                sizeof(kServePath) - 1u, 0, 320), 0644));
        if (ep < 0) {
            usr::KlogLine(_ring).s("[apple-cpufreq] cannot serve ").s(kServePath);
            usr::exit(_ring, 1);
        }

        abi::IpcMsg msg{};
        power::ClusterPoll poll;
        bool has_reply = false;
        uint32_t reply_id = 0u, reply_status = 0u, reply_len = 0u;
        uintptr_t reply_addr = 0u;

        for (;;) {
            bool active = false;
            for (const auto& c : _clusters) active |= c.domain.automatic;
            const auto recv = poll.receive(_ring, msg, active, [&](auto& load) {
                for (auto& c : _clusters) c.domain.update(c.dvfs, load);
            });
            const int32_t r = usr::ipc_reply_and_recv(_ring, recv, has_reply, reply_id, reply_status, reply_addr, reply_len);
            has_reply = false;
            reply_addr = 0u;
            reply_len = 0u;
            if (r <= 0) continue;

            has_reply = true;
            reply_id = msg.req_id;
            reply_status = 0u;

            const auto op = static_cast<abi::OpCode>(msg.op);
            if (op == abi::OpCode::kWrite) {
                reply_status = static_cast<uint32_t>(handle_write(msg));
                continue;
            }
            if (op != abi::OpCode::kRead) continue;

            if (msg.file_offset == 0u) format_status(_text);

            if (msg.shm_id != 0u) {
                char* page = _shm.map(_ring, msg.shm_id, msg.shm_offset, msg.len);
                if (!page) {
                    reply_status = static_cast<uint32_t>(abi::kErrInval);
                    continue;
                }
                size_t at = 0u;
                const size_t n = usr::read_window(_text.size(), msg.file_offset, msg.len, &at);
                if (n > 0u) __builtin_memcpy(page + msg.shm_offset, _text.data() + at, n);
                if (n < msg.len) page[msg.shm_offset + n] = '\0';
                reply_status = static_cast<uint32_t>(n);
            } else {
                size_t at = 0u;
                const size_t n = usr::read_window(_text.size(), msg.file_offset, msg.len, &at);
                reply_addr = reinterpret_cast<uintptr_t>(_text.data() + at);
                reply_len = static_cast<uint32_t>(n);
                reply_status = static_cast<uint32_t>(n);
            }
        }
    }

private:
    void format_status(usr::Vec<char>& out) const {
        out.clear();
        for (const ClusterEntry& c : _clusters) {
            const uint8_t cur = c.dvfs.current_pstate();
            const uint8_t tgt = c.dvfs.target_pstate();
            const uint8_t max_ps = c.dvfs.max_pstate();
            const uint64_t hz = c.dvfs.read_pll_hz();
            const uint64_t khz = c.domain.khz[cur] ? c.domain.khz[cur] : hz / 1000ULL;
            const uint64_t ticks = c.dvfs.last_change_ticks();
            const char* compat = c.compat[0] ? c.compat : "apple,cluster-cpufreq";
            (void)out.fmt("cluster%u compat=%s cur_ps=%u tgt_ps=%u max_ps=%u freq_khz=%llu pll_hz=%llu last_chg=%llu governor=%s\n",
                          static_cast<unsigned>(c.index), compat,
                          static_cast<unsigned>(cur), static_cast<unsigned>(tgt), static_cast<unsigned>(max_ps),
                          static_cast<unsigned long long>(khz), static_cast<unsigned long long>(hz),
                          static_cast<unsigned long long>(ticks), c.domain.automatic ? "balanced" : "manual");
        }
    }

    int32_t handle_write(const abi::IpcMsg& msg) {
        if ((msg.client_caps & abi::kCapHwCtl) == 0) return abi::kErrPerm;

        const char* src = nullptr;
        if (msg.shm_id != 0u) {
            char* page = _shm.map(_ring, msg.shm_id, msg.shm_offset, msg.len);
            if (!page) return abi::kErrInval;
            src = page + msg.shm_offset;
        } else {
            if (msg.len > sizeof(msg.data)) return abi::kErrInval;
            src = msg.data;
        }

        uint32_t cluster_id = 0u, pstate = 0u;
        if (!parse_pstate_cmd(src, msg.len, cluster_id, pstate)) return abi::kErrInval;
        if (cluster_id >= _clusters.size()) return abi::kErrInval;

        ClusterEntry& target = _clusters[cluster_id];
        if (pstate == UINT32_MAX) {
            if (!target.domain.members) return abi::kErrInval;
            target.domain.automatic = true;
            return static_cast<int32_t>(msg.len);
        }
        if (pstate > target.dvfs.max_pstate()) return abi::kErrInval;
        if (!target.dvfs.set_pstate(static_cast<uint8_t>(pstate))) return abi::kErrIo;
        target.domain.automatic = false;
        return static_cast<int32_t>(msg.len);
    }

    abi::IoRing&            _ring;
    usr::Vec<ClusterEntry>& _clusters;
    usr::ClientShmWindow    _shm;
    usr::Vec<char>          _text;
};

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    usr::Vec<ClusterEntry> clusters;
    usr::Vec<abi::CpuTopo> topo;
    if (!usr::read_topology(topo, [&](const char* path, usr::Vec<char>& out) { return usr::read_all(ring, path, out); }))
        topo.clear();
    apple::DomainTree tree(ring);
    usr::for_each_platform_dev(ring, [&](uint32_t dev_idx, const abi::PlatformDevInfo& dev) {
        if (!dev.mmio_va || dev.mmio_size < apple::kDvfsRegPllFactor + 8) return true;
        uint32_t dt_hz = 0u;
        (void)usr::dt_prop_u32(ring, dev_idx, "clock-frequency", dt_hz);
        const uint64_t ref_hz = dt_hz ? static_cast<uint64_t>(dt_hz)
                                      : (dev.clock_hz ? static_cast<uint64_t>(dev.clock_hz) : apple::kDvfsDefaultRefHz);

        ClusterEntry entry{};
        entry.index = static_cast<uint32_t>(clusters.size());
        copy_cstr(entry.compat, sizeof(entry.compat), dev.compat);
        if (entry.dvfs.init(static_cast<uintptr_t>(dev.mmio_va), dev.compat, ref_hz)) {
            uint32_t handle;
            if (!usr::str_eq(dev.compat, "apple,cluster-cpufreq") && usr::dt_prop_u32(ring, dev_idx, "phandle", handle))
                (void)tree.discover(handle, topo, entry.dvfs.max_pstate(), entry.domain);
            (void)clusters.push(entry);
        }
        return true;
    }, abi::kPlatformAppleCpufreq, 64); // Apple HAL publishes up to 64 platform devices.

    if (clusters.empty()) usr::exit(ring, 0);

    usr::KlogLine(ring).s("[apple-cpufreq] discovered ").u(static_cast<uint32_t>(clusters.size()))
        .s(" CPU DVFS cluster(s), serving ").s(kServePath);

    void* const mem = usr::malloc(sizeof(CpufreqService));
    if (!mem) usr::exit(ring, 1);
    auto* svc = new (mem) CpufreqService(ring, clusters);
    svc->run();
}
