// Model of a DWC2 host with buffer DMA, a high speed hub with transaction translators, devices and a cache that DMA bypasses
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <sys/mman.h>
#include <vector>

using Bytes = std::vector<uint8_t>;

struct Faults {
    std::vector<std::string> list{};
    void operator()(const std::string& what) {
        if (list.size() < 20u) list.push_back(what);
    }
};

// RAM that the CPU sees through its cache: DMA reads and writes `ram`, the program the mapping at `va`.
struct Memory {
    static constexpr uint32_t kLine = 32;
    struct Block {
        uintptr_t va = 0;
        uint64_t  pa = 0;
        Bytes     ram{}, clean{};
        bool      uncached = false;
    };
    bool noncoherent = false;
    uint64_t next_pa = 0x30000000u, syncs = 0;
    std::deque<Block> blocks{};
    Faults& fault;

    explicit Memory(Faults& f) : fault(f) {}
    ~Memory() { for (Block& b : blocks) munmap(reinterpret_cast<void*>(b.va), b.ram.size()); }

    bool alloc(uint32_t len, uint64_t* va, uint64_t* pa, bool uncached = false) {
        void* const p = mmap(nullptr, len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (p == MAP_FAILED) return false;
        *va = reinterpret_cast<uintptr_t>(p), *pa = next_pa;
        blocks.push_back({reinterpret_cast<uintptr_t>(p), next_pa, Bytes(len), Bytes(len), uncached});
        next_pa += len + 0x10000u;
        return true;
    }
    // Write back and invalidate, whole lines
    void sync(uintptr_t va, uint64_t len) {
        ++syncs;
        for (Block& b : blocks) {
            if (va < b.va || va >= b.va + b.ram.size()) continue;
            for (uint64_t at = (va - b.va) & ~uint64_t{kLine - 1u}; at < va - b.va + len; at += kLine) {
                auto* const cpu = reinterpret_cast<uint8_t*>(b.va + at);
                if (memcmp(cpu, &b.clean[at], kLine) != 0) memcpy(&b.ram[at], cpu, kLine);
                memcpy(cpu, &b.ram[at], kLine);
                memcpy(&b.clean[at], cpu, kLine);
            }
            return;
        }
        fault("cache maintenance outside of the DMA memory");
    }
    uint8_t* dma(uint64_t pa, uint32_t len) {
        if (!len) return nullptr;
        for (Block& b : blocks) {
            if (pa < b.pa || pa + len > b.pa + b.ram.size()) continue;
            return noncoherent && !b.uncached ? &b.ram[pa - b.pa] : reinterpret_cast<uint8_t*>(b.va + (pa - b.pa));
        }
        fault("DMA outside of the memory");
        return nullptr;
    }
};

enum class Ans { kAck, kNak, kNyet, kStall, kNone };
enum Pid : uint32_t { kPid0 = 0, kPid2 = 1, kPid1 = 2, kPidM = 3 };

struct Endpoint {
    uint8_t  type = 2; // as in HCCHAR
    uint32_t mps = 64, mult = 1;
    bool     toggle = false;
    bool     full = false;      // answered NYET: wants a PING before the next packet
    std::deque<Ans>   script{}; // the answers to the next transactions
    std::deque<Bytes> tx{};     // packets for the host
    std::function<bool(Bytes&)> source{}; // makes one when `tx` is empty
    Bytes    rx{};
    std::vector<uint32_t> sizes{}, frames{};
    uint64_t asked = 0;
};

struct Device {
    uint8_t addr = 0, speed = 2; // 0 low, 1 full, 2 high
    uint8_t hub = 0, port = 0;
    std::map<uint32_t, Endpoint> eps{}; // number, +16 for IN
    // Control endpoint
    uint32_t mps0 = 64;
    Bytes setup{}, reply{}, got{};
    std::deque<Ans> script0{};
    bool toggle0 = false;
    uint32_t sent = 0;
    int new_addr = -1;
    std::vector<Bytes> requests{};

    Ans control(bool in, bool is_setup, Bytes& data, uint32_t& pid, Faults& fault) {
        if (is_setup) {
            if (data.size() != 8u) fault("setup packet of the wrong size");
            setup = data, sent = 0, toggle0 = true;
            got.clear();
            requests.push_back(data);
        }
        if (!script0.empty()) {
            const Ans a = script0.front();
            script0.pop_front();
            if (a != Ans::kAck && a != Ans::kNyet) return a;
        }
        if (is_setup) return Ans::kAck;
        const uint32_t want = setup[6] | setup[7] << 8;
        const bool data_in = (setup[0] & 0x80u) && want;
        if (in) {
            data.clear();
            if (data_in) {
                const uint32_t all = std::min<uint32_t>(want, uint32_t(reply.size())), n = std::min(mps0, all - std::min(all, sent));
                data.assign(reply.begin() + sent, reply.begin() + sent + n);
                sent += n;
            } else if (setup[1] == 5u && !setup[0]) {
                new_addr = setup[2];
            }
            pid = toggle0 ? kPid1 : kPid0;
            toggle0 = !toggle0;
            return Ans::kAck;
        }
        if (data_in ? !data.empty() : data.size() > mps0) fault("data in the wrong stage of a control transfer");
        if (data_in ? pid != kPid1 : pid != (toggle0 ? kPid1 : kPid0)) fault("toggle of a control transfer");
        toggle0 = !toggle0;
        got.insert(got.end(), data.begin(), data.end());
        return Ans::kAck;
    }

    Ans transact(uint32_t num, bool in, bool is_setup, Bytes& data, uint32_t& pid, uint32_t frame, Faults& fault) {
        if (!num) {
            const Ans a = control(in, is_setup, data, pid, fault);
            return a;
        }
        const auto it = eps.find(num + (in ? 16u : 0u));
        if (it == eps.end()) return Ans::kNone;
        Endpoint& e = it->second;
        ++e.asked;
        Ans a = Ans::kAck;
        if (!e.script.empty()) {
            a = e.script.front();
            e.script.pop_front();
            if (a != Ans::kAck && a != Ans::kNyet) return a;
        }
        e.frames.push_back(frame);
        if (in) {
            data.clear();
            if (!e.tx.empty()) {
                data = e.tx.front();
                e.tx.pop_front();
            } else if (!e.source || !e.source(data)) {
                e.frames.pop_back();
                return e.type == 1u ? Ans::kNone : Ans::kNak;
            }
            pid = e.toggle ? kPid1 : kPid0;
        } else {
            if (e.type != 1u && pid != (e.toggle ? kPid1 : kPid0)) return a; // a repetition: acknowledged and dropped
            e.rx.insert(e.rx.end(), data.begin(), data.end());
            e.sizes.push_back(uint32_t(data.size()));
        }
        if (e.type != 1u) e.toggle = !e.toggle;
        return a;
    }
};

struct Config {
    uint32_t id = 0x4F54280Au, hw2 = 0x228DDD50u, hw3 = 0x0FF000E8u, hw4 = 0x1FF00020u; // BCM2835
    uint32_t rx = 4096, np = 4096, per = 4096; // words after a reset
    uint32_t alias = 0;                        // of the memory on the bus of the core
};

struct Core {
    struct Chan {
        uint32_t chr = 0, splt = 0, intr = 0, mask = 0, siz = 0, dma = 0;
        bool     on = false, disabling = false;
        uint64_t at = 0;
    };
    struct Split { // a transaction in a translator
        uint8_t  hub, port, addr, ep;
        uint64_t ready;
        Ans      ans;
        Bytes    data;
        uint32_t pid;
    };
    struct Iso {
        uint8_t  addr = 0, ep = 0;
        bool     in = false;
        uint32_t frame = 0, parts = 0;
        Bytes    data{};
        bool     valid = false;
    };

    Config cfg;
    Memory& mem;
    Faults& fault;
    std::map<uint32_t, uint32_t> regs{};
    std::vector<Chan> chan{};
    std::vector<Device*> devices{};
    std::vector<Split> splits{};
    std::map<uint32_t, Iso> isos{};
    uint64_t now = 0, bus_free = 0, zero = 0, slow_ns = 60000; // time of a translator for a transaction
    uint32_t hprt = 0, gint = 0, bus_speed = 1; // 2 high, as in Device
    uint32_t enables = 0, pings = 0, resets = 0, sofs = 0, most_busy = 0;
    bool     plugged = false, stuck = false; // `stuck`: channels do not halt
    int      only_irq = -1;

    Core(const Config& c, Memory& m, Faults& f) : cfg(c), mem(m), fault(f), chan((c.hw2 >> 14 & 15u) + 1u) { reset(); }

    bool high() const { return bus_speed == 2u; }
    uint64_t frame_ns() const { return high() ? 125000u : 1000000u; }
    uint32_t frame_at(uint64_t t) const { return uint32_t((t - zero) / frame_ns()) & 0x3FFFu; }
    uint32_t frame() const { return frame_at(now); }

    void reset() {
        ++resets;
        for (Chan& c : chan) c = Chan{};
        regs = {{0x24u, cfg.rx}, {0x28u, cfg.np << 16}, {0x100u, cfg.per << 16}, {0x0Cu, regs[0x0Cu]}};
        gint = 1u | 1u << 26;
        hprt &= 1u;
        if (plugged) hprt |= 1u | 1u << 1;
        stuck = false;
    }
    void plug(uint32_t speed) { bus_speed = speed, plugged = true, hprt |= 3u; }
    void unplug() {
        plugged = false;
        if (hprt & 4u) hprt |= 8u;
        hprt = (hprt & ~5u);
        gint |= 1u << 29;
    }
    uint32_t haint() const {
        uint32_t v = 0;
        for (uint32_t c = 0; c < chan.size(); ++c) if (chan[c].intr & chan[c].mask) v |= 1u << c;
        return v;
    }
    uint32_t gintsts() {
        return gint | ((hprt & 0x2Au) ? 1u << 24 : 0u) | ((haint() & regs[0x418u]) ? 1u << 25 : 0u);
    }
    bool irq() { return (regs[0x08u] & 1u) && (gintsts() & regs[0x18u]); }

    uint32_t read(uint32_t off) {
        now += 100;
        run();
        if (off >= 0x500u && off < 0x500u + chan.size() * 0x20u) {
            const Chan& c = chan[(off - 0x500u) / 0x20u];
            switch (off & 0x1Fu) {
            case 0x00: return c.chr;
            case 0x04: return c.splt;
            case 0x08: return c.intr;
            case 0x0C: return c.mask;
            case 0x10: return c.siz;
            default: return c.dma;
            }
        }
        switch (off) {
        case 0x10: return regs[off] | 1u << 31;
        case 0x14: return gintsts();
        case 0x40: return cfg.id;
        case 0x48: return cfg.hw2;
        case 0x4C: return cfg.hw3;
        case 0x50: return cfg.hw4;
        case 0x408: return frame();
        case 0x414: return haint();
        case 0x440: return hprt | (hprt & 4u ? (2u - bus_speed) << 17 : 0u);
        default: return regs[off];
        }
    }

    void write(uint32_t off, uint32_t v) {
        now += 100;
        run();
        if (off >= 0x500u && off < 0x500u + chan.size() * 0x20u) return write_channel(chan[(off - 0x500u) / 0x20u], off & 0x1Fu, v);
        switch (off) {
        case 0x10:
            if (v & 1u) reset();
            regs[off] = (cfg.id & 0xFFFFu) >= 0x420Au ? (v & 1u ? 1u | 1u << 29 : 0u) : 0u;
            return;
        case 0x14: gint &= ~(v & (1u << 3 | 1u << 29)); return;
        case 0x24:
            if (v > cfg.rx) fault("receive FIFO larger than the memory");
            break;
        case 0x440: {
            const uint32_t w1c = v & 0x2Eu;
            const bool was = hprt & 1u << 8;
            hprt = (hprt & ~(1u << 8 | 1u << 12)) | (v & (1u << 8 | 1u << 12));
            hprt &= ~w1c;
            if (w1c & 4u) fault("port disabled by writing back its enable bit");
            if (was && !(v & 1u << 8) && plugged) {
                hprt |= 4u | 8u;
                zero = now;
                bus_free = now;
            }
            return;
        }
        default: break;
        }
        regs[off] = v;
    }

    void write_channel(Chan& c, uint32_t off, uint32_t v) {
        if (off == 0x08u) {
            c.intr &= ~v;
            return;
        }
        if (off == 0x0Cu) c.mask = v;
        if (c.on && off != 0x00u && off != 0x0Cu) fault("register of a running channel written");
        if (off == 0x04u) c.splt = v;
        if (off == 0x10u) c.siz = v;
        if (off == 0x14u) c.dma = v;
        if (off != 0x00u) return;
        if (v & 1u << 30) {
            if (!c.on) fault("idle channel disabled");
            c.disabling = true;
            c.at = now + 1000;
            return;
        }
        if (!(v & 1u << 31)) {
            c.chr = v;
            return;
        }
        if (c.on) fault("running channel enabled");
        if (c.intr) fault("channel enabled with interrupts pending");
        if (!(hprt & 4u)) fault("channel enabled on a disabled port");
        ++enables;
        c.chr = v, c.on = true, c.disabling = false;
        const uint32_t type = v >> 18 & 3u;
        c.at = now + 2000;
        if (type & 1u) { // the next frame of the right parity
            uint64_t n = (now - zero) / frame_ns() + 1u;
            if ((n & 1u) != (v >> 29 & 1u)) ++n;
            c.at = zero + n * frame_ns() + 500u;
        }
        uint32_t busy = 0;
        for (const Chan& x : chan) busy += x.on;
        most_busy = std::max(most_busy, busy);
    }

    // To the time `end`, or to the first interrupt
    void advance(uint64_t end, bool to_irq = false) {
        while (now < end && !(to_irq && irq())) {
            uint64_t next = end;
            for (const Chan& c : chan) if (c.on && c.at < next) next = c.at;
            const uint64_t sof = zero + ((now - zero) / frame_ns() + 1u) * frame_ns();
            if ((hprt & 4u) && sof < next) next = sof;
            now = std::max(now, next);
            if ((hprt & 4u) && now == sof) {
                gint |= 1u << 3;
                if (regs[0x18u] & 1u << 3) ++sofs;
            }
            run();
        }
    }

    void halt(Chan& c, uint32_t why) {
        c.intr |= why | 1u << 1;
        c.on = c.disabling = false;
        c.chr &= ~(3u << 30);
    }

    void run() {
        for (Chan& c : chan) {
            if (!c.on || c.at > now) continue;
            if (stuck || (!c.disabling && !(hprt & 4u))) { // without a port nothing happens
                c.at = now + 100000u;
                continue;
            }
            if (c.disabling) {
                halt(c, 0u);
                continue;
            }
            if (c.splt >> 31) split(c);
            else packet(c);
        }
    }

    Device* find(uint32_t addr) {
        for (Device* d : devices) if (d->addr == addr) return d;
        return nullptr;
    }

    struct Fields {
        uint32_t mps, ep, type, count, addr;
        bool in, low;
    };
    static Fields fields(uint32_t v) {
        return {v & 0x7FFu, v >> 11 & 15u, v >> 18 & 3u, v >> 20 & 3u, v >> 22 & 0x7Fu, bool(v & 1u << 15), bool(v & 1u << 17)};
    }

    uint8_t* buffer(const Chan& c, uint32_t len) {
        if (c.dma & 3u) fault("DMA address not aligned");
        if (c.dma < cfg.alias) {
            fault("DMA address without the offset of the bus");
            return nullptr;
        }
        return mem.dma(c.dma - cfg.alias, len);
    }

    void take(Chan& c, const Fields& f, const Bytes& data) {
        const uint32_t room = c.siz & 0x7FFFFu;
        if (data.size() > room || room % f.mps) fault("receive size of a channel is not a multiple of its packets");
        if (uint8_t* const to = buffer(c, uint32_t(data.size())); to && !data.empty()) memcpy(to, data.data(), data.size());
        c.siz -= uint32_t(data.size());
        c.dma += uint32_t(data.size());
    }

    static void one_packet_less(Chan& c) { c.siz -= 1u << 19; }

    void packet(Chan& c) {
        const Fields f = fields(c.chr);
        const uint32_t left = c.siz >> 19 & 0x3FFu;
        uint32_t pid = c.siz >> 29 & 3u;
        const bool setup = f.type == 0u && !f.in && pid == kPidM;
        if (!left) return fault("channel without packets"), halt(c, 1u << 7);
        const bool ping = c.siz >> 31;
        if (ping) {
            ++pings;
            c.siz &= ~(1u << 31);
            if (f.in || !high()) fault("PING on an endpoint without it");
        }
        Device* const d = find(f.addr);
        if (d && high() && d->speed != 2u) fault("full or low speed device addressed without a split");
        if (d && f.low != (d->speed == 0u)) fault("low speed bit of a channel");
        if (!d) return halt(c, 1u << 7);
        if (f.type == 1u) return isoc(c, f, *d);
        if (!f.in && f.ep && d->eps.count(f.ep)) {
            bool& full = d->eps[f.ep].full;
            if (full && !ping) fault("OUT packet without a PING after NYET");
            full = false;
        }
        Bytes data{};
        const uint32_t n = std::min(f.mps, c.siz & 0x7FFFFu);
        if (!f.in) {
            if (const uint8_t* const from = buffer(c, n); from) data.assign(from, from + n);
        }
        const uint32_t expect = pid;
        const Ans a = d->transact(f.ep, f.in, setup, data, pid, frame(), fault);
        bus_free = std::max(now, bus_free) + 2000u + uint64_t(data.size() + 13u) * (high() ? 17u : f.low ? 5400u : 670u);
        c.at = bus_free;
        switch (a) {
        case Ans::kNone: return halt(c, 1u << 7);
        case Ans::kStall: return halt(c, 1u << 3);
        case Ans::kNak:
            c.intr |= 1u << 4;
            c.at = now + 40000u;
            if (f.type == 3u) halt(c, 1u << 4);
            return;
        default: break;
        }
        c.intr |= a == Ans::kNyet ? 1u << 6 : 1u << 5;
        if (a == Ans::kNyet && f.ep) d->eps[f.ep].full = true;
        if (f.in) {
            if (pid != expect) return halt(c, 1u << 10);
            if (data.size() > f.mps) return halt(c, 1u << 8);
            take(c, f, data);
        } else {
            c.siz -= n;
            c.dma += n;
        }
        one_packet_less(c);
        c.siz ^= (pid == kPidM ? 0u : 1u) << 30;
        if (left == 1u || (f.in && data.size() < f.mps)) return halt(c, 1u);
        if (a == Ans::kNyet) return halt(c, 0u);
    }

    void isoc(Chan& c, const Fields& f, Device& d) {
        const uint32_t packets = c.siz >> 19 & 0x3FFu;
        static constexpr uint32_t kFirst[2][3] = {{kPid0, kPidM, kPidM}, {kPid0, kPid1, kPid2}};
        if (packets > 3u || packets != f.count || (c.siz >> 29 & 3u) != kFirst[f.in][packets - 1u]) fault("packets of a high bandwidth endpoint");
        uint32_t pid = 0;
        for (uint32_t i = 0; i < packets; ++i) {
            Bytes data{};
            const uint32_t n = std::min(f.mps, c.siz & 0x7FFFFu);
            if (!f.in) {
                if (const uint8_t* const from = buffer(c, n); from) data.assign(from, from + n);
            }
            if (d.transact(f.ep, f.in, false, data, pid, frame(), fault) != Ans::kAck) return halt(c, 1u << 7);
            if (f.in) take(c, f, data);
            else c.siz -= n, c.dma += n;
            one_packet_less(c);
            if (f.in && data.size() < f.mps) break;
        }
        halt(c, 1u | 1u << 5);
    }

    void split(Chan& c) {
        const Fields f = fields(c.chr);
        const auto hub = uint8_t(c.splt >> 7 & 0x7Fu), port = uint8_t(c.splt & 0x7Fu);
        const bool complete = c.splt >> 16 & 1u;
        const uint32_t pos = c.splt >> 14 & 3u;
        Device* const d = find(f.addr);
        bus_free = std::max(now, bus_free) + 3000u;
        if (!high() || (d && (d->hub != hub || d->port != port))) fault("split to the wrong translator");
        if (d && f.low != (d->speed == 0u)) fault("low speed bit of a split");
        if ((c.siz >> 19 & 0x3FFu) != 1u) fault("split of more than one packet");
        if (f.type == 1u) return split_isoc(c, f, d, complete, pos, uint32_t(hub) << 8 | port);
        if (pos != 3u && !complete) fault("parts of a packet that is not isochronous");
        if (f.type & 1u) fault("interrupt split without a schedule of microframes");
        auto at = splits.begin();
        uint32_t used = 0;
        for (auto i = splits.begin(); i != splits.end();) {
            const bool same = i->addr == f.addr && i->ep == (f.ep | (f.in && f.ep ? 16u : 0u));
            if (same && !complete) {
                i = splits.erase(i);
                at = splits.begin();
                continue;
            }
            if (same) at = i;
            used += i->hub == hub && i->port == port;
            ++i;
        }
        if (!complete) {
            if (used >= 2u) return halt(c, 1u << 4);
            Bytes data{};
            uint32_t pid = c.siz >> 29 & 3u;
            const uint32_t n = std::min(f.mps, c.siz & 0x7FFFFu);
            const bool setup = !f.ep && !f.in && pid == kPidM;
            if (!f.in) {
                if (const uint8_t* const from = buffer(c, n); from) data.assign(from, from + n);
            }
            const Ans a = d ? d->transact(f.ep, f.in, setup, data, pid, frame(), fault) : Ans::kNone;
            splits.push_back({hub, port, uint8_t(f.addr), uint8_t(f.ep | (f.in && f.ep ? 16u : 0u)), now + slow_ns, a, data, pid});
            return halt(c, 1u << 5);
        }
        if (at == splits.end() || at->addr != f.addr) return fault("complete split without a start"), halt(c, 1u << 3);
        if (at->ready > now) return halt(c, 1u << 6);
        const Split s = *at;
        splits.erase(at);
        if (s.ans == Ans::kNak) return halt(c, 1u << 4);
        if (s.ans == Ans::kStall) return halt(c, 1u << 3);
        if (s.ans == Ans::kNone) return halt(c, 1u << 7);
        if (f.in) {
            if (s.pid != (c.siz >> 29 & 3u)) return halt(c, 1u << 10);
            take(c, f, s.data);
        } else if (c.siz & 0x7FFFFu) {
            fault("complete split with data");
        }
        one_packet_less(c);
        halt(c, 1u | 1u << 5);
    }

    void split_isoc(Chan& c, const Fields& f, Device* d, bool complete, uint32_t pos, uint32_t tt) {
        Iso& s = isos[tt << 1 | f.in];
        const uint32_t micro = frame();
        if (!complete) {
            if (f.in) {
                s = Iso{uint8_t(f.addr), uint8_t(f.ep), true, micro, 0u, {}, false};
                uint32_t pid = 0;
                s.valid = d && d->transact(f.ep, true, false, s.data, pid, micro >> 3, fault) == Ans::kAck;
                if ((micro & 7u) > 3u) fault("isochronous split started too late in its frame");
                return halt(c, 1u << 5);
            }
            const uint32_t n = c.siz & 0x7FFFFu;
            const bool first = pos >= 2u, last = pos & 1u;
            if (n > 188u || (!last && n != 188u)) fault("part of an isochronous packet of the wrong size");
            if (first) s = Iso{uint8_t(f.addr), uint8_t(f.ep), false, micro, 0u, {}, true};
            else if (s.addr != f.addr || micro != ((s.frame + s.parts) & 0x3FFFu)) s.valid = false;
            if ((micro & 7u) > 5u) fault("isochronous split too late in its frame");
            if (const uint8_t* const from = buffer(c, n); from) s.data.insert(s.data.end(), from, from + n);
            ++s.parts;
            uint32_t pid = kPid0;
            if (last && s.valid && d) (void)d->transact(f.ep, false, false, s.data, pid, micro >> 3, fault);
            return halt(c, 1u << 5);
        }
        const int32_t part = int32_t((micro - s.frame) & 0x3FFFu) - 2;
        if (part < 0 || !s.in || s.addr != f.addr) return halt(c, 1u << 6);
        if (!s.valid) return halt(c, 1u << 7);
        if (uint32_t(part) != s.parts || s.parts * 188u > s.data.size()) return halt(c, 1u << 6);
        const uint32_t from = s.parts++ * 188u, to = std::min<uint32_t>(uint32_t(s.data.size()), from + 188u);
        const bool last = to == s.data.size();
        c.siz = (c.siz & ~(3u << 29)) | (last ? kPid0 : kPidM) << 29;
        take(c, f, Bytes(s.data.begin() + from, s.data.begin() + to));
        if (last) s.valid = false;
        one_packet_less(c);
        halt(c, 1u | 1u << 5);
    }
};
