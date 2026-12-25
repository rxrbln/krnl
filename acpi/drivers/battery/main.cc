// Batteries and AC adapters in /dev/battery: ACPI control methods and Smart Batteries
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "acpi/client/client.h"
#include "acpi/drivers/battery/battery.h"
#include "i2c/client/client.h"
#include "user/common/klog.h"
#include "user/common/mem.h"

KRNL_MOD_NAME("acpi-battery-drv");
KRNL_MOD_ROLE("battery");
KRNL_MOD_CAPS("server,super"); // /dev/acpi/eval runs firmware methods, including _PSR and _BST.
KRNL_MOD_AUTO(1);
KRNL_MATCH_ACPI("ACPI0003");
KRNL_MATCH_ACPI("PNP0C0A");
KRNL_MATCH_ACPI("ACPI0002");

namespace {

using battery::Text;

constexpr char kFile[] = "/dev/battery";
constexpr uint64_t kMaxAgeUs = 1'000'000, kMaxInfoAgeUs = 600'000'000;
constexpr uint64_t kBusCheck = 0, kDeviceCheck = 1, kEject = 3, kInfoChange = 0x81; // values of a Notify

struct Device {
    enum class Kind : uint8_t { kAdapter, kMethods, kSmart };
    Kind kind = Kind::kAdapter;
    Text path;              // with a final 0
    Text host;              // smart: the SMBus controller, which gets its events
    uint8_t ec_base = 0, id = 0;
    bool manager = false, shared = false; // smart: presence comes from a manager, which also selects one of several
    bool known = false;     // read at least once
    bool logged = false;    // initial presence already logged to klog
    bool present = false, online = false;
    bool warned = false;
    uint64_t info_at = 0;   // 0: the rarely changing values have to be read
    battery::Info info;
    battery::Status status;
};

bool same(const Text& path, const char* p, size_t n) { return path.size() == n + 1 && !__builtin_memcmp(path.data(), p, n); }

// Reads of /acpi/event block, so they have a thread. It lends its page to the main thread.
struct Events {
    abi::IoRing ring;
    volatile uint32_t given, taken;
    const char* text;
    size_t len;
    alignas(16) char stack[8192];

    static void run(uintptr_t arg) {
        Events& e = *reinterpret_cast<Events*>(arg);
        usr::ring_init(e.ring);
        const int32_t fd = usr::p9_open(e.ring, "/dev/acpi/event", abi::kOpenRead);
        usr::SharedPage page(e.ring);
        for (int32_t n; fd >= 0 && (n = page.read(fd, 0)) > 0;) {
            e.text = page.data(), e.len = static_cast<size_t>(n);
            const uint32_t turn = __atomic_add_fetch(&e.given, 1u, __ATOMIC_ACQ_REL);
            (void)usr::futex_wake(e.ring, &e.given);
            for (uint32_t t; (t = __atomic_load_n(&e.taken, __ATOMIC_ACQUIRE)) != turn;) (void)usr::futex_wait(e.ring, &e.taken, t);
        }
        usr::thread_exit(e.ring);
    }
};

class Service {
public:
    explicit Service(abi::IoRing& ring) : ring_(ring), acpi_(ring), smbus_(ring) {}

    [[noreturn]] void run(Events& events) {
        const int32_t ep = usr::ring_call(ring_, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kFile), sizeof(kFile) - 1, 0, 3), 0644));
        if (ep < 0) {
            usr::KlogLine(ring_).s("[battery] cannot serve ").s(kFile);
            usr::exit(ring_, 1);
        }
        find();
        refresh();
        uint32_t seen = 0;
        for (;;) {
            abi::IpcMsg msg{};
            abi::Sqe q = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), abi::kIpcRecvWakeFutex, 4);
            q.aux[2] = reinterpret_cast<uintptr_t>(&events.given), q.offset = seen;
            if (usr::ring_call(ring_, q) > 0) answer(msg);
            const uint32_t given = __atomic_load_n(&events.given, __ATOMIC_ACQUIRE);
            if (given == seen) continue;
            handle(events.text, events.text + events.len);
            seen = given;
            __atomic_store_n(&events.taken, seen, __ATOMIC_RELEASE);
            (void)usr::futex_wake(ring_, &events.taken);
        }
    }

private:
    // --- Devices ---

    void find() {
        usr::Vec<Device*> old = static_cast<usr::Vec<Device*>&&>(devices_);
        const auto add = [&](const char* path, Device::Kind kind, uint8_t id) -> Device* {
            Device* d = nullptr;
            for (Device*& o : old) if (o && o->kind == kind && o->id == id && same(o->path, path, usr::cstr_len(path))) d = o, o = nullptr;
            if (!d && !(d = usr::make<Device>())) return nullptr;
            d->kind = kind, d->id = id;
            if (d->path.empty()) d->path.append(path, usr::cstr_len(path) + 1);
            if (!d->path.failed() && devices_.push(d)) return d;
            usr::destroy(d);
            return nullptr;
        };
        acpi_.each("ACPI0003", [&](const char* path) { (void)add(path, Device::Kind::kAdapter, 0); });
        acpi_.each("PNP0C0A", [&](const char* path) { (void)add(path, Device::Kind::kMethods, 0); });
        acpi_.each("ACPI0002", [&](const char* path) {
            uint64_t count = 0, ec = 0;
            size_t parent = usr::cstr_len(path);
            while (parent && path[parent] != '.') --parent;
            Text host;
            host.append(path, parent), host.push('\0');
            // _SBS: 0 for one battery without a manager, else the number of batteries behind one
            if (!acpi_.eval_int(path, "_SBS", &count) || count > 4 || !acpi_.eval_int(host.data(), "_EC", &ec)) return;
            for (uint8_t i = 0; i < (count ? count : 1); ++i) {
                Device* const d = add(path, Device::Kind::kSmart, i);
                if (!d) return;
                d->manager = count, d->shared = count > 1, d->ec_base = static_cast<uint8_t>(ec >> 8);
                (void)d->host.copy_from(host);
            }
        });
        for (Device* o : old) if (o) usr::destroy(o);
    }

    bool read_smart(Device& d, bool* present) {
        uint16_t state = 0;
        if (!smbus_.is_open() && !smbus_.open(abi::kI2cDriverAcpiEc, d.ec_base)) return false;
        if (d.manager) {
            if (!smbus_.read_word(battery::kSmartManager, battery::kManagerState, &state)) return smbus_.close(), false;
            if (!(*present = state >> d.id & 1)) return true;
            const uint16_t mine = static_cast<uint16_t>(1u << (12 + d.id));
            if (d.shared && (state & 0xF000) != mine && !smbus_.write_word(battery::kSmartManager, battery::kManagerState, static_cast<uint16_t>((state & 0x0FFF) | mine))) return false;
        }
        return *present = battery::read_smart(smbus_, d.info, d.status);
    }

    bool read_methods(Device& d, bool* present, uint64_t now) {
        uint64_t sta = 0;
        const char* const path = d.path.data();
        *present = !acpi_.eval_int(path, "_STA", &sta) || (sta & 0x10); // without _STA everything is there
        if (!*present) return d.info_at = 0, true;
        if (!d.info_at || now - d.info_at > kMaxInfoAgeUs) {
            const bool ok = (acpi_.eval(path, "_BIX") == 0 && battery::parse_info(acpi_.reply(), true, d.info)) ||
                            (acpi_.eval(path, "_BIF") == 0 && battery::parse_info(acpi_.reply(), false, d.info));
            if (!ok) return false;
            d.info_at = now ? now : 1;
        }
        return acpi_.eval(path, "_BST") == 0 && battery::parse_status(acpi_.reply(), d.status);
    }

    void read(Device& d, uint64_t now) {
        bool present = false;
        if (d.kind == Device::Kind::kAdapter) {
            uint64_t v = 0;
            if (!acpi_.eval_int(d.path.data(), "_PSR", &v)) return;
            if (!d.known || d.online != (v != 0)) usr::KlogLine(ring_).s("[battery] AC adapter ").s(v ? "connected" : "disconnected");
            d.online = v != 0, d.known = true;
            return;
        }
        if (!(d.kind == Device::Kind::kSmart ? read_smart(d, &present) : read_methods(d, &present, now))) return void(d.known = false);
        if (present && (!d.logged || !d.present)) {
            Text t;
            battery::format(t, index_of(d), d.info, d.status), t.push('\0');
            usr::KlogLine(ring_).s("[battery] ").s(t.data());
            d.logged = true;
        } else if (!present && d.logged && d.present) {
            usr::KlogLine(ring_).s("[battery] battery").u(index_of(d)).s(" removed");
        }
        d.present = present, d.known = true;
        const bool low = present && d.status.critical;
        if (low && !d.warned) usr::KlogLine(ring_).s("[battery] battery").u(index_of(d)).s(" is nearly empty");
        d.warned = low;
    }

    void refresh() {
        read_at_ = usr::clock_us(ring_);
        for (Device* d : devices_) read(*d, read_at_);
    }

    uint32_t index_of(const Device& d) const { // adapters and batteries count on their own
        uint32_t n = 0;
        for (const Device* o : devices_) {
            if (o == &d) break;
            n += (o->kind == Device::Kind::kAdapter) == (d.kind == Device::Kind::kAdapter);
        }
        return n;
    }

    // --- Events ---

    void handle(const char* p, const char* const stop) {
        bool ours = false, search = false;
        while (p < stop) {
            const char *end = p, *space = p;
            while (end < stop && *end != '\n') ++end;
            while (space < end && *space != ' ') ++space;
            uint64_t value = 0;
            for (const char* q = space + 3; q < end; ++q) value = value << 4 | static_cast<uint64_t>(*q <= '9' ? *q - '0' : *q - 'a' + 10); // " 0x"
            search |= value == kBusCheck || value == kDeviceCheck || value == kEject || value == kInfoChange;
            for (Device* d : devices_) {
                const size_t n = static_cast<size_t>(space - p);
                if (!same(d->path, p, n) && !same(d->host, p, n)) continue;
                ours = true;
                if (value == kInfoChange) d->info_at = 0;
            }
            p = end + 1;
        }
        if (search) find();
        if (ours || search) refresh();
    }

    // --- File ---

    void show() {
        text_.clear();
        for (const Device* d : devices_) {
            const uint32_t index = index_of(*d);
            const bool adapter = d->kind == Device::Kind::kAdapter;
            if (!adapter && d->known && d->present) battery::format(text_, index, d->info, d->status);
            else {
                (void)text_.fmt("%s%u%s", adapter ? "ac" : "battery", index,
                                !d->known ? " state=unknown" : !adapter ? " state=absent" : d->online ? " online=1" : " online=0");
            }
            (void)text_.fmt(" path=%s\n", d->path.data());
        }
        if (text_.empty()) (void)text_.fmt("none\n");
    }

    void answer(const abi::IpcMsg& msg) {
        const auto op = static_cast<abi::OpCode>(msg.op);
        int32_t rc = op == abi::OpCode::kWrite ? static_cast<int32_t>(abi::kErrPerm) : 0;
        uintptr_t data = 0;
        uint32_t len = 0;
        if (op == abi::OpCode::kRead) {
            if (msg.file_offset == 0) {
                if (usr::clock_us(ring_) - read_at_ > kMaxAgeUs) refresh();
                show();
            }
            size_t at = 0;
            size_t n = usr::read_window(text_.size(), msg.file_offset, msg.len, &at);
            char* const page = msg.shm_id ? shm_.map(ring_, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
            if (page) __builtin_memcpy(page + msg.shm_offset, text_.data() + at, n);
            else if (!msg.shm_id) data = reinterpret_cast<uintptr_t>(text_.data() + at), len = static_cast<uint32_t>(n);
            rc = msg.shm_id && !page ? static_cast<int32_t>(abi::kErrInval) : static_cast<int32_t>(n);
        }
        (void)usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, data, len, static_cast<uint32_t>(rc), 6));
    }

    abi::IoRing& ring_;
    acpi::Client acpi_;
    i2c::Client smbus_; // one embedded controller has one SMBus for batteries
    usr::ClientShmWindow shm_;
    usr::Vec<Device*> devices_;
    Text text_;
    uint64_t read_at_ = 0;
};

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);
    Events* const events = usr::make<Events>();
    void* const mem = usr::malloc(sizeof(Service));
    if (!events || !mem) usr::exit(ring, 1);
    Service* const service = new (mem) Service(ring);
    if (usr::thread_spawn(ring, reinterpret_cast<uintptr_t>(&Events::run), reinterpret_cast<uintptr_t>(events->stack + sizeof(events->stack)),
                          reinterpret_cast<uintptr_t>(events)) < 0) usr::KlogLine(ring).s("[battery] no events");
    service->run(*events);
}
