// ACPI service: owns the namespace, runs its methods and events for drivers and tools below /acpi
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/acpi.h"
#include "acpi/acpi-srv/hardware.h"
#include "acpi/client/value.h"
#include "acpi/core/aml_util.h"
#include "acpi/core/events.h"
#include "acpi/core/eee_panel.h"
#include "acpi/core/pci_routes.h"
#include "user/common/klog.h"
#include "user/common/pm_hook.h"
#include "user/common/read_all.h"
#include "user/common/shm_map.h"

namespace acpi {
namespace {

struct Table {
    char name[8];
    uint8_t* data; // a copy: the originals are mapped uncached
    size_t len;
    uint64_t addr;
};

enum class Kind : uint8_t { kFree, kDir, kTables, kDevices, kNamespace, kEval, kEvent, kTable, kEc, kBusDir, kBusAttr, kThermal };

struct File {
    Kind kind = Kind::kFree;
    uint32_t table = 0;
    bool waits = false;     // a read of kEvent
    abi::IpcMsg read{};
    usr::Vec<uint8_t> in;   // request under construction
    usr::Vec<uint8_t> out;  // value, text or queued events
};

struct Service {
    explicit Service(abi::IoRing& r) : ring(r), hw(r), aml(hw.machine()), events(aml, hw.machine(), fadt, hw.ec, on_button) {}

    bool load();
    void start();
    [[noreturn]] void serve();

    static void on_notify(const Node* n, uint64_t value);
    static void on_button(void* ctx, Events::Button b);
    void publish(const Text& line);
    void log(const Text& t);

    bool add_table(uint64_t addr);
    const Table* table(const char* sig) const;
    void run_init(Node* from);
    void connect(Node* from, Space space);
    void find_ec();
    void route_interrupts();

    int32_t open(const abi::IpcMsg& msg);
    int32_t open_bus(const abi::IpcMsg& msg);
    int32_t read(File& f, const abi::IpcMsg& msg, const uint8_t** data);
    int32_t write(File& f, const abi::IpcMsg& msg);
    int32_t eval(File& f);
    int32_t read_ec(File& f, const abi::IpcMsg& msg, const uint8_t** data);
    int32_t write_ec(const uint8_t* pairs, uint32_t len);
    void devices(usr::Vec<uint8_t>& out);
    void objects(usr::Vec<uint8_t>& out);
    void encode(Writer& w, const Ptr& v, uint32_t depth);
    Ptr decode(Reader& r, uint32_t depth);
    int32_t pm_suspend(uint64_t state);
    int32_t pm_resume(uint64_t state);

    abi::IoRing& ring;
    Hardware hw;
    Fadt fadt;
    Aml aml;
    Events events;
    usr::PmHook pm;
    usr::Vec<Table> tables;
    usr::Vec<File*> files;
    usr::ClientShmWindow shm;
    uint32_t device_count = 0;
    int32_t bus_ep = -1, thermal_ep = -1;
    usr::Vec<Node*> zones;
    bool started = false; // otherwise the tables and eval only
};

Service* g = nullptr;

void num(Text& t, uint64_t v) {
    char b[24];
    t.append(b, usr::append_uint(b, 0, v));
}

void hex(Text& t, uint64_t v) {
    uint32_t digits = 1;
    while (digits < 16 && v >> (4 * digits)) ++digits;
    add_text(t, "0x");
    while (digits--) t.push("0123456789abcdef"[v >> (4 * digits) & 15]);
}

uint64_t get64(const uint8_t* p) { return get32(p) | static_cast<uint64_t>(get32(p + 4)) << 32; }

bool sum_ok(const uint8_t* p, size_t n) {
    uint8_t s = 0;
    while (n--) s = static_cast<uint8_t>(s + *p++);
    return !s;
}

void Service::log(const Text& t) {
    Text line;
    line.append(t.data(), t.size());
    if (line.push('\0')) usr::KlogLine(ring).s("[acpi] ").s(line.data());
}

// --- Tables and start ---

bool Service::add_table(uint64_t addr) {
    for (const Table& t : tables) if (t.addr == addr) return true;
    const uint8_t* const head = addr ? hw.map(addr, 36) : nullptr;
    const size_t len = head ? get32(head + 4) : 0;
    const uint8_t* const p = len >= 36 && len <= 0x1000000 ? hw.map(addr, len) : nullptr;
    Table t{{}, p ? static_cast<uint8_t*>(usr::malloc(len)) : nullptr, len, addr};
    if (!t.data) return false;
    for (size_t i = 0; i < len; ++i) t.data[i] = p[i];
    uint32_t same = 0, n = 0;
    for (const Table& o : tables) same += get32(o.data) == get32(t.data);
    while (n < 4) t.name[n] = static_cast<char>(t.data[n] > ' ' && t.data[n] < 127 ? t.data[n] : '_'), ++n;
    if (same > 99) same = 99;
    if (same >= 10) t.name[n++] = static_cast<char>('0' + same / 10);
    if (same) t.name[n++] = static_cast<char>('0' + same % 10);
    return tables.push(t);
}

const Table* Service::table(const char* sig) const {
    for (const Table& t : tables) if (!__builtin_memcmp(t.data, sig, 4)) return &t;
    return nullptr;
}

bool Service::load() {
    usr::Vec<char> text;
    uint64_t rsdp = 0;
    if (!usr::read_all(ring, "/dev/acpi", text)) return false;
    const char* const tend = text.data() + text.size();
    for (const char* p = text.data(); p < tend && *p; ++p) {
        if (static_cast<size_t>(tend - p) < 7u || __builtin_memcmp(p, "rsdp=0x", 7u) != 0) continue;
        for (p += 7; p < tend && digit(static_cast<uint8_t>(*p)) >= 0; ++p) rsdp = rsdp << 4 | static_cast<uint64_t>(digit(static_cast<uint8_t>(*p)));
        break;
    }
    const uint8_t* const r = rsdp && hw.init(on_notify) ? hw.map(rsdp, 36) : nullptr;
    if (!r) return false;
    const bool wide = r[15] >= 2 && get64(r + 24) && sum_ok(r, 36);
    const uint64_t root = wide ? get64(r + 24) : get32(r + 16);
    const uint8_t* list = hw.map(root, 36);
    const size_t len = list ? get32(list + 4) : 0;
    list = len >= 36 && len <= 0x10000 ? hw.map(root, len) : nullptr;
    if (!list) return false;
    for (size_t at = 36; at + (wide ? 8 : 4) <= len; at += wide ? 8 : 4) (void)add_table(wide ? get64(list + at) : get32(list + at));
    const Table* const f = table("FACP");
    if (!f || !parse_fadt(f->data, f->len, fadt)) return false;
    const bool mac = !__builtin_memcmp(f->data + 10, "APPLE", 5); // vendor of the table
    if (!add_table(fadt.dsdt)) return false; // moves the tables
    hw.set_fadt(fadt);

    if (!aml.init(mac)) return false;
    const auto run = [this](const Table& t) {
        if (aml.load(t.data, t.len)) return;
        Text l;
        add_text(l, t.name), add_text(l, ": "), add_text(l, aml.error()), l.push(' '), add_text(l, aml.error_name());
        log(l);
    };
    run(*table("DSDT"));
    for (const Table& t : tables) if (!__builtin_memcmp(t.data, "SSDT", 4) || !__builtin_memcmp(t.data, "PSDT", 4)) run(t);
    return true;
}

// _INI of the present devices, parents first.
void Service::run_init(Node* from) {
    for (Node* n = from->child; n; n = n->next) {
        const Type t = n->obj->type;
        // Predefined scopes such as _SB contain devices but have no _STA.
        // The root and _SB initializers already ran before this walk.
        if (t == Type::kScope) {
            run_init(n);
            continue;
        }
        if (t != Type::kDevice && t != Type::kProcessor && t != Type::kThermal) continue;
        const uint32_t s = status(aml, n);
        Node* const ini = aml.child(n, "_INI");
        if (ini && (s & kStaPresent)) (void)aml.eval(ini);
        if (s & (kStaPresent | kStaWorking)) run_init(n);
    }
}

// Tells devices with regions in space that it can be used now.
void Service::connect(Node* from, Space space) {
    Node* const reg = aml.child(from, "_REG");
    bool uses = false;
    for (Node* n = from->child; n; n = n->next) {
        uses |= n->obj->type == Type::kRegion && n->obj->args == space;
        if (n->obj->type != Type::kMethod) connect(n, space);
    }
    if (!uses || !reg || reg->obj->type != Type::kMethod) return;
    const Ptr args[2] = {aml.make_int(space), aml.make_int(1)};
    (void)aml.eval(reg, args, 2);
}

void Service::find_ec() {
    each_device(aml, aml.root(), [this](Node* n, uint32_t) {
        Node* const crs = aml.child(n, "_CRS");
        if (hw.ec.present() || !crs || !has_id(aml, n, "PNP0C09")) return;
        const Ptr r = aml.eval(crs);
        Block port[2]{};
        uint32_t ports = 0;
        if (r && r->type == Type::kBuf) {
            (void)each_resource(r->bytes.data(), r->bytes.size(), [&](const Resource& x) {
                if (x.kind == Resource::Kind::kIo && ports < 2) port[ports++] = Block{kSystemIo, x.base, 1};
            });
        }
        if (ports < 2) return;
        uint64_t v = 0;
        hw.ec.node = n, hw.ec.data = port[0], hw.ec.command = port[1];
        if (Node* const gpe = aml.child(n, "_GPE"); gpe && aml.eval_int(gpe, &v)) hw.ec.gpe = static_cast<uint32_t>(v);
        if (Node* const glk = aml.child(n, "_GLK"); glk && aml.eval_int(glk, &v)) hw.ec.locked = v;
    });
}

// Hands the interrupt routes of the PCI buses to the kernel.
void Service::route_interrupts() {
    usr::Vec<abi::PciIrqRoute> routes;
    Text problems, l;
    const bool complete = pci_routes(aml, hw.machine(), routes, problems);
    for (const char c : problems) {
        if (c != '\n') {
            l.push(c);
            continue;
        }
        log(l);
        l.clear();
    }
    l.clear();
    if (!complete) return add_text(l, "out of memory for the interrupt routes"), log(l);
    if (routes.empty()) return;
    const int32_t n = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(routes.data()),
                                                         static_cast<uint32_t>(routes.size() * sizeof(abi::PciIrqRoute)), abi::kDevMapPciRoutes, 14));
    num(l, routes.size()), add_text(l, " interrupt routes");
    if (n >= 0) add_text(l, ", used by "), num(l, static_cast<uint64_t>(n)), add_text(l, " PCI functions");
    else add_text(l, ", the kernel cannot use them");
    log(l);
}

// "acpi=tables" leaves the hardware to the firmware.
bool tables_only(const usr::Vec<char>& cmdline) {
    static constexpr char kWord[] = "acpi=tables";
    constexpr size_t n = sizeof(kWord) - 1;
    for (size_t i = 0; i + n <= cmdline.size(); ++i) {
        if ((!i || cmdline[i - 1] <= ' ') && !__builtin_memcmp(cmdline.data() + i, kWord, n) && (i + n == cmdline.size() || cmdline[i + n] <= ' ')) return true;
    }
    return false;
}

void Service::start() {
    usr::Vec<char> cmdline;
    started = !usr::read_all(ring, "/proc/cmdline", cmdline) || !tables_only(cmdline);
    if (!started) {
        Text l;
        num(l, tables.size()), add_text(l, " tables, no methods run at the start, no events");
        return log(l);
    }
    const bool ours = events.take_hardware();
    // The boot resources table gives the controller before the namespace is ready.
    if (const Table* const t = table("ECDT"); t && t->len >= 66) {
        hw.ec.command = Block{t->data[36], get64(t->data + 40), 1}, hw.ec.data = Block{t->data[48], get64(t->data + 52), 1};
        hw.ec.gpe = t->data[64];
        Text id;
        for (size_t i = 65; i < t->len && t->data[i]; ++i) id.push(static_cast<char>(t->data[i]));
        id.push('\0');
        hw.ec.node = aml.find(id.data());
        if (!hw.ec.node) hw.ec = Ec{};
    }
    if (hw.ec.present()) connect(hw.ec.node, kEmbeddedControl);
    if (Node* const n = aml.find("\\_INI")) (void)aml.eval(n);
    if (Node* const n = aml.find("\\_SB._INI")) (void)aml.eval(n);
    if (Node* const n = aml.find("\\_PIC")) { // interrupts arrive through the I/O APIC
        const Ptr mode = aml.make_int(table("APIC") ? 1 : 0);
        (void)aml.eval(n, &mode, 1);
    }
    connect(aml.root(), kPciConfig);
    run_init(aml.root());
    if (!hw.ec.present()) {
        find_ec();
        if (hw.ec.present()) connect(hw.ec.node, kEmbeddedControl);
    }
    route_interrupts();
    // The 1001P's BLCS compares CBLV with BBPS. With CBLV=100 there
    // is no match and AML Index fails before the brightness Notify.
    if (const Table* t = table("DSDT"); t && eee_indexed_panel(t->data, t->len) &&
        hw.ec.node && hw.ec.node == aml.find("\\_SB.PCI0.SBRG.EC0")) {
        events.after_query = [](uint8_t q, const char* error) {
            // The 1001P DSDT sends these EC keys to both ATK and WMI.
            // Report each once even when WMI notifications are disabled.
            if (q == 0x15 || q == 0x17 || q == 0x19) {
                Text line;
                add_text(line, q == 0x15 ? "button/mute 0x80\n" :
                               q == 0x17 ? "button/voldown 0x80\n" : "button/volup 0x80\n");
                g->publish(line);
                return;
            }
            if (!error || (q != 0x0b && q != 0x0d) || usr::cstr_len(error) != 5 || __builtin_memcmp(error, "index", 5)) return;
            Aml& a = g->aml;
            Node* panel = a.find("\\_SB.PCI0.VGA.LCDD");
            uint64_t level;
            if (!panel || !a.eval_int(a.child(panel, "_BQC"), &level)) return;
            const int next = eee_panel_step(q, level);
            if (next < 0) return;
            const Ptr arg = a.make_int(next);
            if (!arg) return;
            (void)a.eval(a.child(panel, "_BCM"), &arg, 1);
            if (a.error()) return;
            Text line;
            add_text(line, "Eee LCD brightness "), num(line, level), add_text(line, " -> "), num(line, next);
            g->log(line);
            Service::on_notify(panel, q == 0x0d ? 0x86 : 0x87);
        };
    }
    if (ours) (void)events.enable();

    each_device(aml, aml.root(), [this](Node* n, uint32_t) {
        ++device_count;
        if (n->obj->type == Type::kThermal && aml.child(n, "_TMP")) zones.push(n);
        Text methods;
        display_methods(methods, aml, n);
        if (!methods.size()) return;
        Text line;
        add_path(line, n), add_text(line, " methods: "), line.append(methods.data(), methods.size());
        log(line);
    });
    uint32_t ssdts = 0;
    for (const Table& t : tables) ssdts += !__builtin_memcmp(t.data, "SSDT", 4);
    Text l;
    num(l, tables.size()), add_text(l, " tables ("), num(l, ssdts), add_text(l, " SSDT), "), num(l, device_count), add_text(l, " devices, SCI ");
    num(l, fadt.sci), add_text(l, ", "), num(l, events.count()), add_text(l, " events");
    if (hw.ec.present()) add_text(l, ", embedded controller "), add_path(l, hw.ec.node);
    if (!ours) add_text(l, ", firmware keeps the events");
    log(l);
}

// --- Events ---

void Service::publish(const Text& line) {
    for (File* f : files) {
        if (f->kind != Kind::kEvent) continue;
        if (f->out.size() < 65536) f->out.append(reinterpret_cast<const uint8_t*>(line.data()), line.size());
    }
}

void Service::on_notify(const Node* n, uint64_t value) {
    Text t;
    add_path(t, n), t.push(' '), hex(t, value), t.push('\n');
    g->publish(t);
}

void Service::on_button(void*, Events::Button b) {
    Text t;
    add_text(t, b == Events::Button::kPower ? "button/power 0x80\n" : "button/sleep 0x80\n");
    g->publish(t);
}

// --- Files ---

void Service::devices(usr::Vec<uint8_t>& out) {
    Text t;
    each_device(aml, aml.root(), [&](Node* n, uint32_t sta) {
        add_path(t, n);
        const auto field = [&](const char* sep, const char* object) {
            Node* const k = aml.child(n, object);
            const Ptr v = k ? aml.eval(k) : Ptr();
            if (!v) return;
            if (v->type != Type::kPkg) {
                add_text(t, sep);
                if (!add_id(aml, t, v)) t.push('?');
                return;
            }
            for (size_t i = 0; i < v->items.size(); ++i) {
                ++v->items[i]->refs;
                add_text(t, i ? "," : sep);
                if (!add_id(aml, t, aml.value(Ptr(v->items[i])))) t.push('?');
            }
        };
        const Type type = n->obj->type;
        add_text(t, type == Type::kProcessor ? "\tprocessor" : type == Type::kThermal ? "\tthermal" : "\tdevice");
        field(" hid=", "_HID");
        field(" cid=", "_CID");
        Node* const uid = aml.child(n, "_UID");
        if (const Ptr v = uid ? aml.eval(uid) : Ptr()) {
            add_text(t, " uid=");
            if (v->type == Type::kStr) (void)add_id(aml, t, v);
            else num(t, aml.to_int(v));
        } else if (type == Type::kProcessor) {
            add_text(t, " uid="), num(t, n->obj->num);
        }
        uint64_t adr = 0;
        Node* const a = aml.child(n, "_ADR");
        if (a && aml.eval_int(a, &adr)) add_text(t, " adr="), hex(t, adr);
        add_text(t, " sta="), hex(t, sta), t.push('\n');
    });
    out.append(reinterpret_cast<const uint8_t*>(t.data()), t.size());
}

void Service::objects(usr::Vec<uint8_t>& out) {
    static constexpr const char* kNames[] = {"none", "integer", "string", "buffer", "package", "field", "device", "event", "method",
        "mutex", "region", "power", "processor", "thermal", "buffer field", "reference", "name", "scope"};
    Text t;
    const auto walk = [&](const auto& self, const Node* from) -> void {
        for (const Node* n = from->child; n; n = n->next) {
            const size_t k = static_cast<size_t>(n->obj->type);
            add_path(t, n), t.push('\t'), add_text(t, k < sizeof(kNames) / sizeof(kNames[0]) ? kNames[k] : "?"), t.push('\n');
            self(self, n);
        }
    };
    walk(walk, aml.root());
    out.append(reinterpret_cast<const uint8_t*>(t.data()), t.size());
}

void Service::encode(Writer& w, const Ptr& v, uint32_t depth) {
    const Ptr o = aml.value(v);
    if (!o || depth > 16) return (void)w.none();
    switch (o->type) {
    case Type::kInt:
        w.num(o->num);
        return;
    case Type::kStr:
    case Type::kBuf:
        w.data(static_cast<uint8_t>(o->type), o->bytes.data(), o->bytes.size());
        return;
    case Type::kPkg:
        w.package(static_cast<uint32_t>(o->items.size()));
        for (Obj* i : o->items) {
            ++i->refs;
            encode(w, Ptr(i), depth + 1);
        }
        return;
    case Type::kRef:
        encode(w, aml.follow(o), depth + 1);
        return;
    default:
        break;
    }
    if (!o->scope || o->type == Type::kName) return (void)w.none();
    Text path;
    add_path(path, o->scope);
    w.data(abi::kAcpiRef, path.data(), path.size());
}

Ptr Service::decode(Reader& r, uint32_t depth) {
    Reader::Item i;
    if (depth > 16 || !r.next(i)) return {};
    if (i.type == abi::kAcpiInt) return aml.make_int(i.num);
    if (i.type == abi::kAcpiBuffer) return aml.make_buf(i.data, i.len);
    if (i.type != abi::kAcpiString && i.type != abi::kAcpiPackage) return {};
    Ptr o = aml.make(i.type == abi::kAcpiString ? Type::kStr : Type::kPkg);
    if (!o) return {};
    if (i.type == abi::kAcpiString) return o->bytes.append(i.data, i.len) ? o : Ptr();
    for (uint32_t k = 0; k < i.len; ++k) {
        const Ptr e = decode(r, depth + 1);
        if (!e || !o->items.push(e.get())) return {};
        ++e->refs;
    }
    return o;
}

int32_t Service::eval(File& f) {
    size_t end = 4;
    while (end < f.in.size() && f.in[end]) ++end;
    if (end == f.in.size()) return abi::kErrInval;
    Node* const n = aml.find(reinterpret_cast<const char*>(f.in.data() + 4));
    if (!n) return abi::kErrNoEnt;
    Reader r(f.in.data() + end + 1, f.in.size() - end - 1);
    Ptr args[7];
    uint32_t count = 0;
    const uint32_t want = n->obj->type == Type::kMethod ? n->obj->args : 0;
    for (; count < want; ++count) if (!(args[count] = decode(r, 0))) return abi::kErrInval;
    const Ptr v = aml.eval(n, args, count);
    if (aml.error()) {
        Text l;
        add_path(l, n), add_text(l, ": "), add_text(l, aml.error()), l.push(' '), add_text(l, aml.error_name());
        log(l);
        return abi::kErrIo;
    }
    Writer w;
    encode(w, v, 0);
    f.out = static_cast<usr::Vec<uint8_t>&&>(w.out);
    return f.out.failed() ? abi::kErrNoMem : 0;
}

int32_t Service::open(const abi::IpcMsg& msg) {
    const usr::IpcPathView view(ring, msg);
    const char* p = view.data();
    size_t n = view.len();
    while (n && *p == '/') ++p, --n;
    const auto is = [&](const char* s) { return usr::cstr_len(s) == n && !__builtin_memcmp(p, s, n); };
    Kind kind = Kind::kFree;
    uint32_t index = 0;
    if (thermal_ep >= 0 && static_cast<int32_t>(msg.reserved & 0xFFFFu) == thermal_ep) kind = Kind::kThermal;
    else if (!n || is(".")) kind = Kind::kDir;
    else if (is("devices")) kind = Kind::kDevices;
    else if (is("namespace")) kind = Kind::kNamespace;
    else if (is("event")) kind = Kind::kEvent;
    else if (is("eval")) kind = Kind::kEval;
    else if (is("ec") && hw.ec.present()) kind = Kind::kEc;
    else if (is("tables") || is("tables/")) kind = Kind::kTables;
    else if (n > 7 && !__builtin_memcmp(p, "tables/", 7)) {
        p += 7, n -= 7;
        for (; index < tables.size() && !is(tables[index].name); ++index) {}
        if (index < tables.size()) kind = Kind::kTable;
    }
    if (kind == Kind::kFree) return abi::kErrNoEnt;
    if (msg.op == static_cast<uint32_t>(abi::OpCode::kStat)) {
        return (kind == Kind::kDir || kind == Kind::kTables) ? (2 << 28) : (1 << 28);
    }
    if ((kind == Kind::kEval || kind == Kind::kEc) && (msg.client_caps & abi::kCapSuper) == 0) return abi::kErrPerm; // runs AML, raw EC
    size_t slot = 0;
    while (slot < files.size() && files[slot]->kind != Kind::kFree) ++slot;
    if (slot == files.size()) {
        File* const f = usr::make<File>();
        if (!f || !files.push(f)) return abi::kErrNoMem;
    }
    File& f = *files[slot];
    f.kind = kind, f.table = index, f.waits = false;
    f.in.reset(), f.out.reset();
    Text t;
    // One snapshot per open so a short read never mixes consecutive AML results.
    if (kind == Kind::kThermal) {
        size_t channel = 0;
        for (Node* zone : zones) {
            add_text(t, "chip=thermal bus=acpi ch=temp"), num(t, ++channel);
            add_text(t, " type=temp value=");
            const Ptr v = aml.eval(aml.child(zone, "_TMP"));
            // ACPI gives tenths of kelvin. Reject missing sensors and firmware sentinels.
            if (!v || aml.error() || v->type != Type::kInt || v->num < 1732 || v->num > 4732) {
                add_text(t, "fault");
            } else {
                if (v->num < 2732) t.push('-');
                num(t, (v->num < 2732 ? 2732 - v->num : v->num - 2732) * 100);
            }
            add_text(t, " unit=mC label="), add_path(t, zone), t.push('\n');
        }
    }
    if (kind == Kind::kDir) {
        static constexpr const char* kAll[] = {"devices", "ec", "event", "eval", "namespace", "tables/"};
        bool first = true;
        for (const char* name : kAll) {
            if (name[0] == 'e' && name[1] == 'c' && !hw.ec.present()) continue;
            if (!first) t.push('\0');
            first = false;
            add_text(t, name);
        }
    }
    if (kind == Kind::kTables) {
        for (size_t i = 0; i < tables.size(); ++i) {
            if (i) t.push('\0');
            add_text(t, tables[i].name);
        }
    }
    if (t.size()) f.out.append(reinterpret_cast<const uint8_t*>(t.data()), t.size());
    if (kind == Kind::kDevices) devices(f.out);
    if (kind == Kind::kNamespace) objects(f.out);
    return static_cast<int32_t>(slot + 1);
}

int32_t Service::open_bus(const abi::IpcMsg& msg) {
    const usr::IpcPathView view(ring, msg);
    const char* p = view.data();
    size_t n = view.len();
    while (n && *p == '/') ++p, --n;
    while (n && p[n - 1] == '/') --n;

    auto dev_slug = [](Text& out, const Node* node) {
        Text raw;
        add_path(raw, node);
        const char* s = raw.data();
        size_t sl = raw.size();
        if (sl && s[0] == '\\') ++s, --sl;
        for (size_t i = 0; i < sl; ++i) out.push(s[i] == '\\' ? '.' : s[i]);
    };

    Text out;
    Kind kind = Kind::kFree;
    if (!n || (n == 1 && p[0] == '.')) {
        kind = Kind::kBusDir;
        each_device(aml, aml.root(), [&](Node* node, uint32_t) {
            if (out.size()) out.push('\0');
            dev_slug(out, node);
            out.push('/');
        });
    } else {
        size_t slash = 0;
        while (slash < n && p[slash] != '/') ++slash;
        const char* dname = p;
        const size_t dlen = slash;
        const char* aname = (slash < n) ? (p + slash + 1) : nullptr;
        const size_t alen = (slash < n) ? (n - slash - 1) : 0;

        Node* found = nullptr;
        uint32_t found_sta = 0;
        each_device(aml, aml.root(), [&](Node* node, uint32_t sta) {
            if (found) return;
            Text slug;
            dev_slug(slug, node);
            if (slug.size() == dlen && !__builtin_memcmp(slug.data(), dname, dlen)) {
                found = node;
                found_sta = sta;
            }
        });
        if (!found) return abi::kErrNoEnt;

        if (!aname || alen == 0) {
            kind = Kind::kBusDir;
            static constexpr const char* kAttrs[] = {"path", "type", "hid", "cid", "uid", "adr", "status"};
            for (size_t i = 0; i < sizeof(kAttrs) / sizeof(kAttrs[0]); ++i) {
                if (i) out.push('\0');
                add_text(out, kAttrs[i]);
            }
        } else {
            auto attr_is = [&](const char* s) { return alen == usr::cstr_len(s) && !__builtin_memcmp(aname, s, alen); };
            auto eval_id_list = [&](const char* obj_name) {
                Node* const k = aml.child(found, obj_name);
                const Ptr v = k ? aml.eval(k) : Ptr();
                if (!v) return;
                if (v->type != Type::kPkg) {
                    if (!add_id(aml, out, v)) out.push('?');
                } else {
                    for (size_t i = 0; i < v->items.size(); ++i) {
                        ++v->items[i]->refs;
                        if (i) out.push(',');
                        if (!add_id(aml, out, aml.value(Ptr(v->items[i])))) out.push('?');
                    }
                }
            };
            kind = Kind::kBusAttr;
            if (attr_is("path")) {
                add_path(out, found);
                out.push('\n');
            } else if (attr_is("type")) {
                const Type ty = found->obj->type;
                add_text(out, ty == Type::kProcessor ? "processor\n" : ty == Type::kThermal ? "thermal\n" : "device\n");
            } else if (attr_is("hid")) {
                eval_id_list("_HID");
                out.push('\n');
            } else if (attr_is("cid")) {
                eval_id_list("_CID");
                out.push('\n');
            } else if (attr_is("uid")) {
                eval_id_list("_UID");
                out.push('\n');
            } else if (attr_is("adr")) {
                Node* const k = aml.child(found, "_ADR");
                const Ptr v = k ? aml.eval(k) : Ptr();
                if (v && v->type == Type::kInt) hex(out, v->num);
                out.push('\n');
            } else if (attr_is("status")) {
                hex(out, found_sta);
                out.push('\n');
            } else {
                return abi::kErrNoEnt;
            }
        }
    }
    if (msg.op == static_cast<uint32_t>(abi::OpCode::kStat)) {
        if (kind == Kind::kBusDir) return (2 << 28);
        return (1 << 28) | static_cast<int32_t>(out.size() & 0x0FFFFFFFu);
    }
    size_t slot = 0;
    while (slot < files.size() && files[slot]->kind != Kind::kFree) ++slot;
    if (slot == files.size()) {
        File* const f = usr::make<File>();
        if (!f || !files.push(f)) return abi::kErrNoMem;
    }
    File& f = *files[slot];
    f.kind = kind, f.table = 0, f.waits = false;
    f.in.reset(), f.out.reset();
    if (out.size()) f.out.append(reinterpret_cast<const uint8_t*>(out.data()), out.size());
    return static_cast<int32_t>(slot + 1);
}

int32_t Service::read_ec(File& f, const abi::IpcMsg& msg, const uint8_t** data) {
    const uint32_t at = msg.file_offset < abi::kAcpiEcBytes ? static_cast<uint32_t>(msg.file_offset) : abi::kAcpiEcBytes;
    const uint32_t n = msg.len < abi::kAcpiEcBytes - at ? msg.len : abi::kAcpiEcBytes - at;
    if (!f.out.resize(n)) return abi::kErrNoMem;
    for (uint32_t i = 0; i < n; ++i) if (!hw.ec.access(hw.machine(), at + i, false, &f.out[i])) return abi::kErrIo;
    *data = f.out.data();
    return static_cast<int32_t>(n);
}

int32_t Service::write_ec(const uint8_t* pairs, uint32_t len) {
    if (!len || len % 2 || len > 2 * abi::kAcpiEcBytes) return abi::kErrInval;
    for (uint32_t i = 0; i < len; i += 2) {
        uint8_t v = pairs[i + 1];
        if (!hw.ec.access(hw.machine(), pairs[i], true, &v)) return abi::kErrIo;
    }
    return static_cast<int32_t>(len);
}

int32_t Service::read(File& f, const abi::IpcMsg& msg, const uint8_t** data) {
    if (f.kind == Kind::kEc) return read_ec(f, msg, data);
    const uint8_t* const p = f.kind == Kind::kTable ? tables[f.table].data : f.out.data();
    const size_t size = f.kind == Kind::kTable ? tables[f.table].len : f.out.size();
    if (f.kind == Kind::kEvent) { // whole lines, each is read once
        size_t n = 0;
        for (size_t i = 0; i < size && i < msg.len; ++i) if (p[i] == '\n') n = i + 1;
        *data = p;
        return static_cast<int32_t>(n);
    }
    const size_t off = msg.file_offset < size ? static_cast<size_t>(msg.file_offset) : size;
    *data = p + off;
    return static_cast<int32_t>(size - off < msg.len ? size - off : msg.len);
}

int32_t Service::write(File& f, const abi::IpcMsg& msg) {
    if (f.kind != Kind::kEval && f.kind != Kind::kEc) return abi::kErrPerm;
    const uint8_t* src = reinterpret_cast<const uint8_t*>(msg.data);
    if (msg.shm_id) {
        const char* const base = shm.map(ring, msg.shm_id, msg.shm_offset, msg.len);
        if (!base) return abi::kErrInval;
        src = reinterpret_cast<const uint8_t*>(base) + msg.shm_offset;
    } else if (msg.len > sizeof(msg.data)) {
        return abi::kErrInval;
    }
    if (f.kind == Kind::kEc) return write_ec(src, msg.len);
    if (!f.in.append(src, msg.len)) return abi::kErrNoMem;
    const uint32_t want = f.in.size() >= 4 ? get32(f.in.data()) : 0;
    int32_t rc = static_cast<int32_t>(msg.len);
    if (f.in.size() < 4 || (f.in.size() < want && want <= abi::kAcpiRequestMax)) return rc;
    f.out.clear();
    if (f.in.size() != want) rc = abi::kErrInval;
    else if (const int32_t e = eval(f); e < 0) rc = e;
    f.in.clear();
    return rc;
}

int32_t Service::pm_suspend(uint64_t state) {
    const Ptr sx = aml.make_int(state);
    if (Node* const pts = aml.find("\\_PTS")) {
        (void)aml.eval(pts, &sx, 1);
        Text l;
        add_text(l, state == 4u ? "pm: _PTS(4) evaluated" : "pm: _PTS(3) evaluated");
        log(l);
    }
    if (Node* const gts = aml.find("\\_GTS")) {
        (void)aml.eval(gts, &sx, 1);
    }
    if (started && state == 3) events.suspend();
    return abi::kErrOk;
}

int32_t Service::pm_resume(uint64_t state) {
    const Ptr sx = aml.make_int(state);
    if (Node* const bfs = aml.find("\\_BFS")) {
        (void)aml.eval(bfs, &sx, 1);
    }
    if (Node* const wak = aml.find("\\_WAK")) {
        (void)aml.eval(wak, &sx, 1);
        Text l;
        add_text(l, state == 4u ? "pm: _WAK(4) evaluated" : "pm: _WAK(3) evaluated");
        log(l);
    }
    if (started) events.resume();
    return abi::kErrOk;
}

void Service::serve() {
    static constexpr char kPath[] = "/dev/acpi";
    const int32_t ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kPath), sizeof(kPath) - 1, abi::kServePrefix | abi::kServeStreaming, 20));
    if (ep < 0) usr::exit(ring, 1);
    static constexpr char kBusPath[] = "/dev/bus/acpi";
    bus_ep = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kBusPath), sizeof(kBusPath) - 1, abi::kServePrefix | abi::kServeStreaming, 20));
    if (!zones.empty()) {
        static constexpr char path[] = "/dev/hwmon/acpi";
        thermal_ep = usr::ring_call(ring, usr::with_mode(usr::make_sqe(abi::OpCode::kServe, 0,
            reinterpret_cast<uintptr_t>(path), sizeof(path) - 1, abi::kServeOpenNotify | abi::kServeStreaming, 20), 0444));
    }
    (void)pm.init(ring, "90-acpi");
    const bool irq = started && fadt.sci && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, fadt.sci, 0, 0, 0, 21)) == 0;
    // The device manager starts the drivers; it reads /acpi/devices then.
    int32_t drivers = -1;
    for (uint32_t i = 0; i < 200 && drivers < 0; ++i) {
        drivers = usr::p9_open(ring, "/dev/drivers", abi::kOpenWrite);
        if (drivers < 0) usr::sleep_ms(ring, 20);
    }
    if (started && drivers >= 0) (void)usr::write(ring, drivers, "acpi", 4);
    // Data goes through the client's shared memory, the message holds only the status.
    const auto reply = [this](const abi::IpcMsg& msg, int32_t status, const uint8_t* data) {
        const uint32_t n = status > 0 && data ? static_cast<uint32_t>(status) : 0;
        char* const base = n ? shm.map(ring, msg.shm_id, msg.shm_offset, n) : nullptr;
        if (n && !base) status = abi::kErrInval;
        else if (n) __builtin_memcpy(base + msg.shm_offset, data, n);
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(status), 22));
    };
    for (;;) {
        if (started) events.handle();
        for (File* f : files) {
            const uint8_t* data = nullptr;
            if (f->kind != Kind::kEvent || !f->waits || f->out.empty()) continue;
            const int32_t n = read(*f, f->read, &data);
            reply(f->read, n ? n : static_cast<int32_t>(abi::kErrInval), data);
            f->waits = false;
            for (size_t i = static_cast<size_t>(n); i < f->out.size(); ++i) f->out[i - static_cast<size_t>(n)] = f->out[i];
            (void)f->out.resize(f->out.size() - static_cast<size_t>(n));
        }
        abi::IpcMsg msg{};
        // Without the interrupt, the event registers are looked at once a second.
        abi::Sqe q = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg),
                                   irq ? abi::kIpcRecvWakeIrq : started ? abi::kIpcRecvTimeout : 0u, 23);
        if (irq) q.aux[0] = fadt.sci;
        else q.aux[1] = 1000;
        if (usr::ring_call(ring, q) <= 0) continue;
        if (pm.handle_checked(ring, msg, [this, &msg] { return pm_suspend(msg.file_offset == abi::kPmActionHibernate ? 4u : 3u); },
                      [this, &msg] { return pm_resume(msg.file_offset == abi::kPmActionResumeS4 ? 4u : 3u); },
                      [this] {
                          if (!started || !events.can_check()) return abi::kErrNotImpl;
                          return events.check_enables(false) ? abi::kErrOk : abi::kErrIo;
                      },
                      [this] { return events.check_enables(true) ? abi::kErrOk : abi::kErrIo; })) continue;
        const auto op = static_cast<abi::OpCode>(msg.op);
        File* const f = op != abi::OpCode::kOpen && op != abi::OpCode::kStat && msg.fid && msg.fid <= files.size() ? files[msg.fid - 1] : nullptr;
        const uint8_t* data = nullptr;
        int32_t rc = abi::kErrNotImpl;
        if (op == abi::OpCode::kOpen || op == abi::OpCode::kStat) {
            rc = (bus_ep >= 0 && static_cast<int32_t>(msg.reserved & 0xFFFFu) == bus_ep) ? open_bus(msg) : open(msg);
        } else if (!f || f->kind == Kind::kFree) {
            rc = abi::kErrBadFd;
        } else if (op == abi::OpCode::kClose) {
            f->kind = Kind::kFree, f->waits = false;
            f->in.reset(), f->out.reset();
            rc = 0;
        } else if (op == abi::OpCode::kWrite) {
            rc = write(*f, msg);
        } else if (op == abi::OpCode::kRead && f->kind == Kind::kEvent) {
            if (f->waits) rc = abi::kErrBusy;
            else {
                f->waits = true, f->read = msg;
                continue;
            }
        } else if (op == abi::OpCode::kRead) {
            rc = read(*f, msg, &data);
        }
        reply(msg, rc, data);
    }
}

} // namespace
} // namespace acpi

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);
    void* const mem = usr::malloc(sizeof(acpi::Service));
    if (!mem) usr::exit(ring, 1);
    acpi::g = new (mem) acpi::Service(ring);
    if (!acpi::g->load()) {
        acpi::Text t;
        acpi::add_text(t, "no usable tables");
        acpi::g->log(t);
        usr::exit(ring, 1);
    }
    acpi::g->start();
    acpi::g->serve();
}
