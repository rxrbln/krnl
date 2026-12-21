// acpi: lists ACPI devices, runs methods and shows resources through the ACPI service
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "acpi/client/client.h"
#include "acpi/client/brightness.h"
#include "acpi/core/eee_panel.h"
#include "acpi/core/device.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

int copy_file(const char* path) {
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return fprintf(stderr, "acpi: cannot open %s\n", path), 1;
    char b[1024]; // libc fills larger buffers, an event has to show at once
    for (ssize_t n; (n = read(fd, b, sizeof(b))) > 0;) fwrite(b, 1, static_cast<size_t>(n), stdout), fflush(stdout);
    close(fd);
    return 0;
}

void print(acpi::Reader& r, const acpi::Reader::Item& i, int depth) {
    printf("%*s", 2 * depth, "");
    switch (i.type) {
    case abi::kAcpiInt:
        printf("0x%llx\n", static_cast<unsigned long long>(i.num));
        break;
    case abi::kAcpiString:
        printf("\"%.*s\"\n", static_cast<int>(i.len), reinterpret_cast<const char*>(i.data));
        break;
    case abi::kAcpiRef:
        printf("%.*s\n", static_cast<int>(i.len), reinterpret_cast<const char*>(i.data));
        break;
    case abi::kAcpiBuffer:
        printf("buffer %u:", i.len);
        for (uint32_t k = 0; k < i.len; ++k) printf(" %02x", i.data[k]);
        printf("\n");
        break;
    case abi::kAcpiPackage: {
        printf("package %u\n", i.len);
        acpi::Reader::Item e;
        for (uint32_t k = 0; k < i.len && r.next(e); ++k) print(r, e, depth + 1);
        break;
    }
    default:
        printf("-\n");
    }
}

// Numbers are integers, @0a1b.. a buffer, the rest strings.
void argument(acpi::Writer& w, const char* a) {
    char* end = nullptr;
    const unsigned long long v = strtoull(a, &end, 0);
    if (*a && !*end) return (void)w.num(v);
    if (*a != '@') return (void)w.data(abi::kAcpiString, a, strlen(a));
    usr::Vec<uint8_t> b;
    for (++a; a[0] && a[1]; a += 2) {
        const char x[3] = {a[0], a[1], 0};
        b.push(static_cast<uint8_t>(strtoul(x, nullptr, 16)));
    }
    w.data(abi::kAcpiBuffer, b.data(), b.size());
}

void resources(const acpi::Reader::Item& i) {
    static constexpr const char* kNames[] = {"irq", "dma", "io", "memory", "bus", "register", "gpio", "serial"};
    const bool ok = acpi::each_resource(i.data, i.len, [](const acpi::Resource& r) {
        using Kind = acpi::Resource::Kind;
        printf("%s", kNames[static_cast<size_t>(r.kind)]);
        if (r.kind == Kind::kIrq) printf(" %llu %s %s%s", static_cast<unsigned long long>(r.base), r.level ? "level" : "edge", r.low ? "low" : "high", r.shared ? " shared" : "");
        else if (r.kind == Kind::kDma) printf(" %llu", static_cast<unsigned long long>(r.base));
        else if (r.kind == Kind::kRegister) printf(" space=%u width=%u offset=%u access=%u 0x%llx", r.space, r.width, r.offset, r.access, static_cast<unsigned long long>(r.base));
        else if (r.kind <= Kind::kBus) printf(" 0x%llx +0x%llx%s", static_cast<unsigned long long>(r.base), static_cast<unsigned long long>(r.len), r.producer ? " window" : "");
        printf("\n");
    });
    if (!ok) printf("malformed resource template\n");
}

// The Eee PC panel has standard ACPI video methods even when ATKD is disabled.
constexpr char kPanel[] = "\\_SB.PCI0.VGA.LCDD";
constexpr char kWmi[] = "\\AMW0";

bool current_level(acpi::Client& client, int& level) {
    uint64_t v;
    if (!client.eval_int(kPanel, "_BQC", &v) || v > 100) return false;
    level = static_cast<int>(v);
    return true;
}

bool set_level(acpi::Client& client, int target, int& level) {
    if (target == level) return true;
    acpi::Writer args;
    args.num(target);
    if (args.out.failed() || client.eval(kPanel, "_BCM", &args) != 0 || !current_level(client, level)) return false;
    if (level != target) fprintf(stderr, "acpi: requested %d, read back %d\n", target, level);
    return level == target;
}

int hotkeys(abi::IoRing& ring, acpi::Client& client, const acpi::Brightness& levels, int last, bool apply) {
    // Use one source only. Never enable vendor events or change BIOS policy.
    const int event = client.eval(kWmi, "_WDG") == 0 ? acpi::eeepc_event(client.reply()) : -1;
    acpi::BrightnessKeys keys{last, apply};
    const int32_t fd = usr::p9_open(ring, "/acpi/event", abi::kOpenRead);
    if (fd < 0) return 1;
    printf("%s LCDD%s, level %d\n", apply ? "handling" : "watching", event >= 0 ? " and ASUS WMI" : "", last);
    fflush(stdout);
    usr::SharedPage page(ring);
    for (;;) {
        const int32_t n = page.read(fd, 0);
        if (n <= 0) return 1;
        const char* const stop = page.data() + n;
        for (const char* p = page.data(); p < stop;) {
            const char* line = p;
            while (p < stop && *p != '\n') ++p;
            if (p == stop) break;
            const char* end = p++;
            uint64_t code;
            const bool wmi = event >= 0 && acpi::notification(line, end, kWmi, code);
            if (keys.source >= 0 && keys.source != wmi) continue;
            if (wmi) {
                if (code != static_cast<uint32_t>(event)) continue;
                acpi::Writer args;
                args.num(code);
                if (args.out.failed() || client.eval(kWmi, "_WED", &args) || !client.reply().next_int(code)) continue;
            } else if (!acpi::notification(line, end, kPanel, code)) continue;
            if (!acpi::brightness_direction(wmi, code)) continue;
            // Let a firmware-initiated change finish before sampling _BQC.
            if (usleep(50000)) return 1;
            int now;
            if (!current_level(client, now)) return 1;
            const int target = keys.target(levels, wmi, code, now);
            if (target != now && !set_level(client, target, now)) return 1;
            printf("%s key 0x%llx level %d -> %d%s\n", wmi ? "ASUS" : "LCDD", static_cast<unsigned long long>(code),
                   keys.last, now, keys.apply ? "" : " (watching)");
            fflush(stdout);
            keys.last = now;
        }
    }
}

int brightness(abi::IoRing& ring, acpi::Client& client, const char* action) {
    acpi::Brightness levels;
    int level;
    if (client.eval(kPanel, "_BCL") || !levels.load(client.reply()) || !current_level(client, level))
        return fprintf(stderr, "acpi: cannot read panel brightness\n"), 1;
    uint8_t header[36]{};
    const int dsdt = open("/acpi/tables/DSDT", O_RDONLY);
    if (dsdt >= 0) {
        const ssize_t size = read(dsdt, header, sizeof(header));
        close(dsdt);
        if (size > 0 && acpi::eee_indexed_panel(header, size)) {
            for (int i = 0; i <= 100; ++i) levels.supported[i] = i <= 15;
        }
    }
    if (!action) {
        printf("level %d, supported:", level);
        for (int i = 0; i <= 100; ++i) if (levels.supported[i]) printf(" %d", i);
        printf("\n");
        return 0;
    }
    if (!levels.supported[level] && (!strcmp(action, "up") || !strcmp(action, "down") || !strcmp(action, "hotkeys")))
        return fprintf(stderr, "acpi: current level cannot be restored safely\n"), 1;
    if (!strcmp(action, "watch") || !strcmp(action, "hotkeys"))
        return hotkeys(ring, client, levels, level, !strcmp(action, "hotkeys"));
    int target = 0;
    if (!strcmp(action, "up")) target = levels.step(level, 1);
    else if (!strcmp(action, "down")) target = levels.step(level, -1);
    else {
        if (!*action) return 2;
        for (const char* p = action; *p; ++p) {
            if (*p < '0' || *p > '9' || target > 10) return 2;
            target = target * 10 + (*p - '0');
        }
        if (target > 100 || !levels.supported[target]) return fprintf(stderr, "acpi: unsupported brightness\n"), 2;
    }
    if (!set_level(client, target, level)) return fprintf(stderr, "acpi: brightness change failed\n"), 1;
    printf("level %d\n", level);
    return 0;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    const char* const what = argc > 1 ? argv[1] : "devices";
    if (!strcmp(what, "devices")) return copy_file("/acpi/devices");
    if (!strcmp(what, "namespace")) return copy_file("/acpi/namespace");
    if (!strcmp(what, "event")) return copy_file("/acpi/event");
    if (!strcmp(what, "tables")) return copy_file("/acpi/tables");
    const bool crs = !strcmp(what, "resources");
    const bool panel = !strcmp(what, "brightness");
    if (panel ? argc > 3 : argc < 3 || (!crs && strcmp(what, "eval"))) {
        fprintf(stderr, "usage: acpi [devices | namespace | tables | event | brightness [up|down|LEVEL|watch|hotkeys] | resources DEVICE | eval OBJECT [ARGUMENT..]]\n"
                        "arguments: 12 or 0x1f an integer, @00ff a buffer, else a string\n");
        return 2;
    }
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);
    acpi::Client client(ring);
    if (panel) return brightness(ring, client, argc == 3 ? argv[2] : nullptr);
    acpi::Writer args;
    for (int i = 3; i < argc; ++i) argument(args, argv[i]);
    const int32_t rc = crs ? client.eval(argv[2], "_CRS") : client.eval(argv[2], &args);
    if (rc < 0) {
        fprintf(stderr, "acpi: %s: %s\n", argv[2], rc == abi::kErrNoEnt ? "no such object" : rc == abi::kErrPerm ? "not permitted" :
                                                   rc == abi::kErrInval ? "wrong arguments" : "failed, see the console");
        return 1;
    }
    acpi::Reader r = client.reply();
    acpi::Reader::Item i;
    while (r.next(i)) crs && i.type == abi::kAcpiBuffer ? resources(i) : print(r, i, 0);
    return 0;
}
