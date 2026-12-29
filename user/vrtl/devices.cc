// vrtl: the devices that options of the command line add
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "devices.h"
#include "nat.h"
#include "sound_out.h"
#include "virtio_9p.h"
#include "virtio_balloon.h"
#include "virtio_blk.h"
#include "virtio_console.h"
#include "virtio_mem.h"
#include "virtio_net.h"
#include "virtio_fs.h"
#include "virtio_rng.h"
#include "virtio_snd.h"
#include "virtio_vsock.h"

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

#include <string>

namespace vrtl {

static constexpr char kBridge[] = "bridge=";

bool NetSpec::parse(const char* option, const char* value) {
    if (!strcmp(option, "mac")) return (mac = value) != nullptr;
    if (!strcmp(option, "dns")) return (dns = value) != nullptr;
    if (!strcmp(option, "net")) {
        const bool none = !strcmp(value, "none");
        if (!none && strcmp(value, "user") != 0 && strncmp(value, kBridge, sizeof(kBridge) - 1u) != 0) return false;
        kind = none ? nullptr : value;
        return true;
    }
    PublishedPort p;
    return !strcmp(option, "publish") && p.parse(value) && ports.push(p);
}

bool NetSpec::is_user() const { return kind && !strcmp(kind, "user"); }

bool Devices::add(PciDevice* d) {
    if (!d || !all.push(d)) return false;
    if (!pci.add(*d)) fputs("vrtl: too many devices\n", stderr);
    return pci.size() == all.size();
}

bool Devices::add_common(Vm& vm) { return add(VirtioRng::open(vm)) && add(VirtioBalloon::open(vm)); }

bool Devices::add_console(Vm& vm, Console& console) { return add(new VirtioConsole(vm, console)); }

VirtioMem* Devices::virtio_mem(Vm& vm, uint64_t addr, uint64_t region_size, uint64_t requested_size, uint16_t node_id) {
    VirtioMem* const mem = VirtioMem::open(vm, addr, region_size, requested_size, node_id);
    if (!mem) return nullptr;
    if (!all.push(mem)) {
        delete mem;
        return nullptr;
    }
    if (!pci.add(*mem)) {
        fputs("vrtl: too many devices\n", stderr);
        return nullptr;
    }
    return mem;
}

bool Devices::add_disk(Vm& vm, const char* spec, uint32_t cpus) {
    constexpr std::string_view kReadOnly = ",ro";
    std::string path = spec;
    const bool read_only = path.size() > kReadOnly.size() && std::string_view(path).substr(path.size() - kReadOnly.size()) == kReadOnly;
    if (read_only) path.resize(path.size() - kReadOnly.size());
    return add(VirtioBlk::open(vm, path.c_str(), read_only, cpus < VirtioBlk::kMaxQueues ? cpus : VirtioBlk::kMaxQueues));
}

static bool parse_mac(const char* text, uint8_t* mac) {
    char* end = nullptr;
    for (int i = 0; i < 6; ++i, text = end + 1) {
        const unsigned long v = strtoul(text, &end, 16);
        if (end == text || v > 0xFF || *end != (i < 5 ? ':' : 0)) return false;
        mac[i] = static_cast<uint8_t>(v);
    }
    return !(mac[0] & 1u);
}

// Behind a NAT all guests may have the same address, on a real network each has its own.
bool Devices::add_net(Vm& vm, NetSpec& spec, uint32_t cpus) {
    uint8_t mac[6] = {0x52, 0x54, 0x00, 0x12, 0x34, 0x57};
    if (!spec.kind) return true;
    if (spec.mac && !parse_mac(spec.mac, mac)) {
        fprintf(stderr, "vrtl: %s is not an address of a network card\n", spec.mac);
        return false;
    }
    if (spec.is_user()) {
        uint32_t dns_ip = 0;
        if (spec.dns) {
            dns_ip = Nat::parse_ipv4(spec.dns);
            if (!dns_ip) return fprintf(stderr, "vrtl: %s is not a valid IPv4 DNS address\n", spec.dns), false;
        }
        return add(VirtioNet::user(vm, cpus, mac, spec.ports, dns_ip));
    }
    if (!spec.mac) {
        const int fd = open("/dev/urandom", O_RDONLY);
        const bool ok = fd >= 0 && read(fd, mac + 3, 3) == 3;
        if (fd >= 0) close(fd);
        if (!ok) return false;
    }
    return add(VirtioNet::bridged(vm, mac, spec.kind + sizeof(kBridge) - 1u));
}

bool GuestSpec::parse(const char* option, const char* value) {
    auto is = [option](const char* name) { return !strcmp(option, name); };
    if (is("disk")) disks.push_back(value);
    else if (ShareSpec s; (is("share") || is("9p")) && s.parse(value)) (is("share") ? shares : shares_9p).push_back(s);
    else if (PublishedPort p; is("vsock") && (!strcmp(value, "on") || (p.parse(value) && !p.udp))) {
        vsock = true;
        if (!strcmp(value, "on")) vsock_connect = true;
        else if (p.guest) vsock_ports.push_back(p);
    } else if (is("sound") && (!strcmp(value, "auto") || !strcmp(value, "none"))) sound = value[0] == 'a';
    else if (is("console") && (!strcmp(value, "virtio") || !strcmp(value, "serial"))) virtio_console = !strcmp(value, "virtio");
    else return net.parse(option, value);
    return true;
}

bool GuestSpec::add(Vm& vm, Devices& devices, uint32_t cpus) {
    for (const char* spec : disks)
        if (!devices.add_disk(vm, spec, cpus)) return false;
    for (const ShareSpec& s : shares)
        if (!devices.add(VirtioFs::open(vm, s, cpus))) return false;
    for (const ShareSpec& s : shares_9p)
        if (!devices.add(Virtio9p::open(vm, s))) return false;
    if (!devices.add_net(vm, net, cpus) || !devices.add_common(vm)) return false;
    if (sound && SoundOut::available() && !devices.add(new VirtioSound(vm))) return false;
    if (!vsock) return true;
    VirtioVsock* const device = new VirtioVsock(vm);
    if (!devices.add(device)) return false;
    if (vsock_connect) device->sockets().allow_connections();
    for (const PublishedPort& p : vsock_ports)
        if (!device->sockets().publish(p)) return false;
    return true;
}

} // namespace vrtl
