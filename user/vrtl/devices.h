// vrtl: options of the command line, and the devices they add
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "pci.h"
#include "publish.h"
#include "share.h"
#include "virtio_mem.h"
#include "vm.h"

namespace vrtl {

class Console;

// --net, --mac, --dns and --publish
struct NetSpec {
    const char *kind = nullptr, *mac = nullptr, *dns = nullptr; // none without a kind
    usr::Vec<PublishedPort> ports;

    bool parse(const char* option, const char* value); // false if it is another option or a wrong value
    bool is_user() const;
    bool valid() const { return ports.size() == 0 || is_user(); }
};

struct Devices {
    PciBus pci;
    usr::Vec<PciDevice*> all;
    Devices() = default;
    Devices(uint32_t pci_memory, uint8_t first_irq) : pci(pci_memory, first_irq) {}
    ~Devices() {
        for (PciDevice* d : all) delete d;
    }

    // They print why they cannot; a null device has done so.
    bool add(PciDevice* d);
    bool add_common(Vm& vm); // what each guest with a kernel has
    bool add_console(Vm& vm, Console& console);
    bool add_disk(Vm& vm, const char* spec, uint32_t cpus); // FILE or FILE,ro
    bool add_net(Vm& vm, NetSpec& spec, uint32_t cpus);
    VirtioMem* virtio_mem(Vm& vm, uint64_t addr, uint64_t region_size, uint64_t requested_size = 0, uint16_t node_id = 0);
};

enum SoundDev : uint32_t {
    kSoundNone    = 0,
    kSoundVirtio  = 1u << 0, // PCI virtio-snd
    kSoundSb16    = 1u << 1, // Sound Blaster 16 DSP/Mixer (0x220..0x22F)
    kSoundGus     = 1u << 2, // Gravis UltraSound GF1 (0x240..0x24F, 0x340..0x347)
    kSoundAdlib   = 1u << 3, // AdLib / OPL3 (0x388..0x38B)
    kSoundMpu401  = 1u << 4, // MPU-401 MIDI (0x330..0x331)
    kSoundSpeaker = 1u << 5, // PC speaker (PIT ch2 / port 0x61) + Covox LPT1
    kSoundAllIsa  = kSoundSb16 | kSoundGus | kSoundAdlib | kSoundMpu401 | kSoundSpeaker,
    kSoundAll     = kSoundVirtio | kSoundAllIsa,
};

// The devices of a guest with a kernel, as the options of the command line ask for them
struct GuestSpec {
    NetSpec net;
    std::vector<ShareSpec> shares, shares_9p;
    std::vector<const char*> disks;
    std::vector<PublishedPort> vsock_ports;
    bool vsock = false, vsock_connect = false, sound_auto = true, virtio_console = false;
    uint32_t sound_mask = kSoundNone;

    bool has_sound() const { return sound_auto || sound_mask != kSoundNone; }
    bool want_virtio_sound() const { return sound_auto || (sound_mask & kSoundVirtio) != 0u; }
    uint32_t isa_sound_mask(bool dos_mode) const {
        return sound_auto ? (dos_mode ? kSoundAllIsa : kSoundNone) : (sound_mask & kSoundAllIsa);
    }
    bool parse_sound(const char* value) {
        if (!value || !*value) return false;
        auto eq_n = [](const char* p, size_t n, const char* lit) {
            size_t i = 0;
            for (; i < n && lit[i]; ++i)
                if (p[i] != lit[i]) return false;
            return i == n && lit[i] == '\0';
        };
        if (eq_n(value, __builtin_strlen(value), "auto")) return sound_auto = true, sound_mask = kSoundNone, true;
        if (eq_n(value, __builtin_strlen(value), "none")) return sound_auto = false, sound_mask = kSoundNone, true;
        uint32_t mask = kSoundNone;
        const char* p = value;
        while (*p) {
            const char* q = p;
            while (*q && *q != ',') ++q;
            const size_t len = static_cast<size_t>(q - p);
            if (!len) return false;
            if (eq_n(p, len, "all")) mask |= kSoundAll;
            else if (eq_n(p, len, "virtio") || eq_n(p, len, "virtio-snd")) mask |= kSoundVirtio;
            else if (eq_n(p, len, "sb16") || eq_n(p, len, "sb")) mask |= kSoundSb16 | kSoundAdlib | kSoundMpu401 | kSoundSpeaker;
            else if (eq_n(p, len, "gus")) mask |= kSoundGus;
            else if (eq_n(p, len, "adlib") || eq_n(p, len, "opl") || eq_n(p, len, "opl3")) mask |= kSoundAdlib;
            else if (eq_n(p, len, "mpu401") || eq_n(p, len, "mpu") || eq_n(p, len, "midi")) mask |= kSoundMpu401;
            else if (eq_n(p, len, "speaker") || eq_n(p, len, "pcspk")) mask |= kSoundSpeaker;
            else return false;
            if (!*q) break;
            p = q + 1;
            if (!*p) return false;
        }
        sound_auto = false, sound_mask = mask;
        return true;
    }

    bool parse(const char* option, const char* value); // false if it is another option or a wrong value
    bool add(Vm& vm, Devices& devices, uint32_t cpus); // prints why it cannot
};

} // namespace vrtl
