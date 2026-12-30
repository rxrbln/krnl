// AMD PSP 11 and 13 boot, GFX10 and GFX11 firmware loading.
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-rdna/rdna_fw.h"
#include "drivers/amd-rdna/rdna_device.h"
#include "drivers/common/amd_fw.h"
#include "abi/endian.h"
#include "core/vec.h"

namespace fb::rdna {
namespace {

// Wire formats and sequencing from AMD's amdgpu_ucode.h, psp_gfx_if.h,
// psp_v11_0.c and amdgpu_psp.c. All file and queue fields are little-endian.
constexpr uint32_t kMiB = 1u << 20;
struct Bytes {
    const uint8_t* ptr = nullptr;
    uint32_t size = 0;

    uint32_t word(uint32_t i) const { return abi::rd_le32(ptr + 4u * i); }
    Bytes slice(uint32_t start, uint32_t len) const {
        if (!len || ((start | len) & 3u) || start > size || len > size - start) return {};
        return {ptr + start, len};
    }
};

// The PSP loads IP images in AMD's AMDGPU_UCODE_ID order (amdgpu_ucode.h),
// used here as the rank. Interleaved code and stack images of the RS64
// command processors make the order independent of the file order.
enum Part { kSos, kSmc, kSdma, kCe, kPfp, kMe, kMec, kRlc, kImu, kMes, kMesKiq, kVcn, kParts };
constexpr const char* kNames[kParts] = {"sos", "smc", "sdma", "ce", "pfp", "me", "mec", "rlc", "imu", "mes", "mes1", "vcn"};

struct Payload {
    uint32_t rank, type;
    Bytes data;
    const char* name;
};

struct Images {
    Payload boot[4]{};
    Bytes toc{}, smu{};
    gpu::Vec<Payload> ip;
    CpStarts starts;

    bool add(uint32_t rank, uint32_t type, Bytes data, const char* name) {
        if (!data.size || data.size > kMiB) return false;
        size_t at = ip.size();
        while (at && ip[at - 1].rank > rank) --at;
        if (!ip.push({})) return false;
        for (size_t i = ip.size() - 1; i > at; --i) ip[i] = ip[i - 1];
        ip[at] = {rank, type, data, name};
        return true;
    }

    // PSP v1.3 has a system driver followed by the secure OS. The remaining
    // descriptors are relative to the start of the payload, not the file.
    bool sos(Bytes header, Bytes data) {
        if (header.word(2) != 0x30001 || header.size < 116u) return false;
        boot[0] = {0, 0x80000, data.slice(header.word(15), header.word(16)), "PSP key database"};
        boot[1] = {0, 0x10000000, data.slice(header.word(18), header.word(19)), "PSP SPL"};
        boot[2] = {0, 0x10000, data.slice(0, header.word(9)), "PSP system driver"};
        boot[3] = {0, 0x20000, data.slice(header.word(9), header.word(10)), "PSP secure OS"};
        toc = data.slice(header.word(12), header.word(13));
        for (const auto& image : boot) if (!image.data.size) return false;
        return toc.size != 0;
    }

    // PSP v2.x: 16-byte descriptors (type, version, offset, size) follow the
    // header and count. psp_v13_0.c hands the key database to the SPL step.
    bool sos2(Bytes file, Bytes data) {
        const uint32_t minor = file.word(2) >> 16, first = minor ? 10 : 9;
        if ((file.word(2) & 0xffffu) != 2 || minor > 1 || file.size < first * 4) return false;
        const uint32_t count = file.word(8);
        if (count > (file.size / 4 - first) / 4 || data.ptr < file.ptr + 4 * (first + 4 * count)) return false;
        Bytes parts[6]{};
        for (uint32_t i = 0; i < count; ++i) {
            const uint32_t type = file.word(first + 4 * i);
            const Bytes part = data.slice(file.word(first + 4 * i + 2), file.word(first + 4 * i + 3));
            if (type >= 1 && type <= 5) {
                if (!part.size) return false;
                parts[type] = part;
            }
        }
        boot[0] = {0, 0x80000, parts[3], "PSP key database"};
        boot[1] = {0, 0x10000000, parts[3], "PSP SPL"};
        boot[2] = {0, 0x10000, parts[2], "PSP system driver"};
        boot[3] = {0, 0x20000, parts[1], "PSP secure OS"};
        toc = parts[4];
        for (const auto& image : boot) if (!image.data.size) return false;
        return parts[5].size && toc.size;
    }

    // RLC v2 auxiliary arrays have absolute file offsets. Navi 23 boots
    // with the v2.3 RLCP and RLCV sections of its v2.4 header loaded.
    bool rlc(Bytes header, Bytes file, Bytes data) {
        const uint32_t minor = header.word(2) >> 16;
        if ((header.word(2) & 0xffffu) != 2 || minor < (file.word(3) == 0x30009 ? 1u : 2u) || minor > 4) return false;
        struct Entry { uint32_t minor, size_dw, rank, type; const char* name; };
        static constexpr Entry sections[] = {
            {4, 51, 36, 27, "global TAP"}, {4, 53, 37, 28, "SE0 TAP"}, {4, 55, 38, 29, "SE1 TAP"},
            {4, 57, 39, 65, "SE2 TAP"}, {4, 59, 40, 66, "SE3 TAP"},
            {1, 29, 41, 22, "RLC CNTL"}, {1, 33, 42, 20, "RLC GPM"}, {1, 37, 43, 21, "RLC SRM"},
            {2, 39, 44, 26, "RLC IRAM"}, {2, 41, 45, 48, "RLC DRAM"},
            {3, 45, 48, 25, "RLC P"}, {3, 49, 49, 7, "RLC V"},
        };
        for (const auto& s : sections) {
            if (minor < s.minor) continue;
            if (header.size < (s.size_dw + 2u) * 4u) return false;
            const uint32_t n = header.word(s.size_dw), offset = header.word(s.size_dw + 1);
            if (n && (offset < header.size || !add(s.rank, s.type, file.slice(offset, n), s.name))) return false;
        }
        return add(50, 8, data, "RLC G");
    }

    // RS64 CP v2.0: code at the array offset, one stack image per pipe.
    bool rs64(Part part, Bytes header, Bytes file) {
        if (header.size < 60u) return false;
        const Bytes code = file.slice(header.word(6), header.word(9));
        const Bytes stack = file.slice(header.word(12), header.word(11));
        Rs64Start& start = part == kPfp ? starts.pfp : part == kMe ? starts.me : starts.mec;
        start = {header.word(13), header.word(14)};
        const uint32_t base = part == kPfp ? 0 : part == kMe ? 1 : 2;
        const uint32_t pipes = part == kMec ? 4 : 2, stack_rank = 18 + 2 * base;
        if (!add(15 + base, 87 + base, code, kNames[part])) return false;
        for (uint32_t i = 0; i < pipes; ++i)
            if (!add(stack_rank + i, 90 + 2 * base + i, stack, "CP stack")) return false;
        return true;
    }

    bool parse(Part part, Bytes file) {
        if (file.size < 32u || file.size > kMiB || file.word(0) != file.size) return false;
        const Bytes header = file.slice(0, file.word(1));
        const Bytes data = file.slice(file.word(6), file.word(5));
        if (header.size < 32u || !data.size || file.word(6) < header.size) return false;
        const uint32_t version = header.word(2);
        switch (part) {
            case kSos:
                if (version == 1u) {
                    toc = data;
                    return toc.size != 0;
                }
                return version == 2 || version == 0x10002 ? sos2(file, data) : sos(header, data);
            case kSmc:
                if ((version != 2u && version != 0x10002u) || header.size < 44u) return false;
                smu = data;
                return true;
            case kVcn:
                return version == 1 && file.word(3) == 3 && add(40, 13, data, "VCN");
            case kSdma:
                if (version == 2u && header.size >= 56u)
                    return add(9, 71, file.slice(file.word(6), header.word(9)), "SDMA TH0") &&
                           add(10, 72, file.slice(header.word(12), header.word(13)), "SDMA TH1");
                return version == 1u && header.size >= 48u && add(1, 9, data, "SDMA");
            case kRlc: return rlc(header, file, data);
            case kImu:
                return version == 1u && header.size >= 48u &&
                       add(34, 68, file.slice(file.word(6), header.word(8)), "IMU I") &&
                       add(35, 69, file.slice(file.word(6) + header.word(8), header.word(10)), "IMU D");
            case kMes:
            case kMesKiq: {
                const uint32_t rank = part == kMes ? 30 : 32;
                return version == 1u && header.size >= 72u &&
                       add(rank, part == kMes ? 33 : 81, file.slice(header.word(10), header.word(9)), "MES") &&
                       add(rank + 1, part == kMes ? 34 : 82, file.slice(header.word(13), header.word(12)), "MES data");
            }
            default: break;
        }
        if (version == 2u && part != kCe) return rs64(part, header, file);
        if (version != 1u || header.size < 44u) return false;
        // The PSP autoload path consumes only the MEC code. It handles the
        // jump table itself, and both MECs use the same firmware on Navi 23.
        if (part == kMec) {
            const uint32_t start = header.word(9), words = header.word(10);
            if (start > data.size / 4u || words != data.size / 4u - start) return false;
            return add(26, 4, data.slice(0, 4u * start), "MEC");
        }
        return add(part == kCe ? 12 : part == kPfp ? 13 : 14, part == kCe ? 3 : part == kPfp ? 2 : 1, data, kNames[part]);
    }
};

// MP0 v11 C2PMSG registers. Bootloader addresses are in MiB, the ring
// doorbell is in dwords and all addresses inside a frame are byte addresses.
constexpr uint32_t kBoot = 35, kControl = 64, kWritePtr = 67, kAlive = 81;
constexpr uint32_t kResponse = 0x80000000u;
constexpr uint32_t kPage = 4096;
constexpr uint32_t kStatus = 864u / 4;

void address(volatile uint32_t* p, uint64_t value) {
    p[0] = abi::cpu_to_le32(static_cast<uint32_t>(value));
    p[1] = abi::cpu_to_le32(static_cast<uint32_t>(value >> 32));
}

struct Psp {
    Device& dev;
    uint32_t staging = 0, queue = 0, seq = 0, staged = kMiB;

    volatile uint32_t* memory(uint32_t off) const {
        return reinterpret_cast<volatile uint32_t*>(dev.vram + off);
    }

    void upload(Bytes data) {
        auto* dst = memory(staging);
        for (uint32_t i = 0; i < data.size / 4u; ++i) dst[i] = abi::cpu_to_le32(data.word(i));
        // The boot mailbox carries no length. Leave the rest of the staging
        // area zeroed even when a short image follows a longer one.
        for (uint32_t i = data.size / 4u; i < staged / 4u; ++i) dst[i] = 0;
        staged = data.size;
        dev.flush();
    }

    bool response(uint32_t reg) const {
        return dev.wait(dev.regs.psp + reg, kResponse, kResponse, 2000000) && !(dev.read(dev.regs.psp + reg) & 0xffffu);
    }

    bool start(const Images& fw, const char*& error) {
        error = "PSP VRAM";
        if ((dev.mc & (kMiB - 1)) || dev.mc > (1ULL << 52) - dev.bytes ||
            (dev.physical & (kPage - 1)) || dev.physical > UINT64_MAX - dev.bytes) return false;
        staging = dev.alloc(kMiB, kMiB);
        queue = dev.alloc(3 * kPage, kPage);
        if (!staging || !queue) return false;

        if (!dev.apu) {
            error = "PSP already running";
            if (dev.read(dev.regs.psp + kAlive)) return false; // No reset or takeover of an existing ring.
            error = "PSP bootloader";
            if (!response(kBoot)) return false;
            for (const auto& image : fw.boot) {
                error = image.name;
                upload(image.data);
                dev.write(dev.regs.psp + 36, static_cast<uint32_t>((dev.mc + staging) >> 20));
                dev.write(dev.regs.psp + kBoot, image.type);
                if (image.type == 0x20000) {
                    // Give the secure OS time to take over the mailbox.
                    dev.delay(20000);
                    for (unsigned i = 0; i < 2000 && !dev.read(dev.regs.psp + kAlive); ++i) dev.delay(1000);
                    const uint32_t alive = dev.read(dev.regs.psp + kAlive);
                    if (!alive || alive == UINT32_MAX) return false;
                } else if (!response(kBoot)) return false;
            }
        }

        error = "PSP KM ring";
        if (!response(kControl)) return false;
        for (uint32_t i = 0; i < 3 * kPage / 4u; ++i) memory(queue)[i] = 0;
        dev.flush();
        const uint64_t mc = dev.mc + queue;
        dev.write(dev.regs.psp + kWritePtr, 0);
        dev.write(dev.regs.psp + 69, static_cast<uint32_t>(mc));
        dev.write(dev.regs.psp + 70, static_cast<uint32_t>(mc >> 32));
        dev.write(dev.regs.psp + 71, kPage);
        dev.write(dev.regs.psp + kControl, 0x20000);
        dev.delay(20000);
        return response(kControl);
    }

    // One outstanding GPCOM command. The ring, command/response buffer and
    // fence each occupy their own page. No buffer is reused before its fence.
    bool submit(uint32_t op, uint64_t mc = 0, uint32_t size = 0, uint32_t flags = 0, uint64_t pa = 0) {
        const uint32_t wptr = dev.read(dev.regs.psp + kWritePtr);
        if (wptr >= kPage / 4u || (wptr & 15u)) return false;
        auto* frame = memory(queue) + wptr;
        auto* cmd = memory(queue + kPage);
        auto* fence = memory(queue + 2 * kPage);
        for (uint32_t i = 0; i < 1024u / 4; ++i) cmd[i] = 0;
        cmd[2] = abi::cpu_to_le32(op);
        address(cmd + 7, mc);
        cmd[9] = abi::cpu_to_le32(size);
        cmd[10] = abi::cpu_to_le32(flags);
        address(cmd + 11, pa);
        address(frame, dev.mc + queue + kPage);
        address(frame + 3, dev.mc + queue + 2 * kPage);
        frame[5] = abi::cpu_to_le32(++seq);
        dev.flush();
        dev.write(dev.regs.psp + kWritePtr, (wptr + 16u) % (kPage / 4u));
        for (unsigned i = 0; i < 2000; ++i) {
            dev.invalidate();
            if (abi::le32_to_cpu(*fence) == seq) {
                dev.psp_status = abi::le32_to_cpu(cmd[kStatus]);
                return dev.psp_status == 0;
            }
            dev.delay(1000);
        }
        return false;
    }

    bool load(const Images& fw, const char*& error) {
        if (!start(fw, error)) return false;
        error = "PSP table of contents";
        upload(fw.toc);
        if (!submit(0x20, dev.mc + staging, fw.toc.size)) return false;
        const uint32_t needed = abi::le32_to_cpu(memory(queue + kPage)[kStatus + 4]);
        // MP0 11.0.12 uses centralized C-state management. The power
        // controller must be running before the trusted aperture is set up.
        // APUs run the SoC SMU from BIOS/AGESA and have no discrete SMU image.
        if (fw.smu.size) {
            error = "SMU";
            upload(fw.smu);
            if (!submit(6, dev.mc + staging, fw.smu.size, 18)) return false;
        }
        error = "PSP trusted memory";
        if (!needed || needed > dev.bytes) return false;
        const uint32_t tmr_size = (needed + kPage - 1u) & ~(kPage - 1u);
        const uint32_t tmr = dev.alloc(tmr_size, kMiB);
        if (!tmr || !submit(5, dev.mc + tmr, tmr_size, 2, dev.physical + tmr)) return false;

        for (size_t i = 0; i < fw.ip.size(); ++i) {
            const auto& image = fw.ip[i];
            error = image.name;
            upload(image.data);
            if (!submit(6, dev.mc + staging, image.data.size, image.type)) return false;
            if (image.type == 13) dev.vcn.firmware = true;
        }
        error = "PSP RLC autoload";
        if (!submit(0x21)) return false;
        if (dev.vcn.firmware) {
            dev.vcn.psp_queue = queue;
            dev.vcn.psp_seq = seq;
        }
        error = nullptr;
        return true;
    }
};

struct Files {
    uint8_t* raw[kParts]{};
    ~Files() { for (auto* file : raw) if (file) usr::free(file); }
};

// "<chip>_<part>.bin" for each component. Empty chips are not loaded.
struct FileName {
    char chip[24]{}, part[16]{};
    const char* fallback = nullptr;
};

void version_name(char* out, const char* ip, uint32_t version) {
    size_t p = usr::append_str(out, 0, ip);
    p = usr::append_uint(out, p, version >> 16);
    out[p++] = '_';
    p = usr::append_uint(out, p, (version >> 8) & 0xffu);
    out[p++] = '_';
    p = usr::append_uint(out, p, version & 0xffu);
    out[p] = '\0';
}

void copy_name(char* out, const char* in) { out[usr::append_str(out, 0, in)] = '\0'; }

bool file_names(const Device& dev, const char* prefix, FileName (&names)[kParts]) {
    if (dev.apu && dev.isa == Isa::kGfx103) {
        const uint32_t gc = dev.ip.version(kHwGc), mp0 = dev.ip.version(kHwMp0);
        const uint32_t sdma = dev.ip.version(kHwSdma0);
        if (!gc || !mp0 || !sdma) return false;
        version_name(names[kSos].chip, "psp_", mp0);
        copy_name(names[kSos].part, "toc");
        copy_name(names[kSdma].chip, "sdma");
        version_name(names[kSdma].part, "", sdma);
        static constexpr Part gc_parts[] = {kCe, kPfp, kMe, kMec, kRlc};
        for (Part part : gc_parts) {
            version_name(names[part].chip, "gc_", gc);
            copy_name(names[part].part, kNames[part]);
        }
        return true;
    }
    if (!is_gfx11_plus(dev.isa)) {
        if (!prefix || usr::cstr_len(prefix) >= sizeof(names[0].chip)) return false;
        if (dev.vcn.requested) {
            copy_name(names[kVcn].chip, prefix);
            copy_name(names[kVcn].part, kNames[kVcn]);
        }
        for (unsigned i = 0; i <= kRlc; ++i) {
            copy_name(names[i].chip, prefix);
            copy_name(names[i].part, kNames[i]);
        }
        return true;
    }
    const uint32_t gc = dev.ip.version(kHwGc), mp0 = dev.ip.version(kHwMp0);
    const uint32_t mp1 = dev.ip.version(kHwMp1), sdma = dev.ip.version(kHwSdma0);
    if (!gc || !mp0 || !mp1 || !sdma) return false;
    version_name(names[kSos].chip, "psp_", mp0);
    copy_name(names[kSos].part, "sos");
    copy_name(names[kSmc].chip, "smu");
    version_name(names[kSmc].part, "", mp1);
    copy_name(names[kSdma].chip, "sdma");
    version_name(names[kSdma].part, "", sdma);
    static constexpr Part gc_parts[] = {kPfp, kMe, kMec, kRlc, kImu, kMes, kMesKiq};
    for (Part part : gc_parts) {
        version_name(names[part].chip, "gc_", gc);
        copy_name(names[part].part, part == kMes ? "mes_2" : kNames[part]);
    }
    names[kMes].fallback = "mes";
    return true;
}

} // namespace

// A surviving PSP queue does not imply that GC or SDMA retained microcode.
// Release only our own completed KM queue after both engines are halted.
bool renoir_suspend_firmware(Device& d) {
    const auto p = d.regs.psp;
    Psp psp{d};
    psp.queue = d.vcn.psp_queue;
    psp.seq = d.vcn.psp_seq;
    if (!psp.queue || p != 0x16040 || d.read(p + kControl) != 0x80020000u ||
        (d.read(p + 69) | (uint64_t{d.read(p + 70)} << 32)) != d.mc + psp.queue ||
        d.read(p + 71) != kPage || d.read(p + kWritePtr) != psp.seq * 16 ||
        abi::le32_to_cpu(*psp.memory(psp.queue + 2 * kPage)) != psp.seq) return false;
    if (!psp.submit(7)) return false; // DESTROY_TMR
    d.write(p + kControl, 0x30000); // DESTROY_RINGS
    if (!psp.response(kControl)) return false;
    d.vcn.psp_queue = d.vcn.psp_seq = 0;
    return true;
}

// PSP 12 is started by the platform. It has a fixed 4 MiB TMR and
// authenticates each IP separately, without the RDNA TOC or RLC autoload.
const char* renoir_firmware(Device& d) {
    d.regs.psp = 0x16040;
    const uint32_t p = d.regs.psp;
    const uint32_t alive = d.read(p + kAlive);
    if (!alive || alive == UINT32_MAX) return "no-psp";
    Psp psp{d};
    if (d.read(p + kControl) == 0x80020000u) {
        const uint32_t staging = d.alloc(kMiB, kMiB);
        const uint32_t queue = d.alloc(3 * kPage, kPage);
        const uint32_t tmr = d.alloc(4 * kMiB, kMiB);
        const uint64_t base = d.read(p + 69) | (uint64_t{d.read(p + 70)} << 32);
        if (!staging || !queue || !tmr || base != d.mc + queue || d.read(p + 71) != kPage ||
            d.read(p + kWritePtr) < 32) return "foreign-psp";
        auto* cmd = psp.memory(queue + kPage);
        const uint32_t seq = abi::le32_to_cpu(*psp.memory(queue + 2 * kPage));
        if (seq < 2 || seq > 11 || d.read(p + kWritePtr) != seq * 16 ||
            abi::le32_to_cpu(cmd[2]) != 6 || (seq == 2 && (abi::le32_to_cpu(cmd[10]) != 9 || cmd[kStatus])))
            return "incomplete-psp";
        d.vcn.psp_queue = queue;
        d.vcn.psp_seq = seq;
        return nullptr;
    }
    if (d.read(p + kControl) != kResponse && d.read(p + kControl) != (kResponse | 0x30000u)) return "busy-psp";
    const char* why = nullptr;
    fw::Reader reader(*d.ring);
    struct File {
        uint8_t* data = nullptr;
        ~File() { if (data) usr::free(data); }
    } file;
    size_t len = 0;
    if (!reader.read("/boot/renoir_sdma.bin", &file.data, &len, 48, kMiB) &&
        !reader.load("amdgpu/renoir_sdma.bin", &file.data, &len, 48, kMiB)) return "no-fw";
    const Bytes image{file.data, static_cast<uint32_t>(len)};
    const Bytes code = image.slice(image.word(6), image.word(5));
    if (image.word(0) != len || image.word(1) < 48 || image.word(1) > image.word(6) ||
        image.word(2) != 1 || image.word(3) != 0x10004 || !code.size) return "invalid-fw";
    if (!psp.start(Images{}, why)) return "psp-ring";
    const uint32_t tmr = d.alloc(4 * kMiB, kMiB);
    if (!tmr || !psp.submit(5, d.mc + tmr, 4 * kMiB, 2, d.physical + tmr)) return "psp-tmr";
    psp.upload(code);
    if (!psp.submit(6, d.mc + psp.staging, code.size, 9)) return "psp-sdma";
    d.vcn.psp_queue = psp.queue;
    d.vcn.psp_seq = psp.seq;
    return nullptr;
}

// Continue the PSP 12 queue established by SDMA. GFX9.3 has one MEC
// image and a separate jump table. RLC v2.1 contains three restore lists.
const char* renoir_graphics_firmware(Device& d) {
    Psp psp{d};
    psp.queue = d.vcn.psp_queue;
    psp.seq = d.vcn.psp_seq;
    if (!psp.queue) return "no-psp";
    psp.staging = psp.queue + 3 * kPage;
    auto* cmd = psp.memory(psp.queue + kPage);
    if (cmd[kStatus]) return "psp-rejected";
    if (psp.seq != 2 && (psp.seq != 11 || abi::le32_to_cpu(cmd[10]) != 8)) return "partial-gfx";
    Images images;
    Files files;
    if (psp.seq == 2) {
        amd::FirmwareReader reader(*d.ring);
        constexpr Part parts[] = {kCe, kPfp, kMe, kMec, kRlc};
        for (Part part : parts) {
            size_t size = 0;
            char path[32] = "/boot/renoir_";
            const size_t pos = usr::append_str(path, sizeof("/boot/renoir_") - 1, kNames[part]);
            path[usr::append_str(path, pos, ".bin")] = '\0';
            const fw::Reader& boot = reader;
            if (!boot.read(path, &files.raw[part], &size, 64, kMiB) &&
                !reader.load("renoir", kNames[part], &files.raw[part], &size)) return "missing-gfx-fw";
            const Bytes file{files.raw[part], static_cast<uint32_t>(size)};
            if (file.word(3) != 0x30009 || !images.parse(part, file)) return "invalid-gfx-fw";
            if (part == kMec) {
                const Bytes data = file.slice(file.word(6), file.word(5));
                if (!images.add(27, 5, data.slice(file.word(9) * 4, file.word(10) * 4), "mec-jt"))
                    return "invalid-mec-jt";
            }
        }
        if (images.ip.size() != 9) return "invalid-rlc";
    }
    // MP1 C2PMSG 66,82,90. Keep GFX powered while using the graphics ring.
    if (!d.wait(0x1629a, ~0u, 1, 100000)) return "gfx-smu-busy";
    d.write(0x1629a, 0);
    d.write(0x16292, 0);
    d.write(0x16282, 8);
    if (!d.wait(0x1629a, ~0u, 1, 100000) || !d.wait(0x168c8, 6, 4, 500000)) return "gfx-off";
    d.gc_on = true;
    if (psp.seq == 2 && ((d.read(0x21b6) & 0x15000000u) != 0x15000000u || d.read(0x21a0))) return "cp-busy";
    for (size_t i = 0; i < images.ip.size(); ++i) {
        const auto& image = images.ip[i];
        psp.upload(image.data);
        if (!psp.submit(6, d.mc + psp.staging, image.data.size, image.type)) return image.name;
        d.vcn.psp_seq = psp.seq;
    }
    return nullptr;
}

bool vcn_load_sram(Device& dev, uint64_t address, uint32_t size) {
    Psp psp{dev};
    psp.queue = dev.vcn.psp_queue;
    psp.seq = dev.vcn.psp_seq;
    return psp.queue && psp.submit(6, address, size, 49); // GFX_FW_TYPE_VCN0_RAM
}

bool firmware_resident(Device& dev) {
    const uint32_t alive = dev.read(dev.regs.psp + kAlive);
    if ((!dev.apu && (!alive || alive == UINT32_MAX)) ||
        dev.read(dev.regs.psp + kControl) != 0x80020000u || dev.read(dev.regs.psp + 71) != kPage)
        return false;
    const uint64_t base = dev.read(dev.regs.psp + 69) | (uint64_t{dev.read(dev.regs.psp + 70)} << 32);
    const uint32_t wptr = dev.read(dev.regs.psp + kWritePtr);
    if (dev.bytes < kMiB + 3 * kPage || base != dev.mc + ((dev.bytes - kMiB) & ~(kMiB - 1)) - 3 * kPage ||
        wptr < 4 * 16 || wptr >= kPage / 4 || (wptr & 15)) return false;
    dev.invalidate();
    const auto* words = reinterpret_cast<const volatile uint32_t*>(dev.vram + (base - dev.mc));
    const auto* last = words + wptr - 16;
    const auto* cmd = words + kPage / 4;
    auto addr = [](const volatile uint32_t* p) {
        return abi::le32_to_cpu(p[0]) | (uint64_t{abi::le32_to_cpu(p[1])} << 32);
    };
    // Only a cold boot with VCN enabled can follow RLC autoload with VCN0_RAM.
    const bool vcn = dev.vcn.requested && abi::le32_to_cpu(cmd[2]) == 6 && abi::le32_to_cpu(cmd[10]) == 49;
    return addr(last) == base + kPage && addr(last + 3) == base + 2 * kPage &&
           abi::le32_to_cpu(last[5]) == wptr / 16 && last[5] == words[2 * kPage / 4] &&
           (vcn || abi::le32_to_cpu(cmd[2]) == 0x21) && cmd[kStatus] == 0;
}

namespace {
bool firmware(Device& dev, const char* prefix, CpStarts& starts, const char*& error, bool submit) {
    error = "PSP device";
    if (!dev.ring || !dev.mmio || !dev.vram || dev.isa == Isa::kGfx101) return false;
    FileName names[kParts];
    if (!file_names(dev, prefix, names)) return false;
    // Validate the complete set before touching the boot mailbox. PSP firmware
    // authentication is performed by the hardware at each subsequent step.
    Files files;
    Images images;
    amd::FirmwareReader reader(*dev.ring);
    for (unsigned i = 0; i < kParts; ++i) {
        if (!names[i].chip[0]) continue;
        error = kNames[i];
        size_t size = 0;
        if (!reader.load(names[i].chip, names[i].part, &files.raw[i], &size) &&
            (!names[i].fallback || !reader.load(names[i].chip, names[i].fallback, &files.raw[i], &size))) {
            if (i == kVcn) continue;
            error = "missing firmware";
            return false;
        }
        if (!images.parse(static_cast<Part>(i), {files.raw[i], static_cast<uint32_t>(size)})) {
            if (i == kVcn) continue;
            error = "invalid firmware";
            return false;
        }
    }
    starts = images.starts;
    error = nullptr;
    return !submit || Psp{dev}.load(images, error);
}
} // namespace

bool load_firmware(Device& dev, const char* prefix, CpStarts& starts, const char*& error) {
    return firmware(dev, prefix, starts, error, true);
}

bool read_firmware(Device& dev, const char* prefix, CpStarts& starts, const char*& error) {
    return firmware(dev, prefix, starts, error, false);
}

} // namespace fb::rdna
