// vrtl: QEMU fw_cfg firmware configuration device (0x510/0x511 + DMA 0x514/0x518)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "fw_cfg.h"

#include "acpi.h"
#include "abi/endian.h"
#include "hw/acpi_tables.h"
#include "libc/string.h"

#include <stddef.h>

namespace vrtl {

namespace {

constexpr uint16_t kSelSignature = 0x0000, kSelId = 0x0001, kSelRamSize = 0x0003, kSelNbCpus = 0x0005, kSelMaxCpus = 0x000F, kSelFileDir = 0x0019, kSelFileFirst = 0x0020;
constexpr uint32_t kDmaError = 1u << 0, kDmaRead = 1u << 1, kDmaSkip = 1u << 2, kDmaSelect = 1u << 3, kDmaWrite = 1u << 4;

// Standard QEMU BIOS linker/loader script commands for etc/table-loader (128-byte entries).
constexpr uint32_t kLoaderAllocate = 1, kLoaderAddPointer = 2, kLoaderAddChecksum = 3;
constexpr uint8_t kLoaderZoneHigh = 1, kLoaderZoneFseg = 2;
constexpr char kAcpiTablesFile[] = "etc/acpi/tables";
constexpr char kAcpiRsdpFile[] = "etc/acpi/rsdp";
constexpr char kTableLoaderFile[] = "etc/table-loader";

struct [[gnu::packed]] FwCfgDmaAccess {
    uint32_t control_be;
    uint32_t length_be;
    uint64_t address_be;
};

struct [[gnu::packed]] FwCfgFileEnt {
    uint32_t size_be;
    uint16_t select_be;
    uint16_t reserved;
    char name[56];
};

struct [[gnu::packed]] E820Entry {
    uint64_t addr, len;
    uint32_t type;
};

struct [[gnu::packed]] LoaderAllocate {
    char file[56];
    uint32_t alignment;
    uint8_t zone;
};

struct [[gnu::packed]] LoaderAddPointer {
    char dest_file[56];
    char src_file[56];
    uint32_t offset;
    uint8_t size;
};

struct [[gnu::packed]] LoaderAddChecksum {
    char file[56];
    uint32_t result_offset;
    uint32_t start;
    uint32_t length;
};

struct [[gnu::packed]] LoaderEntry {
    uint32_t command;
    union {
        LoaderAllocate alloc;
        LoaderAddPointer pointer;
        LoaderAddChecksum cksum;
        uint8_t pad[124];
    };
};
static_assert(sizeof(LoaderEntry) == 128);

struct [[gnu::packed]] SmbiosEntry21 {
    char anchor[4];
    uint8_t checksum;
    uint8_t length;
    uint8_t major, minor;
    uint16_t max_struct_size;
    uint8_t ep_rev;
    uint8_t formatted[5];
    char inter_anchor[5];
    uint8_t inter_checksum;
    uint16_t table_length;
    uint32_t table_address;
    uint16_t num_structs;
    uint8_t bcd_rev;
};
static_assert(sizeof(SmbiosEntry21) == 31);

void copy_name(char (&dst)[56], const char* src) {
    const size_t n = strlen(src);
    memcpy(dst, src, n < sizeof(dst) - 1u ? n : sizeof(dst) - 1u);
}

void emit_allocate(std::vector<LoaderEntry>& out, const char* file, uint32_t alignment, uint8_t zone) {
    LoaderEntry e{};
    e.command = kLoaderAllocate;
    copy_name(e.alloc.file, file);
    e.alloc.alignment = alignment;
    e.alloc.zone = zone;
    out.push_back(e);
}

void emit_pointer(std::vector<LoaderEntry>& out, const char* dest_file, const char* src_file, uint32_t offset, uint8_t size) {
    LoaderEntry e{};
    e.command = kLoaderAddPointer;
    copy_name(e.pointer.dest_file, dest_file);
    copy_name(e.pointer.src_file, src_file);
    e.pointer.offset = offset;
    e.pointer.size = size;
    out.push_back(e);
}

void emit_checksum(std::vector<LoaderEntry>& out, const char* file, uint32_t result_offset, uint32_t start, uint32_t length) {
    LoaderEntry e{};
    e.command = kLoaderAddChecksum;
    copy_name(e.cksum.file, file);
    e.cksum.result_offset = result_offset;
    e.cksum.start = start;
    e.cksum.length = length;
    out.push_back(e);
}

uint8_t byte_checksum(const uint8_t* p, size_t n) {
    uint8_t sum = 0;
    while (n--) sum = static_cast<uint8_t>(sum + *p++);
    return static_cast<uint8_t>(-sum);
}

} // namespace

void FwCfg::init(const Vm& vm, uint32_t cpus) {
    _files.clear();
    _ram_size = vm.ram_low_size();
    _cpus = static_cast<uint16_t>(cpus ? cpus : 1u);
    std::vector<E820Entry> e820;
    e820.push_back({0, vm.ram_low_size(), 1});
    if (vm.ram_high_size()) e820.push_back({Vm::kHighRam, vm.ram_high_size(), 1});
    add_file("etc/e820", e820.data(), e820.size() * sizeof(E820Entry));
    const uint32_t wait = 0;
    add_file("etc/boot-fail-wait", &wait, sizeof(wait));
    (void)add_acpi_from_vm(vm);
    add_smbios();
}

void FwCfg::add_file(const char* name, const void* data, size_t size) {
    const auto* bytes = static_cast<const uint8_t*>(data);
    for (File& f : _files) {
        if (f.name == name) {
            if (bytes && size) f.data.assign(bytes, bytes + size);
            else f.data.clear();
            rebuild_dir();
            return;
        }
    }
    File f{};
    f.selector = static_cast<uint16_t>(kSelFileFirst + _files.size());
    f.name = name;
    if (bytes && size) f.data.assign(bytes, bytes + size);
    _files.push_back(std::move(f));
    rebuild_dir();
}

bool FwCfg::add_acpi_from_vm(const Vm& vm) {
    const uint8_t* const rsdp_p = vm.ram_at(kAcpiTables, sizeof(hw::AcpiRsdp));
    if (!rsdp_p) return false;
    hw::AcpiRsdp rsdp{};
    memcpy(&rsdp, rsdp_p, sizeof(rsdp));
    if (memcmp(rsdp.signature, "RSD PTR ", 8) != 0 || !rsdp.rsdt) return false;

    auto read_hdr = [&](uint64_t gpa, hw::AcpiHeader& h) -> bool {
        const uint8_t* const p = vm.ram_at(gpa, sizeof(hw::AcpiHeader));
        if (!p) return false;
        memcpy(&h, p, sizeof(h));
        return h.length >= sizeof(hw::AcpiHeader) && vm.ram_at(gpa, h.length) != nullptr;
    };

    hw::AcpiHeader rsdt_h{};
    if (!read_hdr(rsdp.rsdt, rsdt_h) || memcmp(rsdt_h.signature, "RSDT", 4) != 0) return false;

    bool has_xsdt = false;
    hw::AcpiHeader xsdt_h{};
    if (rsdp.revision >= 2 && rsdp.xsdt && read_hdr(rsdp.xsdt, xsdt_h) && memcmp(xsdt_h.signature, "XSDT", 4) == 0) has_xsdt = true;

    struct TableInfo {
        uint64_t gpa = 0;
        uint32_t len = 0;
        bool is_fadt = false;
    };

    uint64_t min_gpa = rsdp.rsdt;
    uint64_t max_gpa = uint64_t{rsdp.rsdt} + rsdt_h.length;
    auto cover = [&](uint64_t gpa, uint32_t len) {
        if (gpa > ~uint64_t{0} - len) return;
        if (gpa < min_gpa) min_gpa = gpa;
        if (gpa + len > max_gpa) max_gpa = gpa + len;
    };
    if (has_xsdt) cover(rsdp.xsdt, xsdt_h.length);

    std::vector<TableInfo> sdt_tables;
    uint64_t dsdt_gpa = 0;
    uint32_t dsdt_len = 0;

    const uint32_t rsdt_count = (rsdt_h.length - static_cast<uint32_t>(sizeof(hw::AcpiHeader))) / 4u;
    const uint8_t* const rsdt_bytes = vm.ram_at(rsdp.rsdt, rsdt_h.length);
    if (!rsdt_bytes) return false;
    for (uint32_t i = 0; i < rsdt_count; ++i) {
        uint32_t entry_gpa = 0;
        memcpy(&entry_gpa, rsdt_bytes + sizeof(hw::AcpiHeader) + size_t{i} * 4u, 4u);
        hw::AcpiHeader th{};
        if (!entry_gpa || !read_hdr(entry_gpa, th)) return false;
        cover(entry_gpa, th.length);
        const bool is_fadt = memcmp(th.signature, "FACP", 4) == 0 && th.length >= sizeof(hw::AcpiFadt);
        sdt_tables.push_back({entry_gpa, th.length, is_fadt});
        if (is_fadt) {
            hw::AcpiFadt fadt{};
            memcpy(&fadt, vm.ram_at(entry_gpa, sizeof(fadt)), sizeof(fadt));
            if (fadt.firmware_ctrl) {
                const uint8_t* const facs_p = vm.ram_at(fadt.firmware_ctrl, sizeof(hw::AcpiFacs));
                if (facs_p) {
                    hw::AcpiFacs facs{};
                    memcpy(&facs, facs_p, sizeof(facs));
                    if (facs.length >= sizeof(hw::AcpiFacs) && vm.ram_at(fadt.firmware_ctrl, facs.length))
                        cover(fadt.firmware_ctrl, facs.length);
                }
            }
            if (fadt.dsdt) {
                hw::AcpiHeader dh{};
                if (read_hdr(fadt.dsdt, dh)) {
                    dsdt_gpa = fadt.dsdt;
                    dsdt_len = dh.length;
                    cover(dsdt_gpa, dsdt_len);
                }
            }
        }
    }

    constexpr uint64_t kMaxAcpiSpan = 256u * 1024u;
    if (min_gpa >= max_gpa || max_gpa - min_gpa > kMaxAcpiSpan) return false;
    const size_t blob_size = static_cast<size_t>(max_gpa - min_gpa);
    const uint8_t* const src_blob = vm.ram_at(min_gpa, blob_size);
    if (!src_blob) return false;

    std::vector<uint8_t> tables(src_blob, src_blob + blob_size);
    std::vector<LoaderEntry> loader;
    emit_allocate(loader, kAcpiTablesFile, 64u, kLoaderZoneHigh);
    emit_allocate(loader, kAcpiRsdpFile, 16u, kLoaderZoneFseg);

    auto in_blob = [&](uint64_t gpa) -> bool { return gpa >= min_gpa && gpa < max_gpa; };
    auto put_rel32 = [&](uint32_t field_off, uint64_t target_gpa) {
        const uint32_t rel = static_cast<uint32_t>(target_gpa - min_gpa);
        memcpy(tables.data() + field_off, &rel, 4u);
        emit_pointer(loader, kAcpiTablesFile, kAcpiTablesFile, field_off, 4u);
    };
    auto put_rel64 = [&](uint32_t field_off, uint64_t target_gpa) {
        const uint64_t rel = target_gpa - min_gpa;
        memcpy(tables.data() + field_off, &rel, 8u);
        emit_pointer(loader, kAcpiTablesFile, kAcpiTablesFile, field_off, 8u);
    };
    auto cksum_table = [&](uint32_t tbl_off, uint32_t tbl_len) {
        const uint32_t cs_off = tbl_off + static_cast<uint32_t>(offsetof(hw::AcpiHeader, checksum));
        tables[cs_off] = 0;
        emit_checksum(loader, kAcpiTablesFile, cs_off, tbl_off, tbl_len);
    };

    if (dsdt_gpa && dsdt_len) cksum_table(static_cast<uint32_t>(dsdt_gpa - min_gpa), dsdt_len);

    for (const TableInfo& t : sdt_tables) {
        const uint32_t off = static_cast<uint32_t>(t.gpa - min_gpa);
        if (t.is_fadt) {
            hw::AcpiFadt fadt{};
            memcpy(&fadt, tables.data() + off, sizeof(fadt));
            if (fadt.firmware_ctrl && in_blob(fadt.firmware_ctrl)) put_rel32(off + static_cast<uint32_t>(offsetof(hw::AcpiFadt, firmware_ctrl)), fadt.firmware_ctrl);
            if (fadt.dsdt && in_blob(fadt.dsdt)) put_rel32(off + static_cast<uint32_t>(offsetof(hw::AcpiFadt, dsdt)), fadt.dsdt);
            if (fadt.x_firmware_ctrl && in_blob(fadt.x_firmware_ctrl)) put_rel64(off + static_cast<uint32_t>(offsetof(hw::AcpiFadt, x_firmware_ctrl)), fadt.x_firmware_ctrl);
            if (fadt.x_dsdt && in_blob(fadt.x_dsdt)) put_rel64(off + static_cast<uint32_t>(offsetof(hw::AcpiFadt, x_dsdt)), fadt.x_dsdt);
        }
        cksum_table(off, t.len);
    }

    const uint32_t rsdt_off = static_cast<uint32_t>(rsdp.rsdt - min_gpa);
    for (uint32_t i = 0; i < rsdt_count; ++i) {
        const uint32_t field_off = rsdt_off + static_cast<uint32_t>(sizeof(hw::AcpiHeader)) + i * 4u;
        uint32_t entry_gpa = 0;
        memcpy(&entry_gpa, tables.data() + field_off, 4u);
        if (in_blob(entry_gpa)) put_rel32(field_off, entry_gpa);
    }
    cksum_table(rsdt_off, rsdt_h.length);

    if (has_xsdt) {
        const uint32_t xsdt_off = static_cast<uint32_t>(rsdp.xsdt - min_gpa);
        const uint32_t xsdt_count = (xsdt_h.length - static_cast<uint32_t>(sizeof(hw::AcpiHeader))) / 8u;
        for (uint32_t i = 0; i < xsdt_count; ++i) {
            const uint32_t field_off = xsdt_off + static_cast<uint32_t>(sizeof(hw::AcpiHeader)) + i * 8u;
            uint64_t entry_gpa = 0;
            memcpy(&entry_gpa, tables.data() + field_off, 8u);
            if (in_blob(entry_gpa)) put_rel64(field_off, entry_gpa);
        }
        cksum_table(xsdt_off, xsdt_h.length);
    }

    hw::AcpiRsdp rsdp_blob = rsdp;
    rsdp_blob.rsdt = rsdt_off;
    rsdp_blob.checksum = 0;
    emit_pointer(loader, kAcpiRsdpFile, kAcpiTablesFile, static_cast<uint32_t>(offsetof(hw::AcpiRsdp, rsdt)), 4u);
    emit_checksum(loader, kAcpiRsdpFile, static_cast<uint32_t>(offsetof(hw::AcpiRsdp, checksum)), 0u, static_cast<uint32_t>(offsetof(hw::AcpiRsdp, length)));
    if (has_xsdt) {
        rsdp_blob.xsdt = rsdp.xsdt - min_gpa;
        rsdp_blob.checksum_all = 0;
        emit_pointer(loader, kAcpiRsdpFile, kAcpiTablesFile, static_cast<uint32_t>(offsetof(hw::AcpiRsdp, xsdt)), 8u);
        emit_checksum(loader, kAcpiRsdpFile, static_cast<uint32_t>(offsetof(hw::AcpiRsdp, checksum_all)), 0u, static_cast<uint32_t>(sizeof(hw::AcpiRsdp)));
    }

    add_file(kAcpiTablesFile, tables.data(), tables.size());
    add_file(kAcpiRsdpFile, &rsdp_blob, sizeof(rsdp_blob));
    add_file(kTableLoaderFile, loader.data(), loader.size() * sizeof(LoaderEntry));
    return true;
}

void FwCfg::add_smbios() {
    std::vector<uint8_t> tables;
    uint16_t max_struct = 0;
    uint16_t num_structs = 0;
    auto push_str = [&](const char* s) {
        tables.insert(tables.end(), reinterpret_cast<const uint8_t*>(s), reinterpret_cast<const uint8_t*>(s) + strlen(s) + 1u);
    };
    auto finish_struct = [&](size_t start) {
        const size_t len = tables.size() - start;
        if (len > max_struct) max_struct = static_cast<uint16_t>(len);
        ++num_structs;
    };

    // Type 0: BIOS Information (24-byte formatted section + 3 strings)
    {
        const size_t start = tables.size();
        const uint8_t hdr[24] = {
            0x00, 24, 0x00, 0x00,             // type 0, length 24, handle 0x0000
            1, 2, 0x00, 0xE8, 3, 0,           // vendor=1, version=2, start=0xE800, date=3, rom=0
            0x08, 0, 0, 0, 0, 0, 0, 0,        // BIOS characteristics not supported
            0x00, 0x18,                       // ext1=0, ext2=UEFI|VM
            0xFF, 0xFF, 0xFF, 0xFF,           // BIOS/EC firmware revisions unknown
        };
        tables.insert(tables.end(), hdr, hdr + sizeof(hdr));
        push_str("vrtl");
        push_str("1.0");
        push_str("01/01/2026");
        tables.push_back(0);
        finish_struct(start);
    }

    // Type 1: System Information (27-byte formatted section + 3 strings)
    {
        const size_t start = tables.size();
        const uint8_t hdr[27] = {
            0x01, 27, 0x00, 0x01,             // type 1, length 27, handle 0x0100
            1, 2, 3, 0,                       // manufacturer=1, product=2, version=3, serial=0
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // UUID
            0x06, 0, 0,                       // wake-up=Power Switch, SKU=0, family=0
        };
        tables.insert(tables.end(), hdr, hdr + sizeof(hdr));
        push_str("krnl");
        push_str("vrtl");
        push_str("1.0");
        tables.push_back(0);
        finish_struct(start);
    }

    // Type 127: End-of-Table
    {
        const size_t start = tables.size();
        const uint8_t hdr[6] = {127, 4, 0x00, 0x7F, 0, 0};
        tables.insert(tables.end(), hdr, hdr + sizeof(hdr));
        finish_struct(start);
    }

    SmbiosEntry21 ep{};
    memcpy(ep.anchor, "_SM_", 4);
    ep.length = sizeof(ep);
    ep.major = 2;
    ep.minor = 8;
    ep.max_struct_size = max_struct;
    memcpy(ep.inter_anchor, "_DMI_", 5);
    ep.table_length = static_cast<uint16_t>(tables.size());
    ep.num_structs = num_structs;
    ep.bcd_rev = 0x28;
    const auto* ep_bytes = reinterpret_cast<const uint8_t*>(&ep);
    ep.inter_checksum = byte_checksum(ep_bytes + offsetof(SmbiosEntry21, inter_anchor), sizeof(ep) - offsetof(SmbiosEntry21, inter_anchor));
    ep.checksum = byte_checksum(ep_bytes, sizeof(ep));

    add_file("etc/smbios/smbios-anchor", &ep, sizeof(ep));
    add_file("etc/smbios/smbios-tables", tables.data(), tables.size());
}

void FwCfg::rebuild_dir() {
    _dir.resize(4u + _files.size() * sizeof(FwCfgFileEnt));
    const uint32_t count_be = abi::cpu_to_be32(static_cast<uint32_t>(_files.size()));
    memcpy(_dir.data(), &count_be, 4);
    for (size_t i = 0; i < _files.size(); ++i) {
        FwCfgFileEnt ent{};
        ent.size_be = abi::cpu_to_be32(static_cast<uint32_t>(_files[i].data.size()));
        ent.select_be = abi::cpu_to_be16(_files[i].selector);
        const size_t n = _files[i].name.size() < 55u ? _files[i].name.size() : 55u;
        memcpy(ent.name, _files[i].name.data(), n);
        memcpy(_dir.data() + 4u + i * sizeof(FwCfgFileEnt), &ent, sizeof(ent));
    }
}

const std::vector<uint8_t>* FwCfg::find(uint16_t sel) const {
    if (sel == kSelFileDir) return &_dir;
    for (const File& f : _files)
        if (f.selector == sel) return &f.data;
    return nullptr;
}

void FwCfg::do_dma(Vm& vm, uint64_t* dma_gpa, uint64_t* dma_len) {
    const uint64_t dma_addr = _dma_addr;
    _dma_addr = 0;
    if (vm.has_shown() && vm.is_readonly_shown(dma_addr, sizeof(FwCfgDmaAccess))) return;
    uint8_t* const hdr_p = vm.at(dma_addr, sizeof(FwCfgDmaAccess));
    if (!hdr_p) return;
    FwCfgDmaAccess acc{};
    memcpy(&acc, hdr_p, sizeof(acc));
    const uint32_t ctrl = abi::be32_to_cpu(acc.control_be);
    const uint32_t len = abi::be32_to_cpu(acc.length_be);
    const uint64_t gpa = abi::be64_to_cpu(acc.address_be);
    if (ctrl & kDmaSelect) _sel = static_cast<uint16_t>(ctrl >> 16), _offset = 0;

    constexpr uint32_t kMaxDmaLen = 16u << 20; // cap synchronous DMA to 16 MiB
    uint32_t status = 0;
    if (ctrl & kDmaWrite) {
        status = kDmaError; // read-only config items
    } else if (ctrl & kDmaRead) {
        const bool ro_dst = len != 0u && vm.has_shown() && vm.is_readonly_shown(gpa, len);
        uint8_t* const dst = (len && len <= kMaxDmaLen && !ro_dst) ? vm.at(gpa, len) : nullptr;
        if (len && !dst) status = kDmaError;
        else if (len) {
            const uint8_t* src = nullptr;
            size_t avail = 0;
            uint8_t tmp[8]{};
            if (_sel == kSelSignature) src = reinterpret_cast<const uint8_t*>("QEMU"), avail = 4;
            else if (_sel == kSelId) { const uint32_t id = 3u; memcpy(tmp, &id, 4); src = tmp, avail = 4; }
            else if (_sel == kSelRamSize) { memcpy(tmp, &_ram_size, 8); src = tmp, avail = 8; }
            else if (_sel == kSelNbCpus || _sel == kSelMaxCpus) { memcpy(tmp, &_cpus, 2); src = tmp, avail = 2; }
            else if (const auto* f = find(_sel)) src = f->data(), avail = f->size();
            const uint64_t rem = (src && _offset < avail) ? (avail - _offset) : 0ull;
            const uint32_t copy = rem < len ? static_cast<uint32_t>(rem) : len;
            if (copy) {
                memcpy(dst, src + static_cast<size_t>(_offset), copy);
                _offset += copy;
            }
            if (copy < len) memset(dst + copy, 0, len - copy);
            if (dma_gpa) *dma_gpa = gpa;
            if (dma_len) *dma_len = len;
        }
    } else if (ctrl & kDmaSkip) {
        _offset = len > ~uint64_t{0} - _offset ? ~uint64_t{0} : (_offset + len);
    }
    const uint32_t done_be = abi::cpu_to_be32(status);
    memcpy(hdr_p, &done_be, 4);
}

bool FwCfg::io(uint16_t port, bool in, uint32_t size, uint32_t& v, Vm& vm, uint64_t* dma_gpa, uint64_t* dma_len) {
    if (port == kPortSel) {
        if (!in) _sel = static_cast<uint16_t>(v), _offset = 0;
        else v = 0;
        return true;
    }
    if (port == kPortData) {
        if (in) {
            const uint8_t* src = nullptr;
            size_t avail = 0;
            uint8_t tmp[8]{};
            if (_sel == kSelSignature) src = reinterpret_cast<const uint8_t*>("QEMU"), avail = 4;
            else if (_sel == kSelId) { const uint32_t id = 3u; memcpy(tmp, &id, 4); src = tmp, avail = 4; }
            else if (_sel == kSelRamSize) { memcpy(tmp, &_ram_size, 8); src = tmp, avail = 8; }
            else if (_sel == kSelNbCpus || _sel == kSelMaxCpus) { memcpy(tmp, &_cpus, 2); src = tmp, avail = 2; }
            else if (const auto* f = find(_sel)) src = f->data(), avail = f->size();
            v = (src && _offset < avail) ? src[_offset++] : 0u;
        }
        return true;
    }
    if (port == kPortDmaHi && size == 4) {
        if (in) v = abi::cpu_to_be32(0x51454D55u); // "QEMU" BE signature read
        else _dma_addr = (static_cast<uint64_t>(abi::be32_to_cpu(v)) << 32) | (_dma_addr & 0xFFFFFFFFull);
        return true;
    }
    if (port == kPortDmaLo && size == 4) {
        if (in) v = abi::cpu_to_be32(0x20434647u); // " CFG" BE signature read
        else {
            _dma_addr = (_dma_addr & ~0xFFFFFFFFull) | abi::be32_to_cpu(v);
            do_dma(vm, dma_gpa, dma_len);
        }
        return true;
    }
    return false;
}

} // namespace vrtl
