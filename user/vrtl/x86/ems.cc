// vrtl: expanded memory for DOS programs by the Lotus/Intel/Microsoft specification 4.0 + VCPI 1.0
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "ems.h"

#include "bios_data.h"
#include "dos.h"
#include "hw/x86_regs.h"
#include "machine.h"

#include "abi/endian.h"
#include "libc/string.h"

namespace vrtl {

using namespace hw;

static void set16(uint64_t& r, uint32_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); }
static uint32_t low16(uint64_t r) { return static_cast<uint16_t>(r); }

static uint64_t make_gdt_desc(uint32_t base, uint32_t limit, uint16_t attr) {
    return (limit & 0xFFFFu) | (static_cast<uint64_t>(base & 0xFFFFFFu) << 16) | (static_cast<uint64_t>(attr & 0xFFu) << 40) |
           (static_cast<uint64_t>((limit >> 16) & 0x0Fu) << 48) | (static_cast<uint64_t>((attr >> 8) & 0x0Fu) << 52) | (static_cast<uint64_t>(base >> 24) << 56);
}

void Ems::install(uint32_t mib) {
    if (mib > kMostMib) mib = kMostMib;
    _total = mib * (1024u * 1024u / kPage);
    if (!_total) return;
    _page_owned.assign(_total, 0);
    for (uint32_t i = _total; i; --i) _free.push_back(static_cast<uint16_t>(i - 1u));
    _handles[0].used = true;
    // The header of a device driver: its name, then a jump to the BIOS's stub of the vector
    constexpr uint16_t kHeader = kRom + kRomEms / 16u, kName = 0x0A, kEntry = 0x12;
    _vm.copy_to(linear(kHeader, kName), kDevice, kNameBytes);
    const uint16_t stub = kVector * kStub;
    const uint8_t jump[] = {0xEA, static_cast<uint8_t>(stub), static_cast<uint8_t>(stub >> 8), static_cast<uint8_t>(kRom & 0xFFu), kRom >> 8};
    _vm.put(linear(kHeader, kEntry), jump);
    const uint16_t vector[2] = {kEntry, kHeader};
    _vm.put(kVector * 4u, vector);
    // VCPI protected-mode entry stub: OUT kFirmwarePort, AL; RETF; NOP
    const uint8_t vcpi_stub[kVcpiEntryBytes] = {0xE6, kFirmwarePort, 0xCB, 0x90};
    _vm.put(linear(kRom, kVcpiEntry), vcpi_stub);
    const uint8_t back[kReturnBytes] = {0xE6, kFirmwarePort, 0xCA, 0x02, 0x00}; // OUT; RETF 2
    _vm.put(linear(kRom, kReturn), back);
}

void Ems::call(abi::x86::VmRegs& regs) {
    const uint8_t status = carry_out(regs);
    regs.rax = (regs.rax & ~0xFF00ull) | static_cast<uint32_t>(status) << 8;
}

uint8_t Ems::carry_out(abi::x86::VmRegs& g) {
    const uint8_t function = static_cast<uint8_t>(g.rax >> 8), sub = static_cast<uint8_t>(g.rax);
    if (function == 0xDE) return vcpi(g);
    Handle* const h = handle(g.rdx);
    switch (function) {
    case 0x40: return kOk;
    case 0x41: return set16(g.rbx, kFrame), kOk;
    case 0x42: return set16(g.rbx, static_cast<uint32_t>(_free.size())), set16(g.rdx, _total), kOk;
    case 0x43: return allocate(g, false);
    case 0x44: return h ? map_page(*h, sub, static_cast<uint16_t>(g.rbx)) : kBadHandle;
    case 0x45: return h ? release(*h) : kBadHandle;
    case 0x46: return g.rax = (g.rax & ~0xFFull) | 0x40u, kOk;
    case 0x47:
        if (!h) return kBadHandle;
        if (h->saved) return kAlreadySaved;
        return h->map = _map, h->saved = true, kOk;
    case 0x48:
        if (!h) return kBadHandle;
        if (!h->saved) return kNotSaved;
        return h->saved = false, set(h->map) ? kOk : kBadMap;
    case 0x4B: {
        uint32_t n = 0;
        for (const Handle& o : _handles) n += o.used;
        return set16(g.rbx, n), kOk;
    }
    case 0x4C: return h ? set16(g.rbx, static_cast<uint32_t>(h->pages.size())), kOk : kBadHandle;
    case 0x4D: {
        uint32_t n = 0;
        for (size_t i = 0; i < _handles.size(); ++i) {
            if (!_handles[i].used) continue;
            const uint16_t entry[2] = {static_cast<uint16_t>(i), static_cast<uint16_t>(_handles[i].pages.size())};
            _vm.put(linear(g.es.selector, g.rdi + sizeof(entry) * n++), entry);
        }
        return set16(g.rbx, n), kOk;
    }
    case 0x4E: return page_map(g);
    case 0x4F: return partial_map(g);
    case 0x50: return h ? map_pages(g, *h) : kBadHandle;
    case 0x51: {
        if (!h) return kBadHandle;
        const uint8_t status = resize(*h, low16(g.rbx));
        return set16(g.rbx, static_cast<uint32_t>(h->pages.size())), status;
    }
    case 0x52: // handles do not outlive a warm start
        if (sub == 1) return kNotThere;
        return sub == 0 || sub == 2 ? g.rax &= ~0xFFull, kOk : kBadSubfunction;
    case 0x53:
    case 0x54: return names(g);
    case 0x55:
    case 0x56: return h || sub == 2 ? transfer(g, h ? *h : _handles[0], function == 0x56) : kBadHandle;
    case 0x57: return move(g);
    case 0x58:
        if (sub > 1) return kBadSubfunction;
        for (uint16_t i = 0; i < kWindows && sub == 0; ++i) {
            const uint16_t entry[2] = {static_cast<uint16_t>(kFrame + i * (kPage / 16u)), i};
            _vm.put(linear(g.es.selector, g.rdi + i * sizeof(entry)), entry);
        }
        return set16(g.rcx, kWindows), kOk;
    case 0x59:
        if (sub == 1) return set16(g.rbx, static_cast<uint32_t>(_free.size())), set16(g.rdx, _total), kOk;
        if (sub == 0) {
            const uint16_t hardware[5] = {kPage / 16u, 0, sizeof(Map), 0, 0};
            return _vm.put(linear(g.es.selector, g.rdi), hardware), kOk;
        }
        return kBadSubfunction;
    case 0x5A: return sub < 2 ? allocate(g, true) : kBadSubfunction;
    case 0x5B:
    case 0x5D: return kDenied; // for operating systems
    case 0x5C: return kOk;     // before a warm start
    default: return kBadFunction;
    }
}

// --- VCPI 1.0 (INT 67h AH=DEh) ---

uint32_t Ems::vcpi_free_pages() const {
    if (_high) return static_cast<uint32_t>(_high->free_bytes() / kVcpiPage);
    const uint64_t end = _vm.ram_low_size();
    const uint64_t avail = end > _vcpi_bump ? (end - _vcpi_bump) / kVcpiPage : 0;
    return static_cast<uint32_t>(avail + _vcpi_free_pool.size());
}

bool Ems::vcpi_alloc_page(uint32_t& addr) {
    if (_high) {
        addr = _high->allocate(kVcpiPage, HighMemory::kXms);
        if (!addr) return false;
        _vcpi_pages.push_back(addr);
        return true;
    }
    if (!_vcpi_free_pool.empty()) {
        addr = _vcpi_free_pool.back();
        _vcpi_free_pool.pop_back();
        _vcpi_pages.push_back(addr);
        return true;
    }
    const uint64_t end = _vm.ram_low_size();
    if (_vcpi_bump + kVcpiPage > end) return false;
    addr = _vcpi_bump;
    _vcpi_bump += kVcpiPage;
    _vcpi_pages.push_back(addr);
    return true;
}

bool Ems::vcpi_free_page(uint32_t addr) {
    for (size_t i = 0; i < _vcpi_pages.size(); ++i) {
        if (_vcpi_pages[i] != addr) continue;
        _vcpi_pages[i] = _vcpi_pages.back();
        _vcpi_pages.pop_back();
        if (_high) return _high->free(addr);
        _vcpi_free_pool.push_back(addr);
        return true;
    }
    return false;
}

abi::x86::VmSeg Ems::decode_descriptor(uint64_t table_base, uint32_t table_limit, uint16_t sel) const {
    abi::x86::VmSeg seg{};
    seg.selector = sel;
    const uint32_t off = sel & ~7u;
    if (!off || off + 7u > table_limit) return seg;
    const uint64_t d = _vm.get<uint64_t>(table_base + off);
    const uint32_t base = static_cast<uint32_t>(((d >> 16) & 0xFFFFFFu) | ((d >> 32) & 0xFF000000u));
    uint32_t limit = static_cast<uint32_t>((d & 0xFFFFu) | ((d >> 32) & 0xF0000u));
    const uint16_t attrib = static_cast<uint16_t>(((d >> 40) & 0xFFu) | ((d >> 44) & 0xF00u));
    if (attrib & 0x800u) limit = (limit << 12) | 0xFFFu; // G=1 (4K granularity)
    seg.attrib = attrib;
    seg.limit = limit;
    seg.base = base;
    return seg;
}

uint8_t Ems::vcpi(abi::x86::VmRegs& g) {
    const uint8_t sub = static_cast<uint8_t>(g.rax);
    switch (sub) {
    case 0x00: // Presence Detection: AH=0, BH=1, BL=0
        set16(g.rbx, 0x0100u);
        return kOk;
    case 0x01: { // Get Protected Mode Interface
        const uint8_t vcpi_stub[kVcpiEntryBytes] = {0xE6, kFirmwarePort, 0xCB, 0x90};
        _vm.put(linear(kRom, kVcpiEntry), vcpi_stub);
        // Fill 256 identity-mapped 4K PTEs (1 MiB) at ES:DI
        const uint32_t pt = linear(g.es.selector, g.rdi);
        for (uint32_t i = 0; i < 256u; ++i) _vm.put(pt + i * 4u, (i << 12) | 0x007u);
        set16(g.rdi, low16(g.rdi) + 256u * 4u);
        // Fill 3 GDT descriptors at DS:SI (server 32-bit ROM code + 2 flat 32-bit data)
        const uint64_t gdt[3] = {
            make_gdt_desc(static_cast<uint32_t>(kRom) << 4, 0xFFFFu, 0x049Au),
            make_gdt_desc(0, 0xFFFFFu, 0x0C92u),
            make_gdt_desc(0, 0xFFFFFu, 0x0C92u),
        };
        _vm.put(linear(g.ds.selector, g.rsi), gdt);
        g.rbx = kVcpiEntry;
        return kOk;
    }
    case 0x02: { // Get Maximum Physical Memory Address
        const uint64_t ram = _vm.ram_low_size();
        const uint64_t top = ram >= kVcpiPage ? ((ram - kVcpiPage) & ~uint64_t{kVcpiPage - 1u}) : 0u;
        g.rdx = top > 0xFFFFF000ull ? 0xFFFFF000u : static_cast<uint32_t>(top);
        return kOk;
    }
    case 0x03: // Get Number of Free 4K Pages
        g.rdx = vcpi_free_pages();
        return kOk;
    case 0x04: { // Allocate 4K Page
        uint32_t addr = 0;
        if (!vcpi_alloc_page(addr)) return kNotFree;
        g.rdx = addr;
        return kOk;
    }
    case 0x05: // Free 4K Page
        return vcpi_free_page(static_cast<uint32_t>(g.rdx)) ? kOk : kBadPage;
    case 0x06: { // Get Physical Address of Page in First Megabyte
        const uint32_t page = low16(g.rcx);
        if (page >= 256u) return kBadWindow;
        g.rdx = page << 12;
        return kOk;
    }
    case 0x07: // Read CR0
        g.rbx = static_cast<uint32_t>(g.cr0);
        return kOk;
    case 0x08: // Read DR0..DR7
        return _vm.copy_to(linear(g.es.selector, g.rdi), _vcpi_dr, sizeof(_vcpi_dr)) ? kOk : kTooFar;
    case 0x09: // Write DR0..DR7
        return _vm.copy_from(_vcpi_dr, linear(g.es.selector, g.rdi), sizeof(_vcpi_dr)) ? kOk : kTooFar;
    case 0x0A: // Get 8259A Interrupt Vector Mappings
        set16(g.rbx, _pic_master);
        set16(g.rcx, _pic_slave);
        return kOk;
    case 0x0B: // Set 8259A Interrupt Vector Mappings
        _pic_master = static_cast<uint16_t>(low16(g.rbx));
        _pic_slave = static_cast<uint16_t>(low16(g.rcx));
        return kOk;
    case 0x0C: { // Switch V86 <-> Protected Mode
        auto vcpi_translate = [&](uint32_t la, uint64_t& gpa) -> bool {
            if (!(g.cr0 & kCr0Pg)) { gpa = la; return true; }
            const uint32_t pde = _vm.get<uint32_t>((g.cr3 & 0xFFFFF000u) + ((la >> 22) * 4u));
            if (!(pde & 1u)) return false;
            if ((pde & 0x80u) && (g.cr4 & kCr4Pse)) {
                gpa = (pde & 0xFFC00000u) | (la & 0x3FFFFFu);
                return true;
            }
            const uint32_t pte = _vm.get<uint32_t>((pde & 0xFFFFF000u) + (((la >> 12) & 0x3FFu) * 4u));
            if (!(pte & 1u)) return false;
            gpa = (pte & 0xFFFFF000u) | (la & 0xFFFu);
            return true;
        };
        auto vcpi_copy_from = [&](void* dst, uint32_t la, size_t n) -> bool {
            auto* out = static_cast<uint8_t*>(dst);
            while (n) {
                uint64_t gpa = 0;
                if (!vcpi_translate(la, gpa)) return false;
                const size_t chunk = std::min<size_t>(n, 4096u - (la & 0xFFFu));
                if (!_vm.copy_from(out, gpa, chunk)) return false;
                out += chunk;
                la += static_cast<uint32_t>(chunk);
                n -= chunk;
            }
            return true;
        };
        auto vcpi_decode_desc = [&](uint32_t table_base, uint32_t table_limit, uint16_t sel) -> abi::x86::VmSeg {
            abi::x86::VmSeg seg{};
            seg.selector = sel;
            const uint32_t off = sel & ~7u;
            if (!off || off + 7u > table_limit) return seg;
            abi::Le<uint64_t> desc{};
            if (!vcpi_copy_from(&desc, table_base + off, 8u)) return seg;
            const uint64_t d = desc;
            const uint32_t base = static_cast<uint32_t>(((d >> 16) & 0xFFFFFFu) | ((d >> 32) & 0xFF000000u));
            uint32_t limit = static_cast<uint32_t>((d & 0xFFFFu) | ((d >> 32) & 0xF0000u));
            const uint16_t attrib = static_cast<uint16_t>(((d >> 40) & 0xFFu) | ((d >> 44) & 0xF00u));
            if (attrib & 0x800u) limit = (limit << 12) | 0xFFFu;
            seg.attrib = attrib;
            seg.limit = limit;
            seg.base = base;
            return seg;
        };
        if (g.cr0 & kCr0Pe) {
            // PM -> V86/Real Mode switch: skip 8-byte 32-bit CALL FAR return address on stack before frame[9]
            const uint32_t sp = static_cast<uint32_t>(g.ss.base + static_cast<uint32_t>(g.rsp) + 8u);
            abi::Le<uint32_t> frame[9]{};
            if (!vcpi_copy_from(frame, sp, sizeof(frame))) return kTooFar;
            g.cr0 &= ~(kCr0Pe | kCr0Pg);
            auto real_seg = [](uint16_t sel, uint16_t attr) -> abi::x86::VmSeg {
                return {sel, attr, 0xFFFFu, static_cast<uint64_t>(sel) << 4};
            };
            g.rip = frame[0] & 0xFFFFu;
            g.cs = real_seg(static_cast<uint16_t>(frame[1]), kSegCode16);
            g.rflags = (frame[2] & ~kEflagsVm) | kEflagsFixed;
            g.rsp = frame[3] & 0xFFFFu;
            g.ss = real_seg(static_cast<uint16_t>(frame[4]), kSegData16);
            g.es = real_seg(static_cast<uint16_t>(frame[5]), kSegData16);
            g.ds = real_seg(static_cast<uint16_t>(frame[6]), kSegData16);
            g.fs = real_seg(static_cast<uint16_t>(frame[7]), kSegData16);
            g.gs = real_seg(static_cast<uint16_t>(frame[8]), kSegData16);
            return kOk;
        }
        // V86/Real -> Protected Mode switch using linear struct at ESI
        struct [[gnu::packed]] VcpiSwitch {
            abi::Le<uint32_t> cr3;
            abi::Le<uint32_t> gdtr_ptr;
            abi::Le<uint32_t> idtr_ptr;
            abi::Le<uint16_t> ldtr;
            abi::Le<uint16_t> tr;
            abi::Le<uint32_t> eip;
            abi::Le<uint16_t> cs;
        };
        struct [[gnu::packed]] DescTable {
            abi::Le<uint16_t> limit;
            abi::Le<uint32_t> base;
        };
        const uint32_t sw_addr = static_cast<uint32_t>(g.rsi);
        if (!_vm.at(sw_addr, sizeof(VcpiSwitch))) return kTooFar;
        const VcpiSwitch sw = _vm.get<VcpiSwitch>(sw_addr);
        const uint64_t saved_cr0 = g.cr0, saved_cr3 = g.cr3;
        g.cr3 = sw.cr3;
        g.cr0 |= kCr0Pe | kCr0Pg;
        DescTable gdtr{}, idtr{};
        if (!vcpi_copy_from(&gdtr, sw.gdtr_ptr, sizeof(gdtr)) || !vcpi_copy_from(&idtr, sw.idtr_ptr, sizeof(idtr))) {
            g.cr0 = saved_cr0, g.cr3 = saved_cr3;
            return kTooFar;
        }
        const abi::x86::VmSeg ldtr_seg = vcpi_decode_desc(gdtr.base, gdtr.limit, sw.ldtr);
        abi::x86::VmSeg tr_seg = vcpi_decode_desc(gdtr.base, gdtr.limit, sw.tr);
        if ((tr_seg.attrib & 0x0Fu) == 0x09u) tr_seg.attrib = static_cast<uint16_t>((tr_seg.attrib & ~0x0Fu) | 0x0Bu); // mark 32-bit TSS busy
        const abi::x86::VmSeg cs_seg = (sw.cs & 4u)
            ? vcpi_decode_desc(static_cast<uint32_t>(ldtr_seg.base), ldtr_seg.limit, sw.cs)
            : vcpi_decode_desc(gdtr.base, gdtr.limit, sw.cs);
        if ((cs_seg.attrib & 0x98u) != 0x98u) { // must be present executable code segment
            g.cr0 = saved_cr0, g.cr3 = saved_cr3;
            return kBadMap;
        }
        g.gdtr = {0, 0, gdtr.limit, gdtr.base};
        g.idtr = {0, 0, idtr.limit, idtr.base};
        g.ldtr = ldtr_seg;
        g.tr = tr_seg;
        g.cs = cs_seg;
        g.rip = sw.eip;
        g.rflags &= ~(kEflagsVm | kEflagsIf);
        return kOk;
    }
    default: return kBadSubfunction;
    }
}

// --- Handles ---

uint8_t Ems::allocate(abi::x86::VmRegs& g, bool none_too) {
    constexpr size_t kMost = 255;
    const uint32_t pages = low16(g.rbx);
    if (!pages && !none_too) return kNoPages;
    size_t n = 1;
    while (n < _handles.size() && _handles[n].used) ++n;
    if (n == kMost) return kNoHandles;
    if (n == _handles.size()) _handles.emplace_back();
    Handle& h = _handles[n];
    h = {};
    const uint8_t status = resize(h, pages);
    if (status != kOk) return status;
    h.used = true;
    return set16(g.rdx, static_cast<uint32_t>(n)), kOk;
}

uint8_t Ems::resize(Handle& h, uint32_t pages) {
    if (pages > _total) return kTooMany;
    if (pages > h.pages.size() + _free.size()) return kNotFree;
    if (pages && !_memory.host && !_vm.create_memory(uint64_t{_total} * kPage, _memory)) return kNotFree;
    Map map = _map;
    while (h.pages.size() > pages) {
        const uint16_t freed = h.pages.back();
        for (auto& p : map.pages)
            if (p == freed) p = kNone;
        _page_owned[freed] = 0;
        _free.push_back(freed), h.pages.pop_back();
    }
    while (h.pages.size() < pages) {
        const uint16_t alloc = _free.back();
        _free.pop_back();
        _page_owned[alloc] = 1;
        h.pages.push_back(alloc);
    }
    return set(map) ? kOk : kBadMap;
}

uint8_t Ems::release(Handle& h) {
    if (h.saved) return kSaved;
    const uint8_t status = resize(h, 0);
    h.used = &h == &_handles[0];
    return status;
}

uint8_t Ems::names(abi::x86::VmRegs& g) {
    const uint8_t function = static_cast<uint8_t>(g.rax >> 8), sub = static_cast<uint8_t>(g.rax);
    const uint32_t from = linear(g.ds.selector, g.rsi), to = linear(g.es.selector, g.rdi);
    struct Name {
        char text[kNameBytes];
    };
    const auto find = [this](const Name& name) -> size_t {
        for (size_t i = 0; i < _handles.size(); ++i)
            if (_handles[i].used && !memcmp(_handles[i].name, name.text, kNameBytes)) return i;
        return _handles.size();
    };
    const Name name = _vm.get<Name>(from), nothing{};
    if (function == 0x53) {
        Handle* const h = handle(g.rdx);
        if (!h) return kBadHandle;
        if (sub == 0) return _vm.copy_to(to, h->name, kNameBytes) ? kOk : kTooFar;
        if (sub != 1) return kBadSubfunction;
        if (memcmp(name.text, nothing.text, kNameBytes) != 0 && find(name) < _handles.size()) return kNameExists;
        return memcpy(h->name, name.text, kNameBytes), kOk;
    }
    if (sub == 1) {
        const size_t i = find(name);
        return i < _handles.size() ? set16(g.rdx, static_cast<uint32_t>(i)), kOk : kNoName;
    }
    if (sub == 2) return set16(g.rbx, 255u), kOk;
    if (sub) return kBadSubfunction;
    uint32_t n = 0;
    for (size_t i = 0; i < _handles.size(); ++i) {
        if (!_handles[i].used) continue;
        const uint32_t at = to + (kNameBytes + 2u) * n++;
        _vm.put(at, static_cast<uint16_t>(i));
        _vm.put(at + 2u, _handles[i].name);
    }
    return g.rax = (g.rax & ~0xFFull) | n, kOk;
}

// --- Mapping ---

bool Ems::set(const Map& map) {
    for (uint32_t i = 0; i < kWindows; ++i) {
        const uint16_t page = map.pages[i];
        if (page != kNone && (!_memory.host || page >= _total || !_page_owned[page])) return false;
    }
    for (uint32_t i = 0; i < kWindows; ++i) {
        const uint16_t page = map.pages[i];
        if (page == _map.pages[i]) continue;
        const uint64_t at = linear(kFrame, 0) + uint64_t{i} * kPage;
        if (!(page == kNone ? _vm.map(at, kPage, true) : _vm.show(at, kPage, _memory, uint64_t{page} * kPage))) return false;
        _map.pages[i] = page;
        note_dirty(at, kPage);
    }
    return true;
}

uint8_t Ems::map_page(Handle& h, uint32_t window, uint16_t page) {
    if (window >= kWindows) return kBadWindow;
    if (page != kNone && page >= h.pages.size()) return kBadPage;
    Map map = _map;
    map.pages[window] = page == kNone ? kNone : h.pages[page];
    return set(map) ? kOk : kBadMap;
}

uint8_t Ems::map_pages(abi::x86::VmRegs& g, Handle& h) {
    const uint8_t sub = static_cast<uint8_t>(g.rax);
    if (sub > 1) return kBadSubfunction;
    Map map = _map;
    const uint8_t status = read_list(map, h, linear(g.ds.selector, g.rsi), low16(g.rcx), sub == 1);
    return status != kOk ? status : set(map) ? kOk : kBadMap;
}

uint8_t Ems::read_list(Map& map, const Handle& h, uint32_t from, uint32_t count, bool segments) {
    for (uint32_t i = 0; i < count; ++i) {
        struct Entry {
            abi::Le<uint16_t> page, window;
        };
        const Entry e = _vm.get<Entry>(from + i * sizeof(Entry));
        const uint32_t window = segments ? window_at(e.window) : uint32_t{e.window};
        if (window >= kWindows) return kBadWindow;
        if (e.page != kNone && e.page >= h.pages.size()) return kBadPage;
        map.pages[window] = e.page == kNone ? kNone : h.pages[e.page];
    }
    return kOk;
}

// Functions 55h and 56h: maps pages and goes on at an address. A routine that is called returns over kReturn, with the windows for
// after it on the stack.
uint8_t Ems::transfer(abi::x86::VmRegs& g, Handle& h, bool call) {
    struct [[gnu::packed]] List {
        uint8_t count;
        abi::Le<uint32_t> at;
    };
    struct [[gnu::packed]] Request {
        abi::Le<uint32_t> target;
        List pages, after;
    };
    struct Frame { // the target and the flags for IRET, then for the routine's RETF
        abi::Le<uint32_t> target;
        abi::Le<uint16_t> flags, ip, cs;
        Map after;
    };
    const uint8_t sub = static_cast<uint8_t>(g.rax);
    if (call && sub == 2) return set16(g.rbx, sizeof(Frame) + 6u), kOk;
    if (sub > 1) return kBadSubfunction;
    const Request q = _vm.get<Request>(linear(g.ds.selector, g.rsi));
    const auto list = [&](Map& map, const List& l) {
        return l.count > kWindows ? static_cast<uint8_t>(kBadMaps) : read_list(map, h, linear(static_cast<uint16_t>(l.at >> 16), static_cast<uint16_t>(l.at)), l.count, sub == 1);
    };
    Map map = _map;
    Frame f{q.target, 0, static_cast<uint16_t>(kReturn), kRom, {}};
    f.after.fill(kKept);
    uint8_t status = list(map, q.pages);
    if (status == kOk && call) status = list(f.after, q.after);
    if (status != kOk) return status;
    if (!set(map)) return kBadMap;
    const uint32_t sp = low16(g.rsp);
    if (!call) return _vm.put(linear(g.ss.selector, sp), q.target), kOk;
    f.flags = _vm.get<uint16_t>(linear(g.ss.selector, sp + 4u));
    set16(g.rsp, sp - sizeof(f));
    return _vm.put(linear(g.ss.selector, low16(g.rsp)), f), kOk;
}

void Ems::returned(abi::x86::VmRegs& g) {
    const Map after = _vm.get<Map>(linear(g.ss.selector, low16(g.rsp)));
    set16(g.rsp, low16(g.rsp) + sizeof(after));
    Map map = _map;
    for (uint32_t i = 0; i < kWindows; ++i)
        if (after.pages[i] != kKept) map.pages[i] = after.pages[i];
    g.rax = (g.rax & ~0xFF00ull) | static_cast<uint32_t>(set(map) ? kOk : kBadMap) << 8;
}

uint8_t Ems::page_map(abi::x86::VmRegs& g) {
    const uint8_t sub = static_cast<uint8_t>(g.rax);
    if (sub == 3) return g.rax = (g.rax & ~0xFFull) | sizeof(Map), kOk;
    if (sub > 3) return kBadSubfunction;
    const Map wanted = _vm.get<Map>(linear(g.ds.selector, g.rsi));
    if (sub != 1) _vm.put(linear(g.es.selector, g.rdi), _map);
    return sub == 0 || set(wanted) ? kOk : kBadMap;
}

// Some windows: their number, then the window and page of each
uint8_t Ems::partial_map(abi::x86::VmRegs& g) {
    const uint8_t sub = static_cast<uint8_t>(g.rax);
    const uint32_t from = linear(g.ds.selector, g.rsi), to = linear(g.es.selector, g.rdi);
    if (sub > 2) return kBadSubfunction;
    if (sub == 2) return low16(g.rbx) <= kWindows ? g.rax = (g.rax & ~0xFFull) | (2u + low16(g.rbx) * 4u), kOk : kBadWindow;
    const uint16_t count = _vm.get<uint16_t>(from);
    if (count > kWindows) return kBadMap;
    Map map = _map;
    if (sub == 0) _vm.put(to, count);
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t window = sub ? _vm.get<uint16_t>(from + 2u + i * 4u) : window_at(_vm.get<uint16_t>(from + 2u + i * 2u));
        if (window >= kWindows) return sub ? kBadMap : kBadWindow;
        if (sub) map.pages[window] = _vm.get<uint16_t>(from + 4u + i * 4u);
        else _vm.put(to + 2u + i * 4u, static_cast<uint16_t>(window)), _vm.put(to + 4u + i * 4u, _map.pages[window]);
    }
    return set(map) ? kOk : kBadMap;
}

// --- Copies ---

template <class F> uint8_t Ems::each(const Region& r, uint32_t bytes, F&& f) {
    if (!r.expanded) {
        uint32_t addr = (static_cast<uint32_t>(r.place) << 4) + r.offset;
        if (uint64_t{addr} + bytes > 0x100000ull) return kTooFar;
        while (bytes) {
            const uint32_t chunk = (addr >= linear(kFrame, 0) && addr < linear(kFrame, 0) + kWindows * kPage)
                                       ? std::min<uint32_t>(bytes, kPage - (addr & (kPage - 1u)))
                                       : ((addr < linear(kFrame, 0) && addr + bytes > linear(kFrame, 0))
                                              ? (linear(kFrame, 0) - addr)
                                              : bytes);
            uint8_t* const p = _vm.at(addr, chunk);
            if (!p) return kTooFar;
            f(p, chunk);
            addr += chunk;
            bytes -= chunk;
        }
        return kOk;
    }
    Handle* const h = handle(r.handle);
    if (!h) return kBadHandle;
    if (r.offset >= kPage) return 0x95;
    if (uint64_t{r.place} * kPage + r.offset + bytes > uint64_t{h->pages.size()} * kPage) return kBeyond;
    if (bytes && !_memory.host) return kBeyond;
    uint32_t at = r.offset;
    for (size_t page = r.place; bytes; ++page, at = 0) {
        const uint32_t n = bytes < kPage - at ? bytes : kPage - at;
        f(_memory.host + uint64_t{h->pages[page]} * kPage + at, n);
        bytes -= n;
    }
    return kOk;
}

uint8_t Ems::move(abi::x86::VmRegs& g) {
    struct [[gnu::packed]] Request {
        abi::Le<uint32_t> bytes;
        Region from, to;
    };
    const uint8_t sub = static_cast<uint8_t>(g.rax);
    if (sub > 1) return kBadSubfunction;
    const Request q = _vm.get<Request>(linear(g.ds.selector, g.rsi));
    if (q.from.expanded > 1u || q.to.expanded > 1u) return 0x98;
    if (q.bytes > 1024u * 1024u) return 0x96;
    if (q.bytes == 0) return kOk;
    const uint32_t frame_lo = linear(kFrame, 0), frame_hi = frame_lo + kWindows * kPage;
    auto overlaps_frame = [&](uint32_t addr, uint32_t len) { return addr < frame_hi && addr + len > frame_lo; };
    auto note_ems_dirty = [&](const Region& r) {
        if (!r.expanded) {
            note_dirty(linear(r.place, r.offset), q.bytes);
            return;
        }
        if (r.handle >= _handles.size() || !_handles[r.handle].used) return;
        const Handle& h = _handles[r.handle];
        uint32_t left = q.bytes, at = r.offset, page = r.place;
        while (left && page < h.pages.size()) {
            const uint16_t phys = h.pages[page++];
            for (uint32_t w = 0; w < kWindows; ++w)
                if (_map.pages[w] == phys) note_dirty(linear(kFrame, w * kPage), kPage);
            const uint32_t step = std::min(left, kPage - at);
            left -= step, at = 0;
        }
    };
    // In the planar modes of a VGA the window is no memory.
    const auto planes = [&](const Region& r) { return !r.expanded && _machine && _machine->vga_planes_overlap(linear(r.place, r.offset), q.bytes); };
    // Fast zero-allocation direct memcpy path for non-overlapping Move (sub == 0)
    if (sub == 0 && !planes(q.from) && !planes(q.to) && (q.from.expanded != q.to.expanded || (q.from.expanded && q.from.handle != q.to.handle))) {
        if (!q.from.expanded && q.to.expanded) {
            const uint32_t src_addr = linear(q.from.place, q.from.offset);
            if (src_addr + q.bytes > 0x100000u) return kTooFar;
            if (!overlaps_frame(src_addr, q.bytes)) {
                const uint8_t* src = _vm.at(src_addr, q.bytes);
                if (!src) return kTooFar;
                const uint8_t st = each(q.to, q.bytes, [&src](uint8_t* dst, uint32_t n) { memcpy(dst, src, n), src += n; });
                if (st == kOk) note_ems_dirty(q.to);
                return st;
            }
        }
        if (q.from.expanded && !q.to.expanded) {
            const uint32_t dst_addr = linear(q.to.place, q.to.offset);
            if (dst_addr + q.bytes > 0x100000u) return kTooFar;
            if (!overlaps_frame(dst_addr, q.bytes)) {
                uint8_t* dst = _vm.at(dst_addr, q.bytes);
                if (!dst) return kTooFar;
                const uint8_t st = each(q.from, q.bytes, [&dst](const uint8_t* src, uint32_t n) { memcpy(dst, src, n), dst += n; });
                if (st == kOk) note_dirty(dst_addr, q.bytes);
                return st;
            }
        }
    }
    const auto load = [&](const Region& r, std::vector<uint8_t>& to) {
        if (!planes(r)) return each(r, q.bytes, [&to](const uint8_t* p, uint32_t n) { to.insert(to.end(), p, p + n); });
        const uint32_t addr = linear(r.place, r.offset);
        if (uint64_t{addr} + q.bytes > 0x100000ull) return uint8_t{kTooFar};
        to.resize(q.bytes);
        return _machine->copy_from_guest(addr, to.data(), q.bytes) ? uint8_t{kOk} : uint8_t{kTooFar};
    };
    const auto store = [&](const Region& r, const std::vector<uint8_t>& from) {
        const uint8_t* p = from.data();
        uint8_t st = kOk;
        if (!planes(r)) st = each(r, q.bytes, [&p](uint8_t* to, uint32_t n) { memcpy(to, p, n), p += n; });
        else {
            const uint32_t addr = linear(r.place, r.offset);
            st = uint64_t{addr} + q.bytes <= 0x100000ull && _machine->copy_to_guest(addr, p, q.bytes) ? uint8_t{kOk} : uint8_t{kTooFar};
        }
        if (st == kOk) note_ems_dirty(r);
        return st;
    };
    std::vector<uint8_t> first, second;
    first.reserve(q.bytes);
    uint8_t status = load(q.from, first);
    if (status == kOk && sub == 1) {
        second.reserve(q.bytes);
        status = load(q.to, second);
    }
    if (status == kOk) status = store(q.to, first);
    return status == kOk && sub == 1 ? store(q.from, second) : status;
}

} // namespace vrtl
