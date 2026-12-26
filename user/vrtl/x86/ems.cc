// vrtl: expanded memory for DOS programs by the Lotus/Intel/Microsoft specification 4.0
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "ems.h"

#include "bios_data.h"
#include "dos.h"

#include "libc/string.h"

namespace vrtl {

static void set16(uint64_t& r, uint32_t v) { r = (r & ~0xFFFFull) | (v & 0xFFFFu); }
static uint32_t low16(uint64_t r) { return static_cast<uint16_t>(r); }

void Ems::install(uint32_t mib) {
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
}

void Ems::call(abi::x86::VmRegs& regs) {
    const uint8_t status = carry_out(regs);
    regs.rax = (regs.rax & ~0xFF00ull) | static_cast<uint32_t>(status) << 8;
}

uint8_t Ems::carry_out(abi::x86::VmRegs& g) {
    const uint8_t function = static_cast<uint8_t>(g.rax >> 8), sub = static_cast<uint8_t>(g.rax);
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
    default: return kBadFunction;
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
        for (uint16_t& p : map.pages)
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
    if (sub == 2) return set16(g.rbx, static_cast<uint32_t>(_handles.size())), kOk;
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
    for (uint32_t i = 0; i < low16(g.rcx); ++i) {
        struct Entry {
            uint16_t page, window;
        };
        const Entry e = _vm.get<Entry>(linear(g.ds.selector, g.rsi + i * sizeof(Entry)));
        const uint8_t status = map_page(h, sub ? window_at(e.window) : e.window, e.page);
        if (status != kOk) return status;
    }
    return kOk;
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
        uint8_t* const p = _vm.at((static_cast<uint32_t>(r.place) << 4) + r.offset, bytes);
        return p ? f(p, bytes), kOk : kTooFar;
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
        uint32_t bytes;
        Region from, to;
    };
    const uint8_t sub = static_cast<uint8_t>(g.rax);
    if (sub > 1) return kBadSubfunction;
    const Request q = _vm.get<Request>(linear(g.ds.selector, g.rsi));
    if (q.bytes > 1024u * 1024u) return 0x96;
    const auto load = [&](const Region& r, std::vector<uint8_t>& to) { return each(r, q.bytes, [&to](const uint8_t* p, uint32_t n) { to.insert(to.end(), p, p + n); }); };
    const auto store = [&](const Region& r, const std::vector<uint8_t>& from) {
        const uint8_t* p = from.data();
        return each(r, q.bytes, [&p](uint8_t* to, uint32_t n) { memcpy(to, p, n), p += n; });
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
