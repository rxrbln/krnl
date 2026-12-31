// vrtl: DOS: programs and their ends
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

#include "hw/x86_regs.h"
#include "abi/endian.h"
#include "libc/fcntl.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace hw;

namespace {

struct [[gnu::packed]] ExeHeader {
    abi::Le<uint16_t> magic, last_page, pages, relocations, header, min_extra, max_extra, ss, sp, checksum, ip, cs, table, overlay;
};
constexpr uint16_t kExeMagic = 0x5A4D, kExeMagic2 = 0x4D5A;

bool read_fd(int fd, Image& image, size_t max_bytes) {
    struct stat st{};
    if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size <= 0 || static_cast<uint64_t>(st.st_size) > max_bytes) return false;
    const size_t total = static_cast<size_t>(st.st_size);
    image.data = static_cast<uint8_t*>(malloc(total));
    if (!image.data) return false;
    while (image.size < total) {
        const ssize_t n = ::read(fd, image.data + image.size, total - image.size);
        if (n <= 0) break;
        image.size += static_cast<size_t>(n);
    }
    return image.size == total;
}

} // namespace

// Registers for the entry of a program
static void enter(abi::x86::VmRegs& g, uint16_t psp, uint16_t cs, uint16_t ip, uint16_t ss, uint16_t sp) {
    auto seg = [](uint16_t s, uint16_t attributes) { return abi::x86::VmSeg{s, attributes, 0xFFFF, static_cast<uint64_t>(s) << 4}; };
    g.rax = g.rbx = g.rcx = g.rdx = g.rsi = g.rdi = g.rbp = 0;
    g.cs = seg(cs, kSegCode16), g.ss = seg(ss, kSegData16);
    g.ds = g.es = seg(psp, kSegData16);
    g.rip = ip, g.rsp = sp;
    g.rflags = kEflagsFixed | kEflagsIf;
}

void Dos::make_psp(uint16_t segment, uint16_t parent, uint16_t top) {
    const uint32_t psp = linear(segment, 0);
    if (!_vm.zero(psp, kPspBytes)) return;
    _vm.put(psp, static_cast<uint16_t>(0x20CD)); // INT 20h, where a RET of the program leads
    _vm.put(psp + kPspTop, top);
    for (uint32_t i = 0; i < 3; ++i) _vm.put(psp + kPspVectors + i * 4u, _vm.get<uint32_t>((0x22u + i) * 4u));
    _vm.put(psp + kPspParent, parent);
    // INT 21h/55h creates a child PSP sharing its parent's environment.
    if (parent && parent != segment) _vm.put(psp + kPspEnv, _vm.get<uint16_t>(linear(parent, kPspEnv)));
    for (uint32_t i = 0; i < kHandles; ++i) {
        uint8_t index = i < 3 ? 0 : i < 5 ? 1 : 0xFF; // input, output, errors; serial port and printer
        if (i == 2) index = 2;
        uint32_t at = 0;
        if (parent) {
            index = i < jft(parent, at) ? _vm.get<uint8_t>(at + i) : 0xFF;
            if (index < _files.size() && _files[index].kind != File::kFree) ++_files[index].refs;
            else index = 0xFF;
        }
        _vm.put(psp + kPspHandles + i, index);
    }
    _vm.put(psp + kPspCount, static_cast<uint16_t>(kHandles));
    const uint16_t table[2] = {static_cast<uint16_t>(kPspHandles), segment};
    _vm.put(psp + kPspTable, table);
    const uint8_t call_dos[3] = {0xCD, 0x21, 0xCB};
    _vm.put(psp + 0x50u, call_dos);
    if (uint8_t* const p = _vm.at(psp + 0x5Du, 11)) memset(p, ' ', 11);
    if (uint8_t* const p = _vm.at(psp + 0x6Du, 11)) memset(p, ' ', 11); // file names of no arguments
}

uint16_t Dos::read_program(const std::string& path, Image& image, std::string& name, uint8_t& exec_drv) const {
    exec_drv = _cur_drive;
    if (!canonical(path, name, &exec_drv)) return kNoPath;
    const size_t max_img = _vm.ram_size() < (16ull << 20) ? static_cast<size_t>(_vm.ram_size()) : (16u << 20);
    if (exec_drv < 26u && _drives[exec_drv].iso_fd >= 0) {
        uint32_t lba = 0, sz = 0;
        bool is_dir = false;
        if (!iso_lookup(exec_drv, name, lba, sz, is_dir) || is_dir || !sz || sz > max_img) return kNoFile;
        image.data = static_cast<uint8_t*>(malloc(sz));
        if (!image.data) return kNoMemory;
        for (uint32_t s = 0; s * 2048u < sz; ++s) {
            uint8_t sec[2048]{};
            if (!_drives[exec_drv].read_sector(lba + s, sec)) return kNoFile;
            const size_t n = sz - s * 2048u < 2048u ? sz - s * 2048u : 2048u;
            memcpy(image.data + s * 2048u, sec, n);
        }
        image.size = sz;
        return kOk;
    }
    std::string host;
    if (const uint16_t error = host_path(path, host, false, &exec_drv)) return error;
    uint16_t error = kOk;
    const int fd = open_host(host, O_RDONLY | O_NONBLOCK, error, exec_drv);
    if (fd < 0) return error;
    const bool ok = read_fd(fd, image, max_img);
    close(fd);
    return ok ? kOk : kNoFile;
}

// A path of the host in the names DOS has for its parts
static std::string dos_path(const std::string& host) {
    std::string out;
    for (size_t at = 0, end; at < host.size(); at = end + 1u) {
        end = host.find('/', at) < host.size() ? host.find('/', at) : host.size();
        const std::string part = host.substr(at, end - at);
        if (!part.empty()) out += '\\', out += part == "." || part == ".." ? part : dos_alias(part.c_str());
    }
    return out;
}

// D:\DIR\NAME of a path of the host. Drives other than C come first (such as --cdrom D:), so that installers launched
// from them know their source.
bool Dos::path_on_drive(const std::string& host, std::string& out) const {
    const size_t name = host.rfind('/') + 1u;
    char* const dir = ::realpath(name ? host.substr(0, name).c_str() : ".", nullptr);
    if (!dir) return false;
    std::string path = dir;
    free(dir);
    path += (path.back() == '/' ? "" : "/") + host.substr(name);
    size_t best = 0;
    for (uint8_t d = 0; d < 26u; ++d) {
        const std::string& r = _drives[d].root;
        if (!_drives[d].mounted || r.empty()) continue;
        const size_t n = r == "/" ? 0u : r.size();
        if (path.size() <= n + 1u || path.compare(0, n, r.data(), n) != 0 || path[n] != '/') continue;
        if (r.size() < best || (r.size() == best && d == 2u)) continue;
        best = r.size(), out = std::string{static_cast<char>('A' + d), ':'} + dos_path(path.substr(n + 1u));
    }
    return best != 0;
}

void Dos::launcher(const std::vector<const char*>& env, const char* dir) {
    _extra_env.insert(_extra_env.end(), env.begin(), env.end());
    if (dir) _start_dir = dir;
}

// Runs a program, or only loads it (AL=1) and tells its entry in the caller's block.
uint16_t Dos::execute(const std::string& path, uint16_t environment, const std::string& tail, bool run, uint32_t block) {
    Image image;
    std::string host = path, name;
    uint8_t exec_drv = _cur_drive;
    if (_psp) {
        if (const uint16_t error = read_program(path, image, name, exec_drv)) return error;
    } else {
        std::string on_drive;
        if (path_on_drive(host, on_drive)) {
            canonical(on_drive, name, &exec_drv);
            _cur_drive = exec_drv;
            // drive C stays in the directory of the host, as COMMAND.COM leaves it
            if (exec_drv != 2u) (void)canonical(on_drive.substr(0, on_drive.rfind('\\') + 1u), _drives[exec_drv].cwd);
        } else {
            const size_t slash = path.rfind('/');
            canonical(dos_path(slash == std::string::npos ? path : path.substr(slash + 1)), name, &exec_drv);
        }
        if (!_start_dir.empty() && path_on_drive(_start_dir, on_drive)) {
            std::string dir;
            (void)canonical(on_drive, dir, &_cur_drive);
            _drives[_cur_drive].cwd = dir;
        }
        struct stat st{};
        if (stat(host.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) return kNoFile;
        if (access(host.c_str(), R_OK) != 0 || !image.read(host.c_str())) return kNoFile;
    }

    ExeHeader exe{};
    if (image.size >= sizeof(exe)) memcpy(&exe, image.data, sizeof(exe));
    const bool is_exe = exe.magic == kExeMagic || exe.magic == kExeMagic2;
    const size_t skip = is_exe ? exe.header * 16u : 0;
    size_t bytes = image.size;
    if (is_exe) {
        if (exe.last_page > 512u || (exe.pages == 0 && exe.last_page != 0)) return kBadFormat;
        const size_t told = exe.pages * 512u - (exe.last_page ? 512u - exe.last_page : 0u);
        if (told < bytes) bytes = told;
        if (skip > bytes || exe.table + exe.relocations * 4u > image.size) return kBadFormat;
        bytes -= skip;
    } else if (bytes > 0xFF00u - kPspBytes) {
        return kBadFormat;
    }

    // Its environment: the strings, then its own path
    static constexpr char kFirst[] = "PATH=C:\\\0COMSPEC=C:\\COMMAND.COM\0PROMPT=$P$G\0";
    constexpr size_t kMaxEnv = 32768;
    std::string strings(kFirst, _psp ? 0 : sizeof(kFirst) - 1u);
    if (!_psp && _machine->has_sb16()) strings += Sb16::kBlaster, strings += '\0';
    if (!_psp && _machine->has_gus()) strings += Gus::kUltrasnd, strings += '\0';
    if (!_psp)
        for (const std::string& e : _extra_env) { // as SET: in the place of the old one, and without a value none
            const std::string name = e.substr(0, e.find('=', 1)) + '=';
            if (e == "-") strings.clear();
            for (size_t at = 0; at < strings.size(); at = strings.find('\0', at) + 1u)
                if (strncasecmp(strings.c_str() + at, name.c_str(), name.size()) == 0) {
                    strings.erase(at, strings.find('\0', at) + 1u - at);
                    break;
                }
            if (name.size() < e.size() && e[0] != '=') strings += e, strings += '\0';
        }
    if (_psp)
        for (uint32_t at = linear(environment ? environment : _vm.get<uint16_t>(linear(_psp, kPspEnv)), 0);
             strings.size() < kMaxEnv && _vm.at(at, 1) && _vm.get<char>(at);) {
            const std::string s = text(at);
            if (strings.size() + s.size() + 1u > kMaxEnv) break;
            strings += s, strings += '\0';
            at += static_cast<uint32_t>(s.size()) + 1u;
        }
    strings += '\0', strings += '\1', strings += '\0';
    strings.push_back(static_cast<char>('A' + exec_drv));
    strings += ":" + name, strings += '\0';
    uint16_t largest = 0;
    const uint16_t saved = _strategy;
    _strategy = 0;
    const uint16_t env = allocate(static_cast<uint32_t>((strings.size() + 15u) / 16u), kSystem, largest);
    const uint32_t body = static_cast<uint32_t>((bytes + 15u) / 16u) + kPspBytes / 16u, need = body + (is_exe ? uint32_t{exe.min_extra} : 0x10u);
    uint32_t want = is_exe ? body + exe.max_extra : 0xFFFFu;
    if (want < need) want = need;
    uint16_t psp = env ? allocate(0xFFFF, 0, largest) : 0;
    if (want > largest) want = largest;
    if (env && want >= need) psp = allocate(want, 0, largest);
    _strategy = saved;
    const uint16_t load = static_cast<uint16_t>(psp + kPspBytes / 16u);
    if (!psp || !_vm.at(linear(env, 0), strings.size()) || !_vm.at(linear(psp, 0), kPspBytes) || !_vm.at(linear(load, 0), bytes)) {
        if (psp) release(psp);
        if (env) release(env);
        return kNoMemory;
    }
    _vm.copy_to(linear(env, 0), strings.data(), strings.size());
    _vm.put(linear(static_cast<uint16_t>(env - 1u), 0) + 1u, psp); // its owner
    Mcb m = _vm.get<Mcb>(linear(static_cast<uint16_t>(psp - 1u), 0));
    const size_t file_at = name.rfind('\\') + 1u;
    for (size_t i = 0; i < sizeof(m.name); ++i) m.name[i] = file_at + i < name.size() && name[file_at + i] != '.' ? name[file_at + i] : '\0';
    _vm.put(linear(static_cast<uint16_t>(psp - 1u), 0), m);

    if (_psp) _vm.put(0x22u * 4u, _vm.get<uint32_t>(linear(_g->ss.selector, _g->rsp))); // it ends behind this call
    make_psp(psp, _psp, static_cast<uint16_t>(psp + m.size));
    if (!_psp) {
        _vm.put(linear(psp, kPspParent), kRootPsp);
        for (uint32_t i = 0; i < 5; ++i) _vm.put(linear(psp, kPspHandles + i), static_cast<uint8_t>(i == 2 ? 2 : i < 2 ? 0 : 1));
    }
    _vm.put(linear(psp, kPspEnv), env);
    const size_t n = tail.size() < kTailMax ? tail.size() : kTailMax;
    _vm.put(linear(psp, kPspTail), static_cast<uint8_t>(n));
    _vm.copy_to(linear(psp, kPspTail + 1u), tail.data(), n);
    _vm.put(linear(psp, kPspTail + 1u + n), '\r');

    _vm.copy_to(linear(load, 0), image.data + skip, bytes);
    uint16_t cs = psp, ip = kPspBytes, ss = psp, sp = static_cast<uint16_t>(m.size >= 0x1000u ? 0xFFFEu : m.size * 16u - 2u);
    if (is_exe) {
        for (uint32_t i = 0; i < exe.relocations; ++i) {
            abi::Le<uint16_t> at[2];
            memcpy(at, image.data + exe.table + i * 4u, sizeof(at));
            const uint32_t fix = linear(static_cast<uint16_t>(load + at[1]), at[0]);
            _vm.put(fix, static_cast<uint16_t>(_vm.get<uint16_t>(fix) + load));
        }
        cs = static_cast<uint16_t>(load + exe.cs), ip = exe.ip, ss = static_cast<uint16_t>(load + exe.ss), sp = exe.sp;
    } else {
        _vm.put(linear(ss, sp), static_cast<uint16_t>(0));
    }
    if (_vm.software() && _machine) {
        _machine->cpu(0).interpreter().jit().invalidate_range(linear(psp, 0), kPspBytes + bytes);
    }

    if (!run) {
        const uint16_t entry[4] = {static_cast<uint16_t>(sp - 2u), ss, ip, cs};
        _vm.put(linear(ss, entry[0]), static_cast<uint16_t>(0)); // the AX it starts with
        _vm.put(block + 0x0Eu, entry);
        _psp = psp;
        return kOk;
    }
    _psp = psp;
    _dta[0] = psp, _dta[1] = kPspTail;
    enter(*_g, psp, cs, ip, ss, sp);
    return kOk;
}

uint16_t Dos::overlay(const std::string& path, uint16_t segment, uint16_t factor) {
    Image image;
    std::string name;
    uint8_t drv = _cur_drive;
    if (const uint16_t error = read_program(path, image, name, drv)) return error;
    ExeHeader exe{};
    if (image.size >= sizeof(exe)) memcpy(&exe, image.data, sizeof(exe));
    const bool is_exe = exe.magic == kExeMagic || exe.magic == kExeMagic2;
    const size_t skip = is_exe ? exe.header * 16u : 0;
    size_t bytes = image.size;
    if (is_exe) {
        if (exe.last_page > 512u || (exe.pages == 0 && exe.last_page != 0)) return kBadFormat;
        const size_t told = exe.pages * 512u - (exe.last_page ? 512u - exe.last_page : 0u);
        if (told < bytes) bytes = told;
        if (skip > bytes || exe.table + exe.relocations * 4u > image.size) return kBadFormat;
        bytes -= skip;
    }
    uint8_t* to = _vm.at(linear(segment, 0), bytes);
    if (!to) return kNoMemory;
    memcpy(to, image.data + skip, bytes);
    for (uint32_t i = 0; is_exe && i < exe.relocations; ++i) {
        abi::Le<uint16_t> at[2];
        memcpy(at, image.data + exe.table + i * 4u, sizeof(at));
        const uint32_t fix = linear(static_cast<uint16_t>(segment + at[1]), at[0]);
        _vm.put(fix, static_cast<uint16_t>(_vm.get<uint16_t>(fix) + factor));
    }
    if (_vm.software() && _machine && bytes) {
        _machine->cpu(0).interpreter().jit().invalidate_range(linear(segment, 0), bytes);
    }
    return kOk;
}

// Ends the program; with paragraphs to keep it stays in memory.
void Dos::end(uint8_t code, uint8_t how, uint32_t keep) {
    _child_code = static_cast<uint16_t>(how << 8 | code);
    if (!keep) {
        if (_dpmi.active()) _dpmi.on_dos_end(_psp);
        uint32_t at = 0;
        for (uint16_t i = 0, n = jft(_psp, at); i < n; ++i) close_index(_vm.get<uint8_t>(at + i));
        for (size_t idx = 0; idx < _files.size(); ++idx) {
            if (_files[idx].fcb_owned && _files[idx].fcb_psp == _psp) {
                _files[idx].fcb_owned = false;
                _files[idx].fcb_psp = 0;
                close_index(static_cast<uint8_t>(idx));
            }
        }
        for (LongSearch& s : _long_searches) {
            if (s.used && s.psp == _psp) s = {};
        }
        uint16_t block = kFirstBlock;
        for (uint32_t steps = 0; steps < 0x10000u; ++steps) {
            Mcb m = _vm.get<Mcb>(linear(block, 0));
            if (m.type != 'M' && m.type != 'Z') break;
            if (m.owner == _psp) m.owner = 0, _vm.put(linear(block, 0), m);
            if (m.type == 'Z') break;
            const uint32_t next32 = uint32_t{block} + m.size + 1u;
            if (next32 > kMemoryTop || next32 <= block) break;
            block = static_cast<uint16_t>(next32);
        }
    } else {
        uint16_t largest = 0;
        resize(_psp, keep, largest);
    }
    for (uint32_t i = 0; i < 3; ++i) _vm.put((0x22u + i) * 4u, _vm.get<uint32_t>(linear(_psp, kPspVectors + i * 4u)));
    // To the parent's last call of DOS, but to the terminate address (INT 22h) of the child
    const uint16_t child = _psp, parent = _vm.get<uint16_t>(linear(child, kPspParent));
    const uint32_t to = _vm.get<uint32_t>(linear(child, kPspVectors));
    size_t i = 0;
    while (i < _frames.size() && _frames[i].psp != parent) ++i;
    if (parent == child || parent == kRootPsp || i == _frames.size()) {
        _exit_code = code;
        return _machine->stop(Machine::Stop::kPowerOff);
    }
    _psp = parent;
    *_g = _frames[i].regs;
    _dta[0] = _frames[i].dta[0], _dta[1] = _frames[i].dta[1];
    for (i = 0; i < _frames.size();)
        if (_frames[i].psp == child) _frames[i] = _frames.back(), _frames.pop_back();
        else ++i;
    const uint32_t sp = linear(_g->ss.selector, _g->rsp);
    _vm.put(sp, to);
    _vm.put(sp + 4u, static_cast<uint16_t>(kEflagsFixed | kEflagsIf));
}

// The registers a process calls DOS with
void Dos::remember() {
    constexpr size_t kMaxFrames = 64;
    size_t i = 0;
    while (i < _frames.size() && _frames[i].psp != _psp) ++i;
    if (i == _frames.size()) {
        if (_frames.size() >= kMaxFrames) _frames.erase(_frames.begin());
        _frames.emplace_back();
        i = _frames.size() - 1u;
    }
    _frames[i] = {*_g, _psp, {_dta[0], _dta[1]}};
}

} // namespace vrtl
