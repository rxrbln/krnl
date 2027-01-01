// vrtl: processes of Win32: command line, environment, standard handles, child processes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"

#include "abi/utf8.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "libc/unistd.h"

#include <algorithm>

namespace vrtl {

namespace {

constexpr uint32_t kErrFileNotFound = 2u, kErrInvalidHandle = 6u, kErrEnvVarNotFound = 203u;
constexpr uint32_t kStillActive = 259u, kWaitTimeout = 0x102u, kInfinite = 0xFFFFFFFFu;

// As the C library splits a line: 2n backslashes and a quote are n backslashes and the quote's meaning, 2n + 1 a quote as text.
std::vector<std::string> split_line(const std::string& line) {
    std::vector<std::string> out;
    for (size_t at = 0;;) {
        at = line.find_first_not_of(" \t", at);
        if (at == std::string::npos) return out;
        std::string word;
        for (bool quoted = false; at < line.size() && (quoted || (line[at] != ' ' && line[at] != '\t'));) {
            size_t slashes = 0;
            while (!out.empty() && at + slashes < line.size() && line[at + slashes] == '\\') ++slashes; // the program's name has none
            const bool quote = at + slashes < line.size() && line[at + slashes] == '"';
            word.append(quote ? slashes / 2u : slashes, '\\');
            at += slashes;
            if (quote && slashes % 2u) word += line[at++];
            else if (quote) quoted = !quoted, ++at;
            else if (!slashes) word += line[at++];
        }
        out.push_back(std::move(word));
    }
}

std::string quoted(const std::string& word) {
    if (!word.empty() && word.find_first_of(" \t\"") == std::string::npos) return word;
    std::string out = "\"";
    size_t slashes = 0;
    for (const char c : word) {
        if (c == '"') out.append(slashes + 1u, '\\');
        slashes = c == '\\' ? slashes + 1u : 0u;
        out += c;
    }
    return out.append(slashes, '\\') + '"';
}

bool same_name(const std::string& entry, const std::string& name) {
    return entry.size() > name.size() && entry[name.size()] == '=' && strncasecmp(entry.c_str(), name.c_str(), name.size()) == 0;
}

} // namespace

void Win::set_env(const std::string& name, const std::string* value) {
    const auto at = std::find_if(_env.begin(), _env.end(), [&](const std::string& e) { return same_name(e, name); });
    if (at != _env.end() && value) *at = name + '=' + *value;
    else if (at != _env.end()) _env.erase(at);
    else if (value) _env.push_back(name + '=' + *value);
}

void Win::launcher(std::vector<std::string> self, const std::vector<const char*>& env, const char* dir) {
    _self = std::move(self);
    if (char* const real = dir ? ::realpath(dir, nullptr) : nullptr) _start_dir = real, ::free(real);
    _env = {"PATH=C:\\WINDOWS;C:\\WINDOWS\\SYSTEM", "WINDIR=C:\\WINDOWS", "TEMP=C:\\TEMP", "TMP=C:\\TEMP"};
    for (const std::string e : env) {
        const size_t eq = e.find('=', 1);
        const std::string value = eq == std::string::npos ? "" : e.substr(eq + 1u);
        if (e == "-") _env.clear();
        else set_env(e.substr(0, eq), eq == std::string::npos ? nullptr : &value);
    }
}

// The line for GetCommandLineA and W, and what msvcrt has as argv
void Win::make_command_line(int argc, char* const* argv) {
    _args.assign(1, module_path(_exe_path, _exe_path.substr(_exe_path.rfind('/') + 1u)));
    for (int i = 1; i < argc; ++i) _args.push_back(argv[i]);
    std::string line;
    for (const std::string& a : _args) line += (line.empty() ? "" : " ") + quoted(a);
    const uint32_t bytes = static_cast<uint32_t>(line.size() + 1u);
    _cmdline_va = heap_alloc(bytes, true);
    _cmdline_w_va = heap_alloc(bytes * 2u, true);
    write_cstr(_cmdline_va, bytes, line);
    write_wstr(_cmdline_w_va, bytes, line);
}

uint32_t Win::k32_get_env_strings(Machine&, abi::x86::VmRegs&) {
    uint32_t units = 1;
    for (const std::string& e : _env) units += text_size(e) + 1u;
    const uint32_t size = _wide ? 2u : 1u, va = heap_alloc((units + 1u) * size, true);
    if (!va) return 0u;
    uint32_t at = va;
    for (const std::string& e : _env) at += (write_text(at, units, e) + 1u) * size;
    return va;
}

uint32_t Win::k32_free_env_strings(Machine&, abi::x86::VmRegs& regs) { return heap_free(arg(regs, 0)); }

uint32_t Win::k32_get_env_var(Machine&, abi::x86::VmRegs& regs) {
    const std::string name = read_text(arg(regs, 0));
    const uint32_t dst = arg(regs, 1), cap = arg(regs, 2);
    const auto at = std::find_if(_env.begin(), _env.end(), [&](const std::string& e) { return same_name(e, name); });
    if (name.empty() || at == _env.end()) return set_last_error(kErrEnvVarNotFound), 0u;
    const std::string value = at->substr(name.size() + 1u);
    set_last_error(0u);
    if (cap <= text_size(value)) return text_size(value) + 1u;
    return dst ? write_text(dst, cap, value) : text_size(value);
}

uint32_t Win::k32_set_env_var(Machine&, abi::x86::VmRegs& regs) {
    const std::string name = read_text(arg(regs, 0)), value = read_text(arg(regs, 1));
    if (name.empty() || name.find('=', 1) != std::string::npos) return set_last_error(87u /* ERROR_INVALID_PARAMETER */), 0u;
    set_env(name, arg(regs, 1) ? &value : nullptr);
    return 1u;
}

uint32_t Win::crt_getmainargs(Machine&, abi::x86::VmRegs& regs) {
    const auto array = [&](const std::vector<std::string>& strings) {
        const uint32_t va = heap_alloc(static_cast<uint32_t>((strings.size() + 1u) * 4u), true);
        for (size_t i = 0; va && i < strings.size(); ++i) {
            const uint32_t bytes = static_cast<uint32_t>(strings[i].size() + 1u), s = heap_alloc(bytes, true);
            write_cstr(s, bytes, strings[i]);
            wr32(va + static_cast<uint32_t>(i * 4u), s);
        }
        return va;
    };
    if (const uint32_t va = arg(regs, 0)) wr32(va, static_cast<uint32_t>(_args.size()));
    if (const uint32_t va = arg(regs, 1)) wr32(va, array(_args));
    if (const uint32_t va = arg(regs, 2)) wr32(va, array(_env));
    return 0u;
}

// STD_INPUT_HANDLE and its neighbours are handles, too: of the host's standard files.
int Win::file_fd(uint32_t h) {
    if (h <= kStdInput && kStdInput - h < 3u) return static_cast<int>(kStdInput - h);
    const HandleObj* const o = get_handle(h);
    return o && (o->kind == HandleKind::kFile || o->kind == HandleKind::kSocket) ? o->fd : -1;
}

uint32_t Win::k32_get_std_handle(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t i = kStdInput - arg(regs, 0);
    return i < 3u ? _std[i] : (set_last_error(kErrInvalidHandle), 0xFFFFFFFFu);
}

uint32_t Win::k32_set_std_handle(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t i = kStdInput - arg(regs, 0);
    if (i >= 3u) return set_last_error(kErrInvalidHandle), 0u;
    return _std[i] = arg(regs, 1), 1u;
}

// Finds the program of CreateProcess: where the name says, or if it is a bare one, beside this program, in the current directory and in PATH.
std::string Win::find_program(const std::string& name, bool search) const {
    std::vector<std::string> dirs{""};
    if (search && name.find_first_of("\\/:") == std::string::npos) {
        const std::string own = module_path(_exe_dir, "");
        dirs.insert(dirs.begin(), own.back() == '\\' ? own : own + '\\');
        for (const std::string& e : _env) {
            if (!same_name(e, "PATH")) continue;
            for (size_t at = 5; at < e.size();) {
                const size_t end = std::min(e.find(';', at), e.size());
                if (end > at) dirs.push_back(e.substr(at, end - at) + '\\');
                at = end + 1u;
            }
        }
    }
    for (const std::string& d : dirs)
        for (const char* suffix : {"", ".exe"}) {
            struct stat st{};
            if ((search || !*suffix) && win_stat(d + name + suffix, st) && S_ISREG(st.st_mode)) return translate_path(d + name + suffix);
        }
    return {};
}

// Another vrtl with the options of this one, its drives, the environment and the standard files; 0 or the error
uint32_t Win::start_process(const std::string& program, const std::string& line, const std::vector<std::string>& env, const std::string& dir, const uint32_t (&std_handles)[3], bool suspended, Child& c,
                            const char* screen, const Win16Link* link) {
    std::string path;
    std::vector<std::string> words = split_line(line);
    if (!program.empty()) {
        path = find_program(program, false);
    } else if (!line.empty() && line[0] == '"') {
        path = words.empty() ? "" : find_program(words[0], true);
    } else { // a name with spaces, not in quotes, is tried from its first word on
        for (size_t end = line.find(' '); path.empty(); end = line.find(' ', end + 1u)) {
            path = find_program(line.substr(0, end), true);
            if (!path.empty() && end != std::string::npos) words = split_line("x" + line.substr(end));
            if (end == std::string::npos) break;
        }
    }
    const std::string cwd = translate_path(dir);
    if (path.empty() || _self.empty()) return kErrFileNotFound;
    if (cwd.empty()) return 267u; // ERROR_DIRECTORY

    std::vector<std::string> args = _self;
    if (screen) args.push_back("--screen"), args.push_back(screen);
    for (size_t d = 0; d < 26u; ++d)
        if (const DriveMap& v = _drives[d]; !v.host_dir.empty()) {
            args.push_back("--drive");
            args.push_back(std::string(1, static_cast<char>('A' + d)) + '=' + v.host_dir + (v.cdrom ? ",cd" : "") + (v.read_only ? ",ro" : ""));
        }
    args.push_back("--env"), args.push_back("-");
    for (const std::string& e : env)
        if (e.find('=', 1) != std::string::npos) args.push_back("--env"), args.push_back(e);
    args.push_back("--cwd"), args.push_back(cwd), args.push_back("--"), args.push_back(path);
    if (words.size() > 1u) args.insert(args.end(), words.begin() + 1, words.end());
    std::vector<char*> argv;
    for (std::string& a : args) argv.push_back(a.data());
    argv.push_back(nullptr);
    int fds[3];
    for (uint32_t i = 0; i < 3u; ++i) fds[i] = file_fd(std_handles[i]);
    int start[2] = {-1, -1}; // a byte from ResumeThread
    if (suspended && ::pipe(start) != 0) return 4u; // ERROR_TOO_MANY_OPEN_FILES
    for (const int fd : start)
        if (fd >= 0) (void)::fcntl(fd, F_SETFD, FD_CLOEXEC);

    fflush(nullptr);
    const pid_t child = ::fork();
    if (start[0] >= 0 && child != 0) (void)::close(start[0]);
    if (child < 0) return (void)::close(start[1]), 8u; // ERROR_NOT_ENOUGH_MEMORY
    if (child == 0) {
        if (char go; suspended && ((void)::close(start[1]), ::read(start[0], &go, 1) != 1)) ::_exit(127);
        for (int& fd : fds)
            if (fd >= 0) fd = ::fcntl(fd, F_DUPFD, 3);
        for (int i = 0; i < 3; ++i)
            if (fds[i] >= 0) (void)::dup2(fds[i], i), (void)::close(fds[i]);
        if (link) {
            char value[48];
            snprintf(value, sizeof(value), "%d,%d,%d", link->input, link->output, link->hidden);
            if (::fcntl(link->input, F_SETFD, 0) < 0 || ::fcntl(link->output, F_SETFD, 0) < 0 ||
                ::setenv("VRTL_WIN16_LINK", value, 1) || ::setenv("VRTL_WIN16_PROFILE_DIR", dir.c_str(), 1)) ::_exit(127);
        }
        ::execvp(argv[0], argv.data());
        ::_exit(127);
    }
    c.pid = static_cast<uint32_t>(child), c.start_fd = start[1];
    return 0u;
}

uint32_t Win::k32_create_process(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t flags = arg(regs, 5), block = arg(regs, 6), dir = arg(regs, 7), si = arg(regs, 8), pi = arg(regs, 9);
    if (!gptr(si, 68u) || !gptr(pi, 16u)) return set_last_error(87u /* ERROR_INVALID_PARAMETER */), 0u;
    std::vector<std::string> env = _env;
    if (block) {
        const bool wide = (flags & 0x400u) != 0; // CREATE_UNICODE_ENVIRONMENT
        env.clear();
        for (uint32_t at = block;;) {
            const std::string e = wide ? read_wstr(at) : read_cstr(at);
            if (e.empty()) break;
            at += wide ? (units_of(e) + 1u) * 2u : static_cast<uint32_t>(e.size() + 1u);
            env.push_back(e);
        }
    }
    uint32_t handles[3] = {_std[0], _std[1], _std[2]};
    Child child;
    if (rd32(si + 44u) & 0x100u /* STARTF_USESTDHANDLES */)
        for (uint32_t i = 0; i < 3u; ++i) handles[i] = rd32(si + 56u + i * 4u);
    const uint32_t err = start_process(arg(regs, 0) ? read_text(arg(regs, 0)) : "", arg(regs, 1) ? read_text(arg(regs, 1)) : "", env,
                                       dir ? read_text(dir) : _win_cwd, handles, (flags & 4u) != 0 /* CREATE_SUSPENDED */, child);
    if (err) return set_last_error(err), 0u;
    HandleObj process, thread; // it ends with its first thread
    process.kind = thread.kind = HandleKind::kProcess;
    process.aux0 = thread.aux0 = static_cast<uint32_t>(_children.size());
    _children.push_back(child);
    wr32(pi, alloc_handle(std::move(process)));
    wr32(pi + 4u, alloc_handle(std::move(thread)));
    wr32(pi + 8u, child.pid);
    wr32(pi + 12u, child.pid);
    return 1u;
}

uint32_t Win::k32_win_exec(Machine&, abi::x86::VmRegs& regs) {
    Child child;
    const uint32_t err = start_process("", read_cstr(arg(regs, 0)), _env, _win_cwd, _std, false, child);
    if (err) return err > 31u ? 3u : err; // WinExec errors are <= 31 (3: ERROR_PATH_NOT_FOUND)
    _children.push_back(child);
    return 33u; // more than 31 is success
}

bool Win::process_ended(Child& c) const {
    int status = 0;
    if (!c.ended) {
        const pid_t w = ::waitpid(static_cast<pid_t>(c.pid), &status, WNOHANG);
        if (w > 0 || (w < 0 && errno == ECHILD)) {
            c.ended = true;
            if (c.start_fd >= 0) (void)::close(c.start_fd), c.start_fd = -1;
            if (!c.terminated) c.code = (w > 0 && WIFEXITED(status)) ? static_cast<uint32_t>(WEXITSTATUS(status)) : 0xC0000005u; // STATUS_ACCESS_VIOLATION
        }
    }
    return c.ended;
}

// Of this process and its children only
uint32_t Win::k32_open_process(Machine& machine, abi::x86::VmRegs& regs) {
    const uint32_t pid = arg(regs, 2);
    if (pid == k32_get_current_process_id(machine, regs)) return k32_get_current_process(machine, regs);
    const auto at = std::find_if(_children.begin(), _children.end(), [&](const Child& c) { return c.pid == pid; });
    if (at != _children.end()) {
        HandleObj p;
        p.kind = HandleKind::kProcess;
        p.aux0 = static_cast<uint32_t>(at - _children.begin());
        return alloc_handle(std::move(p));
    }
    return set_last_error(87u /* ERROR_INVALID_PARAMETER */), 0u;
}

// The list's handles are the only ones that a child gets anyway: nothing is kept in it.
uint32_t Win::k32_init_attribute_list(Machine&, abi::x86::VmRegs& regs) {
    constexpr uint32_t kBytes = 64;
    const uint32_t size_va = arg(regs, 3), room = rd32(size_va);
    wr32(size_va, kBytes);
    if (arg(regs, 0) && room >= kBytes) return 1u;
    return set_last_error(122u /* ERROR_INSUFFICIENT_BUFFER */), 0u;
}

uint32_t Win::k32_get_exit_code_process(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* const p = get_handle(arg(regs, 0), HandleKind::kProcess);
    if (!p && arg(regs, 0) != 0xFFFFFFFFu) return set_last_error(kErrInvalidHandle), 0u;
    if (const uint32_t va = arg(regs, 1)) wr32(va, p && process_ended(_children[p->aux0]) ? _children[p->aux0].code : kStillActive);
    return 1u;
}

uint32_t Win::k32_terminate_process(Machine& machine, abi::x86::VmRegs& regs) {
    const uint32_t h = arg(regs, 0), code = arg(regs, 1);
    if (h == 0xFFFFFFFFu || h == 0u) {
        flush_registry();
        _exit_code = static_cast<int>(code);
        machine.stop(Machine::Stop::kPowerOff);
        return 1u;
    }
    HandleObj* const p = get_handle(h, HandleKind::kProcess);
    if (!p) return set_last_error(kErrInvalidHandle), 0u;
    Child& c = _children[p->aux0];
    if (process_ended(c)) return set_last_error(5u /* ERROR_ACCESS_DENIED */), 0u;
    c.terminated = true;
    c.code = code;
    return ::kill(static_cast<pid_t>(c.pid), SIGKILL) == 0;
}

// What the wait functions wait for
bool Win::handle_ready(uint32_t h) const {
    const HandleObj* const o = get_handle(h);
    if (!o) return true;
    if (o->kind == HandleKind::kThread) return o->aux0 >= _threads.size() || _threads[o->aux0].exited;
    if (o->kind == HandleKind::kEvent) return o->flag1;
    if (o->kind == HandleKind::kSemaphore) return o->aux0 > 0u;
    if (o->kind == HandleKind::kProcess) return process_ended(_children[o->aux0]);
    return true;
}

void Win::consume_handle(uint32_t h) {
    HandleObj* const o = get_handle(h);
    if (o && o->kind == HandleKind::kEvent && !o->flag0) o->flag1 = false;
    else if (o && o->kind == HandleKind::kSemaphore && o->aux0 > 0u) --o->aux0;
}

// Without other threads only time and child processes end a wait.
bool Win::wait_ready(const std::function<bool()>& ready, uint32_t ms) {
    constexpr uint32_t kSlice = 5;
    const uint64_t start = qpc_now();
    while (!ready()) {
        const uint64_t waited = (qpc_now() - start) / 1000u;
        if (_quit_posted || (ms != kInfinite && waited >= ms)) return false;
        sleep_pumped(ms == kInfinite ? kSlice : static_cast<uint32_t>(std::min<uint64_t>(kSlice, ms - waited)));
    }
    return true;
}

uint32_t Win::k32_wait_single(Machine& machine, abi::x86::VmRegs& regs) {
    const uint32_t h = arg(regs, 0), ms = arg(regs, 1);
    if (handle_ready(h)) return consume_handle(h), 0u; // WAIT_OBJECT_0
    if (ms == 0) return kWaitTimeout;
    const HandleKind kind = get_handle(h)->kind;
    if (_threads.size() > 1u) {
        GuestThread& t = _threads[_cur_thread];
        regs.rax = 0u;
        t.wait_handle = h;
        if (kind == HandleKind::kSemaphore) t.semaphore_order = ++_semaphore_order;
        t.wait_deadline_ns = ms == kInfinite ? 0ull : qpc_now() * 1000ull + static_cast<uint64_t>(ms) * 1'000'000ull;
        return yield_thread(machine, regs, true) ? 0u : static_cast<uint32_t>(regs.rax);
    }
    if (ms == kInfinite && kind != HandleKind::kProcess) return 0u; // nothing could end it
    if (!wait_ready([&] { return handle_ready(h); }, ms)) return kWaitTimeout;
    return consume_handle(h), 0u;
}

uint32_t Win::k32_wait_multiple(Machine& machine, abi::x86::VmRegs& regs) {
    const uint32_t n = std::min(arg(regs, 0), 64u), va = arg(regs, 1), ms = arg(regs, 3);
    const bool all = arg(regs, 2) != 0u;
    pump_window_events();
    mix_dsound_audio();
    if (!n || !va) return 0u;
    std::vector<uint32_t> handles(n);
    for (uint32_t i = 0; i < n; ++i) handles[i] = rd32(va + i * 4u);
    const auto is_ready = [&](uint32_t h) { return handle_ready(h); };
    const auto ready = [&] { return all ? std::all_of(handles.begin(), handles.end(), is_ready) : std::any_of(handles.begin(), handles.end(), is_ready); };
    const auto take = [&]() -> uint32_t {
        for (uint32_t i = 0; i < n; ++i) {
            if (!all && !handle_ready(handles[i])) continue;
            consume_handle(handles[i]);
            if (!all) return i;
        }
        return 0u;
    };
    if (ready()) return take();
    if (ms == 0) return kWaitTimeout;
    if (_threads.size() > 1u) {
        GuestThread& t = _threads[_cur_thread];
        regs.rax = 0u;
        t.wait_handle = 0u;
        t.wait_handles = std::move(handles);
        t.wait_all = all;
        t.wait_deadline_ns = ms == kInfinite ? 0ull : qpc_now() * 1000ull + static_cast<uint64_t>(ms) * 1'000'000ull;
        return yield_thread(machine, regs, true) ? 0u : static_cast<uint32_t>(regs.rax);
    }
    if (ms == kInfinite && std::none_of(handles.begin(), handles.end(), [&](uint32_t h) { return get_handle(h, HandleKind::kProcess); })) return 0u;
    return wait_ready(ready, ms) ? take() : kWaitTimeout;
}

} // namespace vrtl
