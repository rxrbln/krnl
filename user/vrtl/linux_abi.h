// vrtl: shared Linux user-space ABI (ELF loader, stack/auxv, and syscall emulation for x86/x86-64/AArch64/RISC-V/PPC64)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include <string.h>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vrtl {

enum class LinuxArch : uint8_t { kNone, kX86_64, kI386, kAArch64, kRiscv64, kPpc64, kIa64 };

class LinuxAbi {
public:
    explicit LinuxAbi(const char* sysroot = nullptr);
    ~LinuxAbi();

    static LinuxArch probe_elf(const char* path);

    // Initializes memory mode and loads an ELF (plus PT_INTERP if dynamic) and builds the Linux stack.
    // If arena_base != nullptr, guest addresses [0, arena_size) map to arena_base + va (reserved_top bytes at top stay untouched).
    // If arena_base == nullptr (64-bit host only), uses direct 0-offset host VA (falling back to a 1 GiB mmap arena if ET_EXEC collides).
    bool load(LinuxArch arch, const char* path, int argc, char* const* argv, char* const* envp,
              uint8_t* arena_base, uint64_t arena_size, uint64_t reserved_top, uint64_t& entry_out, uint64_t& sp_out);

    uint8_t* host_base() const { return _host_base; }
    uint64_t arena_size() const { return _arena_size; }
    uint64_t ppc_toc() const { return _ppc_toc; }
    bool stopped() const { return _stopped; }
    int exit_code() const { return _exit_code; }
    bool take_code_dirty() {
        const bool d = _code_dirty;
        _code_dirty = false;
        _dirty_exec.clear();
        return d;
    }
    bool take_dirty_exec(std::vector<std::pair<uint64_t, uint64_t>>& out) {
        if (!_code_dirty) return false;
        _code_dirty = false;
        out.swap(_dirty_exec);
        _dirty_exec.clear();
        return true;
    }
    const std::vector<std::pair<uint64_t, uint64_t>>& exec_maps() const { return _exec_maps; }

    // Syscall dispatchers for each Linux ABI:
    // - generic: asm-generic 64-bit table (AArch64 + RISC-V 64)
    // - x86_64: Linux x86-64 table (updates fs_base/gs_base on arch_prctl)
    // - i386: Linux i386 table (updates 3-slot TLS GDT entries 12..14 on set_thread_area)
    // - ppc64: Linux PowerPC 64 table (ppc64 big-endian and ppc64le little-endian)
    int64_t syscall_generic(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5);
    int64_t syscall_x86_64(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5,
                           uint64_t& fs_base, uint64_t& gs_base);
    int64_t syscall_i386(uint32_t nr, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3, uint32_t a4, uint32_t a5);
    int64_t syscall_ppc64(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5);
    int64_t syscall_ia64(uint64_t nr, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t a4, uint64_t a5);

    bool i386_tls(uint16_t sel, uint64_t& base, uint32_t& limit) const;

private:
    struct LoadedElf {
        uint64_t entry = 0, phdr = 0, load_bias = 0, min_va = ~0ull, max_va = 0;
        uint32_t elf_flags = 0;
        uint16_t phent = 0, phnum = 0;
        std::string interp{};
    };

    struct ResolvedSysroot {
        int parent_fd = -1;
        bool parent_owned = false;
        std::string leaf{};
        std::string virt_path{};
        std::string host_path{};
        bool trailing_slash = false;
        ResolvedSysroot() = default;
        ~ResolvedSysroot();
        ResolvedSysroot(const ResolvedSysroot&) = delete;
        ResolvedSysroot& operator=(const ResolvedSysroot&) = delete;
    };

    // The bytes of each field as digits, the last one repeats: numbers and arrays have one size, structures name theirs.
    template <typename T>
    static constexpr const char* fields_of() {
        using E = std::remove_all_extents_t<T>;
        if constexpr (std::is_class_v<E>) return E::kFields;
        else return sizeof(E) == 8 ? "8" : sizeof(E) == 4 ? "4" : sizeof(E) == 2 ? "2" : "1";
    }
    // Reverses the fields where the program's byte order is not the host's.
    void order(void* at, size_t bytes, const char* fields) const;
    template <typename T>
    void get(T& v, const uint8_t* from, const char* fields = fields_of<T>()) const {
        memcpy(&v, from, sizeof(v));
        order(&v, sizeof(v), fields);
    }
    template <typename T>
    void put(uint8_t* to, const T& v, const char* fields = fields_of<T>()) const {
        memcpy(to, &v, sizeof(v));
        order(to, sizeof(v), fields);
    }
    // struct timespec and timeval, of 32 or 64-bit numbers
    bool get_time(uint64_t va, bool time64, int64_t& sec, int64_t& sub) const;
    bool put_time(uint64_t va, bool time64, int64_t sec, int64_t sub) const;
    void put_sockaddr(uint8_t* to, const void* storage, uint32_t len) const;
    void put_statfs(uint8_t* dst, int mode, int64_t type, int64_t bsize, uint64_t blocks, uint64_t bfree, uint64_t bavail, uint64_t files,
                    uint64_t ffree, int32_t fsid0, int32_t fsid1, int64_t namelen, int64_t frsize, int64_t flags) const;

    uint8_t* guest_slice(uint64_t va, uint64_t len) const;
    bool copy_guest_cstr(uint64_t va, std::string& out, size_t max_len = 4096) const;
    bool resolve_sysroot(int32_t dfd, const char* raw_path, bool follow_last, ResolvedSysroot& out, int& err_out) const;
    int64_t resolve_unconfined_at(int32_t dfd, const char* raw_path, std::string& host_out) const;
    bool translate_sockaddr(bool is_connect, const uint8_t* src, uint32_t addrlen, void* dst_storage, uint32_t& out_len, int& err_out) const;
    void untranslate_sockaddr(void* storage, uint32_t& len) const;
    bool load_elf_fd(int fd, uint64_t base_hint, LoadedElf& out);
    bool load_elf(const char* path, uint64_t base_hint, LoadedElf& out);
    int to_host_fd(int gfd) const;
    int alloc_guest_fd(int hfd, int min_fd = 0);
    int64_t sys_umask(uint32_t mask);
    int64_t sys_openat(int32_t dfd, uint64_t path_va, uint32_t flags, uint32_t mode, bool alt_bits);
    int64_t sys_mkdirat(int32_t dfd, uint64_t path_va, uint32_t mode);
    int64_t sys_unlinkat(int32_t dfd, uint64_t path_va, uint32_t flags);
    int64_t sys_faccessat(int32_t dfd, uint64_t path_va, int mode, uint32_t flags);
    int64_t sys_fchmodat(int32_t dfd, uint64_t path_va, uint32_t mode, uint32_t flags);
    int64_t sys_renameat2(int32_t olddfd, uint64_t oldpath_va, int32_t newdfd, uint64_t newpath_va, uint32_t flags);
    int64_t sys_linkat(int32_t olddfd, uint64_t oldpath_va, int32_t newdfd, uint64_t newpath_va, uint32_t flags);
    int64_t sys_symlinkat(uint64_t target_va, int32_t newdfd, uint64_t linkpath_va);
    int64_t sys_utimensat(int32_t dfd, uint64_t path_va, uint64_t times_va, uint32_t flags, bool time64);
    int64_t sys_statfs(uint64_t path_va, uint64_t buf_va, int mode);
    int64_t sys_fstatfs(int gfd, uint64_t buf_va, int mode);
    int64_t sys_sysinfo(uint64_t buf_va, bool mode64);
    int64_t sys_socketpair(int domain, int type, int proto, uint64_t sv_va);
    int64_t stat_at(int32_t dfd, uint64_t path_va, uint32_t flags, void* st_out) const;
    int64_t eventfd_read(size_t idx, int hfd, uint64_t& val_out);
    int64_t eventfd_write(size_t idx, uint64_t val);
    void timerfd_sync(size_t idx, int hfd);
    int64_t timerfd_read(size_t idx, int hfd, uint64_t& val_out);
    int64_t poll_with_timers(void* pfds_ptr, const int* gfds, size_t n, int timeout, bool has_immediate);
    int64_t flush_shared_maps(uint64_t start, uint64_t end, bool do_fsync);
    void unmap_shared_overlap(uint64_t start, uint64_t end);
    void clear_shared_maps(bool flush);
    void claim_free_map_overlap(uint64_t start, uint64_t end);
    int64_t sys_close(int gfd);
    int64_t sys_dup(int gfd, int min_fd = 0, bool cloexec = false);
    int64_t sys_dup2(int old_gfd, int new_gfd, bool cloexec, bool is_dup3);
    int64_t sys_pipe2(uint64_t fds_va, uint32_t flags, bool alt_bits);
    int64_t sys_poll(uint64_t fds_va, uint64_t nfds, int timeout);
    int64_t sys_ppoll(uint64_t fds_va, uint64_t nfds, uint64_t ts_va, bool time64);
    int64_t sys_select(int nfds, uint64_t r_va, uint64_t w_va, uint64_t e_va, uint64_t tv_va, bool is_pselect, bool time64);
    int64_t sys_getdents64(int gfd, uint64_t buf_va, uint64_t count);
    int64_t sys_socket(int domain, int type, int proto);
    int64_t sys_bind_connect(bool is_connect, int gfd, uint64_t addr_va, uint32_t addrlen);
    int64_t sys_listen(int gfd, int backlog);
    int64_t sys_accept4(int gfd, uint64_t addr_va, uint64_t len_va, int flags);
    int64_t sys_sendto(int gfd, uint64_t buf_va, uint64_t len, int flags, uint64_t addr_va, uint32_t addrlen);
    int64_t sys_recvfrom(int gfd, uint64_t buf_va, uint64_t len, int flags, uint64_t addr_va, uint64_t len_va);
    int64_t sys_sendmsg(int gfd, uint64_t msg_va, int flags);
    int64_t sys_recvmsg(int gfd, uint64_t msg_va, int flags);
    int64_t sys_shutdown(int gfd, int how);
    int64_t sys_sockname(bool peer, int gfd, uint64_t addr_va, uint64_t len_va);
    int64_t sys_setsockopt(int gfd, int level, int optname, uint64_t val_va, uint32_t optlen);
    int64_t sys_getsockopt(int gfd, int level, int optname, uint64_t val_va, uint64_t len_va);
    int64_t sys_epoll_create1(uint32_t flags);
    int64_t sys_epoll_ctl(int epfd, int op, int fd, uint64_t ev_va);
    int64_t sys_epoll_wait(int epfd, uint64_t evs_va, int maxevents, int timeout);
    int64_t sys_eventfd2(uint32_t initval, uint32_t flags);
    int64_t sys_timerfd_create(int clockid, uint32_t flags);
    int64_t sys_timerfd_settime(int gfd, int flags, uint64_t new_va, uint64_t old_va, bool time64);
    int64_t sys_timerfd_gettime(int gfd, uint64_t cur_va, bool time64);
    int64_t sys_rt_sigaction(int sig, uint64_t act_va, uint64_t oldact_va, uint64_t sigsetsize);
    int64_t sys_rt_sigprocmask(int how, uint64_t set_va, uint64_t oldset_va, uint64_t sigsetsize);
    int64_t sys_kill(int pid, int sig);
    int64_t sys_tgkill(int tgid, int tid, int sig);
    void note_exec_map(uint64_t start, uint64_t end);
    bool unmap_exec_overlap(uint64_t start, uint64_t end);

    int64_t sys_brk(uint64_t addr);
    int64_t sys_mmap(uint64_t addr, uint64_t len, int prot, int flags, int fd, uint64_t off);
    int64_t sys_munmap(uint64_t addr, uint64_t len);
    int64_t sys_msync(uint64_t addr, uint64_t len, int flags);
    int64_t sys_mprotect(uint64_t addr, uint64_t len, int prot);
    int64_t sys_mremap(uint64_t old_addr, uint64_t old_len, uint64_t new_len, uint64_t flags, uint64_t new_addr);
    int64_t sys_ioctl(int fd, uint32_t cmd, uint64_t arg);
    int64_t sys_fcntl(int fd, int cmd, uint64_t arg);
    int64_t sys_readv_writev(bool write, int fd, uint64_t iov_va, int cnt);
    int64_t sys_clock_get(bool res, uint64_t clk, uint64_t out_va, bool time64);
    int64_t sys_nanosleep(int clk, uint32_t flags, uint64_t req_va, uint64_t rem_va, bool time64);
    int64_t sys_statx(int32_t dfd, uint64_t path_va, uint32_t flags, uint64_t out_va);
    int64_t sys_getrandom(uint64_t buf_va, uint64_t len);
    int64_t sys_uname(uint64_t buf_va, const char* machine_name);
    int64_t sys_readlinkat(int32_t dfd, uint64_t path_va, uint64_t buf_va, uint64_t len);

    LinuxArch _arch = LinuxArch::kNone;
    std::string _sysroot{};
    int _sysroot_fd = -1;
    uint32_t _umask = 0022u;
    std::string _guest_cwd{"/"};
    std::string _exe_path{};
    bool _mode64 = false;
    bool _swap = false; // the program's byte order is not the host's
    bool _arena_mmap = false;
    bool _stopped = false;
    bool _code_dirty = false;
    uint8_t* _host_base = nullptr;
    uint64_t _arena_size = 0;
    uint64_t _brk_start = 0, _brk_cur = 0, _brk_limit = 0;
    uint64_t _mmap_top = 0, _mmap_hi = 0, _mmap_touched = ~0ull;
    uint64_t _ppc_toc = 0;
    uint64_t _tls_base[3]{};
    uint32_t _tls_limit[3]{};
    bool _tls_valid[3]{};
    struct EpollEntry {
        uint32_t events = 0;
        uint64_t data = 0;
    };
    struct EpollInst {
        bool used = false;
        std::unordered_map<int, EpollEntry> entries{};
    };
    struct EventFdInst {
        bool used = false;
        int write_hfd = -1;
        uint64_t counter = 0;
        bool semaphore = false;
        bool nonblock = false;
        uint32_t refs = 0;
    };
    struct TimerFdInst {
        bool used = false;
        int write_hfd = -1;
        int clockid = 1;
        uint64_t deadline_ns = 0;
        uint64_t interval_ns = 0;
        uint64_t expirations = 0;
        bool nonblock = false;
        bool signaled = false;
        uint32_t refs = 0;
    };
    struct SharedMap {
        uint64_t start = 0;
        uint64_t end = 0;
        uint64_t map_end = 0;
        uint64_t file_off = 0;
        int hfd = -1;
        bool writable = false;
        bool fd_writable = false;
    };
    struct SigAction {
        uint64_t handler = 0;
        uint64_t flags = 0;
        uint64_t restorer = 0;
        uint64_t mask = 0;
    };
    struct DirState {
        std::string host_path{};
        std::string guest_path{};
        void* dir = nullptr; // DIR*
        uint64_t offset = 0;
        bool has_pending = false;
        uint8_t pending_type = 0;
        std::string pending_name{};
    };
    std::vector<int> _fds{};
    std::vector<EpollInst> _epolls{};
    std::vector<EventFdInst> _eventfds{};
    std::unordered_map<int, size_t> _eventfd_map{};
    std::vector<TimerFdInst> _timerfds{};
    std::unordered_map<int, size_t> _timerfd_map{};
    std::unordered_map<int, DirState> _dirs{};
    std::vector<SharedMap> _shared_maps{};
    std::vector<std::pair<uint64_t, uint64_t>> _free_maps{};
    std::vector<std::pair<uint64_t, uint64_t>> _exec_maps{};
    std::vector<std::pair<uint64_t, uint64_t>> _dirty_exec{};
    SigAction _sigactions[64]{};
    uint64_t _sigmask = 0;
    int _exit_code = 0;
};

} // namespace vrtl
