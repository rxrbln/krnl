// Microkernel: Plan 9 namespaces, file descriptors, and /proc + /dev virtual files
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "crypto/wipe.h"
#include "internal.h"
#include "hal/fdt.h"
#include "task_pmu.h"

namespace kern_int {

bool validate_shm_range(uint32_t shm_id, uint64_t offset, uint32_t len, uint64_t* out_cap, bool for_write);

// The open file of a descriptor, nullptr without memory. Pipes keep their state themselves.
OpenFile* open_file(FdEntry& fd) {
    if (fd.file == 0) {
        size_t i = g_open_files_free;
        while (i < g_open_files.size() && g_open_files[i].refs != 0) ++i;
        if (!g_open_files.reserve(i + 1u)) return nullptr;
        const bool service = fd.kind == FdKind::kService;
        g_open_files[i] = OpenFile{1, service ? fd.service_idx : ~0u, fd.server_fid, false, {}, 0, 0, fd.epoch};
        g_open_files_free = i + 1u;
        fd.file = static_cast<uint32_t>(i);
    }
    return &g_open_files[fd.file];
}

// Counts one more descriptor for the same open file. The copy is made after this.
bool retain_open(FdEntry& fd) {
    if (is_pipe(fd)) return true;
    OpenFile* f = open_file(fd);
    if (f) ++f->refs;
    return f != nullptr;
}

// True when no other descriptor names the open file.
bool release_open(const FdEntry& fd) {
    if (fd.file == 0) return true;
    if (--g_open_files[fd.file].refs != 0) return false;
    if (const uint32_t fifo = named_pipe(fd)) leave_fifo(fifo, fd.flags);
    g_open_files[fd.file].path.release();
    free_position(fd.file);
    if (fd.file < g_open_files_free) g_open_files_free = fd.file;
    return true;
}

void free_bind(PathBind& b) {
    b.alias.release();
    b.target.release();
}

void drop_ns(Task& t) {
    if (t.ns == 0) return;
    Namespace& ns = g_namespaces[t.ns];
    t.ns = 0;
    if (--ns.refs != 0) return;
    for (PathBind& b : ns.binds) free_bind(b);
    ns.binds.release();
    for (PathBind& b : ns.roots) free_bind(b);
    ns.roots.release();
    ns.session = ns.isolated = false;
}

void share_ns(Task& dst, const Task* src) {
    drop_ns(dst);
    if (!src || process_of(src).ns == 0) return;
    dst.ns = process_of(src).ns;
    ++g_namespaces[dst.ns].refs;
}

// Sets or replaces a bind; a null target hides the path.
bool add_bind(Namespace& ns, const char* alias, size_t alias_len, const char* target, size_t target_len,
              bool mounted) {
    PathBind* b = ns.find(alias, alias_len);
    if (b) {
        if (target && !b->target.assign(target, target_len)) return false;
        b->mounted = mounted;
        b->hidden = target == nullptr;
        return true;
    }
    if (ns.binds.size() >= g_bind_limit) return false;
    PathBind n{};
    n.mounted = mounted;
    n.hidden = target == nullptr;
    if (!n.alias.assign(alias, alias_len) || (target && !n.target.assign(target, target_len)) || !ns.binds.push_back(n)) {
        free_bind(n);
        return false;
    }
    return true;
}

bool copy_binds(Namespace& dst, const Namespace& src) {
    for (const PathBind& b : src.roots) {
        PathBind n{};
        if (!n.target.assign(b.target) || !n.alias.assign(b.alias) || !dst.roots.push_back(n)) {
            free_bind(n);
            return false;
        }
    }
    for (const PathBind& b : src.binds) {
        if (dst.find(b.alias.data(), b.alias.size())) continue;
        if (!add_bind(dst, b.alias.data(), b.alias.size(), b.hidden ? nullptr : b.target.data(), b.target.size(), b.mounted)) return false;
    }
    return true;
}

// The task's namespace for a change, nullptr without memory.
Namespace* own_ns(Task& t) {
    if (t.ns != 0 && g_namespaces[t.ns].refs == 1) return &g_namespaces[t.ns];
    size_t i = 1;
    while (i < g_namespaces.size() && g_namespaces[i].refs != 0) ++i;
    if (!g_namespaces.reserve(i + 1u)) return nullptr;
    Namespace& ns = g_namespaces[i];
    const uint32_t old = t.ns;
    ns.refs = 1;
    ns.session = old != 0 && g_namespaces[old].session;
    ns.isolated = old != 0 && g_namespaces[old].isolated;
    t.ns = static_cast<uint32_t>(i);
    if (old != 0 && !copy_binds(ns, g_namespaces[old])) {
        drop_ns(t);
        t.ns = old;
        return nullptr;
    }
    if (old != 0) --g_namespaces[old].refs;
    return &ns;
}

void release_task_strings(Task& t) {
    drop_ns(t);
    t.args.release();
    t.env.release();
    t.groups.release();
    t.cwd.release();
    t.links.release();
}

// Environment, groups, umask and directory of a new process; without a parent the defaults of the first one
bool inherit_settings(Task& t, const Task* parent) {
    if (!parent) {
        t.umask = 022;
        return t.cwd.assign("/", 1);
    }
    const Task& p = process_of(parent);
    t.umask = p.umask;
    return (p.env.empty() || t.env.assign(p.env)) && t.groups.assign(p.groups) &&
           (p.cwd.empty() ? t.cwd.assign("/", 1) : t.cwd.assign(p.cwd));
}

// RLIMIT_STACK-style user stack reservation: Linux's 8 MiB default where the
// per-process VA window is large, at most 1/16 of the window on small ones.
// Only the argv/env frame is mapped eagerly; the rest faults in on demand.
size_t user_stack_reserve() {
    constexpr size_t kDefault = 8u * 1024u * 1024u;
    const size_t page = g_boot->page_size;
    if (g_hal->flat_memory) return 32u * page; // not a reservation, it takes the memory
    size_t r = static_cast<size_t>(g_boot->user_vsize >> 4);
    if (r > kDefault) r = kDefault;
    r &= ~(page - 1u);
    return r < 16u * page ? 16u * page : r;
}

// Makes another CPU that runs t look at its state.
void interrupt_task(const Task& t) {
    const int32_t cpu = __atomic_load_n(&t.running_on_cpu, __ATOMIC_ACQUIRE);
    if (cpu < 0 || cpu == static_cast<int32_t>(current_cpu()) || !g_hal->ipi_send) return;
    kick_cpu(static_cast<uint32_t>(cpu));
}

// Drops whatever an ending task waits for.
void forget_waits(Task& t) {
    give_up_open(t);
    t.sleep_until = 0;
    t.poll_until = 0;
    t.poll_interrupted = false;
    t.blocked_pipe_idx = -1;
    t.blocked_space_svc1 = 0;
    t.blocked_wait_tid = -1;
    t.blocked_futex_va = 0;
    t.blocked_svc_idx = -1;
    t.blocked_irq = -1;
    t.blocked_needs_reply = false;
    t.blocked_deadline = 0;
    t.blocked_req_id = 0;
    t.blocked_req_owner = 0;
    t.batch_count = 0;
    t.batch_done = 0;
    t.batch_ready = false;
    const uint32_t tag = t.slot + 1u;
    for (size_t i = 1; i < g_vms.size(); ++i) {
        VmObject& vm = g_vms[i];
        if (vm.refs == 0 || !vm.hal) continue;
        for (uint32_t vi = 0; vi < vm.vcpu_count; ++vi) {
            if (vm.vcpus[vi].resumer == tag) {
                vm.vcpus[vi].resumer = 0;
                vm.vcpus[vi].limit_at = 0;
            }
        }
    }
}

// Lets others use the position of an open file.
void free_position(uint32_t file) {
    uint32_t& holder = g_open_files[file].holder;
    if (holder != 0) g_tasks[holder - 1u].held_file = 0;
    holder = 0;
    for_waiters(WaitOn::kPosition, file, [](Task& t) {
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

void end_hold(const Task& t) {
    if (t.held_file != 0) free_position(t.held_file);
}

bool takes_signals(const Task& t) { return !t.in_signal && t.held_file == 0 && !t.ending; }

int32_t alloc_fd(Task* t, FdKind kind, uint32_t service_idx, uint32_t flags, uint32_t server_fid, uint32_t epoch) {
    // A missing standard stream must not alias the next file opened by an ELF.
    return process_of(t).fds.add(FdEntry{kind, service_idx, flags, server_fid, 0, epoch}, t->reserve_stdio ? 3 : 0);
}

int32_t copy_path_arg(kern::ByteBuf& out, uint64_t addr, uint64_t len) {
    if (len == 0 || len >= abi::kPathMax) return abi::kErrInval;
    if (!out.reserve(static_cast<size_t>(len))) return abi::kErrNoMem;
    if (!copy_from_user(out.data(), static_cast<hal::VirtAddr>(addr), static_cast<size_t>(len))) return abi::kErrPerm;
    for (size_t i = 0; i < static_cast<size_t>(len); ++i) {
        if (out.data()[i] == '\0') return abi::kErrInval;
    }
    out.set_size(static_cast<size_t>(len));
    return abi::kErrOk;
}

// Whether descriptors wait for the next server of the path: those without a fid do, see handle_serve()
bool awaits_server(const ServiceEndpoint& s, size_t idx) {
    if (s.is_prefix || s.open_notify) return false;
    for (size_t i = 0; i < g_task_count; ++i)
        for (size_t k = 0; k < g_tasks[i].fds.size(); ++k) {
            const FdEntry& fd = g_tasks[i].fds[k];
            if (fd.kind == FdKind::kService && fd.service_idx == idx && fd.epoch == s.epoch) return true;
        }
    return false;
}

bool resolve_srv_target(const char* srv_path, size_t srv_len, const char** target_out, size_t* target_len_out) {
    struct SrvDef { const char* name; const char* svc_path; bool is_prefix; };
    static constexpr SrvDef kBuiltins[] = {
        {"/srv/cons",  "/dev/cons", false},
        {"/srv/blk",   "/dev/blk0", false},
        {"/srv/ext2",  "/ext2",     true},
        {"/srv/ext2",  "/",         true},
        {"/srv/net",   "/dev/net",  true},
        {"/srv/tmpfs", "/tmp/note", false},
        {"/srv/tmpfs", "/tmp",      true},
        {"/srv/tmpfs", "/",         true},
        {"/srv/svc",   "/proc/svc", false},
    };
    for (const auto& d : kBuiltins) {
        if (!str_eq(srv_path, srv_len, d.name)) continue;
        for (size_t i = 0; i < g_services.size(); ++i) {
            if (!g_services[i].active || g_services[i].is_prefix != d.is_prefix) continue;
            if (!str_eq(g_services[i].path.data(), g_services[i].path.size(), d.svc_path)) continue;
            if (str_eq(d.svc_path, 1, "/")) {
                if (str_eq(d.name, 9, "/srv/ext2") && !str_eq("ext2", 4, g_services[i].fs_type)) continue;
                if (str_eq(d.name, 10, "/srv/tmpfs") && !str_eq("tmpfs", 5, g_services[i].fs_type)) continue;
            }
            *target_out = g_services[i].path.data();
            *target_len_out = g_services[i].path.size();
            return true;
        }
    }
    // Dynamic match: "/srv/<fstype>" matches any active service registered with that fs_type string.
    if (srv_len > 5 && str_eq(srv_path, 5, "/srv/")) {
        const char* want = srv_path + 5;
        const size_t wlen = srv_len - 5;
        for (size_t i = 0; i < g_services.size(); ++i) {
            if (!g_services[i].active || !g_services[i].fs_type[0]) continue;
            if (!str_eq(want, wlen, g_services[i].fs_type)) continue;
            *target_out = g_services[i].path.data();
            *target_len_out = g_services[i].path.size();
            return true;
        }
    }
    return false;
}

int32_t handle_mount(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) return abi::kErrPerm;
    const Task& proc = process_of(t);
    if (proc.ns != 0 && !g_namespaces[proc.ns].roots.empty()) return abi::kErrPerm;
    kern::ByteBuf mnt{}, srv{};
    ByteBufGuard mnt_guard{mnt}, srv_guard{srv};
    int32_t rc = copy_path_arg(mnt, sqe.addr, sqe.len);
    if (rc == abi::kErrOk) rc = copy_path_arg(srv, sqe.aux[0], sqe.aux[1]);
    if (rc != abi::kErrOk) return rc;
    const char* target = nullptr;
    size_t target_len = 0;
    if (!resolve_srv_target(srv.data(), srv.size(), &target, &target_len)) return abi::kErrNoEnt;
    Namespace* ns = own_ns(process_of(t));
    return ns && add_bind(*ns, mnt.data(), mnt.size(), target, target_len) ? abi::kErrOk : abi::kErrNoMem;
}

static void remove_bind(Namespace& ns, PathBind* b) {
    free_bind(*b);
    ns.binds.erase(static_cast<size_t>(b - ns.binds.begin()));
}

int32_t handle_bind_mount(Task* t, const abi::Sqe& sqe) {
    if (!(t->caps & kCapBind) || t->uid != 0) return abi::kErrPerm;
    Task& task = process_of(t);
    if (sqe.op_flags == abi::kMountSession) {
        if (task.ns && g_namespaces[task.ns].session) return abi::kErrOk;
        Namespace* ns = own_ns(task);
        if (!ns) return abi::kErrNoMem;
        ns->session = true;
        return abi::kErrOk;
    }
    if (!task.ns || !g_namespaces[task.ns].session) return abi::kErrPerm;
    Namespace& ns = g_namespaces[task.ns];
    if (!ns.roots.empty()) return abi::kErrNotImpl;
    if (!sqe.len) return abi::kErrInval;
    kern::String dst, src;
    int32_t rc = call_path(t, sqe.addr, sqe.len, dst);
    if (rc != abi::kErrOk) return rc;
    PathBind* existing = ns.find(dst.data(), dst.size());
    if (sqe.op_flags == abi::kMountDetach) {
        if (!existing || !existing->mounted) return abi::kErrNoEnt;
        remove_bind(ns, existing);
        return abi::kErrOk;
    }
    if (sqe.op_flags != abi::kMountBind || !sqe.aux[1] || dst.size() == 1) return abi::kErrInval;
    if (existing || str_eq(dst.data(), dst.size(), "/nfs")) return abi::kErrBusy;
    rc = call_path(t, sqe.aux[0], sqe.aux[1], src, 1);
    if (rc != abi::kErrOk) return rc;
    // Lookup rewrites one prefix. Reject overlapping destinations and resolve bound sources once.
    for (const PathBind& b : ns.binds)
        if (prefix_matches(dst.data(), dst.size(), b.alias.data(), b.alias.size()) ||
            prefix_matches(b.alias.data(), b.alias.size(), dst.data(), dst.size())) return abi::kErrBusy;
    if (!apply_binds(t, src)) return abi::kErrNoEnt;
    return add_bind(ns, dst.data(), dst.size(), src.data(), src.size(), true) ? abi::kErrOk : abi::kErrNoMem;
}

int32_t handle_unmount(Task* t, const abi::Sqe& sqe) {
    if ((t->caps & kCapBind) == 0) return abi::kErrPerm;
    kern::ByteBuf mnt{};
    ByteBufGuard mnt_guard{mnt};
    const int32_t rc = copy_path_arg(mnt, sqe.addr, sqe.len);
    if (rc != abi::kErrOk) return rc;
    Task& proc = process_of(t);
    if (proc.ns != 0 && !g_namespaces[proc.ns].roots.empty()) {
        Namespace* ns = own_ns(proc);
        if (!ns) return abi::kErrNoMem;
        PathBind& top = ns->roots[ns->roots.size() - 1u];
        if (!top.alias.empty() && mnt.size() == top.alias.size() && str_eq(mnt.data(), mnt.size(), top.alias.data())) {
            top.alias.release();
            return abi::kErrOk;
        }
        return abi::kErrPerm;
    }
    auto remove = [&](Namespace& ns) {
        PathBind* b = ns.find(mnt.data(), mnt.size());
        if (!b || b->hidden) return false;
        remove_bind(ns, b);
        return true;
    };
    const bool isolated = process_of(t).ns != 0 && g_namespaces[process_of(t).ns].isolated;
    const PathBind* own = process_of(t).ns != 0 ? g_namespaces[process_of(t).ns].find(mnt.data(), mnt.size()) : nullptr;
    if ((own && !own->hidden) || isolated) {
        Namespace* ns = own_ns(process_of(t));
        if (!ns) return abi::kErrNoMem;
        if (remove(*ns)) return abi::kErrOk;
        return add_bind(*ns, mnt.data(), mnt.size(), nullptr, 0) ? abi::kErrOk : abi::kErrNoMem;
    }
    const bool global = (t->caps & kCapSuper) != 0 && g_namespaces.size() != 0;
    return global && remove(g_namespaces[0]) ? abi::kErrOk : abi::kErrNoEnt;
}

int32_t handle_unshare(Task* t) {
    if (process_of(t).ns != 0 && g_namespaces[process_of(t).ns].isolated)
        return own_ns(process_of(t)) ? abi::kErrOk : abi::kErrNoMem;
    Namespace* ns = own_ns(process_of(t));
    if (!ns || (g_namespaces.size() != 0 && !copy_binds(*ns, g_namespaces[0]))) return abi::kErrNoMem;
    ns->isolated = true;
    return abi::kErrOk;
}

bool prefix_matches(const char* path, size_t path_len, const char* prefix, size_t prefix_len) {
    if (path_len <= prefix_len) return false;
    if (prefix_len == 1 && prefix[0] == '/') return path[0] == '/';
    for (size_t i = 0; i < prefix_len; ++i) {
        if (path[i] != prefix[i]) return false;
    }
    return path[prefix_len] == '/';
}

// Kernel-owned virtual mounts (/proc, /dev, /boot, /srv) sit above any "/" root filesystem mount.
bool is_kernel_mount_path(const char* p, size_t len) {
    size_t n = len;
    if (n > 1 && p[n - 1] == '/') --n;
    auto eq_or_under = [&](const char* m, size_t ml) {
        return str_eq(p, n, m) || prefix_matches(p, len, m, ml);
    };
    return eq_or_under("/proc", 5) || eq_or_under("/dev", 4) ||
           eq_or_under("/boot", 5) || eq_or_under("/srv", 4);
}

void prefix_subpath(const char* path, size_t plen, size_t best_len, const char*& sub, size_t& sub_len) {
    if (plen == best_len) {
        sub = ".";
        sub_len = 1u;
    } else if (best_len == 1u) {
        sub = path + 1u;
        sub_len = plen - 1u;
    } else {
        sub = path + best_len + 1u;
        sub_len = plen - best_len - 1u;
    }
}

int32_t copy_user_path(hal::VirtAddr uaddr, uint32_t ulen, kern::String& out) {
    if (ulen == 0 || ulen >= abi::kPathMax) {
        return abi::kErrInval;
    }
    if (!out.reserve(ulen)) {
        return abi::kErrNoMem;
    }
    if (!copy_from_user(out.data(), uaddr, ulen)) {
        return abi::kErrPerm;
    }
    out.set_size(ulen);
    return abi::kErrOk;
}

bool fill_ipc_path(Task* t, const ServiceEndpoint& svc, abi::IpcMsg& msg,
                   const char* sub, size_t sub_len) {
    if (sub_len < sizeof(abi::IpcMsg::data)) {
        msg.len = static_cast<uint32_t>(sub_len);
        msg.shm_id = 0;
        msg.shm_offset = 0;
        for (size_t i = 0; i < sub_len; ++i) msg.data[i] = sub[i];
        msg.data[sub_len] = '\0';
        return true;
    }
    if (sub_len >= abi::kPathMax) return false;
    const uint32_t sid = alloc_path_shm(svc, sub, sub_len);
    if (sid == 0) return false;
    release_pending_path_shm(t);
    t->pending_path_shm = sid;
    msg.len = static_cast<uint32_t>(sub_len);
    msg.shm_id = sid;
    msg.shm_offset = 0;
    msg.reserved |= abi::kIpcFlagPathShm;
    return true;
}

bool fill_ipc_rename_paths(Task* t, const ServiceEndpoint& svc, abi::IpcMsg& msg,
                           const char* ssub, size_t sslen,
                           const char* dsub, size_t dslen) {
    if (sslen == 0 || dslen == 0 || sslen >= abi::kPathMax || dslen >= abi::kPathMax) {
        return false;
    }
    if (sslen + dslen + 2 <= sizeof(abi::IpcMsg::data)) {
        msg.len = static_cast<uint32_t>(sslen);
        msg.file_offset = static_cast<uint32_t>(dslen);
        msg.shm_id = 0;
        msg.shm_offset = 0;
        for (size_t i = 0; i < sslen; ++i) msg.data[i] = ssub[i];
        msg.data[sslen] = '\0';
        for (size_t i = 0; i < dslen; ++i) msg.data[sslen + 1 + i] = dsub[i];
        msg.data[sslen + 1 + dslen] = '\0';
        return true;
    }
    const uint32_t sid = alloc_path_shm(svc, ssub, sslen, dsub, dslen);
    if (sid == 0) return false;
    release_pending_path_shm(t);
    t->pending_path_shm = sid;
    msg.len = static_cast<uint32_t>(sslen);
    msg.file_offset = static_cast<uint32_t>(dslen);
    msg.shm_id = sid;
    msg.shm_offset = 0;
    msg.reserved |= abi::kIpcFlagPathShm;
    return true;
}

bool resolve_cwd_path(const Task* t, const char* raw, size_t raw_len, kern::String& out) {
    kern::String tmp;
    if (raw_len > 0 && raw[0] == '/') {
        if (!tmp.assign(raw, raw_len)) return false;
    } else {
        const size_t clen = process_of(t).cwd.size();
        const bool need_slash = (clen == 0 || process_of(t).cwd.data()[clen - 1] != '/');
        if (!tmp.reserve(clen + (need_slash ? 1u : 0u) + raw_len)) return false;
        if (clen > 0) tmp.append(process_of(t).cwd.data(), clen);
        if (need_slash) tmp.push_back('/');
        tmp.append(raw, raw_len);
    }

    // Normalize "." and ".." components.
    out.clear();
    if (!out.reserve(tmp.size() + 1u)) return false;
    out.push_back('/');
    const char* tdata = tmp.c_str();
    const size_t tlen = tmp.size();
    size_t p = 0;
    while (p < tlen) {
        while (p < tlen && tdata[p] == '/') ++p;
        if (p >= tlen) break;
        const size_t start = p;
        while (p < tlen && tdata[p] != '/') ++p;
        const size_t clen = p - start;
        if (clen == 1 && tdata[start] == '.') {
            continue;
        }
        if (clen == 2 && tdata[start] == '.' && tdata[start + 1] == '.') {
            size_t olen = out.size();
            if (olen > 1) {
                while (olen > 1 && out[olen - 1] != '/') --olen;
                out.set_size(olen > 1 ? olen - 1 : 1);
            }
            continue;
        }
        const size_t extra = (out.size() > 1 ? 1u : 0u) + clen;
        if (out.size() + extra >= abi::kPathMax) return false;
        if (out.size() > 1) out.push_back('/');
        out.append(tdata + start, clen);
    }
    if (out.size() > 1 && out[out.size() - 1] == '/') {
        out.set_size(out.size() - 1);
    }
    return true;
}

// Replaces a normalized path by what the namespace of the task binds there; false if it is hidden.
bool apply_binds(Task* t, kern::String& out) {
    if (g_namespaces.size() == 0) return true; // nothing bound yet
    const Namespace& ns = g_namespaces[process_of(t).ns];
    // Resolve each root in its parent's coordinates, after normalizing dot components.
    for (size_t i = ns.roots.size(); i > 0; --i) {
        const PathBind& b = ns.roots[i - 1];
        kern::String path;
        if (!b.alias.empty() && (str_eq(out.data(), out.size(), b.alias.data()) ||
                prefix_matches(out.data(), out.size(), b.alias.data(), b.alias.size()))) {
            const size_t skip = b.alias.size();
            if (!path.assign(out.size() == skip ? "/" : out.data() + skip, out.size() == skip ? 1 : out.size() - skip)) return false;
        } else {
            const size_t tail = out.size() == 1 ? 0 : out.size();
            if (b.target.size() + tail >= abi::kPathMax || !path.reserve(b.target.size() + tail)) return false;
            path.append(b.target.data(), b.target.size());
            path.append(out.data(), tail);
        }
        out = static_cast<kern::String&&>(path);
    }
    for (const PathBind& b : ns.binds) {
        if (b.hidden && (str_eq(out.c_str(), out.size(), b.alias.data()) ||
                         prefix_matches(out.c_str(), out.size(), b.alias.data(), b.alias.size()))) {
            return false;
        }
    }
    auto try_apply_bind = [&](const PathBind& b) -> bool {
        if (b.hidden) return false;
        if (str_eq(out.c_str(), out.size(), b.alias.data())) {
            if (b.target.size() >= abi::kPathMax) return false;
            return out.assign(b.target.data(), b.target.size());
        }
        if (prefix_matches(out.c_str(), out.size(), b.alias.data(), b.alias.size())) {
            const size_t tail_len = out.size() - b.alias.size();
            // The suffix begins with a slash, including when binding the root.
            const size_t head = str_eq(b.target.data(), b.target.size(), "/") ? 0 : b.target.size();
            if (head + tail_len >= abi::kPathMax) return false;
            kern::String replaced;
            if (!replaced.reserve(head + tail_len)) return false;
            replaced.append(b.target.data(), head);
            replaced.append(out.c_str() + b.alias.size(), tail_len);
            out = static_cast<kern::String&&>(replaced);
            return true;
        }
        return false;
    };
    for (const PathBind& b : ns.binds)
        if (try_apply_bind(b)) return true;
    if (process_of(t).ns != 0 && !ns.isolated)
        for (const PathBind& b : g_namespaces[0].binds)
            if (try_apply_bind(b)) break;
    return true;
}

static bool same_text(const kern::String& a, const kern::ByteBuf& b) {
    return a.size() == b.size() && __builtin_memcmp(a.data(), b.data(), a.size()) == 0;
}

// A path of a call, normalized, or where symbolic links have led it. The binds come after that.
int32_t call_path(Task* t, uint64_t addr, uint64_t len, kern::String& out, uint32_t which) {
    if (len >= abi::kPathMax) return abi::kErrInval;
    kern::String raw;
    const int32_t status = copy_user_path(static_cast<hal::VirtAddr>(addr), static_cast<uint32_t>(len), raw);
    if (status != abi::kErrOk) return status;
    if (!resolve_cwd_path(t, raw.c_str(), raw.size(), out)) return abi::kErrNoEnt;
    const PathLinks& l = t->links;
    if (l.count != 0 && same_text(out, l.from[which]) && !out.assign(l.to[which].data(), l.to[which].size())) return abi::kErrNoMem;
    return abi::kErrOk;
}

bool takes_path(uint8_t op) {
    using Op = abi::OpCode;
    static constexpr Op kWithPath[] = {Op::kOpen, Op::kStat, Op::kChdir, Op::kRoot, Op::kMkdir, Op::kUnlink, Op::kRename, Op::kLink, Op::kFileControl};
    for (const Op o : kWithPath)
        if (op == static_cast<uint8_t>(o)) return true;
    return false;
}

// Keeps the target of the symbolic link that a server found in the path of a request.
bool take_link(Task& t, uint8_t op, const abi::Sqe* reply) {
    if (!takes_path(op) || !reply || reply->aux[0] != abi::kReplyLink || reply->len == 0 || reply->len >= abi::kPathMax ||
        reply->aux[1] >= abi::kPathMax || reply->aux[2] > 1 || !t.links.target.reserve(reply->len) ||
        !copy_from_user(t.links.target.data(), static_cast<hal::VirtAddr>(reply->addr), reply->len)) return false;
    t.links.target.set_size(reply->len);
    t.links.rest = static_cast<uint32_t>(reply->aux[1]);
    t.links.which = static_cast<uint32_t>(reply->aux[2]);
    return true;
}

// After a reply with kErrLink: call_path() returns the way through that link from now on.
int32_t follow_link(Task* t, const abi::Sqe& sqe) {
    static constexpr uint32_t kMaxLinks = 40;
    PathLinks& l = t->links;
    const uint32_t which = l.which;
    if (++l.count > kMaxLinks) return abi::kErrNoEnt;
    const auto op = static_cast<abi::OpCode>(sqe.opcode);
    if (l.target.empty() || (which != 0 && op != abi::OpCode::kRename && op != abi::OpCode::kLink && op != abi::OpCode::kRoot))
        return abi::kErrIo;
    const uint64_t addr = which ? sqe.aux[0] : sqe.addr, len = which ? sqe.aux[1] : sqe.len;
    kern::String path;
    const int32_t status = call_path(t, addr, len, path, which);
    if (status != abi::kErrOk) return status;
    kern::String asked = path;
    if (asked.size() != path.size()) return abi::kErrNoMem;
    if (!apply_binds(t, asked)) return abi::kErrNoEnt;

    // The server saw the end of the path behind the binds. It is that of the path itself unless the link is in the way to the bound place.
    if (l.rest >= asked.size()) return abi::kErrIo;
    size_t at = asked.size() - l.rest;
    while (at > 0 && asked[at - 1] == '/') --at;
    while (at > 0 && asked[at - 1] != '/') --at;
    const size_t tail = asked.size() - at;
    const bool alike = at > 0 && tail < path.size() && path[path.size() - tail - 1] == '/' &&
                       __builtin_memcmp(path.data() + path.size() - tail, asked.data() + at, tail) == 0;
    const kern::String& base = alike ? path : asked;

    kern::String next, to;
    const size_t dir = l.target.data()[0] == '/' ? 0 : base.size() - tail;
    if (!next.reserve(dir + l.target.size() + 1 + l.rest)) return abi::kErrNoMem;
    next.append(base.data(), dir);
    next.append(l.target.data(), l.target.size());
    next.push_back('/');
    next.append(base.data() + base.size() - l.rest, l.rest);
    if (!resolve_cwd_path(t, next.c_str(), next.size(), to)) return abi::kErrNoEnt;
    if (!same_text(path, l.to[which]) && !l.from[which].assign(path.data(), path.size())) return abi::kErrNoMem;
    return l.to[which].assign(to.data(), to.size()) ? abi::kErrOk : abi::kErrNoMem;
}

// A signal handler has calls of its own. The one it interrupts begins again with its first path.
void restart_links(Task& t) {
    if (t.pending_ipc_done && (t.links.asking || t.pending_ipc_status == abi::kErrLink)) t.pending_ipc_done = false;
    if (t.batch_ready && t.batch_results[0] == abi::kErrLink) t.batch_ready = false, t.batch_count = t.batch_done = 0;
    t.links.release();
}

// Queues kOpen for sub on a service and blocks the task until its reply (fid or error).
int32_t forward_open(Task* t, uint32_t svc_idx, const char* sub, size_t sub_len, const abi::Sqe& sqe,
                     bool* should_resched, const ControllingTty* tty, uint32_t parent_fid) {
    ServiceEndpoint& svc = g_services[svc_idx];
    if (!svc.room()) return wait_service_space(t, svc_idx, abi::OpCode::kOpen, should_resched);
    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    stamp_client(msg, t);
    msg.op = static_cast<uint32_t>(abi::OpCode::kOpen);
    msg.fid = parent_fid;
    msg.file_offset = masked_mode(t, sqe.op_flags & ~abi::kOpenCloseOnExec, abi::OpCode::kOpen);
    if (tty) {
        msg.fid = tty->fid;
        msg.file_offset |= static_cast<uint64_t>(tty->generation) << 32;
    }
    if (!fill_ipc_path(t, svc, msg, sub, sub_len)) {
        return abi::kErrNoMem;
    }
    ++svc.tail;
    const auto submitted = trace(TraceEvent::Submit, t->id, msg.req_id, svc_idx, msg.op);
    wake_service_waiters(svc_idx, submitted);
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = true;
    await_reply(*t);
    t->pending_ipc_done = false;
    t->pending_ipc_svc = static_cast<uint16_t>(svc_idx);
    t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kOpen);
    t->pending_open_inode = t->fifo_ino = 0;
    t->pending_open_flags = sqe.op_flags;
    t->pending_open_epoch = g_services[svc_idx].epoch;
    *should_resched = true;
    return abi::kErrAgain;
}

void format_dev_cpu_topo(uint32_t cpu, kern::String& out) {
    const hal::CpuTopology& tp = g_per_cpu[cpu].topo;
    if (tp.valid) {
        out.fmt("cpu=%u hwid=0x%llx package=%u die=%u core=%u thread=%u node=%u\n",
                cpu, static_cast<unsigned long long>(tp.hw_id), tp.package, tp.die, tp.core, tp.thread, tp.node);
    } else {
        out.fmt("cpu=%u hwid=0x%x package=0 die=0 core=%u thread=0 node=0\n", cpu, cpu, cpu);
    }
}

void format_dev_cpu_info(uint32_t cpu, kern::String& out) {
    const bool online = g_online_cpus.test(cpu);
    out.fmt("cpu             : %u\n", cpu);
    out.fmt("online          : %u\n", online ? 1u : 0u);
    out.fmt("arch            : %s\n", g_boot->arch_name ? g_boot->arch_name : "unknown");
    out.fmt("platform        : %s\n", g_boot->platform_name ? g_boot->platform_name : "unknown");
    out.fmt("cpus            : %u (online=%u)  page_size: %u  acpi: %u  tlb_shootdowns: %u\n",
            g_boot->cpu_count, g_online_cpu_count, g_boot->page_size,
            (g_boot->acpi_lapic_base != 0 || g_boot->acpi_ecam_base != 0) ? 1u : 0u,
            g_tlb_shootdowns);
    if (online) {
#if defined(__i386__) || defined(__x86_64__)
        auto cpuid = [](uint32_t leaf, uint32_t sub, uint32_t& a, uint32_t& b, uint32_t& c, uint32_t& d) {
            asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(d) : "a"(leaf), "c"(sub));
        };
        uint32_t max_basic = 0, vb = 0, vc = 0, vd = 0;
        cpuid(0, 0, max_basic, vb, vc, vd);
        char vendor[13]{};
        for (int i = 0; i < 4; ++i) {
            vendor[i]     = static_cast<char>((vb >> (i * 8)) & 0xFFu);
            vendor[4 + i] = static_cast<char>((vd >> (i * 8)) & 0xFFu);
            vendor[8 + i] = static_cast<char>((vc >> (i * 8)) & 0xFFu);
        }
        out.fmt("vendor_id       : %s\n", vendor);

        uint32_t max_ext = 0, e0b = 0, e0c = 0, e0d = 0;
        cpuid(0x80000000u, 0, max_ext, e0b, e0c, e0d);
        if (max_ext >= 0x80000004u) {
            char brand[49]{};
            for (uint32_t l = 0; l < 3; ++l) {
                uint32_t r[4]{};
                cpuid(0x80000002u + l, 0, r[0], r[1], r[2], r[3]);
                for (int w = 0; w < 4; ++w) {
                    for (int k = 0; k < 4; ++k) {
                        brand[l * 16 + w * 4 + k] = static_cast<char>((r[w] >> (k * 8)) & 0xFFu);
                    }
                }
            }
            const char* bp = brand;
            while (*bp == ' ') ++bp;
            out.fmt("model name      : %s\n", bp);
        }
        uint32_t f1a = 0, f1b = 0, f1c = 0, f1d = 0;
        if (max_basic >= 1u) {
            cpuid(1, 0, f1a, f1b, f1c, f1d);
            const uint32_t stepping = f1a & 0xFu;
            const uint32_t base_mod = (f1a >> 4) & 0xFu;
            const uint32_t base_fam = (f1a >> 8) & 0xFu;
            const uint32_t ext_mod  = (f1a >> 16) & 0xFu;
            const uint32_t ext_fam  = (f1a >> 20) & 0xFFu;
            const uint32_t fam = (base_fam == 15u) ? (base_fam + ext_fam) : base_fam;
            const uint32_t mod = (base_fam == 6u || base_fam == 15u) ? ((ext_mod << 4) | base_mod) : base_mod;
            out.fmt("cpu family      : %u  model: %u  stepping: %u", fam, mod, stepping);
            if ((f1d & (1u << 19)) != 0u) out.fmt("  clflush: %uB", ((f1b >> 8) & 0xFFu) * 8u);
            out.fmt("  apic_id: %u\n", (f1b >> 24) & 0xFFu);
        }
        if (max_basic >= 0x1Au) {
            uint32_t f7a = 0, f7b = 0, f7c = 0, f7d = 0;
            cpuid(7, 0, f7a, f7b, f7c, f7d);
            if (f7d & (1u << 15)) { // Hybrid part (Intel P-core / E-core)
                uint32_t ha = 0, hb = 0, hc = 0, hd = 0;
                cpuid(0x1Au, 0, ha, hb, hc, hd);
                const uint32_t ctype = (ha >> 24) & 0xFFu;
                const char* cname = (ctype == 0x40u) ? "Core (P-core)"
                                  : (ctype == 0x20u) ? "Atom (E-core)" : "hybrid";
                out.fmt("core_type       : %s (0x%02x)\n", cname, ctype);
            }
        }
        if (max_ext >= 0x80000005u) {
            uint32_t a5 = 0, b5 = 0, c5 = 0, d5 = 0;
            cpuid(0x80000005u, 0, a5, b5, c5, d5);
            const uint32_t l1d_kb = (c5 >> 24) & 0xFFu;
            const uint32_t l1i_kb = (d5 >> 24) & 0xFFu;
            if (l1d_kb != 0 || l1i_kb != 0) {
                out.fmt("cache L1        : %u KB data, %u KB inst\n", l1d_kb, l1i_kb);
            }
        }
        if (max_ext >= 0x80000006u) {
            uint32_t a6 = 0, b6 = 0, c6 = 0, d6 = 0;
            cpuid(0x80000006u, 0, a6, b6, c6, d6);
            const uint32_t l2_kb = (c6 >> 16) & 0xFFFFu;
            const uint32_t l2_line = c6 & 0xFFu;
            if (l2_kb != 0) {
                out.fmt("cache L2        : %u KB", l2_kb);
                if (l2_line != 0) out.fmt(" (line %uB)", l2_line);
                out += '\n';
            }
        }
        uint32_t e1a = 0, e1b = 0, e1c = 0, e1d = 0;
        if (max_ext >= 0x80000001u) cpuid(0x80000001u, 0, e1a, e1b, e1c, e1d);
        if (max_basic >= 1u) {
            out += "flags           :";
            auto flag = [&](bool on, const char* name) { if (on) { out += ' '; out += name; } };
            flag(f1d & (1u << 0),  "fpu");
            flag(f1d & (1u << 1),  "vme");
            flag(f1d & (1u << 2),  "de");
            flag(f1d & (1u << 3),  "pse");
            flag(f1d & (1u << 4),  "tsc");
            flag(f1d & (1u << 5),  "msr");
            flag(f1d & (1u << 6),  "pae");
            flag(f1d & (1u << 7),  "mce");
            flag(f1d & (1u << 8),  "cx8");
            flag(f1d & (1u << 9),  "apic");
            flag(f1d & (1u << 11), "sep");
            flag(f1d & (1u << 12), "mtrr");
            flag(f1d & (1u << 13), "pge");
            flag(f1d & (1u << 14), "mca");
            flag(f1d & (1u << 15), "cmov");
            flag(f1d & (1u << 16), "pat");
            flag(f1d & (1u << 17), "pse36");
            flag(f1d & (1u << 19), "clflush");
            flag(f1d & (1u << 22), "acpi");
            flag(f1d & (1u << 23), "mmx");
            flag(f1d & (1u << 24), "fxsr");
            flag(f1d & (1u << 25), "sse");
            flag(f1d & (1u << 26), "sse2");
            flag(f1d & (1u << 28), "htt");
            flag(f1c & (1u << 0),  "sse3");
            flag(f1c & (1u << 1),  "pclmulqdq");
            flag(f1c & (1u << 9),  "ssse3");
            flag(f1c & (1u << 12), "fma");
            flag(f1c & (1u << 13), "cx16");
            flag(f1c & (1u << 19), "sse4_1");
            flag(f1c & (1u << 20), "sse4_2");
            flag(f1c & (1u << 21), "x2apic");
            flag(f1c & (1u << 22), "movbe");
            flag(f1c & (1u << 23), "popcnt");
            flag(f1c & (1u << 25), "aes");
            flag(f1c & (1u << 26), "xsave");
            flag(f1c & (1u << 28), "avx");
            flag(f1c & (1u << 29), "f16c");
            flag(f1c & (1u << 30), "rdrand");
            flag(f1c & (1u << 31), "hypervisor");
            flag(e1d & (1u << 11), "syscall");
            flag(e1d & (1u << 20), "nx");
            flag(e1d & (1u << 22), "mmxext");
            flag(e1d & (1u << 26), "pdpe1gb");
            flag(e1d & (1u << 27), "rdtscp");
            flag(e1d & (1u << 29), "lm");
            flag(e1d & (1u << 30), "3dnowext");
            flag(e1d & (1u << 31), "3dnow");
            flag(e1c & (1u << 0),  "lahf_lm");
            flag(e1c & (1u << 2),  "svm");
            flag(e1c & (1u << 5),  "lzcnt");
            flag(e1c & (1u << 6),  "sse4a");
            out += '\n';
        }
#elif defined(__aarch64__)
        uint64_t midr = 0, mpidr = 0, isar0 = 0, pfr0 = 0;
        asm volatile("mrs %0, midr_el1" : "=r"(midr));
        asm volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
        asm volatile("mrs %0, id_aa64isar0_el1" : "=r"(isar0));
        asm volatile("mrs %0, id_aa64pfr0_el1" : "=r"(pfr0));
        const uint32_t impl = static_cast<uint32_t>((midr >> 24) & 0xFFu);
        const uint32_t var  = static_cast<uint32_t>((midr >> 20) & 0xFu);
        const uint32_t part = static_cast<uint32_t>((midr >> 4) & 0xFFFu);
        const uint32_t rev  = static_cast<uint32_t>(midr & 0xFu);
        const char* vendor = (impl == 0x41u) ? "ARM" : (impl == 0x42u) ? "Broadcom"
                           : (impl == 0x43u) ? "Cavium" : (impl == 0x4Eu) ? "NVIDIA"
                           : (impl == 0x50u) ? "Ampere" : (impl == 0x51u) ? "Qualcomm"
                           : (impl == 0x61u) ? "Apple" : "unknown";
        const char* model = "unknown";
        const char* ctype = nullptr;
        if (impl == 0x41u) {
            switch (part) {
            case 0xD03u: model = "Cortex-A53";  ctype = "LITTLE"; break;
            case 0xD04u: model = "Cortex-A35";  ctype = "LITTLE"; break;
            case 0xD05u: model = "Cortex-A55";  ctype = "LITTLE"; break;
            case 0xD07u: model = "Cortex-A57";  ctype = "big";    break;
            case 0xD08u: model = "Cortex-A72";  ctype = "big";    break;
            case 0xD09u: model = "Cortex-A73";  ctype = "big";    break;
            case 0xD0Au: model = "Cortex-A75";  ctype = "big";    break;
            case 0xD0Bu: model = "Cortex-A76";  ctype = "big";    break;
            case 0xD0Cu: model = "Neoverse-N1"; ctype = "big";    break;
            case 0xD0Du: model = "Cortex-A77";  ctype = "big";    break;
            case 0xD40u: model = "Neoverse-V1"; ctype = "big";    break;
            case 0xD41u: model = "Cortex-A78";  ctype = "big";    break;
            case 0xD44u: model = "Cortex-X1";   ctype = "big";    break;
            case 0xD46u: model = "Cortex-A510"; ctype = "LITTLE"; break;
            case 0xD47u: model = "Cortex-A710"; ctype = "big";    break;
            case 0xD48u: model = "Cortex-X2";   ctype = "big";    break;
            default: break;
            }
        }
        out.fmt("vendor_id       : %s (0x%02x)\n", vendor, impl);
        out.fmt("model name      : %s (part=0x%03x r%up%u)\n", model, part, var, rev);
        if (ctype) out.fmt("core_type       : %s\n", ctype);
        out.fmt("midr            : 0x%08x  mpidr: 0x%llx\n",
                static_cast<uint32_t>(midr), static_cast<unsigned long long>(mpidr));
        out += "flags           :";
        auto flag = [&](bool on, const char* name) { if (on) { out += ' '; out += name; } };
        flag(((pfr0 >> 16) & 0xFu) != 0xFu, "fp");
        flag(((pfr0 >> 20) & 0xFu) != 0xFu, "asimd");
        flag(((pfr0 >> 32) & 0xFu) >= 1u,   "sve");
        flag(((isar0 >> 4) & 0xFu) >= 1u,   "aes");
        flag(((isar0 >> 4) & 0xFu) >= 2u,   "pmull");
        flag(((isar0 >> 8) & 0xFu) >= 1u,   "sha1");
        flag(((isar0 >> 12) & 0xFu) >= 1u,  "sha2");
        flag(((isar0 >> 16) & 0xFu) >= 1u,  "crc32");
        flag(((isar0 >> 20) & 0xFu) >= 2u,  "atomics");
        out += '\n';
#elif defined(__arm__)
        uint32_t midr = 0, mpidr = 0;
        asm volatile("mrc p15, 0, %0, c0, c0, 0" : "=r"(midr));
        asm volatile("mrc p15, 0, %0, c0, c0, 5" : "=r"(mpidr));
        const uint32_t impl = (midr >> 24) & 0xFFu;
        const uint32_t var  = (midr >> 20) & 0xFu;
        const uint32_t part = (midr >> 4) & 0xFFFu;
        const uint32_t rev  = midr & 0xFu;
        const char* model = (part == 0xB76u) ? "ARM1176" : (part == 0xC07u) ? "Cortex-A7"
                          : (part == 0xC09u) ? "Cortex-A9" : (part == 0xC0Fu) ? "Cortex-A15"
                          : (part == 0xD03u) ? "Cortex-A53" : "unknown";
        const char* ctype = (part == 0xC07u || part == 0xD03u) ? "LITTLE"
                          : (part == 0xC0Fu) ? "big" : nullptr;
        out.fmt("vendor_id       : %s (0x%02x)\n", impl == 0x41u ? "ARM" : "unknown", impl);
        out.fmt("model name      : %s (part=0x%03x r%up%u)\n", model, part, var, rev);
        if (ctype) out.fmt("core_type       : %s\n", ctype);
        out.fmt("midr            : 0x%08x  mpidr: 0x%08x\n", midr, mpidr);
#endif
    }
    if ((g_boot->acpi_lapic_base != 0 || g_boot->acpi_ioapic_base != 0 ||
         g_boot->acpi_ecam_base != 0 || g_boot->acpi_hpet_hz != 0) &&
        (!current_task() || current_task()->uid == 0 || (current_task()->caps & kCapSuper) != 0)) {
        out += "hardware        :";
        if (g_boot->acpi_lapic_base != 0)  out.fmt(" lapic=0x%llx", static_cast<unsigned long long>(g_boot->acpi_lapic_base));
        if (g_boot->acpi_ioapic_base != 0) out.fmt(" ioapic=0x%llx", static_cast<unsigned long long>(g_boot->acpi_ioapic_base));
        if (g_boot->acpi_ecam_base != 0)   out.fmt(" ecam=0x%llx", static_cast<unsigned long long>(g_boot->acpi_ecam_base));
        if (g_boot->acpi_hpet_hz != 0)     out.fmt(" hpet_hz=%llu", static_cast<unsigned long long>(g_boot->acpi_hpet_hz));
        out += '\n';
    }
    out.fmt("stats           : ticks=%u switches=%u syscalls=%u ipi=%u tlb=%u\n",
            g_per_cpu[cpu].ticks, g_per_cpu[cpu].switches, g_per_cpu[cpu].syscalls,
            g_per_cpu[cpu].ipi_count, g_per_cpu[cpu].tlb_flushes);
}

// "/dev/dt<path>" of the boot device tree node whose FDT_BEGIN_NODE is at node - 1
static void format_dt_path(uint32_t node, kern::String& out) {
    hal::fdt::FdtView fdt;
    if (!node || !open_boot_fdt(fdt)) return;
    fdt.walk([&](const hal::fdt::Node& n) {
        if (n.offset + 1u != node) return;
        const size_t len = n.path(nullptr, 0);
        out.append("/dev/dt", 7);
        const size_t at = out.size();
        for (size_t i = 0; i < len; ++i) out.push_back('/');
        if (out.size() == at + len) n.path_chars([&](size_t i, char c) { out.data()[at + i] = c; }, len);
        out.push_back('\n');
    });
}

void format_dev_bus_attr(uint32_t bus, uint32_t idx, uint32_t aid, kern::String& out) {
    if (bus == 1 && idx < g_pci_devs.size()) {
        const PciDevice& d = g_pci_devs[idx];
        if (aid == 1) out.fmt("0x%04x\n", d.vendor);
        else if (aid == 2) out.fmt("0x%04x\n", d.device);
        else if (aid == 3) out.fmt("0x%02x\n", d.cls);
        else if (aid == 4) out.fmt("0x%02x\n", d.sub);
        else if (aid == 5) out.fmt("%u\n", d.irq);
        else if (aid == 6) out.fmt("%u\n", (d.cmd & (abi::kPciCmdIoSpace | abi::kPciCmdMemSpace)) ? 1u : 0u);
        else if (aid == 7) out.fmt("%u\n", (d.cmd & abi::kPciCmdBusMaster) ? 1u : 0u);
        else if (aid == 8) out.fmt("%s\n", d.driver[0] ? d.driver : "none");
        else if (aid == 9) out.fmt("%s\n", abi::pci_device_name(d.vendor, d.device, d.cls, d.sub));
        else if (aid == 10) {
            for (uint32_t b = 0; b < abi::kPciNumBars; ++b) {
                if (d.bars[b].size == 0) continue;
                out.fmt("bar%u=0x%llx size=%llu flags=%s%s\n", b,
                        static_cast<unsigned long long>(d.bars[b].addr),
                        static_cast<unsigned long long>(d.bars[b].size),
                        (d.bars[b].flags & abi::kPciBarIo) ? "io" :
                            ((d.bars[b].flags & abi::kPciBarMem64) ? "mem64" : "mem32"),
                        (d.bars[b].flags & abi::kPciBarPrefetch) ? ",pref" : "");
            }
        }
    } else if (bus == 2 && idx < g_isa_dev_count) {
        const auto& d = g_isa_devs[idx];
        if (aid == 1) out.fmt("%s\n", d.pnp_id[0] ? d.pnp_id : "none");
        else if (aid == 2) out.fmt("%s\n", d.name[0] ? d.name : abi::isa_pnp_device_name(d.pnp_id));
        else if (aid == 3) out.fmt("%u\n", static_cast<unsigned>(d.csn));
        else if (aid == 4) out.fmt("0x%x/%u\n", static_cast<unsigned>(d.io_base), static_cast<unsigned>(d.io_len));
        else if (aid == 5) out.fmt("0x%x/0x%x\n", static_cast<unsigned>(d.mem_base), static_cast<unsigned>(d.mem_len));
        else if (aid == 6) out.fmt("%u\n", static_cast<unsigned>(d.irq));
        else if (aid == 7) out.fmt("%u\n", static_cast<unsigned>(d.dma));
    } else if (bus == 3 && idx < g_dt_bus_devs.size()) {
        const DtBusDev& d = g_dt_bus_devs[idx];
        if (aid == 1) out.fmt("%s\n", d.compat);
        else if (aid == 2) out.fmt("0x%llx\n", static_cast<unsigned long long>(d.reg_addr));
        else if (aid == 3) out.fmt("0x%llx\n", static_cast<unsigned long long>(d.reg_size));
        else if (aid == 4) out.fmt("%u\n", d.irq);
        else if (aid == 5) format_dt_path(d.dt_node, out);
    } else if (bus == 4 && idx < g_boot->cpu_count) {
        if (aid == 1) out.fmt("%s\n", g_boot->arch_name);
        else if (aid == 2) out.fmt("%s\n", g_boot->platform_name);
        else if (aid == 3) {
#if defined(__i386__) || defined(__x86_64__)
            uint32_t a = 0, vb = 0, vc = 0, vd = 0;
            asm volatile("cpuid" : "=a"(a), "=b"(vb), "=c"(vc), "=d"(vd) : "a"(0u), "c"(0u));
            char vendor[13]{};
            for (int i = 0; i < 4; ++i) {
                vendor[i]     = static_cast<char>((vb >> (i * 8)) & 0xFFu);
                vendor[4 + i] = static_cast<char>((vd >> (i * 8)) & 0xFFu);
                vendor[8 + i] = static_cast<char>((vc >> (i * 8)) & 0xFFu);
            }
            out.fmt("%s\n", vendor);
#elif defined(__aarch64__)
            uint64_t midr = 0;
            asm volatile("mrs %0, midr_el1" : "=r"(midr));
            const uint32_t impl = static_cast<uint32_t>((midr >> 24) & 0xFFu);
            out.fmt("%s\n", impl == 0x41u ? "ARM" : impl == 0x61u ? "Apple" : g_boot->arch_name);
#else
            out.fmt("%s\n", g_boot->arch_name);
#endif
        } else if (aid == 4) {
            out.fmt("%u\n", g_online_cpus.test(idx) ? 1u : 0u);
        } else if (aid == 5) {
            format_dev_cpu_info(idx, out);
        } else if (aid == 6) {
            format_dev_cpu_topo(idx, out);
        }
    }
}

bool open_boot_fdt(hal::fdt::FdtView& fdt) {
    if (!g_boot || g_boot->platform_blob == 0 || g_dt_node_count == 0) return false;
    return hal::fdt::FdtView::parse(
        g_boot->phys_map_base + static_cast<uintptr_t>(g_boot->platform_blob), fdt);
}

int32_t prefix_service(const char* resolved, size_t resolved_len) {
    int32_t best_svc = -1;
    size_t best_len = 0;
    for (size_t i = 0; i < g_services.size(); ++i) {
        if (g_services[i].active && g_services[i].is_prefix &&
            g_services[i].path.size() > best_len &&
            (prefix_matches(resolved, resolved_len, g_services[i].path.data(), g_services[i].path.size()) ||
             str_eq(resolved, resolved_len, g_services[i].path.data()))) {
            best_svc = static_cast<int32_t>(i);
            best_len = g_services[i].path.size();
        }
    }
    return best_svc;
}

int32_t controlling_tty(Task& process, uint64_t fd, ControllingTty& out) {
    if (fd > UINT32_MAX || !process.fds.open(static_cast<uint32_t>(fd))) return abi::kErrBadFd;
    const FdEntry& entry = process.fds[static_cast<uint32_t>(fd)];
    const ServiceEndpoint* svc = service_of(entry);
    if (!svc || !svc->terminal || ((svc->is_prefix || svc->open_notify) && !entry.tty_generation))
        return abi::kErrNotTty;
    constexpr uint32_t rw = abi::kOpenRead | abi::kOpenWrite;
    if ((entry.flags & rw) != rw) return abi::kErrPerm;
    out = {entry.service_idx, entry.epoch, entry.server_fid, entry.tty_generation};
    return abi::kErrOk;
}

bool in_group(Task& t, uint32_t gid) {
    const kern::ByteBuf& groups = process_of(&t).groups;
    if (t.gid == gid) return true;
    for (size_t i = 0; i + sizeof(uint16_t) <= groups.size(); i += sizeof(uint16_t)) {
        uint16_t g;
        __builtin_memcpy(&g, groups.data() + i, sizeof(g));
        if (g == gid) return true;
    }
    return false;
}

// The supplementary groups in uint16_t[len] at addr
static int32_t set_groups(kern::ByteBuf& groups, const abi::Sqe& sqe) {
    if (sqe.len > 0x10000u) return abi::kErrInval;
    const size_t bytes = static_cast<size_t>(sqe.len) * sizeof(uint16_t);
    kern::ByteBuf next{};
    ByteBufGuard guard{next};
    if (bytes != 0) {
        if (!next.reserve(bytes)) return abi::kErrNoMem;
        next.set_size(bytes);
        if (!copy_from_user(next.data(), static_cast<hal::VirtAddr>(sqe.addr), bytes)) return abi::kErrInval;
    }
    return groups.assign(next) ? abi::kErrOk : abi::kErrNoMem;
}

int32_t handle_groups(Task* t, const abi::Sqe& sqe) {
    kern::ByteBuf& groups = process_of(t).groups;
    const size_t bytes = static_cast<size_t>(sqe.len) * sizeof(uint16_t);
    if (sqe.op_flags == abi::kGroupsTest) {
        Task* const who = find_task_by_id(sqe.handle);
        return who ? in_group(*who, sqe.len) : 0;
    }
    if (sqe.op_flags == abi::kGroupsGet) {
        if (sqe.len != 0 && (bytes < groups.size() || (!groups.empty() &&
            !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), groups.data(), groups.size())))) return abi::kErrInval;
        return static_cast<int32_t>(groups.size() / sizeof(uint16_t));
    }
    if (sqe.op_flags != abi::kGroupsSet) return abi::kErrInval;
    if (t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
    return set_groups(groups, sqe);
}

int32_t handle_set_uid(Task* t, const abi::Sqe& sqe) {
    if (sqe.handle == 0xFFFFFFFFu) return static_cast<int32_t>((static_cast<uint32_t>(t->gid) << 16) | t->uid);
    if (t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
    if (sqe.handle > 0xFFFFu || sqe.op_flags > 0xFFFFu) return abi::kErrInval;
    constexpr uint32_t kUserCaps = kCapSpawn | kCapBind;
    Task* who = &process_of(t);
    uint32_t more = 0;
    if (sqe.aux[0] != 0) {
        Task* const client = waiting_client(static_cast<uint32_t>(sqe.aux[0]), static_cast<uint32_t>(process_idx()));
        if (!client) return abi::kErrNoEnt;
        who = &process_of(client);
        if (who->debug != 0) return abi::kErrBusy; // its debugger would get the rights, too
        if (const int32_t rc = set_groups(who->groups, sqe); rc != abi::kErrOk) return rc;
        if (sqe.handle == 0) more = t->caps & (kCapSuper | abi::kCapHwCtl | kUserCaps);
    }
    const auto set_ids = [&](Task& th) {
        th.uid = static_cast<uint16_t>(sqe.handle);
        th.gid = static_cast<uint16_t>(sqe.op_flags);
        th.caps = th.uid != 0 ? th.caps & kUserCaps : th.caps | more;
    };
    set_ids(*who);
    for_threads(*who, set_ids);
    return abi::kErrOk;
}

uint32_t masked_mode(const Task* t, uint32_t flags, abi::OpCode op) {
    if ((flags & abi::kCreateMode) == 0) {
        if (op == abi::OpCode::kOpen && (flags & abi::kOpenCreate) == 0) return flags;
        flags |= abi::kCreateMode | (op == abi::OpCode::kMkdir ? 0777u : 0666u) << abi::kCreateModeShift;
    }
    return flags & ~(static_cast<uint32_t>(process_of(t).umask) << abi::kCreateModeShift);
}

bool may_open_service(Task& t, const ServiceEndpoint& svc, uint32_t flags) {
    if (t.uid == 0 || (t.caps & kCapSuper) != 0) return true;
    const uint32_t bits = t.uid == svc.uid ? svc.mode >> 6 : in_group(t, svc.gid) ? svc.mode >> 3 : svc.mode;
    if ((flags & (abi::kOpenRead | abi::kOpenWrite)) == 0) flags |= abi::kOpenRead; // it could still be mapped or controlled
    return ((flags & abi::kOpenRead) == 0 || (bits & 4u) != 0) && ((flags & abi::kOpenWrite) == 0 || (bits & 2u) != 0);
}

// Count waiting endpoints too. A peer may open and close before its partner runs.
static int32_t join_fifo(Task& t, bool* should_resched) {
    const uint32_t flags = t.pending_open_flags;
    const bool read = flags & abi::kOpenRead, write = flags & abi::kOpenWrite;
    if (!read && !write) return abi::kErrInval;
    if (!t.opening_fifo) {
        uint32_t idx = 0;
        for (; idx < g_pipes.size(); ++idx) {
            const Pipe& p = g_pipes[idx];
            if (p.active && p.fifo_ino == t.fifo_ino && p.fifo_svc == t.pending_ipc_svc && p.fifo_epoch == t.pending_open_epoch) break;
        }
        if (idx == g_pipes.size()) {
            idx = pipe_create();
            if (idx == kNoPipe) return abi::kErrNoMem;
            Pipe& p = g_pipes[idx];
            p.read_open = p.write_open = 0;
            p.fifo_ino = t.fifo_ino;
            p.fifo_svc = t.pending_ipc_svc;
            p.fifo_epoch = t.pending_open_epoch;
        }
        Pipe& p = g_pipes[idx];
        t.opening_fifo = idx + 1;
        t.fifo_seen = p.rendezvous;
        if (read) ++p.read_open;
        if (write) ++p.write_open;
        if (p.read_open && p.write_open) {
            ++p.rendezvous;
            wake_pipe_waiters(idx, 3);
            wake_pipe_pollers(p);
        }
    }
    const uint32_t idx = t.opening_fifo - 1;
    if (g_pipes[idx].rendezvous != t.fifo_seen) return abi::kErrOk;
    if (flags & abi::kOpenNonBlock) return read ? abi::kErrOk : abi::kErrNoXio;
    t.wait_on(WaitOn::kPipe, idx);
    t.blocked_pipe_idx = static_cast<int32_t>(idx);
    t.blocked_pipe_dir = 3;
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_open(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kOpen)) {
        release_pending_path_shm(t);
        const bool link = t->pending_ipc_status == abi::kErrLink;
        if (t->pending_ipc_status >= 0 && t->fifo_ino) {
            const int32_t rc = join_fifo(*t, should_resched);
            if (rc == abi::kErrAgain) return rc;
            if (rc < 0) {
                give_up_open(*t);
                t->pending_ipc_op = 0;
                return rc;
            }
        }
        int32_t fd = link ? follow_link(t, sqe) : t->pending_ipc_status < 0 ? t->pending_ipc_status
                         : alloc_fd(t, FdKind::kService, t->pending_ipc_svc, t->pending_open_flags,
                                    static_cast<uint32_t>(t->pending_ipc_status), t->pending_open_epoch);
        if (fd >= 0 && !link) {
            FdEntry& e = process_of(t).fds[fd];
            e.tty_generation = t->pending_tty_generation;
            if (OpenFile* f = open_file(e)) {
                f->path = t->open_path;
                t->open_path = {};
                f->inode = t->pending_open_inode;
                f->fifo = t->opening_fifo;
                if (f->fifo) f->fifo_seen = t->fifo_seen;
                t->opening_fifo = 0;
                f->nonblock = (e.flags & abi::kOpenNonBlock) != 0;
            } else if (t->opening_fifo) {
                process_of(t).fds.drop(fd);
                fd = abi::kErrNoMem;
            }
        }
        t->open_path.release();
        if (fd < 0) give_up_open(*t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        if (!link || fd < 0) return fd;
    }
    kern::String norm_path;
    const int32_t cerr = call_path(t, sqe.addr, sqe.len, norm_path);
    if (cerr != abi::kErrOk) return cerr;
    if (!apply_binds(t, norm_path)) return abi::kErrNoEnt;
    const char* resolved = norm_path.c_str();
    const size_t resolved_len = norm_path.size();

    // Resolve after namespace translation, before the console alias. A new
    // open has independent status flags even when all three streams are pipes.
    if (str_eq(resolved, resolved_len, "/dev/tty")) {
        const ControllingTty& tty = process_of(t).ctty;
        if (!tty.epoch || tty.service >= g_services.size()) return abi::kErrNoXio;
        const ServiceEndpoint& svc = g_services[tty.service];
        if (!svc.active || !svc.terminal || svc.epoch != tty.epoch) return abi::kErrNoXio;
        if (abi::must_create(sqe.op_flags)) return abi::kErrExists;
        if (tty.generation) return forward_open(t, tty.service, ".", 1, sqe, should_resched, &tty);
        return alloc_fd(t, FdKind::kService, tty.service, sqe.op_flags, 0, tty.epoch);
    }

    // 1. Files that servers registered (e.g., /dev/cons).
    if (const int32_t i = exact_service(resolved, resolved_len); i >= 0) {
        const auto idx = static_cast<uint32_t>(i);
        if (abi::must_create(sqe.op_flags)) return abi::kErrExists;
        if (!may_open_service(*t, g_services[idx], sqe.op_flags)) return abi::kErrPerm;
        if (g_services[idx].open_notify) return forward_open(t, idx, ".", 1, sqe, should_resched);
        return alloc_fd(t, FdKind::kService, idx, sqe.op_flags, 0, g_services[idx].epoch);
    }

    // 2. Longest-prefix match for mounted Plan 9 filesystem servers (e.g., /ext2 -> /ext2/etc/hostname, / -> /etc/motd).
    const int32_t best_svc = prefix_service(resolved, resolved_len);
    if (best_svc >= 0) {
        const size_t best_len = g_services[best_svc].path.size();
        if (best_len == 1u && is_kernel_mount_path(resolved, resolved_len)) {
            return open_kernel_path(t, sqe, resolved, resolved_len);
        }
        if (!may_open_service(*t, g_services[best_svc], sqe.op_flags)) return abi::kErrPerm;
        const char* sub = nullptr;
        size_t sub_len = 0u;
        prefix_subpath(resolved, resolved_len, best_len, sub, sub_len);
        const int32_t rc = forward_open(t, static_cast<uint32_t>(best_svc), sub, sub_len, sqe, should_resched);
        if (rc == abi::kErrAgain && t->blocked_needs_reply) (void)t->open_path.assign(resolved, resolved_len);
        return rc;
    }

    return open_kernel_path(t, sqe, resolved, resolved_len);
}

// Whether a mount or a bind may be at a name of an open directory: then only its path tells.
static bool may_be_mounted(Task* t, const ServiceEndpoint& parent, const kern::String& name) {
    const auto under_parent = [&](const char* path, size_t len) {
        if (parent.path.size() == 1u && parent.path.data()[0] == '/') return len > 1u && path[0] == '/';
        return len > parent.path.size() &&
               str_eq(path, parent.path.size(), parent.path.data()) &&
               path[parent.path.size()] == '/';
    };
    const auto ends = [&](const char* path, size_t len) {
        return under_parent(path, len) && len > name.size() && path[len - name.size() - 1u] == '/' &&
               str_eq(path + len - name.size(), name.size(), name.c_str());
    };
    for (size_t i = 0; i < g_services.size(); ++i)
        if (g_services[i].active && ends(g_services[i].path.data(), g_services[i].path.size())) return true;
    if (g_namespaces.size() != 0)
        for (const PathBind& b : g_namespaces[process_of(t).ns].binds)
            if (ends(b.alias.data(), b.alias.size())) return true;
    kern::String path("/");
    path.append(name);
    return parent.path.size() == 1u && is_kernel_mount_path(path.c_str(), path.size());
}

int32_t handle_open_at(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kOpen)) return handle_open(t, sqe, should_resched);
    if (sqe.len == 0 || (sqe.op_flags & abi::kOpenNoFollow) == 0) return abi::kErrInval;
    if (sqe.len > abi::kNameMax) return abi::kErrNoEnt; // as by path
    char text[abi::kNameMax];
    if (!copy_from_user(text, static_cast<hal::VirtAddr>(sqe.addr), sqe.len)) return abi::kErrPerm;
    for (uint32_t i = 0; i < sqe.len; ++i)
        if (text[i] == '\0' || text[i] == '/') return abi::kErrInval;
    if (text[0] == '.' && (sqe.len == 1 || (sqe.len == 2 && text[1] == '.'))) return abi::kErrInval;
    if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
    const FdEntry& parent = process_of(t).fds[sqe.handle];
    const ServiceEndpoint* const svc = service_of(parent);
    kern::String name;
    if (!name.assign(text, sqe.len)) return abi::kErrNoMem;
    if (!svc || !svc->open_at || parent.server_fid == 0 || may_be_mounted(t, *svc, name)) return abi::kErrNotImpl;
    if (!may_open_service(*t, *svc, sqe.op_flags)) return abi::kErrPerm;
    const int32_t rc = forward_open(t, parent.service_idx, name.c_str(), name.size(), sqe, should_resched, nullptr, parent.server_fid);
    const OpenFile* const dir = parent.file != 0 ? &g_open_files[parent.file] : nullptr;
    if (rc == abi::kErrAgain && t->blocked_needs_reply && dir && !dir->path.empty()) {
        kern::String path(dir->path.data(), dir->path.size());
        if (path.size() > 1u) path.append("/");
        path.append(name);
        (void)t->open_path.assign(path.c_str(), path.size());
    }
    return rc;
}

static bool put_mtime(const abi::Sqe& sqe, const abi::ClockTime& mtime) {
    return !(sqe.op_flags & abi::kStatMtime) ||
           (sqe.aux[1] && copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[1]), &mtime, sizeof(mtime)));
}

static int32_t put_stat(const abi::Sqe& sqe, const abi::StatInfo& info) {
    const auto to = static_cast<hal::VirtAddr>(sqe.aux[0]);
    return to == 0 || copy_to_user(to, &info, sizeof(info)) ? abi::kErrOk : abi::kErrPerm;
}

static int32_t put_mount(const abi::Sqe& sqe, const ServiceEndpoint& svc) {
    if (!svc.active || !svc.fs_space) return abi::kErrNotImpl;
    const auto& mount = svc.path;
    if (mount.size() >= sqe.aux[1]) return abi::kErrTooBig;
    const auto out = static_cast<hal::VirtAddr>(sqe.aux[0]);
    return copy_to_user(out, mount.data(), mount.size() + 1) ? abi::kErrOk : abi::kErrPerm;
}

int32_t put_synthetic_stat(const abi::Sqe& sqe, const abi::StatInfo& info) {
    if (!put_mtime(sqe, {g_boot_epoch, 0, 0})) return abi::kErrPerm;
    return put_stat(sqe, info);
}

// Asks a server about a path below it, or about its open file fid; the call waits for the reply.
int32_t send_meta_op(Task* t, uint32_t svc_idx, abi::OpCode op, uint32_t op_flags, const char* sub, size_t sub_len, uint32_t fid,
                     bool* should_resched, uint32_t payload) {
    ServiceEndpoint& svc = g_services[svc_idx];
    if (op == abi::OpCode::kFileControl) {
        if (!svc.file_control) return abi::kErrNotImpl;
        if (!validate_shm_range(payload, 0, 4096, nullptr, true)) return abi::kErrInval;
    }
    if (!svc.room()) return wait_service_space(t, svc_idx, op, should_resched);
    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    stamp_client(msg, t);
    msg.file_offset = op == abi::OpCode::kStat ? op_flags & abi::kStatNoFollow
                    : op == abi::OpCode::kMkdir ? masked_mode(t, op_flags, op) : op_flags;
    if (op == abi::OpCode::kFileControl) {
        shm_grant(svc.owner_task_idx, payload);
        msg.file_offset |= static_cast<uint64_t>(payload) << 32;
    }
    msg.op = static_cast<uint32_t>(op);
    msg.fid = fid;
    if (op == abi::OpCode::kMap) {
        msg.file_offset |= static_cast<uint64_t>(g_boot->page_size) << 32;
        msg.len = payload;
    }
    if (fid == 0 && op != abi::OpCode::kAdvise && !fill_ipc_path(t, svc, msg, sub, sub_len)) {
        return abi::kErrNoMem;
    }
    ++svc.tail;
    const auto submitted = trace(TraceEvent::Submit, t->id, msg.req_id, svc_idx, msg.op);
    wake_service_waiters(svc_idx, submitted);
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = true;
    await_reply(*t);
    t->pending_ipc_done = false;
    t->pending_ipc_svc = svc_idx;
    t->pending_ipc_op = static_cast<uint8_t>(op);
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t stat_open_file(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
    const FdEntry& fd = process_of(t).fds[sqe.handle];
    if (const int32_t st = kernel_fd_op(t, sqe, abi::OpCode::kStat, fd); st != abi::kErrNotImpl) return st;
    const ServiceEndpoint* svc = service_of(fd);
    if (!svc || fd.server_fid == 0 || !svc->files) return put_synthetic_stat(sqe, {.inode = 0, .kind = 4, .size = 0, .blocks = 0});
    return send_meta_op(t, fd.service_idx, abi::OpCode::kStat, 0, nullptr, 0, fd.server_fid, should_resched);
}

// A server of devices that knows no attributes but kStat
static bool serves_devices(const ServiceEndpoint& svc) { return svc.is_prefix && !svc.files && !svc.file_control; }

int32_t handle_prefix_meta_op(Task* t, const abi::Sqe& sqe, abi::OpCode op, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(op)) {
        release_pending_path_shm(t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        const int32_t st = t->pending_ipc_status == abi::kErrLink ? follow_link(t, sqe) : t->pending_ipc_status;
        if (t->pending_ipc_status == abi::kErrLink && st == abi::kErrOk) return handle_prefix_meta_op(t, sqe, op, should_resched);
        if (op == abi::OpCode::kFileControl && serves_devices(g_services[t->pending_ipc_svc])) {
            kern::String path;
            const int32_t status = call_path(t, sqe.addr, sqe.len, path);
            if (status != abi::kErrOk) return status;
            return device_server_reply(t, sqe, t->pending_ipc_svc, st, path.c_str(), path.size());
        }
        if (op == abi::OpCode::kFileControl && st == 0 &&
            sqe.op_flags <= static_cast<uint32_t>(abi::FileControl::kLstat))
            return static_cast<int32_t>(t->pending_ipc_svc + 1); // device identity within this boot
        if (op == abi::OpCode::kStat && st >= 0) {
            // A symlink may have redirected the stat to a different filesystem.
            if (sqe.addr && (sqe.op_flags & abi::kStatMount)) return put_mount(sqe, g_services[t->pending_ipc_svc]);
            if (!put_mtime(sqe, t->pending_mtime)) return abi::kErrPerm;
            const uint32_t u = static_cast<uint32_t>(st), size = (u & 0x0FFFFFFFu) | t->pending_stat_high;
            const int32_t rc = put_stat(sqe, {.inode = 0, .kind = (u >> 28) & 0xFu, .size = size, .blocks = size / 512u + (size % 512u != 0)});
            if (rc == 0 && (sqe.op_flags & abi::kStatMode) && (t->pending_stat_mode & abi::kStatModeValid))
                return t->pending_stat_mode;
            return rc;
        }
        return st;
    }
    if (op == abi::OpCode::kFileControl && sqe.addr == 0) {
        if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
        const FdEntry& fd = process_of(t).fds[sqe.handle];
        const bool sync = sqe.op_flags == static_cast<uint32_t>(abi::FileControl::kSync);
        const ServiceEndpoint* const svc = service_of(fd);
        // a block device stores what its server still holds
        const bool sync_block = sync && svc && fd.server_fid && svc->block && svc->file_control;
        if (!sync_block && (!svc || !fd.server_fid || !svc->is_prefix)) return kernel_fd_op(t, sqe, op, fd);
        return send_meta_op(t, fd.service_idx, op, sqe.op_flags, nullptr, 0, fd.server_fid, should_resched,
                            static_cast<uint32_t>(sqe.aux[0]));
    }
    if (op == abi::OpCode::kStat && sqe.addr == 0) return stat_open_file(t, sqe, should_resched);
    kern::String path_str;
    const int32_t cerr = call_path(t, sqe.addr, sqe.len, path_str);
    if (cerr != abi::kErrOk) return cerr;
    if (!apply_binds(t, path_str)) return abi::kErrNoEnt;
    const char* path = path_str.c_str();
    const size_t plen = path_str.size();
    if (const int32_t svc = exact_service(path, plen); svc >= 0) return kernel_path_op(t, sqe, op, path, plen, svc);
    int32_t best_svc = prefix_service(path, plen);
    if (best_svc >= 0 && g_services[best_svc].path.size() == 1u && is_kernel_mount_path(path, plen)) {
        best_svc = -1;
    }
    if (best_svc < 0) return kernel_path_op(t, sqe, op, path, plen, -1);
    const ServiceEndpoint& svc = g_services[best_svc];
    const size_t best_len = svc.path.size();
    const bool is_root = (plen == best_len);
    if (op == abi::OpCode::kStat && is_root && (sqe.op_flags & abi::kStatMount)) return put_mount(sqe, svc);
    if (op == abi::OpCode::kStat && is_root && !svc.files) return put_synthetic_stat(sqe, {.inode = 0, .kind = 2, .size = 0, .blocks = 0});
    const char* sub = nullptr;
    size_t sub_len = 0u;
    prefix_subpath(path, plen, best_len, sub, sub_len);
    if (op == abi::OpCode::kFileControl && serves_devices(svc)) {
        if (is_root) return device_server_reply(t, sqe, static_cast<uint32_t>(best_svc), 2 << 28, path, plen);
        const int32_t status = send_meta_op(t, static_cast<uint32_t>(best_svc), abi::OpCode::kStat, 0, sub, sub_len, 0, should_resched);
        if (status == abi::kErrAgain && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kStat)) {
            t->pending_ipc_op = static_cast<uint8_t>(op);
            t->pending_ipc_svc = static_cast<uint32_t>(best_svc);
        }
        return status;
    }
    return send_meta_op(t, static_cast<uint32_t>(best_svc), op, sqe.op_flags, sub, sub_len,
                        0, should_resched, static_cast<uint32_t>(sqe.aux[0]));
}

int32_t handle_unlink(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    return handle_prefix_meta_op(t, sqe, abi::OpCode::kUnlink, should_resched);
}

// kRename and kLink
int32_t handle_rename(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == sqe.opcode) {
        release_pending_path_shm(t);
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        const int32_t st = t->pending_ipc_status;
        PathLinks& l = t->links;
        const bool asking = l.asking, target = asking && l.asked == 3;
        l.asking = false;
        if (st == abi::kErrLink) {
            if (asking) l.which = target, l.asked &= ~(1u << l.which);
            const int32_t status = follow_link(t, sqe);
            if (status != abi::kErrOk) return status;
        } else if (!asking || (st < 0 && st != abi::kErrNotImpl && !(target && st == abi::kErrNoEnt))) {
            return st;
        }
    }
    kern::String src_str, dst_str;
    const int32_t err_s = call_path(t, sqe.addr, sqe.len, src_str);
    if (err_s != abi::kErrOk) return err_s;
    const int32_t err_d = call_path(t, sqe.aux[0], sqe.aux[1], dst_str, 1);
    if (err_d != abi::kErrOk) return err_d;
    if (!apply_binds(t, src_str) || !apply_binds(t, dst_str)) return abi::kErrNoEnt;
    const char* src = src_str.c_str();
    const size_t slen = src_str.size();
    const char* dst = dst_str.c_str();
    const size_t dlen = dst_str.size();

    const int32_t best_svc = prefix_service(src, slen), dst_svc = prefix_service(dst, dlen);
    const bool kernel_src = exact_service(src, slen) >= 0 || best_svc < 0 || (g_services[best_svc].path.size() == 1u && is_kernel_mount_path(src, slen));
    if (kernel_src) return kernel_path_op(t, sqe, abi::OpCode::kUnlink, src, slen, exact_service(src, slen));
    if (dst_svc < 0) return abi::kErrPerm;
    const size_t best_len = g_services[best_svc].path.size();
    if (slen == best_len || dlen == g_services[dst_svc].path.size()) return abi::kErrBusy; // a mount point
    if (best_svc != dst_svc) {
        // Symbolic links may still lead to the same file system.
        PathLinks& l = t->links;
        if (l.asked == 3) return abi::kErrXDev;
        const bool first = (l.asked & 1u) == 0;
        const char* sub = nullptr;
        size_t sub_len = 0u;
        if (first) prefix_subpath(src, slen, best_len, sub, sub_len);
        else prefix_subpath(dst, dlen, g_services[dst_svc].path.size(), sub, sub_len);
        const int32_t status = send_meta_op(t, static_cast<uint32_t>(first ? best_svc : dst_svc), abi::OpCode::kStat, abi::kStatNoFollow,
                                            sub, sub_len, 0, should_resched);
        if (status == abi::kErrAgain && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kStat)) {
            t->pending_ipc_op = sqe.opcode;
            if (t->blocked_space_svc1 == 0) l.asking = true, l.asked |= first ? 1u : 2u;
        }
        return status;
    }
    if (best_len == 1u && (is_kernel_mount_path(src, slen) || is_kernel_mount_path(dst, dlen))) return abi::kErrPerm;
    ServiceEndpoint& svc = g_services[best_svc];
    if (!svc.room()) return wait_service_space(t, static_cast<uint32_t>(best_svc), static_cast<abi::OpCode>(sqe.opcode), should_resched);
    const char* ssub = nullptr;
    const char* dsub = nullptr;
    size_t sslen = 0u, dslen = 0u;
    prefix_subpath(src, slen, best_len, ssub, sslen);
    prefix_subpath(dst, dlen, best_len, dsub, dslen);

    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    stamp_client(msg, t);
    msg.op = sqe.opcode;
    if (!fill_ipc_rename_paths(t, svc, msg, ssub, sslen, dsub, dslen)) {
        return abi::kErrNoMem;
    }
    ++svc.tail;
    const auto submitted = trace(TraceEvent::Submit, t->id, msg.req_id, static_cast<uint32_t>(best_svc), msg.op);
    wake_service_waiters(static_cast<uint32_t>(best_svc), submitted);
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = true;
    await_reply(*t);
    t->pending_ipc_done = false;
    t->pending_ipc_op = sqe.opcode;
    *should_resched = true;
    return abi::kErrAgain;
}

ShmObject* shm_obj_locked(uint32_t shm_id) {
    if (shm_id == 0 || shm_id > g_shm.size()) return nullptr;
    ShmObject& o = g_shm[shm_id - 1u];
    return o.npages != 0 ? &o : nullptr;
}

size_t dma_kept_pages(const DmaKeep& k) {
    size_t n = k.pages.size();
    kern::SpinLockGuard sg(g_shm_lock);
    for (const kern::ShmRef& r : k.shms)
        if (const ShmObject* o = shm_obj_locked(r.id)) n += o->resident();
    return n;
}

void log_dma_kept(const PciDevice& d, const DmaKeep& k, const char* what) {
    kwrite("[kern] pci %02x:%02x.%u %s %llu KiB of driver #%u\n", d.bus, d.slot, d.func, what,
           static_cast<unsigned long long>(dma_kept_pages(k)) * (g_boot->page_size / 1024u), k.pid);
}

// The device does no DMA any more.
void dma_forget(PciDevice& d) {
    if (d.dma_keep == 0) return;
    DmaKeep& k = g_dma_keeps[d.dma_keep - 1u];
    d.dma_keep = 0;
    if (--k.devices != 0) return;
    if (k.ended) {
        log_dma_kept(d, k, "stopped, frees");
        for (const kern::ShmRef& r : k.shms) {
            if (r.dma) shm_dma_pin_delta(r.id, -1);
            shm_unref(r.id, 1);
        }
        k.shms.release();
        k.pages.free_all_and_clear(g_pmm);
    }
    k = DmaKeep{};
}

DmaKeep* dma_keep_of(uint32_t pid) {
    for (size_t i = 0; pid != 0 && i < g_dma_keeps.size(); ++i)
        if (g_dma_keeps[i].pid == pid && !g_dma_keeps[i].ended) return &g_dma_keeps[i];
    return nullptr;
}

int32_t set_dma_keep(const Task& t, const abi::Sqe& sqe) {
    const uint32_t bdf = static_cast<uint32_t>(sqe.aux[0]);
    for (PciDevice& d : g_pci_devs) {
        if (d.removed || d.bus != ((bdf >> 8) & 0xFFu) || d.slot != ((bdf >> 3) & 0x1Fu) || d.func != (bdf & 0x7u)) continue;
        if (t.pid == 0 || (t.pid != d.owner_pid && t.pid != d.dma_pid)) return abi::kErrPerm;
        if (sqe.aux[1] > 2) return abi::kErrInval;
        if (sqe.aux[1] == 2 && d.dma_keep) return abi::kErrBusy;
        dma_forget(d);
        if (sqe.aux[1] == 0) return abi::kErrOk;
        size_t i = 0;
        if (const DmaKeep* k = dma_keep_of(t.pid)) while (&g_dma_keeps[i] != k) ++i;
        else while (i < g_dma_keeps.size() && g_dma_keeps[i].pid != 0) ++i;
        if (!g_dma_keeps.reserve(i + 1u)) return abi::kErrNoMem;
        g_dma_keeps[i].pid = t.pid;
        ++g_dma_keeps[i].devices;
        d.dma_keep = static_cast<uint32_t>(i + 1u);
        return abi::kErrOk;
    }
    return abi::kErrNoEnt;
}

bool shm_can_access_locked(uint32_t task_slot, uint32_t shm_id) {
    const ShmObject* o = shm_obj_locked(shm_id);
    return o && (o->sealed || o->allowed.has(task_slot));
}

hal::PhysAddr shm_page_pa(uint32_t shm_id, size_t page) {
    {
        kern::SpinLockGuard sg(g_shm_lock);
        const ShmObject* o = shm_obj_locked(shm_id);
        if (!o || page >= o->npages) return 0;
        if (o->page(page) != 0 || !o->lazy) return o->page(page);
    }
    return shm_fill(shm_id, page);
}

// User VA of SHM object sid in t's address space, or 0 when it is not mapped there.
hal::VirtAddr shm_user_va(Task* t, uint32_t sid) {
    const kern::ShmRef* r = process_of(t).vm.shm(sid);
    return r ? r->va : 0;
}

bool shm_can_access(uint32_t task_slot, uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    return shm_can_access_locked(task_slot, shm_id);
}

void shm_grant(uint32_t task_slot, uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    ShmObject* o = shm_obj_locked(shm_id);
    if (o) (void)o->allowed.add(task_slot); // out of memory leaves the access denied
}

bool shm_retain_if_accessible(uint32_t task_slot, uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    ShmObject* o = shm_obj_locked(shm_id);
    if (!o || !shm_can_access_locked(task_slot, shm_id)) return false;
    ++o->refs;
    return true;
}

void shm_dma_pin_delta(uint32_t shm_id, int32_t delta) {
    kern::SpinLockGuard sg(g_shm_lock);
    ShmObject* o = shm_obj_locked(shm_id);
    if (!o) return;
    if (delta > 0) {
        o->dma_pins += static_cast<uint32_t>(delta);
    } else if (delta < 0) {
        const uint32_t dec = static_cast<uint32_t>(-delta);
        o->dma_pins = o->dma_pins > dec ? (o->dma_pins - dec) : 0u;
    }
}

void shm_revoke(uint32_t task_slot, uint32_t shm_id) {
    kern::SpinLockGuard sg(g_shm_lock);
    if (ShmObject* o = shm_obj_locked(shm_id)) o->allowed.remove(task_slot);
}

void shm_revoke_slot(uint32_t task_slot) {
    kern::SpinLockGuard sg(g_shm_lock);
    for (ShmObject& o : g_shm) {
        if (o.npages != 0) o.allowed.remove(task_slot);
    }
}

bool validate_shm_range(uint32_t shm_id, uint64_t offset, uint32_t len, uint64_t* out_cap, bool for_write) {
    kern::SpinLockGuard sg(g_shm_lock);
    if (!shm_can_access_locked(process_idx(), shm_id)) return false;
    const ShmObject& o = g_shm[shm_id - 1u];
    if (for_write && o.sealed) return false;
    const uint64_t cap = static_cast<uint64_t>(o.npages) * g_boot->page_size;
    if (offset > cap || static_cast<uint64_t>(len) > cap - offset) return false;
    if (out_cap) *out_cap = cap;
    return true;
}

bool validate_shm_range(uint32_t shm_id, uint64_t offset, uint32_t len, uint64_t* out_cap) {
    return validate_shm_range(shm_id, offset, len, out_cap, false);
}

bool shm_write_bytes(uint32_t shm_id, uint64_t offset, const void* src, size_t len) {
    if (len == 0) return true;
    bool is_cow = false;
    {
        kern::SpinLockGuard sg(g_shm_lock);
        const ShmObject* o = shm_obj_locked(shm_id);
        if (!o || o->sealed) return false;
        is_cow = o->cow;
    }
    const size_t psz = g_boot->page_size;
    const auto* bytes = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < len) {
        const size_t cur = static_cast<size_t>(offset) + done, pg = cur / psz, pg_off = cur % psz;
        hal::PhysAddr pa = shm_page_pa(shm_id, pg);
        if (pa == 0) return false;
        if (is_cow && g_pmm.ref_count(pa) > 1u) {
            if (shm_cow_break(shm_id, pg, &pa) <= 0 || pa == 0) return false;
        }
        size_t chunk = psz - pg_off;
        if (chunk > len - done) chunk = len - done;
        g_hal->phys_write(pa + pg_off, bytes + done, chunk);
        done += chunk;
    }
    return true;
}

// Copies bytes that already start at the read's file offset to the reader.
int32_t emit_read_span(const abi::Sqe& sqe, const void* data, size_t rem, bool nul_terminate_shm) {
    const uint8_t* ptr = reinterpret_cast<const uint8_t*>(data);
    const size_t copy_len = (rem < sqe.len) ? rem : sqe.len;
    if ((sqe.flags & abi::kSqeFlagShm) != 0) {
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (!validate_shm_range(shm_id, sqe.offset, sqe.len, nullptr, true)) {
            return abi::kErrInval;
        }
        if (copy_len > 0 && !shm_write_bytes(shm_id, sqe.offset, ptr, copy_len)) {
            return abi::kErrNoMem;
        }
        if (nul_terminate_shm && copy_len < sqe.len) {
            const char nul = '\0';
            if (!shm_write_bytes(shm_id, sqe.offset + copy_len, &nul, 1)) return abi::kErrNoMem;
        }
        return static_cast<int32_t>(copy_len);
    }
    if (copy_len > 0 && !copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), ptr, copy_len)) {
        return abi::kErrPerm;
    }
    return static_cast<int32_t>(copy_len);
}

// Pages that a process has of its own, or shares with others after a fork. Looks at every address it has reserved.
size_t resident_pages(const Task& p) {
    size_t n = 0;
    for (size_t i = 0; i < p.owned.size(); ++i) n += p.owned[i].pa != 0;
    if (!g_hal->aspace_query_page || p.aspace == hal::kInvalidAspace) return n;
    for (const Vma& v : p.vm.vmas) {
        if (!v.has_mapped()) continue;
        const hal::VirtAddr lo = v.mapped_lo > v.start ? v.mapped_lo : v.start;
        const hal::VirtAddr hi = v.mapped_hi < v.end ? v.mapped_hi : v.end;
        for (hal::VirtAddr va = lo; va < hi;) {
            uint32_t f = 0;
            if (g_hal->aspace_query_page(p.aspace, va, nullptr, &f)) {
                if ((f & hal::kMapHuge) != 0 && (va & (kHugePageSize - 1u)) == 0 && hi - va >= kHugePageSize) {
                    n += kHugePages;
                    va += kHugePageSize;
                    continue;
                }
                ++n;
            }
            va += g_boot->page_size;
        }
    }
    return n;
}

int32_t emit_read_result(const abi::Sqe& sqe, const void* data, size_t data_len, bool nul_terminate_shm) {
    const size_t file_off = static_cast<size_t>(sqe.aux[1]);
    if (file_off >= data_len) {
        return 0;
    }
    return emit_read_span(sqe, reinterpret_cast<const uint8_t*>(data) + file_off, data_len - file_off, nul_terminate_shm);
}

struct PmuGroup {
    hal::PmuOp op;
    const char* name;
    const char* fields[hal::PmuCounters::kPorts];
};

constexpr PmuGroup pmu_groups[] = {
    {hal::PmuOp::kStartAll, "all", {}},
    {hal::PmuOp::kFrontend, "frontend", {"icache_misses", "mite_uops", "dsb_uops", "undelivered_slots"}},
    {hal::PmuOp::kMemory, "memory", {"l1d_replacements", "l2_fills", "dtlb_load_walks", "l2_stall_cycles"}},
    {hal::PmuOp::kExecution, "execution", {"retired_uops", "issued_uops", "resource_stalls", "divider_cycles"}},
    {hal::PmuOp::kBranch, "branch", {"cond_branches", "cond_misses", "indirect_misp_exec", "return_misp_exec"}},
    {hal::PmuOp::kSimd, "simd", {"fp32_128_issued", "fp64_128_issued", "fp32_256_issued", "fp64_256_issued"}},
    {hal::PmuOp::kFp32, "fp32", {"fp32_scalar_issued", "fp32_128_issued", "fp32_256_issued", "fp_assist_cycles"}},
    {hal::PmuOp::kFp64, "fp64", {"fp64_scalar_issued", "fp64_128_issued", "fp64_256_issued", "fp_assist_cycles"}},
    {hal::PmuOp::kAlignment, "alignment", {"split_loads", "split_stores", "store_forward_blocks", "address_aliases"}},
    {hal::PmuOp::kRecovery, "recovery", {"dsb_mite_penalty_cycles", "recovery_cycles", "memory_order_clears", "ms_uops"}},
    {hal::PmuOp::kTransitions, "transitions", {"avx_to_sse", "sse_to_avx", "fp_assist_cycles", "avx_store_assists"}},
    {hal::PmuOp::kPorts, "ports", {"port0_cycles", "port1_cycles", "port2_cycles", "port3_cycles", "port4_cycles", "port5_cycles"}},
    {hal::PmuOp::kMlp, "mlp", {"offcore_outstanding_raw", "offcore_demand_reads", "l1d_miss_cycles", "fill_buffer_full_cycles"}},
};

// First bytes of a write to a virtual file, from the caller's buffer or its shared-memory segment.
bool write_payload(Task* t, const abi::Sqe& sqe, char* buf, size_t cap, size_t& n) {
    n = sqe.len < cap ? sqe.len : cap;
    if ((sqe.flags & abi::kSqeFlagShm) != 0) {
        const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
        const hal::VirtAddr sva = shm_user_va(t, sid);
        return validate_shm_range(sid, sqe.offset, n) && sva != 0 &&
               copy_from_user(buf, sva + static_cast<hal::VirtAddr>(sqe.offset), n);
    }
    return n == 0 || copy_from_user(buf, static_cast<hal::VirtAddr>(sqe.addr), n);
}

// Kernel-coordinated S3 suspend/resume over /dev/pm/<NN>-<name> driver endpoints.
namespace {

constexpr uint8_t kPmIpcOp = 0xFEu;
constexpr uint32_t kPmMaxHooks = 32u;
constexpr uint64_t kPmHookTimeoutMs = 3000u;

struct PmS3State {
    enum class Phase : uint8_t { kIdle, kSuspendHooks, kHardwareS3, kResumeHooks, kValidate };
    Phase    phase = Phase::kIdle;
    uint32_t owner_slot = kNoTask;
    uint32_t wake_secs = 0u;
    int32_t  hw_rc = abi::kErrOk;
    uint32_t count = 0u;
    uint32_t cursor = 0u;
    bool     waiting_reply = false;
    uint32_t hooks[kPmMaxHooks]{};
    uint32_t epochs[kPmMaxHooks]{};
    struct Result {
        char name[40]{};
        int32_t status = 0; // No health assertion.
        bool suspended = false;
        bool pending = false;
    } results[kPmMaxHooks]{};
    uint32_t last_suspended = 0u;
    uint32_t last_resumed = 0u;
    uint32_t last_timeouts = 0u;
} g_pm_s3;

bool is_pm_hook_path(const kern::ByteBuf& p) {
    return p.size() > 8u && memcmp(p.data(), "/dev/pm/", 8u) == 0;
}

int pm_path_cmp(const kern::ByteBuf& a, const kern::ByteBuf& b) {
    const size_t m = a.size() < b.size() ? a.size() : b.size();
    const int c = memcmp(a.data(), b.data(), m);
    if (c != 0) return c;
    return a.size() < b.size() ? -1 : (a.size() > b.size() ? 1 : 0);
}

} // namespace

bool pm_s3_active() {
    return kHasSuspend && g_pm_s3.phase != PmS3State::Phase::kIdle;
}

void pm_record_last_stats(uint32_t suspended, uint32_t resumed, uint32_t timeouts) {
    g_pm_s3.count = 0; // S4 statistics replace the previous S3 report.
    g_pm_s3.last_suspended = suspended;
    g_pm_s3.last_resumed = resumed;
    g_pm_s3.last_timeouts = timeouts;
}

uint32_t collect_pm_hooks(uint32_t* out_idx, uint32_t* out_epoch, bool hibernate) {
    uint32_t n = 0u;
    for (size_t i = 0; i < g_services.size() && n < kPmMaxHooks; ++i) {
        const ServiceEndpoint& svc = g_services[i];
        if (!svc.active || !is_pm_hook_path(svc.path)) continue;
        out_idx[n] = static_cast<uint32_t>(i);
        if (out_epoch) out_epoch[n] = svc.epoch;
        ++n;
    }
    // Insertion sort ascending by path ("/dev/pm/10-gpu0" < ... < "/dev/pm/90-acpi").
    for (uint32_t i = 1u; i < n; ++i) {
        const uint32_t idx = out_idx[i];
        const uint32_t ep = out_epoch ? out_epoch[i] : 0u;
        uint32_t j = i;
        while (j > 0u && pm_path_cmp(g_services[idx].path, g_services[out_idx[j - 1u]].path) < 0) {
            out_idx[j] = out_idx[j - 1u];
            if (out_epoch) out_epoch[j] = out_epoch[j - 1u];
            --j;
        }
        out_idx[j] = idx;
        if (out_epoch) out_epoch[j] = ep;
    }
    // S3 drops USB devices. Snapshot their block consumers first and resume
    // them after USB. Keep the S4 image writer's 60-blk boundary unchanged.
    if (hibernate) return n;
    uint32_t usb = n;
    for (uint32_t i = 0; i < n; ++i) {
        const auto idx = out_idx[i];
        const auto& path = g_services[idx].path;
        if (str_eq(path.data(), path.size(), "/dev/pm/40-usb")) usb = i;
        if (usb >= i || !str_eq(path.data(), path.size(), "/dev/pm/60-blk")) continue;
        const auto epoch = out_epoch ? out_epoch[i] : 0u;
        for (uint32_t j = i; j > usb; --j) {
            out_idx[j] = out_idx[j - 1];
            if (out_epoch) out_epoch[j] = out_epoch[j - 1];
        }
        out_idx[usb] = idx;
        if (out_epoch) out_epoch[usb] = epoch;
        break;
    }
    return n;
}

namespace {

int32_t send_pm_hook(Task* t, uint32_t svc_idx, uint64_t action, bool* should_resched) {
    ServiceEndpoint& svc = g_services[svc_idx];
    if (!svc.room()) return wait_service_space(t, svc_idx, abi::OpCode::kWrite, should_resched);
    abi::IpcMsg& msg = svc.at(svc.tail); // stamped: the kernel's own
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    msg.client_id = 0u; // Kernel-originated PM transition (unforgeable by userspace)
    msg.op = static_cast<uint32_t>(abi::OpCode::kWrite);
    msg.file_offset = action;
    ++svc.tail;
    const auto submitted = trace(TraceEvent::Submit, t->id, msg.req_id, svc_idx, msg.op);
    wake_service_waiters(svc_idx, submitted);
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = true;
    t->blocked_deadline = time_after_ms(kPmHookTimeoutMs);
    t->give_up_at = t->blocked_deadline;
    note_task_deadline(*t, t->blocked_deadline);
    t->pending_ipc_done = false;
    t->pending_ipc_op = kPmIpcOp;
    g_pm_s3.waiting_reply = true;
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t pm_s3_step(Task* t, uint32_t wake_secs, size_t write_len, bool* should_resched) {
    if (!kHasSuspend || !g_hal || !g_hal->suspend_s3) return abi::kErrNotImpl;
    if (pm_s4_active()) return abi::kErrBusy;
    if (g_pm_s3.phase != PmS3State::Phase::kIdle && g_pm_s3.owner_slot != t->slot) {
        return abi::kErrBusy;
    }
    if (g_pm_s3.phase == PmS3State::Phase::kIdle) {
        g_pm_s3.owner_slot = t->slot;
        g_pm_s3.wake_secs = wake_secs;
        g_pm_s3.hw_rc = abi::kErrOk;
        g_pm_s3.count = collect_pm_hooks(g_pm_s3.hooks, g_pm_s3.epochs);
        for (uint32_t i = 0; i < g_pm_s3.count; ++i) {
            auto& result = g_pm_s3.results[i];
            result = {};
            const auto& path = g_services[g_pm_s3.hooks[i]].path;
            const size_t n = path.size() - 8;
            memcpy(result.name, path.data() + 8, n < sizeof(result.name) ? n : sizeof(result.name) - 1);
        }
        g_pm_s3.cursor = 0u;
        g_pm_s3.waiting_reply = false;
        g_pm_s3.last_suspended = 0u;
        g_pm_s3.last_resumed = 0u;
        g_pm_s3.last_timeouts = 0u;
        g_pm_s3.phase = PmS3State::Phase::kSuspendHooks;
        if (g_pm_s3.count > 0u) {
            klog_fmt_unlocked_kern("[kern] pm: running %u suspend hook(s)\n", g_pm_s3.count);
        }
    }

    if (g_pm_s3.phase == PmS3State::Phase::kSuspendHooks) {
        if (g_pm_s3.waiting_reply) {
            g_pm_s3.waiting_reply = false;
            int32_t st = abi::kErrReset;
            if (t->pending_ipc_done && t->pending_ipc_op == kPmIpcOp) {
                t->pending_ipc_done = false;
                t->pending_ipc_op = 0u;
                st = t->pending_ipc_status;
            }
            const uint32_t svc_idx = g_pm_s3.hooks[g_pm_s3.cursor];
            if (st < 0) {
                if (st == abi::kErrTimedOut) ++g_pm_s3.last_timeouts;
                klog_fmt_unlocked_kern("[kern] pm: suspend hook %.*s failed (%d)\n",
                                       static_cast<int>(g_services[svc_idx].path.size()),
                                       g_services[svc_idx].path.data(), static_cast<int>(st));
            } else {
                g_pm_s3.results[g_pm_s3.cursor].suspended = true;
                ++g_pm_s3.last_suspended;
            }
            ++g_pm_s3.cursor;
        }
        while (g_pm_s3.cursor < g_pm_s3.count) {
            const uint32_t svc_idx = g_pm_s3.hooks[g_pm_s3.cursor];
            const ServiceEndpoint& svc = g_services[svc_idx];
            if (!svc.active || svc.epoch != g_pm_s3.epochs[g_pm_s3.cursor] ||
                svc.owner_task_idx == process_idx()) {
                ++g_pm_s3.cursor;
                continue;
            }
            return send_pm_hook(t, svc_idx, abi::kPmActionSuspend, should_resched);
        }
        g_pm_s3.phase = PmS3State::Phase::kHardwareS3;
    }

    if (g_pm_s3.phase == PmS3State::Phase::kHardwareS3) {
        const int32_t rc = suspend_system_s3(t, g_pm_s3.wake_secs, should_resched);
        if (rc == abi::kErrAgain) return abi::kErrAgain;
        g_pm_s3.hw_rc = rc;
        g_pm_s3.cursor = 0u;
        g_pm_s3.waiting_reply = false;
        g_pm_s3.phase = PmS3State::Phase::kResumeHooks;
        if (g_pm_s3.count > 0u) {
            klog_fmt_unlocked_kern("[kern] pm: running %u resume hook(s)\n", g_pm_s3.count);
        }
    }

    if (g_pm_s3.phase == PmS3State::Phase::kResumeHooks) {
        if (g_pm_s3.waiting_reply) {
            g_pm_s3.waiting_reply = false;
            int32_t st = abi::kErrReset;
            if (t->pending_ipc_done && t->pending_ipc_op == kPmIpcOp) {
                t->pending_ipc_done = false;
                t->pending_ipc_op = 0u;
                st = t->pending_ipc_status;
            }
            const uint32_t rev_idx = g_pm_s3.count - 1u - g_pm_s3.cursor;
            auto& result = g_pm_s3.results[rev_idx];
            result.pending = result.suspended && st == abi::kPmCheckRequested && g_pm_s3.hw_rc == abi::kErrOk;
            if (st < 0) {
                result.status = st;
                if (st == abi::kErrTimedOut) ++g_pm_s3.last_timeouts;
                klog_fmt_unlocked_kern("[kern] pm: resume hook /dev/pm/%s failed (%d)\n", result.name, st);
            } else {
                ++g_pm_s3.last_resumed;
            }
            ++g_pm_s3.cursor;
        }
        while (g_pm_s3.cursor < g_pm_s3.count) {
            const uint32_t rev_idx = g_pm_s3.count - 1u - g_pm_s3.cursor;
            const uint32_t svc_idx = g_pm_s3.hooks[rev_idx];
            const ServiceEndpoint& svc = g_services[svc_idx];
            if (!svc.active || svc.epoch != g_pm_s3.epochs[rev_idx] ||
                svc.owner_task_idx == process_idx()) {
                g_pm_s3.results[rev_idx].status = abi::kErrReset;
                ++g_pm_s3.cursor;
                continue;
            }
            return send_pm_hook(t, svc_idx, abi::kPmActionResume, should_resched);
        }
        g_pm_s3.cursor = 0;
        g_pm_s3.phase = PmS3State::Phase::kValidate;
    }
    if (g_pm_s3.phase == PmS3State::Phase::kValidate) {
        // All providers have had their resume opportunity. Use the same
        // ordering, endpoint generation checks and IPC deadline as resume.
        if (g_pm_s3.waiting_reply) {
            g_pm_s3.waiting_reply = false;
            auto& result = g_pm_s3.results[g_pm_s3.count - 1 - g_pm_s3.cursor];
            int32_t rc = abi::kErrReset;
            if (t->pending_ipc_done && t->pending_ipc_op == kPmIpcOp) {
                t->pending_ipc_done = false;
                t->pending_ipc_op = 0;
                rc = t->pending_ipc_status;
            }
            if (rc == abi::kErrNotImpl) result.status = 0;
            else if (rc < 0 || rc == abi::kPmVerified || rc == abi::kPmRecovered) result.status = rc;
            else result.status = abi::kErrInval;
            if (rc == abi::kErrTimedOut) ++g_pm_s3.last_timeouts;
            if (result.status < 0)
                klog_fmt_unlocked_kern("[kern] pm: validation failed for %s (%d)\n", result.name, result.status);
            ++g_pm_s3.cursor;
        }
        while (g_pm_s3.cursor < g_pm_s3.count) {
            const uint32_t i = g_pm_s3.count - 1 - g_pm_s3.cursor;
            auto& result = g_pm_s3.results[i];
            if (result.pending) {
                const auto idx = g_pm_s3.hooks[i];
                const auto& svc = g_services[idx];
                if (svc.active && svc.epoch == g_pm_s3.epochs[i] && svc.owner_task_idx != process_idx())
                    return send_pm_hook(t, idx, abi::kPmActionValidate, should_resched);
                result.status = abi::kErrReset;
            }
            ++g_pm_s3.cursor;
        }
        const int32_t rc = g_pm_s3.hw_rc;
        if (g_pm_s3.count > 0u) {
            klog_fmt_unlocked_kern("[kern] pm: s3 cycle complete (suspended=%u resumed=%u timeouts=%u rc=%d)\n",
                                   g_pm_s3.last_suspended, g_pm_s3.last_resumed, g_pm_s3.last_timeouts,
                                   static_cast<int>(rc));
        }
        g_pm_s3.phase = PmS3State::Phase::kIdle;
        g_pm_s3.owner_slot = kNoTask;
        g_pm_s3.waiting_reply = false;
        return rc == abi::kErrOk ? static_cast<int32_t>(write_len) : rc;
    }
    return abi::kErrInval;
}

} // namespace

void pm_s3_on_task_exit(uint32_t slot) {
    if (g_pm_s3.owner_slot == slot) {
        g_pm_s3.count = 0;
        g_pm_s3.phase = PmS3State::Phase::kIdle;
        g_pm_s3.owner_slot = kNoTask;
        g_pm_s3.waiting_reply = false;
    }
}

int32_t handle_write(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == sqe.opcode) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        t->cqe_flags = t->pending_ipc_flags;
        t->pending_ipc_flags = 0;
        if (t->pending_ipc_status < 0) return t->pending_ipc_status;
        if (t->pending_ipc_status > 0 || (sqe.flags & abi::kSqeFlagWaitReply) != 0) return t->pending_ipc_status;
        return static_cast<int32_t>(sqe.len);
    }
    if (!process_of(t).fds.open(sqe.handle)) {
        return abi::kErrBadFd;
    }
    const FdEntry& fd = process_of(t).fds[sqe.handle];
    if ((fd.flags & abi::kOpenWrite) == 0) {
        return abi::kErrPerm;
    }
    const bool resize = sqe.opcode == static_cast<uint8_t>(abi::OpCode::kFtruncate);
    if (resize && (fd.kind != FdKind::kService || sqe.offset > 0x0FFFFFFFu ||
                   sqe.len != 0 || (sqe.flags & abi::kSqeFlagShm))) return abi::kErrInval;
    if (fd.kind == FdKind::kDevNull || fd.kind == FdKind::kDevZero) {
        return static_cast<int32_t>(sqe.len);
    }
    if (fd.kind == FdKind::kDevKcons) {
        if (!(g_boot->console_flags & abi::kConsoleScreenKeyboard) || !g_hal->console_write_screen ||
            g_kcons_owner_id != static_cast<int32_t>(t->pid)) return abi::kErrPerm;
        char text[256];
        size_t n = 0;
        if (!write_payload(t, sqe, text, sizeof(text), n)) return abi::kErrInval;
        kern::SpinLockGuard guard(g_klog_lock);
        g_hal->console_write_screen(text, n);
        return static_cast<int32_t>(n);
    }
    if (fd.kind == FdKind::kDevHvTerm) {
        char text[256];
        size_t n = 0;
        if (!write_payload(t, sqe, text, sizeof(text), n)) return abi::kErrInval;
        kern::SpinLockGuard guard(g_klog_lock);
        g_hal->console_write(text, n);
        return static_cast<int32_t>(n);
    }
    if (fd.kind == FdKind::kDevKlog) {
        // Servers log like the kernel does: into the ring and, through its owner, onto the console.
        const bool shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
        char line[256];
        const size_t n = sqe.len < sizeof(line) ? sqe.len : sizeof(line);
        if (n == 0) return 0;
        const hal::VirtAddr sva = shm ? shm_user_va(t, sid) : 0;
        if (shm && (!validate_shm_range(sid, sqe.offset, n) || sva == 0)) return abi::kErrInval;
        const hal::VirtAddr src = static_cast<hal::VirtAddr>(shm ? sva + sqe.offset : sqe.addr);
        if (!copy_from_user(line, src, n)) return abi::kErrInval;
        kwrite_buf(line, n);
        return static_cast<int32_t>(n);
    }
    if (fd.kind == FdKind::kProcCpuidle) {
        hal::IdleStateSpec spec{};
        if ((t->caps & kCapSuper) == 0) return abi::kErrPerm;
        if (sqe.len != sizeof(spec) || !copy_from_user(&spec, static_cast<hal::VirtAddr>(sqe.addr), sizeof(spec))) return abi::kErrInval;
        spec.name[sizeof(spec.name) - 1u] = '\0';
        if (!g_hal->idle_state_add || !g_hal->idle_state_add(spec)) return abi::kErrInval;
        update_idle_states();
        return static_cast<int32_t>(sizeof(spec));
    }
    if (fd.kind == FdKind::kProcTrace) return trace_control(t, sqe);
    if (fd.kind == FdKind::kProcPerf) {
        if (t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
        char cmd[32]{};
        size_t clen = 0;
        if (!write_payload(t, sqe, cmd, sizeof(cmd) - 1, clen)) return abi::kErrInval;
        const bool full = str_starts_with(cmd, clen, "pmu");
        if (full || str_starts_with(cmd, clen, "llc")) {
            if (sqe.len != clen) return abi::kErrInval;
            const bool start = str_starts_with(cmd, clen, full ? "pmu on " : "llc on ");
            if (!start && !str_starts_with(cmd, clen, full ? "pmu off " : "llc off ")) return abi::kErrInval;
            size_t i = start ? 7 : 8;
            if (clen && cmd[clen - 1] == '\n') --clen;
            if (i >= clen || cmd[i] == ' ') return abi::kErrInval;
            uint64_t cpu = 0;
            for (; i < clen && cmd[i] != ' '; ++i) {
                if (cmd[i] < '0' || cmd[i] > '9') return abi::kErrInval;
                cpu = cpu * 10 + static_cast<unsigned>(cmd[i] - '0');
                if (cpu >= g_cpu_limit) return abi::kErrNoEnt;
            }
            if (task_pmu_owned(cpu)) return abi::kErrBusy;
            uint64_t val = 0;
            using Op = hal::PmuOp;
            auto op = full ? (start ? Op::kStart : Op::kStop) : (start ? Op::kStartLlc : Op::kStopLlc);
            if (i < clen) {
                if (!full || !start) return abi::kErrInval;
                ++i;
                op = Op::kNone;
                for (const auto& group : pmu_groups)
                    if (str_eq(cmd + i, clen - i, group.name)) op = group.op;
                if (op == Op::kNone) return abi::kErrInval;
            }
            const int32_t rc = cpu_reg_on(static_cast<hal::CpuId>(cpu), 0, &val, false, op);
            return rc < 0 ? rc : static_cast<int32_t>(sqe.len);
        }
        auto stop_sampling = [] {
            __atomic_store_n(&g_pc_on, false, __ATOMIC_RELEASE);
            while (__atomic_load_n(&g_pc_users, __ATOMIC_ACQUIRE)) {} // ticks still using the ring
        };
        if (str_starts_with(cmd, clen, "off")) stop_sampling(), g_pc_ring.release();
        if (str_starts_with(cmd, clen, "on")) {
            stop_sampling();
            size_t want = 0;
            for (size_t i = 2; i < clen && (cmd[i] == ' ' || (cmd[i] >= '0' && cmd[i] <= '9')); ++i)
                if (cmd[i] != ' ' && want < (size_t{1} << 24)) want = want * 10 + static_cast<size_t>(cmd[i] - '0');
            want = want ? want : kPcDefaultSamples;
            if (want != g_pc_ring.size()) {
                g_pc_ring.release();
                if (g_pc_ring.reserve(want))
                    for (size_t i = 0; i < want; ++i) g_pc_ring.push_back(PcSample{0u, 0u, 0u, 0u});
            }
            __atomic_store_n(&g_pc_pos, 0u, __ATOMIC_RELEASE);
            if (!g_pc_ring.empty()) __atomic_store_n(&g_pc_on, true, __ATOMIC_RELEASE);
        }
        g_perf_syscalls = 0;
        memset(g_perf_opcodes, 0, sizeof(g_perf_opcodes));
        memset(g_perf_vm_ops, 0, sizeof(g_perf_vm_ops));
        __atomic_store_n(&g_perf_vm_entries, 0u, __ATOMIC_RELAXED);
        memset(g_perf_vm_exits, 0, sizeof(g_perf_vm_exits));
        g_perf_vm_fills = 0;
        memset(g_perf_vm_io, 0, sizeof(g_perf_vm_io));
        g_perf_vm_io_overflow = 0;
        memset(g_perf_vm_mmio, 0, sizeof(g_perf_vm_mmio));
        g_perf_vm_mmio_overflow = 0;
        for (uint32_t c = 0; c < g_cpu_limit; ++c) {
            g_per_cpu[c].vm_entries = 0;
            memset(g_per_cpu[c].vm_ops, 0, sizeof(g_per_cpu[c].vm_ops));
            memset(g_per_cpu[c].vm_exits, 0, sizeof(g_per_cpu[c].vm_exits));
            memset(g_per_cpu[c].vm_io, 0, sizeof(g_per_cpu[c].vm_io));
            g_per_cpu[c].vm_io_overflow = 0;
            memset(g_per_cpu[c].vm_mmio, 0, sizeof(g_per_cpu[c].vm_mmio));
            g_per_cpu[c].vm_mmio_overflow = 0;
        }
        g_perf_irq_waits = 0;
        g_perf_irq_timeouts = 0;
        g_perf_irq_hits = 0;
        g_cow_faults = 0;
        __atomic_store_n(&g_demand_faults, 0u, __ATOMIC_RELAXED);
        g_thp_faults = 0;
        __atomic_store_n(&g_kern_lock_spins, 0u, __ATOMIC_RELAXED);
        for (size_t i = 0; i < g_task_count; ++i) {
            g_tasks[i].cpu_ticks = 0;
            g_tasks[i].user_ticks = 0;
            g_tasks[i].kern_ticks = 0;
            g_tasks[i].guest_ticks = 0;
            g_tasks[i].child_cpu_ticks = 0;
            g_tasks[i].syscalls = 0;
            g_tasks[i].switches = 0;
        }
        return static_cast<int32_t>(sqe.len);
    }
    if (fd.kind == FdKind::kDevRtc) {
        if (t->uid != 0 && (t->caps & kCapSuper) == 0) return abi::kErrPerm;
        char cmd[32]{};
        size_t n = 0;
        if (!write_payload(t, sqe, cmd, sizeof(cmd) - 1, n)) return abi::kErrInval;
        size_t i = 0;
        if (n >= 6 && str_starts_with(cmd, n, "epoch=")) i = 6;
        uint64_t val = 0;
        bool any = false;
        for (; i < n && cmd[i] >= '0' && cmd[i] <= '9'; ++i) {
            const uint64_t d = static_cast<uint64_t>(cmd[i] - '0');
            if (val > (abi::kUnixMax - d) / 10u) return abi::kErrInval;
            val = val * 10ULL + d;
            any = true;
        }
        for (; i < n; ++i) {
            if (cmd[i] != ' ' && cmd[i] != '\t' && cmd[i] != '\n' && cmd[i] != '\r') return abi::kErrInval;
        }
        if (!any) return abi::kErrInval;
        set_clock(val);
        return static_cast<int32_t>(sqe.len);
    }
    if (fd.kind == FdKind::kDevPower) {
        if ((t->caps & abi::kCapSuper) == 0 && t->uid != 0) return abi::kErrPerm;
        char cmd[64]{};
        size_t n = 0;
        if (!write_payload(t, sqe, cmd, sizeof(cmd) - 1, n)) return abi::kErrInval;
        while (n > 0 && (cmd[n - 1] == '\n' || cmd[n - 1] == '\r' || cmd[n - 1] == ' ')) --n;
        if (str_eq(cmd, n, "reboot") || str_eq(cmd, n, "reset") || str_eq(cmd, n, "poweroff") || str_eq(cmd, n, "halt")) {
            kcons_reclaim();
        }
        if (str_eq(cmd, n, "reboot") || str_eq(cmd, n, "reset")) {
            if (g_hal->reboot) g_hal->reboot();
            g_hal->shutdown();
        }
        if (str_eq(cmd, n, "poweroff") || str_eq(cmd, n, "halt")) {
            g_hal->shutdown();
        }
        if (str_eq(cmd, n, "suspend") || str_eq(cmd, n, "mem") ||
            (n > 8u && str_starts_with(cmd, n, "suspend "))) {
            uint32_t wake_secs = 0u;
            if (n > 8u && str_starts_with(cmd, n, "suspend ")) {
                size_t i = 8u;
                while (i < n && cmd[i] == ' ') ++i;
                if (i >= n) return abi::kErrInval;
                for (; i < n; ++i) {
                    if (cmd[i] < '0' || cmd[i] > '9') return abi::kErrInval;
                    if (wake_secs < 86400u) wake_secs = wake_secs * 10u + static_cast<uint32_t>(cmd[i] - '0');
                }
            }
            return pm_s3_step(t, wake_secs, sqe.len, should_resched);
        }
        if ((n > 10u && str_starts_with(cmd, n, "hibernate ")) ||
            (n > 5u && str_starts_with(cmd, n, "disk "))) {
            size_t i = str_starts_with(cmd, n, "hibernate ") ? 10u : 5u;
            while (i < n && cmd[i] == ' ') ++i;
            if (i >= n) return abi::kErrInval;
            return pm_s4_hibernate_step(t, cmd + i, n - i, sqe.len, should_resched);
        }
        if (n > 7u && str_starts_with(cmd, n, "resume ")) {
            size_t i = 7u;
            while (i < n && cmd[i] == ' ') ++i;
            if (i >= n) return abi::kErrInval;
            return pm_s4_resume_step(t, cmd + i, n - i, sqe.len, should_resched);
        }
        return abi::kErrInval;
    }
    if (fd.kind == FdKind::kDevPci) {
        if (t->uid != 0 && (t->caps & (abi::kCapSuper | abi::kCapServer)) == 0) {
            return abi::kErrPerm;
        }
        char cmd_buf[64]{};
        size_t n = 0;
        if (!write_payload(t, sqe, cmd_buf, sizeof(cmd_buf) - 1u, n) || n == 0) {
            return abi::kErrInval;
        }
        cmd_buf[n] = '\0';
        auto hex2 = [](const char* p, uint8_t& out) -> bool {
            uint8_t v = 0;
            for (int i = 0; i < 2; ++i) {
                char c = p[i];
                uint8_t d = 0;
                if (c >= '0' && c <= '9') d = static_cast<uint8_t>(c - '0');
                else if (c >= 'a' && c <= 'f') d = static_cast<uint8_t>(10 + c - 'a');
                else if (c >= 'A' && c <= 'F') d = static_cast<uint8_t>(10 + c - 'A');
                else return false;
                v = static_cast<uint8_t>((v << 4) | d);
            }
            out = v;
            return true;
        };
        if (n >= 6 && memcmp(cmd_buf, "rescan", 6) == 0 && (n == 6 || cmd_buf[6] == '\n' || cmd_buf[6] == ' ')) {
            if (t->uid != 0 && (t->caps & abi::kCapSuper) == 0 && (t->caps & (kCapServer | kCapSpawn)) != (kCapServer | kCapSpawn)) {
                return abi::kErrPerm;
            }
            const int32_t rc = pci_rescan_hotplug();
            return rc < 0 ? rc : static_cast<int32_t>(n);
        }
        const bool is_bind = (n >= 13 && memcmp(cmd_buf, "bind ", 5) == 0);
        const bool is_unbind = (n >= 14 && memcmp(cmd_buf, "unbind ", 7) == 0);
        const bool is_pm = (n >= 13 && memcmp(cmd_buf, "pm ", 3) == 0);
        const bool is_remove = (n >= 14 && memcmp(cmd_buf, "remove ", 7) == 0);
        if (!is_bind && !is_unbind && !is_pm && !is_remove) return abi::kErrInval;
        const char* p = is_bind ? (cmd_buf + 5) : (is_unbind || is_remove ? (cmd_buf + 7) : (cmd_buf + 3));
        uint8_t bus = 0, slot = 0;
        if (!hex2(p, bus) || p[2] != ':' || !hex2(p + 3, slot) || p[5] != '.' ||
            p[6] < '0' || p[6] > '7') {
            return abi::kErrInval;
        }
        const uint8_t func = static_cast<uint8_t>(p[6] - '0');
        if (is_remove) {
            if (t->uid != 0 && (t->caps & abi::kCapSuper) == 0) return abi::kErrPerm;
            const int32_t rc = pci_remove_device(bus, slot, func);
            return rc == abi::kErrOk ? static_cast<int32_t>(n) : rc;
        }
        for (size_t i = 0; i < g_pci_devs.size(); ++i) {
            PciDevice& d = g_pci_devs[i];
            if (!d.removed && d.bus == bus && d.slot == slot && d.func == func) {
                if (is_pm) {
                    if ((t->caps & abi::kCapSuper) == 0 && d.owner_pid != t->pid && d.dma_pid != t->pid) {
                        return abi::kErrPerm;
                    }
                    const char* st = p + 7;
                    while (*st == ' ') ++st;
                    uint8_t dstate = 0xFFu;
                    if ((st[0] == 'd' || st[0] == 'D') && (st[1] == '0' || st[1] == '3')) {
                        dstate = static_cast<uint8_t>(st[1] - '0');
                    } else if (st[0] == '0' || st[0] == '3') {
                        dstate = static_cast<uint8_t>(st[0] - '0');
                    }
                    if (dstate == 0xFFu) return abi::kErrInval;
                    const int32_t rc = pci_set_power_state(d, dstate);
                    return rc == abi::kErrOk ? static_cast<int32_t>(n) : rc;
                }
                const bool manager = (t->caps & (kCapServer | kCapSpawn)) == (kCapServer | kCapSpawn);
                if (!pci_allowed(d, *t) && (!manager || (is_bind && d.owner_pid != 0))) return abi::kErrPerm;
                if (is_unbind) {
                    if (d.owner_pid != 0 && d.owner_pid != t->pid && (t->caps & abi::kCapSuper) == 0 && !manager) {
                        return abi::kErrPerm;
                    }
                    pci_io_bars(d, d.owner_pid, false);
                    pci_stop_dma(d);
                    agp_gart_unbound(d);
                    if (d.owner_pid == t->pid && (d.usb_hotplug || (d.vendor == 0x8086 && d.device == 0x15d4)))
                        pci_release_usb_msi(d, *t);
                    d.driver[0] = '\0';
                    d.owner_pid = d.dma_pid = 0;
                    return static_cast<int32_t>(n);
                }
                const char* drv = p + 7;
                while (*drv == ' ') ++drv;
                char new_drv[sizeof(d.driver)]{};
                size_t dn = 0;
                while (drv[dn] != '\0' && drv[dn] != '\n' && drv[dn] != ' ' &&
                       dn + 1 < sizeof(new_drv)) {
                    new_drv[dn] = drv[dn];
                    ++dn;
                }
                new_drv[dn] = '\0';
                // Optional trailing owner PID: "bind BB:SS.F <drv> <pid>"
                const char* pidp = drv + dn;
                while (*pidp != '\0' && *pidp != '\n' && *pidp != ' ') ++pidp;
                while (*pidp == ' ') ++pidp;
                uint32_t opid = 0;
                if (*pidp >= '0' && *pidp <= '9') {
                    while (*pidp >= '0' && *pidp <= '9') {
                        opid = opid * 10u + static_cast<uint32_t>(*pidp - '0');
                        ++pidp;
                    }
                }
                if (opid != 0 && opid != t->pid && (t->caps & abi::kCapSuper) == 0) {
                    Task* target_owner = find_task_by_id(opid);
                    const bool is_devmgr = (t->caps & (kCapServer | kCapSpawn)) == (kCapServer | kCapSpawn);
                    if (!is_devmgr || !target_owner || target_owner->parent_tid != t->pid) {
                        return abi::kErrPerm;
                    }
                }
                const uint32_t user = d.owner_pid ? d.owner_pid : d.dma_on ? d.dma_pid : 0u;
                if (opid != 0 && user != 0 && user != opid) return abi::kErrBusy; // runs, needs an unbind first
                for (size_t k = 0; k <= dn; ++k) d.driver[k] = new_drv[k];
                if (d.owner_pid != opid) pci_io_bars(d, d.owner_pid, false), agp_gart_unbound(d);
                d.owner_pid = opid;
                if (g_hal && g_hal->pci_read32 && g_hal->pci_write32) {
                    if (d.pm_cap >= 0x40u && d.pm_state != 0u) (void)pci_set_power_state(d, 0u);
                    pci_enable_bridges(d);
                    const uint32_t cur = g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu;
                    const uint32_t en = pci_command_for_driver(d, cur);
                    g_hal->pci_write32(d.bus, d.slot, d.func, abi::kPciRegCommand, en);
                    d.cmd = static_cast<uint16_t>(
                        g_hal->pci_read32(d.bus, d.slot, d.func, abi::kPciRegCommand) & 0xFFFFu);
                }
                return static_cast<int32_t>(n);
            }
        }
        return abi::kErrNoEnt;
    }
    if (fd.kind == FdKind::kProcEnv) {
        const size_t n = sqe.len;
        if (n > arg_max_bytes()) return abi::kErrTooBig;
        kern::ByteBuf next{};
        ByteBufGuard guard{next};
        if (n != 0) {
            if (!next.reserve(n)) return abi::kErrNoMem;
            if (!copy_from_user(next.data(), static_cast<hal::VirtAddr>(sqe.addr), n)) return abi::kErrPerm;
            if (next.data()[n - 1] != '\0') return abi::kErrInval;
            next.set_size(n);
        }
        if (!process_of(t).env.assign(next)) return abi::kErrNoMem;
        return static_cast<int32_t>(n);
    }
    const uint32_t fifo = named_pipe(fd);
    if (fifo && resize) return abi::kErrInval;
    if (fifo || fd.kind == FdKind::kPipeWrite || fd.kind == FdKind::kSocket) {
        const uint32_t pidx = fifo ? fifo - 1 : (fd.kind == FdKind::kSocket) ? fd.server_fid : fd.service_idx;
        if (!active_pipe(pidx)) {
            return abi::kErrBadFd;
        }
        Pipe& p = g_pipes[pidx];
        if (fd.kind != FdKind::kSocket && p.read_open == 0) {
            // POSIX: SIGPIPE is raised once the syscall completes; its default action ends the writer.
            t->pending_sig_mask |= 1u << abi::kSigPipe;
            return abi::kErrReset;
        }
        const bool use_shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        hal::VirtAddr src_va = static_cast<hal::VirtAddr>(sqe.addr);
        uint32_t n = sqe.len;
        if (use_shm) {
            const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
            const hal::VirtAddr sva = shm_user_va(t, sid);
            if (!validate_shm_range(sid, sqe.offset, n) || sva == 0) {
                return abi::kErrInval;
            }
            src_va = sva + static_cast<hal::VirtAddr>(sqe.offset);
        }
        const uint32_t avail = p.space();
        if (n > avail) n = n <= kPipeBuf ? 0 : avail;
        if (n == 0) {
            if (sqe.len && nonblocking(fd, sqe)) return abi::kErrWouldBlock;
            // A producer may fill the pipe before the shell has spawned the
            // next stage on another CPU. Wake on a read or last reader close.
            if (sqe.len && (sqe.flags & abi::kSqeFlagWaitReply)) {
                t->wait_on(WaitOn::kPipe, pidx);
                t->blocked_pipe_idx = static_cast<int32_t>(pidx);
                t->blocked_pipe_dir = 2;
                *should_resched = true;
            }
            return abi::kErrAgain;
        }
        const uint32_t pshm = fd.kind == FdKind::kSocket && !use_shm ? static_cast<uint32_t>(sqe.aux[0]) : 0u;
        if (pshm && !shm_retain_if_accessible(process_idx(), pshm)) return abi::kErrPerm;
        uint32_t done = 0;
        while (done < n) {
            const uint32_t at = p.tail & (p.cap - 1u);
            const uint32_t chunk = n - done < p.cap - at ? n - done : p.cap - at;
            if (!copy_from_user(p.buf + at, src_va + done, chunk)) {
                if (done) break;
                if (pshm) shm_unref(pshm, 1u);
                return abi::kErrPerm;
            }
            p.tail += chunk;
            done += chunk;
        }
        if (pshm) {
            if (p.passed_shm != 0) shm_unref(p.passed_shm, 1u);
            p.passed_shm = pshm;
        }
        wake_pipe_waiters(pidx, 1);
        wake_pipe_pollers(p);
        return static_cast<int32_t>(done);
    }
    ServiceEndpoint* const server = service_of(fd);
    if (!server) return no_service(fd);
    ServiceEndpoint& svc = *server;
    abi::IpcMsg msg{};
    msg.req_id = new_req_id();
    stamp_client(msg, t);
    if (resize && !svc.is_prefix) return abi::kErrNotImpl;
    msg.op = sqe.opcode;
    msg.file_offset = resize ? sqe.offset : sqe.aux[1];
    msg.fid = fd.server_fid;
    msg.reserved = resize ? 0 : nonblock_flag(svc, fd, sqe) | append_flag(fd.flags);
    uint32_t pass_cap = 0;
    if (svc.write_mode && !resize && (sqe.flags & abi::kSqeFlagWaitReply)) msg.reserved |= abi::kIpcFlagWaitReply;
    if (!resize && (sqe.flags & abi::kSqeFlagPassFd) != 0) {
        const uint32_t cfd = static_cast<uint32_t>(sqe.aux[2]);
        if (!process_of(t).fds.open(cfd)) return abi::kErrBadFd;
        const FdEntry& cfe = process_of(t).fds[cfd];
        if (cfe.kind != FdKind::kCap || cfe.service_idx == 0) return abi::kErrInval;
        pass_cap = cfe.service_idx;
        msg.reserved |= abi::kIpcFlagPassFd;
        msg.file_offset = pass_cap;
    }
    if ((msg.reserved & abi::kIpcFlagNonBlock) && svc.terminal && !svc.room()) return abi::kErrWouldBlock;

    if ((sqe.flags & abi::kSqeFlagShm) != 0) {
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (!validate_shm_range(shm_id, sqe.offset, sqe.len)) {
            return abi::kErrInval;
        }
        svc.last_client_slot = process_idx();
        shm_grant(svc.owner_task_idx, shm_id);
        msg.len = sqe.len;
        msg.shm_id = shm_id;
        msg.shm_offset = static_cast<uint32_t>(sqe.offset);
        if (!svc.room()) {
            return wait_service_space(t, fd.service_idx, static_cast<abi::OpCode>(sqe.opcode), should_resched);
        }
        if (pass_cap != 0) cap_retain(pass_cap);
        svc.at(svc.tail) = msg;
        ++g_zero_copy_writes;
        ++svc.tail;
        const auto submitted = trace((sqe.flags & abi::kSqeFlagWaitReply) ? TraceEvent::Submit : TraceEvent::Async, t->id, msg.req_id, fd.service_idx, msg.op);
        wake_service_waiters(fd.service_idx, submitted);
        if ((sqe.flags & abi::kSqeFlagWaitReply) != 0) {
            t->set_state(TaskState::kBlocked);
            t->blocked_svc_idx = -1;
            t->blocked_req_id = msg.req_id;
            t->blocked_req_owner = svc.owner_task_idx;
            t->blocked_needs_reply = true;
            await_reply(*t, !service_is_streaming(svc));
            t->pending_ipc_done = false;
            t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kWrite);
            *should_resched = true;
            return abi::kErrAgain;
        }
        return static_cast<int32_t>(sqe.len);
    }

    uint32_t len = sqe.len;
    if (len > sizeof(abi::IpcMsg::data)) {
        len = sizeof(abi::IpcMsg::data);
    }
    msg.len = len;
    msg.shm_id = 0;
    msg.shm_offset = 0;
    if (len > 0 && !copy_from_user(msg.data, static_cast<hal::VirtAddr>(sqe.addr), len)) {
        return abi::kErrPerm;
    }
    // On SMP an exiting disk program can race cons-srv on the same UART.
    // Keep its inline write completion, but let the terminal drain before
    // resuming the caller. Pipes and redirected output do not use this path.
    // A resize has no payload to complete early; its status is the server's reply.
    const bool wait_reply = resize || (sqe.flags & abi::kSqeFlagWaitReply) != 0;
    const bool drain_console = t->reserve_stdio && svc.owner_task_idx != process_idx() && svc.terminal;
    if (!svc.room()) {
        return wait_service_space(t, fd.service_idx, static_cast<abi::OpCode>(sqe.opcode), should_resched);
    }
    if (pass_cap != 0) cap_retain(pass_cap);
    svc.at(svc.tail) = msg;
    ++svc.tail;
    const auto submitted = trace(wait_reply || drain_console ? TraceEvent::Submit : TraceEvent::Async, t->id, msg.req_id, fd.service_idx, msg.op);
    wake_service_waiters(fd.service_idx, submitted);
    if (wait_reply || drain_console) {
        t->set_state(TaskState::kBlocked);
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = svc.owner_task_idx;
        t->blocked_needs_reply = wait_reply;
        await_reply(*t, !service_is_streaming(svc));
        t->pending_ipc_done = false;
        t->pending_ipc_op = sqe.opcode;
        *should_resched = true;
        if (wait_reply) return abi::kErrAgain;
    }
    return static_cast<int32_t>(len);
}

const char* perf_opcode_name(uint32_t op) {
    static constexpr const char* kNames[] = {
        "nop", "open", "read", "write", "close", "exit", "serve", "ipc_recv",
        "ipc_reply", "dev_map", "shm_create", "shm_map", "bind", "dma_alloc", "spawn", "irq_claim",
        "irq_poll", "wait", "map", "pipe", "unlink", "unmap", "irq_wait", "stat",
        "mkdir", "kill", "sleep", "chdir", "shm_unmap", "rename", "poll", "yield",
        "signal", "protect", "thread_spawn", "futex_wait", "futex_wake", "mount", "unmount", "setuid",
        "alarm", "fork", "exec", "sigaction", "sigreturn", "socketpair", "setprio", "setaffinity",
        "unshare", "dup2", "remap", "advise", "ftruncate", "isatty", "settls", "thread_exit",
        "getid", "debug", "ready", "fstatus", "fpos", "unserve", "setsched", "sleep_abs",
        "ttyctl", "shm_cache", "clock", "kexec", "cap", "vm", "fctl", "droplocks",
        "swap", "groups", "umask", "link",
    };
    return op < sizeof(kNames) / sizeof(kNames[0]) ? kNames[op] : "op";
}

// Counts the sampled task/PC (with_caller: task/PC/caller) keys in an open-addressed table and lists the most frequent.
void perf_pc_table(kern::String& out, uint32_t n, uint8_t filter_mode, bool with_caller, uint32_t top) {
    struct Hit {
        uint32_t task;
        hal::Word pc, caller;
        uint32_t n;
    };
    size_t cap = 64;
    while (cap < 2u * n) cap *= 2;
    kern::Vec<Hit> tab;
    if (!tab.reserve(cap)) return;
    for (size_t i = 0; i < cap; ++i) tab.push_back(Hit{0u, 0u, 0u, 0u});
    for (uint32_t i = 0; i < n; ++i) {
        const PcSample sm = g_pc_ring[i];
        const uint8_t m = sm.mode ? sm.mode : 1u;
        if (m != filter_mode) continue;
        const hal::Word caller = with_caller ? sm.caller : 0;
        size_t h = (static_cast<size_t>(sm.pc) * 2654435761u ^ static_cast<size_t>(caller) * 40503u ^ sm.task) & (cap - 1);
        while (tab[h].n && (tab[h].task != sm.task || tab[h].pc != sm.pc || tab[h].caller != caller)) h = (h + 1) & (cap - 1);
        if (!tab[h].n) tab[h].task = sm.task, tab[h].pc = sm.pc, tab[h].caller = caller;
        ++tab[h].n;
    }
    const char* pfx = filter_mode == 2u ? (with_caller ? "kcall" : "kpc")
                    : filter_mode == 3u ? "gpc"
                    : (with_caller ? "call" : "pc");
    for (uint32_t k = 0; k < top; ++k) {
        size_t best = cap;
        for (size_t h = 0; h < cap; ++h)
            if (tab[h].n && (best == cap || tab[h].n > tab[best].n)) best = h;
        if (best == cap) break;
        if (with_caller)
            out.fmt("%s #%u %llx %llx %u\n", pfx, tab[best].task, static_cast<unsigned long long>(tab[best].pc),
                    static_cast<unsigned long long>(tab[best].caller), tab[best].n);
        else
            out.fmt("%s #%u %llx %u\n", pfx, tab[best].task, static_cast<unsigned long long>(tab[best].pc), tab[best].n);
        tab[best].n = 0;
    }
    tab.release();
}

void perf_pc_report(kern::String& out) {
    const uint32_t taken = __atomic_load_n(&g_pc_pos, __ATOMIC_ACQUIRE);
    const uint32_t n = taken < g_pc_ring.size() ? taken : static_cast<uint32_t>(g_pc_ring.size());
    uint32_t nu = 0, nk = 0, ng = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const uint8_t m = g_pc_ring[i].mode ? g_pc_ring[i].mode : 1u;
        if (m == 2u) ++nk;
        else if (m == 3u) ++ng;
        else ++nu;
    }
    out.fmt("pc samples=%u window=%u u=%u k=%u g=%u\n", taken, static_cast<uint32_t>(g_pc_ring.size()), nu, nk, ng);
    if (nu) {
        perf_pc_table(out, n, 1u, false, 32);
        perf_pc_table(out, n, 1u, true, 32);
    }
    if (nk) {
        perf_pc_table(out, n, 2u, false, 32);
        perf_pc_table(out, n, 2u, true, 32);
    }
    if (ng) {
        perf_pc_table(out, n, 3u, false, 32);
    }
}

int32_t handle_read(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == static_cast<uint8_t>(abi::OpCode::kRead)) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        t->cqe_flags = t->pending_ipc_flags;
        t->pending_ipc_flags = 0;
        return t->pending_ipc_status; // 0 is the end of the file
    }
    if (!process_of(t).fds.open(sqe.handle)) {
        return abi::kErrBadFd;
    }
    const FdEntry& fd = process_of(t).fds[sqe.handle];
    if ((fd.flags & abi::kOpenRead) == 0) {
        return abi::kErrPerm;
    }
    const uint32_t fifo = named_pipe(fd);
    const uint32_t pidx = fifo ? fifo - 1 : fd.service_idx;
    if (fifo || fd.kind == FdKind::kPipeRead || fd.kind == FdKind::kSocket) {
        if (!active_pipe(pidx)) {
            return abi::kErrBadFd;
        }
        Pipe& p = g_pipes[pidx];
        const uint32_t avail = p.tail - p.head;
        if (avail == 0) {
            if (p.write_open == 0) return 0;
            if (nonblocking(fd, sqe)) return abi::kErrWouldBlock;
            t->wait_on(WaitOn::kPipe, pidx);
            t->blocked_pipe_idx = static_cast<int32_t>(pidx);
            t->blocked_pipe_dir = 1;
            *should_resched = true;
            return abi::kErrAgain;
        }
        const bool use_shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        const CallPin passed(t, fd.kind == FdKind::kSocket && !use_shm ? static_cast<hal::VirtAddr>(sqe.aux[0]) : 0, sizeof(uint32_t));
        if (!passed.ok()) return passed.err();
        hal::VirtAddr dst_va = static_cast<hal::VirtAddr>(sqe.addr);
        uint32_t n = sqe.len;
        if (use_shm) {
            const uint32_t sid = static_cast<uint32_t>(sqe.aux[0]);
            const hal::VirtAddr sva = shm_user_va(t, sid);
            if (!validate_shm_range(sid, sqe.offset, n, nullptr, true) || sva == 0) {
                return abi::kErrInval;
            }
            dst_va = sva + static_cast<hal::VirtAddr>(sqe.offset);
        }
        if (n > avail) n = avail;
        uint32_t done = 0;
        while (done < n) {
            const uint32_t at = p.head & (p.cap - 1u);
            const uint32_t chunk = n - done < p.cap - at ? n - done : p.cap - at;
            if (!copy_to_user(dst_va + done, p.buf + at, chunk)) {
                if (done > 0) wake_pipe_waiters(pidx, 2);
                if (done > 0) wake_pipe_pollers(p);
                return (done > 0) ? static_cast<int32_t>(done) : abi::kErrPerm;
            }
            p.head += chunk;
            done += chunk;
        }
        if (fd.kind == FdKind::kSocket && !use_shm && sqe.aux[0] != 0) {
            const uint32_t pshm = p.passed_shm;
            p.passed_shm = 0;
            if (pshm != 0) shm_grant(process_idx(), pshm);
            const bool copied = copy_to_user(static_cast<hal::VirtAddr>(sqe.aux[0]), &pshm, sizeof(pshm));
            if (pshm != 0) shm_unref(pshm, 1u);
            if (!copied && done == 0) return abi::kErrPerm;
        }
        wake_pipe_waiters(pidx, 2);
        wake_pipe_pollers(p);
        return static_cast<int32_t>(done);
    }
    if (fd.kind == FdKind::kTicks) {
        if (sqe.len < sizeof(uint64_t)) {
            return abi::kErrInval;
        }
        uint64_t ticks = g_timer_ticks;
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &ticks, sizeof(ticks))) {
            return abi::kErrPerm;
        }
        return static_cast<int32_t>(sizeof(ticks));
    }
    if (fd.kind == FdKind::kProcFds || fd.kind == FdKind::kProcFdInfo) {
        Task* target = status_task(fd);
        if (!target) return abi::kErrNoEnt;
        kern::String out;
        if (fd.kind == FdKind::kProcFdInfo) {
            const Task& owner = process_of(target);
            if (t->uid != owner.uid && !may_inspect(t, owner)) return abi::kErrPerm;
            for (size_t i = 0; i < owner.fds.size(); ++i) {
                const FdEntry& entry = owner.fds[i];
                if (entry.kind == FdKind::kNone) continue;
                const auto* svc = service_of(entry);
                const char* name = entry.file && !g_open_files[entry.file].path.empty() ? g_open_files[entry.file].path.data()
                    : svc ? svc->path.data() : entry.kind == FdKind::kPipeRead ? "pipe-r" : entry.kind == FdKind::kPipeWrite ? "pipe-w"
                    : entry.kind == FdKind::kSocket ? "socket" : "vfs";
                out.fmt("%u ", static_cast<unsigned>(i));
                out += name;
                out += '\0';
            }
            return emit_read_result(sqe, out.c_str(), out.size(), false);
        }
        for (size_t i = 0; i < process_of(target).fds.size(); ++i) {
            const FdKind k = process_of(target).fds[i].kind;
            if (k == FdKind::kNone) continue;
            if (!out.empty()) out += ' ';
            out.fmt("%u:", static_cast<unsigned int>(i));
            if (k == FdKind::kService) {
                const ServiceEndpoint* svc = service_of(process_of(target).fds[i]);
                out.fmt("svc(%s)", svc ? svc->path.data() : "ended");
            } else if (k == FdKind::kTicks) { out += "ticks"; }
            else if (k == FdKind::kPipeRead) { out += "pipe-r"; }
            else if (k == FdKind::kPipeWrite) { out += "pipe-w"; }
            else if (k == FdKind::kSocket) { out += "sock"; }
            else { out += "vfs"; }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcTrace) return trace_read(t, process_of(t).fds[sqe.handle], sqe);
    if (fd.kind == FdKind::kProcPerf) {
        kern::String out;
        out.fmt("ticks=%llu sw=%u sys=%u ipc=%u zc=%u irqw=%u irqh=%u irqto=%u cow=%u dem=%u cpus=%u lspin=%llu\n",
                static_cast<unsigned long long>(g_timer_ticks),
                g_context_switches, g_perf_syscalls, g_ipc_replies, g_zero_copy_writes,
                g_perf_irq_waits, g_perf_irq_hits, g_perf_irq_timeouts,
                g_cow_faults, __atomic_load_n(&g_demand_faults, __ATOMIC_RELAXED), g_online_cpu_count,
                static_cast<unsigned long long>(__atomic_load_n(&g_kern_lock_spins, __ATOMIC_RELAXED)));
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            const bool idle = __atomic_load_n(&g_per_cpu[c].idle, __ATOMIC_RELAXED) != 0u;
            const uint32_t idle_ticks = static_cast<uint32_t>(idle_time(g_per_cpu[c], g_hal->timer_now()) / g_tick_interval);
            out.fmt("cpu%u t=%u sw=%u sys=%u ipi=%u idle=%u it=%u wake=%u\n",
                    c, g_per_cpu[c].ticks, g_per_cpu[c].switches, g_per_cpu[c].syscalls,
                    g_per_cpu[c].ipi_count, idle ? 1u : 0u, idle_ticks, g_per_cpu[c].wakeups);
            if ((t->uid == 0 || (t->caps & kCapSuper)) && __atomic_load_n(&g_per_cpu[c].pmu_active, __ATOMIC_ACQUIRE)) {
                uint64_t val = 0;
                const int32_t rc = cpu_reg_on(c, 0, &val, false, hal::PmuOp::kRead);
                if (rc < 0) {
                    out.fmt("pmu cpu=%u error=%d\n", c, rc);
                    continue;
                }
                using P = hal::PmuCounters;
                const auto& pmu = g_per_cpu[c].pmu;
                const char* name = pmu.fixed_mask ? "pmu" : "llc";
                auto count = [&](P::Index i) { return static_cast<unsigned long long>(pmu.value[i]); };
                const bool general_group = pmu.group == hal::PmuOp::kStartLlc || pmu.group == hal::PmuOp::kStart || pmu.group == hal::PmuOp::kStartAll;
                out.fmt("%s cpu=%u", name, c);
                if (pmu.all_rings) out += " mode=all";
                if (general_group) {
                    const auto refs = count(P::kRefs), misses = count(P::kMisses);
                    out.fmt(" refs=%llu misses=%llu", refs, misses);
                    if (refs && misses <= ~uint64_t{0} / 10000)
                        out.fmt(" miss_bp=%llu", misses * 10000 / refs);
                } else {
                    for (const auto& group : pmu_groups) {
                        if (group.op != pmu.group) continue;
                        out.fmt(" group=%s", group.name);
                        for (unsigned i = 0; i < P::selectors(group.op); ++i)
                            out.fmt(" %s=%llu", group.fields[i], static_cast<unsigned long long>(pmu.value[i]));
                    }
                }
                if (pmu.fixed_mask)
                    out.fmt(" instructions=%llu cycles=%llu ref_cycles=%llu",
                            count(P::kInstructions), count(P::kCycles), count(P::kRefCycles));
                if ((pmu.group == hal::PmuOp::kStart || pmu.group == hal::PmuOp::kStartAll) && pmu.gp_count >= 4u)
                    out.fmt(" branches=%llu branch_misses=%llu", count(P::kBranches), count(P::kMispredicts));
                out.fmt("\n");
            }
        }
        // Top syscall opcodes.
        {
            uint32_t ops[kPerfOpMax];
            bool any_ops = false;
            for (size_t i = 0; i < kPerfOpMax; ++i) {
                ops[i] = __atomic_load_n(&g_perf_opcodes[i], __ATOMIC_RELAXED);
                if (ops[i]) any_ops = true;
            }
            if (any_ops) {
                out += "ops";
                for (uint32_t k = 0; k < 16u; ++k) {
                    size_t best = kPerfOpMax;
                    for (size_t i = 0; i < kPerfOpMax; ++i)
                        if (ops[i] && (best == kPerfOpMax || ops[i] > ops[best])) best = i;
                    if (best == kPerfOpMax) break;
                    out.fmt(" %s=%u", perf_opcode_name(static_cast<uint32_t>(best)), ops[best]);
                    ops[best] = 0;
                }
                out += '\n';
            }
        }
        // VM exit / I/O port / MMIO breakdown (kvm_stat style), summed across PerCpu counters.
        uint64_t vm_entries = __atomic_load_n(&g_perf_vm_entries, __ATOMIC_RELAXED);
        uint32_t vm_exits[kPerfVmExits]{};
        uint32_t vm_ops[kPerfVmOps]{};
        for (size_t i = 0; i < kPerfVmExits; ++i) vm_exits[i] = g_perf_vm_exits[i];
        for (size_t i = 0; i < kPerfVmOps; ++i) vm_ops[i] = __atomic_load_n(&g_perf_vm_ops[i], __ATOMIC_RELAXED);
        for (uint32_t c = 0; c < g_cpu_limit; ++c) {
            const PerCpu& pc = g_per_cpu[c];
            vm_entries += pc.vm_entries;
            for (size_t i = 0; i < kPerfVmExits; ++i) vm_exits[i] += pc.vm_exits[i];
            for (size_t i = 0; i < kPerfVmOps; ++i) vm_ops[i] += pc.vm_ops[i];
        }
        if (vm_entries > 0) {
            out.fmt("vm entries=%llu fills=%u io=%u mmio=%u hlt=%u int=%u cpuid=%u msr=%u intr=%u fault=%u fpu=%u vendor=%u\n",
                    static_cast<unsigned long long>(vm_entries), g_perf_vm_fills,
                    vm_exits[abi::kVmExitIo], vm_exits[abi::kVmExitMmio],
                    vm_exits[abi::kVmExitHlt], vm_exits[abi::kVmExitInt],
                    vm_exits[abi::kVmExitCpuid], vm_exits[abi::kVmExitMsr],
                    vm_exits[abi::kVmExitIntr], vm_exits[abi::kVmExitFault],
                    vm_exits[abi::kVmExitFpu], vm_exits[abi::kVmExitVendor]);
            static constexpr const char* kVmOpNames[kPerfVmOps] = {
                "query", "create", "map", "get_regs", "set_regs", "run",
                "attach_pci", "set_ldt", "create_vcpu", "kick", "irqchip", "set_irq",
            };
            out += "vm_ops";
            for (size_t i = 0; i < kPerfVmOps; ++i) {
                if (vm_ops[i]) out.fmt(" %s=%u", kVmOpNames[i], vm_ops[i]);
            }
            out += '\n';
            PerfVmIoSlot io[kPerfVmIoSlots]{};
            uint32_t io_overflow = g_perf_vm_io_overflow;
            for (uint32_t c = 0; c < g_cpu_limit; ++c) {
                const PerCpu& pc = g_per_cpu[c];
                io_overflow += pc.vm_io_overflow;
                for (size_t s = 0; s < kPerfVmIoSlots; ++s) {
                    if (__atomic_load_n(&pc.vm_io[s].used, __ATOMIC_ACQUIRE) == 0u || pc.vm_io[s].count == 0u) continue;
                    const uint16_t port = pc.vm_io[s].port;
                    const uint8_t dir = pc.vm_io[s].is_in;
                    const uint32_t cnt = pc.vm_io[s].count;
                    bool merged = false;
                    for (size_t i = 0; i < kPerfVmIoSlots; ++i) {
                        if (!io[i].used) {
                            io[i] = PerfVmIoSlot{port, dir, 1u, cnt};
                            merged = true;
                            break;
                        }
                        if (io[i].port == port && io[i].is_in == dir) {
                            io[i].count += cnt;
                            merged = true;
                            break;
                        }
                    }
                    if (!merged) io_overflow += cnt;
                }
            }
            bool any_io = false;
            for (size_t i = 0; i < kPerfVmIoSlots; ++i) if (io[i].used && io[i].count) any_io = true;
            if (any_io) {
                out += "vm_io";
                for (uint32_t k = 0; k < 20u; ++k) {
                    size_t best = kPerfVmIoSlots;
                    for (size_t i = 0; i < kPerfVmIoSlots; ++i)
                        if (io[i].used && io[i].count && (best == kPerfVmIoSlots || io[i].count > io[best].count)) best = i;
                    if (best == kPerfVmIoSlots) break;
                    out.fmt(" %s:%x=%u", io[best].is_in ? "in" : "out", io[best].port, io[best].count);
                    io[best].count = 0;
                }
                if (io_overflow) out.fmt(" other=%u", io_overflow);
                out += '\n';
            }
            PerfVmMmioSlot mmio[kPerfVmMmioSlots]{};
            uint32_t mmio_overflow = g_perf_vm_mmio_overflow;
            for (uint32_t c = 0; c < g_cpu_limit; ++c) {
                const PerCpu& pc = g_per_cpu[c];
                mmio_overflow += pc.vm_mmio_overflow;
                for (size_t s = 0; s < kPerfVmMmioSlots; ++s) {
                    if (__atomic_load_n(&pc.vm_mmio[s].used, __ATOMIC_ACQUIRE) == 0u || pc.vm_mmio[s].count == 0u) continue;
                    const uint64_t page = pc.vm_mmio[s].page;
                    const uint32_t cnt = pc.vm_mmio[s].count;
                    bool merged = false;
                    for (size_t i = 0; i < kPerfVmMmioSlots; ++i) {
                        if (!mmio[i].used) {
                            mmio[i] = PerfVmMmioSlot{page, cnt, 1u};
                            merged = true;
                            break;
                        }
                        if (mmio[i].page == page) {
                            mmio[i].count += cnt;
                            merged = true;
                            break;
                        }
                    }
                    if (!merged) mmio_overflow += cnt;
                }
            }
            bool any_mmio = false;
            for (size_t i = 0; i < kPerfVmMmioSlots; ++i) if (mmio[i].used && mmio[i].count) any_mmio = true;
            if (any_mmio) {
                out += "vm_mmio";
                for (uint32_t k = 0; k < 12u; ++k) {
                    size_t best = kPerfVmMmioSlots;
                    for (size_t i = 0; i < kPerfVmMmioSlots; ++i)
                        if (mmio[i].used && mmio[i].count && (best == kPerfVmMmioSlots || mmio[i].count > mmio[best].count)) best = i;
                    if (best == kPerfVmMmioSlots) break;
                    out.fmt(" %llx=%u", static_cast<unsigned long long>(mmio[best].page), mmio[best].count);
                    mmio[best].count = 0;
                }
                if (mmio_overflow) out.fmt(" other=%u", mmio_overflow);
                out += '\n';
            }
        }
        const bool perf_priv = (t->uid == 0 || (t->caps & kCapSuper) != 0);
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kUnused || g_tasks[i].state == TaskState::kExited) continue;
            if (!perf_priv && g_tasks[i].uid != t->uid) continue;
            const uint32_t core = (g_tasks[i].running_on_cpu >= 0)
                ? static_cast<uint32_t>(g_tasks[i].running_on_cpu)
                : g_tasks[i].last_cpu;
            out.fmt("#%u %s st=%c c=%u t=%u u=%u k=%u g=%u sw=%u sys=%u pg=%u\n",
                    g_tasks[i].id, g_tasks[i].name,
                    g_tasks[i].status_char(),
                    core, g_tasks[i].cpu_ticks, g_tasks[i].user_ticks, g_tasks[i].kern_ticks, g_tasks[i].guest_ticks,
                    g_tasks[i].switches, g_tasks[i].syscalls,
                    static_cast<uint32_t>(g_tasks[i].owned.size()));
        }
        if (perf_priv && __atomic_load_n(&g_pc_on, __ATOMIC_ACQUIRE)) perf_pc_report(out);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcTaskStats) {
        kern::String out;
        // Reserve before formatting so low memory returns an error instead of half a sample.
        if (!out.reserve(192 + g_task_count * 112)) return abi::kErrNoMem;
        const uint64_t now = g_hal->timer_now();
        uint64_t idle = 0;
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u))
            idle += idle_time(g_per_cpu[c], now);
        out.fmt("%llu %llu %u %u %llu %llu %u %u %u\n",
                static_cast<unsigned long long>(timer_to_us(now - g_clock_start)),
                static_cast<unsigned long long>(timer_to_us(idle)), g_online_cpu_count,
                static_cast<uint32_t>(g_boot->page_size / 1024),
                static_cast<unsigned long long>(g_pmm.total_usable_bytes() / 1024),
                static_cast<unsigned long long>(g_pmm.free_pages()) * (kern::Pmm::kPageSize / 1024),
                (g_load_avg[0] * 100 + 1024) / 2048, (g_load_avg[1] * 100 + 1024) / 2048,
                (g_load_avg[2] * 100 + 1024) / 2048);
        for (size_t i = 0; i < g_task_count; ++i) {
            Task& p = g_tasks[i];
            if (p.state == TaskState::kUnused || p.is_thread) continue;
            uint32_t ticks = __atomic_load_n(&p.cpu_ticks, __ATOMIC_RELAXED);
            char state = p.status_char();
            for_threads(p, [&](Task& thread) {
                ticks += __atomic_load_n(&thread.cpu_ticks, __ATOMIC_RELAXED);
                if (thread.runnable()) state = 'R';
            });
            const bool visible = (t->caps & kCapSuper) != 0 || p.pid == t->pid || p.uid == t->uid;
            const auto rss = visible ? static_cast<long long>(resident_pages(p)) : -1LL;
            char name[32];
            const char* command = p.name;
            if (visible && str_eq("elf-exec", sizeof("elf-exec") - 1, p.name) &&
                p.args.size() && p.args.data()[0]) {
                command = p.args.data();
                for (const char* c = command; *c; ++c) if (*c == '/' && c[1]) command = c + 1;
            }
            size_t n = 0, len = 0;
            while (command[len] && len < sizeof(name) + utf8::kMostBytes) ++len;
            utf8::printable(command, len, [&, full = false](const char* c, size_t bytes) mutable {
                full = full || n + bytes >= sizeof(name);
                if (!full) __builtin_memcpy(name + n, c, bytes), n += bytes;
            });
            name[n] = '\0';
            out.fmt("%u %u %u %c %u %lld %s\n", p.id, p.id_round,
                    static_cast<uint32_t>(p.uid), state, ticks, rss, name);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcTop) {
        kern::String out;
        const bool priv = (t->uid == 0 || (t->caps & kCapSuper) != 0);
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kUnused || g_tasks[i].state == TaskState::kExited) continue;
            if (!priv && g_tasks[i].uid != t->uid) continue;
            if (!out.empty()) out += ' ';
            uint32_t nfd = 0;
            for (size_t f = 0; f < g_tasks[i].fds.size(); ++f) {
                if (g_tasks[i].fds[f].kind != FdKind::kNone) ++nfd;
            }
            const uint32_t core = (g_tasks[i].running_on_cpu >= 0)
                ? static_cast<uint32_t>(g_tasks[i].running_on_cpu)
                : g_tasks[i].last_cpu;
            out.fmt("#%u:%s(%c,c=%u,t=%u,sw=%u,pg=%u,fds=%u)",
                    g_tasks[i].id, g_tasks[i].name,
                    g_tasks[i].status_char(),
                    core, g_tasks[i].cpu_ticks, g_tasks[i].switches,
                    static_cast<uint32_t>(g_tasks[i].owned.size()), nfd);
        }
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            out.fmt(" c%u(t=%u,sw=%u)", c, g_per_cpu[c].ticks, g_per_cpu[c].switches);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcMeminfo) {
        uint32_t shm_active = 0;
        {
            kern::SpinLockGuard sg(g_shm_lock);
            for (const ShmObject& o : g_shm) {
                if (o.npages != 0) ++shm_active;
            }
        }
        uint32_t active_tasks = 0;
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kRunnable || g_tasks[i].state == TaskState::kBlocked) ++active_tasks;
        }
        // In units of 4 KiB for every page size, as its readers count.
        const auto units = [](uint64_t pages) { return static_cast<unsigned long long>(pages * (kern::Pmm::kPageSize / 4096u)); };
        kern::String out;
        out.fmt("free_pages=%llu total_pages=%llu shm_active=%u tasks=%u cow=%u demand=%u thp=%u pt=%u stack=%u",
                units(g_pmm.free_pages()),
                static_cast<unsigned long long>(g_pmm.total_usable_bytes() >> 12),
                shm_active, active_tasks,
                g_cow_faults, __atomic_load_n(&g_demand_faults, __ATOMIC_RELAXED), g_thp_faults,
                g_pt_pages_alloc, __atomic_load_n(&g_stack_grows, __ATOMIC_RELAXED));
        uint32_t zombies = 0;
        size_t zombie_pages = 0;
        for (uint32_t i : tasks_in(TaskState::kExited)) {
            if (g_tasks[i].is_thread) continue;
            ++zombies;
            zombie_pages += resident_pages(g_tasks[i]);
        }
        out.fmt(" shm_pages=%llu user_pages=%llu kernel_pages=%llu zombies=%u zombie_pages=%llu",
                units(g_pmm.used_pages(kern::PageUse::kShm)),
                units(g_pmm.used_pages(kern::PageUse::kUser)),
                units(g_pmm.used_pages(kern::PageUse::kKernel)),
                zombies, units(zombie_pages));
        swap_format_meminfo(out);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcSwaps) {
        kern::String out;
        swap_format_swaps(out);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcShm) {
        kern::String out;
        const bool priv = (t->uid == 0 || (t->caps & kCapSuper) != 0);
        Task& proc = process_of(t);
        {
            kern::SpinLockGuard sg(g_shm_lock);
            for (size_t o = 0; o < g_shm.size(); ++o) {
                if (g_shm[o].npages == 0) continue;
                const auto id = static_cast<uint32_t>(o + 1u);
                if (!priv && g_shm[o].owner != proc.pid && !proc.vm.shm(id)) continue;
                out.fmt("id=%u pages=%u refs=%u owner=%u%s", id, g_shm[o].npages, g_shm[o].refs, g_shm[o].owner,
                        g_shm[o].owner == 0 || find_task_by_id(g_shm[o].owner) ? "" : "(ended)");
                if (g_shm[o].lazy) out.fmt(" present=%u", g_shm[o].present);
                for (size_t i = 0; i < g_task_count; ++i)
                    if (g_tasks[i].state != TaskState::kUnused && g_tasks[i].vm.shm(id) &&
                        (priv || g_tasks[i].pid == proc.pid)) out.fmt(" #%u:%s", g_tasks[i].id, g_tasks[i].name);
                out += '\n';
            }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCwd) {
        return emit_read_result(sqe, process_of(t).cwd.data(), process_of(t).cwd.size());
    }
    if (fd.kind == FdKind::kProcArgv) {
        return emit_read_result(sqe, process_of(t).args.data(), process_of(t).args.size(), false);
    }
    if (fd.kind == FdKind::kProcArgs) {
        // Legacy text form: the packed strings joined by single spaces.
        const size_t n = process_of(t).args.empty() ? 0u : process_of(t).args.size() - 1u;
        kern::ByteBuf text{};
        if (!text.reserve(n)) return abi::kErrNoMem;
        const char* src = process_of(t).args.data();
        for (size_t i = 0; i < n; ++i) text.data()[i] = src[i] == '\0' ? ' ' : src[i];
        text.set_size(n);
        const int32_t rc = emit_read_result(sqe, text.data(), n, false);
        text.release();
        return rc;
    }
    if (fd.kind == FdKind::kProcEnv) {
        return emit_read_result(sqe, process_of(t).env.data(), process_of(t).env.size());
    }
    if (fd.kind == FdKind::kBootElf) {
        if (fd.server_fid >= g_boot->module_count) return abi::kErrNoEnt;
        const hal::BootModule* mod = &g_boot->modules[fd.server_fid];
        const size_t off = static_cast<size_t>(sqe.aux[1]);
        if (off >= mod->size) return 0;
        return emit_read_span(sqe, mod->data + off, mod->size - off, false);
    }
    if (fd.kind == FdKind::kDevBusAttr) {
        const uint32_t bus = fd.service_idx >> 24;
        const uint32_t idx = fd.service_idx & 0xFFFFFFu;
        const uint32_t aid = fd.server_fid;
        if (bus == 4 && idx < g_boot->cpu_count && (aid == 3 || aid == 5 || aid == 6)) {
            if (g_online_cpus.test(idx) && current_cpu() != idx) {
                if (!t->cpu_probe_restore) {
                    t->cpu_probe_saved_cpus.assign(affinity(*t));
                    t->cpu_probe_restore = true;
                }
                affinity(*t).reset();
                affinity(*t).set(idx);
                update_rt_reservation(*t);
                kick_idle_cpu_for(t->slot);
                *should_resched = true;
                return abi::kErrAgain;
            }
            if (t->cpu_probe_restore) {
                affinity(*t).assign(t->cpu_probe_saved_cpus);
                t->cpu_probe_restore = false;
                update_rt_reservation(*t);
            }
        }
        kern::String out;
        format_dev_bus_attr(bus, idx, aid, out);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevKcons) {
        if (__atomic_load_n(&g_kcons_owner_id, __ATOMIC_ACQUIRE) != static_cast<int32_t>(t->pid)) return abi::kErrBadFd;
        const bool shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (shm && !validate_shm_range(shm_id, sqe.offset, sqe.len, nullptr, true)) return abi::kErrInval;
        size_t done = 0;
        while (done < sqe.len) {
            char tmp[512];
            size_t n = 0;
            {
                kern::SpinLockGuard klg(g_klog_lock);
                n = kcons_take_locked(tmp, sqe.len - done < sizeof(tmp) ? sqe.len - done : sizeof(tmp));
            }
            if (n == 0) break;
            if (shm) {
                if (!shm_write_bytes(shm_id, sqe.offset + done, tmp, n)) {
                    kern::SpinLockGuard klg(g_klog_lock);
                    kcons_give_back_locked(n);
                    return done > 0 ? static_cast<int32_t>(done) : abi::kErrNoMem;
                }
            } else if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + done), tmp, n)) {
                kern::SpinLockGuard klg(g_klog_lock);
                kcons_give_back_locked(n);
                return done > 0 ? static_cast<int32_t>(done) : abi::kErrPerm;
            }
            done += n;
        }
        return static_cast<int32_t>(done);
    }
    if (fd.kind == FdKind::kDevKlog) {
        // Copied out in pieces: the SHM and user copies must not run under g_klog_lock.
        const bool shm = (sqe.flags & abi::kSqeFlagShm) != 0;
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (shm && !validate_shm_range(shm_id, sqe.offset, sqe.len, nullptr, true)) return abi::kErrInval;
        const size_t off = static_cast<size_t>(sqe.aux[1]);
        size_t done = 0;
        while (done < sqe.len) {
            char tmp[512];
            size_t n = 0;
            {
                kern::SpinLockGuard klg(g_klog_lock);
                n = klog_read(tmp, off + done, sqe.len - done < sizeof(tmp) ? sqe.len - done : sizeof(tmp));
            }
            if (n == 0) break;
            if (shm) {
                if (!shm_write_bytes(shm_id, sqe.offset + done, tmp, n)) return done > 0 ? static_cast<int32_t>(done) : abi::kErrNoMem;
            } else if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + done), tmp, n)) return abi::kErrPerm;
            done += n;
        }
        if (shm && done < sqe.len) {
            const char nul = '\0';
            (void)shm_write_bytes(shm_id, sqe.offset + done, &nul, 1);
        }
        return static_cast<int32_t>(done);
    }
    if (fd.kind == FdKind::kDevNull) {
        if ((sqe.flags & abi::kSqeFlagShm) != 0 && sqe.len > 0) {
            const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
            if (validate_shm_range(shm_id, sqe.offset, 1u, nullptr, true)) {
                const char nul = '\0';
                shm_write_bytes(shm_id, sqe.offset, &nul, 1);
            }
        }
        return 0;
    }
    if (fd.kind == FdKind::kDevZero) {
        static const uint8_t kZeros[4096]{};
        constexpr size_t kMaxZeroRead = 262144u;
        size_t rem = (sqe.len > kMaxZeroRead) ? kMaxZeroRead : sqe.len;
        if ((sqe.flags & abi::kSqeFlagShm) != 0) {
            const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
            if (!validate_shm_range(shm_id, sqe.offset, static_cast<uint32_t>(rem), nullptr, true)) return abi::kErrInval;
            size_t done = 0;
            while (done < rem) {
                const size_t c = (rem - done > sizeof(kZeros)) ? sizeof(kZeros) : (rem - done);
                if (!shm_write_bytes(shm_id, sqe.offset + done, kZeros, c)) return done > 0 ? static_cast<int32_t>(done) : abi::kErrNoMem;
                done += c;
            }
            return static_cast<int32_t>(rem);
        }
        size_t done = 0;
        while (done < rem) {
            const size_t c = (rem - done > sizeof(kZeros)) ? sizeof(kZeros) : (rem - done);
            if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr + done), kZeros, c)) return abi::kErrPerm;
            done += c;
        }
        return static_cast<int32_t>(rem);
    }
    if (fd.kind == FdKind::kProcLoadAvg) {
        kern::String out;
        for (unsigned i = 0; i < 3; ++i) {
            const uint32_t hundredths = (g_load_avg[i] * 100 + 1024) / 2048;
            if (i) out += " ";
            out.fmt("%u.%02u", hundredths / 100, hundredths % 100);
        }
        out += "\n";
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcSchedStat) {
        kern::String out;
        out.fmt("rq_total=%u woken=%u switches=%llu lock_spins=%llu fast_syscalls=%llu fast_faults=%llu\n",
                __atomic_load_n(&g_rq_total, __ATOMIC_ACQUIRE),
                __atomic_load_n(&g_woken_count, __ATOMIC_ACQUIRE),
                static_cast<unsigned long long>(g_context_switches),
                static_cast<unsigned long long>(g_kern_lock_spins),
                static_cast<unsigned long long>(__atomic_load_n(&g_fast_syscalls, __ATOMIC_RELAXED)),
                static_cast<unsigned long long>(__atomic_load_n(&g_fast_anon_faults, __ATOMIC_RELAXED)));
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            const PerCpu& pc = g_per_cpu[c];
            out.fmt("cpu%u rq=%u steals=%u switches=%u syscalls=%u ipi=%u empty=%u\n",
                    c, __atomic_load_n(&pc.rq_count, __ATOMIC_ACQUIRE),
                    pc.steals, pc.switches, pc.syscalls, pc.ipi_count, pc.empty_wakeups);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCpuidle) {
        kern::String out;
        hal::CpuPower power{};
        if (g_hal->cpu_power && g_hal->cpu_power(power))
            out.fmt("cluster mhz=%u mv=%u peak_mc=%u busy_pct=%u limited=%u fault=%u\n",
                    power.mhz, power.mv, power.peak_mc, power.busy, unsigned(power.limited), unsigned(power.fault));
        for (uint32_t i = 0; i < g_idle_count; ++i) {
            const hal::IdleState& st = g_idle_choices[i].info;
            out.fmt("state%u %s latency_us=%u residency_us=%u%s\n", i, st.name, st.latency_us, st.residency_us, st.watches ? " watches" : "");
        }
        const uint64_t khz = g_boot->timer_freq_hz / 1000u;
        const uint64_t now = g_hal->timer_now();
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1u)) {
            const auto times = cpu_times(g_per_cpu[c], now);
            out.fmt("cpu%u busy_us=%llu idle_us=%llu brief_us=%llu wake=%u empty=%u", c, static_cast<unsigned long long>(times.busy_us),
                    static_cast<unsigned long long>(times.idle_us), static_cast<unsigned long long>(times.brief_us),
                    g_per_cpu[c].wakeups, g_per_cpu[c].empty_wakeups);
            for (uint32_t i = 0; i < g_idle_count; ++i) {
                const IdleUse& u = g_idle_use[static_cast<size_t>(c) * g_idle_limit + i];
                out.fmt(" %s=%u/%llums", g_idle_choices[i].info.name, u.entries,
                        static_cast<unsigned long long>(u.time / (khz ? khz : 1u)));
            }
            out += '\n';
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcLimits) {
        kern::String out;
        out.fmt("fds_per_task=%llu tasks=%llu tasks_used=%llu pipe_pages=%llu pipe_pages_used=%llu "
                "queue=%u binds=%llu cpus=%u\n",
                static_cast<unsigned long long>(g_fd_limit), static_cast<unsigned long long>(g_tasks.limit()),
                static_cast<unsigned long long>(g_task_count), static_cast<unsigned long long>(g_pipe_page_limit),
                static_cast<unsigned long long>(g_pipe_pages), g_service_queue_max,
                static_cast<unsigned long long>(g_bind_limit), static_cast<unsigned>(g_online_cpus.count()));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcUptime) {
        const uint64_t ms = g_timer_ticks * 10ULL;
        const uint64_t sec = ms / 1000u;
        kern::String out;
        out.fmt("uptime_s=%llu uptime_ms=%llu ticks=%llu\n",
                static_cast<unsigned long long>(sec),
                static_cast<unsigned long long>(ms),
                static_cast<unsigned long long>(g_timer_ticks));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevIommu) {
        hal::IommuStatus st{};
        if (g_hal->iommu_status) (void)g_hal->iommu_status(&st);
        abi::VmCaps vc{};
        if (g_hal->vm_query) (void)g_hal->vm_query(&vc);
        kern::String out;
        out.fmt("iommu=%s units=%u active=%u domains=%u events=%u",
                st.kind ? st.kind : "none", st.units, st.active ? 1u : 0u, st.domains, st.events);
        if (st.events > 0) {
            out.fmt(" last_code=0x%x last_bdf=0x%04x last_addr=0x%llx",
                    st.last_event_code, st.last_event_bdf, static_cast<unsigned long long>(st.last_event_addr));
        }
        out.fmt("\nvm=%s caps=0x%x rev=%u max_vcpus=%u max_gpa=0x%llx\n",
                abi::vm_backend_name(vc.backend), vc.caps, vc.revision, vc.max_vcpus,
                static_cast<unsigned long long>(vc.max_gpa));
        for (const auto& source : st.fault_log.sources) {
            if (!source.count) break;
            out.fmt("DMA %04x:%02x:%02x.%x faults=%u info=0x%08x addr=0x%llx\n",
                    source.segment, source.bdf >> 8, (source.bdf >> 3) & 31, source.bdf & 7,
                    source.count, source.info, static_cast<unsigned long long>(source.address));
        }
        if (st.fault_log.untracked) out.fmt("DMA untracked_faults=%u\n", st.fault_log.untracked);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcVersion) {
        kern::String out;
        out += "krnl " KRNL_VERSION " (" KRNL_GIT_REV ", " __DATE__ " " __TIME__ ") ";
        out += g_boot->arch_name;
        out += ' ';
        out += g_boot->platform_name;
        out += '\n';
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcCmdline) {
        kern::String out;
        if (g_boot && g_boot->cmdline && g_boot->cmdline[0]) out += g_boot->cmdline;
        out += '\n';
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevPower) {
        kern::String out;
        uint32_t hooks[kPmMaxHooks]{};
        const uint32_t nhooks = collect_pm_hooks(hooks, nullptr);
        out.fmt("states: poweroff reboot%s%s\nsuspends=%u hibernates=%u hooks=%u",
                g_hal && g_hal->suspend_s3 ? " suspend(s3)" : "",
                g_hal && g_hal->hibernate_snapshot && g_hal->hibernate_restore ? " hibernate(s4)" : "",
                g_s3_count, g_s4_count, nhooks);
        for (uint32_t i = 0; i < nhooks; ++i) {
            const kern::ByteBuf& p = g_services[hooks[i]].path;
            out.fmt(" %.*s", static_cast<int>(p.size() - 8u), p.data() + 8u);
        }
        out.fmt("\nlast_pm: suspended=%u resumed=%u timeouts=%u\n",
                g_pm_s3.last_suspended, g_pm_s3.last_resumed, g_pm_s3.last_timeouts);
        if (g_pm_s3.phase == PmS3State::Phase::kIdle) {
            for (uint32_t i = 0; i < g_pm_s3.count; ++i) {
                const auto& r = g_pm_s3.results[i];
                const char* state = r.status == abi::kPmVerified ? "verified" :
                    r.status == abi::kPmRecovered ? "recovered" :
                    r.status == 0 ? "unverified" : "failed";
                out.fmt("resume_check %s %s", r.name, state);
                if (r.status < 0) out.fmt(" error=%d", r.status);
                out += '\n';
            }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevAcpi) {
        kern::String out;
        if (g_boot->acpi_lapic_base != 0 || g_boot->acpi_ecam_base != 0 ||
            g_boot->acpi_pm1a_cnt != 0 || g_boot->acpi_hpet_base != 0) {
            out.fmt("acpi=ok cpus=%u lapic=0x%llx ioapic=0x%llx hpet=0x%llx",
                    g_boot->acpi_cpu_count ? g_boot->acpi_cpu_count : g_boot->cpu_count,
                    static_cast<unsigned long long>(g_boot->acpi_lapic_base),
                    static_cast<unsigned long long>(g_boot->acpi_ioapic_base),
                    static_cast<unsigned long long>(g_boot->acpi_hpet_base));
            if (g_boot->acpi_hpet_hz != 0) {
                out.fmt(" hpet_hz=%llu", static_cast<unsigned long long>(g_boot->acpi_hpet_hz));
            }
            out.fmt(" ecam=0x%llx bus=0..%u pm1a=0x%llx",
                    static_cast<unsigned long long>(g_boot->acpi_ecam_base),
                    g_boot->acpi_ecam_end_bus,
                    static_cast<unsigned long long>(g_boot->acpi_pm1a_cnt));
            if (g_boot->acpi_s5_valid) out.fmt(" s5=%u", g_boot->acpi_s5_typa);
            out.fmt(" aml_objs=%u prt=%u rsdp=0x%llx\n", g_boot->acpi_aml_nodes, g_boot->acpi_prt_count,
                    static_cast<unsigned long long>(g_boot->acpi_rsdp));
        } else {
            out.fmt("acpi=none cpus=%u\n", g_boot->cpu_count);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevDtProp) {
        hal::fdt::FdtView fdt;
        if (!open_boot_fdt(fdt)) return 0;
        const uint8_t* const sbase = fdt.struct_data();
        const uint32_t ssize = fdt.struct_size();
        const uint32_t off = fd.service_idx;
        if (!sbase || off + 12u > ssize || abi::rd_be32(sbase + off) != hal::fdt::kTokProp) return 0;
        const uint32_t plen = abi::rd_be32(sbase + off + 4u);
        if (plen > ssize - (off + 12u)) return 0;
        return emit_read_result(sqe, sbase + off + 12u, plen);
    }
    if (fd.kind == FdKind::kDevIsa) {
        kern::String out;
        if (g_isa_dev_count == 0) {
            out += "none\n";
        } else {
            for (size_t i = 0; i < g_isa_dev_count; ++i) {
                const abi::IsaDevice& d = g_isa_devs[i];
                out.fmt("isa%u csn=%u id=%s",
                        static_cast<unsigned>(i),
                        static_cast<unsigned>(d.csn),
                        d.pnp_id[0] ? d.pnp_id : "PNP0000");
                if (d.io_base != 0) {
                    out.fmt(" io=0x%x/%u", static_cast<unsigned>(d.io_base), static_cast<unsigned>(d.io_len));
                }
                if (d.mem_len != 0) {
                    out.fmt(" mem=0x%x/0x%x", static_cast<unsigned>(d.mem_base), static_cast<unsigned>(d.mem_len));
                }
                out.fmt(" irq=%u", static_cast<unsigned>(d.irq));
                if (d.dma != abi::kIsaNoDma) {
                    out.fmt(" dma=%u", static_cast<unsigned>(d.dma));
                }
                if (d.is_pnp) out += " pnp=1";
                out.fmt(" name=%s\n", d.name[0] ? d.name : abi::isa_pnp_device_name(d.pnp_id));
            }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevPci) {
        kern::String out;
        if (g_pci_devs.empty()) {
            out += "none\n";
        } else {
            for (size_t i = 0; i < g_pci_devs.size(); ++i) {
                const PciDevice& d = g_pci_devs[i];
                if (d.removed) continue;
                const kern::pci::Bar& b0 = d.bars[0];
                const bool enabled = pci_responds(d);
                out.fmt("%02x:%02x.%u %04x:%04x cls=%02x:%02x enabled=%u ",
                        d.bus, d.slot, d.func, d.vendor, d.device, d.cls, d.sub, enabled ? 1u : 0u);
                if (!enabled) {
                    out.fmt("name=%s\n", abi::pci_device_name(d.vendor, d.device, d.cls, d.sub));
                    continue;
                }
                out += "bar0=0x";
                if (b0.addr > 0xFFFFFFFFULL) {
                    out.fmt("%08x", static_cast<uint32_t>(b0.addr >> 32));
                }
                out.fmt("%08x(%s", static_cast<uint32_t>(b0.addr & 0xFFFFFFFFu),
                        (b0.flags & abi::kPciBarIo) ? "io" : "mmio");
                if (b0.size != 0) out.fmt(",%llu", static_cast<unsigned long long>(b0.size));
                if (d.msi_cap != 0) out += ",msi";
                if (d.msix_cap != 0) out += ",msix";
                out.fmt(") irq=%u bm=%u drv=%s",
                        d.irq, ((d.cmd & abi::kPciCmdBusMaster) != 0) ? 1u : 0u,
                        d.driver[0] != '\0' ? d.driver : "none");
                if (d.dma_keep != 0 && g_dma_keeps[d.dma_keep - 1u].ended) {
                    out.fmt(" kept_kib=%llu", static_cast<unsigned long long>(dma_kept_pages(g_dma_keeps[d.dma_keep - 1u])) *
                                                  (g_boot->page_size / 1024u));
                }
                if (d.pm_cap != 0) {
                    out.fmt(" pm=D%u", static_cast<unsigned>(d.pm_state));
                }
                out.fmt(" name=%s\n", abi::pci_device_name(d.vendor, d.device, d.cls, d.sub));
            }
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevHvTerm) {
        char text[hal::kConsoleReadMost];
        if (sqe.len < sizeof(text)) return abi::kErrInval; // what the hypervisor hands out is gone there
        size_t n = 0;
        {
            kern::SpinLockGuard guard(g_klog_lock);
            n = g_hal->console_read(text);
        }
        return n == 0 ? abi::kErrWouldBlock : emit_read_span(sqe, text, n, false);
    }
    if (fd.kind == FdKind::kDevUrandom || fd.kind == FdKind::kDevRandom) {
        if (fd.kind == FdKind::kDevRandom) {
            const bool ready = random_ready();
            if (ready || nonblocking(fd, sqe)) {
                t->sleep_until = 0;
                if (!ready) return abi::kErrWouldBlock;
            } else {
                if (t->sleep_until == 0 || has_passed(t->sleep_until)) arm_sleep(*t, sqe, 20);
                note_sleep(*t);
                t->set_state(TaskState::kBlocked);
                *should_resched = true;
                return abi::kErrAgain;
            }
        }
        uint8_t rbuf[1024];
        const size_t n = sqe.len < sizeof(rbuf) ? sqe.len : sizeof(rbuf);
        random_bytes(rbuf, n);
        const int32_t r = emit_read_span(sqe, rbuf, n, false); // a stream: the offset does not apply
        crypto::wipe(rbuf, sizeof(rbuf));
        return r;
    }
    if (fd.kind == FdKind::kDevRtc) {
        const uint64_t epoch = realtime().sec;
        const abi::CivilTime c = abi::unix_to_civil(epoch);
        kern::String out;
        out.fmt("epoch=%llu %u-%02u-%02u %02u:%02u:%02u UTC", static_cast<unsigned long long>(epoch), c.year, c.month, c.day, c.hour, c.min, c.sec);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kDevTime) {
        const uint64_t ticks = g_timer_ticks, now = g_hal->timer_now(), us = timer_to_us(now);
        kern::String out;
        out.fmt("uptime_ms=%llu ticks=%llu us=%llu freq_hz=%llu now=%llu",
                static_cast<unsigned long long>(ticks * 10ULL),
                static_cast<unsigned long long>(ticks),
                static_cast<unsigned long long>(us),
                static_cast<unsigned long long>(g_boot->timer_freq_hz),
                static_cast<unsigned long long>(now));
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcStatus) {
        Task* target = status_task(fd);
        if (!target) return abi::kErrNoEnt;
        const char st = target->status_char();
        kern::String out;
        const uint32_t core = (target->running_on_cpu >= 0)
            ? static_cast<uint32_t>(target->running_on_cpu)
            : target->last_cpu;
        out.fmt("pid=%u name=%s state=%c core=%u pages=%u caps=0x%x uid=%u gid=%u nice=%d aff=",
                target->id, target->name, st, core, static_cast<uint32_t>(target->owned.size()),
                target->caps, target->uid, target->gid, static_cast<int>(target->nice));
        cpuset_hex(affinity(*target), [&](char c) { out += c; });
        out.fmt(" sw=%u rss=%llu swapped=%u%s", target->switches, static_cast<unsigned long long>(resident_pages(process_of(target))),
                static_cast<unsigned>(process_of(target).vm.swaps.size()), process_of(target).no_swap ? " noswap" : "");
        // What a blocked task waits for, to find a lost wakeup. The ids reveal layout and IPC: only for who may debug it.
        if (st == 'B' && may_inspect(t, process_of(target))) {
            static constexpr const char* kWaits[] = {"none", "pipe", "space", "task", "child", "futex", "service", "debug",
                                                     "position", "swap", "vcpu", "eventset", "file"};
            static_assert(sizeof(kWaits) / sizeof(kWaits[0]) == static_cast<size_t>(WaitOn::kFile) + 1u, "WaitOn names");
            const auto kind = static_cast<size_t>(target->wait_kind);
            out.fmt(" wait=%s", kind < sizeof(kWaits) / sizeof(kWaits[0]) ? kWaits[kind] : "?"); // read without a lock
            if (kind != static_cast<size_t>(WaitOn::kNothing)) out.fmt(":%llu", static_cast<unsigned long long>(target->wait_id));
            out.fmt(" svc=%d req=%u reply=%u tid=%d pipe=%d irq=%d futex=0x%llx", target->blocked_svc_idx,
                    target->blocked_req_id, target->blocked_needs_reply ? 1u : 0u, target->blocked_wait_tid,
                    target->blocked_pipe_idx, target->blocked_irq,
                    static_cast<unsigned long long>(target->blocked_futex_va));
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kVfsDir) {
        kern::String out;
        list_kernel_dir(fd, out);
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcMounts) {
        kern::String out;
        for (size_t i = 0; i < g_services.size(); ++i) {
            const ServiceEndpoint& svc = g_services[i];
            if (!svc.active || !svc.is_prefix) continue;
            const char* src = "srv";
            if (svc.owner_task_idx < g_task_count && g_tasks[svc.owner_task_idx].name[0] != '\0')
                src = g_tasks[svc.owner_task_idx].name;
            const char* fstype = svc.fs_type[0] ? svc.fs_type : "p9fs";
            out.fmt("%s %s %s %s 0 0\n", src, svc.path.data(), fstype,
                    svc.read_only ? "ro" : "rw");
        }
        if (process_of(t).ns) {
            const Namespace& ns = g_namespaces[process_of(t).ns];
            auto field = [&](const kern::ByteBuf& path) {
                for (size_t i = 0; i < path.size(); ++i) {
                    const char c = path.data()[i];
                    if (c == ' ') out += "\\040";
                    else if (c == '\\') out += "\\134";
                    else if (c == '\t') out += "\\011";
                    else if (c == '\n') out += "\\012";
                    else out.push_back(c);
                }
                out.push_back(' ');
            };
            for (const PathBind& b : ns.binds) {
                if (!b.mounted) continue;
                field(b.target);
                field(b.alias);
                out += "none rw,bind 0 0\n";
            }
        }
        out += "proc /proc procfs ro 0 0\n";
        out += "dev /dev devfs rw 0 0\n";
        out += "boot /boot bootfs ro 0 0\n";
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kProcPs) {
        kern::String out;
        for (size_t i = 0; i < g_task_count; ++i) {
            if (g_tasks[i].state == TaskState::kUnused) continue;
            const char st = g_tasks[i].status_char();
            if (!out.empty()) out += ' ';
            out.fmt("#%u %s %c", g_tasks[i].id, g_tasks[i].name, st);
        }
        return emit_read_result(sqe, out.c_str(), out.size());
    }
    if (fd.kind == FdKind::kRemote) {
        if (t->uid != 0 && (t->caps & kCapSuper) == 0) {
            return abi::kErrPerm;
        }
        if (sqe.len < sizeof(uint32_t)) {
            return abi::kErrInval;
        }
        uint32_t val = 0;
        const hal::CpuId me = current_cpu();
        if (me == g_sec_cpu_id || g_online_cpu_count <= 1u) {
            val = ++g_core1_remote_reads;
        } else {
            const uint32_t prev_seq = __atomic_load_n(&g_per_cpu[g_sec_cpu_id].reply_seq, __ATOMIC_ACQUIRE);
            g_per_cpu[g_sec_cpu_id].to_cpu.push(InterCoreMsg{
                .kind = 3, // kRemoteRead
                .from_cpu = static_cast<uint16_t>(me),
                .payload = t->id,
                .reserved = 0,
            });
            g_hal->ipi_send(g_sec_cpu_id);
            for (uint32_t spin = 0; spin < 50000000u &&
                 __atomic_load_n(&g_per_cpu[g_sec_cpu_id].reply_seq, __ATOMIC_ACQUIRE) == prev_seq; ++spin) {
                service_pending_tlb_shootdown(me);
                service_cpu_reg_request(me);
                service_mailbox(me);
                kern::cpu_relax();
            }
            if (__atomic_load_n(&g_per_cpu[g_sec_cpu_id].reply_seq, __ATOMIC_ACQUIRE) == prev_seq) {
                return abi::kErrTimedOut;
            }
            val = g_per_cpu[g_sec_cpu_id].reply_val;
        }
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &val, sizeof(uint32_t))) {
            return abi::kErrPerm;
        }
        return static_cast<int32_t>(sizeof(uint32_t));
    }
    if (ServiceEndpoint* const server = service_of(fd)) {
        ServiceEndpoint& svc = *server;
        if ((sqe.flags & abi::kSqeFlagShm) == 0) {
            return abi::kErrInval;
        }
        const uint32_t shm_id = static_cast<uint32_t>(sqe.aux[0]);
        if (!validate_shm_range(shm_id, sqe.offset, sqe.len, nullptr, true)) {
            return abi::kErrInval;
        }
        svc.last_client_slot = process_idx();
        shm_grant(svc.owner_task_idx, shm_id);
        // Build SHM requests directly in the free slot. Clear the inline
        // payload as well, since a previous request may have used it.
        if (!svc.room()) {
            return wait_service_space(t, fd.service_idx, abi::OpCode::kRead, should_resched);
        }
        abi::IpcMsg& msg = svc.at(svc.tail);
        msg = {};
        msg.req_id = new_req_id();
        stamp_client(msg, t);
        msg.op = static_cast<uint32_t>(abi::OpCode::kRead);
        msg.len = sqe.len;
        msg.shm_id = shm_id;
        msg.shm_offset = static_cast<uint32_t>(sqe.offset);
        msg.file_offset = sqe.aux[1];
        msg.fid = fd.server_fid;
        msg.reserved = nonblock_flag(svc, fd, sqe);
        ++svc.tail;
        const auto submitted = trace(TraceEvent::Submit, t->id, msg.req_id, fd.service_idx, msg.op);
        wake_service_waiters(fd.service_idx, submitted);
        t->set_state(TaskState::kBlocked);
        t->blocked_svc_idx = -1;
        t->blocked_req_id = msg.req_id;
        t->blocked_req_owner = svc.owner_task_idx;
        t->blocked_needs_reply = true;
        await_reply(*t, !service_is_streaming(svc));
        t->pending_ipc_done = false;
        t->pending_ipc_op = static_cast<uint8_t>(abi::OpCode::kRead);
        *should_resched = true;
        return abi::kErrAgain;
    }
    return fd.kind == FdKind::kService ? no_service(fd) : abi::kErrNotImpl;
}

// Terminal servers distinguish their data descriptors from control files on the same endpoint.
int32_t handle_terminal(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->pending_ipc_done && t->pending_ipc_op == sqe.opcode) {
        t->pending_ipc_done = false;
        t->pending_ipc_op = 0;
        return t->pending_ipc_status;
    }
    const auto op = static_cast<abi::OpCode>(sqe.opcode);
    const bool probe = op == abi::OpCode::kIsatty;
    Task& m = process_of(t);
    if (!probe && sqe.op_flags == static_cast<uint32_t>(abi::TtyControl::kSetControlling))
        return controlling_tty(m, sqe.handle, m.ctty);
    if (!probe && sqe.op_flags == static_cast<uint32_t>(abi::TtyControl::kDetachControlling)) {
        ControllingTty tty{};
        const int32_t rc = controlling_tty(m, sqe.handle, tty);
        if (rc < 0) return rc;
        if (tty.service != m.ctty.service || tty.epoch != m.ctty.epoch ||
            tty.fid != m.ctty.fid || tty.generation != m.ctty.generation) return abi::kErrNotTty;
        m.ctty = {};
        return abi::kErrOk;
    }
    // Unbound standard descriptors of disk executables fall back to /dev/cons.
    if (!m.fds.open(sqe.handle)) {
        const bool implicit_console = probe && !(sqe.op_flags & abi::kIsattyPosix) && m.reserve_stdio && sqe.handle < 3;
        return implicit_console ? 1 : abi::kErrBadFd;
    }
    const FdEntry& fd = m.fds[sqe.handle];
    ServiceEndpoint* const server = service_of(fd);
    if (!server || !server->terminal) return probe ? 0 : abi::kErrNotTty;

    uint32_t bytes = 0;
    if (!probe) {
        switch (static_cast<abi::TtyControl>(sqe.op_flags)) {
            case abi::TtyControl::kGetAttributes:
            case abi::TtyControl::kSetAttributes:
            case abi::TtyControl::kSetAttributesFlush: bytes = sizeof(abi::TtyAttributes); break;
            case abi::TtyControl::kGetWindow:
            case abi::TtyControl::kSetWindow: bytes = sizeof(abi::TtyWindow); break;
            case abi::TtyControl::kSetForeground: {
                ControllingTty tty{};
                const int32_t rc = controlling_tty(m, sqe.handle, tty);
                if (rc < 0) return rc;
                if (tty.service != m.ctty.service || tty.epoch != m.ctty.epoch ||
                    tty.fid != m.ctty.fid || tty.generation != m.ctty.generation) return abi::kErrPerm;
                if (sqe.offset > UINT32_MAX) return abi::kErrInval;
                if (sqe.offset) {
                    Task* child = find_task_by_id(static_cast<uint32_t>(sqe.offset));
                    if (!child || child->is_thread || child->parent_tid != m.pid ||
                        child->state == TaskState::kUnused || child->state == TaskState::kExited) return abi::kErrPerm;
                }
                break;
            }
            case abi::TtyControl::kSetOwner:
                if (t->uid != 0) return abi::kErrPerm;
                bytes = sizeof(uint32_t);
                break;
            default: return abi::kErrNotTty;
        }
        const bool for_write = sqe.op_flags == static_cast<uint32_t>(abi::TtyControl::kGetAttributes) ||
                               sqe.op_flags == static_cast<uint32_t>(abi::TtyControl::kGetWindow);
        if (sqe.len != bytes || (bytes && (!(sqe.flags & abi::kSqeFlagShm) ||
            !validate_shm_range(static_cast<uint32_t>(sqe.aux[0]), sqe.offset, bytes, nullptr, for_write)))) return abi::kErrInval;
    }

    ServiceEndpoint& svc = *server;
    if (!svc.room()) return wait_service_space(t, fd.service_idx, op, should_resched);
    abi::IpcMsg& msg = svc.at(svc.tail);
    msg = {};
    msg.req_id = new_req_id();
    stamp_client(msg, t);
    msg.op = sqe.opcode;
    msg.fid = fd.server_fid;
    msg.file_offset = sqe.op_flags;
    if (!probe && sqe.op_flags == static_cast<uint32_t>(abi::TtyControl::kSetForeground)) {
        const uint32_t pid = static_cast<uint32_t>(sqe.offset);
        __builtin_memcpy(msg.data, &pid, sizeof(pid));
    }
    if (bytes) {
        msg.len = bytes;
        msg.shm_id = static_cast<uint32_t>(sqe.aux[0]);
        msg.shm_offset = static_cast<uint32_t>(sqe.offset);
        shm_grant(svc.owner_task_idx, msg.shm_id);
    }
    ++svc.tail;
    const auto submitted = trace(TraceEvent::Submit, t->id, msg.req_id, fd.service_idx, msg.op);
    wake_service_waiters(fd.service_idx, submitted);
    t->set_state(TaskState::kBlocked);
    t->blocked_svc_idx = -1;
    t->blocked_req_id = msg.req_id;
    t->blocked_req_owner = svc.owner_task_idx;
    t->blocked_needs_reply = true;
    await_reply(*t);
    t->pending_ipc_done = false;
    t->pending_ipc_op = sqe.opcode;
    *should_resched = true;
    return abi::kErrAgain;
}

int32_t handle_close(Task* t, const abi::Sqe& sqe) {
    if (!process_of(t).fds.open(sqe.handle)) {
        return abi::kErrBadFd;
    }
    close_entry(process_of(t), sqe.handle);
    process_of(t).fds.drop(sqe.handle);
    return abi::kErrOk;
}

void set_close_on_exec(FdEntry& fd, uint32_t open_flags) {
    fd.flags = (fd.flags & ~abi::kOpenCloseOnExec) | (open_flags & abi::kOpenCloseOnExec);
}

// What another program must not get, for kExec.
void close_marked(Task& t) {
    for (size_t i = t.fds.size(); i > 0; --i) {
        if (!t.fds.open(i - 1u) || (t.fds[i - 1u].flags & abi::kOpenCloseOnExec) == 0) continue;
        close_entry(t, i - 1u);
        t.fds.drop(i - 1u);
    }
}

int32_t handle_dup2(Task* t, const abi::Sqe& sqe) {
    const uint32_t oldfd = sqe.handle;
    if (!process_of(t).fds.open(oldfd)) return abi::kErrBadFd;
    if (oldfd == sqe.op_flags) return static_cast<int32_t>(oldfd);
    int32_t newfd = static_cast<int32_t>(sqe.op_flags);
    const bool lowest = sqe.op_flags == abi::kDupLowest;
    if (lowest && sqe.aux[0] >= g_fd_limit) return abi::kErrInval;
    if (!lowest && (newfd < 0 || static_cast<size_t>(newfd) >= g_fd_limit)) return abi::kErrBadFd;
    if (!lowest && !process_of(t).fds.reserve(static_cast<size_t>(newfd) + 1u)) return abi::kErrNoMem;
    if (!retain_open(process_of(t).fds[oldfd])) return abi::kErrNoMem;
    FdEntry src = process_of(t).fds[oldfd];
    set_close_on_exec(src, static_cast<uint32_t>(sqe.aux[1]));
    if (lowest) {
        const size_t from = static_cast<size_t>(sqe.aux[0]);
        newfd = process_of(t).fds.add(src, t->reserve_stdio && from < 3 ? 3 : from);
        if (newfd < 0) {
            (void)release_open(src);
            return newfd;
        }
    } else {
        if (process_of(t).fds.open(sqe.op_flags)) {
            abi::Sqe cl{};
            cl.handle = sqe.op_flags;
            handle_close(t, cl);
        }
        (void)process_of(t).fds.put(sqe.op_flags, src);
    }
    retain_pipe_fd(src);
    return newfd;
}

int32_t handle_file_status(Task* t, const abi::Sqe& sqe) {
    if (!process_of(t).fds.open(sqe.handle)) return abi::kErrBadFd;
    FdEntry& fd = process_of(t).fds[sqe.handle];
    if ((sqe.op_flags & abi::kStatusSet) != 0) {
        if ((sqe.op_flags & ~(abi::kStatusSet | abi::kStatusNonBlock)) != 0) return abi::kErrInval;
        const bool on = (sqe.op_flags & abi::kStatusNonBlock) != 0;
        OpenFile* f = is_pipe(fd) ? nullptr : open_file(fd);
        bool* set = is_pipe(fd) ? pipe_nonblock(fd) : f ? &f->nonblock : nullptr;
        if (!set) return abi::kErrNoMem;
        *set = on;
    } else if ((sqe.op_flags & abi::kStatusSetFd) != 0) {
        if ((sqe.op_flags & ~(abi::kStatusSetFd | abi::kOpenCloseOnExec)) != 0) return abi::kErrInval;
        set_close_on_exec(fd, sqe.op_flags);
    } else if (sqe.op_flags != abi::kStatusGet) {
        return abi::kErrInval;
    }
    constexpr uint32_t kOpenBits = abi::kOpenRead | abi::kOpenWrite | abi::kOpenAppend | abi::kOpenCloseOnExec;
    const bool server = fd.kind == FdKind::kService && !named_pipe(fd);
    return static_cast<int32_t>((fd.flags & kOpenBits) | (nonblocking(fd, abi::Sqe{}) ? abi::kStatusNonBlock : 0u) |
                                ((is_pipe(fd) || named_pipe(fd)) ? abi::kStatusPipe : 0u) | (server ? abi::kStatusServer : 0u) |
                                (is_terminal(fd) ? abi::kStatusTerminal : 0u));
}

// Files whose reads and writes end soon, so that others can wait for the position.
bool can_hold_position(const FdEntry& fd) {
    const ServiceEndpoint* svc = service_of(fd);
    return fd.kind == FdKind::kBootElf || (svc && svc->files);
}

int32_t handle_file_position(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    const bool set = sqe.op_flags == abi::kPositionSet;
    if (sqe.op_flags > abi::kPositionSet) return abi::kErrInval;
    FdTable& fds = process_of(t).fds;
    FdEntry* fd = fds.open(sqe.handle) ? &fds[sqe.handle] : nullptr;
    // Another thread may have closed the descriptor of a hold.
    if (t->held_file != 0 && (!set || !fd || fd->file != t->held_file)) {
        end_hold(*t);
        if (set) return abi::kErrBadFd;
    }
    if (!fd) return abi::kErrBadFd;
    if (is_pipe(*fd) || named_pipe(*fd) || is_terminal(*fd)) return abi::kErrInval;
    OpenFile* f = open_file(*fd);
    if (!f) return abi::kErrNoMem;
    if (f->holder != 0 && f->holder != t->slot + 1u) {
        t->wait_on(WaitOn::kPosition, fd->file);
        *should_resched = true;
        return abi::kErrAgain;
    }
    if (!set) {
        if (!copy_to_user(static_cast<hal::VirtAddr>(sqe.addr), &f->position, sizeof(f->position))) return abi::kErrPerm;
        if (sqe.op_flags == abi::kPositionHold && can_hold_position(*fd)) {
            f->holder = t->slot + 1u;
            t->held_file = fd->file;
        }
        return abi::kErrOk;
    }
    uint64_t position = 0;
    const bool got = copy_from_user(&position, static_cast<hal::VirtAddr>(sqe.addr), sizeof(position));
    if (got) f->position = position;
    // made again once its page is in, it keeps the hold: swap_repeat_call() ends it if not
    if (got || t->copy_miss == CopyMiss::kNone || t->copy_miss == CopyMiss::kLost) end_hold(*t);
    return got ? abi::kErrOk : abi::kErrPerm;
}

// Hands two new descriptors to the caller, or opens none.
int32_t open_fd_pair(Task* t, const abi::Sqe& sqe, FdEntry a, FdEntry b) {
    const hal::VirtAddr dst = static_cast<hal::VirtAddr>(sqe.addr);
    set_close_on_exec(a, sqe.op_flags);
    set_close_on_exec(b, sqe.op_flags);
    const size_t lowest = t->reserve_stdio ? 3 : 0;
    const int32_t first = process_of(t).fds.add(a, lowest);
    if (first < 0) return first;
    const int32_t pair[2] = {first, process_of(t).fds.add(b, lowest)};
    if (pair[1] >= 0 && copy_to_user(dst, pair, sizeof(pair))) return abi::kErrOk;
    if (pair[1] >= 0) process_of(t).fds.drop(static_cast<size_t>(pair[1]));
    process_of(t).fds.drop(static_cast<size_t>(first));
    return pair[1] < 0 ? pair[1] : abi::kErrPerm;
}

void close_task_fds(Task& t) {
    for (size_t i = 0; i < t.fds.size(); ++i) {
        close_entry(t, i);
        t.fds[i].kind = FdKind::kNone;
    }
    t.fds.release();
}

// Ends all threads but t, which runs on this CPU, and waits until no CPU runs them. The leader keeps its record.
// False when t itself was ended meanwhile.
bool stop_other_threads(Task& p, Task& t) {
    if (t.ending) return false; // an exec or exit of another thread came first and may wait for this one
    for_threads(p, [&](Task& th) {
        if (&th != &t) stop_thread(th);
    });
    if (&p != &t) {
        p.ending = true;
        forget_waits(p);
        p.set_state(TaskState::kTransition);
        interrupt_task(p);
    }
    const hal::CpuId me = current_cpu();
    const uint32_t left = t.is_thread ? 1u : 0u;
    for (uint32_t spin = 1; !t.ending && (p.threads != left || (&p != &t && p.running_on_cpu != -1)); ++spin) {
        kern_lock_release();
        service_pending_tlb_shootdown(me);
        service_cpu_reg_request(me);
        service_mailbox(me);
        kern::cpu_relax();
        kern_lock_acquire();
        if ((spin & 0x3FFu) != 0) continue;
        for_threads(p, interrupt_task);
        interrupt_task(p);
    }
    return !t.ending;
}

int32_t handle_sleep(Task* t, const abi::Sqe& sqe, bool* should_resched) {
    if (t->sleep_until == 0) {
        arm_sleep(*t, sqe, sqe.op_flags);
    }
    if (has_passed(t->sleep_until)) {
        t->sleep_until = 0;
        return abi::kErrOk;
    }
    note_sleep(*t);
    t->set_state(TaskState::kBlocked);
    *should_resched = true;
    return abi::kErrAgain;
}

} // namespace kern_int
