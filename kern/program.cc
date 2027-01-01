// Programs whose read-only pages come from their file when they are first used, shared by all that run the file
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"

namespace kern_int {

using kern::PageArray;
using kern::PageEntry;
using kern::PageUse;
using kern::Pmm;

namespace {

constexpr size_t kReadBytes = 64u * 1024u; // one request to the file server, aligned in the file
constexpr uint32_t kNoProgram = 0xFFFFFFFFu;

struct ProgramFile {
    uint32_t refs;  // processes that run it, and tasks that start it; 0 = free
    FdEntry fd;     // holds the file open, so that its server lets nobody write to it
    uint32_t inode; // with the service and its epoch: which file it is
    uint32_t size;
    bool on_demand; // else read in whole for one start: its server does not keep the file as it is
    bool failed;    // a page could not be read, or the server ended: nothing more comes
    PageArray pages; // pa 0: not read yet. The storage never moves, load_elf() reads it without g_kern_lock.
};

// The request a file server works on, by its service index
struct ProgramRead {
    uint32_t shm;     // of kReadBytes, kept until the server ends
    uint32_t req_id;  // 0 = none
    uint32_t program; // kNoProgram once its last process ended
    uint32_t first, got, want; // page, bytes
};

kern::Vec<ProgramFile> g_programs;
kern::Vec<ProgramRead> g_reads;
uint32_t g_reads_running = 0;

size_t page_count(uint32_t size) { return size ? (size - 1u) / Pmm::kPageSize + 1u : 0u; }

void wake_waiters(uint32_t svc_idx) {
    for_waiters(WaitOn::kFile, svc_idx, [](Task& t) {
        t.blocked_deadline = 0;
        t.set_state(TaskState::kRunnable);
        kick_idle_cpu_for(t.slot);
        return true;
    });
}

void free_program(uint32_t id) {
    ProgramFile& f = g_programs[id];
    for (ProgramRead& r : g_reads)
        if (r.req_id != 0 && r.program == id) r.program = kNoProgram; // the reply is still to come
    const ServiceEndpoint* const svc = service_of(f.fd);
    if (release_open(f.fd) && svc)
        (void)send_note(f.fd.service_idx, ServiceNote{abi::OpCode::kClose, 0, f.fd.server_fid, 0, 0, 0});
    f.pages.free_all_and_clear(g_pmm);
    f.fd = FdEntry{};
}

// Asks for the rest of the read of a service. False while its queue is full.
bool send_read(uint32_t svc_idx) {
    ProgramRead& r = g_reads[svc_idx];
    ServiceEndpoint& svc = g_services[svc_idx];
    if (!svc.room()) return false;
    abi::IpcMsg& msg = svc.at(svc.tail); // stamped: the kernel's own, client 0 without caps
    msg = abi::IpcMsg{};
    msg.req_id = new_req_id();
    msg.op = static_cast<uint32_t>(abi::OpCode::kRead);
    msg.fid = g_programs[r.program].fd.server_fid;
    msg.file_offset = static_cast<uint64_t>(r.first) * Pmm::kPageSize + r.got;
    msg.len = r.want - r.got;
    msg.shm_id = r.shm;
    msg.shm_offset = r.got;
    r.req_id = msg.req_id;
    ++svc.tail;
    wake_service_waiters(svc_idx);
    return true;
}

// The end of the file's last page: what an earlier read left in the shared buffer stays there.
void zero_rest(hal::PhysAddr pa, size_t from) {
    static constexpr uint8_t kZero[64]{};
    for (size_t n; from < Pmm::kPageSize; from += n) {
        n = sizeof(kZero) - from % sizeof(kZero);
        g_hal->phys_write(pa + from, kZero, n);
    }
}

// Takes what has been read into the pages of the program that are not there yet.
bool fill_pages(const ProgramRead& r) {
    ProgramFile& f = g_programs[r.program];
    const size_t page_sz = Pmm::kPageSize;
    bool code = false;
    bool complete = true;
    for (size_t at = 0; at < r.want; at += page_sz) {
        PageEntry& page = f.pages[r.first + at / page_sz];
        if (__atomic_load_n(&page.flags, __ATOMIC_ACQUIRE) != 0) continue;
        const hal::PhysAddr pa = g_pmm.alloc_page(PageUse::kUser);
        if (pa == 0) {
            complete = (at != 0);
            break; // who waits for the others goes on, and asks again for this one
        }
        phys_copy_page(pa, shm_page_pa(r.shm, at / page_sz), static_cast<uint32_t>(page_sz));
        if (r.want - at < page_sz) zero_rest(pa, r.want - at);
        if (g_hal->icache_sync) g_hal->icache_sync(pa, page_sz), code = true;
        page.pa = pa;
        __atomic_store_n(&page.flags, uint8_t{1}, __ATOMIC_RELEASE);
    }
    if (code) icache_sync_other_cpus();
    return complete;
}

bool begin_read(uint32_t svc_idx, uint32_t id, uint32_t page) {
    while (g_reads.size() <= svc_idx)
        if (!g_reads.push_back(ProgramRead{0, 0, kNoProgram, 0, 0, 0})) return false;
    ProgramRead& r = g_reads[svc_idx];
    if (r.shm == 0) {
        SlotList allow;
        (void)allow.add(g_services[svc_idx].owner_task_idx);
        r.shm = shm_alloc(kReadBytes / Pmm::kPageSize, 0, allow);
        if (r.shm == 0) return false;
    }
    const uint32_t size = g_programs[id].size;
    r.program = id;
    r.first = page - page % static_cast<uint32_t>(kReadBytes / Pmm::kPageSize);
    r.got = 0;
    const uint32_t left = size - r.first * static_cast<uint32_t>(Pmm::kPageSize);
    r.want = left < kReadBytes ? left : static_cast<uint32_t>(kReadBytes);
    if (!send_read(svc_idx)) return false;
    ++g_reads_running;
    return true;
}

} // namespace

static uint32_t inode_of(const FdEntry& fd) { return fd.file != 0 ? g_open_files[fd.file].inode : 0u; }

static bool is_file(const ProgramFile& f, const FdEntry& fd, uint32_t size) {
    return fd.kind == FdKind::kService && f.size == size && f.fd.service_idx == fd.service_idx && f.fd.epoch == fd.epoch &&
           (f.on_demand ? f.inode == inode_of(fd) : f.fd.server_fid == fd.server_fid);
}

// The program behind a descriptor, one reference for the caller
static int32_t program_open(const FdEntry& fd, uint32_t size, uint32_t* id) {
    const ServiceEndpoint* const svc = fd.kind == FdKind::kService ? service_of(fd) : nullptr;
    if (!svc || !svc->files || size < 52u || size > 0xFFFFF000u) return abi::kErrInval;
    const uint32_t inode = inode_of(fd);
    const bool on_demand = svc->exec && (fd.flags & abi::kOpenExec) != 0 && inode != 0 && !g_hal->flat_memory && g_hal->aspace_query_page;
    size_t free = g_programs.size();
    for (size_t i = 0; i < g_programs.size(); ++i) {
        ProgramFile& f = g_programs[i];
        if (f.refs == 0) {
            free = i;
        } else if (on_demand && f.on_demand && !f.failed && is_file(f, fd, size)) {
            ++f.refs;
            *id = static_cast<uint32_t>(i);
            return abi::kErrOk;
        }
    }
    ProgramFile f{1, fd, inode, size, on_demand, false, {}};
    f.pages.init();
    const size_t n = page_count(size);
    if (!g_pmm.can_spare(n * sizeof(PageEntry) / Pmm::kPageSize + 1u) || !f.pages.reserve(g_pmm, n)) return abi::kErrNoMem;
    for (size_t i = 0; i < n; ++i) f.pages.push(g_pmm, 0, 0, 0);
    if ((free == g_programs.size() && !g_programs.push_back(ProgramFile{})) || !retain_open(f.fd)) {
        f.pages.clear(g_pmm);
        return abi::kErrNoMem;
    }
    set_close_on_exec(f.fd, 0);
    g_programs[free] = f;
    *id = static_cast<uint32_t>(free);
    return abi::kErrOk;
}

void program_retain(uint32_t id) { ++g_programs[id].refs; }

void program_release(uint32_t id) {
    if (--g_programs[id].refs == 0) free_program(id);
}

// Page number `page` of the file, 0 if it has to be read first
hal::PhysAddr program_page(uint32_t id, size_t page) {
    const PageArray& pages = g_programs[id].pages;
    return page < pages.size() && __atomic_load_n(&pages[page].flags, __ATOMIC_ACQUIRE) ? pages[page].pa : 0;
}

// For kSpawn and kExec with kSpawnElfFile: the file of the program once all that is loaded at the start has been read.
// Until then the call fails with copy_miss set and is made again; it goes on where it was (start_part, start_page).
int32_t program_begin(Task* t, const abi::Sqe& sqe, bool may_wait_later, kern::ElfFile* file) {
    const uint64_t at = sqe.addr;
    Task& p = process_of(t);
    if (!p.fds.open(at)) return abi::kErrBadFd;
    const FdEntry& fd = p.fds[static_cast<size_t>(at)];
    if (fd.kind == FdKind::kBootElf) { // in the boot image, in one piece
        const hal::BootModule& m = g_boot->modules[fd.server_fid];
        *file = kern::ElfFile(m.data, m.size);
        return abi::kErrOk;
    }
    if (t->program_start != 0 && !is_file(g_programs[t->program_start - 1u], fd, sqe.len)) program_end_start(t);
    uint32_t id = t->program_start - 1u;
    if (t->program_start == 0) {
        const int32_t rc = program_open(fd, sqe.len, &id);
        if (rc != abi::kErrOk) return rc;
        t->program_start = id + 1u;
    }
    const ProgramFile& f = g_programs[id];
    if (f.failed) return abi::kErrIo;
    *file = kern::ElfFile(f.pages, f.size, f.on_demand && may_wait_later ? id + 1u : 0u);
    uint64_t off = 0, len = 0;
    for (; kern::elf_start_part(*file, t->start_part, &off, &len); ++t->start_part, t->start_page = 0) {
        const uint64_t first = off / Pmm::kPageSize, n = len == 0 ? 0 : (off + len - 1u) / Pmm::kPageSize - first + 1u;
        for (; t->start_page < n && first + t->start_page < f.pages.size(); ++t->start_page) {
            const size_t page = static_cast<size_t>(first + t->start_page);
            if (f.pages[page].pa != 0) continue;
            if (!g_pmm.can_spare(kReadBytes / Pmm::kPageSize)) return abi::kErrNoMem;
            t->file_wait = id + 1u;
            t->file_wait_page = static_cast<uint32_t>(page);
            t->copy_miss = CopyMiss::kFilePage;
            return abi::kErrIo;
        }
    }
    return abi::kErrOk;
}

// The call has ended, or the task: the program stays as long as a process runs it.
void program_end_start(Task* t) {
    if (t->program_start != 0) program_release(t->program_start - 1u);
    t->program_start = t->start_part = t->start_page = 0;
}

// Blocks t until the page it misses (file_wait, file_wait_page) may be there; it then tries again. False if it never
// comes. Waits hold g_kern_lock only, as those for swap.
bool program_wait(Task* t) {
    const uint32_t id = t->file_wait - 1u;
    if (t->file_wait == 0 || id >= g_programs.size() || g_programs[id].refs == 0) return false;
    ProgramFile& f = g_programs[id];
    if (!service_of(f.fd)) f.failed = true;
    if (f.failed) return false;
    if (f.pages[t->file_wait_page].pa != 0) return true; // read meanwhile
    const uint32_t svc_idx = f.fd.service_idx;
    const bool busy = svc_idx < g_reads.size() && g_reads[svc_idx].req_id != 0;
    const bool asked = busy || begin_read(svc_idx, id, t->file_wait_page);
    t->wait_on(WaitOn::kFile, svc_idx);
    if (!asked) { // no room in the queue, or no memory: looks again in 10 ms
        t->blocked_deadline = g_hal->timer_now() + g_boot->timer_freq_hz / 100u;
        note_task_deadline(*t, t->blocked_deadline);
    }
    return true;
}

bool program_handle_reply(uint32_t req_id, int32_t status, uint32_t caller_owner) {
    if (g_reads_running == 0) return false;
    for (uint32_t i = 0; i < g_reads.size(); ++i) {
        ProgramRead& r = g_reads[i];
        if (r.req_id != req_id) continue;
        if (caller_owner != kReqOwnerAny && caller_owner != g_services[i].owner_task_idx) return false;
        r.req_id = 0;
        if (r.program != kNoProgram) {
            if (status <= 0 || static_cast<uint32_t>(status) > r.want - r.got) {
                g_programs[r.program].failed = true;
            } else {
                r.got += static_cast<uint32_t>(status);
                if (r.got < r.want && send_read(i)) return true;
                if (r.got == r.want) (void)fill_pages(r);
            }
        }
        --g_reads_running;
        wake_waiters(i);
        return true;
    }
    return false;
}

// What runs from files of this service keeps the pages it has; the next missing one ends it.
void program_on_service_close(uint32_t svc_idx) {
    for (ProgramFile& f : g_programs)
        if (f.refs != 0 && f.fd.service_idx == svc_idx) f.failed = true;
    if (svc_idx >= g_reads.size()) return;
    ProgramRead& r = g_reads[svc_idx];
    if (r.req_id != 0) --g_reads_running;
    if (r.shm != 0) shm_unref(r.shm, 1);
    r = ProgramRead{0, 0, kNoProgram, 0, 0, 0};
    wake_waiters(svc_idx);
}

bool program_deadline_over(Task& t) {
    if (t.wait_kind != WaitOn::kFile) return false;
    t.blocked_deadline = 0;
    t.set_state(TaskState::kRunnable);
    return true;
}

} // namespace kern_int
