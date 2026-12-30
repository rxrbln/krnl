// vrtl: directories of the host by FUSE messages (virtio-fs)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_fs.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace abi;

namespace {

static_assert(Share::kRoot == kFuseRoot);

constexpr uint32_t kFuseSetupMapping = 48u;
constexpr uint32_t kFuseRemoveMapping = 49u;
constexpr uint64_t kFuseSetupMappingWrite = 1ull << 0;
constexpr uint64_t kFuseSetupMappingRead = 1ull << 1;

struct FuseSetupMappingIn {
    uint64_t fh;
    uint64_t foffset;
    uint64_t len;
    uint64_t flags;
    uint64_t moffset;
};
struct FuseRemoveMappingIn {
    uint32_t count;
};
struct FuseRemoveMappingOne {
    uint64_t moffset;
    uint64_t len;
};
static_assert(sizeof(FuseSetupMappingIn) == 40u && sizeof(FuseRemoveMappingIn) == 4u && sizeof(FuseRemoveMappingOne) == 16u);

FuseAttr attributes_of(const struct stat& st) {
    FuseAttr a{};
    a.ino = st.st_ino, a.size = st.st_size, a.blocks = st.st_blocks;
    a.atime = static_cast<uint64_t>(st.st_atime), a.mtime = static_cast<uint64_t>(st.st_mtime), a.ctime = static_cast<uint64_t>(st.st_ctime);
    a.atimensec = static_cast<uint32_t>(st.st_atim.tv_nsec), a.mtimensec = static_cast<uint32_t>(st.st_mtim.tv_nsec), a.ctimensec = static_cast<uint32_t>(st.st_ctim.tv_nsec);
    a.mode = st.st_mode, a.nlink = st.st_nlink ? st.st_nlink : 1u, a.uid = st.st_uid, a.gid = st.st_gid;
    a.blksize = st.st_blksize ? st.st_blksize : 4096u;
    return a;
}

// The names behind the arguments end with a zero byte each.
bool names(const Chain& chain, size_t at, std::string* to, size_t count) {
    constexpr size_t kMaxNames = 2u * (kPathMax + 1u);
    const size_t avail = chain.readable() > at ? chain.readable() - at : 0;
    if (avail > kMaxNames) return false;
    char stack_buf[512];
    std::string heap_buf;
    const char* buf = stack_buf;
    if (avail <= sizeof(stack_buf)) {
        chain.read(at, stack_buf, avail);
    } else {
        heap_buf.resize(avail);
        chain.read(at, heap_buf.data(), avail);
        buf = heap_buf.data();
    }
    const std::string_view all(buf, avail);
    for (size_t from = 0; count--; ++to) {
        const size_t end = all.find('\0', from);
        if (end == all.npos) return false;
        to->assign(buf + from, end - from);
        from = end + 1;
    }
    return true;
}

} // namespace

VirtioFs* VirtioFs::open(Vm& vm, const ShareSpec& spec, uint32_t queues) {
    if (spec.tag.size() > hw::kVirtioFsTagBytes) {
        fprintf(stderr, "vrtl: the name %s is too long for a shared directory\n", spec.tag.c_str());
        return nullptr;
    }
    if (queues < 1u) queues = 1u;
    if (queues > kMaxQueues) queues = kMaxQueues;
    Share* share = Share::open(spec);
    return share ? new VirtioFs(vm, share, spec, queues) : nullptr;
}

VirtioFs::VirtioFs(Vm& vm, Share* share, const ShareSpec& spec, uint32_t queues)
    : VirtioWorkers(vm, {hw::kVirtioPciVendor, hw::kVirtioPciModern + hw::kVirtioIdFs, hw::kVirtioIdFs, 0x01, 0x80, 1}, 0, 1u + queues, queues * 2u < 4u ? 4u : queues * 2u),
      _share(share), _valid(spec.unchanging ? 86400 : 1), _open_flags(spec.unchanging ? kFuseOpenKeepCache | kFuseOpenCacheDir | kFuseOpenNoFlush : 0) {
    memcpy(_config.tag, spec.tag.data(), spec.tag.size());
    _config.request_queues = queues;
    if constexpr (sizeof(void*) == 8u) {
        if (!_vm.software() && (_vm.caps().caps & abi::kVmCapNestedPaging) != 0u) {
            (void)add_shm_region(0u, kDaxBytes);
        }
    }
}

VirtioFs::~VirtioFs() {
    stop();
    clear_dax();
}

FuseEntryOut VirtioFs::entry_of(Share::Id id, const struct stat& st) const { return {id, 0, _valid, _valid, 0, 0, attributes_of(st)}; }

ShareFilePtr VirtioFs::file(uint64_t handle) {
    Guard guard(_mutex);
    const auto it = _files.find(handle);
    return it == _files.end() ? nullptr : it->second;
}

int16_t VirtioFs::alloc_cache_slot() {
    for (size_t w = 0; w < kFdMaskWords; ++w) {
        const uint64_t free_bits = ~_fd_used_mask[w];
        if (free_bits) {
            const unsigned bit = static_cast<unsigned>(__builtin_ctzll(free_bits));
            const size_t idx = w * 64u + bit;
            if (idx < kFdCacheSize) {
                _fd_used_mask[w] |= uint64_t{1} << bit;
                return static_cast<int16_t>(idx);
            }
        }
    }
    return -1;
}

void VirtioFs::unlink_cache(int16_t idx) {
    CachedFd& e = _fd_cache[idx];
    if (e.prev >= 0) _fd_cache[e.prev].next = e.next;
    else _fd_head = e.next;
    if (e.next >= 0) _fd_cache[e.next].prev = e.prev;
    else _fd_tail = e.prev;
    e.prev = e.next = -1;
}

void VirtioFs::push_front_cache(int16_t idx) {
    CachedFd& e = _fd_cache[idx];
    e.prev = -1, e.next = _fd_head;
    if (_fd_head >= 0) _fd_cache[_fd_head].prev = idx;
    else _fd_tail = idx;
    _fd_head = idx;
}

ShareFilePtr VirtioFs::open_cached(Share::Id id, int& error) {
    uint64_t gen = 0, share_gen = 0;
    {
        Guard guard(_mutex);
        if (const auto it = _fd_cache_map.find(id); it != _fd_cache_map.end()) {
            const int16_t idx = it->second;
            if (idx != _fd_head) unlink_cache(idx), push_front_cache(idx);
            return _fd_cache[idx].file;
        }
        gen = _cache_gen;
        share_gen = _share->generation();
    }
    ShareFilePtr f;
    error = _share->open(id, O_RDONLY, f);
    if (error || !f || f->fd < 0) return f;
    ShareFilePtr evicted;
    {
        Guard guard(_mutex);
        if (_cache_gen == gen && _share->generation() == share_gen && _fd_cache_map.find(id) == _fd_cache_map.end()) {
            int16_t idx = -1;
            if (_fd_cache_map.size() >= kFdCacheSize) {
                idx = _fd_tail;
                evicted = std::move(_fd_cache[idx].file);
                _fd_cache_map.erase(_fd_cache[idx].id);
                unlink_cache(idx);
            } else {
                idx = alloc_cache_slot();
            }
            if (idx >= 0) {
                _fd_cache[idx].id = id;
                _fd_cache[idx].file = f;
                push_front_cache(idx);
                _fd_cache_map[id] = idx;
            }
        }
    }
    return f;
}

void VirtioFs::evict_cache(Share::Id id) {
    ShareFilePtr evicted;
    Guard guard(_mutex);
    ++_cache_gen;
    const auto it = _fd_cache_map.find(id);
    if (it == _fd_cache_map.end()) return;
    const int16_t idx = it->second;
    evicted = std::move(_fd_cache[idx].file);
    unlink_cache(idx);
    const size_t u = static_cast<size_t>(idx);
    _fd_used_mask[u / 64u] &= ~(uint64_t{1} << (u % 64u));
    _fd_cache_map.erase(it);
}

uint64_t VirtioFs::add(ShareFilePtr file, int& error) {
    Guard guard(_mutex);
    if (_files.size() >= kMaxFiles) {
        error = EMFILE;
        return 0;
    }
    const size_t dir_n = file && file->fd < 0 ? file->entries.size() : 0u;
    if (dir_n > kMaxTotalDirEntries - _dir_entries) {
        error = ENOMEM;
        return 0;
    }
    if (!_next) _next = 1;
    while (_files.find(_next) != _files.end()) {
        if (!++_next) _next = 1;
    }
    _dir_entries += dir_n;
    _files.emplace(_next, std::move(file));
    error = 0;
    return _next++;
}

void VirtioFs::release(uint64_t handle) {
    ShareFilePtr last; // closed without the lock
    Guard guard(_mutex);
    if (const auto it = _files.find(handle); it != _files.end()) {
        last = std::move(it->second);
        const size_t dir_n = last && last->fd < 0 ? last->entries.size() : 0u;
        _dir_entries = _dir_entries >= dir_n ? _dir_entries - dir_n : 0u;
        _files.erase(it);
    }
}

void VirtioFs::clear_dax() {
    Guard guard(_dax_mutex);
    if (_dax_has_maps && _dax_mapped_gpa && shm_size()) {
        (void)_vm.unmap(_dax_mapped_gpa, shm_size());
    }
    _dax_has_maps = false;
    _dax_mapped_gpa = 0;
    if (_dax_mem.host) {
        if (!_dax_ring_ready) {
            usr::ring_init(_dax_ring);
            _dax_ring_ready = true;
        }
        _vm.give_back(_dax_ring, _dax_mem.host, _dax_mem.bytes);
    }
}

void VirtioFs::bar_mapped(uint64_t mem_base, uint32_t port_base, uint64_t shm_base) {
    VirtioWorkers::bar_mapped(mem_base, port_base, shm_base);
    bool need_clear = false;
    {
        Guard guard(_dax_mutex);
        need_clear = _dax_has_maps && shm_base != _dax_mapped_gpa;
    }
    if (need_clear) clear_dax();
}

int VirtioFs::setup_mapping(const FuseInHeader& h, const Chain& chain) {
    const uint64_t dax_gpa = shm_bar();
    const uint64_t dax_len = shm_size();
    if (!dax_gpa || !dax_len) return ENOSYS;
    FuseSetupMappingIn in{};
    if (!chain.get(sizeof(FuseInHeader), in)) return EINVAL;
    if (in.flags & ~(kFuseSetupMappingRead | kFuseSetupMappingWrite)) return EINVAL;
    if (in.flags & kFuseSetupMappingWrite) return EOPNOTSUPP;
    if (in.len == 0u || (in.foffset & (kPage - 1u)) != 0u || (in.moffset & (kPage - 1u)) != 0u || (in.len & (kPage - 1u)) != 0u) return EINVAL;
    if (in.moffset >= dax_len || in.len > dax_len - in.moffset) return EINVAL;
    if (in.foffset > static_cast<uint64_t>(INT64_MAX) || in.len > static_cast<uint64_t>(INT64_MAX) - in.foffset) return EINVAL;
    if (static_cast<uint64_t>(static_cast<off_t>(in.foffset + in.len)) != in.foffset + in.len) return EINVAL;

    ShareFilePtr f = file(in.fh);
    if (!f && __atomic_load_n(&_no_open, __ATOMIC_ACQUIRE)) {
        int error = 0;
        f = open_cached(h.nodeid, error);
        if (error) return error;
    }
    if (!f || f->fd < 0) return EBADF;

    Guard guard(_dax_mutex);
    if (!_dax_mem.host && !_vm.create_memory(dax_len, _dax_mem)) return ENOMEM;
    uint8_t* const dst = _dax_mem.host + static_cast<size_t>(in.moffset);
    size_t done = 0;
    const size_t total = static_cast<size_t>(in.len);
    while (done < total) {
        const ssize_t r = pread(f->fd, dst + done, total - done, static_cast<off_t>(in.foffset + done));
        if (r < 0) {
            if (errno == EINTR) continue;
            return errno ? errno : EIO;
        }
        if (r == 0) {
            memset(dst + done, 0, total - done);
            break;
        }
        done += static_cast<size_t>(r);
    }
    if (!_vm.show(dax_gpa + in.moffset, in.len, _dax_mem, in.moffset, false)) return EIO;
    _dax_mapped_gpa = dax_gpa;
    _dax_has_maps = true;
    return 0;
}

int VirtioFs::remove_mapping(const Chain& chain) {
    const uint64_t dax_gpa = shm_bar();
    const uint64_t dax_len = shm_size();
    if (!dax_gpa || !dax_len) return ENOSYS;
    FuseRemoveMappingIn in{};
    size_t at = sizeof(FuseInHeader);
    if (!chain.get(at, in)) return EINVAL;
    at += sizeof(in);
    constexpr uint32_t kMaxRemove = 1024u;
    const uint32_t count = in.count < kMaxRemove ? in.count : kMaxRemove;
    Guard guard(_dax_mutex);
    if (!_dax_has_maps || !_dax_mapped_gpa || _dax_mapped_gpa != dax_gpa) return 0;
    if (_dax_mem.host && !_dax_ring_ready) {
        usr::ring_init(_dax_ring);
        _dax_ring_ready = true;
    }
    for (uint32_t i = 0; i < count; ++i, at += sizeof(FuseRemoveMappingOne)) {
        FuseRemoveMappingOne one{};
        if (!chain.get(at, one)) return EINVAL;
        if (one.len == 0u || (one.moffset & (kPage - 1u)) != 0u || (one.len & (kPage - 1u)) != 0u) continue;
        if (one.moffset >= dax_len || one.len > dax_len - one.moffset) continue;
        (void)_vm.unmap(_dax_mapped_gpa + one.moffset, one.len);
        if (_dax_mem.host) _vm.give_back(_dax_ring, _dax_mem.host + static_cast<size_t>(one.moffset), one.len);
    }
    return 0;
}

void VirtioFs::reset() {
    VirtioWorkers::reset();
    clear_dax();
    __atomic_store_n(&_no_open, false, __ATOMIC_RELEASE);
    std::unordered_map<uint64_t, ShareFilePtr> all;
    std::vector<ShareFilePtr> cached;
    {
        Guard guard(_mutex);
        all.swap(_files);
        _dir_entries = 0;
        for (CachedFd& e : _fd_cache) {
            if (e.file) cached.push_back(std::move(e.file));
            e.id = 0, e.prev = e.next = -1;
        }
        _fd_cache_map.clear();
        memset(_fd_used_mask, 0, sizeof(_fd_used_mask));
        _fd_head = _fd_tail = -1;
        ++_cache_gen;
    }
    _share->reset();
}

size_t VirtioFs::request(uint32_t, Chain& chain) {
    FuseInHeader h{};
    if (!chain.get(0, h)) return 0;
    if (h.opcode == kFuseForget || h.opcode == kFuseBatchForget) return forget(h, chain), 0;
    if (chain.writable() < sizeof(FuseOutHeader)) return 0;
    size_t written = 0;
    const int error = carry_out(h, chain, written);
    const FuseOutHeader out{static_cast<uint32_t>(sizeof(FuseOutHeader) + (error ? 0 : written)), -error, h.unique};
    chain.put(0, out);
    return out.len;
}

void VirtioFs::forget(const FuseInHeader& h, const Chain& chain) {
    size_t at = sizeof(h);
    if (h.opcode == kFuseForget) {
        FuseForgetIn in{};
        if (chain.get(at, in)) {
            evict_cache(h.nodeid);
            _share->forget(h.nodeid, in.nlookup);
        }
        return;
    }
    FuseBatchForgetIn in{};
    FuseForgetOne one{};
    if (!chain.get(at, in)) return;
    at += sizeof(in);
    constexpr uint32_t kMaxBatchForget = 4096u;
    const uint32_t count = in.count < kMaxBatchForget ? in.count : kMaxBatchForget;
    for (uint32_t i = 0; i < count && chain.get(at, one); ++i, at += sizeof(one)) {
        evict_cache(one.nodeid);
        _share->forget(one.nodeid, one.nlookup);
    }
}

int VirtioFs::change(const FuseInHeader& h, const Chain& chain, FuseAttrOut& out) {
    static_assert(kFuseSetMode == Share::kMode && kFuseSetUid == Share::kUid && kFuseSetGid == Share::kGid && kFuseSetSize == Share::kSize && kFuseSetAtime == Share::kAtime && kFuseSetMtime == Share::kMtime);
    FuseSetattrIn in{};
    if (!chain.get(sizeof(h), in)) return EINVAL;
    const uint64_t now = static_cast<uint64_t>(time(nullptr));
    const Share::Change c{in.valid & (kFuseSetMode | kFuseSetUid | kFuseSetGid | kFuseSetSize | kFuseSetAtime | kFuseSetMtime), in.mode, in.uid, in.gid, in.size,
                    in.valid & kFuseSetAtimeNow ? now : in.atime, in.valid & kFuseSetMtimeNow ? now : in.mtime};
    struct stat st{};
    const ShareFilePtr f = in.valid & kFuseSetFh ? file(in.fh) : nullptr;
    if (const int error = _share->change(h.nodeid, c, f.get())) return error;
    if (const int error = _share->attributes(h.nodeid, st)) return error;
    out = {_valid, 0, 0, attributes_of(st)};
    return 0;
}

int VirtioFs::read_directory(uint64_t node, const FuseReadIn& in, bool plus, Chain& chain, size_t& written) {
    const ShareFilePtr f = file(in.fh);
    if (!f || f->fd >= 0) return EBADF;
    const size_t room = chain.writable() - sizeof(FuseOutHeader), limit = in.size < room ? in.size : room;
    constexpr char kPadding[8]{};
    for (uint64_t i = in.offset; i < f->entries.size(); ++i) {
        const ShareEntry& e = f->entries[i];
        const size_t size = (sizeof(FuseDirent) + e.name.size() + 7u) & ~size_t{7}, all = size + (plus ? sizeof(FuseEntryOut) : 0u);
        if (written + all > limit) break;
        size_t at = sizeof(FuseOutHeader) + written;
        uint32_t inode = e.inode;
        uint8_t dtype = e.type();
        if (plus) {
            FuseEntryOut entry{}; // node 0: the guest looks it up when it needs it
            struct stat st{};
            Share::Id id = 0;
            if (e.name != "." && e.name != ".." && _share->lookup(node, e.name, id, st) == 0) {
                entry = entry_of(id, st);
                inode = st.st_ino;
                dtype = static_cast<uint8_t>((st.st_mode & S_IFMT) >> 12);
            }
            chain.put(at, entry);
            at += sizeof(entry);
        } else if (!inode && e.name != "." && e.name != "..") {
            ShareEntry tmp = e;
            if (_share->stat_entry(node, tmp) == 0) {
                inode = tmp.inode;
                dtype = tmp.type();
            }
        }
        chain.put(at, FuseDirent{inode, i + 1u, static_cast<uint32_t>(e.name.size()), dtype});
        at += sizeof(FuseDirent);
        chain.write(at, e.name.data(), e.name.size());
        chain.write(at + e.name.size(), kPadding, size - sizeof(FuseDirent) - e.name.size());
        written += all;
    }
    return 0;
}

int VirtioFs::carry_out(const FuseInHeader& h, Chain& chain, size_t& written) {
    constexpr size_t kIn = sizeof(FuseInHeader);
    auto answer = [&](const auto& v) {
        if (!chain.put(sizeof(FuseOutHeader) + written, v)) return EIO;
        written += sizeof(v);
        return 0;
    };
    struct stat st{};
    Share::Id id = 0;
    std::string name[2];
    const Share::Owner owner{h.uid, h.gid};
    auto entry = [&](int error) {
        if (error) return error;
        const int err = answer(entry_of(id, st));
        if (err) _share->forget(id);
        return err;
    };
    switch (h.opcode) {
    case kFuseInit: {
        FuseInitIn in{};
        if (!chain.get(kIn, in) || in.major < kFuseMajor) return EIO;
        FuseInitOut out{};
        out.major = kFuseMajor, out.minor = kFuseMinor;
        if (in.major == kFuseMajor) { // else it asks again
            out.max_readahead = in.max_readahead;
            out.flags = in.flags & (kFuseAsyncRead | kFuseAtomicOTrunc | kFuseBigWrites | kFuseDoReaddirplus | kFuseReaddirplusAuto | kFuseParallelDirops | kFuseMaxPages | (_open_flags ? kFuseCacheSymlinks : 0u));
            __atomic_store_n(&_no_open, _open_flags && (in.flags & kFuseNoOpenSupport), __ATOMIC_RELEASE);
            out.max_background = 64, out.congestion_threshold = 48;
            out.max_write = (in.flags & kFuseMaxPages ? kMaxPages : 32u) * kPage;
            out.time_gran = 1'000'000'000;
            out.max_pages = kMaxPages;
            if (shm_bar() != 0u) out.map_alignment = 12u;
        }
        return answer(out);
    }
    case kFuseDestroy: return 0;
    case kFuseLookup: {
        if (!names(chain, kIn, name, 1)) return EINVAL;
        if (chain.writable() < sizeof(FuseOutHeader) + sizeof(FuseEntryOut)) return EIO;
        const int error = _share->lookup(h.nodeid, name[0], id, st);
        if (error != ENOENT || !_open_flags) return entry(error);
        FuseEntryOut none{}; // node 0: the guest keeps in mind that there is no such file
        none.entry_valid = _valid;
        return answer(none);
    }
    case kFuseGetattr: {
        const int error = _share->attributes(h.nodeid, st);
        return error ? error : answer(FuseAttrOut{_valid, 0, 0, attributes_of(st)});
    }
    case kFuseSetattr: {
        FuseAttrOut out{};
        const int error = change(h, chain, out);
        return error ? error : answer(out);
    }
    case kFuseReadlink: {
        if (const int error = _share->read_link(h.nodeid, name[0])) return error;
        written = chain.write(sizeof(FuseOutHeader), name[0].data(), name[0].size());
        return 0;
    }
    case kFuseSymlink:
        if (chain.writable() < sizeof(FuseOutHeader) + sizeof(FuseEntryOut)) return EIO;
        return names(chain, kIn, name, 2) ? entry(_share->make_link(h.nodeid, name[0], name[1], id, st)) : EINVAL;
    case kFuseMkdir: {
        FuseMkdirIn in{};
        if (!chain.get(kIn, in) || !names(chain, kIn + sizeof(in), name, 1)) return EINVAL;
        if (chain.writable() < sizeof(FuseOutHeader) + sizeof(FuseEntryOut)) return EIO;
        return entry(_share->make_directory(h.nodeid, name[0], in.mode, owner, id, st));
    }
    case kFuseMknod: {
        FuseMknodIn in{};
        ShareFilePtr f;
        if (!chain.get(kIn, in) || !names(chain, kIn + sizeof(in), name, 1)) return EINVAL;
        if (chain.writable() < sizeof(FuseOutHeader) + sizeof(FuseEntryOut)) return EIO;
        if (S_ISREG(in.mode)) return entry(_share->create(h.nodeid, name[0], O_WRONLY | O_EXCL, in.mode, owner, id, st, f));
        if ((in.mode & 0170000u) == 0010000u || (in.mode & 0170000u) == 0140000u) return entry(_share->make_node(h.nodeid, name[0], in.mode, id, st));
        return EPERM;
    }
    case kFuseCreate: {
        FuseCreateIn in{};
        ShareFilePtr f;
        if (!chain.get(kIn, in) || !names(chain, kIn + sizeof(in), name, 1)) return EINVAL;
        if (chain.writable() < sizeof(FuseOutHeader) + sizeof(FuseEntryOut) + sizeof(FuseOpenOut)) return EIO;
        if (const int error = _share->create(h.nodeid, name[0], share_open_flags(in.flags), in.mode, owner, id, st, f)) return error;
        int add_err = 0;
        const uint64_t handle = add(std::move(f), add_err);
        if (!handle) {
            _share->forget(id);
            return add_err;
        }
        const int error = entry(0);
        if (error) {
            release(handle);
            return error;
        }
        if (const int oerr = answer(FuseOpenOut{handle, 0, 0})) {
            release(handle);
            _share->forget(id);
            return oerr;
        }
        return 0;
    }
    case kFuseUnlink:
    case kFuseRmdir: {
        if (!names(chain, kIn, name, 1)) return EINVAL;
        Share::Id removed = 0;
        const int error = _share->remove(h.nodeid, name[0], h.opcode == kFuseRmdir, &removed);
        if (!error && removed) evict_cache(removed);
        return error;
    }
    case kFuseRename:
    case kFuseRename2: {
        FuseRename2In in{};
        const size_t size = h.opcode == kFuseRename ? sizeof(FuseRenameIn) : sizeof(in);
        if (chain.read(kIn, &in, size) != size || !names(chain, kIn + size, name, 2) || in.flags & ~kFuseRenameNoReplace) return EINVAL;
        Share::Id replaced = 0, abandoned = 0;
        const int error = _share->rename(h.nodeid, name[0], in.newdir, name[1], !(in.flags & kFuseRenameNoReplace), &replaced, &abandoned);
        if (!error) {
            if (replaced) evict_cache(replaced);
            if (abandoned) evict_cache(abandoned);
        }
        return error;
    }
    case kFuseOpen:
    case kFuseOpendir: {
        FuseOpenIn in{};
        if (!chain.get(kIn, in)) return EINVAL;
        if (__atomic_load_n(&_no_open, __ATOMIC_ACQUIRE) && h.opcode == kFuseOpen) return ENOSYS; // for all files from now on
        if (chain.writable() < sizeof(FuseOutHeader) + sizeof(FuseOpenOut)) return EIO;
        ShareFilePtr f;
        if (const int error = _share->open(h.nodeid, share_open_flags(in.flags), f)) return error;
        int add_err = 0;
        const uint64_t handle = add(std::move(f), add_err);
        if (!handle) return add_err;
        if (const int error = answer(FuseOpenOut{handle, _open_flags, 0})) {
            release(handle);
            return error;
        }
        return 0;
    }
    case kFuseRelease:
    case kFuseReleasedir: {
        FuseReleaseIn in{};
        if (!chain.get(kIn, in)) return EINVAL;
        release(in.fh);
        return 0;
    }
    case kFuseRead:
    case kFuseWrite: {
        FuseReadIn in{};
        if (!chain.get(kIn, in)) return EINVAL;
        ShareFilePtr f = file(in.fh);
        if (!f && __atomic_load_n(&_no_open, __ATOMIC_ACQUIRE) && h.opcode == kFuseRead) {
            int error = 0;
            f = open_cached(h.nodeid, error);
            if (error) return error;
        }
        if (!f) return EBADF;
        constexpr size_t kMaxIo = size_t{kMaxPages} * kPage;
        const bool reads = h.opcode == kFuseRead;
        const size_t first = reads ? sizeof(FuseOutHeader) : kIn + sizeof(in);
        const size_t total = reads ? chain.writable() : chain.readable();
        if (total < first) return EINVAL;
        const size_t room = total - first;
        size_t want = in.size < room ? in.size : room;
        if (want > kMaxIo) want = kMaxIo;
        const int64_t n = f->transfer(chain, reads, first, want, in.offset);
        if (n < 0) return static_cast<int>(-n);
        if (!reads) return answer(FuseWriteOut{static_cast<uint32_t>(n), 0});
        written = static_cast<size_t>(n);
        return 0;
    }
    case kFuseReaddir:
    case kFuseReaddirplus: {
        FuseReadIn in{};
        return chain.get(kIn, in) ? read_directory(h.nodeid, in, h.opcode == kFuseReaddirplus, chain, written) : EINVAL;
    }
    case kFuseFlush: return 0;
    case kFuseFsyncdir:
    case kFuseFsync: {
        FuseFsyncIn in{};
        if (!chain.get(kIn, in)) return EINVAL;
        const ShareFilePtr f = file(in.fh);
        return !f ? EBADF : f->fd >= 0 && fsync(f->fd) != 0 ? errno : 0;
    }
    case kFuseStatfs: {
        FsSpace s{};
        if (const int error = _share->space(s); error && error != ENOSYS) return error;
        FuseStatfsOut out{s.blocks, s.free_blocks, s.available_blocks, s.inodes, s.free_inodes, s.block_size ? s.block_size : 4096u, 255, 0, 0, {}};
        out.frsize = out.bsize;
        return answer(out);
    }
    case kFuseLink: {
        struct { uint64_t oldnodeid; } in{};
        if (!chain.get(kIn, in) || !names(chain, kIn + sizeof(in), name, 1)) return EINVAL;
        if (chain.writable() < sizeof(FuseOutHeader) + sizeof(FuseEntryOut)) return EIO;
        return entry(_share->hard_link(in.oldnodeid, h.nodeid, name[0], id, st));
    }
    case 34u: // FUSE_ACCESS
        return 0;
    case 43u: { // FUSE_FALLOCATE
        if (_share->read_only()) return EROFS;
        struct { uint64_t fh, offset, length; uint32_t mode, pad; } in{};
        if (!chain.get(kIn, in)) return EINVAL;
        constexpr uint64_t kMaxFallocate = 64ull << 20;
        if (in.length == 0u || in.length > kMaxFallocate || in.offset > static_cast<uint64_t>(INT64_MAX) ||
            in.length > static_cast<uint64_t>(INT64_MAX) - in.offset) return EINVAL;
        const ShareFilePtr f = file(in.fh);
        if (!f || f->fd < 0) return EBADF;
#if defined(__linux__)
        if (in.mode == 0) {
            const int rc = posix_fallocate(f->fd, static_cast<off_t>(in.offset), static_cast<off_t>(in.length));
            return rc == 0 ? 0 : rc;
        }
#endif
        return EOPNOTSUPP;
    }
    case 46u: { // FUSE_LSEEK
        struct { uint64_t fh, offset; uint32_t whence, pad; } in{};
        if (!chain.get(kIn, in)) return EINVAL;
        if (in.whence != SEEK_SET && in.whence != SEEK_CUR && in.whence != SEEK_END) return EINVAL;
        const ShareFilePtr f = file(in.fh);
        if (!f || f->fd < 0) return EBADF;
        const off_t pos = lseek(f->fd, static_cast<off_t>(in.offset), static_cast<int>(in.whence));
        if (pos < 0) return errno;
        const uint64_t out_off = static_cast<uint64_t>(pos);
        return answer(out_off);
    }
    case kFuseSetupMapping:
        return setup_mapping(h, chain);
    case kFuseRemoveMapping:
        return remove_mapping(chain);
    default: return ENOSYS; // the guest does not ask for this again
    }
}

} // namespace vrtl
