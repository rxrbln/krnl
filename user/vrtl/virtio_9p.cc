// vrtl: directories of the host by 9P2000.L
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_9p.h"

#include "abi/endian.h"
#include "abi/p9.h"
#include "libc/errno.h"
#include "libc/string.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace abi;

// The arguments of a request; after its end all are 0.
class Virtio9p::Reader {
public:
    Reader(const Chain& chain, size_t limit) : _chain(chain), _limit(limit) {}
    template <class T> T get() {
        uint8_t b[sizeof(T)]{};
        take(b, sizeof(b));
        T v = 0;
        for (size_t i = sizeof(b); i-- > 0;) v = static_cast<T>(static_cast<uint64_t>(v) << 8 | b[i]);
        return v;
    }
    std::string text() {
        const uint16_t len = get<uint16_t>();
        if (_bad || len > _limit - _at) {
            _bad = true;
            return {};
        }
        std::string s(len, '\0');
        take(s.data(), len);
        return s;
    }
    bool ok() const { return !_bad; }

private:
    void take(void* to, size_t n) {
        if (_bad || n > _limit - _at || _chain.read(_at, to, n) != n) _bad = true;
        else _at += n;
    }

    const Chain& _chain;
    size_t _limit, _at = kP9Header;
    bool _bad = false;
};

class Virtio9p::Writer {
public:
    explicit Writer(std::vector<uint8_t>& buf) : bytes(buf) {
        bytes.assign(kP9Header, 0);
    }
    std::vector<uint8_t>& bytes;
    size_t data = 0; // written to the guest already, behind the bytes

    void reset() {
        bytes.assign(kP9Header, 0);
        data = 0;
    }
    template <class T> void put(T v) {
        uint8_t b[sizeof(T)];
        for (size_t i = 0; i < sizeof(T); ++i) b[i] = static_cast<uint8_t>(static_cast<uint64_t>(v) >> i * 8u);
        bytes.insert(bytes.end(), b, b + sizeof(T));
    }
    void text(std::string_view s) {
        put(static_cast<uint16_t>(s.size()));
        bytes.insert(bytes.end(), s.begin(), s.end());
    }
    void qid(const struct stat& st) { qid(st.st_mode, static_cast<uint32_t>(st.st_mtime) ^ st.st_size, st.st_ino); }
    void qid(uint32_t mode, uint32_t version, uint64_t path) { put(S_ISDIR(mode) ? kP9QidDir : S_ISLNK(mode) ? kP9QidLink : uint8_t{0}), put(version), put(path); }
};

Virtio9p* Virtio9p::open(Vm& vm, const ShareSpec& spec) {
    if (spec.tag.size() > 4094u) return nullptr;
    Share* share = Share::open(spec);
    return share ? new Virtio9p(vm, share, spec.tag) : nullptr;
}

Virtio9p::Virtio9p(Vm& vm, Share* share, const std::string& tag)
    : VirtioWorkers(vm, {hw::kVirtioPciVendor, hw::kVirtioPci9p, hw::kVirtioId9p, 0x00, 0x02}, hw::kVirtio9pFMountTag, 1), _share(share) {
    _config.push_back(static_cast<char>(tag.size())), _config.push_back(static_cast<char>(tag.size() >> 8));
    _config += tag;
}

bool Virtio9p::find(uint32_t number, HeldFid& out) {
    Guard guard(_mutex);
    const auto it = _fids.find(number);
    if (it == _fids.end()) return false;
    if (it->second.id != Share::kRoot && !_share->keep(it->second.id)) return false;
    out.share = _share.get();
    out.fid = it->second;
    return true;
}

int Virtio9p::set(uint32_t number, const Fid& fid) {
    int error = EBADF;
    {
        Guard guard(_mutex);
        const size_t dir_n = fid.file && fid.file->fd < 0 ? fid.file->entries.size() : 0u;
        if (_fids.find(number) != _fids.end()) error = EBADF;
        else if (_fids.size() >= kMaxFids) error = EMFILE;
        else if (dir_n > kMaxTotalDirEntries - _dir_entries) error = ENOMEM;
        else {
            _dir_entries += dir_n;
            _fids.emplace(number, fid);
            return 0;
        }
    }
    _share->forget(fid.id);
    return error;
}

int Virtio9p::replace(uint32_t number, const Fid& fid) {
    Fid old{};
    bool had_old = false;
    int error = 0;
    {
        Guard guard(_mutex);
        const auto it = _fids.find(number);
        const size_t new_dir = fid.file && fid.file->fd < 0 ? fid.file->entries.size() : 0u;
        const size_t old_dir = (it != _fids.end() && it->second.file && it->second.file->fd < 0) ? it->second.file->entries.size() : 0u;
        const size_t base_dir = _dir_entries >= old_dir ? _dir_entries - old_dir : 0u;
        if (it != _fids.end()) {
            if (new_dir > kMaxTotalDirEntries - base_dir) {
                error = ENOMEM;
            } else {
                old = it->second;
                it->second = fid;
                _dir_entries = base_dir + new_dir;
                had_old = true;
            }
        } else if (_fids.size() >= kMaxFids) {
            error = EMFILE;
        } else if (new_dir > kMaxTotalDirEntries - _dir_entries) {
            error = ENOMEM;
        } else {
            _dir_entries += new_dir;
            _fids.emplace(number, fid);
        }
    }
    if (error) {
        _share->forget(fid.id);
        return error;
    }
    if (had_old) _share->forget(old.id);
    return 0;
}

int Virtio9p::clunk(uint32_t number) {
    Fid fid{};
    {
        Guard guard(_mutex);
        const auto it = _fids.find(number);
        if (it == _fids.end()) return EBADF;
        fid = it->second;
        const size_t dir_n = fid.file && fid.file->fd < 0 ? fid.file->entries.size() : 0u;
        _dir_entries = _dir_entries >= dir_n ? _dir_entries - dir_n : 0u;
        _fids.erase(it);
    }
    _share->forget(fid.id);
    return 0;
}

void Virtio9p::clear() {
    std::unordered_map<uint32_t, Fid> all;
    {
        Guard guard(_mutex);
        all.swap(_fids);
        _dir_entries = 0;
    }
    for (const auto& [number, fid] : all) _share->forget(fid.id);
}

void Virtio9p::reset() {
    VirtioWorkers::reset();
    clear();
    _share->reset();
    __atomic_store_n(&_message, kMaxMessage, __ATOMIC_RELAXED);
}

size_t Virtio9p::request(uint32_t, Chain& chain) {
    uint32_t size = 0;
    uint8_t type = 0;
    uint16_t tag = 0;
    if (!chain.get(0, size) || !chain.get(4, type) || !chain.get(5, tag) || size < kP9Header) return 0;
    Reader in(chain, size < chain.readable() ? size : chain.readable());
    thread_local std::vector<uint8_t> reply_buf;
    if (reply_buf.capacity() < 256u) reply_buf.reserve(256u);
    Writer out(reply_buf);
    if (const int error = carry_out(type, chain, in, out)) {
        out.reset();
        out.put(static_cast<uint32_t>(error));
        type = kP9Rlerror - 1;
    }
    const size_t all = out.bytes.size() + out.data;
    if (all > chain.writable()) return 0;
    wr_le32(out.bytes.data(), static_cast<uint32_t>(all));
    out.bytes[4] = static_cast<uint8_t>(type + 1u);
    wr_le16(out.bytes.data() + 5, tag);
    chain.write(0, out.bytes.data(), out.bytes.size());
    return all;
}

// The new fid is at the last name; if not all names exist, there is none and the answer has those that do.
int Virtio9p::walk(const Chain& chain, Reader& in, Writer& out) {
    constexpr uint16_t kMaxWalk = 64u;
    const uint32_t from = in.get<uint32_t>(), to = in.get<uint32_t>();
    const uint16_t count = in.get<uint16_t>();
    if (!in.ok() || count > kMaxWalk) return EINVAL;
    HeldFid held;
    if (!find(from, held)) return EBADF;
    const Fid& fid = held.fid;
    if (fid.file) return EBUSY;
    Share::Id at = fid.id;
    std::vector<Share::Id> passed; // to give back
    out.put(uint16_t{0});
    uint16_t done = 0;
    int error = 0;
    for (; done < count && !error; ++done) {
        const std::string name = in.text();
        struct stat st{};
        Share::Id next = Share::kRoot;
        if (!in.ok()) error = EINVAL;
        else if (name == "..") {
            std::string unused;
            Share::Id parent = Share::kRoot;
            if (at != Share::kRoot) error = _share->locate(at, parent, unused);
            if (!error) {
                if (!_share->keep(parent)) error = ENOENT;
                else {
                    error = _share->attributes(next = parent, st);
                    if (error) _share->forget(parent);
                }
            }
        } else {
            error = _share->lookup(at, name, next, st);
        }
        if (error) break;
        out.qid(st);
        passed.push_back(next);
        at = next;
    }
    wr_le16(out.bytes.data() + kP9Header, done);
    if (out.bytes.size() > chain.writable()) {
        for (const Share::Id id : passed) _share->forget(id);
        return EIO;
    }
    if (done == count) {
        if (!passed.empty()) passed.pop_back();
        else if (!_share->keep(at)) error = ENOENT;
        if (!error) {
            error = (from == to) ? replace(to, {at, fid.uid, nullptr}) : set(to, {at, fid.uid, nullptr});
        }
    } else if (done) {
        error = 0;
    }
    for (const Share::Id id : passed) _share->forget(id);
    return error;
}

// An entry: qid, offset of the next one, type of the file, name
int Virtio9p::read_directory(const Fid& fid, uint64_t from, uint32_t bytes, Writer& out) {
    if (!fid.file || fid.file->fd >= 0) return EBADF;
    const auto& entries = fid.file->entries;
    const size_t start = out.bytes.size();
    out.put(uint32_t{0});
    for (uint64_t i = from; i < entries.size(); ++i) {
        const ShareEntry& src = entries[i];
        constexpr size_t kFixed = kP9QidBytes + 8 + 1 + 2;
        if (out.bytes.size() - start - 4u + kFixed + src.name.size() > bytes) break;
        uint32_t ino = src.inode, mode = src.mode;
        uint8_t dtype = src.type();
        if (!ino && src.name != "." && src.name != "..") {
            ShareEntry tmp = src;
            if (_share->stat_entry(fid.id, tmp) == 0) ino = tmp.inode, mode = tmp.mode, dtype = tmp.type();
        }
        out.qid(mode, 0, ino);
        out.put(i + 1u);
        out.put(dtype);
        out.text(src.name);
    }
    wr_le32(out.bytes.data() + start, static_cast<uint32_t>(out.bytes.size() - start - 4u));
    return 0;
}

int Virtio9p::carry_out(uint8_t type, Chain& chain, Reader& in, Writer& out) {
    struct stat st{};
    Share::Id id = 0;
    switch (type) {
    case kP9Tversion: {
        const uint32_t size = in.get<uint32_t>();
        const bool known = in.text() == "9P2000.L";
        constexpr uint32_t kMinMessage = 4096;
        if (!in.ok() || size < kMinMessage) return EINVAL;
        clear();
        const uint32_t m = size < kMaxMessage ? size : kMaxMessage;
        __atomic_store_n(&_message, m, __ATOMIC_RELAXED);
        out.put(m);
        out.text(known ? "9P2000.L" : "unknown");
        return 0;
    }
    case kP9Tattach: {
        const uint32_t number = in.get<uint32_t>();
        (void)in.get<uint32_t>(); // no authentication
        (void)in.text(), (void)in.text();
        const uint32_t uid = in.get<uint32_t>();
        if (const int error = _share->attributes(Share::kRoot, st)) return error;
        out.qid(st);
        return in.ok() ? set(number, {Share::kRoot, uid == kP9NoFid ? 0u : uid, nullptr}) : EINVAL;
    }
    case kP9Twalk: return walk(chain, in, out);
    case kP9Tclunk: {
        const uint32_t fid_no = in.get<uint32_t>();
        return in.ok() ? clunk(fid_no) : EINVAL;
    }
    case kP9Tflush: return 0; // the request has been answered or will be
    case kP9Tauth:
    case kP9Txattrwalk:
    case kP9Txattrcreate:
    case kP9Tmknod:
    case kP9Tlink: return EOPNOTSUPP;
    default: break;
    }

    // The others begin with a fid.
    const uint32_t number = in.get<uint32_t>();
    HeldFid held;
    if (!find(number, held)) return EBADF;
    const Fid& fid = held.fid;
    switch (type) {
    case kP9Tstatfs: {
        FsSpace s{};
        constexpr uint32_t kMagic = 0x01021997, kNameMax = 255;
        if (const int error = _share->space(s); error && error != ENOSYS) return error;
        out.put(kMagic), out.put(s.block_size ? s.block_size : 4096u);
        out.put(s.blocks), out.put(s.free_blocks), out.put(s.available_blocks), out.put(s.inodes), out.put(s.free_inodes);
        out.put(uint64_t{0}), out.put(kNameMax);
        return 0;
    }
    case kP9Tgetattr: {
        if (const int error = _share->attributes(fid.id, st)) return error;
        out.put(kP9GetattrBasic);
        out.qid(st);
        out.put(st.st_mode), out.put(st.st_uid), out.put(st.st_gid);
        out.put(static_cast<uint64_t>(st.st_nlink)), out.put(uint64_t{0}), out.put(static_cast<uint64_t>(st.st_size));
        out.put(static_cast<uint64_t>(st.st_blksize ? st.st_blksize : 4096u)), out.put(static_cast<uint64_t>(st.st_blocks));
        for (const timespec& t : {st.st_atim, st.st_mtim, st.st_ctim}) out.put(static_cast<uint64_t>(t.tv_sec)), out.put(static_cast<uint64_t>(t.tv_nsec));
        for (int i = 0; i < 4; ++i) out.put(uint64_t{0}); // time of birth, generation, version
        return 0;
    }
    case kP9Tsetattr: {
        static_assert(kP9SetMode == Share::kMode && kP9SetUid == Share::kUid && kP9SetGid == Share::kGid && kP9SetSize == Share::kSize && kP9SetAtime == Share::kAtime && kP9SetMtime == Share::kMtime);
        const uint32_t what = in.get<uint32_t>();
        Share::Change c{what & (kP9SetMode | kP9SetUid | kP9SetGid | kP9SetSize | kP9SetAtime | kP9SetMtime), in.get<uint32_t>(), 0, 0, 0, 0, 0};
        c.uid = in.get<uint32_t>(), c.gid = in.get<uint32_t>(), c.size = in.get<uint64_t>();
        c.atime = in.get<uint64_t>(), (void)in.get<uint64_t>(), c.mtime = in.get<uint64_t>(), (void)in.get<uint64_t>();
        if (!in.ok()) return EINVAL;
        const uint64_t now = static_cast<uint64_t>(time(nullptr));
        if (!(what & kP9SetAtimeTo)) c.atime = now;
        if (!(what & kP9SetMtimeTo)) c.mtime = now;
        return _share->change(fid.id, c, fid.file.get());
    }
    case kP9Tlopen: {
        const uint32_t flags = in.get<uint32_t>();
        if (fid.file || !in.ok()) return EINVAL;
        if (const int error = _share->attributes(fid.id, st)) return error;
        ShareFilePtr file;
        if (const int error = _share->open(fid.id, share_open_flags(flags), file)) return error;
        out.qid(st), out.put(uint32_t{0});
        Guard guard(_mutex);
        const auto it = _fids.find(number);
        if (it == _fids.end() || it->second.id != fid.id) return EBADF;
        if (it->second.file) return EBUSY;
        const size_t dir_n = file && file->fd < 0 ? file->entries.size() : 0u;
        if (dir_n > kMaxTotalDirEntries - _dir_entries) return ENOMEM;
        _dir_entries += dir_n;
        it->second.file = file;
        return 0;
    }
    case kP9Tlcreate: { // the fid of the directory becomes that of the file
        const std::string name = in.text();
        const uint32_t flags = in.get<uint32_t>(), mode = in.get<uint32_t>(), gid = in.get<uint32_t>();
        ShareFilePtr file;
        if (fid.file || !in.ok()) return EINVAL;
        if (const int error = _share->create(fid.id, name, share_open_flags(flags), mode, {fid.uid, gid}, id, st, file)) return error;
        out.qid(st), out.put(uint32_t{0});
        return replace(number, {id, fid.uid, file});
    }
    case kP9Tread:
    case kP9Treaddir: {
        const uint64_t at = in.get<uint64_t>();
        uint32_t n = in.get<uint32_t>();
        const uint32_t msg = __atomic_load_n(&_message, __ATOMIC_RELAXED);
        if (!in.ok() || !fid.file || chain.writable() < kP9ReadHeader || msg < kP9ReadHeader) return EINVAL;
        const size_t room = (chain.writable() < msg ? chain.writable() : msg) - kP9ReadHeader;
        if (n > room) n = static_cast<uint32_t>(room);
        if (type == kP9Treaddir) return read_directory(fid, at, n, out);
        const int64_t got = fid.file->transfer(chain, true, kP9ReadHeader, n, at);
        if (got < 0) return static_cast<int>(-got);
        out.put(static_cast<uint32_t>(got));
        out.data = static_cast<size_t>(got);
        return 0;
    }
    case kP9Twrite: {
        const uint64_t at = in.get<uint64_t>();
        const uint32_t n = in.get<uint32_t>();
        const uint32_t msg = __atomic_load_n(&_message, __ATOMIC_RELAXED);
        if (!in.ok() || !fid.file || chain.readable() < kP9WriteHeader || msg < kP9WriteHeader || n > chain.readable() - kP9WriteHeader || n > msg - kP9WriteHeader) return EINVAL;
        const int64_t put = fid.file->transfer(chain, false, kP9WriteHeader, n, at);
        if (put < 0) return static_cast<int>(-put);
        out.put(static_cast<uint32_t>(put));
        return 0;
    }
    case kP9Tfsync: return fid.file && fid.file->fd >= 0 && fsync(fid.file->fd) != 0 ? errno : 0;
    case kP9Treadlink: {
        std::string target;
        if (const int error = _share->read_link(fid.id, target)) return error;
        out.text(target);
        return 0;
    }
    case kP9Tmkdir:
    case kP9Tsymlink: {
        const std::string name = in.text(), target = type == kP9Tsymlink ? in.text() : std::string();
        const uint32_t mode = type == kP9Tmkdir ? in.get<uint32_t>() : 0, gid = in.get<uint32_t>();
        if (!in.ok()) return EINVAL;
        if (const int error = type == kP9Tmkdir ? _share->make_directory(fid.id, name, mode, {fid.uid, gid}, id, st) : _share->make_link(fid.id, name, target, id, st)) return error;
        _share->forget(id);
        out.qid(st);
        return 0;
    }
    case kP9Tunlinkat: {
        const std::string name = in.text();
        const uint32_t flags = in.get<uint32_t>();
        return in.ok() ? _share->remove(fid.id, name, flags & kP9RemoveDir) : EINVAL;
    }
    case kP9Tremove: {
        std::string name;
        int error = _share->attributes(fid.id, st);
        if (!error) error = _share->locate(fid.id, id, name);
        if (!error) error = _share->remove(id, name, S_ISDIR(st.st_mode));
        (void)clunk(number);
        return error;
    }
    case kP9Trename:
    case kP9Trenameat: {
        HeldFid to;
        std::string old_name = type == kP9Trenameat ? in.text() : std::string();
        const uint32_t directory = in.get<uint32_t>();
        const std::string name = in.text();
        if (!in.ok()) return EINVAL;
        if (!find(directory, to)) return EBADF;
        Share::Id from = fid.id;
        if (type == kP9Trename)
            if (const int error = _share->locate(fid.id, from, old_name)) return error;
        return _share->rename(from, old_name, to.fid.id, name, true);
    }
    case kP9Tlock: // the guest's kernel has them, and nobody else uses the files by 9P
        out.put(uint8_t{0});
        return 0;
    default: return EOPNOTSUPP;
    }
}

} // namespace vrtl
