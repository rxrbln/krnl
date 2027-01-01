// Path lookup and the permissions of file operations, the same for all file servers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/access.h"
#include "common/vec.h"

namespace usr {

// Strips the mount prefix and any leading slashes from a request path.
inline void skip_mount(const char* mount_at, const char*& sub, size_t& len) {
    const size_t mlen = cstr_len(mount_at);
    if (mlen > 0 && len >= mlen && __builtin_memcmp(sub, mount_at, mlen) == 0 &&
        (len == mlen || sub[mlen] == '/')) {
        sub += mlen;
        len -= mlen;
    }
    while (len > 0 && sub[0] == '/') { ++sub; --len; }
}

// Where a path leads. dir and name are those of its last component, behind symbolic links that were followed.
template <class Node> struct Walked {
    Node node{}; // if found
    Node dir{};
    bool has_dir = false; // not for the root, "." and ".."
    size_t len = 0;
    char name[abi::kNameMax + 1u];
};

// The symbolic link at which walk() stopped with kErrLink
struct FoundLink {
    Vec<char> target;
    size_t rest = 0; // bytes of the path behind it
    bool second = false; // it is in the second path of kRename or kLink
};
inline FoundLink g_found_link;

// Completes the reply to a request: with kErrLink the kernel takes the target and goes on there, maybe at another server.
inline void reply_link(abi::Sqe& reply) {
    if (static_cast<int32_t>(reply.op_flags) != abi::kErrLink) return;
    reply.addr = reinterpret_cast<uintptr_t>(g_found_link.target.data());
    reply.len = static_cast<uint32_t>(g_found_link.target.size());
    reply.aux[0] = abi::kReplyLink;
    reply.aux[1] = g_found_link.rest;
    reply.aux[2] = g_found_link.second;
}

// Tree has: Node root(), bool is_dir(const Node&), bool same(const Node&, const Node&), Owner owner(const Node&) and
// int32_t lookup(const Node& dir, const char* name, size_t len, Node& out), which also gets "..".
// With symbolic links: bool is_link(const Node&) and bool read_link(const Node&, Vec<char>&).
// Returns 0 if the path exists, kErrNoEnt with has_dir if only its last component is missing, kErrLink at a symbolic link to
// follow, or another error. Only the kernel knows what is mounted where, so it looks up the path behind a link.
template <class Tree, class Node>
int32_t walk_from(Tree& tree, const Client& who, const Node& start, const char* path, size_t len, bool follow_last, Walked<Node>& out) {
    out.has_dir = false;
    const char* p = path;
    const char* const end = path + len;
    Vec<Node> parents;
    for (Node cur = start;;) {
        while (p < end && *p == '/') ++p;
        if (p == end) {
            out.node = cur;
            return abi::kErrOk;
        }
        const char* const name = p;
        while (p < end && *p != '/') ++p;
        const size_t n = static_cast<size_t>(p - name);
        const char* rest = p;
        while (rest < end && *rest == '/') ++rest;
        out.has_dir = false;
        if (!tree.is_dir(cur)) return abi::kErrNotDir;
        if (!who.may(tree.owner(cur), kMayExec)) return abi::kErrPerm;
        if (n == 1 && name[0] == '.') continue;
        if (n == 2 && name[0] == '.' && name[1] == '.') {
            if (!parents.empty()) {
                cur = parents.back();
                parents.pop();
            }
            continue;
        }
        if (n > abi::kNameMax) return abi::kErrNoEnt;
        if (rest == end) {
            out.dir = cur;
            out.has_dir = true;
            out.len = n;
            __builtin_memcpy(out.name, name, n);
            out.name[n] = '\0';
        }
        Node next{};
        const int32_t status = tree.lookup(cur, name, n, next);
        if (status < 0) return status;
        if constexpr (requires { tree.is_link(next); }) {
            if (tree.is_link(next) && (rest != end || follow_last)) {
                out.has_dir = false;
                // In a shared directory as /tmp nobody is led to a place that another user chose.
                const Owner dir = tree.owner(cur);
                const uint32_t maker = tree.owner(next).uid;
                if ((dir.mode & 01002u) == 01002u && maker != who.uid() && maker != dir.uid) return abi::kErrPerm;
                g_found_link.target.clear();
                g_found_link.rest = static_cast<size_t>(end - rest);
                g_found_link.second = false;
                return tree.read_link(next, g_found_link.target) && !g_found_link.target.empty() ? abi::kErrLink : abi::kErrNoEnt;
            }
        }
        if (!parents.push(cur)) return abi::kErrNoMem;
        cur = next;
    }
}

template <class Tree, class Node>
int32_t walk(Tree& tree, const Client& who, const char* path, size_t len, bool follow_last, Walked<Node>& out) {
    return walk_from(tree, who, tree.root(), path, len, follow_last, out);
}

// walk() for a path inside of other data, which the kernel does not see: links stay in this file system. The tree also has
// const char* mount_point(), which absolute targets may name as well.
template <class Tree, class Node>
int32_t walk_inside(Tree& tree, const Client& who, const char* path, size_t len, bool follow_last, Walked<Node>& out) {
    Vec<char> at;
    if (!at.append(path, len)) return abi::kErrNoMem;
    for (uint32_t links = 0; links <= 40; ++links) {
        const int32_t status = walk(tree, who, at.data(), at.size(), follow_last, out);
        if (status != abi::kErrLink) return status;
        const Vec<char>& target = g_found_link.target;
        size_t dir = at.size() - g_found_link.rest;
        while (dir > 0 && at[dir - 1] == '/') --dir;
        while (dir > 0 && at[dir - 1] != '/') --dir;
        const char* const mount = tree.mount_point();
        const size_t mount_len = cstr_len(mount);
        const bool below = target.size() >= mount_len && __builtin_memcmp(target.data(), mount, mount_len) == 0 &&
                           (target.size() == mount_len || target[mount_len] == '/');
        const size_t skip = below ? mount_len : 0;
        Vec<char> next;
        if ((target[0] != '/' && !next.append(at.data(), dir)) || !next.append(target.data() + skip, target.size() - skip) ||
            !next.push('/') || !next.append(at.data() + at.size() - g_found_link.rest, g_found_link.rest)) return abi::kErrNoMem;
        at = static_cast<Vec<char>&&>(next);
    }
    return abi::kErrNoEnt;
}

// The rest takes the result of walk() and returns 0 if the operation may go on. kOpen creates the file if it is missing.
template <class Tree, class Node>
int32_t may_create(Tree& tree, const Client& who, int32_t found, const Walked<Node>& at) {
    if (found == abi::kErrOk) return abi::kErrExists;
    if (found != abi::kErrNoEnt || !at.has_dir) return found;
    return who.may(tree.owner(at.dir), kMayWrite | kMayExec) ? abi::kErrOk : abi::kErrPerm;
}

template <class Tree, class Node>
int32_t may_open(Tree& tree, const Client& who, int32_t found, const Walked<Node>& at, uint64_t flags) {
    if (found == abi::kErrOk && !abi::must_create(static_cast<uint32_t>(flags))) {
        if constexpr (requires { tree.is_link(at.node); }) {
            if ((flags & abi::kOpenNoFollow) != 0u && tree.is_link(at.node)) return abi::kErrPerm;
        }
        if (tree.is_dir(at.node) && (flags & (abi::kOpenWrite | abi::kOpenTrunc)) != 0u) return abi::kErrInval;
        // Sticky world-writable directory protection (protected_regular / protected_fifos):
        // do not allow O_CREAT to open another user's existing non-directory file in 01002 dirs.
        if ((flags & abi::kOpenCreate) != 0u && at.has_dir && !tree.is_dir(at.node)) {
            const Owner dir = tree.owner(at.dir), target = tree.owner(at.node);
            if ((dir.mode & 01002u) == 01002u && who.uid() != 0u &&
                target.uid != who.uid() && target.uid != dir.uid) {
                return abi::kErrPerm;
            }
        }
        return who.may_open(tree.owner(at.node), flags) ? abi::kErrOk : abi::kErrPerm;
    }
    return found == abi::kErrOk || (flags & abi::kOpenCreate) != 0 ? may_create(tree, who, found, at) : found;
}

template <class Tree, class Node>
int32_t may_remove(Tree& tree, const Client& who, int32_t found, const Walked<Node>& at, uint64_t flags = 0) {
    if (found != abi::kErrOk) return found;
    if (!at.has_dir) return abi::kErrInval;
    if (!who.may_remove(tree.owner(at.dir), tree.owner(at.node))) return abi::kErrPerm;
    return (flags & abi::kUnlinkDir) != 0 && !tree.is_dir(at.node) ? abi::kErrNotDir : abi::kErrOk;
}

// Both paths of kRename or kLink: returns the result of the first and sets that of the second.
template <class Tree, class Node>
int32_t walk_rename(Tree& tree, const Client& who, const char* src, size_t src_len, const char* dst, size_t dst_len,
                    Walked<Node>& from, Walked<Node>& to, int32_t& to_found) {
    const int32_t found = walk(tree, who, src, src_len, false, from);
    if (found == abi::kErrLink) return to_found = found;
    to_found = walk(tree, who, dst, dst_len, false, to);
    if (to_found != abi::kErrLink) return found;
    g_found_link.second = true;
    return to_found;
}

template <class Tree, class Node>
int32_t may_rename(Tree& tree, const Client& who, int32_t found, const Walked<Node>& from, int32_t to_found, const Walked<Node>& to) {
    int32_t status = may_remove(tree, who, found, from);
    if (status == abi::kErrOk)
        status = to_found == abi::kErrOk ? may_remove(tree, who, to_found, to) : may_create(tree, who, to_found, to);
    // Another parent directory changes the ".." of a directory.
    if (status == abi::kErrOk && tree.is_dir(from.node) && !tree.same(from.dir, to.dir) &&
        !who.may(tree.owner(from.node), kMayWrite)) status = abi::kErrPerm;
    return status;
}

// kOpen of a file system that is not to be changed
template <class Tree, class Node>
int32_t open_read_only(Tree& tree, const Client& who, const char* path, size_t len, uint64_t flags, Node& out) {
    Walked<Node> at;
    const int32_t found = walk(tree, who, path, len, abi::follow_open(static_cast<uint32_t>(flags)), at);
    const int32_t status = may_open(tree, who, found, at, flags);
    if (status == abi::kErrOk && (found < 0 || (flags & (abi::kOpenWrite | abi::kOpenTrunc)) != 0)) return abi::kErrPerm;
    if (status == abi::kErrOk) out = at.node;
    return status;
}

template <class Tree, class Node>
int32_t open_read_only(Tree& tree, const Client& who, const IpcPathView& path, uint64_t flags, Node& out) {
    return path.ok() ? open_read_only(tree, who, path.data(), path.len(), flags, out) : static_cast<int32_t>(abi::kErrInval);
}

// kMkdir, kUnlink, kRename and kLink there: they always fail, but a link in the path may lead to a place where they do not.
template <class Node, class Tree>
int32_t refuse_change(Tree& tree, abi::IoRing& ring, const abi::IpcMsg& msg) {
    const Client who(ring, msg);
    Walked<Node> at, to;
    int32_t status = abi::kErrInval;
    const bool link = msg.op == static_cast<uint32_t>(abi::OpCode::kLink);
    if (link || msg.op == static_cast<uint32_t>(abi::OpCode::kRename)) {
        const IpcRenamePaths paths(ring, msg);
        if (!paths.ok()) return status;
        int32_t to_found = 0;
        const int32_t found = walk_rename(tree, who, paths.src(), paths.slen(), paths.dst(), paths.dlen(), at, to, to_found);
        status = link ? (found < 0 ? found : may_create(tree, who, to_found, to)) : may_rename(tree, who, found, at, to_found, to);
    } else {
        const IpcPathView path(ring, msg);
        if (!path.ok()) return status;
        const int32_t found = walk(tree, who, path.data(), path.len(), false, at);
        status = msg.op == static_cast<uint32_t>(abi::OpCode::kMkdir) ? may_create(tree, who, found, at)
                                                                         : may_remove(tree, who, found, at, msg.file_offset);
    }
    return status == abi::kErrOk ? static_cast<int32_t>(abi::kErrPerm) : status;
}

// kFileControl of a file system that never changes, for the open file node or else for the path in msg
template <class Tree, class Node>
int32_t read_only_control(Tree& tree, abi::IoRing& ring, const abi::IpcMsg& msg, const Node* node, char* page) {
    using Op = abi::FileControl;
    const auto op = static_cast<Op>(static_cast<uint32_t>(msg.file_offset));
    if (op == Op::kSync) return abi::kErrOk;
    if (op == Op::kGetLock || op == Op::kSetLock) return abi::kErrNotImpl;
    if (!page) return abi::kErrInval; // the 4 KiB of the client
    Walked<Node> at;
    if (!node) {
        const Client who(ring, msg);
        const IpcPathView path(ring, msg);
        if (!path.ok()) return abi::kErrInval;
        int32_t status = walk(tree, who, path.data(), path.len(), op != Op::kLstat && op != Op::kReadlink && op != Op::kSymlink, at);
        if (op == Op::kSymlink) status = may_create(tree, who, status, at);
        if (status < 0) return status;
        node = &at.node;
    }
    if (op == Op::kReadlink) {
        Vec<char> target;
        if (!tree.is_link(*node) || !tree.read_link(*node, target)) return abi::kErrInval;
        const size_t n = target.size() < 4096u ? target.size() : 4096u;
        __builtin_memcpy(page, target.data(), n);
        return static_cast<int32_t>(n);
    }
    if (op != Op::kStat && op != Op::kLstat) return abi::kErrPerm;
    abi::FileAttributes a{};
    tree.attributes(*node, a); // with the type of the file in mode
    const Owner f = tree.owner(*node);
    a.mode |= f.mode;
    a.uid = f.uid;
    a.gid = f.gid;
    __builtin_memcpy(page, &a, sizeof(a));
    return abi::kErrOk;
}

} // namespace usr
