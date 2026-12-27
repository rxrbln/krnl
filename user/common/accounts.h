// The users of /etc/passwd, /etc/group and /etc/shadow
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "crypto/wipe.h"
#include "read_all.h"

namespace usr {

inline bool same_text(const char* a, const char* b) {
    for (; *a == *b; ++a, ++b) if (!*a) return true;
    return false;
}

inline bool parse_id(const char* s, uint32_t& out) {
    uint32_t v = 0;
    const char* p = s;
    for (; *p >= '0' && *p <= '9' && v <= 0xFFFFu; ++p) v = v * 10u + static_cast<uint32_t>(*p - '0');
    if (p == s || *p || v > 0xFFFFu) return false; // the kernel's ids have 16 bits
    out = v;
    return true;
}

// Lines of N fields with colons between them. Missing fields are empty.
template <size_t N> class FieldTable {
public:
    bool parse(Vec<char>&& text) { // ends in NUL
        text_ = static_cast<Vec<char>&&>(text);
        fields_.clear();
        for (char *p = text_.begin(), *end = text_.end(); p && p + 1 < end; ++p) {
            const size_t line = fields_.size();
            for (size_t i = 0; i < N; ++i) if (!fields_.push("")) return false;
            fields_[line] = p;
            for (size_t i = 1; *p && *p != '\n'; ++p) {
                if (*p != ':') continue;
                *p = '\0';
                if (i < N) fields_[line + i++] = p + 1;
            }
            *p = '\0';
        }
        return true;
    }
    ~FieldTable() { wipe(); }
    void wipe() {
        if (!text_.empty()) crypto::wipe(text_.data(), text_.size());
    }
    size_t size() const { return fields_.size() / N; }
    const char* const* operator[](size_t i) const { return &fields_[i * N]; }

private:
    Vec<char> text_;
    Vec<const char*> fields_;
};

struct Account {
    const char *name = "", *home = "", *shell = "";
    uint32_t uid = 0, gid = 0;
};

class Accounts {
public:
    const char* dir() const { return dir_; }

    // From the root file system, or else from the disk at /ext2. False without any users.
    bool load(abi::IoRing& ring) {
        for (const char* dir : kDirs) {
            dir_ = dir;
            if (!read(ring, "passwd", passwd_)) continue;
            (void)read(ring, "group", group_);
            (void)read(ring, "shadow", shadow_); // for root alone
            return passwd_.size() != 0;
        }
        return false;
    }

    bool by_name(const char* name, Account& out) const {
        return find([&](const Account& a) { return same_text(a.name, name); }, out);
    }
    bool by_uid(uint32_t uid, Account& out) const {
        return find([&](const Account& a) { return a.uid == uid; }, out);
    }

    template <class Match> bool any(Match match) const {
        Account a;
        return find(match, a);
    }

    // The hash of the password, or null
    const char* hash(const char* name) const {
        for (size_t i = 0; i < shadow_.size(); ++i) if (same_text(shadow_[i][0], name)) return shadow_[i][1];
        return nullptr;
    }

    // Supplementary groups
    bool groups(const char* name, Vec<uint16_t>& out) const {
        for (size_t i = 0; i < group_.size(); ++i) {
            uint32_t gid = 0;
            if (parse_id(group_[i][2], gid) && lists(group_[i][3], name) && !out.push(static_cast<uint16_t>(gid))) return false;
        }
        return true;
    }
    bool group_id(const char* name, uint32_t& gid) const {
        for (size_t i = 0; i < group_.size(); ++i)
            if (group_[i][0][0] && same_text(group_[i][0], name) && parse_id(group_[i][2], gid)) return true;
        return false;
    }
    const char* group_name(uint32_t want) const {
        for (size_t i = 0; i < group_.size(); ++i)
            if (uint32_t gid = 0; parse_id(group_[i][2], gid) && gid == want) return group_[i][0];
        return nullptr;
    }

private:
    template <size_t N> bool read(abi::IoRing& ring, const char* name, FieldTable<N>& out) const {
        Vec<char> path, text;
        return path.fmt("%s%s", dir_, name) && path.push('\0') && read_all(ring, path.data(), text) &&
               out.parse(static_cast<Vec<char>&&>(text));
    }

    template <class Match> bool find(Match match, Account& out) const {
        for (size_t i = 0; i < passwd_.size(); ++i) {
            const char* const* f = passwd_[i];
            Account a{f[0], f[5], f[6], 0, 0};
            // A damaged line must not give anyone the id 0.
            if (!a.name[0] || !parse_id(f[2], a.uid) || !parse_id(f[3], a.gid) || !match(a)) continue;
            out = a;
            return true;
        }
        return false;
    }

    static bool lists(const char* list, const char* name) {
        const size_t len = cstr_len(name);
        for (const char* p = list; *p;) {
            const char* end = p;
            while (*end && *end != ',') ++end;
            if (static_cast<size_t>(end - p) == len && __builtin_memcmp(p, name, len) == 0) return true;
            p = *end ? end + 1 : end;
        }
        return false;
    }

    static constexpr const char* kDirs[] = {"/etc/", "/ext2/etc/"};
    const char* dir_ = "";
    FieldTable<7> passwd_;
    FieldTable<4> group_;
    FieldTable<2> shadow_;
};

} // namespace usr
