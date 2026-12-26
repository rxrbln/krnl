// Plan 9 shell: sh_tests
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "sh_internal.h"
#include "abi/trace.h"

namespace sh_int {


const char* sh_search_path(abi::IoRing& ring, ShEnv& env) {
    env_load(ring, env);
    const char* value = usr::env_value(env.data(), env.size(), "PATH", 4);
    return value ? value : kDefaultPath;
}

bool env_store(abi::IoRing& ring, const char* env, size_t len) {
    const int32_t fd = usr::p9_open(ring, "/proc/env", abi::kOpenWrite);
    if (fd < 0) return false;
    const int32_t n = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                                         reinterpret_cast<uintptr_t>(env), static_cast<uint32_t>(len), 0, 92));
    usr::close(ring, fd);
    return n == static_cast<int32_t>(len);
}

bool sh_name_char(char c, bool first) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_' || (!first && c >= '0' && c <= '9');
}

size_t sh_name_len(const char* s) {
    size_t n = 0;
    while (sh_name_char(s[n], n == 0)) ++n;
    return n;
}

// Without a value the variable is removed.
bool env_change(abi::IoRing& ring, const char* name, size_t name_len, const char* value, size_t value_len) {
    if (name_len == 0 || sh_name_len(name) < name_len) return false;
    ShEnv env;
    env_load(ring, env);
    (void)env.resize(usr::env_remove(env.data(), env.size(), name, name_len));
    if (value) env.append(name, name_len), env.push('='), env.append(value, value_len), env.push('\0');
    return !env.failed() && env_store(ring, env.data(), env.size());
}

void env_default(abi::IoRing& ring, const char* name, const char* value) {
    const size_t len = usr::cstr_len(name);
    ShEnv env;
    env_load(ring, env);
    if (!usr::env_value(env.data(), env.size(), name, len)) (void)env_change(ring, name, len, value, usr::cstr_len(value));
}

[[gnu::noinline]] void eval_cmd_capture(abi::IoRing& ring, uint32_t shm_id, char* shm_buf,
                                        const char* subcmd, char* out, size_t out_cap) {
    if (out_cap == 0) return;
    out[0] = '\0';
    while (*subcmd == ' ' || *subcmd == '\t') ++subcmd;
    if (*subcmd == '\0') return;
    if (starts_with(subcmd, "echo ")) {
        size_t n = 0;
        const char* p = subcmd + 5;
        while (p[n] != '\0' && n + 1 < out_cap) { out[n] = p[n]; ++n; }
        out[n] = '\0';
    } else if (cmd_eq(subcmd, "pwd")) {
        const int32_t fd = usr::p9_open(ring, "/proc/cwd", abi::kOpenRead);
        if (fd >= 0) {
            const int32_t r = usr::p9_read(ring, fd, out, out_cap - 1);
            usr::close(ring, fd);
            out[r > 0 ? static_cast<size_t>(r) : 0u] = '\0';
        }
    } else if (starts_with(subcmd, "cat ") && subcmd[4] != '\0') {
        int32_t fd = open_retry(ring, subcmd + 4, abi::kOpenRead);
        if (fd >= 0) {
            char* buf = shm_buf + 2560;
            buf[0] = '\0';
            const uint32_t max_r = (out_cap - 1 < 240u) ? static_cast<uint32_t>(out_cap - 1) : 240u;
            abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, max_r, 0, 51);
            rd.flags = abi::kSqeFlagShm;
            rd.aux[0] = shm_id;
            rd.offset = 2560;
            int32_t r = ring_call_retry(ring, rd);
            usr::close(ring, fd);
            if (r > 0) {
                size_t n = static_cast<size_t>(r);
                if (n >= out_cap) n = out_cap - 1;
                for (size_t i = 0; i < n; ++i) out[i] = buf[i];
                out[n] = '\0';
            }
        }
    } else {
        size_t pl = 0;
        while (subcmd[pl] != '\0' && subcmd[pl] != ' ' && subcmd[pl] != '\t') ++pl;
        ShText prog, path;
        if (prog.assign(subcmd, pl) && sh_exec_path(ring, prog.p, path))
            (void)exec_file_elf(ring, shm_id, shm_buf, path.p, subcmd, out, out_cap);
    }
    size_t len = usr::cstr_len(out);
    while (len > 0 && (out[len - 1] == '\n' || out[len - 1] == '\r')) out[--len] = '\0';
}

// False without memory for the result.
[[gnu::noinline]] bool expand_vars(abi::IoRing& ring, uint32_t shm_id, char* shm_buf,
                                   const char* src, ShBuf& dst, bool keep_quotes) {
    ShEnv env;
    bool env_loaded = false;
    auto lookup_env = [&](const char* key, size_t klen) {
        if (!env_loaded) env_load(ring, env);
        env_loaded = true;
        return usr::env_value(env.data(), env.size(), key, klen);
    };
    auto parse_arith_atom = [&](const char*& p) -> int32_t {
        while (*p == ' ' || *p == '\t') ++p;
        bool neg = false;
        if (*p == '-') { neg = true; ++p; }
        else if (*p == '+') { ++p; }
        if (*p == '$') ++p;
        if (*p >= '0' && *p <= '9') {
            int32_t v = 0;
            while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); ++p; }
            return neg ? -v : v;
        }
        if (const size_t key_len = sh_name_len(p)) {
            int32_t v = 0;
            if (const char* value = lookup_env(p, key_len)) {
                const bool vn = *value == '-';
                if (vn) ++value;
                for (; *value >= '0' && *value <= '9'; ++value) v = v * 10 + (*value - '0');
                if (vn) v = -v;
            }
            p += key_len;
            return neg ? -v : v;
        }
        return 0;
    };

    size_t out = 0;
    bool ok = dst.reserve(1);
    auto put = [&](char c) {
        ok = ok && dst.reserve(out + 2);
        if (ok) dst.p[out++] = c;
    };
    bool in_squote = false;
    bool in_dquote = false;
    auto append_value = [&](const char* value, size_t len) {
        for (size_t i = 0; i < len; ++i) {
            const char ch = value[i];
            const bool control = ch == '\'' || ch == '|' || ch == '<' || ch == '>' || ch == '&' || ch == ';';
            if (keep_quotes && (ch == '"' || ch == '\\' || (!in_dquote && control))) put('\\');
            put(ch);
        }
    };
    for (size_t i = 0; ok && src[i] != '\0';) {
        const char quote = in_squote ? '\'' : in_dquote ? '"' : '\0';
        if (keep_quotes && src[i] == '\\' && sh_quoted_escape(quote, src[i + 1])) {
            put(src[i++]);
            put(src[i++]);
            continue;
        }
        if (src[i] == '\'' && !in_dquote) {
            in_squote = !in_squote;
            if (keep_quotes) put(src[i]);
            ++i;
            continue;
        }
        if (src[i] == '"' && !in_squote) {
            in_dquote = !in_dquote;
            if (keep_quotes) put(src[i]);
            ++i;
            continue;
        }
        if (!in_squote && src[i] == '$' && src[i + 1] == '(' && src[i + 2] == '(') {
            const char* p = src + i + 3;
            int32_t acc = parse_arith_atom(p);
            while (*p != '\0' && !(p[0] == ')' && p[1] == ')')) {
                while (*p == ' ' || *p == '\t') ++p;
                if (p[0] == ')' && p[1] == ')') break;
                const char op = *p++;
                const int32_t rhs = parse_arith_atom(p);
                if (op == '+') acc += rhs;
                else if (op == '-') acc -= rhs;
                else if (op == '*') acc *= rhs;
                else if (op == '/' && rhs != 0) acc /= rhs;
                else if (op == '%' && rhs != 0) acc %= rhs;
            }
            if (p[0] == ')' && p[1] == ')') p += 2;
            if (acc < 0) {
                put('-');
                acc = -acc;
            }
            char num[16];
            const size_t npos = usr::append_uint(num, 0, static_cast<uint32_t>(acc));
            for (size_t k = 0; k < npos; ++k) put(num[k]);
            i = static_cast<size_t>(p - src);
            continue;
        }
        if (!in_squote && src[i] == '$' && src[i + 1] == '(' && src[i + 2] != '(') {
            size_t j = i + 2;
            int depth = 1;
            while (src[j] != '\0' && depth > 0) {
                if (src[j] == '(') ++depth;
                else if (src[j] == ')') {
                    --depth;
                    if (depth == 0) { ++j; break; }
                }
                ++j;
            }
            const size_t sub_end = depth == 0 ? j - 1 : j;
            ShText sub, sub_exp;
            if (!sub.assign(src + i + 2, sub_end - i - 2) || !expand_vars(ring, shm_id, shm_buf, sub.p, sub_exp)) return false;
            char cap[128]{};
            eval_cmd_capture(ring, shm_id, shm_buf, sub_exp.p, cap, sizeof(cap));
            append_value(cap, usr::cstr_len(cap));
            i = j;
            continue;
        }
        if (!in_squote && src[i] == '$' && src[i + 1] == '{') {
            size_t j = i + 2;
            while (src[j] != '\0' && src[j] != '}') ++j;
            ShText body_text;
            if (!body_text.assign(src + i + 2, j - i - 2)) return false;
            if (src[j] == '}') ++j;
            const char* body = body_text.p;
            // Split into name and optional op (:- / - / :+ / +) + word.
            size_t nlen = 0;
            while (body[nlen] != '\0' && body[nlen] != ':' && body[nlen] != '-' && body[nlen] != '+') ++nlen;
            const char* op = body + nlen;
            const char* word = nullptr;
            char op_kind = 0; // '-' or '+'
            if (op[0] == ':' && (op[1] == '-' || op[1] == '+')) { op_kind = op[1]; word = op + 2; }
            else if (op[0] == '-' || op[0] == '+') { op_kind = op[0]; word = op + 1; }

            char num[16];
            const char* val = nullptr;
            if (nlen == 1 && body[0] >= '1' && body[0] <= '9') {
                const size_t idx = static_cast<size_t>(body[0] - '1');
                if (idx < g_pos_argc) val = g_pos_args[idx];
            } else if (nlen == 1 && body[0] == '#') {
                num[usr::append_uint(num, 0, g_pos_argc)] = '\0';
                val = num;
            } else if (nlen > 0) {
                val = lookup_env(body, nlen);
            }
            const size_t vlen = val ? usr::cstr_len(val) : 0;
            auto append_word = [&] {
                ShText text;
                ok = ok && expand_vars(ring, shm_id, shm_buf, word, text);
                if (ok) append_value(text.p, usr::cstr_len(text.p));
            };
            if (op_kind == '+') {
                if (vlen > 0) append_word();
            } else if (op_kind == '-' && vlen == 0) {
                append_word();
            } else {
                append_value(val, vlen);
            }
            i = j;
            continue;
        }
        if (!in_squote && src[i] == '$' && src[i + 1] == '?') {
            uint64_t val = static_cast<uint64_t>(g_last_status >= 0 ? g_last_status : 1);
            char num[16];
            size_t npos = usr::append_uint(num, 0, val);
            for (size_t k = 0; k < npos; ++k) put(num[k]);
            i += 2;
            continue;
        }
        if (!in_squote && src[i] == '$' && src[i + 1] == '#') {
            char num[16];
            size_t npos = usr::append_uint(num, 0, g_pos_argc);
            for (size_t k = 0; k < npos; ++k) put(num[k]);
            i += 2;
            continue;
        }
        if (!in_squote && src[i] == '$' && (src[i + 1] == '@' || src[i + 1] == '*')) {
            for (size_t a = 0; a < g_pos_argc; ++a) {
                if (a > 0) put(' ');
                append_value(g_pos_args[a], usr::cstr_len(g_pos_args[a]));
            }
            i += 2;
            continue;
        }
        if (!in_squote && src[i] == '$' && src[i + 1] >= '1' && src[i + 1] <= '9') {
            const size_t idx = static_cast<size_t>(src[i + 1] - '1');
            if (idx < g_pos_argc) {
                append_value(g_pos_args[idx], usr::cstr_len(g_pos_args[idx]));
            }
            i += 2;
            continue;
        }
        if (const size_t klen = !in_squote && src[i] == '$' ? sh_name_len(src + i + 1) : 0) {
            if (const char* value = lookup_env(src + i + 1, klen)) append_value(value, usr::cstr_len(value));
            i += 1 + klen;
            continue;
        }
        put(src[i++]);
    }
    if (ok) dst.p[out] = '\0';
    return ok;
}

[[gnu::noinline]] void run_script_file(abi::IoRing& ring, int32_t cons_fd, int32_t ticks_fd,
                                       uint32_t shm_id, char* shm_buf, const char* path) {
    const int32_t fd = open_retry(ring, path, abi::kOpenRead);
    if (fd < 0) {
        g_last_status = 1;
        return;
    }
    static char script[1536];
    shm_buf[2560] = '\0';
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, sizeof(script) - 1, 0, 199);
    rd.flags = abi::kSqeFlagShm;
    rd.aux[0] = shm_id;
    rd.offset = 2560;
    int32_t r = ring_call_retry(ring, rd);
    usr::close(ring, fd);
    if (r < 0) {
        g_last_status = 1;
        return;
    }
    size_t n = usr::cstr_len(shm_buf + 2560);
    if (n >= sizeof(script)) n = sizeof(script) - 1;
    for (size_t i = 0; i < n; ++i) script[i] = shm_buf[2560 + i];
    script[n] = '\0';

    size_t pos = 0;
    while (pos < n) {
        char line[160]{};
        size_t l = 0;
        while (pos < n && script[pos] != '\n' && script[pos] != '\r') {
            if (l + 1 < sizeof(line)) line[l++] = script[pos];
            ++pos;
        }
        while (pos < n && (script[pos] == '\n' || script[pos] == '\r')) ++pos;
        line[l] = '\0';
        size_t s = 0;
        while (line[s] == ' ' || line[s] == '\t') ++s;
        if (line[s] == '\0' || line[s] == '#') continue;
        run_cmd_chain(ring, cons_fd, ticks_fd, shm_id, shm_buf, line + s);
    }
}

[[gnu::noinline]] void run_scripttest(abi::IoRing& ring, int32_t cons_fd, int32_t ticks_fd,
                                      uint32_t shm_id, char* shm_buf) {
    ShEnv saved_env;
    env_load(ring, saved_env);
    static constexpr char kScript[] =
        "# krnl boot rc script\n"
        "export GREET=hello-rc\n"
        "true && echo $GREET-ok > /var/tmp/rc.out\n"
        "false && echo bad > /var/tmp/rc.out\n"
        "false || echo status=$? > /var/tmp/rc.st\n"
        "if [ -f /var/tmp/rc ] && [ $GREET = hello-rc ]; then echo if-ok > /var/tmp/rc.if; else echo if-bad > /var/tmp/rc.if; fi\n"
        "for k in a b c; do echo $k >> /var/tmp/rc.for; done\n"
        "export N=0\n"
        "while [ $N -lt 3 ]; do export N=$((N + 1)); done\n"
        "echo \"$N;ok\" > /var/tmp/rc.w\n"
        "echo $(echo cmdsub-ok) > /var/tmp/rc.sub\n"
        "echo hello-pipe | upper | grep HELLO > /var/tmp/rc.mp\n"
        "greet() { shift; echo hi-$1-$#-${UNSET_V:-def} > /var/tmp/rc.fn; }\n"
        "greet drop krnl os\n"
        "export TMPV=123\n"
        "unset TMPV\n"
        "echo ${TMPV:-gone} > /var/tmp/rc.un\n"
        "echo rv-ok > /var/tmp/rc.in\n"
        "read RV < /var/tmp/rc.in\n"
        "case $RV in foo|bar) echo bad > /var/tmp/rc.cs ;; rv-*) echo case-$RV > /var/tmp/rc.cs ;; *) echo miss > /var/tmp/rc.cs ;; esac\n";
    unlink_retry(ring, "/var/tmp/rc.for");
    write_path(ring, shm_id, shm_buf, "/var/tmp/rc", kScript, false);
    run_script_file(ring, cons_fd, ticks_fd, shm_id, shm_buf, "/var/tmp/rc");

    // Values keep their spaces and their length, also from a file and from one variable to the next.
    static constexpr char kSpaced[] = "two  words; a=b ";
    run_cmd_chain(ring, cons_fd, ticks_fd, shm_id, shm_buf,
                  "export SPC=\"two  words; a=b \" NEXT=1; echo \"$SPC\" > /var/tmp/rc.sp; read LINE < /var/tmp/rc.sp; export CPY=\"${LINE}\" NEXT=2");
    char long_cmd[400] = "export LNG=";
    for (size_t i = usr::cstr_len(long_cmd); i + 1 < sizeof(long_cmd); ++i) long_cmd[i] = 'l';
    run_cmd_chain(ring, cons_fd, ticks_fd, shm_id, shm_buf, long_cmd);
    run_cmd_chain(ring, cons_fd, ticks_fd, shm_id, shm_buf, "export LNG=$LNG$LNG");
    ShEnv env;
    env_load(ring, env);
    auto value_is = [&](const char* name, const char* want) {
        const char* v = usr::env_value(env.data(), env.size(), name, usr::cstr_len(name));
        return v && cmd_eq(v, want);
    };
    const char* lng = usr::env_value(env.data(), env.size(), "LNG", 3);
    const bool env_ok = value_is("SPC", kSpaced) && value_is("CPY", kSpaced) && value_is("NEXT", "2") &&
                        lng && usr::cstr_len(lng) == 2 * (sizeof(long_cmd) - 1 - usr::cstr_len("export LNG="));
    (void)env_store(ring, saved_env.data(), saved_env.size());

    auto read_small = [&](const char* p, char* out, size_t cap) -> size_t {
        out[0] = '\0';
        shm_buf[2560] = '\0';
        const int32_t fd = open_retry(ring, p, abi::kOpenRead);
        if (fd < 0) return 0;
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, static_cast<uint32_t>(cap - 1), 0, 201);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = shm_id;
        rd.offset = 2560;
        int32_t r = ring_call_retry(ring, rd);
        usr::close(ring, fd);
        if (r < 0) return 0;
        size_t n = static_cast<size_t>(r) < cap ? static_cast<size_t>(r) : cap - 1;
        while (n > 0 && shm_buf[2560 + n - 1] == '\n') --n;
        for (size_t i = 0; i < n; ++i) out[i] = shm_buf[2560 + i];
        out[n] = '\0';
        return n;
    };
    char out1[48]{}, out2[48]{}, out3[48]{}, out4[48]{}, out5[48]{}, out6[48]{}, out7[48]{}, out8[48]{}, out9[48]{}, out10[48]{};
    read_small("/var/tmp/rc.out", out1, sizeof(out1));
    read_small("/var/tmp/rc.st", out2, sizeof(out2));
    read_small("/var/tmp/rc.if", out3, sizeof(out3));
    read_small("/var/tmp/rc.for", out4, sizeof(out4));
    read_small("/var/tmp/rc.w", out5, sizeof(out5));
    read_small("/var/tmp/rc.sub", out6, sizeof(out6));
    read_small("/var/tmp/rc.mp", out7, sizeof(out7));
    read_small("/var/tmp/rc.fn", out8, sizeof(out8));
    read_small("/var/tmp/rc.cs", out9, sizeof(out9));
    read_small("/var/tmp/rc.un", out10, sizeof(out10));
    const bool ok = cmd_eq(out1, "hello-rc-ok") && cmd_eq(out2, "status=1") &&
                    cmd_eq(out3, "if-ok") && cmd_eq(out4, "abc") && cmd_eq(out5, "3;ok") &&
                    cmd_eq(out6, "cmdsub-ok") && cmd_eq(out7, "HELLO-PIPE") &&
                    cmd_eq(out8, "hi-krnl-2-def") && cmd_eq(out9, "case-rv-ok") && cmd_eq(out10, "gone") && env_ok;
    char msg[512];
    size_t pos = 0;
    if (ok) {
        pos = usr::append_str(msg, pos, "[sh] sh_script OK (var=");
        pos = usr::append_str(msg, pos, out1);
        pos = usr::append_str(msg, pos, " chain=OK if=OK for=abc rc=/var/tmp/rc)\n");
    } else {
        pos = usr::append_str(msg, pos, "[sh] sh_script FAIL (o1=");
        pos = usr::append_str(msg, pos, out1);
        pos = usr::append_str(msg, pos, " o2=");
        pos = usr::append_str(msg, pos, out2);
        pos = usr::append_str(msg, pos, " o3=");
        pos = usr::append_str(msg, pos, out3);
        const char* rest[] = {out4, out5, out6, out7, out8, out9, out10};
        for (size_t i = 0; i < sizeof(rest) / sizeof(rest[0]); ++i) {
            pos = usr::append_str(msg, pos, " o");
            pos = usr::append_uint(msg, pos, i + 4);
            pos = usr::append_str(msg, pos, "=");
            pos = usr::append_str(msg, pos, rest[i]);
        }
        pos = usr::append_str(msg, pos, env_ok ? ")\n" : " env)\n");
    }
    msg[pos] = '\0';
    sh_print(ring, cons_fd, shm_id, shm_buf, msg);
}

// Another user reads and writes only what the permissions allow, and does not become root again.
int32_t uid_perm_child(abi::IoRing& ring) {
    auto status = [&](const char* path, uint32_t flags) {
        const int32_t fd = usr::p9_open(ring, path, flags);
        if (fd >= 0) usr::close(ring, fd);
        return fd < 0 ? fd : 0;
    };
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetUid, 1000, 0, 0, 1000, 207)) != 0) return 1;
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetUid, UINT32_MAX, 0, 0, 0, 208)) != (1000 << 16 | 1000)) return 2;
    if (status("/proc/trace", abi::kOpenRead) != abi::kErrPerm || status("/proc/trace", abi::kOpenWrite) != abi::kErrPerm) return 7;
    if (status("/tmp/uid_secret", abi::kOpenRead) != abi::kErrPerm) return 3;
    if (status("/tmp/uid_public", abi::kOpenRead) != 0) return 4;
    if (status("/tmp/uid_public", abi::kOpenWrite) != abi::kErrPerm) return 5;
    return usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetUid, 0, 0, 0, 0, 209)) == abi::kErrPerm ? 0 : 6;
}

// As uid 1000: root may open everything.
bool user_may_open(abi::IoRing& ring, const char* path, uint32_t flags) {
    const int32_t child = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 206));
    if (child == 0) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSetUid, 1000, 0, 0, 1000, 207)) != 0) usr::exit(ring, 2);
        const int32_t fd = usr::p9_open(ring, path, flags);
        usr::exit(ring, fd >= 0 ? 0 : fd == abi::kErrPerm ? 1 : 3);
    }
    return child > 0 && wait_retry(ring, child) == 0;
}

[[gnu::noinline]] void run_svcdtest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    auto create = [&](const char* path, uint32_t mode) {
        const int32_t fd = usr::p9_open(ring, path, abi::kOpenWrite | abi::kOpenCreate | abi::kCreateMode | mode << abi::kCreateModeShift);
        if (fd >= 0) usr::close(ring, fd);
    };
    create("/tmp/uid_secret", 0600);
    create("/tmp/uid_public", 0644);
    const int32_t child = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kFork, 0, 0, 0, 0, 206));
    if (child == 0) usr::exit(ring, uid_perm_child(ring));
    const int32_t failed = child > 0 ? wait_retry(ring, child) : 99;
    usr::unlink(ring, "/tmp/uid_secret");
    usr::unlink(ring, "/tmp/uid_public");

    auto read_svc = [&](char* dst, size_t cap) {
        dst[0] = '\0';
        const int32_t fd = usr::p9_open(ring, "/proc/svc", abi::kOpenRead);
        if (fd < 0) return;
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, static_cast<uint32_t>(cap - 1), 0, 210);
        rd.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        rd.aux[0] = shm_id;
        rd.offset = 2560;
        usr::ring_call(ring, rd);
        usr::close(ring, fd);
        size_t i = 0;
        while (i + 1 < cap && shm_buf[2560 + i] != '\0') { dst[i] = shm_buf[2560 + i]; ++i; }
        dst[i] = '\0';
    };
    auto write_svc = [&](const char* msg) {
        const int32_t fd = usr::p9_open(ring, "/proc/svc", abi::kOpenWrite);
        if (fd < 0) return;
        const size_t n = usr::cstr_len(msg);
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                           reinterpret_cast<uintptr_t>(msg), static_cast<uint32_t>(n), 0, 211));
        usr::close(ring, fd);
    };
    auto contains_str = [](const char* hay, const char* needle) -> bool {
        const size_t nl = usr::cstr_len(needle);
        for (size_t i = 0; hay[i] != '\0'; ++i) {
            bool m = true;
            for (size_t j = 0; j < nl; ++j) {
                if (hay[i + j] != needle[j]) { m = false; break; }
            }
            if (m) return true;
        }
        return false;
    };

    char sbuf[192]{};
    write_svc("start syslogd");
    read_svc(sbuf, sizeof(sbuf));
    const bool start_ok = contains_str(sbuf, "syslogd:#");
    write_svc("stop syslogd");
    read_svc(sbuf, sizeof(sbuf));
    const bool stop_ok = !contains_str(sbuf, "syslogd:#");

    char out[96];
    (void)usr::fmt_buf(out, failed == 0 && start_ok && stop_ok ? "[sh] multiuser_svc OK (uid_perm=OK svc_start=OK svc_stop=OK)\n"
                                                               : "[sh] multiuser_svc FAIL (uid_perm=%d svc_start=%u svc_stop=%u)\n",
                       failed, start_ok ? 1u : 0u, stop_ok ? 1u : 0u);
    sh_print(ring, cons_fd, shm_id, shm_buf, out);
}

[[gnu::noinline]] void run_nctest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "nc";
    static constexpr char kArgs[] = "-l 4242";
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>(kMod),
                                sizeof(kMod) - 1, 0, 215);
    sp.aux[0] = reinterpret_cast<uintptr_t>(kArgs);
    sp.aux[1] = sizeof(kArgs) - 1;
    const int32_t pid = usr::ring_call(ring, sp);

    auto shm_rd = [&](int32_t fd, char* out, size_t cap) -> size_t {
        shm_buf[2560] = '\0';
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0,
                                    static_cast<uint32_t>(cap - 1), 0, 216);
        rd.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        rd.aux[0] = shm_id;
        rd.offset = 2560;
        usr::ring_call(ring, rd);
        size_t n = 0;
        while (n + 1 < cap && shm_buf[2560 + n] != '\0') { out[n] = shm_buf[2560 + n]; ++n; }
        out[n] = '\0';
        return n;
    };
    auto wr_str = [&](int32_t fd, const char* s) {
        const size_t n = usr::cstr_len(s);
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                           reinterpret_cast<uintptr_t>(s), static_cast<uint32_t>(n), 0, 217));
    };

    char rx[96]{};
    int32_t rc = -1;
    if (pid >= 0) {
        for (uint32_t y = 0; y < 8; ++y) {
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 218));
        }
        const int32_t cclone = open_retry(ring, "/dev/net/tcp/clone", abi::kOpenRead);
        if (cclone >= 0) {
            char cid[16]{};
            shm_rd(cclone, cid, sizeof(cid));
            char ctl_p[32]{}, dat_p[32]{};
            size_t p = usr::append_str(ctl_p, 0, "/dev/net/tcp/");
            p = usr::append_str(ctl_p, p, cid);
            p = usr::append_str(ctl_p, p, "/ctl");
            ctl_p[p] = '\0';
            p = usr::append_str(dat_p, 0, "/dev/net/tcp/");
            p = usr::append_str(dat_p, p, cid);
            p = usr::append_str(dat_p, p, "/data");
            dat_p[p] = '\0';

            const int32_t cctl = open_retry(ring, ctl_p, abi::kOpenRead | abi::kOpenWrite);
            const int32_t cdat = open_retry(ring, dat_p, abi::kOpenRead | abi::kOpenWrite);
            for (uint32_t tries = 0; tries < 50; ++tries) {
                wr_str(cctl, "connect 127.0.0.1!4242");
                char st[48]{};
                shm_rd(cctl, st, sizeof(st));
                if (starts_with(st, "state=ESTABLISHED")) break;
                usr::sleep_ms(ring, 5);
            }
            // Send 3 separate TCP segments to verify multi-segment stream reassembly.
            wr_str(cdat, "part1-");
            wr_str(cdat, "part2-");
            wr_str(cdat, "END");
            for (uint32_t tries = 0; tries < 200 && rx[0] == '\0'; ++tries) {
                shm_rd(cdat, rx, sizeof(rx));
                if (rx[0] == '\0') usr::sleep_ms(ring, 5);
            }
            wr_str(cctl, "close");
            usr::close(ring, cdat);
            usr::close(ring, cctl);
            usr::close(ring, cclone);
        }
        rc = wait_retry(ring, pid);
    }
    const bool ok = (rc == 0 && cmd_eq(rx, "NC-OK:part1-part2-END"));
    char out[96];
    size_t pos = 0;
    if (ok) {
        pos = usr::append_str(out, pos, "[sh] nc_stream OK (rx=");
        pos = usr::append_str(out, pos, rx);
        pos = usr::append_str(out, pos, " exit=0)\n");
    } else {
        pos = usr::append_str(out, pos, "[sh] nc_stream FAIL (rx=");
        pos = usr::append_str(out, pos, rx);
        pos = usr::append_str(out, pos, " exit=");
        pos = usr::append_uint(out, pos, static_cast<uint64_t>(rc >= 0 ? rc : 99));
        pos = usr::append_str(out, pos, ")\n");
    }
    out[pos] = '\0';
    sh_print(ring, cons_fd, shm_id, shm_buf, out);
}

[[gnu::noinline]] void run_mmaptest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "hello";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 13u, 221));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             (rc == 0) ? "[sh] mmap_shared OK (shared_fork=OK boot_elf=OK fs_mmap=OK)\n"
                       : "[sh] mmap_shared FAIL\n");
}

[[gnu::noinline]] void run_socktest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "hello";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 14u, 222));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             (rc == 0) ? "[sh] socketpair OK (duplex=OK shm_pass=OK hup=OK exit=0)\n"
                       : "[sh] socketpair FAIL\n");
}

[[gnu::noinline]] void run_pietest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "pietest";
    // ld.lld creates no relocatable programs for sparc64, pietest has a fixed address there.
    uint16_t ident[9]{}; // e_ident and e_type
    const int32_t mfd = open_retry(ring, "/boot/pietest", abi::kOpenRead);
    if (mfd >= 0) {
        (void)usr::read(ring, mfd, ident, sizeof(ident));
        usr::close(ring, mfd);
    }
    if (ident[8] == 2u) {
        sh_print(ring, cons_fd, shm_id, shm_buf, "[sh] pie SKIP (pietest is not relocatable)\n");
        return;
    }
    static char out1[96];
    static char out2[96];
    auto run_once = [&](char* dst, size_t cap) -> int32_t {
        dst[0] = '\0';
        int32_t p[2] = {-1, -1};
        if (usr::pipe(ring, p) != 0) return -1;
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0,
                                    reinterpret_cast<uintptr_t>(kMod),
                                    sizeof(kMod) - 1, 0u, 223);
        sp.aux[2] = (1ULL << 32) | (0xFFFFULL << 16) | static_cast<uint64_t>(p[1]);
        const int32_t tid = usr::ring_call(ring, sp);
        usr::close(ring, p[1]);
        if (tid < 0) {
            usr::close(ring, p[0]);
            return -1;
        }
        size_t pos = 0;
        for (int tries = 0; tries < 64 && pos + 1 < cap; ++tries) {
            const int32_t n = usr::p9_read(ring, p[0], dst + pos, cap - 1 - pos);
            if (n == abi::kErrAgain) continue;
            if (n <= 0) break;
            pos += static_cast<size_t>(n);
        }
        dst[pos] = '\0';
        usr::close(ring, p[0]);
        return wait_retry(ring, tid);
    };
    const int32_t rc1 = run_once(out1, sizeof(out1));
    const int32_t rc2 = run_once(out2, sizeof(out2));
    auto has_sub = [](const char* s, const char* sub) -> bool {
        const size_t n = usr::cstr_len(sub);
        for (size_t i = 0; s[i] != '\0'; ++i) {
            bool match = true;
            for (size_t j = 0; j < n; ++j) {
                if (s[i + j] != sub[j]) { match = false; break; }
            }
            if (match) return true;
        }
        return false;
    };
    const bool reloc_ok = (rc1 == 0 && rc2 == 0 &&
                           has_sub(out1, "tag=PIE_OK fn=42") &&
                           has_sub(out2, "tag=PIE_OK fn=42"));
    bool diff_base = false;
    if (reloc_ok) {
        size_t i = 0;
        while (out1[i] != '\0' || out2[i] != '\0') {
            if (out1[i] != out2[i]) { diff_base = true; break; }
            ++i;
        }
    }
    sh_print(ring, cons_fd, shm_id, shm_buf,
             (reloc_ok && diff_base) ? "[sh] pie OK (reloc=OK dynamic_base=OK exit=0)\n"
                                     : "[sh] pie FAIL\n");
}

[[gnu::noinline]] void run_demandtest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "hello";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 15u, 224));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             (rc == 0) ? "[sh] demand_paging OK (lazy=OK stack_grow=OK guard=OK exit=0)\n"
                       : "[sh] demand_paging FAIL\n");

    const int32_t mid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 22u, 226));
    const uint32_t lost = mid >= 0 ? static_cast<uint32_t>(wait_retry(ring, mid)) : ~0u;
    char line[112];
    size_t n = usr::append_str(line, 0, lost == 0 ? "[sh] lost_memory OK (perf=" : "[sh] lost_memory FAIL (perf=");
    n = usr::append_str(line, n, lost & 1u ? "FAIL" : "OK");
    n = usr::append_str(line, n, lost & 2u ? " init=FAIL" : " init=OK");
    n = usr::append_str(line, n, lost & 4u ? " blk=FAIL" : " blk=OK");
    n = usr::append_str(line, n, lost & 8u ? " killed=FAIL)\n" : " killed=OK)\n");
    line[n] = '\0';
    sh_print(ring, cons_fd, shm_id, shm_buf, line);

    // Dynamic long-argv spawn (> 128 B and > 15 args) via kSpawnArgv.
    ShText argv_blk;
    size_t pos = 0;
    auto push_arg = [&](const char* s) -> bool {
        const size_t n = usr::cstr_len(s) + 1;
        if (!argv_blk.reserve(pos + n)) return false;
        for (size_t i = 0; i < n; ++i) argv_blk.p[pos + i] = s[i];
        pos += n;
        return true;
    };
    bool built = push_arg("hello");
    for (uint32_t i = 1; i < 24u && built; ++i) {
        char item[32];
        size_t p = usr::append_str(item, 0, "arg");
        p = usr::append_uint(item, p, i);
        p = usr::append_str(item, p, "-0123456789abcdef");
        item[p] = '\0';
        built = push_arg(item);
    }
    int32_t arc = -1;
    if (built) {
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>(kMod),
                                    sizeof(kMod) - 1, 19u | abi::kSpawnArgv, 226);
        sp.aux[0] = reinterpret_cast<uintptr_t>(argv_blk.p);
        sp.aux[1] = pos;
        const int32_t atid = usr::ring_call(ring, sp);
        if (atid >= 0) arc = wait_retry(ring, atid);
    }
    sh_print(ring, cons_fd, shm_id, shm_buf,
             (arc == 0) ? "[sh] dyn_args OK (argc=24 exit=0)\n"
                        : "[sh] dyn_args FAIL\n");
}

[[gnu::noinline]] void run_schedtest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "hello";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 16u, 225));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             (rc == 0) ? "[sh] sched_prio OK (prio=OK aff=OK exit=0)\n"
                       : "[sh] sched_prio FAIL\n");
}

[[gnu::noinline]] void run_nstest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "hello";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 17u, 227));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             (rc == 0) ? "[sh] ns_scale OK (unshare=OK whiteout=OK shm16k=OK exit=0)\n"
                       : "[sh] ns_scale FAIL\n");
}

[[gnu::noinline]] void run_net2test(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    // 1. Verify /dev/urandom returns distinct non-zero 16-byte entropy blocks.
    bool rng_ok = false;
    const int32_t ufd = open_retry(ring, "/dev/urandom", abi::kOpenRead);
    if (ufd >= 0) {
        uint8_t r1[16]{}, r2[16]{};
        const int32_t n1 = usr::p9_read(ring, ufd, r1, sizeof(r1));
        const int32_t n2 = usr::p9_read(ring, ufd, r2, sizeof(r2));
        usr::close(ring, ufd);
        bool nz = false, diff = false;
        for (size_t i = 0; i < 16; ++i) {
            if (r1[i] != 0 || r2[i] != 0) nz = true;
            if (r1[i] != r2[i]) diff = true;
        }
        rng_ok = (n1 == 16 && n2 == 16 && nz && diff);
    }

    // 2. Verify /dev/net/dhcp endpoint.
    bool dhcp_ok = false;
    const int32_t dfd = open_retry(ring, "/dev/net/dhcp", abi::kOpenRead);
    if (dfd >= 0) {
        shm_buf[2560] = '\0';
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dfd), 0, 64, 0, 231);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = shm_id;
        rd.offset = 2560;
        usr::ring_call(ring, rd);
        usr::close(ring, dfd);
        dhcp_ok = usr::starts_with(shm_buf + 2560, "dhcp");
    }

    // 3. Verify concurrent 2-client loopback TCP accept backlog on port 9090.
    auto net_rd = [&](int32_t fd, char* out, size_t cap) {
        shm_buf[2560] = '\0';
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, static_cast<uint32_t>(cap - 1), 0, 232);
        rd.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        rd.aux[0] = shm_id;
        rd.offset = 2560;
        usr::ring_call(ring, rd);
        size_t i = 0;
        while (i + 1 < cap && shm_buf[2560 + i] != '\0') { out[i] = shm_buf[2560 + i]; ++i; }
        out[i] = '\0';
    };
    auto net_wr = [&](int32_t fd, const char* s) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                           reinterpret_cast<uintptr_t>(s),
                                           static_cast<uint32_t>(usr::cstr_len(s)), 0, 233));
    };
    auto make_path = [](char* dst, const char* id, const char* leaf) {
        size_t p = usr::append_str(dst, 0, "/dev/net/tcp/");
        p = usr::append_str(dst, p, id);
        dst[p++] = '/';
        p = usr::append_str(dst, p, leaf);
        dst[p] = '\0';
    };

    bool backlog_ok = false;
    const int32_t l_cl = open_retry(ring, "/dev/net/tcp/clone", abi::kOpenRead);
    const int32_t c1_cl = open_retry(ring, "/dev/net/tcp/clone", abi::kOpenRead);
    const int32_t c2_cl = open_retry(ring, "/dev/net/tcp/clone", abi::kOpenRead);
    if (l_cl >= 0 && c1_cl >= 0 && c2_cl >= 0) {
        char lid[8]{}, c1id[8]{}, c2id[8]{};
        net_rd(l_cl, lid, sizeof(lid));
        net_rd(c1_cl, c1id, sizeof(c1id));
        net_rd(c2_cl, c2id, sizeof(c2id));
        char lp[32], c1p[32], c2p[32];
        make_path(lp, lid, "ctl");
        const int32_t l_ctl = open_retry(ring, lp, abi::kOpenWrite);
        net_wr(l_ctl, "announce 9090");
        usr::close(ring, l_ctl);

        // Connect BOTH clients before accepting either (tests accept_q backlog!).
        make_path(c1p, c1id, "ctl");
        make_path(c2p, c2id, "ctl");
        const int32_t c1_ctl = open_retry(ring, c1p, abi::kOpenWrite);
        const int32_t c2_ctl = open_retry(ring, c2p, abi::kOpenWrite);
        net_wr(c1_ctl, "connect 127.0.0.1!9090");
        net_wr(c2_ctl, "connect 127.0.0.1!9090");
        usr::close(ring, c1_ctl);
        usr::close(ring, c2_ctl);

        // Accept BOTH from backlog!
        make_path(lp, lid, "listen");
        const int32_t l_acc = open_retry(ring, lp, abi::kOpenRead);
        char a1id[8]{}, a2id[8]{};
        net_rd(l_acc, a1id, sizeof(a1id));
        net_rd(l_acc, a2id, sizeof(a2id));
        usr::close(ring, l_acc);

        if (a1id[0] && a2id[0] && !cmd_eq(a1id, a2id)) {
            make_path(c1p, c1id, "data");
            make_path(c2p, c2id, "data");
            const int32_t c1_d = open_retry(ring, c1p, abi::kOpenWrite);
            const int32_t c2_d = open_retry(ring, c2p, abi::kOpenWrite);
            net_wr(c1_d, "C1-OK");
            net_wr(c2_d, "C2-OK");
            usr::close(ring, c1_d);
            usr::close(ring, c2_d);

            char a1p[32], a2p[32], rx1[16]{}, rx2[16]{};
            make_path(a1p, a1id, "data");
            make_path(a2p, a2id, "data");
            const int32_t a1_d = open_retry(ring, a1p, abi::kOpenRead);
            const int32_t a2_d = open_retry(ring, a2p, abi::kOpenRead);
            net_rd(a1_d, rx1, sizeof(rx1));
            net_rd(a2_d, rx2, sizeof(rx2));
            usr::close(ring, a1_d);
            usr::close(ring, a2_d);

            backlog_ok = (rx1[0] == 'C' && rx1[1] == '1' && rx2[0] == 'C' && rx2[1] == '2');

            make_path(a1p, a1id, "ctl");
            make_path(a2p, a2id, "ctl");
            const int32_t a1_c = open_retry(ring, a1p, abi::kOpenWrite);
            const int32_t a2_c = open_retry(ring, a2p, abi::kOpenWrite);
            net_wr(a1_c, "close");
            net_wr(a2_c, "close");
            usr::close(ring, a1_c);
            usr::close(ring, a2_c);
        }
    }
    if (l_cl >= 0) usr::close(ring, l_cl);
    if (c1_cl >= 0) usr::close(ring, c1_cl);
    if (c2_cl >= 0) usr::close(ring, c2_cl);

    sh_print(ring, cons_fd, shm_id, shm_buf,
             (rng_ok && dhcp_ok && backlog_ok)
                 ? "[sh] net2_rng OK (backlog=2 dhcp=OK urandom=OK)\n"
                 : !rng_ok ? "[sh] net2_rng FAIL (urandom)\n" : !dhcp_ok ? "[sh] net2_rng FAIL (dhcp)\n" : "[sh] net2_rng FAIL (backlog)\n");
}

// VM stress (hello mode 20): VA reuse beyond the address space, many mappings, SHM, task cycles, leaks.
[[gnu::noinline]] void run_vmstress(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "hello";
    static char out[160];
    out[0] = '\0';
    int32_t p[2] = {-1, -1};
    int32_t rc = -1;
    if (usr::pipe(ring, p) == 0) {
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>(kMod),
                                    sizeof(kMod) - 1, 20u, 236);
        sp.aux[2] = abi::kSpawnStdio | (0xFFFFULL << 16) | static_cast<uint64_t>(p[1]);
        const int32_t tid = usr::ring_call(ring, sp);
        usr::close(ring, p[1]);
        size_t pos = 0;
        for (int tries = 0; tid >= 0 && tries < 4096 && pos + 1 < sizeof(out); ++tries) {
            const int32_t n = usr::p9_read(ring, p[0], out + pos, sizeof(out) - 1 - pos);
            if (n == abi::kErrAgain) continue;
            if (n <= 0) break;
            pos += static_cast<size_t>(n);
            if (out[pos - 1] == '\n') break;
        }
        out[pos] = '\0';
        usr::close(ring, p[0]);
        if (tid >= 0) rc = wait_retry(ring, tid);
    }
    size_t len = usr::cstr_len(out);
    if (len > 0 && out[len - 1] == '\n') out[--len] = '\0';
    static char line[224];
    size_t pos = 0;
    pos = usr::append_str(line, pos, rc == 0 ? "[sh] vm_stress OK (" : "[sh] vm_stress FAIL (");
    pos = usr::append_str(line, pos, out);
    pos = usr::append_str(line, pos, ")\n");
    line[pos] = '\0';
    sh_print(ring, cons_fd, shm_id, shm_buf, line);
}

[[gnu::noinline]] void run_libctest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "libctest";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 0u, 234));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             (rc == 0) ? "[sh] posix_libc OK (fork_pipe=OK malloc=OK snprintf=OK urandom=OK exit=0)\n"
                       : "[sh] posix_libc FAIL\n");

    static constexpr char kArgs[] = "libctest\0serve";
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>(kMod), sizeof(kMod) - 1,
                                static_cast<uint32_t>(abi::kSpawnArgv) | abi::kSpawnServer, 234);
    sp.aux[0] = reinterpret_cast<uintptr_t>(kArgs), sp.aux[1] = sizeof(kArgs);
    const int32_t srv = usr::ring_call(ring, sp);
    sh_print(ring, cons_fd, shm_id, shm_buf,
             srv == abi::kErrPerm ? "[sh] server_descriptors n/a\n"
             : srv >= 0 && wait_retry(ring, srv) == 0 ? "[sh] server_descriptors OK\n" : "[sh] server_descriptors FAIL\n");
}

[[gnu::noinline]] void run_smttest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "smttest";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 0, 267));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             rc == 0 ? "[sh] smt_place OK\n" : rc == 3 ? "[sh] smt_place n/a\n" : "[sh] smt_place FAIL\n");
}

// Runs a test program without rights, then with those of the shell and the argument "super".
int32_t spawn_plain_and_super(abi::IoRing& ring, const char* mod, uint32_t len, const char* args, size_t args_len) {
    int32_t rc = 0;
    for (uint32_t super = 0; super < 2; ++super) {
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, super ? abi::kCapSuper | abi::kCapSpawn : 0u, reinterpret_cast<uintptr_t>(mod), len,
                                    super ? static_cast<uint32_t>(abi::kSpawnArgv) : 0u, 268);
        if (super) sp.aux[0] = reinterpret_cast<uintptr_t>(args), sp.aux[1] = args_len;
        const int32_t tid = usr::ring_call(ring, sp);
        rc |= (tid >= 0) ? wait_retry(ring, tid) : -1;
    }
    return rc;
}

[[gnu::noinline]] void run_tasktest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "tasktest", kArgs[] = "tasktest\0super";
    const int32_t rc = spawn_plain_and_super(ring, kMod, sizeof(kMod) - 1, kArgs, sizeof(kArgs));
    sh_print(ring, cons_fd, shm_id, shm_buf,
             rc == 0 ? "[sh] many_tasks OK\n" : "[sh] many_tasks FAIL\n");
}

[[gnu::noinline]] void run_filetest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "filetest";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, abi::kCapSpawn,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 0, 268));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             rc == 0 ? "[sh] many_files OK\n" : "[sh] many_files FAIL\n");
}

[[gnu::noinline]] void run_pthreadtest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "threadtest";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 0, 268));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             rc == 0 ? "[sh] pthreads OK\n" : "[sh] pthreads FAIL\n");
}

// Without rights it debugs its own children, with those of the shell also services.
[[gnu::noinline]] void run_debugtest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "debugtest", kArgs[] = "debugtest\0super";
    const int32_t rc = spawn_plain_and_super(ring, kMod, sizeof(kMod) - 1, kArgs, sizeof(kArgs));
    sh_print(ring, cons_fd, shm_id, shm_buf, rc == 0 ? "[sh] debug OK\n" : "[sh] debug FAIL\n");
}

[[gnu::noinline]] void run_waittest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "polltest";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 0, 268));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             rc == 0 ? "[sh] poll_waits OK\n" : "[sh] poll_waits FAIL\n");
}

[[gnu::noinline]] void run_cxxtest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    static constexpr char kMod[] = "cxxtest";
    const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                           reinterpret_cast<uintptr_t>(kMod),
                                                           sizeof(kMod) - 1, 0u, 235));
    const int32_t rc = (tid >= 0) ? wait_retry(ring, tid) : -1;
    sh_print(ring, cons_fd, shm_id, shm_buf,
             (rc == 0) ? "[sh] cxxtest OK (stl=OK streams=OK new=OK ctors=OK exit=0)\n"
                       : "[sh] cxxtest FAIL\n");
}

LoadWindow load_window(abi::IoRing& ring, uint32_t shm_id, const char* shm_buf) {
    static LoadWindow w;
    for (uint32_t bytes = 65536u; !w.va && bytes > 4096u; bytes /= 2u) {
        const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, bytes, 0, 246));
        if (id <= 0) continue;
        if (const uintptr_t va = usr::shm_map(ring, static_cast<uint32_t>(id)))
            w = {static_cast<uint32_t>(id), bytes, 0, reinterpret_cast<const char*>(va)};
        else
            usr::shm_unmap(ring, static_cast<uint32_t>(id));
    }
    return w.va ? w : LoadWindow{shm_id, 1536u, 2560u, shm_buf + 2560};
}

// The debugger may attach to any process; other programs never get kCapSuper from the shell.
uint32_t sh_program_caps(const char* path) { return cmd_eq(path, "/boot/dbg") ? ~0u : 0u; }

[[gnu::noinline]] int32_t spawn_file_elf_bg(abi::IoRing& ring, uint32_t shm_id, char* shm_buf,
                                            const char* path, const char* args,
                                            int32_t infile, int32_t outfile, size_t argv_bytes,
                                            int32_t errfile) {
    abi::StatInfo st{};
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                                static_cast<uint32_t>(usr::cstr_len(path)), 0, 248);
    sq.aux[0] = reinterpret_cast<uintptr_t>(&st);
    const int32_t sr = ring_call_retry(ring, sq);
    if (sr != 0 || st.kind != 1 || st.size < 52 || st.size > 0xFFFFF000ULL) return -1;
    const size_t total = static_cast<size_t>(st.size);
    const size_t map_len = (total + 4095u) & ~size_t(4095u);
    uint64_t mapped_va = 0;
    abi::Sqe msq = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(map_len),
                                 abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 247);
    msq.aux[0] = reinterpret_cast<uintptr_t>(&mapped_va);
    if (usr::ring_call(ring, msq) != 0 || mapped_va == 0) return -1;
    uint8_t* elf_buf = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(mapped_va));
    const int32_t rfd = open_retry(ring, path, abi::kOpenRead);
    if (rfd < 0) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va, static_cast<uint32_t>(map_len), 0, 251));
        return -1;
    }
    const LoadWindow win = load_window(ring, shm_id, shm_buf);
    size_t rtot = 0;
    while (rtot < total) {
        const size_t chunk = (total - rtot > win.bytes) ? win.bytes : (total - rtot);
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(rfd),
                                    0, static_cast<uint32_t>(chunk), 0, 249);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = win.id;
        rd.offset = win.off;
        rd.aux[1] = rtot;
        int32_t n = ring_call_retry(ring, rd);
        if (n <= 0) break;
        for (int32_t i = 0; i < n; ++i) elf_buf[rtot + static_cast<size_t>(i)] = static_cast<uint8_t>(win.va[i]);
        rtot += static_cast<size_t>(n);
    }
    usr::close(ring, rfd);
    if (rtot != total) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va, static_cast<uint32_t>(map_len), 0, 251));
        return -1;
    }
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, sh_program_caps(path),
                                reinterpret_cast<uintptr_t>(elf_buf),
                                static_cast<uint32_t>(rtot),
                                2u | abi::kSpawnElfBuf, 250);
    if (argv_bytes) sp.op_flags |= abi::kSpawnArgv;
    if (args != nullptr && (args[0] != '\0' || argv_bytes)) {
        sp.aux[0] = reinterpret_cast<uintptr_t>(args);
        sp.aux[1] = argv_bytes ? argv_bytes : usr::cstr_len(args);
    }
    if (infile >= 0 || outfile >= 0 || errfile >= 0) sp.aux[2] = abi::spawn_stdio(infile, outfile, errfile);
    const int32_t tid = usr::ring_call(ring, sp);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, mapped_va, static_cast<uint32_t>(map_len), 0, 251));
    return tid;
}

[[gnu::noinline]] int32_t exec_file_elf(abi::IoRing& ring, uint32_t shm_id, char* shm_buf,
                                        const char* path, const char* args,
                                        char* out_buf, size_t out_cap, const char* input) {
    int32_t p[2] = {-1, -1};
    const bool capture = (out_buf != nullptr && out_cap > 0);
    if (capture) {
        out_buf[0] = '\0';
        if (usr::pipe(ring, p) != 0) return -1;
    }
    int32_t in[2] = {-1, -1};
    if (input) {
        // Short command scripts fit in a single write before launching the reader.
        const uint32_t len = static_cast<uint32_t>(usr::cstr_len(input));
        if (usr::pipe(ring, in) != 0 ||
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(in[1]),
                                               reinterpret_cast<uintptr_t>(input), len, 0, 250)) != static_cast<int32_t>(len)) {
            if (in[0] >= 0) { usr::close(ring, in[0]); usr::close(ring, in[1]); }
            if (capture) { usr::close(ring, p[0]); usr::close(ring, p[1]); }
            return -1;
        }
        usr::close(ring, in[1]);
    }
    const int32_t tid = spawn_file_elf_bg(ring, shm_id, shm_buf, path, args, input ? in[0] : g_std[0],
                                          capture ? p[1] : g_std[1], 0, g_std[2]);
    if (input) usr::close(ring, in[0]);
    if (capture) usr::close(ring, p[1]);
    if (tid < 0) {
        if (capture) usr::close(ring, p[0]);
        return -1;
    }
    if (capture) {
        size_t got = 0;
        int again = 0;
        // Retain a bounded prefix, but drain through EOF so the child can finish writing.
        char discard[128];
        for (;;) {
            const size_t room = out_cap - 1 - got;
            const int32_t n = usr::read(ring, p[0], room ? out_buf + got : discard,
                                        room ? room : sizeof(discard));
            if (n == abi::kErrAgain) {
                if (++again >= 20000) break;
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 251));
                continue;
            }
            if (n <= 0) break;
            again = 0;
            if (room) got += static_cast<size_t>(n);
        }
        out_buf[got] = '\0';
        usr::close(ring, p[0]);
    }
    if (!capture) sh_set_fg_pid(ring, tid);
    const int32_t rc = wait_retry(ring, tid);
    if (!capture) sh_set_fg_pid(ring, 0);
    return rc;
}

[[gnu::noinline]] void run_ext2test(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    // 1. Start ext2-srv via /proc/svc service manager.
    const int32_t sfd = usr::p9_open(ring, "/proc/svc", abi::kOpenWrite);
    if (sfd >= 0) {
        static constexpr char kStart[] = "start ext2-srv";
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(sfd),
                                           reinterpret_cast<uintptr_t>(kStart), sizeof(kStart) - 1, 0, 235));
        usr::close(ring, sfd);
    }

    // 2. Read host-created /etc/hello.txt (from mke2fs -d or diskless TFTP ext2-net.img).
    int32_t hfd = abi::kErrNoEnt;
    for (int tries = 0; tries < 200 && hfd < 0; ++tries) {
        hfd = usr::p9_open(ring, "/etc/hello.txt", abi::kOpenRead);
        if (hfd < 0) {
            if (tries < 30) {
                usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 236));
            } else {
                (void)ring_call_retry(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 20u, 236));
            }
        }
    }
    bool host_ok = false;
    if (hfd >= 0) {
        shm_buf[2560] = '\0';
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(hfd), 0, 64, 0, 237);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = shm_id;
        rd.offset = 2560;
        (void)ring_call_retry(ring, rd);
        usr::close(ring, hfd);
        host_ok = (shm_buf[2560] == 'h' && shm_buf[2571] == 'r' && shm_buf[2582] == 'e' && shm_buf[2585] == '2');
    }

    // 3. mkdir /work, write & read back /work/note.txt, stat it, create & unlink tmp.txt.
    static constexpr char kDir[]  = "/work";
    static constexpr char kNote[] = "/work/note.txt";
    static constexpr char kTmp[]  = "/work/tmp.txt";
    static constexpr char kBody[] = "written-by-krnl-ext2";
    // What an earlier boot of the same image left there.
    static constexpr const char* kStale[] = {"/work/note2.txt", kNote, kTmp};
    for (const char* stale : kStale) (void)unlink_retry(ring, stale);
    (void)ring_call_retry(ring, usr::make_sqe(abi::OpCode::kUnlink, 0, reinterpret_cast<uintptr_t>(kDir), sizeof(kDir) - 1,
                                              abi::kUnlinkDir, 237));
    int32_t mr = ring_call_retry(ring, usr::make_sqe(abi::OpCode::kMkdir, 0, reinterpret_cast<uintptr_t>(kDir),
                                                sizeof(kDir) - 1, 0, 237));
    const bool mkdir_ok = (mr == 0);

    bool wr_ok = false;
    const int32_t nfd = open_retry(ring, kNote, abi::kOpenWrite | abi::kOpenCreate);
    if (nfd >= 0) {
        for (size_t i = 0; i < sizeof(kBody) - 1; ++i) shm_buf[2560 + i] = kBody[i];
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(nfd),
                                    0, sizeof(kBody) - 1, 0, 238);
        wr.flags = abi::kSqeFlagShm;
        wr.aux[0] = shm_id;
        wr.offset = 2560;
        (void)ring_call_retry(ring, wr);
        usr::close(ring, nfd);

        const int32_t rfd = open_retry(ring, kNote, abi::kOpenRead);
        if (rfd >= 0) {
            shm_buf[2560] = '\0';
            abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(rfd), 0, 64, 0, 239);
            rd.flags = abi::kSqeFlagShm;
            rd.aux[0] = shm_id;
            rd.offset = 2560;
            (void)ring_call_retry(ring, rd);
            usr::close(ring, rfd);
            wr_ok = (shm_buf[2560] == 'w' && shm_buf[2571] == 'k' && shm_buf[2576] == 'e' && shm_buf[2579] == '2');
        }
    }

    bool unlink_ok = false;
    const int32_t tfd = open_retry(ring, kTmp, abi::kOpenWrite | abi::kOpenCreate);
    if (tfd >= 0) {
        usr::close(ring, tfd);
        const int32_t ur = unlink_retry(ring, kTmp);
        const int32_t chk = open_retry(ring, kTmp, abi::kOpenRead);
        unlink_ok = (ur == 0 && chk == abi::kErrNoEnt);
    }

    // 4. Rename /work/note.txt -> /work/note2.txt and verify readback.
    static constexpr char kNote2[] = "/work/note2.txt";
    bool rename_ok = false;
    {
        abi::Sqe rn = usr::make_sqe(abi::OpCode::kRename, 0, reinterpret_cast<uintptr_t>(kNote),
                                    sizeof(kNote) - 1, 0, 240);
        rn.aux[0] = reinterpret_cast<uintptr_t>(kNote2);
        rn.aux[1] = sizeof(kNote2) - 1;
        int32_t rr = ring_call_retry(ring, rn);
        if (rr == 0 && open_retry(ring, kNote, abi::kOpenRead) == abi::kErrNoEnt) {
            const int32_t r2 = open_retry(ring, kNote2, abi::kOpenRead);
            if (r2 >= 0) {
                shm_buf[2560] = '\0';
                abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(r2), 0, 64, 0, 241);
                rd.flags = abi::kSqeFlagShm;
                rd.aux[0] = shm_id;
                rd.offset = 2560;
                (void)ring_call_retry(ring, rd);
                usr::close(ring, r2);
                rename_ok = (shm_buf[2560] == 'w' && shm_buf[2579] == '2');
            }
            // Verify O_TRUNC on /work/note2.txt: truncate 20B -> 8B ("trunc-ok").
            const int32_t tf = open_retry(ring, kNote2, abi::kOpenWrite | abi::kOpenTrunc);
            if (tf >= 0) {
                static constexpr char kTr[] = "trunc-ok";
                for (size_t i = 0; i < 8; ++i) shm_buf[2560 + i] = kTr[i];
                abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(tf), 0, 8, 0, 241);
                wr.flags = abi::kSqeFlagShm;
                wr.aux[0] = shm_id;
                wr.offset = 2560;
                (void)ring_call_retry(ring, wr);
                usr::close(ring, tf);
                const int32_t r3 = open_retry(ring, kNote2, abi::kOpenRead);
                if (r3 >= 0) {
                    shm_buf[2560] = '\0';
                    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(r3), 0, 64, 0, 241);
                    rd.flags = abi::kSqeFlagShm;
                    rd.aux[0] = shm_id;
                    rd.offset = 2560;
                    (void)ring_call_retry(ring, rd);
                    usr::close(ring, r3);
                    if (shm_buf[2560] != 't' || shm_buf[2567] != 'k' || shm_buf[2568] != '\0') rename_ok = false;
                } else {
                    rename_ok = false;
                }
            } else {
                rename_ok = false;
            }
        }
    }

    // 5. Copy >12 KiB ELF (/boot/hello -> /bin/hello) using single-indirect blocks and execute it!
    static constexpr char kBinDir[]   = "/bin";
    static constexpr char kBinHello[] = "/bin/hello";
    {
        (void)ring_call_retry(ring, usr::make_sqe(abi::OpCode::kMkdir, 0,
                                                    reinterpret_cast<uintptr_t>(kBinDir),
                                                    sizeof(kBinDir) - 1, 0, 242));
    }
    size_t total = 0;
    bool cp_ok = false;
    {
        const int32_t sfd = open_retry(ring, "/boot/hello", abi::kOpenRead);
        const int32_t dfd = open_retry(ring, kBinHello, abi::kOpenWrite | abi::kOpenCreate);
        if (sfd >= 0 && dfd >= 0) {
            cp_ok = true;
            for (;;) { // to the end of the file, whatever size hello has
                abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(sfd),
                                            reinterpret_cast<uintptr_t>(shm_buf + 2560),
                                            1536, 0, 243);
                rd.aux[1] = total;
                const int32_t n = usr::ring_call(ring, rd);
                if (n <= 0) break;
                abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(dfd),
                                            0, static_cast<uint32_t>(n), 0, 244);
                wr.flags = abi::kSqeFlagShm;
                wr.aux[0] = shm_id;
                wr.offset = 2560;
                wr.aux[1] = total;
                int32_t r = ring_call_retry(ring, wr);
                if (r < 0) { cp_ok = false; break; }
                abi::StatInfo dst_st{};
                abi::Sqe sq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(kBinHello),
                                            sizeof(kBinHello) - 1, 0, 244);
                sq.aux[0] = reinterpret_cast<uintptr_t>(&dst_st);
                (void)ring_call_retry(ring, sq);
                total += static_cast<size_t>(n);
            }
        }
        if (sfd >= 0) usr::close(ring, sfd);
        if (dfd >= 0) usr::close(ring, dfd);
    }
    int32_t exec_rc = -1;
    if (cp_ok && total > 12288) {
        uint8_t* elf_buf = static_cast<uint8_t*>(usr::malloc(total));
        const int32_t rfd = elf_buf ? open_retry(ring, kBinHello, abi::kOpenRead) : -1;
        size_t rtot = 0;
        if (rfd >= 0) {
            while (rtot < total) {
                const size_t chunk = (total - rtot > 1536) ? 1536 : (total - rtot);
                abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(rfd),
                                            0, static_cast<uint32_t>(chunk), 0, 245);
                rd.flags = abi::kSqeFlagShm;
                rd.aux[0] = shm_id;
                rd.offset = 2560;
                rd.aux[1] = rtot;
                int32_t n = ring_call_retry(ring, rd);
                if (n <= 0) break;
                for (int32_t i = 0; i < n; ++i) elf_buf[rtot + static_cast<size_t>(i)] = static_cast<uint8_t>(shm_buf[2560 + i]);
                rtot += static_cast<size_t>(n);
            }
            usr::close(ring, rfd);
        }
        if (rtot == total) {
            const int32_t tid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                                   reinterpret_cast<uintptr_t>(elf_buf),
                                                                   static_cast<uint32_t>(rtot),
                                                                   2u | abi::kSpawnElfBuf, 246));
            if (tid >= 0) exec_rc = wait_retry(ring, tid);
        }
        if (elf_buf) usr::free(elf_buf);
    }

    // 6. Verify MBR partition device /dev/blk0p2 (when real VirtIO disk is present).
    bool mbr_ok = true;
    bool bin_ok = true;
    char bin_fail[256]{};
    auto passed = [&](bool ok, const char* name) { // or its name goes into bin_fail
        const size_t at = usr::cstr_len(bin_fail);
        if (!ok && at + usr::cstr_len(name) < sizeof(bin_fail)) bin_fail[usr::append_str(bin_fail, at, name)] = '\0';
        return ok;
    };
    {
        const int32_t p2 = usr::p9_open(ring, "/dev/blk0p2", abi::kOpenRead);
        if (p2 >= 0) {
            abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(p2), 0, 512, 0, 247);
            rd.flags = abi::kSqeFlagShm;
            rd.aux[0] = shm_id;
            rd.offset = 2560;
            rd.aux[1] = 1024u; // ext2 superblock at byte offset 1024 (sector 2) inside partition
            int32_t pn = ring_call_retry(ring, rd);
            usr::close(ring, p2);
            // Verify ext2 magic 0xEF53 at offset 56 of superblock.
            mbr_ok = (pn >= 0 &&
                      static_cast<uint8_t>(shm_buf[2560 + 56]) == 0x53u &&
                      static_cast<uint8_t>(shm_buf[2560 + 57]) == 0xEFu);

            // 7. Execute disk-backed POSIX libc utilities from /bin/{cat,ls,lspci}.
            char cap[256]{};
            const int32_t cat_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                 "/bin/cat /etc/hostname", cap, sizeof(cap));
            const bool cat_ok = (cat_rc == 0 && usr::starts_with(cap, "krnl"));

            static char lscap[1024];
            const int32_t ls_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/ls",
                                                "/bin/ls /bin", lscap, sizeof(lscap));
            auto has_sub = [](const char* h, const char* n) -> bool {
                const size_t nl = usr::cstr_len(n);
                for (size_t i = 0; h[i] != '\0'; ++i) {
                    size_t j = 0;
                    while (j < nl && h[i + j] == n[j]) ++j;
                    if (j == nl) return true;
                }
                return false;
            };
            const bool ls_ok = (ls_rc == 0 && has_sub(lscap, "cat") && has_sub(lscap, "ls") && has_sub(lscap, "lspci"));

            char pcicap[256]{};
            const int32_t pci_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/lspci",
                                                 "/bin/lspci", pcicap, sizeof(pcicap));
            const bool pci_ok = (pci_rc == 0 && pcicap[0] != '\0');

            // 8. Fetch /etc/hello.txt from the disk-backed httpd and check the port in /etc/rc.
            bool srv_ok = false;
            const int32_t hpid = spawn_file_elf_bg(ring, shm_id, shm_buf, "/bin/httpd",
                                                   "/bin/httpd 8082 --once");
            if (hpid > 0) {
                (void)ring_call_retry(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 30, 252));
                char httpcap[256]{};
                const int32_t get_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/httpget",
                                                     "/bin/httpget 127.0.0.1 8082 /etc/hello.txt",
                                                     httpcap, sizeof(httpcap));
                // Without a client (no httpget on arches without rivr tools) httpd --once would wait forever.
                if (get_rc != 0) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, static_cast<uint32_t>(hpid), 0, 0, abi::kSigKill, 253));
                const int32_t hrc = wait_retry(ring, hpid);
                char rccap[128]{};
                const int32_t rc_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                    "/bin/cat /etc/rc", rccap, sizeof(rccap));
                srv_ok = (get_rc == 0 && hrc == 0 && rc_rc == 0 &&
                          has_sub(httpcap, "HTTP/1.0 200 OK") && has_sub(httpcap, "Content-Length: 27\r\n") &&
                          has_sub(httpcap, "hello from real Linux ext2!") &&
                          has_sub(rccap, "httpd_port=8082"));
            }
            // 9. Disk-backed POSIX /bin/ed interactive/scripted line editor on the disk.
            char edcap[128]{};
            const int32_t ed_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/ed",
                                                "/bin/ed -s", edcap, sizeof(edcap),
                                                "a\nalpha\nbeta\n.\n2c\nkrnl\n.\n1,2p\nw /edtest.txt\nq\n");
            char ed2cap[128]{};
            const int32_t ed2_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/ed",
                                                 "/bin/ed -s /edtest.txt", ed2cap, sizeof(ed2cap),
                                                 "1c\nhello\n.\n1,2p\nw\nq\n");
            char edcat[128]{};
            const int32_t edcat_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                   "/bin/cat /edtest.txt",
                                                   edcat, sizeof(edcat));
            static constexpr char kEdTest[] = "/edtest.txt";
            (void)unlink_retry(ring, kEdTest);
            const bool ed_ok = (ed_rc == 0 && ed2_rc == 0 && edcat_rc == 0 &&
                                has_sub(edcap, "alpha\nkrnl\n") &&
                                has_sub(ed2cap, "hello\nkrnl\n") &&
                                has_sub(edcat, "hello\nkrnl\n"));

            // 10. Disk-backed POSIX /bin/fetch HTTP download directly to /fetched.txt.
            bool fetch_ok = false;
            const int32_t fpid = spawn_file_elf_bg(ring, shm_id, shm_buf, "/bin/httpd",
                                                   "/bin/httpd 8083 --once");
            if (fpid > 0) {
                // httpd listens some time after its spawn: retry a refused connect (exit 7), bounded, to tell that from a failure.
                static constexpr int32_t kNoConnection = 7;
                static constexpr uint32_t kFetchTries = 50;
                char fcap[128]{};
                int32_t frc = -1;
                uint32_t tries = 0;
                while (tries < kFetchTries) {
                    ++tries;
                    fcap[0] = '\0';
                    frc = exec_file_elf(ring, shm_id, shm_buf, "/bin/fetch",
                                        "/bin/fetch http://localhost:8083/etc/hello.txt -o /fetched.txt",
                                        fcap, sizeof(fcap));
                    if (frc != kNoConnection) break;
                    (void)ring_call_retry(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 10, 253));
                }
                if (frc == kNoConnection) {
                    char msg[64] = "[sh] fetch: httpd not listening after ";
                    size_t n = usr::append_uint(msg, usr::cstr_len(msg), tries);
                    static constexpr char kTail[] = " tries\n";
                    for (size_t i = 0; i < sizeof(kTail); ++i) msg[n + i] = kTail[i];
                    sh_print(ring, cons_fd, shm_id, shm_buf, msg);
                }
                if (frc != 0) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, static_cast<uint32_t>(fpid), 0, 0, abi::kSigKill, 254));
                const int32_t hrc2 = wait_retry(ring, fpid);
                char fcat[128]{};
                const int32_t fcat_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                      "/bin/cat /fetched.txt",
                                                      fcat, sizeof(fcat));
                static constexpr char kFetched[] = "/fetched.txt";
                (void)unlink_retry(ring, kFetched);
                fetch_ok = (frc == 0 && hrc2 == 0 && fcat_rc == 0 &&
                            has_sub(fcap, "fetch: 27 bytes -> /fetched.txt") &&
                            has_sub(fcat, "hello from real Linux ext2!"));
            }

            // 11. Exercise ext2 double-indirect block (i_block[13]) at offset 272 KiB (lbn=272), read back, unlink.
            bool dind_ok = false;
            {
                static constexpr char kBigPath[] = "/dind.bin";
                static constexpr char kMagic[] = "DIND-OK!";
                int32_t dfd = open_retry(ring, kBigPath, abi::kOpenWrite | abi::kOpenCreate | abi::kOpenTrunc);
                if (dfd >= 0) {
                    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(dfd),
                                                reinterpret_cast<uintptr_t>(kMagic), sizeof(kMagic) - 1, 0, 254);
                    wr.aux[1] = 272u * 1024u; // Logical block 272 -> i_block[13] double-indirect
                    int32_t wn = ring_call_retry(ring, wr);
                    usr::close(ring, dfd);
                    int32_t rfd = open_retry(ring, kBigPath, abi::kOpenRead);
                    if (rfd >= 0) {
                        shm_buf[2560] = '\0';
                        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(rfd), 0,
                                                    static_cast<uint32_t>(sizeof(kMagic) - 1), 0, 255);
                        rd.flags = abi::kSqeFlagShm;
                        rd.aux[0] = shm_id;
                        rd.offset = 2560;
                        rd.aux[1] = 272u * 1024u;
                        int32_t rn = ring_call_retry(ring, rd);
                        usr::close(ring, rfd);
                        dind_ok = (wn == static_cast<int32_t>(sizeof(kMagic) - 1) &&
                                   rn == static_cast<int32_t>(sizeof(kMagic) - 1) &&
                                   usr::starts_with(shm_buf + 2560, "DIND") &&
                                   shm_buf[2567] == '!');
                    }
                    (void)unlink_retry(ring, kBigPath);
                }
            }

            // 12. External /bin/* stdout redirection ("lspci > /pci.txt") + pipeline ("ls /bin | grep fetch").
            bool redir_ok = false;
            {
                run_cmd_chain(ring, cons_fd, 0, shm_id, shm_buf, "lspci > /pci.txt");
                char pcat[128]{};
                const int32_t pc_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                    "/bin/cat /pci.txt", pcat, sizeof(pcat));
                static constexpr char kPciTmp[] = "/pci.txt";
                (void)unlink_retry(ring, kPciTmp);

                run_cmd_chain(ring, cons_fd, 0, shm_id, shm_buf, "ls /bin | grep fetch > /pipe.txt");
                char pipecat[128]{};
                const int32_t pp_rc = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                    "/bin/cat /pipe.txt", pipecat, sizeof(pipecat));
                static constexpr char kPipeTmp[] = "/pipe.txt";
                (void)unlink_retry(ring, kPipeTmp);
                bool has_fetch = false;
                for (size_t i = 0; pipecat[i] != '\0'; ++i) {
                    if (pipecat[i] == 'f' && pipecat[i + 1] == 'e' && pipecat[i + 2] == 't' &&
                        pipecat[i + 3] == 'c' && pipecat[i + 4] == 'h') {
                        has_fetch = true;
                        break;
                    }
                }
                redir_ok = (pc_rc == 0 && pcat[0] != '\0' && pp_rc == 0 && has_fetch);
            }

            // 13. POSIX /bin/* coreutils E2E: mkdir, cp, mv, grep, wc, rm.
            bool cu_ok = false;
            {
                const int32_t r1 = exec_file_elf(ring, shm_id, shm_buf, "/bin/mkdir", "/bin/mkdir /cu", nullptr, 0);
                const int32_t r2 = exec_file_elf(ring, shm_id, shm_buf, "/bin/cp", "/bin/cp /etc/hello.txt /cu/a", nullptr, 0);
                const int32_t r3 = exec_file_elf(ring, shm_id, shm_buf, "/bin/mv", "/bin/mv /cu/a /cu/b", nullptr, 0);
                char gout[64]{}, wout[64]{};
                const int32_t r4 = exec_file_elf(ring, shm_id, shm_buf, "/bin/grep", "/bin/grep ext2 /cu/b", gout, sizeof(gout));
                const int32_t r5 = exec_file_elf(ring, shm_id, shm_buf, "/bin/wc", "/bin/wc /cu/b", wout, sizeof(wout));
                const int32_t r6 = exec_file_elf(ring, shm_id, shm_buf, "/bin/rm", "/bin/rm /cu/b", nullptr, 0);
                static constexpr char kCuDir[] = "/cu";
                (void)unlink_retry(ring, kCuDir);
                cu_ok = (r1 == 0 && r2 == 0 && r3 == 0 && r4 == 0 && r5 == 0 && r6 == 0 &&
                         gout[0] != '\0' && cmd_eq(wout, " 0  5 27 /cu/b\n"));
            }

            // 14. ext2-srv symlinks, chmod permissions, stat, and fsync via POSIX /bin/{ln,chmod,stat,sync}.
            bool ext2_meta_ok = false;
            {
                bool sym_ok = false;
                if (exec_file_elf(ring, shm_id, shm_buf, "/bin/ln",
                                  "/bin/ln -s /etc/hello.txt /link.txt", nullptr, 0) == 0) {
                    char lcat[64]{}, lstat[64]{};
                    const int32_t lrc = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                      "/bin/cat /link.txt", lcat, sizeof(lcat));
                    const int32_t src = exec_file_elf(ring, shm_id, shm_buf, "/bin/stat",
                                                      "/bin/stat -L -c %F /link.txt", lstat, sizeof(lstat));
                    sym_ok = (lrc == 0 && src == 0 &&
                              starts_with(lcat, "hello from real Linux ext2!") &&
                              str_contains(lstat, "regular file"));
                    static constexpr char kLnk[] = "/link.txt";
                    (void)unlink_retry(ring, kLnk);
                }
                bool perm_ok = false;
                write_path(ring, shm_id, shm_buf, "/perm.txt", "ro-test", false);
                if (exec_file_elf(ring, shm_id, shm_buf, "/bin/chmod",
                                  "/bin/chmod 0444 /perm.txt", nullptr, 0) == 0) {
                    const bool denied = !user_may_open(ring, "/perm.txt", abi::kOpenWrite) && user_may_open(ring, "/perm.txt", abi::kOpenRead);
                    const bool restored = (exec_file_elf(ring, shm_id, shm_buf, "/bin/chmod",
                                                         "/bin/chmod 0666 /perm.txt", nullptr, 0) == 0);
                    perm_ok = denied && restored && user_may_open(ring, "/perm.txt", abi::kOpenWrite);
                }
                static constexpr char kPerm[] = "/perm.txt";
                (void)unlink_retry(ring, kPerm);
                const bool sync_ok = (exec_file_elf(ring, shm_id, shm_buf, "/bin/sync",
                                                    "/bin/sync", nullptr, 0) == 0);
                char df_out[192]{};
                const bool df_ok = (exec_file_elf(ring, shm_id, shm_buf, "/bin/df",
                                                  "/bin/df /", df_out, sizeof(df_out)) == 0 &&
                                    str_contains(df_out, "1K-blocks") && str_contains(df_out, "% /\n") &&
                                    exec_file_elf(ring, shm_id, shm_buf, "/bin/df",
                                                  "/bin/df -i /", df_out, sizeof(df_out)) == 0 &&
                                    str_contains(df_out, "Inodes") && str_contains(df_out, "% /\n"));
                static char if_out[640];
                char pg_out[128]{};
                const bool net_tools_ok = (exec_file_elf(ring, shm_id, shm_buf, "/bin/ifconfig",
                                                         "/bin/ifconfig eth0 add 192.0.2.1/24", if_out, sizeof(if_out)) == 0 &&
                                           exec_file_elf(ring, shm_id, shm_buf, "/bin/ifconfig",
                                                         "/bin/ifconfig eth0", if_out, sizeof(if_out)) == 0 &&
                                           str_contains(if_out, "inet 10.0.2.15/24 dhcp") && str_contains(if_out, "inet 192.0.2.1/24 static") &&
                                           exec_file_elf(ring, shm_id, shm_buf, "/bin/ifconfig",
                                                         "/bin/ifconfig eth0 del 192.0.2.1/24", if_out, sizeof(if_out)) == 0 &&
                                           exec_file_elf(ring, shm_id, shm_buf, "/bin/ping",
                                                         "/bin/ping gateway", pg_out, sizeof(pg_out)) == 0 &&
                                           str_contains(pg_out, "10.0.2.2 icmp_echo_reply"));
                bool sort_ok = false;
                {
                    write_path(ring, shm_id, shm_buf, "/s.txt", "c\na\nb\na\n", false);
                    run_cmd_chain(ring, cons_fd, 0, shm_id, shm_buf, "cat /s.txt | sort | uniq > /su.txt");
                    char su[32]{};
                    const int32_t surc = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                       "/bin/cat /su.txt", su, sizeof(su));
                    static constexpr char kSTmp[] = "/s.txt";
                    static constexpr char kSuTmp[] = "/su.txt";
                    (void)unlink_retry(ring, kSTmp);
                    (void)unlink_retry(ring, kSuTmp);
                    sort_ok = (surc == 0 && cmd_eq(su, "a\nb\nc\n"));
                }
                bool sig_job_ok = false;
                {
                    char ps_out[128]{};
                    const bool ps_ok = (exec_file_elf(ring, shm_id, shm_buf, "/bin/ps",
                                                      "/bin/ps -p 0 -o comm --no-headers",
                                                      ps_out, sizeof(ps_out)) == 0 &&
                                        cmd_eq(ps_out, "init\n"));
                    static constexpr char kHMod[] = "hello";
                    const int32_t jpid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSpawn, 0,
                                                                            reinterpret_cast<uintptr_t>(kHMod),
                                                                            sizeof(kHMod) - 1, 6u, 257));
                    bool stop_ok = false, cont_ok = false;
                    if (jpid > 0) {
                        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, static_cast<uint32_t>(jpid),
                                                           0, 0, abi::kSigTstp, 258));
                        char spath[32]{};
                        size_t sp = usr::append_str(spath, 0, "/proc/");
                        sp = usr::append_uint(spath, sp, static_cast<uint64_t>(jpid));
                        sp = usr::append_str(spath, sp, "/status");
                        spath[sp] = '\0';
                        const int32_t sfd = usr::p9_open(ring, spath, abi::kOpenRead);
                        if (sfd >= 0) {
                            char sbuf[96]{};
                            const int32_t sn = usr::p9_read(ring, sfd, sbuf, sizeof(sbuf) - 1);
                            usr::close(ring, sfd);
                            if (sn > 0) { sbuf[sn] = '\0'; stop_ok = str_contains(sbuf, "state=T"); }
                        }
                        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, static_cast<uint32_t>(jpid),
                                                           0, 0, abi::kSigCont, 259));
                        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSignal, static_cast<uint32_t>(jpid),
                                                           0, 0, abi::kSigTerm, 260));
                        cont_ok = (wait_retry(ring, jpid) == static_cast<int32_t>(128 + abi::kSigTerm));
                    }
                    sig_job_ok = (ps_ok && stop_ok && cont_ok);
                }
                // Sparse triple-indirect block (i_block[14]) E2E check: lbn = 12 + 256 + 65536 + 1 = 65805.
                bool tind_ok = false;
                {
                    static constexpr char kTindPath[] = "/tind.bin";
                    static constexpr char kTMagic[] = "TIND-OK!";
                    int32_t tfd = open_retry(ring, kTindPath, abi::kOpenWrite | abi::kOpenCreate | abi::kOpenTrunc);
                    if (tfd >= 0) {
                        const uint64_t toff = 65805ULL * 1024ULL;
                        abi::Sqe tw = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(tfd),
                                                    reinterpret_cast<uintptr_t>(kTMagic), sizeof(kTMagic) - 1, 0, 254);
                        tw.aux[1] = toff;
                        int32_t wn = ring_call_retry(ring, tw);
                        usr::close(ring, tfd);
                        int32_t rfd = open_retry(ring, kTindPath, abi::kOpenRead);
                        if (rfd >= 0) {
                            shm_buf[2560] = '\0';
                            abi::Sqe tr = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(rfd), 0,
                                                        static_cast<uint32_t>(sizeof(kTMagic) - 1), 0, 255);
                            tr.flags = abi::kSqeFlagShm;
                            tr.aux[0] = shm_id;
                            tr.offset = 2560;
                            tr.aux[1] = toff;
                            int32_t rn = ring_call_retry(ring, tr);
                            usr::close(ring, rfd);
                            tind_ok = (wn == 8 && rn == 8 &&
                                       usr::starts_with(shm_buf + 2560, "TIN") && shm_buf[2567] == '!');
                        }
                        (void)unlink_retry(ring, kTindPath);
                    }
                }
                // /bin/{touch,date,uname} + ext2 RTC timestamp E2E check.
                bool tdu_ok = false;
                {
                    char dout[64]{}, uout[64]{};
                    const int32_t trc = exec_file_elf(ring, shm_id, shm_buf, "/bin/touch",
                                                      "/bin/touch /touched.txt", nullptr, 0);
                    const int32_t drc = exec_file_elf(ring, shm_id, shm_buf, "/bin/date",
                                                      "/bin/date +epoch=%s", dout, sizeof(dout));
                    const int32_t urc = exec_file_elf(ring, shm_id, shm_buf, "/bin/uname",
                                                      "/bin/uname -srm", uout, sizeof(uout));
                    static constexpr char kTouchPath[] = "/touched.txt";
                    (void)unlink_retry(ring, kTouchPath);
                    tdu_ok = (trc == 0 && drc == 0 && urc == 0 &&
                              starts_with(dout, "epoch=") && starts_with(uout, "krnl 0.16 "));
                }
                // /bin/{dmesg,top,free} + /dev/acpi E2E check.
                bool diag_ok = false;
                {
                    char dm[64]{}, tp[64]{}, fr[64]{}, ac[128]{};
                    const int32_t dmr = exec_file_elf(ring, shm_id, shm_buf, "/bin/dmesg",
                                                      "/bin/dmesg", dm, sizeof(dm));
                    const int32_t tpr = exec_file_elf(ring, shm_id, shm_buf, "/bin/top",
                                                      "/bin/top -b -n 1", tp, sizeof(tp));
                    const int32_t frr = exec_file_elf(ring, shm_id, shm_buf, "/bin/free",
                                                      "/bin/free", fr, sizeof(fr));
                    const int32_t afd = usr::p9_open(ring, "/dev/acpi", abi::kOpenRead);
                    bool acpi_ok = afd == abi::kErrNoEnt; // a machine without ACPI
                    if (afd >= 0) {
                        const int32_t an = usr::p9_read(ring, afd, ac, sizeof(ac) - 1);
                        usr::close(ring, afd);
                        if (an > 0) {
                            ac[an] = '\0';
                            acpi_ok = starts_with(ac, "acpi=");
                            if (starts_with(ac, "acpi=ok")) {
                                sh_print(ring, cons_fd, shm_id, shm_buf, "[sh] ");
                                sh_print(ring, cons_fd, shm_id, shm_buf, ac);
                            }
                        }
                    }
                    bool vdev_ok = false;
                    {
                        const int32_t nfd = usr::p9_open(ring, "/dev/null", abi::kOpenRead | abi::kOpenWrite);
                        const int32_t zfd = usr::p9_open(ring, "/dev/zero", abi::kOpenRead);
                        const int32_t ufd = usr::p9_open(ring, "/proc/uptime", abi::kOpenRead);
                        const int32_t cfd2 = usr::p9_open(ring, "/dev/cpu/cpu0/info", abi::kOpenRead);
                        bool n_ok = false, z_ok = false, u_ok = false, c_ok = false;
                        if (nfd >= 0) {
                            static constexpr char kD[] = "discard";
                            const int32_t w = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(nfd),
                                                                                 reinterpret_cast<uintptr_t>(kD), sizeof(kD) - 1, 0, 268));
                            char nb[8]{};
                            const int32_t r = usr::p9_read(ring, nfd, nb, sizeof(nb));
                            usr::close(ring, nfd);
                            n_ok = (w == static_cast<int32_t>(sizeof(kD) - 1) && r == 0);
                        }
                        if (zfd >= 0) {
                            char zb[16];
                            for (size_t k = 0; k < sizeof(zb); ++k) zb[k] = 'X';
                            const int32_t r = usr::p9_read(ring, zfd, zb, sizeof(zb));
                            usr::close(ring, zfd);
                            z_ok = (r == 16 && zb[0] == 0 && zb[15] == 0);
                        }
                        if (ufd >= 0) {
                            char ub[64]{};
                            const int32_t r = usr::p9_read(ring, ufd, ub, sizeof(ub) - 1);
                            usr::close(ring, ufd);
                            u_ok = (r > 0 && starts_with(ub, "uptime_s="));
                        }
                        if (cfd2 >= 0) {
                            char cb[96]{};
                            const int32_t r = usr::p9_read(ring, cfd2, cb, sizeof(cb) - 1);
                            usr::close(ring, cfd2);
                            c_ok = (r > 0 && starts_with(cb, "cpu "));
                        }
                        vdev_ok = (n_ok && z_ok && u_ok && c_ok);
                    }
#if defined(__x86_64__) || defined(__i386__)
                    { // a read of /dev/cpu/cpuN/info moves the caller to CPU N and runs again there: apic_id is N's
                        uint32_t cpus = 0, wrong = 0;
                        for (;; ++cpus) {
                            char path[32] = "/dev/cpu/cpu";
                            path[usr::append_uint(path, usr::cstr_len(path), cpus)] = '\0';
                            const size_t plen = usr::cstr_len(path);
                            for (size_t k = 0; k < sizeof("/info"); ++k) path[plen + k] = "/info"[k];
                            const int32_t pfd = usr::p9_open(ring, path, abi::kOpenRead);
                            if (pfd < 0) break;
                            static char info[4096];
                            size_t got = 0;
                            for (int32_t r; got + 1 < sizeof(info) && (r = usr::p9_read(ring, pfd, info + got, sizeof(info) - 1 - got)) > 0;)
                                got += static_cast<size_t>(r);
                            usr::close(ring, pfd);
                            info[got] = '\0';
                            char want[24] = "apic_id: ";
                            const size_t wl = usr::append_uint(want, usr::cstr_len(want), cpus);
                            want[wl] = '\n', want[wl + 1] = '\0';
                            bool found = false;
                            for (size_t k = 0; !found && info[k] != '\0'; ++k) found = starts_with(info + k, want);
                            wrong += !found;
                        }
                        char line[64] = "[sh] cpu_probe ";
                        size_t n = usr::cstr_len(line);
                        const char* verdict = wrong == 0 && cpus > 0 ? "OK (cpus=" : "FAIL (cpus=";
                        while (*verdict) line[n++] = *verdict++;
                        n = usr::append_uint(line, n, cpus);
                        line[n++] = ')', line[n++] = '\n', line[n] = '\0';
                        sh_print(ring, cons_fd, shm_id, shm_buf, line);
                    }
#endif
                    diag_ok = (dmr == 0 && tpr == 0 && frr == 0 && acpi_ok && vdev_ok &&
                               dm[0] != '\0' && tp[0] != '\0' && fr[0] != '\0');
                }
                // Hard link (i_links_count refcounting) + ext2 stat metadata (mode/nlink/mtime) E2E check.
                bool hlink_ok = false;
                {
                    char hs[96]{}, hc[64]{}, hs2[96]{};
                    const int32_t lrc = exec_file_elf(ring, shm_id, shm_buf, "/bin/ln",
                                                      "/bin/ln /etc/hello.txt /hl.txt", nullptr, 0);
                    const int32_t src1 = exec_file_elf(ring, shm_id, shm_buf, "/bin/stat",
                                                       "/bin/stat -c nlink=%h,mtime=%Y /hl.txt", hs, sizeof(hs));
                    const int32_t crc = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                      "/bin/cat /hl.txt", hc, sizeof(hc));
                    static constexpr char kHlPath[] = "/hl.txt";
                    (void)unlink_retry(ring, kHlPath);
                    const int32_t src2 = exec_file_elf(ring, shm_id, shm_buf, "/bin/stat",
                                                       "/bin/stat -c nlink=%h /etc/hello.txt", hs2, sizeof(hs2));
                    hlink_ok = (lrc == 0 && src1 == 0 && crc == 0 && src2 == 0 &&
                                str_contains(hs, "nlink=2") && str_contains(hs, "mtime=") &&
                                starts_with(hc, "hello from real Linux ext2!") &&
                                str_contains(hs2, "nlink=1"));
                }
                // /bin/{tar,hexdump,env} round-trip USTAR archive E2E check.
                bool tar_ok = false;
                {
                    char tout[64]{}, xcat[64]{}, hout[192]{}, eout[96]{};
                    const int32_t c1 = exec_file_elf(ring, shm_id, shm_buf, "/bin/tar",
                                                     "/bin/tar -cf /a.tar -C /etc hello.txt", nullptr, 0);
                    const int32_t c2 = exec_file_elf(ring, shm_id, shm_buf, "/bin/tar",
                                                     "/bin/tar -tf /a.tar", tout, sizeof(tout));
                    const int32_t c3 = exec_file_elf(ring, shm_id, shm_buf, "/bin/mkdir",
                                                     "/bin/mkdir /tdir", nullptr, 0);
                    const int32_t c4 = exec_file_elf(ring, shm_id, shm_buf, "/bin/tar",
                                                     "/bin/tar -xf /a.tar -C /tdir", nullptr, 0);
                    const int32_t c5 = exec_file_elf(ring, shm_id, shm_buf, "/bin/cat",
                                                     "/bin/cat /tdir/hello.txt", xcat, sizeof(xcat));
                    const int32_t c6 = exec_file_elf(ring, shm_id, shm_buf, "/bin/hexdump",
                                                     "/bin/hexdump -C /etc/hello.txt", hout, sizeof(hout));
                    const int32_t c7 = exec_file_elf(ring, shm_id, shm_buf, "/bin/env",
                                                     "/bin/env", eout, sizeof(eout));
                    static constexpr char kTarArc[] = "/a.tar";
                    static constexpr char kTarOut[] = "/tdir/hello.txt";
                    static constexpr char kTarDir[] = "/tdir";
                    (void)unlink_retry(ring, kTarOut);
                    (void)unlink_retry(ring, kTarDir);
                    (void)unlink_retry(ring, kTarArc);
                    tar_ok = (c1 == 0 && c2 == 0 && c3 == 0 && c4 == 0 && c5 == 0 && c6 == 0 && c7 == 0 &&
                              cmd_eq(tout, "hello.txt\n") &&
                              starts_with(xcat, "hello from real Linux ext2!") &&
                              starts_with(hout, "00000000  68 65 6c 6c 6f") &&
                              str_contains(eout, "PATH="));
                }
                // /bin/{find,tree,du} (<dirent.h> DT_DIR/DT_REG recursive walk) E2E check.
                bool dirent_ok = false;
                {
                    char fout[128]{}, tout2[128]{}, duout[64]{};
                    const int32_t fr = exec_file_elf(ring, shm_id, shm_buf, "/bin/find",
                                                     "/bin/find /etc -name *.txt", fout, sizeof(fout));
                    const int32_t tr = exec_file_elf(ring, shm_id, shm_buf, "/bin/tree",
                                                     "/bin/tree --ascii /etc", tout2, sizeof(tout2));
                    const int32_t dr = exec_file_elf(ring, shm_id, shm_buf, "/bin/du",
                                                     "/bin/du /etc", duout, sizeof(duout));
                    dirent_ok = (fr == 0 && tr == 0 && dr == 0 &&
                                 str_contains(fout, "/etc/hello.txt") &&
                                 str_contains(tout2, "|-- hello.txt") &&
                                 str_contains(duout, "\t/etc"));
                }
                // /bin/{cut,tr,tee,sleep,echo,true,false} POSIX text/pipeline utilities E2E check.
                bool text_ok = false;
                {
                    char cout[64]{}, eout2[64]{};
                    const int32_t r_cut = exec_file_elf(ring, shm_id, shm_buf, "/bin/cut",
                                                        "/bin/cut -d f -f 2 /etc/hello.txt", cout, sizeof(cout));
                    const int32_t r_echo = exec_file_elf(ring, shm_id, shm_buf, "/bin/echo",
                                                         "/bin/echo -n hi-echo", eout2, sizeof(eout2));
                    const int32_t r_slp = exec_file_elf(ring, shm_id, shm_buf, "/bin/sleep",
                                                        "/bin/sleep 0.01", nullptr, 0);
                    const int32_t r_tr  = exec_file_elf(ring, shm_id, shm_buf, "/bin/true",
                                                        "/bin/true", nullptr, 0);
                    const int32_t r_fa  = exec_file_elf(ring, shm_id, shm_buf, "/bin/false",
                                                        "/bin/false", nullptr, 0);
                    // Verify /bin/tr and /bin/tee exist on ext2.
                    const int32_t f_tr = open_retry(ring, "/bin/tr", abi::kOpenRead);
                    const int32_t f_tee = open_retry(ring, "/bin/tee", abi::kOpenRead);
                    const bool bins_present = (f_tr >= 0 && f_tee >= 0);
                    if (f_tr >= 0) usr::close(ring, f_tr);
                    if (f_tee >= 0) usr::close(ring, f_tee);
                    text_ok = (r_cut == 0 && r_echo == 0 && r_slp == 0 && r_tr == 0 && r_fa == 1 &&
                               bins_present && starts_with(cout, "rom real") && starts_with(eout2, "hi-echo"));
                }
                // ext2 rmdir ENOTEMPTY + cross-dir directory rename (.. & parent nlink update) E2E check.
                bool rmdir_ok = false;
                {
                    static constexpr char kD1[] = "/rd1";
                    static constexpr char kD1s[] = "/rd1/sub";
                    static constexpr char kD2[] = "/rd2";
                    static constexpr char kD2s[] = "/rd2/sub";
                    auto mk_sync = [&](const char* p, size_t n) {
                        int32_t r = ring_call_retry(ring, usr::make_sqe(abi::OpCode::kMkdir, 0,
                                                                   reinterpret_cast<uintptr_t>(p),
                                                                   static_cast<uint32_t>(n), 0, 269));
                        return r == 0;
                    };
                    bool m1 = mk_sync(kD1, sizeof(kD1) - 1) && mk_sync(kD1s, sizeof(kD1s) - 1) && mk_sync(kD2, sizeof(kD2) - 1);
                    // Non-empty rmdir must fail!
                    const int32_t r_nonempty = exec_file_elf(ring, shm_id, shm_buf, "/bin/rmdir",
                                                             "/bin/rmdir /rd1", nullptr, 0);
                    // Cross-directory directory rename (/rd1/sub -> /rd2/sub).
                    abi::Sqe rsq = usr::make_sqe(abi::OpCode::kRename, 0, reinterpret_cast<uintptr_t>(kD1s),
                                                 sizeof(kD1s) - 1, 0, 270);
                    rsq.aux[0] = reinterpret_cast<uintptr_t>(kD2s);
                    rsq.aux[1] = sizeof(kD2s) - 1;
                    int32_t rn = ring_call_retry(ring, rsq);
                    // Now /rd1 is empty -> rmdir succeeds; then remove /rd2/sub and /rd2.
                    const int32_t r_e1 = exec_file_elf(ring, shm_id, shm_buf, "/bin/rmdir",
                                                       "/bin/rmdir /rd1", nullptr, 0);
                    int32_t u1 = unlink_retry(ring, kD2s);
                    int32_t u2 = unlink_retry(ring, kD2);
                    rmdir_ok = (m1 && r_nonempty != 0 && rn == 0 && r_e1 == 0 && u1 == 0 && u2 == 0);
                }
                ext2_meta_ok = true;
                const struct { bool ok; const char* name; } meta[] = {
                    {sym_ok, " symlink"}, {perm_ok, " perm"}, {sync_ok, " sync"}, {df_ok, " df"}, {net_tools_ok, " ifconfig"},
                    {sort_ok, " sort"}, {sig_job_ok, " jobs"}, {tind_ok, " tind"}, {tdu_ok, " touch"}, {diag_ok, " dmesg"},
                    {hlink_ok, " link"}, {tar_ok, " tar"}, {dirent_ok, " find"}, {text_ok, " text"}, {rmdir_ok, " rmdir"}};
                for (const auto& part : meta) ext2_meta_ok &= passed(part.ok, part.name);
            }

            bin_ok = ext2_meta_ok;
            const struct { bool ok; const char* name; } parts[] = {
                {cat_ok, " cat"}, {ls_ok, " ls"}, {pci_ok, " lspci"}, {srv_ok, " httpd"}, {ed_ok, " ed"},
                {fetch_ok, " fetch"}, {dind_ok, " dind"}, {redir_ok, " redir"}, {cu_ok, " coreutils"}};
            for (const auto& part : parts) bin_ok &= passed(part.ok, part.name);
        }
    }

    {
        const int32_t pfd = open_retry(ring, "/etc/pxe.txt", abi::kOpenRead);
        if (pfd >= 0) {
            shm_buf[2560] = '\0';
            abi::Sqe prd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(pfd), 0, 32, 0, 261);
            prd.flags = abi::kSqeFlagShm;
            prd.aux[0] = shm_id;
            prd.offset = 2560;
            int32_t pn = ring_call_retry(ring, prd);
            usr::close(ring, pfd);
            if (pn >= 0 && starts_with(shm_buf + 2560, "tftp-diskless-ok")) {
                sh_print(ring, cons_fd, shm_id, shm_buf, "[sh] pxe_tftp OK (diskless_ext2=OK)\n");
            }
        }
    }
    if (host_ok && mkdir_ok && wr_ok && unlink_ok && rename_ok && exec_rc == 0 && mbr_ok && bin_ok) {
        sh_print(ring, cons_fd, shm_id, shm_buf,
                 "[sh] ext2_rw OK (host_read=OK mkdir=OK write_read=OK unlink=OK rename=OK indirect_exec=0 mbr=OK bin_exec=OK)\n");
    } else {
        char fb[sizeof(bin_fail) + 64];
        size_t fp = 0;
        fp = usr::append_str(fb, fp, "[sh] ext2_rw FAIL (h=");
        fp = usr::append_uint(fb, fp, host_ok ? 1 : 0);
        fp = usr::append_str(fb, fp, " m=");
        fp = usr::append_uint(fb, fp, mkdir_ok ? 1 : 0);
        fp = usr::append_str(fb, fp, " w=");
        fp = usr::append_uint(fb, fp, wr_ok ? 1 : 0);
        fp = usr::append_str(fb, fp, " u=");
        fp = usr::append_uint(fb, fp, unlink_ok ? 1 : 0);
        fp = usr::append_str(fb, fp, " r=");
        fp = usr::append_uint(fb, fp, rename_ok ? 1 : 0);
        fp = usr::append_str(fb, fp, " e=");
        fp = usr::append_uint(fb, fp, exec_rc == 0 ? 1 : 0);
        fp = usr::append_str(fb, fp, " p=");
        fp = usr::append_uint(fb, fp, mbr_ok ? 1 : 0);
        fp = usr::append_str(fb, fp, " b=");
        fp = usr::append_uint(fb, fp, bin_ok ? 1 : 0);
        fp = usr::append_str(fb, fp, bin_fail);
        fp = usr::append_str(fb, fp, ")\n");
        fb[fp] = '\0';
        sh_print(ring, cons_fd, shm_id, shm_buf, fb);
    }
}

[[gnu::noinline]] uint64_t read_time_us(abi::IoRing& ring) {
    const int32_t fd = usr::p9_open(ring, "/dev/time", abi::kOpenRead);
    if (fd < 0) return 0;
    char buf[96]{};
    const int32_t n = usr::p9_read(ring, fd, buf, sizeof(buf) - 1);
    usr::close(ring, fd);
    if (n <= 0) return 0;
    buf[n] = '\0';
    for (int32_t i = 0; i + 3 < n; ++i) {
        if (buf[i] == 'u' && buf[i + 1] == 's' && buf[i + 2] == '=') {
            uint64_t v = 0;
            for (int32_t j = i + 3; j < n && buf[j] >= '0' && buf[j] <= '9'; ++j) {
                v = v * 10ULL + static_cast<uint64_t>(buf[j] - '0');
            }
            return v;
        }
    }
    return 0;
}

// One untimed round trip. The physical rings need not be in time order.
static bool trace_round_trip(abi::IoRing& ring, const abi::Sqe& rd, bool ipc, bool tsc = false) {
    int fd = usr::p9_open(ring, "/proc/trace", abi::kOpenRead | abi::kOpenWrite);
    if (fd < 0) return false;
    auto command = [&](const char* cmd, uint32_t n) {
        return usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, fd, reinterpret_cast<uintptr_t>(cmd), n, 0, 122));
    };
    if (command("start wake 0", 12) != abi::kErrInval || command("start ipc 0", 11) != abi::kErrInval ||
        command("start ipc 65537", 15) != abi::kErrInval) {
        usr::close(ring, fd);
        return false;
    }
    const int tsc_result = tsc ? command("start tsc", 9) : 0;
    if (tsc && tsc_result == abi::kErrNotImpl) {
        usr::close(ring, fd);
        return true;
    }
    if (tsc ? tsc_result != 9 : ipc ? command("start ipc 1", 11) != 11 : command("start", 5) != 5) {
        usr::close(ring, fd);
        return false;
    }
    abi::TraceHeader h{};
    bool ok = command("clear", 5) == abi::kErrBusy && command("start", 5) == abi::kErrBusy;
    ok = command("mark 4294967296", 15) == abi::kErrInval && command("mark 42", 7) == 7 && ok;
    ok = ring_call_retry(ring, rd) > 0 && ok;
    ok = command("stop", 4) == 4 && ok && usr::p9_read(ring, fd, &h, sizeof(h)) == sizeof(h)
         && h.magic == abi::kTraceMagic && h.state == 2 && h.hz && !h.lost;
    abi::TraceRecord events[256];
    size_t count = 0;
    while (ok && count < h.total && h.total <= 256) {
        auto sq = usr::make_sqe(abi::OpCode::kRead, fd, reinterpret_cast<uintptr_t>(events + count),
                                sizeof(events) - count * sizeof(events[0]), 0, 123);
        sq.aux[1] = sizeof(h) + count * sizeof(events[0]);
        int n = usr::ring_call(ring, sq);
        if (n <= 0 || n % sizeof(events[0])) break;
        count += n / sizeof(events[0]);
    }
    ok = command("clear", 5) == 5 && ok && count == h.total;
    usr::close(ring, fd);
    using E = abi::TraceEvent;
    bool marked = false, sampled = false;
    for (size_t i = 0; i < count; ++i) {
        // A lossless capture returns each CPU's slots together, even on SMP.
        if (events[i].event == E::Block) {
            if (i + 1 == count) return false;
            const auto& sw = events[i + 1];
            if (sw.event != E::Switch || sw.sequence != events[i].sequence + 1 || sw.cpu != events[i].cpu ||
                sw.ticks != events[i].ticks || sw.value != events[i].tid) return false;
        }
        if (events[i].event == E::Marker && events[i].value == 42) marked = true;
        if (events[i].event == E::IpcSample && events[i].value == 1) sampled = true;
        if (ipc && (events[i].event == E::Wake || events[i].event == E::Switch || events[i].event == E::Block)) return false;
    }
    if (!ok || !marked || sampled != ipc) return false;
    for (size_t i = 0; i < count; ++i) {
        const auto& a = events[i];
        if (a.event != E::Submit || a.detail != rd.opcode) continue;
        uint64_t received = 0, replied = 0;
        for (size_t j = 0; j < count; ++j) {
            const auto& b = events[j];
            if (b.request != a.request) continue;
            if (b.event == E::Receive) received = b.sequence;
            if (b.event == E::Reply && b.tid == a.tid) replied = b.sequence;
        }
        for (size_t j = 0; j < count; ++j)
            if (a.sequence < received && received < replied && replied < events[j].sequence &&
                events[j].event == (ipc ? E::Resume : E::Switch) && events[j].tid == a.tid) return true;
    }
    return false;
}

[[gnu::noinline]] void run_ipctest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    constexpr uint32_t kFsIters = 500;
    constexpr uint32_t kSvcIters = 250;
    constexpr uint32_t kScratchOff = 2560;

    // 1. Measure synchronous zero-copy SHM IPC round-trips to ext2-srv (/etc/motd).
    uint64_t fs_us = 0;
    bool fs_ok = false;
    const int32_t vfd = usr::p9_open(ring, "/etc/motd", abi::kOpenRead);
    if (vfd >= 0) {
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(vfd), 0, 64, 0, 120);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = shm_id;
        rd.offset = kScratchOff;
        // Warmup 2 RPCs.
        for (uint32_t i = 0; i < 2; ++i) {
            (void)ring_call_retry(ring, rd);
        }
        const uint64_t t0 = read_time_us(ring);
        uint32_t ok_cnt = 0;
        for (uint32_t i = 0; i < kFsIters; ++i) {
            int32_t r = ring_call_retry(ring, rd);
            if (r > 0) ++ok_cnt;
        }
        const uint64_t t1 = read_time_us(ring);
        usr::close(ring, vfd);
        fs_us = (t1 > t0) ? (t1 - t0) : 1ULL;
        fs_ok = (ok_cnt == kFsIters);
    }

    // 2. Measure synchronous zero-copy SHM IPC round-trips to init (/proc/svc).
    uint64_t svc_us = 0;
    bool svc_ok = false;
    const int32_t sfd = usr::p9_open(ring, "/proc/svc", abi::kOpenRead);
    if (sfd >= 0) {
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(sfd), 0, 128, 0, 121);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = shm_id;
        rd.offset = kScratchOff;
        for (uint32_t i = 0; i < 2; ++i) {
            (void)ring_call_retry(ring, rd);
        }
        const uint64_t t0 = read_time_us(ring);
        uint32_t ok_cnt = 0;
        for (uint32_t i = 0; i < kSvcIters; ++i) {
            int32_t r = ring_call_retry(ring, rd);
            if (r > 0) ++ok_cnt;
        }
        const uint64_t t1 = read_time_us(ring);
        const bool trace_ok = trace_round_trip(ring, rd, false) && trace_round_trip(ring, rd, true) &&
                              trace_round_trip(ring, rd, false, true);
        sh_print(ring, cons_fd, shm_id, shm_buf, trace_ok ? "[sh] trace OK\n" : "[sh] trace FAIL\n");
        usr::close(ring, sfd);
        svc_us = (t1 > t0) ? (t1 - t0) : 1ULL;
        svc_ok = (ok_cnt == kSvcIters);
    }

    // 3. Measure batched async io_uring throughput: 64 batches x 8 SQEs = 512 ops in 64 traps.
    uint64_t batch_us = 0;
    bool batch_ok = false;
    {
        constexpr uint32_t kBatches = 64;
        constexpr uint32_t kBatchSz = 8;
        uint64_t tbuf[kBatchSz]{};
        const int32_t tfd = usr::p9_open(ring, "/dev/ticks", abi::kOpenRead);
        if (tfd >= 0) {
            const uint64_t t0 = read_time_us(ring);
            uint32_t ok_ops = 0;
            for (uint32_t b = 0; b < kBatches; ++b) {
                for (uint32_t k = 0; k < kBatchSz; ++k) {
                    usr::ring_push(ring, usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(tfd),
                                                       reinterpret_cast<uintptr_t>(&tbuf[k]),
                                                       sizeof(uint64_t), 0, 130 + k));
                }
                abi::sys_ring_enter(&ring, 0);
                abi::Cqe cqe;
                while (usr::ring_pop_cqe(ring, cqe)) {
                    if (cqe.result == static_cast<int32_t>(sizeof(uint64_t))) ++ok_ops;
                }
            }
            const uint64_t t1 = read_time_us(ring);
            usr::close(ring, tfd);
            batch_us = (t1 > t0) ? (t1 - t0) : 1ULL;
            batch_ok = (ok_ops == kBatches * kBatchSz);
        }
    }

    char out[192];
    size_t pos = 0;
    pos = usr::append_str(out, pos, (fs_ok && svc_ok && batch_ok) ? "[sh] ipc_bench OK (fs500=" : "[sh] ipc_bench FAIL (fs500=");
    pos = usr::append_uint(out, pos, fs_us);
    pos = usr::append_str(out, pos, "us svc250=");
    pos = usr::append_uint(out, pos, svc_us);
    pos = usr::append_str(out, pos, "us batch512=");
    pos = usr::append_uint(out, pos, batch_us);
    pos = usr::append_str(out, pos, "us)\n");
    out[pos] = '\0';
    sh_print(ring, cons_fd, shm_id, shm_buf, out);
}

// A yield can immediately return on SMP while the new server is still
// probing hardware on another CPU. Wait for its endpoint to appear: up to a minute, as a slow
// machine loads the server from its disk first.
int32_t open_device_when_ready(abi::IoRing& ring, const char* path, uint32_t flags) {
    for (unsigned i = 0; i < 6000; ++i) {
        const int32_t fd = open_retry(ring, path, flags);
        if (fd != abi::kErrNoEnt) return fd;
        (void)ring_call_retry(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 10, 87));
    }
    return abi::kErrTimedOut;
}

[[gnu::noinline]] void run_fbtest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    const int32_t sfd = usr::p9_open(ring, "/proc/svc", abi::kOpenWrite);
    if (sfd >= 0) {
        static constexpr char kStart[] = "start gpu-srv";
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(sfd),
                                           reinterpret_cast<uintptr_t>(kStart), sizeof(kStart) - 1, 0, 86));
        usr::close(ring, sfd);
    }
    const int32_t cfd = open_device_when_ready(ring, "/dev/fb0/ctl", abi::kOpenRead | abi::kOpenWrite);

    char* scratch = shm_buf + 2560;
    constexpr uint32_t kScratchOff = 2560;
    char* ctl_info = nullptr; // the whole status line, however long gpu-srv makes it
    size_t ctl_len = 0;
    uint32_t px_val = 0;
    bool ok = false;

    if (cfd >= 0) {
        constexpr uint32_t kChunk = 1024; // scratch is the SHM tail past kScratchOff
        size_t cap = 0;
        for (;;) {
            abi::Sqe crd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(cfd), 0, kChunk, 0, 88);
            crd.flags = abi::kSqeFlagShm;
            crd.aux[0] = shm_id;
            crd.aux[1] = ctl_len;
            crd.offset = kScratchOff;
            const int32_t cn = ring_call_retry(ring, crd);
            if (cn <= 0) break;
            size_t n = 0;
            while (n < static_cast<size_t>(cn) && scratch[n] != '\0') ++n;
            if (ctl_len + n + 1 > cap) {
                cap = (ctl_len + n + 1) * 2;
                char* nb = static_cast<char*>(usr::malloc(cap));
                if (!nb) break;
                for (size_t i = 0; i < ctl_len; ++i) nb[i] = ctl_info[i];
                usr::free(ctl_info);
                ctl_info = nb;
            }
            for (size_t i = 0; i < n; ++i) ctl_info[ctl_len + i] = scratch[i];
            ctl_len += n;
            if (n < kChunk) break;
        }
        if (ctl_info) ctl_info[ctl_len] = '\0';

        // Draw an 8x4 rectangle of 0x112233 at (0,0) via /dev/fb0/ctl.
        static constexpr char kRect[] = "rect 0 0 8 4 112233";
        for (size_t i = 0; i < sizeof(kRect) - 1; ++i) scratch[i] = kRect[i];
        abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(cfd), 0, sizeof(kRect) - 1, 0, 89);
        wr.flags = abi::kSqeFlagShm;
        wr.aux[0] = shm_id;
        wr.offset = kScratchOff;
        (void)ring_call_retry(ring, wr);
        usr::close(ring, cfd);

        // Read back pixel (0,0) from /dev/fb0/data (separate SHM offset 2624).
        const int32_t dfd = usr::p9_open(ring, "/dev/fb0/data", abi::kOpenRead);
        if (dfd >= 0) {
            abi::Sqe drd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dfd), 0, 16, 0, 90);
            drd.flags = abi::kSqeFlagShm;
            drd.aux[0] = shm_id;
            drd.offset = kScratchOff + 64;
            int32_t dn = ring_call_retry(ring, drd);
            usr::close(ring, dfd);
            if (dn >= 4) {
                px_val = abi::rd_le32(reinterpret_cast<const uint8_t*>(scratch + 64));
                // the data file holds the pixels of the screen: other channel orders become 0x00RRGGBB
                auto has = [&](const char* word) {
                    const size_t n = usr::cstr_len(word);
                    for (size_t i = 0; i + n <= ctl_len; ++i)
                        if (!__builtin_memcmp(ctl_info + i, word, n)) return true;
                    return false;
                };
                if (has(" fmt=xbgr8888")) px_val = (px_val & 0xff00u) | (px_val >> 16 & 0xffu) | (px_val & 0xffu) << 16;
                else if (has(" fmt=rgbx8888")) px_val >>= 8;
                ok = ((px_val & 0xffffffu) == 0x00112233u && ctl_len > 0 && ctl_info[0] >= '1' && ctl_info[0] <= '9');
            }
        }
    }

    // Exercise term (8x16 PSF font + /dev/kbd + /dev/mouse rendering to /dev/fb0/data).
    bool term_ok = false;
    if (ok) {
        static constexpr char kTerm[]  = "term";
        static constexpr char kFbArg[] = "--once";
        abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0,
                                    reinterpret_cast<uintptr_t>(kTerm), sizeof(kTerm) - 1, 0, 91);
        sp.aux[0] = reinterpret_cast<uintptr_t>(kFbArg);
        sp.aux[1] = sizeof(kFbArg) - 1;
        const int32_t ftid = usr::ring_call(ring, sp);
        if (ftid > 0) {
            int32_t wres = ring_call_retry(ring, usr::make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(ftid), 0, 0, 0, 92));
            term_ok = (wres == 0);
        }
    }
    ok = ok && term_ok;

    char* out = static_cast<char*>(usr::malloc(ctl_len + 64));
    if (!out) {
        usr::free(ctl_info);
        return;
    }
    size_t pos = usr::append_str(out, 0, ok ? "[sh] fb_gfx OK (" : "[sh] fb_gfx FAIL (");
    pos = usr::append_str(out, pos, ctl_info ? ctl_info : "");
    pos = usr::append_str(out, pos, " px=");
    static constexpr char kHex[] = "0123456789abcdef";
    out[pos++] = '0'; out[pos++] = 'x';
    for (int s = 20; s >= 0; s -= 4) out[pos++] = kHex[(px_val >> s) & 0xFu];
    pos = usr::append_str(out, pos, term_ok ? " term=OK)\n" : " term=FAIL)\n");
    out[pos] = '\0';
    sh_print(ring, cons_fd, shm_id, shm_buf, out);
    usr::free(out);
    usr::free(ctl_info);
}

// Prints what USB devices have sent so far, one line per read of the event queue.
[[gnu::noinline]] void print_hid_events(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf, const char* path) {
    static constexpr const char* kTypes[] = {" sync", " key", " rel", " btn", " abs"};
    const int32_t fd = usr::p9_open(ring, path, abi::kOpenRead);
    for (uint32_t reads = 0; fd >= 0 && reads < 64u; ++reads) {
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, 6u * sizeof(abi::InputEvent), 0, 88);
        rd.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        rd.aux[0] = shm_id;
        rd.offset = 2560;
        const int32_t n = ring_call_retry(ring, rd);
        if (n < static_cast<int32_t>(sizeof(abi::InputEvent))) break;
        char out[256];
        size_t pos = usr::append_str(out, 0, "[sh] hid_events ");
        pos = usr::append_str(out, pos, path);
        const auto* ev = reinterpret_cast<const abi::InputEvent*>(shm_buf + 2560);
        for (size_t i = 0; i < static_cast<size_t>(n) / sizeof(*ev); ++i) {
            pos = usr::append_str(out, pos, ev[i].type < 5u ? kTypes[ev[i].type] : " ?");
            pos = usr::append_uint(out, pos, ev[i].code);
            pos = usr::append_str(out, pos, ev[i].value < 0 ? "=-" : "=");
            pos = usr::append_uint(out, pos, static_cast<uint32_t>(ev[i].value < 0 ? -ev[i].value : ev[i].value));
            if (ev[i].ascii > ' ' && ev[i].ascii < 127) out[pos++] = '\'', out[pos++] = static_cast<char>(ev[i].ascii);
        }
        out[pos++] = '\n';
        out[pos] = '\0';
        sh_print(ring, cons_fd, shm_id, shm_buf, out);
    }
    if (fd >= 0) usr::close(ring, fd);
}

[[gnu::noinline]] void run_hidtest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    const int32_t sfd = usr::p9_open(ring, "/proc/svc", abi::kOpenWrite);
    if (sfd >= 0) {
        static constexpr char kStart[] = "start hid-srv";
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(sfd),
                                           reinterpret_cast<uintptr_t>(kStart), sizeof(kStart) - 1, 0, 86));
        usr::close(ring, sfd);
    }
    const int32_t cfd = open_device_when_ready(ring, "/dev/hidctl", abi::kOpenRead | abi::kOpenWrite);

    char* scratch = shm_buf + 2560;
    constexpr uint32_t kScratchOff = 2560;
    char drv_name[32] = "none";
    char kbd_ch = '?';
    int32_t mdx = 0, mdy = 0, mbtn = 0;
    bool ctl_ok = false;

    if (cfd >= 0) {
        // Check /dev/hidctl status string ("drv=<name> hw=...").
        abi::Sqe crd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(cfd), 0, 128, 0, 88);
        crd.flags = abi::kSqeFlagShm;
        crd.aux[0] = shm_id;
        crd.offset = kScratchOff;
        int32_t cn = ring_call_retry(ring, crd);
        if (cn > 0) {
            scratch[cn < 128 ? cn : 127] = '\0';
            ctl_ok = usr::starts_with(scratch, "drv=");
            if (ctl_ok) {
                size_t di = 0;
                while (di + 1 < sizeof(drv_name) && scratch[4 + di] != '\0' && scratch[4 + di] != ' ') {
                    drv_name[di] = scratch[4 + di];
                    ++di;
                }
                drv_name[di] = '\0';
            }
        }
        if (starts_with(drv_name, "usb-")) {
            (void)ring_call_retry(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 500, 87));
            print_hid_events(ring, cons_fd, shm_id, shm_buf, "/dev/kbd");
            print_hid_events(ring, cons_fd, shm_id, shm_buf, "/dev/mouse");
        }

        // Without a keyboard reader hid-srv forwards keys to the console. Reserve each
        // queue before injection so another reader cannot consume the test events.
        const int32_t kfd = usr::p9_open(ring, "/dev/kbd", abi::kOpenRead | abi::kOpenExclusive);
        const int32_t mfd = usr::p9_open(ring, "/dev/mouse", abi::kOpenRead | abi::kOpenExclusive);
        auto inject = [&](const char* cmd, uint32_t len, uint32_t tag) {
            __builtin_memcpy(scratch, cmd, len);
            abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(cfd), 0, len, 0, tag);
            wr.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
            wr.aux[0] = shm_id;
            wr.offset = kScratchOff;
            return ring_call_retry(ring, wr) == static_cast<int32_t>(len);
        };
        static constexpr char kSc[] = "sc 2a 1e 9e aa"; // Set-1 Shift+A, then release both keys
        static constexpr char kMs[] = "ms 29 05 fe";    // PS/2 left button, dx=5, dy=2
        if (kfd >= 0 && !inject(kSc, sizeof(kSc) - 1, 89)) ctl_ok = false;
        if (mfd >= 0 && !inject(kMs, sizeof(kMs) - 1, 90)) ctl_ok = false;
        usr::close(ring, cfd);

        // Read decoded InputEvents from /dev/kbd.
        if (kfd >= 0) {
            abi::Sqe krd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(kfd), 0, 128, 0, 91);
            krd.flags = abi::kSqeFlagShm;
            krd.aux[0] = shm_id;
            krd.offset = kScratchOff;
            int32_t kn = ring_call_retry(ring, krd);
            usr::close(ring, kfd);
            if (kn > 0) {
                const size_t n_ev = static_cast<size_t>(kn) / sizeof(abi::InputEvent);
                const auto* evs = reinterpret_cast<const abi::InputEvent*>(scratch);
                for (size_t i = 0; i < n_ev; ++i) {
                    if (evs[i].type == static_cast<uint16_t>(abi::InputEvType::kKey) &&
                        evs[i].value == 1 && evs[i].ascii != 0) {
                        kbd_ch = static_cast<char>(evs[i].ascii);
                    }
                }
            }
        }

        // Read decoded InputEvents from /dev/mouse.
        if (mfd >= 0) {
            abi::Sqe mrd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(mfd), 0, 128, 0, 92);
            mrd.flags = abi::kSqeFlagShm;
            mrd.aux[0] = shm_id;
            mrd.offset = kScratchOff;
            int32_t mn = ring_call_retry(ring, mrd);
            usr::close(ring, mfd);
            if (mn > 0) {
                const size_t n_ev = static_cast<size_t>(mn) / sizeof(abi::InputEvent);
                const auto* evs = reinterpret_cast<const abi::InputEvent*>(scratch);
                for (size_t i = 0; i < n_ev; ++i) {
                    if (evs[i].type == static_cast<uint16_t>(abi::InputEvType::kRel)) {
                        if (evs[i].code == 0) mdx += evs[i].value;
                        else if (evs[i].code == 1) mdy += evs[i].value;
                    } else if (evs[i].type == static_cast<uint16_t>(abi::InputEvType::kBtn) && evs[i].code == 0) {
                        mbtn = evs[i].value;
                    }
                }
            }
        }
    }

    const bool ok = ctl_ok && kbd_ch == 'A' && mdx == 5 && mdy == 2 && mbtn == 1;
    char out[96]{};
    size_t pos = usr::append_str(out, 0, ok ? "[sh] hid_input OK (drv="
                                            : "[sh] hid_input FAIL (drv=");
    pos = usr::append_str(out, pos, drv_name);
    pos = usr::append_str(out, pos, " kbd=");
    out[pos++] = kbd_ch;
    pos = usr::append_str(out, pos, " mouse=");
    pos = usr::append_uint(out, pos, static_cast<uint32_t>(mdx));
    out[pos++] = ',';
    pos = usr::append_uint(out, pos, static_cast<uint32_t>(mdy));
    out[pos++] = ',';
    out[pos++] = mbtn ? 'L' : '-';
    pos = usr::append_str(out, pos, ")\n");
    out[pos] = '\0';
    sh_print(ring, cons_fd, shm_id, shm_buf, out);
}

// True if the first KiB of a service's file contains `text`.
bool file_has(abi::IoRing& ring, uint32_t shm_id, char* shm_buf, const char* path, const char* text) {
    const int32_t fd = usr::p9_open(ring, path, abi::kOpenRead);
    if (fd < 0) return false;
    char* got = shm_buf + 2560;
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, 1024, 0, 88);
    rd.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
    rd.aux[0] = shm_id;
    rd.offset = 2560;
    const int32_t n = ring_call_retry(ring, rd);
    usr::close(ring, fd);
    const int32_t len = static_cast<int32_t>(usr::cstr_len(text));
    for (int32_t i = 0; i + len <= n; ++i) if (starts_with(got + i, text)) return true;
    return false;
}

bool write_ctl(abi::IoRing& ring, const char* ctl, const char* cmd) {
    const int32_t fd = usr::p9_open(ring, ctl, abi::kOpenWrite);
    if (fd < 0) return false;
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(cmd),
                                static_cast<uint32_t>(usr::cstr_len(cmd)), 0, 88);
    wr.flags = abi::kSqeFlagWaitReply;
    const int32_t w = ring_call_retry(ring, wr);
    usr::close(ring, fd);
    return w > 0;
}

// The network server gives up its second interface if that is an e1000, for the isolated driver.
// Takes the second interface or disk out of its service, if `status` shows that `driver` runs it.
bool release_spare(abi::IoRing& ring, uint32_t shm_id, char* shm_buf, const char* status, const char* driver,
                   const char* ctl, const char* cmd) {
    return file_has(ring, shm_id, shm_buf, status, driver) && write_ctl(ring, ctl, cmd);
}

[[gnu::noinline]] void run_pcitest(abi::IoRing& ring, int32_t cons_fd, uint32_t shm_id, char* shm_buf) {
    (void)release_spare(ring, shm_id, shm_buf, "/dev/net/eth1/status", "driver e1000 ", "/dev/net/ctl", "detach eth1");
    (void)release_spare(ring, shm_id, shm_buf, "/dev/blk0.ctl", " blk1=ahci", "/dev/blk0.ctl", "detach blk1");
    // 1. Start user-space devmgr via /proc/svc so it enumerates /dev/pci & binds matching drivers.
    const int32_t sfd = usr::p9_open(ring, "/proc/svc", abi::kOpenWrite);
    if (sfd >= 0) {
        static constexpr char kStart[] = "start devmgr";
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(sfd),
                                           reinterpret_cast<uintptr_t>(kStart), sizeof(kStart) - 1, 0, 86));
        usr::close(ring, sfd);
    }
    const int32_t dfd = open_device_when_ready(ring, "/dev/drivers", abi::kOpenRead);

    uint32_t devs = 0;
    uint32_t bound = 0;
    uint32_t has_blk = 0;
    uint32_t has_net = 0;
    bool ok = false;

    char* scratch = shm_buf + 2560;
    constexpr uint32_t kScratchOff = 2560;
    constexpr uint32_t kScratchLen = 1023;

    if (dfd >= 0) {
        scratch[0] = '\0';
        abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dfd), 0, kScratchLen, 0, 88);
        rd.flags = abi::kSqeFlagShm;
        rd.aux[0] = shm_id;
        rd.offset = kScratchOff;
        int32_t dn = ring_call_retry(ring, rd);
        usr::close(ring, dfd);
        if (dn > 0) {
            const uint32_t ulen = (static_cast<uint32_t>(dn) < kScratchLen) ? static_cast<uint32_t>(dn) : kScratchLen;
            scratch[ulen] = '\0';
            auto contains = [&](const char* hay, const char* needle) -> bool {
                size_t nl = usr::cstr_len(needle);
                for (size_t i = 0; hay[i] != '\0'; ++i) {
                    size_t j = 0;
                    while (j < nl && hay[i + j] == needle[j]) ++j;
                    if (j == nl) return true;
                }
                return false;
            };
            if (contains(scratch, "role=blk state=bound")) has_blk = 1;
            if (contains(scratch, "role=net state=bound")) has_net = 1;
            const char* q = scratch;
            while (*q != '\0') {
                if (usr::starts_with(q, "state=bound")) {
                    ++bound;
                    q += 11;
                } else {
                    ++q;
                }
            }
        }
    }

    uint32_t first_bdf = 0;
    char first_bdf_str[8]{};
    bool has_first_bdf = false;
    bool has_spare_e1000 = false;
    bool has_spare_ahci = false;
    bool has_bochs_bdf = false;
    bool has_vinput_bdf = false;
    usr::Vec<char> rows;
    if (usr::read_all(ring, "/dev/pci", rows) && rows.size() > 1) {
        ok = true;
        const char* const pci = rows.data();
        const auto ulen = static_cast<uint32_t>(rows.size() - 1); // without the NUL
        if (!usr::starts_with(pci, "none")) {
            auto h2 = [](const char* p) -> uint8_t {
                auto d = [](char c) -> uint8_t {
                    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
                    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(10 + c - 'a');
                    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(10 + c - 'A');
                    return 0;
                };
                return static_cast<uint8_t>((d(p[0]) << 4) | d(p[1]));
            };
            if (ulen >= 7 && pci[2] == ':' && pci[5] == '.') {
                for (size_t k = 0; k < 7; ++k) first_bdf_str[k] = pci[k];
                first_bdf_str[7] = '\0';
                first_bdf = abi::pci_encode_bdf(h2(pci), h2(pci + 3),
                                                static_cast<uint8_t>(pci[6] - '0'));
                has_first_bdf = true;
            }
            for (uint32_t i = 0; i < ulen; ++i) {
                if (pci[i] == '\n') ++devs;
            }
            // Detect Intel e1000 (8086:100e) BDF for standalone isolated driver spawn test.
            for (uint32_t i = 0; i + 17 <= ulen; ) {
                uint32_t eol = i;
                while (eol < ulen && pci[eol] != '\n') ++eol;
                if (eol - i >= 17 && pci[i + 2] == ':' && pci[i + 5] == '.' &&
                    pci[i + 8] == '8' && pci[i + 9] == '0' && pci[i + 10] == '8' &&
                    pci[i + 11] == '6' && pci[i + 12] == ':' && pci[i + 13] == '1' &&
                    pci[i + 14] == '0' && pci[i + 15] == '0' && pci[i + 16] == 'e') {
                    has_spare_e1000 |= usr::pci_driver_is(pci + i, eol - i, "none");
                }
                if (eol - i >= 17 && pci[i + 2] == ':' && pci[i + 5] == '.' &&
                    pci[i + 8] == '8' && pci[i + 9] == '0' && pci[i + 10] == '8' &&
                    pci[i + 11] == '6' && pci[i + 12] == ':' && pci[i + 13] == '2' &&
                    pci[i + 14] == '9' && pci[i + 15] == '2' && pci[i + 16] == '2') {
                    has_spare_ahci |= usr::pci_driver_is(pci + i, eol - i, "none");
                }
                if (eol - i >= 17 && pci[i + 2] == ':' && pci[i + 5] == '.' &&
                    pci[i + 8] == '1' && pci[i + 9] == '2' && pci[i + 10] == '3' &&
                    pci[i + 11] == '4' && pci[i + 12] == ':' && pci[i + 13] == '1' &&
                    pci[i + 14] == '1' && pci[i + 15] == '1' && pci[i + 16] == '1') {
                    has_bochs_bdf = true;
                }
                if (eol - i >= 17 && pci[i + 2] == ':' && pci[i + 5] == '.' &&
                    pci[i + 8] == '1' && pci[i + 9] == 'a' && pci[i + 10] == 'f' &&
                    pci[i + 11] == '4' && pci[i + 12] == ':' && pci[i + 13] == '1' &&
                    pci[i + 14] == '0' && pci[i + 15] == '5' && pci[i + 16] == '2') {
                    has_vinput_bdf = true;
                }
                i = (eol < ulen) ? (eol + 1) : ulen;
            }
        }
    }
    // Verify scoped PCI device handle (kDevMap op_flags=3): non-existent BDF -> ENOENT,
    // and first enumerated device -> valid vendor when PCI devices exist.
    bool handle_ok = true;
    bool spawn_ok = true;
    {
        abi::PciDevInfo miss{};
        abi::Sqe qmiss = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                       reinterpret_cast<uintptr_t>(&miss),
                                       sizeof(miss), 3, 90);
        qmiss.aux[0] = abi::pci_encode_bdf(0, 31, 7);
        if (usr::ring_call(ring, qmiss) != abi::kErrNoEnt) handle_ok = false;
        if (has_first_bdf) {
            abi::PciDevInfo d0{};
            abi::Sqe q0 = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                        reinterpret_cast<uintptr_t>(&d0),
                                        sizeof(d0), 3, 91);
            q0.aux[0] = first_bdf;
            const int32_t r0 = usr::ring_call(ring, q0);
            if (r0 != 0 || d0.present == 0 || d0.vendor == 0) handle_ok = false;
            // Verify scoped PCI config space read (kDevMap op_flags=4, offset 0x00).
            uint32_t cfg_id = 0;
            abi::Sqe qc = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                        reinterpret_cast<uintptr_t>(&cfg_id),
                                        sizeof(cfg_id), 4, 92);
            qc.aux[0] = first_bdf;
            qc.aux[1] = 0x00;
            if (usr::ring_call(ring, qc) != 0 ||
                static_cast<uint16_t>(cfg_id & 0xFFFFu) != d0.vendor ||
                static_cast<uint16_t>((cfg_id >> 16) & 0xFFFFu) != d0.device) {
                handle_ok = false;
            }
            // Verify devmgr dynamic driver spawn + zero-priv scoped PCI ownership + crash/exit revocation.
            spawn_ok = false;
            const int32_t dw = usr::p9_open(ring, "/dev/drivers", abi::kOpenRead | abi::kOpenWrite);
            if (dw >= 0) {
                char scmd[48];
                size_t sp = 0;
                sp = usr::append_str(scmd, sp, "spawn ");
                sp = usr::append_str(scmd, sp, first_bdf_str);
                sp = usr::append_str(scmd, sp, " hello 18");
                scmd[sp] = '\0';
                abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(dw),
                                            reinterpret_cast<uintptr_t>(scmd),
                                            static_cast<uint32_t>(sp), 0, 93);
                (void)ring_call_retry(ring, wr);
                // Synchronous FIFO read returns "spawn_pid=<pid>\n" after devmgr completes spawn + bind.
                scratch[0] = '\0';
                abi::Sqe rd2 = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dw), 0, 64, 0, 94);
                rd2.flags = abi::kSqeFlagShm;
                rd2.aux[0] = shm_id;
                rd2.offset = kScratchOff;
                int32_t rn = ring_call_retry(ring, rd2);
                usr::close(ring, dw);
                int32_t cpid = -1;
                if (rn > 10 && scratch[0] == 's' && scratch[1] == 'p' && scratch[9] == '=') {
                    int32_t v = 0;
                    for (int32_t i = 10; i < rn && scratch[i] >= '0' && scratch[i] <= '9'; ++i) {
                        v = v * 10 + (scratch[i] - '0');
                    }
                    if (v > 0) cpid = v;
                }
                if (cpid > 0) {
                    const int32_t crc = wait_retry(ring, cpid);
                    abi::PciDevInfo after{};
                    abi::Sqe qa = usr::make_sqe(abi::OpCode::kDevMap, 0,
                                                reinterpret_cast<uintptr_t>(&after),
                                                sizeof(after), 3, 95);
                    qa.aux[0] = first_bdf;
                    if (crc == 0 && usr::ring_call(ring, qa) == 0 && after.owner_pid == 0) {
                        spawn_ok = true;
                    }
                }
            }
        }
    }
    char out[112];
    size_t pos = 0;
    pos = usr::append_str(out, pos, (ok && handle_ok && spawn_ok) ? "[sh] pci_bus OK (devs=" : "[sh] pci_bus FAIL (devs=");
    pos = usr::append_uint(out, pos, devs);
    pos = usr::append_str(out, pos, " bound=");
    pos = usr::append_uint(out, pos, bound);
    pos = usr::append_str(out, pos, " blk=");
    pos = usr::append_uint(out, pos, has_blk);
    pos = usr::append_str(out, pos, " net=");
    pos = usr::append_uint(out, pos, has_net);
    pos = usr::append_str(out, pos, spawn_ok ? " spawn=OK)\n" : " spawn=FAIL)\n");
    out[pos] = '\0';
    sh_print(ring, cons_fd, shm_id, shm_buf, out);

    // If an unbound Intel e1000 NIC is present, exercise dynamic standalone isolated driver ELF spawn:
    // devmgr spawns e1000-drv with ONLY kCapServer (0x2, no kCapNet), binds owner_pid in /dev/pci,
    // and e1000-drv serves /dev/ether0/{addr,data}.
    if (has_spare_e1000) {
        int32_t epid = -1;
        const int32_t dw = usr::p9_open(ring, "/dev/drivers", abi::kOpenRead | abi::kOpenWrite);
        if (dw >= 0) {
            static constexpr char scmd[] = "autospawn net";
            abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(dw),
                                        reinterpret_cast<uintptr_t>(scmd),
                                        sizeof(scmd) - 1, 0, 96);
            (void)ring_call_retry(ring, wr);
            scratch[0] = '\0';
            abi::Sqe rd2 = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dw), 0, 64, 0, 97);
            rd2.flags = abi::kSqeFlagShm;
            rd2.aux[0] = shm_id;
            rd2.offset = kScratchOff;
            int32_t rn = ring_call_retry(ring, rd2);
            usr::close(ring, dw);
            if (rn > 10 && scratch[0] == 's' && scratch[1] == 'p' && scratch[9] == '=') {
                int32_t v = 0;
                for (int32_t i = 10; i < rn && scratch[i] >= '0' && scratch[i] <= '9'; ++i) {
                    v = v * 10 + (scratch[i] - '0');
                }
                if (v > 0) epid = v;
            }
        }

        char mac_str[24]{};
        bool mac_ok = false;
        const int32_t afd = open_device_when_ready(ring, "/dev/ether0/addr", abi::kOpenRead);
        if (afd >= 0) {
            scratch[0] = '\0';
            abi::Sqe rda = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(afd), 0, 32, 0, 99);
            rda.flags = abi::kSqeFlagShm;
            rda.aux[0] = shm_id;
            rda.offset = kScratchOff;
            int32_t an = ring_call_retry(ring, rda);
            usr::close(ring, afd);
            if (an >= 17) {
                size_t ml = 0;
                while (ml < 17 && scratch[ml] != '\n' && scratch[ml] != '\0') {
                    mac_str[ml] = scratch[ml];
                    ++ml;
                }
                mac_str[ml] = '\0';
                mac_ok = (ml == 17 && mac_str[2] == ':' && mac_str[5] == ':');
            }
        }

        // Verify least-privilege caps=0x2 (kCapServer only, zero kCapNet) via /proc/<epid>/status.
        bool caps_ok = false;
        if (epid > 0) {
            char spath[32];
            size_t sp = 0;
            sp = usr::append_str(spath, sp, "/proc/");
            sp = usr::append_uint(spath, sp, static_cast<uint32_t>(epid));
            sp = usr::append_str(spath, sp, "/status");
            spath[sp] = '\0';
            const int32_t stfd = usr::p9_open(ring, spath, abi::kOpenRead);
            if (stfd >= 0) {
                char stbuf[160]{};
                const int32_t stn = usr::p9_read(ring, stfd, stbuf, sizeof(stbuf) - 1);
                usr::close(ring, stfd);
                if (stn > 0) {
                    stbuf[stn] = '\0';
                    static constexpr char kNeedle[] = "caps=0x2";
                    for (int32_t i = 0; i + 8 <= stn; ++i) {
                        bool m = true;
                        for (int32_t j = 0; j < 8; ++j) {
                            if (stbuf[i + j] != kNeedle[j]) { m = false; break; }
                        }
                        if (m && (i + 8 == stn || stbuf[i + 8] == ' ' || stbuf[i + 8] == '\n' || stbuf[i + 8] == '\0')) {
                            caps_ok = true;
                            break;
                        }
                    }
                }
            }
        }

        // Verify raw Ethernet TX via /dev/ether0/data.
        bool tx_ok = false;
        const int32_t efd = usr::p9_open(ring, "/dev/ether0/data", abi::kOpenRead | abi::kOpenWrite);
        if (efd >= 0) {
            auto* f = reinterpret_cast<uint8_t*>(scratch);
            for (size_t i = 0; i < 60; ++i) f[i] = 0;
            for (size_t i = 0; i < 6; ++i) f[i] = 0xFFu;
            f[12] = 0x88u; f[13] = 0xB5u; // IEEE 802.1 local experimental EtherType
            abi::Sqe wre = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(efd), 0, 60, 0, 100);
            wre.flags = abi::kSqeFlagShm;
            wre.aux[0] = shm_id;
            wre.offset = kScratchOff;
            int32_t wn = ring_call_retry(ring, wre);
            usr::close(ring, efd);
            tx_ok = (wn == 60);
        }

        // net-srv uses the isolated driver like any other card.
        bool net_ok = write_ctl(ring, "/dev/net/ctl", "scan") && file_has(ring, shm_id, shm_buf, "/dev/net/eth1/status", "driver ether-ipc ");
        for (uint32_t t = 0; net_ok && !file_has(ring, shm_id, shm_buf, "/dev/net/eth1/status", "dhcp bound "); ++t) {
            if (t == 60) net_ok = false;
            (void)ring_call_retry(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, 50, 87));
        }

        char eout[128];
        size_t ep = 0;
        ep = usr::append_str(eout, ep, (epid > 0 && mac_ok && caps_ok && tx_ok && net_ok)
                                           ? "[sh] ether_drv OK (drv=e1000-drv pid="
                                           : "[sh] ether_drv FAIL (drv=e1000-drv pid=");
        ep = usr::append_uint(eout, ep, epid > 0 ? static_cast<uint32_t>(epid) : 0u);
        ep = usr::append_str(eout, ep, caps_ok ? " caps=0x2 mac=" : " caps=ERR mac=");
        ep = usr::append_str(eout, ep, mac_ok ? mac_str : "none");
        ep = usr::append_str(eout, ep, tx_ok ? " tx=OK" : " tx=FAIL");
        ep = usr::append_str(eout, ep, net_ok ? " net=OK)\n" : " net=FAIL)\n");
        eout[ep] = '\0';
        sh_print(ring, cons_fd, shm_id, shm_buf, eout);
    }

    // If an unbound Intel ICH9 AHCI controller is present, exercise standalone isolated ahci-drv ELF spawn:
    // devmgr spawns ahci-drv with ONLY kCapServer (0x2, no kCapBlk) serving /dev/rawblk0.
    if (has_spare_ahci) {
        int32_t apid = -1;
        const int32_t dw = usr::p9_open(ring, "/dev/drivers", abi::kOpenRead | abi::kOpenWrite);
        if (dw >= 0) {
            static constexpr char scmd[] = "autospawn blk";
            abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(dw),
                                        reinterpret_cast<uintptr_t>(scmd),
                                        sizeof(scmd) - 1, 0, 101);
            (void)ring_call_retry(ring, wr);
            scratch[0] = '\0';
            abi::Sqe rd2 = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dw), 0, 64, 0, 102);
            rd2.flags = abi::kSqeFlagShm;
            rd2.aux[0] = shm_id;
            rd2.offset = kScratchOff;
            int32_t rn = ring_call_retry(ring, rd2);
            usr::close(ring, dw);
            if (rn > 10 && scratch[0] == 's' && scratch[1] == 'p' && scratch[9] == '=') {
                int32_t v = 0;
                for (int32_t i = 10; i < rn && scratch[i] >= '0' && scratch[i] <= '9'; ++i) {
                    v = v * 10 + (scratch[i] - '0');
                }
                if (v > 0) apid = v;
            }
        }

        bool caps_ok = false;
        if (apid > 0) {
            char spath[32];
            size_t sp = 0;
            sp = usr::append_str(spath, sp, "/proc/");
            sp = usr::append_uint(spath, sp, static_cast<uint32_t>(apid));
            sp = usr::append_str(spath, sp, "/status");
            spath[sp] = '\0';
            const int32_t stfd = usr::p9_open(ring, spath, abi::kOpenRead);
            if (stfd >= 0) {
                char stbuf[160]{};
                const int32_t stn = usr::p9_read(ring, stfd, stbuf, sizeof(stbuf) - 1);
                usr::close(ring, stfd);
                if (stn > 0) {
                    stbuf[stn] = '\0';
                    static constexpr char kNeedle[] = "caps=0x2";
                    for (int32_t i = 0; i + 8 <= stn; ++i) {
                        bool m = true;
                        for (int32_t j = 0; j < 8; ++j) {
                            if (stbuf[i + j] != kNeedle[j]) { m = false; break; }
                        }
                        if (m && (i + 8 == stn || stbuf[i + 8] == ' ' || stbuf[i + 8] == '\n' || stbuf[i + 8] == '\0')) {
                            caps_ok = true;
                            break;
                        }
                    }
                }
            }
        }

        bool mbr_ok = false;
        const int32_t rfd = open_device_when_ready(ring, "/dev/rawblk0", abi::kOpenRead);
        if (rfd >= 0) {
            for (size_t i = 0; i < 512; ++i) scratch[i] = 0;
            abi::Sqe rdb = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(rfd), 0, 512, 0, 104);
            rdb.flags = abi::kSqeFlagShm;
            rdb.aux[0] = shm_id;
            rdb.offset = kScratchOff;
            rdb.aux[1] = 0; // sector 0 (MBR)
            int32_t bn = ring_call_retry(ring, rdb);
            usr::close(ring, rfd);
            const auto* b = reinterpret_cast<const uint8_t*>(scratch);
            mbr_ok = (bn == 512 && b[510] == 0x55u && b[511] == 0xAAu);
        }

        char bout[128];
        size_t bp = 0;
        bp = usr::append_str(bout, bp, (apid > 0 && caps_ok && mbr_ok)
                                           ? "[sh] blk_drv OK (drv=ahci-drv pid="
                                           : "[sh] blk_drv FAIL (drv=ahci-drv pid=");
        bp = usr::append_uint(bout, bp, apid > 0 ? static_cast<uint32_t>(apid) : 0u);
        bp = usr::append_str(bout, bp, caps_ok ? " caps=0x2" : " caps=ERR");
        bp = usr::append_str(bout, bp, mbr_ok ? " mbr=0x55aa)\n" : " mbr=FAIL)\n");
        bout[bp] = '\0';
        sh_print(ring, cons_fd, shm_id, shm_buf, bout);
    }

    // Devices of the USB service and the drivers that use them
    if (const int32_t ufd = usr::p9_open(ring, "/dev/usb/devices", abi::kOpenRead); ufd >= 0) {
        char line[160];
        size_t len = usr::append_str(line, 0, "[sh] usb ");
        const size_t start = len;
        int32_t n = 0;
        for (uint64_t at = 0;; at += static_cast<uint32_t>(n)) {
            abi::Sqe q = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(ufd), 0, 256, 0, 108);
            q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
            q.aux[0] = shm_id;
            q.aux[1] = at;
            q.offset = kScratchOff;
            n = ring_call_retry(ring, q);
            if (n <= 0) break;
            char part[256];
            __builtin_memcpy(part, scratch, static_cast<size_t>(n)); // printing uses the same memory
            for (int32_t i = 0; i < n; ++i) {
                if (part[i] != '\n' && len + 2 < sizeof(line)) {
                    line[len++] = part[i];
                } else if (part[i] == '\n') {
                    line[len] = '\n';
                    line[len + 1] = '\0';
                    sh_print(ring, cons_fd, shm_id, shm_buf, line);
                    len = start;
                }
            }
        }
        usr::close(ring, ufd);
    }

    auto test_autospawn_drv = [&](const char* role_cmd, const char* dev_path, const char* tag) {
        int32_t dpid = -1;
        const int32_t dw = usr::p9_open(ring, "/dev/drivers", abi::kOpenRead | abi::kOpenWrite);
        if (dw >= 0) {
            abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(dw),
                                        reinterpret_cast<uintptr_t>(role_cmd),
                                        static_cast<uint32_t>(usr::cstr_len(role_cmd)), 0, 105);
            (void)ring_call_retry(ring, wr);
            scratch[0] = '\0';
            abi::Sqe rd2 = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dw), 0, 64, 0, 106);
            rd2.flags = abi::kSqeFlagShm;
            rd2.aux[0] = shm_id;
            rd2.offset = kScratchOff;
            int32_t rn = ring_call_retry(ring, rd2);
            usr::close(ring, dw);
            if (rn > 10 && scratch[0] == 's' && scratch[1] == 'p' && scratch[9] == '=') {
                int32_t v = 0;
                for (int32_t i = 10; i < rn && scratch[i] >= '0' && scratch[i] <= '9'; ++i) {
                    v = v * 10 + (scratch[i] - '0');
                }
                if (v > 0) dpid = v;
            }
        }
        char dinfo[96]{};
        bool dinfo_ok = false;
        const int32_t dfd = open_device_when_ready(ring, dev_path, abi::kOpenRead);
        if (dfd >= 0) {
            scratch[0] = '\0';
            abi::Sqe rdd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(dfd), 0, 80, 0, 108);
            rdd.flags = abi::kSqeFlagShm;
            rdd.aux[0] = shm_id;
            rdd.offset = kScratchOff;
            int32_t dn = ring_call_retry(ring, rdd);
            usr::close(ring, dfd);
            if (dn > 0) {
                size_t dl = 0;
                while (dl < static_cast<size_t>(dn) && dl + 1 < sizeof(dinfo) && scratch[dl] != '\n') {
                    dinfo[dl] = scratch[dl];
                    ++dl;
                }
                dinfo[dl] = '\0';
                dinfo_ok = (dl > 10);
            }
        }
        char dout[160];
        size_t dp = 0;
        dp = usr::append_str(dout, dp, "[sh] ");
        dp = usr::append_str(dout, dp, tag);
        dp = usr::append_str(dout, dp, (dpid > 0 && dinfo_ok) ? " OK (" : " FAIL (");
        dp = usr::append_str(dout, dp, dinfo_ok ? dinfo : "none");
        dp = usr::append_str(dout, dp, ")\n");
        dout[dp] = '\0';
        sh_print(ring, cons_fd, shm_id, shm_buf, dout);
    };
    if (has_bochs_bdf) test_autospawn_drv("autospawn gpu", "/dev/vbe0", "gpu_drv");
    if (has_vinput_bdf) test_autospawn_drv("autospawn hid", "/dev/vinput0", "hid_drv");
}

int32_t sh_open_retry(abi::IoRing& ring, const char* path, uint32_t flags) {
    return open_retry(ring, path, flags);
}

} // namespace sh_int
