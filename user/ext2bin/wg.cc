// Shows and configures WireGuard interfaces (/net/<interface>/peers, /net/<interface>/ctl)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "crypto/key_text.h"
#include "crypto/wipe.h"
#include "crypto/x25519.h"
#include "libc/arpa/inet.h"
#include "libc/dirent.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/netdb.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/strings.h"
#include "libc/sys/socket.h"
#include "libc/unistd.h"

namespace {

constexpr size_t kPart = 1024; // of a list of allowed IPs in one command
constexpr char kUsage[] =
    "usage: wg [show [<interface>]]\n"
    "       wg genkey | genpsk | pubkey\n"
    "       wg set <interface> [listen-port <port>] [private-key <file>] [peer <key> [remove] [preshared-key <file>]\n"
    "              [endpoint <host>:<port>] [persistent-keepalive <seconds>|off] [allowed-ips <ip>/<bits>,...]]...\n"
    "       wg setconf <interface> <file>\n";

struct Command { // a line for a ctl file; wiped, as it may hold a key
    char* s = nullptr;
    size_t n = 0, room = 0;
    ~Command() { clear(), free(s); }
    void clear() {
        if (s) crypto::wipe(s, room);
        n = 0;
    }
    bool add(const char* p, size_t len) {
        if (n + len + 1 > room) {
            const size_t more = 2 * (n + len + 1);
            auto* q = static_cast<char*>(malloc(more));
            if (!q) return false;
            if (n) memcpy(q, s, n);
            if (s) crypto::wipe(s, room);
            free(s);
            s = q, room = more;
        }
        memcpy(s + n, p, len);
        n += len;
        s[n] = '\0';
        return true;
    }
    bool word(const char* p) { return (!n || add(" ", 1)) && add(p, strlen(p)); }
};

bool send(const char* interface, const Command& c) {
    char path[64];
    if (interface) snprintf(path, sizeof(path), "/dev/net/%s/ctl", interface);
    else snprintf(path, sizeof(path), "/dev/net/ctl");
    const int fd = open(path, O_WRONLY);
    const bool ok = fd >= 0 && write(fd, c.s, c.n) == static_cast<ssize_t>(c.n);
    const int error = errno;
    if (fd >= 0) close(fd);
    errno = error;
    return ok;
}

bool show(const char* interface) {
    char path[64], buf[1024];
    snprintf(path, sizeof(path), "/dev/net/%s/peers", interface);
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return false;
    size_t at = 0;
    for (ssize_t n; (n = pread(fd, buf, sizeof(buf), at)) > 0; at += static_cast<size_t>(n)) fwrite(buf, 1, static_cast<size_t>(n), stdout);
    close(fd);
    return at > 0;
}

int show_all() {
    DIR* d = opendir("/dev/net");
    bool any = false;
    while (const dirent* e = d ? readdir(d) : nullptr) {
        if (strncmp(e->d_name, "wg", 2)) continue;
        char name[16];
        snprintf(name, sizeof(name), "%s", e->d_name);
        if (char* slash = strchr(name, '/')) *slash = '\0';
        if (any) puts("");
        any |= show(name);
    }
    if (d) closedir(d);
    return 0;
}

int print_key(const uint8_t key[32]) {
    char text[crypto::kKeyText + 1];
    crypto::key_to_text(text, key);
    text[crypto::kKeyText] = '\n';
    const bool ok = write(1, text, sizeof(text)) == static_cast<ssize_t>(sizeof(text));
    crypto::wipe(text, sizeof(text));
    return ok ? 0 : 1;
}

// A key in base64 from a file, "-" being the standard input
bool read_key(const char* path, char text[crypto::kKeyText + 1]) {
    const int fd = strcmp(path, "-") ? open(path, O_RDONLY) : 0;
    size_t n = 0;
    for (ssize_t r; fd >= 0 && n < crypto::kKeyText && (r = read(fd, text + n, crypto::kKeyText - n)) > 0;) n += static_cast<size_t>(r);
    if (fd > 0) close(fd);
    text[n] = '\0';
    uint8_t key[32];
    const bool ok = crypto::key_from_text(key, text, n);
    crypto::wipe(key, sizeof(key));
    if (!ok) fprintf(stderr, "wg: no key in %s\n", path);
    return ok;
}

int generate(bool clamp) {
    uint8_t key[32];
    const int fd = open("/dev/random", O_RDONLY); // waits for a good seed
    size_t n = 0;
    for (ssize_t r; fd >= 0 && n < sizeof(key) && (r = read(fd, key + n, sizeof(key) - n)) > 0;) n += static_cast<size_t>(r);
    if (fd >= 0) close(fd);
    if (n < sizeof(key)) {
        crypto::wipe(key, sizeof(key));
        fprintf(stderr, "wg: no random numbers from /dev/random\n");
        return 1;
    }
    if (clamp) crypto::x25519_clamp(key);
    const int r = print_key(key);
    crypto::wipe(key, sizeof(key));
    return r;
}

int public_key() {
    char text[crypto::kKeyText + 1]{};
    uint8_t secret[32]{}, pub[32]{};
    const bool ok = read_key("-", text) && crypto::key_from_text(secret, text, crypto::kKeyText) && crypto::x25519_public(pub, secret);
    crypto::wipe(text, sizeof(text));
    crypto::wipe(secret, sizeof(secret));
    if (!ok) return 1;
    return print_key(pub);
}

bool add_endpoint(Command& c, const char* s) {
    char host[256], ip[64];
    const char* colon = strrchr(s, ':');
    in_addr a;
    if (!colon || static_cast<size_t>(colon - s) >= sizeof(host)) return false;
    memcpy(host, s, static_cast<size_t>(colon - s));
    host[colon - s] = '\0';
    if (host[0] == '[' || inet_pton(AF_INET, host, &a) == 1) return c.word(s);
    const hostent* h = gethostbyname(host);
    if (!h || !h->h_addr_list[0] || !inet_ntop(h->h_addrtype, h->h_addr_list[0], ip, sizeof(ip))) {
        fprintf(stderr, "wg: cannot resolve %s\n", host);
        return false;
    }
    const bool v6 = h->h_addrtype == AF_INET6;
    return c.word(v6 ? "[" : "") && c.add(ip, strlen(ip)) && (!v6 || c.add("]", 1)) && c.add(colon, strlen(colon));
}

struct Setup { // of one interface; a command holds what belongs to one peer
    const char* interface;
    Command now;
    char peer[crypto::kKeyText + 1]{};
    bool ok = true;

    void flush() {
        if (now.n && ok && !(ok = send(interface, now))) fprintf(stderr, "wg: %s refused the setting%s%s: %s\n", interface, peer[0] ? " of peer " : "", peer, strerror(errno));
        now.clear();
    }
    void begin_peer(const char* key) {
        flush();
        snprintf(peer, sizeof(peer), "%s", key);
        ok = ok && now.word("peer") && now.word(key);
    }
    void key(const char* option, const char* text) { ok = ok && now.word(option) && now.word(text); }
    void key_file(const char* option, const char* path) {
        char text[crypto::kKeyText + 1];
        ok = ok && read_key(path, text) && now.word(option) && now.word(text);
        crypto::wipe(text, sizeof(text));
    }
    void endpoint(const char* s) { ok = ok && now.word("endpoint") && add_endpoint(now, s); }
    void allowed(const char* list, bool more) { // blanks are left out, a long list becomes several commands
        ok = ok && now.word("allowed-ips") && now.word(more ? "+" : "");
        size_t n = 0;
        for (const char* p = list; ok && *p; ++p) {
            if (*p == ' ' || *p == '\t') continue;
            ok = now.add(p, 1);
            if (++n < kPart || *p != ',') continue;
            n = 0;
            flush();
            ok = ok && now.word("peer") && now.word(peer) && now.word("allowed-ips") && now.word("+");
        }
        if (!n && !more && !*list) ok = ok && now.add(",", 1);
    }
};

int set(int argc, char** argv) {
    Setup s{argv[0], {}};
    for (int i = 1; i < argc && s.ok; ++i) {
        const char* a = argv[i];
        if (!strcmp(a, "remove")) {
            s.ok = s.now.word(a);
            continue;
        }
        const char* v = ++i < argc ? argv[i] : nullptr;
        if (!v) s.ok = false;
        else if (!strcmp(a, "peer")) s.begin_peer(v);
        else if (!strcmp(a, "private-key") || !strcmp(a, "preshared-key")) s.key_file(a, v);
        else if (!strcmp(a, "endpoint")) s.endpoint(v);
        else if (!strcmp(a, "allowed-ips")) s.allowed(v, false);
        else if (!strcmp(a, "listen-port") || !strcmp(a, "persistent-keepalive")) s.key(a, v);
        else s.ok = false;
        if (!s.ok) fprintf(stderr, "wg: cannot use \"%s\"\n", a);
    }
    s.flush();
    return s.ok ? 0 : 1;
}

char* trim(char* p) {
    while (*p == ' ' || *p == '\t') ++p;
    size_t n = strlen(p);
    while (n && strchr(" \t\r\n", p[n - 1])) p[--n] = '\0';
    return p;
}

// The value of a line "name = value" if it has that name
char* value_of(char* line, const char* name) {
    char* v = strchr(line, '=');
    if (!v) return nullptr;
    *v = '\0';
    const bool found = !strcasecmp(trim(line), name);
    *v = '=';
    return found ? trim(v + 1) : nullptr;
}

// Finds the public key in the section that begins here, as it need not come first.
bool peer_key(FILE* f, char key[crypto::kKeyText + 1]) {
    const long at = ftell(f);
    char* line = nullptr;
    size_t room = 0;
    bool found = false;
    while (!found && getline(&line, &room, f) >= 0 && *trim(line) != '[') {
        const char* v = value_of(line, "PublicKey");
        if (v) found = strlen(v) >= crypto::kKeyText, snprintf(key, crypto::kKeyText + 1, "%s", v);
    }
    if (line) crypto::wipe(line, room);
    free(line);
    return !fseek(f, at, SEEK_SET) && found;
}

// Also takes Address, MTU and DNS of wg-quick(8). A missing interface is made.
int setconf(const char* interface, const char* path) {
    FILE* f = fopen(path, "r");
    if (!f) {
        fprintf(stderr, "wg: cannot open %s\n", path);
        return 1;
    }
    char probe[64];
    snprintf(probe, sizeof(probe), "/dev/net/%s/ctl", interface);
    if (access(probe, F_OK)) {
        Command c;
        if (!c.word("wg") || !c.word("add") || !c.word(interface) || !send(nullptr, c)) {
            fprintf(stderr, "wg: cannot add %s\n", interface);
            fclose(f);
            return 1;
        }
    }
    Setup s{interface, {}}, link{interface, {}};
    s.ok = s.now.word("replace-peers");
    bool peers = false, listed = false;
    auto each = [&](const char* command, char* list) { // of the interface, for every item
        for (char* save = nullptr, *p = strtok_r(list, ", \t", &save); p; p = strtok_r(nullptr, ", \t", &save)) {
            link.ok = link.ok && link.now.word(command) && link.now.word(p);
            link.flush();
        }
    };
    char* line = nullptr;
    size_t room = 0;
    int number = 0;
    while (s.ok && link.ok && getline(&line, &room, f) >= 0) {
        ++number;
        if (char* hash = strchr(line, '#')) *hash = '\0';
        char* k = trim(line);
        if (!*k) continue;
        if (!strcasecmp(k, "[Interface]") || !strcasecmp(k, "[Peer]")) {
            peers = k[1] == 'P' || k[1] == 'p';
            listed = false;
            s.flush();
            char key[crypto::kKeyText + 1];
            if (peers && peer_key(f, key)) s.begin_peer(key);
            else if (peers) s.ok = false, fprintf(stderr, "wg: %s:%d: a peer without a public key\n", path, number);
            continue;
        }
        char* v = strchr(k, '=');
        if (v) *v++ = '\0', v = trim(v), k = trim(k);
        if (!v) s.ok = false;
        else if (!peers && !strcasecmp(k, "PrivateKey")) s.key("private-key", v);
        else if (!peers && !strcasecmp(k, "ListenPort")) s.key("listen-port", v);
        else if (!peers && !strcasecmp(k, "Address")) each("add", v);
        else if (!peers && !strcasecmp(k, "MTU")) each("mtu", v);
        else if (!peers && !strcasecmp(k, "DNS")) link.ok = link.now.word("dns") && link.now.word(v), link.flush();
        else if (!peers) s.ok = false;
        else if (!strcasecmp(k, "PublicKey")) continue;
        else if (!strcasecmp(k, "PresharedKey")) s.key("preshared-key", v);
        else if (!strcasecmp(k, "Endpoint")) s.endpoint(v);
        else if (!strcasecmp(k, "PersistentKeepalive")) s.key("persistent-keepalive", v);
        else if (!strcasecmp(k, "AllowedIPs")) s.allowed(v, listed), listed = true;
        else s.ok = false;
        if (!s.ok || !link.ok) fprintf(stderr, "wg: %s:%d: cannot use this line\n", path, number);
    }
    s.flush();
    if (line) crypto::wipe(line, room);
    free(line);
    fclose(f);
    return s.ok && link.ok ? 0 : 1;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    const char* what = argc > 1 ? argv[1] : "show";
    if (!strcmp(what, "show") && argc <= 2) return show_all();
    if (!strcmp(what, "show") && argc == 3) {
        if (show(argv[2])) return 0;
        fprintf(stderr, "wg: no WireGuard interface %s\n", argv[2]);
        return 1;
    }
    if (!strcmp(what, "genkey") && argc == 2) return generate(true);
    if (!strcmp(what, "genpsk") && argc == 2) return generate(false);
    if (!strcmp(what, "pubkey") && argc == 2) return public_key();
    if (!strcmp(what, "set") && argc > 3) return set(argc - 2, argv + 2);
    if (!strcmp(what, "setconf") && argc == 4) return setconf(argv[2], argv[3]);
    fputs(kUsage, stderr);
    return 1;
}
