// vrtl: the init of a Linux guest that runs one program of an image, for "vrtl run"
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Built with the kernel's nolibc.

#include "agent.h"

#include <linux/sched.h>

#define ROOT "/root"
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

// What the headers have only together with those of a C library
enum { AF_INET_ = 2, AF_VSOCK_ = 40, STREAM = 1, DATAGRAM = 2, SET_INTERFACE_FLAGS = 0x8914, INTERFACE_UP = 1, DETACH = 2 };
struct vsock_address {
    uint16_t family, reserved;
    uint32_t port, cid;
    uint8_t zero[4];
};
struct interface_request {
    char name[16];
    short flags;
    char rest[22];
};

static int host = -1;

static const char *error_text(int error) {
    static const struct { int error; const char *text; } known[] = {
        {ENOENT, "not found"}, {EACCES, "permission denied"}, {EPERM, "not permitted"}, {ENOEXEC, "not a program of this machine"},
        {ENODEV, "not known to the guest's kernel"}, {EINVAL, "not accepted"}, {ENOMEM, "no memory"}, {EIO, "input or output error"}, {ENOTDIR, "not a directory"},
    };
    static char number[32];
    for (size_t i = 0; i < COUNT(known); ++i)
        if (known[i].error == error) return known[i].text;
    snprintf(number, sizeof(number), "error %d", error);
    return number;
}

static void send_message(uint32_t type, const void *data, uint32_t size) {
    const struct AgentHeader h = {type, size};
    const struct { const void *p; size_t n; } parts[] = {{&h, sizeof(h)}, {data, size}};
    for (size_t i = 0; i < COUNT(parts); ++i)
        for (size_t at = 0; at < parts[i].n;) {
            const ssize_t n = write(host, (const char *)parts[i].p + at, parts[i].n - at);
            if (n <= 0) return;
            at += n;
        }
}

static void finish(uint32_t code) {
    syscall(__NR_sync);
    umount2(ROOT, DETACH);
    umount2("/image", DETACH);
    syscall(__NR_sync);
    send_message(AGENT_EXIT, &code, sizeof(code));
    for (char c; read(host, &c, 1) > 0;) {} // the host ends the machine
    reboot(LINUX_REBOOT_CMD_POWER_OFF);
}

static void fail(const char *what, const char *which) {
    char text[512];
    const int n = snprintf(text, sizeof(text), "vrtl: %s %s: %s\n", what, which, error_text(errno));
    send_message(AGENT_ERRORS, text, n < (int)sizeof(text) ? n : (int)sizeof(text) - 1);
    finish(125);
}

static int read_all(int fd, void *to, size_t size) {
    for (size_t at = 0; at < size;) {
        const ssize_t n = read(fd, (char *)to + at, size - at);
        if (n <= 0) return 0;
        at += n;
    }
    return 1;
}

// The text of a file, or an empty one
static char *read_file(const char *path) {
    size_t size = 0, room = 4096;
    char *text = malloc(room + 1);
    const int fd = open(path, O_RDONLY);
    for (ssize_t n; text && fd >= 0 && (n = read(fd, text + size, room - size)) > 0;)
        if ((size += n) == room) text = realloc(text, (room *= 2) + 1);
    if (fd >= 0) close(fd);
    if (text) text[size] = 0;
    return text ? text : "";
}

static void connect_host(void) {
    const struct vsock_address a = {.family = AF_VSOCK_, .port = AGENT_PORT, .cid = 2};
    host = syscall(__NR_socket, AF_VSOCK_, STREAM | O_CLOEXEC, 0);
    if (host < 0 || syscall(__NR_connect, host, &a, sizeof(a)) != 0) {
        printf("init: no connection to the host: %s\n", error_text(errno));
        reboot(LINUX_REBOOT_CMD_POWER_OFF);
    }
}

// --- File systems ---

static void make_directories(char *path) {
    for (char *p = path + 1; *p; ++p)
        if (*p == '/') *p = 0, mkdir(path, 0755), *p = '/';
    mkdir(path, 0755);
}

static void mount_disk(unsigned long flags) {
    char *all = read_file("/proc/filesystems");
    while (*all) {
        char *line = all, *end = strchr(all, '\n');
        if (!end) break;
        *end = 0, all = end + 1;
        if (*line == '\t' && mount("/dev/vda", "/image", line + 1, flags, 0) == 0) return;
    }
    fail("cannot mount", "the disk");
}

static void mount_root(uint32_t flags) {
    const int keep = flags & AGENT_KEEP, disk = flags & AGENT_DISK;
    const char *at = keep ? ROOT : "/image";
    const unsigned long how = keep ? 0 : MS_RDONLY;
    if (disk) {
        mount_disk(how);
        if (keep && mount("/image", ROOT, 0, MS_MOVE, 0)) fail("cannot move", "the disk");
    } else if (mount("root", at, "virtiofs", how, 0)) {
        fail("cannot mount", "the image");
    }
    if (keep) return;
    if (mount("changes", "/changes", "tmpfs", 0, 0) || mkdir("/changes/upper", 0755) || mkdir("/changes/work", 0755) ||
        mount("overlay", ROOT, "overlay", 0, "lowerdir=/image,upperdir=/changes/upper,workdir=/changes/work"))
        fail("cannot mount", "an overlay");
}

static void mount_system(void) {
    static const struct { const char *type, *at, *options; unsigned long flags; } all[] = {
        {"sysfs", ROOT "/sys", 0, MS_NOSUID | MS_NOEXEC | MS_NODEV},
        {"cgroup2", ROOT "/sys/fs/cgroup", 0, MS_NOSUID | MS_NOEXEC | MS_NODEV},
        {"devtmpfs", ROOT "/dev", 0, MS_NOSUID},
        {"devpts", ROOT "/dev/pts", "mode=620,gid=5,ptmxmode=666", MS_NOSUID | MS_NOEXEC},
        {"tmpfs", ROOT "/dev/shm", "mode=1777", MS_NOSUID | MS_NODEV},
        {"mqueue", ROOT "/dev/mqueue", 0, MS_NOSUID | MS_NOEXEC | MS_NODEV},
    };
    static const char *const links[][2] = {{"/proc/self/fd", ROOT "/dev/fd"}, {"/proc/self/fd/0", ROOT "/dev/stdin"}, {"/proc/self/fd/1", ROOT "/dev/stdout"}, {"/proc/self/fd/2", ROOT "/dev/stderr"}};
    mkdir(ROOT "/proc", 0555);
    for (size_t i = 0; i < COUNT(all); ++i) {
        mkdir(all[i].at, 0755);
        mount(all[i].type, all[i].at, all[i].type, all[i].flags, all[i].options);
    }
    for (size_t i = 0; i < COUNT(links); ++i) symlink(links[i][0], links[i][1]);
}

// A file of this guest in place of the image's, which stays as it is
static void put_file(const char *source, const char *at, const char *text) {
    int fd = open(source, O_CREAT | O_TRUNC | O_WRONLY, 0644);
    if (fd < 0) return;
    write(fd, text, strlen(text));
    close(fd);
    if ((fd = open(at, O_CREAT | O_RDONLY | O_NOFOLLOW, 0644)) < 0) {
        unlink(at); // a link leads out of the image here
        fd = open(at, O_CREAT | O_EXCL | O_RDONLY, 0644);
    }
    if (fd < 0) return;
    close(fd);
    mount(source, at, 0, MS_BIND, 0);
}

static void set_network(const char *name) {
    char hosts[512], servers[1024] = "";
    struct interface_request loopback = {.name = "lo", .flags = INTERFACE_UP};
    const int s = syscall(__NR_socket, AF_INET_, DATAGRAM, 0);
    ioctl(s, SET_INTERFACE_FLAGS, &loopback);
    close(s);
    const size_t length = strlen(name); // a call among the arguments of syscall() would overwrite their registers
    if (syscall(__NR_sethostname, name, length)) fail("cannot set the name", name);
    snprintf(hosts, sizeof(hosts), "127.0.0.1\tlocalhost\n::1\tlocalhost\n127.0.1.1\t%s\n", name);
    size_t used = 0;
    for (char *line = read_file("/proc/net/pnp"), *end; (end = strchr(line, '\n')); line = end + 1) {
        *end = 0;
        if (strncmp(line, "nameserver ", 11) == 0 && strcmp(line + 11, "0.0.0.0") && used + strlen(line) + 2 < sizeof(servers)) used += snprintf(servers + used, sizeof(servers) - used, "%s\n", line);
    }
    mkdir(ROOT "/etc", 0755);
    put_file("/hosts", ROOT "/etc/hosts", hosts);
    if (used) put_file("/resolv.conf", ROOT "/etc/resolv.conf", servers);
}

// --- The program ---

static char **variables;

static char *variable(const char *name) {
    const size_t n = strlen(name);
    for (char **v = variables; *v; ++v)
        if (!strncmp(*v, name, n) && (*v)[n] == '=') return *v + n + 1;
    return 0;
}

static char *field(char **line) {
    char *const start = *line, *end = strchr(start, ':');
    if (end) *end++ = 0;
    *line = end ? end : start + strlen(start);
    return start;
}

static int in_list(char *list, const char *name) {
    for (char *end; list && *list; list = end) {
        if ((end = strchr(list, ','))) *end++ = 0;
        if (!strcmp(list, name)) return 1;
    }
    return 0;
}

static int is_number(const char *s) {
    if (!*s) return 0;
    for (; *s; ++s)
        if (*s < '0' || *s > '9') return 0;
    return 1;
}

// USER[:GROUP], by names or numbers of the image
static const char *become(char *user, int tty) {
    static char home[512] = "HOME=";
    char *group = strchr(user, ':');
    if (group) *group++ = 0;
    if (!*user) user = "0";
    unsigned int uid = atoi(user), gid = 0, groups[64], count = 0;
    int known = is_number(user);
    const char *directory = "/", *name = "";
    for (char *line = read_file("/etc/passwd"), *end; *line; line = end) {
        if ((end = strchr(line, '\n'))) *end++ = 0;
        else end = line + strlen(line);
        char *rest = line, *n = field(&rest);
        field(&rest);
        const char *u = field(&rest), *g = field(&rest);
        field(&rest);
        const char *h = field(&rest);
        if (strcmp(n, user) && !(is_number(user) && is_number(u) && (unsigned int)atoi(u) == uid)) continue;
        uid = atoi(u), gid = atoi(g), directory = h, name = n, known = 1;
        break;
    }
    if (!known) return "no such user in the image";
    known = !group || is_number(group);
    if (group && known) gid = atoi(group);
    for (char *line = read_file("/etc/group"), *end; *line; line = end) {
        if ((end = strchr(line, '\n'))) *end++ = 0;
        else end = line + strlen(line);
        char *rest = line, *n = field(&rest);
        field(&rest);
        const unsigned int g = atoi(field(&rest));
        if (group && !strcmp(n, group)) gid = g, known = 1;
        if (*name && in_list(rest, name) && count < COUNT(groups)) groups[count++] = g;
    }
    if (!known) return "no such group in the image";
    if (tty) syscall(__NR_fchown, 0, uid, -1);
    if (syscall(__NR_setgroups, count, groups) || syscall(__NR_setgid, gid) || syscall(__NR_setuid, uid)) return "cannot change to the user";
    if (!variable("HOME")) {
        snprintf(home + 5, sizeof(home) - 5, "%s", *directory ? directory : "/");
        char **v = variables;
        while (*v) ++v;
        *v = home; // there is room
    }
    return 0;
}

// Does not return; what goes wrong is told on the program's own output for errors.
static void run(char **arguments, char *directory, char *user, uint32_t flags, unsigned int terminal) {
    const char *error = 0;
    int code = 126;
    // Mounts of its own: init has to unmount the image at the end.
    if (syscall(__NR_unshare, CLONE_NEWNS) || chdir(ROOT) || mount(".", "/", 0, MS_MOVE, 0) || chroot(".") || chdir("/")) error = "cannot change to the image";
    mount("proc", "/proc", "proc", MS_NOSUID | MS_NOEXEC | MS_NODEV, 0);
    // Mask sensitive kernel /proc entries inside the container (OCI maskedPaths / readonlyPaths).
    static const char *const kMasked[] = {"/proc/kcore", "/proc/keys", "/proc/latency_stats", "/proc/timer_list", "/proc/sched_debug", "/proc/scsi"};
    for (size_t i = 0; i < COUNT(kMasked); ++i) mount("/dev/null", kMasked[i], 0, MS_BIND, 0);
    static const char *const kReadOnly[] = {"/proc/bus", "/proc/fs", "/proc/irq", "/proc/sys", "/proc/sysrq-trigger"};
    for (size_t i = 0; i < COUNT(kReadOnly); ++i) {
        if (mount(kReadOnly[i], kReadOnly[i], 0, MS_BIND, 0) == 0)
            mount(kReadOnly[i], kReadOnly[i], 0, MS_BIND | MS_REMOUNT | MS_RDONLY, 0);
    }
    if (flags & AGENT_TTY) { // by a path that the program finds
        char path[32];
        snprintf(path, sizeof(path), "/dev/pts/%u", terminal);
        const int fd = open(path, O_RDWR);
        for (int i = 0; fd >= 0 && i < 3; ++i) dup2(fd, i);
        if (fd > 2) close(fd);
        ioctl(0, TIOCSCTTY, 0);
    }
    if (!error && (flags & AGENT_READ_ONLY) && mount(0, "/", 0, MS_REMOUNT | MS_BIND | MS_RDONLY, 0)) error = "cannot remount root read-only";
    if (!error) error = become(user, flags & AGENT_TTY);
    if (!error && (flags & AGENT_NO_NEW_PRIVS)) syscall(__NR_prctl, 38 /* PR_SET_NO_NEW_PRIVS */, 1, 0, 0, 0);
    if (!error && *directory && chdir(directory)) error = "cannot change to the directory";
    if (!error) {
        const char *path = variable("PATH"), *name = arguments[0];
        if (strchr(name, '/')) path = "";
        else if (!path) path = "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin";
        errno = ENOENT;
        for (int found = ENOENT;; ++path) {
            const char *end = strchr(path, ':');
            const size_t n = end ? (size_t)(end - path) : strlen(path);
            char *file = malloc(n + strlen(name) + 2);
            if (!file) {
                errno = ENOMEM;
                break;
            }
            memcpy(file, path, n);
            file[n] = '/';
            strcpy(file + n + (n > 0), name);
            execve(file, arguments, variables);
            free(file);
            if (errno != ENOENT && errno != ENOTDIR) found = errno;
            errno = found;
            if (!end) break;
            path = end;
        }
        code = errno == ENOENT ? 127 : 126;
        error = arguments[0];
    } else {
        errno = 0;
    }
    char text[512];
    snprintf(text, sizeof(text), errno ? "vrtl: %s: %s\n" : "vrtl: %s\n", error, error_text(errno));
    write(2, text, strlen(text));
    exit(code);
}

static void move_fd(int from, int to) {
    if (from != to) dup2(from, to); // which has no O_CLOEXEC
}

int main(void) {
    struct AgentHeader h;
    mkdir("/proc", 0555), mkdir(ROOT, 0755), mkdir("/image", 0755), mkdir("/changes", 0755);
    mount("proc", "/proc", "proc", 0, 0);
    mount("dev", "/dev", "devtmpfs", 0, 0);
    connect_host();

    if (!read_all(host, &h, sizeof(h)) || h.type != AGENT_START || h.size < sizeof(struct AgentStart)) return 1;
    char *const message = malloc(h.size + 1);
    if (!message || !read_all(host, message, h.size)) return 1;
    message[h.size] = 0;
    const struct AgentStart start = *(struct AgentStart *)message;
    char *at = message + sizeof(start), *const end = message + h.size;
    const size_t mount_strings = (size_t)start.mounts * 3;
    const size_t count = (size_t)3 + mount_strings + (size_t)start.arguments + (size_t)start.variables;
    char **strings = malloc((count + 3) * sizeof(char *));
    if (!strings) return 1;
    for (size_t i = 0; i < count; ++i) {
        strings[i] = at;
        if (at < end) at += strlen(at) + 1;
    }
    char *const name = strings[0], *const directory = strings[1], *const user = strings[2];
    char **const mounts = strings + 3;
    char **arguments = malloc(((size_t)start.arguments + 1) * sizeof(char *));
    variables = malloc(((size_t)start.variables + 2) * sizeof(char *)); // and HOME
    if (!arguments || !variables) return 1;
    memcpy(arguments, mounts + mount_strings, (size_t)start.arguments * sizeof(char *)), arguments[start.arguments] = 0;
    memcpy(variables, mounts + mount_strings + (size_t)start.arguments, (size_t)start.variables * sizeof(char *));
    variables[start.variables] = variables[start.variables + 1] = 0;

    mount_root(start.flags);
    mount_system();
    for (uint32_t i = 0; i < start.mounts; ++i) {
        char **const m = mounts + (size_t)i * 3;
        const size_t size = strlen(m[1]) + sizeof(ROOT) + 1;
        char *const path = malloc(size);
        if (!path) fail("no memory for", m[1]);
        snprintf(path, size, ROOT "/%s", m[1]);
        make_directories(path);
        if (mount(m[0], path, "virtiofs", *m[2] ? MS_RDONLY : 0, 0)) fail("cannot mount", m[1]);
        free(path);
    }
    set_network(name);

    // Ends of the program's input, output and errors: ours, and its own
    int ours[3] = {-1, -1, -1}, its[3];
    unsigned int terminal = 0;
    if (start.flags & AGENT_TTY) {
        int unlock = 0;
        ours[0] = open(ROOT "/dev/ptmx", O_RDWR | O_NOCTTY | O_CLOEXEC);
        ioctl(ours[0], TIOCSPTLCK, &unlock);
        ioctl(ours[0], TIOCSWINSZ, &start.window);
        ioctl(ours[0], TIOCGPTN, &terminal);
        its[0] = its[1] = its[2] = ioctl(ours[0], TIOCGPTPEER, (void *)(long)(O_RDWR | O_NOCTTY | O_CLOEXEC));
        ours[1] = ours[0];
        if (its[0] < 0) fail("cannot open", "a terminal");
    } else {
        for (int i = 0; i < 3; ++i) {
            int p[2];
            if (syscall(__NR_pipe2, p, O_CLOEXEC)) fail("cannot open", "a pipe");
            ours[i] = p[i == 0], its[i] = p[i != 0];
        }
    }

    // It is process 1 of its own, so that all it leaves behind ends with it.
    if (syscall(__NR_unshare, CLONE_NEWPID)) fail("cannot make", "a process namespace");
    const int pid = fork();
    if (pid == 0) {
        setsid();
        for (int i = 0; i < 3; ++i) move_fd(its[i], i);
        run(arguments, directory, user, start.flags, terminal);
    }
    if (pid < 0) fail("cannot start", arguments[0]);
    for (int i = 0; i < 3; ++i)
        if (i == 0 || its[i] != its[0]) close(its[i]);
    const int process = syscall(__NR_pidfd_open, pid, 0);
    syscall(__NR_fcntl, ours[0], F_SETFL, O_NONBLOCK);

    static char bytes[65536];
    char *input = 0; // not taken yet
    size_t input_at = 0, input_size = 0;
    for (int ended = 0;;) {
        struct pollfd fds[] = {
            {input ? -1 : host, POLLIN, 0},
            {input ? ours[0] : -1, POLLOUT, 0},
            {ours[1], POLLIN, 0},
            {ours[2], POLLIN, 0},
            {ended ? -1 : process, POLLIN, 0},
        };
        if (ended && ours[1] < 0 && ours[2] < 0) break;
        poll(fds, COUNT(fds), -1);
        if (fds[0].revents) {
            if (!read_all(host, &h, sizeof(h))) reboot(LINUX_REBOOT_CMD_POWER_OFF);
            char *const data = malloc(h.size + 1);
            if (!data || !read_all(host, data, h.size)) reboot(LINUX_REBOOT_CMD_POWER_OFF);
            if (h.type == AGENT_INPUT && h.size && ours[0] >= 0) {
                input = data, input_at = 0, input_size = h.size;
                continue;
            }
            if (h.type == AGENT_INPUT && !h.size && ours[0] >= 0 && !(start.flags & AGENT_TTY)) close(ours[0]), ours[0] = -1;
            if (h.type == AGENT_WINDOW && h.size == sizeof(struct AgentWindow) && (start.flags & AGENT_TTY)) ioctl(ours[0], TIOCSWINSZ, data);
            if (h.type == AGENT_SIGNAL && h.size == sizeof(uint32_t) && !ended) kill(pid, *(uint32_t *)data);
            free(data);
        }
        if (fds[1].revents) {
            const ssize_t n = write(ours[0], input + input_at, input_size - input_at);
            if (n > 0) input_at += n;
            if (input_at == input_size || (n < 0 && errno != EAGAIN)) free(input), input = 0;
        }
        for (int i = 1; i < 3; ++i) {
            if (!fds[i + 1].revents) continue;
            const ssize_t n = read(ours[i], bytes, sizeof(bytes));
            if (n > 0) send_message(i == 1 ? AGENT_OUTPUT : AGENT_ERRORS, bytes, n);
            else if (n == 0 || errno != EAGAIN) ours[i] = -1; // the terminal has EIO without the program
        }
        ended |= fds[4].revents != 0;
        if (ended && (start.flags & AGENT_TTY)) { // whose master may tell of no end
            struct pollfd rest = {ours[1], POLLIN, 0};
            if (ours[1] >= 0 && poll(&rest, 1, 0) <= 0) ours[1] = -1;
        }
    }
    int status = 0;
    waitpid(pid, &status, 0);
    finish(WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status));
    return 0;
}
