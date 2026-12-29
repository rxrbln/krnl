// vrtl: Android guest /init for android-initrd (binderfs, virtio-fs/blk root, vsock bridge)
// Built as a tiny static nolibc binary by tests/vrtl/mk_linux.sh android-x86_64.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "android_agent.h"

#include <linux/reboot.h>
#include <linux/vm_sockets.h>

static void say(const char* s) { (void)write(1, s, strlen(s)); }

static int has_cmdline_flag(const char* cmdline, const char* flag) {
    const size_t n = strlen(flag);
    const char* p = cmdline;
    while ((p = strstr(p, flag)) != NULL) {
        const int left_ok = (p == cmdline || p[-1] == ' ' || p[-1] == '\t');
        const char right = p[n];
        if (left_ok && (right == '\0' || right == ' ' || right == '\t' || right == '\n')) return 1;
        p += n;
    }
    return 0;
}

static int mount_try(const char* src, const char* dst, const char* fs, unsigned long flags, const char* opts) {
    (void)mkdir(dst, 0755);
    return mount(src, dst, fs, flags, opts);
}

static void setup_binderfs(const char* root) {
    char binder_dir[128], link_path[128], target_path[128];
    static const char* const nodes[] = {"binder", "hwbinder", "vndbinder"};
    snprintf(binder_dir, sizeof(binder_dir), "%s/dev/binderfs", root);
    (void)mkdir(binder_dir, 0755);
    if (mount("binder", binder_dir, "binder", 0, NULL) != 0) return;
    for (int i = 0; i < 3; ++i) {
        snprintf(target_path, sizeof(target_path), "/dev/binderfs/%s", nodes[i]);
        snprintf(link_path, sizeof(link_path), "%s/dev/%s", root, nodes[i]);
        (void)unlink(link_path);
        (void)symlink(target_path, link_path);
    }
}

static int connect_host_bridge(void) {
    const int fd = socket(AF_VSOCK, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_vm sa;
    memset(&sa, 0, sizeof(sa));
    sa.svm_family = AF_VSOCK;
    sa.svm_cid = VMADDR_CID_HOST;
    sa.svm_port = ANDROID_BRIDGE_PORT;
    if (connect(fd, (struct sockaddr*)&sa, sizeof(sa)) != 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static void send_hello(int fd) {
    struct {
        struct AndroidMsgHeader hdr;
        struct AndroidHello hello;
    } msg;
    msg.hdr.type = ANDROID_MSG_HELLO;
    msg.hdr.size = sizeof(msg.hello);
    msg.hello.protocol_version = 1;
    msg.hello.api_level = 0;
    msg.hello.width = 0;
    msg.hello.height = 0;
    (void)write(fd, &msg, sizeof(msg));
}

int main(void) {
    char cmdline[1024];
    memset(cmdline, 0, sizeof(cmdline));

    (void)mount_try("devtmpfs", "/dev", "devtmpfs", 0, NULL);
    (void)mount_try("proc", "/proc", "proc", 0, NULL);
    (void)mount_try("sysfs", "/sys", "sysfs", 0, NULL);

    const int cfd = open("/proc/cmdline", O_RDONLY);
    if (cfd >= 0) {
        (void)read(cfd, cmdline, sizeof(cmdline) - 1);
        close(cfd);
    }

    const int ephemeral = !has_cmdline_flag(cmdline, "vrtl.keep");
    const int use_disk = has_cmdline_flag(cmdline, "vrtl.disk");

    say("vrtl-android: mounting rootfs...\n");

    const char* target = "/mnt/root";
    (void)mkdir("/mnt", 0755);
    (void)mkdir("/mnt/lower", 0755);
    (void)mkdir("/mnt/upper", 0755);
    (void)mkdir("/mnt/root", 0755);

    int mounted = 0;
    if (use_disk) {
        static const char* const fses[] = {"ext4", "erofs", "squashfs", "f2fs"};
        for (int i = 0; i < 4 && !mounted; ++i) {
            if (mount("/dev/vda", ephemeral ? "/mnt/lower" : target, fses[i], ephemeral ? MS_RDONLY : 0, NULL) == 0)
                mounted = 1;
        }
    } else {
        if (mount("system", ephemeral ? "/mnt/lower" : target, "virtiofs", ephemeral ? MS_RDONLY : 0, NULL) == 0)
            mounted = 1;
        else if (mount("root", ephemeral ? "/mnt/lower" : target, "virtiofs", ephemeral ? MS_RDONLY : 0, NULL) == 0)
            mounted = 1;
    }

    if (!mounted) {
        say("vrtl-android: failed to mount Android root filesystem\n");
        (void)reboot(LINUX_REBOOT_CMD_POWER_OFF);
        for (;;) {}
    }

    if (ephemeral) {
        (void)mount("tmpfs", "/mnt/upper", "tmpfs", 0, "size=50%");
        (void)mkdir("/mnt/upper/u", 0755);
        (void)mkdir("/mnt/upper/w", 0755);
        if (mount("overlay", target, "overlay", 0, "lowerdir=/mnt/lower,upperdir=/mnt/upper/u,workdir=/mnt/upper/w") != 0) {
            say("vrtl-android: overlayfs failed, continuing read-only\n");
            target = "/mnt/lower";
        }
    }

    // Mount optional vendor/userdata block devices if present
    if (use_disk) {
        char vpath[128], dpath[128];
        snprintf(vpath, sizeof(vpath), "%s/vendor", target);
        snprintf(dpath, sizeof(dpath), "%s/data", target);
        if (access("/dev/vdb", F_OK) == 0) {
            (void)mount_try("/dev/vdb", vpath, "ext4", MS_RDONLY, NULL);
        }
        if (access("/dev/vdc", F_OK) == 0) {
            (void)mount_try("/dev/vdc", dpath, "ext4", 0, NULL);
        }
    }

    // Mount host APK staging & shared directories via virtio-fs if attached
    {
        char apks_dir[128], host_dir[128];
        snprintf(apks_dir, sizeof(apks_dir), "%s/mnt/vrtl-apks", target);
        snprintf(host_dir, sizeof(host_dir), "%s/mnt/host", target);
        (void)mkdir(apks_dir, 0755);
        (void)mkdir(host_dir, 0755);
        (void)mount("apks", apks_dir, "virtiofs", MS_RDONLY, NULL);
        (void)mount("host", host_dir, "virtiofs", 0, NULL);
    }

    // Bind /dev and mount Android binderfs inside target root
    {
        char dev_dst[128];
        snprintf(dev_dst, sizeof(dev_dst), "%s/dev", target);
        (void)mkdir(dev_dst, 0755);
        (void)mount("/dev", dev_dst, NULL, MS_MOVE, NULL);
        setup_binderfs(target);
    }

    // Notify host bridge over vsock that stage-1 init succeeded
    const int bridge = connect_host_bridge();
    if (bridge >= 0) {
        send_hello(bridge);
        close(bridge);
    }

    if (chdir(target) != 0 || chroot(".") != 0) {
        say("vrtl-android: chroot failed\n");
        (void)reboot(LINUX_REBOOT_CMD_POWER_OFF);
        for (;;) {}
    }

    // Hand off to Android's /init (or /system/bin/init / /sbin/init / /bin/sh fallback)
    char* const argv_init[] = {"/init", NULL};
    char* const envp[] = {"PATH=/sbin:/system/sbin:/system/bin:/system/xbin:/vendor/bin:/bin", NULL};
    execve("/init", argv_init, envp);
    execve("/system/bin/init", argv_init, envp);
    execve("/sbin/init", argv_init, envp);
    char* const argv_sh[] = {"/system/bin/sh", NULL};
    execve("/system/bin/sh", argv_sh, envp);
    execve("/bin/sh", argv_sh, envp);

    say("vrtl-android: no /init or shell found in image\n");
    (void)reboot(LINUX_REBOOT_CMD_POWER_OFF);
    for (;;) {}
}
