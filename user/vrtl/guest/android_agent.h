// vrtl: messages between "vrtl android" and the Android guest bridge, over vsock
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

// Guest bridge connects to host on this vsock port.
enum { ANDROID_BRIDGE_PORT = 5560 };

struct AndroidMsgHeader {
    uint32_t type;
    uint32_t size; // payload bytes following this header
};

enum AndroidMsgType {
    // Guest -> Host
    ANDROID_MSG_HELLO = 1,         // struct AndroidHello
    ANDROID_MSG_BOOT_COMPLETE = 2, // optional UTF-8 status text
    ANDROID_MSG_RESULT = 3,        // struct AndroidResult + UTF-8 output
    ANDROID_MSG_LOG = 4,           // UTF-8 log line
    // Host -> Guest
    ANDROID_MSG_INSTALL_APK = 16,  // UTF-8 path inside guest (e.g. "/mnt/vrtl-apks/app.apk")
    ANDROID_MSG_LAUNCH_APP = 17,   // UTF-8 "package" or "package/activity"
    ANDROID_MSG_STOP_APP = 18,     // UTF-8 package name
    ANDROID_MSG_SHELL = 19,        // UTF-8 shell command
    ANDROID_MSG_CLIPBOARD = 20,    // bidirectional UTF-8 clipboard text
    ANDROID_MSG_POWEROFF = 21,     // no payload: clean guest poweroff
};

struct AndroidHello {
    uint32_t protocol_version; // 1
    uint32_t api_level;        // 0 if unknown at early boot
    uint32_t width;
    uint32_t height;
};

struct AndroidResult {
    uint32_t request_type;
    int32_t  status; // 0 = ok, non-zero = error/exit code
};
