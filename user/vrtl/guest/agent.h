// vrtl: messages between "vrtl run" and the init of its Linux guest, over vsock
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

// The guest connects to this port of the host.
enum { AGENT_PORT = 1024 };

struct AgentHeader {
    uint32_t type, size; // of what follows
};

enum AgentType {
    // to the guest
    AGENT_START = 1,     // struct AgentStart
    AGENT_INPUT = 2,     // bytes; none: the end of the input
    AGENT_WINDOW = 3,    // struct AgentWindow
    AGENT_SIGNAL = 4,    // uint32_t, Linux's number
    // to the host
    AGENT_OUTPUT = 16,   // bytes
    AGENT_ERRORS = 17,   // bytes
    AGENT_EXIT = 18,     // uint32_t, as a shell's $?; all files are written
};

struct AgentWindow {
    uint16_t rows, columns, width, height;
};

enum AgentFlags {
    AGENT_TTY = 1,          // a terminal, not pipes
    AGENT_DISK = 2,         // the root is /dev/vda, not the virtio-fs "root"
    AGENT_KEEP = 4,         // changes go to it, not to memory
    AGENT_READ_ONLY = 8,    // no changes at all
    AGENT_NO_NEW_PRIVS = 16, // PR_SET_NO_NEW_PRIVS before exec
};

// Strings with a zero byte each follow: host name, directory, user, name and path and options ("ro" or none) of each
// mounted virtio-fs, arguments, environment.
struct AgentStart {
    uint32_t flags, mounts, arguments, variables;
    struct AgentWindow window;
};
