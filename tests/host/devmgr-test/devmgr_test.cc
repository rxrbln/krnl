// devmgr module-name validation for metadata, lookup, and spawn
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#define _start devmgr_server_start
#include "../../../srv/devmgr/main.cc"
#undef _start

namespace usr {
int32_t close(abi::IoRing&, int32_t) { return 0; }
}

namespace {

void parse(const char* data, size_t len, ModInfo& m, usr::Vec<MatchRule>& rules) {
    rules.reset();
    m = {};
    parse_modinfo(data, len, "fallback-drv", true, m, rules);
}

} // namespace

int main() {
    static constexpr char good[] = "name=e1000-drv\0pci=8086:100e";
    static constexpr char traversal[] = "name=../bin/sh\0pci=8086:100e";
    static constexpr char absolute[] = "name=/bin/sh\0pci=8086:100e";
    static constexpr char hidden[] = "name=.hidden\0pci=8086:100e";
    static constexpr char overlong[] = "name=01234567890123456789012345678901\0pci=8086:100e";
    static constexpr char fallback[] = "pci=8086:100e";

    ModInfo m;
    usr::Vec<MatchRule> rules;
    parse(good, sizeof(good), m, rules);
    CHECK(m.rule_count == 1 && __builtin_strcmp(m.name, "e1000-drv") == 0 && rules.size() == 1);
    parse(traversal, sizeof(traversal), m, rules);
    CHECK(m.rule_count == 0 && m.name[0] == '\0' && rules.empty());
    parse(absolute, sizeof(absolute), m, rules);
    CHECK(m.rule_count == 0 && rules.empty());
    parse(hidden, sizeof(hidden), m, rules);
    CHECK(m.rule_count == 0 && rules.empty());
    parse(overlong, sizeof(overlong), m, rules);
    CHECK(m.rule_count == 0 && rules.empty());
    parse(fallback, sizeof(fallback), m, rules);
    CHECK(m.rule_count == 1 && __builtin_strcmp(m.name, "fallback-drv") == 0);

    abi::IoRing ring{};
    char path[64]{};
    abi::StatInfo st{};
    CHECK(!find_drv_file(ring, "../bin/sh", path, st));
    CHECK(spawn_driver_proc(ring, nullptr, "../bin/sh", true, 0) == abi::kErrPerm);
    return fake::result("devmgr names");
}
