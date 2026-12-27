#!/bin/sh
# Add the krnl service builtin to both copies of the pinned Rivr shell.
# Copyright (C) 2026 René Rebe <rene@exactco.de>
# SPDX-License-Identifier: GPL-2.0-only
set -eu

tmp=$(mktemp "$3.XXXXXX")
trap 'rm -f "$tmp"' EXIT
awk '
    $0 == "fn bool is_builtin(*u8 name) {" {
        names++
        print
        print "    if (strcmp(name, \"svc\") == 0) return true;"
        next
    }
    $0 == "    if (strcmp(cmd, \"echo\") == 0)" {
        dispatch++
        print "    if strcmp(cmd, \"svc\") == 0 {"
        print "        if (argc == 1 || strcmp(argv[1], \"status\") == 0)"
        print "            return exec_external(sh, argv, env_k, env_v);"
        print "        return bi_svc(argc, argv);"
        print "    }"
    }
    { print }
    END {
        if (names != 1 || dispatch != 1) {
            print FILENAME ": expected one is_builtin and one echo dispatch" > "/dev/stderr"
            exit 1
        }
        print ""
    }
' "$1" > "$tmp"
cat "$2" >> "$tmp"
mv "$tmp" "$3"
