// Host tool for krnl /proc/perf and Linux perf stat.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "pmu-report.h"
#include <cstdlib>
#include <fstream>
#include <iostream>

using namespace pmu;
using std::string;
using std::string_view;

static int usage() {
    std::cerr << "usage: pmu-report --events GROUP\n"
                 "       pmu-report [--zen4 TEST GROUP LOG] [--krnl TEST GROUP CPU BEFORE AFTER] ...\n";
    return 2;
}

static std::ifstream open_log(const char* path) {
    std::ifstream file(path);
    if (!file) {
        std::cerr << "cannot open " << path << '\n';
        std::exit(1);
    }
    file.exceptions(std::ios::badbit);
    return file;
}

int main(int argc, char** argv) try {
    if (argc == 2 && string_view(argv[1]) == "--help") {
        usage();
        return 0;
    }
    if (argc == 3 && string_view(argv[1]) == "--events") {
        string s = selector(argv[2]);
        if (s.empty()) return usage();
        std::cout << s << '\n';
        return 0;
    }

    std::vector<Row> rows;
    for (int i = 1; i < argc;) {
        string_view option = argv[i++];
        bool vm = option == "--zen4";
        if ((!vm && option != "--krnl") || argc - i < (vm ? 3 : 5)) return usage();
        string test = argv[i++], name = argv[i++];
        if (vm) {
            if (selector(name).empty()) return usage();
            auto log = open_log(argv[i++]);
            rows.push_back(zen4_row(test, name, log));
        } else {
            auto g = group(name);
            auto cpu = number(argv[i++]);
            if (!g || !cpu) return usage();
            auto before = open_log(argv[i++]), after = open_log(argv[i++]);
            rows.push_back(krnl_row(test, *g, *cpu, before, after));
        }
    }
    if (rows.empty()) return usage();
    csv(std::cout, rows);
    return std::cout ? 0 : 1;
} catch (const std::ios_base::failure& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
