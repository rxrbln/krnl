// vrtl: options of the command line
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "options.h"

#include "common/parse_num.h"
#include "libc/stdio.h"
#include "libc/string.h"

#include <string>
#include <vector>

namespace vrtl {

int next_option(int argc, char** argv, const option* table, const char*& name, const char*& value, const option* more) {
    std::string letters = ":";
    std::vector<option> options;
    for (const option* from : {table, more})
        for (const option* o = from; o && o->name; ++o) {
            options.push_back(*o);
            if (o->val) (letters += static_cast<char>(o->val)) += o->has_arg ? ":" : "";
        }
    options.push_back({});
    const char* const text = optind < argc ? argv[optind] : "";
    int index = -1;
    const int got = getopt_long(argc, argv, letters.c_str(), options.data(), &index);
    if (got == -1) return 0;
    if (got == ':') return fprintf(stderr, "vrtl: option '%s' needs a value\n", text), -1;
    if (got == '?') return fprintf(stderr, "vrtl: there is no option '%s'; see vrtl --help\n", text), -1;
    if (index < 0)
        for (index = 0; options[static_cast<size_t>(index)].val != got;) ++index;
    name = options[static_cast<size_t>(index)].name, value = optarg;
    return 1;
}

int bad_option(const char* name, const char* value) {
    fprintf(stderr, "vrtl: --%s does not take '%s'; see vrtl --help\n", name, value ? value : "");
    return -1;
}

bool parse_number(const char* name, const char* value, unsigned long min, unsigned long max, unsigned long& v) {
    if (usr::parse_num(value, min, max, &v)) return true;
    fprintf(stderr, "vrtl: --%s takes %lu to %lu\n", name, min, max);
    return false;
}

bool parse_switch(const char* name, const char* expected, bool& v) {
    const bool off = !strncmp(name, "no-", 3);
    if (strcmp(name + (off ? 3 : 0), expected) != 0) return false;
    v = !off;
    return true;
}

} // namespace vrtl
