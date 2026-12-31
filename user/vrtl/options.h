// vrtl: options of the command line
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "libc/getopt.h"

namespace vrtl {

// The next option of the table (or of more), by its long name; val is its letter or 0. Returns 1, 0 at the first operand (optind), or -1
// after a message.
int next_option(int argc, char** argv, const option* table, const char*& name, const char*& value, const option* more = nullptr);
int bad_option(const char* name, const char* value); // says so, returns -1

bool parse_number(const char* name, const char* value, unsigned long min, unsigned long max, unsigned long& v); // prints the limits
bool parse_switch(const char* name, const char* expected, bool& v); // NAME or no-NAME

} // namespace vrtl
