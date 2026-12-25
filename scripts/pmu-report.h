// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <cstdint>
#include <iosfwd>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace pmu {
struct Group;
using Row = std::map<std::string, std::string>;

std::optional<uint64_t> number(std::string_view text);
const Group* group(std::string_view name);
std::string selector(std::string_view name);
Row zen4_row(const std::string& test, const std::string& name, std::istream& log);
Row krnl_row(const std::string& test, const Group& group, uint64_t cpu, std::istream& before, std::istream& after);
void csv(std::ostream& out, std::vector<Row>& rows);
} // namespace pmu
