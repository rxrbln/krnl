// One user-mode counter interval per CSV row.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "pmu-report.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <set>
#include <sstream>
#include <tuple>

namespace pmu {
using std::string;
using std::string_view;
using Counts = std::map<string, uint64_t>;

// Keep the column order independent of the order in which events arrive.
struct Field {
    string name;
    unsigned lanes = 0;
};
struct Group {
    string name;
    std::vector<Field> fields;
};
const Group fixed = {"", {{"instructions"}, {"cycles"}, {"ref_cycles"}}};
const Group base_groups[] = {
    {"general", {{"branches"}, {"branch_misses"}, {"llc_refs"}, {"llc_misses"}}},
    {"frontend", {{"icache_misses"}, {"mite_uops"}, {"dsb_uops"}, {"undelivered_slots"}}},
    {"memory", {{"l1d_replacements"}, {"l2_fills"}, {"dtlb_load_walks"}, {"l2_stall_cycles"}}},
    {"execution", {{"retired_uops"}, {"issued_uops"}, {"resource_stalls"}, {"divider_cycles"}}},
    {"branch", {{"cond_branches"}, {"cond_misses"}, {"indirect_misp_exec"}, {"return_misp_exec"}}},
    {"llc", {{"llc_refs"}, {"llc_misses"}}},
};
const Group sandy[] = {
    {"simd", {{"fp32_128_issued", 4}, {"fp64_128_issued", 2}, {"fp32_256_issued", 8}, {"fp64_256_issued", 4}}},
    {"fp32", {{"fp32_scalar_issued", 1}, {"fp32_128_issued", 4}, {"fp32_256_issued", 8}, {"fp_assist_cycles"}}},
    {"fp64", {{"fp64_scalar_issued", 1}, {"fp64_128_issued", 2}, {"fp64_256_issued", 4}, {"fp_assist_cycles"}}},
    {"alignment", {{"split_loads"}, {"split_stores"}, {"store_forward_blocks"}, {"address_aliases"}}},
    {"recovery", {{"dsb_mite_penalty_cycles"}, {"recovery_cycles"}, {"memory_order_clears"}, {"ms_uops"}}},
    {"transitions", {{"avx_to_sse"}, {"sse_to_avx"}, {"fp_assist_cycles"}, {"avx_store_assists"}}},
    {"ports", {{"port0_cycles"}, {"port1_cycles"}, {"port2_cycles"}, {"port3_cycles"}, {"port4_cycles"}, {"port5_cycles"}}},
    {"mlp", {{"offcore_outstanding_raw"}, {"offcore_demand_reads"}, {"l1d_miss_cycles"}, {"fill_buffer_full_cycles"}}},
};

struct Event { string group, selector, name; };
// At most six simultaneous user events. Keep add/sub and MAC in separate passes.
const Event zen[] = {
    {"", "instructions", "instructions"}, {"", "cycles", "cycles"}, {"", "ref-cycles", "ref_cycles"},
    {"general", "branches", "branches"}, {"general", "branch-misses", "branch_misses"},
    {"general", "cache-misses", "l2_request_misses"},
    {"frontend", "ic_tag_hit_miss.instruction_cache_miss", "ic_tag_misses"},
    {"frontend", "de_src_op_disp.decoder", "decoder_ops"}, {"frontend", "de_src_op_disp.op_cache", "op_cache_ops"},
    {"memory", "L1-dcache-load-misses", "l1d_load_misses"},
    {"memory", "l2_cache_req_stat.ic_dc_miss_in_l2", "l2_request_misses"},
    {"memory", "ls_l1_d_tlb_miss.all_l2_miss", "l2_dtlb_misses"},
    {"execution", "ex_ret_ops", "retired_macro_ops"}, {"execution", "ex_div_busy", "zen_div_busy"},
    {"execution", "ex_no_retire.load_not_complete", "no_retire_load_cycles"},
    {"simd", "fp_ops_retired_by_width.pack_128_uops_retired", "fp128_uops"},
    {"simd", "fp_ops_retired_by_width.pack_256_uops_retired", "fp256_uops"},
    {"simd", "fp_ops_retired_by_width.pack_512_uops_retired", "fp512_uops"},
    {"fp", "fp_ret_sse_avx_ops.add_sub_flops", "add_sub_flops"},
    {"fp", "fp_ops_retired_by_width.scalar_uops_retired", "fp_scalar_uops"},
    {"fma", "fp_ret_sse_avx_ops.mac_flops", "mac_flops"},
    {"branch", "ex_ret_cond", "cond_branches"}, {"branch", "ex_ret_brn_ind_misp", "indirect_misp_retired"},
    {"branch", "ex_ret_near_ret_mispred", "return_misp_retired"},
};

struct Ratio { string name, numerator, denominator; unsigned scale; };
const Ratio ratios[] = {
    {"ipc", "instructions", "cycles", 1}, {"cycles_per_instruction", "cycles", "instructions", 1},
    {"branch_miss_pct", "branch_misses", "branches", 100}, {"cond_miss_pct", "cond_misses", "cond_branches", 100},
    {"llc_miss_pct", "llc_misses", "llc_refs", 100}, {"llc_mpki", "llc_misses", "instructions", 1000},
    {"avg_pending_l1d_misses", "l1d_miss_cycles", "cycles", 1},
};

static std::vector<string> columns() {
    std::vector<string> names = {"test", "group", "platform", "scope"};
    auto add = [&](const string& s) {
        if (std::find(names.begin(), names.end(), s) == names.end()) names.push_back(s);
    };
    for (auto& f : fixed.fields) add(f.name);
    add("ipc");
    for (auto& g : base_groups) for (auto& f : g.fields) add(f.name);
    for (auto& e : zen) add(e.name);
    for (auto& r : ratios) if (r.name != "avg_pending_l1d_misses") add(r.name);
    for (auto& g : sandy) {
        for (auto& f : g.fields) add(f.name);
        if (g.fields.front().lanes) add(g.name + "_flops_est");
    }
    add("avg_pending_l1d_misses");
    return names;
}

std::optional<uint64_t> number(string_view s) {
    if (s.empty() || s.size() > 20) return {};
    uint64_t n;
    auto r = std::from_chars(s.data(), s.data() + s.size(), n);
    if (r.ec != std::errc{} || r.ptr != s.data() + s.size()) return {};
    return n;
}

const Group* group(string_view name) {
    for (auto& g : base_groups) if (g.name == name) return &g;
    for (auto& g : sandy) if (g.name == name) return &g;
    return nullptr;
}

static Counts snapshot(std::istream& in, const string& cpu, const Group& g) {
    bool found = false, llc = g.name == "llc";
    Row fields;
    for (string line; std::getline(in, line);) {
        std::istringstream tokens(line);
        string kind, id, token;
        if (!(tokens >> kind >> id) || kind != (llc ? "llc" : "pmu") || id != "cpu=" + cpu) continue;
        if (found) return {};
        found = true;
        while (tokens >> token) {
            auto pos = token.find('=');
            if (!pos || pos == string::npos || !fields.emplace(token.substr(0, pos), token.substr(pos + 1)).second)
                return {};
        }
    }
    if (!found || fields.contains("error")) return {};
    fields.try_emplace("group", llc ? "llc" : "general");
    if (fields.at("group") != g.name) return {};
    Counts out;
    auto read = [&](const Group& part) {
        for (auto& f : part.fields) {
            auto key = f.name.starts_with("llc_") ? f.name.substr(4) : f.name;
            if (auto n = number(fields[key])) out[f.name] = *n;
        }
    };
    if (!llc) read(fixed);
    read(g);
    return out;
}

static Counts delta(const Counts& before, const Counts& after) {
    Counts out;
    for (auto& [key, n] : after) {
        auto it = before.find(key);
        if (it == before.end()) continue;
        if (n < it->second) return {}; // Counter reset or reversed snapshots.
        out[key] = n - it->second;
    }
    return out;
}

string selector(string_view name) {
    string s;
    bool found = false;
    for (auto& e : zen) {
        if (!e.group.empty() && e.group != name) continue;
        if (!e.group.empty()) found = true;
        if (!s.empty()) s += ',';
        s += e.selector;
    }
    return found ? "{" + s + "}:u" : "";
}

static Counts perf(std::istream& in, string_view name) {
    Counts out;
    std::set<string> seen;
    uint64_t runtime = 0;
    for (string line; std::getline(in, line);) {
        std::istringstream row(line);
        string value, unit, event, elapsed, pct;
        if (!std::getline(row, value, ';') || !std::getline(row, unit, ';') || !std::getline(row, event, ';')) continue;
        if (event.ends_with(":u")) event.resize(event.size() - 2);
        for (auto& e : zen) {
            if (event != e.selector || (!e.group.empty() && e.group != name)) continue;
            if (!seen.insert(event).second) return {};
            if (!unit.empty() || !std::getline(row, elapsed, ';') || !std::getline(row, pct, ';')) break;
            if (pct != "100" && !(pct.starts_with("100.") && pct.size() > 4 && pct.find_first_not_of('0', 4) == string::npos))
                break;
            auto n = number(value), time = number(elapsed);
            if (!n || !time || !*time) break;
            if (runtime && runtime != *time) return {};
            runtime = *time;
            out[e.name] = *n;
            break;
        }
    }
    return out;
}

static Row report(Row row, const Counts& counts) {
    for (auto& [k, v] : counts) row[k] = std::to_string(v);
    for (auto& r : ratios) {
        auto a = counts.find(r.numerator), b = counts.find(r.denominator);
        if (a == counts.end() || b == counts.end() || !b->second) continue;
        if (r.scale == 100 && a->second > b->second) continue;
        double value = double(a->second) * r.scale / b->second;
        value = std::round(value * 1e6) / 1e6;
        auto format = value > 0 && value < 1e-4 ? std::chars_format::scientific : std::chars_format::fixed;
        char buffer[64];
        auto end = std::to_chars(buffer, buffer + sizeof(buffer), value, format);
        string s(buffer, end.ptr);
        if (s.find_first_of(".e") == string::npos) s += ".0";
        row[r.name] = s;
    }
    return row;
}

Row zen4_row(const string& test, const string& name, std::istream& log) {
    return report({{"test", test}, {"group", name}, {"platform", "zen4"}, {"scope", "task-user"}}, perf(log, name));
}

Row krnl_row(const string& test, const Group& g, uint64_t cpu, std::istream& before, std::istream& after) {
    auto id = std::to_string(cpu);
    auto counts = delta(snapshot(before, id, g), snapshot(after, id, g));
    Row row = report({{"test", test}, {"group", g.name}, {"platform", "sandybridge"}, {"scope", "cpu-user"}}, counts);
    if (!g.fields.front().lanes) return row;
    uint64_t total = 0;
    for (auto& f : g.fields) {
        if (!f.lanes) continue;
        auto it = counts.find(f.name);
        if (it == counts.end() || it->second > (UINT64_MAX - total) / f.lanes) return row;
        total += it->second * f.lanes;
    }
    row[g.name + "_flops_est"] = std::to_string(total);
    return row;
}

static string quote(const string& s) {
    if (s.find_first_of(",\"\r\n") == string::npos) return s;
    string out = "\"";
    for (char c : s) {
        if (c == '"') out += c;
        out += c;
    }
    return out + '"';
}

void csv(std::ostream& out, std::vector<Row>& rows) {
    std::stable_sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
        auto x = std::tie(a.at("group"), a.at("test")), y = std::tie(b.at("group"), b.at("test"));
        return x != y ? x < y : a.at("platform") > b.at("platform"); // Zen 4 first for matching tests.
    });
    auto names = columns();
    for (size_t i = 0; i < names.size(); ++i) out << (i ? "," : "") << names[i];
    out << '\n';
    for (auto& row : rows) {
        for (size_t i = 0; i < names.size(); ++i) {
            if (i) out << ',';
            if (auto it = row.find(names[i]); it != row.end()) out << quote(it->second);
        }
        out << '\n';
    }
}
} // namespace pmu
