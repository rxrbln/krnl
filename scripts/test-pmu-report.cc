// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "pmu-report.h"
#include <algorithm>
#include <cassert>
#include <iostream>
#include <sstream>

using namespace pmu;
using std::string;

static Row vm(const string& text) {
    std::istringstream in(text);
    return zen4_row("loop", "general", in);
}

static Row krnl(const string& name, const string& before, const string& after) {
    std::istringstream a(before), b(after);
    auto g = group(name);
    assert(g);
    return krnl_row("loop", *g, 2, a, b);
}

static void intervals() {
    auto v = vm("100;;instructions:u;10;100.00;;\n50;;cycles;10;100.00;;\n"
                "<not supported>;;ref-cycles;0;0.00;;\n0;;branches;10;100.00;;\n"
                "0;;branch-misses;10;100.00;;\n7;;cache-misses;10;100.00;;\n");
    assert(v.at("ipc") == "2.0" && !v.contains("ref_cycles"));
    assert(v.at("l2_request_misses") == "7" && !v.contains("llc_misses"));
    assert(v.at("branches") == "0" && !v.contains("branch_miss_pct"));

    string before = "pmu cpu=2 refs=10 misses=4 cycles=2 instructions=4\n";
    auto k = krnl("general", before, "pmu cpu=1 refs=90\npmu cpu=2 refs=12 misses=4 cycles=12 instructions=14\n");
    assert(k.at("ipc") == "1.0" && k.at("llc_misses") == "0" && !k.contains("l2_request_misses"));
    assert(k.at("llc_miss_pct") == "0.0");
    auto legacy = krnl("llc", "llc cpu=2 refs=1 misses=0", "llc cpu=2 refs=5 misses=1");
    assert(legacy.at("llc_miss_pct") == "25.0" && !legacy.contains("ipc"));

    std::vector<Row> rows{k, v};
    std::ostringstream out;
    csv(out, rows);
    std::istringstream in(out.str());
    string line;
    std::getline(in, line);
    assert(std::count(line.begin(), line.end(), ',') == 81 && line.ends_with(",avg_pending_l1d_misses"));
    std::getline(in, line);
    assert(line.starts_with("loop,general,zen4,task-user,100,50,,2.0,0,0,,,"));
    std::getline(in, line);
    assert(line.starts_with("loop,general,sandybridge,cpu-user,10,10,,1.0,,,2,0,"));
    rows = {v};
    rows.front()["test"] = "a,\"b\"";
    std::ostringstream quoted;
    csv(quoted, rows);
    assert(quoted.str().find("\n\"a,\"\"b\"\"\",general,") != string::npos);

    for (string bad : {"<not counted>", "NaN", "-1", "inf", "1e7", "18446744073709551616"}) {
        auto r = vm(bad + ";;cycles;10;100.00;;\n1;;instructions;10;99.99;;\n");
        assert(!r.contains("instructions") && !r.contains("cycles") && !r.contains("ipc"));
    }
    for (string bad : {"9;;cycles;11;100.00;;", "2;;instructions;10;100.00;;"}) {
        auto r = vm("3;;instructions;10;100.00;;\n" + bad);
        assert(!r.contains("instructions") && !r.contains("ipc"));
    }
    for (string bad : {"error=-1", "refs=1", "group=memory", "refs=55 refs=45", "refs=12\npmu cpu=2 refs=12"}) {
        auto r = krnl("general", before, "pmu cpu=2 instructions=8 " + bad);
        assert(!r.contains("instructions") && !r.contains("llc_refs"));
    }
    assert(!vm("3;;branches;10;100;;\n4;;branch-misses;10;100;;\n").contains("branch_miss_pct"));
}

static void groups() {
    for (auto name : {"general", "frontend", "memory", "execution", "branch", "simd", "fp", "fma"}) {
        auto s = selector(name);
        assert(s.starts_with("{instructions,cycles,ref-cycles,") && s.ends_with("}:u"));
        assert(std::count(s.begin(), s.end(), ',') < 6);
        assert(s.find("add_sub_flops") == string::npos || s.find("mac_flops") == string::npos);
    }
    assert(selector("unknown").empty());

    struct Case { string name, keys, flops; };
    for (auto& c : {
        Case{"simd", "fp32_128_issued fp64_128_issued fp32_256_issued fp64_256_issued", "48"},
        Case{"fp32", "fp32_scalar_issued fp32_128_issued fp32_256_issued fp_assist_cycles", "33"},
        Case{"fp64", "fp64_scalar_issued fp64_128_issued fp64_256_issued fp_assist_cycles", "17"},
        Case{"alignment", "split_loads split_stores store_forward_blocks address_aliases", ""},
        Case{"recovery", "dsb_mite_penalty_cycles recovery_cycles memory_order_clears ms_uops", ""},
        Case{"transitions", "avx_to_sse sse_to_avx fp_assist_cycles avx_store_assists", ""},
        Case{"ports", "port0_cycles port1_cycles port2_cycles port3_cycles port4_cycles port5_cycles", ""},
        Case{"mlp", "offcore_outstanding_raw offcore_demand_reads l1d_miss_cycles fill_buffer_full_cycles", ""},
    }) {
        string prefix = "pmu cpu=2 group=" + c.name, a = prefix, b = prefix, partial = prefix;
        std::istringstream keys(c.keys);
        unsigned n = 0;
        for (string key; keys >> key;) {
            a += " " + key + "=5";
            auto field = " " + key + "=" + std::to_string(5 + ++n);
            b += field;
            if (n > 1) partial += field;
        }
        auto r = krnl(c.name, a, b);
        keys = std::istringstream(c.keys);
        n = 0;
        for (string key; keys >> key;) assert(r.at(key) == std::to_string(++n));
        assert(!r.contains("avg_pending_l1d_misses") && !r.contains("fp128_uops") && !r.contains("add_sub_flops"));
        if (c.flops.empty()) {
            assert(!r.contains("fp32_flops_est"));
            continue;
        }
        auto metric = c.name + "_flops_est";
        assert(r.at(metric) == c.flops && krnl(c.name, a, a).at(metric) == "0");
        assert(!krnl(c.name, a, partial).contains(metric));
    }
    string prefix = "pmu cpu=2 group=mlp l1d_miss_cycles=";
    for (auto& [input, expected] : Row{{"36 cycles=12", "3.0"}, {"0 cycles=0", ""}, {"0 cycles=16", "0.0"},
                                      {"? cycles=5", ""}, {"99 cycles=0", ""}}) {
        auto r = krnl("mlp", prefix + "0 cycles=0", prefix + input);
        assert(r["avg_pending_l1d_misses"] == expected);
    }
}

int main() {
    intervals();
    groups();
    std::cout << "ok pmu-report\n";
}
