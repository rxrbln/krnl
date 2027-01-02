// Freestanding C++ standard library (libcxx) comprehensive userspace self-test
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <limits> // Must work before headers that include type_traits.
static_assert(std::numeric_limits<wchar_t>::is_signed == (wchar_t(-1) < 0));
static_assert(std::numeric_limits<wchar_t>::min() == (wchar_t(-1) < 0 ? -__WCHAR_MAX__ - 1 : 0));

#include <algorithm>
#include <array>
#include <bit>
#include <bitset>
#include <cassert>
#include <cctype>
#include <cfenv>
#include <cfloat>
#include <charconv>
#include <cinttypes>
#include <climits>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <cxxabi.h>
#include <deque>
#include <exception>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <list>
#include <map>
#include <memory>
#include <new>
#include <numeric>
#include <queue>
#include <set>
#include <span>
#include <sstream>
#include <stack>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <pthread.h>
#include <unistd.h>

namespace {

int g_fails = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::fprintf(stderr, "[cxxtest] FAIL line %d: %s\n", __LINE__, #cond); \
            ++g_fails;                                                           \
        }                                                                        \
    } while (0)

// Global static constructor/destructor test
int g_ctor_count = 0;
int g_dtor_count = 0;

struct GlobalTracker {
    int magic;
    GlobalTracker() : magic(0x12345678) { ++g_ctor_count; }
    ~GlobalTracker() { ++g_dtor_count; }
};

GlobalTracker g_tracker;

[[gnu::destructor]] void on_fini() {
    ++g_dtor_count;
}

int get_local_static() {
    static int counter = 41;
    return ++counter;
}

int g_slow_count = 0;
struct Slow {
    int value;
    Slow() : value(0) {
        usleep(20000);
        ++g_slow_count;
        value = 5;
    }
};

// Threads that come while a local static is being made wait for it.
void test_static_in_threads() {
    pthread_t t[4];
    auto use = [](void*) -> void* {
        static Slow slow;
        return slow.value == 5 ? nullptr : &slow;
    };
    for (pthread_t& x : t) CHECK(pthread_create(&x, nullptr, use, nullptr) == 0);
    for (pthread_t& x : t) {
        void* bad = nullptr;
        CHECK(pthread_join(x, &bad) == 0 && bad == nullptr);
    }
    CHECK(g_slow_count == 1);
}

struct alignas(64) OverAligned {
    std::uint64_t data[8];
    OverAligned() {
        for (auto& x : data) x = 0xdeadbeefULL;
    }
};

struct Widget {
    int id;
    static int live;
    explicit Widget(int i) : id(i) { ++live; }
    Widget(const Widget& o) : id(o.id) { ++live; }
    Widget(Widget&& o) noexcept : id(o.id) {
        o.id = -1;
        ++live;
    }
    Widget& operator=(const Widget& o) {
        id = o.id;
        return *this;
    }
    Widget& operator=(Widget&& o) noexcept {
        id = o.id;
        o.id = -1;
        return *this;
    }
    ~Widget() { --live; }
};

int Widget::live = 0;

void test_new_delete() {
    int* p = new int(42);
    CHECK(p != nullptr && *p == 42);
    delete p;

    int* arr = new int[16];
    for (int i = 0; i < 16; ++i) arr[i] = i * 3;
    CHECK(arr[15] == 45);
    delete[] arr;

    int* nt = new (std::nothrow) int(99);
    CHECK(nt != nullptr && *nt == 99);
    delete nt;

    auto* oa = new OverAligned();
    CHECK((reinterpret_cast<std::uintptr_t>(oa) & 63u) == 0u);
    CHECK(oa->data[7] == 0xdeadbeefULL);
    delete oa;

    alignas(Widget) unsigned char buf[sizeof(Widget)];
    Widget* pw = new (buf) Widget(77);
    CHECK(pw->id == 77 && Widget::live == 1);
    pw->~Widget();
    CHECK(Widget::live == 0);
}

void test_vector() {
    std::vector<int> v{5, 3, 1, 4, 2};
    CHECK(v.size() == 5 && !v.empty());
    CHECK(v.front() == 5 && v.back() == 2);
    v.push_back(6);
    v.emplace_back(7);
    CHECK(v.size() == 7 && v[6] == 7);
    v.insert(v.begin() + 1, 99);
    CHECK(v[1] == 99 && v.size() == 8);
    v.erase(v.begin() + 1);
    CHECK(v[1] == 3 && v.size() == 7);

    std::vector<int> v2 = v;
    CHECK(v == v2);
    std::vector<int> v3 = std::move(v2);
    CHECK(v3 == v && v2.empty());

    std::vector<bool> vb{true, false, true};
    CHECK(vb.size() == 3 && vb[0] && !vb[1] && vb[2]);
    vb.push_back(false);
    CHECK(vb.size() == 4 && !vb[3]);

    {
        std::vector<Widget> vw;
        for (int i = 0; i < 20; ++i) vw.emplace_back(i);
        CHECK(Widget::live == 20 && vw[19].id == 19);
    }
    CHECK(Widget::live == 0);
}

void test_string() {
    std::string s = "hello";
    s += " ";
    s.append("world");
    CHECK(s == "hello world");
    CHECK(s.size() == 11 && s.find("world") == 6 && s.rfind('l') == 9);
    CHECK(s.substr(6, 5) == "world");
    s.replace(6, 5, "krnl");
    CHECK(s == "hello krnl");
    CHECK(s.starts_with("hello") && s.ends_with("krnl"));
    CHECK(s.starts_with('h') && !s.starts_with('e') && s.ends_with('l') && !std::string().ends_with('\0') && !std::string_view().starts_with('\0') && std::string_view("5%").ends_with('%'));

    std::string_view sv(s);
    CHECK(sv.size() == 10 && sv.substr(6) == "krnl");

    CHECK(std::to_string(12345) == "12345");
    CHECK(std::to_string(-987) == "-987");
    CHECK(std::stoi("42") == 42);
    CHECK(std::stol("-100000") == -100000L);
    CHECK(std::stoul("ff", nullptr, 16) == 255UL);
    CHECK(std::stoll("9876543210") == 9876543210LL);
    CHECK(std::abs(std::stof("3.25") - 3.25f) < 1e-5f);
    CHECK(std::abs(std::stod("2.71828") - 2.71828) < 1e-5);
}

void test_map_set() {
    std::map<int, std::string> m;
    for (int i = 50; i >= 1; --i) m[i] = std::to_string(i * 10);
    for (int i = 51; i <= 100; ++i) m.emplace(i, std::to_string(i * 10));
    CHECK(m.size() == 100);
    CHECK(m.at(42) == "420");
    CHECK(m.find(101) == m.end());

    // Verify sorted order
    int prev = 0;
    for (const auto& kv : m) {
        CHECK(kv.first == prev + 1);
        prev = kv.first;
    }
    CHECK(prev == 100);

    // Erase every even key to stress RB-tree deletion rebalancing
    for (int i = 2; i <= 100; i += 2) CHECK(m.erase(i) == 1);
    CHECK(m.size() == 50);
    for (int i = 1; i <= 99; i += 2) {
        auto it = m.find(i);
        CHECK(it != m.end() && it->second == std::to_string(i * 10));
    }

    std::multimap<int, int> mm;
    mm.emplace(1, 10);
    mm.emplace(1, 20);
    mm.emplace(2, 30);
    CHECK(mm.count(1) == 2 && mm.size() == 3);

    std::set<int> st{9, 1, 5, 3, 7, 5, 1};
    CHECK(st.size() == 5);
    CHECK(*st.begin() == 1 && *st.rbegin() == 9);
    CHECK(*st.lower_bound(4) == 5 && *st.upper_bound(5) == 7);
    st.erase(5);
    CHECK(st.count(5) == 0 && st.size() == 4);

    std::multiset<int> ms{3, 1, 3, 2, 3};
    CHECK(ms.count(3) == 3 && ms.size() == 5);
}

void test_unordered() {
    std::unordered_map<std::string, int> um;
    for (int i = 0; i < 64; ++i) um["key_" + std::to_string(i)] = i * i;
    CHECK(um.size() == 64);
    CHECK(um.at("key_12") == 144);
    CHECK(um.erase("key_12") == 1);
    CHECK(um.find("key_12") == um.end() && um.size() == 63);

    std::unordered_set<int> us;
    for (int i = 0; i < 50; ++i) us.insert(i % 25);
    CHECK(us.size() == 25);
    CHECK(us.contains(24) && !us.contains(25));
}

void test_other_containers() {
    std::array<int, 4> a{10, 20, 30, 40};
    CHECK(a.size() == 4 && a.at(2) == 30 && std::get<3>(a) == 40);

    std::list<int> l{1, 2, 3};
    l.push_front(0);
    l.push_back(4);
    CHECK(l.size() == 5 && l.front() == 0 && l.back() == 4);
    l.remove(2);
    CHECK(l.size() == 4);

    std::deque<int> d;
    for (int i = 0; i < 10; ++i) d.push_back(i);
    for (int i = 1; i <= 5; ++i) d.push_front(-i);
    CHECK(d.size() == 15 && d.front() == -5 && d.back() == 9);
    d.pop_front();
    d.pop_back();
    CHECK(d.front() == -4 && d.back() == 8);

    std::queue<int> q;
    q.push(1);
    q.push(2);
    CHECK(q.front() == 1 && q.back() == 2);
    q.pop();
    CHECK(q.front() == 2);

    std::stack<int> sk;
    sk.push(10);
    sk.push(20);
    CHECK(sk.top() == 20);
    sk.pop();
    CHECK(sk.top() == 10);

    std::priority_queue<int> pq;
    pq.push(3);
    pq.push(10);
    pq.push(5);
    CHECK(pq.top() == 10);
    pq.pop();
    CHECK(pq.top() == 5);
}

void test_algorithm_numeric() {
    std::vector<int> v(50);
    std::iota(v.begin(), v.end(), 1);
    CHECK(std::accumulate(v.begin(), v.end(), 0) == 1275);
    std::reverse(v.begin(), v.end());
    CHECK(v.front() == 50 && v.back() == 1);
    std::sort(v.begin(), v.end());
    CHECK(std::is_sorted(v.begin(), v.end()));
    CHECK(v.front() == 1 && v.back() == 50);

    std::vector<std::pair<int, int>> ps{{2, 1}, {1, 1}, {2, 2}, {1, 2}, {2, 3}};
    std::stable_sort(ps.begin(), ps.end(),
                     [](const std::pair<int, int>& a, const std::pair<int, int>& b) { return a.first < b.first; });
    CHECK(ps[0].first == 1 && ps[0].second == 1);
    CHECK(ps[1].first == 1 && ps[1].second == 2);
    CHECK(ps[2].first == 2 && ps[2].second == 1);
    CHECK(ps[3].first == 2 && ps[3].second == 2);
    CHECK(ps[4].first == 2 && ps[4].second == 3);

    CHECK(std::min(3, 7) == 3 && std::max(3, 7) == 7);
    CHECK(std::clamp(15, 0, 10) == 10 && std::clamp(-5, 0, 10) == 0);
    CHECK(std::binary_search(v.begin(), v.end(), 25));
    CHECK(*std::lower_bound(v.begin(), v.end(), 25) == 25);
    CHECK(*std::upper_bound(v.begin(), v.end(), 25) == 26);

    std::vector<int> u{1, 1, 2, 2, 2, 3, 4, 4};
    u.erase(std::unique(u.begin(), u.end()), u.end());
    CHECK(u == (std::vector<int>{1, 2, 3, 4}));

    u.erase(std::remove_if(u.begin(), u.end(), [](int x) { return x % 2 == 0; }), u.end());
    CHECK(u == (std::vector<int>{1, 3}));

    CHECK(std::all_of(u.begin(), u.end(), [](int x) { return x % 2 == 1; }));
    CHECK(std::any_of(u.begin(), u.end(), [](int x) { return x == 3; }));
    CHECK(std::none_of(u.begin(), u.end(), [](int x) { return x < 0; }));
    CHECK(std::count(u.begin(), u.end(), 3) == 1);
    CHECK(std::gcd(48, 18) == 6 && std::lcm(12, 18) == 36);
}

void test_memory_functional_tuple() {
    {
        auto up = std::make_unique<Widget>(11);
        CHECK(up && up->id == 11 && Widget::live == 1);
        auto up2 = std::move(up);
        CHECK(!up && up2 && up2->id == 11);
    }
    CHECK(Widget::live == 0);

    {
        auto sp = std::make_shared<Widget>(22);
        std::weak_ptr<Widget> wp = sp;
        CHECK(sp.use_count() == 1 && !wp.expired());
        {
            auto sp2 = wp.lock();
            CHECK(sp2 && sp2->id == 22 && sp.use_count() == 2);
        }
        CHECK(sp.use_count() == 1);
        sp.reset();
        CHECK(wp.expired() && Widget::live == 0);
    }

    int factor = 3;
    std::function<int(int)> fn = [factor](int x) { return x * factor; };
    CHECK(fn && fn(7) == 21);

    auto t = std::make_tuple(1, std::string("abc"), 2.5);
    CHECK(std::get<0>(t) == 1 && std::get<1>(t) == "abc" && std::get<2>(t) == 2.5);
}

void test_streams_and_math() {
    std::ostringstream oss;
    oss << "val=" << 42 << " hex=0x" << std::hex << std::uppercase << 0xab << std::dec << " f=" << std::fixed
        << std::setprecision(2) << 3.14159;
    CHECK(oss.str() == "val=42 hex=0xAB f=3.14");

    std::istringstream iss("123 hello 4.5\nsecond line");
    int iv = 0;
    std::string word;
    double dv = 0.0;
    iss >> iv >> word >> dv;
    CHECK(iv == 123 && word == "hello" && std::abs(dv - 4.5) < 1e-6);

    std::string line;
    std::getline(iss, line); // consume rest of first line
    std::getline(iss, line);
    CHECK(line == "second line");

    std::stringstream ss;
    ss << std::setw(5) << std::setfill('0') << 7;
    CHECK(ss.str() == "00007");

    CHECK(std::isnan(std::numeric_limits<double>::quiet_NaN()));
    CHECK(std::isinf(std::numeric_limits<double>::infinity()));
    CHECK(std::isfinite(1.0));
    CHECK(std::abs(std::sqrt(9.0) - 3.0) < 1e-9);
}

// What GNU's library answers as well
template <class I> int fc(const char* s, I& v) { std::string_view t(s); auto r = std::from_chars(t.data(), t.data() + t.size(), v); return static_cast<int>(r.ec) * 1000 + int(r.ptr - t.data()); }
void test_newer_members() {
    std::vector<std::pair<int, int>> v, w; unsigned x = 1; auto lt = [](auto& a, auto& b) { return a.first < b.first; };
    for (int n = 0; n < 300; ++n) for (int m : {0, n / 3, n}) {
        v.clear(); for (int i = 0; i < n; ++i) v.push_back({int((x = x * 1103515245 + 12345) >> 20 & 31), i});
        w = v; std::stable_sort(v.begin(), v.begin() + m, lt); std::stable_sort(v.begin() + m, v.end(), lt);
        std::inplace_merge(v.begin(), v.begin() + m, v.end(), lt); std::stable_sort(w.begin(), w.end(), lt); if (v != w) CHECK(!"inplace_merge");
    }
    std::unordered_multimap<int, int> u; for (int i = 0; i < 2000; ++i) u.emplace(i % 37 * 16, i);
    for (int k = 0; k < 37; ++k) { int n = 0; long s = 0; for (auto [a, b] = u.equal_range(k * 16); a != b; ++a) { ++n; s += a->second; CHECK(a->first == k * 16); } CHECK(n == int(u.count(k * 16)) && n >= 54 && s > 0); }
    { auto [a, b] = u.equal_range(5); CHECK(a == b && a == u.end()); }
    std::map<int, std::string> m; CHECK(m.try_emplace(1, "a").second && !m.try_emplace(1, "b").second && m[1] == "a"); CHECK(!m.insert_or_assign(1, "c").second && m[1] == "c" && m.insert_or_assign(2, "d").second);
    std::string s = "abcabc"; std::string_view sv = "bc"; CHECK(s.find(sv) == 1 && s.find(sv, 2) == 4 && s.rfind(sv) == 4 && s.find_first_of(sv) == 1 && s.find_last_not_of(sv) == 3); s.replace(1, 2, sv.substr(1)); CHECK(s == "acabc"); s.insert(1, sv); CHECK(s == "abccabc");
    int i = 7; CHECK(fc("2147483647", i) == 10 && i == INT_MAX); CHECK(fc("-2147483648x", i) == 11 && i == INT_MIN); i = 7; CHECK(fc("2147483648", i) == 34010 && i == 7); CHECK(fc("-2147483649", i) == 34011); CHECK(fc("99999999999999999999999z", i) == 34023); CHECK(fc("+1", i) == 22000);
    uint8_t c = 1; CHECK(fc("255", c) == 3 && c == 255); CHECK(fc("256", c) == 34003); int64_t l; CHECK(fc("-9223372036854775808", l) == 20 && l == INT64_MIN); CHECK(fc("9223372036854775808", l) == 34019); uint64_t q; CHECK(fc("18446744073709551615", q) == 20 && q == UINT64_MAX); CHECK(fc("18446744073709551616", q) == 34020);
    double d = 5; CHECK(fc("1.5e3x", d) == 5 && d == 1500); CHECK(fc("1e", d) == 1 && d == 1); CHECK(fc(".5", d) == 2 && d == .5); CHECK(fc("5.", d) == 2 && d == 5); CHECK(fc("-.e", d) == 22000); CHECK(fc(" 1", d) == 22000); CHECK(fc("+1", d) == 22000); CHECK(fc("0x10", d) == 1 && d == 0); CHECK(fc("1e999", d) == 34005); CHECK(fc("1e-999", d) == 34006); CHECK(fc("-0.0", d) == 4 && d == 0); CHECK(fc("-inf", d) == 4 && d < -1e308); CHECK(fc("nan", d) == 3 && d != d); CHECK(fc("infin", d) == 3);
    d = 0; std::string lng = "0." + std::string(200, '0') + "1e201"; CHECK(fc(lng.c_str(), d) == int(lng.size()) && d == 1); float f = 2; CHECK(fc("1e39", f) == 34004 && f == 2); CHECK(fc("0.1", f) == 3 && f == .1f);
    static_assert(std::bit_ceil(0u) == 1 && std::bit_ceil(5u) == 8 && std::bit_ceil(size_t(1) << 40) == size_t(1) << 40 && std::bit_floor(5u) == 4 && std::bit_floor(0u) == 0 && std::bit_width(255u) == 8);
    static_assert(std::countl_zero(uint8_t(1)) == 7 && std::countl_zero(uint64_t(0)) == 64 && std::countr_zero(uint16_t(8)) == 3 && std::countr_zero(0u) == 32 && std::countl_one(uint8_t(0xf0)) == 4 && std::countr_one(7u) == 3);
    static_assert(std::popcount(0xf0f0ull) == 8 && std::has_single_bit(64u) && !std::has_single_bit(0u) && !std::has_single_bit(6u));
    static_assert(std::rotl(uint8_t(0x81), 1) == 3 && std::rotr(uint8_t(0x81), 1) == 0xc0 && std::rotl(1u, -1) == 0x80000000u && std::rotr(1u, 33) == 0x80000000u && std::rotl(5u, 32) == 5u);
    static_assert(std::bit_cast<uint32_t>(1.0f) == 0x3f800000 && std::bit_cast<double>(std::bit_cast<uint64_t>(-2.5)) == -2.5 && std::endian::native != std::endian::big);
    {
        int raw[] = {1, 2, 3, 4}; std::vector<int> v(raw, raw + 4); const std::vector<int>& cv = v; std::array<int, 3> arr{{7, 8, 9}};
        std::span all(v); std::span fixed(raw); std::span<const int> ro = all; std::span<const int> rv(cv), ra(arr), none;
        static_assert(decltype(fixed)::extent == 4 && decltype(all)::extent == std::dynamic_extent && sizeof(fixed) == sizeof(void*) && decltype(fixed.subspan<1>())::extent == 3);
        static_assert(!std::is_convertible_v<std::span<const int>, std::span<int>> && !std::is_constructible_v<std::span<int>, const std::vector<int>&> && !std::is_constructible_v<std::span<int, 2>, int (&)[4]> && !std::is_constructible_v<std::span<long>, std::vector<int>&>);
        all[1] = 5; CHECK(ro[1] == 5 && rv.size() == 4 && ra.back() == 9 && none.empty() && ro.subspan(1, 2).front() == 5 && ro.subspan(3).size() == 1 && ro.subspan(4).empty() && ro.first(2).back() == 5 && fixed.last<2>()[0] == 3 && *ro.rbegin() == 4);
        int sum = 0; for (int i : ro) sum += i; CHECK(sum == 13 && std::as_bytes(ro).size() == 4 * sizeof(int) && std::as_writable_bytes(fixed).data() == reinterpret_cast<std::byte*>(raw));
        std::unordered_map<int, std::string> m{{1, "one"}, {2, "two"}}; const char* const at = m[1].data();
        auto node = m.extract(1); CHECK(node && node.key() == 1 && m.size() == 1 && !m.contains(1)); node.key() = 2;
        auto put = m.insert(std::move(node)); CHECK(!put.inserted && put.position->second == "two" && put.node && !node); put.node.key() = 3;
        CHECK(m.insert(std::move(put.node)).inserted && m.size() == 2 && m[3] == "one" && m.find(3)->second.data() == at); CHECK(!m.extract(9) && !m.insert(m.extract(9)).inserted);
        std::unordered_set<std::string> names{"a", "b"}; auto name = names.extract("a"); name.value() = "c"; CHECK(names.insert(std::move(name)).inserted && names.contains("c") && !names.contains("a") && names.size() == 2);
    }
    {
        struct Base { int b = 1; }; struct Self : Base, std::enable_shared_from_this<Self> { int n = 7; };
        auto sp = std::make_shared<Self>(); const Self& c = *sp; static_assert(std::is_same_v<decltype(c.weak_from_this()), std::weak_ptr<const Self>> && !std::is_constructible_v<std::weak_ptr<Self>, std::weak_ptr<const Self>>);
        auto seen = c.weak_from_this(); CHECK(seen.lock() == sp && seen.lock()->n == 7 && c.shared_from_this() == sp); CHECK(sp.use_count() == 1);
        std::weak_ptr<Self> weak = sp, other = sp; std::weak_ptr<Base> base = weak, moved = std::move(other); CHECK(moved.use_count() == 1 && other.expired()); CHECK(base.lock()->b == 1); base.reset(); base = weak; CHECK(base.lock().get() == sp.get());
        sp.reset(); std::weak_ptr<const Self> late = weak; CHECK(seen.expired() && base.expired() && moved.expired() && !late.lock());
    }
    {
        struct Name { std::string text; operator const std::string&() const { return text; } operator std::string_view() const { return text; } }; // both kinds of string
        const Name n{"ab"}; std::string s(n), t; t = n; CHECK(s == "ab" && t == "ab"); s += n; s.append(n); s.append(n, 1); CHECK(s == "abababb" && s.assign(n, 1, 1) == "b" && s.assign(n) == "ab");
        CHECK(s.insert(1, n) == "aabb" && s.insert(0, n, 1) == "baabb" && s.replace(0, 1, n) == "abaabb" && s.replace(0, 2, n, 1, 1) == "baabb");
        CHECK(s.find(n) == 2 && s.rfind(n) == 2 && s.find_first_of(n) == 0 && s.find_last_of(n) == 4 && s.find_first_not_of(n) == s.npos && s.find_last_not_of(n) == s.npos);
        CHECK(t.compare(n) == 0 && t.compare(1, 1, n) > 0 && t.compare(1, 1, n, 1) == 0 && t.compare(std::string_view("b")) < 0 && t.compare(0, 1, std::string("a")) == 0);
        char word[] = "abc"; std::string w = word; w += word; w.append(word, 2); w += std::string("x"); w += std::string_view("y"); w.append("pqr", 1, 1); CHECK(w == "abcabcabxyq" && w.assign(w, 3, 2) == "ab" && w.assign(w) == "ab" && w.append(w) == "abab" && std::string(w, 1, 2) == "ba");
        static_assert(!std::is_convertible_v<std::string_view, std::string> && std::is_constructible_v<std::string, std::string_view> && !std::is_constructible_v<std::string, int*>);
    }
    const std::string_view views[] = {"a", "bc"}; // strings are made of views, but views do not become strings
    const std::vector<std::string> strings(std::begin(views), std::end(views)); CHECK(strings.size() == 2 && strings[1] == "bc");
    std::bitset<70> b(5); b <<= 66; CHECK(b.count() == 2 && b[66] && b[68]); b >>= 65; CHECK(b == std::bitset<70>(10)); b = ~b; CHECK(b.count() == 68 && !b.all() && b.any()); b.set(); CHECK(b.all()); b <<= 69; CHECK(b.count() == 1 && b.test(69)); CHECK(std::bitset<5>("10110").to_string() == "10110" && std::bitset<5>("10110").to_ulong() == 22); CHECK((std::bitset<4>(3) ^ std::bitset<4>(6)) == std::bitset<4>(5));
}

} // namespace

extern "C" int main() {
    CHECK(g_ctor_count == 1 && g_dtor_count == 0 && g_tracker.magic == 0x12345678);
    CHECK(get_local_static() == 42);
    CHECK(get_local_static() == 43);
    test_static_in_threads();

    test_new_delete();
    test_vector();
    test_string();
    test_map_set();
    test_unordered();
    test_other_containers();
    test_algorithm_numeric();
    test_memory_functional_tuple();
    test_streams_and_math();
    test_newer_members();

    if (g_fails == 0) {
        std::cout << "[cxxtest] ALL PASS" << std::endl;
    } else {
        std::cerr << "[cxxtest] FAILED count=" << g_fails << std::endl;
    }
    return g_fails == 0 ? 0 : 1;
}
