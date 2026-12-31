// Host test: random x87 programs by vrtl's JIT, its interpreter and, on x86-64, the machine itself
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// x87_test [programs [seed]]: the same registers and memory at the end. The programs mean the same with 32 and 64 bits.

#include "host_vm.h"
#include "hw/x86_regs.h"

#include <random>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <vector>

using namespace vrtl;

namespace {

constexpr uint32_t kRam = 0x200000, kCode = 0x10000, kData = 0x40000, kStack = 0x90000, kDataSize = 0x1000;
constexpr uint32_t kFloats = 0, kDoubles = 0x100, kExtended = 0x300, kWords = 0x480, kInts = 0x500, kLongs = 0x600, kBcd = 0x700, kControls = 0x780, kOut = 0x800, kOutEnd = 0xC00, kSave = 0xD00;
constexpr uint32_t kValues = 24; // of each type

class Generator {
public:
    explicit Generator(uint32_t seed, bool functions) : _random(seed), _functions(functions) {}

    std::vector<uint8_t> code{};
    std::vector<uint8_t> data{};

    void make() {
        data.assign(kDataSize, 0);
        for (uint32_t i = 0; i < kValues; ++i) {
            const float f = static_cast<float>(value(below(6) ? 6 : 36));
            const double d = value(below(6) ? 12 : 300);
            const long double x = static_cast<long double>(value(20)) / 3;
            const int16_t w = static_cast<int16_t>(_random() >> below(16));
            int32_t n = static_cast<int32_t>(_random()) >> below(31);
            int64_t l = static_cast<int64_t>(uint64_t{_random()} << 32 | _random()) >> below(63);
            if (i < 4) { // as a float and a double: a signaling NaN, a quiet one, an infinity, a small number
                static constexpr uint32_t kHigh[] = {0x7FA, 0xFFE, 0xFF8, 0x800};
                n = static_cast<int32_t>(kHigh[i] << 20 | (i == 2 ? 0u : 1u + below(0xFFFFF)));
                l = static_cast<int64_t>(uint64_t{i < 3 ? kHigh[i] | 0x7FFu : 0x800u} << 52 | (i == 2 ? 0u : uint64_t{i == 1} << 51 | (1u + below(0xFFFFF))));
            }
            memcpy(&data[kFloats + i * 4u], &f, 4), memcpy(&data[kDoubles + i * 8u], &d, 8), memcpy(&data[kExtended + i * 16u], &x, 10);
            memcpy(&data[kWords + i * 2u], &w, 2), memcpy(&data[kInts + i * 4u], &n, 4), memcpy(&data[kLongs + i * 8u], &l, 8);
        }
        for (uint32_t i = 0; i < 4; ++i)
            for (uint32_t k = 0; k < 9; ++k) data[kBcd + i * 16u + k] = static_cast<uint8_t>(below(10) << 4 | below(10));
        static constexpr uint16_t kPrecision[] = {0x27F, 0x27F, 0x07F, 0x37F};
        const uint16_t cw = kPrecision[below(4)];
        _rounding = below(8) == 0;
        for (uint32_t i = 0; i < 8; ++i) {
            const uint16_t c = static_cast<uint16_t>(i == 0 ? cw | (_rounding ? below(4) << 10 : 0u) : i < 5 ? cw | (i - 1u) << 10 : kPrecision[i - 4u]);
            memcpy(&data[kControls + i * 2u], &c, 2);
        }
        const double quarter = 0.25;
        memcpy(&data[kControls + 16u], &quarter, 8);
        emit({0xDB, 0xE3});               // fninit
        memory(0xD9, 5, kControls);       // fldcw
        fld(), fld();
        for (uint32_t loops = 1u + below(3); loops; --loops) {
            emit({0xB9}), number(below(3) ? 200 : 3000, 4); // mov ecx, n
            const size_t start = code.size();
            for (uint32_t n = 2u + below(6); n; --n) piece();
            emit({0xFF, 0xC9, 0x0F, 0x85}); // dec ecx; jnz start
            number(static_cast<uint32_t>(start - code.size() - 4u), 4);
        }
        emit({0xDF, 0xE0}); // fnstsw ax
        store_status(kOut);
        memory(0xDD, 6, kSave); // fnsave
    }

private:
    uint32_t below(uint32_t n) { return static_cast<uint32_t>(_random()) % n; }
    double value(int32_t digits) {
        static constexpr double kSpecial[] = {0.0, -0.0, 1.0, -1.0, 2.0, 0.5, 3.0, 1e-3, 65536.0, 16777217.0};
        if (below(4) == 0) return kSpecial[below(10)];
        double v = static_cast<double>(static_cast<int32_t>(_random())) / 65536.0;
        for (uint32_t n = below(static_cast<uint32_t>(digits)); n; --n) v = digits > 100 ? v / 10.0 : below(2) ? v * 1.5 : v / 1.5;
        return below(2) ? v : static_cast<double>(static_cast<float>(v));
    }
    void emit(std::initializer_list<uint32_t> bytes) {
        for (const uint32_t b : bytes) code.push_back(static_cast<uint8_t>(b));
    }
    void number(uint32_t v, uint32_t bytes) {
        for (uint32_t i = 0; i < bytes; ++i) emit({v >> i * 8u});
    }
    void memory(uint32_t op, uint32_t reg, uint32_t at) { emit({op, 0x85u | reg << 3}), number(at, 4); } // [ebp + at]
    uint32_t out(uint32_t bytes) { return kOut + 16u + below((kOutEnd - kOut - 32u) / 16u) * 16u + (bytes < 8 ? below(2) * bytes : 0u); }
    void store_status(uint32_t at) {
        emit({0x25}), number(0x45DDu & ~0x80u & ~X87::kExcStack, 4); // and eax: without what vrtl does not report
        emit({0x89, 0x85}), number(at, 4);
    }

    void fld() {
        const uint32_t i = below(kValues);
        ++_depth;
        switch (below(9)) {
        case 0: case 1: return memory(0xD9, 0, kFloats + i * 4u);
        case 2: case 3: return memory(0xDD, 0, kDoubles + i * 8u);
        case 4: return memory(0xDB, 0, kInts + i * 4u);
        case 5: return memory(0xDF, 0, kWords + i * 2u);
        case 6: return below(3) ? memory(0xDD, 0, kDoubles + i * 8u) : memory(0xDB, 5, kExtended + i * 16u);
        case 7: return below(4) ? emit({0xD9, below(2) ? 0xE8u : 0xEEu}) : emit({0xD9, 0xE8u + below(7)}); // constants
        default: return below(4) ? memory(0xDF, 5, kLongs + i * 8u) : memory(0xDF, 4, kBcd + below(4) * 16u);
        }
    }
    void fstp() {
        --_depth;
        switch (below(8)) {
        case 0: case 1: return memory(0xD9, 3, out(4));
        case 2: case 3: return memory(0xDD, 3, out(8));
        case 4: return memory(0xDB, 3, out(4));
        case 5: return memory(0xDF, below(2) ? 3u : 7u, out(8) & ~7u);
        case 6: return below(3) ? memory(0xDD, 3, out(8)) : memory(0xDB, 7, out(8) & ~15u);
        default: return below(4) ? memory(0xD9, 3, out(4)) : memory(0xDF, 6, out(8) & ~15u);
        }
    }
    uint32_t arithmetic() {
        static constexpr uint32_t kOps[] = {0, 0, 1, 1, 4, 5, 6, 7};
        return kOps[below(8)];
    }

    // Leaves the stack as deep as it was, of at least two registers.
    void piece() {
        const uint32_t depth = _depth;
        switch (below(13)) {
        case 12: { // memory is copied
            const uint32_t n = 1u + below(7u - _depth), wide = below(2), integer = below(2);
            for (uint32_t i = 0; i < n; ++i) {
                const uint32_t at = below(3) ? below(kValues) : below(4);
                memory(integer ? wide ? 0xDFu : 0xDBu : wide ? 0xDDu : 0xD9u, integer && wide ? 5u : 0u, wide ? kLongs + at * 8u : kInts + at * 4u);
            }
            if (below(2)) emit({0xD9, 0xC8u | below(n)}); // fxch
            for (uint32_t i = 0; i < n; ++i) memory(integer ? wide ? 0xDFu : 0xDBu : wide ? 0xDDu : 0xD9u, integer && wide ? 7u : 3u, wide ? out(8) & ~7u : out(4));
            break;
        }
        case 0: // conditional
            emit({0xF7, 0xC1}), number(1u << below(4), 4); // test ecx, bit
            {
                emit({0x74, 0});
                const size_t from = code.size();
                for (uint32_t n = 1u + below(2); n && code.size() < from + 40u; --n) simple();
                while (_depth > depth) fstp();
                if (code.size() - from > 127) code.resize(from), _depth = depth;
                code[from - 1u] = static_cast<uint8_t>(code.size() - from);
            }
            break;
        case 1: // a C cast
            fld();
            if (_rounding || below(2)) memory(0xD9, 7, kOut + 4), memory(0xD9, 5, kControls + 8), memory(0xDB, 3, out(4)), memory(0xD9, 5, kOut + 4);
            else memory(0xD9, 5, kControls + 2u + below(4) * 2u), memory(below(2) ? 0xDBu : 0xD9u, 3, out(4)), memory(0xD9, 5, kControls);
            --_depth;
            break;
        case 2: // compare and look
            switch (below(5)) {
            case 0: emit({0xD8, 0xD0u | below(2) << 3 | 1u}); if (code.back() & 8u) --_depth; break;
            case 1: emit({0xDD, 0xE1}); break;
            case 2: emit({0xD9, below(2) ? 0xE4u : 0xE5u}); break;
            case 3: memory(below(2) ? 0xD8u : 0xDCu, 2, kDoubles + below(kValues) * 8u); break;
            default: fld(), fld(), emit({0xDE, 0xD9}), _depth -= 2; break;
            }
            emit({0xDF, 0xE0});
            store_status(out(4));
            while (_depth < depth) fld();
            break;
        case 3: // compare to the flags
            emit({below(2) ? 0xDBu : 0xDFu, (below(2) ? 0xE8u : 0xF0u) | 1u});
            if (code[code.size() - 2u] == 0xDF) --_depth;
            if (below(2)) emit({below(2) ? 0xDAu : 0xDBu, 0xC0u | below(4) << 3}); // fcmov st, st: the flags' use only
            emit({0x70u | (2u + below(6)), 0});
            {
                const size_t from = code.size();
                emit({0xD9, 0xE0}); // fchs
                code[from - 1u] = static_cast<uint8_t>(code.size() - from);
            }
            while (_depth < depth) fld();
            if (below(2)) emit({below(2) ? 0xDAu : 0xDBu, 0xC1u | below(4) << 3});
            break;
        case 4:
            fld();
            if (below(6) == 0) memory(0xDD, 6, kSave), memory(0xDD, 4, kSave); // fnsave, frstor
            simple();
            break;
        case 5: { // exact functions of one or two numbers
            static constexpr uint32_t kExact[] = {0xFA, 0xFC, 0xFD, 0xF8, 0xF5, 0xF4, 0xFA, 0xFC};
            const uint32_t f = kExact[below(8)];
            fld();
            if (f == 0xFA) emit({0xD9, 0xE1}); // fabs
            emit({0xD9, f});
            if (f == 0xF4) ++_depth;
            break;
        }
        case 6:
            if (_functions) {
                static constexpr uint32_t kFunctions[] = {0xF0, 0xF1, 0xF2, 0xF3, 0xF9, 0xFB, 0xFE, 0xFF};
                const uint32_t f = kFunctions[below(8)];
                fld();
                if (f == 0xF1 || f == 0xF3 || f == 0xF9) fld(), --_depth;
                if (f == 0xF0 || f == 0xF9) emit({0xD9, 0xFE}), memory(0xDC, 1, kControls + 16); // fsin and fmul: within what they are defined for
                emit({0xD9, f});
                if (f == 0xF2 || f == 0xFB) ++_depth;
                break;
            }
            [[fallthrough]];
        default:
            for (uint32_t n = 1u + below(5); n; --n) simple();
            break;
        }
        while (_depth > depth) fstp();
        while (_depth < depth) fld();
    }

    void simple() {
        const uint32_t i = below(kValues);
        switch (below(14)) {
        case 0: if (_depth < 6) fld(); break;
        case 1: if (_depth > 2) fstp(); break;
        case 2: memory(0xD8, arithmetic(), kFloats + i * 4u); break;
        case 3: memory(0xDC, arithmetic(), kDoubles + i * 8u); break;
        case 4: memory(below(2) ? 0xDAu : 0xDEu, arithmetic(), kInts + i * 4u); break;
        case 5: case 6: emit({0xD8, 0xC0u | arithmetic() << 3 | below(_depth)}); break;
        case 7: emit({0xDC, 0xC0u | arithmetic() << 3 | below(_depth)}); break;
        case 8: if (_depth > 2) emit({0xDE, 0xC1u | arithmetic() << 3 | (_depth > 3 ? below(2) : 0u)}), --_depth; break;
        case 9: emit({0xD9, 0xC8u | below(_depth)}); break; // fxch
        case 10: if (_depth < 6) emit({0xD9, 0xC0u | below(_depth)}), ++_depth; break;
        case 11: emit({0xD9, below(2) ? 0xE0u : 0xE1u}); break;
        case 12: // ffreep: of another register too, and then of the top that it has emptied
            if (_depth > 3 && below(2)) emit({0xDF, 0xC1, 0xDF, 0xC0}), _depth -= 2;
            else if (_depth > 2) emit({0xDF, 0xC0}), --_depth;
            break;
        default: memory(below(2) ? 0xD9u : 0xDDu, 2, out(8) & ~7u); break;
        }
    }

    std::mt19937 _random;
    uint32_t _depth = 0;
    bool _functions, _rounding = false;
};

// Removes where the instruction and its operand were, the bits that are not reported and what is left in empty registers.
void clean(std::vector<uint8_t>& data) {
    uint8_t* const s = &data[kSave];
    const uint32_t top = (s[5] >> 3) & 7u;
    for (uint32_t i = 0; i < 8; ++i) {
        const uint32_t p = (top + i) & 7u;
        if (((s[8u + p / 4u] >> (p % 4u * 2u)) & 3u) == 3u) memset(s + 28u + i * 10u, 0, 10);
    }
    s[4] &= 0xDD, s[4] &= 0x3F, s[5] &= 0x7D;
    memset(s + 2, 0, 2), memset(s + 6, 0, 2), memset(s + 10, 0, 18);
}

bool simulate(const Generator& g, bool jit, std::vector<uint8_t>& data) {
    Vm vm;
    Console console;
    PciBus pci;
    if (!vm.create_software(kRam, true)) return false;
    Machine machine(vm, console, pci);
    machine.translate(jit);
    uint8_t* const ram = vm.ram_at(0, kRam);
    memcpy(ram + kCode, g.code.data(), g.code.size());
    ram[kCode + g.code.size()] = 0xF4; // hlt
    memcpy(ram + kData, g.data.data(), kDataSize);
    abi::x86::VmRegs r{};
    r.cs = {0x08, hw::kSegCode32, 0xFFFFFFFFu, 0};
    r.ds = r.es = r.ss = r.fs = r.gs = {0x10, hw::kSegData32, 0xFFFFFFFFu, 0};
    r.cr0 = hw::kCr0Pe | hw::kCr0Et;
    r.rip = kCode, r.rsp = kStack, r.rbp = kData, r.rflags = hw::kEflagsFixed;
    vm.set_regs(r);
    const Machine::Stop stop = machine.run();
    data.assign(ram + kData, ram + kData + kDataSize);
    clean(data);
    return stop == Machine::Stop::kHalted;
}

#ifdef __x86_64__
bool native(const Generator& g, std::vector<uint8_t>& data) {
    static uint8_t* const page = static_cast<uint8_t*>(mmap(nullptr, 1u << 16, PROT_READ | PROT_WRITE | PROT_EXEC, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    if (page == MAP_FAILED || g.code.size() + 1u > 1u << 16) return false;
    memcpy(page, g.code.data(), g.code.size());
    page[g.code.size()] = 0xC3; // ret
    data = g.data;
    asm volatile("push %%rbp; mov %1, %%rbp; call *%0; pop %%rbp; fninit" : : "r"(page), "r"(data.data())
                 : "rax", "rcx", "rdx", "memory", "cc", "st", "st(1)", "st(2)", "st(3)", "st(4)", "st(5)", "st(6)", "st(7)");
    clean(data);
    return true;
}
#endif

bool same(const char* what, uint32_t seed, const Generator& g, const std::vector<uint8_t>& got, const std::vector<uint8_t>& want) {
    if (got == want) return true;
    uint16_t cw = 0;
    memcpy(&cw, &g.data[kControls], 2);
    printf("program %u (control word %03X), %s:", seed, cw, what);
    uint32_t shown = 0;
    for (uint32_t i = 0; i < kDataSize && shown < 4; i += 2)
        if (memcmp(&got[i], &want[i], 2)) printf(" [%03X] %02X%02X not %02X%02X", i, got[i + 1u], got[i], want[i + 1u], want[i]), ++shown;
    puts("");
    if (const char* name = getenv("CODE")) {
        FILE* const f = fopen(name, "wb");
        if (f) fwrite(g.code.data(), 1, g.code.size(), f), fclose(f);
    }
    return false;
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t programs = argc > 1 ? static_cast<uint32_t>(strtoul(argv[1], nullptr, 0)) : 200;
    const uint32_t first = argc > 2 ? static_cast<uint32_t>(strtoul(argv[2], nullptr, 0)) : 1;
    uint32_t failed = 0;
    for (uint32_t seed = first; seed < first + programs; ++seed) {
        const bool functions = seed % 4u == 0;
        Generator g(seed, functions);
        g.make();
        std::vector<uint8_t> interpreted{}, translated{}, own{};
        Jit::host_x87 = false;
        if (!simulate(g, false, interpreted) || !simulate(g, true, translated)) {
            printf("program %u did not end\n", seed), ++failed;
            continue;
        }
        bool ok = same("JIT, not as the interpreter", seed, g, translated, interpreted);
#ifdef __x86_64__
        if (native(g, own)) {
            // The last bit of the functions is not defined.
            if (!functions) ok &= same("interpreter, not as the machine", seed, g, interpreted, own);
            Jit::host_x87 = true;
            ok &= simulate(g, true, translated) && same("JIT with the host's x87, not as the machine", seed, g, translated, own);
        }
#endif
        failed += !ok;
    }
    printf("x87_test: %u programs, %u failed\n", programs, failed);
    return failed != 0;
}
