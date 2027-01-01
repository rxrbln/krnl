// Writes C++ for rows of pixels from the GLSL of effects, and the GLSL itself for the GPU: glsl2span <out.h> <effect.glsl>...
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// An effect is a function with the name of its file that takes one to four vec4, premultiplied RGBA, and returns one.
// A file with several names them in a line "#pragma effects a b c", which compilers ignore.
// It may use uniforms of floats and no textures. Loops are refused.

#include "core/shader/glsl.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void  free(void* p) { ::free(p); }
void* realloc(void* p, size_t n) { return ::realloc(p, n); }
} // namespace usr

namespace {

using namespace gpu::shader;

[[noreturn]] void fail(const std::string& file, const std::string& what) {
    std::fprintf(stderr, "%s: %s\n", file.c_str(), what.c_str());
    std::exit(1);
}

struct Named {
    std::string file, source, text, name; // `source` is the name of the text
};
struct Effect : Named {
    int         inputs = 0;
    glsl::Program program;
};

// Writes the body of one pixel function, each component of a register as a variable
class Writer {
public:
    Writer(const Effect& e, std::string& out) : _e(e), _m(e.program.fs), _out(out) {}

    void write() {
        check();
        std::vector<bool> used(_m.temps * 4u);
        for (const Inst& i : _m.code)
            if (i.dst.file == File::kTemp) for (uint8_t k = 0; k < 4; ++k) if (i.dst.mask >> k & 1) used[i.dst.index * 4u + k] = true;
        std::string names;
        for (size_t r = 0; r < used.size(); ++r) if (used[r]) names += (names.empty() ? "" : ", ") + temp(static_cast<uint32_t>(r / 4), static_cast<uint8_t>(r % 4)) + "{}";
        if (!names.empty()) _out += "    F " + names + ";\n";
        _out += "    Pixels o{};\n";
        for (const Inst& i : _m.code) inst(i);
        if (!_masks.empty()) fail(_e.file, "an if without its end");
        _out += "    return o;\n";
    }

private:
    static std::string temp(uint32_t r, uint8_t k) { return "r" + std::to_string(r) + "xyzw"[k]; }

    void check() {
        if (!_m.samplers.empty() || !_m.sbufs.empty() || !_m.images.empty()) fail(_e.file, "textures and buffers are not for effects of single pixels");
        if (!_m.arrays.empty()) fail(_e.file, "arrays with a variable index are not supported");
        if (_m.outputs.size() != 1 || _m.outputs[0].sem != Sem::kColor) fail(_e.file, "has to have one colour as its result");
    }

    std::string constant(const Src& s, uint8_t c) const {
        if (s.buf != 0) fail(_e.file, "uniform blocks are not supported");
        const uint32_t word = s.index * 4u + c;
        for (const glsl::Uniform& u : _e.program.uniforms) {
            const uint32_t at = u.offset[glsl::kLinkFragment];
            if (at == glsl::kNoSlot || word < at) continue;
            const uint32_t per = u.col_slots() * 4u, rel = word - at, column = rel / per, row = rel % per;
            if (row >= u.rows || column >= u.array * u.cols) continue;
            std::string n = std::string("c.") + name(u);
            if (u.array > 1 || u.cols > 1) n += "[" + std::to_string(column) + "]";
            if (u.rows > 1) n += "[" + std::to_string(row) + "]";
            return "all(" + n + ")";
        }
        fail(_e.file, "reads a uniform that is not declared");
    }

public:
    std::string name(const glsl::Uniform& u) const {
        std::string n = _e.program.str(u.name);
        if (n.find_first_of(".[") != std::string::npos && n.find('[') != n.size() - 3u) fail(_e.file, "uniform " + n + ": structs are not supported");
        n = n.substr(0, n.find('['));
        return n.rfind("u_", 0) == 0 ? n.substr(2) : n;
    }

private:
    std::string src(const Src& s, uint8_t k, bool number = true) const {
        if (s.rel != kNoRel) fail(_e.file, "a variable index is not supported");
        const uint8_t c = swz_comp(s.swizzle, k);
        std::string v;
        switch (s.file) {
        case File::kTemp: v = temp(s.index, c); break;
        case File::kInput: v = "p" + std::to_string(_m.inputs[s.index].index) + ".c[" + std::to_string(c) + "]"; break;
        case File::kOutput: v = "o.c[" + std::to_string(c) + "]"; break;
        case File::kConst: v = constant(s, c); break;
        case File::kImm: {
            const uint32_t w = _m.imm[s.index * 4u + c];
            float f;
            std::memcpy(&f, &w, 4);
            char t[64];
            if (number && f - f == 0.0f) std::snprintf(t, sizeof(t), "all(%af)", static_cast<double>(f));
            else std::snprintf(t, sizeof(t), "bits(0x%08xu)", w);
            v = t;
            break;
        }
        case File::kNone: fail(_e.file, "an operand is missing");
        }
        if (s.abs) v = "abs(" + v + ")";
        return s.neg ? "-" + v : v;
    }

    void inst(const Inst& i) {
        const auto a = [&](uint8_t k) { return src(i.src[0], k); };
        const auto b = [&](uint8_t k) { return src(i.src[1], k); };
        const auto c = [&](uint8_t k) { return src(i.src[2], k); };
        const auto whole = [&](int n, uint8_t k) { return "is(" + src(i.src[n], k, false) + ")"; };
        switch (i.op) {
        case Op::kNop: return;
        case Op::kRet:
            if (!_masks.empty()) fail(_e.file, "a return inside of an if is not supported");
            return;
        case Op::kIf: {
            const std::string m = "m" + std::to_string(_count++);
            _out += "    const I " + m + " = " + (_masks.empty() ? "" : _masks.back() + " & ") + "(" + whole(0, 0) + " != 0);\n";
            _outer.push_back(_masks.empty() ? "" : _masks.back());
            _masks.push_back(m);
            return;
        }
        case Op::kElse: {
            if (_masks.empty()) fail(_e.file, "an else without if");
            const std::string m = "m" + std::to_string(_count++);
            _out += "    const I " + m + " = " + (_outer.back().empty() ? "" : _outer.back() + " & ") + "~" + _masks.back() + ";\n";
            _masks.back() = m;
            return;
        }
        case Op::kEndIf:
            if (_masks.empty()) fail(_e.file, "the end of an if without it");
            _masks.pop_back();
            _outer.pop_back();
            return;
        default: break;
        }
        const auto value = [&](uint8_t k) -> std::string {
            const auto dot = [&](uint8_t n) {
                std::string v = a(0) + " * " + b(0);
                for (uint8_t j = 1; j < n; ++j) v += " + " + a(j) + " * " + b(j);
                return v;
            };
            const auto compare = [&](const char* op) { return "as(" + a(k) + op + b(k) + ")"; };
            const auto integer = [&](const char* op) { return "as(" + whole(0, k) + op + whole(1, k) + ")"; };
            switch (i.op) {
            case Op::kMov: return src(i.src[0], k, true);
            case Op::kSel: return "sel(" + whole(0, k) + " != 0, " + b(k) + ", " + c(k) + ")";
            case Op::kAdd: return a(k) + " + " + b(k);
            case Op::kMul: return a(k) + " * " + b(k);
            case Op::kMad: return a(k) + " * " + b(k) + " + " + c(k);
            case Op::kDiv: return a(k) + " / " + b(k);
            case Op::kDp2: return dot(2);
            case Op::kDp3: return dot(3);
            case Op::kDp4: return dot(4);
            case Op::kMin: return "min(" + a(k) + ", " + b(k) + ")";
            case Op::kMax: return "max(" + a(k) + ", " + b(k) + ")";
            case Op::kRcp: return "1.0f / " + a(k);
            case Op::kSqrt: return "sqrt(" + a(k) + ")";
            case Op::kRsq: return "1.0f / sqrt(" + a(k) + ")";
            case Op::kExp2: return "exp2(" + a(k) + ")";
            case Op::kLog2: return "log2(" + a(k) + ")";
            case Op::kPow: return "pow(" + a(k) + ", " + b(k) + ")";
            case Op::kFloor: return "floor(" + a(k) + ")";
            case Op::kFract: return a(k) + " - floor(" + a(k) + ")";
            case Op::kSlt: return compare(" < ");
            case Op::kSle: return compare(" <= ");
            case Op::kSeq: return compare(" == ");
            case Op::kSne: return compare(" != ");
            case Op::kSge: return compare(" >= ");
            case Op::kSgt: return compare(" > ");
            case Op::kAnd: return integer(" & ");
            case Op::kOr: return integer(" | ");
            case Op::kXor: return integer(" ^ ");
            case Op::kNot: return "as(~" + whole(0, k) + ")";
            default: fail(_e.file, std::string("the operation ") + op_info(i.op).name + " is not supported in spans yet");
            }
        };
        if (i.dst.rel != kNoRel || (i.dst.file != File::kTemp && i.dst.file != File::kOutput)) fail(_e.file, "writes to a place that is not supported");
        std::string sets;
        _out += "    { ";
        for (uint8_t k = 0; k < 4; ++k) {
            if (!(i.dst.mask >> k & 1)) continue;
            const std::string t = std::string("t") + "xyzw"[k], to = i.dst.file == File::kTemp ? temp(i.dst.index, k) : "o.c[" + std::to_string(k) + "]";
            _out += "const F " + t + " = " + (i.dst.sat ? "sat(" + value(k) + ")" : value(k)) + "; ";
            sets += to + " = " + (_masks.empty() ? t : "sel(" + _masks.back() + ", " + t + ", " + to + ")") + "; ";
        }
        _out += sets + "}\n";
    }

    const Effect& _e;
    const Module& _m;
    std::string&  _out;
    std::vector<std::string> _masks, _outer; // of the ifs that are open
    int _count = 0;
};

// Number of parameters of `vec4 name(vec4 a, ...)`
int parameters(const Effect& e) {
    const size_t at = e.text.find("vec4 " + e.name + "("), end = at == std::string::npos ? at : e.text.find(')', at);
    if (end == std::string::npos) fail(e.file, "has no function vec4 " + e.name + "(vec4 ...)");
    int n = 0;
    for (size_t i = at + 5; (i = e.text.find("vec4", i)) < end; ++i) ++n;
    if (n < 1 || n > 4) fail(e.file, e.name + "() has to take one to four vec4");
    return n;
}

void compile(Effect& e) {
    std::string vs = "#version 120\n", fs = "#version 120\n", body = "void main() {\n    gl_FragColor = " + e.name + "(", set = "void main() {\n    gl_Position = gl_Vertex;\n";
    for (int i = 0; i < e.inputs; ++i) {
        const std::string n = "glsl_in" + std::to_string(i);
        vs += "varying vec4 " + n + ";\n", fs += "varying vec4 " + n + ";\n";
        body += (i ? ", " : "") + n;
        set += "    " + n + " = gl_Vertex;\n";
    }
    vs += set + "}\n";
    fs += "#line 1\n" + e.text + body + ");\n}\n";
    glsl::Options opt;
    glsl::Shader v, f;
    if (!glsl::compile(Stage::kVertex, vs.data(), vs.size(), opt, v)) fail(e.file, v.log.data());
    if (!glsl::compile(Stage::kFragment, fs.data(), fs.size(), opt, f)) fail(e.file, f.log.empty() ? "no memory" : f.log.data());
    if (!glsl::link(v, f, nullptr, 0, e.program)) fail(e.file, e.program.log.empty() ? "no memory" : e.program.log.data());
}

// As glGetUniformLocation() takes it, without [0]
std::string full_name(const Effect& e, const glsl::Uniform& u) {
    const std::string n = e.program.str(u.name);
    return n.substr(0, n.find('['));
}

std::string upper(std::string s) {
    if (!s.empty() && s[0] >= 'a' && s[0] <= 'z') s[0] = static_cast<char>(s[0] - 'a' + 'A');
    return s;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) fail("glsl2span", "<out.h> <effect.glsl>...");
    std::string out = "// Written by tool/glsl2span.cc from glsl/*.glsl, do not edit\n\n#pragma once\n\n#include \"gfx/span.h\"\n\nnamespace gfx::pixel {\n\nusing namespace span;\n";
    std::string all;
    std::vector<Named> effects;
    for (int i = 2; i < argc; ++i) {
        Named e;
        e.file = argv[i];
        const size_t slash = e.file.rfind('/') + 1, dot = e.file.rfind(".glsl");
        if (dot == std::string::npos) fail(e.file, "is not named <effect>.glsl");
        e.source = e.file.substr(slash, dot - slash);
        std::ifstream in(e.file, std::ios::binary);
        std::stringstream text;
        text << in.rdbuf();
        if (!in) fail(e.file, "can not be read");
        e.text = text.str();
        out += "\ninline constexpr char " + e.source + "_glsl[] = R\"glsl(" + e.text + ")glsl\";\n";
        const std::string mark = "#pragma effects ";
        const size_t at = e.text.find("\n" + mark);
        const size_t from = at + 1 + mark.size();
        std::istringstream names(at == std::string::npos ? e.source : e.text.substr(from, e.text.find('\n', from) - from));
        while (names >> e.name) effects.push_back(e);
    }
    for (const Named& n : effects) {
        Effect e;
        static_cast<Named&>(e) = n;
        e.inputs = parameters(e);
        compile(e);
        std::string body, members, numbers;
        int count = 0;
        Writer w(e, body);
        w.write();
        for (const glsl::Uniform& u : e.program.uniforms) {
            if (u.sampler != glsl::kNoSlot) continue;
            if (u.rows != 2 && u.rows != 4) fail(e.file, "uniforms have to be vec2 or vec4");
            members += "    float " + w.name(u);
            if (u.array > 1 || u.cols > 1) members += "[" + std::to_string(u.array * u.cols) + "]";
            if (u.rows > 1) members += "[" + std::to_string(u.rows) + "]";
            members += ";\n";
            ++count;
            numbers += std::string("{\"") + full_name(e, u) + "\", " + std::to_string(u.rows) + ", " + std::to_string(u.array * u.cols) + ", offsetof(" + upper(e.name) + "Numbers, " + w.name(u) + ")}, ";
        }
        const std::string type = upper(e.name) + "Numbers";
        out += "\nstruct " + type + " {\n" + members + "};\n";
        if (count) out += "inline constexpr Number " + e.name + "_numbers[] = {" + numbers + "};\n";
        out += "inline constexpr Shader " + e.name + "_shader = {\"" + e.name + "\", " + e.source + "_glsl, " + std::to_string(e.inputs) + ", " +
               (count ? e.name + "_numbers" : "nullptr") + ", " + std::to_string(count) + "};\n";
        all += " X(" + e.name + ", " + upper(e.name) + ")";
        std::string pixels, rows, list;
        for (int k = 0; k < e.inputs; ++k) {
            const std::string n = std::to_string(k);
            pixels += "const Pixels& p" + n + ", ", rows += ", const T* in" + n, list += ", in" + n;
        }
        out += "inline Pixels " + e.name + "(" + pixels + "[[maybe_unused]] const " + type + "& c) {\n" + body + "}\n";
        out += "// n pixels; `out` may be one of the inputs\ntemplate <class T> void " + e.name + "(T* out" + rows + ", int n, " + type + " c) {\n" +
               "    row(out, n, [&c](const auto&... p) { return " + e.name + "(p..., c); }" + list + ");\n}\n";
    }
    out += "\n} // namespace gfx::pixel\n\n// X(name, Name) for each effect\n#define GFX_PIXEL_EFFECTS(X)" + all + "\n";
    std::ofstream to(argv[1], std::ios::binary);
    to << out;
    to.close();
    if (!to) fail(argv[1], "can not be written");
    return 0;
}
