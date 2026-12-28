// Intel genxml packer generator for the intel-xe and intel-gen6 drivers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// usage: genxml <mesa-genxml-dir> <out-driver.h> <out-decode.h> [gen120 | gen125 | xe2 | gen75 | gen70 | gen60]

#include <algorithm>
#include <cctype>
#include <cstring>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <format>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace genxml {

// Items generated into xe_genxml.h; referenced structs are added automatically.
// A trailing '*' selects every register whose name starts with the given prefix.
const char* const kWhitelist[] = {
    // instructions
    "MI_NOOP", "MI_BATCH_BUFFER_START", "MI_BATCH_BUFFER_END", "MI_LOAD_REGISTER_IMM", "MI_STORE_DATA_IMM", "MI_COPY_MEM_MEM",
    "MI_STORE_REGISTER_MEM", "MI_LOAD_REGISTER_MEM", "MI_LOAD_REGISTER_REG", "MI_MATH", "MI_PREDICATE",
    "MI_FLUSH_DW", "PIPE_CONTROL", "PIPELINE_SELECT", "STATE_BASE_ADDRESS", "STATE_SIP",
    "3DSTATE_BINDING_TABLE_POOL_ALLOC", "3DSTATE_VF", "3DSTATE_VF_STATISTICS", "3DSTATE_VF_TOPOLOGY",
    "3DSTATE_VF_INSTANCING", "3DSTATE_VF_SGVS", "3DSTATE_VF_SGVS_2", "3DSTATE_VERTEX_BUFFERS",
    "3DSTATE_VERTEX_ELEMENTS", "3DSTATE_INDEX_BUFFER", "3DSTATE_URB_VS", "3DSTATE_URB_HS", "3DSTATE_URB_DS",
    "3DSTATE_URB_GS", "3DSTATE_PUSH_CONSTANT_ALLOC_VS", "3DSTATE_PUSH_CONSTANT_ALLOC_HS",
    "3DSTATE_PUSH_CONSTANT_ALLOC_DS", "3DSTATE_PUSH_CONSTANT_ALLOC_GS", "3DSTATE_PUSH_CONSTANT_ALLOC_PS",
    "3DSTATE_VS", "3DSTATE_HS", "3DSTATE_TE", "3DSTATE_DS", "3DSTATE_GS", "3DSTATE_STREAMOUT", "3DSTATE_CLIP",
    "3DSTATE_SF", "3DSTATE_RASTER", "3DSTATE_SBE", "3DSTATE_SBE_SWIZ", "3DSTATE_WM", "3DSTATE_WM_HZ_OP",
    "3DSTATE_PS", "3DSTATE_PS_EXTRA", "3DSTATE_PS_BLEND", "3DSTATE_BLEND_STATE_POINTERS",
    "3DSTATE_CC_STATE_POINTERS", "3DSTATE_WM_DEPTH_STENCIL", "3DSTATE_DEPTH_BUFFER", "3DSTATE_STENCIL_BUFFER",
    "3DSTATE_HIER_DEPTH_BUFFER", "3DSTATE_CLEAR_PARAMS", "3DSTATE_VIEWPORT_STATE_POINTERS_CC",
    "3DSTATE_VIEWPORT_STATE_POINTERS_SF_CLIP", "3DSTATE_SCISSOR_STATE_POINTERS", "3DSTATE_DRAWING_RECTANGLE",
    "3DSTATE_MULTISAMPLE", "3DSTATE_SAMPLE_MASK", "3DSTATE_SAMPLE_PATTERN", "3DSTATE_BINDING_TABLE_POINTERS_VS",
    "3DSTATE_BINDING_TABLE_POINTERS_HS", "3DSTATE_BINDING_TABLE_POINTERS_DS", "3DSTATE_BINDING_TABLE_POINTERS_GS",
    "3DSTATE_BINDING_TABLE_POINTERS_PS", "3DSTATE_SAMPLER_STATE_POINTERS_VS", "3DSTATE_SAMPLER_STATE_POINTERS_HS",
    "3DSTATE_SAMPLER_STATE_POINTERS_DS", "3DSTATE_SAMPLER_STATE_POINTERS_GS", "3DSTATE_SAMPLER_STATE_POINTERS_PS",
    "3DSTATE_CONSTANT_VS", "3DSTATE_CONSTANT_HS", "3DSTATE_CONSTANT_DS", "3DSTATE_CONSTANT_GS",
    "3DSTATE_CONSTANT_PS", "3DSTATE_CONSTANT_ALL", "3DSTATE_PRIMITIVE_REPLICATION", "3DSTATE_AA_LINE_PARAMETERS",
    "3DSTATE_POLY_STIPPLE_OFFSET", "3DSTATE_POLY_STIPPLE_PATTERN", "3DSTATE_LINE_STIPPLE", "3DSTATE_WM_CHROMAKEY",
    "3DSTATE_SO_BUFFER", "3DSTATE_SO_DECL_LIST", "3DSTATE_DEPTH_BOUNDS", "3DSTATE_GATHER_POOL_ALLOC",
    "3DPRIMITIVE",
    "MEDIA_VFE_STATE", "MEDIA_CURBE_LOAD", "MEDIA_INTERFACE_DESCRIPTOR_LOAD", "MEDIA_STATE_FLUSH", "GPGPU_WALKER",
    // structs
    "RENDER_SURFACE_STATE", "SAMPLER_STATE", "SAMPLER_BORDER_COLOR_STATE", "BINDING_TABLE_STATE",
    "VERTEX_BUFFER_STATE", "VERTEX_ELEMENT_STATE", "SF_CLIP_VIEWPORT", "CC_VIEWPORT", "SCISSOR_RECT", "BLEND_STATE",
    "BLEND_STATE_ENTRY", "COLOR_CALC_STATE", "SF_OUTPUT_ATTRIBUTE_DETAIL", "3DSTATE_CONSTANT_BODY",
    "3DSTATE_CONSTANT_ALL_DATA", "INTERFACE_DESCRIPTOR_DATA",
    // registers
    "L3*", "CACHE_MODE*", "CS_CHICKEN*", "CS_DEBUG*", "COMMON_SLICE*", "HIZ*", "INSTPM*", "GT_MODE*",
    "SAMPLER_MODE*", "ROW_CHICKEN*", "HALF_SLICE*", "SLICE_COMMON*", "RCU*", "CHICKEN*", "TCCNTL*", "VFG*",
    "WM_CHICKEN*", "CL_*", "SF_*", "PS_*",
};

// Only Gfx6 has
const char* const kOnlyGfx6[] = {"3DSTATE_URB", "3DSTATE_BINDING_TABLE_POINTERS", "3DSTATE_SAMPLER_STATE_POINTERS",
    "3DSTATE_VIEWPORT_STATE_POINTERS", "3DSTATE_GS_SVB_INDEX", "SF_VIEWPORT", "CLIP_VIEWPORT", "MEDIA_GATEWAY_STATE", "MEDIA_OBJECT"};

// Dropped by Gfx8
const char* const kBeforeGfx8[] = {"MI_LOAD_REGISTER_MEM", "3DSTATE_DEPTH_STENCIL_STATE_POINTERS", "DEPTH_STENCIL_STATE"};

// Added by Gfx12.5 (CFE_STATE and COMPUTE_WALKER replace MEDIA_VFE_STATE and GPGPU_WALKER; the URB_ALLOC packets of
// Gfx12 are required from Gfx12.5 on, ACM vol 2a 3DSTATE_URB_ALLOC_VS)
const char* const kSinceGfx125[] = {"STATE_COMPUTE_MODE", "CFE_STATE", "COMPUTE_WALKER", "3DSTATE_MESH_CONTROL",
    "3DSTATE_TASK_CONTROL", "3DSTATE_URB_ALLOC_VS", "3DSTATE_URB_ALLOC_HS", "3DSTATE_URB_ALLOC_DS", "3DSTATE_URB_ALLOC_GS",
    "3DSTATE_URB_ALLOC_MESH", "3DSTATE_URB_ALLOC_TASK", "3DSTATE_BTD", "3DSTATE_CPSIZE_CONTROL_BUFFER",
    "3DSTATE_VFG", "3DSTATE_3D_MODE", "3DSTATE_SLICE_TABLE_STATE_POINTERS", "3DPRIMITIVE_EXTENDED", "SLICE_HASH_TABLE",
    "POSTSYNC_DATA", "CPS_STATE"};
// Added by Xe2
const char* const kSinceXe2[] = {"3DSTATE_DRAWING_RECTANGLE_FAST", "STATE_SYSTEM_MEM_FENCE_ADDRESS"};
std::vector<std::string_view> selection(std::begin(kWhitelist), std::end(kWhitelist));

[[noreturn]] void fail(const std::string& msg) { throw std::runtime_error(msg); }

std::string readFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) fail("cannot open " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

// ---- minimal XML ----

struct Node {
    std::string tag;
    std::vector<std::pair<std::string, std::string>> attrs;
    std::vector<Node> kids;
    int line = 0;

    const std::string* attr(std::string_view k) const {
        for (const auto& [n, v] : attrs)
            if (n == k) return &v;
        return nullptr;
    }
};

class XmlParser {
public:
    XmlParser(std::string_view src, std::string file) : s_(src), file_(std::move(file)) {}

    Node document() {
        misc();
        Node root = element();
        misc();
        if (i_ != s_.size()) err("trailing content");
        return root;
    }

private:
    [[noreturn]] void err(const std::string& m) const {
        fail(std::format("{}:{}: {}", file_, line(), m));
    }
    int line() const { return 1 + int(std::count(s_.begin(), s_.begin() + std::min(i_, s_.size()), '\n')); }
    bool at(std::string_view t) const { return s_.substr(i_, t.size()) == t; }
    void ws() {
        while (i_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[i_]))) ++i_;
    }
    void skipTo(std::string_view end) {
        const size_t e = s_.find(end, i_);
        if (e == std::string_view::npos) err(std::format("missing '{}'", end));
        i_ = e + end.size();
    }
    // Whitespace, comments, processing instructions and DOCTYPE between elements.
    void misc() {
        for (;;) {
            ws();
            if (at("<!--")) skipTo("-->");
            else if (at("<?")) skipTo("?>");
            else if (at("<!")) skipTo(">");
            else return;
        }
    }
    std::string name() {
        const size_t b = i_;
        while (i_ < s_.size() && (std::isalnum(static_cast<unsigned char>(s_[i_])) || std::strchr("_-.:", s_[i_])))
            ++i_;
        if (b == i_) err("expected name");
        return std::string(s_.substr(b, i_ - b));
    }
    static void utf8(std::string& o, uint32_t c) {
        if (c < 0x80) o += char(c);
        else if (c < 0x800) o += char(0xc0 | c >> 6), o += char(0x80 | (c & 0x3f));
        else if (c < 0x10000) o += char(0xe0 | c >> 12), o += char(0x80 | (c >> 6 & 0x3f)), o += char(0x80 | (c & 0x3f));
        else
            o += char(0xf0 | c >> 18), o += char(0x80 | (c >> 12 & 0x3f)), o += char(0x80 | (c >> 6 & 0x3f)),
                o += char(0x80 | (c & 0x3f));
    }
    std::string unescape(std::string_view v) const {
        std::string o;
        for (size_t k = 0; k < v.size(); ++k) {
            if (v[k] != '&') {
                o += v[k];
                continue;
            }
            const size_t e = v.find(';', k);
            if (e == std::string_view::npos) err("bad entity");
            const std::string_view ent = v.substr(k + 1, e - k - 1);
            if (ent == "amp") o += '&';
            else if (ent == "lt") o += '<';
            else if (ent == "gt") o += '>';
            else if (ent == "quot") o += '"';
            else if (ent == "apos") o += '\'';
            else if (ent.starts_with("#x")) utf8(o, uint32_t(std::stoul(std::string(ent.substr(2)), nullptr, 16)));
            else if (ent.starts_with("#")) utf8(o, uint32_t(std::stoul(std::string(ent.substr(1)))));
            else err("unknown entity &" + std::string(ent) + ";");
            k = e;
        }
        return o;
    }
    Node element() {
        if (!at("<")) err("expected element");
        ++i_;
        Node n;
        n.line = line();
        n.tag = name();
        for (;;) {
            ws();
            if (at("/>")) {
                i_ += 2;
                return n;
            }
            if (at(">")) {
                ++i_;
                break;
            }
            std::string k = name();
            ws();
            if (!at("=")) err("expected '='");
            ++i_;
            ws();
            const char q = i_ < s_.size() ? s_[i_] : 0;
            if (q != '"' && q != '\'') err("expected quote");
            const size_t e = s_.find(q, ++i_);
            if (e == std::string_view::npos) err("unterminated attribute");
            n.attrs.emplace_back(std::move(k), unescape(s_.substr(i_, e - i_)));
            i_ = e + 1;
        }
        for (;;) {
            if (i_ >= s_.size()) err("unterminated <" + n.tag + ">");
            if (at("</")) {
                i_ += 2;
                if (name() != n.tag) err("mismatched </" + n.tag + ">");
                ws();
                if (!at(">")) err("expected '>'");
                ++i_;
                return n;
            }
            if (at("<!--")) skipTo("-->");
            else if (at("<?")) skipTo("?>");
            else if (at("<")) n.kids.push_back(element());
            else ++i_;
        }
    }

    std::string_view s_;
    std::string file_;
    size_t i_ = 0;
};

// ---- genxml model ----

int64_t parseInt(std::string_view s) {
    std::string t(s);
    size_t pos = 0;
    bool neg = false;
    if (!t.empty() && (t[0] == '-' || t[0] == '+')) neg = t[0] == '-', pos = 1;
    int base = 10;
    if (t.compare(pos, 2, "0x") == 0 || t.compare(pos, 2, "0X") == 0) base = 16, pos += 2;
    else if (t.compare(pos, 2, "0b") == 0 || t.compare(pos, 2, "0B") == 0) base = 2, pos += 2;
    else if (t.compare(pos, 2, "0o") == 0 || t.compare(pos, 2, "0O") == 0) base = 8, pos += 2;
    size_t used = 0;
    const uint64_t v = std::stoull(t.substr(pos), &used, base);
    if (pos + used != t.size()) fail("bad number '" + t + "'");
    return neg ? -int64_t(v) : int64_t(v);
}

struct Value {
    std::string name;
    int64_t value = 0;
    bool dontUse = false;
};

struct Group;

struct Field {
    std::string name, type, prefix;
    uint32_t start = 0, end = 0; // bits relative to the enclosing group
    std::optional<int64_t> def;
    std::vector<Value> values;
    int line = 0;
};

struct Elem {
    Field field;
    std::shared_ptr<Group> group; // set for <group>
};

struct Group {
    uint32_t start = 0, count = 1, size = 0;
    std::vector<Elem> elems;
};

enum class Kind { Enum, Struct, Instruction, Register };

struct Item {
    Kind kind{};
    std::string name, file, engine, prefix;
    std::optional<uint32_t> length;
    uint32_t bias = 1;
    std::optional<uint32_t> num;
    Group root;
    std::vector<Value> values; // enum
};

const char* kindName(Kind k) {
    switch (k) {
    case Kind::Enum: return "enum";
    case Kind::Struct: return "struct";
    case Kind::Instruction: return "instruction";
    case Kind::Register: return "register";
    }
    return "?";
}

std::optional<Kind> kindOf(std::string_view tag) {
    if (tag == "enum") return Kind::Enum;
    if (tag == "struct") return Kind::Struct;
    if (tag == "instruction") return Kind::Instruction;
    if (tag == "register") return Kind::Register;
    return std::nullopt;
}

const std::string& req(const Node& n, std::string_view k) {
    const std::string* v = n.attr(k);
    if (!v) fail(std::format("line {}: <{}> lacks {}=", n.line, n.tag, k));
    return *v;
}

Value parseValue(const Node& n) {
    Value v;
    v.name = req(n, "name");
    v.value = parseInt(req(n, "value"));
    if (const auto* d = n.attr("dont_use")) v.dontUse = parseInt(*d) != 0;
    return v;
}

// Both the dword/bits and the old start/end attribute forms are accepted.
void parseGroup(const Node& n, Group& g) {
    for (const Node& k : n.kids) {
        Elem e;
        if (k.tag == "field") {
            Field& f = e.field;
            if (const auto* nm = k.attr("name")) f.name = *nm;
            f.type = req(k, "type");
            if (f.name.empty() && f.type != "mbo" && f.type != "mbz") fail(std::format("line {}: unnamed field", k.line));
            f.line = k.line;
            if (const auto* b = k.attr("bits")) {
                const uint32_t dw = uint32_t(parseInt(req(k, "dword")));
                const size_t c = b->find(':');
                if (c == std::string::npos) fail(std::format("line {}: bad bits", k.line));
                f.end = dw * 32 + uint32_t(parseInt(b->substr(0, c)));
                f.start = dw * 32 + uint32_t(parseInt(b->substr(c + 1)));
            } else {
                f.start = uint32_t(parseInt(req(k, "start")));
                f.end = uint32_t(parseInt(req(k, "end")));
            }
            if (f.end < f.start) fail(std::format("line {}: field {} end < start", k.line, f.name));
            if (const auto* d = k.attr("default")) f.def = parseInt(*d);
            if (const auto* p = k.attr("prefix")) f.prefix = *p;
            for (const Node& v : k.kids)
                if (v.tag == "value") f.values.push_back(parseValue(v));
        } else if (k.tag == "group") {
            auto sub = std::make_shared<Group>();
            if (const auto* dw = k.attr("dword")) {
                sub->start = uint32_t(parseInt(*dw)) * 32;
                if (const auto* ob = k.attr("offset_bits")) sub->start += uint32_t(parseInt(*ob));
            } else {
                sub->start = uint32_t(parseInt(req(k, "start")));
            }
            sub->count = uint32_t(parseInt(req(k, "count")));
            sub->size = uint32_t(parseInt(req(k, "size")));
            parseGroup(k, *sub);
            e.group = std::move(sub);
        } else {
            fail(std::format("line {}: unexpected <{}>", k.line, k.tag));
        }
        g.elems.push_back(std::move(e));
    }
}

Item parseItem(const Node& n, Kind kind, const std::string& file) {
    Item it;
    it.kind = kind;
    it.name = req(n, "name");
    it.file = file;
    if (kind == Kind::Enum) {
        if (const auto* p = n.attr("prefix")) it.prefix = *p;
        for (const Node& v : n.kids)
            if (v.tag == "value") it.values.push_back(parseValue(v));
        return it;
    }
    if (const auto* l = n.attr("length")) it.length = uint32_t(parseInt(*l));
    if (const auto* b = n.attr("bias")) it.bias = uint32_t(parseInt(*b));
    if (const auto* e = n.attr("engine")) it.engine = *e;
    if (const auto* r = n.attr("num")) it.num = uint32_t(parseInt(*r));
    parseGroup(n, it.root);
    return it;
}

struct Spec {
    std::string platform, gen;
    std::vector<std::string> files;
    std::deque<Item> items;
    std::map<std::string, const Item*> byKind[4];
    std::vector<std::string> notes;

    const Item* find(Kind k, const std::string& name) const {
        const auto& m = byKind[int(k)];
        const auto it = m.find(name);
        return it == m.end() ? nullptr : it->second;
    }
    const Item* findStruct(const std::string& n) const { return find(Kind::Struct, n); }
    const Item* findEnum(const std::string& n) const { return find(Kind::Enum, n); }
};

// Loads one genxml file with its imports resolved: own items replace imported items of the same kind and
// name, <exclude> drops imported items by name (as Mesa intel_genxml.py merge_imported()).
std::vector<Item> loadFile(const std::string& dir, const std::string& name, std::set<std::string>& seen,
                           Spec& spec, bool top) {
    if (!seen.insert(name).second) fail("import loop at " + name);
    const std::string src = readFile(dir + "/" + name);
    const Node root = XmlParser(src, name).document();
    if (root.tag != "genxml") fail(name + ": root is not <genxml>");
    spec.files.push_back(name);
    if (top) {
        spec.platform = req(root, "name");
        spec.gen = req(root, "gen");
    }
    std::vector<Item> own;
    std::vector<std::vector<Item>> imported;
    for (const Node& n : root.kids) {
        if (n.tag == "import") {
            const std::string& in = req(n, "name");
            if (in.find('/') != std::string::npos) fail(name + ": directories not allowed in import");
            std::set<std::string> excl;
            for (const Node& e : n.kids)
                if (e.tag == "exclude") excl.insert(req(e, "name"));
            std::vector<Item> sub = loadFile(dir, in, seen, spec, false);
            std::erase_if(sub, [&](const Item& i) { return excl.contains(i.name); });
            imported.push_back(std::move(sub));
        } else if (const auto k = kindOf(n.tag)) {
            own.push_back(parseItem(n, *k, name));
        } else {
            fail(std::format("{}:{}: unexpected <{}>", name, n.line, n.tag));
        }
    }
    std::set<std::pair<int, std::string>> keys;
    for (const Item& i : own)
        if (!keys.emplace(int(i.kind), i.name).second)
            std::fprintf(stderr, "genxml: note: %s defines %s %s twice\n", name.c_str(), kindName(i.kind), i.name.c_str());
    for (auto& sub : imported)
        for (Item& i : sub)
            if (keys.emplace(int(i.kind), i.name).second) own.push_back(std::move(i));
    return own;
}

// Dword aligned multi-dword struct fields one bit wider than the struct (an inclusive end, COMPUTE_WALKER body
// 1216:0) are clamped to the struct length, as Mesa packs struct fields with the struct's own length.
void clampStructFields(Spec& spec, Item& it, Group& g) {
    for (Elem& e : g.elems) {
        if (e.group) {
            clampStructFields(spec, it, *e.group);
            continue;
        }
        Field& f = e.field;
        const auto s = spec.byKind[int(Kind::Struct)].find(f.type);
        if (s == spec.byKind[int(Kind::Struct)].end() || !s->second->length || f.start % 32) continue;
        const uint32_t bits = *s->second->length * 32;
        if (bits > 32 && f.end - f.start + 1 == bits + 1) {
            spec.notes.push_back(std::format("{}: struct field {} bits {}..{} clamped to {} {} dwords", it.name, f.name,
                                             f.start, f.end, f.type, bits / 32));
            f.end = f.start + bits - 1;
        }
    }
}

Spec loadSpec(const std::string& dir, const std::string& file) {
    Spec spec;
    std::set<std::string> seen;
    for (Item& i : loadFile(dir, file, seen, spec, true)) spec.items.push_back(std::move(i));
    for (const Item& i : spec.items) spec.byKind[int(i.kind)].emplace(i.name, &i);
    for (Item& i : spec.items) clampStructFields(spec, i, i.root);
    return spec;
}

// ---- naming (Mesa util.py safe_name, plus dropping anything else that is not an identifier char) ----

std::string toAlnum(std::string_view n) {
    static const std::string_view nono = " /[]()-:.,=>#&*'\"+\\";
    std::string o;
    for (const char c : n)
        if (nono.find(c) == std::string_view::npos && (std::isalnum(static_cast<unsigned char>(c)) || c == '_'))
            o += c;
    if (o.empty()) fail("name '" + std::string(n) + "' has no identifier characters");
    return o;
}

std::string safeName(std::string_view n) {
    std::string s = toAlnum(n);
    return std::isalpha(static_cast<unsigned char>(s[0])) ? s : "_" + s;
}

std::string typeName(std::string_view n) {
    std::string s = toAlnum(n);
    return std::isalpha(static_cast<unsigned char>(s[0])) ? s : "T" + s;
}

std::string upper(std::string s) {
    for (char& c : s) c = char(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

// ---- field classification ----

enum class Cat { Uint, Int, Bool, Float, Ufixed, Sfixed, Address, Offset, Mbo, Mbz, Enum, Struct };

struct TypeInfo {
    Cat cat{};
    uint32_t frac = 0;
    const Item* ref = nullptr; // struct or enum
};

TypeInfo classify(const Spec& spec, const std::string& t) {
    static const std::map<std::string, Cat> base = {
        {"uint", Cat::Uint}, {"int", Cat::Int}, {"bool", Cat::Bool}, {"float", Cat::Float},
        {"address", Cat::Address}, {"offset", Cat::Offset}, {"mbo", Cat::Mbo}, {"mbz", Cat::Mbz}};
    if (const auto it = base.find(t); it != base.end()) return {it->second};
    if (t.size() > 3 && (t[0] == 'u' || t[0] == 's') && std::isdigit(static_cast<unsigned char>(t[1]))) {
        const size_t dot = t.find('.');
        if (dot != std::string::npos)
            return {t[0] == 'u' ? Cat::Ufixed : Cat::Sfixed, uint32_t(parseInt(t.substr(dot + 1)))};
    }
    if (const Item* s = spec.findStruct(t)) return {Cat::Struct, 0, s};
    if (const Item* e = spec.findEnum(t)) return {Cat::Enum, 0, e};
    fail("unknown field type '" + t + "'");
}

const std::set<std::string> kKeywords = {
    "alignas", "alignof", "and", "asm", "auto", "bool", "break", "case", "catch", "char", "class", "const",
    "constexpr", "continue", "default", "delete", "do", "double", "else", "enum", "explicit", "export", "extern",
    "false", "float", "for", "friend", "goto", "if", "inline", "int", "long", "mutable", "namespace", "new",
    "not", "operator", "or", "private", "protected", "public", "register", "return", "short", "signed", "sizeof",
    "static", "struct", "switch", "template", "this", "throw", "true", "try", "typedef", "union", "unsigned",
    "using", "virtual", "void", "volatile", "while", "xor", "pack", "kLength", "kMaxLength", "kBias", "kNum", "n", "v"};

std::string memberName(std::string_view n) {
    if (n.empty()) return "";
    std::string s = safeName(n);
    return kKeywords.contains(s) ? s + "_" : s;
}

// A field with absolute bit positions and its C++ member access path.
struct Leaf {
    const Field* f = nullptr;
    std::string path;
    uint32_t start = 0, end = 0;
};

// Fixed-count groups are expanded, variable (count 0) groups are skipped unless 'var' collects them.
void flatten(const Group& g, uint32_t base, const std::string& dim, std::vector<Leaf>& out,
             std::vector<std::pair<uint32_t, const Group*>>* var = nullptr) {
    for (const Elem& e : g.elems) {
        if (!e.group) {
            out.push_back({&e.field, memberName(e.field.name) + dim, base + e.field.start, base + e.field.end});
            continue;
        }
        const Group& s = *e.group;
        if (s.count == 0) {
            if (var) var->emplace_back(base + s.start, &s);
            continue;
        }
        for (uint32_t i = 0; i < s.count; ++i)
            flatten(s, base + s.start + i * s.size, s.count > 1 ? std::format("{}[{}]", dim, i) : dim, out, var);
    }
}

// Dwords covered by fixed fields; may exceed the declared length (MI_STORE_DATA_IMM qword form).
uint32_t fieldExtent(const Item& it) {
    std::vector<Leaf> leaves;
    flatten(it.root, 0, "", leaves);
    uint32_t n = 0;
    for (const Leaf& l : leaves) n = std::max(n, l.end / 32 + 1);
    return n;
}

uint32_t itemLength(const Item& it) { return it.length ? *it.length : fieldExtent(it); }

std::string hex(uint64_t v) { return std::format("0x{:x}", v); }

std::string cstr(std::string_view s) {
    std::string o = "\"";
    for (const char c : s) {
        if (c == '"' || c == '\\') o += '\\';
        o += c;
    }
    return o + "\"";
}

// ---- item selection ----

bool selected(const Item& it) {
    for (std::string_view w : selection) {
        if (w.ends_with('*')) {
            if (it.kind == Kind::Register && it.name.starts_with(w.substr(0, w.size() - 1))) return true;
        } else if (it.kind != Kind::Register && it.kind != Kind::Enum && it.name == w) {
            return true;
        }
    }
    return false;
}

void addStructDeps(const Spec& spec, const Group& g, std::vector<const Item*>& out, std::set<const Item*>& done);

void addItem(const Spec& spec, const Item* it, std::vector<const Item*>& out, std::set<const Item*>& done) {
    if (!done.insert(it).second) return;
    addStructDeps(spec, it->root, out, done);
    out.push_back(it);
}

void addStructDeps(const Spec& spec, const Group& g, std::vector<const Item*>& out, std::set<const Item*>& done) {
    for (const Elem& e : g.elems) {
        if (e.group) addStructDeps(spec, *e.group, out, done);
        else if (const Item* s = spec.findStruct(e.field.type)) addItem(spec, s, out, done);
    }
}

// Whitelisted items in dependency order (structs before their users).
std::vector<const Item*> selectItems(const Spec& spec, std::vector<std::string>* notes = nullptr) {
    std::vector<const Item*> out;
    std::set<const Item*> done;
    for (std::string_view w : selection) {
        if (w.ends_with('*')) {
            bool any = false;
            for (const auto& [n, it] : spec.byKind[int(Kind::Register)])
                if (n.starts_with(w.substr(0, w.size() - 1))) addItem(spec, it, out, done), any = true;
            if (!any && notes) notes->push_back(std::format("no register matches {}", w));
            continue;
        }
        const std::string n(w);
        const Item* it = spec.find(Kind::Instruction, n);
        if (!it) it = spec.findStruct(n);
        if (it) addItem(spec, it, out, done);
        else if (notes) notes->push_back(std::format("{} not in {} (with imports), skipped", n, spec.files[0]));
    }
    return out;
}

// ---- driver header ----

class DriverGen {
public:
    explicit DriverGen(const Spec& spec) : spec_(spec) {}

    std::string run(const std::vector<const Item*>& items) {
        for (const Item* it : items) names_.emplace(typeName(it->name), it);
        if (names_.size() != items.size()) fail("item type name collision");
        std::string body;
        for (const Item* it : items) body += item(*it);
        return enums(items) + body;
    }

    std::set<std::string> usedFiles(const std::vector<const Item*>& items) const {
        std::set<std::string> f;
        for (const Item* it : items) f.insert(it->file);
        for (const Item* e : enumsUsed_) f.insert(e->file);
        return f;
    }

    std::vector<std::string> notes;

private:
    std::string memberType(const Field& f, const TypeInfo& t) const {
        const uint32_t w = f.end - f.start + 1;
        switch (t.cat) {
        case Cat::Address:
        case Cat::Offset: return "uint64_t";
        case Cat::Uint:
        case Cat::Enum: return w > 32 ? "uint64_t" : "uint32_t";
        case Cat::Int: return w > 32 ? "int64_t" : "int32_t";
        case Cat::Bool: return "bool";
        case Cat::Float:
        case Cat::Ufixed:
        case Cat::Sfixed: return "float";
        case Cat::Struct: return typeName(t.ref->name);
        default: return "";
        }
    }

    void collectEnums(const Group& g, std::set<const Item*>& used) const {
        for (const Elem& e : g.elems) {
            if (e.group) collectEnums(*e.group, used);
            else if (const Item* en = spec_.findEnum(e.field.type)) used.insert(en);
        }
    }

    // Enums referenced by generated fields as global constants, Mesa style names (PREFIX_VALUE upper case).
    std::string enums(const std::vector<const Item*>& items) {
        std::set<const Item*> used;
        for (const Item* it : items) collectEnums(it->root, used);
        std::vector<const Item*> sorted(used.begin(), used.end());
        std::sort(sorted.begin(), sorted.end(), [](const Item* a, const Item* b) { return a->name < b->name; });
        enumsUsed_ = sorted;
        std::map<std::string, int64_t> seen;
        std::string o;
        for (const Item* e : sorted) {
            o += std::format("// enum {}\n", e->name);
            for (const Value& v : e->values) {
                std::string n = upper(e->prefix.empty() ? safeName(v.name) : safeName(e->prefix) + "_" + safeName(v.name));
                if (const auto s = seen.find(n); s != seen.end()) {
                    if (s->second == v.value) continue;
                    const std::string r = upper(safeName(e->name)) + "_" + n;
                    notes.push_back(std::format("enum value {} of {} collides, emitted as {}", n, e->name, r));
                    n = r;
                }
                if (names_.contains(n)) {
                    notes.push_back(std::format("enum value {} collides with a struct name, emitted as {}_", n, n));
                    n += "_";
                }
                seen.emplace(n, v.value);
                o += std::format("inline constexpr {} {} = {};\n", v.value < 0 ? "int32_t" : "uint32_t", n, v.value);
            }
            o += "\n";
        }
        return o;
    }

    void members(const Item& it, const Group& g, const std::string& dim, bool top, std::string& o,
                 std::set<std::string>& used) {
        for (const Elem& e : g.elems) {
            if (e.group) {
                const Group& s = *e.group;
                if (s.count == 0) {
                    o += std::format("    // variable length: {}-bit elements from dword {} bit {}, appended by "
                                     "the caller:\n",
                                     s.size, s.start / 32, s.start % 32);
                    std::vector<Leaf> leaves;
                    flatten(s, 0, "", leaves);
                    for (const Leaf& l : leaves)
                        o += std::format("    //   {} (bits {}..{}, {})\n", l.f->name, l.start, l.end, l.f->type);
                    continue;
                }
                members(it, s, s.count > 1 ? std::format("{}[{}]", dim, s.count) : dim, false, o, used);
                continue;
            }
            const Field& f = e.field;
            const TypeInfo t = classify(spec_, f.type);
            const std::string type = memberType(f, t);
            if (type.empty()) continue;
            const std::string n = memberName(f.name);
            if (!used.insert(n).second) fail(std::format("{}: duplicate member {}", it.name, n));
            std::string init;
            if (!dim.empty()) init = "{}";
            else if (t.cat == Cat::Struct) init = "{}";
            else if (top && it.kind == Kind::Instruction && f.def) init = std::format(" = {}", *f.def);
            else if (type == "bool") init = " = false";
            else if (type == "float") init = " = 0.0f";
            else init = " = 0";
            o += std::format("    {} {}{}{};\n", type, n, dim, init);
        }
    }

    // Field-local <value>s as static constants (Mesa: [prefix_]name).
    void values(const Item& it, const Group& g, std::string& o, std::map<std::string, int64_t>& seen, const std::set<std::string>& mem) {
        for (const Elem& e : g.elems) {
            if (e.group) {
                values(it, *e.group, o, seen, mem);
                continue;
            }
            const Field& f = e.field;
            for (const Value& v : f.values) {
                std::string n = safeName(v.name);
                if (!f.prefix.empty()) n = toAlnum(f.prefix) + "_" + (n[0] == '_' ? n.substr(1) : n);
                if (const auto s = seen.find(n); s != seen.end() && s->second == v.value) continue;
                if (seen.contains(n) || mem.contains(n) || kKeywords.contains(n)) {
                    const std::string r = safeName(f.name) + "_" + n;
                    notes.push_back(std::format("{}: value {} collides, emitted as {}", it.name, n, r));
                    n = r;
                }
                if (!seen.emplace(n, v.value).second) fail("cannot dedupe value " + n);
                o += std::format("    static constexpr {} {} = {};\n", v.value < 0 ? "int32_t" : "uint32_t", n, v.value);
            }
        }
    }

    std::string valueExpr(const Leaf& l, const TypeInfo& t, uint32_t rs, uint32_t re) const {
        switch (t.cat) {
        case Cat::Uint:
        case Cat::Enum:
        case Cat::Bool: return std::format("detail::u({}, {}, {})", l.path, rs, re);
        case Cat::Int: return std::format("detail::i({}, {}, {})", l.path, rs, re);
        case Cat::Float:
            if (re - rs != 31) fail(l.f->name + ": float field is not 32 bits wide");
            return std::format("detail::f({}, {})", l.path, rs);
        case Cat::Ufixed:
        case Cat::Sfixed:
            if (re - rs >= 32) fail(l.f->name + ": fixed point field wider than 32 bits");
            if (t.cat == Cat::Sfixed) return std::format("detail::sf({}, {}, {}, {})", l.path, rs, re, t.frac);
            return std::format("detail::uf({}, {}, {}, {})", l.path, rs, re, t.frac);
        case Cat::Address:
        case Cat::Offset: return std::format("detail::a({}, {}, {})", l.path, rs, re);
        case Cat::Mbo: return hex(((re - rs + 1 >= 64) ? ~0ull : (1ull << (re - rs + 1)) - 1) << rs) + "ull";
        default: fail("valueExpr");
        }
    }

    // Emits 'dw[d] |= v' for a field part; parts at or beyond 'len' are written only if n covers them.
    static std::string put(uint32_t d, uint32_t re, const std::string& v, uint32_t len) {
        if (re < 32) {
            const std::string s = std::format("dw[{}] |= uint32_t({});", d, v);
            return d < len ? "        " + s + "\n" : std::format("        if (n > {}) {}\n", d, s);
        }
        if (d + 1 < len) return std::format("        detail::put2(dw + {}, {});\n", d, v);
        return std::format("        {{\n            const uint64_t v = {};\n            {}dw[{}] |= uint32_t(v);\n"
                           "            if (n > {}) dw[{}] |= uint32_t(v >> 32);\n        }}\n",
                           v, d < len ? "" : std::format("if (n > {}) ", d), d, d + 1, d + 1);
    }

    // len: declared length; ext: field extent when fields lie beyond it (then pack takes the dword count)
    std::string pack(const Item& it, uint32_t len, uint32_t ext) {
        std::vector<Leaf> leaves;
        flatten(it.root, 0, "", leaves);
        std::string pre, o;
        for (const Leaf& l : leaves) {
            const TypeInfo t = classify(spec_, l.f->type);
            if (t.cat == Cat::Mbz) continue;
            const uint32_t d = l.start / 32, rs = l.start % 32, re = l.end - d * 32;
            const std::string& path = l.path;
            if (t.cat == Cat::Struct) {
                const uint32_t sl = itemLength(*t.ref), w = l.end - l.start + 1;
                if (rs == 0 && w % 32 == 0) {
                    if (w != sl * 32) fail(std::format("{}: struct field {} width != struct length", it.name, l.f->name));
                    if (l.end >= len * 32) fail(std::format("{}: struct field {} beyond length", it.name, l.f->name));
                    pre += std::format("        {}.pack(dw + {});\n", path, d);
                    continue;
                }
                if (sl != 1 || w > 32) fail(std::format("{}: unaligned multi-dword struct field {}", it.name, l.f->name));
                o += put(d, re, std::format("detail::st({}, {}, {})", path, rs, re), len);
                continue;
            }
            if (re >= 64) fail(std::format("{}: field {} spans more than 64 bits", it.name, l.f->name));
            o += put(d, re, valueExpr(l, t, rs, re), len);
        }
        if (len == 0 && ext == 0) return "    void pack(uint32_t*) const {}\n";
        if (ext > len)
            return std::format("    void pack(uint32_t* dw, uint32_t n = kLength) const {{\n"
                               "        for (uint32_t i = 0; i < n; ++i) dw[i] = 0;\n{}{}    }}\n",
                               pre, o);
        return std::format("    void pack(uint32_t* dw) const {{\n        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;\n"
                           "{}{}    }}\n",
                           pre, o);
    }

    std::string item(const Item& it) {
        const uint32_t len = itemLength(it), ext = fieldExtent(it);
        std::string o = std::format("// {} {} ({})\nstruct {} {{\n", kindName(it.kind), it.name, it.file, typeName(it.name));
        o += std::format("    static constexpr uint32_t kLength = {};\n", len);
        if (ext > len) {
            o += std::format("    // fields extend beyond kLength: pack(dw, n) writes n (kLength..kMaxLength) dwords, the\n"
                             "    // parts beyond n are dropped; set DWordLength = n - kBias\n"
                             "    static constexpr uint32_t kMaxLength = {};\n", ext);
            notes.push_back(std::format("{}: fields extend to {} dwords beyond length {} (kMaxLength)", it.name, ext, len));
        }
        if (it.kind == Kind::Instruction) o += std::format("    static constexpr uint32_t kBias = {};\n", it.bias);
        if (it.num) o += std::format("    static constexpr uint32_t kNum = {};\n", hex(*it.num));
        std::string m;
        std::set<std::string> used;
        members(it, it.root, "", true, m, used);
        std::string v;
        std::map<std::string, int64_t> seen;
        values(it, it.root, v, seen, used);
        return o + v + m + pack(it, len, ext) + "};\n\n";
    }

    const Spec& spec_;
    std::map<std::string, const Item*> names_;
    std::vector<const Item*> enumsUsed_;
};

const char* const kHelpers = R"(namespace detail {

constexpr uint64_t m(uint32_t w) { return w >= 64 ? ~uint64_t(0) : (uint64_t(1) << w) - 1; }
constexpr uint64_t u(uint64_t v, uint32_t s, uint32_t e) { return (v & m(e - s + 1)) << s; }
constexpr uint64_t i(int64_t v, uint32_t s, uint32_t e) { return (uint64_t(v) & m(e - s + 1)) << s; }
// address/offset: already positioned, only the field bits are kept
constexpr uint64_t a(uint64_t v, uint32_t s, uint32_t e) { return v & (m(e - s + 1) << s); }
inline uint64_t f(float v, uint32_t s) {
    uint32_t b;
    __builtin_memcpy(&b, &v, sizeof(b));
    return uint64_t(b) << s;
}
// v * 2^frac rounded to nearest, half away from zero (llroundf)
constexpr uint64_t uf(float v, uint32_t s, uint32_t e, uint32_t frac) {
    const float x = v * float(1u << frac);
    if (!(x > 0.0f)) return 0;
    uint32_t r = uint32_t(x);
    if (x - float(r) >= 0.5f) ++r;
    return u(r, s, e);
}
constexpr uint64_t sf(float v, uint32_t s, uint32_t e, uint32_t frac) {
    const float x = v * float(1u << frac);
    int32_t r = int32_t(x);
    const float d = x - float(r);
    if (d >= 0.5f) ++r;
    else if (d <= -0.5f) --r;
    return i(r, s, e);
}
// single dword struct packed into a sub-dword field
template <class S> inline uint64_t st(const S& v, uint32_t s, uint32_t e) {
    uint32_t t[1];
    v.pack(t);
    return u(t[0], s, e);
}
inline void put2(uint32_t* dw, uint64_t v) {
    dw[0] |= uint32_t(v);
    dw[1] |= uint32_t(v >> 32);
}

} // namespace detail

)";

// ---- decode tables (host tests) ----

class DecodeGen {
public:
    explicit DecodeGen(const Spec& spec) : spec_(spec) {}

    std::string run() {
        std::string o;
        o += "struct Value { const char* name; int64_t value; };\n"
             "struct Field {\n    const char* name;\n    uint32_t start, end; // absolute bits (dword * 32 + bit)\n"
             "    const char* type;\n    bool hasDefault;\n    int64_t def;\n    const Value* values;\n    uint32_t nvalues;\n};\n"
             "// count 0: variable number of elements until the end of the instruction\n"
             "struct Group { uint32_t start, count, size; const Field* fields; uint32_t nfields; };\n"
             "enum class Kind : uint8_t { Struct, Instruction, Register };\n"
             "struct Item {\n    const char* name;\n    Kind kind;\n    uint32_t length; // dwords, 0 if variable\n"
             "    uint32_t bias;\n    const char* engine;\n    uint32_t num; // register MMIO offset\n"
             "    uint32_t opcodeMask, opcode; // dword 0 match (fields with default= in bits 16..31)\n"
             "    int32_t dwLengthStart, dwLengthEnd; // -1 if none\n"
             "    const Field* fields;\n    uint32_t nfields;\n    const Group* groups;\n    uint32_t ngroups;\n};\n"
             "struct Enum { const char* name; const char* prefix; const Value* values; uint32_t nvalues; };\n\n";
        std::string enumTab;
        for (const auto& [n, e] : spec_.byKind[int(Kind::Enum)]) {
            const std::string id = values(e->values);
            enumTab += std::format("    {{{}, {}, {}, {}}},\n", cstr(n), cstr(e->prefix), id, e->values.size());
            enumIds_[e] = id;
        }
        std::string itemTab;
        for (const Kind k : {Kind::Instruction, Kind::Struct, Kind::Register})
            for (const auto& [n, it] : spec_.byKind[int(k)]) itemTab += item(*it);
        o += out_;
        o += "inline constexpr Enum kEnums[] = {\n" + enumTab + "};\n\n";
        o += "inline constexpr Item kItems[] = {\n" + itemTab + "};\n";
        return o;
    }

private:
    std::string values(const std::vector<Value>& vs) {
        if (vs.empty()) return "nullptr";
        const std::string id = std::format("v{}", n_++);
        out_ += std::format("inline constexpr Value {}[] = {{", id);
        for (const Value& v : vs) out_ += std::format("{{{}, {}}}, ", cstr(v.name), v.value);
        out_ += "};\n";
        return id;
    }

    std::string fields(const std::vector<Leaf>& leaves) {
        if (leaves.empty()) return "nullptr";
        std::string rows;
        for (const Leaf& l : leaves) {
            std::string vals = "nullptr";
            size_t nv = 0;
            if (!l.f->values.empty()) vals = values(l.f->values), nv = l.f->values.size();
            else if (const Item* e = spec_.findEnum(l.f->type)) vals = enumIds_.at(e), nv = e->values.size();
            std::string name = l.f->name;
            if (const size_t b = l.path.find('['); b != std::string::npos) name += l.path.substr(b);
            rows += std::format("    {{{}, {}, {}, {}, {}, {}, {}, {}}},\n", cstr(name), l.start, l.end, cstr(l.f->type),
                                l.f->def ? "true" : "false", l.f->def.value_or(0), vals, nv);
        }
        const std::string id = std::format("f{}", n_++);
        out_ += std::format("inline constexpr Field {}[] = {{\n{}}};\n", id, rows);
        return id;
    }

    std::string item(const Item& it) {
        std::vector<Leaf> leaves;
        std::vector<std::pair<uint32_t, const Group*>> var;
        flatten(it.root, 0, "", leaves, &var);
        std::sort(leaves.begin(), leaves.end(), [](const Leaf& a, const Leaf& b) { return a.start < b.start; });
        uint32_t mask = 0, op = 0;
        int dlS = -1, dlE = -1;
        if (it.kind == Kind::Instruction) {
            for (const Leaf& l : leaves) {
                if (l.end > 31) break;
                if (l.f->name == "DWord Length") dlS = int(l.start), dlE = int(l.end);
                if (l.start >= 16 && l.f->def) {
                    const uint32_t mm = uint32_t(((1ull << (l.end - l.start + 1)) - 1) << l.start);
                    mask |= mm;
                    op |= uint32_t(uint64_t(*l.f->def) << l.start) & mm;
                }
            }
        }
        const std::string fid = fields(leaves);
        std::string gid = "nullptr";
        if (!var.empty()) {
            std::string rows;
            for (const auto& [start, g] : var) {
                std::vector<Leaf> gl;
                std::vector<std::pair<uint32_t, const Group*>> nested;
                flatten(*g, 0, "", gl, &nested);
                if (!nested.empty()) fail(it.name + ": nested variable groups");
                rows += std::format("    {{{}, 0, {}, {}, {}}},\n", start, g->size, fields(gl), gl.size());
            }
            gid = std::format("g{}", n_++);
            out_ += std::format("inline constexpr Group {}[] = {{\n{}}};\n", gid, rows);
        }
        static const char* kinds[] = {"", "Kind::Struct", "Kind::Instruction", "Kind::Register"};
        return std::format("    {{{}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}}},\n", cstr(it.name),
                           kinds[int(it.kind)], it.length.value_or(0), it.bias, cstr(it.engine), hex(it.num.value_or(0)),
                           hex(mask), hex(op), dlS, dlE, fid, leaves.size(), gid, var.size());
    }

    const Spec& spec_;
    std::map<const Item*, std::string> enumIds_;
    std::string out_;
    size_t n_ = 0;
};

// ---- headers ----

std::string gitHead(const std::string& dir) {
    std::string d = dir;
    for (int up = 0; up < 8; ++up) {
        std::ifstream h(d + "/.git/HEAD");
        if (h) {
            std::string ref;
            std::getline(h, ref);
            if (!ref.starts_with("ref: ")) return ref;
            ref = ref.substr(5);
            std::ifstream r(d + "/.git/" + ref);
            std::string sha;
            if (r && std::getline(r, sha)) return sha;
            std::ifstream p(d + "/.git/packed-refs");
            for (std::string l; std::getline(p, l);)
                if (l.size() > 41 && l.substr(41) == ref) return l.substr(0, 40);
            return "unknown";
        }
        d += "/..";
    }
    return "unknown";
}

// The MIT notice Mesa's gen_pack_header.py emits for the generated pack headers (genxml carries no header).
std::string notice(const std::string& dir) {
    const std::string py = readFile(dir + "/gen_pack_header.py");
    const size_t b = py.find("license =");
    const size_t s = b == std::string::npos ? b : py.find("/*", b);
    const size_t e = s == std::string::npos ? s : py.find("*/", s);
    if (e == std::string::npos) fail("license notice not found in gen_pack_header.py");
    std::istringstream in(py.substr(s + 2, e - s - 2));
    std::string o;
    for (std::string l; std::getline(in, l);) {
        std::string t = l;
        while (!t.empty() && t.front() == ' ') t.erase(0, 1);
        if (t.starts_with("*")) t.erase(0, 1);
        if (t.starts_with(" ")) t.erase(0, 1);
        while (!t.empty() && std::isspace(static_cast<unsigned char>(t.back()))) t.pop_back();
        if (o.empty() && t.empty()) continue;
        o += t.empty() ? "//\n" : "// " + t + "\n";
    }
    while (o.ends_with("//\n")) o.resize(o.size() - 3);
    return o;
}

std::string sources(const Spec& spec, const std::set<std::string>& used, const std::string& dir) {
    std::string o = std::format("// Source: Mesa src/intel/genxml (git {}), {} ({}, gen {}) with imports:\n", gitHead(dir),
                                spec.files[0], spec.platform, spec.gen);
    for (const auto& f : spec.files)
        if (used.contains(f)) o += "//   " + f + "\n";
    return o;
}

void write(const std::string& path, const std::string& s) {
    std::ofstream out(path, std::ios::binary);
    out << s;
    if (!out) fail("cannot write " + path);
}

struct Target {
    const char *arg, *xml, *title, *decodeTitle, *ns, *decode_ns;
    std::vector<std::pair<const char* const*, const char* const*>> extra; // appended to kWhitelist in order
};
#define LIST(l) std::pair{std::begin(l), std::end(l)}
const Target kTargets[] = {
    {"gen120", "gen120.xml", "Intel Gen12 (DG1)", "Intel Gen12", "fb::xe::gx", "xe_decode", {}},
    {"gen125", "gen125.xml", "Intel Gfx12.5 (DG2, Meteor Lake)", "Intel Gfx12.5 (DG2, Meteor Lake)", "fb::xe::gx125",
     "xe125_decode", {LIST(kSinceGfx125)}},
    {"xe2", "xe2.xml", "Intel Xe2 (Battlemage)", "Intel Xe2 (Battlemage)", "fb::xe::gx200", "xe2_decode",
     {LIST(kSinceGfx125), LIST(kSinceXe2)}},
    {"gen75", "gen75.xml", "Intel Gen7.5 (Haswell)", "Intel Gen7.5 (Haswell)", "fb::gen6::gx75", "gen75_decode",
     {LIST(kBeforeGfx8)}},
    {"gen70", "gen70.xml", "Intel Gen7 (Ivy Bridge)", "Intel Gen7 (Ivy Bridge)", "fb::gen6::gx70", "gen70_decode",
     {LIST(kBeforeGfx8)}},
    {"gen60", "gen60.xml", "Intel Gen6 (Sandy Bridge)", "Intel Gen6 (Sandy Bridge)", "fb::gen6::gx60", "gen60_decode",
     {LIST(kBeforeGfx8), LIST(kOnlyGfx6)}},
};
#undef LIST

int main(int argc, char** argv) {
    const Target* t = argc == 4 ? &kTargets[0] : nullptr;
    for (const Target& k : kTargets)
        if (argc == 5 && std::string_view(argv[4]) == k.arg) t = &k;
    if (!t) {
        std::fprintf(stderr, "usage: %s <mesa-genxml-dir> <out-driver.h> <out-decode.h> [gen120 | gen125 | xe2 | gen75 | gen70 | gen60]\n",
                     argv[0]);
        return 2;
    }
    for (const auto& [b, e] : t->extra) selection.insert(selection.end(), b, e);
    try {
        const std::string dir = argv[1];
        const Spec spec = loadSpec(dir, t->xml);
        std::vector<std::string> notes;
        const auto items = selectItems(spec, &notes);
        DriverGen dg(spec);
        const std::string body = dg.run(items);
        const std::string lic = notice(dir);

        std::string o = std::string("// ") + t->title + " command and state packers (generated from Mesa genxml)\n"
                        "// Copyright (C) 2026 René Rebe <rene@exactco.de>\n// SPDX-License-Identifier: GPL-2.0-only\n//\n";
        o += sources(spec, dg.usedFiles(items), dir);
        o += "// Regenerate with gpu/drivers/intel-xe/gen/genxml.cc; do not edit.\n//\n" + lic;
        o += "\n#pragma once\n\n#include <stdint.h>\n\nnamespace " + std::string(t->ns) + " {\n\n";
        o += kHelpers + body + "} // namespace " + t->ns + "\n";
        write(argv[2], o);

        std::set<std::string> all(spec.files.begin(), spec.files.end());
        std::string d = std::string("// ") + t->decodeTitle + " genxml decode tables for host tests (generated from Mesa genxml)\n"
                        "// Copyright (C) 2026 René Rebe <rene@exactco.de>\n// SPDX-License-Identifier: GPL-2.0-only\n//\n";
        d += sources(spec, all, dir);
        d += "// Regenerate with gpu/drivers/intel-xe/gen/genxml.cc; do not edit.\n//\n" + lic;
        d += "\n#pragma once\n\n#include <cstdint>\n\nnamespace " + std::string(t->decode_ns) + " {\n\n" + DecodeGen(spec).run() +
             "\n} // namespace " + t->decode_ns + "\n";
        write(argv[3], d);

        for (const auto& n : spec.notes) std::printf("genxml: note: %s\n", n.c_str());
        for (const auto& n : notes) std::printf("genxml: note: %s\n", n.c_str());
        for (const auto& n : dg.notes) std::printf("genxml: note: %s\n", n.c_str());
        size_t counts[4] = {};
        for (const auto& it : spec.items) ++counts[int(it.kind)];
        std::printf("genxml: %zu items packed; decode: %zu instructions, %zu structs, %zu registers, %zu enums\n",
                    items.size(), counts[2], counts[1], counts[3], counts[0]);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "genxml: %s\n", e.what());
        return 1;
    }
}

} // namespace genxml

#ifndef GENXML_NO_MAIN
int main(int argc, char** argv) { return genxml::main(argc, argv); }
#endif
