// Vulkan 1.0 SPIR-V triangle rendering demo application
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <vulkan/vulkan.h>

#include "common/math.h"
#include "common/ring_client.h"
#include "core/util/sw_tnl.h"

namespace {

using gpu::core::util::Mat4;

void log_str(abi::IoRing& ring, int32_t fd, const char* s) {
    if (fd < 0) return;
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                       reinterpret_cast<uintptr_t>(s),
                                       static_cast<uint32_t>(usr::cstr_len(s)), 0, 214));
}

void close_fd(abi::IoRing& ring, int32_t fd) {
    if (fd < 0) return;
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 215));
}

uint32_t parse_max_frames(abi::IoRing& ring) {
    int32_t afd = usr::p9_open(ring, "/proc/args", abi::kOpenRead);
    if (afd < 0) return 600u;
    char abuf[96]{};
    int32_t an = usr::p9_read(ring, afd, abuf, sizeof(abuf) - 1u);
    close_fd(ring, afd);
    if (an <= 0) return 600u;
    abuf[an] = '\0';
    for (int32_t i = 0; i < an; ++i) {
        if (abuf[i] == '-' && abuf[i + 1] == '-' && abuf[i + 2] == 'o') return 2u;
        if (abuf[i] == ' ' && abuf[i + 1] >= '0' && abuf[i + 1] <= '9') {
            uint32_t v = 0u;
            int32_t j = i + 1;
            while (j < an && abuf[j] >= '0' && abuf[j] <= '9') {
                v = v * 10u + static_cast<uint32_t>(abuf[j] - '0');
                ++j;
            }
            if (v > 0u) return v;
        }
    }
    return 600u;
}

// Standard Vulkan 1.0 SPIR-V (glslangValidator -V --target-env vulkan1.0):
// Vertex shader: gl_Position = pc.mvp * vec4(a_pos, 1.0); v_col = a_col; v_uv = a_uv;
constexpr uint32_t kSpirvVert[] = {
    0x07230203u, 0x00010000u, 0x0008000Bu, 0x0000002Du, 0x00000000u, 0x00020011u, 0x00000001u, 0x0006000Bu,
    0x00000001u, 0x4C534C47u, 0x6474732Eu, 0x3035342Eu, 0x00000000u, 0x0003000Eu, 0x00000000u, 0x00000001u,
    0x000B000Fu, 0x00000000u, 0x00000004u, 0x6E69616Du, 0x00000000u, 0x0000000Du, 0x00000019u, 0x00000023u,
    0x00000025u, 0x00000029u, 0x0000002Bu, 0x00030003u, 0x00000002u, 0x000001C2u, 0x00040005u, 0x00000004u,
    0x6E69616Du, 0x00000000u, 0x00060005u, 0x0000000Bu, 0x505F6C67u, 0x65567265u, 0x78657472u, 0x00000000u,
    0x00060006u, 0x0000000Bu, 0x00000000u, 0x505F6C67u, 0x7469736Fu, 0x006E6F69u, 0x00070006u, 0x0000000Bu,
    0x00000001u, 0x505F6C67u, 0x746E696Fu, 0x657A6953u, 0x00000000u, 0x00070006u, 0x0000000Bu, 0x00000002u,
    0x435F6C67u, 0x4470696Cu, 0x61747369u, 0x0065636Eu, 0x00070006u, 0x0000000Bu, 0x00000003u, 0x435F6C67u,
    0x446C6C75u, 0x61747369u, 0x0065636Eu, 0x00030005u, 0x0000000Du, 0x00000000u, 0x00030005u, 0x00000011u,
    0x00004350u, 0x00040006u, 0x00000011u, 0x00000000u, 0x0070766Du, 0x00030005u, 0x00000013u, 0x00006370u,
    0x00040005u, 0x00000019u, 0x6F705F61u, 0x00000073u, 0x00040005u, 0x00000023u, 0x6F635F76u, 0x0000006Cu,
    0x00040005u, 0x00000025u, 0x6F635F61u, 0x0000006Cu, 0x00040005u, 0x00000029u, 0x76755F76u, 0x00000000u,
    0x00040005u, 0x0000002Bu, 0x76755F61u, 0x00000000u, 0x00030047u, 0x0000000Bu, 0x00000002u, 0x00050048u,
    0x0000000Bu, 0x00000000u, 0x0000000Bu, 0x00000000u, 0x00050048u, 0x0000000Bu, 0x00000001u, 0x0000000Bu,
    0x00000001u, 0x00050048u, 0x0000000Bu, 0x00000002u, 0x0000000Bu, 0x00000003u, 0x00050048u, 0x0000000Bu,
    0x00000003u, 0x0000000Bu, 0x00000004u, 0x00030047u, 0x00000011u, 0x00000002u, 0x00040048u, 0x00000011u,
    0x00000000u, 0x00000005u, 0x00050048u, 0x00000011u, 0x00000000u, 0x00000007u, 0x00000010u, 0x00050048u,
    0x00000011u, 0x00000000u, 0x00000023u, 0x00000000u, 0x00040047u, 0x00000019u, 0x0000001Eu, 0x00000000u,
    0x00040047u, 0x00000023u, 0x0000001Eu, 0x00000000u, 0x00040047u, 0x00000025u, 0x0000001Eu, 0x00000001u,
    0x00040047u, 0x00000029u, 0x0000001Eu, 0x00000001u, 0x00040047u, 0x0000002Bu, 0x0000001Eu, 0x00000002u,
    0x00020013u, 0x00000002u, 0x00030021u, 0x00000003u, 0x00000002u, 0x00030016u, 0x00000006u, 0x00000020u,
    0x00040017u, 0x00000007u, 0x00000006u, 0x00000004u, 0x00040015u, 0x00000008u, 0x00000020u, 0x00000000u,
    0x0004002Bu, 0x00000008u, 0x00000009u, 0x00000001u, 0x0004001Cu, 0x0000000Au, 0x00000006u, 0x00000009u,
    0x0006001Eu, 0x0000000Bu, 0x00000007u, 0x00000006u, 0x0000000Au, 0x0000000Au, 0x00040020u, 0x0000000Cu,
    0x00000003u, 0x0000000Bu, 0x0004003Bu, 0x0000000Cu, 0x0000000Du, 0x00000003u, 0x00040015u, 0x0000000Eu,
    0x00000020u, 0x00000001u, 0x0004002Bu, 0x0000000Eu, 0x0000000Fu, 0x00000000u, 0x00040018u, 0x00000010u,
    0x00000007u, 0x00000004u, 0x0003001Eu, 0x00000011u, 0x00000010u, 0x00040020u, 0x00000012u, 0x00000009u,
    0x00000011u, 0x0004003Bu, 0x00000012u, 0x00000013u, 0x00000009u, 0x00040020u, 0x00000014u, 0x00000009u,
    0x00000010u, 0x00040017u, 0x00000017u, 0x00000006u, 0x00000003u, 0x00040020u, 0x00000018u, 0x00000001u,
    0x00000017u, 0x0004003Bu, 0x00000018u, 0x00000019u, 0x00000001u, 0x0004002Bu, 0x00000006u, 0x0000001Bu,
    0x3F800000u, 0x00040020u, 0x00000021u, 0x00000003u, 0x00000007u, 0x0004003Bu, 0x00000021u, 0x00000023u,
    0x00000003u, 0x00040020u, 0x00000024u, 0x00000001u, 0x00000007u, 0x0004003Bu, 0x00000024u, 0x00000025u,
    0x00000001u, 0x00040017u, 0x00000027u, 0x00000006u, 0x00000002u, 0x00040020u, 0x00000028u, 0x00000003u,
    0x00000027u, 0x0004003Bu, 0x00000028u, 0x00000029u, 0x00000003u, 0x00040020u, 0x0000002Au, 0x00000001u,
    0x00000027u, 0x0004003Bu, 0x0000002Au, 0x0000002Bu, 0x00000001u, 0x00050036u, 0x00000002u, 0x00000004u,
    0x00000000u, 0x00000003u, 0x000200F8u, 0x00000005u, 0x00050041u, 0x00000014u, 0x00000015u, 0x00000013u,
    0x0000000Fu, 0x0004003Du, 0x00000010u, 0x00000016u, 0x00000015u, 0x0004003Du, 0x00000017u, 0x0000001Au,
    0x00000019u, 0x00050051u, 0x00000006u, 0x0000001Cu, 0x0000001Au, 0x00000000u, 0x00050051u, 0x00000006u,
    0x0000001Du, 0x0000001Au, 0x00000001u, 0x00050051u, 0x00000006u, 0x0000001Eu, 0x0000001Au, 0x00000002u,
    0x00070050u, 0x00000007u, 0x0000001Fu, 0x0000001Cu, 0x0000001Du, 0x0000001Eu, 0x0000001Bu, 0x00050091u,
    0x00000007u, 0x00000020u, 0x00000016u, 0x0000001Fu, 0x00050041u, 0x00000021u, 0x00000022u, 0x0000000Du,
    0x0000000Fu, 0x0003003Eu, 0x00000022u, 0x00000020u, 0x0004003Du, 0x00000007u, 0x00000026u, 0x00000025u,
    0x0003003Eu, 0x00000023u, 0x00000026u, 0x0004003Du, 0x00000027u, 0x0000002Cu, 0x0000002Bu, 0x0003003Eu,
    0x00000029u, 0x0000002Cu, 0x000100FDu, 0x00010038u,
};

// Standard Vulkan 1.0 SPIR-V Fragment Shader: o_col = texture(u_tex, v_uv) * v_col;
constexpr uint32_t kSpirvFragTex[] = {
    0x07230203u, 0x00010000u, 0x0008000Bu, 0x00000018u, 0x00000000u, 0x00020011u, 0x00000001u, 0x0006000Bu,
    0x00000001u, 0x4C534C47u, 0x6474732Eu, 0x3035342Eu, 0x00000000u, 0x0003000Eu, 0x00000000u, 0x00000001u,
    0x0008000Fu, 0x00000004u, 0x00000004u, 0x6E69616Du, 0x00000000u, 0x00000009u, 0x00000011u, 0x00000015u,
    0x00030010u, 0x00000004u, 0x00000007u, 0x00030003u, 0x00000002u, 0x000001C2u, 0x00040005u, 0x00000004u,
    0x6E69616Du, 0x00000000u, 0x00040005u, 0x00000009u, 0x6F635F6Fu, 0x0000006Cu, 0x00040005u, 0x0000000Du,
    0x65745F75u, 0x00000078u, 0x00040005u, 0x00000011u, 0x76755F76u, 0x00000000u, 0x00040005u, 0x00000015u,
    0x6F635F76u, 0x0000006Cu, 0x00040047u, 0x00000009u, 0x0000001Eu, 0x00000000u, 0x00040047u, 0x0000000Du,
    0x00000021u, 0x00000000u, 0x00040047u, 0x0000000Du, 0x00000022u, 0x00000000u, 0x00040047u, 0x00000011u,
    0x0000001Eu, 0x00000001u, 0x00040047u, 0x00000015u, 0x0000001Eu, 0x00000000u, 0x00020013u, 0x00000002u,
    0x00030021u, 0x00000003u, 0x00000002u, 0x00030016u, 0x00000006u, 0x00000020u, 0x00040017u, 0x00000007u,
    0x00000006u, 0x00000004u, 0x00040020u, 0x00000008u, 0x00000003u, 0x00000007u, 0x0004003Bu, 0x00000008u,
    0x00000009u, 0x00000003u, 0x00090019u, 0x0000000Au, 0x00000006u, 0x00000001u, 0x00000000u, 0x00000000u,
    0x00000000u, 0x00000001u, 0x00000000u, 0x0003001Bu, 0x0000000Bu, 0x0000000Au, 0x00040020u, 0x0000000Cu,
    0x00000000u, 0x0000000Bu, 0x0004003Bu, 0x0000000Cu, 0x0000000Du, 0x00000000u, 0x00040017u, 0x0000000Fu,
    0x00000006u, 0x00000002u, 0x00040020u, 0x00000010u, 0x00000001u, 0x0000000Fu, 0x0004003Bu, 0x00000010u,
    0x00000011u, 0x00000001u, 0x00040020u, 0x00000014u, 0x00000001u, 0x00000007u, 0x0004003Bu, 0x00000014u,
    0x00000015u, 0x00000001u, 0x00050036u, 0x00000002u, 0x00000004u, 0x00000000u, 0x00000003u, 0x000200F8u,
    0x00000005u, 0x0004003Du, 0x0000000Bu, 0x0000000Eu, 0x0000000Du, 0x0004003Du, 0x0000000Fu, 0x00000012u,
    0x00000011u, 0x00050057u, 0x00000007u, 0x00000013u, 0x0000000Eu, 0x00000012u, 0x0004003Du, 0x00000007u,
    0x00000016u, 0x00000015u, 0x00050085u, 0x00000007u, 0x00000017u, 0x00000013u, 0x00000016u, 0x0003003Eu,
    0x00000009u, 0x00000017u, 0x000100FDu, 0x00010038u,
};

// Standard Vulkan 1.0 SPIR-V Fragment Shader: o_col = v_col;
constexpr uint32_t kSpirvFragCol[] = {
    0x07230203u, 0x00010000u, 0x0008000Bu, 0x0000000Du, 0x00000000u, 0x00020011u, 0x00000001u, 0x0006000Bu,
    0x00000001u, 0x4C534C47u, 0x6474732Eu, 0x3035342Eu, 0x00000000u, 0x0003000Eu, 0x00000000u, 0x00000001u,
    0x0007000Fu, 0x00000004u, 0x00000004u, 0x6E69616Du, 0x00000000u, 0x00000009u, 0x0000000Bu, 0x00030010u,
    0x00000004u, 0x00000007u, 0x00030003u, 0x00000002u, 0x000001C2u, 0x00040005u, 0x00000004u, 0x6E69616Du,
    0x00000000u, 0x00040005u, 0x00000009u, 0x6F635F6Fu, 0x0000006Cu, 0x00040005u, 0x0000000Bu, 0x6F635F76u,
    0x0000006Cu, 0x00040047u, 0x00000009u, 0x0000001Eu, 0x00000000u, 0x00040047u, 0x0000000Bu, 0x0000001Eu,
    0x00000000u, 0x00020013u, 0x00000002u, 0x00030021u, 0x00000003u, 0x00000002u, 0x00030016u, 0x00000006u,
    0x00000020u, 0x00040017u, 0x00000007u, 0x00000006u, 0x00000004u, 0x00040020u, 0x00000008u, 0x00000003u,
    0x00000007u, 0x0004003Bu, 0x00000008u, 0x00000009u, 0x00000003u, 0x00040020u, 0x0000000Au, 0x00000001u,
    0x00000007u, 0x0004003Bu, 0x0000000Au, 0x0000000Bu, 0x00000001u, 0x00050036u, 0x00000002u, 0x00000004u,
    0x00000000u, 0x00000003u, 0x000200F8u, 0x00000005u, 0x0004003Du, 0x00000007u, 0x0000000Cu, 0x0000000Bu,
    0x0003003Eu, 0x00000009u, 0x0000000Cu, 0x000100FDu, 0x00010038u,
};

struct VkDemoVert {
    float x, y, z;
    float r, g, b;
    float u, v;
};

void emit_quad(VkDemoVert* dst, uint32_t& n,
               float x0, float y0, float z0,
               float x1, float y1, float z1,
               float x2, float y2, float z2,
               float x3, float y3, float z3,
               float r, float g, float b) {
    dst[n++] = {x0, y0, z0, r, g, b, 0.0f, 0.0f};
    dst[n++] = {x1, y1, z1, r, g, b, 1.0f, 0.0f};
    dst[n++] = {x2, y2, z2, r, g, b, 1.0f, 1.0f};
    dst[n++] = {x0, y0, z0, r, g, b, 0.0f, 0.0f};
    dst[n++] = {x2, y2, z2, r, g, b, 1.0f, 1.0f};
    dst[n++] = {x3, y3, z3, r, g, b, 0.0f, 1.0f};
}

uint32_t build_cube_mesh(VkDemoVert* v) {
    uint32_t n = 0u;
    emit_quad(v, n, -1,-1, 1,  1,-1, 1,  1, 1, 1, -1, 1, 1,  1.0f, 1.0f, 1.0f);
    emit_quad(v, n,  1,-1,-1, -1,-1,-1, -1, 1,-1,  1, 1,-1,  0.9f, 0.85f, 1.0f);
    emit_quad(v, n, -1, 1, 1,  1, 1, 1,  1, 1,-1, -1, 1,-1,  0.85f, 1.0f, 0.9f);
    emit_quad(v, n, -1,-1,-1,  1,-1,-1,  1,-1, 1, -1,-1, 1,  1.0f, 0.9f, 0.85f);
    emit_quad(v, n,  1,-1, 1,  1,-1,-1,  1, 1,-1,  1, 1, 1,  0.95f, 0.95f, 0.8f);
    emit_quad(v, n, -1,-1,-1, -1,-1, 1, -1, 1, 1, -1, 1,-1,  0.8f, 0.95f, 1.0f);
    return n;
}

uint32_t build_tri_mesh(VkDemoVert* v) {
    v[0] = { 0.0f,  0.95f, 0.0f, 1.0f, 0.15f, 0.25f, 0.5f, 0.0f};
    v[1] = {-0.85f, -0.75f, 0.0f, 0.15f, 1.0f, 0.35f, 0.0f, 1.0f};
    v[2] = { 0.85f, -0.75f, 0.0f, 0.20f, 0.45f, 1.0f, 1.0f, 1.0f};
    return 3u;
}

void build_vk_texture(uint32_t* dst, uint32_t w, uint32_t h) {
    for (uint32_t y = 0u; y < h; ++y) {
        for (uint32_t x = 0u; x < w; ++x) {
            bool border = (x < 3u || y < 3u || x >= w - 3u || y >= h - 3u);
            bool diag = (((x + y) >> 3u) & 1u) != 0u;
            uint32_t r = border ? 250u : (diag ? 220u : 35u + (x * 160u) / w);
            uint32_t g = border ? 120u : (diag ? 70u + (y * 140u) / h : 190u);
            uint32_t b = border ? 40u  : (diag ? 90u : 240u - (y * 100u) / h);
            dst[y * w + x] = 0xFF000000u | (r << 16u) | (g << 8u) | b;
        }
    }
}

Mat4 make_perspective(float fovy_deg, float aspect, float zn, float zf) {
    const float half = (fovy_deg * 0.5f) * (3.14159265f / 180.0f);
    const float s = usr::sinf(half), c = usr::cosf(half);
    const float f = (s != 0.0f) ? (c / s) : 1.0f;
    Mat4 m{};
    m.m[0] = f / (aspect > 0.0f ? aspect : 1.0f);
    m.m[5] = f;
    m.m[10] = -(zf + zn) / (zf - zn);
    m.m[11] = -1.0f;
    m.m[14] = -(2.0f * zf * zn) / (zf - zn);
    return m;
}

Mat4 make_translate(float x, float y, float z) {
    Mat4 m = Mat4::identity();
    m.m[12] = x; m.m[13] = y; m.m[14] = z;
    return m;
}

Mat4 make_rot_y(float deg) {
    const float a = deg * (3.14159265f / 180.0f);
    const float c = usr::cosf(a), s = usr::sinf(a);
    Mat4 m = Mat4::identity();
    m.m[0] = c; m.m[2] = -s; m.m[8] = s; m.m[10] = c;
    return m;
}

Mat4 make_rot_x(float deg) {
    const float a = deg * (3.14159265f / 180.0f);
    const float c = usr::cosf(a), s = usr::sinf(a);
    Mat4 m = Mat4::identity();
    m.m[5] = c; m.m[6] = s; m.m[9] = -s; m.m[10] = c;
    return m;
}

// Exits with code `rc` after logging `msg`.
[[noreturn]] void fail(abi::IoRing& ring, int32_t fd, const char* msg) {
    log_str(ring, fd, msg);
    close_fd(ring, fd);
    usr::queue_exit(ring, 1);
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}

uint32_t memory_type(VkPhysicalDevice phys, uint32_t bits, VkMemoryPropertyFlags want) {
    VkPhysicalDeviceMemoryProperties mp;
    vkGetPhysicalDeviceMemoryProperties(phys, &mp);
    for (uint32_t i = 0; i < mp.memoryTypeCount; ++i)
        if ((bits & (1u << i)) && (mp.memoryTypes[i].propertyFlags & want) == want) return i;
    return 0;
}

struct Buf {
    VkBuffer buf = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    void* map = nullptr;
};

Buf host_buffer(VkDevice dev, VkPhysicalDevice phys, VkDeviceSize size, VkBufferUsageFlags usage) {
    Buf b;
    VkBufferCreateInfo ci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    ci.size = size, ci.usage = usage;
    vkCreateBuffer(dev, &ci, nullptr, &b.buf);
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(dev, b.buf, &req);
    VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = memory_type(phys, req.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    vkAllocateMemory(dev, &ai, nullptr, &b.mem);
    vkBindBufferMemory(dev, b.buf, b.mem, 0);
    vkMapMemory(dev, b.mem, 0, VK_WHOLE_SIZE, 0, &b.map);
    return b;
}

void free_buffer(VkDevice dev, Buf& b) {
    vkDestroyBuffer(dev, b.buf, nullptr);
    vkFreeMemory(dev, b.mem, nullptr);
}

struct Img {
    VkImage img = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
};

Img device_image(VkDevice dev, VkPhysicalDevice phys, VkFormat fmt, uint32_t w, uint32_t h, VkImageUsageFlags usage,
                 VkImageAspectFlags aspect) {
    Img r;
    VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    ci.imageType = VK_IMAGE_TYPE_2D, ci.format = fmt, ci.extent = {w, h, 1}, ci.mipLevels = 1, ci.arrayLayers = 1;
    ci.samples = VK_SAMPLE_COUNT_1_BIT, ci.tiling = VK_IMAGE_TILING_OPTIMAL, ci.usage = usage;
    vkCreateImage(dev, &ci, nullptr, &r.img);
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(dev, r.img, &req);
    VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = memory_type(phys, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    vkAllocateMemory(dev, &ai, nullptr, &r.mem);
    vkBindImageMemory(dev, r.img, r.mem, 0);
    VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    vi.image = r.img, vi.viewType = VK_IMAGE_VIEW_TYPE_2D, vi.format = fmt, vi.subresourceRange = {aspect, 0, 1, 0, 1};
    vkCreateImageView(dev, &vi, nullptr, &r.view);
    return r;
}

void free_image(VkDevice dev, Img& i) {
    vkDestroyImageView(dev, i.view, nullptr);
    vkDestroyImage(dev, i.img, nullptr);
    vkFreeMemory(dev, i.mem, nullptr);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    int32_t cons_fd = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
    while (cons_fd == abi::kErrAgain) cons_fd = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
    const uint32_t max_frames = parse_max_frames(ring);

    const char* inst_ext[2] = {VK_KHR_SURFACE_EXTENSION_NAME, VK_KHR_DISPLAY_EXTENSION_NAME};
    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "vkdemo", app.apiVersion = VK_API_VERSION_1_0;
    VkInstanceCreateInfo ici{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    ici.pApplicationInfo = &app, ici.enabledExtensionCount = 2, ici.ppEnabledExtensionNames = inst_ext;
    VkInstance inst = VK_NULL_HANDLE;
    if (const VkResult r = vkCreateInstance(&ici, nullptr, &inst); r != VK_SUCCESS) {
        char m[48] = "[vkdemo] vkCreateInstance failed: -";
        size_t n = usr::cstr_len(m);
        uint32_t v = static_cast<uint32_t>(-static_cast<int32_t>(r));
        char d[12];
        size_t k = 0;
        do d[k++] = static_cast<char>('0' + v % 10), v /= 10;
        while (v);
        while (k && n + 2 < sizeof(m)) m[n++] = d[--k];
        m[n++] = '\n', m[n] = 0;
        fail(ring, cons_fd, m);
    }

    uint32_t pcount = 1;
    VkPhysicalDevice phys = VK_NULL_HANDLE;
    if (vkEnumeratePhysicalDevices(inst, &pcount, &phys) < 0 || pcount == 0) fail(ring, cons_fd, "[vkdemo] no physical device\n");
    VkPhysicalDeviceProperties props{};
    vkGetPhysicalDeviceProperties(phys, &props);

    // display surface in the current mode
    uint32_t n = 1;
    VkDisplayPropertiesKHR disp{};
    vkGetPhysicalDeviceDisplayPropertiesKHR(phys, &n, &disp);
    VkDisplayModePropertiesKHR mode{};
    n = 1;
    vkGetDisplayModePropertiesKHR(phys, disp.display, &n, &mode);
    VkDisplaySurfaceCreateInfoKHR dsci{VK_STRUCTURE_TYPE_DISPLAY_SURFACE_CREATE_INFO_KHR};
    dsci.displayMode = mode.displayMode, dsci.planeIndex = 0, dsci.transform = VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR;
    dsci.alphaMode = VK_DISPLAY_PLANE_ALPHA_OPAQUE_BIT_KHR, dsci.imageExtent = mode.parameters.visibleRegion;
    VkSurfaceKHR surface = VK_NULL_HANDLE;
    vkCreateDisplayPlaneSurfaceKHR(inst, &dsci, nullptr, &surface);
    const uint32_t W = dsci.imageExtent.width, H = dsci.imageExtent.height;

    const float prio = 1.0f;
    VkDeviceQueueCreateInfo qci{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    qci.queueFamilyIndex = 0, qci.queueCount = 1, qci.pQueuePriorities = &prio;
    const char* dev_ext = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
    VkDeviceCreateInfo dci{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    dci.queueCreateInfoCount = 1, dci.pQueueCreateInfos = &qci, dci.enabledExtensionCount = 1, dci.ppEnabledExtensionNames = &dev_ext;
    VkDevice dev = VK_NULL_HANDLE;
    if (vkCreateDevice(phys, &dci, nullptr, &dev) != VK_SUCCESS) fail(ring, cons_fd, "[vkdemo] vkCreateDevice failed\n");
    VkQueue queue = VK_NULL_HANDLE;
    vkGetDeviceQueue(dev, 0, 0, &queue);

    VkShaderModule vs_mod = VK_NULL_HANDLE, fs_tex_mod = VK_NULL_HANDLE, fs_col_mod = VK_NULL_HANDLE;
    VkShaderModuleCreateInfo smci{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    smci.codeSize = sizeof(kSpirvVert), smci.pCode = kSpirvVert;
    bool spv_ok = vkCreateShaderModule(dev, &smci, nullptr, &vs_mod) == VK_SUCCESS;
    smci.codeSize = sizeof(kSpirvFragTex), smci.pCode = kSpirvFragTex;
    spv_ok = spv_ok && vkCreateShaderModule(dev, &smci, nullptr, &fs_tex_mod) == VK_SUCCESS;
    smci.codeSize = sizeof(kSpirvFragCol), smci.pCode = kSpirvFragCol;
    spv_ok = spv_ok && vkCreateShaderModule(dev, &smci, nullptr, &fs_col_mod) == VK_SUCCESS;

    VkSwapchainCreateInfoKHR scci{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
    scci.surface = surface, scci.minImageCount = 2, scci.imageFormat = VK_FORMAT_B8G8R8A8_UNORM;
    scci.imageColorSpace = VK_COLOR_SPACE_SRGB_NONLINEAR_KHR, scci.imageExtent = {W, H}, scci.imageArrayLayers = 1;
    scci.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, scci.preTransform = VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR;
    scci.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR, scci.presentMode = VK_PRESENT_MODE_FIFO_KHR, scci.clipped = VK_TRUE;
    VkSwapchainKHR swapchain = VK_NULL_HANDLE;
    if (vkCreateSwapchainKHR(dev, &scci, nullptr, &swapchain) != VK_SUCCESS) fail(ring, cons_fd, "[vkdemo] swapchain failed\n");
    uint32_t nimg = 0;
    vkGetSwapchainImagesKHR(dev, swapchain, &nimg, nullptr);
    VkImage sc_img[4]{};
    VkImageView sc_view[4]{};
    if (nimg > 4) nimg = 4;
    vkGetSwapchainImagesKHR(dev, swapchain, &nimg, sc_img);

    // depth format: the first supported of the packed and plain formats
    VkFormat zfmt = VK_FORMAT_D16_UNORM;
    const VkFormat zfmts[3] = {VK_FORMAT_D24_UNORM_S8_UINT, VK_FORMAT_D32_SFLOAT, VK_FORMAT_D16_UNORM};
    for (VkFormat f : zfmts) {
        VkFormatProperties fp;
        vkGetPhysicalDeviceFormatProperties(phys, f, &fp);
        if (fp.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT) {
            zfmt = f;
            break;
        }
    }
    Img depth = device_image(dev, phys, zfmt, W, H, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, VK_IMAGE_ASPECT_DEPTH_BIT);

    VkAttachmentDescription att[2]{};
    att[0].format = VK_FORMAT_B8G8R8A8_UNORM, att[0].samples = VK_SAMPLE_COUNT_1_BIT;
    att[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR, att[0].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    att[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE, att[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    att[0].finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
    att[1] = att[0];
    att[1].format = zfmt, att[1].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    att[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    const VkAttachmentReference cref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const VkAttachmentReference zref{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription sub{};
    sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    sub.colorAttachmentCount = 1, sub.pColorAttachments = &cref, sub.pDepthStencilAttachment = &zref;
    VkRenderPassCreateInfo rpci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    rpci.attachmentCount = 2, rpci.pAttachments = att, rpci.subpassCount = 1, rpci.pSubpasses = &sub;
    VkRenderPass rp = VK_NULL_HANDLE;
    vkCreateRenderPass(dev, &rpci, nullptr, &rp);

    VkFramebuffer fbs[4]{};
    for (uint32_t i = 0; i < nimg; ++i) {
        VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        vi.image = sc_img[i], vi.viewType = VK_IMAGE_VIEW_TYPE_2D, vi.format = VK_FORMAT_B8G8R8A8_UNORM;
        vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCreateImageView(dev, &vi, nullptr, &sc_view[i]);
        const VkImageView views[2] = {sc_view[i], depth.view};
        VkFramebufferCreateInfo fci{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        fci.renderPass = rp, fci.attachmentCount = 2, fci.pAttachments = views, fci.width = W, fci.height = H, fci.layers = 1;
        vkCreateFramebuffer(dev, &fci, nullptr, &fbs[i]);
    }

    VkDescriptorSetLayoutBinding dslb{0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo dslci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    dslci.bindingCount = 1, dslci.pBindings = &dslb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(dev, &dslci, nullptr, &dsl);
    const VkPushConstantRange pcr{VK_SHADER_STAGE_VERTEX_BIT, 0, 64};
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl, plci.pushConstantRangeCount = 1, plci.pPushConstantRanges = &pcr;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(dev, &plci, nullptr, &layout);

    const VkVertexInputBindingDescription vbind{0, sizeof(VkDemoVert), VK_VERTEX_INPUT_RATE_VERTEX};
    const VkVertexInputAttributeDescription vattrs[3] = {
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}, {1, 0, VK_FORMAT_R32G32B32_SFLOAT, 12}, {2, 0, VK_FORMAT_R32G32_SFLOAT, 24}};
    VkPipelineVertexInputStateCreateInfo vi{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    vi.vertexBindingDescriptionCount = 1, vi.pVertexBindingDescriptions = &vbind;
    vi.vertexAttributeDescriptionCount = 3, vi.pVertexAttributeDescriptions = vattrs;
    VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo vps{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    vps.viewportCount = 1, vps.scissorCount = 1;
    // GL-style projection: counter-clockwise front faces seen through a y-flipped viewport
    VkPipelineRasterizationStateCreateInfo rs_cull{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    rs_cull.polygonMode = VK_POLYGON_MODE_FILL, rs_cull.cullMode = VK_CULL_MODE_BACK_BIT;
    rs_cull.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE, rs_cull.lineWidth = 1.0f;
    VkPipelineRasterizationStateCreateInfo rs_none = rs_cull;
    rs_none.cullMode = VK_CULL_MODE_NONE;
    VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo ds{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    ds.depthTestEnable = VK_TRUE, ds.depthWriteEnable = VK_TRUE, ds.depthCompareOp = VK_COMPARE_OP_LESS;
    VkPipelineDepthStencilStateCreateInfo ds_nowr = ds;
    ds_nowr.depthWriteEnable = VK_FALSE;
    VkPipelineColorBlendAttachmentState opaque{};
    opaque.colorWriteMask = 0xf;
    VkPipelineColorBlendAttachmentState blend = opaque;
    blend.blendEnable = VK_TRUE, blend.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    blend.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA, blend.colorBlendOp = VK_BLEND_OP_ADD;
    blend.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE, blend.dstAlphaBlendFactor = VK_BLEND_FACTOR_ZERO;
    VkPipelineColorBlendStateCreateInfo cb_opaque{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    cb_opaque.attachmentCount = 1, cb_opaque.pAttachments = &opaque;
    VkPipelineColorBlendStateCreateInfo cb_blend = cb_opaque;
    cb_blend.pAttachments = &blend;
    const VkDynamicState dyn[2] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dy{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dy.dynamicStateCount = 2, dy.pDynamicStates = dyn;

    VkPipelineShaderStageCreateInfo st_tex[2]{}, st_col[2]{};
    for (int i = 0; i < 2; ++i) {
        st_tex[i].sType = st_col[i].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        st_tex[i].pName = st_col[i].pName = "main";
        st_tex[i].stage = st_col[i].stage = i ? VK_SHADER_STAGE_FRAGMENT_BIT : VK_SHADER_STAGE_VERTEX_BIT;
    }
    st_tex[0].module = st_col[0].module = vs_mod;
    st_tex[1].module = fs_tex_mod, st_col[1].module = fs_col_mod;
    VkGraphicsPipelineCreateInfo gp[3]{};
    for (int i = 0; i < 3; ++i) {
        gp[i].sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        gp[i].stageCount = 2, gp[i].pVertexInputState = &vi, gp[i].pInputAssemblyState = &ia, gp[i].pViewportState = &vps;
        gp[i].pMultisampleState = &ms, gp[i].pDynamicState = &dy, gp[i].layout = layout, gp[i].renderPass = rp;
    }
    gp[0].pStages = st_tex, gp[0].pRasterizationState = &rs_cull, gp[0].pDepthStencilState = &ds, gp[0].pColorBlendState = &cb_opaque;
    gp[1].pStages = st_col, gp[1].pRasterizationState = &rs_none, gp[1].pDepthStencilState = &ds, gp[1].pColorBlendState = &cb_opaque;
    gp[2].pStages = st_col, gp[2].pRasterizationState = &rs_none, gp[2].pDepthStencilState = &ds_nowr, gp[2].pColorBlendState = &cb_blend;
    VkPipeline pipes[3]{};
    const bool pipes_ok = spv_ok && vkCreateGraphicsPipelines(dev, VK_NULL_HANDLE, 3, gp, nullptr, pipes) == VK_SUCCESS;

    {
        char msg[192];
        (void)usr::fmt_buf(msg, "[vkdemo] dev=%s %ux%u hw3d=%u spirv=%s pipelines=%s\n",
                           props.deviceName, W, H,
                           props.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU ? 0u : 1u,
                           spv_ok ? "OK" : "FAIL", pipes_ok ? "3" : "FAIL");
        log_str(ring, cons_fd, msg);
    }

    // 36 cube + 3 triangle vertices, 36 cube indices
    Buf vb = host_buffer(dev, phys, 39u * sizeof(VkDemoVert), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    auto* verts = static_cast<VkDemoVert*>(vb.map);
    const uint32_t cube_vcount = build_cube_mesh(verts);
    const uint32_t tri_vcount = build_tri_mesh(verts + cube_vcount);
    Buf ib = host_buffer(dev, phys, 36u * sizeof(uint16_t), VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    for (uint16_t i = 0; i < 36u; ++i) static_cast<uint16_t*>(ib.map)[i] = i;
    Buf staging = host_buffer(dev, phys, 64u * 64u * 4u, VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
    build_vk_texture(static_cast<uint32_t*>(staging.map), 64u, 64u);
    Img tex = device_image(dev, phys, VK_FORMAT_B8G8R8A8_UNORM, 64, 64, VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                           VK_IMAGE_ASPECT_COLOR_BIT);

    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sci.magFilter = sci.minFilter = VK_FILTER_LINEAR;
    sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    sci.maxLod = 0.0f;
    VkSampler sampler = VK_NULL_HANDLE;
    vkCreateSampler(dev, &sci, nullptr, &sampler);

    const VkDescriptorPoolSize psize{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1};
    VkDescriptorPoolCreateInfo dpci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    dpci.maxSets = 1, dpci.poolSizeCount = 1, dpci.pPoolSizes = &psize;
    VkDescriptorPool dpool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(dev, &dpci, nullptr, &dpool);
    VkDescriptorSetAllocateInfo dsai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    dsai.descriptorPool = dpool, dsai.descriptorSetCount = 1, dsai.pSetLayouts = &dsl;
    VkDescriptorSet dset = VK_NULL_HANDLE;
    vkAllocateDescriptorSets(dev, &dsai, &dset);
    const VkDescriptorImageInfo dii{sampler, tex.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet wds{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    wds.dstSet = dset, wds.descriptorCount = 1, wds.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, wds.pImageInfo = &dii;
    vkUpdateDescriptorSets(dev, 1, &wds, 0, nullptr);

    VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    VkFence frame_fence = VK_NULL_HANDLE;
    vkCreateFence(dev, &fci, nullptr, &frame_fence);
    VkSemaphoreCreateInfo semci{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    VkSemaphore acquired = VK_NULL_HANDLE, rendered_sem = VK_NULL_HANDLE;
    vkCreateSemaphore(dev, &semci, nullptr, &acquired);
    vkCreateSemaphore(dev, &semci, nullptr, &rendered_sem);

    VkCommandPoolCreateInfo cpci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    VkCommandPool pool = VK_NULL_HANDLE;
    vkCreateCommandPool(dev, &cpci, nullptr, &pool);
    VkCommandBufferAllocateInfo cbai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    cbai.commandPool = pool, cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, cbai.commandBufferCount = 1;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    vkAllocateCommandBuffers(dev, &cbai, &cmd);

    // texture upload
    VkCommandBufferBeginInfo cbbi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    cbbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &cbbi);
    VkImageMemoryBarrier bar{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    bar.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, bar.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    bar.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, bar.srcQueueFamilyIndex = bar.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    bar.image = tex.img, bar.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &bar);
    VkBufferImageCopy bic{};
    bic.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, bic.imageExtent = {64, 64, 1};
    vkCmdCopyBufferToImage(cmd, staging.buf, tex.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &bic);
    bar.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, bar.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    bar.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, bar.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &bar);
    vkEndCommandBuffer(cmd);
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1, si.pCommandBuffers = &cmd;
    vkQueueSubmit(queue, 1, &si, VK_NULL_HANDLE);
    vkQueueWaitIdle(queue);

    const float aspect = static_cast<float>(W) / static_cast<float>(H ? H : 1u);
    const Mat4 proj = make_perspective(55.0f, aspect, 0.1f, 100.0f);
    // negative height: y up in clip space as in the GL-style matrices
    const VkViewport vp{0.0f, static_cast<float>(H), static_cast<float>(W), -static_cast<float>(H), 0.0f, 1.0f};
    VkClearValue clears[2]{};
    clears[0].color = {{0.05f, 0.07f, 0.12f, 1.0f}};
    clears[1].depthStencil = {1.0f, 0};
    const VkDeviceSize vb_off = 0;
    const VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;

    uint32_t rendered = 0;
    for (uint32_t f = 0; pipes_ok && f < max_frames; ++f) {
        uint32_t idx = 0;
        if (vkAcquireNextImageKHR(dev, swapchain, UINT64_MAX, acquired, VK_NULL_HANDLE, &idx) != VK_SUCCESS || idx >= nimg) break;

        const float ang = static_cast<float>(f) * 3.0f + 30.0f;
        const Mat4 mvp_cube = gpu::core::util::mat4_mul(
            proj, gpu::core::util::mat4_mul(make_translate(-1.15f, 0.0f, -5.0f),
                                            gpu::core::util::mat4_mul(make_rot_y(ang), make_rot_x(ang * 0.6f))));
        const Mat4 mvp_tri = gpu::core::util::mat4_mul(
            proj, gpu::core::util::mat4_mul(make_translate(1.45f, 0.0f, -4.5f), make_rot_y(-ang * 1.4f)));

        cbbi.flags = 0;
        vkBeginCommandBuffer(cmd, &cbbi);
        VkRenderPassBeginInfo rpbi{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        rpbi.renderPass = rp, rpbi.framebuffer = fbs[idx], rpbi.renderArea = {{0, 0}, {W, H}};
        rpbi.clearValueCount = 2, rpbi.pClearValues = clears;
        vkCmdBeginRenderPass(cmd, &rpbi, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &vp);
        const VkRect2D full_sc{{0, 0}, {W, H}};
        vkCmdSetScissor(cmd, 0, 1, &full_sc);
        vkCmdBindVertexBuffers(cmd, 0, 1, &vb.buf, &vb_off);
        vkCmdBindIndexBuffer(cmd, ib.buf, 0, VK_INDEX_TYPE_UINT16);

        // textured cube: indexed draw, descriptor set, push constants
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes[0]);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &dset, 0, nullptr);
        vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_VERTEX_BIT, 0, 64, mvp_cube.m);
        vkCmdDrawIndexed(cmd, cube_vcount, 1, 0, 0, 0);

        // Gouraud-shaded triangle
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes[1]);
        vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_VERTEX_BIT, 0, 64, mvp_tri.m);
        vkCmdDraw(cmd, tri_vcount, 1, cube_vcount, 0);

        // scissored alpha-blended accent triangle
        const VkRect2D mid_sc{{static_cast<int32_t>(W / 3u), static_cast<int32_t>(H / 3u)}, {W / 3u, H / 3u}};
        vkCmdSetScissor(cmd, 0, 1, &mid_sc);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes[2]);
        vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_VERTEX_BIT, 0, 64, mvp_tri.m);
        vkCmdDraw(cmd, tri_vcount, 1, cube_vcount, 0);

        vkCmdEndRenderPass(cmd);
        vkEndCommandBuffer(cmd);

        si.waitSemaphoreCount = 1, si.pWaitSemaphores = &acquired, si.pWaitDstStageMask = &wait_stage;
        si.signalSemaphoreCount = 1, si.pSignalSemaphores = &rendered_sem;
        vkResetFences(dev, 1, &frame_fence);
        vkQueueSubmit(queue, 1, &si, frame_fence);
        vkWaitForFences(dev, 1, &frame_fence, VK_TRUE, UINT64_MAX);
        VkPresentInfoKHR pi{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
        pi.waitSemaphoreCount = 1, pi.pWaitSemaphores = &rendered_sem;
        pi.swapchainCount = 1, pi.pSwapchains = &swapchain, pi.pImageIndices = &idx;
        if (vkQueuePresentKHR(queue, &pi) != VK_SUCCESS) break;
        ++rendered;
    }

    vkDeviceWaitIdle(dev);
    vkDestroySemaphore(dev, acquired, nullptr);
    vkDestroySemaphore(dev, rendered_sem, nullptr);
    vkDestroyFence(dev, frame_fence, nullptr);
    vkDestroyCommandPool(dev, pool, nullptr);
    vkDestroyDescriptorPool(dev, dpool, nullptr);
    vkDestroySampler(dev, sampler, nullptr);
    free_image(dev, tex);
    free_buffer(dev, staging);
    free_buffer(dev, ib);
    free_buffer(dev, vb);
    for (VkPipeline p : pipes) vkDestroyPipeline(dev, p, nullptr);
    vkDestroyPipelineLayout(dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(dev, dsl, nullptr);
    for (uint32_t i = 0; i < nimg; ++i) {
        vkDestroyFramebuffer(dev, fbs[i], nullptr);
        vkDestroyImageView(dev, sc_view[i], nullptr);
    }
    vkDestroyRenderPass(dev, rp, nullptr);
    free_image(dev, depth);
    vkDestroyShaderModule(dev, vs_mod, nullptr);
    vkDestroyShaderModule(dev, fs_tex_mod, nullptr);
    vkDestroyShaderModule(dev, fs_col_mod, nullptr);
    vkDestroySwapchainKHR(dev, swapchain, nullptr);
    vkDestroyDevice(dev, nullptr);
    vkDestroySurfaceKHR(inst, surface, nullptr);
    vkDestroyInstance(inst, nullptr);

    {
        char done[96];
        (void)usr::fmt_buf(done, "[vkdemo] done rendered=%u\n", rendered);
        log_str(ring, cons_fd, done);
    }

    close_fd(ring, cons_fd);
    usr::queue_exit(ring, 0);
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}
