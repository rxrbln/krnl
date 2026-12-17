// Vulkan 1.0 conformance suite: entry points, state and pixel results of offscreen rendering
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Portable standard Vulkan: runs on krnl (libvk) and on a host Vulkan implementation for cross-checking.

#include <vulkan/vulkan.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <time.h>

#include "core/util/bptc.h"
#include "shaders.h"

namespace {

constexpr uint32_t W = 32, H = 32;
constexpr VkFormat kColorFmt = VK_FORMAT_R8G8B8A8_UNORM;

int g_checks = 0, g_failures = 0;
const char* g_test = "";

bool check(bool ok, const char* what) { // also from the threads of test_threads
    __atomic_fetch_add(&g_checks, 1, __ATOMIC_RELAXED);
    if (!ok) {
        __atomic_fetch_add(&g_failures, 1, __ATOMIC_RELAXED);
        printf("[vksuite] FAIL %s: %s\n", g_test, what);
    }
    return ok;
}

bool check_vk(VkResult r, const char* what) {
    if (r == VK_SUCCESS) return check(true, what);
    char msg[160];
    snprintf(msg, sizeof(msg), "%s returned %d", what, static_cast<int>(r));
    return check(false, msg);
}

struct Rgba {
    uint8_t r, g, b, a;
};

bool near(uint8_t a, uint8_t b, int tol) { return a > b ? a - b <= tol : b - a <= tol; }

// --- Context ---

struct Ctx {
    VkInstance inst = VK_NULL_HANDLE;
    VkPhysicalDevice phys = VK_NULL_HANDLE;
    VkDevice dev = VK_NULL_HANDLE;
    VkQueue queue = VK_NULL_HANDLE;
    VkCommandPool pool = VK_NULL_HANDLE;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    VkFence fence = VK_NULL_HANDLE;
    VkPhysicalDeviceMemoryProperties mem{};
    VkPhysicalDeviceProperties props{};
    VkPhysicalDeviceFeatures features{};
    VkFormat depth_fmt = VK_FORMAT_UNDEFINED, ds_fmt = VK_FORMAT_UNDEFINED;
    bool viewport_layer = false; // VK_EXT_shader_viewport_index_layer
    bool mirror_clamp = false;   // VK_KHR_sampler_mirror_clamp_to_edge
};
Ctx C;

uint32_t mem_type(uint32_t bits, VkMemoryPropertyFlags want) {
    for (uint32_t i = 0; i < C.mem.memoryTypeCount; ++i)
        if ((bits & (1u << i)) && (C.mem.memoryTypes[i].propertyFlags & want) == want) return i;
    return ~0u;
}

struct Buf {
    VkBuffer buf = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    uint8_t* map = nullptr;
    VkDeviceSize size = 0;
};

Buf make_buffer(VkDeviceSize size, VkBufferUsageFlags usage, bool host = true) {
    Buf b;
    b.size = size;
    VkBufferCreateInfo ci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    ci.size = size, ci.usage = usage, ci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    vkCreateBuffer(C.dev, &ci, nullptr, &b.buf);
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(C.dev, b.buf, &req);
    VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = mem_type(req.memoryTypeBits, host ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                                                            : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    vkAllocateMemory(C.dev, &ai, nullptr, &b.mem);
    vkBindBufferMemory(C.dev, b.buf, b.mem, 0);
    if (host) vkMapMemory(C.dev, b.mem, 0, VK_WHOLE_SIZE, 0, reinterpret_cast<void**>(&b.map));
    return b;
}

void free_buffer(Buf& b) {
    vkDestroyBuffer(C.dev, b.buf, nullptr);
    vkFreeMemory(C.dev, b.mem, nullptr);
    b = Buf{};
}

struct Img {
    VkImage img = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkFormat fmt = VK_FORMAT_UNDEFINED;
    uint32_t w = 0, h = 0;
};

VkImageAspectFlags aspects_of(VkFormat f) {
    switch (f) {
    case VK_FORMAT_D16_UNORM:
    case VK_FORMAT_D32_SFLOAT:
    case VK_FORMAT_X8_D24_UNORM_PACK32: return VK_IMAGE_ASPECT_DEPTH_BIT;
    case VK_FORMAT_D24_UNORM_S8_UINT:
    case VK_FORMAT_D32_SFLOAT_S8_UINT:
    case VK_FORMAT_D16_UNORM_S8_UINT: return VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT;
    default: return VK_IMAGE_ASPECT_COLOR_BIT;
    }
}

Img make_image(VkFormat fmt, uint32_t w, uint32_t h, VkImageUsageFlags usage, VkImageTiling tiling = VK_IMAGE_TILING_OPTIMAL,
               VkImageCreateFlags flags = 0, uint32_t samples = 1, uint32_t layers = 1, uint32_t levels = 1) {
    Img r; // the view is of the last level
    r.fmt = fmt, r.w = w, r.h = h;
    VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    ci.imageType = VK_IMAGE_TYPE_2D, ci.format = fmt, ci.extent = {w, h, 1}, ci.mipLevels = levels, ci.arrayLayers = layers;
    ci.samples = static_cast<VkSampleCountFlagBits>(samples), ci.tiling = tiling, ci.usage = usage, ci.flags = flags;
    ci.initialLayout = tiling == VK_IMAGE_TILING_LINEAR ? VK_IMAGE_LAYOUT_PREINITIALIZED : VK_IMAGE_LAYOUT_UNDEFINED;
    if (!check_vk(vkCreateImage(C.dev, &ci, nullptr, &r.img), "vkCreateImage")) return r;
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(C.dev, r.img, &req);
    VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = mem_type(req.memoryTypeBits, tiling == VK_IMAGE_TILING_LINEAR ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT
                                                                                     : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    vkAllocateMemory(C.dev, &ai, nullptr, &r.mem);
    vkBindImageMemory(C.dev, r.img, r.mem, 0);
    if (usage & (VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                 VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT | VK_IMAGE_USAGE_STORAGE_BIT)) {
        VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        vi.image = r.img, vi.viewType = layers > 1 ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D, vi.format = fmt;
        vi.subresourceRange = {aspects_of(fmt), levels - 1, 1, 0, layers};
        vkCreateImageView(C.dev, &vi, nullptr, &r.view);
    }
    return r;
}

void free_image(Img& i) {
    vkDestroyImageView(C.dev, i.view, nullptr);
    vkDestroyImage(C.dev, i.img, nullptr);
    vkFreeMemory(C.dev, i.mem, nullptr);
    i = Img{};
}

void begin() {
    vkResetCommandBuffer(C.cmd, 0);
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(C.cmd, &bi);
}

bool submit() {
    vkEndCommandBuffer(C.cmd);
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1, si.pCommandBuffers = &C.cmd;
    vkResetFences(C.dev, 1, &C.fence);
    if (!check_vk(vkQueueSubmit(C.queue, 1, &si, C.fence), "vkQueueSubmit")) return false;
    return check_vk(vkWaitForFences(C.dev, 1, &C.fence, VK_TRUE, UINT64_MAX), "vkWaitForFences");
}

void barrier(const Img& img, VkImageLayout from, VkImageLayout to) {
    VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    b.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT, b.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
    b.oldLayout = from, b.newLayout = to;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = img.img, b.subresourceRange = {aspects_of(img.fmt), 0, VK_REMAINING_MIP_LEVELS, 0, VK_REMAINING_ARRAY_LAYERS};
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);
}

// Reads back a color image in `layout` (left in TRANSFER_SRC_OPTIMAL).
void readback(const Img& img, VkImageLayout layout, Rgba* out, uint32_t layer = 0) {
    Buf rb = make_buffer(VkDeviceSize{img.w} * img.h * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    begin();
    if (layout != VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL) barrier(img, layout, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
    VkBufferImageCopy r{};
    r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, layer, 1}, r.imageExtent = {img.w, img.h, 1};
    vkCmdCopyImageToBuffer(C.cmd, img.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, rb.buf, 1, &r);
    submit();
    memcpy(out, rb.map, size_t{img.w} * img.h * 4);
    free_buffer(rb);
}

bool expect_px(const Rgba* px, uint32_t w, uint32_t x, uint32_t y, Rgba want, int tol = 2) {
    const Rgba p = px[y * w + x];
    const bool ok = near(p.r, want.r, tol) && near(p.g, want.g, tol) && near(p.b, want.b, tol) && near(p.a, want.a, tol);
    char msg[128];
    snprintf(msg, sizeof(msg), "pixel (%u,%u) = %u,%u,%u,%u, expected %u,%u,%u,%u", x, y, p.r, p.g, p.b, p.a, want.r, want.g, want.b,
             want.a);
    return check(ok, msg);
}

VkShaderModule module(const uint32_t* code, size_t bytes) {
    VkShaderModuleCreateInfo ci{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    ci.codeSize = bytes, ci.pCode = code;
    VkShaderModule m = VK_NULL_HANDLE;
    check_vk(vkCreateShaderModule(C.dev, &ci, nullptr, &m), "vkCreateShaderModule");
    return m;
}
#define MODULE(a) module(a, sizeof(a))

// --- Pipelines ---

struct Vtx {
    float x, y;
    float r, g, b, a;
};

struct PushBlock {
    float ox, oy, z, pad;
    float tint[4];
};

struct PipeDesc {
    VkShaderModule vs = VK_NULL_HANDLE, fs = VK_NULL_HANDLE, gs = VK_NULL_HANDLE, tcs = VK_NULL_HANDLE, tes = VK_NULL_HANDLE;
    uint32_t patch = 3; // vertices, with tessellation shaders
    VkCullModeFlags cull = VK_CULL_MODE_NONE;
    VkFrontFace front = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    VkRenderPass rp = VK_NULL_HANDLE;
    uint32_t subpass = 0, targets = 1;
    bool color_input = true; // Vtx layout, else position only (vec2)
    bool depth = false, depth_write = true, stencil = false;
    VkCompareOp depth_op = VK_COMPARE_OP_LESS;
    VkStencilOpState st{};
    VkColorComponentFlags write_mask = 0xf;
    bool blend = false;
    VkBlendFactor src = VK_BLEND_FACTOR_ONE, dst = VK_BLEND_FACTOR_ZERO;
    const VkSpecializationInfo* fs_spec = nullptr;
    VkPrimitiveTopology topo = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    bool dynamic_stencil_ref = false, dynamic_blend = false;
    bool instanced = false; // binding 0: vec2 per vertex; binding 1: vec4 colour, vec2 offset per instance
    bool depth_bias = false, dynamic_bias = false, dynamic_line_width = false;
    float bias_constant = 0.0f;
    VkPipelineCache cache = VK_NULL_HANDLE;
    uint32_t samples = 1, sample_mask = ~0u;
    bool alpha_to_coverage = false, alpha_to_one = false;
    bool sample_shading = false;
    const VkViewport* viewports = nullptr; // with a scissor for each, else one over the target
    const VkRect2D* scissors = nullptr;
    uint32_t nviewports = 1;
    bool dynamic_viewports = false;
    bool depth_bounds = false, dynamic_depth_bounds = false;
    float zmin = 0.0f, zmax = 1.0f;
    VkFormat color_fmt = VK_FORMAT_R32G32B32A32_SFLOAT; // vertex format of the colour attribute (location 1)
    bool discard = false; // rasterizerDiscardEnable
};

VkPipeline make_pipeline(const PipeDesc& d) {
    VkPipelineShaderStageCreateInfo st[5]{};
    uint32_t nst = 2;
    for (int i = 0; i < 5; ++i) st[i].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, st[i].pName = "main";
    st[0].stage = VK_SHADER_STAGE_VERTEX_BIT, st[0].module = d.vs;
    st[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT, st[1].module = d.fs, st[1].pSpecializationInfo = d.fs_spec;
    if (d.gs) st[nst].stage = VK_SHADER_STAGE_GEOMETRY_BIT, st[nst++].module = d.gs;
    if (d.tcs) st[nst].stage = VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT, st[nst++].module = d.tcs;
    if (d.tes) st[nst].stage = VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT, st[nst++].module = d.tes;
    VkPipelineTessellationStateCreateInfo ts{VK_STRUCTURE_TYPE_PIPELINE_TESSELLATION_STATE_CREATE_INFO};
    ts.patchControlPoints = d.patch;
    const VkVertexInputBindingDescription bind[2] = {{0, d.color_input ? uint32_t{sizeof(Vtx)} : 8u, VK_VERTEX_INPUT_RATE_VERTEX},
                                                     {1, 24, VK_VERTEX_INPUT_RATE_INSTANCE}};
    const VkVertexInputAttributeDescription attr[2] = {{0, 0, VK_FORMAT_R32G32_SFLOAT, 0}, {1, 0, d.color_fmt, 8}};
    const VkVertexInputAttributeDescription iattr[3] = {
        {0, 0, VK_FORMAT_R32G32_SFLOAT, 0}, {1, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 0}, {2, 1, VK_FORMAT_R32G32_SFLOAT, 16}};
    VkPipelineVertexInputStateCreateInfo vi{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    vi.vertexBindingDescriptionCount = d.instanced ? 2 : 1, vi.pVertexBindingDescriptions = bind;
    vi.vertexAttributeDescriptionCount = d.instanced ? 3 : d.color_input ? 2 : 1;
    vi.pVertexAttributeDescriptions = d.instanced ? iattr : attr;
    VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    ia.topology = d.topo;
    const VkViewport vp{0, 0, W, H, 0, 1};
    const VkRect2D sc{{0, 0}, {W, H}};
    VkPipelineViewportStateCreateInfo vps{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    vps.viewportCount = vps.scissorCount = d.nviewports;
    vps.pViewports = d.viewports ? d.viewports : &vp, vps.pScissors = d.scissors ? d.scissors : &sc;
    VkPipelineRasterizationStateCreateInfo rs{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    rs.polygonMode = VK_POLYGON_MODE_FILL, rs.cullMode = d.cull, rs.frontFace = d.front;
    rs.lineWidth = 1.0f;
    rs.depthBiasEnable = d.depth_bias, rs.depthBiasConstantFactor = d.bias_constant;
    rs.rasterizerDiscardEnable = d.discard;
    VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    ms.rasterizationSamples = static_cast<VkSampleCountFlagBits>(d.samples), ms.pSampleMask = &d.sample_mask;
    ms.alphaToCoverageEnable = d.alpha_to_coverage, ms.alphaToOneEnable = d.alpha_to_one;
    ms.sampleShadingEnable = d.sample_shading, ms.minSampleShading = 1.0f;
    VkPipelineDepthStencilStateCreateInfo ds{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    ds.depthTestEnable = d.depth, ds.depthWriteEnable = d.depth && d.depth_write, ds.depthCompareOp = d.depth_op;
    ds.stencilTestEnable = d.stencil, ds.front = ds.back = d.st;
    ds.depthBoundsTestEnable = d.depth_bounds, ds.minDepthBounds = d.zmin, ds.maxDepthBounds = d.zmax;
    VkPipelineColorBlendAttachmentState cba[2]{};
    for (uint32_t i = 0; i < d.targets; ++i) {
        cba[i].colorWriteMask = d.write_mask, cba[i].blendEnable = d.blend;
        cba[i].srcColorBlendFactor = cba[i].srcAlphaBlendFactor = d.src;
        cba[i].dstColorBlendFactor = cba[i].dstAlphaBlendFactor = d.dst;
    }
    VkPipelineColorBlendStateCreateInfo cb{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    cb.attachmentCount = d.targets, cb.pAttachments = cba;
    VkDynamicState dyn[8];
    uint32_t ndyn = 0;
    if (!d.scissors || d.dynamic_viewports) dyn[ndyn++] = VK_DYNAMIC_STATE_SCISSOR;
    if (d.dynamic_viewports) dyn[ndyn++] = VK_DYNAMIC_STATE_VIEWPORT;
    if (d.dynamic_stencil_ref) {
        dyn[ndyn++] = VK_DYNAMIC_STATE_STENCIL_REFERENCE;
        dyn[ndyn++] = VK_DYNAMIC_STATE_STENCIL_COMPARE_MASK;
        dyn[ndyn++] = VK_DYNAMIC_STATE_STENCIL_WRITE_MASK;
    }
    if (d.dynamic_blend) dyn[ndyn++] = VK_DYNAMIC_STATE_BLEND_CONSTANTS;
    if (d.dynamic_bias) dyn[ndyn++] = VK_DYNAMIC_STATE_DEPTH_BIAS;
    if (d.dynamic_line_width) dyn[ndyn++] = VK_DYNAMIC_STATE_LINE_WIDTH;
    if (d.dynamic_depth_bounds) dyn[ndyn++] = VK_DYNAMIC_STATE_DEPTH_BOUNDS;
    VkPipelineDynamicStateCreateInfo dy{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dy.dynamicStateCount = ndyn, dy.pDynamicStates = dyn;
    VkGraphicsPipelineCreateInfo ci{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    ci.stageCount = nst, ci.pStages = st, ci.pTessellationState = d.tes ? &ts : nullptr, ci.pVertexInputState = &vi, ci.pInputAssemblyState = &ia, ci.pViewportState = &vps;
    ci.pRasterizationState = &rs, ci.pMultisampleState = &ms, ci.pDepthStencilState = &ds, ci.pColorBlendState = &cb;
    ci.pDynamicState = &dy, ci.layout = d.layout, ci.renderPass = d.rp, ci.subpass = d.subpass;
    VkPipeline p = VK_NULL_HANDLE;
    check_vk(vkCreateGraphicsPipelines(C.dev, d.cache, 1, &ci, nullptr, &p), "vkCreateGraphicsPipelines");
    return p;
}

// Render pass with `ncolor` color attachments (cleared, then TRANSFER_SRC) and an optional depth attachment.
VkRenderPass make_pass(uint32_t ncolor, VkFormat depth, VkAttachmentLoadOp load = VK_ATTACHMENT_LOAD_OP_CLEAR,
                       VkFormat cfmt = kColorFmt) {
    VkAttachmentDescription att[3]{};
    VkAttachmentReference cref[2]{}, zref{};
    for (uint32_t i = 0; i < ncolor; ++i) {
        att[i].format = cfmt, att[i].samples = VK_SAMPLE_COUNT_1_BIT, att[i].loadOp = load;
        att[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE, att[i].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        att[i].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        att[i].initialLayout = load == VK_ATTACHMENT_LOAD_OP_LOAD ? VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL : VK_IMAGE_LAYOUT_UNDEFINED;
        att[i].finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        cref[i] = {i, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    }
    uint32_t n = ncolor;
    if (depth != VK_FORMAT_UNDEFINED) {
        att[n].format = depth, att[n].samples = VK_SAMPLE_COUNT_1_BIT;
        att[n].loadOp = att[n].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        att[n].storeOp = att[n].stencilStoreOp = VK_ATTACHMENT_STORE_OP_STORE;
        att[n].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
        zref = {n, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
        ++n;
    }
    VkSubpassDescription sp{};
    sp.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    sp.colorAttachmentCount = ncolor, sp.pColorAttachments = cref;
    sp.pDepthStencilAttachment = depth != VK_FORMAT_UNDEFINED ? &zref : nullptr;
    VkRenderPassCreateInfo ci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    ci.attachmentCount = n, ci.pAttachments = att, ci.subpassCount = 1, ci.pSubpasses = &sp;
    VkRenderPass rp = VK_NULL_HANDLE;
    check_vk(vkCreateRenderPass(C.dev, &ci, nullptr, &rp), "vkCreateRenderPass");
    return rp;
}

VkFramebuffer make_fb(VkRenderPass rp, const VkImageView* views, uint32_t n, uint32_t layers = 1) {
    VkFramebufferCreateInfo ci{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
    ci.renderPass = rp, ci.attachmentCount = n, ci.pAttachments = views, ci.width = W, ci.height = H, ci.layers = layers;
    VkFramebuffer fb = VK_NULL_HANDLE;
    check_vk(vkCreateFramebuffer(C.dev, &ci, nullptr, &fb), "vkCreateFramebuffer");
    return fb;
}

void begin_pass(VkRenderPass rp, VkFramebuffer fb, const VkClearValue* clears, uint32_t n,
                VkSubpassContents contents = VK_SUBPASS_CONTENTS_INLINE) {
    VkRenderPassBeginInfo bi{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
    bi.renderPass = rp, bi.framebuffer = fb, bi.renderArea = {{0, 0}, {W, H}}, bi.clearValueCount = n, bi.pClearValues = clears;
    vkCmdBeginRenderPass(C.cmd, &bi, contents);
    if (contents == VK_SUBPASS_CONTENTS_INLINE) {
        const VkRect2D sc{{0, 0}, {W, H}};
        vkCmdSetScissor(C.cmd, 0, 1, &sc);
    }
}

VkClearValue clear_color(float r, float g, float b, float a) {
    VkClearValue v{};
    v.color.float32[0] = r, v.color.float32[1] = g, v.color.float32[2] = b, v.color.float32[3] = a;
    return v;
}

VkClearValue clear_ds(float d, uint32_t s) {
    VkClearValue v{};
    v.depthStencil = {d, s};
    return v;
}

// Quad from (x0,y0) to (x1,y1) in NDC as two triangles, one color.
void quad(Vtx* v, float x0, float y0, float x1, float y1, float r, float g, float b, float a = 1.0f) {
    const Vtx c[6] = {{x0, y0, r, g, b, a}, {x1, y0, r, g, b, a}, {x1, y1, r, g, b, a},
                      {x0, y0, r, g, b, a}, {x1, y1, r, g, b, a}, {x0, y1, r, g, b, a}};
    memcpy(v, c, sizeof(c));
}

// Shared objects of the drawing tests
struct Common {
    VkShaderModule color_vs, color_fs, ubo_fs, tex_vs, tex_fs, sep_fs, mrt_fs, spec_fs, arr_fs, unorm_fs, uint_fs, inst_vs, texbuf_fs, vary_vs, vary_fs;
    VkPipelineLayout push_layout;
    Buf vb; // up to 64 quads
};
Common G;

void push(float ox, float oy, float z, const float tint[4]) {
    PushBlock pb{ox, oy, z, 0, {tint[0], tint[1], tint[2], tint[3]}};
    vkCmdPushConstants(C.cmd, G.push_layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                       sizeof(pb), &pb);
}

const float kWhite[4] = {1, 1, 1, 1};

void bind_vb(VkDeviceSize off = 0) { vkCmdBindVertexBuffers(C.cmd, 0, 1, &G.vb.buf, &off); }

// --- Tests ---

void test_instance_queries() {
    g_test = "instance";
    uint32_t n = 0;
    check_vk(vkEnumerateInstanceLayerProperties(&n, nullptr), "vkEnumerateInstanceLayerProperties");
    n = 0;
    check_vk(vkEnumerateInstanceExtensionProperties(nullptr, &n, nullptr), "vkEnumerateInstanceExtensionProperties");
    check(vkGetInstanceProcAddr(VK_NULL_HANDLE, "vkCreateInstance") != nullptr, "global vkCreateInstance");
    check(vkGetInstanceProcAddr(VK_NULL_HANDLE, "vkEnumerateInstanceLayerProperties") != nullptr, "global layer enumeration");
}

// Vulkan 1.0 core commands, resolved through vkGetInstanceProcAddr
const char* const kCore10[] = {
    "vkCreateInstance", "vkDestroyInstance", "vkEnumeratePhysicalDevices", "vkGetPhysicalDeviceFeatures",
    "vkGetPhysicalDeviceFormatProperties", "vkGetPhysicalDeviceImageFormatProperties", "vkGetPhysicalDeviceProperties",
    "vkGetPhysicalDeviceQueueFamilyProperties", "vkGetPhysicalDeviceMemoryProperties", "vkGetInstanceProcAddr",
    "vkGetDeviceProcAddr", "vkCreateDevice", "vkDestroyDevice", "vkEnumerateInstanceExtensionProperties",
    "vkEnumerateDeviceExtensionProperties", "vkEnumerateInstanceLayerProperties", "vkEnumerateDeviceLayerProperties",
    "vkGetDeviceQueue", "vkQueueSubmit", "vkQueueWaitIdle", "vkDeviceWaitIdle", "vkAllocateMemory", "vkFreeMemory",
    "vkMapMemory", "vkUnmapMemory", "vkFlushMappedMemoryRanges", "vkInvalidateMappedMemoryRanges", "vkGetDeviceMemoryCommitment",
    "vkBindBufferMemory", "vkBindImageMemory", "vkGetBufferMemoryRequirements", "vkGetImageMemoryRequirements",
    "vkGetImageSparseMemoryRequirements", "vkGetPhysicalDeviceSparseImageFormatProperties", "vkQueueBindSparse", "vkCreateFence",
    "vkDestroyFence", "vkResetFences", "vkGetFenceStatus", "vkWaitForFences", "vkCreateSemaphore", "vkDestroySemaphore",
    "vkCreateEvent", "vkDestroyEvent", "vkGetEventStatus", "vkSetEvent", "vkResetEvent", "vkCreateQueryPool", "vkDestroyQueryPool",
    "vkGetQueryPoolResults", "vkCreateBuffer", "vkDestroyBuffer", "vkCreateBufferView", "vkDestroyBufferView", "vkCreateImage",
    "vkDestroyImage", "vkGetImageSubresourceLayout", "vkCreateImageView", "vkDestroyImageView", "vkCreateShaderModule",
    "vkDestroyShaderModule", "vkCreatePipelineCache", "vkDestroyPipelineCache", "vkGetPipelineCacheData", "vkMergePipelineCaches",
    "vkCreateGraphicsPipelines", "vkCreateComputePipelines", "vkDestroyPipeline", "vkCreatePipelineLayout", "vkDestroyPipelineLayout",
    "vkCreateSampler", "vkDestroySampler", "vkCreateDescriptorSetLayout", "vkDestroyDescriptorSetLayout", "vkCreateDescriptorPool",
    "vkDestroyDescriptorPool", "vkResetDescriptorPool", "vkAllocateDescriptorSets", "vkFreeDescriptorSets", "vkUpdateDescriptorSets",
    "vkCreateFramebuffer", "vkDestroyFramebuffer", "vkCreateRenderPass", "vkDestroyRenderPass", "vkGetRenderAreaGranularity",
    "vkCreateCommandPool", "vkDestroyCommandPool", "vkResetCommandPool", "vkAllocateCommandBuffers", "vkFreeCommandBuffers",
    "vkBeginCommandBuffer", "vkEndCommandBuffer", "vkResetCommandBuffer", "vkCmdBindPipeline", "vkCmdSetViewport", "vkCmdSetScissor",
    "vkCmdSetLineWidth", "vkCmdSetDepthBias", "vkCmdSetBlendConstants", "vkCmdSetDepthBounds", "vkCmdSetStencilCompareMask",
    "vkCmdSetStencilWriteMask", "vkCmdSetStencilReference", "vkCmdBindDescriptorSets", "vkCmdBindIndexBuffer",
    "vkCmdBindVertexBuffers", "vkCmdDraw", "vkCmdDrawIndexed", "vkCmdDrawIndirect", "vkCmdDrawIndexedIndirect", "vkCmdDispatch",
    "vkCmdDispatchIndirect", "vkCmdCopyBuffer", "vkCmdCopyImage", "vkCmdBlitImage", "vkCmdCopyBufferToImage",
    "vkCmdCopyImageToBuffer", "vkCmdUpdateBuffer", "vkCmdFillBuffer", "vkCmdClearColorImage", "vkCmdClearDepthStencilImage",
    "vkCmdClearAttachments", "vkCmdResolveImage", "vkCmdSetEvent", "vkCmdResetEvent", "vkCmdWaitEvents", "vkCmdPipelineBarrier",
    "vkCmdBeginQuery", "vkCmdEndQuery", "vkCmdResetQueryPool", "vkCmdWriteTimestamp", "vkCmdCopyQueryPoolResults",
    "vkCmdPushConstants", "vkCmdBeginRenderPass", "vkCmdNextSubpass", "vkCmdEndRenderPass", "vkCmdExecuteCommands",
};

void test_physical_device() {
    g_test = "physical-device";
    check(VK_API_VERSION_MAJOR(C.props.apiVersion) == 1, "apiVersion major 1");
    uint32_t n = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(C.phys, &n, nullptr);
    check(n >= 1, "queue family count");
    VkQueueFamilyProperties qf{};
    n = 1;
    vkGetPhysicalDeviceQueueFamilyProperties(C.phys, &n, &qf);
    check((qf.queueFlags & VK_QUEUE_GRAPHICS_BIT) && qf.queueCount >= 1, "graphics queue family");
    check(mem_type(~0u, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) != ~0u, "host coherent memory");
    check(mem_type(~0u, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT) != ~0u, "device local memory");
    VkFormatProperties fp;
    vkGetPhysicalDeviceFormatProperties(C.phys, kColorFmt, &fp);
    check((fp.optimalTilingFeatures & (VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
                                       VK_FORMAT_FEATURE_BLIT_SRC_BIT | VK_FORMAT_FEATURE_BLIT_DST_BIT)) ==
              (VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_BLIT_SRC_BIT |
               VK_FORMAT_FEATURE_BLIT_DST_BIT),
          "R8G8B8A8_UNORM optimal features");
    vkGetPhysicalDeviceFormatProperties(C.phys, VK_FORMAT_R32G32_SFLOAT, &fp);
    check(fp.bufferFeatures & VK_FORMAT_FEATURE_VERTEX_BUFFER_BIT, "R32G32_SFLOAT vertex buffer");
    VkImageFormatProperties ifp;
    check_vk(vkGetPhysicalDeviceImageFormatProperties(C.phys, kColorFmt, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
                                                      VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, 0, &ifp),
             "vkGetPhysicalDeviceImageFormatProperties");
    check(ifp.maxExtent.width >= 4096 && ifp.maxMipLevels >= 13 && (ifp.sampleCounts & VK_SAMPLE_COUNT_1_BIT), "image format limits");
    check(vkGetPhysicalDeviceImageFormatProperties(C.phys, VK_FORMAT_R64G64B64A64_SFLOAT, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
                                                   VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, 0, &ifp) == VK_ERROR_FORMAT_NOT_SUPPORTED,
          "unsupported format rejected");
    n = 1;
    vkGetPhysicalDeviceSparseImageFormatProperties(C.phys, kColorFmt, VK_IMAGE_TYPE_2D, VK_SAMPLE_COUNT_1_BIT,
                                                   VK_IMAGE_USAGE_SAMPLED_BIT, VK_IMAGE_TILING_OPTIMAL, &n, nullptr);
    check(true, "sparse image format query");
    n = 0;
    check_vk(vkEnumerateDeviceExtensionProperties(C.phys, nullptr, &n, nullptr), "vkEnumerateDeviceExtensionProperties");
    check_vk(vkEnumerateDeviceLayerProperties(C.phys, &n, nullptr), "vkEnumerateDeviceLayerProperties");
    const VkPhysicalDeviceLimits& l = C.props.limits;
    check(l.maxImageDimension2D >= 4096 && l.maxPushConstantsSize >= 128 && l.maxBoundDescriptorSets >= 4 &&
              l.maxColorAttachments >= 4 && l.maxUniformBufferRange >= 16384 && l.maxVertexInputAttributes >= 16,
          "minimum limits");
    const uint64_t res = uint64_t{l.maxPerStageDescriptorUniformBuffers} + l.maxPerStageDescriptorStorageBuffers +
                         l.maxPerStageDescriptorSampledImages + l.maxPerStageDescriptorStorageImages +
                         l.maxPerStageDescriptorInputAttachments + l.maxColorAttachments;
    char msg[128];
    snprintf(msg, sizeof(msg), "maxPerStageResources %u >= min(128, %llu)", l.maxPerStageResources, static_cast<unsigned long long>(res));
    check(l.maxPerStageResources >= (res < 128 ? res : 128), msg);
}

void test_proc_addr() {
    g_test = "proc-addr";
    int missing = 0;
    for (const char* name : kCore10)
        if (!vkGetInstanceProcAddr(C.inst, name)) {
            ++missing;
            printf("[vksuite] missing %s\n", name);
        }
    check(missing == 0, "all Vulkan 1.0 commands resolve");
    check(vkGetDeviceProcAddr(C.dev, "vkCmdDraw") != nullptr, "device vkCmdDraw");
    check(vkGetDeviceProcAddr(C.dev, "vkQueueSubmit") != nullptr, "device vkQueueSubmit");
    check(vkGetDeviceProcAddr(C.dev, "vkNotACommand") == nullptr, "unknown command is NULL");
    check(vkGetInstanceProcAddr(VK_NULL_HANDLE, "vkDestroyInstance") == nullptr, "instance command needs an instance");
}

// Allocation callbacks: every host allocation made through them is returned.
struct AllocStats {
    int live = 0, total = 0;
};
void* VKAPI_PTR cb_alloc(void* user, size_t size, size_t align, VkSystemAllocationScope) {
    auto* s = static_cast<AllocStats*>(user);
    void* p = aligned_alloc(align < 16 ? 16 : align, (size + 15) & ~size_t{15});
    if (p) ++s->live, ++s->total;
    return p;
}
void* VKAPI_PTR cb_realloc(void* user, void* old, size_t size, size_t align, VkSystemAllocationScope scope) {
    if (!old) return cb_alloc(user, size, align, scope);
    void* p = realloc(old, size);
    return p;
}
void VKAPI_PTR cb_free(void* user, void* p) {
    if (!p) return;
    --static_cast<AllocStats*>(user)->live;
    free(p);
}

void test_allocator() {
    g_test = "allocation-callbacks";
    AllocStats s;
    VkAllocationCallbacks cb{&s, cb_alloc, cb_realloc, cb_free, nullptr, nullptr};
    VkBufferCreateInfo bci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    bci.size = 256, bci.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    VkBuffer b = VK_NULL_HANDLE;
    check_vk(vkCreateBuffer(C.dev, &bci, &cb, &b), "vkCreateBuffer with callbacks");
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sci.maxLod = 1.0f;
    VkSampler smp = VK_NULL_HANDLE;
    check_vk(vkCreateSampler(C.dev, &sci, &cb, &smp), "vkCreateSampler with callbacks");
    vkDestroySampler(C.dev, smp, &cb);
    vkDestroyBuffer(C.dev, b, &cb);
    check(s.live == 0, "callback allocations freed");
}

void test_memory() {
    g_test = "memory";
    VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    ai.allocationSize = 4096;
    ai.memoryTypeIndex = mem_type(~0u, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT);
    VkDeviceMemory m = VK_NULL_HANDLE;
    check_vk(vkAllocateMemory(C.dev, &ai, nullptr, &m), "vkAllocateMemory");
    void* p = nullptr;
    check_vk(vkMapMemory(C.dev, m, 256, 1024, 0, &p), "vkMapMemory");
    memset(p, 0x5a, 1024);
    const VkMappedMemoryRange r{VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE, nullptr, m, 256, VK_WHOLE_SIZE};
    check_vk(vkFlushMappedMemoryRanges(C.dev, 1, &r), "vkFlushMappedMemoryRanges");
    check_vk(vkInvalidateMappedMemoryRanges(C.dev, 1, &r), "vkInvalidateMappedMemoryRanges");
    vkUnmapMemory(C.dev, m);
    vkFreeMemory(C.dev, m, nullptr);
}

void test_buffers() {
    g_test = "buffer-transfers";
    Buf a = make_buffer(1024, VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    Buf dl = make_buffer(1024, VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false);
    Buf b = make_buffer(1024, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    memset(a.map, 0, 1024);
    memset(b.map, 0xee, 1024);
    begin();
    vkCmdFillBuffer(C.cmd, a.buf, 0, 256, 0x11223344u);
    const uint32_t upd[4] = {1, 2, 3, 4};
    vkCmdUpdateBuffer(C.cmd, a.buf, 256, sizeof(upd), upd);
    VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER, nullptr, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT};
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
    const VkBufferCopy c1{0, 0, 512};
    vkCmdCopyBuffer(C.cmd, a.buf, dl.buf, 1, &c1);
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
    const VkBufferCopy c2[2] = {{0, 64, 256}, {256, 0, 16}};
    vkCmdCopyBuffer(C.cmd, dl.buf, b.buf, 2, c2);
    vkCmdFillBuffer(C.cmd, b.buf, 1020, VK_WHOLE_SIZE, 0xabcdef01u);
    submit();
    uint32_t w[4];
    memcpy(w, b.map, 16);
    check(w[0] == 1 && w[3] == 4, "update + copy");
    memcpy(w, b.map + 64, 4);
    check(w[0] == 0x11223344u, "fill + copy");
    memcpy(w, b.map + 316, 4);
    check(w[0] == 0x11223344u, "copy region end");
    check(b.map[320] == 0xee, "outside copy untouched");
    memcpy(w, b.map + 1020, 4);
    check(w[0] == 0xabcdef01u, "fill to VK_WHOLE_SIZE");
    free_buffer(a);
    free_buffer(dl);
    free_buffer(b);
}

void test_clear_copy_image() {
    g_test = "clear-copy-image";
    Img img = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT);
    Img dst = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT);
    begin();
    barrier(img, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    barrier(dst, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    VkClearColorValue cv{};
    cv.float32[0] = 0.2f, cv.float32[1] = 0.4f, cv.float32[2] = 0.6f, cv.float32[3] = 1.0f;
    const VkImageSubresourceRange range{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    vkCmdClearColorImage(C.cmd, img.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &cv, 1, &range);
    cv.float32[0] = 1, cv.float32[1] = 0, cv.float32[2] = 0;
    vkCmdClearColorImage(C.cmd, dst.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &cv, 1, &range);
    barrier(img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
    VkImageCopy ic{};
    ic.srcSubresource = ic.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    ic.srcOffset = {0, 0, 0}, ic.dstOffset = {8, 4, 0}, ic.extent = {4, 6, 1};
    vkCmdCopyImage(C.cmd, img.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, dst.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &ic);
    submit();
    Rgba px[W * H];
    readback(img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 5, 7, {51, 102, 153, 255});
    readback(dst, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, px);
    expect_px(px, W, 0, 0, {255, 0, 0, 255});
    expect_px(px, W, 8, 4, {51, 102, 153, 255});
    expect_px(px, W, 11, 9, {51, 102, 153, 255});
    expect_px(px, W, 12, 9, {255, 0, 0, 255});
    expect_px(px, W, 11, 10, {255, 0, 0, 255});
    free_image(img);
    free_image(dst);
}

// Regions with gaps between rows and layers in the buffer, at every alignment of small texels, in both directions
void test_copy_rows(VkFormat fmt, uint32_t texel, const char* name) {
    constexpr uint32_t kW = 93, kH = 41, kLayers = 2, kLevels = 2, kGap = 0xee;
    g_test = name;
    const uint32_t w = kW / 2, h = kH / 2, all = w * h * texel;
    Img img = make_image(fmt, kW, kH, VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, VK_IMAGE_TILING_OPTIMAL, 0, 1, kLayers, kLevels);
    Buf first = make_buffer(all * kLayers, VK_BUFFER_USAGE_TRANSFER_SRC_BIT), last = make_buffer(all * kLayers, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    uint32_t bad = 0;
    for (uint32_t k = 0; k < 12; ++k) {
        const uint32_t x = k % 5, y = k % 3, cw = w - x - k % 7, ch = h - y - k % 4, rl = cw + k % 6, ih = ch + k % 3, off = k * texel;
        const VkDeviceSize size = off + VkDeviceSize{rl} * ih * kLayers * texel;
        Buf up = make_buffer(size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT), down = make_buffer(size, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
        for (uint32_t i = 0; i < all * kLayers; ++i) first.map[i] = static_cast<uint8_t>(i * 7 + (i >> 8) + k);
        for (uint32_t i = 0; i < size; ++i) up.map[i] = static_cast<uint8_t>(i * 13 + (i >> 8) * 5 + 3 * k), down.map[i] = kGap;
        VkBufferImageCopy whole{}, part{};
        whole.imageSubresource = part.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 1, 0, kLayers};
        whole.imageExtent = {w, h, 1};
        part.bufferOffset = off, part.bufferRowLength = rl, part.bufferImageHeight = ih;
        part.imageOffset = {static_cast<int32_t>(x), static_cast<int32_t>(y), 0}, part.imageExtent = {cw, ch, 1};
        begin();
        barrier(img, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
        vkCmdCopyBufferToImage(C.cmd, first.buf, img.img, VK_IMAGE_LAYOUT_GENERAL, 1, &whole);
        barrier(img, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL);
        vkCmdCopyBufferToImage(C.cmd, up.buf, img.img, VK_IMAGE_LAYOUT_GENERAL, 1, &part);
        barrier(img, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL);
        vkCmdCopyImageToBuffer(C.cmd, img.img, VK_IMAGE_LAYOUT_GENERAL, last.buf, 1, &whole);
        vkCmdCopyImageToBuffer(C.cmd, img.img, VK_IMAGE_LAYOUT_GENERAL, down.buf, 1, &part);
        submit();
        for (uint32_t l = 0; l < kLayers; ++l)
            for (uint32_t i = 0; i < all; ++i) {
                const uint32_t px = i / texel % w, py = i / texel / w;
                const bool in = px >= x && px < x + cw && py >= y && py < y + ch;
                const uint32_t at = in ? off + ((l * ih + py - y) * rl + px - x) * texel + i % texel : 0;
                bad += last.map[l * all + i] != (in ? up.map[at] : first.map[l * all + i]);
            }
        for (uint32_t i = 0; i < size; ++i) {
            const uint32_t t = i < off ? 0 : (i - off) / texel;
            const bool in = i >= off && t % rl < cw && t / rl % ih < ch;
            bad += down.map[i] != (in ? up.map[i] : kGap);
        }
        free_buffer(up), free_buffer(down);
    }
    char msg[64];
    snprintf(msg, sizeof(msg), "%u wrong bytes", bad);
    check(!bad, msg);
    free_buffer(first), free_buffer(last), free_image(img);
}

void test_draw() {
    g_test = "render-pass-draw";
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp;
    VkPipeline p = make_pipeline(pd);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 0, 1, 1, 0, 0);       // left half red
    quad(v + 6, 0, 0, 1, 1, 0, 1, 0);     // bottom right quarter green, tinted below
    VkQueryPoolCreateInfo qci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    qci.queryType = VK_QUERY_TYPE_OCCLUSION, qci.queryCount = 1;
    VkQueryPool qp = VK_NULL_HANDLE;
    check_vk(vkCreateQueryPool(C.dev, &qci, nullptr, &qp), "occlusion query pool");
    begin();
    vkCmdResetQueryPool(C.cmd, qp, 0, 1);
    const VkClearValue cc = clear_color(0, 0, 1, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdBeginQuery(C.cmd, qp, 0, C.features.occlusionQueryPrecise ? VK_QUERY_CONTROL_PRECISE_BIT : 0);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdEndQuery(C.cmd, qp, 0);
    const float half[4] = {1, 0.5f, 1, 1};
    push(0, 0, 0, half);
    vkCmdDraw(C.cmd, 6, 1, 6, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 4, {255, 0, 0, 255});
    expect_px(px, W, 15, 28, {255, 0, 0, 255});
    expect_px(px, W, 24, 4, {0, 0, 255, 255});
    expect_px(px, W, 24, 24, {0, 128, 0, 255}); // vertex color * push constant tint in the fragment stage
    uint64_t samples = 0;
    check_vk(vkGetQueryPoolResults(C.dev, qp, 0, 1, sizeof(samples), &samples, 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT),
             "occlusion result");
    char msg[96];
    snprintf(msg, sizeof(msg), "occlusion samples of the left half: %llu expected %u", static_cast<unsigned long long>(samples),
             W / 2 * H);
    check(C.features.occlusionQueryPrecise ? samples == W / 2 * H : samples > 0, msg);
    vkDestroyQueryPool(C.dev, qp, nullptr);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

// Subpass without attachments: the pipeline's rasterizationSamples count, the area is the framebuffer's
void test_no_attachments(uint32_t n) {
    g_test = n > 1 ? "no-attachments-4x" : "no-attachments-1x";
    if (!(C.props.limits.framebufferNoAttachmentsSampleCounts & n)) {
        check(n != 4, "framebufferNoAttachmentsSampleCounts has the required 4 samples");
        return;
    }
    VkRenderPass rp = make_pass(0, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, nullptr, 0);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.targets = 0, pd.samples = n;
    VkPipeline p = make_pipeline(pd);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 0, 1, 1, 0, 0); // left half
    VkQueryPoolCreateInfo qci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    qci.queryType = VK_QUERY_TYPE_OCCLUSION, qci.queryCount = 1;
    VkQueryPool qp = VK_NULL_HANDLE;
    check_vk(vkCreateQueryPool(C.dev, &qci, nullptr, &qp), "occlusion query pool");
    begin();
    vkCmdResetQueryPool(C.cmd, qp, 0, 1);
    begin_pass(rp, fb, nullptr, 0);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdBeginQuery(C.cmd, qp, 0, C.features.occlusionQueryPrecise ? VK_QUERY_CONTROL_PRECISE_BIT : 0);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdEndQuery(C.cmd, qp, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    uint64_t samples = 0;
    check_vk(vkGetQueryPoolResults(C.dev, qp, 0, 1, sizeof(samples), &samples, 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT),
             "occlusion result");
    char msg[96];
    snprintf(msg, sizeof(msg), "occlusion samples of the left half: %llu expected %u", static_cast<unsigned long long>(samples),
             W / 2 * H * n);
    check(C.features.occlusionQueryPrecise ? samples == W / 2 * H * n : samples > 0, msg);
    vkDestroyQueryPool(C.dev, qp, nullptr);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
}

// variableMultisampleRate: pipelines of 1 and 4 samples in one subpass without attachments, each counting its own
void test_variable_rate() {
    g_test = "variable-multisample-rate";
    if (!C.features.variableMultisampleRate) return;
    check((C.props.limits.framebufferNoAttachmentsSampleCounts & (VK_SAMPLE_COUNT_1_BIT | VK_SAMPLE_COUNT_4_BIT)) ==
              (VK_SAMPLE_COUNT_1_BIT | VK_SAMPLE_COUNT_4_BIT), "no-attachment sample counts 1 and 4");
    VkRenderPass rp = make_pass(0, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, nullptr, 0);
    VkPipeline p[2];
    const uint32_t n[2] = {1, 4};
    for (int i = 0; i < 2; ++i) {
        PipeDesc pd;
        pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.targets = 0, pd.samples = n[i];
        p[i] = make_pipeline(pd);
    }
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 0, 1, 1, 0, 0);    // left half
    quad(v + 6, 0, -1, 1, 1, 1, 0, 0); // right half
    VkQueryPoolCreateInfo qci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    qci.queryType = VK_QUERY_TYPE_OCCLUSION, qci.queryCount = 3;
    VkQueryPool qp = VK_NULL_HANDLE;
    check_vk(vkCreateQueryPool(C.dev, &qci, nullptr, &qp), "occlusion query pool");
    const VkQueryControlFlags precise = C.features.occlusionQueryPrecise ? VK_QUERY_CONTROL_PRECISE_BIT : 0;
    begin();
    vkCmdResetQueryPool(C.cmd, qp, 0, 3);
    begin_pass(rp, fb, nullptr, 0);
    bind_vb();
    push(0, 0, 0, kWhite);
    // 1, 4 and again 1 sample: the second switch back must not keep the 4
    const uint32_t first[3] = {0, 6, 0};
    for (uint32_t q = 0; q < 3; ++q) {
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p[q == 1]);
        vkCmdBeginQuery(C.cmd, qp, q, precise);
        vkCmdDraw(C.cmd, 6, 1, first[q], 0);
        vkCmdEndQuery(C.cmd, qp, q);
    }
    vkCmdEndRenderPass(C.cmd);
    submit();
    uint64_t s[3] = {};
    check_vk(vkGetQueryPoolResults(C.dev, qp, 0, 3, sizeof(s), s, 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT),
             "occlusion results");
    for (uint32_t q = 0; q < 3; ++q) {
        const uint64_t want = uint64_t{W / 2} * H * (q == 1 ? 4 : 1);
        char msg[96];
        snprintf(msg, sizeof(msg), "draw %u with %u samples counts %llu, expected %llu", q, q == 1 ? 4u : 1u,
                 static_cast<unsigned long long>(s[q]), static_cast<unsigned long long>(want));
        check(precise ? s[q] == want : s[q] > 0, msg);
    }
    vkDestroyQueryPool(C.dev, qp, nullptr);
    for (VkPipeline x : p) vkDestroyPipeline(C.dev, x, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
}

// Cull distances: a primitive with one negative at all its vertices is dropped, one crossing zero is drawn
// whole; 3 clip and 5 cull distances together, the FS reads them
void test_cull_distance() {
    g_test = "cull-distance";
    if (!C.features.shaderCullDistance) {
        check(C.props.limits.maxCullDistances == 0, "no cull distances without shaderCullDistance");
        return;
    }
    check(C.props.limits.maxCullDistances >= 8 && C.props.limits.maxCombinedClipAndCullDistances >= 8, "cull distance limits");
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    VkShaderModule vs = MODULE(kSpv_cull_vert), fs = MODULE(kSpv_cull_frag);
    PipeDesc pd;
    pd.vs = vs, pd.fs = fs, pd.layout = G.push_layout, pd.rp = rp, pd.color_input = false;
    VkPipeline p = make_pipeline(pd);
    if (!check(p != VK_NULL_HANDLE, "pipeline with 3 clip and 5 cull distances")) return;
    // bottom left kept, bottom right culled, top band across the whole width crossing zero
    const float pos[36] = {-1, 0, 0, 0, 0, 1, -1, 0, 0, 1, -1, 1, /**/ 0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 1,
                           -1, -1, 1, -1, 1, 0, -1, -1, 1, 0, -1, 0};
    memcpy(G.vb.map, pos, sizeof(pos));
    begin();
    const VkClearValue cc = clear_color(0, 0, 1, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    vkCmdDraw(C.cmd, 18, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 24, {0, 0, 64, 255});   // kept, the FS reads cull distance 4 (0.5)
    expect_px(px, W, 24, 24, {0, 0, 255, 255}); // culled: the clear colour
    expect_px(px, W, 4, 4, {255, 0, 255, 255}); // crossing zero, also where x < 0: not clipped (distance 0 is 2)
    expect_px(px, W, 28, 4, {255, 0, 255, 255});
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyShaderModule(C.dev, vs, nullptr);
    vkDestroyShaderModule(C.dev, fs, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

// Depth bounds: fragments pass where the stored depth lies in the bounds of the pipeline or of vkCmdSetDepthBounds,
// whatever their own depth, with the depth test off
void test_depth_bounds() {
    g_test = "depth-bounds";
    if (!C.features.depthBounds) {
        printf("[vksuite] skip %s: no depthBounds\n", g_test);
        return;
    }
    const VkFormat zf = C.depth_fmt != VK_FORMAT_UNDEFINED ? C.depth_fmt : C.ds_fmt;
    if (!check(zf != VK_FORMAT_UNDEFINED, "depth format available")) return;
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    Img z = make_image(zf, W, H, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT);
    VkRenderPass rp = make_pass(1, zf);
    const VkImageView views[2] = {rt.view, z.view};
    VkFramebuffer fb = make_fb(rp, views, 2);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.depth = true, pd.depth_op = VK_COMPARE_OP_ALWAYS;
    VkPipeline pz = make_pipeline(pd);
    pd.depth = false, pd.depth_bounds = true, pd.zmin = 0.5f, pd.zmax = 0.8f;
    VkPipeline pb = make_pipeline(pd);
    pd.dynamic_depth_bounds = true, pd.zmin = 0.0f, pd.zmax = 0.0f;
    VkPipeline pdyn = make_pipeline(pd);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 0, 1, 1, 0, 0);       // left red
    quad(v + 6, 0, -1, 1, 1, 0, 0, 1);    // right blue
    quad(v + 12, -1, -1, 1, 1, 1, 1, 0);  // full yellow
    quad(v + 18, -1, -1, 1, 1, 0, 1, 0);  // full green
    quad(v + 24, -1, -1, 1, 1, 1, 0, 1);  // full magenta
    begin();
    const VkClearValue cc[2] = {clear_color(0, 0, 0, 1), clear_ds(1.0f, 0)};
    begin_pass(rp, fb, cc, 2);
    bind_vb();
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pz);
    push(0, 0, 0.25f, kWhite);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    push(0, 0, 0.75f, kWhite);
    vkCmdDraw(C.cmd, 6, 1, 6, 0);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pb); // [0.5, 0.8]: the right half
    push(0, 0, 0.1f, kWhite);
    vkCmdDraw(C.cmd, 6, 1, 12, 0);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pdyn);
    vkCmdSetDepthBounds(C.cmd, 0.0f, 0.3f); // the left half
    vkCmdDraw(C.cmd, 6, 1, 18, 0);
    vkCmdSetDepthBounds(C.cmd, 0.8f, 1.0f); // neither
    vkCmdDraw(C.cmd, 6, 1, 24, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 4, {0, 255, 0, 255});
    expect_px(px, W, 12, 28, {0, 255, 0, 255});
    expect_px(px, W, 20, 4, {255, 255, 0, 255});
    expect_px(px, W, 28, 28, {255, 255, 0, 255});
    const VkPipeline ps[3] = {pz, pb, pdyn};
    for (VkPipeline p : ps) vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(z), free_image(rt);
}

void test_depth_stencil() {
    g_test = "depth-stencil";
    const bool stencil = C.ds_fmt != VK_FORMAT_UNDEFINED;
    const VkFormat zf = stencil ? C.ds_fmt : C.depth_fmt;
    if (!check(zf != VK_FORMAT_UNDEFINED, "depth format available")) return;
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    Img z = make_image(zf, W, H, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, zf);
    const VkImageView views[2] = {rt.view, z.view};
    VkFramebuffer fb = make_fb(rp, views, 2);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.depth = true;
    VkPipeline pz = make_pipeline(pd);
    // stencil pass: write 1 where drawn without touching color, then draw where stencil == 1
    pd.depth = false, pd.stencil = true, pd.write_mask = 0, pd.dynamic_stencil_ref = true;
    pd.st = {VK_STENCIL_OP_KEEP, VK_STENCIL_OP_REPLACE, VK_STENCIL_OP_KEEP, VK_COMPARE_OP_ALWAYS, 0xff, 0xff, 0};
    VkPipeline ps_write = stencil ? make_pipeline(pd) : VK_NULL_HANDLE;
    pd.write_mask = 0xf, pd.st = {VK_STENCIL_OP_KEEP, VK_STENCIL_OP_KEEP, VK_STENCIL_OP_KEEP, VK_COMPARE_OP_EQUAL, 0xff, 0, 0};
    VkPipeline ps_test = stencil ? make_pipeline(pd) : VK_NULL_HANDLE;

    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 1, 1, 0, 1, 0);         // full green
    quad(v + 6, -1, -1, 0, 1, 1, 0, 0);     // left red
    quad(v + 12, 0, -1, 1, 1, 0, 0, 1);     // right blue
    quad(v + 18, -1, -1, 1, 0, 0, 0, 0);    // top half (stencil marker)
    quad(v + 24, -1, -1, 1, 1, 1, 1, 0);    // full yellow
    VkQueryPoolCreateInfo qci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    qci.queryType = VK_QUERY_TYPE_OCCLUSION, qci.queryCount = 2;
    VkQueryPool qp = VK_NULL_HANDLE;
    check_vk(vkCreateQueryPool(C.dev, &qci, nullptr, &qp), "occlusion query pool");
    const VkQueryControlFlags qf = C.features.occlusionQueryPrecise ? VK_QUERY_CONTROL_PRECISE_BIT : 0;
    begin();
    vkCmdResetQueryPool(C.cmd, qp, 0, 2);
    const VkClearValue cc[2] = {clear_color(0, 0, 0, 1), clear_ds(1.0f, 0)};
    begin_pass(rp, fb, cc, 2);
    bind_vb();
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pz);
    push(0, 0, 0.5f, kWhite);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    push(0, 0, 0.7f, kWhite); // behind: rejected
    vkCmdBeginQuery(C.cmd, qp, 0, qf);
    vkCmdDraw(C.cmd, 6, 1, 6, 0);
    vkCmdEndQuery(C.cmd, qp, 0);
    push(0, 0, 0.2f, kWhite); // in front: drawn
    vkCmdBeginQuery(C.cmd, qp, 1, qf);
    vkCmdDraw(C.cmd, 6, 1, 12, 0);
    vkCmdEndQuery(C.cmd, qp, 1);
    if (stencil) {
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ps_write);
        vkCmdSetStencilReference(C.cmd, VK_STENCIL_FACE_FRONT_AND_BACK, 1);
        vkCmdSetStencilCompareMask(C.cmd, VK_STENCIL_FACE_FRONT_AND_BACK, 0xff);
        vkCmdSetStencilWriteMask(C.cmd, VK_STENCIL_FACE_FRONT_AND_BACK, 0xff);
        push(0, 0, 0, kWhite);
        vkCmdDraw(C.cmd, 6, 1, 18, 0);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ps_test);
        vkCmdSetStencilReference(C.cmd, VK_STENCIL_FACE_FRONT_AND_BACK, 1);
        vkCmdSetStencilCompareMask(C.cmd, VK_STENCIL_FACE_FRONT_AND_BACK, 0xff);
        vkCmdSetStencilWriteMask(C.cmd, VK_STENCIL_FACE_FRONT_AND_BACK, 0xff);
        vkCmdDraw(C.cmd, 6, 1, 24, 0);
    }
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    if (stencil) {
        expect_px(px, W, 4, 4, {255, 255, 0, 255});
        expect_px(px, W, 28, 4, {255, 255, 0, 255});
    }
    expect_px(px, W, 4, 28, {0, 255, 0, 255});
    expect_px(px, W, 28, 28, {0, 0, 255, 255});
    uint64_t samples[2] = {~0ull, 0};
    check_vk(vkGetQueryPoolResults(C.dev, qp, 0, 2, sizeof(samples), samples, 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT),
             "occlusion result");
    char msg[96];
    snprintf(msg, sizeof(msg), "occlusion samples of the depth-rejected half: %llu", static_cast<unsigned long long>(samples[0]));
    check(samples[0] == 0, msg);
    snprintf(msg, sizeof(msg), "occlusion samples of the right half in front: %llu expected %u",
             static_cast<unsigned long long>(samples[1]), W / 2 * H);
    check(C.features.occlusionQueryPrecise ? samples[1] == W / 2 * H : samples[1] > 0, msg);
    vkDestroyQueryPool(C.dev, qp, nullptr);
    vkDestroyPipeline(C.dev, pz, nullptr);
    vkDestroyPipeline(C.dev, ps_write, nullptr);
    vkDestroyPipeline(C.dev, ps_test, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(z);
    free_image(rt);
}

void test_depth_clear_copy() {
    g_test = "depth-clear-copy";
    const VkFormat zf = C.depth_fmt;
    if (zf == VK_FORMAT_UNDEFINED) return;
    VkFormatProperties fp;
    vkGetPhysicalDeviceFormatProperties(C.phys, zf, &fp);
    if (!(fp.optimalTilingFeatures & VK_FORMAT_FEATURE_TRANSFER_SRC_BIT)) return;
    Img z = make_image(zf, 8, 8, VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT);
    Buf rb = make_buffer(8 * 8 * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    begin();
    barrier(z, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    const VkClearDepthStencilValue dv{0.5f, 0};
    const VkImageSubresourceRange range{VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};
    vkCmdClearDepthStencilImage(C.cmd, z.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &dv, 1, &range);
    barrier(z, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
    VkBufferImageCopy r{};
    r.imageSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1}, r.imageExtent = {8, 8, 1};
    vkCmdCopyImageToBuffer(C.cmd, z.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, rb.buf, 1, &r);
    submit();
    if (zf == VK_FORMAT_D32_SFLOAT) {
        float f;
        memcpy(&f, rb.map + 4 * 9, 4);
        check(f == 0.5f, "D32 depth 0.5");
    } else {
        uint16_t u;
        memcpy(&u, rb.map + 2 * 9, 2);
        check(u >= 32767 && u <= 32768, "D16 depth 0.5");
    }
    free_buffer(rb);
    free_image(z);
}

void test_ubo_dynamic() {
    g_test = "uniform-buffer-dynamic";
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    const VkDescriptorSetLayoutBinding b{0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &b;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    check_vk(vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl), "vkCreateDescriptorSetLayout");
    const VkPushConstantRange pcr{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(PushBlock)};
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl, plci.pushConstantRangeCount = 1, plci.pPushConstantRanges = &pcr;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 2};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT, pci.maxSets = 2, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE, set2 = VK_NULL_HANDLE;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set), "vkAllocateDescriptorSets");
    const VkDeviceSize align = C.props.limits.minUniformBufferOffsetAlignment;
    const VkDeviceSize stride = align > 16 ? align : 16;
    Buf ubo = make_buffer(stride * 2, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT);
    const float c0[4] = {0, 1, 0, 1}, c1[4] = {1, 0, 1, 1};
    memcpy(ubo.map, c0, 16);
    memcpy(ubo.map + stride, c1, 16);
    const VkDescriptorBufferInfo bi{ubo.buf, 0, 16};
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = set, w.descriptorCount = 1, w.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, w.pBufferInfo = &bi;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
    // copy into a second set, then free it again
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set2), "second set");
    VkCopyDescriptorSet cp{VK_STRUCTURE_TYPE_COPY_DESCRIPTOR_SET};
    cp.srcSet = set, cp.dstSet = set2, cp.descriptorCount = 1;
    vkUpdateDescriptorSets(C.dev, 0, nullptr, 1, &cp);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.ubo_fs, pd.layout = layout, pd.rp = rp;
    VkPipeline p = make_pipeline(pd);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 0, 1, 0, 0, 0);
    quad(v + 6, 0, -1, 1, 1, 0, 0, 0);
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    PushBlock pb{0, 0, 0, 0, {1, 1, 1, 1}};
    vkCmdPushConstants(C.cmd, layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pb), &pb);
    uint32_t off = 0;
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 1, &off);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    off = static_cast<uint32_t>(stride);
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set2, 1, &off);
    vkCmdDraw(C.cmd, 6, 1, 6, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 16, {0, 255, 0, 255});
    expect_px(px, W, 28, 16, {255, 0, 255, 255});
    check_vk(vkFreeDescriptorSets(C.dev, pool, 1, &set2), "vkFreeDescriptorSets");
    check_vk(vkResetDescriptorPool(C.dev, pool, 0), "vkResetDescriptorPool");
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    free_buffer(ubo);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

// 2x2 texture: red, green / blue, white
Img make_checker() {
    Img t = make_image(kColorFmt, 2, 2, VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    Buf st = make_buffer(16, VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
    const Rgba texels[4] = {{255, 0, 0, 255}, {0, 255, 0, 255}, {0, 0, 255, 255}, {255, 255, 255, 255}};
    memcpy(st.map, texels, 16);
    begin();
    barrier(t, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    VkBufferImageCopy r{};
    r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, r.imageExtent = {2, 2, 1};
    vkCmdCopyBufferToImage(C.cmd, st.buf, t.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &r);
    barrier(t, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    submit();
    free_buffer(st);
    return t;
}

void check_quadrants(const Rgba* px, const char* what) {
    g_test = what;
    expect_px(px, W, 4, 4, {255, 0, 0, 255});
    expect_px(px, W, 28, 4, {0, 255, 0, 255});
    expect_px(px, W, 4, 28, {0, 0, 255, 255});
    expect_px(px, W, 28, 28, {255, 255, 255, 255});
}

void test_texture() {
    g_test = "texture";
    Img tex = make_checker();
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sci.magFilter = sci.minFilter = VK_FILTER_NEAREST, sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    VkSampler smp = VK_NULL_HANDLE;
    check_vk(vkCreateSampler(C.dev, &sci, nullptr, &smp), "vkCreateSampler");
    // combined: binding 1 with an immutable sampler; separate: image binding 0, sampler binding 1
    const VkDescriptorSetLayoutBinding cb{1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, &smp};
    const VkDescriptorSetLayoutBinding sb[2] = {{0, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
                                                {1, VK_DESCRIPTOR_TYPE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &cb;
    VkDescriptorSetLayout dsl[2]{};
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl[0]);
    lci.bindingCount = 2, lci.pBindings = sb;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl[1]);
    VkPipelineLayout layout[2]{};
    for (int i = 0; i < 2; ++i) {
        VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        plci.setLayoutCount = 1, plci.pSetLayouts = &dsl[i];
        vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout[i]);
    }
    const VkDescriptorPoolSize ps[3] = {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1}, {VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 1},
                                        {VK_DESCRIPTOR_TYPE_SAMPLER, 1}};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 2, pci.poolSizeCount = 3, pci.pPoolSizes = ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 2, sai.pSetLayouts = dsl;
    VkDescriptorSet sets[2]{};
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, sets), "vkAllocateDescriptorSets");
    const VkDescriptorImageInfo ii{VK_NULL_HANDLE, tex.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    const VkDescriptorImageInfo si{smp, VK_NULL_HANDLE, VK_IMAGE_LAYOUT_UNDEFINED};
    VkWriteDescriptorSet w[3]{};
    for (auto& x : w) x.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, x.descriptorCount = 1;
    w[0].dstSet = sets[0], w[0].dstBinding = 1, w[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, w[0].pImageInfo = &ii;
    w[1].dstSet = sets[1], w[1].dstBinding = 0, w[1].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, w[1].pImageInfo = &ii;
    w[2].dstSet = sets[1], w[2].dstBinding = 1, w[2].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLER, w[2].pImageInfo = &si;
    vkUpdateDescriptorSets(C.dev, 3, w, 0, nullptr);
    PipeDesc pd;
    pd.vs = G.tex_vs, pd.fs = G.tex_fs, pd.layout = layout[0], pd.rp = rp, pd.color_input = false;
    VkPipeline p[2]{};
    p[0] = make_pipeline(pd);
    pd.fs = G.sep_fs, pd.layout = layout[1];
    p[1] = make_pipeline(pd);
    const float pos[12] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
    for (int i = 0; i < 2; ++i) {
        memcpy(G.vb.map, pos, sizeof(pos));
        begin();
        const VkClearValue cc = clear_color(0, 0, 0, 0);
        begin_pass(rp, fb, &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p[i]);
        vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout[i], 0, 1, &sets[i], 0, nullptr);
        bind_vb();
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
        submit();
        Rgba px[W * H];
        readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        check_quadrants(px, i ? "texture-separate-sampler" : "texture-combined-immutable");
    }
    for (VkPipeline x : p) vkDestroyPipeline(C.dev, x, nullptr);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    for (int i = 0; i < 2; ++i) {
        vkDestroyPipelineLayout(C.dev, layout[i], nullptr);
        vkDestroyDescriptorSetLayout(C.dev, dsl[i], nullptr);
    }
    vkDestroySampler(C.dev, smp, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
    free_image(tex);
}

// One mirrored copy of the texture at each side and its edge beyond (VK_KHR_sampler_mirror_clamp_to_edge)
void test_mirror_clamp() {
    g_test = "mirror-clamp-to-edge";
    Img tex = make_checker();
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sci.magFilter = sci.minFilter = VK_FILTER_NEAREST, sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_MIRROR_CLAMP_TO_EDGE;
    VkSampler smp = VK_NULL_HANDLE;
    check_vk(vkCreateSampler(C.dev, &sci, nullptr, &smp), "vkCreateSampler");
    const VkDescriptorSetLayoutBinding lb{1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, &smp};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl);
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set), "vkAllocateDescriptorSets");
    const VkDescriptorImageInfo ii{VK_NULL_HANDLE, tex.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = set, w.dstBinding = 1, w.descriptorCount = 1;
    w.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, w.pImageInfo = &ii;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
    VkShaderModule fs = MODULE(kSpv_wrap_frag);
    PipeDesc pd;
    pd.vs = G.tex_vs, pd.fs = fs, pd.layout = layout, pd.rp = rp, pd.color_input = false;
    VkPipeline p = make_pipeline(pd);
    const float pos[6] = {-1, -1, 3, -1, -1, 3};
    memcpy(G.vb.map, pos, sizeof(pos));
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 0);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
    bind_vb();
    vkCmdDraw(C.cmd, 3, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    const Rgba texels[4] = {{255, 0, 0, 255}, {0, 255, 0, 255}, {0, 0, 255, 255}, {255, 255, 255, 255}};
    const auto first = [](uint32_t i) { return i / 2 == 7 || i / 2 == 8; }; // texels -1 and 0
    for (uint32_t y = 0; y < H; ++y)
        for (uint32_t x = 0; x < W; ++x) expect_px(px, W, x, y, texels[(first(y) ? 0 : 2) + (first(x) ? 0 : 1)]);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyShaderModule(C.dev, fs, nullptr);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    vkDestroySampler(C.dev, smp, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
    free_image(tex);
}

// Layer views of a 4-layer image, an array view of a 2D image and an unnormalized sampler.
void test_image_views() {
    g_test = "image-views";
    Img arr;
    arr.fmt = kColorFmt, arr.w = arr.h = 2;
    VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    ci.imageType = VK_IMAGE_TYPE_2D, ci.format = kColorFmt, ci.extent = {2, 2, 1}, ci.mipLevels = 1, ci.arrayLayers = 4;
    ci.samples = VK_SAMPLE_COUNT_1_BIT, ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    if (!check_vk(vkCreateImage(C.dev, &ci, nullptr, &arr.img), "vkCreateImage 4 layers")) return;
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(C.dev, arr.img, &req);
    VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    mai.allocationSize = req.size, mai.memoryTypeIndex = mem_type(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    vkAllocateMemory(C.dev, &mai, nullptr, &arr.mem);
    vkBindImageMemory(C.dev, arr.img, arr.mem, 0);
    const float cols[4][4] = {{1, 0, 0, 1}, {0, 1, 0, 1}, {0, 0, 1, 1}, {1, 1, 0, 1}};
    VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    b.srcAccessMask = 0, b.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED, b.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = arr.img, b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 4};
    begin();
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);
    for (uint32_t l = 0; l < 4; ++l) {
        VkClearColorValue cv;
        memcpy(cv.float32, cols[l], sizeof(cv.float32));
        const VkImageSubresourceRange r{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, l, 1};
        vkCmdClearColorImage(C.cmd, arr.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &cv, 1, &r);
    }
    b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    b.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, b.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);
    submit();
    Img chk = make_checker();
    VkImageView views[3]{};
    VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    vi.format = kColorFmt;
    vi.image = arr.img, vi.viewType = VK_IMAGE_VIEW_TYPE_2D, vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 3, 1};
    check_vk(vkCreateImageView(C.dev, &vi, nullptr, &views[0]), "2D view of layer 3");
    vi.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY, vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 2, 2};
    check_vk(vkCreateImageView(C.dev, &vi, nullptr, &views[1]), "array view of layers 2-3");
    vi.image = chk.img, vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    check_vk(vkCreateImageView(C.dev, &vi, nullptr, &views[2]), "array view of a 2D image");
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sci.magFilter = sci.minFilter = VK_FILTER_NEAREST, sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    VkSampler smp[2]{};
    check_vk(vkCreateSampler(C.dev, &sci, nullptr, &smp[0]), "vkCreateSampler");
    sci.unnormalizedCoordinates = VK_TRUE;
    check_vk(vkCreateSampler(C.dev, &sci, nullptr, &smp[1]), "vkCreateSampler unnormalized");
    const VkDescriptorSetLayoutBinding lb{1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl);
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 4};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 4, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    const VkDescriptorSetLayout dsls[4] = {dsl, dsl, dsl, dsl};
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 4, sai.pSetLayouts = dsls;
    VkDescriptorSet sets[4]{};
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, sets), "vkAllocateDescriptorSets");
    const VkDescriptorImageInfo ii[4] = {{smp[0], views[0], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
                                         {smp[0], views[1], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
                                         {smp[0], views[2], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
                                         {smp[1], chk.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}};
    VkWriteDescriptorSet w[4]{};
    for (int i = 0; i < 4; ++i) {
        w[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, w[i].dstSet = sets[i], w[i].dstBinding = 1;
        w[i].descriptorCount = 1, w[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, w[i].pImageInfo = &ii[i];
    }
    vkUpdateDescriptorSets(C.dev, 4, w, 0, nullptr);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.tex_vs, pd.layout = layout, pd.rp = rp, pd.color_input = false;
    const VkShaderModule fs[4] = {G.tex_fs, G.arr_fs, G.arr_fs, G.unorm_fs};
    const char* names[4] = {"2D view of an array layer", "array view of two layers", "array view of a 2D image",
                            "unnormalized sampler"};
    const float pos[12] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
    for (int i = 0; i < 4; ++i) {
        pd.fs = fs[i];
        VkPipeline p = make_pipeline(pd);
        memcpy(G.vb.map, pos, sizeof(pos));
        begin();
        const VkClearValue cc = clear_color(0, 0, 0, 0);
        begin_pass(rp, fb, &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
        vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &sets[i], 0, nullptr);
        bind_vb();
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
        submit();
        Rgba px[W * H];
        readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        if (i < 2) {
            g_test = names[i];
            const float* c = cols[i ? 2 : 3];
            const Rgba want{static_cast<uint8_t>(c[0] * 255), static_cast<uint8_t>(c[1] * 255), static_cast<uint8_t>(c[2] * 255), 255};
            expect_px(px, W, 4, 4, want);
            expect_px(px, W, 28, 28, want);
        } else {
            check_quadrants(px, names[i]);
            // texel coordinate 0.78 stays in texel 0, normalized it would be texel 1
            if (i == 3) expect_px(px, W, 12, 4, {255, 0, 0, 255}), expect_px(px, W, 12, 28, {0, 0, 255, 255});
        }
        vkDestroyPipeline(C.dev, p, nullptr);
    }
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    for (VkSampler x : smp) vkDestroySampler(C.dev, x, nullptr);
    for (VkImageView v : views) vkDestroyImageView(C.dev, v, nullptr);
    free_image(chk);
    free_image(arr);
}

// Stripes squeezed 16:1 along their length: grey from the mipmaps, distinct with anisotropic filtering
void test_anisotropy() {
    g_test = "anisotropic-filter";
    const float most = C.props.limits.maxSamplerAnisotropy;
    if (!C.features.samplerAnisotropy) return void(check(most == 1.0f, "limit without the feature"));
    if (!check(most >= 16.0f, "limit of at least 16")) return; // required of implementations with the feature
    constexpr uint32_t kH = H * 16, kLevels = 10;
    Img tex;
    tex.fmt = kColorFmt, tex.w = W, tex.h = kH;
    VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    ci.imageType = VK_IMAGE_TYPE_2D, ci.format = kColorFmt, ci.extent = {W, kH, 1}, ci.mipLevels = kLevels, ci.arrayLayers = 1;
    ci.samples = VK_SAMPLE_COUNT_1_BIT, ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    if (!check_vk(vkCreateImage(C.dev, &ci, nullptr, &tex.img), "vkCreateImage with mipmaps")) return;
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(C.dev, tex.img, &req);
    VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    mai.allocationSize = req.size, mai.memoryTypeIndex = mem_type(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    vkAllocateMemory(C.dev, &mai, nullptr, &tex.mem);
    vkBindImageMemory(C.dev, tex.img, tex.mem, 0);
    VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    vi.image = tex.img, vi.viewType = VK_IMAGE_VIEW_TYPE_2D, vi.format = kColorFmt;
    vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, kLevels, 0, 1};
    check_vk(vkCreateImageView(C.dev, &vi, nullptr, &tex.view), "view with mipmaps");
    Buf st = make_buffer(W * kH * 4, VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
    for (uint32_t i = 0; i < W * kH; ++i) memset(static_cast<uint8_t*>(st.map) + i * 4, (i & 2) ? 255 : 0, 4);
    VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    b.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED, b.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = tex.img, b.subresourceRange = vi.subresourceRange;
    begin();
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);
    VkBufferImageCopy c{};
    c.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, c.imageExtent = {W, kH, 1};
    vkCmdCopyBufferToImage(C.cmd, st.buf, tex.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &c);
    const VkClearColorValue grey{{0.5f, 0.5f, 0.5f, 1.0f}};
    const VkImageSubresourceRange small{VK_IMAGE_ASPECT_COLOR_BIT, 1, kLevels - 1, 0, 1};
    vkCmdClearColorImage(C.cmd, tex.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &grey, 1, &small);
    b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    b.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, b.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);
    submit();
    free_buffer(st);

    const VkDescriptorSetLayoutBinding lb{1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl);
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set), "vkAllocateDescriptorSets");
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.tex_vs, pd.fs = G.tex_fs, pd.layout = layout, pd.rp = rp, pd.color_input = false;
    VkPipeline p = make_pipeline(pd);
    const float pos[12] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
    int spread[2]{};
    for (int k = 0; k < 2; ++k) {
        VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
        sci.magFilter = sci.minFilter = VK_FILTER_LINEAR, sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
        sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        sci.maxLod = VK_LOD_CLAMP_NONE, sci.anisotropyEnable = k ? VK_TRUE : VK_FALSE, sci.maxAnisotropy = most;
        VkSampler smp = VK_NULL_HANDLE;
        check_vk(vkCreateSampler(C.dev, &sci, nullptr, &smp), "vkCreateSampler");
        const VkDescriptorImageInfo ii{smp, tex.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        w.dstSet = set, w.dstBinding = 1, w.descriptorCount = 1;
        w.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, w.pImageInfo = &ii;
        vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
        memcpy(G.vb.map, pos, sizeof(pos));
        begin();
        const VkClearValue cc = clear_color(0, 0, 0, 0);
        begin_pass(rp, fb, &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
        vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
        bind_vb();
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
        submit();
        Rgba px[W * H];
        readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        int lo = 255, hi = 0;
        for (uint32_t x = 0; x < W; ++x) {
            const int v = px[H / 2 * W + x].r;
            lo = v < lo ? v : lo, hi = v > hi ? v : hi;
        }
        spread[k] = hi - lo;
        vkDestroySampler(C.dev, smp, nullptr);
    }
    if (!check(spread[0] < 16 && spread[1] > 160, "stripes")) printf("  contrast %d without, %d with the filter\n", spread[0], spread[1]);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    free_image(tex);
}

// 1x1 texture of `fmt` holding `bytes`, ready for sampling (or as a storage image in the general layout).
Img make_texel(VkFormat fmt, const void* bytes, uint32_t n, VkImageCreateFlags flags = 0, bool storage = false) {
    const VkImageUsageFlags use = storage ? VK_IMAGE_USAGE_STORAGE_BIT : VK_IMAGE_USAGE_SAMPLED_BIT;
    Img t = make_image(fmt, 1, 1, use | VK_IMAGE_USAGE_TRANSFER_DST_BIT, VK_IMAGE_TILING_OPTIMAL, flags);
    Buf st = make_buffer(16, VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
    memcpy(st.map, bytes, n);
    begin();
    barrier(t, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    VkBufferImageCopy r{};
    r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, r.imageExtent = {1, 1, 1};
    vkCmdCopyBufferToImage(C.cmd, st.buf, t.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &r);
    barrier(t, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, storage ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    submit();
    free_buffer(st);
    return t;
}

bool format_has(VkFormat f, VkFormatFeatureFlags want) {
    VkFormatProperties fp;
    vkGetPhysicalDeviceFormatProperties(C.phys, f, &fp);
    return (fp.optimalTilingFeatures & want) == want;
}

// Views t in another format of the same texel size (the image has the mutable format flag)
void review(Img& t, VkFormat fmt) {
    vkDestroyImageView(C.dev, t.view, nullptr);
    VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    vi.image = t.img, vi.viewType = VK_IMAGE_VIEW_TYPE_2D, vi.format = fmt;
    vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    check_vk(vkCreateImageView(C.dev, &vi, nullptr, &t.view), "view of another format");
}

// Integer, snorm and sRGB formats: sampling, rendering and clears.
void test_formats() {
    g_test = "formats";
    const VkFormatFeatureFlags kSample = VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT, kRender = VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT;
    const VkFormat need[4] = {VK_FORMAT_R32_UINT, VK_FORMAT_R8G8B8A8_SNORM, VK_FORMAT_R8G8B8A8_SRGB, VK_FORMAT_R8G8B8A8_UINT};
    check(format_has(VK_FORMAT_E5B9G9R9_UFLOAT_PACK32, kSample | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT) &&
              format_has(VK_FORMAT_B10G11R11_UFLOAT_PACK32, kSample | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT),
          "mandatory packed float sampling");
    for (VkFormat f : need)
        if (!check(format_has(f, kSample | kRender | VK_FORMAT_FEATURE_TRANSFER_DST_BIT), "mandatory format features")) return;
    const VkFormatFeatureFlags kFilter = kSample | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
    if (!check(format_has(VK_FORMAT_B10G11R11_UFLOAT_PACK32, kFilter) && format_has(VK_FORMAT_E5B9G9R9_UFLOAT_PACK32, kFilter) &&
                   format_has(VK_FORMAT_A2B10G10R10_UINT_PACK32, kSample | kRender),
               "mandatory packed format features"))
        return;
    const VkFormat abgr[5][2] = {{VK_FORMAT_A8B8G8R8_UNORM_PACK32, VK_FORMAT_R8G8B8A8_UNORM},
                                 {VK_FORMAT_A8B8G8R8_SNORM_PACK32, VK_FORMAT_R8G8B8A8_SNORM},
                                 {VK_FORMAT_A8B8G8R8_UINT_PACK32, VK_FORMAT_R8G8B8A8_UINT},
                                 {VK_FORMAT_A8B8G8R8_SINT_PACK32, VK_FORMAT_R8G8B8A8_SINT},
                                 {VK_FORMAT_A8B8G8R8_SRGB_PACK32, VK_FORMAT_R8G8B8A8_SRGB}};
    for (const auto& f : abgr) {
        VkFormatProperties a, b;
        vkGetPhysicalDeviceFormatProperties(C.phys, f[0], &a);
        vkGetPhysicalDeviceFormatProperties(C.phys, f[1], &b);
        check(a.optimalTilingFeatures == b.optimalTilingFeatures && a.optimalTilingFeatures, "A8B8G8R8 packed formats as R8G8B8A8");
    }
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sci.magFilter = sci.minFilter = VK_FILTER_NEAREST, sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    VkSampler smp = VK_NULL_HANDLE;
    vkCreateSampler(C.dev, &sci, nullptr, &smp);
    const VkDescriptorSetLayoutBinding lb{1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, &smp};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl);
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 10};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 10, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);

    const uint32_t u32 = 0xfffffff0u;
    const uint8_t sn[4] = {0x7f, 0x81, 0x40, 0x80}, sr[4] = {188, 188, 188, 255};
    // 1, 0.5 and 0.25 in both packed float formats
    const uint32_t r11 = 15u << 6 | (14u << 6) << 11 | (13u << 5) << 22, e5 = 16u << 27 | 256u | 128u << 9 | 64u << 18;
    Img tex[6] = {make_texel(VK_FORMAT_R32_UINT, &u32, 4), make_texel(VK_FORMAT_R8G8B8A8_SNORM, sn, 4),
                  make_texel(VK_FORMAT_R8G8B8A8_SRGB, sr, 4),
                  make_texel(VK_FORMAT_R8G8B8A8_UNORM, sr, 4, VK_IMAGE_CREATE_MUTABLE_FORMAT_BIT),
                  make_texel(VK_FORMAT_B10G11R11_UFLOAT_PACK32, &r11, 4), make_texel(VK_FORMAT_E5B9G9R9_UFLOAT_PACK32, &e5, 4)};
    review(tex[3], VK_FORMAT_R8G8B8A8_SRGB);
    // pass: texture, fragment shader, target format, clear value
    struct Pass {
        int tex;
        VkShaderModule fs;
        VkFormat rt;
        VkClearValue clear;
        const char* what;
        VkFormat view = VK_FORMAT_UNDEFINED; // of the target, when not its own
    };
    Pass passes[9]{};
    passes[0] = {0, G.uint_fs, VK_FORMAT_R32_UINT, {}, "R32_UINT sample, render and clear"};
    passes[0].clear.color.uint32[0] = 0x7f800001u; // a signalling NaN pattern stays exact
    passes[1] = {1, G.tex_fs, kColorFmt, clear_color(0, 0, 0, 0), "R8G8B8A8_SNORM sampling"};
    passes[2] = {2, G.tex_fs, kColorFmt, clear_color(0, 0, 0, 0), "R8G8B8A8_SRGB sampling"};
    passes[3] = {2, G.tex_fs, VK_FORMAT_R8G8B8A8_SRGB, clear_color(0, 0, 0, 0), "R8G8B8A8_SRGB render target"};
    passes[4] = {3, G.tex_fs, kColorFmt, clear_color(0, 0, 0, 0), "sRGB view of an unorm image"};
    passes[5] = {2, G.tex_fs, VK_FORMAT_R8G8B8A8_UNORM, clear_color(0.5f, 0.5f, 0.5f, 1), "sRGB view of an unorm target", VK_FORMAT_R8G8B8A8_SRGB};
    passes[6] = {4, G.tex_fs, kColorFmt, clear_color(0, 0, 0, 0), "B10G11R11 sampling"};
    passes[7] = {5, G.tex_fs, kColorFmt, clear_color(0, 0, 0, 0), "E5B9G9R9 sampling"};
    passes[8] = {5, G.tex_fs, VK_FORMAT_B10G11R11_UFLOAT_PACK32, clear_color(4, -1, 0.25f, 1), "B10G11R11 render target"};
    // left half covered by the draw, right half keeps the clear
    const float pos[12] = {-1, -1, 0, -1, 0, 1, -1, -1, 0, 1, -1, 1};
    for (const Pass& p : passes) {
        g_test = p.what;
        VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
        VkDescriptorSet set = VK_NULL_HANDLE;
        vkAllocateDescriptorSets(C.dev, &sai, &set);
        const VkDescriptorImageInfo ii{VK_NULL_HANDLE, tex[p.tex].view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        w.dstSet = set, w.dstBinding = 1, w.descriptorCount = 1, w.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        w.pImageInfo = &ii;
        vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
        const bool viewed = p.view != VK_FORMAT_UNDEFINED;
        Img rt = make_image(p.rt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT, VK_IMAGE_TILING_OPTIMAL,
                            viewed ? VK_IMAGE_CREATE_MUTABLE_FORMAT_BIT : 0);
        if (viewed) review(rt, p.view);
        VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED, VK_ATTACHMENT_LOAD_OP_CLEAR, viewed ? p.view : p.rt);
        VkFramebuffer fb = make_fb(rp, &rt.view, 1);
        PipeDesc pd;
        pd.vs = G.tex_vs, pd.fs = p.fs, pd.layout = layout, pd.rp = rp, pd.color_input = false;
        VkPipeline pipe = make_pipeline(pd);
        memcpy(G.vb.map, pos, sizeof(pos));
        begin();
        begin_pass(rp, fb, &p.clear, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
        vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
        bind_vb();
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
        submit();
        Rgba px[W * H];
        readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        if (p.rt == VK_FORMAT_R32_UINT) {
            uint32_t a, b;
            memcpy(&a, &px[4 * W + 4], 4), memcpy(&b, &px[4 * W + 28], 4);
            char msg[96];
            snprintf(msg, sizeof(msg), "drawn %08x expected fffffff1, cleared %08x expected 7f800001", a, b);
            check(a == 0xfffffff1u && b == 0x7f800001u, msg);
        } else if (p.rt == VK_FORMAT_B10G11R11_UFLOAT_PACK32) {
            uint32_t a, b;
            memcpy(&a, &px[4 * W + 4], 4), memcpy(&b, &px[4 * W + 28], 4);
            const uint32_t clr = 17u << 6 | (13u << 5) << 22;
            char msg[96];
            snprintf(msg, sizeof(msg), "drawn %08x expected %08x, cleared %08x expected %08x", a, r11, b, clr);
            check(a == r11 && b == clr, msg);
        } else if (p.tex >= 4) {
            expect_px(px, W, 4, 4, {255, 128, 64, 255}, 1);
        } else if (p.tex == 1) {
            expect_px(px, W, 4, 4, {255, 0, 128, 0});
        } else if (p.rt == kColorFmt && !viewed) {
            expect_px(px, W, 4, 4, {128, 128, 128, 255}, 1); // sRGB 188 decodes to 0.503
        } else {
            expect_px(px, W, 4, 4, {188, 188, 188, 255}, 1); // and encodes back
            if (viewed) expect_px(px, W, 28, 4, {188, 188, 188, 255}, 1);
        }
        vkDestroyPipeline(C.dev, pipe, nullptr);
        vkDestroyFramebuffer(C.dev, fb, nullptr);
        vkDestroyRenderPass(C.dev, rp, nullptr);
        free_image(rt);
    }
    // integer image clears keep their values
    g_test = "R8G8B8A8_UINT image clear";
    Img ui = make_image(VK_FORMAT_R8G8B8A8_UINT, W, H, VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkClearColorValue cv{};
    cv.uint32[0] = 1, cv.uint32[1] = 2, cv.uint32[2] = 3, cv.uint32[3] = 250;
    const VkImageSubresourceRange r{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    begin();
    barrier(ui, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    vkCmdClearColorImage(C.cmd, ui.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &cv, 1, &r);
    submit();
    Rgba px[W * H];
    readback(ui, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, px);
    expect_px(px, W, 9, 7, {1, 2, 3, 250}, 0);
    free_image(ui);
    g_test = "A2B10G10R10_UINT image clear";
    Img u10 = make_image(VK_FORMAT_A2B10G10R10_UINT_PACK32, W, H, VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    cv.uint32[0] = 1000, cv.uint32[1] = 2, cv.uint32[2] = 513, cv.uint32[3] = 3;
    begin();
    barrier(u10, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    vkCmdClearColorImage(C.cmd, u10.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &cv, 1, &r);
    submit();
    readback(u10, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, px);
    uint32_t word;
    memcpy(&word, &px[7 * W + 9], 4);
    check(word == (1000u | 2u << 10 | 513u << 20 | 3u << 30), "packed 10/10/10/2 integer words");
    free_image(u10);
    g_test = "E5B9G9R9 image clear";
    ui = make_image(VK_FORMAT_E5B9G9R9_UFLOAT_PACK32, W, H, VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    cv.float32[0] = 1, cv.float32[1] = 0.5f, cv.float32[2] = 0.25f, cv.float32[3] = 1;
    begin();
    barrier(ui, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    vkCmdClearColorImage(C.cmd, ui.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &cv, 1, &r);
    submit();
    readback(ui, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, px);
    uint32_t e;
    memcpy(&e, &px[7 * W + 9], 4);
    char msg[64];
    snprintf(msg, sizeof(msg), "cleared %08x expected %08x", e, e5);
    check(e == e5, msg);
    free_image(ui);
    for (Img& t : tex) free_image(t);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    vkDestroySampler(C.dev, smp, nullptr);
}

// Half float bits, with one zero
uint16_t half(uint16_t h) { return h & 0x7fff ? h : 0; }

// Block formats: 8 x 8 blocks of pseudo-random bits in all modes, a texel per pixel, and back through a buffer
void test_bc_formats() {
    const VkFormatFeatureFlags kNeed = VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
    g_test = "bc-formats";
    if (C.features.textureCompressionBC)
        for (uint32_t f = VK_FORMAT_BC1_RGB_UNORM_BLOCK; f <= VK_FORMAT_BC7_SRGB_BLOCK; ++f)
            check(format_has(static_cast<VkFormat>(f), kNeed), "block format features");
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    VkSampler smp = VK_NULL_HANDLE;
    vkCreateSampler(C.dev, &sci, nullptr, &smp);
    const VkDescriptorSetLayoutBinding lb{1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, &smp};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl);
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    vkAllocateDescriptorSets(C.dev, &sai, &set);
    struct Case {
        VkFormat fmt, rt;
        const char* name;
    };
    const Case cases[4] = {{VK_FORMAT_BC6H_UFLOAT_BLOCK, VK_FORMAT_R16G16B16A16_SFLOAT, "BC6H_UFLOAT"},
                           {VK_FORMAT_BC6H_SFLOAT_BLOCK, VK_FORMAT_R16G16B16A16_SFLOAT, "BC6H_SFLOAT"},
                           {VK_FORMAT_BC7_UNORM_BLOCK, VK_FORMAT_R8G8B8A8_UNORM, "BC7_UNORM"},
                           {VK_FORMAT_BC7_SRGB_BLOCK, VK_FORMAT_R8G8B8A8_SRGB, "BC7_SRGB"}};
    const float pos[12] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
    for (const Case& k : cases) {
        if (!format_has(k.fmt, kNeed)) continue;
        g_test = k.name;
        const bool bc6 = k.rt == VK_FORMAT_R16G16B16A16_SFLOAT, sgned = k.fmt == VK_FORMAT_BC6H_SFLOAT_BLOCK;
        const uint32_t px_bytes = bc6 ? 8 : 4, bytes = W / 4 * (H / 4) * 16;
        uint8_t block[W / 4 * (H / 4)][16];
        uint32_t seed = 1;
        for (uint32_t b = 0; b < sizeof(block) / 16; ++b) {
            for (uint8_t& v : block[b]) seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5, v = static_cast<uint8_t>(seed >> 8);
            // two or five bits select the mode of BC6H, the lowest bit set that of BC7
            if (bc6) block[b][0] = static_cast<uint8_t>((block[b][0] & 0xe0) | gpu::bptc::kModes6[b % 14].id);
            else block[b][0] = static_cast<uint8_t>((block[b][0] << 1 | 1) << b % 8);
        }
        Img tex = make_image(k.fmt, W, H, VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
        Img rt = make_image(k.rt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
        Buf up = make_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT), back = make_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
        Buf out = make_buffer(W * H * px_bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
        memcpy(up.map, block, bytes), memset(back.map, 0, bytes);
        VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED, VK_ATTACHMENT_LOAD_OP_CLEAR, k.rt);
        VkFramebuffer fb = make_fb(rp, &rt.view, 1);
        PipeDesc pd;
        pd.vs = G.tex_vs, pd.fs = G.tex_fs, pd.layout = layout, pd.rp = rp, pd.color_input = false;
        VkPipeline pipe = make_pipeline(pd);
        const VkDescriptorImageInfo ii{VK_NULL_HANDLE, tex.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        w.dstSet = set, w.dstBinding = 1, w.descriptorCount = 1, w.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        w.pImageInfo = &ii;
        vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
        memcpy(G.vb.map, pos, sizeof(pos));
        VkBufferImageCopy r{};
        r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, r.imageExtent = {W, H, 1};
        const VkClearValue cc = clear_color(0, 0, 0, 0);
        begin();
        barrier(tex, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
        vkCmdCopyBufferToImage(C.cmd, up.buf, tex.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &r);
        barrier(tex, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
        vkCmdCopyImageToBuffer(C.cmd, tex.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, back.buf, 1, &r);
        barrier(tex, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        begin_pass(rp, fb, &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
        vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
        bind_vb();
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
        vkCmdCopyImageToBuffer(C.cmd, rt.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, out.buf, 1, &r);
        submit();
        check(!memcmp(back.map, block, bytes), "blocks read back");
        for (uint32_t b = 0; b < sizeof(block) / 16; ++b) {
            bool ok = true;
            char msg[160] = "";
            for (uint32_t i = 0; i < 16 && ok; ++i) {
                const uint8_t* p = out.map + ((b / (W / 4) * 4 + i / 4) * W + b % (W / 4) * 4 + i % 4) * px_bytes;
                if (bc6) {
                    uint16_t have[4], want[3];
                    memcpy(have, p, 8), gpu::bptc::decode6(block[b], i, sgned, want);
                    ok = half(have[0]) == half(want[0]) && half(have[1]) == half(want[1]) && half(have[2]) == half(want[2]) && have[3] == 0x3c00;
                    snprintf(msg, sizeof(msg), "mode %u block %u texel %u: %04x %04x %04x %04x, expected %04x %04x %04x 3c00", b % 14, b, i,
                             have[0], have[1], have[2], have[3], want[0], want[1], want[2]);
                } else {
                    uint8_t want[4];
                    gpu::bptc::decode7(block[b], i, want);
                    for (int c = 0; c < 4; ++c) ok = ok && near(p[c], want[c], k.rt == VK_FORMAT_R8G8B8A8_SRGB && c < 3 ? 1 : 0);
                    snprintf(msg, sizeof(msg), "mode %u block %u texel %u: %02x %02x %02x %02x, expected %02x %02x %02x %02x", b % 8, b, i,
                             p[0], p[1], p[2], p[3], want[0], want[1], want[2], want[3]);
                }
            }
            check(ok, msg);
        }
        vkDestroyPipeline(C.dev, pipe, nullptr);
        vkDestroyFramebuffer(C.dev, fb, nullptr);
        vkDestroyRenderPass(C.dev, rp, nullptr);
        free_buffer(up), free_buffer(back), free_buffer(out);
        free_image(tex), free_image(rt);
    }
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    vkDestroySampler(C.dev, smp, nullptr);
}

void test_blit() {
    g_test = "blit";
    Img tex = make_checker();
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    begin();
    barrier(tex, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
    barrier(rt, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    VkImageBlit b{};
    b.srcSubresource = b.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    b.srcOffsets[1] = {2, 2, 1}, b.dstOffsets[1] = {static_cast<int32_t>(W), static_cast<int32_t>(H), 1};
    vkCmdBlitImage(C.cmd, tex.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, rt.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &b,
                   VK_FILTER_NEAREST);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, px);
    check_quadrants(px, "blit-nearest");
    // mirrored linear blit: the left column of the destination takes the right texels
    begin();
    barrier(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    b.dstOffsets[0] = {static_cast<int32_t>(W), 0, 0}, b.dstOffsets[1] = {0, static_cast<int32_t>(H), 1};
    vkCmdBlitImage(C.cmd, tex.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, rt.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &b,
                   VK_FILTER_LINEAR);
    submit();
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, px);
    g_test = "blit-mirror-linear";
    expect_px(px, W, 0, 0, {0, 255, 0, 255});
    expect_px(px, W, 31, 31, {0, 0, 255, 255});
    expect_px(px, W, 16, 0, {128, 128, 0, 255}, 12);
    free_image(rt);
    free_image(tex);
}

void test_clear_attachments() {
    g_test = "clear-attachments";
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    begin();
    const VkClearValue cc = clear_color(0, 0, 1, 1);
    begin_pass(rp, fb, &cc, 1);
    VkClearAttachment ca{VK_IMAGE_ASPECT_COLOR_BIT, 0, clear_color(1, 1, 0, 1)};
    const VkClearRect r{{{4, 4}, {8, 8}}, 0, 1};
    vkCmdClearAttachments(C.cmd, 1, &ca, 1, &r);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 4, {255, 255, 0, 255});
    expect_px(px, W, 11, 11, {255, 255, 0, 255});
    expect_px(px, W, 12, 11, {0, 0, 255, 255});
    expect_px(px, W, 3, 4, {0, 0, 255, 255});
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

void test_indirect_indexed() {
    g_test = "indirect-indexed";
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp;
    VkPipeline p = make_pipeline(pd);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 0, 0, 1, 0, 0);    // top left red
    quad(v + 6, 0, -1, 1, 0, 0, 1, 0); // top right green
    quad(v + 12, -1, 0, 0, 1, 1, 0, 1); // bottom left magenta (indexed)
    Buf ib = make_buffer(64, VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    const uint16_t idx[6] = {0, 1, 2, 3, 4, 5};
    memcpy(ib.map, idx, sizeof(idx));
    Buf ind = make_buffer(256, VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    const VkDrawIndirectCommand d[2] = {{6, 1, 0, 0}, {6, 1, 6, 0}};
    memcpy(ind.map, d, sizeof(d));
    const VkDrawIndexedIndirectCommand di{6, 1, 0, 12, 0};
    memcpy(ind.map + 64, &di, sizeof(di));
    begin();
    // the GPU writes the second indirect command before the draw reads it
    const VkDrawIndirectCommand late{6, 1, 6, 0};
    vkCmdUpdateBuffer(C.cmd, ind.buf, 16, sizeof(late), &late);
    VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER, nullptr, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_INDIRECT_COMMAND_READ_BIT};
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdDrawIndirect(C.cmd, ind.buf, 0, C.features.multiDrawIndirect ? 2 : 1, sizeof(VkDrawIndirectCommand));
    if (!C.features.multiDrawIndirect) vkCmdDrawIndirect(C.cmd, ind.buf, 16, 1, sizeof(VkDrawIndirectCommand));
    vkCmdBindIndexBuffer(C.cmd, ib.buf, 0, VK_INDEX_TYPE_UINT16);
    vkCmdDrawIndexedIndirect(C.cmd, ind.buf, 64, 1, sizeof(VkDrawIndexedIndirectCommand));
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 4, {255, 0, 0, 255});
    expect_px(px, W, 28, 4, {0, 255, 0, 255});
    expect_px(px, W, 4, 28, {255, 0, 255, 255});
    expect_px(px, W, 28, 28, {0, 0, 0, 255});
    free_buffer(ind);
    free_buffer(ib);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

void test_subpasses_mrt() {
    g_test = "subpasses-mrt";
    Img rt[2] = {make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT),
                 make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT)};
    VkAttachmentDescription att[2]{};
    for (auto& a : att) {
        a.format = kColorFmt, a.samples = VK_SAMPLE_COUNT_1_BIT, a.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        a.storeOp = VK_ATTACHMENT_STORE_OP_STORE, a.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        a.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE, a.finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    }
    // subpass 0 draws into attachment 0; subpass 1 into both (MRT), attachment 1 cleared at its first use
    const VkAttachmentReference r0{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const VkAttachmentReference r01[2] = {{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}, {1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}};
    VkSubpassDescription sp[2]{};
    sp[0].pipelineBindPoint = sp[1].pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    sp[0].colorAttachmentCount = 1, sp[0].pColorAttachments = &r0;
    sp[1].colorAttachmentCount = 2, sp[1].pColorAttachments = r01;
    const VkSubpassDependency dep{0, 1, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                                  VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_DEPENDENCY_BY_REGION_BIT};
    VkRenderPassCreateInfo ci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    ci.attachmentCount = 2, ci.pAttachments = att, ci.subpassCount = 2, ci.pSubpasses = sp, ci.dependencyCount = 1;
    ci.pDependencies = &dep;
    VkRenderPass rp = VK_NULL_HANDLE;
    check_vk(vkCreateRenderPass(C.dev, &ci, nullptr, &rp), "vkCreateRenderPass (2 subpasses)");
    VkExtent2D gran{};
    vkGetRenderAreaGranularity(C.dev, rp, &gran);
    check(gran.width >= 1 && gran.height >= 1, "render area granularity");
    const VkImageView views[2] = {rt[0].view, rt[1].view};
    VkFramebuffer fb = make_fb(rp, views, 2);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp;
    VkPipeline p0 = make_pipeline(pd);
    pd.fs = G.mrt_fs, pd.subpass = 1, pd.targets = 2;
    VkPipeline p1 = make_pipeline(pd);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 0, 1, 1, 0, 0);          // subpass 0: left red into attachment 0
    quad(v + 6, 0, 0, 1, 1, 0.25f, 0.5f, 1); // subpass 1: bottom right into both
    begin();
    const VkClearValue cc[2] = {clear_color(0, 0, 0, 1), clear_color(0, 1, 0, 1)};
    begin_pass(rp, fb, cc, 2);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p0);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdNextSubpass(C.cmd, VK_SUBPASS_CONTENTS_INLINE);
    const VkRect2D sc{{0, 0}, {W, H}};
    vkCmdSetScissor(C.cmd, 0, 1, &sc);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p1);
    push(0, 0, 0, kWhite);
    vkCmdDraw(C.cmd, 6, 1, 6, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt[0], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 4, {255, 0, 0, 255});
    expect_px(px, W, 28, 4, {0, 0, 0, 255});
    expect_px(px, W, 28, 28, {64, 128, 255, 255});
    readback(rt[1], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 4, {0, 255, 0, 255});
    expect_px(px, W, 28, 28, {191, 127, 0, 0});
    vkDestroyPipeline(C.dev, p0, nullptr);
    vkDestroyPipeline(C.dev, p1, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt[0]);
    free_image(rt[1]);
}

void test_secondary() {
    g_test = "secondary-command-buffers";
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp;
    VkPipeline p = make_pipeline(pd);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 1, 0, 1, 0.5f, 0);
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = C.pool, ai.level = VK_COMMAND_BUFFER_LEVEL_SECONDARY, ai.commandBufferCount = 1;
    VkCommandBuffer sec = VK_NULL_HANDLE;
    check_vk(vkAllocateCommandBuffers(C.dev, &ai, &sec), "allocate secondary");
    VkCommandBufferInheritanceInfo inh{VK_STRUCTURE_TYPE_COMMAND_BUFFER_INHERITANCE_INFO};
    inh.renderPass = rp, inh.subpass = 0, inh.framebuffer = fb;
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_RENDER_PASS_CONTINUE_BIT, bi.pInheritanceInfo = &inh;
    vkBeginCommandBuffer(sec, &bi);
    const VkRect2D sc{{0, 0}, {W, H}};
    vkCmdSetScissor(sec, 0, 1, &sc);
    vkCmdBindPipeline(sec, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    const VkDeviceSize off = 0;
    vkCmdBindVertexBuffers(sec, 0, 1, &G.vb.buf, &off);
    PushBlock pb{0, 0, 0, 0, {1, 1, 1, 1}};
    vkCmdPushConstants(sec, G.push_layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pb), &pb);
    vkCmdDraw(sec, 6, 1, 0, 0);
    check_vk(vkEndCommandBuffer(sec), "end secondary");
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(rp, fb, &cc, 1, VK_SUBPASS_CONTENTS_SECONDARY_COMMAND_BUFFERS);
    vkCmdExecuteCommands(C.cmd, 1, &sec);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 16, 4, {255, 128, 0, 255});
    expect_px(px, W, 16, 28, {0, 0, 0, 255});
    vkFreeCommandBuffers(C.dev, C.pool, 1, &sec);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

void test_blend_constants_spec() {
    g_test = "blend-constants";
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp;
    pd.blend = true, pd.src = VK_BLEND_FACTOR_CONSTANT_COLOR, pd.dst = VK_BLEND_FACTOR_ZERO, pd.dynamic_blend = true;
    VkPipeline pb = make_pipeline(pd);
    // specialization constants: red 1.0 and green 128 / 255
    const VkSpecializationMapEntry me[2] = {{0, 0, 4}, {1, 4, 4}};
    struct {
        float red;
        int32_t green;
    } sd{1.0f, 128};
    const VkSpecializationInfo si{2, me, sizeof(sd), &sd};
    PipeDesc ps;
    ps.vs = G.color_vs, ps.fs = G.spec_fs, ps.layout = G.push_layout, ps.rp = rp, ps.fs_spec = &si;
    VkPipeline pspec = make_pipeline(ps);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 0, 1, 1, 1, 1);
    quad(v + 6, 0, -1, 1, 1, 0, 0, 0);
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pb);
    const float k[4] = {0.25f, 0.5f, 0.75f, 1.0f};
    vkCmdSetBlendConstants(C.cmd, k);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pspec);
    vkCmdDraw(C.cmd, 6, 1, 6, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 16, {64, 128, 191, 255});
    g_test = "specialization-constants";
    expect_px(px, W, 28, 16, {255, 128, 0, 255});
    vkDestroyPipeline(C.dev, pb, nullptr);
    vkDestroyPipeline(C.dev, pspec, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

// A uniform texel buffer of 65536 elements (the 1.0 minimum) sampled beyond a 1D texture's width
void test_texel_buffer() {
    g_test = "uniform-texel-buffer";
    constexpr uint32_t kElems = 65536;
    check(C.props.limits.maxTexelBufferElements >= kElems, "maxTexelBufferElements >= 65536");
    if (C.props.limits.maxTexelBufferElements < kElems) return;
    Buf b = make_buffer(kElems * 4, VK_BUFFER_USAGE_UNIFORM_TEXEL_BUFFER_BIT);
    Rgba* tx = reinterpret_cast<Rgba*>(b.map);
    for (uint32_t i = 0; i < kElems; ++i) tx[i] = {static_cast<uint8_t>(i), static_cast<uint8_t>(i >> 8), 7, 255};
    VkBufferViewCreateInfo vci{VK_STRUCTURE_TYPE_BUFFER_VIEW_CREATE_INFO};
    vci.buffer = b.buf, vci.format = kColorFmt, vci.range = VK_WHOLE_SIZE;
    VkBufferView view = VK_NULL_HANDLE;
    check_vk(vkCreateBufferView(C.dev, &vci, nullptr, &view), "vkCreateBufferView");
    const VkDescriptorSetLayoutBinding lb{0, VK_DESCRIPTOR_TYPE_UNIFORM_TEXEL_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl);
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_UNIFORM_TEXEL_BUFFER, 1};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    vkAllocateDescriptorSets(C.dev, &sai, &set);
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = set, w.dstBinding = 0, w.descriptorCount = 1, w.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_TEXEL_BUFFER;
    w.pTexelBufferView = &view;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.tex_vs, pd.fs = G.texbuf_fs, pd.layout = layout, pd.rp = rp, pd.color_input = false;
    VkPipeline pipe = make_pipeline(pd);
    const float pos[12] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
    memcpy(G.vb.map, pos, sizeof(pos));
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 0);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
    bind_vb();
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 16, {2, 0, 7, 255}, 0);
    expect_px(px, W, 28, 16, {65000 & 255, 65000 >> 8, 7, 255}, 0);
    vkDestroyPipeline(C.dev, pipe, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    vkDestroyBufferView(C.dev, view, nullptr);
    free_buffer(b);
}

// 16 vec4 varyings from the vertex to the fragment stage; runs only when the device reports 64 components
void test_varyings() {
    g_test = "64-varying-components";
    const VkPhysicalDeviceLimits& l = C.props.limits;
    if (l.maxVertexOutputComponents < 64 || l.maxFragmentInputComponents < 64) {
        printf("[vksuite] skip %s: %u vertex output, %u fragment input components\n", g_test, l.maxVertexOutputComponents,
               l.maxFragmentInputComponents);
        return;
    }
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.vary_vs, pd.fs = G.vary_fs, pd.layout = G.push_layout, pd.rp = rp, pd.color_input = false;
    VkPipeline pipe = make_pipeline(pd);
    const float pos[12] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
    memcpy(G.vb.map, pos, sizeof(pos));
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 0);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
    bind_vb();
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 4, {0, 255, 0, 255});
    expect_px(px, W, 28, 28, {0, 255, 0, 255});
    vkDestroyPipeline(C.dev, pipe, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

void test_linear_image() {
    g_test = "linear-image";
    VkImageFormatProperties ifp;
    if (vkGetPhysicalDeviceImageFormatProperties(C.phys, kColorFmt, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_LINEAR,
                                                 VK_IMAGE_USAGE_TRANSFER_DST_BIT, 0, &ifp) != VK_SUCCESS) {
        check(false, "linear R8G8B8A8 transfer destination");
        return;
    }
    Img lin = make_image(kColorFmt, 16, 8, VK_IMAGE_USAGE_TRANSFER_DST_BIT, VK_IMAGE_TILING_LINEAR);
    VkSubresourceLayout lay{};
    const VkImageSubresource sub{VK_IMAGE_ASPECT_COLOR_BIT, 0, 0};
    vkGetImageSubresourceLayout(C.dev, lin.img, &sub, &lay);
    check(lay.rowPitch >= 16 * 4 && lay.size >= lay.rowPitch * 8, "subresource layout");
    Img src = make_checker();
    begin();
    barrier(src, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
    barrier(lin, VK_IMAGE_LAYOUT_PREINITIALIZED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    VkImageCopy ic{};
    ic.srcSubresource = ic.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    ic.dstOffset = {5, 3, 0}, ic.extent = {2, 2, 1};
    vkCmdCopyImage(C.cmd, src.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, lin.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &ic);
    barrier(lin, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL);
    submit();
    uint8_t* p = nullptr;
    vkMapMemory(C.dev, lin.mem, 0, VK_WHOLE_SIZE, 0, reinterpret_cast<void**>(&p));
    Rgba t;
    memcpy(&t, p + lay.offset + 4 * lay.rowPitch + 6 * 4, 4);
    check(t.r == 255 && t.g == 255 && t.b == 255, "linear texel after copy");
    memcpy(&t, p + lay.offset + 3 * lay.rowPitch + 5 * 4, 4);
    check(t.r == 255 && t.g == 0 && t.b == 0, "linear texel origin");
    vkUnmapMemory(C.dev, lin.mem);
    // clear of a linear image, then a copy into part of it
    begin();
    barrier(lin, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    const VkClearColorValue cv{{0.0f, 0.0f, 1.0f, 1.0f}};
    const VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    vkCmdClearColorImage(C.cmd, lin.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &cv, 1, &all);
    vkCmdCopyImage(C.cmd, src.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, lin.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &ic);
    barrier(lin, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL);
    submit();
    vkMapMemory(C.dev, lin.mem, 0, VK_WHOLE_SIZE, 0, reinterpret_cast<void**>(&p));
    memcpy(&t, p + lay.offset + 7 * lay.rowPitch + 15 * 4, 4);
    check(t.r == 0 && t.g == 0 && t.b == 255 && t.a == 255, "linear clear, last texel");
    memcpy(&t, p + lay.offset, 4);
    check(t.r == 0 && t.g == 0 && t.b == 255, "linear clear, first texel");
    memcpy(&t, p + lay.offset + 3 * lay.rowPitch + 5 * 4, 4);
    check(t.r == 255 && t.g == 0 && t.b == 0, "copy after a linear clear");
    vkUnmapMemory(C.dev, lin.mem);
    free_image(src);
    free_image(lin);
}

void test_sync() {
    g_test = "fences-events-semaphores";
    VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    fci.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    VkFence f = VK_NULL_HANDLE;
    vkCreateFence(C.dev, &fci, nullptr, &f);
    check(vkGetFenceStatus(C.dev, f) == VK_SUCCESS, "signaled fence");
    vkResetFences(C.dev, 1, &f);
    check(vkGetFenceStatus(C.dev, f) == VK_NOT_READY, "reset fence");
    check(vkWaitForFences(C.dev, 1, &f, VK_TRUE, 0) == VK_TIMEOUT, "wait timeout");
    VkEventCreateInfo eci{VK_STRUCTURE_TYPE_EVENT_CREATE_INFO};
    VkEvent ev = VK_NULL_HANDLE;
    vkCreateEvent(C.dev, &eci, nullptr, &ev);
    check(vkGetEventStatus(C.dev, ev) == VK_EVENT_RESET, "event initially reset");
    vkSetEvent(C.dev, ev);
    check(vkGetEventStatus(C.dev, ev) == VK_EVENT_SET, "host set event");
    vkResetEvent(C.dev, ev);
    VkSemaphoreCreateInfo sci{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    VkSemaphore sem = VK_NULL_HANDLE;
    vkCreateSemaphore(C.dev, &sci, nullptr, &sem);
    vkResetCommandBuffer(C.cmd, 0);
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    vkBeginCommandBuffer(C.cmd, &bi);
    vkCmdSetEvent(C.cmd, ev, VK_PIPELINE_STAGE_TRANSFER_BIT);
    vkCmdWaitEvents(C.cmd, 1, &ev, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, nullptr, 0, nullptr, 0, nullptr);
    vkEndCommandBuffer(C.cmd);
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1, si.pCommandBuffers = &C.cmd, si.signalSemaphoreCount = 1, si.pSignalSemaphores = &sem;
    check_vk(vkQueueSubmit(C.queue, 1, &si, f), "submit with semaphore");
    const VkPipelineStageFlags stage = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
    VkSubmitInfo wi{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    wi.waitSemaphoreCount = 1, wi.pWaitSemaphores = &sem, wi.pWaitDstStageMask = &stage;
    check_vk(vkQueueSubmit(C.queue, 1, &wi, VK_NULL_HANDLE), "submit waiting on semaphore");
    check_vk(vkWaitForFences(C.dev, 1, &f, VK_TRUE, UINT64_MAX), "fence after submit");
    check_vk(vkQueueWaitIdle(C.queue), "vkQueueWaitIdle");
    check(vkGetEventStatus(C.dev, ev) == VK_EVENT_SET, "vkCmdSetEvent");
    begin();
    vkCmdResetEvent(C.cmd, ev, VK_PIPELINE_STAGE_TRANSFER_BIT);
    submit();
    check(vkGetEventStatus(C.dev, ev) == VK_EVENT_RESET, "vkCmdResetEvent");
    check_vk(vkDeviceWaitIdle(C.dev), "vkDeviceWaitIdle");
    vkDestroySemaphore(C.dev, sem, nullptr);
    vkDestroyEvent(C.dev, ev, nullptr);
    vkDestroyFence(C.dev, f, nullptr);
}

// Waits up to some seconds for an event that a submission sets
bool event_soon(VkEvent e) {
    for (uint32_t i = 0; i < 1000000; ++i)
        if (vkGetEventStatus(C.dev, e) != VK_EVENT_RESET) return vkGetEventStatus(C.dev, e) == VK_EVENT_SET;
    return false;
}

// Submissions and the host write different bytes of the same memory meanwhile, without waiting for each other
void test_memory_in_flight() {
    g_test = "memory-in-flight";
    constexpr uint32_t kRounds = 64, kStep = 1024; // of a round: 512 filled, 256 of the host, 256 copied from them
    Buf b = make_buffer(kRounds * kStep, VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    memset(b.map, 0, static_cast<size_t>(b.size));
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = C.pool, ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, ai.commandBufferCount = kRounds;
    VkCommandBuffer cb[kRounds] = {};
    check_vk(vkAllocateCommandBuffers(C.dev, &ai, cb), "allocate command buffers");
    const VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    mb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    vkResetFences(C.dev, 1, &C.fence);
    for (uint32_t i = 0; i < kRounds; ++i) {
        uint8_t* p = b.map + i * kStep;
        for (uint32_t k = 0; k < 256; ++k) p[512 + k] = static_cast<uint8_t>(i * 3 + k);
        vkBeginCommandBuffer(cb[i], &bi);
        vkCmdFillBuffer(cb[i], b.buf, i * kStep, 512, 0x01010101u * (i + 1));
        const VkBufferCopy cp{i * kStep + 512, i * kStep + 768, 256};
        vkCmdCopyBuffer(cb[i], b.buf, b.buf, 1, &cp);
        vkCmdPipelineBarrier(cb[i], VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
        vkEndCommandBuffer(cb[i]);
        VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        si.commandBufferCount = 1, si.pCommandBuffers = &cb[i];
        check_vk(vkQueueSubmit(C.queue, 1, &si, i + 1 == kRounds ? C.fence : VK_NULL_HANDLE), "submit");
    }
    check_vk(vkWaitForFences(C.dev, 1, &C.fence, VK_TRUE, UINT64_MAX), "fence of the last submission");
    uint32_t filled = 0, host = 0, copied = 0;
    for (uint32_t i = 0; i < kRounds; ++i) {
        const uint8_t* p = b.map + i * kStep;
        for (uint32_t k = 0; k < 512; ++k) filled += p[k] != i + 1;
        for (uint32_t k = 0; k < 256; ++k) host += p[512 + k] != static_cast<uint8_t>(i * 3 + k), copied += p[768 + k] != p[512 + k];
    }
    check(!filled, "bytes written by the GPU"), check(!host, "bytes written by the host"), check(!copied, "host bytes seen by the GPU");
    vkFreeCommandBuffers(C.dev, C.pool, kRounds, cb);
    free_buffer(b);
}

// The queue stops at vkCmdWaitEvents until the host sets the event, also inside a secondary command buffer
void test_host_events() {
    g_test = "host-event-waits";
    Buf b = make_buffer(64, VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    memset(b.map, 0, 64);
    uint32_t* w = reinterpret_cast<uint32_t*>(b.map);
    VkEventCreateInfo eci{VK_STRUCTURE_TYPE_EVENT_CREATE_INFO};
    VkEvent ev[2] = {}, ran[2] = {}; // ran: set by the commands before each wait
    for (VkEvent& e : ev) vkCreateEvent(C.dev, &eci, nullptr, &e);
    for (VkEvent& e : ran) vkCreateEvent(C.dev, &eci, nullptr, &e);
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = C.pool, ai.level = VK_COMMAND_BUFFER_LEVEL_SECONDARY, ai.commandBufferCount = 1;
    VkCommandBuffer sec = VK_NULL_HANDLE, second = VK_NULL_HANDLE;
    check_vk(vkAllocateCommandBuffers(C.dev, &ai, &sec), "allocate secondary");
    ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    check_vk(vkAllocateCommandBuffers(C.dev, &ai, &second), "allocate primary");
    VkCommandBufferInheritanceInfo inh{VK_STRUCTURE_TYPE_COMMAND_BUFFER_INHERITANCE_INFO};
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.pInheritanceInfo = &inh;
    const VkPipelineStageFlags host = VK_PIPELINE_STAGE_HOST_BIT, xfer = VK_PIPELINE_STAGE_TRANSFER_BIT;
    VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    mb.srcAccessMask = VK_ACCESS_HOST_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    // secondary: word 2, wait for event 1, copy the host's word 5 to word 6, word 3
    vkBeginCommandBuffer(sec, &bi);
    vkCmdFillBuffer(sec, b.buf, 8, 4, 3);
    vkCmdSetEvent(sec, ran[1], xfer);
    vkCmdWaitEvents(sec, 1, &ev[1], host, xfer, 1, &mb, 0, nullptr, 0, nullptr);
    const VkBufferCopy cp{20, 24, 4};
    vkCmdCopyBuffer(sec, b.buf, b.buf, 1, &cp);
    vkCmdFillBuffer(sec, b.buf, 12, 4, 4);
    vkEndCommandBuffer(sec);
    // primary: word 0, wait for event 0, word 1, the secondary
    begin();
    vkCmdFillBuffer(C.cmd, b.buf, 0, 4, 1);
    vkCmdSetEvent(C.cmd, ran[0], xfer);
    vkCmdWaitEvents(C.cmd, 1, &ev[0], host, xfer, 1, &mb, 0, nullptr, 0, nullptr);
    vkCmdFillBuffer(C.cmd, b.buf, 4, 4, 2);
    vkCmdExecuteCommands(C.cmd, 1, &sec);
    vkEndCommandBuffer(C.cmd);
    // a later batch: word 4
    bi.pInheritanceInfo = nullptr;
    vkBeginCommandBuffer(second, &bi);
    vkCmdFillBuffer(second, b.buf, 16, 4, 5);
    vkEndCommandBuffer(second);
    VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    VkFence f2 = VK_NULL_HANDLE;
    vkCreateFence(C.dev, &fci, nullptr, &f2);
    vkResetFences(C.dev, 1, &C.fence);
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1, si.pCommandBuffers = &C.cmd;
    check_vk(vkQueueSubmit(C.queue, 1, &si, C.fence), "submit waiting on a host event");
    si.pCommandBuffers = &second;
    check_vk(vkQueueSubmit(C.queue, 1, &si, f2), "submit behind the waiting batch");
    check(vkGetFenceStatus(C.dev, C.fence) == VK_NOT_READY, "fence unsignaled while the queue waits");
    check(vkWaitForFences(C.dev, 1, &C.fence, VK_TRUE, 1000000) == VK_TIMEOUT, "fence wait times out");
    check(vkWaitForFences(C.dev, 1, &f2, VK_TRUE, 0) == VK_TIMEOUT, "later batch waits in queue order");
    check(event_soon(ran[0]), "event of the commands before the wait");
    check(w[0] == 1 && w[1] == 0 && w[4] == 0, "commands before the wait ran, none after it");
    check(vkGetEventStatus(C.dev, ran[1]) == VK_EVENT_RESET, "event behind the wait");
    vkSetEvent(C.dev, ev[0]);
    check(event_soon(ran[1]), "event of the commands up to the wait in the secondary");
    check(w[1] == 2 && w[2] == 3 && w[3] == 0, "host set event resumes up to the wait in the secondary");
    check(vkGetFenceStatus(C.dev, C.fence) == VK_NOT_READY, "fence unsignaled during the secondary's wait");
    w[5] = 0xc0ffee;
    vkSetEvent(C.dev, ev[1]);
    check_vk(vkWaitForFences(C.dev, 1, &C.fence, VK_TRUE, UINT64_MAX), "fence after both events");
    check(w[3] == 4 && w[6] == 0xc0ffee, "secondary finished with the host write visible");
    check_vk(vkWaitForFences(C.dev, 1, &f2, VK_TRUE, UINT64_MAX), "later batch fence");
    check(w[4] == 5, "later batch ran");
    vkDestroyFence(C.dev, f2, nullptr);
    vkFreeCommandBuffers(C.dev, C.pool, 1, &second);
    vkFreeCommandBuffers(C.dev, C.pool, 1, &sec);
    for (VkEvent e : ev) vkDestroyEvent(C.dev, e, nullptr);
    for (VkEvent e : ran) vkDestroyEvent(C.dev, e, nullptr);
    free_buffer(b);
}

uint64_t host_ns() {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000u + static_cast<uint64_t>(ts.tv_nsec);
}

// Timestamps around a draw and in a later submission ascend and stay within the time the host measures
void test_timestamps() {
    g_test = "timestamps";
    uint32_t n = 1;
    VkQueueFamilyProperties qf{};
    vkGetPhysicalDeviceQueueFamilyProperties(C.phys, &n, &qf);
    const uint32_t bits = qf.timestampValidBits;
    check(bits == 0 || (bits >= 36 && bits <= 64), "timestampValidBits 0 or 36 to 64");
    if (!bits) {
        check(!C.props.limits.timestampComputeAndGraphics, "timestampComputeAndGraphics without timestamps");
        printf("[vksuite] no timestamps\n");
        return;
    }
    check(C.props.limits.timestampPeriod > 0, "timestampPeriod");
    const uint64_t mask = bits == 64 ? ~uint64_t{0} : (uint64_t{1} << bits) - 1;
    VkQueryPoolCreateInfo qci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    qci.queryType = VK_QUERY_TYPE_TIMESTAMP, qci.queryCount = 5;
    VkQueryPool qp = VK_NULL_HANDLE;
    check_vk(vkCreateQueryPool(C.dev, &qci, nullptr, &qp), "vkCreateQueryPool");
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp;
    VkPipeline p = make_pipeline(pd);
    quad(reinterpret_cast<Vtx*>(G.vb.map), -1, -1, 1, 1, 0, 1, 0);
    Buf qb = make_buffer(32, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    const uint64_t h0 = host_ns();
    begin();
    vkCmdResetQueryPool(C.cmd, qp, 0, 5);
    vkCmdWriteTimestamp(C.cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, qp, 0);
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdWriteTimestamp(C.cmd, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, qp, 1); // inside the render pass
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    vkCmdWriteTimestamp(C.cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, qp, 2);
    vkCmdCopyQueryPoolResults(C.cmd, qp, 0, 3, qb.buf, 0, 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT);
    submit();
    begin();
    vkCmdWriteTimestamp(C.cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, qp, 3);
    vkCmdWriteTimestamp(C.cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, qp, 4);
    vkCmdResetQueryPool(C.cmd, qp, 4, 1);
    submit();
    uint64_t t[4] = {}, u[3], x;
    check_vk(vkGetQueryPoolResults(C.dev, qp, 0, 4, sizeof(t), t, 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT),
             "vkGetQueryPoolResults");
    const uint64_t host = host_ns() - h0;
    check(vkGetQueryPoolResults(C.dev, qp, 4, 1, sizeof(x), &x, 8, VK_QUERY_RESULT_64_BIT) == VK_NOT_READY, "reset timestamp unavailable");
    memcpy(u, qb.map, sizeof(u));
    check(memcmp(t, u, sizeof(u)) == 0, "copied results");
    for (uint64_t v : t) check((v & ~mask) == 0, "bits above timestampValidBits are 0");
    check(t[0] != 0, "timestamp written");
    for (uint32_t i = 1; i < 4; ++i) check(((t[i] - t[i - 1]) & mask) <= mask / 2, "timestamps ascend");
    const double ns = static_cast<double>((t[3] - t[0]) & mask) * static_cast<double>(C.props.limits.timestampPeriod);
    char msg[96];
    snprintf(msg, sizeof(msg), "%u us between timestamps, %u us on the host", static_cast<uint32_t>(ns / 1e3),
             static_cast<uint32_t>(host / 1000));
    check(ns > 0 && ns <= static_cast<double>(host) * 1.05 + 1e6, msg);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    vkDestroyQueryPool(C.dev, qp, nullptr);
    free_buffer(qb);
    free_image(rt);
}

size_t cache_size(VkPipelineCache c) {
    size_t n = 0;
    vkGetPipelineCacheData(C.dev, c, &n, nullptr);
    return n;
}

// Pipelines compiled into a cache, saved, loaded into a new cache and drawn from it
void test_cache_pipelines() {
    g_test = "pipeline-cache-data";
    VkPipelineCacheCreateInfo pci{VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO};
    VkPipelineCache a = VK_NULL_HANDLE, b = VK_NULL_HANDLE, e = VK_NULL_HANDLE;
    vkCreatePipelineCache(C.dev, &pci, nullptr, &a);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.cache = a;
    VkPipeline p0 = make_pipeline(pd);
    const size_t one = cache_size(a);
    check(one > 32, "compiled stages stored in the cache");
    VkPipeline p1 = make_pipeline(pd);
    check(cache_size(a) == one, "an identical pipeline adds no data");
    vkDestroyPipeline(C.dev, p1, nullptr);
    vkDestroyPipeline(C.dev, p0, nullptr);
    uint8_t* data = static_cast<uint8_t*>(malloc(one));
    size_t got = one;
    check(data && vkGetPipelineCacheData(C.dev, a, &got, data) == VK_SUCCESS && got == one, "cache data");
    size_t part = 40;
    check(one <= 40 || (vkGetPipelineCacheData(C.dev, a, &part, data) == VK_INCOMPLETE && part <= 40), "short buffer is incomplete");
    got = one;
    vkGetPipelineCacheData(C.dev, a, &got, data);
    pci.initialDataSize = got, pci.pInitialData = data;
    check_vk(vkCreatePipelineCache(C.dev, &pci, nullptr, &b), "cache from saved data");
    const size_t loaded = cache_size(b);
    pd.cache = b;
    VkPipeline p2 = make_pipeline(pd);
    check(cache_size(b) == loaded, "pipeline from loaded data adds no data");
    data[16] ^= 0xff; // another pipelineCacheUUID: the data is ignored
    VkPipelineCache c = VK_NULL_HANDLE;
    vkCreatePipelineCache(C.dev, &pci, nullptr, &c);
    check(cache_size(c) == 32, "data of another UUID ignored");
    vkDestroyPipelineCache(C.dev, c, nullptr);
    free(data);
    pci.initialDataSize = 0, pci.pInitialData = nullptr;
    vkCreatePipelineCache(C.dev, &pci, nullptr, &e);
    check_vk(vkMergePipelineCaches(C.dev, e, 1, &a), "merge into an empty cache");
    check(cache_size(e) == cache_size(a), "merged data");
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 1, 1, 0, 1, 0);
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p2);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 16, 16, {0, 255, 0, 255});
    vkDestroyPipeline(C.dev, p2, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
    const VkPipelineCache caches[3] = {a, b, e};
    for (VkPipelineCache x : caches)
        vkDestroyPipelineCache(C.dev, x, nullptr);
}

// Vulkan 1.0 mandatory 8- and 16-bit vertex buffer formats: values, signs and the filled-in components
void test_vertex_formats() {
    g_test = "vertex-formats";
    constexpr VkFormat kTarget = VK_FORMAT_R32G32B32A32_SFLOAT;
    struct Case {
        VkFormat fmt;
        char cls; // f, u, i: the shader's attribute type
        uint8_t raw[8];
        float want[4];
    };
    const float s8 = 1.0f / 127.0f, s16 = 1.0f / 32767.0f;
    const Case cases[] = {
        {VK_FORMAT_R8_SNORM, 'f', {0xc0}, {-64 * s8, 0, 0, 1}},
        {VK_FORMAT_R8G8_SNORM, 'f', {0x81, 0x40}, {-1, 64 * s8, 0, 1}},
        {VK_FORMAT_R8_UINT, 'u', {200}, {200, 0, 0, 1}},
        {VK_FORMAT_R8_SINT, 'i', {0x9c}, {-100, 0, 0, 1}},
        {VK_FORMAT_R8G8_UINT, 'u', {7, 250}, {7, 250, 0, 1}},
        {VK_FORMAT_R8G8_SINT, 'i', {0x80, 0x7f}, {-128, 127, 0, 1}},
        {VK_FORMAT_R16_UINT, 'u', {0x60, 0xea}, {60000, 0, 0, 1}},
        {VK_FORMAT_R16_SINT, 'i', {0xd0, 0x8a}, {-30000, 0, 0, 1}},
        {VK_FORMAT_R16G16_UINT, 'u', {1, 0, 0xff, 0xff}, {1, 65535, 0, 1}},
        {VK_FORMAT_R16G16B16A16_UINT, 'u', {1, 0, 2, 0, 0xff, 0xff, 0x40, 0x9c}, {1, 2, 65535, 40000}},
        {VK_FORMAT_R16_UNORM, 'f', {0x00, 0x80}, {32768.0f / 65535.0f, 0, 0, 1}},
        {VK_FORMAT_R16_SNORM, 'f', {0x00, 0xc0}, {-16384 * s16, 0, 0, 1}},
    };
    VkFormatProperties fp;
    vkGetPhysicalDeviceFormatProperties(C.phys, kTarget, &fp);
    if (!check(fp.optimalTilingFeatures & VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT, "R32G32B32A32_SFLOAT target")) return;
    const VkShaderModule vs[3] = {MODULE(kSpv_vfmt_f_vert), MODULE(kSpv_vfmt_u_vert), MODULE(kSpv_vfmt_i_vert)};
    const VkShaderModule fs = MODULE(kSpv_vfmt_frag);
    Img rt = make_image(kTarget, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED, VK_ATTACHMENT_LOAD_OP_CLEAR, kTarget);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    Buf rb = make_buffer(VkDeviceSize{W} * H * 16, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    for (const Case& k : cases) {
        vkGetPhysicalDeviceFormatProperties(C.phys, k.fmt, &fp);
        char msg[96];
        snprintf(msg, sizeof(msg), "format %u vertex buffer", k.fmt);
        if (!check(fp.bufferFeatures & VK_FORMAT_FEATURE_VERTEX_BUFFER_BIT, msg)) continue;
        PipeDesc pd;
        pd.vs = vs[k.cls == 'f' ? 0 : k.cls == 'u' ? 1 : 2], pd.fs = fs, pd.layout = G.push_layout, pd.rp = rp;
        pd.color_fmt = k.fmt;
        VkPipeline p = make_pipeline(pd);
        Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
        quad(v, -1, -1, 1, 1, 0, 0, 0);
        for (uint32_t i = 0; i < 6; ++i) memcpy(&v[i].r, k.raw, sizeof(k.raw));
        begin();
        const VkClearValue cc = clear_color(-7, -7, -7, -7);
        begin_pass(rp, fb, &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
        bind_vb();
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
        VkBufferImageCopy r{};
        r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, r.imageExtent = {W, H, 1};
        vkCmdCopyImageToBuffer(C.cmd, rt.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, rb.buf, 1, &r);
        submit();
        float got[4];
        memcpy(got, rb.map + (size_t{H / 2} * W + W / 2) * 16, sizeof(got));
        bool ok = true;
        for (int c = 0; c < 4; ++c) {
            const float d = got[c] - k.want[c], m = k.want[c] < 0 ? -k.want[c] : k.want[c];
            ok &= (d < 0 ? -d : d) <= 1e-5f * (1.0f + m);
        }
        snprintf(msg, sizeof(msg), "format %u: %g %g %g %g, expected %g %g %g %g", k.fmt, got[0], got[1], got[2], got[3],
                 k.want[0], k.want[1], k.want[2], k.want[3]);
        check(ok, msg);
        vkDestroyPipeline(C.dev, p, nullptr);
    }
    free_buffer(rb);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
    for (VkShaderModule m : vs) vkDestroyShaderModule(C.dev, m, nullptr);
    vkDestroyShaderModule(C.dev, fs, nullptr);
}

// Per-instance attributes with a first instance, direct, indexed and indirect
void test_instancing() {
    g_test = "instancing";
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.inst_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.instanced = true, pd.color_input = false;
    VkPipeline p = make_pipeline(pd);
    Buf vb = make_buffer(6 * 8 + 5 * 24, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    Buf ib = make_buffer(6 * 2, VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    Buf ind = make_buffer(2 * sizeof(VkDrawIndexedIndirectCommand), VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT);
    const float pos[12] = {-1, -1, 0, -1, 0, 0, -1, -1, 0, 0, -1, 0}; // top-left quarter
    memcpy(vb.map, pos, sizeof(pos));
    // instances: top-left red, top-right green, bottom-left blue, bottom-right yellow, unused
    const float inst[5][6] = {{1, 0, 0, 1, 0, 0}, {0, 1, 0, 1, 1, 0}, {0, 0, 1, 1, 0, 1}, {1, 1, 0, 1, 1, 1}, {1, 1, 1, 1, 0, 0}};
    memcpy(vb.map + 48, inst, sizeof(inst));
    const uint16_t idx[6] = {0, 1, 2, 3, 4, 5};
    memcpy(ib.map, idx, sizeof(idx));
    const VkDrawIndexedIndirectCommand cmd{6, 1, 0, 0, 3};
    memcpy(ind.map, &cmd, sizeof(cmd));
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    const VkBuffer bufs[2] = {vb.buf, vb.buf};
    const VkDeviceSize offs[2] = {0, 48};
    vkCmdBindVertexBuffers(C.cmd, 0, 2, bufs, offs);
    vkCmdBindIndexBuffer(C.cmd, ib.buf, 0, VK_INDEX_TYPE_UINT16);
    push(0, 0, 0, kWhite);
    vkCmdDraw(C.cmd, 6, 2, 0, 1);                                      // instances 1, 2
    vkCmdDrawIndexed(C.cmd, 6, 1, 0, 0, 0);                            // instance 0
    vkCmdDrawIndexedIndirect(C.cmd, ind.buf, 0, 1, sizeof(cmd));       // instance 3
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 8, 8, {255, 0, 0, 255});
    expect_px(px, W, 24, 8, {0, 255, 0, 255});
    expect_px(px, W, 8, 24, {0, 0, 255, 255});
    expect_px(px, W, 24, 24, {255, 255, 0, 255});
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_buffer(vb);
    free_buffer(ib);
    free_buffer(ind);
    free_image(rt);
}

// Coplanar draws pass a LESS depth test only with a negative bias, static or dynamic
void test_depth_bias() {
    g_test = "depth-bias";
    if (C.depth_fmt == VK_FORMAT_UNDEFINED) return;
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    Img z = make_image(C.depth_fmt, W, H, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT);
    VkRenderPass rp = make_pass(1, C.depth_fmt);
    const VkImageView views[2] = {rt.view, z.view};
    VkFramebuffer fb = make_fb(rp, views, 2);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.depth = true;
    VkPipeline base = make_pipeline(pd);
    pd.depth_bias = true, pd.dynamic_bias = true;
    VkPipeline dyn = make_pipeline(pd);
    pd.dynamic_bias = false, pd.bias_constant = -1000.0f;
    VkPipeline fixed = make_pipeline(pd);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 1, 1, 1, 0, 0);       // full red
    quad(v + 6, -1, -1, 0, 0, 0, 1, 0);   // top-left green, bias 0
    quad(v + 12, 0, -1, 1, 0, 0, 0, 1);   // top-right blue, dynamic bias -1000
    quad(v + 18, -1, 0, 0, 1, 1, 1, 0);   // bottom-left yellow, static bias -1000
    begin();
    const VkClearValue cc[2] = {clear_color(0, 0, 0, 1), clear_ds(1.0f, 0)};
    begin_pass(rp, fb, cc, 2);
    bind_vb();
    push(0, 0, 0.5f, kWhite);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, base);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, dyn);
    vkCmdSetDepthBias(C.cmd, 0.0f, 0.0f, 0.0f);
    vkCmdDraw(C.cmd, 6, 1, 6, 0);
    vkCmdSetDepthBias(C.cmd, -1000.0f, 0.0f, 0.0f);
    vkCmdDraw(C.cmd, 6, 1, 12, 0);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, fixed);
    vkCmdDraw(C.cmd, 6, 1, 18, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 8, 8, {255, 0, 0, 255});
    expect_px(px, W, 24, 8, {0, 0, 255, 255});
    expect_px(px, W, 8, 24, {255, 255, 0, 255});
    expect_px(px, W, 24, 24, {255, 0, 0, 255});
    const VkPipeline pipes[3] = {base, dyn, fixed};
    for (VkPipeline x : pipes)
        vkDestroyPipeline(C.dev, x, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(z);
    free_image(rt);
}

// A dynamic line width of 4 covers four rows around a horizontal line through the middle
void test_line_width() {
    g_test = "line-width";
    if (!C.features.wideLines || C.props.limits.lineWidthRange[1] < 4.0f) return;
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp;
    pd.topo = VK_PRIMITIVE_TOPOLOGY_LINE_LIST, pd.dynamic_line_width = true;
    VkPipeline p = make_pipeline(pd);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    const Vtx line[2] = {{-1, 0, 0, 1, 0, 1}, {1, 0, 0, 1, 0, 1}};
    memcpy(v, line, sizeof(line));
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdSetLineWidth(C.cmd, 4.0f);
    vkCmdDraw(C.cmd, 2, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 16, 14, {0, 255, 0, 255});
    expect_px(px, W, 16, 17, {0, 255, 0, 255});
    expect_px(px, W, 16, 12, {0, 0, 0, 255});
    expect_px(px, W, 16, 19, {0, 0, 0, 255});
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

void test_queries_cache() {
    g_test = "queries";
    VkQueryPoolCreateInfo qci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    qci.queryType = VK_QUERY_TYPE_TIMESTAMP, qci.queryCount = 2;
    VkQueryPool qp = VK_NULL_HANDLE;
    check_vk(vkCreateQueryPool(C.dev, &qci, nullptr, &qp), "vkCreateQueryPool");
    Buf qb = make_buffer(64, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    memset(qb.map, 0xff, 64);
    begin();
    vkCmdResetQueryPool(C.cmd, qp, 0, 2);
    vkCmdWriteTimestamp(C.cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, qp, 0);
    vkCmdCopyQueryPoolResults(C.cmd, qp, 0, 1, qb.buf, 0, 16,
                              VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WITH_AVAILABILITY_BIT | VK_QUERY_RESULT_WAIT_BIT);
    vkCmdCopyQueryPoolResults(C.cmd, qp, 1, 1, qb.buf, 32, 16, VK_QUERY_RESULT_WITH_AVAILABILITY_BIT);
    submit();
    uint64_t r[2];
    memcpy(r, qb.map, 16);
    check(r[1] == 1, "timestamp available");
    uint32_t u[2];
    memcpy(u, qb.map + 32, 8);
    check(u[1] == 0, "unwritten query unavailable");
    uint64_t v[2];
    check(vkGetQueryPoolResults(C.dev, qp, 0, 1, sizeof(v), v, 16, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WITH_AVAILABILITY_BIT) ==
              VK_SUCCESS && v[1] == 1,
          "vkGetQueryPoolResults");
    check(vkGetQueryPoolResults(C.dev, qp, 1, 1, sizeof(v), v, 16, VK_QUERY_RESULT_64_BIT) == VK_NOT_READY, "query not ready");
    vkDestroyQueryPool(C.dev, qp, nullptr);
    free_buffer(qb);

    g_test = "pipeline-cache";
    VkPipelineCacheCreateInfo pci{VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO};
    VkPipelineCache pc[2]{};
    check_vk(vkCreatePipelineCache(C.dev, &pci, nullptr, &pc[0]), "vkCreatePipelineCache");
    vkCreatePipelineCache(C.dev, &pci, nullptr, &pc[1]);
    size_t size = 0;
    check_vk(vkGetPipelineCacheData(C.dev, pc[0], &size, nullptr), "cache size");
    uint8_t data[1024];
    if (check(size >= 32 && size <= sizeof(data), "cache header size")) {
        vkGetPipelineCacheData(C.dev, pc[0], &size, data);
        uint32_t h[4];
        memcpy(h, data, 16);
        check(h[0] == 32 && h[1] == VK_PIPELINE_CACHE_HEADER_VERSION_ONE && h[2] == C.props.vendorID && h[3] == C.props.deviceID,
              "cache header");
        check(memcmp(data + 16, C.props.pipelineCacheUUID, VK_UUID_SIZE) == 0, "cache UUID");
        pci.initialDataSize = size, pci.pInitialData = data;
        VkPipelineCache pc2 = VK_NULL_HANDLE;
        check_vk(vkCreatePipelineCache(C.dev, &pci, nullptr, &pc2), "cache from data");
        vkDestroyPipelineCache(C.dev, pc2, nullptr);
    }
    check_vk(vkMergePipelineCaches(C.dev, pc[0], 1, &pc[1]), "vkMergePipelineCaches");
    vkDestroyPipelineCache(C.dev, pc[0], nullptr);
    vkDestroyPipelineCache(C.dev, pc[1], nullptr);
    test_cache_pipelines();
}

// --- Multisampling ---

constexpr uint32_t kCounts[4] = {2, 4, 8, 16};

// Blend factors of the second fragment colour, one per quarter, and the same program without blending
void test_dual_source() {
    g_test = "dual-source";
    if (!C.features.dualSrcBlend) {
        printf("[vksuite] no dual source blending\n");
        return;
    }
    check(C.props.limits.maxFragmentDualSrcAttachments >= 1, "maxFragmentDualSrcAttachments >= 1");
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    VkShaderModule fs = MODULE(kSpv_dual_frag);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = fs, pd.layout = G.push_layout, pd.rp = rp, pd.blend = true;
    const VkBlendFactor f[4][2] = {{VK_BLEND_FACTOR_SRC1_COLOR, VK_BLEND_FACTOR_ONE_MINUS_SRC1_COLOR},
                                   {VK_BLEND_FACTOR_SRC1_ALPHA, VK_BLEND_FACTOR_ONE_MINUS_SRC1_ALPHA},
                                   {VK_BLEND_FACTOR_ONE_MINUS_SRC1_COLOR, VK_BLEND_FACTOR_SRC1_ALPHA},
                                   {VK_BLEND_FACTOR_ONE, VK_BLEND_FACTOR_ZERO}};
    VkPipeline p[4];
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    for (uint32_t i = 0; i < 4; ++i) {
        pd.src = f[i][0], pd.dst = f[i][1], pd.blend = i < 3;
        p[i] = make_pipeline(pd);
        const float x = i & 1 ? 0.0f : -1.0f, y = i & 2 ? 0.0f : -1.0f;
        quad(v + 6 * i, x, y, x + 1, y + 1, 0.8f, 0.6f, 0.4f, 1.0f);
    }
    begin();
    const VkClearValue cc = clear_color(0.2f, 0.4f, 1, 0.6f);
    begin_pass(rp, fb, &cc, 1);
    bind_vb();
    const float c1[4] = {1, 0.5f, 0, 0.25f};
    push(0, 0, 0, c1);
    for (uint32_t i = 0; i < 4; ++i) {
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p[i]);
        vkCmdDraw(C.cmd, 6, 1, 6 * i, 0);
    }
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 8, 8, {204, 128, 255, 179});   // c1 c0 + (1 - c1) dst; alpha 0.25 + 0.75 * 0.6
    expect_px(px, W, 24, 8, {89, 115, 217, 179});   // 0.25 c0 + 0.75 dst
    expect_px(px, W, 8, 24, {13, 102, 166, 230});   // (1 - c1) c0 + 0.25 dst
    expect_px(px, W, 24, 24, {204, 153, 102, 255}); // c0
    for (VkPipeline x : p) vkDestroyPipeline(C.dev, x, nullptr);
    vkDestroyShaderModule(C.dev, fs, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

// Fragment shader reading one image at binding 1, drawn over the whole target
struct ImagePass {
    VkShaderModule fs = VK_NULL_HANDLE;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    VkDescriptorSet set = VK_NULL_HANDLE;
    VkSampler smp = VK_NULL_HANDLE;
    VkPipeline pipe = VK_NULL_HANDLE;
};

ImagePass make_image_pass(const uint32_t* code, size_t bytes, VkDescriptorType type, PipeDesc pd, VkShaderModule vs = VK_NULL_HANDLE) {
    ImagePass r;
    r.fs = module(code, bytes);
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    vkCreateSampler(C.dev, &sci, nullptr, &r.smp);
    const VkDescriptorSetLayoutBinding lb{1, type, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &lb;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &r.dsl);
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &r.dsl;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &r.layout);
    const VkDescriptorPoolSize ps{type, 1};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &r.pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = r.pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &r.dsl;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &r.set), "vkAllocateDescriptorSets");
    pd.vs = vs ? vs : G.tex_vs, pd.fs = r.fs, pd.layout = r.layout, pd.color_input = false;
    r.pipe = make_pipeline(pd);
    return r;
}

void image_pass_view(const ImagePass& p, VkDescriptorType type, VkImageView view) {
    const VkDescriptorImageInfo ii{p.smp, view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = p.set, w.dstBinding = 1, w.descriptorCount = 1, w.descriptorType = type, w.pImageInfo = &ii;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
}

constexpr uint32_t kFullQuad = 60; // quad of the vertex buffer holding positions only

void draw_image_pass(const ImagePass& p) {
    const float pos[12] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
    memcpy(G.vb.map + kFullQuad * 6 * sizeof(Vtx), pos, sizeof(pos));
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.pipe);
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 0, 1, &p.set, 0, nullptr);
    bind_vb(kFullQuad * 6 * sizeof(Vtx));
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
}

void free_image_pass(ImagePass& p) {
    vkDestroyPipeline(C.dev, p.pipe, nullptr);
    vkDestroyDescriptorPool(C.dev, p.pool, nullptr);
    vkDestroyPipelineLayout(C.dev, p.layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, p.dsl, nullptr);
    vkDestroySampler(C.dev, p.smp, nullptr);
    vkDestroyShaderModule(C.dev, p.fs, nullptr);
    p = ImagePass{};
}

// Multisampled colour (and depth) cleared or loaded, resolved to a single-sampled attachment if resolve is set
VkRenderPass make_ms_pass(uint32_t n, VkFormat depth, bool resolve, VkAttachmentLoadOp load = VK_ATTACHMENT_LOAD_OP_CLEAR) {
    VkAttachmentDescription att[3]{};
    uint32_t k = 0;
    const bool ld = load == VK_ATTACHMENT_LOAD_OP_LOAD;
    for (VkAttachmentDescription& a : att) {
        a.format = kColorFmt, a.samples = static_cast<VkSampleCountFlagBits>(n), a.loadOp = a.stencilLoadOp = load;
        a.storeOp = a.stencilStoreOp = VK_ATTACHMENT_STORE_OP_STORE;
        a.initialLayout = ld ? VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL : VK_IMAGE_LAYOUT_UNDEFINED;
        a.finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    }
    const VkAttachmentReference cref{k++, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkAttachmentReference rref{}, zref{};
    if (resolve) {
        att[k].samples = VK_SAMPLE_COUNT_1_BIT, att[k].loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        att[k].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        rref = {k++, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    }
    if (depth != VK_FORMAT_UNDEFINED) {
        att[k].format = depth;
        zref = {k++, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    }
    VkSubpassDescription sp{};
    sp.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    sp.colorAttachmentCount = 1, sp.pColorAttachments = &cref, sp.pResolveAttachments = resolve ? &rref : nullptr;
    sp.pDepthStencilAttachment = depth != VK_FORMAT_UNDEFINED ? &zref : nullptr;
    VkRenderPassCreateInfo ci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    ci.attachmentCount = k, ci.pAttachments = att, ci.subpassCount = 1, ci.pSubpasses = &sp;
    VkRenderPass rp = VK_NULL_HANDLE;
    check_vk(vkCreateRenderPass(C.dev, &ci, nullptr, &rp), "vkCreateRenderPass multisampled");
    return rp;
}

// Distinct colour of sample i
void sample_color(uint32_t i, float* c) {
    c[0] = static_cast<float>(i & 3) / 3.0f, c[1] = static_cast<float>(i >> 2 & 3) / 3.0f, c[2] = (i & 1) ? 1.0f : 0.0f, c[3] = 1.0f;
}

Rgba to_rgba(const float* c) {
    return {static_cast<uint8_t>(c[0] * 255.0f + 0.5f), static_cast<uint8_t>(c[1] * 255.0f + 0.5f), static_cast<uint8_t>(c[2] * 255.0f + 0.5f),
            static_cast<uint8_t>(c[3] * 255.0f + 0.5f)};
}

void expect_samples(const Rgba* px, uint32_t n, uint32_t y, uint32_t shift = 0) {
    for (uint32_t i = 0; i < n; ++i) {
        float c[4];
        sample_color((i + shift) % n, c);
        expect_px(px, W, i * W / n + W / n / 2, y, to_rgba(c));
    }
}

void test_ms_limits() {
    g_test = "ms-limits";
    const VkPhysicalDeviceLimits& l = C.props.limits;
    check(l.framebufferColorSampleCounts & 1, "single-sampled framebuffers");
    if (l.framebufferColorSampleCounts == 1) printf("[vksuite] no multisampling\n");
    VkImageFormatProperties ip{};
    const VkImageUsageFlags rt = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    vkGetPhysicalDeviceImageFormatProperties(C.phys, kColorFmt, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL, rt, 0, &ip);
    check((ip.sampleCounts & l.framebufferColorSampleCounts) == l.framebufferColorSampleCounts, "colour attachment sample counts");
    vkGetPhysicalDeviceImageFormatProperties(C.phys, C.depth_fmt, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
                                             VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, 0, &ip);
    check((ip.sampleCounts & l.framebufferDepthSampleCounts) == l.framebufferDepthSampleCounts, "depth attachment sample counts");
    vkGetPhysicalDeviceImageFormatProperties(C.phys, kColorFmt, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL, rt,
                                             VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT, &ip);
    check(ip.sampleCounts == VK_SAMPLE_COUNT_1_BIT, "cube compatible images have one sample");
    vkGetPhysicalDeviceImageFormatProperties(C.phys, kColorFmt, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_LINEAR, VK_IMAGE_USAGE_TRANSFER_SRC_BIT, 0, &ip);
    check(ip.sampleCounts == VK_SAMPLE_COUNT_1_BIT, "linear images have one sample");
}

// Coverage of an edge, resolve attachment, vkCmdResolveImage, sample mask, alpha to coverage and alpha to one
void test_ms_resolve(uint32_t n) {
    static char name[32];
    snprintf(name, sizeof(name), "ms-resolve-%ux", n);
    g_test = name;
    const VkImageUsageFlags u = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    Img ms = make_image(kColorFmt, W, H, u, VK_IMAGE_TILING_OPTIMAL, 0, n);
    Img rt = make_image(kColorFmt, W, H, u), cp = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_ms_pass(n, VK_FORMAT_UNDEFINED, true);
    const VkImageView views[2] = {ms.view, rt.view};
    VkFramebuffer fb = make_fb(rp, views, 2);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.samples = n;
    VkPipeline p[4]{};
    p[0] = make_pipeline(pd);
    pd.sample_mask = 1;
    p[1] = make_pipeline(pd);
    pd.sample_mask = ~0u, pd.alpha_to_coverage = true;
    p[2] = make_pipeline(pd);
    pd.alpha_to_coverage = false, pd.alpha_to_one = true;
    p[3] = C.features.alphaToOne ? make_pipeline(pd) : VK_NULL_HANDLE;
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    const Vtx tri[3] = {{-1, -1, 1, 1, 1, 1}, {1, -1, 1, 1, 1, 1}, {-1, 1, 1, 1, 1, 1}};
    memcpy(v, tri, sizeof(tri));
    quad(v + 6, -1, -1, 1, 1, 1, 1, 1, 0.5f);
    for (uint32_t i = 0; i < 4; ++i) {
        if (!p[i]) continue;
        begin();
        const VkClearValue cc = clear_color(0, 0, 0, 0);
        begin_pass(rp, fb, &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p[i]);
        bind_vb();
        push(0, 0, 0, kWhite);
        vkCmdDraw(C.cmd, i ? 6 : 3, 1, i ? 6 : 0, 0);
        vkCmdEndRenderPass(C.cmd);
        barrier(cp, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
        VkImageResolve r{};
        r.srcSubresource = r.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, r.extent = {W, H, 1};
        vkCmdResolveImage(C.cmd, ms.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, cp.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &r);
        submit();
        Rgba px[W * H], px2[W * H];
        readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        readback(cp, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, px2);
        check(!memcmp(px, px2, sizeof(px)), "vkCmdResolveImage equals the resolve attachment");
        if (i == 0) {
            expect_px(px, W, 4, 4, {255, 255, 255, 255});
            expect_px(px, W, 28, 28, {0, 0, 0, 0});
            for (uint32_t y = 4; y < H; y += 12) { // the edge x + y = 32 halves these pixels
                const uint8_t c = px[y * W + W - 1 - y].r;
                check(c >= 255 / 5 && c <= 255 * 4 / 5, "partly covered edge pixel");
            }
        } else if (i == 1) {
            const uint8_t c = static_cast<uint8_t>((255 + n / 2) / n);
            expect_px(px, W, 4, 4, {c, c, c, static_cast<uint8_t>((128 + n / 2) / n)});
        } else if (i == 2) { // average over a block: the coverage may be dithered
            uint32_t sum = 0;
            for (uint32_t y = 8; y < 16; ++y)
                for (uint32_t x = 8; x < 16; ++x) sum += px[y * W + x].r;
            check(sum / 64 >= 255 * 3 / 8 && sum / 64 <= 255 * 5 / 8, "alpha 0.5 covers half of the samples");
        } else {
            expect_px(px, W, 4, 4, {255, 255, 255, 255});
        }
    }
    for (VkPipeline x : p) vkDestroyPipeline(C.dev, x, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(cp);
    free_image(rt);
    free_image(ms);
}

// The stencil aspect of a depth/stencil image cleared by a render pass, read through a stencil view (sample 3 when
// multisampled)
void test_stencil_sampling(uint32_t n) {
    static char name[32];
    snprintf(name, sizeof(name), "stencil-sampling-%ux", n);
    g_test = name;
    const VkPhysicalDeviceLimits& l = C.props.limits;
    if (C.ds_fmt == VK_FORMAT_UNDEFINED || !format_has(C.ds_fmt, VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT) ||
        (n > 1 && !(l.sampledImageStencilSampleCounts & l.framebufferStencilSampleCounts & l.framebufferColorSampleCounts & n)))
        return;
    const uint32_t sv = n > 1 ? 0xa5 : 0x5a;
    Img cl = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, VK_IMAGE_TILING_OPTIMAL, 0, n);
    Img zs = make_image(C.ds_fmt, W, H, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                        VK_IMAGE_TILING_OPTIMAL, 0, n);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    vi.image = zs.img, vi.viewType = VK_IMAGE_VIEW_TYPE_2D, vi.format = C.ds_fmt;
    vi.subresourceRange = {VK_IMAGE_ASPECT_STENCIL_BIT, 0, 1, 0, 1};
    VkImageView sview = VK_NULL_HANDLE;
    check_vk(vkCreateImageView(C.dev, &vi, nullptr, &sview), "stencil aspect view");
    VkRenderPass rp = n > 1 ? make_ms_pass(n, C.ds_fmt, false) : make_pass(1, C.ds_fmt), out = make_pass(1, VK_FORMAT_UNDEFINED);
    const VkImageView views[2] = {cl.view, zs.view};
    VkFramebuffer fb = make_fb(rp, views, 2), ofb = make_fb(out, &rt.view, 1);
    const VkDescriptorType type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    PipeDesc od;
    od.rp = out;
    ImagePass ip = n > 1 ? make_image_pass(kSpv_stencil_ms_frag, sizeof(kSpv_stencil_ms_frag), type, od)
                         : make_image_pass(kSpv_stencil_frag, sizeof(kSpv_stencil_frag), type, od);
    image_pass_view(ip, type, sview);
    begin();
    const VkClearValue cc[2] = {clear_color(0, 0, 0, 0), clear_ds(0.5f, sv)};
    begin_pass(rp, fb, cc, 2);
    vkCmdEndRenderPass(C.cmd);
    barrier(zs, n > 1 ? VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL : VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    const VkClearValue oc = clear_color(0, 0, 0, 0);
    begin_pass(out, ofb, &oc, 1);
    draw_image_pass(ip);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 5, 7, {uint8_t(sv), 0, 0, 1}, 0);
    expect_px(px, W, 27, 20, {uint8_t(sv), 0, 0, 1}, 0);
    free_image_pass(ip);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyFramebuffer(C.dev, ofb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    vkDestroyRenderPass(C.dev, out, nullptr);
    vkDestroyImageView(C.dev, sview, nullptr);
    free_image(rt);
    free_image(zs);
    free_image(cl);
}

// Samples written one by one through the sample mask, then fetched as a texture, from a copy and from array layers
void test_ms_fetch(uint32_t n) {
    static char name[32];
    snprintf(name, sizeof(name), "ms-fetch-%ux", n);
    g_test = name;
    if (!(C.props.limits.sampledImageColorSampleCounts & n)) return;
    const VkImageUsageFlags u = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                                VK_IMAGE_USAGE_SAMPLED_BIT;
    Img ms = make_image(kColorFmt, W, H, u, VK_IMAGE_TILING_OPTIMAL, 0, n), arr = make_image(kColorFmt, W, H, u, VK_IMAGE_TILING_OPTIMAL, 0, n, 2);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    const bool depth = C.props.limits.sampledImageDepthSampleCounts & C.props.limits.framebufferDepthSampleCounts & n;
    Img zs = depth ? make_image(C.depth_fmt, W, H, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                                VK_IMAGE_TILING_OPTIMAL, 0, n) : Img{};
    const VkFormat zf = depth ? C.depth_fmt : VK_FORMAT_UNDEFINED;
    VkRenderPass rp = make_ms_pass(n, zf, false), out = make_pass(1, VK_FORMAT_UNDEFINED);
    const VkImageView views[2] = {ms.view, zs.view};
    VkFramebuffer fb = make_fb(rp, views, depth ? 2 : 1), ofb = make_fb(out, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.samples = n;
    pd.depth = depth, pd.depth_op = VK_COMPARE_OP_ALWAYS;
    VkPipeline p[16]{};
    for (uint32_t i = 0; i < n; ++i) pd.sample_mask = 1u << i, p[i] = make_pipeline(pd);
    quad(reinterpret_cast<Vtx*>(G.vb.map), -1, -1, 1, 1, 1, 1, 1);
    begin();
    const VkClearValue cc[2] = {clear_color(0, 0, 0, 0), clear_ds(1, 0)};
    begin_pass(rp, fb, cc, 2);
    bind_vb();
    for (uint32_t i = 0; i < n; ++i) {
        float c[4];
        sample_color(i, c);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p[i]);
        push(0, 0, static_cast<float>(i) / 16.0f, c);
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
    }
    vkCmdEndRenderPass(C.cmd);
    // layer 1 takes a copy, layer 0 a clear and a partial copy
    barrier(arr, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    const VkImageSubresourceRange sr{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    const VkClearColorValue green = clear_color(0, 1, 0, 1).color;
    vkCmdClearColorImage(C.cmd, arr.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &green, 1, &sr);
    VkImageCopy r[2]{};
    for (VkImageCopy& x : r) x.srcSubresource = x.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, x.extent = {W, H, 1};
    r[0].dstSubresource.baseArrayLayer = 1;
    r[1].dstOffset = {0, 8, 0}, r[1].extent = {W, 4, 1};
    vkCmdCopyImage(C.cmd, ms.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, arr.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 2, r);
    barrier(ms, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    barrier(arr, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    if (depth) barrier(zs, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    submit();
    const VkDescriptorType type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    PipeDesc od;
    od.rp = out;
    ImagePass ip[2] = {make_image_pass(kSpv_ms_fetch_frag, sizeof(kSpv_ms_fetch_frag), type, od),
                       make_image_pass(kSpv_ms_array_frag, sizeof(kSpv_ms_array_frag), type, od)};
    const VkImageView src[3] = {ms.view, arr.view, zs.view};
    for (uint32_t k = 0; k < (depth ? 3u : 2u); ++k) {
        const ImagePass& pass = ip[k == 1];
        image_pass_view(pass, type, src[k]);
        begin();
        begin_pass(out, ofb, cc, 1);
        draw_image_pass(pass);
        vkCmdEndRenderPass(C.cmd);
        submit();
        Rgba px[W * H];
        readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        if (k == 0) expect_samples(px, n, 4), expect_samples(px, n, 28);
        else if (k == 1) {
            expect_px(px, W, 1, 4, {0, 255, 0, 255});
            expect_px(px, W, 30, 13, {0, 255, 0, 255});
            expect_samples(px, n, 10);
            expect_samples(px, n, 24);
        } else
            for (uint32_t i = 0; i < n; ++i)
                check(near(px[4 * W + i * W / n + W / n / 2].r, static_cast<int>(i * 255 / 16), 2), "depth of one sample");
    }
    for (ImagePass& x : ip) free_image_pass(x);
    for (VkPipeline x : p) vkDestroyPipeline(C.dev, x, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyFramebuffer(C.dev, ofb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    vkDestroyRenderPass(C.dev, out, nullptr);
    if (depth) free_image(zs);
    free_image(rt);
    free_image(arr);
    free_image(ms);
}

// Multisampled input attachment read sample by sample in the next subpass, and resolve of a layered framebuffer
void test_ms_input(uint32_t n) {
    static char name[32];
    snprintf(name, sizeof(name), "ms-input-%ux", n);
    g_test = name;
    if (!(C.props.limits.sampledImageColorSampleCounts & n)) return;
    const VkImageUsageFlags u = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT;
    Img ms = make_image(kColorFmt, W, H, u, VK_IMAGE_TILING_OPTIMAL, 0, n);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkAttachmentDescription att[2]{};
    for (uint32_t i = 0; i < 2; ++i) {
        att[i].format = kColorFmt, att[i].samples = static_cast<VkSampleCountFlagBits>(i ? 1u : n);
        att[i].loadOp = att[i].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_CLEAR, att[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        att[i].finalLayout = i ? VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL : VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    }
    const VkAttachmentReference c0{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}, c1{1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const VkAttachmentReference in{0, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkSubpassDescription sp[2]{};
    sp[0].colorAttachmentCount = sp[1].colorAttachmentCount = 1, sp[0].pColorAttachments = &c0, sp[1].pColorAttachments = &c1;
    sp[1].inputAttachmentCount = 1, sp[1].pInputAttachments = &in;
    const VkSubpassDependency dep{0, 1, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                                  VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_ACCESS_INPUT_ATTACHMENT_READ_BIT, VK_DEPENDENCY_BY_REGION_BIT};
    VkRenderPassCreateInfo ci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    ci.attachmentCount = 2, ci.pAttachments = att, ci.subpassCount = 2, ci.pSubpasses = sp, ci.dependencyCount = 1, ci.pDependencies = &dep;
    VkRenderPass rp = VK_NULL_HANDLE;
    check_vk(vkCreateRenderPass(C.dev, &ci, nullptr, &rp), "vkCreateRenderPass input attachment");
    const VkImageView views[2] = {ms.view, rt.view};
    VkFramebuffer fb = make_fb(rp, views, 2);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.samples = n;
    VkPipeline p[16]{};
    for (uint32_t i = 0; i < n; ++i) pd.sample_mask = 1u << i, p[i] = make_pipeline(pd);
    const VkSpecializationMapEntry me{0, 0, 4};
    const VkSpecializationInfo si{1, &me, 4, &n};
    PipeDesc id;
    id.rp = rp, id.subpass = 1, id.fs_spec = &si;
    ImagePass ip = make_image_pass(kSpv_ms_input_frag, sizeof(kSpv_ms_input_frag), VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT, id);
    image_pass_view(ip, VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT, ms.view);
    quad(reinterpret_cast<Vtx*>(G.vb.map), -1, -1, 1, 1, 1, 1, 1);
    begin();
    const VkClearValue cc[2] = {clear_color(0, 0, 0, 0), clear_color(0, 0, 0, 0)};
    begin_pass(rp, fb, cc, 2);
    bind_vb();
    for (uint32_t i = 0; i < n; ++i) {
        float c[4];
        sample_color((i + 1) % n, c);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p[i]);
        push(0, 0, 0, c);
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
    }
    vkCmdNextSubpass(C.cmd, VK_SUBPASS_CONTENTS_INLINE);
    draw_image_pass(ip);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_samples(px, n, 4, 1);
    expect_samples(px, n, 28, 1);
    free_image_pass(ip);
    for (VkPipeline x : p) vkDestroyPipeline(C.dev, x, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    // both layers are cleared and resolved
    const VkImageUsageFlags lu = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    Img la = make_image(kColorFmt, W, H, lu, VK_IMAGE_TILING_OPTIMAL, 0, n, 2), lr = make_image(kColorFmt, W, H, lu, VK_IMAGE_TILING_OPTIMAL, 0, 1, 2);
    rp = make_ms_pass(n, VK_FORMAT_UNDEFINED, true);
    const VkImageView lv[2] = {la.view, lr.view};
    fb = make_fb(rp, lv, 2, 2);
    begin();
    const VkClearValue blue = clear_color(0, 0, 1, 1);
    begin_pass(rp, fb, &blue, 1);
    vkCmdEndRenderPass(C.cmd);
    submit();
    for (uint32_t l = 0; l < 2; ++l) {
        readback(lr, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px, l);
        expect_px(px, W, 4, 4, {0, 0, 255, 255});
    }
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(lr);
    free_image(la);
    free_image(rt);
    free_image(ms);
}

// Alpha to coverage also applies to single-sampled rasterization
void test_alpha_coverage_1x() {
    g_test = "alpha-to-coverage-1x";
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp, pd.alpha_to_coverage = true;
    VkPipeline p = make_pipeline(pd);
    quad(reinterpret_cast<Vtx*>(G.vb.map), -1, -1, 0, 1, 1, 0, 0, 0);
    quad(reinterpret_cast<Vtx*>(G.vb.map) + 6, 0, -1, 1, 1, 1, 0, 0, 1);
    begin();
    const VkClearValue cc = clear_color(0, 0, 1, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdDraw(C.cmd, 12, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 4, {0, 0, 255, 255});
    expect_px(px, W, 28, 28, {255, 0, 0, 255});
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

// Standard sample locations in 1/16 pixel
const uint8_t* sample_pos(uint32_t n) {
    static constexpr uint8_t k2[] = {12, 12, 4, 4}, k4[] = {6, 2, 14, 6, 2, 10, 10, 14};
    static constexpr uint8_t k8[] = {9, 5, 7, 11, 13, 9, 5, 3, 3, 13, 1, 7, 11, 15, 15, 1};
    static constexpr uint8_t k16[] = {9, 9, 7, 5, 5, 10, 12, 7, 3, 6, 10, 13, 13, 11, 11, 3, 6, 14, 8, 1, 4, 2, 2, 12, 0, 8, 15, 4, 14, 15, 1, 0};
    return n == 2 ? k2 : n == 4 ? k4 : n == 8 ? k8 : k16;
}

// SampleId, SamplePosition, SampleMask, sample inputs, interpolateAt*() and minSampleShading, read back sample by sample
void test_sample_shading(uint32_t n) {
    static char name[32];
    snprintf(name, sizeof(name), "sample-shading-%ux", n);
    g_test = name;
    if (!C.features.sampleRateShading || !(C.props.limits.sampledImageColorSampleCounts & n)) {
        printf("[vksuite] no sample rate shading\n");
        return;
    }
    if (!C.props.limits.standardSampleLocations) return;
    const VkImageUsageFlags u = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    Img ms = make_image(kColorFmt, W, H, u, VK_IMAGE_TILING_OPTIMAL, 0, n);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_ms_pass(n, VK_FORMAT_UNDEFINED, false), out = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &ms.view, 1), ofb = make_fb(out, &rt.view, 1);
    VkShaderModule vs = MODULE(kSpv_sample_vert), fs[3] = {MODULE(kSpv_sample_frag), MODULE(kSpv_interp_frag), MODULE(kSpv_coord_frag)};
    const VkDescriptorType type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    PipeDesc od;
    od.rp = out;
    ImagePass ip = make_image_pass(kSpv_ms_fetch_frag, sizeof(kSpv_ms_fetch_frag), type, od);
    image_pass_view(ip, type, ms.view);
    const VkSpecializationMapEntry me{0, 0, 4};
    const VkSpecializationInfo si{1, &me, 4, &n};
    const uint8_t* pos = sample_pos(n);
    constexpr float kEdge = 31.4f; // the last row is covered partially
    const float y1 = kEdge / 16.0f - 1.0f, v[12] = {-1, -1, 1, -1, 1, y1, -1, -1, 1, y1, -1, y1};
    memcpy(G.vb.map, v, sizeof(v));
    for (uint32_t k = 0; k < 4; ++k) { // coord.frag without and with minSampleShading
        PipeDesc pd;
        pd.vs = vs, pd.fs = fs[k < 2 ? k : 2], pd.layout = G.push_layout, pd.rp = rp, pd.samples = n, pd.color_input = false;
        pd.sample_shading = k == 3, pd.fs_spec = k < 2 ? &si : nullptr;
        VkPipeline p = make_pipeline(pd);
        begin();
        const VkClearValue cc = clear_color(0, 0, 1, 0);
        begin_pass(rp, fb, &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
        bind_vb();
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
        barrier(ms, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        begin_pass(out, ofb, &cc, 1);
        draw_image_pass(ip);
        vkCmdEndRenderPass(C.cmd);
        submit();
        Rgba px[W * H];
        readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        auto at = [](int x, int y, int b) { // 1/16 pixel
            auto c = [](int s) { return static_cast<uint8_t>((s * 255 + 8) / 16); };
            return Rgba{c(x), c(y), static_cast<uint8_t>(b), 255};
        };
        const Rgba clear{0, 0, 255, 0}, white{255, 255, 255, 255};
        uint32_t bad[8]{};
        for (uint32_t y = 0; y < H; ++y)
            for (uint32_t x = 0; x < W; ++x) {
                const uint32_t i = x * n / W, band = y / 4, o = x & (n - 1), m = x & 15; // i: sample shown here
                const int sx = pos[2 * i], sy = pos[2 * i + 1];
                const Rgba g = px[y * W + x];
                Rgba want = clear;
                if (y + 1 == H && static_cast<float>(sy) >= 16 * (kEdge - 31)) {
                    // not covered
                } else if (k >= 2) {
                    want = k == 2 ? at(8, 8, 0) : at(sx, sy, 0);
                } else if (band == 7) { // anywhere in the covered part of the pixel
                    const int lim = y + 1 == H ? 104 : 256;
                    bad[band] += !(g.b == 255 && g.a == 255 && g.g <= lim);
                    continue;
                } else if (k == 0) {
                    const uint32_t j = n - 1 - i;
                    want = band == 0 ? at(sx, sy, static_cast<int>(i * 255 / 16)) : band == 3 ? at(pos[2 * j], pos[2 * j + 1], 255)
                         : band == 5 ? (0x5 >> i & 1 ? white : clear) : band == 6 ? Rgba{255, 255, 0, 255} : at(sx, sy, 255);
                } else if (band == 6) { // at least the sample itself, none outside the pixel
                    const uint32_t mask = g.r | static_cast<uint32_t>(g.g) << 8;
                    bad[band] += !(mask >> i & 1) || mask >> n || g.a != 255;
                    continue;
                } else {
                    want = band == 0 ? at(pos[2 * o], pos[2 * o + 1], 255) : band == 1 ? at(pos[2], pos[3], 255) : band == 2 ? at(12, 2, 255)
                         : band == 3 ? at(static_cast<int>(m), static_cast<int>(15 - m), 255) : band == 4 ? at(8, 8, 255) : o == i ? white : clear;
                }
                const bool ok = near(g.r, want.r, 3) && near(g.g, want.g, 3) && near(g.b, want.b, 3) && near(g.a, want.a, 3);
                if (!ok && !bad[band]++) expect_px(px, W, x, y, want, 3);
            }
        static constexpr const char* kWhat[4][8] = {
            {"gl_SamplePosition, gl_SampleID", "gl_FragCoord, gl_SampleMaskIn", "sample in", "interpolateAtSample", "interpolateAtOffset",
             "gl_SampleMask", "derivatives", "interpolateAtCentroid"},
            {"interpolateAtSample", "interpolateAtSample of an array", "interpolateAtOffset", "interpolateAtOffset dynamic", "gl_FragCoord",
             "gl_SampleMask", "gl_SampleMaskIn", "interpolateAtCentroid"},
            {"pixel centres"}, {"minSampleShading"}};
        for (uint32_t b = 1; k >= 2 && b < 8; ++b) bad[0] += bad[b];
        for (uint32_t b = 0; b < (k < 2 ? 8u : 1u); ++b) check(!bad[b], k < 2 ? kWhat[k][b] : kWhat[k][0]);
        vkDestroyPipeline(C.dev, p, nullptr);
    }
    free_image_pass(ip);
    for (VkShaderModule m : fs) vkDestroyShaderModule(C.dev, m, nullptr);
    vkDestroyShaderModule(C.dev, vs, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyFramebuffer(C.dev, ofb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    vkDestroyRenderPass(C.dev, out, nullptr);
    free_image(rt);
    free_image(ms);
}

void test_multisample() {
    test_ms_limits();
    test_alpha_coverage_1x();
    for (uint32_t n : kCounts) {
        if (!(C.props.limits.framebufferColorSampleCounts & n)) continue;
        test_ms_resolve(n);
        test_ms_fetch(n);
        test_ms_input(n);
        test_sample_shading(n);
    }
    test_stencil_sampling(1);
    test_stencil_sampling(4);
}

// --- Geometry shaders ---

VkPipelineLayout empty_layout() {
    VkPipelineLayoutCreateInfo ci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    VkPipelineLayout l = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &ci, nullptr, &l);
    return l;
}

void test_gs_limits() {
    g_test = "geometry-limits";
    const VkPhysicalDeviceLimits& l = C.props.limits;
    if (!C.features.geometryShader) {
        printf("[vksuite] no geometry shaders\n");
        return;
    }
    check(l.maxGeometryShaderInvocations >= 32, "maxGeometryShaderInvocations >= 32");
    check(l.maxGeometryInputComponents >= 64 && l.maxGeometryOutputComponents >= 64, "geometry components >= 64");
    check(l.maxGeometryOutputVertices >= 256, "maxGeometryOutputVertices >= 256");
    check(l.maxGeometryTotalOutputComponents >= 1024, "maxGeometryTotalOutputComponents >= 1024");
}

// Draws n vertices of G.vb through a pipeline of three stages and reads the target back
struct GsDraw {
    Img rt;
    VkRenderPass rp;
    VkFramebuffer fb;
};

GsDraw make_gs_draw() {
    GsDraw g;
    g.rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    g.rp = make_pass(1, VK_FORMAT_UNDEFINED), g.fb = make_fb(g.rp, &g.rt.view, 1);
    return g;
}

void gs_begin(const GsDraw& g, VkPipeline p) {
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(g.rp, g.fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
}

void gs_end(const GsDraw& g, Rgba* px) {
    vkCmdEndRenderPass(C.cmd);
    submit();
    readback(g.rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
}

void free_gs_draw(GsDraw& g) {
    vkDestroyFramebuffer(C.dev, g.fb, nullptr);
    vkDestroyRenderPass(C.dev, g.rp, nullptr);
    free_image(g.rt);
}

// Points expanded to quads, with push constants and a uniform buffer of the geometry stage
void test_gs_quads() {
    g_test = "geometry-quads";
    GsDraw g = make_gs_draw();
    VkShaderModule vs = MODULE(kSpv_gs_adj_vert), gs = MODULE(kSpv_gs_quad_geom), fs = MODULE(kSpv_gs_color_frag);
    const VkDescriptorSetLayoutBinding lb{0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_GEOMETRY_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 1, lci.pBindings = &lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl);
    const VkPushConstantRange pcr{VK_SHADER_STAGE_GEOMETRY_BIT, 32, 8};
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl, plci.pushConstantRangeCount = 1, plci.pPushConstantRanges = &pcr;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set), "vkAllocateDescriptorSets");
    Buf ub = make_buffer(16, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT);
    const float tint[4] = {1, 0.5f, 1, 1};
    memcpy(ub.map, tint, sizeof(tint));
    const VkDescriptorBufferInfo bi{ub.buf, 0, 16};
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = set, w.descriptorCount = 1, w.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, w.pBufferInfo = &bi;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
    PipeDesc pd;
    pd.vs = vs, pd.gs = gs, pd.fs = fs, pd.layout = layout, pd.rp = g.rp, pd.topo = VK_PRIMITIVE_TOPOLOGY_POINT_LIST;
    VkPipeline p = make_pipeline(pd);
    const Vtx v[3] = {{-1, -1, 1, 1, 0, 1}, {0, -1, 0, 0, 1, 1}, {-1, 0, 1, 1, 1, 1}};
    memcpy(G.vb.map, v, sizeof(v));
    gs_begin(g, p);
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
    const float size[2] = {0.5f, 1.0f};
    vkCmdPushConstants(C.cmd, layout, VK_SHADER_STAGE_GEOMETRY_BIT, 32, 8, size);
    vkCmdDraw(C.cmd, 3, 1, 0, 0);
    Rgba px[W * H];
    gs_end(g, px);
    expect_px(px, W, 0, 0, {255, 128, 0, 255});
    expect_px(px, W, 7, 15, {255, 128, 0, 255});
    expect_px(px, W, 8, 8, {0, 0, 0, 255});
    expect_px(px, W, 16, 0, {0, 0, 255, 255});
    expect_px(px, W, 23, 15, {0, 0, 255, 255});
    expect_px(px, W, 24, 15, {0, 0, 0, 255});
    expect_px(px, W, 4, 20, {255, 128, 255, 255});
    expect_px(px, W, 20, 20, {0, 0, 0, 255});
    vkDestroyPipeline(C.dev, p, nullptr);
    free_buffer(ub);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    const VkShaderModule mods[3] = {vs, gs, fs};
    for (VkShaderModule m : mods) vkDestroyShaderModule(C.dev, m, nullptr);
    free_gs_draw(g);
}

// Adjacency, points of a size of their own, and clip distances with strips
void test_gs_prims() {
    g_test = "geometry-adjacency";
    GsDraw g = make_gs_draw();
    VkPipelineLayout layout = empty_layout();
    VkShaderModule m[5] = {MODULE(kSpv_gs_adj_vert), MODULE(kSpv_gs_adj_geom), MODULE(kSpv_gs_clip_vert), MODULE(kSpv_gs_clip_geom),
                           MODULE(kSpv_gs_color_frag)};
    Rgba px[W * H];
    PipeDesc pd;
    pd.fs = m[4], pd.layout = layout, pd.rp = g.rp;
    if (C.features.shaderTessellationAndGeometryPointSize) {
        pd.vs = m[0], pd.gs = m[1], pd.topo = VK_PRIMITIVE_TOPOLOGY_LINE_LIST_WITH_ADJACENCY;
        VkPipeline p = make_pipeline(pd);
        // pixel centres (4.5, 4.5), (12.5, 4.5), (20.5, 4.5), (28.5, 4.5) and a row below with the last vertex dropped
        Vtx v[8];
        for (uint32_t i = 0; i < 8; ++i) {
            const uint32_t k = i & 3;
            v[i] = {(4.5f + 8.0f * static_cast<float>(k)) / 16.0f - 1.0f, i < 4 ? 4.5f / 16.0f - 1.0f : 20.5f / 16.0f - 1.0f,
                    k == 0 ? 1.0f : 0.0f, k == 1 ? 1.0f : 0.0f, k == 2 ? 1.0f : 0.0f, i == 7 ? 0.0f : 1.0f};
        }
        memcpy(G.vb.map, v, sizeof(v));
        gs_begin(g, p);
        vkCmdDraw(C.cmd, 8, 1, 0, 0);
        gs_end(g, px);
        expect_px(px, W, 4, 4, {0, 0, 0, 255});
        expect_px(px, W, 12, 4, {0, 0, 255, 255});
        expect_px(px, W, 14, 6, {0, 0, 255, 255});
        expect_px(px, W, 16, 4, {0, 0, 0, 255});
        expect_px(px, W, 20, 4, {0, 255, 0, 255});
        expect_px(px, W, 28, 4, {255, 0, 0, 255});
        expect_px(px, W, 12, 20, {0, 0, 255, 255});
        expect_px(px, W, 28, 20, {0, 0, 0, 255});
        vkDestroyPipeline(C.dev, p, nullptr);
    }
    g_test = "geometry-clip-strips";
    if (C.features.shaderClipDistance) {
        pd.vs = m[2], pd.gs = m[3], pd.topo = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST, pd.color_input = false;
        VkPipeline p = make_pipeline(pd);
        // outline through pixel centres: bottom edge y = 4.5, right edge x = 28.5, left edge x = 4.5 is clipped by x >= 0
        const float lo = 4.5f / 16.0f - 1.0f, hi = 28.5f / 16.0f - 1.0f;
        const float pos[6] = {lo, lo, hi, lo, hi, hi};
        memcpy(G.vb.map, pos, sizeof(pos));
        gs_begin(g, p);
        vkCmdDraw(C.cmd, 3, 1, 0, 0);
        gs_end(g, px);
        expect_px(px, W, 8, 4, {0, 0, 0, 255});    // x < 0
        expect_px(px, W, 20, 4, {255, 0, 0, 255}); // first edge
        expect_px(px, W, 28, 8, {0, 255, 0, 255}); // second edge
        expect_px(px, W, 28, 24, {0, 0, 0, 255});  // y > 0
        expect_px(px, W, 20, 20, {0, 0, 0, 255});  // third edge
        vkDestroyPipeline(C.dev, p, nullptr);
    }
    for (VkShaderModule x : m) vkDestroyShaderModule(C.dev, x, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    free_gs_draw(g);
}

// 32 invocations with a strip of 32 vertices each, emitted in a loop
void test_gs_rows() {
    g_test = "geometry-rows";
    GsDraw g = make_gs_draw();
    VkPipelineLayout layout = empty_layout();
    VkShaderModule m[3] = {MODULE(kSpv_gs_adj_vert), MODULE(kSpv_gs_rows_geom), MODULE(kSpv_gs_color_frag)};
    PipeDesc pd;
    pd.vs = m[0], pd.gs = m[1], pd.fs = m[2], pd.layout = layout, pd.rp = g.rp, pd.topo = VK_PRIMITIVE_TOPOLOGY_POINT_LIST;
    VkPipeline p = make_pipeline(pd);
    const Vtx v{0, 0, 1, 1, 1, 1};
    memcpy(G.vb.map, &v, sizeof(v));
    gs_begin(g, p);
    vkCmdDraw(C.cmd, 1, 1, 0, 0);
    Rgba px[W * H];
    gs_end(g, px);
    uint32_t bad = 0;
    for (uint32_t y = 0; y < H; ++y)
        for (uint32_t x = 0; x < W; ++x) {
            const Rgba& c = px[y * W + x];
            const int green = static_cast<int>((2 * x + 1) * 255 / 64), off = c.g - green;
            bad += x < 30 ? c.r != y * 8 || c.b != 255 || off < -1 || off > 1 : c.r || c.g || c.b;
        }
    char msg[48];
    snprintf(msg, sizeof(msg), "%u pixels wrong", bad);
    check(!bad, msg);
    vkDestroyPipeline(C.dev, p, nullptr);
    for (VkShaderModule x : m) vkDestroyShaderModule(C.dev, x, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    free_gs_draw(g);
}

// Four invocations draw to layers 1 to 4 of an image, then a second subpass reads them as a layered input attachment
void test_gs_layers() {
    g_test = "geometry-layers";
    const VkImageUsageFlags u = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    Img rt[2] = {make_image(kColorFmt, W, H, u | VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT, VK_IMAGE_TILING_OPTIMAL, 0, 1, 6),
                 make_image(kColorFmt, W, H, u, VK_IMAGE_TILING_OPTIMAL, 0, 1, 6)};
    VkImageView views[2]{};
    VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    vi.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY, vi.format = kColorFmt, vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 1, 4};
    for (uint32_t i = 0; i < 2; ++i) vi.image = rt[i].img, check_vk(vkCreateImageView(C.dev, &vi, nullptr, &views[i]), "layer view");
    VkAttachmentDescription att[2]{};
    for (VkAttachmentDescription& a : att) {
        a.format = kColorFmt, a.samples = VK_SAMPLE_COUNT_1_BIT, a.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        a.storeOp = VK_ATTACHMENT_STORE_OP_STORE, a.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        a.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        a.initialLayout = a.finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    }
    const VkAttachmentReference c0{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL}, c1{1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    const VkAttachmentReference in{0, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkSubpassDescription sp[2]{};
    sp[0].colorAttachmentCount = sp[1].colorAttachmentCount = 1, sp[0].pColorAttachments = &c0, sp[1].pColorAttachments = &c1;
    sp[1].inputAttachmentCount = 1, sp[1].pInputAttachments = &in;
    const VkSubpassDependency dep{0, 1, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                                  VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_ACCESS_INPUT_ATTACHMENT_READ_BIT, VK_DEPENDENCY_BY_REGION_BIT};
    VkRenderPassCreateInfo ci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
    ci.attachmentCount = 2, ci.pAttachments = att, ci.subpassCount = 2, ci.pSubpasses = sp, ci.dependencyCount = 1, ci.pDependencies = &dep;
    VkRenderPass rp = VK_NULL_HANDLE;
    check_vk(vkCreateRenderPass(C.dev, &ci, nullptr, &rp), "vkCreateRenderPass layered");
    VkFramebuffer fb = make_fb(rp, views, 2, 4);
    VkShaderModule m[3] = {MODULE(kSpv_gs_layer_vert), MODULE(kSpv_gs_layer_geom), MODULE(kSpv_gs_layer_frag)};
    VkPipelineLayout layout = empty_layout();
    PipeDesc pd;
    pd.vs = m[0], pd.gs = m[1], pd.fs = m[2], pd.layout = layout, pd.rp = rp, pd.color_input = false;
    VkPipeline p = make_pipeline(pd);
    PipeDesc id;
    id.rp = rp, id.subpass = 1, id.gs = m[1];
    ImagePass ip = make_image_pass(kSpv_gs_input_frag, sizeof(kSpv_gs_input_frag), VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT, id, m[0]);
    image_pass_view(ip, VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT, views[0]);
    const float pos[12] = {-1, -1, 0, -1, -1, 1, 1, 1, 0, 1, 1, -1}; // two triangles with a gap in between
    memcpy(G.vb.map, pos, sizeof(pos));
    begin();
    for (const Img& i : rt) {
        barrier(i, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
        const VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 6};
        const VkClearColorValue white = clear_color(1, 1, 1, 1).color;
        vkCmdClearColorImage(C.cmd, i.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &white, 1, &all);
        barrier(i, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
    }
    const VkClearValue cc[2] = {clear_color(0, 0, 0.2f, 0), clear_color(0, 0, 0, 0)};
    begin_pass(rp, fb, cc, 2);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdNextSubpass(C.cmd, VK_SUBPASS_CONTENTS_INLINE);
    draw_image_pass(ip);
    vkCmdEndRenderPass(C.cmd);
    submit();
    for (uint32_t l = 0; l < 6; ++l) {
        Rgba px[2][W * H];
        for (uint32_t i = 0; i < 2; ++i) readback(rt[i], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px[i], l);
        if (l == 0 || l == 5) {
            for (const Rgba* q : px) expect_px(q, W, 2, 2, {255, 255, 255, 255});
            continue;
        }
        const uint8_t inv = static_cast<uint8_t>(l - 1), r = inv & 1 ? 0 : 255, gr = inv & 1 ? 255 : 0;
        expect_px(px[0], W, 2, 2, {r, gr, inv, static_cast<uint8_t>(inv * 10)}, 0);
        expect_px(px[0], W, 29, 29, {r, gr, static_cast<uint8_t>(4 + inv), static_cast<uint8_t>(inv * 10)}, 0);
        expect_px(px[0], W, 16, 16, {0, 0, 51, 0});
        expect_px(px[1], W, 2, 2, {gr, r, inv, static_cast<uint8_t>(inv * 10)}, 0);
        expect_px(px[1], W, 29, 29, {gr, r, static_cast<uint8_t>(4 + inv), static_cast<uint8_t>(inv * 10)}, 0);
        expect_px(px[1], W, 16, 16, {0, 0, 51, 0});
    }
    free_image_pass(ip);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    for (VkShaderModule x : m) vkDestroyShaderModule(C.dev, x, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    for (VkImageView x : views) vkDestroyImageView(C.dev, x, nullptr);
    for (Img& i : rt) free_image(i);
}

// Sixteen viewports of 8 x 8 pixels; the odd ones have a scissor of half the width
struct Views {
    VkViewport vp[16];
    VkRect2D sc[16];
};

void make_views(Views& v, bool mirrored) {
    for (uint32_t i = 0; i < 16; ++i) {
        const uint32_t at = mirrored ? 15 - i : i, x = at % 4 * 8, y = at / 4 * 8;
        v.vp[i] = {static_cast<float>(x), static_cast<float>(y), 8, 8, static_cast<float>(i) / 16.0f, static_cast<float>(i + 1) / 16.0f};
        v.sc[i] = {{0, 0}, {W, H}};
        if (i & 1) v.sc[i] = {{static_cast<int32_t>(x), static_cast<int32_t>(y)}, {4, 8}};
    }
}

void check_views(const Rgba* px, bool mirrored, uint32_t layer) {
    for (uint32_t i = 0; i < 16; ++i) {
        const uint32_t at = mirrored ? 15 - i : i, x = at % 4 * 8, y = at / 4 * 8;
        const uint8_t l = static_cast<uint8_t>(layer * 50), id = static_cast<uint8_t>(i * 10);
        const uint8_t z = static_cast<uint8_t>((static_cast<float>(i) + 0.5f) / 16.0f * 255.0f + 0.5f);
        const uint32_t col[4] = {0, 3, 4, 7};
        for (uint32_t c : col) {
            const uint8_t a = static_cast<uint8_t>((static_cast<float>(c) + 0.5f) / 8.0f * 255.0f + 0.5f);
            const bool cut = (i & 1) && c >= 4;
            expect_px(px, W, x + c, y + (c & 1 ? 7 : 0), cut ? Rgba{0, 0, 0, 255} : Rgba{id, z, l, a});
        }
    }
}

// A triangle larger than all viewports, which clip it, in the viewport of each geometry shader invocation
void test_viewports() {
    g_test = "multi-viewport";
    check(C.props.limits.maxViewports >= 16, "maxViewports >= 16");
    GsDraw g = make_gs_draw();
    VkShaderModule m[3] = {MODULE(kSpv_viewport_vert), MODULE(kSpv_viewport_geom), MODULE(kSpv_viewport_frag)};
    VkPipelineLayout layout = empty_layout();
    const float pos[6] = {-3, -3, 5, -3, -3, 5};
    memcpy(G.vb.map, pos, sizeof(pos));
    for (uint32_t dynamic = 0; dynamic < 2; ++dynamic) {
        Views v;
        make_views(v, dynamic);
        PipeDesc pd;
        pd.vs = m[0], pd.gs = m[1], pd.fs = m[2], pd.layout = layout, pd.rp = g.rp, pd.color_input = false;
        pd.viewports = v.vp, pd.scissors = v.sc, pd.nviewports = 16, pd.dynamic_viewports = dynamic;
        VkPipeline p = make_pipeline(pd);
        gs_begin(g, p);
        if (dynamic) { // in pieces, out of order
            vkCmdSetViewport(C.cmd, 7, 9, v.vp + 7), vkCmdSetViewport(C.cmd, 0, 7, v.vp);
            vkCmdSetScissor(C.cmd, 3, 13, v.sc + 3), vkCmdSetScissor(C.cmd, 0, 3, v.sc);
        }
        vkCmdDraw(C.cmd, 3, 1, 0, 0);
        Rgba px[W * H];
        gs_end(g, px);
        check_views(px, dynamic, 0);
        vkDestroyPipeline(C.dev, p, nullptr);
    }
    for (VkShaderModule x : m) vkDestroyShaderModule(C.dev, x, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    free_gs_draw(g);
}

// VK_EXT_shader_viewport_index_layer: the vertex shader selects the viewport and the layer
void test_viewport_layer() {
    g_test = "viewport-index-layer";
    constexpr uint32_t kLayers = 3;
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT, VK_IMAGE_TILING_OPTIMAL,
                        0, 1, kLayers);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1, kLayers);
    VkShaderModule m[2] = {MODULE(kSpv_viewport_layer_vert), MODULE(kSpv_viewport_frag)};
    VkPipelineLayout layout = empty_layout();
    Views v;
    make_views(v, true);
    PipeDesc pd;
    pd.vs = m[0], pd.fs = m[1], pd.layout = layout, pd.rp = rp, pd.color_input = false;
    pd.viewports = v.vp, pd.scissors = v.sc, pd.nviewports = 16;
    VkPipeline p = make_pipeline(pd);
    const float pos[6] = {-3, -3, 5, -3, -3, 5};
    memcpy(G.vb.map, pos, sizeof(pos));
    begin();
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    vkCmdDraw(C.cmd, 3, 16 * kLayers, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    for (uint32_t l = 0; l < kLayers; ++l) {
        Rgba px[W * H];
        readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px, l);
        check_views(px, true, l);
    }
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    for (VkShaderModule x : m) vkDestroyShaderModule(C.dev, x, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

void test_geometry() {
    test_gs_limits();
    if (!C.features.multiViewport) printf("[vksuite] no multiple viewports\n");
    else if (C.viewport_layer) test_viewport_layer();
    if (!C.features.geometryShader) return;
    if (C.features.multiViewport) test_viewports();
    test_gs_quads();
    test_gs_prims();
    test_gs_rows();
    test_gs_layers();
}

// --- Tessellation ---

void test_tess_limits() {
    g_test = "tessellation-limits";
    const VkPhysicalDeviceLimits& l = C.props.limits;
    check(l.maxTessellationGenerationLevel >= 64 && l.maxTessellationPatchSize >= 32, "levels >= 64, patches of 32 vertices");
    check(l.maxTessellationControlPerVertexInputComponents >= 64 && l.maxTessellationControlPerVertexOutputComponents >= 64,
          "control components >= 64");
    check(l.maxTessellationControlPerPatchOutputComponents >= 120, "patch components >= 120");
    check(l.maxTessellationControlTotalOutputComponents >= 2048, "total control components >= 2048");
    check(l.maxTessellationEvaluationInputComponents >= 64 && l.maxTessellationEvaluationOutputComponents >= 64,
          "evaluation components >= 64");
}

struct TessRun {
    GsDraw g;
    VkPipelineLayout layout;
    VkShaderModule vs, tcs, fs;
};

// One draw of nv vertices in patches of four with the levels outer[4], inner[2]
void tess_draw(const TessRun& t, VkPipeline p, const float* levels, uint32_t nv, Rgba* px) {
    gs_begin(t.g, p);
    vkCmdPushConstants(C.cmd, t.layout, VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT, 0, 24, levels);
    vkCmdDraw(C.cmd, nv, 1, 0, 0);
    gs_end(t.g, px);
}

void fill_quad(float lo, float hi, const float* rgb, Vtx* v) {
    const float at[4][2] = {{lo, lo}, {hi, lo}, {hi, hi}, {lo, hi}};
    for (uint32_t i = 0; i < 4; ++i) v[i] = {at[i][0] / 16 - 1, at[i][1] / 16 - 1, rgb[0], rgb[1], rgb[2], 1};
}

// Every domain point of quads and triangles as a pixel, where integral levels put it on one
void test_tess_points(const TessRun& t) {
    struct Case {
        const uint32_t* code;
        size_t size;
        const char* name;
        float level[6];
        uint32_t points; // distinct domain points
    };
    static constexpr Case kCases[] = {
        {kSpv_tess_pt_quad_tese, sizeof(kSpv_tess_pt_quad_tese), "tessellation-quads-equal", {6, 3, 2, 4, 4, 3}, 6 + 3 + 2 + 4 + 6},
        {kSpv_tess_pt_quad_tese, sizeof(kSpv_tess_pt_quad_tese), "tessellation-quads-rounded", {5.2f, 2.5f, 1.1f, 3.9f, 3.1f, 2.01f}, 21},
        {kSpv_tess_pt_odd_tese, sizeof(kSpv_tess_pt_odd_tese), "tessellation-quads-odd", {3, 1, 3, 3, 3, 3}, 3 + 1 + 3 + 3 + 4},
        {kSpv_tess_pt_even_tese, sizeof(kSpv_tess_pt_even_tese), "tessellation-quads-even", {6, 4, 2, 2, 4, 6}, 6 + 4 + 2 + 2 + 15},
        {kSpv_tess_pt_tri_tese, sizeof(kSpv_tess_pt_tri_tese), "tessellation-triangles", {4, 4, 4, 4, 4, 4}, 12 + 6 + 1},
        {kSpv_tess_pt_tri_tese, sizeof(kSpv_tess_pt_tri_tese), "tessellation-triangles-outer", {2, 6, 3, 0, 1, 0}, 2 + 6 + 3 + 1},
        {kSpv_tess_pt_tri_tese, sizeof(kSpv_tess_pt_tri_tese), "tessellation-dropped", {4, 0, 4, 4, 4, 4}, 0},
    };
    for (const Case& k : kCases) {
        g_test = k.name;
        VkShaderModule te = module(k.code, k.size);
        PipeDesc pd;
        pd.vs = t.vs, pd.tcs = t.tcs, pd.tes = te, pd.fs = t.fs, pd.layout = t.layout, pd.rp = t.g.rp;
        pd.topo = VK_PRIMITIVE_TOPOLOGY_PATCH_LIST, pd.patch = 4;
        VkPipeline p = make_pipeline(pd);
        Rgba px[W * H];
        tess_draw(t, p, k.level, 4, px);
        const bool tri = k.code == kSpv_tess_pt_tri_tese;
        uint32_t lit = 0, off = 0, edge[3] = {}; // pixels on u = 0, v = 0 and w = 0 or u = 1
        for (uint32_t y = 0; y < H; ++y)
            for (uint32_t x = 0; x < W; ++x) {
                const Rgba& c = px[y * W + x];
                if (!c.r && !c.g && !c.b) continue;
                const int i = static_cast<int>(x) - 4, j = static_cast<int>(y) - 4;
                ++lit, edge[0] += !i, edge[1] += !j, edge[2] += tri ? i + j == 24 : i == 24;
                const int w = tri ? 24 - i - j : 0;
                const bool in = i >= 0 && j >= 0 && i <= 24 && j <= 24 && w >= 0;
                // the pixel nearest to the point, half a pixel away from it at most
                off += !in || !near(c.r, static_cast<uint8_t>(i * 255 / 24), 6) || !near(c.g, static_cast<uint8_t>(j * 255 / 24), 6) ||
                       !near(c.b, static_cast<uint8_t>(w * 255 / 24), 11);
            }
        // (0, 0) itself is black for quads
        const uint32_t want = k.points && !tri ? k.points - 1 : k.points;
        char msg[96];
        snprintf(msg, sizeof(msg), "%u points, not %u; %u with a wrong coordinate", lit, want, off);
        check(lit == want && !off, msg);
        if (k.points) {
            auto up = [](float f) { return static_cast<uint32_t>(f) + (f > static_cast<float>(static_cast<uint32_t>(f))); };
            const uint32_t o = !tri;
            snprintf(msg, sizeof(msg), "%u, %u and %u points on the outer edges", edge[0] + o, edge[1] + o, edge[2]);
            check(edge[0] + o == up(k.level[0]) + 1 && edge[1] + o == up(k.level[1]) + 1 && edge[2] == up(k.level[2]) + 1, msg);
        }
        if (k.code == kSpv_tess_pt_quad_tese) {
            expect_px(px, W, 8, 28, {0, 0, 0, 255}); // the edge v = 1 has 4 segments, not 6
            expect_px(px, W, 10, 28, {64, 255, 0, 255}, 1);
            expect_px(px, W, 10, 12, {64, 85, 0, 255}, 1); // inner points (1, 1) and (3, 2)
            expect_px(px, W, 22, 20, {191, 170, 0, 255}, 1);
            expect_px(px, W, 28, 16, {255, 128, 0, 255}, 1);
        }
        vkDestroyPipeline(C.dev, p, nullptr);
        vkDestroyShaderModule(C.dev, te, nullptr);
    }
}

// Triangles with fractional levels cover each pixel of the patch once, and face as the vertex order says
void test_tess_fill(const TessRun& t) {
    struct Case {
        const uint32_t* code;
        size_t size;
        const char* name;
        bool cw; // a patch with corners in clockwise order on the screen
    };
    static constexpr Case kCases[] = {
        {kSpv_tess_fill_tri_tese, sizeof(kSpv_tess_fill_tri_tese), "tessellation-fill-triangles", false},
        {kSpv_tess_fill_quad_tese, sizeof(kSpv_tess_fill_quad_tese), "tessellation-fill-quads", true},
    };
    static constexpr float kLevels[][6] = {{1, 1, 1, 1, 1, 1}, {3.3f, 7.9f, 2.2f, 5, 4.4f, 9.1f}, {64, 17.5f, 33, 2, 21, 64}, {1, 12, 5, 1, 1, 1.5f}};
    for (const Case& k : kCases) {
        g_test = k.name;
        VkShaderModule te = module(k.code, k.size);
        const bool tri = k.code == kSpv_tess_fill_tri_tese;
        PipeDesc pd;
        pd.vs = t.vs, pd.tcs = t.tcs, pd.tes = te, pd.fs = t.fs, pd.layout = t.layout, pd.rp = t.g.rp;
        pd.topo = VK_PRIMITIVE_TOPOLOGY_PATCH_LIST, pd.patch = 4;
        pd.blend = true, pd.dst = VK_BLEND_FACTOR_ONE;
        pd.cull = VK_CULL_MODE_BACK_BIT, pd.front = k.cw ? VK_FRONT_FACE_CLOCKWISE : VK_FRONT_FACE_COUNTER_CLOCKWISE;
        VkPipeline front = make_pipeline(pd);
        pd.cull = VK_CULL_MODE_FRONT_BIT;
        VkPipeline back = make_pipeline(pd);
        const float rgb[3] = {80 / 255.0f, 40 / 255.0f, 20 / 255.0f};
        Vtx v[4];
        fill_quad(4, 28, rgb, v);
        if (tri) { // (u, v) = (1, 0), (0, 1), (0, 0): the x axis is u and y is v
            const Vtx o = v[0], x = v[1], y = v[3];
            v[0] = x, v[1] = y, v[2] = o;
        }
        memcpy(G.vb.map, v, sizeof(v));
        for (const auto& lv : kLevels) {
            Rgba px[W * H];
            tess_draw(t, front, lv, 4, px);
            uint32_t bad = 0;
            for (uint32_t y = 0; y < H; ++y)
                for (uint32_t x = 0; x < W; ++x) {
                    if (tri && x + y == 31) continue; // centres on the long edge
                    const bool in = x >= 4 && y >= 4 && x < 28 && y < 28 && (!tri || x + y < 31);
                    const Rgba& c = px[y * W + x];
                    bad += in ? !near(c.r, 80, 1) || !near(c.g, 40, 1) || !near(c.b, 20, 1) : c.r || c.g || c.b;
                }
            char msg[64];
            snprintf(msg, sizeof(msg), "%u pixels wrong with levels %.1f, %.1f, ...", bad, static_cast<double>(lv[0]), static_cast<double>(lv[1]));
            check(!bad, msg);
            tess_draw(t, back, lv, 4, px);
            bad = 0;
            for (const Rgba& c : px) bad += c.r != 0;
            check(!bad, "triangles with the wrong vertex order");
        }
        vkDestroyPipeline(C.dev, front, nullptr);
        vkDestroyPipeline(C.dev, back, nullptr);
        vkDestroyShaderModule(C.dev, te, nullptr);
    }
}

void test_tess_lines(const TessRun& t) {
    g_test = "tessellation-isolines";
    VkShaderModule te = MODULE(kSpv_tess_lines_tese);
    PipeDesc pd;
    pd.vs = t.vs, pd.tcs = t.tcs, pd.tes = te, pd.fs = t.fs, pd.layout = t.layout, pd.rp = t.g.rp;
    pd.topo = VK_PRIMITIVE_TOPOLOGY_PATCH_LIST, pd.patch = 4;
    VkPipeline p = make_pipeline(pd);
    const float level[6] = {4, 3, 0, 0, 0, 0};
    Rgba px[W * H];
    tess_draw(t, p, level, 4, px);
    for (uint32_t i = 0; i < 4; ++i) {
        const uint8_t g = static_cast<uint8_t>(i * 64);
        expect_px(px, W, 5, 4 + 6 * i, {255, g, 255, 255}, 1);
        expect_px(px, W, 16, 4 + 6 * i, {255, g, 255, 255}, 1);
        expect_px(px, W, 26, 4 + 6 * i, {255, g, 255, 255}, 1);
        expect_px(px, W, 16, 7 + 6 * i, {0, 0, 0, 255});
    }
    expect_px(px, W, 16, 28, {0, 0, 0, 255}); // no line at v = 1
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyShaderModule(C.dev, te, nullptr);
}

// Outputs read after barriers, patch outputs, uniform buffers of both stages, an indexed draw of several patches
void test_tess_patch(const TessRun& t) {
    g_test = "tessellation-patch-data";
    VkShaderModule tc = MODULE(kSpv_tess_patch_tesc), te = MODULE(kSpv_tess_patch_tese);
    const VkDescriptorSetLayoutBinding lb[2] = {
        {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT, nullptr}};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 2, lci.pBindings = lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl);
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 2};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set), "vkAllocateDescriptorSets");
    Buf ub = make_buffer(512, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT), ib = make_buffer(64, VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    const float level[4] = {5, 5, 5, 5}, scale[4] = {0.5f, 1, 1, 1};
    memcpy(ub.map, level, 16), memcpy(static_cast<uint8_t*>(ub.map) + 256, scale, 16);
    const VkDescriptorBufferInfo bi[2] = {{ub.buf, 0, 16}, {ub.buf, 256, 16}};
    VkWriteDescriptorSet w[2];
    for (uint32_t i = 0; i < 2; ++i) {
        w[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        w[i].dstSet = set, w[i].dstBinding = i, w[i].descriptorCount = 1, w[i].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
        w[i].pBufferInfo = &bi[i];
    }
    vkUpdateDescriptorSets(C.dev, 2, w, 0, nullptr);
    PipeDesc pd;
    pd.vs = t.vs, pd.tcs = tc, pd.tes = te, pd.fs = t.fs, pd.layout = layout, pd.rp = t.g.rp;
    pd.topo = VK_PRIMITIVE_TOPOLOGY_PATCH_LIST, pd.patch = 3;
    VkPipeline p = make_pipeline(pd);
    Vtx v[9] = {{-1, -1, 1, 0, 0, 1}, {0, -1, 0, 1, 0, 1}, {1, -1, 1, 1, 0, 1}, {-1, 0, 1, 0, 0, 1}, {0, 0, 0, 1, 0, 1}, {1, 0, 1, 1, 0, 1}};
    memcpy(G.vb.map, v, sizeof(v));
    // three triangles and an incomplete patch
    const uint16_t idx[11] = {0, 1, 3, 4, 3, 1, 5, 4, 2, 0, 1};
    memcpy(ib.map, idx, sizeof(idx));
    gs_begin(t.g, p);
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
    vkCmdBindIndexBuffer(C.cmd, ib.buf, 0, VK_INDEX_TYPE_UINT16);
    vkCmdDrawIndexed(C.cmd, 11, 1, 0, 0, 0);
    Rgba px[W * H];
    gs_end(t.g, px);
    expect_px(px, W, 4, 4, {128, 0, 0, 255}, 1);   // colour of vertex 0
    expect_px(px, W, 12, 12, {128, 0, 1, 255}, 1); // patch 1, its second index is vertex 3
    expect_px(px, W, 26, 11, {128, 255, 2, 255}, 1); // patch 2, its third index is vertex 2
    expect_px(px, W, 17, 1, {0, 0, 0, 255});
    expect_px(px, W, 8, 24, {0, 0, 0, 255});
    vkDestroyPipeline(C.dev, p, nullptr);
    free_buffer(ub), free_buffer(ib);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    vkDestroyShaderModule(C.dev, tc, nullptr);
    vkDestroyShaderModule(C.dev, te, nullptr);
}

// Patches of 32 vertices, 64 components of every kind, level 64
void test_tess_big(const TessRun& t) {
    g_test = "tessellation-limits-used";
    VkShaderModule m[3] = {MODULE(kSpv_tess_big_vert), MODULE(kSpv_tess_big_tesc), MODULE(kSpv_tess_big_tese)};
    PipeDesc pd;
    pd.vs = m[0], pd.tcs = m[1], pd.tes = m[2], pd.fs = t.fs, pd.layout = t.layout, pd.rp = t.g.rp;
    pd.topo = VK_PRIMITIVE_TOPOLOGY_PATCH_LIST, pd.patch = 32;
    VkPipeline p = make_pipeline(pd);
    gs_begin(t.g, p);
    vkCmdDraw(C.cmd, 128, 1, 0, 0);
    Rgba px[W * H];
    gs_end(t.g, px);
    uint32_t bad = 0;
    for (uint32_t y = 0; y < H; ++y)
        for (uint32_t x = 0; x < W; ++x) bad += px[y * W + x].r || px[y * W + x].g != 64 + y / 8 * 16;
    char msg[48];
    snprintf(msg, sizeof(msg), "%u pixels wrong", bad);
    check(!bad, msg);
    vkDestroyPipeline(C.dev, p, nullptr);
    for (VkShaderModule x : m) vkDestroyShaderModule(C.dev, x, nullptr);
}

void test_tess_geometry(const TessRun& t) {
    g_test = "tessellation-geometry";
    VkShaderModule te = MODULE(kSpv_tess_fill_quad_tese), gs = MODULE(kSpv_tess_quad_geom);
    PipeDesc pd;
    pd.vs = t.vs, pd.tcs = t.tcs, pd.tes = te, pd.gs = gs, pd.fs = t.fs, pd.layout = t.layout, pd.rp = t.g.rp;
    pd.topo = VK_PRIMITIVE_TOPOLOGY_PATCH_LIST, pd.patch = 4;
    VkPipeline p = make_pipeline(pd);
    Vtx v[12];
    const float rgb[3][3] = {{1, 0, 0}, {0, 1, 0}, {1, 1, 0}}, at[4] = {2, 10, 18, 26};
    for (uint32_t i = 0; i < 3; ++i) fill_quad(at[i], at[i + 1], rgb[i], v + 4 * i);
    memcpy(G.vb.map, v, sizeof(v));
    const float level[6] = {2, 2, 2, 2, 2, 2};
    Rgba px[W * H];
    tess_draw(t, p, level, 12, px);
    uint32_t bad = 0;
    for (uint32_t y = 0; y < H; ++y)
        for (uint32_t x = 0; x < W; ++x) {
            const Rgba& c = px[y * W + x];
            const uint32_t i = x >= 2 && x < 26 && y >= 2 && y < 26 && (x - 2) / 8 == (y - 2) / 8 ? (x - 2) / 8 : 3;
            bad += i < 3 ? c.r != rgb[i][0] * 255 || c.g != rgb[i][1] * 255 || c.b != i : c.r || c.g || c.b;
        }
    char msg[48];
    snprintf(msg, sizeof(msg), "%u pixels wrong", bad);
    check(!bad, msg);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyShaderModule(C.dev, te, nullptr);
    vkDestroyShaderModule(C.dev, gs, nullptr);
}

// The size and the clip distance an evaluation shader writes, for points
void test_tess_point_size(const TessRun& t) {
    g_test = "tessellation-point-size";
    if (!C.features.shaderTessellationAndGeometryPointSize || !C.features.shaderClipDistance || C.props.limits.pointSizeRange[1] < 4) return;
    VkShaderModule te = MODULE(kSpv_tess_size_tese);
    PipeDesc pd;
    pd.vs = t.vs, pd.tcs = t.tcs, pd.tes = te, pd.fs = t.fs, pd.layout = t.layout, pd.rp = t.g.rp;
    pd.topo = VK_PRIMITIVE_TOPOLOGY_PATCH_LIST, pd.patch = 4;
    VkPipeline p = make_pipeline(pd);
    const float level[6] = {1, 1, 1, 1, 1, 1};
    Rgba px[W * H];
    tess_draw(t, p, level, 4, px);
    uint32_t lit = 0;
    for (const Rgba& c : px) lit += c.b == 255;
    char msg[48];
    snprintf(msg, sizeof(msg), "%u pixels of 3 points", lit);
    check(lit == 48, msg);
    expect_px(px, W, 6, 6, {0, 0, 255, 255});
    expect_px(px, W, 9, 9, {0, 0, 255, 255});
    expect_px(px, W, 25, 6, {255, 0, 255, 255});
    expect_px(px, W, 6, 25, {0, 255, 255, 255});
    expect_px(px, W, 24, 24, {0, 0, 0, 255});
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyShaderModule(C.dev, te, nullptr);
}

void test_tessellation() {
    if (!C.features.tessellationShader) {
        printf("[vksuite] no tessellation shaders\n");
        return;
    }
    test_tess_limits();
    TessRun t;
    t.g = make_gs_draw();
    const VkPushConstantRange pcr{VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT, 0, 24};
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.pushConstantRangeCount = 1, plci.pPushConstantRanges = &pcr;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &t.layout);
    t.vs = MODULE(kSpv_gs_adj_vert), t.tcs = MODULE(kSpv_tess_levels_tesc), t.fs = MODULE(kSpv_gs_color_frag);
    test_tess_points(t);
    test_tess_fill(t);
    test_tess_lines(t);
    test_tess_patch(t);
    test_tess_big(t);
    if (C.features.geometryShader) test_tess_geometry(t);
    test_tess_point_size(t);
    const VkShaderModule mods[3] = {t.vs, t.tcs, t.fs};
    for (VkShaderModule m : mods) vkDestroyShaderModule(C.dev, m, nullptr);
    vkDestroyPipelineLayout(C.dev, t.layout, nullptr);
    free_gs_draw(t.g);
}

// --- Compute ---

bool g_compute = false; // queue family 0 supports compute

// Compute pipeline over one descriptor set, binding i of type types[i], and push constants of `push` bytes
struct CsPipe {
    VkShaderModule mod = VK_NULL_HANDLE;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    VkDescriptorSet set = VK_NULL_HANDLE;
    VkPipeline pipe = VK_NULL_HANDLE;
};

CsPipe make_cs(const uint32_t* code, size_t bytes, const VkDescriptorType* types, uint32_t n, uint32_t push,
               const VkSpecializationInfo* spec = nullptr, const uint32_t* counts = nullptr) {
    CsPipe c;
    c.mod = module(code, bytes);
    auto* lb = static_cast<VkDescriptorSetLayoutBinding*>(calloc(n, sizeof(VkDescriptorSetLayoutBinding)));
    auto* ps = static_cast<VkDescriptorPoolSize*>(calloc(n, sizeof(VkDescriptorPoolSize)));
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t cnt = counts ? counts[i] : 1;
        lb[i] = {i, types[i], cnt, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
        ps[i] = {types[i], cnt};
    }
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = n, lci.pBindings = lb;
    vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &c.dsl);
    const VkPushConstantRange pcr{VK_SHADER_STAGE_COMPUTE_BIT, 0, push};
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &c.dsl, plci.pushConstantRangeCount = push ? 1 : 0, plci.pPushConstantRanges = &pcr;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &c.layout);
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = n, pci.pPoolSizes = ps;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &c.pool);
    free(lb), free(ps);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = c.pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &c.dsl;
    vkAllocateDescriptorSets(C.dev, &sai, &c.set);
    VkComputePipelineCreateInfo ci{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT, ci.stage.module = c.mod, ci.stage.pName = "main";
    ci.stage.pSpecializationInfo = spec, ci.layout = c.layout;
    check_vk(vkCreateComputePipelines(C.dev, VK_NULL_HANDLE, 1, &ci, nullptr, &c.pipe), "vkCreateComputePipelines");
    return c;
}

void cs_buffer(const CsPipe& c, uint32_t binding, VkDescriptorType type, const Buf& b, VkDeviceSize off, VkDeviceSize range) {
    const VkDescriptorBufferInfo bi{b.buf, off, range};
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = c.set, w.dstBinding = binding, w.descriptorCount = 1, w.descriptorType = type, w.pBufferInfo = &bi;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
}

void cs_image(const CsPipe& c, uint32_t binding, VkImageView view) {
    const VkDescriptorImageInfo ii{VK_NULL_HANDLE, view, VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = c.set, w.dstBinding = binding, w.descriptorCount = 1, w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    w.pImageInfo = &ii;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
}

void cs_texel(const CsPipe& c, uint32_t binding, VkBufferView view) {
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = c.set, w.dstBinding = binding, w.descriptorCount = 1, w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER;
    w.pTexelBufferView = &view;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
}

VkBufferView buffer_view(const Buf& b, VkFormat fmt, VkDeviceSize off, VkDeviceSize range) {
    VkBufferViewCreateInfo ci{VK_STRUCTURE_TYPE_BUFFER_VIEW_CREATE_INFO};
    ci.buffer = b.buf, ci.format = fmt, ci.offset = off, ci.range = range;
    VkBufferView v = VK_NULL_HANDLE;
    check_vk(vkCreateBufferView(C.dev, &ci, nullptr, &v), "vkCreateBufferView");
    return v;
}

void free_cs(CsPipe& c) {
    vkDestroyPipeline(C.dev, c.pipe, nullptr);
    vkDestroyDescriptorPool(C.dev, c.pool, nullptr);
    vkDestroyPipelineLayout(C.dev, c.layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, c.dsl, nullptr);
    vkDestroyShaderModule(C.dev, c.mod, nullptr);
    c = CsPipe{};
}

void bind_cs(const CsPipe& c, const uint32_t* dyn = nullptr, uint32_t ndyn = 0) {
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, c.pipe);
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, c.layout, 0, 1, &c.set, ndyn, dyn);
}

// Shader writes visible to later shader, indirect, transfer and host reads
void cs_memory_barrier() {
    VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    b.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_INDIRECT_COMMAND_READ_BIT |
                      VK_ACCESS_TRANSFER_READ_BIT | VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT |
                             VK_PIPELINE_STAGE_HOST_BIT,
                         0, 1, &b, 0, nullptr, 0, nullptr);
}

void test_compute_limits() {
    g_test = "compute-limits";
    uint32_t n = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(C.phys, &n, nullptr);
    VkQueueFamilyProperties qf{};
    n = 1;
    vkGetPhysicalDeviceQueueFamilyProperties(C.phys, &n, &qf);
    g_compute = qf.queueFlags & VK_QUEUE_COMPUTE_BIT;
    // Vulkan 1.0: a graphics queue family of some device must also support compute
    check(g_compute, "queue family 0 supports compute");
    if (!g_compute) return;
    const VkPhysicalDeviceLimits& l = C.props.limits;
    check(l.maxComputeSharedMemorySize >= 16384, "maxComputeSharedMemorySize >= 16384");
    check(l.maxComputeWorkGroupInvocations >= 128, "maxComputeWorkGroupInvocations >= 128");
    check(l.maxComputeWorkGroupCount[0] >= 65535 && l.maxComputeWorkGroupCount[1] >= 65535 && l.maxComputeWorkGroupCount[2] >= 65535,
          "maxComputeWorkGroupCount >= 65535");
    check(l.maxComputeWorkGroupSize[0] >= 128 && l.maxComputeWorkGroupSize[1] >= 128 && l.maxComputeWorkGroupSize[2] >= 64,
          "maxComputeWorkGroupSize >= (128, 128, 64)");
    check(l.maxPerStageDescriptorStorageBuffers >= 4 && l.maxPerStageDescriptorStorageImages >= 4, "storage descriptors >= 4");
    VkFormatProperties fp;
    vkGetPhysicalDeviceFormatProperties(C.phys, VK_FORMAT_R32_UINT, &fp);
    check(fp.optimalTilingFeatures & VK_FORMAT_FEATURE_STORAGE_IMAGE_ATOMIC_BIT, "R32_UINT storage image atomics");
}

void test_compute_ssbo() {
    g_test = "compute-ssbo";
    if (!g_compute) return;
    const VkDescriptorType t[2] = {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC};
    CsPipe c = make_cs(kSpv_ssbo_comp, sizeof(kSpv_ssbo_comp), t, 2, 8);
    constexpr uint32_t kN = 100, kOff = 256;
    Buf src = make_buffer(kN * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    Buf dst = make_buffer(kOff + 16 + 128 * 16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    auto* s = reinterpret_cast<uint32_t*>(src.map);
    for (uint32_t i = 0; i < kN; ++i) s[i] = i * 7 + 1;
    memset(dst.map, 0xab, dst.size);
    cs_buffer(c, 0, t[0], src, 0, VK_WHOLE_SIZE);
    cs_buffer(c, 1, t[1], dst, 0, 16 + 128 * 16);
    const uint32_t push[2] = {3, 5}, dyn = kOff;
    begin();
    bind_cs(c, &dyn, 1);
    vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push);
    vkCmdDispatch(C.cmd, 4, 1, 1);
    cs_memory_barrier();
    submit();
    const auto* d = reinterpret_cast<const uint32_t*>(dst.map + kOff);
    check(d[0] == kN, "runtime array length of the bound range");
    bool good = true;
    for (uint32_t i = 0; i < 128; ++i) {
        const uint32_t* v = d + 4 + i * 4;
        if (i < kN) good &= v[0] == (i * 7 + 1) * 3 + 5 && v[1] == i && v[2] == i / 32 && v[3] == i % 32;
        else good &= v[0] == 0xababababu;
    }
    check(good, "storage buffer results and ids");
    check(dst.map[0] == 0xab && dst.map[kOff - 1] == 0xab, "bytes before the dynamic offset untouched");
    free_buffer(src);
    free_buffer(dst);
    free_cs(c);
}

// What the host writes before it sets an event reaches a descriptor that was bound before the wait
void test_compute_event() {
    g_test = "compute-event";
    if (!g_compute) return;
    const VkDescriptorType t[2] = {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER};
    CsPipe c = make_cs(kSpv_ssbo_comp, sizeof(kSpv_ssbo_comp), t, 2, 8);
    Buf src = make_buffer(128, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT), dst = make_buffer(16 + 32 * 16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    auto* s = reinterpret_cast<uint32_t*>(src.map);
    const auto* v = reinterpret_cast<const uint32_t*>(dst.map) + 4;
    for (uint32_t i = 0; i < 32; ++i) s[i] = i;
    memset(dst.map, 0, static_cast<size_t>(dst.size));
    cs_buffer(c, 0, t[0], src, 0, VK_WHOLE_SIZE), cs_buffer(c, 1, t[1], dst, 0, VK_WHOLE_SIZE);
    const VkEventCreateInfo eci{VK_STRUCTURE_TYPE_EVENT_CREATE_INFO};
    VkEvent go = VK_NULL_HANDLE, ran = VK_NULL_HANDLE;
    vkCreateEvent(C.dev, &eci, nullptr, &go), vkCreateEvent(C.dev, &eci, nullptr, &ran);
    VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    mb.srcAccessMask = VK_ACCESS_HOST_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    const uint32_t push[2] = {2, 1};
    begin();
    bind_cs(c);
    vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push);
    vkCmdDispatch(C.cmd, 1, 1, 1);
    cs_memory_barrier();
    vkCmdSetEvent(C.cmd, ran, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
    vkCmdWaitEvents(C.cmd, 1, &go, VK_PIPELINE_STAGE_HOST_BIT, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 1, &mb, 0, nullptr, 0, nullptr);
    vkCmdDispatch(C.cmd, 1, 1, 1);
    cs_memory_barrier();
    vkEndCommandBuffer(C.cmd);
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1, si.pCommandBuffers = &C.cmd;
    vkResetFences(C.dev, 1, &C.fence);
    check_vk(vkQueueSubmit(C.queue, 1, &si, C.fence), "submit");
    check(event_soon(ran), "event of the first dispatch");
    uint32_t bad = 0;
    for (uint32_t i = 0; i < 32; ++i) bad += v[i * 4] != i * 2 + 1, s[i] = i + 1000;
    check(!bad, "results of the first dispatch");
    vkSetEvent(C.dev, go);
    check_vk(vkWaitForFences(C.dev, 1, &C.fence, VK_TRUE, UINT64_MAX), "fence");
    for (uint32_t i = 0; i < 32; ++i) bad += v[i * 4] != (i + 1000) * 2 + 1;
    check(!bad, "second dispatch reads what the host wrote");
    vkDestroyEvent(C.dev, go, nullptr), vkDestroyEvent(C.dev, ran, nullptr);
    free_buffer(src), free_buffer(dst);
    free_cs(c);
}

void test_compute_shared() {
    g_test = "compute-shared";
    if (!g_compute) return;
    const VkDescriptorType t[2] = {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER};
    CsPipe c = make_cs(kSpv_shared_comp, sizeof(kSpv_shared_comp), t, 2, 0);
    constexpr uint32_t kGroups = 5;
    Buf b = make_buffer(kGroups * 64 * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    Buf r = make_buffer(kGroups * 8, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    auto* v = reinterpret_cast<uint32_t*>(b.map);
    for (uint32_t i = 0; i < kGroups * 64; ++i) v[i] = (i * 37) % 101;
    cs_buffer(c, 0, t[0], b, 0, VK_WHOLE_SIZE);
    cs_buffer(c, 1, t[1], r, 0, VK_WHOLE_SIZE);
    begin();
    bind_cs(c);
    vkCmdDispatch(C.cmd, kGroups, 1, 1);
    cs_memory_barrier();
    submit();
    const auto* res = reinterpret_cast<const uint32_t*>(r.map);
    char msg[160] = "workgroup sums and shared atomic counts";
    bool good = true;
    for (uint32_t g = 0; g < kGroups; ++g) {
        uint32_t sum = 0, odd = 0;
        for (uint32_t i = 0; i < 64; ++i) sum += v[g * 64 + i], odd += v[g * 64 + i] & 1;
        if (good && (res[2 * g] != sum || res[2 * g + 1] != odd))
            snprintf(msg, sizeof(msg), "workgroup sums and shared atomic counts: group %u got %u %u, want %u %u (counts %u %u %u %u %u)",
                     g, res[2 * g], res[2 * g + 1], sum, odd, res[1], res[3], res[5], res[7], res[9]);
        good &= res[2 * g] == sum && res[2 * g + 1] == odd;
    }
    check(good, msg);
    free_buffer(b);
    free_buffer(r);
    free_cs(c);
}

void test_compute_shared_atomics() {
    g_test = "compute-shared-atomics";
    if (!g_compute) return;
    const VkDescriptorType t = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    CsPipe c = make_cs(kSpv_satomic_comp, sizeof(kSpv_satomic_comp), &t, 1, 0);
    constexpr uint32_t kGroups = 5;
    Buf r = make_buffer(kGroups * 8, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    memset(r.map, 0xee, r.size);
    cs_buffer(c, 0, t, r, 0, VK_WHOLE_SIZE);
    begin();
    bind_cs(c);
    vkCmdDispatch(C.cmd, kGroups, 1, 1);
    cs_memory_barrier();
    submit();
    const auto* v = reinterpret_cast<const uint32_t*>(r.map);
    bool good = true;
    for (uint32_t g = 0; g < kGroups; ++g) good &= v[2 * g] == 64 && v[2 * g + 1] == 32;
    char msg[160];
    snprintf(msg, sizeof(msg), "64 and 32 per group, got %u %u, %u %u, %u %u, %u %u, %u %u", v[0], v[1], v[2], v[3], v[4], v[5],
             v[6], v[7], v[8], v[9]);
    check(good, msg);
    free_buffer(r);
    free_cs(c);
}

void test_compute_atomics() {
    g_test = "compute-atomics";
    if (!g_compute) return;
    const VkDescriptorType t = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    CsPipe c = make_cs(kSpv_atomic_comp, sizeof(kSpv_atomic_comp), &t, 1, 0);
    Buf b = make_buffer(14 * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    auto* v = reinterpret_cast<uint32_t*>(b.map);
    memset(v, 0, b.size);
    v[1] = 1000, v[2] = static_cast<uint32_t>(-1000), v[5] = 0xffffffffu;
    cs_buffer(c, 0, t, b, 0, VK_WHOLE_SIZE);
    begin();
    bind_cs(c);
    vkCmdDispatch(C.cmd, 4, 2, 1);
    cs_memory_barrier();
    submit();
    uint32_t xr = 0, bits = 0, mod[7] = {};
    for (uint32_t id = 0; id < 128; ++id) xr ^= id * 2654435761u, bits |= 1u << (id & 31), ++mod[id % 7];
    check(v[0] == 128, "atomicAdd count");
    check(static_cast<int32_t>(v[1]) == 50 - 127 && static_cast<int32_t>(v[2]) == 127 - 3, "atomicMin / atomicMax (signed)");
    check(v[3] == bits && v[4] == xr, "atomicOr / atomicXor");
    check(v[5] < 128 && v[6] == 1, "atomicCompSwap has one winner");
    bool good = true;
    for (uint32_t k = 0; k < 7; ++k) good &= v[7 + k] == mod[k];
    check(good, "atomicAdd on indexed counters");
    free_buffer(b);
    free_cs(c);
}

void test_compute_image() {
    g_test = "compute-image";
    if (!g_compute) return;
    VkFormatProperties fp;
    vkGetPhysicalDeviceFormatProperties(C.phys, kColorFmt, &fp);
    if (!check(fp.optimalTilingFeatures & VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT, "RGBA8 storage images")) return;
    const VkDescriptorType t[2] = {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE};
    CsPipe c = make_cs(kSpv_image_comp, sizeof(kSpv_image_comp), t, 2, 4);
    Img img = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    Img hist = make_image(VK_FORMAT_R32_UINT, 4, 1,
                          VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT);
    cs_image(c, 0, img.view);
    cs_image(c, 1, hist.view);
    begin();
    barrier(img, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
    barrier(hist, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
    VkClearColorValue zero{};
    const VkImageSubresourceRange range{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    vkCmdClearColorImage(C.cmd, hist.img, VK_IMAGE_LAYOUT_GENERAL, &zero, 1, &range);
    barrier(hist, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL);
    bind_cs(c);
    for (uint32_t pass = 0; pass < 2; ++pass) {
        vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &pass);
        vkCmdDispatch(C.cmd, W / 8, H / 8, 1);
        cs_memory_barrier();
    }
    submit();
    Rgba px[W * H];
    readback(img, VK_IMAGE_LAYOUT_GENERAL, px);
    expect_px(px, W, 0, 0, {0, 0, 127, 255}, 1);
    expect_px(px, W, 5, 17, {17, 5, 127, 255}, 1);
    expect_px(px, W, 31, 30, {30, 31, 127, 255}, 1);
    uint32_t h[4];
    readback(hist, VK_IMAGE_LAYOUT_GENERAL, reinterpret_cast<Rgba*>(h));
    check(h[0] == W * H / 4 && h[1] == W * H / 4 && h[2] == W * H / 4 && h[3] == W * H / 4, "imageAtomicAdd counts");
    free_image(img);
    free_image(hist);
    free_cs(c);
}

void test_compute_texel_buffer() {
    g_test = "compute-texel-buffer";
    if (!g_compute) return;
    VkFormatProperties fp, fu;
    vkGetPhysicalDeviceFormatProperties(C.phys, kColorFmt, &fp);
    vkGetPhysicalDeviceFormatProperties(C.phys, VK_FORMAT_R32_UINT, &fu);
    if (!check((fp.bufferFeatures & VK_FORMAT_FEATURE_STORAGE_TEXEL_BUFFER_BIT) &&
                   (fu.bufferFeatures & VK_FORMAT_FEATURE_STORAGE_TEXEL_BUFFER_ATOMIC_BIT),
               "RGBA8 storage texel buffers, R32_UINT texel buffer atomics"))
        return;
    const VkDescriptorType t[3] = {VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER,
                                   VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER};
    CsPipe c = make_cs(kSpv_texbuf_comp, sizeof(kSpv_texbuf_comp), t, 3, 0);
    constexpr uint32_t kN = 64, kOff = 256;
    Buf src = make_buffer(kOff + kN * 4, VK_BUFFER_USAGE_STORAGE_TEXEL_BUFFER_BIT);
    Buf dst = make_buffer(kN * 4 + 4, VK_BUFFER_USAGE_STORAGE_TEXEL_BUFFER_BIT);
    Buf cnt = make_buffer(5 * 4, VK_BUFFER_USAGE_STORAGE_TEXEL_BUFFER_BIT);
    Rgba* sp = reinterpret_cast<Rgba*>(src.map + kOff);
    for (uint32_t i = 0; i < kN; ++i) sp[i] = {static_cast<uint8_t>(i), static_cast<uint8_t>(2 * i), static_cast<uint8_t>(255 - i), 7};
    memset(dst.map, 0xcd, dst.size);
    memset(cnt.map, 0, cnt.size);
    VkBufferView vs = buffer_view(src, kColorFmt, kOff, kN * 4), vd = buffer_view(dst, kColorFmt, 0, kN * 4);
    VkBufferView vc = buffer_view(cnt, VK_FORMAT_R32_UINT, 0, VK_WHOLE_SIZE);
    cs_texel(c, 0, vs), cs_texel(c, 1, vd), cs_texel(c, 2, vc);
    begin();
    bind_cs(c);
    vkCmdDispatch(C.cmd, kN / 16, 1, 1);
    cs_memory_barrier();
    submit();
    const Rgba* dp = reinterpret_cast<const Rgba*>(dst.map);
    bool good = true;
    for (uint32_t i = 0; i < kN; ++i)
        good &= dp[i].r == 255 - i && dp[i].g == 2 * i && dp[i].b == i && dp[i].a == 7;
    check(good, "texels loaded at the view offset and stored swizzled");
    check(dst.map[kN * 4] == 0xcd, "bytes past the view untouched");
    const auto* n = reinterpret_cast<const uint32_t*>(cnt.map);
    check(n[0] == kN / 4 && n[1] == kN / 4 && n[2] == kN / 4 && n[3] == kN / 4, "imageAtomicAdd on texel buffer counters");
    check(n[4] == kN, "imageSize of a texel buffer");
    vkDestroyBufferView(C.dev, vs, nullptr);
    vkDestroyBufferView(C.dev, vd, nullptr);
    vkDestroyBufferView(C.dev, vc, nullptr);
    free_buffer(src);
    free_buffer(dst);
    free_buffer(cnt);
    free_cs(c);
}

void test_compute_indirect() {
    g_test = "compute-indirect";
    if (!g_compute) return;
    const VkDescriptorType t = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    CsPipe c = make_cs(kSpv_indirect_comp, sizeof(kSpv_indirect_comp), &t, 1, 4);
    Buf b = make_buffer(48, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT);
    memset(b.map, 0, b.size);
    cs_buffer(c, 0, t, b, 0, VK_WHOLE_SIZE);
    begin();
    bind_cs(c);
    uint32_t pass = 0;
    vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &pass);
    vkCmdDispatch(C.cmd, 1, 1, 1);
    cs_memory_barrier();
    pass = 1;
    vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &pass);
    vkCmdDispatchIndirect(C.cmd, b.buf, 0);
    cs_memory_barrier();
    submit();
    const auto* v = reinterpret_cast<const uint32_t*>(b.map);
    check(v[0] == 3 && v[1] == 2 && v[2] == 2, "arguments written by the first dispatch");
    check(v[4] == 12 && v[5] == 48, "indirect workgroups and invocations");
    check(v[8] == 3 && v[9] == 2 && v[10] == 2, "gl_NumWorkGroups of the indirect dispatch");
    // Counts of 0 in each dimension run nothing, what follows runs
    static const uint32_t kCounts[4][3] = {{0, 5, 5}, {5, 0, 5}, {5, 5, 0}, {2, 1, 3}};
    Buf n = make_buffer(sizeof(kCounts), VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT);
    memcpy(n.map, kCounts, sizeof(kCounts)), memset(b.map, 0, b.size);
    begin();
    bind_cs(c);
    vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &pass);
    for (uint32_t i = 0; i < 4; ++i) {
        if (i < 3) vkCmdDispatch(C.cmd, kCounts[i][0], kCounts[i][1], kCounts[i][2]);
        vkCmdDispatchIndirect(C.cmd, n.buf, i * sizeof(kCounts[0]));
    }
    cs_memory_barrier();
    submit();
    check(v[4] == 6 && v[5] == 24 && v[8] == 2 && v[9] == 1 && v[10] == 3, "dispatches with a count of 0");
    free_buffer(n);
    free_buffer(b);
    free_cs(c);
}

// Every invocation of exchange.comp over a (3, 2, 2) dispatch
void exchange_reference(uint32_t* v, const uint32_t* size, uint32_t round) {
    const uint32_t n = size[0] * size[1] * size[2];
    uint32_t s[1024];
    for (uint32_t g = 0; g < 12; ++g) {
        const uint32_t w[3] = {g % 3, g / 3 % 2, g / 6};
        for (uint32_t l = 0; l < n; ++l)
            s[l] = v[g * n + l] * 3 + w[0] * size[0] + l % size[0] + 7 * (w[1] * size[1] + l / size[0] % size[1]) +
                   11 * (w[2] * size[2] + l / size[0] / size[1]) + round;
        for (uint32_t l = 0; l < n; ++l) {
            const uint32_t i = (l + round) & 15;
            v[g * n + l] = s[l] ^ (s[(l + 1) % n] + i * i + l);
        }
    }
}

void test_compute_exchange() {
    g_test = "compute-exchange";
    if (!g_compute) return;
    const VkPhysicalDeviceLimits& lim = C.props.limits;
    const uint32_t most = lim.maxComputeWorkGroupInvocations < 1024 ? lim.maxComputeWorkGroupInvocations : 1024;
    const uint32_t sizes[][3] = {{1, 1, 1}, {8, 1, 1}, {4, 3, 2}, {16, 8, 1}, {7, 5, 3}, {1, 1, 11}, {most, 1, 1}, {1, 32, 32}, {3, 128, 2}};
    for (const auto& size : sizes) {
        const uint32_t n = size[0] * size[1] * size[2];
        if (n > most || size[0] > lim.maxComputeWorkGroupSize[0] || size[1] > lim.maxComputeWorkGroupSize[1] ||
            size[2] > lim.maxComputeWorkGroupSize[2])
            continue;
        const VkSpecializationMapEntry map[3] = {{0, 0, 4}, {1, 4, 4}, {2, 8, 4}};
        const VkSpecializationInfo spec{3, map, 12, size};
        const VkDescriptorType t = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        CsPipe c = make_cs(kSpv_exchange_comp, sizeof(kSpv_exchange_comp), &t, 1, 4, &spec);
        Buf b = make_buffer(n * 12 * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        auto* v = reinterpret_cast<uint32_t*>(b.map);
        auto* want = static_cast<uint32_t*>(malloc(n * 12 * 4));
        for (uint32_t i = 0; i < n * 12; ++i) v[i] = want[i] = i * 2654435761u;
        cs_buffer(c, 0, t, b, 0, VK_WHOLE_SIZE);
        begin();
        bind_cs(c);
        for (uint32_t round = 0; round < 4; ++round) { // each one reads the results before it
            vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &round);
            vkCmdDispatch(C.cmd, 3, 2, 2);
            cs_memory_barrier();
            exchange_reference(want, size, round);
        }
        submit();
        uint32_t bad = 0;
        while (bad < n * 12 && v[bad] == want[bad]) ++bad;
        char msg[128];
        snprintf(msg, sizeof(msg), "workgroups of %u x %u x %u: first difference at %u, %08x expected %08x", size[0], size[1], size[2], bad,
                 bad < n * 12 ? v[bad] : 0u, bad < n * 12 ? want[bad] : 0u);
        check(bad == n * 12, msg);
        free(want);
        free_buffer(b);
        free_cs(c);
    }
}

// unknown: the shader declares no formats, the views decide (shaderStorageImageRead/WriteWithoutFormat)
void test_compute_formats(bool unknown) {
    g_test = unknown ? "compute-formats-unknown" : "compute-formats";
    if (!g_compute || C.props.limits.maxPerStageDescriptorStorageImages < 7) return;
    if (unknown && !(C.features.shaderStorageImageReadWithoutFormat && C.features.shaderStorageImageWriteWithoutFormat)) return;
    constexpr uint32_t kImages = 7;
    const VkFormat fmts[kImages] = {VK_FORMAT_R32G32B32A32_SFLOAT, VK_FORMAT_R16G16B16A16_SFLOAT, VK_FORMAT_R8G8B8A8_SNORM,
                                    VK_FORMAT_R32_SFLOAT,          VK_FORMAT_R16G16B16A16_SINT,   VK_FORMAT_R8G8B8A8_UINT,
                                    VK_FORMAT_R32G32B32A32_UINT};
    VkDescriptorType t[kImages + 1];
    Img img[kImages];
    for (uint32_t k = 0; k < kImages; ++k) { // storage images of these formats are mandatory
        VkFormatProperties fp;
        vkGetPhysicalDeviceFormatProperties(C.phys, fmts[k], &fp);
        if (!check(fp.optimalTilingFeatures & VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT, "storage image format")) return;
        t[k] = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    }
    t[kImages] = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    CsPipe c = unknown ? make_cs(kSpv_imgnofmt_comp, sizeof(kSpv_imgnofmt_comp), t, kImages + 1, 8)
                       : make_cs(kSpv_imgfmt_comp, sizeof(kSpv_imgfmt_comp), t, kImages + 1, 8);
    // rows read back per dispatch: the buffer stays within maxStorageBufferRange
    const uint32_t row_bytes = W * kImages * 16, max_rows = C.props.limits.maxStorageBufferRange / row_bytes;
    const uint32_t rows = max_rows < H ? max_rows : H;
    if (!check(rows > 0, "rows within maxStorageBufferRange")) return free_cs(c);
    Buf b = make_buffer(rows * row_bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    auto* out = static_cast<uint8_t*>(malloc(H * row_bytes));
    begin();
    for (uint32_t k = 0; k < kImages; ++k) {
        img[k] = make_image(fmts[k], W, H, VK_IMAGE_USAGE_STORAGE_BIT, VK_IMAGE_TILING_OPTIMAL, 0, 1, k == 6 ? 3 : 1);
        cs_image(c, k, img[k].view);
        barrier(img[k], VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
    }
    cs_buffer(c, kImages, t[kImages], b, 0, VK_WHOLE_SIZE);
    bind_cs(c);
    const uint32_t store[2] = {0, 0};
    vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 8, store);
    vkCmdDispatch(C.cmd, W / 8, H / 8, 1);
    cs_memory_barrier();
    submit();
    for (uint32_t row0 = 0; row0 < H; row0 += rows) {
        memset(b.map, 0xee, b.size);
        begin();
        bind_cs(c);
        const uint32_t load[2] = {1, row0};
        vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 8, load);
        vkCmdDispatch(C.cmd, W / 8, H / 8, 1);
        cs_memory_barrier();
        submit();
        const uint32_t n = H - row0 < rows ? H - row0 : rows;
        memcpy(out + row0 * row_bytes, b.map, n * row_bytes);
    }
    const char* const what[kImages] = {"rgba32f", "rgba16f", "rgba8_snorm", "r32f", "rgba16i", "rgba8ui", "rgba32ui layers"};
    for (uint32_t k = 0; k < kImages; ++k) {
        bool good = true;
        for (uint32_t i = 0; i < W * H; ++i) {
            const uint32_t x = i % W, y = i / W;
            const float f[4] = {static_cast<float>(x) * 0.125f, static_cast<float>(y) * -0.25f, 0.5f, -1.0f}, red[4] = {f[1], 0, 0, 1};
            const uint32_t u[3][4] = {{x - 16, y - 16, 0xffff8000u, 32767}, {x, y, 255, 1}, {x, y, (x + y) % 3, 0xffffffffu}};
            const uint32_t sn[4] = {x - 16, y - 16, 127, static_cast<uint32_t>(-127)};
            const void* want = k < 2 ? f : k == 2 ? static_cast<const void*>(sn) : k == 3 ? static_cast<const void*>(red) : u[k - 4];
            float got[4], wf[4];
            memcpy(got, out + (i * kImages + k) * 16, 16), memcpy(wf, want, 16);
            good &= k < 2 || k == 3 ? got[0] == wf[0] && got[1] == wf[1] && got[2] == wf[2] && got[3] == wf[3] : !memcmp(got, want, 16);
        }
        check(good, what[k]);
        free_image(img[k]);
    }
    free(out);
    free_buffer(b);
    free_cs(c);
}

// Half floats of values they hold exactly
uint32_t half_bits(float f) {
    uint32_t u;
    memcpy(&u, &f, 4);
    return (u >> 16 & 0x8000) | (f == 0 ? 0 : (u >> 13 & 0x3ffff) - (112u << 10));
}

// The second mip level of images with odd sizes, checked as loaded by the shader and as bytes in memory
void test_compute_packed_formats() {
    g_test = "compute-packed-formats";
    constexpr uint32_t kImages = 12;
    if (!g_compute || !C.features.shaderStorageImageExtendedFormats || C.props.limits.maxPerStageDescriptorStorageImages < kImages) return;
    static constexpr struct {
        VkFormat fmt;
        uint32_t bytes;
        const char* name;
    } kFmts[kImages] = {
        {VK_FORMAT_R8_UNORM, 1, "r8"}, {VK_FORMAT_R8G8_SNORM, 2, "rg8_snorm"}, {VK_FORMAT_R16_SFLOAT, 2, "r16f"},
        {VK_FORMAT_R16G16_SFLOAT, 4, "rg16f"}, {VK_FORMAT_R16_SNORM, 2, "r16_snorm"}, {VK_FORMAT_R16G16B16A16_UNORM, 8, "rgba16"},
        {VK_FORMAT_A2B10G10R10_UNORM_PACK32, 4, "rgb10_a2"}, {VK_FORMAT_B10G11R11_UFLOAT_PACK32, 4, "r11f_g11f_b10f"},
        {VK_FORMAT_R8_SINT, 1, "r8i"}, {VK_FORMAT_R16_UINT, 2, "r16ui"}, {VK_FORMAT_R16G16_SINT, 4, "rg16i"},
        {VK_FORMAT_A2B10G10R10_UINT_PACK32, 4, "rgb10_a2ui"},
    };
    VkDescriptorType t[kImages + 1];
    for (uint32_t k = 0; k < kImages; ++k) t[k] = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    t[kImages] = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    CsPipe c = make_cs(kSpv_imgpack_comp, sizeof(kSpv_imgpack_comp), t, kImages + 1, 4);
    Buf b = make_buffer(W * H * kImages * 16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    Buf raw = make_buffer(W * H * kImages * 8, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    memset(b.map, 0xee, b.size), memset(raw.map, 0xee, raw.size);
    Img img[kImages];
    begin();
    for (uint32_t k = 0; k < kImages; ++k) {
        img[k] = make_image(kFmts[k].fmt, 2 * W + 1, 2 * H + 1, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
                            VK_IMAGE_TILING_OPTIMAL, 0, 1, 1, 2);
        cs_image(c, k, img[k].view);
        barrier(img[k], VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
    }
    cs_buffer(c, kImages, t[kImages], b, 0, VK_WHOLE_SIZE);
    bind_cs(c);
    for (uint32_t pass = 0; pass < 2; ++pass) {
        vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &pass);
        vkCmdDispatch(C.cmd, W / 8, H / 8, 1);
        cs_memory_barrier();
    }
    for (uint32_t k = 0; k < kImages; ++k) {
        barrier(img[k], VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
        VkBufferImageCopy r{};
        r.bufferOffset = W * H * 8 * k;
        r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 1, 0, 1}, r.imageExtent = {W, H, 1};
        vkCmdCopyImageToBuffer(C.cmd, img[k].img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, raw.buf, 1, &r);
    }
    submit();
    for (uint32_t k = 0; k < kImages; ++k) {
        uint32_t bad = W * H, bad_raw = W * H;
        for (uint32_t i = W * H; i-- > 0;) {
            const int32_t x = static_cast<int32_t>(i % W), y = static_cast<int32_t>(i / W);
            const auto s8 = [](int32_t v) { return v < -127 ? -127 : v; };
            const float fx = static_cast<float>(x), fy = static_cast<float>(y);
            float f[4] = {0, 0, 0, 1};
            int32_t n[4] = {0, 0, 0, 1};
            uint64_t bits = 0;
            const auto half = [](float v) { return uint64_t{half_bits(v)}; };
            const auto u16 = [](int32_t v) { return uint64_t{static_cast<uint16_t>(v)}; };
            switch (k) {
            case 0: f[0] = fx * 7 / 255, bits = static_cast<uint32_t>(x * 7); break;
            case 1:
                f[0] = static_cast<float>(s8((x - 16) * 8)) / 127, f[1] = static_cast<float>(s8((y - 16) * 8)) / 127;
                bits = (u16(s8((x - 16) * 8)) & 255) | (u16(s8((y - 16) * 8)) & 255) << 8;
                break;
            case 2: f[0] = (fx - 16) * 0.125f + fy, bits = half(f[0]); break;
            case 3: f[0] = fx * 0.25f, f[1] = fy * -1024, bits = half(f[0]) | half(f[1]) << 16; break;
            case 4: f[0] = static_cast<float>(x * 1000 - y) / 32767, bits = u16(x * 1000 - y); break;
            case 5:
                f[0] = fx * 2000 / 65535, f[1] = fy * 2000 / 65535, f[2] = 1, f[3] = 1.0f / 65535;
                bits = u16(x * 2000) | u16(y * 2000) << 16 | uint64_t{0x1ffff} << 32;
                break;
            case 6:
                f[0] = fx * 33 / 1023, f[1] = fy * 33 / 1023, f[2] = 1, f[3] = static_cast<float>(x & 3) / 3;
                bits = u16(x * 33) | u16(y * 33) << 10 | uint64_t{1023} << 20 | uint64_t{i & 3} << 30;
                break;
            case 7:
                f[0] = fx * 0.5f, f[1] = fy * 2, f[2] = y & 1 ? 0 : 0.25f;
                bits = half(f[0]) >> 4 | half(f[1]) >> 4 << 11 | half(f[2]) >> 5 << 22;
                break;
            case 8: n[0] = x - 20 - y, bits = u16(n[0]) & 255; break;
            case 9: n[0] = x * 2000 + y, bits = u16(n[0]); break;
            case 10: n[0] = (x - 16) * 2000, n[1] = y * -1000, bits = u16(n[0]) | u16(n[1]) << 16; break;
            case 11:
                n[0] = x * 33, n[1] = y * 33, n[2] = x + y, n[3] = y & 3;
                bits = u16(n[0]) | u16(n[1]) << 10 | u16(n[2]) << 20 | u16(n[3]) << 30;
                break;
            }
            const uint8_t* at = b.map + (i * kImages + k) * 16;
            float got[4];
            memcpy(got, at, 16);
            bool good = k < 8 || !memcmp(at, n, 16);
            for (uint32_t j = 0; j < 4 && k < 8; ++j) good &= got[j] - f[j] < 1e-6f && f[j] - got[j] < 1e-6f;
            if (!good) bad = i;
            uint64_t mem = 0;
            for (uint32_t j = 0; j < kFmts[k].bytes; ++j) mem |= uint64_t{raw.map[W * H * 8 * k + i * kFmts[k].bytes + j]} << (8 * j);
            if (mem != bits) bad_raw = i;
        }
        char msg[96];
        snprintf(msg, sizeof(msg), "%s: first wrong texel loaded %u, in memory %u", kFmts[k].name, bad, bad_raw);
        check(bad == W * H && bad_raw == W * H, msg);
        free_image(img[k]);
    }
    free_buffer(raw);
    free_buffer(b);
    free_cs(c);
}

void test_compute_gather() {
    g_test = "compute-gather";
    if (!g_compute || !C.features.shaderStorageImageExtendedFormats) return;
    constexpr uint32_t kOut = 10;
    const VkDescriptorType t[5] = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                   VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE};
    CsPipe c = make_cs(kSpv_gather_comp, sizeof(kSpv_gather_comp), t, 5, 4);
    Buf b = make_buffer(W * H * kOut * 16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    memset(b.map, 0xee, b.size);
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sci.addressModeU = sci.addressModeV = sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    VkSampler samp = VK_NULL_HANDLE;
    vkCreateSampler(C.dev, &sci, nullptr, &samp);
    Img img[2];
    begin();
    for (uint32_t k = 0; k < 2; ++k) {
        img[k] = make_image(k ? VK_FORMAT_R32G32_SFLOAT : VK_FORMAT_R32G32_UINT, W, H, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT);
        barrier(img[k], VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
        const VkDescriptorImageInfo ii{samp, img[k].view, VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        w.dstSet = c.set, w.dstBinding = k, w.descriptorCount = 1, w.descriptorType = t[0], w.pImageInfo = &ii;
        vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
        cs_image(c, 3 + k, img[k].view);
    }
    cs_buffer(c, 2, t[2], b, 0, VK_WHOLE_SIZE);
    bind_cs(c);
    for (uint32_t pass = 0; pass < 2; ++pass) {
        vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &pass);
        vkCmdDispatch(C.cmd, W / 4, H / 4, 1);
        cs_memory_barrier();
    }
    submit();
    const char* const what[kOut] = {"uint r", "uint g", "uint b", "uint a", "uint fetch", "float r", "float g", "float b", "float a", "float fetch"};
    for (uint32_t k = 0; k < kOut; ++k) {
        uint32_t bad = W * H;
        for (uint32_t i = W * H; i-- > 0;) {
            const auto texel = [&](uint32_t dx, uint32_t dy, uint32_t ch) {
                const uint32_t x = i % W + dx < W ? i % W + dx : W - 1, y = i / W + dy < H ? i / W + dy : H - 1;
                if (k < 5) return ch == 0 ? x + 16 * y : ch == 1 ? 0x80000000u + x * y : ch - 2;
                const float f = ch == 0 ? static_cast<float>(x + 16 * y) : ch == 1 ? -static_cast<float>(x * y) : static_cast<float>(ch - 2);
                uint32_t u;
                memcpy(&u, &f, 4);
                return ch == 1 && !(x * y) ? 0u : u; // -int(0) converts to +0
            };
            const uint32_t ch = k % 5;
            const uint32_t gathered[4] = {texel(0, 1, ch), texel(1, 1, ch), texel(1, 0, ch), texel(0, 0, ch)};
            const uint32_t fetched[4] = {texel(0, 0, 0), texel(0, 0, 1), texel(0, 0, 2), texel(0, 0, 3)};
            if (memcmp(b.map + (i * kOut + k) * 16, ch == 4 ? fetched : gathered, 16)) bad = i;
        }
        uint32_t got[4] = {};
        if (bad < W * H) memcpy(got, b.map + (bad * kOut + k) * 16, 16);
        char msg[128];
        snprintf(msg, sizeof(msg), "%s: first wrong invocation %u, %08x %08x %08x %08x", what[k], bad, got[0], got[1], got[2], got[3]);
        check(bad == W * H, msg);
    }
    vkDestroySampler(C.dev, samp, nullptr);
    for (Img& i : img) free_image(i);
    free_buffer(b);
    free_cs(c);
}

void test_compute_scratch() {
    g_test = "compute-scratch";
    if (!g_compute) return;
    constexpr uint32_t kGroups = 256, kCount = kGroups * 64;
    const VkDescriptorType t = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    CsPipe c = make_cs(kSpv_scratch_comp, sizeof(kSpv_scratch_comp), &t, 1, 0);
    Buf b = make_buffer(kCount * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    memset(b.map, 0, b.size);
    cs_buffer(c, 0, t, b, 0, VK_WHOLE_SIZE);
    begin();
    bind_cs(c);
    vkCmdDispatch(C.cmd, kGroups, 1, 1);
    cs_memory_barrier();
    submit();
    const auto* v = reinterpret_cast<const uint32_t*>(b.map);
    uint32_t bad = 0;
    for (; bad < kCount; ++bad) {
        uint32_t a[48][4], h = 0;
        for (uint32_t i = 0; i < 48; ++i) a[i][0] = bad, a[i][1] = i, a[i][2] = bad ^ i, a[i][3] = bad * i;
        for (uint32_t i = 0; i < 96; ++i) {
            uint32_t from[4];
            memcpy(from, a[(i * 5 + bad / 64) % 48], 16);
            for (uint32_t j = 0; j < 4; ++j) a[(i * 7 + bad) % 48][j] += from[(j + 1) & 3];
        }
        for (const auto& e : a) h = h * 31 + (e[0] ^ e[1] * 3 ^ e[2] * 5 ^ e[3] * 7);
        if (v[bad] != h) break;
    }
    char msg[64];
    snprintf(msg, sizeof(msg), "first wrong invocation %u of %u", bad, kCount);
    check(bad == kCount, msg);
    free_buffer(b);
    free_cs(c);
}

// Arrays of uniform blocks, storage blocks and storage images indexed by a push constant: loads, lengths, stores,
// atomics, image loads, stores, atomics and sizes reach the selected element only
void test_dynamic_indexing() {
    g_test = "dynamic-indexing";
    if (!g_compute) return;
    if (!C.features.shaderUniformBufferArrayDynamicIndexing || !C.features.shaderStorageBufferArrayDynamicIndexing ||
        !C.features.shaderStorageImageArrayDynamicIndexing) {
        printf("[vksuite] skip %s: features off\n", g_test);
        return;
    }
    const VkDescriptorType t[4] = {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
                                   VK_DESCRIPTOR_TYPE_STORAGE_BUFFER};
    const uint32_t counts[4] = {3, 2, 2, 1};
    CsPipe c = make_cs(kSpv_dynidx_comp, sizeof(kSpv_dynidx_comp), t, 4, 4, nullptr, counts);
    Buf ub = make_buffer(3 * 256, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT), sb[2], ob = make_buffer(64, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    Img img[2];
    VkDescriptorBufferInfo ubi[3], sbi[2];
    VkDescriptorImageInfo ii[2];
    for (uint32_t n = 0; n < 3; ++n) {
        for (uint32_t k = 0; k < 4; ++k) reinterpret_cast<uint32_t*>(ub.map + n * 256)[k] = n * 10 + k;
        ubi[n] = {ub.buf, n * 256u, 16};
    }
    for (uint32_t b = 0; b < 2; ++b) {
        sb[b] = make_buffer(16 * (b + 1), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        sbi[b] = {sb[b].buf, 0, VK_WHOLE_SIZE};
        img[b] = make_image(VK_FORMAT_R32_UINT, 4, b + 1, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT);
        ii[b] = {VK_NULL_HANDLE, img[b].view, VK_IMAGE_LAYOUT_GENERAL};
    }
    const VkDescriptorBufferInfo obi{ob.buf, 0, VK_WHOLE_SIZE};
    VkWriteDescriptorSet w[4] = {{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}, {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET},
                                 {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}, {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}};
    for (uint32_t i = 0; i < 4; ++i) w[i].dstSet = c.set, w[i].dstBinding = i, w[i].descriptorCount = counts[i], w[i].descriptorType = t[i];
    w[0].pBufferInfo = ubi, w[1].pBufferInfo = sbi, w[2].pImageInfo = ii, w[3].pBufferInfo = &obi;
    vkUpdateDescriptorSets(C.dev, 4, w, 0, nullptr);
    for (uint32_t i = 0; i < 2; ++i) {
        const uint32_t j = i ^ 1;
        for (uint32_t b = 0; b < 2; ++b)
            for (uint32_t k = 0; k < 4 * (b + 1); ++k) reinterpret_cast<uint32_t*>(sb[b].map)[k] = b * 100 + k + 1;
        memset(ob.map, 0, ob.size);
        begin();
        for (uint32_t b = 0; b < 2; ++b) {
            barrier(img[b], VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
            VkClearColorValue cv{};
            cv.uint32[0] = b * 50 + 7;
            const VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            vkCmdClearColorImage(C.cmd, img[b].img, VK_IMAGE_LAYOUT_GENERAL, &cv, 1, &all);
            barrier(img[b], VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL);
        }
        bind_cs(c);
        vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &i);
        vkCmdDispatch(C.cmd, 1, 1, 1);
        cs_memory_barrier();
        submit();
        const auto* o = reinterpret_cast<const uint32_t*>(ob.map);
        const auto* si = reinterpret_cast<const uint32_t*>(sb[i].map);
        const auto* sj = reinterpret_cast<const uint32_t*>(sb[j].map);
        uint32_t ubad = 0, lbad = 0, abad = 0, mbad = 0;
        for (uint32_t k = 0; k < 4; ++k) {
            ubad += o[k] != (i + 1) * 10 + k;
            lbad += o[4 + k] != 4 * (j + 1);
            abad += si[k] != i * 100 + k + 1 + k + 1;
            mbad += sj[k] != (j * 100 + k + 1) * 2;
        }
        for (uint32_t k = 4; k < 4 * (j + 1); ++k) mbad += sj[k] != j * 100 + k + 1;
        for (uint32_t k = 4; k < 4 * (i + 1); ++k) abad += si[k] != i * 100 + k + 1;
        char msg[128];
        snprintf(msg, sizeof(msg), "index %u: uniform block loads %u wrong", i, ubad);
        check(!ubad, msg);
        snprintf(msg, sizeof(msg), "index %u: storage block lengths %u wrong (first %u)", i, lbad, o[4]);
        check(!lbad, msg);
        snprintf(msg, sizeof(msg), "index %u: storage block atomics %u wrong, stores %u wrong", i, abad, mbad);
        check(!abad && !mbad, msg);
        snprintf(msg, sizeof(msg), "index %u: image size %ux%u expected 4x%u", i, o[8], o[9], j + 1);
        check(o[8] == 4 && o[9] == j + 1, msg);
        Rgba px[8];
        uint32_t ibad = 0;
        for (uint32_t b = 0; b < 2; ++b) {
            readback(img[b], VK_IMAGE_LAYOUT_GENERAL, px);
            const auto* v = reinterpret_cast<const uint32_t*>(px);
            for (uint32_t k = 0; k < 4 * (b + 1); ++k)
                ibad += v[k] != b * 50 + 7 + (k >= 4 ? 0 : b == i ? 5 : 100);
        }
        snprintf(msg, sizeof(msg), "index %u: image atomics and stores %u wrong", i, ibad);
        check(!ibad, msg);
    }
    for (uint32_t b = 0; b < 2; ++b) free_image(img[b]), free_buffer(sb[b]);
    free_buffer(ub), free_buffer(ob);
    free_cs(c);
}

// Pipeline statistics: every counter of a quad, a primary's queries counting the draw of a secondary, the counters
// of geometry shader instances and of a dispatch; results read on the host and copied by the device
VkQueryPool stats_pool(VkQueryPipelineStatisticFlags bits) {
    VkQueryPoolCreateInfo qci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    qci.queryType = VK_QUERY_TYPE_PIPELINE_STATISTICS, qci.queryCount = 1, qci.pipelineStatistics = bits;
    VkQueryPool qp = VK_NULL_HANDLE;
    check_vk(vkCreateQueryPool(C.dev, &qci, nullptr, &qp), "vkCreateQueryPool");
    return qp;
}

bool stats_results(VkQueryPool qp, uint64_t* v, uint32_t n) {
    return check_vk(vkGetQueryPoolResults(C.dev, qp, 0, 1, n * 8, v, n * 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT),
                    "vkGetQueryPoolResults");
}

void stats_check(const char* what, uint64_t v, uint64_t lo, uint64_t hi) {
    char msg[128];
    snprintf(msg, sizeof(msg), "%s: %llu, expected %llu..%llu", what, static_cast<unsigned long long>(v),
             static_cast<unsigned long long>(lo), static_cast<unsigned long long>(hi));
    check(v >= lo && v <= hi, msg);
}

void test_pipeline_statistics() {
    g_test = "pipeline-statistics";
    if (!C.features.pipelineStatisticsQuery) {
        printf("[vksuite] skip %s: no pipelineStatisticsQuery\n", g_test);
        return;
    }
    const uint32_t kAll = 0x7ff, px = W / 2 * H;
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp;
    VkPipeline p = make_pipeline(pd);
    const PushBlock pb{0, 0, 0, 0, {1, 1, 1, 1}};
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    const VkDeviceSize off = 0;
    quad(reinterpret_cast<Vtx*>(G.vb.map), -1, -1, 0, 1, 1, 0.5f, 0); // left half

    // every counter around one draw
    VkQueryPool all = stats_pool(kAll);
    begin();
    vkCmdResetQueryPool(C.cmd, all, 0, 1);
    begin_pass(rp, fb, &cc, 1);
    vkCmdBeginQuery(C.cmd, all, 0, 0);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    vkCmdBindVertexBuffers(C.cmd, 0, 1, &G.vb.buf, &off);
    vkCmdPushConstants(C.cmd, G.push_layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pb), &pb);
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdEndQuery(C.cmd, all, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    uint64_t v[11] = {};
    if (stats_results(all, v, 11)) {
        stats_check("input assembly vertices", v[0], 6, 6);
        stats_check("input assembly primitives", v[1], 2, 2);
        stats_check("vertex shader invocations", v[2], 4, 6);
        stats_check("geometry shader invocations", v[3], 0, 0);
        stats_check("geometry shader primitives", v[4], 0, 0);
        stats_check("clipping invocations", v[5], 2, 2);
        stats_check("clipping primitives", v[6], 2, 2);
        stats_check("fragment shader invocations", v[7], px, 2 * px);
        stats_check("control shader patches", v[8], 0, 0);
        stats_check("evaluation shader invocations", v[9], 0, 0);
        stats_check("compute shader invocations", v[10], 0, 0);
    }

    // inherited by a secondary: the draw there counts, the results are copied in bit order with availability
    VkQueryPool some = stats_pool(VK_QUERY_PIPELINE_STATISTIC_VERTEX_SHADER_INVOCATIONS_BIT |
                                  VK_QUERY_PIPELINE_STATISTIC_FRAGMENT_SHADER_INVOCATIONS_BIT |
                                  VK_QUERY_PIPELINE_STATISTIC_COMPUTE_SHADER_INVOCATIONS_BIT);
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = C.pool, ai.level = VK_COMMAND_BUFFER_LEVEL_SECONDARY, ai.commandBufferCount = 1;
    VkCommandBuffer sec = VK_NULL_HANDLE;
    check_vk(vkAllocateCommandBuffers(C.dev, &ai, &sec), "allocate secondary");
    VkCommandBufferInheritanceInfo inh{VK_STRUCTURE_TYPE_COMMAND_BUFFER_INHERITANCE_INFO};
    inh.renderPass = rp, inh.framebuffer = fb;
    inh.pipelineStatistics = VK_QUERY_PIPELINE_STATISTIC_VERTEX_SHADER_INVOCATIONS_BIT |
                             VK_QUERY_PIPELINE_STATISTIC_FRAGMENT_SHADER_INVOCATIONS_BIT |
                             VK_QUERY_PIPELINE_STATISTIC_COMPUTE_SHADER_INVOCATIONS_BIT;
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_RENDER_PASS_CONTINUE_BIT, bi.pInheritanceInfo = &inh;
    vkBeginCommandBuffer(sec, &bi);
    const VkRect2D sc{{0, 0}, {W, H}};
    vkCmdSetScissor(sec, 0, 1, &sc);
    vkCmdBindPipeline(sec, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    vkCmdBindVertexBuffers(sec, 0, 1, &G.vb.buf, &off);
    vkCmdPushConstants(sec, G.push_layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pb), &pb);
    vkCmdDraw(sec, 6, 1, 0, 0);
    check_vk(vkEndCommandBuffer(sec), "end secondary");
    Buf res = make_buffer(4 * 8, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    memset(res.map, 0xff, res.size);
    begin();
    vkCmdResetQueryPool(C.cmd, some, 0, 1);
    vkCmdBeginQuery(C.cmd, some, 0, 0);
    begin_pass(rp, fb, &cc, 1, VK_SUBPASS_CONTENTS_SECONDARY_COMMAND_BUFFERS);
    vkCmdExecuteCommands(C.cmd, 1, &sec);
    vkCmdEndRenderPass(C.cmd);
    vkCmdEndQuery(C.cmd, some, 0);
    vkCmdCopyQueryPoolResults(C.cmd, some, 0, 1, res.buf, 0, 32,
                              VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT | VK_QUERY_RESULT_WITH_AVAILABILITY_BIT);
    VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    mb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
    submit();
    const auto* r = reinterpret_cast<const uint64_t*>(res.map);
    stats_check("secondary: vertex shader invocations", r[0], 4, 6);
    stats_check("secondary: fragment shader invocations", r[1], px, 2 * px);
    stats_check("secondary: compute shader invocations", r[2], 0, 0);
    stats_check("secondary: availability", r[3], 1, 1);
    vkFreeCommandBuffers(C.dev, C.pool, 1, &sec);
    free_buffer(res);

    // 32 geometry shader instances of one point, a strip of 30 triangles each
    if (C.features.geometryShader) {
        VkShaderModule m[3] = {MODULE(kSpv_gs_adj_vert), MODULE(kSpv_gs_rows_geom), MODULE(kSpv_gs_color_frag)};
        VkPipelineLayout layout = empty_layout();
        PipeDesc gd;
        gd.vs = m[0], gd.gs = m[1], gd.fs = m[2], gd.layout = layout, gd.rp = rp, gd.topo = VK_PRIMITIVE_TOPOLOGY_POINT_LIST;
        VkPipeline gp = make_pipeline(gd);
        const Vtx pt{0, 0, 1, 1, 1, 1};
        memcpy(G.vb.map, &pt, sizeof(pt));
        begin();
        vkCmdResetQueryPool(C.cmd, all, 0, 1);
        begin_pass(rp, fb, &cc, 1);
        vkCmdBeginQuery(C.cmd, all, 0, 0);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, gp);
        vkCmdBindVertexBuffers(C.cmd, 0, 1, &G.vb.buf, &off);
        vkCmdDraw(C.cmd, 1, 1, 0, 0);
        vkCmdEndQuery(C.cmd, all, 0);
        vkCmdEndRenderPass(C.cmd);
        submit();
        if (stats_results(all, v, 11)) {
            stats_check("geometry: input assembly primitives", v[1], 1, 1);
            stats_check("geometry: geometry shader invocations", v[3], 32, 32);
            stats_check("geometry: geometry shader primitives", v[4], 32 * 30, 32 * 30);
            stats_check("geometry: clipping invocations", v[5], 32 * 30, 32 * 30);
            stats_check("geometry: fragment shader invocations", v[7], 30 * 32, 2 * 30 * 32);
        }
        vkDestroyPipeline(C.dev, gp, nullptr);
        vkDestroyPipelineLayout(C.dev, layout, nullptr);
        for (VkShaderModule s : m) vkDestroyShaderModule(C.dev, s, nullptr);
    }

    // a dispatch of 3x2 groups of 4 invocations
    if (g_compute) {
        const VkDescriptorType t = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        CsPipe c = make_cs(kSpv_groups_comp, sizeof(kSpv_groups_comp), &t, 1, 0);
        Buf b = make_buffer(4 * 8, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        memset(b.map, 0, b.size);
        cs_buffer(c, 0, t, b, 0, VK_WHOLE_SIZE);
        begin();
        vkCmdResetQueryPool(C.cmd, some, 0, 1);
        vkCmdBeginQuery(C.cmd, some, 0, 0);
        bind_cs(c);
        vkCmdDispatch(C.cmd, 3, 2, 1);
        vkCmdEndQuery(C.cmd, some, 0);
        submit();
        if (stats_results(some, v, 3)) {
            stats_check("dispatch: vertex shader invocations", v[0], 0, 0);
            stats_check("dispatch: compute shader invocations", v[2], 24, 24);
        }
        free_buffer(b);
        free_cs(c);
    }
    vkDestroyQueryPool(C.dev, all, nullptr);
    vkDestroyQueryPool(C.dev, some, nullptr);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
}

// Draw, dispatches that read its target, a draw of the vertices they wrote, all in one command buffer
void test_compute_graphics() {
    g_test = "compute-graphics";
    if (!g_compute) return;
    const VkDescriptorType t[3] = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER};
    CsPipe c = make_cs(kSpv_verts_comp, sizeof(kSpv_verts_comp), t, 3, 4);
    Img a = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_SAMPLED_BIT);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fa = make_fb(rp, &a.view, 1), fr = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = rp;
    VkPipeline p = make_pipeline(pd);
    Buf ub = make_buffer(16, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false);
    Buf vb = make_buffer(4 * 6 * sizeof(Vtx), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    VkSampler samp = VK_NULL_HANDLE;
    vkCreateSampler(C.dev, &sci, nullptr, &samp);
    const VkDescriptorImageInfo ii{samp, a.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = c.set, w.descriptorCount = 1, w.descriptorType = t[0], w.pImageInfo = &ii;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
    cs_buffer(c, 1, t[1], ub, 0, VK_WHOLE_SIZE);
    cs_buffer(c, 2, t[2], vb, 0, VK_WHOLE_SIZE);
    Vtx* v = reinterpret_cast<Vtx*>(G.vb.map);
    quad(v, -1, -1, 0, 0, 1, 0, 0), quad(v + 6, 0, -1, 1, 0, 0, 1, 0), quad(v + 12, -1, 0, 0, 1, 0, 0, 1), quad(v + 18, 0, 0, 1, 1, 1, 1, 1);
    const VkClearValue cc = clear_color(0, 0, 0, 1);
    const float tint[2][4] = {{1, 1, 1, 1}, {0.5f, 0.25f, 1, 1}};
    begin();
    begin_pass(rp, fa, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    bind_vb();
    push(0, 0, 0, kWhite);
    vkCmdDraw(C.cmd, 24, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    barrier(a, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    bind_cs(c);
    for (uint32_t k = 0; k < 2; ++k) {
        VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        mb.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
        const uint32_t first = 2 * k;
        vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
        vkCmdUpdateBuffer(C.cmd, ub.buf, 0, 16, tint[k]);
        vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
        vkCmdPushConstants(C.cmd, c.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, 4, &first);
        vkCmdDispatch(C.cmd, 2, 1, 1);
        vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
    }
    begin_pass(rp, fr, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    const VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(C.cmd, 0, 1, &vb.buf, &zero);
    push(0, 0, 0, kWhite);
    vkCmdDraw(C.cmd, 24, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    submit();
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 4, 3, {255, 0, 0, 255});
    expect_px(px, W, 12, 28, {0, 255, 0, 255});
    expect_px(px, W, 20, 16, {0, 0, 255, 255});
    expect_px(px, W, 28, 9, {128, 64, 255, 255});
    vkDestroySampler(C.dev, samp, nullptr);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fa, nullptr);
    vkDestroyFramebuffer(C.dev, fr, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_buffer(ub);
    free_buffer(vb);
    free_image(a);
    free_image(rt);
    free_cs(c);
}

// Storage buffers read in the vertex, geometry and fragment stage: the last element of a range up to 80 KiB, one
// past it (0 with robustBufferAccess), then the fragment one after a compute shader wrote it
// big: all stages read one range of more than 128 MiB, filled by transfers
void test_storage_graphics(bool big) {
    constexpr uint32_t kBig = (160u << 20) + 48;
    g_test = big ? "storage-range" : "storage-graphics";
    if (big && C.props.limits.maxStorageBufferRange < kBig) return;
    for (uint32_t i = 0; i < C.mem.memoryHeapCount; ++i)
        if (big && (C.mem.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) && C.mem.memoryHeaps[i].size < 4 * VkDeviceSize{kBig}) return;
    const bool gs = C.features.geometryShader, cs = g_compute;
    const uint32_t range = big ? kBig : (C.props.limits.maxStorageBufferRange < 80 * 1024 ? C.props.limits.maxStorageBufferRange : 80 * 1024) & ~15u;
    const float last[3][4] = {{0.25f, 0, 0, 1}, {0, 0.25f, 0, 0}, {0, 0, 0.25f, 0}};
    Buf b[3];
    VkDescriptorSetLayoutBinding lb[3];
    const VkShaderStageFlags stages[3] = {VK_SHADER_STAGE_VERTEX_BIT, VK_SHADER_STAGE_GEOMETRY_BIT, VK_SHADER_STAGE_FRAGMENT_BIT};
    if (big) {
        b[0] = make_buffer(range + 256, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false);
        b[1] = b[2] = b[0];
        begin();
        vkCmdFillBuffer(C.cmd, b[0].buf, 0, range - 16, 0x3f800000u);
        vkCmdUpdateBuffer(C.cmd, b[0].buf, range - 16, 16, last[0]);
        vkCmdFillBuffer(C.cmd, b[0].buf, range, VK_WHOLE_SIZE, 0x3f800000u);
        VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        mb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
        vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
        submit();
    }
    for (uint32_t i = 0; i < 3; ++i) {
        lb[i] = {i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, stages[i], nullptr};
        if (big) continue;
        b[i] = make_buffer(range + 256, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        auto* f = reinterpret_cast<float*>(b[i].map);
        for (uint32_t k = 0; k < (range + 256) / 4; ++k) f[k] = k < range / 4 ? 0.0f : 1.0f; // past the range: 1
        memcpy(b[i].map + range - 16, last[i], 16);
    }
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 3, lci.pBindings = lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    check_vk(vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl), "vkCreateDescriptorSetLayout");
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 1, pci.pPoolSizes = &ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set), "vkAllocateDescriptorSets");
    VkDescriptorBufferInfo bi[3];
    for (uint32_t i = 0; i < 3; ++i) bi[i] = {b[i].buf, 0, range};
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = set, w.descriptorCount = 3, w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, w.pBufferInfo = bi;
    vkUpdateDescriptorSets(C.dev, 1, &w, 0, nullptr);
    VkShaderModule vs = module(kSpv_sbuf_vert, sizeof(kSpv_sbuf_vert)), fs = module(kSpv_sbuf_frag, sizeof(kSpv_sbuf_frag));
    VkShaderModule gsm = gs ? module(kSpv_sbuf_geom, sizeof(kSpv_sbuf_geom)) : VK_NULL_HANDLE;
    Img rt[2] = {make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT),
                 make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT)};
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb[2] = {make_fb(rp, &rt[0].view, 1), make_fb(rp, &rt[1].view, 1)};
    PipeDesc pd;
    pd.vs = vs, pd.gs = gsm, pd.fs = fs, pd.layout = layout, pd.rp = rp;
    VkPipeline p = make_pipeline(pd);
    const VkDescriptorType st = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    CsPipe c;
    if (cs) {
        c = make_cs(kSpv_sbuf_comp, sizeof(kSpv_sbuf_comp), &st, 1, 0);
        cs_buffer(c, 0, st, b[2], 0, range);
    }
    quad(reinterpret_cast<Vtx*>(G.vb.map), -1, -1, 1, 1, 0, 0, 0, 0);
    const VkClearValue cc = clear_color(0, 0, 0, 0);
    begin();
    for (uint32_t k = 0; k < (cs ? 2u : 1u); ++k) {
        if (k) {
            bind_cs(c);
            vkCmdDispatch(C.cmd, 1, 1, 1);
            VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
            mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
            vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0, 1, &mb, 0,
                                 nullptr, 0, nullptr);
        }
        begin_pass(rp, fb[k], &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
        vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
        bind_vb();
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
    }
    submit();
    Rgba px[W * H];
    const uint8_t g = gs ? 64 : 0;
    readback(rt[0], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, W / 2, H / 2, big ? Rgba{static_cast<uint8_t>(gs ? 191 : 128), 0, 0, 255} : Rgba{64, g, 64, 255});
    if (cs) {
        readback(rt[1], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        expect_px(px, W, 3, H - 2, big ? Rgba{0, 0, 255, 0} : Rgba{64, g, 128, 255});
        free_cs(c);
    }
    vkDestroyPipeline(C.dev, p, nullptr);
    for (uint32_t k = 0; k < 2; ++k) vkDestroyFramebuffer(C.dev, fb[k], nullptr), free_image(rt[k]);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    vkDestroyShaderModule(C.dev, vs, nullptr);
    vkDestroyShaderModule(C.dev, fs, nullptr);
    if (gsm) vkDestroyShaderModule(C.dev, gsm, nullptr);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    for (uint32_t i = big ? 2 : 0; i < 3; ++i) free_buffer(b[i]);
}

// Stores and atomics of vertex and fragment shaders: counters, per-vertex and per-pixel results in storage buffers
// and a storage image, read on the host after the submission
void test_graphics_stores() {
    g_test = "graphics-stores";
    if (!C.features.vertexPipelineStoresAndAtomics || !C.features.fragmentStoresAndAtomics) {
        printf("[vksuite] skip %s: vertex %u fragment %u\n", g_test, C.features.vertexPipelineStoresAndAtomics,
               C.features.fragmentStoresAndAtomics);
        return;
    }
    VkFormatProperties fp;
    vkGetPhysicalDeviceFormatProperties(C.phys, VK_FORMAT_R32_UINT, &fp);
    if (!check(fp.optimalTilingFeatures & VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT, "R32_UINT storage images")) return;
    const VkDescriptorSetLayoutBinding lb[3] = {{0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT, nullptr},
                                                {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
                                                {2, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 3, lci.pBindings = lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    check_vk(vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl), "vkCreateDescriptorSetLayout");
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps[2] = {{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2}, {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1}};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 2, pci.pPoolSizes = ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set), "vkAllocateDescriptorSets");
    Buf vb = make_buffer(16 + 6 * 16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT), fb = make_buffer(4 + W * H * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    memset(vb.map, 0, vb.size), memset(fb.map, 0, fb.size);
    Img img = make_image(VK_FORMAT_R32_UINT, W, H, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT);
    const VkDescriptorBufferInfo bi[2] = {{vb.buf, 0, VK_WHOLE_SIZE}, {fb.buf, 0, VK_WHOLE_SIZE}};
    const VkDescriptorImageInfo ii{VK_NULL_HANDLE, img.view, VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet w[2] = {{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}, {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}};
    w[0].dstSet = set, w[0].descriptorCount = 2, w[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, w[0].pBufferInfo = bi;
    w[1].dstSet = set, w[1].dstBinding = 2, w[1].descriptorCount = 1, w[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    w[1].pImageInfo = &ii;
    vkUpdateDescriptorSets(C.dev, 2, w, 0, nullptr);
    VkShaderModule vs = MODULE(kSpv_stores_vert), fs = MODULE(kSpv_stores_frag);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fbo = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = vs, pd.fs = fs, pd.layout = layout, pd.rp = rp;
    VkPipeline p = make_pipeline(pd);
    if (!check(p != VK_NULL_HANDLE, "pipeline with vertex and fragment stores")) return;
    quad(reinterpret_cast<Vtx*>(G.vb.map), -1, -1, 0, 1, 0, 1, 0); // left half
    begin();
    barrier(img, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
    const VkClearColorValue zero{};
    const VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    vkCmdClearColorImage(C.cmd, img.img, VK_IMAGE_LAYOUT_GENERAL, &zero, 1, &all);
    barrier(img, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL);
    const VkClearValue cc = clear_color(0, 0, 0, 0);
    begin_pass(rp, fbo, &cc, 1);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
    bind_vb();
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    vkCmdEndRenderPass(C.cmd);
    VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1,
                         &mb, 0, nullptr, 0, nullptr);
    submit();
    const auto* v = reinterpret_cast<const uint32_t*>(vb.map);
    char msg[128];
    snprintf(msg, sizeof(msg), "vertex invocations counted: %u, at least 6", v[0]);
    check(v[0] >= 6, msg);
    bool pos = true;
    const float* f = reinterpret_cast<const float*>(vb.map + 16);
    const Vtx* q = reinterpret_cast<const Vtx*>(G.vb.map);
    for (uint32_t i = 0; i < 6; ++i)
        pos &= f[i * 4] == q[i].x && f[i * 4 + 1] == q[i].y && f[i * 4 + 2] == static_cast<float>(i) && f[i * 4 + 3] == 1.0f;
    check(pos, "vertex positions stored by gl_VertexIndex");
    const auto* fr = reinterpret_cast<const uint32_t*>(fb.map);
    snprintf(msg, sizeof(msg), "fragments counted: %u expected %u", fr[0], W / 2 * H);
    check(fr[0] == W / 2 * H, msg);
    Rgba px[W * H];
    readback(img, VK_IMAGE_LAYOUT_GENERAL, px);
    const auto* iv = reinterpret_cast<const uint32_t*>(px);
    uint32_t bad_hits = 0, bad_img = 0;
    for (uint32_t y = 0; y < H; ++y)
        for (uint32_t x = 0; x < W; ++x) {
            const bool in = x < W / 2;
            bad_hits += fr[1 + y * W + x] != (in ? 1u : 0u);
            bad_img += iv[y * W + x] != (in ? y * 1000 + x + 1 : 0u);
        }
    snprintf(msg, sizeof(msg), "one atomic hit per covered pixel: %u wrong", bad_hits);
    check(!bad_hits, msg);
    snprintf(msg, sizeof(msg), "storage image stores of the covered pixels: %u wrong", bad_img);
    check(!bad_img, msg);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fbo, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    vkDestroyShaderModule(C.dev, vs, nullptr);
    vkDestroyShaderModule(C.dev, fs, nullptr);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    free_image(rt), free_image(img), free_buffer(vb), free_buffer(fb);
}

// Two devices of one process are two gpu-srv clients: they draw in turn with objects of their own, then one is
// destroyed and the other goes on
void test_two_devices() {
    g_test = "two-devices";
    struct Side {
        Ctx c;
        Common g;
        Img rt;
        VkRenderPass rp = VK_NULL_HANDLE;
        VkFramebuffer fb = VK_NULL_HANDLE;
        VkPipeline p = VK_NULL_HANDLE;
    };
    const Ctx c0 = C;
    const Common g0 = G;
    Side s[2];
    s[0].c = s[1].c = C, s[0].g = G;
    const float prio = 1;
    VkDeviceQueueCreateInfo qci{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    qci.queueCount = 1, qci.pQueuePriorities = &prio;
    VkDeviceCreateInfo dci{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    dci.queueCreateInfoCount = 1, dci.pQueueCreateInfos = &qci;
    if (!check_vk(vkCreateDevice(C.phys, &dci, nullptr, &s[1].c.dev), "a second vkCreateDevice")) return;
    C = s[1].c;
    vkGetDeviceQueue(C.dev, 0, 0, &C.queue);
    VkCommandPoolCreateInfo cpci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    vkCreateCommandPool(C.dev, &cpci, nullptr, &C.pool);
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = C.pool, ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, ai.commandBufferCount = 1;
    vkAllocateCommandBuffers(C.dev, &ai, &C.cmd);
    VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    vkCreateFence(C.dev, &fci, nullptr, &C.fence);
    G = Common{};
    G.color_vs = MODULE(kSpv_color_vert), G.color_fs = MODULE(kSpv_color_frag);
    const VkPushConstantRange pcr{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(PushBlock)};
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.pushConstantRangeCount = 1, plci.pPushConstantRanges = &pcr;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &G.push_layout);
    G.vb = make_buffer(64 * 6 * sizeof(Vtx), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    s[1].c = C, s[1].g = G;
    for (Side& d : s) {
        C = d.c, G = d.g;
        d.rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
        d.rp = make_pass(1, VK_FORMAT_UNDEFINED);
        d.fb = make_fb(d.rp, &d.rt.view, 1);
        PipeDesc pd;
        pd.vs = G.color_vs, pd.fs = G.color_fs, pd.layout = G.push_layout, pd.rp = d.rp;
        d.p = make_pipeline(pd);
    }
    // a quad of the side's colour over the left half of a cleared target, then its pixels
    auto draw = [&](Side& d, uint32_t round, uint32_t i) {
        C = d.c, G = d.g;
        const float r = i ? 0.0f : 1.0f, g = round & 1 ? 1.0f : 0.0f;
        quad(reinterpret_cast<Vtx*>(G.vb.map), -1, -1, 0, 1, r, g, 1.0f - r);
        begin();
        const VkClearValue cc = clear_color(0, 0, 0, 1);
        begin_pass(d.rp, d.fb, &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, d.p);
        bind_vb();
        push(0, 0, 0, kWhite);
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
        submit();
        Rgba px[W * H];
        readback(d.rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        const uint8_t want_r = i ? 0 : 255, want_g = round & 1 ? 255 : 0;
        return expect_px(px, W, 4, 4, {want_r, want_g, static_cast<uint8_t>(255 - want_r), 255}) &&
               expect_px(px, W, 24, 4, {0, 0, 0, 255});
    };
    for (uint32_t round = 0; round < 3; ++round)
        for (uint32_t i = 0; i < 2; ++i) draw(s[i], round, i);
    auto release = [&](Side& d) {
        C = d.c, G = d.g;
        vkDestroyPipeline(C.dev, d.p, nullptr);
        vkDestroyFramebuffer(C.dev, d.fb, nullptr);
        vkDestroyRenderPass(C.dev, d.rp, nullptr);
        free_image(d.rt);
    };
    release(s[1]);
    free_buffer(G.vb);
    vkDestroyPipelineLayout(C.dev, G.push_layout, nullptr);
    vkDestroyShaderModule(C.dev, G.color_vs, nullptr), vkDestroyShaderModule(C.dev, G.color_fs, nullptr);
    vkDestroyFence(C.dev, C.fence, nullptr);
    vkDestroyCommandPool(C.dev, C.pool, nullptr);
    vkDestroyDevice(C.dev, nullptr);
    check(draw(s[0], 3, 0), "the first device draws after the second is gone");
    release(s[0]);
    C = c0, G = g0;
}

// Threads at once on one device: each creates buffers, memory, shader modules and pipelines, records copies in a
// command buffer of its own pool and submits them (the queue under a lock, as Vulkan requires), then waits on its
// fence while the others go on
struct ThreadJob {
    uint32_t index = 0;
    VkRenderPass rp = VK_NULL_HANDLE;
    pthread_mutex_t* queue_lock = nullptr;
    uint32_t bad = 0, rounds = 0;
};

void* thread_job(void* arg) {
    auto& j = *static_cast<ThreadJob*>(arg);
    constexpr uint32_t kRounds = 6, kWords = 1024;
    VkCommandPoolCreateInfo pci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    VkCommandPool pool = VK_NULL_HANDLE;
    if (vkCreateCommandPool(C.dev, &pci, nullptr, &pool) != VK_SUCCESS) return ++j.bad, nullptr;
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = pool, ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, ai.commandBufferCount = 1;
    VkCommandBuffer cb = VK_NULL_HANDLE;
    VkFence fence = VK_NULL_HANDLE;
    const VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    if (vkAllocateCommandBuffers(C.dev, &ai, &cb) != VK_SUCCESS || vkCreateFence(C.dev, &fci, nullptr, &fence) != VK_SUCCESS)
        return ++j.bad, nullptr;
    for (uint32_t r = 0; r < kRounds; ++r) {
        Buf src = make_buffer(kWords * 4, VK_BUFFER_USAGE_TRANSFER_SRC_BIT), dst = make_buffer(kWords * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
        if (!src.map || !dst.map) {
            ++j.bad;
            continue;
        }
        auto* sw = reinterpret_cast<uint32_t*>(src.map);
        for (uint32_t k = 0; k < kWords; ++k) sw[k] = j.index << 24 | r << 16 | k;
        memset(dst.map, 0, kWords * 4);
        VkShaderModule vs = MODULE(kSpv_color_vert), fs = MODULE(kSpv_color_frag);
        PipeDesc pd;
        pd.vs = vs, pd.fs = fs, pd.layout = G.push_layout, pd.rp = j.rp, pd.cull = r & 1 ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
        VkPipeline p = make_pipeline(pd);
        j.bad += p == VK_NULL_HANDLE;
        vkResetCommandBuffer(cb, 0);
        VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vkBeginCommandBuffer(cb, &bi);
        const VkBufferCopy half[2] = {{0, 0, kWords * 2}, {kWords * 2, kWords * 2, kWords * 2}};
        vkCmdCopyBuffer(cb, src.buf, dst.buf, 2, half);
        VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        mb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
        vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &mb, 0, nullptr, 0, nullptr);
        vkEndCommandBuffer(cb);
        VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        si.commandBufferCount = 1, si.pCommandBuffers = &cb;
        vkResetFences(C.dev, 1, &fence);
        pthread_mutex_lock(j.queue_lock);
        const VkResult sr = vkQueueSubmit(C.queue, 1, &si, fence);
        pthread_mutex_unlock(j.queue_lock);
        if (sr != VK_SUCCESS || vkWaitForFences(C.dev, 1, &fence, VK_TRUE, UINT64_MAX) != VK_SUCCESS) ++j.bad;
        const auto* dw = reinterpret_cast<const uint32_t*>(dst.map);
        for (uint32_t k = 0; k < kWords; ++k) j.bad += dw[k] != sw[k];
        if (p) vkDestroyPipeline(C.dev, p, nullptr);
        vkDestroyShaderModule(C.dev, vs, nullptr), vkDestroyShaderModule(C.dev, fs, nullptr);
        free_buffer(src), free_buffer(dst);
        ++j.rounds;
    }
    vkDestroyFence(C.dev, fence, nullptr);
    vkDestroyCommandPool(C.dev, pool, nullptr);
    return nullptr;
}

void test_threads() {
    g_test = "threads";
    constexpr uint32_t kThreads = 4;
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    pthread_mutex_t ql;
    pthread_mutex_init(&ql, nullptr);
    ThreadJob jobs[kThreads];
    pthread_t th[kThreads];
    bool started[kThreads] = {};
    for (uint32_t i = 0; i < kThreads; ++i) {
        jobs[i].index = i, jobs[i].rp = rp, jobs[i].queue_lock = &ql;
        started[i] = pthread_create(&th[i], nullptr, thread_job, &jobs[i]) == 0;
        check(started[i], "pthread_create");
    }
    for (uint32_t i = 0; i < kThreads; ++i) {
        if (!started[i]) continue;
        pthread_join(th[i], nullptr);
        char msg[96];
        snprintf(msg, sizeof(msg), "thread %u: %u rounds, %u wrong words or failed calls", i, jobs[i].rounds, jobs[i].bad);
        check(jobs[i].rounds == 6 && !jobs[i].bad, msg);
    }
    pthread_mutex_destroy(&ql);
    vkDestroyRenderPass(C.dev, rp, nullptr);
}

// Rasterizer discard: the draw still runs its vertex shader, whose stores and atomics land and whose input
// stages count in pipeline statistics; no fragment runs and the target keeps its clear colour
void test_discard_stores() {
    g_test = "discard-stores";
    if (!C.features.vertexPipelineStoresAndAtomics || !C.features.fragmentStoresAndAtomics) {
        printf("[vksuite] skip %s: vertex %u fragment %u\n", g_test, C.features.vertexPipelineStoresAndAtomics,
               C.features.fragmentStoresAndAtomics);
        return;
    }
    const VkDescriptorSetLayoutBinding lb[3] = {{0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT, nullptr},
                                                {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
                                                {2, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 3, lci.pBindings = lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    check_vk(vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl), "vkCreateDescriptorSetLayout");
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps[2] = {{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2}, {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1}};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 2, pci.pPoolSizes = ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set), "vkAllocateDescriptorSets");
    Buf vb = make_buffer(16 + 6 * 16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT), fb = make_buffer(4 + W * H * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    memset(vb.map, 0, vb.size), memset(fb.map, 0, fb.size);
    Img img = make_image(VK_FORMAT_R32_UINT, W, H, VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    const VkDescriptorBufferInfo bi[2] = {{vb.buf, 0, VK_WHOLE_SIZE}, {fb.buf, 0, VK_WHOLE_SIZE}};
    const VkDescriptorImageInfo ii{VK_NULL_HANDLE, img.view, VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet w[2] = {{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}, {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}};
    w[0].dstSet = set, w[0].descriptorCount = 2, w[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, w[0].pBufferInfo = bi;
    w[1].dstSet = set, w[1].dstBinding = 2, w[1].descriptorCount = 1, w[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    w[1].pImageInfo = &ii;
    vkUpdateDescriptorSets(C.dev, 2, w, 0, nullptr);
    VkShaderModule vs = MODULE(kSpv_stores_vert), fs = MODULE(kSpv_stores_frag);
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fbo = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = vs, pd.fs = fs, pd.layout = layout, pd.rp = rp, pd.discard = true;
    VkPipeline p = make_pipeline(pd);
    if (!check(p != VK_NULL_HANDLE, "pipeline with rasterizer discard")) return;
    const bool stats = C.features.pipelineStatisticsQuery;
    VkQueryPool qp = stats ? stats_pool(0x7ff) : VK_NULL_HANDLE;
    quad(reinterpret_cast<Vtx*>(G.vb.map), -1, -1, 0, 1, 0, 1, 0); // left half
    begin();
    barrier(img, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
    if (stats) vkCmdResetQueryPool(C.cmd, qp, 0, 1);
    const VkClearValue cc = clear_color(0, 0.5f, 1, 1);
    begin_pass(rp, fbo, &cc, 1);
    if (stats) vkCmdBeginQuery(C.cmd, qp, 0, 0);
    vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
    vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
    bind_vb();
    vkCmdDraw(C.cmd, 6, 1, 0, 0);
    if (stats) vkCmdEndQuery(C.cmd, qp, 0);
    vkCmdEndRenderPass(C.cmd);
    VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT, mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(C.cmd, VK_PIPELINE_STAGE_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1,
                         &mb, 0, nullptr, 0, nullptr);
    submit();
    const auto* v = reinterpret_cast<const uint32_t*>(vb.map);
    char msg[128];
    snprintf(msg, sizeof(msg), "vertex invocations counted: %u, at least 6", v[0]);
    check(v[0] >= 6, msg);
    bool pos = true;
    const float* f = reinterpret_cast<const float*>(vb.map + 16);
    const Vtx* q = reinterpret_cast<const Vtx*>(G.vb.map);
    for (uint32_t i = 0; i < 6; ++i)
        pos &= f[i * 4] == q[i].x && f[i * 4 + 1] == q[i].y && f[i * 4 + 2] == static_cast<float>(i) && f[i * 4 + 3] == 1.0f;
    check(pos, "vertex positions stored by gl_VertexIndex");
    const auto* fr = reinterpret_cast<const uint32_t*>(fb.map);
    snprintf(msg, sizeof(msg), "fragments counted: %u expected 0", fr[0]);
    check(fr[0] == 0, msg);
    Rgba px[W * H];
    readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
    expect_px(px, W, 2, H / 2, Rgba{0, 128, 255, 255});
    uint64_t sv[11] = {};
    if (stats && stats_results(qp, sv, 11)) {
        stats_check("input assembly vertices", sv[0], 6, 6);
        stats_check("input assembly primitives", sv[1], 2, 2);
        stats_check("vertex shader invocations", sv[2], 4, 6);
        stats_check("fragment shader invocations", sv[7], 0, 0);
    }
    if (qp) vkDestroyQueryPool(C.dev, qp, nullptr);
    vkDestroyPipeline(C.dev, p, nullptr);
    vkDestroyFramebuffer(C.dev, fbo, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    vkDestroyShaderModule(C.dev, vs, nullptr);
    vkDestroyShaderModule(C.dev, fs, nullptr);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    free_image(rt), free_image(img), free_buffer(vb), free_buffer(fb);
}

// 16 sampled and 4 storage images in one fragment shader: 20 texture units, within the per-type minimums
void test_texture_units() {
    g_test = "texture-units";
    const VkPhysicalDeviceLimits& l = C.props.limits;
    if (l.maxPerStageDescriptorSampledImages < 16 || l.maxPerStageDescriptorSamplers < 16 ||
        l.maxPerStageDescriptorStorageImages < 4 || !format_has(VK_FORMAT_R8G8B8A8_UNORM, VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT)) {
        printf("[vksuite] skip %s: %u sampled, %u storage images\n", g_test, l.maxPerStageDescriptorSampledImages,
               l.maxPerStageDescriptorStorageImages);
        return;
    }
    Img t[20];
    for (uint32_t i = 0; i < 20; ++i) { // sampled: red i + 1, storage: green i - 15
        const uint8_t v[4] = {uint8_t(i < 16 ? i + 1 : 0), uint8_t(i < 16 ? 0 : i - 15), 0, 0};
        t[i] = make_texel(VK_FORMAT_R8G8B8A8_UNORM, v, 4, 0, i >= 16);
    }
    VkSamplerCreateInfo sci{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    VkSampler smp = VK_NULL_HANDLE;
    vkCreateSampler(C.dev, &sci, nullptr, &smp);
    const VkDescriptorSetLayoutBinding lb[2] = {{0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 16, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
                                                {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 4, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}};
    VkDescriptorSetLayoutCreateInfo lci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    lci.bindingCount = 2, lci.pBindings = lb;
    VkDescriptorSetLayout dsl = VK_NULL_HANDLE;
    check_vk(vkCreateDescriptorSetLayout(C.dev, &lci, nullptr, &dsl), "vkCreateDescriptorSetLayout");
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.setLayoutCount = 1, plci.pSetLayouts = &dsl;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &layout);
    const VkDescriptorPoolSize ps[2] = {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 16}, {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 4}};
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 1, pci.poolSizeCount = 2, pci.pPoolSizes = ps;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    vkCreateDescriptorPool(C.dev, &pci, nullptr, &pool);
    VkDescriptorSetAllocateInfo sai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sai.descriptorPool = pool, sai.descriptorSetCount = 1, sai.pSetLayouts = &dsl;
    VkDescriptorSet set = VK_NULL_HANDLE;
    check_vk(vkAllocateDescriptorSets(C.dev, &sai, &set), "vkAllocateDescriptorSets");
    VkDescriptorImageInfo ii[20];
    for (uint32_t i = 0; i < 20; ++i)
        ii[i] = {smp, t[i].view, i < 16 ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL : VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet w[2] = {{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}, {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET}};
    for (uint32_t k = 0; k < 2; ++k)
        w[k].dstSet = set, w[k].dstBinding = k, w[k].descriptorCount = lb[k].descriptorCount,
        w[k].descriptorType = lb[k].descriptorType, w[k].pImageInfo = ii + 16 * k;
    vkUpdateDescriptorSets(C.dev, 2, w, 0, nullptr);
    VkShaderModule fs = module(kSpv_units_frag, sizeof(kSpv_units_frag));
    Img rt = make_image(kColorFmt, W, H, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
    VkRenderPass rp = make_pass(1, VK_FORMAT_UNDEFINED);
    VkFramebuffer fb = make_fb(rp, &rt.view, 1);
    PipeDesc pd;
    pd.vs = G.tex_vs, pd.fs = fs, pd.layout = layout, pd.rp = rp, pd.color_input = false;
    VkPipeline p = make_pipeline(pd);
    if (check(p != VK_NULL_HANDLE, "pipeline with 20 texture units")) {
        const float pos[12] = {-1, -1, 1, -1, 1, 1, -1, -1, 1, 1, -1, 1};
        memcpy(G.vb.map, pos, sizeof(pos));
        const VkClearValue cc = clear_color(0, 0, 0, 1);
        begin();
        begin_pass(rp, fb, &cc, 1);
        vkCmdBindPipeline(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
        vkCmdBindDescriptorSets(C.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &set, 0, nullptr);
        bind_vb();
        vkCmdDraw(C.cmd, 6, 1, 0, 0);
        vkCmdEndRenderPass(C.cmd);
        submit();
        Rgba px[W * H];
        readback(rt, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, px);
        expect_px(px, W, W / 2, H / 2, {136, 10, 0, 0}); // red 1 + .. + 16, green 1 + .. + 4
        vkDestroyPipeline(C.dev, p, nullptr);
    }
    vkDestroyFramebuffer(C.dev, fb, nullptr);
    vkDestroyRenderPass(C.dev, rp, nullptr);
    free_image(rt);
    vkDestroyShaderModule(C.dev, fs, nullptr);
    vkDestroyDescriptorPool(C.dev, pool, nullptr);
    vkDestroyPipelineLayout(C.dev, layout, nullptr);
    vkDestroyDescriptorSetLayout(C.dev, dsl, nullptr);
    vkDestroySampler(C.dev, smp, nullptr);
    for (Img& x : t) free_image(x);
}

// Each group of a 3D grid and of a grid beyond one launch of VRAM shared memory runs exactly once
void test_compute_groups() {
    g_test = "compute-groups";
    if (!g_compute) return;
    const VkDescriptorType t = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    CsPipe cs[2] = {make_cs(kSpv_groupid_comp, sizeof(kSpv_groupid_comp), &t, 1, 0),
                    make_cs(kSpv_groups_comp, sizeof(kSpv_groups_comp), &t, 1, 0)};
    const uint32_t grids[3][4] = {{3, 2, 4, 0}, {3, 2, 4, 1}, {1500, 1, 1, 1}}; // x, y, z, with 16 KiB shared memory
    for (const auto& g : grids) {
        CsPipe& c = cs[g[3]];
        const uint32_t n = g[0] * g[1] * g[2];
        Buf b = make_buffer(4 + n * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        memset(b.map, 0, b.size);
        cs_buffer(c, 0, t, b, 0, VK_WHOLE_SIZE);
        begin();
        bind_cs(c);
        vkCmdDispatch(C.cmd, g[0], g[1], g[2]);
        cs_memory_barrier();
        submit();
        const auto* v = reinterpret_cast<const uint32_t*>(b.map);
        auto* seen = static_cast<uint8_t*>(calloc(n, 1));
        uint32_t bad = 0, first = 0;
        for (uint32_t i = 0; i < n && i < v[0] && seen; ++i) {
            const uint32_t x = v[1 + i] & 0xfff, y = v[1 + i] >> 12 & 0xfff, z = v[1 + i] >> 24;
            const uint32_t k = (z * g[1] + y) * g[0] + x;
            if ((x >= g[0] || y >= g[1] || z >= g[2] || seen[k]++) && !bad++) first = v[1 + i];
        }
        char msg[160];
        snprintf(msg, sizeof(msg), "%ux%ux%u groups%s each once: %u recorded, %u wrong, first (%u %u %u)", g[0], g[1], g[2],
                 g[3] ? " with shared memory" : "", v[0], bad, first & 0xfff, first >> 12 & 0xfff, first >> 24);
        check(seen && v[0] == n && !bad, msg);
        free(seen);
        free_buffer(b);
    }
    free_cs(cs[0]);
    free_cs(cs[1]);
}

void test_views_pools() {
    g_test = "views-pools";
    VkFormatProperties fp;
    vkGetPhysicalDeviceFormatProperties(C.phys, VK_FORMAT_R32_SFLOAT, &fp);
    if (fp.bufferFeatures & VK_FORMAT_FEATURE_UNIFORM_TEXEL_BUFFER_BIT) {
        Buf b = make_buffer(256, VK_BUFFER_USAGE_UNIFORM_TEXEL_BUFFER_BIT);
        VkBufferViewCreateInfo ci{VK_STRUCTURE_TYPE_BUFFER_VIEW_CREATE_INFO};
        ci.buffer = b.buf, ci.format = VK_FORMAT_R32_SFLOAT, ci.range = VK_WHOLE_SIZE;
        VkBufferView v = VK_NULL_HANDLE;
        check_vk(vkCreateBufferView(C.dev, &ci, nullptr, &v), "vkCreateBufferView");
        vkDestroyBufferView(C.dev, v, nullptr);
        free_buffer(b);
    }
    VkCommandPoolCreateInfo cpci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    VkCommandPool pool = VK_NULL_HANDLE;
    vkCreateCommandPool(C.dev, &cpci, nullptr, &pool);
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = pool, ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, ai.commandBufferCount = 3;
    VkCommandBuffer cbs[3]{};
    check_vk(vkAllocateCommandBuffers(C.dev, &ai, cbs), "allocate 3 command buffers");
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    vkBeginCommandBuffer(cbs[0], &bi);
    vkCmdSetLineWidth(cbs[0], 1.0f);
    vkCmdSetDepthBias(cbs[0], 0.0f, 0.0f, 0.0f);
    vkCmdSetDepthBounds(cbs[0], 0.0f, 1.0f);
    const VkViewport vp{0, 0, W, H, 0, 1};
    vkCmdSetViewport(cbs[0], 0, 1, &vp);
    check_vk(vkEndCommandBuffer(cbs[0]), "dynamic state recording");
    check_vk(vkResetCommandPool(C.dev, pool, VK_COMMAND_POOL_RESET_RELEASE_RESOURCES_BIT), "vkResetCommandPool");
    vkFreeCommandBuffers(C.dev, pool, 3, cbs);
    vkDestroyCommandPool(C.dev, pool, nullptr);
}

bool init() {
    g_test = "init";
    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "vksuite", app.apiVersion = VK_API_VERSION_1_0;
    VkInstanceCreateInfo ici{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    ici.pApplicationInfo = &app;
    if (!check_vk(vkCreateInstance(&ici, nullptr, &C.inst), "vkCreateInstance")) return false;
    uint32_t n = 1;
    VkResult r = vkEnumeratePhysicalDevices(C.inst, &n, &C.phys);
    if (!check((r == VK_SUCCESS || r == VK_INCOMPLETE) && n == 1, "physical device")) return false;
    vkGetPhysicalDeviceProperties(C.phys, &C.props);
    vkGetPhysicalDeviceFeatures(C.phys, &C.features);
    vkGetPhysicalDeviceMemoryProperties(C.phys, &C.mem);
    printf("[vksuite] device: %s (api %u.%u.%u)\n", C.props.deviceName, VK_API_VERSION_MAJOR(C.props.apiVersion),
           VK_API_VERSION_MINOR(C.props.apiVersion), VK_API_VERSION_PATCH(C.props.apiVersion));
    const VkFormat zfmts[2] = {VK_FORMAT_D32_SFLOAT, VK_FORMAT_D16_UNORM};
    for (VkFormat f : zfmts) {
        VkFormatProperties fp;
        vkGetPhysicalDeviceFormatProperties(C.phys, f, &fp);
        if ((fp.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT) && C.depth_fmt == VK_FORMAT_UNDEFINED)
            C.depth_fmt = f;
    }
    const VkFormat dsfmts[2] = {VK_FORMAT_D24_UNORM_S8_UINT, VK_FORMAT_D32_SFLOAT_S8_UINT};
    for (VkFormat f : dsfmts) {
        VkFormatProperties fp;
        vkGetPhysicalDeviceFormatProperties(C.phys, f, &fp);
        if ((fp.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT) && C.ds_fmt == VK_FORMAT_UNDEFINED) C.ds_fmt = f;
    }
    const float prio = 1.0f;
    VkDeviceQueueCreateInfo qci{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    qci.queueFamilyIndex = 0, qci.queueCount = 1, qci.pQueuePriorities = &prio;
    VkPhysicalDeviceFeatures want{};
    want.multiDrawIndirect = C.features.multiDrawIndirect;
    want.occlusionQueryPrecise = C.features.occlusionQueryPrecise;
    want.wideLines = C.features.wideLines;
    want.samplerAnisotropy = C.features.samplerAnisotropy;
    want.alphaToOne = C.features.alphaToOne;
    want.sampleRateShading = C.features.sampleRateShading;
    want.dualSrcBlend = C.features.dualSrcBlend;
    want.multiViewport = C.features.multiViewport;
    want.shaderCullDistance = C.features.shaderCullDistance;
    want.geometryShader = C.features.geometryShader;
    want.tessellationShader = C.features.tessellationShader;
    want.shaderTessellationAndGeometryPointSize = C.features.shaderTessellationAndGeometryPointSize;
    want.shaderClipDistance = C.features.shaderClipDistance;
    want.robustBufferAccess = C.features.robustBufferAccess;
    want.shaderStorageImageExtendedFormats = C.features.shaderStorageImageExtendedFormats;
    VkDeviceCreateInfo dci{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    dci.queueCreateInfoCount = 1, dci.pQueueCreateInfos = &qci, dci.pEnabledFeatures = &want;
    uint32_t next = 0;
    vkEnumerateDeviceExtensionProperties(C.phys, nullptr, &next, nullptr);
    auto* exts = static_cast<VkExtensionProperties*>(calloc(next, sizeof(VkExtensionProperties)));
    vkEnumerateDeviceExtensionProperties(C.phys, nullptr, &next, exts);
    for (uint32_t i = 0; i < next; ++i) {
        C.viewport_layer |= !strcmp(exts[i].extensionName, VK_EXT_SHADER_VIEWPORT_INDEX_LAYER_EXTENSION_NAME);
        C.mirror_clamp |= !strcmp(exts[i].extensionName, VK_KHR_SAMPLER_MIRROR_CLAMP_TO_EDGE_EXTENSION_NAME);
    }
    free(exts);
    const char* ext_names[2];
    if (C.viewport_layer) ext_names[dci.enabledExtensionCount++] = VK_EXT_SHADER_VIEWPORT_INDEX_LAYER_EXTENSION_NAME;
    if (C.mirror_clamp) ext_names[dci.enabledExtensionCount++] = VK_KHR_SAMPLER_MIRROR_CLAMP_TO_EDGE_EXTENSION_NAME;
    dci.ppEnabledExtensionNames = ext_names;
    if (!check_vk(vkCreateDevice(C.phys, &dci, nullptr, &C.dev), "vkCreateDevice")) return false;
    vkGetDeviceQueue(C.dev, 0, 0, &C.queue);
    VkCommandPoolCreateInfo cpci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    vkCreateCommandPool(C.dev, &cpci, nullptr, &C.pool);
    VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = C.pool, ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, ai.commandBufferCount = 1;
    vkAllocateCommandBuffers(C.dev, &ai, &C.cmd);
    VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    vkCreateFence(C.dev, &fci, nullptr, &C.fence);

    G.color_vs = MODULE(kSpv_color_vert), G.color_fs = MODULE(kSpv_color_frag), G.ubo_fs = MODULE(kSpv_ubo_frag);
    G.tex_vs = MODULE(kSpv_tex_vert), G.tex_fs = MODULE(kSpv_tex_frag), G.sep_fs = MODULE(kSpv_separate_frag);
    G.mrt_fs = MODULE(kSpv_mrt_frag), G.spec_fs = MODULE(kSpv_spec_frag);
    G.arr_fs = MODULE(kSpv_arr_frag), G.unorm_fs = MODULE(kSpv_unorm_frag), G.uint_fs = MODULE(kSpv_uint_frag);
    G.inst_vs = MODULE(kSpv_inst_vert), G.texbuf_fs = MODULE(kSpv_texbuf_frag);
    G.vary_vs = MODULE(kSpv_vary_vert), G.vary_fs = MODULE(kSpv_vary_frag);
    const VkPushConstantRange pcr{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(PushBlock)};
    VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    plci.pushConstantRangeCount = 1, plci.pPushConstantRanges = &pcr;
    vkCreatePipelineLayout(C.dev, &plci, nullptr, &G.push_layout);
    G.vb = make_buffer(64 * 6 * sizeof(Vtx), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    return true;
}

void shutdown() {
    free_buffer(G.vb);
    vkDestroyPipelineLayout(C.dev, G.push_layout, nullptr);
    const VkShaderModule mods[15] = {G.color_vs, G.color_fs, G.ubo_fs,   G.tex_vs,  G.tex_fs,  G.sep_fs,    G.mrt_fs, G.spec_fs,
                                     G.arr_fs,   G.unorm_fs, G.uint_fs,  G.inst_vs, G.texbuf_fs, G.vary_vs, G.vary_fs};
    for (VkShaderModule m : mods)
        vkDestroyShaderModule(C.dev, m, nullptr);
    vkDestroyFence(C.dev, C.fence, nullptr);
    vkFreeCommandBuffers(C.dev, C.pool, 1, &C.cmd);
    vkDestroyCommandPool(C.dev, C.pool, nullptr);
    vkDestroyDevice(C.dev, nullptr);
    vkDestroyInstance(C.inst, nullptr);
}

} // namespace

#if __STDC_HOSTED__
int main() {
#else
extern "C" int main() { // krnl libc entry
#endif
    test_instance_queries();
    if (init()) {
        test_physical_device();
        test_proc_addr();
        test_allocator();
        test_memory();
        test_buffers();
        test_clear_copy_image();
        test_copy_rows(VK_FORMAT_R8_UNORM, 1, "copy-rows-1");
        test_copy_rows(VK_FORMAT_R16_SFLOAT, 2, "copy-rows-2");
        test_copy_rows(VK_FORMAT_R8G8B8A8_UNORM, 4, "copy-rows-4");
        test_copy_rows(VK_FORMAT_R16G16B16A16_SFLOAT, 8, "copy-rows-8");
        test_copy_rows(VK_FORMAT_R32G32B32A32_SFLOAT, 16, "copy-rows-16");
        test_draw();
    test_no_attachments(1);
    test_no_attachments(4);
    test_variable_rate();
    test_cull_distance();
        test_depth_stencil();
        test_depth_bounds();
        test_depth_clear_copy();
        test_ubo_dynamic();
        test_texture();
        test_image_views();
        test_anisotropy();
        if (C.mirror_clamp) test_mirror_clamp();
        else printf("[vksuite] no mirrored clamp to the edge\n");
        test_formats();
        test_bc_formats();
        test_texel_buffer();
        test_varyings();
        test_blit();
        test_clear_attachments();
        test_indirect_indexed();
        test_subpasses_mrt();
        test_secondary();
        test_blend_constants_spec();
        test_linear_image();
        test_instancing();
        test_vertex_formats();
        test_depth_bias();
        test_line_width();
        test_sync();
        test_host_events();
        test_memory_in_flight();
        test_queries_cache();
        test_timestamps();
        test_views_pools();
        test_dual_source();
        test_multisample();
        test_geometry();
        test_tessellation();
        test_compute_limits();
        test_compute_ssbo();
        test_compute_event();
        test_compute_shared();
        test_compute_shared_atomics();
        test_compute_atomics();
        test_compute_image();
        test_compute_indirect();
        test_compute_groups();
        test_compute_texel_buffer();
        test_compute_exchange();
        test_compute_formats(false);
        test_compute_formats(true);
        test_compute_packed_formats();
        test_compute_gather();
        test_compute_scratch();
        test_dynamic_indexing();
        test_pipeline_statistics();
        test_compute_graphics();
        test_storage_graphics(false);
        test_storage_graphics(true);
        test_texture_units();
        test_graphics_stores();
        test_discard_stores();
        test_two_devices();
        test_threads();
        shutdown();
    }
    printf("[vksuite] %d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
