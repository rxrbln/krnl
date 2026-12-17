// An endless draw in Vulkan: who gets VK_ERROR_DEVICE_LOST and as what the server counts them. Three processes: one hangs
// the GPU, one has work queued behind it, one has none. The first two go on with a new device. With an argument: only one
// process that hangs. "busy": all three while other programs draw. "long": a draw that makes progress for hours, "refused": a
// process that hangs the GPU three times.
// Needs a driver that resets the GPU, so no test script starts it.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "vk/vk_int.h"
#include "abi/endian.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "libc/unistd.h"
#include "shaders.h"

namespace {

constexpr uint32_t kW = 64, kH = 64;
const char* who = "";
bool others_draw = false;
int checks, failed;

uint64_t ms() { timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return uint64_t(t.tv_sec) * 1000 + t.tv_nsec / 1000000; }
void pause_ms(uint32_t n) { const timespec t{n / 1000, long(n % 1000) * 1000000}; nanosleep(&t, nullptr); }
void check(bool ok, const char* what, long got = 0) {
    ++checks;
    if (!ok) ++failed, printf("%s: FAIL %s (%ld)\n", who, what, got);
}
void want(VkResult got, VkResult expected, const char* what) { check(got == expected, what, got); }

VkInstance inst;
VkPhysicalDevice phys;

struct Dev {
    VkDevice d = VK_NULL_HANDLE;
    VkQueue q;
    VkImage img;
    VkImageView view;
    VkRenderPass pass;
    VkFramebuffer fb;
    VkPipelineLayout layout;
    VkPipeline pipe;
    VkBuffer buf;
    VkDeviceMemory mem[2];
    VkCommandPool pool;
    VkCommandBuffer cmd;
    VkFence fence;
    VkQueryPool query;
    uint32_t* px = nullptr;

    VkDeviceMemory memory(const VkMemoryRequirements& r, VkMemoryPropertyFlags flags) {
        VkPhysicalDeviceMemoryProperties p;
        vkGetPhysicalDeviceMemoryProperties(phys, &p);
        VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, nullptr, r.size, 0};
        while (ai.memoryTypeIndex < p.memoryTypeCount && !((r.memoryTypeBits >> ai.memoryTypeIndex & 1) &&
               (p.memoryTypes[ai.memoryTypeIndex].propertyFlags & flags) == flags)) ++ai.memoryTypeIndex;
        VkDeviceMemory m = VK_NULL_HANDLE;
        want(vkAllocateMemory(d, &ai, nullptr, &m), VK_SUCCESS, "memory");
        return m;
    }
    VkShaderModule module(const uint32_t* code, size_t bytes) {
        VkShaderModuleCreateInfo ci{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO, nullptr, 0, bytes, code};
        VkShaderModule m = VK_NULL_HANDLE;
        want(vkCreateShaderModule(d, &ci, nullptr, &m), VK_SUCCESS, "shader module");
        return m;
    }
    bool open() {
        const float prio = 1;
        VkDeviceQueueCreateInfo qi{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO, nullptr, 0, 0, 1, &prio};
        VkDeviceCreateInfo di{};
        di.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, di.queueCreateInfoCount = 1, di.pQueueCreateInfos = &qi;
        const VkResult r = vkCreateDevice(phys, &di, nullptr, &d);
        want(r, VK_SUCCESS, "device");
        if (r != VK_SUCCESS) return false;
        vkGetDeviceQueue(d, 0, 0, &q);
        VkImageCreateInfo ii{};
        ii.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO, ii.imageType = VK_IMAGE_TYPE_2D, ii.format = VK_FORMAT_R8G8B8A8_UNORM;
        ii.extent = {kW, kH, 1}, ii.mipLevels = ii.arrayLayers = 1, ii.samples = VK_SAMPLE_COUNT_1_BIT;
        ii.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        want(vkCreateImage(d, &ii, nullptr, &img), VK_SUCCESS, "image");
        VkMemoryRequirements mr;
        vkGetImageMemoryRequirements(d, img, &mr), mem[0] = memory(mr, 0), vkBindImageMemory(d, img, mem[0], 0);
        VkImageViewCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO, vi.image = img, vi.viewType = VK_IMAGE_VIEW_TYPE_2D, vi.format = ii.format;
        vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        want(vkCreateImageView(d, &vi, nullptr, &view), VK_SUCCESS, "view");
        VkBufferCreateInfo bi{};
        bi.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, bi.size = kW * kH * 4, bi.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        want(vkCreateBuffer(d, &bi, nullptr, &buf), VK_SUCCESS, "buffer");
        vkGetBufferMemoryRequirements(d, buf, &mr);
        mem[1] = memory(mr, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        vkBindBufferMemory(d, buf, mem[1], 0);
        want(vkMapMemory(d, mem[1], 0, VK_WHOLE_SIZE, 0, reinterpret_cast<void**>(&px)), VK_SUCCESS, "map");

        VkAttachmentDescription at{};
        at.format = ii.format, at.samples = VK_SAMPLE_COUNT_1_BIT, at.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR, at.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        at.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE, at.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        at.finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        const VkAttachmentReference ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription sp{};
        sp.colorAttachmentCount = 1, sp.pColorAttachments = &ref;
        VkRenderPassCreateInfo ri{};
        ri.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO, ri.attachmentCount = 1, ri.pAttachments = &at, ri.subpassCount = 1, ri.pSubpasses = &sp;
        want(vkCreateRenderPass(d, &ri, nullptr, &pass), VK_SUCCESS, "render pass");
        VkFramebufferCreateInfo fi{};
        fi.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO, fi.renderPass = pass, fi.attachmentCount = 1, fi.pAttachments = &view;
        fi.width = kW, fi.height = kH, fi.layers = 1;
        want(vkCreateFramebuffer(d, &fi, nullptr, &fb), VK_SUCCESS, "framebuffer");

        const VkPushConstantRange pr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, 8};
        VkPipelineLayoutCreateInfo li{};
        li.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO, li.pushConstantRangeCount = 1, li.pPushConstantRanges = &pr;
        want(vkCreatePipelineLayout(d, &li, nullptr, &layout), VK_SUCCESS, "layout");
        const VkShaderModule vs = module(kSpv_full_vert, sizeof(kSpv_full_vert)), fs = module(kSpv_endless_frag, sizeof(kSpv_endless_frag));
        VkPipelineShaderStageCreateInfo st[2] = {};
        st[0].sType = st[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, st[0].pName = st[1].pName = "main";
        st[0].stage = VK_SHADER_STAGE_VERTEX_BIT, st[0].module = vs, st[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT, st[1].module = fs;
        VkPipelineVertexInputStateCreateInfo in{};
        in.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO, ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        const VkViewport vp{0, 0, kW, kH, 0, 1};
        const VkRect2D sc{{0, 0}, {kW, kH}};
        VkPipelineViewportStateCreateInfo vps{};
        vps.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO, vps.viewportCount = vps.scissorCount = 1, vps.pViewports = &vp, vps.pScissors = &sc;
        VkPipelineRasterizationStateCreateInfo rs{};
        rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO, rs.lineWidth = 1;
        VkPipelineMultisampleStateCreateInfo ss{};
        ss.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO, ss.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        VkPipelineColorBlendAttachmentState ba{};
        ba.colorWriteMask = 15;
        VkPipelineColorBlendStateCreateInfo bs{};
        bs.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO, bs.attachmentCount = 1, bs.pAttachments = &ba;
        VkGraphicsPipelineCreateInfo pi{};
        pi.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO, pi.stageCount = 2, pi.pStages = st, pi.pVertexInputState = &in;
        pi.pInputAssemblyState = &ia, pi.pViewportState = &vps, pi.pRasterizationState = &rs, pi.pMultisampleState = &ss;
        pi.pColorBlendState = &bs, pi.layout = layout, pi.renderPass = pass;
        want(vkCreateGraphicsPipelines(d, VK_NULL_HANDLE, 1, &pi, nullptr, &pipe), VK_SUCCESS, "pipeline");
        vkDestroyShaderModule(d, vs, nullptr), vkDestroyShaderModule(d, fs, nullptr);

        VkCommandPoolCreateInfo ci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO, nullptr, VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT, 0};
        vkCreateCommandPool(d, &ci, nullptr, &pool);
        VkCommandBufferAllocateInfo ca{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, nullptr, pool, VK_COMMAND_BUFFER_LEVEL_PRIMARY, 1};
        vkAllocateCommandBuffers(d, &ca, &cmd);
        VkFenceCreateInfo fc{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO, nullptr, 0};
        vkCreateFence(d, &fc, nullptr, &fence);
        VkQueryPoolCreateInfo qc{};
        qc.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO, qc.queryType = VK_QUERY_TYPE_OCCLUSION, qc.queryCount = 1;
        vkCreateQueryPool(d, &qc, nullptr, &query);
        return true;
    }
    // The copy sends the mapped memory first, for which the server waits: without it draws queue up behind those of others
    VkResult draw(int k, int n, bool copy = true, uint32_t instances = 1) {
        VkCommandBufferBeginInfo b{};
        b.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
        vkResetFences(d, 1, &fence), vkBeginCommandBuffer(cmd, &b);
        vkCmdResetQueryPool(cmd, query, 0, 1);
        const VkClearValue black{};
        VkRenderPassBeginInfo r{};
        r.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO, r.renderPass = pass, r.framebuffer = fb, r.renderArea = {{0, 0}, {kW, kH}};
        r.clearValueCount = 1, r.pClearValues = &black;
        vkCmdBeginRenderPass(cmd, &r, VK_SUBPASS_CONTENTS_INLINE), vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
        const int push[2] = {k, n};
        vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, 8, push);
        vkCmdBeginQuery(cmd, query, 0, VK_QUERY_CONTROL_PRECISE_BIT), vkCmdDraw(cmd, 3, instances, 0, 0), vkCmdEndQuery(cmd, query, 0);
        vkCmdEndRenderPass(cmd);
        VkBufferImageCopy c{};
        c.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, c.imageExtent = {kW, kH, 1};
        if (copy) vkCmdCopyImageToBuffer(cmd, img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, buf, 1, &c);
        vkEndCommandBuffer(cmd);
        VkSubmitInfo s{};
        s.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO, s.commandBufferCount = 1, s.pCommandBuffers = &cmd;
        return vkQueueSubmit(q, 1, &s, fence);
    }
    VkResult wait() {
        const VkResult r = vkWaitForFences(d, 1, &fence, VK_TRUE, ~0ull);
        return r == VK_SUCCESS ? vkQueueWaitIdle(q) : r; // the commands ran
    }
    void right(const char* what) {
        for (uint32_t i = 0; i < kW * kH; ++i) px[i] = 0x55555555;
        VkResult r = draw(0, 10);
        if (r == VK_SUCCESS) r = wait();
        want(r, VK_SUCCESS, what);
        uint64_t samples = 0;
        want(vkGetQueryPoolResults(d, query, 0, 1, 8, &samples, 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT), VK_SUCCESS, "query result");
        check(samples == kW * kH, "samples", long(samples));
        long bad = 0;
        for (uint32_t i = 0; i < kW * kH; ++i) bad += px[i] != (i & 1 ? 0xffffff00u : 0xff00ff00u);
        check(!bad, "pixels", bad);
    }
    void lost() {
        uint64_t v;
        want(vkWaitForFences(d, 1, &fence, VK_TRUE, 0), VK_ERROR_DEVICE_LOST, "vkWaitForFences");
        want(vkGetFenceStatus(d, fence), VK_ERROR_DEVICE_LOST, "vkGetFenceStatus");
        want(vkQueueWaitIdle(q), VK_ERROR_DEVICE_LOST, "vkQueueWaitIdle"), want(vkDeviceWaitIdle(d), VK_ERROR_DEVICE_LOST, "vkDeviceWaitIdle");
        want(vkGetQueryPoolResults(d, query, 0, 1, 8, &v, 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT), VK_ERROR_DEVICE_LOST, "vkGetQueryPoolResults");
        want(draw(0, 1), VK_ERROR_DEVICE_LOST, "vkQueueSubmit");
    }
    void close() {
        vkDestroyQueryPool(d, query, nullptr), vkDestroyFence(d, fence, nullptr), vkDestroyCommandPool(d, pool, nullptr);
        vkDestroyPipeline(d, pipe, nullptr), vkDestroyPipelineLayout(d, layout, nullptr), vkDestroyFramebuffer(d, fb, nullptr);
        vkDestroyRenderPass(d, pass, nullptr), vkDestroyImageView(d, view, nullptr), vkDestroyImage(d, img, nullptr);
        vkDestroyBuffer(d, buf, nullptr), vkFreeMemory(d, mem[0], nullptr), vkFreeMemory(d, mem[1], nullptr), vkDestroyDevice(d, nullptr);
    }
};

// What the server counts for a device (its own gpu-srv client)
void counts(const Dev& dev, uint32_t guilty, uint32_t innocent, uint32_t unknown) {
    vki::Window w(dev.d->file);
    const uint8_t* res = w.payload();
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kResetStatus), r.cs_shm_id = w.id, r.cs_shm_off = sizeof(abi::DrmReq);
    check(w.call(r, nullptr), "reset status");
    const uint32_t g = abi::rd_le32(res + 4), i = abi::rd_le32(res + 8), u = abi::rd_le32(res + 12);
    printf("%s: guilty %u, innocent %u, unknown %u, flags %x\n", who, g, i, u, abi::rd_le32(res + 16));
    check(g == guilty && i == innocent && u == unknown, "the counts");
}

bool begin() {
    VkInstanceCreateInfo ii{};
    ii.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    uint32_t n = 1;
    if (vkCreateInstance(&ii, nullptr, &inst) != VK_SUCCESS || vkEnumeratePhysicalDevices(inst, &n, &phys) < 0 || !n) return printf("%s: no Vulkan\n", who), false;
    return true;
}

int end() { return printf("%s: %d checks, %d failed\n", who, checks, failed), failed != 0; }

// Draws all the time, one draw after the other, so one waits behind the endless one
// others_draw: the server may have waited for another program, then nothing of this one was on the engine
int queued() {
    who = "queued";
    Dev a, b;
    if (!begin() || !a.open()) return 1;
    const uint64_t t = ms();
    VkResult r = VK_SUCCESS;
    uint32_t n = 0;
    uint64_t longest = 0, at = 0;
    long wrong = 0;
    for (; r == VK_SUCCESS && ms() - t < 8000; ++n) {
        const uint64_t t1 = ms();
        uint64_t samples = 0;
        if ((r = a.draw(0, 10, false)) == VK_SUCCESS) r = vkGetQueryPoolResults(a.d, a.query, 0, 1, 8, &samples, 8, VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT);
        wrong += r == VK_SUCCESS && samples != kW * kH;
        if (ms() - t1 > longest) longest = ms() - t1, at = n;
    }
    printf("%s: longest draw %lu ms, number %lu\n", who, static_cast<unsigned long>(longest), static_cast<unsigned long>(at));
    check(!wrong, "wrong samples without an error", wrong);
    printf("%s: result %d after %u draws and %lu ms\n", who, r, n, static_cast<unsigned long>(ms() - t));
    if (others_draw && r == VK_SUCCESS) a.right("nothing was lost"), counts(a, 0, 0, 0);
    else want(r, VK_ERROR_DEVICE_LOST, "its work was lost"), a.lost(), counts(a, 0, 1, 0);
    if (b.open()) b.right("a new device"), b.close();
    a.close();
    return end();
}

// Has no work while the GPU hangs
int without() {
    who = "without work";
    Dev a;
    if (!begin() || !a.open()) return 1;
    a.right("before"), pause_ms(5000), a.right("after"), counts(a, 0, 0, 0), a.close();
    return end();
}

int hangs(bool alone) {
    who = alone ? "alone" : "hangs";
    Dev a, b;
    if (!begin() || !a.open()) return 1;
    a.right("before");
    const uint64_t t = ms();
    VkResult r = a.draw(1, 1, false);
    const bool at_submit = r != VK_SUCCESS; // which waits when the host reads what the commands wrote
    if (!at_submit) r = a.wait();
    printf("%s: result %d of %s after %lu ms\n", who, r, at_submit ? "vkQueueSubmit" : "the wait", static_cast<unsigned long>(ms() - t));
    want(r, VK_ERROR_DEVICE_LOST, "the endless draw"), a.lost(), counts(a, 1, 0, 0);
    if (b.open()) b.right("a new device"), counts(b, 0, 0, 0), b.right("again"), a.lost(), b.right("beside the lost one"), b.close();
    a.close();
    return end();
}

int takes_long() {
    who = "long";
    Dev a, b;
    if (!begin() || !a.open()) return 1;
    a.right("before");
    const uint64_t t = ms();
    VkResult r = a.draw(0, 1000, false, 1u << 24); // the most instances the server takes
    if (r == VK_SUCCESS) r = a.wait();
    const uint64_t took = ms() - t;
    printf("%s: result %d after %lu ms\n", who, r, static_cast<unsigned long>(took));
    want(r, VK_ERROR_DEVICE_LOST, "the long draw"), check(took >= 9500 && took < 12000, "the time limit", long(took)), counts(a, 1, 0, 0);
    if (b.open()) b.right("a new device"), b.close();
    a.close();
    return end();
}

// The other process starts with its work after the last reset
int refused() {
    int done[2];
    if (pipe(done)) return 1;
    const pid_t other = fork();
    if (!other) {
        who = "other process";
        char c;
        close(done[1]), (void)read(done[0], &c, 1);
        Dev a;
        if (!begin() || !a.open()) exit(1);
        a.right("after the refusal"), counts(a, 0, 0, 0), a.close(), exit(end());
    }
    who = "refused";
    if (!begin()) return 1;
    for (uint32_t i = 1; i <= 3; ++i) {
        Dev a;
        if (!a.open()) return 1;
        VkResult r = a.draw(1, 1, false);
        if (r == VK_SUCCESS) r = a.wait();
        want(r, VK_ERROR_DEVICE_LOST, "the endless draw"), counts(a, 1, 0, 0), a.close();
    }
    const float prio = 1;
    VkDeviceQueueCreateInfo qi{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO, nullptr, 0, 0, 1, &prio};
    VkDeviceCreateInfo di{};
    di.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, di.queueCreateInfoCount = 1, di.pQueueCreateInfos = &qi;
    VkDevice d;
    want(vkCreateDevice(phys, &di, nullptr, &d), VK_ERROR_DEVICE_LOST, "a fourth device");
    close(done[0]), close(done[1]);
    int st = -1;
    waitpid(other, &st, 0), check(!st, "the other process", st);
    return end();
}

} // namespace

extern "C" int main(int argc, char** argv) {
    others_draw = argc > 1 && !strcmp(argv[1], "busy");
    if (argc > 1 && !others_draw) return !strcmp(argv[1], "long") ? takes_long() : !strcmp(argv[1], "refused") ? refused() : hangs(true);
    int (*const others[])() = {queued, without};
    pid_t pid[2];
    for (int i = 0; i < 2; ++i)
        if ((pid[i] = fork()) == 0) exit(others[i]());
    pause_ms(1000);
    int rc = hangs(false);
    for (pid_t p : pid) {
        int st = -1;
        if (p > 0) waitpid(p, &st, 0);
        rc |= st != 0;
    }
    printf("vklost: %s\n", rc ? "FAILED" : "passed");
    return rc;
}
