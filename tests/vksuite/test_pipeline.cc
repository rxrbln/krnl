// Vulkan 1.0 conformance suite: formats, pipelines, sync, queries, multi-device and threading tests
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vksuite_priv.h"
#include "shaders.h"
#include "core/util/bptc.h"

#include <pthread.h>
#include <time.h>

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

// 3D blits take the source slice of each destination slice centre, rounded down also when a range is reversed
// (Vulkan 1.3 section 20.5: w = floor((k + 1/2 - dstOffset[0].z) * scale_w + srcOffset[0].z) of NEAREST); LINEAR
// filters between the slices around w - 1/2, clamped to the edge
void test_blit_3d() {
    g_test = "blit-3d";
    constexpr uint32_t E = 4, D = 4;
    if (C.props.limits.maxImageDimension3D < D) return;
    auto make3d = [] {
        Img r;
        r.fmt = kColorFmt, r.w = E, r.h = E;
        VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        ci.imageType = VK_IMAGE_TYPE_3D, ci.format = kColorFmt, ci.extent = {E, E, D}, ci.mipLevels = 1, ci.arrayLayers = 1;
        ci.samples = VK_SAMPLE_COUNT_1_BIT, ci.tiling = VK_IMAGE_TILING_OPTIMAL;
        ci.usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        if (!check_vk(vkCreateImage(C.dev, &ci, nullptr, &r.img), "vkCreateImage 3D")) return r;
        VkMemoryRequirements req;
        vkGetImageMemoryRequirements(C.dev, r.img, &req);
        VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        ai.allocationSize = req.size, ai.memoryTypeIndex = mem_type(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        vkAllocateMemory(C.dev, &ai, nullptr, &r.mem);
        vkBindImageMemory(C.dev, r.img, r.mem, 0);
        return r;
    };
    Img src = make3d(), dst = make3d();
    Buf up = make_buffer(E * E * D * 4, VK_BUFFER_USAGE_TRANSFER_SRC_BIT), back = make_buffer(E * E * D * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    for (uint32_t i = 0; i < E * E * D; ++i) reinterpret_cast<Rgba*>(up.map)[i] = {uint8_t(40 + 50 * (i / (E * E))), 0, 0, 255};
    VkBufferImageCopy r{};
    r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, r.imageExtent = {E, E, D};
    begin();
    barrier(src, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    vkCmdCopyBufferToImage(C.cmd, up.buf, src.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &r);
    barrier(src, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
    barrier(dst, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    submit();
    // source z range, destination z range
    static const int32_t kCases[][4] = {{0, 4, 0, 4}, {4, 0, 0, 4}, {0, 4, 4, 0}, {4, 0, 4, 0}, {2, 0, 0, 4}, {0, 2, 4, 0},
                                        {3, 1, 1, 3}, {4, 0, 0, 2}, {0, 2, 0, 4}, {1, 4, 0, 4}, {4, 1, 4, 0}};
    static const VkFilter kFilters[] = {VK_FILTER_NEAREST, VK_FILTER_LINEAR};
    for (const VkFilter filter : kFilters)
    for (const auto& k : kCases) {
        VkImageBlit b{};
        b.srcSubresource = b.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        b.srcOffsets[0] = {0, 0, k[0]}, b.srcOffsets[1] = {int32_t(E), int32_t(E), k[1]};
        b.dstOffsets[0] = {0, 0, k[2]}, b.dstOffsets[1] = {int32_t(E), int32_t(E), k[3]};
        memset(back.map, 0, E * E * D * 4);
        begin();
        vkCmdBlitImage(C.cmd, src.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, dst.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &b,
                       filter);
        barrier(dst, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
        vkCmdCopyImageToBuffer(C.cmd, dst.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, back.buf, 1, &r);
        barrier(dst, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
        submit();
        const int32_t lo = k[2] < k[3] ? k[2] : k[3], hi = k[2] < k[3] ? k[3] : k[2];
        for (int32_t z = lo; z < hi; ++z) {
            const double w = (z + 0.5 - k[2]) * double(k[1] - k[0]) / double(k[3] - k[2]) + k[0];
            const Rgba p = reinterpret_cast<const Rgba*>(back.map)[uint32_t(z) * E * E + E + 1];
            char msg[160];
            if (filter == VK_FILTER_NEAREST) {
                const int32_t sz = static_cast<int32_t>(w); // w >= 0: truncation rounds down
                snprintf(msg, sizeof(msg), "source z %d..%d, destination %d..%d: slice %d red %u, expected slice %d (%u)", k[0], k[1], k[2],
                         k[3], z, p.r, sz, 40 + 50 * sz);
                check(sz >= 0 && sz < int32_t(D) && p.r == 40 + 50 * sz, msg);
                continue;
            }
            const double u = w - 0.5, fl = static_cast<double>(static_cast<int32_t>(u + 1.0)) - 1.0; // u > -1
            auto red = [&](double i) { return 40.0 + 50.0 * (i < 0 ? 0 : i > D - 1 ? D - 1 : i); };
            const double want = red(fl) + (red(fl + 1) - red(fl)) * (u - fl);
            snprintf(msg, sizeof(msg), "linear, source z %d..%d, destination %d..%d: slice %d red %u, expected %.1f", k[0], k[1], k[2],
                     k[3], z, p.r, want);
            check(p.r - want <= 1.0 && want - p.r <= 1.0, msg);
        }
    }
    free_buffer(up), free_buffer(back);
    free_image(src), free_image(dst);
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
