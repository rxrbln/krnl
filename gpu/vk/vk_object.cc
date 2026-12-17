// libvk resources: buffers, images, views, samplers, descriptors, render passes, framebuffers and pipelines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vk/vk_int.h"

using namespace vki;

namespace vki {

uint64_t linear_level_offset(const Image& img, uint32_t level, uint32_t layer, VkDeviceSize& row_pitch,
                             VkDeviceSize& layer_pitch) {
    const FormatInfo& fi = format_info(img.format);
    uint64_t off = 0;
    auto dims = [&](uint32_t l, uint64_t& rp, uint64_t& lp) {
        const uint32_t w = img.extent.width >> l ? img.extent.width >> l : 1;
        const uint32_t h = img.extent.height >> l ? img.extent.height >> l : 1;
        const uint32_t d = img.extent.depth >> l ? img.extent.depth >> l : 1;
        rp = uint64_t{(w + fi.block - 1u) / fi.block} * fi.bytes;
        lp = rp * ((h + fi.block - 1u) / fi.block) * d;
    };
    uint64_t rp = 0, lp = 0;
    for (uint32_t l = 0; l < level; ++l) {
        dims(l, rp, lp);
        off += lp * img.layers;
    }
    dims(level, rp, lp);
    row_pitch = rp, layer_pitch = lp;
    return off + lp * layer;
}

uint64_t image_size(const Image& img) {
    VkDeviceSize rp, lp;
    return linear_level_offset(img, img.levels, 0, rp, lp) * img.samples;
}

uint32_t image_use(VkImageUsageFlags u) {
    return (u & (VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT) ? abi::kTexUseSampled : 0u) |
           (u & VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT ? abi::kTexUseTarget : 0u) |
           (u & VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT ? abi::kTexUseDepth : 0u) |
           (u & VK_IMAGE_USAGE_STORAGE_BIT ? abi::kTexUseStorage : 0u);
}

bool image_alloc(VkDevice_T& d, Image& img) {
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    r.flags = abi::kGemFlagTexture;
    r.width = img.extent.width, r.height = img.extent.height;
    r.fmt = static_cast<uint32_t>(format_info(img.format).pipe);
    r.levels = img.levels;
    r.depth = img.type == VK_IMAGE_TYPE_3D ? img.extent.depth : img.layers;
    r.target = static_cast<uint32_t>(img.target);
    if (img.samples > 1) r.pitch = img.samples;
    r.x = image_use(img.usage);
    cs_flush(d);
    img.gem = gem_create(d, r);
    return img.gem != 0;
}

} // namespace vki

namespace {

abi::PipeTexTarget storage_target(const VkImageCreateInfo& ci) {
    using abi::PipeTexTarget;
    if (ci.imageType == VK_IMAGE_TYPE_1D) return ci.arrayLayers > 1 ? PipeTexTarget::k1DArray : PipeTexTarget::k1D;
    if (ci.imageType == VK_IMAGE_TYPE_3D) return PipeTexTarget::k3D;
    if ((ci.flags & VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT) && ci.arrayLayers % 6 == 0)
        return ci.arrayLayers == 6 ? PipeTexTarget::kCube : PipeTexTarget::kCubeArray;
    return ci.arrayLayers > 1 ? PipeTexTarget::k2DArray : PipeTexTarget::k2D;
}

uint8_t swz_sel(VkComponentSwizzle s, VkComponentSwizzle ident, const uint8_t* fmt) {
    if (s == VK_COMPONENT_SWIZZLE_IDENTITY) s = ident;
    switch (s) {
    case VK_COMPONENT_SWIZZLE_ZERO: return abi::kPipeSwz0;
    case VK_COMPONENT_SWIZZLE_ONE: return abi::kPipeSwz1;
    case VK_COMPONENT_SWIZZLE_R: return fmt[0];
    case VK_COMPONENT_SWIZZLE_G: return fmt[1];
    case VK_COMPONENT_SWIZZLE_B: return fmt[2];
    default: return fmt[3];
    }
}

template <class T> bool copy_array(Vec<T>& dst, const T* src, uint32_t n) {
    dst.clear();
    return !n || dst.append(src, n);
}

} // namespace

// --- Buffers ---

VKAPI_ATTR VkResult VKAPI_CALL vkCreateBuffer(VkDevice device, const VkBufferCreateInfo* ci, const VkAllocationCallbacks* pAllocator,
                                              VkBuffer* pBuffer) {
    Guard g(device->lock);
    auto* b = make<Buffer>(pick(device, pAllocator));
    if (!b) return VK_ERROR_OUT_OF_HOST_MEMORY;
    b->size = ci->size, b->usage = ci->usage;
    *pBuffer = handle<VkBuffer>(b);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyBuffer(VkDevice device, VkBuffer buffer, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    destroy(pick(device, pAllocator), VKO(Buffer, buffer));
}

VKAPI_ATTR void VKAPI_CALL vkGetBufferMemoryRequirements(VkDevice, VkBuffer buffer, VkMemoryRequirements* r) {
    const Buffer* b = VKO(Buffer, buffer);
    const bool aligned = b->usage & (VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                                     VK_BUFFER_USAGE_UNIFORM_TEXEL_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_TEXEL_BUFFER_BIT);
    r->alignment = aligned ? 256u : 16u;
    r->size = (b->size + 15u) & ~VkDeviceSize{15};
    r->memoryTypeBits = 3u;
}

VKAPI_ATTR VkResult VKAPI_CALL vkBindBufferMemory(VkDevice, VkBuffer buffer, VkDeviceMemory memory, VkDeviceSize offset) {
    Buffer* b = VKO(Buffer, buffer);
    b->mem = VKO(Memory, memory), b->offset = offset;
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreateBufferView(VkDevice device, const VkBufferViewCreateInfo* ci,
                                                  const VkAllocationCallbacks* pAllocator, VkBufferView* pView) {
    Guard g(device->lock);
    auto* v = make<BufferView>(pick(device, pAllocator));
    if (!v) return VK_ERROR_OUT_OF_HOST_MEMORY;
    v->buffer = VKO(Buffer, ci->buffer), v->format = ci->format, v->offset = ci->offset;
    v->range = ci->range == VK_WHOLE_SIZE ? v->buffer->size - ci->offset : ci->range;
    *pView = handle<VkBufferView>(v);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyBufferView(VkDevice device, VkBufferView view, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    destroy(pick(device, pAllocator), VKO(BufferView, view));
}

// --- Images ---

VKAPI_ATTR VkResult VKAPI_CALL vkCreateImage(VkDevice device, const VkImageCreateInfo* ci, const VkAllocationCallbacks* pAllocator,
                                             VkImage* pImage) {
    Guard g(device->lock);
    if (format_info(ci->format).pipe == abi::PipeFmt::kNone || !(sample_counts(device->phys->inst->conn, false) & ci->samples))
        return VK_ERROR_OUT_OF_DEVICE_MEMORY;
    auto* img = make<Image>(pick(device, pAllocator));
    if (!img) return VK_ERROR_OUT_OF_HOST_MEMORY;
    img->type = ci->imageType, img->format = ci->format, img->extent = ci->extent;
    img->levels = ci->mipLevels, img->layers = ci->arrayLayers, img->samples = static_cast<uint32_t>(ci->samples);
    img->tiling = ci->tiling, img->usage = ci->usage, img->flags = ci->flags;
    img->target = storage_target(*ci);
    *pImage = handle<VkImage>(img);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyImage(VkDevice device, VkImage image, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    Image* img = VKO(Image, image);
    if (!img) return;
    if (img->gem && !img->swapchain) cs_flush(*device), gem_close(*device, img->gem);
    destroy(pick(device, pAllocator), img);
}

VKAPI_ATTR void VKAPI_CALL vkGetImageMemoryRequirements(VkDevice, VkImage image, VkMemoryRequirements* r) {
    const Image* img = VKO(Image, image);
    r->size = (image_size(*img) + 255u) & ~VkDeviceSize{255};
    r->alignment = 256;
    // optimal images are GEM textures of their own; linear ones are addressed in the bound memory
    r->memoryTypeBits = img->tiling == VK_IMAGE_TILING_LINEAR ? 3u : 1u;
}

VKAPI_ATTR VkResult VKAPI_CALL vkBindImageMemory(VkDevice device, VkImage image, VkDeviceMemory memory, VkDeviceSize offset) {
    Guard g(device->lock);
    Image* img = VKO(Image, image);
    img->mem = VKO(Memory, memory), img->offset = offset;
    if (img->tiling == VK_IMAGE_TILING_LINEAR) return VK_SUCCESS;
    if (!img->gem && !image_alloc(*device, *img)) return VK_ERROR_OUT_OF_DEVICE_MEMORY;
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkGetImageSparseMemoryRequirements(VkDevice, VkImage, uint32_t* pCount,
                                                              VkSparseImageMemoryRequirements*) {
    *pCount = 0;
}

VKAPI_ATTR void VKAPI_CALL vkGetImageSubresourceLayout(VkDevice, VkImage image, const VkImageSubresource* s,
                                                       VkSubresourceLayout* layout) {
    const Image* img = VKO(Image, image);
    VkDeviceSize rp, lp;
    layout->offset = linear_level_offset(*img, s->mipLevel, s->arrayLayer, rp, lp);
    layout->rowPitch = rp;
    const FormatInfo& fi = format_info(img->format);
    const uint32_t h = img->extent.height >> s->mipLevel ? img->extent.height >> s->mipLevel : 1;
    layout->depthPitch = img->type == VK_IMAGE_TYPE_3D ? rp * ((h + fi.block - 1u) / fi.block) : lp;
    layout->arrayPitch = lp;
    layout->size = lp;
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreateImageView(VkDevice device, const VkImageViewCreateInfo* ci,
                                                 const VkAllocationCallbacks* pAllocator, VkImageView* pView) {
    Guard g(device->lock);
    auto* v = make<ImageView>(pick(device, pAllocator));
    if (!v) return VK_ERROR_OUT_OF_HOST_MEMORY;
    v->image = VKO(Image, ci->image), v->type = ci->viewType, v->format = ci->format, v->range = ci->subresourceRange;
    if (v->range.levelCount == VK_REMAINING_MIP_LEVELS) v->range.levelCount = v->image->levels - v->range.baseMipLevel;
    if (v->range.layerCount == VK_REMAINING_ARRAY_LAYERS) v->range.layerCount = v->image->layers - v->range.baseArrayLayer;
    // the storage format's channel order, then the view's component mapping
    const uint8_t* fs = format_info(v->format).swz;
    v->swz[0] = swz_sel(ci->components.r, VK_COMPONENT_SWIZZLE_R, fs);
    v->swz[1] = swz_sel(ci->components.g, VK_COMPONENT_SWIZZLE_G, fs);
    v->swz[2] = swz_sel(ci->components.b, VK_COMPONENT_SWIZZLE_B, fs);
    v->swz[3] = swz_sel(ci->components.a, VK_COMPONENT_SWIZZLE_A, fs);
    *pView = handle<VkImageView>(v);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyImageView(VkDevice device, VkImageView view, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    destroy(pick(device, pAllocator), VKO(ImageView, view));
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreateSampler(VkDevice device, const VkSamplerCreateInfo* ci, const VkAllocationCallbacks* pAllocator,
                                               VkSampler* pSampler) {
    Guard g(device->lock);
    auto* s = make<Sampler>(pick(device, pAllocator));
    if (!s) return VK_ERROR_OUT_OF_HOST_MEMORY;
    s->ci = *ci;
    s->ci.pNext = nullptr;
    *pSampler = handle<VkSampler>(s);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroySampler(VkDevice device, VkSampler sampler, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    destroy(pick(device, pAllocator), VKO(Sampler, sampler));
}

// --- Shader modules ---

VKAPI_ATTR VkResult VKAPI_CALL vkCreateShaderModule(VkDevice device, const VkShaderModuleCreateInfo* ci,
                                                    const VkAllocationCallbacks* pAllocator, VkShaderModule* pModule) {
    Guard g(device->lock);
    auto* m = make<ShaderModule>(pick(device, pAllocator));
    if (!m) return VK_ERROR_OUT_OF_HOST_MEMORY;
    if (!m->words.append(ci->pCode, ci->codeSize / 4u)) return destroy(pick(device, pAllocator), m), VK_ERROR_OUT_OF_HOST_MEMORY;
    *pModule = handle<VkShaderModule>(m);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyShaderModule(VkDevice device, VkShaderModule module, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    destroy(pick(device, pAllocator), VKO(ShaderModule, module));
}

// --- Descriptors ---

const DescriptorSetLayoutBinding* DescriptorSetLayout::find(uint32_t binding) const {
    for (const DescriptorSetLayoutBinding& b : bindings)
        if (b.binding == binding) return &b;
    return nullptr;
}

namespace {

void layout_unref(VkDevice d, DescriptorSetLayout* l) {
    if (l && --l->refs == 0) destroy(d->a(), l);
}

bool is_dynamic(VkDescriptorType t) {
    return t == VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC || t == VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC;
}

void free_set(VkDevice d, DescriptorSet* s) {
    layout_unref(d, s->layout);
    destroy(d->a(), s);
}

} // namespace

VKAPI_ATTR VkResult VKAPI_CALL vkCreateDescriptorSetLayout(VkDevice device, const VkDescriptorSetLayoutCreateInfo* ci,
                                                           const VkAllocationCallbacks*, VkDescriptorSetLayout* pLayout) {
    // layouts are reference counted by their sets and pipeline layouts: always the device allocator
    auto* l = make<DescriptorSetLayout>(device->a());
    if (!l) return VK_ERROR_OUT_OF_HOST_MEMORY;
    for (uint32_t i = 0; i < ci->bindingCount; ++i) {
        const VkDescriptorSetLayoutBinding& s = ci->pBindings[i];
        DescriptorSetLayoutBinding b;
        b.binding = s.binding, b.count = s.descriptorCount, b.type = s.descriptorType, b.stages = s.stageFlags;
        if (s.pImmutableSamplers && (s.descriptorType == VK_DESCRIPTOR_TYPE_SAMPLER ||
                                     s.descriptorType == VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER)) {
            b.immutable = static_cast<uint32_t>(l->samplers.size());
            for (uint32_t k = 0; k < s.descriptorCount; ++k) l->samplers.push(VKO(Sampler, s.pImmutableSamplers[k]));
        }
        size_t pos = l->bindings.size();
        while (pos > 0 && l->bindings[pos - 1].binding > b.binding) --pos;
        if (!l->bindings.push(b)) return destroy(device->a(), l), VK_ERROR_OUT_OF_HOST_MEMORY;
        for (size_t k = l->bindings.size() - 1; k > pos; --k) l->bindings[k] = l->bindings[k - 1];
        l->bindings[pos] = b;
    }
    for (DescriptorSetLayoutBinding& b : l->bindings) {
        b.first = l->descriptors, l->descriptors += b.count;
        if (is_dynamic(b.type)) b.dynamic = l->dynamic_count, l->dynamic_count += b.count;
    }
    if (l->samplers.failed()) return destroy(device->a(), l), VK_ERROR_OUT_OF_HOST_MEMORY;
    *pLayout = handle<VkDescriptorSetLayout>(l);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyDescriptorSetLayout(VkDevice device, VkDescriptorSetLayout layout, const VkAllocationCallbacks*) {
    layout_unref(device, VKO(DescriptorSetLayout, layout));
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreateDescriptorPool(VkDevice device, const VkDescriptorPoolCreateInfo* ci,
                                                      const VkAllocationCallbacks* pAllocator, VkDescriptorPool* pPool) {
    auto* p = make<DescriptorPool>(pick(device, pAllocator));
    if (!p) return VK_ERROR_OUT_OF_HOST_MEMORY;
    p->flags = ci->flags, p->max_sets = ci->maxSets;
    *pPool = handle<VkDescriptorPool>(p);
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkResetDescriptorPool(VkDevice device, VkDescriptorPool pool, VkDescriptorPoolResetFlags) {
    DescriptorPool* p = VKO(DescriptorPool, pool);
    for (DescriptorSet* s : p->sets) free_set(device, s);
    p->sets.reset();
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyDescriptorPool(VkDevice device, VkDescriptorPool pool, const VkAllocationCallbacks* pAllocator) {
    if (!VKO(DescriptorPool, pool)) return;
    vkResetDescriptorPool(device, pool, 0);
    destroy(pick(device, pAllocator), VKO(DescriptorPool, pool));
}

VKAPI_ATTR VkResult VKAPI_CALL vkAllocateDescriptorSets(VkDevice device, const VkDescriptorSetAllocateInfo* ai,
                                                        VkDescriptorSet* pSets) {
    DescriptorPool* p = VKO(DescriptorPool, ai->descriptorPool);
    for (uint32_t i = 0; i < ai->descriptorSetCount; ++i) {
        DescriptorSetLayout* l = VKO(DescriptorSetLayout, ai->pSetLayouts[i]);
        auto* s = make<DescriptorSet>(device->a());
        if (!s || !s->desc.resize(l->descriptors) || !p->sets.push(s)) {
            if (s) destroy(device->a(), s);
            for (uint32_t k = 0; k < i; ++k) vkFreeDescriptorSets(device, ai->descriptorPool, 1, &pSets[k]);
            for (uint32_t k = 0; k < ai->descriptorSetCount; ++k) pSets[k] = VK_NULL_HANDLE;
            return VK_ERROR_OUT_OF_HOST_MEMORY;
        }
        s->pool = p, s->layout = l, ++l->refs;
        for (const DescriptorSetLayoutBinding& b : l->bindings)
            for (uint32_t k = 0; k < b.count; ++k) {
                Descriptor& d = s->desc[b.first + k];
                d = Descriptor{};
                d.type = b.type;
                if (b.immutable != 0xffffffffu) d.sampler = l->samplers[b.immutable + k];
            }
        pSets[i] = handle<VkDescriptorSet>(s);
    }
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkFreeDescriptorSets(VkDevice device, VkDescriptorPool pool, uint32_t n, const VkDescriptorSet* sets) {
    DescriptorPool* p = VKO(DescriptorPool, pool);
    for (uint32_t i = 0; i < n; ++i) {
        DescriptorSet* s = VKO(DescriptorSet, sets[i]);
        if (!s) continue;
        for (size_t k = 0; k < p->sets.size(); ++k)
            if (p->sets[k] == s) {
                p->sets[k] = p->sets.back();
                p->sets.pop();
                break;
            }
        free_set(device, s);
    }
    return VK_SUCCESS;
}

namespace {

// Descriptor `elem` of `binding`, continuing into the following bindings as vkUpdateDescriptorSets does.
Descriptor* desc_at(DescriptorSet* s, uint32_t binding, uint32_t elem, const DescriptorSetLayoutBinding** lb) {
    const Vec<DescriptorSetLayoutBinding>& bs = s->layout->bindings;
    size_t i = 0;
    while (i < bs.size() && bs[i].binding < binding) ++i;
    for (; i < bs.size(); ++i) {
        if (elem < bs[i].count) {
            *lb = &bs[i];
            return &s->desc[bs[i].first + elem];
        }
        elem -= bs[i].count;
    }
    return nullptr;
}

} // namespace

VKAPI_ATTR void VKAPI_CALL vkUpdateDescriptorSets(VkDevice, uint32_t writeCount, const VkWriteDescriptorSet* w,
                                                  uint32_t copyCount, const VkCopyDescriptorSet* c) {
    for (uint32_t i = 0; i < writeCount; ++i) {
        DescriptorSet* s = VKO(DescriptorSet, w[i].dstSet);
        for (uint32_t k = 0; k < w[i].descriptorCount; ++k) {
            const DescriptorSetLayoutBinding* lb = nullptr;
            Descriptor* d = desc_at(s, w[i].dstBinding, w[i].dstArrayElement + k, &lb);
            if (!d) break;
            d->type = w[i].descriptorType;
            switch (w[i].descriptorType) {
            case VK_DESCRIPTOR_TYPE_SAMPLER:
                if (lb->immutable == 0xffffffffu) d->sampler = VKO(Sampler, w[i].pImageInfo[k].sampler);
                break;
            case VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER:
                if (lb->immutable == 0xffffffffu) d->sampler = VKO(Sampler, w[i].pImageInfo[k].sampler);
                d->view = VKO(ImageView, w[i].pImageInfo[k].imageView);
                break;
            case VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE:
            case VK_DESCRIPTOR_TYPE_STORAGE_IMAGE:
            case VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT: d->view = VKO(ImageView, w[i].pImageInfo[k].imageView); break;
            case VK_DESCRIPTOR_TYPE_UNIFORM_TEXEL_BUFFER:
            case VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER: d->texel = VKO(BufferView, w[i].pTexelBufferView[k]); break;
            default:
                d->buffer = VKO(Buffer, w[i].pBufferInfo[k].buffer);
                d->offset = w[i].pBufferInfo[k].offset;
                d->range = w[i].pBufferInfo[k].range == VK_WHOLE_SIZE ? d->buffer->size - d->offset : w[i].pBufferInfo[k].range;
                break;
            }
        }
    }
    for (uint32_t i = 0; i < copyCount; ++i) {
        DescriptorSet* src = VKO(DescriptorSet, c[i].srcSet);
        DescriptorSet* dst = VKO(DescriptorSet, c[i].dstSet);
        for (uint32_t k = 0; k < c[i].descriptorCount; ++k) {
            const DescriptorSetLayoutBinding *sb = nullptr, *db = nullptr;
            Descriptor* s = desc_at(src, c[i].srcBinding, c[i].srcArrayElement + k, &sb);
            Descriptor* d = desc_at(dst, c[i].dstBinding, c[i].dstArrayElement + k, &db);
            if (!s || !d) break;
            Sampler* keep = d->sampler;
            *d = *s;
            if (db->immutable != 0xffffffffu) d->sampler = keep;
        }
    }
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreatePipelineLayout(VkDevice device, const VkPipelineLayoutCreateInfo* ci,
                                                      const VkAllocationCallbacks* pAllocator, VkPipelineLayout* pLayout) {
    auto* pl = make<PipelineLayout>(pick(device, pAllocator));
    if (!pl) return VK_ERROR_OUT_OF_HOST_MEMORY;
    for (uint32_t i = 0; i < ci->setLayoutCount; ++i) {
        DescriptorSetLayout* l = VKO(DescriptorSetLayout, ci->pSetLayouts[i]);
        if (l) ++l->refs;
        pl->sets.push(l);
        pl->dyn_base.push(pl->dynamic_count);
        pl->dynamic_count += l ? l->dynamic_count : 0u;
    }
    copy_array(pl->push, ci->pPushConstantRanges, ci->pushConstantRangeCount);
    if (pl->sets.failed() || pl->dyn_base.failed() || pl->push.failed()) {
        for (DescriptorSetLayout* l : pl->sets) layout_unref(device, l);
        destroy(pick(device, pAllocator), pl);
        return VK_ERROR_OUT_OF_HOST_MEMORY;
    }
    *pLayout = handle<VkPipelineLayout>(pl);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyPipelineLayout(VkDevice device, VkPipelineLayout layout, const VkAllocationCallbacks* pAllocator) {
    PipelineLayout* pl = VKO(PipelineLayout, layout);
    if (!pl) return;
    for (DescriptorSetLayout* l : pl->sets) layout_unref(device, l);
    destroy(pick(device, pAllocator), pl);
}

// --- Render passes and framebuffers ---

VKAPI_ATTR VkResult VKAPI_CALL vkCreateRenderPass(VkDevice device, const VkRenderPassCreateInfo* ci,
                                                  const VkAllocationCallbacks* pAllocator, VkRenderPass* pRenderPass) {
    auto* rp = make<RenderPass>(pick(device, pAllocator));
    if (!rp) return VK_ERROR_OUT_OF_HOST_MEMORY;
    bool ok = copy_array(rp->att, ci->pAttachments, ci->attachmentCount) && rp->first_use.resize(ci->attachmentCount) &&
              rp->subpasses.resize(ci->subpassCount);
    for (uint32_t i = 0; ok && i < ci->attachmentCount; ++i) rp->first_use[i] = ~0u;
    for (uint32_t s = 0; ok && s < ci->subpassCount; ++s) {
        const VkSubpassDescription& sd = ci->pSubpasses[s];
        Subpass& sp = rp->subpasses[s];
        sp = Subpass{};
        auto refs = [&](uint32_t& off, const VkAttachmentReference* r, uint32_t n) {
            off = static_cast<uint32_t>(rp->refs.size());
            for (uint32_t i = 0; i < n && r; ++i) {
                ok = ok && rp->refs.push(r[i].attachment);
                if (r[i].attachment != VK_ATTACHMENT_UNUSED && rp->first_use[r[i].attachment] == ~0u)
                    rp->first_use[r[i].attachment] = s;
            }
        };
        refs(sp.color, sd.pColorAttachments, sd.colorAttachmentCount);
        sp.ncolor = sd.colorAttachmentCount;
        refs(sp.input, sd.pInputAttachments, sd.inputAttachmentCount);
        sp.ninput = sd.inputAttachmentCount;
        if (sd.pResolveAttachments) refs(sp.resolve, sd.pResolveAttachments, sd.colorAttachmentCount);
        if (sd.pDepthStencilAttachment) {
            sp.ds = sd.pDepthStencilAttachment->attachment;
            if (sp.ds != VK_ATTACHMENT_UNUSED && rp->first_use[sp.ds] == ~0u) rp->first_use[sp.ds] = s;
        }
    }
    if (!ok) return destroy(pick(device, pAllocator), rp), VK_ERROR_OUT_OF_HOST_MEMORY;
    *pRenderPass = handle<VkRenderPass>(rp);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyRenderPass(VkDevice device, VkRenderPass rp, const VkAllocationCallbacks* pAllocator) {
    destroy(pick(device, pAllocator), VKO(RenderPass, rp));
}

VKAPI_ATTR void VKAPI_CALL vkGetRenderAreaGranularity(VkDevice, VkRenderPass, VkExtent2D* g) { *g = {1, 1}; }

VKAPI_ATTR VkResult VKAPI_CALL vkCreateFramebuffer(VkDevice device, const VkFramebufferCreateInfo* ci,
                                                   const VkAllocationCallbacks* pAllocator, VkFramebuffer* pFb) {
    Guard g(device->lock);
    auto* fb = make<Framebuffer>(pick(device, pAllocator));
    if (!fb) return VK_ERROR_OUT_OF_HOST_MEMORY;
    fb->width = ci->width, fb->height = ci->height, fb->layers = ci->layers;
    for (uint32_t i = 0; i < ci->attachmentCount; ++i) fb->att.push(VKO(ImageView, ci->pAttachments[i]));
    if (fb->att.failed()) return destroy(pick(device, pAllocator), fb), VK_ERROR_OUT_OF_HOST_MEMORY;
    *pFb = handle<VkFramebuffer>(fb);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyFramebuffer(VkDevice device, VkFramebuffer fb, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    destroy(pick(device, pAllocator), VKO(Framebuffer, fb));
}

// --- Pipelines ---

namespace {

// Two independent 64-bit hashes (FNV-1a and a multiply-xorshift mix) over the translation inputs.
struct KeyHash {
    uint64_t a = 0xcbf29ce484222325ull, b = 0x9e3779b97f4a7c15ull;
    void add(const void* p, size_t n) {
        const auto* c = static_cast<const uint8_t*>(p);
        for (size_t i = 0; i < n; ++i) {
            a = (a ^ c[i]) * 0x100000001b3ull;
            b = (b ^ c[i]) * 0xff51afd7ed558ccdull, b ^= b >> 29;
        }
    }
    void add32(uint32_t v) { add(&v, 4); }
};

CacheKey stage_key(const ShaderModule& m, const VkPipelineShaderStageCreateInfo& st, gpu::shader::Stage stage,
                   const gpu::shader::SpirvTessModes& tm) {
    KeyHash h;
    h.add32(static_cast<uint32_t>(stage));
    size_t n = 0;
    while (st.pName[n]) ++n;
    h.add32(static_cast<uint32_t>(n));
    h.add(st.pName, n);
    h.add32(static_cast<uint32_t>(m.words.size()));
    h.add(m.words.data(), m.words.size() * 4);
    if (const VkSpecializationInfo* si = st.pSpecializationInfo) {
        h.add32(si->mapEntryCount);
        for (uint32_t i = 0; i < si->mapEntryCount; ++i) {
            const VkSpecializationMapEntry& e = si->pMapEntries[i];
            h.add32(e.constantID), h.add32(e.offset), h.add32(static_cast<uint32_t>(e.size));
            if (e.offset <= si->dataSize && e.size <= si->dataSize - e.offset)
                h.add(static_cast<const uint8_t*>(si->pData) + e.offset, e.size);
        }
    }
    if (stage == gpu::shader::Stage::kTessCtrl || stage == gpu::shader::Stage::kTessEval)
        h.add32(tm.set | static_cast<uint32_t>(tm.domain) << 4 | static_cast<uint32_t>(tm.spacing) << 8 | (tm.ccw ? 1u << 12 : 0u) |
                (tm.point_mode ? 1u << 13 : 0u) | uint32_t{tm.patch_vertices} << 16);
    return {{h.a, h.b}};
}

template <class T> bool put_vec(Vec<uint8_t>& o, const Vec<T>& v) {
    const uint32_t n = static_cast<uint32_t>(v.size());
    return o.append(reinterpret_cast<const uint8_t*>(&n), 4) && o.append(reinterpret_cast<const uint8_t*>(v.data()), n * sizeof(T));
}

template <class T> bool get_vec(const uint8_t*& p, const uint8_t* end, Vec<T>& v) {
    uint32_t n;
    if (end - p < 4) return false;
    __builtin_memcpy(&n, p, 4), p += 4;
    if (n > static_cast<size_t>(end - p) / sizeof(T) || !v.resize(n)) return false;
    __builtin_memcpy(v.data(), p, n * sizeof(T)), p += n * sizeof(T);
    return true;
}

struct ReflScalars {
    uint32_t stage, push_constant_size, sizes_cbuf, clip_distances, cull_distances, flags, local_size[3], shared_bytes;
};

// Reflection, then the IR wire format.
bool stage_blob(const gpu::shader::SpirvReflection& r, const Vec<uint8_t>& wire, Vec<uint8_t>& o) {
    const ReflScalars s{static_cast<uint32_t>(r.stage), r.push_constant_size, r.sizes_cbuf, r.clip_distances, r.cull_distances,
                        (r.origin_upper_left ? 1u : 0u) | (r.pixel_center_integer ? 2u : 0u) | (r.early_fragment_tests ? 4u : 0u) |
                            (r.depth_replacing ? 8u : 0u) | (r.uses_discard ? 16u : 0u),
                        {r.local_size[0], r.local_size[1], r.local_size[2]}, r.shared_bytes};
    return o.append(reinterpret_cast<const uint8_t*>(&s), sizeof(s)) && put_vec(o, r.inputs) && put_vec(o, r.outputs) &&
           put_vec(o, r.ubos) && put_vec(o, r.textures) && put_vec(o, r.sbufs) && put_vec(o, r.images) && put_vec(o, wire);
}

// Cache data comes from the application: enumerations are range checked, the IR is validated by gpu-srv.
bool stage_unblob(const uint8_t* p, uint32_t n, gpu::shader::Stage stage, gpu::shader::SpirvReflection& r, Vec<uint8_t>& wire) {
    const uint8_t* end = p + n;
    ReflScalars s;
    if (n < sizeof(s)) return false;
    __builtin_memcpy(&s, p, sizeof(s)), p += sizeof(s);
    if (s.stage != static_cast<uint32_t>(stage) || s.sizes_cbuf > 0xffffu) return false;
    r.stage = stage, r.push_constant_size = s.push_constant_size, r.sizes_cbuf = static_cast<uint16_t>(s.sizes_cbuf);
    if (s.clip_distances + uint64_t{s.cull_distances} > 8) return false;
    r.clip_distances = s.clip_distances, r.cull_distances = s.cull_distances;
    r.origin_upper_left = s.flags & 1, r.pixel_center_integer = s.flags & 2, r.early_fragment_tests = s.flags & 4;
    r.depth_replacing = s.flags & 8, r.uses_discard = s.flags & 16;
    for (uint32_t k = 0; k < 3; ++k) r.local_size[k] = s.local_size[k];
    r.shared_bytes = s.shared_bytes;
    if (!get_vec(p, end, r.inputs) || !get_vec(p, end, r.outputs) || !get_vec(p, end, r.ubos) || !get_vec(p, end, r.textures) ||
        !get_vec(p, end, r.sbufs) || !get_vec(p, end, r.images) || !get_vec(p, end, wire) || p != end)
        return false;
    for (const gpu::shader::ImageBinding& im : r.images)
        if (static_cast<uint32_t>(im.target) > static_cast<uint32_t>(gpu::shader::TexTarget::kBuffer) ||
            static_cast<uint32_t>(im.ret) > static_cast<uint32_t>(gpu::shader::TexRet::kUint))
            return false;
    for (const gpu::shader::IoBinding& b : r.inputs)
        if (static_cast<uint32_t>(b.type) > static_cast<uint32_t>(gpu::shader::BaseType::kBool)) return false;
    for (const gpu::shader::IoBinding& b : r.outputs)
        if (static_cast<uint32_t>(b.type) > static_cast<uint32_t>(gpu::shader::BaseType::kBool)) return false;
    for (const gpu::shader::TexBinding& t : r.textures)
        if (static_cast<uint32_t>(t.kind) > static_cast<uint32_t>(gpu::shader::TexKind::kTexelBuffer)) return false;
    return !wire.empty();
}

VkResult compile_stage(VkDevice device, PipelineCache* cache, const VkPipelineShaderStageCreateInfo& st, gpu::shader::Stage stage,
                       StageProgram& out, const gpu::shader::SpirvTessModes& tm = {}) {
    const ShaderModule* m = VKO(ShaderModule, st.module);
    const CacheKey key = stage_key(*m, st, stage, tm);
    uint32_t cached_bytes = 0;
    const uint8_t* cached = cache ? cache_find(*cache, key, cached_bytes) : nullptr;
    Vec<uint8_t> wire;
    if (cached && stage_unblob(cached, cached_bytes, stage, out.refl, wire)) {
        for (const gpu::shader::IoBinding& o : out.refl.outputs)
            if (o.builtin == 1 /* PointSize */) out.point_size = true;
        out.id = upload_wire(*device, wire.data(), wire.size());
        return out.id ? VK_SUCCESS : VK_ERROR_OUT_OF_DEVICE_MEMORY;
    }
    out.refl = {}, wire.clear();
    gpu::shader::SpirvOptions opt{};
    opt.stage = stage;
    opt.entry = st.pName;
    opt.tess = tm, opt.tess_upper_left = true;
    opt.cube_arrays = device->features.imageCubeArray == VK_TRUE; // ImageCubeArray needs the feature enabled
    opt.tex_offsets = device->phys->inst->conn.pipe.features & abi::kPipeFeatTexOffset;
    opt.dual_source = device->phys->inst->conn.pipe.features & abi::kPipeFeatDualSrc;
    opt.sample_shading = device->phys->inst->conn.pipe.features2 & abi::kPipeFeat2SampleShading;
    opt.multi_viewport = device->phys->inst->conn.pipe.features2 & abi::kPipeFeat2MultiViewport;
    opt.cull_distance = device->phys->inst->conn.pipe.features2 & abi::kPipeFeat2CullDistance;
    opt.vertex_layer = device->phys->inst->conn.pipe.features2 & abi::kPipeFeat2VertexLayer;
    opt.layered_inputs = device->phys->inst->conn.pipe.features & abi::kPipeFeatGeometry;
    const uint32_t gsb = device->phys->inst->conn.pipe.max_gfx_storage_bufs;
    opt.gfx_storage_buffers = static_cast<uint8_t>(gsb < 32 ? gsb : 32);
    const uint32_t gim = device->phys->inst->conn.pipe.max_gfx_images;
    opt.gfx_images = static_cast<uint8_t>(gim < 32 ? gim : 32);
    const uint32_t f2 = device->phys->inst->conn.pipe.features2;
    opt.gfx_stores = stage == gpu::shader::Stage::kFragment ? (f2 & abi::kPipeFeat2FragmentStores) != 0
                                                            : (f2 & abi::kPipeFeat2VertexStores) != 0;
    Vec<gpu::shader::SpecEntry> spec;
    if (const VkSpecializationInfo* si = st.pSpecializationInfo) {
        for (uint32_t i = 0; i < si->mapEntryCount; ++i)
            spec.push({si->pMapEntries[i].constantID, si->pMapEntries[i].offset, static_cast<uint32_t>(si->pMapEntries[i].size)});
        if (spec.failed()) return VK_ERROR_OUT_OF_HOST_MEMORY;
        opt.spec = spec.data(), opt.spec_count = static_cast<uint32_t>(spec.size());
        opt.spec_data = si->pData, opt.spec_size = si->dataSize;
    }
    gpu::shader::Module mod{};
    gpu::shader::SpirvError err{};
    // shaders the frontend cannot translate are reported like an allocation failure of the driver
    if (!gpu::shader::spirv_to_ir(m->words.data(), m->words.size(), opt, mod, &out.refl, &err))
        return err.no_memory ? VK_ERROR_OUT_OF_HOST_MEMORY : VK_ERROR_INITIALIZATION_FAILED;
    for (const gpu::shader::IoBinding& o : out.refl.outputs)
        if (o.builtin == 1 /* PointSize */) out.point_size = true;
    if (!gpu::shader::serialize(mod, wire) || wire.empty()) return VK_ERROR_OUT_OF_HOST_MEMORY;
    if (cache) {
        Vec<uint8_t> blob;
        if (!stage_blob(out.refl, wire, blob) || blob.size() > 0xffffffffu ||
            !cache_add(*cache, key, blob.data(), static_cast<uint32_t>(blob.size())))
            return VK_ERROR_OUT_OF_HOST_MEMORY;
    }
    out.id = upload_wire(*device, wire.data(), wire.size());
    return out.id ? VK_SUCCESS : VK_ERROR_OUT_OF_DEVICE_MEMORY;
}

abi::PipePrim map_prim(VkPrimitiveTopology t, bool& ok) {
    ok = true;
    switch (t) {
    case VK_PRIMITIVE_TOPOLOGY_POINT_LIST: return abi::PipePrim::kPoints;
    case VK_PRIMITIVE_TOPOLOGY_LINE_LIST: return abi::PipePrim::kLines;
    case VK_PRIMITIVE_TOPOLOGY_LINE_STRIP: return abi::PipePrim::kLineStrip;
    case VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST: return abi::PipePrim::kTriangles;
    case VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP: return abi::PipePrim::kTriangleStrip;
    case VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN: return abi::PipePrim::kTriangleFan;
    case VK_PRIMITIVE_TOPOLOGY_LINE_LIST_WITH_ADJACENCY: return abi::PipePrim::kLinesAdj;
    case VK_PRIMITIVE_TOPOLOGY_LINE_STRIP_WITH_ADJACENCY: return abi::PipePrim::kLineStripAdj;
    case VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST_WITH_ADJACENCY: return abi::PipePrim::kTrianglesAdj;
    case VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP_WITH_ADJACENCY: return abi::PipePrim::kTriangleStripAdj;
    case VK_PRIMITIVE_TOPOLOGY_PATCH_LIST: return abi::PipePrim::kPatches;
    default: ok = false; return abi::PipePrim::kTriangles;
    }
}

void pipeline_free(VkDevice device, Pipeline* p, const VkAllocationCallbacks* a) {
    if (!p) return;
    shader_destroy(*device, p->vs.id);
    shader_destroy(*device, p->tcs.id);
    shader_destroy(*device, p->tes.id);
    shader_destroy(*device, p->gs.id);
    shader_destroy(*device, p->fs.id);
    shader_destroy(*device, p->cs.id);
    destroy(a, p);
}

VkResult create_graphics(VkDevice device, PipelineCache* cache, const VkGraphicsPipelineCreateInfo& ci, const VkAllocationCallbacks* a,
                         Pipeline*& out) {
    auto* p = make<Pipeline>(a);
    if (!p) return VK_ERROR_OUT_OF_HOST_MEMORY;
    p->layout = VKO(PipelineLayout, ci.layout);
    VkResult r = VK_SUCCESS;
    const VkPipelineShaderStageCreateInfo *tc = nullptr, *te = nullptr;
    for (uint32_t i = 0; i < ci.stageCount && r == VK_SUCCESS; ++i) {
        const VkPipelineShaderStageCreateInfo& st = ci.pStages[i];
        if (st.stage == VK_SHADER_STAGE_VERTEX_BIT) r = compile_stage(device, cache, st, gpu::shader::Stage::kVertex, p->vs);
        else if (st.stage == VK_SHADER_STAGE_FRAGMENT_BIT) r = compile_stage(device, cache, st, gpu::shader::Stage::kFragment, p->fs);
        else if (st.stage == VK_SHADER_STAGE_GEOMETRY_BIT && device->features.geometryShader)
            r = compile_stage(device, cache, st, gpu::shader::Stage::kGeometry, p->gs);
        else if (st.stage == VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT && device->features.tessellationShader) tc = &st;
        else if (st.stage == VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT && device->features.tessellationShader) te = &st;
        else r = VK_ERROR_INITIALIZATION_FAILED;
    }
    if (r == VK_SUCCESS && (tc || te)) { // either stage may declare the modes
        using gpu::shader::Stage;
        gpu::shader::SpirvTessModes tm;
        auto modes = [&](const VkPipelineShaderStageCreateInfo& st, Stage s) {
            const Vec<uint32_t>& w = VKO(ShaderModule, st.module)->words;
            return gpu::shader::spirv_tess_modes(w.data(), w.size(), st.pName, s, tm);
        };
        const VkPipelineTessellationStateCreateInfo* ts = ci.pTessellationState;
        if (!tc || !te || !ts || !ts->patchControlPoints || ts->patchControlPoints > device->phys->inst->conn.pipe.max_patch_vertices ||
            !modes(*tc, Stage::kTessCtrl) || !modes(*te, Stage::kTessEval))
            r = VK_ERROR_INITIALIZATION_FAILED;
        else p->patch_vertices = ts->patchControlPoints;
        if (r == VK_SUCCESS) r = compile_stage(device, cache, *tc, Stage::kTessCtrl, p->tcs, tm);
        if (r == VK_SUCCESS) r = compile_stage(device, cache, *te, Stage::kTessEval, p->tes, tm);
    }
    if (r != VK_SUCCESS) return pipeline_free(device, p, a), r;
    if (const auto* vi = ci.pVertexInputState) {
        copy_array(p->bindings, vi->pVertexBindingDescriptions, vi->vertexBindingDescriptionCount);
        copy_array(p->attribs, vi->pVertexAttributeDescriptions, vi->vertexAttributeDescriptionCount);
    }
    p->prim = map_prim(ci.pInputAssemblyState->topology, p->prim_ok);
    if (p->prim == abi::PipePrim::kPatches ? !p->tes.id : p->prim >= abi::PipePrim::kLinesAdj && !device->features.geometryShader) p->prim_ok = false;
    if (p->tes.id && p->prim != abi::PipePrim::kPatches) p->prim_ok = false;
    p->restart = ci.pInputAssemblyState->primitiveRestartEnable;
    if (ci.pDynamicState)
        for (uint32_t i = 0; i < ci.pDynamicState->dynamicStateCount; ++i)
            if (ci.pDynamicState->pDynamicStates[i] <= VK_DYNAMIC_STATE_STENCIL_REFERENCE)
                p->dynamic |= 1u << ci.pDynamicState->pDynamicStates[i];
    p->rs = *ci.pRasterizationState;
    p->rs.pNext = nullptr;
    p->discard = p->rs.rasterizerDiscardEnable;
    if (!p->discard) {
        if (const VkPipelineViewportStateCreateInfo* v = ci.pViewportState) {
            p->viewports = v->viewportCount ? v->viewportCount : 1;
            if (p->viewports > (device->features.multiViewport ? abi::kPipeMaxViewports : 1u))
                return pipeline_free(device, p, a), VK_ERROR_INITIALIZATION_FAILED;
            for (uint32_t i = 0; i < v->viewportCount; ++i) {
                if (v->pViewports) p->viewport[i] = v->pViewports[i];
                if (v->pScissors) p->scissor[i] = v->pScissors[i];
            }
        }
        if (const VkPipelineMultisampleStateCreateInfo* ms = ci.pMultisampleState) {
            p->samples = static_cast<uint32_t>(ms->rasterizationSamples);
            if (ms->pSampleMask) p->sample_mask = ms->pSampleMask[0];
            p->sample_flags = (ms->alphaToCoverageEnable ? abi::kPipeMsAlphaToCoverage : 0u) |
                              (ms->alphaToOneEnable ? abi::kPipeMsAlphaToOne : 0u);
            if (ms->sampleShadingEnable) p->min_shading = ms->minSampleShading;
            // no covered sample is left
            if (!(p->sample_mask & ((uint64_t{1} << p->samples) - 1u))) p->discard = true;
        }
        if (ci.pDepthStencilState) p->ds = *ci.pDepthStencilState;
        if (ci.pColorBlendState) {
            p->cb = *ci.pColorBlendState;
            copy_array(p->blend, ci.pColorBlendState->pAttachments, ci.pColorBlendState->attachmentCount);
            p->cb.pAttachments = nullptr;
        }
    }
    p->ds.pNext = p->cb.pNext = nullptr;
    if (p->bindings.failed() || p->attribs.failed() || p->blend.failed()) return pipeline_free(device, p, a), VK_ERROR_OUT_OF_HOST_MEMORY;
    out = p;
    return VK_SUCCESS;
}

} // namespace

VKAPI_ATTR VkResult VKAPI_CALL vkCreateGraphicsPipelines(VkDevice device, VkPipelineCache cache, uint32_t n,
                                                         const VkGraphicsPipelineCreateInfo* ci,
                                                         const VkAllocationCallbacks* pAllocator, VkPipeline* pPipelines) {
    Guard g(device->lock);
    VkResult res = VK_SUCCESS;
    for (uint32_t i = 0; i < n; ++i) {
        Pipeline* p = nullptr;
        const VkResult r = create_graphics(device, VKO(PipelineCache, cache), ci[i], pick(device, pAllocator), p);
        pPipelines[i] = handle<VkPipeline>(p);
        if (r != VK_SUCCESS) res = r;
    }
    return res;
}

namespace {

VkResult create_compute(VkDevice device, PipelineCache* cache, const VkComputePipelineCreateInfo& ci, const VkAllocationCallbacks* a,
                        Pipeline*& out) {
    const abi::PipeCaps& c = device->phys->inst->conn.pipe;
    if (!c.max_cs_threads || ci.stage.stage != VK_SHADER_STAGE_COMPUTE_BIT) return VK_ERROR_INITIALIZATION_FAILED;
    auto* p = make<Pipeline>(a);
    if (!p) return VK_ERROR_OUT_OF_HOST_MEMORY;
    p->bind = VK_PIPELINE_BIND_POINT_COMPUTE;
    p->layout = VKO(PipelineLayout, ci.layout);
    VkResult r = compile_stage(device, cache, ci.stage, gpu::shader::Stage::kCompute, p->cs);
    const uint32_t* ls = p->cs.refl.local_size;
    // workgroups beyond the device limits cannot run
    if (r == VK_SUCCESS && (ls[0] > c.max_cs_size_x || ls[1] > c.max_cs_size_y || ls[2] > c.max_cs_size_z ||
                            uint64_t{ls[0]} * ls[1] * ls[2] > c.max_cs_threads || p->cs.refl.shared_bytes > c.max_cs_shared ||
                            p->cs.refl.sbufs.size() > c.max_cs_storage_bufs || p->cs.refl.images.size() > c.max_cs_images))
        r = VK_ERROR_INITIALIZATION_FAILED;
    if (r != VK_SUCCESS) return pipeline_free(device, p, a), r;
    out = p;
    return VK_SUCCESS;
}

} // namespace

VKAPI_ATTR VkResult VKAPI_CALL vkCreateComputePipelines(VkDevice device, VkPipelineCache cache, uint32_t n,
                                                        const VkComputePipelineCreateInfo* ci,
                                                        const VkAllocationCallbacks* pAllocator, VkPipeline* pPipelines) {
    Guard g(device->lock);
    VkResult res = VK_SUCCESS;
    for (uint32_t i = 0; i < n; ++i) {
        Pipeline* p = nullptr;
        const VkResult r = create_compute(device, VKO(PipelineCache, cache), ci[i], pick(device, pAllocator), p);
        pPipelines[i] = handle<VkPipeline>(p);
        if (r != VK_SUCCESS) res = r;
    }
    return res;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyPipeline(VkDevice device, VkPipeline pipeline, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    pipeline_free(device, VKO(Pipeline, pipeline), pick(device, pAllocator));
}
