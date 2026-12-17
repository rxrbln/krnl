// libvk instance, physical device, device, queue, memory and synchronization objects
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/pipe.h"
#include "vk/vk_int.h"

using namespace vki;

namespace vki {

void* host_alloc(const VkAllocationCallbacks* a, size_t size, VkSystemAllocationScope scope) {
    if (a && a->pfnAllocation) return a->pfnAllocation(a->pUserData, size, 16, scope);
    return usr::malloc(size);
}

void host_free(const VkAllocationCallbacks* a, void* p) {
    if (!p) return;
    if (a && a->pfnFree) a->pfnFree(a->pUserData, p);
    else usr::free(p);
}

const VkAllocationCallbacks* pick(VkDevice_T* d, const VkAllocationCallbacks* a) { return a ? a : d ? d->a() : nullptr; }

uint32_t f32_bits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

} // namespace vki

namespace {

bool str_eq(const char* a, const char* b) {
    while (*a && *a == *b) ++a, ++b;
    return *a == *b;
}

VkExtensionProperties ext(const char* name, uint32_t ver) {
    VkExtensionProperties e{};
    str_copy(e.extensionName, sizeof(e.extensionName), name);
    e.specVersion = ver;
    return e;
}

const abi::PipeCaps& caps(VkPhysicalDevice p) { return p->inst->conn.pipe; }

float cap_f32(uint32_t bits, float def) {
    float f;
    __builtin_memcpy(&f, &bits, 4);
    return bits ? f : def;
}

// Whether compute shaders can load and store every format shaderStorageImageExtendedFormats stands for
bool extended_storage_formats(const Conn& c) {
    static constexpr VkFormat kFmts[] = {
        VK_FORMAT_R16G16_SFLOAT, VK_FORMAT_B10G11R11_UFLOAT_PACK32, VK_FORMAT_R16_SFLOAT, VK_FORMAT_R16G16B16A16_UNORM,
        VK_FORMAT_A2B10G10R10_UNORM_PACK32, VK_FORMAT_R16G16_UNORM, VK_FORMAT_R8G8_UNORM, VK_FORMAT_R16_UNORM, VK_FORMAT_R8_UNORM,
        VK_FORMAT_R16G16B16A16_SNORM, VK_FORMAT_R16G16_SNORM, VK_FORMAT_R8G8_SNORM, VK_FORMAT_R16_SNORM, VK_FORMAT_R8_SNORM,
        VK_FORMAT_R16G16_SINT, VK_FORMAT_R8G8_SINT, VK_FORMAT_R16_SINT, VK_FORMAT_R8_SINT, VK_FORMAT_A2B10G10R10_UINT_PACK32,
        VK_FORMAT_R16G16_UINT, VK_FORMAT_R8G8_UINT, VK_FORMAT_R16_UINT, VK_FORMAT_R8_UINT,
    };
    if (!c.pipe.max_cs_threads) return false;
    for (VkFormat f : kFmts)
        if (!(format_props(c, f).optimalTilingFeatures & VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT)) return false;
    return true;
}

// textureCompressionBC
bool bc_formats(const Conn& c) {
    constexpr VkFormatFeatureFlags kNeed = VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT |
                                           VK_FORMAT_FEATURE_BLIT_SRC_BIT;
    for (uint32_t f = VK_FORMAT_BC1_RGB_UNORM_BLOCK; f <= VK_FORMAT_BC7_SRGB_BLOCK; ++f)
        if ((format_props(c, static_cast<VkFormat>(f)).optimalTilingFeatures & kNeed) != kNeed) return false;
    return true;
}

VkPhysicalDeviceFeatures supported_features(VkPhysicalDevice p) {
    const uint32_t f = caps(p).features;
    VkPhysicalDeviceFeatures s{};
    s.robustBufferAccess = VK_TRUE; // gpu-srv bounds every access to the bound ranges
    s.fullDrawIndexUint32 = VK_TRUE;
    s.imageCubeArray = (f & abi::kPipeFeatTexCubeArray) ? VK_TRUE : VK_FALSE;
    s.independentBlend = (f & abi::kPipeFeatIndepBlend) ? VK_TRUE : VK_FALSE;
    s.dualSrcBlend = (f & abi::kPipeFeatDualSrc) ? VK_TRUE : VK_FALSE;
    s.sampleRateShading = (p->inst->conn.pipe.features2 & abi::kPipeFeat2SampleShading) ? VK_TRUE : VK_FALSE;
    s.multiViewport = (p->inst->conn.pipe.features2 & abi::kPipeFeat2MultiViewport) ? VK_TRUE : VK_FALSE;
    s.logicOp = VK_TRUE;
    s.multiDrawIndirect = VK_TRUE;
    s.drawIndirectFirstInstance = VK_TRUE;
    s.depthClamp = (f & abi::kPipeFeatDepthClamp) ? VK_TRUE : VK_FALSE;
    s.geometryShader = (f & abi::kPipeFeatGeometry) ? VK_TRUE : VK_FALSE;
    s.tessellationShader = (p->inst->conn.pipe.features2 & abi::kPipeFeat2Tessellation) ? VK_TRUE : VK_FALSE;
    s.shaderTessellationAndGeometryPointSize = s.geometryShader || s.tessellationShader ? VK_TRUE : VK_FALSE;
    s.alphaToOne = sample_counts(p->inst->conn, false) > VK_SAMPLE_COUNT_1_BIT ? VK_TRUE : VK_FALSE;
    s.depthBiasClamp = VK_TRUE;
    s.fillModeNonSolid = VK_TRUE;
    s.wideLines = cap_f32(caps(p).max_line_width, 1.0f) > 1.0f ? VK_TRUE : VK_FALSE;
    s.largePoints = cap_f32(caps(p).max_point_size, 1.0f) > 1.0f ? VK_TRUE : VK_FALSE;
    s.samplerAnisotropy = caps(p).max_aniso >= 2 ? VK_TRUE : VK_FALSE;
    s.textureCompressionBC = bc_formats(p->inst->conn) ? VK_TRUE : VK_FALSE;
    // the frontend selects descriptor array elements by a chain of conditions
    s.shaderUniformBufferArrayDynamicIndexing = VK_TRUE;
    s.shaderSampledImageArrayDynamicIndexing = VK_TRUE;
    s.shaderStorageBufferArrayDynamicIndexing = VK_TRUE;
    s.shaderStorageImageArrayDynamicIndexing = VK_TRUE;
    s.shaderClipDistance = VK_TRUE;
    s.shaderCullDistance = (p->inst->conn.pipe.features2 & abi::kPipeFeat2CullDistance) ? VK_TRUE : VK_FALSE;
    s.shaderStorageImageExtendedFormats = extended_storage_formats(p->inst->conn) ? VK_TRUE : VK_FALSE;
    // IR image units convert texels per the bound view's format, whatever the shader declares
    s.shaderStorageImageReadWithoutFormat = s.shaderStorageImageWriteWithoutFormat = VK_TRUE;
    s.occlusionQueryPrecise = caps(p).samples_bits ? VK_TRUE : VK_FALSE; // the pipe counts samples exactly
    s.pipelineStatisticsQuery = (caps(p).features2 & abi::kPipeFeat2PipelineStats) ? VK_TRUE : VK_FALSE;
    s.inheritedQueries = VK_TRUE; // secondaries run inline, within the queries of the primary
    s.depthBounds = (caps(p).features2 & abi::kPipeFeat2DepthBounds) ? VK_TRUE : VK_FALSE;
    // each pipeline bound in a subpass without attachments sends its own sample count with the targets
    const bool empty_ms = (caps(p).features2 & abi::kPipeFeat2EmptySamples) && sample_counts(p->inst->conn, false) > VK_SAMPLE_COUNT_1_BIT;
    s.variableMultisampleRate = empty_ms ? VK_TRUE : VK_FALSE;
    // stores need storage buffer bindings in the stages
    const bool gsb = caps(p).max_gfx_storage_bufs != 0;
    s.vertexPipelineStoresAndAtomics = gsb && (caps(p).features2 & abi::kPipeFeat2VertexStores) ? VK_TRUE : VK_FALSE;
    s.fragmentStoresAndAtomics = gsb && (caps(p).features2 & abi::kPipeFeat2FragmentStores) ? VK_TRUE : VK_FALSE;
    return s;
}

// VK_EXT_shader_viewport_index_layer
bool vertex_layer(VkPhysicalDevice p) { return caps(p).features2 & abi::kPipeFeat2VertexLayer; }
// VK_KHR_sampler_mirror_clamp_to_edge, in Vulkan 1.2 the feature samplerMirrorClampToEdge
bool mirror_clamp(VkPhysicalDevice p) { return caps(p).features2 & abi::kPipeFeat2MirrorClamp; }

bool features_ok(const VkPhysicalDeviceFeatures& have, const VkPhysicalDeviceFeatures& want) {
    const auto* h = reinterpret_cast<const VkBool32*>(&have);
    const auto* w = reinterpret_cast<const VkBool32*>(&want);
    for (size_t i = 0; i < sizeof(want) / sizeof(VkBool32); ++i)
        if (w[i] && !h[i]) return false;
    return true;
}

constexpr uint32_t kMemTypes = 2; // 0: device local, 1: host visible + coherent + cached

} // namespace

// --- Global and instance commands ---

VKAPI_ATTR VkResult VKAPI_CALL vkEnumerateInstanceExtensionProperties(const char* pLayerName, uint32_t* pPropertyCount,
                                                                      VkExtensionProperties* pProperties) {
    if (pLayerName) return VK_ERROR_LAYER_NOT_PRESENT;
    const VkExtensionProperties e[2] = {ext(VK_KHR_SURFACE_EXTENSION_NAME, VK_KHR_SURFACE_SPEC_VERSION),
                                        ext(VK_KHR_DISPLAY_EXTENSION_NAME, VK_KHR_DISPLAY_SPEC_VERSION)};
    return fill_array(e, 2, pPropertyCount, pProperties);
}

VKAPI_ATTR VkResult VKAPI_CALL vkEnumerateInstanceLayerProperties(uint32_t* pPropertyCount, VkLayerProperties*) {
    *pPropertyCount = 0;
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreateInstance(const VkInstanceCreateInfo* ci, const VkAllocationCallbacks* pAllocator,
                                                VkInstance* pInstance) {
    if (ci->pApplicationInfo && ci->pApplicationInfo->apiVersion &&
        VK_API_VERSION_MAJOR(ci->pApplicationInfo->apiVersion) == 1 && VK_API_VERSION_MINOR(ci->pApplicationInfo->apiVersion) > 0) {
        // Vulkan 1.0 implementations reject newer API versions
        return VK_ERROR_INCOMPATIBLE_DRIVER;
    }
    if (ci->enabledLayerCount) return VK_ERROR_LAYER_NOT_PRESENT;
    bool surf = false, disp = false;
    for (uint32_t i = 0; i < ci->enabledExtensionCount; ++i) {
        const char* n = ci->ppEnabledExtensionNames[i];
        if (str_eq(n, VK_KHR_SURFACE_EXTENSION_NAME)) surf = true;
        else if (str_eq(n, VK_KHR_DISPLAY_EXTENSION_NAME)) disp = true;
        else return VK_ERROR_EXTENSION_NOT_PRESENT;
    }
    // the transport sets up the process heap: connect before the first allocation
    Conn conn;
    const bool connected = drm_open(conn);
    auto* inst = make<VkInstance_T>(pAllocator, VK_SYSTEM_ALLOCATION_SCOPE_INSTANCE);
    if (!inst) {
        if (connected) drm_close();
        return VK_ERROR_OUT_OF_HOST_MEMORY;
    }
    if (pAllocator) inst->alloc = *pAllocator, inst->has_alloc = true;
    inst->ext_surface = surf, inst->ext_display = disp;
    inst->conn = conn, inst->connected = connected;
    if (inst->connected && (inst->conn.caps & abi::kDrmCapPipe)) {
        inst->phys = make<VkPhysicalDevice_T>(pAllocator, VK_SYSTEM_ALLOCATION_SCOPE_INSTANCE);
        if (!inst->phys) {
            drm_close();
            destroy(pAllocator, inst);
            return VK_ERROR_OUT_OF_HOST_MEMORY;
        }
        inst->phys->inst = inst;
    }
    *pInstance = inst;
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyInstance(VkInstance instance, const VkAllocationCallbacks* pAllocator) {
    if (!instance) return;
    destroy(pAllocator, instance->phys);
    if (instance->connected) drm_close();
    destroy(pAllocator, instance);
}

VKAPI_ATTR VkResult VKAPI_CALL vkEnumeratePhysicalDevices(VkInstance instance, uint32_t* pCount, VkPhysicalDevice* pDevices) {
    const uint32_t n = instance->phys ? 1u : 0u;
    VkPhysicalDevice p = instance->phys;
    return fill_array(&p, n, pCount, pDevices);
}

VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceFeatures(VkPhysicalDevice physicalDevice, VkPhysicalDeviceFeatures* pFeatures) {
    *pFeatures = supported_features(physicalDevice);
}

VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceFormatProperties(VkPhysicalDevice physicalDevice, VkFormat format,
                                                               VkFormatProperties* pFormatProperties) {
    *pFormatProperties = format_props(physicalDevice->inst->conn, format);
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceImageFormatProperties(VkPhysicalDevice physicalDevice, VkFormat format,
                                                                        VkImageType type, VkImageTiling tiling,
                                                                        VkImageUsageFlags usage, VkImageCreateFlags flags,
                                                                        VkImageFormatProperties* out) {
    *out = VkImageFormatProperties{};
    const VkFormatProperties fp = format_props(physicalDevice->inst->conn, format);
    const VkFormatFeatureFlags ff = tiling == VK_IMAGE_TILING_LINEAR ? fp.linearTilingFeatures : fp.optimalTilingFeatures;
    const abi::PipeCaps& c = caps(physicalDevice);
    const FormatInfo& fi = format_info(format);
    if (!ff || (flags & (VK_IMAGE_CREATE_SPARSE_BINDING_BIT | VK_IMAGE_CREATE_SPARSE_RESIDENCY_BIT |
                         VK_IMAGE_CREATE_SPARSE_ALIASED_BIT)))
        return VK_ERROR_FORMAT_NOT_SUPPORTED;
    struct Need {
        VkImageUsageFlags usage;
        VkFormatFeatureFlags feat;
    };
    const Need need[] = {
        {VK_IMAGE_USAGE_TRANSFER_SRC_BIT, VK_FORMAT_FEATURE_TRANSFER_SRC_BIT},
        {VK_IMAGE_USAGE_TRANSFER_DST_BIT, VK_FORMAT_FEATURE_TRANSFER_DST_BIT},
        {VK_IMAGE_USAGE_SAMPLED_BIT, VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT},
        {VK_IMAGE_USAGE_STORAGE_BIT, VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT},
        {VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT},
        {VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT},
        {VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT, VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT},
    };
    for (const Need& n : need)
        if ((usage & n.usage) && !(ff & n.feat)) return VK_ERROR_FORMAT_NOT_SUPPORTED;
    if (usage & VK_IMAGE_USAGE_TRANSIENT_ATTACHMENT_BIT &&
        !(usage & (VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                   VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT)))
        return VK_ERROR_FORMAT_NOT_SUPPORTED;
    const uint32_t max2d = c.max_tex_size ? c.max_tex_size : 4096u;
    uint32_t maxdim = max2d, levels = 1;
    switch (type) {
    case VK_IMAGE_TYPE_1D: out->maxExtent = {max2d, 1, 1}; break;
    case VK_IMAGE_TYPE_2D:
        if ((flags & VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT) && !(c.features & abi::kPipeFeatTexCube))
            return VK_ERROR_FORMAT_NOT_SUPPORTED;
        if (flags & VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT) maxdim = c.max_cube_size ? c.max_cube_size : max2d;
        out->maxExtent = {maxdim, maxdim, 1};
        break;
    case VK_IMAGE_TYPE_3D:
        if (!(c.features & abi::kPipeFeatTex3d) || (fi.aspects & (kAspDepth | kAspStencil)) || fi.block > 1)
            return VK_ERROR_FORMAT_NOT_SUPPORTED;
        maxdim = c.max_tex3d_size ? c.max_tex3d_size : 256u;
        out->maxExtent = {maxdim, maxdim, maxdim};
        break;
    default: return VK_ERROR_FORMAT_NOT_SUPPORTED;
    }
    for (uint32_t m = maxdim; m > 1; m >>= 1) ++levels;
    out->maxMipLevels = levels;
    out->maxArrayLayers = type == VK_IMAGE_TYPE_3D ? 1u
                          : (c.features & abi::kPipeFeatTexArray) ? (c.max_layers ? c.max_layers : 256u)
                          : (flags & VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT) ? 6u : 1u;
    if (tiling == VK_IMAGE_TILING_LINEAR) out->maxMipLevels = 1, out->maxArrayLayers = 1;
    out->sampleCounts = VK_SAMPLE_COUNT_1_BIT;
    if (tiling == VK_IMAGE_TILING_OPTIMAL && type == VK_IMAGE_TYPE_2D && !(flags & VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT) &&
        !(usage & VK_IMAGE_USAGE_STORAGE_BIT) &&
        (ff & (VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT | VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT)) &&
        fmt_cap(physicalDevice->inst->conn, fi.pipe, abi::kFmtCapMultisample))
        out->sampleCounts = sample_counts(physicalDevice->inst->conn,
                                          usage & (VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT));
    out->maxResourceSize = 256ull * 1024u * 1024u;
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceProperties(VkPhysicalDevice physicalDevice, VkPhysicalDeviceProperties* p) {
    const Conn& cn = physicalDevice->inst->conn;
    const abi::PipeCaps& c = cn.pipe;
    const bool hw = c.features & abi::kPipeFeatHw;
    *p = VkPhysicalDeviceProperties{};
    p->apiVersion = VK_API_VERSION_1_0;
    p->driverVersion = VK_MAKE_API_VERSION(0, 0, 1, 0);
    p->deviceType = hw ? VK_PHYSICAL_DEVICE_TYPE_OTHER : VK_PHYSICAL_DEVICE_TYPE_CPU;
    char name[VK_MAX_PHYSICAL_DEVICE_NAME_SIZE] = "krnl ";
    str_copy(name + 5, sizeof(name) - 5, cn.driver);
    str_copy(p->deviceName, sizeof(p->deviceName), name);
    // pipeline cache identity: driver name, pipe level, record format and the IR wire version
    for (uint32_t i = 0; i < 9; ++i) p->pipelineCacheUUID[i] = static_cast<uint8_t>(cn.driver[i]);
    p->pipelineCacheUUID[9] = static_cast<uint8_t>(c.level);
    p->pipelineCacheUUID[10] = 'v', p->pipelineCacheUUID[11] = kCacheFormat;
    for (uint32_t i = 0; i < 4; ++i) p->pipelineCacheUUID[12 + i] = static_cast<uint8_t>(gpu::shader::kWireVersion >> (8 * i));

    const uint32_t tex = c.max_tex_size ? c.max_tex_size : 4096u;
    VkPhysicalDeviceLimits& l = p->limits;
    l.maxImageDimension1D = l.maxImageDimension2D = tex;
    l.maxImageDimension3D = (c.features & abi::kPipeFeatTex3d) ? (c.max_tex3d_size ? c.max_tex3d_size : 256u) : 0u;
    l.maxImageDimensionCube = (c.features & abi::kPipeFeatTexCube) ? (c.max_cube_size ? c.max_cube_size : tex) : 0u;
    l.maxImageArrayLayers = (c.features & abi::kPipeFeatTexArray) ? (c.max_layers ? c.max_layers : 256u) : 1u;
    l.maxTexelBufferElements = c.max_texel_buffer ? c.max_texel_buffer : tex; // else bound as 1D texture copies
    l.maxUniformBufferRange = 65536;
    l.maxStorageBufferRange = storage_range(c);
    l.maxPushConstantsSize = 128;
    l.maxMemoryAllocationCount = 4096;
    l.maxSamplerAllocationCount = 4000;
    l.bufferImageGranularity = 1; // images are separate GEM objects, never aliased with buffers
    l.sparseAddressSpaceSize = 0;
    l.maxBoundDescriptorSets = 8;
    const uint32_t units = c.max_fs_units ? c.max_fs_units : 16u;
    l.maxPerStageDescriptorSamplers = units;
    l.maxPerStageDescriptorUniformBuffers = 15; // IR constant buffers 1..15
    // graphics stages read storage buffers as their own bindings, else as cbufs 1..15 shared with uniform buffers
    // and range sizes
    uint32_t sbufs = c.max_gfx_storage_bufs ? (c.max_gfx_storage_bufs < 32 ? c.max_gfx_storage_bufs : 32) : 14;
    if (c.max_cs_threads && c.max_cs_storage_bufs < sbufs) sbufs = c.max_cs_storage_bufs;
    l.maxPerStageDescriptorStorageBuffers = sbufs;
    // Sampled images, storage images (graphics reads), texel buffers and input attachments share the stage's
    // texture units; units beyond the sampling ones go to storage images and input attachments half each.
    // Without max_tex_bindings each type is reported as the whole shared pool.
    const uint32_t tex_units = c.max_tex_bindings > units ? (c.max_tex_bindings < 32 ? c.max_tex_bindings : 32u) : units;
    const uint32_t fetch = tex_units - units;
    uint32_t simg = fetch ? fetch - fetch / 2 : units;
    if (c.max_gfx_images) simg = c.max_gfx_images < 32 ? c.max_gfx_images : 32u; // image slots instead of texture units
    if (c.max_cs_threads && c.max_cs_images < simg) simg = c.max_cs_images;
    l.maxPerStageDescriptorSampledImages = units;
    l.maxPerStageDescriptorStorageImages = simg;
    l.maxPerStageDescriptorInputAttachments = fetch ? fetch / 2 : units;
    // the required minimum: the per-type limits and colour attachments, at most 128 (types may share units)
    const uint32_t res = units + 15 + sbufs + simg + l.maxPerStageDescriptorInputAttachments + (c.max_targets ? c.max_targets : 1u);
    l.maxPerStageResources = res < 128 ? res : 128u;
    l.maxDescriptorSetSamplers = l.maxDescriptorSetSampledImages = 4096;
    l.maxDescriptorSetUniformBuffers = 4096;
    l.maxDescriptorSetUniformBuffersDynamic = 4096;
    l.maxDescriptorSetStorageBuffers = l.maxDescriptorSetStorageBuffersDynamic = 4096;
    l.maxDescriptorSetStorageImages = l.maxDescriptorSetInputAttachments = 4096;
    l.maxVertexInputAttributes = c.max_attribs ? c.max_attribs : 16u;
    l.maxVertexInputBindings = 16;
    l.maxVertexInputAttributeOffset = 2047;
    l.maxVertexInputBindingStride = 2048;
    l.maxVertexOutputComponents = (c.max_varyings ? c.max_varyings : 16u) * 4u;
    l.maxFragmentInputComponents = l.maxVertexOutputComponents;
    if (c.features & abi::kPipeFeatGeometry) {
        l.maxGeometryShaderInvocations = gpu::shader::kMaxGsInvocations;
        l.maxGeometryInputComponents = c.max_gs_inputs * 4, l.maxGeometryOutputComponents = c.max_gs_outputs * 4;
        l.maxGeometryOutputVertices = c.max_gs_vertices, l.maxGeometryTotalOutputComponents = c.max_gs_vec4s * 4;
    }
    if (c.features2 & abi::kPipeFeat2Tessellation) {
        l.maxTessellationGenerationLevel = c.max_tess_level, l.maxTessellationPatchSize = c.max_patch_vertices;
        l.maxTessellationControlPerVertexInputComponents = l.maxTessellationControlPerVertexOutputComponents = c.max_tess_vec4s * 4;
        l.maxTessellationControlPerPatchOutputComponents = c.max_patch_vec4s * 4;
        l.maxTessellationControlTotalOutputComponents = c.max_tess_total_vec4s * 4;
        l.maxTessellationEvaluationInputComponents = l.maxTessellationEvaluationOutputComponents = c.max_tess_vec4s * 4;
    }
    l.maxFragmentOutputAttachments = c.max_targets ? c.max_targets : 1u;
    l.maxFragmentDualSrcAttachments = (c.features & abi::kPipeFeatDualSrc) ? 1 : 0;
    l.maxFragmentCombinedOutputResources = l.maxFragmentOutputAttachments;
    l.subPixelPrecisionBits = 4;
    l.subTexelPrecisionBits = 4;
    l.mipmapPrecisionBits = 4;
    l.maxDrawIndexedIndexValue = 0xffffffffu;
    l.maxDrawIndirectCount = 0xffffffffu;
    l.maxSamplerLodBias = 16.0f;
    l.maxSamplerAnisotropy = c.max_aniso >= 2 ? static_cast<float>(c.max_aniso) : 1.0f;
    l.maxViewports = (c.features2 & abi::kPipeFeat2MultiViewport) ? abi::kPipeMaxViewports : 1;
    l.maxViewportDimensions[0] = l.maxViewportDimensions[1] = tex;
    l.viewportBoundsRange[0] = -32768.0f, l.viewportBoundsRange[1] = 32767.0f;
    l.minMemoryMapAlignment = 64;
    l.minTexelBufferOffsetAlignment = 256;
    l.minUniformBufferOffsetAlignment = 256;
    l.minStorageBufferOffsetAlignment = 256;
    l.minTexelOffset = -8, l.maxTexelOffset = 7;
    l.minInterpolationOffset = -0.5f, l.maxInterpolationOffset = 0.4375f;
    l.subPixelInterpolationOffsetBits = 4;
    l.maxFramebufferWidth = l.maxFramebufferHeight = tex;
    l.maxFramebufferLayers = l.maxImageArrayLayers;
    l.framebufferColorSampleCounts = l.framebufferDepthSampleCounts = sample_counts(cn, false);
    l.framebufferStencilSampleCounts = l.framebufferColorSampleCounts;
    l.framebufferNoAttachmentsSampleCounts =
        (cn.pipe.features2 & abi::kPipeFeat2EmptySamples) ? l.framebufferColorSampleCounts : VK_SAMPLE_COUNT_1_BIT;
    l.maxColorAttachments = l.maxFragmentOutputAttachments;
    l.sampledImageColorSampleCounts = l.sampledImageIntegerSampleCounts = sample_counts(cn, true);
    l.sampledImageDepthSampleCounts = l.sampledImageColorSampleCounts;
    l.sampledImageStencilSampleCounts = stencil_views(cn) ? sample_counts(cn, true) : VK_SAMPLE_COUNT_1_BIT;
    l.storageImageSampleCounts = VK_SAMPLE_COUNT_1_BIT;
    l.maxSampleMaskWords = 1;
    l.timestampComputeAndGraphics = timestamp_bits(c) ? VK_TRUE : VK_FALSE;
    if (c.max_cs_threads) {
        l.maxComputeSharedMemorySize = c.max_cs_shared;
        l.maxComputeWorkGroupCount[0] = l.maxComputeWorkGroupCount[1] = l.maxComputeWorkGroupCount[2] = 65535;
        l.maxComputeWorkGroupInvocations = c.max_cs_threads;
        l.maxComputeWorkGroupSize[0] = c.max_cs_size_x, l.maxComputeWorkGroupSize[1] = c.max_cs_size_y;
        l.maxComputeWorkGroupSize[2] = c.max_cs_size_z;
    }
    l.timestampPeriod = 1.0f; // the pipe reports nanoseconds
    l.maxClipDistances = 8;
    l.maxCullDistances = (c.features2 & abi::kPipeFeat2CullDistance) ? 8u : 0u;
    l.maxCombinedClipAndCullDistances = 8;
    l.discreteQueuePriorities = 2;
    l.pointSizeRange[0] = 1.0f, l.pointSizeRange[1] = cap_f32(c.max_point_size, 1.0f);
    l.lineWidthRange[0] = 1.0f, l.lineWidthRange[1] = cap_f32(c.max_line_width, 1.0f);
    // the backend's size steps; integral sizes only without them
    l.pointSizeGranularity = cap_f32(c.point_size_gran, 1.0f), l.lineWidthGranularity = cap_f32(c.line_width_gran, 1.0f);
    l.strictLines = VK_FALSE;
    l.standardSampleLocations = gpu::pipe::standard_sample_positions(c) ? VK_TRUE : VK_FALSE;
    l.optimalBufferCopyOffsetAlignment = 1;
    l.optimalBufferCopyRowPitchAlignment = 1;
    l.nonCoherentAtomSize = 64;
}

VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceQueueFamilyProperties(VkPhysicalDevice physicalDevice, uint32_t* pCount,
                                                                    VkQueueFamilyProperties* pProps) {
    VkQueueFamilyProperties q{};
    q.queueFlags = VK_QUEUE_GRAPHICS_BIT | VK_QUEUE_TRANSFER_BIT;
    if (physicalDevice->inst->conn.pipe.max_cs_threads) q.queueFlags |= VK_QUEUE_COMPUTE_BIT;
    q.queueCount = 1;
    q.timestampValidBits = timestamp_bits(physicalDevice->inst->conn.pipe);
    q.minImageTransferGranularity = {1, 1, 1};
    fill_array(&q, 1, pCount, pProps);
}

VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceMemoryProperties(VkPhysicalDevice physicalDevice,
                                                               VkPhysicalDeviceMemoryProperties* p) {
    *p = VkPhysicalDeviceMemoryProperties{};
    p->memoryTypeCount = kMemTypes;
    p->memoryTypes[0] = {VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, 0};
    p->memoryTypes[1] = {VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT |
                             VK_MEMORY_PROPERTY_HOST_CACHED_BIT, 1};
    const uint32_t vram = physicalDevice->inst->conn.vram_bytes;
    p->memoryHeapCount = 2;
    p->memoryHeaps[0] = {vram ? vram : 256ull * 1024u * 1024u, VK_MEMORY_HEAP_DEVICE_LOCAL_BIT};
    p->memoryHeaps[1] = {physicalDevice->inst->conn.host_bytes, 0};
}

VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceSparseImageFormatProperties(VkPhysicalDevice, VkFormat, VkImageType,
                                                                          VkSampleCountFlagBits, VkImageUsageFlags,
                                                                          VkImageTiling, uint32_t* pCount,
                                                                          VkSparseImageFormatProperties*) {
    *pCount = 0;
}

VKAPI_ATTR VkResult VKAPI_CALL vkEnumerateDeviceExtensionProperties(VkPhysicalDevice physicalDevice, const char* pLayerName,
                                                                    uint32_t* pCount, VkExtensionProperties* pProps) {
    if (pLayerName) return VK_ERROR_LAYER_NOT_PRESENT;
    VkExtensionProperties e[3];
    uint32_t n = 0;
    e[n++] = ext(VK_KHR_SWAPCHAIN_EXTENSION_NAME, VK_KHR_SWAPCHAIN_SPEC_VERSION);
    if (vertex_layer(physicalDevice))
        e[n++] = ext(VK_EXT_SHADER_VIEWPORT_INDEX_LAYER_EXTENSION_NAME, VK_EXT_SHADER_VIEWPORT_INDEX_LAYER_SPEC_VERSION);
    if (mirror_clamp(physicalDevice))
        e[n++] = ext(VK_KHR_SAMPLER_MIRROR_CLAMP_TO_EDGE_EXTENSION_NAME, VK_KHR_SAMPLER_MIRROR_CLAMP_TO_EDGE_SPEC_VERSION);
    return fill_array(e, n, pCount, pProps);
}

VKAPI_ATTR VkResult VKAPI_CALL vkEnumerateDeviceLayerProperties(VkPhysicalDevice, uint32_t* pCount, VkLayerProperties*) {
    *pCount = 0;
    return VK_SUCCESS;
}

// --- Device and queue ---

VKAPI_ATTR VkResult VKAPI_CALL vkCreateDevice(VkPhysicalDevice physicalDevice, const VkDeviceCreateInfo* ci,
                                              const VkAllocationCallbacks* pAllocator, VkDevice* pDevice) {
    if (ci->enabledLayerCount) return VK_ERROR_LAYER_NOT_PRESENT;
    bool sc = false;
    for (uint32_t i = 0; i < ci->enabledExtensionCount; ++i) {
        const char* n = ci->ppEnabledExtensionNames[i];
        if (str_eq(n, VK_KHR_SWAPCHAIN_EXTENSION_NAME)) sc = true;
        else if (!(str_eq(n, VK_EXT_SHADER_VIEWPORT_INDEX_LAYER_EXTENSION_NAME) && vertex_layer(physicalDevice)) &&
                 !(str_eq(n, VK_KHR_SAMPLER_MIRROR_CLAMP_TO_EDGE_EXTENSION_NAME) && mirror_clamp(physicalDevice)))
            return VK_ERROR_EXTENSION_NOT_PRESENT;
    }
    const VkPhysicalDeviceFeatures have = supported_features(physicalDevice);
    if (ci->pEnabledFeatures && !features_ok(have, *ci->pEnabledFeatures)) return VK_ERROR_FEATURE_NOT_PRESENT;
    for (uint32_t i = 0; i < ci->queueCreateInfoCount; ++i)
        if (ci->pQueueCreateInfos[i].queueFamilyIndex != 0 || ci->pQueueCreateInfos[i].queueCount > 1)
            return VK_ERROR_INITIALIZATION_FAILED;
    const VkAllocationCallbacks* a = pAllocator ? pAllocator : physicalDevice->inst->has_alloc ? &physicalDevice->inst->alloc : nullptr;
    auto* d = make<VkDevice_T>(a, VK_SYSTEM_ALLOCATION_SCOPE_DEVICE);
    if (!d) return VK_ERROR_OUT_OF_HOST_MEMORY;
    if (a) d->alloc = *a, d->has_alloc = true;
    d->phys = physicalDevice;
    d->queue.dev = d;
    d->ext_swapchain = sc;
    if (ci->pEnabledFeatures) d->features = *ci->pEnabledFeatures;
    // a gpu-srv client of its own: objects, state and losses are not shared with other devices
    if (!(d->file = drm_file_open())) return destroy(a, d), VK_ERROR_INITIALIZATION_FAILED;
    if (!losses_read(*d)) return drm_file_close(d->file), destroy(a, d), VK_ERROR_DEVICE_LOST;
    *pDevice = d;
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyDevice(VkDevice device, const VkAllocationCallbacks* pAllocator) {
    if (!device) return;
    {
        Guard g(device->lock); // every other use of the device has returned, as Vulkan requires
        queue_drop(device->queue);
        batches_release(*device);
        cs_flush(*device);
        gem_close(*device, device->scratch);
    }
    drm_file_close(device->file); // gpu-srv frees what the application left
    destroy(pick(device, pAllocator), device);
}

VKAPI_ATTR void VKAPI_CALL vkGetDeviceQueue(VkDevice device, uint32_t, uint32_t, VkQueue* pQueue) { *pQueue = &device->queue; }

namespace vki {

// Host tests link no transport: a pause loop stands in for the sleep.
__attribute__((weak)) void lock_wait(volatile uint32_t* w, uint32_t v) {
    for (uint32_t i = 0; i < 1000u && __atomic_load_n(w, __ATOMIC_RELAXED) == v; ++i) {
    }
}
__attribute__((weak)) void lock_wake(volatile uint32_t*) {}

__attribute__((weak)) void host_sleep_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms * 1000u; ++i) __asm__ volatile("" ::: "memory");
}

__attribute__((weak)) uint64_t host_now_us() {
    static uint32_t calls;
    return uint64_t{__atomic_add_fetch(&calls, 1u, __ATOMIC_RELAXED)} * 10u;
}

// The caller holds the device lock; other threads get it between polls
VkResult queue_wait(VkDevice_T& d, bool (*done)(VkDevice_T&, const void*), const void* ctx, uint64_t timeout_ns) {
    for (PollWait w;; d.lock.unlock(), w.pause(), d.lock.lock()) {
        queue_pump(d.queue);
        batches_poll(d, timeout_ns == ~uint64_t{0});
        if (d.cs.lost) return VK_ERROR_DEVICE_LOST;
        if (done(d, ctx)) return VK_SUCCESS;
        if (w.elapsed_us() >= timeout_ns / 1000u) return VK_TIMEOUT;
    }
}

} // namespace vki

namespace {

bool queue_idle(VkDevice_T& d, const void*) {
    return d.queue.head >= d.queue.pending.size() && !d.queue.run && d.batches.empty();
}

} // namespace

// Waits for queued work; a queue stopped at an unset event resumes once another thread sets it.
VKAPI_ATTR VkResult VKAPI_CALL vkQueueWaitIdle(VkQueue queue) {
    Guard g(queue->dev->lock);
    VkDevice_T& d = *queue->dev;
    const uint32_t errors = d.cs.errors;
    queue_wait(d, queue_idle, nullptr, ~uint64_t{0});
    (void)gpu_idle(d);
    return device_status(d, errors);
}

VKAPI_ATTR VkResult VKAPI_CALL vkDeviceWaitIdle(VkDevice device) { return vkQueueWaitIdle(&device->queue); }

// --- Memory ---

VKAPI_ATTR VkResult VKAPI_CALL vkAllocateMemory(VkDevice device, const VkMemoryAllocateInfo* ai,
                                                const VkAllocationCallbacks* pAllocator, VkDeviceMemory* pMemory) {
    Guard g(device->lock);
    if (ai->memoryTypeIndex >= kMemTypes) return VK_ERROR_OUT_OF_DEVICE_MEMORY;
    const uint64_t host_max = device->phys->inst->conn.host_bytes;
    const uint64_t most = ai->memoryTypeIndex == 1 ? (host_max < ~uint32_t{0} ? host_max : ~uint32_t{0}) : 256u << 20;
    if (ai->allocationSize > most) return VK_ERROR_OUT_OF_DEVICE_MEMORY;
    auto* m = make<Memory>(pick(device, pAllocator));
    if (!m) return VK_ERROR_OUT_OF_HOST_MEMORY;
    m->size = ai->allocationSize, m->type = ai->memoryTypeIndex;
    if (m->type == 1) {
        if (!mem_host(*device, *m)) {
            mem_release(*device, *m);
            return destroy(pick(device, pAllocator), m), VK_ERROR_OUT_OF_HOST_MEMORY;
        }
    }
    *pMemory = handle<VkDeviceMemory>(m);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkFreeMemory(VkDevice device, VkDeviceMemory memory, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    Memory* m = VKO(Memory, memory);
    if (!m) return;
    mem_release(*device, *m);
    destroy(pick(device, pAllocator), m);
}

VKAPI_ATTR VkResult VKAPI_CALL vkMapMemory(VkDevice device, VkDeviceMemory memory, VkDeviceSize offset, VkDeviceSize,
                                           VkMemoryMapFlags, void** ppData) {
    Guard g(device->lock);
    Memory* m = VKO(Memory, memory);
    if (!m->host) return VK_ERROR_MEMORY_MAP_FAILED;
    m->mapped = m->host_dirty = true;
    *ppData = m->host + offset;
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkUnmapMemory(VkDevice device, VkDeviceMemory memory) {
    Guard g(device->lock);
    Memory* m = VKO(Memory, memory);
    m->mapped = false;
    m->host_dirty = true;
}

VKAPI_ATTR VkResult VKAPI_CALL vkFlushMappedMemoryRanges(VkDevice device, uint32_t n, const VkMappedMemoryRange* r) {
    Guard g(device->lock);
    for (uint32_t i = 0; i < n; ++i) VKO(Memory, r[i].memory)->host_dirty = true;
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkInvalidateMappedMemoryRanges(VkDevice, uint32_t, const VkMappedMemoryRange*) {
    return VK_SUCCESS; // the host copy is refreshed before a fence signals
}

VKAPI_ATTR void VKAPI_CALL vkGetDeviceMemoryCommitment(VkDevice, VkDeviceMemory memory, VkDeviceSize* pCommitted) {
    *pCommitted = VKO(Memory, memory)->size;
}

// --- Fences, semaphores, events ---

VKAPI_ATTR VkResult VKAPI_CALL vkCreateFence(VkDevice device, const VkFenceCreateInfo* ci, const VkAllocationCallbacks* pAllocator,
                                             VkFence* pFence) {
    auto* f = make<Fence>(pick(device, pAllocator));
    if (!f) return VK_ERROR_OUT_OF_HOST_MEMORY;
    f->signaled = ci->flags & VK_FENCE_CREATE_SIGNALED_BIT;
    *pFence = handle<VkFence>(f);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyFence(VkDevice device, VkFence fence, const VkAllocationCallbacks* pAllocator) {
    destroy(pick(device, pAllocator), VKO(Fence, fence));
}

VKAPI_ATTR VkResult VKAPI_CALL vkResetFences(VkDevice device, uint32_t n, const VkFence* f) {
    Guard g(device->lock);
    for (uint32_t i = 0; i < n; ++i) VKO(Fence, f[i])->signaled = false;
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetFenceStatus(VkDevice device, VkFence fence) {
    Guard g(device->lock);
    queue_pump(device->queue);
    if (!VKO(Fence, fence)->signaled) batches_poll(*device, false);
    if (device->cs.lost) return VK_ERROR_DEVICE_LOST;
    return VKO(Fence, fence)->signaled ? VK_SUCCESS : VK_NOT_READY;
}

namespace {

struct FenceWait {
    uint32_t n;
    const VkFence* f;
    bool all;
};

bool fences_done(const FenceWait& w) {
    uint32_t done = 0;
    for (uint32_t i = 0; i < w.n; ++i) done += VKO(Fence, w.f[i])->signaled ? 1u : 0u;
    return w.all ? done == w.n : done > 0;
}

// Fences not yet submitted cannot signal on an idle queue
bool fences_or_idle(VkDevice_T& d, const void* ctx) { return fences_done(*static_cast<const FenceWait*>(ctx)) || queue_idle(d, nullptr); }

} // namespace

VKAPI_ATTR VkResult VKAPI_CALL vkWaitForFences(VkDevice device, uint32_t n, const VkFence* f, VkBool32 waitAll, uint64_t timeout) {
    Guard g(device->lock);
    const FenceWait w{n, f, waitAll != VK_FALSE};
    const VkResult r = queue_wait(*device, fences_or_idle, &w, timeout);
    return r != VK_SUCCESS || fences_done(w) ? r : VK_TIMEOUT;
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreateSemaphore(VkDevice device, const VkSemaphoreCreateInfo*,
                                                 const VkAllocationCallbacks* pAllocator, VkSemaphore* pSemaphore) {
    auto* s = make<Semaphore>(pick(device, pAllocator));
    if (!s) return VK_ERROR_OUT_OF_HOST_MEMORY;
    *pSemaphore = handle<VkSemaphore>(s);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroySemaphore(VkDevice device, VkSemaphore s, const VkAllocationCallbacks* pAllocator) {
    destroy(pick(device, pAllocator), VKO(Semaphore, s));
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreateEvent(VkDevice device, const VkEventCreateInfo*, const VkAllocationCallbacks* pAllocator,
                                             VkEvent* pEvent) {
    auto* e = make<Event>(pick(device, pAllocator));
    if (!e) return VK_ERROR_OUT_OF_HOST_MEMORY;
    *pEvent = handle<VkEvent>(e);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyEvent(VkDevice device, VkEvent e, const VkAllocationCallbacks* pAllocator) {
    destroy(pick(device, pAllocator), VKO(Event, e));
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetEventStatus(VkDevice device, VkEvent e) {
    Guard g(device->lock);
    queue_pump(device->queue);
    const Event& ev = *VKO(Event, e);
    if (ev.batch > device->completed) batches_poll(*device, false);
    if (device->cs.lost) return VK_ERROR_DEVICE_LOST;
    return (ev.batch > device->completed ? ev.shown : ev.set) ? VK_EVENT_SET : VK_EVENT_RESET;
}

// A queue waiting for the event continues here.
VKAPI_ATTR VkResult VKAPI_CALL vkSetEvent(VkDevice device, VkEvent e) {
    Guard g(device->lock);
    *VKO(Event, e) = {true, true, 0};
    const uint32_t errors = device->cs.errors;
    queue_pump(device->queue);
    return device_status(*device, errors);
}

VKAPI_ATTR VkResult VKAPI_CALL vkResetEvent(VkDevice device, VkEvent e) {
    Guard g(device->lock);
    *VKO(Event, e) = {};
    return VK_SUCCESS;
}

// --- Queries ---

VKAPI_ATTR VkResult VKAPI_CALL vkCreateQueryPool(VkDevice device, const VkQueryPoolCreateInfo* ci,
                                                 const VkAllocationCallbacks* pAllocator, VkQueryPool* pPool) {
    Guard g(device->lock);
    auto* q = make<QueryPool>(pick(device, pAllocator));
    if (!q) return VK_ERROR_OUT_OF_HOST_MEMORY;
    q->type = ci->queryType, q->count = ci->queryCount;
    if (q->type == VK_QUERY_TYPE_PIPELINE_STATISTICS) {
        q->stats = ci->pipelineStatistics & ((1u << abi::kPipeQueryStats) - 1);
        q->nvals = static_cast<uint32_t>(__builtin_popcount(q->stats));
    }
    const size_t nv = size_t{q->count} * q->nvals;
    if (!q->value.resize(nv) || !q->avail.resize(q->count) || !q->ids.resize(nv))
        return destroy(pick(device, pAllocator), q), VK_ERROR_OUT_OF_HOST_MEMORY;
    for (uint64_t& v : q->value) v = 0;
    for (uint8_t& a : q->avail) a = 0;
    for (uint32_t& id : q->ids) id = 0;
    *pPool = handle<VkQueryPool>(q);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyQueryPool(VkDevice device, VkQueryPool pool, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    QueryPool* q = VKO(QueryPool, pool);
    if (!q) return;
    query_pool_release(*device, *q);
    destroy(pick(device, pAllocator), q);
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetQueryPoolResults(VkDevice device, VkQueryPool pool, uint32_t first, uint32_t count,
                                                     size_t dataSize, void* pData, VkDeviceSize stride,
                                                     VkQueryResultFlags flags) {
    Guard g(device->lock);
    queue_pump(device->queue);
    if (device->cs.lost) return VK_ERROR_DEVICE_LOST;
    QueryPool* q = VKO(QueryPool, pool);
    VkResult res = VK_SUCCESS;
    auto* out = static_cast<uint8_t*>(pData);
    const size_t ws = (flags & VK_QUERY_RESULT_64_BIT) ? 8u : 4u, vals = ws * q->nvals;
    const size_t w = vals + ((flags & VK_QUERY_RESULT_WITH_AVAILABILITY_BIT) ? ws : 0u);
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t k = first + i;
        uint8_t* dst = out + i * stride;
        if (i * stride + w > dataSize) break;
        query_fetch(*device, *q, k, flags & VK_QUERY_RESULT_WAIT_BIT);
        if (device->cs.lost) return VK_ERROR_DEVICE_LOST;
        const bool av = q->avail[k] == kAvailable;
        if (!av) res = VK_NOT_READY;
        uint8_t b[(abi::kPipeQueryStats + 1) * 8];
        query_bytes(*q, k, flags, b);
        // unavailable values are only written as partial results
        if (av || (flags & VK_QUERY_RESULT_PARTIAL_BIT)) __builtin_memcpy(dst, b, vals);
        if (flags & VK_QUERY_RESULT_WITH_AVAILABILITY_BIT) __builtin_memcpy(dst + vals, b + vals, ws);
    }
    return res;
}

// --- Pipeline cache: the standard header, then the records of PipelineCache::data ---

namespace vki {

namespace {

constexpr size_t kCacheHdr = 16 + VK_UUID_SIZE, kRecHdr = 20;

uint32_t rd32(const uint8_t* p) {
    uint32_t v;
    __builtin_memcpy(&v, p, 4);
    return v;
}

// Bytes of the well-formed records at the start of p[0, n).
size_t cache_records(const uint8_t* p, size_t n) {
    size_t pos = 0;
    while (n - pos >= kRecHdr) {
        const size_t len = (size_t{rd32(p + pos + 16)} + 3u) & ~size_t{3};
        if (len > n - pos - kRecHdr) break;
        pos += kRecHdr + len;
    }
    return pos;
}

} // namespace

const uint8_t* cache_find(const PipelineCache& c, const CacheKey& key, uint32_t& bytes) {
    const uint8_t* p = c.data.data();
    for (size_t pos = 0; pos + kRecHdr <= c.data.size();) {
        const uint32_t len = rd32(p + pos + 16);
        if (!__builtin_memcmp(p + pos, key.k, 16)) {
            bytes = len;
            return p + pos + kRecHdr;
        }
        pos += kRecHdr + ((size_t{len} + 3u) & ~size_t{3});
    }
    return nullptr;
}

bool cache_add(PipelineCache& c, const CacheKey& key, const uint8_t* blob, uint32_t bytes) {
    uint32_t n;
    if (cache_find(c, key, n)) return true;
    const size_t at = c.data.size(), len = (size_t{bytes} + 3u) & ~size_t{3};
    if (!c.data.resize(at + kRecHdr + len)) return false;
    uint8_t* p = c.data.data() + at;
    __builtin_memcpy(p, key.k, 16);
    __builtin_memcpy(p + 16, &bytes, 4);
    __builtin_memcpy(p + kRecHdr, blob, bytes);
    __builtin_memset(p + kRecHdr + bytes, 0, len - bytes);
    return true;
}

} // namespace vki

namespace {

void cache_header(VkPhysicalDevice phys, uint8_t* h) {
    VkPhysicalDeviceProperties p;
    vkGetPhysicalDeviceProperties(phys, &p);
    const uint32_t w[4] = {static_cast<uint32_t>(kCacheHdr), VK_PIPELINE_CACHE_HEADER_VERSION_ONE, p.vendorID, p.deviceID};
    __builtin_memcpy(h, w, 16);
    __builtin_memcpy(h + 16, p.pipelineCacheUUID, VK_UUID_SIZE);
}

// Records of another cache; returns false only when memory runs out.
bool cache_merge(PipelineCache& dst, const uint8_t* p, size_t n) {
    for (size_t pos = 0; pos < n;) {
        const uint32_t len = rd32(p + pos + 16);
        CacheKey k;
        __builtin_memcpy(k.k, p + pos, 16);
        if (!cache_add(dst, k, p + pos + kRecHdr, len)) return false;
        pos += kRecHdr + ((size_t{len} + 3u) & ~size_t{3});
    }
    return true;
}

} // namespace

VKAPI_ATTR VkResult VKAPI_CALL vkCreatePipelineCache(VkDevice device, const VkPipelineCacheCreateInfo* ci,
                                                     const VkAllocationCallbacks* pAllocator, VkPipelineCache* pCache) {
    Guard g(device->lock);
    auto* c = make<PipelineCache>(pick(device, pAllocator));
    if (!c) return VK_ERROR_OUT_OF_HOST_MEMORY;
    uint8_t h[kCacheHdr];
    cache_header(device->phys, h);
    __builtin_memcpy(c->uuid, h + 16, VK_UUID_SIZE);
    // data of another driver, device or version leaves the cache empty
    const auto* in = static_cast<const uint8_t*>(ci->pInitialData);
    if (in && ci->initialDataSize >= kCacheHdr && rd32(in) >= kCacheHdr && rd32(in) <= ci->initialDataSize &&
        !__builtin_memcmp(in + 4, h + 4, kCacheHdr - 4)) {
        const uint8_t* recs = in + rd32(in);
        if (!cache_merge(*c, recs, cache_records(recs, ci->initialDataSize - rd32(in)))) {
            destroy(pick(device, pAllocator), c);
            return VK_ERROR_OUT_OF_HOST_MEMORY;
        }
    }
    *pCache = handle<VkPipelineCache>(c);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyPipelineCache(VkDevice device, VkPipelineCache cache, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    destroy(pick(device, pAllocator), VKO(PipelineCache, cache));
}

// Whole records only: a short buffer gets the header and the records that fit.
VKAPI_ATTR VkResult VKAPI_CALL vkGetPipelineCacheData(VkDevice device, VkPipelineCache cache, size_t* pSize, void* pData) {
    Guard g(device->lock);
    const PipelineCache& c = *VKO(PipelineCache, cache);
    if (!pData) {
        *pSize = kCacheHdr + c.data.size();
        return VK_SUCCESS;
    }
    if (*pSize < kCacheHdr) {
        *pSize = 0;
        return VK_INCOMPLETE;
    }
    auto* out = static_cast<uint8_t*>(pData);
    cache_header(device->phys, out);
    size_t n = 0;
    const uint8_t* p = c.data.data();
    while (n + kRecHdr <= c.data.size()) {
        const size_t rec = kRecHdr + ((size_t{rd32(p + n + 16)} + 3u) & ~size_t{3});
        if (kCacheHdr + n + rec > *pSize) break;
        n += rec;
    }
    __builtin_memcpy(out + kCacheHdr, p, n);
    const bool all = n == c.data.size();
    *pSize = kCacheHdr + n;
    return all ? VK_SUCCESS : VK_INCOMPLETE;
}

VKAPI_ATTR VkResult VKAPI_CALL vkMergePipelineCaches(VkDevice device, VkPipelineCache dst, uint32_t n, const VkPipelineCache* src) {
    Guard g(device->lock);
    for (uint32_t i = 0; i < n; ++i) {
        const PipelineCache& s = *VKO(PipelineCache, src[i]);
        if (!cache_merge(*VKO(PipelineCache, dst), s.data.data(), s.data.size())) return VK_ERROR_OUT_OF_HOST_MEMORY;
    }
    return VK_SUCCESS;
}
