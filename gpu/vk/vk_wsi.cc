// libvk window system integration: VK_KHR_surface, VK_KHR_display and VK_KHR_swapchain on the krnl console
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vk/vk_int.h"

using namespace vki;

namespace {

// One display with one plane: the connector in its current mode.
VkDisplayKHR the_display(VkPhysicalDevice p) { return handle<VkDisplayKHR>(&p->inst->display); }
VkDisplayModeKHR the_mode(VkPhysicalDevice p) { return handle<VkDisplayModeKHR>(&p->inst->display.mode); }

const VkDisplayModeParametersKHR& current_mode(VkPhysicalDevice p) {
    VkInstance_T& inst = *p->inst;
    Display& d = inst.display;
    if (__atomic_load_n(&d.queried, __ATOMIC_ACQUIRE)) return d.mode;
    Guard g(d.lock);
    if (d.queried) return d.mode;
    d.mode.visibleRegion = {inst.conn.width, inst.conn.height};
    d.mode.refreshRate = 60000;
    Window win;
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kModeGetModes);
    r.cs_shm_id = win.id, r.cs_shm_off = sizeof(abi::DrmReq), r.cs_bytes = static_cast<uint32_t>(win.payload_bytes());
    abi::DrmResp resp{};
    if (!win.call(r, &resp)) resp.size = 0; // the defaults stand
    const size_t n = (resp.size < win.payload_bytes() ? resp.size : win.payload_bytes()) / sizeof(abi::DrmModeInfo);
    for (size_t i = 0; i < n; ++i) {
        abi::DrmModeInfo m;
        __builtin_memcpy(&m, win.payload() + i * sizeof(m), sizeof(m));
        const bool cur = (m.flags & abi::kDrmModeFlagCurrent) || (m.width == inst.conn.width && m.height == inst.conn.height);
        if (cur && m.refresh_hz) {
            d.mode.refreshRate = m.refresh_hz * 1000u;
            if (m.flags & abi::kDrmModeFlagCurrent) break;
        }
    }
    __atomic_store_n(&d.queried, true, __ATOMIC_RELEASE);
    return d.mode;
}

constexpr VkImageUsageFlags kSwapUsage =
    VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;

void release_images(VkDevice device, Swapchain* sc) {
    cs_flush(*device);
    if (sc->flipped) {
        // hand the console scanout back before its replacement goes away
        abi::DrmReq pf{};
        pf.op = static_cast<uint32_t>(abi::DrmOp::kPageFlip);
        pf.handle = abi::kDrmHandleScanout;
        drm_call(pf, nullptr, device->file);
    }
    for (Image* img : sc->images) {
        gem_close(*device, img->gem);
        destroy(device->a(), img);
    }
    sc->images.reset();
}

} // namespace

// --- VK_KHR_surface ---

VKAPI_ATTR void VKAPI_CALL vkDestroySurfaceKHR(VkInstance instance, VkSurfaceKHR surface, const VkAllocationCallbacks* pAllocator) {
    destroy(pAllocator ? pAllocator : instance->has_alloc ? &instance->alloc : nullptr, VKO(Surface, surface));
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfaceSupportKHR(VkPhysicalDevice, uint32_t family, VkSurfaceKHR, VkBool32* pSupported) {
    *pSupported = family == 0 ? VK_TRUE : VK_FALSE;
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfaceCapabilitiesKHR(VkPhysicalDevice, VkSurfaceKHR surface,
                                                                         VkSurfaceCapabilitiesKHR* c) {
    const Surface* s = VKO(Surface, surface);
    *c = VkSurfaceCapabilitiesKHR{};
    c->minImageCount = 1;
    c->maxImageCount = 0; // limited by video memory only
    c->currentExtent = c->minImageExtent = c->maxImageExtent = s->extent;
    c->maxImageArrayLayers = 1;
    c->supportedTransforms = c->currentTransform = VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR;
    c->supportedCompositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    c->supportedUsageFlags = kSwapUsage;
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfaceFormatsKHR(VkPhysicalDevice p, VkSurfaceKHR, uint32_t* pCount,
                                                                    VkSurfaceFormatKHR* pFormats) {
    const VkSurfaceFormatKHR f[2] = {{VK_FORMAT_B8G8R8A8_UNORM, VK_COLOR_SPACE_SRGB_NONLINEAR_KHR},
                                     {VK_FORMAT_B8G8R8A8_SRGB, VK_COLOR_SPACE_SRGB_NONLINEAR_KHR}};
    VkFormatProperties srgb;
    vkGetPhysicalDeviceFormatProperties(p, VK_FORMAT_B8G8R8A8_SRGB, &srgb);
    return fill_array(f, srgb.optimalTilingFeatures & VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT ? 2 : 1, pCount, pFormats);
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfacePresentModesKHR(VkPhysicalDevice, VkSurfaceKHR, uint32_t* pCount,
                                                                         VkPresentModeKHR* pModes) {
    const VkPresentModeKHR m[2] = {VK_PRESENT_MODE_FIFO_KHR, VK_PRESENT_MODE_IMMEDIATE_KHR};
    return fill_array(m, 2, pCount, pModes);
}

// --- VK_KHR_display ---

VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceDisplayPropertiesKHR(VkPhysicalDevice p, uint32_t* pCount,
                                                                       VkDisplayPropertiesKHR* pProps) {
    VkDisplayPropertiesKHR d{};
    d.display = the_display(p);
    d.displayName = "krnl console";
    d.physicalResolution = current_mode(p).visibleRegion;
    d.supportedTransforms = VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR;
    return fill_array(&d, 1, pCount, pProps);
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceDisplayPlanePropertiesKHR(VkPhysicalDevice p, uint32_t* pCount,
                                                                            VkDisplayPlanePropertiesKHR* pProps) {
    const VkDisplayPlanePropertiesKHR pl{the_display(p), 0};
    return fill_array(&pl, 1, pCount, pProps);
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetDisplayPlaneSupportedDisplaysKHR(VkPhysicalDevice p, uint32_t plane, uint32_t* pCount,
                                                                     VkDisplayKHR* pDisplays) {
    const VkDisplayKHR d = the_display(p);
    return fill_array(&d, plane == 0 ? 1u : 0u, pCount, pDisplays);
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetDisplayModePropertiesKHR(VkPhysicalDevice p, VkDisplayKHR, uint32_t* pCount,
                                                             VkDisplayModePropertiesKHR* pProps) {
    const VkDisplayModePropertiesKHR m{the_mode(p), current_mode(p)};
    return fill_array(&m, 1, pCount, pProps);
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreateDisplayModeKHR(VkPhysicalDevice p, VkDisplayKHR, const VkDisplayModeCreateInfoKHR* ci,
                                                      const VkAllocationCallbacks*, VkDisplayModeKHR* pMode) {
    const VkDisplayModeParametersKHR& m = current_mode(p);
    if (ci->parameters.visibleRegion.width != m.visibleRegion.width || ci->parameters.visibleRegion.height != m.visibleRegion.height ||
        ci->parameters.refreshRate != m.refreshRate)
        return VK_ERROR_INITIALIZATION_FAILED;
    *pMode = the_mode(p);
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetDisplayPlaneCapabilitiesKHR(VkPhysicalDevice p, VkDisplayModeKHR, uint32_t,
                                                                VkDisplayPlaneCapabilitiesKHR* c) {
    const VkExtent2D e = current_mode(p).visibleRegion;
    *c = VkDisplayPlaneCapabilitiesKHR{};
    c->supportedAlpha = VK_DISPLAY_PLANE_ALPHA_OPAQUE_BIT_KHR;
    c->minSrcExtent = c->maxSrcExtent = c->minDstExtent = c->maxDstExtent = e;
    c->maxSrcPosition = c->maxDstPosition = {0, 0};
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkCreateDisplayPlaneSurfaceKHR(VkInstance instance, const VkDisplaySurfaceCreateInfoKHR* ci,
                                                              const VkAllocationCallbacks* pAllocator, VkSurfaceKHR* pSurface) {
    auto* s = make<Surface>(pAllocator ? pAllocator : instance->has_alloc ? &instance->alloc : nullptr);
    if (!s) return VK_ERROR_OUT_OF_HOST_MEMORY;
    s->extent = ci->imageExtent;
    *pSurface = handle<VkSurfaceKHR>(s);
    return VK_SUCCESS;
}

// --- VK_KHR_swapchain ---

VKAPI_ATTR VkResult VKAPI_CALL vkCreateSwapchainKHR(VkDevice device, const VkSwapchainCreateInfoKHR* ci,
                                                    const VkAllocationCallbacks* pAllocator, VkSwapchainKHR* pSwapchain) {
    Guard g(device->lock);
    auto* sc = make<Swapchain>(pick(device, pAllocator));
    if (!sc) return VK_ERROR_OUT_OF_HOST_MEMORY;
    sc->extent = ci->imageExtent, sc->format = ci->imageFormat, sc->mode = ci->presentMode;
    for (uint32_t i = 0; i < ci->minImageCount; ++i) {
        auto* img = make<Image>(device->a());
        if (!img || !sc->images.push(img)) {
            if (img) destroy(device->a(), img);
            release_images(device, sc);
            destroy(pick(device, pAllocator), sc);
            return VK_ERROR_OUT_OF_HOST_MEMORY;
        }
        img->format = ci->imageFormat, img->extent = {ci->imageExtent.width, ci->imageExtent.height, 1};
        img->usage = ci->imageUsage, img->swapchain = true;
        abi::DrmReq r{};
        r.width = ci->imageExtent.width, r.height = ci->imageExtent.height, r.bpp = 32;
        // video memory images flip to scanout; others are copied by kPresent
        r.flags = abi::kGemFlagVram, r.x = image_use(ci->imageUsage) | abi::kTexUseTarget | abi::kTexUseScanout;
        img->gem = gem_create(*device, r);
        if (!img->gem) {
            r.flags = abi::kGemFlagShm, r.x = 0;
            img->gem = gem_create(*device, r);
        }
        if (!img->gem) {
            release_images(device, sc);
            destroy(pick(device, pAllocator), sc);
            return VK_ERROR_OUT_OF_DEVICE_MEMORY;
        }
    }
    *pSwapchain = handle<VkSwapchainKHR>(sc);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroySwapchainKHR(VkDevice device, VkSwapchainKHR swapchain, const VkAllocationCallbacks* pAllocator) {
    Guard g(device->lock);
    Swapchain* sc = VKO(Swapchain, swapchain);
    if (!sc) return;
    release_images(device, sc);
    destroy(pick(device, pAllocator), sc);
}

VKAPI_ATTR VkResult VKAPI_CALL vkGetSwapchainImagesKHR(VkDevice, VkSwapchainKHR swapchain, uint32_t* pCount, VkImage* pImages) {
    Swapchain* sc = VKO(Swapchain, swapchain);
    const uint32_t n = static_cast<uint32_t>(sc->images.size());
    if (!pImages) {
        *pCount = n;
        return VK_SUCCESS;
    }
    const uint32_t c = *pCount < n ? *pCount : n;
    for (uint32_t i = 0; i < c; ++i) pImages[i] = handle<VkImage>(sc->images[i]);
    *pCount = c;
    return c < n ? VK_INCOMPLETE : VK_SUCCESS;
}

// Presentation completes within vkQueuePresentKHR, so every image is available at once.
VKAPI_ATTR VkResult VKAPI_CALL vkAcquireNextImageKHR(VkDevice device, VkSwapchainKHR swapchain, uint64_t, VkSemaphore sem, VkFence fence,
                                                     uint32_t* pIndex) {
    Guard g(device->lock);
    if (device->cs.lost) return VK_ERROR_DEVICE_LOST;
    Swapchain* sc = VKO(Swapchain, swapchain);
    *pIndex = sc->next;
    sc->next = (sc->next + 1u) % static_cast<uint32_t>(sc->images.size());
    if (sem) VKO(Semaphore, sem)->signaled = true;
    if (fence) VKO(Fence, fence)->signaled = true;
    return VK_SUCCESS;
}

namespace vki {

// Presents queued by vkQueuePresentKHR run here in queue order (vk_exec.cc).
VkResult present_items(VkDevice_T& d, const PresentItem* items, size_t n) {
    const uint32_t errors = d.cs.errors;
    for (size_t i = 0; i < n; ++i) {
        Swapchain* sc = items[i].sc;
        const Image* img = sc->images[items[i].index];
        const uint32_t w[7] = {abi::gpu_cmd_hdr(abi::GpuCmdOp::kPresent, 7), img->gem, 0, 0, sc->extent.width, sc->extent.height,
                               sc->mode == VK_PRESENT_MODE_IMMEDIATE_KHR ? 0u : abi::kPageFlipFlagVsync};
        cs_words(d, w, 7);
        (void)cs_flush(d);
        sc->flipped = true;
    }
    return device_status(d, errors);
}

} // namespace vki
