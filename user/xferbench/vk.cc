// Transfer benchmark: mapped memory, staging copies and reads in Vulkan
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "xferbench.h"

#include <vulkan/vulkan.h>

#include "libc/stdlib.h"

namespace xfer {

namespace {

VkInstance g_inst;
VkPhysicalDevice g_phys;
VkDevice g_dev;
VkQueue g_queue;
VkCommandPool g_pool;
VkCommandBuffer g_cmd;
VkFence g_fence;
VkPhysicalDeviceMemoryProperties g_mem;

bool good(VkResult r, const char* what) {
    return r == VK_SUCCESS || why("%s: %s (%d)", what, r == VK_ERROR_OUT_OF_HOST_MEMORY ? "out of host memory"
                                  : r == VK_ERROR_OUT_OF_DEVICE_MEMORY ? "out of device memory"
                                  : r == VK_ERROR_DEVICE_LOST ? "device lost" : "error", r);
}

bool find_gpu() {
    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "xferbench", app.apiVersion = VK_API_VERSION_1_0;
    VkInstanceCreateInfo ic{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    ic.pApplicationInfo = &app;
    if (!good(vkCreateInstance(&ic, nullptr, &g_inst), "vkCreateInstance")) return false;
    uint32_t n = 1;
    const VkResult r = vkEnumeratePhysicalDevices(g_inst, &n, &g_phys);
    if ((r != VK_SUCCESS && r != VK_INCOMPLETE) || !n) return why("no Vulkan device");
    return vkGetPhysicalDeviceMemoryProperties(g_phys, &g_mem), true;
}

void close_device() {
    if (!g_dev) return;
    vkDestroyFence(g_dev, g_fence, nullptr), vkDestroyCommandPool(g_dev, g_pool, nullptr), vkDestroyDevice(g_dev, nullptr);
    g_dev = VK_NULL_HANDLE, g_pool = VK_NULL_HANDLE, g_fence = VK_NULL_HANDLE;
}

// One for each line, as a device can be lost
bool open_device() {
    const float priority = 1.0f;
    VkDeviceQueueCreateInfo qc{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    qc.queueCount = 1, qc.pQueuePriorities = &priority;
    VkDeviceCreateInfo dc{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    dc.queueCreateInfoCount = 1, dc.pQueueCreateInfos = &qc;
    if (!good(vkCreateDevice(g_phys, &dc, nullptr, &g_dev), "vkCreateDevice")) return false;
    vkGetDeviceQueue(g_dev, 0, 0, &g_queue);
    VkCommandPoolCreateInfo pc{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pc.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    if (!good(vkCreateCommandPool(g_dev, &pc, nullptr, &g_pool), "vkCreateCommandPool")) return false;
    VkCommandBufferAllocateInfo ca{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ca.commandPool = g_pool, ca.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, ca.commandBufferCount = 1;
    const VkFenceCreateInfo fc{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO, nullptr, 0};
    return good(vkAllocateCommandBuffers(g_dev, &ca, &g_cmd), "vkAllocateCommandBuffers") &&
           good(vkCreateFence(g_dev, &fc, nullptr, &g_fence), "vkCreateFence");
}

// Records the commands of f, submits them and waits for the GPU
template <class F> bool submit(const F& f) {
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    if (!good(vkBeginCommandBuffer(g_cmd, &bi), "vkBeginCommandBuffer")) return false;
    f();
    if (!good(vkEndCommandBuffer(g_cmd), "vkEndCommandBuffer")) return false;
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1, si.pCommandBuffers = &g_cmd;
    return good(vkQueueSubmit(g_queue, 1, &si, g_fence), "vkQueueSubmit") &&
           good(vkWaitForFences(g_dev, 1, &g_fence, VK_TRUE, UINT64_MAX), "vkWaitForFences") &&
           good(vkResetFences(g_dev, 1, &g_fence), "vkResetFences");
}

uint32_t mem_type(uint32_t bits, bool host) {
    const VkMemoryPropertyFlags want = host ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                                            : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    for (uint32_t i = 0; i < g_mem.memoryTypeCount; ++i)
        if ((bits >> i & 1) && (g_mem.memoryTypes[i].propertyFlags & want) == want) return i;
    return 0;
}

// Memory of its own, host memory stays mapped
struct Memory {
    VkDeviceMemory mem = VK_NULL_HANDLE;
    uint8_t* map = nullptr;
    bool ready = false;
    Memory() = default;
    Memory(const Memory&) = delete;
    Memory& operator=(const Memory&) = delete;
    ~Memory() { vkFreeMemory(g_dev, mem, nullptr); }
    bool alloc(const VkMemoryRequirements& r, bool host) {
        VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        ai.allocationSize = r.size, ai.memoryTypeIndex = mem_type(r.memoryTypeBits, host);
        return good(vkAllocateMemory(g_dev, &ai, nullptr, &mem), "vkAllocateMemory") &&
               (!host || good(vkMapMemory(g_dev, mem, 0, VK_WHOLE_SIZE, 0, reinterpret_cast<void**>(&map)), "vkMapMemory"));
    }
};

struct Buffer : Memory {
    VkBuffer buf = VK_NULL_HANDLE;
    Buffer(uint64_t size, bool host) {
        VkBufferCreateInfo ci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
        ci.size = size, ci.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        VkMemoryRequirements r;
        if (!good(vkCreateBuffer(g_dev, &ci, nullptr, &buf), "vkCreateBuffer")) return;
        vkGetBufferMemoryRequirements(g_dev, buf, &r);
        ready = alloc(r, host) && good(vkBindBufferMemory(g_dev, buf, mem, 0), "vkBindBufferMemory");
    }
    ~Buffer() { vkDestroyBuffer(g_dev, buf, nullptr); }
};

void copy(const Buffer& from, uint64_t at, const Buffer& to, uint64_t where, uint64_t n) {
    const VkBufferCopy c{at, where, n};
    vkCmdCopyBuffer(g_cmd, from.buf, to.buf, 1, &c);
}

void barrier(VkAccessFlags from, VkAccessFlags to, VkPipelineStageFlags before, VkPipelineStageFlags after) {
    VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    b.srcAccessMask = from, b.dstAccessMask = to;
    vkCmdPipelineBarrier(g_cmd, before, after, 0, 1, &b, 0, nullptr, 0, nullptr);
}

// What a copy wrote becomes visible to the host
void to_host() { barrier(VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT); }

// n bytes of device memory, read through a buffer of their own
bool same(const Buffer& b, uint64_t at, Buffer& through, const uint8_t* want, uint64_t n) {
    return submit([&] { copy(b, at, through, 0, n), to_host(); }) &&
           (!memcmp(through.map, want, n) || why("memory at byte %lu differs", static_cast<unsigned long>(at)));
}

// 4 KiB of a mapped object change before a submit that uses only them
struct Change final : Transfer {
    const uint64_t size;
    Buffer host, device, chk;
    explicit Change(uint64_t bytes) : size(bytes), host(bytes, true), device(batch_of(kMinSize) * kMinSize, false), chk(kMinSize, true) {
        batch = batch_of(kMinSize);
        if (host.map) memcpy(host.map, source(0), size);
    }
    bool prepare(uint32_t) override { return host.ready && device.ready && chk.ready; }
    bool run(uint32_t k) override {
        const uint64_t at = uint64_t{k} * 4099 * kMinSize % size; // not next to the last one
        memcpy(host.map + at, source(k), kMinSize);
        return submit([&] { copy(host, at, device, k % batch * kMinSize, kMinSize); });
    }
    bool check(uint32_t k) override {
        for (uint32_t i = k; i < k + batch; ++i)
            if (!same(device, i % batch * kMinSize, chk, source(i), kMinSize)) return false;
        return true;
    }
};

// All of a mapped object is written, then copied to memory of the device
struct Rewrite final : Transfer {
    const uint64_t size;
    Buffer host, device, chk;
    explicit Rewrite(uint64_t bytes) : size(bytes), host(bytes, true), device(bytes * batch_of(bytes), false), chk(bytes, true) { batch = batch_of(bytes); }
    bool prepare(uint32_t) override { return host.ready && device.ready && chk.ready; }
    bool run(uint32_t k) override {
        memcpy(host.map, source(k), size);
        return submit([&] { copy(host, 0, device, k % batch * size, size); });
    }
    bool check(uint32_t k) override {
        for (uint32_t i = k; i < k + batch; ++i)
            if (!same(device, i % batch * size, chk, source(i), size)) return false;
        return true;
    }
};

struct Image : Memory {
    VkImage img = VK_NULL_HANDLE;
    uint32_t w = 1, h = 1;
    ~Image() { vkDestroyImage(g_dev, img, nullptr); }
    bool create(uint64_t size) {
        while (uint64_t{w} * w * 4 < size) w *= 2;
        h = static_cast<uint32_t>(size / 4 / w);
        VkPhysicalDeviceProperties p;
        vkGetPhysicalDeviceProperties(g_phys, &p);
        if (p.limits.maxImageDimension2D < w) return why("images have at most %u texels in a row", p.limits.maxImageDimension2D);
        VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        ci.imageType = VK_IMAGE_TYPE_2D, ci.format = VK_FORMAT_R8G8B8A8_UNORM, ci.extent = {w, h, 1}, ci.mipLevels = ci.arrayLayers = 1;
        ci.samples = VK_SAMPLE_COUNT_1_BIT, ci.tiling = VK_IMAGE_TILING_OPTIMAL;
        ci.usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        VkMemoryRequirements r;
        if (!good(vkCreateImage(g_dev, &ci, nullptr, &img), "vkCreateImage")) return false;
        vkGetImageMemoryRequirements(g_dev, img, &r);
        return ready = alloc(r, false) && good(vkBindImageMemory(g_dev, img, mem, 0), "vkBindImageMemory");
    }
    void layout(VkImageLayout from, VkImageLayout to, VkAccessFlags before, VkAccessFlags after) const {
        VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        b.oldLayout = from, b.newLayout = to, b.srcAccessMask = before, b.dstAccessMask = after;
        b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = img, b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(g_cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);
    }
    VkBufferImageCopy region() const {
        VkBufferImageCopy r{};
        r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, r.imageExtent = {w, h, 1};
        return r;
    }
};

// Staging memory is written, then copied to an image
struct Staging final : Transfer {
    const uint64_t size;
    Buffer host, chk;
    Image* img;
    explicit Staging(uint64_t bytes) : size(bytes), host(bytes, true), chk(bytes, true), img(new_images(batch_of(bytes))) { batch = batch_of(bytes); }
    ~Staging() {
        for (uint32_t i = 0; img && i < batch; ++i) img[i].~Image();
        free(img);
    }
    static Image* new_images(uint32_t n) {
        auto* p = static_cast<Image*>(calloc(n, sizeof(Image)));
        for (uint32_t i = 0; p && i < n; ++i) p[i].w = p[i].h = 1;
        return p;
    }
    bool prepare(uint32_t k) override {
        if (!host.ready || !chk.ready) return false;
        if (!img) return why("out of memory");
        for (uint32_t i = 0; !k && i < batch; ++i)
            if (!img[i].create(size)) return false;
        return true;
    }
    bool run(uint32_t k) override {
        const Image& m = img[k % batch];
        memcpy(host.map, source(k), size);
        return submit([&] {
            const VkBufferImageCopy r = m.region();
            m.layout(VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 0, VK_ACCESS_TRANSFER_WRITE_BIT);
            vkCmdCopyBufferToImage(g_cmd, host.buf, m.img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &r);
        });
    }
    bool check(uint32_t k) override {
        for (uint32_t i = k; i < k + batch; ++i) {
            const Image& m = img[i % batch];
            const bool done = submit([&] {
                const VkBufferImageCopy r = m.region();
                m.layout(VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT);
                vkCmdCopyImageToBuffer(g_cmd, m.img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, chk.buf, 1, &r), to_host();
            });
            if (!done) return false;
            if (memcmp(chk.map, source(i), size)) return why("image differs");
        }
        return true;
    }
};

// Memory of the device is copied to a mapped object, and from there to the program
struct Read final : Transfer {
    const uint64_t size;
    Buffer up, device, host;
    uint8_t* to;
    explicit Read(uint64_t bytes) : size(bytes), up(bytes, true), device(bytes * batch_of(bytes), false), host(bytes, true),
                                    to(static_cast<uint8_t*>(malloc(bytes * batch_of(bytes)))) { batch = batch_of(bytes); }
    ~Read() { free(to); }
    bool prepare(uint32_t k) override {
        if (!up.ready || !device.ready || !host.ready) return false;
        if (!to) return why("out of memory");
        memset(to, 0xa5, size * batch);
        for (uint32_t i = k; i < k + batch; ++i) {
            memcpy(up.map, source(i), size);
            if (!submit([&] { copy(up, 0, device, i % batch * size, size); })) return false;
        }
        return true;
    }
    bool run(uint32_t k) override {
        if (!submit([&] { copy(device, k % batch * size, host, 0, size), to_host(); })) return false;
        return memcpy(to + k % batch * size, host.map, size), true;
    }
    bool check(uint32_t k) override {
        for (uint32_t i = k; i < k + batch; ++i)
            if (memcmp(to + i % batch * size, source(i), size)) return why("contents differ");
        return true;
    }
};

template <class T> void path(const char* name, uint64_t size, uint64_t bytes) {
    g_why[0] = 0;
    if (open_device()) {
        T t(size);
        if (!g_why[0]) measure(name, size, bytes, t);
        else refused(name, size);
    } else {
        refused(name, size);
    }
    close_device();
}

} // namespace

void run_vk() {
    if (!find_gpu()) return refused("vk", 0);
    sizes("vk mapped, 4 KiB changed", [](uint64_t n) { path<Change>("vk mapped, 4 KiB changed", n, kMinSize); });
    sizes("vk mapped, all written", [](uint64_t n) { path<Rewrite>("vk mapped, all written", n, n); });
    sizes("vk read back", [](uint64_t n) { path<Read>("vk read back", n, n); });
    sizes("vk staging to image", [](uint64_t n) { path<Staging>("vk staging to image", n, n); });
    vkDestroyInstance(g_inst, nullptr);
}

} // namespace xfer
