// libvk command pools, command buffers and command recording
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vk/vk_cmd.h"

using namespace vki;

namespace {

// Appends a record; the payload and `extra` trailing bytes are zeroed.
template <class T> T* rec(VkCommandBuffer cb, Op op, size_t extra = 0, uint8_t** tail = nullptr) {
    const size_t ps = (sizeof(T) + 7u) & ~size_t{7};
    if (extra > (~size_t{0}) - 7u) return nullptr;
    const size_t ex = (extra + 7u) & ~size_t{7};
    if (ex > UINT32_MAX - sizeof(Hdr) - ps) return nullptr;
    const size_t total = sizeof(Hdr) + ps + ex;
    const size_t pos = cb->cmds.size();
    if (total > (~size_t{0}) - pos || !cb->cmds.resize(pos + total)) return nullptr;
    uint8_t* b = cb->cmds.data() + pos;
    __builtin_memset(b, 0, total);
    Hdr* h = reinterpret_cast<Hdr*>(b);
    h->op = op, h->size = static_cast<uint32_t>(total);
    if (tail) *tail = b + sizeof(Hdr) + ps;
    return reinterpret_cast<T*>(b + sizeof(Hdr));
}

template <class R> void rec_copy(VkCommandBuffer cb, Op op, void* src, void* dst, uint32_t n, const R* regions,
                                 VkFilter filter = VK_FILTER_NEAREST) {
    if (n > (UINT32_MAX / sizeof(R))) return;
    uint8_t* t;
    if (CCopy* c = rec<CCopy>(cb, op, sizeof(R) * n, &t)) {
        c->src = src, c->dst = dst, c->n = n, c->filter = filter;
        if (n) __builtin_memcpy(t, regions, sizeof(R) * n);
    }
}

void float_cmd(VkCommandBuffer cb, Op op, float a, float b = 0, float c = 0, float d = 0) {
    if (CFloat* f = rec<CFloat>(cb, op)) f->v[0] = a, f->v[1] = b, f->v[2] = c, f->v[3] = d;
}

void free_cb(VkCommandBuffer cb) {
    const VkAllocationCallbacks* a = cb->dev->a();
    vki::destroy(a, cb);
}

} // namespace

// --- Pools and buffers ---

VKAPI_ATTR VkResult VKAPI_CALL vkCreateCommandPool(VkDevice device, const VkCommandPoolCreateInfo* ci,
                                                   const VkAllocationCallbacks* pAllocator, VkCommandPool* pPool) {
    auto* p = make<CommandPool>(pick(device, pAllocator));
    if (!p) return VK_ERROR_OUT_OF_HOST_MEMORY;
    p->flags = ci->flags;
    *pPool = handle<VkCommandPool>(p);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkDestroyCommandPool(VkDevice device, VkCommandPool pool, const VkAllocationCallbacks* pAllocator) {
    CommandPool* p = VKO(CommandPool, pool);
    if (!p) return;
    for (VkCommandBuffer cb : p->bufs) free_cb(cb);
    vki::destroy(pick(device, pAllocator), p);
}

VKAPI_ATTR VkResult VKAPI_CALL vkResetCommandPool(VkDevice, VkCommandPool pool, VkCommandPoolResetFlags flags) {
    for (VkCommandBuffer cb : VKO(CommandPool, pool)->bufs) {
        if (flags & VK_COMMAND_POOL_RESET_RELEASE_RESOURCES_BIT) cb->cmds.reset();
        else cb->cmds.clear();
        cb->recording = false;
    }
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkAllocateCommandBuffers(VkDevice device, const VkCommandBufferAllocateInfo* ai,
                                                        VkCommandBuffer* pBufs) {
    CommandPool* p = VKO(CommandPool, ai->commandPool);
    for (uint32_t i = 0; i < ai->commandBufferCount; ++i) {
        auto* cb = make<VkCommandBuffer_T>(device->a());
        if (!cb || !p->bufs.push(cb)) {
            if (cb) vki::destroy(device->a(), cb);
            vkFreeCommandBuffers(device, ai->commandPool, i, pBufs);
            for (uint32_t k = 0; k < ai->commandBufferCount; ++k) pBufs[k] = nullptr;
            return VK_ERROR_OUT_OF_HOST_MEMORY;
        }
        cb->dev = device, cb->pool = p, cb->level = ai->level;
        pBufs[i] = cb;
    }
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL vkFreeCommandBuffers(VkDevice, VkCommandPool pool, uint32_t n, const VkCommandBuffer* bufs) {
    CommandPool* p = VKO(CommandPool, pool);
    for (uint32_t i = 0; i < n; ++i) {
        if (!bufs[i]) continue;
        for (size_t k = 0; k < p->bufs.size(); ++k)
            if (p->bufs[k] == bufs[i]) {
                p->bufs[k] = p->bufs.back();
                p->bufs.pop();
                break;
            }
        free_cb(bufs[i]);
    }
}

VKAPI_ATTR VkResult VKAPI_CALL vkBeginCommandBuffer(VkCommandBuffer cb, const VkCommandBufferBeginInfo*) {
    cb->cmds.reset();
    cb->recording = true;
    return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkEndCommandBuffer(VkCommandBuffer cb) {
    cb->recording = false;
    return cb->cmds.failed() ? VK_ERROR_OUT_OF_HOST_MEMORY : VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL vkResetCommandBuffer(VkCommandBuffer cb, VkCommandBufferResetFlags flags) {
    if (flags & VK_COMMAND_BUFFER_RESET_RELEASE_RESOURCES_BIT) cb->cmds.reset();
    else cb->cmds.clear();
    cb->recording = false;
    return VK_SUCCESS;
}

// --- State ---

VKAPI_ATTR void VKAPI_CALL vkCmdBindPipeline(VkCommandBuffer cb, VkPipelineBindPoint bp, VkPipeline pipeline) {
    if (CBindPipeline* c = rec<CBindPipeline>(cb, Op::kBindPipeline))
        c->p = VKO(Pipeline, pipeline), c->compute = bp == VK_PIPELINE_BIND_POINT_COMPUTE;
}

VKAPI_ATTR void VKAPI_CALL vkCmdSetViewport(VkCommandBuffer cb, uint32_t first, uint32_t n, const VkViewport* vp) {
    for (uint32_t i = 0; i < n; ++i)
        if (CViewport* c = rec<CViewport>(cb, Op::kViewport)) c->vp = vp[i], c->index = first + i;
}

VKAPI_ATTR void VKAPI_CALL vkCmdSetScissor(VkCommandBuffer cb, uint32_t first, uint32_t n, const VkRect2D* sc) {
    for (uint32_t i = 0; i < n; ++i)
        if (CScissor* c = rec<CScissor>(cb, Op::kScissor)) c->sc = sc[i], c->index = first + i;
}

VKAPI_ATTR void VKAPI_CALL vkCmdSetLineWidth(VkCommandBuffer cb, float w) { float_cmd(cb, Op::kLineWidth, w); }

VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthBias(VkCommandBuffer cb, float constant, float clamp, float slope) {
    float_cmd(cb, Op::kDepthBias, constant, clamp, slope);
}

VKAPI_ATTR void VKAPI_CALL vkCmdSetBlendConstants(VkCommandBuffer cb, const float c[4]) {
    float_cmd(cb, Op::kBlendConstants, c[0], c[1], c[2], c[3]);
}

VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthBounds(VkCommandBuffer cb, float lo, float hi) { float_cmd(cb, Op::kDepthBounds, lo, hi); }

namespace {
void stencil_cmd(VkCommandBuffer cb, uint32_t which, VkStencilFaceFlags faces, uint32_t v) {
    if (CStencil* c = rec<CStencil>(cb, Op::kStencil)) c->which = which, c->faces = faces, c->value = v;
}
} // namespace

VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilCompareMask(VkCommandBuffer cb, VkStencilFaceFlags f, uint32_t v) { stencil_cmd(cb, 0, f, v); }
VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilWriteMask(VkCommandBuffer cb, VkStencilFaceFlags f, uint32_t v) { stencil_cmd(cb, 1, f, v); }
VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilReference(VkCommandBuffer cb, VkStencilFaceFlags f, uint32_t v) { stencil_cmd(cb, 2, f, v); }

VKAPI_ATTR void VKAPI_CALL vkCmdBindDescriptorSets(VkCommandBuffer cb, VkPipelineBindPoint bp, VkPipelineLayout layout,
                                                   uint32_t first, uint32_t count, const VkDescriptorSet* sets,
                                                   uint32_t ndyn, const uint32_t* dyn) {
    uint8_t* t;
    const size_t ps = (sizeof(DescriptorSet*) * count + 7u) & ~size_t{7};
    if (CBindSets* c = rec<CBindSets>(cb, Op::kBindSets, ps + 4u * ndyn, &t)) {
        c->layout = VKO(PipelineLayout, layout), c->first = first, c->count = count, c->ndyn = ndyn;
        c->compute = bp == VK_PIPELINE_BIND_POINT_COMPUTE;
        auto* s = reinterpret_cast<DescriptorSet**>(t);
        for (uint32_t i = 0; i < count; ++i) s[i] = VKO(DescriptorSet, sets[i]);
        if (ndyn) __builtin_memcpy(t + ps, dyn, 4u * ndyn);
    }
}

VKAPI_ATTR void VKAPI_CALL vkCmdBindIndexBuffer(VkCommandBuffer cb, VkBuffer buffer, VkDeviceSize off, VkIndexType type) {
    if (CBindIndex* c = rec<CBindIndex>(cb, Op::kBindIndex)) c->buf = VKO(Buffer, buffer), c->off = off, c->type = type;
}

VKAPI_ATTR void VKAPI_CALL vkCmdBindVertexBuffers(VkCommandBuffer cb, uint32_t first, uint32_t n, const VkBuffer* bufs,
                                                  const VkDeviceSize* offs) {
    uint8_t* t;
    if (CBindVertex* c = rec<CBindVertex>(cb, Op::kBindVertex, sizeof(CVb) * n, &t)) {
        c->first = first, c->count = n;
        auto* v = reinterpret_cast<CVb*>(t);
        for (uint32_t i = 0; i < n; ++i) v[i].buf = VKO(Buffer, bufs[i]), v[i].off = offs[i];
    }
}

VKAPI_ATTR void VKAPI_CALL vkCmdPushConstants(VkCommandBuffer cb, VkPipelineLayout, VkShaderStageFlags, uint32_t offset,
                                              uint32_t size, const void* data) {
    uint8_t* t;
    if (CPush* c = rec<CPush>(cb, Op::kPushConstants, size, &t)) {
        c->offset = offset, c->size = size;
        __builtin_memcpy(t, data, size);
    }
}

// --- Draws ---

VKAPI_ATTR void VKAPI_CALL vkCmdDraw(VkCommandBuffer cb, uint32_t vc, uint32_t ic, uint32_t fv, uint32_t fi) {
    if (CDraw* c = rec<CDraw>(cb, Op::kDraw)) c->count = vc, c->instances = ic, c->first = fv, c->first_instance = fi;
}

VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndexed(VkCommandBuffer cb, uint32_t ic, uint32_t inst, uint32_t first, int32_t vo, uint32_t fi) {
    if (CDraw* c = rec<CDraw>(cb, Op::kDrawIndexed))
        c->count = ic, c->instances = inst, c->first = first, c->vertex_offset = vo, c->first_instance = fi;
}

namespace {
void indirect(VkCommandBuffer cb, VkBuffer buf, VkDeviceSize off, uint32_t n, uint32_t stride, bool indexed) {
    if (CDrawIndirect* c = rec<CDrawIndirect>(cb, Op::kDrawIndirect))
        c->buf = VKO(Buffer, buf), c->off = off, c->count = n, c->stride = stride, c->indexed = indexed;
}
} // namespace

VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndirect(VkCommandBuffer cb, VkBuffer buf, VkDeviceSize off, uint32_t n, uint32_t stride) {
    indirect(cb, buf, off, n, stride, false);
}

VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndexedIndirect(VkCommandBuffer cb, VkBuffer buf, VkDeviceSize off, uint32_t n, uint32_t stride) {
    indirect(cb, buf, off, n, stride, true);
}

VKAPI_ATTR void VKAPI_CALL vkCmdDispatch(VkCommandBuffer cb, uint32_t x, uint32_t y, uint32_t z) {
    if (CDispatch* c = rec<CDispatch>(cb, Op::kDispatch)) c->x = x, c->y = y, c->z = z;
}

VKAPI_ATTR void VKAPI_CALL vkCmdDispatchIndirect(VkCommandBuffer cb, VkBuffer buffer, VkDeviceSize offset) {
    if (CDispatchIndirect* c = rec<CDispatchIndirect>(cb, Op::kDispatchIndirect)) c->buf = VKO(Buffer, buffer), c->off = offset;
}

// --- Transfers ---

VKAPI_ATTR void VKAPI_CALL vkCmdCopyBuffer(VkCommandBuffer cb, VkBuffer src, VkBuffer dst, uint32_t n, const VkBufferCopy* r) {
    rec_copy(cb, Op::kCopyBuffer, VKO(Buffer, src), VKO(Buffer, dst), n, r);
}

VKAPI_ATTR void VKAPI_CALL vkCmdCopyImage(VkCommandBuffer cb, VkImage src, VkImageLayout, VkImage dst, VkImageLayout, uint32_t n,
                                          const VkImageCopy* r) {
    rec_copy(cb, Op::kCopyImage, VKO(Image, src), VKO(Image, dst), n, r);
}

VKAPI_ATTR void VKAPI_CALL vkCmdBlitImage(VkCommandBuffer cb, VkImage src, VkImageLayout, VkImage dst, VkImageLayout, uint32_t n,
                                          const VkImageBlit* r, VkFilter filter) {
    rec_copy(cb, Op::kBlitImage, VKO(Image, src), VKO(Image, dst), n, r, filter);
}

VKAPI_ATTR void VKAPI_CALL vkCmdCopyBufferToImage(VkCommandBuffer cb, VkBuffer src, VkImage dst, VkImageLayout, uint32_t n,
                                                  const VkBufferImageCopy* r) {
    rec_copy(cb, Op::kBufferToImage, VKO(Buffer, src), VKO(Image, dst), n, r);
}

VKAPI_ATTR void VKAPI_CALL vkCmdCopyImageToBuffer(VkCommandBuffer cb, VkImage src, VkImageLayout, VkBuffer dst, uint32_t n,
                                                  const VkBufferImageCopy* r) {
    rec_copy(cb, Op::kImageToBuffer, VKO(Image, src), VKO(Buffer, dst), n, r);
}

VKAPI_ATTR void VKAPI_CALL vkCmdResolveImage(VkCommandBuffer cb, VkImage src, VkImageLayout, VkImage dst, VkImageLayout, uint32_t n,
                                             const VkImageResolve* r) {
    rec_copy(cb, Op::kResolveImage, VKO(Image, src), VKO(Image, dst), n, r);
}

VKAPI_ATTR void VKAPI_CALL vkCmdUpdateBuffer(VkCommandBuffer cb, VkBuffer dst, VkDeviceSize off, VkDeviceSize size, const void* data) {
    uint8_t* t;
    if (CUpdate* c = rec<CUpdate>(cb, Op::kUpdateBuffer, static_cast<size_t>(size), &t)) {
        c->dst = VKO(Buffer, dst), c->off = off, c->size = size;
        __builtin_memcpy(t, data, static_cast<size_t>(size));
    }
}

VKAPI_ATTR void VKAPI_CALL vkCmdFillBuffer(VkCommandBuffer cb, VkBuffer dst, VkDeviceSize off, VkDeviceSize size, uint32_t data) {
    if (CUpdate* c = rec<CUpdate>(cb, Op::kFillBuffer)) c->dst = VKO(Buffer, dst), c->off = off, c->size = size, c->data = data;
}

namespace {
void clear_image(VkCommandBuffer cb, Op op, VkImage image, const VkClearValue& v, uint32_t n, const VkImageSubresourceRange* r) {
    uint8_t* t;
    if (CClearImage* c = rec<CClearImage>(cb, op, sizeof(*r) * n, &t)) {
        c->img = VKO(Image, image), c->value = v, c->n = n;
        __builtin_memcpy(t, r, sizeof(*r) * n);
    }
}
} // namespace

VKAPI_ATTR void VKAPI_CALL vkCmdClearColorImage(VkCommandBuffer cb, VkImage image, VkImageLayout, const VkClearColorValue* color,
                                                uint32_t n, const VkImageSubresourceRange* r) {
    VkClearValue v{};
    v.color = *color;
    clear_image(cb, Op::kClearColorImage, image, v, n, r);
}

VKAPI_ATTR void VKAPI_CALL vkCmdClearDepthStencilImage(VkCommandBuffer cb, VkImage image, VkImageLayout,
                                                       const VkClearDepthStencilValue* ds, uint32_t n,
                                                       const VkImageSubresourceRange* r) {
    VkClearValue v{};
    v.depthStencil = *ds;
    clear_image(cb, Op::kClearDsImage, image, v, n, r);
}

VKAPI_ATTR void VKAPI_CALL vkCmdClearAttachments(VkCommandBuffer cb, uint32_t na, const VkClearAttachment* a, uint32_t nr,
                                                 const VkClearRect* r) {
    uint8_t* t;
    const size_t as = (sizeof(*a) * na + 7u) & ~size_t{7};
    if (CClearAtt* c = rec<CClearAtt>(cb, Op::kClearAttachments, as + sizeof(*r) * nr, &t)) {
        c->na = na, c->nr = nr;
        __builtin_memcpy(t, a, sizeof(*a) * na);
        __builtin_memcpy(t + as, r, sizeof(*r) * nr);
    }
}

// --- Synchronization: commands execute in recording order, so barriers and waits order nothing further ---

VKAPI_ATTR void VKAPI_CALL vkCmdSetEvent(VkCommandBuffer cb, VkEvent ev, VkPipelineStageFlags) {
    if (CEvent* c = rec<CEvent>(cb, Op::kEvent)) c->ev = VKO(Event, ev), c->set = true;
}

VKAPI_ATTR void VKAPI_CALL vkCmdResetEvent(VkCommandBuffer cb, VkEvent ev, VkPipelineStageFlags) {
    if (CEvent* c = rec<CEvent>(cb, Op::kEvent)) c->ev = VKO(Event, ev), c->set = false;
}

// Commands execute in order, so the barriers need nothing; the queue stops here until every event is set.
VKAPI_ATTR void VKAPI_CALL vkCmdWaitEvents(VkCommandBuffer cb, uint32_t n, const VkEvent* evs, VkPipelineStageFlags,
                                           VkPipelineStageFlags, uint32_t, const VkMemoryBarrier*, uint32_t,
                                           const VkBufferMemoryBarrier*, uint32_t, const VkImageMemoryBarrier*) {
    uint8_t* t = nullptr;
    if (CWaitEvents* c = rec<CWaitEvents>(cb, Op::kWaitEvents, sizeof(Event*) * n, &t)) {
        c->n = n;
        for (uint32_t i = 0; i < n; ++i) {
            Event* e = VKO(Event, evs[i]);
            __builtin_memcpy(t + i * sizeof(Event*), &e, sizeof(e));
        }
    }
}

VKAPI_ATTR void VKAPI_CALL vkCmdPipelineBarrier(VkCommandBuffer, VkPipelineStageFlags, VkPipelineStageFlags, VkDependencyFlags,
                                                uint32_t, const VkMemoryBarrier*, uint32_t, const VkBufferMemoryBarrier*,
                                                uint32_t, const VkImageMemoryBarrier*) {}

// --- Queries ---

namespace {
void query_cmd(VkCommandBuffer cb, Op op, VkQueryPool pool, uint32_t first, uint32_t count, VkQueryControlFlags flags = 0) {
    if (CQuery* c = rec<CQuery>(cb, op)) c->pool = VKO(QueryPool, pool), c->first = first, c->count = count, c->flags = flags;
}
} // namespace

VKAPI_ATTR void VKAPI_CALL vkCmdBeginQuery(VkCommandBuffer cb, VkQueryPool pool, uint32_t q, VkQueryControlFlags flags) {
    query_cmd(cb, Op::kBeginQuery, pool, q, 1, flags);
}

VKAPI_ATTR void VKAPI_CALL vkCmdEndQuery(VkCommandBuffer cb, VkQueryPool pool, uint32_t q) { query_cmd(cb, Op::kEndQuery, pool, q, 1); }

VKAPI_ATTR void VKAPI_CALL vkCmdResetQueryPool(VkCommandBuffer cb, VkQueryPool pool, uint32_t first, uint32_t count) {
    query_cmd(cb, Op::kResetQuery, pool, first, count);
}

VKAPI_ATTR void VKAPI_CALL vkCmdWriteTimestamp(VkCommandBuffer cb, VkPipelineStageFlagBits, VkQueryPool pool, uint32_t q) {
    query_cmd(cb, Op::kTimestamp, pool, q, 1);
}

VKAPI_ATTR void VKAPI_CALL vkCmdCopyQueryPoolResults(VkCommandBuffer cb, VkQueryPool pool, uint32_t first, uint32_t count,
                                                     VkBuffer dst, VkDeviceSize off, VkDeviceSize stride, VkQueryResultFlags flags) {
    if (CCopyQuery* c = rec<CCopyQuery>(cb, Op::kCopyQueryResults)) {
        c->pool = VKO(QueryPool, pool), c->first = first, c->count = count;
        c->dst = VKO(Buffer, dst), c->off = off, c->stride = stride, c->flags = flags;
    }
}

// --- Render passes and secondary command buffers ---

VKAPI_ATTR void VKAPI_CALL vkCmdBeginRenderPass(VkCommandBuffer cb, const VkRenderPassBeginInfo* bi, VkSubpassContents) {
    uint8_t* t;
    if (CBeginRp* c = rec<CBeginRp>(cb, Op::kBeginRenderPass, sizeof(VkClearValue) * bi->clearValueCount, &t)) {
        c->rp = VKO(RenderPass, bi->renderPass), c->fb = VKO(Framebuffer, bi->framebuffer);
        c->area = bi->renderArea, c->nclear = bi->clearValueCount;
        if (bi->clearValueCount) __builtin_memcpy(t, bi->pClearValues, sizeof(VkClearValue) * bi->clearValueCount);
    }
}

VKAPI_ATTR void VKAPI_CALL vkCmdNextSubpass(VkCommandBuffer cb, VkSubpassContents) { rec<CExecute>(cb, Op::kNextSubpass); }

VKAPI_ATTR void VKAPI_CALL vkCmdEndRenderPass(VkCommandBuffer cb) { rec<CExecute>(cb, Op::kEndRenderPass); }

VKAPI_ATTR void VKAPI_CALL vkCmdExecuteCommands(VkCommandBuffer cb, uint32_t n, const VkCommandBuffer* bufs) {
    uint8_t* t;
    if (CExecute* c = rec<CExecute>(cb, Op::kExecute, sizeof(VkCommandBuffer) * n, &t)) {
        c->n = n;
        __builtin_memcpy(t, bufs, sizeof(VkCommandBuffer) * n);
    }
}
