// Generic Vulkan 1.0 Compute post-processing upscaling filter backend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/filter.h"
#include <vulkan/vulkan.h>

#include <cstring>

namespace media {

// Generic, reusable Vulkan 1.0 compute post-processing filter (works on krnl's libvk and standard Vulkan 1.0+).
// Descriptor Set 0 contract:
//   binding 0: VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER (u_src)
//   binding 1: VK_DESCRIPTOR_TYPE_STORAGE_IMAGE          (u_dst, writeonly rgba8)
// Push Constants (96 bytes, VK_SHADER_STAGE_COMPUTE_BIT):
//   media::FilterParams (u_src_size, u_dst_size, u_src_rect, u_params, u_dst_clip, u_clip_size)
class VkVideoFilter {
public:
    VkVideoFilter() = default;
    VkVideoFilter(const VkVideoFilter&) = delete;
    VkVideoFilter& operator=(const VkVideoFilter&) = delete;
    ~VkVideoFilter() { destroy(); }

    void destroy() {
        if (!device_) return;
        if (pipeline_) { vkDestroyPipeline(device_, pipeline_, nullptr); pipeline_ = VK_NULL_HANDLE; }
        if (pipe_layout_) { vkDestroyPipelineLayout(device_, pipe_layout_, nullptr); pipe_layout_ = VK_NULL_HANDLE; }
        if (desc_layout_) { vkDestroyDescriptorSetLayout(device_, desc_layout_, nullptr); desc_layout_ = VK_NULL_HANDLE; }
        if (shader_) { vkDestroyShaderModule(device_, shader_, nullptr); shader_ = VK_NULL_HANDLE; }
        if (sampler_) { vkDestroySampler(device_, sampler_, nullptr); sampler_ = VK_NULL_HANDLE; }
        device_ = VK_NULL_HANDLE;
    }

    bool init(VkDevice device, const FilterSpec& spec, const char* entry_point = "main") {
        destroy();
        if (!device || spec.kind != FilterKind::CustomSpirv || spec.spirv_words.empty()) return false;
        device_ = device;
        spec_ = spec;

        VkShaderModuleCreateInfo sm_ci{};
        sm_ci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
        sm_ci.codeSize = spec.spirv_words.size() * sizeof(uint32_t);
        sm_ci.pCode = spec.spirv_words.data();
        if (vkCreateShaderModule(device_, &sm_ci, nullptr, &shader_) != VK_SUCCESS) {
            destroy();
            return false;
        }

        VkDescriptorSetLayoutBinding bindings[2]{};
        bindings[0].binding = 0;
        bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        bindings[0].descriptorCount = 1;
        bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

        bindings[1].binding = 1;
        bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        bindings[1].descriptorCount = 1;
        bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

        VkDescriptorSetLayoutCreateInfo dsl_ci{};
        dsl_ci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dsl_ci.bindingCount = 2;
        dsl_ci.pBindings = bindings;
        if (vkCreateDescriptorSetLayout(device_, &dsl_ci, nullptr, &desc_layout_) != VK_SUCCESS) {
            destroy();
            return false;
        }

        VkPushConstantRange pc{};
        pc.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        pc.offset = 0;
        pc.size = static_cast<uint32_t>(sizeof(FilterParams));

        VkPipelineLayoutCreateInfo pl_ci{};
        pl_ci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        pl_ci.setLayoutCount = 1;
        pl_ci.pSetLayouts = &desc_layout_;
        pl_ci.pushConstantRangeCount = 1;
        pl_ci.pPushConstantRanges = &pc;
        if (vkCreatePipelineLayout(device_, &pl_ci, nullptr, &pipe_layout_) != VK_SUCCESS) {
            destroy();
            return false;
        }

        VkComputePipelineCreateInfo cp_ci{};
        cp_ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
        cp_ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        cp_ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        cp_ci.stage.module = shader_;
        cp_ci.stage.pName = entry_point;
        cp_ci.layout = pipe_layout_;
        if (vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &cp_ci, nullptr, &pipeline_) != VK_SUCCESS) {
            destroy();
            return false;
        }

        VkSamplerCreateInfo samp_ci{};
        samp_ci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
        samp_ci.magFilter = spec.linear_src ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;
        samp_ci.minFilter = spec.linear_src ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;
        samp_ci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        samp_ci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        samp_ci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        samp_ci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        if (vkCreateSampler(device_, &samp_ci, nullptr, &sampler_) != VK_SUCCESS) {
            destroy();
            return false;
        }
        return true;
    }

    bool ready() const { return pipeline_ != VK_NULL_HANDLE; }
    VkDescriptorSetLayout descriptor_set_layout() const { return desc_layout_; }
    VkPipelineLayout pipeline_layout() const { return pipe_layout_; }
    VkPipeline pipeline() const { return pipeline_; }
    VkSampler sampler() const { return sampler_; }

    void update_descriptor_set(VkDescriptorSet set, VkImageView src_view, VkImageView dst_view,
                               VkImageLayout src_layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                               VkImageLayout dst_layout = VK_IMAGE_LAYOUT_GENERAL) const {
        if (!device_ || !set) return;
        VkDescriptorImageInfo src_info{sampler_, src_view, src_layout};
        VkDescriptorImageInfo dst_info{VK_NULL_HANDLE, dst_view, dst_layout};
        VkWriteDescriptorSet writes[2]{};
        writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[0].dstSet = set;
        writes[0].dstBinding = 0;
        writes[0].descriptorCount = 1;
        writes[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[0].pImageInfo = &src_info;

        writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[1].dstSet = set;
        writes[1].dstBinding = 1;
        writes[1].descriptorCount = 1;
        writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        writes[1].pImageInfo = &dst_info;
        vkUpdateDescriptorSets(device_, 2, writes, 0, nullptr);
    }

    void record_dispatch(VkCommandBuffer cmd, VkDescriptorSet set,
                         uint32_t src_w, uint32_t src_h,
                         uint32_t dst_w, uint32_t dst_h,
                         uint32_t dst_x = 0, uint32_t dst_y = 0,
                         uint32_t frame_index = 0,
                         uint32_t local_x = 8, uint32_t local_y = 8) const {
        if (!ready() || !cmd || !src_w || !src_h || !dst_w || !dst_h) return;
        FilterParams fp = make_filter_params(spec_, src_w, src_h, dst_w, dst_h,
                                             dst_x, dst_y, dst_w, dst_h, dst_x, dst_y);
        if (!spec_.has_params) fp.p3 = static_cast<float>(frame_index);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipe_layout_, 0, 1, &set, 0, nullptr);
        vkCmdPushConstants(cmd, pipe_layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                           static_cast<uint32_t>(sizeof(FilterParams)), &fp);
        vkCmdDispatch(cmd, (dst_w + local_x - 1u) / local_x, (dst_h + local_y - 1u) / local_y, 1u);
    }

private:
    FilterSpec            spec_{};
    VkDevice              device_ = VK_NULL_HANDLE;
    VkShaderModule        shader_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout desc_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout      pipe_layout_ = VK_NULL_HANDLE;
    VkPipeline            pipeline_ = VK_NULL_HANDLE;
    VkSampler             sampler_ = VK_NULL_HANDLE;
};

} // namespace media
