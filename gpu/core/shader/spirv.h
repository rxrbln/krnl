// SPIR-V (Vulkan 1.0 graphics shaders) to shader IR frontend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"

// Resource mapping convention (see SpirvResolver for overrides):
// - Push constants live in IR constant buffer 0, byte offset 0 = c[0][0].x.
// - Uniform and storage buffers: default IR cbuf binding = 1 + rank of the (set, binding, array element) among
//   the uniform and storage blocks the entry point reads, ranked together, sorted by set, then binding, then
//   element (at most 15 including the sizes cbuf below). Both are read through the constant buffer path with
//   their explicit Offset / ArrayStride / MatrixStride layout. Storage buffers are read-only unless
//   SpirvOptions::gfx_stores (vertexPipelineStoresAndAtomics / fragmentStoresAndAtomics): stores and atomics
//   fail the compile.
//   With SpirvOptions::gfx_storage_buffers, graphics stages read storage blocks as compute does (IR storage buffer
//   bindings in SpirvReflection::sbufs, below that count) instead, without the constant buffer size limit.
// - A storage block ending in a runtime array declares kMaxStorageBufferBytes (all of a bound constant buffer);
//   libvk binds min(range, kMaxStorageBufferBytes) bytes and the backend zero pads to the declared size, so
//   reads past the bound range return 0.
// - OpArrayLength: the shader reads the bound range size in bytes (u32, VK_WHOLE_SIZE resolved) of the storage
//   buffer from SpirvReflection::sizes_cbuf at byte offset UboBinding::size_offset; libvk fills that hidden
//   constant buffer. sizes_cbuf is the lowest IR cbuf binding 1..15 not assigned to a buffer.
// - Combined image samplers: default IR unit = rank of the (set, binding, element) among the combined image
//   samplers the entry point uses (same sort order). A dynamically indexed array uses one unit per element.
//   Uniform texel buffers (samplerBuffer: an OpTypeSampledImage of Dim Buffer) rank with them.
// - Separate images and samplers: every distinct (image element, sampler element) pair the shader samples
//   with, and every image element fetched or queried without a sampler, gets the next free unit after the
//   combined ones, in order of first use. Each unit is listed in SpirvReflection::textures; libvk binds the
//   image view of image_* together with the sampler state of sampler_* (nearest filtering when none).
//   Input attachments, storage images and storage texel buffers are such images without sampler.
// - TexBinding::kind tells libvk what to bind on a unit (all read with Txf / Txs at lod 0):
//   kInputAttachment: the attachment view as k2D or k2DMS, an array with SpirvOptions::layered_inputs, read at
//       ivec2(FragCoord.xy) + offset and the layer of the fragment;
//   kStorageImage: the image view; cube and cube array views are bound as k2DArray of their faces;
//   kTexelBuffer: a kBuffer texture holding the VkBufferView range (width = texel count, format of the view).
// - Compute shaders access storage buffers, storage images and storage texel buffers directly: storage buffers get
//   IR storage buffer bindings and storage images / texel buffers IR image units, each ranked from 0 by (set,
//   binding, element) of the ones used (SpirvReflection::sbufs / images). Size queries of storage images also
//   use a texture unit (kStorageImage). Workgroup variables are packed into IR shared memory without padding.
// - Numbering is per module and stage: libvk maps descriptors through the reflection of each stage.
// - Location based varyings and vertex attributes map to Sem::kGeneric with index = Location (+ slot for
//   matrices / arrays); fragment outputs map to Sem::kColor with index = Location, and Index 1 to Sem::kColor1.
namespace gpu::shader {

constexpr uint32_t kNoBinding = 0xffffffffu;

// VkSpecializationMapEntry equivalent; size must be 4 (or 1 for booleans).
struct SpecEntry {
    uint32_t id, offset, size;
};

// Largest constant buffer the backends bind (4096 vec4s).
constexpr uint32_t kMaxStorageBufferBytes = 65536;

enum class TexKind : uint8_t { kSampled, kInputAttachment, kStorageImage, kTexelBuffer };

struct TexBinding {
    uint8_t unit = 0;
    TexKind kind = TexKind::kSampled;
    TexTarget target = TexTarget::k2D;
    TexRet ret = TexRet::kFloat;
    bool combined = false; // image and sampler from one combined image sampler descriptor
    uint32_t image_set = 0, image_binding = 0, image_index = 0;
    uint32_t sampler_set = kNoBinding, sampler_binding = kNoBinding, sampler_index = 0; // separate samplers only
    uint32_t input_index = kNoBinding; // kInputAttachment: InputAttachmentIndex + array element
    uint32_t format = 0;               // SPIR-V ImageFormat of storage images / texel buffers (0 = Unknown)
    uint32_t samples_offset = kNoBinding; // OpImageQuerySamples: byte offset of the sample count in sizes_cbuf
};

struct UboBinding {
    uint32_t set = 0, binding = 0, index = 0; // index = element of an array of blocks
    uint16_t cbuf = 0;                         // IR constant buffer binding
    uint32_t size = 0;                         // bytes covered by the block layout (without a runtime array)
    bool storage = false;                      // storage buffer (read-only)
    bool runtime_array = false;                // ends in a runtime array: cbuf declares kMaxStorageBufferBytes
    uint32_t size_offset = kNoBinding;         // OpArrayLength: byte offset of the range size in sizes_cbuf
};

// Storage buffer of a compute shader, or of a graphics stage with SpirvOptions::gfx_storage_buffers (IR storage
// buffer `unit`).
struct SbufBinding {
    uint32_t set = 0, binding = 0, index = 0;
    uint8_t unit = 0;
    bool writes = false;               // stores or atomics
    uint32_t size_offset = kNoBinding; // OpArrayLength: byte offset of the range size in sizes_cbuf
};

// Compute shader storage image or storage texel buffer (IR image `unit`).
struct ImageBinding {
    uint32_t set = 0, binding = 0, index = 0;
    uint8_t unit = 0;
    TexTarget target = TexTarget::k2D; // cube (array) views are bound as k2DArray of their faces
    TexRet ret = TexRet::kFloat;
    bool buffer = false;               // storage texel buffer: a kBuffer view of the buffer range
    bool writes = false;
    uint32_t format = 0;               // SPIR-V ImageFormat (0 = Unknown)
    // OpImageQuerySize: byte offset of the view size (width, height, depth / layers / cubes, 0) in sizes_cbuf
    uint32_t size_offset = kNoBinding;
};

enum class BaseType : uint8_t { kFloat, kInt, kUint, kBool };

struct IoBinding {
    uint32_t location = kNoBinding; // kNoBinding for built-ins
    uint32_t builtin = kNoBinding;  // SPIR-V BuiltIn
    uint8_t component = 0, comps = 4;
    BaseType type = BaseType::kFloat;
    uint32_t reg = 0; // index into Module::inputs / Module::outputs
};

struct SpirvReflection {
    Stage stage = Stage::kVertex;
    Vec<IoBinding> inputs, outputs;
    Vec<UboBinding> ubos;
    Vec<TexBinding> textures;
    Vec<SbufBinding> sbufs;
    Vec<ImageBinding> images;
    uint32_t local_size[3] = {1, 1, 1}; // compute workgroup size
    uint32_t shared_bytes = 0;
    uint32_t push_constant_size = 0; // bytes used in cbuf 0
    uint16_t sizes_cbuf = 0;         // hidden cbuf of storage buffer range sizes, 0 when unused
    uint32_t clip_distances = 0;     // clip distance components written
    uint32_t cull_distances = 0;     // cull distance components written
    bool origin_upper_left = true, pixel_center_integer = false;
    bool early_fragment_tests = false, depth_replacing = false, uses_discard = false;
};

// Optional caller mapping; a callback returning < 0 fails the compile. It must not allocate (usr::Session).
struct SpirvResolver {
    void* ctx = nullptr;
    int (*ubo)(void* ctx, uint32_t set, uint32_t binding, uint32_t index) = nullptr; // -> cbuf 1..15, all buffers
    int (*texture)(void* ctx, const TexBinding& key) = nullptr;                      // -> unit 0..31
    int (*sbuf)(void* ctx, uint32_t set, uint32_t binding, uint32_t index) = nullptr; // compute -> 0..31
    int (*image)(void* ctx, const ImageBinding& key) = nullptr;                      // compute -> 0..31
};

// Execution modes the control and the evaluation shader may both declare, for either
struct SpirvTessModes {
    static constexpr uint8_t kDomain = 1, kVertices = 2;
    uint8_t set = 0; // which of the two modes without a default were declared
    Domain domain = Domain::kTriangles;
    Spacing spacing = Spacing::kEqual;
    bool ccw = true, point_mode = false; // ccw: VertexOrderCcw
    uint8_t patch_vertices = 0;
};

struct SpirvOptions {
    Stage stage = Stage::kVertex;
    const char* entry = "main"; // nullptr: first entry point of the stage
    const SpecEntry* spec = nullptr;
    uint32_t spec_count = 0;
    const void* spec_data = nullptr;
    size_t spec_size = 0;
    const SpirvResolver* resolver = nullptr;
    bool cube_arrays = true; // the device has cube map arrays (Vulkan imageCubeArray)
    bool tex_offsets = false; // the driver takes constant texel offsets in Inst::offset (else coordinate shifts)
    bool dual_source = false; // outputs with Index 1 at Location 0 (Vulkan dualSrcBlend)
    bool sample_shading = false; // SampleId, SamplePosition, SampleMask, Sample inputs and interpolateAt*()
    bool multi_viewport = false; // ViewportIndex of geometry and fragment shaders
    bool cull_distance = false;  // CullDistance (Sem::kCullDist)
    bool vertex_layer = false;   // Layer and ViewportIndex of vertex shaders (SPV_EXT_shader_viewport_index_layer)
    bool layered_inputs = false; // input attachments are arrays read at the layer of the fragment (geometry shaders)
    // Graphics stages read storage buffers as IR storage buffers 0..n-1 (read only, PipeCaps::max_gfx_storage_bufs);
    // 0: through constant buffers
    uint8_t gfx_storage_buffers = 0;
    // Graphics stages address storage images as IR images 0..n-1 (PipeCaps::max_gfx_images) as compute does;
    // 0: read through texture units
    uint8_t gfx_images = 0;
    bool gfx_stores = false; // graphics stages store to and take atomics on storage buffers and images
    SpirvTessModes tess;          // modes of the other tessellation stage (spirv_tess_modes)
    bool tess_upper_left = false; // the origin of the domain is its upper left corner (Vulkan default)
};

struct SpirvError {
    const char* msg = nullptr;
    uint32_t word = 0;   // word offset of the offending instruction
    uint32_t opcode = 0; // its opcode, or a detail value
    bool no_memory = false; // not the fault of the module
};

// Translates one entry point. Input is untrusted: malformed modules fail with an error, never crash. out and refl are
// empty after a failure. Runs in a heap session: code in spirv/ does not have to check allocations.
bool spirv_to_ir(const uint32_t* words, size_t count, const SpirvOptions& opt, Module& out,
                 SpirvReflection* refl = nullptr, SpirvError* err = nullptr);

// Adds the tessellation modes an entry point of a control or evaluation shader declares; false: no such entry point
bool spirv_tess_modes(const uint32_t* words, size_t count, const char* entry, Stage stage, SpirvTessModes& out);

} // namespace gpu::shader
