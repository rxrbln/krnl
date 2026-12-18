# One 3D interface

Status: the steps at the end say what is done.

All 3D goes through the pipe commands (`GpuCmdOp::kPipe*`, 0x0200 and up). The triangle commands of the first drivers
(`k3d*`, `kTexUpload*`, `kTexCopy`, `kTexGenMips`, 0x0100 to 0x0115) and their hooks in `fb_drv.h` go away.

```
libGL, Vulkan --> pipe commands --> gpu-srv --> cards with shaders:    driver
                                            --> fixed-function cards:  shared T&L layer --> driver: triangles
                                            --> no 3D hardware:        software pipe
```

## What the cards offer

`PipeCaps::level` is `PipeLevel::kFixed` for a card without shaders. libGL then offers the GL 1.x version and the
extensions whose features the card reports, and no GLSL. The caps have masks for it: texture environment modes, blend
factors and equations, stencil operations, wrap modes and `kPipeFixed*` flags; formats are in `DrmOp::kFormatCaps`.
A client gets this level only when it asks with `kPipeCapsFixed` in `DrmOp::kPipeCaps`. For all others such a card has
`PipeLevel::kNone`, and gpu-srv refuses their pipe commands.

**Rule: a fixed-function card offers what its hardware does, and nothing else.** No GLSL, no ARB programs, no Vulkan device
(`vkEnumeratePhysicalDevices` finds none), and no higher GL version or extension that the CPU would have to draw. A driver
reports only modes its hardware has, and libGL gets the version and the extensions from these caps. The software pipe is for
displays without a 3D engine.

What the hardware lacks is not drawn by a software rasterizer. The CPU only does the small things programs rely on:
vertex work, texture format conversion, mipmap reduction. A mode outside the caps uses the closest one of the hardware
and is logged once, with its name.

### OpenGL 4 extensions

libGL offers an extension when the caps have what it needs, and nothing has to be added to libGL for a card:

| Extension | Needs from the driver |
|---|---|
| ARB_texture_view, ARB_copy_image, ARB_clear_texture | views of textures as other formats of the same size; `kFormatCaps` of these formats: the unsigned integer format of each size renders, and has samples if any colour format of that size has |
| ARB_sample_shading | `kPipeFeat2SampleShading`, multisampling |
| ARB_viewport_array, ARB_fragment_layer_viewport | `kPipeFeat2MultiViewport`, geometry shaders |
| AMD_vertex_shader_layer | `kPipeFeat2VertexLayer`, geometry shaders; AMD_vertex_shader_viewport_index also `kPipeFeat2MultiViewport` |
| ARB_cull_distance | `kPipeFeat2CullDistance`, integers in shaders |
| ARB_compressed_texture_pixel_storage | nothing |
| ARB_clip_control | nothing: every backend has `kPipeRsClipHalfZ`, the origin turns the viewport and the front face in libGL |
| KHR_robustness, ARB_robustness | `DrmOp::kResetStatus`; robust buffer access is what gpu-srv does for every context |
| KHR_debug, ARB_debug_output | nothing: libGL reports its errors with the command that raised them, `glContextDebug()` asks for a debug context |
| ARB_stencil_texturing, ARB_texture_stencil8 (stored with unused depth) | `kFmtCapTexture` of `kS8Uint`, integers in shaders |
| ARB_framebuffer_object, depth and stencil attachments from two images | `kPipeFeat2StencilTarget`, else `GL_FRAMEBUFFER_UNSUPPORTED`; only level 0, images of the same size and layer, not layered |
| ARB_framebuffer_no_attachments | `kPipeFeat2EmptySamples` |
| ARB_texture_compression_bptc | `kPipeFeat2TexBptc`, two- and three-dimensional images |
| ARB_ES3_compatibility | OpenGL 3.3; without `kPipeFeat2TexEtc2` libGL decodes ETC2 and EAC textures when they are loaded |
| ARB_ES3_1_compatibility | the former, compute shaders, atomic counters, ARB_gpu_shader5, storage buffers of 128 MiB, `kPipeFeat2HelperInput`, `kPipeFeat2FloatExchange` |
| ARB_shader_draw_parameters | instancing, buffer textures |
| ARB_shader_storage_buffer_object | `kPipeFeat2FragmentStores`, `max_gfx_storage_bufs` of 16, `max_storage_range` of 16 MiB |
| ARB_shader_atomic_counters, ARB_shader_atomic_counter_ops | the same: counters are storage buffers 8 to 15 |
| ARB_shader_image_load_store, ARB_shader_image_size | the same, `max_gfx_images` of 8, buffer textures, texture formats of every image format |
| ARB_tessellation_shader | `kPipeFeat2Tessellation`, geometry shaders; blocks, counters and images in both stages with `kPipeFeat2VertexStores` |
| ARB_gpu_shader5 | `max_vertex_streams` of 4, stream output, `kPipeFeat2SampleShading`, `max_gather_comps` of 4; the IR's `kInterp*` operations |
| ARB_shader_subroutine | geometry shaders (GLSL 1.50), nothing else |
| ARB_conditional_render_inverted | occlusion queries: libGL decides from the result |
| ARB_map_buffer_alignment | nothing: buffer contents start at a multiple of 64 bytes |
| KHR_context_flush_control | nothing: there is one context, whose end submits its commands |
| KHR_no_error | nothing: `glContextNoError()` asks for such a context, whose `glGetError` reports only a lack of memory |
| ARB_shader_precision | `kPipeFeat2ShaderPrecision` |
| ARB_derivative_control | `kPipeFeat2FineDerivatives` |
| ARB_shader_texture_image_samples | multisampled textures in shaders |
| ARB_shader_group_vote | integers in shaders; groups of more than one invocation with `kPipeFeat2GroupVote` |
| ARB_texture_barrier, NV_texture_barrier | `kPipeFeat2TargetReads` |
| ARB_pipeline_statistics_query | OpenGL 3.0, `kPipeFeat2PipelineStats` |
| ARB_indirect_parameters | instancing: libGL reads the number of draws from the buffer |
| ARB_transform_feedback_overflow_query | stream output; with geometry shaders the two primitive queries of each stream |
| ARB_compute_shader | the same as for images, `kPipeFeatCompute`, 1024 invocations, 32 KiB of shared memory, more than 8 storage buffers, 8 images |

Subroutines never reach a driver. The GLSL compiler makes a function of each subroutine type that compares the index in
the uniform with those of the functions of the type and calls the one selected. A type with one function has no comparison.
The indices are words of the stage's constant buffer, outside the application's uniforms (`Program::sub_uniforms`). The
selection belongs to the program in use and goes back to the first function that fits when the program of the stage
changes. With `layout(index)` some indices may stay unused; `GL_ACTIVE_SUBROUTINES` is then the highest index plus one, so
that every valid index is below it.

`kPipeFeat2ShaderPrecision` promises the error limits of ARB_shader_precision: 2.5 ulp for a division, 2 for an inverse
square root, 3 for a square root, exponent and logarithm, 16 for a power. The software pipe has it: at most 1.5 ulp for
the inverse square root and half an ulp for the others, measured against extended precision. No hardware driver has the
bit. They build a power as `exp2(y * log2(x))` from single precision steps, where half an ulp of a product near 100 is
already an error of 22 to 44 ulp in the result.

`kPipeFeat2FineDerivatives` says that `kDdx` takes the difference within the pixel's own row of the 2x2 quad and `kDdy`
within its own column. The coarse functions may return the same, so the three kinds of derivatives are one operation. The
driver for virtio-gpu lacks the bit: the host decides there.

`kPipeFeat2GroupVote` is for `Op::kVoteAny`: whether the operand is not 0 in this or another invocation that runs together
with it and executes the instruction. The compiler makes all three functions of ARB_shader_group_vote of it. The extension
leaves the groups to the implementation, so without the bit each invocation is a group of its own and returns its own
value. The software pipe and the Intel drivers have the bit.

`textureSamples()` and `imageSamples()` read words that libGL writes into the constants before each draw, like the sizes of
images. Multisampled images cannot be accessed (`GL_MAX_IMAGE_SAMPLES` is 0), but their samples can be asked for.

Colour formats without `kFmtCapMultisample` have multisampled textures and renderbuffers with one sample. Images with one
sample can be bound as `k2D` or `k2DArray` and as `k2DMS` or `k2DMSArray`; those with more only as the latter.

`kPipeFeat2TargetReads` allows a texture that is also a target of the draw. The draw sees what earlier draws wrote to it,
without a command in between. `glTextureBarrier` only ends libGL's own batch of immediate geometry.

An overflow of transform feedback is the difference between the primitives a stream made and those it recorded while
recording was on. libGL knows both numbers for plain draws. With geometry and tessellation shaders it has the driver count
them (`kPrimsGenerated`, `kPrimsWritten`), with one query of each kind per stream for all GL queries together.

The GLSL compiler knows `#version` up to 460, with the features of these versions that exist as extensions. libGL accepts
those up to the version it reports.

It also takes `#version 300 es` and `310 es` up to `Options::max_es`. `Shader::es3` then holds the version, and the shader
is based on the desktop version with the same features (3.30 or 4.30), so later stages need no distinction. The front end
applies the rules of GLSL ES: default precisions, no implicit conversions, its reserved words, functions, variables and
constants, its limits on inputs, outputs, arrays and layout qualifiers. Comments before `#version` only give a warning,
because applications and piglit have them. Two rules are not checked: an expression without any precision (S0033), and a
function that can end without a return value. Shaders link with those of the same ES version; uniforms need the same
precision in all stages.

`kPipeFeat2TexEtc2` has the driver sample the ten ETC2 and EAC formats, of which only the two-dimensional targets, their
arrays and cube maps take images. Otherwise libGL keeps the blocks for `glGetCompressedTexImage()` and gives the driver
decoded texels, RGBA8 or half floats for the 11 bits of EAC. `gpu/core/util/etc2.h` is the codec of both cases and of the
software pipe. The base format of the punchthrough formats is RGBA: the table of the specification says RGB, with which
the alpha bit could never be seen.

`kPipeFeat2HelperInput` is for `Sem::kHelper`: an invocation that only runs for the derivatives of its neighbours
(`gl_HelperInvocation`). `kPipeFeat2FloatExchange` lets `kAtomImg` exchange texels of a `kR32Float` image
(`imageAtomicExchange()`). The software pipe and the Intel drivers have both bits.

The eleven targets of ARB_pipeline_statistics_query are the query types from `kIaVertices` on. Targets of geometry,
tessellation and compute shaders are errors in contexts without these stages. Internal passes of libGL (bit planes of
stencil images, the capture pass of polygons, the vertex of `glRasterPos`) pause the queries. Quads and polygons count as
the triangles they are drawn with, which the extension leaves undefined.

`kPipeFeat2Doubles` gives an application doubles: ARB_gpu_shader_fp64 and ARB_vertex_attrib_64bit in libGL, `shaderFloat64`
in libvk. The software pipe and amd-gcn have it, and `kPipeFeat2DoubleFma` with it; intel-xe has the
first only. A driver needs no format and no command for them:

- Shaders read uniforms, blocks and storage buffers low word first. Uniforms and attributes are set that way on every CPU.
  Doubles that an application on a big-endian CPU writes into a buffer itself have the other order; that is not handled yet.
- Attributes are fetched as 32-bit integers of two or four words. A dvec3 or dvec4 needs a second fetch 16 bytes further;
  libGL gives it an attribute of its own in the command, and an array of it the same buffer, stride and divisor.
- Varyings are flat into fragment shaders. A dvec3 or dvec4 takes two locations there, but one as a vertex attribute in GL.

In the IR:

- A double is two 32-bit components of a register, low word first: `xy` is double 0, `zw` double 1. A dvec3 or dvec4 takes
  two registers. Plain moves, selects, loads, stores, constants, inputs and outputs carry the words, so there are no
  operations to pack or unpack a double.
- The operations of class `kD` work on whole doubles. Bits 0 and 1 of their write mask are doubles 0 and 1, and the first two
  swizzle entries pick double 0 or 1 of the source; `validate()` refuses anything else. A comparison or a conversion to 32 bits
  writes component k for double k, a conversion from 32 bits reads component k. `neg` and `abs` apply to sources that
  are doubles, `sat` to results that are doubles. `double_words()` and `double_swizzle()` give the components behind them.
- Section 4.7.1 of GLSL 4.60 and the precision tables of Vulkan ask of doubles no more than of floats, let denormals become
  0 and leave the rounding mode open within one ulp. The IR rounds to nearest even and wants division and roots within 2.5 ulp
  of a double. The comment at `is_double()` in `ir.h` lists what is open.
- `kDMad` may round after the multiplication or not, `kDFma` rounds once and has its own bit, `kPipeFeat2DoubleFma`. GLSL
  `fma()` takes either. The server refuses modules with operations the driver does not report.

`lower_doubles()` (`gpu/core/shader/doubles.cc`) is a pass for backends: it leaves the operations that the hardware has and
replaces the others. With native addition and multiplication, division and roots are Newton steps from a single
precision start value on the mantissas alone: one and a correction for the quotient, two for the others. Without them
everything is 32-bit code. That is large. These are the instructions of one operation on a register, thus on two doubles; a
scalar backend needs about twice as many:

| Operation | Integers | Add, mul, mad, compare, convert native |
|---|---|---|
| add; mul; mad; fma | 118; 133; 252; 297 | native; native; native; 297 |
| div; rcp | 140; 121, with a loop of 5 rounds | 45; 31 |
| sqrt; rsq | 118; 237, with loops of 4 and 5 rounds | 28; 27 |
| floor; ceil; trunc; round; fract | 34; 35; 21; 45; 158 | 14; 17; 14; 11; 20 |
| min, max; sign | 23; 8 | 3; 8 |
| compare: less, equal | 33; 16 | native |
| float, int, uint to double | 14; 20; 17 | native |
| double to float, int, uint | 22; 17; 16 | native |

`in_turn` puts the large ones in a loop over both doubles: for a scalar backend 150 instead of 236 instructions for an
addition, 165 instead of 266 for a multiplication, 291 instead of 506 for `kDMad`, but 11 to 20 percent more are executed.
The multiplications in it have factors of 14 bits.

The Newton steps need start values from `kRcp`, `kRsq` and `kSqrt` with a relative error of at most 2^-14. The results stay
within 1.7 ulp then. For the quotient: the error e of the start value is at most 2^-14 + 2^-24 with the rounding of the
divisor to a float. One step leaves e^2 < 2^-27.9 in the reciprocal and as much in the first quotient. The correction
q + (n - d q) v multiplies both: 2^-55.9, or 0.14 ulp, next to the rounding. With 2^-13 the quotient is
3.5 ulp off, the reciprocal 3 and the roots 8. Each backend with native addition and multiplication has to check its functions
against this.

A backend states a smaller error as `start_error`. From 2^-22 on one step is enough for the others, too, and the results stay
within 1.5 ulp. The start value has an error e below 2^-21.6 with the rounding of the operand:

- Reciprocal, 30 instead of 31 instructions: v + v (r + r^2) with r = 1 - d v leaves e^3 < 2^-64.
- Square root, 27 instead of 28: h, half the inverse root, keeps the error e. After a step the root has 1.5 e^2, and the
  correction g + (n - g^2) h leaves the product of both, below 2^-64.
- Inverse square root, 24 instead of 27: v + v r (1/2 + 3/8 r) with r = 1 - n v^2 leaves 5/16 r^3, 2.5 e^3 < 2^-63.

Denormal 32-bit floats may be kept or flushed to zero, GLSL and SPIR-V allow both and the IR does not choose. Sandy Bridge,
Haswell and DG1 as we set it up flush them, the software pipe keeps them. No pass may depend on either. piglit's
`fs-underflow-fma-compare-zero` expects the flush and fails on the software pipe; that is no fault of it. So
does `fs-underflow-pow-compare-zero` of GLSL 4.10, where the rounded result is the smallest denormal.

Three IR operations are defined loosely, as GLSL and SPIR-V allow, so that backends need no extra instructions. `Fract`
is x - floor(x) as computed and may give 1.0 for tiny negative x; ARB `FRC` is [0, 1) and arb.cc clamps it itself. `F2I`
and `F2U` saturate; NaN gives one unspecified value for each execution, so that all uses of the result see the same one
(a bounds check and the access it guards agree). `Pow` is undefined for x < 0 and for x = 0 with y <= 0; for finite
x > 0, pow(x, 0) = 1 comes from exp2(y * log2 x). Constant folding and the interpreter keep their exact results; tests
that compare a backend with the interpreter leave these inputs out.

Shader writes follow these rules:

- `kPipeFeat2FragmentStores` lets fragment shaders write storage buffers and images, `kPipeFeat2VertexStores` vertex,
  control, evaluation and geometry shaders; without the second bit libGL offers no blocks, counters and images there. A stage
  without its bit may still read. Discarded pixels, pixels outside the primitive and lanes that only serve derivatives never write.
- `Module::early_depth` puts the depth and stencil tests before the shader (`early_fragment_tests`), whose depth output then
  has no effect. Without it a shader that writes runs before the tests, for every pixel that the rasterizer covers, also when
  the draw has no target or all colour writes are off.
- Each command sees what the commands before it wrote. There is no barrier command: glMemoryBarrier only checks its
  arguments, and drivers keep commands apart that use the same memory.
- `kPipeSetImage` binds a level with a range of layers for a stage, 0 to 5. Of a 3D texture it binds all slices when the
  shader declares a 3D image, otherwise the one slice `first_layer`.
- Images need the linear layout. Loads outside the image and from empty slots give 0, where the alpha of formats without
  one may be 1; stores and atomics there do nothing.

`glGetInternalformativ` answers from `kFormatCaps` of the format that the texture is stored in, so a missing bit there
makes framebuffers with the format incomplete. Vulkan's format properties follow the same bits. Without
`kFmtCapTexture` for `kS8Uint`, formats with depth and stencil have no `VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT`, because
views may select either aspect; D16, X8_D24 and D32 stay sampled.

Buffer objects exist twice, in the program and on the GPU. libGL keeps the ranges that changed (`gpu/gl/gl_spans.h`) and
sends them with the next command that reads the buffer. Persistent maps (ARB_buffer_storage) are memory of the program.
libGL compares it with the last state before each draw and sends what changed. Writes of the GPU are visible after a
fence or glFinish.

### Versions

libGL reports the highest version whose features and limits the device has, up to 4.6. Both lists stand in
`gpu/gl/gl_ext.cc`: `kParts` names the extensions that each specification lists as new, with the conditions of the
extension table, and `kLimits` the least values of its tables of limits, which are read through
`glGetIntegerv`. `GL_VERSION`, the numbers, the list of GLSL versions, the `#version` that compiles and the choice of a
context all follow from it.

intel-xe reaches 4.6. 4.5 is the version of Haswell (intel-gen6), whose driver has no pipeline statistics, and of the software
pipe, which does not filter anisotropically. The others stay at 3.3 until they have all that 4.0 asks for, doubles among it.
One limit of 3.2 counts from 4.0 on only: the G80 has fewer than 128 components of fragment inputs and
everything else of 3.3.

`glContextAttribs()` and GLUT ask for a version by the rules of GLX_ARB_create_context:

| Asked for | Context |
|---|---|
| nothing, or up to 3.0 | the highest version, compatibility profile |
| 3.1 | 3.1 |
| 3.2 and later | the highest version in the profile asked for: no version since 3.2 removed a feature |
| a version that does not exist or is above the highest | none |

A context of 3.1 still compiles shaders of later versions, as far as the device has them.

ARB_shader_precision belongs to 4.1, but the version does not wait for its bit. GLSL 4.60 replaced its limits with those of
section 4.7.1, which are those of Vulkan for single precision:

| Function | GLSL 4.60 | ARB_shader_precision | Software pipe | DG1, limits of its manual |
|---|---|---|---|---|
| a + b, a - b, a * b | correctly rounded | the same | the same | the same |
| a / b, 1 / b | 2.5 ulp for b in [2^-126, 2^126] | 2.5 ulp | 0.5 ulp | `INV` 1 ulp, then a multiplication |
| fma() | as a * b + c | - | 0.5 ulp | 0.5 ulp |
| inversesqrt() | 2 ulp | 2 ulp | 1.5 ulp | 3 ulp |
| sqrt() | as 1 / inversesqrt() | 3 ulp | 0.5 ulp | 1 ulp |
| exp(), exp2() | 3 + 2 * abs(x) ulp | 3 ulp | 0.5 ulp | 3 ulp |
| log(), log2() | 3 ulp, 2^-21 absolute in [0.5, 2] | 3 ulp | 0.5 ulp | 2^-21 relative (4 to 8 ulp), absolute in [0.5, 2] |
| pow() | as exp2(y * log2(x)) | 16 ulp | 0.5 ulp | from the two |

So the manual of DG1 promises less than the table for `inversesqrt` and for `log2` outside [0.5, 2]. That is a bound:
a DG1 measured with `glsuite --precision` stays within the table (docs/intel-xe.md). The manuals at hand give no limits for the functions of NVIDIA.

### SPIR-V modules in OpenGL

`glSpecializeShader()` translates a module with the front end of libvk (`gpu/core/shader/spirv/`) into the IR. The option
`opengl` selects the conventions of appendix C of OpenGL 4.6, which the module does not tell: the window origin below, the
depth range, `VertexId` and `InstanceId`, atomic counters, no push constants and descriptor sets.

`gpu/core/shader/glsl/spirv.cc` describes the result to the GLSL linker as a shader with symbols instead of a syntax tree.
Their names come from locations, bindings and offsets ("uniform 4", "binding 2"), so stages match as in GLSL; after linking
the names are empty, which section 7.3.1 allows. Packing, limits, program binaries, pipelines and queries have no second path.

- Only what the entry point uses is active.
- Not taken: separate images and samplers, one sampler used with and without a depth comparison, captured members in
  arrays of structures, and several shaders of one stage with a module among them.
- Blocks of two stages that differ at the same binding are two blocks, as optimizers remove members.

### Tessellation

`kPipeFeat2Tessellation` adds control and evaluation shaders, stages 4 and 5 in commands that name a stage.

- `kPipeBindShaders` has optional ids for both. With an evaluation shader all draws are `PipePrim::kPatches`, and no others
  take it. `kPipeSetTessellation` sets the vertices of an input patch and the default levels.
- The control shader is optional for clients, not for drivers: gpu-srv makes one that passes the vertices and has the default
  levels as its constants (`shader::passthrough_control`). `State::tcs` and `State::tes` are both set or both null.
- **Control shader:** one invocation per output vertex, `Module::patch_vertices` of them. It writes the outputs of its own vertex
  and those of the patch: `Sem::kPatch` n, `kTessOuter`, `kTessInner`. `Op::kBarrier` waits for the other invocations of the
  patch, after it their outputs can be read.
- **Evaluation shader:** `Module::domain`, `spacing`, `ccw` (with v up, as OpenGL has it) and `point_mode`. `kTessCoord` is the
  place in the domain. Vertices of the patch are read like those of a geometry shader's primitive. Outputs are those
  of a vertex shader.
- `kPrimitiveId` counts patches, in later stages too.
- Caps: `max_patch_vertices`, `max_tess_level`, `max_tess_vec4s`, `max_patch_vec4s`, `max_tess_total_vec4s`.

The software pipe has all of it. Its tessellator (`gpu/core/util/sw_tess.h`) follows the rules of Vulkan; where these leave the
choice, it makes the triangles of D3D11 hardware, as Mesa's software tessellator does. Of the drivers only intel-xe has it.

libvk reports `tessellationShader` and `tessellationShader` together with `geometryShader`; point size in both stages is
`shaderTessellationAndGeometryPointSize`. The origin of the domain is the upper left corner: libvk is Vulkan 1.0 without
VK_KHR_maintenance2, which has the choice.

libGL makes whole patches of indexed draws with primitive restart itself, so drivers see no restart index with `kPatches`.
A draw with an evaluation shader counts its primitives and feedback vertices on the device, like one with a geometry shader.

### Vertex streams

Geometry shaders may emit points to the streams 0 to `PipeCaps::max_vertex_streams` - 1. Zero means stream 0 only.

- `Inst::unit` of `Op::kEmit` and `Op::kEndPrim` is the stream, `shader::vertex_streams()` the number in use. Other streams
  than 0 need point output. Only stream 0 is rasterized.
- A stream output buffer records one stream, named in each `PipeStreamDecl` of the buffer. Each stream stops on its own at
  the first primitive that does not fit in all buffers of the stream.
- `kPrimsGenerated` and `kPrimsWritten` count the stream named by `kPipeQueryBegin`; one query per type and stream is active.
- gpu-srv refuses shaders, declarations and queries with streams that the driver does not report.

The software pipe and intel-xe have streams. A driver needs `StreamBuffer::stream` and `StreamDecl::stream` in its stream
output setup, the stream of each vertex in its geometry programs, and primitive queries of the stream that
`FbDev::pipe_query_create` names. Intervals of all streams may be open at once.

### Vulkan submissions

libvk records commands and sends them with vkQueueSubmit, which does not wait for the GPU:

- Each submission ends with a fence query of the server. A submission with vkCmdWaitEvents is cut there; what follows is
  sent when the host sets the event.
- When the fence passes, libvk reads results back and then signals the VkFence, in the order of the submissions.
- Mapped memory is memory of the program. `Memory::known` is what the GPU buffer holds. A submission sends the bytes that
  the host changed, reading back takes only the bytes that the GPU changed, so both may write into the same memory object.
- A command the server refuses makes the call return `VK_ERROR_UNKNOWN`, the device stays usable.
- Draws of pipelines with rasterizer discard run their vertex stages (stores, statistics) with `kPipeRsDiscard`.

Threads: every thread sends its requests through a ring and a shared memory window of its own, taken from a pool that
grows with the number of threads at once. A lock per open of `/dev/dri/card0` keeps each request together with its
answer, as gpu-srv answers the descriptor. Entry points that change device state (memory, objects that upload, the
queue, fences, events, queries, pipeline caches) take the device lock; `vkWaitForFences` and `vkQueueWaitIdle` drop it
between polls, so another thread can set an event the queue waits for. Recording into command buffers takes no lock,
as Vulkan has the application keep a pool to one thread. Locks wait on `usr::heap_ring()`, the calling thread's ring.

## Commands

Buffers, textures, samplers, targets, viewport, scissor, blending, depth, stencil, raster state, clears and draws are
the same for all cards. New is the state that takes the place of the shaders, in groups, so that a changed matrix does
not send the lights again:

| State | Contents |
|---|---|
| transform | modelview, projection and texture matrices, user clip planes |
| lighting | material, lights, light model, colour material |
| texture unit | combiner, scale, constant colour, texture coordinate generation |
| fragment | fog, colour sum, alpha test |
| point | size limits, attenuation |

The commands are 0x0225 to 0x022C in `include/abi/drm.h`. The server derives the normal matrix from the modelview. The
classic environment modes are combiner settings, which libGL chooses by the base format of the texture. The shade model
and the polygon and line stipple are in the raster state and `kPipeSetStipple`.

Vertex attributes have fixed locations (`kFixed*`): position, normal, colour, secondary colour, fog coordinate, texture
coordinates from 8 on. Cards with shaders never see this state, libGL generates their shaders from it as before.

## libGL

| Device | State and vertices | Textures |
|---|---|---|
| cards with shaders, displays without a GPU | generated shaders, or the program of the client | pipe |
| fixed-function cards with the pipe | fixed-function state (`gl/gl_fixed.cc`) and the buffers | pipe |
| cards with the triangle commands only | vertex work in libGL, triangle commands | plain buffers, and a copy for the pipe |

`old_3d()` tells the last row, `hw_fixed()` the one before, `has_glsl()` whether there are shaders. Displays without
a GPU (`sw_display()`) use the software pipe with Z24S8 because it is correct: `glsuite` passes 110 of 110 tests there, with the triangle commands
it failed 13, and `gltest` 29 of 29, where 4 failed. It is slower for simple scenes:

| QEMU with KVM, 1280x800, three runs each | triangle commands | software pipe |
|---|---|---|
| glgears | 612 to 630 fps | 376 to 393 fps (159 before spans and vectors) |
| glgears --stress 4 | 297 to 305 fps | 201 to 207 fps (112 before) |
| gldemo 200, GLSL in both cases | | 0.8 s (1.5 s before) |

The two do not draw the same: the triangle commands have 16 bits of depth, no stencil, colours without perspective and
texture coordinates that are exact every 16 pixels only.

On fixed-function cards:

- Textures are stored as the RGBA of their base format, in 16 bits where the internal format allows it. Sizes other than
  powers of two are an error where the card cannot sample them.
- Materials that change between glBegin and glEnd are vertex attributes (`kPipeMatVertex`).
- Colour images of glDrawPixels are a texture while texturing is off. Other images and bitmaps are rectangles of equal
  neighbours in a row.
- A window draw to the front and back buffer runs twice, as the cards have one colour target.
- `PipeCaps::target_align` is the granularity of the width of render targets. Renderbuffers get columns beside the image, a
  texture of another width is rendered through a copy.

## Software pipe

`raster()` walks rows of 2x2 quads between the edges of a triangle. `quad()` does the early tests and collects quads of the
same triangle, `flush()` interpolates and shades up to `kGroups` of them in one run of the interpreter, `output()` does
the late tests and writes. A fragment program that only copies inputs is not interpreted. Constant inputs are set once
per triangle. Vectors are those of the compiler (`core/shader/vec.h`), so 32-bit and big-endian targets build the same
code, and the result does not depend on how many quads run together.

## Shared T&L layer (`gpu/drivers/common/`)

Fetches the vertices, transforms, lights, generates and transforms texture coordinates, computes fog, clips, culls, and
turns wide lines, large points and polygon modes into triangles. It gives the driver batches of screen-space triangles
with 1/w, the render state, the fragment state and the bound textures. A driver needs:

- one draw function for these batches, `FbDev::draw_tris`,
- clears, texture upload and copies, as the pipe drivers have them,
- its caps.

Filled triangles end within 1024 pixels of the target (`tnl::kGuard`), so that the coordinates fit the hardware. A
batch says whether it has filled polygons: the polygon stipple applies to these only. The secondary colour is a separate
vertex colour; `tnl::color_with_spec()` adds it for cards that cannot do so after texturing.

Vertex work runs in gpu-srv, so clients on these cards share its CPU time. Vertex and index buffers of such clients are in
system memory. The server works on a command stream in turns of 4096 vertices and serves other clients in between, also
in the middle of a draw.

Render targets are textures, or the older VRAM surfaces. The driver places the textures. Vertex and index data is read
when the draw runs.

## Matrox

`state.h` makes register values of the state, `driver.cc` sends them. The G400 has two texture units with a combiner
each; GL_BLEND and some interpolations take both. The G200 has one unit with fixed modes. Vertices go through the WARP
where its microcode is loaded, otherwise through the trapezoid registers with corners on whole pixels, without fog, a
second texture, or stencil. Colour and depth buffer need the same pitch, a multiple of 32 pixels.

Runs on a PCI G450 in a K6-III (glsuite, glbench, Quake), the other cards only on the model in `test/emu.h`. What this card showed:

- A submission is complete when DWGSYNC has its number, the primary DMA is at its end and the engine is not busy. The number and
  the soft trap interrupt come when the list was read, the engine may draw for milliseconds after that.
- Different values written to DWGSYNC right after each other are mixed. To wait inside a list, the present value is written twice.
- SRCORG and DSTORG take bus addresses (bit 0). They have to be at multiples of 64 bytes: the card ignores bit 5, which the G200
  manual allows, and takes the pixels 32 bytes before.
- The pixel format with stencil has the stencil value in the low byte, `kZ24UnormS8Uint` in the high one.

Uploads and reads of more than 1 KiB are such copies, through the buffer of the vertices. The kernel gives out 256 KiB in one
piece, which holds registers, microcode, vertices and these copies.

## Radeon R100, RV100, RV200

`state.h` makes register values of the state, `driver.cc` sends them and the vertices, through the ring where the command
processor runs and through registers otherwise. Three texture units have a combiner each with all modes and the textures
of all units as sources, and cube maps. The hardware lacks 3D textures, mipmaps of textures in other sizes than powers of
two (`kPipeFixedRect` allows texture rectangles only), levels of cube maps, separate alpha blending and stencil state for
back faces.

Depth buffers of the R100 and RV200 are always tiled. The driver says so with `pipe_zs_size`, clears them with a
rectangle of the 3D engine, and gpu-srv reads them for a client through `pipe_tex_read`. The triangle commands take them
for linear, which is only right on the RV100 and for whole clears.

Tested on a model of the card only. Not certain are: coordinates far outside of the target, the corners of pixels (Mesa's
offset of 1/8), the address of a tiled pixel seen by the CPU, the bit order of the polygon stipple, the layout of DXT
textures and cube maps, whether writing the address of a texture again is enough to drop it from the cache, anisotropic
filters, 2D coordinates beyond the pitch for surfaces not aligned to 1 KiB, and targets with a depth buffer only.

## Intel i915, i945, G33, Pineview

`state.h` makes the commands of a draw in groups, `driver.cc` sends the groups that changed and the vertices through the
ring. The texture environments, colour sum and fog become a pixel shader; four units keep it inside the 64 arithmetic
instructions. The chips do all of GL 1.3 and 3D textures, textures of any size, separate alpha blending and stencil state for
back faces. They lack GL_CLAMP with a linear filter, borders of 3D textures and cube maps, and polygon stipples that do not
repeat in 4x4 pixels. Filters stop at the edges of cube map faces. Depth textures would be possible and are not offered.

The i915 and the later chips place the levels of textures differently; that of the i915 has no place for the levels of
compressed cube maps below 4x4 texels, which take the last one above. Buffers are linear, with rows of whole 64 bytes.
Clears are rectangles of the 3D engine.

Tested on a model of the chips only, for the layouts of the i915 and the i945. Not certain are: colours and fog that are
linear on the screen, the row order of the stipple, linear depth buffers (Mesa tiles them), targets at any level of a
texture, 3D textures less than four texels wide and compressed cube maps less than four texels wide on the i915, overlapping
2D copies, anisotropic filters, and where magnification ends with different filters.

The triangle commands of this driver have wrong encodings in many places (vertex format, stencil, scissor, samplers, shader
instructions). They are not corrected, as step 5 removes them.

## Reusing vertex and index data

libGL compiles eligible runs of triangle and quad display-list commands
into private vertex and index buffers on first playback. It uses ordinary
pipe draws so every pipe backend can reuse the buffers. Transforms, lighting
and current attributes still come from playback state. Commands requiring
per-vertex state changes or incompatible inherited normals keep normal replay.

Drivers packing float attributes in vertex shader declaration order can use
[`GeometryKey`](../gpu/core/util/geometry.h) to reuse their packed inputs.
Only use a key when `capture` succeeds. The server supplies a nonzero version
for private system-memory buffers accessed as geometry. Other views revoke
the version. Shared buffers and VRAM have no version. A bound range runs
from its offset to the end of the buffer, so its length distinguishes offsets.
The key covers vertex fetch, current values, index assembly and flat shading.
Uniforms, shader execution, clipping and the placement of packed data within
a batch remain the driver's responsibility. No client-visible ABI changes
are needed for geometry caching.

## Drivers

| Drivers | Change |
|---|---|
| matrox-mga, ati-radeon, intel-i915 | old hooks become the one draw function |
| amd-r300, amd-r600, intel-i965 | old hooks are replaced by the pipe |
| nv-tesla, nv-fermi, amd-gcn, virtio-gpu | old hooks are removed, they have the pipe |
| [amd-rdna](amd-rdna.md#continuing-the-driver) | Navi 23 uses the host-addressed pipe with native compute and selected graphics draws |
| [mali-400](pine-a64-plus.md#scope-of-acceleration) | Utgard compiles selected shared IR vertex programs, bins triangles, interpolates color, tests depth and presents by GPU copy or direct writeback to a flippable frame |
| intel-xe, intel-gen6 | none |

amd-r300, amd-r600 and intel-i965 have programmable hardware and get the pipe like the other cards with shaders. None of
them compiles the shader IR today. Their drivers translate fragment programs line by line from TGSI text, without flow
control, and have no vertex shaders. What is missing, with rough sizes in lines of code:

| Driver | Shader compiler | Pipe hooks and state | Note |
|---|---|---|---|
| amd-r300 | vertex and fragment programs, two fragment instruction sets (R300, R500): 3000 | 2500 | no integers, flow control on R500 only |
| amd-r600 | VLIW5 instruction groups, clauses, control flow stack, register allocation: 3500 | 3000 | no code generator of another driver fits; instruction encoding is there |
| intel-i965 | `intel-xe/eu` encodes Gfx4 and Gfx4.5, but selects no code for them: 1000 for messages, payloads and flow control, and 1000 for the programs that set up, clip and split primitives | 2000 with ring and memory | `intel-common` starts at Gen6; the simulator of the shader tests can be extended |

The sizes are estimates from nv-tesla and amd-gcn (compilers of 2700 and 3300 lines, 3300 and 2800 for the hooks).

## Steps

1. [x] State commands, caps, T&L layer with host tests against the software pipe
2. [x] matrox-mga, without the old hooks
3. [x] libGL sends the fixed-function state. Its CPU vertex path and the second copy of textures are left for the devices
   of steps 4 and 5, see the table in libGL above
4. [ ] The other drivers: ati-radeon and intel-i915 done, host-tested only; amd-r300, amd-r600 and intel-i965 need a compiler
5. [ ] tri3d uses OpenGL; old commands, hooks and their handling in gpu-srv and the pipe drivers are removed

Before and after: Quake timedemo on every card at hand, gltest, glsuite.

## Colour buffers in the driver's layout

Used by gpu-srv as soon as a driver sets the hooks. The driver chooses how a plain colour buffer lies in memory, as
`pipe_zs_size` does for depth. The client's usage hints (`kTexUse*` in `DrmReq::x`) tell it what for:

| Hint | Layout | Examples | Switch |
|---|---|---|---|
| `kTexUseTarget` | the best one for drawing | Intel: Y tiles; GCN: THIN micro tiles | `tile_rt` |
| `kTexUseTarget` and `kTexUseScanout` | the best one the display can show | Gen6, Gen7.5: X; Gfx12: Y; GCN: DISPLAY micro tiles | `tile_scanout` |
| 0, unknown | linear, as today | | |

The switches are settings in `/dev/fb0/ctl` for new buffers of drivers with the four hooks and `pipe_draw`. `tile_scanout`
starts as `FbDev::tile_scanout` says, off unless the driver sets it for hardware where it was tried. `tile_rt` starts on; a
driver that only wants shown buffers tiled returns false for the others. The status shows both and the number of `tiled`
buffers. With `tile_scanout` gpu-srv reports `kDrmCapTileScanout`, and libGL takes two new buffers for a window that
flips, even if the firmware's framebuffer is free to be one. Linear stay: 2D surfaces, depth, buffers with mipmaps, the buffer that
aliases the firmware's framebuffer, and a buffer for which video memory has room in linear rows only.

If video memory is full and the driver has `hw_sys_take`, colour buffers get system pages, with the layout for drawing only: no plane
reads them, so `shows` is false and flips copy. Without `color_layout` they get linear rows there. Depth buffers get system pages, too. Without free system pages both are in memory of
the server, which the GPU does not reach.

Typed textures and depth buffers have their own hooks (`pipe_tex_size`, `pipe_zs_size`, `pipe_tex_write`, `pipe_tex_read`).
`pipe_tex_copy` copies between such an image and a buffer on the GPU; without it, or where it returns false, the texels go
through the CPU. A driver that also takes linear textures sets `FbDev::linear_tex` and gets the setting `tile_tex`, which
starts on. Like the others it decides about new textures only.

Textures the driver does not lay out itself are in the gpu::pipe linear layout (`linear_offset`, `linear_pitch`,
`linear_level_bytes` in core/pipe.cc, the one place that decides it). `FbDev::pipe_tex_row_align` pads the rows of every
level of the textures gpu-srv allocates to that multiple (`Texture::row_align`), for hardware that reads linear rows only at
its own pitch; uploads, copies, reads and software rendering follow it. Clients never see it: buffer copies keep the
client's row length, and Vulkan's linear images live in client memory, tight, as `vkGetImageSubresourceLayout` reports.

| Hook | Purpose |
|---|---|
| `color_layout` | tiling, pitch, alignment, size, and if the display can show it (`shows`); false: linear |
| `color_show` | shows such a buffer, with its own tiling and pitch; `hw_set_scanout` stays for linear rows |
| `color_2d` | fills, copies and 1 bpp text with the 2D engine |
| `color_cpu_begin`, `color_cpu_end` | linear rows of a rectangle for the CPU |

- The layout never changes while the buffer lives, as queued work and views refer to it. `pipe::Surface` and `pipe::Texture`
  get the `tiling`, so that the driver can draw to the buffer, sample and copy it.
- `align` is any power of two, of the offset in video memory. The buffer gets at least 4 KiB, a shown one `scanout_align`.
- `bytes` can hold private data of the driver behind the pixels, for compression or fast clears. gpu-srv never calculates it
  from pitch and height, and it clears, copies or maps no tiled buffer by that product. A new buffer is zero in all of
  `bytes`; if the private data has to start in another way, the driver sets it before the first use.
- `color_show` and `color_cpu_begin` may queue GPU work first, such as the resolve of a fast clear.
- The size of a pixel is fixed. A view or copy in another format of the same size is allowed (R32 of RGBA8), another size is
  refused or goes through a linear copy.
- Multisampled window buffers are out of scope for now: `ColorSurf` has no sample count. Such targets are textures.
- A later extension, if a driver needs it: a call after the allocation, when `vram_off` is known, for compression that needs
  tags or page table entries for each buffer. `hw_vram_free` and `hw_vram_retire` release them.

### Used in another way than hinted

A hint is never a promise. Every use has to give the correct picture, only the speed differs:

| Buffer | Use | What happens |
|---|---|---|
| target only | flip | `shows` is false: copied to the screen as under "2D operations", counted in `copies` |
| target and scanout | never flipped | nothing, drawing may be slower than in the best layout |
| target and scanout | flip with another size than the screen | copied to the screen in the same way |
| no hint | drawn to, flipped | linear, as today |
| any tiled one | sampled, drawn to, copied by the pipe | by its `tiling`, without a copy |
| any tiled one | `kFillRect`, `kBlit2d`, `kComposite`, text | see "2D operations" |
| any tiled one | `kReadPixels`, reads of `/dev/fb0/data` | `color_cpu_begin` |

`kPresent` of a part of the screen is a copy to the firmware's framebuffer. If the display shows a buffer that the same client
flipped, its image is copied there first and the display goes back to the framebuffer; later parts cost only their own copy.
A buffer that another client flipped stays on the screen.

There is no conversion for the flip of a target: one copy per frame is what it costs, and a client that flips sets the hint.

### 2D operations

If the destination or the source is tiled, gpu-srv tries in this order:

1. `color_2d`, the driver's 2D engine. It gets both surfaces with their tiling and declines what the engine cannot do, for
   each operation and each pair of surfaces. One of the two may be linear, also the firmware's framebuffer.
2. The pipe: a clear or draw with a rectangle, a blit, glyphs as textured rectangles.
3. The CPU view.

- `ColorOp` carries raw pixels, already packed in the format of the destination. Blending, scaling and conversions begin at 2.
- **Text:** opaque glyphs of a 1 bpp atlas, and `kBlitMono1bpp`, are `kMono` operations. Adjacent glyphs of a line with the
  same colours become one. This is what a terminal draws. Other text begins at 2.
- Between linear buffers nothing changes: `hw_fill_rect`, `hw_blit_2d`, `hw_fill_area`, `hw_copy_area` and
  `hw_blit_mono1bpp` are called as today. They take an offset and a pitch, so they never see a tiled buffer.

### CPU access

- The driver makes the view, gpu-srv never calculates a tile address. With a fence register (Gen6, Gen7.5: X and Y tiles)
  `begin` returns the aperture and `end` does nothing; the least recently used fence is taken when none is free.
- Without one `begin` lets the GPU copy the rectangle to linear staging memory if its pixels are kept, and `end` lets it copy
  the rectangle back if it was written. Detiling by the CPU is the last resort.
- `color_read` is optional, for large reads: the driver copies pixels to rows of the CPU itself and can work ahead.
- The driver may widen the rectangle to whole tiles for itself. `at` points at the first pixel of `r` all the same. If `keep`
  is false, the pixels outside `r` still have to survive.
- `begin` returns false if there is no view, for example outside the aperture. gpu-srv then copies the rectangle to a linear
  buffer with the blit of the pipe and back. If that fails, too, the command returns an error. It never writes linear rows
  into tiles.
- `kBufWrite`, `kBufRead` and `kPipeCopyBuffer` take an offset, so they refuse a tiled buffer. Copies between a buffer and a
  region (`kPipeCopyTexBuffer`) and `kTexWrite` work.
- A draw that the driver declines and that the software pipe would do on linear rows returns an error on a tiled target, as
  for textures in the driver's layout.

### Test

`sh gpu/gpu-srv/test/run_color.sh [rounds [seed]]` runs the whole server with a mock driver that really tiles buffers in
memory (X and Y, bit 6 swizzled, private data behind the pixels). Random 2D commands, uploads, copies, clears and blits run on
a tiled buffer and on a linear one with the same pixels, and the memory of both is compared, while the 2D engine, the pipe,
the blit and the CPU view decline always, sometimes or never. Bytes outside of the image have to stay zero, which finds linear
rows in a tiled buffer. Hooks that take an offset report a tiled one. The second part flips, presents, closes and reads the
screen. Draws with programs of a client, sampling by them, queued work and real hardware are not covered.
- `BoView::cpu` is null for a tiled buffer: each path asks for a view or returns an error.
- `hw_vram_free` and `hw_vram_retire` drop the fence or staging memory of the range.

### The firmware's framebuffer

- Handle 0 stays linear and gets no fence, and so does a buffer that gpu-srv places there (`kGemFlagScanout`), also with
  hints. The kernel writes its log and a panic there, with the firmware's address and pitch, at any time and without asking
  gpu-srv. While another buffer is shown, a panic is not visible. That is so today, with linear buffers, too.
- `hw_set_scanout(0)` sets tiling and pitch of the display back, as well. It runs when a client goes, when gpu-srv stops, and
  before a new one takes over, which must not trust the tiling that it finds.

Open: libGL creates the first of its two buffers with `kGemFlagScanout`. One of two frames would stay linear, and the
display would change its tiling with every flip. Proposal: libGL sets the flag only for windows with a single buffer. Then
both are tiled, for one screen more of video memory (4 MB at 1366x768, 12 MB at 2160x1440).

## Clients

A client of gpu-srv is an open of `/dev/dri/card0`, not a process. The server serves the path with `kServeOpenNotify`,
answers each `kOpen` with a new fid and gets one `kClose` when the last descriptor of that open is closed, also when a
fork inherited it and closes last. Buffers, pipe state, shaders, queries and losses belong to the open
(`gpusrv::FileId`); handles are numbered for all clients but only the open that made one can use it. Two opens of one
process share nothing, except through shared buffers (`docs/gpu-shared-memory.md`). libGL keeps one open for all its
contexts; libvk opens one per VkDevice (`vki::DrmFile`) beside the instance's, which only asks what the device offers.
The screen (`can_access_scanout`), the memory objects that the server maps and
the guilty resets stay with the process: the screen and the mappings are given up with its last open. A request with a
fid the server does not know, from an open of a server before it, is answered with `kErrReset`. Unfinished command
streams take turns by process first, then by open.

### Unfinished work of a client

`Pace` (`gpu/gpu-srv/pace.h`) limits the GPU work that clients have unfinished to 30 ms together, with an equal share for each
client that has some. It only uses `hw_fence` and `hw_fence_passed`; drivers without them have no limit.

- The server counts commands by kind (draw, clear, copy, compute, upload, the old ones) and sets a fence when those since the last
  one are worth a quarter of the share, after 64 commands at the latest. When fences pass, the time between them gives the mean
  time of each kind. A client may go on while its unfinished commands are expected to take less than its share. Light clients
  therefore need neither a clock nor a fence of their own in most command streams.
- A kind that is not known yet starts with one command and doubles with each fence. A command that takes longer than the share
  runs alone, so the least wait of the others is one command of each busy client.
- A client that is held back keeps the rest of its stream in the server, like after a slice of vertices (`kPipeMore`). The server
  looks again each millisecond or with the next request and serves the others. Later requests of the same file wait in
  `DrmClientCtx::waiting`; closing the file answers them all with an error. A lost ring ends the limit, the stream then gets
  `kErrReset`.
- No fence passed for 5 s: the server calls `hw_wait_idle`, where every driver has a limit and gives a GPU up that hangs, so
  `hw_fence_passed` need not notice that.
- Known limit: when commands of one kind get costlier by far at once, what was let in with the old estimate has to run once:
  with draws of 20 us followed by draws of 13 ms, up to 18 s in the simulation of `run_pace.sh`.

Measured on the Surface Pro 3, one program that blits 64 MiB targets without end (13 ms each), a second one that draws a
triangle and waits for it: the longest wait was 19 s, now 82 ms, 28 ms on average. `/dev/fb0/ctl` answered after up to 548 ms,
now 0.3 ms. After the first program was killed with the pool full, the next client waited 26 s, now 0.1 s. Alone, the blits take
as long as before, Quake has the same 730 to 760 fps at 320x240 and 176 at 1920x1080; in `glbench` a quad after a blend state change went
from 12 to 13 us, the rest is within the noise.

The server still waits for the whole GPU, now for a bounded time, in these cases: the CPU reads or writes a buffer or texture that
the driver has no copy for (`buf_read`, `bo_write`, `surface_write`, `cpu_sync`, the software paths of copies, blits, clears, draws and
dispatches, `/dev/fb0/data`), video memory or shader memory is full (`vram_reap`, `pipe_reap`), and for queries, fences and the
release of objects that a driver has no hook for. A buffer of 64 KiB or more is cleared by the CPU without `hw_vram_clear`: 5 to 20 ms for
64 MiB on the Surface. A clear queued by intel-gen6 would save that.

## GPU resets

A reset takes all queued work of an engine, also that of other clients. Each client learns about its own losses:

- `DrmOp::kResetStatus` writes a `DrmResetStatus`. Its counts only grow, so a context or device keeps those of its
  creation and compares. `DrmResp::size` of `kCsSubmit` is their sum, which needs no request of its own.
- guilty: only this client had work in the request that hung. innocent: its work was queued behind it. unknown: several
  clients shared the request, or the driver cannot tell. `kResetGpuDown`: the reset failed, nothing runs any more.
- A query or fence whose work was lost has `available` = `kPipeQueryLost`, and no value.
- libvk returns `VK_ERROR_DEVICE_LOST` from then on, until the application makes a new device. libGL goes on drawing;
  a sync object counts as signaled, a query result is 0.
- GL_KHR_robustness: after `glContextRobustness(access, GL_TRUE)` a new context reports its losses with
  `glGetGraphicsResetStatus()`. From a reported reset on it is lost: commands raise GL_CONTEXT_LOST. libGL looks for
  resets in this query only.
- Work that makes progress without end is stopped, too: on Intel one request has 10 s (`intel-common/hang.h`).
  Until then the server may wait and answer nobody. It tells the kernel that it works (`kReplyWorking`), so programs beside it
  wait for up to 30 s instead of 5 s and lose no frame. A driver does that in its blocking waits, on Intel in `HangWatch::look()`,
  on amd-gcn in `gcn_poll()` and on NVIDIA in `wait_working()` (`nv-common/wait.h`), each at least once a second of waiting;
  every wait keeps its own limit.
- After three guilty resets (`kMaxGuilty`) of all opens of a process the server refuses all its commands with `kErrReset`
  and reports `kResetGpuDown` to it: a new Vulkan device fails with `VK_ERROR_DEVICE_LOST`, a GL context with reset
  notification is lost. Each open reports only its own guilty resets. Closing the device does not help, the count stays
  until the process ends (`Offenders`). Requests shared by several clients count for none.
- Known limit: a child process starts at 0, and work of a process that has ended or closed the device before the reset is not
  counted. A program that wants to do harm can still take the GPU for 10 s at a time. GPU time would have to be shared out
  fairly between processes; more counting does not solve it.
- A command that the server only refuses loses nothing: libvk returns `VK_ERROR_UNKNOWN` for that call and the device
  lives on. What a driver cannot do has to show in the limits, features and format properties before.

A driver that gives its ring or channel up (amd-gcn, intel-gen6, nv-tesla, nv-fermi when a wait times out) calls `gpu_reset` with
`ok` false and sets `FbDev::hw_lost` until it has a new ring. The device is lost, with no new error code:

- The server answers `kErrReset` to pipe objects, shaders, draws, clears, copies, compute and the old 3D commands, also for
  opens after the loss. It draws nothing in software: whether a driver has no pipe is a property of the driver from its
  start (vintage cards, the boot framebuffer), so a driver keeps its pipe hooks when it loses the ring and the server asks
  it for no work and no wait while `hw_lost` is set.
- `kResetStatus` reports `kResetGpuDown` to every client. Freeing shaders, queries and buffers, `kResetStatus` and query
  results go on; queries and fences end with `kPipeQueryLost` at once, also with `kPipeQueryWait`, so no client waits
  forever. What is freed stays taken until there is a new ring, since the GPU may still use it.
- Reads of buffers in a layout of the driver fail, also when the loss comes during the read: a driver's `color_read` and
  `color_cpu_begin` with `keep` return false then (`ColorView`, `color_test.cc`).
- The display is not the 3D engine: modesets, the console, dumb buffers and 2D commands go on with the CPU.
- When the driver has a new ring it clears `hw_lost`. Opens from before stay refused and down (`DrmClientCtx::epoch`),
  clients make new ones (a new VkDevice, a new GL context); the server releases what it held.

Drivers take part with `FbDev::hw_work`, the request numbers of their engines, and call `FbDev::gpu_reset` after a reset
(intel-gen6, intel-xe). `WorkLog` in `gpu/gpu-srv/work_log.h` keeps which client has work in which request. A driver
without them returns `QueryState::kLost` for a query; its clients then see "unknown".

## Tests

- `gl_glsl_test` (not in the repository) draws the GL tests on the software pipe, on the fixed-function level with the T&L
  layer, and random GL 1.x scenes on both.
- `fp64_test` (not in the repository) compares every operation on doubles, in the interpreter and after `lower_doubles()` for
  different sets of native ones, with the host: bit for bit, only division and roots from Newton steps within 2.5 ulp,
  also from start values with an error of 2^-14.
- `f64_test` (not in the repository) runs SPIR-V modules with Float64 from glslang and glslc on the interpreter.
- `glsuite` (`user/glsuite/gl4.cc`): pixels of the OpenGL 4 extensions that the driver has.
- `glsuite --precision [batches]` (`user/glsuite/precision.cc`, also part of the whole `glsuite` with fewer values): the
  functions of GLSL against the table in section 4.7.1 of GLSL 4.60, with the error closest to its limit; doubles against the CPU.
- `glsuite --gl43 [part of a name]` (`user/glsuite/gl43.cc`, also part of the whole `glsuite`): storage buffers, compute
  shaders, images, atomic counters, stores of fragment and vertex shaders, clip control and texture reads. Tests that need
  something the context lacks are reported as skipped; `gl43_refusal` checks that it is refused.
  `spirv_*` run modules from `user/glsuite/shaders`, which `user/vksuite/gen_shaders.sh glsuite opengl` puts into `shaders.h`.
  `wide_*` and `tall_stencil` copy depth and stencil that take more than one surface of 16384 texels on Intel GPUs.
- `gpu/core/util/test/run_tess.sh`: points and triangles of the software tessellator against Mesa's.
- `gpu/gpu-srv/test/run_work_log.sh`: who is told what after a reset, when there is one, and who is refused.
- `gpu/gpu-srv/test/run_lost.sh`: a driver that loses its ring mid-work, also withdrawing its hooks: what is refused,
  what goes on, and opens before and after the new ring.
- `srv_close` (not in the repository, `tmp/srv-close-test/build.sh`): `main.cc` on the nv-tesla simulator (G86, DMA
  staging) closes a client that streams textures, draws and copies while the channel is held or lags behind. Checks that
  VRAM, `hw_sys_take` ranges and shaders go only after the GPU ran their fence, that released ranges stay unwritten, that
  the server unmaps the client's SHM at once while no page of it is reachable by the GPU, and that another client and the
  channel go on. nv-tesla has no `hw_sys_take`: the harness hands out VRAM outside the server's heap in its place. The
  simulator executes 2D, M2MF and clears, not draws, so pixels are checked through copies. nv-tesla has no `hw_rest`
  either, so the server reaps retired memory and shaders with the next allocation or shader, not when it goes idle.
- `gpu/gpu-srv/test/run_file.sh`: two opens of one process, forks that close first or last, handles of another open,
  guilty resets over two opens, the screen until the last open.
- `vklost` (`user/vklost/main.cc`): an endless draw on real hardware with two other processes (`vklost busy` while
  other programs draw); `vklost long`: a draw that makes progress for hours; `vklost refused`: three resets, then the refusal.
- `gpu/gpu-srv/test/run_fixed.sh`: server and T&L layer. Vertices against the GL 2.1 formulas in double precision,
  pictures against GLSL that does the same on the software pipe, split draws, two clients, random commands.
- `gpu/drivers/matrox-mga/test/run_mga.sh`: registers and vertices of the Matrox driver on a model of the card, pictures
  against the software pipe. The model shows errors in the state and in the use of the DMA buffers, not whether the
  register definitions are understood as the card does them.
- `gpu/drivers/ati-radeon/test/run_radeon.sh`: the same for the Radeon, with and without the ring, on the three chips. The
  model also reports work that does not wait for what is in a cache: 2D operations, texture reads and CPU reads.
- `gpu/drivers/intel-i915/test/run_i915.sh`: the same for Intel Gen3. The model runs the pixel shaders and has the texture
  layouts of Mesa.
- `gpu/drivers/intel-gen6/test/run_sysmem.sh`: GTT entries, flushes and pages of BOs in system memory, with the addresses, the
  pages or the budget used up.

The tests of the Radeon and Intel drivers share `gpu/drivers/common/test/fixed_driver.h`: random state, textures and
triangles chosen by the caps of the driver. A driver adds a model of its card.
