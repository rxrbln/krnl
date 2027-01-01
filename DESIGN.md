# krnl Design & Hardware Research Notes

Persistent record of architectural decisions, hardware research findings, benchmarks, and scaling designs for `krnl`.

---

## 0. Core Design Principles

- **No Redundant Backward-Compatibility Aliases / Legacy Shims**: `krnl` does not carry old-fashioned compatibility duplicates (such as legacy OSS `/dev/dsp` + `/dev/mixer`). Every subsystem exposes a single clean, modern, multi-device interface (e.g., ALSA-style `/dev/snd/pcmC<N>D0p`, `/dev/snd/controlC<N>`, `/dev/snd/seq`).
- **No User-Space Tool Duplication**: Shared POSIX/network user-space tools (`mount`, `umount`, `ssh`, `cat`, `ls`, `tar`, etc.) live exclusively in `rivr/tests/tools/` and are enabled on `krnl` via the `rivr/lib/krnl/` runtime overlay (`std.net`, `std.sys`, `std.fs`, `std.io`).
- **Native UTF-8 Throughout API & Codebase**: Every kernel ABI, IPC interface, path, filesystem, console, shell, libc, and Rivr tool uses UTF-8 natively with no locale switching, sharing `lib/unicode/` (`include/abi/utf8.h`, synced byte-for-byte into `rivr/lib/unicode/`). Foreign encodings (UTF-16, CP437, web/file encodings via `lib/encoding/`) are converted strictly at external boundaries (see `docs/coding-style.md`).

---

## 1. GPU / DRM / KMS Subsystem (`gpu/`)

### 1.1 Current Architecture
- **Server**: `gpu/fb-srv/main.cc` exposes `/dev/fb0/ctl`, `/dev/fb0/data`, and `/dev/dri/card0` over `krnl`'s `IoRing` + zero-copy SHM IPC.
- **Driver Probe Priority** (`gpu/drivers/probe.cc`):
  1. Native hardware GPU drivers (`kNativeGpuDrivers`): Matrox MGA (`102b:0521/0525/2527`) and VirtIO-GPU VirGL (`1af4:1050`).
  2. Bootloader/firmware framebuffer (`boot-fb`: Multiboot VBE / UEFI GOP).
  3. Fallback PCI display (`bochs-vbe`, `1234:1111`).
  4. Headless demand-mapped virtual framebuffer (`mem-fb`, `320x200x32`).
- **Software Fallback**: `surf_draw_tex_tri()` / `surf_draw_gouraud_tri()` in `gpu/fb-srv/main.cc` provide full perspective-correct textured + Gouraud + 16-bit Z-buffer software rasterization whenever hardware hooks are absent.

### 1.2 Matrox MGA G400 Hardware Research Findings (`gpu/drivers/matrox-mga/driver.cc`)
Verified on bare-metal Matrox G400 (`102b:0525`, 32 MiB VRAM BAR0, 16 KiB MMIO BAR1):
- **Cold-boot WARP / TMU Reset**:
  - Firing `MGA_DWGCTL_FLUSH` (`LEN | EXEC = 1`) before suspending the WARP engine causes a PCI/AGP bus fault and instant hardware reboot on cold boot.
  - Safe initialization sequence (matching Linux DRM `mga_g400_emit_pipe` without a 1-pixel trap draw):
    1. Write `MGA_WIADDR2 (0x1DD8) = 0` (`MGA_WMODE_SUSPEND`).
    2. Zero `WFLAG1`, `STENCIL`, `STENCILCTL`, `TEXORG`, `TEXORG1..4`, `TEXCTL`, `TEXWIDTH`, `TEXHEIGHT`, `TEXFILTER`, `TDUALSTAGE0/1`, `ALPHACTRL`, and `TMR0..8` (`TMR8 = 0x01000000`).
    3. Toggle `TEXCTL2 (0x2C3C)` through `0x8000` -> `LEN|EXEC=0` -> `0x8080` -> `LEN|EXEC=0` -> `0x8000` (`MGA_G400_TC2_MAGIC` / `MGA_DUALTEX`).
- **3D Trapezoids & Texture Mapping**:
  - Exact Bresenham edge-walker (`AR0..AR6`, `err = (dx < 0) ? (dx + dy - 1) : -dx`, `nadx = -|dx|`, `YDST`, `LEN | EXEC`) from Mesa `myst_tris.c`.
  - Direct-TMR 8.24 normalized `Q` (`TMR0..TMR8` scaled by `16777216.0f`, `tw = (log2_w + 4) & 63`, `rfw = (10 - log2_w - 8) & 63`) with `TMC_takey_1`, `TF_filteralpha_enable`, `ALPHACTRL = 0x00000101`, `TDUALSTAGE0/1 = 0x40600000`.
- **FIFO & VSYNC**:
  - `mga_fifo()` must check `MGA_BEMPTY (0x200)` alongside `(FIFOSTATUS & 0x7F) >= slots` (otherwise spinning 200k PCI reads per call drops throughput to ~1 FPS).
  - VBLANK sync uses `MGAREG_STATUS (0x1E14)` bit 3 (`0x08`) on `kPageFlipFlagVsync`.
- **16-bit Hardware Z-Buffer**:
  - Cleared via PW16 (`MACCESS = 0x00000001`) solid fill; triangles use `ZORG`, `DR0`/`DR2`/`DR3`, and `ATYPE_ZI | ZMODE_ZLT`.

### 1.3 VirtIO-GPU 3D (VirGL) Driver Design (`gpu/drivers/virtio-gpu/driver.cc`)
Verified on headless QEMU 11.0.2 (`-display egl-headless -device virtio-vga-gl` / `virtio-gpu-gl-pci` with host `/dev/dri/renderD128` + Mesa 26.2.4 `llvmpipe`):
- **Transport**: VirtIO 1.0 modern PCI (`VIRTIO_F_VERSION_1` + `VIRTIO_GPU_F_VIRGL`), generic PCI BAR selection in `kern/main.cc` (`d.virtio.bar_idx` supporting BAR0/1/2/4/5 for both `virtio-gpu-gl-pci` and `virtio-vga-gl`), 16 KiB contiguous DMA (`kDmaAlloc`) for `controlq` + 14 KiB command buffer.
- **VirGL Protocol Gotchas**:
  - `VIRGL_CCMD_BIND_SHADER` is `31` (`32` is `VIRGL_CCMD_SET_TESS_STATE`).
  - VirGL object handles share a **single per-context hash table** across all object types (`SURFACE`, `BLEND`, `RASTERIZER`, `DSA`, `VERTEX_ELEMENTS`, `SHADER`, `SAMPLER_STATE`, `SAMPLER_VIEW`), so every handle must be globally unique (IDs `1..14`).
  - Shaders are submitted as null-terminated ASCII TGSI text inside `VIRGL_CCMD_CREATE_OBJECT(VIRGL_OBJECT_SHADER)` with `clip_halfz = 1` and `Y_0_TOP` render targets.
- **Host Resources & Batching**:
  - Double-buffered `B8G8R8X8_UNORM` color targets (`res 1`/`2`), `Z16_UNORM` depth target (`res 3`), 192-vertex dynamic VBO (`res 4`), and `B8G8R8A8_UNORM` 2D texture (`res 5`) uploaded via `VIRGL_CCMD_RESOURCE_INLINE_WRITE` (`hw_upload_tex` hook).
  - Perspective-correct texturing passes clip-space `(x_ndc * w, y_ndc * w, z_ndc * w, w)` with `w = 1 / q` so host OpenGL performs native perspective division.
- **Headless QEMU VirGL Setup**:
  - QEMU `-display egl-headless` requires a host `/dev/dri/renderD*` node (e.g. via `vgem` or `vkms`) plus `LIBGL_DRIVERS_PATH=/usr/lib64/dri LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe`.
  - QEMU switches `virtio-vga-gl` from 2D `DisplaySurface` to GL scanout texture upon `SET_SCANOUT`; reading back frames in headless tests works over VNC (`-vnc unix:...` + `egl-headless`).

---

## 2. Client ↔ Driver 3D IPC Throughput & Scaling Design

### 2.1 Measured Baseline
- **Headless QEMU (`qemu-system-i386` TCG + `virtio-vga-gl` + Mesa `llvmpipe`, `1280x800x32`, `hw3d=1 dblbuf=1 zbuf=1 tex=1`)**:
  - `tri3d 600`: **600 frames in 0.663 s ≈ 905 FPS** (~1.1 ms/frame, ~8.1k tris/s).
  - Each frame submits ~720 B (`k3dClear` + `k3dClearDepth` + `k3dSetState` + 3 Gouraud tris + 6 textured Z tris + `kPresent`) in 1 `kCsSubmit`.
- **Important IPC Semantics Finding**:
  - `OpCode::kWrite` with `kSqeFlagShm` is **asynchronous fire-and-forget** (`kern/main.cc` enqueues the `IpcMsg` and returns immediately).
  - Reusing a single 4 KiB SHM page without waiting for a `kRead(DrmResp)` completion barrier causes the client to overwrite `shm_buf` (e.g. across `kTexUpload` strips) before `fb-srv` consumes it, resulting in zeroed/black textures.

### 2.2 Current Bottlenecks
1. **4 KiB single-page SHM command buffer**: `4096 - 64 = 4032 B` max per `kCsSubmit` (~47 textured Z tris or ~83 Gouraud Z tris per IPC round-trip).
2. **Synchronous `kWrite` + `kRead(DrmResp)` stall**: single-buffered SHM prevents CPU/GPU pipelining.
3. **Synchronous `controlq` polling in VirGL**: 1 in-flight descriptor at a time (`SUBMIT_3D`, `SET_SCANOUT`, `RESOURCE_FLUSH` each busy-wait on `used_idx`).
4. **Global single-client state in `fb-srv`**: single `g_last_drm_resp` and shared `g_gem_bos[]` namespace.

### 2.3 Scaling Roadmap for a Modern 3D OS Stack (OpenGL / Vulkan / Compositor)
`krnl`'s microkernel IPC substrate (`IoRing` + zero-copy SHM + user-space `gpu-srv`) is viable and aligns with Fuchsia Magma / QNX Screen. Scaling it to heavy modern 3D workloads requires four data-plane evolutions (without redesigning kernel IPC):
1. **Direct Client-Mapped GEM BOs**: Clients map multi-megabyte GEM BOs directly (`kShmMap` / VRAM aperture) to write VBOs, IBOs, textures, and native GPU/VirGL command streams in-place, sending only a ~64-byte `kCsSubmit` descriptor (`{cs_bo_handle, offset, len, fence_id}`) over IPC.
2. **Async Multi-Slot SHM Ring + Timeline Fences**: Replace per-submit `kRead(DrmResp)` with a lock-free SPSC SHM submission ring (64–256 KiB) and explicit fence waits (`kPoll` / `kFenceWait`), allowing 2–3 frames in flight.
3. **Per-Client DRM Contexts & DMA-BUF-Style Sharing**: Key GEM handle tables, VirGL `ctx_id`s, and responses by client `fid`, and add `kGemExport`/`kGemImport` for zero-copy compositor sharing.
4. **UMD / KMD Split & Async Hardware Queues**: Move shader/command encoding into a client-side UMD library (e.g. Mesa Gallium / Vulkan ICD); keep `gpu-srv` focused on memory management, KMS, scheduling, and async multi-descriptor `controlq` / PPGTT doorbell submission.

---

## 3. Unified C++20 GL / Vulkan 3D Stack Architecture (From Scratch)

Goal: Build a clean, modern, lightweight, freestanding C++20 graphics stack (no exceptions, no RTTI, no STL bloat) with **one shared state tracker, one SSA shader IR/compiler, and one utility library** powering every 3D driver from vintage rasterizers (Matrox G400) to modern programmable GPUs (VirGL, Vulkan-class hardware).

### 3.1 Layered Architecture & Directory Layout
```text
gpu/
  core/                    # Shared state, compiler, and utilities (used by ALL frontends & drivers)
    state.h                # Canonical pipeline state objects + dirty-bit tracking
    caps.h                 # Hardware capability tiers (Tier 0 SW .. Tier 3 Programmable)
    driver.h               # Unified GpuDriver interface (BOs, textures, pipelines, draw, fences)
    ir/                    # Compact arena-allocated SSA Shader IR (GfxIr)
      ir.h                 # ~25 core ops (ALU, TEX, LOAD/STORE, CF), flat uint32_t pool
      opt.cc               # Constant folding, copy-prop, algebraic simplify, DCE
      lower_ff.cc          # Lower GL fixed-function T&L + lighting + TexEnv -> GfxIr
      emit_tgsi.cc         # GfxIr -> ASCII TGSI backend (for VirGL)
      parse_spirv.cc       # Minimal SPIR-V binary -> GfxIr frontend (for Vulkan)
      parse_glsl.cc        # Minimal GLSL-ES/1.20 -> GfxIr frontend (for GL 2.0)
    util/                  # Shared driver utilities
      format.h             # Pixel format table (bpp, swizzle, pack/unpack, depth/stencil)
      vram_alloc.h         # Sub-allocator / ring allocator for VRAM & dynamic VBO streaming
      sw_tnl.cc            # CPU vertex transform, lighting, frustum clipping (for Tier 1 GPUs)
      sw_rast.cc           # Perspective-correct + 16/24-bit Z software rasterizer (Tier 0)
      cmd_ring.h           # Lock-free SPSC SHM command ring + timeline fence helpers
  gl/                      # Lightweight OpenGL 1.x–2.1 / ES 2.0 frontend (libgl)
    gl.h / gl_ctx.cc       # Matrix stack, glBegin/glEnd batcher, VBOs, textures, dirty-state flush
  vk/                      # Lightweight Vulkan 1.0+ frontend (libvk)
    vk.h / vk_device.cc    # VkInstance, VkDevice, VkPipeline -> core::PipelineState, VkCommandBuffer
  drivers/                 # Hardware backends implementing gpu/core/driver.h
    matrox-mga/            # Tier 1: HW 2D/3D rasterizer + TMU + 16-bit Z (uses core/util/sw_tnl)
    virtio-gpu/            # Tier 3: VirGL programmable pipeline (uses core/ir/emit_tgsi)
    bochs-vbe/             # Tier 0: dumb linear FB (uses core/util/sw_rast)
    boot-fb/               # Tier 0: Multiboot VBE / UEFI GOP (uses core/util/sw_rast)
  fb-srv/                  # User-space KMS/DRM/GEM server (per-fd contexts, BOs, fences, scanout)
```

### 3.2 Hardware Capability Tiers (Vintage → Modern)
One driver interface (`gpu/core/driver.h`) adapts seamlessly across four hardware generations without duplicating frontend or compiler logic:
- **Tier 0 — Dumb Framebuffer** (`boot-fb`, `bochs-vbe`, `mem-fb`): `core/util/sw_tnl` + `core/util/sw_rast` execute the full pipeline in software and present to scanout.
- **Tier 1 — Vintage HW Rasterizer (No HW T&L / No Shaders)** (`matrox-mga`, 3dfx, Rage128): `core/util/sw_tnl` performs vertex transform, lighting, fog, and frustum clipping on the CPU, then submits clipped screen-space triangles + `BlendState`/`DepthStencilState`/`SamplerState` to the hardware rasterizer.
- **Tier 2 — Fixed-Function T&L + Combiners** (NV10/20, R100/200): Driver receives model-space VBOs, transform matrices, and lowered combiner stages directly.
- **Tier 3 — Modern Programmable GPU** (`virtio-virgl`, future AMD/Intel/Apple): Driver consumes compiled `GfxIr` shaders (emitted to TGSI or native GPU ISA), GPU-resident VBOs/IBOs/textures, immutable pipeline objects, and async fences.

### 3.3 Shared State & Shader IR Design
- **Canonical State Objects (`gpu/core/state.h`)**:
  - `BlendState`, `RasterState`, `DepthStencilState`, `VertexLayout`, `SamplerState`, `FramebufferState`, `ViewportState`.
  - **Vulkan** compiles `VkGraphicsPipelineCreateInfo` directly into a `core::PipelineDesc` (zero runtime diffing).
  - **OpenGL** mutates a `GlContext` with a 32-bit `DirtyMask`; on draw, it validates only dirty fields into the exact same `core::PipelineDesc` (and hashes/caches immutable driver pipeline handles).
- **Compact SSA IR (`GfxIr`)**:
  - Flat `uint32_t` arena (zero `malloc`/heap churn per instruction), vec4/scalar SSA values, ~25 core opcodes (`MOV`, `ADD`, `MUL`, `MAD`, `DP3`, `DP4`, `RCP`, `RSQ`, `MIN`, `MAX`, `CLAMP`, `SLT`, `CMP`, `TEX`, `LOAD_IN`, `LOAD_UBO`, `STORE_OUT`, `KILL`, `IF`/`ELSE`/`ENDIF`, `LOOP`).
  - One optimization pipeline (`const_fold` → `copy_prop` → `alg_opt` → `dce`) benefits every frontend (GL fixed-function, GLSL, SPIR-V) and every backend (TGSI, native ISA, SW).

### 3.4 Phased Implementation Milestones
1. **M1 — `gpu/core/` Foundation + `GfxIr` + TGSI Emitter** *(DONE)*:
   - Implemented `gpu/core/caps.h`, `gpu/core/state.h`, `gpu/core/driver.h`, `gpu/core/util/format.h`, `gpu/core/util/sw_tnl.{h,cc}`, and `gpu/core/ir/` (`ir.h`, `opt.cc`, `lower_ff.cc`, `emit_tgsi.cc`).
   - Migrated `gpu/drivers/virtio-gpu/driver.cc` to `gpu::core::format_info()` and runtime `lower_fixed_func_* → optimize() → emit_tgsi()` shader compilation; verified pixel-identical `1280x800x32` VirGL rendering in headless QEMU (`tri3d 2`) and clean `x86`/`x86_64` builds.
2. **M2 — Shared Fast `sw_rast` + `ShaderVariantCache` + Per-Client DRM Contexts** *(DONE)*:
   - Extracted `gpu/core/util/sw_rast.{h,cc}` with 64-bit aligned color/Z clears, 16-pixel perspective runs, early-Z before texel fetch, single 32-bit texel load, 2-channel packed multiply, and white-modulate → `GL_REPLACE` folding; removed ~219 lines of duplicate rasterizer code from `gpu/fb-srv/main.cc`.
   - Added `gpu/core/ir/variant_cache.h` (last-variant fast-path cache) and per-client `DrmClientCtx` table keyed by `msg.client_id` in `gpu/fb-srv/main.cc`.
   - Fixed 64-bit PCI memory BAR parsing (`uint64_t` + high-32-bit read for 64-bit BARs) in `kern/main.cc` so `virtio-vga-gl` (BAR4 > 4 GiB under OVMF UEFI) probes natively on `x86_64`.
3. **M3 — Lightweight OpenGL 1.x / ES 2.0 Frontend (`gpu/gl/`) + `gldemo`** *(DONE)*:
   - Implemented `gpu/gl/gl.h` and `gpu/gl/gl_ctx.cc` (matrix stack, `glBegin`/`glEnd` batcher, vertex arrays, textures, state dirty tracking, `sw_tnl` projection/clipping, `/dev/dri/card0` bridge) and `user/gldemo/main.cc` (spinning textured cube + Gouraud colored pyramid).
   - Verified on `x86_64` QEMU at `1280x800x32` on **both** `virtio-virgl` (`hw3d=1 zbuf=1`, `7,173` unique RGB colors) and `boot-fb` (`sw_rast`, `7,325` unique RGB colors) with virtually pixel-identical color histograms and zero errors.
4. **M4 — Lightweight Vulkan 1.0 Frontend (`gpu/vk/`) + SPIR-V → `GfxIr` + `vkdemo`** *(DONE)*:
   - Implemented `gpu/core/ir/parse_spirv.cc` (freestanding binary SPIR-V 1.0+ decoder into `GfxIr` supporting `OpEntryPoint`, `OpDecorate` (`Location`/`BuiltIn`/`Binding`), `OpConstant*`, `OpVariable`, `OpLoad`/`OpStore`, float ALU ops, `OpImageSampleImplicitLod`, and `OpKill`, feeding directly into `optimize()` and `emit_tgsi()`).
   - Implemented `gpu/vk/vulkan.h` and `gpu/vk/vk_core.cc` (`VkInstance`, `VkPhysicalDevice`, `VkDevice`, `VkQueue`, `VkSwapchainKHR`, `VkBuffer`, `VkDeviceMemory`, `VkImage`, `VkShaderModule`, `VkRenderPass`, `VkPipelineLayout`, `VkPipeline` compiled directly into `gpu::core` state descriptors, `VkCommandPool`, `VkCommandBuffer`, `vkQueueSubmit`, `vkQueuePresentKHR`) with `.bss`-backed pools to keep user ELF binaries compact (`82 KiB`).
   - Added `user/vkdemo/main.cc` (authentic SPIR-V 1.0 vertex + textured/colored fragment binaries compiled via `vkCreateShaderModule` → `GfxIr` → TGSI `202 B`, rendering a spinning textured cube + Gouraud triangle via Vulkan render pass & push constants).
   - Verified on `x86_64` QEMU at `1280x800x32` on **both** `virtio-virgl` (`hw3d=1`, `spirv=OK tgsi_len=202`, `6,989` unique RGB colors) and `boot-fb` (`sw_rast`, `7,037` unique RGB colors) with virtually pixel-identical color histograms and zero errors.
5. **M5 — Blending, Scissor, VBO/IBO, Lighting, Descriptor Sets, Fences & Live VirGL Shaders** *(DONE)*:
   - Extended `/dev/dri/card0` (`include/abi/drm.h`), `gpu/fb-srv/main.cc`, `gpu/core/util/sw_rast.{h,cc}`, and `gpu/drivers/virtio-gpu/driver.cc` with alpha/additive blending (`k3dStateBlend`/`k3dStateBlendAdd`), scissor clipping (`k3dSetScissor` → `VIRGL_CCMD_SET_SCISSOR_STATE = 15`), and live programmable shader upload/binding (`k3dCreateShader`/`k3dBindShader` → host VirGL TGSI shaders).
   - Extended `gpu/gl/` with `glBlendFunc`, `glColor4f`, `glScissor`, `GL_LIGHTING`/`GL_LIGHT0` + `glNormal3f`/`glLightfv`, VBO/IBO (`glGenBuffers`/`glBindBuffer`/`glBufferData`/`glDrawElements`), and GLSL ES shader compilation (`glCreateShader`..`glUseProgram` → `GfxIr` → TGSI → VirGL).
   - Extended `gpu/vk/` with `VkPipelineColorBlendStateCreateInfo`, `vkCmdSetScissor`, index buffers (`vkCmdBindIndexBuffer`/`vkCmdDrawIndexed`), descriptor sets (`vkCreateDescriptorSetLayout`/`vkCreateDescriptorPool`/`vkAllocateDescriptorSets`/`vkUpdateDescriptorSets`/`vkCmdBindDescriptorSets`), `VkFence` synchronization, and live SPIR-V → TGSI shader execution on VirGL hardware.
   - Added automated `x86_64-virgl` test (running `gldemo 2` + `vkdemo 2` with VNC pixel and `virglrenderer` error checks) to `scripts/test.sh`; full 6-architecture + VirGL suite passes **15/15** (`=== ALL TARGETS PASSED ===`).
6. **M6 — Full OpenGL 1.1 Feature Set (`gpu/gl/`)** *(DONE)*:
   - Completed full GL 1.1 API in `gpu/gl/gl.h` and `.bss`-backed `gpu/gl/gl_ctx.cc`: all 10 primitives (`GL_POINTS`, `GL_LINES`, `GL_LINE_STRIP`, `GL_LINE_LOOP`, `GL_TRIANGLES`, `GL_TRIANGLE_STRIP`, `GL_TRIANGLE_FAN`, `GL_QUADS`, `GL_QUAD_STRIP`, `GL_POLYGON`), `glOrtho` / `glLoadMatrixf` / `GL_TEXTURE` matrix stack / `glDepthRange`, `glFrontFace` (`GL_CW`/`GL_CCW`), `glDepthFunc` (`GL_LEQUAL` etc.), `glAlphaFunc` + `GL_ALPHA_TEST`, `glColorMask`, `glShadeModel` (`GL_FLAT`/`GL_SMOOTH`), `glPolygonMode` (`GL_POINT`/`GL_LINE`/`GL_FILL`), `glPointSize`/`glLineWidth`, 4-light directional/positional lighting (`GL_LIGHT0`..`GL_LIGHT3`, `glMaterialfv`, `GL_COLOR_MATERIAL`, `glLightModelfv`, `GL_NORMALIZE`, `glNormalPointer`), fog (`GL_LINEAR`/`GL_EXP`/`GL_EXP2`), display lists (`glGenLists`/`glNewList`/`glEndList`/`glCallList`/`glDeleteLists`), `glTexSubImage2D`/`glTexParameteri`/`glTexEnvi`/`glDeleteTextures`/`glDeleteBuffers`/`glBufferSubData`, `glRectf`/`glVertex2*`/`glColor*ub`/`*fv`, and queries (`glGetString`, `glGetIntegerv`, `glGetFloatv`, `glGetBooleanv`, `glIsEnabled`, `glGetError`).
   - Verified `gldemo 2` (`ver=1.1 krnl-gl err=0`) pixel-identically on `x86_64` `virtio-virgl` (`3,523` unique colors) and `sw_rast` (`3,482` unique colors), exercising display-list flat-shaded star + wireframe, `glOrtho` HUD bar, `glTexSubImage2D`, linear fog, directional lighting, indexed VBOs, and alpha-blended scissor overlay.
7. **M7 — Full OpenGL 1.2 + 1.3 Feature Set + Multi-Texture VirGL (`gpu/gl/`, `virtio-gpu`)** *(DONE)*:
   - Upgraded `gpu/gl/` to **OpenGL 1.3** (`ver=1.3 krnl-gl`, matching Matrox G400's native GL 1.3 ceiling): 2 texture units (`GL_TEXTURE0`/`GL_TEXTURE1`, `glActiveTexture`, `glClientActiveTexture`, `glMultiTexCoord2f`/`2fv`), per-unit `GL_TEXTURE` matrix stacks and client arrays, `GL_COMBINE` / `GL_COMBINE_RGB` / `GL_ADD` / `GL_MODULATE` / `GL_INTERPOLATE` / `GL_DOT3_RGB` / `GL_RGB_SCALE` / `glTexEnvfv`, GL 1.2 packed pixel formats (`GL_UNSIGNED_SHORT_5_6_5`, `4_4_4_4`, `5_5_5_1`, `GL_BGR`), `glDrawRangeElements`, `glBlendColor`, `glBlendEquation`, `glLoadTransposeMatrixf`/`glMultTransposeMatrixf`, `GL_RESCALE_NORMAL`, `glLightModeli(GL_LIGHT_MODEL_COLOR_CONTROL)`, `GL_MULTISAMPLE`/`glSampleCoverage`, and `glCompressedTex*Image2D`.
   - Added multiplicative blend (`k3dStateBlendMul` = `DST_COLOR, ZERO`) and `GL_LEQUAL` DSA states to `drm.h`, `sw_rast.cc`, and `virtio-gpu/driver.cc`, plus an 8-slot multi-texture resource & sampler-view table (`kResTexBase=8`, `kObjSviewBase=64`) in `gpu/drivers/virtio-gpu/driver.cc`.
   - Verified 2-TMU multitextured `gldemo 2` (diffuse map + RGB565 radial lightmap via `GL_TEXTURE1` `GL_COMBINE`/`GL_MODULATE`) pixel-identically on `x86_64` `virtio-virgl` (`3,897` unique colors) and `sw_rast` (`3,821` unique colors) with `ver=1.3 krnl-gl tmu=2 err=0` and zero `virglrenderer` errors.
   - Wired all supportable GL 1.3 hardware state into `gpu/drivers/matrox-mga/driver.cc` (`mga_hw_set_3d_state`, referencing `mesa-remeber` `mgaregs.h`/`mgastate.c`): `MGAREG_ALPHACTRL` + `ALPHASTART`/`XINC`/`YINC` (alpha, additive, and `AC_src_dst_color` multiplicative blending for 2-TMU lightmaps + `AC_atmode_agte` alpha test), `DC_zmode_zlte` (`0x500`) for `GL_LEQUAL` depth compare, and hardware scissor clipping (`MGAREG_CXBNDRY`, `YTOP`, `YBOT`).
   - Added **PCI bus-mastering Primary DMA ping-pong ring** (2 × 8 KiB contiguous `<4 GiB` DMA slots allocated via `OpCode::kDmaAlloc`, 20-byte `DMA_BLOCK` packing of 4 registers/packet, 32-byte `DMAPAD` read-ahead safety trailer, `MGAREG_PRIMADDRESS`/`MGAREG_PRIMEND` kicks with `ENDPRDMASTS` overlap and seamless MMIO FIFO fallback, plus clean `OPMODE` switching around ILOAD mono blits) and **full register state caching** (`MACCESS`, `PITCH`, `DSTORG`, `SRCORG`, `ZORG`, `FCOL`, `ALPHASTART`, `ALPHAXINC`/`YINC`, `ALPHACTRL`, `DWGCTL`, and texture state) in `gpu/drivers/matrox-mga/driver.cc`, eliminating 9–11 redundant state register writes per triangle and overlapping CPU triangle setup with GPU PCI bus-mastering.

---

## 4. Lessons & Optimizations from Prior 3D Drivers (`mesa-remeber`, `xf86-video-parhelia`, `intel-poulsbo`)

Distilled from our recent driver implementations across DEC TGA/TGA2, SGI Impact, Matrox Mystique/G200/G400, Matrox Parhelia, Intel Poulsbo (PowerVR SGX), and `swrast` — to bake directly into `gpu/core/` from the start:

### 4.1 Software Rasterizer & Hybrid CPU Fallback (`swrast`, `impact`, `tga`)
- **16-pixel perspective runs & register-resident inner loop**: Step perspective `1/w` once per 16 pixels, load 4-byte texels in one 32-bit load, pack two channels per multiply (`d8f7b6e`), and store directly into the framebuffer without intermediate span buffers (`64ed3d9`, `05a2c30`, `5b7265f`).
- **Early-Z before texel fetch + state-specialized fast paths**: Run the depth test *before* texture sampling (`170384d`); fold `GL_MODULATE` with white diffuse color into `GL_REPLACE` (`4933ed1`); step fog terms by additions (`05c984d`); use 64-bit fills for color/depth clears (`f02f120`); skip per-span setup for short spans (`0fbb13d`).
- **Row-bounded CPU readback/writeback & clear-without-readback**: When a HW driver falls back to CPU rasterization, track dirty `[min_y, max_y]` rows, skip GPU readback entirely after a full clear (allocate a clean host shadow copy), and write back only touched rows (`eba537d`, `1b979cc`, `e50843c`).
- **CPU reference oracle**: Always keep Tier-0 (`sw_tnl` + `sw_rast`) runnable on the exact same geometry and state as Tier-1..3 hardware (`parhelia 85602f9`) for instant pixel-level bisection.

### 4.2 Vertex Pipeline, Native VBO Fetch & Batching (`tnl`, `mga`, `sgx`, `parhelia`)
- **Zero-copy native VBO fetch**: Fetch static vertex buffers directly from GPU-resident GEM BOs (`mga 6a8e150`, `sgx 9b0f1c45`) instead of re-copying into transient staging buffers every frame.
- **Dynamic attribute trimming**: Omit fog, specular, and unused texcoord slots from the hardware vertex format when disabled (`mga 6a74f8c`).
- **Share T&L across multi-draw & group by batch-break rules**: Share one pipeline validation across consecutive non-indexed draws (`tnl 39b3921`); extend draw batches only across compatible primitive/object types (`sgx c4616d05`) and respect hardware overlap/drain rules (`parhelia e588c15`, `6bed148`); pack two `uint16_t` sequential indices per 32-bit store (`sgx 0bc53446`).

### 4.3 Shader Compiler, Variant Caching & Register Metadata (`sgx`, `usse-cc`, `parhelia`)
- **Last-variant fast-path cache & uniform generation counters**: Cache the last matched shader variant key (`sgx dfda8085`) and skip uniform buffer comparison/re-upload when the client's uniform generation counter is unchanged (`sgx 3c27f411`, `3ed4a83e`).
- **Explicit resource metadata on compiled IR**: Every compiled `GfxIr` shader must export exact `temp_count`, `in_count`, `out_count`, and `sampler_mask` (missing temp-register allocation broke `SMP` on SGX) so backends allocate exact hardware register slots.
- **Explicit `GL_REPLACE` vs vertex-color gating**: Keep `has_color` and `modulate_tex` orthogonal in `FixedFuncKey` (`parhelia 3f72743`, `90a0ed0`).

### 4.4 Memory Management, Alignment & Submission Robustness (`drm/mga`, `drm/tga`, `drm/impact`, `sgx`)
- **Clean-shadow eviction & non-stalling transient allocs**: Retain system-RAM shadow copies of read-only VRAM textures/VBOs and evict clean-shadowed BOs first under VRAM pressure with zero readback (`drm/mga af5a0c4`, `311751e`); fail fast on transient VBO allocation rather than stalling on compaction (`drm/mga a5c866a`).
- **Pitch alignment & tiling/twiddling in `GpuCaps`**: Encode hardware pitch alignment constraints (e.g. 32-pixel pitch multiples on MGA `362bf1f`) and tiled/twiddled texture partial-blit support (`sgx 981e2d8a`) directly in `gpu/core/` surface descriptors.
- **Bounded submissions & progress-aware hang checks**: Split oversized command buffers (`impact 0ac780c`), emit explicit compiler/memory barriers between MMIO engine stores on x86 (`drm/tga a257014`), and check forward progress in the ring/primary list before declaring a GPU hang (`drm/mga cf4b896`).

---

## 5. Unified USB Stack (`usb/`: OHCI, UHCI, EHCI + USB Hub + HID)

- **Shared USB Core (`usb/core/usb.h`, `usb/core/usb_core.cc`)**:
  - HCD-agnostic `UsbHcd` interface (`port_reset`, `control_xfer`, `intr_in`) with full little-endian wire conversion (`abi::cpu_to_le16`/`le32`) so the same code runs on both little-endian (`x86`/`x86_64`/`aarch64`/`riscv64`) and big-endian (`ppc` Mac99 PowerMac).
  - Shared root-port + recursive **USB Hub** (`class 0x09`, depth-limited to 2) enumeration (`GET_DESCRIPTOR`, `SET_ADDRESS`, `SET_CONFIGURATION`, `SET_PROTOCOL(Boot)`, `SET_IDLE(0)`).
- **Host Controller Drivers (`usb/hcd/`)**:
  - **OHCI 1.0a (`ohci.cc`, `prog_if=0x10`)**: single 4 KiB DMA page (256 B HCCA + Control/Periodic EDs + 40 TDs + buffers), SMM ownership handoff (`OCR`), SOF-frame-bounded polling. Targets Apple Mac99 KeyLargo (`106b:0019`/`003f`), QEMU `pci-ohci`, and NVIDIA nForce3 (`10de:00e7`).
  - **UHCI 1.1 (`uhci.cc`, `prog_if=0x00`)**: BAR4 I/O port driver (with PCI `LEGSUP` legacy SMI disable in `kern/main.cc`), 8 KiB DMA (4 KiB 1024-entry Frame List + QH/TDs), frame-counter-bounded polling. Targets Intel PIIX3/PIIX4/ICH9.
  - **EHCI 1.0 (`ehci.cc`, `prog_if=0x20`)**: single 4 KiB DMA page, permanent `H=1` reclamation head QH + Async Advance Doorbell (`IAAD`/`IAA`) unlinking with post-IAA token re-read so boundary completions are never dropped. Targets QEMU `usb-ehci`/`ich9-usb-ehci1` and NVIDIA nForce3 (`10de:00e8`).
- **USB HID Class Bridge (`usb/core/usb_hid.{h,cc}`)**:
  - Shared Boot Keyboard (8-byte report) + Boot Mouse (3/4-byte report) driver plugged into `hid-srv` via `hid/drivers/probe.cc`.
  - Verified on `x86_64` QEMU with real monitor `sendkey` + `mouse_move`/`mouse_button` events: **3/3 PASS** (`ohci-usb`, `uhci-usb` with USB Hub Port 2.1, `ehci-usb` — all reporting `kbd_q=2 mouse_q=4`).

---

## 6. Audio Subsystem (`snd/`: Intel HDA + USB Audio Class 1.0)

- **Audio ABI & Server (`include/abi/audio.h`, `snd/snd-srv/`, described in `docs/sound.md`)**:
  - Isolated user-space `snd-srv` serving `/dev/snd/pcmC<N>D0p`, `/dev/snd/controlC<N>`, `/dev/snd/seq` and `/dev/snd/opl3`. Every open of the playback device is a stream with a format of its own.
  - A stream plays from its own ring by DMA, without a copy, as long as the card has a free hardware stream; the server only mixes when it has none, or for a format or volume that the hardware lacks.
  - Each program that opens `/dev/snd/opl3` has an FM chip: the real one if it is free, else an emulated one.
- **Intel HDA Driver (`snd/drivers/hda/driver.cc`, PCI `cls=04:03`, BAR0 16 KiB MMIO)**:
  - Full CORB/RIRB 256-entry codec command ring (with `RIRBSTS` ack), AFG/DAC/Pin Complex widget graph discovery, EAPD + amp unmute, hardware volume control, and Output Stream 0 (`OSD0`) 2 × 4 KiB BDL circular DMA ring (`48 kHz` `16-bit` stereo).
- **USB Audio Class 1.0 Driver (`snd/drivers/usb-audio/driver.cc` + OHCI/UHCI `isoc_out`)**:
  - Targets both **C-Media CM6501** (on bare-metal nForce3 OHCI) and QEMU `usb-audio`.
  - Parses UAC1 Format Type I + AudioStreaming descriptors, selects alternate setting (`SET_INTERFACE`), programs sample rate (`SET_CUR`), and streams 1 ms PCM packets over **OHCI IsoTD** (`usb/hcd/ohci.cc`) or **UHCI IsoTD** (`usb/hcd/uhci.cc`).
- **Verification (`x86_64` QEMU with `-audiodev wav`)**:
  - **Intel HDA**: `drv=intel-hda hw=1 rate=48000 ch=2 bits=16 vol=80 frames=2048`, WAV capture verified real non-zero PCM waveform (`peak=3464`) — **PASS**.
  - **USB Audio (OHCI + `usb-audio`)**: `drv=usb-audio hw=1 rate=48000 ch=2 bits=16 vol=80 frames=2048`, WAV capture verified real non-zero PCM waveform (`nonzero_samples=3840`, `peak=9036`) — **PASS**.

---

## 7. Storage Updates: Class-Based AHCI & Native PATA/IDE (`blk/drivers/pata/`)

- **Class-Based AHCI Discovery (`blk/drivers/probe.cc`)**:
  - Extended PCI storage probing to match any vendor's AHCI controller by PCI class (`cls=01:06`, e.g. Intel ICH9, JMicron JMB363 `197b:2363`) in Pass 1 alongside VirtIO-blk and NVMe (`cls=01:08`), with `/dev/pci` buffer enlarged to 2 KiB for multi-bridge boards.
- **Native PATA / IDE Driver (`blk/drivers/pata/driver.cc`, PCI `cls=01:01`)**:
  - Supports compatibility (`0x1F0`/`0x170`) and PCI native-mode channels, `IDENTIFY DEVICE` across Primary/Secondary Master/Slave (skipping ATAPI optical drives and preferring non-FAT data disks over a read-only UEFI FAT ESP), LBA28 + LBA48 addressing, **zero-copy Bus Master IDE (BMIDE BAR4) DMA** (`io_direct_batch` + single-sector DMA), and automatic PIO fallback.
  - Verified on `x86_64` QEMU: both **PATA BMIDE DMA** (`if=ide,index=1`) and **AHCI** (`ich9-ahci`) mounted `/fs`, persisted file writes to raw disk images, and read them back cleanly (**PASS**). `/fs` (KPFS) has since been removed: `scripts/test.sh` checks persistence on AHCI and NVMe through `/ext2/persist`, followed by a host `e2fsck`.

---

## 8. Unified SCSI Mid-Layer & 4 Native SCSI HBA Drivers (`blk/scsi/`)

- **Shared SCSI CDB Mid-Layer (`blk/scsi/scsi.h`, `blk/scsi/scsi_core.cc`)**:
  - HBA-agnostic `ScsiHba` interface (`exec_cdb(hba, ring, target, lun, cdb, cdb_len, dir, buf, buf_len, out_status)`) that attaches any SCSI HBA directly to `blk-srv` as a `BlkDev`.
  - Automatic SCSI bus scan across targets (`0..max_targets-1`, skipping `host_id`): `INQUIRY` (36 B, filtering for Direct-Access Block Devices `PDT=0x00`), `TEST UNIT READY` + automatic `CHECK CONDITION` → `REQUEST SENSE` (18 B) Unit Attention clearing, `READ CAPACITY(10)` (big-endian `last_lba` / `block_size`), and `READ(10)` / `WRITE(10)`.
  - Fixed multi-page client SHM mapping in `blk/blk-srv/main.cc` (`kShmMap` with `len = 0` and 256 KiB slot stride) so `ext2-srv` multi-page buffer caches work seamlessly with both zero-copy (`io_direct_batch`) and CDB-backed (`read_sector`/`write_sector`) block drivers.
- **4 Native SCSI HBA Drivers (`blk/scsi/`, wired into `blk/drivers/probe.cc` and `kern/main.cc` PCI BAR1 MMIO mapping)**:
  1. **`virtio-scsi-pci` (`blk/scsi/virtio_scsi.cc`, `1af4:1048` / `1af4:1004`)**: VirtIO 1.0 modern PCI transport (`requestq` vq 2, 16-KiB DMA ring + `VirtioScsiReqHeader` / `VirtioScsiRespHeader` + 4 KiB bounce buffer, `io_direct_batch`-free clean CDB dispatch).
  2. **Classic ESP / NCR 53C9x (`blk/scsi/esp.cc`, AMD Am53C974 / Tekram DC-390 `1022:2020`, BAR0 I/O)**: Full classic ESP state machine (`SELECT_ATN` + `IDENTIFY`, PIO FIFO for CDB/status/msg, PCI Bus Master DMA for `DATA_IN`/`DATA_OUT` transfers via `0x40..0x5F` DMA engine).
  3. **Symbios Logic / NCR 53C8xx (`blk/scsi/lsi53c8xx.cc`, 53C810 / 53C875 / 53C895A, PCI vendor `0x1000`, BAR1 MMIO)**: Endian-clean SCRIPTS DMA engine with dynamic phase-dispatch loop (`JUMP WHEN DATA_IN/OUT / STATUS / MSG_IN`) and full **Disconnect / Reselect** (`0x04` Disconnect → `WAIT DISCONNECT` → `WAIT RESELECT` → `IDENTIFY` → resume) for asynchronous disk I/O; explicit `DMODE (0x38) = 0x00` (PCI Memory space for both DMA source & destination) and `DCNTL (0x3B) = 0x01`.
  4. **Adaptec AHA-2940 / AIC-78xx (`blk/scsi/aic7xxx.cc`, PCI vendors `0x9004` / `0x9005`, BAR1 MMIO)**: Sequencer pause/reset (`HCNTRL` / `SEQCTL`), SCSI bus arbitration/selection (`SCSISEQ`), phase-driven PIO state machine (`SSTAT1` / `SCSIDATL` / `SXFRCTL0`) targeting real Adaptec AHA-2940 / AIC-7850/7870/7880/789x hardware.
- **Verification (`x86_64` QEMU + `ppc` big-endian build)**:
  - Both `x86_64` and `ppc` compile cleanly with `-Wall -Wextra -Werror`.
  - Live `x86_64` QEMU end-to-end persistence tests (boot the former `/fs/etc/motd`, now `/ext2/etc/motd`, mount `ext2`, write marker file, `cat` readback, `sync`, verify bytes persisted in raw host disk image): **3/3 PASS** (`virtio-scsi-pci`, `am53c974`, `lsi53c895a`).

---

## 9. `rivr` Compiler Sub-Project & All-6-Arch `krnl` Syscall Port (`rivr/`)

- **Git Submodule**: Added `https://github.com/rxrbln/rivr` as a git submodule at `rivr/`.
- **6 Native `*-krnl` Compiler Targets (`rivr/codegen/`, wired in `Makefile` via `RIVR_TARGET`)**:
  - **`x86-64-krnl`** (`x86_64`, ELF64 LE, `baseAddr = 0x1000000000`, `pageSize = 4096`, `int $0x80` `RAX=1 RDI=ring RSI=flags`).
  - **`rv64-krnl`** (`riscv64`, ELF64 LE, `baseAddr = 0x1000000000`, `pageSize = 4096`, `ecall` `a7=1 a0=ring a1=flags`).
  - **`arm64-krnl`** (`aarch64`, ELF64 LE, `baseAddr = 0x1000000000`, `pageSize = 4096`, `svc #0` `x8=1 x0=ring x1=flags`).
  - **`i386-krnl`** (`x86`, ELF32 LE, `baseAddr = 0x10000000`, `pageSize = 4096`, `int $0x80` `eax=1 ebx=ring ecx=flags`).
  - **`ppc-krnl`** (`ppc`, ELF32 BE, `baseAddr = 0x10000000`, `pageSize = 4096`, `sc` `r0=1 r3=ring r4=flags`, raw `sc` without Linux `cr0.SO` negation).
  - **`mips64-krnl`** (`mips64`, ELF64 BE, `baseAddr = 0x1000000000`, `pageSize = 4096`, `syscall` `$v0=1 $a0=ring $a1=flags`, raw `syscall` without Linux `$a3` negation).
  - Every `*-krnl` target emits a self-contained `_start` stub that invokes `main()`, zeroes a 64-byte-aligned 1344-byte `abi::IoRing` on the stack, populates `kExit` (`opcode = 5`, `op_flags = exit_code`), and invokes the architecture's `kRingEnter` trap.
  - `rivr/comp/compile.cc`: Resolves `-krnl` target imports against `rivr/lib/krnl/` before default Linux `rivr/lib/`, keeping all existing Linux/macOS targets untouched.
- **Shared `krnl` IoRing Runtime (`rivr/lib/sys/krnl.rv` + 6 thin `lib/sys/*-krnl.rv` wrappers + `rivr/lib/krnl/std/{io,sys}.rv`)**:
  - Single portable `KrnlSqe` (64 B) / `KrnlCqe` (16 B) / `KrnlRing` (1344 B) implementation shared across all 6 architectures (32-bit & 64-bit, LE & BE), with lazy `/dev/cons` open, 96 B inline IPC write chunking, `open`/`read`/`write`/`close`/`pipe`/`dup2`/`poll`, and `map`/`unmap`/`protect`/`alloc`/`free`/`exit`.
- **Full 6-Architecture Verification (`user/rivr/hello.rv`, built into both `/boot/hello_rivr` and `/ext2/bin/hello_rivr`)**:
  - `x86_64` (QEMU, 64-bit LE): `Hello from rivr on krnl!` / `rivr printf OK: bits=64 sum(1..10)=55 sizeof(KrnlRing)=1344`, `exit=0` — **PASS**
  - `riscv64` (QEMU, 64-bit LE): `Hello from rivr on krnl!` / `rivr printf OK: bits=64 sum(1..10)=55 sizeof(KrnlRing)=1344`, `exit=0` — **PASS**
  - `aarch64` (QEMU, 64-bit LE): `Hello from rivr on krnl!` / `rivr printf OK: bits=64 sum(1..10)=55 sizeof(KrnlRing)=1344`, `exit=0` — **PASS**
  - `x86` (QEMU, 32-bit LE): `Hello from rivr on krnl!` / `rivr printf OK: bits=32 sum(1..10)=55 sizeof(KrnlRing)=1344`, `exit=0` — **PASS**
  - `ppc` (QEMU Mac99, 32-bit BE): `Hello from rivr on krnl!` / `rivr printf OK: bits=32 sum(1..10)=55 sizeof(KrnlRing)=1344`, `exit=0` — **PASS**
  - `mips64` (gxemul SGI IP32, 64-bit BE): `Hello from rivr on krnl!` / `rivr printf OK: bits=64 sum(1..10)=55 sizeof(KrnlRing)=1344`, `exit=0` — **PASS**
- **33 POSIX User Tools Replaced with `rivr/tests/tools/*.rv`**:
  - Replaced `user/ext2bin/` C++ implementations in `Makefile` (`RIVR_TOOLS`, compiled with `-Os`) with 33 native `rivr/tests/tools/*.rv` utilities: `cat`, `chmod`, `cp`, `cut`, `du`, `echo`, `ed`, `false`, `find`, `grep`, `head`, `hexdump`, `kill`, `ln`, `ls`, `mkdir`, `mv`, `rm`, `rmdir`, `sleep`, `sort`, `stat`, `sync`, `tail`, `tar`, `tee`, `touch`, `tr`, `tree`, `true`, `uname`, `uniq`, `wc` (retaining 13 `krnl`-specific `/proc`/`/net`/`/dev/pci` utilities in `user/ext2bin/`).
  - Upgraded `kern/main.cc` `spawn_elf_bytes()` to allocate a 16 KiB (4-page) user stack, lay out a standard SysV `argc`/`argv` initial stack frame, and enlarge `g_elf_stage` (and `user/sh/main.cc` ELF load cap) to 160 KiB; bumped `ext2.img` to 4 MiB (`disk.img` to 5 MiB).
  - Extended `rivr/lib/sys/krnl.rv` with lazy 4 KiB SHM I/O, per-fd offset & `kStat`-backed file size/EOF tracking, pipe-aware `stdout`/`stderr` fallback to `/dev/cons`, 3-SQE `krnl_readfile` / `krnl_writefile` (`kOpen` → `kRead`/`kWrite(SHM)` → `kClose` in one `sys_ring_enter`, with >2048 B streaming fallback), and 4-SQE `krnl_ctl_query` (`kOpen(RW)` → `kWrite` → `kRead(SHM)` → `kClose`).
  - **Generic Linked IPC Batching (`open -> (read|write)* -> close` in one round-trip)** (`include/abi/ring.h`, `kern/main.cc`, `fs/ext2-srv/main.cc`): No special-case `readfile`/`writefile` opcodes — `try_linked_ipc_batch()` in `handle_ring_enter()` enqueues an entire linked `kOpen -> (kRead|kWrite)* -> kClose` SQE chain (up to 8 ops) as standard `IpcMsg`s tagged with `kIpcFlagLink` / `kIpcFlagLastFid` (`msg.reserved` bits 16–17) into a batch-capable server's queue (`kServe` `op_flags` bit 1, enabled on `ext2-srv`) in one go. The server drains the whole chain in a single wakeup (tracking `chain_fid` / `chain_err`) and the kernel wakes the client once when all replies complete, delivering exact `reply_status` byte counts for every CQE. This accelerates 3-SQE `readfile`/`writefile`, 3-SQE `.ctl` writes (`chmod`/`ln -s`/`sync`), and 4-SQE `krnl_ctl_query` (`stat`/`ln`/`touch`) to 1 client↔server round-trip each.
  - Added portable `std.io::readfile` / `std.io::writefile` in `rivr/lib/std/io.rv` (with native batched `krnl` override in `rivr/lib/krnl/std/io.rv`) and wired fast paths directly into `rivr/tests/tools/{cat,wc,cp,ed,uptime}.rv` (`cat`/`wc` 1-IPC small-file read, `cp` 2-IPC small-file copy via `readfile` + `writefile`, `ed` 1-IPC small-file write, `uptime` `/proc/*` `readfile`).
  - Wired all 6 feature-parity hooks in `rivr/lib/krnl/std/{fs,sys,proc,io}.rv` + per-target `KRNL_ARCH` in `rivr/lib/sys/*-krnl.rv`:
    1. `ln -s` / `ln` (`symlink` & hard `link` via `/ext2/.ctl`),
    2. `chmod` (real ext2 permissions via `/ext2/.ctl`),
    3. `sync` (batched `krnl_writefile` to `/ext2/.ctl`),
    4. `stat` / `touch` (real `mode`, `nlink`, `size`, `mtime` via batched 4-SQE `krnl_ctl_query` to `/ext2/.ctl`),
    5. `uname -m` (exact per-arch `KRNL_ARCH`: `x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `mips64`),
    6. `find -exec` (real `std.proc::spawn()` via `kSpawnElfBuf` + `kWait`).
  - **Verification**: 5/5 upstream `rivr` host test suites (`cat`, `wc`, `cp`, `ed`, `uptime`) **PASS**; live `x86_64` QEMU verified 14/14 core Unix tools, 6/6 parity features, and batched `readfile`/`writefile` end-to-end (`cat`, `wc`, `cp /ext2/etc/hello.txt /ext2/etc/copy.txt`, `cat`/`wc`/`stat` on `copy.txt` → `27` bytes, `0 5 27`) — all **PASS**.

---

## 10. Multi-Filesystem Suite (`ext2`/`ext4`, `FAT32`, `ISO 9660`, `VirtIO-9P`) & Security/Perf Hardening

- **Root file systems and firmware**: `/ext2` (ext2-srv: the volume that `root=` names, or an empty in-memory volume), volumes mounted on request ([docs/mounting.md](docs/mounting.md)), `/nfs` and the boot modules in `/boot` hold all files. init starts ext2-srv at every boot. The former KPFS (`/fs`, fs-srv in raw sectors 64-2000 of `/dev/blk0`) and the USTAR archive at the start of the disk image are gone; `motd`, `rc`, fonts and cursor live in `/ext2/etc`. Drivers load firmware from `/nfs/firmware/<vendor>/` first, then `/lib/firmware/<vendor>/` (amd-gcn, matrox-mga). `syslogd [file]` is started by hand only, writes `/dev/klog` to `/ext2/var/log/syslog` by default and fails if the directory is missing; `/nfs/...` serves machines without a krnl disk.
- **Full `ext2` + Shared `ext4` Server (`fs/ext2-srv/main.cc`, mounted at `/ext2`)**:
  - **Variable Block Sizes & Multi-Group Support**: Full support for 1 KiB, 2 KiB, and 4 KiB filesystems (`gd_raw[4096]`, dynamic `cache_slot_count = 16384 / block_size`), multiple block groups (per-group bitmap & inode table indexing, dynamic descriptor sizes).
  - **Write-Back Dirty Block Cache & Performance**: Deferred write-back block cache (`cache_dirty[]`, `sb_gd_dirty` flushed on `fsync_all()` / `.ctl sync`), persistent `/dev/rtc` fd (eliminating per-write IPC overhead), and per-`client_id` `ClientChain g_chains[16]` for concurrent linked IPC batching (`op_flags=3`).
  - **Shared `ext4` Support**: Seamless detection of `EXT4_EXTENTS_FL` (`0x80000`), `0xF30A` extent headers, 256-byte inodes (`s_inode_size`), and 64-byte group descriptors (`desc_size = 64` with high 32-bit block addresses). Supports extent tree read, write, automatic depth-0 → depth-1 promotion, extent freeing on truncate/unlink, and extent-backed `kOpen(O_CREAT)` / `kMkdir`.
  - **POSIX Correctness & Hardening**: `OpenFid::writable` + `S_ISREG` checks, `.` / `..` unlink/rename rejection, proper `kRename` target `free_inode_blocks` / `nlink` / dir-empty checks, `client_uid` permission checks, and strict SHM/inline payload bounds validation.
  - **Verification (`x86_64` QEMU)**:
    - 1 KiB `ext2` (`cp`, `mv`, `ln`, `chmod 0751`, `sync`, `stat`, `rm`, `cat`) — **PASS**.
    - 4 KiB `ext2` (`mke2fs -t ext2 -b 4096`: `cat`, `cp`, `sync`, `cat`, `stat`) — **PASS**.
    - 4 KiB `ext4` (`mke2fs -t ext4 -b 4096`: `mkdir`, 42 KiB ELF `cp` across 11 × 4K extent blocks, `sync`, `stat`, `exec /ext2/ext4dir/uname_copy uname -m` → `x86_64` `exit=0`, `rm`) — **PASS**.
- **FAT32 + VFAT LFN Server (`fs/fat-srv/main.cc`, mounted on request)**:
  - Full read/write FAT32 server with VFAT Long File Name (LFN) UCS-2 decode/encode, 8.3 short-name generation + checksum, cluster chain allocation/freeing, a write-back sector cache sized by the memory, `.ctl sync`, and linked IPC batching (`op_flags=3`).
  - **Verification (`x86_64` QEMU, real FAT32 partition `/dev/blk0p3`)**: `mkdir /fat/LongDirName`, `cp`, `ls`, `cat`, `mv` to `/fat/RenamedLong.txt`, `stat`, `rm`, `rmdir` — **PASS**.
- **ISO 9660 + Rock Ridge Server (`fs/iso9660-srv/main.cc`, mounted on request)**:
  - Read-only ISO 9660 server with Primary Volume Descriptor parsing, the Rock Ridge fields `NM` (names), `PX` (mode, owner), `SL` (links), `TF` (times), `SP` and `CE`, 8-slot 2 KiB block cache, and linked IPC batching (`op_flags=3`).
  - **Verification (`x86_64` QEMU, real `xorriso -as mkisofs -R` partition `/dev/blk0p4`)**: `ls /iso`, `ls /iso/docs`, `cat /iso/docs/HelloRockRidge.txt`, `stat` — **PASS**.
- **VirtIO-9P / 9P2000.L Host-Share Server (`fs/p9-srv/main.cc`, mounted at `/host`)**:
  - Native VirtIO 1.0 Modern PCI transport (`1af4:1009` / `1af4:1049`, whitelisted in `kern/main.cc` for `kCapBlk`) and 9P2000.L client (`Tversion`, `Tattach`, `Twalk`, `Tlopen`, `Tlcreate`, `Tread`, `Twrite`, `Treaddir`, `Tgetattr`, `Tmkdir`, `Tunlinkat`, `Trenameat`, `Tclunk`) with linked IPC batching (`op_flags=3`).
  - **Verification (`x86_64` QEMU, `-device virtio-9p-pci,mount_tag=host`)**: `ls /host`, `cat`, `mkdir`, `cp`, `mv`, `stat`, `rmdir`, and verified host-side file contents persisted directly on Linux host — **PASS**.
- **Codebase Security, Bug & Performance Hardening**:
  - **Kernel & IPC (`kern/main.cc`, `kern/elf.cc`)**: Fixed all 8 Critical and High audit findings — pinned `IoRing` always enforces `abi::kRingMask` + `sq_tail_snap` + `processed < abi::kRingCapacity`; rejected duplicate `kShmMap` and added VA bounds + `pinned_ring_ptr` invalidation; Core 1 `kShmMap` atomic CAS retain; `try_linked_ipc_batch` queue capacity check + `reap_task` batch/chain state cleanup; `cleanup_task_services` wakes blocked single & batch clients with `kErrReset`; `handle_dma_alloc` SHM access & bounds checks; `kSigAction` user VA bounds; ELF `e_machine` validation (`host_elf_machine()`) + `DT_RELA`/`DT_REL` overflow guard.
  - **Memory & Allocator Performance (`kern/pmm.{h,cc}`, `kern/mem.cc`)**: Upgraded PMM `refcnt_` to 16-bit and added `next_hint_` next-fit allocator with `__builtin_ctz`; upgraded `memset`/`memcpy` to word-wide `uintptr_t` loops.
  - **Servers & Drivers (`fs/*`, `blk/*`, `snd/*`, `net/*`, `gpu/*`)**: Enforced `off <= 4096 && len <= 4096 - off` SHM bounds and 104-byte inline `msg.data` clamps across all servers; fixed `blk-srv` `has_pending_msg` drop bug, `fb-srv` `kCsSubmit` wraparound & `kGemCreate` overflow, `scsi_core` 16-bit sector count truncation & bounds, `aic7xxx` `SPIORDY` timeout, and `net-srv` `my_ip` / TCP length guards.
  - **`rivr` & Per-Arch Disk Images (`Makefile`, `rivr/`)**: Moved disk images to per-arch `build/$(ARCH)/disk.img`; fixed `g_krnl_fd_opened[32]` in `rivr/lib/sys/krnl.rv` (preventing `fd=1`/`fd=2` regular file writes from being misrouted as `stdout`) and `O_APPEND` offset init; added `std.sys::OS_NAME` (`"krnl"` on `krnl` targets so `uname -o` reports `krnl`).
  - **Full 6-Arch Build & Live Boot Verification**: All 6 architectures (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `mips64`) build cleanly with `-Wall -Wextra -Werror` and boot live (QEMU / `gxemul`) — **6/6 PASS**.

---

## 11. N-Core SMP Scaling, Networking (RTL8139 / e1000e / Sliding-Window TCP), APM/GPT/NVMe Storage & GL 1.4/1.5 + Matrox G400 Wiring

- **N-Core Shared-Nothing SMP Scheduler (`kern/main.cc`)**:
  - Extended `CpuRunq g_cpus[hal::kMaxCpus]` with per-CPU alternating 2-slot U-mode runqueues (`tasks[2]`), lock-free SPSC `from_cpu` completion/pipe rings, per-CPU `RemoteExitRecord`, `worker_wait_next_task()`, `handle_worker_ring_enter()`, and worker fault isolation across all secondary cores `2..N-1` (zero lock contention on Core 0).
  - Updated `kSetAffinity` to accept all online CPUs in `g_online_cpu_mask`, generalized `handle_spawn()` and `handle_wait()` to dispatch and reap tasks on any online core `0..N-1`, and expanded `/proc/cpuinfo` to report per-CPU ticks, switches, syscalls, tasks run, and IPI counts.
  - **Verification**: 4-core `x86_64` QEMU (`-smp 4`): `[smp] online_cpus=4 mask=0xf ipi_all=OK` — **PASS**.
- **Realtek RTL8139, Intel e1000e, 3Com 3c905C/3c905B & Sliding-Window TCP (`net/drivers/rtl8139/driver.cc`, `net/drivers/3c90x/driver.cc`, `net/drivers/probe.cc`, `net/net-srv/main.cc`)**:
  - Implemented native DMA-backed Realtek RTL8139 (`10ec:8139`) driver over architecture-independent BAR1 MMIO (8 KiB + 16 + 1500 RX ring, 4 round-robin TX DMA descriptors), wired Intel e1000e (`8086:10d3`, 32 KiB MMIO mapping in `kern/main.cc`), and added native Bus-Master DMA **3Com 3c905C-TX-M / 3c905B (Cyclone/Tornado, `10b7:9200`/`9055`/`9058`/`905a`/`9201`/`9805`)** driver over BAR1 MMIO with 16-byte Type-1 DPD (TX) and 8-entry circular UPD (RX) descriptor rings, EEPROM/Window-2 MAC read, and `DnPoll`/`UpPoll`.
  - Upgraded `net-srv` TCP to 4 KiB per-connection RX buffers, dynamic advertised `rcv_wnd`, 1460-byte MSS segmentation, 3-attempt retransmit, duplicate/out-of-order sequence filtering, and clean FIN handling.
  - **Verification (`x86_64` QEMU)**: Both `-device rtl8139` and `-device e1000e` obtained DHCP leases (`10.0.2.15/24`), resolved DNS (`dns_rx=1 rcode=0`), and passed TCP loopback/listen suites — **2/2 PASS**.
- **Apple Partition Map (APM), Full Multi-Sector GPT, EBR Extended Partitions & NVMe (`blk/blk-srv/main.cc`)**:
  - Expanded partition support to 16 partitions (`/dev/blk0p1..p16`) plus human-readable `/dev/blk0.parts` table (`scheme=APM|GPT|MBR`).
  - Added full **Apple Partition Map (APM)** parser (`"ER"` Driver Descriptor Map with big-endian `sbBlkSize` 512/2048 + `"PM"` entries with `pmPyPartStart`/`pmPartBlkCnt`/`pmParType` scaling), multi-sector **GPT** parser (up to 128 entries across multiple sectors with GUID type labels), and **MBR + EBR** extended/logical chain parser.
  - **Verification (`x86_64` QEMU)**: **NVMe PCIe** (`-device nvme`), **Apple Partition Map** (3 partitions: `Apple_partition_map`, `Apple_Bootstrap`, `Apple_UNIX_SVR2`), and **6-partition multi-sector GPT** — **3/3 PASS**.
- **OpenGL 1.4 / 1.5 & Matrox G400 Hardware Wiring (`include/abi/drm.h`, `gpu/gl/{gl.h,gl_ctx.cc}`, `gpu/drivers/matrox-mga/driver.cc`, `user/gldemo/main.cc`)**:
  - Implemented GL 1.4 (`glBlendFuncSeparate`, `GL_COLOR_SUM` + `glSecondaryColor3f/3fv/Pointer`, `glFogCoordf/fv/Pointer`, `glMultiDrawArrays`/`glMultiDrawElements`, `glPointParameterf/fv`, `GL_MIRRORED_REPEAT`, `GL_INCR_WRAP`/`GL_DECR_WRAP`) and GL 1.5 (`glIsBuffer`, `glGetBufferSubData`, `glGetBufferParameteriv`, `GL_SAMPLES_PASSED` occlusion queries `glGenQueries`/`glBeginQuery`/`glEndQuery`/`glGetQueryObjectiv/uiv`, `GL_VERSION` = `"1.5 krnl-gl"`).
  - Wired extended 3D hardware state flags in `include/abi/drm.h` directly to Matrox G400 registers in `gpu/drivers/matrox-mga/driver.cc`: all 7 hardware `DWGCTL` Z-compare modes (`GL_ALWAYS`..`GL_GEQUAL`), extended `ALPHACTRL` blend factors (`DST_ALPHA`, `ONE_MINUS_DST_ALPHA`, `ONE_MINUS_DST_COLOR`, `ONE_MINUS_SRC_COLOR`), `TEXCTL` U/V clamp bits, `TEXFILTER` bilinear vs nearest, G400 `TDualStage0/1` `GL_MODULATE`/`GL_ADD`/`GL_RGB_SCALE=2.0`, and `GL_MIRRORED_REPEAT` UV folding with dirty-state invalidation.
- **Full 6-Arch Build & Live Boot Verification**: All 6 architectures (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `mips64`) compiled cleanly with `-Wall -Wextra -Werror` and live-booted to `[sh] exit 0` — **6/6 PASS**.

---

## 12. Apple SunGEM NIC, ACPI/CUDA Poweroff & Reboot, PCI MSI, HFS+ Server & 7th Architecture (`ppc64` / PowerPC 970)

- **Apple SunGEM Ethernet (`net/drivers/sungem/driver.cc`)**:
  - Native Bus-Master DMA driver for Apple UniNorth / K2 SunGEM (`106b:0021`, `0032`, `004c`) over 32 KiB BAR0 MMIO with 16-byte 32-entry GEM TX/RX descriptor rings, Open Firmware MAC preservation, and IRQ claim/ack.
- **ACPI Poweroff/Reboot (`/dev/power`) & PCI MSI/MSI-X (`kern/main.cc`, `include/hal/hal.h`, `hal/x86_64/efi/hal.cc`, `hal/common/ieee1275.h`)**:
  - Added `hal::HalOps::reboot` (x86_64 PCI `0xCF9` + 8042 `0xFE` + triple-fault fallback; PowerMac CUDA `0x11` reset), ACPI PM1a_CNT S5 `shutdown()`, and privileged `/dev/power` (`poweroff`/`halt`/`reboot`/`reset`).
  - Generalized PCI capability walking in `kern/main.cc` to detect MSI (`0x05`) and MSI-X (`0x11`) capabilities across all PCI devices and report them in `/dev/pci`.
- **HFS+ / HFSX Read-Only Filesystem Server (`fs/hfs-srv/main.cc`, mounted on request)**:
  - Parses big-endian HFS+ Volume Header (`"H+"`/`"HX"` at LBA 2), Catalog B-Tree Header & Leaf node linked lists, UTF-16BE filenames, folder/file records, and 8-extent data forks; supports batched linked IPC (`op_flags=3`).
  - Bumped `kMaxBootModules` from 32 to 48 in `include/hal/hal.h`.
  - **Verification (`x86_64` QEMU, real Apple Partition Map disk with `Apple_HFS` partition)**: `/dev/blk0.parts` reported `scheme=APM`, `hfs-srv` auto-mounted `/dev/blk0p2`, `cat /hfs/.ctl` → `hfs+ bsz=4096 blocks=256`, `ls /hfs` → `System/`, `cat /hfs/System/HelloMac.txt` → `Hello from HFS+ on Apple Partition Map!` — **PASS**.
- **Shared IEEE 1275 Open Firmware Glue (`hal/common/ieee1275.h`) & `ppc64` (PowerPC 970 / G5) Port (`hal/ppc64/mac99/`, `rivr` `ppc64-krnl`)**:
  - Factored shared Mac99 IEEE 1275 / KeyLargo ESCC Z8530 serial / UniNorth PCI / CUDA poweroff & reboot glue into `hal/common/ieee1275.h`, shared cleanly between `hal/ppc/mac99/` (32-bit G4) and `hal/ppc64/mac99/` (64-bit G5 / PowerPC 970).
  - Implemented 64-bit Big-Endian ELFv2 `hal/ppc64/mac99/{start.S,trap.S,hal.cc,linker.ld}`: 64-bit Real-Mode kernel + 64-bit Translated User-Mode via PowerPC 970 SLB (`slbia`/`slbmte`) and 256 KiB Book-S 64-bit Hashed Page Table (`g_htab`, `SDR1`), ELFv2 TOC (`r2`) & global entry (`r12`) handoff, and `rfid` trap return.
  - Added `ppc64-krnl` target to `rivr` (`rivr/codegen/ppc/emit.cc`, `rivr/codegen/cpu.cc`, `rivr/lib/sys/ppc64-krnl.rv`) with 64-bit ELFv2 TOC setup and 64-bit `rldicr` stack alignment; all 33 `rivr` POSIX tools build cleanly for `ppc64`.
  - **Full 7-Arch Verification**: All **7/7 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`) build cleanly with `-Wall -Wextra -Werror`; live-boot verified `ppc64` on `qemu-system-ppc64 -machine mac99 -cpu 970` (`[kern] krnl booting on ppc64 (64-bit) / mac99`, `persistent-disk-ok`, `switches=3988`, `[sh] exit 0`, CUDA shutdown) as well as `ppc` and `x86_64` — **ALL PASS**.

---

## 13. 8th Architecture (`sparc64` / Sun UltraSPARC `sun4u`) & Native `rivr` Crypto + Networking Tools

- **`sparc64` (`sun4u` / Sun UltraSPARC-IIi) Port (`hal/sparc64/sun4u/{start.S,trap.S,hal.cc,linker.ld}`, `user/user32_8k.ld`, `rivr` `sparc64-krnl`)**:
  - **Native 8 KiB Hardware Pages**: UltraSPARC-IIi (`sun4u`) has a minimum hardware TLB page size of 8 KiB (`0x2000`). Parameterized `kern::Pmm::kPageSize`/`kPageShift` (`8192`/`13` on `__sparc__`, `4096`/`12` elsewhere), `kern/elf.cc`, `g_fork_page_buf`, and `usr::kShmStride` across all 12 user-space servers so SHM, ELF loading, and PMM allocations are natively 8 KiB-aligned.
  - **4 MiB Locked Kernel TLB & Split Kernel/User Register Windows**: `start.S` locks a 4 MiB Global+Privileged (`V|4M|L|CP|CV|P|W|G = 0x77`) identity TLB entry at `0x00400000..0x007FFFFF` and transitions from OpenBIOS's `0x40004000` VA to `0x00400000`. `trap.S` implements a 32 KiB SPARCv9 trap table (`%tba`) with fast IMMU/DMMU miss handlers (`g_pt_tte[16][512]` via `ASI 0x14`), `WSTATE.NORMAL=0` kernel spill/fill (`stx`/`ldx`) vs `WSTATE.NORMAL=1` user spill/fill (`ASI_AIUP 0x10`), full 320-byte 32-register `TrapFrame64` (`%g/%o/%l/%i` + `%tpc/%tnpc/%tstate/%y`), `%tick_cmpr` + `%asr21` (`CLEAR_SOFTINT`) PIL 14 preemption timer, `ta 0x6d` IoRing syscall ABI, and `cons-srv` U-mode Sabre PCI I/O 16550 UART (`0x1FE020003F8` with sub-page offset in `kern/main.cc`).
  - **User VA Layout (`0x10000000`, `user/user32_8k.ld`)**: Kept user ELFs in the low 32-bit VA window (`[0x10000000, 0x10400000)`) to satisfy Clang's SPARC64 `R_SPARC_HI22` relocations with 8 KiB section alignment for W^X.
  - **`rivr` `sparc64-krnl` Target**: Added `sparc64-krnl` backend (`rivr/codegen/sparc/{sparc.h,emit.cc}`, `rivr/codegen/{target.h,emit.cc,cpu.cc}`, `rivr/lib/sys/sparc64-krnl.rv`) emitting raw `ta 0x6d` IoRing syscalls at `baseAddr=0x10000000`, `pageSize=0x2000`.
  - **Live Verification (`qemu-system-sparc64 -machine sun4u -m 128M -nographic`)**: Booted all 85 tasks (`cons-srv` U-mode UART, `blk-srv`, `fs-srv`, `net-srv`, `tmpfs-srv`, `ext2-srv`, `devmgr`, `hid-srv`, `fb-srv`, `hello_rivr.elf`, `forktest`, `cowtest`, `threadtest`, `httpd`, `rshd`, `sh`) with `switches=5775, ipc_replies=4131, zero_copy=1160, timer_ticks=61` to `[sh] exit 0` — **PASS**.
- **Native `rivr` Crypto (`rivr/lib/std/crypto/chacha.rv`) & Networking Tools (`user/rivr/{cryptotest,httpget,nc,nslookup,ping,tftp}.rv`)**:
  - Implemented constant-time freestanding **RFC 8439 ChaCha20-Poly1305 AEAD** (`chacha20_block`, `chacha20_xor`, 5×26-bit limb `Poly1305`, `chacha20_poly1305_seal`/`open`) and **RFC 7748 X25519** Curve25519 ECDH (16×16-bit signed Montgomery ladder) in `rivr/lib/std/crypto/chacha.rv`.
  - Built 6 native `rivr` utilities installed into `/ext2/bin/` across all 8 architectures: `cryptotest` (27 KiB), `httpget` (19 KiB, Plan 9 `/net/tcp/clone`), `nc` (18 KiB, TCP/UDP clone), `nslookup` (14 KiB, `/net/dns`), `ping` (14 KiB, `/net/ping`), and `tftp` (14 KiB, `/net/tftp`).
  - Fixed `rivr/lib/sys/krnl.rv` SHM mapping VA to self-relative `image_base + 0x180000` (fixing 2 MiB user window compatibility on `x86_64` and `0x10000000` base on `sparc64`) and inline-to-SHM read fallback for `/net/*`.
  - **Live Verification (`x86_64` QEMU + `virtio-net-pci` + `disk.img`)**: `cryptotest` → `ChaCha20-Poly1305 RFC8439=PASS X25519 RFC7748=PASS`, `ping 10.0.2.2` → `icmp_echo_reply seq=1 ok`, `nslookup example.com` → `10.0.2.3 dns_rx=1 rcode=0`, `nc -u 127.0.0.1 9999 hello-rivr-nc` → `exit=0` — **ALL PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) + all 39 `rivr` tools build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

---

## 14. Dynamic Virtual Memory Manager (4-Level Page Tables, VMA Table, `mremap`, `madvise`, Demand-Paged File `mmap`)

- **Dynamic Multi-Level Page Table Allocation (`include/hal/hal.h`, `hal/x86_64/efi/hal.cc`, `kern/pmm.h`)**:
  - Added `alloc_pt_page`/`free_pt_page` callbacks to `hal::KernelCallbacks` and `aspace_query_page()` to `hal::HalOps`, and scaled 64-bit `kern::Pmm::kMaxPages` to `131072` (512 MiB at 4 KiB / 1 GiB at 8 KiB).
  - Upgraded `hal/x86_64/efi/hal.cc` from a fixed 2 MiB static PT to a **256 GiB per-process user VA space** (from `0x10_0000_0000`, `PDPT[64..319]`) plus a dynamically allocated 16 MiB high-res FB aperture behind it (device window, `PDPT[320..383]`), allocating PD/PT pages on demand from PMM and reclaiming every PT/PD page in `aspace_destroy()`. Updated `translate_user_page()` to walk the full 4-level table.
- **Per-Task VMA Manager, `mremap`, `madvise`, Guard Pages & Demand-Paged File `mmap` (`include/abi/ring.h`, `kern/main.cc`)**:
  - Added a 32-entry per-task VMA table (`VmaKind::kAnon`, `VmaKind::kFile`) with automatic VMA splitting/shrinking on `kUnmap`, W^X `kProtect`, `kMapGuard` unmapped guard pages, VMA-aware CoW `kFork` and teardown (`free_task_vmas` on `reap_task`/`kExec`), and `pt=` dynamic PT accounting in `/proc/meminfo`.
  - Added `OpCode::kRemap` (`mremap` — in-place shrink or zero-copy VA relocation moving resident frames without copying + lazy grown tail) and `OpCode::kAdvise` (`madvise` — `kAdvDontNeed` releasing resident pages back to PMM as lazy demand-zero, and `kAdvWillNeed` prefaulting).
  - Removed the 256 KiB `kMap` cap (now up to 64 MiB per VMA) and enabled true demand-paged `kMapFile | kMapLazy` faulting in `on_user_fault()`.
- **Live Verification (`x86_64` QEMU, `-smp 2`, [user/rivr/vmmtest.rv](file:///home/ai/src/krnl/user/rivr/vmmtest.rv))**:
  - `vm_wx OK`, `cow_fork OK (faults=2 exit=0)`, `mmap_shared OK (shared_fork=OK boot_elf=OK fs_mmap=OK)`.
  - `vmmtest OK (16MiB_sparse=PASS madvise=PASS mremap=PASS file_demand=PASS va=0x1000400000)` with `demand=7` and exact zero-leak reclamation (`free_pages=18545` before & after, `pt=12` before & after) — **PASS**.
  - **All 8/8 architectures** build cleanly with `-Wall -Wextra -Werror`.

---

## 15. Dynamic Multi-Level Page Tables on `riscv64`/`aarch64`/`ppc64`, Native TLS 1.3 (`httpsget`) & Native `rivr` Shell (`rsh`)

- **1 GiB Dynamic Page Tables & `aspace_query_page` Across 64-Bit Arches**:
  - **`riscv64` (`hal/riscv64/qemu-virt/hal.cc`)**: Expanded `kUserVirtSize` from 2 MiB to **1 GiB** (`0x10_0000_0000 .. 0x10_4000_0000`) with on-demand Sv39 L0 PT allocation (`L1[1..511]`) via `g_callbacks->alloc_pt_page()` / `free_pt_page()`, `aspace_query_page()`, and full Sv39 walk in `translate_user_page()`.
  - **`aarch64` (`hal/aarch64/qemu-virt/hal.cc`)**: Expanded `kUserVirtSize` from 2 MiB to **1 GiB** with on-demand L3 PT allocation (`L2[1..511]`) via `alloc_pt_page()` / `free_pt_page()`, `aspace_query_page()`, and full L3 walk in `translate_user_page()`.
  - **`ppc64` (`hal/ppc64/mac99/hal.cc`)**: Expanded `kUserVirtSize` from 4 MiB to **1 GiB** using 4 × 256 MiB PowerPC 970 SLB segments (`SLB[0..3]`, unique per-aspace VSIDs), removed the static `g_pt_pa[][]` shadow table, and implemented `aspace_query_page()` + `copy_from/to_user()` directly over the 256 KiB Book-S 64-bit Hashed Page Table (`g_htab`).
- **Native RFC 8446 TLS 1.3 Stack (`rivr/lib/std/crypto/tls13.rv`) & `httpsget` (`user/rivr/httpsget.rv`, 36 KiB)**:
  - Implemented freestanding RFC 5869 **HKDF-Extract / HKDF-Expand-Label**, full TLS 1.3 Key Schedule (`Early -> Handshake -> Master` secrets + `key`/`iv` derivation), **ClientHello** builder (SNI, `supported_versions=0x0304`, `x25519` key_share, `TLS_CHACHA20_POLY1305_SHA256 = 0x1303`), **ServerHello** X25519 key_share parser, and ChaCha20-Poly1305 AEAD record encryption/decryption (`iv XOR be64(seq)`).
  - **Live `x86_64` QEMU Verification**: `/ext2/bin/httpsget --selftest` → `httpsget OK (TLS1.3_RFC8448_early=PASS X25519_CH_SH=PASS ChaCha20_record=PASS tamper_rej=PASS)` (`exit=0`) — **PASS**.
- **Native `rivr` Interactive Shell (`user/rivr/rsh.rv` -> `/ext2/bin/rsh`, 27 KiB)**:
  - Interactive REPL + `-c` script execution with builtins (`cd`, `pwd`, `echo`, `export`, `env`, `history`, `jobs`, `fg`, `wait`, `kill`, `help`, `exit`), output redirection (`>`, `>>`), native microkernel pipelines (`cmd1 | cmd2` via `pipe()` + `KRNL_OP_SPAWN` FD inheritance), background jobs (`&`), and `/ext2/bin` PATH resolution.
  - **Live `x86_64` QEMU Verification**: `/ext2/bin/rsh` ran cleanly inside `krnl` (`exit=0`) — **PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) + all 42 `rivr` tools build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 16. VFS File-Backed `mmap`/`MS_SYNC` Writeback, Audio Mixer Polish & Native `rivr` `aplay`

- **VFS File-Backed `MAP_SHARED` `mmap` & `MS_SYNC` (`kAdvSync`) Dirty Writeback (`kern/main.cc`, `user/rivr/vmmtest.rv`)**:
  - Extended per-task `Vma` metadata with `svc_fd` (`0xFF` for boot modules, open VFS service descriptor otherwise) so `handle_map(kMapFile | kMapShared)` accepts `FdKind::kService` descriptors alongside boot ELF modules without kernel-to-user upcall deadlocks.
  - Implemented `handle_advise(abi::kAdvSync)` (`MS_SYNC`): validates `VmaKind::kFile` + `kPageFlagShared`, returns `(svc_fd << 32) | (file_off + delta)` via `sqe.aux[0]` and `svc_fd` as the completion result so userland flushes dirty pages cleanly back to the VFS server.
  - Verified existing writable FAT32 (`fs/fat-srv/main.cc`: `kWrite`, `kMkdir`, `kUnlink`, `kRename`, SFN/LFN) and ext4 extent write support (`fs/ext2-srv/main.cc`: `EXT4_FEATURE_INCOMPAT_EXTENTS` leaf extent creation/merging).
  - **Live `x86_64` QEMU Verification**: `/ext2/bin/vmmtest` → `vmmtest OK (16MiB_sparse=PASS madvise=PASS mremap=PASS file_demand=PASS vfs_msync=PASS va=0x1000400000)` (`exit=0`) — **PASS**.
- **Multi-Card ALSA-Style Audio Server (`snd/snd-srv/main.cc`, `snd/drivers/probe.cc`) & Native `rivr` Player (`user/rivr/aplay.rv` -> `/ext2/bin/aplay`)**:
  - Upgraded `snd::probe_all_snd()` to enumerate up to `kMaxSndCards = 4` hardware audio controllers (Intel HDA + USB Audio; exits cleanly if no audio hardware is present) and expose a clean ALSA-style `/dev/snd/` hierarchy without legacy OSS aliases:
    - `/dev/snd/pcmC<N>D0p` — playback, a stream for each open.
    - `/dev/snd/controlC<N>` — per-card mixer & telemetry.
    - `/dev/snd/seq` — sequencer / note synthesizer (`card <N>`, `note <freq_hz> <dur_ms>`, reporting `cards=`, `active_card=`, `events=`).
  - Native `rivr` audio player `user/rivr/aplay.rv` (`/ext2/bin/aplay`) supports `-c <card>`, real RIFF/WAVE `.wav` playback, `--tone [freq] [ms]`, `--ctl [vol]`, `--seq <freq> <ms>`, and `--selftest`.
  - **Live `x86_64` QEMU Verification (Intel HDA `-device intel-hda -device hda-duplex`)**:
    - `/ext2/bin/aplay aplay --selftest` → `aplay OK (controlC0_vol75=PASS pcmC0D0p_frames=480 seq=PASS)` (`exit=0`) — **PASS**.
    - `/ext2/bin/aplay aplay --ctl` / `--tone 880 20` / `--seq 660 10` / `--ctl 50` → verified `card=0 drv=intel-hda hw=1 ... vol=75 -> 50`, `frames=960 -> 2400`, `/dev/snd/seq: cards=1 active_card=0 events=2` (`exit=0`) — **PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 17. Native NFSv4.1 Client Filesystem Server (`fs/nfs-srv/main.cc`)

- **Isolated User-Space NFSv4.1 (RFC 8881) Client (`fs/nfs-srv/main.cc`, ~720 lines)**:
  - Spawnable on demand via `echo start nfs-srv > /proc/svc` (`user/init/main.cc`, `hal/common/boot_mods.{S,h}`, `Makefile`), serving `/nfs/ctl` (`mount <ip> [port] [export]`, `umount`, status telemetry) and `/nfs` (`kServe` prefix mount).
  - Implements freestanding **XDR** (RFC 4506) big-endian codec, **ONC-RPC v2** (RFC 5531) Record-Marked TCP transport over `/net/tcp` with `AUTH_SYS`, full **NFSv4.1 session setup** (`EXCHANGE_ID`, `CREATE_SESSION`, `SEQUENCE`, `RECLAIM_COMPLETE`), and batched `COMPOUND` VFS operations (`PUTROOTFH`, `PUTFH`, `SAVEFH`, `GETFH`, `LOOKUP`, `GETATTR`, `READDIR`, `OPEN`/`CLOSE`, `READ`, `WRITE`+`COMMIT`, `CREATE` mkdir, `REMOVE`, `RENAME`).
  - Improved `net/net-srv/main.cc` wire-TCP `kRead` (`kind == 3`) to poll `dev.wait_tcp_reply()` and send TCP ACKs when `rx_len < msg.len`, ensuring reliable multi-packet RPC streaming over `/net/tcp/<cid>/data`.
- **Live `x86_64` QEMU End-to-End Verification (virtio-net TCP `10.0.2.2:20490` -> RFC 8881 NFSv4.1 server)**:
  - `echo mount 10.0.2.2 20490 /export > /nfs/ctl` → `mounted=1 server=10.0.2.2:20490 export=/export rpcs=3` — **PASS**.
  - `ls /nfs` → `hello.txt`; `cat /nfs/hello.txt` → `Hello from NFSv4.1 server!` — **PASS**.
  - `echo NFS41-WRITE-OK > /nfs/out.txt` + `cat /nfs/out.txt` → `NFS41-WRITE-OK` — **PASS**.
  - `mkdir /nfs/subdir` + `ls /nfs` → `hello.txt out.txt subdir`; `rm /nfs/out.txt` + `ls /nfs` → `hello.txt subdir` (`rpcs=25`, `exit=0`) — **PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 18. Shared `rivr` `mount`/`umount`/`ssh`, `blk-srv` LRU Block Cache & 4-Core SMP TLB Shootdowns

- **Shared `rivr` Tools Without Duplication (`rivr/lib/krnl/std/{net,sys}.rv`, `rivr/lib/sys/krnl.rv`, `Makefile`)**:
  - Added `rivr/lib/krnl/std/net.rv` implementing `std.net` (`parse_ipv4`, `resolve_ipv4` via `/net/dns`, `tcp_connect`, `tcp_listen`, `sock_send`) over `krnl`'s Plan 9 `/net/tcp` + `/net/dns` interface, enabling upstream `rivr/tests/tools/ssh.rv` (101 KiB, RFC 4251–4254/5656 OpenSSH-compatible SSH-2 client) on `krnl` with zero duplicated code.
  - Added `mount()` / `umount2()` and `MS_*` / `MNT_*` flags in `rivr/lib/krnl/std/sys.rv` (supporting NFSv4.1 `/nfs/ctl` mounts + Plan 9 `kBind` mounts + `sync()` flushing `/dev/blk0.ctl`), upgraded `/proc/mounts` in `kern/main.cc` to 6-column format, fixed `emit_read_result()` EOF offset slicing and `krnl_read()` `fd == 0` offset tracking when `fd 0` is an opened file, and enabled `rivr/tests/tools/{mount,umount,ssh}.rv` in `RIVR_TOOLS`.
- **LRU Block Cache & Multi-Sector Writeback (`blk/blk-srv/main.cc`)**:
  - Added a 64-slot (32 KiB) LRU sector cache with dirty-sector coalescing (up to 8 contiguous sectors = 4 KiB per DMA flush), high-watermark auto-writeback (`dirty >= 48`), clean-first LRU eviction, and `/dev/blk0.ctl` (`hits=`, `misses=`, `dirty=`, `flushes=`, `evictions=`, `slots=64`, plus `sync`/`flush` writeback command).
- **N-Core SMP & TLB Shootdown IPIs (`kern/main.cc`)**:
  - Added `tlb_shootdown_broadcast()` (`InterCoreMsg::kind = 9`) invoked on `handle_unmap` and `handle_advise(kAdvDontNeed)`, handled on Core 1 and all worker CPUs `2..N-1`, round-robin worker CPU dispatch (`g_worker_rr`), and `tlb_shootdowns=` + per-CPU `tlb=` counters in `/proc/cpuinfo`.
- **Live `-smp 4` `x86_64` QEMU Verification**:
  - `/ext2/bin/mount` → lists all mounted services (`ext2-srv on /ext2 type ext2 (rw)`, `dev on /dev type devfs (rw)`, `proc on /proc type procfs (ro)`, `exit=0`) — **PASS**.
  - `/ext2/bin/ssh ssh --help` → runs shared OpenSSH-compatible `rivr` SSH-2 client (`bytes=101496, exit=0`) — **PASS**.
  - `/dev/blk0.ctl` → `hits=8 misses=431 dirty=17 flushes=4 evictions=367 slots=64` — **PASS**.
  - `/ext2/bin/vmmtest` + `/proc/cpuinfo` (`-smp 4`) → `vmmtest OK`, `cpus=4 online=4 ... tlb_shootdowns=7`, `cpu1: tlb=7` — **PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 19. 15 More Shared `rivr` Tools, `termios` Raw Mode, `Ctrl-C` Foreground `SIGINT`, 512 KiB ELF Exec & Multi-Sector 4 KiB DMA

- **Shared `rivr` User-Space Tools (`Makefile`, `rivr/lib/krnl/std/{termios,net,proc,sys}.rv`)**:
  - Added `rivr/lib/krnl/std/termios.rv` (`Termios`, `Winsize`, `tcgetattr`/`tcsetattr` over `/dev/consctl` `rawon`/`rawoff`, `Tty` RAII raw/cbreak guard, ANSI/VT100 key decoder).
  - Completed `tcp_accept()` in `rivr/lib/krnl/std/net.rv` over `/net/tcp/<cid>/listen` + `/net/tcp/<acc_cid>/data`, `umask()` in `rivr/lib/krnl/std/sys.rv`, and `run_sh()`, `ProcInfo`, `list_procs()` (parsing live `/proc/ps`), `WNOHANG` `waitpid()`, and foreground `fg <tid>`/`fg 0` registration on `/dev/consctl` (for `Ctrl-C` -> `SIGINT` delivery) in `rivr/lib/krnl/std/proc.rv`.
  - Enabled 15 additional shared tools directly from `rivr/tests/tools/` with zero duplicated code: `awk`, `curl`, `df`, `diff`, `free`, `gzip`, `ps`, `scp`, `sed`, `sh`, `sshd`, `telnet`, `top`, `unzip`, and `vi` (50+ shared `rivr` tools in an 8 MiB ext2 partition inside `disk.img`).
- **512 KiB `kMap` ELF Exec & SysV `envp` (`kern/main.cc`, `user/sh/main.cc`)**:
  - Expanded `g_elf_stage` to 512 KiB, switched `user/sh/main.cc` `disk_exec` loaders from `usr::malloc` to `OpCode::kMap`/`kUnmap`, switched `/proc/ps` to `emit_read_result()` (supporting SHM reads), added trailing `envp[0] = NULL` to the initial SysV user stack frame, and added quoted argument parsing in `spawn_task`.
- **4 KiB Multi-Sector DMA Batching (`blk/blk-srv/main.cc`)**:
  - Allocated a 4 KiB contiguous DMA bounce page (`kDmaAlloc`) in `blk-srv` so `hw_read_raw` and `hw_write_raw` issue single-doorbell multi-sector (up to 8 sectors = 4 KiB) DMA transfers via `dev->io_direct_batch` (tracked via `dma_multi=` in `/dev/blk0.ctl`).
- **Live `-smp 4` `x86_64` QEMU Verification**:
  - `/ext2/bin/sh` (`bytes=167456, exit=0`), `/ext2/bin/awk` (`bytes=134840, exit=0`), `/ext2/bin/ps ps -e` (10 live tasks, `exit=0`), `/ext2/bin/curl curl --help` (`bytes=194224, exit=0`), `/ext2/bin/sshd sshd --help` (`bytes=96544, exit=0`) — **ALL PASS**.
  - `/dev/blk0.ctl` → `dma_multi=623` (623 single-doorbell multi-sector 4 KiB DMA transfers) — **PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 20. Tool Deduplication, Dual-Stack IPv6 (SLAAC/NDP/ICMPv6/UDPv6) & USB 3.x xHCI Host Controller Driver

- **User-Space Tool Deduplication (`user/ext2bin/`, `user/rivr/`, `Makefile`)**:
  - Removed 40 dead/duplicated C++ files in `user/ext2bin/` and 2 duplicated `.rv` files (`user/rivr/nc.rv`, `user/rivr/rsh.rv`) superseded by shared `rivr/tests/tools/` (added `date` and `nc` to `RIVR_TOOLS`). Only 6 `krnl`-specific C++ tools (`dmesg`, `env`, `fetch`, `httpd`, `ifconfig`, `lspci`) remain in `user/ext2bin/`.
  - **Live `x86_64` QEMU Verification**: `/ext2/bin/date` (`Thu Jan  1 00:00:00 UTC 1970`, `exit=0`), `/ext2/bin/nc nc --help` (`exit=0`) — **PASS**.
- **Dual-Stack IPv6 Networking (`net/net-srv/main.cc`)**:
  - Implemented RFC 4291 EUI-64 link-local (`fe80::`) derivation from NIC MAC, RFC 8200 IPv6 framing (`0x86DD`), RFC 2460 pseudo-header checksum, RFC 4861 **NDP** (Router Solicitation/Advertisement SLAAC prefix learning + Neighbor Solicitation/Advertisement), RFC 4443 **ICMPv6** Echo Request/Reply (`ping6`), and **UDPv6** (`send_udp6`), exposed via `/net/ip6` and `/net/ping6`.
  - **Live `x86_64` QEMU Verification (virtio-net)**:
    - `cat /net/ip6` → `ll=fe80:0:0:0:5054:ff:fe12:3456 global=fec0:0:0:0:5054:ff:fe12:3456 slaac=1 tx6=1 rx6=1 ndp=1` — **PASS**.
    - `cat /net/ping6` → `pong6 fec0:0:0:0:0:0:0:2 seq=1 hop=255` — **PASS**.
- **USB 3.x xHCI Host Controller Driver (`usb/hcd/xhci.cc`)**:
  - Implemented freestanding xHCI (`cls=0c:03:30`) host controller driver: Capability/Operational/Runtime/Doorbell MMIO register setup, HCRST reset, 16 KiB DMA ring layout (DCBAA, Command Ring, Event Ring + ERST, Input Context, per-slot Device Context + EP0 & Interrupt-IN Transfer Rings), `Enable Slot` / `Address Device` / `Configure Endpoint` TRB commands, control & interrupt-IN transfers, wired into `usb/core/usb.h`, `usb/core/usb_hid.cc`, `snd/drivers/usb-audio/driver.cc`, and `Makefile`.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 21. PCIe 64-Bit BAR & MSI Support, USB Mass Storage (BOT/SCSI-over-USB) & Security Hardening Pass

- **PCIe 64-Bit BAR Assignment & MSI Vector Programming (`include/abi/pci.h`, `kern/main.cc`)**:
  - Upgraded `PciDevice::bar0_addr` to `uint64_t`, added `abi::kPciRegBar1` (`0x14`), decoded full 64-bit MMIO BAR0 (`bar0 | (bar1_hi << 32)`) including above-4 GiB UEFI assignments (e.g., `qemu-xhci` at `0x000000c000000000`), and added fallback PCIe MMIO BAR0 allocation from the `0xE0000000..0xF0000000` window when firmware leaves BAR0 unassigned.
  - Added 64-bit BAR0 formatting in `/dev/pci`, granted `kCapBlk` access to USB controllers (`cls=0c:03`) in `handle_dev_map`, and enabled `x86_64` PCI MSI capability vector programming (`0xFEE00000`, vector `0x40 + irq`, 32-bit and 64-bit MSI layouts).
- **USB Mass Storage (BOT / SCSI-over-USB) Driver (`usb/core/usb.h`, `usb/core/usb_core.cc`, `usb/hcd/xhci.cc`, `blk/drivers/usb-msc/driver.cc`, `blk/drivers/probe.cc`, `blk/blk-srv/main.cc`, `Makefile`)**:
  - Added USB Mass Storage Class (`0x08`/`0x06`/`0x50`) Bulk-IN/OUT endpoint discovery in `usb_core.cc` and `xhci_bulk_xfer()` (lazy `Configure Endpoint` for Bulk-IN `EP=6` / Bulk-OUT `EP=2`, 16-TRB transfer rings per direction, 512B DMA bounce chunks) in `usb/hcd/xhci.cc`.
  - Implemented `blk/drivers/usb-msc/driver.cc` (31-byte CBW + Data + 13-byte CSW, `INQUIRY`, `TEST UNIT READY`, `READ CAPACITY(10)`, `READ(10)`, `WRITE(10)`), wired into `blk-srv` (`BLK_DRV_OBJS`), prioritized before legacy PATA/IDE in `probe.cc`, and exposed active driver name (`drv=`) in `/dev/blk0.ctl`.
- **Security & Bug Audit + Hardening Pass**:
  - **`fs/nfs-srv/main.cc`**: Fixed stack buffer over-read in `readdir_list()` when wire `nlen > 127`, integer-overflow-safe bounds checks in `XdrDec::{skip,get_fixed,get_opaque}`, max fragment limit (64) in `call_compound()`, `bmlen <= 16` + `dec.ok` guards on bitmap loops, `out_fh->len <= kMaxFhLen` checks, and `read_file()` return clamping.
  - **`usb/hcd/xhci.cc`**: Guarded Input Context `(dci + 2) * csz <= 2048` against 64-byte CSZ OOB writes, validated MMIO `caplen`/`dboff`/`rtsoff`/`max_slots` bounds in `probe_xhci_pci()`, clamped `got <= len` in `xhci_intr_in()`, and null-checked `buf` in `xhci_bulk_xfer()`.
  - **`blk/drivers/usb-msc/driver.cc` & `blk/blk-srv/main.cc`**: Added 64-bit `total_sectors` + LBA range validation in `usb-msc`, and `uint32_t` LBA wraparound guards in `blk-srv` LRU cache lookup and `cache_flush_all()`.
  - **`net/net-srv/main.cc`**: Validated IPv6 version nibble (`== 6`) and IPv6 `payload_len` against frame length (`ip6_end`) so RA option parsing ignores Ethernet padding.
  - **`kern/main.cc`**: Bounded `g_pci_mmio_next` (`<= 0xF0000000`), guarded MSI cap offset (`cp <= 0xF0`), sized unassigned zero BAR0s, and guarded `handle_advise(kAdvSync)` against `start_va < v.start` underflow.
- **Live `x86_64` QEMU Verification (`-device qemu-xhci,id=xhci -device usb-storage,bus=xhci.0,drive=hd0 -device usb-kbd,bus=xhci.0`)**:
  - `cat /dev/pci` → `00:04.0 1b36:000d cls=0c:03 bar0=0x000000c000000000(mmio,16384,msix) irq=11 bm=1 name=qemu-xhci` — **PASS**.
  - `cat /dev/blk0.ctl` → `drv=usb-msc hits=0 misses=8 ... slots=64`, USTAR `motd="Welcome to krnl planB USTAR FS!"`, `echo start ext2-srv > /proc/svc` → `cat /ext2/etc/hello.txt` → `hello from real Linux ext2!` — **PASS**.
  - `echo start hid-srv > /proc/svc` → `cat /dev/hidctl` → `drv=xhci-usb hw=1` — **PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 22. Hardware Mouse Cursors (VirtIO-GPU & Matrox MGA), Dual-Stack TCPv6/DNS `AAAA`, Multi-Disk `/dev/blk0`+`/dev/blk1` & xHCI Hubs, `wm-srv` Compositor & PCIe MSI-X

- **Hardware Mouse Cursor Support (`assets/cursor.cur`, `include/abi/cursor.h`, `gpu/drivers/fb_drv.h`, `gpu/drivers/virtio-gpu/driver.cc`, `gpu/drivers/matrox-mga/driver.cc`, `gpu/drivers/ati-radeon/driver.cc`, `gpu/fb-srv/main.cc`, `gpu/wm-srv/main.cc`)**:
  - Stored all cursor bitmaps (`kArrow`, `kIbeam`, `kCrosshair`, `kWait`) in `assets/cursor.cur` (1048B binary asset embedded as `/boot/cursor.cur`, matching `assets/font8x16.psf`) with zero cursor bitmaps in any GPU driver or header.
  - Added freestanding asset decoder & hardware-format encoder in `include/abi/cursor.h` (`decode_asset_argb64x64()`, `sample_asset()`, `encode_2bpp_planes_msb()`, `encode_2bpp_and_xor_lsb()`), loaded from `/boot/cursor.cur` by `fb-srv` and `wm-srv`.
  - Added `hw_cursor`, `hw_cursor_set()`, and `hw_cursor_move()` to `FbDev`, exposed `hw_cursor=1|0` on `/dev/fb0/ctl`, and added `cursor <x> <y> [0|1]` and `cursor_shape <0..3>` control commands.
  - **VirtIO-GPU (`virtio-virgl`)**: Wired VirtIO 1.0 `cursorq` (virtqueue 1) with 20 KiB DMA (4 KiB rings + 16 KiB 64x64 BGRA8888 backing), `RESOURCE_CREATE_2D`, `RESOURCE_ATTACH_BACKING`, `TRANSFER_TO_HOST_2D`, `UPDATE_CURSOR`, and `MOVE_CURSOR` (built-in 16x16 crisp arrow + custom 64x64 ARGB support).
  - **Matrox MGA (`matrox-g400`/`g200`)**: Implemented MGA1064 integrated RAMDAC hardware cursor (`XCURADDL/H`, `XCURCTRL` 3-color XGA 2bpp 64x64 plane format in top 4 KiB of VRAM, `XCURCOL0..2`, and direct `CURPOSXL/H/YL/H` registers with 64px hardware bias).
- **Dual-Stack TCPv6 & DNS `AAAA` (`net/net-srv/main.cc`)**:
  - Added `parse_ip6()`, `parse_connect6_cmd()` (`connect <ipv6>!port` / `connect [<ipv6>]!port`), `send_tcp6_segment()`, and `wait_tcp6_reply()` wired into Plan 9 `/net/tcp` connect/TX/RX/close.
  - Extended `query_dns_server()` with QTYPE `28` (`AAAA`) parsing (`resolve6 <host>` / `aaaa <host>` on `/net/dns`) and arbitrary target IPv6 writes on `/net/ping6`.
- **Multi-Disk `/dev/blk0` + `/dev/blk1` & xHCI USB Hub Support (`blk/drivers/blk_drv.h`, `blk/drivers/probe.cc`, `blk/blk-srv/main.cc`, `usb/core/usb.h`, `usb/core/usb_core.cc`, `usb/hcd/xhci.cc`)**:
  - Added `probe_blk_all()` so `blk-srv` simultaneously exposes up to 2 storage controllers (`/dev/blk0` + `/dev/blk1`, e.g., NVMe + USB Mass Storage, reported via `blk1=` in `/dev/blk0.ctl`).
  - Added `UsbHcd::hub_child_attach()` and `xhci_hub_child_attach()` (hub Slot Context `Hub=1` + `Number of Ports`, downstream `Enable Slot` + `Address Device` with `Route String` & HS-hub TT fields).
- **Windowed Framebuffer Compositor (`gpu/wm-srv/main.cc`, `Makefile`, `hal/common/boot_mods.{S,h}`, `user/init/main.cc`)**:
  - Added on-demand `wm-srv` compositor serving `/dev/wmctl` (`new`, `move`, `focus`, `print`, `cursor`, `redraw`), reading `/dev/fb0/ctl` via SHM, compositing tiled/overlapping windows + taskbar + terminal text, and driving the GPU hardware mouse cursor (`cursor=hw`) when available with software fallback.
- **PCIe MSI-X Table Programming & IRQ Integration (`kern/main.cc`, `blk/drivers/{nvme,ahci}/driver.cc`, `usb/hcd/xhci.cc`)**:
  - Added `x86_64` MSI-X table entry 0 programming (`0xFEE00000`, vector `0x20 + irq`, unmasked) for non-VirtIO PCIe devices, fixed MSI vector base to `0x20 + irq` matching the `x86_64` IDT, and wired `kIrqClaim`/`kIrqPoll` + hardware interrupt enable (`PxIE`/`GHC.IE`, NVMe `CDW11.IEN`/`INTMC`, xHCI `USBCMD.INTE`/`IMAN.IE`) into AHCI, NVMe, and xHCI.
- **Live `x86_64` QEMU Verification (`virtio-gpu-gl-pci` + `virtio-net-pci` + `nvme` + `qemu-xhci` + `usb-storage`)**:
  - `cat /dev/blk0.ctl` → `drv=nvme-pci ... blk1=usb-msc` (simultaneous NVMe + USB Mass Storage) — **PASS**.
  - `cat /dev/fb0/ctl` → `1280x800x32 pitch=5120 fmt=xrgb8888 drv=virtio-virgl hw=1 hw_cursor=1` — **PASS**.
  - `cat /dev/wmctl` + `echo cursor 300 220 > /dev/wmctl` → `wm=ready res=1280x800 wins=1 focused=0 cursor=hw pos=300,220 redraws=1` (live VirtIO-GPU `cursorq` HW cursor!) — **PASS**.
  - `cat /net/ip6`, `echo fec0::2 > /net/ping6` → `pong6 fec0:0:0:0:0:0:0:2 seq=1 hop=255`, `echo resolve6 gateway > /net/dns` → `fec0::2` — **PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 23. Bare-Metal VIA Rhine NIC & ATI Radeon RV100 (7000/VE) KMS Modesetting Drivers

- **VIA Rhine Fast Ethernet PCI NIC (`net/drivers/via-rhine/driver.cc`, `net/drivers/probe.cc`, `include/abi/pci.h`, `kern/main.cc`, `Makefile`)**:
  - Supports VIA VT86C100A Rhine-I (`1106:3043`), VT6102 Rhine-II (`1106:3065`), VT6105/VT6105LOM Rhine-III (`1106:3106`), and VT6105M (`1106:3053`) via architecture-independent BAR1 MMIO (`is_via_mmio` in `kern/main.cc` `handle_dev_map`).
  - Implements D3-to-D0 `STICKHW` wakeup, `CR1.SFRST` + `MISC_CR1` software reset, EEPROM MAC reload (`EECSR`), 16-byte circular Bus-Master DMA RX (8x1536B) and 4-byte-aligned TX (4-slot) descriptor rings, `MAR0..MAR7` multicast acceptance (for IPv6 NDP/SLAAC), `CR0`/`CR1` TX demand kick across Rhine-I/II/III, and PCI IRQ claim/ack.
- **ATI Radeon RV100 (7000/VE) KMS Modesetting, 2D Accel & HW Cursor (`gpu/drivers/ati-radeon/driver.cc`, `gpu/drivers/probe.cc`, `include/abi/pci.h`, `kern/main.cc`, `Makefile`)**:
  - Supports ATI Radeon 7000/VE RV100 QY/QZ (`1002:5159`/`515A`), Mobility M6 LY/LZ (`1002:4C59`/`4C5A`), and Radeon 7500 RV200 (`1002:5157`) with BAR0 high-res linear VRAM aperture + 64 KiB BAR2 MMIO register mapping in `kern/main.cc`.
  - Implements native CRTC1 VESA modesetting (`640x480`, `800x600`, `1024x768`, `1280x1024` @ 60Hz 32bpp xRGB8888), 27.00 MHz Primary Pixel PLL (`PPLL_REF_DIV`/`PPLL_DIV_3`/`VCLK_ECP_CNTL`), 8-bit linear RAMDAC gamma LUT, big-endian `SURFACE_CNTL` (`NONSURF_AP0_SWP_32BPP`), VSync `CRTC_OFFSET` page-flipping, 2D GUI Engine solid fill + screen-to-screen BitBlt + `RB2D_DSTCACHE_CTLSTAT` flush, and 64x64 2bpp hardware mouse cursor (`CUR_OFFSET`, `CUR_HORZ_VERT_POSN/OFF`, `CUR_CLR0/1`, `CRTC_GEN_CNTL.CRTC_CUR_EN`).
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 24. TLS 1.3 (`rivr` `std.tls`), ATI Radeon RV100 3D Accel, USB Bulk on OHCI/UHCI/EHCI & Hardware RTC / SNTP

- **TLS 1.3 Client (`rivr/lib/std/tls.rv`, `rivr/tests/tools/curl.rv`)**:
  - Wired `std.crypto.tls13` (RFC 8446 X25519 + ChaCha20-Poly1305 + HKDF-SHA256) directly into `std.tls` (`tls13_connect()` + `is_tls13` record-layer dispatch in `send_record_enc`/`recv_record_enc`, handling middlebox CCS, handshake & application traffic key schedules, and Finished verification) alongside TLS 1.2.
- **ATI Radeon RV100 Hardware 3D Rasterizer (`gpu/drivers/ati-radeon/driver.cc`)**:
  - Wired RV100/R100 3D Setup Engine (`SE_CNTL`, `SE_VTX_FMT`, `SE_VF_CNTL`, `SE_PORT_DATA0`), Pixel Pipeline (`PP_CNTL`, `PP_TX*0`), and Render Backend (`RB3D_CNTL`, `RB3D_ZSTENCILCNTL`, `RB3D_BLENDCNTL`, `RE_TOP_LEFT`/`RE_WIDTH_HEIGHT`, `RB3D_DSTCACHE_CTLSTAT`) into `FbDev` (`hw_3d_accel = true`, `hw_clear_z16`, `hw_draw_gouraud_tri`, `hw_draw_tex_tri`, `hw_set_3d_state`).
- **USB Mass Storage (`bulk_xfer`) on OHCI, UHCI & EHCI (`usb/hcd/{ohci,uhci,ehci}.cc`, `blk/drivers/usb-msc/driver.cc`, `Makefile`)**:
  - Implemented `ohci_bulk_xfer()`, `uhci_bulk_xfer()`, and `ehci_bulk_xfer()` with data-toggle tracking and packet chunking, and extended `probe_usb_msc_pci()` + `BLK_DRV_OBJS` to support USB Mass Storage flash drives on xHCI, EHCI, OHCI, and UHCI.
- **Hardware Wall-Clock RTC & SNTP (`include/hal/hal.h`, `hal/{x86_64/efi,x86/pc-bios,aarch64/qemu-virt,riscv64/qemu-virt}/hal.cc`, `kern/main.cc`, `net/net-srv/main.cc`, `rivr/lib/krnl/std/sys.rv`)**:
  - Added `HalOps::rtc_unix_secs()` reading x86/x86_64 CMOS RTC (`0x70`/`0x71` + `civil_to_unix`), ARM PL031 (`0x09010000`), and RISC-V Goldfish RTC (`0x00101000`).
  - Added readable/writable `/proc/rtc` in `kern/main.cc`, RFC 4330 SNTP client (`/net/ntp`, UDP port 123, auto-syncing `/proc/rtc`) in `net-srv`, and wired `clock_gettime()`/`clock_settime()` in `rivr/lib/krnl/std/sys.rv`.
  - Expanded `riscv64` and `aarch64` reserved kernel region from 4 MiB to 8 MiB (`linker.ld` + `hal.cc`).
- **Live `x86_64` QEMU Verification (`-device usb-ehci,id=ehci -device usb-storage,bus=ehci.0,drive=hd0`)**:
  - `cat /proc/rtc` → `1797085949`, `exec /ext2/bin/date date` → `Sat Dec 12 14:32:32 UTC 2026` (`exit=0`) — **PASS**.
  - `cat /dev/blk0.ctl` → `drv=usb-msc ... blk1=pata-dma` (USB 2.0 EHCI Mass Storage reading USTAR + ext2 + executing 52 KiB `date` & 198 KiB `curl` ELF binaries!) — **PASS**.
  - `exec /ext2/bin/curl curl --help` (`bytes=198688, exit=0`, linked with TLS 1.3 `std.tls`) — **PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 25. ATI Radeon RV100 DDC/EDID & CP Ring, FS Wall-Clock Timestamps & Dual-Stack IPv6 `rivr` `std.net`

- **ATI Radeon RV100 I2C DDC2/EDID & Bus-Mastering CP Ring (`gpu/drivers/ati-radeon/driver.cc`)**:
  - Implemented bit-banged I2C DDC2 over `GPIO_VGA_DDC` (`0x0060`) reading the 128-byte VESA EDID 1.3 block from I2C address `0x50`, validating header + checksum, and auto-selecting the monitor's preferred resolution from the Detailed Timing Descriptor (`edid[54..71]`).
  - Added 16 KiB contiguous DMA Command Processor (CP) ring buffer (`CP_RB_BASE`/`CP_RB_CNTL`/`CP_RB_RPTR_ADDR`/`CP_RB_WPTR`) with Type-0 register packet emission (`radeon_cp_emit_reg`/`radeon_cp_flush`) and automatic fallback to MMIO FIFO when CP microcode is inactive.
- **Wall-Clock RTC Timestamps in `ext2-srv` & `fat-srv` (`fs/ext2-srv/main.cc`, `fs/fat-srv/main.cc`)**:
  - Switched `ext2-srv`'s `read_rtc_epoch()` to `/proc/rtc` so all created/modified files, directories, symlinks, and `touch`/`chmod` operations record real hardware CMOS/PL031/Goldfish/SNTP Unix timestamps (with full ext4 extent-tree creation, leaf merging, and depth-1 promotion).
  - Added 32-bit-safe `read_rtc_fat_datetime()` in `fat-srv` converting `/proc/rtc` Unix seconds to FAT32 16-bit `DIR_CrtDate/Time`, `DIR_LstAccDate`, and `DIR_WrtDate/Time`.
- **Dual-Stack IPv6 in `rivr` `std.net` (`rivr/lib/krnl/std/net.rv`, `net/net-srv/main.cc`)**:
  - Added `AF_INET6`, `resolve_ipv6()` (via `/net/dns` `resolve6 <host>`), and `tcp_connect_v6()` (via `/net/tcp/<cid>/ctl` `connect [<ipv6>]!<port>`) to `rivr/lib/krnl/std/net.rv`, and widened wire-TCP RX polling in `net-srv` to 16 iterations.
- **Live `x86_64` QEMU Verification**:
  - `cat /proc/rtc` (`1797086700`) → `echo touch /rtc_test.txt > /ext2/.ctl` → `echo stat /rtc_test.txt > /ext2/.ctl` → `mode=00644 nlink=1 size=0 mtime=1797086702` — **PASS**.
  - `exec /ext2/bin/curl curl --http1.1 -k https://10.0.2.2:18443/` reached the host OpenSSL server over wire TCP and transmitted TLS `ClientHello` — **verified wire TLS path**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 26. Standard `libGL`, Extended C99/POSIX `libc` + `libm`, `libSDL` Bridge & TyrQuake Port

- **Standard C/C++ `libGL.a` (`gpu/gl/gl.h`, `gpu/gl/gl_ctx.cc`, `include/GL/gl.h`, `include/GL/glext.h`, `Makefile`)**:
  - Made `gpu/gl/gl.h` C99 + C++20 compatible (`typedef`, `#define`, `extern "C"`, no `<stdbool.h>` pollution) and added umbrella `<GL/gl.h>` + `<GL/glext.h>`.
  - Fixed standard GL 1.1 signatures (`glVertexPointer`, `glColorPointer` with `GL_UNSIGNED_BYTE`, `glNormalPointer`, `glTexCoordPointer`, `glFrustum`), raised pools (`512` textures, `64` VBOs, `512 KiB` VBO arena), added `GL_LUMINANCE`/`GL_ALPHA`/`GL_INTENSITY`/`GL_LUMINANCE_ALPHA` & wide-row tiled texture uploads, `glColor4ubv`, `glDrawBuffer`, `glReadBuffer`, `glReadPixels`, `glPolygonOffset`, `glGetTexParameterfv`, `glCopyTexSubImage2D`, `glMapBuffer`/`glUnmapBuffer`, `glGenerateMipmap`, and `krnl_gl_get_proc_address()`.
  - Packaged `build/$(ARCH)/libGL.a` (`USER_GL_LIB`) in `Makefile`.
- **Extended C99/POSIX `libc.a` & Freestanding `libm` (`include/libc/*`, `user/libc/{libc,math,posix_ext}.cc`)**:
  - Added standard headers (`assert.h`, `ctype.h`, `errno.h`, `inttypes.h`, `math.h`, `setjmp.h`, `signal.h`, `time.h`, `termios.h`, `ifaddrs.h`, `netdb.h`, `net/if.h`, `netinet/in.h`, `arpa/inet.h`, `sys/{types,time,mman,ipc,ioctl,param}.h`).
  - Implemented freestanding double/float C99 `libm` (`user/libc/math.cc`), POSIX/C99 string/conversion/time/clock/select/inet/socket/signal/x86_64 `setjmp`/`longjmp` (`user/libc/posix_ext.cc`), full `vsnprintf` (width/precision/flags/floats, 32-bit-safe without `__udivdi3`/`__fixunsdfdi`), binary-safe looped `fread`/`fseek`/`ftell`/`lseek`/`fstat`/`mmap`/`munmap`, POSIX stdio fd 0/1/2 bootstrap in `_start`, SHM `read_at` for all tracked fds, and inline small `write()` (`<= 48 B`).
- **Minimal `libSDL.a` Bridge (`include/SDL/{SDL,SDL_audio,SDL_endian}.h`, `user/libsdl/sdl.cc`)**:
  - Bridges SDL2 video/OpenGL (`SDL_CreateWindow`, `SDL_GL_CreateContext`, `SDL_GL_SwapWindow`, `SDL_GL_GetProcAddress`), input (`SDL_PollEvent` over `/dev/kbd` & `/dev/mouse`), and audio (`SDL_OpenAudio` over `/dev/snd/pcmC0D0p`) onto `krnl` primitives.
- **Kernel Large-ELF & VMA Fixes (`kern/elf.{h,cc}`, `kern/main.cc`, `user/sh/main.cc`)**:
  - Raised 64-bit `kMaxElfPages` (`320`), `kMaxTaskPages` (`384`), and `g_elf_stage` / `sh` `disk_exec` (`2 MiB`).
  - Added lazy demand-paged anonymous VMAs for large (> 512 KiB) ELF `.bss` segments and 1 MiB 64-bit user stack growth, advanced `t.mmap_next` cleanly above `elf.max_vaddr`, and relocated 64-bit `libc`/`libGL` SHM windows to `0x1018180000ULL` / `0x1018240000ULL`.
- **Live `x86_64` QEMU Verification (Unmodified TyrQuake 0.71 `tyr-glquake` + `id1/pak0.pak`)**:
  - Cross-compiled unmodified `tyrquake.git` (`USE_SDL=Y CD_TARGET=null USE_X86_ASM=N`) against `krnl`'s `libc.a`, `libGL.a`, and `libSDL.a` (zero source patches, zero undefined symbols, 978 KiB stripped ELF).
  - Live-booted on `x86_64` QEMU (`nvme` + `ext2-srv` + `fb-srv`): `UDP_Init: Success`, `32.0 megabyte heap`, `Added packfile /ext2/id1/pak0.pak (339 files)`, `GL_VENDOR: krnl`, `GL_VERSION: 1.5 krnl-gl`, `ARB multitexture` + `GL Buffer Objects Enabled!`, `Sound Initialized: 16 bits @ 44100Hz`, `======= Quake Initialized =======`, `Playing demo from demo1.dem.`, rendered & swapped frames (`1280x800` screendump with 53 sampled colors) — **PASS**.
- **Full 8-Arch Build Verification**: All **8/8 architectures** (`x86_64`, `riscv64`, `aarch64`, `x86`, `ppc`, `ppc64`, `mips64`, `sparc64`) build cleanly including `libc.a`, `libGL.a`, and `libSDL.a` with `-Wall -Wextra -Werror` — **8/8 PASS**.

## 27. Generic PCI BAR Mapping, 64-Bit BAR Sizing, Write-Combining, PCIe Extended Config & Resizable BAR

Kernel/HAL groundwork for modern discrete GPUs (multi-GiB 64-bit prefetchable VRAM BARs, 4 KiB PCIe config space).

- **BAR decoding (`kern/pci.{h,cc}`)**: `probe_bars()` sizes all six BARs (two on type 1 bridges) with I/O and memory decode disabled. 64-bit BARs are sized over both dwords, so BARs ≥ 4 GiB are reported correctly. 16-bit I/O decoders are handled. Each BAR is recorded as `kern::pci::Bar{addr, size, flags}`.
- **Dynamic device table (`kern/vec.h`)**: `kern::Vec<T>` is a growable, PMM-backed array for trivially copyable records, constant-initialised. It replaces the fixed `kMaxPciDevices = 48` table and backs the per-aspace device mapping records.
- **ABI v11 (`include/abi/pci.h`)**:
  - `PciDevInfo` carries `PciBar bar[6] = {addr, size, va, map_size, flags}`. Flags: `kPciBarIo`, `kPciBarMem64`, `kPciBarPrefetch`, `kPciBarMapped`, `kPciBarWc`, `kPciBarResized`.
  - `fb_boot_bar` / `fb_boot_off` locate the firmware framebuffer inside a BAR.
  - Helpers: `pci_bar_va()`, `pci_bar_port()`.
  - The vendor-specific `bar0_*` / `bar2_addr` / `bar4_addr` / `mmio_va` / `mmio2_va` fields are gone. Drivers choose their BARs themselves; the kernel has no per-vendor branches.
- **Generic BAR mapping (`kDevMap` op 3)**:
  - Every memory BAR is mapped whole (sub-page offsets preserved). Register BARs are mapped uncached.
  - `aux[1]` bit n requests write-combining for prefetchable BAR n. gpu/drivers set it for VRAM apertures. VirtIO keeps its capability BAR uncached.
  - If device VA runs short, prefetchable apertures shrink by halving. A register BAR is mapped whole or not at all, with a log line.
  - Mappings are recorded per address space and reused, so the call is idempotent. They are dropped when the aspace id is recycled or when the task unmaps them. The firmware framebuffer path (op 6) uses the same allocator, write-combining and sized from the mode instead of a 32 MiB constant.
- **Device VA window (`hal::BootInfo::dev_vbase/dev_vsize`)**:

  | Arch | Device VA window |
  |---|---|
  | x86_64 | 64 GiB (PDPT 65..128) |
  | x86 | `0xBC000000..0xFE800000` |
  | aarch64 | 16 GiB (L1 65..80) |
  | riscv64 | 16 GiB (L2 65..80) |
  | ppc / ppc64 / mips64 / sparc64 | none: the kernel allocates in the user window above the mmap base; these ranges count as busy for `mmap` |

- **Write-combining (`hal::kMapWriteCombine`)**: on architectures without a WC equivalent it falls back to uncached; `PciBar::flags & kPciBarWc` reports what was actually granted.

  | Arch | Write-combining implementation |
  |---|---|
  | x86_64 / x86 | IA32_PAT = `0x0007040600070106` (PAT1 = WC) on the BSP and every AP; PWT selects WC; x86 only when CPUID.1:EDX.PAT |
  | aarch64 | MAIR Attr2 = Normal Non-cacheable (`0x44`) |
  | ppc / ppc64 | WIMG `I` without `G` |
  | riscv64 / mips64 / sparc64 | none (uncached) |

- **Extended config space**:
  - `HalOps::pci_read32/pci_write32` take 12-bit offsets.
  - x86_64 uses the MCFG ECAM over its real `start..end` bus range. ECAM is dropped if it lies beyond the identity map.
  - x86 maps one 4 MiB ECAM window per access (PDE 1018, spinlock-guarded). The 0xCF8 mechanism remains for offsets < 0x100.
  - aarch64/riscv64 take the bus count from the DT `pci-host-ecam-generic` reg size; the former bus < 16 limit is removed.
  - Big-endian / CF8-only HALs return `~0` above 0xFF.
  - `find_ext_cap()` walks the extended capability list with loop protection.
- **Resizable BAR (ext cap 0x15, `rebar_grow()`)**:
  - Each resizable BAR grows to the largest supported size that fits into the upstream bridge window (prefetchable or non-prefetchable) that already contains it. Root-bus functions keep their size, because the host bridge aperture is not parsed yet.
  - In-place growth is preferred. Otherwise the BAR moves to the first naturally aligned free slot, avoiding the other BARs and the sibling bridge windows. 32-bit BARs stay below 4 GiB.
  - Memory decode is off during the change. The result is verified by re-sizing and rolled back on mismatch.
  - Bridge windows are never reprogrammed. When nothing fits, the current size is kept and logged (`[kern] pci bb:ss.f rebar barN ... kept: no fit`).
- **Unassigned BARs (`assign_unset_bars()`)**:
  - Firmware without "Above 4G Decoding" leaves large BARs at 0, and may drop the small BARs of the same device too.
  - The HAL reports the ranges the CPU routes to PCI (`pci_host_window`; x86_64: the AMD Zen data fabric MMIO sets at D18F0x200, `hal/common/amd_df.h`) and the ranges in use inside them (`pci_host_reserved`: ECAM, fixed platform devices, EFI memory map).
  - BARs are placed largest first: 64-bit prefetchable above 4 GiB, prefetchable below 4 GiB, then the 32-bit window. The windows of all bridges on the path are opened or extended; nothing that already has an address moves.
  - Every register is read back. A placement that does not stick is rolled back on the whole path.
  - Without a host window description, only memory BAR0 up to 16 MiB is eligible. Search `0xE0000000–0xEFFFFFFF` after enumeration, respecting existing BARs, bridge windows and platform reservations without expanding bridge windows.
  - Every change is logged: `[kern] pci write bb:ss.f +0xREG OLD -> NEW ok`, the result as `barN SIZE assigned ADDR` or the reason it was not, plus `pci host window`, `pci host reserved` and `bridge bus=.. mem=.. pref=..` lines. BARs still at 0 show `,unassigned`.
- **Logging**: one `[kern] pci bb:ss.f vvvv:dddd barN=ADDR/SIZE,mem64,pref ... pcie rebar@0x...` line per function with BARs. The size of the kernel log follows the RAM (section 37). `/dev/klog` is writable, so servers can log into it.
- **Remaining work**:
  - moving BARs that already have an address (only unassigned BARs are placed, and windows only grow);
  - IOMMU / DMA remapping;
  - 2 MiB device pages on x86_64;
  - Svpbmt write-combining on riscv64;
  - dedicated device windows on ppc/ppc64/mips64/sparc64;
  - QEMU 11 exposes no ReBAR capability, so ReBAR is covered only by the host unit test with a mocked config space.

## 28. Generic I2C/SMBus Subsystem, SMBus Host Controllers, Bus-Neutral `hwmon` & GPU DDC on the I2C Core


- **Layout** (following `net/`, `blk/`, `snd/`, `usb/`, `hid/`):

  | Path | Content |
  |---|---|
  | `include/abi/i2c.h` | client ABI: `I2cFunc` (Linux `I2C_FUNC_*` semantics), `I2cReq`/`I2cResp`, SMBus ops, raw message `kXfer` (max 42 msgs), lease, error codes |
  | `i2c/core/` | `Adapter`/`Algorithm`, `transfer()`, SMBus emulation over raw I2C (incl. PEC CRC-8), `read_reg_block()`, `probe_address()`, `algo_bit` bit-bang algorithm, calibrated `udelay()` (`clock.cc`) |
  | `i2c/busses/` | `smbus_host` shared SMBus 2.0 host engine, `i801` (ICH/PCH), `piix4` (PIIX4, SB800/Hudson/FCH incl. port select), generated PCI ID tables, PCI probe, `ec_smbus` (SMBus of an ACPI embedded controller, see [docs/acpi.md](docs/acpi.md)) |
  | `i2c/sensors/` | chip detection and hwmon providers (`chips.cc`), JEDEC SPD decode (`spd.cc`), generated JC-42.4 manufacturer table |
  | `i2c/i2c-srv/` | the server: adapters, policy, `/dev/i2c`, `/dev/hwmon/i2c` |
  | `hwmon/core/` | bus-neutral hardware-monitoring provider interface |
  | `user/ext2bin/i2c*.cc`, `sensors.cc` | `i2cdetect`, `i2cget`, `i2cset`, `i2cdump`, `sensors` |

- **Core**: an `Adapter` carries `Algorithm` hooks (`master_xfer` for raw I2C, `smbus_xfer` for SMBus-only hosts) plus a functionality mask. `smbus_xfer()` uses the native SMBus path when present and otherwise emulates it with combined messages (Linux `i2c_smbus_xfer_emulated` semantics). `read_reg_block()` uses I2C block reads in 32-byte chunks and falls back to byte reads. No STL, no fixed adapter count: adapters, sensors and DIMMs live in growable `Vec`s.
- **`algo_bit`**: open-drain bit-banging via `BitBangOps{set_lines, get_sda, get_scl?}`, START/repeated START/STOP, ACK/NACK, clock stretching with a limit, optional multi-master arbitration, 9-clock bus recovery (I2C spec 3.1.16). Host test: `i2c/tools/bitbang_test.cc` simulates a bus with EEPROM and stretching slaves (41 checks).
- **SMBus hosts**: `smbus_host.cc` implements the common Intel/AMD register model (HST_STS/CNT/CMD/ADD/DAT0/DAT1/BLOCK_DB, AUX for PEC/E32B) once. `i801` and `piix4` only provide hooks: enable, port select (SB800/FCH SMBus0 port mux in a PM register, through the kernel's `kDevMapSmbusPm`, previous selection restored), I2C-mode block read toggle (`I2C_EN`), SB800 host semaphore (SMBSLVCNT) plus KERNCZ IMC mailbox sleep/wake around block transfers, i801 `INUSE_STS` firmware semaphore, and feature flags. ID tables are generated by `i2c/tools/gen_ids.cc` from Linux `i2c-i801.c` / `i2c-piix4.c` (attributed). As on Linux, i801 sets `HST_EN` when firmware leaves the host disabled (OVMF on q35) and clears `I2C_EN` for normal SMBus operation.
- **Kernel**: `kDevMap` op 3 grants a driver bound to an SMBus function (class 0C:05) or an ISA/other bridge (06:80) its I/O BARs plus the SMBus ports outside BARs: the PIIX4 SMBus base, and on SB800/FCH the SMBus bases and, on KERNCZ with an active IMC, the IMC mailbox. The PM index 0xCD6/0xCD7 stays with the kernel: `kDevMapSmbusPm` (op 26) lets the driver read the SMBus base registers and set the port select bits (docs/device-model.md). `kDevMapPciCfgWrite` (op 10) is an owner-only masked config-space write32 (`abi::PciCfgWrite{value, mask}`) for offsets ≥ 0x40 (`kPciCfgDevSpecific`), so standard header fields stay kernel-owned. Op 5 stays the legacy console I/O port grant; the EHCI USBLEGSUP handoff is `kDevMapEhciHandoff` (op 11).
- **`devmgr`**: `kSmbusRule` (class 0C:05) is matched first. `i2c/busses/match.h` is shared between devmgr and i2c-srv so one ID table decides both binding and driver selection. i2c-srv is spawned on demand when a matching function or ACPI device appears; when it already runs, devmgr writes `scan` to `/dev/i2c/ctl`.
- **i2c-srv nodes**:
  - `/dev/i2c` is a directory of `ctl`, `spd` and the adapter numbers.
  - `/dev/i2c/ctl` lists adapters (`i2c-N name func=0x...`); writing `scan` (superuser) looks for new controllers.
  - `/dev/i2c/spd` holds a decoded DIMM snapshot.
  - `/dev/i2c/<n>` carries binary `I2cReq` + payload writes, then reads `I2cResp` + data, with sizes up to `kI2cIoMax`.
  - `/dev/hwmon/i2c` serves hwmon text; writing `rescan` re-runs detection.
- **Locking and fairness**:
  - Each request is one atomic adapter transaction.
  - A client may hold an exclusive lease for multi-transaction sequences, up to `kI2cLeaseMaxMs`.
  - Requests from other clients queue FIFO behind the lease and are served when it is released or expires. One client cannot starve the bus.
- **Write policy**:
  - Writes to 0x50–0x57 (SPD EEPROMs), 0x30–0x37 (SPD write-protect/page commands) and 0x09–0x0B (Smart Battery charger, manager, battery) are denied with `kI2cErrDenied` unless the request carries the force flag (`-f` in the tools).
  - Reads are always allowed.
  - `i2cdetect` read-probes these ranges like Linux `i2cdetect` (quick-write would be unsafe on EEPROMs).
- **Sensor detection** (Linux-style, read-only, citations in `chips.cc`). Nothing is written to an unknown device during probing.
  - LM75/LM75A: unused bits, register mirroring and cycling (`lm75_detect`).
  - TMP75/TMP105/TMP175: a weaker heuristic, since these chips have no ID register and Linux does not auto-detect them.
  - JC-42.4 DIMM thermal sensors: reserved bits plus the generated JEDEC manufacturer table (`jc42_detect`).
  - TMP421/422/423/441/442: `tmp421_detect`.
  - EMC1402/1403/1404 and the QEMU `emc141x` model: `emc1403_detect`.
  - SPD5118 hub: `spd5118_detect`.
  - SPD DDR3, DDR4 and DDR5:
    - Decoded fields: type, size, module type, ECC, CRC check, JEP106 manufacturer and part number.
    - Speed is snapped to the nearest JEDEC grade, a multiple of 400/3 MT/s.
    - DDR4 page 1 needs the 0x36/0x37 page-select write, which is forced-only.
- **hwmon provider interface** (`hwmon/core/hwmon.{h,cc}`), bus-neutral:
  - A provider registers `hwmon::Device{ops, priv, chip, bus, addr}` in an intrusive `Registry`.
  - `DeviceOps{channels(), info(ch) -> ChannelInfo{type, index, label}, read(ch, int64_t*)}` exposes the device's channels.
  - Types and units: temp (mC), in (mV), curr (mA), power (uW), energy (uJ), fan (rpm) and humidity (m%).
  - Each provider serves `/dev/hwmon/<provider>` with one line per channel: `chip=.. bus=.. addr=0x.. ch=temp1 type=temp value=N|fault|error=N unit=mC label=..`.
  - `format_device()` and `read_slice()` render the text, and `parse_line()` parses it.
  - The `sensors` command enumerates `/dev/hwmon/*` and groups the output by chip; `-u` prints the raw lines.
  - The I2C chip drivers are one provider. CPU/PCH thermal sources can register through the same interface without I2C.
- **SHM read convention**: a service reply of 0 to an SHM `kRead` is completed as the full `sqe.len` unless `kSqeFlagWaitReply` is set. Text nodes therefore NUL-terminate short slices (`hwmon::read_slice`, iso9660 convention), and readers use chunks of at most 2047 bytes, stopping at a short read or a NUL.
- **GPU DDC**:
  - ati-radeon, matrox-mga, intel-i915, intel-i965, amd-r300 and amd-gcn drive their DDC GPIOs as `i2c::BitBang` adapters.
  - Each driver provides SCL sensing: radeon `GPIO_Y_1`, AVIVO/DCE `DDC1Y` bit 0, Intel `GPIO_CLOCK_VAL_IN`, Matrox `XGENIODATA` bit 1.
  - Timing is VESA DDC: a 10 us half period and a 2.2 ms stretch limit.
  - The EDID block is read with `edid_read(i2c::Adapter&)`. The parser stays in `gpu/drivers/common/edid.h`.
  - The former private helper `gpu/drivers/common/i2c.h` is removed.
  - gpu-srv links the core objects and calibrates `udelay()` at start.
- **Adoption plan for nv-fermi display and intel-xe** (their DDC/GMBUS code lives on other branches and is not changed here):
  - Hardware DDC engines (Intel GMBUS, NVIDIA I2C/AUX engines) become an `Adapter` with a native `Algorithm::master_xfer`. A register write followed by a read maps onto one combined transfer, the GMBUS index cycle.
  - Raw GPIO pin pairs become `i2c::BitBang` adapters through `BitBangOps`, as in the six migrated drivers. Linux `intel_gmbus` keeps the same split: GMBUS first, with a GPIO bit-bang fallback on timeout.
  - EDID retrieval then uses `edid_read(Adapter&)`. DP AUX is a separate transport and stays outside this layer.
  - Done for NVIDIA Tesla/Fermi: `gpu/drivers/nv-common/ddc.cc` drives the NV50-style GPIO buses through `i2c::BitBang`; an outer `Adapter` switches shared G94+ pads to I2C mode around each transfer. Multi-block E-DDC uses `edid_read_all(Adapter&, Vec&)` in `common/edid.h`.
  - Publishing GPU-owned DDC adapters through i2c-srv (`i2cdetect` on monitor buses) needs a cross-server adapter proxy and is future work.
- **QEMU coverage**:
  - q35 (ICH9 i801) and pc (PIIX4) with `-device tmp105/tmp421/emc1413`; SPD images are loaded with forced `i2cset` (generator `tmp/spdgen`). Temperatures are set via HMP `qom-set`.
  - QEMU `pm_smbus` ends byte-wise I2C block reads with INTR and no final BYTE_DONE. The host engine accepts this (`kDoneByIntr`).
  - ati-vga covers radeon DDC/EDID.
- **Remaining work**:
  - SPD5118 2-byte addressing mode and DDR5 SPD writes.
  - The DDR4 page-1 decode is unverified, because QEMU cannot emulate the SPD page commands.
  - Host Notify is polled, not IRQ-driven.
  - PIIX4 force-enable of a firmware-disabled host is not implemented.
  - ACPIMMIO-only FCHs (CD6h/CD7h decode disabled) are detected and skipped, not driven through MMIO.
  - No cross-server proxy yet for GPU DDC adapters.
  - Of the migrated GPU drivers only ati-radeon DDC is exercised in QEMU (`-device ati-vga`); matrox-mga, i915, i965, r300 and gcn are build-verified until tested on hardware.

## 29. CPU Temperature: Intel `intel-temp`, AMD `amd-temp`, CPU Topology & Read-Only MSR/SMN Access

- **HAL ops** (`include/hal/hal.h`, all optional, read-only):
  - `cpu_topology(CpuTopology*)` decodes the calling CPU: hardware id, package, die, core, thread and node.
  - `cpu_reg_read(reg, out)` reads an arch CPU register on the calling CPU (x86: MSR).
  - `sideband_read(space, node, addr, out)` reads a platform sideband register (x86: AMD SMN, Fam15h D0F0xBC).
  - Results are `kHwRegOk`, `kHwRegDenied` (not allow-listed), `kHwRegFault` (access faulted) or `kHwRegAbsent`.
  - The arch HAL owns the allow-lists; the generic kernel only checks capabilities. Non-x86 HALs leave the ops null.
- **x86 implementation** (`hal/common/x86_cpu.h` pure and host-testable, `hal/common/x86_hwreg.h` HAL glue):
  - Topology is a port of Linux `topology_common.c`/`topology_ext.c`/`topology_amd.c`: CPUID 0x1F, 0x80000026, 0x0B, legacy leaf 1/4, AMD 0x80000008/0x8000001E and the Fam10h NodeId MSR (0xC001100C). Package = APIC id >> die-group shift, die = APIC id >> tile shift, core = package-relative APIC id >> SMT shift.
  - MSR allow-list: 0x17 platform id, 0xEE EXT_CONFIG, 0x19C IA32_THERM_STATUS, 0x1A2 MSR_TEMPERATURE_TARGET, 0x1B1 IA32_PACKAGE_THERM_STATUS, the counters of intel-power (`msr_counts_power()`) and the registers of the speed control. Everything else returns denied without executing `rdmsr`.
  - `rdmsr` is #GP-safe by **exception fixup**: `hal_rdmsr_safe()` in `trap.S` and the trap handler resumes a kernel #GP at `hal_rdmsr_insn` at `hal_rdmsr_fault` (returns 1). CPUID.1:EDX.MSR gates the instruction. A boot self-test reads x2APIC MSR 0x802 in xAPIC mode, or the missing DFR (0x80E) in x2APIC mode, and logs `[hal] rdmsr #GP fixup self-test OK`.
  - SMN: AMD/Hygon root complexes (class 06:00 at bb:00.0) and node devices (00:18+n.3) are counted; one root per node is mapped like `amd_smn_init()`. The 0x60/0x64 index/data pair is serialized by a spinlock; an all-ones read is reported as a fault. Allowed SMN addresses: 0x59800 (Tctl) and the CCD banks 0x59800 + 0x154/0x300/0x308, 12 dwords each. Fam15h M60h/M70h: D0F0xB8/xBC offsets 0xD8200C64 and 0xD8200CA4 only.
- **Kernel ABI** (`include/abi/hwreg.h`):
  - `kDevMap` op 8 `kDevMapCpuReg` (aux[0] CPU, aux[1] MSR, 64-bit result) and op 9 `kDevMapSideband` (aux[0] node, aux[1] address, aux[2] space, 32-bit result).
  - Both require the new capability `kCapHwmon` (bit 7) or `kCapSuper`. `kCapHwmon` also allows op 4 config reads of host bridges (class 06:00); there is no write path.
  - A remote CPU is served by IPI through a per-CPU request/ack mailbox. The target answers in `on_ipi()` or while it spins on `g_kern_lock`. The caller waits with a bounded timeout (`kErrTimedOut`). Offline CPUs return `kErrNoEnt`, faults `kErrIo` (new), denied registers `kErrPerm`.
  - `/proc/cputopo`: one line per online CPU, `cpu=N hwid=0x.. package= die= core= thread= node=`, recorded at bring-up.
- **Providers** (`hwmon/drivers/{intel-temp,amd-temp}`, decode logic in `hwmon/cpu/`):
  - Both register `hwmon::Device`s with the bus-neutral provider interface and serve `/dev/hwmon/intel-temp` and `/dev/hwmon/amd-temp`. The `sensors` command reads them.
  - Built for x86 and x86_64 only, installed to `/ext2/drv` and part of the boot image, so that a netboot without a disk has them. Interactive and GUI images start devmgr at boot. It spawns them once with `kCapServer | kCapHwmon`: intel-temp on GenuineIntel, amd-temp when a node function 3 PCI ID from Linux's amd-temp table is present. init gives devmgr `kCapHwmon`.
  - Parameters from `/proc/cmdline`: `intel-temp.tjmax=N`, `intel-temp.force` (skip the CPUID DTS check, for testing the MSR path), `amd-temp.force` (ignore erratum 319).
- **intel-temp** (port of Linux `coretemp.c`):
  - Requires CPUID.06H:EAX bit 0 (DTS); the package sensor requires bit 6 (PTM). Otherwise it logs `[intel-temp] no digital thermal sensor (...)` and exits.
  - One device per die, ranked like `topology_logical_die_id()`: `intel-temp-isa-NN`, `temp1` = "Package id N", `temp<core id + 2>` = "Core N". Each core is read on its lowest-numbered online CPU. A core whose status MSR is unreadable is skipped, as in Linux.
  - TjMax: MSR 0x1A2 bits 23:16 (re-read on every access), else `intel-temp.tjmax`, else `adjust_tjmax()`: host bridge table, model-name table, model/stepping table (Atom), then the Core 2 mobile/EE heuristics with MSRs 0x17 and 0xEE.
  - Temperature = TjMax − IA32_THERM_STATUS[22:16]. Like Linux, the valid bit is ignored; it is only reported in the start-up log, together with the target temperature.
- **intel-power** (`hwmon/drivers/intel-power`, tables in `hwmon/cpu/intel_power.cc`): energy and idle state counters as `/dev/intel-power`, superuser only, for the `powerstat` command. See [docs/power-management.md](docs/power-management.md).
- **amd-temp** (port of Linux `k10temp.c`, `amd_nb.c`):
  - One device per node: `amd-temp-pci-XX`. Fam10h–16h read F3xA4 through config space; Fam15h M60h/M70h use D0F0xBC; Zen (family ≥ 17h, Hygon 18h) uses SMN 0x59800.
  - `temp1` Tctl, `temp2` Tdie when the Tctl offset table matches, `temp3+` Tccd1..12 for CCDs whose valid bit is set. The CCD bank and count come from the family/model table.
  - Range select (Zen) or Tj select 11b subtracts 49 °C. Erratum 319 (Fam10h socket F / AM2+ with DDR2) disables monitoring unless `amd-temp.force` is given. HTC crit/hysteresis and the 70 °C pre-Zen max are logged.
- **Generated tables**: `hwmon/cpu/tools/gen_tables.cc` is a C++20 host tool. It extracts the TjMax tables, the amd-temp PCI IDs and the Tctl offsets from a Linux tree into `intel_temp_tables.h`/`amd_temp_tables.h` with source attribution.
- **Tests**:
  - Host unit test (`tmp/cputemp-test`) covers topology decode against this host's sysfs and synthetic Intel/AMD CPUID dumps, the allow-lists, TjMax selection, DTS math, the valid/crit bits, amd-temp model configuration, Tctl/Tdie/CCD decode, HTC and erratum 319.
  - QEMU runs cover absence logging and SMP topology labelling. KVM `-cpu host` with `intel-temp.force` exercises the #GP fixup on local and remote CPUs (KVM injects #GP for MSR 0x19C).
- **Limits**:
  - The hwmon interface has no crit/max/alarm attributes, so these are only logged.
  - Channel indices are 8-bit (core ids > 253 are clamped).
  - Without CPU hotplug, topology is recorded once.
  - SMN root discovery covers PCI segment 0 only.
  - K8 (`k8temp`) and the Yonah AE18 microcode check are not ported. Both need register writes.

## 30. Programmable Pipe ABI, GPU Feature Levels, libGL GLSL & NVIDIA Fermi (`nv-fermi`)

### 30.1 Feature levels (`include/abi/drm.h`: `PipeLevel`, `kPipeFeat*`, `PipeCaps`)
The generic GL/VK layers stay vendor neutral: they ask gpu-srv what the executing backend provides
(`DrmOp::kPipeCaps`, 128-byte `PipeCaps` written to client SHM) instead of naming drivers.
- `kNone` (0) no 3D acceleration; `kFixed` (1) fixed function only: the legacy 3D commands (0x0100+) are
  accelerated and the pipe runs in software; `kSm2` (2) programmable fragments with static limits;
  `kSm3` (3) vertex + fragment programs with flow control and vertex texturing; `kSm4` (4) integer ops,
  unbounded programs, texture arrays, 8 render targets, instancing.
- `level` is what the pipe commands provide (software fills the gap), `hw_level` what the GPU accelerates;
  `features` (`kPipeFeatHw`, `VertexHw`, `Fallback`, `FlowControl`, `VsTexture`, `Npot`, `Tex3d`, ...) and the
  limits (texture sizes, units, targets, attributes, varyings, constant vec4s, instruction/temp counts, point
  size, line width; 0 = no fixed limit) refine it.
- Drivers report through `FbDev::pipe_caps`. Without the hook gpu-srv reports the software pipeline
  (`sw_pipe_caps`, level `kSm4`) with `hw_level` `kFixed`/`kNone` from `hw_3d_accel`.
- Per-draw fallback: a linear-layout driver (no `pipe_tex_size`) may reject a shader; gpu-srv then keeps the
  software program and runs that draw on the CPU over mapped VRAM (`kPipeFeatFallback`). Such a driver may also
  reject a single resolved draw through the optional `pipe_draw_supported` hook (unsupported state such as
  stencil); software programs of driver-compiled shaders are created on first need. Tiled-layout drivers
  must accept every validated module.

### 30.2 Pipe ABI (0x0200–0x0219, `kDrmCapPipe`)
Shader modules are the serialized `gpu/core/shader` IR (`kPipeShaderCreate` inline, `kPipeShaderCreateBo` from a
buffer for modules larger than one command stream). State is per client and persists; buffers (`kGemFlagBuffer`)
and typed textures (`kGemFlagTexture` + `PipeFmt`, full mip chains) are GEM objects, written in order with
draws (`kBufWrite`, `kTexWrite`). gpu-srv resolves only the bindings the bound shaders and vertex layout use, so
stale handles on unused slots never fail a draw.

### 30.3 libGL on the pipe (`gpu/gl/gl_glsl.cc`, internals shared via `gpu/gl/gl_int.h`)
- With `kDrmCapPipe` and `PipeCaps.level >= kSm2` libGL reports GL 2.1 / GLSL 1.20; otherwise GL 1.5 on the
  legacy commands. Without a current program every GL 1.x call keeps the legacy path, so fixed-function-only
  hardware keeps its acceleration.
- GLSL: `gpu/core/shader/glsl` compiles and links (one shader object per stage; a missing stage gets a
  fixed-function stand-in). One uniform buffer (binding 0) shared by both stages, inline up to one command
  stream, else a per-program GEM buffer bound with `kPipeBindConstBuffer`. Built-in state uniforms
  (`gl_ModelViewProjectionMatrix`, normal matrix, lights, material, fog, point, depth range, texture matrices)
  are recomputed per draw from the GL state; locations encode uniform index and array element.
- Vertex data: GL buffer objects get GPU copies refreshed on change and are fetched directly when the format
  maps to a `PipeFmt`; client arrays and other formats are converted to float and streamed (one stream buffer
  that holds at least two draws). Draws are rebased to the lowest referenced vertex (`base_vertex`); quads,
  quad strips and polygons become triangle lists keeping GL's provoking vertex.
- Textures keep the legacy BO for the fixed-function path and a typed B8G8R8A8 copy with a full mip chain for
  programs; render-to-texture is copied to the typed copy with `kPipeBlit` when the FBO is unbound.
- GL conventions: viewport `{x, fb_h - y_gl, w, -h}`, scissor flipped to top-left, `kPipeRsFragCoordLowerLeft`,
  GL CCW = `kPipeRsFrontCcw`, clip z in [-w, w], last-vertex provoking.
- Host test `tmp/gl-glsl-test` runs gl_glsl.cc through gpu-srv's decoder (`pipe_srv.cc`) and the software
  pipeline: objects/logs, uniforms, client arrays, VBO/IBO, primitive conversion, textures, built-ins,
  immediate mode, depth, scissored clears, colour mask, points.

### 30.4 NVIDIA Fermi (`gpu/drivers/nv-fermi`, `nv-common`)
GF100-class driver from the PS3 RSX / nouveau reference notes: VM, FIFO channel, GR context, 2D/M2MF
acceleration and the pipe hooks with the SM20 backend (`cg/`: instruction selection, register allocation,
emission; cross-checked with `envydis`). Reports `kSm4` with Mesa nvc0 limits. Hardware notes:
`docs/nv-fermi-vm-fifo.md` (VM, channels, FIFO), `docs/nv-fermi-gr.md` (PGRAPH context, firmware),
`docs/nv-fermi-3d.md` (2D/M2MF/3D methods, SM20 encodings). Not yet verified on hardware:
QUADOP lane order for manual TXD, conversion saturation, TXQ layouts, linear colour + block-linear zeta,
viewport Y, same-handle 2D blit overlap, the 0x100c10 flush page.

### 30.5 Pending
- libvk still uses the legacy commands; the SPIR-V frontend (`gpu/core/shader/spirv*`) and TGSI backend
  (`tgsi.cc`, for virtio-gpu/virgl pipe hooks) are built and tested on the host but not yet wired to it.
- 32-bit PowerPC without `fsqrt` (G3/G4) uses the exactly rounded software `fmath::sqrt`; 64-bit
  integer to float conversions go through `fmath::i64f` on 32-bit targets (no runtime helpers).

### 30.6 NVIDIA Fermi Display: EVO Modesetting & Hardware Cursor (`gpu/drivers/nv-common/{disp,bios,init,ddc,pll}.cc`)
GF100 carries nouveau's GT214 display class (`gt215_disp`). After the accel bring-up, `disp_init()` shadows
the VBIOS, parses DCB 4.x/CCB/IED/PLL tables, finds the output the VBIOS lit from the armed SOR/DAC state,
reads EDID over bit-banged DDC, takes the display over from the VBIOS (`0x6194e8`), starts the EVO core channel
(4 KiB VRAM push buffer, RAMHT + GF100 ctxdmas, notifier round trip) and the cursor PIO channel, then
modesets to the EDID preferred mode (else the boot raster) with one core UPDATE. Supervisor interrupts are
polled: OffInt/OnInt IED scripts run in the VBIOS init interpreter, VPLLs use the gt215 fractional-N
calculation, RG/SOR clock dividers follow nouveau. Scanout is the core surface (pitch `ALIGN(w,64)*4` at
the boot framebuffer address); `hw_set_scanout` moves it (vsync flips wait for the notifier),
`hw_cursor_set/move` use a double-buffered 64x64 A8R8G8B8 image and the PIO hot-spot point. Mode timings
come from EDID (DTD/CEA/est/std/range), DMT tables generated from `drm_edid.c` (`common/gen/dmtgen.cc`) and CVT.
The display, VBIOS, init-script, PLL and DDC code is shared with the Tesla driver in `gpu/drivers/nv-common/` (§30.7).
Any failure leaves the VBIOS framebuffer as adopted and reports the reason in `hw_info`; TMDS and CRT only.
Register/method notes, nouveau citations and the hardware bring-up checklist: `docs/nv-fermi-display.md`.
Host test `tmp/nvdisp-test` (mock MMIO: EVO push/supervisor/I2C EDID slave simulator, GF100 and Tesla
classes, PLL and init-script cases) — 162 checks pass.

### 30.7 NVIDIA Tesla (`gpu/drivers/nv-tesla`, `nv-common`)
NV50 family, G80 through GT21x plus the MCP7x/MCP89 IGPs (8400 GS/8400M: G86, G98, GT218), chip from
`PMC_BOOT_0` via a table of ops (BAR flush, PLL map/programming, I2C pads, init quirks), display class,
PFIFO flavour, page-directory offset, FB trap value and 3D class. `probe_nv_pci` tries Tesla, then Fermi.
Probe: PTIMER, devinit via the shared init interpreter when the card is not POSTed, VRAM sizing, BAR VM
(BAR1 linear over VRAM after a PRAMIN-vs-BAR1 linearity check), channel VM with all VRAM at 0x0100000000.
Display is the shared EVO code (§30.6) with the per-class differences (507d/827d/837d/887d/857d, SOR
count/state register, g94 SOR workaround, nv04/gt215 VPLLs); without a firmware framebuffer the first
TMDS/CRT output with an EDID is lit cold. Acceleration: nv50/g84 PFIFO with a GPFIFO channel (nouveau's
per-chip instance layout, VM ctxdmas, RAMHT, `SET_REFERENCE` fences at USERD 0x48), PGRAPH init with
the context program and default values generated at runtime by a port of nouveau `ctxnv50.c` (MIT),
2D class 0x502d for `hw_fill_rect`/`hw_blit_2d`/SIFC mono expansion, and the 3D class (0x5097/0x8297/...)
for the fixed-function hooks with programs compiled from the shader IR by the G80 code generator
(`nv-tesla/cg/`). Zeta is disabled while the colour target is pitch, and the CPU layout of zeta storage is
opaque, so depth draws render into block-linear colour and zeta copies that are written back with 2D copies
at the end of each command buffer, before 2D work, flips and software fallbacks. G80-G98 have no Z16 zeta:
the driver reports `hw_depth24` (`kDrmCapDepth24`) and libGL allocates Z24S8 depth. At most two command
buffers are queued. Any failure keeps the display (or the adopted framebuffer) unaccelerated and is
reported in `hw_info`. No programmable `gpu::pipe` tier or interrupts yet.
Hardware notes and bring-up checklist: `docs/nv-tesla.md`; 3D spec `docs/nv-tesla-3d.md`. Host tests
`tmp/nvt-test` (ctxprog/values vs. the original `ctxnv50.c` for 15 chipset variants; probe, PFIFO, MMU, 2D
and 3D on a simulator) — 394 checks, and `tmp/g80-test` (code generator).

Host test `tmp/nvdisp-test` (mock MMIO: EVO push/supervisor/I2C EDID slave simulator) — 125 checks pass.

### 30.8 Intel DG1 3D (`gpu/drivers/intel-xe`: `rcs.cc`, `eu/`, `render*.cc`)
RCS0 shares the execlists engine with the blitter (`engine.cc`): `gen12_rcs_offsets` context image, MCR steering,
the DG1 GT/engine/context workarounds and a `PIPE_CONTROL` self-test. `eu/` holds a Gen12 encoder and a port of
Mesa's software scoreboard (bit-exact against Mesa 21.3.9 `brw_eu_emit`, Mesa's validator and scoreboard tests,
plus an independent hazard model), and a SIMD8 VS/FS backend for the shader IR, tested on a host EU simulator
against the IR interpreter. 3D state is packed with functions generated from Mesa genxml (`gen/genxml.cc`); each
draw is one batch with full state, in iris order. gpu-srv surfaces stay linear: Y-tiled depth buffers and the
Intel 2D layout for mipmapped, array, cube and 3D textures are driver-side shadows converted by RCS copy draws
(UINT aliases for depth; stencil byte of Z24S8 preserved). Reports `kSm4`; stencil testing, smooth lines and 1D
arrays run in software per draw (`pipe_draw_supported`). Host test `tmp/xe-test` decodes every batch with Mesa's
`intel_batch_decoder`. Design, citations, unverified hardware facts and the bring-up checklist:
`docs/intel-xe.md`; not yet run on hardware.

## 31. Remote Login (`rshd`): Dynamic PTYs, stdio Inheritance & TCP Passive Open

`telnet <host> 2323` (or `nc`) authenticates with a password and runs the interactive `sh` on a
pseudo-terminal: line editing, history, tab completion, external programs with their stdin/stdout/stderr
on the session, `Ctrl-C`, and several sessions at once. Setup on real hardware: `docs/remote-login.md`.

### 31.1 PTYs (`srv/cons-srv`, `/dev/pts`)
- `PtyTable` is a growable `gpu::Vec<Pty*>`. `pts/0` and `pts/1` are fixed for the self-tests; term and rshd take dynamic ones. Opening
  `/dev/pts/ptmx` allocates (or recycles) a dynamic PTY and returns its ctl fid. A ctl read reports
  `pty=N fg=PID raw=R echo=E hup=H`. Only the allocating task may open a dynamic PTY's `master`.
- Queues are `ByteQueue`s (power-of-two ring growing on demand): input up to 64 KiB, output up to 1 MiB.
  Storage above 4 KiB is released once drained.
- Line discipline (cooked mode, master writes): CR→LF; BS/DEL erase and `Ctrl-U` kills the line; `Ctrl-C`
  flushes input, echoes `^C` and sends `SIGINT` to the foreground task. `Ctrl-D` at the start of a line is
  end-of-file (a slave read returns 0 once), elsewhere what was typed of the line can be read without a
  newline. The console and the serial ports use the same `LineQueue`. Echo (`echoon`, default off) writes LF as CR LF and controls
  as `^X`. In raw mode (`rawon`, used by sh's line editor) bytes pass unchanged.
- Read semantics: master → data, 0 when empty, `kErrReset` after a hangup once drained. Slave → a complete
  line (cooked) or any data (raw), `kErrAgain` while none, `kErrReset` after a hangup.
- Ctl commands: `reset`, `rawon`, `rawoff`, `echoon`, `echooff`, `fg <pid>`, `hangup` (drop input, fail
  slave reads, `SIGHUP` the foreground task), `free` (hangup and discard output; fixed PTYs refuse).
  Closing a dynamic PTY's master hangs it up; the slot is recycled once no role is open.

### 31.2 Kernel
- `kSpawn` `aux[2]`: `kSpawnStdio` (bit 32) passes the caller's fds in bits 16–31 / 0–15 as child fd 0 / 1,
  `kSpawnStderr` (bit 33) passes bits 48–63 as fd 2; `0xFFFF` skips a slot (`abi::spawn_stdio()`).
  Inheritance bumps pipe and socket reader/writer counts for every slot, matching `handle_close`.
  `kExec` keeps all descriptors except those with `kOpenCloseOnExec` (`docs/poll.md`).
- `kSigHup` (1). Tasks holding `kCapConsole` may send it like `SIGINT`, so cons-srv can hang up a session.
- x86_64 now passes a kernel command line to `/proc/cmdline`: UEFI `LoadedImage` load options
  (UCS-2, read before `ExitBootServices`), Multiboot (`flags` bit 2), and the Linux boot protocol
  (`cmd_line_ptr` / `ext_cmd_line_ptr`). It is kept in UTF-8, 255 bytes at most.

### 31.3 net-srv: passive open from the wire
- A SYN to a port announced by a listener creates a `kSynRcvd` conn (ISN, MSS/window scale) and is
  answered with SYN|ACK. The handshake-completing ACK makes it `kEstablished` and queues it on the
  listener's accept ring (RST when full). At most 4 half-open conns per listener; the oldest is
  replaced. A SYN to a port without a listener gets RST|ACK.
- Every wire conn remembers its next-hop MAC (`nh_mac`): the gateway for active opens, the SYN's source
  MAC for accepted ones. On-link peers are therefore reachable without a gateway entry.
- Received frames are drained without blocking on listen reads and when the server goes idle, and ARP
  requests for our address are answered there too.
- New ctl verb `nonblock`: data reads return `kErrAgain` instead of waiting for the next segment. New
  file `/net/tcp/N/remote` returns `addr!port` of the peer.
- `announce` refuses a port that already has a listener (`kErrExists`). Closing one end of a loopback
  pair marks the other end closed, so its reader sees end-of-stream.

### 31.4 rshd (`user/rshd`)
- Configuration: `rshd.password=` and `rshd.port=` (default 2323) from `/proc/cmdline`; `--password`,
  `--port`, `--once` from its arguments take precedence. Without a password it logs
  `rshd: remote login disabled (no rshd.password= on kernel command line)` and exits 0.
- One task, non-blocking event loop over a growable `gpu::Vec<Session*>`. When nothing moved it waits with
  `kPoll` ([docs/poll.md](docs/poll.md)) for the files that it would use next and for the nearest deadline, so
  an idle session costs nothing. All I/O uses one SHM page with `kSqeFlagWaitReply`, so every status is exact.
  Per-direction backlogs (64 KiB) stop reading a source whose sink is slow.
- Telnet (RFC 854): offers `WILL ECHO` and `WILL SGA`, refuses other options, skips subnegotiation,
  handles `IAC IAC`, maps `IP`/`EC`/`EL` to `Ctrl-C`/DEL/`Ctrl-U`. Input CR LF, CR NUL and bare LF become CR;
  output LF becomes CR LF and 0xFF is doubled. A raw `nc` client works the same way.
- Login: banner with `/etc/hostname` (else `/ext2/etc/hostname`) and `/proc/version`; `Password:` without
  echo; constant-time comparison; 2 s delay after a failure, 3 attempts, 60 s timeout. Successes and
  failures are logged with the peer address.
- Session: `ptmx` → PTY N, `echoon`, open the master, spawn `sh --pty /dev/pts/N/slave` with rshd's own
  capabilities. sh gets one end of a pipe as descriptor 0, which hangs up when sh ends; then the remaining output is forwarded, the TCP
  connection is closed and the PTY freed. A vanished client hangs up the PTY and sends `SIGHUP` to sh,
  which is killed after 2 s if it is still running.
- init starts rshd with `kCapSuper | kCapSpawn | kCapBind` (the capabilities of the console sh) only if
  `/proc/cmdline` contains `rshd.password=`, after sh (#7). A crash (non-zero exit) is noticed when init
  next serves `/proc/svc`, and rshd is restarted up to 5 times.

### 31.5 sh and libc
- `sh --pty`: the slave is fd 0/1/2 of foreground external commands without redirections and the stderr
  of every pipeline stage and background job. A hangup (hard read error) or `Ctrl-D` on an empty line
  exits sh. The line editor sleeps 10 ms when the PTY is idle. sh's own output to the PTY waits for
  cons-srv, so a full output queue holds sh back instead of dropping text.
- libc asks servers for data without waiting there, and waits with `kPoll` unless the file has `O_NONBLOCK`
  (`EAGAIN`). 0 and `kErrReset` are end-of-file. `waitpid()` supports `WNOHANG`.

### 31.6 Tests
- `rshtest`: `rshd --once --port 2324 --password selftest` over loopback telnet. Checks the banner and
  login, line editing (`echx<DEL>o pty-rsh-ok`), `/ext2/tmp/bin/wc` (a copy of `/boot/wc`) reading `one two` from the PTY until
  `Ctrl-D`, and `exit` closing the connection with rshd exiting 0 → `[sh] rshd_pty OK (rx=pty-rsh-ok exit=0)`.
  Port 2324 keeps the test clear of a daemon configured on 2323.
- `scripts/rshd-e2e.cc` (host C++, `rshd-e2e <port> <password>`) drives a QEMU guest through
  `hostfwd`: login, `ls`, `/proc/cmdline`, an external ELF on PTY stdio, `Ctrl-C`, history, tab
  completion, two concurrent sessions, rejected passwords and a dropped connection.

### 31.7 Limits
- The password travels in clear text (telnet) and is readable by every local task via `/proc/cmdline`.
- Writers that do not wait for replies (external tools) can lose output when the 1 MiB PTY output queue
  is full.
- rshd uses 4 descriptors plus 3 per session. Descriptors per task and pipe memory follow the RAM (section 37).
- Background jobs keep running after a hangup. Any task may open a PTY slave or ctl; only the master is
  owner-restricted. No TCP keepalive, so a silently vanished peer is noticed only when output fails.
- mips64 passes no kernel command line, so rshd cannot be configured at boot there.

## 32. Serial Console Input & Read Offsets

- **IRQ-driven console RX** (`srv/cons-srv`, `kern/main.cc` `handle_ipc_recv`): `kIpcRecvAny` takes
  `kIpcRecvWakeIrq` (a claimed IRQ in `aux[0]` also ends the wait, returning 0) and `kIpcRecvTimeout`
  (`aux[1]` ms). cons-srv waits on its UART IRQ, sets the 16550 FIFO trigger to 8 bytes and moves
  bytes received while it transmits to a staging queue, so input at full baud is not overrun.
  Interactive reads (`file_offset` 1) are parked until a line (cooked) or any byte (raw) arrives;
  Ctrl-C answers them empty. Where the IRQ is missing, parked reads poll every 10 ms; until the first IRQ
  arrived the UART is checked once a second, and not at all without a UART. Reads of a PTY slave are parked
  the same way. Before it writes a late answer the server asks with `kReplyQuery` whether the reader still waits.
- **Shell**: input read past a newline is kept for the next line; `sh_print` waits for each write's
  reply, since 16 queued writes plus the one being transmitted would reuse an output chunk.
- **Read offsets**: every text file honours the read's `file_offset`, so readers loop to EOF.
  Servers slice generated text with `usr::read_slice`/`read_window`; status files that run an action
  (`/net/ping6`, `/net/ip6`) run it only at offset 0. Streams (`/net/tcp/N/data`, `listen`, console,
  HID) ignore it. Kernel files use `emit_read_result`, or `emit_read_span` for data already at the
  offset.

## 33. Wait Deadlines & SIGPIPE

- **Stale deadlines** (`kern/main.cc` `dispatch_sqe`): `sleep_until_tick` records the opcode that armed
  it (`Task::sleep_op`: `kSleep`, `kIpcRecv` timeout, IRQ-wait timeout). A different opcode clears a
  deadline left by a wait the caller did not retry, so it cannot wake a later IPC or child wait early.
- **SIGPIPE** (`abi::kSigPipe` = 13): a write to a pipe without a reader returns `kErrReset` and queues
  SIGPIPE, delivered when the syscall completes; the default action ends the writer (`yes | head`,
  a capture whose reader stopped). sh ignores it; spawned tasks start with default handlers.
- **Boot test tools**: ext2test fetches through `/ext2/bin/httpget` (see BUGS.md, Rivr nc) and runs
  `top -b -n 1`; nc treats `POLLNVAL` like a hangup, so a missing stdin no longer makes it spin.

## 34. Terminals, Pipelines & Storage Robustness (PRs #14–#24)

- **Controlling terminal**: Opening `/dev/tty` uses the caller's terminal independently of
  descriptors 0–2. The shell launcher sets `kSpawnTty` with the read/write terminal fd in
  `offset`. Ordinary spawns and forks inherit the association, exec preserves it, and
  `kSpawnDetach` clears it for a new child. A process can attach or detach with
  `TIOCSCTTY` or `TIOCNOTTY` on the terminal. This is per process, without POSIX job control.
  The association does not hold a slave open. The kernel checks the server epoch and
  cons-srv checks the PTY generation and hangup state before each reopen. A missing or
  revoked terminal gives `ENXIO`. Use `/dev/cons` for the system console.
- **Terminal query** (`abi::OpCode::kIsatty` = 53, `abi::kServeTerminal`): servers registered with
  `kServeTerminal` answer `kIsatty` per descriptor (PTY slave 1, master 0; console and UART 1). The kernel
  answers 0 for files, pipes and services without the flag, and 1 for the unbound stdio of a console
  task. Serve flags are named: `kServePrefix` = 1, `kServeBatch` = 2, `kServeTerminal` = 4.
- **sh output and pagers**: with a piped stdout, sh writes builtin output to fd 1. Otherwise, the last
  stage of a pipeline gets the terminal only in interactive mode, so `ls | less` pages while scripts
  capture. Before such a foreground stage starts, sh returns unread typeahead through the PTY control
  file (`inject <bytes>`), so keys typed ahead reach the pager.
- **ext2 safety**: rename refuses to move a directory below itself (ancestor walk via `..`). Truncation
  collects released blocks and frees them only after the inode write succeeds, so a failed write cannot
  leave a block both referenced and free. `ftruncate` on devices returns `kErrNotImpl`.
- **CPU time**: `kWait` with `kWaitCpuTicks` reports the child plus its waited-for descendants, as
  POSIX counts them for the parent.
- **Block devices**: a virtio-blk timeout resets the device and programs queue 0 again, and the ISR is
  acknowledged before the used index is checked. AHCI state is per controller, and `BlkDev::release`
  stops a probed engine when the PCI bind is lost. devmgr kills and reaps a driver that lost its bind.
- **Addresses of mappings**: the kernel chooses them for `kMap`, `kShmMap`, `kDmaAlloc` and device registers when a
  program passes 0. Servers need no fixed addresses (`usr::DmaMem` in `user/common/dma_mem.h`). Fixed mappings are refused
  inside a VMA.
- **Wall clock**: mac99 reads CUDA GET_TIME once and advances it by the timebase. SGI O2 reads its
  DS17287 (MC146818 layout, register n at +n·0x100), and x86 reads the CMOS through the same
  `hal::mc146818_unix_secs`. Boards without an RTC report 0 instead of a fabricated date.
- **UDP datagrams**: the receive queue is bounded by the connection buffer capacity. A short read
  returns the truncated datagram, with its length field set to the bytes delivered, and drops the rest.
- **User heap**: `usr::malloc` grows by half the mapped heap (at least 16 KiB), because each growth is one VMA. Kernel copies
  into user buffers fault in lazy pages (`fault_user_range()`).
- **Display lists**: chains of 128-op heap blocks in a growing name table, with a free list reused
  across recordings. A failed recompile keeps the previous list.
- **Networking**: net-srv keeps any number of interfaces with a routing table, forwarding and a transport
  layer that never blocks on one peer. `docs/networking.md` describes it and replaces the older sections
  on a single NIC.
- **Shared interrupt lines**: a device that shares its line may open it again up to 32 times per tick once
  it was serviced, though not before every driver the interrupt woke has taken notice. Otherwise the timer
  tick opens it after a grace period, so a busy neighbour cannot keep a line masked.

## 35. CPU Count, x2APIC & SMT Placement

- **No compile-time CPU limit**: `hal::kMaxCpus` is gone. Ids are dense: 0 is the boot CPU, the others follow the firmware's order. Each HAL keeps one `Cpu` record per CPU (`hal::PerCpu`, `hal/common/percpu.h`) with the hardware id, stack and trap state. The boot CPU's record is static, the others come from `boot_alloc()` on the boot memory map. The kernel sizes `g_per_cpu`, the fault reports, the page allocator's magazines and all CPU sets from `BootInfo.cpu_count`.
  - Tested in QEMU: 32 CPUs on x86; 128 on x86_64, riscv64 and aarch64 (GICv3).
  - Limits that remain: xAPIC reaches APIC ids up to 254, GICv2 reaches 8 CPUs, and one global kernel lock serializes the kernel.
- **CPU sources**: ACPI MADT entries of type 0 and 9 on x86, the device tree's `/cpus` and `cpu-map` on riscv64 and aarch64.
- **Local APIC** (`hal/common/x86_lapic.h`): one driver for xAPIC (MMIO) and x2APIC (MSR 0x800 + reg/16, 64-bit ICR). x2APIC is used when CPUID.1:ECX[21] is set, unless the DMAR table opts out or the command line has `nox2apic`. ICR writes in x2APIC mode are not serializing, so `mfence; lfence` comes first. In xAPIC mode, CPUs with higher ids stay off and are counted in the `[acpi] madt` line as `unreachable_cpus=N`.
- **Secondary CPU start on x86_64**: the trampoline enters paging from 32-bit code, so it uses a copy of the kernel's top page table below 4 GiB. UEFI loads the kernel above 4 GiB on machines with 8 GiB of RAM or more, and no secondary CPU started there before. CPUs without 1 GiB pages map all RAM and the kernel image with 2 MiB pages.
- **Waits during CPU start on x86** use `hal/common/x86_stopwatch.h` (HPET, or PIT channel 2). They counted port 0x80 writes before, which made a 1 s wait about 25 ms in QEMU and lost a CPU in 2% of 32-CPU boots.
- **Boot findings in the kernel log**: `HalOps::boot_report` prints the `[acpi]` and `[hal]` lines once the log exists. `cpu_start` returns the reason when a CPU does not start, logged as `[smp] cpuN: reason`.
- **GIC** (`hal/common/arm_gic.h`): GICv2, or GICv3 with one redistributor per CPU found by affinity. With several redistributor regions each one is searched.
- **riscv64 load address**: the kernel is linked at 0x80400000. OpenSBI 1.7 at 0x80000000 takes 2480 KiB with 128 harts and overwrote a kernel at 0x80200000.
- **CPU sets** (`kern/idset.h`): word arrays sized at boot for the online and idle CPUs and each task slot's affinity. `kSetAffinity` keeps its 32-bit form; with a buffer it takes the whole mask, and the query returns `kErrTooBig` in the short form when CPUs above 30 are in the set.
- **TLB shootdown**: request and acknowledge counters per CPU. Only CPUs running the changed address space are interrupted. Others find out when they load it: `hal::TlbGenerations` compares the address space's generation with the one this CPU last flushed, per PCID or ASID. The sender never continues without every answer; it repeats the IPI and logs a CPU that stays silent.
- **Idle CPUs** look for work without the kernel lock after each wakeup. Taking it at every wakeup stalled 64 CPUs. They have no timer tick since section 39.
- **SMT**: `link_smt_siblings()` links the online threads of a core into a ring. A woken task goes to its last CPU if that whole core is idle, then to an idle core (same package first), then to its last CPU, then to any idle thread. When its slice expires on a core shared with a busy sibling, a task moves to an idle core. `smttest` checks this through `/proc/top`.
- **Driver start**: devmgr spawns drivers with `kSpawnStopped`, binds the PCI function and continues them with `kSigCont`. Before, a driver on another CPU could look up its device ahead of the bind and exit.

## 36. Task Count & Tick Timing

- **No compile-time task limit**: `g_tasks` (`TaskTable`) grows in chunks of 8 slots that never move, so `Task*` stays valid. The limit is the usable RAM divided by 128 KiB, between 64 and 4194303, printed as `[kern] tasks: limit=N` (3621 with 512 MiB). At the limit `fork` and spawn fail with an error.
  - Tested in QEMU on x86_64: 3000 tasks waiting on one pipe with 512 MiB of RAM.
- **Task sets by state**: `Task::set_state()` is the only place that changes a state. It keeps one `TaskSet` (`kern/idset.h`) per state, so scheduling, timeouts and wakeups look at the tasks of one state instead of all slots. `kNoTask` means "none".
- **Per-task masks are gone**: IRQ claims are a list per line, SHM permissions a sorted list of slots. The waiter of an IPC reply is found by a hash of its request id.
- **Full service queues** make the client wait for room, at most 5 s, and wake as many clients as fit. Servers sending to a full queue still get `kErrAgain`, because two servers waiting for each other would never continue. Close notifications that find no room are kept and delivered later.
- **Servers at work**: a request without an answer ends after 5 s with `kErrTimedOut`. A server that cannot answer anybody while it works, such as gpu-srv behind a long draw, says so with `kReplyWorking` (`usr::still_working()`), at least every 5 s. All that wait for it go on waiting then, also those whose request it has not taken yet, and clients of other servers that wait for it. A request ends after 30 s in any case; waiting for room in a full queue counts separately. Nothing changes for clients of servers that say nothing. `tasktest` checks each case; the 30 s only with `TASKTEST_ENDLESS` 1.
- **Open files** in the file servers (`user/common/open_files.h`) grow on demand. Each server had 16 for the whole system (NFS 32), and further opens failed with `ENOENT`. Descriptors and pipes followed in section 37.
- **Close** searches for other descriptors of the same open file only if the descriptor was copied by `dup`, `fork` or spawn.
- **Tick without drift** (busy CPUs; idle ones have none, see section 39): each tick is due one interval after the previous one was due, not after it was handled, and missed ticks are counted. The uptime ran 0.2% slow on a Ryzen before. In QEMU it now follows the clock to within one tick over 100 s, with HPET and with the PIT alone.
- `tasktest [tasks]` starts 150 tasks by default that wait together, read a file and exit. It reports the cost of open, read and close with few and with many tasks. The boot test runs it as `many_tasks`.

## 37. Limits That Follow the Memory

Tables start small and grow on demand. Where a limit is needed, it comes from the usable RAM, so the same kernel runs from 16 MiB to several TiB. `/proc/limits` prints the limits and what is in use.

`/proc/meminfo` (`free`) tells what the used pages are for: shared memory (`shm_pages=`), processes (`user_pages=`), the kernel (`kernel_pages=`), page tables (`pt=`) and processes that nobody has waited for yet (`zombies=`, `zombie_pages=`). `/proc/shm` lists the shared memory objects with size, references, creator and holders, `/proc/<pid>/status` the pages of one process (`rss=`). A count that grows with each run of a program is memory that something keeps.

| Resource | Limit | 512 MiB | 1 TiB |
|---|---|---|---|
| tasks | RAM / 128 KiB, 64 to 4194303 | 3618 | 4194303 |
| open files per task | RAM / 16 KiB, at least 64 | 28945 | 67105106 |
| pipe memory | RAM / 8 | 59 MiB | 128 GiB |
| requests queued per service | 16 up to 4096 | 512 | 4096 |
| binds per namespace | RAM / 1 MiB, 64 to 65536 | 452 | 65536 |
| kernel log | RAM / 8 KiB plus 4 KiB per CPU, up to 16 MiB | 64 KiB | 16 MiB |

- **Descriptors** (`FdTable`): 16 per task are inline, more come in page chunks that never move. The kernel counts how many descriptors share one open file of a server (`FdEntry::copies`), so a close needs no search.
- **Pipes** hold a ring of pages. New pipes get one page once half of the pipe memory is used.
- **Task ids** have 24 bits and are found through a hash. Waiting tasks are linked in a hash of what they wait for (`WaitOn`), and ready tasks are in one set per nice level. Waking and choosing a task therefore does not depend on the number of tasks. `TaskSet` is a bitmap with up to 7 summary levels.
- **Namespaces** are shared after `fork` and copied by the task that changes one. Paths have any length up to `kPathMax`.
- **Physical memory**: see `docs/memory-management.md`. x86_64, aarch64 and riscv64 map all RAM for the kernel (`hal/common/direct_map.h`). The one-to-one map below 64 GiB stays for the kernel image and devices.

  | Arch | Map of all RAM | Most RAM |
  |---|---|---|
  | x86_64 | `0xFFFF800000000000` | 64 TiB |
  | aarch64 | `0xFFFF000000000000` (TTBR1) | 256 TiB, less if the CPU has fewer address bits |
  | riscv64, Sv48 | `0xFFFF800000000000` | 128 TiB |
  | riscv64, Sv39 | `0xFFFFFFC000000000` | 256 GiB |

- **Interrupts**: `g_irq_lines` grows to the highest interrupt claimed, and each task lists its own. The GIC and the PLIC report how many they have.
- **MSI** (`hal/common/x86_msi.h`): each CPU has 175 vectors (`0x40..0xEF` without `0x80`), numbered from 256 on, or after the last interrupt line if there are more. The boot CPU's are used first, then those of the other CPUs once they run. An MSI-X table above 4 GiB is reached through `map_mmio`.
- **I/O APICs** (`hal/common/x86_ioapic.h`): all that the MADT lists, each with the number of lines its version register tells. ISA interrupts have the vectors `0x20..0x2F`, every other line gets one of the boot CPU when it is first opened. `0x30..0x3F` are kept for lines.
- **Device lists**: driver hosts read `/dev/pci` whole with `usr::read_all()`. They had buffers of 2 to 16 KiB and missed the devices after that.
- **Exit messages** are limited to 50 per second, and the rest is reported as a count.

Tested in QEMU:
- x86_64 with 1 TiB (KVM), aarch64 and riscv64 with 1 TiB (emulated): complete boot test
- x86_64 with 24 GiB and 8 CPUs: 20000 tasks waiting together, 100000 files and 20000 pipes open in one task
- x86_64 with an NVMe disk behind 208 MSI devices, its interrupt on the second CPU
- x86_64 with a second I/O APIC (`microvm`): an interrupt on line 47

Not scaled yet:
- One kernel lock serializes all system calls.
- A process has 256 GiB of address space on x86_64 and aarch64, 128 GiB on riscv64 (the lower half of Sv39 ends at 256 GiB), 1 GiB on ppc64 and sparc64, whatever the RAM, and 4 MiB on mips64.
- All interrupt lines go to the boot CPU, which has vectors for 191 of them. MSI needs APIC ids up to 254. On 32-bit x86 only I/O APICs at `0xFEC00000..0xFEFFF000` are used.
- Number of ISA devices, boot modules and partitions per disk.
- ppc, ppc64 and sparc64 use a fixed RAM size instead of asking the firmware.

## 38. User Threads

- **Processes and threads** (`kern/main.cc`): the first thread's `Task` is the leader and has the state of the process: address space, open files, working directory, environment, namespace, signal handlers, alarm and exit code (`process_of(t)`). `Task::pid` is the same for all threads. Services, shared memory and devices belong to the process.
- **End of a process**: `kExit`, a fault or a fatal signal in any thread ends all of them. Their memory is released once no CPU runs one of them any more (`begin_exit`, `finish_exit`). `kThreadExit` ends only the caller. It sets a word to 0 and wakes the threads waiting there, so a join is a futex wait and the stack can be freed right after it.
- **`fork`** copies the calling thread alone. **`exec`** ends the other threads, and the process keeps its id.
- **Page faults**: two threads can fault on one page at the same time. The second one repeats its access (`fault_was_raced`). `kProtect` without access rights makes untouched demand-zero pages inaccessible; the guard page below a stack is such a page.
- **Thread-local storage**: `kSetTls` and `kThreadSpawn` set the register that the ABI defines. The kernel keeps it per thread.

  | Arch | Register | Layout |
  |---|---|---|
  | x86_64 | FS base (MSR) | data below the thread pointer |
  | x86 | `%gs`, GDT entry per CPU | data below |
  | sparc64 | `%g7` | data below |
  | aarch64 | `TPIDR_EL0` | data above, after 64 bytes |
  | riscv64 | `tp` | data above |
  | ppc, ppc64 | `r2`, `r13` | data above, pointer 0x7000 further |
  | mips64 | `rdhwr $29`, emulated | data above, pointer 0x7000 further |

  Programs are static and use the local-exec model. The linker scripts align the initial data to 64 bytes, the largest alignment of a thread-local variable.
- **libc** (`user/libc/pthread.cc`, `internal.h`): each thread has a control block above its stack with its own `IoRing`, so system calls of different threads need no lock. `errno` and the buffers shared with servers are per thread. Heap, descriptor table, streams, environment, exit handlers and the positions of regular files have locks, which `fork` takes, so the child can use all of them.
- **pthreads**: create, join, detach, exit, cleanup handlers, keys, once, `atfork`, mutexes (normal, recursive, error checking, timed), condition variables with either clock, read-write locks, barriers, spin locks and semaphores. Uncontended locks make no system call. A stack has 256 KiB by default, 64 KiB on ppc, sparc64 and mips64, allocated on first use.
- **Not there**: `pthread_cancel`, signal masks per thread, locks shared between processes (`ENOTSUP`), priorities. `std::thread` is missing in the C++ library. The FPU state is not saved on ppc64 and sparc64, as for processes.
- **Clock**: `CLOCK_REALTIME` is the uptime plus an offset taken from the hardware clock, so it runs evenly and can be up to a second off. Before, its seconds and fractions came from two clocks. `gettimeofday` returns this time instead of the uptime.
- `threadtest` checks all this in the boot test (`pthreads OK`), including the overflow of a stack, `fork` while other threads use the heap, and `exec` from a thread.

## 39. Idle CPUs, CPU Speed & ACPI

- **No tick on idle CPUs**: the timer of an idle CPU is set for the next deadline. Time follows the hardware counter instead of counted interrupts. Idle states: `MWAIT` and I/O port reads on x86, PSCI on aarch64. See [docs/power-management.md](docs/power-management.md).
- **ppc64** naps while idle (`MSR.POW`), and the timer ticks in the kernel too. sparc64 polls for the timer interrupt, because UltraSPARC II has no instruction to wait.
- **Boot test on ppc64 and sparc64** now runs to its end. ppc64 lost the segments of the running task when another address space was destroyed. On sparc64 a page fault while the kernel stored user register windows left the others on the CPU, and the kernel spilled them into its own address space; they go through `hal_user_windows` now.
- **CPU speed**: Intel HWP and AMD CPPC, or `_CPC` and `_PSS` of the firmware with a governor that does not wake idle CPUs, set by `cpu-power-drv` and `cpupower`.
- **ACPI service** (`acpi/`): AML interpreter, resources, embedded controller, events and a client library for drivers. See [docs/acpi.md](docs/acpi.md).
- **SCI polarity**: the x86 HALs set interrupts 9 to 11 to active-low whatever the MADT said. They use the polarity and trigger mode of the interrupt source overrides now.
- **Services**: `kServeStreaming` marks one whose replies take as long as it takes. `usr::read_all()` reads services too; `usr::SharedPage` is the page it uses.
- **Timeouts of repeated waits**: a timed wait that returned `kErrAgain` goes on with the rest of its timeout if the next system call of the thread is the same one; any other call ends it. A signal handler starts without the timeout of the call it interrupted, which gets it back afterwards. `kFutexWait` is not repeated: each call has its own timeout.
- **Waiting for files**: `kPoll` waits for pipes, files of services and the end of a process, which is the hang-up of its open `/proc/<pid>/status`. See [docs/poll.md](docs/poll.md).
- **Listen conversations** of net-srv wait up to 1 s for a connection, so `rshd` no longer asks every 20 ms.

## 40. Debugging User Processes

- **`kDebug`**: one system call with a few operations to stop a process, read and change its registers and memory, and wait for events. Breakpoint lists, symbols and formats stay in user space (`user/libdbg`, used by the tool `dbg`). See [docs/debugging.md](docs/debugging.md).
- **`Task::stopped`** has a bit for job control and one for the debugger. A stop leaves the reason a task waits for alone, so a blocked call completes normally later. The debugger hears of a stop once the last thread left its CPU (`task_left_cpu()`).
- **Register tables** of the HALs name the bits a debugger may change (`RegDesc::writable`), so a register value cannot raise the privilege of a task.
- **Breakpoints and steps**: the kernel reports the trap (`on_debug_trap()`) and sets the single-step bit of the CPU (`ctx_set_step`). On riscv64, mips64 and sparc64, which have none, the library places temporary breakpoints; there is no instruction emulation in the kernel.
- **`icache_sync`** of the HAL follows writes to program text where `phys_write` is not enough: aarch64, riscv64 and mips64.
