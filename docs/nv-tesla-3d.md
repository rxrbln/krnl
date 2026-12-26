# NVIDIA Tesla G80-G98 3D driver spec for nv-tesla

Copyright (C) 2026 René Rebe <rene@exactco.de>

This spec covers what `gpu/drivers/nv-tesla` emits to draw the `abi/drm.h` 3D command stream on G80-family
GPUs (G80, G84, G86, G92, G94, G96, G98; GT200 and the MCP7x IGPs share the classes):
- the 3D class (0x5097 G80, 0x8297 G84-G98, 0x8397 GT200, 0x8597 GT215, 0x8697 MCP89),
- M2MF 0x5039 and the 2D class 0x502d (SIFC uploads, block-linear copies),
- the TIC/TSC texture tables,
- the G80 shader ISA generator `gpu/drivers/nv-tesla/cg/`.

It was derived by reading Mesa nv50 (`/home/ai/src/ps3/rsx/mesa/src/gallium/drivers/nouveau/nv50/`, read only),
the envytools rnndb (`/home/ai/src/krnl/tmp/envytools/rnndb/`) and Linux nouveau
(`/home/ai/src/linux/drivers/gpu/drm/nouveau/`). Citations use these prefixes:

| Prefix | File |
|---|---|
| S | nv50/nv50_screen.c |
| V | nv50/nv50_state_validate.c |
| SU | nv50/nv50_surface.c |
| SH | nv50/nv50_shader_state.c |
| T | nv50/nv50_tex.c |
| TR | nv50/nv50_transfer.c |
| VB | nv50/nv50_vbo.c |
| MT | nv50/nv50_miptree.c |
| F | nv50/nv50_formats.c |
| R3 | rnndb/graph/g80_3d.xml |
| R2 | rnndb/graph/g80_2d.xml |
| RV | rnndb/memory/g80_vm.xml |
| RD | rnndb/g80_defs.xml |

**UNVERIFIED** marks anything not derived from those sources and not yet measured on hardware. **MEASURED** marks
behaviour observed on the GeForce 8400 GS (G86, PMC_BOOT_0 0x086200a2) in test machine TWO.

## 1. Objects, subchannels and push buffer

| Item | Value | Cite |
|---|---|---|
| Header | `count<<18 \| subc<<13 \| mthd`, non-incrementing adds 0x40000000 | nvt.h Pb, as for 2D |
| Subchannels | 3D = 3, 2D = 4, M2MF = 5 (our choice; Mesa uses 3D 3, 2D 4, M2MF 5 too) | S:414-445 |
| Object classes | 0x502d, 0x5039, per-chipset 3D class, all on the GR engine in RAMHT | nouveau nvkm/engine/gr/g84.c sclass |
| DMA objects | NOTIFY, ZETA (11 words), COLOR(0..7): the channel VM ctxdma | S:445-452 |

The driver binds every DMA slot to the single 40-bit VM ctxdma, so every address is a channel virtual address.

## 2. One-time 3D init (`nv50_screen_init_hwctx`, S:406-640)

`init_classes` in `accel3d.cc` follows Mesa's order with our buffers:

| Step | Methods | Cite |
|---|---|---|
| Object binding | M2MF OBJECT + DMA_NOTIFY (3), 3D OBJECT, COND_MODE 1, DMA_NOTIFY, DMA_ZETA×11, DMA_COLOR×8 | S:414-452 |
| Register mode | REG_MODE STRIPED, UNK1400_LANES 0xf, WATCHDOG_TIMER 0x18 | S:454-462 |
| Compression | ZETA_COMP_ENABLE 0, RT_COMP_ENABLE(0..7) 0 (Mesa enables them with compressed storage types) | S:464-469 |
| RT and MS | RT_CONTROL 1, CSAA/MULTISAMPLE off, MULTISAMPLE_MODE MS1 | S:471-480 |
| Misc | PRIM_RESTART_WITH_DRAW_ARRAYS 1, BLEND_SEPARATE_ALPHA 1, GT200+ TEX_MISC 0, SCREEN_Y_CONTROL 0, WINDOW_OFFSET 0, ZCULL_REGION 0x3f | S:482-498 |
| Code | VP and GP address = code segment, FP address = code + 512 KiB; Mesa gives each stage its own `1 << NV50_CODE_BO_SIZE_LOG2` heap in one BO | S:500-511, S:840-849 |
| TLS | LOCAL_ADDRESS (hi, lo, log2 size) | S:512-516 |
| Stack | STACK_ADDRESS (hi, lo, log2 size) | S:517-521 |
| Constant buffers | CB_DEF_ADDRESS (hi, lo, `b<<16 \| size&0xffff`) per buffer | S:522-547 |
| Runout | VERTEX_RUNOUT_ADDRESS at the end of the CB segment | S:555-558 |
| Textures | TEX_LIMITS(s) 0x64 (Mesa 0x54, see 12), TIC/TSC_ADDRESS (hi, lo, entries-1), LINKED_TSC 0 | S:567-585 |
| Clip | CLIP_RECTS_EN 0, CLIPID_ENABLE 0 | S:586-595 |
| Viewport | VIEWPORT_TRANSFORM_EN 1, DEPTH_RANGE 0..1, VIEW_VOLUME_CLIP_CTRL | S:596-612 |
| Clear | CLEAR_FLAGS = CLEAR_RECT_VIEWPORT (0x10) | S:614-615 |
| Raster | SCISSOR_ENABLE, RASTERIZE_ENABLE 1, POINT_RASTER_RULES, FRAG_COLOR_CLAMP_EN 0x11111111, EDGEFLAG 1, VB_ELEMENT_BASE 0, G84+ VERTEX_ID_BASE 0 | S:621-641 |

### 2.1 TLS, stack, MP count

| Item | Value | Cite |
|---|---|---|
| Units register | PGRAPH 0x1540 (nouveau GRAPH_UNITS) | S:850-856 |
| TPs | `popcount(0x1540 & 0xffff)` | S:853 |
| MPs per TP | `popcount(0x1540 & 0x0f000000)` | S:854 |
| TLS bytes | `tls_per_thread × pow2(TPs) × MPs × 32 warps × 32 threads` | S:661-662 |
| Stack bytes | `pow2(TPs) × MPs × 32 warps × 64 × 8` | S:858-859 |

MEASURED: G86 reports 1 TP with 2 MPs (`accel3d: 3D class 0x8297 TPs/MPs 0x102`). The driver allocates
256 bytes of TLS per thread and passes `max_local_bytes = 256` to the code generator.

## 3. Render target and zeta

### 3.1 Pitch colour target (`nv50_validate_fb` linear branch, V:30-34, V:72-82)

| Method | Value |
|---|---|
| RT_CONTROL 0x121c | `0x0fac6880 \| count` (`076543210 << 4`) |
| RT_ADDRESS(0) 0x200 | hi, lo, format (BGRA8 0xcf), tile 0, layer stride 0 |
| RT_HORIZ 0x1240 | `0x80000000 (LINEAR) \| pitch_bytes`, then height |
| RT_ARRAY_MODE 0x1224 | 0 |
| SCREEN_SCISSOR 0xff4 | `w << 16`, `h << 16` |

Mesa asserts that no zeta is bound with a linear target (V:80 `assert(!fb->zsbuf.texture)`).
MEASURED: the G86 drops every zeta write while RT 0 is linear, even with RT_CONTROL count 0. Colour clears
into the pitch target work (`self-test pitch clear 0xffff7f00`).

### 3.2 Block-linear colour target (V:58-71)

RT_ADDRESS hi, lo, format, `tile_mode`, `layer_stride >> 2`; RT_HORIZ width in pixels; RT_VERT height;
RT_ARRAY_MODE `array_mode | array_size` (1 for a 2D target). The driver uses tile mode 0 (one GOB per block).

Draws with depth therefore render into a block-linear **colour copy** (`CSurf` in accel.h) of the pitch target:
1. The first depth draw copies the pitch surface into the copy with the 2D engine (unscaled BLIT,
   `nv50_2d_texture_set` layout SU:86-153: FORMAT, LINEAR 0, BLOCK_DIMENSIONS, DEPTH 1, LAYER 0, then WIDTH,
   HEIGHT, ADDRESS at +0x18).
2. Further draws to that target, with or without depth, use the copy.
3. `hw_flush`, `hw_wait_idle`, flips and 2D operations that touch the range copy it back (resolve).
GRAPH_SERIALIZE (0x110) on 3D and 2D orders the copies against rendering. MEASURED: the round trip
pitch → block → pitch and a 3D clear into the block copy read back correctly.

### 3.3 Zeta (V:96-115)

| Method | Value |
|---|---|
| ZETA_ADDRESS 0xfe0 | hi, lo, format 0x16 (Z24_S8_UNORM, RD:268), tile 0, layer stride 0 |
| ZETA_ENABLE 0x1538 | 1 |
| ZETA_HORIZ 0x1228 | width (16-pixel aligned), height (4-row aligned), `1 << 16 \| 1` |

Geometry: G80 GOB = 64 bytes × 4 rows (RV GOB size; Mesa `NV50_TILE_SIZE_Y = 4`). The format with
`PIPE_FORMAT_Z24_UNORM_S8_UINT` maps to ZETA 0x16 (F:139); Mesa stores it with memory type 0x128 + ms
(compressed Z24_S8_MS1_LSR, MT:87-91). The driver uses **0x20 (Z24_S8_MS1)**, the uncompressed non-LSR type
(RV:80): nouveau `nv50_mem_new` separates only bank-swizzled (LSR) types into their own row blocks, so a
non-LSR alias may share VRAM with pitch data (nouveau nvkm/subdev/fb/ram nv50 memtype handling).

MEASURED: with storage type 0x20 the stencil bytes are not in the top byte of each 32-bit word; they are kept
apart from the 24-bit depth values inside the GOB. The CPU layout of a zeta surface is therefore opaque, and
gpu-srv's software rasterizer reads depth BOs as pitch S8Z24 words. The driver keeps every Z24S8 BO in pitch
layout and renders into a **zeta copy** (`ZSurf`): the first GPU use copies BO → zeta with an unscaled raw
32-bit 2D blit through the 0x20 view (Mesa `nv50_2d_format` copies 4-byte depth formats as colour, SU:58-80),
except for a full clear; `resolve()` copies it back like the colour copies. A refused draw writes all copies
back before gpu-srv draws it in software. Zeta copies remain only for pitch depth BOs (`set tiling 0`); by default
depth lives in its zeta storage type in place (§12.1).

G80-G98 have no Z16 zeta: ZETA format 0x13 Z16_UNORM and storage types 0x68-0x6f exist from GT200 only
(RD:265, RV:121-131). The driver sets `hw_depth24` (`kDrmCapDepth24`), so libGL allocates Z24S8 depth
buffers; Z16 depth BOs that other clients create are drawn and cleared in software.

### 3.4 VM views

The channel VM maps all VRAM three times with 64 KiB pages (PTE storage type in bits 46:40, nouveau
`nv50_vmm_valid`):

| Base | Type | Use |
|---|---|---|
| 0x0000000000 + kVmBase | 0x00 PITCH | everything linear |
| 0x2000000000 | 0x20 Z24_S8_MS1 | zeta |
| 0x3000000000 | 0x70 BLOCKLINEAR (RV:136) | block-linear colour copies (3D and 2D) |

### 3.5 Clears (`nv50_clear`, SU:457-535)

CLEAR_COLOR 0xd80 (4 floats), CLEAR_DEPTH 0xd90 (float), CLEAR_STENCIL 0xda0, then CLEAR_BUFFERS 0x19d0:
Z bit 0, S bit 1, RGBA bits 2-5, RT 9:6, LAYER 20:10 (R3:1201-1211). The clear rectangle is the viewport
(CLEAR_FLAGS 0x10). A depth-only clear sets RT_CONTROL count 0 and RT_HORIZ without the LINEAR bit
(MEASURED: required on G86), DEPTH_WRITE 1 and STENCIL_FRONT_MASK 0xff (0x1398, the write mask, R3:654).

## 4. Fixed-function state

| State | Methods | Cite |
|---|---|---|
| Blend | BLEND_ENABLE(0), EQUATION/FUNC_SRC/DST RGB and alpha, BLEND_SEPARATE_ALPHA 1 | nv50_state.c:117 |
| Depth | DEPTH_TEST_ENABLE, DEPTH_WRITE_ENABLE, DEPTH_TEST_FUNC (GL enums) | nv50_state.c:361 |
| Stencil | STENCIL_ENABLE 0x1380, FRONT OP_FAIL/ZFAIL/ZPASS, FUNC_FUNC, FUNC_REF 0x1394, MASK 0x1398 (write), FUNC_MASK 0x139c | R3:648-655 |
| Alpha test | ALPHA_TEST_ENABLE, REF (float), FUNC | nv50_state.c zsa |
| Viewport | VIEWPORT_SCALE/TRANSLATE 0xa00, VIEWPORT_HORIZ/VERT 0xc00 | S:596-606 |
| Scissor | SCISSOR_ENABLE(0): enable, `x1<<16 \| x0`, `y1<<16 \| y0` | S:621-625 |
| Lines | LINE_WIDTH (float, GL clamps it to [1, 10]), LINE_SMOOTH_ENABLE, LINE_STIPPLE_ENABLE, LINE_STIPPLE `pattern << 8 \| factor - 1`; LINE_SMOOTH_BLUR (0x1668) stays at its init value, as Mesa leaves it. Point and line width granularity 0.1 | nv50_state.c rasterizer, nv50_screen.c caps |

The hardware's antialiased line coverage, MEASURED on the G86 (tgt17), differs from the rectangle coverage of
GL 4.6 compatibility section 14.5.2.2 that piglit probes: `general-line-smooth-coverage` got 255 at (0,1) where
127 is expected (each 1/4-pixel segment adds a full pixel), `general-line-smooth-stipple` 24/94/24 at (9,1) where
0/127/0 is expected (stipple edges switch per pixel). So the programmable tier draws smooth lines as quads (see "OpenGL 3.3 limits and known piglit differences").

## 5. Programs

### 5.1 Code upload and binding

- VP, GP and FP code live in two 512 KiB segments; programs start 0x40-aligned. The driver writes code through
  BAR1 and sends CODE_CB_FLUSH 0x1440 before the next draw (Mesa `nv50_program_upload_code`, nv50_program.c:460).
- Per stage: `*_START_ID` = offset, register allocation (VP_REG_ALLOC_TEMP/RESULT, FP_REG_ALLOC_TEMP),
  VP_ATTR_EN(0..1), FP_RESULT_COUNT, FP_CONTROL, FP_CTRL_UNK196C (SH:157-200).
- Constant buffers: CB_DEF_ADDRESS defines buffer b; SET_PROGRAM_CB 0x1694 = `b<<12 | slot<<8 | prog | 1`
  with prog VP 0x00, GP 0x20, FP 0x30. Data goes through CB_ADDR 0xf00 = `word<<8 | b` and the
  non-incrementing CB_DATA 0xf04 (SH:36-120).
- The code generator contract (`cg/g80_cg.h`): c[0] is the driver buffer (viewport size, reciprocals,
  fragcoord transform), IR constant buffer b is c[b+1].

### 5.2 Linkage (`nv50_fp_linkage_validate`, SH:427-560; `nv50_vec4_map`, SH:400-425)

The map defaults to 0x40; HPOS always maps all four components first. Every FP input component takes the
next map slot, filled with the VP output register or, for an unwritten w, 1 (`map |= 1`); linear inputs
set the bit in NOPERSPECTIVE. SEMANTIC_COLOR FFC0 = BFC0 = the first colour slot, INTERPOLATE = `interp |
map_start << 8`, then VP_RESULT_MAP_SIZE, VP_RESULT_MAP, FP_INTERPOLANT_CTRL.

## 6. Vertex input and draw (`nv50_vertex_arrays_validate`, VB:291-460; `nv50_draw_arrays`, VB:469)

| Method | Value |
|---|---|
| VERTEX_ARRAY_ATTRIB(i) 0x1ac0+4i | format \| type \| BGRA \| buffer index; FLOAT4 0x7e080000, FLOAT3 0x7e100000, FLOAT2 0x7e200000, UNORM8x4 BGRA 0xa4500000 |
| VERTEX_ARRAY_FETCH(i) 0x900+16i | `0x20000000 \| stride`, start hi, start lo, divisor |
| VERTEX_ARRAY_LIMIT(i) 0x1080+8i | end hi, end lo (inclusive) |
| VERTEX_ARRAY_FLUSH 0x142c | 0 after writing vertex data |
| VERTEX_BEGIN_GL 0x15dc | primitive (TRIANGLES 4) |
| VERTEX_BUFFER_FIRST/COUNT 0xd74/0xd78 | first, count |
| VERTEX_END_GL 0x15e0 | 0 |

Unused fetch slots are disabled (FETCH word 0 = 0) when a draw uses fewer arrays than the previous one.

## 7. Textures (`nv50_create_texture_view`, T:60-200)

Pitch 2D texture, TIC word by word:

| Word | Value | Cite |
|---|---|---|
| 0 | format and swizzle (A8B8G8R8 0x2a712488, B5G6R5 0x3a712495, A4B4G4R4 0x2a712492, A1B5G5R5 0x2a712494) | T:31-58 |
| 1 | address low | T:147 |
| 2 | `0x1000 \| BORDER_SOURCE_COLOR \| NORMALIZED_COORDS \| LAYOUT_PITCH \| TWO_D_NO_MIPMAP \| addr_hi` = `0xc005d000 \| hi` | T:123-148 |
| 3 | pitch in bytes | T:141 |
| 4 | width | T:142 |
| 5 | `1 << 16 \| height` | T:143 |

TSC words follow the shared nv50 sampler layout (wrap 2:0/5:3, filters in word 1). TIC/TSC are written by
the CPU into a 2048-entry table; TIC_FLUSH/TSC_FLUSH and TEX_CACHE_CTL 0x20 precede use. Binding per stage
(VP 0, GP 1, FP 2): BIND_TIC(s) 0x1448+8s = `id<<9 | unit<<1 | 1`, BIND_TSC(s) 0x1444+8s =
`id<<12 | unit<<4 | 1` (R3:727-730, T:242-420).

Mipmapped textures sample a block-linear copy of the whole chain (`TexMip`), built by 2D blits from the pitch levels and rebuilt when
a source level changes (`pad_dirty`). Every level uses GOB height 1 (tile mode 0): level l starts at
the sum of `align(w_l * bpp, 64) * align(h_l, 4)` over the levels before it (Mesa nv50_miptree_init_layout_tiled
with tile mode 0 on every level). Levels whose pitch is not a multiple of 64 bytes or whose base is not 256-byte
aligned are copied row by row. TIC of the copy:

| Word | Value | Cite |
|---|---|---|
| 2 | `0x1000 \| BORDER_SOURCE_COLOR \| NORMALIZED_COORDS \| TWO_D \| addr_hi` = `0xc0005000 \| hi` (GOB height 1) | T:155-167 |
| 3 | `0x00300000` (LOD quality high) | T:197 |
| 4 | `0x80000000 \| width` (header v2) | T:199 |
| 5 | `last_level << 28 \| 1 << 16 \| height` | T:201-206 |
| 6 | `0x03000000` | T:208 |
| 7 | `last_level << 4` on G84+ (base level 0), 0 on G80 | T:210-213 |

TSC word 1 selects MIP_FILTER_NEAREST (`2 << 6`), matching the other fixed-function drivers.
MEASURED on the G86: Quake `gl_linear_mipmap_nearest` and `gl_linear_mipmap_linear` render correctly (chains of up
to 10 levels), timedemo 150.7 fps against 152.5 fps without mipmaps. UNVERIFIED: that the sampler keeps tile
mode 0 for every level when the TIC gives tile mode 0 for level 0 (Mesa only ever sets the largest fitting mode).

## 8. Uploads

| Path | Use | Cite |
|---|---|---|
| 2D SIFC, BGRA8 pixels one per non-incrementing SIFC_DATA word (SIFC_BITMAP_ENABLE 0, Mesa nv50_sifc_linear_u8 layout with a 32 bpp format) | texture rectangles | TR:275-336 |
| CPU writes through BAR1 | vertex ring, TIC/TSC, program code | - |
| 2D BLIT through the storage-type views | colour and zeta copies (§3.2, §3.3) | SU:86-153 |

## 9. Fences and lost channel

Rendering order is the channel order. `hw_flush` (end of a gpu-srv command buffer) emits a fence and waits
for the one two command buffers back: MEASURED, without this limit glgears queued about 94 frames (the
2 MiB vertex ring) and a later ring wait exceeded the 2 s fence timeout although the GPU was still working.
Sequence numbers for ring segments and TIC slots are taken after the draw's methods are in the push buffer,
so a fence emitted by a push buffer wrap while they are written does not release them early. Code, constant and vertex ring space are reused after the
per-allocation sequence numbers pass (`wait_seq`). On a channel error `accel_lost` disables the 2D hooks and
`accel3d_lost` drops all 3D and pipe hooks; colour copies not yet resolved are lost with the channel.
The first PGRAPH error is kept for /dev/fb0/ctl as `gr_error=` status:subchannel/method:data:class:trapped
units:unit status:e10:e14:e18 (decimal; the unit status is the data error code, the M2MF status or the first TP's
PROP TRAP, the last three PROP words only for PROP traps), as the console lines of `gr_take_error` are not seen
over rshd.

GPU reset status (`FbDev::hw_work`, `gpu_reset`):
- **Requests:** the channel fences (`chan.seq`), engine 0. Work pushed after the newest fence completes with
  seq + 1. The count (`chan.work_count`) changes with every push and `push_data`, not with fences. `done` is the
  cached USERD reference (`seq_done`).
- **Channel given up:** a fence timeout (also at a ring wrap) or a full GPFIFO. Fence and staging report waits
  time out 2 s after the channel's last progress, so a GPU that lags behind but advances is waited for. There is no channel recovery, so
  gpu_reset gets {ok = false, hung = USERD reference + 1, last = seq}; unfenced work takes seq + 1 first, and
  every fence counts as reached afterwards. This is reported once.
- **PGRAPH busy 2 s after its fence passed** (`gr_drain`): the channel is given up too, unnamed. The fence only
  means that PFIFO handed the work on, so it is not known which request PGRAPH is stuck in.
- **Queries:** `pipe_query_result` stays hooked after the loss. Results collected before stay kReady; the
  others are kLost at once, with or without waiting.

## 10. Shader code generator

The generator (`cg/`) lowers the vendor-neutral IR (`gpu/core/shader/ir.h`) to G80 ISA; it is specified in
Part S below.

## 11. UNVERIFIED and open items

- Colour copies have three states: `active` (newer than the pitch target), `clean` (equal to it after a
  resolve, reused without a load) and stale. `hw_wait_idle` (CPU access) and 2D or SIFC writes into a pitch
  range (`csurf_dirty`) make overlapping copies stale. A command buffer end resolves only the copy of the
  displayed surface (`Disp::surf`); back buffers stay in their copies. Zeta stays resident until `resolve()`
  covers its BO. 2D fills on a target with a current (or fully overwritten) colour copy draw into the copy
  (`fill_block`). Colour-only draws keep drawing into a clean copy.
- Flips scan out a current colour copy directly: `nv::disp_flip` with HEAD_SET_STORAGE BLOCKLINEAR, one GOB
  high, the pitch in 64-byte GOBs, and HEAD_SET_PARAMS KIND 0x70 plus a kind-0x70 ISO context DMA, as nouveau
  does on G84-GT21x (wndw.c ctxdma, head507d.c). 507d is excluded because its cursor shares the ISO DMA. The
  flip waits for the copy's last fence; a CPU or 2D write into the target (`unscan`), a released copy or a
  lost channel moves the display back to the resolved pitch surface. MEASURED on the G86: no EVO errors and
  Quake timedemo 67.7 to 109 fps. UNVERIFIED: the picture was not inspected on the monitor in this
  session; the flip waits on the CPU instead of being ordered on the GPU (a semaphore-gated base channel flip
  would remove the stall).
- On GT218 the rendering fence protects the new frame. The EVO UPDATE notifier protects the previous frame
  from early reuse, which otherwise causes pale bands on the EliteBook 8440p panel. Synchronous flips and
  double-buffered clients wait for the notifier before returning. Fullscreen tiled GL swaps with vsync off
  can instead use the server mailbox. The four buffers hold the displayed image, the armed UPDATE, the latest
  waiting image and the current render target. Only the waiting image can be replaced. The server polls the
  notifier and drains pending updates for readback, explicit vsync and teardown. On the 1600×900 60 Hz panel,
  TyrQuake demo1 rendered at 95.5 fps with the mailbox and 59.9 fps with synchronous flips.
- Compression (ZETA_COMP_ENABLE, storage type 0x128) and ZCULL are not used.
- Raw copies of 16-byte texels to or from native 3D slices (glCopyImageSubData uses RGBA32_UINT views) run
  on M2MF in tiled mode, as Mesa `nv50_resource_copy_region` does. Slice to slice copies go through the
  linear staging buffer. The 2D engine has no 16-byte integer format. Its RGBA32_FLOAT copies are UNVERIFIED
  to keep NaN payloads and denormals bit for bit, and they are used only for slice rows over 64 KiB, which
  M2MF does not copy (Mesa `nv50_m2mf_transfer_rect`). The same unverified 2D copies still carry 16-byte
  native 3D uploads (`pipe_tex_write`) and 8-byte multisampled copies (RGBA16_FLOAT, `ms_copy`).
  Other raw copies use 1, 2 and 4-byte 2D formats (8-byte texels as two BGRA8 texels).
- GT200/GT215/MCP7x/MCP89: only the class numbers differ in this driver; not tested.
- M2MF 0x5039 is bound but unused. MEASURED: a sequence of 4-byte `copy_linear` operations (TR:338-380 method
  order) took a PGRAPH trap on the second copy with a VM fault (0x100c90 bit 31); not investigated further.
  Copies use the 2D engine.
- BLEND_INDEPENDENT 0x12e4 raises ILLEGAL_METHOD on G86 (MEASURED); it is sent only on GT215+ as Mesa does
  (nv50_state.c:125-128), although rnndb lists it for all classes.

### 11.1 Narrow pitch surfaces (measured on G86)

The 2D engine writes only the first row of a SIFC transfer into a pitch surface whose pitch is below 64 bytes;
the other rows stay unchanged. Linear TICs need a 64-byte pitch and a 256-byte aligned base (Mesa
`nv50_miptree_init_layout_linear`). A 2:1 blit of a 32x32 chain's 8x8 level read black with a 32-byte pitch.

## 12. Programmable tier (`pipe.cc`)

### 12.1 Texture layout

Uncompressed colour textures get the driver layout (`pipe_tex_size`, gpu-srv `driver_layout`): Mesa
nv50_miptree_init_layout_tiled with GOB depth 1. Per level l: pitch `align(w_l * bpp, 64)`, tile mode
`nv50_tex_choose_tile_dims` of h_l (block height 1-32 GOBs, bits 7:4), size `pitch * align(h_l, 4 << ty) * d_l`
(d_l > 1 only for 3D); layers are `align(chain, 64 << (ty_0 + 2))` apart. Exceptions, which keep the gpu-srv pitch
layout: storage images (`kTexUseStorage`, compute addresses images as pitch), Z16 depth (no zeta before GT200),
multisample and compressed formats, layered targets on the G80 class (0x5097 TICs have no first level) and, with `set tiling 0`, every
target but 3D. TICs carry the tile bits in word 2 (`tile << 18` for 7:4, `<< 17` for 11:8) and the view's level
range in word 7 (`last << 4 | first`, G84+); on the G80 class the TIC is rebased to the base level.
Render targets in the driver layout give the level's tile mode in RT_ADDRESS word 3. Writes and reads
(`pipe_tex_write`, `pipe_tex_read`) and copies go through 2D surfaces and M2MF with the tile mode, buffer copies
(`pipe_tex_copy`, whole texels) through M2MF in order with the queued work;
`stage_read_tiled` copies into the readback buffer (the 2D engine for rows over 64 KiB). MEASURED on the G86 and
removed: small writes to idle levels as CPU stores in GOB order through BAR1 (`set tex_bar1 1`, as `pipe_write` for
linear BOs) left 52 and 267 wrong texels in 2000 lightmap-like subrect uploads (bar1-probe) and took 1111 us per
upload and draw against 1135 us through the staging copies. Targets drawn in place count as busy until their draw
passes.

Colour BOs (`color_layout`, docs/gpu-3d-interface.md) with the target hint and a BGRA8/RGBA8 format are one such level:
`ColorSurf::tiling` = 0x100 | tile mode, pitch `align(w * 4, 64)`. Buffers that are also shown get tile mode 0, the
one-GOB blocks of the display's block-linear scanout (`disp_flip`, G84+ cores only); the others the tile mode of their
height. They are drawn, sampled and copied in place like driver-layout textures. `color_show` waits for the queued
rendering and flips. `color_cpu_begin` reads the rectangle through the DMA staging (M2MF) into cached rows and
`color_cpu_end` writes them back through staging slots with the 2D engine. MEASURED on the G86: the earlier linear
copy read through uncached BAR1 cost 2.3 ms of gpu-srv CPU per 40x40 glReadPixels (piglit lodbias 32 s).
Depth textures (Z24S8, Z32F, Z32F_S8X24) take the same layout in the window of their zeta storage type (`bl_base`:
0x20, 0x40, 0x60 views); depth BOs without a typed texture (window and renderbuffer depth, `pipe_zs_size`, gpu-srv
`driver_zs`) are one such level. Both are bound in place as ZETA with the level's tile mode in ZETA_ADDRESS word 3,
sampled in place, written by M2MF (the 2D engine traps in ZF32_X24S8 pages) and copied unscaled by M2MF. Other
depth blits draw (Mesa nv50_blit_3d): the source sampled in its depth format, the destination bound in place as
the colour view of its format (Mesa nv50_blit_zeta_to_colour_format: RGBA8 for Z24S8, R32_FLOAT for Z32F,
R32G32_FLOAT for Z32F_S8X24), as for multisampled depth. MEASURED on the G86: RG32UI in Z32_S8_X24 pages traps
PROP RT_STORAGE_TYPE_MISMATCH (piglit getteximage-depth). Copies through colour copies and pitch surfaces keep the
exact views (RGBA8 for Z32F, RG32UI for Z32F_S8X24).
Scaled linear depth blits (glGenerateMipmap) sample the depth with a linear filter and the stencil nearest;
scaled linear blits that include stencil are refused, stencil has no filter.

MEASURED on the G86: flips to these buffers (`tile_scanout` on by default); Quake timedemo demo1 runs at
270 fps in a 640x480 window and 160 fps fullscreen at 1024x768 (main 20c9d0ce + ccc44ebd, INTERACTIVE=1,
2026-12-17). An earlier measurement gave 220 fps in the window against 175 fps with linear buffers, whose
presents copy the colour copy back first.

### 12.2 Draw tier

`gpu::pipe` draws that `pipe_draw_supported` refuses run in software on the same BOs. Hardware tier, checked
per draw:
- One B8G8R8A8/R8G8B8A8 pitch colour target and/or a Z24S8 depth BO; depth draws go through the colour and
  zeta copies of §11 (`csurf_acquire`/`zeta_acquire`), colour-only draws onto a current copy or the pitch BO.
- 2D/RECT textures, uncompressed, no depth compare. A level with a pitch that is a multiple of 64 bytes and a
  256-byte aligned base is sampled in place (Mesa nv50_miptree_init_layout_linear). Mip chains (mip filter
  reaching past the base level, 2D only) and levels a pitch TIC cannot address sample the block-linear copy of
  §7 (`mip_chain`) for texel sizes of 1, 2, 4, 8 and 16 bytes, copied with the raw 2D format of that size
  (R8, R16, BGRA8, RGBA16F, RGBA32F as Mesa nv50_2d_format); RECT keeps unnormalized coordinates. TICs use
  entries [1024, 2048), cached per stage and unit.
- Constant buffers from CPU memory, up to 16 KiB per slot: IR binding b is c[b+1], c[0] holds the driver aux
  words (`nv::g80::aux_words`). Uploads go through CB_ADDR/CB_DATA, only for words that changed.
- Vertex formats `nv::g80::vtx_code` encodes, stride up to 0xfff; array L feeds attribute L; constant
  attributes through VTX_ATTR_4F (0x500).
- Indexed draws read 1/2/4-byte indices from the buffer: a long non-incrementing header (`0x00030000 |
  subc << 13 | mthd`, count word) ends the push segment and an IB entry points at the index data
  (Mesa nv50_draw_elements, `push_data`). Tesla IB entries have no NO_PREFETCH flag: G86 reads bit 31 as
  length bit 21 (MEASURED: a DMA_PUSHER INVALID_CMD with DMA_PUT 0x800000 past the data). U16/U8 start
  offsets go into VB_ELEMENT_U16/U8_SETUP.
- Viewport: VIEWPORT_HORIZ is the target size; the scissor (or the target) intersected with the viewport
  clips, clamped to 8192 (nv50_validate_scissor). MEASURED: 0xffff in SCISSOR_HORIZ is a DATA_ERROR.
- Clears use CLEAR_BUFFERS over a VIEWPORT_HORIZ clear rectangle.

`pipe_write` writes through BAR1 when no queued pipe draw reads the range, no SIFC write to it is pending and
no active copy covers it; otherwise SIFC R8 (Mesa nv50_sifc_linear_u8) orders it after the queued work.
MEASURED: with SIFC only, libGL's per-upload GLSL texture mirror moved 113 MB through the push buffer during
a Quake timedemo (83.5 fps against 108.9 fps); with the BAR1 path 105.9 fps.

MEASURED on the G86: `glsuite` 54/65 (main: 48/64; the 11 remaining failures are fixed-function texture
and clip cases that fail on main too), `vksuite` 22/22 (main: 5/22), gldemo, vkdemo and `glgears --verify`
without errors. MEASURED: glsuite 65/65 and vksuite 22/22 with every pipe draw on the GPU (`pipe_hw=33
pipe_sw=0` in /dev/fb0/ctl; before the block-linear copies, 2x2 and 8x8 BGRA8 textures sent 6 draws to
software). UNVERIFIED: multiple render targets, point sprites, non-2D textures, 16-bit
render targets and Z16 stay in software.

Vulkan 1.0 limits (`pipe_caps`, libvk `vk_device.cc`):
- Compute storage buffers (dense from g[0]) and storage images share the 14 free g[] slots: caps report 7 + 7, so
  every combination within both limits compiles. Storage images are pitch linear with per-format compiled variants
  (`pipe_cp_variant`), sRGB through the transfer function in the shader.
- Graphics stages read storage buffer b (read only) as texel fetches of an R32UI ONE_D_BUFFER TIC bound at slot
  16 + b with TSC 0 (`ldg_tic`, `sbuf_tex`): 16 per stage, 512 MiB per binding (the 2^27 texel limit), so
  maxStorageBufferRange is 512 MiB. TIC slots 16..31 (TEX TIC index bits 9-16, Mesa E:1715) and fetches past a
  buffer view returning 0 were verified on the G86 (cs-ticprobe). TSC 0 is bound to a storage buffer entry when
  no texture uses unit 0.
- The first draw after a dispatch serializes the compute and 3D engines and flushes the constant and vertex caches.
- Texture units: Vulkan's per-stage minimums (16 sampled images, 4 storage images, 4 input attachments, and
  maxPerStageResources at least their sum with the other types, up to 128) cannot hold together in a shared pool of
  16 units. Units only fetched or size-queried (storage image reads, texel buffers, input attachments, `texelFetch`)
  take bindings 16..31 = TIC slots 32..47 with TSC 0 (`nv::map_units`, `g80_unit_tic`); TEX_LIMITS is 0x64
  (16 samplers, 64 TICs; rnndb allows TEXTURES_LOG2 up to 7, Mesa uses 0x54). A fetch-only unit below 16 moves up
  when a sampling unit from 16 up needs its binding. Caps max_tex_bindings 32 (the IR unit space), so libvk reports
  16 sampled images, 7 storage images (limited by the compute images) and 8 input attachments. TIC slots 32..35
  were verified on the G86 (vksuite texture-units, 16 sampled and 4 storage images in one fragment shader).
- Stencil views (`kS8Uint`): TIC G8R24 / R32_B24G8 UINT reading G, as Mesa X24S8_UINT / X32_S8X24_UINT; with the
  multisampled views this gives sampledImageStencilSampleCounts 1 | 4. UNVERIFIED on hardware.
- Draws without targets: RT_CONTROL 0, no zeta, the 8192 window (Mesa nv50_validate_fb with no attachments).
  MULTISAMPLE_MODE follows the kPipeSetTargets sample count (framebufferNoAttachmentsSampleCounts); Mesa keeps MS1
  there, so whether the G86 rasterizes several samples without a target is UNVERIFIED.
- Viewport arrays (multiViewport): 16 VIEWPORT_SCALE / TRANSLATE, DEPTH_RANGE, VIEWPORT_HORIZ and SCISSOR entries;
  the GP's viewport index through GP_VIEWPORT_ID_ENABLE and SEMANTIC_VIEWPORT, also for the FP (Mesa
  nv50_fp_linkage_validate). The VP cannot write it (no kPipeFeat2VertexLayer, as Mesa nv50).
- Depth clamp: DEPTH_RANGE holds the depth range only with clamping (VIEW_VOLUME_CLIP_CTRL 0x1098), [0, 1]
  otherwise. MEASURED on the G86: without clamping, fragments whose shader depth lies beyond DEPTH_RANGE are
  discarded (glsuite clamped_depth, written 0.875 in range 0.25..0.75); the GL leaves them unclipped.
- Cull distances: after the enabled clip distances in the 8 hardware distances, CULL in CLIP_DISTANCE_MODE 0x1940
  and enabled in CLIP_DISTANCE_ENABLE (Mesa nv50_program.c); more than 8 together are declined.

Vulkan 1.0 features and limits the G86 cannot report (the class 0x8297 lacks them; Mesa nv50_screen.c gates them
on NVA0 / NVA3 or never enables them):
- 60 interpolant components: maxVertexOutputComponents, maxGeometryInputComponents and maxFragmentInputComponents
  are 60 against the minimum 64: VP_REG_ALLOC_RESULT above 64 (with HPOS) is a DATA_ERROR on the G86, as Mesa
  nv50 limits the FP to 15 inputs (`kVaryingSlots`).
- imageCubeArray, independentBlend (per-target blend functions, BLEND_INDEPENDENT traps), sampleRateShading,
  shaderImageGatherExtended (no TEX gather): NVA3 and later.
- shaderFloat64 (NVA0, GT200), shaderInt64, shaderInt16.
- fragmentStoresAndAtomics, vertexPipelineStoresAndAtomics: graphics storage buffers are read-only texel fetches;
  Mesa nv50 exposes shader buffers and images only to compute. Global stores from graphics programs are UNVERIFIED.
- Possible later work, present in the hardware: depthBounds (DEPTH_BOUNDS, Mesa depth_bounds_test) and
  pipelineStatisticsQuery (Mesa query_pipeline_statistics), both need new ABI state or query types.

### 12.1 OpenGL 3.3 limits and known piglit differences

libGL reports GL 3.3 core (GLSL 3.30) from `pipe_caps`. Every GLSL 3.30 built-in function, sampler type,
built-in variable and layout qualifier builds through the frontend and the G80 compiler for every stage
(g80_test `glsl330_checks`; the ALU functions are also compared against their expected values).

Hardware limits below the GL 3.3 minimums (Mesa nv50 has the same ones):
- Interpolants: the VP/GP result map and the FP input map have 64 entries, of which the position takes 4
  (`kVaryingSlots` 60). MAX_VARYING_COMPONENTS is 60, the GL 3.2/3.3 minimum (GL 3.0/3.1 ask for 64, so
  piglit gl-3.0-minmax and gl-3.1-minmax fail). MAX_VERTEX_OUTPUT_COMPONENTS and
  MAX_GEOMETRY_INPUT_COMPONENTS are 60 (minimum 64), MAX_GEOMETRY_OUTPUT_COMPONENTS and
  MAX_FRAGMENT_INPUT_COMPONENTS 60 (minimum 128). Mesa nv50 reports 64 for vertex and geometry outputs
  (16 outputs including the position) and 60 for geometry and fragment inputs.

The G86 limit was MEASURED (commit 965b1c75): with 64 components (VP_REG_ALLOC_RESULT 68) glsl-max-varyings
lost the GPU (gr status 0x100000, data 0x44 at method 0x16b8), so gl-3.0-minmax and gl-3.1-minmax are expected
failures on the G86.

Rasterization the hardware does its own way (Mesa nv50 programs the same state; not emulated):
- Smooth points (POINT_SMOOTH_ENABLE): edge coverage 0.322 where piglit's analytic disc gives 0.341, so
  gl-2.1-point-smooth warns.
- Smooth lines are drawn as quads instead (Mesa nv50 uses LINE_SMOOTH_ENABLE): the line geometry program
  (`gpu/core/util/prim_aa.cc` line_aa_gs, one per vertex program, flat output mask and provoking vertex) clips each segment
  to w > 0 and emits a strip one pixel beyond its ends and half the width plus one pixel to its sides, with the
  varyings at their perspective-correct values there and the flat ones from the provoking vertex. It adds the
  varying (across, along, length, half width) in pixels. The fragment variant (line_aa_fs, Prog::variants with
  kVariantLineAa) multiplies the colour alpha by the box-filter coverage across times the stippled share of
  [along - 0.5, along + 0.5] within the segment. The quads are not culled, offset or two-sided, and front facing
  reads true. Both programs read c[line_cb], filled by line_aa_params(). The hardware LINE_SMOOTH still draws
  stippled strips and loops (their stipple counter runs on across segments), lines with an application geometry
  shader, transform feedback or several viewports, and multisampled draws (GL 4.6 section 14.5.4). UNVERIFIED on
  the G86.

Blending of norm16 and snorm8 targets (beyond Mesa nv50, which marks them non-blendable and lets piglit skip the
fbo-blending-formats / fbo-blending-snorm subtests through ARB_internalformat_query2 FRAMEBUFFER_BLEND):
- The G86 renders these "C" formats but does not blend them. `pipe_fmt_caps` reports kFmtCapBlend anyway, and a
  blended draw goes through `draw_shadowed`: each such target is copied into an RGBA32F pitch shadow in driver VRAM
  (blit_draw), the draw blends there and the shadow is converted back by a second blit_draw. The write-back after
  every draw keeps the clamping between draws exact; the cost is two full-target copies per blended draw.
- Components the format lacks are masked in the shadow draw, so they read as 0, 0, 1 as on the target. The blend
  constant is clamped to [0, 1] ([-1, 1] when all shadowed targets are snorm), and FRAG_COLOR_CLAMP clamps the
  source colour when every target is unorm. Snorm source colours outside [-1, 1] blend unclamped (the hardware
  clamp is [0, 1] only); destination and result clamp exactly.
- Logic ops keep the target. Multisampled, layered and native 3D targets are declined (`no()`).
- The host test is nvt_test `test_blend_shadow` (draw order, formats, clamps). UNVERIFIED on hardware.

# Part S: shaders (G80 / Tesla sm_1x code generator)

Implementation: `gpu/drivers/nv-tesla/cg/` (namespace `fb::nvt`, internals `fb::nvt::cg`, encoders `fb::nvt::g80`):
`g80_cg.h` (driver contract and entry points), `g80.h` (instruction encoders), `lir.h` (pre-encoded instructions on
virtual registers), `isel.cc` (IR to LIR), `ra.cc` (liveness, linear scan, spilling), `emit.cc` (register and branch
fixups, relocations, `g80_compile` / `g80_relocate`). Target: G84..G98 class, verified for G86 (GeForce 8400 GS,
chipset 0x86, 3D class 0x8297) with `envydis -V g84`.

Citation prefixes (Mesa = `src/gallium/drivers/nouveau/`, envytools = `docs/hw/graph/tesla/cuda/` unless noted):
`E:` = `codegen/nv50_ir_emit_nv50.cpp`, `L:` = `codegen/nv50_ir_lowering_nv50.cpp`,
`N:` = `codegen/nv50_ir_from_nir.cpp`, `P:` = `nv50/nv50_program.c`, `X:` = `nv50/nv50_3d.xml.h`,
`G:` = envytools `envydis/g80.c`, `I:` = `isa.rst`, `C:` = `control.rst`, `T:` = `texture.rst`, `D:` = `data.rst`,
`INT:` = `int.rst`. Nothing was copied from these sources. They were read to establish the encodings, and every
encoding below is checked against envydis output by the host test.

## S.1 Instruction formats

G80 code is a stream of 32-bit little-endian words. Instructions are 4 bytes (short) or 8 bytes (long). The
generator emits **long forms only**, so every instruction is 8-byte aligned and branch targets are simply
`8 * index`. Instruction kinds by word 0 bits 0..1 and word 1 bits 0..1 (I:318-327, G:1544 `tabroot`):

| w0[1:0] | w1[1:0] | kind |
|---|---|---|
| 0 | - | short normal (not emitted) |
| 1 | 0 | long normal |
| 1 | 1 | long normal + **exit** after the instruction |
| 1 | 2 | long normal + **join** |
| 1 | 3 | long immediate |
| 2 | - | short control (not emitted) |
| 3 | any | long control |

The exit/join values in this table follow envydis (G:1548-1549, `tabroot`) and Mesa (`code[1] |= 0x2` for join, `|= 0x1` for
exit, E:2145-2149). I:322-323 lists them the other way round. Two independent code sources agree, so the doc table is
taken to be wrong. **UNVERIFIED** on hardware.

The exit and join flags are not predicated: Mesa emits `OP_EXIT` / `OP_JOIN` as a nop with predicate "never"
plus the flag (E:834 `emitNOP`, E:1949-1952). The generator does the same: `exit` = `f0000001 e0000001`, `join` =
`f0000001 e0000002`. envydis prints them as `exit (never) nop` / `join (never) nop`.

### S.1.1 Long normal fields (I:398-427, register fields G:312-352)

| Bits | Field |
|---|---|
| w0 2..8 | destination register (7 bits). With w1 bit 3 set, 0x7f means "no destination" (G:893 `tablldst`), any other value means o[] |
| w0 9..15 | source A register; w1 bit 21 selects a[] / s[] instead (G:829 `tablsw`) |
| w0 16..22 | source B register, or c[] word offset (7 bits) when w0 bit 23 is set (G:854 `tablc2w`) |
| w0 23 / 24 | source B / source C is c[bank][...] (I:406-407). B and C are never both c[] (G:854, G:880 `tablc3w`) |
| w0 25 | $a post increment (not used) |
| w0 26..27 + w1 bit 2 | $a register index (G:319 `lareg_bf`) |
| w0 28..31 | primary opcode |
| w1 3 | destination type (discard / o[]) |
| w1 4..5, 6 | $c destination, $c write enable (E:262-282 `emitFlagsWr`) |
| w1 7..11, 12..13 | predicate condition, $c source (E:246-260 `emitFlagsRd`). 0xf on $c0 = always gives `0x780` |
| w1 14..20 | source C register, or c[] word offset when w0 bit 24 is set |
| w1 22..25 | c[] bank (G:507 `lcmem_idx`) |
| w1 26, 27 | modifier 1 / 2 (usually neg A / neg B) |
| w1 29..31 | secondary opcode |

Registers: `$r0..$r127`, of which the first REG_ALLOC_TEMP are usable; the others are "forced to 0" (I:110-115). The
generator allocates `$r0..$r62` and uses `$r63` as the zero register (`kRZ`). That works because REG_ALLOC_TEMP is
at most 63, and because the 6-bit fields of the immediate forms (I:429-431) can still name it. envydis notes that an
instruction may hold $o registers (G:272-275); nothing in the references says what a write to a register above REG_ALLOC_TEMP does, so `$r63` is only ever read.
FP result registers are kept inside `alloc_temp` (emit.cc raises it to `result_count`).

Source operand slots as used by Mesa's forms: MAD form A@9, B@16, C@46 (E:487 `emitForm_MAD`), ADD form A@9,
second source in the C field (E:516 `emitForm_ADD`). c[] operands: `setSrcFileBits` E:357-437 (bit 23 / 24, bank at
w1 22).

### S.1.2 Long immediate (I:374-396, E:302-315 `setImmediate`)

`w0 = op | 1 | d << 2 | a << 9 | (imm & 0x3f) << 16`, `w1 = 3 | (imm >> 6) << 2`. Register fields are 6 bits.
There is no predicate field, so the generator never predicates an immediate form (`Isel::emitp` rejects it).

| Encoder | w0 | Notes | Source |
|---|---|---|---|
| `mov_imm` | `0x10008000` | bit 15 = b32 | G:779 |
| `iadd_imm` | `0x20008000` | bit 22 sub, bit 28 subr, bit 8 sat | G:782, G:635 `tabaddop` |
| `fadd_imm` | `0xb0000000` | neg A bit 15, neg imm bit 22, sat bit 8 | G:794 |
| `fmul_imm` | `0xc0000000` | neg A bit 15, neg imm bit 22. The sat bit 8 is G200 only (`sm1satg200`, G:650) | G:796 |
| `logic_imm` | `0xd0000000` and / `0xd0000100` or / `0xd0008000` xor | | G:799-801 |

### S.1.3 Long control (I:433-450, E:1807-1862 `emitFlow`)

`w0 = 3 | op << 28 | ((addr >> 2) & 0xffff) << 11`, `w1 = ((addr >> 18) & 0x3f) << 14 | predicate`. The address is
an **absolute** byte address in the stage's code segment. Ops (G:1525-1541 `tabc`, E:2081-2109):

| op | name | predicate | generator use |
|---|---|---|---|
| 0 | discard | yes | IR `Kill` |
| 1 | bra | yes | if / else / loop back edge / `Cont`, the non-uniform lod loop |
| 3 | ret | yes | not used (IR `Ret` becomes the exit sequence) |
| 4 | breakaddr (prebreak) | no, w1 = 0 | IR `Loop` |
| 5 | break | yes | IR `Break` |
| 6 / 7 | quadon / quadpop | no | explicit derivative lookups |
| 0xa | joinat | no, w1 = 0 | if with reconvergence |

`emitFlow` sets the predicate field only for bra/break/discard/ret (E:1813-1822). joinat and breakaddr are emitted
with `w1 = 0`, which envydis prints without a predicate (`IGNPRED`, G:1525-1541 `tabc`).
**Relocation**: every bra / joinat / breakaddr gets a `G80Reloc{word}`. `g80_relocate` adds the upload offset to the
24-bit address (E:1847-1858 record relocations with the same split: 16 bits at w0 11, 6 bits at w1 14).

## S.2 Opcode table (long normal)

All values are checked in `tmp/g80-test/g80_test.cc` (`golden::kTable`, 91 forms) against the words and against the
envydis text.

| Encoder | w0 / w1 base | envydis | Source |
|---|---|---|---|
| `fadd` | `b0000001` / `00000780`, neg A w1 26, neg B w1 27, B in the C field | `add rn f32 $r1 $r2 neg $r3` | E:1031 `emitFADD`, G:1394 |
| `fmul` | `c0000001` / `00000780`, neg w1 27 (`m2neg`), rz w1 0xc000 | `mul rz f32 ...` | E:1153 `emitFMUL`, G:1413 |
| `fmad` | `e0000001` / `00000780`, neg product w1 26, neg addend w1 27 | `add f32 $r1 neg (mul $r2 $r3) $r4` | E:980 `emitFMAD`, G:1436 |
| `fminmax` | `b0000001` / `80000780` max, `a0000780` min; neg A/B w1 26/27, abs A/B w1 20/19 | `max f32 $r1 neg $r2 abs $r3` | E:948 `emitMINMAX`, G:1397-1400 |
| `fset` | `b0000001` / `60000780 \| cc << 14` (4-bit cc) | `set $r1 l f32 $r2 $r3` | E:1299 `emitSET`, G:1100 `tabsetf` |
| `cvt` | `a0000001` / type: `c4004000` f32<-f32, `44014000` f32<-s32, `44004000` f32<-u32, `8c004000` s32<-f32, `84004000` u32<-f32; rounding w1 17..18, integer rounding w1 27; neg w1 29, abs w1 20, sat w1 19 | `cvt rzi s32 $r1 f32 $r2` | E:1334 `roundMode_CVT`, E:1351 `emitCVT`, G:1345-1393 |
| `preop` | `b0000001` / `c0000780` presin, `c0004780` preex2 | `preex2 f32 $r1 $r2` | E:1549 `emitPreOp`, G:1402-1403 |
| `sfu` | `90000001` / subop << 29: 0 rcp, 2 rsqrt, 3 lg2, 4 sin, 5 cos, 6 ex2; neg w1 26, abs w1 20 (rcp/rsqrt/lg2 only) | `rsqrt f32 $r1 neg abs $r2` | E:1561 `emitSFnOp`, G:1337-1342 |
| `iadd` | `20000001` / `04000780` (b32), sub w0 bit 22, subr w0 bit 28, B in C | `sub b32 $r1 $r63 $r3` | E:1084 `emitUADD`, G:1292, G:635 |
| `imad24` | `60000001` / `60000780` d = lo32(u24 a * u24 b) + c | `add $r1 (mul u24 $r2 $r3) $r4` | INT:152-178, G:1321 |
| `iminmax` | `30000001` / `84000780` / `a4000780`, signed w1 27 | `max s32 $r1 $r2 $r3` | E:948, G:1297-1301 |
| `iset` | `30000001` / `64000780 \| cc << 14` (3-bit cc), signed w1 27 | `set $c1 # lg u32 $r2 $r63` | E:1299, G:1088 `tabseti` |
| `logic` | `d0000001` / `04000780 \| op << 14`, not A w1 16, not B w1 17 | `xor b32 $r1 not $r2 $r3` | E:1602 `emitLogicOp`, G:1219 |
| `inot` | `d0000001` / `0402c780`: mov2 of not B, with the source in A and B | `mov2 b32 $r1 $r2 not $r2` | E:1584 `emitNOT` |
| `shift` | `30000001` / `c4000780` shl, `e4000780` shr, signed w1 27; immediate count w1 20 + w0 16..22 | `shr u32 $r1 $r2 0x18` | E:1653 `emitShift`, G:1303-1308 |
| `mov` | `10000001` / `04000780 \| lanes << 14` | `(l1) mov b32 $r1 $r2` | E:755 `emitMOV`, G:1143 `tablane` |
| `ld_c` | `10000001 \| word << 9` / `2400c780 \| bank << 22` | `ld $r1 b32 c1[$a1+0xc]` | E:619 `emitLOAD`, G:1164 `tabfcon`, G:451 (14-bit word) |
| `ld_a` (VP) | `10000001 \| word << 9` / `0423c780` | `mov b32 $r1 a[0x14]` | E:619, G:1258 |
| `st_o` (VP) | `00000001 \| word << 9` / `80c00780`, source in the C field | `st b32 o[0x1c] $r3` | E:692 `emitSTORE`, G:1263 |
| `ld_l` / `st_l` | `d0000001 \| bytes << 9` / `40c00780` / `60c00780`; the st data register is in the DST field | `ld b32 $r1 l[$a1+0x10]` | E:619/692, G:1427-1428, G:565 (16-bit byte offset, G:449) |
| `shl_a` | `00000001 \| areg << 2 \| cnt << 16` / `c0000780` | `shl $a1 $r2 0x4` | E:1640 `emitARL`, G:1265, D:111-127 |
| `interp` | `80000001 \| (addr / 4) << 16` / mode << 16 (0 linear, 1 centroid, 2 perspective (w in A), 4 flat) | `interp $r1 cent v[0x14] $r3` | E:915 `emitINTERP`, G:1330-1334 |
| `quadop` | `c0000001 \| lane << 16 \| qop3 << 20` / `80000780 \| qop0 << 26 \| qop1 << 24 \| qop2 << 22`, A@9 from lane `lane` (4 = dx: lane ^ 1, 5 = dy: lane ^ 2), C@46 own value | `quadop f32 sub subr sub subr $r1 dx $r2 $r2` | E:841 `emitQUADOP`, E:2114-2118 (ddx 0x99 lane 4, ddy 0xa5 lane 5), G:1417, G:1177-1217 |
| `tex` | `f0000001 \| unit << 9 \| unit << 17 \| (argc - 1) << 22 \| (mask & 3) << 25`, cube `08000000`, fetch `01000000` / bias `20000000`, lod `40000000`, size `60000000`, `(mask & 0xc) << 12`, deriv w1 bit 3 | `texbias all $r4:#:#:$r5 $t3 $s3 $r4:$r5:$r6` | E:1688 `emitTEX`, E:1751 `emitTXQ`, G:1447-1462 |
| `nop` | `f0000001` / `e0000000` | `(never) nop` | E:834, G:1480 |

QUADOP qop values: 0 add (A + C), 1 subr (C - A), 2 sub (A - C), 3 mov2 (C). The order follows Mesa's `QUADOP(q, r, s,
t)` macro (L:220), which packs lane 0 in the top bits. envydis prints qop0..qop3 in that order. The arithmetic
meaning was derived from the ddx/ddy constants: 0x99 = (sub, subr, sub, subr) on dx gives `x[1] - x[0]` on both
lanes of the upper row. **UNVERIFIED** on hardware, but it is consistent with Mesa's TXD lowering tables (L:991-997).

Explicit gradients on cube maps do not take this quad lowering: neighbours at c + d may lie on other faces (piglit
tex-miplevel-selection textureGrad Cube: level 0 instead of 1 on the G86). lower_tex samples them with TXL at the GL
lod on c's face, computed as for seamless filtering (ir.cc cube_lod). Shadow cube maps keep the quad lowering, as TXL
would need 5 arguments. Next to the seamless lowering the other values of such a program took 61 of 63 registers
before the quad lanes needed their 4-register tuple, and the register class keeps a register for the whole program, so
the programs were refused (piglit tex-miplevel-selection textureGrad CubeShadow: "unknown value" on TWO). The allocator
now keeps the top registers for the region values when that happens, as many as they need at once, and spills other
values instead (g80_test cube_grad_shadow: 60 registers, 12 spills).

## S.3 Memory spaces

| Space | Access | Addressing |
|---|---|---|
| `a[]` (VP inputs) | `ld_a` (mov from a[] word) | word = input slot (S.6) |
| `o[]` (VP results) | `st_o` | word = result slot |
| `v[]` (FP interpolants) | `interp` | byte address = slot * 4. Front face is `v[0x3fc]` flat: ~0 front, 0 back (Mesa SV_FACE, `N:` sysval path) |
| `c[0..15][]` | ALU operand B or C: c[bank][word], 7-bit word = byte offsets 0..0x1fc. Larger offsets or $a use `ld_c` (14-bit word = 64 KiB) | `$a + word * 4` (I:545-569) |
| `l[]` | `ld_l` / `st_l` b32 | `$a + byte offset` (16 bits, not scaled, G:567) |

`$a1` is the only address register used. It is written with `shl $a1, $rX, 4` (vec4 index to byte offset, D:113-127).
$a registers are 16 bits wide (I:128).

## S.4 Condition codes and predicates

Flags (I:136-152): Z (bit 0), S (bit 1), C (bit 2), O (bit 3). For float results NaN sets both Z and S. The
predicate table (5-bit condition on the selected $c) is at I:465-500 and G:1493 `tabp`. The generator uses only `e`
(Z & ~S), `lg` (~Z) and always. IR booleans are tested with `set $cN # lg u32 x, $r63` (write $c only, no register
destination): `lg` then means x != 0 and `e` means x == 0. This mirrors Mesa `handleSLCT` (L:1177-1205). $c0..$c3 are
used round-robin by each lowering and never stay live across IR instructions.

## S.5 Control flow

Thread state and stack: I:266-285. Instruction semantics: C:20-110 (exit, bra, joinat, join, breakaddr, break) and
C:183-204 (quadon/quadpop).

| IR | Code |
|---|---|
| `If c` (reconverging) | `set $c # lg c, 0`; `joinat L_end`; `(e $c) bra L_else`; ...; `L_end: join nop` |
| `If c` (an arm ends in Break/Cont/Ret, or if depth > 6) | as above without `joinat` / `join`, as Mesa visit(nir_if) does (N:1572-1630) |
| `Else` | `bra L_end`; `L_else:` |
| `Loop` / `EndLoop` | `breakaddr L_end`; `L_head:` ... `bra L_head`; `L_end:` (N:1640-1655) |
| `Break` / `Cont` | `break` / `bra L_head`. Mesa also turns continue into a branch to the loop head (L:1238 `handlePRECONT` / `handleCONT`) |
| `Kill [c]` | `[(lg $c)] discard` |
| `Ret` | the exit sequence (VP: `st o[]` of every result; FP: result register moves) + `exit` nop |

"bra: if only some threads take it, one path is chosen as the active one, the other is suspended until the active
path exits or rejoins" (C:36-40). "join: switches to other diverged execution paths on the same stack level, until
they've all reached the join point, then pops off the entry" (C:76-80). The host simulator implements exactly this
model (stack entries: branch, joinat, breakaddr, quadon). When every active lane has exited or broken, it resumes
the next stack entry. Resuming a joinat entry that way continues *after* the join instruction:
**UNVERIFIED** (not documented; the generator only reaches that case when lanes break or exit inside a joined if).

`quadon` "temporarily enables all threads in the current quad, even if they were disabled before [by diverging,
exitting, or not getting started at all]" (C:193-201). Its writes therefore reach registers of lanes that wait on
another path. The allocator gives every value defined between `quadon` and `quadpop` a register that no other value
uses (ra.cc register class). The test `fp_txd_divergent` fails without this. When the other values have taken all
registers that a region tuple could use, the allocation starts again with the top registers kept for region values.

## S.6 Program I/O and driver state (contract in `g80_cg.h`)

VP inputs (P:42-95): attribute location L with read-component mask m sets nibble `L % 8` of `VP_ATTR_EN[L / 8]` to
m. The enabled components are numbered consecutively in location order, giving the a[] words. Then come vertex id
(`VP_GP_BUILTIN_ATTR_EN` `VERTEX_ID 0x1 | DRAW_ARRAYS_ADD_START 0x1000`) and instance id (`INSTANCE_ID 0x10`), in
that order (X:1487-1491, P:93-96). If nothing is enabled, `attr_en[0] = 0xf` (P:85-91).

VP results: position is result slots 0..3. The other outputs follow in module order, one slot per written component
(`G80Program::outputs[i] = {slot, mask}`), and `result_count` = number of slots. Clip distances set `clip_mask`.

FP inputs (P:147-207): first the position components that are read, with `w` always included (`UMASK` = interp_ctrl
bits 24..27). Then the non-flat inputs, then the flat inputs, each with only the components it reads. Slots are
consecutive. `interp_ctrl = UMASK << 24 | nonflat << 16 | count` (X:1821-1834). The driver adds the map offset in bits
8..15. Perspective inputs: `w = rcp(interp linear v[pos.w])`, then `interp v[slot] * w` (Mesa FP prologue,
N:1516-1518). `kFragCoord.y` = `y * c0[0x10] + c0[0x14]`, `kPointCoord.y` = `t * c0[0x18] + c0[0x1c]` (driver
buffer layout in `g80_cg.h`).

For GL_FLAT the rasterizer selects the provoking vertex. The fragment program must also read primary and
secondary colours with flat interpolation. A perspective load would multiply the constant colour by W, making
floors flash black or white in TyrQuake on GT218. The flat variant keeps smooth texture coordinates ahead of
the colours, so FFC0 points to the first colour slot and can differ from the start of the fragment inputs.

FP results (P:209-250): colour n component c in `$r(4n + c)`; depth in `$r(result_count - 1)` after the colours;
`result_count = 4` without outputs. `fp_control`: `MULTIPLE_RESULTS 0x1` for more than one colour,
`EXPORTS_Z 0x100` with `fp_ctrl_196c = 0x11`, `USES_KIL 0x100000` (P:405-416, X:1843-1845). `alloc_temp = max(4, used
registers)` (P:396).

Constants: IR binding b is c[b + 1]; c[0] is the driver's. Binding >= 15 is refused.

## S.7 Textures (T:20-100, E:1688-1767, L:774-1061)

Arguments in one register tuple, in the order x, y, z, layer (integer), reference, bias/lod (T:28-30). The same tuple
receives the results, packed in mask order (`$r4:#:#:$r5` for mask 0x9). Tuples of 3..4 registers are aligned to 4,
pairs to 2 (I:117-125 for the 64/128-bit register rule). At most 4 arguments (2-bit count field).

| IR | Code |
|---|---|
| `Tex` | `texauto` (implicit derivatives in FP; lod 0 in VP) |
| `Txp` | coordinates (and a reference not in .w) times `rcp(q)` |
| `Txb` / `Txl` with a quad-uniform value (immediate / constant) | `texbias` / `texlod` |
| `Txl` with a register lod | `joinat`; per lane l: `quadop subr` against lane l's lod writing `$c`, `(e $c) bra L_tex`; `L_tex: texlod`; `join` (L:955-986) |
| `Txb` with a register bias | group index g = highest quad lane with the same bias (quadop compares), then per group a predicated `texbias` with the whole quad's coordinates (L:889-953) |
| `Txd` | 4 x { `quadon`; broadcast lane l's coordinates; build the quad around lane l from its ddx/ddy (L:991-997 tables); `texauto deriv`; `quadpop`; `(l<l>) mov` of the results } (L:989-1061) |
| `Txf` | `texfetch`, integer x, y, z, layer, lod |
| `Txs` | `texsize`, integer lod in, (w, h, d, levels) out (T:85-96) |
| cube | coordinates divided by the largest magnitude before the lookup (L:782-795) |
| array layer | `cvt rni u32` of the float layer, then `min 511` (L:832) |
| shadow | the hardware returns one component (mask 1); the result is `(r, 0, 0, 1)` |

## S.8 IR lowerings without a single G80 instruction

| IR | Lowering | Source |
|---|---|---|
| `IMul` | 3 x `mad u24` + 2 x `shr 24` + `shl 24`: lo32 = a0*b0 + ((a1*b0 + a0*b1) << 24) on 24-bit parts | L:476 `handleMUL` (same identity) |
| `IDiv` / `UDiv` / `IMod` / `UMod` | f32 reciprocal lowered by 2 ulp (`add -2` on the bits), truncating `mul rz` + `cvt rzi`, remainder, second quotient step, 2 final corrections; signed variants via |x| = max(x, -x) and a sign fix; x / 0 = 0 and x % 0 = 0 as in the IR | L:508-600 `handleDIV` / `handleMOD` |
| `IAbs` / `INeg` | `max s32 (a, 0 - a)` / `sub $r63, a` | |
| shifts | register count `and 31` first; immediate count masked | IR `& 31` semantics |
| `F2I` / `F2U` | `cvt rzi` (saturating, G:140 note) AND `set eq x, x` (NaN gives 0) | |
| float `neg` / `abs` where no modifier bit exists | `xor` / `and` / `or` of the sign bit (bit exact) | |
| `sat` | `cvt sat f32` then `max x, $r63` (cvt.sat keeps NaN, G:142 note; the G84 `mul` has no sat, G:650) | |
| `Div` / `Sqrt` | `a * rcp(b)` / `rcp(rsqrt(x))` | L:`handleDIV`, `handleSQRT` |
| `Exp2` / `Sin` / `Cos` | `preex2` / `presin`, then the SFU op | E:1549 |
| `Pow` | `ex2(preex2(lg2(x) * y))`, with pow(x, 0) = 1 forced by a predicated move | |
| `Fract` | `min(x - floor(x), 0x3f7fffff)` | IR definition |
| `Sign` | `cvt f32 s32 ((x < 0) - (x > 0))` on the set masks; NaN gives 0 | |
| `Sel` | `set $c # lg c, 0`, `mov d, s2`, `(lg $c) mov d, s1` | L:1177 `handleSLCT` |
| `Ddx` / `Ddy` | `quadop 0x99 dx` / `quadop 0xa5 dy` | E:2114-2118 |
| relative temp arrays | array in l[]; `shl $a1, idx + base, 4`; `set $c # l u32 idx, len`; `(lg $c) ld/st l[$a1 + off]`; out of range reads 0 and drops stores (as `interp.cc`) | |
| relative constants | same with `ld c[bank][$a1 + word]`, limit = the binding's vec4 count | |

## S.9 Refused (compile error with a reason, never wrong code)

Sampler unit >= 16; cube map arrays (need `texprep cube`, G:1465, which is D3D10.1 only, GT215+); texel fetch from cube maps; more than 4 texture
arguments (shadow cube or shadow 2D array with bias/lod); `Txb` and `Txd` in vertex programs; constant binding >= 15
or offset >= 64 KiB; vertex attribute location >= 16; more than 128 a[] / o[] / interpolant slots; colour index >= 8;
l[] beyond `max_local_bytes` (default 2048) or 64 KiB; unsupported input/output semantics.

## S.10 UNVERIFIED items

- Exit / join flag values (S.1): envydis and Mesa against the envytools doc table.
- Whether a joinat entry popped by unwinding (all lanes broke or exited) resumes after the join instruction (S.5).
- QUADOP operand roles (A from the selected lane, C own value) and the add/subr/sub/mov2 arithmetic (S.2).
- `min` / `max` with one NaN operand return the other operand (the simulator assumes IEEE minNum, like the IR).
- `preex2` saturation for |x| >= 128 and the `presin` range reduction (the simulator models preex2 as 7.23 fixed point after the
  envydis comment at G:1404-1410).
- `cvt` from f32 with integer rounding saturates and NaN converts to `0x80000000` / 0; the generator does not depend
  on this (NaN is masked separately).
- The tuple alignment requirement of tex arguments / results (Mesa RA aligns them; the generator aligns 2/4).
- The 511 layer limit (Mesa clamps the same way, L:832).
- The front-face interpolant `v[0x3fc]` being ~0 / 0 (Mesa `SV_FACE` lowering).
- `$r63` reads 0 in every program (true when REG_ALLOC_TEMP <= 63, I:110-115).

## S.11 Host test

`tmp/run_tests.sh g80_test` builds `tmp/g80-test/g80_test.cc` with the generator and the IR interpreter:
- the golden encoding table (envydis text check with `G80_ENVYDIS=<envydis>`);
- contract checks (attribute enables, result slots, interpolant control, FP control, relocations);
- refusals;
- differential execution against `gpu/core/shader/interp` on `tmp/g80-test/sim.h`, a bit-level decoder of the
  emitted words with a quad of 4 lanes and the stack model of S.5. It covers float/int ALU, conversions,
  divergent control flow with both path orders, partial quads, kill, relative addressing, spilling at 9..24
  registers, all texture forms and 400 random structured programs.

Programs are dumped with `G80_DUMP=<dir>` and checked with
`envydis -m g80 -V g84 -O vp|fp -i -n <file>` (no `???` / unknown in any program).
