# NVIDIA Fermi GF100 (GTX 480, chipset 0xC0) 2D/3D driver spec for nv-fermi

Copyright (C) 2026 René Rebe <rene@exactco.de>

This spec covers everything the `gpu/drivers/nv-fermi` driver emits to draw the `abi/drm.h` 2D and 3D command
stream on GF100:
- the 3D class 0x9097,
- the 2D class 0x902D,
- M2MF 0x9039,
- the TIC/TSC texture tables,
- the built-in SM20 shaders.

It was derived by reading Mesa (`/home/ai/src/ps3/rsx/mesa`, nouveau code read only), the official NVIDIA class
headers shipped in Mesa (`src/nouveau/headers/nvidia/classes/cl9097.h`, `cl902d.h`, `cl9039.h`, `cl9097tex.h`,
`cl906f.h`, `cla097sph.h`) and, for the MP count and PTE kind only, Linux nouveau. Every value carries a file:line
citation. **UNVERIFIED** marks anything that cannot be derived from those sources. PGRAPH/FECS bring-up is
specified separately in `nv-fermi-gr.md`.

- Part A: 3D class 0x9097. Init, code/TLS/constant buffers, render target and zeta, viewport/scissor,
  blend/depth/stencil/alpha test/rasterizer, vertex arrays and draw, shader stage binding, flushes.
- Part B: push-buffer headers and subchannels, 2D class 0x902D (fill, blit, SIFC mono expansion, Z
  fills), M2MF 0x9039 (inline upload, copies), TIC/TSC entry formats and binding.
- Part S: SM20 instruction encodings, the SPH layout, built-in VP/FP design, vertex buffer layout,
  constant buffer layout, program upload and binding.

Key constraints, in short:
- **Depth buffer.** Zeta must be block-linear: Mesa refuses pitch depth, and the NVIDIA ZT block-size method has
  no pitch bit. Use memory kind 0x01 for Z16 and 0x11/0x46 for Z24S8 (Part A §2.2-2.4). Pitch color + block-linear
  zeta is **UNVERIFIED**.
- **Mipmaps.** Pitch-linear textures cannot have mipmaps in Mesa. Mipmapped textures need the block-linear TIC
  layout (Part B §3.3).
- **Alpha test.** Fermi has fixed-function alpha test: ALPHA_TEST_ENABLE 0x12ec, REF 0x1310 (float), FUNC 0x1314
  (Part A §4.3). Shader KIL is only a fallback.
- **Code.** Programs must start 0x40-aligned relative to CODE_ADDRESS. After uploading code, send
  MEM_BARRIER 0x021c = 0x1011.
- **Vertex data.** Mesa nvc0 never uses inline vertex data. Draw from a VRAM vertex buffer.

# Part A: 3D class 0x9097

Copyright (c) 2026 René Rebe <rene@exactco.de>

Every value here comes from reading the Mesa nouveau source (read-only), the official NVIDIA class headers that ship with Mesa, and in two places the Linux nouveau kernel. Anything that cannot be derived from those is marked **UNVERIFIED**.

Citation prefixes (all paths relative to `/home/ai/src/ps3/rsx/mesa/`):

| Prefix | File |
|---|---|
| `S:` | `src/gallium/drivers/nouveau/nvc0/nvc0_screen.c` |
| `X:` | `src/gallium/drivers/nouveau/nvc0/nvc0_3d.xml.h` (Mesa/rnndb names, byte offsets) |
| `V:` | `src/gallium/drivers/nouveau/nvc0/nvc0_state_validate.c` |
| `ST:` | `src/gallium/drivers/nouveau/nvc0/nvc0_state.c` |
| `VB:` | `src/gallium/drivers/nouveau/nvc0/nvc0_vbo.c` |
| `VT:` | `src/gallium/drivers/nouveau/nvc0/nvc0_vbo_translate.c` |
| `SU:` | `src/gallium/drivers/nouveau/nvc0/nvc0_surface.c` |
| `SS:` | `src/gallium/drivers/nouveau/nvc0/nvc0_shader_state.c` |
| `P:` | `src/gallium/drivers/nouveau/nvc0/nvc0_program.c` |
| `MT:` | `src/gallium/drivers/nouveau/nvc0/nvc0_miptree.c` |
| `CTX:` | `src/gallium/drivers/nouveau/nvc0/nvc0_context.c` / `nvc0_context.h` (named explicitly) |
| `W:` | `src/gallium/drivers/nouveau/nvc0/nvc0_winsys.h` |
| `MAC:` | `src/gallium/drivers/nouveau/nvc0/nvc0_macros.h` |
| `MME:` | `src/gallium/drivers/nouveau/nvc0/mme/com9097.mme` |
| `CP:` | `src/gallium/drivers/nouveau/nvc0/nvc0_compute.c` |
| `OBJ:` | `src/gallium/drivers/nouveau/nv_object.xml.h` |
| `GL:` | `src/gallium/drivers/nouveau/nouveau_gldefs.h` |
| `FMT:` | `src/gallium/drivers/nouveau/nv50/nv50_formats.c` (included by nvc0_formats.c with NOUVEAU_DRIVER=0xc0) |
| `DEF:` | `src/gallium/drivers/nouveau/nv50/g80_defs.xml.h` |
| `D3:` | `src/gallium/drivers/nouveau/nv50/nv50_3ddefs.xml.h` |
| `NVMT:` | `src/gallium/drivers/nouveau/nv50/nv50_miptree.c` |
| `RES:` | `src/gallium/drivers/nouveau/nvc0/nvc0_resource.h` |
| `C:` | `src/nouveau/headers/nvidia/classes/cl9097.h` (official NVIDIA Fermi 3D class header) |
| `H:` | `src/nouveau/headers/nvidia/classes/cl906f.h` (official GPFIFO/host class) |
| `LNX:` | `/home/ai/src/linux/drivers/gpu/drm/nouveau/` (kernel) |

Push-buffer header encoding (W:66-88): `SQ`(incrementing)=`0x20000000|(n<<16)|(subc<<13)|(mthd>>2)`, `NI`(non-incrementing)=`0x60000000|…`, `IL`(immediate, 13-bit data)=`0x80000000|(data<<16)|…`, `1I`(increment once)=`0xa0000000|…`. Mesa puts 3D on subchannel 0 (W:41), compute on 1 (W:45), M2MF on 2, 2D on 3 (W:54). `NVC0_3D_SERIALIZE` is `NV50_GRAPH_SERIALIZE`=0x0110 (W:62, OBJ:284); the official name is `WAIT_FOR_IDLE` (C:52).

Where Mesa's rnndb name differs from the official name, both are given as `MESA_NAME / OFFICIAL_NAME`.

---

## 1. One-time init (nvc0_screen_create, GF100 / oclass 0x9097)

### 1.1 Ordered method list on the 3D object (subchannel 0)

The class check `oclass >= NVC1_3D_CLASS` fails for 0x9097, so `CACHE_SPLIT` (S:1018-1021) is **not** sent on GF100. All `drm->version >= 0x01000101` conditions are taken as true, as on any current kernel.

| # | Method (offset) | Value | Cite | Meaning |
|---|---|---|---|---|
| 1 | SUBCHAN_OBJECT 0x0000 | 0x9097 | S:969-970, H:69 | bind class to subc 0 |
| 2 | COND_MODE 0x1558 / SET_RENDER_ENABLE_C | 1 (ALWAYS) | S:972-973, X:1211-1213 | render unconditionally |
| 3 | WATCHDOG_TIMER 0x0de4 / SET_SM_TIMEOUT_INTERVAL | 0x17 | S:975-979, C:881 | shader timeout (~1 s @100 MHz) |
| 4 | ZETA_COMP_ENABLE 0x19cc / SET_Z_COMPRESSION | 1 | S:981-982, C:3067 | Z compression on (needs comptags, see 2.4) |
| 5 | RT_COMP_ENABLE(0..7) 0x19e0+4i / SET_COLOR_COMPRESSION(i) | 1 ×8 | S:983-985, C:3097 | color compression on |
| 6 | RT_CONTROL 0x121c / SET_CT_SELECT | 1 | S:987-988, C:1524 | 1 RT, map 0 |
| 7 | CSAA_ENABLE 0x15b4 | 0 | S:990-991 | |
| 8 | MULTISAMPLE_ENABLE 0x1534 / SET_ANTI_ALIAS_ENABLE | 0 | S:992-993 | |
| 9 | MULTISAMPLE_MODE 0x15d0 / SET_ANTI_ALIAS | 0 (MS1) | S:994-995, X:1294 | |
| 10 | MULTISAMPLE_CTRL 0x153c | 0 | S:996-997 | no alpha-to-coverage/one |
| 11 | LINE_WIDTH_SEPARATE 0x020c / SET_ALIASED_LINE_WIDTH_ENABLE | 1 | S:998-999, C:139 | |
| 12 | PRIM_RESTART_WITH_DRAW_ARRAYS 0x0de8 | 1 | S:1000-1001 | |
| 13 | BLEND_SEPARATE_ALPHA 0x133c | 1 | S:1002-1003 | separate alpha blend |
| 14 | BLEND_ENABLE_COMMON 0x135c / SET_SINGLE_ROP_CONTROL | 0 | S:1004-1005, C:1955 | Mesa's name and the official name disagree |
| 15 | SHADE_MODEL 0x12d4 | 0x1d01 SMOOTH | S:1006-1007, X:925 | |
| 16 | TEX_MISC 0x1664 / SET_CUBEMAP_INTER_FACE_FILTERING | 0 | S:1008-1009, C:2601 | |
| 17 | CALL_LIMIT_LOG 0x0d64 / SET_API_VISIBLE_CALL_LIMIT | 8 | S:1014-1015 | call depth 128 |
| 18 | ZCULL_STATCTRS_ENABLE 0x151c / SET_ZCULL_STATS | 1 | S:1016-1017 | |
| 19 | 0x10cc / SET_REDUCE_COLOR_THRESHOLDS_UNORM8 | 0xff | S:515-516, C:1118 | nvc0_magic_3d_init starts |
| 20 | 0x10e0,0x10e4 / ..._UNORM10 | 0xff, 0xff | S:517-519, C:1122 | |
| 21 | 0x10ec,0x10f0 / ..._FP16 | 0xff, 0xff | S:520-522, C:1134 | |
| 22 | 0x074c / SET_ALPHA_FRACTION | 0x3f | S:523-526, C:456 | (< GV100) |
| 23 | 0x16a8 / CHECK_SPH_VERSION | 0x00030003 | S:528-529, C:2663 | |
| 24 | 0x1794 / CHECK_AAM_VERSION | 0x00020002 | S:530-531, C:2682 | |
| 25 | 0x12ac / SET_SHADER_SCHEDULING | 0 | S:533-536, C:1593 | (< GM107) oldest-thread-first |
| 26 | 0x0218 / SET_L2_CACHE_CONTROL_FOR_ROP_PREFETCH_READ_REQUESTS | 0x10 | S:537-538, C:156 | |
| 27 | 0x10fc / ..._NONINTERLOCKED_READ_REQUESTS | 0x10 | S:539-540, C:1167 | |
| 28 | 0x1290 / ..._INTERLOCKED_READ_REQUESTS | 0x10 | S:541-542, C:1584 | |
| 29 | 0x12d8,0x12dc / ..._NONINTERLOCKED/INTERLOCKED_WRITE_REQUESTS | 0x10, 0x10 | S:543-545, C:1634-1640 | |
| 30 | 0x1140 / SET_BLEND_PER_FORMAT_ENABLE | 0x10 | S:546-547, C:1383 | |
| 31 | 0x1610 / SET_ATTRIBUTE_DEFAULT | 0x0e | S:548-549, C:2488 | defaults: generic=0001 etc. |
| 32 | VERTEX_ID_GEN_MODE 0x164c / SET_DA_OUTPUT | 0x1000 | S:551-552, X:1400, C:2586 | VertexID includes array start |
| 33 | 0x030c / SET_RENDER_ENABLE_CONTROL | 0 | S:553-554, C:273 | |
| 34 | 0x0300 / SET_PS_OUTPUT_SAMPLE_MASK_USAGE | 3 | S:555-556, C:258 | |
| 35 | 0x02d0 / SET_PRIM_CIRCULAR_BUFFER_THROTTLE | 0x3fffff | S:558-561, C:230 | |
| 36 | 0x0fdc / SET_BLEND_OPT_CONTROL | 1 | S:562-563, C:983 | |
| 37 | 0x19c0 / SET_BLEND_FLOAT_OPTION | 1 | S:564-565, C:3038 | |
| 38 | 0x075c / SET_MAX_TI_WARPS_PER_BATCH | 3 | S:567-569, C:465 | (< GM107; 0x07fc is NVE4+ only) |
| 39 | CODE_ADDRESS_HIGH/LOW 0x1608/0x160c / SET_PROGRAM_REGION_A/B | text BO VA hi/lo | S:719-721 (via S:1023), C:2482 | shader code segment, see 1.2 |
| 40 | CB_SIZE,CB_ADDRESS_HIGH,LOW 0x2380..0x2388 | 256, (uniform+RUNOUT) hi/lo | S:1038-1041 | select runout CB |
| 41 | CB_POS 0x238c (1I header, 5 words) | 0, 0.0f, 0.0f, 0.0f, 0.0f | S:1042-1047 | upload a {0,0,0,0} vec4 |
| 42 | VERTEX_RUNOUT_ADDRESS_HIGH/LOW 0x0f84/0x0f88 / SET_VERTEX_STREAM_SUBSTITUTE_A/B | (uniform+RUNOUT) hi/lo | S:1048-1050, C:929 | out-of-bounds vertex fetch returns this |
| 43 | TEMP_ADDRESS_HIGH,LOW,TEMP_SIZE_HIGH,LOW 0x0790..0x079c / SET_SHADER_LOCAL_MEMORY_A..D | tls VA hi, lo, size>>32, size | S:1070-1074, C:471-480 | local memory (TLS), see 1.3 |
| 44 | WARP_TEMP_ALLOC 0x07a0 / SET_SHADER_LOCAL_MEMORY_E | 0 | S:1075-1076, C:483 | DEFAULT_SIZE_PER_WARP = 0 |
| 45 | LOCAL_BASE 0x077c / SET_SHADER_LOCAL_MEMORY_WINDOW | 0xff000000 | S:1081-1082, C:468 | l[] window at top of 4 GiB |
| 46 | VERTEX_QUARANTINE_ADDRESS_HIGH,LOW,SIZE 0x17bc..0x17c4 / SET_VAB_MEMORY_AREA_A..C | poly_cache VA hi, lo, 3 | S:1084-1094, X:1471-1474 | 1 MiB BO (align 128 KiB), size code 3 = 64K |
| 47 | TIC_ADDRESS_HIGH,LOW,TIC_LIMIT 0x1574..0x157c / SET_TEX_HEADER_POOL_A..C | txc hi, lo, 2047 | S:1101-1104 | TIC pool (txc BO 128 KiB) |
| 48 | TSC_ADDRESS_HIGH,LOW,TSC_LIMIT 0x155c..0x1564 / SET_TEX_SAMPLER_POOL_A.. | (txc+65536) hi, lo, 2047 | S:1114-1117 | TSC pool |
| 49 | SCREEN_Y_CONTROL 0x13ac / SET_WINDOW_ORIGIN | 0 | S:1119-1120, C:2084-2090 | origin UPPER_LEFT, FLIP_Y false |
| 50 | WINDOW_OFFSET_X,Y 0x0df8,0x0dfc | 0, 0 | S:1121-1123 | |
| 51 | ZCULL_REGION 0x1590 / SET_ACTIVE_ZCULL_REGION | 0x3f | S:1124-1125 | "deactivate ZCULL" |
| 52 | CLIP_RECTS_MODE 0x1950 / SET_WINDOW_CLIP_TYPE | 0 (INSIDE_ANY) | S:1127-1128 | |
| 53 | CLIP_RECT_HORIZ(0) 0x0d00, 16 words | 0 ×16 | S:1129-1131 | 8 window rects zeroed |
| 54 | CLIP_RECTS_EN 0x194c / SET_WINDOW_CLIP_ENABLE | 0 | S:1132-1133 | |
| 55 | CLIPID_ENABLE 0x197c / SET_CLIP_ID_TEST | 0 | S:1134-1135 | |
| 56 | CLEAR_FLAGS 0x10f8 / SET_CLEAR_SURFACE_CONTROL | 0 | S:1137-1139, C:1153 | clears ignore stencil mask, scissor and viewport |
| 57 | VIEWPORT_TRANSFORM_EN 0x192c / SET_VIEWPORT_SCALE_OFFSET | 1 | S:1141-1142, C:2885 | |
| 58 | DEPTH_RANGE_NEAR/FAR(i) 0x0c08/0x0c0c+16i, i=0..15 | 0.0f, 1.0f | S:1143-1147 | official SET_VIEWPORT_CLIP_MIN_Z/MAX_Z |
| 59 | VIEW_VOLUME_CLIP_CTRL 0x193c / SET_VIEWPORT_CLIP_CONTROL | 0x2 | S:1148-1149, C:2895-2922 | GEOMETRY_GUARDBAND_Z=SCALE_256, GEOMETRY_CLIP=WZERO_CLIP |
| 60 | SCISSOR_ENABLE,HORIZ,VERT(i) 0x0e00+16i, i=0..15 | 1, 16384<<16, 16384<<16 | S:1150-1159 | scissors always on |
| 61 | MACRO upload (see 1.6) | | S:1160-1178 | |
| 62 | RASTERIZE_ENABLE 0x037c / SET_RASTER_ENABLE | 1 | S:1205-1206 | |
| 63 | RT_SEPARATE_FRAG_DATA 0x0fac / SET_CT_MRT_ENABLE | 1 | S:1207-1208 | |
| 64 | MACRO_GP_SELECT 0x3828 (macro) | 0x40 | S:1209-1210 | GP disabled. Direct form in 1.6 |
| 65 | LAYER 0x15cc / SET_RT_LAYER | 0 | S:1211-1212 | |
| 66 | MACRO_TEP_SELECT 0x3830 (macro) | 0x30 | S:1213-1214 | TEP disabled. Direct form in 1.6 |
| 67 | PATCH_VERTICES 0x0dcc / SET_PATCH | 3 | S:1215-1216 | |
| 68 | SP_SELECT(2) 0x2080 / SET_PIPELINE_SHADER(2) | 0x20 | S:1217-1218, C:3442-3453 | TCP type, disabled |
| 69 | SP_SELECT(0) 0x2000 | 0x00 | S:1219-1220 | VP_A, disabled |
| 70 | POINT_COORD_REPLACE 0x1604 / SET_POINT_SPRITE_SELECT | 0 | S:1223-1224 | |
| 71 | POINT_RASTER_RULES 0x165c / SET_POINT_CENTER_MODE | 0 (OGL) | S:1225-1226 | |
| 72 | EDGEFLAG 0x15e4 / SET_EDGE_FLAG | 1 (IL) | S:1228 | |
| 73 | *(compute object init, subc 1)* | | S:1230, CP:30-118 | not 3D methods; see 1.4 |
| 74 | for stage i=0..4: CB_SIZE,CB_ADDRESS_HIGH,LOW | 0x10000, (uniform+AUX_INFO(i)) hi/lo | S:1238-1239 → S:755-759 | driver aux CB |
| 75 | CB_BIND(i) 0x2410+0x20*i / BIND_GROUP_CONSTANT_BUFFER(i) (IL) | (15<<4)\|1 = 0xf1 | S:761 | bind aux CB to slot c15 |
| 76 | TEX_LIMITS(i) 0x2200+0x10*i | 0x54 | S:1249-1252, X:1802-1812 | SAMPLERS_LOG2=4, TEXTURES_LOG2=5 |
| 77 | CB_POS (1I, 17 words) | 0x0c0, then pairs (0,0)(1,0)(0,1)(1,1)(2,0)(3,0)(2,1)(3,1) | S:1254-1272 | MS sample offsets into aux CB |
| 78 | LINKED_TSC 0x1234 / SET_SAMPLER_BINDING | 0 | S:1274-1275 | independent TIC/TSC indices |
| 79 | PUSH_KICK | | S:1286 | |

The 2D object init (S:920-939) and the notify address on the 2D object (S:937-939: `NVC0_GRAPH_NOTIFY_ADDRESS_HIGH/LOW` 0x0104/0x0108 = fence+16) are outside this document's scope.

### 1.2 Code segment

| Item | Value | Cite |
|---|---|---|
| Text BO size at init | 1<<19 (512 KiB), VRAM, align 1<<17 | S:1023, S:693-694 |
| Heap usable size | size − 0x800 ("2K overallocation … to avoid prefetch bugs") | S:707-711 |
| CODE_ADDRESS_HIGH/LOW | text VA (hi 8 bits / lo 32) | S:719-721 |
| SP_START_ID(i) | byte offset of the program (header first) relative to CODE_ADDRESS | SS:75-77 |
| Fermi alignment | SP_START_ID aligned to 0x40 ("On Fermi, SP_START_ID must be aligned to 0x40") | P:776-782 |
| Program size | code_size + GF100_SHADER_HEADER_SIZE (20*4 = 80 bytes) | P:768-773, `nvc0_program.h:19` |
| After code upload | MEM_BARRIER 0x021c = 0x1011 | P:944-945 (see section 6) |
| Growing the segment | SERIALIZE, allocate a new BO, re-emit CODE_ADDRESS, re-upload every bound shader and re-emit SP_START_ID | P:894-930 |

### 1.3 TLS (local memory) size and MP count

Formula, `nvc0_screen_resize_tls_area(lpos, lneg, cstack)` (S:653-686), called with `(128*16, 0, 0x200)` (S:1066):

```
size  = (lpos + lneg) * 32 + cstack          ; S:658  -> (2048+0)*32 + 0x200 = 0x10200
size *= (chipset >= 0xe0) ? 64 : 48          ; S:665  max warps per MP; GF100 -> 48
size  = align(size, 0x8000)                  ; S:666
size *= mp_count                             ; S:667
size  = align(size, 1 << 17)                 ; S:669
```
The BO is VRAM with alignment 1<<17 (S:671). TEMP_SIZE is the BO size (S:1073-1074). The 32 multiplier is the warp width (lpos is bytes per thread). For GF100 the per-MP size works out to `align(0x10200*48, 0x8000)` = 0x308000. With 15 MPs (GTX 480; the count must be read at runtime) the total is `align(0x308000*15, 0x20000)` = **0x2D80000** (47,710,208 bytes).

The per-thread budget 128*16 = 2048 bytes is fixed at init. Mesa never re-sizes the 3D TLS per shader on GF100: `nvc0_screen_resize_tls_area` has only the init call site in nvc0_screen.c.

**mp_count source:** Mesa reads `NOUVEAU_GETPARAM_GRAPH_UNITS`, with `gpc_count = value & 0xff` and `mp_count = value >> 8` (S:1052-1064), stored as uint16 (`nvc0_screen.h:82-83`). The fallback for old kernels is `(16<<8)|4` for 0xC0 (S:1057-1061). The kernel builds that value in `gf100_gr_units()` as `gpc_nr | tpc_total<<8 | rop_nr<<32` (LNX: nvkm/engine/gr/gf100.c:1160-1170). The registers behind it:

| Quantity | Register | Cite |
|---|---|---|
| gpc_nr | `PGRAPH 0x409604 & 0x1f` | LNX: nvkm/engine/gr/gf100.c:2010 |
| tpc_nr[gpc] | `0x500000 + gpc*0x8000 + 0x2608` (GPC_UNIT(gpc,0x2608)) | LNX: gf100.c:2012, nvkm/engine/gr/gf100.h:43 |
| mp_count | Σ tpc_nr[gpc] (tpc_total) | LNX: gf100.c:2014 |

Fermi compute repeats the same TLS on the compute object (`NVC0_CP(TEMP_ADDRESS_HIGH/…)`, CP:56-66) and sets `MP_LIMIT = mp_count` (CP:39-40).

### 1.4 Compute init and aliasing

`nvc0_screen_init_compute` (S:612-650) creates class 0x90C0 on subc 1 and calls `nvc0_screen_compute_setup` (CP:30-118). That function emits methods **only on the compute object**: MP_LIMIT, CALL_LIMIT_LOG=0xf, 0x02a0=0x8000, GLOBAL_BASE table, TEMP_*, LOCAL_BASE=0xff<<24, CACHE_SPLIT, SHARED_BASE=0xfe<<24, CODE_ADDRESS, TIC/TSC, and the aux CB for slot 5. Mesa comments "Compute and 3D are somehow aliased on Fermi" (S:1232). After 3D constbuf binds it marks all compute CBs dirty (V:582-587). If our driver never creates the compute object, none of this is needed for 3D. That this is safe is **UNVERIFIED**, but no 3D-object method depends on it in Mesa.

**What nv-fermi does** (`compute.cc`): `cp_setup` creates the COMPUTE object at init with that list; `tls_reserve` and
`code_grow` move TEMP and CODE_ADDRESS on both objects. Every dispatch:
- binds c[0] (the storage buffer table of the SM20 contract, `kCpAuxBytes`) and c[b + 1] for IR constant buffer b through
  CB_SIZE/CB_BIND, and its TIC/TSC through BIND_TIC/BIND_TSC with TIC/TSC_FLUSH after new entries;
- launches as `nvc0_launch_grid`; indirect counts are read by the CPU after a fence, as Mesa's macro is not used;
- ends with WAIT_FOR_IDLE (0x0110 on subc 1, cl90c0.h);
- then drops the 3D constant buffer shadows and makes the fixed-function draws rebind theirs (`pipe_leave`), because of
  the aliasing.
kCsInvocations is counted by the CPU, as Mesa does. **UNVERIFIED on hardware:** whether our GR context accepts 0x90C0,
the FLUSH bit meanings (Mesa names only CODE, GLOBAL and CB), and whether WAIT_FOR_IDLE on the COMPUTE object drains
launches before later 3D work. Not done yet: storage images (`max_cs_images` 0).

### 1.5 Constant buffers

| Method | Offset | Format | Cite |
|---|---|---|---|
| CB_SIZE / SET_CONSTANT_BUFFER_SELECTOR_A | 0x2380 | size in bytes (SIZE 16:0, so up to 65536) | X:1826, C:3597-3598 |
| CB_ADDRESS_HIGH / _B | 0x2384 | VA[39:32] (7:0) | X:1828, C:3600 |
| CB_ADDRESS_LOW / _C | 0x2388 | VA[31:0] | X:1830, C:3603 |
| CB_POS / LOAD_CONSTANT_BUFFER_OFFSET | 0x238c | byte offset inside the selected CB (15:0) | X:1832, C:3606 |
| CB_DATA(i) / LOAD_CONSTANT_BUFFER(i) | 0x2390+4i (16 regs) | data words | X:1834, C:3609 |
| CB_BIND(stage) / BIND_GROUP_CONSTANT_BUFFER(j) | 0x2410+0x20*stage | `VALID` bit0, `INDEX` (shader slot c[N]) bits 8:4 → `(N<<4)\|valid` | X:1890-1895, C:3640-3644 |

**Upload sequence** (`nvc0_cb_bo_push`, CTX: nvc0_transfer.c:576-610): `CB_SIZE` (size aligned to 0x100), `CB_ADDRESS_HIGH/LOW` as one 3-word SQ packet, then one or more `1I` packets on CB_POS: first word = byte offset, following words land in CB_DATA (≤2046 words per packet). CB_POS auto-advances (Mesa updates `offset += nr*4` per packet, nvc0_transfer.c:607-608).

**Bind** (`nvc0_screen_bind_cb_3d`, S:733-762): CB_SIZE+ADDRESS, then IL `CB_BIND(stage) = (index<<4) | (size>=0)`. An unbind is `CB_BIND = index<<4` with valid=0 (V:569-571 with size −1). Stages 0..4 = VP, TCP, TEP, GP, FP (the gallium shader index). `SP_TYPE(i)` 0x2010 / SET_PIPELINE_BINDING (group) is never written by Mesa (grep: no use in nvc0/*.c), so Mesa relies on the hardware reset default stage i → bind group i. That default is **UNVERIFIED**.

User constants: c0 for stage s lives at `uniform_bo + (s<<16)`, bound with size 65536 (V:546-552, CTX: nvc0_context.h:113).

### 1.6 Uniform BO layout (`uniform_bo`, 13 × 64 KiB, S:1026-1028; CTX: nvc0_context.h:112-158)

| Region | Offset in uniform_bo | Use |
|---|---|---|
| NVC0_CB_USR_INFO(s) | s<<16, s=0..5 | user c0 per stage |
| NVC0_CB_AUX_INFO(s) | 0x60000 + (s<<16) | driver aux CB, bound at c15 |
| NVC0_CB_AUX_RUNOUT_INFO | 0x60000 + 6*0x10000 = 0xC0000 | 16 bytes {0,0,0,0} for VERTEX_RUNOUT |

Offsets inside each aux CB (c15):

| Name | Offset | Size | Stage |
|---|---|---|---|
| AUX_UNK_INFO | 0x000 | 8*4 | (nve4+ writes 0..7, S:1243-1248) |
| AUX_TEX_INFO(i) | 0x020+4i | 40*4 | texture handles (nve4+) |
| AUX_MS_INFO | 0x0c0 | 8*2*4 | MS sample int offsets (S:1255-1272) |
| AUX_GRID_INFO(i) | 0x100+4i | 8*4 | CP only |
| AUX_FB_TEX_INFO | 0x100 | 4 | FP |
| AUX_UCP_INFO | 0x120 | 8*16 | user clip planes (V:426-432) |
| AUX_UBO_INFO(i) | 0x120+16i | | CP only |
| AUX_SAMPLE_INFO | 0x1a0 | 256 | FP sample positions (V:117-129) |
| AUX_DRAW_INFO | 0x1a0 | 3*4 | VP: index_bias, start_instance, drawid (VB:945-951) |
| AUX_BUF_INFO(i) | 0x2a0+16i | 32*16 | SSBO addr lo, hi, size, 0 (V:590-619) |
| AUX_SU_INFO(i) | 0x4a0+64i | | images |
| AUX_MP_INFO | 0x6a0 | 12 | |
| AUX_BINDLESS_INFO(i) | 0x6b0+64i | | |

For built-in shaders that read only c0 (or no constants), only `USR_INFO`/c0 and the runout vec4 are needed. Binding c15 per stage is Mesa convention; whether hardware needs it is **UNVERIFIED** (only compiler-generated code reads c15).

### 1.7 MME macros: what Mesa uses and the direct-method alternatives

Upload (S:473-491): `MACRO_ID` 0x011c = `(m−0x3800)/8`, `MACRO_POS` 0x0120 = start pos (one SQ packet). Then a `1I` packet on `MACRO_UPLOAD_POS` 0x0114: first word pos, the rest go to `MACRO_UPLOAD_DATA` 0x0118 (OBJ:286-292; official `LOAD_MME_INSTRUCTION_RAM_POINTER/RAM` C:55-59). Calling: writing method `0x3800+8n` starts macro n with arg 1; further params go to `0x3804+8n` (OBJ:323-329). Mesa uses `1I` packets for multi-param macros.

| Mesa macro (method) | Mesa call sites | What the macro writes (decoded from MME source; `maddr X` → method `(X&0xfff)*4`) | Direct alternative (no macro upload) |
|---|---|---|---|
| VERTEX_ARRAY_PER_INSTANCE 0x3800 (MAC:9) | VB:505-507, SU:1399-1402 | params (n, mask): `VERTEX_ARRAY_PER_INSTANCE(i)` 0x1880+4i = bit i of mask, i<n (MME:10-18) | write 0x1880+4i directly (= official SET_VERTEX_STREAM_INSTANCE_A(i), C:2848); VB:481-483 does this directly too |
| VERTEX_ARRAY_SELECT 0x3808 (MAC:11) | VB:269-274, 301-306 (user buffers only) | params (i, limit_hi, limit_lo, start_hi, start_lo): `VERTEX_ARRAY_START_HIGH/LOW(i)` 0x1c04/0x1c08+16i = start; `VERTEX_ARRAY_LIMIT_HIGH/LOW(i)` 0x1f00/0x1f04+8i = limit (MME:62-74) | write those 4 methods directly, as VB:362-374 does for non-user buffers |
| BLEND_ENABLES 0x3810 (MAC:13) | ST:141,146 | `BLEND_ENABLE(i)` 0x1360+4i = bit i of arg, i=0..7 (MME:35-43) | write BLEND_ENABLE(0..7) directly (SU:1054 does BLEND_ENABLE(0) directly) |
| POLYGON_MODE_FRONT 0x3818 (MAC:15) | ST:273-274, SU:1066-1067 | `POLYGON_MODE_FRONT` 0x0dac = arg; `0x02ec` = 0x60 if neither front nor back is LINE (bit0 of mode), 0x200 if either is LINE; 0 if SP_SELECT(3) or SP_SELECT(4) bit0 is set (MME:90-108) | write 0x0dac = 0x1b02 (FILL) and 0x02ec / SET_RASTER_BOUNDING_BOX = 0x60 (C:249-252: MODE bit0=BOUNDING_BOX, PAD 11:4 = 6) |
| POLYGON_MODE_BACK 0x3820 (MAC:20) | ST:275-276, SU:1068-1069 | same, with 0x0db0 (MME:129-147) | 0x0db0 = 0x1b02, 0x02ec = 0x60 |
| GP_SELECT 0x3828 (MAC:25) | S:1209, SS:255,261 | `SP_SELECT(4)` 0x2100 = arg; 0x02ec as above (MME:164-182) | write SP_SELECT(4)=0x40 (type GEOMETRY=4, ENABLE=0; C:3442-3453) then 0x02ec=0x60 |
| TEP_SELECT 0x3830 (MAC:27) | S:1213, SS:235,241 | `SP_SELECT(3)` 0x20c0 = arg; 0x02ec as above (MME:206-224) | write SP_SELECT(3)=0x30 (type TESSELLATION=3, disabled) then 0x02ec=0x60 |
| DRAW_ARRAYS_INDIRECT 0x3838 etc. | VB indirect paths | loops of VERTEX_BEGIN_GL / VERTEX_BUFFER_COUNT / VERTEX_END_GL (MME:298-335) | use the direct draw sequence in 5.3; indirect draws are not needed |
| QUERY_BUFFER_WRITE, CONSERVATIVE_RASTER, SET_PRIV_REG, COMPUTE_COUNTER* | queries, GM200+ | | not needed |

The NVRM numbering of these macros (X:2063-2079) differs from Mesa's (MAC). If no macros are uploaded, our driver must never write 0x3800-0x38ff.

Note on 0x02ec: the macros' header comment says the value comes from `BYTE(n of [0x3410])<<4` and the default scratch is 0x80002006 (MME:146-149), which is where 0x60/0x200 come from. Mesa's own macros use the fixed constants 0x60 and 0x200, so 0x60 is what Mesa actually emits for FILL with TEP/GP disabled.

### 1.8 Barriers and fences

| Method | Offset | Mesa use | Cite |
|---|---|---|---|
| SERIALIZE / WAIT_FOR_IDLE | 0x0110 | IL value 0; full 3D pipe idle | W:62, OBJ:284, C:52 |
| MEM_BARRIER / INVALIDATE_SHADER_CACHES | 0x021c | 0x1011 = INSTRUCTION(bit0)\|DATA(bit4)\|CONSTANT(bit12) | P:944-945, VB:970-974, C:162-175 |
| VERTEX_ARRAY_FLUSH / INVALIDATE_DA_DMA_CACHE | 0x142c | IL 0, before draw when VB contents changed | VB:1019-1023, C:2118 |
| TEX_CACHE_CTL / INVALIDATE_TEXTURE_DATA_CACHE | 0x1338 | 0 = all; `(tic_id<<4)\|1` = one entry | CTX: nvc0_context.c:101, VB:987-988, C:1751-1757 |
| TIC_FLUSH / INVALIDATE_TEXTURE_HEADER_CACHE | 0x1334 | 0 | V:795, C:1745 |
| TSC_FLUSH / INVALIDATE_SAMPLER_CACHE | 0x1330 | 0 | `nvc0_tex.c`:825, C:1739 |

**Fence** (`nvc0_screen_fence_emit`, S:582-602): one SQ packet of 4 words at QUERY_ADDRESS_HIGH:

| Method | Offset | Value | Official field decode (C:3131-3164) |
|---|---|---|---|
| QUERY_ADDRESS_HIGH / SET_REPORT_SEMAPHORE_A | 0x1b00 | fence VA[39:32] | OFFSET_UPPER 7:0 |
| QUERY_ADDRESS_LOW / _B | 0x1b04 | fence VA[31:0] | |
| QUERY_SEQUENCE / _C | 0x1b08 | ++sequence | PAYLOAD |
| QUERY_GET / _D | 0x1b0c | `FENCE\|SHORT\|(0xf<<12)` = **0x1000f010** | OPERATION=RELEASE(0), RELEASE(bit4)=AFTER_ALL_PRECEEDING_WRITES_COMPLETE, PIPELINE_LOCATION(15:12)=ALL, STRUCTURE_SIZE(bit28)=ONE_WORD, FLUSH_DISABLE=0 |

The CPU polls `fence.map[0]` (S:605-609). The fence BO is GART, coherent (S:850-858). Mesa writes no other fence, notifier or semaphore on the 3D object. The same 0x1000f010 serves `PIPE_QUERY_GPU_FINISHED` (`nvc0_query_hw.c`:276-277). A host-side alternative exists, `NV906F_SEMAPHOREA..D` 0x10..0x1c (H:75-98: OPERATION RELEASE=2, RELEASE_SIZE 4BYTE bit24), but Mesa does not use it on nvc0.

---

## 2. Render target and zeta

### 2.1 LINEAR (pitch) color RT, as `nvc0_validate_fb` fills it when the BO memtype is 0 (V:174-209)

One SQ packet of 9 words at `RT_ADDRESS_HIGH(i)` 0x0800+0x40*i (official SET_COLOR_TARGET_*, C:533-652):

| Word | Method (offset for RT0) | Linear value | Cite |
|---|---|---|---|
| 0 | RT_ADDRESS_HIGH 0x0800 | VA[39:32] (OFFSET_UPPER 7:0) | V:175, C:533 |
| 1 | RT_ADDRESS_LOW 0x0804 | VA[31:0] | V:176 |
| 2 | RT_HORIZ 0x0808 (WIDTH) | **pitch in bytes** (`level[0].pitch`); 262144 for PIPE_BUFFER | V:193-197 |
| 3 | RT_VERT 0x080c (HEIGHT) | height in rows; 1 for buffer | V:195,198 |
| 4 | RT_FORMAT 0x0810 | see table | V:200 |
| 5 | RT_TILE_MODE 0x0814 (MEMORY) | **0x1000** = LINEAR / MEMORY_LAYOUT_PITCH (bit12) | V:201, X:421, C:631-633 |
| 6 | RT_ARRAY_MODE 0x0818 (THIRD_DIMENSION) | 1 | V:202 |
| 7 | RT_LAYER_STRIDE 0x081c (ARRAY_PITCH) | 0 | V:203 |
| 8 | RT_BASE_LAYER 0x0820 (LAYER) | 0 | V:204 |

For tiled RTs (V:180-189), RT_HORIZ is the width in **pixels**, TILE_MODE = `(layout_3d<<16) | tile_mode`, ARRAY_MODE = first_layer+depth, LAYER_STRIDE = `layer_stride>>2`.

Linear pitch alignment in Mesa is 128 bytes by default and 256 for scanout (MT:517-523). Allocation height is rounded up to a power of two and at least 8, "Account for very generous prefetch" (NVMT:247-251).

RT_FORMAT values (`nvc0_format_table[].rt`, FMT:86-87 with the C4/F3 macros; DEF: values; official C:545-613):

| Pipe format | Mesa enum | Value | Official name |
|---|---|---|---|
| B8G8R8A8_UNORM (memory B,G,R,A = 0xAARRGGBB LE word) | G80_SURFACE_FORMAT_BGRA8_UNORM | **0xcf** | A8R8G8B8 (FMT:126, DEF:114, C:571) |
| B8G8R8X8_UNORM | BGRX8_UNORM | **0xe6** | X8R8G8B8 (FMT:127, DEF:133, C:591) |
| B5G6R5_UNORM | B5G6R5_UNORM | **0xe8** | R5G6B5 (FMT:148, DEF:135, C:593) |
| R8G8B8A8_UNORM | RGBA8_UNORM | 0xd5 | A8B8G8R8 (FMT:130, DEF:118) |

Other RT-related methods in validate_fb:

| Method | Value | Cite |
|---|---|---|
| SCREEN_SCISSOR_HORIZ 0x0ff4 / SET_SURFACE_CLIP_HORIZONTAL | `fb_width<<16` (X=0) | V:156-157, X:701-705, C:1023-1026 |
| SCREEN_SCISSOR_VERT 0x0ff8 | `fb_height<<16` | V:158 |
| RT_CONTROL 0x121c / SET_CT_SELECT | `(076543210<<4)\|nr_cbufs`; for 1 RT = **0x0FAC6881** (COUNT 3:0, MAPi 3-bit fields from bit 4) | V:265-266, X:869-887, C:1524-1533 |
| MULTISAMPLE_MODE 0x15d0 | 0 (MS1) | V:267 |
| ZETA_ENABLE 0x1538 / SET_ZT_SELECT | **0 whenever any color buffer is linear** | V:220, V:249-251 |
| SERIALIZE | only if the RT was being read by the GPU | V:269-270 |
| null RT (unused slot) | 9 words: 0, 0, 64, 0, 0 (format 0 = DISABLED), 0, layers, 0, 0 | V:8-21 |

Clearing a linear RT (`nvc0_clear_render_target`, SU:288-370): CLEAR_COLOR(0..3) 0x0d80 floats, SCREEN_SCISSOR to the rect, RT_CONTROL=1, the 9-word RT packet, ZETA_ENABLE=0, MULTISAMPLE_MODE=0, then `CLEAR_BUFFERS` 0x19d0 = `0x3c | (layer<<10)` (R\|G\|B\|A, X:1646-1656).

### 2.2 Zeta (`nvc0_validate_fb`, V:220-247), block-linear only

| Method | Offset | Value | Cite |
|---|---|---|---|
| ZETA_ADDRESS_HIGH / SET_ZT_A | 0x0fe0 | VA[39:32] | V:225-226, C:988 |
| ZETA_ADDRESS_LOW / SET_ZT_B | 0x0fe4 | VA[31:0] | V:227 |
| ZETA_FORMAT / SET_ZT_FORMAT | 0x0fe8 | see table | V:228, C:994-1006 |
| ZETA_TILE_MODE / SET_ZT_BLOCK_SIZE | 0x0fec | `level.tile_mode` (WIDTH 3:0, HEIGHT 7:4, DEPTH 11:8, in log2 GOBs) | V:229, C:1007-1019 |
| ZETA_LAYER_STRIDE / SET_ZT_ARRAY_PITCH | 0x0ff0 | `layer_stride>>2` (0 for a single layer) | V:230, C:1020 |
| ZETA_ENABLE / SET_ZT_SELECT | 0x1538 | 1 | V:231-232, C:2243 |
| ZETA_HORIZ / SET_ZT_SIZE_A | 0x1228 | width in pixels | V:233-234, C:1551 |
| ZETA_VERT / SET_ZT_SIZE_B | 0x122c | height | V:235, C:1554 |
| ZETA_ARRAY_MODE / SET_ZT_SIZE_C | 0x1230 | `(is_2D<<16) \| (first_layer+depth)` → plain 2D: **0x00010001** (bit16 = ARRAY_SIZE_IS_ONE) | V:223,236-237, C:1557-1561 |
| ZETA_BASE_LAYER | 0x179c | first_layer (0) | V:238-239 |

ZETA_FORMAT values (FMT:135-140 via ZX/ZS/SZ, DEF:159-163, C:995-1005):

| Pipe format | Mesa enum | Value | Official |
|---|---|---|---|
| Z16_UNORM | Z16_UNORM | **0x13** | Z16 |
| Z24_UNORM_S8_UINT (Z bits 0-23, S bits 24-31) | Z24_S8_UNORM | **0x16** | S8Z24 |
| S8_UINT_Z24_UNORM / X8Z24_UNORM (S/X low byte) | S8_Z24_UNORM | **0x14** | Z24S8 |
| Z24X8_UNORM | Z24_X8_UNORM | 0x15 | X8Z24 |
| Z32_FLOAT | Z32_FLOAT | 0x0a | ZF32 |

**Zeta must be block-linear:**
- The official SET_ZT_BLOCK_SIZE has only WIDTH/HEIGHT/DEPTH fields and no LAYOUT/PITCH bit, unlike SET_COLOR_TARGET_MEMORY bit12 (C:1007-1019 vs C:631-633).
- Mesa refuses linear depth: `is_format_supported` returns false for PIPE_BIND_LINEAR with a depth format (S:74-79), `nv50_miptree_init_layout_linear` returns false for depth/stencil (NVMT:237-238), and the STAGING-linear path excludes depth (MT:465-478).
- **Mesa never binds zeta together with a linear color buffer** (V:220 `fb->zsbuf.texture && !cbuf_is_linear`). Whether the hardware can mix a pitch CT with a block-linear ZT is **UNVERIFIED**. To follow Mesa, render depth-tested passes to a block-linear color RT and copy to the linear scanout (2D engine), or draw without depth into the linear RT.

### 2.3 Block-linear geometry (tile_mode encoding)

| Item | Value | Cite |
|---|---|---|
| GOB | 64 bytes × 8 rows = 512 bytes | RES:18-19 (`NVC0_TILE_SIZE_X = 64<<x`, `_Y = 8<<y`) |
| tile_mode fields | X = bits 3:0, Y = bits 7:4, Z = bits 11:8 (log2 GOBs) | RES:10-12, matches C:1007-1019 |
| Block size | `(64*8) << (x+y+z)` bytes | RES:26 |
| Block height choice (2D) | ny>64 → 0x40 (16 GOBs = 128 rows); >32 → 0x30; >16 → 0x20; >8 → 0x10; else 0x00 | NVMT:32-46 via MT:35-38 |
| Pitch | `align(width*bytes_per_px, 64 << X)` = align(…, 64) for X=0 | MT:296 |
| Level size | `pitch * align(height, 8 << Y) * align(depth, 1<<Z)` | MT:298 |
| Layer stride | `align(total, NVC0_TILE_SIZE(tile_mode))` | MT:305-308 |
| Supported block heights | 1,2,4,8,16,32 GOBs (Y 0..5) | MT:367-369, C:1011-1016 |
| Example | 1920×1080 Z24S8: ny=1080 → tile_mode 0x40, pitch 7680, rows align(1080,128)=1152 → 8,847,360 bytes | derived from the rows above |

The ordering of blocks within the surface (row-major blocks of pitch/64 GOBs?) and the byte swizzle inside a GOB are **UNVERIFIED**: Mesa never swizzles on the CPU and copies tiled data with M2MF/2D/copy engines. Our driver does not need them if only the GPU touches the depth buffer (clear with CLEAR_BUFFERS Z/S, SU:740-783).

### 2.4 Memory kind (PTE storage type) for depth

`nvc0_choose_tiled_storage_type` (MT:88-183), chipset < 0x160 path:

| Format | Uncompressed kind | Compressed kind (ms=0) | Cite |
|---|---|---|---|
| Z16_UNORM | **0x01** | 0x02 + ms | MT:99-104 |
| X8Z24 / S8X24 / S8_UINT_Z24_UNORM (ZETA 0x14) | **0x46** | 0x51 + ms | MT:105-112 |
| X24S8 / Z24X8 / Z24_UNORM_S8_UINT (ZETA 0x16 / 0x15) | **0x11** | 0x17 + ms | MT:113-120 |
| Z32_FLOAT | 0x7b | 0x86 + ms | MT:121-126 |
| other color formats, no MSAA | **0xfe** (8/16/32 bpp always; 64/128 bpp when uncompressed) | 64 bpp: 0xe6, 128 bpp: 0xf4 (compressed); 32 bpp compressed only with MSAA | MT:133-178 |
| linear / cursor | 0x00 | | MT:192-195 |

Mesa passes `compressed = drm->version >= 0x01000101` (MT:451, MT:501), so on a current kernel it allocates the **compressed** kinds. The kernel falls back to the uncompressed kind if no comptags are available (`kind = kindm[kind]`, LNX: nvkm/subdev/mmu/vmmgf100.c:282-311). Our driver has no comptag allocator, so use the uncompressed kinds 0x01/0x11/0x46 and preferably ZETA_COMP_ENABLE=0 / RT_COMP_ENABLE=0. That compression-enable is harmless with uncompressed kinds is **UNVERIFIED**.

**Where the kind lives:** on Fermi it is a GPU page-table entry field, `PTE |= kind << 36` (LNX: vmmgf100.c:314-319: bit0 valid, bit1 priv, bit2 ro, bit32 vol, bits 33+ aperture, bits 36+ kind, comptag at 44). All 3D surface addresses are GPU virtual addresses, so a page table is used in every case. No 3D method carries the kind; Mesa only ties "tiled layout" to "memtype != 0" (V:180, SU:325). Whether block-linear ZT/CT render correctly through a PTE with kind 0x00 (pitch) or 0xfe is **UNVERIFIED**. Follow Mesa: map Z24S8 with 0x11 (or 0x46 to match ZETA 0x14), Z16 with 0x01, and block-linear color with 0xfe.

---

## 3. Viewport, scissor, depth range, window offset, clip

### 3.1 `nvc0_validate_viewport` (V:340-395), per viewport i (Mesa uses only i=0 for a single viewport)

| Method | Offset (i=0) | Value | Cite |
|---|---|---|---|
| VIEWPORT_TRANSLATE_X,Y,Z(i) / SET_VIEWPORT_OFFSET_X/Y/Z | 0x0a0c,0x0a10,0x0a14 (+0x20*i) | float translate[0..2] | V:354-357, C:663-669 |
| VIEWPORT_SCALE_X,Y,Z(i) | 0x0a00,0x0a04,0x0a08 | float scale[0..2] | V:359-362, C:654-660 |
| VIEWPORT_HORIZ(i) / SET_VIEWPORT_CLIP_HORIZONTAL | 0x0c00+0x10*i | `(w<<16)\|x` | V:366-373, X:467-473 |
| VIEWPORT_VERT(i) | 0x0c04 | `(h<<16)\|y` | V:371-373 |
| DEPTH_RANGE_NEAR/FAR(i) | 0x0c08/0x0c0c | float zmin, zmax (`util_viewport_zmin_zmax`) | V:382-386 |

`x = round(max(0, tx−|sx|))`, `w = round(tx+|sx|) − x`, and likewise for y/h (V:366-369). Gallium viewport conventions: `scale = (W/2, H/2, (f−n)/2)` and `translate = (W/2, H/2, (f+n)/2)` for GL's lower-left origin is handled by the state tracker. With WINDOW_ORIGIN = UPPER_LEFT, no flip (S:1119), a positive Y scale maps NDC +Y to the bottom row. The Y-direction claim is **UNVERIFIED** in Mesa (the state tracker supplies the sign).

### 3.2 Scissor (`nvc0_validate_scissor`, V:311-338) and screen scissor

| Method | Offset | Value | Cite |
|---|---|---|---|
| SCISSOR_ENABLE(i) | 0x0e00+0x10*i | always 1 (init) | S:1150-1159 |
| SCISSOR_HORIZ(i) | 0x0e04 | scissor on: `(maxx<<16)\|minx`; off: `0xffff0000` | V:328-334, X:631-637 |
| SCISSOR_VERT(i) | 0x0e08 | `(maxy<<16)\|miny`; off: `0xffff0000` | V:330-334 |
| SCREEN_SCISSOR_HORIZ/VERT | 0x0ff4/0x0ff8 | `(w<<16)\|x`, `(h<<16)\|y` = surface clip | V:156-158 |
| WINDOW_OFFSET_X/Y | 0x0df8/0x0dfc | 0 (init only, never changed) | S:1121-1123 |

Note the different encodings: SCISSOR is (max<<16)|min, VIEWPORT_HORIZ and SCREEN_SCISSOR are (size<<16)|origin.

### 3.3 Window rectangles (`nvc0_validate_window_rects`, V:398-419)

`CLIP_RECTS_EN` 0x194c = enable (IL). When enabled: `CLIP_RECTS_MODE` 0x1950 = `!inclusive` (0 = INSIDE_ANY, 1 = OUTSIDE_ALL), then 16 words at `CLIP_RECT_HORIZ(0)` 0x0d00: per rect `(maxx<<16)|minx`, `(maxy<<16)|miny`. Disabled by default (S:1132).

### 3.4 Clip control and Y-origin

| Method | Value used | Meaning (official decode) | Cite |
|---|---|---|---|
| VIEW_VOLUME_CLIP_CTRL 0x193c | 0x2 (depth_clip_near on) | GUARDBAND_Z=SCALE_256 (2:1=1), GEOMETRY_CLIP=WZERO_CLIP (13:11=0): no XY frustum clip, Mesa relies on scissors | ST:313-321, S:1148, C:2895-2922 |
| | 0x2\|0x8\|0x10\|0x2000 (depth clamp) | + PIXEL_MIN_Z/MAX_Z=CLAMP, GEOMETRY_CLIP=4 WZERO_CLIP_NO_Z_CULL | ST:315-319 |
| DEPTH_CLIP_NEGATIVE_Z 0x0d7c / SET_VIEWPORT_Z_CLIP | clip_halfz (0 for GL [−1,1]) | | ST:323 |
| SCREEN_Y_CONTROL 0x13ac / SET_WINDOW_ORIGIN | 0 | MODE bit0: 0=UPPER_LEFT, 1=LOWER_LEFT; FLIP_Y bit4 | S:1119, X:1099-1101, C:2084-2090 |
| ZCULL | ZCULL_REGION=0x3f (inactive), ZCULL_TEST_MASK=fp flags | | S:1124, SS:192-193 |

Mesa never writes SCREEN_Y_CONTROL after init: it stays 0 (upper-left origin, no flip).

### 3.5 VIEWPORT_TRANSFORM_EN = 0: Mesa's blit path (`nvc0_blit_3d`, SU:1235-1464)

Exact state the 3D blit emits, in order (after `nvc0_blitctx_prepare_state`, SU:1042-1082, and a full validate SU:1266):

| Step | Method | Value | Cite |
|---|---|---|---|
| 1 | COLOR_MASK(0) | blit color mask | SU:1052-1053 |
| 2 | BLEND_ENABLE(0), LOGIC_OP_ENABLE | 0, 0 | SU:1054-1055 |
| 3 | FRAG_COLOR_CLAMP_EN, MULTISAMPLE_ENABLE | 0, 0 | SU:1058-1059 |
| 4 | MSAA_MASK(0..3) 0x0fbc | 0xffff ×4 | SU:1060-1064 |
| 5 | MACRO_POLYGON_MODE_FRONT/BACK | 0x1b02 FILL | SU:1065-1068 |
| 6 | POLYGON_SMOOTH_ENABLE, POLYGON_OFFSET_FILL_ENABLE, POLYGON_STIPPLE_ENABLE, CULL_FACE_ENABLE | 0 each | SU:1069-1072 |
| 7 | DEPTH_TEST_ENABLE, DEPTH_BOUNDS_EN, STENCIL_ENABLE, ALPHA_TEST_ENABLE | 0 each | SU:1075-1078 |
| 8 | TFB_ENABLE | 0 | SU:1081 |
| 9 | VIEWPORT_TRANSFORM_EN 0x192c | **0** | SU:1317 |
| 10 | VIEW_VOLUME_CLIP_CTRL | 0x2 \| DEPTH_RANGE_0_1 (=0x3) | SU:1318-1319 |
| 11 | VIEWPORT_HORIZ(0), VERT(0) | `fb_w<<16`, `fb_h<<16` (x=y=0) | SU:1320-1322 |
| 12 | SCISSOR_HORIZ/VERT(0) | dst rect `(max<<16)\|min` | SU:1352-1354 |
| 13 | VERTEX_ARRAY_FETCH(0)…START(0)…DIVISOR | `0x1000\|20`, VA hi, VA lo, 0 | SU:1371-1375 |
| 14 | VERTEX_ARRAY_LIMIT_HIGH/LOW(0) | VA+len−1 | SU:1376-1381 |
| 15 | VERTEX_ATTRIB_FORMAT(0..n−1) | a0: FLOAT\|32_32\|off 0 = 0x38800000; a1: FLOAT\|32_32_32\|off 8 = 0x38400400; rest: FLOAT\|32\|CONST = 0x3a400040 | SU:1386-1396 |
| 16 | VERTEX_ARRAY_FETCH(i≥1) | 0 | SU:1397-1398 |
| 17 | PRIM_RESTART_ENABLE / VB_ELEMENT_BASE / VERTEX_ID_BASE | 0 if previously set | SU:1405-1414 |
| 18 | vertices (x,y window coords, then s,t,r) | (0,0), (32768,0), (0,32768): one oversized triangle, cut by the scissor | SU:1421-1441 |
| 19 | VERTEX_BEGIN_GL=TRIANGLES (IL), VERTEX_BUFFER_FIRST/COUNT, VERTEX_END_GL | 4, 3i, 3, 0 | SU:1443-1447 |
| 20 | VIEWPORT_TRANSFORM_EN restore | 1 | SU:1456 |

Rasterizer for the blit: `half_pixel_center = 1` (SU:1804), so PIXEL_CENTER_INTEGER stays 0. The blit VP copies a **2-component** input to `VARYING_SLOT_POS` (SU:856-895). The FP reads its texcoord with **INTERP_MODE_NOPERSPECTIVE** (`nv50/nv50_surface.c`:883).

Answer to "what does the VP position mean with VIEWPORT_TRANSFORM_EN=0":
- Official name SET_VIEWPORT_SCALE_OFFSET_ENABLE (C:2885-2888): with 0 the viewport scale/offset is not applied. Mesa therefore feeds **window (pixel) coordinates directly** as position x,y (SU:1421-1441), with viewport clip rect = full FB and scissor = destination.
- Whether the perspective divide by w still happens, and what an unwritten z/w defaults to, is **UNVERIFIED**. Mesa sidesteps it: it writes only x,y and uses non-perspective interpolation. A safe choice is to write w = 1.0 and z in [0,1] from our VP, or keep VIEWPORT_TRANSFORM_EN=1 with scale=(W/2, H/2, 0.5) and translate=(W/2, H/2, 0.5) applied to NDC (that is the GL path).
- With DEPTH_RANGE_0_1 set (bit0 of 0x193c, MIN_Z_ZERO_MAX_Z_ONE), z is clipped to [0,1] (C:2896-2898).

---

## 4. Blend, depth/stencil, alpha test, rasterizer

### 4.1 Blend (`nvc0_blend_state_create`, ST:90-193)

Non-independent emission sequence (logicop off): `LOGIC_OP_ENABLE` 0x19c4 = 0 (IL); `BLEND_INDEPENDENT` 0x12e4 / SET_BLEND_STATE_PER_TARGET = 0 (IL); `MACRO_BLEND_ENABLES` = 0xff if rt[0].blend_enable else 0 (direct form: BLEND_ENABLE(0..7) 0x1360+4i). If blending, one 5-word SQ packet at 0x1340 plus 1 word at 0x1358; then `COLOR_MASK_COMMON` 0x0f90 = 1 (IL), `COLOR_MASK(0)` 0x1a00, `MULTISAMPLE_CTRL` 0x153c = 0 (ST:143-189).

| Method | Offset | Cite |
|---|---|---|
| BLEND_EQUATION_RGB / SET_BLEND_COLOR_OP | 0x1340 | ST:161-162, C:1764 |
| BLEND_FUNC_SRC_RGB / _COLOR_SOURCE_COEFF | 0x1344 | ST:163 |
| BLEND_FUNC_DST_RGB / _COLOR_DEST_COEFF | 0x1348 | ST:164 |
| BLEND_EQUATION_ALPHA / _ALPHA_OP | 0x134c | ST:165 |
| BLEND_FUNC_SRC_ALPHA / _ALPHA_SOURCE_COEFF | 0x1350 | ST:166 |
| (0x1354 SET_GLOBAL_COLOR_KEY, skipped) | | C:1911 |
| BLEND_FUNC_DST_ALPHA / _ALPHA_DEST_COEFF | 0x1358 (separate packet) | ST:167-168 |
| BLEND_ENABLE(i) / SET_BLEND(i) | 0x1360+4i | MME:35-43, C:1960 |
| IBLEND_*(i) (independent) | 0x1e04+0x20*i ×6 | ST:150-156 |

Encodings: nvc0 uses `nvc0_blend_fac()` → `NV50_BLEND_FACTOR_*` = `0x4000 | GL enum` (ST:61-87, D3:73-91), which is the official OGL_ coefficient set (C:1777-1800). It does **not** use `nvgl_blend_func()` (GL:4-41 returns the bare GL value without 0x4000; that helper is not used by nvc0_state.c). The official D3D_ encodings (D3D_ZERO=1 … C:1801-1817) are not used by Mesa. Equations use `nvgl_blend_eqn` = GL enums 0x8006 ADD, 0x8007 MIN, 0x8008 MAX, 0x800a SUB, 0x800b REVSUB (GL:43-60, C:1766-1770).

| Factor | Value | | Factor | Value |
|---|---|---|---|---|
| ZERO | 0x4000 | | DST_ALPHA | 0x4304 |
| ONE | 0x4001 | | ONE_MINUS_DST_ALPHA | 0x4305 |
| SRC_COLOR | 0x4300 | | DST_COLOR | 0x4306 |
| ONE_MINUS_SRC_COLOR | 0x4301 | | ONE_MINUS_DST_COLOR | 0x4307 |
| SRC_ALPHA | 0x4302 | | SRC_ALPHA_SATURATE | 0x4308 |
| ONE_MINUS_SRC_ALPHA | 0x4303 | | CONSTANT_COLOR | 0xc001 |

Per-mode values (EQ = 0x8006 for RGB and alpha; the same factors for alpha when the mode does not separate them; BLEND_SEPARATE_ALPHA=1 from init):

| Mode | 0x1344 SRC_RGB | 0x1348 DST_RGB | 0x1350 SRC_A | 0x1358 DST_A | BLEND_ENABLE(0) |
|---|---|---|---|---|---|
| SRC_ALPHA / ONE_MINUS_SRC_ALPHA | 0x4302 | 0x4303 | 0x4302 | 0x4303 | 1 |
| ONE / ONE (additive) | 0x4001 | 0x4001 | 0x4001 | 0x4001 | 1 |
| DST_COLOR / ZERO (modulate) | 0x4306 | 0x4000 | 0x4306 | 0x4000 | 1 |
| ONE_MINUS_DST_COLOR / ONE_MINUS_SRC_COLOR | 0x4307 | 0x4301 | 0x4307 | 0x4301 | 1 |
| DST_ALPHA / ONE_MINUS_DST_ALPHA | 0x4304 | 0x4305 | 0x4304 | 0x4305 | 1 |
| DST_COLOR / SRC_COLOR (2× modulate) | 0x4306 | 0x4300 | 0x4306 | 0x4300 | 1 |
| opaque | (not written) | | | | 0 |

For the alpha channel GL maps a SRC_COLOR/DST_COLOR factor to the corresponding alpha. Using the color enums for alpha follows gallium (the state tracker passes the same factor). Whether the hardware treats a *_COLOR factor in the alpha slot as the alpha component is **UNVERIFIED**. When in doubt, use the *_ALPHA variants for 0x1350/0x1358.

COLOR_MASK(i) 0x1a00+4i / SET_CT_WRITE(i): R=0x0001, G=0x0010, B=0x0100, A=0x1000 (ST:41-55, X:1664-1670), so all channels = **0x1111**. COLOR_MASK_COMMON 0x0f90 = 1 applies mask 0 to every RT (ST:171-178).

### 4.2 Depth / stencil (`nvc0_zsa_state_create`, ST:361-421)

| Method | Offset | Value | Cite |
|---|---|---|---|
| DEPTH_TEST_ENABLE / SET_DEPTH_TEST | 0x12cc | 0/1 (IL) | ST:368, C:1616 |
| DEPTH_WRITE_ENABLE / SET_DEPTH_WRITE | 0x12e8 | 0/1 (IL, only if test enabled) | ST:370, C:1657 |
| DEPTH_TEST_FUNC / SET_DEPTH_FUNC | 0x130c | comparison enum | ST:371-372 |
| DEPTH_BOUNDS_EN | 0x19bc | 0 | ST:375 |
| STENCIL_ENABLE + OP_FAIL, OP_ZFAIL, OP_ZPASS, FUNC_FUNC | 0x1380, 0x1384, 0x1388, 0x138c, 0x1390 (one 5-word packet) | 1, op, op, op, func | ST:383-388 |
| STENCIL_FRONT_FUNC_MASK, STENCIL_FRONT_MASK | 0x1398 (valuemask), 0x139c (writemask) | | ST:389-391 |
| STENCIL_FRONT_FUNC_REF | 0x1394 | ref (IL, in stencil_ref validate) | V:293 |
| STENCIL_ENABLE=0 | 0x1380 | when stencil off | ST:393 |
| STENCIL_TWO_SIDE_ENABLE + BACK_OP_FAIL/ZFAIL/ZPASS/FUNC | 0x1594, 0x1598, 0x159c, 0x15a0, 0x15a4 | 1, … | ST:398-403 |
| STENCIL_BACK_MASK, STENCIL_BACK_FUNC_MASK | 0x0f58 (writemask), 0x0f5c (valuemask), note the reversed order | | ST:404-406 |
| STENCIL_BACK_FUNC_REF | 0x0f54 | ref[1] | V:294 |
| STENCIL_TWO_SIDE_ENABLE=0 | 0x1594 | if only front enabled | ST:408-410 |

Comparison enum (`nvgl_comparison_op`, GL:103-126; X:960-968; official OGL_, C:1683-1693): NEVER 0x200, LESS 0x201, EQUAL 0x202, LEQUAL 0x203, GREATER 0x204, NOTEQUAL 0x205, GEQUAL 0x206, ALWAYS 0x207.
Stencil op enum (`nvgl_stencil_op`, GL:143-166; X:1041-1049): ZERO 0x0000, INVERT 0x150a, KEEP 0x1e00, REPLACE 0x1e01, INCR 0x1e02, DECR 0x1e03, INCR_WRAP 0x8507, DECR_WRAP 0x8508.

### 4.3 Alpha test: fixed function exists on 0x9097

| Method | Offset | Value | Cite |
|---|---|---|---|
| ALPHA_TEST_ENABLE / SET_ALPHA_TEST | 0x12ec | ENABLE bit0 | ST:412, X:937, C:1662-1665 |
| ALPHA_TEST_REF / SET_ALPHA_REF | 0x1310 | **IEEE float** (`fui(alpha_ref_value)`) | ST:414-415, X:970, C:1702 |
| ALPHA_TEST_FUNC / SET_ALPHA_FUNC | 0x1314 | comparison enum 0x200..0x207 | ST:416, X:972-980 |

REF and FUNC are emitted as one 2-word SQ packet at 0x1310. Constraint: "alpha test is disabled if there are no color RTs", so Mesa binds a null RT and RT_CONTROL count 1 when alpha test is on with zs-only (V:698-712).

### 4.4 Rasterizer (`nvc0_rasterizer_state_create`, ST:212-343), values for a plain filled-triangle setup

| Method | Offset | Value | Cite |
|---|---|---|---|
| PROVOKING_VERTEX_LAST / SET_PROVOKING_VERTEX | 0x1684 | `!flatshade_first` → 1 (GL last) | ST:228 |
| VERTEX_TWO_SIDE_ENABLE | 0x1688 | 0 | ST:229 |
| VERT_COLOR_CLAMP_EN | 0x2600 | 0 | ST:231 |
| FRAG_COLOR_CLAMP_EN / SET_PS_SATURATE | 0x13a8 | 0 (0x11111111 if clamping) | ST:232-233 |
| MULTISAMPLE_ENABLE | 0x1534 | 0 | ST:235 |
| LINE_SMOOTH_ENABLE | 0x1570 | 0 | ST:237 |
| LINE_WIDTH_ALIASED / SET_ALIASED_LINE_WIDTH_FLOAT | 0x13b4 | float 1.0 | ST:241-242 |
| LINE_STIPPLE_ENABLE | 0x166c | 0 | ST:244 |
| VP_POINT_SIZE | 0x1910 | 0 | ST:252 |
| POINT_SIZE | 0x1518 | float point_size | ST:253-255 |
| POINT_COORD_REPLACE | 0x1604 | `(sprite_enable<<3) \| origin` | ST:258-263 |
| POINT_SPRITE_ENABLE, POINT_SMOOTH_ENABLE | 0x1520, 0x1658 | 0, 0 | ST:264-265 |
| MACRO_POLYGON_MODE_FRONT/BACK | macro | 0x1b02 FILL (direct: 0x0dac/0x0db0 + 0x02ec=0x60, see 1.7) | ST:273-276 |
| POLYGON_SMOOTH_ENABLE | 0x0db4 | 0 | ST:277 |
| CULL_FACE_ENABLE, FRONT_FACE, CULL_FACE | 0x1918, 0x191c, 0x1920 (one 3-word packet) | 0, CCW 0x0901 (CW 0x0900), BACK 0x0405 (FRONT 0x0404, F&B 0x0408) | ST:279-294, X:1508-1517 |
| POLYGON_STIPPLE_ENABLE | 0x168c | 0 | ST:296 |
| POLYGON_OFFSET_POINT/LINE/FILL_ENABLE | 0x0dc0..0x0dc8 | 0, 0, 0 | ST:297-300 |
| VIEW_VOLUME_CLIP_CTRL | 0x193c | 0x2 | ST:313-321 |
| DEPTH_CLIP_NEGATIVE_Z | 0x0d7c | 0 (GL) | ST:323 |
| PIXEL_CENTER_INTEGER / SET_VIEWPORT_PIXEL | 0x1924 | `!half_pixel_center` → **0** = pixel centers at half integers (GL) | ST:325, C:2880-2883 |
| SHADE_MODEL (in fragprog validate) | 0x12d4 | 0x1d01 smooth / 0x1d00 flat | SS:158-163 |

---

## 5. Vertex input and draws

### 5.1 VERTEX_ATTRIB_FORMAT(i) 0x1160+4i / SET_VERTEX_ATTRIBUTE_A(i)

| Field | Bits | Values | Cite |
|---|---|---|---|
| BUFFER (stream) | 4:0 | vertex array index | X:831-832, C:1409 |
| CONST (official SOURCE INACTIVE) | 6 (0x40) | 1 = fetch nothing, use the VTX_ATTR_DEFINE value | X:833, C:1410-1412 |
| OFFSET | 20:7 | byte offset within the vertex (14 bits; Mesa only uses this path if src_offset < 1<<14) | X:834-835, VB:150 |
| SIZE | 26:21 | 32_32_32_32 = 0x00200000, 32_32_32 = 0x00400000, 32_32 = 0x00800000, 32 = 0x02400000, 8_8_8_8 = 0x01400000 | X:836-851 |
| TYPE | 29:27 | FLOAT = 0x38000000, UNORM = 0x10000000, SNORM 0x08…, UINT 0x20… | X:852-860 |
| BGRA (official SWAP_R_AND_B) | 31 | 0x80000000 | X:861, C:1416-1418 |

Formats (`nvc0_vertex_format`, FMT:378-386 `VF_A`: `SIZE|TYPE|(bgra<<31)`):

| Pipe format | Value (before buffer/offset) | Cite |
|---|---|---|
| R32G32B32A32_FLOAT | 0x38200000 | FMT:409 |
| R32G32B32_FLOAT | 0x38400000 | FMT:461 |
| R32G32_FLOAT | 0x38800000 | FMT:415 |
| B8G8R8A8_UNORM (BGRA swizzle) | 0x91400000 | FMT:397 |
| R8G8B8A8_UNORM | 0x11400000 | FMT:398 |
| inactive attribute | FLOAT\|SIZE_32\|CONST = 0x3a400040 | VB:163-165 |

Mesa's "shared slots" mode (no instancing, all offsets < 16384) sets BUFFER = vertex_buffer_index and OFFSET = src_offset (VB:150-160). Otherwise BUFFER = element index i and the offset is folded into the array start address (VB:146, VB:357). All `n = max(num_elements, previous)` formats go in one SQ packet at 0x1160; trailing slots get the inactive value and `VERTEX_ARRAY_FETCH(i)=0` (VB:514-529).

Example (one interleaved buffer: float4 position at +0, float4 color at +16, stride 32): attr0 = 0x38200000, attr1 = 0x38200000 | (16<<7) = 0x38200800, FETCH(0) = 0x1000 | 32 = 0x1020.

### 5.2 Vertex arrays (`nvc0_validate_vertex_buffers[_shared]`, VB:318-423)

| Method | Offset | Value | Cite |
|---|---|---|---|
| VERTEX_ARRAY_FETCH(i) / SET_VERTEX_STREAM_A_FORMAT | 0x1c00+0x10*i | `ENABLE(0x1000) \| stride` (stride 11:0); 0 = disabled | VB:404-406, X:1712-1717, C:3209-3213 |
| VERTEX_ARRAY_START_HIGH(i) / LOCATION_A | 0x1c04+0x10*i | VA[39:32] | VB:405 |
| VERTEX_ARRAY_START_LOW(i) / LOCATION_B | 0x1c08+0x10*i | VA[31:0] | VB:406 |
| VERTEX_ARRAY_DIVISOR(i) / FREQUENCY | 0x1c0c+0x10*i | instance divisor (only with instancing) | VB:358-362 |
| VERTEX_ARRAY_LIMIT_HIGH/LOW(i) / SET_VERTEX_STREAM_LIMIT_A_A/B | 0x1f00/0x1f04+8*i | **address of the last valid byte** (`address + width0 − 1`) | VB:408-412, X:1759-1763, C:3430-3434 |
| VERTEX_ARRAY_PER_INSTANCE(i) | 0x1880+4*i | 0 (per-vertex) | VB:481-483 |
| VB_ELEMENT_BASE / SET_GLOBAL_BASE_VERTEX_INDEX | 0x1434 | 0 for non-indexed (also reset by draw_arrays) | VB:580-586, C:2129 |
| VERTEX_ID_BASE | 0x1118 | 0 | VB:585 |
| VB_INSTANCE_BASE / SET_GLOBAL_BASE_INSTANCE_INDEX | 0x1438 | start_instance (0) | VB:1003-1007 |
| PRIM_RESTART_ENABLE / SET_DA_PRIMITIVE_RESTART | 0x1644 | 0 | VB:919 |

### 5.3 Non-indexed draw (`nvc0_draw_arrays`, VB:572-603)

| Step | Method | Value |
|---|---|---|
| (if VB contents changed) | VERTEX_ARRAY_FLUSH 0x142c (IL) | 0 (VB:1019-1023) |
| 1 | VERTEX_BEGIN_GL 0x1618 / BEGIN | `prim` = 4 TRIANGLES (TRIANGLE_STRIP 5, FAN 6; X:1355-1369, C:2511-2526); add INSTANCE_NEXT 0x04000000 (official INSTANCE_ID=SUBSEQUENT, 27:26=1) for instances after the first (VB:600) |
| 2 | VERTEX_BUFFER_FIRST 0x0d74 / SET_VERTEX_ARRAY_START, VERTEX_BUFFER_COUNT 0x0d78 / DRAW_VERTEX_ARRAY (one 2-word SQ packet) | start, count (VB:594-596; C:776-779) |
| 3 | VERTEX_END_GL 0x1614 / END (IL) | 0 (VB:597) |

Pre-draw state Mesa adds in `nvc0_draw_vbo`: MEM_BARRIER 0x1011 if constant buffers changed (VB:965-974), per-texture TEX_CACHE_CTL (VB:976-991), and the AUX_DRAW_INFO upload only if the VP needs draw parameters (VB:941-952).

### 5.4 Immediate / inline alternatives

- **Constant attribute value:** `VTX_ATTR_DEFINE` 0x114c / SET_VAB_DATA_CONTROL followed by 4 data words in the same SQ packet → `VTX_ATTR_DATA(0..3)` 0x1150..0x115c (`SET_VAB_DATA(i)`). Define word = `ATTR(7:0) | COMP<<8 (count, 1..4) | SIZE (0x1000 8, 0x2000 16, 0x4000 32) | TYPE (0x70000 FLOAT, 0x30000 SINT, 0x40000 UINT)`. Mesa writes `VTX_ATTR(a, 4, FLOAT, 32)` = `a | 0x400 | 0x4000 | 0x70000` = **0x74400 | a** (VB:167-205, X:802-824, C:1391-1406). The matching VERTEX_ATTRIB_FORMAT(a) gets the CONST bit and `VERTEX_ARRAY_FETCH(a)=0` (VB:519-524).
- **Inline vertex data (DRAW_INLINE_VERTEX 0x1640 / Mesa VERTEX_DATA):** the method exists (X:1393, C:2575). **nvc0 Mesa never uses it.** Its fallback "push" path (`nvc0_push_vbo`, VT:580-660) translates vertices into a scratch GART buffer and draws them as a vertex array (VT:200-245: VERTEX_ARRAY_FETCH(0) = 0x1000|stride, START, LIMIT; then VERTEX_BEGIN_GL, VERTEX_BUFFER_FIRST/COUNT or VB_ELEMENT_U32 indices, VERTEX_END_GL). Only nv50 uses inline VERTEX_DATA (`nv50/nv50_push.c`:87). The exact inline encoding on 0x9097 (packing per attribute format, use with SET_VAB_*) is therefore **UNVERIFIED**; use a VRAM vertex buffer.
- **Inline indices:** VB_ELEMENT_U32 0x15e8 (NI, one index per word), VB_ELEMENT_U16 0x15f0 (two per word, low first), VB_ELEMENT_U8 0x1304 (four per word) between BEGIN and END (VB:605-690).

### 5.5 Vertex cache flush

`VERTEX_ARRAY_FLUSH` 0x142c / INVALIDATE_DA_DMA_CACHE (C:2118), IL 0. Mesa emits it before a draw when `vbo_dirty` is set: user buffer re-upload (VB:276), coherent/persistent buffers (VB:1011-1016), memory barrier with VERTEX_BUFFER (CTX: nvc0_context.c:156-158), or a stream-output draw (VB:787-788). It is only emitted for classes < GM107, which includes 0x9097. Rule for our driver: after the CPU or another engine writes VB contents in VRAM, emit 0x142c=0 before the next BEGIN.

### 5.6 Shader stage binding (method names only)

| Method | Offset | Cite |
|---|---|---|
| SP_SELECT(i) / SET_PIPELINE_SHADER(i) | 0x2000+0x40*i: ENABLE bit0, TYPE 7:4 (0 VP_A, 1 VP_B, 2 TCP, 3 TEP, 4 GP, 5 FP) | X:1771-1780, C:3442-3453 |
| SP_START_ID(i) / SET_PIPELINE_PROGRAM | 0x2004+0x40*i: offset from CODE_ADDRESS | X:1782, C:3454 |
| SP_GPR_ALLOC(i) / SET_PIPELINE_REGISTER_COUNT | 0x200c+0x40*i: GPR count (7:0) | X:1786, C:3460 |

| Validator | Emission | Cite |
|---|---|---|
| nvc0_vertprog_validate | SP_SELECT(1)=0x11, SP_START_ID(1)=code_base, SP_GPR_ALLOC(1)=num_gprs | SS:86-101 |
| nvc0_fragprog_validate | (SHADE_MODEL if changed); FORCE_EARLY_FRAGMENT_TESTS 0x0210 / SET_API_MANDATED_EARLY_Z = fp.early_z (if changed); POST_DEPTH_COVERAGE 0x0f1c (if changed); SP_SELECT(5)=0x51, SP_START_ID(5), SP_GPR_ALLOC(5); **0x0360,0x0364 = 0x20164010, 0x20** (SET_SUBTILING_PERF_KNOB_A/B, C:397-403); **ZCULL_TEST_MASK 0x196c = fp->flags[0]** (0 normally, 0x11 if the FP writes depth, P:452-455) | SS:106-194 |
| nvc0_tctlprog_validate (no TCS) | SP_SELECT(2)=0x20 and SP_START_ID(2)=tcp_empty (an empty program Mesa uploads) | SS:197-223 |
| nvc0_tevlprog_validate (no TES) | MACRO_TEP_SELECT=0x30 → direct: SP_SELECT(3)=0x30, 0x02ec=0x60 | SS:225-246 |
| nvc0_gmtyprog_validate (no GS) | MACRO_GP_SELECT=0x40 → direct: SP_SELECT(4)=0x40, 0x02ec=0x60 | SS:248-266 |
| nvc0_layer_validate | LAYER 0x15cc = 0 | SS:281-305 |
| nvc0_tfb_validate | TFB_ENABLE 0x0744 = 0 | SS:309-321 |
| nvc0_validate_fp_zsa_rast | RASTERIZE_ENABLE 0x037c = 0 if no depth/stencil test and the FP header has `hdr[18]==0` (no color outputs) | V:677-696 |

Whether a disabled TCP stage (SP_SELECT(2)=0x20) needs a valid SP_START_ID, as Mesa provides with tcp_empty, is **UNVERIFIED**.

---

## 6. Flush and sync before reusing memory

| Need | Method(s) Mesa uses | Cite |
|---|---|---|
| Wait for all prior 3D work (e.g. RT/zeta about to be read as texture, code segment replaced, zeta↔color mode switch) | SERIALIZE 0x0110 = 0 (official WAIT_FOR_IDLE) | V:269-270, P:894-895, SU:1309-1314, CTX: nvc0_context.c:146 |
| Texture barrier (render-then-sample) | SERIALIZE + TEX_CACHE_CTL 0x1338 = 0 | CTX: nvc0_context.c:96-102 |
| Shader code just uploaded | MEM_BARRIER 0x021c = 0x1011 (INVALIDATE_SHADER_CACHES: INSTRUCTION\|DATA\|CONSTANT). There is no separate "0x1698 CODE_CACHE" method in Mesa | P:944-945, C:162-175 |
| Constant buffer contents changed in memory (not via CB_POS/CB_DATA) | MEM_BARRIER 0x021c = 0x1011 before the draw | VB:965-974, V:564 |
| Vertex/index buffer contents changed | VERTEX_ARRAY_FLUSH 0x142c = 0 | VB:1019-1023 |
| TIC entry changed | TIC_FLUSH 0x1334 = 0 (or `(id<<4)\|1`) | V:795, `nvc0_tex.c`:610-611, 817 |
| TSC entry changed | TSC_FLUSH 0x1330 = 0 | `nvc0_tex.c`:732-733, 825 |
| Texture data changed | TEX_CACHE_CTL 0x1338 = 0, or `(tic_id<<4)\|1` per entry | VB:987-988, `nvc0_tex.c`:574-575 |
| ZCULL invalidate | not used by Mesa: ZCULL stays inactive (ZCULL_REGION=0x3f, S:1124). The method exists as ZCULL_INVALIDATE 0x1958 / INVALIDATE_ZCULL (value 0) | X:1588, C:2971-2973 |
| Color/zeta cache flush before CPU readback | **No explicit ROP flush method in Mesa.** CPU access waits on the fence: QUERY_GET 0x1000f010 = RELEASE after all preceding writes complete, all pipeline locations (S:594-599), then `nouveau_fence_wait`/`BO_WAIT` (CTX: nvc0_transfer.c:360-371) | |
| 3D render → 2D engine read on the same channel | no extra method in Mesa (2D copy paths emit no SERIALIZE). Reliance on in-order execution across subchannels of one channel is **UNVERIFIED** as a hardware guarantee | SU:208-286 (resource_copy_region) |
| Optional official methods not used by Mesa nvc0 | FLUSH_AND_INVALIDATE_ROP_MINI_CACHE 0x02d4 (C:233), INVALIDATE_CONSTANT_BUFFER_CACHE 0x1930 (C:2890), FLUSH_PENDING_WRITES 0x1144 (C:1388), host FB_FLUSH 0x0024 (H:81) | semantics **UNVERIFIED** |

Mesa's rnndb calls 0x1114 `WRCACHE_FLUSH` (X:786), but the official header names it `PM_TRIGGER_END` (C:1181). Mesa never emits it; do not use it as a cache flush.

---

## 7. Minimal GF100 bring-up recipe (derived only from the cited sequences above)

1. Init table 1.1 rows 1-60 and 62-72, plus 74-78 (the aux CB is optional), with these changes: ZETA_COMP_ENABLE/RT_COMP_ENABLE = 0 because there are no comptags (**UNVERIFIED** requirement), and the macro rows replaced by their direct forms. The direct forms are SP_SELECT(4)=0x40, SP_SELECT(3)=0x30, 0x02ec=0x60, POLYGON_MODE_FRONT/BACK=0x1b02, and BLEND_ENABLE(i) directly.
2. Allocate code (512 KiB + 2 KiB pad), TLS (formula 1.3, mp_count from 0x409604/0x500000+gpc*0x8000+0x2608), runout 16 bytes, TIC/TSC pool, and a 1 MiB VAB area.
3. Per frame: RT packet (2.1), ZETA_ENABLE=0 for a linear RT, SCREEN_SCISSOR, RT_CONTROL=0x0FAC6881, viewport (3.1) or the blit-style VIEWPORT_TRANSFORM_EN=0 (3.5), SCISSOR(0), blend/zsa/raster (4.x), attribute formats and arrays (5.1/5.2), SP_SELECT/START_ID/GPR_ALLOC for VP (1) and FP (5) plus 0x0360/0x0364 and ZCULL_TEST_MASK, MEM_BARRIER 0x1011 after the code upload, VERTEX_ARRAY_FLUSH, then BEGIN / FIRST,COUNT / END, then the fence (1.8).

## 8. UNVERIFIED summary

- Hardware reset default of SET_PIPELINE_BINDING (stage i → CB bind group i); Mesa never writes 0x2010.
- Whether c15 aux CB / TEX_LIMITS are needed for hand-written shaders.
- Whether creating the compute object is needed for 3D on GF100 ("aliased" comment).
- Pitch color RT together with block-linear ZT (Mesa never does it, V:220).
- Block ordering and intra-GOB byte swizzle (not in Mesa).
- Block-linear rendering through PTE kind 0x00/0xfe instead of the depth kinds; effect of ZETA/RT_COMP_ENABLE=1 without comptags.
- VIEWPORT_TRANSFORM_EN=0: whether the hardware still divides by w, and the defaults for unwritten z/w.
- Y direction of the viewport scale sign with WINDOW_ORIGIN upper-left.
- *_COLOR factors used in alpha blend slots.
- Encoding of inline DRAW_INLINE_VERTEX 0x1640 on 0x9097 (nvc0 Mesa never uses it).
- Whether a disabled TCP needs a valid SP_START_ID.
- 3D→2D ordering without SERIALIZE; semantics of 0x02d4/0x1930/0x1144.

---

# Part B: push buffer, 2D class 0x902D, M2MF 0x9039, TIC/TSC

Copyright (c) 2026 René Rebe <rene@exactco.de>

Every value here was taken from the Mesa tree. "UNVERIFIED" marks anything Mesa neither emits nor defines.

Citation prefixes:
- `G/` = `/home/ai/src/ps3/rsx/mesa/src/gallium/drivers/nouveau/` (nouveau rnndb headers and Mesa's driver code).
- `H/` = `/home/ai/src/ps3/rsx/mesa/src/nouveau/headers/nvidia/classes/`. These are NVIDIA's official class headers shipped in Mesa. Values marked **[NV]** come only from these headers; the gallium driver does not emit them.
- `N/` = `/home/ai/src/ps3/rsx/mesa/src/nouveau/` (NVK and nv_push).

Method offsets are byte offsets. All addresses are 40-bit GPU VAs: `*_HIGH` takes bits 39:32 (field 7:0), `*_LOW` takes bits 31:0 (e.g. H/cl902d.h:382-386).

---------------------------------------------------------------------------

## 0. Pushbuffer headers and subchannels

### 0.1 Header words (Fermi / nvc0 style)

Layout: bits 31:29 = opcode, 28:16 = count (or immediate data), 15:13 = subchannel, 11:0 = method>>2 (H/cl906f.h:162-183).

| Mesa helper | Header base | Opcode (31:29) | 28:16 | Behaviour | Citation |
|---|---|---|---|---|---|
| `NVC0_FIFO_PKHDR_SQ` / `BEGIN_NVC0` | `0x20000000` | 1 = INC_METHOD | count | N data words go to mthd, mthd+4, mthd+8, ... | G/nvc0/nvc0_winsys.h:65-69, 105-111; H/cl906f.h:185-189 |
| `NVC0_FIFO_PKHDR_NI` / `BEGIN_NIC0` | `0x60000000` | 3 = NON_INC_METHOD | count | all N words go to the same mthd (SIFC_DATA, M2MF DATA, BIND_TIC, ...) | G/nvc0/nvc0_winsys.h:71-75, 113-120; H/cl906f.h:192-196 |
| `NVC0_FIFO_PKHDR_IL` / `IMMED_NVC0` | `0x80000000` | 4 = IMMD_DATA_METHOD | 13-bit data (Mesa asserts `data < 0x2000`) | one-word method write, no data word follows | G/nvc0/nvc0_winsys.h:77-82, 131-138; H/cl906f.h:207-212 |
| `NVC0_FIFO_PKHDR_1I` / `BEGIN_1IC0` | `0xa0000000` | 5 = ONE_INC | count | first word goes to mthd, every later word to mthd+4 (Mesa uses it for CB_POS 0x238c followed by CB_DATA 0x2390) | G/nvc0/nvc0_winsys.h:84-88, 122-129; G/nvc0/nvc0_transfer.c:602-604; H/cl906f.h:199-203 |

- Formula: `hdr = base | (count << 16) | (subc << 13) | (mthd >> 2)` (G/nvc0/nvc0_winsys.h:68).
  - Example: SET_OBJECT on subchannel 3 with 1 word = `0x20016000`.
- Mesa caps the count at `NV04_PFIFO_MAX_PACKET_LEN = 2047` (G/nvc0/nvc0_winsys.h:13-15).
  - The hardware field is 13 bits (H/cl906f.h:173). NVK allows `NV_PUSH_MAX_COUNT = DRF_MASK(METHOD_COUNT)` = 8191 (N/headers/nv_push.h:235).
  - Whether more than 2047 words work on GF100: UNVERIFIED.
- `NV906F_DMA_NOP = 0x00000000` (H/cl906f.h:206).

### 0.2 Subchannel conventions (Mesa nvc0 and NVK use the same ones)

| Subc | Engine | Fermi class | Citation |
|---|---|---|---|
| 0 | 3D | 0x9097 `NVC0_3D_CLASS` / FERMI_A | G/nvc0/nvc0_winsys.h:41; G/nv_object.xml.h:188; H/cl9097.h:32 |
| 1 | Compute | 0x90C0 `NVC0_COMPUTE_CLASS` | G/nvc0/nvc0_winsys.h:45; G/nv_object.xml.h:206 |
| 2 | M2MF | 0x9039 `NVC0_M2MF_CLASS` | G/nvc0/nvc0_winsys.h:49; G/nv_object.xml.h:162; H/cl9039.h:31 |
| 3 | 2D | 0x902D `NVC0_2D_CLASS` / FERMI_TWOD_A | G/nvc0/nvc0_winsys.h:54; G/nv_object.xml.h:203; H/cl902d.h:26 |
| 4 | Copy engine (Kepler and later only) | – | G/nvc0/nvc0_winsys.h:57 |
| 7 | SW object (kernel software class) | – | G/nvc0/nvc0_winsys.h:60 |

NVK uses the same numbering (N/headers/nv_push.h:68-95).

### 0.3 SET_OBJECT (class binding)

| Method | Offset | Fields | Value Mesa writes | Citation |
|---|---|---|---|---|
| `NV01_SUBCHAN_OBJECT` / `SET_OBJECT` | 0x0000 | CLASS_ID 15:0, ENGINE_ID 20:16 [NV] | `oclass` (ENGINE_ID = 0) | G/nv_object.xml.h:237; H/cl902d.h:230-232; H/cl9039.h:33-35; H/cl9097.h:34-36 |

Bind order in `nvc0_screen_create`:

| Step | Data written | Subchannel | Citation |
|---|---|---|---|
| 1 | SW object handle | 7 | nvc0_screen.c:867-868 |
| 2 | M2MF 0x9039 | 2 | nvc0_screen.c:887-888 |
| 3 | 2D 0x902D | 3 | nvc0_screen.c:920-921 |
| 4 | 3D 0x9097 | 0 | nvc0_screen.c:969-970 |
| 5 | Compute 0x90C0 | 1 | G/nvc0/nvc0_compute.c:35-36 |

- Mesa also allocates kernel objects (`nouveau_object_new`) for each engine.
- Whether SET_OBJECT is sufficient on bare metal without that host-side object setup: UNVERIFIED (it depends on how our kernel builds the GR context).

---------------------------------------------------------------------------

## 1. 2D engine, class 0x902D (subchannel 3)

### 1.1 One-time init (G/nvc0/nvc0_screen.c:920-939)

| # | Method (rnndb name / NV name) | Offset | Header | Value | Meaning |
|---|---|---|---|---|---|
| 1 | SUBCHAN_OBJECT / SET_OBJECT | 0x0000 | SQ,1 | 0x902D | bind class |
| 2 | `NVC0_2D_SINGLE_GPC` / SET_NUM_PROCESSING_CLUSTERS | 0x0260 | SQ,1 | 0 | V_ALL=0 (H/cl902d.h:493-496) |
| 3 | OPERATION / SET_OPERATION | 0x02ac | SQ,1 | 3 | SRCCOPY (G/nv50/nv50_2d.xml.h:212-219) |
| 4 | CLIP_ENABLE | 0x0290 | SQ,1 | 0 | clipping off |
| 5 | COLOR_KEY_ENABLE | 0x029c | SQ,1 | 0 | colour key off |
| 6 | SET_PIXELS_FROM_MEMORY_CORRAL_SIZE | 0x0884 | SQ,1 | 0x3f | rnndb mask 5:0; NV field 9:0 (H/cl902d.h:931-932) |
| 7 | SET_PIXELS_FROM_MEMORY_SAFE_OVERLAP | 0x0888 | SQ,1 | 1 | TRUE (H/cl902d.h:934-937) |
| 8 | COND_MODE / SET_RENDER_ENABLE_C | 0x026c | SQ,1 | 1 | ALWAYS = MODE_TRUE (G/nv50/nv50_2d.xml.h:162-167; H/cl902d.h:504-510) |
| 9 | `NVC0_GRAPH_NOTIFY_ADDRESS_HIGH/LOW` / SET_NOTIFY_A/B | 0x0104/0x0108 | SQ,2 | fence_va+16 (hi, lo) | notifier address (G/nv_object.xml.h:276-278) |

### 1.2 Surface setup: DST at 0x200, SRC at 0x230 (G/nvc0/nvc0_surface.c:88-161)

Method table (G/nv50/nv50_2d.xml.h:87-148; H/cl902d.h:303-481):

| Field | DST | SRC | NV name / bits |
|---|---|---|---|
| FORMAT | 0x0200 | 0x0230 | SET_*_FORMAT V 7:0 (enum in 1.3) |
| LINEAR | 0x0204 | 0x0234 | SET_*_MEMORY_LAYOUT 0:0: 0=BLOCKLINEAR, 1=PITCH |
| BLOCK_DIMENSIONS | 0x0208 | 0x0238 | SET_*_BLOCK_SIZE: HEIGHT 6:4, DEPTH 10:8 (log2 GOBs) |
| DEPTH | 0x020c | 0x023c | 31:0 |
| LAYER | 0x0210 | 0x0240 (see note) | 31:0 |
| PITCH | 0x0214 | 0x0244 | 31:0, bytes; SRC_PITCH__MAX 0x40000 (rnndb) |
| WIDTH | 0x0218 | 0x0248 | 31:0, pixels; SRC_WIDTH__MAX 0x10000 |
| HEIGHT | 0x021c | 0x024c | 31:0; SRC_HEIGHT__MAX 0x10000 |
| ADDRESS_HIGH | 0x0220 | 0x0250 | 7:0 |
| ADDRESS_LOW | 0x0224 | 0x0254 | 31:0 |

Note on SRC+0x10 (0x0240): rnndb calls it `NV50_2D_SRC_LAYER` / `NVC0_2D_UNK0240`. The NV header calls it TWOD_INVALIDATE_TEXTURE_DATA_CACHE (1:0; 0=L1_ONLY) (H/cl902d.h:462-466). Mesa only ever writes 0 there for SRC.

**Pitch-linear surface** (`nouveau_bo_memtype(bo) == 0`, G/nvc0/nvc0_surface.c:122-131):

| Header | Methods | Data words |
|---|---|---|
| SQ count 2 | at FORMAT (0x200 / 0x230) | `format`, `1` (LINEAR = PITCH) |
| SQ count 5 | at FORMAT+0x14 (0x214 / 0x244) | PITCH (bytes), WIDTH, HEIGHT, ADDR_HI, ADDR_LO |

**Block-linear surface** (G/nvc0/nvc0_surface.c:132-144):

| Header | Methods | Data words |
|---|---|---|
| SQ count 5 | at FORMAT | `format`, `0`, `tile_mode`, `depth`, `layer` |
| SQ count 4 | at FORMAT+0x18 | WIDTH, HEIGHT, ADDR_HI, ADDR_LO |

`tile_mode` is `(log2 GOBs Y << 4) | (log2 GOBs Z << 8)` (G/nvc0/nvc0_resource.h:10-20).

**DST only:** IMMD to `NVC0_2D_SET_DST_COLOR_RENDER_TO_ZETA_SURFACE` 0x02b8 = 1 if the pipe format is depth/stencil, otherwise 0 (G/nvc0/nvc0_surface.c:146-149; H/cl902d.h:592-595).

**Clip rectangle:**
- Methods: CLIP_X 0x280, CLIP_Y 0x284, CLIP_W 0x288, CLIP_H 0x28c, CLIP_ENABLE 0x290.
- Mesa writes all five with one SQ count-5 header for the scissored blit (G/nvc0/nvc0_surface.c:1498-1505).
- It then sends IMMD CLIP_ENABLE=0 afterwards (G/nvc0/nvc0_surface.c:1636-1637).

### 1.3 2D surface format enum (FORMAT 7:0)

Columns:
- **Mesa 2D-ok**: bit (id-0xC0) of `NV50_ENG2D_SUPPORTED_FORMATS = 0xff9ccfe1cce3ccc9` (G/nvc0/nvc0_surface.c:46; test in G/nv50/nv50_blit.h:222-228).
- **OPS**: `NV50_ENG2D_OPERATION_FORMATS = 0x060001c000638000` (G/nvc0/nvc0_surface.c:50), i.e. ROP/BLEND-capable as DST.
- **NOCONV**: `NV50_ENG2D_NOCONVERT_FORMATS = 0x009cc02000000000` (G/nvc0/nvc0_surface.c:47).
- **DST/SRC/SOLID/CPU**: listed in the NV header for SET_DST_FORMAT (H/cl902d.h:303-344), SET_SRC_FORMAT (394-436), SET_RENDER_SOLID_PRIM_COLOR_FORMAT (768-788), SET_PIXELS_FROM_CPU_COLOR_FORMAT (814-831).

Value names come from G/nv50/g80_defs.xml.h:97-158.

| Value | G80 name | NV name | Mesa 2D-ok | OPS | NOCONV | DST | SRC | SOLID | CPU |
|---|---|---|---|---|---|---|---|---|---|
| 0xCF | BGRA8_UNORM | A8R8G8B8 | y | y | – | y | y | y | y |
| 0xD0 | BGRA8_SRGB | A8RL8GL8BL8 | y | y | – | y | y | – | – |
| 0xE6 | BGRX8_UNORM | X8R8G8B8 | y | y | – | y | y | y | y |
| 0xD5 | RGBA8_UNORM | A8B8G8R8 | y | y | – | y | y | y | y |
| 0xF9 | RGBX8_UNORM | X8B8G8R8 | y | y | – | y | y | y | y |
| 0xD1 | RGB10_A2_UNORM | A2B10G10R10 | y | y | – | y | y | y | y |
| 0xDF | BGR10_A2_UNORM | A2R10G10B10 | y | – | – | y | y | y | y |
| 0xE8 | B5G6R5_UNORM | R5G6B5 | y | y | – | y | y | y | y |
| 0xE9 | BGR5_A1_UNORM | A1R5G5B5 | y | – | – | y | y | y | y |
| 0xF8 | BGR5_X1_UNORM | X1R5G5B5 | y | – | – | y | y | y | y |
| 0xF3 | R8_UNORM | Y8 | y | – | y | y | y | y | y |
| 0xEE | R16_UNORM | Y16 | y | – | y | y | y | y | y |
| 0xFF | Y32_UINT_UNKFF | Y32 | y | – | – | y | y | y | y |
| 0xF2 | R16_FLOAT | RF16 | y | – | y | y | y | – | – |
| 0xE5 | R32_FLOAT | RF32 | y | – | y | y | y | – | – |
| 0xEA | RG8_UNORM | G8R8 | y | – | – | y | y | – | – |
| 0xF7 | A8_UNORM | A8 | y | – | y | y | y | – | – |
| 0xDA | RG16_UNORM | R16_G16 | y | – | – | y | y | – | – |
| 0xCB | RG32_FLOAT | RF32_GF32 | y | – | – | y | y | y | – |
| 0xC6 | RGBA16_UNORM | R16_G16_B16_A16 | y | – | – | y | y | – | – |
| 0xCA | RGBA16_FLOAT | RF16_GF16_BF16_AF16 | y | – | – | y | y | y | – |
| 0xC0 | RGBA32_FLOAT | RF32_GF32_BF32_AF32 | y | – | – | y | y | y | – |
| 0x1C | BITMAP | Y1_8X8 | – | – | – | y | y | – | – |
| 0xE3/0xE4 | R32_SINT/UINT | (absent) | – | – | – | – | – | – | – |

Further entries not used here: 0xFB-0xFE Z1R5G5B5 / O1R5G5B5 / Z8R8G8B8 / O8R8G8B8 (H/cl902d.h:321-324). SRC additionally has 0x1D AY8 (H/cl902d.h:410).

Mesa's mapping from pipe format to 2D format is `nvc0_format_table[fmt].rt` (G/nvc0/nvc0_surface.c:55-86). Formats outside the 2D mask are only allowed when src format == dst format. They then fall back by block size:

| Block size | 2D format used | Citation |
|---|---|---|
| 1 B | R8_UNORM | G/nvc0/nvc0_surface.c:71-81 |
| 2 B | RG8_UNORM (0xEA) | same |
| 4 B | BGRA8_UNORM (0xCF) | same |
| 8 B | RGBA16_UNORM | same |
| 16 B | RGBA32_FLOAT | same |

**Pitch-linear legality per format:** neither Mesa nor the NV header restricts any DST/SRC format by memory layout. Per-format legality in pitch mode: UNVERIFIED (no restriction found). Mesa does use pitch layout with R8_UNORM (nv50 SIFC, G/nv50/nv50_transfer.c:294-302) and with any colour format of a linear miptree (G/nvc0/nvc0_surface.c:122-131).

### 1.4 Solid fill: RENDER_SOLID_PRIM (DRAW_*). Mesa does not use it.

Neither nvc0 nor nv50 Mesa emit DRAW_SHAPE/DRAW_COLOR/DRAW_POINT (grep of the tree finds only the headers). Method definitions:

| rnndb name | NV name | Offset | Fields / values | Citation |
|---|---|---|---|---|
| DRAW_SHAPE | RENDER_SOLID_PRIM_MODE | 0x0580 | 2:0: POINTS 0, LINES 1, POLYLINE(LINE_STRIP) 2, TRIANGLES 3, RECTS 4 | G/nv50/nv50_2d.xml.h:323-328; H/cl902d.h:760-766 |
| DRAW_COLOR_FORMAT | SET_RENDER_SOLID_PRIM_COLOR_FORMAT | 0x0584 | 7:0, enum in 1.3 column SOLID (e.g. 0xCF A8R8G8B8, 0xE8 R5G6B5, 0xEE Y16, 0xFF Y32) | G/nv50/nv50_2d.xml.h:330; H/cl902d.h:768-788 |
| DRAW_COLOR | SET_RENDER_SOLID_PRIM_COLOR | 0x0588 | 31:0, colour packed in DRAW_COLOR_FORMAT | G/nv50/nv50_2d.xml.h:332; H/cl902d.h:790-791 |
| `NVC0_2D_DRAW_COLOR_LONG(i)` | SET_RENDER_SOLID_PRIM_COLOR0..3 | 0x0540+4i | 31:0 (wide formats; usage UNVERIFIED) | G/nv50/nv50_2d.xml.h:319-321; H/cl902d.h:699-709 |
| UNK58C | SET_RENDER_SOLID_LINE_TIE_BREAK_BITS | 0x058c | bits 0, 4, 8, 12 | H/cl902d.h:793-797 |
| DRAW_POINT16 | RENDER_SOLID_PRIM_POINT_X_Y | 0x05e0 | X 15:0, Y 31:16 | G/nv50/nv50_2d.xml.h:340-344; H/cl902d.h:799-801 |
| DRAW_POINT32_X(i) | RENDER_SOLID_PRIM_POINT_SET_X(j) | 0x0600+8j | 31:0, j < 64 | G/nv50/nv50_2d.xml.h:346-348; H/cl902d.h:803-804 |
| DRAW_POINT32_Y(i) | RENDER_SOLID_PRIM_POINT_Y(j) | 0x0604+8j | 31:0 | G/nv50/nv50_2d.xml.h:350-352; H/cl902d.h:806-807 |

Proposed rectangle fill (**sequence UNVERIFIED**, inferred from NV method naming):
1. DST surface per 1.2. OPERATION stays SRCCOPY (init state).
2. DRAW_SHAPE = 4 (RECTS).
3. DRAW_COLOR_FORMAT = 0xCF.
4. DRAW_COLOR = 0xAARRGGBB.
5. Send X0, Y0, X1, Y1 with one SQ count-4 header at 0x0600 (POINT_SET_X(0), POINT_Y(0), POINT_SET_X(1), POINT_Y(1)).

UNVERIFIED parts of that sequence:
- That two vertices define one rect, and whether X1/Y1 are inclusive or exclusive.
- That the `*_Y` write (name has no `SET_`) emits the vertex. In the NV headers a method without `SET_` is an action; Mesa confirms this convention for the blit trigger PIXELS_FROM_MEMORY_SRC_Y0_INT (G/nvc0/nvc0_surface.c:1621; H/cl902d.h:980).

**nvc0_clear_render_target does not use 2D.** It uses 3D: CLEAR_COLOR(0..3), SCREEN_SCISSOR_HORIZ/VERT, RT_CONTROL=1, RT_ADDRESS_HIGH(0) count 9, then CLEAR_BUFFERS (NI) with data `0x3c | layer<<LAYER__SHIFT` (G/nvc0/nvc0_surface.c:288-370). For a pitch-linear RT the 9 words are:

| Word | Value | Citation |
|---|---|---|
| 1-2 | addr_hi, addr_lo | G/nvc0/nvc0_surface.c:322-323 |
| 3 | pitch (in place of width) | G/nvc0/nvc0_surface.c:341 |
| 4 | height | G/nvc0/nvc0_surface.c:342 |
| 5 | rt format | G/nvc0/nvc0_surface.c:344 |
| 6 | `1<<12` (linear flag) | G/nvc0/nvc0_surface.c:345 |
| 7 | 1 | G/nvc0/nvc0_surface.c:346 |
| 8 | 0 | G/nvc0/nvc0_surface.c:347 |
| 9 | 0 | G/nvc0/nvc0_surface.c:348 |

It also sends IMMD ZETA_ENABLE=0 and MULTISAMPLE_MODE=0 (G/nvc0/nvc0_surface.c:350-351). The 3D method offsets belong in the 3D spec part.

### 1.5 Screen-to-screen blit (PIXELS_FROM_MEMORY)

Methods (G/nv50/nv50_2d.xml.h:408-440; H/cl902d.h:925-981):

| rnndb | NV name | Offset | Fields |
|---|---|---|---|
| BLIT_CONTROL | SET_PIXELS_FROM_MEMORY_SAMPLE_MODE | 0x088c | ORIGIN bit0: CENTER 0 / CORNER 1; FILTER bit4: POINT 0 / BILINEAR 0x10 |
| BLIT_DST_X / Y / W / H | ..._DST_X0 / Y0 / WIDTH / HEIGHT | 0x08b0 / 0x08b4 / 0x08b8 / 0x08bc | integer pixels |
| BLIT_DU_DX_FRACT / INT | ..._DU_DX_FRAC / INT | 0x08c0 / 0x08c4 | 32.32 fixed point source step per dst pixel |
| BLIT_DV_DY_FRACT / INT | ..._DV_DY_FRAC / INT | 0x08c8 / 0x08cc | 32.32 |
| BLIT_SRC_X_FRACT / INT | ..._SRC_X0_FRAC / INT | 0x08d0 / 0x08d4 | 32.32 |
| BLIT_SRC_Y_FRACT | ..._SRC_Y0_FRAC | 0x08d8 | 32.32 |
| **BLIT_SRC_Y_INT** | **PIXELS_FROM_MEMORY_SRC_Y0_INT** | **0x08dc** | **trigger** (G/nvc0/nvc0_surface.c:1621 "trigger") |
| UNK2E0 | SET_PIXELS_FROM_MEMORY_DIRECTION | 0x02e0 | HORIZONTAL 1:0 (0 HW_DECIDES, 1 L→R, 2 R→L), VERTICAL 5:4 (0 HW_DECIDES, 1 T→B, 2 B→T) [NV] (H/cl902d.h:629-637) |
| UNK0880 | SET_PIXELS_FROM_MEMORY_BLOCK_SHAPE | 0x0880 | 0 AUTO, 1 8X8, 2 16X4 [NV] (H/cl902d.h:925-929) |

1:1 copy as emitted by `nvc0_2d_texture_do_copy` (G/nvc0/nvc0_surface.c:179-202):
1. DST and SRC surfaces per 1.2.
2. IMMD BLIT_CONTROL = 0 (centre origin, point sampling).
3. SQ count 4 at 0x08b0: dx, dy, w, h.
4. SQ count 4 at 0x08c0: 0, 1, 0, 1 (DU_DX = DV_DY = 1.0).
5. SQ count 4 at 0x08d0: 0, sx, 0, sy. The fourth word (0x08dc) starts the blit.

Scaled blit (G/nvc0/nvc0_surface.c:1485-1586):
- `du_dx = (src_w << 32) / dst_w`; FRACT = low 32 bits, INT = high 32 bits.
- Source coordinates are `x << 32`.
- FILTER_BILINEAR is set only when scaling with LINEAR filtering (G/nv50/nv50_blit.h:91-108).
- To repeat the blit with only new addresses, rewrite DST/SRC_ADDRESS_HIGH/LOW and then write BLIT_SRC_Y_INT alone (G/nvc0/nvc0_surface.c:1594-1622).

**Overlapping copies:**
- Mesa sets SAFE_OVERLAP=1 once at init (nvc0_screen.c:932-933) and never writes the DIRECTION method 0x2e0.
- `resource_copy_region` uses M2MF, not 2D, whenever the formats or block sizes match (G/nvc0/nvc0_surface.c:231-265).
- Correct handling of overlapping src/dst inside one surface by the 2D engine with SAFE_OVERLAP=1 and DIRECTION=HW_DECIDES: UNVERIFIED.

Pixel mask / ROP path (Mesa uses it for depth/stencil masks, G/nvc0/nvc0_surface.c:1510-1519):

| Method | Offset | Value |
|---|---|---|
| ROP | 0x2a0 | 0xCA |
| PATTERN_COLOR_FORMAT | 0x2e8 | 2 (A8R8G8B8) |
| PATTERN_BITMAP_COLOR(0..1), PATTERN_BITMAP(0..1) | 0x2f0..0x2fc | 0, mask, ~0, ~0 |
| OPERATION | 0x2ac | 4 (ROP) |

Afterwards OPERATION is set back to 3 (SRCCOPY). BETA4 (0x2a8) and OPERATION (0x2ac) can be written with one SQ count-2 header (G/nvc0/nvc0_surface.c:1529-1531).

### 1.6 SIFC / PIXELS_FROM_CPU (CPU data, incl. 1bpp colour expansion)

nvc0 Mesa never uses SIFC. nv50 Mesa (class 0x502D) uses it with colour data only (BITMAP_ENABLE=0). The method offsets are identical in the 0x902D NV header.

| rnndb | NV name | Offset | Fields / values | Citation |
|---|---|---|---|---|
| SIFC_BITMAP_ENABLE | SET_PIXELS_FROM_CPU_DATA_TYPE | 0x0800 | 0:0: 0 COLOR, 1 INDEX (= bitmap) | G/nv50/nv50_2d.xml.h:354; H/cl902d.h:809-812 |
| SIFC_FORMAT | ..._COLOR_FORMAT | 0x0804 | 7:0, enum in 1.3 column CPU | G/nv50/nv50_2d.xml.h:356; H/cl902d.h:814-831 |
| SIFC_BITMAP_FORMAT | ..._INDEX_FORMAT | 0x0808 | 1:0: I1 0, I4 1, I8 2 | G/nv50/nv50_2d.xml.h:358-361; H/cl902d.h:833-837 |
| SIFC_BITMAP_LSB_FIRST | ..._MONO_FORMAT | 0x080c | 0:0: 0 CGA6_M1, 1 LE_M1 | G/nv50/nv50_2d.xml.h:363; H/cl902d.h:839-842 |
| SIFC_BITMAP_LINE_PACK_MODE | ..._WRAP | 0x0810 | 1:0: 0 PACKED / WRAP_PIXEL, 1 ALIGN_BYTE / WRAP_BYTE, 2 ALIGN_WORD / WRAP_DWORD | G/nv50/nv50_2d.xml.h:365-368; H/cl902d.h:844-848 |
| SIFC_BITMAP_COLOR_BIT0 | ..._COLOR0 | 0x0814 | 31:0 colour for bit=0 | G/nv50/nv50_2d.xml.h:370; H/cl902d.h:850-851 |
| SIFC_BITMAP_COLOR_BIT1 | ..._COLOR1 | 0x0818 | 31:0 colour for bit=1 | G/nv50/nv50_2d.xml.h:372; H/cl902d.h:853-854 |
| SIFC_BITMAP_WRITE_BIT0_ENABLE | ..._MONO_OPACITY | 0x081c | 0:0: 0 TRANSPARENT, 1 OPAQUE | G/nv50/nv50_2d.xml.h:374; H/cl902d.h:856-859 |
| SIFC_WIDTH / HEIGHT | ..._SRC_WIDTH / HEIGHT | 0x0838 / 0x083c | source pixels | G/nv50/nv50_2d.xml.h:376-378 |
| SIFC_DX_DU_FRACT / INT | ..._DX_DU_FRAC / INT | 0x0840 / 0x0844 | 32.32 | G/nv50/nv50_2d.xml.h:380-382 |
| SIFC_DY_DV_FRACT / INT | ..._DY_DV_FRAC / INT | 0x0848 / 0x084c | 32.32 | G/nv50/nv50_2d.xml.h:384-386 |
| SIFC_DST_X_FRACT / INT | ..._DST_X0_FRAC / INT | 0x0850 / 0x0854 | 32.32 | G/nv50/nv50_2d.xml.h:388-390 |
| SIFC_DST_Y_FRACT / INT | ..._DST_Y0_FRAC / INT | 0x0858 / 0x085c | 32.32 | G/nv50/nv50_2d.xml.h:392-394 |
| SIFC_DATA | PIXELS_FROM_CPU_DATA | 0x0860 | 31:0, streamed with a non-incrementing header | G/nv50/nv50_2d.xml.h:396; H/cl902d.h:891-892 |
| UNK0870 | SET_BIG_ENDIAN_CONTROL | 0x0870 | per-format swap bits incl. I1_X8_CGA6_SWAP_* 15:12, I1_X8_LE_SWAP_* 19:16, OVERRIDE 28 [NV] | H/cl902d.h:894-923 |

Mesa's SIFC sequence (`nv50_sifc_linear_u8`, G/nv50/nv50_transfer.c:274-335; also G/nv50/nv50_tex.c:269-293 and G/nv50/nv50_surface.c:598-631):
1. DST_FORMAT, DST_LINEAR: 0xF3 (R8_UNORM), 1. Two words.
2. DST_PITCH..ADDRESS_LOW: 262144, 65536, 1, hi(base), lo(base). Five words; base is the address with its low 8 bits cleared (`offset &= ~0xff`).
3. SIFC_BITMAP_ENABLE, SIFC_FORMAT: 0, 0xF3. Two words.
4. SIFC_WIDTH..SIFC_DST_Y_INT, ten words:

| Word | Method | Value |
|---|---|---|
| 1 | SIFC_WIDTH | width |
| 2 | SIFC_HEIGHT | 1 |
| 3 | SIFC_DX_DU_FRACT | 0 |
| 4 | SIFC_DX_DU_INT | 1 |
| 5 | SIFC_DY_DV_FRACT | 0 |
| 6 | SIFC_DY_DV_INT | 1 |
| 7 | SIFC_DST_X_FRACT | 0 |
| 8 | SIFC_DST_X_INT | `offset & 0xff` |
| 9 | SIFC_DST_Y_FRACT | 0 |
| 10 | SIFC_DST_Y_INT | 0 |

5. SIFC_DATA via NI header, at most 2047 words per header. Mesa limits one SIFC operation to `max_size = 0x8000` bytes (G/nv50/nv50_transfer.c:283, 307) and re-issues the setup for each 32 KiB chunk.

Data packing that Mesa's usage confirms:
- R8 colour data is packed 4 pixels per dword, in memory byte order (a `uint32_t*` copy of a byte array; G/nv50/nv50_tex.c:292-293 pushes the 32-byte TIC entry as 8 dwords for SIFC_WIDTH=32).
- The data starts immediately after the last setup method. SIFC_DST_Y_INT (0x085c) is the last setup method before the data. Whether it is the actual trigger: UNVERIFIED.

1bpp colour expansion. **UNVERIFIED as a sequence; Mesa never sets SIFC_BITMAP_ENABLE=1.**

| Method | Value |
|---|---|
| SIFC_BITMAP_ENABLE | 1 (INDEX) |
| SIFC_FORMAT | DST colour format |
| SIFC_BITMAP_FORMAT | 0 (I1) |
| SIFC_BITMAP_LSB_FIRST | 0/1 |
| SIFC_BITMAP_LINE_PACK_MODE | see below |
| SIFC_BITMAP_COLOR_BIT0 / BIT1 | bg / fg |
| SIFC_BITMAP_WRITE_BIT0_ENABLE | 1 for opaque, 0 for transparent background |

Then send WIDTH/HEIGHT/DX_DU=1.0/DY_DV=1.0/DST_X/DST_Y and stream the bit data.

UNVERIFIED semantics:
- Bit order (LE_M1 = LSB-first versus CGA6_M1 = MSB-first). Only the rnndb name LSB_FIRST suggests that value 1 means LSB first.
- Line padding: whether PACKED/WRAP_PIXEL means rows continue at the next bit, ALIGN_BYTE/WRAP_BYTE means each row starts on a byte, and ALIGN_WORD/WRAP_DWORD means each row starts on a dword.
- Interaction with BIG_ENDIAN_CONTROL (default value).
- Required number of data words.

### 1.7 Filling 16-bit (Z16) and 32-bit (Z24S8) surfaces with 2D

- **Pitch-linear Z16 data:** use DST_FORMAT 0xEE (R16_UNORM / Y16). It is in Mesa's 2D-ok mask (1.3) and is listed for DST, SOLID and CPU in H/cl902d.h:319, 783, 826.
- **32-bit data:** use 0xCF (A8R8G8B8) or 0xFF (Y32). Both are in the SOLID/CPU lists (H/cl902d.h:773, 784).
- **R32_UINT (0xE4) is not a 2D format** (absent from H/cl902d.h; Mesa mask bit 0x24 = 0).
- Mesa itself never creates linear depth buffers: `nv50_miptree_init_layout_linear` returns false for depth/stencil (G/nv50/nv50_miptree.c:237-238).
- Mesa's 2D handling of depth formats is for block-linear Z surfaces:
  - Z16 → RG8_UNORM and Z24S8 → BGRA8_UNORM, via the block-size fallback (G/nvc0/nvc0_surface.c:69-81).
  - DST_COLOR_RENDER_TO_ZETA_SURFACE = 1 (G/nvc0/nvc0_surface.c:146-149).
- Block-linear Z memory kinds on Fermi (uncompressed): Z16 0x01, Z24S8 (S8Z24 pipe formats) 0x46, Z24_S8 0x11, Z32F 0x7b, colour 0xfe (G/nvc0/nvc0_miptree.c:98-178).
- Whether 3D ZETA may be pitch-linear at all on GF100: UNVERIFIED (Mesa never does it).
- Solid-fill colour packing for Y16/Y32 DRAW_COLOR: UNVERIFIED (see 1.4).

### 1.8 Memory layout, kind and pitch constraints

- Layout is selected by LINEAR (0x204 / 0x234): 1 = pitch, 0 = block-linear plus BLOCK_DIMENSIONS.
  - Mesa chooses by BO memtype: memtype 0 means pitch (G/nvc0/nvc0_surface.c:122).
  - Linear miptrees get memtype 0 (G/nvc0/nvc0_miptree.c:194-195, 513-528).
- Mesa's pitch alignment for linear surfaces: 128 bytes by default, 256 for scanout or modifiers, 1 for cursor (G/nvc0/nvc0_miptree.c:518-524; G/nv50/nv50_miptree.c:245).
  - The hardware minimum for 2D DST/SRC pitch: UNVERIFIED.
  - Mesa's maximum for SRC_PITCH is 0x40000 (G/nv50/nv50_2d.xml.h:138).
- Base address alignment: Mesa's SIFC path aligns the surface base to 256 bytes and folds the remainder into DST_X (G/nv50/nv50_transfer.c:291-292, 314). This suggests a 256 B base alignment requirement, but that requirement is UNVERIFIED.
- Block-linear tile size: `NVC0_TILE_SIZE_X = 64 << x` bytes, `TILE_SIZE_Y = 8 << y` rows, `TILE_SIZE_Z = 1 << z` (G/nvc0/nvc0_resource.h:18-20).
  - A GOB is 64 B × 8 rows on Fermi.
  - Mesa picks the Y GOB count from the height: >64 rows → 0x40, >32 → 0x30, >16 → 0x20, >8 → 0x10, else 0 (G/nv50/nv50_miptree.c:31-59).
  - Block-linear pitch is aligned to `tsx` = 64 B (G/nvc0/nvc0_miptree.c:292-296).

---------------------------------------------------------------------------

## 2. M2MF, class 0x9039 (subchannel 2)

### 2.1 Methods (G/nvc0/nvc0_m2mf.xml.h:77-162; H/cl9039.h:99-390)

| rnndb | NV name | Offset | Fields |
|---|---|---|---|
| TILING_MODE_IN | SET_SRC_BLOCK_SIZE | 0x0204 | WIDTH 3:0, HEIGHT 7:4, DEPTH 11:8 (log2 GOBs) |
| TILING_PITCH_IN | SET_SRC_WIDTH | 0x0208 | bytes (Mesa: width×cpp) |
| TILING_HEIGHT_IN | SET_SRC_HEIGHT | 0x020c | rows |
| TILING_DEPTH_IN | SET_SRC_DEPTH | 0x0210 | |
| TILING_POSITION_IN_Z | SET_SRC_LAYER | 0x0214 | |
| TILING_MODE_OUT .. POSITION_OUT_Z | SET_DST_BLOCK_SIZE .. SET_DST_LAYER | 0x0220-0x0230 | same as IN |
| OFFSET_OUT_HIGH / LOW | OFFSET_OUT_UPPER / OFFSET_OUT | 0x0238 / 0x023c | 7:0 / 31:0 |
| EXEC | LAUNCH_DMA | 0x0300 | see 2.2 |
| DATA | LOAD_INLINE_DATA | 0x0304 | 31:0 |
| OFFSET_IN_HIGH / LOW | OFFSET_IN_UPPER / OFFSET_IN | 0x030c / 0x0310 | 7:0 / 31:0 |
| PITCH_IN / PITCH_OUT | PITCH_IN / PITCH_OUT | 0x0314 / 0x0318 | 31:0 bytes |
| LINE_LENGTH_IN | LINE_LENGTH_IN | 0x031c | bytes per line |
| LINE_COUNT | LINE_COUNT | 0x0320 | lines |
| QUERY_ADDRESS_HIGH / LOW / SEQUENCE | SET_SEMAPHORE_A / B / C | 0x032c / 0x0330 / 0x0334 | 7:0 / 31:0 / payload |
| COND_ADDRESS_HIGH / LOW / MODE | SET_RENDER_ENABLE_A / B / C | 0x0338 / 0x033c / 0x0340 | MODE: NEVER 0, ALWAYS 1, ... |
| TILING_POSITION_IN_X / Y | SET_SRC_ORIGIN_BYTES_X / SAMPLES_Y | 0x0344 / 0x0348 | X 19:0 bytes, Y 15:0 |
| TILING_POSITION_OUT_X / Y | SET_DST_ORIGIN_BYTES_X / SAMPLES_Y | 0x034c / 0x0350 | same |

### 2.2 EXEC / LAUNCH_DMA bits (G/nvc0/nvc0_m2mf.xml.h:111-121; H/cl9039.h:309-328)

| rnndb | NV | Bits | Meaning |
|---|---|---|---|
| EXEC_PUSH 0x1 | SRC_INLINE | 0 | source data comes from DATA (0x304) |
| EXEC_LINEAR_IN 0x10 | SRC_MEMORY_LAYOUT | 4 | 1 = PITCH, 0 = BLOCKLINEAR |
| EXEC_LINEAR_OUT 0x100 | DST_MEMORY_LAYOUT | 8 | 1 = PITCH |
| EXEC_QUERY 13:12 | COMPLETION_TYPE | 13:12 | 0 FLUSH_DISABLE, 1 FLUSH_ONLY, 2 RELEASE_SEMAPHORE |
| EXEC_BUF_NOTIFY 0x30000 | INTERRUPT_TYPE | 17:16 | 0 NONE, 1 INTERRUPT |
| EXEC_QUERY_SHORT 0x100000 | SEMAPHORE_STRUCT_SIZE | 20 | 1 ONE_WORD, 0 FOUR_WORDS |

### 2.3 Inline upload into VRAM: `nvc0_m2mf_push_linear` (G/nvc0/nvc0_transfer.c:198-238)

Per chunk, with `nr = min(words_left, 2047)`:
1. SQ count 2 at 0x0238: OFFSET_OUT hi, lo.
2. SQ count 2 at 0x031c: LINE_LENGTH_IN = min(bytes_left, nr×4); LINE_COUNT = 1.
3. SQ count 1 at 0x0300: EXEC = `0x100111` (QUERY_SHORT | LINEAR_OUT | LINEAR_IN | PUSH; COMPLETION_TYPE = 0).
4. **NI** header count `nr` at 0x0304 (DATA), followed by `nr` data words.
5. Advance the destination by nr×4 bytes and repeat.

Constraints:
- Mesa's comment at G/nvc0/nvc0_transfer.c:227 (repeated at G/nvc0/nvc0_surface.c:406): "must not be interrupted (trap on QUERY fence, 0x50 works however)". EXEC and the DATA stream must stay contiguous in the pushbuffer.
- Chunk limit: 2047 words = 8188 bytes per EXEC (G/nvc0/nvc0_transfer.c:213).
- Mesa reserves `nr + 9` dwords of pushbuffer space per chunk (G/nvc0/nvc0_transfer.c:215).
- Pattern fill uses the same sequence with a repeated pattern payload (`nvc0_clear_buffer_push_nvc0`, G/nvc0/nvc0_surface.c:372-419).
- Inline upload with LINE_COUNT > 1 or a non-pitch destination: UNVERIFIED (Mesa does not do it).

### 2.4 Linear buffer copy: `nvc0_m2mf_copy_linear` (G/nvc0/nvc0_transfer.c:280-316)

Per chunk of `bytes = min(size, 1<<17)` (128 KiB):
1. SQ count 2 at 0x0238: OFFSET_OUT hi, lo.
2. SQ count 2 at 0x030c: OFFSET_IN hi, lo.
3. SQ count 2 at 0x031c: LINE_LENGTH_IN = bytes; LINE_COUNT = 1.
4. SQ count 1 at 0x0300: EXEC = `0x100110` (QUERY_SHORT | LINEAR_IN | LINEAR_OUT).

PITCH_IN/OUT are not written for the single-line copy.

### 2.5 Rectangle copy: `nvc0_m2mf_transfer_rect` (G/nvc0/nvc0_transfer.c:14-107)

- Initial EXEC value is `1<<20`.
- Pitch-linear source:
  - PITCH_IN (0x314) = `src->width * cpp`.
  - The start offset is pre-advanced by `y*pitch + x*cpp`.
  - LINEAR_IN is set.
- Block-linear source: SQ count 5 at TILING_MODE_IN (0x204): tile_mode, width×cpp, height, depth, z.
- The destination is handled the same way: PITCH_OUT 0x318, TILING_MODE_OUT 0x220, LINEAR_OUT.
- Loop with `line_count = min(height, 2047)` lines per EXEC (G/nvc0/nvc0_transfer.c:70):

| Step | Header | Methods | Data |
|---|---|---|---|
| 1 | SQ 2 | OFFSET_IN | hi, lo |
| 2 | SQ 2 | OFFSET_OUT | hi, lo |
| 3 | SQ 2 (tiled side only) | TILING_POSITION_IN_X/Y or OUT_X/Y | x×cpp, y |
| 4 | SQ 2 | LINE_LENGTH_IN | nblocksx×cpp |
| 5 | – | LINE_COUNT | line_count (sent with step 4) |
| 6 | SQ 1 | EXEC | exec |

  For a linear side, the offset advances by line_count × pitch between iterations.
- Note on PITCH_IN: Mesa writes width×cpp but advances offsets by `pitch`. In Mesa's staging buffers the two are equal (G/nvc0/nvc0_transfer.c:433, 449-452).
  - That PITCH_IN/OUT must be the true byte stride between lines: UNVERIFIED as written by Mesa. The NV name and field (H/cl9039.h:345-349) support "pitch in bytes".

### 2.6 Semaphore / QUERY

- Mesa nvc0 never writes M2MF QUERY_ADDRESS/SEQUENCE and never uses COMPLETION_TYPE ≠ 0 (grep of G/nvc0/ finds only the header).
- Methods: SET_SEMAPHORE_A/B/C at 0x32c/0x330/0x334 [NV].
- RELEASE_SEMAPHORE (EXEC 13:12 = 2) with ONE_WORD (bit 20) writing the payload at the semaphore address: UNVERIFIED.

---------------------------------------------------------------------------

## 3. Textures: TIC (texture header) and TSC (sampler), Fermi 3D

### 3.1 Table placement and binding on 3D (subchannel 0)

- **txc BO:** 128 KiB in VRAM, 128 KiB alignment (G/nvc0/nvc0_screen.c:1096-1097).

| Region | Offset in txc | Entries | Entry size | Citation |
|---|---|---|---|---|
| TIC table | 0 | 2048 (`NVC0_TIC_MAX_ENTRIES`) | 32 B (8 words; `G80_TIC__SIZE` 0x20) | G/nvc0/nvc0_screen.h:14; G/nv50/g80_texture.xml.h:84 |
| TSC table | 65536 | 2048 (`NVC0_TSC_MAX_ENTRIES`) | 32 B (`G80_TSC__SIZE`) | G/nvc0/nvc0_screen.h:15; G/nv50/g80_texture.xml.h:358 |

- Entry address: TIC `n` is at `txc + n*32`; TSC `n` is at `txc + 65536 + n*32`.

| Method | Offset | Fields | Mesa value | Citation |
|---|---|---|---|---|
| TIC_ADDRESS_HIGH / LOW / LIMIT | 0x1574 / 0x1578 / 0x157c | NV: SET_TEX_HEADER_POOL_A/B/C, C = MAXIMUM_INDEX 21:0 | txc hi, lo, 2047 (SQ count 3) | G/nvc0/nvc0_screen.c:1101-1104; G/nvc0/nvc0_3d.xml.h:1230-1234; H/cl9097.h:2285-2292 |
| TSC_ADDRESS_HIGH / LOW / LIMIT | 0x155c / 0x1560 / 0x1564 | LOW__ALIGN 0x20; LIMIT__MAX 0x1fff; NV: SET_TEX_SAMPLER_POOL_A/B/C, MAXIMUM_INDEX 19:0 | (txc+65536) hi, lo, 2047 | G/nvc0/nvc0_screen.c:1114-1117; G/nvc0/nvc0_3d.xml.h:1218-1224; H/cl9097.h:2268-2275 |
| LINKED_TSC | 0x1234 | NV: SET_SAMPLER_BINDING 0:0, 0 INDEPENDENTLY, 1 VIA_HEADER_BINDING | 0 (separate TSC binding) | G/nvc0/nvc0_screen.c:1274-1275; G/nvc0/nvc0_3d.xml.h:900; H/cl9097.h:1563-1566 |
| TEX_LIMITS(s) | 0x2200+0x10·s | SAMPLERS_LOG2 3:0, TEXTURES_LOG2 7:4 | 0x54 = 16 samplers, 32 textures (Fermi only) | G/nvc0/nvc0_screen.c:1249-1251; G/nvc0/nvc0_3d.xml.h:1802-1812 |
| TEX_MISC | 0x1664 | SEAMLESS_CUBE_MAP 0x4 | IMMD 0 | G/nvc0/nvc0_screen.c:1008-1009; G/nvc0/nvc0_3d.xml.h:1408-1410 |
| BIND_TSC(s) | 0x2400+0x20·s | ACTIVE bit0; SAMPLER slot 11:4; TSC index 24:12 | `(tsc_id<<12) \| (slot<<4) \| 1`; unbind = `(slot<<4)` | G/nvc0/nvc0_tex.c:650, 636; G/nvc0/nvc0_3d.xml.h:1838-1845; H/cl9097.h:3612-3617 |
| BIND_TIC(s) | 0x2404+0x20·s | ACTIVE bit0; TEXTURE slot 8:1; TIC index 30:9 | `(tic_id<<9) \| (slot<<1) \| 1`; unbind = `(slot<<1)` | G/nvc0/nvc0_tex.c:522, 493; G/nvc0/nvc0_3d.xml.h:1847-1854; H/cl9097.h:3619-3624 |
| TSC_FLUSH | 0x1330 | SPECIFIC bit0; ENTRY 25:4 (NV: INVALIDATE_SAMPLER_CACHE, LINES 0:0 ALL / ONE, TAG 25:4) | 0 (invalidate all) | G/nvc0/nvc0_tex.c:731-733; G/nvc0/nvc0_3d.xml.h:990-993; H/cl9097.h:1739-1743 |
| TIC_FLUSH | 0x1334 | same layout (NV: INVALIDATE_TEXTURE_HEADER_CACHE) | 0 | G/nvc0/nvc0_tex.c:609-611; G/nvc0/nvc0_3d.xml.h:995-998; H/cl9097.h:1745-1749 |
| TEX_CACHE_CTL | 0x1338 | UNK0 2:0, ENTRY 25:4 (NV: INVALIDATE_TEXTURE_DATA_CACHE, LINES 0:0, LEVELS 2:1 (0 L1_ONLY), TAG 25:4) | `(tic_id<<4) \| 1`, sent when a bound texture was written by the GPU | G/nvc0/nvc0_tex.c:507-513; G/nvc0/nvc0_3d.xml.h:1000-1005; H/cl9097.h:1751-1757 |

- `s` is the shader stage: 0 VS, 1 TCS, 2 TES, 3 GS, 4 FS (G/nvc0/nvc0_context.h:296-304).
  - Compute (s=5) uses `NVC0_CP(BIND_TIC/BIND_TSC)` instead (G/nvc0/nvc0_tex.c:535-536, 671-672).
- BIND_TIC and BIND_TSC take any number of words through one **NI** header (`BEGIN_NIC0(..., n)` followed by n command words; G/nvc0/nvc0_tex.c:534-539, 670-675).
- Mesa always keeps TSC slot 0 bound, because TXF uses sampler 0 in unlinked mode. Any initialised sampler works there (G/nvc0/nvc0_tex.c:657-668).
  - `nvc0_upload_tsc0` writes an entry `{ G80_TSC_0_SRGB_CONVERSION, 0, ... }` at txc+65536, then TSC_FLUSH 0 (G/nvc0/nvc0_tex.c:741-751).

**Uploading entries:**
- On Fermi both TIC and TSC entries are written with `nvc0_m2mf_push_linear`, i.e. 8 inline words per entry using the 2.3 sequence:
  - TIC: G/nvc0/nvc0_tex.c:502-504 (`push_data` = `nvc0_m2mf_push_linear` per G/nvc0/nvc0_transfer.c:620-622).
  - TSC: G/nvc0/nvc0_tex.c:643-645.
- After uploading, Mesa sends TIC_FLUSH 0 / TSC_FLUSH 0 once per validation pass, followed by the BIND words.
- Ordering between the M2MF write and the 3D flush relies on in-order channel execution. Mesa inserts no explicit wait.
- Entry allocation is round-robin with a lock bitmap (G/nvc0/nvc0_screen.c:1314-1340).

### 3.2 TIC entry, pitch-linear 2D (`gf100_create_texture_view`, linear branch)

Bitfields: G/nv50/g80_texture.xml.h:84-356 (NV equivalents in H/cl9097tex.h:33-254). Linear branch: G/nvc0/nvc0_tex.c:308-365.

| Word | Bits | Field | Value for linear 2D | Citation |
|---|---|---|---|---|
| 0 | 5:0 | COMPONENTS_SIZES | per format (table below) | nvc0_tex.c:315, 321 |
| 0 | 8:6 / 11:9 / 14:12 / 17:15 | R / G / B / A_DATA_TYPE | 2 = UNORM (`G80_TIC_TYPE_UNORM`, G/nv50/g80_defs.xml.h:91) | nvc0_tex.c:322-325 |
| 0 | 20:18 / 23:21 / 26:24 / 29:27 | X / Y / Z / W_SOURCE | 0 ZERO, 2 R, 3 G, 4 B, 5 A, 6 ONE_INT, 7 ONE_FLOAT (G/nv50/g80_defs.xml.h:83-89; H/cl9097tex.h:124-131) | nvc0_tex.c:317-329 |
| 0 | 30 / 31 | PACK_COMPONENTS / reserved (GK20A ext) | 0 | nvc0_tex.c:330 (format bit 0x40 only) |
| 1 | 31:0 | OFFSET_LOWER | VA[31:0] | nvc0_tex.c:362 |
| 2 | 7:0 | OFFSET_UPPER | VA[39:32] | nvc0_tex.c:363 |
| 2 | 10 | SRGB_CONVERSION | 0 for UNORM | nvc0_tex.c:336-337 |
| 2 | 12 | LOD_ANISO_QUALITY_2 | 1 (`0x1000`) | nvc0_tex.c:334 |
| 2 | 17:14 | TEXTURE_TYPE | 7 = TWO_D_NO_MIPMAP (`0x1c000`) | nvc0_tex.c:355; G/nv50/g80_texture.xml.h:210; H/cl9097tex.h:173 |
| 2 | 18 | LAYOUT | 1 = PITCH (`0x40000`) | nvc0_tex.c:355; G/nv50/g80_texture.xml.h:215 |
| 2 | 27:19 | GOBS_PER_BLOCK_* | 0 | – |
| 2 | 30 | BORDER_SOURCE | 1 = COLOR (`0x40000000`) | nvc0_tex.c:334 |
| 2 | 31 | NORMALIZED_COORDS | 1 unless RECT/BUFFER target (`NV50_TEXVIEW_SCALED_COORDS`) | nvc0_tex.c:339-340, 58-59 |
| 3 | 19:0 | PITCH | `level[0].pitch` in bytes (max 0xFFFFF) | nvc0_tex.c:356; G/nv50/g80_texture.xml.h:255 |
| 3 | 31:20 | aniso/quality fields | 0 | nvc0_tex.c:356 |
| 4 | 29:0 | WIDTH | width0 (pixels) | nvc0_tex.c:357 |
| 4 | 31 | USE_TEXTURE_HEADER_VERSION2 | 0 (version-1 header) | nvc0_tex.c:357; H/cl9097tex.h:222 |
| 5 | 15:0 | HEIGHT | height0 | nvc0_tex.c:358 |
| 5 | 27:16 | DEPTH | 1 | nvc0_tex.c:358 |
| 5 | 31:28 | MAP_MIP_LEVEL / MAX_MIP_LEVEL | 0 | nvc0_tex.c:358 |
| 6 | all | TRILIN_OPT / LOD_BIAS / ANISO | 0 | nvc0_tex.c:360-361 |
| 7 | all | v1 header: COLOR_KEY_VALUE | 0 | nvc0_tex.c:360-361; H/cl9097tex.h:254 |

So for a normalised, non-sRGB linear 2D texture: `word2 = 0xC005D000 | VA[39:32]`, `word3 = pitch`, `word4 = width`, `word5 = 0x00010000 | height`, `word6 = word7 = 0`.

Per-format word 0, identity view swizzle (`nv50_tic_swizzle` maps PIPE_SWIZZLE_X..W to `fmt->tic.src_x..w`; G/nvc0/nvc0_tex.c:35-49):

| Pipe format | COMPONENTS_SIZES | Sources X, Y, Z, W | Word 0 | Format table entry |
|---|---|---|---|---|
| B8G8R8A8_UNORM (bytes B,G,R,A; ARGB8888 LE) | A8B8G8R8 = 0x08 | B, G, R, A (4, 3, 2, 5) | `0x2A712488` | G/nv50/nv50_formats.c:126 |
| B5G6R5_UNORM | B5G6R5 = 0x15 | B, G, R, ONE_FLOAT (4, 3, 2, 7) | `0x3A712495` | G/nv50/nv50_formats.c:148 (F3 macro forces W=ONE_FLOAT, line 102-103) |
| B5G5R5A1_UNORM | A1B5G5R5 = 0x14 | B, G, R, A | `0x2A712494` | G/nv50/nv50_formats.c:149 |
| B4G4R4A4_UNORM | A4B4G4R4 = 0x12 | B, G, R, A | `0x2A712492` | G/nv50/nv50_formats.c:151 (texture-only; rt = NONE, so not a 2D/RT format) |

- Component size enum values: G/nv50/g80_texture.xml.h:114-124; H/cl9097tex.h:40-49.
- Table macro layout: `SF(c, pf, rt, r, g, b, a, t0..t3, sz, usage)` → struct `{rt, {format, type_r..a, src_x..w}, usage}` (G/nv50/nv50_formats.c:71-84; G/nvc0/nvc0_screen.h:160-174).
- Gallium channel order for these formats is B, G, R(, A) listed first (G/../../../util/format/u_format.yaml:50-55, 188-193, 244-249, 281-286). The bit-position convention behind that list is UNVERIFIED here.

**Mipmaps with pitch layout: not supported by Mesa.**
- Linear layout is rejected when `last_level > 0`, `depth0 > 1`, `array_size > 1`, multisampled, or depth/stencil (G/nv50/nv50_miptree.c:237-243).
- The TIC comment says "must be 2D texture without mip maps" and uses TEXTURE_TYPE TWO_D_NO_MIPMAP (G/nvc0/nvc0_tex.c:354-355).
- H/cl9097tex.h has no comment on pitch + mip. A hardware rule forbidding it: UNVERIFIED. Treat pitch textures as single-level only.

### 3.3 TIC entry, block-linear (needed for mipmaps) (G/nvc0/nvc0_tex.c:367-437)

| Word | Value | Citation |
|---|---|---|
| 0 | as in 3.2 | – |
| 1, 2[7:0] | VA (base of level 0 + first_layer × layer_stride for arrays) | nvc0_tex.c:373-379 |
| 2 | `0x1000 \| BORDER_SOURCE_COLOR \| NORMALIZED \| TEXTURE_TYPE` (TWO_D = `0x4000`; arrays `0x14000`; cube `0xc000`) | nvc0_tex.c:381-410 |
| 2 | LAYOUT = 0 | – |
| 2 | GOBS_PER_BLOCK_HEIGHT 24:22 = `tile_mode[7:4]` | nvc0_tex.c:367-369 |
| 2 | GOBS_PER_BLOCK_DEPTH 27:25 = `tile_mode[11:8]` | nvc0_tex.c:367-369 |
| 2 | GOBS_PER_BLOCK_WIDTH 21:19 = 0 | – |
| 3 | `0x00300000` (LOD_ANISO_QUALITY_HIGH \| LOD_ISO_QUALITY_HIGH; 8×MSAA filter uses 0x20000000) | nvc0_tex.c:412; G/nv50/g80_texture.xml.h:257-264 |
| 4 | `(1<<31) \| width`: USE_TEXTURE_HEADER_VERSION2 = 1 | nvc0_tex.c:422; H/cl9097tex.h:222 |
| 5 | `height \| depth<<16 \| last_level<<28` (MAX_MIP_LEVEL 31:28) | nvc0_tex.c:424-426 |
| 6 | `0x03000000` (ANISO_FINE_SPREAD_FUNC = TWO, ANISO_COARSE_SPREAD_FUNC = ONE) | nvc0_tex.c:428-432; G/nv50/g80_texture.xml.h:300-311 |
| 7 (v2) | `view.last_level<<4 \| view.first_level` (RES_VIEW_MAX/MIN_MIP_LEVEL 7:4 / 3:0) \| `ms_mode<<12` | nvc0_tex.c:434-435; G/nv50/g80_texture.xml.h:333-340; H/cl9097tex.h:482-486 |
| 7 (v2) | MIN_LOD_CLAMP 27:16 = 0 | – |

Block-linear memory layout:
- Memory kind (PTE storage type) for colour textures on Fermi: **0xFE**, uncompressed, any bpp of 8/16/32/64/128 (G/nvc0/nvc0_miptree.c:134-175).
- GOB = 64 B × 8 rows (G/nvc0/nvc0_resource.h:18-20).
- `tile_mode = (log2 GOBs Y) << 4`, chosen by height per level (G/nv50/nv50_miptree.c:37-43; G/nvc0/nvc0_miptree.c:273-303).
- Per level: `pitch = align(nbx*cpp, 64)`; `size = pitch * align(nby, 8 << y)`. Levels are placed back to back starting at offset 0 (G/nvc0/nvc0_miptree.c:279-298).
- Mesa recomputes tile_mode per level; TIC uses `level[0].tile_mode`.
- Swizzle inside a GOB (byte addressing within the 64×8 block): not described in Mesa. UNVERIFIED. The CPU must upload through M2MF or 2D with a block-linear destination (2.5 / 1.2) instead of writing directly.

### 3.4 TSC entry (`nv50_sampler_state_create`, used by nvc0 per G/nvc0/nvc0_state.c:1422)

Code: G/nv50/nv50_state.c:483-588. Bitfields: G/nv50/g80_texture.xml.h:358-453 (NV: H/cl9097tex.h:506-596).

| Word | Bits | Field | Values | Citation |
|---|---|---|---|---|
| 0 | 2:0 / 5:3 / 8:6 | ADDRESS_U / V / P (wrap S/T/R) | WRAP 0, MIRROR 1, CLAMP_TO_EDGE 2, BORDER 3, CLAMP_OGL 4, MIRROR_ONCE_CLAMP_TO_EDGE 5, MIRROR_ONCE_BORDER 6, MIRROR_ONCE_CLAMP_OGL 7 | nv50_state.c:457-495; g80_texture.xml.h:76-83 |
| 0 | 9 | DEPTH_COMPARE | 0 (compare off) | nv50_state.c:561-565 |
| 0 | 12:10 | DEPTH_COMPARE_FUNC | 0 | – |
| 0 | 13 | SRGB_CONVERSION | always 1 (Mesa base `0x00026000`) | nv50_state.c:492 |
| 0 | 16:14 / 19:17 | FONT_FILTER_WIDTH / HEIGHT | 1 / 1 (also part of `0x00026000`) | nv50_state.c:492; g80_texture.xml.h:378-381 |
| 0 | 22:20 | MAX_ANISOTROPY | ≥16 → 7; ≥12 → 6; otherwise `max_aniso >> 1` (1:1 → 0) | nv50_state.c:546-552 |
| 1 | 1:0 | MAG_FILTER | NEAREST 1, LINEAR 2 | nv50_state.c:497-505; g80_texture.xml.h:394-397 |
| 1 | 5:4 | MIN_FILTER | NEAREST 1 (`0x10`), LINEAR 2 (`0x20`) | nv50_state.c:507-515 |
| 1 | 7:6 | MIP_FILTER | NONE 1 (`0x40`), NEAREST 2 (`0x80`), LINEAR 3 (`0xc0`) | nv50_state.c:517-528 |
| 1 | 24:12 | MIP_LOD_BIAS | `(int)(clamp(bias, -16, 15) * 256) & 0x1fff` (signed 5.8) | nv50_state.c:567-568 |
| 1 | 30:26 | TRILIN_OPT | aniso ≥4 → 6; ≥2 → 4; otherwise 0 | nv50_state.c:554-558 |
| 2 | 11:0 | MIN_LOD_CLAMP | `(int)(clamp(min_lod, 0, 15) * 256) & 0xfff` (4.8) | nv50_state.c:570-573 |
| 2 | 23:12 | MAX_LOD_CLAMP | `(int)(clamp(max_lod, 0, 15) * 256) & 0xfff` | nv50_state.c:570-573 |
| 2 | 31:24 | SRGB_BORDER_COLOR_R | linear→sRGB 8-bit of border.r | nv50_state.c:575-576 |
| 3 | 19:12 / 27:20 | SRGB_BORDER_COLOR_G / B | as above | nv50_state.c:577-580 |
| 4-7 | 31:0 | BORDER_COLOR_R / G / B / A | IEEE float bits | nv50_state.c:582-585 |

Example: nearest/nearest, no mip, CLAMP_TO_EDGE on all axes, 1:1 aniso, no bias, LOD clamp 0..15, black border:
- `w0 = 0x00026000 | 2 | 2<<3 | 2<<6 = 0x00026092`
- `w1 = 0x00000051`
- `w2 = 0x00F00000`
- `w3..w7 = 0`

For a linear (no-mip) texture, use MIP_FILTER NONE. Hardware behaviour of a pitch TIC with MIP_FILTER ≠ NONE: UNVERIFIED.

---------------------------------------------------------------------------

## UNVERIFIED items (summary)

1. Pushbuffer method count above 2047 on GF100 (the field allows 8191).
2. Whether SET_OBJECT alone binds a class without the host-side object creation Mesa does through the kernel.
3. Per-format legality of 2D DST/SRC formats in pitch-linear mode; hardware minimum 2D pitch; 256 B base-address alignment.
4. 2D solid fill (RENDER_SOLID_PRIM): the whole sequence, rect vertex semantics (2 points, inclusive/exclusive), `*_POINT_Y` as the emit trigger, colour packing for Y16/Y32, and the use of DRAW_COLOR_LONG.
5. 2D blit overlap correctness with SAFE_OVERLAP=1 and DIRECTION=HW_DECIDES.
6. SIFC 1bpp: whole sequence, bit order (LE_M1 vs CGA6_M1), line pack/wrap semantics, BIG_ENDIAN_CONTROL default, data word count, and whether SIFC_DST_Y_INT is the trigger.
7. Pitch-linear (non-block-linear) 3D ZETA on GF100.
8. M2MF: inline uploads with LINE_COUNT > 1; PITCH_IN/OUT as true stride (Mesa writes width×cpp); semaphore release via COMPLETION_TYPE=2 + QUERY_SHORT.
9. A hardware rule (not just Mesa policy) forbidding mipmapped pitch TICs; behaviour of MIP_FILTER ≠ NONE on a pitch TIC.
10. Block-linear in-GOB swizzle (not described in Mesa).
11. Bit-position convention behind gallium's B,G,R channel lists in u_format.yaml.

---

# Part S: shaders (SM20 encoder, SPH, built-in programs and their binding)

Implementation: `gpu/drivers/nv-fermi/sm20.h` / `sm20.cc` (namespace `fb::nvf`).
Citation prefixes: `E:` = `src/gallium/drivers/nouveau/codegen/nv50_ir_emit_nvc0.cpp`,
`P:` = `nvc0/nvc0_program.c`, `S:` = `nvc0/nvc0_shader_state.c`, `NAK:` = `src/nouveau/compiler/nak/sm20.rs`
(second source, used for cross-checking only).

## S.1 Instruction word layout (64 bit, written as low dword then high dword)

| Bits | Field | Source |
|---|---|---|
| 0..2 | unit (0 float, 2 imm32, 4 move, 6 tex/attr, 7 flow) | E:394 opcode constants; NAK:226 `set_opcode` |
| 5..9 | modifiers (sat 5, abs b 6, abs a 7, neg b 8, neg a 9). Flow ops and MOV put the CC/lane mask 0xf here | E:235 `emitNegAbs12`; E:1493 |
| 10..12, 13 | guard predicate, negate. 7 = PT gives 0x1c00 | E:281 `emitPredicate` |
| 14..19 | dst GPR (63 = RZ) | E:197 `defId` |
| 20..25 | src a GPR | E:394 `emitForm_A` |
| 26..31 | src b GPR | E:394 |
| 26..41, 42..45 | c[bank][byte offset] of src b (or of src c, see bit 47) | E:312 `setAddress16`; E:410 |
| 26..45 | 20-bit float immediate = imm32 >> 12; the low 12 bits must be 0 | E:334 `setImmediate` |
| 26..57 | 32-bit immediate (LIMM) for units 2 FADD/FMUL/MOV | E:334 |
| 46..47 | src b kind: 0 GPR, 1 c[] (b), 2 c[] (c, then b moves to 49..54), 3 imm | E:409-415 |
| 49..54 | src c GPR | E:424 |
| 58..63 | opcode | E: constant high words |

The guide constants used (high word / low word as in Mesa, with PT predicate 0x1c00 added):

| Encoder | Mesa constant | Function |
|---|---|---|
| `fadd` | `0x50000000_00000000`; LIMM `0x28000000_00000002`; sat bit 49 | E:666 `emitFADD` |
| `fmul` | `0x58000000_00000000`; neg bit 57; LIMM `0x30000000_00000002`; sat bit 5 | E:592 `emitFMUL` |
| `ffma` | `0x30000000_00000000`; neg(a*b) bit 9, neg c bit 8, sat bit 5 | E:537 `emitFMAD` |
| `mufu` | `0xc8000000_00000000` + subop << 26 (0 cos, 1 sin, 2 ex2, 3 lg2, 4 rcp, 5 rsq) | E:996 `emitSFnOp`, E:2808 |
| `fsetp` | `0x200e0000_00000000`: pdst bits 17..19, second pdst PT at 14, combine PT at 49, cc at 55 | E:1167 `emitSET`, E:243 `emitCondCode` |
| `mov` | `0x28000000_000001e4` (GPR/c[]); `0x18000000_000001e2` (imm32) | E:2021 `emitMOV` |
| `ald` | `0x06000000_00000006`, offset in the high word, (comps-1) << 5, srcs RZ | E:1650 `emitVFETCH` |
| `ast` | `0x0a000000_00000006`, offset in the high word, data GPR at 26, RZ at 20 and 49 | E:1670 `emitEXPORT` |
| `ipa` | `0xc0000000_00000000`, offset in hi[15:0], mode << 6 (0 linear, 1 perspective, 2 flat), w GPR at 26 (RZ if not perspective), RZ at 20, 0x3f at 49 | E:1759 `emitINTERP`, E:1725 |
| `tex` | `0x80000000_00000006`, p-mode 0x100, TIC idx hi[7:0], TSC idx hi[12:8], mask << 46, (dim-1) << 52, coords GPR at 20, RZ at 26 | E:1321 `emitTEX` |
| `kil` | `0x98000000_000001e7` | E:1473 |
| `exit` | `0x80000000_000001e7` | E:1471 |
| `nop` | `0x40000000_000001e4` | E:529 |

Cross-checks: `exit()` gives `0x8000000000001de7` and `nop()` gives `0x4000000000001de4`. `mov(R1, c[1][0x100])`
gives `0x2800440400005de4`, the well-known sm_20 stack-pointer setup word. All three are `static_assert`ed in the
host test.

The difference between the two sources: Mesa's `ald`/`ast` high words `0x06000000`/`0x0a000000` set bit 57. NAK's
`OpALd`/`OpASt` (NAK:2597/2622) leave bit 57 clear. The encoder follows Mesa. **UNVERIFIED** what bit 57 means.
The flow sources of MUFU also differ: Mesa abs = bit 7, neg = bit 9 (E:1011-1012), NAK abs = 6, neg = 8 (NAK:785). The
built-in shaders never use MUFU modifiers.

Fermi needs no TEXBAR and no scheduling words. `needTexBar` only applies from chipset 0xe0 on
(`codegen/nv50_ir_lowering_nvc0.cpp:379`), and `hasSWSched` only for 0xe4..0x13f
(`codegen/nv50_ir_target_nvc0.cpp:33`).

Register tuples (ALD/AST .64/.128, TEX dst, TEX coords) are allocated aligned to 2 or 4 by the built-in
`Regs` allocator. That matches Mesa RA behaviour for vector values. The exact hardware alignment requirement
is **UNVERIFIED**.

## S.2 Shader program header (SPH), 20 words = 0x50 bytes (P:19 `GF100_SHADER_HEADER_SIZE`)

Field names come from the NVIDIA header `src/nouveau/headers/nvidia/classes/cla097sph.h` (SPHV3).

VP (`sph_vp`, P:284 `nvc0_vp_gen_header` + P:217 `nvc0_vtgp_gen_header`):

| Word | Value | Meaning |
|---|---|---|
| 0 | `0x20061 \| (1 << 10)` | SPH_TYPE=1 (VTG), VERSION=3, SHADER_TYPE=1 (vertex), SASS_VERSION=1 (P:286) |
| 1 | `0` (or the l[] size aligned to 16 with hdr[0] bit 26, if local memory is used; P:695-699) | built-ins use no local memory |
| 4 | `0xff000` | STORE_REQ_START=0xff, STORE_REQ_END=0 (P:287) |
| 5.. | bit `a` of hdr[5 + a/32], a = input attribute dword address / 4 | IMAP. Vertex attribute i comp c = a[0x80 + 16i + 4c] (P:227, input slots P:96-115) |
| 13.. | bit `a` of hdr[13 + a/32], a = output dword address / 4 - 0x10 | OMAP: position 0x70..0x7c gives hdr[13] bits 12..15, generic j comp c = a[0x80+16j+4c] (P:239) |

FP (`sph_fp`, P:438 `nvc0_fp_gen_header`):

| Word | Value | Meaning |
|---|---|---|
| 0 | `0x20062 \| (5 << 10)` + `0x8000` if it kills + `0x4000` to broadcast color0 | SPH_TYPE=2 (PS), SHADER_TYPE=5, KILLS_PIXELS, MRT_ENABLE (P:443-449) |
| 5 | `0x80000000` always (position.w read; "trap if FRAG_COORD_UMASK.w = 0"), plus bit 30 if a[0x78] (z) is read | P:444, P:470 |
| 4.. | 2 bits per input component at bit `a = (addr/4)*2` of hdr[4 + a/32]: 1 flat, 2 perspective, 3 linear | P:482, modes P:422-424 |
| 18 | `0xf << 4*rt` per color output (r0..r3 = RT0 rgba) | P:492; hdr[18] = 0xf if there are no outputs (P:500) |
| 19 | bit 1 = writes depth (and ZCULL_TEST_MASK flags 0x11) | P:453 |

## S.3 Built-in program conventions

Vertex buffer (converted by the driver from every ABI vertex type). It is the same 32/40-byte layout as
`GpuWarpVtx1F`/`GpuWarpVtx2F`:

| VERTEX_ATTRIB_FORMAT idx | content | type |
|---|---|---|
| 0 `kAttrPos` | x_screen, y_screen, z (0..1), rhw | 4 x f32 |
| 1 `kAttrColor0` | diffuse 0xAARRGGBB | 4 x u8 UNORM with BGRA swizzle |
| 2 `kAttrColor1` | specular 0xAARRGGBB | 4 x u8 UNORM with BGRA swizzle |
| 3 `kAttrTex0` | u0, v0 | 2 x f32 |
| 4 `kAttrTex1` | u1, v1 | 2 x f32 |

Driver conversion: 16.16 values (u, v, q) are divided by 65536. rhw = q, or 1.0 if q == 0 (same as
`amd-r600/driver.cc` `r600_hw_draw_tex_tris`). z16 is divided by 65535. ABI 0x00RRGGBB colors without alpha must
be ORed with 0xFF000000.

VP (`nvf_build_vp`): `w = rcp(rhw)`, `clip.xyz = (pos.xyz * c0[0x00] + c0[0x10]) * w`, `clip.w = w`. It then copies
color0 to generic 0, color1 to generic 1, tex0 to generic 2 and tex1 to generic 3.
The viewport transform (VIEWPORT_TRANSFORM_EN = 1, Part A §3.1) divides by w and maps NDC to the window. The driver
chooses scale/offset so that `ndc = pos * scale + offset` inverts the viewport. Recommended values for a W x H target:
- VIEWPORT_SCALE = (W/2, H/2, 1) and VIEWPORT_TRANSLATE = (W/2, H/2, 0), with DEPTH_RANGE 0..1.
- SCREEN_Y_CONTROL = 0, which keeps the init default of window origin upper-left with no flip (Part A §3.4).
- c0 scale = (2/W, 2/H, 1) and offset = (-1, -1, 0).

The viewport is then a plain linear map in window space: y = 0 is the top row, the same as the ABI screen
coordinates. That Y direction is **UNVERIFIED** on hardware (Part A §3.1); if the image is flipped, negate scale.y
and offset.y.

z_win = z, with z in [0, 1] inside the clip volume because 0 <= z*w <= w. VIEW_VOLUME_CLIP_CTRL = 0x2 has no XY
frustum clip (Part A §3.4), and the client has already clipped to the screen.
Pixel centres: PIXEL_CENTER_INTEGER = 0 gives GL half-integer centres (Part A §4). The driver adds no offset;
integer ABI coordinates are pixel corners, the same as in GL.

Perspective correctness: the hardware interpolates varying/w. The FP gets `w = rcp(ipa.linear a[0x7c])`, which is
Mesa's FP prologue (`codegen/nv50_ir_from_nir.cpp:1516-1518`, `nv50_ir_lowering_nvc0.cpp:2993-3001`). Each
varying is then read with a perspective IPA multiplied by w. So u, v must be passed **undivided**, and rhw = q
drives the correction.

FP (`nvf_build_fp`):
1. Prologue as above, then color0 (generic 0) goes into r0..r3, the output registers (`nvc0_fp_assign_output_slots`
   P:136).
2. For each texture t, uv = generic 2+t and `TEX texel_t = tex2d(TIC slot t, TSC slot t)`.
3. env0 (texel0 with color) and then env1 (texel1 with the previous result):
   - MODULATE: rgba *= T.
   - MODULATE2X: rgb = sat(2*rgb*T.rgb) and a *= T.a.
   - ADD: rgb = sat(rgb + T.rgb) and a *= T.a.
   - REPLACE: rgba = T.
   - DECAL: rgb = rgb + T.a*(T.rgb - rgb) and a is kept.
4. Color sum: rgb = sat(rgb + generic1.rgb).
5. Fog (linear): f = sat((c0[0x30] - c) * c0[0x34]) and rgb = fog + f*(rgb - fog), with fog = c0[0x20]. The fog
   coordinate c is the fragment w (`FogSrc::kW`, eye distance for perspective input) or the window z a[0x78]
   (`FogSrc::kZ`).
6. Optional shader alpha kill: `FSETP.cmp P0, r3, c0[0x38]; @P0 KIL`. Fermi has a fixed-function alpha test
   (Part A §4.3), so this is only a fallback.

Constant buffer c0 (256 bytes, bound to stage 0 (VP) and stage 4 (FP) with CB_BIND index 0):

| Offset | Content |
|---|---|
| 0x00 | vec4 VP scale (x, y, z, -) |
| 0x10 | vec4 VP offset |
| 0x20 | vec4 fog color (r, g, b, -) as float 0..1 |
| 0x30 | fog end |
| 0x34 | 1 / (fog end - fog start) |
| 0x38 | alpha kill reference (0..1) |

The ABI `k3dSetFog` only carries enable + rgb, so the driver must pick start/end. For example, use the start/end
convention the other drivers use for z or w. That choice is not fixed by the ABI.

Code size: VP <= 21 instructions, and the largest FP (2 tex, color sum, fog, kill) is 40 instructions. With the
20-word SPH, `kMaxProgramWords` (212) is enough. GPR counts: VP 16, largest FP 25, minimum 4
(P:681 `MAX2(4, maxGPR + 1)`).

## S.4 Upload and binding (3D class, subchannel 0)

| Step | Method (offset) | Value | Source |
|---|---|---|---|
| code segment base | CODE_ADDRESS_HIGH/LOW (0x1608/0x160c) | VA of the code area (one-time, Part A §1.2) | nvc0_3d.xml.h:1343-1345 |
| placement | — | program block = SPH (0x50 bytes) + code at a byte offset `off` from CODE_ADDRESS. `off` must be 0x40-aligned. Mesa also rounds the size up to 0x40 | P:776-779 |
| upload | M2MF inline / CPU write | SPH at off, code at off+0x50. Mesa pushes them as two `push_data` calls | P:853-858 |
| before overwriting code that may still be in use | SERIALIZE (0x0110, NV50_GRAPH_SERIALIZE, nv_object.xml.h:284, nvc0_winsys.h:62) | 0 | P:895 |
| after upload | MEM_BARRIER (0x21c) | 0x1011 (code/const cache invalidate) | P:944-945 |
| VP | SP_SELECT(1) (0x2040) | 0x11 (enable, VP_B) | S:95-96 |
|  | SP_START_ID(1) (0x2044) | off | S:72-75 `nvc0_program_sp_start_id` |
|  | SP_GPR_ALLOC(1) (0x204c) | `Built::gprs` | S:98-99 |
| FP | SP_SELECT(5) (0x2140) | 0x51 (enable, FP) | S:183-184 |
|  | SP_START_ID(5) (0x2144) | off | S:72-75 |
|  | SP_GPR_ALLOC(5) (0x214c) | `Built::gprs` | S:186-187 |
|  | 0x0360 (2 words) | 0x20164010, 0x20 (unknown meaning, **UNVERIFIED**) | S:189-191 |
|  | ZCULL_TEST_MASK (0x196c) | 0 (0x11 only if the FP writes depth) | S:192-193, P:453-454 |
| TCP off | SP_SELECT(2) (0x2080) | 0x20. Mesa also sets SP_START_ID(2) to an empty TCP program (`nvc0_program_init_tcp_empty`). Whether a valid start id is needed while it is disabled is **UNVERIFIED** | S:217-219 |
| TEP / GP off | MACRO_TEP_SELECT 0x30 / MACRO_GP_SELECT 0x40 (MME macros). Direct form: SP_SELECT(3)=0x30, SP_SELECT(4)=0x40 + 0x02ec=0x60 (Part A §1.7) | | S:241-242, S:261-262 |
| constants | CB_SIZE (0x2380), CB_ADDRESS_HIGH/LOW (0x2384/0x2388) | 0x100, VA of c0 | nvc0_screen.c:755-759 |
|  | CB_BIND(0) (0x2410) and CB_BIND(4) (0x2490) | `(0 << 4) \| 1` (index 0, valid) | nvc0_screen.c:761 |
|  | CB_POS (0x238c) + data (non-incrementing `1IC` header) | byte offset, then the words | nvc0_transfer.c:576-610 (`nvc0_cb_bo_push`) |
| textures | BIND_TIC(4) (0x2484) / BIND_TSC(4) (0x2480) | see Part B §3 (texture slot t = TIC slot t used by the TEX instruction, sampler slot t = TSC slot t) | nvc0_tex.c:538, 674 |

Stage numbering: SP_* uses 6 program slots (0 VP_A, 1 VP_B, 2 TCP, 3 TEP, 4 GP, 5 FP). CB_BIND, BIND_TIC and BIND_TSC
use 5 stages (0 VP, 1 TCP, 2 TEP, 3 GP, 4 FP) (nvc0_3d.xml.h:1771-1893).
