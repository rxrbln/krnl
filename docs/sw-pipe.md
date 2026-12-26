# Software pipe

Copyright (C) 2026 René Rebe <rene@exactco.de>

The shared software renderer of gpu-srv and the drivers (`gpu/core/util/sw_*`); [the 3D interface](gpu-3d-interface.md#software-pipe)
describes how it draws.

## Conformance

Results follow GL 4.6 and Vulkan 1.3 as docs/coding-style.md asks; each deviation kept is listed with its reason and
what a fix would cost.

### Gate for reference changes

The software pipe, the shader interpreter and JIT and gpu-srv are the reference of the driver host tests: a change of
them is gated by scripts/ref-gate.sh on the base and on the change, and both summaries are diffed with
`scripts/ref-gate.sh --diff base.txt change.txt`. It finds the rigs itself (driver and gpu-srv runners that build the
software pipe, the host tests of tests/host/run_tests.sh linking it, tnl_jit_test), runs them one after another with
nice and JOBS (default 4) compiles each, and writes one line per rig run: status, checks, failures, pixels that differ or are
apart. A rig without a summary line is an ERROR. Seeds and scene counts beyond the defaults are in its override
table; `--quick` runs one seed each with fewer scenes, `--list` shows the runs, patterns select rigs.

### Fragments, textures and pixels

Audited against GL 4.6 core and compatibility (GL 2.1 for fixed function) and Vulkan 1.3 where libvk shares the code;
tests/host/swpipe-test/frag_conf.inc and tests/host/gl-glsl-test/conf_tests.inc check the results from the spec text.
Conformant without change: rgb9e5 and r11g11b10 packing, unorm and snorm conversions, sRGB decode and encode
(section 17.3.7), BC1 to BC3 decoding, depth clamping (section 17.3.4), stencil with fewer bits and the clamped
reference, front facing of points and lines, cube face selection, the clamped shadow reference of fixed-point depth,
array layer rounding, the GL_CLAMP wrap mode and magnification at λ ≤ 0 (GL 4.6 compatibility has no switch point
c, the c = 0.5 of GL 2.1 is gone). Out-of-range border colours of fixed-point textures are not clamped:
their result is undefined (section 8.14.2). libGL's CPU pixel paths (TexImage, ReadPixels, GetTexImage,
CopyPixels, pixel store and transfer) keep no deviation.
The native ROP code (sw_pipe_rast_jit: colour, depth, vertex fetch and 2D texel paths) rounds float and unorm
conversions exactly as the interpreter, in float arithmetic without doubles; tests/host/swpipe-test/jit_conv.inc
compares both bit for bit. The alpha test compares in the fixed point of the draw buffer (compatibility section
17.3.2) with m = max(alpha bits, 8) bits: m has only the lower bound 2, and 8 bits are what common hardware compares
in, also for targets without alpha such as 565.
Results are the same on every ISA: the GPU core objects (gpu_*, also in the host test builds) compile with
-ffp-contract=off and the JIT compiles shaders, ROP and 2D code without contraction, so a * b + c rounds the product on
ISAs with fused multiply-add (AArch64, POWER, RISC-V) as on x86-64, whose JIT uses no FMA. Shader kMad and kDp* are a
multiply and an add, which GLSL 4.60 section 4.7.1 allows. Measured with the x86-64 JIT and FMA3 enabled as stand-in
(Zen 5, swpipe_test bench): contraction off costs within noise, at most 4 %, outside the case below.

Kept deviations:

- **Anisotropic filtering**: TEXTURE_MAX_ANISOTROPY is accepted, the footprint stays isotropic. Section 8.14 says the
  GL "should" account for anisotropy and leaves the scheme to the implementation. Fix cost: up to 16 bilinear or
  trilinear taps per lane on the hottest path of the renderer.
- **Fused bilinear taps**: the native 2D sampler of RGBA8 and BGRA8 (sw_pipe_rast_jit lookup_tex2d) keeps
  contraction: on ISAs with FMA its weighted taps sum in fused multiply-adds, and bilinear results differ from x86-64
  in the last float bit. Its weights also differ from the lerps of the interpreter's sample_quad. Fix cost: 9 to 12 %
  on the bilinear, trilinear and lightmap benchmarks with the stand-in above.
- **x87 excess precision**: on i386 without SSE2 the JIT and the C++ code built by clang keep the precision of the
  80-bit registers between operations, so chains of float operations can differ from the other ISAs in the last bit.
  Fix cost: rivr's -mieee rounds every JIT result to its type and was 20 to 47 % slower in the swpipe_test benchmarks
  of an x87 host build (swpipe_test_x87); clang has no such option for the C++ code.
- **Dithering**: GL_DITHER has no effect; section 17.3.8 leaves the algorithm open, including none.
- **Scaled NEAREST blits of 8888 and 565 colour**: sw_2d steps in 16.16 fixed point with a 1/1024 bias, so a texel
  can be the neighbour of the exact one for scale factors that are not exact in 16 bits. Section 18.3.1 names only the
  "method of interpolation"; the generic blit path takes the texel under the pixel center. Fix cost: wider steps in
  the 2D JIT, which the 2D paths share.
- **Multisampled lines**: with multisample rasterization they are the parallelograms of aliased lines with the
  rounded width, not the rectangles of the unrounded width of GL 4.6 section 14.5.4. Fix cost: a line setup of its
  own for sample planes, and new references for every driver test with such lines.
- **Texture borders**: images with a border are stored without it, as Mesa's gallium drivers do; compatibility
  contexts sample the border colour instead of border texels. Not a performance choice: border texels would need a
  sample path of their own in sw_tex and in every driver. GL 3.1 and later core profiles have no borders.

### Geometry and rasterization

Audited against GL 4.6 core and compatibility and Vulkan 1.3; tests/host/swpipe-test/raster_conf.inc checks the results
from the spec text.

Corrected on 2026-12-24 (commits name the section):
- Polygons of zero area are back-facing (GL 4.6 14.6.1): culled by CullFace BACK, drawn in polygon modes LINE and POINT.
- The primitive restart index is compared with the fetched index as is (GL 4.6 10.3.6): a value the index type cannot
  hold never restarts. `pipe::IndexBuffer::restart_index` has these semantics for every driver.
- Line inputs and depth are those at t = (pr − pa)·(pb − pa) / ‖pb − pa‖² (GL 4.6 14.5.1, equations 14.5 to 14.7), for
  aliased, wide and smooth lines and in raster batches; before, t was the major axis coordinate, and smooth lines spread
  the values over two more pixels.
- Clipping flags the edges it introduces as boundary edges, and the cut edges keep their flags (GL 4.6 compatibility
  13.7). Polygon modes LINE and POINT clip to the view volume and draw these edges and the vertices that start them.
  Mesa's draw module and NVIDIA draw them for user clip planes only.
- In polygon modes LINE and POINT, quads, the quads of a strip and polygons are one polygon each: one facing, one
  polygon offset, and in mode LINE the edges follow the vertices with one line stipple counter, reset at the first edge
  only (GL 4.6 compatibility 14.6.4). Filled, they stay triangles: the same pixels, and the interpolation inside a
  polygon is left open (14.6.1).
- The depth of a polygon with offset is clamped to [0, 1] before the fragment shader, for float depth buffers too
  (GL 4.6 14.6.5); gl_FragCoord.z had the unclamped value.
- Points follow the sprite rules (square of the unrounded size, pixel centres inside it, GL 4.6 14.4.1) only with
  `kPipeRsPointSprite`, which libGL sets in the core profile and with GL_POINT_SPRITE. Without it, aliased points round
  the width to an integer and centre an odd width at floor(xw) + ½, an even one at floor(xw + ½) (GL 2.1 3.4.1), in GL
  window coordinates: `kPipeRsWindowLowerLeft` tells that GL's y runs against the target rows. Multisampled points
  without sprites cover the samples in their circle, smooth or not (GL 2.1 3.3.3).

Choices the specifications leave open:
- Window coordinates are snapped to 1/256 pixel (SUBPIXEL_BITS 8). Facing, culling, coverage and the depth slope come
  from the snapped positions; a driver's coarser grid (`pipe::Raster::subpixel_bits`) replaces it.
- Rig-only knobs of `pipe::Raster`: `subpixel_bits`, `snap_floor`, `line_major` and `line_back` describe a card's
  rasterizer for the reference of its rig. libGL, libvk and gpu-srv never set them, so they never change the GL result.
- Rig knob `pipe::Raster::line_major` (1: aliased line inputs and depth at the major axis coordinate's t instead of
  equation 14.5): models a card whose line quad corners carry their end vertex's values (amd-r600 pipe test, the R6xx
  PA as its model has it; UNVERIFIED, the R6xx documents say nothing on line attributes). libGL, libvk and gpu-srv
  never set it. It goes away once hardware shows the projection (checklist: amd-r600 pipe_test case_line_params).
- Filled polygons are clipped to a guard band of ±65536 pixels instead of the x and y planes of the view volume; the
  viewport rectangle bounds their fragments, which gives the same pixels and values.
- The fill rule is the top-left rule on the snapped positions (GL 4.6 14.6.1 asks for exactly one of two polygons on a
  shared edge).
- Points whose centre lies outside the view volume are discarded (GL 4.6 13.7 allows it).
- Aliased lines are parallelograms with one fragment per pixel along the major axis, half-open at the end: Bresenham
  lines within the alternative rules of GL 4.6 14.5.1. Wide aliased lines take each fragment's own t (14.5.2.2).
  A pixel centre on an edge of the parallelogram is in when the edge's inward normal points along the major direction
  (the start in, the end out, sides by their slope), else the top-left rule decides: the limit of moving both ends
  back along the major axis, without moving any centre off an edge it does not lie on.
- Rig knob `pipe::Raster::snap_floor` (1: vertices truncated toward -inf onto the `subpixel_bits` grid instead of
  rounded to the nearest point, negative coordinates too): the grid of a card set to truncate (radeon's SE_CNTL
  ROUND_MODE_TRUNC, rage128's setup). A driver's own vertex bias (radeon's +1/8) stays in the driver; the knob models
  only the truncation.
- Rig knob `pipe::Raster::line_back` (1: both ends 1/256 pixel back along the major axis and the top-left rule on every
  edge): the lines of a driver that draws them as triangles of a top-left rasterizer on the same grid (vmware-svga's
  GS). libGL, libvk and gpu-srv never set it.
- Polygon offset takes m = max(|∂z/∂x|, |∂z/∂y|) (equation 14.12) and r = 2·2⁻ⁿ for an n-bit fixed-point depth
  buffer, the largest value Vulkan allows; float depth takes 2^(e − 23) of the largest exponent of the primitive.
- Smooth line coverage is the box filter of the pixel in the line's frame, smooth point coverage ramps over one pixel by
  the distance of the pixel centre from the circle. Both meet the conditions of GL 4.6 compatibility 14.3 (monotone,
  local); the exact areas would cost a polygon clip per fragment on these paths.

Deviations kept:
- POLYGON_SMOOTH has no coverage in the pipe; polygons are drawn aliased.
- drivers/common tnl (fixed-function T&L) keeps the hardware's line interpolation: corners with their end's values,
  along the major axis. It shares the facing of zero-area polygons and the points of clip vertices with the pipe.
- core/util/line_vs (smooth lines as instanced quads) gives the corners the values at their t like the pipe. Where a
  corner past an end would leave the near or far plane (quads drawn without depth clamp, `LineVs::zclamped` false) or
  its 1 / w would fall below 1/64 of the end's, the corner stays at that end: pixels whose centre lies past such an end
  are not drawn. Drawing the quads with depth clamp keeps them.
