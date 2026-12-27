# GeForce4 Ti 4200 Go on the Latitude D800

Boot an interactive x86 GUI build with `vbe=1920x1200` and omit
`console=vga`. On the D800 with PCI 10de:0286 and the WUXGA LCD,
the BIOS may deliver a scaled 1024×768 surface. The driver recognizes
the measured 2184×1235 panel totals, tied heads and firmware routing.
It preserves the panel clock and routing, briefly blanks the output,
unlocks the timing registers and sets a 1920×1200 source at a pitch of
7680 bytes. It checks the effective scale in automatic mode before
selecting native mode. A failure restores the previous register values.
Full-screen buffers use linear rows with the panel pitch. The native
mode pairs 32-bit color with Z24S8 and flips completed buffers on head B.
If the start-address configuration cannot be set, the 2D engine copies
frames into the original scanout.

Use `vbe=1024x768` to keep the firmware resolution. Add `gpu=boot`
for the software framebuffer. Other panel timings stay in the firmware
mode. The driver requires 32-bit pixels at the start of BAR1 with a
64-byte-aligned pitch. The firmware mode retains a fixed scanout.
Runtime mode changes are disabled.

```sh
dmesg | grep riva
cat /dev/fb0/ctl
glgears --verify
glgears 1200 --size 1920 1200
glgears 240 --vsync --size 1920 1200
cat /dev/fb0/ctl
```

Check for `1920x1200x32 pitch=7680`, `drv=nv-riva` and `lockups=0`.
`info=NV28M_native_panel` identifies the driver adjustment.
`info=NV28M_firmware_panel` means the BIOS mode was kept.
Verify that `glgears` reports a pass and that the triangle counter
increases. For the timed native runs, check that flips increase and
the original scanout is restored on exit. Check the three gears are
visible together and the terminal is readable after the test.
A passing pixel check alone does not verify the physical panel or
hardware rendering.

The host model also tests the NV28 engine and firmware mode.

```sh
RIVA_ONLY=28 sh gpu/drivers/nv-riva/test/run_riva.sh 10
```

## Quake demo1

Use the 32-bit TyrQuake 0.71 GL port linked against the updated krnl
SDK. A statically linked older binary still allocates full-width color
and depth buffers for a smaller window. On the 64 MiB NV28M, that can
leave model skins unallocated (GL_OUT_OF_MEMORY). A gray playfield
with a working HUD is a separate symptom. On NV28 the driver disables
depth writes before clearing Z, then restores the requested mask on
the next draw. To check this on the panel, run `glgears --verify`
immediately before Quake, then repeat the pair. Check that the walls
and floor are still visible after switching applications.

With a local id1/pak0.pak in the current directory, run

```sh
./tyr-glquake -basedir . -nosound -window -mem 64 -width 1024 -height 768 +vid_vsync 0 +vid_width 1024 +vid_height 768 +vid_restart +vid_describecurrentmode +vid_vsync +gamma 0.65 +gl_picmip 0 +timedemo demo1
```

Check the launcher pickup, enemies and walls for texture detail and
verify that the renderer reports nv-riva. The gamma value is a visibility
preference for the LCD. For native resolution use 1920 and 1200 in both
pairs of dimensions and set gl_picmip to 1 to fit the larger buffers.
This halves each dimension of eligible textures. Record that setting
alongside the timing. Full-panel swaps use flips and partial windows use
copies, so the runs differ in more than pixel count.

For the water effect, NV28 samples the linear framebuffer as a rectangle
texture and draws two triangles into the swizzled destination. This
handles equal-size BGRA8 copies, including a reversed vertical axis.
Unsupported layouts and formats retain their existing fallback.

Read `/dev/fb0/ctl` before and after the timedemo. Compare changes in
`pipe_sw`, each `pipe_sw[...]` reason, `draw_sw`, and `lockups` since
these counts include earlier clients. An increase in `copies` for a
partial window can be a hardware presentation blit. On NV28, `gpu_xform` counts object-space
vertices submitted to Kelvin and `gpu_lit` counts the lit subset.
`host_vtx` counts vertices submitted after CPU clipping and triangle
assembly. These counts are at different stages and are not additive.

The driver combines projection, modelview and viewport once per draw.
Kelvin transforms the vertices and handles face culling. The lit path
supports one directional light, normalized normals and ambient and
diffuse color tracking, as exercised by `glgears --verify`. Quake
uses lightmaps and precomputed vertex colors. Its own lighting code
still runs on the CPU. Unsupported states such as fog, user clip planes,
texture generation and two-sided lighting retain shared CPU vertex
processing with hardware rasterization.

The host object draw test checks the projection, packed vertex stream,
and resumption of a draw at a triangle boundary. Check lighting on the
card with `glgears --verify`.

Run the focused host tests with

```sh
RIVA_ONLY=28 RIVA_TEST='object draw' sh gpu/drivers/nv-riva/test/run_riva.sh 10
RIVA_ONLY=28 RIVA_TEST='rectangle copy' sh gpu/drivers/nv-riva/test/run_riva.sh 10
```

### NV28 smooth particles

With source-alpha blending, depth writes disabled and no application
texture, the driver can submit smooth points directly to Kelvin. It uses
eye-space distance attenuation and generates texture coordinates for
a 32×32 alpha disk in the existing scratch page. The disk approximates
the host coverage ramp. Very small particles can appear brighter.
Square points retain the host path because hardware truncates fractional
diameters. Other unsupported draws still use the shared path.

To check on hardware, use a 1024×768 viewport, point size 64, limits
2 and 40 and attenuation (0.01, 0, 0.01). White smooth points centered
at eye depths 20, 40, 80, 160 and 320 should yield disks with diameters
32, 16, 8, 4 and 2. Compare the change in host_vtx and pipe_sw across
the smooth draws alone. Readback and the square-point control are separate.

## Clock readings and lit display lists

On NV28, `cat /dev/fb0/ctl` reports `core_khz` and `mem_pll_khz`.
These are snapshots decoded from NVPLL and MPLL using the board crystal.
The memory value is the PLL output. It does not establish the physical
DRAM clock or transfer rate. Reading the counters leaves clock policy alone.

The D800 on AC showed 24468 kHz at idle and reached 195750 kHz during
1024×768 glgears. MPLL stayed at 405000 kHz. Sample several times during
a run because the core can drop back between bursts of work.

For untextured lit draws with constant colour, Kelvin can stream packed
XYZW and normal floats directly into the inline array. A 16-bit index
may select the record. Incomplete records use the ordinary attribute
fetch, preserving the defaults for missing data.

## Windowed presentation

A 1024×768 window on the 1920×1200 panel still needs a blit to preserve
the pixels around it. NV28 uses SRCCOPY (0xcc) for the unmasked copy,
then restores the plane-mask operation (0xca) for subsequent fills.
With at least 64 MiB of addressable VRAM, NV28 reserves 256 KiB for
commands instead of 32 KiB. This reduces ring wraps while a frame is
being copied. The other chips keep their original reservation.

For a repeatable check, run `glgears 2400 --size 1024 768` and compare
the changes in `copies`, `blits`, `pipe_sw` and `lockups` in
`/dev/fb0/ctl`. Expect 2400 copies and blits, with no software pipeline
draws or lockups. Compare the first frame of a one-frame run at the
same size using columns 0–1023 and rows 432–1199 of the scanout.
