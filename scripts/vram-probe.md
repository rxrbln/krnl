# Navi 23 VRAM test

Build the GPU service and hardware probe from the checkout root.

```sh
make ARCH=x86_64 sdk build/x86_64/user/gpu-srv.elf
make -f scripts/vram-probe.mk
```

Run the matching service on a Navi 23 machine with a small BAR. Copy
`build/x86_64/vram-probe` to the guest. Stop other GPU workloads before
testing because the counters are device-wide.

```sh
echo set pipe3d 1 > /dev/fb0/ctl
cat /dev/fb0/ctl
./vram-probe
./vram-probe --capacity
```

Check for `gfx=pipe_draw` and `high_total_kib`. The latter counts the
GPU-only heap above the CPU-visible aperture after reservations. The
service uses it for single-sample linear color textures. It keeps the
scanout, depth, multisample and CPU-accessible buffers in the existing
allocation paths. An unmapped texture cannot use software raster fallback.

The basic test requires room for two 1,280 KiB textures above the 4 GiB
offset. It checks zeroing, upload, copy, mip generation and pixel readback.
Both `bo_high_kib` and its subset `bo_above4g_kib` should return to their
initial values after release. These count open objects. The driver may
still be waiting for fences before recycling storage.

The optional capacity test fills the idle GPU-only heap in 16 MiB chunks
(up to 512 chunks). It expects each side of the 4 GiB split to be a
multiple of 16 MiB on the test card. It writes a different value to the
last pixel of each texture and reads the values back after allocating all
textures. This checks for address aliasing across the split. It does not
test every byte of VRAM.
