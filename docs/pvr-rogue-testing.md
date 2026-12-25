# PowerVR Rogue 3D testing on VisionFive 2

Command reference for building, loading, debugging, validating and restoring the
opt-in PowerVR BXE-4-32 3D raster path on the VisionFive 2.

The opt-in path lives in `gpu/drivers/pvr-rogue/` and is built into
`build/riscv64/user/gpu-srv.elf`.  Default boot must stay on `drv=boot-fb`;
the GPU path is enabled only with `vf2.gpu=1` on the kernel command line.

## Board connection helpers

The board runs its own `sh` on port 2222 with `none` authentication. `scp` and `sftp`
need `sftp-server` in `/bin` of the board:

```sh
BOARD=root@192.168.10.210
SSH=(ssh -p 2222 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
     -o PreferredAuthentications=none -o ConnectTimeout=10 "$BOARD")
SCP=(scp -P 2222 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
     -o PreferredAuthentications=none)
```

Useful board shell commands: `ls`, `cat`, `cp`, `rm`, `stat`, `exec`, `echo`,
`sync`, `ps`, `reboot`, `poweroff`.  `rm` takes one path; there is no `mv` or
wildcard expansion.  `/fat` is FAT32 and case-insensitive.

`/proc/svc` is the live service control interface. Since 4850ad7e7 a write to it needs kCapSuper, which ssh
sessions do not have yet (sshd forks a worker per connection, and a fork drops kCapSuper): init refuses the
`load` and `stop` lines below with "[init] /proc/svc: ... refused, it has no kCapSuper" in the log. Run them from
the serial console or an rshd session until sshd starts sessions with kCapSuper; the other ssh commands stay.

```sh
"${SSH[@]}" 'echo load gpu-srv /fat/gpu-srv-test.elf > /proc/svc'
"${SSH[@]}" 'echo stop gpu-srv > /proc/svc'
"${SSH[@]}" 'cat /proc/svc'
```

## Host build and host tests

Build `gpu-srv` and strip it for upload:

```sh
make ARCH=riscv64 PLATFORM=visionfive2 build/riscv64/user/gpu-srv.elf -j"$(nproc)"
llvm-strip -o /tmp/opencode/gpu-srv-test.elf build/riscv64/user/gpu-srv.elf
```

Host-side encoder/runtime tests (no board required):

```sh
sh gpu/drivers/pvr-rogue/test/target_test.sh
sh gpu/drivers/pvr-rogue/test/usc_test.sh
sh gpu/drivers/pvr-rogue/test/probe_test.sh
sh gpu/drivers/pvr-rogue/test/fw_test.sh
```

Rebuild/upload the GL test clients when their sources change:

```sh
make ARCH=riscv64 PLATFORM=visionfive2 build/riscv64/tests/gltest.elf -j"$(nproc)"
llvm-strip -o /tmp/opencode/gltest-test.elf build/riscv64/tests/gltest.elf
"${SCP[@]}" /tmp/opencode/gltest-test.elf "$BOARD:/fat/gltest-test.elf"
```

## Enable the temporary `vf2.gpu=1` boot

Back up the board's current boot files once (the board shell has no `mv`; upload
to a temporary name, verify, then replace with `rm`/`cp`):

```sh
"${SCP[@]}" "$BOARD:/fat/visionfive2.dtb" /tmp/opencode/vf2_dtb.board.orig
"${SCP[@]}" "$BOARD:/fat/vf2_uEnv.txt"    /tmp/opencode/vf2_uEnv.board.orig
"${SCP[@]}" "$BOARD:/fat/gltest.elf"      /tmp/opencode/gltest.board.orig
```

Prepare the opt-in DTB by adding `bootargs = "vf2.gpu=1";` to `/chosen`:

```sh
dtc -I dtb -O dts /tmp/opencode/vf2_dtb.board.orig -o /tmp/opencode/vf2.dts
# edit /tmp/opencode/vf2.dts: chosen { bootargs = "vf2.gpu=1"; ... };
dtc -I dts -O dtb /tmp/opencode/vf2.dts -o /tmp/opencode/vf2_dtb.gpu.dtb
```

Prepare `vf2_uEnv.txt` with the GPU kernel argument:

```sh
cat > /tmp/opencode/vf2_uEnv.gpu.txt <<'EOF'
# Auto-boot for VisionFive 2 from SD partition 3 (used by U-Boot's sdk_boot_env).
# Keeps the DC8200/HDMI scanout alive by loading and jumping via the vf2go trampoline.
boot2=pci enum; fatload ${bootdev} ${devnum}:${bootpart} 0x48000000 krnl.bin; fatload ${bootdev} ${devnum}:${bootpart} 0x46000000 visionfive2.dtb; fdt resize 1024; fdt set /chosen bootargs "vf2.gpu=1"; fatload ${bootdev} ${devnum}:${bootpart} 0x47000000 vf2go.bin; go 0x47000000
EOF
```

Install them safely and verify readback hashes:

```sh
"${SCP[@]}" /tmp/opencode/vf2_dtb.gpu.dtb  "$BOARD:/fat/dtb.gpu.new"
"${SCP[@]}" /tmp/opencode/vf2_uEnv.gpu.txt "$BOARD:/fat/uEnv.gpu.new"
"${SCP[@]}" "$BOARD:/fat/dtb.gpu.new"  /tmp/opencode/check_dtb.gpu
"${SCP[@]}" "$BOARD:/fat/uEnv.gpu.new" /tmp/opencode/check_uEnv.gpu
sha256sum /tmp/opencode/vf2_dtb.gpu.dtb /tmp/opencode/check_dtb.gpu \
          /tmp/opencode/vf2_uEnv.gpu.txt /tmp/opencode/check_uEnv.gpu

"${SSH[@]}" 'rm /fat/visionfive2.dtb'
"${SSH[@]}" 'cp /fat/dtb.gpu.new /fat/visionfive2.dtb'
"${SSH[@]}" 'rm /fat/dtb.gpu.new'
"${SSH[@]}" 'rm /fat/vf2_uEnv.txt'
"${SSH[@]}" 'cp /fat/uEnv.gpu.new /fat/vf2_uEnv.txt'
"${SSH[@]}" 'rm /fat/uEnv.gpu.new'
"${SSH[@]}" 'sync'          # expect: [sh] sync OK
```

Then **physically power-cycle** the board (unplug/replug power).  Do not rely
on a software `reboot` for DTB/uEnv changes on this board; the warm reboot can
fail at the SPL SD timeout.  After boot, confirm:

```sh
"${SSH[@]}" 'cat /proc/cmdline'      # expect: vf2.gpu=1
```

## Hot-load `gpu-srv` and read the hardware selftest

`gpu-srv` runs the hardware self-test every time the service is loaded.  Use a
klog marker so old ring-buffer lines do not confuse the result:

```sh
"${SCP[@]}" /tmp/opencode/gpu-srv-test.elf "$BOARD:/fat/gpu-srv-test.elf"
"${SSH[@]}" 'sync'
"${SSH[@]}" 'echo pvr-marker > /dev/klog'
"${SSH[@]}" 'echo load gpu-srv /fat/gpu-srv-test.elf > /proc/svc'
sleep 15
"${SSH[@]}" 'cat /dev/klog' | tr '\r' '\n' > /tmp/opencode/klog.lines
awk '/pvr-marker/{p=1} p' /tmp/opencode/klog.lines | \
  grep -E '\[pvr-rogue\] raster|selftest|phase|failed|BAD'
```

Expected raster self-test lines (hardware):

```text
[pvr-rogue] raster tex=ok sub=ok bad=0
[pvr-rogue] raster noinput=ok sub=ok got=0xffbf8040 want=0xffbf8040
[pvr-rogue] raster cbuf=ok sub=ok got=0xffbf8040 want=0xffbf8040
[pvr-rogue] raster dot=ok sub=ok got=0x40404040 want=0x40404040
[pvr-rogue] raster alu=ok sub=ok got=0x40bf8080 want~0x40bf8080
[pvr-rogue] raster txp=ok sub=ok bad=0
[pvr-rogue] raster rect=ok sub=ok bad=0
[pvr-rogue] raster tex16=ok sub=ok cases=3 bad=0
[pvr-rogue] raster mtex=ok sub=ok bad=0
[pvr-rogue] raster mip lod=0..3 ok bad=0
[pvr-rogue] raster mip=ok sub=ok bad=0
[pvr-rogue] raster blend=ok cases=12 bad=0
[pvr-rogue] raster selftest=ok draws=43 fail=0
```

Other self-test lines cover depth, stencil, perspective varyings, ``case=0..2``,
large targets and the 45-clear CCB-wrap test.  To stop the service:

```sh
"${SSH[@]}" 'echo stop gpu-srv > /proc/svc'
```

## Inspect the live 3D status

```sh
"${SSH[@]}" 'cat /dev/fb0/ctl' | tail -1 | tr ' ' '\n' | \
  grep -E 'info=|drv=|pvr_|pipe_|cs_|draw_|bos=|bo_'
```

Important fields:

- `info=pvr-rogue-raster` — the raster tier installed its hooks.
- `drv=boot-fb` — scanout remains the boot framebuffer.
- `pipe_hw` / `pipe_sw` — hardware vs software-submitted draws.
- `pipe_sw[draw:<reason>]=N` — software fallback reasons
  (`unsupported_shader_op`, `texture_layout_or_format`,
  `multiple_fragment_samplers`, `fragment_shader_inputs`, etc.).
- `pvr_rt_clears`, `pvr_rt_clear_fail`, `pvr_rt_clear_retry`,
  `pvr_raster_retry` — TQ_3D clear and raster submission reliability.
- `pvr_sys_used_kib`, `pvr_sys_limit_kib` — system BO accounting.

To get per-run counters, stop/load `gpu-srv` first, then read `ctl` before and
after a test binary.

## Run GL / Vulkan test clients on the board

```sh
"${SSH[@]}" 'exec /fat/gltest.elf'
"${SSH[@]}" 'exec /fat/glsuite.elf'
"${SSH[@]}" 'exec /fat/glgears.elf --verify'
"${SSH[@]}" 'exec /fat/glgears.elf 2'
```

Capture and inspect results:

```sh
"${SSH[@]}" 'exec /fat/gltest.elf' > /tmp/opencode/gltest.log 2>&1
grep -E '\[FAIL\]|SUMMARY' /tmp/opencode/gltest.log

"${SSH[@]}" 'exec /fat/glsuite.elf' > /tmp/opencode/glsuite.log 2>&1
grep -E '\[FAIL\]|SUMMARY' /tmp/opencode/glsuite.log

"${SSH[@]}" 'exec /fat/glgears.elf --verify' > /tmp/opencode/glgears.log 2>&1
tail -5 /tmp/opencode/glgears.log
```

Current baseline on the final raster build:

- `gltest.elf`: `32 passed, 0 failed`, standalone `pipe_hw=34 pipe_sw=1`
- `glsuite.elf`: `103 passed, 2 failed, 96 skipped`, cumulative
  `pipe_hw=374 pipe_sw=39`
- `glgears --verify`: `verify=PASS frames=3` (9 tolerance pixels/frame)
- Remaining pre-existing failures: `stream_replacement` (sticky client
  `GL_INVALID_OPERATION`) and `cube_edge`; S3TC DXT1 and the alpha-test /
  point-sprite / line-primitive fallbacks remain.

## Restore the default clean-boot handoff state

Save the final clean build as the installed `/fat/gpu-srv.elf`, restore the
original DTB/uEnv/gltest, and remove all temporary test files before the final
power-cycle:

```sh
cp /tmp/opencode/gpu-srv-test.elf /tmp/opencode/gpu-srv-final.elf
"${SCP[@]}" /tmp/opencode/gpu-srv-final.elf "$BOARD:/fat/gpu-srv.orig.new"
"${SCP[@]}" /tmp/opencode/vf2_dtb.board.orig "$BOARD:/fat/dtb.orig.new"
"${SCP[@]}" /tmp/opencode/vf2_uEnv.board.orig "$BOARD:/fat/uEnv.orig.new"

"${SSH[@]}" 'rm /fat/gpu-srv.elf'
"${SSH[@]}" 'cp /fat/gpu-srv.orig.new /fat/gpu-srv.elf'
"${SSH[@]}" 'rm /fat/gpu-srv.orig.new'
"${SSH[@]}" 'rm /fat/visionfive2.dtb'
"${SSH[@]}" 'cp /fat/dtb.orig.new /fat/visionfive2.dtb'
"${SSH[@]}" 'rm /fat/dtb.orig.new'
"${SSH[@]}" 'rm /fat/vf2_uEnv.txt'
"${SSH[@]}" 'cp /fat/uEnv.orig.new /fat/vf2_uEnv.txt'
"${SSH[@]}" 'rm /fat/uEnv.orig.new'

# Remove every temporary binary uploaded during testing, one by one:
#   gpu-srv-*.elf, gltest-test.elf, etc.
"${SSH[@]}" 'rm /fat/gpu-srv-test.elf'
"${SSH[@]}" 'rm /fat/gltest-test.elf'

"${SSH[@]}" 'sync'          # expect: [sh] sync OK
"${SSH[@]}" 'ls /fat'       # only the permanent boot/test files should remain
```

Verify readback hashes before the final power-cycle:

```sh
"${SCP[@]}" "$BOARD:/fat/gpu-srv.elf"       /tmp/opencode/check_gpu-srv
"${SCP[@]}" "$BOARD:/fat/visionfive2.dtb"   /tmp/opencode/check_dtb
"${SCP[@]}" "$BOARD:/fat/vf2_uEnv.txt"      /tmp/opencode/check_uEnv
"${SCP[@]}" "$BOARD:/fat/krnl.bin"          /tmp/opencode/check_krnl
sha256sum /tmp/opencode/check_gpu-srv /tmp/opencode/gpu-srv-final.elf \
          /tmp/opencode/check_dtb /tmp/opencode/vf2_dtb.board.orig \
          /tmp/opencode/check_uEnv /tmp/opencode/vf2_uEnv.board.orig \
          /tmp/opencode/check_krnl
```

Physically power-cycle (do not use software `reboot`), wait for SSH, then
verify the default clean boot:

```sh
"${SSH[@]}" 'cat /proc/cmdline'     # expect empty
"${SSH[@]}" 'cat /proc/uptime'
"${SSH[@]}" 'cat /dev/klog' | tr '\r' '\n' | grep -icE 'pvr-rogue|\[pvr|vf2.gpu'
# expect: 0

# Optional: confirm the installed gpu-srv still serves boot-fb on default boot
"${SSH[@]}" 'echo load gpu-srv /fat/gpu-srv.elf > /proc/svc'
sleep 10
"${SSH[@]}" 'cat /dev/fb0/ctl' | tail -1
# expect: drv=boot-fb ... pipe_hw=0 pipe_sw=0, and no pvr_* fields
"${SSH[@]}" 'echo stop gpu-srv > /proc/svc'
```

Default boot is clean when `/proc/cmdline` is empty, there are zero
`pvr-rogue`/`pvr` kernel log lines, loading `gpu-srv` reports `drv=boot-fb` with
no `pvr_*` status fields, and `/fat` contains no temporary test binaries.
