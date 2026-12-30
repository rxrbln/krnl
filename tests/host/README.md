# GPU host tests

Host builds of the GPU stack (shader compilers, software pipe, libGL, libvk, drivers against simulators and mock
MMIO). Run them from anywhere in the tree:

```sh
tests/host/run_tests.sh              # all of them
tests/host/run_tests.sh glsl_test xe_test
```

Each test prints its last line; build output and logs go to `objs/host/` (binaries and logs of the tests built by
`run_tests.sh` itself in `objs/host/bin`). librivr is brought up to date with the rivr pin by `scripts/host-rivr.sh`.
The Mesa reference libraries build into `objs/mesa-brw` (`eu-test/mesa/build.sh`), `objs/mesa-dec`
(`xe-dec/build-lib.sh`) and `objs/mesa27` (`eu-isa/build-mesa27.sh`) on first use: `MESA` (default
`/home/ai/src/mesa-remeber/mesa`, Mesa 21.3.9 with a configured `objs/build-i965-x86-64`), `MESA27` and
`MESA_GENXML` (a current Mesa tree, default `~/src/mesa`). `LINUX` (default `/home/ai/src/linux`) gives the nouveau
and i915 reference sources. Rebuild a Mesa library by removing its directory.

The driver rigs (`gpu/drivers/*/test/run_*.sh`, `gpu/gpu-srv/test/run_fixed.sh`) share their objects through
`scripts/host-objs.sh`: `host_obj <source> <compiler> <flags...>` gives the object in `objs/host-common/<hash>/`,
one directory per compiler and flag set (include directories and defines too), and queues its compile with
`host_job` when a file of its dependency list changed. Behind it, objects are kept by the sum of their preprocessed
text and flags in `objs/host-common/pp/` and hard linked, so a source compiles once for all rigs that see the same
text, also when their shadow include directories differ; a base and a change sweep reuse each other's objects.
`sh scripts/host-objs.sh prune [days]` removes what was not used for that many days (default 14).

| Name in run_tests.sh | Directory | What it checks |
| --- | --- | --- |
| `ir_test` | shader-test | IR builder, validator, wire round trip, malformed input |
| `fp64_test` | fp64-test | doubles in the interpreter and both lowerings against the host |
| `interp_test` | swpipe-test | fmath accuracy, interpreter semantics, masked flow, random modules |
| `swpipe_test` | swpipe-test | software pipe rasterization, clipping, fragment ops, formats, texturing |
| `glsl_test` | glsl-test | GLSL frontend: corpus, negative cases, folding, run time cases |
| `x87_eval` | x87 | constant folder math as built for i686 (x87 excess precision) |
| `gl_glsl_test` | gl-glsl-test | libGL end to end on the software pipe; modes wide, hw, sw, fixed, spirv, scenes, depth, nv-fermi caps |
| `sm20_test`, `g80_test`, `bigshader_test` | sm20-test, g80-test, bigshader-test | nv-fermi and nv-tesla shader backends on simulators |
| `nvf_pipe_test` | nvf-pipe-test | nv-fermi pipe backend encodings and push streams |
| `gcn_pipe_test` | gcn-test | amd-gcn pipe hooks, code generation on the GFX8 emulator |
| `spirv_test`, `f64_test`, `sem_test`, `vkdemo_test` | spirv-test | SPIR-V frontend: corpus, Float64, semantics against tgsi_exec, vkdemo blobs |
| `tgsi_diff` | tgsi-test | random IR on the interpreter against Mesa's tgsi_exec |
| `cs_test` | cs-test | compute shaders on the generic software pipe |
| `vk_test`, `vk_lost_test`, `vk_fmt_test`, `vk_caps` | vk-test | libvk with tests/vksuite on the host transport, device loss, format caps, limits |
| `sqrt_test`, `ulp_test` | fmath-test | software float sqrt and int64 helpers, ULP errors of the float functions |
| `nvdisp_test`, `nvt_test` | nvdisp-test, nvt-test | nv-common display and nv-tesla against mock MMIO (nvt: ctxnv50.c from `LINUX`) |
| `jit_barrier_test` | jit-barrier-test | JIT barriers in loops and branches, a hang shows as HANG (`JBT_ONLY=<substr>`) |
| `vote_jit_test` | vote-jit-test | JIT votes over all lane groups (`build_ir_size.sh`: IR size tool) |
| `vrtl_jit_test` | vrtl-test | vrtl's x86 JIT against its interpreter on random programs (`M32=1 build.sh`: the i386 code generator) |
| `vrtl_video_test` | vrtl-test | vrtl's VGA and VBE modes: what INT 10h, the ports and the memory give as pictures |
| `intel_ids` | intel-ids | every Intel PCI ID claimed by at most one driver |
| `pvr_sgx` | pvr-sgx | PowerVR driver on a register model: SGX535 register writes and command memory against recorded traces (`sgx_test dump <dir>` writes them), the same scenes on an SGX540 of the CI20 with its errata and a CPU cache that is not coherent, the `ingenic-sgx` driver on a mock kernel ring, SGX540 command words against the user space driver's generators |
| `probe_scope` | probe-scope | gpu-srv instance arguments, an instance probes only its PCI device |
| `init_gpu_plan` | init-gpu-plan | init: card 0 (never an add-on such as a Voodoo) and the gpu-srv instances of the other devices |
| `fch_pm` | fch-pm | SMBus: the SB800/FCH PM registers a driver may read and write through the kernel (`kDevMapSmbusPm`), against Linux i2c-piix4 |
| `flash` | flash-test | Raw flash: partitions of the device tree, wrong ones too, and that only what lies in a writable one can be changed; the NAND driver for a memory bus; `spi-srv` with its transactions and who may open a chip; SPI NOR chips by SFDP, damaged ones too, and by ID, reads, erase and program with protected and worn chips and loss of power, the driver behind the SPI server with random requests |
| `nand` | nand-test | Raw NAND (`blk/nand`), its software ECC and the JZ4780 controller code against models of the chip, NEMC and BCH engine: identification, ECC limits, bad block tables of Linux and U-Boot, loss of power, and that nothing is programmed or erased without a request |
| `brcm_sdio` | brcm-sdio-test | `brcmfmac` on SDIO against models of the card, its firmware and an access point: BCM4330 on the Ingenic MSC (CI20), BCM43455 on SDHCI (Raspberry Pi 4); firmware download, credits, errors, scan, WPA2 |
| `usb_lan` | usb-lan | USB Ethernet drivers `usb-smsc95xx` and `usb-lan78xx` against models of the chips, PHY and bulk pipes: IDs and descriptors, MAC address sources, every link mode, frame formats at each transfer size, order of starting and stopping, unplugging |
| `ath9k`, `ath9k_dma` | ath9k-test | Wi-Fi driver of the AR9280: registers and receiver calibration on 11 channels of 28 boards at 20 and 40 MHz, and transmit descriptors, against those of Linux 7.3 (`golden.h`, renewed by `linux_ref.sh`), damaged and swapped EEPROM, noise floor; rings, interrupts, channel changes, rate control and aggregation with an access point that loses frames on a model of the DMA engines |
| `bcm_pwm` | bcm-pwm | Headphone jack of the Raspberry Pi 1 to 4: sound driver against models of the PWM block and its DMA channel (samples, sides, start ramp, late data, errors), pins of every board, PWM clock, DMA channel; random number generators |
| `bcm_hdmi` | bcm-hdmi | HDMI sound of the Raspberry Pi 0 to 4: sound driver against a model of the transmitter and its DMA channel (IEC 60958 frames, clock divider, N and CTS, InfoFrame, late data), sound support in the EDID |
| `ci20_wifi_power` | ci20-wifi-power | CI20: order and settling times of clock, supplies and reset of the Wi-Fi chip; only LDO6 of the ACT8600 is written |
| `ci20_usb` | ci20-usb | CI20: order and settling times of clocks, PHY, resets and VBUS of the USB ports; no other pin or CGU register is touched |
| `dwc2` | dwc2-test | DWC2 USB host on a register model with a high speed hub, its translators, devices and a cache that DMA bypasses: all transfer types, retries, PING, channel shortage, unplugging |
| `usb_dma_cache` | usb-dma-cache | EHCI and OHCI drivers against controllers that walk the schedules in memory, with a coherent cache and with one that DMA bypasses: control, bulk, interrupt and isochronous data, UTMI+ width of the JZ4780 |
| `agp_gart` | agp-gart | AGP GART chipset entries of the kernel (`kDevMapAgpGart`) against register models with the accesses of Linux 7.3 drivers/char/agp, each family failing with every other entry's ops; negotiation, table scratch and directory rules, x86 cache write-back choice |
| `poulsbo_panel` | poulsbo-panel | LVDS panel of the GMA 500: panel timing from the video BIOS table, also damaged ones, PLL dividers, and mode sets from every state a BIOS leaves, on a model of the display block that reports forbidden orders |
| `ingenic_lcdc` | ingenic-lcdc | JZ4780 display driver, `common/dw_hdmi` and the pixel clock of the CI20 HAL against a register model that reports forbidden orders: PLL settings, descriptors, EDID over the transmitter's I2C, flips, cursor, stall restart, hot plug, sound over HDMI |
| `ingenic_aic` | ingenic-aic | CI20 sound: audio PLL, pins and calls of the HAL, the `ingenic-aic` driver (AIC, codec, DMA ring, choice between jack and HDMI) on a register model that passes samples in time: all rates, no sample lost, steps that would be heard as clicks, late server, plug and monitor changes, capture, clocks and ramps that fail |
| `ofw_fdt` | ofw-fdt | Open Firmware and Sun PROM v2 flattener (`hal/common/ofw_fdt.h`) against synthetic trees: long properties, deep trees, long paths, many properties and names complete; a buffer too small fails as a whole, every one that fits gives the same blob |
| `eu_test` | eu-test | intel-xe EU encoder and SWSB against Mesa 21.3.9 |
| `eu_isa` | eu-isa | EU instruction layer against Mesa's gen/elk (isa, msg, elk, swsb, mtl_cg, flow, msg_old) |
| `xe_cg_test` | xe-cg-test | Gfx12 shader compiler (cg, opt, cs; also words_test, fp64_cost) |
| `xe_cg_test75` | xe-cg-test75 | Gfx7.5, Gfx7.0 and Gfx6 shader compiler (cg and cs for 75, 60, 70; opt) |
| `xe_test` | xe-test | intel-xe driver on the DG1 simulator, batches decoded by Mesa (xe-dec) |
| `gen6_test` | gen6-test | Sandy Bridge and Haswell batches of the pipe hooks |

`piglit-hw` is not a host test: `piglit-hw/build.sh` builds `piglit_hw`, which runs Piglit lists on a krnl machine
over the serial console or rshd (`piglit_hw <tty|host[:port]> <list> <outdir> [timeout_s] [recover_cmd]`).
`full-list.txt` lists all built Piglit tests, `all2.txt`/`all3.txt` the shader and GL 1.x selection, `smoke.txt` a
quick set, `known.txt` known problems; `full13.out` is the summary of the last full run (all3.txt) to compare
against. Piglit itself is an upstream clone, see [docs/piglit.md](../../docs/piglit.md); TyrQuake builds from its
release tarball with `make -C ports ARCH=x86_64 tyrquake`.

The recorded shaders (`.ird`) some harnesses read with `GCN_IRD`, `g80_test` records or `xe-cg-test/cg_time.cc`
come from the Piglit host harness `piglit-host/ir_dump.cc`, which is not part of this tree.
