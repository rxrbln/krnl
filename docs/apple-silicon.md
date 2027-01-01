# Apple Silicon (M1 / M2 / M3 / M4 / M5) Support

Copyright (C) 2026 René Rebe <rene@exactco.de>

Clean-room `krnl` HAL and multi-server driver suite for Apple Silicon platforms spanning M1 (`t8103`, `t6000`–`t6002`), M2 (`t8112`, `t6020`–`t6022`), M3 (`t8122`, `t6030`, `t6031`, `t6034`), M4 (`t8132`, `t6040`, `t6041`), and M5 (`t8142`, `t6050`, `t6051`), booting under `m1n1` + U-Boot with Devicetree discovery.

## Building

```sh
make ARCH=aarch64 PLATFORM=apple-silicon all
```

`PLATFORM=apple-silicon` compiles the shared AArch64 HAL with `-DKRNL_APPLE_SILICON` alongside the full user-space server set (including `apple-smc-hwmon-drv`, `apple-smc-power-drv`, `apple-cpufreq-drv`, and `apple-pmp-hwmon-drv`).

## Architecture & Driver Map

| Subsystem | Compatible(s) | Implementation |
| :--- | :--- | :--- |
| **Interrupt Controller** | `apple,aic`, `apple,aic2`, `apple,aic3` | `hal/common/apple_aic.h` (AIC v1, multi-die AIC v2/v3, Fast IPI MSRs, FIQ timer) |
| **Serial Console** | `apple,s5l-uart` | `hal/common/apple_s5l_uart.h`, `serial/drivers/apple-s5l/driver.cc` (`kConsoleAppleS5lMmio`) |
| **IOMMU (DART)** | `apple,t8103/t6000/t8110/t8122/t8132/t8142-dart` | `hal/common/apple_dart.h` (t8020 4K/16K, t6000/t8110–t8142 256-stream, 44-bit PA, unlock) |
| **PMGR & Watchdog** | `apple,pmgr`, `apple,wdt` (`t8103`–`t8142`) | `hal/aarch64/apple-silicon/platform.h` (power domains, SoC gen M1–M5, hardware reboot) |
| **PCIe Root Complex** | `apple,pcie`, `apple,t8122/t8132/t8142-pcie` | `hal/aarch64/apple-silicon/pcie.h` (ECAM, decoupled `phy%d`, gen-aware REFCLK, RID2SID, MSI) |
| **RTKit IPC & Mailbox** | `apple,asc-mailbox-v4`, `apple,m3-mailbox-v2` | `user/common/apple_rtkit.h` (shared across ANS2, MacSMC, PMP/AOP, DCP, AGX) |
| **SART DMA Filter** | `apple,t6000/t8112/t8122/t8132/t8142-sart` | `user/common/apple_sart.h` (SART v2 36-bit & SART v3 42-bit) |
| **Storage (ANS2 NVMe)** | `apple,nvme-ans2`, `apple,t8122/t8132/t8142-nvme-ans2` | `blk/drivers/apple-ans/driver.cc` (128B NVMMU TCBs, Linear SQ, M4/M5 separate NVMMU + IOQ reg) |
| **CPU Cluster DVFS** | `apple,cluster-cpufreq` (`t8103`–`t8142`) | `user/common/apple_cpufreq.h`, `power/drivers/apple-cpufreq/main.cc` (`/dev/cpufreq`) |
| **System Management (SMC)** | `apple,smc` (`t8103`–`t8142`) | `user/common/apple_smc.h`, `hwmon/drivers/apple-smc/`, `power/drivers/apple-smc/` |
| **PMP & AOP Telemetry** | `apple,pmp`, `apple,aop` (`t8103`–`t8142`) | `user/common/apple_aop.h`, `hwmon/drivers/apple-pmp/main.cc` (M3–M5 thermal/power + ALS lux) |
| **I2C Master** | `apple,t8103/t8122/t8132/t8142-i2c`, `apple,i2c` | `i2c/busses/apple_i2c.cc` (PASemi-derived FIFO engine + unjam recovery) |
| **SPI & M1 Keyboard/Trackpad** | `apple,t8103..t8142-spi`, `apple,spi` | `spi/apple_spi.{h,cc}`, `hid/drivers/apple-spi-hid/driver.cc` (CRC16 framing, Type-4 MT) |
| **DockChannel & M2–M5 HID** | `apple,dockchannel`, `apple,t8112..t8142-dockchannel` | `user/common/apple_dockchannel.h`, `hid/drivers/apple-dockchannel-hid/driver.cc` (MTP kbd/trackpad) |
| **USB Type-C (ATC PHY + DWC3)** | `apple,*-atcphy`, `apple,*-dwc3`, `snps,dwc3` | `usb/hcd/apple_atcphy.h`, `usb/hcd/dwc3.cc` -> shared `usb/hcd/xhci.cc` (`probe_xhci_mmio`) |
| **Audio (MCA + ADMAC)** | `apple,*-mca`, `apple,*-admac` | `snd/drivers/apple-mca/driver.cc` (I2S/TDM syncgen/SERDES + cyclic ADMAC ring) |
| **Wi-Fi (Broadcom PCIe)** | PCI `14e4:4418/4425/4433/4434/4435/4441..4443` | `net/drivers/brcmfmac/driver.cc` (BCM4377–4389 MsgBuf + Apple DT NVRAM/CLM/txcap) |
| **Display (DCP & DCPext)** | `apple,dcp`, `apple,dcpext` (`t8122`–`t8142`) | `gpu/drivers/apple-dcp/{dcp.h,driver.cc}` (AFK/EPIC swap, DP-AV hotplug/EDID, boot-fb fallback) |
| **GPU (AGX G13–G17)** | `apple,agx-t8103..t6051` | `gpu/drivers/apple-agx/` (G13–G17 caps, 16 KiB UAT; firmware 12.3/12.4/13.5 command interface on G13/G14, `docs/apple-agx.md`) |

## Cluster frequency control

`cat /dev/cpufreq` reports the current and requested P-state and governor for each cluster. The balanced governor
uses a single snapshot of `/proc/cpuidle` every 100 ms. Each cluster serves the highest request from its own CPUs,
rounded up to a supported frequency. The driver matches CPU hardware IDs to the boot tree's `performance-domains`
and reads `opp-level` and `opp-hz` from the referenced top-level `operating-points-v2` table. It skips turbo, suspend,
disabled and hardware-conditional entries. It leaves a cluster in manual mode if the layout or mapping is unknown
or a transition fails. No automatic request is made while the current state is unknown.

To hold a state on one cluster, use a hardware-control account and write, for example, `echo cluster 0 pstate 1 > /dev/cpufreq`.
Use `echo cluster 0 auto > /dev/cpufreq` to resume automatic selection for that cluster. The other clusters keep their policies.
Run `tests/host/apple-cpufreq/run.sh` for the device tree and register model.

## Boot & Display Notes

- **m1n1 + U-Boot**: `m1n1` brings up the framebuffer (`simple-framebuffer`), PSCI secondary CPUs, and passes the flattened Devicetree in `x0`. `hal/aarch64/qemu-virt/hal.cc` detects `apple,aic`/`apple,aic2`/`apple,aic3` and `apple,s5l-uart` directly from the DTB and installs `hal_apple_vectors` so ARM Generic Timer and Fast-IPI FIQs are serviced cleanly.
- **Interrupt lines**: once the AIC is up, `apple_silicon::resolve_aic_irqs` decodes the first line of every platform device under the AIC with its `#interrupt-cells` (3, or 4 with the die) as die x per-die stride + number (irq-apple-aic.c); the generic Devicetree decoder reads such specifiers as GIC SPIs. The GPU node has no line of its own: its platform device carries the "recv-not-empty" line of its `mboxes` ASC mailbox, which gpu-srv claims (`kIrqClaim`, kCapConsole as other display devices). Host test: `hal/common/test/run.sh`. The console UART line (`discover_stdout_uart`) still goes through the generic decoder.
- **Display & 3D**: `apple-dcp` attaches over RTKit AFK/EPIC for internal (`apple,dcp`) and external DisplayPort/HDMI/USB4 (`apple,dcpext`) outputs with DP-AV hotplug/EDID negotiation and backlight control, falling back seamlessly to `boot-fb` if DCP firmware handshake is not active. `apple-agx` reads the chip and firmware version (`apple,firmware-compat`) and boots the GPU firmware that m1n1 loaded only on request: `agx.fw=1` starts it, `agx.fw=1 agx.3d=1` also sets `hw_3d_accel` for gpu-srv; firmware 12.3 (G13), 12.4 (G14G) and 13.5 (G13, G14G, G14X) are supported, everything else keeps the software 3D pipeline. Status (`agx=`, submits, faults, timeouts) is in `/dev/fb0/ctl`; the first-run checklist and the UNVERIFIED list are in `docs/apple-agx.md`.
- **Host Verification**: Run `g++ -std=c++20 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -DKRNL_HOST_TEST -Iinclude -Iuser -I. -Ihal/common -Igpu -Ispi -Iusb tests/apple_drivers_test.cc spi/apple_spi.cc -o /tmp/apple_drivers_test && /tmp/apple_drivers_test`.
