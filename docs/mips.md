# 32-bit MIPS: `mipsel` and `mips`

`ARCH=mipsel` (little endian) and `ARCH=mips` (big endian) build krnl for MIPS32r2 with the o32
ABI. Both share one HAL, `hal/mips`: the CPU part in `hal/mips/common`, one directory per
board next to it. `PLATFORM=malta` is the default and the one that runs in QEMU.

| Platform | Machine | State |
|---|---|---|
| `malta` | MIPS Malta, GT-64120 system controller, PIIX4 | self-test passes in QEMU for both byte orders |
| `ci20` | MIPS Creator CI20, Ingenic JZ4780 (XBurst), `mipsel` only | builds; **not run yet**: QEMU has no model of it |

## Build and run

    make ARCH=mipsel run          # QEMU malta, 34Kf with two CPUs, 512 MiB, virtio-blk and pcnet on PCI
    make ARCH=mips run            # the same, big endian (qemu-system-mips)
    bash scripts/test.sh mipsel   # self-test

The kernel is built with `-msoft-float`, user programs with `-mhard-float` (FR=0: 16 doubles in
the even registers). rivr compiles the tools on the disk with the targets `mipsel-krnl` and
`mips-krnl`, and the shader JIT uses the same backend.

## Memory layout

| Range | Use |
|---|---|
| 0x00100000 – 0x7fffefff | user window; programs link at 0x10000000 (`user/user32.ld`) |
| 0x80000000 – 0x9fffffff | KSEG0: kernel and direct map of RAM (`phys_map_base`) |
| 0xa0000000 – 0xbfffffff | KSEG1: devices, uncached |
| 0xc0000000 – 0xfeffffff | kernel window: RAM beyond KSEG0, up to 1008 MiB, through the TLB |

**High memory** (`BootInfo::high_mem`): a HAL with RAM beyond KSEG0 gives it to `window_add`, which
builds page tables with global entries for the window at 0xc0000000. An access there can miss in the
TLB, and a miss while an exception is being entered or left is fatal. So page tables, task contexts and
all other data of the kernel stay in the direct map; the page allocator hands high pages out for
programs and shared memory only, and those first. An eighth of the lower memory, or of the high memory
where that is less, is kept for the kernel when programs have used up the high pages. `PageHeap::ptr`
gives the kernel address of any page.

Device memory above 512 MiB gets no mapping in the kernel; user drivers map it through their page
tables.

## CPU handling

- **Page tables**: a directory of 1024 pointers to tables of 1024 words in EntryLo format. The TLB
  refill handler at the vector 0x80000000 loads the pair for the faulting address from the
  current directory of the CPU; an invalid entry leads to the general handler, which reports the
  fault to the kernel. After a change of a mapping the HAL probes the TLB and rewrites that entry.
- **Address spaces**: an address space has the same 8-bit ASID on every CPU, (number - 1) % 255 + 1.
  Each CPU remembers for every ASID which address space used it last and up to which change its TLB
  is current; it flushes the ASID when either differs. A page that was not mapped before counts as no
  change: a CPU that still has its invalid entry takes a fault and loads the new one.
- **More CPUs**: the CPU number is in the top 7 bits of the CP0 register Context, where the refill
  handler and the trap entry take it as an index. Records and stacks come from the memory map at boot
  (`cpus_add`). A platform starts a CPU at `hal_secondary_start`.
- **Traps**: one frame layout (`frame.h`) for all exceptions. A trap from user mode switches to
  the kernel stack of the task; interrupts are only enabled in the kernel inside `wait`, and one
  that arrives just before `wait` moves the EPC back so that the idle loop looks again.
- **Timer**: CP0 Count and Compare on IP7 where the platform says so. Count has 32 bits; the HAL
  extends it and never programs more than half a wrap ahead. A Compare value that Count has
  passed during the write is set again, further ahead.
- **FPU**: saved and restored with the task. Operations the FPU does not implement end the task
  with a fault; there is no emulator.
- **Thread pointer**: the UserLocal register where Config3 has it; else `rdhwr $3, $29` traps and
  the HAL returns the value. This also runs in a delay slot.
- **Caches**: line sizes from Config1 and Config2. A data cache with ways larger than a page can
  alias; the HAL only reports this at boot and does not colour pages. Where cache operations reach
  only the CPU that runs them, the HAL sets `icache_sync_cpu` and `cache_wb_cpu` and the kernel has
  the other CPUs run these.

## Dynamic linking

A MIPS shared object has no relocation entries for its GOT. `ld.so` adds the load address to the
local entries and resolves one entry for each dynamic symbol from `DT_MIPS_GOTSYM` on
(`relocate_mips_got` in `user/ldso/main.cc`); mips64 uses the same code. All symbols are bound at
load time. ld.lld starts MIPS programs at `__start` by default, so dynamic programs are linked
with `-e _start`.

## Malta

- **PCI**: GT-64120 at 0x1be00000, configuration through its address and data registers. Memory
  windows 0x10000000 – 0x17ffffff and 0x18200000 – 0x1bdfffff map 1:1, I/O ports appear at
  0x18000000. The kernel assigns memory BARs; the HAL assigns I/O BARs from port 0x2000 on,
  as the firmware is not run in QEMU.
- **Interrupts**: the i8259 pair of the PIIX4 on IP2; the acknowledge cycle is a read of the
  GT-64120 register 0xc34. PCI interrupts are level triggered (ELCR) and routed as Linux does in
  `arch/mips/pci/fixup-malta.c`.
- **Timer rate**: measured against channel 0 of the i8254 at boot.
- **Console**: the 16550 at port 0x3f8, interrupt 4. Clock: MC146818.
- **Boot**: `-kernel` passes the YAMON arguments: `argc`, `argv`, and an environment of name and
  value pairs with `memsize`.
- **Reset and power off**: SOFTRES register, PIIX4 power management.

## Creator CI20

    make ARCH=mipsel PLATFORM=ci20 INTERACTIVE=1 ci20-uimage   # build/mipsel-ci20/uImage

This platform has not run on hardware or in an emulator. Addresses, interrupt numbers and register
sequences come from the Linux sources named at the constants in `hal/mips/ci20/hal.cc`.

- **Boot**: `uImage` is a legacy U-Boot image (written by `hal/mips/ci20/mkuimage.cc`), loaded and
  entered at 0x80010000 by `bootm`. The command line comes from `bootargs` of a device tree
  (`a0` = -2, `a1` = its address) or from `argv`.
- **Memory**: all of the 1 GiB. 256 MiB are below the devices at 0x10000000, in the direct map; the
  other 768 MiB at 0x30000000 are high memory.
- **Second core** (`cores.h`): the HAL switches its power and clock on and releases it from reset. It
  starts uncached at a 64 KiB boundary, because the register for the reset entry has 16 address
  bits, clears its caches and goes on in the common code. The cores interrupt each other through a
  mailbox register each, on IP3; a bit says whether an IPI or a tick is meant. The registers are
  shared, a lock covers each change.
- **Console**: UART4 (the `stdout-path` of Linux' `ci20.dts`), 115200 8N1. The HAL opens its clock
  gate, selects the pin function and sets the divisor, so it does not depend on the boot loader.
  The Ingenic UART is a 16550 with 32-bit registers that stops when bit 4 of the FIFO control
  register is cleared: the HAL reports `kConsoleIngenicMmio`, served by the `ns-16550` driver.
- **Interrupts**: the INTC with two banks of 32 level-triggered sources on IP2. A source is masked
  when it is delivered and unmasked by the kernel after its owner serviced the device.
  GPIO pins follow as interrupt 64 + port * 32 + pin; the HAL serves the six port sources of the
  INTC itself and masks the pin until the kernel enables it again.
- **Timers**: the XBurst has no CP0 Count. The 64-bit OST counts at 3 MHz for `timer_now`; TCU
  channels 0 and 3 give the next tick of core 0 and core 1 as one-shots. Channels 1 and 2
  run in another mode (TCU2) and take register writes late. The INTC interrupts core 0 only, which passes a tick
  of core 1 on through the mailbox. The channels have 16 bits, so the HAL picks the smallest clock
  divider that holds the delay; beyond 1.4 s the tick comes early and the kernel sets the next one.
- **Caches**: the instruction cache is tagged with the virtual address and the ASID. Hit
  operations through KSEG0 do not reach user code there, so `icache_sync` invalidates the whole
  instruction cache by index, and so does a CPU that gives an ASID to another address space. The HAL
  does not rely on cache operations to reach the other core. The second-level cache is written back after the data
  cache, for memory that devices read. Device mappings with write combining use cache attribute 1.
- **Clock, reset**: seconds of the RTC, if its scratchpad says they were set. Reboot goes through
  the watchdog. There is no power off: `shutdown` halts.

- **SD card**: MSC0 with the `ingenic-mmc` block driver (`blk/drivers/ingenic-mmc`), programmed
  I/O with the FIFO and completion flags on the interrupt. The HAL opens the clock gate, sets the
  divider of the source the boot loader selected for at most 50 MHz, selects the pins of port E
  and reports the card detect pin (port F 20) as `media_present`, so cards can be changed. The
  driver takes SD and SDHC/SDXC cards to four data lines and, if the card switches, high speed.
  eMMC is not handled.
- **Ethernet**: the DM9000 on chip select 6 of the NEMC with the `davicom-dm9000` driver
  (`net/drivers/davicom-dm9000`). The HAL sets the bus timing of `ci20.dts` from the AHB2 clock,
  switches the supply on (port B 25), pulses the reset (port F 12) and reads the MAC address
  from the EFUSE. Its interrupt pin (port E 19) is taken as a high level, not as the rising edge
  of the device tree: an edge during the time the pin is masked could be lost. The driver
  sends one frame at a time and lets the chip pad and check frames; the platform device range
  has the index port at its start and the data port in its middle.
- **Display**: LCD controller 0 with the DesignWare HDMI transmitter behind it, driver `ingenic-lcdc`
  (`gpu/drivers/ingenic-lcdc`; the transmitter in `gpu/drivers/common/dw_hdmi`). `hal/mips/ci20/display.h`
  opens the gates, runs the transmitter from the MPLL at 26.7 MHz (the manual allows 18 to 27 MHz),
  switches on the DDC pins and level shifter (port F 24 and 25, port A 25) and reserves the frame
  memory: `lcd_mem=<MiB>` on the command line, 32 by default, 0 for no display. It is region 2 of the
  platform device; a render engine draws into the same physical range.
  - The VPLL feeds the pixel clock alone. `kLcdcPixelClock` (`include/abi/ingenic_lcdc.h`) sets it with
    the divider, exactly for the 60 Hz CEA formats, and is refused while the controller is enabled:
    a clock that changes under a running controller stops it.
  - Foreground 0 is the screen and always covers it: a smaller one under foreground 1 never ends its
    frame. Foreground 1 is the cursor, a 64x64 window that stays whole on the screen while the
    image moves inside it. Its plane alpha is 0, else the screen around it turns black.
  - `OSDCTRL` drops writes without a pixel clock.
  - A flip writes the address in the descriptor, which the controller reads at the start of a frame;
    the next end-of-frame flag tells that the old frame is no longer read. No interrupt is used.
  - Under memory load the controller can stop after an underrun of its FIFO. The driver looks for
    frames every 250 ms and after two silent periods restarts it with a quick stop.
  - Row pitches are multiples of 128 bytes. Where that is more than the row, the descriptor has the
    gap in words in `OFFSIZE` and the row in words in `PAGEWIDTH`, as the vendor kernel sets them.
- **GPU**: the PowerVR SGX540 (core revision 1.3.0) with the driver `ingenic-sgx` (`gpu/drivers/ingenic-sgx`) on the
  core code `gpu/drivers/pvr-sgx`, which it shares with the SGX535 of `intel-poulsbo`; `core.h` describes what differs.
  - `hal/mips/ci20/gpu.h` sets the clock to MPLL / 3 before it opens the gate: it comes up gated and
    undivided, at three times the rate the core is run at. Nothing is accessed past the 16 KiB register window.
  - It attaches to `ingenic-lcdc` as a render engine and wraps its flip and mode hooks, because the frame
    has to leave the core first. Frames are rendered in place where the height is a multiple of 16
    pixels; else (1080 lines) the core copies them from its own target.
  - The core does not see the CPU caches. Its page tables, command and vertex memory are mapped write
    combined, which the CPU only writes. What the CPU reads back (render targets, depth, display memory, the region
    table of a parameter memory recovery) is written back and invalidated first with `kAdvCacheFlush`,
    also in write-combined mappings: they are cached for reads on the XBurst.
  - Page table entries and base registers hold 32-bit physical addresses, so high memory is used too.
  - The core is polled; its interrupt (63) is not used.
- **NAND flash**: chip select 1 of the NEMC with the `ingenic-nand` driver
  (`blk/drivers/ingenic-nand`) under the vendor-neutral raw NAND layer (`blk/nand`). Nothing is
  programmed or erased unless a request of uid 0 asks for it ([device-model.md](device-model.md),
  Raw flash), not even a missing bad block table.
  - The HAL sets the bus timing, the pins and the clock of the BCH engine (at most 200 MHz), and
    pulls WP# (port F 22) low: the chip itself refuses then. A platform call of the driver releases
    it for the time of one request. R/B# (port A 20) wakes the driver; the status register of the
    chip decides. The data and address pins are those of the DM9000, which has its own strobes.
    U-Boot names both pins, the device tree of Linux neither: Linux started after krnl without a
    reset of the pins cannot write to the flash.
  - ECC: 24 bit per 1024 bytes, 42 bytes each at the end of the OOB. Linux puts it there for any
    OOB size, U-Boot is built for 8192+448 bytes and 256 pages per block; the driver writes to
    flash of this geometry only. Flash that needs scrambled data is read only as well.
  - Bad blocks: the last four blocks hold tables of 2 bits per block. Linux has the signature
    (`Bbt0`, mirror `1tbB`) and the version in front of the data, U-Boot in the OOB from byte 8, so
    neither finds those of the other. The driver reads both kinds, the newer one of each pair, and
    takes a block that is bad in one as bad. Without a table it reads the markers and keeps the
    result in memory. `flash markbad` updates each table that exists in its own format; a single one
    first gets its counterpart in a free one of the four blocks, so that the power can go at any time.
  - The first 8 MiB belong to the boot ROM: eight copies of the SPL, one per 128 pages, each page
    followed by one with its ECC (64 bit per 256 bytes), both scrambled by the NEMC
    (`board/imgtec/ci20/cmd_writespl.c` of U-Boot). These blocks are never written, and what is not
    erased there reads as an error; `flash dump` gives the pages as stored.
  - Partitions as in `ci20.dts`: `u-boot-spl`, `u-boot`, `u-boot-env`, `boot` and `system`. The last
    two are UBI with UBIFS, which krnl does not have. A UBI layer would need: the erase counter and
    volume headers of each block (found through a scan of all blocks, or the fastmap), the volume
    table and the map from logical to physical blocks, a reserve of blocks for bad ones, wear
    leveling, and scrubbing of blocks with many corrected bits. A read-only one can use what is
    there; one that writes has to have erase and program requests inside `blk-srv`, not
    through the tool interface. UBIFS on it needs its journal replayed, in memory if read only.
  - `tests/host/nand-test` runs the NAND layer and the controller code against models of the chip
    and the registers.
- **Wi-Fi**: BCM4330 on MSC1 with the `brcmfmac` driver (`net/drivers/brcmfmac`), 4 data lines at up to
  25 MHz, programmed I/O. `wifi.h` holds the reset (port F 7) low, takes the 32 kHz clock out of the
  RTC, switches the module on (port B 19), sets LDO6 of the ACT8600 to 1.8 V for the I/O pads and
  releases the reset 150 ms later. It writes no other register of the ACT8600: those outputs feed the processor
  and the memory. MSC1 has the clock source of MSC0. The card interrupt comes on DAT1; the host
  wake pin (port D 9) is an input and not used. The driver reads `brcmfmac4330-sdio.bin` and
  `brcmfmac4330-sdio.img,ci20.txt` (else `brcmfmac4330-sdio.txt`) from `/nfs/firmware/brcm` or
  `/lib/firmware/brcm`. linux-firmware has the first file only; the second, the board data (NVRAM),
  is on the system of the vendor.
- **USB**: the DWC2 core on the Mini-OTG connector and EHCI with its OHCI companion on the type A
  connector, all three in `usb-srv`. The device tree of Linux has no node for EHCI and OHCI; `usb.h` has
  their addresses, interrupts and start sequence from the vendor's kernel.
  - One PHY serves both ports and has one reset, so `add_usb()` sets everything up in one sequence
    at boot: clock gates, 48 MHz reference, 16 bit UTMI+ and host mode, then the PHY reset, the
    48 MHz clock of EHCI and OHCI (from MPLL or SCLK_A if one divides exactly, else from the PHY),
    their soft reset and last VBUS.
  - Port F 15 switches VBUS of both connectors and the colour of the power LED. krnl leaves it on:
    do not connect the OTG port to another host.
  - The controllers do not see the CPU caches. Queue heads and transfer descriptors of EHCI and
    OHCI are in uncached memory (`kDmaUncached`; `kDmaWc` memory is cached on this CPU), data
    buffers are written back and invalidated around each transfer (`UsbHcd::dma_syncs`).
  - `tests/host/ci20-usb` runs the sequence against a model of the registers, `tests/host/dwc2-test`
    the DWC2 driver against a model of the core and `tests/host/usb-dma-cache` EHCI and OHCI, both with
    memory that is not coherent as well.
- **Sound**: AIC with the codec of the JZ4780 and the headphone jack, or with the HDMI transmitter,
  driver `ingenic-aic` of `snd-srv` (`snd/drivers/ingenic-aic`). 16-bit stereo; volume in software.
  - Clock: `audio_clock.h` makes SYS_CLK from the EPLL, which nothing else uses. 48 MHz / 25 is a
    divisor of all audio clocks, so every rate is as exact as the crystal: 12 MHz for the codec
    (1152 MHz / 96), 12.288 MHz (983.04 / 80) and 11.2896 MHz (1128.96 / 100) for HDMI.
    MPLL and VPLL stay as they are. The clock changes only while the AIC stands still and the codec
    sleeps.
  - Jack: 8 to 96 kHz. The codec is the master of the bit clock. It starts at boot and
    takes 650 ms until its outputs may be switched on. The output stage ramps with the DAC muted and
    the board's mute (port D 13) on; a stream fades in and out over 5 ms. Ten seconds after the last
    sound the output goes off. The plug is port E 7.
  - HDMI: 32, 44.1, 48, 88.2 and 96 kHz as the EDID allows, with the AIC as master, and N and
    the infoframe in `gpu/drivers/common/dw_hdmi`. `gpu-srv` serves `/dev/fb0/audio` for it
    (`include/abi/hdmi_audio.h`): a page of shared memory with the rates of the monitor and a write
    that sets the rate of the stream. So it needs a running `gpu-srv`.
  - One output at a time: the jack with a plug in it, else HDMI, else the jack.
    `echo output jack > /dev/snd/controlC0` (or `hdmi`, `auto`) chooses; `cat /dev/snd/controlC0`
    shows the choice, the plug and the rates of the monitor as a mask.
  - Capture: 48 kHz from the microphone input AIP2, not while HDMI plays. `boost` sets its gain in dB.
  - DMA: `user/common/ingenic_pdma.h` has the channel table of the PDMA controller for all drivers.
    Sound takes channels 4 and 5; the HAL switches the controller on.
  - `tests/host/ingenic-aic` runs HAL and driver on a register model that passes samples in time.

## Byte order

The registers of the GT-64120 are little endian. Its PCI command register selects the byte swap
of the PCI windows: off on the little-endian build, on for the big-endian one, as Linux sets it.
Device memory and ports then read in PCI (little-endian) order through the helpers of
`include/abi`, which the drivers use on every architecture. Configuration data of the
controller itself (bus 0, device 0) comes in little-endian order, that of all other devices in
CPU order; `pci_read32` and `pci_write32` in `hal/mips/malta/hal.cc` hold the two cases.
