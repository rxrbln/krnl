# Raspberry Pi

## 32 bit: Raspberry Pi 0, 1, 2 (and 3 in 32-bit mode)

`make ARCH=arm PLATFORM=raspi0 INTERACTIVE=1` builds one kernel for all of them. It tells the chips apart by the CPU: ARM1176
is a BCM2835, Cortex-A7 a BCM2836, Cortex-A53 a BCM2837. `PLATFORM=raspi1` and `raspi2` build the same kernel, only `make run`
starts another QEMU machine.

Boot partition (FAT), next to the files of the Raspberry Pi firmware (`bootcode.bin`, `start.elf`, `fixup.dat` and the device
trees):

- `kernel.img` (Pi 0, 1) and `kernel7.img` (Pi 2, 3), both from `build/arm-raspi0/`, the same file twice.
- `config.txt` with `enable_uart=1` for the serial console on GPIO 14 and 15, 115200 baud. The kernel takes the UART that the
  firmware has put on these pins: the PL011, or on models with Bluetooth the mini UART.
- `cmdline.txt` with the kernel command line, such as `root=/dev/blk0p2`.

What the kernel expects at the start:

- The image may be loaded anywhere; it moves itself to 1 MiB. The firmware loads it at 0x8000, QEMU at 0x10000.
- r2 points to a device tree or to ATAGs. Without either it uses the RAM that the mailbox reports, the SDHCI and the USB port.
- HYP or SVC mode. The other cores wait for an address in their mailbox 3, as in the firmware.

RAM is mapped at 0x80000000, so that all of the 1 GiB of a Pi 2 fits. The mapping ends where the memory of the VideoCore
starts.

| | BCM2835 | BCM2836, BCM2837 |
|---|---|---|
| Peripherals | 0x20000000 | 0x3F000000 |
| Clock | system timer, compare 1 | timer of each core |
| Interrupts | BCM2835 controller | the same behind the controller of the cores at 0x40000000 |
| Interrupts between cores | none | mailbox 0 |

QEMU: `make ARCH=arm PLATFORM=raspi0|raspi1|raspi2 run`. QEMU passes no device tree unless told to with `-dtb`.

## 64 bit: Raspberry Pi 3, 4 and 5 (and Pi 2 revision 1.2, Zero 2 W, 3A+, 3B+)

`make ARCH=aarch64 PLATFORM=raspi3b INTERACTIVE=1` builds one kernel for all of them. It tells the chips apart by the CPU:
Cortex-A53 is a BCM2837, Cortex-A72 a BCM2711, Cortex-A76 a BCM2712. `PLATFORM=raspi4b` and `raspi5` build the same kernel,
only `make run` starts another QEMU machine; QEMU has none for the Pi 5. A single image is possible as everything else comes
from the device tree, and a card then works in each board.

Boot partition (FAT), next to `bootcode.bin`, `start*.elf`, `fixup*.dat`, the device trees and `overlays/` of the firmware:

- `kernel8.img` from `build/aarch64-raspi3b/`.
- `config.txt` with `arm_64bit=1` and `enable_uart=1`. The latter also fixes the core clock, which the mini UART and the
  bus of the SD card derive their speeds from.
- `cmdline.txt` with the kernel command line, such as `root=/dev/blk0p2`.

The console is on GPIO 14 and 15, 115200 baud: the UART that `stdout-path` or `serial0` of the device tree names. On models with
Bluetooth that is the mini UART, as the PL011 is wired to the wireless chip.

What the kernel expects at the start:

- The image may be loaded anywhere; it moves itself to 0x80000, where the firmware loads it.
- x0 points to a device tree. Without one, or with one that has no `simple-bus` such as `hal/aarch64/raspi/qemu.dts`, it uses
  a built-in list of the devices.
- EL2 or EL1. The other cores wait for an address in the table that `cpu-release-addr` names.

| | BCM2837 | BCM2711 |
|---|---|---|
| Peripherals | 0x3F000000 | 0xFE000000 |
| Interrupts | BCM2835 controller behind the one of the cores at 0x40000000 | GIC-400 |
| Interrupts between cores | mailbox 0 of each core | GIC |
| SD card | `bcm-sdhost` at 0x202000 | `sdhci` (EMMC2) at 0x340000 |
| Wireless | SDHCI at 0x300000, BCM43430 or BCM43455 | the same, BCM43455 |

Peripherals and RAM share the first GiB of the BCM2837, so that one is mapped in blocks of 2 MiB; the RAM of the VideoCore is
in no mapping but that of the framebuffer.

Firmware of the wireless chip goes to `/lib/firmware/brcm/`: `brcmfmac43430-sdio.bin` (3B, Zero 2 W; some have a chip that takes
`brcmfmac43430b0-sdio.bin`) or `brcmfmac43455-sdio.bin` (3A+, 3B+, 4B), with the `.txt` of the board, such as
`brcmfmac43430-sdio.raspberrypi,3-model-b.txt`, and the `.clm_blob`.

Bluetooth (`bt/drivers/uart_hci.cc`) is the same chip behind the PL011. Its firmware goes to the same directory:
`BCM43430A1.hcd`, `BCM43430B0.hcd`, `BCM4345C0.hcd` or `BCM4345C5.hcd`, or such a name with the board before `.hcd`. Without the
file the chip runs from its ROM; the driver looks for it again for a minute. A UART with `uart-has-rtscts` in the device tree
(Pi 4 and 5) goes to 2 Mbaud then. The Pi 3B has no flow control and stays at 115200, too slow for sound.

SD cards at the SDHCI get 50 MHz when they know high speed and 25 MHz otherwise, with four data lines (`tests/host/sdhci-test`).

QEMU: `make ARCH=aarch64 PLATFORM=raspi3b|raspi4b run`, `RASPI_MACHINE=raspi3ap` for the 3A+. QEMU hands the command line over
only in a device tree, so `make run` passes the minimal `qemu.dtb`; `RASPI_DTB=` takes another one. With the tree of Linux the
console is the second serial port of QEMU, and the card of a Raspberry Pi 3 moves from the SDHCI to the SDHOST, because the
kernel then applies the pin functions of the tree.

### Raspberry Pi 5

Nothing of this has run on a board yet: QEMU has no BCM2712 and no RP1. `tests/host/rp1-test` and `tests/host/gem-test` have
models of their registers.

The firmware takes `kernel_2712.img` if there is one, else `kernel8.img`: both can be the file from `build/aarch64-raspi5/`.
It wants a device tree for the board on the partition, `bcm2712-rpi-5-b.dtb`, or `os_check=0` in `config.txt`. The console is
the UART of the 3-pin connector between the HDMI ports, 115200 baud, unless the device tree names another one.

| | |
|---|---|
| Registers of the BCM2712 | 0x1000000000, 2 GiB, uncached |
| Debug UART (PL011, 9.216 MHz) | 0x107D001000, shared interrupt 121 |
| GIC-400 | 0x107FFF9000 and 0x107FFFA000 |
| SD card, wireless chip (SDHCI, 200 MHz) | 0x1000FFF000, 0x1001100000 |
| PCI Express to the RP1 | 0x1000120000 |
| Peripherals of the RP1 | 0x1F00000000, 4 MiB, on its own bus at 0x40000000 |

- `hal/aarch64/raspi/bcm2712.h` resets the PCI Express root port, trains the link, gives the RP1 its addresses and starts its
  clocks for Ethernet. Without an answer the kernel prints `raspi5: no answer from the RP1` and goes on without USB and
  Ethernet.
- Bus masters in the RP1 find the RAM 0x1000000000 higher than the CPU. Drivers add `dma_offset` of the platform device.
- The bus masters do not see the CPU caches. The 64-bit kernel takes all DMA memory from 32 MiB behind its image that are
  mapped uncached everywhere (`dma_limit`), so drivers need no cache maintenance there. On 32 bit they do (`kAdvCacheFlush`).
- Interrupt n of the RP1 is a message that the BCM2712 turns into an edge of shared interrupt 128 + n. The RP1 sends one per
  change, so the kernel makes it send a level that is still active again each time it unmasks the interrupt.
- The slot of the SD card has a switched supply. The kernel turns it off and on again, as the boot loader may have changed the
  card to 1.8 V, and runs it at 3.3 V and up to 50 MHz.
- USB: two DWC3 with xHCI in the RP1, polled. Ethernet: Cadence GEM with a BCM54213PE (`net/drivers/cadence-gem`), which
  computes checksums for TCP and UDP in both directions.
- Connector for PCI Express: one device, such as an NVMe disk, no switches. The tree of the firmware has the port only with
  `dtparam=pciex1` in `config.txt`. The memory of the device is at PCI address 0xF8000000, 64 MiB, for the CPU at 0x1BF8000000. RAM
  at 0xF8000000 stays unused then, as the device could not reach it. It has message interrupts: 5 shared ones of the GIC.
- I2C 1 on pins 3 and 5 of the header is a DesignWare controller in the RP1 (`i2c/busses/dw_i2c.cc`).
- Display: the frame buffer of the firmware (`bcm-vc4`), 3D by `bcm-v3d` for the V3D 7.1.
- Not supported: SPI, PWM and the UARTs of the RP1, sound over HDMI, camera and DSI.

## 3D of the Raspberry Pi 0 to 3

`bcm-vc4` drives the V3D 2.1 of the VideoCore IV next to the frame buffer of the firmware. It has not run on a board yet: QEMU
has no V3D, the tests use models. The manual is Broadcom's "VideoCore IV 3D Architecture Reference Guide" (VideoCoreIV-AG100-R).

| | |
|---|---|
| Registers | 0xC00000 into the peripherals, device `brcm,bcm2835-v3d` |
| Interrupt | 10 of the BCM2835 controller |
| Power and clock | the firmware, through the mailbox: domain (or the older power state) of the V3D, then the highest clock rate |

- The driver switches the V3D on, reads its identification registers and renders one tile as a self test. Without the right
  identification it says nothing and only the frame buffer works, as in QEMU. A failed self test is in the log, and the V3D is
  switched off again.
- The V3D has no MMU. Each buffer is one run of pages, uncached for the CPU, at the bus alias of the RAM below 1 GiB. The binner
  takes its memory from one window of 256 MiB; it gets more by interrupt when a frame needs it.
- Textures and render targets are in the T and LT layouts of the hardware. The display shows only linear rows, so a frame is
  stored linear when it goes to the screen. Textures in linear rows are read by address, as the texture unit takes such rows
  only for widths that are a power of two.
- A frame collects its draws until something reads the result. Full clears are clears of the tile buffer.
- Blending, logic operations and colour masks are part of the fragment program; the hardware has no units for them.
- OpenGL 2.1 with the limits of the hardware: no textures in vertex programs, no 3D textures, 2048 x 2048 texels, 8 vertex
  attributes, no occlusion counts (0 bits), no multisampling yet.
- Limits from the errata of the manual: mipmapped textures that are 2048 wide or high may be wrong (HW-2753). Faces with
  different stencil settings may share the settings at their common edges (HW-2924); shadow volumes do not, as their faces are
  drawn one after the other.

The tests are in `gpu/drivers/bcm-vc4/test`: `run_qpu.sh` and `run_cl.sh` compare instructions, packets and layouts with those of
Mesa if its source is there, `run_cg.sh` runs compiled shaders on a simulator of the QPU, `run_job.sh` has the queue with hangs and
lack of memory, and `run_draw.sh` compares pictures of a V3D model with those of the software renderer.

## Sound, sensors, random numbers and USB Ethernet

**Headphone jack** (`snd/drivers/bcm-pwm`, Pi 1 to 4): two channels of a PWM block, fed by a DMA channel from a ring of
memory. The kernel sets up what the driver needs (`hal/common/bcm2835_audio.h`) and passes on both as devices:

- The board revision of the firmware tells which pins and which PWM block the jack has. The first channel is the left side
  on the first Pi A and B and the right side on all others: device `bcm-pwm-audio` or `bcm-pwm-audio-swapped`. The Zeros,
  the 400 and the compute modules have no jack.
- The PWM clock is PLLD divided to at most 125 MHz, or the crystal when the PLL is off. At 125 MHz and 48 kHz a sample has
  2604 steps; the error of the rounding goes into the next sample.
- The DMA channel is one that the firmware leaves to the ARM, a lite one if possible.

The output starts with a ramp of 20 ms to the middle so that it does not click, and then stays there. `tests/host/bcm-pwm`
runs the driver against models of the blocks. QEMU has no PWM block: `snd-srv` finds no card there.

**HDMI** (`snd/drivers/bcm-hdmi`, Pi 0 to 4): the firmware keeps the display, the driver adds the sound to it. It takes
32, 44.1 and 48 kHz, 16 bit stereo. Device `bcm-hdmi-audio`: the transmitter, the block with the FIFO and a DMA channel.

- The driver asks the firmware for the EDID and leaves the hardware alone unless the display takes basic audio. The
  transmitter must also be in HDMI mode, not DVI; `hdmi_drive=2` in `config.txt` makes the firmware use it.
- The samples go to the FIFO as subframes of IEC 60958 with preamble, channel status and parity.
- The FIFO runs from the clock of the state machine, on the Pi 4 from a fixed one of 108 MHz. The display makes its own
  clock from the pixel clock, which the firmware tells, and the pair N and CTS.
- On the Pi 4 only the first port, next to the USB-C plug, has sound.

Both drivers share the ring and the DMA channel (`snd/drivers/bcm-common/ring_player.h`): the DMA plays the ring without end
and the driver writes silence behind it. `tests/host/bcm-hdmi` has a model of the transmitter.

**Temperature and CPU clock** (`hwmon/drivers/bcm-temp`): asks the firmware through the mailbox. `sensors`
shows the temperature and the limit where the firmware slows the cores down. `/dev/cpufreq` has the clock of the cores and
its range and the active governor.

With a variable firmware range and a temperature limit, `bcm-temp` starts in `balanced` mode. Every 100 ms it uses the
shared CPU governor and requests the highest frequency needed by any core. The firmware still controls the voltage and
the actual rate. At the firmware temperature limit or without a valid temperature, the driver requests the minimum rate
until the chip is more than 5 °C below the limit. Fixed clocks, missing limits and failed rate changes leave it in manual mode.

A successful write such as `echo 600M > /dev/cpufreq` holds a manual request. Use `echo auto > /dev/cpufreq` to resume
scaling. Both require hardware control permission. Run `tests/host/bcm-clock/run.sh` to test the policy with simulated firmware.

The kernel and several drivers use the same mailbox, and one may take the answer of another from its FIFO. Whoever waits
therefore also looks at the response code in its own buffer (`include/hal/bcm_mbox.h`).

Addresses on the bus of the VideoCore: RAM is at 0x40000000 on the BCM2835, whose ARM core shares the L2 cache of the
VideoCore, and at 0xC0000000 on the later ones. Peripherals are at 0x7E000000 on all.

**Random numbers** (`hal/common/bcm2835_rng.h`): the generator of the chip seeds the one of the kernel, `bcm2835-rng` up to
the Pi 3 and `rng200` on the Pi 4 and 5.

**I2C** (`i2c/busses/bcm_bsc.cc`): the controller on pins 3 and 5 of the header, 100 kHz at the highest core clock: I2C 1, on
the first B boards (revision 2 and 3) I2C 0. SPI 0 is set up as well, but no program uses it yet.

**USB Ethernet**: the LAN9512 and LAN9514 of the Pi 1 to 3 (`usb-smsc95xx`) and the LAN7515 of the 3B+ (`usb-lan78xx`), see
[networking](networking.md).
