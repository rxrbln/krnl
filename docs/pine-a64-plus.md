# PINE A64+ first boot

The microSD image boots the PINE A64+ with all four Cortex-A53 cores. It contains
Allwinner SPL, Trusted Firmware-A, U-Boot, krnl, and the board device tree.
Run `cat /proc/cpuinfo` to check how many cores are online.

## Boot with an HDMI KVM

1. Write `krnl-pine-a64-plus.img` to the entire microSD card using a raw disk
   imaging tool. This overwrites the card's existing contents.
2. Connect the KVM's HDMI input and USB keyboard connection to the board. Select
   the board on the KVM before applying power so U-Boot can read display timings.
3. Insert the card and power on. U-Boot starts krnl automatically after a
   three-second countdown. The first krnl screen line reads `krnl on PINE A64+`.
   The shell displays the `krnl$` prompt when ready.

A USB keyboard can interrupt the countdown to reach the U-Boot prompt. Run
`boot` there to try again. Krnl starts the OHCI/EHCI and HID services to feed
USB keyboard input to the console shell, and mirrors shell output to HDMI.
If HDMI remains blank, try connecting a display directly before powering on.

## Using the onboard microSD card

The onboard socket uses the Allwinner MMC0 controller and appears as
`/dev/blk0`. Its number stays reserved while the socket is empty, even
when USB disks are attached. MMC1 (SDIO Wi-Fi) and eMMC are separate.

Check the card and partition listing before choosing a volume. For a
supported filesystem on the first partition, a read-only session looks
like this.

```sh
cat /dev/blk0.ctl
cat /dev/blk0.parts
mount /dev/blk0p1 /sd
ls /sd
umount /sd
```

For a filesystem on the whole card, use `/dev/blk0` instead. Mounts default
to read only. Add `rw` to the mount command for a writable filesystem.
See [mounting filesystems](mounting.md) for supported formats.

### Swapping cards

After krnl boots into RAM you can swap cards without restarting `blk-srv`.
Close open files and unmount all partitions on the card first. Wait for
the unmount to succeed. Removing a mounted card can lose pending writes
and leave the filesystem inconsistent.

The block service checks the active-low PF6 socket switch every 100 ms.
It also uses CMD13 to detect a card that changed between switch samples.
On removal it withdraws the disk and partition paths, ends old opens and
discards the card's cached pages. `cat /dev/blk0.ctl` reports `drv=none`
while the socket is empty. After insertion, check `/dev/blk0.parts` again
before mounting. The service does not automatically mount a filesystem.
Put the boot card back before a cold boot if it supplies U-Boot.

### Transfers and tests

The driver supports byte-addressed and block-addressed SD memory cards.
It negotiates up to four data lines and 50 MHz, and uses internal DMA for
transfers up to 64 KiB. It can fall back to single-block PIO. Partial
writes preserve the rest of the sector. The driver checks programming
status before acknowledging writes and never retries a failed write.
Locked cards and cards reporting write protection are exposed read only.

Run the following from the repository root with a C++20 compiler and
`qemu-system-aarch64` installed. Both tests use the Orange Pi PC SD
controller and disposable sparse images.

```sh
python3 blk/drivers/sunxi-mmc/test/run.py
python3 blk/drivers/sunxi-mmc/test/dma.py
```

The host test in `scripts/test-blk-media.cc` covers cache and open-handle
cleanup across swaps. Physical socket detection and A64 clock timing
need a board test.

## Graphical terminal

Set `pine_gui` to `1` at the bundled U-Boot prompt, then run `boot`. The
`pine.gui=1` kernel argument hands U-Boot's HDMI framebuffer to `gpu-srv` and
starts `term`. The terminal uses the USB keyboard and runs `sh` on a PTY.
Look for the `krnl term` title and the `$` prompt. Booting without the option
uses the text console.

Press Space during the U-Boot countdown to stop at its `=>` prompt. If HDMI
stays blank after `reboot`, power-cycle the board to get the U-Boot screen.

## Headphone playback

Set `pine_audio` to `1` before running `boot` in the bundled U-Boot, or add
`pine.audio=1` to the kernel command line. This enables the 3.5 mm output
through the A64 codec. `snd-srv` reports `drv=sun50i-a64-headphone` in
`/dev/snd/controlC0`. Use `aplay` with a WAV file to test stereo playback.
The hardware stream uses 48 kHz signed 16-bit stereo PCM. `snd-srv` converts
other supported PCM formats to that stream.

## Build

Initialize the Rivr submodule and use the normal krnl LLVM tools. Firmware needs
the `aarch64-linux-gnu-` toolchain, standard U-Boot build dependencies including
SWIG and Python ELF tools, and a toolchain for TF-A. The SD image step needs
`mkfs.fat` and `mcopy`.

```sh
git submodule update --init rivr
sh scripts/build-pine-firmware.sh
make ARCH=aarch64 PLATFORM=pine-a64-plus INTERACTIVE=1 pine-sd
```

The image is `build/aarch64-pine-a64-plus/krnl-pine-a64-plus.img`.
U-Boot initializes the DE2 HDMI output and sets the framebuffer geometry in
the device tree. The FIT enters the kernel at `0x40200000`. The boot script
keeps the relocated device tree within krnl's initial DRAM mapping. Krnl
reserves the framebuffer and uses a non-cacheable mapping to write boot text.

## NFS and booting without a card

U-Boot loads the FIT from SD or over TFTP. Krnl initializes the Allwinner A64
Ethernet MAC and uses the board's RTL8211E RGMII link. The kernel command line
option `nfs=<IPv4-address>:/export` starts the NFSv4.1 service and mounts the
export at `/nfs`. The boot image contains the kernel and the services required
to reach the export. The shell also searches `/nfs/aarch64/bin` for programs.

To publish the normal ARM64 tools to an existing NFS export:

```sh
make ARCH=aarch64 PLATFORM=pine-a64-plus INTERACTIVE=1 NFS_DIR=/path/to/export deploy-nfs
```

For a cold boot without a card, remove the microSD and use a USB OTG A-to-A
data cable to connect the board's upper port to a Linux host running
`sunxi-fel`. Use the lower USB port for the keyboard. Power on the board and
check that `sunxi-fel -l` detects it, then run:

```sh
sh scripts/pine-fel-boot.sh 192.0.2.10:/export
```

The script transfers SPL, U-Boot, and krnl to RAM. The board uses Ethernet to
mount NFS after handoff. Set `PINE_GUI=1` in the host environment for the
graphical terminal. The host must supply the boot firmware again at the next
cold boot. Set `PINE_AUDIO=1` on the host to enable headphone playback.
