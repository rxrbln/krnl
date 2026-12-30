# Blackfin

`ARCH=bfin` runs on Analog Devices' ADSP-BF533, BF537 (also BF534) and BF561. These processors have no address translation:
all programs share one address space, and krnl gives each of them rights only to its own pages (4 KiB) and to the devices that it has mapped.

## Building

    make ARCH=bfin PLATFORM=bf533-stamp

It takes GCC and binutils for `bfin-elf` (`BFIN_PREFIX`), and `dtc`. `PLATFORM` is the board, its processor first:

| `PLATFORM` | Board | Clock | Memory | Console |
|---|---|---|---|---|
| `bf533-stamp` | ADSP-BF533 STAMP | 11.0592 MHz | 128 MB | 57600 baud |
| `bf533-ezkit` | ADSP-BF533 EZ-KIT Lite | 27 MHz | 32 MB (64 MB on later ones) | 57600 baud |
| `bf537-stamp` | ADSP-BF537 STAMP | 25 MHz | 64 MB | 57600 baud |
| `bf561-ezkit` | ADSP-BF561 EZ-KIT Lite | 30 MHz | 64 MB | 57600 baud |

- `BFIN_SILICON=0.5` builds for that revision of the processor, as GCC's `-mcpu=bf533-0.5`. The default `any` has the workarounds for all of them.
  They cost time: a call of the kernel 9.3 us instead of 8.4. The revision is on the chip.
  Without a workaround are the anomalies 05000169 and 05000402 of silicon before 0.5.
- `CXX=scripts/rivr-cxx.sh` compiles the kernel and its programs with rivr (first `make rivr/build/rivr`, and `make clean` after a build with GCC). Its code has the workarounds for all
  revisions. GCC still assembles the `.S` files, and the linker of binutils places everything by `linker.ld` and `user_bfin.ld`.
- `SMP=0` leaves out the second core of the BF561.
- `BFIN_EXTRA_MODS=bfin-dma` adds a program to the image, here the test of DMA rings with a synchronous serial port. It needs no more than a SPORT whose pins
  are free, enabled in the board's tree (`&sport1 { status = "okay"; };`).
- An image for a board whose tree has flash also has `blk-srv`, with the drivers for flash alone (`BLK_DRIVERS=flash`, elsewhere the default is `all`).
- `CMDLINE="..."` replaces the command line of the board's tree.
- `build/bfin-$PLATFORM/krnl.elf` has the programs in it. `krnl.bin` next to it (`make ... build/bfin-$PLATFORM/krnl.bin`) is the same as a raw image
  for address 0x1000, where it also starts.

## Starting

The loader sets the clocks (PLL) and the SDRAM; krnl takes them as they are and works out the rates from the clock in the tree. The core has to run
at twice the system clock or more (anomaly 05000273). From U-Boot:

    tftp 0x1000 krnl.bin
    icache off
    dcache off
    go 0x1000

## Boards

A board is a device tree in `hal/bfin/boards`, compiled into the kernel image. It includes the tree of its processor, which lists all devices as
disabled, and gives the clock (`clkin`), the memory and the console, and enables what is connected:

- **SPI:** `cs-gpios` of the bus names the flag pin for each chip, with 1 for active low. A chip has its place in that list (`reg`), its fastest clock and its mode
  (`spi-max-frequency`, `spi-cpol`, `spi-cpha`). The kernel selects the chips, each at its own rate.
- **I2C:** `clock-frequency` of the two-wire interface, 100000 or 400000. A clock chip on it is named on the command line (`i2c.clock`).
- **Pins with one level or direction for good:** nodes with `gpio-hog` below the flag pins.
- **Devices on the external bus:** nodes with their registers (`reg`) in one of its banks, within a page of 4 KiB. The loader sets the timing of the bank.
- **Pin functions:** the trees of the processors have them for each device (`adi,pins`).

For a board of your own, `BFIN_DTS=/path/to/bf537-mine.dts PLATFORM=bf537-mine` takes a tree from outside the source.

## The kernel on it

- The first 4 MB belong to the kernel. The page descriptors (CPLBs) of a program come with its first access to a page, by its table of rights
  (`hal/bfin/common/miss.h`), and go with a change of program. `bfin-protect` tries to get at memory and registers of others.
- The code of programs is in megabytes that hold nothing else, each opened by one descriptor. The core fetches ahead, and a miss breaks a hardware loop
  that ends in the last 8 bytes of a page: it ends early or runs wrong instructions. The lists have this as anomaly 05000263 until silicon 0.3, a BF561
  of revision 0.5 does it as well (`BFIN_EXTRA_MODS=bfin-loops` tests it). So a program can run the code of others, but not read or change it.
  Code that a program makes itself, and that of a program with a megabyte of it or more, is in pages with own descriptors: it has to do without
  hardware loops (`-fno-branch-count-reg`).
- Hardware loop comparators (`LB0`/`LB1`, `LT0`/`LT1`, `LC0`/`LC1`) are user-writable and remain active in supervisor mode upon exception or interrupt
  entry until the handler clears `LC0`/`LC1`. The kernel clears `LC0`/`LC1` on kernel entry and sanitizes user frames before resuming user mode (zeroing
  `LC0`/`LC1` whenever the corresponding `LB`/`LT` falls outside user RAM), preventing returns with supervisor loop targets; however, because the hardware
  comparators stay active during the first instructions of an exception handler before `LC0`/`LC1` can be cleared, the Blackfin architecture cannot
  prevent a hostile user program from setting `LB`/`LT` to a supervisor entry stub address.
- Device registers are open to the kernel only. A driver maps its device and gets at the registers by an exception that checks address, width and
  owner (`include/abi/bfin.h`).
- Programs have no atomic instruction they could use. The kernel's page for programs has short sequences instead, which start again when an interrupt comes in between.
  They hold for the threads of a process, on the BF561 not between two processes that share memory.
- The caches write through. DMA rings (`kDmaRing`) belong to the kernel, which also drops the lines of a part before a program sees it.
- The caches of the BF561's two cores do not see each other. The kernel runs on core A for both, core B runs programs, and a process has one core at a time.
  A program on core B that only reads shared memory in a loop, without a system call, sees what core A wrote with the next tick.

What has run: BF561 (0.5) and BF537 (0.3) on boards, the BF561 also with the workarounds for all revisions; BF533 in the simulator of GDB (built with
`BFIN_SILICON=0.5`; the simulator checks the target of RTX too early for the workarounds). No evaluation board yet.
