# vrtl: Virtual Machines

`vrtl` runs DOS programs, Linux and krnl in virtual machines, on the kernel's VM interface (`OpCode::kVm`,
`include/abi/vm.h`). Only root may create virtual machines.

```
vrtl [OPTIONS] --kernel FILE            # Linux or krnl
vrtl [OPTIONS] PROGRAM [ARGS]          # a DOS, Windows or Linux program
vrtl run [OPTIONS] IMAGE [COMMAND [ARGS]]
vrtl android [OPTIONS] IMAGE [APK_OR_PACKAGE]
```

`--kernel` takes a Linux bzImage (boot protocol 2.02 or later, entered in 32-bit protected mode), which krnl's own bzImage
is too, or a 32-bit Multiboot ELF file. The guest's first serial port is the terminal:

```
vrtl -m 64 --kernel bzImage --append 'console=ttyS0'
vrtl -m 128 --kernel krnl.bzImage --disk root.img --append root=/dev/blk0
```

`--smp` gives a kernel several CPUs, each on a thread of the host.
`--memory` is what `vrtl` can map: a process has 256 GiB of address space on x86-64 and AArch64 and 128 GiB on RISC-V;
the PC has up to 3072 MiB, below its PCI memory.
`--disk` takes an image or a block device of the host, with `,ro` read-only.
`--share` and `--9p` give the guest a directory of the host, `--net` connects it to the host's network, see below.

Ctrl-A x ends the guest, Ctrl-A Ctrl-A sends a Ctrl-A. `vrtl` returns the exit code of a program.

Kernels are of the host's architecture: all of the above is the PC of an x86 host; a RISC-V host and an AArch64 host
have [machines](#the-risc-v-machine) [of their own](#the-aarch64-machine). x86 programs, those of DOS, Windows and Linux,
run on the other hosts too, by the interpreter and [the JIT](#the-jit) (`x86/program.cc`).

## Containers

`vrtl run` starts a program of a container image in a Linux guest of its own, and ends with its exit code:

```
vrtl run alpine cat /etc/alpine-release
echo text | vrtl run --no-tty alpine tr a-z A-Z
vrtl run --publish 8080:80 --volume /srv/www:/www,ro --env MODE=test --user nobody alpine httpd -f -h /www
```

IMAGE is a directory with the files of the root (`docker export` or a distribution's root archive, unpacked), an OCI bundle,
whose `config.json` gives the arguments, environment, directory, user, host name and bind mounts, or a disk image or block
device with a file system. The image stays as it is: changes go to an overlay in the guest's memory, unless `--keep` is
given; without it the guest caches all it reads of the image, so do not change that meanwhile. `vrtl run --help` lists the options.
The guest has 512 MiB, up to 8 CPUs and the network behind the NAT unless told otherwise. The exit code is 127 for a missing program, 126 for one that cannot run and 125 if the guest failed,
with its last kernel messages; `--verbose` shows them all.

It needs `/lib/vrtl/linux` and `/lib/vrtl/initrd` (or `--kernel`, `--initrd`): the x86_64 kernel and the `container-initrd` that
`tests/vrtl/mk_linux.sh` builds. The latter holds only `/init` (`user/vrtl/guest/init.c`). It connects to `vrtl` by vsock,
mounts the image, runs the program as process 1 of a namespace, and carries its input, output, signals and the size of the
terminal in the messages of `user/vrtl/guest/agent.h`. The third SIGINT or SIGTERM ends a guest that does not react.

There are no registries: images come from the network by other means. Volumes are directories, not files.

## Android

`vrtl android` runs modern Android apps inside a hardware-virtualized x86_64 Linux guest with VirtIO-GPU (2D/3D VirGL or Venus, configurable `--display WxH` and `--dpi`), a dedicated multi-touch `VirtioInput` touchscreen (`INPUT_PROP_DIRECT` + Linux MT-B protocol), Android hardware/navigation keys (`Esc` = Back, `Super` = Home, `F2` = Recents, `F3`/`F4` = Volume, right-click = Back), VirtIO-sound, VirtIO-fs, automatic ADB port forwarding (`127.0.0.1:5555 -> guest:5555`), and a vsock host↔guest bridge (`user/vrtl/guest/android_agent.h`, port 5560):

```sh
vrtl android inspect app.apk
vrtl android --display 540x960 --data ./android-data ./android-img app.apk
vrtl android --boot-img boot.img --system system.img --vendor vendor.img --userdata userdata.img
```

`IMAGE` can be a directory containing `system.img` (plus optional `vendor.img`, `userdata.img`, `boot.img`), an unpacked Android rootfs directory shared via `virtio-fs`, or a raw disk image. `--boot-img` parses Android `ANDROID!` boot images (v0–v4) directly for kernel, ramdisk, and command line; otherwise `tests/vrtl/mk_linux.sh LINUX-SRC OBJ android-x86_64` builds an Android-enabled Linux kernel (`tests/vrtl/linux-android-x86_64.config`: Binder/binderfs, dma-buf heaps, squashfs/erofs/f2fs/overlayfs/virtio-fs, VirtIO-GPU/input/sound/vsock) and `android-initrd` (`user/vrtl/guest/android_init.c`).

## Backends

| Backend | Kernel | Guests |
|---------|--------|--------|
| VM86 | `x86` | DOS programs: real mode, up to 1 MiB + 64 KiB, and 16 and 32-bit DPMI clients |
| AMD SVM + NPT | `x86_64` | all, 64-bit krnl included |
| Intel VT-x + EPT | `x86_64` | all; without unrestricted guest (before Westmere) real mode runs as VM86, whose privileged instructions the kernel carries out, and unpaged protected mode on an identity map |
| Intel VT-x | `x86` | Linux, 32-bit krnl; with EPT, or on shadow page tables (Core Duo, Atom Z5xx) |

A 32-bit kernel has VM86 and VT-x at once. `vrtl` runs DOS programs on VM86 there (`kVmCreateUser32`), and kernels on
VT-x. The kernel enters VMX operation for each call of the interface and leaves it again, so `kexec` and the start of
CPUs need no care for it.

Without EPT the kernel follows the guest's paging with shadow page tables (`hal/common/x86_shadow.h`), the "virtual TLB"
of Intel's manual: they start empty, page faults fill them from the guest's tables, and CR3, INVLPG and changes of the
paging mode drop entries again, except those of global pages at a load of CR3. They have 32-bit entries, for guests
with and without PAE; so there is no NX, which CPUID does not report then. A 64-bit kernel needs EPT.

The CPU runs the guest's code, except where that would exit all the time: see the interpreter and the JIT below. A
backend for hosts without such a CPU mode has to translate all of it, with the same JIT.

## The machine

RAM from address 0, two 8259A, the 8254 with port 0x61, a 16550 at COM1, the CMOS clock and an 8042 whose keyboard only
DOS programs get. The register definitions are those of krnl's drivers (`include/hw/`). Ports and addresses without a
device read as ones. A guest ends the VM by a reset (8042, port 0xCF9 or 0x92, triple fault), by HLT with interrupts off
on all CPUs, or by ACPI's S5 (a write of 0x2000 to port 0x604).

A DOS program has one CPU without a local APIC, and all of its machine runs in one thread. For kernels there are also:

- **CPUs** (`cpu.cc`), up to 254, all cores of one package. Each has a thread, which runs the guest, carries out its exits
  and sleeps while it halts. Others get it out of both with `Cpu::signal()`: it counts, and a CPU that is about to enter
  the guest or to sleep looks at the count again. INIT and startup messages are carried out by the CPU's own thread.
- **Interrupts**: a local APIC per CPU (`lapic.cc`; xAPIC and x2APIC, with the TSC deadline) and an I/O APIC of 24 pins
  (`ioapic.cc`, the timer at pin 2). MSI-X messages go to the local APICs directly. The 8259A reach the first CPU through
  its LINT0. CR8 is not connected to the APIC's task priority; Linux and krnl do not use it.
- **ACPI** (`acpi.cc`): the CPUs, interrupt overrides, the PCI bus with its ranges and routes, the PM timer, power off and
  reset. The RSDP is at 0xF0000.
- **Time**: CPUID leaf 0x40000010 has the TSC frequency in kHz, and the leaves from 0x40000100 offer KVM's clock
  (`kvm_clock.cc`), by which Linux knows the frequency without measuring it.
- **PCI** (`pci.cc`, configuration mechanism #1): each device has I/O ports from 0xC000, memory from 0xE0000000 with its
  MSI-X table, and without MSI-X a level-triggered interrupt, 11, 10, 9 or 5.
- **VirtIO** (`virtio.cc`): devices are transitional, 1.x or legacy, with indirect descriptors and event indices. The disk
  has a queue for each CPU and four threads that carry out requests at once. It writes zeroes without data from the guest,
  and discards if it is a block device (`/dev/blkN`, `/dev/blkNpM`) whose drive can. A notification only wakes the threads
  (`virtio_workers.cc`), which the shared directories use as well. The kick register is a port, and in memory once more for
  drivers such as krnl's that map a single BAR.

**Memory** comes with its first use: it is a `kShmLazy` object of the kernel (docs/memory-management.md), so `-m` may exceed
what the host has free. The kernel fills in missing pages without an exit to `vrtl`, in blocks of 2 MiB with one nested
page table entry each where it can. The balloon (`virtio_balloon.cc`) returns it: Linux reports memory it has freed about two
seconds later, and when less than 1/16 of the host's memory is free, the guest is asked to give up more, such as its file
caches, until 1/8 is. A guest that needs more than the host has left ends with a message. DOS programs in VM86 get all of
their memory at the start.

A lock guards the 8259A, 8254, UART, CMOS, 8042, VGA and I/O APIC; threads of PCI devices take it after their own locks,
never before. With several CPUs the interpreter carries out one instruction at each exit and there is no JIT, since its
accesses to RAM are not atomic.

## The RISC-V machine

On `riscv64` with the hypervisor extension `vrtl --kernel FILE` runs a Linux `Image` (entered at its start with the
hart in `a0` and the device tree in `a1`) or an ELF kernel as krnl's, with `--memory`, `--append`, `--initrd`, `--smp`,
`--disk`, `--share`, `--9p`, `--net`, `--mac`, `--publish`, `--vsock` and `--sound` as above. The sources are in
`user/vrtl/riscv/`; the devices, the network, the PCI bus and the console are the files the PC uses.

| Address | What |
|---|---|
| `0x03000000` | PCI I/O ports, 64 KiB |
| `0x0C000000` | PLIC: 64 sources, one supervisor context per hart |
| `0x10000000` | 16550 UART, source 10 |
| `0x30000000` | PCI configuration space (ECAM), one bus |
| `0x40000000` | PCI memory |
| `0x80000000` | RAM; the initrd at its end, the device tree below it |

The VirtIO devices are PCI devices, with their interrupts at the PLIC from source 32 on. The guest's supervisor calls
`vrtl` as its SBI (`riscv/sbi.cc`, version 1.0): Base, TIME, IPI, RFENCE, HSM, SRST, DBCN and the legacy console and
timer calls. Each hart is a thread: it serves the timer from the host's counter, waits in `wfi` for an interrupt that
the guest has enabled, and starts and stops with the HSM calls. The device tree names `rv64imafdc` without `sstc`,
so the guest sets its timer by SBI.

Not there: a screen and input devices (the files of both include the PC), console input by SBI (the UART has it), and
message interrupts.

## The AArch64 machine

On `aarch64` where the kernel was started in EL2 ([vm.md](vm.md#aarch64)) `vrtl --kernel FILE` runs a Linux `Image`
(Documentation/arch/arm64/booting.rst: loaded at its `text_offset` from the start of RAM, entered in EL1 with the MMU
off and the device tree in `x0`) or an ELF kernel as krnl's, with the options of the RISC-V machine; `--smp` takes up
to 8 CPUs where the host has a GICv2, and as many as the kernel runs where it has a GICv3. The sources are in `user/vrtl/arm64/`. What both machines share is `board.cc`: the
thread of the console with the 16550, the PCI bus, where the initrd and the device tree go, and the common nodes of
the tree.

| Address | What |
|---|---|
| `0x08000000` | GIC distributor: 64 interrupts, 32 of them shared |
| `0x08010000` | GICv2 CPU interface |
| `0x080A0000` | GICv3 redistributors, 128 KiB for each CPU |
| `0x09000000` | 16550 UART (`ns16550a`), interrupt 33 |
| `0x10000000` | PCI memory |
| `0x3EFF0000` | PCI I/O ports, 64 KiB |
| `0x3F000000` | PCI configuration space (ECAM), one bus |
| `0x40000000` | RAM; the initrd at its end, the device tree below it |

The interrupt controller is the [kernel's](vm.md#the-interrupt-controller), of the version of the host's GIC: a GICv2
(`arm,gic-400`) or a GICv3 (`arm,gic-v3`) in the device tree, and no access of the guest to it is an exit to `vrtl`,
which has no controller of its own (without the kernel's it does not start). `vrtl` tells the kernel the lines that
change (`kVmSetIrq`): the UART's and those of the VirtIO devices, PCI devices with interrupts 35 to 38.

Each CPU is a thread (`arm64/vcpu.cc`), which the kernel holds while the CPU waits in WFI. The guest has its virtual
timer and its interrupt 27 from the kernel. The physical timer (interrupt 30, which krnl uses)
traps and is emulated on the host's counter, which the guest reads without an exit (`arm64/sysreg.cc`): its thread
runs the CPU until the timer is due at most, and tells the kernel the timer's line. Debug
registers and `ACTLR_EL1` read as zero and ignore writes, as do the cache instructions by set and way; any other
register that traps, as those of the PMU, gives the guest the exception of an undefined instruction. The ID registers
are the kernel's to answer.

The firmware is PSCI 1.0 (`arm64/psci.cc`, DEN 0022), called by HVC as the device tree says, or by SMC: `PSCI_VERSION`,
`PSCI_FEATURES`, `CPU_ON`, `CPU_OFF`, `CPU_SUSPEND` (every state is a standby, as WFI: `kVmRunWait`), `AFFINITY_INFO`,
`MIGRATE_INFO_TYPE`, `SYSTEM_OFF` and `SYSTEM_RESET`. No call makes a CPU wait for another one: `CPU_ON` leaves
the entry for the thread of the CPU and returns, and TLB invalidations are broadcast by the hardware (`HCR_EL2.FB`), not
calls as the remote fences of SBI.

Not there: message interrupts (an ITS or a GICv2m frame), a PL011, a real-time clock, a screen and input devices, AArch32 kernels,
hardware breakpoints and single steps in the guest (its debug registers are not there), and an initrd outside of the
window that booting.rst asks for with more than 32 GiB of memory. Tested in QEMU (TCG) only, with `-cpu cortex-a57`
and `max`.

## Windows CD-ROM and Win16 multimedia

Run the installed executable from its writable directory. The first
`--cdrom` is drive D. Use the CUE file for mixed-mode discs and leave
the referenced BIN files beside it. A directory or a data-only ISO
provides files but has no audio tracks.

```sh
vrtl -m 128 --screen window --cdrom /media/game/disc.cue GAME.EXE
```

By default, Win16 GlobalAlloc reserves a full 64 KiB segment for
each small allocation and zeroes the unused space. This keeps wrapped
16-bit offsets within the segment. GlobalSize still returns the
requested size. Set
`VRTL_WIN16_FULL_SEGMENTS=0` to conserve guest RAM and enforce the
requested segment limit. See `tests/vrtl/winglobal.asm` for a
standalone regression test.

In windowed mode, Win16 GetOpenFileName lists matching files in
the requested directory. Applications can filter for saved games,
maps or scenarios using filename patterns. Double-click
a file or select it and choose Open. The arrow keys, Page Up, Page Down,
Enter and Escape also work. The picker supports one file at a time.
Press Enter or double-click a folder, parent entry or drive to navigate.
GetSaveFileName adds the default extension and asks before replacing an
existing file. Open and Save support Win16 hooks and packed templates.
The fixed layout shows template captions and up to three extra labels or
buttons. Private profiles persist in the guest directory.

WinExec launches NE, PE32 and DOS MZ programs with the current vrtl
executable when invoked by path. Each program runs in a separate process.
WaitEvent services input and timers in the current task. The final
FreeLibrary releases the module's selectors, resources and exports.
TOOLHELP enumerates modules and walks BP-linked stack frames. Hardware
Win16 guests can register an x87 interrupt handler through WIN87EM.

Win16 menu bars reserve client space. Popup menus call the owner to
initialize, measure and draw items. Submenus open sequentially. Stock
and resource cursors use the window manager's 32 by 32 monochrome
cursor protocol. An older wm-srv keeps its own pointer. Carets support
bitmap masks and a configurable blink interval.

CreateDC supports display and in-memory Letter printer pages at 96 dpi.
There is no physical print spooler. The font loader accepts TrueType
and Windows 2.x/3.x monochrome FNT files, including NE FON libraries.
Palette animation tracks indexed transfers on the RGB display. It skips
pixels that have since changed color.

Assemble `tests/vrtl/winapi.asm`, `tests/vrtl/winkernel.asm` and
`tests/vrtl/winpicker.asm` using `nasm -f bin` and run each with
`vrtl --screen none` in a writable scratch directory. Use WKERNEL.EXE
as the kernel test filename because it reloads its own NE image. Run
it with hardware virtualization to check the x87 interrupt handler.
The API test writes W16TEST.BIN and W16TEST.INI. The tests return zero
on success. The host test `vrtl_fnt_test` checks bitmap font parsing.

Windows and DOS share ISO-9660 reads and CD audio playback. Win16
programs can enumerate drives with DlgDirList and access CD audio
through MMSYSTEM. The Win16 layer also handles PCM WAV files and
Indeo 4 (IV41) AVI movies with optional unsigned 8-bit PCM. Both
MCI playback and direct AVIFile/Video for Windows decoding are
supported for these movies. For indexed WinG playback at native size,
the decoder also supports single-tile IV41 transparency masks.
Other AVI codecs are unsupported.
The adapted FFmpeg sources and their license are in
`user/vrtl/x86/iv41/`.

Run `tests/host/vrtl-test/build.sh` to build `vrtl_cd_test` and
`vrtl_avi_test` under `objs/host/bin/`. The AVI test also accepts
paths to IV41 clips. For the Win16 integration test, assemble
`tests/vrtl/winmedia.asm` with NASM and follow the media layout
described in its header. The test uses `--sound none` to exercise
playback without audible output.

## Win32 timestamp counter

On VT-x and SVM, `--tsc-max-mhz auto` keeps the Win32 timestamp counter within the
range of legacy calculations that triple a frequency in Hz using unsigned 32-bit
arithmetic. Grand Prix Legends does this while rounding the frequency. The limit
is 1431 MHz. This opt-in mode selects the smallest power-of-two divisor that
fits the host rate under the limit. For example, 3300 MHz becomes 825 MHz.
A slower host already under the limit keeps native counter reads.

Use `--tsc-max-mhz N` to set another ceiling in MHz or omit it for native timing.
The option scales RDTSC, RDTSCP and the reported counter rate together.
The DOS options `--mhz` and `--cycles` pace instruction execution separately.

## DOS

`vrtl FILE [ARGS]` runs a `.COM` or `.EXE` program (which of them, the file itself tells) with a BIOS and DOS 5 of
`vrtl`'s own:

```
vrtl command.com
vrtl sort.com < text.txt > sorted.txt
```

Each vector points to a stub of an `OUT` and `IRET` in ROM, and `vrtl` performs the service at that `OUT`: the same way
on every backend. A service that has to wait goes back into its stub to `HLT`, so interrupts arrive meanwhile. The timer
(IRQ 0, 18.2 Hz) and the keyboard (IRQ 1) are those of the machine, and programs may take over their vectors.

- **Files**: drive C is the current directory of the host, and `..` does not lead out of it (symbolic links do). A program
  starts there, wherever it is itself, and one that a `.bat` file starts in the directory of that file. Names are
  found in any case; new ones get small letters. A name that DOS cannot have (8.3) shows as two of its characters, a
  hash and `~1`, and opens by that. The functions for long file names of Windows 95 (`dos_long.cc`, INT 21h AH=71h) have
  the names as they are; those for the times of a file and for deleting by a pattern are missing. The file control blocks
  of DOS 1 work on the current directory (`dos_fcb.cc`).
- **Memory**: the chain of memory blocks in the lower 640 KiB. `-m` sets the size of the whole memory.
- **Extended memory** (`xms.cc`): XMS 3.0 has all memory above the high memory area, so INT 15h reports none. Blocks are
  guest memory at the address that locking tells, from one allocator (`high_memory.cc`) that the DPMI host uses, too.
  Address line 20 is always open, and there are no upper memory blocks.
- **Expanded memory** (`ems.cc`): `--ems MIB`, 8 by default, by LIM EMS 4.0 with the page frame at D000h. The pages are
  mapped into the guest (`Vm::show`). Functions 5Bh and 5Dh, for operating systems, are denied.
- **Programs** start others (INT 21h, AH=4Bh), load them only, as debuggers do, or load overlays. The exit code of the
  first one is that of `vrtl`.
- **Speed**: a software CPU runs as fast as it can, and `--mhz` slows it down. Programs of Turbo Pascal 7 count how often a
  loop runs in a tick of the clock, for `Delay`, and end with "runtime error 200" where the CPU is too fast for the
  count. `vrtl` finds that division when the program starts, makes it itself, and gives a software CPU the greatest speed
  that fits, so the delays are right. On VT-x and SVM they are too short.
- **Input and output**: typed bytes become key strokes, escape sequences those of cursor and function keys. If the input is
  a file or pipe, the functions of DOS read it directly. Output goes to the terminal, and to the text screen at B800:0000.

- **Screen**: `vrtl` draws the picture 60 times a second into a window of the desktop (wm-srv), or without one into the
  middle of the display (gpu-srv). By default that shows only graphics and text goes to the terminal; `--screen window`
  shows both, `--screen none` neither. `--screen term` draws the text modes on the terminal (`term_screen.cc`) with
  the 16 colors of the terminal and the characters as UTF-8, and has the window for graphics. Keys come from the window or the terminal.
- **Mouse** (`mouse.cc`): the driver of INT 33h has the pointer of the window, at the same place: position, buttons, ranges,
  motion counters and a program's handler, which interrupt 12 calls. Where a program shows the pointer, `vrtl` draws an
  arrow; the shapes that a program sets are not used. Outside the window, and without one, the mouse does not move, so a
  game cannot turn further than the window is wide.
  - **VGA** (`vga*.cc`): all modes of INT 10h, 00h to 07h and 0Dh to 13h. The picture follows the registers, so modes that
    programs make themselves work, too: mode X in its sizes, split screens, panning, 200, 350 and 400 lines of text with
    up to 50 rows, two fonts, underlined characters. The retrace bits come at the rate that the registers give (60 or
    70 Hz). Colors that a program changes more than once per frame show on the lines where it changes them (bars, skies,
    a status line with a palette of its own); it sees each line go by, also where the host runs it too late. Changes of
    the other registers within a frame do not show.
  - **VBE 2.0** (`vbe.cc`, `bios_vbe.cc`): 8, 15, 16, 24 and 32 bits per pixel from 320x200 to 1280x1024, 16 colors with
    planes, and text with 132 columns or 60 rows. The 8 MiB of memory are at an address of their own (`PhysBasePtr`) and,
    64 KiB at a time, at A0000h. Both are mapped into the guest (`Vm::show`), so accesses do not exit. Protected mode can
    call the code of function 0Ah. Function 0Bh and later ones are missing.

```
echo start gpu-srv > /proc/svc
cd /dos; vrtl 3DBENCH2.EXE
```

INS and OUTS exit without data (`io_size` 0), and the interpreter carries them out.

With planes the window at A0000h is taken out of the guest's memory (`kVmMapNone`), and each access exits. `Interpreter`
(`interp.cc`, with the decoder in `x86_decode.cc`) then carries out that instruction and the ones after it as long as
they keep using the VGA, which saves an exit for each pixel. Instructions that it does not know, or that fault, stay
with the CPU.

Translated code reaches the memory of mode 13h, CGA and text as it does all RAM, and that of VBE by the pages that it has used
(`tests/vrtl/svgabench.asm` times these).

A DOS program's accesses to the planes go from the interpreter's page straight to the VGA, and REP STOS and REP MOVS do a
run of them within a page at once. `tests/vrtl/planebench.asm` times them: 64 million bytes take 0.3 s as a fill or copy
and 1.0 s by single instructions of translated code, on the machine where memory takes less than 0.05 s. Translated code
still calls a function for each access; DOOM, which copies each frame to the planes, makes 2.7 million a second.

## The JIT

Code that the interpreter has carried out often is translated: `Jit` (`jit.cc`) follows the direct branches from there,
`Lowering` lowers that region to RIR, and rivr's JIT compiles it for the host. `--no-jit` leaves all to the interpreter.

- The registers are in `JitState` between blocks and in values within them. Flags are computed when something reads
  them, from the last operation that set them (`FlagOp`).
- Accesses to RAM go through a table of pages (`JitState::Line`) after the segment's limit; the VGA, page crossings and
  whatever may fault are calls into the interpreter's own functions (`jit_calls.cc`). So are rare instructions: a new
  one works with the interpreter's `step()` first, and gets its lowering in `jit_insns.cc` where it pays.
- An access that fails returns to the interpreter before its instruction, with the exact state.
- Before each run a region's code is compared with what was translated. An instruction whose immediate or displacement
  the program changes, as DOOM does for its loops, reads them from the code. A write into the running region leaves it.

The x87 has its 80-bit registers, with the precision, the rounding and the flags of the control word (`x87.h`, `f80.h`).
Each region is compiled for what it finds (`Fpu`):

- exceptions masked and an x86-64 host: the guest's instructions, run by the host's x87 (`jit_x87_host.cc`)
- 53 or 24 bits of precision and registers that doubles hold exactly: the host's doubles
- 64 bits of precision and a 64-bit host: the significand and the exponent in two registers (`jit_x87_soft.cc`)
- all else: calls into `x87.cc`, which computes with integers

`tests/host/vrtl-test` compares the JIT with the interpreter on random programs, and checks the pictures of all video modes.

- **DPMI**: on VM86, where the CPU has protected mode only in ring 3 (`kVmCapUser32`), `vrtl` is a DPMI 0.9 host for 16
  and 32-bit programs. Real mode stays in VM86. The kernel runs the client's code in ring 3 with an LDT of its own
  (`kVmSetLdt` checks each descriptor), linear addresses are the guest's physical ones, and every fault comes to `vrtl`
  (`kVmExitFault`): INT n, the host's entry points, exceptions, and ports and CLI, which the interpreter carries out. As
  the CPU ignores IF in POPF there, the interpreter also runs the code between CLI and STI or POPF. One client at a time.

DOOM (DOS/4GW) runs with SVM, where DOS/4GW switches to protected mode by itself, and on VM86 as a DPMI client:
`vrtl DOOM.EXE`, both with music and effects. Second Reality runs with "SoundBlaster" chosen in its setup.

The files of `DOS/` (`DOS_DIR=`) at the top of the source tree, which git does not have, come into `/dos` of the test image.
`make ARCH=x86 INTERACTIVE=1 GUI=1 usb-image DOS_DIRS="DOOM 2ND"` puts whole directories on the USB image, as `/dos/doom` and `/dos/2nd`.

`--disk FILE[,ro]` gives a DOS program an image or block device as a hard disk of INT 13h (`bios_disk.cc`), by cylinder, head
and sector and by 64-bit sector numbers. DOS itself has no drive on it, and there are no diskette drives. A function that is missing is reported.

## Screen of kernels

With `--screen auto`, the default, and a display on the host, a kernel has a VirtIO GPU without 3D (`virtio_gpu.cc`) and a
VirtIO input device with a keyboard and a mouse (`virtio_input.cc`). What the guest shows on its one screen of 1024x768 is in
a window of the desktop (`window.cc`), or without a desktop in the middle of the display. `vrtl` draws what the guest has
flushed, up to 60 times a second, with the guest's cursor. Keys and the mouse come from the window; the mouse moves by the
distance that the pointer of the host has moved, so the two pointers are at different places. Closing the window ends the
guest. `--screen none` leaves the devices out.

krnl as a guest uses the card by `gpu/drivers/virtio-gpu/scanout_2d.cc`. Linux 7.3 uses it by `virtio_gpu` with the console of
its frame buffer, and the input device by `virtio_input` (`tests/vrtl/linux-x86_64.config` has them; `input` of
`tests/vrtl/init.c` prints the events). The card has no EDID.

## Sound

With `--sound auto`, the default, a guest has a sound card if the host has one ([sound.md](sound.md)); `none` leaves it out.

- **DOS programs** have a Sound Blaster 16 (`sb16.cc`, `BLASTER=A220 I5 D1 H5 P330 T6`) with DSP 4.05: 8 and 16 bits, mono
  and stereo (also by the switch of the Sound Blaster Pro), by single and auto-init DMA of the two 8237A (`dma.cc`), direct
  output, and ADPCM of 2, 2.6 and 4 bits (`sb_adpcm.h`). The program's thread moves the samples by the clock, and 0.5 %
  faster or slower when the host's card drifts away from it. The mixer has the volumes of the samples and the FM part, and
  the output gain; its levels at reset are the full volume of the host. Recording takes what the first card of the host
  records (`sound_in.cc`), and gives silence without one.
- **FM** (`opl.cc`): writes to the OPL3 at 388h and 220h go to `/dev/snd/opl3` of the host with their times. `vrtl` has the
  timers and the status only: the sound comes from a real chip, whose volume the mixer does not change, or from the
  synthesizer of `snd-srv`.
- **MIDI** (`midi.cc`): the MPU-401 at 330h in UART mode and the MIDI commands of the DSP go to `/dev/snd/midi`. What a
  real port of the host receives comes back to the program, also with interrupts and time stamps of the DSP; that has not
  run with a device yet.
- **Kernels** have a VirtIO sound card (`virtio_snd.cc`) with 4 output streams, each a stream of the host. A buffer returns
  to the guest when the host has played it.

`scripts/test-snd.py dos guest` measures the tones of `tests/vrtl/sndtest.asm` and of two programs of a krnl guest in what the
host's card plays.

## Network

`--net user` adds a VirtIO network card on a network of its own, 10.0.3.0/24. `vrtl` is the router there (10.0.3.2) and
gives the guest the address 10.0.3.15 and the name server 10.0.3.3 by DHCP. It ends the guest's TCP connections and UDP
flows and carries their data over sockets of the host, which needs neither rights nor configuration there. 10.0.3.2 also
stands for the host itself (its 127.0.0.1), 10.0.3.3 for the name server of the host.

`--publish 8080:80` leads port 8080 of the host to port 80 of the guest, `127.0.0.1:8080:80` only that of one address, and
with `/udp` behind it datagrams. The guest sees the address of the peer, or 10.0.3.2 for programs of the host. ICMP echo is
answered by the router only, and there is no IPv6. The network is not the usual 10.0.2.0/24 as krnl itself often runs in it.

The card takes checksums and segmentation (TSO) off the guest and gives it large segments in mergeable buffers. It has a pair
of queues for each CPU, up to 8, and a thread with a NAT of its own for each pair (`VirtioNet::Lane`). The guest's TCP flows
are spread over these by a hash; UDP and all else belong to the first.

`--net bridge=eth0` (or a bridge of its own, `bridge=br0`, see [networking](networking.md#ethernet-ports-and-bridges)) makes the guest a station of the network at an Ethernet interface, with an address by the DHCP server
there. Its card gets a random address unless `--mac` gives one. The frames go through `/dev/net/eth0/port`
([networking.md](networking.md)), which reaches the host as well. The card has one pair of queues then and no offloads.
WiFi cannot do this, as an access point takes only the address that has associated.

## Sockets between host and guest

`--vsock on` lets programs of the guest (CID 3) connect to the host: port N of CID 2 is the TCP port N at 127.0.0.1.
`--vsock 7000:5000` leads connections to the TCP port 7000 of the host to port 5000 of the guest's vsock. The device
(`virtio_vsock.cc`) has one thread; `vsock.cc` has the connections with their flow control, and those that `vrtl run` uses.

Each guest with a kernel has a VirtIO source of random numbers, `/dev/urandom` of the host (`virtio_rng.cc`).

## Shared directories

`--share NAME=DIRECTORY` offers a directory by virtio-fs, `--9p` by 9P2000.L for guests without it. In the guest:

```
mount -t virtiofs NAME /mnt
mount -t 9p -o trans=virtio,version=9p2000.L,msize=262144 NAME /mnt
echo start p9-srv > /proc/svc        # krnl: the first --9p directory, at /host
```

virtio-fs is the faster one: Linux splits the reads of a 9P mount without a cache into pages. Both devices translate
messages (`include/abi/{fuse,p9}.h`) into calls of a `Share` (`share.cc`), which knows files by numbers that it gave the
guest and by the name in their directory. A guest cannot leave its directory: names with a `/` and `..` are refused, no
symbolic link is followed or opened, and a lock keeps a guest from replacing part of a path while another thread uses it.
That holds for one guest: do not give the same writable directory to guests that must not trust each other, as the second one
could put a link in place between the check and the use.

Owners and permissions are those of the host's files, and `vrtl` acts as root: whoever is root in the guest is so for the
files in the directory. Missing are hard links, device nodes, extended attributes and files over 4 GiB, which krnl's file
calls do not have, and DAX. A file that is open stays usable after its removal. The guest keeps attributes for a second, so
changes by the host appear with that delay.

## Interrupts and time

`kVmRun` returns with every exit, whether the guest can take an interrupt (`irq_ready`). `vrtl` injects the PIC's vector
then, and asks for an exit as soon as it can take one otherwise (`kVmRunIrqWindow`). `limit_us` ends a run at the next
tick of the guest's timers. `kVmKick` makes a run of a CPU, or its next one, return at once. HLT waits for the next tick
or a signal in a futex. For DOS it waits in `poll()` for that tick or for input of the terminal, which is looked for each
10 ms while the program runs.

Each exit reads the kernel's clock. With the HPET under an emulator that alone costs some 50 us, and a guest that reads
the PIT in each tick makes no progress. Give the outer krnl the option `tsc` there.

## Windows and Linux programs

`win*.cc` performs the functions of the Windows libraries that a 16 or 32-bit x86 program imports, `linux_abi.cc` the system
calls of a static or, with `--sysroot`, dynamic Linux program. Both read and write the guest's memory in the guest's byte
order: `Vm::load` and `Vm::store`, `abi::Le` in structures, `LinuxAbi::get` and `LinuxAbi::put` with the widths of the fields.
On big-endian hosts OpenGL draws the arrays of a program element by element, without buffer objects.

A Windows program runs as on Windows 98, with 128 MB of memory if `-m` does not say otherwise:

```
vrtl BIN/RIVR.EXE --target x86-64 -O2 x.rv -o x
vrtl --env LIB=C:\\LIB --cwd src BUILD.EXE
```

- **Directories**: a console program starts in the current directory of the host, which is drive C; the directory of the
  program itself becomes drive D if it is elsewhere. A program with windows starts in its own directory. `--cwd DIR` starts it
  in another one, `--drive LETTER=DIR` adds drives.
- **Environment**: `--env NAME=VALUE` sets a variable, `--env NAME` removes one, `--env -` all of them; for DOS programs, too.
- **Child processes** (`win_process.cc`): each is another `vrtl` with the same options, drives and memory size, with the standard
  handles, the environment and the directory that its parent gives. Exit codes above 255 lose their upper bits.
- **Files**: names and texts in the ANSI code page, UTF-16 and UTF-8. `NUL`, `CON`, `CONIN$` and `CONOUT$` are devices.

## Test

```
make ARCH=x86_64 INTERACTIVE=1 build/x86_64-efi/krnl.bzImage build/x86_64/user/ext2_{vrtl,cat,cp,mkdir,fetch,ping,sleep}.elf
scripts/test-vrtl.py --linux bzImage --linux64 bzImage64 --image alpine   # SVM in QEMU, nested in KVM
scripts/test-vrtl.py --linux bzImage --accel tcg --cpu max   # SVM emulated by QEMU
scripts/test-vrtl.py --linux bzImage --bochs .../bin/bochs   # VT-x emulated by Bochs
scripts/test-vrtl.py --linux bzImage --bochs .../bin/bochs --bochs-cpu corei5_lynnfield_750   # no unrestricted guest
make ARCH=x86 INTERACTIVE=1 build/x86-pc-bios/krnl.elf build/x86/user/ext2_{vrtl,cat,cp,mkdir,sleep}.elf
scripts/test-vrtl.py --arch x86                          # VM86
scripts/test-vrtl.py --arch x86 --linux bzImage --bochs .../bin/bochs   # a Core Duo: VM86, and VT-x without EPT
```

Every other machine runs the DOS tests and programs of rivr's test suite for DOS and Windows (`make -C rivr` first):

```
make ARCH=ppc64 INTERACTIVE=1; make ARCH=ppc64 build/ppc64/user/ext2_{vrtl,cat,cp,mkdir,sleep}.elf
scripts/test-vrtl.py --arch ppc64
```

Bochs has to be configured with `--enable-x86-64 --enable-cpu-level=6 --enable-pci --enable-avx --enable-vmx=2
--with-nogui`. VT-x has not run on a real Intel CPU yet, and several CPUs, or their start without unrestricted guest, are not verified on it. The Bochs of a
distribution may lack VT-x (T2's does): the kernel then reports only VM86.

```
make ARCH=riscv64 INTERACTIVE=1
tests/vrtl/mk_linux.sh LINUX-SOURCE OBJECT-DIR riscv64   # by clang, LLVM=1
scripts/test-vrtl.py --arch riscv64 --linux64 OBJECT-DIR/arch/riscv/boot/Image   # the H extension emulated by QEMU
```

```
make ARCH=aarch64 INTERACTIVE=1
tests/vrtl/mk_linux.sh LINUX-SOURCE OBJECT-DIR aarch64   # by clang, LLVM=1
scripts/test-vrtl.py --arch aarch64 --linux64 OBJECT-DIR/arch/arm64/boot/Image   # EL2 emulated by QEMU; --cpu max for more features
```

The AArch64 test runs the same as the RISC-V one, with four and two CPUs, and before them `tests/vrtl/arm64_guest.S`:
a kernel that reads a register of the PMU, checks the exception it gets and powers off by PSCI.

The RISC-V test runs the interface test, Linux with four harts (console, timer, disk, the NAT in both directions), a
krnl guest with two harts (disk, 9P, network behind the NAT) and one on a bridge. QEMU's `virt` gives krnl one disk
there, so the test of discards on a second one is left out.

`tests/vrtl/mk_linux.sh LINUX-SOURCE OBJECT-DIR` builds the Linux guest: a small i386 kernel with
`tests/vrtl/init.c` as its only program. With `x86_64` as a third argument it builds an SMP kernel with what containers
need, for `--linux64`, and its `guest-initrd` and `container-initrd`. `--image` takes a directory with Alpine Linux. The i386 guest runs on a bridge, the x86_64 one behind the NAT with published ports.
