// ABI for boot-discovered platform devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace abi {

// kDevMap with a boot-discovered device index in aux[0].
inline constexpr uint32_t kDevMapPlatform = 18;
// Read the platform slot switch without mapping the shared GPIO bank. Returns
// 0 or 1, or kErrNotImpl when there is no switch.
inline constexpr uint32_t kDevMapMediaPresent = 19;
// Optional DMA frames after the two fixed boot scanouts. aux[0] selects
// slot 0/1, aux[1] selects query, acquire or release. addr returns DMA PA.
inline constexpr uint32_t kDevMapScanout = 20;
enum class ScanoutOp : uint32_t { Query, Acquire, Release };
// Devicetree property of the node of platform device aux[0], with the capability of kDevMapPlatform.
// aux[1]/aux[2] = name address and length (no NUL). addr/len = the raw big-endian value. Returns its length;
// len 0 only asks for it, a shorter buffer gets kErrTooBig. kErrNoEnt: no such property, kErrNotImpl: no node.
// The name "/" stands for the path of the node, below which /dev/dt has all others.
inline constexpr uint32_t kDevMapDtProp = 22;
// Entry Sqe::offset of a phandle list such as "clocks" or "nvidia,hpd-gpio", called as kDevMapDtProp. The name may
// go on with a NUL and the #cells property of the targets ("#gpio-cells"); without, entries are single phandles.
// addr/len = DtPhandleTarget, then its cells in host order. kErrNoEnt also for absent entries or targets.
inline constexpr uint32_t kDevMapDtPhandle = 23;
// Invalidates translations of address space ID aux[1] (0xFFFF: all) for [aux[2], aux[2] + offset) by broadcast TLBI,
// for coprocessors that snoop it (Apple AGX UAT). aux[0]: a platform device index of such a device the caller may map.
inline constexpr uint32_t kDevMapGpuTlbi = 24;
// Maps the region of entry Sqe::offset of the "memory-region" list of platform device aux[0], a /reserved-memory node,
// like kDevMapPlatform: addr/len = PlatformDevInfo (kind 0, the region's base and size).
inline constexpr uint32_t kDevMapPlatformRegion = 25;
// HAL service for the driver of platform device aux[0], e.g. the hypervisor calls of a device the hypervisor owns:
// addr/len = PlatformCall. The HAL decides per device kind which ops exist and checks their arguments.
inline constexpr uint32_t kDevMapPlatformCall = 27;
inline constexpr uint32_t kPlatformCallDataMax = 512;
// Firmware backlight, console servers only. aux[0] selects the operation.
inline constexpr uint32_t kDevMapConsolePanel = 29;
inline constexpr uint32_t kPanelProbe = 0, kPanelBlank = 1, kPanelWake = 2, kPanelFrame = 3;
inline constexpr uint32_t kDtNamesMax = 256;           // aux[2] stays below it
inline constexpr uint32_t kDtNotPlatform = 0xFFFFFFFFu; // DtPhandleTarget::dev_index of other nodes
enum PlatformDeviceKind : uint32_t {
    kPlatformOhci = 1, kPlatformEhci, kPlatformSun8iEmac,
    kPlatformA64AudioDai, kPlatformA64AudioDigital, kPlatformA64AudioAnalog, kPlatformA64AudioDma,
    kPlatformMali400, kPlatformA64De2Mixer1,
    kPlatformSunxiMmc = 12,
    kPlatformSdhci = 13,
    kPlatformDwc2 = 14,
    kPlatformBcmGenet = 15,
    kPlatformBcmPwmAudio = 16, // PWM block behind a headphone jack, compat: kBcmAudio*
    kPlatformBcmSdioWifi = 17,
    kPlatformBcmBtUart = 18,
    kPlatformBcmI2c = 20,
    kPlatformBcmSpi = 21,
    kPlatformBcmThermal = 22,
    kPlatformBcmVc4Disp = 23,
    kPlatformSunxiDe2 = 30,
    kPlatformSunxiTwi = 31,
    kPlatformDwMmc = 40,
    kPlatformRkGamepad = 41,
    kPlatformRk817Audio = 42,
    kPlatformRkVop = 43,
    kPlatformMaliBifrost = 44,
    kPlatformPvrRogue = 45,
    kPlatformStarFiveGmac = 46,
    kPlatformEspScsi = 47,
    kPlatformJh7110I2c = 48,
    kPlatformSunFfb = 49, // Sun Creator/Creator3D (SUNW,ffb) and Elite3D (SUNW,afb) on UPA
    kPlatformSgiImpact = 50,  // XIO widget part 0xc003, mmio_va: its small window
    kPlatformSgiOdyssey = 51, // XIO widget part 0xc013
    kPlatformBcmV3d = 52,     // Broadcom V3D: hub, core 0 and its AXI bridge or power sequencer, compat names the SoC
    kPlatformBcmPm = 53,      // BCM2711/2712 power manager, for the V3D power domain
    kPlatformQcomAdreno = 54, // Adreno GPU node, compat: its compatible (qcom,adreno-*)
    kPlatformMaliValhall = 55, // Arm Mali CSF (arm,mali-valhall-csf), first irq: job
    kPlatformNextEsp = 56,     // NeXT NCR53C90 ESP SCSI + DMA
    kPlatformNextEnet = 57,    // NeXT Fujitsu MB8795 Ethernet + DMA
    kPlatformX68kSpc = 58,     // Sharp X68030 Fujitsu MB89352 SPC SCSI
    kPlatformX68kNeptune = 59, // Sharp X68030 Neptune-X DP8390 Ethernet
    kPlatformPdmEsp = 60,      // NuBus PowerMac PDM NCR53C94/53CF94 ESP SCSI + AMIC DMA
    kPlatformPdmMace = 61,     // NuBus PowerMac PDM Am79C940 MACE Ethernet + AMIC DMA
    kPlatformPerformaEsp = 62, // NuBus PowerMac Performa 5200/6200 NCR53C96 ESP SCSI
    kPlatformF108Ata = 63,     // NuBus PowerMac F108/Baboon ATA
    kPlatformM2Scsi = 64,      // NuBus PowerBook M2 NCR5380 SCSI
    kPlatformPdmFb = 65,       // NuBus PowerMac PDM Ariel II / HPV framebuffer
    kPlatformValkyrieFb = 66,  // NuBus PowerMac Performa 5200/6200 Valkyrie framebuffer
    kPlatformNextFb = 67,      // NeXT 2bpp mono / 16bpp color / NeXTdimension framebuffer
    kPlatformX68kFb = 68,      // Sharp X68030 GVRAM framebuffer
    kPlatformTegra = 69,       // NVIDIA Tegra20/30 block of the GPU driver: compat names it (host1x, gr2d, gr3d, dc, hdmi, car, pmc, mc)
    kPlatformMagicst2Scsi = 70, // Samsung MAGIC Station II WD33C93 SCSI
    kPlatformMagicst2Lan = 71,  // Samsung MAGIC Station II Intel 82596 Ethernet, mac: from the NVRAM
    kPlatformMagicst2Fb = 72,   // Samsung MAGIC Station II frame memory, Bt459 RAMDAC and TMS34020: compat names the part
    kPlatformMagicst2Kbd = 73,  // Samsung MAGIC Station II i8042: data at +0, status and command at +8, keyboard port only
    kPlatformMagicst2Dma = 74,  // Samsung MAGIC Station II 82380 DMA registers and DMA buffer SRAM: compat names the part
    kPlatformMagicst2Fdc = 75,  // Samsung MAGIC Station II Intel 82077 floppy disk controller: register n at 8 * n
    kPlatformAppleAns = 76,     // Apple Silicon ANS2 NVMe storage controller (apple,nvme-ans2)
    kPlatformAppleSart = 77,    // Apple Silicon SART DMA address range translator (apple,t6000-sart / t8112-sart)
    kPlatformAppleMbox = 78,    // Apple Silicon ASC/M3 RTKit mailbox (apple,asc-mailbox-v4 / m3-mailbox-v2)
    kPlatformAppleSmc = 79,     // Apple Silicon MacSMC system management controller (apple,smc)
    kPlatformAppleI2c = 80,     // Apple Silicon PASemi-derived I2C master (apple,t8103-i2c / apple,i2c)
    kPlatformAppleSpi = 81,     // Apple Silicon SPI master (apple,t8103-spi / apple,spi)
    kPlatformAppleDwc3 = 82,    // Apple Silicon / Synopsys DWC3 USB 3.x xHCI controller (apple,t8103-dwc3 / snps,dwc3)
    kPlatformAppleMca = 83,     // Apple Silicon Multi-Channel Audio controller (apple,t8103-mca / apple,mca)
    kPlatformAppleAdmac = 84,   // Apple Silicon Audio DMA controller (apple,t8103-admac / apple,admac)
    kPlatformAppleDcp = 85,     // Apple Silicon Display Coprocessor (apple,dcp)
    kPlatformAppleAgx = 86,     // Apple Silicon AGX G13/G14 GPU (apple,agx-*)
    kPlatformAppleDart = 87,    // Apple Silicon DART IOMMU (apple,t8103-dart .. t8142-dart)
    kPlatformApplePmgr = 88,    // Apple Silicon PMGR power-domain controller (apple,pmgr)
    kPlatformAppleDockChannel = 89, // Apple Silicon DockChannel byte FIFO (M2/M3/M4/M5 HID/MTP)
    kPlatformAppleCpufreq = 90, // Apple Silicon cluster CPU DVFS controller (apple,cluster-cpufreq)
    kPlatformAppleAop = 91,     // Apple Silicon Always-On Processor (apple,aop: ALS/sensors/audio)
    kPlatformApplePmp = 92,     // Apple Silicon Power Management Processor (apple,pmp: M3/M4/M5 telemetry)
    kPlatformAppleAtcPhy = 93,  // Apple Silicon Type-C / USB4 PHY (apple,*-atcphy)
    kPlatformAppleDcpExt = 94,  // Apple Silicon external Display Coprocessor (apple,dcpext)
    kPlatformSgiCrime = 95,     // SGI O2 CRIME rendering engine and GBE display (sgi,crime), mmio_va: RE, GBE at +16 MiB
    kPlatformSonyRsx = 96,      // PS3 RSX under LV1: local memory, regions 1-4 driver_info, dma_control, reports, XDR pool
    kPlatformIngenicMmc = 97,   // Ingenic JZ47xx MSC SD/MMC host; clock_hz: its module clock
    kPlatformDavicomDm9000 = 98, // Davicom DM9000 Ethernet: index port at the start of the range, data port in its middle
    kPlatformIngenicLcdc = 99,  // Ingenic JZ4780 LCD controller; region 1: its DesignWare HDMI transmitter, region 2: memory for frames
    kPlatformPvrSgx = 100,      // PowerVR SGX5xx core outside of a PCI function: compat names the SoC, clock_hz: core clock
    kPlatformIngenicNand = 101, // Ingenic JZ4780 NAND chip select; region 1: NEMC registers, region 2: BCH engine
    kPlatformBcmSdhost = 102,   // Broadcom BCM2835 to BCM2837 SDHOST SD card controller; clock_hz: the fastest its core clock gets
    kPlatformIngenicAic = 103,  // Ingenic JZ4780 audio controller and codec; region 1: PDMA, region 2: uncached memory for DMA
    kPlatformBcmAudioDma = 105, // DMA channel of the BCM2835 to BCM2711 for the headphone jack
    kPlatformBcmHdmiAudio = 106, // Sound of the HDMI transmitter of the BCM2835 to BCM2711; clock_hz: of its FIFO, region 1: the FIFO, region 2: DMA channel
    kPlatformCadenceGem = 107,  // Cadence GEM Gigabit Ethernet, as in the RP1 of the Raspberry Pi 5; clock_hz: of its registers
    kPlatformMaliMidgard = 108, // Arm Mali Midgard JM v4/v5 (T6xx/T7xx/T8xx, e.g. RK3399 Mali-T860, Exynos T628/T760)
    kPlatformSgiNewport = 109,  // SGI Indy/Indigo2 Newport (NG1) REX3/VC2/XMAP9/CMAP graphics on GIO64
    kPlatformSunCg6 = 110,      // Sun SBus cg6 / GX / GXplus / TurboGX accelerated 8-bit graphics
    kPlatformSunTcx = 111,      // Sun SBus TCX / S24 8-bit + 24-bit CPlane framebuffer
    kPlatform16550 = 112,       // 16550 port beside the console: 8 registers over the range, clock_hz: its input clock
    kPlatformBfinSport = 113,   // Synchronous serial port of a Blackfin; irq: its receive DMA channel, the next one its transmit channel
    kPlatformBfinSpi = 114,     // SPI port of a Blackfin; clock_hz: twice its rate with a divisor of 1, SpiCall: the chips on it
    kPlatformBfinUart = 115,    // UART of a Blackfin
    kPlatformBfinTwi = 116,     // Two-wire interface (I2C) of a Blackfin, its rate set
    kPlatformBusNand = 117,     // Raw NAND flash on a memory bus: data at the start of the range, the latches where the tree says
    kPlatformA64Ve = 118,       // Allwinner A64 Video Engine, registers at 0x01c0e000
};

// Compat of kPlatformBcmPwmAudio: left side on its first channel, or the right one
inline constexpr char kBcmAudioLeftRight[] = "bcm-pwm-audio";
inline constexpr char kBcmAudioRightLeft[] = "bcm-pwm-audio-swapped";

struct PlatformDevInfo {
    uint64_t mmio_va;
    uint32_t mmio_size;
    uint32_t irq;
    uint32_t kind;
    uint8_t mac[6];
    uint8_t reserved[2];
    uint32_t clock_hz; // Module input clock, or zero if unspecified.
    char compat[32];   // Matched Devicetree compatible string (NUL-terminated, empty if static).
    uint64_t mmio_phys; // Physical address of the first reg entry, which mmio_va maps.
    uint64_t dma_offset; // The device reaches physical address p at p + dma_offset.
};
static_assert(sizeof(PlatformDevInfo) == 80 && offsetof(PlatformDevInfo, dma_offset) == 72);

// In/out block of kDevMapPlatformCall; data/data_len: a buffer the op reads or fills, at most kPlatformCallDataMax bytes.
struct PlatformCall {
    uint32_t op;
    uint32_t data_len;
    uint64_t data;
    uint64_t arg[6];
    uint64_t ret[4];
};
static_assert(sizeof(PlatformCall) == 96);

struct DtPhandleTarget {
    uint64_t mmio_phys;  // First reg entry of the node, 0 without one
    uint32_t dev_index;  // Its kDevMapPlatform index, or kDtNotPlatform
    uint32_t kind;       // Its PlatformDeviceKind, 0 for kDtNotPlatform
    uint32_t phandle;
    uint32_t cell_count; // Specifier cells (uint32_t) right after this struct
    uint64_t mmio_size;  // Size of that reg entry
};
static_assert(sizeof(DtPhandleTarget) == 32);

} // namespace abi
