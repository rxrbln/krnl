// PCI configuration space, BAR, and device-info ABI definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace abi {

constexpr uint16_t kPciVendSgi            = 0x10A9u;
constexpr uint16_t kPciDevSgiIoc3         = 0x0003u; // SGI IOC3 (Octane BaseIO Ethernet/Serial/PS2/RTC)
constexpr uint16_t kPciDevSgiRad1         = 0x0005u; // SGI RAD1 (Octane BaseIO Audio)
constexpr uint16_t kPciVendQlogic         = 0x1077u;
constexpr uint16_t kPciDevQla1020         = 0x1020u; // QLogic ISP1020/1040A/1040B SCSI (Octane BaseIO)
constexpr uint16_t kPciDevQla1080         = 0x1080u;
constexpr uint16_t kPciDevQla1240         = 0x1240u;
constexpr uint16_t kPciDevQla1280         = 0x1280u;
constexpr uint16_t kPciDevQla1216         = 0x1216u;
constexpr uint16_t kPciDevQla1016         = 0x1016u;
constexpr uint16_t kPciDevQla2100         = 0x2100u; // QLogic ISP2100 Fibre Channel
constexpr uint16_t kPciDevQla2200         = 0x2200u; // QLogic QLA2200 64-bit Fibre Channel (ISP2200)
constexpr uint16_t kPciDevQla2300         = 0x2300u; // QLogic ISP2300 Fibre Channel
constexpr uint16_t kPciDevQla2312         = 0x2312u; // QLogic ISP2312 Fibre Channel
constexpr uint16_t kPciVendLsi            = 0x1000u; // LSI Logic / Symbios
constexpr uint16_t kPciDevLsiSas1064      = 0x0050u; // LSI SAS1064 PCI-X Fusion-MPT SAS
constexpr uint16_t kPciDevLsiSas1068      = 0x0054u; // LSI SAS1068 PCI-X Fusion-MPT SAS
constexpr uint16_t kPciDevLsiSas1064e     = 0x0056u; // LSI SAS1064E PCI-Express Fusion-MPT SAS
constexpr uint16_t kPciDevLsiSas1068e     = 0x0058u; // LSI SAS1068E PCI-Express Fusion-MPT SAS
constexpr uint16_t kPciDevLsiSas1066e     = 0x005Au; // LSI SAS1066E PCI-Express Fusion-MPT SAS
constexpr uint16_t kPciDevLsiSas1064a     = 0x005Cu; // LSI SAS1064A PCI-X Fusion-MPT SAS
constexpr uint16_t kPciDevLsiSas1066      = 0x005Eu; // LSI SAS1066 PCI-X Fusion-MPT SAS
constexpr uint16_t kPciVendSun            = 0x108Eu; // Sun Microsystems / Oracle
constexpr uint16_t kPciDevSunHme          = 0x1001u; // Sun Happy Meal 10/100 Ethernet (hme)
constexpr uint16_t kPciDevSunEri          = 0x1101u; // Sun RIO 10/100 Ethernet (eri)
constexpr uint16_t kPciDevSunGem          = 0x2BADu; // Sun GEM Gigabit Ethernet (gem)

// PCI Capability IDs
constexpr uint8_t kPciCapIdPm            = 0x01u;
constexpr uint8_t kPciCapIdAgp           = 0x02u;
constexpr uint8_t kPciCapIdMsi           = 0x05u;
constexpr uint8_t kPciCapIdPcix          = 0x07u;
constexpr uint8_t kPciCapIdVendor        = 0x09u;
constexpr uint8_t kPciCapIdExp           = 0x10u; // PCI Express
constexpr uint8_t kPciCapIdMsix          = 0x11u;
constexpr uint8_t kVirtioPciCapCommonCfg = 1u;
constexpr uint8_t kVirtioPciCapNotifyCfg = 2u;
constexpr uint8_t kVirtioPciCapIsrCfg    = 3u;
constexpr uint8_t kVirtioPciCapDeviceCfg = 4u;

struct VirtioPciCaps {
    uint8_t  valid;
    uint8_t  bar_idx;
    uint16_t pad;
    uint32_t common_off;
    uint32_t notify_off;
    uint32_t notify_mult;
    uint32_t isr_off;
    uint32_t dev_off;
};

constexpr uint32_t kPciNumBars = 6;

// PciBar::flags
constexpr uint32_t kPciBarIo       = 1u << 0; // I/O port BAR (addr = port base)
constexpr uint32_t kPciBarMem64    = 1u << 1; // 64-bit memory BAR (also occupies the next BAR slot)
constexpr uint32_t kPciBarPrefetch = 1u << 2; // Prefetchable memory
constexpr uint32_t kPciBarMapped   = 1u << 3; // va/map_size describe a mapping in the caller's aspace
constexpr uint32_t kPciBarWc       = 1u << 4; // Mapped write-combining (otherwise uncached)
constexpr uint32_t kPciBarResized  = 1u << 5; // Grown by the kernel via PCIe Resizable BAR

struct PciBar {
    uint64_t addr;     // Bus address of a memory BAR, port base of an I/O BAR (0 = unassigned)
    uint64_t size;     // Decoded size in bytes (0 = unimplemented or upper half of a 64-bit BAR)
    uint64_t va;       // User VA of addr (incl. sub-page offset) when kPciBarMapped
    uint64_t map_size; // Bytes mapped at va (less than size if the device VA window is exhausted)
    uint32_t flags;
    uint32_t reserved;
};

// OpCode::kDevMap op_flags (op 5 is the legacy console I/O port grant).
inline constexpr uint32_t kDevMapPciCfgWrite = 10; // aux[0]=bdf, aux[1]=offset >= kPciCfgDevSpecific, addr/len=PciCfgWrite
inline constexpr uint32_t kDevMapEhciHandoff = 11; // aux[0]=bdf, aux[1]=EECP
inline constexpr uint32_t kDevMapPciIntx     = 12; // aux[0]=bdf: MSI/MSI-X off, INTx on; returns the INTx IrqId
inline constexpr uint32_t kDevMapPciRoutes   = 15; // addr/len=PciIrqRoute[]: all INTx routes, in place of earlier ones (kCapSuper)
// aux[0]=bdf, from its driver: the device does no DMA now, which frees the memory kept from an earlier driver. For devices that
// ignore the bus master bit, aux[1]=1: if the caller ends before it calls again with 0, its DMA memory is kept until the next call.
// aux[1]=2: like 1 but fail with kErrBusy rather than releasing any existing retention.
inline constexpr uint32_t kDevMapPciDmaKeep  = 16;
// aux[0]=bdf, from its driver: lets the device do DMA. Only after a reset of the device, which an earlier driver or the firmware
// may have left running with memory that is in use for something else now. Displays may do DMA from the start.
inline constexpr uint32_t kDevMapPciDmaOn    = 17;
// USB server: discover an unbound PCIe xHCI controller. Returns BDF + 1, zero while waiting.
inline constexpr uint32_t kDevMapPciUsbScan = 21;
// aux[0]=bdf of an SB800/FCH SMBus host, aux[1]=PM register, aux[2]=value | mask << 8: masked write, mask 0 reads; returns
// the previous value. Its driver may read the SMBus base and enable registers and write the port select bits.
// aux[1]=kSmbusPmQuery, for any SMBus host: returns IMC and auxiliary host access flags.
inline constexpr uint32_t kDevMapSmbusPm = 26;
inline constexpr uint32_t kSmbusPmQuery = 0x100;
inline constexpr uint32_t kSmbusPmImcMailbox = 1u << 0; // the caller may use the IMC mailbox 0x3E/0x3F
inline constexpr uint32_t kSmbusPmImcActive  = 1u << 1; // a KERNCZ IMC runs and uses the SMBus
inline constexpr uint32_t kSmbusPmAuxGranted = 1u << 2; // new-layout AMD FCH auxiliary I/O window
// AGP GART of the chipset, for the driver of a bound AGP display device at its AGP port (aux[0]=bdf), addr/len=AgpGart. The
// kernel owns every table level: one caller at a time binds pages of its pinned shared memory, everything goes on unbind and
// exit. One interface for all chipsets (docs/device-model.md); kErrNoEnt without a supported chipset, kErrNotImpl when the
// device has no AGP capability or no rate in common with the bridge.
inline constexpr uint32_t kDevMapAgpGart = 28;
enum : uint32_t { kAgpGartEnable = 1, kAgpGartBind = 2, kAgpGartUnbind = 3, kAgpGartDisable = 4 };
struct AgpGart {
    uint32_t action;    // kAgpGart*
    uint32_t mode;      // enable: AGP command bits allowed, rate 2:0 (AGP 3.0 mode: 4x bit 0, 8x bit 1), fast writes 4,
                        // side band 9; 0 = the best both support
    uint64_t aper_pa;   // enable, out: bus address of the aperture. aper_pa = 0 means no CPU view of the aperture, and
                        // drivers then bind and use bus addresses only (aperture page n at bus address n * 4096)
    uint64_t aper_size; // enable, out: bytes
    uint32_t command;   // enable, out: AGP command written to the bridge, then to the device
    uint32_t page;      // bind, unbind: first page of the aperture
    uint32_t count;     // bind, unbind: pages
    uint32_t shm;       // bind: shared memory pinned by the caller (kDmaShmPages)
    uint64_t shm_page;  // bind: its first page
};
static_assert(sizeof(AgpGart) == 48);

// PCI runtime power management (PMCSR D0 <-> D3hot), owner or kCapSuper:
// aux[0]=bdf, aux[1]=0 (D0), 3 (D3hot), or kPciPmQuery (returns current D-state 0..3).
inline constexpr uint32_t kDevMapPciPm = 30;
inline constexpr uint32_t kPciPmQuery  = 0xFFu;

// Kernel-initiated power management actions sent to /dev/pm/<NN>-<name> endpoints
// (IpcMsg: op=kWrite, client_id=0, file_offset=kPmAction*).
inline constexpr uint64_t kPmActionSuspend   = 1u;
inline constexpr uint64_t kPmActionResume    = 2u;
inline constexpr uint64_t kPmActionHibernate = 3u;
inline constexpr uint64_t kPmActionResumeS4  = 4u;
inline constexpr uint64_t kPmActionValidate  = 5u;
// An S3 resume reply may opt into one deferred validation request.
// Ordinary success (0) from an older driver implies no health assertion.
inline constexpr int32_t kPmCheckRequested = 0x504d01;
inline constexpr int32_t kPmVerified       = 0x504d02;
inline constexpr int32_t kPmRecovered      = 0x504d03;

// Where the INTx pin of a device ends. Bridges without routes for their bus pass the pins of their devices on.
struct PciIrqRoute {
    uint32_t line;     // input of the interrupt controller
    uint8_t  bus;
    uint8_t  slot;
    uint8_t  pin;      // 1 = INTA#
    uint8_t  flags;
};
constexpr uint8_t kPciIrqLevel = 1u << 0;
constexpr uint8_t kPciIrqLow   = 1u << 1;

// Masked config write for the device owner (or kCapSuper).
inline constexpr uint16_t kPciCfgDevSpecific = 0x40u;

struct PciCfgWrite {
    uint32_t value;
    uint32_t mask;     // bits of the dword to replace
};

// Returned by OpCode::kDevMap with op_flags == 3 (scoped per-device PCI handle).
// The kernel maps every memory BAR uncached; aux[1] bit n requests write-combining for
// prefetchable BAR n (honoured where the HAL supports it, see PciBar::flags).
struct PciDevInfo {
    uint16_t vendor;
    uint16_t device;
    uint8_t  bus;
    uint8_t  slot;
    uint8_t  func;
    uint8_t  cls;
    uint8_t  sub;
    uint8_t  prog_if;
    uint8_t  rev;
    uint8_t  present;
    uint8_t  fb_boot_bar;    // BAR holding the firmware framebuffer (valid if fb_boot_off != ~0)
    uint8_t  msix_enabled;   // the assigned interrupt uses MSI-X
    uint8_t  pad[2];
    uint32_t irq;            // 0 = none
    uint32_t owner_pid;
    PciBar   bar[kPciNumBars];
    VirtioPciCaps virtio;
    uint64_t fb_boot_off;    // Firmware framebuffer offset inside bar[fb_boot_bar] (~0 = none)
    uint32_t fb_boot_width;
    uint32_t fb_boot_height;
    uint32_t fb_boot_pitch;
    uint32_t fb_boot_bpp;
};

inline bool pci_bar_is_io(const PciDevInfo& p, uint32_t n) {
    return n < kPciNumBars && (p.bar[n].flags & kPciBarIo) != 0 && p.bar[n].addr != 0;
}
inline bool pci_bar_is_mem(const PciDevInfo& p, uint32_t n) {
    return n < kPciNumBars && (p.bar[n].flags & kPciBarIo) == 0 && p.bar[n].size != 0;
}
// User VA of memory BAR n (0 if not mapped).
inline uintptr_t pci_bar_va(const PciDevInfo& p, uint32_t n) {
    return (n < kPciNumBars && (p.bar[n].flags & kPciBarMapped) != 0) ? static_cast<uintptr_t>(p.bar[n].va) : 0u;
}
// Port base of I/O BAR n (0 if not an assigned I/O BAR).
inline uint16_t pci_bar_port(const PciDevInfo& p, uint32_t n) {
    return pci_bar_is_io(p, n) && p.bar[n].addr <= 0xFFFFu ? static_cast<uint16_t>(p.bar[n].addr) : 0u;
}

constexpr uint32_t pci_encode_bdf(uint8_t bus, uint8_t slot, uint8_t func) {
    return (static_cast<uint32_t>(bus) << 8) |
           (static_cast<uint32_t>(slot & 0x1Fu) << 3) |
           static_cast<uint32_t>(func & 0x7u);
}

// Standard PCI Type 0/1 Configuration Space Offsets
constexpr uint8_t kPciRegVendorId   = 0x00; // 16-bit Vendor ID (lo), 16-bit Device ID (hi)
constexpr uint8_t kPciRegCommand    = 0x04; // 16-bit Command (lo), 16-bit Status (hi)
constexpr uint8_t kPciRegClassRev   = 0x08; // Rev(7:0), ProgIF(15:8), Subclass(23:16), Class(31:24)
constexpr uint8_t kPciRegHeaderType = 0x0C; // CacheLine(7:0), Lat(15:8), HdrType(23:16), BIST(31:24)
constexpr uint8_t kPciRegBar0       = 0x10; // Base Address Register 0
constexpr uint8_t kPciRegBar1       = 0x14; // Base Address Register 1 (upper 32 bits of 64-bit BAR0)
constexpr uint8_t kPciRegSubsys     = 0x2C; // Subsys Vendor(15:0), Subsys Device(31:16)
constexpr uint8_t kPciRegCapPtr     = 0x34; // Capabilities Pointer (bits 7:0)
constexpr uint8_t kPciRegIrq        = 0x3C; // Interrupt Line(7:0), Interrupt Pin(15:8)

// Type 1 (PCI-to-PCI bridge) header
constexpr uint8_t kPciRegBridgeBus      = 0x18; // Primary(7:0), Secondary(15:8), Subordinate(23:16)
constexpr uint8_t kPciRegBridgeMem      = 0x20; // Memory Base(15:0), Limit(31:16), bits 15:4 = addr 31:20
constexpr uint8_t kPciRegBridgePref     = 0x24; // Prefetchable Base/Limit, bits 3:0 = 1 for 64-bit
constexpr uint8_t kPciRegBridgePrefBaseHi  = 0x28;
constexpr uint8_t kPciRegBridgePrefLimitHi = 0x2C;

// PCIe extended configuration space (ECAM only)
constexpr uint16_t kPciExtCapBase    = 0x100u;
constexpr uint16_t kPciExtCfgSize    = 0x1000u;
constexpr uint16_t kPciExtCapIdRebar = 0x0015u; // Resizable BAR

// PCI Command Register bits
constexpr uint16_t kPciCmdIoSpace   = 1u << 0;
constexpr uint16_t kPciCmdMemSpace  = 1u << 1;
constexpr uint16_t kPciCmdBusMaster = 1u << 2;
constexpr uint16_t kPciCmdIntxOff   = 1u << 10;

// PCI Status Register bits
constexpr uint16_t kPciStsCapList   = 1u << 4;
constexpr uint16_t kPciStsInterrupt = 1u << 3;

// Common PCI Vendor IDs
constexpr uint16_t kPciVendVirtio   = 0x1AF4u;
constexpr uint16_t kPciVendIntel    = 0x8086u;
constexpr uint16_t kPciVendReal3d   = 0x003Du; // Real3D (Lockheed Martin): i740 PCI boards
constexpr uint16_t kPciDevI740Agp = 0x7800u, kPciDevI740Pci = 0x00D1u; // Intel i740; PCI: 003d (xf86-video-i740) or 8086 (Linux i740fb)
constexpr uint16_t kPciVendQemu     = 0x1B36u;
constexpr uint16_t kPciDevQxl       = 0x0100u; // Red Hat / QEMU SPICE QXL
constexpr uint16_t kPciVendAspeed        = 0x1A03u; // ASPEED Technology
constexpr uint16_t kPciDevAspeedAst2000  = 0x2000u; // AST2000/2100/2200/2300/2400/2500/2600
constexpr uint16_t kPciDevAspeedAst2100  = 0x2010u; // AST1100/2100
constexpr uint16_t kPciVendBochs    = 0x1234u;
constexpr uint16_t kPciVendRealtek  = 0x10ECu;
constexpr uint16_t kPciVendMatrox   = 0x102Bu;
constexpr uint16_t kPciVend3dfx     = 0x121Au;
constexpr uint16_t kPciVendS3       = 0x5333u;
constexpr uint16_t kPciVendNumber9  = 0x105Du;
constexpr uint16_t kPciVendApple    = 0x106Bu;
constexpr uint16_t kPciVend3Com     = 0x10B7u;
constexpr uint16_t kPciVendVia      = 0x1106u;
constexpr uint16_t kPciVendAti      = 0x1002u;
constexpr uint16_t kPciVendNvidia   = 0x10DEu;
constexpr uint16_t kPciVendSgs      = 0x104Au; // SGS-Thomson, STG2000 (NV1), STG4000 (KYRO)
constexpr uint16_t kPciDevNv1_0008 = 0x0008u, kPciDevNv1_0009 = 0x0009u; // NV1 / STG2000, driven on function 1
// NVIDIA Maxwell (GM10x/GM20x) and Pascal (GP10x) representative PCI device IDs
constexpr uint16_t kPciDevNvGm107Gtx750Ti = 0x1380u, kPciDevNvGm107Gtx750 = 0x1381u;
constexpr uint16_t kPciDevNvGm108Gt840m   = 0x1341u, kPciDevNvGm108Gt940mx = 0x134Du;
constexpr uint16_t kPciDevNvGm200TitanX   = 0x17C2u, kPciDevNvGm200Gtx980Ti = 0x17C8u;
constexpr uint16_t kPciDevNvGm204Gtx980   = 0x13C0u, kPciDevNvGm204Gtx970 = 0x13C2u;
constexpr uint16_t kPciDevNvGm206Gtx960   = 0x1401u, kPciDevNvGm206Gtx950 = 0x1402u;
constexpr uint16_t kPciDevNvGp100P100_16g = 0x15F8u, kPciDevNvGp100P100_12g = 0x15F7u;
constexpr uint16_t kPciDevNvGp102TitanX   = 0x1B00u, kPciDevNvGp102Gtx1080Ti = 0x1B06u;
constexpr uint16_t kPciDevNvGp104Gtx1080  = 0x1B80u, kPciDevNvGp104Gtx1070 = 0x1B81u;
constexpr uint16_t kPciDevNvGp106Gtx1060_6g = 0x1C03u, kPciDevNvGp106Gtx1060_3g = 0x1C02u;
constexpr uint16_t kPciDevNvGp107Gtx1050Ti = 0x1C82u, kPciDevNvGp107Gtx1050 = 0x1C81u;
constexpr uint16_t kPciDevNvGp108Gt1030   = 0x1D01u, kPciDevNvGp108Mx150 = 0x1D10u;
// NVIDIA Turing (TU10x/TU11x), Ampere (GA10x), and Ada Lovelace (AD10x) representative PCI device IDs
constexpr uint16_t kPciDevNvTu102Rtx2080Ti = 0x1E04u, kPciDevNvTu102Rtx2080TiA = 0x1E07u;
constexpr uint16_t kPciDevNvTu104Rtx2080   = 0x1E82u, kPciDevNvTu104Rtx2070S   = 0x1E84u;
constexpr uint16_t kPciDevNvTu106Rtx2070   = 0x1F02u, kPciDevNvTu106Rtx2060    = 0x1F08u;
constexpr uint16_t kPciDevNvTu116Gtx1660Ti = 0x2182u, kPciDevNvTu116Gtx1660    = 0x2184u;
constexpr uint16_t kPciDevNvTu117Gtx1650   = 0x1F82u, kPciDevNvTu117Gtx1650M   = 0x1F91u;
constexpr uint16_t kPciDevNvGa100A100_40g  = 0x20B0u, kPciDevNvGa100A100_80g   = 0x20B2u;
constexpr uint16_t kPciDevNvGa102Rtx3090   = 0x2204u, kPciDevNvGa102Rtx3080    = 0x2206u;
constexpr uint16_t kPciDevNvGa104Rtx3070   = 0x2484u, kPciDevNvGa104Rtx3060Ti  = 0x2486u;
constexpr uint16_t kPciDevNvGa106Rtx3060   = 0x2503u, kPciDevNvGa106Rtx3060Lhr = 0x2504u;
constexpr uint16_t kPciDevNvGa107Rtx3050   = 0x2582u, kPciDevNvGa107Rtx3050M   = 0x25A2u;
constexpr uint16_t kPciDevNvAd102Rtx4090   = 0x2684u, kPciDevNvAd102Rtx6000Ada = 0x26B1u;
constexpr uint16_t kPciDevNvAd103Rtx4080   = 0x2704u, kPciDevNvAd103Rtx4080S   = 0x2702u;
constexpr uint16_t kPciDevNvAd104Rtx4070Ti = 0x2782u, kPciDevNvAd104Rtx4070    = 0x2786u;
constexpr uint16_t kPciDevNvAd106Rtx4060Ti = 0x2803u, kPciDevNvAd106Rtx4060Ti16 = 0x2805u;
constexpr uint16_t kPciDevNvAd107Rtx4060   = 0x2882u, kPciDevNvAd107Rtx4060M   = 0x28E0u;
constexpr uint16_t kPciDevStg4000 = 0x0010u; // STG4000 / STG4500: PowerVR KYRO and KYRO II
constexpr uint16_t kPciVendNvidiaSgs = 0x12D2u; // NVIDIA and SGS-Thomson: RIVA 128 (0x0018) and 128ZX (0x0019)
constexpr uint16_t kPciVendAmd      = 0x1022u;
constexpr uint16_t kPciVendAli      = 0x10B9u;
constexpr uint16_t kPciVendTi       = 0x104Cu; // Texas Instruments
constexpr uint16_t kPciVendNec      = 0x1033u; // NEC
constexpr uint16_t kPciVendAgere    = 0x11C1u; // Agere / LSI
constexpr uint16_t kPciVendRicoh    = 0x1180u; // Ricoh
constexpr uint16_t kPciVendBroadcom = 0x14E4u;
constexpr uint16_t kPciVendAtheros  = 0x168Cu; // Atheros / Qualcomm Atheros
constexpr uint16_t kPciVendAttansic = 0x1969u; // Attansic / Atheros wired Ethernet
constexpr uint16_t kPciVendMarvell  = 0x11ABu; // Marvell Technology Group
constexpr uint16_t kPciVendSis      = 0x1039u; // Silicon Integrated Systems
constexpr uint16_t kPciVendXgi      = 0x18CAu; // XGI Technology (Volari)
constexpr uint16_t kPciDevXgiVolariZ  = 0x0020u; // XGI Volari Z7 / Z9 / Z9s / Z11 (XG20/XG21/XG27)
constexpr uint16_t kPciDevXgiVolariV  = 0x0040u; // XGI Volari V3XT / V5 / V8 / Duo (XG40/XG41)
constexpr uint16_t kPciDevXgiVolariV3 = 0x0042u; // XGI Volari V3 (XG42)
constexpr uint16_t kPciVendWinbond  = 0x1050u;
constexpr uint16_t kPciVendCompex   = 0x11F6u;
constexpr uint16_t kPciVendKti      = 0x8E2Eu;
constexpr uint16_t kPciVendNetvin   = 0x4A14u;
constexpr uint16_t kPciVendSurecom  = 0x10BDu;
constexpr uint16_t kPciVendHoltek   = 0x12C3u;
constexpr uint16_t kPciVendProlan   = 0x8C4Au;
constexpr uint16_t kPciVendRendition     = 0x1163u;
constexpr uint16_t kPciDevRenditionV1000 = 0x0001u; // Verite V1000
constexpr uint16_t kPciDevRenditionV2x00 = 0x2000u; // Verite V2000, V2100, V2200
constexpr uint16_t kPciVendCirrus        = 0x1013u; // Cirrus Logic
constexpr uint16_t kPciDevCirrus5430     = 0x00A0u; // Cirrus Logic CL-GD5430 (Alpine)
constexpr uint16_t kPciDevCirrus5434     = 0x00A8u; // Cirrus Logic CL-GD5434-8 (Alpine)
constexpr uint16_t kPciDevCirrus5436     = 0x00ACu; // Cirrus Logic CL-GD5436 (Alpine)
constexpr uint16_t kPciDevCirrus5446     = 0x00B8u; // Cirrus Logic CL-GD5446 (Alpine)
constexpr uint16_t kPciDevCirrus5480     = 0x00BCu; // Cirrus Logic CL-GD5480 / 543x PCI
constexpr uint16_t kPciDevCirrus5464     = 0x00D4u; // Cirrus Logic CL-GD5464 (Laguna3D)
constexpr uint16_t kPciDevCirrus5464Bd   = 0x00D5u; // Cirrus Logic CL-GD5464BD (Laguna3D)
constexpr uint16_t kPciDevCirrus5465     = 0x00D6u; // Cirrus Logic CL-GD5465 (Laguna3D-AGP)
constexpr uint16_t kPciVend3dlabs   = 0x3D3Du;
constexpr uint16_t kPciVendHp       = 0x103Cu;
constexpr uint16_t kPciDevHpSmartArrayG6 = 0x323Au;
constexpr uint16_t kPciDevHpVisfx   = 0x1008u; // HP VISUALIZE-FX5/FX10
constexpr uint16_t kPciVendDec      = 0x1011u; // Digital Equipment Corporation
constexpr uint16_t kPciDevDec21040  = 0x0002u; // DECchip 21040 Tulip
constexpr uint16_t kPciDevDec21140  = 0x0009u; // DECchip 21140 FasterNet
constexpr uint16_t kPciDevDec21041  = 0x0014u; // DECchip 21041 Tulip Pass 3
constexpr uint16_t kPciDevDec21142  = 0x0019u; // DECchip 21142/21143 FasterNet
constexpr uint16_t kPciDevAliM5455  = 0x5455u; // ALi / ULi M5455 AC'97 Audio Controller

// IEEE 1394 OHCI FireWire Controller PCI Device IDs
constexpr uint16_t kPciDevTiTsb43Ab22     = 0x8023u; // TI TSB43AB22A IEEE 1394a OHCI
constexpr uint16_t kPciDevTiTsb43Ab23     = 0x8024u; // TI TSB43AB23 IEEE 1394a OHCI
constexpr uint16_t kPciDevTiTsb82Aa2      = 0x8025u; // TI TSB82AA2 IEEE 1394b OHCI
constexpr uint16_t kPciDevViaVt6306       = 0x3044u; // VIA VT6306/VT6307 IEEE 1394 OHCI
constexpr uint16_t kPciDevViaVt6315       = 0x3403u; // VIA VT6315 IEEE 1394 OHCI
constexpr uint16_t kPciDevAgereFw322      = 0x5811u; // Agere/LSI FW322/323 IEEE 1394 OHCI
constexpr uint16_t kPciDevAgereFw643      = 0x5901u; // Agere/LSI FW643 IEEE 1394b OHCI
constexpr uint16_t kPciDevNecUpd72870     = 0x00CDu; // NEC uPD72870 IEEE 1394 OHCI
constexpr uint16_t kPciDevNecUpd72874     = 0x00F2u; // NEC uPD72874 IEEE 1394 OHCI
constexpr uint16_t kPciDevRicohR5c552     = 0x0552u; // Ricoh R5C552 IEEE 1394 OHCI
constexpr uint16_t kPciDevRicohR5c832     = 0x0832u; // Ricoh R5C832 IEEE 1394 OHCI
constexpr uint16_t kPciDevRicohR5u232     = 0xE832u; // Ricoh R5U232 IEEE 1394 OHCI
constexpr uint16_t kPciDevAppleFwUniNorth = 0x0018u; // Apple UniNorth FireWire
constexpr uint16_t kPciDevAppleFwUniNorth15 = 0x0030u; // Apple UniNorth 1.5 FireWire
constexpr uint16_t kPciDevAppleFwUniNorth2  = 0x0031u; // Apple UniNorth 2 FireWire
constexpr uint16_t kPciDevAppleFwK2       = 0x0052u; // Apple K2 FireWire

// Common VirtIO PCI Device IDs (Transitional 0x1000..0x103F, Modern 0x1040+)
constexpr uint16_t kPciDevVirtioNetLegacy  = 0x1000u;
constexpr uint16_t kPciDevVirtioBlkLegacy  = 0x1001u;
constexpr uint16_t kPciDevVirtioBalLegacy  = 0x1002u;
constexpr uint16_t kPciDevVirtioConsLegacy = 0x1003u;
constexpr uint16_t kPciDevVirtioScsiLegacy = 0x1004u;
constexpr uint16_t kPciDevVirtioRngLegacy  = 0x1005u;
constexpr uint16_t kPciDevVirtioNetModern  = 0x1041u;
constexpr uint16_t kPciDevVirtioBlkModern  = 0x1042u;
constexpr uint16_t kPciDevVirtioConsModern = 0x1043u;
constexpr uint16_t kPciDevVirtioRngModern  = 0x1044u;
constexpr uint16_t kPciDevVirtioGpuModern  = 0x1050u;
constexpr uint16_t kPciDevVirtioInpModern  = 0x1052u;

// Common QEMU / PC / PowerMac PCI Device IDs
constexpr uint16_t kPciDevIntelE1000       = 0x100Eu;
constexpr uint16_t kPciDevIntelE1000e      = 0x10D3u;
constexpr uint16_t kPciDevIntel82576       = 0x10C9u;
constexpr uint16_t kPciDevIntel82580       = 0x150Eu;
constexpr uint16_t kPciDevIntel82577LM     = 0x10EAu;
constexpr uint16_t kPciDevIntel82579V      = 0x1503u;
constexpr uint16_t kPciDevIntelI218LM      = 0x155Au;
constexpr uint16_t kPciDevIntelE100        = 0x1229u; // Intel PRO/100 (82557/82558/82559, QEMU i82559b)
constexpr uint16_t kPciDevIntelE100ER      = 0x1209u; // Intel 82559ER (QEMU i82559er)
constexpr uint16_t kPciDevIntelE100_1029   = 0x1029u; // Intel 82559
constexpr uint16_t kPciDevIntelE100_1030   = 0x1030u; // Intel 82559 InBusiness
constexpr uint16_t kPciDevIntelE100_1039   = 0x1039u; // Intel ICH4 PRO/100 VE
constexpr uint16_t kPciDevIntelE100_1050   = 0x1050u; // Intel ICH5 PRO/100 VE
constexpr uint16_t kPciDevIntelE100_1064   = 0x1064u; // Intel ICH6/7 PRO/100 VE
constexpr uint16_t kPciDevIntelE100_2449   = 0x2449u; // Intel ICH2 PRO/100 VE
constexpr uint16_t kPciDevAmdPcnet32       = 0x2000u; // AMD Am79C970A/971/973 PCnet32 (QEMU -device pcnet)
constexpr uint16_t kPciDevAmdPcnetHome     = 0x2001u; // AMD Am79C978 HomePNA
constexpr uint16_t kPciDevIntelI440FX      = 0x1237u;
constexpr uint16_t kPciDevIntelPiix3Isa    = 0x7000u;
constexpr uint16_t kPciDevIntelPiix3Ide    = 0x7010u;
constexpr uint16_t kPciDevIntelPiix4Acpi   = 0x7113u;
constexpr uint16_t kPciDevIntelOptaneH10   = 0x0975u;
constexpr uint16_t kPciDevIntelIch9Ahci    = 0x2922u;
constexpr uint16_t kPciDevIntelIchAc97     = 0x2415u; // Intel 82801AA AC'97 Audio (QEMU -device AC97)
constexpr uint16_t kPciDevIntelIch2Ac97    = 0x2445u; // Intel 82801BA/BAM AC'97 Audio
constexpr uint16_t kPciDevIntelIch4Ac97    = 0x24C5u; // Intel 82801DB/DBL/DBM AC'97 Audio
constexpr uint16_t kPciDevIntelIch5Ac97    = 0x24D5u; // Intel 82801EB/ER AC'97 Audio
constexpr uint16_t kPciDevIntelIch6Ac97    = 0x266Eu; // Intel 82801FB/FBM/FR/FW AC'97 Audio
constexpr uint16_t kPciDevIntelIch7Ac97    = 0x27DEu; // Intel 82801G (ICH7) AC'97 Audio
constexpr uint16_t kPciDevQemuPcieHost     = 0x0008u;
constexpr uint16_t kPciDevQemuXhci         = 0x000Du;
constexpr uint16_t kPciDevQemuNvme         = 0x0010u;
constexpr uint16_t kPciDevBochsVga         = 0x1111u;
constexpr uint16_t kPciDevRealtek8029      = 0x8029u; // RTL8029 NE2000-PCI (QEMU -device ne2k_pci)
constexpr uint16_t kPciDevRealtek8139      = 0x8139u;
constexpr uint16_t kPciDevWinbond89C940    = 0x0940u; // Winbond W89C940 NE2000-PCI
constexpr uint16_t kPciDevWinbond89C940F   = 0x5A5Au; // Winbond W89C940F NE2000-PCI
constexpr uint16_t kPciDevCompexRl2000     = 0x1401u; // Compex RL2000 NE2000-PCI
constexpr uint16_t kPciDevKtiEt32P2        = 0x3000u; // KTI ET32P2 NE2000-PCI
constexpr uint16_t kPciDevNetvinNv5000     = 0x5000u; // NetVin NV5000SC NE2000-PCI
constexpr uint16_t kPciDevVia86C926        = 0x0926u; // VIA 86C926 Amazon NE2000-PCI
constexpr uint16_t kPciDevSurecomNe34      = 0x0E34u; // SureCom NE34 NE2000-PCI
constexpr uint16_t kPciDevHoltek80232      = 0x0058u; // Holtek HT80232 NE2000-PCI
constexpr uint16_t kPciDevHoltek80229      = 0x5598u; // Holtek HT80229 NE2000-PCI
constexpr uint16_t kPciDevProlanNe2k       = 0x1980u; // ProLAN NE2000-PCI
constexpr uint16_t kPciDevMatrox2064W      = 0x0519u; // Matrox Millennium (MGA-2064W)
constexpr uint16_t kPciDevMatrox1064SG     = 0x051Au; // Matrox Mystique (MGA-1064SG)
constexpr uint16_t kPciDevMatrox1064SG_2   = 0x051Eu; // Matrox Mystique 220 (MGA-1064SG)
constexpr uint16_t kPciDevMatrox2164W      = 0x051Bu; // Matrox Millennium II PCI (MGA-2164W)
constexpr uint16_t kPciDevMatrox2164W_AGP  = 0x051Fu; // Matrox Millennium II AGP (MGA-2164W)
constexpr uint16_t kPciDevMatroxG100_PCI   = 0x1000u; // Matrox MGA-G100 PCI
constexpr uint16_t kPciDevMatroxG100       = 0x1001u; // Matrox MGA-G100 AGP
constexpr uint16_t kPciDevMatroxG200_PCI   = 0x0520u; // Matrox Millennium G200 PCI
constexpr uint16_t kPciDevMatroxG200       = 0x0521u; // Matrox Millennium G200 AGP
constexpr uint16_t kPciDevMatroxG200SE_A   = 0x0522u; // Matrox G200SE A (server BMC graphics)
constexpr uint16_t kPciDevMatroxG200SE_B   = 0x0524u; // Matrox G200SE B
constexpr uint16_t kPciDevMatroxG200EV     = 0x0530u; // Matrox G200eV
constexpr uint16_t kPciDevMatroxG200WB     = 0x0532u; // Matrox G200eW (Winbond BMC)
constexpr uint16_t kPciDevMatroxG200EH     = 0x0533u; // Matrox G200eH
constexpr uint16_t kPciDevMatroxG200ER     = 0x0534u; // Matrox G200eR
constexpr uint16_t kPciDevMatroxG200EW3    = 0x0536u; // Matrox G200eW3
constexpr uint16_t kPciDevMatroxG200EH3    = 0x0538u; // Matrox G200eH3
constexpr uint16_t kPciDevMatroxG200EH5    = 0x053Au; // Matrox G200eH5
constexpr uint16_t kPciDevNumber9I128T2r4 = 0x5348u; // Number Nine Revolution IV (Imagine 128 Series 4, T2R4)
constexpr uint16_t kPciDevNumber9I128T2r  = 0x493Du; // Number Nine Revolution 3D (Imagine 128 Series 3, T2R)
constexpr uint16_t kPciDevNumber9I128    = 0x2309u; // Number Nine Imagine 128
constexpr uint16_t kPciDevNumber9I128_2  = 0x2339u; // Number Nine Imagine 128 Series 2
constexpr uint16_t kPciDevMatroxG400       = 0x0525u; // Matrox Millennium G400 / G450
constexpr uint16_t kPciDevMatroxParhelia512 = 0x0527u; // Matrox Parhelia-512
constexpr uint16_t kPciDevMatroxParhelia8x  = 0x0528u; // Matrox Parhelia8x / P750
constexpr uint16_t kPciDevMatroxM9x         = 0x0540u; // Matrox M9120 / M9128 / M9140 / M9148 / M9188
constexpr uint16_t kPciDevMatroxG550       = 0x2527u; // Matrox Millennium G550
constexpr uint16_t kPciDev3dfxVoodoo1      = 0x0001u; // 3dfx Voodoo Graphics (SST-1)
constexpr uint16_t kPciDev3dfxVoodoo2      = 0x0002u; // 3dfx Voodoo2 (CVG)
constexpr uint16_t kPciDev3dfxBanshee      = 0x0003u; // 3dfx Voodoo Banshee
constexpr uint16_t kPciDev3dfxVelocity     = 0x0004u; // 3dfx Velocity 100/200 (Voodoo3 core)
constexpr uint16_t kPciDev3dfxVoodoo3      = 0x0005u; // 3dfx Voodoo3
constexpr uint16_t kPciDev3dfxVoodoo4      = 0x0007u; // 3dfx Voodoo4 (VSA-100)
constexpr uint16_t kPciDev3dfxVoodoo5      = 0x0009u; // 3dfx Voodoo5 (VSA-100)
constexpr uint16_t kPciDevMatroxParheliaLx  = 0x2537u; // Matrox Parhelia-LX / P650
constexpr uint16_t kPciDevMatroxParheliaLx2 = 0x2538u; // Matrox Parhelia-LX2 / APVe
constexpr uint16_t kPciDevMatroxP690        = 0x2539u; // Matrox Millennium P690
constexpr uint16_t kPciDevS3Trio64         = 0x8811u; // S3 Trio32 / Trio64 / Trio64V+
constexpr uint16_t kPciDevS3Aurora64Vp     = 0x8812u; // S3 Aurora64V+
constexpr uint16_t kPciDevS3Trio64Uvp      = 0x8814u; // S3 Trio64UV+
constexpr uint16_t kPciDevS3Vision864      = 0x88C0u; // S3 Vision864
constexpr uint16_t kPciDevS3Vision968      = 0x88F0u; // S3 Vision968
constexpr uint16_t kPciDevS3Virge          = 0x5631u; // S3 ViRGE
constexpr uint16_t kPciDevS3VirgeVx        = 0x883Du; // S3 ViRGE/VX
constexpr uint16_t kPciDevS3VirgeDxGx      = 0x8A01u; // S3 ViRGE/DX, ViRGE/GX
constexpr uint16_t kPciDevS3VirgeGx2       = 0x8A10u; // S3 ViRGE/GX2
constexpr uint16_t kPciDevS3VirgeMx        = 0x8C01u; // S3 ViRGE/MX
constexpr uint16_t kPciDevS3VirgeMxPlus    = 0x8C02u; // S3 ViRGE/MX+
constexpr uint16_t kPciDevS3VirgeMxPlusMv  = 0x8C03u; // S3 ViRGE/MX+MV
constexpr uint16_t kPciDevS3Trio3d         = 0x8904u; // S3 Trio3D
constexpr uint16_t kPciDevS3Trio3d2x       = 0x8A13u; // S3 Trio3D/2X
constexpr uint16_t kPciDevS3Savage3D       = 0x8A20u; // S3 Savage3D
constexpr uint16_t kPciDevS3Savage3DMv     = 0x8A21u; // S3 Savage3D/MV
constexpr uint16_t kPciDevS3Savage4        = 0x8A22u; // S3 Savage4
constexpr uint16_t kPciDevS3Savage4B       = 0x8A23u; // S3 Savage4 (second ID)
constexpr uint16_t kPciDevS3ProSavagePm    = 0x8A25u; // S3 ProSavage PM133
constexpr uint16_t kPciDevS3ProSavageKm    = 0x8A26u; // S3 ProSavage KM133
constexpr uint16_t kPciDevS3SavageMxMv     = 0x8C10u; // S3 Savage/MX-MV
constexpr uint16_t kPciDevS3SavageMx       = 0x8C11u; // S3 Savage/MX
constexpr uint16_t kPciDevS3SavageIxMv     = 0x8C12u; // S3 Savage/IX-MV
constexpr uint16_t kPciDevS3SavageIx       = 0x8C13u; // S3 Savage/IX
constexpr uint16_t kPciDevS3SuperSavageMx128 = 0x8C22u; // S3 SuperSavage MX/128
constexpr uint16_t kPciDevS3SuperSavageMx64  = 0x8C24u; // S3 SuperSavage MX/64
constexpr uint16_t kPciDevS3SuperSavageMx64C = 0x8C26u; // S3 SuperSavage MX/64C
constexpr uint16_t kPciDevS3SuperSavageIx128Sdr = 0x8C2Au; // S3 SuperSavage IX/128 SDR
constexpr uint16_t kPciDevS3SuperSavageIx128Ddr = 0x8C2Bu; // S3 SuperSavage IX/128 DDR
constexpr uint16_t kPciDevS3SuperSavageIx64Sdr  = 0x8C2Cu; // S3 SuperSavage IX/64 SDR
constexpr uint16_t kPciDevS3SuperSavageIx64Ddr  = 0x8C2Du; // S3 SuperSavage IX/64 DDR
constexpr uint16_t kPciDevS3SuperSavageIxCSdr   = 0x8C2Eu; // S3 SuperSavage IX/C SDR
constexpr uint16_t kPciDevS3SuperSavageIxCDdr   = 0x8C2Fu; // S3 SuperSavage IX/C DDR
constexpr uint16_t kPciDevS3TwisterP       = 0x8D01u; // S3 Twister (ProSavage PN133)
constexpr uint16_t kPciDevS3TwisterK       = 0x8D02u; // S3 TwisterK (ProSavage KN133)
constexpr uint16_t kPciDevS3ProSavageDdr   = 0x8D03u; // S3 ProSavage DDR (P4M266)
constexpr uint16_t kPciDevS3ProSavageDdrK  = 0x8D04u; // S3 ProSavage DDR-K (KM266)
constexpr uint16_t kPciDev3dlabsGlint300sx = 0x0001u; // 3Dlabs GLINT 300SX
constexpr uint16_t kPciDev3dlabsGlint500tx = 0x0002u; // 3Dlabs GLINT 500TX
constexpr uint16_t kPciDev3dlabsGlintDelta = 0x0003u; // 3Dlabs GLINT Delta
constexpr uint16_t kPciDev3dlabsGlintMx    = 0x0006u; // 3Dlabs GLINT MX
constexpr uint16_t kPciDev3dlabsPermedia2  = 0x0007u; // 3Dlabs Permedia 2
constexpr uint16_t kPciDev3dlabsGamma      = 0x0008u; // 3Dlabs GLINT Gamma
constexpr uint16_t kPciDev3dlabsPermedia2v = 0x0009u; // 3Dlabs Permedia 2v
constexpr uint16_t kPciDev3dlabsPermedia3  = 0x000Au; // 3Dlabs Permedia 3 (GLINT R3)
constexpr uint16_t kPciDev3dlabsPermedia4  = 0x000Cu; // 3Dlabs Permedia 4 / GLINT R3-4X (Oxygen VX1-4X)
constexpr uint16_t kPciDev3dlabsGlintR4    = 0x000Du; // 3Dlabs GLINT R4 rev A
constexpr uint16_t kPciDev3dlabsGlintR4Alt = 0x0011u; // 3Dlabs GLINT R4 rev B
constexpr uint16_t kPciDevTiPermedia2      = 0x3D07u; // TI TVP4020 Permedia 2
constexpr uint16_t kPciDevDecTga           = 0x0004u; // DEC 21030 TGA (ZLXp-E1/E2/E3)
constexpr uint16_t kPciDevDecTga2          = 0x000Du; // DEC 21130 TGA2 (PowerStorm 3D30/4D20)
constexpr uint16_t kPciDevRealtek8168      = 0x8168u;
constexpr uint16_t kPciDevRtl8822ce        = 0xC822u; // RTL8822CE PCIe Wi-Fi
constexpr uint16_t kPciDevRtl8111          = 0x8168u; // RTL8111/8168/8411 PCIe GbE
constexpr uint16_t kPciDevRtl8161          = 0x8161u; // RTL8111/8168 variant
constexpr uint16_t kPciDevRtl8136          = 0x8136u; // RTL8101E/8102E/8106E PCIe FE
constexpr uint16_t kPciDevRtl8169          = 0x8169u; // RTL8169 PCI GbE
constexpr uint16_t kPciDevRtl8167          = 0x8167u; // RTL8169SC/8110SC GbE
constexpr uint16_t kPciDevRtl8125          = 0x8125u; // RTL8125 PCIe 2.5GbE
constexpr uint16_t kPciDevRtl8126          = 0x8126u; // RTL8126 PCIe 5GbE
constexpr uint16_t kPciDevRtl8127          = 0x8127u; // RTL8127 PCIe 10GbE
constexpr uint16_t kPciDevBcm5709         = 0x1639u; // NetXtreme II copper
constexpr uint16_t kPciDevBcm5704         = 0x1648u; // Broadcom NetXtreme BCM5704 PCI-X Gigabit Ethernet
constexpr uint16_t kPciDevBcm5704S        = 0x16A8u; // Broadcom NetXtreme BCM5704S PCI-X Gigabit Ethernet (SerDes)
constexpr uint16_t kPciDevBcm5705M        = 0x165Du; // Broadcom NetXtreme BCM5705M Gigabit Ethernet
constexpr uint16_t kPciDevBcm5714         = 0x1668u; // Broadcom NetXtreme BCM5714 Gigabit Ethernet
constexpr uint16_t kPciDevBcm5714S        = 0x1669u; // Broadcom NetXtreme BCM5714S Gigabit Ethernet (SerDes)
constexpr uint16_t kPciDevBcm5715         = 0x1678u; // Broadcom NetXtreme BCM5715 PCI-X Gigabit Ethernet
constexpr uint16_t kPciDevBcm5715S        = 0x1679u; // Broadcom NetXtreme BCM5715S PCI-X Gigabit Ethernet (SerDes)
constexpr uint16_t kPciDevBcm57761        = 0x16B0u; // Broadcom NetXtreme PCIe GbE, BCM57765 family
constexpr uint16_t kPciDevBcm57762         = 0x1682u; // Apple Thunderbolt to Gigabit Ethernet adapter
constexpr uint16_t kPciDevBcm57765         = 0x16B4u;
constexpr uint16_t kPciDevBcm57766         = 0x1686u;
constexpr uint16_t kPciDevBcm57781         = 0x16B1u;
constexpr uint16_t kPciDevBcm57782         = 0x16B7u;
constexpr uint16_t kPciDevBcm57785         = 0x16B5u;
constexpr uint16_t kPciDevBcm57786         = 0x16B3u;
constexpr uint16_t kPciDevBcm57791         = 0x16B2u; // 10/100 only
constexpr uint16_t kPciDevBcm57795         = 0x16B6u; // 10/100 only
constexpr uint16_t kPciDevMarvell88E8036   = 0x4351u; // Marvell Yukon-2 FE
constexpr uint16_t kPciDevMarvell88E8038   = 0x4352u; // Marvell Yukon-2 FE
constexpr uint16_t kPciDevMarvell88E8039   = 0x4353u; // Marvell Yukon-2 FE
constexpr uint16_t kPciDevMarvell88E8040   = 0x4354u; // Marvell Yukon-2 FE+
constexpr uint16_t kPciDevMarvell88E8040T  = 0x4355u; // Marvell Yukon-2 FE+
constexpr uint16_t kPciDevMarvell88E8052   = 0x4360u; // Marvell Yukon-2 EC
constexpr uint16_t kPciDevMarvell88E8050   = 0x4361u; // Marvell Yukon-2 EC
constexpr uint16_t kPciDevMarvell88E8053   = 0x4362u; // Marvell Yukon-2 EC
constexpr uint16_t kPciDevMarvell88E8055   = 0x4363u; // Marvell Yukon-2 EC Ultra
constexpr uint16_t kPciDevMarvell88E8056   = 0x4364u; // Marvell Yukon-2 EC Ultra
constexpr uint16_t kPciDevMarvell88E8071   = 0x436Bu; // Marvell Yukon-2 Extreme
constexpr uint16_t kPciDevMarvell88E8072   = 0x436Cu; // Marvell Yukon-2 Extreme
constexpr uint16_t kPciDevMarvell88E8057   = 0x4380u; // Marvell Yukon-2 Optima (Sony VAIO P)
constexpr uint16_t kPciDevMarvell88E8059   = 0x4381u; // Marvell Yukon-2 Optima 2
constexpr uint16_t kPciDevAtherosAr928x    = 0x002Au; // Atheros AR928X / AR9280 Merlin PCIe Wi-Fi
constexpr uint16_t kPciDevAtherosAr8132    = 0x1062u; // L2C Fast Ethernet
constexpr uint16_t kPciDevAtherosAr8131    = 0x1063u; // L1C Gigabit Ethernet
constexpr uint16_t kPciDev3Com3c905B       = 0x9055u; // 3Com 3c905B-TX Cyclone
constexpr uint16_t kPciDev3Com3c905BCombo  = 0x9058u; // 3Com 3c905B-Combo
constexpr uint16_t kPciDev3Com3c905BFx     = 0x905Au; // 3Com 3c905B-FX
constexpr uint16_t kPciDev3Com3c905C       = 0x9200u; // 3Com 3c905C-TX/TX-M Tornado
constexpr uint16_t kPciDev3Com3c920B       = 0x9201u; // 3Com 3c920B-EMB Tornado
constexpr uint16_t kPciDev3Com3c980        = 0x9805u; // 3Com 3c980-TX Server
constexpr uint16_t kPciDevViaRhine1        = 0x3043u; // VIA VT86C100A Rhine-I
constexpr uint16_t kPciDevViaRhine2        = 0x3065u; // VIA VT6102 Rhine-II
constexpr uint16_t kPciDevViaRhine3        = 0x3106u; // VIA VT6105/VT6105LOM Rhine-III
constexpr uint16_t kPciDevViaRhine3M       = 0x3053u; // VIA VT6105M Rhine-III Management
constexpr uint16_t kPciDevViaChrome9Vx900  = 0x7122u; // VIA VX900 Chrome9 HD Graphics
constexpr uint16_t kPciDevAtiMach32        = 0x4158u; // ATI 68800AX Mach32
constexpr uint16_t kPciDevAtiR100Qd        = 0x5144u; // ATI Radeon 7200 (R100 QD)
constexpr uint16_t kPciDevAtiR100Qe        = 0x5145u; // ATI Radeon 7200 (R100 QE)
constexpr uint16_t kPciDevAtiR100Qf        = 0x5146u; // ATI Radeon 7200 (R100 QF)
constexpr uint16_t kPciDevAtiR100Qg        = 0x5147u; // ATI Radeon 7200 (R100 QG)
constexpr uint16_t kPciDevAtiRv100Qy       = 0x5159u; // ATI Radeon 7000/VE (RV100 QY)
constexpr uint16_t kPciDevAtiRv100Qz       = 0x515Au; // ATI Radeon 7000/VE (RV100 QZ)
constexpr uint16_t kPciDevAtiRn50          = 0x515Eu; // ATI ES1000 / RN50 (RV100)
constexpr uint16_t kPciDevAtiM6Ly          = 0x4C59u; // ATI Radeon Mobility M6 (RV100 LY)
constexpr uint16_t kPciDevAtiM6Lz          = 0x4C5Au; // ATI Radeon Mobility M6 (RV100 LZ)
constexpr uint16_t kPciDevAtiRv200         = 0x5157u; // ATI Radeon 7500 (RV200 QW)
constexpr uint16_t kPciDevAtiR200Bb          = 0x4242u; // ATI All-in-Wonder Radeon 8500 DV (R200 BB)
constexpr uint16_t kPciDevAtiR200Qh          = 0x5148u; // ATI FireGL 8800 (R200 QH)
constexpr uint16_t kPciDevAtiR200Ql          = 0x514Cu; // ATI Radeon 8500 / 8500 LE (R200 QL)
constexpr uint16_t kPciDevAtiR200Qm          = 0x514Du; // ATI Radeon 9100 (R200 QM)
constexpr uint16_t kPciDevAtiRv250If         = 0x4966u; // ATI Radeon 9000 (RV250 If)
constexpr uint16_t kPciDevAtiRv250Ig         = 0x4967u; // ATI Radeon 9000 (RV250 Ig)
constexpr uint16_t kPciDevAtiM9Ld            = 0x4C64u; // ATI Mobility FireGL 9000 (RV250 M9 Ld)
constexpr uint16_t kPciDevAtiM9Lf            = 0x4C66u; // ATI Mobility Radeon 9000 (RV250 M9 Lf)
constexpr uint16_t kPciDevAtiM9Lg            = 0x4C67u; // ATI Mobility Radeon 9000 (RV250 M9 Lg)
constexpr uint16_t kPciDevAtiRv2805960       = 0x5960u; // ATI Radeon 9200 PRO / 9250 (RV280)
constexpr uint16_t kPciDevAtiRv2805961       = 0x5961u; // ATI Radeon 9200 (RV280)
constexpr uint16_t kPciDevAtiRv2805962       = 0x5962u; // ATI Radeon 9200 (RV280)
constexpr uint16_t kPciDevAtiRv2805964       = 0x5964u; // ATI Radeon 9200 SE (RV280)
constexpr uint16_t kPciDevAtiRv2805965       = 0x5965u; // ATI FireMV 2200 (RV280)
constexpr uint16_t kPciDevAtiM9p5c61         = 0x5C61u; // ATI Mobility Radeon 9200 (RV280 M9+)
constexpr uint16_t kPciDevAtiM9p5c63         = 0x5C63u; // ATI Mobility Radeon 9200 (RV280 M9+)
constexpr uint16_t kPciDevAtiRs3005834       = 0x5834u; // ATI Radeon 9100 IGP (RS300)
constexpr uint16_t kPciDevAtiRs3005835       = 0x5835u; // ATI Mobility Radeon 9100 IGP (RS300M)
constexpr uint16_t kPciDevAtiRs3507834       = 0x7834u; // ATI Radeon 9100 PRO IGP (RS350)
constexpr uint16_t kPciDevAtiRs3507835       = 0x7835u; // ATI Mobility Radeon 9000 IGP (RS350M)
constexpr uint16_t kPciDevAmdNavi23       = 0x73FFu; // Radeon RX 6600 series (gfx1032)
constexpr uint16_t kPciDevAmdRenoir       = 0x1636u; // Ryzen 4000 iGPU (gfx90c)
constexpr uint16_t kPciDevAmdRaphael      = 0x164Eu; // Ryzen 7000 iGPU (gfx1036)
constexpr uint16_t kPciDevAmdNavi33       = 0x7480u; // Radeon RX 7600 series (gfx1102)
constexpr uint16_t kPciDevAmdNavi48       = 0x7550u; // Radeon RX 9070 series (gfx1201, RDNA 4)
constexpr uint16_t kPciDevAmdNavi44       = 0x7590u; // Radeon RX 9060 series (gfx1200, RDNA 4)
constexpr uint16_t kPciDevAmdR600          = 0x9400u; // AMD Radeon HD 2900 XT (R600)
constexpr uint16_t kPciDevAmdRv610         = 0x94C1u; // AMD Radeon HD 2400 XT (RV610)
constexpr uint16_t kPciDevAmdRv610Pro      = 0x94C3u; // AMD Radeon HD 2400 PRO (RV610)
constexpr uint16_t kPciDevAmdRv630Xt       = 0x9588u; // AMD Radeon HD 2600 XT (RV630)
constexpr uint16_t kPciDevAmdRv630Pro      = 0x9589u; // AMD Radeon HD 2600 PRO (RV630)
constexpr uint16_t kPciDevAmdRv670Xt       = 0x9501u; // AMD Radeon HD 3870 (RV670)
constexpr uint16_t kPciDevAmdRv670Pro      = 0x9505u; // AMD Radeon HD 3850 (RV670)
constexpr uint16_t kPciDevAmdRv620         = 0x95C5u; // AMD Radeon HD 3450 (RV620)
constexpr uint16_t kPciDevAmdRv635         = 0x9598u; // AMD Radeon HD 3650 (RV635)
constexpr uint16_t kPciDevAmdRs780         = 0x9610u; // AMD Radeon HD 3200 IGP (RS780)
constexpr uint16_t kPciDevAmdRs780M        = 0x9612u; // AMD Radeon HD 3200 Mobile IGP (RS780M)
constexpr uint16_t kPciDevAmdRs880         = 0x9710u; // AMD Radeon HD 4200 IGP (RS880)
constexpr uint16_t kPciDevAmdRs880D        = 0x9715u; // AMD Radeon HD 4250 IGP (RS880)
constexpr uint16_t kPciDevAmdRv770Xt       = 0x9440u; // AMD Radeon HD 4870 (RV770)
constexpr uint16_t kPciDevAmdRv770Pro      = 0x9442u; // AMD Radeon HD 4850 (RV770)
constexpr uint16_t kPciDevAmdRv730Xt       = 0x9490u; // AMD Radeon HD 4670 (RV730)
constexpr uint16_t kPciDevAmdRv730Pro      = 0x9498u; // AMD Radeon HD 4650 (RV730)
constexpr uint16_t kPciDevAmdRv710         = 0x954Fu; // AMD Radeon HD 4350/4550 (RV710)
constexpr uint16_t kPciDevAmdRv740         = 0x94B3u; // AMD Radeon HD 4770 (RV740)
constexpr uint16_t kPciDevAmdJuniperXt       = 0x68bau; // Radeon HD 6770
// AMD GCN (GFX6 SI / GFX7 CIK / GFX8 VI) representative PCI Device IDs
constexpr uint16_t kPciDevAmdTahiti        = 0x6798u; // AMD Radeon HD 7970 (SI Tahiti)
constexpr uint16_t kPciDevAmdPitcairn      = 0x6818u; // AMD Radeon HD 7870 (SI Pitcairn)
constexpr uint16_t kPciDevAmdVerde         = 0x683Du; // AMD Radeon HD 7770 (SI Cape Verde)
constexpr uint16_t kPciDevAmdOland         = 0x6610u; // AMD Radeon R7 250 (SI Oland)
constexpr uint16_t kPciDevAmdHainan        = 0x6660u; // AMD Radeon HD 8670M (SI Hainan)
constexpr uint16_t kPciDevAmdBonaire       = 0x6658u; // AMD Radeon R7 260X (CIK Bonaire)
constexpr uint16_t kPciDevAmdHawaii        = 0x67B0u; // AMD Radeon R9 290X (CIK Hawaii)
constexpr uint16_t kPciDevAmdKabini        = 0x9830u; // AMD Radeon HD 8400 / 8400E (CIK Kabini)
constexpr uint16_t kPciDevAmdKaveri        = 0x1304u; // AMD Radeon R7 (CIK Kaveri)
constexpr uint16_t kPciDevAmdMullins       = 0x9850u; // AMD Radeon R3 (CIK Mullins)
constexpr uint16_t kPciDevAmdTopaz         = 0x6900u; // AMD Radeon R7 M260 (VI Topaz/Iceland)
constexpr uint16_t kPciDevAmdTonga         = 0x6939u; // AMD Radeon R9 285/380 (VI Tonga)
constexpr uint16_t kPciDevAmdFiji          = 0x7300u; // AMD Radeon R9 Fury (VI Fiji)
constexpr uint16_t kPciDevAmdPolaris10     = 0x67DFu; // AMD Radeon RX 480/580 (VI Polaris 10)
constexpr uint16_t kPciDevAmdPolaris11     = 0x67FFu; // AMD Radeon RX 460/560 (VI Polaris 11)
constexpr uint16_t kPciDevAmdPolaris12     = 0x699Fu; // AMD Radeon RX 550 (VI Polaris 12)
constexpr uint16_t kPciDevAmdCarrizo       = 0x9874u; // AMD Radeon R7 (VI Carrizo)
constexpr uint16_t kPciDevAmdStoney        = 0x98E4u; // AMD Radeon R4/R5 (VI Stoney)

inline constexpr bool pci_is_amd_gcn_si(uint16_t did) {
    return (did >= 0x6780u && did <= 0x679Fu) || // Tahiti
           (did >= 0x6800u && did <= 0x683Fu) || // Pitcairn / Verde
           (did >= 0x6600u && did <= 0x663Fu) || // Oland
           (did >= 0x6660u && did <= 0x666Fu);   // Hainan
}

inline constexpr bool pci_is_amd_gcn_cik(uint16_t did) {
    return (did >= 0x6640u && did <= 0x665Fu) || // Bonaire
           (did >= 0x67A0u && did <= 0x67BFu) || // Hawaii
           (did >= 0x9830u && did <= 0x983Fu) || // Kabini (HD 8400E etc.)
           (did >= 0x1304u && did <= 0x131Du) || // Kaveri
           (did >= 0x9850u && did <= 0x985Fu);   // Mullins
}

inline constexpr bool pci_is_amd_gcn_vi(uint16_t did) {
    return (did >= 0x6900u && did <= 0x693Fu) || // Topaz / Tonga
           (did == 0x7300u)                   || // Fiji
           (did >= 0x67C0u && did <= 0x67FFu) || // Polaris 10 / 11
           (did >= 0x6980u && did <= 0x699Fu) || // Polaris 12
           (did >= 0x9870u && did <= 0x987Fu) || // Carrizo
           (did == 0x98E4u);                     // Stoney
}

inline constexpr bool pci_is_amd_gcn(uint16_t did) {
    return pci_is_amd_gcn_si(did) || pci_is_amd_gcn_cik(did) || pci_is_amd_gcn_vi(did);
}
constexpr uint16_t kPciDevIntelI915G       = 0x2582u; // Intel 915G (Gen3 GMA 900)
constexpr uint16_t kPciDevIntelI915GV      = 0x258Au; // Intel E7221 / 915GV (Gen3)
constexpr uint16_t kPciDevIntelI915GM      = 0x2592u; // Intel 915GM/GMS (Gen3 GMA 900)
constexpr uint16_t kPciDevIntelI945G       = 0x2772u; // Intel 945G (Gen3 GMA 950)
constexpr uint16_t kPciDevIntelI945GM      = 0x27A2u; // Intel 945GM/GMS (Gen3 GMA 950)
constexpr uint16_t kPciDevIntelI945GME     = 0x27AEu; // Intel 945GME (Gen3 GMA 950)
constexpr uint16_t kPciDevIntelQ35         = 0x29B2u; // Intel Q35 (Gen3 GMA 3100)
constexpr uint16_t kPciDevIntelG33         = 0x29C2u; // Intel G33/G31 (Gen3 GMA 3100)
constexpr uint16_t kPciDevIntelQ33         = 0x29D2u; // Intel Q33 (Gen3 GMA 3100)
constexpr uint16_t kPciDevIntelPnvD        = 0xA001u; // Intel Pineview Desktop (Gen3 GMA 3150)
constexpr uint16_t kPciDevIntelPnvM        = 0xA011u; // Intel Pineview Mobile (Gen3 GMA 3150)
constexpr uint16_t kPciDevIntelI946GZ      = 0x2972u; // Intel 946GZ (Gen4 GMA 3000)
constexpr uint16_t kPciDevIntelG35         = 0x2982u; // Intel G35 (Gen4 GMA X3500)
constexpr uint16_t kPciDevIntelQ965        = 0x2992u; // Intel Q965/Q963 (Gen4 GMA 3000)
constexpr uint16_t kPciDevIntelG965        = 0x29A2u; // Intel G965 (Gen4 GMA X3000)
constexpr uint16_t kPciDevIntelGM965       = 0x2A02u; // Intel GM965/GL960 (Gen4 GMA X3100)
constexpr uint16_t kPciDevIntelGME965      = 0x2A12u; // Intel GME965/GLE960 (Gen4 GMA X3100)
constexpr uint16_t kPciDevIntelGM45        = 0x2A42u; // Intel GM45/GS45/GL40 (Gen4.5 GMA 4500MHD)
constexpr uint16_t kPciDevIntelEgl         = 0x2E02u; // Intel Eaglelake IGD (Gen4.5)
constexpr uint16_t kPciDevIntelQ45         = 0x2E12u; // Intel Q45/Q43 (Gen4.5 GMA 4500)
constexpr uint16_t kPciDevIntelG45         = 0x2E22u; // Intel G45/G43 (Gen4.5 GMA X4500HD)
constexpr uint16_t kPciDevIntelG41         = 0x2E32u; // Intel G41 (Gen4.5 GMA X4500)
constexpr uint16_t kPciDevIntelB43         = 0x2E42u; // Intel B43 (Gen4.5 GMA 4500)
constexpr uint16_t kPciDevIntelB43Rev      = 0x2E92u; // Intel B43 rev (Gen4.5 GMA 4500)
constexpr uint16_t kPciDevIntelIlkD        = 0x0042u; // Intel Ironlake Desktop (Gen5 HD Graphics)
constexpr uint16_t kPciDevIntelIlkM        = 0x0046u; // Intel Ironlake Mobile (Gen5 HD Graphics)
constexpr uint16_t kPciDevIntelPoulsbo     = 0x8108u; // Intel SCH US15W GMA 500 (Poulsbo / SGX535)
constexpr uint16_t kPciDevIntelPoulsbo2    = 0x8109u; // Intel SCH US15W GMA 500 (Poulsbo / SGX535)
constexpr uint16_t kPciDevAppleUniNorth    = 0x001Fu;
constexpr uint16_t kPciDevAppleUniNorth2   = 0x0020u;
constexpr uint16_t kPciDevAppleSungem      = 0x0021u;
constexpr uint16_t kPciDevAppleSungem2     = 0x0032u;
constexpr uint16_t kPciDevAppleK2Gmac      = 0x004Cu;
constexpr uint16_t kPciDevAppleKeyLargo    = 0x0022u;
constexpr uint16_t kPciDevApplePangea      = 0x0025u;
constexpr uint16_t kPciDevAppleIntrepid    = 0x003Eu;
constexpr uint16_t kPciDevAppleOhciUsb     = 0x0019u;
constexpr uint16_t kPciDevAppleOhciUsb2    = 0x003Fu;
constexpr uint16_t kPciVendIntersil        = 0x1260u;
constexpr uint16_t kPciDevIntersilPrism25  = 0x3873u; // Intersil Prism 2.5 PCI 802.11b
constexpr uint16_t kPciDevIntersilPrism25M = 0x3872u; // Intersil Prism 2.5 MiniPCI 802.11b

// PCI Base Class & Bridge Subclass Codes
constexpr uint8_t kPciClassStorage    = 0x01u;
constexpr uint8_t kPciClassNetwork    = 0x02u;
constexpr uint8_t kPciClassDisplay    = 0x03u;
constexpr uint8_t kPciClassMultimedia = 0x04u;
constexpr uint8_t kPciSubHda = 0x03u;
constexpr uint8_t kPciClassBridge     = 0x06u;
constexpr uint8_t kPciSubCardBus      = 0x07u;
constexpr uint8_t kPciClassSerial     = 0x0Cu;

inline const char* pci_device_name(uint16_t vendor, uint16_t device, uint8_t cls, uint8_t sub) {
    if (vendor == kPciVendVirtio) {
        switch (device) {
            case kPciDevVirtioNetLegacy:
            case kPciDevVirtioNetModern:  return "virtio-net";
            case kPciDevVirtioBlkLegacy:
            case kPciDevVirtioBlkModern:  return "virtio-blk";
            case kPciDevVirtioBalLegacy:  return "virtio-balloon";
            case kPciDevVirtioConsLegacy:
            case kPciDevVirtioConsModern: return "virtio-console";
            case kPciDevVirtioScsiLegacy: return "virtio-scsi";
            case kPciDevVirtioRngLegacy:
            case kPciDevVirtioRngModern:  return "virtio-rng";
            case kPciDevVirtioGpuModern:  return "virtio-gpu";
            case kPciDevVirtioInpModern:  return "virtio-input";
            default:                      return "virtio-dev";
        }
    }
    if (vendor == kPciVendIntel) {
        switch (device) {
            case kPciDevIntelE1000:     return "intel-e1000";
            case kPciDevIntelE1000e:    return "intel-e1000e";
            case kPciDevIntel82576:     return "intel-82576";
            case kPciDevIntel82580:     return "intel-82580";
            case kPciDevIntel82577LM:   return "intel-82577lm";
            case kPciDevIntel82579V:    return "intel-82579v";
            case kPciDevIntelI218LM:    return "intel-i218-lm";
            case kPciDevIntelI440FX:    return "i440fx-host";
            case kPciDevIntelPiix3Isa:  return "piix3-isa";
            case kPciDevIntelPiix3Ide:  return "piix3-ide";
            case kPciDevIntelPiix4Acpi: return "piix4-acpi";
            case kPciDevIntelIch9Ahci:  return "ich9-ahci";
            case kPciDevIntelI946GZ:
            case kPciDevIntelG35:
            case kPciDevIntelQ965:
            case kPciDevIntelG965:
            case kPciDevIntelGM965:
            case kPciDevIntelGME965:    return "intel-i965";
            case kPciDevIntelGM45:
            case kPciDevIntelEgl:
            case kPciDevIntelQ45:
            case kPciDevIntelG45:
            case kPciDevIntelG41:
            case kPciDevIntelB43:
            case kPciDevIntelB43Rev:    return "intel-g45";
            case kPciDevIntelIlkD:
            case kPciDevIntelIlkM:      return "intel-ilk";
            case kPciDevIntelPoulsbo:
            case kPciDevIntelPoulsbo2:  return "intel-poulsbo";
            default: break;
        }
    }
    if (vendor == kPciVendQemu) {
        switch (device) {
            case kPciDevQxl:          return "qemu-qxl";
            case kPciDevQemuPcieHost: return "qemu-pcie-host";
            case kPciDevQemuXhci:     return "qemu-xhci";
            case kPciDevQemuNvme:     return "qemu-nvme";
            default: break;
        }
    }
    if (vendor == kPciVendAspeed) {
        switch (device) {
            case kPciDevAspeedAst2000: return "aspeed-ast2000";
            case kPciDevAspeedAst2100: return "aspeed-ast2100";
            default: return "aspeed-ast";
        }
    }
    if (vendor == kPciVendBochs && device == kPciDevBochsVga) return "qemu-vga";
    if (vendor == kPciVend3dlabs) {
        switch (device) {
            case kPciDev3dlabsPermedia2:  return "3dlabs-permedia2";
            case kPciDev3dlabsPermedia2v: return "3dlabs-permedia2v";
            case kPciDev3dlabsPermedia3:  return "3dlabs-permedia3";
            case kPciDev3dlabsGamma:      return "3dlabs-gamma";
            case kPciDev3dlabsGlintMx:    return "3dlabs-glint-mx";
            case kPciDev3dlabsGlint300sx: return "3dlabs-glint-300sx";
            case kPciDev3dlabsGlint500tx: return "3dlabs-glint-500tx";
            case kPciDev3dlabsGlintDelta: return "3dlabs-glint-delta";
            default: break;
        }
    }
    if (vendor == kPciVendHp && device == kPciDevHpVisfx) return "hp-visfx";
    if (vendor == kPciVendDec && (device == kPciDevDecTga || device == kPciDevDecTga2)) return "dec-tga";
    if (vendor == kPciVendMatrox) {
        switch (device) {
            case kPciDevMatrox2064W: return "matrox-2064w";
            case kPciDevMatrox1064SG:
            case kPciDevMatrox1064SG_2: return "matrox-1064sg";
            case kPciDevMatrox2164W:
            case kPciDevMatrox2164W_AGP: return "matrox-2164w";
            case kPciDevMatroxG100_PCI:
            case kPciDevMatroxG100: return "matrox-g100";
            case kPciDevMatroxG200_PCI:
            case kPciDevMatroxG200: return "matrox-g200";
            case kPciDevMatroxG200SE_A: return "matrox-g200se-a";
            case kPciDevMatroxG200SE_B: return "matrox-g200se-b";
            case kPciDevMatroxG200EV:  return "matrox-g200ev";
            case kPciDevMatroxG200WB:  return "matrox-g200wb";
            case kPciDevMatroxG200EH:  return "matrox-g200eh";
            case kPciDevMatroxG200ER:  return "matrox-g200er";
            case kPciDevMatroxG200EW3: return "matrox-g200ew3";
            case kPciDevMatroxG200EH3: return "matrox-g200eh3";
            case kPciDevMatroxG200EH5: return "matrox-g200eh5";
            case kPciDevMatroxG400: return "matrox-g400";
            case kPciDevMatroxG550: return "matrox-g550";
            case kPciDevMatroxParhelia512: return "matrox-parhelia-512";
            case kPciDevMatroxParhelia8x:  return "matrox-parhelia-8x";
            case kPciDevMatroxParheliaLx:  return "matrox-parhelia-lx";
            case kPciDevMatroxParheliaLx2: return "matrox-parhelia-lx2";
            case kPciDevMatroxP690:        return "matrox-p690";
            case kPciDevMatroxM9x:         return "matrox-m9x";
            default: return "matrox-mga";
        }
    }
    if (vendor == kPciVend3dfx) {
        switch (device) {
            case kPciDev3dfxVoodoo1: return "3dfx-voodoo1";
            case kPciDev3dfxVoodoo2: return "3dfx-voodoo2";
            case kPciDev3dfxBanshee: return "3dfx-banshee";
            case kPciDev3dfxVelocity: return "3dfx-velocity";
            case kPciDev3dfxVoodoo3: return "3dfx-voodoo3";
            case kPciDev3dfxVoodoo4: return "3dfx-voodoo4";
            case kPciDev3dfxVoodoo5: return "3dfx-voodoo5";
            default: return "3dfx";
        }
    }
    if (vendor == kPciVendCirrus) {
        switch (device) {
            case kPciDevCirrus5430:   return "cirrus-gd5430";
            case kPciDevCirrus5434:   return "cirrus-gd5434";
            case kPciDevCirrus5436:   return "cirrus-gd5436";
            case kPciDevCirrus5446:   return "cirrus-gd5446";
            case kPciDevCirrus5480:   return "cirrus-gd5480";
            case kPciDevCirrus5464:   return "cirrus-gd5464";
            case kPciDevCirrus5464Bd: return "cirrus-gd5464bd";
            case kPciDevCirrus5465:   return "cirrus-gd5465";
            default: break;
        }
    }
    if (vendor == kPciVendRendition) {
        switch (device) {
            case kPciDevRenditionV1000: return "rendition-v1000";
            case kPciDevRenditionV2x00: return "rendition-v2x00";
            default: break;
        }
    }
    if (vendor == kPciVend3dlabs) {
        switch (device) {
            case kPciDev3dlabsGlint300sx: return "3dlabs-glint-300sx";
            case kPciDev3dlabsGlint500tx: return "3dlabs-glint-500tx";
            case kPciDev3dlabsGlintDelta: return "3dlabs-glint-delta";
            case kPciDev3dlabsGlintMx:    return "3dlabs-glint-mx";
            case kPciDev3dlabsPermedia2:  return "3dlabs-permedia2";
            case kPciDev3dlabsGamma:      return "3dlabs-glint-gamma";
            case kPciDev3dlabsPermedia2v: return "3dlabs-permedia2v";
            case kPciDev3dlabsPermedia3:  return "3dlabs-permedia3";
            case kPciDev3dlabsPermedia4:  return "3dlabs-permedia4";
            case kPciDev3dlabsGlintR4:
            case kPciDev3dlabsGlintR4Alt: return "3dlabs-glint-r4";
            default: break;
        }
    }
    if (vendor == kPciVendRealtek) {
        switch (device) {
            case kPciDevRealtek8029: return "ne2k-pci";
            case kPciDevRealtek8139: return "rtl8139";
            case kPciDevRtl8822ce:   return "rtl8822ce";
            case kPciDevRtl8111:
            case kPciDevRtl8161:
            case kPciDevRtl8136:
            case kPciDevRtl8169:
            case kPciDevRtl8167:     return "rtl8111";
            case kPciDevRtl8125:     return "rtl8125";
            case kPciDevRtl8126:     return "rtl8126";
            case kPciDevRtl8127:     return "rtl8127";
            default: break;
        }
    }
    if (vendor == kPciVend3Com) {
        switch (device) {
            case kPciDev3Com3c905C:      return "3com-3c905c";
            case kPciDev3Com3c905B:
            case kPciDev3Com3c905BCombo:
            case kPciDev3Com3c905BFx:    return "3com-3c905b";
            case kPciDev3Com3c920B:      return "3com-3c920b";
            case kPciDev3Com3c980:       return "3com-3c980";
            default:                     return "3com-nic";
        }
    }
    if (vendor == kPciVendVia) {
        switch (device) {
            case kPciDevViaRhine1:       return "via-rhine1";
            case kPciDevViaRhine2:       return "via-rhine2";
            case kPciDevViaRhine3:       return "via-rhine3";
            case kPciDevViaRhine3M:      return "via-rhine3m";
            case kPciDevViaVt6306:       return "via-vt6306-fw";
            case kPciDevViaVt6315:       return "via-vt6315-fw";
            case kPciDevViaChrome9Vx900: return "via-chrome9-vx900";
            default: break;
        }
    }
    if (vendor == kPciVendTi) {
        switch (device) {
            case kPciDevTiTsb43Ab22:     return "ti-tsb43ab22-fw";
            case kPciDevTiTsb43Ab23:     return "ti-tsb43ab23-fw";
            case kPciDevTiTsb82Aa2:      return "ti-tsb82aa2-fw";
            case kPciDevTiPermedia2:     return "3dlabs-permedia2";
            default: break;
        }
    }
    if (vendor == kPciVendBroadcom) {
        switch (device) {
            case kPciDevBcm5709:      return "bcm5709";
            case kPciDevBcm5704:
            case kPciDevBcm5704S:
            case kPciDevBcm5705M:
            case kPciDevBcm5714:
            case kPciDevBcm5714S:
            case kPciDevBcm5715:
            case kPciDevBcm5715S:
            case kPciDevBcm57761:
            case kPciDevBcm57762:
            case kPciDevBcm57765:
            case kPciDevBcm57766:
            case kPciDevBcm57781:
            case kPciDevBcm57782:
            case kPciDevBcm57785:
            case kPciDevBcm57786:
            case kPciDevBcm57791:
            case kPciDevBcm57795:    return "tg3";
            default: break;
        }
    }
    if (vendor == kPciVendSun) {
        switch (device) {
            case kPciDevSunHme:      return "sun-hme";
            case kPciDevSunEri:      return "sun-eri";
            case kPciDevSunGem:      return "sun-gem";
            default: break;
        }
    }
    if (vendor == kPciVendLsi) {
        switch (device) {
            case kPciDevLsiSas1064:
            case kPciDevLsiSas1064a:
            case kPciDevLsiSas1064e:
            case kPciDevLsiSas1066:
            case kPciDevLsiSas1066e:
            case kPciDevLsiSas1068:
            case kPciDevLsiSas1068e: return "lsi-mptsas";
            default: break;
        }
    }
    if (vendor == kPciVendQlogic) {
        switch (device) {
            case kPciDevQla1020:     return "qla1020-scsi";
            case kPciDevQla1016:     return "qla1016-scsi";
            case kPciDevQla1080:     return "qla1080-scsi";
            case kPciDevQla1216:     return "qla1216-scsi";
            case kPciDevQla1240:     return "qla1240-scsi";
            case kPciDevQla1280:     return "qla1280-scsi";
            case kPciDevQla2100:     return "qla2100-fc";
            case kPciDevQla2200:     return "qla2200-fc";
            case kPciDevQla2300:
            case kPciDevQla2312:     return "qla23xx-fc";
            default: break;
        }
    }
    if (vendor == kPciVendAttansic) {
        switch (device) {
            case kPciDevAtherosAr8132: return "atheros-ar8132";
            case kPciDevAtherosAr8131: return "atheros-ar8131";
            default: break;
        }
    }
    if (vendor == kPciVendAtheros) {
        switch (device) {
            case kPciDevAtherosAr928x: return "atheros-ar928x";
            default:                   return "atheros-wifi";
        }
    }
    if (vendor == kPciVendMarvell) {
        switch (device) {
            case kPciDevMarvell88E8036:
            case kPciDevMarvell88E8038:
            case kPciDevMarvell88E8039:
            case kPciDevMarvell88E8040:
            case kPciDevMarvell88E8040T:
            case kPciDevMarvell88E8052:
            case kPciDevMarvell88E8050:
            case kPciDevMarvell88E8053:
            case kPciDevMarvell88E8055:
            case kPciDevMarvell88E8056:
            case kPciDevMarvell88E8071:
            case kPciDevMarvell88E8072:
            case kPciDevMarvell88E8057:
            case kPciDevMarvell88E8059: return "marvell-sky2";
            default: break;
        }
    }
    if (vendor == kPciVendAgere) {
        switch (device) {
            case kPciDevAgereFw322:      return "agere-fw322-fw";
            case kPciDevAgereFw643:      return "agere-fw643-fw";
            default: break;
        }
    }
    if (vendor == kPciVendNec) {
        switch (device) {
            case kPciDevNecUpd72870:
            case kPciDevNecUpd72874:     return "nec-firewire-ohci";
            default: break;
        }
    }
    if (vendor == kPciVendRicoh) {
        switch (device) {
            case kPciDevRicohR5c552:
            case kPciDevRicohR5c832:
            case kPciDevRicohR5u232:     return "ricoh-firewire-ohci";
            default: break;
        }
    }
    if (vendor == kPciVendAti) {
        switch (device) {
            case kPciDevAtiMach32:       return "ati-mach32";
            case kPciDevAtiRv100Qy:
            case kPciDevAtiRv100Qz:      return "ati-radeon-rv100";
            case kPciDevAtiM6Ly:
            case kPciDevAtiM6Lz:         return "ati-radeon-m6";
            case kPciDevAtiRv200:        return "ati-radeon-rv200";
            case kPciDevAtiR200Bb:
            case kPciDevAtiR200Qh:
            case kPciDevAtiR200Ql:
            case kPciDevAtiR200Qm:       return "ati-radeon-r200";
            case kPciDevAtiRv250If:
            case kPciDevAtiRv250Ig:      return "ati-radeon-rv250";
            case kPciDevAtiM9Ld:
            case kPciDevAtiM9Lf:
            case kPciDevAtiM9Lg:         return "ati-radeon-m9";
            case kPciDevAtiRv2805960:
            case kPciDevAtiRv2805961:
            case kPciDevAtiRv2805962:
            case kPciDevAtiRv2805964:
            case kPciDevAtiRv2805965:    return "ati-radeon-rv280";
            case kPciDevAtiM9p5c61:
            case kPciDevAtiM9p5c63:      return "ati-radeon-m9plus";
            case kPciDevAtiRs3005834:
            case kPciDevAtiRs3005835:    return "ati-radeon-rs300";
            case kPciDevAtiRs3507834:
            case kPciDevAtiRs3507835:    return "ati-radeon-rs350";
            case kPciDevAmdR600:         return "amd-r600";
            case kPciDevAmdRv610:
            case kPciDevAmdRv610Pro:     return "amd-rv610";
            case kPciDevAmdRv630Xt:
            case kPciDevAmdRv630Pro:     return "amd-rv630";
            case kPciDevAmdRv670Xt:
            case kPciDevAmdRv670Pro:     return "amd-rv670";
            case kPciDevAmdRv620:        return "amd-rv620";
            case kPciDevAmdRv635:        return "amd-rv635";
            case kPciDevAmdRs780:
            case kPciDevAmdRs780M:       return "amd-rs780";
            case kPciDevAmdRs880:
            case kPciDevAmdRs880D:       return "amd-rs880";
            case kPciDevAmdRv770Xt:
            case kPciDevAmdRv770Pro:     return "amd-rv770";
            case kPciDevAmdRv730Xt:
            case kPciDevAmdRv730Pro:     return "amd-rv730";
            case kPciDevAmdRv710:        return "amd-rv710";
            case kPciDevAmdRv740:        return "amd-rv740";
            case kPciDevAmdJuniperXt:      return "amd-juniper-xt";
            default:
                if (device >= 0x9830u && device <= 0x983Fu) return "amd-kabini";
                if (device >= 0x1304u && device <= 0x131Du) return "amd-kaveri";
                if (device >= 0x9850u && device <= 0x985Fu) return "amd-mullins";
                if (device == kPciDevAmdNavi23)            return "amd-navi23";
                if (device == kPciDevAmdRenoir)            return "amd-renoir";
                if (device == kPciDevAmdRaphael)           return "amd-raphael";
                if (device == kPciDevAmdNavi33)            return "amd-navi33";
                if (device == kPciDevAmdNavi48)            return "amd-navi48";
                if (device == kPciDevAmdNavi44)            return "amd-navi44";
                if (pci_is_amd_gcn_si(device))              return "amd-gcn-si";
                if (pci_is_amd_gcn_cik(device))             return "amd-gcn-cik";
                if (pci_is_amd_gcn_vi(device))              return "amd-gcn-vi";
                return "ati-radeon";
        }
    }
    if (vendor == kPciVendNvidia) {
        switch (device) {
            case kPciDevNvGm107Gtx750Ti:
            case kPciDevNvGm107Gtx750:     return "nv-gm107";
            case kPciDevNvGm108Gt840m:
            case kPciDevNvGm108Gt940mx:    return "nv-gm108";
            case kPciDevNvGm200TitanX:
            case kPciDevNvGm200Gtx980Ti:   return "nv-gm200";
            case kPciDevNvGm204Gtx980:
            case kPciDevNvGm204Gtx970:     return "nv-gm204";
            case kPciDevNvGm206Gtx960:
            case kPciDevNvGm206Gtx950:     return "nv-gm206";
            case kPciDevNvGp100P100_16g:
            case kPciDevNvGp100P100_12g:   return "nv-gp100";
            case kPciDevNvGp102TitanX:
            case kPciDevNvGp102Gtx1080Ti:  return "nv-gp102";
            case kPciDevNvGp104Gtx1080:
            case kPciDevNvGp104Gtx1070:    return "nv-gp104";
            case kPciDevNvGp106Gtx1060_6g:
            case kPciDevNvGp106Gtx1060_3g: return "nv-gp106";
            case kPciDevNvGp107Gtx1050Ti:
            case kPciDevNvGp107Gtx1050:    return "nv-gp107";
            case kPciDevNvGp108Gt1030:
            case kPciDevNvGp108Mx150:      return "nv-gp108";
            case kPciDevNvTu102Rtx2080Ti:
            case kPciDevNvTu102Rtx2080TiA: return "nv-tu102";
            case kPciDevNvTu104Rtx2080:
            case kPciDevNvTu104Rtx2070S:   return "nv-tu104";
            case kPciDevNvTu106Rtx2070:
            case kPciDevNvTu106Rtx2060:    return "nv-tu106";
            case kPciDevNvTu116Gtx1660Ti:
            case kPciDevNvTu116Gtx1660:    return "nv-tu116";
            case kPciDevNvTu117Gtx1650:
            case kPciDevNvTu117Gtx1650M:   return "nv-tu117";
            case kPciDevNvGa100A100_40g:
            case kPciDevNvGa100A100_80g:   return "nv-ga100";
            case kPciDevNvGa102Rtx3090:
            case kPciDevNvGa102Rtx3080:    return "nv-ga102";
            case kPciDevNvGa104Rtx3070:
            case kPciDevNvGa104Rtx3060Ti:  return "nv-ga104";
            case kPciDevNvGa106Rtx3060:
            case kPciDevNvGa106Rtx3060Lhr: return "nv-ga106";
            case kPciDevNvGa107Rtx3050:
            case kPciDevNvGa107Rtx3050M:   return "nv-ga107";
            case kPciDevNvAd102Rtx4090:
            case kPciDevNvAd102Rtx6000Ada: return "nv-ad102";
            case kPciDevNvAd103Rtx4080:
            case kPciDevNvAd103Rtx4080S:   return "nv-ad103";
            case kPciDevNvAd104Rtx4070Ti:
            case kPciDevNvAd104Rtx4070:    return "nv-ad104";
            case kPciDevNvAd106Rtx4060Ti:
            case kPciDevNvAd106Rtx4060Ti16: return "nv-ad106";
            case kPciDevNvAd107Rtx4060:
            case kPciDevNvAd107Rtx4060M:   return "nv-ad107";
            default: break;
        }
    }
    if (vendor == kPciVendXgi) {
        switch (device) {
            case kPciDevXgiVolariZ:      return "xgi-volari-z";
            case kPciDevXgiVolariV:      return "xgi-volari-v";
            case kPciDevXgiVolariV3:     return "xgi-volari-v3";
            default:                     return "xgi-volari";
        }
    }
    if (vendor == kPciVendS3) {
        switch (device) {
            case kPciDevS3Trio64:        return "s3-trio64";
            case kPciDevS3Aurora64Vp:    return "s3-aurora64v+";
            case kPciDevS3Trio64Uvp:     return "s3-trio64uv+";
            case kPciDevS3Vision864:     return "s3-vision864";
            case kPciDevS3Vision968:     return "s3-vision968";
            default: break;
        }
    }
    if (vendor == kPciVendAli) {
        switch (device) {
            case kPciDevAliM5455:        return "ali-m5455-ac97";
            default: break;
        }
    }
    if (vendor == kPciVendApple) {
        switch (device) {
            case kPciDevAppleUniNorth:
            case kPciDevAppleUniNorth2: return "uninorth-host";
            case kPciDevAppleSungem:    return "apple-sungem";
            case kPciDevAppleKeyLargo:  return "keylargo-macio";
            case kPciDevApplePangea:    return "pangea-macio";
            case kPciDevAppleIntrepid:  return "intrepid-macio";
            case kPciDevAppleOhciUsb:
            case kPciDevAppleOhciUsb2:  return "keylargo-usb";
            case kPciDevAppleFwUniNorth:
            case kPciDevAppleFwUniNorth15:
            case kPciDevAppleFwUniNorth2:
            case kPciDevAppleFwK2:      return "apple-firewire-ohci";
            default: break;
        }
    }
    switch (cls) {
        case kPciClassStorage:    return (sub == 0x08u) ? "nvme-blk" : (sub == 0x06u ? "ahci-blk" : "pci-storage");
        case kPciClassNetwork:    return "pci-net";
        case kPciClassDisplay:    return "pci-display";
        case kPciClassMultimedia: return "pci-audio";
        case kPciClassBridge:     return (sub == 0x00u) ? "host-bridge" : ((sub == kPciSubCardBus) ? "cardbus-bridge" : "pci-bridge");
        case kPciClassSerial:     return (sub == 0x00u) ? "firewire-ohci" : ((sub == 0x03u) ? "usb-ctrl" : "serial-ctrl");
        default:                  return "pci-dev";
    }
}

} // namespace abi
