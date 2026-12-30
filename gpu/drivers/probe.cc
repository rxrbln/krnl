// Display and GPU hardware discovery and driver probe dispatcher
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/cmdline.h"
#include "common/pci_client.h"
#include "drivers/fb_drv.h"
#include "common/pci_client.h"
#include "common/read_all.h"

// The Makefile lists the platform drivers of the arch (FB_PLATFORM_<arch>): displays as FB_PLATFORM_DRIVERS(X), each
// X(kind, probe), render engines as FB_PLATFORM_RENDER(X), each X(attach, displays). Without them: PCI tables only.
#ifndef FB_PLATFORM_DRIVERS
#define FB_PLATFORM_DRIVERS(X)
#define FB_PLATFORM_RENDER(X)
#endif
#ifndef FB_BUS_DRIVERS
#define FB_BUS_DRIVERS 1
#endif

namespace fb {
void attach_powervr_pcx(abi::IoRing& ring, FbDev& display);

// Displays a render engine attaches to
constexpr unsigned kOnPlatformFb = 1u, kOnBootFb = 2u;
#define FB_DECLARE_RENDER(attach_, on_) void attach_(abi::IoRing& ring, FbDev& display);
FB_PLATFORM_RENDER(FB_DECLARE_RENDER)
#undef FB_DECLARE_RENDER

namespace {

FbDev g_mem_fb{};

void attach_render([[maybe_unused]] abi::IoRing& ring, [[maybe_unused]] FbDev& display, [[maybe_unused]] unsigned on) {
#define FB_ATTACH_RENDER(attach_, on_) if ((on_) & on) attach_(ring, display);
    FB_PLATFORM_RENDER(FB_ATTACH_RENDER)
#undef FB_ATTACH_RENDER
}

} // namespace

#if FB_BUS_DRIVERS
namespace {

struct PciFbDriverEntry {
    uint16_t vendor;
    uint16_t device;
    FbDev* (*probe)(abi::IoRing&, const abi::PciDevInfo&);
};

using PciProbe = FbDev* (*)(abi::IoRing&, const abi::PciDevInfo&);

// The Intel driver for a device ID without an exact table entry: xe, gen8, gen6, else none
PciProbe intel_probe_for(uint16_t device) {
    if (intel_xe_claims(device)) return probe_intel_xe_pci;
    if (intel_gen8_claims(device)) return probe_intel_gen8_pci;
    if (intel_gen6_claims(device)) return probe_intel_gen6_pci;
    return nullptr;
}

constexpr PciFbDriverEntry kNativeGpuDrivers[] = {
    {abi::kPciVendMatrox, abi::kPciDevMatroxG400,      probe_matrox_mga_pci},
    {abi::kPciVendNumber9, abi::kPciDevNumber9I128T2r4, probe_number9_i128_pci},
    {abi::kPciVendNumber9, abi::kPciDevNumber9I128T2r,  probe_number9_i128_pci},
    {abi::kPciVendNumber9, abi::kPciDevNumber9I128,     probe_number9_i128_pci},
    {abi::kPciVendNumber9, abi::kPciDevNumber9I128_2,   probe_number9_i128_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG550,      probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200,      probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200_PCI,  probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200SE_A,     probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200SE_B,     probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200EV,       probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200WB,       probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200EH,       probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200ER,       probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200EW3,      probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200EH3,      probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG200EH5,      probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatrox2064W,     probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatrox2164W,     probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatrox2164W_AGP, probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatrox1064SG,    probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatrox1064SG_2,  probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG100,      probe_matrox_mga_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxG100_PCI,  probe_matrox_mga_pci},
    {abi::kPciVend3dfx,   abi::kPciDev3dfxVoodoo1,     probe_3dfx_voodoo_pci},
    {abi::kPciVend3dfx,   abi::kPciDev3dfxVoodoo2,     probe_3dfx_voodoo_pci},
    {abi::kPciVend3dfx,   abi::kPciDev3dfxBanshee,     probe_3dfx_voodoo_pci},
    {abi::kPciVend3dfx,   abi::kPciDev3dfxVelocity,    probe_3dfx_voodoo_pci},
    {abi::kPciVend3dfx,   abi::kPciDev3dfxVoodoo3,     probe_3dfx_voodoo_pci},
    {abi::kPciVend3dfx,   abi::kPciDev3dfxVoodoo4,     probe_3dfx_voodoo_pci},
    {abi::kPciVend3dfx,   abi::kPciDev3dfxVoodoo5,     probe_3dfx_voodoo_pci},
    {abi::kPciVendRendition, abi::kPciDevRenditionV1000, probe_rendition_verite_pci},
    {abi::kPciVendRendition, abi::kPciDevRenditionV2x00, probe_rendition_verite_pci},
    {abi::kPciVendNvidia, abi::kPciDevNv1_0008, probe_nv_nv1_pci},
    {abi::kPciVendNvidia, abi::kPciDevNv1_0009, probe_nv_nv1_pci},
    {abi::kPciVendSgs, abi::kPciDevNv1_0008, probe_nv_nv1_pci},
    {abi::kPciVendSgs, abi::kPciDevNv1_0009, probe_nv_nv1_pci},
    {abi::kPciVendSgs, abi::kPciDevStg4000, probe_powervr_kyro_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxParhelia512, probe_matrox_parhelia_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxParhelia8x,  probe_matrox_parhelia_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxParheliaLx,  probe_matrox_parhelia_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxParheliaLx2, probe_matrox_parhelia_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxP690,        probe_matrox_parhelia_pci},
    {abi::kPciVendMatrox, abi::kPciDevMatroxM9x,         probe_matrox_m9x_pci},
    // 3Dlabs Wildcat II 5000/5110, XVR-500 (Bobcat), Intergraph Wildcat II PCI Lite
    {0x3D3Du, 0x07A1u, probe_3dlabs_wildcat_pci}, {0x3D3Du, 0x07A2u, probe_3dlabs_wildcat_pci},
    {0x1091u, 0x07A0u, probe_3dlabs_wildcat_pci},
    {abi::kPciVendVia,    abi::kPciDevViaChrome9Vx900,   probe_via_chrome9_pci},
    // VIA UniChrome: CLE266, KM400/P4M800, K8M800, PM800, CN700/P4M800 Pro, CX700, P4M890
    {abi::kPciVendVia, 0x3122u, probe_via_unichrome_pci}, {abi::kPciVendVia, 0x3022u, probe_via_unichrome_pci},
    {abi::kPciVendVia, 0x7205u, probe_via_unichrome_pci}, {abi::kPciVendVia, 0x3108u, probe_via_unichrome_pci},
    {abi::kPciVendVia, 0x3118u, probe_via_unichrome_pci}, {abi::kPciVendVia, 0x3344u, probe_via_unichrome_pci},
    {abi::kPciVendVia, 0x3157u, probe_via_unichrome_pci}, {abi::kPciVendVia, 0x3343u, probe_via_unichrome_pci},
    {abi::kPciVendS3, abi::kPciDevS3Trio64, probe_s3_trio64_pci},
    {abi::kPciVendS3, abi::kPciDevS3Aurora64Vp, probe_s3_trio64_pci},
    {abi::kPciVendS3, abi::kPciDevS3Trio64Uvp, probe_s3_trio64_pci},
    {abi::kPciVendS3, abi::kPciDevS3Vision864, probe_s3_trio64_pci},
    {abi::kPciVendS3, abi::kPciDevS3Vision968, probe_s3_trio64_pci},
    {abi::kPciVendS3, abi::kPciDevS3Virge, probe_s3_virge_pci},
    {abi::kPciVendS3, abi::kPciDevS3VirgeVx, probe_s3_virge_pci},
    {abi::kPciVendS3, abi::kPciDevS3VirgeDxGx, probe_s3_virge_pci},
    {abi::kPciVendS3, abi::kPciDevS3VirgeGx2, probe_s3_virge_pci},
    {abi::kPciVendS3, abi::kPciDevS3VirgeMx, probe_s3_virge_pci},
    {abi::kPciVendS3, abi::kPciDevS3VirgeMxPlus, probe_s3_virge_pci},
    {abi::kPciVendS3, abi::kPciDevS3VirgeMxPlusMv, probe_s3_virge_pci},
    {abi::kPciVendS3, abi::kPciDevS3Trio3d, probe_s3_virge_pci},
    {abi::kPciVendS3, abi::kPciDevS3Trio3d2x, probe_s3_virge_pci},
    {abi::kPciVendS3, abi::kPciDevS3Savage3D, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3Savage3DMv, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3Savage4, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3Savage4B, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3ProSavagePm, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3ProSavageKm, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SavageMxMv, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SavageMx, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SavageIxMv, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SavageIx, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SuperSavageMx128, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SuperSavageMx64, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SuperSavageMx64C, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SuperSavageIx128Sdr, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SuperSavageIx128Ddr, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SuperSavageIx64Sdr, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SuperSavageIx64Ddr, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SuperSavageIxCSdr, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3SuperSavageIxCDdr, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3TwisterP, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3TwisterK, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3ProSavageDdr, probe_s3_savage_pci},
    {abi::kPciVendS3, abi::kPciDevS3ProSavageDdrK, probe_s3_savage_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsPermedia2,  probe_3dlabs_permedia_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsPermedia2v, probe_3dlabs_permedia_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsPermedia3,  probe_3dlabs_permedia_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsPermedia4,  probe_3dlabs_permedia_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsGlintR4,    probe_3dlabs_permedia_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsGlintR4Alt, probe_3dlabs_permedia_pci},
    {abi::kPciVendTi,     abi::kPciDevTiPermedia2,      probe_3dlabs_permedia_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsGamma,      probe_3dlabs_glint_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsGlintDelta, probe_3dlabs_glint_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsGlint500tx, probe_3dlabs_glint_pci},
    {abi::kPciVend3dlabs, abi::kPciDev3dlabsGlint300sx, probe_3dlabs_glint_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiR100Qd,   probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiR100Qe,   probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiR100Qf,   probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiR100Qg,   probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv100Qy,  probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv100Qz,  probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRn50,     probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiM6Ly,     probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiM6Lz,     probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv200,    probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiR200Bb, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiR200Qh, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiR200Ql, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiR200Qm, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv250If, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv250Ig, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiM9Ld, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiM9Lf, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiM9Lg, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv2805960, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv2805961, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv2805962, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv2805964, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRv2805965, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiM9p5c61, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiM9p5c63, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRs3005834, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRs3005835, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRs3507834, probe_ati_radeon_pci},
    {abi::kPciVendAti,    abi::kPciDevAtiRs3507835, probe_ati_radeon_pci},
    // SiS 315H, 315, 315PRO
    {abi::kPciVendSis, 0x0310u, probe_sis_315_pci}, {abi::kPciVendSis, 0x0315u, probe_sis_315_pci}, {abi::kPciVendSis, 0x0325u, probe_sis_315_pci},
    // XGI Volari Z7/Z9/Z11, V3XT/V5/V8, V3
    {abi::kPciVendXgi, abi::kPciDevXgiVolariZ, probe_xgi_volari_pci},
    {abi::kPciVendXgi, abi::kPciDevXgiVolariV, probe_xgi_volari_pci},
    {abi::kPciVendXgi, abi::kPciDevXgiVolariV3, probe_xgi_volari_pci},
    // Intel i810, i810-DC100, i810E, i815
    {abi::kPciVendIntel, 0x7121u, probe_intel_i810_pci}, {abi::kPciVendIntel, 0x7123u, probe_intel_i810_pci},
    {abi::kPciVendIntel, 0x7125u, probe_intel_i810_pci}, {abi::kPciVendIntel, 0x1132u, probe_intel_i810_pci},
    // Intel i740: AGP, and PCI boards with a PCI-AGP bridge (Real3D StarFighter PCI)
    {abi::kPciVendIntel, abi::kPciDevI740Agp, probe_intel_i740_pci}, {abi::kPciVendIntel, abi::kPciDevI740Pci, probe_intel_i740_pci},
    {abi::kPciVendReal3d, abi::kPciDevI740Pci, probe_intel_i740_pci},
    // ATI Rage 128: GL/VR, 4X, Pro, Pro Ultra, Mobility M3/M4
    {abi::kPciVendAti, 0x4C45u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x4C46u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x4D46u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x4D4Cu, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5041u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5042u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5043u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5044u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5045u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5046u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5047u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5048u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5049u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x504Au, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x504Bu, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x504Cu, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x504Du, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x504Eu, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x504Fu, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5050u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5051u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5052u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5053u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5054u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5055u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5056u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5057u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5058u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5245u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5246u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5247u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x524Bu, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x524Cu, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5345u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5346u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5347u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5348u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x534Bu, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x534Cu, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x534Du, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x534Eu, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5446u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x544Cu, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5452u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5453u, probe_ati_rage128_pci}, {abi::kPciVendAti, 0x5454u, probe_ati_rage128_pci},
    {abi::kPciVendAti, 0x5455u, probe_ati_rage128_pci},
    // ATI Mach32 (68800AX PCI)
    {abi::kPciVendAti, abi::kPciDevAtiMach32, probe_ati_mach32_pci},
    // ATI Mach64: 3D Rage Pro, Rage LT Pro, Rage XL/XC, Rage Mobility
    {abi::kPciVendAti, 0x4742u, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x4744u, probe_ati_mach64_pci},
    {abi::kPciVendAti, 0x4749u, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x4750u, probe_ati_mach64_pci},
    {abi::kPciVendAti, 0x4751u, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x4C42u, probe_ati_mach64_pci},
    {abi::kPciVendAti, 0x4C44u, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x4C49u, probe_ati_mach64_pci},
    {abi::kPciVendAti, 0x4C50u, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x4C51u, probe_ati_mach64_pci},
    {abi::kPciVendAti, 0x474Cu, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x474Du, probe_ati_mach64_pci},
    {abi::kPciVendAti, 0x474Eu, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x474Fu, probe_ati_mach64_pci},
    {abi::kPciVendAti, 0x4752u, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x4753u, probe_ati_mach64_pci},
    {abi::kPciVendAti, 0x4C4Du, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x4C4Eu, probe_ati_mach64_pci},
    {abi::kPciVendAti, 0x4C52u, probe_ati_mach64_pci}, {abi::kPciVendAti, 0x4C53u, probe_ati_mach64_pci},
    // AMD R300 / R350 / R360 / RV350 / RV360 / RV370 / RV380
    {abi::kPciVendAti, 0x4144u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4145u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4146u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4147u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4E44u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4E45u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4E46u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4E47u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4148u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4E48u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4E49u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4E4Au, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4E4Bu, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4150u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4151u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4152u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4153u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4E50u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4E54u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x3E50u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x5460u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x5B60u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x5B62u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x5B63u, probe_amd_r300_pci},
    // AMD R400 / R420 / R423 / R430 / R480 / RV410 / RS480 / RS482
    {abi::kPciVendAti, 0x4A48u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4A49u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4A4Au, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4A4Bu, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x4A4Cu, probe_amd_r300_pci}, {abi::kPciVendAti, 0x4A50u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x5548u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x5549u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x554Au, probe_amd_r300_pci}, {abi::kPciVendAti, 0x554Bu, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x554Du, probe_amd_r300_pci}, {abi::kPciVendAti, 0x554Fu, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x5D4Du, probe_amd_r300_pci}, {abi::kPciVendAti, 0x5D4Fu, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x5D52u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x5653u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x5E4Bu, probe_amd_r300_pci}, {abi::kPciVendAti, 0x5E4Cu, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x5E4Du, probe_amd_r300_pci}, {abi::kPciVendAti, 0x5954u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x5974u, probe_amd_r300_pci},
    // AMD R500 / RV515 / RV516 / R520 / RV530 / RV560 / RV570 / R580
    {abi::kPciVendAti, 0x7142u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x7146u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x7147u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x7149u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x7183u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x7100u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x7109u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x710Au, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x71C0u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x71C2u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x71C5u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x71C6u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x7280u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x7288u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x7291u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x7240u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x7244u, probe_amd_r300_pci}, {abi::kPciVendAti, 0x7249u, probe_amd_r300_pci},
    {abi::kPciVendAti, 0x724Bu, probe_amd_r300_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdNavi23,   probe_amd_rdna_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRenoir,   probe_amd_rdna_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRaphael,  probe_amd_rdna_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdNavi33,   probe_amd_rdna_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdNavi48,   probe_amd_rdna_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdNavi44,   probe_amd_rdna_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdJuniperXt,  probe_amd_juniper_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdR600,     probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv610,    probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv610Pro, probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv630Xt,  probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv630Pro, probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv670Xt,  probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv670Pro, probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv620,    probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv635,    probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRs780,    probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRs780M,   probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRs880,    probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRs880D,   probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv770Xt,  probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv770Pro, probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv730Xt,  probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv730Pro, probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv710,    probe_amd_r600_pci},
    {abi::kPciVendAti,    abi::kPciDevAmdRv740,    probe_amd_r600_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelI915G,  probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelI915GV, probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelI915GM, probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelI945G,  probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelI945GM, probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelI945GME,probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelQ35,    probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelG33,    probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelQ33,    probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelPnvD,   probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelPnvM,   probe_intel_i915_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelPoulsbo,  probe_intel_poulsbo_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelPoulsbo2, probe_intel_poulsbo_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelI946GZ, probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelG35,    probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelQ965,   probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelG965,   probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelGM965,  probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelGME965, probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelGM45,   probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelEgl,    probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelQ45,    probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelG45,    probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelG41,    probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelB43,    probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelB43Rev, probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelIlkD,   probe_intel_i965_pci},
    {abi::kPciVendIntel,  abi::kPciDevIntelIlkM,   probe_intel_i965_pci},
    // Intel DG1 (Xe-LP discrete, include/drm/intel/pciids.h INTEL_DG1_IDS)
    {abi::kPciVendIntel, 0x4905u, probe_intel_xe_pci}, {abi::kPciVendIntel, 0x4906u, probe_intel_xe_pci},
    {abi::kPciVendIntel, 0x4907u, probe_intel_xe_pci}, {abi::kPciVendIntel, 0x4908u, probe_intel_xe_pci},
    {abi::kPciVendIntel, 0x4909u, probe_intel_xe_pci},
    // Intel Battlemage G21/G31 (Xe2 discrete): Arc Pro B50 0xE212, Arc Pro B70 0xE223.
    {abi::kPciVendIntel, 0xE212u, probe_intel_xe_pci}, {abi::kPciVendIntel, 0xE223u, probe_intel_xe_pci},
    {abi::kPciVendVirtio, abi::kPciDevVirtioGpuModern, probe_virtio_gpu_pci},
    // VMware SVGA II
    {0x15ADu, 0x0405u, probe_vmware_svga_pci},
    // SPICE QXL
    {abi::kPciVendQemu, abi::kPciDevQxl, probe_qemu_qxl_pci},
    // ASPEED AST2000-AST2600 BMC VGA/2D
    {abi::kPciVendAspeed, abi::kPciDevAspeedAst2000, probe_aspeed_ast_pci},
    {abi::kPciVendAspeed, abi::kPciDevAspeedAst2100, probe_aspeed_ast_pci},
    // SiS 6326, 300/305, 540, 630/730
    {abi::kPciVendSis, 0x6326u, probe_sis_300_pci}, {abi::kPciVendSis, 0x0300u, probe_sis_300_pci},
    {abi::kPciVendSis, 0x5300u, probe_sis_300_pci}, {abi::kPciVendSis, 0x6300u, probe_sis_300_pci},
    // Trident 3DImage 9750, 9850
    {0x1023u, 0x9750u, probe_trident_3dimage_pci}, {0x1023u, 0x9850u, probe_trident_3dimage_pci},
    {abi::kPciVendHp,     abi::kPciDevHpVisfx,     probe_hp_visfx_pci},
    {abi::kPciVendDec, abi::kPciDevDecTga, probe_dec_tga_pci}, {abi::kPciVendDec, abi::kPciDevDecTga2, probe_dec_tga_pci},
    // Cirrus Logic CL-GD543x / CL-GD5446 / CL-GD5480 (Alpine)
    {abi::kPciVendCirrus, abi::kPciDevCirrus5446,   probe_cirrus_gd5446_pci},
    {abi::kPciVendCirrus, abi::kPciDevCirrus5430,   probe_cirrus_gd5446_pci},
    {abi::kPciVendCirrus, abi::kPciDevCirrus5434,   probe_cirrus_gd5446_pci},
    {abi::kPciVendCirrus, abi::kPciDevCirrus5436,   probe_cirrus_gd5446_pci},
    {abi::kPciVendCirrus, abi::kPciDevCirrus5480,   probe_cirrus_gd5446_pci},
    // Cirrus Logic CL-GD5464 / 5464BD / 5465 (Laguna3D)
    {abi::kPciVendCirrus, abi::kPciDevCirrus5464,   probe_cirrus_laguna_pci},
    {abi::kPciVendCirrus, abi::kPciDevCirrus5464Bd, probe_cirrus_laguna_pci},
    {abi::kPciVendCirrus, abi::kPciDevCirrus5465,   probe_cirrus_laguna_pci},
    // Silicon Motion Lynx3DM / Lynx3DM+ (SM720), Lynx3D (SM820)
    {0x126fu, 0x0720u, probe_smi_lynx3d_pci}, {0x126fu, 0x0820u, probe_smi_lynx3d_pci},
};

constexpr PciFbDriverEntry kPciFbDrivers[] = {
    {abi::kPciVendBochs, abi::kPciDevBochsVga, probe_bochs_vbe_pci},
};

uint16_t parse_hex_n(const char* s, int digs) {
    uint16_t v = 0;
    for (int i = 0; i < digs; ++i) {
        const char c = s[i];
        uint16_t d = 0;
        if (c >= '0' && c <= '9') d = static_cast<uint16_t>(c - '0');
        else if (c >= 'a' && c <= 'f') d = static_cast<uint16_t>(10 + c - 'a');
        else if (c >= 'A' && c <= 'F') d = static_cast<uint16_t>(10 + c - 'A');
        v = static_cast<uint16_t>((v << 4) | d);
    }
    return v;
}

// Map the display BARs of the device on this /dev/pci line and hand them to a driver probe.
// NVIDIA display controllers: each driver checks the PMC_BOOT_0 chipset itself.
FbDev* probe_nv_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (pinfo.device == abi::kPciDevNv1_0008 || pinfo.device == abi::kPciDevNv1_0009) return nullptr; // NV1 has its own driver
    if (FbDev* d = probe_nv_riva_pci(ring, pinfo)) return d;
    if (FbDev* d = probe_nv_curie_pci(ring, pinfo)) return d;
    if (FbDev* d = probe_nv_tesla_pci(ring, pinfo)) return d;
    if (FbDev* d = probe_nv_fermi_pci(ring, pinfo)) return d;
    if (FbDev* d = probe_nv_kepler_pci(ring, pinfo)) return d;
    if (FbDev* d = probe_nv_maxwell_pci(ring, pinfo)) return d;
    return probe_nv_turing_pci(ring, pinfo);
}

// Bus address of a CPU address inside a mapped memory BAR, 0 outside of them
uint64_t bar_bus_address(const abi::PciDevInfo& p, uintptr_t va) {
    for (uint32_t n = 0; n < abi::kPciNumBars; ++n)
        if (abi::pci_bar_is_mem(p, n) && abi::pci_bar_va(p, n) && va >= p.bar[n].va && va - p.bar[n].va < p.bar[n].map_size)
            return p.bar[n].addr + (va - p.bar[n].va);
    return 0;
}

FbDev* map_and_probe(abi::IoRing& ring, const char* ln, FbDev* (*probe)(abi::IoRing&, const abi::PciDevInfo&)) {
    const uint8_t bus  = static_cast<uint8_t>(parse_hex_n(ln, 2));
    const uint8_t slot = static_cast<uint8_t>(parse_hex_n(ln + 3, 2));
    const uint8_t func = static_cast<uint8_t>(ln[6] - '0');
    abi::PciDevInfo pinfo{};
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&pinfo), sizeof(pinfo), 3, 109);
    q.aux[0] = abi::pci_encode_bdf(bus, slot, func);
    // Prefetchable BARs are VRAM apertures: map them write-combining (VirtIO keeps its config BAR uncached).
    q.aux[1] = (parse_hex_n(ln + 8, 4) == abi::kPciVendVirtio) ? 0u : (1u << abi::kPciNumBars) - 1u;
    // Intel Gen4-12/Xe: BAR0 holds MMIO plus the GGTT PTE array and stays uncached (Linux maps MMIO UC);
    // BAR2 is the prefetchable aperture (LMEM or GMADR) and stays write-combining.
    if (probe == probe_intel_xe_pci || probe == probe_intel_gen8_pci || probe == probe_intel_gen6_pci ||
        probe == probe_intel_i965_pci) q.aux[1] = 1u << 2;
    // Pineview has registers in BAR0 and page table entries in BAR3. Only the aperture allows combined writes.
    const uint32_t pnv_dev = parse_hex_n(ln + 13, 4);
    if (parse_hex_n(ln + 8, 4) == 0x8086 && (pnv_dev == 0xa001 || pnv_dev == 0xa011)) q.aux[1] = 1u << 2;
    if (probe == probe_amd_juniper_pci) q.aux[1] = 1u; // BAR0 VRAM only. BAR2 holds device registers.
    if (probe == probe_3dfx_voodoo_pci) q.aux[1] = 1u << 1; // BAR0 registers, BAR1 the frame buffer with the ring
    // NVIDIA BAR0 contains ordered MMIO, including repeated writes to the PGRAPH context program port.
    if (probe == probe_nv_pci) q.aux[1] = 1u << 1;
    if (probe == probe_nv_nv1_pci) q.aux[1] = 0u; // NV1 BAR0: registers, channel FIFO and VRAM in one, uncached
    if (probe == probe_powervr_kyro_pci) q.aux[1] = 1u; // KYRO BAR0 VRAM, BAR1 registers
    if (probe == probe_intel_i740_pci) q.aux[1] = 1u; // i740 BAR0 local memory, BAR1 registers
    if (probe == probe_cirrus_laguna_pci) q.aux[1] = (pnv_dev == abi::kPciDevCirrus5464) ? (1u << 1) : 1u; // 5464: BAR0 MMIO / BAR1 FB; 5464BD & 5465: BAR0 FB / BAR1 MMIO
    if (probe == probe_aspeed_ast_pci) q.aux[1] = 1u; // BAR0 VRAM WC, BAR1 MMIO UC
    if (probe == probe_qemu_qxl_pci) q.aux[1] = 1u << 1; // BAR0 RAM/rings UC, BAR1 VRAM WC, BAR2 ROM UC
    if (probe == probe_cirrus_gd5446_pci) q.aux[1] = 1u; // BAR0 VRAM WC, BAR1 MMIO UC
    if (probe == probe_rendition_verite_pci) q.aux[1] = 1u; // BAR0 local memory, BAR2 MMIO registers
    if (probe == probe_xgi_volari_pci) q.aux[1] = 1u; // BAR0 VRAM WC, BAR1 MMIO UC
    if (probe == probe_s3_trio64_pci || probe == probe_ati_mach32_pci) q.aux[1] = 0u; // BAR0 shares VRAM and MMIO
    const auto pid = static_cast<uint32_t>(usr::ring_call(ring, usr::make_sqe(abi::OpCode::kGetId, 0, 0, 0, 0, 108)));
    // Fails when another process drives the function. Its owner keeps bus mastering when an earlier driver ends late.
    if (usr::pci_bind(ring, ln, "gpu-srv", pid) < 0) return nullptr;
    FbDev* const d = usr::ring_call(ring, q) == 0 && pinfo.present ? probe(ring, pinfo) : nullptr;
    // A card other than the console one was bound by init and cannot bind itself again
    if (!d) {
        if (g_probe_scope.console) (void)usr::pci_unbind(ring, ln);
    } else if (!d->vram_bus) {
        d->vram_bus = bar_bus_address(pinfo, reinterpret_cast<uintptr_t>(d->pixels));
    }
    return d;
}

} // namespace

FbDev* probe_pci_table(abi::IoRing& ring, const PciFbDriverEntry* table, size_t count) {
    usr::Vec<char> pbuf;
    if (!usr::read_all(ring, "/dev/pci", pbuf)) return nullptr;
    const char* p = pbuf.data();
    while (*p != '\0') {
        const char* ln = p;
        while (*p != '\0' && *p != '\n') ++p;
        const size_t ll = static_cast<size_t>(p - ln);
        if (*p == '\n') ++p;
        if (ll < 17 || ln[2] != ':' || ln[5] != '.' || ln[12] != ':') continue;
        if (!g_probe_scope.takes(abi::pci_encode_bdf(static_cast<uint8_t>(parse_hex_n(ln, 2)), static_cast<uint8_t>(parse_hex_n(ln + 3, 2)),
                                                     static_cast<uint8_t>(ln[6] - '0'))))
            continue;
        const uint16_t vend = parse_hex_n(ln + 8, 4);
        const uint16_t did  = parse_hex_n(ln + 13, 4);
        bool listed = false;
        for (size_t i = 0; i < count; ++i) {
            const auto& drv = table[i];
            if (drv.vendor == vend && drv.device == did) {
                listed = true;
                if (FbDev* d = map_and_probe(ring, ln, drv.probe)) return d;
            }
        }
        if (table == kNativeGpuDrivers && vend == abi::kPciVendAti && abi::pci_is_amd_gcn(did)) {
            if (FbDev* d = map_and_probe(ring, ln, probe_amd_gcn_pci)) return d;
        }
        const bool display = ll >= 24 && ln[18] == 'c' && ln[21] == '=' && parse_hex_n(ln + 22, 2) == abi::kPciClassDisplay;
        const bool nv = vend == abi::kPciVendNvidia || vend == abi::kPciVendNvidiaSgs;
        if (table == kNativeGpuDrivers && display && nv) {
            if (FbDev* d = map_and_probe(ring, ln, probe_nv_pci)) return d;
        }
        // Intel: one driver by device ID, so only its BARs get mapped, with its write-combining mask
        if (table == kNativeGpuDrivers && display && vend == abi::kPciVendIntel && !listed) {
            if (const PciProbe probe = intel_probe_for(did))
                if (FbDev* d = map_and_probe(ring, ln, probe)) return d;
        }
    }
    return nullptr;
}
#endif

namespace {

FbDev* probe_display(abi::IoRing& ring) {
    // Only the framebuffer of the firmware or loader; without one the console stays in text mode.
    if (usr::cmdline_has(ring, "gpu=boot")) return g_probe_scope.console ? probe_boot_fb(ring) : nullptr;
#if FB_BUS_DRIVERS
    // 0. Prefer native hardware GPU drivers (e.g., Matrox MGA G400 KMS + 2D/3D accel).
    if (FbDev* d = probe_pci_table(ring, kNativeGpuDrivers,
                                   sizeof(kNativeGpuDrivers) / sizeof(kNativeGpuDrivers[0]))) {
        return d;
    }
#endif

    // 0b. Platform-discovered native display engines (BCM2711 VC4 Mailbox/HDMI, Allwinner D1 DE2, Rockchip VOPB, Sun FFB/AFB,
    // NVIDIA Tegra DC/HDMI).
    if (g_probe_scope.console) {
        FbDev* plat = nullptr;
        usr::for_each_platform_dev(ring, [&](uint32_t, [[maybe_unused]] const abi::PlatformDevInfo& dev) {
#define FB_PROBE_PLATFORM(kind_, probe_) \
    if (!plat && dev.kind == abi::kind_) plat = probe_(ring, dev);
            FB_PLATFORM_DRIVERS(FB_PROBE_PLATFORM)
#undef FB_PROBE_PLATFORM
            return plat == nullptr;
        });
        if (plat) {
            attach_render(ring, *plat, kOnPlatformFb);
            return plat;
        }
    }

    // 1. Firmware/bootloader-initialized framebuffer (e.g., UEFI GOP, Multiboot VBE).
    if (FbDev* d = g_probe_scope.console ? probe_boot_fb(ring) : nullptr) {
        attach_render(ring, *d, kOnBootFb);
        return d;
    }

#if FB_BUS_DRIVERS
    // 2. Fallback PCI display drivers (e.g., Bochs VBE).
    if (FbDev* d = probe_pci_table(ring, kPciFbDrivers,
                                   sizeof(kPciFbDrivers) / sizeof(kPciFbDrivers[0]))) {
        return d;
    }
#endif

    // 3. Headless fallback: demand-mapped 320x200x32 virtual framebuffer in user VA.
    if (!g_probe_scope.console) return nullptr;
    constexpr uint32_t kW = 320;
    constexpr uint32_t kH = 200;
    constexpr size_t kBytes = static_cast<size_t>(kW) * kH * 4u;
    uint64_t va = 0;
    abi::Sqe map = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(kBytes),
                                 abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 110);
    map.aux[0] = reinterpret_cast<uintptr_t>(&va);
    if (usr::ring_call(ring, map) == 0 && va != 0) {
        g_mem_fb = FbDev{};
        g_mem_fb.name = "mem-fb";
        g_mem_fb.hw_present = false;
        g_mem_fb.width = kW;
        g_mem_fb.height = kH;
        g_mem_fb.bpp = 32;
        g_mem_fb.pitch = kW * 4u;
        g_mem_fb.pixels = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(va));
        g_mem_fb.fb_bytes = kBytes;
        return &g_mem_fb;
    }
    return nullptr;
}

} // namespace

// The display, then a render-only card for it
FbDev* probe_fb(abi::IoRing& ring) {
    FbDev* d = probe_display(ring);
#if FB_BUS_DRIVERS
    if (d && d->hw_present && g_probe_scope.console) attach_powervr_pcx(ring, *d);
#endif
    return d;
}

} // namespace fb
