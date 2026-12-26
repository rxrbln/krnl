// Atheros AR9280 / AR928X (Merlin 2.0, ath9k) register and DMA descriptor definitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace net::ath9k {

// --- DMA / MAC Core Registers ---
constexpr uintptr_t kArCr              = 0x0008; // Command Register
constexpr uint32_t  kArCrRxe           = 1u << 2; // Receive Enable
constexpr uint32_t  kArCrRxd           = 1u << 5; // Receive Disable
constexpr uint32_t  kArCrSwi           = 1u << 6; // Software Interrupt

constexpr uintptr_t kArRxdp            = 0x000C; // RX Queue Descriptor Pointer
constexpr uintptr_t kArCfg             = 0x0014; // Configuration and Status
constexpr uint32_t  kArCfgSwtd         = 1u << 0;
constexpr uint32_t  kArCfgSwtb         = 1u << 1;
constexpr uint32_t  kArCfgSwrd         = 1u << 2;
constexpr uint32_t  kArCfgSwrb         = 1u << 3;
constexpr uint32_t  kArCfgSwreg        = 1u << 4;

constexpr uintptr_t kArIer             = 0x0024; // Interrupt Enable Register
constexpr uint32_t  kArIerDisable      = 0x00000000u;
constexpr uint32_t  kArIerEnable       = 0x00000001u;

constexpr uintptr_t kArTxcfg           = 0x0030; // TX DMA Config
constexpr uint32_t  kArDmaSz128B       = 0x00000005u;
constexpr uint32_t  kArFtrig           = 0x000003F0u; // 64 byte units in the FIFO before a frame starts

constexpr uintptr_t kArRxcfg           = 0x0034; // RX DMA Config
constexpr uintptr_t kArGtxto           = 0x0064; // Global TX timeout
constexpr uintptr_t kArCst             = 0x006C; // Carrier sense timeout
constexpr uintptr_t kArIsr             = 0x0080; // Primary Interrupt Status
constexpr uint32_t  kArIsrTx           = 0x5C0u; // done, descriptor, error, end: cleared in S0 and S1
constexpr uintptr_t kArIsrS0           = 0x0084; // done (low half) of each transmit queue
constexpr uintptr_t kArIsrS1           = 0x0088; // errors of each transmit queue
constexpr uintptr_t kArImr             = 0x00A0; // Primary Interrupt Mask
constexpr uintptr_t kArImrS0           = 0x00A4;
constexpr uintptr_t kArImrS1           = 0x00A8;
constexpr uintptr_t kArDmaDbg0         = 0x00E0; // DMA/PCU Debug 0..7
constexpr uintptr_t kArDmaDbg4         = 0x00F0;
constexpr uintptr_t kArDmaDbg6         = 0x00F8;
constexpr uintptr_t kArDmaDbg7         = 0x00FC;
constexpr uint32_t  kArImrRxOk         = 1u << 0;
constexpr uint32_t  kArImrRxErr        = 1u << 2;
constexpr uint32_t  kArImrRxEol        = 1u << 4;
constexpr uint32_t  kArImrRxOrn        = 1u << 5;
constexpr uint32_t  kArImrTxOk         = 1u << 6;
constexpr uint32_t  kArImrTxErr        = 1u << 8;
constexpr uint32_t  kArImrDefault      = kArImrRxOk | kArImrRxErr | kArImrRxEol | kArImrRxOrn | kArImrTxOk | kArImrTxErr;

// --- QCU / DCU Registers (Queue 0..9) ---
constexpr uintptr_t kArQTxdpBase       = 0x0800; // QCU TXDP[q] = 0x0800 + 4*q
constexpr uintptr_t kArQTxe            = 0x0840; // QCU TX Enable bitmask
constexpr uintptr_t kArQTxd            = 0x0880; // QCU TX Disable bitmask
constexpr uintptr_t kArQCbrcfgBase     = 0x08C0; // QCU CBR Config[q]
constexpr uintptr_t kArQRdytimeBase    = 0x0900; // QCU ReadyTime Config[q]
constexpr uintptr_t kArQMiscBase       = 0x09C0; // QCU Misc[q] = 0x09C0 + 4*q
constexpr uintptr_t kArQStsBase        = 0x0A00; // QCU Status[q] = 0x0A00 + 4*q
constexpr uint32_t  kArQMiscFspAsap    = 0x00000000u;
constexpr uint32_t  kArQMiscCbrIncrDis = 1u << 5;
constexpr uint32_t  kArQMiscTxeReset   = 1u << 11;

constexpr uintptr_t kArDQcuMaskBase    = 0x1000; // DCU QCU Mask[d] = 0x1000 + 4*d
constexpr uintptr_t kArDLclIfsBase     = 0x1040; // DCU Local IFS[d]
constexpr uintptr_t kArDRetryLimBase   = 0x1080; // DCU Retry Limit[d]
constexpr uintptr_t kArDChntmBase      = 0x10C0; // DCU Channel Time[d]
constexpr uintptr_t kArDMiscBase       = 0x1100; // DCU Misc[d]
constexpr uintptr_t kArDGblIfsSifs     = 0x1030;
constexpr uintptr_t kArDGblIfsSlot     = 0x1070;
constexpr uintptr_t kArDGblIfsEifs     = 0x10B0;
constexpr uintptr_t kArDGblIfsMisc     = 0x10F0;
constexpr uintptr_t kArDTxpse          = 0x1270; // DCU TX Pause Control (0 = unpaused)

// --- EEPROM (AR5416 / AR9280) ---
constexpr uintptr_t kAr5416EepromOff   = 0x2000; // EEPROM access window (word_idx << 2)
constexpr uintptr_t kArEepromStData    = 0x407C; // EEPROM Status/Data
constexpr uint32_t  kArEepromStValMask = 0x0000FFFFu;
constexpr uint32_t  kArEepromStBusy    = 0x00010000u;
constexpr uint32_t  kArEepromStProt    = 0x00040000u;

// --- Host Interface / Reset / PCIe ---
constexpr uintptr_t kArRc              = 0x4000; // Reset Control
constexpr uint32_t  kArRcAhb           = 1u << 0;
constexpr uint32_t  kArRcHostif        = 1u << 8;
constexpr uintptr_t kArWa              = 0x4004; // PCIe Workaround
constexpr uint32_t  kAr9280WaDefault   = 0x0040073Bu; // Linux AR9280_WA_DEFAULT
constexpr uintptr_t kArSrev            = 0x4020; // Silicon Revision
constexpr uintptr_t kArIntrSyncCause   = 0x4028; // Synchronous Interrupt Cause (PCIe FATAL/PERR/CPL_TIMEOUT)
constexpr uintptr_t kArIntrSyncClr     = 0x4028;
constexpr uintptr_t kArIntrSyncEnable  = 0x402C;
constexpr uintptr_t kArIntrAsyncMask   = 0x4030;
constexpr uintptr_t kArIntrSyncMask    = 0x4034;
constexpr uintptr_t kArIntrAsyncCause  = 0x4038;
constexpr uintptr_t kArIntrAsyncEnable = 0x403C;
constexpr uint32_t  kArIntrMacIrq      = 1u << 1;
constexpr uint32_t  kArSyncCplTimeout   = 1u << 12;
constexpr uint32_t  kArSyncLocalTimeout = 1u << 13;
constexpr uintptr_t kArAhbMode         = 0x4024;
constexpr uint32_t  kArAhbPrefetchRd   = 1u << 2;
constexpr uintptr_t kArPciePmCtrl      = 0x4014;
constexpr uintptr_t kArPcieSerdes      = 0x4040;
constexpr uintptr_t kArPcieSerdes2     = 0x4044;
constexpr uintptr_t kArGpioInOut       = 0x4048; // GPIO Input/Output
constexpr uint32_t  kArGpioInShift     = 10;
constexpr uintptr_t kArGpioInputEnVal  = 0x4054; // GPIO Input Enable/Value
constexpr uint32_t  kArGpioJtagDisable = 1u << 17;
constexpr uintptr_t kArObs             = 0x4080;

// --- RTC Registers ---
constexpr uintptr_t kArRtcRc           = 0x7000; // RTC Reset Control
constexpr uint32_t  kArRtcRcMacWarm    = 1u << 0;
constexpr uint32_t  kArRtcRcMacCold    = 1u << 1;
constexpr uintptr_t kArCfgLed          = 0x1F04;
constexpr uint32_t  kArCfgSclk32Khz    = 3u;
constexpr uintptr_t kArRtcPllCtrl      = 0x7014; // PLL Control
constexpr uintptr_t kArRtcReset        = 0x7040; // RTC Reset
constexpr uintptr_t kArRtcStatus       = 0x7044; // RTC Status
constexpr uint32_t  kArRtcStatusMask   = 0x0000000Fu;
constexpr uint32_t  kArRtcStatusOn     = 0x00000002u;
constexpr uintptr_t kArRtcForceWake    = 0x704C; // RTC Force Wake
constexpr uint32_t  kArRtcForceWakeEn  = 1u << 0;
constexpr uint32_t  kArRtcForceWakeInt = 1u << 1;
constexpr uintptr_t kArRtcSleepClk     = 0x7048;
constexpr uint32_t  kArRtcForceDerClk  = 1u << 1;

// --- PCU (Protocol Control Unit) Registers ---
constexpr uintptr_t kArStaId0          = 0x8000; // STA MAC [31:0]
constexpr uintptr_t kArStaId1          = 0x8004; // STA MAC [47:32] + flags
constexpr uint32_t  kArStaId1StaAp     = 1u << 16;
constexpr uint32_t  kArStaId1PwrSav    = 1u << 18;
constexpr uint32_t  kArStaId1KsrchMode = 1u << 28;
constexpr uint32_t  kArStaId1RtsUseDef = 1u << 23;
constexpr uint32_t  kArStaId1Ack6Mb    = 1u << 24;
constexpr uint32_t  kArStaId1CrptMic   = 1u << 27;
constexpr uint32_t  kArStaId1PreserveSeq = 1u << 29;
constexpr uint32_t  kArStaId1McastKsrch = 1u << 31;
constexpr uintptr_t kArBssId0          = 0x8008; // BSSID [31:0]
constexpr uintptr_t kArBssId1          = 0x800C; // BSSID [47:32] + AID
constexpr uintptr_t kArTimeOut         = 0x8014; // ACK/CTS timeout
constexpr uintptr_t kArRssiThr         = 0x8018;
constexpr uintptr_t kArUsec            = 0x801C;
constexpr uintptr_t kArRxFilter        = 0x803C; // RX Filter
constexpr uint32_t  kArRxFilterUcast   = 1u << 0;
constexpr uint32_t  kArRxFilterMcast   = 1u << 1;
constexpr uint32_t  kArRxFilterBcast   = 1u << 2;
constexpr uint32_t  kArRxFilterControl = 1u << 3;
constexpr uint32_t  kArRxFilterBeacon  = 1u << 4;
constexpr uint32_t  kArRxFilterProm    = 1u << 5;
constexpr uint32_t  kArRxFilterProbeReq = 1u << 7;
constexpr uint32_t  kArRxFilterMyBeacon = 1u << 9; // bit 9 on AR5416/AR9280
constexpr uint32_t  kArRxFilterBar     = 1u << 10; // compressed Block Ack requests
constexpr uintptr_t kArMcastFil0       = 0x8040;
constexpr uintptr_t kArMcastFil1       = 0x8044;
constexpr uintptr_t kArDiagSw          = 0x8048; // Diagnostics / Crypto Bypass
constexpr uintptr_t kArObsBus1         = 0x806C; // PCU Observation Bus 1 (TX/RX state, TX_HOLD, RX_CLEAR)
constexpr uint32_t  kArDiagCacheAck    = 1u << 0;
constexpr uint32_t  kArDiagAckDis      = 1u << 1;
constexpr uint32_t  kArDiagCtsDis      = 1u << 2;
constexpr uint32_t  kArDiagEncryptDis  = 1u << 3;
constexpr uint32_t  kArDiagDecryptDis  = 1u << 4;
constexpr uint32_t  kArDiagRxDis       = 1u << 5;
constexpr uint32_t  kArDiagRxAbort     = 1u << 25;
constexpr uintptr_t kArTsf             = 0x804C; // us, low half
constexpr uintptr_t kArDefAntenna      = 0x8058;
constexpr uintptr_t kArAesMuteMask1    = 0x8060;
constexpr uintptr_t kArQosNoAck        = 0x8108;
constexpr uintptr_t kArMicQosControl   = 0x8118;
constexpr uintptr_t kArMicQosSelect    = 0x811C;
constexpr uintptr_t kArTxopX           = 0x81EC;
constexpr uintptr_t kArTxop0To3        = 0x81F0; // up to 0x81FC
constexpr uintptr_t kArMac2040Mode     = 0x8318;
constexpr uintptr_t kArBssMskL         = 0x80E0; // BSSID Mask Low
constexpr uintptr_t kArBssMskU         = 0x80E4; // BSSID Mask High
constexpr uintptr_t kArTfcnt           = 0x80EC; // TX Frame Counter
constexpr uintptr_t kArRfcnt           = 0x80F0; // RX Frame Counter
constexpr uintptr_t kArRccnt           = 0x80F4; // RX Clear Counter (busy cycles)
constexpr uintptr_t kArCccnt           = 0x80F8; // Cycle Counter (MAC clock cycles)
constexpr uintptr_t kArRxFifoCfg       = 0x8114; // RX FIFO threshold (0x200)
constexpr uintptr_t kArPcuMisc         = 0x8120; // PCU Miscellaneous Control
constexpr uint32_t  kArPcuMicNewLoc    = 1u << 2;
constexpr uintptr_t kArSelfGenMask     = 0x832C; // Self-generated frame TX chainmask
constexpr uintptr_t kArPcuMiscMode2    = 0x8344;
constexpr uint32_t  kArPcuAdhocMcastKeyId = 1u << 6;
constexpr uint32_t  kArPcuCfpIgnore    = 1u << 7;
constexpr uint32_t  kArPcuHwWar1       = 1u << 20;
constexpr uintptr_t kArPcuTxbufCtrl    = 0x8340; // PCU TX Buffer Usable Size (0x700)
constexpr uintptr_t kArKeyTable0       = 0x8800; // 128 keycache entries * 32 bytes, the type at 20
constexpr uint32_t  kArKeyTypeNone     = 7;

// --- Analog RF Registers (AR9280 Merlin single-chip RF) ---
constexpr uintptr_t kArAnRf2g1Ch0      = 0x7810;
constexpr uintptr_t kArAnRf5g1Ch0      = 0x7818;
constexpr uintptr_t kArAnRf2g1Ch1      = 0x7834;
constexpr uintptr_t kArAnRf5g1Ch1      = 0x783C;
constexpr uintptr_t kArAnSynth9        = 0x7868;
constexpr uint32_t  kArAnSynth9RefdivaMask  = 0xF8000000u;
constexpr uintptr_t kArAnTop1          = 0x7890;
constexpr uintptr_t kArAnTop2          = 0x7894;
constexpr uint32_t  kArAnTop2LocalBias = 1u << 21;

// --- PHY / Baseband / RF Synth (AR9280 Merlin) ---
constexpr uintptr_t kArPhyTest         = 0x9800;
constexpr uintptr_t kArPhyTurbo        = 0x9804;
constexpr uint32_t  kArPhyFcHt20       = 0x000003C0u; // HT_EN|SHORT_GI_40|WALSH|SINGLE_HT_LTF1 (AR9280)
constexpr uint32_t  kArPhyFcHt40       = 1u << 2;
constexpr uint32_t  kArPhyFcHt40Plus   = 1u << 4; // the secondary channel is the upper one
constexpr uintptr_t kArPhyTiming3      = 0x9814;
constexpr uintptr_t kArPhyActive       = 0x981C;
constexpr uint32_t  kArPhyActiveEn     = 0x00000001u;
constexpr uint32_t  kArPhyActiveDis    = 0x00000000u;
constexpr uintptr_t kArPhyAdcCtl       = 0x982C;
constexpr uint32_t  kArPhyAdcOffPwdAdc = 1u << 15;
constexpr uintptr_t kArPhyAdcSerCtl    = 0x9830;
constexpr uintptr_t kArPhyAgcCtrl      = 0x9860;
constexpr uint32_t  kArPhyAgcCal       = 1u << 0;
constexpr uint32_t  kArPhyAgcNf        = 1u << 1;
constexpr uint32_t  kArPhyAgcFltrCal   = 1u << 2;
constexpr uint32_t  kArPhyAgcEnableNf  = 1u << 15;
constexpr uint32_t  kArPhyAgcNoUpdNf   = 1u << 17;
constexpr uintptr_t kArPhyCca          = 0x9864;
constexpr uintptr_t kArPhyCh1Cca       = 0xA864;
constexpr uintptr_t kArPhySynthCtrl    = 0x9874; // AR9280 RF Synthesizer
constexpr uint32_t  kArPhySynthBmode   = 1u << 29;
constexpr uint32_t  kArPhySynthFrac    = 1u << 28; // bit 28 (NOT bit 30!)
constexpr uintptr_t kArPhyHalfGi       = 0x99D0;
constexpr uintptr_t kArPhySwitchCh0    = 0x9960; // Chain 0 RF antenna switch control
constexpr uintptr_t kArPhySwitchCom    = 0x9964; // Common RF antenna switch control (from EEPROM)
constexpr uintptr_t kArPhyRfbusReq     = 0x997C;
constexpr uint32_t  kArPhyRfbusReqEn   = 1u << 0;
constexpr uintptr_t kArPhyRxChainmask  = 0x99A4;
constexpr uintptr_t kArPhyRfbusGrant   = 0x9C20;
constexpr uint32_t  kArPhyRfbusGrantEn = 1u << 0;
constexpr uintptr_t kArPhyCalChainmask = 0xA39C;
constexpr uintptr_t kArPhySwitchCh1    = 0xA960; // Chain 1 RF antenna switch control
constexpr uintptr_t kArPhyMode         = 0xA200;
constexpr uint32_t  kArPhyModeOfdm     = 0x00000000u;
constexpr uint32_t  kArPhyModeCck      = 0x00000001u;
constexpr uint32_t  kArPhyModeDynamic  = 0x00000004u;
constexpr uint32_t  kArPhyModeRf2Ghz   = 0x00000002u;
constexpr uintptr_t kArPhyCckDetect    = 0xA208;

constexpr uint32_t  kArPhyModeCckOff   = 0x00000100u;
constexpr uintptr_t kArPhyRfCtl2       = 0x9824;
constexpr uintptr_t kArPhyRfCtl3       = 0x9828;
constexpr uintptr_t kArPhyRfCtl4       = 0x9834;
constexpr uintptr_t kArPhySettling     = 0x9844;
constexpr uintptr_t kArPhyRxGain       = 0x9848;
constexpr uintptr_t kArPhyDesiredSz    = 0x9850;
constexpr uintptr_t kArPhyRxDelay      = 0x9914;
constexpr uintptr_t kArPhyTimingCtrl4  = 0x9920;
constexpr uintptr_t kArPhyPowerRate1   = 0x9934;
constexpr uintptr_t kArPhyPowerRate2   = 0x9938;
constexpr uintptr_t kArPhyPowerRateMax = 0x993C;
constexpr uintptr_t kArPhyFrameCtl     = 0x9944;
constexpr uintptr_t kArPhySpurReg      = 0x994C;
constexpr uintptr_t kArPhyTiming11     = 0x99A0;
constexpr uintptr_t kArPhyExtCca0      = 0x99B8;
constexpr uintptr_t kArPhyExtCca       = 0x99BC;
constexpr uintptr_t kArPhyCh1ExtCca    = 0xA9BC;
constexpr uintptr_t kArPhySfcorrExt    = 0x99C0;
constexpr uintptr_t kArPhyAdcCorr      = 0x99B4;
constexpr uint32_t  kArPhyAdcGainCorr  = 1u << 30;
constexpr uint32_t  kArPhyAdcDcCorr    = 1u << 31;
constexpr uintptr_t kArPhyCalMode      = 0x99F0; // 0: IQ, 1: ADC gain, 2: ADC offset
constexpr uintptr_t kArPhyCalMeas      = 0x9C10; // 4 words
constexpr uint32_t  kArPhyIqCorrEnable = 1u << 11; // of timing control 4
constexpr uint32_t  kArPhyCalLogCount  = 0xF000u;
constexpr uint32_t  kArPhyDoCal        = 1u << 16;
constexpr uintptr_t kArPhyCckTxCtrl    = 0xA204;
constexpr uintptr_t kArPhyGain2Ghz     = 0xA20C;
constexpr uintptr_t kArPhyForceClkenCck = 0xA22C;
constexpr uintptr_t kArPhyPowerRate3   = 0xA234;
constexpr uintptr_t kArPhyPowerRate4   = 0xA238;
constexpr uintptr_t kArPhyTpcrg1       = 0xA258;
constexpr uintptr_t kArPhyTxPwrCtrl4   = 0xA264;
constexpr uintptr_t kArPhyTpcrg5       = 0xA26C;
constexpr uintptr_t kArPhyTxPwrCtrl6   = 0xA270;
constexpr uintptr_t kArPhyTxPwrCtrl7   = 0xA274;
constexpr uintptr_t kArPhyTxPwrCtrl9   = 0xA27C;
constexpr uintptr_t kArPhyPdadc        = 0xA280; // 32 words
constexpr uintptr_t kArPhyTxGainTbl    = 0xA300;
constexpr uintptr_t kArPhyPowerRate5   = 0xA38C;
constexpr uintptr_t kArPhyPowerRate6   = 0xA390;
constexpr uintptr_t kArPhyPowerSub     = 0xA3C8;
constexpr uintptr_t kArPhyPowerRate7   = 0xA3CC;
constexpr uintptr_t kArPhyPowerRate8   = 0xA3D0;
constexpr uintptr_t kArPhyPowerRate9   = 0xA3D4;
constexpr uintptr_t kArPhyXpaCfg       = 0xA3D8;

// --- Hardware Rate Codes (AR5416 / AR9280) ---
constexpr uint8_t kRate1M   = 0x1Bu; // CCK 1 Mbps (long preamble)
constexpr uint8_t kRate2M   = 0x1Au; // CCK 2 Mbps
constexpr uint8_t kRate5_5M = 0x19u; // CCK 5.5 Mbps
constexpr uint8_t kRate11M  = 0x18u; // CCK 11 Mbps
constexpr uint8_t kRate6M   = 0x0Bu; // OFDM 6 Mbps
constexpr uint8_t kRate12M  = 0x0Au; // OFDM 12 Mbps
constexpr uint8_t kRate24M  = 0x09u; // OFDM 24 Mbps
constexpr uint8_t kRate54M  = 0x0Cu; // OFDM 54 Mbps

// --- AR5416 / AR9280 DMA Descriptors ---

struct alignas(16) Ar5416TxDesc {
    uint32_t ds_link;
    uint32_t ds_data;
    uint32_t ds_ctl[12];
    uint32_t ds_txstatus[10];
    uint32_t pad[8]; // the 96 bytes of the chip must not cross a page
};
static_assert(sizeof(Ar5416TxDesc) == 128);

struct alignas(16) Ar5416RxDesc {
    uint32_t ds_link;
    uint32_t ds_data;
    uint32_t ds_ctl[2];
    uint32_t ds_rxstatus[9];
    uint32_t pad[3]; // pad to 64 bytes for clean alignment
};
static_assert(sizeof(Ar5416RxDesc) == 64, "AR5416 RX descriptor must be 64 bytes");

// TX descriptor bits
constexpr uint32_t kTxCtl0ClrDestMask = 1u << 24;
constexpr uint32_t kTxCtl0IntrReq     = 1u << 29;
constexpr uint32_t kTxCtl0Rts         = 1u << 22;
constexpr uint32_t kTxCtl1NoAck    = 1u << 24;
constexpr uint32_t kTxCtl1MoreAggr = 1u << 29;
constexpr uint32_t kTxCtl1Aggr     = 1u << 30;
constexpr uint32_t kTxCtl2Duration = 1u << 15; // the chip fills in the duration field
constexpr uint32_t kTxSt0BlockAck  = 1u << 30; // status 3 and 4 hold the bitmap
constexpr uint32_t kTxSt1Ok        = 1u << 0;
constexpr uint32_t kTxSt1Underrun  = 1u << 2 | 1u << 16 | 1u << 17;
constexpr uint32_t kTxSt9Done      = 1u << 0;

// RX descriptor bits
constexpr uint32_t kRxSt1DataLen   = 0x00000FFFu;
constexpr uint32_t kRxSt1More      = 1u << 12;
constexpr uint32_t kRxSt8Done      = 1u << 0;
constexpr uint32_t kRxSt8FrameOk   = 1u << 1;
constexpr uint32_t kRxSt8CrcErr    = 1u << 2;
constexpr uint32_t kRxSt8DecCrcErr = 1u << 3;
constexpr uint32_t kRxSt8PhyErr    = 1u << 4;
constexpr uint32_t kRxSt8MoreAggr  = 1u << 16; // without a signal level

} // namespace net::ath9k
