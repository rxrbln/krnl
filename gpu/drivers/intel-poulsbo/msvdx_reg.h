// The MSVDX/VXD video decoder's register map on Intel Poulsbo (GMA 500 / US15W).
//
// Ported 1:1 from intel-poulsbo/driver/gma500/msvdx_reg.h.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

// The MMIO window on BAR0: BAR0 + 0x50000, 32 KiB.
// Poulsbo BAR0 maps VDC at 0x00000..0x3FFFF, SGX at 0x40000..0x4FFFF, MSVDX at 0x50000..0x57FFF.
#define MSVDX_MMIO_OFFSET                       0x50000u
#define MSVDX_MMIO_SIZE                         0x8000u

// MTX core registers
#define MSVDX_MTX_ENABLE                        0x0000u
#define MSVDX_MTX_KICKI                         0x0088u
#define MSVDX_MTX_REGISTER_READ_WRITE_DATA      0x00f8u
#define MSVDX_MTX_REGISTER_READ_WRITE_REQUEST   0x00fcu
#define MSVDX_MTX_RAM_ACCESS_DATA_TRANSFER      0x0104u
#define MSVDX_MTX_RAM_ACCESS_CONTROL            0x0108u
#define MSVDX_MTX_RAM_ACCESS_STATUS             0x010cu
#define MSVDX_MTX_SOFT_RESET                    0x0200u

// Core / VDMC / VEC diagnostic registers
#define MSVDX_VDMC_ERROR_STATUS                 0x0410u
#define MSVDX_VDMC_MACROBLOCK_NUMBER            0x0448u
#define MSVDX_CONTROL                           0x0600u
#define MSVDX_INTERRUPT_STATUS                  0x0608u
#define MSVDX_INTERRUPT_CLEAR                   0x060cu
#define MSVDX_HOST_INTERRUPT_ENABLE             0x0610u
#define MSVDX_MAN_CLK_ENABLE                    0x0620u
#define MSVDX_MMU_CONTROL0                      0x0680u
#define MSVDX_MMU_STATUS                        0x068cu
#define MSVDX_MTX_RAM_BANK                      0x06f0u
#define MSVDX_VEC_SHIFTREG_BYTE_COUNT           0x081cu
#define MSVDX_VEC_ENTDEC_INFORMATION            0x08acu

// The display overlay, in the display block's registers (BAR0 + off).
#define MSVDX_OV_OVADD                          0x30000u
#define MSVDX_OV_DOVSTA                         0x30008u
#define MSVDX_OV_UPDATE                         0x1u
#define MSVDX_OV_CHICKEN                        0x70400u
#define MSVDX_OV_CHICKEN_ON                     (1u << 30)
#define MSVDX_OV_PIPEBCONF                      0x71008u
#define MSVDX_OV_PIPE_ENABLE                    0x80000000u
#define MSVDX_OVERLAY_REGS_SIZE                 0x700u

// Words of the register block the overlay loads.
#define MSVDX_OV_OBUF_0Y                        0u
#define MSVDX_OV_OBUF_1Y                        1u
#define MSVDX_OV_OBUF_0U                        2u
#define MSVDX_OV_OBUF_0V                        3u
#define MSVDX_OV_OBUF_1U                        4u
#define MSVDX_OV_OBUF_1V                        5u
#define MSVDX_OV_OSTRIDE                        6u
#define MSVDX_OV_SWIDTH                         13u
#define MSVDX_OV_SWIDTHSW                       14u
#define MSVDX_OV_SHEIGHT                        15u
#define MSVDX_OV_YRGBSCALE                      16u
#define MSVDX_OV_UVSCALE                        17u
#define MSVDX_OV_DCLRKM                         21u
#define MSVDX_OV_OCONFIG                        25u
#define MSVDX_OV_OCMD                           26u
#define MSVDX_OV_FIRST_UNUSED                   27u
#define MSVDX_OV_UVSCALEV                       41u
#define MSVDX_OV_FIRST_COEFF                    (0x200u / 4u)
#define MSVDX_OV_OCONFIG_CLIENT                 ((1u << 5) | (1u << 3)) // BT.709, 8-bit output
#define MSVDX_OV_OCONFIG_BT709                  (1u << 5)
#define MSVDX_OV_OCONFIG_CC_OUT_8BIT            (1u << 3)
#define MSVDX_OV_OCONFIG_PIPE_B                 (1u << 18)
#define MSVDX_OV_OCMD_ENABLE                    1u
#define MSVDX_OV_OCMD_NV12                      (0xbu << 10)
#define MSVDX_OV_DCLRKM_KEY                     (1u << 31)

// RENDEC registers
#define MSVDX_RENDEC_CONTROL0                   0x0868u
#define MSVDX_RENDEC_CONTROL1                   0x086cu
#define MSVDX_RENDEC_BUFFER_SIZE                0x0870u
#define MSVDX_RENDEC_BASE_ADDR0                 0x0874u
#define MSVDX_RENDEC_BASE_ADDR1                 0x0878u
#define MSVDX_RENDEC_READ_DATA                  0x0898u
#define MSVDX_RENDEC_CONTEXT0                   0x0950u
#define MSVDX_RENDEC_CONTEXT1                   0x0954u
#define MSVDX_RENDEC_CONTEXT2                   0x0958u
#define MSVDX_RENDEC_CONTEXT3                   0x095cu
#define MSVDX_RENDEC_CONTEXT4                   0x0960u
#define MSVDX_RENDEC_CONTEXT5                   0x0964u

#define MSVDX_CMDS_END_SLICE_PICTURE            0x1404u

// Clocks
#define MSVDX_MAN_CLK_CORE                      0x00000001u
#define MSVDX_MAN_CLK_VDEB_PROCESS              0x00000002u
#define MSVDX_MAN_CLK_VDEB_ACCESS               0x00000004u
#define MSVDX_MAN_CLK_VDMC                      0x00000008u
#define MSVDX_MAN_CLK_VEC_ENTDEC                0x00000010u
#define MSVDX_MAN_CLK_VEC_ITRANS                0x00000020u
#define MSVDX_MAN_CLK_MTX                       0x00000040u

#define MSVDX_CLK_ENABLE_ALL                    (MSVDX_MAN_CLK_CORE |         \
                                                 MSVDX_MAN_CLK_VDEB_PROCESS | \
                                                 MSVDX_MAN_CLK_VDEB_ACCESS |  \
                                                 MSVDX_MAN_CLK_VDMC |         \
                                                 MSVDX_MAN_CLK_VEC_ENTDEC |   \
                                                 MSVDX_MAN_CLK_VEC_ITRANS |   \
                                                 MSVDX_MAN_CLK_MTX)
#define MSVDX_CLK_ENABLE_MINIMAL                (MSVDX_MAN_CLK_CORE | MSVDX_MAN_CLK_MTX)

// Soft reset bits
#define MSVDX_CONTROL_SOFT_RESET                0x00000100u
#define MSVDX_CONTROL_FE_SOFT_RESET             0x00010000u
#define MSVDX_CONTROL_BE_SOFT_RESET             0x00100000u
#define MSVDX_CONTROL_VEC_MEMIF_SOFT_RESET      0x01000000u
#define MSVDX_CONTROL_VEC_RENDEC_DEC_SOFT_RESET 0x10000000u
#define MSVDX_SW_RESET_ALL                      (MSVDX_CONTROL_SOFT_RESET |               \
                                                 MSVDX_CONTROL_FE_SOFT_RESET |            \
                                                 MSVDX_CONTROL_BE_SOFT_RESET |            \
                                                 MSVDX_CONTROL_VEC_MEMIF_SOFT_RESET |     \
                                                 MSVDX_CONTROL_VEC_RENDEC_DEC_SOFT_RESET)

// Interrupt bits
#define MSVDX_INT_MMU_FAULT_MASK                0x00000f00u
#define MSVDX_INT_MTX_MASK                      0x00004000u

// MTX register / RAM access bits
#define MSVDX_MTX_RW_REQ_DREADY                 0x80000000u
#define MSVDX_MTX_RW_REQ_RNW                    0x00010000u

#define MSVDX_MTX_RAM_ACC_MCMID_SHIFT           20u
#define MSVDX_MTX_RAM_ACC_MCMID_MASK            0x0ff00000u
#define MSVDX_MTX_RAM_ACC_ADDR_SHIFT            2u
#define MSVDX_MTX_RAM_ACC_ADDR_MASK             0x000ffffcu
#define MSVDX_MTX_RAM_ACC_MCMAI                 0x00000002u
#define MSVDX_MTX_RAM_ACC_MCMR                  0x00000001u

#define MSVDX_MTX_ENABLE_BIT                    0x00000001u
#define MSVDX_MTX_SOFT_RESET_BIT                0x00000001u

#define MSVDX_MTX_RAM_BANK_SIZE_SHIFT           16u
#define MSVDX_MTX_RAM_BANK_SIZE_MASK            0x000f0000u

// RENDEC fields
#define MSVDX_RENDEC_BUF_SIZE0_SHIFT            0u
#define MSVDX_RENDEC_BUF_SIZE1_SHIFT            16u
#define MSVDX_RENDEC_CTRL1_DECODE_START_SHIFT   0u
#define MSVDX_RENDEC_CTRL1_BURST_SIZE_R_SHIFT   16u
#define MSVDX_RENDEC_CTRL1_BURST_SIZE_W_SHIFT   18u
#define MSVDX_RENDEC_CTRL1_EXTERNAL_MEMORY      0x01000000u
#define MSVDX_RENDEC_CTRL0_INITIALISE           0x00000001u
#define MSVDX_RENDEC_CONTEXT_INIT               0x00101010u

// MTX memory areas and firmware link addresses
#define MSVDX_MTX_CORE_CODE_MEM                 0x10u
#define MSVDX_MTX_CORE_DATA_MEM                 0x18u
#define MSVDX_MTX_CODE_BASE                     0x80900000u
#define MSVDX_MTX_DATA_BASE                     0x82880000u
#define MSVDX_MTX_PC_START                      0x80900000u

// MTX internal register selector; PC is (r0, u5)
#define MSVDX_MTX_INTERNAL_REG(r, u)            (((r) << 4) | (u))
#define MSVDX_MTX_PC                            MSVDX_MTX_INTERNAL_REG(0u, 5u)

// RENDEC buffer sizes (page multiples) and MSVDX virtual address map
#define MSVDX_RENDEC_A_SIZE                     (2u * 1024u * 1024u)
#define MSVDX_RENDEC_B_SIZE                     (MSVDX_RENDEC_A_SIZE / 4u)
#define MSVDX_VM_RENDEC_A                       0x4f000000u
#define MSVDX_VM_RENDEC_B                       0x4f400000u
#define MSVDX_VM_USER_START                     0x50000000u
#define MSVDX_VM_USER_SIZE                      0x10000000u

// Device-node flags seeded into COMMS area before starting MTX (D0 vs D1 stepping)
#define MSVDX_NODE_FLAG_MMU_NONOPT_INV          0x00000002u
#define MSVDX_NODE_FLAG_MMU_HW_INVALIDATION     0x00000020u
#define MSVDX_NODE_FLAG_BRN23154_BLOCK_ON_FE    0x00000200u
#define MSVDX_NODE_FLAGS_D0                     (MSVDX_NODE_FLAG_MMU_NONOPT_INV |      \
                                                 MSVDX_NODE_FLAG_MMU_HW_INVALIDATION | \
                                                 MSVDX_NODE_FLAG_BRN23154_BLOCK_ON_FE)
#define MSVDX_NODE_FLAGS_D1                     (MSVDX_NODE_FLAG_MMU_HW_INVALIDATION | \
                                                 MSVDX_NODE_FLAG_BRN23154_BLOCK_ON_FE)

// PCI revision IDs
#define MSVDX_POULSBO_D0                        0x5u
#define MSVDX_POULSBO_D1                        0x6u
